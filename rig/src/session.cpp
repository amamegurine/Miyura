// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧级会话（MiyuraRigSession）实现（5 节）。
// 严格遵循确定性、实例级线程安全、失败原子性与零堆分配（热路径无容器扩容、无 std::string 构造）。
#include "session.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>

#if defined(_M_X64) || defined(__x86_64__)
#  include <xmmintrin.h>
#endif

#include "abi_util.h"
#include "hostin_x510.h"
#include "math/myr_sfmath.h"
#include "rigext.h"
#include "miyura/miyura_field_codes.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

constexpr float kPiF32 = 3.14159274f;
constexpr uint32_t kMaxSnapshotCap = 100000u;
constexpr uint32_t kMaxHistoryCap = 1000000u;

// RAII 硬件浮点环境守卫（关闭 FTZ/DAZ 并锁定 FE_TONEAREST，析构恢复）
struct FpEnvGuard {
#if defined(_M_X64) || defined(__x86_64__)
    unsigned int saved;
    FpEnvGuard() noexcept : saved(_mm_getcsr()) {
        const unsigned int mask = (1u << 15) | (1u << 6) | (3u << 13);
        _mm_setcsr(saved & ~mask);
    }
    ~FpEnvGuard() noexcept { _mm_setcsr(saved); }
#elif defined(__aarch64__)
    uint64_t saved;
    FpEnvGuard() noexcept {
        uint64_t v = 0;
        __asm__ __volatile__("mrs %0, fpcr" : "=r"(v));
        saved = v;
        const uint64_t mask = (1ull << 24) | (3ull << 22);
        uint64_t clean = v & ~mask;
        __asm__ __volatile__("msr fpcr, %0" :: "r"(clean));
    }
    ~FpEnvGuard() noexcept { __asm__ __volatile__("msr fpcr, %0" :: "r"(saved)); }
#endif
};

inline uint32_t f32_bits(float f) noexcept {
    uint32_t u = 0;
    std::memcpy(&u, &f, sizeof u);
    return u;
}

inline float norm_zero_f(float f) noexcept { return (f == 0.0f) ? 0.0f : f; }

inline void clear_err_noalloc(MiyuraRigError* e) noexcept {
    if (!e) return;
    uint32_t sz = e->struct_size;
    std::memset(e, 0, sizeof(MiyuraRigError));
    e->struct_size = sz;
    e->object_index = -1;
    e->frame_index = -1;
    e->chain_index = e->node_index = e->bone_index = -1;
    e->message = code_message(CODE_NONE);
}

inline MiyuraRigStatus set_err_noalloc(MiyuraRigError* e, uint32_t code, uint32_t obj_kind, int32_t obj_idx,
                                       int64_t frame_idx, int32_t bone_idx = -1, const char* bone_name = nullptr,
                                       int32_t core_status = 0, int32_t chain_idx = -1,
                                       int32_t node_idx = -1) noexcept {
    if (e) {
        clear_err_noalloc(e);
        e->code = code;
        e->object_kind = obj_kind;
        e->object_index = obj_idx;
        e->frame_index = frame_idx;
        e->chain_index = chain_idx;
        e->node_index = node_idx;
        e->bone_index = bone_idx;
        e->core_status = core_status;
        e->message = code_message(code);
        if (bone_name) {
            size_t len = std::strlen(bone_name);
            size_t n = len < sizeof(e->bone_name) - 1 ? len : sizeof(e->bone_name) - 1;
            std::memcpy(e->bone_name, bone_name, n);
            e->bone_name[n] = '\0';
        }
    }
    return status_from_code(code);
}

inline uint64_t read_u64_le(const uint8_t* p) noexcept {
    uint64_t v = 0;
    for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
    return v;
}

// ------------------------------------------------------------------ 矩阵与四元数（双精度确定性运算，无超越函数）
struct QuatD {
    double w, x, y, z;
};

inline void mat_f32_to_d(const float in[16], double out[16]) noexcept {
    for (int i = 0; i < 16; ++i) out[i] = static_cast<double>(in[i]);
}

inline void mat_identity_d(double out[16]) noexcept {
    for (int i = 0; i < 16; ++i) out[i] = 0.0;
    out[0] = out[5] = out[10] = out[15] = 1.0;
}

inline void mat_mul_d(const double a[16], const double b[16], double out[16]) noexcept {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 4; ++c) {
            double s = ((a[4 * r + 0] * b[0 * 4 + c]) + (a[4 * r + 1] * b[1 * 4 + c])) +
                       (a[4 * r + 2] * b[2 * 4 + c]);
            if (c == 3) s += a[4 * r + 3];
            out[4 * r + c] = s;
        }
    }
    out[12] = out[13] = out[14] = 0.0;
    out[15] = 1.0;
}

inline void mat3_mul_transpose_left(const double A[16], const double B[16], double R[3][3]) noexcept {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            R[r][c] = ((A[0 * 4 + r] * B[0 * 4 + c]) + (A[1 * 4 + r] * B[1 * 4 + c])) + (A[2 * 4 + r] * B[2 * 4 + c]);
}

inline void mat3_mul_d(const double A[9], const double B[3][3], double R[3][3]) noexcept {
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            R[r][c] = ((A[3 * r + 0] * B[0][c]) + (A[3 * r + 1] * B[1][c])) + (A[3 * r + 2] * B[2][c]);
}

inline void inv_point_d(const double M[16], const double p[3], double out[3]) noexcept {
    double dx = p[0] - M[3], dy = p[1] - M[7], dz = p[2] - M[11];
    out[0] = ((M[0] * dx) + (M[4] * dy)) + (M[8] * dz);
    out[1] = ((M[1] * dx) + (M[5] * dy)) + (M[9] * dz);
    out[2] = ((M[2] * dx) + (M[6] * dy)) + (M[10] * dz);
}

inline void conjugate_inv_3x3_d(const HostConvention& conv, const double R_core[3][3], double R_host[3][3]) noexcept {
    // R_host = S^T * R_core * S；S 满足 core_j = sign[j] * host_{perm[j]}
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            double v = R_core[j][l];
            R_host[conv.perm[j]][conv.perm[l]] = (conv.sign[j] * conv.sign[l] > 0) ? v : -v;
        }
}

inline void conjugate_fwd_3x3_d(const HostConvention& conv, const double R_host[3][3], double R_core[3][3]) noexcept {
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            double v = R_host[conv.perm[j]][conv.perm[l]];
            R_core[j][l] = (conv.sign[j] * conv.sign[l] > 0) ? v : -v;
        }
}

inline void core_vec_to_host_d(const HostConvention& conv, double unit, const double v_core[3], double v_host[3]) noexcept {
    const double inv_scale = 1.0 / unit;  // unit = MiyuraRigSession::out_unit
    for (int j = 0; j < 3; ++j) {
        double s = conv.sign[j] > 0 ? v_core[j] : -v_core[j];
        v_host[conv.perm[j]] = s * inv_scale;
    }
}

inline QuatD canonicalize_quat_d(QuatD q) noexcept {
    double n2 = (((q.w * q.w) + (q.x * q.x)) + (q.y * q.y)) + (q.z * q.z);
    if (n2 > 0.0) {
        double inv = 1.0 / std::sqrt(n2);
        q.w *= inv;
        q.x *= inv;
        q.y *= inv;
        q.z *= inv;
    } else {
        q = {1.0, 0.0, 0.0, 0.0};
    }
    bool neg = false;
    if (q.w < 0.0) neg = true;
    else if (q.w == 0.0) {
        if (q.x < 0.0) neg = true;
        else if (q.x == 0.0 && q.y < 0.0) neg = true;
        else if (q.x == 0.0 && q.y == 0.0 && q.z < 0.0) neg = true;
    }
    if (neg) {
        q.w = -q.w;
        q.x = -q.x;
        q.y = -q.y;
        q.z = -q.z;
    }
    return q;
}

// 确定性正交矩阵提取四元数（Shepperd 方法，仅用 std::sqrt，不用三角/反三角函数）
inline QuatD quat_from_mat3_d(const double R[3][3]) noexcept {
    const double tr = (R[0][0] + R[1][1]) + R[2][2];
    QuatD q;
    if (tr > 0.0) {
        double d = tr + 1.0;
        double s = std::sqrt(d > 0.0 ? d : 0.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (R[2][1] - R[1][2]) / s;
        q.y = (R[0][2] - R[2][0]) / s;
        q.z = (R[1][0] - R[0][1]) / s;
    } else if (R[0][0] >= R[1][1] && R[0][0] >= R[2][2]) {
        double d = ((1.0 + R[0][0]) - R[1][1]) - R[2][2];
        double s = std::sqrt(d > 0.0 ? d : 0.0) * 2.0;
        q.w = (R[2][1] - R[1][2]) / s;
        q.x = 0.25 * s;
        q.y = (R[0][1] + R[1][0]) / s;
        q.z = (R[0][2] + R[2][0]) / s;
    } else if (R[1][1] >= R[2][2]) {
        double d = ((1.0 + R[1][1]) - R[0][0]) - R[2][2];
        double s = std::sqrt(d > 0.0 ? d : 0.0) * 2.0;
        q.w = (R[0][2] - R[2][0]) / s;
        q.x = (R[0][1] + R[1][0]) / s;
        q.y = 0.25 * s;
        q.z = (R[1][2] + R[2][1]) / s;
    } else {
        double d = ((1.0 + R[2][2]) - R[0][0]) - R[1][1];
        double s = std::sqrt(d > 0.0 ? d : 0.0) * 2.0;
        q.w = (R[1][0] - R[0][1]) / s;
        q.x = (R[0][2] + R[2][0]) / s;
        q.y = (R[1][2] + R[2][1]) / s;
        q.z = 0.25 * s;
    }
    return canonicalize_quat_d(q);
}

inline void mat3_from_quat_d(const float qf[4], double R[3][3]) noexcept {
    // qf 为标准序 (w, x, y, z)
    const double w = qf[0], x = qf[1], y = qf[2], z = qf[3];
    const double xx = x * x, yy = y * y, zz = z * z;
    const double xy = x * y, xz = x * z, yz = y * z;
    const double wx = w * x, wy = w * y, wz = w * z;
    R[0][0] = 1.0 - 2.0 * (yy + zz);
    R[0][1] = 2.0 * (xy - wz);
    R[0][2] = 2.0 * (xz + wy);
    R[1][0] = 2.0 * (xy + wz);
    R[1][1] = 1.0 - 2.0 * (xx + zz);
    R[1][2] = 2.0 * (yz - wx);
    R[2][0] = 2.0 * (xz - wy);
    R[2][1] = 2.0 * (yz + wx);
    R[2][2] = 1.0 - 2.0 * (xx + yy);
}

inline void finalize_quat_f32(const QuatD& qd, float out_wxyz[4]) noexcept {
    out_wxyz[0] = to_f32(qd.w);
    out_wxyz[1] = to_f32(qd.x);
    out_wxyz[2] = to_f32(qd.y);
    out_wxyz[3] = to_f32(qd.z);
    // 保证单精度舍入后若 w 恰落到 0 仍满足唯一符号规则
    bool neg = false;
    if (out_wxyz[0] < 0.0f) neg = true;
    else if (out_wxyz[0] == 0.0f) {
        if (out_wxyz[1] < 0.0f) neg = true;
        else if (out_wxyz[1] == 0.0f && out_wxyz[2] < 0.0f) neg = true;
        else if (out_wxyz[1] == 0.0f && out_wxyz[2] == 0.0f && out_wxyz[3] < 0.0f) neg = true;
    }
    if (neg) {
        for (int k = 0; k < 4; ++k) out_wxyz[k] = norm_zero_f(-out_wxyz[k]);
    }
}

inline void write_quat_ordered(uint32_t quat_order, const float wxyz[4], float* dst) noexcept {
    if (quat_order == MIYURA_RIG_QUAT_WXYZ) {
        dst[0] = wxyz[0];
        dst[1] = wxyz[1];
        dst[2] = wxyz[2];
        dst[3] = wxyz[3];
    } else {
        dst[0] = wxyz[1];
        dst[1] = wxyz[2];
        dst[2] = wxyz[3];
        dst[3] = wxyz[0];
    }
}

// 1.5 G1：把会话地面写进每链帧控制（关闭时恢复 -1e6，与未设置时逐位相同）
void apply_ground(MiyuraRigSession* s) noexcept {
    for (uint32_t c = 0; c < s->chain_count; ++c) {
        const float y = s->ground_on ? static_cast<float>(s->ground_y - static_cast<double>(s->chain_root_r[c])) : -1e6f;
        s->core_chain_ctls[c].ground_rect = {0.0f, 0.0f, 0.0f, 0.0f, y, y};
    }
}

// ------------------------------------------------------------------ 配置校验
// 动态碰撞体整体清除（逐链切片归零）
void clear_dynamic(MiyuraRigSession* s) noexcept {
    s->dyn_count = 0;
    s->dyn_one_shot = false;
    for (uint32_t c = 0; c < s->chain_count; ++c) {
        s->core_chain_ctls[c].dynamic_collider_offset = 0;
        s->core_chain_ctls[c].dynamic_collider_count = 0;
    }
}

// 逐节点外力清除
void clear_forces(MiyuraRigSession* s) noexcept {
    s->forces_on = false;
    s->forces_one_shot = false;
    for (uint32_t c = 0; c < s->chain_count; ++c) s->core_chain_ctls[c].node_external_forces = nullptr;
}

void clear_one_shot_inputs(MiyuraRigSession* s) noexcept {
    if (s->dyn_one_shot) clear_dynamic(s);
    if (s->forces_one_shot) clear_forces(s);
}

bool validate_session_config(const MiyuraRigSessionConfig& cfg, MiyuraTimeAdapterConfig& out_ta, uint32_t& err_code) {
    if ((cfg.flags & ~MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS) != 0) {  // 1.1：位 0 为诊断位，其余仍须为 0
        err_code = CODE_BAD_FLAGS;
        return false;
    }
    if (cfg.run_mode > MIYURA_RIG_RUN_MODE_FAST || cfg.discontinuity_policy > MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE ||
        cfg.input_space > MIYURA_RIG_INPUT_SPACE_ARMATURE) {
        err_code = CODE_BAD_SESSION_CONFIG;
        return false;
    }
    if (!std::isfinite(cfg.default_time_scale) || !(cfg.default_time_scale >= 0.0f)) {
        err_code = CODE_BAD_SESSION_CONFIG;
        return false;
    }
    if (!std::isfinite(cfg.ref_frame_rate_hz) || !(cfg.ref_frame_rate_hz > 0.0f)) {
        err_code = CODE_BAD_SESSION_CONFIG;
        return false;
    }
    if (cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
        if (cfg.snapshot_interval == 0 || cfg.max_snapshots == 0 || cfg.history_capacity == 0 ||
            cfg.max_snapshots > kMaxSnapshotCap || cfg.history_capacity > kMaxHistoryCap) {
            err_code = CODE_BAD_SESSION_CONFIG;
            return false;
        }
    }

    std::memset(&out_ta, 0, sizeof out_ta);
    out_ta.struct_size = sizeof(MiyuraTimeAdapterConfig);
    if (cfg.time_policy == MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
        out_ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
        // 确保其余配置浮点无 NaN/Inf
        if (!std::isfinite(cfg.fixed_step_ref_frames) || !std::isfinite(cfg.max_variable_step_ref_frames) ||
            !std::isfinite(cfg.teleport_distance_threshold) || !std::isfinite(cfg.teleport_angle_threshold_rad)) {
            err_code = CODE_BAD_SESSION_CONFIG;
            return false;
        }
    } else if (cfg.time_policy == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP ||
               cfg.time_policy == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY) {  // 策略 4 参数要求同策略 2
        if (!std::isfinite(cfg.fixed_step_ref_frames) || !(cfg.fixed_step_ref_frames > 0.0f) ||
            cfg.max_substeps < 1u || cfg.max_substeps > MIYURA_MAX_SUBSTEPS ||
            f32_bits(cfg.max_variable_step_ref_frames) != 0u || !std::isfinite(cfg.teleport_distance_threshold) ||
            !(cfg.teleport_distance_threshold >= 0.0f) || !std::isfinite(cfg.teleport_angle_threshold_rad) ||
            !(cfg.teleport_angle_threshold_rad >= 0.0f && cfg.teleport_angle_threshold_rad <= kPiF32)) {
            err_code = CODE_BAD_SESSION_CONFIG;
            return false;
        }
        out_ta.policy = cfg.time_policy == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP
                            ? MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP
                            : MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY;
        out_ta.ref_frame_rate_hz = cfg.ref_frame_rate_hz;
        out_ta.fixed_step_ref_frames = cfg.fixed_step_ref_frames;
        out_ta.max_substeps = cfg.max_substeps;
        out_ta.max_variable_step_ref_frames = 0.0f;
        out_ta.teleport_distance_threshold = cfg.teleport_distance_threshold;
        out_ta.teleport_angle_threshold_rad = cfg.teleport_angle_threshold_rad;
    } else if (cfg.time_policy == MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT) {
        if (f32_bits(cfg.fixed_step_ref_frames) != 0u || cfg.max_substeps != 1u ||
            !std::isfinite(cfg.max_variable_step_ref_frames) || !(cfg.max_variable_step_ref_frames > 0.0f) ||
            !std::isfinite(cfg.teleport_distance_threshold) || !(cfg.teleport_distance_threshold >= 0.0f) ||
            !std::isfinite(cfg.teleport_angle_threshold_rad) ||
            !(cfg.teleport_angle_threshold_rad >= 0.0f && cfg.teleport_angle_threshold_rad <= kPiF32)) {
            err_code = CODE_BAD_SESSION_CONFIG;
            return false;
        }
        out_ta.policy = MIYURA_TIME_POLICY_VARIABLE_DIRECT;
        out_ta.ref_frame_rate_hz = cfg.ref_frame_rate_hz;
        out_ta.fixed_step_ref_frames = 0.0f;
        out_ta.max_substeps = 1u;
        out_ta.max_variable_step_ref_frames = cfg.max_variable_step_ref_frames;
        out_ta.teleport_distance_threshold = cfg.teleport_distance_threshold;
        out_ta.teleport_angle_threshold_rad = cfg.teleport_angle_threshold_rad;
    } else {
        err_code = CODE_BAD_SESSION_CONFIG;
        return false;
    }
    err_code = CODE_NONE;
    return true;
}

// ------------------------------------------------------------------ 快照与历史辅助
void compute_cache_bounds(const MiyuraRigSession* s, int64_t& out_min, int64_t& out_max, uint32_t& out_active_snaps) noexcept {
    out_active_snaps = 0;
    bool have_min = false;
    int64_t min_snap = 0;
    for (const auto& sn : s->snapshots) {
        if (!sn.valid) continue;
        ++out_active_snaps;
        if (s->hist_count > 0 && sn.frame_index >= s->hist_min_frame) {
            if (!have_min || sn.frame_index < min_snap) {
                min_snap = sn.frame_index;
                have_min = true;
            }
        }
    }
    if (s->cfg.discontinuity_policy != MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE || s->hist_count == 0 || !have_min) {
        out_min = 0;
        out_max = 0;
        return;
    }
    out_min = min_snap;
    out_max = s->hist_min_frame + static_cast<int64_t>(s->hist_count - 1u);
}

int32_t find_best_snapshot(const MiyuraRigSession* s, int64_t f) noexcept {
    int32_t best = -1;
    int64_t best_frame = 0;
    for (size_t i = 0; i < s->snapshots.size(); ++i) {
        const auto& sn = s->snapshots[i];
        if (!sn.valid || sn.frame_index > f) continue;
        if (sn.frame_index != f && (s->hist_count == 0 || sn.frame_index < s->hist_min_frame)) continue;
        if (best < 0 || sn.frame_index > best_frame) {
            best = static_cast<int32_t>(i);
            best_frame = sn.frame_index;
        }
    }
    return best;
}

bool snapshot_exists_at(const MiyuraRigSession* s, int64_t f) noexcept {
    for (const auto& sn : s->snapshots)
        if (sn.valid && sn.frame_index == f) return true;
    return false;
}

uint32_t pick_snapshot_slot(const MiyuraRigSession* s) noexcept {
    int32_t oldest_idx = 0;
    int64_t oldest_frame = 0;
    bool have_oldest = false;
    for (uint32_t i = 0; i < s->snapshots.size(); ++i) {
        if (!s->snapshots[i].valid) return i;
        if (!have_oldest || s->snapshots[i].frame_index < oldest_frame) {
            oldest_frame = s->snapshots[i].frame_index;
            oldest_idx = static_cast<int32_t>(i);
            have_oldest = true;
        }
    }
    return static_cast<uint32_t>(oldest_idx);
}

inline uint32_t hist_slot_of(const MiyuraRigSession* s, int64_t f) noexcept {
    const uint64_t off = static_cast<uint64_t>(f - s->hist_min_frame);
    return static_cast<uint32_t>((static_cast<uint64_t>(s->hist_head) + off) % s->cfg.history_capacity);
}

bool history_entry_equals(const MiyuraRigSession* s, uint32_t slot, const HistoryMeta& meta,
                          const MiyuraMat4x4* ext, const MiyuraBoneTransform* coll) noexcept {
    const HistoryMeta& old = s->history_meta[slot];
    if (!old.valid) return false;
    if (old.frame_index != meta.frame_index || f32_bits(old.dt_eff) != f32_bits(meta.dt_eff) ||
        f32_bits(old.role_wind.x) != f32_bits(meta.role_wind.x) ||
        f32_bits(old.role_wind.y) != f32_bits(meta.role_wind.y) ||
        f32_bits(old.role_wind.z) != f32_bits(meta.role_wind.z) || old.force_teleport != meta.force_teleport ||
        old.reset_mode != meta.reset_mode || old.enable_turbulence != meta.enable_turbulence ||
        old.wind_sec != meta.wind_sec || old.x10_present != meta.x10_present || old.pause != meta.pause ||
        old.skip != meta.skip || f32_bits(old.mc_override) != f32_bits(meta.mc_override)) {
        return false;
    }
    if (meta.x10_present) {
        const uint8_t* ob = &s->history_x10[static_cast<size_t>(slot) * s->x10_stride];
        uint32_t ss = 0;
        std::memcpy(&ss, s->x10_block.data(), 4);
        uint32_t oss = 0;
        std::memcpy(&oss, ob, 4);
        if (ss != oss || std::memcmp(ob, s->x10_block.data(), ss) != 0) return false;
    }
    if (s->external_parent_count > 0) {
        const MiyuraMat4x4* old_ext = &s->history_ext[static_cast<size_t>(slot) * s->external_parent_count];
        if (std::memcmp(old_ext, ext, sizeof(MiyuraMat4x4) * s->external_parent_count) != 0) return false;
    }
    if (s->collision_bone_count > 0) {
        const MiyuraMat4x4* old_coll = &s->history_coll[static_cast<size_t>(slot) * s->collision_bone_count];
        for (uint32_t j = 0; j < s->collision_bone_count; ++j)
            if (std::memcmp(&old_coll[j], &coll[j].transform, sizeof(MiyuraMat4x4)) != 0) return false;
    }
    return true;
}

void write_history_slot(MiyuraRigSession* s, uint32_t slot, const HistoryMeta& meta, const MiyuraMat4x4* ext,
                        const MiyuraBoneTransform* coll) noexcept {
    s->history_meta[slot] = meta;
    s->history_meta[slot].valid = 1;
    if (meta.x10_present) {
        uint32_t ss = 0;
        std::memcpy(&ss, s->x10_block.data(), 4);
        std::memcpy(&s->history_x10[static_cast<size_t>(slot) * s->x10_stride], s->x10_block.data(), ss);
    }
    if (s->external_parent_count > 0) {
        MiyuraMat4x4* dst = &s->history_ext[static_cast<size_t>(slot) * s->external_parent_count];
        std::memcpy(dst, ext, sizeof(MiyuraMat4x4) * s->external_parent_count);
    }
    if (s->collision_bone_count > 0) {
        MiyuraMat4x4* dst = &s->history_coll[static_cast<size_t>(slot) * s->collision_bone_count];
        for (uint32_t j = 0; j < s->collision_bone_count; ++j) dst[j] = coll[j].transform;
    }
}

void invalidate_snapshots_after(MiyuraRigSession* s, int64_t f) noexcept {
    for (auto& sn : s->snapshots)
        if (sn.valid && sn.frame_index > f) sn.valid = false;
}

void invalidate_snapshots_before(MiyuraRigSession* s, int64_t min_hist) noexcept {
    for (auto& sn : s->snapshots)
        if (sn.valid && sn.frame_index < min_hist) sn.valid = false;
}

// 校验并转换宿主姿态输入，填 core_bone_mats / core_ext_parents / core_coll_bones（失败时不改核心）
MiyuraRigStatus convert_pose_inputs(MiyuraRigSession* s, const void* in_matrices, const void* arm_world,
                                    int64_t f, MiyuraRigError* err) noexcept {
    double A[4][4]{}, ta_rel[3]{};
    const bool use_arm = (s->cfg.input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE);
    if (use_arm) {
        double s_frame = 1.0;
        uint32_t acode = validate_arm_world_d(s->conv, arm_world, A, ta_rel, s_frame);
        if (acode != CODE_NONE) return set_err_noalloc(err, acode, OBJ_FRAME, -1, f);
        // 本帧均匀缩放须与建模期声明值一致（相对容差 1e-3）
        if (std::fabs(s_frame - s->armature_scale) > 1e-3 * s->armature_scale)
            return set_err_noalloc(err, CODE_SCALE_MISMATCH, OBJ_FRAME, -1, f);
    }
    const size_t elem_bytes = s->conv.element_type == MIYURA_RIG_ELEMENT_FLOAT64 ? sizeof(double) : sizeof(float);
    const size_t mat_stride = 16u * elem_bytes;
    const char* raw_mats = static_cast<const char*>(in_matrices);
    for (uint32_t b = 0; b < s->skeleton_bone_count; ++b) {
        const void* src = raw_mats + static_cast<size_t>(b) * mat_stride;
        float* dst = &s->core_bone_mats[static_cast<size_t>(b) * 16u];
        uint32_t bcode = use_arm ? convert_armature_matrix_fast(s->conv, A, ta_rel, src, dst)
                                 : convert_matrix_fast(s->conv, src, dst);
        if (bcode != CODE_NONE) {
            return set_err_noalloc(err, bcode, OBJ_BONE, static_cast<int32_t>(b), f, static_cast<int32_t>(b),
                                   s->bone_names[b].c_str());
        }
    }

    // 组装核心紧凑父矩阵与碰撞骨表
    for (uint32_t k = 0; k < s->external_parent_count; ++k) {
        int32_t pb = s->external_parents[k];
        if (pb < 0) {
            std::memset(&s->core_ext_parents[k], 0, sizeof(MiyuraMat4x4));
            s->core_ext_parents[k].m[0] = s->core_ext_parents[k].m[5] = s->core_ext_parents[k].m[10] =
                s->core_ext_parents[k].m[15] = 1.0f;
        } else {
            std::memcpy(s->core_ext_parents[k].m, &s->core_bone_mats[static_cast<size_t>(pb) * 16u],
                        sizeof(MiyuraMat4x4));
        }
    }
    for (uint32_t j = 0; j < s->collision_bone_count; ++j) {
        uint32_t cb = s->collision_bones[j];
        s->core_coll_bones[j].bone_id = j;
        std::memcpy(s->core_coll_bones[j].transform.m, &s->core_bone_mats[static_cast<size_t>(cb) * 16u],
                    sizeof(MiyuraMat4x4));
    }

    return MIYURA_RIG_OK;
}

// ------------------------------------------------------------------ 核心调用与风覆盖填充
MiyuraStatus invoke_core(MiyuraRigSession* s, int64_t frame_idx, float core_dt, const MiyuraVec3& role_wind,
                         uint8_t force_teleport, uint8_t reset_mode, uint8_t enable_turbulence, uint8_t wind_sec,
                         const MiyuraMat4x4* ext_parents, const MiyuraBoneTransform* coll_bones,
                         uint32_t* out_substeps, const uint8_t* x10_data = nullptr, uint8_t pause = 0,
                         uint8_t skip = 0, float mc_frame = 0.0f) noexcept {
    const float wind_k = wind_sec ? (kWindPresetRefHz / s->cfg.ref_frame_rate_hz) : 1.0f;
    // X10 每帧块（块自带 struct_size = 总字节数）
    MiyuraExtensionFrameBlock x10_fb{};
    if (x10_data) {
        uint32_t nbytes = 0;
        std::memcpy(&nbytes, x10_data, 4);
        x10_fb.struct_size = sizeof(MiyuraExtensionFrameBlock);
        x10_fb.extension_id = 10u;
        x10_fb.data_bytes = nbytes;
        x10_fb.data = x10_data;
    }
    for (uint32_t c = 0; c < s->chain_count; ++c) {
        MiyuraChainFrameControl& ctl = s->core_chain_ctls[c];
        if (enable_turbulence && s->chain_has_wind[c]) {
            const float base[3] = {role_wind.x, role_wind.y, role_wind.z};
            float w_out[3]{};
            wind_sample_k(s->chain_wind_params[c], c, static_cast<uint32_t>(frame_idx), wind_k, base, w_out);
            s->core_chain_winds[c] = {w_out[0], w_out[1], w_out[2]};
            ctl.wind_override = s->core_chain_winds[c];
            ctl.has_wind_override = 1;
        } else {
            ctl.wind_override = {0.0f, 0.0f, 0.0f};
            ctl.has_wind_override = 0;
        }
        ctl.reset_mode = reset_mode;
        // 逐链覆盖优先，否则取帧级值（核心只对 move_cancel == -1 的链起作用）
        ctl.move_cancel_override = s->chain_mc_override[c] >= 0.0f ? s->chain_mc_override[c] : mc_frame;
        if (reset_mode == MIYURA_RESET_POSE_LIST) {
            ctl.reset_pose_count = s->chain_rest_counts[c];
            ctl.reset_poses = &s->core_rest_poses[s->chain_rest_offsets[c]];
        } else {
            ctl.reset_pose_count = 0;
            ctl.reset_poses = nullptr;
        }
    }

    MiyuraFrameOutput core_out{};
    core_out.struct_size = sizeof(MiyuraFrameOutput);
    core_out.node_capacity = s->total_node_count;
    core_out.terminal_capacity = s->total_terminal_count;
    core_out.node_positions = s->core_out_pos.data();
    core_out.node_matrices_unscaled = s->core_out_mu.data();
    core_out.node_matrices_scaled = s->core_out_ms.data();
    core_out.terminal_matrices_unscaled = s->total_terminal_count > 0 ? s->core_out_tu.data() : nullptr;
    core_out.terminal_matrices_scaled = s->total_terminal_count > 0 ? s->core_out_ts.data() : nullptr;

    MiyuraStatus st = MIYURA_OK;
    if (s->cfg.time_policy == MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
        MiyuraFrameInput in{};
        in.struct_size = sizeof(MiyuraFrameInput);
        in.frame_index = s->core_completed_steps + 1u;
        in.dt = core_dt;
        in.role_wind = role_wind;
        in.external_parent_count = s->external_parent_count;
        in.chain_count = s->chain_count;
        in.collision_bone_count = s->collision_bone_count;
        in.external_parent_transforms = s->external_parent_count > 0 ? ext_parents : nullptr;
        in.chains = s->core_chain_ctls.data();
        in.collision_bones = s->collision_bone_count > 0 ? coll_bones : nullptr;
        in.extension_frame_count = x10_data ? 1u : 0u;
        in.extension_frames = x10_data ? &x10_fb : nullptr;
        in.pause = pause;
        in.skip = skip;
        in.dynamic_collider_count = s->dyn_count;
        in.dynamic_colliders = s->dyn_count > 0 ? s->dyn.data() : nullptr;
        st = miyura_step(s->inst, &in, &core_out);
        if (st == MIYURA_OK && out_substeps) *out_substeps = 1u;
    } else {
        MiyuraTimeAdvanceInput in{};
        in.struct_size = sizeof(MiyuraTimeAdvanceInput);
        in.force_teleport_reset = force_teleport;
        in.role_wind = role_wind;
        in.external_parent_count = s->external_parent_count;
        in.chain_count = s->chain_count;
        in.collision_bone_count = s->collision_bone_count;
        in.external_parent_transforms = s->external_parent_count > 0 ? ext_parents : nullptr;
        in.chains = s->core_chain_ctls.data();
        in.collision_bones = s->collision_bone_count > 0 ? coll_bones : nullptr;
        in.extension_frame_count = x10_data ? 1u : 0u;
        in.extension_frames = x10_data ? &x10_fb : nullptr;
        in.pause = pause;
        in.skip = skip;
        in.dynamic_collider_count = s->dyn_count;
        in.dynamic_colliders = s->dyn_count > 0 ? s->dyn.data() : nullptr;
        uint32_t subs = 0;
        st = miyura_advance_time(s->inst, core_dt, &in, &core_out, &subs);
        if (st == MIYURA_OK && out_substeps) *out_substeps = subs;
    }
    return st;
}

// ------------------------------------------------------------------ 输出投影、混合与 FK 诊断
void project_and_blend(MiyuraRigSession* s, float blend_weight, float* out_local_quats, float* out_local_pos,
                       float& out_max_fk_err, int32_t& out_max_fk_chain) noexcept {
    out_max_fk_err = 0.0f;
    out_max_fk_chain = -1;
    const HostConvention& conv = s->conv;
    const bool need_pos = (out_local_pos != nullptr);
    const bool rel_own_rest = (conv.output_rotation_ref == MIYURA_RIG_OUTPUT_REL_OWN_REST);
    const double w = static_cast<double>(blend_weight);
    const double w_inv = 1.0 - w;

    for (uint32_t idx = 0; idx < s->output_bone_count; ++idx) {
        const uint32_t slot_i = s->slot_topo_order[idx];
        const MiyuraRigOutputSlot& sl = s->output_slots[slot_i];
        const uint32_t b = sl.bone;
        const int32_t p = s->bone_parents[b];
        const int32_t ps = s->slot_parent_slot[slot_i];

        // 1. 权威空间物理世界矩阵：M_phys = node_matrix * node_to_bone
        double node_m[16], n2b[16];
        mat_f32_to_d((s->has_orient ? s->core_out_ms : s->core_out_mu)[sl.flat_node].m, node_m);
        mat_f32_to_d(sl.node_to_bone, n2b);
        double* M_phys = s->phys_slot_mats[slot_i].data();
        mat_mul_d(node_m, n2b, M_phys);

        // 2. 动画矩阵与父矩阵
        double M_anim[16];
        mat_f32_to_d(&s->core_bone_mats[static_cast<size_t>(b) * 16u], M_anim);

        double M_parent_phys[16], M_parent_anim[16], M_parent_fk[16];
        if (p < 0) {
            mat_identity_d(M_parent_phys);
            mat_identity_d(M_parent_anim);
            mat_identity_d(M_parent_fk);
        } else {
            mat_f32_to_d(&s->core_bone_mats[static_cast<size_t>(p) * 16u], M_parent_anim);
            if (ps >= 0) {
                std::memcpy(M_parent_phys, s->phys_slot_mats[static_cast<size_t>(ps)].data(), sizeof M_parent_phys);
                std::memcpy(M_parent_fk, s->fk_slot_mats[static_cast<size_t>(ps)].data(), sizeof M_parent_fk);
            } else {
                std::memcpy(M_parent_phys, M_parent_anim, sizeof M_parent_phys);
                std::memcpy(M_parent_fk, M_parent_anim, sizeof M_parent_fk);
            }
        }

        // 输入动画相对父局部位置（供 FK 重建及 w < 1 位置混合）
        double t_anim_in_parent[3];
        if (p >= 0) {
            double p_anim_b[3] = {M_anim[3], M_anim[7], M_anim[11]};
            inv_point_d(M_parent_anim, p_anim_b, t_anim_in_parent);
        } else {
            t_anim_in_parent[0] = M_anim[3];
            t_anim_in_parent[1] = M_anim[7];
            t_anim_in_parent[2] = M_anim[11];
        }

        // 3. 纯物理局部旋转与位置
        double R_phys_local[3][3], R_phys_core[3][3], R_phys_host[3][3];
        mat3_mul_transpose_left(M_parent_phys, M_phys, R_phys_local);
        if (rel_own_rest) {
            mat3_mul_d(s->slot_rest_rel_rot_inv[slot_i].data(), R_phys_local, R_phys_core);
        } else {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) R_phys_core[r][c] = R_phys_local[r][c];
        }
        conjugate_inv_3x3_d(conv, R_phys_core, R_phys_host);
        QuatD q_phys = quat_from_mat3_d(R_phys_host);

        double p_phys_host[3]{};
        if (need_pos) {
            double t_in_parent[3];
            if (p >= 0) {
                double p_phys_b[3] = {M_phys[3], M_phys[7], M_phys[11]};
                inv_point_d(M_parent_phys, p_phys_b, t_in_parent);
            } else {
                t_in_parent[0] = M_phys[3];
                t_in_parent[1] = M_phys[7];
                t_in_parent[2] = M_phys[11];
            }
            if (rel_own_rest) {
                const double* trr = s->slot_rest_rel_pos[slot_i].data();
                const double* rr_inv = s->slot_rest_rel_rot_inv[slot_i].data();
                double diff[3] = {t_in_parent[0] - trr[0], t_in_parent[1] - trr[1], t_in_parent[2] - trr[2]};
                double t_core[3];
                for (int r = 0; r < 3; ++r)
                    t_core[r] = ((rr_inv[3 * r + 0] * diff[0]) + (rr_inv[3 * r + 1] * diff[1])) +
                                (rr_inv[3 * r + 2] * diff[2]);
                core_vec_to_host_d(conv, s->out_unit, t_core, p_phys_host);
            } else {
                core_vec_to_host_d(conv, s->out_unit, t_in_parent, p_phys_host);
                if (p < 0) {
                    for (int k = 0; k < 3; ++k) p_phys_host[k] += conv.origin[k];
                }
            }
        }

        // 4. 若 w < 1，计算输入动画局部四元数与位置
        QuatD q_anim{1.0, 0.0, 0.0, 0.0};
        double p_anim_host[3]{};
        if (blend_weight < 1.0f) {
            double R_anim_local[3][3], R_anim_core[3][3], R_anim_host[3][3];
            mat3_mul_transpose_left(M_parent_anim, M_anim, R_anim_local);
            if (rel_own_rest) {
                mat3_mul_d(s->slot_rest_rel_rot_inv[slot_i].data(), R_anim_local, R_anim_core);
            } else {
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) R_anim_core[r][c] = R_anim_local[r][c];
            }
            conjugate_inv_3x3_d(conv, R_anim_core, R_anim_host);
            q_anim = quat_from_mat3_d(R_anim_host);
            if (need_pos) {
                if (rel_own_rest) {
                    const double* trr = s->slot_rest_rel_pos[slot_i].data();
                    const double* rr_inv = s->slot_rest_rel_rot_inv[slot_i].data();
                    double diff[3] = {t_anim_in_parent[0] - trr[0], t_anim_in_parent[1] - trr[1],
                                      t_anim_in_parent[2] - trr[2]};
                    double t_core[3];
                    for (int r = 0; r < 3; ++r)
                        t_core[r] = ((rr_inv[3 * r + 0] * diff[0]) + (rr_inv[3 * r + 1] * diff[1])) +
                                    (rr_inv[3 * r + 2] * diff[2]);
                    core_vec_to_host_d(conv, s->out_unit, t_core, p_anim_host);
                } else {
                    core_vec_to_host_d(conv, s->out_unit, t_anim_in_parent, p_anim_host);
                    if (p < 0) {
                        for (int k = 0; k < 3; ++k) p_anim_host[k] += conv.origin[k];
                    }
                }
            }
        }

        // 5. 混合（w == 1 直出纯物理，w == 0 直出纯动画，否则带符号修正 nlerp）
        float q_out_wxyz[4];
        if (blend_weight == 1.0f) {
            finalize_quat_f32(q_phys, q_out_wxyz);
            if (need_pos) {
                for (int k = 0; k < 3; ++k) out_local_pos[static_cast<size_t>(slot_i) * 3u + k] = to_f32(p_phys_host[k]);
            }
        } else if (blend_weight == 0.0f) {
            finalize_quat_f32(q_anim, q_out_wxyz);
            if (need_pos) {
                for (int k = 0; k < 3; ++k) out_local_pos[static_cast<size_t>(slot_i) * 3u + k] = to_f32(p_anim_host[k]);
            }
        } else {
            double dot = (((q_anim.w * q_phys.w) + (q_anim.x * q_phys.x)) + (q_anim.y * q_phys.y)) +
                         (q_anim.z * q_phys.z);
            QuatD qp = q_phys;
            if (dot < 0.0) {
                qp.w = -qp.w;
                qp.x = -qp.x;
                qp.y = -qp.y;
                qp.z = -qp.z;
            }
            QuatD qb{w_inv * q_anim.w + w * qp.w, w_inv * q_anim.x + w * qp.x,
                     w_inv * q_anim.y + w * qp.y, w_inv * q_anim.z + w * qp.z};
            qb = canonicalize_quat_d(qb);
            finalize_quat_f32(qb, q_out_wxyz);
            if (need_pos) {
                for (int k = 0; k < 3; ++k)
                    out_local_pos[static_cast<size_t>(slot_i) * 3u + k] =
                        to_f32(w_inv * p_anim_host[k] + w * p_phys_host[k]);
            }
        }
        write_quat_ordered(conv.quat_order, q_out_wxyz, &out_local_quats[static_cast<size_t>(slot_i) * 4u]);

        // 6. 诊断：仅写旋转时的 FK 重建与核心节点位置偏差
        double R_out_host[3][3], R_out_core[3][3], R_fk_local[3][3], R_fk_world[3][3];
        mat3_from_quat_d(q_out_wxyz, R_out_host);
        conjugate_fwd_3x3_d(conv, R_out_host, R_out_core);
        if (rel_own_rest) {
            mat3_mul_d(s->slot_rest_rel_rot[slot_i].data(), R_out_core, R_fk_local);
        } else {
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) R_fk_local[r][c] = R_out_core[r][c];
        }
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                R_fk_world[r][c] = ((M_parent_fk[4 * r + 0] * R_fk_local[0][c]) +
                                    (M_parent_fk[4 * r + 1] * R_fk_local[1][c])) +
                                   (M_parent_fk[4 * r + 2] * R_fk_local[2][c]);
        double t_fk_world[3];
        for (int r = 0; r < 3; ++r)
            t_fk_world[r] = M_parent_fk[4 * r + 3] +
                            (((M_parent_fk[4 * r + 0] * t_anim_in_parent[0]) +
                              (M_parent_fk[4 * r + 1] * t_anim_in_parent[1])) +
                             (M_parent_fk[4 * r + 2] * t_anim_in_parent[2]));

        double* M_fk = s->fk_slot_mats[slot_i].data();
        for (int r = 0; r < 3; ++r) {
            M_fk[4 * r + 0] = R_fk_world[r][0];
            M_fk[4 * r + 1] = R_fk_world[r][1];
            M_fk[4 * r + 2] = R_fk_world[r][2];
            M_fk[4 * r + 3] = t_fk_world[r];
        }
        M_fk[12] = M_fk[13] = M_fk[14] = 0.0;
        M_fk[15] = 1.0;

        const MiyuraVec3& np = s->core_out_pos[sl.flat_node];
        double dx = t_fk_world[0] - static_cast<double>(np.x);
        double dy = t_fk_world[1] - static_cast<double>(np.y);
        double dz = t_fk_world[2] - static_cast<double>(np.z);
        float err_m = static_cast<float>(std::sqrt(((dx * dx) + (dy * dy)) + (dz * dz)));
        if (err_m > out_max_fk_err) {
            out_max_fk_err = err_m;
            out_max_fk_chain = static_cast<int32_t>(sl.model_chain);
        }
    }
}

// ------------------------------------------------------------------ 单帧执行（online 与 offline 共用，零堆分配）
MiyuraRigStatus step_one_frame(MiyuraRigSession* s, const void* in_matrices, const void* arm_world,
                               const MiyuraRigFrameInfo* frame_info, float* out_local_quats, float* out_local_pos,
                               MiyuraRigFrameStats* stats_out, MiyuraRigError* err) noexcept {
    // 先校验 frame_info 大小与数值（不分配任何内存）
    if (frame_info->struct_size < MIYURA_RIG_FRAME_INFO_SIZE_V10 ||
        (frame_info->struct_size > MIYURA_RIG_FRAME_INFO_SIZE_V10 && frame_info->struct_size < sizeof(MiyuraRigFrameInfo))) {
        int64_t fidx = (frame_info->struct_size >= 16) ? frame_info->frame_index : -1;
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, fidx);
    }
    const int64_t f = frame_info->frame_index;
    // 1.5 尾部（旧 40 字节布局按 0）
    const bool fi_tail = frame_info->struct_size >= sizeof(MiyuraRigFrameInfo);
    const float mc_frame = fi_tail ? norm_zero_f(frame_info->move_cancel_override) : 0.0f;
    const uint32_t core_ff = fi_tail ? frame_info->core_frame_flags : 0u;
    if (!std::isfinite(mc_frame) || !(mc_frame >= 0.0f && mc_frame <= 1.0f))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);
    if ((core_ff & ~(MIYURA_RIG_CORE_FRAME_PAUSE | MIYURA_RIG_CORE_FRAME_SKIP)) != 0u)
        return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_FRAME, -1, f);
    const uint8_t core_pause = (core_ff & MIYURA_RIG_CORE_FRAME_PAUSE) ? 1u : 0u;
    const uint8_t core_skip = (core_ff & MIYURA_RIG_CORE_FRAME_SKIP) ? 1u : 0u;
    if ((frame_info->flags & ~31u) != 0u) return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_FRAME, -1, f);
    if (!std::isfinite(frame_info->dt_seconds) || !(frame_info->dt_seconds >= 0.0f))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);
    const bool use_ts = (frame_info->flags & MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE) != 0u;
    if (use_ts && (!std::isfinite(frame_info->time_scale) || !(frame_info->time_scale >= 0.0f)))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);
    for (int k = 0; k < 3; ++k)
        if (!std::isfinite(frame_info->global_wind[k]))
            return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);
    if (!std::isfinite(frame_info->blend_weight) || !(frame_info->blend_weight >= 0.0f && frame_info->blend_weight <= 1.0f))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);

    const float eff_ts = use_ts ? frame_info->time_scale : s->cfg.default_time_scale;
    float scaled_dt = (eff_ts == 0.0f || frame_info->dt_seconds == 0.0f) ? 0.0f : (frame_info->dt_seconds * eff_ts);
    scaled_dt = norm_zero_f(scaled_dt);
    if (!std::isfinite(scaled_dt)) return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);

    const bool need_force_reset = (frame_info->flags & MIYURA_RIG_FRAME_FLAG_FORCE_RESET) != 0u;
    const bool grid = (frame_info->flags & MIYURA_RIG_FRAME_FLAG_GRID_STEP) != 0u;
    const uint8_t wind_sec = (frame_info->flags & MIYURA_RIG_FRAME_FLAG_WIND_PER_SECOND) != 0u ? 1u : 0u;
    // GRID_STEP 只在策略 1 下有意义：每次调用恰为一个参考步（h = time_scale，默认 1）
    if (grid && s->cfg.time_policy != MIYURA_RIG_TIME_POLICY_MANUAL_ONLY)
        return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_FRAME, -1, f);
    float core_dt = scaled_dt;
    if (grid) {
        core_dt = need_force_reset ? 0.0f : norm_zero_f(eff_ts);
    } else if (s->cfg.time_policy == MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
        if (need_force_reset) {
            core_dt = 0.0f;
        } else {
            core_dt = (scaled_dt == 0.0f) ? 0.0f : (scaled_dt * s->cfg.ref_frame_rate_hz);
            core_dt = norm_zero_f(core_dt);
            if (!std::isfinite(core_dt)) return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);
        }
    }

    double gw_d[3] = {frame_info->global_wind[0], frame_info->global_wind[1], frame_info->global_wind[2]};
    double rw_d[3]{};
    convert_dir_d(s->conv, gw_d, rw_d);
    const MiyuraVec3 role_wind{to_f32(rw_d[0]), to_f32(rw_d[1]), to_f32(rw_d[2])};
    if (!std::isfinite(role_wind.x) || !std::isfinite(role_wind.y) || !std::isfinite(role_wind.z))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, f);

    const uint8_t enable_turb = (frame_info->flags & MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE) != 0u ? 1u : 0u;
    if (enable_turb) {
        const float wind_vk = wind_sec ? (kWindPresetRefHz / s->cfg.ref_frame_rate_hz) : 1.0f;
        for (uint32_t c = 0; c < s->chain_count; ++c) {
            if (!s->chain_has_wind[c]) continue;
            const WindParams& wp = s->chain_wind_params[c];
            if (f < 0 || f > static_cast<int64_t>(kMaxWindFrame))
                return set_err_noalloc(err, CODE_BAD_WIND_PARAM, OBJ_FRAME, static_cast<int32_t>(c), f);
            float last_pos = static_cast<float>(f) * (wp.frequency * wind_vk);
            if (!(last_pos + 1024.0f <= kMaxWindPosition))
                return set_err_noalloc(err, CODE_BAD_WIND_PARAM, OBJ_FRAME, static_cast<int32_t>(c), f);
            const float rw[3] = {role_wind.x, role_wind.y, role_wind.z};
            for (int a = 0; a < 3; ++a)
                if (!std::isfinite(rw[a] + wp.amplitude) || !std::isfinite(rw[a] - wp.amplitude))
                    return set_err_noalloc(err, CODE_BAD_WIND_PARAM, OBJ_FRAME, static_cast<int32_t>(c), f);
        }
    }

    // 判定时间不连续与快照缓存模式
    enum StepMode { MODE_SEQ, MODE_RESET_FROM_INIT, MODE_CACHE_FIRST, MODE_CACHE_REPLAY, MODE_CACHE_REANCHOR };
    StepMode mode = MODE_SEQ;
    int32_t best_snap_idx = -1;
    uint32_t replayed = 0;

    if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_RESET) {
        if (!s->has_last_frame) {
            mode = need_force_reset ? MODE_RESET_FROM_INIT : MODE_SEQ;
        } else if (f != s->last_frame_index + 1 || need_force_reset) {
            mode = MODE_RESET_FROM_INIT;
        }
    } else {
        if (!s->has_last_frame) {
            mode = MODE_CACHE_FIRST;
        } else if (need_force_reset) {
            const int64_t hist_max = s->hist_count > 0 ? (s->hist_min_frame + static_cast<int64_t>(s->hist_count - 1u)) : 0;
            if (s->hist_count > 0 && f >= s->hist_min_frame && f <= hist_max + 1) mode = MODE_RESET_FROM_INIT;
            else mode = MODE_CACHE_REANCHOR;
        } else if (f == s->last_frame_index + 1) {
            mode = MODE_SEQ;
        } else {
            const int64_t hist_max = s->hist_count > 0 ? (s->hist_min_frame + static_cast<int64_t>(s->hist_count - 1u)) : 0;
            if (s->hist_count > 0 && f <= hist_max + 1) best_snap_idx = find_best_snapshot(s, f);
            if (best_snap_idx >= 0) {
                mode = MODE_CACHE_REPLAY;
                replayed = static_cast<uint32_t>(f - s->snapshots[static_cast<size_t>(best_snap_idx)].frame_index);
            } else {
                return set_err_noalloc(err, CODE_CACHE_MISS, OBJ_SESSION, -1, f);
            }
        }
    }

    // 校验并转换宿主输入矩阵（失败时绝不改动核心或输出）
    {
        const MiyuraRigStatus pst = convert_pose_inputs(s, in_matrices, arm_world, f, err);
        if (pst != MIYURA_RIG_OK) return pst;
    }

    // 判定 SNAPSHOT_CACHE 是否需要为本帧保存 pre-f 快照
    bool should_save_snap = false;
    if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
        if (mode == MODE_CACHE_FIRST || mode == MODE_CACHE_REANCHOR) {
            should_save_snap = true;
        } else {
            const uint64_t delta_f = static_cast<uint64_t>(f - s->snap_anchor_frame);
            if (delta_f % s->cfg.snapshot_interval == 0u && !snapshot_exists_at(s, f)) should_save_snap = true;
        }
    }

    // 在改写核心状态（回放 / 重置 / 预存快照）之前保存原子回滚备份
    const bool pre_modify_core =
        (mode == MODE_RESET_FROM_INIT || mode == MODE_CACHE_REPLAY || mode == MODE_CACHE_REANCHOR);
    bool backed_up = false;
    if (pre_modify_core) {
        if (miyura_save_state(s->inst, s->rollback_blob.data(), s->state_bytes) != MIYURA_OK)
            return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f);
        s->rollback_completed_steps = s->core_completed_steps;
        backed_up = true;
    }

    auto restore_backup = [&]() {
        if (backed_up) {
            miyura_load_state(s->inst, s->rollback_blob.data(), s->state_bytes);
            s->core_completed_steps = s->rollback_completed_steps;
        }
    };

    if (mode == MODE_RESET_FROM_INIT || mode == MODE_CACHE_REANCHOR) {
        MiyuraStatus lst = miyura_load_state(s->inst, s->initial_state_blob.data(), s->state_bytes);
        if (lst != MIYURA_OK) {
            restore_backup();
            return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f, -1, nullptr, lst);
        }
        s->core_completed_steps = 0;
    } else if (mode == MODE_CACHE_REPLAY) {
        const SnapshotSlot& sn = s->snapshots[static_cast<size_t>(best_snap_idx)];
        const uint8_t* blob = &s->snapshot_pool[static_cast<size_t>(best_snap_idx) * s->state_bytes];
        MiyuraStatus lst = miyura_load_state(s->inst, blob, s->state_bytes);
        if (lst != MIYURA_OK) {
            restore_backup();
            return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f, -1, nullptr, lst);
        }
        s->core_completed_steps = sn.completed_steps;
        for (int64_t r = sn.frame_index; r < f; ++r) {
            const uint32_t rslot = hist_slot_of(s, r);
            const HistoryMeta& hm = s->history_meta[rslot];
            if (hm.force_teleport == 1u) {
                miyura_load_state(s->inst, s->initial_state_blob.data(), s->state_bytes);
                s->core_completed_steps = 0;
            }
            const MiyuraMat4x4* rext =
                s->external_parent_count > 0 ? &s->history_ext[static_cast<size_t>(rslot) * s->external_parent_count] : nullptr;
            if (s->collision_bone_count > 0) {
                const MiyuraMat4x4* rcoll = &s->history_coll[static_cast<size_t>(rslot) * s->collision_bone_count];
                for (uint32_t j = 0; j < s->collision_bone_count; ++j) {
                    s->core_coll_bones[j].bone_id = j;
                    s->core_coll_bones[j].transform = rcoll[j];
                }
            }
            uint32_t unused_sub = 0;
            MiyuraStatus rst =
                invoke_core(s, hm.frame_index, hm.dt_eff, hm.role_wind, hm.force_teleport, hm.reset_mode,
                            hm.enable_turbulence, hm.wind_sec, rext, s->core_coll_bones.data(), &unused_sub,
                            hm.x10_present ? &s->history_x10[static_cast<size_t>(rslot) * s->x10_stride] : nullptr,
                            hm.pause, hm.skip, hm.mc_override);
            if (rst != MIYURA_OK) {
                restore_backup();
                return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f, -1, nullptr, rst);
            }
            if (!hm.skip) ++s->core_completed_steps;
            // 重演完成后恢复当前帧碰撞骨矩阵（上面复用 core_coll_bones）
        }
        if (replayed > 0 && s->collision_bone_count > 0) {
            for (uint32_t j = 0; j < s->collision_bone_count; ++j) {
                uint32_t cb = s->collision_bones[j];
                s->core_coll_bones[j].bone_id = j;
                std::memcpy(s->core_coll_bones[j].transform.m, &s->core_bone_mats[static_cast<size_t>(cb) * 16u],
                            sizeof(MiyuraMat4x4));
            }
        }
    }

    // 保存 pre-f 快照（成功后再提交进快照池，确保失败时 snapshots_ 原子不变）
    uint64_t pre_f_completed_steps = s->core_completed_steps;
    uint8_t* pre_f_snap_buf = nullptr;
    if (should_save_snap) {
        if (s->core_completed_steps == 0) {
            pre_f_snap_buf = s->initial_state_blob.data();
        } else if (!pre_modify_core) {
            if (miyura_save_state(s->inst, s->rollback_blob.data(), s->state_bytes) != MIYURA_OK)
                return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f);
            s->rollback_completed_steps = s->core_completed_steps;
            backed_up = true;
            pre_f_snap_buf = s->rollback_blob.data();
        } else {
            // pre_modify_core 已有 rollback_blob 备份，用快照池末尾暂存槽（索引 max_snapshots）存 pre-f
            pre_f_snap_buf = &s->snapshot_pool[static_cast<size_t>(s->cfg.max_snapshots) * s->state_bytes];
            if (miyura_save_state(s->inst, pre_f_snap_buf, s->state_bytes) != MIYURA_OK) {
                restore_backup();
                return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f);
            }
        }
    }

    // 判定本帧核心重置与瞬移标志
    // 未步进时做过预热（且本帧未回到初始状态）：首帧不再发 reset_mode = 2，以免覆盖预热结果
    //   核心延迟预热待消费时同理：不允许与 reset_mode = 2 同帧，首帧从核心初始（静止）状态起步
    int32_t pending_dw = 0;
    if (miyura_get_deferred_warmup(s->inst, &pending_dw) != MIYURA_OK) pending_dw = 0;
    const bool keep_warm = (s->warmed_pending || pending_dw > 0) && !need_force_reset && mode != MODE_RESET_FROM_INIT &&
                           mode != MODE_CACHE_REANCHOR && mode != MODE_CACHE_REPLAY;
    const uint8_t target_reset =
        ((s->core_completed_steps == 0u && !keep_warm) || need_force_reset) ? MIYURA_RESET_POSE_LIST : MIYURA_RESET_NONE;
    const uint8_t target_force_tp = need_force_reset ? 1u : 0u;

    // 预先检测是否会触发核心阈值瞬移，供 stats.reset_triggered 如实报告
    bool threshold_teleport = false;
    if (!need_force_reset && s->cfg.time_policy != MIYURA_RIG_TIME_POLICY_MANUAL_ONLY &&
        (s->cfg.teleport_distance_threshold > 0.0f || s->cfg.teleport_angle_threshold_rad > 0.0f) &&
        s->core_completed_steps > 0u) {
        const MiyuraMat4x4* prev_ext = nullptr;
        if (mode == MODE_SEQ && s->has_last_frame) {
            // 若开启缓存从历史读前一帧外部父变换，否则在 RESET 模式下仅作保守参考
            if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE && s->hist_count > 0 &&
                (f - 1) >= s->hist_min_frame) {
                uint32_t ps = hist_slot_of(s, f - 1);
                if (s->external_parent_count > 0)
                    prev_ext = &s->history_ext[static_cast<size_t>(ps) * s->external_parent_count];
            }
        } else if (mode == MODE_CACHE_REPLAY && s->hist_count > 0 && (f - 1) >= s->hist_min_frame) {
            uint32_t ps = hist_slot_of(s, f - 1);
            if (s->external_parent_count > 0)
                prev_ext = &s->history_ext[static_cast<size_t>(ps) * s->external_parent_count];
        }
        if (prev_ext) {
            const float d_thr = s->cfg.teleport_distance_threshold;
            const float th_thr = s->cfg.teleport_angle_threshold_rad;
            const float tr_thr = th_thr > 0.0f ? (1.0f + (2.0f * miyura::cos_f32(th_thr))) : 0.0f;
            for (uint32_t k = 0; k < s->external_parent_count && !threshold_teleport; ++k) {
                const float* a = s->core_ext_parents[k].m;
                const float* b = prev_ext[k].m;
                if (d_thr > 0.0f) {
                    float dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
                    float q = ((dx * dx) + (dy * dy)) + (dz * dz);
                    if (q > (d_thr * d_thr)) threshold_teleport = true;
                }
                if (th_thr > 0.0f) {
                    float r0 = ((b[0] * a[0]) + (b[1] * a[1])) + (b[2] * a[2]);
                    float r1 = ((b[4] * a[4]) + (b[5] * a[5])) + (b[6] * a[6]);
                    float r2 = ((b[8] * a[8]) + (b[9] * a[9])) + (b[10] * a[10]);
                    float tr = (r0 + r1) + r2;
                    if (tr < tr_thr) threshold_teleport = true;
                }
            }
        }
    }

    // 执行核心步进 / 时间适配推进
    uint32_t substeps = 0;
    MiyuraStatus cst = invoke_core(s, f, core_dt, role_wind, target_force_tp, target_reset, enable_turb, wind_sec,
                                   s->core_ext_parents.data(), s->core_coll_bones.data(), &substeps,
                                   s->x10_pending ? s->x10_block.data() : nullptr, core_pause, core_skip, mc_frame);
    if (cst != MIYURA_OK) {
        restore_backup();
        return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, f, -1, nullptr, cst);
    }
    if (!core_skip) {
        ++s->core_completed_steps;
        s->warmed_pending = false;
    }

    // 投影与混合写出输出
    float max_fk_err = 0.0f;
    int32_t max_fk_chain = -1;
    project_and_blend(s, frame_info->blend_weight, out_local_quats, out_local_pos, max_fk_err, max_fk_chain);

    // 提交会话帧历史与快照池
    if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
        if (mode == MODE_CACHE_FIRST || mode == MODE_CACHE_REANCHOR) {
            for (auto& sn : s->snapshots) sn.valid = false;
            s->has_snap_anchor = true;
            s->snap_anchor_frame = f;
            s->hist_min_frame = f;
            s->hist_head = 0;
            s->hist_count = 0;
        }
        if (should_save_snap && pre_f_snap_buf) {
            uint32_t sslot = pick_snapshot_slot(s);
            std::memcpy(&s->snapshot_pool[static_cast<size_t>(sslot) * s->state_bytes], pre_f_snap_buf, s->state_bytes);
            s->snapshots[sslot].frame_index = f;
            s->snapshots[sslot].completed_steps = pre_f_completed_steps;
            s->snapshots[sslot].valid = true;
        }

        HistoryMeta hm{};
        hm.frame_index = f;
        hm.dt_eff = core_dt;
        hm.role_wind = role_wind;
        hm.force_teleport = target_force_tp;
        hm.reset_mode = target_reset;
        hm.enable_turbulence = enable_turb;
        hm.wind_sec = wind_sec;
        hm.x10_present = s->x10_pending ? 1u : 0u;
        hm.pause = core_pause;
        hm.skip = core_skip;
        hm.mc_override = mc_frame;
        hm.valid = 1;

        const int64_t hist_max = s->hist_count > 0 ? (s->hist_min_frame + static_cast<int64_t>(s->hist_count - 1u)) : (f - 1);
        if (s->hist_count > 0 && f <= hist_max) {
            uint32_t hslot = hist_slot_of(s, f);
            if (!history_entry_equals(s, hslot, hm, s->core_ext_parents.data(), s->core_coll_bones.data())) {
                write_history_slot(s, hslot, hm, s->core_ext_parents.data(), s->core_coll_bones.data());
                s->hist_count = static_cast<uint32_t>(f - s->hist_min_frame + 1);
                invalidate_snapshots_after(s, f);
            }
        } else {
            uint32_t hslot = 0;
            if (s->hist_count < s->cfg.history_capacity) {
                hslot = (s->hist_head + s->hist_count) % s->cfg.history_capacity;
                ++s->hist_count;
            } else {
                hslot = s->hist_head;
                s->hist_head = (s->hist_head + 1u) % s->cfg.history_capacity;
                ++s->hist_min_frame;
                invalidate_snapshots_before(s, s->hist_min_frame);
            }
            write_history_slot(s, hslot, hm, s->core_ext_parents.data(), s->core_coll_bones.data());
        }
    }

    s->has_last_frame = true;
    s->last_frame_index = f;
    s->x10_pending = false;  // X10 待用块一次性消费（仅成功帧）
    clear_one_shot_inputs(s);  // ONE_SHOT 输入只用一次（仅成功帧）

    if (stats_out) {
        stats_out->max_fk_head_error = max_fk_err;
        stats_out->max_fk_error_chain = max_fk_chain;
        stats_out->executed_substeps = substeps;
        stats_out->reset_triggered = (target_reset != MIYURA_RESET_NONE || threshold_teleport) ? 1u : 0u;
        stats_out->replayed_frames = replayed;
        int64_t cmin = 0, cmax = 0;
        uint32_t act_snaps = 0;
        compute_cache_bounds(s, cmin, cmax, act_snaps);
        stats_out->active_snapshots = act_snaps;
        stats_out->active_history_frames = s->hist_count;
    }
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

// ------------------------------------------------------------------ update_params 零堆分配校验
MiyuraRigStatus validate_update_params_noalloc(MiyuraRigSession* s, const MiyuraRigContext* ctx,
                                               MiyuraRigError* err) noexcept {
    const ModelState& ms = ctx->model;
    if (!ms.built_valid || !ms.built) return set_err_noalloc(err, CODE_WRONG_STATE, OBJ_SESSION, -1, -1);
    const BuiltModel& bm = *ms.built;
    // 资产模式没有“预设 -> 参数”的来源，不支持热更新；宿主须退出资产模式重新分析
    if (bm.from_asset || s->from_asset) return set_err_noalloc(err, CODE_WRONG_STATE, OBJ_SESSION, -1, -1);
    const MiyuraModelDesc& md = bm.desc_ex;
    if (md.struct_size != sizeof(MiyuraModelDesc))
        return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_MODEL, -1, -1);

    // 宿主约定关键布局不变（含建模期骨架缩放）
    const double ms_scale = ms.has_armature_world ? ms.armature_scale : 1.0;
    if (ms.skel.bones.size() != s->skeleton_bone_count || ms.conv.bone_axis != s->conv.bone_axis ||
        ms.conv.output_rotation_ref != s->conv.output_rotation_ref || ms_scale != s->armature_scale) {
        return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_CONVENTION, -1, -1);
    }

    // 拓扑与碰撞体绑定不变性
    if (md.chain_count != s->chain_count || bm.total_nodes != s->total_node_count ||
        bm.total_terminals != s->total_terminal_count ||
        bm.external_parent.size() != s->external_parent_count ||
        bm.collision_bones.size() != s->collision_bone_count || bm.slots.size() != s->output_bone_count) {
        return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_MODEL, -1, -1);
    }
    for (uint32_t k = 0; k < s->external_parent_count; ++k)
        if (bm.external_parent[k] != s->external_parents[k])
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_MODEL, static_cast<int32_t>(k), -1);
    for (uint32_t j = 0; j < s->collision_bone_count; ++j)
        if (bm.collision_bones[j] != s->collision_bones[j])
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_COLLIDER, static_cast<int32_t>(j), -1);
    for (uint32_t i = 0; i < s->output_bone_count; ++i)
        if (bm.slots[i].bone != s->output_bones[i])
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_BONE, static_cast<int32_t>(bm.slots[i].bone), -1);

    uint32_t flat_node_idx = 0;
    for (uint32_t c = 0; c < s->chain_count; ++c) {
        const MiyuraChainDesc& cd = bm.chains[c];  // desc.chains 是 176 字节步长，按逻辑描述读
        const ChainTopoFingerprint& fp = s->topo_chains[c];
        if (cd.struct_size != sizeof(MiyuraChainDesc))
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_CHAIN, static_cast<int32_t>(c), -1);
        if (cd.has_external_parent != fp.has_external_parent || cd.has_terminal_bone != fp.has_terminal_bone ||
            cd.node_count != fp.node_count || cd.target_chain_index != fp.target_chain_index ||
            cd.primary_collider_count != fp.primary_collider_count ||
            cd.secondary_env_collider_count != fp.secondary_env_collider_count) {
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_CHAIN, static_cast<int32_t>(c), -1);
        }
        if (cd.has_external_parent == 0 &&
            (cd.parent_ref.chain_index != fp.parent_ref.chain_index ||
             cd.parent_ref.node_index != fp.parent_ref.node_index ||
             cd.parent_ref.is_terminal != fp.parent_ref.is_terminal)) {
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_CHAIN, static_cast<int32_t>(c), -1);
        }
        for (uint32_t p = 0; p < cd.primary_collider_count; ++p) {
            const MiyuraStaticCollider& sc = cd.primary_colliders[p];
            const ColliderFingerprint& cf = s->topo_colliders[fp.prim_offset + p];
            if (sc.type != cf.type || sc.bone_id_a != cf.bone_id_a || sc.bone_id_b != cf.bone_id_b)
                return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_COLLIDER, static_cast<int32_t>(p), -1);
        }
        for (uint32_t p = 0; p < cd.secondary_env_collider_count; ++p) {
            const MiyuraStaticCollider& sc = cd.secondary_env_colliders[p];
            const ColliderFingerprint& cf = s->topo_colliders[fp.sec_offset + p];
            if (sc.type != cf.type || sc.bone_id_a != cf.bone_id_a || sc.bone_id_b != cf.bone_id_b)
                return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_COLLIDER, static_cast<int32_t>(p), -1);
        }

        // 链级数值定义域校验
        auto fin3 = [](const MiyuraVec3& v) {
            return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
        };
        if (cd.collision_mode > 2 || cd.compute_mode > 2 || !std::isfinite(cd.root_radius) || !(cd.root_radius >= 0.0f) ||
            !std::isfinite(cd.gravity) || !(cd.gravity >= 0.0f) || !std::isfinite(cd.stiffness) || !(cd.stiffness >= 0.0f) ||
            !std::isfinite(cd.wind_coeff) || !(cd.wind_coeff >= 0.0f) || !std::isfinite(cd.chain_friction) ||
            !(cd.chain_friction >= 0.0f) || !std::isfinite(cd.air_resistance) ||
            !(cd.air_resistance >= 0.0f && cd.air_resistance <= 1.0f) || !std::isfinite(cd.wetness) ||
            !(cd.wetness >= 0.0f && cd.wetness <= 1.0f) || !std::isfinite(cd.move_cancel) ||
            !((cd.move_cancel == -1.0f) || (cd.move_cancel >= 0.0f && cd.move_cancel <= 1.0f)) ||
            !fin3(cd.local_root_offset) || !fin3(cd.base_root_rotation) || !fin3(cd.init_root_rotation) ||
            !fin3(cd.directional_force_dir_local)) {
            return set_err_noalloc(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, static_cast<int32_t>(c), -1, -1, nullptr, 0,
                                   static_cast<int32_t>(c), -1);
        }

        for (uint32_t i = 0; i + 1 < cd.node_count; ++i) {
            const MiyuraNodeDesc& nd = cd.nodes[i];
            const NodeTopoFingerprint& nfp = s->topo_nodes[flat_node_idx++];
            if (nd.struct_size != sizeof(MiyuraNodeDesc))
                return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_NODE, static_cast<int32_t>(i + 1), -1);
            if (nd.companion_count != nfp.companion_count || nd.orient_ref.enabled != nfp.orient_enabled)
                return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_NODE, static_cast<int32_t>(i + 1), -1);
            for (uint32_t k = 0; k < nd.companion_count; ++k) {
                const MiyuraCompanionRef& cr = nd.companions[k];
                const MiyuraCompanionRef& exp = s->topo_companions[nfp.companion_offset + k];
                if (cr.chain_index != exp.chain_index || cr.node_index != exp.node_index)
                    return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_NODE, static_cast<int32_t>(i + 1), -1);
            }
            if (!std::isfinite(nd.rest_length) || !(nd.rest_length >= 0.0f) || !std::isfinite(nd.collision_radius) ||
                !(nd.collision_radius >= 0.0f) || !std::isfinite(nd.weight) || !(nd.weight >= kMinWeight) ||
                !std::isfinite(nd.inertia_cancel) || !(nd.inertia_cancel >= 0.0f && nd.inertia_cancel <= 1.0f) ||
                !fin3(nd.rest_local_target) || !std::isfinite(nd.directional_force_mag) ||
                !std::isfinite(nd.directional_force_scale) || !(nd.directional_force_scale >= 0.0f) ||
                !std::isfinite(nd.hinge_min[0]) || !std::isfinite(nd.hinge_max[0]) || !(nd.hinge_min[0] <= nd.hinge_max[0]) ||
                !std::isfinite(nd.hinge_min[1]) || !std::isfinite(nd.hinge_max[1]) || !(nd.hinge_min[1] <= nd.hinge_max[1]) ||
                nd.rotation_axis_order > 1) {
                return set_err_noalloc(err, CODE_OUT_OF_RANGE, OBJ_NODE, static_cast<int32_t>(i + 1), -1, -1, nullptr, 0,
                                       static_cast<int32_t>(c), static_cast<int32_t>(i + 1));
            }
        }
    }

    // ---- 扩展：启用集合、版本与拓扑字段不变（先全部检查，再写任何缓冲）
    const ExtRegistry& reg = bm.reg ? *bm.reg : default_registry();
    if (bm.ext_blocks.size() != s->ext_ids.size())
        return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_MODEL, -1, -1);
    for (size_t k = 0; k < s->ext_ids.size(); ++k) {
        const BuiltModel::ExtBlockOut& nb = bm.ext_blocks[k];
        const ExtDesc* d = reg.find_id(s->ext_ids[k]);
        if (nb.id != s->ext_ids[k] || nb.version != s->ext_versions[k] || !d || !d->hot_rewrite ||
            !d->hot_rewrite(s->ext_blocks[k].data(), static_cast<uint32_t>(s->ext_blocks[k].size()), nb.bytes.data(),
                            static_cast<uint32_t>(nb.bytes.size()), false)) {
            MiyuraRigStatus st = set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_MODEL, static_cast<int32_t>(k), -1);
            if (err) err->reserved0 = MIYURA_FIELD_EXT_CODE(s->ext_ids[k], MIYURA_FIELD_EXT_LOCAL_TOPOLOGY_DIFF);
            return st;
        }
    }
    // ---- 暂存：当前块拷到暂存区，再把新块的热字段写进去；用暂存块调用核心，成功后才拷回当前块
    for (size_t k = 0; k < s->ext_ids.size(); ++k) {
        std::memcpy(s->ext_stage[k].data(), s->ext_blocks[k].data(), s->ext_blocks[k].size());
        reg.find_id(s->ext_ids[k])->hot_rewrite(s->ext_stage[k].data(), static_cast<uint32_t>(s->ext_stage[k].size()),
                                                bm.ext_blocks[k].bytes.data(),
                                                static_cast<uint32_t>(bm.ext_blocks[k].bytes.size()), true);
    }
    MiyuraInstanceConfig cfg = s->icfg;
    cfg.model = &bm.desc_ex;
    cfg.extension_count = static_cast<uint32_t>(s->ext_sel_stage.size());
    cfg.extensions = s->ext_sel_stage.empty() ? nullptr : s->ext_sel_stage.data();
    MiyuraErrorDetail det{};
    det.struct_size = sizeof(MiyuraErrorDetail);
    const MiyuraStatus cst = miyura_update_params(s->inst, &cfg, &det);
    if (cst != MIYURA_OK) {
        uint32_t code = CODE_CORE_REJECTED;
        if (cst == MIYURA_ERR_INSTANCE_IN_USE) code = CODE_CORE_RUNTIME_ERROR;
        else if (cst == MIYURA_ERR_INVALID_ARGUMENT && det.stage == 9u && det.substage == 10u) code = CODE_TOPOLOGY_MISMATCH;
        int32_t src_chain = -1;
        if (det.chain_index >= 0 && static_cast<uint32_t>(det.chain_index) < s->chain_count)
            src_chain = static_cast<int32_t>(s->layouts[static_cast<size_t>(det.chain_index)].src_chain);
        MiyuraRigStatus st = set_err_noalloc(err, code, src_chain >= 0 ? OBJ_CHAIN : OBJ_MODEL, src_chain, -1, -1,
                                             nullptr, cst, src_chain, det.node_index);
        if (err) err->reserved0 = det.field_code;
        return st;
    }
    for (size_t k = 0; k < s->ext_ids.size(); ++k)
        std::memcpy(s->ext_blocks[k].data(), s->ext_stage[k].data(), s->ext_blocks[k].size());
    // G1：根半径可能随预设热更新改变，刷新后重写地面
    for (uint32_t mi = 0; mi < s->chain_count; ++mi) s->chain_root_r[mi] = bm.chains[mi].root_radius;
    apply_ground(s);
    // 本库层的预设湍流参数（热字段）
    for (uint32_t mi = 0; mi < s->chain_count; ++mi) {
        const int32_t pi = ms.chains[bm.src_of_model[mi]].preset_index;
        if (pi >= 0 && static_cast<size_t>(pi) < ctx->presets.presets.size()) {
            const Preset& pr = ctx->presets.presets[static_cast<size_t>(pi)];
            s->chain_has_wind[mi] = pr.has_wind ? 1u : 0u;
            s->chain_wind_params[mi] = pr.wind;
        }
    }
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

}  // namespace

MiyuraRigSession::~MiyuraRigSession() {
    if (inst) {
        miyura_destroy(inst);
        inst = nullptr;
    }
}

extern "C" {

MiyuraRigStatus miyura_rig_session_config_default(MiyuraRigSessionConfig* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigSessionConfig)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    uint32_t sz = out->struct_size;
    std::memset(out, 0, sizeof(MiyuraRigSessionConfig));
    out->struct_size = sz;
    out->run_mode = MIYURA_RIG_RUN_MODE_REFERENCE;
    out->time_policy = MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    out->max_substeps = 4u;
    out->ref_frame_rate_hz = 60.0f;
    out->fixed_step_ref_frames = 1.0f;
    out->max_variable_step_ref_frames = 0.0f;
    out->teleport_distance_threshold = 0.0f;
    out->teleport_angle_threshold_rad = 0.0f;
    out->discontinuity_policy = MIYURA_RIG_DISCONTINUITY_RESET;
    out->snapshot_interval = 0u;
    out->max_snapshots = 0u;
    out->history_capacity = 0u;
    out->default_time_scale = 1.0f;
    out->input_space = MIYURA_RIG_INPUT_SPACE_WORLD;
    out->flags = 0u;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_create(const MiyuraRigContext* ctx, const MiyuraRigSessionConfig* cfg,
                                          MiyuraRigSession** out_sess, MiyuraRigError* err) {
    if (out_sess) *out_sess = nullptr;
    if (!ctx || !cfg || !out_sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (cfg->struct_size < sizeof(MiyuraRigSessionConfig) || !err_size_ok(err))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!ctx->model.built_valid || !ctx->model.built)
        return set_err_noalloc(err, CODE_WRONG_STATE, OBJ_SESSION, -1, -1);

    return guarded([&]() -> MiyuraRigStatus {
        FpEnvGuard fp_guard;
        MiyuraTimeAdapterConfig ta{};
        uint32_t cfg_err = CODE_NONE;
        if (!validate_session_config(*cfg, ta, cfg_err))
            return set_err_noalloc(err, cfg_err, OBJ_SESSION, -1, -1);

        const ModelState& ms = ctx->model;
        // 声明了骨架缩放 s != 1：WORLD 输入会静默忽略它；NO_ORTHONORMALIZE 会把带缩放的矩阵送进核心。均拒绝。
        const double arm_s = ms.has_armature_world ? ms.armature_scale : 1.0;
        if (std::fabs(arm_s - 1.0) > 1e-6 && (cfg->input_space == MIYURA_RIG_INPUT_SPACE_WORLD ||
                                              (ms.conv.flags & MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE)))
            return set_err_noalloc(err, CODE_BAD_SESSION_CONFIG, OBJ_SESSION, -1, -1);
        const BuiltModel& bm = *ms.built;
        const Skeleton& sk = ms.skel;

        std::unique_ptr<MiyuraRigSession> s(new MiyuraRigSession());
        s->cfg = *cfg;
        s->cfg.struct_size = sizeof(MiyuraRigSessionConfig);
        if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_RESET) {
            s->cfg.snapshot_interval = 0u;
            s->cfg.max_snapshots = 0u;
            s->cfg.history_capacity = 0u;
        }
        if (s->cfg.time_policy == MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
            s->cfg.max_substeps = 0u;
            s->cfg.fixed_step_ref_frames = 0.0f;
            s->cfg.max_variable_step_ref_frames = 0.0f;
            s->cfg.teleport_distance_threshold = 0.0f;
            s->cfg.teleport_angle_threshold_rad = 0.0f;
        }
        s->conv = ms.conv;
        s->armature_scale = arm_s;
        s->out_unit = cfg->input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE ? ms.conv.unit_scale * arm_s : ms.conv.unit_scale;

        // 扩展参数块：会话自持（热更新只重写热字段）
        const size_t n_ext = bm.ext_blocks.size();
        s->ext_ids.resize(n_ext);
        s->ext_versions.resize(n_ext);
        s->ext_blocks.resize(n_ext);
        s->ext_stage.resize(n_ext);
        s->ext_sel.resize(n_ext);
        s->ext_sel_stage.resize(n_ext);
        for (size_t k = 0; k < n_ext; ++k) {
            s->ext_ids[k] = bm.ext_blocks[k].id;
            s->ext_versions[k] = bm.ext_blocks[k].version;
            s->ext_blocks[k] = bm.ext_blocks[k].bytes;
            s->ext_stage[k] = bm.ext_blocks[k].bytes;
            MiyuraExtensionSelection es = bm.ext_sel[k];
            es.params = s->ext_blocks[k].data();
            s->ext_sel[k] = es;
            es.params = s->ext_stage[k].data();
            s->ext_sel_stage[k] = es;
        }

        // 创建核心实例（带扩展）
        fill_core_config(bm, cfg->run_mode, ta, s->icfg);
        // 1.1：会话诊断位 -> 核心 diag_flags（热参数）。update_params 以 s->icfg 为底拷贝，诊断位随之保留。
        s->icfg.diag_flags = (cfg->flags & MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS) ? MIYURA_DIAG_RESIDUALS : 0u;
        s->icfg.extension_count = static_cast<uint32_t>(n_ext);
        s->icfg.extensions = n_ext ? s->ext_sel.data() : nullptr;
        MiyuraStatus cst = miyura_create(&s->icfg, &s->inst);
        if (cst != MIYURA_OK || !s->inst)
            return set_err_noalloc(err, CODE_CORE_REJECTED, OBJ_MODEL, -1, -1, -1, nullptr, cst);

        MiyuraInstanceLayout il{};
        il.struct_size = sizeof(MiyuraInstanceLayout);
        cst = miyura_query_instance_layout(s->inst, &il);
        if (cst != MIYURA_OK)
            return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);

        // 每帧 collision_bones[] 必须等于核心的碰撞骨并集（模型骨骼 ∪ 扩展贡献骨骼，修订）
        if (il.collision_bone_count != bm.collision_bones.size())
            return set_err_noalloc(err, CODE_TOPOLOGY_MISMATCH, OBJ_COLLIDER, -1, -1, -1, nullptr, 0);

        s->chain_count = il.chain_count;
        s->total_node_count = il.total_node_count;
        s->total_terminal_count = il.total_terminal_count;
        s->skeleton_bone_count = static_cast<uint32_t>(sk.bones.size());
        s->output_bone_count = static_cast<uint32_t>(bm.slots.size());
        s->external_parent_count = il.external_parent_count;
        s->collision_bone_count = il.collision_bone_count;
        s->state_bytes = il.state_bytes;

        // 复制骨架与布局元数据（解除对 ctx 生命周期的依赖）
        s->bone_parents.resize(s->skeleton_bone_count);
        s->bone_names.resize(s->skeleton_bone_count);
        for (uint32_t b = 0; b < s->skeleton_bone_count; ++b) {
            s->bone_parents[b] = sk.bones[b].parent;
            s->bone_names[b] = sk.bones[b].name;
        }

        s->layouts.resize(bm.layout.size());
        for (size_t i = 0; i < bm.layout.size(); ++i) {
            s->layouts[i].src_chain = bm.layout[i].src_chain;
            s->layouts[i].node_count = bm.layout[i].node_count;
            s->layouts[i].first_flat_node = bm.layout[i].first_flat_node;
            s->layouts[i].first_rest_pose = bm.layout[i].first_rest_pose;
            s->layouts[i].external_index = bm.layout[i].external_index;
            s->layouts[i].terminal_index = bm.layout[i].terminal_index;
            s->layouts[i].first_out_slot = bm.layout[i].first_out_slot;
            s->layouts[i].out_slot_count = bm.layout[i].out_slot_count;
        }
        s->from_asset = bm.from_asset;
        s->external_parents = bm.external_parent;
        s->collision_bones = bm.collision_bones;

        s->output_slots.resize(s->output_bone_count);
        s->output_bones.resize(s->output_bone_count);
        s->bone_to_slot.assign(s->skeleton_bone_count, -1);
        for (uint32_t i = 0; i < s->output_bone_count; ++i) {
            s->output_slots[i].bone = bm.slots[i].bone;
            s->output_slots[i].model_chain = bm.slots[i].model_chain;
            s->output_slots[i].node = bm.slots[i].node;
            s->output_slots[i].flat_node = bm.slots[i].flat_node;
            std::memcpy(s->output_slots[i].node_to_bone, bm.slots[i].node_to_bone, sizeof s->output_slots[i].node_to_bone);
            s->output_bones[i] = bm.slots[i].bone;
            s->bone_to_slot[bm.slots[i].bone] = static_cast<int32_t>(i);
        }

        s->slot_topo_order.reserve(s->output_bone_count);
        for (uint32_t b : sk.topo) {
            if (s->bone_to_slot[b] >= 0) s->slot_topo_order.push_back(static_cast<uint32_t>(s->bone_to_slot[b]));
        }

        s->slot_parent_slot.resize(s->output_bone_count);
        s->slot_rest_rel_rot.resize(s->output_bone_count);
        s->slot_rest_rel_rot_inv.resize(s->output_bone_count);
        s->slot_rest_rel_pos.resize(s->output_bone_count);
        for (uint32_t i = 0; i < s->output_bone_count; ++i) {
            uint32_t b = s->output_slots[i].bone;
            int32_t p = s->bone_parents[b];
            s->slot_parent_slot[i] = (p >= 0) ? s->bone_to_slot[static_cast<size_t>(p)] : -1;

            double Bb[16], Bp[16];
            mat_f32_to_d(sk.bones[b].rest, Bb);
            if (p >= 0) mat_f32_to_d(sk.bones[static_cast<size_t>(p)].rest, Bp);
            else mat_identity_d(Bp);

            double R_rel[3][3];
            mat3_mul_transpose_left(Bp, Bb, R_rel);
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 3; ++c) {
                    s->slot_rest_rel_rot[i][3 * r + c] = R_rel[r][c];
                    s->slot_rest_rel_rot_inv[i][3 * c + r] = R_rel[r][c];
                }
            if (p >= 0) {
                double pb_pos[3] = {Bb[3], Bb[7], Bb[11]};
                inv_point_d(Bp, pb_pos, s->slot_rest_rel_pos[i].data());
            } else {
                s->slot_rest_rel_pos[i][0] = Bb[3];
                s->slot_rest_rel_pos[i][1] = Bb[7];
                s->slot_rest_rel_pos[i][2] = Bb[11];
            }
        }

        // 每链风参数与预设复制
        s->chain_has_wind.assign(s->chain_count, 0);
        s->chain_wind_params.resize(s->chain_count);
        for (uint32_t mi = 0; mi < s->chain_count; ++mi) {
            if (bm.from_asset) {  // 资产模式：湍流参数来自资产 editor 区
                s->chain_has_wind[mi] = bm.asset_has_wind[mi];
                s->chain_wind_params[mi] = bm.asset_wind[mi];
                continue;
            }
            uint32_t sc = bm.src_of_model[mi];
            int32_t pi = ms.chains[sc].preset_index;
            if (pi >= 0 && static_cast<size_t>(pi) < ctx->presets.presets.size()) {
                const Preset& pr = ctx->presets.presets[static_cast<size_t>(pi)];
                s->chain_has_wind[mi] = pr.has_wind ? 1u : 0u;
                s->chain_wind_params[mi] = pr.wind;
            }
        }

        // 拓扑指纹（供 update_params 零堆分配对比）
        s->topo_chains.resize(s->chain_count);
        for (uint32_t c = 0; c < s->chain_count; ++c) {
            const MiyuraChainDesc& cd = bm.chains[c];
            ChainTopoFingerprint& fp = s->topo_chains[c];
            fp.has_external_parent = cd.has_external_parent;
            fp.has_terminal_bone = cd.has_terminal_bone;
            fp.parent_ref = cd.parent_ref;
            fp.node_count = cd.node_count;
            fp.target_chain_index = cd.target_chain_index;
            fp.primary_collider_count = cd.primary_collider_count;
            fp.secondary_env_collider_count = cd.secondary_env_collider_count;
            fp.prim_offset = static_cast<uint32_t>(s->topo_colliders.size());
            for (uint32_t p = 0; p < cd.primary_collider_count; ++p)
                s->topo_colliders.push_back(
                    {cd.primary_colliders[p].type, cd.primary_colliders[p].bone_id_a, cd.primary_colliders[p].bone_id_b});
            fp.sec_offset = static_cast<uint32_t>(s->topo_colliders.size());
            for (uint32_t p = 0; p < cd.secondary_env_collider_count; ++p)
                s->topo_colliders.push_back({cd.secondary_env_colliders[p].type,
                                             cd.secondary_env_colliders[p].bone_id_a,
                                             cd.secondary_env_colliders[p].bone_id_b});
            for (uint32_t i = 0; i + 1 < cd.node_count; ++i) {
                const MiyuraNodeDesc& nd = cd.nodes[i];
                NodeTopoFingerprint nfp{};
                nfp.companion_offset = static_cast<uint32_t>(s->topo_companions.size());
                nfp.companion_count = nd.companion_count;
                for (uint32_t k = 0; k < nd.companion_count; ++k) s->topo_companions.push_back(nd.companions[k]);
                nfp.orient_enabled = nd.orient_ref.enabled;
                if (nd.orient_ref.enabled) s->has_orient = true;
                if (nd.orient_ref.enabled) {
                    nfp.orient_targets[0] = nd.orient_ref.target_n;
                    nfp.orient_targets[1] = nd.orient_ref.target_u;
                    nfp.orient_targets[2] = nd.orient_ref.target_d;
                    nfp.orient_targets[3] = nd.orient_ref.target_l;
                    nfp.orient_targets[4] = nd.orient_ref.target_r;
                }
                s->topo_nodes.push_back(nfp);
            }
        }

        // 预分配所有工作缓冲
        s->initial_state_blob.resize(s->state_bytes);
        s->rollback_blob.resize(s->state_bytes);
        cst = miyura_save_state(s->inst, s->initial_state_blob.data(), s->state_bytes);
        if (cst != MIYURA_OK)
            return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);

        s->core_bone_mats.resize(static_cast<size_t>(s->skeleton_bone_count) * 16u);
        s->core_ext_parents.resize(s->external_parent_count);
        s->core_coll_bones.resize(s->collision_bone_count);
        s->core_chain_ctls.resize(s->chain_count);
        s->core_chain_winds.resize(s->chain_count);
        s->chain_rest_offsets.resize(s->chain_count);
        s->chain_rest_counts.resize(s->chain_count);
        s->chain_root_r.resize(s->chain_count);
        s->chain_mc_override.assign(s->chain_count, -1.0f);  // 未设
        s->dyn.reserve(64);                                    // 常用容量预留，超出才扩容
        s->node_forces.assign(s->total_node_count, MiyuraVec3{0.0f, 0.0f, 0.0f});

        const size_t total_rp = bm.rest_poses.size() / 3u;
        s->core_rest_poses.resize(total_rp);
        for (size_t i = 0; i < total_rp; ++i) {
            s->core_rest_poses[i].local_position = {bm.rest_poses[3 * i + 0], bm.rest_poses[3 * i + 1],
                                                    bm.rest_poses[3 * i + 2]};
            s->core_rest_poses[i].local_velocity = {0.0f, 0.0f, 0.0f};
        }
        for (uint32_t c = 0; c < s->chain_count; ++c) {
            MiyuraChainFrameControl& k = s->core_chain_ctls[c];
            std::memset(&k, 0, sizeof k);
            k.struct_size = sizeof(MiyuraChainFrameControl);
            k.scale = {1.0f, 1.0f, 1.0f};
            k.ground_rect = {0.0f, 0.0f, 0.0f, 0.0f, -1e6f, -1e6f};
            s->chain_rest_offsets[c] = s->layouts[c].first_rest_pose;
            s->chain_root_r[c] = bm.chains[c].root_radius;
            s->chain_rest_counts[c] = s->layouts[c].node_count - 1u;
        }

        s->core_out_pos.resize(s->total_node_count);
        s->core_out_mu.resize(s->total_node_count);
        s->core_out_ms.resize(s->total_node_count);
        s->core_out_tu.resize(s->total_terminal_count > 0 ? s->total_terminal_count : 1u);
        s->core_out_ts.resize(s->total_terminal_count > 0 ? s->total_terminal_count : 1u);
        s->phys_slot_mats.resize(s->output_bone_count);
        s->fk_slot_mats.resize(s->output_bone_count);

        // X10：目标上限、群组链集合与待用块 / 历史块缓冲
        for (const BuiltModel::ExtBlockOut& eb : bm.ext_blocks) {
            if (eb.id != 10u || eb.bytes.size() < 8u) continue;
            uint32_t mx = 0;
            std::memcpy(&mx, &eb.bytes[4], 4);
            s->x10_max_targets = mx;
            s->x10_stride = 12u + 32u * mx;
            s->x10_in_group.assign(s->chain_count, 0);
            for (uint32_t c = 0; c < s->chain_count; ++c) {
                MiyuraChainInfo ci{};
                ci.struct_size = sizeof(MiyuraChainInfo);
                if (miyura_query_chain_info(s->inst, c, &ci) == MIYURA_OK)
                    s->x10_in_group[c] = ci.pipeline == MIYURA_PIPELINE_GROUP ? 1u : 0u;
            }
            s->x10_block.assign(s->x10_stride, 0);
            s->x10_order.assign(mx, 0u);
            if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE)
                s->history_x10.assign(static_cast<size_t>(s->cfg.history_capacity) * s->x10_stride, 0);
        }

        // 快照池与紧凑历史环形缓冲预分配（快照池多留 1 槽用于原子 pre-f 暂存）
        if (s->cfg.discontinuity_policy == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
            s->snapshots.resize(s->cfg.max_snapshots);
            s->snapshot_pool.resize((static_cast<size_t>(s->cfg.max_snapshots) + 1u) * s->state_bytes);
            s->history_meta.resize(s->cfg.history_capacity);
            if (s->external_parent_count > 0)
                s->history_ext.resize(static_cast<size_t>(s->cfg.history_capacity) * s->external_parent_count);
            if (s->collision_bone_count > 0)
                s->history_coll.resize(static_cast<size_t>(s->cfg.history_capacity) * s->collision_bone_count);
        }

        clear_err_noalloc(err);
        *out_sess = s.release();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_session_destroy(MiyuraRigSession* sess) {
    delete sess;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_query_info(const MiyuraRigSession* sess, MiyuraRigSessionInfo* out) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    uint32_t sz = out->struct_size;
    std::memset(out, 0, sizeof(MiyuraRigSessionInfo));
    out->struct_size = sz;
    out->chain_count = sess->chain_count;
    out->total_node_count = sess->total_node_count;
    out->total_terminal_count = sess->total_terminal_count;
    out->skeleton_bone_count = sess->skeleton_bone_count;
    out->output_bone_count = sess->output_bone_count;
    out->external_parent_count = sess->external_parent_count;
    out->collision_bone_count = sess->collision_bone_count;
    out->state_bytes = sess->state_bytes;
    out->snapshot_interval = sess->cfg.snapshot_interval;
    out->snapshot_capacity = sess->cfg.max_snapshots;
    out->history_capacity = sess->cfg.history_capacity;
    out->active_history_frames = sess->hist_count;
    out->run_mode = sess->cfg.run_mode;
    out->time_policy = sess->cfg.time_policy;
    out->max_substeps = sess->cfg.max_substeps;
    out->ref_frame_rate_hz = sess->cfg.ref_frame_rate_hz;
    out->fixed_step_ref_frames = sess->cfg.fixed_step_ref_frames;
    out->max_variable_step_ref_frames = sess->cfg.max_variable_step_ref_frames;
    out->teleport_distance_threshold = sess->cfg.teleport_distance_threshold;
    out->teleport_angle_threshold_rad = sess->cfg.teleport_angle_threshold_rad;
    out->discontinuity_policy = sess->cfg.discontinuity_policy;
    out->default_time_scale = sess->cfg.default_time_scale;
    out->input_space = sess->cfg.input_space;
    out->has_stepped = sess->has_last_frame ? 1u : 0u;
    out->last_frame_index = sess->has_last_frame ? sess->last_frame_index : 0;
    compute_cache_bounds(sess, out->cache_min_frame, out->cache_max_frame, out->active_snapshots);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_output_bones(const MiyuraRigSession* sess, uint32_t* out, size_t cap,
                                                   size_t* needed) {
    if (!sess || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return write_array(sess->output_bones, out, cap, needed);
}

MiyuraRigStatus miyura_rig_session_get_output_slots(const MiyuraRigSession* sess, MiyuraRigOutputSlot* out, size_t cap,
                                                   size_t* needed) {
    if (!sess || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    *needed = sess->output_slots.size();
    if (sess->output_slots.empty()) return MIYURA_RIG_OK;
    if (!out || cap < sess->output_slots.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(out, sess->output_slots.data(), sess->output_slots.size() * sizeof(MiyuraRigOutputSlot));
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_chain_layout(const MiyuraRigSession* sess, MiyuraRigChainLayout* out, size_t cap,
                                                   size_t* needed) {
    if (!sess || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    *needed = sess->layouts.size();
    if (sess->layouts.empty()) return MIYURA_RIG_OK;
    if (!out || cap < sess->layouts.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(out, sess->layouts.data(), sess->layouts.size() * sizeof(MiyuraRigChainLayout));
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_step_online(MiyuraRigSession* sess, const void* in_matrices, const void* arm_world,
                                               const MiyuraRigFrameInfo* frame_info, float* out_local_quats,
                                               float* out_local_pos, MiyuraRigFrameStats* out_stats,
                                               MiyuraRigError* err) {
    if (!sess || !in_matrices || !frame_info || !out_local_quats) return MIYURA_RIG_ERR_NULL_POINTER;
    if (sess->cfg.input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE && !arm_world) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (out_stats && out_stats->struct_size < sizeof(MiyuraRigFrameStats)))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;

    FpEnvGuard fp_guard;
    MiyuraRigFrameStats local_stats{};
    local_stats.struct_size = sizeof(MiyuraRigFrameStats);
    local_stats.max_fk_error_chain = -1;

    MiyuraRigStatus st = step_one_frame(sess, in_matrices, arm_world, frame_info, out_local_quats, out_local_pos,
                                        out_stats ? &local_stats : nullptr, err);
    if (st != MIYURA_RIG_OK) return st;

    if (out_stats) {
        uint32_t sz = out_stats->struct_size;
        *out_stats = local_stats;
        out_stats->struct_size = sz;
    }
    return MIYURA_RIG_OK;
}

namespace {

// 离线烘焙主体。grab_offsets 非空时按帧装入 X10 目标（grab_counts 同长，均有 n_frames 项）。
MiyuraRigStatus bake_impl(MiyuraRigSession* sess, const void* in_matrices_all, const void* arm_world_all,
                          const MiyuraRigFrameInfo* frame_infos, uint32_t n_frames, const MiyuraRigGrabTarget* grab,
                          uint32_t grab_total, const uint32_t* grab_offsets, const uint32_t* grab_counts,
                          float* out_local_quats_all, float* out_local_pos_all, MiyuraRigFrameStats* out_stats,
                          MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (grab_offsets && (!grab_counts || (grab_total > 0 && !grab))) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (out_stats && out_stats->struct_size < sizeof(MiyuraRigFrameStats)))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    // 1.1：离线批量烘焙不接受策略 4（恒延迟一子步只服务实时显示），不改写为其他策略
    if (sess->cfg.time_policy == MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY)
        return set_err_noalloc(err, CODE_BAD_SESSION_CONFIG, OBJ_SESSION, -1, -1);
    if (n_frames == 0) {
        if (out_stats) {
            uint32_t sz = out_stats->struct_size;
            std::memset(out_stats, 0, sizeof(MiyuraRigFrameStats));
            out_stats->struct_size = sz;
            out_stats->max_fk_error_chain = -1;
            int64_t cmin = 0, cmax = 0;
            compute_cache_bounds(sess, cmin, cmax, out_stats->active_snapshots);
            out_stats->active_history_frames = sess->hist_count;
        }
        clear_err_noalloc(err);
        return MIYURA_RIG_OK;
    }
    if (!in_matrices_all || !frame_infos || !out_local_quats_all) return MIYURA_RIG_ERR_NULL_POINTER;
    if (sess->cfg.input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE && !arm_world_all) return MIYURA_RIG_ERR_NULL_POINTER;

    FpEnvGuard fp_guard;
    const size_t elem_bytes = sess->conv.element_type == MIYURA_RIG_ELEMENT_FLOAT64 ? sizeof(double) : sizeof(float);
    const size_t frame_in_bytes = static_cast<size_t>(sess->skeleton_bone_count) * 16u * elem_bytes;
    const size_t frame_arm_bytes = 16u * elem_bytes;
    const size_t frame_q_floats = static_cast<size_t>(sess->output_bone_count) * 4u;
    const size_t frame_p_floats = static_cast<size_t>(sess->output_bone_count) * 3u;

    const char* raw_mats = static_cast<const char*>(in_matrices_all);
    const char* raw_arms = static_cast<const char*>(arm_world_all);
    // frame_infos 步长取首元素 struct_size（1.4 宿主的 40 字节数组照常可用），各元素须相同
    const uint32_t fi_stride = frame_infos[0].struct_size;
    if (fi_stride != MIYURA_RIG_FRAME_INFO_SIZE_V10 && fi_stride < sizeof(MiyuraRigFrameInfo))
        return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, -1);
    const char* raw_fis = reinterpret_cast<const char*>(frame_infos);

    MiyuraRigFrameStats agg{};
    agg.struct_size = sizeof(MiyuraRigFrameStats);
    agg.max_fk_error_chain = -1;

    for (uint32_t k = 0; k < n_frames; ++k) {
        const MiyuraRigFrameInfo* fik = reinterpret_cast<const MiyuraRigFrameInfo*>(raw_fis + static_cast<size_t>(k) * fi_stride);
        if (fik->struct_size != fi_stride) return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, -1);
        const void* m_ptr = raw_mats + static_cast<size_t>(k) * frame_in_bytes;
        const void* a_ptr = raw_arms ? (raw_arms + static_cast<size_t>(k) * frame_arm_bytes) : nullptr;
        float* q_ptr = out_local_quats_all + static_cast<size_t>(k) * frame_q_floats;
        float* p_ptr = out_local_pos_all ? (out_local_pos_all + static_cast<size_t>(k) * frame_p_floats) : nullptr;

        if (grab_offsets) {
            const uint64_t end = static_cast<uint64_t>(grab_offsets[k]) + static_cast<uint64_t>(grab_counts[k]);
            if (end > grab_total)
                return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_FRAME, -1, fik->frame_index);
            MiyuraRigStatus gs = x10_compose_grab(sess, grab_counts[k] ? grab + grab_offsets[k] : nullptr,
                                                  grab_counts[k], err);
            if (gs != MIYURA_RIG_OK) {
                if (err) err->frame_index = fik->frame_index;
                return gs;
            }
        }
        MiyuraRigFrameStats fs{};
        fs.struct_size = sizeof(MiyuraRigFrameStats);
        fs.max_fk_error_chain = -1;
        MiyuraRigStatus st = step_one_frame(sess, m_ptr, a_ptr, fik, q_ptr, p_ptr, out_stats ? &fs : nullptr, err);
        if (st != MIYURA_RIG_OK) return st;

        if (out_stats) {
            if (fs.max_fk_head_error > agg.max_fk_head_error) {
                agg.max_fk_head_error = fs.max_fk_head_error;
                agg.max_fk_error_chain = fs.max_fk_error_chain;
            }
            agg.executed_substeps += fs.executed_substeps;
            agg.reset_triggered += fs.reset_triggered;
            agg.replayed_frames += fs.replayed_frames;
            agg.active_snapshots = fs.active_snapshots;
            agg.active_history_frames = fs.active_history_frames;
        }
    }

    if (out_stats) {
        uint32_t sz = out_stats->struct_size;
        *out_stats = agg;
        out_stats->struct_size = sz;
    }
    return MIYURA_RIG_OK;
}

}  // namespace

MiyuraRigStatus miyura_rig_session_bake_offline(MiyuraRigSession* sess, const void* in_matrices_all,
                                                const void* arm_world_all, const MiyuraRigFrameInfo* frame_infos,
                                                uint32_t n_frames, float* out_local_quats_all,
                                                float* out_local_pos_all, MiyuraRigFrameStats* out_stats,
                                                MiyuraRigError* err) {
    return bake_impl(sess, in_matrices_all, arm_world_all, frame_infos, n_frames, nullptr, 0, nullptr, nullptr,
                     out_local_quats_all, out_local_pos_all, out_stats, err);
}

MiyuraRigStatus miyura_rig_session_bake_offline_grab(MiyuraRigSession* sess, const void* in_matrices_all,
                                                     const void* arm_world_all, const MiyuraRigFrameInfo* frame_infos,
                                                     uint32_t n_frames, const MiyuraRigGrabTarget* targets,
                                                     uint32_t total_targets, const uint32_t* frame_offsets,
                                                     const uint32_t* frame_counts, float* out_local_quats_all,
                                                     float* out_local_pos_all, MiyuraRigFrameStats* out_stats,
                                                     MiyuraRigError* err) {
    if (!frame_offsets || !frame_counts) return MIYURA_RIG_ERR_NULL_POINTER;
    return bake_impl(sess, in_matrices_all, arm_world_all, frame_infos, n_frames, targets, total_targets,
                     frame_offsets, frame_counts, out_local_quats_all, out_local_pos_all, out_stats, err);
}

MiyuraRigStatus miyura_rig_session_read_core_frame_stats(const MiyuraRigSession* sess, int32_t core_chain_index,
                                                         void* out_core_stats, uint32_t out_size, MiyuraRigError* err) {
    if (!sess || !out_core_stats) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || out_size != sizeof(MiyuraFrameStats)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (core_chain_index < -1 || (core_chain_index >= 0 && static_cast<uint32_t>(core_chain_index) >= sess->chain_count))
        return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_CHAIN, core_chain_index, -1);
    MiyuraFrameStats tmp{};
    tmp.struct_size = sizeof(MiyuraFrameStats);
    const MiyuraStatus cst = miyura_read_frame_stats(sess->inst, core_chain_index, &tmp);
    if (cst != MIYURA_OK) return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);
    std::memcpy(out_core_stats, &tmp, sizeof tmp);
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_set_ground(MiyuraRigSession* sess, const MiyuraRigGround* g, MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (g && g->struct_size < sizeof(MiyuraRigGround))) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!g || g->flags == 0u) {
        sess->ground_on = false;
        sess->ground_in = MiyuraRigGround{};
        apply_ground(sess);
        clear_err_noalloc(err);
        return MIYURA_RIG_OK;
    }
    if (g->flags & ~MIYURA_RIG_GROUND_FLAG_ENABLED) return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_SESSION, -1, -1);
    for (int k = 0; k < 3; ++k)
        if (!std::isfinite(g->point[k]) || !std::isfinite(g->normal[k]))
            return set_err_noalloc(err, CODE_NON_FINITE_INPUT, OBJ_SESSION, -1, -1);
    if (!std::isfinite(g->margin)) return set_err_noalloc(err, CODE_NON_FINITE_INPUT, OBJ_SESSION, -1, -1);
    if (!(g->margin >= 0.0)) return set_err_noalloc(err, CODE_BAD_COLLIDER, OBJ_SESSION, -1, -1);
    // 法向经宿主约定换算后须为权威空间 +Y（核心地面只能是水平面）
    double n[3];
    convert_dir_d(sess->conv, g->normal, n);
    const double nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
    if (!(nl > 0.0) || n[1] / nl < 1.0 - 1e-9) return set_err_noalloc(err, CODE_BAD_COLLIDER, OBJ_SESSION, -1, -1);
    double pc[3];
    convert_point_d(sess->conv, g->point, pc);
    sess->ground_y = pc[1] + g->margin * sess->conv.unit_scale;
    sess->ground_on = true;
    sess->ground_in = *g;
    sess->ground_in.struct_size = sizeof(MiyuraRigGround);
    apply_ground(sess);
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_ground(const MiyuraRigSession* sess, MiyuraRigGround* out_g, MiyuraRigError* err) {
    if (!sess || !out_g) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || out_g->struct_size < sizeof(MiyuraRigGround)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const uint32_t ss = out_g->struct_size;
    *out_g = sess->ground_in;
    out_g->struct_size = ss;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

// ================================================================ 会话级帧输入（C4 / C5 / C6 / C7 / C9）
MiyuraRigStatus miyura_rig_session_set_dynamic_colliders(MiyuraRigSession* sess, const MiyuraRigDynamicCollider* colliders,
                                                        uint32_t count, const uint32_t* chain_ranges, uint32_t flags,
                                                        MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (flags & ~MIYURA_RIG_SESSION_INPUT_ONE_SHOT) return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_SESSION, -1, -1);
    if (!colliders || count == 0u) {
        clear_dynamic(sess);
        clear_err_noalloc(err);
        return MIYURA_RIG_OK;
    }
    if (count > MIYURA_MAX_DYNAMIC_COLLIDERS_PER_FRAME)
        return set_err_noalloc(err, CODE_LIMIT_EXCEEDED, OBJ_SESSION, -1, -1);
    uint64_t sum = 0;
    if (chain_ranges) {
        for (uint32_t c = 0; c < sess->chain_count; ++c) {
            const uint32_t off = chain_ranges[2 * c], n = chain_ranges[2 * c + 1];
            if (off > count || n > count - off) return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_CHAIN, static_cast<int32_t>(c), -1);
            sum += n;
        }
    } else {
        sum = static_cast<uint64_t>(count) * sess->chain_count;
    }
    if (sum > MIYURA_MAX_DYNAMIC_COLLIDERS_PER_FRAME) return set_err_noalloc(err, CODE_LIMIT_EXCEEDED, OBJ_SESSION, -1, -1);
    // 先逐条校验并换算到暂存（容量足够时不分配）；全部通过才替换
    const double us = sess->conv.unit_scale;
    for (uint32_t k = 0; k < count; ++k) {
        const MiyuraRigDynamicCollider& d = colliders[k];
        bool ok = d.reserved == 0u && d.type >= 1u && d.type <= 5u && std::isfinite(d.radius) && d.radius >= 0.0f &&
                  std::isfinite(d.friction) && d.friction >= 0.0f;
        for (int a = 0; a < 3 && ok; ++a) ok = std::isfinite(d.point_a[a]) && std::isfinite(d.point_b[a]);
        if (ok && d.type == 1u) ok = d.point_b[0] == 0.0 && d.point_b[1] == 0.0 && d.point_b[2] == 0.0;
        if (!ok) return set_err_noalloc(err, CODE_BAD_COLLIDER, OBJ_SESSION, static_cast<int32_t>(k), -1);
        if (d.type == 3u) {
            double n[3];
            convert_dir_d(sess->conv, d.point_b, n);
            const double nl = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
            if (!(nl > 1e-12)) return set_err_noalloc(err, CODE_BAD_COLLIDER, OBJ_SESSION, static_cast<int32_t>(k), -1);
        }
        const double r = static_cast<double>(d.radius) * us;
        if (!std::isfinite(static_cast<float>(r))) return set_err_noalloc(err, CODE_BAD_COLLIDER, OBJ_SESSION, static_cast<int32_t>(k), -1);
    }
    if (sess->dyn.size() < count) sess->dyn.resize(count);  // 容量不足时才扩容（预留 64）
    for (uint32_t k = 0; k < count; ++k) {
        const MiyuraRigDynamicCollider& d = colliders[k];
        MiyuraDynamicCollider& o = sess->dyn[k];
        o.type = d.type;
        o.radius = norm_zero_f(static_cast<float>(static_cast<double>(d.radius) * us));
        o.friction = d.friction;
        double a[3], b[3];
        convert_point_d(sess->conv, d.point_a, a);
        if (d.type == 1u) {
            b[0] = b[1] = b[2] = 0.0;
        } else if (d.type == 3u) {
            convert_dir_d(sess->conv, d.point_b, b);
            const double nl = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
            for (int i = 0; i < 3; ++i) b[i] /= nl;
        } else {
            convert_point_d(sess->conv, d.point_b, b);
        }
        if (d.type == 5u)
            for (int i = 0; i < 3; ++i)
                if (a[i] > b[i]) std::swap(a[i], b[i]);
        o.point_a = {norm_zero_f(to_f32(a[0])), norm_zero_f(to_f32(a[1])), norm_zero_f(to_f32(a[2]))};
        o.point_b = {norm_zero_f(to_f32(b[0])), norm_zero_f(to_f32(b[1])), norm_zero_f(to_f32(b[2]))};
    }
    sess->dyn_count = count;
    for (uint32_t c = 0; c < sess->chain_count; ++c) {
        sess->core_chain_ctls[c].dynamic_collider_offset = chain_ranges ? chain_ranges[2 * c] : 0u;
        sess->core_chain_ctls[c].dynamic_collider_count = chain_ranges ? chain_ranges[2 * c + 1] : count;
    }
    sess->dyn_one_shot = (flags & MIYURA_RIG_SESSION_INPUT_ONE_SHOT) != 0u;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_set_node_forces(MiyuraRigSession* sess, const float* forces, uint32_t flags,
                                                  MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (flags & ~MIYURA_RIG_SESSION_INPUT_ONE_SHOT) return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_SESSION, -1, -1);
    if (!forces) {
        clear_forces(sess);
        clear_err_noalloc(err);
        return MIYURA_RIG_OK;
    }
    const double us = sess->conv.unit_scale;
    for (uint32_t i = 0; i < sess->total_node_count; ++i) {
        double v[3] = {forces[3 * i], forces[3 * i + 1], forces[3 * i + 2]};
        if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2]))
            return set_err_noalloc(err, CODE_NON_FINITE_INPUT, OBJ_NODE, -1, -1);
        double o[3];
        convert_dir_d(sess->conv, v, o);
        for (int a = 0; a < 3; ++a)
            if (!std::isfinite(to_f32(o[a] * us))) return set_err_noalloc(err, CODE_NON_FINITE_INPUT, OBJ_NODE, -1, -1);
    }
    bool any = false;
    for (uint32_t c = 0; c < sess->chain_count; ++c) {
        const MiyuraRigChainLayout& L = sess->layouts[c];
        bool nz = false;
        for (uint32_t i = 0; i < L.node_count; ++i) {
            const uint32_t fi = L.first_flat_node + i;
            double v[3] = {forces[3 * fi], forces[3 * fi + 1], forces[3 * fi + 2]};
            double o[3];
            convert_dir_d(sess->conv, v, o);
            MiyuraVec3& dst = sess->node_forces[fi];
            dst = {norm_zero_f(to_f32(o[0] * us)), norm_zero_f(to_f32(o[1] * us)), norm_zero_f(to_f32(o[2] * us))};
            if (i > 0 && (dst.x != 0.0f || dst.y != 0.0f || dst.z != 0.0f)) nz = true;
        }
        // 核心取 N - 1 项（节点 1..N-1）；全零的链交 NULL
        sess->core_chain_ctls[c].node_external_forces = nz ? &sess->node_forces[L.first_flat_node + 1u] : nullptr;
        any = any || nz;
    }
    sess->forces_on = any;
    sess->forces_one_shot = any && (flags & MIYURA_RIG_SESSION_INPUT_ONE_SHOT) != 0u;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_set_chain_frame_flags(MiyuraRigSession* sess, int32_t chain, uint32_t flags,
                                                        MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (chain < -1 || (chain >= 0 && static_cast<uint32_t>(chain) >= sess->chain_count))
        return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_CHAIN, chain, -1);
    if (flags & ~(MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV | MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION))
        return set_err_noalloc(err, CODE_BAD_FLAGS, OBJ_CHAIN, chain, -1);
    for (uint32_t c = 0; c < sess->chain_count; ++c) {
        if (chain >= 0 && c != static_cast<uint32_t>(chain)) continue;
        sess->core_chain_ctls[c].enable_secondary_env = (flags & MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV) ? 1u : 0u;
        sess->core_chain_ctls[c].skip_static_collision = (flags & MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION) ? 1u : 0u;
    }
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_chain_frame_flags(const MiyuraRigSession* sess, uint32_t chain, uint32_t* out_flags,
                                                        MiyuraRigError* err) {
    if (!sess || !out_flags) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (chain >= sess->chain_count) return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_CHAIN, static_cast<int32_t>(chain), -1);
    const MiyuraChainFrameControl& k = sess->core_chain_ctls[chain];
    *out_flags = (k.enable_secondary_env ? MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV : 0u) |
                 (k.skip_static_collision ? MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION : 0u);
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_set_chain_move_cancel_override(MiyuraRigSession* sess, int32_t chain, float value,
                                                                 MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (chain < -1 || (chain >= 0 && static_cast<uint32_t>(chain) >= sess->chain_count))
        return set_err_noalloc(err, CODE_BAD_INDEX, OBJ_CHAIN, chain, -1);
    if (!std::isfinite(value) || value > 1.0f) return set_err_noalloc(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, chain, -1);
    const float v = value < 0.0f ? -1.0f : norm_zero_f(value);
    for (uint32_t c = 0; c < sess->chain_count; ++c)
        if (chain < 0 || c == static_cast<uint32_t>(chain)) sess->chain_mc_override[c] = v;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_warmup(MiyuraRigSession* sess, const void* in_matrices, const void* arm_world,
                                         const float* global_wind, uint32_t rounds, MiyuraRigError* err) {
    if (!sess || !in_matrices) return MIYURA_RIG_ERR_NULL_POINTER;
    if (sess->cfg.input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE && !arm_world) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (sess->cfg.discontinuity_policy != MIYURA_RIG_DISCONTINUITY_RESET)
        return set_err_noalloc(err, CODE_BAD_SESSION_CONFIG, OBJ_SESSION, -1, -1);
    if (rounds > MIYURA_MAX_WARMUP_ROUNDS) return set_err_noalloc(err, CODE_LIMIT_EXCEEDED, OBJ_SESSION, -1, -1);
    if (rounds == 0u) {
        clear_err_noalloc(err);
        return MIYURA_RIG_OK;
    }
    FpEnvGuard fp_guard;
    double gw[3] = {0.0, 0.0, 0.0};
    if (global_wind)
        for (int a = 0; a < 3; ++a) {
            if (!std::isfinite(global_wind[a])) return set_err_noalloc(err, CODE_BAD_FRAME_INFO, OBJ_FRAME, -1, -1);
            gw[a] = global_wind[a];
        }
    double rw[3];
    convert_dir_d(sess->conv, gw, rw);
    const MiyuraRigStatus pst = convert_pose_inputs(sess, in_matrices, arm_world, -1, err);
    if (pst != MIYURA_RIG_OK) return pst;
    // 预热输入：不带风覆盖、重置与移动抵消覆盖（核心）；动态碰撞体、外力、逐链帧标志照常
    for (uint32_t c = 0; c < sess->chain_count; ++c) {
        MiyuraChainFrameControl& k = sess->core_chain_ctls[c];
        k.wind_override = {0.0f, 0.0f, 0.0f};
        k.has_wind_override = 0;
        k.reset_mode = MIYURA_RESET_NONE;
        k.reset_pose_count = 0;
        k.reset_poses = nullptr;
        k.move_cancel_override = 0.0f;
    }
    MiyuraWarmupInput in{};
    in.struct_size = sizeof(MiyuraWarmupInput);
    in.role_wind = {to_f32(rw[0]), to_f32(rw[1]), to_f32(rw[2])};
    in.external_parent_count = sess->external_parent_count;
    in.chain_count = sess->chain_count;
    in.collision_bone_count = sess->collision_bone_count;
    in.dynamic_collider_count = sess->dyn_count;
    in.external_parent_transforms = sess->external_parent_count > 0 ? sess->core_ext_parents.data() : nullptr;
    in.chains = sess->core_chain_ctls.data();
    in.collision_bones = sess->collision_bone_count > 0 ? sess->core_coll_bones.data() : nullptr;
    in.dynamic_colliders = sess->dyn_count > 0 ? sess->dyn.data() : nullptr;
    const MiyuraStatus cst = miyura_warmup(sess->inst, &in, rounds, nullptr);
    if (cst != MIYURA_OK) return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);
    if (sess->core_completed_steps == 0u) sess->warmed_pending = true;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_set_deferred_warmup(MiyuraRigSession* sess, uint32_t rounds, MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (sess->cfg.discontinuity_policy != MIYURA_RIG_DISCONTINUITY_RESET)
        return set_err_noalloc(err, CODE_BAD_SESSION_CONFIG, OBJ_SESSION, -1, -1);
    if (rounds > MIYURA_MAX_WARMUP_ROUNDS) return set_err_noalloc(err, CODE_LIMIT_EXCEEDED, OBJ_SESSION, -1, -1);
    const MiyuraStatus cst = miyura_set_deferred_warmup(sess->inst, static_cast<int32_t>(rounds));
    if (cst != MIYURA_OK) return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_deferred_warmup(const MiyuraRigSession* sess, uint32_t* out_rounds,
                                                      MiyuraRigError* err) {
    if (!sess || !out_rounds) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    int32_t r = 0;
    const MiyuraStatus cst = miyura_get_deferred_warmup(sess->inst, &r);
    if (cst != MIYURA_OK) return set_err_noalloc(err, CODE_CORE_RUNTIME_ERROR, OBJ_SESSION, -1, -1, -1, nullptr, cst);
    *out_rounds = r > 0 ? static_cast<uint32_t>(r) : 0u;
    clear_err_noalloc(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_update_params(MiyuraRigSession* sess, const MiyuraRigContext* ctx, MiyuraRigError* err) {
    if (!sess || !ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    FpEnvGuard fp_guard;
    return validate_update_params_noalloc(sess, ctx, err);
}

}  // extern "C"
