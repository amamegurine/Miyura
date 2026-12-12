// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 时间适配层：miyura_advance_time 的第 ⑩ 阶段。
// 全部计算在候选状态块上进行；成功才一次性提交并写 out / *out_substeps。
#include <cmath>
#include <cstdint>
#include <cstring>

#include "core/myr_stages.h"
#include "core/myr_stats.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"

namespace miyura {

namespace {

inline float norm_zero(float v) {  // -0.0f -> +0.0f
    return (v == 0.0f) ? 0.0f : v;
}

// 把候选块当前输出（p、mat_u、mat_s、term_u、term_s）复制入 prev_interp_snapshot，置 has_interp_snapshot = 1
void write_snapshot(const Model& m, const StateView& S) {
    std::memcpy(S.snap_pos, S.p, sizeof(V3) * m.total_nodes);
    std::memcpy(S.snap_mu, S.mat_u, sizeof(M4) * m.total_nodes);
    std::memcpy(S.snap_ms, S.mat_s, sizeof(M4) * m.total_nodes);
    if (m.total_terminals > 0) {
        std::memcpy(S.snap_tu, S.term_u, sizeof(M4) * m.total_terminals);
        std::memcpy(S.snap_ts, S.term_s, sizeof(M4) * m.total_terminals);
    }
    *S.has_interp = 1;
}

// (b)：把 prev_interp_snapshot 的全部输出按字节拷贝至 out
void write_snapshot_output(const Model& m, const StateView& S, MiyuraFrameOutput* out) {
    std::memcpy(out->node_positions, S.snap_pos, sizeof(V3) * m.total_nodes);
    std::memcpy(out->node_matrices_unscaled, S.snap_mu, sizeof(M4) * m.total_nodes);
    std::memcpy(out->node_matrices_scaled, S.snap_ms, sizeof(M4) * m.total_nodes);
    if (m.total_terminals > 0) {
        std::memcpy(out->terminal_matrices_unscaled, S.snap_tu, sizeof(M4) * m.total_terminals);
        std::memcpy(out->terminal_matrices_scaled, S.snap_ts, sizeof(M4) * m.total_terminals);
    }
}

void update_prev_ext(const Model& m, const StateView& S, const FrameView& f) {
    if (m.M_ext > 0) std::memcpy(S.prev_ext, f.external_parent_transforms, sizeof(M4) * m.M_ext);
    *S.has_prev_ext = 1;
}

// 瞬移判定
bool detect_teleport(const MiyuraInstance* inst, const Model& m, const StateView& S, const FrameView& f) {
    bool is_teleport = (f.force_teleport == 1);
    const MiyuraTimeAdapterConfig& ta = inst->ta;
    if (!is_teleport && *S.has_prev_ext == 1 &&
        (ta.teleport_distance_threshold > 0.0f || ta.teleport_angle_threshold_rad > 0.0f)) {
        const float d_thr = ta.teleport_distance_threshold;
        const float th_thr = ta.teleport_angle_threshold_rad;
        float tr_thr = 0.0f;
        if (th_thr > 0.0f) {
            float c2 = 2.0f * cos_f32(th_thr);
            tr_thr = 1.0f + c2;
        }
        for (uint32_t k = 0; k < m.M_ext && !is_teleport; ++k) {
            const float* a = f.external_parent_transforms[k].m;  // M'
            const float* b = S.prev_ext[k].m;                    // M
            if (d_thr > 0.0f) {
                float dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
                float xx = dx * dx, yy = dy * dy, zz = dz * dz;
                float q = xx + yy;
                q = q + zz;
                float dd = d_thr * d_thr;
                if (q > dd) is_teleport = true;
            }
            if (th_thr > 0.0f) {
                float r0 = (b[0] * a[0]) + (b[1] * a[1]);
                r0 = r0 + (b[2] * a[2]);
                float r1 = (b[4] * a[4]) + (b[5] * a[5]);
                r1 = r1 + (b[6] * a[6]);
                float r2 = (b[8] * a[8]) + (b[9] * a[9]);
                r2 = r2 + (b[10] * a[10]);
                float tr = r0 + r1;
                tr = tr + r2;
                if (tr < tr_thr) is_teleport = true;
            }
        }
    }
    return is_teleport;
}

// 插值：同一算式服务检查遍与写出遍（结果逐位相同）
inline float lerp1(float ab, float a, float pv, float cv) {
    float t0 = ab * pv;
    float t1 = a * cv;
    return t0 + t1;
}

// mode 0：只检查有限性，返回是否全部有限；mode 1：写入 out
bool interp_pass(const Model& m, const StateView& S, float alpha, MiyuraFrameOutput* out, bool write) {
    const float ab = 1.0f - alpha;
    bool ok = true;
    for (uint32_t i = 0; i < m.total_nodes; ++i) {
        float r[3] = {lerp1(ab, alpha, S.snap_pos[i].x, S.p[i].x), lerp1(ab, alpha, S.snap_pos[i].y, S.p[i].y),
                      lerp1(ab, alpha, S.snap_pos[i].z, S.p[i].z)};
        for (float v : r) ok = ok && std::isfinite(v);
        if (write) {
            out->node_positions[i].x = r[0];
            out->node_positions[i].y = r[1];
            out->node_positions[i].z = r[2];
        }
    }
    auto mats = [&](const M4* prev, const M4* cur, uint32_t count, MiyuraMat4x4* dst) {
        for (uint32_t i = 0; i < count; ++i) {
            float r[16];
            for (int j = 0; j < 12; ++j) {
                r[j] = lerp1(ab, alpha, prev[i].m[j], cur[i].m[j]);
                ok = ok && std::isfinite(r[j]);
            }
            r[12] = 0.0f; r[13] = 0.0f; r[14] = 0.0f; r[15] = 1.0f;
            if (write) std::memcpy(dst[i].m, r, sizeof r);
        }
    };
    mats(S.snap_mu, S.mat_u, m.total_nodes, write ? out->node_matrices_unscaled : nullptr);
    mats(S.snap_ms, S.mat_s, m.total_nodes, write ? out->node_matrices_scaled : nullptr);
    if (m.total_terminals > 0) {
        mats(S.snap_tu, S.term_u, m.total_terminals, write ? out->terminal_matrices_unscaled : nullptr);
        mats(S.snap_ts, S.term_s, m.total_terminals, write ? out->terminal_matrices_scaled : nullptr);
    }
    return ok;
}

}  // namespace

MiyuraStatus time_adapter_run(MiyuraInstance* inst, const FrameView& f, MiyuraFrameOutput* out,
                              uint32_t* out_substeps) {
    const Model& m = inst->model;
    uint8_t* cand = inst->candidate;
    std::memcpy(cand, inst->state, inst->state_bytes);
    stats_begin(inst, MIYURA_STATS_SOURCE_ADVANCE);  // 候选帧统计记录（多子步累加；预热轮不计数）
    const StateView S = make_state_view(inst->layout, cand);
    const MiyuraTimeAdapterConfig& ta = inst->ta;
    const float delta = norm_zero(f.dt);

    // 入口一次性消费延迟预热（run_warmup 已按规格重置适配层字段）
    if (*S.deferred_warmup > 0) {
        run_warmup(inst, cand, f, static_cast<uint32_t>(*S.deferred_warmup));
        *S.deferred_warmup = 0;
    }

    bool any_reset = false;  // 存在任一链 reset_mode != 0（调用方输入）
    for (uint32_t c = 0; c < m.M; ++c)
        if (f.chain(c).reset_mode != 0) any_reset = true;

    uint32_t substeps = 0;
    bool direct_copy = true;  // 输出是否直接取状态块当前输出
    bool snapshot_out = false;  // 输出取 prev_interp_snapshot
    float alpha = 0.0f;

    const bool is_teleport = detect_teleport(inst, m, S, f);
    uint8_t ovr[MIYURA_MAX_CHAINS] = {};  // 零堆分配；下标 < m.M 有效

    KernelOpts o;
    o.increment_steps = true;
    o.stats = inst->stats_candidate.chains;

    if (is_teleport) {
        // 瞬移分支
        *S.accumulator = 0.0f;
        for (uint32_t c = 0; c < m.M; ++c) {
            uint8_t rm = f.chain(c).reset_mode;
            ovr[c] = (rm == 0) ? 1 : rm;
        }
        o.dt = 0.0f;
        o.pause = f.pause;
        o.reset_override = ovr;
        step_kernel(inst, cand, f, o);
        write_snapshot(m, S);
        update_prev_ext(m, S, f);
        substeps = 1;
    } else if (f.pause == 1) {
        // 暂停分支（累加器保持；显式重置则归零）
        if (any_reset) *S.accumulator = 0.0f;
        o.dt = 0.0f;
        o.pause = 1;
        step_kernel(inst, cand, f, o);
        if (any_reset) write_snapshot(m, S);
        update_prev_ext(m, S, f);
        substeps = 1;
    } else if (ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP ||
               ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY) {
        // 策略 2；策略 4 的状态推进与策略 2 完全相同
        const float h = ta.fixed_step_ref_frames;
        const float cap = static_cast<float>(ta.max_substeps) * h;
        const float delta_ref = delta * ta.ref_frame_rate_hz;
        const float acc_raw = *S.accumulator + delta_ref;
        if (!std::isfinite(delta_ref) || !std::isfinite(acc_raw)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
        const float acc_work = (acc_raw > cap) ? cap : acc_raw;
        // (a)：积压钳制丢弃量 e1
        const float e1 = (acc_raw > cap) ? (acc_raw - cap) : 0.0f;
        float e2 = 0.0f;
        const float qn = acc_work / h;
        uint32_t n;
        if (!(qn < 4294967040.0f)) n = ta.max_substeps;  // 防止转换溢出；随后仍按上限钳制
        else n = static_cast<uint32_t>(qn);              // 向零截断
        if (n > ta.max_substeps) n = ta.max_substeps;
        float nh = static_cast<float>(n) * h;
        float acc_next = acc_work - nh;
        if (acc_next < 0.0f) acc_next = 0.0f;
        if (acc_next >= h && n < ta.max_substeps) {
            n = n + 1;
            float t = acc_next - h;
            acc_next = (t > 0.0f) ? t : 0.0f;  // max(+0, t)
        } else if (acc_next >= h && n == ta.max_substeps) {
            e2 = acc_next;    // (b)：子步上限余量（TW7F-A5 (i)：取不到的兜底分支，照记）
            acc_next = 0.0f;  // 丢弃超限积压
        }
        if (e1 > 0.0f || e2 > 0.0f) stats_time_drop(inst, e1 + e2, MIYURA_TIME_DROP_BACKLOG);

        if (n == 0 && any_reset) {
            // 特殊零子步重置
            o.dt = 0.0f;
            o.pause = 0;
            step_kernel(inst, cand, f, o);
            *S.accumulator = 0.0f;
            write_snapshot(m, S);
            update_prev_ext(m, S, f);
            substeps = 1;
        } else {
            for (uint32_t k = 0; k < n; ++k) {
                if (k == n - 1) write_snapshot(m, S);  // 最后一个子步之前先拍快照
                o.dt = h;
                o.pause = 0;
                if (k == 0) {
                    o.reset_override = nullptr;  // 保留调用方 reset_mode 与 reset_poses
                    o.suppress_reset_poses = false;
                } else {
                    std::memset(ovr, 0, sizeof ovr);
                    o.reset_override = ovr;
                    o.suppress_reset_poses = true;
                }
                step_kernel(inst, cand, f, o);
            }
            *S.accumulator = acc_next;
            update_prev_ext(m, S, f);
            substeps = n;
            alpha = clamp(acc_next / h, 0.0f, 1.0f);
            if (!(*S.has_interp == 0 || alpha == 0.0f || any_reset)) direct_copy = false;
            // (b)：策略 4 在 α == 0 时按字节输出上一子步快照
            else if (ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY && *S.has_interp == 1 &&
                     !any_reset && alpha == 0.0f)
                snapshot_out = true;
        }
    } else {
        // 策略 3（VARIABLE_DIRECT）
        const float delta_raw = delta * ta.ref_frame_rate_hz;
        if (!std::isfinite(delta_raw)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
        float step = (delta_raw > ta.max_variable_step_ref_frames) ? ta.max_variable_step_ref_frames : delta_raw;
        // 步长钳制丢弃量
        if (delta_raw > ta.max_variable_step_ref_frames)
            stats_time_drop(inst, delta_raw - ta.max_variable_step_ref_frames, MIYURA_TIME_DROP_STEP_CLAMP);
        step = norm_zero(step);
        o.dt = step;
        o.pause = 0;
        step_kernel(inst, cand, f, o);
        update_prev_ext(m, S, f);
        substeps = 1;
    }

    // 状态块浮点区（含快照、累加器、prev_ext）恰好检查一次
    if (!state_all_finite(inst, cand)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
    // 插值输出第一遍：只计算并检查（要求 out 写入之前）
    if (!direct_copy && !interp_pass(m, S, alpha, nullptr, false)) return MIYURA_ERR_NON_FINITE_COMPUTATION;

    std::memcpy(inst->state, cand, inst->state_bytes);
    stats_commit(inst, substeps, *S.completed_steps);  // 提交点整体替换记录
    if (snapshot_out) {
        write_snapshot_output(m, make_state_view(inst->layout, inst->state), out);
    } else if (direct_copy) {
        write_output(inst, inst->state, out);
    } else {
        interp_pass(m, S, alpha, out, true);  // 第二遍：同一算式写出
    }
    if (out_substeps) *out_substeps = substeps;
    return MIYURA_OK;
}

}  // namespace miyura
