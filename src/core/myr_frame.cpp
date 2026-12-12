// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧载荷校验（第 ①②④⑨ 阶段）与输出写出。
#include "core/myr_frame.h"

#include <algorithm>
#include <cstring>

namespace miyura {
namespace {

constexpr uint32_t SZ_CFC = 88, SZ_OUT = 56, SZ_EFB = 24;

inline bool fin(float f) { return is_finite(f); }
inline bool fin3(const MiyuraVec3& v) { return fin(v.x) && fin(v.y) && fin(v.z); }
inline bool nonneg(float f) { return fin(f) && f >= 0.0f; }
inline float fabs_f(float f) { return k::bits(k::bits_of(f) & 0x7fffffffu); }

bool dynamic_domain(const MiyuraDynamicCollider& d) {
    if (!nonneg(d.radius) || !nonneg(d.friction) || !fin3(d.point_a)) return false;
    if (d.type != 1 && !fin3(d.point_b)) return false;
    if (d.type == 3) {
        float e = len2(V3{d.point_b.x, d.point_b.y, d.point_b.z}) - 1.0f;
        if (!(fabs_f(e) <= k::EPS_NORM)) return false;
    }
    if (d.type == 5 && !(d.point_a.x <= d.point_b.x && d.point_a.y <= d.point_b.y && d.point_a.z <= d.point_b.z))
        return false;
    return true;
}

}  // namespace

FrameView view_of(const MiyuraFrameInput* in) {
    FrameView f{};
    f.kind = FrameKind::Step;
    f.pause = in->pause;
    f.skip = in->skip;
    f.frame_index = in->frame_index;
    f.dt = in->dt;
    f.role_wind = in->role_wind;
    f.external_parent_count = in->external_parent_count;
    f.chain_count = in->chain_count;
    f.collision_bone_count = in->collision_bone_count;
    f.dynamic_collider_count = in->dynamic_collider_count;
    f.external_parent_transforms = in->external_parent_transforms;
    f.chains = in->chains;
    f.collision_bones = in->collision_bones;
    f.dynamic_colliders = in->dynamic_colliders;
    f.reserved_zero = in->reserved[0] == 0 && in->reserved[1] == 0;
    if (in->struct_size >= 96) {  // 仅 >= 96 时通道字段可读，否则按缺省 0/0/NULL
        f.extension_frame_count = in->extension_frame_count;
        f.reserved2 = in->reserved2;
        f.extension_frames = in->extension_frames;
    }
    return f;
}

FrameView view_of(const MiyuraWarmupInput* in) {
    FrameView f{};
    f.kind = FrameKind::Warmup;
    f.role_wind = in->role_wind;
    f.external_parent_count = in->external_parent_count;
    f.chain_count = in->chain_count;
    f.collision_bone_count = in->collision_bone_count;
    f.dynamic_collider_count = in->dynamic_collider_count;
    f.external_parent_transforms = in->external_parent_transforms;
    f.chains = in->chains;
    f.collision_bones = in->collision_bones;
    f.dynamic_colliders = in->dynamic_colliders;
    f.reserved_zero = true;
    return f;
}

FrameView view_of(const MiyuraTimeAdvanceInput* in) {
    FrameView f{};
    f.kind = FrameKind::Advance;
    f.pause = in->pause;
    f.skip = in->skip;
    f.role_wind = in->role_wind;
    f.external_parent_count = in->external_parent_count;
    f.chain_count = in->chain_count;
    f.collision_bone_count = in->collision_bone_count;
    f.dynamic_collider_count = in->dynamic_collider_count;
    f.external_parent_transforms = in->external_parent_transforms;
    f.chains = in->chains;
    f.collision_bones = in->collision_bones;
    f.dynamic_colliders = in->dynamic_colliders;
    f.force_teleport = in->force_teleport_reset;
    f.reserved_zero = in->reserved0 == 0 && in->reserved1 == 0;
    if (in->struct_size >= 88) {  // 仅 >= 88 时通道字段可读
        f.extension_frame_count = in->extension_frame_count;
        f.reserved2 = in->reserved2;
        f.extension_frames = in->extension_frames;
    }
    return f;
}

MiyuraStatus frame_null(const FrameView& f) {
    if (f.external_parent_count > 0 && f.external_parent_transforms == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (f.chain_count > 0 && f.chains == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (f.collision_bone_count > 0 && f.collision_bones == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (f.dynamic_collider_count > 0 && f.dynamic_colliders == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (f.chain_count > 0 && f.chains[0].struct_size >= SZ_CFC) {
        for (uint32_t c = 0; c < f.chain_count; ++c) {
            const MiyuraChainFrameControl& cc = f.chain(c);
            if (cc.struct_size < SZ_CFC) continue;
            if (cc.reset_pose_count > 0 && cc.reset_poses == nullptr) return MIYURA_ERR_NULL_POINTER;
        }
    }
    // 每帧扩展通道（遍历上限 min(count, 64)）
    if (f.extension_frame_count > 0) {
        if (f.extension_frames == nullptr) return MIYURA_ERR_NULL_POINTER;
        if (f.extension_frames[0].struct_size >= SZ_EFB) {
            const uint32_t n = std::min(f.extension_frame_count, MIYURA_MAX_EXTENSION_FRAMES);
            for (uint32_t k2 = 0; k2 < n; ++k2) {
                const MiyuraExtensionFrameBlock& b = f.ext_block(k2);
                if (b.struct_size < SZ_EFB) continue;
                if (b.data_bytes > 0 && b.data == nullptr) return MIYURA_ERR_NULL_POINTER;
            }
        }
    }
    return MIYURA_OK;
}

// 每帧扩展块外层结构（遍历上限 min(count, 64)）
namespace {
MiyuraStatus frame_ext_size(const FrameView& f) {
    if (f.extension_frame_count == 0) return MIYURA_OK;
    const uint32_t stride = f.extension_frames[0].struct_size;
    if (stride < SZ_EFB) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    const uint32_t n = std::min(f.extension_frame_count, MIYURA_MAX_EXTENSION_FRAMES);
    for (uint32_t k2 = 0; k2 < n; ++k2) {
        const MiyuraExtensionFrameBlock& b = f.ext_block(k2);
        if (b.struct_size != stride || !tail_zero(&b, SZ_EFB)) return MIYURA_ERR_INVALID_STRUCT_SIZE;
        if (b.data_bytes < 4) return MIYURA_ERR_INVALID_STRUCT_SIZE;
        uint32_t first = 0;
        std::memcpy(&first, b.data, 4);  // data_bytes >= 4 > 0，① 已保证 data 非空
        if (first != b.data_bytes) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    }
    return MIYURA_OK;
}
}  // namespace

MiyuraStatus frame_size(const FrameView& f) {
    if (f.chain_count > 0) {
        uint32_t stride = f.chains[0].struct_size;
        if (stride < SZ_CFC) return MIYURA_ERR_INVALID_STRUCT_SIZE;
        for (uint32_t c = 0; c < f.chain_count; ++c) {
            const MiyuraChainFrameControl& cc = f.chain(c);
            if (cc.struct_size != stride || !tail_zero(&cc, SZ_CFC)) return MIYURA_ERR_INVALID_STRUCT_SIZE;
        }
    }
    return frame_ext_size(f);
}

MiyuraStatus output_null(const MiyuraInstance* inst, const MiyuraFrameOutput* out) {
    if (out->struct_size < SZ_OUT) return MIYURA_OK;  // 留给 ② 报大小错误
    if (out->node_positions == nullptr || out->node_matrices_unscaled == nullptr || out->node_matrices_scaled == nullptr)
        return MIYURA_ERR_NULL_POINTER;  // total_nodes 恒 >= 2
    if (inst->model.total_terminals > 0 &&
        (out->terminal_matrices_unscaled == nullptr || out->terminal_matrices_scaled == nullptr))
        return MIYURA_ERR_NULL_POINTER;
    return MIYURA_OK;
}

MiyuraStatus output_size(const MiyuraFrameOutput* out) {
    if (out->struct_size < SZ_OUT || !tail_zero(out, SZ_OUT)) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    return MIYURA_OK;
}

MiyuraStatus output_capacity(const MiyuraInstance* inst, const MiyuraFrameOutput* out) {
    if (out->node_capacity < inst->model.total_nodes || out->terminal_capacity < inst->model.total_terminals)
        return MIYURA_ERR_BUFFER_TOO_SMALL;
    return MIYURA_OK;
}

MiyuraStatus frame_content(MiyuraInstance* inst, const FrameView& f, uint64_t completed_steps,
                           int32_t deferred_warmup, bool check_frame_index) {
    const Model& m = inst->model;
    const bool warm = (f.kind == FrameKind::Warmup);
    // (a) 帧序号
    if (check_frame_index && f.frame_index != completed_steps + 1) return MIYURA_ERR_INVALID_ARGUMENT;
    // (b) 超限 → 计数不匹配 / 切片越界
    if (f.dynamic_collider_count > MIYURA_MAX_DYNAMIC_COLLIDERS_PER_FRAME) return MIYURA_ERR_LIMIT_EXCEEDED;
    {
        uint64_t sum = 0;
        for (uint32_t c = 0; c < f.chain_count; ++c) sum += f.chain(c).dynamic_collider_count;
        if (sum > MIYURA_MAX_DYNAMIC_COLLIDERS_PER_FRAME) return MIYURA_ERR_LIMIT_EXCEEDED;
    }
    // ⑨(b)：每帧扩展通道容量（count > 64 或任一块 data_bytes > 16 MiB；块遍历上限 min(count, 64)）
    if (f.extension_frame_count > MIYURA_MAX_EXTENSION_FRAMES) return MIYURA_ERR_LIMIT_EXCEEDED;
    for (uint32_t k2 = 0; k2 < f.extension_frame_count; ++k2)
        if (f.ext_block(k2).data_bytes > MIYURA_MAX_EXTENSION_FRAME_BYTES) return MIYURA_ERR_LIMIT_EXCEEDED;
    if (f.chain_count != m.M || f.external_parent_count != m.M_ext) return MIYURA_ERR_INVALID_ARGUMENT;
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainFrameControl& cc = f.chain(c);
        uint32_t total = f.dynamic_collider_count;
        if (!(cc.dynamic_collider_offset <= total && cc.dynamic_collider_count <= total - cc.dynamic_collider_offset))
            return MIYURA_ERR_INVALID_ARGUMENT;
    }
    // (c) 枚举、布尔标志、碰撞体类型、保留位
    if (!f.reserved_zero) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    // ⑨(c)：reserved2 与每个扩展块 reserved 须为 0
    if (f.reserved2 != 0) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    for (uint32_t k2 = 0; k2 < f.extension_frame_count; ++k2)
        if (f.ext_block(k2).reserved != 0) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    if (f.pause > 1 || f.force_teleport > 1) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainFrameControl& cc = f.chain(c);
        if (cc.has_wind_override > 1 || cc.enable_secondary_env > 1 || cc.skip_static_collision > 1 ||
            cc.reset_mode > 2)
            return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    }
    for (uint32_t i = 0; i < f.dynamic_collider_count; ++i) {
        uint32_t t = f.dynamic_colliders[i].type;
        if (t < 1 || t > 5) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    }
    // (d) 未使用数据字段
    for (uint32_t i = 0; i < f.dynamic_collider_count; ++i) {
        const MiyuraDynamicCollider& d = f.dynamic_colliders[i];
        if (d.type == 1 && !is_zero_bytes(&d.point_b, sizeof d.point_b)) return MIYURA_ERR_INVALID_ARGUMENT;
    }
    // has_wind_override == 0 时 wind_override 为未使用字段，12 字节须逐字节全零
    // （-0.0f、NaN、非零有限值一律 INVALID_ARGUMENT）；本检查取代该向量的有限性检查，预热输入各链同规则
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainFrameControl& cc = f.chain(c);
        if (cc.has_wind_override == 0 && !is_zero_bytes(&cc.wind_override, sizeof cc.wind_override))
            return MIYURA_ERR_INVALID_ARGUMENT;
    }
    if (warm) {  // 预热输入的 move_cancel_override 非逐字节零 → (d) INVALID_ARGUMENT
        for (uint32_t c = 0; c < m.M; ++c)
            if (k::bits_of(f.chain(c).move_cancel_override) != 0) return MIYURA_ERR_INVALID_ARGUMENT;
    }
    // (f) 数值定义域
    // 步长；delta_seconds（同属 ⑨(f)）
    if (f.kind != FrameKind::Warmup && !(fin(f.dt) && f.dt >= 0.0f)) return MIYURA_ERR_INVALID_DOMAIN;
    // 档案 2 下 miyura_step 的 dt 只能为 +0.0f 或 j / 16（-0.0f 先按规格规范为 +0.0f）
    if (f.kind == FrameKind::Step && inst->profile_version == MIYURA_PROFILE_VERSION_2 &&
        !profile2_step_on_grid(k::bits_of(f.dt) == 0x80000000u ? 0.0f : f.dt))
        return MIYURA_ERR_INVALID_DOMAIN;
    if (!fin3(f.role_wind)) return MIYURA_ERR_INVALID_DOMAIN;
    for (uint32_t k2 = 0; k2 < m.M_ext; ++k2)
        if (!valid_rigid_transform(f.external_parent_transforms[k2])) return MIYURA_ERR_INVALID_DOMAIN;
    for (uint32_t i = 0; i < f.collision_bone_count; ++i)
        if (!valid_rigid_transform(f.collision_bones[i].transform)) return MIYURA_ERR_INVALID_DOMAIN;
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainFrameControl& cc = f.chain(c);
        const uint32_t N = m.chains[c].N;
        if (!(cc.scale.x == 1.0f && cc.scale.y == 1.0f && cc.scale.z == 1.0f)) return MIYURA_ERR_INVALID_DOMAIN;
        if (cc.has_wind_override == 1 && !fin3(cc.wind_override)) return MIYURA_ERR_INVALID_DOMAIN;  // 仅覆盖启用时
        if (!(fin(cc.move_cancel_override) && cc.move_cancel_override >= 0.0f && cc.move_cancel_override <= 1.0f))
            return MIYURA_ERR_INVALID_DOMAIN;
        const MiyuraGroundRect& g = cc.ground_rect;
        if (!(fin(g.x_min) && fin(g.z_min) && nonneg(g.dx) && nonneg(g.dz) && fin(g.y_in) && fin(g.y_out)))
            return MIYURA_ERR_INVALID_DOMAIN;
        if (cc.reset_poses != nullptr)
            for (uint32_t i = 0; i < cc.reset_pose_count; ++i)
                if (!fin3(cc.reset_poses[i].local_position) || !fin3(cc.reset_poses[i].local_velocity))
                    return MIYURA_ERR_INVALID_DOMAIN;
        if (cc.node_external_forces != nullptr)
            for (uint32_t i = 0; i + 1 < N; ++i)
                if (!fin3(cc.node_external_forces[i])) return MIYURA_ERR_INVALID_DOMAIN;
    }
    for (uint32_t i = 0; i < f.dynamic_collider_count; ++i)
        if (!dynamic_domain(f.dynamic_colliders[i])) return MIYURA_ERR_INVALID_DOMAIN;
    // (g) 集合与组合规则
    if (f.collision_bone_count != m.n_bones) return MIYURA_ERR_INVALID_ARGUMENT;
    std::memset(inst->bone_seen, 0, m.n_bones);
    for (uint32_t i = 0; i < f.collision_bone_count; ++i) {
        uint32_t id = f.collision_bones[i].bone_id;
        if (id == MIYURA_BONE_ID_NONE) return MIYURA_ERR_INVALID_ARGUMENT;
        const uint32_t* beg = m.bones;
        const uint32_t* end = beg + m.n_bones;
        const uint32_t* it = std::lower_bound(beg, end, id);
        if (it == end || *it != id) return MIYURA_ERR_INVALID_ARGUMENT;
        uint32_t slot = static_cast<uint32_t>(it - beg);
        if (inst->bone_seen[slot]) return MIYURA_ERR_INVALID_ARGUMENT;
        inst->bone_seen[slot] = 1;
        inst->bone_slots[slot] = &f.collision_bones[i];
    }
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainFrameControl& cc = f.chain(c);
        const uint32_t N = m.chains[c].N;
        if (warm && cc.reset_mode != 0) return MIYURA_ERR_INVALID_ARGUMENT;  // 合法枚举内的非 0 → (g)
        if (cc.reset_mode == 2) {
            if (cc.reset_pose_count != N - 1 || cc.reset_poses == nullptr) return MIYURA_ERR_INVALID_ARGUMENT;
            if (deferred_warmup > 0) return MIYURA_ERR_INVALID_ARGUMENT;
        } else {
            if (cc.reset_pose_count != 0 || cc.reset_poses != nullptr) return MIYURA_ERR_INVALID_ARGUMENT;
        }
    }
    return frame_ext_content(inst, f);  // ⑨(i)（位于 (g) 之后）
}

// ⑨(i)。(i1) 两步全序：先 k = 1..count-1 查 id 严格升序（EXT_FRAME_ORDER 0x080A），
// 全过后再 k = 0..count-1 查是否已在本实例启用（EXT_FRAME_NOT_ENABLED 0x080B）；(i2) 两步全过后按 k 升序调
// 各扩展的 validate_frame（空指针表示该扩展不接受每帧块，按 local_code 0x0001 拒收）。
// 全部通过后把块按槽位填入 inst->frame_blocks_by_slot（供 HookCtx::frame_block）；失败时槽位全空。
// 测试构建：失败时把完整定位写入 inst->test_frame_error_sink（只写不读）。
MiyuraStatus frame_ext_content(MiyuraInstance* inst, const FrameView& f) {
    const uint32_t nslots = inst->ext.count;
    for (uint32_t i = 0; i < nslots; ++i) inst->frame_blocks_by_slot[i] = nullptr;  // 每步重置，不留上一帧的指针
    const uint32_t cnt = f.extension_frame_count;
    if (cnt == 0) return MIYURA_OK;  // 零操作
    Diag dg;
    auto fail = [&](MiyuraStatus st, uint32_t field, int32_t k, int32_t chain, int32_t node, int32_t element) {
        diag_fail(&dg, st, STAGE_CONTENT, SUB_I, field, chain, node, k, element);
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
        if (inst->test_frame_error_sink) diag_write(dg, inst->test_frame_error_sink);
#endif
        return st;
    };
    // (i1) 步 1：块序（含重复）
    for (uint32_t k2 = 1; k2 < cnt; ++k2)
        if (f.ext_block(k2).extension_id <= f.ext_block(k2 - 1).extension_id)
            return fail(MIYURA_ERR_INVALID_ARGUMENT, MIYURA_FIELD_EXT_FRAME_ORDER, static_cast<int32_t>(k2), -1, -1, -1);
    // (i1) 步 2：启用态
    for (uint32_t k2 = 0; k2 < cnt; ++k2) {
        bool enabled = false;
        for (uint32_t i = 0; i < nslots && !enabled; ++i) enabled = (inst->ext.slots[i].d->id == f.ext_block(k2).extension_id);
        if (!enabled)
            return fail(MIYURA_ERR_INVALID_ARGUMENT, MIYURA_FIELD_EXT_FRAME_NOT_ENABLED, static_cast<int32_t>(k2), -1, -1, -1);
    }
    // (i2) 块内容：按 k 升序（即 extension_id 升序）
    for (uint32_t k2 = 0; k2 < cnt; ++k2) {
        const MiyuraExtensionFrameBlock& b = f.ext_block(k2);
        const ext::ExtSlot* sl = nullptr;
        for (uint32_t i = 0; i < nslots; ++i)
            if (inst->ext.slots[i].d->id == b.extension_id) sl = &inst->ext.slots[i];
        if (sl->d->validate_frame == nullptr)
            return fail(MIYURA_ERR_INVALID_ARGUMENT, ext_field_code(b.extension_id, 0x0001u), static_cast<int32_t>(k2), -1,
                        -1, -1);
        ext::ExtErr err{MIYURA_OK, 0u, -1, -1, -1};
        MiyuraStatus st = sl->d->validate_frame(inst, sl->params, sl->params_bytes, static_cast<const uint8_t*>(b.data),
                                                b.data_bytes, &err);
        if (st != MIYURA_OK)
            return fail(st, ext_field_code(b.extension_id, err.local_code), static_cast<int32_t>(k2), err.chain_index,
                        err.node_index, err.element_index);
    }
    for (uint32_t k2 = 0; k2 < cnt; ++k2)
        for (uint32_t i = 0; i < nslots; ++i)
            if (inst->ext.slots[i].d->id == f.ext_block(k2).extension_id) inst->frame_blocks_by_slot[i] = &f.ext_block(k2);
    return MIYURA_OK;
}

void write_output(const MiyuraInstance* inst, const uint8_t* state, MiyuraFrameOutput* out) {
    const Model& m = inst->model;
    StateView sv = make_state_view(inst->layout, const_cast<uint8_t*>(state));
    std::memcpy(out->node_positions, sv.p, sizeof(V3) * m.total_nodes);
    std::memcpy(out->node_matrices_unscaled, sv.mat_u, sizeof(M4) * m.total_nodes);
    std::memcpy(out->node_matrices_scaled, sv.mat_s, sizeof(M4) * m.total_nodes);
    if (m.total_terminals > 0) {
        std::memcpy(out->terminal_matrices_unscaled, sv.term_u, sizeof(M4) * m.total_terminals);
        std::memcpy(out->terminal_matrices_scaled, sv.term_s, sizeof(M4) * m.total_terminals);
    }
}

}  // namespace miyura
