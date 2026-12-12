// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 创建期全序配置校验：miyura_create 与 miyura_validate_config 共用，
// 每个失败点同时填写首个错误定位（Diag）。校验顺序严格为：
//   ① → ② → ③ → ⑨(b)[先退化后超限] → ⑨(c) → ⑨(d) → ⑨(e) → ⑨(f) → ⑨(h1) → ⑨(h2)
// 同层按规格文档序；①②③ 遍历按规格(iv) 截断。
// 全程不分配堆内存、无全局可变状态，可多线程并发。
#include <cstring>

#include "core/myr_diag.h"
#include "core/myr_ext.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"

namespace miyura {
namespace {

constexpr uint32_t SZ_CONFIG_W7E = 72;  // diag_flags + diag_reserved 作为一个追加单元
constexpr uint32_t SZ_CONFIG = 64, SZ_TA = 32, SZ_MODEL = 16, SZ_CHAIN = SZ_CHAIN_BASE, SZ_NODE = 200, SZ_EXT = 24;
// (iv) 截断上限
constexpr uint32_t CAP_CHAINS = MIYURA_MAX_CHAINS;                  // 256
constexpr uint32_t CAP_NODE_ARR = MIYURA_MAX_NODES_PER_CHAIN - 1;   // 511
constexpr uint32_t CAP_EXT = MIYURA_MAX_EXTENSIONS;                 // 64

inline bool fin(float f) { return is_finite(f); }
inline bool fin3(const MiyuraVec3& v) { return fin(v.x) && fin(v.y) && fin(v.z); }
inline bool nonneg(float f) { return fin(f) && f >= 0.0f; }
inline bool unit01(float f) { return fin(f) && f >= 0.0f && f <= 1.0f; }
inline float fabs_f(float f) { return k::bits(k::bits_of(f) & 0x7fffffffu); }
inline bool flag01(uint8_t v) { return v <= 1; }
inline uint32_t umin(uint32_t a, uint32_t b) { return a < b ? a : b; }
inline int32_t i32(uint32_t v) { return static_cast<int32_t>(v); }

// |len2(n) − 1| ≤ 1e-4
inline bool unit_len(const MiyuraVec3& v) {
    float d = len2(V3{v.x, v.y, v.z}) - 1.0f;
    return fabs_f(d) <= k::EPS_NORM;
}

#define V_TRY(expr)                              \
    do {                                         \
        MiyuraStatus st_ = (expr);               \
        if (st_ != MIYURA_OK) return st_;        \
    } while (0)

// 扩展条目数组元素访问：步长取第 0 元素 struct_size
inline const MiyuraExtensionSelection* ext_at(const MiyuraInstanceConfig* c, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(c->extensions);
    return reinterpret_cast<const MiyuraExtensionSelection*>(base + static_cast<size_t>(i) * c->extensions[0].struct_size);
}

// 第 i 个节点所在链的非根节点数组长度上限（(iii)(iv)）
inline uint32_t node_arr_len(const MiyuraChainDesc* ch) {
    return umin(ch->node_count >= 1 ? ch->node_count - 1 : 0u, CAP_NODE_ARR);
}

// 静态碰撞体列表访问
struct CollList {
    const MiyuraStaticCollider* arr;
    uint32_t n;
};
inline CollList coll_list(const MiyuraChainDesc* ch, int list) {
    return list ? CollList{ch->secondary_env_colliders, ch->secondary_env_collider_count}
                : CollList{ch->primary_colliders, ch->primary_collider_count};
}
inline uint32_t fcode_type(int list) { return list ? MIYURA_FIELD_SECONDARY_TYPE : MIYURA_FIELD_PRIMARY_TYPE; }
inline uint32_t fcode_bone_a(int list) { return list ? MIYURA_FIELD_SECONDARY_BONE_ID_A : MIYURA_FIELD_PRIMARY_BONE_ID_A; }
inline uint32_t fcode_bone_b(int list) { return list ? MIYURA_FIELD_SECONDARY_BONE_ID_B : MIYURA_FIELD_PRIMARY_BONE_ID_B; }
inline uint32_t fcode_radius(int list) { return list ? MIYURA_FIELD_SECONDARY_RADIUS : MIYURA_FIELD_PRIMARY_RADIUS; }
inline uint32_t fcode_pa(int list) { return list ? MIYURA_FIELD_SECONDARY_POINT_A : MIYURA_FIELD_PRIMARY_POINT_A; }
inline uint32_t fcode_pb(int list) { return list ? MIYURA_FIELD_SECONDARY_POINT_B : MIYURA_FIELD_PRIMARY_POINT_B; }

// ======================================================================== ①
MiyuraStatus model_null(const MiyuraModelDesc* m, Diag* dg) {
    if (m->struct_size < SZ_MODEL) return MIYURA_OK;  // 字段不可读，交 ② 报大小
    if (m->chain_count == 0) return MIYURA_OK;
    if (m->chains == nullptr)
        return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_MODEL_CHAINS);
    if (m->chains[0].struct_size < SZ_CHAIN) return MIYURA_OK;  // (ii)
    const uint32_t nc = umin(m->chain_count, CAP_CHAINS);
    for (uint32_t c = 0; c < nc; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        if (ch->struct_size < SZ_CHAIN) continue;
        if (ch->node_count >= 2 && ch->nodes == nullptr)
            return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CHAIN_NODES, i32(c));
        if (ch->primary_collider_count > 0 && ch->primary_colliders == nullptr)
            return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDERS, i32(c));
        if (ch->secondary_env_collider_count > 0 && ch->secondary_env_colliders == nullptr)
            return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CHAIN_SECONDARY_ENV_COLLIDERS,
                             i32(c));
        if (ch->node_count >= 2 && ch->nodes[0].struct_size >= SZ_NODE) {
            const uint32_t nn = node_arr_len(ch);
            for (uint32_t i = 0; i < nn; ++i) {
                const MiyuraNodeDesc* nd = node_at(ch, i);
                if (nd->struct_size < SZ_NODE) continue;
                if (nd->companion_count > 0 && nd->companions == nullptr)
                    return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_NODE_COMPANIONS, i32(c),
                                     i32(i + 1));
            }
        }
    }
    return MIYURA_OK;
}

MiyuraStatus st_null(const MiyuraInstanceConfig* cfg, Diag* dg) {
    if (cfg == nullptr) return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CONFIG_PTR);
    if (cfg->struct_size >= SZ_CONFIG) {
        if (cfg->model == nullptr)
            return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CONFIG_MODEL);
        if (cfg->extension_count > 0 && cfg->extensions == nullptr)
            return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CONFIG_EXTENSIONS);
        V_TRY(model_null(cfg->model, dg));
        if (cfg->extension_count > 0 && cfg->extensions[0].struct_size >= SZ_EXT) {
            const uint32_t ne = umin(cfg->extension_count, CAP_EXT);
            for (uint32_t i = 0; i < ne; ++i) {
                const MiyuraExtensionSelection* e = ext_at(cfg, i);
                if (e->struct_size < SZ_EXT) continue;
                if (e->params_bytes > 0 && e->params == nullptr)
                    return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_EXT_PARAMS, -1, -1,
                                     i32(i));
            }
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ②
MiyuraStatus model_size(const MiyuraModelDesc* m, Diag* dg) {
    if (m->struct_size < SZ_MODEL || !tail_zero(m, SZ_MODEL))
        return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_MODEL_STRUCT_SIZE);
    if (m->chain_count == 0) return MIYURA_OK;
    const uint32_t stride = m->chains[0].struct_size;
    if (stride < SZ_CHAIN)
        return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_CHAIN_STRUCT_SIZE, 0);
    const uint32_t nc = umin(m->chain_count, CAP_CHAINS);
    for (uint32_t c = 0; c < nc; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        if (ch->struct_size != stride || !tail_zero(ch, chain_ex_v1_size(ch)))  // 152 / 176 / 200 三档
            return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_CHAIN_STRUCT_SIZE,
                             i32(c));
        if (ch->node_count >= 2) {
            const uint32_t ns = ch->nodes[0].struct_size;
            if (ns < SZ_NODE)
                return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_NODE_STRUCT_SIZE,
                                 i32(c), 1);
            const uint32_t nn = node_arr_len(ch);
            for (uint32_t i = 0; i < nn; ++i) {
                const MiyuraNodeDesc* nd = node_at(ch, i);
                if (nd->struct_size != ns || !tail_zero(nd, SZ_NODE))
                    return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_NODE_STRUCT_SIZE,
                                     i32(c), i32(i + 1));
            }
        }
    }
    return MIYURA_OK;
}

MiyuraStatus st_size(const MiyuraInstanceConfig* cfg, Diag* dg) {
    // 只接受 64 或 >= 72；65 .. 71 拒收；> 72 时超出部分按尾部全零规则
    if (cfg->struct_size < SZ_CONFIG || (cfg->struct_size > SZ_CONFIG && cfg->struct_size < SZ_CONFIG_W7E) ||
        !tail_zero(cfg, cfg->struct_size >= SZ_CONFIG_W7E ? SZ_CONFIG_W7E : SZ_CONFIG))
        return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_CONFIG_STRUCT_SIZE);
    if (cfg->time_adapter.struct_size != SZ_TA)
        return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_TA_STRUCT_SIZE);
    V_TRY(model_size(cfg->model, dg));
    if (cfg->extension_count > 0) {
        const uint32_t es = cfg->extensions[0].struct_size;
        const uint32_t ne = umin(cfg->extension_count, CAP_EXT);
        if (es < SZ_EXT)
            return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_EXT_STRUCT_SIZE, -1, -1, 0);
        for (uint32_t i = 0; i < ne; ++i) {
            const MiyuraExtensionSelection* e = ext_at(cfg, i);
            if (e->struct_size != es || !tail_zero(e, SZ_EXT))
                return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_EXT_STRUCT_SIZE, -1,
                                 -1, i32(i));
            // 参数块外层：params_bytes 为 0 视为无参数块；1..3 或首 4 字节不符一律拒收
            if (e->params_bytes != 0) {
                uint32_t first = 0;
                if (e->params_bytes >= 4) std::memcpy(&first, e->params, 4);
                if (e->params_bytes < 4 || first != e->params_bytes)
                    return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0,
                                     MIYURA_FIELD_EXT_PARAMS_BLOCK_SIZE, -1, -1, i32(i));
            }
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ③
MiyuraStatus st_version(const MiyuraInstanceConfig* cfg, Diag* dg) {
    if (cfg->profile_version != MIYURA_PROFILE_VERSION_1 && cfg->profile_version != MIYURA_PROFILE_VERSION_2)
        return diag_fail(dg, MIYURA_ERR_UNSUPPORTED_VERSION, STAGE_VERSION, 0, MIYURA_FIELD_CONFIG_PROFILE_VERSION);
    if (cfg->extension_count > 0) {
        const uint32_t ne = umin(cfg->extension_count, CAP_EXT);
        for (uint32_t i = 0; i < ne; ++i) {
            const MiyuraExtensionSelection* e = ext_at(cfg, i);
            const ext::ExtDescriptor* d = ext::find(e->extension_id);
            if (d == nullptr)
                return diag_fail(dg, MIYURA_ERR_UNSUPPORTED_VERSION, STAGE_VERSION, 0, MIYURA_FIELD_EXT_ID, -1, -1,
                                 i32(i));
            d = ext::find(e->extension_id, e->version);  // 多版本扩展（X4 版本 1/2/3）
            if (d == nullptr)
                return diag_fail(dg, MIYURA_ERR_UNSUPPORTED_VERSION, STAGE_VERSION, 0, MIYURA_FIELD_EXT_VERSION, -1,
                                 -1, i32(i));
            if (!((d->profile_mask >> (cfg->profile_version - 1u)) & 1u))
                return diag_fail(dg, MIYURA_ERR_UNSUPPORTED_VERSION, STAGE_VERSION, 0,
                                 MIYURA_FIELD_EXT_PROFILE_MISMATCH, -1, -1, i32(i));
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ⑨(b)
// 去重碰撞骨骼数（仅 type∈{1..5}，bone_id_a 与类型 2/4 的 bone_id_b，排除哨兵）。
// 栈上哈希集合，超过 cap 即提前返回 cap+1（cap 必须 <= 4096，保证表不满）。
uint32_t distinct_bones(const MiyuraModelDesc* m, uint32_t cap) {
    constexpr uint32_t TS = 8192;
    uint32_t table[TS];
    for (uint32_t i = 0; i < TS; ++i) table[i] = MIYURA_BONE_ID_NONE;
    uint32_t count = 0;
    auto add = [&](uint32_t id) -> bool {  // 返回 false 表示已超 cap
        if (id == MIYURA_BONE_ID_NONE) return true;
        uint32_t h = (id * 2654435761u) >> 19;  // 13 位
        while (true) {
            if (table[h] == MIYURA_BONE_ID_NONE) {
                table[h] = id;
                ++count;
                return count <= cap;
            }
            if (table[h] == id) return true;
            h = (h + 1) & (TS - 1);
        }
    };
    const uint32_t nc = umin(m->chain_count, CAP_CHAINS);
    for (uint32_t c = 0; c < nc; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        for (int list = 0; list < 2; ++list) {
            CollList cl = coll_list(ch, list);
            const uint32_t n = umin(cl.n, MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN);
            for (uint32_t i = 0; i < n; ++i) {
                const MiyuraStaticCollider& s = cl.arr[i];
                if (s.type < 1 || s.type > 5) continue;
                if (!add(s.bone_id_a)) return cap + 1;
                if ((s.type == 2 || s.type == 4) && !add(s.bone_id_b)) return cap + 1;
            }
        }
    }
    return count;
}

MiyuraStatus b_degenerate(const MiyuraModelDesc* m, Diag* dg) {
    if (m->chain_count == 0)
        return diag_fail(dg, MIYURA_ERR_DEGENERATE_TOPOLOGY, STAGE_CONTENT, SUB_B, MIYURA_FIELD_MODEL_CHAIN_COUNT);
    const uint32_t nc = umin(m->chain_count, CAP_CHAINS);
    for (uint32_t c = 0; c < nc; ++c)
        if (chain_at(m, c)->node_count < 2)
            return diag_fail(dg, MIYURA_ERR_DEGENERATE_TOPOLOGY, STAGE_CONTENT, SUB_B, MIYURA_FIELD_CHAIN_NODE_COUNT,
                             i32(c));
    return MIYURA_OK;
}

MiyuraStatus b_limits_model(const MiyuraModelDesc* m, Diag* dg) {
    if (m->chain_count > MIYURA_MAX_CHAINS)
        return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_MODEL_CHAIN_COUNT);
    uint64_t total_comp = 0;
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        if (ch->node_count > MIYURA_MAX_NODES_PER_CHAIN)
            return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_CHAIN_NODE_COUNT, i32(c));
        if (ch->primary_collider_count > MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN)
            return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B,
                             MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_COUNT, i32(c));
        if (ch->secondary_env_collider_count > MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN)
            return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B,
                             MIYURA_FIELD_CHAIN_SECONDARY_ENV_COLLIDER_COUNT, i32(c));
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(ch, i);
            if (nd->companion_count > MIYURA_MAX_COMPANIONS_PER_NODE)
                return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_NODE_COMPANION_COUNT,
                                 i32(c), i32(i + 1));
            total_comp += nd->companion_count;
        }
    }
    if (total_comp > MIYURA_MAX_COMPANIONS_PER_INSTANCE)
        return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_INSTANCE_COMPANION_TOTAL);
    if (distinct_bones(m, MIYURA_MAX_COLLISION_BONES) > MIYURA_MAX_COLLISION_BONES)
        return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_INSTANCE_COLLISION_BONE_TOTAL);
    return MIYURA_OK;
}

// ======================================================================== ⑨(c)
inline bool noderef_reserved_zero(const MiyuraNodeRef& r) {
    return r.reserved[0] == 0 && r.reserved[1] == 0 && r.reserved[2] == 0;
}

MiyuraStatus model_enums(const MiyuraModelDesc* m, Diag* dg) {
    auto bad = [&](uint32_t code, int32_t c, int32_t n = -1, int32_t it = -1) {
        return diag_fail(dg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, STAGE_CONTENT, SUB_C, code, c, n, it);
    };
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        const int32_t ci = i32(c);
        if (!flag01(ch->has_external_parent)) return bad(MIYURA_FIELD_CHAIN_HAS_EXTERNAL_PARENT, ci);
        if (ch->collision_mode > 2) return bad(MIYURA_FIELD_CHAIN_COLLISION_MODE, ci);
        if (ch->compute_mode > 2) return bad(MIYURA_FIELD_CHAIN_COMPUTE_MODE, ci);
        if (!flag01(ch->first_pass_priority)) return bad(MIYURA_FIELD_CHAIN_FIRST_PASS_PRIORITY, ci);
        if (!flag01(ch->stage_a_refresh_matrices)) return bad(MIYURA_FIELD_CHAIN_STAGE_A_REFRESH_MATRICES, ci);
        if (!flag01(ch->has_terminal_bone)) return bad(MIYURA_FIELD_CHAIN_HAS_TERMINAL_BONE, ci);
        if (ch->reserved0[0] || ch->reserved0[1]) return bad(MIYURA_FIELD_CHAIN_RESERVED0, ci);
        if (ch->has_external_parent == 0 && !flag01(ch->parent_ref.is_terminal))
            return bad(MIYURA_FIELD_CHAIN_PARENT_REF_IS_TERMINAL, ci);
        if (!noderef_reserved_zero(ch->parent_ref)) return bad(MIYURA_FIELD_CHAIN_PARENT_REF_RESERVED, ci);
        if (ch->reserved1) return bad(MIYURA_FIELD_CHAIN_RESERVED1, ci);
        if (const MiyuraChainDescEx* ex = chain_ex(ch)) {
            if (ex->flags & ~MIYURA_CHAIN_FLAGS_KNOWN) return bad(MIYURA_FIELD_CHAIN_FLAGS, ci);
            if (ex->reserved2) return bad(MIYURA_FIELD_CHAIN_RESERVED2, ci);
        }
        if (chain_ex2(ch) != nullptr) {  // 增补二：按字段偏移序（ref_flags 主 → 二级 → reserved3）
            for (int list = 0; list < 2; ++list) {
                const uint32_t n = list ? ch->secondary_env_collider_count : ch->primary_collider_count;
                for (uint32_t i = 0; i < n; ++i)
                    if (chain_ref_flags(ch, list, i) & ~MIYURA_COLLIDER_REF_FLAGS_KNOWN)
                        return bad(list ? MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_REF_FLAGS
                                        : MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS,
                                   ci, -1, i32(i));
            }
            if (chain_reserved3(ch)) return bad(MIYURA_FIELD_CHAIN_RESERVED3, ci);
        }
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(ch, i);
            const int32_t ni = i32(i + 1);
            if (nd->rotation_axis_order > 1) return bad(MIYURA_FIELD_NODE_ROTATION_AXIS_ORDER, ci, ni);
            if (nd->reserved[0] || nd->reserved[1] || nd->reserved[2]) return bad(MIYURA_FIELD_NODE_RESERVED, ci, ni);
            const MiyuraOrientRefDesc& o = nd->orient_ref;
            if (!flag01(o.enabled)) return bad(MIYURA_FIELD_NODE_ORIENT_ENABLED, ci, ni);
            if (o.reserved[0] || o.reserved[1] || o.reserved[2]) return bad(MIYURA_FIELD_NODE_ORIENT_RESERVED, ci, ni);
            const MiyuraNodeRef* t[5] = {&o.target_n, &o.target_u, &o.target_d, &o.target_l, &o.target_r};
            for (uint32_t j = 0; j < 5; ++j) {
                if (o.enabled == 1 && !flag01(t[j]->is_terminal))
                    return bad(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 2u), ci, ni);
                if (!noderef_reserved_zero(*t[j])) return bad(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 3u), ci, ni);
            }
        }
        for (int list = 0; list < 2; ++list) {
            CollList cl = coll_list(ch, list);
            for (uint32_t i = 0; i < cl.n; ++i)
                if (cl.arr[i].type < 1 || cl.arr[i].type > 5) return bad(fcode_type(list), ci, -1, i32(i));
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ⑨(d)
MiyuraStatus ta_unused(const MiyuraTimeAdapterConfig& t, Diag* dg) {
    auto z = [](const auto& f) { return is_zero_bytes(&f, sizeof f); };
    auto bad = [&](uint32_t code) {
        return diag_fail(dg, MIYURA_ERR_INVALID_ARGUMENT, STAGE_CONTENT, SUB_D, code);
    };
    switch (t.policy) {
        case MIYURA_TIME_POLICY_MANUAL_ONLY:
            if (!z(t.ref_frame_rate_hz)) return bad(MIYURA_FIELD_TA_REF_FRAME_RATE_HZ);
            if (!z(t.fixed_step_ref_frames)) return bad(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
            if (!z(t.max_substeps)) return bad(MIYURA_FIELD_TA_MAX_SUBSTEPS);
            if (!z(t.max_variable_step_ref_frames)) return bad(MIYURA_FIELD_TA_MAX_VARIABLE_STEP_REF_FRAMES);
            if (!z(t.teleport_distance_threshold)) return bad(MIYURA_FIELD_TA_TELEPORT_DISTANCE_THRESHOLD);
            if (!z(t.teleport_angle_threshold_rad)) return bad(MIYURA_FIELD_TA_TELEPORT_ANGLE_THRESHOLD_RAD);
            break;
        case MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP:
        case MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY:  // 校验同策略 2
            if (!z(t.max_variable_step_ref_frames)) return bad(MIYURA_FIELD_TA_MAX_VARIABLE_STEP_REF_FRAMES);
            break;
        case MIYURA_TIME_POLICY_VARIABLE_DIRECT:
            if (!z(t.fixed_step_ref_frames)) return bad(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
            break;
        default: break;
    }
    return MIYURA_OK;
}

MiyuraStatus model_unused(const MiyuraModelDesc* m, uint32_t profile, Diag* dg) {
    auto bad = [&](uint32_t code, int32_t c, int32_t n = -1, int32_t it = -1) {
        return diag_fail(dg, MIYURA_ERR_INVALID_ARGUMENT, STAGE_CONTENT, SUB_D, code, c, n, it);
    };
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        const int32_t ci = i32(c);
        if (ch->has_external_parent == 1) {
            const MiyuraNodeRef& r = ch->parent_ref;
            if (r.chain_index != 0) return bad(MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, ci);
            if (r.node_index != 0) return bad(MIYURA_FIELD_CHAIN_PARENT_REF_NODE_INDEX, ci);
            if (r.is_terminal != 0) return bad(MIYURA_FIELD_CHAIN_PARENT_REF_IS_TERMINAL, ci);
        }
        if (ch->has_terminal_bone == 0 && k::bits_of(ch->terminal_length) != 0)
            return bad(MIYURA_FIELD_CHAIN_TERMINAL_LENGTH, ci);
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraOrientRefDesc& o = node_at(ch, i)->orient_ref;
            if (o.enabled == 0) {
                const int32_t ni = i32(i + 1);
                const MiyuraNodeRef* t[5] = {&o.target_n, &o.target_u, &o.target_d, &o.target_l, &o.target_r};
                for (uint32_t j = 0; j < 5; ++j) {
                    if (t[j]->chain_index != 0) return bad(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 0u), ci, ni);
                    if (t[j]->node_index != 0) return bad(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 1u), ci, ni);
                    if (t[j]->is_terminal != 0) return bad(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 2u), ci, ni);
                }
                if (!is_zero_bytes(&o.local_correction, sizeof o.local_correction))
                    return bad(MIYURA_FIELD_NODE_ORIENT_LOCAL_CORRECTION, ci, ni);
            }
        }
        for (int list = 0; list < 2; ++list) {
            CollList cl = coll_list(ch, list);
            for (uint32_t i = 0; i < cl.n; ++i) {
                const MiyuraStaticCollider& s = cl.arr[i];
                if (s.bone_id_a == MIYURA_BONE_ID_NONE) return bad(fcode_bone_a(list), ci, -1, i32(i));
                const bool two_bones = (s.type == 2 || s.type == 4);
                if (two_bones && s.bone_id_b == MIYURA_BONE_ID_NONE) return bad(fcode_bone_b(list), ci, -1, i32(i));
                if (!two_bones && s.bone_id_b != MIYURA_BONE_ID_NONE) return bad(fcode_bone_b(list), ci, -1, i32(i));
                if (s.type == 1 && !is_zero_bytes(&s.point_b, sizeof s.point_b))
                    return bad(fcode_pb(list), ci, -1, i32(i));
            }
        }
        // 增补二 /：档案 1 下 retention_k 为未使用字段，须为 0
        if (profile == MIYURA_PROFILE_VERSION_1 && chain_retention_k(ch) != 0)
            return bad(MIYURA_FIELD_CHAIN_RETENTION_K, ci);
    }
    return MIYURA_OK;
}

// 扩展编号重复（记后出现者，(d)）
MiyuraStatus ext_duplicates(const MiyuraInstanceConfig* cfg, Diag* dg) {
    const uint32_t ne = umin(cfg->extension_count, CAP_EXT);
    for (uint32_t i = 1; i < ne; ++i)
        for (uint32_t j = 0; j < i; ++j)
            if (ext_at(cfg, j)->extension_id == ext_at(cfg, i)->extension_id)
                return diag_fail(dg, MIYURA_ERR_INVALID_ARGUMENT, STAGE_CONTENT, SUB_D, MIYURA_FIELD_EXT_DUPLICATE_ID,
                                 -1, -1, i32(i));
    return MIYURA_OK;
}

// ======================================================================== ⑨(e)
// 节点 / 终端引用闭环。返回 true 表示通过；失败时按字段填写定位。
bool noderef_check(const MiyuraModelDesc* m, const MiyuraNodeRef& r, uint32_t fc_chain, uint32_t fc_node,
                   uint32_t fc_term, int32_t ci, int32_t ni, Diag* dg) {
    auto bad = [&](uint32_t code) {
        diag_fail(dg, MIYURA_ERR_INVALID_TOPOLOGY_REF, STAGE_CONTENT, SUB_E, code, ci, ni);
        return false;
    };
    if (r.chain_index >= m->chain_count) return bad(fc_chain);
    const MiyuraChainDesc* t = chain_at(m, r.chain_index);
    if (r.is_terminal == 1) {
        if (t->has_terminal_bone != 1) return bad(fc_term);
        if (r.node_index != 0) return bad(fc_node);
    } else if (r.node_index >= t->node_count) {
        return bad(fc_node);
    }
    return true;
}

MiyuraStatus model_refs(const MiyuraModelDesc* m, Diag* dg) {
    const bool group_mode = group_mode_of(m);
    auto bad = [&](uint32_t code, int32_t c, int32_t n = -1, int32_t it = -1) {
        return diag_fail(dg, MIYURA_ERR_INVALID_TOPOLOGY_REF, STAGE_CONTENT, SUB_E, code, c, n, it);
    };
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        const int32_t ci = i32(c);
        if (ch->has_external_parent == 0) {
            const MiyuraNodeRef& r = ch->parent_ref;
            if (r.chain_index >= c) return bad(MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, ci);  // 自反或非上游
            if (!noderef_check(m, r, MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, MIYURA_FIELD_CHAIN_PARENT_REF_NODE_INDEX,
                               MIYURA_FIELD_CHAIN_PARENT_REF_IS_TERMINAL, ci, -1, dg))
                return MIYURA_ERR_INVALID_TOPOLOGY_REF;
            // 分阶段管线链不得依附单链管线链
            const MiyuraChainDesc* up = chain_at(m, r.chain_index);
            if (chain_in_group(group_mode, ch->compute_mode) && !chain_in_group(group_mode, up->compute_mode))
                return bad(MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, ci);
        }
        if (ch->target_chain_index < -1) return bad(MIYURA_FIELD_CHAIN_TARGET_CHAIN_INDEX, ci);
        if (ch->target_chain_index >= 0 && static_cast<uint32_t>(ch->target_chain_index) >= c)
            return bad(MIYURA_FIELD_CHAIN_TARGET_CHAIN_INDEX, ci);
        if (ch->compute_mode == 1) {  // 单链顺序模式隔离
            if (ch->collision_mode != 0) return bad(MIYURA_FIELD_CHAIN_COLLISION_MODE, ci);
            if (ch->target_chain_index != -1) return bad(MIYURA_FIELD_CHAIN_TARGET_CHAIN_INDEX, ci);
            for (uint32_t i = 0; i + 1 < ch->node_count; ++i)
                if (node_at(ch, i)->companion_count != 0) return bad(MIYURA_FIELD_NODE_COMPANION_COUNT, ci, i32(i + 1));
        }
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(ch, i);
            const int32_t ni = i32(i + 1);
            for (uint32_t k2 = 0; k2 < nd->companion_count; ++k2) {
                const MiyuraCompanionRef& cr = nd->companions[k2];
                if (cr.chain_index == c || cr.chain_index >= m->chain_count)
                    return bad(MIYURA_FIELD_NODE_COMPANION_CHAIN_INDEX, ci, ni, i32(k2));
                const MiyuraChainDesc* t = chain_at(m, cr.chain_index);
                if (t->compute_mode == 1)  // 被指向
                    return bad(MIYURA_FIELD_NODE_COMPANION_CHAIN_INDEX, ci, ni, i32(k2));
                if (cr.node_index < 1 || cr.node_index >= t->node_count)
                    return bad(MIYURA_FIELD_NODE_COMPANION_NODE_INDEX, ci, ni, i32(k2));
                for (uint32_t j = 0; j < k2; ++j)
                    if (nd->companions[j].chain_index == cr.chain_index && nd->companions[j].node_index == cr.node_index)
                        return bad(MIYURA_FIELD_NODE_COMPANION_NODE_INDEX, ci, ni, i32(k2));
            }
            const MiyuraOrientRefDesc& o = nd->orient_ref;
            if (o.enabled == 1) {
                const MiyuraNodeRef* t[5] = {&o.target_n, &o.target_u, &o.target_d, &o.target_l, &o.target_r};
                for (uint32_t j = 0; j < 5; ++j)
                    if (!noderef_check(m, *t[j], MIYURA_FIELD_NODE_ORIENT_TARGET(j, 0u),
                                       MIYURA_FIELD_NODE_ORIENT_TARGET(j, 1u), MIYURA_FIELD_NODE_ORIENT_TARGET(j, 2u),
                                       ci, ni, dg))
                        return MIYURA_ERR_INVALID_TOPOLOGY_REF;
            }
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ⑨(f)
MiyuraStatus ta_domain(const MiyuraTimeAdapterConfig& t, uint32_t profile, Diag* dg) {
    if (t.policy == MIYURA_TIME_POLICY_MANUAL_ONLY) return MIYURA_OK;
    auto bad = [&](uint32_t code) {
        return diag_fail(dg, MIYURA_ERR_INVALID_DOMAIN, STAGE_CONTENT, SUB_F, code);
    };
    // 档案 2 下策略 3 不属于定义域
    if (profile == MIYURA_PROFILE_VERSION_2 && t.policy == MIYURA_TIME_POLICY_VARIABLE_DIRECT)
        return bad(MIYURA_FIELD_TA_POLICY);
    const bool p2 = (t.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP ||
                     t.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY);
    if (!(fin(t.ref_frame_rate_hz) && t.ref_frame_rate_hz > 0.0f)) return bad(MIYURA_FIELD_TA_REF_FRAME_RATE_HZ);
    if (p2 && !(fin(t.fixed_step_ref_frames) && t.fixed_step_ref_frames > 0.0f))
        return bad(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
    // 档案 2 下策略 2（及策略 4）的固定子步须在 {j / 16} 栅格上
    if (p2 && profile == MIYURA_PROFILE_VERSION_2 && !profile2_step_on_grid(t.fixed_step_ref_frames))
        return bad(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
    // max_substeps > 64 归 ⑨(f) INVALID_DOMAIN
    if (p2 && (t.max_substeps < 1 || t.max_substeps > MIYURA_MAX_SUBSTEPS)) return bad(MIYURA_FIELD_TA_MAX_SUBSTEPS);
    if (!p2 && t.max_substeps != 1) return bad(MIYURA_FIELD_TA_MAX_SUBSTEPS);
    if (!p2 && !(fin(t.max_variable_step_ref_frames) && t.max_variable_step_ref_frames > 0.0f))
        return bad(MIYURA_FIELD_TA_MAX_VARIABLE_STEP_REF_FRAMES);
    if (!nonneg(t.teleport_distance_threshold)) return bad(MIYURA_FIELD_TA_TELEPORT_DISTANCE_THRESHOLD);
    if (!(fin(t.teleport_angle_threshold_rad) && t.teleport_angle_threshold_rad >= 0.0f &&
          t.teleport_angle_threshold_rad <= k::PI))
        return bad(MIYURA_FIELD_TA_TELEPORT_ANGLE_THRESHOLD_RAD);
    return MIYURA_OK;
}

MiyuraStatus model_domain(const MiyuraModelDesc* m, uint32_t profile, Diag* dg) {
    auto bad = [&](uint32_t code, int32_t c, int32_t n = -1, int32_t it = -1) {
        return diag_fail(dg, MIYURA_ERR_INVALID_DOMAIN, STAGE_CONTENT, SUB_F, code, c, n, it);
    };
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        const int32_t ci = i32(c);
        if (!nonneg(ch->root_radius)) return bad(MIYURA_FIELD_CHAIN_ROOT_RADIUS, ci);
        if (ch->has_terminal_bone == 1 && !nonneg(ch->terminal_length)) return bad(MIYURA_FIELD_CHAIN_TERMINAL_LENGTH, ci);
        if (!fin3(ch->local_root_offset)) return bad(MIYURA_FIELD_CHAIN_LOCAL_ROOT_OFFSET, ci);
        if (!fin3(ch->base_root_rotation)) return bad(MIYURA_FIELD_CHAIN_BASE_ROOT_ROTATION, ci);
        if (!fin3(ch->init_root_rotation)) return bad(MIYURA_FIELD_CHAIN_INIT_ROOT_ROTATION, ci);
        {
            const MiyuraVec3& u = ch->directional_force_dir_local;
            const bool zero = (u.x == 0.0f && u.y == 0.0f && u.z == 0.0f);  // 临时处置：数值相等
            if (!fin3(u) || (!zero && !unit_len(u))) return bad(MIYURA_FIELD_CHAIN_DIRECTIONAL_FORCE_DIR_LOCAL, ci);
        }
        if (!nonneg(ch->gravity)) return bad(MIYURA_FIELD_CHAIN_GRAVITY, ci);
        if (!nonneg(ch->stiffness)) return bad(MIYURA_FIELD_CHAIN_STIFFNESS, ci);
        if (!nonneg(ch->wind_coeff)) return bad(MIYURA_FIELD_CHAIN_WIND_COEFF, ci);
        if (!nonneg(ch->chain_friction)) return bad(MIYURA_FIELD_CHAIN_FRICTION, ci);
        if (!unit01(ch->air_resistance)) return bad(MIYURA_FIELD_CHAIN_AIR_RESISTANCE, ci);
        if (!unit01(ch->wetness)) return bad(MIYURA_FIELD_CHAIN_WETNESS, ci);
        if (!(ch->move_cancel == -1.0f || unit01(ch->move_cancel))) return bad(MIYURA_FIELD_CHAIN_MOVE_CANCEL, ci);
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(ch, i);
            const int32_t ni = i32(i + 1);
            if (!nonneg(nd->rest_length)) return bad(MIYURA_FIELD_NODE_REST_LENGTH, ci, ni);
            if (!nonneg(nd->collision_radius)) return bad(MIYURA_FIELD_NODE_COLLISION_RADIUS, ci, ni);
            if (!(fin(nd->weight) && nd->weight >= k::W_MIN)) return bad(MIYURA_FIELD_NODE_WEIGHT, ci, ni);
            if (!unit01(nd->inertia_cancel)) return bad(MIYURA_FIELD_NODE_INERTIA_CANCEL, ci, ni);
            if (!fin3(nd->rest_local_target)) return bad(MIYURA_FIELD_NODE_REST_LOCAL_TARGET, ci, ni);
            if (!fin(nd->directional_force_mag)) return bad(MIYURA_FIELD_NODE_DIRECTIONAL_FORCE_MAG, ci, ni);
            if (!nonneg(nd->directional_force_scale)) return bad(MIYURA_FIELD_NODE_DIRECTIONAL_FORCE_SCALE, ci, ni);
            if (!(fin(nd->hinge_min[0]) && fin(nd->hinge_min[1]))) return bad(MIYURA_FIELD_NODE_HINGE_MIN, ci, ni);
            if (!(fin(nd->hinge_max[0]) && fin(nd->hinge_max[1]))) return bad(MIYURA_FIELD_NODE_HINGE_MAX, ci, ni);
            if (!(nd->hinge_min[0] <= nd->hinge_max[0] && nd->hinge_min[1] <= nd->hinge_max[1]))
                return bad(MIYURA_FIELD_NODE_HINGE_MAX, ci, ni);  // 铰链反转
            if (nd->orient_ref.enabled == 1) {
                const float* q = nd->orient_ref.local_correction.m;
                bool ok = true;
                for (int j = 0; j < 16; ++j)
                    if (!fin(q[j])) ok = false;
                if (!(q[12] == 0.0f && q[13] == 0.0f && q[14] == 0.0f && q[15] == 1.0f)) ok = false;
                if (!ok) return bad(MIYURA_FIELD_NODE_ORIENT_LOCAL_CORRECTION, ci, ni);
            }
        }
        for (int list = 0; list < 2; ++list) {
            CollList cl = coll_list(ch, list);
            for (uint32_t i = 0; i < cl.n; ++i) {
                const MiyuraStaticCollider& s = cl.arr[i];
                const int32_t it = i32(i);
                if (!nonneg(s.radius)) return bad(fcode_radius(list), ci, -1, it);
                if (!fin3(s.point_a)) return bad(fcode_pa(list), ci, -1, it);
                if (s.type != 1 && !fin3(s.point_b)) return bad(fcode_pb(list), ci, -1, it);
                if (s.type == 3 && !unit_len(s.point_b)) return bad(fcode_pb(list), ci, -1, it);
                if (s.type == 5 &&
                    !(s.point_a.x <= s.point_b.x && s.point_a.y <= s.point_b.y && s.point_a.z <= s.point_b.z))
                    return bad(fcode_pb(list), ci, -1, it);
                if (chain_min_node(ch, list, i) >= ch->node_count)  // 起始节点必须落在 [0, node_count - 1]
                    return bad(list ? MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_MIN_NODE
                                    : MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_MIN_NODE,
                               ci, -1, it);
            }
        }
        // 档案 2 下每链须显式给出 1..256（struct_size < 200 读作 0，同样越域）
        if (profile == MIYURA_PROFILE_VERSION_2) {
            const uint32_t k = chain_retention_k(ch);
            if (k < 1u || k > 256u) return bad(MIYURA_FIELD_CHAIN_RETENTION_K, ci);
        }
    }
    return MIYURA_OK;
}

// ======================================================================== ⑨(h)
// ⑨(h1)：按 extensions[] 数组下标升序逐扩展校验参数块内容
// 碰撞骨骼并集初值：模型静态碰撞体骨骼（与 distinct_bones 同一取集规则；⑨(b) 已保证 <= 4096）
void seed_model_bones(const MiyuraModelDesc* m, ext::BoneUnion* u) {
    const uint32_t nc = umin(m->chain_count, CAP_CHAINS);
    for (uint32_t c = 0; c < nc; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        for (int list = 0; list < 2; ++list) {
            CollList cl = coll_list(ch, list);
            const uint32_t n = umin(cl.n, MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN);
            for (uint32_t i = 0; i < n; ++i) {
                const MiyuraStaticCollider& s = cl.arr[i];
                if (s.type < 1 || s.type > 5) continue;
                u->add(s.bone_id_a);
                if (s.type == 2 || s.type == 4) u->add(s.bone_id_b);
            }
        }
    }
}

// bone_total：成功时写出模型与全部扩展的碰撞骨骼并集去重总数（未启用贡献骨骼的扩展时等于模型去重数）
MiyuraStatus h1_params(const MiyuraInstanceConfig* cfg, Diag* dg, uint32_t* bone_total) {
    ext::BoneUnion bones;
    bones.init();
    seed_model_bones(cfg->model, &bones);
    ext::ValidateCtx vctx{&bones};
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const MiyuraExtensionSelection* e = ext_at(cfg, i);
        const ext::ExtDescriptor* d = ext::find(e->extension_id, e->version);
        if (d == nullptr || d->validate_params == nullptr) continue;
        ext::ExtErr err{MIYURA_OK, 0u, -1, -1, -1};
        MiyuraStatus st = d->validate_params(cfg, &vctx, static_cast<const uint8_t*>(e->params), e->params_bytes, &err);
        if (st != MIYURA_OK)
            return diag_fail(dg, st, STAGE_CONTENT, SUB_H, ext_field_code(e->extension_id, err.local_code),
                             err.chain_index, err.node_index, i32(i), err.element_index);
    }
    *bone_total = bones.count;
    return MIYURA_OK;
}

// ⑨(h2)：64 位无符号整数求值
MiyuraStatus h2_limits(const MiyuraInstanceConfig* cfg, const ModelCounts& counts, Diag* dg) {
    uint64_t ext_sum = 0;
    for (uint32_t i = 0; i < cfg->extension_count; ++i) {
        const MiyuraExtensionSelection* e = ext_at(cfg, i);
        const ext::ExtDescriptor* d = ext::find(e->extension_id, e->version);
        uint64_t sb = (d && d->state_bytes) ? d->state_bytes(cfg, static_cast<const uint8_t*>(e->params), e->params_bytes) : 0u;
        if (sb > MIYURA_MAX_EXTENSION_STATE_BYTES)
            return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_H, MIYURA_FIELD_EXT_STATE_BYTES, -1, -1,
                             i32(i));
        ext_sum += sb;
    }
    const uint64_t base = make_state_layout(counts).float_end;
    const uint64_t sgex = (cfg->extension_count == 0) ? 0u : (8u + 12u * static_cast<uint64_t>(cfg->extension_count) + ext_sum);
    const uint64_t total = 128u + base + sgex + 112u;
    if (total > 0xFFFFFFFFull)
        return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_H, MIYURA_FIELD_INSTANCE_STATE_BYTES);
    return MIYURA_OK;
}

}  // namespace

// ======================================================================== 对外
void compute_counts(const MiyuraModelDesc* m, ModelCounts* out) {
    ModelCounts r{};
    r.M = m->chain_count;
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        if (ch->has_external_parent) ++r.M_ext;
        r.total_nodes += ch->node_count;
        r.total_nonroot += ch->node_count - 1;
        if (ch->has_terminal_bone) ++r.total_terminals;
        r.total_colliders += ch->primary_collider_count + ch->secondary_env_collider_count;
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) r.total_companions += node_at(ch, i)->companion_count;
    }
    r.n_bones = distinct_bones(m, MIYURA_MAX_COLLISION_BONES);
    *out = r;
}

MiyuraStatus validate_config_pre(const MiyuraInstanceConfig* cfg, Diag* dg, bool out_too_small) {
    V_TRY(st_null(cfg, dg));                                                       // ①
    if (out_too_small)                                                             // out 过小在 ① 之后、② 最先报
        return diag_fail(dg, MIYURA_ERR_INVALID_STRUCT_SIZE, STAGE_SIZE, 0, MIYURA_FIELD_NONE);
    V_TRY(st_size(cfg, dg));                                                       // ②
    V_TRY(st_version(cfg, dg));                                                    // ③
    return MIYURA_OK;
}

MiyuraStatus validate_config_content(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts) {
    const MiyuraModelDesc* m = cfg->model;
    V_TRY(b_degenerate(m, dg));                                                    // ⑨(b) 退化
    if (cfg->extension_count > MIYURA_MAX_EXTENSIONS)                              // ⑨(b) 超限（文档序：配置头最先）
        return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_CONFIG_EXTENSION_COUNT);
    V_TRY(b_limits_model(m, dg));
    for (uint32_t i = 0; i < cfg->extension_count; ++i)
        if (ext_at(cfg, i)->params_bytes > MIYURA_MAX_EXTENSION_PARAM_BYTES)
            return diag_fail(dg, MIYURA_ERR_LIMIT_EXCEEDED, STAGE_CONTENT, SUB_B, MIYURA_FIELD_EXT_PARAMS_BYTES, -1, -1,
                             i32(i));
    if (cfg->run_mode > MIYURA_RUN_MODE_FAST)                                      // ⑨(c)
        return diag_fail(dg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, STAGE_CONTENT, SUB_C, MIYURA_FIELD_CONFIG_RUN_MODE);
    if (config_diag_flags(cfg) & ~MIYURA_DIAG_FLAGS_KNOWN)                         // 紧接 0x0104
        return diag_fail(dg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, STAGE_CONTENT, SUB_C, MIYURA_FIELD_CONFIG_DIAG_FLAGS);
    if (config_diag_reserved(cfg) != 0)
        return diag_fail(dg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, STAGE_CONTENT, SUB_C, MIYURA_FIELD_CONFIG_DIAG_RESERVED);
    if (cfg->time_adapter.policy < 1 || cfg->time_adapter.policy > MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY)
        return diag_fail(dg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, STAGE_CONTENT, SUB_C, MIYURA_FIELD_TA_POLICY);
    V_TRY(model_enums(m, dg));
    V_TRY(ta_unused(cfg->time_adapter, dg));                                       // ⑨(d)
    V_TRY(model_unused(m, cfg->profile_version, dg));
    V_TRY(ext_duplicates(cfg, dg));
    V_TRY(model_refs(m, dg));                                                      // ⑨(e)
    V_TRY(ta_domain(cfg->time_adapter, cfg->profile_version, dg));                                       // ⑨(f)
    V_TRY(model_domain(m, cfg->profile_version, dg));
    uint32_t bone_total = 0;
    V_TRY(h1_params(cfg, dg, &bone_total));                                        // ⑨(h1)
    ModelCounts local{};
    compute_counts(m, &local);
    local.n_bones = bone_total;  // 碰撞骨骼并集
    V_TRY(h2_limits(cfg, local, dg));                                              // ⑨(h2)
    if (counts) *counts = local;
    return MIYURA_OK;
}

MiyuraStatus validate_config(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts, bool out_too_small) {
    V_TRY(validate_config_pre(cfg, dg, out_too_small));
    return validate_config_content(cfg, dg, counts);
}

MiyuraStatus validate_create_config(const MiyuraInstanceConfig* cfg, MiyuraInstance** out_instance,
                                    ModelCounts* counts, Diag* dg) {
    if (out_instance == nullptr) {
        // 与规格一致：config 为空同样报 NULL_POINTER；定位仍按 config 优先
        if (cfg == nullptr) return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_CONFIG_PTR);
        return diag_fail(dg, MIYURA_ERR_NULL_POINTER, STAGE_NULL, 0, MIYURA_FIELD_NONE);
    }
    return validate_config(cfg, dg, counts, false);
}

MiyuraStatus validate_model_for_digest(const MiyuraModelDesc* m, uint32_t profile_version, const uint8_t* out_digest,
                                       ModelCounts* counts) {
    if (m == nullptr || out_digest == nullptr) return MIYURA_ERR_NULL_POINTER;
    Diag* dg = nullptr;
    V_TRY(model_null(m, dg));
    V_TRY(model_size(m, dg));
    if (profile_version != MIYURA_PROFILE_VERSION_1 && profile_version != MIYURA_PROFILE_VERSION_2)
        return MIYURA_ERR_UNSUPPORTED_VERSION;
    V_TRY(b_degenerate(m, dg));
    V_TRY(b_limits_model(m, dg));
    V_TRY(model_enums(m, dg));
    V_TRY(model_unused(m, profile_version, dg));
    V_TRY(model_refs(m, dg));
    V_TRY(model_domain(m, profile_version, dg));
    compute_counts(m, counts);
    return MIYURA_OK;
}

}  // namespace miyura
