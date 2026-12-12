// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_update_params 的核心。见 update.h。
// TI / HP 划分严格按规格表（rotation_axis_order、compute_mode、first_pass_priority、stage_a_refresh_matrices、
// collision_mode 为拓扑）。⑨(j) 遇首个 TI 差异返回 INVALID_ARGUMENT（stage 9、substage 10），
// 核心部分按规格文档序（配置 → 时间适配 → 模型 → 逐链〔链头 → 非根节点 → 主碰撞体 → 二级碰撞体〕），
// 扩展层随后：计数 → 按 extensions[] 下标升序逐条（id、version、拓扑投影）。
// 原子性：先把新 HP 构建到 model_staging 与各扩展 params_staging，之后一次性 memcpy 提交；
// 提交点之后无任何可失败操作。状态块、帧统计、碰撞缓存、read_output 均不触碰。
#include "core/myr_update.h"

#include <cstring>

#include "core/myr_digest.h"
#include "core/myr_ext.h"
#include "core/myr_model.h"

namespace miyura {
namespace {

inline const MiyuraExtensionSelection* ext_sel(const MiyuraInstanceConfig* c, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(c->extensions);
    return reinterpret_cast<const MiyuraExtensionSelection*>(base + static_cast<size_t>(i) * c->extensions[0].struct_size);
}
inline int32_t i32(uint32_t v) { return static_cast<int32_t>(v); }
// 位模式相同（浮点 TI 按精确位比较）
inline bool same_bits(float a, float b) { return k::bits_of(a) == k::bits_of(b); }

struct Jfail {
    Diag* dg;
    MiyuraStatus operator()(uint32_t code, int32_t chain = -1, int32_t node = -1, int32_t item = -1) const {
        return diag_fail(dg, MIYURA_ERR_INVALID_ARGUMENT, STAGE_CONTENT, SUB_J, code, chain, node, item, -1);
    }
};

inline uint32_t fc_type(int list) { return list ? MIYURA_FIELD_SECONDARY_TYPE : MIYURA_FIELD_PRIMARY_TYPE; }
inline uint32_t fc_bone_a(int list) { return list ? MIYURA_FIELD_SECONDARY_BONE_ID_A : MIYURA_FIELD_PRIMARY_BONE_ID_A; }
inline uint32_t fc_bone_b(int list) { return list ? MIYURA_FIELD_SECONDARY_BONE_ID_B : MIYURA_FIELD_PRIMARY_BONE_ID_B; }

// 核心层 TI（配置头、时间适配、模型、链、节点、静态碰撞体）
MiyuraStatus check_core_topology(const MiyuraInstance* inst, const MiyuraInstanceConfig* cfg, Diag* dg) {
    const Jfail J{dg};
    const Model& m = inst->model;
    if (cfg->profile_version != inst->profile_version) return J(MIYURA_FIELD_CONFIG_PROFILE_VERSION);
    if (cfg->run_mode != inst->run_mode) return J(MIYURA_FIELD_CONFIG_RUN_MODE);
    // 整个 time_adapter 为 TI（含浮点，按位比较）
    const MiyuraTimeAdapterConfig& a = cfg->time_adapter;
    const MiyuraTimeAdapterConfig& b = inst->ta;
    if (a.policy != b.policy) return J(MIYURA_FIELD_TA_POLICY);
    if (!same_bits(a.ref_frame_rate_hz, b.ref_frame_rate_hz)) return J(MIYURA_FIELD_TA_REF_FRAME_RATE_HZ);
    if (!same_bits(a.fixed_step_ref_frames, b.fixed_step_ref_frames)) return J(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
    if (a.max_substeps != b.max_substeps) return J(MIYURA_FIELD_TA_MAX_SUBSTEPS);
    if (!same_bits(a.max_variable_step_ref_frames, b.max_variable_step_ref_frames))
        return J(MIYURA_FIELD_TA_MAX_VARIABLE_STEP_REF_FRAMES);
    if (!same_bits(a.teleport_distance_threshold, b.teleport_distance_threshold))
        return J(MIYURA_FIELD_TA_TELEPORT_DISTANCE_THRESHOLD);
    if (!same_bits(a.teleport_angle_threshold_rad, b.teleport_angle_threshold_rad))
        return J(MIYURA_FIELD_TA_TELEPORT_ANGLE_THRESHOLD_RAD);

    const MiyuraModelDesc* md = cfg->model;
    if (md->chain_count != m.M) return J(MIYURA_FIELD_MODEL_CHAIN_COUNT);
    for (uint32_t c = 0; c < m.M; ++c) {
        const MiyuraChainDesc* s = chain_at(md, c);
        const ChainParam& p = m.chains[c];
        const int32_t ci = i32(c);
        if (s->has_external_parent != p.has_ext) return J(MIYURA_FIELD_CHAIN_HAS_EXTERNAL_PARENT, ci);
        if (s->collision_mode != p.collision_mode) return J(MIYURA_FIELD_CHAIN_COLLISION_MODE, ci);
        if (s->compute_mode != p.compute_mode) return J(MIYURA_FIELD_CHAIN_COMPUTE_MODE, ci);
        if (s->first_pass_priority != p.first_pass) return J(MIYURA_FIELD_CHAIN_FIRST_PASS_PRIORITY, ci);
        if (s->stage_a_refresh_matrices != p.stage_a_refresh) return J(MIYURA_FIELD_CHAIN_STAGE_A_REFRESH_MATRICES, ci);
        if (s->has_terminal_bone != p.has_terminal) return J(MIYURA_FIELD_CHAIN_HAS_TERMINAL_BONE, ci);
        if (p.has_ext == 0) {  // has_external_parent == 0 时 parent_ref 三成员为 TI
            if (s->parent_ref.chain_index != p.parent.chain) return J(MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, ci);
            if (s->parent_ref.node_index != p.parent.node) return J(MIYURA_FIELD_CHAIN_PARENT_REF_NODE_INDEX, ci);
            if (s->parent_ref.is_terminal != p.parent.is_terminal) return J(MIYURA_FIELD_CHAIN_PARENT_REF_IS_TERMINAL, ci);
        }
        if (s->node_count != p.N) return J(MIYURA_FIELD_CHAIN_NODE_COUNT, ci);
        if (s->target_chain_index != p.target) return J(MIYURA_FIELD_CHAIN_TARGET_CHAIN_INDEX, ci);
        if (s->primary_collider_count != p.prim_count) return J(MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_COUNT, ci);
        if (s->secondary_env_collider_count != p.sec_count) return J(MIYURA_FIELD_CHAIN_SECONDARY_ENV_COLLIDER_COUNT, ci);
        // 非根节点 1..N-1（描述数组 nodes[i-1]）
        for (uint32_t i = 1; i < p.N; ++i) {
            const MiyuraNodeDesc* nd = node_at(s, i - 1);
            const NodeParam& np = m.node(c, i);
            const int32_t ni = i32(i);
            if (nd->rotation_axis_order != np.axis) return J(MIYURA_FIELD_NODE_ROTATION_AXIS_ORDER, ci, ni);
            if (nd->companion_count != np.comp_count) return J(MIYURA_FIELD_NODE_COMPANION_COUNT, ci, ni);
            for (uint32_t q = 0; q < np.comp_count; ++q) {
                const NodeRefI& r = m.companions[np.comp_first + q];
                if (nd->companions[q].chain_index != r.chain)
                    return J(MIYURA_FIELD_NODE_COMPANION_CHAIN_INDEX, ci, ni, i32(q));
                if (nd->companions[q].node_index != r.node)
                    return J(MIYURA_FIELD_NODE_COMPANION_NODE_INDEX, ci, ni, i32(q));
            }
            if (nd->orient_ref.enabled != np.orient_enabled) return J(MIYURA_FIELD_NODE_ORIENT_ENABLED, ci, ni);
            if (np.orient_enabled == 1) {
                const MiyuraNodeRef* t[5] = {&nd->orient_ref.target_n, &nd->orient_ref.target_u, &nd->orient_ref.target_d,
                                             &nd->orient_ref.target_l, &nd->orient_ref.target_r};
                for (uint32_t j = 0; j < 5; ++j) {
                    if (t[j]->chain_index != np.orient[j].chain) return J(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 0u), ci, ni);
                    if (t[j]->node_index != np.orient[j].node) return J(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 1u), ci, ni);
                    if (t[j]->is_terminal != np.orient[j].is_terminal)
                        return J(MIYURA_FIELD_NODE_ORIENT_TARGET(j, 2u), ci, ni);
                }
            }
        }
        // 静态碰撞体：type、bone_id_a、bone_id_b 为 TI；radius、point_a、point_b 为 HP
        for (int list = 0; list < 2; ++list) {
            const uint32_t n = list ? p.sec_count : p.prim_count;
            const uint32_t first = list ? p.sec_first : p.prim_first;
            const MiyuraStaticCollider* arr = list ? s->secondary_env_colliders : s->primary_colliders;
            for (uint32_t i = 0; i < n; ++i) {
                const ColliderParam& cp = m.colliders[first + i];
                if (arr[i].type != cp.type) return J(fc_type(list), ci, -1, i32(i));
                if (arr[i].bone_id_a != cp.bone_a) return J(fc_bone_a(list), ci, -1, i32(i));
                if (arr[i].bone_id_b != cp.bone_b) return J(fc_bone_b(list), ci, -1, i32(i));
            }
        }
    }
    return MIYURA_OK;
}

// 扩展层 TI（⑨(j) 第 2 款）。扩展按 extension_id 集合匹配，与 extensions[] 排列无关。
MiyuraStatus check_ext_topology(const MiyuraInstance* inst, const MiyuraInstanceConfig* cfg, Diag* dg) {
    const Jfail J{dg};
    const ext::ExtTable& t = inst->ext;
    if (cfg->extension_count != t.count) return J(MIYURA_FIELD_CONFIG_EXTENSION_COUNT);
    for (uint32_t k = 0; k < cfg->extension_count; ++k) {
        const MiyuraExtensionSelection* e = ext_sel(cfg, k);
        const ext::ExtSlot* slot = nullptr;
        for (uint32_t i = 0; i < t.count; ++i)
            if (t.slots[i].d->id == e->extension_id) {
                slot = &t.slots[i];
                break;
            }
        if (slot == nullptr) return J(MIYURA_FIELD_EXT_ID, -1, -1, i32(k));
        const ext::ExtDescriptor* d = slot->d;
        if (e->version != d->version) return J(MIYURA_FIELD_EXT_VERSION, -1, -1, i32(k));
        // 拓扑投影逐字节比对。参数块字节数本身（struct_size）属拓扑：不等即视为投影差异
        // （同时保证热更新暂存区尺寸足够，提交不会越界）。
        const uint8_t* np = static_cast<const uint8_t*>(e->params);
        bool diff = (e->params_bytes != slot->params_bytes);
        if (!diff) {
            const uint32_t tb = d->topology_bytes ? d->topology_bytes(np, e->params_bytes) : 0u;
            if (tb != slot->topology_bytes) {
                diff = true;
            } else if (tb != 0) {
                uint8_t* fresh = inst->topo_scratch;
                uint8_t* cur = inst->topo_scratch + inst->topo_half;
                d->write_topology(np, e->params_bytes, fresh);
                d->write_topology(slot->params, slot->params_bytes, cur);
                diff = std::memcmp(fresh, cur, tb) != 0;
            }
        }
        if (diff)
            return diag_fail(dg, MIYURA_ERR_INVALID_ARGUMENT, STAGE_CONTENT, SUB_J,
                             ext_field_code(e->extension_id, EXT_LOCAL_TOPOLOGY_DIFF), -1, -1, i32(k), -1);
    }
    return MIYURA_OK;
}

}  // namespace

MiyuraStatus update_params_apply(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg, Diag* dg) {
    // ⑨(j)：核心层先、扩展层后
    MiyuraStatus st = check_core_topology(inst, cfg, dg);
    if (st != MIYURA_OK) return st;
    st = check_ext_topology(inst, cfg, dg);
    if (st != MIYURA_OK) return st;

    // 构建暂存：模型数组（拓扑部分沿用，热字段取自 new_config）与各扩展参数块
    Model& cur = inst->model;
    Model& stg = inst->model_staging;
    std::memcpy(stg.chains, cur.chains, sizeof(ChainParam) * cur.M);
    std::memcpy(stg.nodes, cur.nodes, sizeof(NodeParam) * cur.total_nonroot);
    std::memcpy(stg.colliders, cur.colliders, sizeof(ColliderParam) * cur.total_colliders);
    refresh_hot_params(cfg->model, &stg);
    for (uint32_t k = 0; k < cfg->extension_count; ++k) {
        const MiyuraExtensionSelection* e = ext_sel(cfg, k);
        for (uint32_t i = 0; i < inst->ext.count; ++i) {
            ext::ExtSlot& s = inst->ext.slots[i];
            if (s.d->id == e->extension_id) {
                if (e->params_bytes) std::memcpy(s.params_staging, e->params, e->params_bytes);
                break;
            }
        }
    }

    // ---- 提交点：以下全部为不可失败的 memcpy 与纯计算 ----
    std::memcpy(cur.chains, stg.chains, sizeof(ChainParam) * cur.M);
    std::memcpy(cur.nodes, stg.nodes, sizeof(NodeParam) * cur.total_nonroot);
    std::memcpy(cur.colliders, stg.colliders, sizeof(ColliderParam) * cur.total_colliders);
    for (uint32_t i = 0; i < inst->ext.count; ++i) {
        ext::ExtSlot& s = inst->ext.slots[i];
        if (s.params_bytes) std::memcpy(s.params, s.params_staging, s.params_bytes);
    }
    digests_refresh_params(inst, cfg);  // model_digest / config_ext_digest / params_digest
    inst->dtrack.flags = config_diag_flags(cfg);  // HP，自下一次计算调用起生效；不入任何摘要
    return MIYURA_OK;
}

}  // namespace miyura
