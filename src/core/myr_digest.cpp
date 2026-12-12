// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 五项摘要的计算。见 digest.h。
#include "core/myr_digest.h"

#include <cstring>

#include "core/myr_model.h"
#include "core/myr_sha256.h"

namespace miyura {

void compute_topology_digest(const MiyuraModelDesc* m, uint32_t profile_version, uint8_t out[32]) {
    Sha256 h;
    h.update("SOYOGITP", 8);
    h.u32(1);  // digest_schema
    h.u32(profile_version);
    h.u32(m->chain_count);
    // 逐链交错：每链连续写 (a) 链头、(b) 全部非根节点、(c) 全部静态碰撞体，再进入下一条链
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        // (a)
        h.u8(s->has_external_parent);
        if (s->has_external_parent == 0) {
            h.u32(s->parent_ref.chain_index);
            h.u32(s->parent_ref.node_index);
            h.u8(s->parent_ref.is_terminal);
        }
        h.u8(s->collision_mode);
        h.u8(s->compute_mode);
        h.u8(s->first_pass_priority);
        h.u8(s->stage_a_refresh_matrices);
        h.u8(s->has_terminal_bone);
        h.u32(s->node_count);
        h.i32(s->target_chain_index);
        h.u32(s->primary_collider_count);
        h.u32(s->secondary_env_collider_count);
        // (b) 非根节点 i = 1..node_count-1 对应描述数组 nodes[i-1]（与 node_at(s, i') 0 基下标同一节点）
        for (uint32_t i = 0; i + 1 < s->node_count; ++i) {
            const MiyuraNodeDesc* n = node_at(s, i);
            h.u8(n->rotation_axis_order);
            h.u32(n->companion_count);
            for (uint32_t k = 0; k < n->companion_count; ++k) {
                h.u32(n->companions[k].chain_index);
                h.u32(n->companions[k].node_index);
            }
            h.u8(n->orient_ref.enabled);
            if (n->orient_ref.enabled == 1) {
                const MiyuraNodeRef* t[5] = {&n->orient_ref.target_n, &n->orient_ref.target_u, &n->orient_ref.target_d,
                                             &n->orient_ref.target_l, &n->orient_ref.target_r};
                for (const MiyuraNodeRef* r : t) {
                    h.u32(r->chain_index);
                    h.u32(r->node_index);
                    h.u8(r->is_terminal);
                }
            }
        }
        // (c) 先主、后二级环境
        for (uint32_t i = 0; i < s->primary_collider_count; ++i) {
            h.u32(s->primary_colliders[i].type);
            h.u32(s->primary_colliders[i].bone_id_a);
            h.u32(s->primary_colliders[i].bone_id_b);
        }
        for (uint32_t i = 0; i < s->secondary_env_collider_count; ++i) {
            h.u32(s->secondary_env_colliders[i].type);
            h.u32(s->secondary_env_colliders[i].bone_id_a);
            h.u32(s->secondary_env_colliders[i].bone_id_b);
        }
    }
    h.finish(out);
}

void compute_config_topology_digest(const MiyuraTimeAdapterConfig& t, const ext::ExtTable& table, uint8_t* scratch,
                                    uint8_t out[32]) {
    Sha256 h;
    h.update("SOYOGICT", 8);
    h.u32(1);
    h.u32(t.policy);
    h.f32(t.ref_frame_rate_hz);
    h.f32(t.fixed_step_ref_frames);
    h.u32(t.max_substeps);
    h.f32(t.max_variable_step_ref_frames);
    h.f32(t.teleport_distance_threshold);
    h.f32(t.teleport_angle_threshold_rad);
    h.u32(table.count);
    for (uint32_t i = 0; i < table.count; ++i) {  // slots 已按 extension_id 升序
        const ext::ExtSlot& s = table.slots[i];
        h.u32(s.d->id);
        h.u32(s.d->version);
        h.u32(s.topology_bytes);
        if (s.topology_bytes) {
            s.d->write_topology(s.params, s.params_bytes, scratch);
            h.update(scratch, s.topology_bytes);
        }
    }
    h.finish(out);
}

void compute_params_digest(const uint8_t md[32], const uint8_t cd[32], uint8_t out[32]) {
    Sha256 h;
    h.update("SOYOGIPR", 8);
    h.u32(1);
    h.update(md, 32);
    h.update(cd, 32);
    h.finish(out);
}

void digests_init(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg) {
    DigestCache& d = inst->digests;
    compute_topology_digest(cfg->model, cfg->profile_version, d.topology_digest);
    compute_config_topology_digest(inst->ta, inst->ext, inst->topo_scratch, d.config_topology_digest);
    digests_refresh_params(inst, cfg);
}

void digests_refresh_params(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg) {
    DigestCache& d = inst->digests;
    compute_model_digest(cfg->model, cfg->profile_version, d.model_digest);
    compute_config_ext_digest(cfg, d.config_ext_digest);
    compute_params_digest(d.model_digest, d.config_ext_digest, d.params_digest);
}

}  // namespace miyura
