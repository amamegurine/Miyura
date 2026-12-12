// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 模型拷贝与摘要编码。校验见 validate.cpp。
#include "myr_model.h"

#include <algorithm>
#include <cstring>
#include <vector>

#include "myr_sha256.h"
#include "core/myr_ext.h"

namespace miyura {
namespace {

inline bool fin(float f) { return is_finite(f); }
inline float fabs_f(float f) { return k::bits(k::bits_of(f) & 0x7fffffffu); }
inline V3 to_v3(const MiyuraVec3& v) { return V3{v.x, v.y, v.z}; }

// 静态碰撞体引用的活动碰撞骨骼（type∈{1..5} 的 bone_id_a + 类型 2/4 的 bone_id_b，排除哨兵；
// 此处配置已通过 ⑨(c)，type 恒在 {1..5}；⑨(b) 的计数见 validate.cpp distinct_bones，非法 type 项排除、(d) 违例项照计）
void collect_bones(const MiyuraModelDesc* m, const MiyuraInstanceConfig* cfg, std::vector<uint32_t>* out) {
    out->clear();
    // 并入全部已启用扩展贡献的碰撞骨骼（配置已通过校验，编号均已知）
    if (cfg != nullptr) {
        for (uint32_t k = 0; k < cfg->extension_count; ++k) {
            const uint8_t* base = reinterpret_cast<const uint8_t*>(cfg->extensions);
            const MiyuraExtensionSelection& e = *reinterpret_cast<const MiyuraExtensionSelection*>(
                base + static_cast<size_t>(k) * cfg->extensions[0].struct_size);  // 步长 struct_size
            const ext::ExtDescriptor* d = ext::find(e.extension_id, e.version);
            if (d == nullptr || d->collision_bones == nullptr) continue;
            d->collision_bones(static_cast<const uint8_t*>(e.params), e.params_bytes, out, [](void* sink, uint32_t id) {
                if (id != MIYURA_BONE_ID_NONE) static_cast<std::vector<uint32_t>*>(sink)->push_back(id);
            });
        }
    }
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        for (int list = 0; list < 2; ++list) {
            uint32_t n = list ? ch->secondary_env_collider_count : ch->primary_collider_count;
            const MiyuraStaticCollider* arr = list ? ch->secondary_env_colliders : ch->primary_colliders;
            for (uint32_t i = 0; i < n; ++i) {
                if (arr[i].bone_id_a != MIYURA_BONE_ID_NONE) out->push_back(arr[i].bone_id_a);
                if ((arr[i].type == 2 || arr[i].type == 4) && arr[i].bone_id_b != MIYURA_BONE_ID_NONE)
                    out->push_back(arr[i].bone_id_b);
            }
        }
    }
    std::sort(out->begin(), out->end());
    out->erase(std::unique(out->begin(), out->end()), out->end());
}

}  // namespace

// ---- 热参数（HP）字段赋值：build_model 与 refresh_hot_params 共用，保证两条路径不会漂移 ----
namespace {

void set_chain_hot(ChainParam& p, const MiyuraChainDesc* s) {
    p.r0 = s->root_radius;
    p.L_term = s->terminal_length;
    p.t_local = to_v3(s->local_root_offset);
    p.a_base = to_v3(s->base_root_rotation);
    p.a_init = to_v3(s->init_root_rotation);
    p.u_dir = to_v3(s->directional_force_dir_local);
    p.g = s->gravity;
    p.k_stiff = s->stiffness;
    p.c_wind = s->wind_coeff;
    p.mu = s->chain_friction;
    p.r_air = s->air_resistance;
    p.r_wet = s->wetness;
    p.move_cancel = s->move_cancel;
    p.zero_inject = (chain_flags(s) & MIYURA_CHAIN_FLAG_ZERO_INJECT) ? 1 : 0;
    p.passive_stiff = (chain_flags(s) & MIYURA_CHAIN_FLAG_PASSIVE_STIFF) ? 1 : 0;        // C3
    p.post_p3_static = (chain_flags(s) & MIYURA_CHAIN_FLAG_POST_P3_STATIC) ? 1 : 0;
    p.x9_shell_outward = (chain_flags(s) & MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD) ? 1 : 0;
    p.hinge_yield = (chain_flags(s) & MIYURA_CHAIN_FLAG_HINGE_YIELD) ? 1 : 0;
    p.seg_dimless = (chain_flags(s) & MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS) ? 1 : 0;
    p.ground_final = (chain_flags(s) & MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP) ? 1 : 0;
    p.retention_k = chain_retention_k(s);
}

void set_node_hot(NodeParam& n, const MiyuraNodeDesc* nd) {
    n.L = nd->rest_length;
    n.r = nd->collision_radius;
    n.w = nd->weight;
    n.eta = nd->inertia_cancel;
    n.r_rest = to_v3(nd->rest_local_target);
    n.f_dir = nd->directional_force_mag;
    n.k_force = nd->directional_force_scale;
    for (int a = 0; a < 2; ++a) { n.hmin[a] = nd->hinge_min[a]; n.hmax[a] = nd->hinge_max[a]; }
    std::memcpy(n.M_ref.m, nd->orient_ref.local_correction.m, sizeof n.M_ref.m);
}

void set_collider_hot(ColliderParam& cp, const MiyuraStaticCollider& a, const MiyuraChainDesc* s, int list, uint32_t i) {
    cp.min_node = chain_min_node(s, list, i);
    cp.ref_flags = chain_ref_flags(s, list, i);
    cp.nx = chain_node_exclude(s, list, i);
    cp.r = a.radius;
    cp.a = to_v3(a.point_a);
    cp.b = to_v3(a.point_b);
}

}  // namespace

// 分阶段群组管线判定（创建期推导；校验与构建共用）
bool group_mode_of(const MiyuraModelDesc* m) {
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* ch = chain_at(m, c);
        if (ch->collision_mode != 0 || ch->target_chain_index >= 0) return true;
        for (uint32_t i = 0; i + 1 < ch->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(ch, i);
            if (nd->companion_count > 0 || nd->orient_ref.enabled == 1) return true;
        }
    }
    return false;
}

// ================================================================ 公开（内部）入口
bool valid_rigid_transform(const MiyuraMat4x4& M) {
    const float* m = M.m;
    for (int i = 0; i < 16; ++i)
        if (!fin(m[i])) return false;
    if (!(m[12] == 0.0f && m[13] == 0.0f && m[14] == 0.0f && m[15] == 1.0f)) return false;
    V3 r[3] = {V3{m[0], m[1], m[2]}, V3{m[4], m[5], m[6]}, V3{m[8], m[9], m[10]}};
    for (int i = 0; i < 3; ++i) {
        float d = dot(r[i], r[i]) - 1.0f;
        if (!(fabs_f(d) <= k::EPS_ORTHO)) return false;
    }
    const int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
    for (auto& p : pairs)
        if (!(fabs_f(dot(r[p[0]], r[p[1]])) <= k::EPS_ORTHO)) return false;
    float a = (m[5] * m[10]) - (m[6] * m[9]);
    float b = (m[4] * m[10]) - (m[6] * m[8]);
    float c = (m[4] * m[9]) - (m[5] * m[8]);
    float det = ((m[0] * a) - (m[1] * b)) + (m[2] * c);
    return det > 0.0f;
}


void build_model(const MiyuraModelDesc* m, const MiyuraInstanceConfig* cfg, const ModelCounts& cnt, Model* d) {
    d->M = cnt.M;
    d->M_ext = cnt.M_ext;
    d->total_nodes = cnt.total_nodes;
    d->total_terminals = cnt.total_terminals;
    d->total_nonroot = cnt.total_nonroot;
    d->total_colliders = cnt.total_colliders;
    d->total_companions = cnt.total_companions;
    d->n_bones = cnt.n_bones;
    d->group_mode_enabled = group_mode_of(m);
    d->any_group_chain = false;

    std::vector<uint32_t> bones;
    collect_bones(m, cfg, &bones);
    for (uint32_t i = 0; i < cnt.n_bones; ++i) d->bones[i] = bones[i];
    auto slot_of = [&](uint32_t id) -> uint32_t {
        auto it = std::lower_bound(bones.begin(), bones.end(), id);
        return static_cast<uint32_t>(it - bones.begin());
    };

    uint32_t ext = 0, flat = 0, term = 0, node_i = 0, coll_i = 0, comp_i = 0;
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        ChainParam& p = d->chains[c];
        std::memset(&p, 0, sizeof p);
        p.has_ext = s->has_external_parent;
        p.collision_mode = s->collision_mode;
        p.compute_mode = s->compute_mode;
        p.first_pass = s->first_pass_priority;
        p.stage_a_refresh = s->stage_a_refresh_matrices;
        p.has_terminal = s->has_terminal_bone;
        p.in_group = chain_in_group(d->group_mode_enabled, s->compute_mode) ? 1 : 0;
        if (p.in_group) d->any_group_chain = true;
        p.parent = NodeRefI{s->parent_ref.chain_index, s->parent_ref.node_index, s->parent_ref.is_terminal};
        p.ext_index = p.has_ext ? ext++ : 0;
        p.top_chain = p.has_ext ? c : d->chains[s->parent_ref.chain_index].top_chain;
        p.N = s->node_count;
        p.target = s->target_chain_index;
        set_chain_hot(p, s);
        p.flat = flat;
        flat += s->node_count;
        p.terminal_index = p.has_terminal ? static_cast<int32_t>(term++) : -1;
        p.node_first = node_i;
        for (uint32_t i = 0; i + 1 < s->node_count; ++i) {
            const MiyuraNodeDesc* nd = node_at(s, i);
            NodeParam& n = d->nodes[node_i++];
            std::memset(&n, 0, sizeof n);
            set_node_hot(n, nd);
            n.axis = nd->rotation_axis_order;
            n.comp_first = comp_i;
            n.comp_count = nd->companion_count;
            for (uint32_t k2 = 0; k2 < nd->companion_count; ++k2)
                d->companions[comp_i++] = NodeRefI{nd->companions[k2].chain_index, nd->companions[k2].node_index, 0};
            n.orient_enabled = nd->orient_ref.enabled;
            const MiyuraNodeRef* t[5] = {&nd->orient_ref.target_n, &nd->orient_ref.target_u, &nd->orient_ref.target_d,
                                         &nd->orient_ref.target_l, &nd->orient_ref.target_r};
            for (int j = 0; j < 5; ++j) n.orient[j] = NodeRefI{t[j]->chain_index, t[j]->node_index, t[j]->is_terminal};
        }
        for (int list = 0; list < 2; ++list) {
            uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
            const MiyuraStaticCollider* arr = list ? s->secondary_env_colliders : s->primary_colliders;
            if (list == 0) { p.prim_first = coll_i; p.prim_count = n; }
            else { p.sec_first = coll_i; p.sec_count = n; }
            for (uint32_t i = 0; i < n; ++i) {
                ColliderParam& cp = d->colliders[coll_i++];
                std::memset(&cp, 0, sizeof cp);
                cp.type = arr[i].type;
                cp.bone_a = arr[i].bone_id_a;
                cp.bone_b = arr[i].bone_id_b;
                cp.slot_a = slot_of(arr[i].bone_id_a);
                cp.slot_b = (cp.type == 2 || cp.type == 4) ? slot_of(arr[i].bone_id_b) : 0;
                set_collider_hot(cp, arr[i], s, list, i);
            }
        }
    }
}

void compute_model_digest(const MiyuraModelDesc* m, uint32_t profile_version, uint8_t out[32]) {
    Sha256 h;
    h.update("SOYOGIMD", 8);
    h.u32(1);
    h.u32(profile_version);
    h.u32(m->chain_count);
    auto v3w = [&](const MiyuraVec3& v) { h.f32(v.x); h.f32(v.y); h.f32(v.z); };
    auto colw = [&](const MiyuraStaticCollider& s) {
        h.u32(s.type); h.u32(s.bone_id_a); h.u32(s.bone_id_b); h.f32(s.radius); v3w(s.point_a); v3w(s.point_b);
    };
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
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
        h.f32(s->root_radius);
        h.f32(s->terminal_length);
        v3w(s->local_root_offset);
        v3w(s->base_root_rotation);
        v3w(s->init_root_rotation);
        v3w(s->directional_force_dir_local);
        h.f32(s->gravity); h.f32(s->stiffness); h.f32(s->wind_coeff); h.f32(s->chain_friction);
        h.f32(s->air_resistance); h.f32(s->wetness); h.f32(s->move_cancel);
        for (uint32_t i = 0; i + 1 < s->node_count; ++i) {
            const MiyuraNodeDesc* n = node_at(s, i);
            h.f32(n->rest_length); h.f32(n->collision_radius); h.f32(n->weight); h.f32(n->inertia_cancel);
            v3w(n->rest_local_target);
            h.f32(n->directional_force_mag); h.f32(n->directional_force_scale);
            h.f32(n->hinge_min[0]); h.f32(n->hinge_min[1]); h.f32(n->hinge_max[0]); h.f32(n->hinge_max[1]);
            h.u8(n->rotation_axis_order);
            h.u32(n->companion_count);
            for (uint32_t k2 = 0; k2 < n->companion_count; ++k2) {
                h.u32(n->companions[k2].chain_index);
                h.u32(n->companions[k2].node_index);
            }
            h.u8(n->orient_ref.enabled);
            if (n->orient_ref.enabled == 1) {
                const MiyuraNodeRef* t[5] = {&n->orient_ref.target_n, &n->orient_ref.target_u, &n->orient_ref.target_d,
                                             &n->orient_ref.target_l, &n->orient_ref.target_r};
                for (auto* r : t) { h.u32(r->chain_index); h.u32(r->node_index); h.u8(r->is_terminal); }
                for (int j = 0; j < 16; ++j) h.f32(n->orient_ref.local_correction.m[j]);
            }
        }
        h.u32(s->primary_collider_count);
        for (uint32_t i = 0; i < s->primary_collider_count; ++i) colw(s->primary_colliders[i]);
        h.u32(s->secondary_env_collider_count);
        for (uint32_t i = 0; i < s->secondary_env_collider_count; ++i) colw(s->secondary_env_colliders[i]);
    }
    // C1 / C2 字段仅在存在非默认值时追加尾段（默认模型的摘要与改动前逐位相同，且与结构体大小无关）
    bool any_ext = false;
    for (uint32_t c = 0; c < m->chain_count && !any_ext; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        if (chain_flags(s) != 0) any_ext = true;
        for (int list = 0; list < 2 && !any_ext; ++list) {
            const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
            for (uint32_t i = 0; i < n; ++i)
                if (chain_min_node(s, list, i) != 0) { any_ext = true; break; }
        }
    }
    if (any_ext) {
        h.update("C1C2", 4);
        for (uint32_t c = 0; c < m->chain_count; ++c) {
            const MiyuraChainDesc* s = chain_at(m, c);
            h.u32(chain_flags(s));
            for (int list = 0; list < 2; ++list) {
                const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
                for (uint32_t i = 0; i < n; ++i) h.u8(chain_min_node(s, list, i));
            }
        }
    }
    // 增补二：C1EX（任一 ref_flags != 0）与 RTNK（任一 retention_k != 0）尾段；均不出现时摘要逐位不变
    bool any_ref = false, any_rtnk = false;
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        if (chain_retention_k(s) != 0) any_rtnk = true;
        for (int list = 0; list < 2 && !any_ref; ++list) {
            const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
            for (uint32_t i = 0; i < n; ++i)
                if (chain_ref_flags(s, list, i) != 0) { any_ref = true; break; }
        }
    }
    if (any_ref) {
        h.update("C1EX", 4);
        for (uint32_t c = 0; c < m->chain_count; ++c) {
            const MiyuraChainDesc* s = chain_at(m, c);
            for (int list = 0; list < 2; ++list) {
                const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
                for (uint32_t i = 0; i < n; ++i) h.u8(chain_ref_flags(s, list, i));
            }
        }
    }
    if (any_rtnk) {
        h.update("RTNK", 4);
        for (uint32_t c = 0; c < m->chain_count; ++c) h.u32(chain_retention_k(chain_at(m, c)));
    }
    // 增补三：NXMK（任一节点排除掩码 != 0）；全为 0 时摘要逐位不变
    bool any_nx = false;
    for (uint32_t c = 0; c < m->chain_count && !any_nx; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        for (int list = 0; list < 2 && !any_nx; ++list) {
            const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
            for (uint32_t i = 0; i < n; ++i)
                if (chain_node_exclude(s, list, i) != 0) { any_nx = true; break; }
        }
    }
    if (any_nx) {
        h.update("NXMK", 4);
        for (uint32_t c = 0; c < m->chain_count; ++c) {
            const MiyuraChainDesc* s = chain_at(m, c);
            for (int list = 0; list < 2; ++list) {
                const uint32_t n = list ? s->secondary_env_collider_count : s->primary_collider_count;
                for (uint32_t i = 0; i < n; ++i) {
                    const uint64_t v = chain_node_exclude(s, list, i);
                    h.u32(static_cast<uint32_t>(v & 0xFFFFFFFFu));
                    h.u32(static_cast<uint32_t>(v >> 32));
                }
            }
        }
    }
    h.finish(out);
}

// 仅刷新热参数（HP）。dst 必须是与 desc 拓扑完全相同（TI 一致）的模型；零分配。
void refresh_hot_params(const MiyuraModelDesc* m, Model* dst) {
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const MiyuraChainDesc* s = chain_at(m, c);
        ChainParam& p = dst->chains[c];
        set_chain_hot(p, s);
        for (uint32_t i = 0; i + 1 < s->node_count; ++i) set_node_hot(dst->nodes[p.node_first + i], node_at(s, i));
        for (uint32_t i = 0; i < s->primary_collider_count; ++i)
            set_collider_hot(dst->colliders[p.prim_first + i], s->primary_colliders[i], s, 0, i);
        for (uint32_t i = 0; i < s->secondary_env_collider_count; ++i)
            set_collider_hot(dst->colliders[p.sec_first + i], s->secondary_env_colliders[i], s, 1, i);
    }
}

void compute_config_ext_digest(const MiyuraInstanceConfig* cfg, uint8_t out[32]) {
    const MiyuraTimeAdapterConfig& t = cfg->time_adapter;
    Sha256 h;
    h.update("SOYOGICE", 8);
    h.u32(1);
    h.u32(t.policy);
    h.f32(t.ref_frame_rate_hz);
    h.f32(t.fixed_step_ref_frames);
    h.u32(t.max_substeps);
    h.f32(t.max_variable_step_ref_frames);
    h.f32(t.teleport_distance_threshold);
    h.f32(t.teleport_angle_threshold_rad);
    h.u32(cfg->extension_count);
    // 全部启用扩展按 extension_id 升序，逐项 id、version、params_bytes、params（配置已通过校验：id 互异，<= 64 项）
    const uint32_t n = cfg->extension_count;
    if (n > 0) {
        const uint8_t* base = reinterpret_cast<const uint8_t*>(cfg->extensions);
        const uint32_t stride = cfg->extensions[0].struct_size;
        bool used[MIYURA_MAX_EXTENSIONS] = {};
        for (uint32_t r = 0; r < n && r < MIYURA_MAX_EXTENSIONS; ++r) {
            const MiyuraExtensionSelection* best = nullptr;
            uint32_t bi = 0;
            for (uint32_t i = 0; i < n && i < MIYURA_MAX_EXTENSIONS; ++i) {
                if (used[i]) continue;
                const MiyuraExtensionSelection* e =
                    reinterpret_cast<const MiyuraExtensionSelection*>(base + static_cast<size_t>(i) * stride);
                if (best == nullptr || e->extension_id < best->extension_id) { best = e; bi = i; }
            }
            used[bi] = true;
            h.u32(best->extension_id);
            h.u32(best->version);
            h.u32(best->params_bytes);
            if (best->params_bytes) h.update(best->params, best->params_bytes);
        }
    }
    h.finish(out);
}

}  // namespace miyura
