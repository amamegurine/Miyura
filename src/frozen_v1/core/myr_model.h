// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_diag.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

struct NodeRefI {
    uint32_t chain;
    uint32_t node;
    uint8_t is_terminal;
};

struct NodeParam {
    float L;
    float r;
    float w;
    float eta;
    V3 r_rest;
    float f_dir;
    float k_force;
    float hmin[2];
    float hmax[2];
    uint8_t axis;
    uint8_t orient_enabled;
    uint32_t comp_first;
    uint32_t comp_count;
    NodeRefI orient[5];
    M4 M_ref;
};

struct ColliderParam {
    uint32_t type;
    uint32_t bone_a, bone_b;
    uint32_t slot_a, slot_b;
    float r;
    V3 a, b;
    uint8_t min_node;
    uint8_t ref_flags;
    uint64_t nx;
};

inline bool node_excluded(uint64_t nx, uint32_t k) { return ((nx >> (k <= 62u ? k : 63u)) & 1u) != 0u; }
inline bool point_gate_skip(const ColliderParam& cp, uint32_t g) { return cp.min_node > g || node_excluded(cp.nx, g); }
inline bool seg_gate_skip(const ColliderParam& cp, uint32_t g) {
    return cp.min_node > g || node_excluded(cp.nx, g) || node_excluded(cp.nx, g + 1u);
}

struct ChainParam {
    uint8_t has_ext;
    uint8_t collision_mode;
    uint8_t compute_mode;
    uint8_t first_pass;
    uint8_t stage_a_refresh;
    uint8_t has_terminal;
    uint8_t in_group;
    uint8_t zero_inject;
    uint8_t passive_stiff;
    uint8_t post_p3_static;
    uint8_t x9_shell_outward;
    uint8_t hinge_yield;
    uint8_t seg_dimless;
    uint8_t ground_final;
    uint32_t retention_k;
    NodeRefI parent;
    uint32_t ext_index;
    uint32_t top_chain;
    uint32_t N;
    int32_t target;
    float r0, L_term;
    V3 t_local, a_base, a_init, u_dir;
    float g, k_stiff, c_wind, mu, r_air, r_wet, move_cancel;
    uint32_t prim_first, prim_count;
    uint32_t sec_first, sec_count;
    uint32_t node_first;
    uint32_t flat;
    int32_t terminal_index;
};

struct Model {
    uint32_t M = 0;
    uint32_t M_ext = 0;
    uint32_t total_nodes = 0;
    uint32_t total_terminals = 0;
    uint32_t total_nonroot = 0;
    uint32_t total_colliders = 0;
    uint32_t total_companions = 0;
    uint32_t n_bones = 0;
    bool group_mode_enabled = false;
    bool any_group_chain = false;
    ChainParam* chains = nullptr;
    NodeParam* nodes = nullptr;
    ColliderParam* colliders = nullptr;
    NodeRefI* companions = nullptr;
    uint32_t* bones = nullptr;

    const ChainParam& chain(uint32_t c) const { return chains[c]; }
    const NodeParam& node(uint32_t c, uint32_t i) const { return nodes[chains[c].node_first + i - 1]; }
};

struct ModelCounts {
    uint32_t M, M_ext, total_nodes, total_terminals, total_nonroot, total_colliders, total_companions, n_bones;
};

MiyuraStatus validate_config(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts, bool out_too_small);

MiyuraStatus validate_config_pre(const MiyuraInstanceConfig* cfg, Diag* dg, bool out_too_small);
MiyuraStatus validate_config_content(const MiyuraInstanceConfig* cfg, Diag* dg, ModelCounts* counts);

MiyuraStatus validate_create_config(const MiyuraInstanceConfig* config, MiyuraInstance** out_instance,
                                    ModelCounts* counts, Diag* dg = nullptr);

void compute_counts(const MiyuraModelDesc* m, ModelCounts* out);

bool group_mode_of(const MiyuraModelDesc* m);
inline bool chain_in_group(bool group_mode, uint8_t compute_mode) {
    return group_mode ? (compute_mode != 1) : (compute_mode == 2);
}

MiyuraStatus validate_model_for_digest(const MiyuraModelDesc* model, uint32_t profile_version,
                                       const uint8_t* out_digest, ModelCounts* counts);

void build_model(const MiyuraModelDesc* desc, const MiyuraInstanceConfig* cfg, const ModelCounts& counts, Model* dst);

void refresh_hot_params(const MiyuraModelDesc* desc, Model* dst);

void compute_model_digest(const MiyuraModelDesc* model, uint32_t profile_version, uint8_t out[32]);
void compute_config_ext_digest(const MiyuraInstanceConfig* config, uint8_t out[32]);

constexpr uint32_t SZ_CHAIN_BASE = 152, SZ_CHAIN_EX = 176, SZ_CHAIN_EX2 = 200, SZ_CHAIN_EX3 = 216;
inline const MiyuraChainDescEx* chain_ex(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
inline const MiyuraChainDescEx* chain_ex2(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX2 ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
inline uint8_t chain_ref_flags(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    if (e == nullptr) return 0;
    const uint8_t* a = list ? e->secondary_env_collider_ref_flags : e->primary_collider_ref_flags;
    return a ? a[i] : 0;
}
inline uint32_t chain_retention_k(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    return e ? e->retention_k : 0u;
}
inline uint32_t chain_reserved3(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex2(c);
    return e ? e->reserved3 : 0u;
}
inline uint32_t chain_ex_v1_size(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX3
               ? SZ_CHAIN_EX3
               : (c->struct_size >= SZ_CHAIN_EX2 ? SZ_CHAIN_EX2 : (c->struct_size >= SZ_CHAIN_EX ? SZ_CHAIN_EX : SZ_CHAIN_BASE));
}
inline const MiyuraChainDescEx* chain_ex3(const MiyuraChainDesc* c) {
    return c->struct_size >= SZ_CHAIN_EX3 ? reinterpret_cast<const MiyuraChainDescEx*>(c) : nullptr;
}
inline uint64_t chain_node_exclude(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex3(c);
    if (e == nullptr) return 0;
    const uint64_t* a = list ? e->secondary_env_collider_node_exclude_mask : e->primary_collider_node_exclude_mask;
    return a ? a[i] : 0;
}
inline uint8_t chain_min_node(const MiyuraChainDesc* c, int list, uint32_t i) {
    const MiyuraChainDescEx* e = chain_ex(c);
    if (e == nullptr) return 0;
    const uint8_t* a = list ? e->secondary_env_collider_min_node : e->primary_collider_min_node;
    return a ? a[i] : 0;
}
inline uint32_t chain_flags(const MiyuraChainDesc* c) {
    const MiyuraChainDescEx* e = chain_ex(c);
    return e ? e->flags : 0u;
}

inline const MiyuraChainDesc* chain_at(const MiyuraModelDesc* m, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(m->chains);
    return reinterpret_cast<const MiyuraChainDesc*>(base + static_cast<size_t>(i) * m->chains[0].struct_size);
}
inline const MiyuraNodeDesc* node_at(const MiyuraChainDesc* c, uint32_t i) {
    const uint8_t* base = reinterpret_cast<const uint8_t*>(c->nodes);
    return reinterpret_cast<const MiyuraNodeDesc*>(base + static_cast<size_t>(i) * c->nodes[0].struct_size);
}

inline bool profile2_step_on_grid(float dt) {
    if (k::bits_of(dt) == 0u) return true;
    if (!(dt > 0.0f && dt <= 1.0f)) return false;
    const float s = dt * 16.0f;
    const uint32_t j = static_cast<uint32_t>(s);
    return j >= 1u && j <= 16u && static_cast<float>(j) == s && static_cast<float>(j) / 16.0f == dt;
}

inline bool is_finite(float f) {
    uint32_t u = k::bits_of(f);
    return (u & 0x7f800000u) != 0x7f800000u;
}
inline bool is_zero_bytes(const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    for (size_t i = 0; i < n; ++i)
        if (b[i]) return false;
    return true;
}
inline uint32_t config_diag_flags(const MiyuraInstanceConfig* c) { return c->struct_size >= 72u ? c->diag_flags : 0u; }
inline uint32_t config_diag_reserved(const MiyuraInstanceConfig* c) { return c->struct_size >= 72u ? c->diag_reserved : 0u; }

inline bool tail_zero(const void* s, uint32_t v1_size) {
    uint32_t sz = *static_cast<const uint32_t*>(s);
    if (sz <= v1_size) return true;
    return is_zero_bytes(static_cast<const uint8_t*>(s) + v1_size, sz - v1_size);
}

bool valid_rigid_transform(const MiyuraMat4x4& m);

}
