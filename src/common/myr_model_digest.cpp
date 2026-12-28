// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstddef>
#include <cstring>

#include "common/myr_model.h"
#include "common/myr_sha256.h"

namespace miyura {

namespace {

enum Cls { T, C, P };
constexpr uint32_t kNoOff = MIYURA_ERROR_NO_FIELD;
#define DOFF(S, f) static_cast<uint32_t>(offsetof(S, f))

// Walks the T and C items of the stream: counts them, records their words, or finds the first that differs from a
// recorded stream, with where it comes from (descriptor stage, field offset, object and sub index).
struct Locate {
    enum Mode { COUNT, RECORD, COMPARE } mode = COUNT;
    uint32_t* buf = nullptr;
    size_t n = 0u, cap = 0u;
    TcWhere at{}, hit{};
    bool found = false;
    void item(uint32_t v, uint32_t off) {
        if (mode == RECORD && n < cap) buf[n] = v;
        if (mode == COMPARE && !found && (n >= cap || buf[n] != v)) {
            found = true;
            hit = at;
            hit.field_offset = off;
        }
        ++n;
    }
};

// Routes each item of the field stream. Null sinks are skipped, so the 2.0 digest alone costs what it did.
struct Stream {
    Sha256* all = nullptr;
    Sha256* cls[3] = {nullptr, nullptr, nullptr};
    Locate* loc = nullptr;

    void where(uint32_t stage, int32_t obj = -1, int32_t sub = -1) {
        if (loc) loc->at = TcWhere{stage, kNoOff, obj, sub};
    }
    void u32(Cls k, uint32_t v, uint32_t off = kNoOff) {
        if (all) all->u32(v);
        if (cls[k]) cls[k]->u32(v);
        if (loc && k != P) loc->item(v, off);
    }
    void i32(Cls k, int32_t v, uint32_t off = kNoOff) { u32(k, static_cast<uint32_t>(v), off); }
    void f32(Cls k, float v, uint32_t off = kNoOff) {
        if (all) all->f32(v);
        if (cls[k]) cls[k]->f32(v);
        if (loc && k != P) {
            uint32_t b;
            std::memcpy(&b, &v, 4u);
            loc->item(b, off);
        }
    }
    void topology_only_u32(uint32_t v, uint32_t off) {
        if (cls[T]) cls[T]->u32(v);
        if (loc) loc->item(v, off);
    }
};

void override_items(Stream& h, const OverrideParam& ov) {
    using OD = MiyuraColliderOverride;
    h.u32(T, ov.collider_index, DOFF(OD, collider_index));
    h.u32(C, ov.flags, DOFF(OD, flags));
    h.f32(P, ov.radius_scale);
    h.u32(C, static_cast<uint32_t>(ov.node_exclude_mask & 0xffffffffULL), DOFF(OD, node_exclude_mask));
    h.u32(C, static_cast<uint32_t>(ov.node_exclude_mask >> 32), DOFF(OD, node_exclude_mask) + 4u);
    h.u32(C, ov.min_node_index, DOFF(OD, min_node_index));
    if (ov.flags & MIYURA_COLL_OVR_COLUMN) h.u32(C, ov.column, DOFF(OD, column));  // only then, so older digests stay
}

void field_stream(const Model& m, Stream& h) {
    using MD = MiyuraModelDesc;
    h.where(MIYURA_STAGE_MODEL);
    h.u32(T, m.chain_count, DOFF(MD, chain_count));
    h.u32(T, m.sheet_count, DOFF(MD, sheet_count));
    h.u32(T, m.collider_count, DOFF(MD, collider_count));
    h.u32(T, m.root_slot_count, DOFF(MD, root_transform_slot_count));
    h.u32(T, m.collider_slot_count, DOFF(MD, collider_transform_slot_count));
    h.u32(C, m.warmup_steps_default, DOFF(MD, warmup_steps_default));
    h.f32(P, m.gravity_mps2.x);
    h.f32(P, m.gravity_mps2.y);
    h.f32(P, m.gravity_mps2.z);

    using TC = MiyuraTimeConfig;
    h.where(MIYURA_STAGE_TIME);
    h.u32(C, m.time.policy, DOFF(TC, policy));
    h.u32(C, m.time.max_substeps, DOFF(TC, max_substeps));
    h.u32(C, m.time.flags, DOFF(TC, flags));
    h.f32(C, m.time.fixed_dt_seconds, DOFF(TC, fixed_dt_seconds));
    h.f32(C, m.time.max_dt_clamp, DOFF(TC, max_dt_clamp));
    h.f32(C, m.time.time_scale, DOFF(TC, time_scale));

    h.u32(P, m.ground.flags);
    h.f32(P, m.ground.normal.x);
    h.f32(P, m.ground.normal.y);
    h.f32(P, m.ground.normal.z);
    h.f32(P, m.ground.offset);
    h.f32(P, m.ground.margin);
    h.f32(P, m.ground.restitution);
    h.f32(P, m.ground.static_friction);
    h.f32(P, m.ground.dynamic_friction);
    h.f32(P, m.ground.stiffness_scale);

    using CD = MiyuraChainDesc;
    int32_t ci = 0;
    for (const ChainParam& ch : m.chains) {
        h.where(MIYURA_STAGE_CHAIN, ci++);
        h.u32(C, ch.solver_profile, DOFF(CD, solver_profile));
        h.u32(C, ch.flags, DOFF(CD, flags));
        h.u32(T, ch.node_count, DOFF(CD, node_count));
        h.i32(T, ch.root_transform_slot, DOFF(CD, root_transform_slot));
        h.i32(T, ch.ref_frame_slot, DOFF(CD, ref_frame_slot));
        h.u32(C, ch.collision_layer_mask, DOFF(CD, collision_layer_mask));
        h.u32(C, ch.sheet_guard_mask, DOFF(CD, sheet_guard_mask));
        h.f32(P, ch.stiffness_rate);
        h.f32(P, ch.damping_rate);
        h.f32(P, ch.gravity_scale);
        h.f32(P, ch.root_linear_inertia_scale);
        h.f32(P, ch.root_angular_inertia_scale);
        h.f32(P, ch.wetness);
        h.f32(P, ch.aero_drag);
        h.f32(P, ch.aero_lift);
        h.f32(P, ch.wind_response);
        h.f32(P, ch.max_speed_mps);
        h.f32(P, ch.root_exit_margin);
        h.f32(P, ch.angle_limit_softness);
        h.f32(P, ch.pin_blend_weight);
        h.u32(C, static_cast<uint32_t>(ch.node_exclude_global_mask & 0xffffffffULL), DOFF(CD, node_exclude_global_mask));
        h.u32(C, static_cast<uint32_t>(ch.node_exclude_global_mask >> 32), DOFF(CD, node_exclude_global_mask) + 4u);
        h.f32(P, ch.side_history_normal.x);
        h.f32(P, ch.side_history_normal.y);
        h.f32(P, ch.side_history_normal.z);
        h.f32(P, ch.side_history_threshold);
        h.f32(P, ch.ref_frame_inertia_blend);
        if (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) {  // only then, so older descriptors keep their digest
            h.f32(P, ch.air_follow);
            h.f32(P, ch.stiffness_length);
            h.f32(P, ch.air_damping);
        }
        h.u32(T, ch.override_count, DOFF(CD, collider_override_count));
    }
    // nodes and overrides are stored chain by chain: object = chain, sub = index in the chain
    uint32_t oc = 0u, oi = 0u;
    for (const NodeParam& nd : m.nodes) {
        while (oc < m.chain_count && oi >= m.chains[oc].node_count) oc++, oi = 0u;
        h.where(MIYURA_STAGE_CHAIN_NODE, static_cast<int32_t>(oc), static_cast<int32_t>(oi++));
        h.u32(C, nd.flags, DOFF(MiyuraChainNodeDesc, flags));
        h.f32(P, nd.rest_local_pos.x);
        h.f32(P, nd.rest_local_pos.y);
        h.f32(P, nd.rest_local_pos.z);
        h.f32(P, nd.bone_length);
        h.f32(P, nd.mass);
        h.f32(P, nd.radius);
        h.f32(P, nd.stiffness_mul);
        h.f32(P, nd.damping_mul);
        h.f32(P, nd.gravity_mul);
        h.f32(P, nd.cone_pos_x);
        h.f32(P, nd.cone_neg_x);
        h.f32(P, nd.cone_pos_z);
        h.f32(P, nd.cone_neg_z);
        h.f32(P, nd.max_angular_speed);
        if (nd.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) h.f32(P, nd.guard_radius);  // only then, so older digests stay
    }
    oc = 0u;
    oi = 0u;
    for (const OverrideParam& ov : m.overrides) {
        while (oc < m.chain_count && oi >= m.chains[oc].override_count) oc++, oi = 0u;
        h.where(MIYURA_STAGE_OVERRIDE, static_cast<int32_t>(oc), static_cast<int32_t>(oi++));
        override_items(h, ov);
    }
    using KD = MiyuraColliderDesc;
    int32_t ki = 0;
    for (const ColliderParam& cp : m.colliders) {
        h.where(MIYURA_STAGE_COLLIDER, ki++);
        h.u32(T, cp.kind, DOFF(KD, kind));
        h.u32(C, cp.flags, DOFF(KD, flags));
        h.u32(C, cp.layer_mask, DOFF(KD, layer_mask));
        h.i32(T, cp.transform_slot, DOFF(KD, transform_slot));
        h.f32(P, cp.p0.x);
        h.f32(P, cp.p0.y);
        h.f32(P, cp.p0.z);
        h.f32(P, cp.p1.x);
        h.f32(P, cp.p1.y);
        h.f32(P, cp.p1.z);
        h.f32(P, cp.radii.x);
        h.f32(P, cp.radii.y);
        h.f32(P, cp.radii.z);
        h.f32(P, cp.barrier_width);
        h.f32(P, cp.barrier_stiffness);
        h.f32(P, cp.surface_friction);
        h.f32(P, cp.one_sided_margin);
        h.f32(P, cp.outward_hint.x);
        h.f32(P, cp.outward_hint.y);
        h.f32(P, cp.outward_hint.z);
    }
    using SD = MiyuraSheetDesc;
    int32_t si = 0;
    for (const SheetParam& sh : m.sheets) {
        h.where(MIYURA_STAGE_SHEET, si++);
        h.u32(T, sh.topology_kind, DOFF(SD, topology_kind));
        h.u32(T, sh.binding_mode, DOFF(SD, binding_mode));
        h.u32(T, sh.subdiv_level, DOFF(SD, subdiv_level));
        h.u32(C, sh.flags, DOFF(SD, flags));
        h.u32(T, sh.col_count, DOFF(SD, col_count));
        h.u32(T, sh.row_count, DOFF(SD, row_count));
        h.u32(C, sh.xpbd_iterations, DOFF(SD, xpbd_iterations));
        h.i32(T, sh.root_transform_slot, DOFF(SD, root_transform_slot));
        h.i32(T, sh.ref_frame_slot, DOFF(SD, ref_frame_slot));
        h.u32(C, sh.collision_layer_mask, DOFF(SD, collision_layer_mask));
        h.f32(P, sh.area_density);
        h.f32(P, sh.warp_compliance);
        h.f32(P, sh.weft_compliance);
        h.f32(P, sh.shear_compliance);
        h.f32(P, sh.bend_compliance);
        h.f32(P, sh.edge_bend_boost);
        h.f32(P, sh.damping_rate);
        h.f32(P, sh.aero_drag);
        h.f32(P, sh.aero_lift);
        h.f32(P, sh.gravity_scale);
        h.f32(P, sh.root_linear_inertia_scale);
        h.f32(P, sh.root_angular_inertia_scale);
        h.f32(P, sh.thickness);
        h.f32(P, sh.surface_friction);
        h.f32(P, sh.wind_response);
        h.f32(P, sh.pin_blend_weight);
        h.f32(P, sh.max_speed_mps);
        h.f32(P, sh.ref_frame_inertia_blend);
        if (sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) h.f32(P, sh.air_follow);  // only then, so older descriptors keep their digest
        h.u32(T, sh.virt_cols, DOFF(SD, subdiv_level));  // derived from the subdivision (and rest shape)
        h.u32(T, sh.virt_rows, DOFF(SD, subdiv_level));
        h.u32(T, sh.auto_warp_active, DOFF(SD, rest_positions_xyz));
        h.u32(T, sh.override_count, DOFF(SD, collider_override_count));
        // the one item outside the field stream
        h.topology_only_u32(sh.has_col_attach ? 1u : 0u, DOFF(SD, column_attach));
        if (sh.has_col_attach) {  // hashed only when present, so 2.0 descriptors keep their digest
            for (uint32_t c = 0; c < sh.col_count; ++c) {
                const SheetColumnAttachParam& ca = m.sheet_col_attach[sh.first_col_attach + c];
                h.where(MIYURA_STAGE_SHEET, si - 1, static_cast<int32_t>(c));
                h.i32(T, ca.slot, DOFF(MiyuraSheetColumnAttach, transform_slot));
                h.u32(C, ca.rotation, DOFF(MiyuraSheetColumnAttach, flags));
                for (uint32_t e = 0; e < 16u; ++e) h.f32(P, ca.root_in_slot.m[e]);
            }
        }
    }
    oc = 0u;
    oi = 0u;
    for (const SheetParticleParam& sp : m.sheet_particles) {
        while (oc < m.sheet_count && oi >= m.sheets[oc].particle_count) oc++, oi = 0u;
        h.where(MIYURA_STAGE_SHEET, static_cast<int32_t>(oc), static_cast<int32_t>(oi++));  // sub: particle
        h.f32(P, sp.rest_local_pos.x);
        h.f32(P, sp.rest_local_pos.y);
        h.f32(P, sp.rest_local_pos.z);
        h.f32(P, sp.inv_mass);
        h.f32(P, sp.default_pin_weight);
        h.u32(C, sp.static_flags, DOFF(SD, node_flags));
    }
    oc = 0u;
    oi = 0u;
    for (const OverrideParam& ov : m.sheet_overrides) {
        while (oc < m.sheet_count && oi >= m.sheets[oc].override_count) oc++, oi = 0u;
        h.where(MIYURA_STAGE_OVERRIDE, static_cast<int32_t>(oc), static_cast<int32_t>(oi++));
        override_items(h, ov);
    }
}

}  // namespace

size_t tc_item_count(const Model& m) {
    Locate l;
    Stream h;
    h.loc = &l;
    field_stream(m, h);
    return l.n;
}

void tc_record(const Model& m, uint32_t* buf, size_t cap) {
    Locate l;
    l.mode = Locate::RECORD;
    l.buf = buf;
    l.cap = cap;
    Stream h;
    h.loc = &l;
    field_stream(m, h);
}

bool tc_first_diff(const Model& m, const uint32_t* buf, size_t n, TcWhere* out) {
    Locate l;
    l.mode = Locate::COMPARE;
    l.buf = const_cast<uint32_t*>(buf);
    l.cap = n;
    Stream h;
    h.loc = &l;
    field_stream(m, h);
    if (!l.found && l.n != n) {
        l.found = true;
        l.hit = TcWhere{MIYURA_STAGE_MODEL, kNoOff, -1, -1};
    }
    if (l.found && out) *out = l.hit;
    return l.found;
}

void compute_model_digest(const Model& m, uint8_t out_digest[32]) {
    Sha256 all;
    all.update("MYRMOD02", 8);
    all.u32(MIYURA_ABI_MAJOR);
    all.u32(0u);  // the minor word of the 2.0 model digest stays 0 under any library or descriptor minor
    Stream h;
    h.all = &all;
    field_stream(m, h);
    all.finish(out_digest);
}

void compute_digest_set(const Model& m, uint32_t profile_version, uint32_t run_mode, const MiyuraExtensionSelect* ext,
                        uint32_t ext_count, const ExtBlockRef* blocks, DigestSet* out) {
    Sha256 top, cfg, prm;
    top.update("MYRTOP21", 8);
    prm.update("MYRPRM21", 8);
    cfg.update("MYRCFG21", 8);
    cfg.u32(profile_version);
    cfg.u32(run_mode);
    cfg.u32(ext_count);
    for (uint32_t i = 0; i < ext_count; ++i) {
        cfg.u32(ext[i].id);
        cfg.u32(ext[i].version);
    }
    Stream h;
    h.cls[T] = &top;
    h.cls[C] = &cfg;
    h.cls[P] = &prm;
    field_stream(m, h);
    if (blocks) {
        Sha256* sinks[3] = {&top, &cfg, &prm};
        const char cls_char[3] = {'T', 'C', 'P'};
        for (uint32_t i = 0; i < ext_count; ++i) {
            const ExtBlockRef& b = blocks[i];
            const uint32_t words = b.bytes / 4u;
            for (int k = 0; k < 3; ++k) {
                uint32_t n = 0u;
                for (uint32_t w = 0; w < words; ++w) n += (ext_word_class(b, w) == cls_char[k]) ? 1u : 0u;
                sinks[k]->u32(b.id);
                sinks[k]->u32(b.version);
                sinks[k]->u32(n * 4u);
                for (uint32_t w = 0; w < words; ++w) {
                    if (ext_word_class(b, w) != cls_char[k]) continue;
                    uint32_t v;
                    std::memcpy(&v, b.params + 4u * w, 4u);
                    sinks[k]->u32(v);
                }
            }
        }
    }
    std::memcpy(out->model_v2, m.digest, 32);
    top.finish(out->topology);
    cfg.finish(out->config);
    prm.finish(out->params);
}

}  // namespace miyura
