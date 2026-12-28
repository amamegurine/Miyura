// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_model_build.h"

#include <cstddef>


namespace miyura {

namespace {

// m back to a default Model, its vectors emptied but keeping their storage (a rebuild of the same structure then
// allocates nothing).
void reset_keep_capacity(Model& m) {
    auto chains = static_cast<std::vector<ChainParam>&&>(m.chains);
    auto nodes = static_cast<std::vector<NodeParam>&&>(m.nodes);
    auto overrides = static_cast<std::vector<OverrideParam>&&>(m.overrides);
    auto colliders = static_cast<std::vector<ColliderParam>&&>(m.colliders);
    auto sheets = static_cast<std::vector<SheetParam>&&>(m.sheets);
    auto particles = static_cast<std::vector<SheetParticleParam>&&>(m.sheet_particles);
    auto constraints = static_cast<std::vector<SheetConstraintParam>&&>(m.sheet_constraints);
    auto triangles = static_cast<std::vector<SheetTriangleParam>&&>(m.sheet_triangles);
    auto sheet_overrides = static_cast<std::vector<OverrideParam>&&>(m.sheet_overrides);
    auto col_attach = static_cast<std::vector<SheetColumnAttachParam>&&>(m.sheet_col_attach);
    m = Model{};
    auto put = [](auto& dst, auto& src) {
        src.clear();
        dst.swap(src);
    };
    put(m.chains, chains);
    put(m.nodes, nodes);
    put(m.overrides, overrides);
    put(m.colliders, colliders);
    put(m.sheets, sheets);
    put(m.sheet_particles, particles);
    put(m.sheet_constraints, constraints);
    put(m.sheet_triangles, triangles);
    put(m.sheet_overrides, sheet_overrides);
    put(m.sheet_col_attach, col_attach);
}

}  // namespace

MiyuraStatus build_model(const MiyuraModelDesc* desc, Model* out, ErrDetail* e) {
    return build_model_into(desc, *out, nullptr, e);
}

#define MYR_DOFF(T, f) static_cast<uint32_t>(offsetof(T, f))

MiyuraStatus check_same_structure(const Model& m, const MiyuraModelDesc* d, ErrDetail* e) {
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    if (d->chain_count != m.chain_count) return efail(e, V, MIYURA_STAGE_MODEL, MYR_DOFF(MiyuraModelDesc, chain_count));
    if (d->collider_count != m.collider_count)
        return efail(e, V, MIYURA_STAGE_MODEL, MYR_DOFF(MiyuraModelDesc, collider_count));
    if (d->sheet_count != m.sheet_count) return efail(e, V, MIYURA_STAGE_MODEL, MYR_DOFF(MiyuraModelDesc, sheet_count));
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        const MiyuraChainDesc& ch = d->chains[c];
        const int32_t ci = static_cast<int32_t>(c);
        if (ch.node_count != m.chains[c].node_count)
            return efail(e, V, MIYURA_STAGE_CHAIN, MYR_DOFF(MiyuraChainDesc, node_count), ci);
        if (ch.collider_override_count != m.chains[c].override_count)
            return efail(e, V, MIYURA_STAGE_CHAIN, MYR_DOFF(MiyuraChainDesc, collider_override_count), ci);
    }
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const MiyuraSheetDesc& sd = d->sheets[s];
        const SheetParam& sp = m.sheets[s];
        const int32_t si = static_cast<int32_t>(s);
        if (sd.topology_kind != sp.topology_kind)
            return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, topology_kind), si);
        if (sd.binding_mode != sp.binding_mode)
            return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, binding_mode), si);
        if (sd.subdiv_level != sp.subdiv_level)
            return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, subdiv_level), si);
        if (sd.col_count != sp.col_count) return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, col_count), si);
        if (sd.row_count != sp.row_count) return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, row_count), si);
        if (sd.collider_override_count != sp.override_count)
            return efail(e, V, MIYURA_STAGE_SHEET, MYR_DOFF(MiyuraSheetDesc, collider_override_count), si);
        if ((sd.column_attach != nullptr) != (sp.has_col_attach != 0u))
            return efail(e, V, MIYURA_STAGE_SHEET, MIYURA_ERROR_NO_FIELD, si);
        if (sheet_auto_warp(sd) != (sp.auto_warp_active != 0u))
            return efail(e, V, MIYURA_STAGE_SHEET, MIYURA_ERROR_NO_FIELD, si);
    }
    return MIYURA_OK;
}

MiyuraStatus build_model_into(const MiyuraModelDesc* desc, Model& m, SheetVirtualGrid* grid, ErrDetail* e) {
    MiyuraStatus st = validate_model_body(desc, e);
    if (st != MIYURA_OK) return st;

    reset_keep_capacity(m);
    m.chain_count = desc->chain_count;
    m.sheet_count = desc->sheet_count;
    m.collider_count = desc->collider_count;
    m.root_slot_count = desc->root_transform_slot_count;
    m.collider_slot_count = desc->collider_transform_slot_count;
    m.warmup_steps_default = desc->warmup_steps_default;
    m.gravity_mps2 = V3{norm_zero_f32(desc->gravity_mps2[0]),
                        norm_zero_f32(desc->gravity_mps2[1]),
                        norm_zero_f32(desc->gravity_mps2[2])};

    if (desc->time_config) {
        const MiyuraTimeConfig& tc = *desc->time_config;
        m.time.policy = tc.policy;
        m.time.max_substeps = tc.max_substeps;
        m.time.flags = tc.flags;
        m.time.fixed_dt_seconds = tc.fixed_dt_seconds;
        m.time.max_dt_clamp = tc.max_dt_clamp;
        m.time.time_scale = norm_zero_f32(tc.time_scale);
    }

    if (desc->ground_plane) {
        const MiyuraGroundPlane& gp = *desc->ground_plane;
        m.ground.flags = gp.flags;
        V3 n{gp.normal[0], gp.normal[1], gp.normal[2]};
        if (gp.flags & MIYURA_GROUND_FLAG_ENABLED) {
            n = normalize_or(n, V3{0.0f, 1.0f, 0.0f});
        }
        m.ground.normal = n;
        m.ground.offset = norm_zero_f32(gp.offset);
        m.ground.margin = norm_zero_f32(gp.margin);
        m.ground.restitution = norm_zero_f32(gp.restitution);
        m.ground.static_friction = norm_zero_f32(gp.static_friction);
        m.ground.dynamic_friction = norm_zero_f32(gp.dynamic_friction);
        m.ground.stiffness_scale = gp.stiffness_scale;
    }

    m.colliders.resize(m.collider_count);
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        const MiyuraColliderDesc& src = desc->colliders[k];
        ColliderParam& dst = m.colliders[k];
        dst.kind = src.kind;
        dst.flags = src.flags;
        dst.layer_mask = src.layer_mask;
        dst.transform_slot = src.transform_slot;
        dst.p0 = V3{norm_zero_f32(src.p0[0]), norm_zero_f32(src.p0[1]), norm_zero_f32(src.p0[2])};
        dst.p1 = V3{norm_zero_f32(src.p1[0]), norm_zero_f32(src.p1[1]), norm_zero_f32(src.p1[2])};
        if (src.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
            dst.p1 = normalize_or(dst.p1, V3{0.0f, 1.0f, 0.0f});
        }
        dst.radii = V3{norm_zero_f32(src.radii[0]), norm_zero_f32(src.radii[1]), norm_zero_f32(src.radii[2])};
        dst.barrier_width = norm_zero_f32(src.barrier_width);
        dst.barrier_stiffness = norm_zero_f32(src.barrier_stiffness);
        dst.surface_friction = norm_zero_f32(src.surface_friction);
        dst.one_sided_margin = norm_zero_f32(src.one_sided_margin);
        dst.outward_hint = V3{norm_zero_f32(src.outward_hint[0]),
                              norm_zero_f32(src.outward_hint[1]),
                              norm_zero_f32(src.outward_hint[2])};
    }

    m.chains.resize(m.chain_count);
    uint32_t total_nodes = 0u;
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        const MiyuraChainDesc& src = desc->chains[c];
        ChainParam& dst = m.chains[c];
        dst.solver_profile = src.solver_profile;
        dst.flags = src.flags;
        dst.node_count = src.node_count;
        dst.first_node = total_nodes;
        dst.root_transform_slot = src.root_transform_slot;
        dst.ref_frame_slot = src.ref_frame_slot;
        dst.collision_layer_mask = src.collision_layer_mask;
        dst.sheet_guard_mask = src.sheet_guard_mask;
        dst.stiffness_rate = norm_zero_f32(src.stiffness_rate);
        dst.damping_rate = norm_zero_f32(src.damping_rate);
        dst.gravity_scale = norm_zero_f32(src.gravity_scale);
        dst.root_linear_inertia_scale = norm_zero_f32(src.root_linear_inertia_scale);
        dst.root_angular_inertia_scale = norm_zero_f32(src.root_angular_inertia_scale);
        dst.wetness = norm_zero_f32(src.wetness);
        dst.aero_drag = norm_zero_f32(src.aero_drag);
        dst.aero_lift = norm_zero_f32(src.aero_lift);
        dst.wind_response = norm_zero_f32(src.wind_response);
        dst.air_follow = norm_zero_f32(src.air_follow);
        dst.stiffness_length = norm_zero_f32(src.stiffness_length);
        dst.air_damping = norm_zero_f32(src.air_damping);
        dst.max_speed_mps = (src.flags & MIYURA_CHAIN_FLAG_SPEED_CAP) ? src.max_speed_mps : 12.0f;
        dst.root_exit_margin = norm_zero_f32(src.root_exit_margin);
        dst.angle_limit_softness = norm_zero_f32(src.angle_limit_softness);
        dst.pin_blend_weight = norm_zero_f32(src.pin_blend_weight);
        dst.node_exclude_global_mask = src.node_exclude_global_mask;
        dst.side_history_normal = V3{norm_zero_f32(src.side_history_normal[0]),
                                     norm_zero_f32(src.side_history_normal[1]),
                                     norm_zero_f32(src.side_history_normal[2])};
        dst.side_history_threshold = norm_zero_f32(src.side_history_threshold);
        dst.ref_frame_inertia_blend = norm_zero_f32(src.ref_frame_inertia_blend);
        dst.first_override = static_cast<uint32_t>(m.overrides.size());
        dst.override_count = src.collider_override_count;

        for (uint32_t i = 0; i < src.node_count; ++i) {
            const MiyuraChainNodeDesc& ns = src.nodes[i];
            NodeParam np{};
            np.flags = ns.flags;
            np.rest_local_pos = V3{norm_zero_f32(ns.rest_local_pos[0]),
                                   norm_zero_f32(ns.rest_local_pos[1]),
                                   norm_zero_f32(ns.rest_local_pos[2])};
            np.rest_unit_dir = normalize_or(np.rest_local_pos, V3{0.0f, -1.0f, 0.0f});
            np.bone_length = norm_zero_f32(ns.bone_length);
            np.mass = ns.mass;
            np.radius = norm_zero_f32(ns.radius);
            np.stiffness_mul = norm_zero_f32(ns.stiffness_mul);
            np.damping_mul = norm_zero_f32(ns.damping_mul);
            np.gravity_mul = norm_zero_f32(ns.gravity_mul);
            np.cone_pos_x = norm_zero_f32(ns.cone_limit_pos_x);
            np.cone_neg_x = norm_zero_f32(ns.cone_limit_neg_x);
            np.cone_pos_z = norm_zero_f32(ns.cone_limit_pos_z);
            np.cone_neg_z = norm_zero_f32(ns.cone_limit_neg_z);
            np.max_angular_speed = norm_zero_f32(ns.max_angular_speed);
            np.guard_radius = (ns.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) ? norm_zero_f32(ns.guard_radius) : np.radius;
            m.nodes.push_back(np);
        }
        total_nodes += src.node_count;

        for (uint32_t k = 0; k < src.collider_override_count; ++k) {
            const MiyuraColliderOverride& os = src.collider_overrides[k];
            OverrideParam op{};
            op.collider_index = os.collider_index;
            op.flags = os.flags;
            op.radius_scale = (os.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) ? os.radius_scale : 1.0f;
            op.node_exclude_mask = os.node_exclude_mask;
            op.min_node_index = os.min_node_index;
            m.overrides.push_back(op);
        }
    }
    m.total_chain_nodes = total_nodes;

    // Build static sheet topology & level-1 virtual subdivision
    build_sheet_topology(desc, m, grid);

    compute_model_digest(m, m.digest);
    return MIYURA_OK;
}

}  // namespace miyura
