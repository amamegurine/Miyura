// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "common/myr_model.h"

namespace miyura {

namespace {

// Shared by chain and sheet collider overrides (stage 12, object = body index, sub = override index). columns: the real
// columns of a sheet, 0 for a chain.
MiyuraStatus validate_override(const MiyuraModelDesc* desc, const MiyuraColliderOverride& ov, ErrDetail* e,
                               int32_t body, int32_t k, uint32_t columns) {
    using O = MiyuraColliderOverride;
    const uint32_t s = MIYURA_STAGE_OVERRIDE;
    if (ov.struct_size != sizeof(MiyuraColliderOverride)) return efail(e, MIYURA_ERR_STRUCT_SIZE, s, MYR_OFF(O, struct_size), body, k);
    if ((ov.flags & ~MIYURA_COLL_OVR_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(O, flags), body, k);
    const bool one_column = (ov.flags & MIYURA_COLL_OVR_COLUMN) != 0u;
    if (one_column && columns == 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(O, flags), body, k);
    if (one_column ? ov.column >= columns : ov.column != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(O, column), body, k);
    if (ov.collider_index >= desc->collider_count) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(O, collider_index), body, k);
    }
    if (!is_finite_f32(ov.radius_scale)) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, s, MYR_OFF(O, radius_scale), body, k);
    if ((ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) && !(ov.radius_scale > 0.0f && ov.radius_scale <= 1.0f)) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(O, radius_scale), body, k);
    }
    return MIYURA_OK;
}

}  // namespace

MiyuraStatus validate_chains_desc(const MiyuraModelDesc* desc, ErrDetail* e) {
    using C = MiyuraChainDesc;
    const uint32_t s = MIYURA_STAGE_CHAIN;
    for (uint32_t c = 0; c < desc->chain_count; ++c) {
        const int32_t ci = static_cast<int32_t>(c);
        const MiyuraChainDesc& ch = desc->chains[c];
        if (ch.struct_size != sizeof(MiyuraChainDesc)) return efail(e, MIYURA_ERR_STRUCT_SIZE, s, MYR_OFF(C, struct_size), ci);
        if (ch.solver_profile > MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, solver_profile), ci);
        }
        if ((ch.flags & ~MIYURA_CHAIN_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, flags), ci);
        if (ch.node_count < MIYURA_MIN_NODES_PER_CHAIN || ch.node_count > MIYURA_MAX_NODES_PER_CHAIN) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, node_count), ci);
        }
        if (!ch.nodes) return efail(e, MIYURA_ERR_INVALID_ARG, s, MYR_OFF(C, nodes), ci);
        if (ch.collider_override_count > 0u && !ch.collider_overrides) {
            return efail(e, MIYURA_ERR_INVALID_ARG, s, MYR_OFF(C, collider_overrides), ci);
        }
        if (ch.root_transform_slot < 0 ||
            static_cast<uint32_t>(ch.root_transform_slot) >= desc->root_transform_slot_count) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, root_transform_slot), ci);
        }
        if (ch.ref_frame_slot < -1 ||
            (ch.ref_frame_slot >= 0 && static_cast<uint32_t>(ch.ref_frame_slot) >= desc->root_transform_slot_count)) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, ref_frame_slot), ci);
        }
        // stiffness_rate .. pin_blend_weight (13 floats from 32), side_history_normal .. air_damping
        // (8 floats from 112): all NON_FINITE_INPUT
        uint32_t nf = first_nonfinite(&ch, MYR_OFF(C, stiffness_rate), 13u);
        if (nf == MIYURA_ERROR_NO_FIELD) nf = first_nonfinite(&ch, MYR_OFF(C, side_history_normal), 8u);
        if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, s, nf, ci);
        const bool moving = (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
        struct Dom {
            bool bad;
            uint32_t off;
        };
        const Dom dom[] = {
            {ch.stiffness_rate < 0.0f, MYR_OFF(C, stiffness_rate)},
            {ch.damping_rate < 0.0f, MYR_OFF(C, damping_rate)},
            {!in_01(ch.root_linear_inertia_scale), MYR_OFF(C, root_linear_inertia_scale)},
            {!in_01(ch.root_angular_inertia_scale), MYR_OFF(C, root_angular_inertia_scale)},
            {!in_01(ch.wetness), MYR_OFF(C, wetness)},
            {ch.aero_drag < 0.0f, MYR_OFF(C, aero_drag)},
            {ch.aero_lift < 0.0f, MYR_OFF(C, aero_lift)},
            {!in_range(ch.wind_response, 0.0f, 4.0f), MYR_OFF(C, wind_response)},
            {ch.root_exit_margin < 0.0f, MYR_OFF(C, root_exit_margin)},
            {!in_01(ch.angle_limit_softness), MYR_OFF(C, angle_limit_softness)},
            {!in_01(ch.pin_blend_weight), MYR_OFF(C, pin_blend_weight)},
            {!in_01(ch.ref_frame_inertia_blend), MYR_OFF(C, ref_frame_inertia_blend)},
            {!in_01(ch.air_follow) || (!(ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) && ch.air_follow != 0.0f),
             MYR_OFF(C, air_follow)},
            {ch.stiffness_length < 0.0f || (!moving && ch.stiffness_length != 0.0f) ||
                 (moving && ch.stiffness_rate > 0.0f && !(ch.stiffness_length > 0.0f)),
             MYR_OFF(C, stiffness_length)},
            {ch.air_damping < 0.0f || (!moving && ch.air_damping != 0.0f), MYR_OFF(C, air_damping)},
            {(ch.flags & MIYURA_CHAIN_FLAG_SPEED_CAP) && !(ch.max_speed_mps > 0.0f), MYR_OFF(C, max_speed_mps)},
        };
        for (const Dom& d : dom) {
            if (d.bad) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, d.off, ci);
        }

        for (uint32_t i = 0; i < ch.node_count; ++i) {
            using N = MiyuraChainNodeDesc;
            const uint32_t sn = MIYURA_STAGE_CHAIN_NODE;
            const int32_t ni = static_cast<int32_t>(i);
            const MiyuraChainNodeDesc& nd = ch.nodes[i];
            if (nd.struct_size != sizeof(MiyuraChainNodeDesc)) {
                return efail(e, MIYURA_ERR_STRUCT_SIZE, sn, MYR_OFF(N, struct_size), ci, ni);
            }
            if ((nd.flags & ~MIYURA_NODE_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sn, MYR_OFF(N, flags), ci, ni);
            // rest_local_pos .. guard_radius: 15 consecutive floats from 8
            const uint32_t nnf = first_nonfinite(&nd, MYR_OFF(N, rest_local_pos), 15u);
            if (nnf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, sn, nnf, ci, ni);
            if ((i >= 1u && !(nd.bone_length > 0.0f)) || (i == 0u && nd.bone_length < 0.0f)) {
                return efail(e, MIYURA_ERR_VALIDATION_FAILED, sn, MYR_OFF(N, bone_length), ci, ni);
            }
            const float pi_lim = k::PI + 1.0e-4f;
            const Dom ndom[] = {
                {!(nd.mass > 0.0f), MYR_OFF(N, mass)},
                {nd.radius < 0.0f, MYR_OFF(N, radius)},
                {!in_range(nd.stiffness_mul, 0.0f, 4.0f), MYR_OFF(N, stiffness_mul)},
                {!in_range(nd.damping_mul, 0.0f, 4.0f), MYR_OFF(N, damping_mul)},
                {!in_range(nd.gravity_mul, 0.0f, 4.0f), MYR_OFF(N, gravity_mul)},
                {!in_range(nd.cone_limit_pos_x, 0.0f, pi_lim), MYR_OFF(N, cone_limit_pos_x)},
                {!in_range(nd.cone_limit_neg_x, 0.0f, pi_lim), MYR_OFF(N, cone_limit_neg_x)},
                {!in_range(nd.cone_limit_pos_z, 0.0f, pi_lim), MYR_OFF(N, cone_limit_pos_z)},
                {!in_range(nd.cone_limit_neg_z, 0.0f, pi_lim), MYR_OFF(N, cone_limit_neg_z)},
                {(nd.flags & MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED) && !(nd.max_angular_speed > 0.0f),
                 MYR_OFF(N, max_angular_speed)},
                {(nd.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) ? nd.guard_radius < 0.0f : nd.guard_radius != 0.0f, MYR_OFF(N, guard_radius)},
            };
            for (const Dom& d : ndom) {
                if (d.bad) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sn, d.off, ci, ni);
            }
        }

        for (uint32_t k = 0; k < ch.collider_override_count; ++k) {
            const MiyuraStatus ost = validate_override(desc, ch.collider_overrides[k], e, ci, static_cast<int32_t>(k), 0u);
            if (ost != MIYURA_OK) return ost;
        }
    }
    return MIYURA_OK;
}

MiyuraStatus validate_sheets_desc(const MiyuraModelDesc* desc, ErrDetail* e) {
    using S = MiyuraSheetDesc;
    const uint32_t ss = MIYURA_STAGE_SHEET;
    for (uint32_t s = 0; s < desc->sheet_count; ++s) {
        const int32_t si = static_cast<int32_t>(s);
        const MiyuraSheetDesc& sh = desc->sheets[s];
        auto fail = [&](MiyuraStatus st, uint32_t off, int32_t sub = -1) { return efail(e, st, ss, off, si, sub); };
        if (sh.struct_size != sizeof(MiyuraSheetDesc)) return fail(MIYURA_ERR_STRUCT_SIZE, MYR_OFF(S, struct_size));
        if (sh.reserved0 != 0u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, reserved0));
        if (sh.topology_kind > MIYURA_SHEET_TOPO_OPEN_GRID) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, topology_kind));
        if (sh.binding_mode > MIYURA_SHEET_BIND_SURFACE_MESH) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, binding_mode));
        if (sh.subdiv_level > 1u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, subdiv_level));
        if ((sh.flags & ~MIYURA_SHEET_FLAGS_KNOWN) != 0u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, flags));
        if (sh.row_count < 2u || sh.row_count > 256u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, row_count));
        if (sh.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING) {
            if (sh.col_count < 3u || sh.col_count > 256u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, col_count));
        } else {
            if (sh.col_count < 2u || sh.col_count > 256u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, col_count));
        }
        if (sh.xpbd_iterations < 1u || sh.xpbd_iterations > MIYURA_SHEET_MAX_XPBD_ITERATIONS) {
            return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, xpbd_iterations));
        }
        if (sh.root_transform_slot < 0 ||
            static_cast<uint32_t>(sh.root_transform_slot) >= desc->root_transform_slot_count) {
            return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, root_transform_slot));
        }
        if (sh.ref_frame_slot < -1 ||
            (sh.ref_frame_slot >= 0 && static_cast<uint32_t>(sh.ref_frame_slot) >= desc->root_transform_slot_count)) {
            return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, ref_frame_slot));
        }
        if (!sh.rest_positions_xyz) return fail(MIYURA_ERR_INVALID_ARG, MYR_OFF(S, rest_positions_xyz));
        if (sh.collider_override_count > 0u && !sh.collider_overrides) {
            return fail(MIYURA_ERR_INVALID_ARG, MYR_OFF(S, collider_overrides));
        }
        if (sh.column_attach) {
            using A = MiyuraSheetColumnAttach;
            for (uint32_t c = 0; c < sh.col_count; ++c) {
                const int32_t ai = static_cast<int32_t>(c);
                const MiyuraSheetColumnAttach& ca = sh.column_attach[c];
                if (ca.struct_size != sizeof(MiyuraSheetColumnAttach)) return fail(MIYURA_ERR_STRUCT_SIZE, MYR_OFF(A, struct_size), ai);
                if (ca.reserved0 != 0u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(A, reserved0), ai);
                if ((ca.flags & ~MIYURA_SHEET_ATTACH_FLAGS_KNOWN) != 0u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(A, flags), ai);
                if (ca.transform_slot < -1 ||
                    (ca.transform_slot >= 0 && static_cast<uint32_t>(ca.transform_slot) >= desc->root_transform_slot_count)) {
                    return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(A, transform_slot), ai);
                }
                const uint32_t nf = first_nonfinite(&ca, MYR_OFF(A, root_in_slot_rest), 16u);
                if (nf != MIYURA_ERROR_NO_FIELD) return fail(MIYURA_ERR_NON_FINITE_INPUT, nf, ai);
                const float* q = ca.root_in_slot_rest;
                for (uint32_t r = 12u; r < 16u; ++r) {
                    if (q[r] != (r == 15u ? 1.0f : 0.0f)) {
                        return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(A, root_in_slot_rest) + r * 4u, ai);
                    }
                }
            }
        }

        // area_density .. ref_frame_inertia_blend: 18 consecutive floats from 48
        const uint32_t nf = first_nonfinite(&sh, MYR_OFF(S, area_density), 18u);
        if (nf != MIYURA_ERROR_NO_FIELD) return fail(MIYURA_ERR_NON_FINITE_INPUT, nf);
        if (first_nonfinite(&sh, MYR_OFF(S, air_follow), 1u) != MIYURA_ERROR_NO_FIELD) {
            return fail(MIYURA_ERR_NON_FINITE_INPUT, MYR_OFF(S, air_follow));
        }
        struct Dom {
            bool bad;
            uint32_t off;
        };
        const Dom dom[] = {
            {!(sh.area_density > 0.0f), MYR_OFF(S, area_density)},
            {sh.warp_compliance < 0.0f, MYR_OFF(S, warp_compliance)},
            {sh.weft_compliance < 0.0f, MYR_OFF(S, weft_compliance)},
            {sh.shear_compliance < 0.0f, MYR_OFF(S, shear_compliance)},
            {sh.bend_compliance < 0.0f, MYR_OFF(S, bend_compliance)},
            {sh.edge_bend_boost < 1.0f, MYR_OFF(S, edge_bend_boost)},
            {sh.damping_rate < 0.0f, MYR_OFF(S, damping_rate)},
            {sh.aero_drag < 0.0f, MYR_OFF(S, aero_drag)},
            {sh.aero_lift < 0.0f, MYR_OFF(S, aero_lift)},
            {!in_01(sh.root_linear_inertia_scale), MYR_OFF(S, root_linear_inertia_scale)},
            {!in_01(sh.root_angular_inertia_scale), MYR_OFF(S, root_angular_inertia_scale)},
            {sh.thickness < 0.0f, MYR_OFF(S, thickness)},
            {!in_01(sh.surface_friction), MYR_OFF(S, surface_friction)},
            {!in_range(sh.wind_response, 0.0f, 4.0f), MYR_OFF(S, wind_response)},
            {!in_01(sh.pin_blend_weight), MYR_OFF(S, pin_blend_weight)},
            {!(sh.max_speed_mps > 0.0f), MYR_OFF(S, max_speed_mps)},
            {!in_01(sh.ref_frame_inertia_blend), MYR_OFF(S, ref_frame_inertia_blend)},
            {!in_01(sh.air_follow) || (!(sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) && sh.air_follow != 0.0f),
             MYR_OFF(S, air_follow)},
        };
        for (const Dom& d : dom) {
            if (d.bad) return fail(MIYURA_ERR_VALIDATION_FAILED, d.off);
        }

        // Per-element arrays: sub_index is the element (float or node) index.
        const uint32_t real_count = sh.col_count * sh.row_count;
        for (uint32_t i = 0; i < real_count * 3u; ++i) {
            if (!is_finite_f32(sh.rest_positions_xyz[i])) {
                return fail(MIYURA_ERR_NON_FINITE_INPUT, MYR_OFF(S, rest_positions_xyz), static_cast<int32_t>(i / 3u));
            }
        }
        if (sh.node_flags) {
            for (uint32_t i = 0; i < real_count; ++i) {
                if ((sh.node_flags[i] & ~MIYURA_SHEET_NODE_FLAGS_KNOWN) != 0u) {
                    return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, node_flags), static_cast<int32_t>(i));
                }
            }
        }
        if (sh.pin_weights) {
            for (uint32_t i = 0; i < real_count; ++i) {
                if (!is_finite_f32(sh.pin_weights[i])) {
                    return fail(MIYURA_ERR_NON_FINITE_INPUT, MYR_OFF(S, pin_weights), static_cast<int32_t>(i));
                }
                if (!in_01(sh.pin_weights[i])) {
                    return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(S, pin_weights), static_cast<int32_t>(i));
                }
            }
        }
        const MiyuraColliderOverride* last = nullptr;  // column overrides ascend by (collider, column)
        for (uint32_t k = 0; k < sh.collider_override_count; ++k) {
            const MiyuraColliderOverride& ov = sh.collider_overrides[k];
            const MiyuraStatus ost = validate_override(desc, ov, e, si, static_cast<int32_t>(k), sh.col_count);
            if (ost != MIYURA_OK) return ost;
            if ((ov.flags & MIYURA_COLL_OVR_COLUMN) == 0u) continue;
            if (last && (ov.collider_index < last->collider_index ||
                         (ov.collider_index == last->collider_index && ov.column <= last->column))) {
                return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_OVERRIDE, MYR_OFF(MiyuraColliderOverride, column), si,
                             static_cast<int32_t>(k));
            }
            last = &ov;
        }
    }
    return MIYURA_OK;
}

}  // namespace miyura
