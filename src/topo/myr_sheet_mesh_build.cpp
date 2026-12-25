// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "topo/myr_sheet_topo.h"

namespace miyura {

namespace {

void build_sheet_mesh(Model& m, SheetParam& dst, SheetVirtualGrid& g) {
    const bool is_closed = g.is_closed;
    const bool auto_warp = g.auto_warp;
    const uint32_t Cv = g.Cv;
    const uint32_t Rv = g.Rv;
    const V3 ring_axis = g.ring_axis;
    const std::vector<V3>& row_center = g.row_center;
    std::vector<SheetParticleParam>& lp = g.lp;

    // Build deterministic triangles & compute per-particle lumped mass from 1/3 triangle areas
    const uint32_t n_weft_cols = is_closed ? Cv : (Cv - 1u);
    dst.first_triangle = static_cast<uint32_t>(m.sheet_triangles.size());
    std::vector<float>& area_acc = g.area_acc;
    area_acc.assign(lp.size(), 0.0f);
    float radial_sign_sum = 0.0f;
    for (uint32_t rv = 0; rv + 1u < Rv; ++rv) {
        for (uint32_t cv = 0; cv < n_weft_cols; ++cv) {
            const uint32_t cv1 = is_closed ? ((cv + 1u) % Cv) : (cv + 1u);
            const uint32_t i00 = rv * Cv + cv;
            const uint32_t i01 = (rv + 1u) * Cv + cv;
            const uint32_t i10 = rv * Cv + cv1;
            const uint32_t i11 = (rv + 1u) * Cv + cv1;

            auto add_tri = [&](uint32_t a, uint32_t b, uint32_t c) {
                m.sheet_triangles.push_back(SheetTriangleParam{a, b, c});
                const V3 e1 = sub(lp[b].rest_local_pos, lp[a].rest_local_pos);
                const V3 e2 = sub(lp[c].rest_local_pos, lp[a].rest_local_pos);
                const V3 n = cross(e1, e2);
                const float area = 0.5f * sqrt_f32(len2(n));
                const float third = area * (1.0f / 3.0f);
                area_acc[a] = area_acc[a] + third;
                area_acc[b] = area_acc[b] + third;
                area_acc[c] = area_acc[c] + third;
                if (is_closed) {
                    const uint32_t r_approx = auto_warp ? (rv / 2u) : rv;
                    const V3 ctr = row_center[r_approx];
                    const V3 p_mid = mul(1.0f / 3.0f,
                                         add(add(lp[a].rest_local_pos, lp[b].rest_local_pos),
                                             lp[c].rest_local_pos));
                    const V3 rad = sub(p_mid, ctr);
                    const V3 rad_perp = sub(rad, mul(dot(rad, ring_axis), ring_axis));
                    radial_sign_sum = radial_sign_sum + dot(n, rad_perp);
                }
            };
            // Consistent winding: t_weft = (p10 - p00), y_warp = (p01 - p00), cross(t_weft, y_warp)
            add_tri(i00, i10, i01);
            add_tri(i10, i11, i01);
        }
    }
    dst.triangle_count = static_cast<uint32_t>(m.sheet_triangles.size()) - dst.first_triangle;
    dst.normal_sign = (is_closed && radial_sign_sum < 0.0f) ? -1.0f : 1.0f;

    for (size_t k = 0; k < lp.size(); ++k) {
        if (lp[k].static_flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED) {
            lp[k].inv_mass = 0.0f;
        } else {
            const float mk = max_f(dst.area_density * area_acc[k], 1.0e-5f);
            lp[k].inv_mass = 1.0f / mk;
        }
        m.sheet_particles.push_back(lp[k]);
    }

    // Build deterministic static constraint table: WARP first (contiguous for edge CCD), WEFT, SHEAR, BEND
    dst.first_constraint = static_cast<uint32_t>(m.sheet_constraints.size());
    auto push_edge = [&](uint32_t a, uint32_t b, float comp, uint16_t kind, uint16_t eflags) {
        const float rest_l = sqrt_f32(len2(sub(lp[b].rest_local_pos, lp[a].rest_local_pos)));
        m.sheet_constraints.push_back(SheetConstraintParam{a, b, rest_l, comp, kind, eflags});
    };

    // 1. WARP edges (contiguous)
    for (uint32_t cv = 0; cv < Cv; ++cv) {
        const uint16_t bflag = (!is_closed && (cv == 0u || cv + 1u == Cv))
                                   ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY)
                                   : static_cast<uint16_t>(0u);
        for (uint32_t rv = 0; rv + 1u < Rv; ++rv) {
            push_edge(rv * Cv + cv, (rv + 1u) * Cv + cv, dst.warp_compliance,
                      static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_WARP), bflag);
        }
    }
    dst.warp_constraint_count = static_cast<uint32_t>(m.sheet_constraints.size()) - dst.first_constraint;

    // 2. WEFT edges
    for (uint32_t rv = 0; rv < Rv; ++rv) {
        const uint16_t bflag = (rv == 0u || rv + 1u == Rv)
                                   ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY)
                                   : static_cast<uint16_t>(0u);
        for (uint32_t cv = 0; cv < n_weft_cols; ++cv) {
            const uint32_t cv1 = is_closed ? ((cv + 1u) % Cv) : (cv + 1u);
            push_edge(rv * Cv + cv, rv * Cv + cv1, dst.weft_compliance,
                      static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_WEFT), bflag);
        }
    }

    // 3. SHEAR edges (both diagonals per quad)
    for (uint32_t rv = 0; rv + 1u < Rv; ++rv) {
        for (uint32_t cv = 0; cv < n_weft_cols; ++cv) {
            const uint32_t cv1 = is_closed ? ((cv + 1u) % Cv) : (cv + 1u);
            push_edge(rv * Cv + cv, (rv + 1u) * Cv + cv1, dst.shear_compliance,
                      static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_SHEAR), 0u);
            push_edge(rv * Cv + cv1, (rv + 1u) * Cv + cv, dst.shear_compliance,
                      static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_SHEAR), 0u);
        }
    }

    // 4. BEND edges (2-hop skip-1 warp & weft; OPEN_GRID + EDGE_ANTI_CURL divides boundary compliance)
    const bool anti_curl = (!is_closed) && ((dst.flags & MIYURA_SHEET_FLAG_EDGE_ANTI_CURL) != 0u);
    const float boundary_bend_comp = anti_curl ? (dst.bend_compliance / dst.edge_bend_boost) : dst.bend_compliance;
    if (Rv >= 3u) {
        for (uint32_t cv = 0; cv < Cv; ++cv) {
            const bool is_side = (!is_closed) && (cv == 0u || cv + 1u == Cv);
            const uint16_t bflag = is_side ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY) : 0u;
            const float comp = is_side ? boundary_bend_comp : dst.bend_compliance;
            for (uint32_t rv = 0; rv + 2u < Rv; ++rv) {
                push_edge(rv * Cv + cv, (rv + 2u) * Cv + cv, comp,
                          static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_BEND), bflag);
            }
        }
    }
    if (is_closed) {
        if (Cv >= 5u) {
            for (uint32_t rv = 0; rv < Rv; ++rv) {
                const uint16_t bflag = (rv + 1u == Rv)
                                           ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY)
                                           : 0u;
                for (uint32_t cv = 0; cv < Cv; ++cv) {
                    push_edge(rv * Cv + cv, rv * Cv + ((cv + 2u) % Cv), dst.bend_compliance,
                              static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_BEND), bflag);
                }
            }
        } else if (Cv == 4u) {
            for (uint32_t rv = 0; rv < Rv; ++rv) {
                const uint16_t bflag = (rv + 1u == Rv)
                                           ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY)
                                           : 0u;
                push_edge(rv * Cv + 0u, rv * Cv + 2u, dst.bend_compliance,
                          static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_BEND), bflag);
                push_edge(rv * Cv + 1u, rv * Cv + 3u, dst.bend_compliance,
                          static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_BEND), bflag);
            }
        }
    } else if (Cv >= 3u) {
        for (uint32_t rv = 0; rv < Rv; ++rv) {
            const bool is_bottom = (rv + 1u == Rv);
            const uint16_t bflag = is_bottom ? static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY) : 0u;
            const float comp = is_bottom ? boundary_bend_comp : dst.bend_compliance;
            for (uint32_t cv = 0; cv + 2u < Cv; ++cv) {
                push_edge(rv * Cv + cv, rv * Cv + (cv + 2u), comp,
                          static_cast<uint16_t>(MIYURA_SHEET_DBG_EDGE_BEND), bflag);
            }
        }
    }
    dst.constraint_count = static_cast<uint32_t>(m.sheet_constraints.size()) - dst.first_constraint;
}

}  // namespace

void build_sheet_topology(const MiyuraModelDesc* desc, Model& m, SheetVirtualGrid* scratch) {
    SheetVirtualGrid local;
    SheetVirtualGrid& grid = scratch ? *scratch : local;
    m.sheets.resize(m.sheet_count);
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const MiyuraSheetDesc& src = desc->sheets[s];
        SheetParam& dst = m.sheets[s];
        const uint32_t C = src.col_count;
        const uint32_t R = src.row_count;

        dst.topology_kind = src.topology_kind;
        dst.binding_mode = src.binding_mode;
        dst.subdiv_level = src.subdiv_level;
        dst.flags = src.flags;
        dst.col_count = C;
        dst.row_count = R;
        dst.xpbd_iterations = src.xpbd_iterations;
        dst.root_transform_slot = src.root_transform_slot;
        dst.ref_frame_slot = src.ref_frame_slot;
        dst.collision_layer_mask = src.collision_layer_mask;
        dst.area_density = src.area_density;
        dst.warp_compliance = norm_zero_f32(src.warp_compliance);
        dst.weft_compliance = norm_zero_f32(src.weft_compliance);
        dst.shear_compliance = norm_zero_f32(src.shear_compliance);
        dst.bend_compliance = norm_zero_f32(src.bend_compliance);
        dst.edge_bend_boost = src.edge_bend_boost;
        dst.damping_rate = norm_zero_f32(src.damping_rate);
        dst.aero_drag = norm_zero_f32(src.aero_drag);
        dst.aero_lift = norm_zero_f32(src.aero_lift);
        dst.gravity_scale = norm_zero_f32(src.gravity_scale);
        dst.root_linear_inertia_scale = norm_zero_f32(src.root_linear_inertia_scale);
        dst.root_angular_inertia_scale = norm_zero_f32(src.root_angular_inertia_scale);
        dst.thickness = norm_zero_f32(src.thickness);
        dst.surface_friction = norm_zero_f32(src.surface_friction);
        dst.wind_response = norm_zero_f32(src.wind_response);
        dst.air_follow = norm_zero_f32(src.air_follow);
        dst.pin_blend_weight = norm_zero_f32(src.pin_blend_weight);
        dst.max_speed_mps = src.max_speed_mps;
        dst.ref_frame_inertia_blend = norm_zero_f32(src.ref_frame_inertia_blend);

        subdivide_sheet(src, m, dst, grid);
        build_sheet_mesh(m, dst, grid);

        for (uint32_t k = 0; k < src.collider_override_count; ++k) {
            const MiyuraColliderOverride& os = src.collider_overrides[k];
            OverrideParam op{};
            op.collider_index = os.collider_index;
            op.flags = os.flags;
            op.radius_scale = (os.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) ? os.radius_scale : 1.0f;
            op.node_exclude_mask = os.node_exclude_mask;
            op.min_node_index = os.min_node_index;
            op.column = os.column;
            m.sheet_overrides.push_back(op);
        }

        m.total_sheet_particles += dst.particle_count;
        m.total_sheet_bones += dst.real_bone_count;
        m.total_sheet_constraints += dst.constraint_count;
    }
}

}  // namespace miyura
