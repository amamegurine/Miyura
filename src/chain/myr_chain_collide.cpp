// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "chain/myr_chain.h"

#include "cloth/myr_cloth.h"
#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"

namespace miyura {

void collide_chain(const Model& m, const StateView& S, uint32_t c, const StepRuntimeOpts& opts, ChainContacts& contacts,
                   uint64_t nodes) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    MiyuraFrameStats& cs = S.chain_stats[c];
    const M4 M1 = S.root_sub1[ch.root_transform_slot];

    // ---- Stage C/D: Near-body barrier, swept capsule CCD, ROOT_EXIT, 4 half-space Dykstra ----
    auto& coll_hit_node = contacts.hit;
    auto& coll_fric_node = contacts.fric;
    auto& coll_norm_node = contacts.norm;
    for (uint32_t i = 0u; i < N; ++i) {
        coll_hit_node[i] = 0u;
        coll_fric_node[i] = 0.0f;
        coll_norm_node[i] = v3_zero();
        contacts.vel[i] = v3_zero();
    }
    // MIYURA_CHAIN_FLAG_MOVING_BODY: the strand solve holds the planes of a node's contacts
    const bool moving = (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
    if (moving) {
        for (uint32_t i = 0u; i < N; ++i) {
            contacts.rod.came[i] = S.p[b + i];
            contacts.rod.planes[i] = 0u;
        }
    }
    const bool rel_contact = (ch.flags & MIYURA_CHAIN_FLAG_RELATIVE_CONTACT) != 0u;

    if (m.collider_count > 0u && ch.collision_layer_mask != 0u) {
        const bool use_side = (ch.flags & MIYURA_CHAIN_FLAG_SIDE_HISTORY) != 0u;
        const bool use_root_exit = (ch.flags & MIYURA_CHAIN_FLAG_ROOT_EXIT) != 0u;
        const V3 side_hint_w = transform_dir(M1, ch.side_history_normal);

        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(c, i);
            if (nd.flags & MIYURA_NODE_FLAG_PINNED) continue;
            if (((ch.node_exclude_global_mask | ~nodes) & (1ULL << i)) != 0ULL) continue;

            ContactSet4 cset{};
            for (uint32_t k = 0; k < m.collider_count; ++k) {
                const ColliderParam& cp = m.colliders[k];
                if ((cp.layer_mask & ch.collision_layer_mask) == 0u) continue;

                float r_scale = 1.0f;
                OverrideParam ov{};
                if (find_chain_override(m, ch, k, &ov)) {
                    if (ov.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER) continue;
                    if ((ov.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) && ((ov.node_exclude_mask & (1ULL << i)) != 0ULL)) {
                        continue;
                    }
                    if ((ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) && (i < ov.min_node_index)) {
                        continue;
                    }
                    if (ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) {
                        r_scale = ov.radius_scale;
                    }
                }

                if (i == 1u && use_root_exit) {
                    if (resolve_root_exit_collider(cp, S.coll_sub_a1[k], S.coll_sub_b1[k], S.coll_sub_m1[k],
                                                   r_scale, nd.radius, S.p[b], nd.bone_length,
                                                   ch.root_exit_margin, &S.p[b + 1u])) {
                        cs.hit_counts[MIYURA_HIT_ROOT_EXIT] += 1u;
                    }
                }

                uint32_t hp = 0u, hs = 0u, hb = 0u;
                float pen = 0.0f;
                const uint32_t planes_before = cset.count;
                const bool hit = resolve_point_collider(
                    cp, S.coll_sub_a0[k], S.coll_sub_b0[k], S.coll_sub_a1[k], S.coll_sub_b1[k], S.coll_sub_m1[k],
                    r_scale, nd.radius, S.p_prev[b + i], &S.p[b + i],
                    &S.side_sign[b + i], side_hint_w, use_side,
                    &cset, &hp, &hs, &hb, &pen);
                if (moving && cset.count > planes_before) {
                    const HalfSpaceContact& pl = cset.planes[cset.count - 1u];
                    const V3 x_c = sub(S.p[b + i], mul(nd.radius, pl.normal));
                    rod_merge_plane(contacts.rod.plane[i], contacts.rod.planes[i],
                                    RodPlane{pl.normal, pl.rhs, collider_surface_velocity(S, k, x_c, opts.surface), k});
                }
                cs.hit_counts[MIYURA_HIT_COLLIDER_POINT] += hp;
                cs.hit_counts[MIYURA_HIT_COLLIDER_SWEPT] += hs;
                cs.hit_counts[MIYURA_HIT_BARRIER] += hb;
                if (hit) {
                    cs.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
                    coll_hit_node[i] = 1u;
                    if (cp.surface_friction > coll_fric_node[i]) coll_fric_node[i] = cp.surface_friction;
                    if (cset.count > 0u) coll_norm_node[i] = cset.planes[cset.count - 1u].normal;
                    if (rel_contact) {
                        const V3 x_c = sub(S.p[b + i], mul(nd.radius, coll_norm_node[i]));
                        contacts.vel[i] = collider_surface_velocity(S, k, x_c, opts.surface);
                    }
                    if (opts.diag_residuals && pen > cs.max_residual[1]) {
                        cs.max_residual[1] = pen;
                        cs.residual_mask |= (1u << 1);
                    }
                }
            }

            if (cset.count >= 2u) {
                S.p[b + i] = project_halfspaces_dykstra4(S.p[b + i], cset);
            }
        }
    }

    // Dual-solver synergy: unilateral outward guard against masked sheets (zero-cost skip if sheet_count == 0)
    if (m.sheet_count > 0u && (ch.flags & MIYURA_CHAIN_FLAG_SHEET_GUARD) && ch.sheet_guard_mask != 0u) {
        apply_sheet_guard_to_chain(m, S, c, opts, contacts, nodes);
    }
    if (moving) {
        for (uint32_t i = 0u; i < N; ++i) {
            contacts.rod.seen_at[i] = S.p[b + i];
            contacts.rod.seen_norm[i] = coll_norm_node[i];
        }
    }
}

}  // namespace miyura
