// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "chain/myr_chain.h"

#include "collision/myr_collision.h"

namespace miyura {

void write_chain_matrices(const Model& m, const StateView& S, uint32_t c, const M4& M_root) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    M4 M_cur = M_root;
    M_cur.m[3] = S.p[b].x;
    M_cur.m[7] = S.p[b].y;
    M_cur.m[11] = S.p[b].z;
    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        const V3 seg_w = sub(S.p[b + i], S.p[b + i - 1u]);
        const V3 seg_loc = normalize_or(inverse_vector(M_cur, seg_w), nd.rest_unit_dir);
        M_cur = mul_rot_right(M_cur, rot_from_to(nd.rest_unit_dir, seg_loc));
        M_cur.m[3] = S.p[b + i - 1u].x;
        M_cur.m[7] = S.p[b + i - 1u].y;
        M_cur.m[11] = S.p[b + i - 1u].z;
        S.mat_out[b + i - 1u] = M_cur;
        M_cur.m[3] = S.p[b + i].x;
        M_cur.m[7] = S.p[b + i].y;
        M_cur.m[11] = S.p[b + i].z;
    }
    S.mat_out[b + N - 1u] = M_cur;
}

namespace {

// Deflection of a segment direction (in the frame of its parent) as a share of the elliptical cone limit.
float cone_share(V3 dir, const NodeParam& nd, V3 ex, V3 ez) {
    const float x = dot(dir, ex), z = dot(dir, ez);
    const float r = sqrt_f32((x * x) + (z * z));
    if (!(r > k::EPS_GEOM)) return 0.0f;
    const float s = atan2_f32(r, dot(dir, nd.rest_unit_dir)) / r;
    const float ax = s * x, az = s * z;
    const float qx = ax / max_f((ax >= 0.0f) ? nd.cone_pos_x : nd.cone_neg_x, 1.0e-5f);
    const float qz = az / max_f((az >= 0.0f) ? nd.cone_pos_z : nd.cone_neg_z, 1.0e-5f);
    return sqrt_f32((qx * qx) + (qz * qz));
}

// The unit direction at the deflection (ax, az), rad, from the rest direction.
V3 cone_direction(float ax, float az, const NodeParam& nd, V3 ex, V3 ez) {
    const float th = sqrt_f32((ax * ax) + (az * az));
    const float inv_th = (th > k::TAU_MIN) ? (sin_f32(th) / th) : 1.0f;
    const V3 lat = add(mul(ax, ex), mul(az, ez));
    return add(mul(cos_f32(th), nd.rest_unit_dir), mul(inv_th, lat));
}

// MIYURA_CHAIN_FLAG_CONE_CUSHION: the share a node ends at when a substep takes it from `was` to `eta`. Outward travel inside
// the cushion shrinks by the share of the cushion that is left, d(eta) = left * d(free travel), so the result does not depend
// on how the travel is cut into substeps. A contacting node only keeps the cone itself: slowing the collider's push would
// leave the node inside.
float cone_cushion(float eta, float was, float soft, bool contact) {
    const float s_lo = 1.0f - soft;
    if (soft > 0.0f && !contact && eta > was && eta > s_lo) {
        const float from = max_f(was, s_lo);
        const float left = 1.0f - min_f((from - s_lo) / soft, 1.0f);
        eta = s_lo + (soft * (1.0f - (left * exp_f32(-((eta - from) / soft)))));
    }
    return min_f(eta, 1.0f);
}

// Ground last writer of node N-1 with a hem proxy (and the ground velocity
// addendum, profile 3 form). The proxy sits ell past node N-1 on the last segment. When the node (threshold
// offset + margin + r) or the proxy (offset + margin + r_x) is under the ground, the segment turns about node N-2
// toward the ground normal, keeping its length, to the lowest direction that clears both (plus 1e-6 slack; straight
// along the normal when out of reach); the into-ground part of the node's velocity is dropped. Profile 3 has no
// angle box, so there is no box-bounded search.
void ground_lift_with_proxy(const Model& m, const StateView& S, uint32_t c, const GroundParam& g, float ell, float rx) {
    const ChainParam& ch = m.chains[c];
    const uint32_t N = ch.node_count;
    if (N < 2u) return;
    const NodeParam& nd = m.node(c, N - 1u);
    if (nd.flags & MIYURA_NODE_FLAG_PINNED) return;
    const uint32_t last = ch.first_node + N - 1u;
    const V3 a = S.p[last - 1u];
    const V3 d = sub(S.p[last], a);
    const float q = len2(d);
    // The segment keeps the bone length, not whatever the earlier steps left; a collapsed segment
    // takes the last committed direction.
    const float L = nd.bone_length;
    if (!(L > k::EPS_GEOM)) return;
    const V3 u = (q > k::EPS_GEOM) ? mul(1.0f / sqrt_f32(q), d) : S.prev_seg_dir[last];
    const V3 n = g.normal;
    const float base = g.offset + g.margin;
    const float na = dot(n, a);
    const float tn = ((base + nd.radius) - na) / L;
    const float tx = ((base + rx) - na) / (L + ell);
    const float nu = dot(n, u);
    if (!(nu < tn) && !(nu < tx)) return;  // item 2: neither is under the ground
    const float t = (tn >= tx) ? tn : tx;
    const float tp = ((t + 1.0e-6f) <= 1.0f) ? (t + 1.0e-6f) : 1.0f;
    const V3 side = normalize_or(sub(u, mul(nu, n)), (abs_f32(n.x) < 0.9f)
                                                         ? normalize_or(cross(V3{1.0f, 0.0f, 0.0f}, n), V3{0.0f, 0.0f, 1.0f})
                                                         : normalize_or(cross(V3{0.0f, 0.0f, 1.0f}, n), V3{1.0f, 0.0f, 0.0f}));
    const float rest = 1.0f - (tp * tp);
    const float st = (rest > 0.0f) ? sqrt_f32(rest) : 0.0f;
    const V3 u2 = add(mul(tp, n), mul(st, side));
    S.p[last] = add(a, mul(L, u2));
    const float vn = dot(S.v[last], n);
    if (vn < 0.0f) S.v[last] = sub(S.v[last], mul(vn, n));
}

}  // namespace

bool past_cone(V3 dir, const NodeParam& nd, V3* on_cone) {
    V3 ex{}, ez{};
    make_orthonormal_basis_y(nd.rest_unit_dir, &ex, &ez);
    const float eta = cone_share(dir, nd, ex, ez);
    if (!(eta > 1.0f)) return false;
    const float x = dot(dir, ex), z = dot(dir, ez);
    const float r = sqrt_f32((x * x) + (z * z));
    const float s = atan2_f32(r, dot(dir, nd.rest_unit_dir)) / (r * eta);
    *on_cone = cone_direction(s * x, s * z, nd, ex, ez);
    return true;
}

void constrain_chain(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, ChainContacts& contacts,
                     const StepRuntimeOpts& opts) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    MiyuraFrameStats& cs = S.chain_stats[c];
    const M4 M1 = S.root_sub1[ch.root_transform_slot];
    const auto& coll_hit_node = contacts.hit;
    const auto& coll_fric_node = contacts.fric;
    const auto& coll_norm_node = contacts.norm;
    const bool moving = (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
    if (moving) resolve_chain_strand_contacts(m, S, c, h, opts, contacts);

    // ---- Stage E: Smooth elliptical cone limit, exact segment length, angular speed cap, pin, ground ----
    M4 M_cur = M1;
    M_cur.m[3] = S.p[b].x;
    M_cur.m[7] = S.p[b].y;
    M_cur.m[11] = S.p[b].z;

    const bool use_cone = (ch.flags & MIYURA_CHAIN_FLAG_ANGLE_LIMIT) != 0u;
    const bool cushion = use_cone && ((ch.flags & MIYURA_CHAIN_FLAG_CONE_CUSHION) != 0u);
    M4 M_was = S.root_sub0[ch.root_transform_slot];  // cushion: the parent frames of the last committed pose
    const bool use_ground = ((ch.flags & MIYURA_CHAIN_FLAG_GROUND) != 0u) &&
                            ((opts.ground.flags & MIYURA_GROUND_FLAG_ENABLED) != 0u);

    // The strand solve bends all the joints above a held node to clear its collider; the cushion must not slow those either.
    uint32_t last_held = 0u;
    if (moving) {
        for (uint32_t i = 1u; i < N; ++i) {
            if (contacts.rod.planes[i] != 0u && contacts.rod.plane[i][0].from != kRodFromSheet) last_held = i;
        }
    }

    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        if (nd.flags & MIYURA_NODE_FLAG_PINNED) {
            S.p[b + i] = transform_point(M_cur, nd.rest_local_pos);
            S.p_prev[b + i] = S.p[b + i];
            S.v[b + i] = v3_zero();
        } else {
            // 1. Unified asymmetric smooth elliptical cone angle limit
            if (use_cone && (nd.flags & MIYURA_NODE_FLAG_HAS_LOCAL_CONE)) {
                const V3 seg_w = sub(S.p[b + i], S.p[b + i - 1u]);
                const V3 seg_loc = inverse_vector(M_cur, seg_w);
                V3 ex{}, ez{};
                make_orthonormal_basis_y(nd.rest_unit_dir, &ex, &ez);
                const float ux = dot(seg_loc, ex);
                const float uy = dot(seg_loc, nd.rest_unit_dir);
                const float uz = dot(seg_loc, ez);
                const float r_xz = sqrt_f32((ux * ux) + (uz * uz));
                const float theta = atan2_f32(r_xz, uy);
                if (r_xz > k::EPS_GEOM && theta > k::EPS_GEOM) {
                    const float inv_r = 1.0f / r_xz;
                    const float ax = theta * (ux * inv_r);
                    const float az = theta * (uz * inv_r);
                    const float tx = max_f((ax >= 0.0f) ? nd.cone_pos_x : nd.cone_neg_x, 1.0e-5f);
                    const float tz = max_f((az >= 0.0f) ? nd.cone_pos_z : nd.cone_neg_z, 1.0e-5f);
                    const float qx = ax / tx;
                    const float qz = az / tz;
                    const float eta = sqrt_f32((qx * qx) + (qz * qz));
                    float eta_new = eta;
                    const float soft = ch.angle_limit_softness;
                    if (cushion) {
                        const float was = cone_share(inverse_vector(M_was, S.prev_seg_dir[b + i]), nd, ex, ez);
                        eta_new = cone_cushion(eta, was, soft, coll_hit_node[i] != 0u || i <= last_held);
                    } else if (soft > 0.0f && !moving) {  // the strand solve needs no pull back: the cone is the limit
                        const float s_lo = 1.0f - soft;
                        if (eta > s_lo) {
                            const float u = (eta - s_lo) / soft;
                            eta_new = s_lo + (soft * (u / (1.0f + u)));
                        }
                    } else if (eta > 1.0f) {
                        eta_new = 1.0f;
                    }
                    if (eta_new < eta) {
                        const float sc = eta_new / eta;
                        const float ax_n = ax * sc;
                        const float az_n = az * sc;
                        const float th_n = sqrt_f32((ax_n * ax_n) + (az_n * az_n));
                        const V3 dir_loc = cone_direction(ax_n, az_n, nd, ex, ez);
                        const V3 dir_w = normalize_or(transform_dir(M_cur, dir_loc), transform_dir(M_cur, nd.rest_unit_dir));
                        V3 p_clamped = add(S.p[b + i - 1u], mul(nd.bone_length, dir_w));
                        V3 delta = sub(p_clamped, S.p[b + i]);
                        if (moving) {
                            // the strand solve has bent the joints above for the contact; what is left past the cone may not go
                            // back into a collider
                            for (uint32_t k = 0u; k < contacts.rod.planes[i]; ++k) {
                                const RodPlane& pl = contacts.rod.plane[i][k];
                                const float dn = dot(delta, pl.n);
                                const float room = max_f(0.0f, dot(S.p[b + i], pl.n) - pl.off);
                                if (dn < -room) delta = sub(delta, mul(dn + room, pl.n));
                            }
                            p_clamped = add(S.p[b + i], delta);
                        }
                        if (!moving && (ch.flags & MIYURA_CHAIN_FLAG_NO_CHILD_PULL) && coll_hit_node[i] != 0u) {
                            // a contacting node keeps the part of the cone correction that does not push it back into the collider
                            const float dn = dot(delta, coll_norm_node[i]);
                            if (dn < 0.0f) {
                                delta = sub(delta, mul(dn, coll_norm_node[i]));
                                p_clamped = add(S.p[b + i], delta);
                            }
                        }
                        S.p[b + i] = p_clamped;
                        S.p_prev[b + i] = add(S.p_prev[b + i], delta);
                        for (uint32_t k2 = i + 1u; k2 < N; ++k2) {
                            S.p[b + k2] = add(S.p[b + k2], delta);
                            S.p_prev[b + k2] = add(S.p_prev[b + k2], delta);
                        }
                        cs.hit_counts[MIYURA_HIT_ANGLE_LIMIT] += 1u;
                        cs.saturation_mask |= MIYURA_SAT_ANGLE_LIMIT;
                        if (opts.diag_residuals) {
                            const float ex_ang = theta - th_n;
                            if (ex_ang > cs.max_residual[3]) cs.max_residual[3] = ex_ang;
                            cs.residual_mask |= (1u << 3);
                        }
                    }
                }
            }

            // 2. Exact segment length enforcement (zero velocity injection on compression)
            {
                const V3 d = sub(S.p[b + i], S.p[b + i - 1u]);
                const float q = len2(d);
                const float L_des = nd.bone_length;
                const float L_cur = sqrt_f32(q);
                if (L_cur > k::TAU_MIN) {
                    const V3 dir_w = mul(1.0f / L_cur, d);
                    const V3 p_len = add(S.p[b + i - 1u], mul(L_des, dir_w));
                    if (L_cur < L_des) {
                        const V3 delta = sub(p_len, S.p[b + i]);
                        S.p[b + i] = p_len;
                        S.p_prev[b + i] = add(S.p_prev[b + i], delta);
                        for (uint32_t k2 = i + 1u; k2 < N; ++k2) {
                            S.p[b + k2] = add(S.p[b + k2], delta);
                            S.p_prev[b + k2] = add(S.p_prev[b + k2], delta);
                        }
                    } else {
                        S.p[b + i] = p_len;
                    }
                }
            }

            // 3. INERTIAL_PENDULUM angular speed cap
            if (ch.solver_profile == MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM &&
                (nd.flags & MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED)) {
                const V3 d_cur = normalize_or(sub(S.p[b + i], S.p[b + i - 1u]), nd.rest_unit_dir);
                const V3 d_prev = S.prev_seg_dir[b + i];
                const V3 cr = cross(d_prev, d_cur);
                const float sin_a = sqrt_f32(len2(cr));
                const float cos_a = dot(d_prev, d_cur);
                const float dtheta = atan2_f32(sin_a, cos_a);
                const float max_dt = nd.max_angular_speed * h;
                if (dtheta > max_dt && sin_a > k::EPS_GEOM) {
                    const V3 perp = normalize_or(sub(d_cur, mul(cos_a, d_prev)), v3_zero());
                    const V3 d_clamped = normalize_or(
                        add(mul(cos_f32(max_dt), d_prev), mul(sin_f32(max_dt), perp)), d_prev);
                    S.p[b + i] = add(S.p[b + i - 1u], mul(nd.bone_length, d_clamped));
                }
            }

            // 4. Pinning / Blend
            if ((nd.flags & MIYURA_NODE_FLAG_ALLOW_PIN_BLEND) && S.pin_active[b + i] != 0u) {
                const float wp = clamp(S.pin_weight[b + i], 0.0f, 1.0f);
                if (wp > 0.0f) {
                    S.p[b + i] = add(S.p[b + i], mul(wp, sub(S.pin_pos[b + i], S.p[b + i])));
                    const V3 d = sub(S.p[b + i], S.p[b + i - 1u]);
                    const V3 dir_w = normalize_or(d, transform_dir(M_cur, nd.rest_unit_dir));
                    S.p[b + i] = add(S.p[b + i - 1u], mul(nd.bone_length, dir_w));
                }
            }
        }

        if (cushion) {
            const V3 was = normalize_or(inverse_vector(M_was, S.prev_seg_dir[b + i]), nd.rest_unit_dir);
            M_was = mul_rot_right(M_was, rot_from_to(nd.rest_unit_dir, was));
        }

        // Advance cascaded bone frame M_cur
        const V3 seg_loc = normalize_or(inverse_vector(M_cur, sub(S.p[b + i], S.p[b + i - 1u])), nd.rest_unit_dir);
        M_cur = mul_rot_right(M_cur, rot_from_to(nd.rest_unit_dir, seg_loc));
        M_cur.m[3] = S.p[b + i].x;
        M_cur.m[7] = S.p[b + i].y;
        M_cur.m[11] = S.p[b + i].z;
    }

    float proxy_len = 0.0f, proxy_radius = 0.0f;  // hem proxy of node N-1 (X12), none by default
    if (ext_on(opts, kHookCK)) {  // after the stage E loop, before the velocity writeback
        ExtCall x = ext_call(kHookCK, m, S, opts, h);
        x.object = c;
        x.contacts = &contacts;
        x.proxy_len = &proxy_len;
        x.proxy_radius = &proxy_radius;
        ext_dispatch(opts.ext, x);
    }
    const bool ext_cv = ext_on(opts, kHookCV);

    // 5. Velocity writeback, collider friction, unified one-sided ground contact & secondary length reprojection
    const float inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
    const bool rel_contact = (ch.flags & MIYURA_CHAIN_FLAG_RELATIVE_CONTACT) != 0u;
    bool any_ground_hit = false;
    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        if (nd.flags & MIYURA_NODE_FLAG_PINNED) {
            S.v[b + i] = v3_zero();
            continue;
        }
        V3 v_new = mul(inv_h, sub(S.p[b + i], S.p_prev[b + i]));

        // Collider contact normal clamping and tangential friction
        if (coll_hit_node[i] != 0u) {
            const V3 n_c = coll_norm_node[i];
            // Velocity of the touched surface in the terms of the node's: without what stage A carried the node along
            V3 v_c = v3_zero();
            if (rel_contact) {
                v_c = sub(contacts.vel[i], mul(inv_h, contacts.carry[i]));
                v_new = sub(v_new, v_c);
            }
            const float vn = dot(v_new, n_c);
            const V3 vt = sub(v_new, mul(vn, n_c));
            const float keep_t = 1.0f - coll_fric_node[i];
            float vn_out = (vn < 0.0f) ? 0.0f : vn;
            if (moving) {  // lifting a node out of a collider is no push: no more outward speed than before the contact
                const float was = max_f(dot(rel_contact ? sub(S.v[b + i], v_c) : S.v[b + i], n_c), 0.0f);
                vn_out = min_f(vn_out, was);
            }
            v_new = add(mul(keep_t, vt), mul(vn_out, n_c));
            if (rel_contact) v_new = add(v_new, v_c);
        }

        // Unified one-sided ground contact
        if (use_ground) {
            float g_pen = 0.0f;
            if (resolve_ground_contact(opts.ground, nd.radius, h, &S.p[b + i], &v_new, &g_pen)) {
                any_ground_hit = true;
                cs.hit_counts[MIYURA_HIT_GROUND] += 1u;
                cs.saturation_mask |= MIYURA_SAT_GROUND_HIT;
                if (opts.diag_residuals && g_pen > cs.max_residual[2]) {
                    cs.max_residual[2] = g_pen;
                    cs.residual_mask |= (1u << 2);
                }
            }
        }

        // Extra warmup damping during first half of warmup steps for fast settling
        if (opts.warmup_extra_damp) {
            v_new = mul(0.85f, v_new);
        }

        if (ext_cv) {  // per free node, after the warmup damping, before the speed cap
            ExtCall x = ext_call(kHookCV, m, S, opts, h);
            x.object = c;
            x.node = i;
            x.contacts = &contacts;
            x.v = &v_new;
            x.v_cap = v_cap;
            ext_dispatch(opts.ext, x);
        }

        // Final velocity cap
        if (len2(v_new) > (v_cap * v_cap)) {
            v_new = clip_len(v_new, v_cap);
            cs.hit_counts[MIYURA_HIT_SPEED_CAP] += 1u;
            cs.saturation_mask |= MIYURA_SAT_SPEED_CAP;
        }
        S.v[b + i] = v_new;
    }

    // Secondary forward bone-length reprojection across whole chain when any node hit ground
    if (any_ground_hit) {
        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(c, i);
            if (nd.flags & MIYURA_NODE_FLAG_PINNED) continue;
            const V3 d = sub(S.p[b + i], S.p[b + i - 1u]);
            const float dl = sqrt_f32(len2(d));
            if (dl > k::TAU_MIN) {
                V3 p_rep = add(S.p[b + i - 1u], mul(nd.bone_length / dl, d));
                if (opts.ground.stiffness_scale >= 1.0f) {
                    const float H = (opts.ground.offset + opts.ground.margin) + nd.radius;
                    const float dg2 = dot(opts.ground.normal, p_rep) - H;
                    if (dg2 < 0.0f) {
                        p_rep = add(p_rep, mul(-dg2, opts.ground.normal));
                    }
                }
                S.p[b + i] = p_rep;
            }
        }
    }
    if (proxy_len > 0.0f && use_ground && opts.ground.stiffness_scale >= 1.0f) {
        ground_lift_with_proxy(m, S, c, opts.ground, proxy_len, proxy_radius);
    }
    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        S.prev_seg_dir[b + i] = normalize_or(sub(S.p[b + i], S.p[b + i - 1u]), nd.rest_unit_dir);
    }

    // Write committed 4x4 bone transforms (reflecting ground & pin updates)
    write_chain_matrices(m, S, c, M1);

    // Optional segment-length residual diagnostic
    if (opts.diag_residuals) {
        float max_len_err = 0.0f;
        for (uint32_t i = 1u; i < N; ++i) {
            const float cur_l = sqrt_f32(len2(sub(S.p[b + i], S.p[b + i - 1u])));
            const float err = abs_f32(cur_l - m.node(c, i).bone_length);
            if (err > max_len_err) max_len_err = err;
        }
        if (max_len_err > cs.max_residual[0]) cs.max_residual[0] = max_len_err;
        cs.residual_mask |= (1u << 0);
    }
}

}  // namespace miyura
