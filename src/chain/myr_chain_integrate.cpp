// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "chain/myr_chain.h"

#include "common/myr_wind.h"

namespace miyura {

namespace {

// chord-projected SI gravity item: f_grav(p, q) = (g_m * m_eff) * (g_hat - c_g * n_hat)
// where c_g = dot(n_hat, -g_hat). Same as profile 2 of 0.1.1 at h = 1/60 s.
inline V3 f_grav_si(V3 p, V3 q, V3 g_hat, float g_m, float m_eff) {
    if (g_m == 0.0f) return v3_zero();
    V3 d = sub(p, q);
    float L = sqrt_f32(len2(d));
    const float g_thresh = g_m * (1.0f / 3600.0f);  // g_m * dt0^2
    if (L <= g_thresh) {
        d = mul(-g_thresh, g_hat);
        L = g_thresh;
    }
    const float inv_l = 1.0f / L;
    const V3 n_hat = mul(inv_l, d);
    const float c_g = dot(n_hat, neg(g_hat));
    const float gm = g_m * m_eff;
    return mul(gm, sub(g_hat, mul(c_g, n_hat)));
}

}  // namespace

void integrate_chain(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, const StepRuntimeOpts& opts,
                     ChainContacts& contacts) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    MiyuraFrameStats& cs = S.chain_stats[c];

    const M4 M0 = S.root_sub0[ch.root_transform_slot];
    const M4 M1 = S.root_sub1[ch.root_transform_slot];

    // ---- Stage A: Root anchor & orthogonal additive linear/angular inertia scaling ----
    const NodeParam& nd0 = m.node(c, 0u);
    S.p[b] = transform_point(M1, nd0.rest_local_pos);
    S.p_prev[b] = S.p[b];
    S.v[b] = v3_zero();

    const bool rel_contact = (ch.flags & MIYURA_CHAIN_FLAG_RELATIVE_CONTACT) != 0u;
    const bool moving = (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
    if (rel_contact || moving) {
        for (uint32_t i = 0u; i < N; ++i) contacts.carry[i] = S.p[b + i];
    }

    float alpha_lin = opts.override_linear_inertia
                          ? opts.override_linear_inertia_scale
                          : ch.root_linear_inertia_scale;
    float alpha_ang = ch.root_angular_inertia_scale;
    bool take_carry = false;
    bool own_carry = false;
    if (ext_on(opts, kHookCA)) {  // the extensions may rewrite alpha or take the carry over
        ExtCall x = ext_call(kHookCA, m, S, opts, h);
        x.object = c;
        x.alpha_lin = &alpha_lin;
        x.alpha_ang = &alpha_ang;
        x.take_carry = &take_carry;
        x.own_carry = &own_carry;
        ext_dispatch(opts.ext, x);
    }
    const float beta_lin = 1.0f - alpha_lin;
    const float beta_ang = 1.0f - alpha_ang;

    if (!take_carry && !(beta_lin == 0.0f && beta_ang == 0.0f)) {
        const V3 T0 = translation(M0);
        const V3 T1 = translation(M1);
        const V3 dT = sub(T1, T0);
        const V3 lin_shift = mul(beta_lin, dT);
        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(c, i);
            if (nd.flags & MIYURA_NODE_FLAG_PINNED) continue;
            const V3 pi = S.p[b + i];
            const V3 r_i = sub(pi, T0);
            const V3 r_rot = transform_dir(M1, inverse_vector(M0, r_i));
            const V3 dR_i = sub(r_rot, r_i);
            const V3 total_shift = add(lin_shift, mul(beta_ang, dR_i));
            S.p[b + i] = add(pi, total_shift);

            const V3 vi = S.v[b + i];
            const V3 v_rot = transform_dir(M1, inverse_vector(M0, vi));
            S.v[b + i] = add(vi, mul(beta_ang, sub(v_rot, vi)));
        }
    }

    // body_shift: where the substep takes a node welded to the root frame, from where the node was before stage A
    V3 body_shift[MIYURA_MAX_NODES_PER_CHAIN];
    if (rel_contact || moving) {
        const V3 T0 = translation(M0);
        const V3 dT = sub(translation(M1), T0);
        for (uint32_t i = 0u; i < N; ++i) {
            const V3 p0 = contacts.carry[i];
            contacts.carry[i] = sub(S.p[b + i], p0);
            if (moving) {
                const V3 r = sub(p0, T0);
                body_shift[i] = add(dT, sub(transform_dir(M1, inverse_vector(M0, r)), r));
            }
        }
    }

    // ---- Stage B: SI integration (DIRECT_SPRING / AERO_STRIP / INERTIAL_PENDULUM) ----
    V3 acc[MIYURA_MAX_NODES_PER_CHAIN];
    float invM[MIYURA_MAX_NODES_PER_CHAIN];
    float rho[MIYURA_MAX_NODES_PER_CHAIN];
    V3 vd[MIYURA_MAX_NODES_PER_CHAIN];  // damped velocity v_ref + rho (v - v_ref)

    const float w_wet = (ch.flags & MIYURA_CHAIN_FLAG_WETNESS) ? ch.wetness : 0.0f;
    const float mass_wet_mul = 1.0f + (0.65f * w_wet);
    const float damp_wet_mul = 1.0f + (0.85f * w_wet);
    const bool use_grav = (ch.flags & MIYURA_CHAIN_FLAG_GRAVITY) != 0u;
    const bool use_wind = ((ch.flags & MIYURA_CHAIN_FLAG_WIND) != 0u) && !opts.is_warmup && opts.wind != nullptr;
    const bool use_aero = (ch.flags & MIYURA_CHAIN_FLAG_AERO_DRAG) != 0u;
    // the strand solve takes air_damping relative to the root frame, and damping_rate on bending only
    const bool rel_damp = moving || (ch.flags & MIYURA_CHAIN_FLAG_RELATIVE_DAMPING) != 0u;
    const float inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
    const V3 T0_rd = translation(M0);
    const V3 dT_rd = sub(translation(M1), T0_rd);

    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        const float m_eff = nd.mass * mass_wet_mul;
        invM[i] = 1.0f / m_eff;
        const float lambda_eff = (ch.damping_rate * nd.damping_mul) * damp_wet_mul;
        rho[i] = exp_f32(-((moving ? ch.air_damping * damp_wet_mul : lambda_eff) * h));
        // MIYURA_CHAIN_FLAG_RELATIVE_DAMPING: the internal damping acts on the velocity relative to the root frame's
        // rigid motion (the part Stage A leaves to the integrator: alpha_lin, alpha_ang), so a chain carried along by
        // the body is not dragged back while every swing mode relative to the body still decays at lambda.
        // Air drag stays absolute.
        if (rel_damp) {
            // velocity of the point rigidly carried by the root over this substep, after the inertia scaling of Stage A
            const V3 r_i = sub(S.p[b + i], T0_rd);
            const V3 r_rot = transform_dir(M1, inverse_vector(M0, r_i));
            V3 v_ref = mul(inv_h, add(mul(alpha_lin, dT_rd), mul(alpha_ang, sub(r_rot, r_i))));
            // a reference bone or an inertia cap changed the carry: the alphas no longer say what is left of the motion
            if (moving && own_carry) v_ref = mul(inv_h, sub(body_shift[i], contacts.carry[i]));
            vd[i] = add(v_ref, mul(rho[i], sub(S.v[b + i], v_ref)));
        } else {
            vd[i] = mul(rho[i], S.v[b + i]);
        }

        const V3 v_wind = use_wind ? sample_wind_field(opts.wind, S.p[b + i], opts.sim_time_seconds) : v3_zero();

        // MIYURA_CHAIN_FLAG_MOVING_BODY: plain gravity for every profile, no chord projection
        if (ch.solver_profile == MIYURA_CHAIN_PROFILE_DIRECT_SPRING && !moving) {
            V3 f_tot = v3_zero();
            if (use_grav) {
                const V3 g_vec = mul(ch.gravity_scale * nd.gravity_mul, m.gravity_mps2);
                const float g_m = sqrt_f32(len2(g_vec));
                if (g_m > 0.0f) {
                    const V3 g_hat = mul(1.0f / g_m, g_vec);
                    V3 fg = f_grav_si(S.p[b + i], S.p[b + i - 1u], g_hat, g_m, m_eff);
                    // TODO: the half taken from the child segment couples a node to its child; a very short first segment then keeps swinging.
                    if (i + 1u < N) {
                        fg = mul(0.5f, add(fg, f_grav_si(S.p[b + i], S.p[b + i + 1u], g_hat, g_m, m_eff)));
                    }
                    f_tot = add(f_tot, fg);
                }
            }
            if (use_wind && ch.wind_response > 0.0f) {
                const V3 a_wind = mul(ch.wind_response, v_wind);
                f_tot = add(f_tot, mul(m_eff, a_wind));
            }
            acc[i] = mul(invM[i], f_tot);
        } else {
            // AERO_STRIP (1) & INERTIAL_PENDULUM (2)
            V3 a_tot = v3_zero();
            if (use_grav) {
                a_tot = add(a_tot, mul(ch.gravity_scale * nd.gravity_mul, m.gravity_mps2));
            }
            if (use_aero) {
                V3 v_node = S.v[b + i];
                if (moving) {  // against the air: with what stage A carried, less the air_follow share of the body's motion
                    v_node = add(v_node, mul(inv_h, sub(contacts.carry[i], mul(ch.air_follow, body_shift[i]))));
                }
                const V3 v_rel = clip_len(sub(mul(ch.wind_response, v_wind), v_node), 25.0f);
                V3 p_up = S.p[b + i - 1u];
                if (moving && i == 1u) {  // the anchor is at the end of the substep already, node 1 still at its start
                    p_up = sub(p_up, sub(body_shift[i], contacts.carry[i]));
                }
                const V3 t_hat = normalize_or(sub(S.p[b + i], p_up), nd.rest_unit_dir);
                const V3 v_par = mul(dot(v_rel, t_hat), t_hat);
                const V3 v_perp = sub(v_rel, v_par);
                const float s_perp = sqrt_f32(len2(v_perp));
                V3 f_aero = mul(ch.aero_drag * s_perp, v_perp);
                if (ch.solver_profile == MIYURA_CHAIN_PROFILE_AERO_STRIP && ch.aero_lift > 0.0f) {
                    f_aero = add(f_aero, mul(ch.aero_lift * s_perp, v_par));
                }
                a_tot = add(a_tot, mul(invM[i], f_aero));
            } else if (use_wind && ch.wind_response > 0.0f) {
                a_tot = add(a_tot, mul(ch.wind_response, v_wind));
            }
            acc[i] = a_tot;
        }
    }

    if (moving) {  // the whole strand at once: bending, weight and length together
        integrate_chain_strand(m, S, c, h, v_cap, vd, acc, 1.0f / sqrt_f32(mass_wet_mul), damp_wet_mul, contacts);
        return;
    }

    // TODO: the cascade amplifies a disturbance along the chain (about 1.5x per node at the hair presets), so chains of
    // 40+ nodes swell before they settle, more so with steps below 1/60 s. Blending the target direction with the root's
    // rest direction (about 25 % parent rotation) removes it in bare chains; it also changes stiffness and sag.
    // Cascaded rest-frame elastic restoring pass (stiffness_rate is angular frequency [1/s], so omega^2 is acceleration/m;
    // wetness softens effective restoring acceleration via 1 / mass_wet_mul without dividing omega^2 by node mass_kg).
    if (ch.stiffness_rate > 0.0f) {
        const float inv_wet = 1.0f / mass_wet_mul;
        const bool cap_rate = (ch.flags & MIYURA_CHAIN_FLAG_STIFFNESS_CAP) != 0u;
        M4 M = M1;
        M.m[3] = S.p[b].x;
        M.m[7] = S.p[b].y;
        M.m[11] = S.p[b].z;
        V3 c_prev = S.p[b];
        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(c, i);
            const V3 pi = S.p[b + i];
            const V3 T_i = transform_point(M, nd.rest_local_pos);
            const V3 w_i = add(vd[i], mul(h, acc[i]));
            const V3 P_i = limit(add(pi, mul(h, w_i)), c_prev, nd.bone_length);
            float omega = ch.stiffness_rate * nd.stiffness_mul;
            if (cap_rate && (omega * h) > 1.0f) omega = inv_h;
            const float omega2 = omega * omega;
            const V3 da = mul(inv_wet, mul(omega2, sub(T_i, P_i)));
            const V3 a_old = acc[i];
            acc[i] = add(a_old, da);
            const V3 v_pred = add(add(vd[i], mul(h, a_old)), mul(h, da));
            const V3 Pp = add(pi, mul(h, v_pred));

            const V3 local_dir = normalize_or(inverse_point(M, Pp), nd.rest_unit_dir);
            M = mul_rot_right(M, rot_from_to(nd.rest_unit_dir, local_dir));
            M.m[3] = Pp.x;
            M.m[7] = Pp.y;
            M.m[11] = Pp.z;
            c_prev = Pp;
        }
    }

    // Explicit advance & speed/displacement clamp
    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        if (nd.flags & MIYURA_NODE_FLAG_PINNED) {
            S.p_prev[b + i] = S.p[b + i];
            S.v[b + i] = v3_zero();
            continue;
        }
        const V3 v_raw = add(vd[i], mul(h, acc[i]));
        const V3 u_i = clip_len(v_raw, v_cap);
        if (len2(v_raw) > (v_cap * v_cap)) {
            cs.hit_counts[MIYURA_HIT_SPEED_CAP] += 1u;
            cs.saturation_mask |= MIYURA_SAT_SPEED_CAP;
        }
        S.v[b + i] = u_i;
        S.p_prev[b + i] = S.p[b + i];
        const V3 step_d = mul(h, u_i);
        if (ch.solver_profile == MIYURA_CHAIN_PROFILE_DIRECT_SPRING) {
            S.p[b + i] = add(S.p[b + i], clip_len(step_d, 0.1f));
        } else {
            S.p[b + i] = add(S.p[b + i], step_d);
        }
    }

    // Backward then forward length limits. The cascade above turns the target of a child with its parent, but the parent feels
    // no reaction; the backward limit, by which the child moves its parent, closes that loop and keeps a bent chain swinging.
    if ((ch.flags & MIYURA_CHAIN_FLAG_NO_CHILD_PULL) == 0u) {
        for (uint32_t i = N - 1u; i-- > 1u;) {
            if (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) continue;
            S.p[b + i] = limit(S.p[b + i], S.p[b + i + 1u], m.node(c, i + 1u).bone_length);
        }
    }
    for (uint32_t i = 1u; i < N; ++i) {
        if (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) continue;
        S.p[b + i] = limit(S.p[b + i], S.p[b + i - 1u], m.node(c, i).bone_length);
    }
}

}  // namespace miyura
