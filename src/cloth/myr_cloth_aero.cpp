// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

#include "common/myr_wind.h"
#include "state/myr_ext.h"

namespace miyura {

void advance_sheet_free_motion(const Model& m, const StateView& S, uint32_t s, float h, float inv_h, const StepRuntimeOpts& opts) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t P = sh.particle_count;
    MiyuraFrameStats& ss = S.sheet_stats[s];

    V3* p = S.sheet_p + bp;
    V3* p_prev = S.sheet_p_prev + bp;
    V3* p_start = S.sheet_p_sub_start + bp;
    V3* v_est = S.sheet_v_est + bp;
    V3* f_ext = S.sheet_f_ext + bp;
    V3* coll_norm = S.sheet_coll_norm + bp;
    float* coll_fric = S.sheet_coll_fric + bp;
    uint8_t* coll_hit = S.sheet_coll_hit + bp;
    uint8_t* cflags = S.sheet_contact_flags + bp;
    V3* carry = S.sheet_carry + bp;
    V3* body_shift = S.sheet_body_shift + bp;
    const bool moving = (sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u;
    const SheetParticleParam* pp = m.sheet_particles.data() + bp;

    const M4 M0 = S.root_sub0[sh.root_transform_slot];
    const M4 M1 = S.root_sub1[sh.root_transform_slot];

    // ---- Stage A: Orthogonal additive linear & angular inertia scaling on p AND p_prev ----
    for (uint32_t k = 0; k < P; ++k) carry[k] = p[k];
    float alpha_lin = opts.override_linear_inertia
                          ? opts.override_linear_inertia_scale
                          : sh.root_linear_inertia_scale;
    float alpha_ang = sh.root_angular_inertia_scale;
    bool take_carry = false;
    if (ext_on(opts, kHookHA)) {
        ExtCall x = ext_call(kHookHA, m, S, opts, h);
        x.object = s;
        x.alpha_lin = &alpha_lin;
        x.alpha_ang = &alpha_ang;
        x.take_carry = &take_carry;
        ext_dispatch(opts.ext, x);
    }
    const float beta_lin = 1.0f - alpha_lin;
    const float beta_ang = 1.0f - alpha_ang;

    if (!take_carry && !(beta_lin == 0.0f && beta_ang == 0.0f)) {
        const V3 T0 = translation(M0);
        const V3 T1 = translation(M1);
        const V3 dT = sub(T1, T0);
        const V3 lin_shift = mul(beta_lin, dT);
        for (uint32_t k = 0; k < P; ++k) {
            if (pp[k].inv_mass == 0.0f && !moving) continue;  // moving: the shift is recorded, the position is set below
            const V3 pk = p[k];
            const V3 rk = sub(pk, T0);
            const V3 r_rot = transform_dir(M1, inverse_vector(M0, rk));
            const V3 dR = sub(r_rot, rk);
            p[k] = add(pk, add(lin_shift, mul(beta_ang, dR)));

            const V3 ppk = p_prev[k];
            const V3 rpk = sub(ppk, T0);
            const V3 rp_rot = transform_dir(M1, inverse_vector(M0, rpk));
            const V3 dRp = sub(rp_rot, rpk);
            p_prev[k] = add(ppk, add(lin_shift, mul(beta_ang, dRp)));
        }
    }

    for (uint32_t k = 0; k < P; ++k) {
        const V3 p0 = carry[k];
        carry[k] = sub(p[k], p0);
        if (moving) body_shift[k] = sheet_body_shift(m, sh, pp[k], S.root_sub0, S.root_sub1, p0);
    }

    // Rest-shape restoring (MIYURA_SHEET_FLAG_REST_SHAPE): cascaded like the chain restore, a = w^2 (T - p) - 2 w (v - v_up)
    // with T = p_up + (rest_k - rest_up), "up" = the particle one virtual row above. w^2 = 1 / (bend_compliance *
    // area_density * 1 m^2): the bend compliance of a square metre of fabric acting on its own mass.
    // MIYURA_SHEET_FLAG_MOVING_BODY: solved for the end of the substep, in the advance below. Otherwise explicit, kept
    // below 1 / h, and never pushing into the surface the particle touched in the previous substep.
    const bool use_rest = ((sh.flags & MIYURA_SHEET_FLAG_REST_SHAPE) != 0u) && sh.bend_compliance > 0.0f &&
                          sh.area_density > 0.0f && sh.virt_cols > 0u;
    float w_rest = 0.0f;
    if (use_rest) {
        // bounded so that w^2 cannot overflow for a compliance next to zero; fabrics stay far below
        w_rest = min_f(sqrt_f32(1.0f / (sh.bend_compliance * sh.area_density)), 1.0e6f);
        if (!moving && w_rest * h > 1.0f) w_rest = inv_h;
    }
    const float w2_rest = w_rest * w_rest;
    const float c_rest = 2.0f * w_rest;

    // Update anchored (pinned) particles strictly to their attach frame and estimate substep velocities
    for (uint32_t k = 0; k < P; ++k) {
        V3 a_rest = v3_zero();
        if (use_rest && !moving && k >= sh.virt_cols && pp[k].inv_mass != 0.0f) {
            const uint32_t up = k - sh.virt_cols;  // processed earlier in this loop: p and v_est are current
            const V3 T = add(p[up], sheet_attach_dir(m, sh, pp[k], S.root_sub1, sub(pp[k].rest_local_pos, pp[up].rest_local_pos)));
            const V3 v_k = mul(inv_h, sub(p[k], p_prev[k]));
            const V3 v_up = (pp[up].inv_mass == 0.0f)
                                ? mul(inv_h, sub(p[up], sheet_attach_point(m, sh, pp[up], S.root_sub0)))
                                : v_est[up];
            a_rest = sub(mul(w2_rest, sub(T, p[k])), mul(c_rest, sub(v_k, v_up)));
            if (coll_hit[k] != 0u) {
                const float an = dot(a_rest, coll_norm[k]);
                if (an < 0.0f) a_rest = sub(a_rest, mul(an, coll_norm[k]));
            }
        }
        f_ext[k] = (pp[k].inv_mass != 0.0f) ? mul(1.0f / pp[k].inv_mass, a_rest) : v3_zero();
        coll_hit[k] = 0u;
        coll_fric[k] = 0.0f;
        coll_norm[k] = v3_zero();
        cflags[k] = 0u;
        if (pp[k].inv_mass == 0.0f) {
            const V3 pw = sheet_attach_point(m, sh, pp[k], S.root_sub1);
            p[k] = pw;
            p_prev[k] = pw;
            p_start[k] = pw;
            v_est[k] = moving ? mul(inv_h, sub(body_shift[k], carry[k])) : v3_zero();  // in the terms of the free particles
        } else {
            p_start[k] = p[k];
            v_est[k] = mul(inv_h, sub(p[k], p_prev[k]));
        }
    }

    // ---- External forces: gravity + triangle aerodynamic drag & lift ----
    const bool use_grav = (sh.flags & MIYURA_SHEET_FLAG_GRAVITY) != 0u;
    const bool use_wind = ((sh.flags & MIYURA_SHEET_FLAG_WIND) != 0u) && !opts.is_warmup && opts.wind != nullptr;
    const bool use_aero = (sh.flags & MIYURA_SHEET_FLAG_AERO) != 0u;
    const V3 a_grav = use_grav ? mul(sh.gravity_scale, m.gravity_mps2) : v3_zero();

    if (use_aero && (sh.aero_drag > 0.0f || sh.aero_lift > 0.0f)) {
        constexpr float kHalfRhoAir = 0.6125f;  // 0.5 * 1.225 kg/m^3
        constexpr float kOneThird = 1.0f / 3.0f;
        // Velocity of a corner against the air. MIYURA_SHEET_FLAG_MOVING_BODY: the whole motion, what stage A carried
        // included, less the air_follow share of the body's, which the air moves along with. Otherwise v_est, an anchored
        // corner at rest.
        auto v_air = [&](uint32_t k) -> V3 {
            if (moving) return add(v_est[k], mul(inv_h, sub(carry[k], mul(sh.air_follow, body_shift[k]))));
            return pp[k].inv_mass == 0.0f ? v3_zero() : v_est[k];
        };
        // Anchored corners are at the end of the substep already, free ones at its start. MIYURA_SHEET_FLAG_MOVING_BODY
        // takes the anchored ones back, or a moving body skews the top row of triangles by a substep of travel.
        auto p_air = [&](uint32_t k) -> V3 {
            return (moving && pp[k].inv_mass == 0.0f) ? sub(p[k], mul(h, v_est[k])) : p[k];
        };
        for (uint32_t t = 0; t < sh.triangle_count; ++t) {
            const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + t];
            const V3 pa = p_air(tri.a), pb = p_air(tri.b), pc = p_air(tri.c);
            const V3 N = cross(sub(pb, pa), sub(pc, pa));
            const float two_area = sqrt_f32(len2(N));
            if (!(two_area > k::TAU_MIN)) continue;

            const float area = 0.5f * two_area;
            const V3 n_hat = mul(1.0f / two_area, N);
            const V3 p_tri = mul(kOneThird, add(add(pa, pb), pc));
            const V3 v_tri = mul(kOneThird, add(add(v_air(tri.a), v_air(tri.b)), v_air(tri.c)));
            const V3 v_w = (use_wind && sh.wind_response > 0.0f)
                               ? mul(sh.wind_response, sample_wind_field(opts.wind, p_tri, opts.sim_time_seconds))
                               : v3_zero();
            const V3 v_rel = clip_len(sub(v_w, v_tri), 25.0f);
            const float v_n = dot(v_rel, n_hat);
            const V3 v_t = sub(v_rel, mul(v_n, n_hat));
            const float abs_vn = abs_f32(v_n);

            const V3 f_drag = mul(sh.aero_drag * (abs_vn * v_n), n_hat);
            const V3 f_lift = mul(sh.aero_lift * abs_vn, v_t);
            const V3 f_third = mul((kHalfRhoAir * area) * kOneThird, add(f_drag, f_lift));
            f_ext[tri.a] = add(f_ext[tri.a], f_third);
            f_ext[tri.b] = add(f_ext[tri.b], f_third);
            f_ext[tri.c] = add(f_ext[tri.c], f_third);
        }
    }

    // ---- Explicit Verlet advance with SI exponential damping & speed cap ----
    const float rho = exp_f32(-(sh.damping_rate * h));
    const float v_cap = sh.max_speed_mps;
    const float v_cap2 = v_cap * v_cap;
    // The restore over the whole substep: a and v taken at its end,
    // v1 = (v + h w^2 (T1 - p) + h 2 w (v1_up + v_ref - v_ref_up)) / (1 + h 2 w + h^2 w^2). The damper works against the
    // velocity of the target, the row above plus the turning of the offset to it, or a turning body twists a flared sheet.
    const float rest_div = 1.0f / (1.0f + (h * c_rest) + ((h * h) * w2_rest));
    for (uint32_t k = 0; k < P; ++k) {
        if (pp[k].inv_mass == 0.0f) continue;
        V3 a_k = add(a_grav, mul(pp[k].inv_mass, f_ext[k]));
        if (!use_aero && use_wind && sh.wind_response > 0.0f) {
            a_k = add(a_k, mul(sh.wind_response, sample_wind_field(opts.wind, p[k], opts.sim_time_seconds)));
        }
        V3 v_damped = mul(rho, v_est[k]);
        V3 v_ref = v3_zero();  // the attachment's velocity, in the terms of v_est as for anchored particles
        if (moving) {  // damp only what differs from the attachment's motion, or a moving body drags the sheet behind it
            v_ref = mul(inv_h, sub(body_shift[k], carry[k]));
            v_damped = add(v_ref, mul(rho, sub(v_est[k], v_ref)));
        }
        V3 v_raw = add(v_damped, mul(h, a_k));
        if (use_rest && moving && k >= sh.virt_cols) {
            const uint32_t up = k - sh.virt_cols;  // advanced already: p and v_est are those of the end of the substep
            const V3 T1 = add(p[up], sheet_attach_dir(m, sh, pp[k], S.root_sub1, sub(pp[k].rest_local_pos, pp[up].rest_local_pos)));
            const V3 v_ref_up = mul(inv_h, sub(body_shift[up], carry[up]));
            const V3 v_T1 = add(v_est[up], sub(v_ref, v_ref_up));
            v_raw = mul(rest_div, add(v_raw, add(mul(h * w2_rest, sub(T1, p[k])), mul(h * c_rest, v_T1))));
        }
        V3 v_use = v_raw;
        if (len2(v_raw) > v_cap2) {
            v_use = clip_len(v_raw, v_cap);
            ss.hit_counts[MIYURA_HIT_SPEED_CAP] += 1u;
            ss.saturation_mask |= MIYURA_SAT_SPEED_CAP;
        }
        p_prev[k] = p[k];
        p[k] = add(p[k], mul(h, v_use));
        v_est[k] = v_use;
    }
}

}  // namespace miyura
