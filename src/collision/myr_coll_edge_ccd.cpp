// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"

namespace miyura {

namespace {

inline V3 pick_edge_fallback_normal(const ColliderParam& cp, const M4& m1) {
    if (len2(cp.outward_hint) > (k::EPS_GEOM * k::EPS_GEOM)) {
        V3 h = (cp.transform_slot >= 0) ? transform_dir(m1, cp.outward_hint) : cp.outward_hint;
        return normalize_or(h, V3{0.0f, 1.0f, 0.0f});
    }
    return V3{0.0f, 1.0f, 0.0f};
}

// The point of the edge nearest to a tapered capsule is not the one nearest to its axis. The distance to a convex shape is
// convex along a line: golden section over the edge, then the better of its result, the ends and the start (alpha).
void nearest_on_edge_to_taper(V3 u, V3 v, V3 a, V3 b, float ra, float rb, float* alpha, float* beta) {
    const V3 e = sub(v, u);
    auto dist = [&](float t) { return eval_capsule_sdf(add(u, mul(t, e)), a, b, ra, rb, 0.0f, nullptr, nullptr); };
    constexpr float kInvPhi = 0.6180339887f;
    constexpr float kInvPhi2 = 0.3819660113f;
    float lo = 0.0f, hi = 1.0f;
    float x1 = kInvPhi2, x2 = kInvPhi;
    float f1 = dist(x1), f2 = dist(x2);
    for (int it = 0; it < 12; ++it) {
        if (f1 < f2) {
            hi = x2;
            x2 = x1;
            f2 = f1;
            x1 = lo + (kInvPhi2 * (hi - lo));
            f1 = dist(x1);
        } else {
            lo = x1;
            x1 = x2;
            f1 = f2;
            x2 = lo + (kInvPhi * (hi - lo));
            f2 = dist(x2);
        }
    }
    float best = *alpha, f = dist(best);
    const float tries[3] = {(f1 <= f2) ? x1 : x2, 0.0f, 1.0f};
    for (const float t : tries) {
        const float g = dist(t);
        if (g < f) {
            f = g;
            best = t;
        }
    }
    *alpha = best;
    *beta = closest_point_on_taper_param(add(u, mul(best, e)), a, b, ra, rb);
}

}  // namespace

// Continuous warp-edge vs swept sphere/capsule/tapered-capsule CCD with mass-weighted projection.
bool resolve_warp_edge_capsule_ccd(const ColliderParam& cp,
                                   V3 a0, V3 b0, V3 a1, V3 b1, const M4& m1,
                                   float r_scale, float half_thickness,
                                   bool use_swept,
                                   V3 cmin_exp, V3 cmax_exp,
                                   V3 p_u0, V3 p_v0,
                                   V3* p_u1, V3* p_v1,
                                   float w_u, float w_v,
                                   V3* out_normal, float* out_pen) {
    if (w_u <= 0.0f && w_v <= 0.0f) return false;

    const V3 pu1 = *p_u1;
    const V3 pv1 = *p_v1;
    const V3 emin{min_f(min_f(p_u0.x, p_v0.x), min_f(pu1.x, pv1.x)),
                  min_f(min_f(p_u0.y, p_v0.y), min_f(pu1.y, pv1.y)),
                  min_f(min_f(p_u0.z, p_v0.z), min_f(pu1.z, pv1.z))};
    const V3 emax{max_f(max_f(p_u0.x, p_v0.x), max_f(pu1.x, pv1.x)),
                  max_f(max_f(p_u0.y, p_v0.y), max_f(pu1.y, pv1.y)),
                  max_f(max_f(p_u0.z, p_v0.z), max_f(pu1.z, pv1.z))};
    if (!aabb_overlap_v3(emin, emax, cmin_exp, cmax_exp)) {
        return false;
    }

    const float ra = cp.radii.x * r_scale;
    const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
    const V3 sa0 = a0;
    const V3 sb0 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a0 : b0;
    const V3 sa1 = a1;
    const V3 sb1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a1 : b1;

    auto eval_edge_t = [&](float t, float* out_a, float* out_b, V3* out_qe, V3* out_qc, float* out_R) -> float {
        const V3 put = lerp_v3(p_u0, pu1, t);
        const V3 pvt = lerp_v3(p_v0, pv1, t);
        const V3 at = lerp_v3(sa0, sa1, t);
        const V3 bt = lerp_v3(sb0, sb1, t);
        float alpha = 0.0f, beta = 0.0f;
        closest_points_segment_segment(put, pvt, at, bt, &alpha, &beta);
        if (ra != rb) nearest_on_edge_to_taper(put, pvt, at, bt, ra, rb, &alpha, &beta);
        const V3 qe = add(put, mul(alpha, sub(pvt, put)));
        const V3 qc = add(at, mul(beta, sub(bt, at)));
        const float rc = ra + (beta * (rb - ra));
        const float R = rc + half_thickness;
        if (out_a) *out_a = alpha;
        if (out_b) *out_b = beta;
        if (out_qe) *out_qe = qe;
        if (out_qc) *out_qc = qc;
        if (out_R) *out_R = R;
        return sqrt_f32(len2(sub(qe, qc))) - R;
    };

    float alpha_use = 0.0f;
    float beta_use = 0.0f;
    float R_use = 0.0f;
    V3 qe_cur{};
    V3 qc_cur{};
    V3 n_hat{};

    if (use_swept) {
        const float t_samples[5] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
        float f_samples[5];
        int best_k = 0;
        for (int k = 0; k < 5; ++k) {
            f_samples[k] = eval_edge_t(t_samples[k], nullptr, nullptr, nullptr, nullptr, nullptr);
            if (f_samples[k] < f_samples[best_k]) best_k = k;
        }
        float lo = (best_k > 0) ? t_samples[best_k - 1] : 0.0f;
        float hi = (best_k < 4) ? t_samples[best_k + 1] : 1.0f;

        constexpr float kInvPhi = 0.6180339887f;
        constexpr float kInvPhi2 = 0.3819660113f;
        float x1 = lo + (kInvPhi2 * (hi - lo));
        float x2 = lo + (kInvPhi * (hi - lo));
        float f1 = eval_edge_t(x1, nullptr, nullptr, nullptr, nullptr, nullptr);
        float f2 = eval_edge_t(x2, nullptr, nullptr, nullptr, nullptr, nullptr);
        for (int it = 0; it < 3; ++it) {
            if (f1 < f2) {
                hi = x2;
                x2 = x1;
                f2 = f1;
                x1 = lo + (kInvPhi2 * (hi - lo));
                f1 = eval_edge_t(x1, nullptr, nullptr, nullptr, nullptr, nullptr);
            } else {
                lo = x1;
                x1 = x2;
                f1 = f2;
                x2 = lo + (kInvPhi * (hi - lo));
                f2 = eval_edge_t(x2, nullptr, nullptr, nullptr, nullptr, nullptr);
            }
        }
        const float t_star = (f1 <= f2) ? x1 : x2;
        const float f_star = (f1 <= f2) ? f1 : f2;
        const float f_end = f_samples[4];
        if (!(f_star < 0.0f || f_end < 0.0f)) {
            return false;
        }

        float a0_p = 0.0f, b0_p = 0.0f, as_p = 0.0f, bs_p = 0.0f, a1_p = 0.0f, b1_p = 0.0f;
        V3 qe0{}, qc0{}, qes{}, qcs{}, qe1{}, qc1{};
        float R0 = 0.0f, Rs = 0.0f, R1 = 0.0f;
        const float f0 = eval_edge_t(0.0f, &a0_p, &b0_p, &qe0, &qc0, &R0);
        (void)eval_edge_t(t_star, &as_p, &bs_p, &qes, &qcs, &Rs);
        (void)eval_edge_t(1.0f, &a1_p, &b1_p, &qe1, &qc1, &R1);
        (void)a0_p;
        (void)b0_p;
        (void)R0;

        const V3 qe_s_end = add(pu1, mul(as_p, sub(pv1, pu1)));
        const V3 qc_s_end = add(sa1, mul(bs_p, sub(sb1, sa1)));

        bool tunneled = false;
        if (f0 >= 0.0f && f_star < 0.0f) {
            const V3 d0 = sub(qe0, qc0);
            const float d0_len = sqrt_f32(len2(d0));
            if (d0_len > k::EPS_GEOM) {
                const V3 n_entry = mul(1.0f / d0_len, d0);
                if (dot(sub(qe_s_end, qc_s_end), n_entry) < 0.0f) {
                    n_hat = n_entry;
                    alpha_use = as_p;
                    beta_use = bs_p;
                    qe_cur = qe_s_end;
                    qc_cur = qc_s_end;
                    R_use = Rs;
                    tunneled = true;
                }
            }
        }
        if (!tunneled) {
            if (f_end < 0.0f) {
                alpha_use = a1_p;
                beta_use = b1_p;
                qe_cur = qe1;
                qc_cur = qc1;
                R_use = R1;
            } else {
                alpha_use = as_p;
                beta_use = bs_p;
                qe_cur = qe_s_end;
                qc_cur = qc_s_end;
                R_use = Rs;
            }
            const V3 d_cur = sub(qe_cur, qc_cur);
            const float d_len = sqrt_f32(len2(d_cur));
            if (d_len > k::EPS_GEOM) {
                n_hat = mul(1.0f / d_len, d_cur);
            } else {
                const V3 d_s = sub(qes, qcs);
                const float ds_len = sqrt_f32(len2(d_s));
                n_hat = (ds_len > k::EPS_GEOM) ? mul(1.0f / ds_len, d_s) : pick_edge_fallback_normal(cp, m1);
            }
        }
    } else {
        const float f1 = eval_edge_t(1.0f, &alpha_use, &beta_use, &qe_cur, &qc_cur, &R_use);
        if (!(f1 < 0.0f)) return false;
        const V3 d_cur = sub(qe_cur, qc_cur);
        const float d_len = sqrt_f32(len2(d_cur));
        n_hat = (d_len > k::EPS_GEOM) ? mul(1.0f / d_len, d_cur) : pick_edge_fallback_normal(cp, m1);
    }

    const float cur_signed = dot(sub(qe_cur, qc_cur), n_hat);
    const float delta_d = R_use - cur_signed;
    if (!(delta_d > 0.0f)) return false;

    const float s_u = 1.0f - alpha_use;
    const float s_v = alpha_use;
    const float D = (w_u * (s_u * s_u)) + (w_v * (s_v * s_v));
    if (!(D > 1.0e-12f)) return false;

    float c_u = (w_u * s_u) / D;
    float c_v = (w_v * s_v) / D;
    if (w_u == 0.0f && c_v > 2.5f) c_v = 2.5f;
    if (w_v == 0.0f && c_u > 2.5f) c_u = 2.5f;

    *p_u1 = add(pu1, mul(delta_d * c_u, n_hat));
    *p_v1 = add(pv1, mul(delta_d * c_v, n_hat));
    if (out_normal) *out_normal = n_hat;
    if (out_pen) *out_pen = delta_d;
    return true;
}

}  // namespace miyura
