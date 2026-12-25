// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"

namespace miyura {

namespace {

inline bool aabb_sweep_overlap(V3 p0, V3 p1, V3 a0, V3 b0, V3 a1, V3 b1, float pad) {
    const float pmin_x = min_f(p0.x, p1.x), pmax_x = max_f(p0.x, p1.x);
    const float pmin_y = min_f(p0.y, p1.y), pmax_y = max_f(p0.y, p1.y);
    const float pmin_z = min_f(p0.z, p1.z), pmax_z = max_f(p0.z, p1.z);

    const float cmin_x = min_f(min_f(a0.x, b0.x), min_f(a1.x, b1.x)) - pad;
    const float cmax_x = max_f(max_f(a0.x, b0.x), max_f(a1.x, b1.x)) + pad;
    if (pmax_x < cmin_x || pmin_x > cmax_x) return false;

    const float cmin_y = min_f(min_f(a0.y, b0.y), min_f(a1.y, b1.y)) - pad;
    const float cmax_y = max_f(max_f(a0.y, b0.y), max_f(a1.y, b1.y)) + pad;
    if (pmax_y < cmin_y || pmin_y > cmax_y) return false;

    const float cmin_z = min_f(min_f(a0.z, b0.z), min_f(a1.z, b1.z)) - pad;
    const float cmax_z = max_f(max_f(a0.z, b0.z), max_f(a1.z, b1.z)) + pad;
    if (pmax_z < cmin_z || pmin_z > cmax_z) return false;

    return true;
}

inline V3 pick_fallback_normal(const ColliderParam& cp, const M4& m1,
                               int8_t* side_sign, V3 side_hint_n, bool use_side_hist) {
    if (len2(cp.outward_hint) > (k::EPS_GEOM * k::EPS_GEOM)) {
        V3 h = (cp.transform_slot >= 0) ? transform_dir(m1, cp.outward_hint) : cp.outward_hint;
        return normalize_or(h, V3{0.0f, 1.0f, 0.0f});
    }
    if (use_side_hist && side_sign && *side_sign != 0 && len2(side_hint_n) > (k::EPS_GEOM * k::EPS_GEOM)) {
        V3 n = normalize_or(side_hint_n, V3{0.0f, 1.0f, 0.0f});
        return (*side_sign < 0) ? neg(n) : n;
    }
    return V3{0.0f, 1.0f, 0.0f};
}

}  // namespace

bool resolve_point_collider(const ColliderParam& cp,
                            V3 a0, V3 b0, V3 a1, V3 b1, const M4& m1,
                            float r_scale, float node_radius,
                            V3 p_prev, V3* p_cur,
                            int8_t* side_sign, V3 side_hint_n, bool use_side_hist,
                            ContactSet4* cs,
                            uint32_t* hit_point, uint32_t* hit_swept, uint32_t* hit_barrier,
                            float* max_pen) {
    V3 p = *p_cur;
    const bool swept_on = (cp.flags & MIYURA_COLL_FLAG_SWEPT_CCD) != 0u;
    const bool barrier_on = ((cp.flags & MIYURA_COLL_FLAG_NEAR_BARRIER) != 0u) && (cp.barrier_width > 0.0f);

    if (cp.kind == MIYURA_COLLIDER_SPHERE ||
        cp.kind == MIYURA_COLLIDER_CAPSULE ||
        cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) {
        const float ra = cp.radii.x * r_scale;
        const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
        const V3 seg_a0 = a0;
        const V3 seg_b0 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a0 : b0;
        const V3 seg_a1 = a1;
        const V3 seg_b1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a1 : b1;
        const float r_max = max_f(ra, rb);
        const float r_pad = (r_max + node_radius) + (barrier_on ? cp.barrier_width : 0.0f);

        // Coarse AABB sweep filter
        if (!aabb_sweep_overlap(p_prev, p, seg_a0, seg_b0, seg_a1, seg_b1, r_pad)) {
            return false;
        }

        // 1. Free-space strictly zero-gradient near-body barrier
        if (barrier_on) {
            V3 q1{};
            float R1 = 0.0f;
            const float d1 = eval_capsule_sdf(p, seg_a1, seg_b1, ra, rb, node_radius, &q1, &R1);
            // Strictly untouched when d1 >= barrier_width
            if (d1 > 0.0f && d1 < cp.barrier_width) {
                const V3 diff = sub(p, q1);
                const float dl = sqrt_f32(len2(diff));
                const V3 n_hat = (dl > k::EPS_GEOM)
                                     ? mul(1.0f / dl, diff)
                                     : pick_fallback_normal(cp, m1, side_sign, side_hint_n, use_side_hist);
                const float gap = cp.barrier_width - d1;
                const float mag = cp.barrier_stiffness * ((gap * gap) / cp.barrier_width);
                p = add(p, mul(mag, n_hat));
                *p_cur = p;
                if (hit_barrier) *hit_barrier += 1u;
            }
        }

        // 2. Swept CCD (4-segment uniform sampling + 3-step golden section) or static test
        if (swept_on) {
            auto eval_t = [&](float t, V3* q_out, float* R_out) -> float {
                const V3 pt = lerp_v3(p_prev, p, t);
                const V3 at = lerp_v3(seg_a0, seg_a1, t);
                const V3 bt = lerp_v3(seg_b0, seg_b1, t);
                return eval_capsule_sdf(pt, at, bt, ra, rb, node_radius, q_out, R_out);
            };

            float t_samples[5] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f};
            float f_samples[5];
            int best_k = 0;
            for (int k = 0; k < 5; ++k) {
                f_samples[k] = eval_t(t_samples[k], nullptr, nullptr);
                if (f_samples[k] < f_samples[best_k]) best_k = k;
            }
            float lo = (best_k > 0) ? t_samples[best_k - 1] : 0.0f;
            float hi = (best_k < 4) ? t_samples[best_k + 1] : 1.0f;

            // Deterministic 3-step golden-section refinement
            constexpr float kInvPhi = 0.6180339887f;
            constexpr float kInvPhi2 = 0.3819660113f;
            float x1 = lo + (kInvPhi2 * (hi - lo));
            float x2 = lo + (kInvPhi * (hi - lo));
            float f1 = eval_t(x1, nullptr, nullptr);
            float f2 = eval_t(x2, nullptr, nullptr);
            for (int it = 0; it < 3; ++it) {
                if (f1 < f2) {
                    hi = x2;
                    x2 = x1;
                    f2 = f1;
                    x1 = lo + (kInvPhi2 * (hi - lo));
                    f1 = eval_t(x1, nullptr, nullptr);
                } else {
                    lo = x1;
                    x1 = x2;
                    f1 = f2;
                    x2 = lo + (kInvPhi * (hi - lo));
                    f2 = eval_t(x2, nullptr, nullptr);
                }
            }
            const float t_star = (f1 <= f2) ? x1 : x2;
            const float f_star = (f1 <= f2) ? f1 : f2;
            const float f_end = f_samples[4];
            if (!(f_star < 0.0f || f_end < 0.0f)) {
                return false;
            }

            // Compute current capsule closest point & entry-side normal to block full tunnel-through
            V3 q0{}, q_star{}, q1{};
            float R0 = 0.0f, R_star = 0.0f, R1 = 0.0f;
            const float f0 = eval_t(0.0f, &q0, &R0);
            (void)eval_t(t_star, &q_star, &R_star);
            (void)eval_t(1.0f, &q1, &R1);

            const V3 d1_vec = sub(p, q1);
            const float d1_len = sqrt_f32(len2(d1_vec));
            V3 n_res{};
            bool tunneled = false;

            if (f0 >= 0.0f && f_star < 0.0f) {
                const V3 d0_vec = sub(p_prev, q0);
                const float d0_len = sqrt_f32(len2(d0_vec));
                if (d0_len > k::EPS_GEOM) {
                    const V3 n_entry = mul(1.0f / d0_len, d0_vec);
                    if (dot(d1_vec, n_entry) < 0.0f) {
                        // Swept completely across capsule axis: push back to entry side
                        n_res = n_entry;
                        tunneled = true;
                    }
                }
            }
            if (!tunneled) {
                if (d1_len > k::EPS_GEOM) {
                    n_res = mul(1.0f / d1_len, d1_vec);
                } else {
                    const V3 pt_star = lerp_v3(p_prev, p, t_star);
                    const V3 ds_vec = sub(pt_star, q_star);
                    const float ds_len = sqrt_f32(len2(ds_vec));
                    if (ds_len > k::EPS_GEOM) {
                        n_res = mul(1.0f / ds_len, ds_vec);
                    } else {
                        n_res = pick_fallback_normal(cp, m1, side_sign, side_hint_n, use_side_hist);
                    }
                }
            }

            const float cur_signed = dot(sub(p, q1), n_res);
            const float pen = R1 - cur_signed;
            if (pen > 0.0f) {
                if (max_pen && pen > *max_pen) *max_pen = pen;
                const V3 p_new = add(q1, mul(R1, n_res));
                *p_cur = p_new;
                if (cs) cs->add(n_res, dot(n_res, p_new), cp.surface_friction);
                if (use_side_hist && side_sign && len2(side_hint_n) > (k::EPS_GEOM * k::EPS_GEOM)) {
                    const float sd = dot(n_res, side_hint_n);
                    if (sd > 0.0f) *side_sign = 1;
                    else if (sd < 0.0f) *side_sign = -1;
                }
                if (hit_swept) *hit_swept += 1u;
                return true;
            }
            return false;
        }

        // Static point vs sphere / capsule / tapered capsule
        V3 q1{};
        float R1 = 0.0f;
        const float d1 = eval_capsule_sdf(p, seg_a1, seg_b1, ra, rb, node_radius, &q1, &R1);
        if (!(d1 < 0.0f)) return false;

        const V3 diff = sub(p, q1);
        const float dl = sqrt_f32(len2(diff));
        const V3 n_res = (dl > k::EPS_GEOM)
                             ? mul(1.0f / dl, diff)
                             : pick_fallback_normal(cp, m1, side_sign, side_hint_n, use_side_hist);
        const float pen = -d1;
        if (max_pen && pen > *max_pen) *max_pen = pen;
        const V3 p_new = add(q1, mul(R1, n_res));
        *p_cur = p_new;
        if (cs) cs->add(n_res, dot(n_res, p_new), cp.surface_friction);
        if (hit_point) *hit_point += 1u;
        return true;
    }

    if (cp.kind == MIYURA_COLLIDER_ELLIPSOID) {
        const V3 loc = (cp.transform_slot >= 0) ? sub(inverse_point(m1, p), cp.p0) : sub(p, cp.p0);
        const float rx = (cp.radii.x * r_scale) + node_radius;
        const float ry = (cp.radii.y * r_scale) + node_radius;
        const float rz = (cp.radii.z * r_scale) + node_radius;
        if (rx <= k::EPS_GEOM || ry <= k::EPS_GEOM || rz <= k::EPS_GEOM) return false;
        const V3 s{loc.x / rx, loc.y / ry, loc.z / rz};
        const float sl2 = len2(s);
        if (!(sl2 < 1.0f)) return false;
        const float sl = sqrt_f32(sl2);
        V3 s_dir = (sl > k::EPS_GEOM) ? mul(1.0f / sl, s) : V3{0.0f, 1.0f, 0.0f};
        const V3 loc_surf{s_dir.x * rx, s_dir.y * ry, s_dir.z * rz};
        const V3 p_new = (cp.transform_slot >= 0) ? transform_point(m1, add(cp.p0, loc_surf)) : add(cp.p0, loc_surf);
        const V3 dp = sub(p_new, p);
        const float pen = sqrt_f32(len2(dp));
        if (max_pen && pen > *max_pen) *max_pen = pen;
        const V3 n_res = normalize_or(dp, V3{0.0f, 1.0f, 0.0f});
        *p_cur = p_new;
        if (cs) cs->add(n_res, dot(n_res, p_new), cp.surface_friction);
        if (hit_point) *hit_point += 1u;
        return true;
    }

    if (cp.kind == MIYURA_COLLIDER_OBB) {
        const V3 loc = (cp.transform_slot >= 0) ? sub(inverse_point(m1, p), cp.p0) : sub(p, cp.p0);
        const float pad = (cp.radii.x * r_scale) + node_radius;
        const V3 ext{cp.p1.x + pad, cp.p1.y + pad, cp.p1.z + pad};
        if (abs_f32(loc.x) >= ext.x || abs_f32(loc.y) >= ext.y || abs_f32(loc.z) >= ext.z) {
            return false;
        }
        const float dx = ext.x - abs_f32(loc.x);
        const float dy = ext.y - abs_f32(loc.y);
        const float dz = ext.z - abs_f32(loc.z);
        V3 loc_new = loc;
        V3 n_loc = v3_zero();
        float pen = dx;
        if (dx <= dy && dx <= dz) {
            const float sgn = (loc.x >= 0.0f) ? 1.0f : -1.0f;
            loc_new.x = sgn * ext.x;
            n_loc.x = sgn;
            pen = dx;
        } else if (dy <= dz) {
            const float sgn = (loc.y >= 0.0f) ? 1.0f : -1.0f;
            loc_new.y = sgn * ext.y;
            n_loc.y = sgn;
            pen = dy;
        } else {
            const float sgn = (loc.z >= 0.0f) ? 1.0f : -1.0f;
            loc_new.z = sgn * ext.z;
            n_loc.z = sgn;
            pen = dz;
        }
        if (max_pen && pen > *max_pen) *max_pen = pen;
        const V3 p_new = (cp.transform_slot >= 0) ? transform_point(m1, add(cp.p0, loc_new)) : add(cp.p0, loc_new);
        const V3 n_res = (cp.transform_slot >= 0) ? transform_dir(m1, n_loc) : n_loc;
        *p_cur = p_new;
        if (cs) cs->add(n_res, dot(n_res, p_new), cp.surface_friction);
        if (hit_point) *hit_point += 1u;
        return true;
    }

    if (cp.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
        const V3 n_res = normalize_or(b1, V3{0.0f, 1.0f, 0.0f});
        const float req = cp.one_sided_margin + node_radius;
        const float dist = dot(sub(p, a1), n_res) - req;
        if (barrier_on && dist > 0.0f && dist < cp.barrier_width) {
            const float gap = cp.barrier_width - dist;
            const float mag = cp.barrier_stiffness * ((gap * gap) / cp.barrier_width);
            p = add(p, mul(mag, n_res));
            *p_cur = p;
            if (hit_barrier) *hit_barrier += 1u;
            return false;
        }
        if (!(dist < 0.0f)) return false;
        const float pen = -dist;
        if (max_pen && pen > *max_pen) *max_pen = pen;
        const V3 p_new = add(p, mul(pen, n_res));
        *p_cur = p_new;
        if (cs) cs->add(n_res, dot(n_res, p_new), cp.surface_friction);
        if (hit_point) *hit_point += 1u;
        return true;
    }

    return false;
}

bool resolve_root_exit_collider(const ColliderParam& cp,
                                V3 a1, V3 b1, const M4& m1,
                                float r_scale, float node_radius,
                                V3 p0, float seg_len, float exit_margin,
                                V3* p1) {
    if (cp.kind != MIYURA_COLLIDER_SPHERE &&
        cp.kind != MIYURA_COLLIDER_CAPSULE &&
        cp.kind != MIYURA_COLLIDER_TAPERED_CAPSULE) {
        return false;
    }
    const float ra = cp.radii.x * r_scale;
    const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
    const V3 seg_b = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a1 : b1;

    // Only triggers if root p0 itself lies strictly inside the expanded collider
    const float d_root = eval_capsule_sdf(p0, a1, seg_b, ra, rb, node_radius, nullptr, nullptr);
    if (!(d_root < 0.0f)) return false;

    const V3 seg = sub(*p1, p0);
    const float sl = sqrt_f32(len2(seg));
    if (sl <= k::EPS_GEOM) return false;
    const V3 dir = mul(1.0f / sl, seg);

    const float d_tip = eval_capsule_sdf(*p1, a1, seg_b, ra, rb, node_radius, nullptr, nullptr);
    if (d_tip >= exit_margin) return false;

    // Find smallest parameter tau along dir where SDF crosses 0 via deterministic 20-step bisection
    float lo = 0.0f;
    float hi = sl;
    if (eval_capsule_sdf(add(p0, mul(hi, dir)), a1, seg_b, ra, rb, node_radius, nullptr, nullptr) < 0.0f) {
        hi = sl + (max_f(ra, rb) + node_radius + exit_margin);
    }
    for (int it = 0; it < 20; ++it) {
        const float mid = 0.5f * (lo + hi);
        const V3 pm = add(p0, mul(mid, dir));
        if (eval_capsule_sdf(pm, a1, seg_b, ra, rb, node_radius, nullptr, nullptr) < 0.0f) lo = mid;
        else hi = mid;
    }
    const V3 exit_pt = add(p0, mul(hi, dir));
    V3 q{};
    float R = 0.0f;
    (void)eval_capsule_sdf(exit_pt, a1, seg_b, ra, rb, node_radius, &q, &R);
    V3 n_out = normalize_or(sub(exit_pt, q), pick_fallback_normal(cp, m1, nullptr, v3_zero(), false));
    const float req = max_f(0.0f, (R + exit_margin) - dot(sub(*p1, q), n_out));
    const float cap = (0.25f * seg_len) + exit_margin;
    const float push = min_f(req, cap);
    if (push > 0.0f) {
        *p1 = add(*p1, mul(push, n_out));
        return true;
    }
    return false;
}

}  // namespace miyura
