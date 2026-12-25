// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "math/myr_constants.h"
#include "math/myr_vecmath.h"

namespace miyura {

inline float coll_fabs(float f) { return k::bits(k::bits_of(f) & 0x7fffffffu); }

inline bool point_sphere(V3 p, V3 A, float R, V3* dp) {
    V3 d = sub(p, A);
    float q = len2(d);
    float RR = R * R;
    if (q > k::EPS_GEOM && q < RR) {
        float sq = sqrt_f32(q);
        float ratio = R / sq;
        float scale = ratio - 1.0f;
        *dp = mul(scale, d);
        return true;
    }
    return false;
}

inline bool point_capsule(V3 p, V3 A, V3 B, float R, V3* dp) {
    V3 d = sub(p, A);
    V3 u = sub(B, A);
    float qu = len2(u);
    float t = dot(d, u);
    if (t < 0.0f || qu <= k::EPS_GEOM) return point_sphere(p, A, R, dp);
    if (t > qu) return point_sphere(p, B, R, dp);
    float lam = t / qu;
    V3 r = sub(d, mul(lam, u));
    float lt = lam * t;
    float q = coll_fabs(len2(d) - lt);
    float RR = R * R;
    if (q > k::EPS_GEOM && q < RR) {
        float sq = sqrt_f32(q);
        float ratio = R / sq;
        float scale = ratio - 1.0f;
        *dp = mul(scale, r);
        return true;
    }
    return false;
}

inline bool point_plane(V3 p, V3 A, V3 n, float R, V3* dp) {
    float dpn = dot(p, n);
    float dan = dot(A, n);
    float h = (dpn - dan) - R;
    if (h < 0.0f) {
        *dp = neg(mul(n, h));
        return true;
    }
    return false;
}

inline bool point_ellipsoid(V3 p, V3 A, V3 B, float R, V3* dp) {
    V3 b = sub(B, A);
    float L = sqrt_f32(len2(b));
    if (L <= k::EPS_GEOM) return point_sphere(p, A, R, dp);
    if (R <= k::EPS_GEOM) return false;
    float c = 0.5f * L;
    float RR = R * R;
    float a2 = RR + (c * c);
    float a = sqrt_f32(a2);
    V3 v1 = sub(p, A);
    float q1 = len2(v1);
    V3 v2 = sub(p, B);
    float q2 = len2(v2);
    if (q1 <= k::EPS_GEOM || q2 <= k::EPS_GEOM) return false;
    float d1 = sqrt_f32(q1);
    float d2 = sqrt_f32(q2);
    float dsum = d1 + d2;
    float a2x = 2.0f * a;
    if (dsum >= a2x) return false;
    float inv1 = 1.0f / d1;
    float inv2 = 1.0f / d2;
    V3 g = add(mul(inv1, v1), mul(inv2, v2));
    float qg = len2(g);
    if (qg <= k::EPS_GEOM) return false;
    float ing = 1.0f / sqrt_f32(qg);
    V3 nh = mul(ing, g);
    float invL = 1.0f / L;
    V3 e = mul(invL, b);
    V3 O = mul(add(A, B), 0.5f);
    float beta = RR / a2;
    V3 w = sub(p, O);
    float wpar = dot(w, e);
    V3 wperp = sub(w, mul(wpar, e));
    float npar = dot(nh, e);
    V3 nperp = sub(nh, mul(npar, e));
    float nn = npar * npar;
    float Aq = (beta * nn) + len2(nperp);
    float wn = wpar * npar;
    float Bq = (beta * wn) + dot(wperp, nperp);
    float ww = wpar * wpar;
    float Cq = ((beta * ww) + len2(wperp)) - RR;
    if (Cq >= 0.0f || Aq < k::TAU_MIN) return false;
    float bb = Bq * Bq;
    float ac = Aq * Cq;
    float sq = sqrt_f32(bb - ac);
    float delta;
    if (Bq >= 0.0f) {
        delta = (-Cq) / (Bq + sq);
    } else {
        delta = (sq - Bq) / Aq;
    }
    *dp = mul(delta, nh);
    return true;
}

inline bool point_box_local(V3 q, V3 lo, V3 hi, float R, V3* dq) {
    const float qk[3] = {q.x, q.y, q.z};
    const float Ak[3] = {lo.x, lo.y, lo.z};
    const float Bk[3] = {hi.x, hi.y, hi.z};
    float e[3], m[3];
    for (int i = 0; i < 3; ++i) {
        if (qk[i] < Ak[i]) {
            e[i] = qk[i] - Ak[i];
            m[i] = Ak[i] - qk[i];
        } else if (qk[i] > Bk[i]) {
            e[i] = qk[i] - Bk[i];
            m[i] = qk[i] - Bk[i];
        } else {
            e[i] = 0.0f;
            m[i] = 0.0f;
        }
    }
    if (m[0] > 0.0f || m[1] > 0.0f || m[2] > 0.0f) {
        float m0 = m[0] * m[0];
        float m1 = m[1] * m[1];
        float m2 = m[2] * m[2];
        float s2 = (m0 + m1) + m2;
        float s = sqrt_f32(s2);
        if (s >= R) return false;
        if (s >= k::TAU_MIN) {
            float pmag = R - s;
            float sinv = 1.0f / s;
            float o[3];
            for (int i = 0; i < 3; ++i) {
                if (e[i] != 0.0f) {
                    float es = e[i] * sinv;
                    o[i] = es * pmag;
                } else {
                    o[i] = 0.0f;
                }
            }
            *dq = V3{o[0], o[1], o[2]};
            return true;
        }
    }
    float dd[6];
    dd[0] = qk[0] - Ak[0];
    dd[1] = Bk[0] - qk[0];
    dd[2] = qk[1] - Ak[1];
    dd[3] = Bk[1] - qk[1];
    dd[4] = qk[2] - Ak[2];
    dd[5] = Bk[2] - qk[2];
    int f = 0;
    for (int j = 1; j <= 5; ++j)
        if (dd[j] < dd[f]) f = j;
    float pout = dd[f] + R;
    if (pout > 0.0f) {
        float o[3] = {0.0f, 0.0f, 0.0f};
        o[f >> 1] = (f & 1) ? pout : -pout;
        *dq = V3{o[0], o[1], o[2]};
        return true;
    }
    return false;
}

inline bool point_aabb(V3 p, V3 A, V3 B, float R, V3* dp) { return point_box_local(p, A, B, R, dp); }

inline bool point_obb(V3 p, const M4& MA, V3 a_loc, V3 b_loc, float R, V3* dp) {
    V3 q = inverse_point(MA, p);
    V3 dq;
    if (!point_box_local(q, a_loc, b_loc, R, &dq)) return false;
    *dp = transform_dir(MA, dq);
    return true;
}

inline bool inside_entry(uint32_t type, const float* e, V3 x, float R) {
    const V3 A = V3{e[0], e[1], e[2]};
    const V3 B = V3{e[3], e[4], e[5]};
    switch (type) {
        case 1: {
            float q = len2(sub(x, A));
            return q < (R * R);
        }
        case 2: {
            V3 d = sub(x, A);
            V3 u = sub(B, A);
            float qu = len2(u);
            float t = dot(d, u);
            float q;
            if (t < 0.0f || qu <= k::EPS_GEOM) {
                q = len2(d);
            } else if (t > qu) {
                q = len2(sub(x, B));
            } else {
                float lam = t / qu;
                float lt = lam * t;
                q = coll_fabs(len2(d) - lt);
            }
            return q < (R * R);
        }
        case 3: {
            float h = (dot(x, B) - dot(A, B)) - R;
            return h < 0.0f;
        }
        case 4: {
            V3 b = sub(B, A);
            float L = sqrt_f32(len2(b));
            if (L <= k::EPS_GEOM) return len2(sub(x, A)) < (R * R);
            if (R <= k::EPS_GEOM) return false;
            float c = 0.5f * L;
            float RR = R * R;
            float a2 = RR + (c * c);
            float invL = 1.0f / L;
            V3 ev = mul(invL, b);
            V3 O = mul(add(A, B), 0.5f);
            float beta = RR / a2;
            V3 w = sub(x, O);
            float wpar = dot(w, ev);
            V3 wperp = sub(w, mul(wpar, ev));
            float ww = wpar * wpar;
            float Cq = ((beta * ww) + len2(wperp)) - RR;
            return Cq < 0.0f;
        }
        case 5: {
            M4 MA;
            for (int i = 0; i < 16; ++i) MA.m[i] = e[i];
            V3 q = inverse_point(MA, x);
            const float qk[3] = {q.x, q.y, q.z};
            const float Ak[3] = {e[16], e[17], e[18]};
            const float Bk[3] = {e[19], e[20], e[21]};
            float m[3];
            for (int i = 0; i < 3; ++i) {
                if (qk[i] < Ak[i]) m[i] = Ak[i] - qk[i];
                else if (qk[i] > Bk[i]) m[i] = qk[i] - Bk[i];
                else m[i] = 0.0f;
            }
            float s2 = ((m[0] * m[0]) + (m[1] * m[1])) + (m[2] * m[2]);
            if (s2 < (R * R)) return true;
            return k::bits_of(m[0]) == 0u && k::bits_of(m[1]) == 0u && k::bits_of(m[2]) == 0u;
        }
        default: return false;
    }
}

inline bool root_exit_tau(uint32_t type, const float* e, V3 p0, V3 eh, float L_ref, float R, float* tau_out) {
    if (inside_entry(type, e, add(p0, mul(L_ref, eh)), R)) return false;
    float lo = 0.0f, hi = L_ref;
    for (int it = 0; it < 24; ++it) {
        const float m = (lo + hi) * 0.5f;
        if (inside_entry(type, e, add(p0, mul(m, eh)), R)) lo = m;
        else hi = m;
    }
    *tau_out = hi;
    return true;
}

}
