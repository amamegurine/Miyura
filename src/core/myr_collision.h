// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 五种图元的单点碰撞（含护栏）。
// 每个函数只做一次测试：命中返回 true 并写出推斥向量 Δp，不修改测试点。
// 命中后的 p ← p + Δp、命中数累加与摩擦更新由调用者负责。
// 后续线段碰撞复用 point_sphere、point_capsule、point_ellipsoid。
// 全部算式按规格括号与结合顺序逐步求值，每步一次 binary32 运算。
#pragma once

#include <cstdint>

#include "math/myr_constants.h"
#include "math/myr_vecmath.h"

namespace miyura {

// 清符号位取绝对值（不使用库函数）
inline float coll_fabs(float f) { return k::bits(k::bits_of(f) & 0x7fffffffu); }

// 球体（1）。R = r_p + r_c 为合成半径。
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

// 胶囊体（2）
inline bool point_capsule(V3 p, V3 A, V3 B, float R, V3* dp) {
    V3 d = sub(p, A);
    V3 u = sub(B, A);
    float qu = len2(u);
    float t = dot(d, u);
    if (t < 0.0f || qu <= k::EPS_GEOM) return point_sphere(p, A, R, dp);  // 退化为球体 A
    if (t > qu) return point_sphere(p, B, R, dp);                          // 退化为球体 B
    float lam = t / qu;
    V3 r = sub(d, mul(lam, u));
    float lt = lam * t;
    float q = coll_fabs(len2(d) - lt);  // 取绝对值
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

// 无限平面（3）。n 为世界单位法向。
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

// 椭球（4）
inline bool point_ellipsoid(V3 p, V3 A, V3 B, float R, V3* dp) {
    V3 b = sub(B, A);
    float L = sqrt_f32(len2(b));
    if (L <= k::EPS_GEOM) return point_sphere(p, A, R, dp);  // 退化为球体 A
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

// 包围盒（5）在盒空间的求值：q 为盒空间测试点，[lo, hi] 为盒角点。
// 命中时 *dq 为盒空间推斥向量（静态 OBB 由调用者再 transform_dir 回世界，动态 AABB 直接使用）。
// 含护栏：仅 s >= tau_min 时才计算 1/s，零偏离轴精确置 +0.0f。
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
    if (m[0] > 0.0f || m[1] > 0.0f || m[2] > 0.0f) {  // 盒外分支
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
        // s < tau_min：落入下方盒内最浅面分支
    }
    // 盒内及极微外距兜底分支：面序 -X, +X, -Y, +Y, -Z, +Z
    float dd[6];
    dd[0] = qk[0] - Ak[0];
    dd[1] = Bk[0] - qk[0];
    dd[2] = qk[1] - Ak[1];
    dd[3] = Bk[1] - qk[1];
    dd[4] = qk[2] - Ak[2];
    dd[5] = Bk[2] - qk[2];
    int f = 0;
    for (int j = 1; j <= 5; ++j)
        if (dd[j] < dd[f]) f = j;  // 严格小于才替换
    float pout = dd[f] + R;
    if (pout > 0.0f) {
        float o[3] = {0.0f, 0.0f, 0.0f};
        o[f >> 1] = (f & 1) ? pout : -pout;
        *dq = V3{o[0], o[1], o[2]};
        return true;
    }
    return false;
}

// 动态世界 AABB：q = p，Δp = Δq
inline bool point_aabb(V3 p, V3 A, V3 B, float R, V3* dp) { return point_box_local(p, A, B, R, dp); }

// 静态局部 OBB：q = inverse_point(M_A, p)，Δp = transform(M_A, Δq, 0)
inline bool point_obb(V3 p, const M4& MA, V3 a_loc, V3 b_loc, float R, V3* dp) {
    V3 q = inverse_point(MA, p);
    V3 dq;
    if (!point_box_local(q, a_loc, b_loc, R, &dq)) return false;
    *dp = transform_dir(MA, dq);
    return true;
}

// ---- 扩张体严格内部判据 inside(x, c, R)，供（ROOT_EXIT）与 X11 共用 ----
// e 为 24 个 float 的缓存条目布局（instance.h CACHE_FLOATS 注释）：类型 1–4 用 [0..2] A、[3..5] B 或平面法向；
// 类型 5 用 [0..15] 骨骼 A 世界矩阵 M_A、[16..21] 局部边界 a_loc、b_loc。type 为本步有效类型（降级后）。
// 不要求存在可用法向，不累计命中，不写状态。
inline bool inside_entry(uint32_t type, const float* e, V3 x, float R) {
    const V3 A = V3{e[0], e[1], e[2]};
    const V3 B = V3{e[3], e[4], e[5]};
    switch (type) {
        case 1: {  // 第 1 项
            float q = len2(sub(x, A));
            return q < (R * R);
        }
        case 2: {  // 第 2 项：同式（含两端退化分支）的平方距离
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
        case 3: {  // 第 3 项
            float h = (dot(x, B) - dot(A, B)) - R;
            return h < 0.0f;
        }
        case 4: {  // 第 4 项：同式求 C_q（长度与 ε_geom 比较沿用既有写法）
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
        case 5: {  // 第 5 项：局部点与 m_k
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

// 第 2 项后半：沿单位参考方向 eh 从根点 p0 出发求出口距离 τ_e（固定 24 次二分）。
// 参考段终点 p0 + L_ref·eh 仍在扩张体内（无出口）时返回 false。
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

}  // namespace miyura
