// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
// Deterministic scalar helpers for the rig layer: no CRT transcendental functions, no fused operations.
#include <cstdint>

#include "math/myr_sfmath.h"

namespace miyura_rig {

inline double abs_d(double x) { return x < 0.0 ? -x : x; }
inline float abs_f(float x) { return x < 0.0f ? -x : x; }
inline double min_d(double a, double b) { return b < a ? b : a; }
inline double max_d(double a, double b) { return a < b ? b : a; }
inline double clamp_d(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float clamp_f(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline bool finite_d(double x) { return x == x && x - x == 0.0; }
inline bool finite_f(float x) { return x == x && x - x == 0.0f; }

// Newton iteration seeded by the deterministic float root; fixed iteration count.
inline double sqrt_d(double x) {
    if (!(x > 1.0e-30)) return 0.0;
    double s = static_cast<double>(miyura::sqrt_f32(static_cast<float>(x)));
    if (!(s > 0.0)) s = 1.0e-15;
    for (int i = 0; i < 4; ++i) {
        const double q = x / s;
        s = 0.5 * (s + q);
    }
    return s;
}

struct V3 {
    double x = 0.0, y = 0.0, z = 0.0;
};
inline V3 v3(double x, double y, double z) { V3 r; r.x = x; r.y = y; r.z = z; return r; }
inline V3 operator+(const V3& a, const V3& b) { return v3(a.x + b.x, a.y + b.y, a.z + b.z); }
inline V3 operator-(const V3& a, const V3& b) { return v3(a.x - b.x, a.y - b.y, a.z - b.z); }
inline V3 operator*(double s, const V3& a) { return v3(s * a.x, s * a.y, s * a.z); }
inline double dot3(const V3& a, const V3& b) { return ((a.x * b.x) + (a.y * b.y)) + (a.z * b.z); }
inline V3 cross3(const V3& a, const V3& b) {
    return v3((a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x));
}
inline double len3(const V3& a) { return sqrt_d(dot3(a, a)); }
inline V3 norm3(const V3& a, const V3& fallback) {
    const double l = len3(a);
    if (!(l > 1.0e-12)) return fallback;
    const double inv = 1.0 / l;
    return v3(a.x * inv, a.y * inv, a.z * inv);
}

// Row-major 4x4 with the translation in elements 3, 7, 11 (authority space, metres).
struct M4 {
    double m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};
inline M4 m4_from_f(const float f[16]) {
    M4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = static_cast<double>(f[i]);
    return r;
}
inline V3 m4_pos(const M4& a) { return v3(a.m[3], a.m[7], a.m[11]); }
inline V3 m4_col(const M4& a, int c) { return v3(a.m[c], a.m[4 + c], a.m[8 + c]); }
inline M4 m4_mul(const M4& a, const M4& b) {
    M4 r;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) r.m[4 * i + j] = ((a.m[4 * i] * b.m[j]) + (a.m[4 * i + 1] * b.m[4 + j])) +
                                                   ((a.m[4 * i + 2] * b.m[8 + j]) + (a.m[4 * i + 3] * b.m[12 + j]));
    return r;
}
// Rigid inverse (rotation transposed, translation negated).
inline M4 m4_rigid_inv(const M4& a) {
    M4 r;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r.m[4 * i + j] = a.m[4 * j + i];
    for (int i = 0; i < 3; ++i)
        r.m[4 * i + 3] = -(((r.m[4 * i] * a.m[3]) + (r.m[4 * i + 1] * a.m[7])) + (r.m[4 * i + 2] * a.m[11]));
    return r;
}
inline V3 m4_point(const M4& a, const V3& p) {
    return v3(((a.m[0] * p.x) + (a.m[1] * p.y)) + ((a.m[2] * p.z) + a.m[3]),
              ((a.m[4] * p.x) + (a.m[5] * p.y)) + ((a.m[6] * p.z) + a.m[7]),
              ((a.m[8] * p.x) + (a.m[9] * p.y)) + ((a.m[10] * p.z) + a.m[11]));
}
inline V3 m4_dir(const M4& a, const V3& p) {
    return v3(((a.m[0] * p.x) + (a.m[1] * p.y)) + (a.m[2] * p.z), ((a.m[4] * p.x) + (a.m[5] * p.y)) + (a.m[6] * p.z),
              ((a.m[8] * p.x) + (a.m[9] * p.y)) + (a.m[10] * p.z));
}
inline V3 m4_inv_point(const M4& a, const V3& p) { return m4_point(m4_rigid_inv(a), p); }

// Quaternion (w, x, y, z) from the rotation block of a row-major matrix.
struct Quat {
    double w = 1.0, x = 0.0, y = 0.0, z = 0.0;
};
inline Quat quat_from_m4(const M4& a) {
    const double r00 = a.m[0], r01 = a.m[1], r02 = a.m[2];
    const double r10 = a.m[4], r11 = a.m[5], r12 = a.m[6];
    const double r20 = a.m[8], r21 = a.m[9], r22 = a.m[10];
    Quat q;
    const double tr = (r00 + r11) + r22;
    if (tr > 0.0) {
        const double s = 2.0 * sqrt_d(tr + 1.0);
        q.w = 0.25 * s;
        q.x = (r21 - r12) / s;
        q.y = (r02 - r20) / s;
        q.z = (r10 - r01) / s;
    } else if (r00 > r11 && r00 > r22) {
        const double s = 2.0 * sqrt_d(((1.0 + r00) - r11) - r22);
        q.w = (r21 - r12) / s;
        q.x = 0.25 * s;
        q.y = (r01 + r10) / s;
        q.z = (r02 + r20) / s;
    } else if (r11 > r22) {
        const double s = 2.0 * sqrt_d(((1.0 + r11) - r00) - r22);
        q.w = (r02 - r20) / s;
        q.x = (r01 + r10) / s;
        q.y = 0.25 * s;
        q.z = (r12 + r21) / s;
    } else {
        const double s = 2.0 * sqrt_d(((1.0 + r22) - r00) - r11);
        q.w = (r10 - r01) / s;
        q.x = (r02 + r20) / s;
        q.y = (r12 + r21) / s;
        q.z = 0.25 * s;
    }
    const double n = sqrt_d((((q.w * q.w) + (q.x * q.x)) + (q.y * q.y)) + (q.z * q.z));
    if (n > 0.0) {
        const double inv = 1.0 / n;
        q.w *= inv; q.x *= inv; q.y *= inv; q.z *= inv;
    }
    return q;
}

}  // namespace miyura_rig
