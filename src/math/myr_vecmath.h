// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

#include "myr_constants.h"
#include "myr_sfmath.h"

namespace miyura {

struct V3 {
    float x, y, z;
};

// Row-major 4x4: m[4*r + c] is row r, col c; translation in m[3], m[7], m[11].
struct M4 {
    float m[16];
};

inline uint32_t f32_to_bits(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
inline float bits_to_f32(uint32_t u) {
    float f;
    std::memcpy(&f, &u, 4);
    return f;
}
inline bool is_finite_f32(float f) {
    return (f32_to_bits(f) & 0x7f800000u) != 0x7f800000u;
}
inline bool is_finite_f64(double d) {
    uint64_t u;
    std::memcpy(&u, &d, 8);
    return (u & 0x7ff0000000000000ULL) != 0x7ff0000000000000ULL;
}
inline float abs_f32(float f) {
    return bits_to_f32(f32_to_bits(f) & 0x7fffffffu);
}
inline float norm_zero_f32(float f) {
    return (f == 0.0f) ? 0.0f : f;
}

inline V3 v3(float x, float y, float z) { return V3{x, y, z}; }
inline V3 v3_zero() { return V3{0.0f, 0.0f, 0.0f}; }

inline M4 m4_identity() {
    M4 r{};
    r.m[0] = 1.0f;
    r.m[5] = 1.0f;
    r.m[10] = 1.0f;
    r.m[15] = 1.0f;
    return r;
}

// Component-wise operations (single IEEE 754 rounding per component)
inline V3 add(V3 a, V3 b) { return V3{a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 sub(V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 neg(V3 a) { return V3{-a.x, -a.y, -a.z}; }
inline V3 mul(V3 v, float s) { return V3{v.x * s, v.y * s, v.z * s}; }
inline V3 mul(float s, V3 v) { return V3{s * v.x, s * v.y, s * v.z}; }
inline V3 hadamard(V3 a, V3 b) { return V3{a.x * b.x, a.y * b.y, a.z * b.z}; }

inline float len2(V3 v) {
    float xx = v.x * v.x;
    float yy = v.y * v.y;
    float zz = v.z * v.z;
    float s = xx + yy;
    return s + zz;
}

inline float dot(V3 u, V3 v) {
    float xx = u.x * v.x;
    float yy = u.y * v.y;
    float zz = u.z * v.z;
    float s = xx + yy;
    return s + zz;
}

inline V3 cross(V3 a, V3 b) {
    float c0a = a.y * b.z, c0b = a.z * b.y;
    float c1a = a.z * b.x, c1b = a.x * b.z;
    float c2a = a.x * b.y, c2b = a.y * b.x;
    return V3{c0a - c0b, c1a - c1b, c2a - c2b};
}

inline float clamp(float x, float lo, float hi) {
    if (!(x >= lo)) return lo;
    if (!(x <= hi)) return hi;
    return x;
}

inline float min_f(float a, float b) { return (b < a) ? b : a; }
inline float max_f(float a, float b) { return (b > a) ? b : a; }

inline V3 clip_len(V3 y, float max_len) {
    float q = len2(y);
    float mm = max_len * max_len;
    if (q > mm) {
        float l = sqrt_f32(q);
        if (l > k::TAU_MIN) return mul(max_len / l, y);
    }
    return y;
}

inline V3 normalize_or(V3 v, V3 fallback) {
    float q = len2(v);
    if (q > (k::TAU_MIN * k::TAU_MIN)) {
        float l = sqrt_f32(q);
        if (l > k::TAU_MIN) return mul(1.0f / l, v);
    }
    return fallback;
}

// Point / direction transform
inline float transform_row(const M4& M, int r, V3 v, float w) {
    float px = M.m[4 * r + 0] * v.x;
    float py = M.m[4 * r + 1] * v.y;
    float pz = M.m[4 * r + 2] * v.z;
    float pw = w * M.m[4 * r + 3];
    float s = px + py;
    s = s + pz;
    return s + pw;
}
inline V3 transform(const M4& M, V3 v, float w) {
    return V3{transform_row(M, 0, v, w), transform_row(M, 1, v, w), transform_row(M, 2, v, w)};
}
inline V3 transform_point(const M4& M, V3 v) { return transform(M, v, 1.0f); }
inline V3 transform_dir(const M4& M, V3 v) { return transform(M, v, 0.0f); }
inline V3 translation(const M4& M) { return V3{M.m[3], M.m[7], M.m[11]}; }

// Orthonormal transpose inverse mapping
inline V3 inverse_vector(const M4& M, V3 d) {
    V3 q;
    float a, b, c, s;
    a = M.m[0] * d.x; b = M.m[4] * d.y; c = M.m[8] * d.z;
    s = a + b; q.x = s + c;
    a = M.m[1] * d.x; b = M.m[5] * d.y; c = M.m[9] * d.z;
    s = a + b; q.y = s + c;
    a = M.m[2] * d.x; b = M.m[6] * d.y; c = M.m[10] * d.z;
    s = a + b; q.z = s + c;
    return q;
}
inline V3 inverse_point(const M4& M, V3 p) {
    V3 d = V3{p.x - M.m[3], p.y - M.m[7], p.z - M.m[11]};
    return inverse_vector(M, d);
}

// Maximum distance clamp limit(p, c, R)
inline V3 limit(V3 p, V3 c, float R) {
    V3 d = sub(p, c);
    float q = len2(d);
    float RR = R * R;
    if (q <= RR) return p;
    float s = R / sqrt_f32(q);
    return add(c, mul(s, d));
}

// Orthonormalize upper-left 3x3 of M via deterministic Gram-Schmidt, preserving translation
inline M4 orthonormalize_m4(const M4& M) {
    V3 c0 = normalize_or(V3{M.m[0], M.m[4], M.m[8]}, V3{1.0f, 0.0f, 0.0f});
    V3 r1 = V3{M.m[1], M.m[5], M.m[9]};
    V3 c1 = normalize_or(sub(r1, mul(dot(c0, r1), c0)),
                         (abs_f32(c0.x) < 0.9f) ? normalize_or(cross(V3{1.0f, 0.0f, 0.0f}, c0), V3{0.0f, 1.0f, 0.0f})
                                                : normalize_or(cross(V3{0.0f, 1.0f, 0.0f}, c0), V3{0.0f, 0.0f, 1.0f}));
    V3 c2 = normalize_or(cross(c0, c1), V3{0.0f, 0.0f, 1.0f});
    M4 out{};
    out.m[0] = c0.x; out.m[1] = c1.x; out.m[2] = c2.x;  out.m[3] = M.m[3];
    out.m[4] = c0.y; out.m[5] = c1.y; out.m[6] = c2.y;  out.m[7] = M.m[7];
    out.m[8] = c0.z; out.m[9] = c1.z; out.m[10] = c2.z; out.m[11] = M.m[11];
    out.m[12] = 0.0f; out.m[13] = 0.0f; out.m[14] = 0.0f; out.m[15] = 1.0f;
    return out;
}

// Multiply upper 3x3 of A and B (B translation ignored; result translation = A translation)
inline M4 mul_rot_right(const M4& A, const M4& R) {
    M4 out{};
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            float p0 = A.m[4 * r + 0] * R.m[0 * 4 + c];
            float p1 = A.m[4 * r + 1] * R.m[1 * 4 + c];
            float p2 = A.m[4 * r + 2] * R.m[2 * 4 + c];
            float s = p0 + p1;
            out.m[4 * r + c] = s + p2;
        }
        out.m[4 * r + 3] = A.m[4 * r + 3];
    }
    out.m[12] = 0.0f; out.m[13] = 0.0f; out.m[14] = 0.0f; out.m[15] = 1.0f;
    return out;
}

// Minimal-arc right-handed rotation matrix mapping unit vector a -> unit vector b (zero trig, zero FMA)
inline M4 rot_from_to(V3 a, V3 b) {
    float c = dot(a, b);
    if (c > 0.9999999f) return m4_identity();
    if (c < -0.999999f) {
        V3 ref = (abs_f32(a.x) < 0.9f) ? V3{1.0f, 0.0f, 0.0f} : V3{0.0f, 1.0f, 0.0f};
        V3 u = normalize_or(cross(a, ref), V3{0.0f, 0.0f, 1.0f});
        M4 R = m4_identity();
        R.m[0] = (2.0f * (u.x * u.x)) - 1.0f;
        R.m[1] = 2.0f * (u.x * u.y);
        R.m[2] = 2.0f * (u.x * u.z);
        R.m[4] = 2.0f * (u.y * u.x);
        R.m[5] = (2.0f * (u.y * u.y)) - 1.0f;
        R.m[6] = 2.0f * (u.y * u.z);
        R.m[8] = 2.0f * (u.z * u.x);
        R.m[9] = 2.0f * (u.z * u.y);
        R.m[10] = (2.0f * (u.z * u.z)) - 1.0f;
        return R;
    }
    V3 v = cross(a, b);
    float inv = 1.0f / (1.0f + c);
    float vx2 = v.x * v.x, vy2 = v.y * v.y, vz2 = v.z * v.z;
    float vxy = v.x * v.y, vxz = v.x * v.z, vyz = v.y * v.z;
    M4 R = m4_identity();
    // R = I + [v]_x + [v]_x^2 * inv
    R.m[0] = 1.0f + ((-(vy2 + vz2)) * inv);
    R.m[1] = (-v.z) + (vxy * inv);
    R.m[2] = v.y + (vxz * inv);
    R.m[4] = v.z + (vxy * inv);
    R.m[5] = 1.0f + ((-(vx2 + vz2)) * inv);
    R.m[6] = (-v.x) + (vyz * inv);
    R.m[8] = (-v.y) + (vxz * inv);
    R.m[9] = v.x + (vyz * inv);
    R.m[10] = 1.0f + ((-(vx2 + vy2)) * inv);
    return R;
}

// Right translation along local +X
inline M4 translate_x(const M4& M, float d) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        float t = M.m[4 * row] * d;
        r.m[4 * row + 3] = M.m[4 * row + 3] + t;
    }
    return r;
}

inline M4 scale_mat(const M4& M, V3 s) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        r.m[4 * row + 0] = M.m[4 * row + 0] * s.x;
        r.m[4 * row + 1] = M.m[4 * row + 1] * s.y;
        r.m[4 * row + 2] = M.m[4 * row + 2] * s.z;
    }
    return r;
}

// Single-axis right rotations
inline M4 rot_z_right(const M4& M, float c, float s) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        float m0 = M.m[4 * row + 0], m1 = M.m[4 * row + 1];
        float a = m0 * c, b = m1 * s;
        r.m[4 * row + 0] = a + b;
        float e = m1 * c, f = m0 * s;
        r.m[4 * row + 1] = e - f;
    }
    r.m[12] = 0.0f; r.m[13] = 0.0f; r.m[14] = 0.0f; r.m[15] = 1.0f;
    return r;
}
inline M4 rot_y_right(const M4& M, float c, float s) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        float m0 = M.m[4 * row + 0], m2 = M.m[4 * row + 2];
        float a = m0 * c, b = m2 * s;
        r.m[4 * row + 0] = a - b;
        float e = m0 * s, f = m2 * c;
        r.m[4 * row + 2] = e + f;
    }
    r.m[12] = 0.0f; r.m[13] = 0.0f; r.m[14] = 0.0f; r.m[15] = 1.0f;
    return r;
}
inline M4 rot_x_right(const M4& M, float c, float s) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        float m1 = M.m[4 * row + 1], m2 = M.m[4 * row + 2];
        float a = m1 * c, b = m2 * s;
        r.m[4 * row + 1] = a + b;
        float e = m2 * c, f = m1 * s;
        r.m[4 * row + 2] = e - f;
    }
    r.m[12] = 0.0f; r.m[13] = 0.0f; r.m[14] = 0.0f; r.m[15] = 1.0f;
    return r;
}

inline M4 build_root_basis(const M4& Mp, V3 t_scaled, V3 phi) {
    M4 base = Mp;
    V3 p0 = transform_point(Mp, t_scaled);
    base.m[3] = p0.x; base.m[7] = p0.y; base.m[11] = p0.z;
    base.m[12] = 0.0f; base.m[13] = 0.0f; base.m[14] = 0.0f; base.m[15] = 1.0f;
    M4 r = rot_z_right(base, cos_f32(phi.z), sin_f32(phi.z));
    r = rot_y_right(r, cos_f32(phi.y), sin_f32(phi.y));
    r = rot_x_right(r, cos_f32(phi.x), sin_f32(phi.x));
    return r;
}

// Construct orthonormal local basis (ex, ey, ez) with ey = unit_y
inline void make_orthonormal_basis_y(V3 unit_y, V3* ex_out, V3* ez_out) {
    V3 ref = (abs_f32(unit_y.x) < 0.9f) ? V3{1.0f, 0.0f, 0.0f} : V3{0.0f, 0.0f, 1.0f};
    V3 ez = normalize_or(cross(ref, unit_y), V3{0.0f, 0.0f, 1.0f});
    V3 ex = normalize_or(cross(unit_y, ez), V3{1.0f, 0.0f, 0.0f});
    *ex_out = ex;
    *ez_out = ez;
}

}  // namespace miyura
