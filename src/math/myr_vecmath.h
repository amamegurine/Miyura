// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// S3 第 2 节与规格：向量与矩阵基本算子。
// 每个算子严格按规格写出的括号结合顺序逐步求值：
// 每一步都是单次 binary32 运算，结果立即落入单精度变量，不重排、不合并。
#pragma once

#include "myr_constants.h"
#include "myr_sfmath.h"

namespace miyura {

struct V3 {
    float x, y, z;
};

// 行主序 4x4：m[4r + k] 为第 r 行第 k 列；平移在 m[3], m[7], m[11]（S3 第 2 节）
struct M4 {
    float m[16];
};

inline V3 v3(float x, float y, float z) { return V3{x, y, z}; }
inline V3 v3_zero() { return V3{0.0f, 0.0f, 0.0f}; }  // (+0, +0, +0)

inline M4 m4_identity() {
    M4 r{};
    r.m[0] = 1.0f; r.m[5] = 1.0f; r.m[10] = 1.0f; r.m[15] = 1.0f;
    return r;
}

// ---- 逐分量运算（各分量各自一次舍入） ----
inline V3 add(V3 a, V3 b) { return V3{a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 sub(V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 neg(V3 a) { return V3{-a.x, -a.y, -a.z}; }
// (v · s)：向量乘标量。IEEE 754 单次乘法满足精确交换律（总说明），s·v 与 v·s 逐位相同。
inline V3 mul(V3 v, float s) { return V3{v.x * s, v.y * s, v.z * s}; }
inline V3 mul(float s, V3 v) { return V3{s * v.x, s * v.y, s * v.z}; }
// a ⊙ b（S3 第 2 节逐分量乘积）
inline V3 hadamard(V3 a, V3 b) { return V3{a.x * b.x, a.y * b.y, a.z * b.z}; }

// len2(v) = ((vx·vx) + (vy·vy)) + (vz·vz)
inline float len2(V3 v) {
    float xx = v.x * v.x;
    float yy = v.y * v.y;
    float zz = v.z * v.z;
    float s = xx + yy;
    return s + zz;
}

// dot(u, v) = ((ux·vx) + (uy·vy)) + (uz·vz)
inline float dot(V3 u, V3 v) {
    float xx = u.x * v.x;
    float yy = u.y * v.y;
    float zz = u.z * v.z;
    float s = xx + yy;
    return s + zz;
}

// a × b = ((ay·bz) − (az·by), (az·bx) − (ax·bz), (ax·by) − (ay·bx))
inline V3 cross(V3 a, V3 b) {
    float c0a = a.y * b.z, c0b = a.z * b.y;
    float c1a = a.z * b.x, c1b = a.x * b.z;
    float c2a = a.x * b.y, c2b = a.y * b.x;
    return V3{c0a - c0b, c1a - c1b, c2a - c2b};
}

// 非数安全钳制（S3 第 2 节）
inline float clamp(float x, float lo, float hi) {
    if (!(x >= lo)) return lo;
    if (!(x <= hi)) return hi;
    return x;
}

// min：规格未定义 (+0, -0) 语义。临时处置：相等时返回第一个参数。
inline float min_f(float a, float b) { return (b < a) ? b : a; }

// ---- 点变换 / 方向变换 ----
// u_r = (((m[4r]·x) + (m[4r+1]·y)) + (m[4r+2]·z)) + (w·m[4r+3])
// w = 0 时末项照字面计算（临时处置）。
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

// ---- 正交转置逆映射 ----
// q_k = ((m[k]·dx + m[4+k]·dy) + m[8+k]·dz)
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

// ---- 最大距离限幅 limit(p, c, R) ----
inline V3 limit(V3 p, V3 c, float R) {
    V3 d = sub(p, c);
    float q = len2(d);
    float RR = R * R;
    if (q <= RR) return p;
    float s = R / sqrt_f32(q);
    return add(c, mul(s, d));
}

// ---- 右平移与缩放 ----
// 沿局部 +X 右平移 d：m'[4r+3] = m[4r+3] + (m[4r]·d)
inline M4 translate_x(const M4& M, float d) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        float t = M.m[4 * row] * d;
        r.m[4 * row + 3] = M.m[4 * row + 3] + t;
    }
    return r;
}
// scale(M, s)：前三行的第 0、1、2 列分别乘 sx、sy、sz
inline M4 scale_mat(const M4& M, V3 s) {
    M4 r = M;
    for (int row = 0; row < 3; ++row) {
        r.m[4 * row + 0] = M.m[4 * row + 0] * s.x;
        r.m[4 * row + 1] = M.m[4 * row + 1] * s.y;
        r.m[4 * row + 2] = M.m[4 * row + 2] * s.z;
    }
    return r;
}

// ---- 单轴右乘算子（平移列不变，底行置 (0,0,0,1)） ----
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

// ---- 统一根基矩阵构造 build_root_basis ----
// M_base：左上 3x3 复制自 M_parent，平移列 = transform(M_parent, t_scaled, 1)，底行 (0,0,0,1)；
// 随后内旋 Z → Y → X 依次右乘。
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

}  // namespace miyura
