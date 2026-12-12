// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// S3 第 2 节、基本算子测试。选用对结合顺序敏感的输入：
// 按规格顺序与其它顺序会得到不同的单精度结果，从而锁定实现的求值顺序。
#include "math/myr_vecmath.h"
#include "tfw.h"

using namespace miyura;

static const float E24 = 0x1p-24f;  // 1 + 2^-24 在就近取偶下舍回 1

// len2 = ((x·x) + (y·y)) + (z·z)：x² = 1、y² = z² = 2^-24
// 规格顺序：(1 + 2^-24) + 2^-24 = 1；若先加后两项则得 1 + 2^-23
TEST(len2_left_assoc) {
    V3 v{1.0f, 0x1p-12f, 0x1p-12f};
    CHECK_BITS(len2(v), 1.0f);
    V3 w{0x1p-12f, 0x1p-12f, 1.0f};  // (2^-24 + 2^-24) + 1 = 1 + 2^-23
    CHECK_BITS(len2(w), 1.0f + 0x1p-23f);
}

TEST(dot_left_assoc) {
    V3 a{1.0f, E24, E24}, b{1.0f, 1.0f, 1.0f};
    CHECK_BITS(dot(a, b), 1.0f);
    V3 c{E24, E24, 1.0f};
    CHECK_BITS(dot(c, b), 1.0f + 0x1p-23f);
}

TEST(cross_components) {
    V3 x{1, 0, 0}, y{0, 1, 0};
    V3 z = cross(x, y);
    CHECK_BITS(z.x, 0.0f); CHECK_BITS(z.y, 0.0f); CHECK_BITS(z.z, 1.0f);
    V3 a{2, 3, 4}, b{5, 6, 7};
    V3 r = cross(a, b);  // (3·7 − 4·6, 4·5 − 2·7, 2·6 − 3·5) = (−3, 6, −3)
    CHECK_BITS(r.x, -3.0f); CHECK_BITS(r.y, 6.0f); CHECK_BITS(r.z, -3.0f);
}

TEST(clamp_nan_safe) {
    float nan = tfw::ffrom(0x7fc00000u);
    CHECK_BITS(clamp(nan, -1.0f, 2.0f), -1.0f);
    CHECK_BITS(clamp(-5.0f, -1.0f, 2.0f), -1.0f);
    CHECK_BITS(clamp(5.0f, -1.0f, 2.0f), 2.0f);
    CHECK_BITS(clamp(0.5f, -1.0f, 2.0f), 0.5f);
}

// u_r = (((m0·x) + (m1·y)) + (m2·z)) + (w·m3)
TEST(transform_row_order) {
    M4 M = m4_identity();
    M.m[0] = 1.0f; M.m[1] = 1.0f; M.m[2] = 1.0f; M.m[3] = 0.0f;
    V3 v{1.0f, E24, E24};
    V3 r = transform_point(M, v);
    CHECK_BITS(r.x, 1.0f);  // ((1 + 2^-24) + 2^-24) + 0 = 1
    M.m[3] = 3.0f;
    r = transform_point(M, V3{1, 2, 3});
    CHECK_BITS(r.x, 9.0f);
    r = transform_dir(M, V3{1, 2, 3});
    CHECK_BITS(r.x, 6.0f);
}

// 临时处置：w = 0 时末项 0·m 照算，(-0) + (+0) = +0
TEST(transform_dir_zero_sign_literal) {
    M4 M = m4_identity();
    M.m[0] = -1.0f; M.m[1] = -1.0f; M.m[2] = -1.0f; M.m[3] = 5.0f;
    V3 r = transform_dir(M, V3{0.0f, 0.0f, 0.0f});
    CHECK_BITS(r.x, 0.0f);   // 前三项和为 -0，末项 0·5 = +0，(-0) + (+0) = +0（省略末项则为 -0）
    M.m[3] = -5.0f;
    r = transform_dir(M, V3{0.0f, 0.0f, 0.0f});
    CHECK_BITS(r.x, -0.0f);  // 末项 0·(-5) = -0，(-0) + (-0) = -0
}

// q_k = ((m_k·dx + m_{4+k}·dy) + m_{8+k}·dz)，d = p − t
TEST(inverse_point_and_vector) {
    M4 M = m4_identity();
    M.m[3] = 1.0f; M.m[7] = 2.0f; M.m[11] = 3.0f;
    V3 q = inverse_point(M, V3{2.0f, 4.0f, 6.0f});
    CHECK_BITS(q.x, 1.0f); CHECK_BITS(q.y, 2.0f); CHECK_BITS(q.z, 3.0f);
    V3 w = inverse_vector(M, V3{2.0f, 4.0f, 6.0f});
    CHECK_BITS(w.x, 2.0f); CHECK_BITS(w.y, 4.0f); CHECK_BITS(w.z, 6.0f);
    // 列向量求和顺序：m0 = m4 = m8 = 1 时 ((dx + dy) + dz)
    M4 A{};
    A.m[0] = 1.0f; A.m[4] = 1.0f; A.m[8] = 1.0f; A.m[15] = 1.0f;
    V3 s = inverse_vector(A, V3{1.0f, E24, E24});
    CHECK_BITS(s.x, 1.0f);
    // 旋转矩阵的逆映射回到原点
    M4 R = rot_z_right(m4_identity(), cos_f32(0.5f), sin_f32(0.5f));
    V3 p{0.3f, -0.7f, 0.25f};
    V3 back = inverse_vector(R, transform_dir(R, p));
    CHECK(back.x > 0.2999f && back.x < 0.3001f);
    CHECK(back.y > -0.7001f && back.y < -0.6999f);
}

// limit
TEST(limit_inside_and_outside) {
    V3 c{0, 0, 0};
    V3 p{0.5f, 0, 0};
    V3 r = limit(p, c, 1.0f);
    CHECK_BITS(r.x, 0.5f);
    r = limit(V3{3.0f, 4.0f, 0.0f}, c, 1.0f);  // s = 1/5 = 0.2f；c + s·d
    float s = 1.0f / 5.0f;
    CHECK_BITS(r.x, 0.0f + s * 3.0f);
    CHECK_BITS(r.y, 0.0f + s * 4.0f);
    r = limit(V3{2.0f, 0, 0}, c, 2.0f);  // q == R·R：原样返回
    CHECK_BITS(r.x, 2.0f);
}

TEST(translate_and_scale) {
    M4 M = m4_identity();
    M.m[3] = 1.0f;
    M4 T = translate_x(M, 2.5f);
    CHECK_BITS(T.m[3], 3.5f);
    CHECK_BITS(T.m[7], 0.0f);
    M4 S = scale_mat(M, V3{2.0f, 3.0f, 4.0f});
    CHECK_BITS(S.m[0], 2.0f); CHECK_BITS(S.m[5], 3.0f); CHECK_BITS(S.m[10], 4.0f);
    CHECK_BITS(S.m[3], 1.0f);
}

// 单位阵右乘的列向量
TEST(c3_8_rotation_columns) {
    float c = cos_f32(0.5f), s = sin_f32(0.5f);
    M4 Z = rot_z_right(m4_identity(), c, s);
    CHECK_BITS(Z.m[0], c); CHECK_BITS(Z.m[4], s); CHECK_BITS(Z.m[8], 0.0f);   // 列 0 (c, s, 0)
    CHECK_BITS(Z.m[1], -s); CHECK_BITS(Z.m[5], c); CHECK_BITS(Z.m[9], 0.0f);  // 列 1 (−s, c, 0)
    M4 Y = rot_y_right(m4_identity(), c, s);
    CHECK_BITS(Y.m[0], c); CHECK_BITS(Y.m[4], 0.0f); CHECK_BITS(Y.m[8], -s);  // 列 0 (c, 0, −s)
    CHECK_BITS(Y.m[2], s); CHECK_BITS(Y.m[6], 0.0f); CHECK_BITS(Y.m[10], c);  // 列 2 (s, 0, c)
    M4 X = rot_x_right(m4_identity(), c, s);
    CHECK_BITS(X.m[1], 0.0f); CHECK_BITS(X.m[5], c); CHECK_BITS(X.m[9], s);   // 列 1 (0, c, s)
    CHECK_BITS(X.m[2], 0.0f); CHECK_BITS(X.m[6], -s); CHECK_BITS(X.m[10], c); // 列 2 (0, −s, c)
    CHECK_BITS(Z.m[15], 1.0f); CHECK_BITS(Z.m[12], 0.0f);
}

// 零角度时根基矩阵 = 父矩阵左上 3x3 + 平移 transform(Mp, t, 1)
TEST(build_root_basis_zero_angles) {
    M4 P = rot_z_right(m4_identity(), cos_f32(0.3f), sin_f32(0.3f));
    P.m[3] = 1.0f; P.m[7] = 2.0f; P.m[11] = 3.0f;
    V3 t{0.5f, 0.0f, 0.0f};
    M4 B = build_root_basis(P, t, V3{0, 0, 0});
    V3 p0 = transform_point(P, t);
    CHECK_BITS(B.m[3], p0.x); CHECK_BITS(B.m[7], p0.y); CHECK_BITS(B.m[11], p0.z);
    for (int i : {0, 1, 2, 4, 5, 6, 8, 9, 10}) CHECK_BITS(B.m[i], P.m[i]);
    // 非零角度：Z → Y → X 顺序与手工链式调用逐位相同
    V3 phi{0.1f, 0.2f, 0.3f};
    M4 B2 = build_root_basis(P, t, phi);
    M4 base = P;
    base.m[3] = p0.x; base.m[7] = p0.y; base.m[11] = p0.z;
    M4 H = rot_x_right(rot_y_right(rot_z_right(base, cos_f32(0.3f), sin_f32(0.3f)), cos_f32(0.2f), sin_f32(0.2f)),
                       cos_f32(0.1f), sin_f32(0.1f));
    for (int i = 0; i < 16; ++i) CHECK_BITS(B2.m[i], H.m[i]);
}

TEST(min_first_on_tie) {
    // 经 volatile 传参，检查的是运行时求值（核心里的调用都是运行时值）。
    // MSVC 14.39 在 /std:c++17 下会把两个字面量 +0/-0 的比较选择在编译期折叠成 -0，
    // 这与运行时生成的 minss 结果不同；运行时路径已单独验证正确。
    volatile float pz = 0.0f, nz = -0.0f;
    CHECK_BITS(min_f(pz, nz), 0.0f);  // 临时处置
    CHECK_BITS(min_f(nz, pz), -0.0f);
    CHECK_BITS(min_f(2.0f, 1.0f), 1.0f);
    CHECK_BITS(min_f(1.0f, 2.0f), 1.0f);
}

TFW_MAIN()
