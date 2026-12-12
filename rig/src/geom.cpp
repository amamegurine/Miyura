// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 静止姿态几何的实现：按单精度算式复现核心对链的构造（接口见 geom.h）。
#include "geom.h"

#include "math/myr_sfmath.h"

namespace miyura_rig {

Mat terminal_frame(const Mat& M, float L) {
    Mat r = M;
    r.m[3] = M.m[3] + M.m[0] * L;
    r.m[7] = M.m[7] + M.m[4] * L;
    r.m[11] = M.m[11] + M.m[8] * L;
    return r;
}

Mat mat_identity() {
    Mat r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat mat_from(const float m[16]) {
    Mat r;
    for (int i = 0; i < 16; ++i) r.m[i] = m[i];
    return r;
}

Mat mat_mul(const Mat& a, const Mat& b) {
    Mat r;
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            float s = a.m[4 * i + 0] * b.m[0 * 4 + j];
            s = s + a.m[4 * i + 1] * b.m[1 * 4 + j];
            s = s + a.m[4 * i + 2] * b.m[2 * 4 + j];
            s = s + a.m[4 * i + 3] * b.m[3 * 4 + j];
            r.m[4 * i + j] = s;
        }
    return r;
}

Vec3f xform_point(const Mat& M, const Vec3f& p) {
    Vec3f o;
    for (int r = 0; r < 3; ++r) {
        float u = (M.m[4 * r] * p[0]) + (M.m[4 * r + 1] * p[1]);
        u = u + (M.m[4 * r + 2] * p[2]);
        o[r] = u + 1.0f * M.m[4 * r + 3];
    }
    return o;
}

Vec3f inv_point(const Mat& M, const Vec3f& p) {
    float d0 = p[0] - M.m[3], d1 = p[1] - M.m[7], d2 = p[2] - M.m[11];
    Vec3f q;
    q[0] = ((M.m[0] * d0) + (M.m[4] * d1)) + (M.m[8] * d2);
    q[1] = ((M.m[1] * d0) + (M.m[5] * d1)) + (M.m[9] * d2);
    q[2] = ((M.m[2] * d0) + (M.m[6] * d1)) + (M.m[10] * d2);
    return q;
}

Vec3f inv_vector(const Mat& M, const Vec3f& v) {
    Vec3f q;
    q[0] = ((M.m[0] * v[0]) + (M.m[4] * v[1])) + (M.m[8] * v[2]);
    q[1] = ((M.m[1] * v[0]) + (M.m[5] * v[1])) + (M.m[9] * v[2]);
    q[2] = ((M.m[2] * v[0]) + (M.m[6] * v[1])) + (M.m[10] * v[2]);
    return q;
}

Mat mat_rigid_inverse(const Mat& a) {
    Mat r = mat_identity();
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r.m[4 * i + j] = a.m[4 * j + i];
    Vec3f t = {a.m[3], a.m[7], a.m[11]};
    Vec3f o = inv_vector(a, t);
    r.m[3] = -o[0];
    r.m[7] = -o[1];
    r.m[11] = -o[2];
    return r;
}

float len2(const Vec3f& v) { return ((v[0] * v[0]) + (v[1] * v[1])) + (v[2] * v[2]); }
float len_f(const Vec3f& v) { return miyura::sqrt_f32(len2(v)); }

void aim_angles_zy(const Vec3f& v, float& theta0, float& theta1) {
    theta1 = miyura::atan2_f32(v[1], v[0]);
    theta0 = miyura::atan2_f32(-v[2], miyura::sqrt_f32((v[0] * v[0]) + (v[1] * v[1])));
}

float rest_bend_angle(const Vec3f& v) {
    const float perp = miyura::sqrt_f32((v[1] * v[1]) + (v[2] * v[2]));
    return miyura::atan2_f32(perp, v[0]);
}

namespace {

void rot_z_right(Mat& M, float c, float s) {
    for (int r = 0; r < 3; ++r) {
        float a = M.m[4 * r + 0], b = M.m[4 * r + 1];
        M.m[4 * r + 0] = (a * c) + (b * s);
        M.m[4 * r + 1] = (b * c) - (a * s);
    }
}
void rot_y_right(Mat& M, float c, float s) {
    for (int r = 0; r < 3; ++r) {
        float a = M.m[4 * r + 0], b = M.m[4 * r + 2];
        M.m[4 * r + 0] = (a * c) - (b * s);
        M.m[4 * r + 2] = (a * s) + (b * c);
    }
}
void rot_x_right(Mat& M, float c, float s) {
    for (int r = 0; r < 3; ++r) {
        float a = M.m[4 * r + 1], b = M.m[4 * r + 2];
        M.m[4 * r + 1] = (a * c) + (b * s);
        M.m[4 * r + 2] = (b * c) - (a * s);
    }
}

Mat build_root_basis(const Mat& Mp, const Vec3f& t, float px, float py, float pz) {
    Mat M = Mp;
    Vec3f p0 = xform_point(Mp, t);
    M.m[3] = p0[0];
    M.m[7] = p0[1];
    M.m[11] = p0[2];
    M.m[12] = M.m[13] = M.m[14] = 0.0f;
    M.m[15] = 1.0f;
    rot_z_right(M, miyura::cos_f32(pz), miyura::sin_f32(pz));
    rot_y_right(M, miyura::cos_f32(py), miyura::sin_f32(py));
    rot_x_right(M, miyura::cos_f32(px), miyura::sin_f32(px));
    return M;
}

}  // namespace

void compute_chain_rest(const Mat& Mp, const std::vector<Vec3f>& P, ChainRest& out, const Vec3f* roll_dir) {
    const size_t N = P.size();
    out = ChainRest();
    out.L.assign(N, 0.0f);
    out.r_rest.assign(N, Vec3f{0, 0, 0});
    out.q_local.assign(N, Vec3f{0, 0, 0});
    out.theta0.assign(N, 0.0f);
    out.theta1.assign(N, 0.0f);
    out.frames.assign(N, mat_identity());

    out.t_local = inv_point(Mp, P[0]);
    Vec3f d0 = {P[1][0] - P[0][0], P[1][1] - P[0][1], P[1][2] - P[0][2]};
    Vec3f dl = inv_vector(Mp, d0);
    float a0, a1;
    aim_angles_zy(dl, a0, a1);
    out.base_rot = {0.0f, a0, a1};
    float roll = 0.0f;
    Mat M = build_root_basis(Mp, out.t_local, 0.0f, a0, a1);
    if (roll_dir) {
        const Vec3f& R = *roll_dir;
        const float ry = ((M.m[1] * R[0]) + (M.m[5] * R[1])) + (M.m[9] * R[2]);
        const float rz = ((M.m[2] * R[0]) + (M.m[6] * R[1])) + (M.m[10] * R[2]);
        if ((ry * ry) + (rz * rz) > 1.0e-8f) {
            roll = miyura::atan2_f32(rz, ry);  // rot_x_right：新 Y = cos * Y + sin * Z
            out.base_rot = {roll, a0, a1};
            M = build_root_basis(Mp, out.t_local, roll, a0, a1);
        }
    }
    for (size_t i = 1; i < N; ++i) {
        out.q_local[i] = inv_point(Mp, P[i]);
        Vec3f v = inv_point(M, P[i]);
        float t0, t1;
        aim_angles_zy(v, t0, t1);
        out.theta0[i] = t0;
        out.theta1[i] = t1;
        out.r_rest[i] = v;
        Mat seg = M;
        rot_z_right(seg, miyura::cos_f32(t1), miyura::sin_f32(t1));
        rot_y_right(seg, miyura::cos_f32(t0), miyura::sin_f32(t0));
        out.frames[i - 1] = seg;
        Vec3f d = {P[i][0] - P[i - 1][0], P[i][1] - P[i - 1][1], P[i][2] - P[i - 1][2]};
        float L = len_f(d);
        out.L[i] = L;
        Mat next = seg;  // 沿局部 +X 右平移
        for (int r = 0; r < 3; ++r) next.m[4 * r + 3] = seg.m[4 * r + 3] + (seg.m[4 * r] * L);
        M = next;
    }
    out.frames[N - 1] = M;
}

}  // namespace miyura_rig
