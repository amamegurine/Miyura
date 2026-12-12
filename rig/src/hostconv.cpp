// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 宿主约定（矩阵与坐标系）到权威空间的转换实现（接口见 hostconv.h）。
#include "hostconv.h"

#include <algorithm>
#include <cmath>

namespace miyura_rig {

namespace {
bool fail(Error& e, uint32_t code, uint32_t kind = OBJ_CONVENTION) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    return false;
}

uint32_t parse_host_matrix_d(const HostConvention& c, const void* m16, double T[4][4]) {
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) {
            size_t idx = c.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR ? static_cast<size_t>(4 * r + k)
                                                                       : static_cast<size_t>(4 * k + r);
            T[r][k] = read_element(c, m16, idx);
            if (!std::isfinite(T[r][k])) return CODE_BAD_MATRIX;
        }
    const double tol = 1e-6;
    if (std::fabs(T[3][0]) > tol || std::fabs(T[3][1]) > tol || std::fabs(T[3][2]) > tol ||
        std::fabs(T[3][3] - 1.0) > tol)
        return CODE_BAD_MATRIX;
    return CODE_NONE;
}

bool orthonormalize_3x3_d(const double R[3][3], double X[3], double Y[3], double Z[3]) {
    double c0[3] = {R[0][0], R[1][0], R[2][0]};
    double c1[3] = {R[0][1], R[1][1], R[2][1]};
    double c2[3] = {R[0][2], R[1][2], R[2][2]};
    auto dot = [](const double* a, const double* b) { return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]); };
    double n0 = std::sqrt(dot(c0, c0));
    double n1 = std::sqrt(dot(c1, c1));
    double n2 = std::sqrt(dot(c2, c2));
    if (!(n0 > 1e-12) || !(n1 > 1e-12) || !(n2 > 1e-12)) return false;
    for (int r = 0; r < 3; ++r) X[r] = c0[r] / n0;
    double d = dot(c1, X);
    double yp[3];
    for (int r = 0; r < 3; ++r) yp[r] = c1[r] - d * X[r];
    double ny = std::sqrt(dot(yp, yp));
    if (!(ny > 1e-9 * n1)) return false;
    for (int r = 0; r < 3; ++r) Y[r] = yp[r] / ny;
    Z[0] = (X[1] * Y[2]) - (X[2] * Y[1]);
    Z[1] = (X[2] * Y[0]) - (X[0] * Y[2]);
    Z[2] = (X[0] * Y[1]) - (X[1] * Y[0]);
    double s = dot(Z, c2);
    if (!(s > 1e-9 * n2)) return false;
    return true;
}

uint32_t finish_core_matrix_d(const HostConvention& c, const double R_world[3][3], const double t_rel[3], float out[16]) {
    double R[3][3];
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            double v = R_world[c.perm[j]][c.perm[l]];
            R[j][l] = (c.sign[j] * c.sign[l] > 0) ? v : -v;
        }
    double tc[3];
    for (int j = 0; j < 3; ++j) {
        double s = c.sign[j] > 0 ? t_rel[c.perm[j]] : -t_rel[c.perm[j]];
        tc[j] = s * c.unit_scale;
    }

    double X[3], Y[3], Z[3];
    if (c.flags & MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE) {
        for (int r = 0; r < 3; ++r) {
            X[r] = R[r][0];
            Y[r] = R[r][1];
            Z[r] = R[r][2];
        }
    } else {
        if (!orthonormalize_3x3_d(R, X, Y, Z)) return CODE_NON_RIGID;
    }
    for (int r = 0; r < 3; ++r) {
        out[4 * r + 0] = to_f32(X[r]);
        out[4 * r + 1] = to_f32(Y[r]);
        out[4 * r + 2] = to_f32(Z[r]);
        out[4 * r + 3] = to_f32(tc[r]);
        if (!std::isfinite(out[4 * r + 0]) || !std::isfinite(out[4 * r + 1]) ||
            !std::isfinite(out[4 * r + 2]) || !std::isfinite(out[4 * r + 3]))
            return CODE_BAD_MATRIX;
    }
    out[12] = 0.0f;
    out[13] = 0.0f;
    out[14] = 0.0f;
    out[15] = 1.0f;
    return CODE_NONE;
}
}  // namespace

bool make_host_convention(const MiyuraRigHostConvention& in, HostConvention& out, Error& err) {
    if (in.matrix_order > MIYURA_RIG_MATRIX_COLUMN_MAJOR || in.element_type > MIYURA_RIG_ELEMENT_FLOAT64 ||
        in.quat_order > MIYURA_RIG_QUAT_XYZW || in.bone_axis > MIYURA_RIG_AXIS_MINUS_Z ||
        in.output_rotation_ref > MIYURA_RIG_OUTPUT_REL_OWN_REST || (in.flags & ~MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE) != 0)
        return fail(err, CODE_BAD_HOST_CONVENTION);
    if (in.reserved0 != 0) return fail(err, CODE_BAD_HOST_CONVENTION);
    if (!std::isfinite(in.unit_scale) || !(in.unit_scale > 0.0)) return fail(err, CODE_BAD_HOST_CONVENTION);
    for (int k = 0; k < 3; ++k)
        if (!std::isfinite(in.reference_origin[k])) return fail(err, CODE_BAD_HOST_CONVENTION);
    HostConvention c;
    int col_count[3] = {0, 0, 0};
    for (int j = 0; j < 3; ++j) {
        int nz = 0;
        for (int k = 0; k < 3; ++k) {
            double v = in.axis_map[3 * j + k];
            if (v == 0.0) continue;
            if (v != 1.0 && v != -1.0) return fail(err, CODE_BAD_HOST_CONVENTION);
            ++nz;
            c.perm[j] = k;
            c.sign[j] = v > 0 ? 1 : -1;
            ++col_count[k];
        }
        if (nz != 1) return fail(err, CODE_BAD_HOST_CONVENTION);
    }
    for (int k = 0; k < 3; ++k)
        if (col_count[k] != 1) return fail(err, CODE_BAD_HOST_CONVENTION);
    c.matrix_order = in.matrix_order;
    c.element_type = in.element_type;
    c.quat_order = in.quat_order;
    c.bone_axis = in.bone_axis;
    c.output_rotation_ref = in.output_rotation_ref;
    c.flags = in.flags;
    c.unit_scale = in.unit_scale;
    for (int k = 0; k < 3; ++k) c.origin[k] = in.reference_origin[k];
    for (int k = 0; k < 9; ++k) c.axis_map[k] = in.axis_map[k];
    out = c;
    return true;
}

double read_element(const HostConvention& c, const void* base, size_t i) {
    if (c.element_type == MIYURA_RIG_ELEMENT_FLOAT64) return static_cast<const double*>(base)[i];
    return static_cast<double>(static_cast<const float*>(base)[i]);
}

void convert_point_d(const HostConvention& c, const double p[3], double out[3]) {
    double d[3] = {p[0] - c.origin[0], p[1] - c.origin[1], p[2] - c.origin[2]};
    for (int j = 0; j < 3; ++j) {
        double s = c.sign[j] > 0 ? d[c.perm[j]] : -d[c.perm[j]];
        out[j] = s * c.unit_scale;
    }
}

void convert_dir_d(const HostConvention& c, const double v[3], double out[3]) {
    for (int j = 0; j < 3; ++j) out[j] = c.sign[j] > 0 ? v[c.perm[j]] : -v[c.perm[j]];
}

void convert_local_d(const HostConvention& c, const double v[3], double out[3]) {
    for (int j = 0; j < 3; ++j) {
        double s = c.sign[j] > 0 ? v[c.perm[j]] : -v[c.perm[j]];
        out[j] = s * c.unit_scale;
    }
}

uint32_t check_uniform_scale_3x3_d(const double M[3][3], double& s, double R[3][3]) {
    const double c0[3] = {M[0][0], M[1][0], M[2][0]};
    const double c1[3] = {M[0][1], M[1][1], M[2][1]};
    const double c2[3] = {M[0][2], M[1][2], M[2][2]};
    auto dot = [](const double* a, const double* b) { return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]); };
    const double n0 = std::sqrt(dot(c0, c0));
    const double n1 = std::sqrt(dot(c1, c1));
    const double n2 = std::sqrt(dot(c2, c2));
    if (!(n0 > 1e-12) || !(n1 > 1e-12) || !(n2 > 1e-12)) return CODE_NON_RIGID;
    const double x12[3] = {(c1[1] * c2[2]) - (c1[2] * c2[1]), (c1[2] * c2[0]) - (c1[0] * c2[2]),
                           (c1[0] * c2[1]) - (c1[1] * c2[0])};
    const double det = dot(c0, x12);
    if (!(det > 0.0)) return CODE_NON_RIGID;
    const double n_min = std::min(n0, std::min(n1, n2));
    const double n_max = std::max(n0, std::max(n1, n2));
    if ((n_max - n_min) > 1e-3 * n_max) return CODE_NON_UNIFORM_SCALE;
    const double k01 = std::fabs(dot(c0, c1)) / (n0 * n1);
    const double k02 = std::fabs(dot(c0, c2)) / (n0 * n2);
    const double k12 = std::fabs(dot(c1, c2)) / (n1 * n2);
    if (std::max(k01, std::max(k02, k12)) > 1e-2) return CODE_NON_UNIFORM_SCALE;
    const double sv = ((n0 + n1) + n2) / 3.0;
    if (!std::isfinite(sv) || !(sv > 0.0)) return CODE_NON_RIGID;
    double X[3], Y[3], Z[3];
    if (!orthonormalize_3x3_d(M, X, Y, Z)) return CODE_NON_RIGID;
    if (R) {
        for (int r = 0; r < 3; ++r) {
            R[r][0] = X[r];
            R[r][1] = Y[r];
            R[r][2] = Z[r];
        }
    }
    s = sv;
    return CODE_NONE;
}

uint32_t extract_armature_scale_d(const HostConvention& c, const void* m16, double A[4][4], double& s, double R[3][3]) {
    uint32_t code = parse_host_matrix_d(c, m16, A);
    if (code != CODE_NONE) return code;
    double M[3][3];
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k) M[r][k] = A[r][k];
    return check_uniform_scale_3x3_d(M, s, R);
}

uint32_t validate_arm_world_d(const HostConvention& c, const void* arm_world, double A[4][4], double ta_rel[3], double& s_out) {
    uint32_t code = extract_armature_scale_d(c, arm_world, A, s_out, nullptr);
    if (code != CODE_NONE) return code;
    for (int r = 0; r < 3; ++r) ta_rel[r] = A[r][3] - c.origin[r];
    return CODE_NONE;
}

uint32_t convert_matrix_fast(const HostConvention& c, const void* m16, float out[16]) {
    double T[4][4];
    uint32_t code = parse_host_matrix_d(c, m16, T);
    if (code != CODE_NONE) return code;
    double R_world[3][3];
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k) R_world[r][k] = T[r][k];
    double t_rel[3] = {T[0][3] - c.origin[0], T[1][3] - c.origin[1], T[2][3] - c.origin[2]};
    return finish_core_matrix_d(c, R_world, t_rel, out);
}

uint32_t convert_armature_matrix_fast(const HostConvention& c, const double A[4][4], const double ta_rel[3],
                                      const void* bone_arm, float out[16]) {
    double B[4][4];
    uint32_t code = parse_host_matrix_d(c, bone_arm, B);
    if (code != CODE_NONE) return code;
    double R_world[3][3];
    double t_rel[3];
    for (int r = 0; r < 3; ++r) {
        for (int k = 0; k < 3; ++k)
            R_world[r][k] = ((A[r][0] * B[0][k]) + (A[r][1] * B[1][k])) + (A[r][2] * B[2][k]);
        double tb = ((A[r][0] * B[0][3]) + (A[r][1] * B[1][3])) + (A[r][2] * B[2][3]);
        t_rel[r] = ta_rel[r] + tb;
    }
    return finish_core_matrix_d(c, R_world, t_rel, out);
}

bool convert_matrix(const HostConvention& c, const void* m16, float out[16], Error& err) {
    uint32_t code = convert_matrix_fast(c, m16, out);
    if (code != CODE_NONE) return fail(err, code, OBJ_BONE);
    return true;
}

}  // namespace miyura_rig
