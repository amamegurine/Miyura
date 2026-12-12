// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 物理刚体拓扑（PMX 模式）的链发现与世界变换换算。无全局可变状态。
#include "physics_rig.h"

#include <algorithm>
#include <cmath>

namespace miyura_rig {

namespace {

double dot3(const double a[3], const double b[3]) { return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]); }

bool parse_double_matrix(const HostConvention& c, const double m[16], double T[4][4]) {
    for (int r = 0; r < 4; ++r) {
        for (int k = 0; k < 4; ++k) {
            const size_t idx = c.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR ? static_cast<size_t>(4 * r + k)
                                                                             : static_cast<size_t>(4 * k + r);
            T[r][k] = m[idx];
            if (!std::isfinite(T[r][k])) return false;
        }
    }
    const double tol = 1e-6;
    if (std::fabs(T[3][0]) > tol || std::fabs(T[3][1]) > tol || std::fabs(T[3][2]) > tol ||
        std::fabs(T[3][3] - 1.0) > tol)
        return false;
    return true;
}

bool orthonormalize_3x3_d(const double R[3][3], double X[3], double Y[3], double Z[3]) {
    const double c0[3] = {R[0][0], R[1][0], R[2][0]};
    const double c1[3] = {R[0][1], R[1][1], R[2][1]};
    const double c2[3] = {R[0][2], R[1][2], R[2][2]};
    const double n0 = std::sqrt(dot3(c0, c0));
    const double n1 = std::sqrt(dot3(c1, c1));
    const double n2 = std::sqrt(dot3(c2, c2));
    if (!(n0 > 1e-12) || !(n1 > 1e-12) || !(n2 > 1e-12)) return false;
    for (int r = 0; r < 3; ++r) X[r] = c0[r] / n0;
    const double d = dot3(c1, X);
    double yp[3];
    for (int r = 0; r < 3; ++r) yp[r] = c1[r] - d * X[r];
    const double ny = std::sqrt(dot3(yp, yp));
    if (!(ny > 1e-9 * n1)) return false;
    for (int r = 0; r < 3; ++r) Y[r] = yp[r] / ny;
    Z[0] = (X[1] * Y[2]) - (X[2] * Y[1]);
    Z[1] = (X[2] * Y[0]) - (X[0] * Y[2]);
    Z[2] = (X[0] * Y[1]) - (X[1] * Y[0]);
    const double s = dot3(Z, c2);
    if (!(s > 1e-9 * n2)) return false;
    return true;
}

bool normalize3(double v[3]) {
    const double l = std::sqrt(dot3(v, v));
    if (!(l > 1e-12)) return false;
    for (int k = 0; k < 3; ++k) v[k] /= l;
    return true;
}

}  // namespace

uint32_t world_frame_to_bone_local(const HostConvention& conv, const float rest[16], const double world_matrix[16],
                                   const double ref_bone_world[16], double c[3], double a[3][3], const double* arm_rest) {
    double To[4][4];
    if (!parse_double_matrix(conv, world_matrix, To)) return CODE_BAD_MATRIX;
    const double t_o[3] = {To[0][3], To[1][3], To[2][3]};
    double u_host[3][3];
    for (int k = 0; k < 3; ++k) {
        u_host[k][0] = To[0][k];
        u_host[k][1] = To[1][k];
        u_host[k][2] = To[2][k];
        if (!normalize3(u_host[k])) return CODE_NON_RIGID;
    }

    bool has_ref = false;
    for (int k = 0; k < 16; ++k) {
        if (ref_bone_world[k] != 0.0) {
            has_ref = true;
            break;
        }
    }

    if (!has_ref && arm_rest) {
        // 参考骨世界矩阵 W = arm_rest * rest（权威空间；骨架局部静止几何已按 U * s 换算为米）
        double Rw[3][3], tw[3];
        for (int r = 0; r < 3; ++r) {
            for (int k = 0; k < 3; ++k)
                Rw[r][k] = ((arm_rest[3 * r + 0] * static_cast<double>(rest[0 * 4 + k])) +
                            (arm_rest[3 * r + 1] * static_cast<double>(rest[1 * 4 + k]))) +
                           (arm_rest[3 * r + 2] * static_cast<double>(rest[2 * 4 + k]));
            tw[r] = arm_rest[9 + r] + (((arm_rest[3 * r + 0] * static_cast<double>(rest[3])) +
                                        (arm_rest[3 * r + 1] * static_cast<double>(rest[7]))) +
                                       (arm_rest[3 * r + 2] * static_cast<double>(rest[11])));
        }
        double t_auth[3];
        convert_point_d(conv, t_o, t_auth);
        const double d_auth[3] = {t_auth[0] - tw[0], t_auth[1] - tw[1], t_auth[2] - tw[2]};
        for (int j = 0; j < 3; ++j) c[j] = ((Rw[0][j] * d_auth[0]) + (Rw[1][j] * d_auth[1])) + (Rw[2][j] * d_auth[2]);
        for (int k = 0; k < 3; ++k) {
            double u_auth[3];
            convert_dir_d(conv, u_host[k], u_auth);
            for (int j = 0; j < 3; ++j) a[k][j] = ((Rw[0][j] * u_auth[0]) + (Rw[1][j] * u_auth[1])) + (Rw[2][j] * u_auth[2]);
            if (!normalize3(a[k])) return CODE_NON_RIGID;
        }
    } else if (!has_ref) {
        double t_auth[3];
        convert_point_d(conv, t_o, t_auth);
        const double d_auth[3] = {t_auth[0] - static_cast<double>(rest[3]), t_auth[1] - static_cast<double>(rest[7]),
                                  t_auth[2] - static_cast<double>(rest[11])};
        for (int j = 0; j < 3; ++j)
            c[j] = ((static_cast<double>(rest[0 * 4 + j]) * d_auth[0]) + (static_cast<double>(rest[1 * 4 + j]) * d_auth[1])) +
                   (static_cast<double>(rest[2 * 4 + j]) * d_auth[2]);
        for (int k = 0; k < 3; ++k) {
            double u_auth[3];
            convert_dir_d(conv, u_host[k], u_auth);
            for (int j = 0; j < 3; ++j)
                a[k][j] = ((static_cast<double>(rest[0 * 4 + j]) * u_auth[0]) + (static_cast<double>(rest[1 * 4 + j]) * u_auth[1])) +
                          (static_cast<double>(rest[2 * 4 + j]) * u_auth[2]);
            if (!normalize3(a[k])) return CODE_NON_RIGID;
        }
    } else {
        double Tb[4][4];
        if (!parse_double_matrix(conv, ref_bone_world, Tb)) return CODE_BAD_MATRIX;
        double R_raw[3][3];
        for (int r = 0; r < 3; ++r)
            for (int col = 0; col < 3; ++col) R_raw[r][col] = Tb[r][col];
        double bx[3], by[3], bz[3];
        if (!orthonormalize_3x3_d(R_raw, bx, by, bz)) return CODE_NON_RIGID;
        double RB[3][3];
        for (int r = 0; r < 3; ++r) {
            RB[r][0] = bx[r];
            RB[r][1] = by[r];
            RB[r][2] = bz[r];
        }
        const double diff[3] = {t_o[0] - Tb[0][3], t_o[1] - Tb[1][3], t_o[2] - Tb[2][3]};
        double c_host[3];
        for (int j = 0; j < 3; ++j) c_host[j] = ((RB[0][j] * diff[0]) + (RB[1][j] * diff[1])) + (RB[2][j] * diff[2]);
        convert_local_d(conv, c_host, c);
        for (int k = 0; k < 3; ++k) {
            double ak_host[3];
            for (int j = 0; j < 3; ++j)
                ak_host[j] = ((RB[0][j] * u_host[k][0]) + (RB[1][j] * u_host[k][1])) + (RB[2][j] * u_host[k][2]);
            convert_dir_d(conv, ak_host, a[k]);
            if (!normalize3(a[k])) return CODE_NON_RIGID;
        }
    }
    return CODE_NONE;
}

void phys_discover_chains(const ModelState& st, const RuleSet& rules, std::vector<ChainTopo>& out) {
    const HostInPhys& h = *hostin_phys_get(st);
    Overrides ov;  // 手动增删链根在 PMX 模式下无效；保留滤波与单链碰撞开关覆盖
    ov.filter = st.ov.filter;
    ov.collision_disabled = st.ov.collision_disabled;
    discover_chains(st.skel, h.cand, ov, rules, out, &h.link);
    const bool radius = (h.flags & MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE) == 0;
    for (ChainTopo& c : out) {
        c.flags |= MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG;
        const uint32_t root = c.bones.front();
        if (h.anchor_of[root] >= 0) c.anchor_bone = h.anchor_of[root];
        const PhysBodyIn& rb = h.bodies[static_cast<size_t>(h.rep[root])];
        for (uint32_t b : c.bones) {
            const PhysBodyIn& ob = h.bodies[static_cast<size_t>(h.rep[b])];
            if (ob.group != rb.group || ob.mask != rb.mask) c.flags |= MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED;
        }
        // 链内滤波不一致（作者常在根部几节屏蔽前臂 / 胯部、中下段再打开）：组取中段节点刚体的，掩码取全部节点刚体掩码的
        // 并集（任一节点允许碰某组就保留该组，即屏蔽位按位与）；各骨原掩码留在 node_filter_mask，选择阶段据此给每个碰撞体定
        // 起始节点（core C1 min_node），取代 “中段掩码 + 根部 2 cm 保护”。用户覆盖过滤波的链不动。
        if ((c.flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) && !ov.filter.count(root)) {
            uint32_t m = 0xFFFFFFFFu;
            c.node_filter_mask.clear();
            for (uint32_t b : c.bones) {
                c.node_filter_mask.push_back(h.bodies[static_cast<size_t>(h.rep[b])].mask);
                m &= c.node_filter_mask.back();
            }
            c.filter_group = h.bodies[static_cast<size_t>(h.rep[c.bones[c.bones.size() / 2]])].group;
            c.filter_mask = m;
        }
        if (radius) {
            c.node_radius.assign(c.node_count, -1.0f);
            for (size_t i = 0; i < c.node_count; ++i) {
                const uint32_t b = c.bones[std::min(i, c.bones.size() - 1)];
                c.node_radius[i] = h.bodies[static_cast<size_t>(h.rep[b])].node_radius;
            }
            c.node_radius_raw = c.node_radius;
        }
    }
}

}  // namespace miyura_rig
