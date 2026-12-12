// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 世界空间定向碰撞体与按预设 X2 自动连携测试：
//   1. 球 / 任意斜置胶囊 / 旋转盒（1、2、3 根内切胶囊）/ 维数退化回落 / 同骨多碰撞体全保留；
//   2. 非静止姿态下 ref_bone_world 不变性（静止 vs 旋转平移+正缩放，逐位一致，含 UE5 左手厘米约定）；
//   3. 负行列式镜像对象矩阵允许、ref_bone_world 非刚体/镜像报错、退化与越界错误码定位及失败原子性；
//   4. miyura_rig_auto_x2_for_preset 只连指定预设链，且全无碰撞模式链时不启用 X2 不报错；
//   5. 真实物理防穿模闭环测试（default_presets.json，6 链裙摆环 + 摆动大腿、长发链 + 摆动手臂，60 帧）。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <set>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "session.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

void make_rot_axis_angle(const double axis[3], double angle, double R[3][3]) {
    const double l = std::sqrt(axis[0] * axis[0] + axis[1] * axis[1] + axis[2] * axis[2]);
    const double x = axis[0] / l, y = axis[1] / l, z = axis[2] / l;
    const double c = std::cos(angle), s = std::sin(angle), t = 1.0 - c;
    R[0][0] = t * x * x + c;
    R[0][1] = t * x * y - s * z;
    R[0][2] = t * x * z + s * y;
    R[1][0] = t * x * y + s * z;
    R[1][1] = t * y * y + c;
    R[1][2] = t * y * z - s * x;
    R[2][0] = t * x * z - s * y;
    R[2][1] = t * y * z + s * x;
    R[2][2] = t * z * z + c;
}

void write_mat4(const double R[3][3], const double t[3], uint32_t matrix_order, double out[16]) {
    double row[16] = {
        R[0][0], R[0][1], R[0][2], t[0],
        R[1][0], R[1][1], R[1][2], t[1],
        R[2][0], R[2][1], R[2][2], t[2],
        0.0,     0.0,     0.0,     1.0,
    };
    if (matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR) {
        std::memcpy(out, row, sizeof row);
    } else {
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) out[4 * c + r] = row[4 * r + c];
    }
}

void mul_mat4_row(const double A[16], const double B[16], double out[16]) {
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) s += A[4 * r + k] * B[4 * k + c];
            out[4 * r + c] = s;
        }
    }
}

void to_col_major(const double row[16], double col[16]) {
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) col[4 * c + r] = row[4 * r + c];
}

MiyuraRigWorldColliderPrim make_world_prim(uint32_t bone, uint32_t hint, const double dims[3],
                                           const double world_m[16], double fallback_r = 0.0) {
    MiyuraRigWorldColliderPrim p{};
    p.bone_a = bone;
    p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    p.ignore_mask = 0;
    p.source = MIYURA_RIG_COLLIDER_SOURCE_USER;
    p.shape_hint = hint;
    p.flags = 0;
    p.fallback_radius = fallback_r;
    p.dimensions[0] = dims[0];
    p.dimensions[1] = dims[1];
    p.dimensions[2] = dims[2];
    std::memcpy(p.world_matrix, world_m, 16 * sizeof(double));
    return p;
}

double dist3(const float a[3], const double b[3]) {
    const double dx = static_cast<double>(a[0]) - b[0];
    const double dy = static_cast<double>(a[1]) - b[1];
    const double dz = static_cast<double>(a[2]) - b[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double seg_point_dist(const double p[3], const double A[3], const double B[3]) {
    const double u[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]};
    const double d[3] = {p[0] - A[0], p[1] - A[1], p[2] - A[2]};
    const double uu = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    const double du = d[0] * u[0] + d[1] * u[1] + d[2] * u[2];
    if (uu <= 1e-24 || du <= 0.0) return std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
    if (du >= uu) {
        const double e[3] = {p[0] - B[0], p[1] - B[1], p[2] - B[2]};
        return std::sqrt(e[0] * e[0] + e[1] * e[1] + e[2] * e[2]);
    }
    const double t = du / uu;
    const double r[3] = {d[0] - t * u[0], d[1] - t * u[1], d[2] - t * u[2]};
    return std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
}

void xf_mat_f32(const float M[16], const float p[3], double out[3]) {
    for (int r = 0; r < 3; ++r) {
        out[r] = static_cast<double>(M[4 * r + 0]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                 static_cast<double>(M[4 * r + 2]) * p[2] + static_cast<double>(M[4 * r + 3]);
    }
}

void build_rotated_bone(const double pivot[3], const double rest_head[3], const double rest_tail[3],
                        const double R_delta[3][3], double out_row[16]) {
    rs::SynBone sb{"b", -1, 0, {rest_head[0], rest_head[1], rest_head[2]}, {rest_tail[0], rest_tail[1], rest_tail[2]}};
    double rest[16];
    rs::bone_matrix(sb, rest);
    double D[16] = {
        R_delta[0][0], R_delta[0][1], R_delta[0][2], pivot[0] - (R_delta[0][0] * pivot[0] + R_delta[0][1] * pivot[1] + R_delta[0][2] * pivot[2]),
        R_delta[1][0], R_delta[1][1], R_delta[1][2], pivot[1] - (R_delta[1][0] * pivot[0] + R_delta[1][1] * pivot[1] + R_delta[1][2] * pivot[2]),
        R_delta[2][0], R_delta[2][1], R_delta[2][2], pivot[2] - (R_delta[2][0] * pivot[0] + R_delta[2][1] * pivot[1] + R_delta[2][2] * pivot[2]),
        0.0, 0.0, 0.0, 1.0,
    };
    mul_mat4_row(D, rest, out_row);
}

}  // namespace

// ------------------------------------------------------------------ 1. 形状拆解与同骨多碰撞体
TEST(world_colliders_shapes_and_multi_per_bone) {
    rs::Ctx ctx;
    ctx.conv_identity();
    rs::Synth syn;
    // bone 0: 原点轴对齐；bone 1: 绕 Z 旋转 90 度位于 (0.5, 1.0, 0.0)
    syn.add("root", -1, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    syn.add("limb", 0, 0.5, 1.0, 0.0, 0.5, 2.0, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    ctx.skeleton(syn);

    const double I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const double t0[3] = {0.1, -0.2, 0.3};
    double m_ident[16];
    write_mat4(I, t0, MIYURA_RIG_MATRIX_ROW_MAJOR, m_ident);

    // 1A. 球（AUTO 近似等轴、显式 SPHERE、立方体 CAPSULE/BOX 退化为球、维数退化回落）
    {
        const double d_sphere_auto[3] = {0.21, 0.20, 0.20};      // d0 <= 1.05 * d2 -> SPHERE, r = 0.5 * 0.20 = 0.10
        const double d_sphere_hint[3] = {0.80, 0.30, 0.10};      // 显式 SPHERE -> r = 0.5 * d1 = 0.15
        const double d_cube[3] = {0.40, 0.40, 0.40};             // CAPSULE / BOX 强指定立方体 -> h = 0 -> SPHERE(r=0.2)
        const double d_degen[3] = {0.20, 0.0, 0.20};             // 含 0 维 -> fallback_radius
        std::vector<MiyuraRigWorldColliderPrim> in = {
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_sphere_auto, m_ident),
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_SPHERE, d_sphere_hint, m_ident),
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_CAPSULE, d_cube, m_ident),
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_BOX, d_cube, m_ident),
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_degen, m_ident, 0.075),
            make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_degen, m_ident, 0.0),  // 跳过
        };
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_add_world_collider_prims(ctx.c, in.data(), static_cast<uint32_t>(in.size()), &err) == MIYURA_RIG_OK);
        const auto& prims = ctx.c->model.prims;
        CHECK(prims.size() == 5);
        for (const Prim& p : prims) {
            CHECK(p.shape == MIYURA_RIG_SHAPE_SPHERE);
            CHECK(p.bone_a == 0 && p.bone_b == kNoBone);
            CHECK(dist3(p.a, t0) < 1e-6);
            CHECK(p.b[0] == 0.0f && p.b[1] == 0.0f && p.b[2] == 0.0f);
            CHECK(!std::signbit(p.b[0]) && !std::signbit(p.b[1]) && !std::signbit(p.b[2]));
        }
        CHECK(std::fabs(prims[0].radius - 0.10f) < 1e-6f);
        CHECK(std::fabs(prims[1].radius - 0.15f) < 1e-6f);
        CHECK(std::fabs(prims[2].radius - 0.20f) < 1e-6f);
        CHECK(std::fabs(prims[3].radius - 0.20f) < 1e-6f);
        CHECK(std::fabs(prims[4].radius - 0.075f) < 1e-6f);
    }

    // 1B. count = 0 不覆盖既有 prims
    {
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_add_world_collider_prims(ctx.c, nullptr, 0, &err) == MIYURA_RIG_OK);
        CHECK(ctx.c->model.prims.size() == 5);
    }

    // 1C. 任意斜置胶囊 + 旋转盒（1、2、3 根内切胶囊）追加到同一骨骼（bone 1）
    {
        const double ax[3] = {1.0, 2.0, -1.0};
        double R[3][3];
        make_rot_axis_angle(ax, 0.73, R);
        const double t1[3] = {0.7, 1.5, -0.4};
        double m_rot[16];
        write_mat4(R, t1, MIYURA_RIG_MATRIX_ROW_MAJOR, m_rot);

        // 斜置胶囊（长轴 = 1，dims = (0.20, 0.80, 0.22) -> d1=0.22 <= 1.15*0.20=0.23 -> CAPSULE）
        // r = 0.25 * (0.22 + 0.20) = 0.105, h = 0.40 - 0.105 = 0.295
        const double d_cap[3] = {0.20, 0.80, 0.22};
        // 1 根盒（BOX hint, dims = (0.50, 0.12, 0.10) -> r=0.05, w1=0.01 <= 0.0125 -> 1 根）
        const double d_box1[3] = {0.50, 0.12, 0.10};
        // 2 根盒（AUTO, dims = (0.50, 0.22, 0.10) -> d1/d2 = 2.2 <= 2.5 -> 2 根，w1 = 0.06）
        const double d_box2[3] = {0.50, 0.22, 0.10};
        // 3 根盒（AUTO, dims = (0.50, 0.30, 0.10) -> d1/d2 = 3.0 > 2.5 -> 3 根，w1 = 0.10）
        const double d_box3[3] = {0.50, 0.30, 0.10};

        std::vector<MiyuraRigWorldColliderPrim> in = {
            make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_cap, m_rot),
            make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_BOX, d_box1, m_rot),
            make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_box2, m_rot),
            make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_AUTO, d_box3, m_rot),
        };
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_add_world_collider_prims(ctx.c, in.data(), static_cast<uint32_t>(in.size()), &err) == MIYURA_RIG_OK);
        const auto& prims = ctx.c->model.prims;
        // 既有 5 + 胶囊 1 + 盒 1 + 盒 2 + 盒 3 = 12，同骨多碰撞体全保留
        CHECK(prims.size() == 12);

        const float* M_bone1 = ctx.c->model.skel.bones[1].rest;
        auto check_capsule = [&](size_t idx, int axis0, int axis1, double offset1, double exp_h, double exp_r) {
            const Prim& p = prims[idx];
            CHECK(p.shape == MIYURA_RIG_SHAPE_CAPSULE);
            CHECK(p.bone_a == 1 && p.bone_b == 1);
            CHECK(std::fabs(p.radius - static_cast<float>(exp_r)) < 1e-5f);
            double wa[3], wb[3];
            xf_mat_f32(M_bone1, p.a, wa);
            xf_mat_f32(M_bone1, p.b, wb);
            double exp_a[3], exp_b[3];
            for (int r = 0; r < 3; ++r) {
                const double c_r = t1[r] + offset1 * R[r][axis1];
                exp_a[r] = c_r - exp_h * R[r][axis0];
                exp_b[r] = c_r + exp_h * R[r][axis0];
                CHECK(std::fabs(wa[r] - exp_a[r]) < 1e-5);
                CHECK(std::fabs(wb[r] - exp_b[r]) < 1e-5);
            }
        };

        check_capsule(5, 1, 2, 0.0, 0.295, 0.105);
        check_capsule(6, 0, 1, 0.0, 0.20, 0.05);
        check_capsule(7, 0, 1, -0.06, 0.20, 0.05);
        check_capsule(8, 0, 1, +0.06, 0.20, 0.05);
        check_capsule(9, 0, 1, -0.10, 0.20, 0.05);
        check_capsule(10, 0, 1, 0.0, 0.20, 0.05);
        check_capsule(11, 0, 1, +0.10, 0.20, 0.05);
    }

    // 1D. 维数相等时的确定性破平（0 < 1 < 2）：dims = (0.30, 0.30, 0.10) -> k0=0, k1=1, k2=2
    {
        rs::Ctx tie_ctx;
        tie_ctx.conv_identity();
        tie_ctx.skeleton(syn);
        const double d_tie[3] = {0.30, 0.30, 0.10};  // 3 根沿轴 0 延伸、沿轴 1 排列 (-0.1, 0, +0.1)
        MiyuraRigWorldColliderPrim wp = make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_BOX, d_tie, m_ident);
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_add_world_collider_prims(tie_ctx.c, &wp, 1, &err) == MIYURA_RIG_OK);
        const auto& p = tie_ctx.c->model.prims;
        CHECK(p.size() == 3);
        CHECK(std::fabs(p[0].a[1] - (-0.2f - 0.10f)) < 1e-6f && std::fabs(p[2].a[1] - (-0.2f + 0.10f)) < 1e-6f);
        CHECK(std::fabs(p[0].b[0] - p[0].a[0] - 0.20f) < 1e-6f);
    }
}

// ------------------------------------------------------------------ 2. ref_bone_world 非静止姿态不变性（含 UE5 左手厘米）
TEST(world_colliders_ref_bone_world_invariance) {
    for (int use_ue5 = 0; use_ue5 < 2; ++use_ue5) {
        rs::Ctx ctx_rest, ctx_posed;
        MiyuraRigHostConvention hc{};
        hc.struct_size = sizeof hc;
        if (use_ue5) {
            CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_UE5, &hc) == MIYURA_RIG_OK);
            hc.reference_origin[0] = 100.0;
            hc.reference_origin[1] = -50.0;
            hc.reference_origin[2] = 25.0;
        } else {
            hc = rs::identity_conv();
        }
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_set_host_convention(ctx_rest.c, &hc, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_set_host_convention(ctx_posed.c, &hc, &err) == MIYURA_RIG_OK);

        // 构造旋转平移的静止骨骼（用合法正交矩阵，精确有理旋转避免舍入边界）
        const double sc = use_ue5 ? 100.0 : 1.0;
        rs::SynBone sb_root{"root", -1, MIYURA_RIG_BONE_HAS_ANIMATION, {0, 0, 0}, {1 * sc, 0, 0}};
        rs::SynBone sb_bone{"limb", 0, MIYURA_RIG_BONE_HAS_ANIMATION, {0.25 * sc, 0.75 * sc, -0.5 * sc},
                            {0.25 * sc, 1.75 * sc, -0.5 * sc}};
        std::vector<MiyuraRigBoneEntry> entries = {
            {sb_root.name.data(), sb_root.name.size(), sb_root.parent, sb_root.flags},
            {sb_bone.name.data(), sb_bone.name.size(), sb_bone.parent, sb_bone.flags},
        };
        double rm_row[2][16];
        rs::bone_matrix(sb_root, rm_row[0]);
        rs::bone_matrix(sb_bone, rm_row[1]);
        std::vector<double> rest_mats(32), heads(6), tails(6);
        for (int b = 0; b < 2; ++b) {
            if (hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR) to_col_major(rm_row[b], &rest_mats[b * 16]);
            else std::memcpy(&rest_mats[b * 16], rm_row[b], 16 * sizeof(double));
        }
        for (int k = 0; k < 3; ++k) {
            heads[k] = sb_root.head[k];
            tails[k] = sb_root.tail[k];
            heads[3 + k] = sb_bone.head[k];
            tails[3 + k] = sb_bone.tail[k];
        }
        MiyuraRigSkeletonDesc sd{};
        sd.struct_size = sizeof sd;
        sd.bone_count = 2;
        sd.bones = entries.data();
        sd.rest_matrices = rest_mats.data();
        sd.head_positions = heads.data();
        sd.tail_positions = tails.data();
        CHECK(miyura_rig_load_skeleton(ctx_rest.c, &sd, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_load_skeleton(ctx_posed.c, &sd, &err) == MIYURA_RIG_OK);

        // 骨局部相对偏移与旋转（在骨骼局部空间）
        const double R_loc[3][3] = {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};
        const double t_loc[3] = {0.125 * sc, -0.25 * sc, 0.375 * sc};
        double M_loc_row[16];
        write_mat4(R_loc, t_loc, MIYURA_RIG_MATRIX_ROW_MAJOR, M_loc_row);

        // 静止姿态下的世界矩阵（ref_bone_world = 全零）
        double W_rest_row[16];
        mul_mat4_row(rm_row[1], M_loc_row, W_rest_row);
        double W_rest_host[16];
        if (hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR) to_col_major(W_rest_row, W_rest_host);
        else std::memcpy(W_rest_host, W_rest_row, sizeof W_rest_host);

        // 非静止姿态：刚体变换 M_delta（绕 Y 转 90 度 + 大平移）作用于骨骼和对象，且 ref_bone_world 额外带正缩放 (2, 1.5, 3)
        const double M_delta[16] = {
            0, 0, 1,  2.5 * sc,
            0, 1, 0, -1.25 * sc,
           -1, 0, 0,  3.75 * sc,
            0, 0, 0,  1.0,
        };
        double B_posed_row[16], W_posed_row[16];
        mul_mat4_row(M_delta, rm_row[1], B_posed_row);
        mul_mat4_row(M_delta, W_rest_row, W_posed_row);
        const double S_scale[16] = {2.0, 0, 0, 0, 0, 1.5, 0, 0, 0, 0, 3.0, 0, 0, 0, 0, 1.0};
        double B_posed_scaled_row[16];
        mul_mat4_row(B_posed_row, S_scale, B_posed_scaled_row);

        double B_posed_host[16], W_posed_host[16];
        if (hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR) {
            to_col_major(B_posed_scaled_row, B_posed_host);
            to_col_major(W_posed_row, W_posed_host);
        } else {
            std::memcpy(B_posed_host, B_posed_scaled_row, sizeof B_posed_host);
            std::memcpy(W_posed_host, W_posed_row, sizeof W_posed_host);
        }

        const double dims[3] = {0.50 * sc, 0.22 * sc, 0.10 * sc};
        MiyuraRigWorldColliderPrim p_rest = make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_AUTO, dims, W_rest_host);
        MiyuraRigWorldColliderPrim p_posed = make_world_prim(1, MIYURA_RIG_WORLD_COLLIDER_AUTO, dims, W_posed_host);
        std::memcpy(p_posed.ref_bone_world, B_posed_host, sizeof B_posed_host);

        CHECK(miyura_rig_add_world_collider_prims(ctx_rest.c, &p_rest, 1, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_add_world_collider_prims(ctx_posed.c, &p_posed, 1, &err) == MIYURA_RIG_OK);

        const auto& a = ctx_rest.c->model.prims;
        const auto& b = ctx_posed.c->model.prims;
        CHECK(a.size() == 2 && b.size() == 2);
        for (size_t i = 0; i < a.size(); ++i) {
            CHECK(a[i].shape == b[i].shape);
            CHECK(a[i].bone_a == b[i].bone_a && a[i].bone_b == b[i].bone_b);
            CHECK(std::memcmp(&a[i].radius, &b[i].radius, sizeof(float)) == 0);
            CHECK(std::memcmp(a[i].a, b[i].a, sizeof a[i].a) == 0);
            CHECK(std::memcmp(a[i].b, b[i].b, sizeof a[i].b) == 0);
        }
    }
}

// ------------------------------------------------------------------ 3. 镜像对象矩阵、退化与越界错误码定位及原子性
TEST(world_colliders_mirror_and_error_diagnostics) {
    rs::Ctx fresh;
    MiyuraRigWorldColliderPrim dummy{};
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_add_world_collider_prims(nullptr, &dummy, 1, &err) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_add_world_collider_prims(fresh.c, nullptr, 1, &err) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_add_world_collider_prims(fresh.c, &dummy, 1, &err) == MIYURA_RIG_ERR_WRONG_STATE);
    err.struct_size = 4;
    CHECK(miyura_rig_add_world_collider_prims(fresh.c, &dummy, 0, &err) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);

    rs::Ctx ctx;
    ctx.conv_identity();
    rs::Synth syn;
    syn.add("root", -1, 0, 0, 0, 1, 0, 0);
    ctx.skeleton(syn);

    const double dims[3] = {0.4, 0.2, 0.1};
    const double R_mirror[3][3] = {{-1, 0, 0}, {0, 1, 0}, {0, 0, 1}};  // det = -1 镜像对象矩阵允许
    const double t[3] = {0.2, 0.3, 0.4};
    double m_mirror[16];
    write_mat4(R_mirror, t, MIYURA_RIG_MATRIX_ROW_MAJOR, m_mirror);
    MiyuraRigWorldColliderPrim good = make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_AUTO, dims, m_mirror);
    err = new_err();
    CHECK(miyura_rig_add_world_collider_prims(ctx.c, &good, 1, &err) == MIYURA_RIG_OK);
    CHECK(ctx.c->model.prims.size() == 2);

    // 非法输入均定位到 index = 1 且不改变已有 prims（原子性）
    auto expect_err = [&](MiyuraRigWorldColliderPrim bad, uint32_t code, int32_t exp_bone = 0) {
        MiyuraRigWorldColliderPrim arr[2] = {good, bad};
        MiyuraRigError er = new_err();
        CHECK(miyura_rig_add_world_collider_prims(ctx.c, arr, 2, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(er.code == code);
        CHECK(er.object_kind == MIYURA_RIG_OBJECT_COLLIDER);
        CHECK(er.object_index == 1);
        CHECK(er.bone_index == exp_bone);
        CHECK(ctx.c->model.prims.size() == 2);  // 原子保持
    };

    const double I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    double m_id[16];
    write_mat4(I, t, MIYURA_RIG_MATRIX_ROW_MAJOR, m_id);
    MiyuraRigWorldColliderPrim base = make_world_prim(0, MIYURA_RIG_WORLD_COLLIDER_AUTO, dims, m_id);

    { MiyuraRigWorldColliderPrim p = base; p.bone_a = 99; expect_err(p, MIYURA_RIG_CODE_BAD_BONE_INDEX, 99); }
    { MiyuraRigWorldColliderPrim p = base; p.group = 16; expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.ignore_mask = 0x10000u; expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.flags = 2; expect_err(p, MIYURA_RIG_CODE_BAD_FLAGS); }
    { MiyuraRigWorldColliderPrim p = base; p.shape_hint = 3; expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.fallback_radius = -0.1; expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.fallback_radius = std::nan(""); expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.dimensions[1] = -0.1; expect_err(p, MIYURA_RIG_CODE_BAD_COLLIDER); }
    { MiyuraRigWorldColliderPrim p = base; p.dimensions[2] = std::numeric_limits<double>::infinity(); expect_err(p, MIYURA_RIG_CODE_NON_FINITE_INPUT); }
    { MiyuraRigWorldColliderPrim p = base; p.world_matrix[15] = 2.0; expect_err(p, MIYURA_RIG_CODE_BAD_MATRIX); }
    { MiyuraRigWorldColliderPrim p = base; p.world_matrix[0] = 0.0; expect_err(p, MIYURA_RIG_CODE_NON_RIGID); }  // 列长 0
    {
        MiyuraRigWorldColliderPrim p = base;
        std::memcpy(p.ref_bone_world, m_mirror, sizeof m_mirror);  // 骨骼参考矩阵不允许镜像
        expect_err(p, MIYURA_RIG_CODE_NON_RIGID);
    }
    {
        MiyuraRigWorldColliderPrim p = base;
        std::memcpy(p.ref_bone_world, m_id, sizeof m_id);
        p.ref_bone_world[12] = 1e-3;  // 底行非 (0,0,0,1)
        expect_err(p, MIYURA_RIG_CODE_BAD_MATRIX);
    }
}

// ------------------------------------------------------------------ 4. auto_x2_for_preset 仅连指定预设与无碰撞跳过
TEST(auto_x2_for_preset_selection_and_no_collision_mode) {
    auto build_scene_with_modes = [](int skirt_mode, int hair_mode) {
        auto ctx = new rs::Ctx();
        ctx->conv_identity();
        ctx->load_rules_file();
        std::string js = "{\"schema_version\":1,\"presets\":[";
        const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
        for (int i = 0; i < 7; ++i) {
            if (i) js += ",";
            int m = 0;
            if (i == 0) m = skirt_mode;
            else if (i == 1) m = hair_mode;
            js += rs::preset_obj(names[i], m, 0.004, 1.2);
        }
        js += "]}";
        ctx->load_presets(js);
        rs::Synth syn;
        int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int head = syn.add("head", hips, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 4; ++i) {
            double a = 2.0 * kPi * i / 4.0;
            double h[3] = {0.2 * std::cos(a), 1.0, 0.2 * std::sin(a)};
            double dn[3] = {0, -1, 0};
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                p = syn.add_dir(("skirt_" + std::to_string(i) + "_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        for (int i = 0; i < 2; ++i) {
            double h[3] = {0.15 * (i ? -1.0 : 1.0), 1.5, -0.1};
            double dn[3] = {0, -1, 0};
            int p = head;
            for (int k = 0; k < 3; ++k) {
                p = syn.add_dir(("backhair_" + std::to_string(i) + "_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        ctx->skeleton(syn);
        ctx->accept_suggestions();
        ctx->discover_group();
        return ctx;
    };

    MiyuraRigX2SuggestOptions opts{};
    opts.struct_size = sizeof opts;
    opts.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP;
    opts.stiffness = 0.6f;
    opts.max_stretch_ratio = 1.25f;

    // 4A. 全无 collision_mode != 0 时清空 X2 连接且不启用 X2、不报错
    {
        auto* ctx = build_scene_with_modes(0, 0);
        MiyuraRigError err = new_err();
        MiyuraRigX2Link dummy{0, 1, 1, 1, 0.5f, 1.2f};
        CHECK(miyura_rig_set_x2_links(ctx->c, &dummy, 1, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &opts, 4, &err) == MIYURA_RIG_OK);
        size_t need = 99;
        CHECK(miyura_rig_get_x2_links(ctx->c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx->c, &bo, &err) == MIYURA_RIG_OK);
        size_t ext_n = 99;
        CHECK(miyura_rig_get_model_extensions(ctx->c, nullptr, 0, &ext_n) == MIYURA_RIG_OK && ext_n == 0);
        delete ctx;
    }

    // 4B. 仅连 "skirt" 预设链，不连 "long_hair" 链，并设置 iteration_count
    {
        auto* ctx = build_scene_with_modes(1, 1);
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &opts, 5, &err) == MIYURA_RIG_OK);
        size_t need = 0;
        CHECK(miyura_rig_get_x2_links(ctx->c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need == 4);
        std::vector<MiyuraRigX2Link> links(need);
        CHECK(miyura_rig_get_x2_links(ctx->c, links.data(), links.size(), &need) == MIYURA_RIG_OK);
        const int32_t skirt_pi = ctx->c->presets.find("skirt");
        CHECK(skirt_pi >= 0);
        for (const auto& l : links) {
            CHECK(ctx->c->model.chains[l.chain_a].preset_index == skirt_pi);
            CHECK(ctx->c->model.chains[l.chain_b].preset_index == skirt_pi);
            CHECK(l.first_depth == 1 && l.pair_count == 3);
            CHECK(l.stiffness == 0.6f && l.max_stretch_ratio == 1.25f);
        }
        float it_out = 0.0f;
        uint32_t cnt = 0;
        CHECK(miyura_rig_get_extension_param(ctx->c, 2u, "iteration_count", 15, &it_out, 1, &cnt) == MIYURA_RIG_OK);
        CHECK(cnt == 1 && it_out == 5.0f);

        {  // [T6] 本用例只检查 X2：关闭构建期自动启用的 X9
            const float zero = 0.0f;
            CHECK(miyura_rig_set_extension_param(ctx->c, 9u, "repulsion_stiffness", 19, &zero, 1, &err) == MIYURA_RIG_OK);
        }
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx->c, &bo, &err) == MIYURA_RIG_OK);
        uint32_t ext_ids[4] = {};
        size_t ext_n = 0;
        CHECK(miyura_rig_get_model_extensions(ctx->c, ext_ids, 4, &ext_n) == MIYURA_RIG_OK && ext_n == 1 && ext_ids[0] == 2u);

        // 参数校验
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &opts, 0, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &opts, 17, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        MiyuraRigX2SuggestOptions bad_o = opts;
        bad_o.flags = 8;
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &bad_o, 2, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        bad_o = opts;
        bad_o.stiffness = -0.0f;
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &bad_o, 2, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        bad_o.struct_size = 4;
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "skirt", 5, &bad_o, 2, &err) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);

        // 未命中的预设名会清空 X2
        CHECK(miyura_rig_auto_x2_for_preset(ctx->c, "nonexistent", 11, &opts, 3, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_get_x2_links(ctx->c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
        delete ctx;
    }
}

// ------------------------------------------------------------------ 5. 真实物理防穿模闭环测试（60 帧）
TEST(physics_anti_penetration_60_frames) {
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    const std::string presets_json = rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json");
    ctx.load_presets(presets_json);

    rs::Synth syn;
    const int ref = syn.add("ref", -1, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", ref, 0.0, 1.0, 0.0, 0.0, 1.1, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int spine = syn.add("spine", hips, 0.0, 1.1, 0.0, 0.0, 1.4, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("head", spine, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);

    const double thigh_pivot[3] = {0.09, 0.96, 0.0};
    const double thigh_tail[3] = {0.09, 0.52, 0.0};
    const int thigh_l = syn.add("thigh_L", hips, thigh_pivot[0], thigh_pivot[1], thigh_pivot[2],
                                thigh_tail[0], thigh_tail[1], thigh_tail[2], MIYURA_RIG_BONE_HAS_ANIMATION);

    const double arm_pivot[3] = {-0.20, 1.38, 0.03};
    const double arm_tail[3] = {-0.20, 1.02, 0.03};
    const int arm_r = syn.add("upper_arm_R", spine, arm_pivot[0], arm_pivot[1], arm_pivot[2],
                              arm_tail[0], arm_tail[1], arm_tail[2], MIYURA_RIG_BONE_HAS_ANIMATION);

    // 6 链裙摆环（静止时不穿透大腿：ang = pi/3 使 skirt_0 对准大腿 x=0.09 前方，静止距大腿 >= 0.156m > 0.06+0.03）
    std::vector<int> skirt_roots(6);
    for (int i = 0; i < 6; ++i) {
        const double ang = (kPi / 3.0) + 2.0 * kPi * static_cast<double>(i) / 6.0;
        const double dir[3] = {0.10 * std::cos(ang), -1.0, 0.10 * std::sin(ang)};
        const double dl = std::sqrt(dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]);
        double h[3] = {0.18 * std::cos(ang), 0.96, 0.18 * std::sin(ang)};
        int p = hips;
        for (int k = 0; k < 4; ++k) {
            const std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
            p = syn.add_dir(nm.c_str(), p, h, dir, 0.10);
            if (k == 0) skirt_roots[static_cast<size_t>(i)] = p;
            for (int c = 0; c < 3; ++c) h[c] += (dir[c] / dl) * 0.10;
        }
    }

    // 长发链（悬于右臂后侧 z = -0.11，与手臂静止间距 0.14m > 0.045 + 0.02）
    int hair_root = -1;
    {
        const double dn[3] = {0.0, -1.0, 0.0};
        double h[3] = {-0.20, 1.44, -0.11};
        int p = head;
        for (int k = 0; k < 4; ++k) {
            const std::string nm = "backhair_" + std::to_string(k + 1);
            p = syn.add_dir(nm.c_str(), p, h, dn, 0.09);
            if (k == 0) hair_root = p;
            h[1] -= 0.09;
        }
    }

    ctx.skeleton(syn);
    ctx.accept_suggestions();
    ctx.discover_group();

    // 使用世界空间定向碰撞体：长轴为 Y (0.44m / 0.36m) 的竖直胶囊
    const double I[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    const double thigh_c[3] = {0.09, 0.74, 0.0};
    const double thigh_dims[3] = {0.12, 0.44, 0.12};  // r=0.06, h=0.16 -> 世界 y=[0.58, 0.90]
    double m_thigh[16];
    write_mat4(I, thigh_c, MIYURA_RIG_MATRIX_ROW_MAJOR, m_thigh);

    const double arm_c[3] = {-0.20, 1.20, 0.03};
    const double arm_dims[3] = {0.09, 0.36, 0.09};  // r=0.045, h=0.135 -> 世界 y=[1.065, 1.335]
    double m_arm[16];
    write_mat4(I, arm_c, MIYURA_RIG_MATRIX_ROW_MAJOR, m_arm);

    MiyuraRigWorldColliderPrim wprims[2] = {
        make_world_prim(static_cast<uint32_t>(thigh_l), MIYURA_RIG_WORLD_COLLIDER_AUTO, thigh_dims, m_thigh),
        make_world_prim(static_cast<uint32_t>(arm_r), MIYURA_RIG_WORLD_COLLIDER_AUTO, arm_dims, m_arm),
    };
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_add_world_collider_prims(ctx.c, wprims, 2, &err) == MIYURA_RIG_OK);

    MiyuraRigX2SuggestOptions x2opts{};
    x2opts.struct_size = sizeof x2opts;
    x2opts.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP;
    x2opts.stiffness = 0.5f;
    x2opts.max_stretch_ratio = 1.25f;
    CHECK(miyura_rig_auto_x2_for_preset(ctx.c, "skirt", 5, &x2opts, 4, &err) == MIYURA_RIG_OK);

    MiyuraRigSelectOptions sel_opts{};
    sel_opts.struct_size = sizeof sel_opts;
    CHECK(miyura_rig_select_colliders(ctx.c, &sel_opts, &err) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(ctx.c, 0, &err) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.preflight_overlap_count == 0);

    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &err) == MIYURA_RIG_OK);

    MiyuraRigSessionConfig scfg{};
    scfg.struct_size = sizeof scfg;
    CHECK(miyura_rig_session_config_default(&scfg) == MIYURA_RIG_OK);
    scfg.time_policy = MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    MiyuraRigSession* sess = nullptr;
    CHECK(miyura_rig_session_create(ctx.c, &scfg, &sess, &err) == MIYURA_RIG_OK && sess);

    MiyuraRigSessionInfo sinfo{};
    sinfo.struct_size = sizeof sinfo;
    CHECK(miyura_rig_session_query_info(sess, &sinfo) == MIYURA_RIG_OK);
    std::vector<float> out_q(sinfo.output_bone_count * 4u);
    std::vector<float> out_p(sinfo.output_bone_count * 3u);

    // 定位 6 条裙摆链与长发链的模型链下标
    std::vector<uint32_t> skirt_mcs;
    uint32_t front_skirt_mc = 0, hair_mc = 0;
    for (uint32_t mi = 0; mi < sess->layouts.size(); ++mi) {
        const uint32_t sc = sess->layouts[mi].src_chain;
        const int root = ctx.c->model.chains[sc].bones.empty() ? -1 : static_cast<int>(ctx.c->model.chains[sc].bones[0]);
        for (int sr : skirt_roots)
            if (root == sr) skirt_mcs.push_back(mi);
        if (root == skirt_roots[0]) front_skirt_mc = mi;
        if (root == hair_root) hair_mc = mi;
    }
    CHECK(skirt_mcs.size() == 6);
    const Prim& thigh_prim = ctx.c->model.prims[0];
    const Prim& arm_prim = ctx.c->model.prims[1];

    // 跑 60 帧：大腿向前（+Z，绕 -X 轴）平滑摆至 0.85 rad；手臂向后（-Z，绕 +X 轴）平滑摆至 0.65 rad
    const uint32_t n_frames = 60;
    std::vector<MiyuraVec3> prev_pos;
    double front_skirt_tip_z0 = 0.0, front_skirt_tip_zmax = -1e9;
    double hair_tip_z0 = 0.0, hair_tip_zmin = 1e9;
    double min_skirt_tip_clearance = 1e9;
    double min_hair_tip_clearance = 1e9;

    for (uint32_t f = 0; f < n_frames; ++f) {
        const double u = std::min(1.0, static_cast<double>(f) / 40.0);
        const double smooth = u * u * (3.0 - 2.0 * u);
        const double thigh_ang = -0.85 * smooth;  // 绕 X 轴负角将 (0,-1,0) 转往 +Z
        const double arm_ang = +0.65 * smooth;    // 绕 X 轴正角将 (0,-1,0) 转往 -Z
        const double x_axis[3] = {1.0, 0.0, 0.0};
        double Rt[3][3], Ra[3][3], mt[16], ma[16];
        make_rot_axis_angle(x_axis, thigh_ang, Rt);
        make_rot_axis_angle(x_axis, arm_ang, Ra);
        build_rotated_bone(thigh_pivot, thigh_pivot, thigh_tail, Rt, mt);
        build_rotated_bone(arm_pivot, arm_pivot, arm_tail, Ra, ma);

        std::vector<double> frame_mats = syn.mats;
        std::memcpy(&frame_mats[static_cast<size_t>(thigh_l) * 16], mt, sizeof mt);
        std::memcpy(&frame_mats[static_cast<size_t>(arm_r) * 16], ma, sizeof ma);

        MiyuraRigFrameInfo fi{};
        fi.struct_size = sizeof fi;
        fi.frame_index = static_cast<int64_t>(f);
        fi.dt_seconds = 1.0f / 60.0f;
        fi.time_scale = 1.0f;
        fi.blend_weight = 1.0f;
        MiyuraRigFrameStats stats{};
        stats.struct_size = sizeof stats;
        CHECK(miyura_rig_session_step_online(sess, frame_mats.data(), nullptr, &fi, out_q.data(), out_p.data(), &stats,
                                             &err) == MIYURA_RIG_OK);

        for (float v : out_q) CHECK(std::isfinite(v));
        for (float v : out_p) CHECK(std::isfinite(v));
        for (uint32_t ni = 0; ni < sess->core_out_pos.size(); ++ni) {
            const MiyuraVec3& p = sess->core_out_pos[ni];
            CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
            if (f > 0) {
                const double dx = p.x - prev_pos[ni].x;
                const double dy = p.y - prev_pos[ni].y;
                const double dz = p.z - prev_pos[ni].z;
                CHECK(std::sqrt(dx * dx + dy * dy + dz * dz) < 0.20);
            }
        }
        prev_pos = sess->core_out_pos;

        // 计算当帧碰撞体世界端点与全部末端节点表面安全距离
        double tA[3], tB[3], aA[3], aB[3];
        xf_mat_f32(&sess->core_bone_mats[static_cast<size_t>(thigh_l) * 16], thigh_prim.a, tA);
        xf_mat_f32(&sess->core_bone_mats[static_cast<size_t>(thigh_l) * 16], thigh_prim.b, tB);
        xf_mat_f32(&sess->core_bone_mats[static_cast<size_t>(arm_r) * 16], arm_prim.a, aA);
        xf_mat_f32(&sess->core_bone_mats[static_cast<size_t>(arm_r) * 16], arm_prim.b, aB);

        for (uint32_t sk_mc : skirt_mcs) {
            const uint32_t sk_tip_idx = sess->layouts[sk_mc].first_flat_node + sess->layouts[sk_mc].node_count - 1u;
            const MiyuraVec3& sk_tip = sess->core_out_pos[sk_tip_idx];
            const double sk_p[3] = {sk_tip.x, sk_tip.y, sk_tip.z};
            const double sk_clear = seg_point_dist(sk_p, tA, tB) - static_cast<double>(thigh_prim.radius);
            min_skirt_tip_clearance = std::min(min_skirt_tip_clearance, sk_clear);
            if (sk_mc == front_skirt_mc) {
                if (f == 0) front_skirt_tip_z0 = sk_tip.z;
                front_skirt_tip_zmax = std::max(front_skirt_tip_zmax, static_cast<double>(sk_tip.z));
            }
        }

        const uint32_t hr_tip_idx = sess->layouts[hair_mc].first_flat_node + sess->layouts[hair_mc].node_count - 1u;
        const MiyuraVec3& hr_tip = sess->core_out_pos[hr_tip_idx];
        const double hr_p[3] = {hr_tip.x, hr_tip.y, hr_tip.z};
        const double hr_clear = seg_point_dist(hr_p, aA, aB) - static_cast<double>(arm_prim.radius);
        min_hair_tip_clearance = std::min(min_hair_tip_clearance, hr_clear);
        if (f == 0) hair_tip_z0 = hr_tip.z;
        hair_tip_zmin = std::min(hair_tip_zmin, static_cast<double>(hr_tip.z));
    }

    // 确认碰撞体确实推开了裙摆前侧末端与长发末端，且末端节点保持在碰撞体表面安全距离之外无深层穿透
    CHECK(front_skirt_tip_zmax - front_skirt_tip_z0 > 0.05);
    CHECK(hair_tip_z0 - hair_tip_zmin > 0.05);
    CHECK(min_skirt_tip_clearance > 0.01);
    CHECK(min_hair_tip_clearance > 0.005);

    miyura_rig_session_destroy(sess);
}

TFW_MAIN()
