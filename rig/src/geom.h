// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 静止姿态几何：按 S3 的单精度算式逐项复现核心对链的构造，
// 用来由骨架静止姿态推导 local_root_offset、base_root_rotation、rest_length、rest_local_target 与各节点帧。
// 全部为 float，二元运算逐次舍入，不收缩；三角函数与开方调用核心的正确舍入实现（sfmath），不用 libm。
#pragma once
#include <array>
#include <vector>

namespace miyura_rig {

struct Mat {
    float m[16];
};
using Vec3f = std::array<float, 3>;

Mat mat_identity();
Mat mat_from(const float m[16]);
Mat mat_mul(const Mat& a, const Mat& b);           // 左乘右：行 x 列，和式从左到右结合
Mat mat_rigid_inverse(const Mat& a);               // 转置旋转 + 反平移（仅用于刚体）
Vec3f xform_point(const Mat& M, const Vec3f& p);   // w = 1
Vec3f inv_point(const Mat& M, const Vec3f& p);
Vec3f inv_vector(const Mat& M, const Vec3f& v);    // 不减平移
// 终端矩阵（/ S3 阶段 E 末尾）：末节点帧沿自身 +X 平移 L（单精度逐次舍入）
Mat terminal_frame(const Mat& last_node_frame, float L);
float len2(const Vec3f& v);                        // S3 记号
float len_f(const Vec3f& v);                       // sqrt_f32(len2)

// 轴序 0（ZY）：theta0 绕 Y，theta1 绕 Z
void aim_angles_zy(const Vec3f& v, float& theta0, float& theta1);
// 静止相对折角（弧度，[0, pi]）：由 rest.r_rest[i]（相对前段 +X 帧的局部位置）用 sfmath 确定性算出；节点 1 为 0。
float rest_bend_angle(const Vec3f& r_rest);

struct ChainRest {
    Vec3f t_local{};                 // 根节点在父空间里的位置
    Vec3f base_rot{};                // (0, theta0, theta1)
    std::vector<float> L;            // [1..N-1] 下标 i 对应节点 i（L[0] 未用）
    std::vector<Vec3f> r_rest;       // 同上：刚度静止局部目标点
    std::vector<Vec3f> q_local;      // 同上：节点在父空间里的位置（静止姿态重置列表）
    std::vector<float> theta0, theta1;  // 同上：静止铰链角
    std::vector<Mat> frames;         // [0..N-1]：世界空间节点帧（关节头对齐，+X 为骨段）
};

// M_parent：父变换（世界空间）；P：节点世界位置 P[0..N-1]，N >= 2。
// roll_dir（可选，世界空间方向）：给出时绕链根骨段轴滚转 base_rot[0]，使根基标架的局部 +Y 轴对准 roll_dir 垂直于骨段的分量
// （即 theta1 > 0 = 骨段朝 roll_dir 摆动，theta0 为垂直于它的切向）；roll_dir 与骨段近乎平行（垂直分量 < 1e-4）时不滚转。
void compute_chain_rest(const Mat& M_parent, const std::vector<Vec3f>& P, ChainRest& out, const Vec3f* roll_dir = nullptr);

}  // namespace miyura_rig
