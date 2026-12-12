// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 3 宿主约定与转换。
// 约定：宿主矩阵一律按“列向量约定的 4x4 T”理解（p_out = T * p_in，平移在最后一列）；matrix_order 只决定它在内存里的排布：
//   行主序：元素 (r,c) 在下标 4r+c；列主序：元素 (r,c) 在下标 4c+r（行向量约定的行主序存储等价于列主序）。
// 转换流程（全部在 double 下做，最后单次舍入到 float）：
//   位置  p_core = unit_scale * ( S * (p_host - reference_origin) )
//         先逐分量减原点（一次舍入），再做轴重排与取反（有符号置换，精确），最后乘 unit_scale（一次舍入）。
//   矩阵  R2 = S R S^T（双侧共轭，S 为有符号置换，S^-1 = S^T，元素只是重排与取反，精确），平移同位置公式。
//   去缩放正交化：
//     对 R2 的三列 c0,c1,c2 依次做 Gram-Schmidt：x = c0/|c0|；y = norm(c1 - (c1.x)x)；z = x cross y；
//     点积、叉积按分量下标从左到右结合；|.| 用 double 的 sqrt（IEEE 要求正确舍入）。
//     退化（|c0|、剩余 |y| 过小）或镜像（z.c2 <= 0，即 det(R) <= 0）一律报 NON_RIGID，不静默修补镜像。
//   输出元素的负零一律规范成正零（加 +0.0），保证逐位稳定。
//   宿主置 NO_ORTHONORMALIZE 时跳过正交化（仍检查有限性与底行）。
#pragma once
#include <cstdint>

#include "errors.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

struct HostConvention {
    uint32_t matrix_order = 0, element_type = 0, quat_order = 0, bone_axis = 0, output_rotation_ref = 0, flags = 0;
    int perm[3] = {0, 1, 2};   // 权威轴 j = sign[j] * 宿主轴 perm[j]
    int sign[3] = {1, 1, 1};
    double unit_scale = 1.0;
    double origin[3] = {0, 0, 0};
    double axis_map[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
};

bool make_host_convention(const MiyuraRigHostConvention& in, HostConvention& out, Error& err);

double read_element(const HostConvention& c, const void* base, size_t index);

// 宿主位置（double[3]）-> 权威位置（double，未舍入）
void convert_point_d(const HostConvention& c, const double p[3], double out[3]);
// 仅轴映射（方向向量，不减原点、不乘单位）
void convert_dir_d(const HostConvention& c, const double v[3], double out[3]);
// 带单位、不减原点的局部量（碰撞体局部坐标）
void convert_local_d(const HostConvention& c, const double v[3], double out[3]);

// 宿主矩阵（16 个元素，按约定读取）-> 权威行主序 float[16]。失败返回 false（code 为 BAD_MATRIX / NON_RIGID）。
bool convert_matrix(const HostConvention& c, const void* m16, float out[16], Error& err);

// 骨架世界矩阵 3x3 共用校验（建模期 miyura_rig_set_armature_world 与帧级 validate_arm_world_d 同一判据）：
//   任一列模长 <= 1e-12 或 det <= 0 -> CODE_NON_RIGID；(n_max - n_min) > 1e-3 * n_max 或任两列 |cos| > 1e-2 -> CODE_NON_UNIFORM_SCALE；
//   通过后 s = (n0 + n1 + n2) / 3，R（可空）= Gram-Schmidt 正交旋转（R[r][k]，列向量约定）。无分配。
uint32_t check_uniform_scale_3x3_d(const double M[3][3], double& s, double R[3][3]);
// 解析宿主 4x4（有限性、底行）后做上述校验；A 为解析出的宿主矩阵。
uint32_t extract_armature_scale_d(const HostConvention& c, const void* m16, double A[4][4], double& s, double R[3][3]);

// 帧热路径无分配转换（返回 0 表示成功，否则返回 CODE_BAD_MATRIX / CODE_NON_RIGID / CODE_NON_UNIFORM_SCALE）。
// arm_world 一律做 3x3 共用校验（含 NO_ORTHONORMALIZE），s_out 为提取出的均匀缩放（调用方比对声明值）。
uint32_t validate_arm_world_d(const HostConvention& c, const void* arm_world, double A[4][4], double ta_rel[3], double& s_out);
uint32_t convert_matrix_fast(const HostConvention& c, const void* m16, float out[16]);
uint32_t convert_armature_matrix_fast(const HostConvention& c, const double A[4][4], const double ta_rel[3],
                                      const void* bone_arm, float out[16]);

inline float to_f32(double v) { return static_cast<float>(v + 0.0); }  // 单次舍入，负零 -> 正零

}  // namespace miyura_rig
