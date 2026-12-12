// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 宿主约定：校验、存储顺序 / 元素类型组合、左手宿主的双侧共轭、单位换算、参考原点、单次舍入、
// 去缩放正交化、预置约定、骨架诊断。
#include <cmath>
#include <cstring>
#include <vector>

#include "rig_synth.h"

using rs::new_err;

namespace {

// 逻辑矩阵 T（列向量约定，行主序 4x4）：绕 Z 轴 90 度，平移 (tx,ty,tz)
std::vector<double> rot_z90(double tx, double ty, double tz) {
    return {0, -1, 0, tx, 1, 0, 0, ty, 0, 0, 1, tz, 0, 0, 0, 1};
}

std::vector<double> transpose(const std::vector<double>& m) {
    std::vector<double> t(16);
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) t[4 * c + r] = m[4 * r + c];
    return t;
}

std::vector<float> to_f(const std::vector<double>& m) {
    std::vector<float> f(m.size());
    for (size_t i = 0; i < m.size(); ++i) f[i] = static_cast<float>(m[i]);
    return f;
}

bool set_conv(MiyuraRigContext* c, const MiyuraRigHostConvention& hc, MiyuraRigError* e = nullptr) {
    MiyuraRigError local = new_err();
    return miyura_rig_set_host_convention(c, &hc, e ? e : &local) == MIYURA_RIG_OK;
}

float det3(const float* m) {
    return m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) + m[2] * (m[4] * m[9] - m[5] * m[8]);
}

}  // namespace

TEST(convention_validation) {
    rs::Ctx x;
    MiyuraRigError e = new_err();
    MiyuraRigHostConvention good = rs::identity_conv();
    CHECK(set_conv(x.c, good, &e) && e.code == 0);

    auto expect_bad = [&](MiyuraRigHostConvention c) {
        MiyuraRigError er = new_err();
        CHECK(miyura_rig_set_host_convention(x.c, &c, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(er.code == MIYURA_RIG_CODE_BAD_HOST_CONVENTION && er.object_kind == MIYURA_RIG_OBJECT_CONVENTION);
    };
    MiyuraRigHostConvention c = good;
    c.axis_map[1] = 1.0;  // 第 0 行出现两个非零
    expect_bad(c);
    c = good;
    c.axis_map[4] = 0.0;
    c.axis_map[3] = 1.0;  // 第 1 行是 e0，与第 0 行同列：不是置换
    expect_bad(c);
    c = good;
    c.axis_map[0] = 0.5;  // 元素不是 0 / +-1
    expect_bad(c);
    c = good;
    c.axis_map[8] = 2.0;
    expect_bad(c);
    c = good;
    c.axis_map[0] = c.axis_map[4] = c.axis_map[8] = 0.0;  // 全零
    expect_bad(c);
    c = good;
    c.unit_scale = 0.0;
    expect_bad(c);
    c.unit_scale = -1.0;
    expect_bad(c);
    c.unit_scale = NAN;
    expect_bad(c);
    c = good;
    c.reference_origin[1] = INFINITY;
    expect_bad(c);
    c = good;
    c.matrix_order = 2;
    expect_bad(c);
    c = good;
    c.element_type = 2;
    expect_bad(c);
    c = good;
    c.quat_order = 2;
    expect_bad(c);
    c = good;
    c.bone_axis = 6;
    expect_bad(c);
    c = good;
    c.output_rotation_ref = 2;
    expect_bad(c);
    c = good;
    c.flags = 2;
    expect_bad(c);
    // 合法的有符号置换：左手（det = -1）与带取反的右手
    c = good;
    const double lh[9] = {1, 0, 0, 0, 0, 1, 0, 1, 0};
    std::memcpy(c.axis_map, lh, sizeof lh);
    CHECK(set_conv(x.c, c));
    const double rh[9] = {0, -1, 0, 1, 0, 0, 0, 0, -1};
    std::memcpy(c.axis_map, rh, sizeof rh);
    CHECK(set_conv(x.c, c));
    // struct_size 与空指针
    c.struct_size = 8;
    CHECK(miyura_rig_set_host_convention(x.c, &c, nullptr) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_set_host_convention(x.c, nullptr, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    // 失败不改变已设定的约定：先设恒等，再来一次坏的，转换仍按恒等
    CHECK(set_conv(x.c, good));
    MiyuraRigHostConvention bad = good;
    bad.unit_scale = 0.0;
    CHECK(!set_conv(x.c, bad));
    double p[3] = {1.0, 2.0, 3.0};
    float o[3];
    CHECK(miyura_rig_convert_points(x.c, p, 1, o, nullptr) == MIYURA_RIG_OK && o[0] == 1.0f && o[1] == 2.0f && o[2] == 3.0f);
    // 未设约定时转换报次序错误
    rs::Ctx y;
    CHECK(miyura_rig_convert_points(y.c, p, 1, o, nullptr) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(layout_and_element_type_combinations) {
    // 同一逻辑矩阵放进四种存储形式，输出逐位相同
    const std::vector<double> T = rot_z90(1.5, -2.25, 3.0);
    const std::vector<double> Tt = transpose(T);
    float ref[16];
    bool have_ref = false;
    for (int order = 0; order < 2; ++order)
        for (int elem = 0; elem < 2; ++elem) {
            rs::Ctx x;
            MiyuraRigHostConvention c = rs::identity_conv();
            c.matrix_order = order ? MIYURA_RIG_MATRIX_COLUMN_MAJOR : MIYURA_RIG_MATRIX_ROW_MAJOR;
            c.element_type = elem ? MIYURA_RIG_ELEMENT_FLOAT64 : MIYURA_RIG_ELEMENT_FLOAT32;
            CHECK(set_conv(x.c, c));
            const std::vector<double>& src = order ? Tt : T;
            float out[16];
            std::memset(out, 0xCD, sizeof out);
            MiyuraRigError e = new_err();
            if (elem) {
                CHECK(miyura_rig_convert_matrices(x.c, src.data(), 1, out, &e) == MIYURA_RIG_OK);
            } else {
                std::vector<float> f = to_f(src);
                CHECK(miyura_rig_convert_matrices(x.c, f.data(), 1, out, &e) == MIYURA_RIG_OK);
            }
            if (!have_ref) {
                std::memcpy(ref, out, sizeof ref);
                have_ref = true;
                // 同时核对数值：行主序、平移在 3、7、11
                CHECK(out[1] == -1.0f && out[4] == 1.0f && out[10] == 1.0f && out[3] == 1.5f && out[7] == -2.25f && out[11] == 3.0f);
                CHECK(out[0] == 0.0f && std::signbit(out[0]) == false);
                CHECK(out[12] == 0.0f && out[13] == 0.0f && out[14] == 0.0f && out[15] == 1.0f);
            }
            CHECK(std::memcmp(out, ref, sizeof ref) == 0);
        }
}

TEST(left_handed_conjugation_and_units) {
    // UE5 预置：左手、Z 向上、厘米、double、列主序（行向量约定的行主序存储）
    rs::Ctx x;
    MiyuraRigHostConvention ue;
    std::memset(&ue, 0, sizeof ue);
    ue.struct_size = sizeof ue;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_UE5, &ue) == MIYURA_RIG_OK);
    CHECK(ue.unit_scale == 0.01 && ue.element_type == MIYURA_RIG_ELEMENT_FLOAT64 && ue.quat_order == MIYURA_RIG_QUAT_XYZW &&
          ue.output_rotation_ref == MIYURA_RIG_OUTPUT_REL_PARENT_POSE && ue.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR);
    // det(S) = -1
    double ds = ue.axis_map[0] * (ue.axis_map[4] * ue.axis_map[8] - ue.axis_map[5] * ue.axis_map[7]) -
                ue.axis_map[1] * (ue.axis_map[3] * ue.axis_map[8] - ue.axis_map[5] * ue.axis_map[6]) +
                ue.axis_map[2] * (ue.axis_map[3] * ue.axis_map[7] - ue.axis_map[4] * ue.axis_map[6]);
    CHECK(ds == -1.0);
    CHECK(set_conv(x.c, ue));

    // 宿主绕 Z 转 90 度、平移 (100,200,300) cm：双侧共轭后 R' = [[0,0,-1],[0,1,0],[1,0,0]]，t' = 0.01 * (x, z, y)
    std::vector<double> T = transpose(rot_z90(100, 200, 300));
    float o[16];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_convert_matrices(x.c, T.data(), 1, o, &e) == MIYURA_RIG_OK);
    const float want[16] = {0, 0, -1, static_cast<float>(100.0 * 0.01), 0, 1, 0, static_cast<float>(300.0 * 0.01),
                            1, 0, 0,  static_cast<float>(200.0 * 0.01), 0, 0, 0, 1};
    CHECK(std::memcmp(o, want, sizeof o) == 0);
    CHECK(det3(o) > 0.0f);  // 真旋转经双侧共轭仍是真旋转
    // 单侧乘反射会翻转行列式；而宿主镜像矩阵（det < 0）经共轭仍是镜像 -> 报错，不静默修补
    std::vector<double> mir = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 0, 0, 0, 0, 1};
    float keep[16];
    std::memset(keep, 0x5A, sizeof keep);
    std::memcpy(o, keep, sizeof o);
    CHECK(miyura_rig_convert_matrices(x.c, mir.data(), 1, o, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_NON_RIGID && std::memcmp(o, keep, sizeof o) == 0);
    // 点：cm -> m 且轴重排
    double pts[3] = {100.0, 200.0, 300.0};
    float po[3];
    CHECK(miyura_rig_convert_points(x.c, pts, 1, po, &e) == MIYURA_RIG_OK);
    CHECK(po[0] == static_cast<float>(100.0 * 0.01) && po[1] == static_cast<float>(300.0 * 0.01) &&
          po[2] == static_cast<float>(200.0 * 0.01));

    // Blender 预置：Z 向上右手，米；Z 轴转 90 度 -> Y 轴转 90 度，点 (1,2,3) -> (1,3,-2)
    MiyuraRigHostConvention bl;
    std::memset(&bl, 0, sizeof bl);
    bl.struct_size = sizeof bl;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &bl) == MIYURA_RIG_OK);
    CHECK(bl.element_type == MIYURA_RIG_ELEMENT_FLOAT32 && bl.quat_order == MIYURA_RIG_QUAT_WXYZ &&
          bl.output_rotation_ref == MIYURA_RIG_OUTPUT_REL_OWN_REST && bl.bone_axis == MIYURA_RIG_AXIS_PLUS_Y && bl.unit_scale == 1.0);
    CHECK(set_conv(x.c, bl));
    std::vector<float> bt = to_f(transpose(rot_z90(1, 2, 3)));
    CHECK(miyura_rig_convert_matrices(x.c, bt.data(), 1, o, &e) == MIYURA_RIG_OK);
    const float bwant[16] = {0, 0, 1, 1, 0, 1, 0, 3, -1, 0, 0, -2, 0, 0, 0, 1};
    CHECK(std::memcmp(o, bwant, sizeof o) == 0);
    CHECK(det3(o) > 0.0f);
    MiyuraRigHostConvention none;
    std::memset(&none, 0, sizeof none);
    none.struct_size = sizeof none;
    CHECK(miyura_rig_get_host_preset(99, &none) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(single_rounding_in_double) {
    // 大世界坐标：厘米、double、参考原点。结果必须等于“double 下减原点、轴重排、乘单位后舍入一次”，
    // 而不等于“先舍入到 float 再变换”。
    rs::Ctx x;
    MiyuraRigHostConvention c = rs::identity_conv();
    c.unit_scale = 0.01;
    c.reference_origin[0] = 1234567.0;
    c.reference_origin[1] = -7654321.0;
    c.reference_origin[2] = 98765.0;
    const double lh[9] = {1, 0, 0, 0, 0, 1, 0, 1, 0};
    std::memcpy(c.axis_map, lh, sizeof lh);
    CHECK(set_conv(x.c, c));
    const double p[3] = {1234567.891, -7654321.123, 98765.456};

    // 期望：逐分量减原点（double），重排，乘 0.01（double），单次舍入
    const double d[3] = {p[0] - c.reference_origin[0], p[1] - c.reference_origin[1], p[2] - c.reference_origin[2]};
    const float want[3] = {static_cast<float>(d[0] * 0.01), static_cast<float>(d[2] * 0.01), static_cast<float>(d[1] * 0.01)};
    // 先舍入再变换（错误做法）
    const float naive[3] = {(static_cast<float>(p[0]) - static_cast<float>(c.reference_origin[0])) * 0.01f,
                            (static_cast<float>(p[2]) - static_cast<float>(c.reference_origin[2])) * 0.01f,
                            (static_cast<float>(p[1]) - static_cast<float>(c.reference_origin[1])) * 0.01f};
    CHECK(std::memcmp(want, naive, sizeof want) != 0);
    float o[3];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_convert_points(x.c, p, 1, o, &e) == MIYURA_RIG_OK);
    CHECK(std::memcmp(o, want, sizeof want) == 0);

    // 矩阵的平移分量走同一条路径
    std::vector<double> T = transpose({1, 0, 0, p[0], 0, 1, 0, p[1], 0, 0, 1, p[2], 0, 0, 0, 1});
    c.matrix_order = MIYURA_RIG_MATRIX_COLUMN_MAJOR;
    CHECK(set_conv(x.c, c));
    float m[16];
    CHECK(miyura_rig_convert_matrices(x.c, T.data(), 1, m, &e) == MIYURA_RIG_OK);
    CHECK(m[3] == want[0] && m[7] == want[1] && m[11] == want[2]);
    // 同一矩阵先转 float 再交给本库（float 宿主）：结果不同，证明 double 路径确实保留了精度
    c.element_type = MIYURA_RIG_ELEMENT_FLOAT32;
    CHECK(set_conv(x.c, c));
    std::vector<float> Tf = to_f(T);
    float m2[16];
    CHECK(miyura_rig_convert_matrices(x.c, Tf.data(), 1, m2, &e) == MIYURA_RIG_OK);
    CHECK(m2[3] != m[3] || m2[7] != m[7] || m2[11] != m[11]);
}

TEST(orthonormalization_and_rejections) {
    rs::Ctx x;
    MiyuraRigHostConvention c = rs::identity_conv();
    CHECK(set_conv(x.c, c));
    // 带缩放（2 倍）与轻微错切的旋转：输出正交归一、右手
    std::vector<double> T = {0, -2, 0.0003, 1, 2, 0, 0, 2, 0, 0, 2, 3, 0, 0, 0, 1};
    float o[16];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_convert_matrices(x.c, T.data(), 1, o, &e) == MIYURA_RIG_OK);
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float d = o[4 * 0 + i] * o[4 * 0 + j] + o[4 * 1 + i] * o[4 * 1 + j] + o[4 * 2 + i] * o[4 * 2 + j];
            CHECK(std::fabs(d - (i == j ? 1.0f : 0.0f)) < 1e-6f);
        }
    }
    CHECK(det3(o) > 0.0f);
    CHECK(o[3] == 1.0f && o[7] == 2.0f && o[11] == 3.0f);  // 平移不受缩放影响
    // 方法写明：第一列方向保持（x 轴不变）
    CHECK(std::fabs(o[0] - 0.0f) < 1e-6f && std::fabs(o[4] - 1.0f) < 1e-6f);
    // 宿主声明已是刚体：跳过正交化，原样通过
    c.flags = MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE;
    CHECK(set_conv(x.c, c));
    CHECK(miyura_rig_convert_matrices(x.c, T.data(), 1, o, &e) == MIYURA_RIG_OK);
    CHECK(o[1] == -2.0f && o[4] == 2.0f);
    c.flags = 0;
    CHECK(set_conv(x.c, c));

    // 拒绝：镜像、退化、底行不对、非有限；批量转换里 err 指出出错矩阵，且整体不写输出
    std::vector<double> mir = {-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<double> degen = {1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<double> badrow = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0.5, 1};
    std::vector<double> nan = {1, 0, 0, NAN, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<double> good = rot_z90(0, 0, 0);
    struct Case {
        const std::vector<double>* m;
        uint32_t code;
    } cases[] = {{&mir, MIYURA_RIG_CODE_NON_RIGID}, {&degen, MIYURA_RIG_CODE_NON_RIGID},
                 {&badrow, MIYURA_RIG_CODE_BAD_MATRIX}, {&nan, MIYURA_RIG_CODE_BAD_MATRIX}};
    for (const Case& cs : cases) {
        std::vector<double> two = good;
        two.insert(two.end(), cs.m->begin(), cs.m->end());
        float out[32];
        std::memset(out, 0x77, sizeof out);
        float keep[32];
        std::memcpy(keep, out, sizeof out);
        CHECK(miyura_rig_convert_matrices(x.c, two.data(), 2, out, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == cs.code && e.bone_index == 1);
        CHECK(std::memcmp(out, keep, sizeof out) == 0);
    }
    CHECK(miyura_rig_convert_matrices(x.c, nullptr, 1, o, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_convert_matrices(x.c, good.data(), 0, nullptr, &e) == MIYURA_RIG_OK);
}

TEST(skeleton_diag_bone_axis) {
    rs::Ctx x;
    x.conv_identity();
    rs::Synth s;
    int a = s.add("a", -1, 0, 0, 0, 0, 1, 0);
    s.add("b", a, 0, 1, 0, 0, 2, 0);
    s.add("zero", 1, 0, 2, 0, 0, 2, 0);
    x.skeleton(s);
    MiyuraRigSkeletonDiag d{};
    d.struct_size = sizeof d;
    CHECK(miyura_rig_query_skeleton_diag(x.c, &d) == MIYURA_RIG_OK);
    CHECK(d.bone_count == 3 && d.axis_mismatch_count == 0 && d.head_mismatch_count == 0 && d.zero_length_count == 1);
    CHECK(d.first_axis_mismatch == -1 && d.first_head_mismatch == -1);
    // 约定说骨段沿 +Y，而静止矩阵的 +X 沿骨段：两根非零骨都不一致
    MiyuraRigHostConvention c = rs::identity_conv();
    c.bone_axis = MIYURA_RIG_AXIS_PLUS_Y;
    CHECK(set_conv(x.c, c));
    x.skeleton(s);
    CHECK(miyura_rig_query_skeleton_diag(x.c, &d) == MIYURA_RIG_OK);
    CHECK(d.axis_mismatch_count == 2 && d.first_axis_mismatch == 0);
    // 头位置与矩阵平移不一致
    c.bone_axis = MIYURA_RIG_AXIS_PLUS_X;
    CHECK(set_conv(x.c, c));
    s.build();
    s.heads[3 * 1 + 1] += 0.01;
    CHECK(miyura_rig_load_skeleton(x.c, &s.desc, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_query_skeleton_diag(x.c, &d) == MIYURA_RIG_OK);
    CHECK(d.head_mismatch_count == 1 && d.first_head_mismatch == 1);
    // 约定变更后骨架作废
    CHECK(set_conv(x.c, c));
    CHECK(miyura_rig_query_skeleton_diag(x.c, &d) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(skeleton_convention_applies_to_positions) {
    // Blender 预置：骨架位置 (x, y, z-up) -> 权威 (x, z, -y)
    rs::Ctx x;
    MiyuraRigHostConvention bl;
    std::memset(&bl, 0, sizeof bl);
    bl.struct_size = sizeof bl;
    miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &bl);
    bl.element_type = MIYURA_RIG_ELEMENT_FLOAT64;
    CHECK(set_conv(x.c, bl));
    float m[16] = {};
    std::vector<double> I = transpose({1, 0, 0, 0.5, 0, 1, 0, 0.25, 0, 0, 1, 2, 0, 0, 0, 1});
    CHECK(miyura_rig_convert_matrices(x.c, I.data(), 1, m, nullptr) == MIYURA_RIG_OK);
    CHECK(m[3] == 0.5f && m[7] == 2.0f && m[11] == -0.25f);
}

TFW_MAIN()
