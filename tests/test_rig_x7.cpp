// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X7 平滑椭圆锥：静止居中（rigext_x7.cpp assemble：center_k = rest.theta_k + offset_k）与
// hinge_radial -> X7 径向换算（改写第 2 版四半轴：skirt 56:1 也生成，静姿零偏压）。
// 合成场景：Hips 下 6 串折弯裙链（每串 3 骨、逐骨外张加大，静止铰链角非零），只用几何，骨名不参与判定。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kPiF = 3.14159274f;

// skirt 预设：preset_obj（collision_mode 2）后追加 skirt_extra（如 hinge_radial、extensions）
std::string presets(const std::string& skirt_extra) {
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        std::string o = rs::preset_obj(names[i], i == 0 ? 2 : 0, 0.004, 1.2);
        if (i == 0 && !skirt_extra.empty()) {
            o.pop_back();
            o += "," + skirt_extra + "}";
        }
        s += o;
    }
    return s + "]}";
}

struct Bent {
    rs::Ctx x;
    rs::Synth s;
    explicit Bent(const std::string& pj, uint32_t build_flags = MIYURA_RIG_BUILD_DISABLE_AUTO_X9) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(pj);
        s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = s.add("hips", 0, 0, 1.0, 0, 0, 1.2, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 6; ++i) {
            const double a = 2.0 * kPi * i / 6.0;
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                const double fl = 0.15 + 0.25 * k;  // 逐骨外张加大：节点 1、2 的静止铰链角非零
                const double d[3] = {fl * std::cos(a), -1.0, fl * std::sin(a)};
                const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
                const std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        x.skeleton(s);
        x.accept_suggestions();
        x.discover_group();
        MiyuraRigColliderPrim far;  // 选择要求先设原语：放一个远处的球
        std::memset(&far, 0, sizeof far);
        far.shape = MIYURA_RIG_SHAPE_SPHERE;
        far.bone_a = 0;
        far.bone_b = MIYURA_RIG_BONE_NONE;
        far.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        far.radius = 0.05;
        far.point_a[1] = 3.0;
        MiyuraRigError pe = new_err();
        CHECK(miyura_rig_set_collider_prims(x.c, &far, 1, &pe) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = build_flags;
        e = new_err();
        st = miyura_rig_build_model(x.c, &bo, &e);
        err = e;
    }
    MiyuraRigStatus st = MIYURA_RIG_OK;
    MiyuraRigError err{};
    const miyura_rig::BuiltModel& m() const { return *x.c->model.built; }
    const std::vector<uint8_t>* x7() const {
        for (const auto& b : m().ext_blocks)
            if (b.id == 7u) return &b.bytes;
        return nullptr;
    }
};

float rec(const std::vector<uint8_t>& b, uint32_t j, uint32_t f) {
    float v;
    std::memcpy(&v, &b[12 + 20 * static_cast<size_t>(j) + 4 * f], 4);
    return v;
}
float centered(float th, float off) {
    return static_cast<float>(std::min(static_cast<double>(kPiF), std::max(-static_cast<double>(kPiF), static_cast<double>(th) + off)));
}

std::string export_text(MiyuraRigContext* c) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    size_t n = 0;
    CHECK(miyura_rig_export_asset(c, &o, nullptr, 0, &n, &e) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_asset(c, &o, buf.data(), buf.size(), &n, &e) == MIYURA_RIG_OK);
    return std::string(buf.data(), n);
}

}  // namespace

// 预设 center 为相对静止角的偏移；写出 = 静止角 + 偏移（偏移 0 时恰为静止角，静姿 d = 0 零偏压）
TEST(x7_center_is_rest_angle_plus_offset) {
    Bent b(presets("\"extensions\":{\"x7\":{\"center_0\":0.05,\"center_1\":0,\"semi_axis_0\":0.2,\"semi_axis_1\":0.3,\"soft_margin\":0.1}}"));
    CHECK(b.st == MIYURA_RIG_OK);
    const std::vector<uint8_t>* blk = b.x7();
    CHECK(blk != nullptr);
    if (!blk) return;
    bool nonzero_rest = false;
    uint32_t j = 0;
    for (uint32_t mi = 0; mi < b.m().layout.size(); ++mi) {
        const uint32_t N = b.m().layout[mi].node_count;
        for (uint32_t i = 1; i < N; ++i, ++j) {
            const float t0 = b.m().rest_theta0[mi][i], t1 = b.m().rest_theta1[mi][i];
            if (std::fabs(t0) > 1e-3f || std::fabs(t1) > 1e-3f) nonzero_rest = true;
            CHECK(rec(*blk, j, 0) == centered(t0, 0.05f));
            CHECK(rec(*blk, j, 1) == t1);  // 偏移 0：逐位等于静止角
            CHECK(rec(*blk, j, 2) == 0.2f && rec(*blk, j, 3) == 0.3f && rec(*blk, j, 4) == 0.1f);
        }
    }
    CHECK(nonzero_rest);  // 场景确有非零静止角，居中才有意义
}

// 资产直接读入保留原块，不二次叠加静止角；再导出逐字节一致
TEST(x7_asset_roundtrip_no_double_offset) {
    Bent b(presets("\"extensions\":{\"x7\":{\"center_0\":0.05,\"semi_axis_0\":0.2,\"semi_axis_1\":0.3}}"));
    CHECK(b.st == MIYURA_RIG_OK && b.x7());
    if (!b.x7()) return;
    const std::vector<uint8_t> orig = *b.x7();
    const std::string text = export_text(b.x.c);
    rs::Ctx y;  // 资产模式：只需同一宿主约定与骨架
    y.conv_identity();
    y.skeleton(b.s);
    MiyuraRigAssetImportOptions o{};
    CHECK(miyura_rig_asset_import_options_default(&o) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    const MiyuraRigStatus ls = miyura_rig_load_asset(y.c, text.data(), text.size(), &o, &e);
    if (ls != MIYURA_RIG_OK) std::fprintf(stderr, "    load_asset %d code %u path %s msg %s\n", static_cast<int>(ls), e.code, e.path, e.message);
    CHECK(ls == MIYURA_RIG_OK);
    const miyura_rig::BuiltModel* im = y.c->model.built.get();
    CHECK(im != nullptr);
    if (!im) return;
    const std::vector<uint8_t>* got = nullptr;
    for (const auto& bl : im->ext_blocks)
        if (bl.id == 7u) got = &bl.bytes;
    CHECK(got && *got == orig);
    CHECK(export_text(y.c) == text);
}

// 径向换算改写 X7 第 2 版：a0_neg = a0_pos = tangent、a1_neg = inward、a1_pos = outward、soft = 0.15、中心 = 静止角
uint32_t u32at(const std::vector<uint8_t>& b, size_t o) {
    uint32_t v;
    std::memcpy(&v, &b[o], 4);
    return v;
}
float rec2(const std::vector<uint8_t>& b, uint32_t j, uint32_t f) {
    const uint32_t C = u32at(b, 4);
    float v;
    std::memcpy(&v, &b[16 + 4 * static_cast<size_t>(C) + 28 * static_cast<size_t>(j) + 4 * f], 4);
    return v;
}
const miyura_rig::BuiltModel::ExtBlockOut* x7blk(const Bent& b) {
    for (const auto& bl : b.m().ext_blocks)
        if (bl.id == 7u) return &bl;
    return nullptr;
}
void check_radial_v2(const Bent& b, float in, float out, float tan) {
    const auto* bl = x7blk(b);
    CHECK(bl != nullptr);
    if (!bl) return;
    CHECK(bl->version == 2u);
    const uint32_t M = static_cast<uint32_t>(b.m().layout.size());
    CHECK(u32at(bl->bytes, 4) == M && u32at(bl->bytes, 8) == 0u && u32at(bl->bytes, 12) == 0u);
    uint32_t j = 0;
    for (uint32_t mi = 0; mi < M; ++mi) {
        CHECK(b.m().has_radial[mi] == 1u && u32at(bl->bytes, 16 + 4 * mi) == mi);
        for (uint32_t i = 1; i < b.m().layout[mi].node_count; ++i, ++j) {
            CHECK(rec2(bl->bytes, j, 0) == b.m().rest_theta0[mi][i]);  // 中心 = 静止角：静姿 d = 0，零偏压
            CHECK(rec2(bl->bytes, j, 1) == b.m().rest_theta1[mi][i]);
            CHECK(rec2(bl->bytes, j, 2) == tan && rec2(bl->bytes, j, 3) == tan);
            CHECK(rec2(bl->bytes, j, 4) == in && rec2(bl->bytes, j, 5) == out);
            CHECK(rec2(bl->bytes, j, 6) == 0.15f);
        }
    }
    CHECK(bl->bytes.size() == 16u + 4u * M + 28u * j);
}

TEST(x7_radial_auto_v2_asymmetric_skirt) {
    Bent skirt(presets("\"hinge_radial\":{\"inward\":0.015,\"outward\":0.85,\"tangent\":0.35}"));
    CHECK(skirt.st == MIYURA_RIG_OK);
    check_radial_v2(skirt, 0.015f, 0.85f, 0.35f);
}

TEST(x7_radial_auto_v2_near_symmetric_and_invalid) {
    Bent b(presets("\"hinge_radial\":{\"inward\":0.3,\"outward\":0.5,\"tangent\":0.35}"));
    CHECK(b.st == MIYURA_RIG_OK);
    check_radial_v2(b, 0.3f, 0.5f, 0.35f);
    Bent zero(presets("\"hinge_radial\":{\"inward\":0,\"outward\":0,\"tangent\":0.35}"));
    CHECK(zero.st == MIYURA_RIG_OK && zero.x7() == nullptr);  // 半轴越界（< 1e-6）：不生成
}

// 预设显式负侧半轴 -> 第 2 版；负侧缺省（-1）取正侧
TEST(x7_explicit_neg_axis_writes_v2) {
    Bent b(presets("\"extensions\":{\"x7\":{\"semi_axis_0\":0.2,\"semi_axis_1\":0.6,\"semi_axis_1_neg\":0.05,\"soft_margin\":0.1}}"));
    CHECK(b.st == MIYURA_RIG_OK);
    const auto* bl = x7blk(b);
    CHECK(bl && bl->version == 2u);
    if (!bl) return;
    CHECK(rec2(bl->bytes, 0, 2) == 0.2f && rec2(bl->bytes, 0, 3) == 0.2f);
    CHECK(rec2(bl->bytes, 0, 4) == 0.05f && rec2(bl->bytes, 0, 5) == 0.6f && rec2(bl->bytes, 0, 6) == 0.1f);
    CHECK(rec2(bl->bytes, 0, 1) == b.m().rest_theta1[0][1]);
}

// 预设显式配置 X7 时以预设为准（不叠自动值）；显式全禁用（semi -1）则无块
TEST(x7_explicit_preset_overrides_radial_auto) {
    Bent b(presets("\"hinge_radial\":{\"inward\":0.3,\"outward\":0.5,\"tangent\":0.35},"
                   "\"extensions\":{\"x7\":{\"semi_axis_0\":0.1,\"semi_axis_1\":0.12}}"));
    CHECK(b.st == MIYURA_RIG_OK && b.x7());
    if (b.x7()) {
        CHECK(rec(*b.x7(), 0, 2) == 0.1f && rec(*b.x7(), 0, 3) == 0.12f);
        CHECK(rec(*b.x7(), 0, 1) == b.m().rest_theta1[0][1]);  // 偏移缺省 0
    }
    Bent off(presets("\"hinge_radial\":{\"inward\":0.3,\"outward\":0.5,\"tangent\":0.35},"
                     "\"extensions\":{\"x7\":{\"semi_axis_0\":-1,\"semi_axis_1\":-1}}"));
    CHECK(off.st == MIYURA_RIG_OK && off.x7() == nullptr);
}

// X4 geom_keep 与同链 X7 v2 互斥：开 geom_keep 的链不自动生成 X7，构建不因自动值报 0x0064
TEST(x7_radial_auto_yields_to_x4_geom_keep) {
    Bent b(presets("\"hinge_radial\":{\"inward\":0.3,\"outward\":0.5,\"tangent\":0.35},\"extensions\":{\"x4\":{\"geom_keep\":1}}"));
    CHECK(b.st == MIYURA_RIG_OK);
    CHECK(b.x7() == nullptr);
}

TFW_MAIN()
