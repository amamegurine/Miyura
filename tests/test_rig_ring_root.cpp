// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// ROOT_EXIT 自动生成（colliders.cpp: mark_root_exit；builder.cpp 写入 ref_flags；core）与 改造。
// 闭合裙环（skirt 预设经 collect_skirt_rings 分环、>= 4 链、中段方位最大缝隙 <= 140°）四条件命中时输出 min_node = 1 + ROOT_EXIT，
// 从不输出裸 min_node = 1；一般规则：collision_mode == 2、非平面、min_node == 1、根点在体内、节点 1 不在体内 -> ROOT_EXIT。
// 骨架沿用分支 test_rig_ring_root.cpp 的合成裙环（只用几何，骨名不参与判定）。
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "tfw.h"

using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Shape {
    uint32_t shape;
    double x, y, z, r;
    double bx = 0, by = 0, bz = 0;  // 胶囊第二端点 / 平面法向
};
Shape sphere(double x, double y, double z, double r) { return {MIYURA_RIG_SHAPE_SPHERE, x, y, z, r}; }

struct RingScene {
    rs::Ctx x;
    rs::Synth s;

    template <class F>
    RingScene(const std::vector<double>& azimuths, double bone_len, int skirt_mode, F chain_geom, const std::vector<Shape>& shapes,
              bool mesh_fit = true, const char* skirt_radius = nullptr, const char* skirt_extra = nullptr) {
        x.conv_identity();
        x.load_rules_file();
        std::string pj = "{\"schema_version\":1,\"presets\":[";
        const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
        for (int i = 0; i < 7; ++i) {
            if (i) pj += ",";
            std::string po = rs::preset_obj(names[i], i == 0 ? skirt_mode : 0, 0.004, 1.2);
            if (i == 0 && skirt_radius) po.replace(po.find("\"collision_radius\":0.02"), 23, std::string("\"collision_radius\":") + skirt_radius);
            if (i == 0 && skirt_extra) po.insert(po.find('{') + 1, skirt_extra);  // 预设顶层附加键
            pj += po;
        }
        pj += "]}";
        x.load_presets(pj);
        s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = s.add("hips", 0, 0, 1.0, 0, 0, 1.2, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (size_t i = 0; i < azimuths.size(); ++i) {
            double h[3], d[3];
            chain_geom(azimuths[i], h, d);
            const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                const std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, d, bone_len);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * bone_len;
            }
        }
        x.skeleton(s);
        x.accept_suggestions();
        x.discover_group();
        std::vector<MiyuraRigColliderPrim> v;
        for (const Shape& sp : shapes) {
            MiyuraRigColliderPrim p;
            std::memset(&p, 0, sizeof p);
            p.shape = sp.shape;
            p.bone_a = 0;
            p.bone_b = sp.shape == MIYURA_RIG_SHAPE_CAPSULE ? 0u : MIYURA_RIG_BONE_NONE;
            p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
            p.radius = sp.r;
            p.point_a[0] = sp.x;
            p.point_a[1] = sp.y;
            p.point_a[2] = sp.z;
            p.point_b[0] = sp.bx;
            p.point_b[1] = sp.by;
            p.point_b[2] = sp.bz;
            v.push_back(p);
        }
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_collider_prims(x.c, v.data(), static_cast<uint32_t>(v.size()), &e) == MIYURA_RIG_OK);
        if (mesh_fit)
            for (miyura_rig::Prim& p : x.c->model.prims) {  // 网格拟合体：fit_radius = 给定半径（只有拟合体的判定半径比跳过判据大）
                if (p.shape == MIYURA_RIG_SHAPE_PLANE) continue;
                p.source = MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT;
                p.fit_radius = p.radius;
            }
        MiyuraRigSelectOptions o{};
        o.struct_size = sizeof o;
        MiyuraRigError e2 = new_err();
        CHECK(miyura_rig_select_colliders(x.c, &o, &e2) == MIYURA_RIG_OK);
    }
    const miyura_rig::SelEntry& ent(uint32_t chain, uint32_t prim) const { return x.c->model.sel[chain].entries[prim]; }
    uint32_t min_node(uint32_t chain, uint32_t prim) const { return ent(chain, prim).min_node; }
    uint32_t root_exit(uint32_t chain, uint32_t prim) const { return ent(chain, prim).root_exit; }
    uint32_t status(uint32_t chain, uint32_t prim) const { return ent(chain, prim).status; }
    const miyura_rig::BuiltModel& build(uint32_t flags) {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = flags;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(x.c, &bo, &e) == MIYURA_RIG_OK);
        const miyura_rig::BuiltModel& m = *x.c->model.built;
        miyura_rig::sync_core_desc(m);
        return m;
    }
};

std::vector<double> ring4() { return {0.0, 0.5 * kPi, kPi, 1.5 * kPi}; }
std::vector<double> arc4() { return {0.0, kPi / 6.0, kPi / 3.0, kPi / 2.0}; }  // 只覆盖 90°：不是闭合环

void geom_flare(double a, double h[3], double d[3]) {  // 链朝下轻微外张，根在 ρ = 0.25、y = 1.0
    h[0] = 0.25 * std::cos(a); h[1] = 1.0; h[2] = 0.25 * std::sin(a);
    d[0] = 0.25 * std::cos(a); d[1] = -1.0; d[2] = 0.25 * std::sin(a);
}
void geom_vertical(double a, double h[3], double d[3]) {  // 链竖直向下，根在 ρ = 0.3、y = 1.0
    h[0] = 0.3 * std::cos(a); h[1] = 1.0; h[2] = 0.3 * std::sin(a);
    d[0] = 0; d[1] = -1.0; d[2] = 0;
}
void geom_inward(double a, double h[3], double d[3]) {  // 链水平向内，首游离点贴近球心
    h[0] = 0.25 * std::cos(a); h[1] = 1.0; h[2] = 0.25 * std::sin(a);
    d[0] = -std::cos(a); d[1] = 0.0; d[2] = -std::sin(a);
}

uint32_t count_flags(const miyura_rig::BuiltModel& m) {
    uint32_t n = 0;
    for (const auto& v : m.ref_flags)
        for (uint8_t f : v) n += (f & MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT) ? 1u : 0u;
    return n;
}
uint32_t count_min1(const miyura_rig::BuiltModel& m) {
    uint32_t n = 0;
    for (const auto& v : m.min_node)
        for (uint8_t k : v) n += k == 1u ? 1u : 0u;
    return n;
}

}  // namespace

// 根点嵌在躯干球里、首游离点在外：深埋前缀判据已给 min_node = 1 -> 一般规则置 ROOT_EXIT（四链）；构建写入核心描述，关闭位只去掉 ROOT_EXIT
TEST(ring_root_embedded_hits_all_four_with_root_exit) {
    RingScene sc(ring4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.32)});
    CHECK(sc.x.chain_count() == 4u);
    for (uint32_t c = 0; c < 4; ++c) {
        CHECK(sc.status(c, 0) == MIYURA_RIG_SEL_KEPT);
        CHECK(sc.min_node(c, 0) == 1u);
        CHECK(sc.root_exit(c, 0) == 1u);
    }
    const miyura_rig::BuiltModel& m = sc.build(0u);
    CHECK(count_flags(m) == 4u && count_min1(m) == 4u);
    for (const MiyuraChainDescEx& cx : m.chains_ex) {
        CHECK(cx.primary_collider_ref_flags != nullptr && cx.primary_collider_min_node != nullptr);
        if (cx.primary_collider_ref_flags) CHECK(cx.primary_collider_ref_flags[0] == MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT);
        if (cx.primary_collider_min_node) CHECK(cx.primary_collider_min_node[0] == 1u);
    }
    const miyura_rig::BuiltModel& m2 = sc.build(MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT);
    CHECK(count_flags(m2) == 0u && count_min1(m2) == 4u);
    for (const MiyuraChainDescEx& cx : m2.chains_ex) CHECK(cx.primary_collider_ref_flags == nullptr);
}

// 预设 auto_root_exit = 0：同几何不置 ROOT_EXIT（深埋判据给的 min_node = 1 不变）；build_hinge_yield = 0：构建位 1024 不叠到该链，
// 4096 照常；两键导出只写 0、往返保持；越界拒收
TEST(ring_root_preset_opt_out_root_exit_and_hinge_yield) {
    const uint32_t bf = MIYURA_RIG_BUILD_HINGE_YIELD | MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP;
    RingScene on(ring4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.32)});
    const miyura_rig::BuiltModel& m1 = on.build(bf);
    CHECK(count_flags(m1) == 4u);
    for (uint32_t f : m1.chain_flags)
        CHECK((f & MIYURA_CHAIN_FLAG_HINGE_YIELD) != 0u && (f & MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP) != 0u);
    RingScene off(ring4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.32)}, true, nullptr,
                  "\"auto_root_exit\":0,\"build_hinge_yield\":0,");
    CHECK(off.x.chain_count() == 4u);
    for (uint32_t c = 0; c < 4; ++c) CHECK(off.min_node(c, 0) == 1u && off.root_exit(c, 0) == 0u);
    const miyura_rig::BuiltModel& m2 = off.build(bf);
    CHECK(count_flags(m2) == 0u && count_min1(m2) == 4u);
    for (uint32_t f : m2.chain_flags)
        CHECK((f & MIYURA_CHAIN_FLAG_HINGE_YIELD) == 0u && (f & MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP) != 0u);
    // 导出往返：只写 0，未写的预设不出现该键
    size_t n = 0;
    miyura_rig_export_presets(off.x.c, nullptr, 0, &n);
    std::vector<char> buf(n + 1);
    CHECK(miyura_rig_export_presets(off.x.c, buf.data(), buf.size(), &n) == MIYURA_RIG_OK);
    const std::string ex(buf.data(), n);
    CHECK(ex.find("\"auto_root_exit\":0") != std::string::npos && ex.find("\"build_hinge_yield\":0") != std::string::npos);
    CHECK(ex.find("\"auto_root_exit\":1") == std::string::npos);
    rs::Ctx y;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_presets(y.c, ex.data(), ex.size(), &e) == MIYURA_RIG_OK);
    std::string bad = ex;
    bad.replace(bad.find("\"auto_root_exit\":0"), 18, "\"auto_root_exit\":2");
    MiyuraRigError e2 = new_err();
    CHECK(miyura_rig_load_presets(y.c, bad.data(), bad.size(), &e2) != MIYURA_RIG_OK && e2.code == miyura_rig::CODE_OUT_OF_RANGE);
}

// 闭合裙环四条件（改造）：节点半径曲线根细（5 mm）首游离点粗（约 5 cm），根点只在 R = r_1 + r_c 内 -> 深埋判据不抬、环规则抬：
// min_node 0 -> 1 且 ROOT_EXIT（记 2）；关闭自动 ROOT_EXIT 时 min_node 还原为 0，绝不出裸 min_node = 1。开弧同几何不抬。
TEST(ring_rule_lifts_min_node_only_with_root_exit) {
    const char* rad = "{\"keys\":[[0,0.005],[0.34,0.05],[1,0.05]]}";
    RingScene sc(ring4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.22)}, false, rad);
    CHECK(sc.x.chain_count() == 4u);
    uint32_t lifted = 0;
    for (uint32_t c = 0; c < 4; ++c) {
        CHECK(sc.status(c, 0) == MIYURA_RIG_SEL_KEPT);
        if (sc.root_exit(c, 0) == 2u) ++lifted;
        CHECK(sc.min_node(c, 0) == (sc.root_exit(c, 0) ? 1u : 0u));  // 抬升与 ROOT_EXIT 成对
    }
    CHECK(lifted == 4u);
    const miyura_rig::BuiltModel& m = sc.build(0u);
    CHECK(count_flags(m) == 4u && count_min1(m) == 4u);
    const miyura_rig::BuiltModel& m2 = sc.build(MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT);
    CHECK(count_flags(m2) == 0u && count_min1(m2) == 0u);
    for (const MiyuraChainDescEx& cx : m2.chains_ex) {
        CHECK(cx.primary_collider_ref_flags == nullptr);
        CHECK(cx.primary_collider_min_node == nullptr);
    }
    RingScene arc(arc4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.22)}, false, rad);
    for (uint32_t c = 0; c < 4; ++c) CHECK(arc.min_node(c, 0) == 0u && arc.root_exit(c, 0) == 0u);
}

// 长弦跨体：根点与首游离点都在球外 -> 根点不在体内，不置 ROOT_EXIT
TEST(ring_root_long_chord_root_outside_does_not_hit) {
    std::vector<Shape> sp;
    for (double a : ring4()) sp.push_back(sphere(0.21 * std::cos(a), 0.85, 0.21 * std::sin(a), 0.10));
    RingScene sc(ring4(), 0.3, 2, geom_vertical, sp);
    CHECK(sc.x.chain_count() == 4u);
    for (uint32_t c = 0; c < 4; ++c)
        for (uint32_t p = 0; p < 4; ++p) {
            CHECK(sc.status(c, p) == MIYURA_RIG_SEL_KEPT);
            CHECK(sc.root_exit(c, p) == 0u);  // min_node 由既有深埋 / 段判据决定，本条不动
        }
    CHECK(count_flags(sc.build(0u)) == 0u);
}

// 首游离点也在体内 -> 不命中
TEST(ring_root_first_free_point_also_inside_does_not_hit) {
    RingScene sc(ring4(), 0.09, 2, geom_inward, {sphere(0.0, 1.0, 0.0, 0.30)});
    for (uint32_t c = 0; c < 4; ++c) CHECK(sc.root_exit(c, 0) == 0u);  // 深埋整链时该体被预检剔除，亦不置位
    CHECK(count_flags(sc.build(0u)) == 0u);
}

// 间隙为正（远处的大腿式碰撞体）-> 不命中
TEST(ring_root_positive_gap_does_not_hit) {
    RingScene sc(ring4(), 0.3, 2, geom_vertical, {sphere(0.0, 0.85, 0.0, 0.10)});
    for (uint32_t c = 0; c < 4; ++c) CHECK(sc.min_node(c, 0) == 0u && sc.root_exit(c, 0) == 0u);
}

// 不是闭合环（90° 弧）：深埋判据已给 min_node = 1 时一般规则照样置位（记 1，非环抬升）
TEST(open_arc_general_rule_only) {
    RingScene sc(arc4(), 0.1, 2, geom_flare, {sphere(0.0, 1.0, 0.0, 0.32)});
    CHECK(sc.x.chain_count() == 4u);
    for (uint32_t c = 0; c < 4; ++c) CHECK(sc.min_node(c, 0) == 1u && sc.root_exit(c, 0) == 1u);
}

// collision_mode = 1（start_i == 2，根段从不参与 D）-> 不置位
TEST(ring_root_collision_mode_1_does_not_hit) {
    RingScene sc(ring4(), 0.1, 1, geom_flare, {sphere(0.0, 1.0, 0.0, 0.32)});
    for (uint32_t c = 0; c < 4; ++c) CHECK(sc.root_exit(c, 0) == 0u);
    CHECK(count_flags(sc.build(0u)) == 0u);
}

// 每链一只球、根点嵌入、首游离点在外 -> 只命中自己那只
TEST(ring_root_hits_own_sphere_only) {
    std::vector<Shape> sp;
    for (double a : ring4()) sp.push_back(sphere(0.2 * std::cos(a), 1.0, 0.2 * std::sin(a), 0.12));
    RingScene sc(ring4(), 0.3, 2, geom_vertical, sp);
    CHECK(sc.x.chain_count() == 4u);
    for (uint32_t c = 0; c < 4; ++c)
        for (uint32_t p = 0; p < 4; ++p) {
            CHECK(sc.status(c, p) == MIYURA_RIG_SEL_KEPT);
            CHECK(sc.min_node(c, p) == (c == p ? 1u : 0u));
            CHECK((sc.root_exit(c, p) != 0u) == (c == p));
        }
}

// 一般规则 (A)：非环（开弧）、非拟合体、根点深埋（跳过判据直接给 min_node = 1）、首游离点在外 -> ROOT_EXIT = 1，min_node 不动
TEST(root_exit_general_rule_on_embedded_root) {
    std::vector<Shape> sp;
    for (double a : arc4()) sp.push_back(sphere(0.28 * std::cos(a), 1.0, 0.28 * std::sin(a), 0.05));  // 根点距球心 2 cm（正好在球心属退化不命中）
    RingScene sc(arc4(), 0.3, 2, geom_vertical, sp, /*mesh_fit=*/false);
    for (uint32_t c = 0; c < 4; ++c)
        for (uint32_t p = 0; p < 4; ++p) {
            if (sc.status(c, p) != MIYURA_RIG_SEL_KEPT) continue;
            CHECK(sc.min_node(c, p) == (c == p ? 1u : 0u));
            CHECK(sc.root_exit(c, p) == (c == p ? 1u : 0u));
        }
    const miyura_rig::BuiltModel& m = sc.build(0u);
    CHECK(count_flags(m) == 4u && count_min1(m) == 4u);
    const miyura_rig::BuiltModel& m2 = sc.build(MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT);  // 关闭：只去掉位，一般规则的 min_node = 1 原本就有
    CHECK(count_flags(m2) == 0u && count_min1(m2) == 4u);
}

// 一般规则在 collision_mode = 1 下不生效
TEST(root_exit_general_rule_mode_1_off) {
    std::vector<Shape> sp;
    for (double a : arc4()) sp.push_back(sphere(0.28 * std::cos(a), 1.0, 0.28 * std::sin(a), 0.05));  // 根点距球心 2 cm（正好在球心属退化不命中）
    RingScene sc(arc4(), 0.3, 1, geom_vertical, sp, false);
    for (uint32_t c = 0; c < 4; ++c)
        for (uint32_t p = 0; p < 4; ++p) CHECK(sc.root_exit(c, p) == 0u);
}

// 胶囊同样适用（形状 2）；平面（形状 3）从不置 ROOT_EXIT，也不被环规则抬 min_node
TEST(root_exit_capsule_yes_plane_never) {
    Shape cap{MIYURA_RIG_SHAPE_CAPSULE, 0.0, 0.95, 0.0, 0.32, 0.0, 1.05, 0.0};
    Shape pl{MIYURA_RIG_SHAPE_PLANE, 0.0, 0.98, 0.0, 0.0, 0.0, -1.0, 0.0};  // y = 0.98，法向 -Y：根点（y = 1.0）在“体内”一侧
    RingScene sc(ring4(), 0.1, 2, geom_flare, {cap, pl});
    for (uint32_t c = 0; c < 4; ++c) {
        CHECK(sc.status(c, 0) == MIYURA_RIG_SEL_KEPT);
        CHECK(sc.min_node(c, 0) == 1u && sc.root_exit(c, 0) != 0u);
        CHECK(sc.root_exit(c, 1) == 0u);
    }
    const miyura_rig::BuiltModel& m = sc.build(0u);
    for (size_t mi = 0; mi < m.ref_flags.size(); ++mi)
        for (size_t k = 0; k < m.ref_flags[mi].size(); ++k)
            if (k < m.prim[mi].size() && m.prim[mi][k].type == MIYURA_COLLIDER_PLANE) CHECK(m.ref_flags[mi][k] == 0u);
}

TFW_MAIN()
