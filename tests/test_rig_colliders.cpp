// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 碰撞体：原语转换（轴映射、单位、盒角重排、平面法向）、按链选择（掩码、自身骨、锚点、空结果如实报告、
// 63 截断与平局）、初始穿插预检（报告与自动排除）。
#include <cmath>
#include <cstring>
#include <set>
#include <utility>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigmodel.h"

using rs::new_err;

namespace {

MiyuraRigColliderPrim sphere(uint32_t bone, double x, double y, double z, double r, uint32_t group = MIYURA_RIG_GROUP_UNSPECIFIED,
                             uint32_t mask = 0) {
    MiyuraRigColliderPrim p;
    std::memset(&p, 0, sizeof p);
    p.shape = MIYURA_RIG_SHAPE_SPHERE;
    p.bone_a = bone;
    p.bone_b = MIYURA_RIG_BONE_NONE;
    p.group = group;
    p.ignore_mask = mask;
    p.radius = r;
    p.point_a[0] = x;
    p.point_a[1] = y;
    p.point_a[2] = z;
    return p;
}

// 场景：bone 0 "ref"（世界对齐，局部坐标 = 世界坐标）；bone 1 "body"（锚点）；skirt_1..3 挂在 body 下垂
struct Scene {
    rs::Ctx x;
    rs::Synth s;
    Scene(bool with_chain_group = false, uint32_t group = 0, uint32_t mask = 0) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::test_presets_json());
        s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        s.add("body", 0, 0, 1, 0, 0, 1.2, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double dn[3] = {0, -1, 0};
        double h[3] = {0.3, 1.0, 0};
        int p = 1;
        for (int i = 0; i < 3; ++i) {
            std::string nm = "skirt_" + std::to_string(i + 1);
            p = s.add_dir(nm.c_str(), p, h, dn, 0.1);
            h[1] -= 0.1;
        }
        x.skeleton(s);
        MiyuraRigCandidate c[3];
        for (uint32_t i = 0; i < 3; ++i) {
            std::memset(&c[i], 0, sizeof c[i]);
            c[i].bone = 2 + i;
            c[i].group = (with_chain_group && i == 0) ? group : MIYURA_RIG_GROUP_UNSPECIFIED;
            c[i].ignore_mask = (with_chain_group && i == 0) ? mask : 0;
        }
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_candidates(x.c, c, 3, &e) == MIYURA_RIG_OK);
        x.discover_group();
    }
    bool set_prims(const std::vector<MiyuraRigColliderPrim>& v, MiyuraRigError* e = nullptr) {
        MiyuraRigError local = new_err();
        return miyura_rig_set_collider_prims(x.c, v.data(), static_cast<uint32_t>(v.size()), e ? e : &local) == MIYURA_RIG_OK;
    }
    void select(uint32_t flags) {
        MiyuraRigSelectOptions o{};
        o.struct_size = sizeof o;
        o.flags = flags;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_select_colliders(x.c, &o, &e) == MIYURA_RIG_OK);
    }
    std::vector<MiyuraRigSelectionEntry> entries(uint32_t chain = 0) {
        size_t n = 0;
        miyura_rig_get_selection_entries(x.c, chain, nullptr, 0, &n);
        std::vector<MiyuraRigSelectionEntry> v(n);
        if (n) CHECK(miyura_rig_get_selection_entries(x.c, chain, v.data(), v.size(), &n) == MIYURA_RIG_OK);
        return v;
    }
    MiyuraRigSelectionInfo info(uint32_t chain = 0) {
        MiyuraRigSelectionInfo i{};
        i.struct_size = sizeof i;
        CHECK(miyura_rig_get_selection_info(x.c, chain, &i) == MIYURA_RIG_OK);
        return i;
    }
};

}  // namespace

TEST(conversion_axes_units_and_reordering) {
    using namespace miyura_rig;
    // Blender 式：权威 (x, z, -y)，单位 0.01
    MiyuraRigHostConvention hc = rs::identity_conv();
    const double S[9] = {1, 0, 0, 0, 0, 1, 0, -1, 0};
    std::memcpy(hc.axis_map, S, sizeof S);
    hc.unit_scale = 0.01;
    HostConvention conv;
    Error e;
    CHECK(make_host_convention(hc, conv, e));
    Skeleton sk;
    sk.bones.resize(2);
    std::vector<MiyuraRigColliderPrim> in(5);
    std::memset(in.data(), 0, in.size() * sizeof in[0]);
    in[0] = sphere(0, 100, 200, 300, 50);
    in[0].point_b[0] = -7.0;  // 球的 point_b 不参与计算：转换后必须是 +0
    in[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
    in[1].bone_a = 0;
    in[1].bone_b = 1;
    in[1].group = 3;
    in[1].ignore_mask = 0x00F0;
    in[1].radius = 10;
    in[1].point_a[0] = 1;
    in[1].point_a[1] = 2;
    in[1].point_a[2] = 3;
    in[1].point_b[0] = 4;
    in[1].point_b[1] = 5;
    in[1].point_b[2] = 6;
    in[2].shape = MIYURA_RIG_SHAPE_PLANE;
    in[2].bone_a = 1;
    in[2].point_b[1] = 3.0;  // 法向 (0,3,0) -> 归一化 (0,1,0) -> 权威 (0,0,-1)
    in[3].shape = MIYURA_RIG_SHAPE_BOX;  // 盒：宿主 min (-1,-2,-3) max (1,2,3) -> 权威 (x,z,-y)：y 取反后 min / max 重排
    in[3].bone_a = 0;
    in[3].point_a[0] = -1;
    in[3].point_a[1] = -2;
    in[3].point_a[2] = -3;
    in[3].point_b[0] = 1;
    in[3].point_b[1] = 2;
    in[3].point_b[2] = 3;
    in[4].shape = MIYURA_RIG_SHAPE_ELLIPSOID;
    in[4].bone_a = 0;
    in[4].bone_b = 0;
    in[4].radius = 20;
    in[4].point_b[0] = 30;
    in[4].group = MIYURA_RIG_GROUP_UNSPECIFIED;
    std::vector<Prim> out;
    CHECK(convert_colliders(conv, sk, in.data(), 5, out, e));
    CHECK(out.size() == 5);
    CHECK(out[0].a[0] == to_f32(100 * 0.01) && out[0].a[1] == to_f32(300 * 0.01) && out[0].a[2] == to_f32(-200 * 0.01));
    CHECK(out[0].radius == to_f32(50 * 0.01) && out[0].bone_b == kNoBone);
    CHECK(out[0].b[0] == 0.0f && !std::signbit(out[0].b[0]) && out[0].b[1] == 0.0f && out[0].b[2] == 0.0f);
    CHECK(out[1].bone_b == 1 && out[1].group == 3 && out[1].mask == 0x00F0u);
    CHECK(out[1].b[0] == to_f32(4 * 0.01) && out[1].b[1] == to_f32(6 * 0.01) && out[1].b[2] == to_f32(-5 * 0.01));
    CHECK(out[2].b[0] == 0.0f && out[2].b[1] == 0.0f && out[2].b[2] == -1.0f);  // 平面法向单位化、仅轴映射
    CHECK(out[3].a[0] == to_f32(-1 * 0.01) && out[3].a[1] == to_f32(-3 * 0.01) && out[3].a[2] == to_f32(-2 * 0.01));
    CHECK(out[3].b[0] == to_f32(1 * 0.01) && out[3].b[1] == to_f32(3 * 0.01) && out[3].b[2] == to_f32(2 * 0.01));
    for (int k = 0; k < 3; ++k) CHECK(out[3].a[k] <= out[3].b[k]);  // a_k <= b_k
    CHECK(out[4].group == MIYURA_RIG_GROUP_UNSPECIFIED && out[4].mask == 0u);

    // 非法输入：错误带原语下标
    rs::Ctx x;
    x.conv_identity();
    rs::Synth s;
    s.add("b", -1, 0, 0, 0, 1, 0, 0);
    x.skeleton(s);
    auto expect = [&](MiyuraRigColliderPrim p, uint32_t code) {
        std::vector<MiyuraRigColliderPrim> v = {sphere(0, 0, 0, 0, 1), p};
        MiyuraRigError er = new_err();
        CHECK(miyura_rig_set_collider_prims(x.c, v.data(), 2, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(er.code == code && er.object_kind == MIYURA_RIG_OBJECT_COLLIDER && er.object_index == 1);
    };
    MiyuraRigColliderPrim p = sphere(0, 0, 0, 0, 1);
    p.shape = 0;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = sphere(0, 0, 0, 0, 1);
    p.shape = 6;
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    p = sphere(5, 0, 0, 0, 1);
    expect(p, MIYURA_RIG_CODE_BAD_BONE_INDEX);
    p = sphere(0, 0, 0, 0, 1);
    p.shape = MIYURA_RIG_SHAPE_CAPSULE;
    p.bone_b = 9;
    expect(p, MIYURA_RIG_CODE_BAD_BONE_INDEX);
    expect(sphere(0, 0, 0, 0, -1), MIYURA_RIG_CODE_BAD_COLLIDER);
    expect(sphere(0, 0, 0, 0, NAN), MIYURA_RIG_CODE_BAD_COLLIDER);
    expect(sphere(0, NAN, 0, 0, 1), MIYURA_RIG_CODE_NON_FINITE_INPUT);
    expect(sphere(0, 0, 0, 0, 1, 16), MIYURA_RIG_CODE_BAD_COLLIDER);
    expect(sphere(0, 0, 0, 0, 1, 3, 0x10000), MIYURA_RIG_CODE_BAD_COLLIDER);
    p = sphere(0, 0, 0, 0, 1);
    p.shape = MIYURA_RIG_SHAPE_PLANE;  // 零法向
    expect(p, MIYURA_RIG_CODE_BAD_COLLIDER);
    // 失败不改变已有原语
    std::vector<MiyuraRigColliderPrim> v = {sphere(0, 0, 0, 0, 1)};
    CHECK(miyura_rig_set_collider_prims(x.c, v.data(), 1, nullptr) == MIYURA_RIG_OK);
    std::vector<MiyuraRigColliderPrim> bad = {sphere(0, 0, 0, 0, -1)};
    CHECK(miyura_rig_set_collider_prims(x.c, bad.data(), 1, nullptr) != MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(x.c, &mc) == MIYURA_RIG_OK && mc.collider_count == 1);
}

TEST(selection_masks_own_bones_anchor_and_empty) {
    // 链根骨（skirt_1，骨 2）：碰撞组 3，不碰撞掩码含组 5 与 7
    Scene sc(true, 3, (1u << 5) | (1u << 7));
    std::vector<MiyuraRigColliderPrim> v = {
        sphere(0, 0.5, 0.9, 0, 0.05, 5),                                   // 0 掩码命中 -> 丢
        sphere(0, 0.5, 0.9, 0, 0.05, 4, 1u << 3),                          // 1 保留（默认只看链的掩码）；其自身掩码含链的组 3
        sphere(0, 0.5, 0.9, 0, 0.05),                                      // 2 未指定组 -> 不过滤，保留
        sphere(3, 0.0, 0.0, 0.0, 0.05, 4),                                 // 3 附在本链的骨骼（skirt_2）上 -> 丢
        sphere(1, 0.0, 0.0, 0.0, 0.05, 4),                                 // 4 附在锚点骨（body）上
        sphere(0, 0.5, 0.9, 0, 0.05, 7, 1u << 3),                          // 5 组 7：被链掩码丢；其自身掩码含链的组 3
    };
    // 胶囊的第二端点在本链骨骼上也算自身
    MiyuraRigColliderPrim cap = sphere(0, 0.5, 0.9, 0, 0.05, 4);
    cap.shape = MIYURA_RIG_SHAPE_CAPSULE;
    cap.bone_b = 4;
    v.push_back(cap);  // 6
    CHECK(sc.set_prims(v));
    CHECK(miyura_rig_select_colliders(sc.x.c, nullptr, nullptr) == MIYURA_RIG_OK);  // 默认选项
    auto e = sc.entries();
    CHECK(e.size() == 7);
    CHECK(e[0].status == MIYURA_RIG_SEL_DROP_MASK && e[1].status == MIYURA_RIG_SEL_KEPT && e[2].status == MIYURA_RIG_SEL_KEPT);
    CHECK(e[3].status == MIYURA_RIG_SEL_DROP_OWN_BONE && e[4].status == MIYURA_RIG_SEL_KEPT);
    CHECK(e[5].status == MIYURA_RIG_SEL_DROP_MASK && e[6].status == MIYURA_RIG_SEL_DROP_OWN_BONE);
    MiyuraRigSelectionInfo si = sc.info();
    CHECK(si.entry_count == 7 && si.kept == 3 && si.dropped_mask == 2 && si.dropped_own_bone == 2 && si.dropped_anchor == 0 &&
          si.empty_after_filter == 0);
    for (size_t i = 0; i < e.size(); ++i) CHECK(e[i].collider == i);
    // 排除锚点骨上的原语（可选）
    sc.select(MIYURA_RIG_SELECT_EXCLUDE_ANCHOR);
    e = sc.entries();
    CHECK(e[4].status == MIYURA_RIG_SEL_DROP_ANCHOR && sc.info().dropped_anchor == 1 && sc.info().kept == 2);
    // 保留自身骨上的原语（可选）
    sc.select(MIYURA_RIG_SELECT_KEEP_OWN_BONES);
    e = sc.entries();
    CHECK(e[3].status == MIYURA_RIG_SEL_KEPT && e[6].status == MIYURA_RIG_SEL_KEPT);
    // 用户明确忽略掩码：被掩码丢弃的原语回来；库自己从不这样做
    sc.select(MIYURA_RIG_SELECT_IGNORE_MASKS);
    e = sc.entries();
    CHECK(e[0].status == MIYURA_RIG_SEL_KEPT && e[5].status == MIYURA_RIG_SEL_KEPT);
    // 双向掩码（可选）：原语自身的掩码含链的组 3 -> 丢（默认关闭时 1 号保留）
    sc.select(MIYURA_RIG_SELECT_BIDIRECTIONAL);
    e = sc.entries();
    CHECK(e[5].status == MIYURA_RIG_SEL_DROP_MASK && e[1].status == MIYURA_RIG_SEL_DROP_MASK && e[2].status == MIYURA_RIG_SEL_KEPT);
    // 未知选项位
    MiyuraRigSelectOptions o{};
    o.struct_size = sizeof o;
    o.flags = 0x100;
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_select_colliders(sc.x.c, &o, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT && er.code == MIYURA_RIG_CODE_BAD_FLAGS);
    o.struct_size = 4;
    CHECK(miyura_rig_select_colliders(sc.x.c, &o, &er) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_get_selection_info(sc.x.c, 9, &si) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(selection_empty_is_reported_not_relaxed) {
    // 链的掩码排除全部 16 个组；所有原语都带组 -> 过滤后为空
    Scene sc(true, 0, 0xFFFFu);
    std::vector<MiyuraRigColliderPrim> v;
    for (uint32_t g = 0; g < 4; ++g) v.push_back(sphere(0, 0.5, 0.9, 0, 0.05, g));
    CHECK(sc.set_prims(v));
    sc.select(0);
    MiyuraRigSelectionInfo si = sc.info();
    CHECK(si.kept == 0 && si.dropped_mask == 4 && si.empty_after_filter == 1);
    for (const auto& e : sc.entries()) CHECK(e.status == MIYURA_RIG_SEL_DROP_MASK);  // 没有任何自动放宽
    // 没有原语时不算“过滤后为空”
    std::vector<MiyuraRigColliderPrim> none;
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_set_collider_prims(sc.x.c, nullptr, 0, &er) == MIYURA_RIG_OK);
    sc.select(0);
    CHECK(sc.info().entry_count == 0 && sc.info().empty_after_filter == 0);
    // 选择之前不能查询
    rs::Ctx y;
    MiyuraRigSelectionInfo tmp{};
    tmp.struct_size = sizeof tmp;
    CHECK(miyura_rig_get_selection_info(y.c, 0, &tmp) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(selection_truncates_to_63_by_surface_distance_then_index) {
    Scene sc;
    // 70 个球：距离按 (69-i)/2 分层，成对同距离；节点 1（y = 0.9）最近
    std::vector<MiyuraRigColliderPrim> v;
    for (int i = 0; i < 70; ++i) v.push_back(sphere(0, 0.5 + 0.01 * ((69 - i) / 2), 0.9, 0, 0.01));
    CHECK(sc.set_prims(v));
    sc.select(0);
    auto e = sc.entries();
    MiyuraRigSelectionInfo si = sc.info();
    CHECK(si.kept == 63 && si.dropped_truncated == 7 && si.empty_after_filter == 0);
    std::set<uint32_t> dropped;
    for (const auto& en : e)
        if (en.status == MIYURA_RIG_SEL_DROP_TRUNCATED) dropped.insert(en.collider);
    // 最远的 7 个被截掉；同距离的 6 / 7 号平局，按原语下标保留 6、截掉 7
    CHECK((dropped == std::set<uint32_t>{0, 1, 2, 3, 4, 5, 7}));
    // 距离是中心距离减半径：下标 69 的球心距节点 1 为 0.2（x 方向 0.5 - 0.3），表面距离 0.19
    CHECK(std::fabs(e[69].distance - 0.19f) < 1e-6f);
    CHECK(std::fabs(e[0].distance - (0.2f + 0.34f - 0.01f)) < 1e-5f);
    // 原语不足 63 个时不截断
    v.resize(63);
    CHECK(sc.set_prims(v));
    sc.select(0);
    CHECK(sc.info().kept == 63 && sc.info().dropped_truncated == 0);
}

TEST(preflight_reports_overlaps_and_can_auto_exclude) {
    Scene sc;
    std::vector<MiyuraRigColliderPrim> v;
    v.push_back(sphere(0, 0.3, 0.9, 0.05, 0.06));  // 0 与节点 1 重叠（距离 0.05 < 0.06 + 0.02），不碰节点 2
    v.push_back(sphere(0, 2.0, 2.0, 2.0, 0.1));   // 1 远离
    MiyuraRigColliderPrim cap = sphere(0, 0.32, 0.82, 0, 0.02);  // 2 胶囊：与节点 2（y = 0.8）重叠
    cap.shape = MIYURA_RIG_SHAPE_CAPSULE;
    cap.bone_b = 0;
    cap.point_b[0] = 0.32;
    cap.point_b[1] = 0.78;
    v.push_back(cap);
    MiyuraRigColliderPrim pl;  // 3 平面 y = 0.75，法向 +Y：节点 3（y = 0.7）在平面下方
    std::memset(&pl, 0, sizeof pl);
    pl.shape = MIYURA_RIG_SHAPE_PLANE;
    pl.bone_a = 0;
    pl.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    pl.point_a[1] = 0.75;
    pl.point_b[1] = 1.0;
    v.push_back(pl);
    MiyuraRigColliderPrim bx;  // 4 盒：包住节点 1
    std::memset(&bx, 0, sizeof bx);
    bx.shape = MIYURA_RIG_SHAPE_BOX;
    bx.bone_a = 0;
    bx.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    bx.point_a[0] = 0.25;
    bx.point_a[1] = 0.85;
    bx.point_a[2] = -0.05;
    bx.point_b[0] = 0.35;
    bx.point_b[1] = 0.95;
    bx.point_b[2] = 0.05;
    v.push_back(bx);
    MiyuraRigColliderPrim el = sphere(0, 0.3, 0.78, 0, 0.05);  // 5 椭球：焦点 (0.3,0.78,0)、(0.3,0.82,0)
    el.shape = MIYURA_RIG_SHAPE_ELLIPSOID;
    el.bone_b = 0;
    el.point_b[0] = 0.3;
    el.point_b[1] = 0.82;
    v.push_back(el);
    CHECK(sc.set_prims(v));

    size_t n = 0;
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_run_preflight(sc.x.c, 0, &er) == MIYURA_RIG_ERR_WRONG_STATE);  // 需要先选择
    sc.select(0);
    CHECK(miyura_rig_get_preflight_entries(sc.x.c, nullptr, 0, &n) == MIYURA_RIG_ERR_WRONG_STATE);
    CHECK(miyura_rig_run_preflight(sc.x.c, 0, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_preflight_entries(sc.x.c, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<MiyuraRigPreflightEntry> pe(n);
    CHECK(miyura_rig_get_preflight_entries(sc.x.c, pe.data(), pe.size(), &n) == MIYURA_RIG_OK);
    std::set<std::pair<uint32_t, uint32_t>> got;  // (节点, 原语)
    for (const auto& p : pe) {
        CHECK(p.chain == 0 && p.depth > 0.0f);
        got.insert({p.node, p.collider});
    }
    CHECK((got == std::set<std::pair<uint32_t, uint32_t>>{{1, 0}, {1, 4}, {2, 2}, {2, 5}, {3, 3}}));
    for (const auto& p : pe) {
        if (p.collider == 0) CHECK(std::fabs(p.depth - (0.08f - 0.05f)) < 1e-5f);   // R - 距离
        if (p.collider == 3) CHECK(std::fabs(p.depth - 0.07f) < 1e-5f);              // 平面：-h
    }
    // 只报告：选择未变
    CHECK(sc.info().kept == 6 && sc.info().dropped_preflight == 0);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(sc.x.c, &mc) == MIYURA_RIG_OK && mc.preflight_overlap_count == 5);
    // 自动排除：发生穿插的原语从该链排除，明细仍然列出
    CHECK(miyura_rig_run_preflight(sc.x.c, MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_preflight_entries(sc.x.c, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && n == 5);
    auto e = sc.entries();
    CHECK(sc.info().kept == 1 && sc.info().dropped_preflight == 5);
    CHECK(e[1].status == MIYURA_RIG_SEL_KEPT);
    for (int i : {0, 2, 3, 4, 5}) CHECK(e[static_cast<size_t>(i)].status == MIYURA_RIG_SEL_DROP_PREFLIGHT);
    // 未知标志
    CHECK(miyura_rig_run_preflight(sc.x.c, 2, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT && er.code == MIYURA_RIG_CODE_BAD_FLAGS);
    // 重新选择会恢复全部原语
    sc.select(0);
    CHECK(sc.info().kept == 6);
}

TEST(segment_aware_gap_clamp_clamps_far_node_and_skips_buried_segment) {
    // 链节点：P0=(0.3, 1.0, 0), P1=(0.3, 0.9, 0), P2=(0.3, 0.8, 0), P3=(0.3, 0.7, 0)；初始节点半径覆盖为 0.04 m
    Scene sc;
    auto& ch = sc.x.c->model.chains[0];
    ch.node_radius = {0.04f, 0.04f, 0.04f, 0.04f};
    ch.node_radius_raw = ch.node_radius;
    // 碰撞体 0：球心 (0.3, 0.75, 0.075)，半径 0.06 m：
    //   到端点 P2=(0.3,0.8,0) / P3=(0.3,0.7,0) 距离 = sqrt(0.05^2 + 0.075^2) = 0.09014 m（点表面隙 0.03014 m）
    //   到骨段 (P2, P3) 中点 (0.3,0.75,0) 距离 = 0.075 m（骨段表面隙仅 0.015 m < 0.04 m！）
    //   核心 Stage D 按骨段 (P2, P3) + r[3] 检测：因此 node_radius[3] 必须被截断到 ~0.014 m（而不是点间隙 0.029 m）！
    // 碰撞体 1：球心 (0.3, 0.95, 0.0)，半径 0.02 m：端点 P0=(0.3,1.0,0) 与 P1=(0.3,0.9,0) 都在球外，
    //   但出边骨段 (P0, P1) 贯穿球心 -> min_node 必须推进跳过出边骨段 (P0, P1)（min_node >= 1）。
    std::vector<MiyuraRigColliderPrim> v = {
        sphere(0, 0.3, 0.75, 0.075, 0.06),
        sphere(0, 0.3, 0.95, 0.0, 0.02),
    };
    CHECK(sc.set_prims(v));
    sc.select(0);
    // 校验节点 3 半径按骨段间隙截断（<= 0.015 m，明显低于点间隙 0.030 m）
    CHECK(ch.node_radius[3] <= 0.015f && ch.node_radius[3] >= 0.012f);
    // 校验碰撞体 1 跳过贯穿球心的根骨段 (P0, P1)
    CHECK(sc.x.c->model.sel[0].entries[1].status == MIYURA_RIG_SEL_KEPT);
    CHECK(sc.x.c->model.sel[0].entries[1].min_node >= 1u);
}

TEST(r1_per_chain_meshfit_isolation_margin_backoff_and_idempotence) {
    // 三条链共享同一个 MESH_FIT 球（球心 (0, 0.85, 0)，fit_radius = 0.12 m）：
    //   链 0（贴身深压入）：节点距离球心 0.105 m -> 先退 collision_margin，再缩节点半径至 0.004 m，最后仅自身 radius_override 缩容至 ~0.100 m
    //   链 1（仅裕量压入）：节点距离球心 0.145 m（base_r=0.02 + margin=0.01 = 0.03，与 0.12 球差 0.005 m）-> 仅回退部分 margin，base_r 与球半径均毫发无损
    //   链 2（远离无压入）：节点距离球心 0.25 m -> 保持完整 fit_radius = 0.12 m 与完整 base_r + margin，绝不被链 0 连坐
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    const std::string pre =
        "{\"schema_version\":1,\"presets\":[{\"name\":\"long_hair\",\"collision_margin\":0.01,"
        "\"chain\":{\"gravity\":0.002,\"stiffness\":0.05,\"air_resistance\":0.9,\"wetness\":0,\"wind_coeff\":0.5,"
        "\"chain_friction\":0,\"move_cancel\":0,\"collision_mode\":1},"
        "\"nodes\":{\"collision_radius\":0.02,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.5,-0.5],"
        "\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0,\"directional_force_scale\":1}}]}";
    x.load_presets(pre);
    rs::Synth syn;
    // ref/body 沿 +X（单位旋转矩阵），局部坐标 == 世界坐标
    const int body = syn.add("body", -1, 0, 0, 0, 1.0, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    std::vector<uint32_t> cands;
    auto add_ch = [&](const char* prefix, double x0) {
        const int b0 = syn.add((std::string(prefix) + "_0").c_str(), body, x0, 1.05, 0, x0, 0.95, 0);
        const int b1 = syn.add((std::string(prefix) + "_1").c_str(), b0, x0, 0.95, 0, x0, 0.85, 0);
        const int b2 = syn.add((std::string(prefix) + "_2").c_str(), b1, x0, 0.85, 0, x0, 0.75, 0);
        cands.push_back(static_cast<uint32_t>(b0));
        cands.push_back(static_cast<uint32_t>(b1));
        cands.push_back(static_cast<uint32_t>(b2));
        return b0;
    };
    add_ch("hair_tight", 0.105);
    add_ch("hair_margin", 0.145);
    add_ch("hair_far", 0.25);
    x.skeleton(syn);
    x.candidates(cands);
    x.discover_group();
    for (uint32_t i = 0; i < 3; ++i) CHECK(miyura_rig_set_chain_preset(x.c, i, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);

    // 注入一个 MESH_FIT 球原语（fit_radius = radius = 0.12 m）
    miyura_rig::Prim pf{};
    pf.shape = MIYURA_RIG_SHAPE_SPHERE;
    pf.bone_a = static_cast<uint32_t>(body);
    pf.bone_b = miyura_rig::kNoBone;
    pf.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    pf.source = MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT;
    pf.radius = 0.12f;
    pf.fit_radius = 0.12f;
    pf.a[0] = 0.0f;
    pf.a[1] = 0.85f;
    pf.a[2] = 0.0f;
    x.c->model.prims = {pf};
    x.c->model.has_prims = true;

    MiyuraRigError er = new_err();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(x.c, 0, &er) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(x.c, &bo, &er) == MIYURA_RIG_OK);

    // 全局 Prim::radius 绝对保持 0.12f
    CHECK(x.c->model.prims[0].radius == 0.12f);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(x.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.preflight_overlap_count == 0);

    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(x.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 3);
    if (!md || md->chain_count != 3) return;
    for (uint32_t i = 0; i < 3; ++i) {
        CHECK(md->chains[i].node_count >= 3);
        CHECK(md->chains[i].primary_collider_count == 1);
        if (md->chains[i].node_count < 3 || md->chains[i].primary_collider_count != 1) return;
    }
    // 链 0：节点 2 半径按 0.65 比例保底为 0.65 * 0.020 = 0.013 m（不再压到 0.004 m），
    // 且仅链 0 拿到局部缩容半径 (~0.091 m, < 0.105 且 >= 0.65 * 0.12)
    CHECK(std::fabs(md->chains[0].nodes[1].collision_radius - 0.013f) < 1e-6f);
    CHECK(md->chains[0].primary_colliders[0].radius < 0.105f && md->chains[0].primary_colliders[0].radius >= 0.65f * 0.12f - 1e-6f);
    // 链 1：仅回退部分 collision_margin（节点 2 半径在 [0.02, 0.025]），球半径保持完整 0.12 m
    CHECK(md->chains[1].nodes[1].collision_radius >= 0.02f - 1e-6f && md->chains[1].nodes[1].collision_radius < 0.026f);
    CHECK(md->chains[1].primary_colliders[0].radius == 0.12f);
    // 链 2：完全不受连坐，球半径 0.12 m，节点半径完整 0.03 m
    CHECK(std::fabs(md->chains[2].nodes[1].collision_radius - 0.03f) < 1e-6f);
    CHECK(md->chains[2].primary_colliders[0].radius == 0.12f);

    // 重复调用 select_colliders 逐位幂等
    const float r0_before = md->chains[0].primary_colliders[0].radius;
    const float n0_before = x.c->model.chains[0].node_radius[2];
    const float n1_before = x.c->model.chains[1].node_radius[2];
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(x.c->model.prims[0].radius == 0.12f);
    CHECK(x.c->model.sel[0].entries[0].radius_override == r0_before);
    CHECK(x.c->model.chains[0].node_radius[2] == n0_before);
    CHECK(x.c->model.chains[1].node_radius[2] == n1_before);
    CHECK(x.c->model.sel[2].entries[0].radius_override < 0.0f);
}

TEST(r7_chain_collision_disabled_skips_selection_r1_preflight_and_persists) {
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    rs::Synth syn;
    const int body = syn.add("body", -1, 0, 0, 0, 1.0, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    std::vector<uint32_t> cands;
    auto add_ch = [&](const char* prefix, double x0) {
        const int b0 = syn.add((std::string(prefix) + "_0").c_str(), body, x0, 1.0, 0, x0, 0.9, 0);
        const int b1 = syn.add((std::string(prefix) + "_1").c_str(), b0, x0, 0.9, 0, x0, 0.8, 0);
        cands.push_back(static_cast<uint32_t>(b0));
        cands.push_back(static_cast<uint32_t>(b1));
    };
    add_ch("skirt_a", 0.05);  // 与球重叠
    add_ch("skirt_b", 0.30);  // 远离球
    x.skeleton(syn);
    x.candidates(cands);
    // 发现链前调用 -> WRONG_STATE
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 0, 0) == MIYURA_RIG_ERR_WRONG_STATE);
    x.discover_group();
    CHECK(miyura_rig_set_chain_collision_enabled(nullptr, 0, 0) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 99, 0) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 0, 2) == MIYURA_RIG_ERR_INVALID_ARGUMENT);

    // 关闭链 0 碰撞，验证 flags 位 3 及跨 discover / group 持久化
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK((x.info(0).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) != 0u);
    CHECK((x.info(1).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) == 0u);
    x.discover_group();
    CHECK((x.info(0).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) != 0u);

    MiyuraRigColliderPrim sp = sphere(static_cast<uint32_t>(body), 0.0, 0.85, 0.0, 0.12);
    MiyuraRigError er = new_err();
    CHECK(miyura_rig_set_collider_prims(x.c, &sp, 1, &er) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    MiyuraRigSelectionInfo si0{}, si1{};
    si0.struct_size = si1.struct_size = sizeof(MiyuraRigSelectionInfo);
    CHECK(miyura_rig_get_selection_info(x.c, 0, &si0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_selection_info(x.c, 1, &si1) == MIYURA_RIG_OK);
    CHECK(si0.entry_count == 1 && si0.kept == 0 && si0.empty_after_filter == 0);  // 不触发掩码告警
    CHECK(si1.entry_count == 1 && si1.kept == 1 && si1.empty_after_filter == 0);
    MiyuraRigSelectionEntry e0{};
    size_t need = 0;
    CHECK(miyura_rig_get_selection_entries(x.c, 0, &e0, 1, &need) == MIYURA_RIG_OK && need == 1);
    CHECK(e0.status == MIYURA_RIG_SEL_DROP_DISABLED);

    // 预检跳过链 0（链 0 紧贴球心 0.05 m 也不报错/零重叠）
    CHECK(miyura_rig_run_preflight(x.c, 0, &er) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(x.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.preflight_overlap_count == 0);

    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(x.c, &bo, &er) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(x.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 2);
    CHECK(md->chains[0].collision_mode == 0 && md->chains[0].primary_collider_count == 0);
    CHECK(md->chains[1].collision_mode != 0 && md->chains[1].primary_collider_count == 1);

    // 恢复开启碰撞
    CHECK(miyura_rig_set_chain_collision_enabled(x.c, 0, 1) == MIYURA_RIG_OK);
    CHECK((x.info(0).flags & MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED) == 0u);
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_selection_info(x.c, 0, &si0) == MIYURA_RIG_OK && si0.kept == 1);
}

// MESH_FIT 节点半径比例保底（0.65）+ 四阶段单调瀑布 + 非 MESH_FIT 路径不变
TEST(r10_meshfit_node_floor_and_stage4_fallback) {
    // 预设：base = 22 mm（粗发），margin = 4 mm（总初值 26 mm），r_floor = 0.65 * 22 = 14.3 mm
    const std::string pre =
        "{\"schema_version\":1,\"presets\":[{\"name\":\"long_hair\",\"collision_margin\":0.004,"
        "\"chain\":{\"gravity\":0.002,\"stiffness\":0.05,\"air_resistance\":0.9,\"wetness\":0,\"wind_coeff\":0.5,"
        "\"chain_friction\":0,\"move_cancel\":0,\"collision_mode\":1},"
        "\"nodes\":{\"collision_radius\":0.022,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.5,-0.5],"
        "\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0,\"directional_force_scale\":1}}]}";

    // 1) MESH_FIT 球（fit_radius = 0.12 m，floor_r = 0.078 m），球心 (0, 0.85, 0)
    //    - 链 0（粗发贴胸，x = 0.100）：保留 r_floor = 14.3 mm，局部球缩至 ~84.7 mm，preflight = 0
    //    - 链 1（Regime 4a，x = 0.078 + 0.006 = 0.084）：先压满 0.65x 球（78 mm），再由 Stage ④ 精裁节点至 ~5 mm，preflight = 0
    //    - 链 2（深埋内核：节点 1 在 y = 1.05 远于球使 min_node = 0，节点 2 深入球核 x = 0.068 < 0.078 + 0.004）：
    //      不拖拽碰撞体（球仍 0.12 m），preflight 如实报告重叠
    rs::Ctx x;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(pre);
    rs::Synth syn;
    const int body = syn.add("body", -1, 0, 0, 0, 1.0, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    std::vector<uint32_t> cands;
    auto add_ch = [&](const char* prefix, double x0, double y_top, double y_mid, double y_bot) {
        const int b0 = syn.add((std::string(prefix) + "_0").c_str(), body, x0, y_top, 0, x0, y_mid, 0);
        const int b1 = syn.add((std::string(prefix) + "_1").c_str(), b0, x0, y_mid, 0, x0, y_bot, 0);
        const int b2 = syn.add((std::string(prefix) + "_2").c_str(), b1, x0, y_bot, 0, x0, y_bot - 0.10, 0);
        cands.push_back(static_cast<uint32_t>(b0));
        cands.push_back(static_cast<uint32_t>(b1));
        cands.push_back(static_cast<uint32_t>(b2));
    };
    add_ch("hair_rfloor", 0.100, 1.15, 1.05, 0.85);
    add_ch("hair_reg4a", 0.084, 1.15, 1.05, 0.85);
    add_ch("hair_buried", 0.068, 1.15, 1.05, 0.85);
    x.skeleton(syn);
    x.candidates(cands);
    x.discover_group();
    for (uint32_t i = 0; i < 3; ++i) CHECK(miyura_rig_set_chain_preset(x.c, i, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);

    miyura_rig::Prim pf{};
    pf.shape = MIYURA_RIG_SHAPE_SPHERE;
    pf.bone_a = static_cast<uint32_t>(body);
    pf.bone_b = miyura_rig::kNoBone;
    pf.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    pf.source = MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT;
    pf.radius = 0.12f;
    pf.fit_radius = 0.12f;
    pf.a[0] = 0.0f;
    pf.a[1] = 0.85f;
    pf.a[2] = 0.0f;
    x.c->model.prims = {pf};
    x.c->model.has_prims = true;

    MiyuraRigError er = new_err();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(x.c, 0, &er) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(x.c, &bo, &er) == MIYURA_RIG_OK);

    // 全局 Prim::radius 严禁被修改
    CHECK(x.c->model.prims[0].radius == 0.12f);

    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(x.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 3);
    if (!md || md->chain_count != 3) return;

    // 链 0：节点 2 保底 14.3 mm，球缩至 ~84.7 mm
    CHECK(std::fabs(md->chains[0].nodes[1].collision_radius - 0.0143f) < 1e-6f);
    CHECK(std::fabs(md->chains[0].primary_colliders[0].radius - 0.0847f) < 2e-4f);
    // 链 1（Regime 4a）：球压满 0.65x = 78 mm，Stage ④ 精裁节点 2 至 ~5 mm（位于 [0.004, 0.006)）
    CHECK(std::fabs(md->chains[1].primary_colliders[0].radius - 0.078f) < 1e-5f);
    CHECK(md->chains[1].nodes[1].collision_radius >= 0.004f - 1e-6f &&
          md->chains[1].nodes[1].collision_radius <= 0.0052f);
    // 链 2（真深埋）：碰撞体不被拖拽（保持完整 0.12 m），节点 2 仍停在 r_floor = 14.3 mm
    CHECK(md->chains[2].primary_colliders[0].radius == 0.12f);
    CHECK(std::fabs(md->chains[2].nodes[1].collision_radius - 0.0143f) < 1e-6f);

    // 预检：链 0 与链 1 严格 0 重叠，仅链 2 如实报告重叠
    for (const auto& pe : x.c->model.pre) {
        CHECK(pe.chain == 2u);
    }
    CHECK(!x.c->model.pre.empty());

    // 重复调用 select_colliders 四阶段瀑布 100% 逐位幂等
    const float r0_ov = x.c->model.sel[0].entries[0].radius_override;
    const float r1_ov = x.c->model.sel[1].entries[0].radius_override;
    const float r2_ov = x.c->model.sel[2].entries[0].radius_override;
    const float n0_r2 = x.c->model.chains[0].node_radius[2];
    const float n1_r2 = x.c->model.chains[1].node_radius[2];
    const float n2_r2 = x.c->model.chains[2].node_radius[2];
    CHECK(miyura_rig_select_colliders(x.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(x.c->model.sel[0].entries[0].radius_override == r0_ov);
    CHECK(x.c->model.sel[1].entries[0].radius_override == r1_ov);
    CHECK(x.c->model.sel[2].entries[0].radius_override == r2_ov);
    CHECK(x.c->model.chains[0].node_radius[2] == n0_r2);
    CHECK(x.c->model.chains[1].node_radius[2] == n1_r2);
    CHECK(x.c->model.chains[2].node_radius[2] == n2_r2);

    // 2) 非 MESH_FIT（USER / PMX）路径一字节不动：有初始 node_radius 时仍缩到 0.004 m 且无 radius_override
    rs::Ctx xu;
    xu.conv_identity();
    xu.load_rules_file();
    xu.load_presets(pre);
    xu.skeleton(syn);
    xu.candidates(cands);
    xu.discover_group();
    for (uint32_t i = 0; i < 3; ++i) CHECK(miyura_rig_set_chain_preset(xu.c, i, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(xu.c) == MIYURA_RIG_OK);
    xu.c->model.chains[0].node_radius.assign(xu.c->model.chains[0].node_count, 0.022f);
    xu.c->model.chains[0].node_radius_raw = xu.c->model.chains[0].node_radius;
    MiyuraRigColliderPrim usp = sphere(static_cast<uint32_t>(body), 0.0, 0.85, 0.0, 0.12);
    CHECK(miyura_rig_set_collider_prims(xu.c, &usp, 1, &er) == MIYURA_RIG_OK);
    CHECK(miyura_rig_select_colliders(xu.c, &so, &er) == MIYURA_RIG_OK);
    CHECK(xu.c->model.sel[0].entries[0].radius_override < 0.0f);
    CHECK(std::fabs(xu.c->model.chains[0].node_radius[2] - 0.004f) < 1e-6f);
}

TFW_MAIN()
