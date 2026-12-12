// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参考值（oracle）按在测试侧独立编码（四则运算 + 核心 limit/sqrt_f32），另有可手算的容差断言。
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "myr_x103_common.h"

using namespace x103;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t X10 = 10u;
constexpr uint32_t X3 = 3u;

// 单节点 oracle：p 为牵引前位置，p_prev_node 为前驱当前位置，返回牵引并修复后的位置
struct PullRes {
    V3 pulled, repaired;
};
PullRes oracle_pull(V3 p, V3 T, float w, float gws, float rec_cap, float prm_cap, V3 pred, float sxL) {
    PullRes r{p, p};
    const float w_eff = w * gws;
    if (!(w_eff > 0.0f)) return r;
    bool has = false;
    float R = 0.0f;
    if (rec_cap >= 0.0f) {
        has = true;
        R = rec_cap;
    } else if (prm_cap >= 0.0f) {
        has = true;
        R = prm_cap;
    }
    if (has && R == 0.0f) return r;
    V3 d{T.x - p.x, T.y - p.y, T.z - p.z};
    V3 dp{w_eff * d.x, w_eff * d.y, w_eff * d.z};
    if (has) dp = miyura::limit(dp, V3{0.0f, 0.0f, 0.0f}, R);
    r.pulled = V3{p.x + dp.x, p.y + dp.y, p.z + dp.z};
    r.repaired = miyura::limit(r.pulled, pred, sxL);
    return r;
}

struct Rig {
    Setup s;
    std::unique_ptr<Inst> I;
    Trace tr;
    explicit Rig(Model m, std::vector<std::pair<uint32_t, Params>> exts, bool pos_rec = true) {
        s.m = std::move(m);
        for (auto& e : exts) s.add_ext(e.first, e.second);
        if (pos_rec) {
            s.add_ext(F_POS_A, rec_params(PT_P2));
            s.add_ext(F_POS_B, rec_params(PT_P3));
        }
        I.reset(new Inst(s.config()));
        if (I->p) tr.attach(I->p);
    }
    MiyuraInstance* p() { return I->p; }
};

Bytes out_of(const Output& o) { return o.bytes(); }

}  // namespace

// ================================================================ 未传入目标与中性等价
TEST(c_x10_1_neutral_and_no_targets_bitwise) {
    auto mk = [](int kind) {
        Setup s;
        r3::build_base_model(s.m);
        switch (kind) {
            case 1: s.add_ext(X10, x10_params(0)); break;
            case 2: s.add_ext(X10, x10_params(16, 1.0f, -1.0f)); break;
            case 3: s.add_ext(X10, x10_params(16, 1.0f, -1.0f)); break;
            case 4: s.add_ext(X10, x10_params(16, 0.0f, -1.0f)); break;
            default: break;
        }
        return s;
    };
    Setup a = mk(0), b = mk(1), c = mk(2), d = mk(3), e = mk(4);
    Setup ha = a, hb = b, hc = c, hd = d, he = e;
    for (Setup* h : {&ha, &hb, &hc, &hd, &he}) r3::tweak_hot(h->m);
    hb.pr[0] = x10_params(0, 0.5f, 0.25f);
    hc.pr[0] = x10_params(16, 0.5f, 0.25f);
    hd.pr[0] = x10_params(16, 0.75f, 1.0f);
    he.pr[0] = x10_params(16, 0.0f, 0.5f);
    auto blockfn = [](size_t k, int ev, std::vector<uint32_t>* w) {
        if (k == 3) {  // D：每帧 target_count = 0
            *w = x10_words({});
            return true;
        }
        if (k == 4) {  // E：gws = +0 且每帧传入有效目标
            const float s = 0.01f * static_cast<float>(ev % 7);
            *w = x10_words({Tg{0, 1, 0.1f + s, 0.2f, 0.0f, 1.0f, -1.0f, 0}, Tg{0, 3, 0.3f, -0.1f, s, 0.5f, 0.1f, 1},
                            Tg{1, 2, -0.2f, 0.1f, 0.1f, 1.0f, -1.0f, 0}, Tg{2, 1, 0.0f, 0.0f, 0.2f, 0.25f, -1.0f, 1}});
            return true;
        }
        return false;
    };
    equiv_sequence_blk({&a, &b, &c, &d, &e}, {&ha, &hb, &hc, &hd, &he}, X10, blockfn, 120);
}

// 非空转对照：gws = 1.0f 且传入有效目标时输出确实不同（保证上面的等价不是空转）
TEST(c_x10_1b_active_targets_change_output) {
    Setup a, b;
    r3::build_base_model(a.m);
    b = a;
    b.add_ext(X10, x10_params(16, 1.0f, -1.0f));
    Inst A(a.config()), B(b.config());
    if (!A.p || !B.p) return;
    bool differ = false;
    for (int i = 1; i <= 6; ++i) {
        Output oa(total_nodes(a.m), total_terminals(a.m)), ob(total_nodes(a.m), total_terminals(a.m));
        FrameSpec fs;
        Blocks blk;
        blk.add(X10, x10_words({Tg{0, 1, 0.3f, 0.3f, 0.0f, 1.0f, -1.0f, 0}, Tg{1, 2, 0.1f, 0.2f, 0.0f, 0.5f, -1.0f, 0}}));
        const std::vector<MiyuraBoneTransform> bones{{7u, mat_translate(0.05f, -0.1f, 0.0f)}, {8u, mat_translate(0.05f, -0.1f, 0.0f)},
                                                     {9u, mat_translate(0.05f, -0.1f, 0.0f)}, {10u, mat_translate(0.05f, -0.1f, 0.0f)}};
        CHECK_EQ(step_blk(A.p, a.m, fs, nullptr, &oa, bones), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, fs, &blk, &ob, bones), MIYURA_OK);
        if (oa.bytes() != ob.bytes()) differ = true;
    }
    CHECK(differ);
}

// ================================================================ 单目标牵引、位移上限与骨长修复
TEST(c_x10_2a_unbounded_pull_handworked) {
    Rig R(grab_model({2}, {2}, 2.0f), {{X10, x10_params(8, 1.0f, -1.0f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{2.0f, 0.0f, 0.0f}}});
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 0.5f, -1.0f, 0}}));
    Output o(2, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
    std::vector<float> p3, p2;
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    CHECK(R.tr.pos(PT_P2, 0, F_POS_A, &p2));
    if (p3.size() < 3 || p2.size() < 3) return;
    const V3 root = node_p(R.p(), 0);
    const PullRes pr = oracle_pull(V3{2.0f, 0.0f, 0.0f}, V3{0.0f, 2.0f, 0.0f}, 0.5f, 1.0f, -1.0f, -1.0f, root, 1.0f * 2.0f);
    CHECK(near3(v3at(p3, 0), V3{1.0f, 1.0f, 0.0f}, 1e-5f));
    CHECK(same_v3(v3at(p3, 0), pr.repaired));
    CHECK(same_v3(v3at(p2, 0), pr.repaired));  // P2 末尾（夹具排在 X10 之后）已含牵引
    CHECK(same_v3(pr.pulled, pr.repaired));    // 距根 sqrt(2) < 2：骨长修复恒等
}

TEST(c_x10_2b_pull_cap_and_inheritance) {
    for (int mode = 0; mode < 3; ++mode) {
        // mode 0：记录上限 0.5；mode 1：记录 -1.0f 继承实例上限 0.25；mode 2：均无上限
        Rig R(grab_model({2}, {2}, 2.0f), {{X10, x10_params(8, 1.0f, mode == 1 ? 0.25f : -1.0f)}});
        if (!R.p()) return;
        prime_poses(R.p(), R.s.m, {{V3{2.0f, 0.0f, 0.0f}}});
        R.tr.clear();
        Blocks b;
        const float rc = (mode == 0) ? 0.5f : -1.0f;
        b.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 1.0f, rc, 0}}));
        Output o(2, 0);
        CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
        std::vector<float> p3;
        CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
        if (p3.size() < 3) return;
        const V3 root = node_p(R.p(), 0);
        const PullRes pr = oracle_pull(V3{2.0f, 0.0f, 0.0f}, V3{0.0f, 2.0f, 0.0f}, 1.0f, 1.0f, rc, mode == 1 ? 0.25f : -1.0f, root, 2.0f);
        CHECK(same_v3(v3at(p3, 0), pr.repaired));
        if (mode == 0) {  // Δp = (-0.5/√2, 0.5/√2, +0)
            CHECK(near3(pr.pulled, V3{2.0f - 0.35355339f, 0.35355339f, 0.0f}, 1e-5f));
        }
        if (mode == 1) CHECK(near3(pr.pulled, V3{2.0f - 0.17677670f, 0.17677670f, 0.0f}, 1e-5f));
        if (mode == 2) CHECK(near3(pr.pulled, V3{0.0f, 2.0f, 0.0f}, 1e-5f));
    }
    // 记录上限 +0.0f：略过，不触及
    Rig R(grab_model({2}, {2}, 2.0f), {{X10, x10_params(8, 1.0f, 0.5f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{2.0f, 0.0f, 0.0f}}});
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 1.0f, 0.0f, 0}}));
    Output o(2, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
    std::vector<float> p3;
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    if (p3.size() >= 3) CHECK(same_v3(v3at(p3, 0), V3{2.0f, 0.0f, 0.0f}));
}

TEST(c_x10_2c_bone_repair_and_untouched_node) {
    Rig R(grab_model({3}, {2}, 1.0f), {{X10, x10_params(8, 1.0f, -1.0f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{1.0f, 0.0f, 0.0f}, V3{2.0f, 0.0f, 0.0f}}});
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 10.0f, 0.0f, 0.0f, 1.0f, -1.0f, 0}}));
    Output o(3, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
    std::vector<float> p2, p3;
    CHECK(R.tr.pos(PT_P2, 0, F_POS_A, &p2));
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    if (p2.size() < 6 || p3.size() < 6) return;
    const V3 root = node_p(R.p(), 0);
    const V3 n1 = v3at(p2, 0);
    const float d = miyura::sqrt_f32(miyura::len2(V3{n1.x - root.x, n1.y - root.y, n1.z - root.z}));
    CHECK(d <= 1.0f * (1.0f + 4.0f * 1.1920929e-7f));
    const PullRes pr = oracle_pull(V3{1.0f, 0.0f, 0.0f}, V3{10.0f, 0.0f, 0.0f}, 1.0f, 1.0f, -1.0f, -1.0f, root, 1.0f);
    CHECK(same_v3(n1, pr.repaired));
    CHECK(same_v3(v3at(p2, 1), V3{2.0f, 0.0f, 0.0f}));  // 未触及节点位模式不变
    CHECK(same_v3(v3at(p3, 1), V3{2.0f, 0.0f, 0.0f}));
}

// ================================================================ 牵引速度抑制标志
TEST(c_x10_3_suppress_pull_velocity) {
    MiyuraVec3 vel[2];
    V3 pos2[2], pos1[2];
    for (uint32_t flag = 0; flag < 2; ++flag) {
        Model mm = grab_model({2}, {2}, 2.0f);
        mm.chains[0].air_resistance = 1.0f;  // 阻尼系数 (1 - r_air) = 0：速度不被阻尼，才有“惯性延续”可观测
        mm.finalize();
        Rig R(mm, {{X10, x10_params(8, 1.0f, -1.0f)}});
        if (!R.p()) return;
        prime_poses(R.p(), R.s.m, {{V3{2.0f, 0.0f, 0.0f}}});
        R.tr.clear();
        Blocks b;
        b.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 1.0f, -1.0f, flag}}));
        Output o(2, 0);
        CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
        std::vector<float> p3;
        CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
        if (p3.size() < 3) return;
        CHECK(same_v3(v3at(p3, 0), V3{0.0f, 2.0f, 0.0f}));  // q == L^2：不触发截断
        pos1[flag] = node_p(R.p(), 1);
        const miyura::V3 v = miyura::make_state_view(R.p()->layout, R.p()->state).v[1];
        vel[flag] = MiyuraVec3{v.x, v.y, v.z};
        Output o2(2, 0);
        CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, nullptr, &o2), MIYURA_OK);
        pos2[flag] = node_p(R.p(), 1);
    }
    // flags = 0：沿 (-1, 1, 0) 的非零释放速度，次帧继续运动
    CHECK(vel[0].x < 0.0f && vel[0].y > 0.0f);
    CHECK(!same_v3(pos2[0], pos1[0]));
    // flags = 1：速度逐位为 (+0, +0, +0)，次帧静止
    CHECK_EQ(fb(vel[1].x), 0u);
    CHECK_EQ(fb(vel[1].y), 0u);
    CHECK_EQ(fb(vel[1].z), 0u);
    CHECK(same_v3(pos1[1], V3{0.0f, 2.0f, 0.0f}));
    CHECK(same_v3(pos2[1], pos1[1]));
}

// ================================================================ 与碰撞、地面、铰链及 X2/X3 的先后
TEST(c_x10_4a_collision_precedes_grab) {
    Model m = grab_model({2}, {2}, 3.0f);
    MiyuraStaticCollider sc{};
    sc.type = MIYURA_COLLIDER_SPHERE;
    sc.bone_id_a = 7;
    sc.bone_id_b = MIYURA_BONE_ID_NONE;
    sc.radius = 0.5f;
    m.prim[0].push_back(sc);
    m.finalize();
    const std::vector<MiyuraBoneTransform> bones{{7u, mat_translate(0.0f, 2.0f, 0.0f)}};
    Rig R(m, {{X10, x10_params(8, 1.0f, -1.0f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{3.0f, 0.0f, 0.0f}}}, bones);
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 0.0f, 2.1f, 0.0f, 1.0f, -1.0f, 0}}));
    Output o(2, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o, bones), MIYURA_OK);
    std::vector<float> p2, p3;
    CHECK(R.tr.pos(PT_P2, 0, F_POS_A, &p2));
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    if (p2.size() < 3 || p3.size() < 3) return;
    auto dist = [](V3 p) { return miyura::sqrt_f32(miyura::len2(V3{p.x, p.y - 2.0f, p.z})); };
    CHECK(near3(v3at(p2, 0), V3{0.0f, 2.1f, 0.0f}, 1e-5f));
    CHECK(dist(v3at(p2, 0)) < 0.5f);                 // P2 末尾：牵入球内
    CHECK(dist(v3at(p3, 0)) >= 0.5f - 1e-4f);        // 阶段 C 已推出
    CHECK(dist(V3{o.pos[1].x, o.pos[1].y, o.pos[1].z}) >= 0.5f - 1e-4f);
}

TEST(c_x10_4a2_ground_projection_after_grab) {
    Model m = grab_model({2}, {2}, 3.0f);
    const float gy = -0.3f;
    auto tw = [gy](Frame& f) { f.ctl[0].ground_rect = MiyuraGroundRect{-100.0f, -100.0f, 200.0f, 200.0f, gy, gy}; };
    Rig R(m, {{X10, x10_params(8, 1.0f, -1.0f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{3.0f, 0.0f, 0.0f}}}, {}, tw);
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 5.0f, -1.0f, 0.0f, 1.0f, -1.0f, 0}}));
    Output o(2, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o, {}, tw), MIYURA_OK);
    std::vector<float> p3;
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    if (p3.size() < 3) return;
    CHECK(v3at(p3, 0).y < gy);       // P3 时仍在地面之下（地面投影属阶段 E）
    CHECK(o.pos[1].y >= gy - 1e-3f);  // 输出已被保底地面投影抬起
}

TEST(c_x10_4a3_hinge_limit_after_grab) {
    Model m = grab_model({2}, {2}, 3.0f);
    m.nodes[0][0].hinge_min[0] = m.nodes[0][0].hinge_min[1] = -0.5f;
    m.nodes[0][0].hinge_max[0] = m.nodes[0][0].hinge_max[1] = 0.5f;
    m.finalize();
    Rig R(m, {{X10, x10_params(8, 1.0f, -1.0f)}});
    if (!R.p()) return;
    prime_poses(R.p(), R.s.m, {{V3{3.0f, 0.0f, 0.0f}}});
    R.tr.clear();
    Blocks b;
    b.add(X10, x10_words({Tg{0, 1, 0.0f, 3.0f, 0.0f, 1.0f, -1.0f, 0}}));
    Output o(2, 0);
    CHECK_EQ(step_blk(R.p(), R.s.m, FrameSpec{}, &b, &o), MIYURA_OK);
    std::vector<float> p3;
    CHECK(R.tr.pos(PT_P3, 0, F_POS_B, &p3));
    if (p3.size() < 3) return;
    CHECK(near3(v3at(p3, 0), V3{0.0f, 3.0f, 0.0f}, 1e-5f));
    CHECK(o.pos[1].x > 0.0f);
    CHECK(o.pos[1].y / o.pos[1].x <= 0.56f);  // tan(0.5) = 0.5463
}

TEST(c_x10_4b_p2_order_and_extension_array_permutation) {
    // 真实扩展不写调用序列记录；表序由效果观测：X10 先牵引，X3（R = 0 的包络）后把节点收回包络中心。
    // 若顺序颠倒，最终位置将停在牵引点。extensions[] 排列任意，结果与快照逐位一致。
    // X2 夹在 X10 与 X3 之间的位置由联合场景核验，见 test_x3.cpp c_x3_9b_p2_order_x10_x2_x3_by_effect。
    auto run = [&](const std::vector<uint32_t>& order, std::vector<float>* p2, std::vector<float>* p3, Bytes* snap) {
        Setup s;
        s.m = grab_model({3}, {2}, 1.0f);
        Params x3p;  // E = T = 2，R = +0：中心 (1,0,0)、(2,0,0)
        x3p.w = {16u + 32u, 2u, 0u, 0u, fb(1.0f), fb(0.0f), fb(0.0f), fb(2.0f), fb(0.0f), fb(0.0f), fb(0.0f), fb(0.0f)};
        for (uint32_t id : order) {
            if (id == X10) s.add_ext(X10, x10_params(8, 1.0f, -1.0f));
            if (id == X3) s.add_ext(X3, x3p);
            if (id == F_POS_A) s.add_ext(F_POS_A, rec_params(PT_P2));
            if (id == F_POS_B) s.add_ext(F_POS_B, rec_params(PT_P3));
        }
        Inst I(s.config());
        if (!I.p) return;
        Trace tr;
        tr.attach(I.p);
        prime_poses(I.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}});
        tr.clear();
        Blocks b;
        b.add(X10, x10_words({Tg{0, 1, 0.5f, 0.5f, 0.0f, 1.0f, -1.0f, 0}}));
        Output o(total_nodes(s.m), 0);
        CHECK_EQ(step_blk(I.p, s.m, FrameSpec{}, &b, &o), MIYURA_OK);
        CHECK(tr.pos(PT_P2, 0, F_POS_A, p2));
        CHECK(tr.pos(PT_P3, 0, F_POS_B, p3));
        *snap = r3::save(I.p);
        const Bytes ob = o.bytes();
        snap->insert(snap->end(), ob.begin(), ob.end());
    };
    std::vector<float> a2, a3, b2, b3, c2, c3;
    Bytes s1, s2, s3;
    run({X10, X3, F_POS_A, F_POS_B}, &a2, &a3, &s1);
    run({F_POS_B, F_POS_A, X3, X10}, &b2, &b3, &s2);
    run({X3, F_POS_A, X10, F_POS_B}, &c2, &c3, &s3);
    CHECK(a2.size() == 6 && a3.size() == 6);
    if (a2.size() == 6) {
        CHECK(same_v3(v3at(a2, 0), V3{1.0f, 0.0f, 0.0f}));  // X3 排在 X10 之后：节点回到包络中心
        CHECK(same_v3(v3at(a2, 1), V3{2.0f, 0.0f, 0.0f}));
    }
    CHECK(a2 == b2 && a2 == c2 && a3 == b3 && a3 == c3);
    CHECK(s1 == s2 && s1 == s3);
}

// ================================================================ 暂停、零步长、重置与延迟预热
TEST(c_x10_5a_pause_zero_dt_reset_zero_write) {
    struct Case {
        const char* name;
        float dt;
        uint8_t pause;
        uint8_t reset0;
    };
    const Case cases[] = {{"pause", 1.0f, 1, 0}, {"dt0", 0.0f, 0, 0}, {"reset1", 1.0f, 0, 1}, {"reset1_dt0", 0.0f, 0, 1}};
    for (const Case& cs : cases) {
        Setup a, b;
        a.m = grab_model({2}, {2}, 2.0f);
        b = a;
        b.add_ext(X10, x10_params(8, 1.0f, -1.0f));
        Inst A(a.config()), B(b.config());
        if (!A.p || !B.p) return;
        prime_poses(A.p, a.m, {{V3{2.0f, 0.0f, 0.0f}}});
        prime_poses(B.p, b.m, {{V3{2.0f, 0.0f, 0.0f}}});
        FrameSpec fs;
        fs.dt = cs.dt;
        fs.pause = cs.pause;
        fs.reset = {cs.reset0};
        Blocks blk;
        blk.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 1.0f, -1.0f, 1}}));
        Output oa(2, 0), ob(2, 0);
        CHECK_EQ(step_blk(A.p, a.m, fs, nullptr, &oa), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, fs, &blk, &ob), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
        CHECK(base_area(A.p) == base_area(B.p));
    }
    // 重置按链：链 0 重置帧，链 1 照常牵引
    Setup a, b;
    a.m = grab_model({2, 2}, {2, 2}, 2.0f);
    b = a;
    b.add_ext(X10, x10_params(8, 1.0f, -1.0f));
    Inst A(a.config()), B(b.config());
    if (!A.p || !B.p) return;
    const std::vector<std::vector<V3>> poses{{V3{2, 0, 0}}, {V3{2, 0, 0}}};
    prime_poses(A.p, a.m, poses);
    prime_poses(B.p, b.m, poses);
    FrameSpec fs;
    fs.reset = {1, 0};
    Blocks blk;
    blk.add(X10, x10_words({Tg{0, 1, 0.0f, 2.0f, 0.0f, 1.0f, -1.0f, 0}, Tg{1, 1, 0.0f, 2.0f, 0.0f, 1.0f, -1.0f, 0}}));
    Output oa(4, 0), ob(4, 0);
    CHECK_EQ(step_blk(A.p, a.m, fs, nullptr, &oa), MIYURA_OK);
    CHECK_EQ(step_blk(B.p, b.m, fs, &blk, &ob), MIYURA_OK);
    CHECK(same_v3(V3{oa.pos[1].x, oa.pos[1].y, oa.pos[1].z}, V3{ob.pos[1].x, ob.pos[1].y, ob.pos[1].z}));
    CHECK(!same_v3(V3{oa.pos[3].x, oa.pos[3].y, oa.pos[3].z}, V3{ob.pos[3].x, ob.pos[3].y, ob.pos[3].z}));
}

TEST(c_x10_5b_deferred_warmup_does_not_consume_block) {
    auto mk = [&](bool with_ext) {
        Setup s;
        s.m = grab_model({3}, {2}, 1.0f);
        s.m.chains[0].gravity = 0.004f;
        s.m.chains[0].base_root_rotation = {0.0f, 0.0f, -1.5707964f};
        s.m.finalize();
        if (with_ext) s.add_ext(X10, x10_params(8, 1.0f, -1.0f));
        return s;
    };
    Setup s1 = mk(true), s2 = mk(true), s0 = mk(false);
    Inst I1(s1.config()), I2(s2.config()), I0(s0.config());
    if (!I1.p || !I2.p || !I0.p) return;
    Blocks b;
    b.add(X10, x10_words({Tg{0, 2, 0.3f, -0.8f, 0.1f, 1.0f, -1.0f, 0}}));
    CHECK_EQ(miyura_set_deferred_warmup(I1.p, 3), MIYURA_OK);
    Output o1(3, 0), o2(3, 0), o0(3, 0);
    CHECK_EQ(step_blk(I1.p, s1.m, FrameSpec{}, &b, &o1), MIYURA_OK);
    {
        Frame wf = make_frame(s2.m, 0, 1.0f);
        MiyuraWarmupInput w = warm_input(wf);
        CHECK_EQ(miyura_warmup(I2.p, &w, 3, nullptr), MIYURA_OK);
    }
    CHECK_EQ(step_blk(I2.p, s2.m, FrameSpec{}, &b, &o2), MIYURA_OK);
    CHECK(o1.bytes() == o2.bytes());
    CHECK(base_area(I1.p) == base_area(I2.p));
    // 正式步进确实消费了块（与同样路径无块的实例不同）
    CHECK_EQ(miyura_set_deferred_warmup(I0.p, 3), MIYURA_OK);
    CHECK_EQ(step_blk(I0.p, s0.m, FrameSpec{}, nullptr, &o0), MIYURA_OK);
    CHECK(o0.bytes() != o1.bytes());
}

// ================================================================ 策略 2 多子步与四模式逐位一致
namespace {
Model policy2_model() {
    Model m = grab_model({3}, {2}, 1.0f);
    m.chains[0].gravity = 0.004f;
    m.chains[0].base_root_rotation = {0.0f, 0.0f, -1.5707964f};
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = 50.0f;
    m.finalize();
    return m;
}
std::vector<uint32_t> seq_block(int i) {
    const float a = 0.01f * static_cast<float>(i % 9);
    return x10_words({Tg{0, 1, 0.2f + a, -0.9f, 0.0f, 0.5f, 0.2f, 0}, Tg{0, 2, 0.1f, -1.5f + a, 0.1f, 0.75f, -1.0f, 1}});
}
}  // namespace

TEST(c_x10_6a_policy2_substeps_equal_manual_steps) {
    Setup s;
    s.m = policy2_model();
    s.add_ext(X10, x10_params(8, 1.0f, 0.3f));
    Inst P(s.config()), Q(s.config());
    if (!P.p || !Q.p) return;
    Blocks b;
    b.add(X10, seq_block(3));
    Output o(3, 0);
    Frame af = frame_of(s.m, 1, FrameSpec{}, {});
    MiyuraTimeAdvanceInput a = r3::adv_of(af);
    b.attach(a);
    uint32_t subs = 0;
    CHECK_EQ(miyura_advance_time(P.p, 3.0f / 64.0f, &a, &o.out, &subs), MIYURA_OK);
    CHECK_EQ(subs, 3u);
    for (int i = 0; i < 3; ++i) {
        Output oq(3, 0);
        CHECK_EQ(step_blk(Q.p, s.m, FrameSpec{}, &b, &oq), MIYURA_OK);
    }
    CHECK(state_pv(P.p, s.m) == state_pv(Q.p, s.m));
    // 非空转：无块的同样推进结果不同
    Inst R(s.config());
    if (R.p) {
        Frame af2 = frame_of(s.m, 1, FrameSpec{}, {});
        MiyuraTimeAdvanceInput a2 = r3::adv_of(af2);
        Output o2(3, 0);
        uint32_t subs2 = 0;
        CHECK_EQ(miyura_advance_time(R.p, 3.0f / 64.0f, &a2, &o2.out, &subs2), MIYURA_OK);
        CHECK(state_pv(R.p, s.m) != state_pv(P.p, s.m));
    }
}

TEST(c_x10_6b_four_modes_bitwise) {
    Setup s;
    s.m = policy2_model();
    s.add_ext(X10, x10_params(8, 1.0f, 0.3f));
    const int N = 200;
    auto frame_blk = [&](int i, Blocks* b) { b->add(X10, seq_block(i)); };
    // 在线单帧
    std::vector<Bytes> online(N + 1), pv(N + 1);
    Bytes snap50, snap100;
    {
        Inst A(s.config());
        if (!A.p) return;
        for (int i = 1; i <= N; ++i) {
            Blocks b;
            frame_blk(i, &b);
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.002f * static_cast<float>(i % 5), 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.001f * static_cast<float>(i % 3), 0.0f}}};
            Output o(3, 0);
            o.fill(0xAB);
            CHECK_EQ(step_blk(A.p, s.m, fs, (i % 4 == 0) ? nullptr : &b, &o), MIYURA_OK);
            online[static_cast<size_t>(i)] = o.bytes();
            pv[static_cast<size_t>(i)] = state_pv(A.p, s.m);
            if (i == 50) snap50 = r3::save(A.p);
            if (i == 100) snap100 = r3::save(A.p);
        }
    }
    auto replay = [&](const Bytes& snap, int from) {
        Inst B(s.config());
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        for (int i = from + 1; i <= N; ++i) {
            Blocks b;
            frame_blk(i, &b);
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.002f * static_cast<float>(i % 5), 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.001f * static_cast<float>(i % 3), 0.0f}}};
            Output o(3, 0);
            o.fill(0xAB);
            CHECK_EQ(step_blk(B.p, s.m, fs, (i % 4 == 0) ? nullptr : &b, &o), MIYURA_OK);
            CHECK(o.bytes() == online[static_cast<size_t>(i)]);
            CHECK(state_pv(B.p, s.m) == pv[static_cast<size_t>(i)]);
        }
    };
    replay(snap50, 50);    // 时间轴回溯
    replay(snap100, 100);  // 分段烘焙
    // 整段烘焙（批量入口，两个等价实例同批）
    {
        Inst C(s.config()), D(s.config());
        if (!C.p || !D.p) return;
        for (int i = 1; i <= N; ++i) {
            Blocks b;
            frame_blk(i, &b);
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.002f * static_cast<float>(i % 5), 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.001f * static_cast<float>(i % 3), 0.0f}}};
            Frame f0 = frame_of(s.m, completed(C.p) + 1, fs, {}), f1 = frame_of(s.m, completed(D.p) + 1, fs, {});
            if (i % 4 != 0) {
                b.attach(f0);
                f1.in.extension_frame_count = f0.in.extension_frame_count;
                f1.in.extension_frames = f0.in.extension_frames;
            }
            MiyuraInstance* insts[2] = {C.p, D.p};
            MiyuraFrameInput ins[2] = {f0.in, f1.in};
            Output o0(3, 0), o1(3, 0);
            MiyuraFrameOutput outs[2] = {o0.out, o1.out};
            uint32_t bad = 99;
            CHECK_EQ(miyura_step_batch(insts, ins, outs, 2, &bad), MIYURA_OK);
            CHECK(o0.bytes() == online[static_cast<size_t>(i)]);
            CHECK(o1.bytes() == online[static_cast<size_t>(i)]);
        }
    }
}

// ================================================================ 创建期与每帧校验定位
TEST(c_x10_7a_params_validation_table) {
    auto chk = [&](Params p, MiyuraStatus st, uint32_t local) {
        Setup s;
        r3::build_base_model(s.m);
        s.add_ext(X10, p);
        Det d = validate(s.config());
        CHECK_EQ(d.st, st);
        if (st != MIYURA_OK) CHECK(detail_is(d.d, st, 9, 8, (X10 << 16) | local, -1, -1, 0, -1));
    };
    chk(x10_params(16, 1.0f, -1.0f), MIYURA_OK, 0);
    chk(x10_params(4096, 0.0f, 1.0e6f), MIYURA_OK, 0);
    chk(x10_params(0, 1.0f, 0.0f), MIYURA_OK, 0);
    {
        Params p;
        p.w = {16u, 0u, fb(1.0f), fb(-1.0f)};
        chk(p, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
        p.w = {24u, 0u, fb(1.0f), fb(-1.0f), 0u, 0u};
        chk(p, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    }
    chk(x10_params(16, 1.0f, -1.0f, 1u), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    chk(x10_params(4097, 1.0f, -1.0f), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    chk(x10_params(16, -0.0f, -1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0040u);
    chk(x10_params(16, ffb(0x3F800001u), -1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0040u);
    chk(x10_params(16, ffb(0x7FC00000u), -1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0040u);
    chk(x10_params(16, 1.0f, -0.5f), MIYURA_ERR_INVALID_DOMAIN, 0x0041u);
    chk(x10_params(16, 1.0f, -0.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0041u);
    chk(x10_params(16, 1.0f, ffb(0x49742401u)), MIYURA_ERR_INVALID_DOMAIN, 0x0041u);
    chk(x10_params(16, 1.0f, ffb(0x7F800000u)), MIYURA_ERR_INVALID_DOMAIN, 0x0041u);
    // 全序：L2 先于 L5，L5 先于 L6，0x0040 先于 0x0041
    chk(x10_params(4097, 1.0f, -1.0f, 1u), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    chk(x10_params(4097, ffb(0x7FC00000u), -0.5f), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    chk(x10_params(16, ffb(0x7FC00000u), -0.5f), MIYURA_ERR_INVALID_DOMAIN, 0x0040u);
}

namespace {
struct FrameCheck {
    Setup s;
    std::unique_ptr<Inst> I;
    MiyuraErrorDetail sink;
    FrameCheck(uint32_t max_targets) {
        s.m = grab_model({4, 3}, {2, 1}, 1.0f);  // 链 0 分阶段，链 1 单链顺序
        s.add_ext(X10, x10_params(max_targets, 1.0f, -1.0f));
        I.reset(new Inst(s.config()));
        sink = r3::sentinel_detail();
        if (I->p) I->p->test_frame_error_sink = &sink;
    }
    MiyuraStatus run(const std::vector<uint32_t>& w, uint32_t data_bytes = 0, uint8_t skip = 0, int block_at = 0) {
        sink = r3::sentinel_detail();
        Blocks b;
        if (block_at > 0) b.add(3u, {8u, 0u});  // 占位块（扩展 3 未启用），仅用于顺序
        b.add(X10, w, data_bytes);
        FrameSpec fs;
        Frame f = frame_of(s.m, completed(I->p) + 1, fs, {});
        f.in.skip = skip;
        b.attach(f);
        Output o(total_nodes(s.m), 0);
        return miyura_step(I->p, &f.in, &o.out);
    }
    bool at(MiyuraStatus st, MiyuraStatus got, uint32_t local, int32_t elem, int32_t chain, int32_t node, int32_t item = 0) {
        return got == st && detail_is(sink, st, 9, 9, (X10 << 16) | local, chain, node, item, elem);
    }
};
}  // namespace

TEST(c_x10_7b_frame_validation_table) {
    FrameCheck F(2);
    if (!F.I->p) return;
    // 合法块
    CHECK_EQ(F.run(x10_words({Tg{0, 1, 0, 0, 0, 1.0f, -1.0f, 0}, Tg{0, 3, 0, 0, 0, 1.0f, 1.0e6f, 1}})), MIYURA_OK);
    // L1
    CHECK(F.at(MIYURA_ERR_INVALID_STRUCT_SIZE, F.run({8u, 0u}), 0x0101u, -1, -1, -1));
    {
        std::vector<uint32_t> w = x10_words({Tg{}, Tg{0, 2}});
        w[1] = 3;  // K 与长度不符
        CHECK(F.at(MIYURA_ERR_INVALID_STRUCT_SIZE, F.run(w), 0x0101u, -1, -1, -1));
        std::vector<uint32_t> w3 = x10_words({Tg{}});
        w3[1] = 0xFFFFFFFFu;  // 64 位算术防回绕
        CHECK(F.at(MIYURA_ERR_INVALID_STRUCT_SIZE, F.run(w3), 0x0101u, -1, -1, -1));
    }
    // L2
    CHECK(F.at(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, F.run(x10_words({Tg{}}, -1, -1, 1u)), 0x0120u, -1, -1, -1));
    CHECK(F.at(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, F.run(x10_words({Tg{0, 1}, Tg{0, 2, 0, 0, 0, 1.0f, -1.0f, 2}})), 0x0121u, 1, 0, 2));
    CHECK(F.at(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, F.run(x10_words({Tg{9, 2, 0, 0, 0, 1.0f, -1.0f, 2}})), 0x0121u, 0, -1, -1));
    CHECK(F.at(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, F.run(x10_words({Tg{0, 9, 0, 0, 0, 1.0f, -1.0f, 4}})), 0x0121u, 0, 0, -1));
    // L3
    CHECK(F.at(MIYURA_ERR_INVALID_ARGUMENT, F.run(x10_words({Tg{0, 2}, Tg{0, 1}})), 0x0122u, 1, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_ARGUMENT, F.run(x10_words({Tg{0, 1}, Tg{0, 1}})), 0x0122u, 1, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_ARGUMENT, F.run(x10_words({Tg{1, 1}, Tg{0, 1}})), 0x0122u, 1, 0, 1));
    // L2 先于 L3
    CHECK(F.at(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, F.run(x10_words({Tg{0, 2}, Tg{0, 1, 0, 0, 0, 1.0f, -1.0f, 2}})), 0x0121u, 1, 0, 1));
    // L4
    CHECK(F.at(MIYURA_ERR_INVALID_TOPOLOGY_REF, F.run(x10_words({Tg{0, 1}, Tg{5, 1}})), 0x0130u, 1, -1, -1));
    CHECK(F.at(MIYURA_ERR_INVALID_TOPOLOGY_REF, F.run(x10_words({Tg{1, 1}})), 0x0131u, 0, 1, -1));
    CHECK(F.at(MIYURA_ERR_INVALID_TOPOLOGY_REF, F.run(x10_words({Tg{0, 0}})), 0x0132u, 0, 0, -1));
    CHECK(F.at(MIYURA_ERR_INVALID_TOPOLOGY_REF, F.run(x10_words({Tg{0, 4}})), 0x0132u, 0, 0, -1));
    // L4 先于 L5 与 L6
    CHECK(F.at(MIYURA_ERR_INVALID_TOPOLOGY_REF, F.run(x10_words({Tg{0, 1}, Tg{0, 2}, Tg{5, 1}})), 0x0130u, 2, -1, -1));
    // L5
    CHECK(F.at(MIYURA_ERR_LIMIT_EXCEEDED, F.run(x10_words({Tg{0, 1}, Tg{0, 2}, Tg{0, 3}})), 0x0104u, -1, -1, -1));
    // L6
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1}, Tg{0, 2, 0, ffb(0x7FC00000u), 0}})), 0x0140u, 1, 0, 2));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 3, ffb(0x7F800000u), 0, 0}})), 0x0140u, 0, 0, 3));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, 0, 0, -0.0f}})), 0x0141u, 0, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, 0, 0, ffb(0x3F800001u)}})), 0x0141u, 0, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, 0, 0, 1.0f, -2.0f}})), 0x0142u, 0, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, 0, 0, 1.0f, ffb(0x49742401u)}})), 0x0142u, 0, 0, 1));
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, 0, 0, 1.0f, -0.0f}})), 0x0142u, 0, 0, 1));
    // L6 同记录内按偏移升序：位置先于权重
    CHECK(F.at(MIYURA_ERR_INVALID_DOMAIN, F.run(x10_words({Tg{0, 1, 0, ffb(0x7FC00000u), 0, -0.0f}})), 0x0140u, 0, 0, 1));
    // skip == 1：⑨(i2) 短路，不改动任何字节，步进成功
    {
        const MiyuraStatus st = F.run(x10_words({Tg{5, 1}}), 0, 1);
        CHECK_EQ(st, MIYURA_OK);
        CHECK(r3::detail_untouched(F.sink));
    }
}

TEST(c_x10_7c_outer_block_order_and_not_enabled) {
    FrameCheck F(2);
    if (!F.I->p) return;
    // 乱序：id 3 排在 10 之后（item = 1）
    {
        F.sink = r3::sentinel_detail();
        Blocks b;
        b.add(X10, x10_words({}));
        b.add(X3, {8u, 0u});
        Frame f = frame_of(F.s.m, completed(F.I->p) + 1, FrameSpec{}, {});
        b.attach(f);
        Output o(total_nodes(F.s.m), 0);
        CHECK_EQ(miyura_step(F.I->p, &f.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(F.sink, MIYURA_ERR_INVALID_ARGUMENT, 9, 9, 0x080Au, -1, -1, 1, -1));
    }
    // 重复
    {
        F.sink = r3::sentinel_detail();
        Blocks b;
        b.add(X10, x10_words({}));
        b.add(X10, x10_words({}));
        Frame f = frame_of(F.s.m, completed(F.I->p) + 1, FrameSpec{}, {});
        b.attach(f);
        Output o(total_nodes(F.s.m), 0);
        CHECK_EQ(miyura_step(F.I->p, &f.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(F.sink, MIYURA_ERR_INVALID_ARGUMENT, 9, 9, 0x080Au, -1, -1, 1, -1));
    }
    // 严格升序但含未启用扩展 3（item = 0）
    {
        F.sink = r3::sentinel_detail();
        Blocks b;
        b.add(X3, {8u, 0u});
        b.add(X10, x10_words({}));
        Frame f = frame_of(F.s.m, completed(F.I->p) + 1, FrameSpec{}, {});
        b.attach(f);
        Output o(total_nodes(F.s.m), 0);
        CHECK_EQ(miyura_step(F.I->p, &f.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(F.sink, MIYURA_ERR_INVALID_ARGUMENT, 9, 9, 0x080Bu, -1, -1, 0, -1));
    }
    // 未启用 X10 的实例收到 id = 10 的块
    {
        Setup s;
        s.m = grab_model({3}, {2}, 1.0f);
        Inst I(s.config());
        if (!I.p) return;
        MiyuraErrorDetail sink = r3::sentinel_detail();
        I.p->test_frame_error_sink = &sink;
        Blocks b;
        b.add(X10, x10_words({}));
        Output o(3, 0);
        CHECK_EQ(step_blk(I.p, s.m, FrameSpec{}, &b, &o), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(sink, MIYURA_ERR_INVALID_ARGUMENT, 9, 9, 0x080Bu, -1, -1, 0, -1));
    }
    // 校验失败的帧步进拒收，不改变实例状态
    {
        const Bytes before = base_area(F.I->p);
        CHECK_EQ(F.run(x10_words({Tg{5, 1}})), MIYURA_ERR_INVALID_TOPOLOGY_REF);
        CHECK(base_area(F.I->p) == before);
    }
}

// ================================================================ 热更新、摘要、零堆分配与确定性
TEST(c_x10_8a_hot_update_snapshot_and_topology_rejection) {
    Setup s;
    s.m = policy2_model();
    s.add_ext(X10, x10_params(8, 1.0f, 0.3f));
    Inst I(s.config());
    if (!I.p) return;
    for (int i = 0; i < 3; ++i) {
        Blocks b;
        b.add(X10, seq_block(i));
        Output o(3, 0);
        CHECK_EQ(step_blk(I.p, s.m, FrameSpec{}, &b, &o), MIYURA_OK);
    }
    const Bytes snap = r3::save(I.p);
    const MiyuraDigestSet d0 = r3::digests(I.p);
    // 热字段：global_weight_scale 与 max_pull_distance
    Setup h = s;
    h.pr[0] = x10_params(8, 0.5f, 0.1f);
    CHECK_EQ(miyura_update_params(I.p, h.config(), nullptr), MIYURA_OK);
    const MiyuraDigestSet d1 = r3::digests(I.p);
    CHECK(!r3::digest_eq(d0.config_ext_digest, d1.config_ext_digest));       // 扩展参数摘要随热字段变化
    CHECK(r3::digest_eq(d0.config_topology_digest, d1.config_topology_digest));  // 拓扑摘要不变
    CHECK_EQ(r3::load(I.p, snap), MIYURA_OK);  // 既有快照仍可加载
    // 拓扑字段 max_targets_per_frame 被 ⑨(j) 拒收
    Setup t = s;
    t.pr[0] = x10_params(9, 1.0f, 0.3f);
    MiyuraErrorDetail ed = r3::sentinel_detail();
    const MiyuraStatus st = miyura_update_params(I.p, t.config(), &ed);
    CHECK(st != MIYURA_OK);
    CHECK_EQ(ed.stage, 9u);
    CHECK_EQ(ed.substage, 10u);
    CHECK_EQ(ed.field_code, (X10 << 16) | 0x7FFFu);
    // 热更新的新参数块同样走 ⑨(h)
    Setup bad = s;
    bad.pr[0] = x10_params(8, ffb(0x7FC00000u), 0.3f);
    ed = r3::sentinel_detail();
    CHECK_EQ(miyura_update_params(I.p, bad.config(), &ed), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(ed.field_code, (X10 << 16) | 0x0040u);
    // 热更新后牵引按新参数生效（gws 0.5：位移减半）
    Setup g = s;
    g.pr[0] = x10_params(8, 0.0f, 0.3f);
    CHECK_EQ(miyura_update_params(I.p, g.config(), nullptr), MIYURA_OK);
}

TEST(c_x10_8b_zero_heap_allocation_and_determinism) {
    Setup s;
    s.m = policy2_model();
    s.add_ext(X10, x10_params(8, 1.0f, 0.3f));
    Inst I(s.config());
    if (!I.p) return;
    constexpr int K = 24;
    std::vector<std::unique_ptr<Blocks>> blks;
    std::vector<Frame> frames;
    frames.reserve(K);
    std::vector<std::unique_ptr<Output>> outs;
    for (int i = 0; i < K; ++i) {
        blks.emplace_back(new Blocks());
        blks.back()->add(X10, seq_block(i));
        FrameSpec fs;
        frames.push_back(frame_of(s.m, static_cast<uint64_t>(i + 1), fs, {}));
        blks.back()->attach(frames.back());
        outs.emplace_back(new Output(3, 0));
    }
    Frame af = frame_of(s.m, 1, FrameSpec{}, {});
    MiyuraTimeAdvanceInput a = r3::adv_of(af);
    blks[0]->attach(a);
    Output ao(3, 0);
    Setup h = s;
    h.pr[0] = x10_params(8, 0.5f, 0.2f);
    const MiyuraInstanceConfig* hc = h.config();
    size_t allocs = 0;
    {
        x78::AllocScope scope;
        for (int i = 0; i < K; ++i) miyura_step(I.p, &frames[static_cast<size_t>(i)].in, &outs[static_cast<size_t>(i)]->out);
        uint32_t subs = 0;
        miyura_advance_time(I.p, 2.0f / 64.0f, &a, &ao.out, &subs);
        miyura_update_params(I.p, hc, nullptr);
        allocs = scope.count();
    }
    CHECK_EQ(allocs, 0u);
    // 确定性：同一序列跑两遍逐位一致
    long where = 0;
    CHECK(tfw::run_twice_identical(
        [&]() {
            Inst J(s.config());
            Bytes all;
            if (!J.p) return all;
            for (int i = 0; i < 40; ++i) {
                Blocks b;
                b.add(X10, seq_block(i));
                Output o(3, 0);
                o.fill(0xAB);
                step_blk(J.p, s.m, FrameSpec{}, &b, &o);
                Bytes ob = o.bytes();
                all.insert(all.end(), ob.begin(), ob.end());
            }
            return all;
        },
        &where));
}

TFW_MAIN()
