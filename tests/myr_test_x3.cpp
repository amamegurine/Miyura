// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参考值（oracle）按在测试侧独立编码（核心 vecmath 的 transform/inverse_point/limit 与正确舍入 sqrt）。
// 观测方法：未启用 X3 的对照实例 A 在 P2 末尾（夹具排在 X3 之后）读得“X3 之前”的节点位置，作为 oracle 输入；
// 启用实例 B 在 P3 读得结果，二者从同一前态出发。
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "myr_x103_common.h"

using namespace x103;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t X3 = 3u;
constexpr uint32_t X10 = 10u;
constexpr uint32_t X1 = 1u;

struct Pl {
    uint32_t chain = 0, first = 1, count = 1, flags = 0;
    float nx = 0.0f, ny = 0.0f, nz = 1.0f, off = 0.0f;
};
// 参数块；ss / E / P 可单独覆写头部字段以构造反例
Params x3_params(const std::vector<V3>& centers, const std::vector<float>& radii, const std::vector<Pl>& planes, int64_t ss = -1,
                 int64_t E = -1, int64_t P = -1, uint32_t reserved = 0) {
    Params p;
    const uint32_t e = static_cast<uint32_t>(centers.size());
    const uint32_t k = static_cast<uint32_t>(planes.size());
    p.w.push_back(ss >= 0 ? static_cast<uint32_t>(ss) : 16u + 16u * e + 32u * k);
    p.w.push_back(E >= 0 ? static_cast<uint32_t>(E) : e);
    p.w.push_back(P >= 0 ? static_cast<uint32_t>(P) : k);
    p.w.push_back(reserved);
    for (const V3& c : centers) {
        p.w.push_back(fb(c.x));
        p.w.push_back(fb(c.y));
        p.w.push_back(fb(c.z));
    }
    for (float r : radii) p.w.push_back(fb(r));
    for (const Pl& q : planes) {
        p.w.push_back(q.chain);
        p.w.push_back(q.first);
        p.w.push_back(q.count);
        p.w.push_back(q.flags);
        p.w.push_back(fb(q.nx));
        p.w.push_back(fb(q.ny));
        p.w.push_back(fb(q.nz));
        p.w.push_back(fb(q.off));
    }
    return p;
}
Params x3_neutral() { return x3_params({}, {}, {}); }

miyura::M4 to_m4(const MiyuraMat4x4& m) {
    miyura::M4 r;
    std::memcpy(&r, &m, sizeof r);
    return r;
}

// oracle（单链）。p[0] 为根；返回修复后的位置，pre 为修复前，touched 为触及标记
struct X3Oracle {
    std::vector<V3> p, pre;
    std::vector<bool> touched;
};
X3Oracle oracle_x3(std::vector<V3> p, const miyura::M4& Mr, const std::vector<V3>& centers, const std::vector<float>& radii,
                   const std::vector<Pl>& planes, const std::vector<float>& node_r, const std::vector<float>& L, float sx) {
    using namespace miyura;
    const size_t N = p.size();
    X3Oracle o;
    o.touched.assign(N, false);
    for (size_t i = 1; i < N && !centers.empty(); ++i) {
        const V3 ci = transform_point(Mr, centers[i - 1]);
        const V3 d{p[i].x - ci.x, p[i].y - ci.y, p[i].z - ci.z};
        const float q = len2(d);
        const float R = radii[i - 1];
        if (q > (R * R)) {
            const float s = R / sqrt_f32(q);
            p[i] = V3{ci.x + (s * d.x), ci.y + (s * d.y), ci.z + (s * d.z)};
            o.touched[i] = true;
        }
    }
    for (const Pl& pl : planes) {
        const V3 n{pl.nx, pl.ny, pl.nz};
        for (uint32_t t = 0; t < pl.count; ++t) {
            const size_t i = pl.first + t;
            const V3 q = inverse_point(Mr, p[i]);
            float s = dot(n, q) - pl.off;
            if (pl.flags & 1u) s = s - node_r[i];
            if (s < 0.0f) {
                const V3 q2{q.x - (n.x * s), q.y - (n.y * s), q.z - (n.z * s)};
                p[i] = transform_point(Mr, q2);
                o.touched[i] = true;
            }
        }
    }
    o.pre = p;
    for (size_t i = 1; i < N; ++i)
        if (o.touched[i]) p[i] = limit(p[i], p[i - 1], sx * L[i]);
    o.p = p;
    return o;
}

// 一次 A/B 对照：A 未启用，B 启用 X3（及额外扩展）；两者同一前态、同一帧
struct X3Run {
    Setup sa, sb;
    std::unique_ptr<Inst> A, B;
    Trace ta, tb;
    miyura::M4 Mr{};
    std::vector<V3> pre;  // A 在 P2 末尾的 [根, 非根...]
    std::vector<V3> b2, b3;
    std::vector<float> node_r, L;
    Output oa, ob;
    bool ok = false;
    X3Run(Model m, Params x3p, const std::vector<std::vector<V3>>& poses, const FrameSpec& fs, const Tweak& tw = nullptr,
          const std::vector<MiyuraBoneTransform>& bones = {}, std::vector<std::pair<uint32_t, Params>> extra = {}, Blocks* blk = nullptr)
        : oa(total_nodes(m), 0), ob(total_nodes(m), 0) {
        sa.m = m;
        sb.m = m;
        for (auto& e : extra) {
            sa.add_ext(e.first, e.second);
            sb.add_ext(e.first, e.second);
        }
        sb.add_ext(X3, x3p);
        sa.add_ext(F_POS_A, rec_params(PT_P2));
        sb.add_ext(F_POS_A, rec_params(PT_P2));
        sb.add_ext(F_POS_B, rec_params(PT_P3));
        A.reset(new Inst(sa.config()));
        B.reset(new Inst(sb.config()));
        if (!A->p || !B->p) return;
        ta.attach(A->p);
        tb.attach(B->p);
        prime_poses(A->p, m, poses, bones, tw);
        prime_poses(B->p, m, poses, bones, tw);
        ta.clear();
        tb.clear();
        CHECK_EQ(step_blk(A->p, m, fs, blk, &oa, bones, tw), MIYURA_OK);
        CHECK_EQ(step_blk(B->p, m, fs, blk, &ob, bones, tw), MIYURA_OK);
        std::vector<float> fa, f2, f3;
        CHECK(ta.pos(PT_P2, 0, F_POS_A, &fa));
        CHECK(tb.pos(PT_P2, 0, F_POS_A, &f2));
        CHECK(tb.pos(PT_P3, 0, F_POS_B, &f3));
        const uint32_t nn = m.chains[0].node_count - 1;
        if (fa.size() != 3 * nn || f2.size() != 3 * nn || f3.size() != 3 * nn) return;
        pre.push_back(node_p(A->p, 0));
        b2.push_back(node_p(B->p, 0));
        b3.push_back(node_p(B->p, 0));
        for (uint32_t i = 0; i < nn; ++i) {
            pre.push_back(v3at(fa, i));
            b2.push_back(v3at(f2, i));
            b3.push_back(v3at(f3, i));
        }
        const miyura::ChainParam& ch = B->p->model.chains[0];
        MiyuraMat4x4 par = tu::mat_identity();
        {  // 与帧一致的父变换
            Frame f = frame_of(m, 1, fs, bones, tw);
            par = f.parents[0];
        }
        Mr = miyura::build_root_basis(to_m4(par), miyura::hadamard(ch.t_local, V3{1.0f, 1.0f, 1.0f}), ch.a_base);
        node_r.assign(m.chains[0].node_count, 0.0f);
        L.assign(m.chains[0].node_count, 0.0f);
        for (uint32_t i = 1; i <= nn; ++i) {
            node_r[i] = B->p->model.node(0, i).r;
            L[i] = B->p->model.node(0, i).L;
        }
        ok = true;
    }
    bool same_as_oracle(const X3Oracle& o) const {
        for (size_t i = 1; i < b3.size(); ++i)
            if (!same_v3(b3[i], o.p[i])) return false;
        return true;
    }
};

FrameSpec with_force(std::vector<MiyuraVec3> f) {
    FrameSpec fs;
    fs.force = {std::move(f)};
    return fs;
}

}  // namespace

// ================================================================ 中性与无作用
TEST(c_x3_1_neutral_and_inert_bitwise_120_frames) {
    auto mk = [](int kind) {
        Setup s;
        r3::build_base_model(s.m);  // 链 {4,3,3}，T = 7，三链均在分阶段群组
        std::vector<V3> cen(7, V3{0.0f, 0.0f, 0.0f});
        std::vector<float> rad(7, 1.0e6f);
        std::vector<Pl> pls;
        for (uint32_t c = 0; c < 3; ++c) {
            Pl p;
            p.chain = c;
            p.first = 1;
            p.count = (c == 0 ? 3u : 2u);
            p.flags = (c == 1) ? 1u : 0u;
            p.off = -1.0e6f;
            pls.push_back(p);
        }
        if (kind == 1) s.add_ext(X3, x3_neutral());
        if (kind == 2) s.add_ext(X3, x3_params(cen, rad, pls));
        return s;
    };
    Setup a = mk(0), b = mk(1), c = mk(2);
    Setup ha = a, hb = b, hc = c;
    for (Setup* h : {&ha, &hb, &hc}) r3::tweak_hot(h->m);
    {  // 热更新：中心、半径、平面法向（仍单位）与偏移
        std::vector<V3> cen(7, V3{0.5f, -0.25f, 0.125f});
        std::vector<float> rad(7, 5.0e5f);
        std::vector<Pl> pls;
        for (uint32_t k = 0; k < 3; ++k) {
            Pl p;
            p.chain = k;
            p.first = 1;
            p.count = (k == 0 ? 3u : 2u);
            p.flags = (k == 1) ? 1u : 0u;
            p.nx = 1.0f;
            p.nz = 0.0f;
            p.off = -2.0e6f;
            pls.push_back(p);
        }
        hc.pr[0] = x3_params(cen, rad, pls);
    }
    equiv_sequence({&a, &b, &c}, {&ha, &hb, &hc}, 120);
}

TEST(c_x3_1b_active_changes_output) {  // 非空转对照
    Setup a, b;
    r3::build_base_model(a.m);
    b = a;
    std::vector<V3> cen(7, V3{0.0f, 0.0f, 0.0f});
    b.add_ext(X3, x3_params(cen, std::vector<float>(7, 0.01f), {}));
    Inst A(a.config()), B(b.config());
    if (!A.p || !B.p) return;
    bool differ = false;
    for (int i = 1; i <= 4; ++i) {
        Output oa(total_nodes(a.m), total_terminals(a.m)), ob(total_nodes(a.m), total_terminals(a.m));
        const std::vector<MiyuraBoneTransform> bones{{7u, mat_translate(0.05f, -0.1f, 0.0f)}, {8u, mat_translate(0.05f, -0.1f, 0.0f)},
                                                     {9u, mat_translate(0.05f, -0.1f, 0.0f)}, {10u, mat_translate(0.05f, -0.1f, 0.0f)}};
        CHECK_EQ(step_blk(A.p, a.m, FrameSpec{}, nullptr, &oa, bones), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, FrameSpec{}, nullptr, &ob, bones), MIYURA_OK);
        if (oa.bytes() != ob.bytes()) differ = true;
    }
    CHECK(differ);
}

// ================================================================ 包络位级
TEST(c_x3_2_envelope_bitwise) {
    Model m = grab_model({4}, {2}, 1.0f);
    const std::vector<V3> cen{V3{1, 0, 0}, V3{2, 0, 0}, V3{3, 0, 0}};
    const std::vector<float> rad{0.1f, 0.1f, 0.1f};
    X3Run R(m, x3_params(cen, rad, {}), {{V3{1, 0, 0}, V3{2, 0, 0}, V3{3, 0, 0}}},
            with_force({MiyuraVec3{0, 0, 0}, MiyuraVec3{0, 0, 0}, MiyuraVec3{0.0f, 0.5f, 0.0f}}));
    if (!R.ok) return;
    const X3Oracle o = oracle_x3(R.pre, R.Mr, cen, rad, {}, R.node_r, R.L, 1.0f);
    CHECK(R.same_as_oracle(o));
    CHECK(o.touched[3] && !o.touched[1] && !o.touched[2]);
    // 未触及节点 1、2 位模式不变
    CHECK(same_v3(R.b3[1], R.pre[1]));
    CHECK(same_v3(R.b3[2], R.pre[2]));
    CHECK(same_v3(R.b2[1], R.pre[1]) && same_v3(R.b2[2], R.pre[2]));
    // 节点 3 在阶段 B 被推离中心（> R），修复前距中心不大于 R(1 + 4ε)
    const V3 c3 = miyura::transform_point(R.Mr, cen[2]);
    auto dist = [&](V3 p) { return miyura::sqrt_f32(miyura::len2(V3{p.x - c3.x, p.y - c3.y, p.z - c3.z})); };
    CHECK(dist(R.pre[3]) > 0.1f);
    CHECK(dist(o.pre[3]) <= 0.1f * (1.0f + 4.0f * 1.1920929e-7f));
    CHECK(same_v3(R.b2[3], R.b3[3]));
}

TEST(c_x3_2b_zero_radius_and_nan_guard) {
    // R = +0：节点被收回中心；q 恰为 0 时（节点已在中心）不进入分支，不写位置
    Model m = grab_model({3}, {2}, 1.0f);
    const std::vector<V3> cen{V3{1, 0, 0}, V3{2, 0, 0}};
    const std::vector<float> rad{0.0f, 0.0f};
    X3Run R(m, x3_params(cen, rad, {}), {{V3{1, 0, 0}, V3{2, 0, 0}}}, with_force({MiyuraVec3{0.0f, 0.2f, 0.0f}, MiyuraVec3{0, 0, 0}}));
    if (!R.ok) return;
    const X3Oracle o = oracle_x3(R.pre, R.Mr, cen, rad, {}, R.node_r, R.L, 1.0f);
    CHECK(R.same_as_oracle(o));
    CHECK(o.touched[1]);
    CHECK(near3(R.b3[1], V3{1.0f, 0.0f, 0.0f}, 1e-6f));
    // 节点恰在中心（q == 0）：q > R*R 为假，不写位置、不触及
    X3Run R2(m, x3_params(cen, rad, {}), {{V3{1, 0, 0}, V3{2, 0, 0}}}, FrameSpec{});
    if (!R2.ok) return;
    const X3Oracle o2 = oracle_x3(R2.pre, R2.Mr, cen, rad, {}, R2.node_r, R2.L, 1.0f);
    CHECK(R2.same_as_oracle(o2));
    CHECK(!o2.touched[1] && !o2.touched[2]);
    CHECK(same_v3(R2.b3[1], R2.pre[1]) && same_v3(R2.b3[2], R2.pre[2]));
}

// ================================================================ 背挡位级
TEST(c_x3_3_plane_handworked_and_general_rotation) {
    Model m = grab_model({4}, {2}, 1.2f);
    for (auto& n : m.nodes[0]) n.collision_radius = 0.05f;
    m.finalize();
    Pl pl;
    pl.first = 1;
    pl.count = 3;
    pl.flags = 1;
    const std::vector<std::vector<V3>> poses{{V3{1.0f, 0.0f, -0.2f}, V3{2.0f, 0.0f, 0.05f}, V3{3.0f, 0.0f, 0.3f}}};
    {  // 单位父变换：手算 s = -0.25，q'z = 0.05
        X3Run R(m, x3_params({}, {}, {pl}), poses, FrameSpec{});
        if (!R.ok) return;
        const X3Oracle o = oracle_x3(R.pre, R.Mr, {}, {}, {pl}, R.node_r, R.L, 1.0f);
        CHECK(R.same_as_oracle(o));
        CHECK(near3(R.b3[1], V3{R.pre[1].x, R.pre[1].y, 0.05f}, 1e-5f));
        CHECK(o.touched[1] && !o.touched[2] && !o.touched[3]);
        CHECK(same_v3(R.b3[2], R.pre[2]));  // z = 0.05 = r：s = 0，不作用
        CHECK(same_v3(R.b3[3], R.pre[3]));
    }
    {  // 一般旋转父变换：与 oracle 逐位一致
        Tweak tw = [](Frame& f) { f.parents[0] = mat_rot_z(0.4, 0.3f, -0.2f, 0.5f); };
        X3Run R(m, x3_params({}, {}, {pl}), poses, FrameSpec{}, tw);
        if (!R.ok) return;
        const X3Oracle o = oracle_x3(R.pre, R.Mr, {}, {}, {pl}, R.node_r, R.L, 1.0f);
        CHECK(R.same_as_oracle(o));
        CHECK(o.touched[1]);
    }
    {  // 不使用节点半径：裕量 0
        Pl p2 = pl;
        p2.flags = 0;
        X3Run R(m, x3_params({}, {}, {p2}), poses, FrameSpec{});
        if (!R.ok) return;
        const X3Oracle o = oracle_x3(R.pre, R.Mr, {}, {}, {p2}, R.node_r, R.L, 1.0f);
        CHECK(R.same_as_oracle(o));
        CHECK(near3(R.b3[1], V3{R.pre[1].x, R.pre[1].y, 0.0f}, 1e-5f));
    }
}

// ================================================================ 与碰撞的先后
TEST(c_x3_4_collision_after_envelope) {
    Model m = grab_model({2}, {2}, 3.0f);
    MiyuraStaticCollider sc{};
    sc.type = MIYURA_COLLIDER_SPHERE;
    sc.bone_id_a = 7;
    sc.bone_id_b = MIYURA_BONE_ID_NONE;
    sc.radius = 0.5f;
    m.prim[0].push_back(sc);
    m.finalize();
    const std::vector<MiyuraBoneTransform> bones{{7u, mat_translate(0.0f, 2.0f, 0.0f)}};
    const std::vector<V3> cen{V3{0.0f, 2.1f, 0.0f}};
    X3Run R(m, x3_params(cen, {0.0f}, {}), {{V3{3.0f, 0.0f, 0.0f}}}, FrameSpec{}, nullptr, bones);
    if (!R.ok) return;
    auto dist = [](V3 p) { return miyura::sqrt_f32(miyura::len2(V3{p.x, p.y - 2.0f, p.z})); };
    CHECK(near3(R.b2[1], V3{0.0f, 2.1f, 0.0f}, 1e-5f));
    CHECK(dist(R.b2[1]) < 0.5f);
    CHECK(dist(R.b3[1]) >= 0.5f - 1e-4f);
    CHECK(dist(V3{R.ob.pos[1].x, R.ob.pos[1].y, R.ob.pos[1].z}) >= 0.5f - 1e-4f);
}

// ================================================================ 单侧性
TEST(c_x3_5_one_sided) {
    Model m = grab_model({3}, {2}, 1.2f);
    Pl pl;
    pl.first = 1;
    pl.count = 2;
    X3Run R(m, x3_params({}, {}, {pl}), {{V3{1.0f, 0.0f, 0.1f}, V3{2.0f, 0.0f, -0.3f}}}, FrameSpec{});
    if (!R.ok) return;
    const X3Oracle o = oracle_x3(R.pre, R.Mr, {}, {}, {pl}, R.node_r, R.L, 1.0f);
    CHECK(R.same_as_oracle(o));
    CHECK(same_v3(R.b3[1], R.pre[1]));  // 允许侧：位模式不变
    CHECK(o.touched[2] && !o.touched[1]);
    const V3 q = miyura::inverse_point(R.Mr, R.b3[2]);
    CHECK(q.z >= 0.0f);  // 越过一次后落在平面上或允许侧
    // 多平面：同节点后续平面读取前一条改写后的最新位置
    Pl a = pl, b = pl;
    a.nx = 0.0f;
    a.ny = 1.0f;
    a.nz = 0.0f;
    a.off = 0.2f;
    a.count = 1;
    a.first = 2;  // 键 (0,2)
    b.count = 1;
    b.first = 2;  // 键 (0,2)：同键保持数组次序
    X3Run R2(m, x3_params({}, {}, {a, b}), {{V3{1.0f, 0.0f, 0.1f}, V3{2.0f, 0.0f, -0.3f}}}, FrameSpec{});
    if (!R2.ok) return;
    const X3Oracle o2 = oracle_x3(R2.pre, R2.Mr, {}, {}, {a, b}, R2.node_r, R2.L, 1.0f);
    CHECK(R2.same_as_oracle(o2));
    CHECK(o2.touched[2]);
}

// ================================================================ 重置与零步长
TEST(c_x3_6_reset_and_zero_dt_zero_write) {
    struct Case {
        float dt;
        uint8_t pause;
        uint8_t reset0;
    };
    const Case cases[] = {{1.0f, 1, 0}, {0.0f, 0, 0}, {1.0f, 0, 1}, {0.0f, 0, 1}};
    const std::vector<V3> cen{V3{5.0f, 5.0f, 5.0f}};
    for (const Case& cs : cases) {
        Setup a, b;
        a.m = grab_model({2}, {2}, 2.0f);
        b = a;
        b.add_ext(X3, x3_params(cen, {0.0f}, {}));
        Inst A(a.config()), B(b.config());
        if (!A.p || !B.p) return;
        prime_poses(A.p, a.m, {{V3{2.0f, 0.0f, 0.0f}}});
        prime_poses(B.p, b.m, {{V3{2.0f, 0.0f, 0.0f}}});
        FrameSpec fs;
        fs.dt = cs.dt;
        fs.pause = cs.pause;
        fs.reset = {cs.reset0};
        Output oa(2, 0), ob(2, 0);
        CHECK_EQ(step_blk(A.p, a.m, fs, nullptr, &oa), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, fs, nullptr, &ob), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
        CHECK(base_area(A.p) == base_area(B.p));
    }
    {  // 非空转：正常帧确有作用
        Setup a, b;
        a.m = grab_model({2}, {2}, 2.0f);
        b = a;
        b.add_ext(X3, x3_params(cen, {0.0f}, {}));
        Inst A(a.config()), B(b.config());
        if (!A.p || !B.p) return;
        prime_poses(A.p, a.m, {{V3{2.0f, 0.0f, 0.0f}}});
        prime_poses(B.p, b.m, {{V3{2.0f, 0.0f, 0.0f}}});
        Output oa(2, 0), ob(2, 0);
        CHECK_EQ(step_blk(A.p, a.m, FrameSpec{}, nullptr, &oa), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, FrameSpec{}, nullptr, &ob), MIYURA_OK);
        CHECK(oa.bytes() != ob.bytes());
    }
    {  // 按链：链 0 重置帧不作用，链 1 照常
        Setup a, b;
        a.m = grab_model({2, 2}, {2, 2}, 2.0f);
        b = a;
        b.add_ext(X3, x3_params({V3{5, 5, 5}, V3{5, 5, 5}}, {0.0f, 0.0f}, {}));
        Inst A(a.config()), B(b.config());
        if (!A.p || !B.p) return;
        const std::vector<std::vector<V3>> poses{{V3{2, 0, 0}}, {V3{2, 0, 0}}};
        prime_poses(A.p, a.m, poses);
        prime_poses(B.p, b.m, poses);
        FrameSpec fs;
        fs.reset = {1, 0};
        Output oa(4, 0), ob(4, 0);
        CHECK_EQ(step_blk(A.p, a.m, fs, nullptr, &oa), MIYURA_OK);
        CHECK_EQ(step_blk(B.p, b.m, fs, nullptr, &ob), MIYURA_OK);
        CHECK(same_v3(V3{oa.pos[1].x, oa.pos[1].y, oa.pos[1].z}, V3{ob.pos[1].x, ob.pos[1].y, ob.pos[1].z}));
        CHECK(!same_v3(V3{oa.pos[3].x, oa.pos[3].y, oa.pos[3].z}, V3{ob.pos[3].x, ob.pos[3].y, ob.pos[3].z}));
    }
    {  // 零触及承诺：E > 0 且无节点越界的帧，不写任何字节
        Setup a, b;
        a.m = grab_model({3}, {2}, 1.0f);
        b = a;
        b.add_ext(X3, x3_params({V3{1, 0, 0}, V3{2, 0, 0}}, {0.5f, 0.5f}, {}));
        Inst A(a.config()), B(b.config());
        if (!A.p || !B.p) return;
        prime_poses(A.p, a.m, {{V3{1, 0, 0}, V3{2, 0, 0}}});
        prime_poses(B.p, b.m, {{V3{1, 0, 0}, V3{2, 0, 0}}});
        for (int i = 0; i < 5; ++i) {
            Output oa(3, 0), ob(3, 0);
            CHECK_EQ(step_blk(A.p, a.m, FrameSpec{}, nullptr, &oa), MIYURA_OK);
            CHECK_EQ(step_blk(B.p, b.m, FrameSpec{}, nullptr, &ob), MIYURA_OK);
            CHECK(oa.bytes() == ob.bytes());
        }
        CHECK(base_area(A.p) == base_area(B.p));
    }
}

// ================================================================ 校验与定位
namespace {
struct VCase {
    Setup s;
    explicit VCase(Params p, bool mixed = false) {
        s.m = mixed ? grab_model({4, 3}, {2, 1}, 1.0f) : grab_model({4, 3}, {2, 2}, 1.0f);  // T = 5
        s.add_ext(X3, std::move(p));
    }
    Det run() { return validate(s.config()); }
};
bool expect(const Det& d, MiyuraStatus st, uint32_t local, int32_t elem, int32_t chain, int32_t node) {
    return d.st == st && detail_is(d.d, st, 9, 8, (X3 << 16) | local, chain, node, 0, elem);
}
std::vector<V3> cen5(float v = 0.0f) { return std::vector<V3>(5, V3{v, v, v}); }
std::vector<float> rad5(float v = 0.1f) { return std::vector<float>(5, v); }
}  // namespace

TEST(c_x3_7a_validation_table_blocks_and_ordering) {
    const MiyuraStatus SZ = MIYURA_ERR_INVALID_STRUCT_SIZE;
    // 合法
    CHECK_EQ(VCase(x3_neutral()).run().st, MIYURA_OK);
    CHECK_EQ(VCase(x3_params(cen5(), rad5(), {Pl{0, 1, 3, 1}, Pl{1, 2, 1, 0}})).run().st, MIYURA_OK);
    CHECK_EQ(VCase(x3_params({}, {}, {Pl{0, 3, 1, 0}})).run().st, MIYURA_OK);
    CHECK_EQ(VCase(x3_params(cen5(), rad5(1.0e6f), {})).run().st, MIYURA_OK);
    CHECK_EQ(VCase(x3_params(cen5(), rad5(0.0f), {})).run().st, MIYURA_OK);
    {  // L1：params_bytes == 15（首字也为 15）
        Params p;
        p.w = {15u, 0u, 0u, 0u};
        VCase v(p);
        v.s.config();
        v.s.ex[0].params_bytes = 15;
        CHECK(expect(validate(&v.s.m.cfg), SZ, 0x0001u, -1, -1, -1));
    }
    {  // L1：64 位长度公式（E 极大不回绕）
        CHECK(expect(VCase(x3_params({}, {}, {}, 16, 0xFFFFFFFFll, 0)).run(), SZ, 0x0001u, -1, -1, -1));
        CHECK(expect(VCase(x3_params({}, {}, {}, 16, 0x10000000ll, 0x10000000ll)).run(), SZ, 0x0001u, -1, -1, -1));
        CHECK(expect(VCase(x3_params({}, {}, {}, 16, 0, 1)).run(), SZ, 0x0001u, -1, -1, -1));
        Params p = x3_params({}, {}, {});
        p.w[0] = 32;  // struct_size != params_bytes 公式
        p.w.resize(8, 0u);
        CHECK(expect(VCase(p).run(), SZ, 0x0001u, -1, -1, -1));
    }
    // L2
    CHECK(expect(VCase(x3_params({}, {}, {}, -1, -1, -1, 1u)).run(), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, -1, -1, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 1, 0}, Pl{0, 2, 1, 2}})).run(), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, 1, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{9, 1, 1, 2}})).run(), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, 0, -1, -1));
    // L2 先于 L3（reserved 与 E 错误并存）
    CHECK(expect(VCase(x3_params({V3{}}, {0.1f}, {}, -1, -1, -1, 1u)).run(), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, -1, -1, -1));
    // L3
    {
        std::vector<V3> c4(4);
        CHECK(expect(VCase(x3_params(c4, std::vector<float>(4, 0.1f), {})).run(), MIYURA_ERR_INVALID_ARGUMENT, 0x0003u, -1, -1, -1));  // E = T - 1
        CHECK(expect(VCase(x3_params({V3{}}, {0.1f}, {})).run(), MIYURA_ERR_INVALID_ARGUMENT, 0x0003u, -1, -1, -1));
    }
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 2, 1, 0}, Pl{0, 1, 1, 0}})).run(), MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, 1, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{1, 1, 1, 0}, Pl{0, 3, 1, 0}})).run(), MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, 1, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{7, 1, 1, 0}, Pl{5, 1, 1, 0}})).run(), MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, 1, -1, -1));
    CHECK_EQ(VCase(x3_params({}, {}, {Pl{0, 1, 1, 0}, Pl{0, 1, 1, 0}})).run().st, MIYURA_OK);  // 相同键保持次序
    // L4
    const MiyuraStatus T4 = MIYURA_ERR_INVALID_TOPOLOGY_REF;
    CHECK(expect(VCase(x3_params(cen5(), rad5(), {}), true).run(), T4, 0x0033u, -1, 1, -1));
    CHECK(expect(VCase(x3_params(cen5(), rad5(), {Pl{9, 1, 1, 0}}), true).run(), T4, 0x0033u, -1, 1, -1));  // 0x0033 先于平面检查
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 1, 0}, Pl{9, 1, 1, 0}})).run(), T4, 0x0030u, 1, -1, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 1, 0}, Pl{1, 1, 1, 0}}), true).run(), T4, 0x0031u, 1, 1, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 0, 1, 0}})).run(), T4, 0x0032u, 0, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 0, 0}})).run(), T4, 0x0032u, 0, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 0xFFFFFFFFu, 0}})).run(), T4, 0x0032u, 0, 0, -1));  // 64 位防回绕
    CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 3, 2, 0}})).run(), T4, 0x0032u, 0, 0, -1));
    CHECK(expect(VCase(x3_params({}, {}, {Pl{1, 3, 1, 0}})).run(), T4, 0x0032u, 0, 1, -1));  // 链 1 只有 N = 3
    CHECK_EQ(VCase(x3_params({}, {}, {Pl{0, 1, 3, 0}})).run().st, MIYURA_OK);
    // L5：P = 257
    {
        std::vector<Pl> many(257, Pl{0, 1, 1, 0});
        CHECK(expect(VCase(x3_params({}, {}, many)).run(), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u, -1, -1, -1));
        many.resize(256);
        CHECK_EQ(VCase(x3_params({}, {}, many)).run().st, MIYURA_OK);
    }
    // L6：半径与中心（元素定位 j -> (c, i)：j = 3 -> 链 1 节点 1）
    const MiyuraStatus D = MIYURA_ERR_INVALID_DOMAIN;
    {
        std::vector<float> r = rad5();
        r[3] = -0.0f;
        CHECK(expect(VCase(x3_params(cen5(), r, {})).run(), D, 0x0041u, 3, 1, 1));
        r[3] = ffb(0x49742401u);
        CHECK(expect(VCase(x3_params(cen5(), r, {})).run(), D, 0x0041u, 3, 1, 1));
        r[3] = ffb(0x7FC00000u);
        r[1] = -1.0f;
        CHECK(expect(VCase(x3_params(cen5(), r, {})).run(), D, 0x0041u, 1, 0, 2));
        std::vector<V3> c = cen5();
        c[4].y = ffb(0x7F800000u);
        CHECK(expect(VCase(x3_params(c, rad5(), {})).run(), D, 0x0040u, 4, 1, 2));
        c[0].z = ffb(0x7FC00000u);
        CHECK(expect(VCase(x3_params(c, r, {})).run(), D, 0x0040u, 0, 0, 1));  // 中心先于半径
    }
    // L6：平面
    {
        Pl bad_n{0, 1, 1, 0};
        bad_n.nz = 1.001f;
        CHECK(expect(VCase(x3_params({}, {}, {Pl{0, 1, 1, 0}, bad_n})).run(), D, 0x0042u, 1, 0, -1));
        Pl ok_n{0, 1, 1, 0};
        ok_n.nz = 1.00004f;
        CHECK_EQ(VCase(x3_params({}, {}, {ok_n})).run().st, MIYURA_OK);
        Pl nan_n{0, 1, 1, 0};
        nan_n.nx = ffb(0x7FC00000u);
        CHECK(expect(VCase(x3_params({}, {}, {nan_n})).run(), D, 0x0042u, 0, 0, -1));
        Pl nan_o{0, 1, 1, 0};
        nan_o.off = ffb(0x7F800000u);
        CHECK(expect(VCase(x3_params({}, {}, {nan_o})).run(), D, 0x0043u, 0, 0, -1));
        // 逐记录按成员偏移：先 planes[0].offset 再 planes[1].normal
        CHECK(expect(VCase(x3_params({}, {}, {nan_o, bad_n})).run(), D, 0x0043u, 0, 0, -1));
        Pl nn{0, 1, 1, 0};
        nn.nz = 0.0f;
        CHECK(expect(VCase(x3_params({}, {}, {nn})).run(), D, 0x0042u, 0, 0, -1));  // 零向量
    }
    // 多错误取首个：L4 先于 L6
    CHECK(expect(VCase(x3_params({}, {}, {Pl{9, 1, 1, 0, 0, 0, 5.0f}})).run(), T4, 0x0030u, 0, -1, -1));
    // E > 0 要求所有链处于群组：热/拓扑之外，单链模型 + E = 0 的平面不受影响
    CHECK_EQ(VCase(x3_params({}, {}, {Pl{0, 1, 3, 0}}), true).run().st, MIYURA_OK);
}

// ================================================================ 确定性、摘要、热更新
TEST(c_x3_8_digest_hot_update_snapshot_and_sgex) {
    Setup s;
    s.m = grab_model({3, 3}, {2, 2}, 1.0f);
    const std::vector<V3> cen{V3{1, 0, 0}, V3{2, 0, 0}, V3{1, 0, 0}, V3{2, 0, 0}};
    const std::vector<float> rad(4, 0.3f);
    std::vector<Pl> pls{Pl{0, 1, 2, 1}, Pl{1, 1, 1, 0}};
    s.add_ext(X3, x3_params(cen, rad, pls));
    Inst I(s.config());
    if (!I.p) return;
    prime_poses(I.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}, {V3{1, 0, 0}, V3{2, 0, 0}}});
    for (int i = 0; i < 4; ++i) {
        Output o(total_nodes(s.m), 0);
        CHECK_EQ(step_blk(I.p, s.m, with_force({MiyuraVec3{0.0f, 0.3f, 0.0f}, MiyuraVec3{0, 0, 0}}), nullptr, &o), MIYURA_OK);
    }
    const Bytes snap = r3::save(I.p);
    {  // SGEX 条目 (3, 1, 0)
        size_t sg = 0;
        for (size_t i = 128; i + 4 <= snap.size(); ++i)
            if (std::memcmp(snap.data() + i, "SGEX", 4) == 0) {
                sg = i;
                break;
            }
        CHECK(sg != 0u);
        if (sg) {
            CHECK_EQ(r3::rd32(snap, sg + 4), 1u);
            CHECK_EQ(r3::rd32(snap, sg + 8), 3u);
            CHECK_EQ(r3::rd32(snap, sg + 12), 1u);
            CHECK_EQ(r3::rd32(snap, sg + 16), 0u);
        }
    }
    const MiyuraDigestSet d0 = r3::digests(I.p);
    {  // 中心改变 1 ULP：config_ext_digest 变，config_topology_digest 不变；热更新成功，旧快照仍可加载
        std::vector<V3> c2 = cen;
        c2[2].x = ffb(fb(c2[2].x) + 1u);
        Setup h = s;
        h.pr[0] = x3_params(c2, rad, pls);
        CHECK_EQ(miyura_update_params(I.p, h.config(), nullptr), MIYURA_OK);
        const MiyuraDigestSet d1 = r3::digests(I.p);
        CHECK(!r3::digest_eq(d0.config_ext_digest, d1.config_ext_digest));
        CHECK(r3::digest_eq(d0.config_topology_digest, d1.config_topology_digest));
        CHECK_EQ(r3::load(I.p, snap), MIYURA_OK);
        // 半径、法向、偏移同属热字段
        std::vector<Pl> p2 = pls;
        p2[0].off = 0.01f;
        p2[1].nx = 1.0f;
        p2[1].nz = 0.0f;
        Setup h2 = s;
        h2.pr[0] = x3_params(c2, std::vector<float>(4, 0.2f), p2);
        CHECK_EQ(miyura_update_params(I.p, h2.config(), nullptr), MIYURA_OK);
    }
    // 拓扑字段被拒：平面 chain / first_depth / depth_count / flags，以及 E、P 与 reserved 的拓扑投影
    auto rejected = [&](const std::vector<Pl>& p2, const std::vector<V3>& c2) {
        Setup t = s;
        t.pr[0] = x3_params(c2, std::vector<float>(c2.size(), 0.3f), p2);
        MiyuraErrorDetail ed = r3::sentinel_detail();
        const MiyuraStatus st = miyura_update_params(I.p, t.config(), &ed);
        CHECK(st != MIYURA_OK);
        CHECK_EQ(ed.stage, 9u);
        CHECK_EQ(ed.substage, 10u);
        CHECK_EQ(ed.field_code, (X3 << 16) | 0x7FFFu);
    };
    { auto p2 = pls; p2[1].chain = 0; p2[1].first = 2; rejected(p2, cen); }
    { auto p2 = pls; p2[0].first = 2; p2[0].count = 1; rejected(p2, cen); }
    { auto p2 = pls; p2[0].count = 1; rejected(p2, cen); }
    { auto p2 = pls; p2[0].flags = 0; rejected(p2, cen); }
    { rejected({}, cen); }
    { rejected(pls, {}); }
    // 重复运行逐位一致
    long where = 0;
    CHECK(tfw::run_twice_identical(
        [&]() {
            Inst J(s.config());
            Bytes all;
            if (!J.p) return all;
            prime_poses(J.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}, {V3{1, 0, 0}, V3{2, 0, 0}}});
            for (int i = 0; i < 30; ++i) {
                Output o(total_nodes(s.m), 0);
                o.fill(0xAB);
                step_blk(J.p, s.m, with_force({MiyuraVec3{0.0f, 0.01f * static_cast<float>(i % 7), 0.0f}, MiyuraVec3{0, 0, 0}}), nullptr, &o);
                Bytes ob = o.bytes();
                all.insert(all.end(), ob.begin(), ob.end());
            }
            return all;
        },
        &where));
}

TEST(c_x3_8b_snapshot_ext_entry_enforced_and_four_modes) {
    Setup s;
    s.m = grab_model({3}, {2}, 1.0f);
    s.add_ext(X3, x3_params({V3{1, 0, 0}, V3{2, 0, 0}}, {0.1f, 0.1f}, {Pl{0, 1, 2, 1}}));
    Setup none;
    none.m = s.m;
    const int N = 80;
    std::vector<Bytes> online(N + 1);
    Bytes snap40;
    {
        Inst A(s.config());
        if (!A.p) return;
        prime_poses(A.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}});
        for (int i = 1; i <= N; ++i) {
            Output o(3, 0);
            o.fill(0xAB);
            CHECK_EQ(step_blk(A.p, s.m, with_force({MiyuraVec3{0.0f, 0.02f * static_cast<float>(i % 5), 0.0f}, MiyuraVec3{0, 0, 0.01f}}), nullptr, &o), MIYURA_OK);
            online[static_cast<size_t>(i)] = o.bytes();
            if (i == 40) snap40 = r3::save(A.p);
        }
    }
    Inst B(s.config());
    if (!B.p) return;
    CHECK_EQ(r3::load(B.p, snap40), MIYURA_OK);
    for (int i = 41; i <= N; ++i) {
        Output o(3, 0);
        o.fill(0xAB);
        CHECK_EQ(step_blk(B.p, s.m, with_force({MiyuraVec3{0.0f, 0.02f * static_cast<float>(i % 5), 0.0f}, MiyuraVec3{0, 0, 0.01f}}), nullptr, &o), MIYURA_OK);
        CHECK(o.bytes() == online[static_cast<size_t>(i)]);
    }
    // 缺失 X3 的实例加载含 X3 条目的快照：被拒
    Inst C(none.config());
    if (C.p) CHECK(r3::load(C.p, snap40) != MIYURA_OK);
    // 篡改 state_bytes != 0 并修复校验和：被拒（MIYURA_ERR_INVALID_STATE_BLOB）
    {
        Bytes t = snap40;
        size_t sg = 0;
        for (size_t i = 128; i + 4 <= t.size(); ++i)
            if (std::memcmp(t.data() + i, "SGEX", 4) == 0) {
                sg = i;
                break;
            }
        CHECK(sg != 0u);
        if (sg) {
            r3::wr32(t, sg + 16, 4u);
            r3::fix_checksum(t);
            Inst D(s.config());
            if (D.p) CHECK(r3::load(D.p, t) != MIYURA_OK);
        }
    }
}

TEST(c_x3_8c_zero_heap_allocation) {
    Setup s;
    s.m = grab_model({3, 3}, {2, 2}, 1.0f);
    s.add_ext(X3, x3_params({V3{1, 0, 0}, V3{2, 0, 0}, V3{1, 0, 0}, V3{2, 0, 0}}, std::vector<float>(4, 0.2f), {Pl{0, 1, 2, 1}, Pl{1, 1, 2, 0}}));
    Inst I(s.config());
    if (!I.p) return;
    prime_poses(I.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}, {V3{1, 0, 0}, V3{2, 0, 0}}});
    constexpr int K = 24;
    std::vector<Frame> frames;
    frames.reserve(K);
    std::vector<std::unique_ptr<Output>> outs;
    for (int i = 0; i < K; ++i) {
        frames.push_back(frame_of(s.m, static_cast<uint64_t>(i + 2), with_force({MiyuraVec3{0.0f, 0.05f * static_cast<float>(i % 4), 0.0f}, MiyuraVec3{0, 0, 0.03f}}), {}));
        outs.emplace_back(new Output(total_nodes(s.m), 0));
    }
    Setup h = s;
    h.pr[0] = x3_params({V3{1, 0, 0.1f}, V3{2, 0, 0}, V3{1, 0, 0}, V3{2, 0, 0}}, std::vector<float>(4, 0.25f), {Pl{0, 1, 2, 1}, Pl{1, 1, 2, 0}});
    const MiyuraInstanceConfig* hc = h.config();
    size_t allocs = 0;
    {
        x78::AllocScope scope;
        for (int i = 0; i < K; ++i) miyura_step(I.p, &frames[static_cast<size_t>(i)].in, &outs[static_cast<size_t>(i)]->out);
        miyura_update_params(I.p, hc, nullptr);
        allocs = scope.count();
    }
    CHECK_EQ(allocs, 0u);
}

// ================================================================ 联合启用
TEST(c_x3_9_joint_with_x10_and_x1_order_independent) {
    auto build = [&](const std::vector<uint32_t>& order, Bytes* snap, Bytes* outs) {
        Setup s;
        s.m = grab_model({3, 3}, {2, 2}, 1.0f);
        const Params x1p = [] {
            Params p;
            p.w = {16u + 4u * 4u, 4u, 0u, 0u, fb(1.0f), fb(1.0f), fb(1.0f), fb(1.0f)};
            return p;
        }();
        const Params x3p = x3_params({V3{1, 0, 0}, V3{2, 0, 0}, V3{1, 0, 0}, V3{2, 0, 0}}, std::vector<float>(4, 0.15f), {Pl{0, 1, 2, 1}});
        for (uint32_t id : order) {
            if (id == X1) s.add_ext(X1, x1p);
            if (id == X10) s.add_ext(X10, x10_params(4, 1.0f, 0.5f));
            if (id == X3) s.add_ext(X3, x3p);
        }
        Inst I(s.config());
        if (!I.p) return;
        prime_poses(I.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}, {V3{1, 0, 0}, V3{2, 0, 0}}});
        for (int i = 0; i < 20; ++i) {
            Blocks b;
            b.add(X10, x10_words({Tg{0, 2, 0.3f * static_cast<float>(i % 3), 0.6f, 0.0f, 0.5f, -1.0f, 0}, Tg{1, 1, 1.0f, 0.4f, 0.0f, 1.0f, 0.2f, 1}}));
            Output o(total_nodes(s.m), 0);
            o.fill(0xAB);
            CHECK_EQ(step_blk(I.p, s.m, with_force({MiyuraVec3{0.01f, 0.0f, 0.0f}, MiyuraVec3{0, 0.02f, 0}}), &b, &o), MIYURA_OK);
            const Bytes ob = o.bytes();
            outs->insert(outs->end(), ob.begin(), ob.end());
        }
        *snap = r3::save(I.p);
    };
    Bytes s1, s2, s3, o1, o2, o3;
    build({X1, X10, X3}, &s1, &o1);
    build({X3, X10, X1}, &s2, &o2);
    build({X10, X3, X1}, &s3, &o3);
    CHECK(!s1.empty() && s1 == s2 && s1 == s3);
    CHECK(!o1.empty() && o1 == o2 && o1 == o3);
}

// /(b)：用可观测效果核验 P2 的先后关系 X10 → X2 → X3。
// 真实扩展不写调用序列记录；P2 夹具（0x80000025，未列表，排在三者之后）只能看到 P2 末尾，P3 夹具看到阶段 C、D 之后。
// 场景：两条平行链 a（根 (0,0,0)）、b（根 (0.3,0,0)），N = 3，L = 1，节点 1 的位置分别为 (1,0,0)、(1.3,0,0)。
//   X10：把 a 的节点 1 牵到 (0.5, 0.5, 0)，强度 1；
//   X2 ：连接 a-b，深度 1，k = 1，rho = 1000，d0 = 0.1，单对投影让 b 的节点 1 向 a 的节点 1 靠拢 (L - d0) / 2；
//   X3 ：只给 a 的节点 1 设 R = 0 的包络，中心 (0.5, -0.5, 0)，其余节点包络半径 1.0e6f（不起作用）。
// 若 X2 读到的 a 节点 1 是牵引之后、包络之前的 (0.5, 0.5, 0)，b 的节点 1 终点唯一；X2 排在 X10 之前读到 (1, 0, 0)，
// 排在 X3 之后读到 (0.5, -0.5, 0)，终点都不同。逐位核对前先按手算三种候选并要求彼此相距 > 0.05，保证可区分。
TEST(c_x3_9b_p2_order_x10_x2_x3_by_effect) {
    constexpr uint32_t X2id = 2u;
    auto pull = [](V3 P, V3 Q, float d0) {  // （k = 1、rho 很大），双精度手算
        const double dx = static_cast<double>(Q.x) - P.x, dy = static_cast<double>(Q.y) - P.y, dz = static_cast<double>(Q.z) - P.z;
        const double L = std::sqrt(dx * dx + dy * dy + dz * dz);
        const double h = (L - d0) * 0.5, t = h / L;
        return V3{static_cast<float>(Q.x - t * dx), static_cast<float>(Q.y - t * dy), static_cast<float>(Q.z - t * dz)};
    };
    const V3 b1{1.3f, 0.0f, 0.0f};
    const V3 want = pull(V3{0.5f, 0.5f, 0.0f}, b1, 0.1f);        // X10 → X2 → X3
    const V3 alt_before = pull(V3{1.0f, 0.0f, 0.0f}, b1, 0.1f);  // X2 排在 X10 之前
    const V3 alt_after = pull(V3{0.5f, -0.5f, 0.0f}, b1, 0.1f);  // X2 排在 X3 之后
    auto far3 = [](V3 a, V3 b) { return std::fabs(a.x - b.x) + std::fabs(a.y - b.y) + std::fabs(a.z - b.z) > 0.05f; };
    CHECK(far3(want, alt_before) && far3(want, alt_after) && far3(alt_before, alt_after));
    auto run = [&](const std::vector<uint32_t>& order, std::vector<float>* a2, std::vector<float>* b2, std::vector<float>* b3, Bytes* snap) {
        Setup s;
        s.m = grab_model({3, 3}, {2, 2}, 1.0f);
        s.m.chains[1].local_root_offset = MiyuraVec3{0.3f, 0.0f, 0.0f};
        s.m.finalize();
        Params x2p;
        x2p.w = {16u + 32u + 4u, 1u, 1u, 1u, 0u, 1u, 1u, 1u, fb(1.0f), fb(1000.0f), 0u, 0u, fb(0.1f)};
        const Params x3p = x3_params({V3{0.5f, -0.5f, 0}, V3{2, 0, 0}, V3{1.3f, 0, 0}, V3{2.3f, 0, 0}},
                                     {0.0f, 1.0e6f, 1.0e6f, 1.0e6f}, {});
        for (uint32_t id : order) {
            if (id == X10) s.add_ext(X10, x10_params(8, 1.0f, -1.0f));
            if (id == X2id) s.add_ext(X2id, x2p);
            if (id == X3) s.add_ext(X3, x3p);
            if (id == F_POS_A) s.add_ext(F_POS_A, rec_params(PT_P2));
            if (id == F_POS_B) s.add_ext(F_POS_B, rec_params(PT_P3));
        }
        Inst I(s.config());
        if (!I.p) return;
        Trace tr;
        tr.attach(I.p);
        prime_poses(I.p, s.m, {{V3{1, 0, 0}, V3{2, 0, 0}}, {V3{1.3f, 0, 0}, V3{2.3f, 0, 0}}});
        tr.clear();
        Blocks b;
        b.add(X10, x10_words({Tg{0, 1, 0.5f, 0.5f, 0.0f, 1.0f, -1.0f, 0}}));
        Output o(total_nodes(s.m), 0);
        CHECK_EQ(step_blk(I.p, s.m, FrameSpec{}, &b, &o), MIYURA_OK);
        CHECK(tr.pos(PT_P2, 0, F_POS_A, a2));
        CHECK(tr.pos(PT_P2, 1, F_POS_A, b2));
        CHECK(tr.pos(PT_P3, 1, F_POS_B, b3));
        *snap = r3::save(I.p);
        const Bytes ob = o.bytes();
        snap->insert(snap->end(), ob.begin(), ob.end());
    };
    std::vector<float> a2[3], b2[3], b3[3];
    Bytes sn[3];
    run({X10, X2id, X3, F_POS_A, F_POS_B}, &a2[0], &b2[0], &b3[0], &sn[0]);
    run({F_POS_B, X3, F_POS_A, X2id, X10}, &a2[1], &b2[1], &b3[1], &sn[1]);
    run({X2id, F_POS_A, X3, F_POS_B, X10}, &a2[2], &b2[2], &b3[2], &sn[2]);
    CHECK(a2[0].size() == 6 && b2[0].size() == 6);
    if (a2[0].size() == 6 && b2[0].size() == 6) {
        CHECK(near3(v3at(a2[0], 0), V3{0.5f, -0.5f, 0.0f}, 1e-5f));  // X3 在 X10 之后：a 的节点 1 回到包络中心
        CHECK(near3(v3at(b2[0], 0), want, 2e-4f));                   // b 的节点 1 终点 = X2 读到 X10 牵引后位置的投影结果
        CHECK(!near3(v3at(b2[0], 0), alt_before, 0.02f));
        CHECK(!near3(v3at(b2[0], 0), alt_after, 0.02f));
    }
    // extensions[] 任意排列：P2、P3 位置与整份快照（含输出）逐位相同
    for (int k = 1; k < 3; ++k) CHECK(a2[0] == a2[k] && b2[0] == b2[k] && b3[0] == b3[k] && sn[0] == sn[k]);
}

TFW_MAIN()
