// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X7 平滑椭圆锥角度约束（H1）。补充。
// 参考值：x78_common.h 的 joint_oracle（测试侧按独立编码，经核心 aim_segment 的 H1 回调接入）与可手算的容差断言。
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "myr_x78_common.h"

using namespace x78;
using miyura::V3;

X78_ALLOC_OVERRIDES()

namespace {

constexpr float PI_F = 3.14159274f;
constexpr uint32_t EXT_FIX_REC = 0x80000021u;  // 全 12 点调用序列记录夹具

// 单次重置放行帧（dt = +0, reset_mode = 2）：各链节点 1 置于 pose[c]；返回输出与帧统计
struct One {
    Output out;
    MiyuraFrameStats fs{};
    explicit One(const Model& m) : out(total_nodes(m), total_terminals(m)) {}
};
std::vector<MiyuraResetPose> pose1(V3 p) { return {rpose(p)}; }

bool run_reset_frame(MiyuraInstance* inst, const Model& m, const std::vector<V3>& poses, One* r, float dt = 0.0f) {
    FrameSpec fs;
    fs.dt = dt;
    fs.reset.assign(m.chains.size(), 2);
    for (const V3& p : poses) fs.pose.push_back(pose1(p));
    r->out.fill(0xAB);
    MiyuraStatus st = step_spec(inst, m, fs, &r->out);
    CHECK_EQ(st, MIYURA_OK);
    r->fs.struct_size = sizeof r->fs;
    miyura_read_frame_stats(inst, -1, &r->fs);
    return st == MIYURA_OK;
}

// 进入前的节点位置：重置姿态经前驱限幅（半径 s_x·L，v1 路径）
V3 pre15(V3 pose, float L) { return miyura::limit(pose, miyura::V3{0.0f, 0.0f, 0.0f}, 1.0f * L); }

// 由最终节点位置反求 (θ0, θ1)（ZY / YZ）
void angles_of(V3 v, uint8_t axis, float* th0, float* th1) {
    using namespace miyura;
    if (axis == 0) {
        *th1 = atan2_f32(v.y, v.x);
        *th0 = atan2_f32(-v.z, sqrt_f32(v.x * v.x + v.y * v.y));
    } else {
        *th0 = atan2_f32(-v.z, v.x);
        *th1 = atan2_f32(v.y, sqrt_f32(v.x * v.x + v.z * v.z));
    }
}
bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }

bool same_v(V3 a, MiyuraVec3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

void set_box(Model& m, uint32_t c, float lo0, float hi0, float lo1, float hi1) {
    m.nodes[c][0].hinge_min[0] = lo0;
    m.nodes[c][0].hinge_max[0] = hi0;
    m.nodes[c][0].hinge_min[1] = lo1;
    m.nodes[c][0].hinge_max[1] = hi1;
    m.finalize();
}

// 单链 N=2 单次实验：返回启用 X7 的输出与 oracle 位置。cone 为空表示未启用 X7
struct Exp {
    Output out;
    V3 expect_p{};
    JointResult jr;
    MiyuraFrameStats fs{};
    Exp() : out(2, 0) {}
};
void experiment(Model m, const Cone* cone, V3 pose, Exp* e) {
    Setup s;
    s.m = m;
    if (cone) s.add_ext(7, x7_params({*cone}));
    Inst I(s.config());
    if (!I.p) return;
    One r(s.m);
    run_reset_frame(I.p, s.m, {pose}, &r);
    e->out = r.out;
    e->fs = r.fs;
    e->jr = joint_oracle(pre15(pose, s.m.nodes[0][0].rest_length), s.m.nodes[0][0].rotation_axis_order,
                         s.m.nodes[0][0].hinge_min, s.m.nodes[0][0].hinge_max, 1.0f * s.m.nodes[0][0].rest_length, cone);
    e->expect_p = e->jr.p;
}

Model unit_model(uint8_t axis = 0, float lo = -PI_F, float hi = PI_F) {
    Model m = line_model(1, 1.0f, axis);
    set_box(m, 0, lo, hi, lo, hi);
    return m;
}

}  // namespace

// ================================================================ 中性默认逐位等价
TEST(c_x7_1_neutral_default_bitwise_equivalence) {
    auto mk = [](int kind) {
        Setup s;
        r3::build_base_model(s.m);
        const uint32_t T = nonroot_total(s.m);
        if (kind == 1) s.add_ext(7, x7_params({}));
        if (kind == 2) s.add_ext(7, x7_params(std::vector<Cone>(T)));
        return s;
    };
    Setup a = mk(0), b = mk(1), c = mk(2);
    Setup ha = a, hb = b, hc = c;
    r3::tweak_hot(ha.m);
    r3::tweak_hot(hb.m);
    r3::tweak_hot(hc.m);
    CHECK_EQ(nonroot_total(a.m), 7u);
    equiv_sequence({&a, &b, &c}, {&ha, &hb, &hc}, 120);
}

// 第二段：启用但全部落在自由内区 -> 与未启用逐位一致（含 hinge_clamps）
TEST(c_x7_9_untouched_frames_bitwise_equal) {
    Setup a;
    r3::build_base_model(a.m);
    Setup b = a;
    Cone big;
    big.a0 = big.a1 = PI_F;
    big.beta = 0.25f;
    b.add_ext(7, x7_params(std::vector<Cone>(7, big)));
    Setup ha = a, hb = b;
    r3::tweak_hot(ha.m);
    r3::tweak_hot(hb.m);
    equiv_sequence({&a, &b}, {&ha, &hb}, 120, false);  // 姿态列表重置会把节点置于任意方向，不属于“未触及”
}

// ================================================================ 硬椭圆锥径向投影
TEST(c_x7_2_hard_cone_radial_projection) {
    Cone k;
    k.a0 = 0.6f;
    k.a1 = 0.8f;
    // (a) 锥内：与未启用 X7 逐位相同
    {
        V3 pose = dir_from_angles(0, 0.3f, 0.4f);
        Exp on, off;
        experiment(unit_model(), &k, pose, &on);
        experiment(unit_model(), nullptr, pose, &off);
        CHECK(on.out.bytes() == off.out.bytes());
        CHECK(!on.jr.ext);
        CHECK_EQ(on.fs.hinge_clamps, 0u);
    }
    // (b) 对角超界：投影到椭圆
    {
        V3 pose = dir_from_angles(0, 0.6f, 0.8f);
        Exp on, off;
        experiment(unit_model(), &k, pose, &on);
        experiment(unit_model(), nullptr, pose, &off);
        CHECK(on.jr.ext);
        CHECK(on.out.bytes() != off.out.bytes());
        CHECK(same_v(on.expect_p, on.out.pos[1]));
        CHECK_EQ(on.fs.hinge_clamps, 0u);  // is_clamped_ext 不计入 hinge_clamps
        float t0, t1;
        angles_of(V3{on.out.pos[1].x, on.out.pos[1].y, on.out.pos[1].z}, 0, &t0, &t1);
        CHECK(near(t0, 0.6f / 1.41421356f, 3e-6f));
        CHECK(near(t1, 0.8f / 1.41421356f, 3e-6f));
        const float u0 = t0 / 0.6f, u1 = t1 / 0.8f;
        CHECK(near(u0 * u0 + u1 * u1, 1.0f, 1e-5f));
    }
}

// ================================================================ C^1 软缓冲
TEST(c_x7_3_soft_knee) {
    Cone k;
    k.a0 = k.a1 = 1.0f;
    k.beta = 0.2f;
    struct Case {
        float r;
        bool hit;
        float r_out;
    } cases[3] = {{0.75f, false, 0.75f}, {1.0f, true, 0.9f}, {2.8f, true, 0.981818f}};
    for (const Case& c : cases) {
        V3 pose = dir_from_angles(0, 0.0f, c.r);
        Exp on, off;
        experiment(unit_model(), &k, pose, &on);
        experiment(unit_model(), nullptr, pose, &off);
        CHECK(on.jr.ext == c.hit);
        CHECK(same_v(on.expect_p, on.out.pos[1]));
        if (!c.hit) {
            CHECK(on.out.bytes() == off.out.bytes());
        } else {
            float t0, t1;
            angles_of(V3{on.out.pos[1].x, on.out.pos[1].y, on.out.pos[1].z}, 0, &t0, &t1);
            const float rr = t1;  // c0 = c1 = 0, a = 1：归一化半径即 θ1
            CHECK(near(rr, c.r_out, 3e-6f));
            CHECK(rr < 1.0f);
        }
    }
    // 软膝 C^1：在 r0 两侧取差商（oracle 的 H1 回调直接求值）
    {
        X7Oracle oc;
        oc.k = k;
        auto f = [&](float r) {
            float t0 = 0.0f, t1 = r;
            bool e = false;
            x7_mid(&oc, V3{}, &t0, &t1, &e);
            return t1;
        };
        const float r0 = 1.0f - 0.2f, h = 1e-3f;
        const float left = (f(r0) - f(r0 - h)) / h;          // 自由区：斜率 1
        const float right = (f(r0 + h) - f(r0)) / h;         // 软膝：斜率应趋 1
        CHECK(near(left, 1.0f, 1e-3f));
        CHECK(near(right, 1.0f, 8e-3f));
        float prev = f(r0 + h);
        for (int i = 2; i < 60; ++i) {  // 严格单调且不越过 1
            float cur = f(r0 + h * static_cast<float>(i * i));
            CHECK(cur > prev && cur <= 1.0f);
            prev = cur;
        }
    }
}

// ================================================================ 与规格盒形共存
TEST(c_x7_4_coexist_with_box_hinge) {
    Cone k;
    k.a0 = k.a1 = 0.5f;
    V3 pose = dir_from_angles(0, 1.0f, 0.2f);
    {  // (a) 盒形 [-0.5,0.5]^2：椭圆投影点已在盒内
        Exp on;
        experiment(unit_model(0, -0.5f, 0.5f), &k, pose, &on);
        CHECK(on.jr.ext && !on.jr.box);
        CHECK(same_v(on.expect_p, on.out.pos[1]));
        CHECK_EQ(on.fs.hinge_clamps, 0u);
        float t0, t1;
        angles_of(V3{on.out.pos[1].x, on.out.pos[1].y, on.out.pos[1].z}, 0, &t0, &t1);
        CHECK(near(t0, 0.49029f, 2e-5f));
        CHECK(near(t1, 0.09806f, 2e-5f));
    }
    {  // (b) 盒形 [-0.3,0.3]x[-0.5,0.5]：θ0 再被截断
        Model m = unit_model();
        set_box(m, 0, -0.3f, 0.3f, -0.5f, 0.5f);
        Exp on;
        experiment(m, &k, pose, &on);
        CHECK(on.jr.ext && on.jr.box);
        CHECK(same_v(on.expect_p, on.out.pos[1]));
        CHECK_EQ(on.fs.hinge_clamps, 1u);
        float t0, t1;
        angles_of(V3{on.out.pos[1].x, on.out.pos[1].y, on.out.pos[1].z}, 0, &t0, &t1);
        CHECK(near(t0, 0.3f, 3e-6f));
    }
}

// ================================================================ 双轴序、偏心锥、双管线
TEST(c_x7_5_axis_orders_center_and_both_pipelines) {
    for (int swap = 0; swap < 2; ++swap) {
        Model m = line_model(2, 1.0f);
        m.chains[1].base_root_rotation = {0.0f, 0.0f, 0.0f};
        m.nodes[1][0].rest_length = 0.5f;
        m.nodes[1][0].rest_local_target = {0.5f, 0.0f, 0.0f};
        m.nodes[0][0].rotation_axis_order = static_cast<uint8_t>(swap);
        m.nodes[1][0].rotation_axis_order = static_cast<uint8_t>(1 - swap);
        make_group(m, 1);  // 链 0 单链顺序管线，链 1 分阶段群组管线
        CHECK(m.chains[0].compute_mode == MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY);
        Cone k;
        k.c0 = 0.2f;
        k.c1 = -0.3f;
        k.a0 = 0.5f;
        k.a1 = 0.4f;
        k.beta = 0.25f;
        Setup s, d;
        s.m = d.m = m;
        s.add_ext(7, x7_params({k, k}));
        Inst on(s.config()), off(d.config());
        if (!on.p || !off.p) return;
        const V3 p0 = dir_from_angles(m.nodes[0][0].rotation_axis_order, 0.9f, -1.0f);
        const V3 p1 = dir_from_angles(m.nodes[1][0].rotation_axis_order, 1.2f, -0.8f);
        const V3 p1s{0.5f * p1.x, 0.5f * p1.y, 0.5f * p1.z};
        One ro(s.m), rf(s.m);
        run_reset_frame(on.p, s.m, {p0, p1s}, &ro);
        run_reset_frame(off.p, d.m, {p0, p1s}, &rf);
        const V3 pose[2] = {p0, p1s};
        const float Ls[2] = {1.0f, 0.5f};
        for (uint32_t c = 0; c < 2; ++c) {
            JointResult jr = joint_oracle(pre15(pose[c], Ls[c]), m.nodes[c][0].rotation_axis_order, m.nodes[c][0].hinge_min,
                                          m.nodes[c][0].hinge_max, 1.0f * Ls[c], &k);
            CHECK(jr.ext);
            CHECK(same_v(jr.p, ro.out.pos[2 * c + 1]));
            CHECK(!same_v(jr.p, rf.out.pos[2 * c + 1]));
        }
        MiyuraFrameStats fs{};
        fs.struct_size = sizeof fs;
        miyura_read_frame_stats(on.p, -1, &fs);
        CHECK_EQ(fs.hinge_clamps, 0u);
    }
}

// ================================================================ 生命周期门限（调用序列记录夹具观测 H1 调用）
namespace {
struct Tr {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Tr() : ev(4096), pool(4096) {
        t.events = ev.data();
        t.event_capacity = 4096;
        t.pool = pool.data();
        t.pool_capacity = 4096;
    }
    uint32_t h1_calls() const {
        uint32_t n = 0;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (ev[i].point == miyura::ext::PT_H1 && ev[i].ext_id == EXT_FIX_REC) ++n;
        return n;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
};
Params blk4() { return r3::blk4(); }
}  // namespace

TEST(c_x7_6_lifecycle_gating) {
    Model m = line_model(1, 1.0f);
    m.nodes[0].push_back(default_node(1.0f));  // 3 节点链，便于计数
    m.chains[0].node_count = 3;
    m.nodes[0][1].rest_local_target = {2.0f, 0.0f, 0.0f};
    m.comps[0].resize(2);
    m.chains[0].stage_a_refresh_matrices = 1;
    m.finalize();
    Cone k;
    k.a0 = k.a1 = 0.1f;
    Setup s;
    s.m = m;
    s.add_ext(7, x7_params({k, k}));
    s.add_ext(EXT_FIX_REC, blk4());
    Inst I(s.config());
    if (!I.p) return;
    Tr tr;
    I.p->test_ext_trace = &tr.t;
    Output o(total_nodes(s.m), 0);
    {  // (a) 初始姿态构建（rounds = 0）：不调用 H1
        MiyuraWarmupInput w = warm_input(make_frame(s.m, 1, 1.0f));
        Frame f = make_frame(s.m, 1, 1.0f);
        w = warm_input(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 0, &o.out), MIYURA_OK);
        CHECK_EQ(tr.h1_calls(), 0u);
    }
    {  // (a) 阶段 A 矩阵刷新链：一步之内 H1 只在阶段 E 的逐节点循环调用（2 节点），阶段 A 刷新不调用
        tr.clear();
        FrameSpec fs;
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK_EQ(tr.h1_calls(), 2u);
    }
    {  // (c) 暂停且无重置：跳过阶段 E，不调用 H1，状态不变
        std::vector<V3> before;
        for (uint32_t j = 0; j < 3; ++j) before.push_back(node_p(I.p, j));
        tr.clear();
        FrameSpec fs;
        fs.pause = 1;
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK_EQ(tr.h1_calls(), 0u);
        for (uint32_t j = 0; j < 3; ++j) {
            V3 now = node_p(I.p, j);
            CHECK(std::memcmp(&before[j], &now, sizeof(V3)) == 0);
        }
    }
    {  // (b) 零步长重置放行帧：H1 照常
        tr.clear();
        FrameSpec fs;
        fs.dt = 0.0f;
        fs.reset = {2};
        fs.pose = {{rpose(V3{0.0f, 0.5f, 0.0f}), rpose(V3{0.0f, 1.0f, 0.0f})}};
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK_EQ(tr.h1_calls(), 2u);
    }
    {  // (d) 预热收敛轮照常调用：3 轮 × 2 节点；预热后再步进，延迟预热与立即预热等价
        tr.clear();
        Frame f = make_frame(s.m, 1, 1.0f);
        MiyuraWarmupInput w = warm_input(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 3, &o.out), MIYURA_OK);
        CHECK(tr.h1_calls() >= 6u);
    }
}

TEST(c_x7_6d_deferred_equals_immediate_warmup_with_active_cone) {
    Model m = hanging_chain(3, 0.1f);
    m.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    m.chains[0].gravity = 0.05f;
    m.finalize();
    Cone k;
    k.a0 = k.a1 = 0.01f;
    Setup s, d;
    s.m = d.m = m;
    s.add_ext(7, x7_params({k, k}));
    Inst P(s.config()), Q(s.config()), R(d.config());
    if (!P.p || !Q.p || !R.p) return;
    CHECK_EQ(miyura_set_deferred_warmup(P.p, 3), MIYURA_OK);
    Output o(total_nodes(m), 0), o2(total_nodes(m), 0);
    FrameSpec fs;
    Frame f = build_frame(m, 1, fs);
    MiyuraWarmupInput w = warm_input(f);
    CHECK_EQ(miyura_warmup(Q.p, &w, 3, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_step(Q.p, &f.in, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_step(P.p, &f.in, &o2.out), MIYURA_OK);
    CHECK(o.bytes() == o2.bytes());
    CHECK(r3::state_eq(P.p, Q.p));
    CHECK_EQ(miyura_warmup(R.p, &w, 3, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_step(R.p, &f.in, &o.out), MIYURA_OK);
    CHECK(o.bytes() != o2.bytes());  // 椭圆锥确实生效
}

// ================================================================ 校验全表与错误定位
TEST(c_x7_7_validation_table_and_locations) {
    Setup base;
    base.m = line_model(3, 1.0f);  // T = 3，节点 j 位于链 j 的节点 1
    Cone ok;
    ok.a0 = ok.a1 = 0.5f;
    auto good = [&]() { return std::vector<Cone>(3, ok); };
    const uint32_t SUB = 8;
    auto code = [](uint32_t local) { return (7u << 16) | local; };
    auto expect = [&](const char* name, Params p, MiyuraStatus st, uint32_t local, int32_t j) {
        Setup s;
        s.m = base.m;
        s.add_ext(7, std::move(p));
        Det r = validate(s.config());
        bool pos = j >= 0;
        bool good_ = r.st == st && detail_is(r.d, st, 9, SUB, code(local), pos ? j : -1, pos ? 1 : -1, 0, pos ? j : -1);
        ++tfw::checks();
        if (!good_)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(name) + ": st=" + std::to_string(r.st) + " field=" + tfw::hex32(r.d.field_code) +
                                 " chain=" + std::to_string(r.d.chain_index) + " node=" + std::to_string(r.d.node_index) +
                                 " elem=" + std::to_string(r.d.element_index));
    };
    auto with = [&](int j, std::function<void(Cone&)> f) {
        auto v = good();
        f(v[static_cast<size_t>(j)]);
        return x7_params(v);
    };
    // 合法边界全部放行
    {
        Setup s;
        s.m = base.m;
        auto v = good();
        v[0].c0 = tfw::ffrom(0x40490FDBu);
        v[0].c1 = tfw::ffrom(0xC0490FDBu);
        v[0].a0 = tfw::ffrom(0x358637BDu);
        v[0].a1 = tfw::ffrom(0x40490FDBu);
        v[0].beta = tfw::ffrom(0x3F7D70A4u);
        v[1].c0 = -0.0f;
        v[1].beta = 0.0f;
        s.add_ext(7, x7_params(v));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        Setup z;
        z.m = base.m;
        z.add_ext(7, x7_params({}));
        CHECK_EQ(validate(z.config()).st, MIYURA_OK);
        Setup dis;
        dis.m = base.m;
        dis.add_ext(7, x7_params(std::vector<Cone>(3)));  // 全部禁用
        CHECK_EQ(validate(dis.config()).st, MIYURA_OK);
    }
    // L1
    expect("params_bytes 8", Params{{8u, 0u}}, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1);
    {  // 块自述 struct_size 与 params_bytes 不符：由外层 ⑨(b) 的块大小检查先行拒收（MIYURA_FIELD_EXT_PARAMS_BLOCK_SIZE）
        Setup s;
        s.m = base.m;
        s.add_ext(7, x7_params(good(), 12 + 20 * 3 + 4));
        Det r = validate(s.config());
        CHECK_EQ(r.st, MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK_EQ(r.d.field_code, static_cast<uint32_t>(MIYURA_FIELD_EXT_PARAMS_BLOCK_SIZE));
    }
    expect("count vs size (struct_size self-consistent)", x7_params(std::vector<Cone>(2, ok), -1, 3), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1);
    expect("count vs size", x7_params(good(), -1, 2), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1);
    // L2、L3
    expect("reserved", x7_params(good(), -1, -1, 1u), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1);
    {  // cone_count = T - 1（struct_size 自洽）
        Params p = x7_params(std::vector<Cone>(2, ok));
        expect("count T-1", p, MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1);
    }
    expect("half disabled", with(1, [](Cone& c) { c.a0 = -1.0f; }), MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 1);
    expect("half disabled/nan", with(2, [](Cone& c) { c.a0 = -1.0f; c.a1 = tfw::ffrom(0x7FC00000u); }),
           MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 2);
    // L6
    expect("c0 pi+1ulp", with(0, [](Cone& c) { c.c0 = tfw::ffrom(0x40490FDCu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0);
    expect("c0 nan", with(1, [](Cone& c) { c.c0 = tfw::ffrom(0x7FC00000u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 1);
    expect("c1 -pi-1ulp", with(2, [](Cone& c) { c.c1 = tfw::ffrom(0xC0490FDCu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 2);
    expect("a0 +0", with(0, [](Cone& c) { c.a0 = 0.0f; }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0);
    expect("a0 1e-6 pred", with(0, [](Cone& c) { c.a0 = tfw::ffrom(0x358637BCu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0);
    expect("a0 pi succ", with(1, [](Cone& c) { c.a0 = tfw::ffrom(0x40490FDCu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 1);
    expect("a1 +0", with(2, [](Cone& c) { c.a1 = 0.0f; }), MIYURA_ERR_INVALID_DOMAIN, 0x0043, 2);
    expect("a1 1e-6 pred", with(0, [](Cone& c) { c.a1 = tfw::ffrom(0x358637BCu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0043, 0);
    expect("beta -0", with(1, [](Cone& c) { c.beta = -0.0f; }), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 1);
    expect("beta 0.99 succ", with(0, [](Cone& c) { c.beta = tfw::ffrom(0x3F7D70A5u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0);
    expect("beta nan", with(2, [](Cone& c) { c.beta = tfw::ffrom(0x7FC00000u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 2);
    // 禁用节点的 center/beta 仍须合法
    expect("disabled still checks center", with(1, [](Cone& c) { c.a0 = c.a1 = -1.0f; c.c1 = 4.0f; }),
           MIYURA_ERR_INVALID_DOMAIN, 0x0041, 1);
    // 复合错误取首个：节点 0 的 beta 非法与节点 1 的 c0 非法 -> 节点 0；同节点 c0 与 beta -> c0
    {
        auto v = good();
        v[0].beta = -0.0f;
        v[1].c0 = 9.0f;
        expect("first by node", x7_params(v), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0);
        v[0].c0 = 9.0f;
        expect("first by offset", x7_params(v), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0);
        // L3（配对）先于 L6
        v[2].a0 = -1.0f;
        expect("L3 before L6", x7_params(v), MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 2);
    }
}

// ================================================================ 热更新、摘要、确定性
TEST(c_x7_8_hot_update_digest_and_determinism) {
    Setup s;
    s.m = line_model(3, 1.0f);
    Cone k;
    k.a0 = k.a1 = 0.5f;
    k.beta = 0.1f;
    s.add_ext(7, x7_params(std::vector<Cone>(3, k)));
    Inst I(s.config());
    if (!I.p) return;
    One r(s.m);
    run_reset_frame(I.p, s.m, {V3{1, 0, 0}, V3{1, 0, 0}, V3{1, 0, 0}}, &r);
    Bytes snap = r3::save(I.p);
    auto upd = [&](Params p, MiyuraErrorDetail* d) {
        Setup u = s;
        u.pr[0] = std::move(p);
        return miyura_update_params(I.p, u.config(), d);
    };
    // 热字段改动：center / semi_axis / soft_margin、整体禁用与重新启用
    {
        Cone n = k;
        n.c0 = 0.1f;
        n.c1 = -0.2f;
        n.a0 = 0.7f;
        n.beta = 0.3f;
        MiyuraErrorDetail d = r3::sentinel_detail();
        CHECK_EQ(upd(x7_params(std::vector<Cone>(3, n)), &d), MIYURA_OK);
        CHECK(r3::load(I.p, snap) == MIYURA_OK);  // 既有快照仍可加载
        Cone off;
        CHECK_EQ(upd(x7_params(std::vector<Cone>(3, off)), nullptr), MIYURA_OK);
        CHECK_EQ(upd(x7_params(std::vector<Cone>(3, k)), nullptr), MIYURA_OK);
    }
    MiyuraDigestSet before = r3::digests(I.p);
    Bytes snap_before = r3::save(I.p);
    {  // 仅单轴置 -1：L3 0x0022
        auto v = std::vector<Cone>(3, k);
        v[1].a0 = -1.0f;
        MiyuraErrorDetail d = r3::sentinel_detail();
        CHECK_EQ(upd(x7_params(v), &d), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(d, MIYURA_ERR_INVALID_ARGUMENT, 9, 8, (7u << 16) | 0x0022u, 1, 1, 0, 1));
    }
    {  // 拓扑字段 cone_count 改动：⑨(j) 拒收，定位 (7<<16)|0x7FFF
        MiyuraErrorDetail d = r3::sentinel_detail();
        CHECK_EQ(upd(x7_params({}), &d), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(d, MIYURA_ERR_INVALID_ARGUMENT, 9, 10, (7u << 16) | 0x7FFFu, -1, -1, 0, -1));
    }
    // 拒收后原参数保持不变
    MiyuraDigestSet after = r3::digests(I.p);
    CHECK(std::memcmp(&before, &after, sizeof before) == 0);
    CHECK(r3::save(I.p) == snap_before);
    // 扩展区条目：(7, 1, 0)，快照可恢复
    CHECK(r3::load(I.p, snap_before) == MIYURA_OK);
    CHECK(snap_before.size() > 8u);
    // 重复运行 / 存档恢复续跑 / 批量步进与单步逐位一致；extensions[] 正逆序创建逐字节一致
    auto build = [&](bool reverse) {
        Setup t;
        t.m = line_model(2, 1.0f);
        Cone c2;
        c2.a0 = c2.a1 = 0.3f;
        c2.beta = 0.2f;
        std::vector<Elas> e(2);
        e[0].rmax = 1.5f;
        e[0].rmin = 0.8f;
        e[0].k = 0.3f;
        e[1] = e[0];
        if (reverse) {
            t.add_ext(8, x8_params(e));
            t.add_ext(7, x7_params({c2, c2}));
        } else {
            t.add_ext(7, x7_params({c2, c2}));
            t.add_ext(8, x8_params(e));
        }
        return t;
    };
    Setup f1 = build(false), f2 = build(true);
    Inst A(f1.config()), B(f2.config()), C(f1.config()), D(f1.config());
    if (!A.p || !B.p || !C.p || !D.p) return;
    Bytes snap40;
    for (int i = 1; i <= 40; ++i) {
        FrameSpec fs;
        fs.force = {{MiyuraVec3{0.05f * static_cast<float>(i % 4), 0.2f, 0.0f}}, {MiyuraVec3{0.0f, -0.1f * static_cast<float>(i % 3), 0.1f}}};
        Output oa(total_nodes(f1.m), 0), ob(total_nodes(f1.m), 0), oc(total_nodes(f1.m), 0), od(total_nodes(f1.m), 0);
        CHECK_EQ(step_spec(A.p, f1.m, fs, &oa), MIYURA_OK);
        CHECK_EQ(step_spec(B.p, f2.m, fs, &ob), MIYURA_OK);
        CHECK_EQ(step_spec(C.p, f1.m, fs, &oc), MIYURA_OK);
        {  // D 经批量入口
            Frame f = build_frame(f1.m, completed(D.p) + 1, fs);
            MiyuraInstance* arr[1] = {D.p};
            uint32_t bad = 0;
            CHECK_EQ(miyura_step_batch(arr, &f.in, &od.out, 1, &bad), MIYURA_OK);
        }
        CHECK(oa.bytes() == ob.bytes());
        CHECK(oa.bytes() == oc.bytes());
        CHECK(oa.bytes() == od.bytes());
        if (i == 20) snap40 = r3::save(A.p);
    }
    CHECK(r3::save(A.p) == r3::save(C.p));
    CHECK(r3::save(A.p) == r3::save(D.p));
    CHECK(base_area(A.p) == base_area(B.p));
    CHECK(r3::state_eq(A.p, B.p));
    // 存档恢复续跑
    Inst E(f1.config());
    if (E.p) {
        CHECK(r3::load(E.p, snap40) == MIYURA_OK);
        for (int i = 21; i <= 40; ++i) {
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.05f * static_cast<float>(i % 4), 0.2f, 0.0f}}, {MiyuraVec3{0.0f, -0.1f * static_cast<float>(i % 3), 0.1f}}};
            Output oe(total_nodes(f1.m), 0);
            CHECK_EQ(step_spec(E.p, f1.m, fs, &oe), MIYURA_OK);
        }
        CHECK(r3::state_eq(A.p, E.p));
    }
}

// ================================================================ 注册表与快照扩展区
TEST(x7_registry_snapshot_sgex_entry) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    bool found = false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == 7u && v.supported_extensions[i].version == 1u) found = true;
    CHECK(found);
    Setup s;
    s.m = line_model(2, 1.0f);
    Cone k;
    k.a0 = k.a1 = 0.5f;
    s.add_ext(7, x7_params({k, k}));
    Inst I(s.config());
    if (!I.p) return;
    Bytes snap = r3::save(I.p);
    const size_t sgex = 128 + I.p->layout.float_end;
    CHECK(std::memcmp(snap.data() + sgex, "SGEX", 4) == 0);
    CHECK_EQ(r3::rd32(snap, sgex + 4), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 8), 7u);
    CHECK_EQ(r3::rd32(snap, sgex + 12), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 16), 0u);
    // version 2 / 缺失 / state_bytes 非 0 的载入拒收
    Bytes bad = snap;
    r3::wr32(bad, sgex + 12, 2u);
    r3::fix_checksum(bad);
    CHECK_EQ(r3::load(I.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
    Setup plain;
    plain.m = line_model(2, 1.0f);
    Inst P(plain.config());
    if (P.p) CHECK_EQ(r3::load(P.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
}

// ================================================================ 零堆分配
TEST(x7_zero_heap_allocation) {
    Setup s;
    r3::build_base_model(s.m);
    Cone k;
    k.a0 = k.a1 = 0.02f;
    k.beta = 0.3f;
    s.add_ext(7, x7_params(std::vector<Cone>(7, k)));
    Setup hot = s;
    r3::tweak_hot(hot.m);
    hot.pr[0] = x7_params(std::vector<Cone>(7, Cone{0.1f, 0.0f, 0.03f, 0.03f, 0.2f}));
    Inst I(s.config());
    if (!I.p) return;
    const MiyuraInstanceConfig* hc = hot.config();
    Output o(total_nodes(s.m), total_terminals(s.m));
    uint32_t n = 0;
    miyura_query_state_size(I.p, &n);
    Bytes buf(n);
    std::vector<Frame> frames;
    for (uint64_t i = 1; i <= 30; ++i) frames.push_back(r3::mkframe(s.m, i));
    {
        AllocScope sc;
        for (size_t i = 0; i < frames.size(); ++i) {
            CHECK_EQ(miyura_step(I.p, &frames[i].in, &o.out), MIYURA_OK);
            if (i == 10) CHECK_EQ(miyura_update_params(I.p, hc, nullptr), MIYURA_OK);
        }
        CHECK_EQ(miyura_save_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        MiyuraFrameStats fs{};
        fs.struct_size = sizeof fs;
        CHECK_EQ(miyura_read_frame_stats(I.p, -1, &fs), MIYURA_OK);
        CHECK_EQ(sc.count(), 0u);
    }
}

TFW_MAIN()
