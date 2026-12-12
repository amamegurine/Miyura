// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X8 轴向弹性伸缩（K3）。补充。
// 参考值：按在测试侧独立编码的阶段 B / 阶段 E 单骨段求值（经核心 vecmath 的 limit 与 aim_segment）与可手算的容差断言。
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "myr_x78_common.h"

using namespace x78;
using miyura::V3;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t EXT_FIX_REC = 0x80000021u;  // 全 12 点调用序列记录夹具
constexpr uint32_t EXT_FIX_MOVE = 0x80000033u; // 阶段间点平移夹具（P2 改写型）

bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }
V3 P0() { return miyura::transform_point(miyura::m4_identity(), V3{0.0f, 0.0f, 0.0f}); }

// 步骤 3（测试侧独立编码）
V3 rebound(V3 p, V3 p0, float Lrest, float k) {
    using namespace miyura;
    V3 d{p.x - p0.x, p.y - p0.y, p.z - p0.z};
    float q = len2(d);
    if (!(q > miyura::k::EPS_GEOM)) return p;
    float L = sqrt_f32(q);
    float e = Lrest - L;
    if (e == 0.0f) return p;
    float Lnew = L + (e * k);
    if (!(Lnew >= 0.0f)) Lnew = 0.0f;
    float s = Lnew / L;
    return V3{p0.x + (s * d.x), p0.y + (s * d.y), p0.z + (s * d.z)};
}

// 单骨段（N = 2，根在原点，L = 1，s_x = 1）一帧 oracle：外力 f（沿 +X），dt；group 为分阶段群组管线；
// x0 为帧初的节点 1 位置（p = p_prev = (x0, 0, 0)，速度 0）
V3 oracle_step(float f, float dt, bool /*group*/, const Elas& e, bool x8, float x0 = 1.0f) {
    using namespace miyura;
    V3 p_prev{x0, 0.0f, 0.0f};
    V3 p{x0 + f, 0.0f, 0.0f};  // v = 0 + f，p = x0 + v
    const float Lrest = 1.0f * 1.0f;
    float Lmax = Lrest, Lmin = Lrest;
    if (x8) {
        Lmax = (e.rmax == 1.0f) ? Lrest : Lrest * e.rmax;
        if (e.k > 0.0f) p = rebound(p, P0(), Lrest, e.k);
        if (e.rmin != 1.0f) Lmin = Lrest * e.rmin;
    }
    if (dt != 1.0f) {  // / 单链路径的步长比例插值（紧接之后，基于 K3 回弹后的 p_i）
        V3 d = sub(p, p_prev);
        float L = sqrt_f32(len2(d));
        if (L >= miyura::k::TAU_MIN) {
            float sinv = 1.0f / L;
            V3 dh = V3{sinv * d.x, sinv * d.y, sinv * d.z};
            p = add(p_prev, mul(L * dt, dh));
        }
    }
    p = limit(p, P0(), Lmax);
    float hmin[2] = {-3.0f, -3.0f}, hmax[2] = {3.0f, 3.0f};
    return joint_oracle(p, 0, hmin, hmax, Lmin, nullptr).p;
}

Model elastic_model(uint32_t chains = 1) {
    Model m = line_model(chains, 1.0f);
    for (uint32_t c = 0; c < chains; ++c) {
        m.chains[c].first_pass_priority = 1;
    }
    m.finalize();
    return m;
}
MiyuraVec3 fx(float x) { return MiyuraVec3{x, 0.0f, 0.0f}; }

// 单次步进（dt、外力），返回节点 1 的输出位置
struct StepRes {
    Output out;
    MiyuraStatus st = MIYURA_OK;
    MiyuraFrameStats fs{};
    explicit StepRes(const Model& m) : out(total_nodes(m), 0) {}
};
StepRes step_force(MiyuraInstance* inst, const Model& m, float f, float dt) {
    StepRes r(m);
    FrameSpec fs;
    fs.dt = dt;
    fs.force = {{fx(f)}};
    r.out.fill(0xAB);
    r.st = step_spec(inst, m, fs, &r.out);
    r.fs.struct_size = sizeof r.fs;
    miyura_read_frame_stats(inst, 0, &r.fs);
    return r;
}
bool same_pos(const MiyuraVec3& a, V3 b) { return a.x == b.x && a.y == b.y && a.z == b.z; }

// 首帧（创建后第一次 step）起算于塌缩姿态：先以零步长姿态列表重置放行帧把各链节点 1 置于 (1, 0, 0)，速度为 0
void prime(MiyuraInstance* inst, const Model& m) {
    Output o(total_nodes(m), 0);
    FrameSpec fs;
    fs.dt = 0.0f;
    fs.reset.assign(m.chains.size(), 2);
    for (size_t c = 0; c < m.chains.size(); ++c) fs.pose.push_back({rpose(V3{1.0f, 0.0f, 0.0f})});
    CHECK_EQ(step_spec(inst, m, fs, &o), MIYURA_OK);
}

// 创建启用 X8（e 为空则不启用）的实例并步进一次
StepRes one_frame(Model m, const Elas* e, float f, float dt, bool group = false, uint8_t fpp = 1) {
    Setup s;
    s.m = m;
    s.m.chains[0].first_pass_priority = fpp;
    if (group) make_group(s.m, 0);
    if (e) s.add_ext(8, x8_params({*e}));
    Inst I(s.config());
    StepRes bad(s.m);
    if (!I.p) return bad;
    prime(I.p, s.m);
    return step_force(I.p, s.m, f, dt);
}

}  // namespace

// ================================================================ 中性默认逐位等价
TEST(c_x8_1_neutral_default_bitwise_equivalence) {
    auto mk = [](int kind) {
        Setup s;
        r3::build_base_model(s.m);
        const uint32_t T = nonroot_total(s.m);
        if (kind == 1) s.add_ext(8, x8_params({}));
        if (kind == 2) s.add_ext(8, x8_params(std::vector<Elas>(T)));
        return s;
    };
    Setup a = mk(0), b = mk(1), c = mk(2);
    Setup ha = a, hb = b, hc = c;
    r3::tweak_hot(ha.m);
    r3::tweak_hot(hb.m);
    r3::tweak_hot(hc.m);
    equiv_sequence({&a, &b, &c}, {&ha, &hb, &hc}, 120);
}

// ================================================================ 最大伸长与阶段 B 限幅
TEST(c_x8_2_max_stretch) {
    Elas e;
    e.rmax = 1.25f;
    {  // (a) 外力 +0.5：p = 1.5 被截于 1.25；未启用 X8 的对照截回 1.0
        StepRes on = one_frame(elastic_model(), &e, 0.5f, 1.0f);
        StepRes off = one_frame(elastic_model(), nullptr, 0.5f, 1.0f);
        CHECK_EQ(on.st, MIYURA_OK);
        CHECK(same_pos(on.out.pos[1], oracle_step(0.5f, 1.0f, false, e, true)));
        CHECK(near(on.out.pos[1].x, 1.25f, 2e-6f));
        CHECK(near(off.out.pos[1].x, 1.0f, 2e-6f));
        CHECK(same_pos(off.out.pos[1], oracle_step(0.5f, 1.0f, false, e, false)));
        // 输出矩阵平移列同为节点位置：M_1 的 x 平移
        CHECK(near(on.out.mu[0].m[3], 1.25f, 2e-6f) || near(on.out.mu[1].m[3], 1.25f, 2e-6f));
    }
    {  // (b) 外力 +0.1：未超 1.25，不触发限幅
        StepRes on = one_frame(elastic_model(), &e, 0.1f, 1.0f);
        CHECK(near(on.out.pos[1].x, 1.1f, 2e-6f));
        CHECK(on.out.pos[1].x == 1.0f + 0.1f);
        CHECK(same_pos(on.out.pos[1], oracle_step(0.1f, 1.0f, false, e, true)));
    }
}

// ================================================================ 最小压缩与规格
TEST(c_x8_3_min_compress) {
    {  // (a) rmin = 0.5：p = 0.6 不被推出
        Elas e;
        e.rmin = 0.5f;
        StepRes on = one_frame(elastic_model(), &e, -0.4f, 1.0f);
        StepRes off = one_frame(elastic_model(), nullptr, -0.4f, 1.0f);
        CHECK(near(on.out.pos[1].x, 0.6f, 2e-6f));
        CHECK(near(off.out.pos[1].x, 1.0f, 2e-6f));
        CHECK(same_pos(on.out.pos[1], oracle_step(-0.4f, 1.0f, false, e, true)));
    }
    {  // (b) rmin = 0.8：触发压缩写回至 0.8
        Elas e;
        e.rmin = 0.8f;
        StepRes on = one_frame(elastic_model(), &e, -0.4f, 1.0f);
        CHECK(near(on.out.pos[1].x, 0.8f, 2e-6f));
        CHECK(same_pos(on.out.pos[1], oracle_step(-0.4f, 1.0f, false, e, true)));
    }
    {  // (c) rmin = +0：节点落于原点，无 NaN
        Setup s;
        s.m = elastic_model();
        Elas e;
        e.rmin = 0.0f;
        s.add_ext(8, x8_params({e}));
        Inst I(s.config());
        if (!I.p) return;
        prime(I.p, s.m);
        Output o(2, 0);
        FrameSpec fs;
        fs.dt = 1.0f;  // K3 仅 dt > 0 时生效：L_min = 0，节点落于原点不被推出
        fs.reset = {2};
        fs.pose = {{rpose(V3{0.0f, 0.0f, 0.0f})}};
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK(o.pos[1].x == 0.0f && o.pos[1].y == 0.0f && o.pos[1].z == 0.0f);
        FrameSpec f2;
        CHECK_EQ(step_spec(I.p, s.m, f2, &o), MIYURA_OK);  // 次帧 L <= g 保护
        CHECK(o.pos[1].x == o.pos[1].x);
    }
}

// ================================================================ 轴向回弹与规格限速
TEST(c_x8_4_axial_rebound) {
    Elas e;
    e.rmax = 2.0f;
    e.rmin = 0.5f;
    e.k = 0.5f;
    {  // (a) p = 1.4 -> 1.2
        StepRes on = one_frame(elastic_model(), &e, 0.4f, 1.0f);
        CHECK(near(on.out.pos[1].x, 1.2f, 3e-6f));
        CHECK(same_pos(on.out.pos[1], oracle_step(0.4f, 1.0f, false, e, true)));
    }
    {  // (b) k = 1：强回弹，位移超过 v_max，限速（dt = 1.0f 的 reset_mode == 2 直接构造初态）
        // 沿用题首配置，rebound_stiffness = 1.0f 为唯一差异。根在原点，M_parent = I；第 1 帧 dt = 1.0f，
        // 带列表重置把节点 1 置于 (1.8f, 0, 0)、速度 0；阶段 B 积分后 p_1 = p_prev,1 = (1.8f, 0, 0)；
        // K3 有效上限 2.0f，回弹到约 (1.0f, 0, 0)；速度约 (-0.8f, 0, 0)，限为约 (-0.2f, 0, 0)。
        // 字面量只描述物理量：binary32 下 1.0f - 1.8f = -0.79999995f，故位置、速度的逐位期望取 oracle 运算结果。
        Setup s;
        s.m = elastic_model();
        Elas e1 = e;
        e1.k = 1.0f;
        s.add_ext(8, x8_params({e1}));
        Inst I(s.config());
        if (!I.p) return;
        Output o(2, 0);
        FrameSpec fs;
        fs.dt = 1.0f;
        fs.reset = {2};
        fs.pose = {{rpose(V3{1.8f, 0.0f, 0.0f})}};
        o.fill(0xAB);
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        MiyuraFrameStats st{};
        st.struct_size = sizeof st;
        miyura_read_frame_stats(I.p, 0, &st);
        const V3 ex = oracle_step(0.0f, 1.0f, false, e1, true, 1.8f);
        CHECK(same_pos(o.pos[1], ex));
        CHECK(near(o.pos[1].x, 1.0f, 2e-5f));
        CHECK_EQ(st.speed_cap_hits, 1u);
        // oracle 速度：v = (p - p_prev) * (1.0f / dt)，v <- (v_max / sqrt(len2(v))) * v
        V3 v0 = miyura::mul(miyura::sub(ex, V3{1.8f, 0.0f, 0.0f}), 1.0f / 1.0f);
        CHECK(miyura::len2(v0) > miyura::k::V_MAX0 * miyura::k::V_MAX0);
        const V3 vx = miyura::mul(miyura::k::V_MAX0 / miyura::sqrt_f32(miyura::len2(v0)), v0);
        const miyura::V3 v = miyura::make_state_view(I.p->layout, I.p->state).v[1];
        CHECK(v.x == vx.x && v.y == vx.y && v.z == vx.z);
        CHECK(near(v.x, -0.2f, 2e-5f));
    }
    {  // (c) 重合退化段：跳过回弹，无 NaN
        Setup s;
        s.m = elastic_model();
        s.add_ext(8, x8_params({e}));
        Inst I(s.config());
        if (!I.p) return;
        prime(I.p, s.m);
        Output o(2, 0);
        FrameSpec fs;
        fs.dt = 1.0f;
        fs.reset = {2};
        fs.pose = {{rpose(V3{0.0f, 0.0f, 0.0f})}};
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK(o.pos[1].x == o.pos[1].x && o.pos[1].y == o.pos[1].y && o.pos[1].z == o.pos[1].z);
    }
}

// ================================================================ 双管线、非单位步长与生命周期门限
TEST(c_x8_5_both_pipelines_and_dt) {
    const Elas es[2] = {Elas{1.5f, 0.6f, 0.4f}, Elas{2.0f, 0.5f, 0.0f}};
    for (const Elas& e : es)
        for (int group = 0; group < 2; ++group)
            for (uint8_t fpp : {static_cast<uint8_t>(0), static_cast<uint8_t>(1)})
                for (float dt : {0.5f, 1.0f})
                    for (float f : {0.7f, -0.6f, 0.2f}) {
                        StepRes r = one_frame(elastic_model(), &e, f, dt, group != 0, fpp);
                        CHECK_EQ(r.st, MIYURA_OK);
                        V3 ex = oracle_step(f, dt, group != 0, e, true);
                        ++tfw::checks();
                        if (!same_pos(r.out.pos[1], ex))
                            tfw::report_fail(__FILE__, __LINE__,
                                             "combo rmax=" + std::to_string(e.rmax) + " group=" + std::to_string(group) +
                                                 " fpp=" + std::to_string(fpp) + " dt=" + std::to_string(dt) + " f=" + std::to_string(f) +
                                                 " got " + std::to_string(r.out.pos[1].x) + " want " + std::to_string(ex.x));
                    }
}

TEST(c_x8_5b_zero_dt_reset_frame_falls_back_to_default) {
    Elas e;
    e.rmax = 2.0f;
    e.rmin = 0.5f;
    for (float dist : {1.3f, 0.6f}) {
        Setup on, off;
        on.m = off.m = elastic_model();
        on.add_ext(8, x8_params({e}));
        Inst A(on.config()), B(off.config());
        if (!A.p || !B.p) return;
        Output oa(2, 0), ob(2, 0);
        FrameSpec fs;
        fs.dt = 0.0f;
        fs.reset = {2};
        fs.pose = {{rpose(V3{dist, 0.0f, 0.0f})}};
        CHECK_EQ(step_spec(A.p, on.m, fs, &oa), MIYURA_OK);
        CHECK_EQ(step_spec(B.p, off.m, fs, &ob), MIYURA_OK);
        CHECK(near(oa.pos[1].x, 1.0f, 2e-6f));
        CHECK(oa.bytes() == ob.bytes());
    }
}

namespace {
struct Tr {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Tr() : ev(8192), pool(8192) {
        t.events = ev.data();
        t.event_capacity = 8192;
        t.pool = pool.data();
        t.pool_capacity = 8192;
    }
    uint32_t count(uint32_t pt, uint32_t aux) const {
        uint32_t n = 0;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (ev[i].point == pt && ev[i].ext_id == EXT_FIX_REC && (pt != miyura::ext::PT_K3 || ev[i].aux == aux)) ++n;
        return n;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
};
}  // namespace

TEST(c_x8_5c_lifecycle_gating) {
    Setup s;
    s.m = elastic_model();
    s.m.chains[0].stage_a_refresh_matrices = 1;
    s.m.finalize();
    Elas e;
    e.rmax = 1.5f;
    s.add_ext(8, x8_params({e}));
    s.add_ext(EXT_FIX_REC, r3::blk4());
    Inst I(s.config());
    if (!I.p) return;
    Tr tr;
    I.p->test_ext_trace = &tr.t;
    Output o(2, 0);
    using miyura::ext::PT_K3;
    {  // 初始姿态构建（rounds = 0）：不调用 K3
        Frame f = make_frame(s.m, 1, 1.0f);
        MiyuraWarmupInput w = warm_input(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 0, &o.out), MIYURA_OK);
        CHECK_EQ(tr.count(PT_K3, 0), 0u);
        CHECK_EQ(tr.count(PT_K3, 1), 0u);
    }
    {  // 常规步（含阶段 A 矩阵刷新链）：阶段 B 一次、阶段 E 下限一次
        tr.clear();
        FrameSpec fs;
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        CHECK_EQ(tr.count(PT_K3, 0), 1u);
        CHECK_EQ(tr.count(PT_K3, 1), 1u);
    }
    {  // 暂停、零步长重置放行帧：不调用
        tr.clear();
        FrameSpec fs;
        fs.pause = 1;
        CHECK_EQ(step_spec(I.p, s.m, fs, &o), MIYURA_OK);
        FrameSpec z;
        z.dt = 0.0f;
        z.reset = {2};
        z.pose = {{rpose(V3{1.3f, 0.0f, 0.0f})}};
        CHECK_EQ(step_spec(I.p, s.m, z, &o), MIYURA_OK);
        CHECK_EQ(tr.count(PT_K3, 0), 0u);
        CHECK_EQ(tr.count(PT_K3, 1), 0u);
    }
    {  // 预热收敛轮照常：3 轮
        tr.clear();
        Frame f = make_frame(s.m, 1, 1.0f);
        MiyuraWarmupInput w = warm_input(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 3, &o.out), MIYURA_OK);
        CHECK_EQ(tr.count(PT_K3, 0), 3u);
        CHECK_EQ(tr.count(PT_K3, 1), 3u);
    }
}

TEST(c_x8_5d_deferred_equals_immediate_warmup_with_elastic) {
    Model m = hanging_chain(3, 0.1f);
    m.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    m.chains[0].gravity = 0.05f;
    m.finalize();
    Elas e;
    e.rmax = 3.0f;
    e.rmin = 0.4f;
    e.k = 0.2f;
    Setup s, d;
    s.m = d.m = m;
    s.add_ext(8, x8_params({e, e}));
    Inst P(s.config()), Q(s.config()), R(d.config());
    if (!P.p || !Q.p || !R.p) return;
    CHECK_EQ(miyura_set_deferred_warmup(P.p, 3), MIYURA_OK);
    Output o(3, 0), o2(3, 0);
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
    CHECK(o.bytes() != o2.bytes());  // 弹性确实生效
}

// ================================================================ P2 修复仍用 s_x·L_i（未触及节点保留 X8 伸长）
TEST(x8_07_p2_stage_keeps_stretch) {
    Elas e;
    e.rmax = 2.0f;
    Setup s, d;
    s.m = d.m = elastic_model();
    make_group(s.m, 0);
    make_group(d.m, 0);
    Params mv;  // 夹具 0x80000033：{size, point(P2 = 5), chain, node, dx, dy, dz}
    mv.w = {28u, 5u, 0u, 1u, tfw::fbits(0.05f), 0u, 0u};
    s.add_ext(8, x8_params({e}));
    s.add_ext(EXT_FIX_MOVE, mv);
    d.add_ext(EXT_FIX_MOVE, mv);
    Inst A(s.config()), B(d.config());
    if (!A.p || !B.p) return;
    prime(A.p, s.m);
    prime(B.p, d.m);
    StepRes ra = step_force(A.p, s.m, 0.6f, 1.0f), rb = step_force(B.p, d.m, 0.6f, 1.0f);
    CHECK_EQ(ra.st, MIYURA_OK);
    // 夹具在预备重置帧（dt = 0）也平移一次：节点 1.05 起算，外力 0.6 -> 1.65；阶段 B 上限 2.0 不截断，P2 再平移 0.05
    CHECK(near(ra.out.pos[1].x, 1.65f + 0.05f, 3e-6f));  // 伸长保留，P2 平移后未被拉回 s_x·L
    CHECK(near(rb.out.pos[1].x, 1.0f + 0.05f, 3e-6f));   // 对照：无 X8 时阶段 B 截回 1.0 再平移
}

// ================================================================ 校验全表与错误定位
TEST(c_x8_6_validation_table_and_locations) {
    Setup base;
    base.m = line_model(3, 1.0f);  // T = 3
    auto good = [&]() { return std::vector<Elas>(3); };
    const uint32_t SUB = 8;
    auto expect = [&](const char* name, Params p, MiyuraStatus st, uint32_t local, int32_t j) {
        Setup s;
        s.m = base.m;
        s.add_ext(8, std::move(p));
        Det r = validate(s.config());
        bool pos = j >= 0;
        bool ok = r.st == st && detail_is(r.d, st, 9, SUB, (8u << 16) | local, pos ? j : -1, pos ? 1 : -1, 0, pos ? j : -1);
        ++tfw::checks();
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(name) + ": st=" + std::to_string(r.st) + " field=" + tfw::hex32(r.d.field_code) +
                                 " chain=" + std::to_string(r.d.chain_index) + " node=" + std::to_string(r.d.node_index) +
                                 " elem=" + std::to_string(r.d.element_index));
    };
    auto with = [&](int j, std::function<void(Elas&)> f) {
        auto v = good();
        f(v[static_cast<size_t>(j)]);
        return x8_params(v);
    };
    {  // 合法边界与中性
        Setup s;
        s.m = base.m;
        auto v = good();
        v[0] = Elas{tfw::ffrom(0x447A0000u), tfw::ffrom(0x3F800000u), tfw::ffrom(0x3F800000u)};
        v[1] = Elas{tfw::ffrom(0x3F800000u), 0.0f, 0.0f};
        s.add_ext(8, x8_params(v));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        Setup z;
        z.m = base.m;
        z.add_ext(8, x8_params({}));
        CHECK_EQ(validate(z.config()).st, MIYURA_OK);
    }
    expect("params_bytes 8", Params{{8u, 0u}}, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1);
    expect("count vs size", x8_params(std::vector<Elas>(2), -1, 3), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1);
    expect("reserved", x8_params(good(), -1, -1, 1u), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1);
    expect("count T-1", x8_params(std::vector<Elas>(2)), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1);
    expect("rmax 1-1ulp", with(0, [](Elas& e) { e.rmax = tfw::ffrom(0x3F7FFFFFu); }), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0);
    expect("rmax 1000+1ulp", with(1, [](Elas& e) { e.rmax = tfw::ffrom(0x447A0001u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 1);
    expect("rmax nan", with(2, [](Elas& e) { e.rmax = tfw::ffrom(0x7FC00000u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 2);
    expect("rmin -0", with(0, [](Elas& e) { e.rmin = -0.0f; }), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0);
    expect("rmin 1+1ulp", with(1, [](Elas& e) { e.rmin = tfw::ffrom(0x3F800001u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 1);
    expect("k -0", with(2, [](Elas& e) { e.k = -0.0f; }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 2);
    expect("k 1+1ulp", with(0, [](Elas& e) { e.k = tfw::ffrom(0x3F800001u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0);
    expect("k inf", with(1, [](Elas& e) { e.k = tfw::ffrom(0x7F800000u); }), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 1);
    {  // 复合错误取首个
        auto v = good();
        v[0].k = -0.0f;
        v[1].rmax = 0.5f;
        expect("first by node", x8_params(v), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0);
        v[0].rmin = 2.0f;
        expect("first by offset", x8_params(v), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0);
    }
}

// ================================================================ 热更新、存档恢复与多扩展联合
TEST(c_x8_7_hot_update_snapshot_and_multi_extension) {
    Setup s;
    s.m = line_model(3, 1.0f);
    Elas e;
    e.rmax = 1.5f;
    e.rmin = 0.7f;
    e.k = 0.25f;
    s.add_ext(8, x8_params(std::vector<Elas>(3, e)));
    Inst I(s.config());
    if (!I.p) return;
    Bytes snap = r3::save(I.p);
    auto upd = [&](Params p, MiyuraErrorDetail* d) {
        Setup u = s;
        u.pr[0] = std::move(p);
        return miyura_update_params(I.p, u.config(), d);
    };
    {
        Elas n{2.0f, 0.3f, 0.9f};
        CHECK_EQ(upd(x8_params(std::vector<Elas>(3, n)), nullptr), MIYURA_OK);
        CHECK(r3::load(I.p, snap) == MIYURA_OK);
        CHECK_EQ(upd(x8_params(std::vector<Elas>(3, Elas{})), nullptr), MIYURA_OK);  // 切换至中性
        CHECK_EQ(upd(x8_params(std::vector<Elas>(3, e)), nullptr), MIYURA_OK);
    }
    MiyuraDigestSet before = r3::digests(I.p);
    Bytes sb = r3::save(I.p);
    {
        MiyuraErrorDetail d = r3::sentinel_detail();
        CHECK_EQ(upd(x8_params({}), &d), MIYURA_ERR_INVALID_ARGUMENT);  // elasticity_count 为拓扑字段
        CHECK(detail_is(d, MIYURA_ERR_INVALID_ARGUMENT, 9, 10, (8u << 16) | 0x7FFFu, -1, -1, 0, -1));
        auto bad = std::vector<Elas>(3, e);
        bad[2].rmax = 0.5f;
        d = r3::sentinel_detail();
        CHECK_EQ(upd(x8_params(bad), &d), MIYURA_ERR_INVALID_DOMAIN);
        CHECK(detail_is(d, MIYURA_ERR_INVALID_DOMAIN, 9, 8, (8u << 16) | 0x0040u, 2, 1, 0, 2));
    }
    MiyuraDigestSet after = r3::digests(I.p);
    CHECK(std::memcmp(&before, &after, sizeof before) == 0);
    CHECK(r3::save(I.p) == sb);

    // 拉伸在途状态下的存档恢复：连续运行 vs 中途存档恢复，逐位一致；单帧 / 批量一致
    Setup t;
    t.m = line_model(2, 1.0f);
    Elas e2{1.8f, 0.6f, 0.3f};
    t.add_ext(8, x8_params({e2, e2}));
    Inst A(t.config()), B(t.config()), C(t.config());
    if (!A.p || !B.p || !C.p) return;
    Bytes mid;
    auto frame_spec = [&](int i) {
        FrameSpec fs;
        fs.force = {{MiyuraVec3{0.12f * static_cast<float>(1 + i % 3), 0.0f, 0.0f}}, {MiyuraVec3{-0.1f * static_cast<float>(i % 4), 0.02f, 0.0f}}};
        return fs;
    };
    for (int i = 1; i <= 40; ++i) {
        Output oa(4, 0), oc(4, 0);
        CHECK_EQ(step_spec(A.p, t.m, frame_spec(i), &oa), MIYURA_OK);
        {
            Frame f = build_frame(t.m, completed(C.p) + 1, frame_spec(i));
            MiyuraInstance* arr[1] = {C.p};
            uint32_t bad = 0;
            CHECK_EQ(miyura_step_batch(arr, &f.in, &oc.out, 1, &bad), MIYURA_OK);
        }
        CHECK(oa.bytes() == oc.bytes());
        if (i == 20) mid = r3::save(A.p);
    }
    CHECK(r3::state_eq(A.p, C.p));
    CHECK(r3::load(B.p, mid) == MIYURA_OK);
    for (int i = 21; i <= 40; ++i) {
        Output ob(4, 0);
        CHECK_EQ(step_spec(B.p, t.m, frame_spec(i), &ob), MIYURA_OK);
    }
    CHECK(r3::save(A.p) == r3::save(B.p));

    // X7 + X8 联合：扩展正逆序创建逐字节一致；调用序 K1 < F1 < K3(B) < H1 < K3(E 在 H1 之后)
    Cone k;
    k.a0 = k.a1 = 0.4f;
    k.beta = 0.1f;
    auto build = [&](bool rev) {
        Setup u;
        u.m = line_model(2, 1.0f);
        Params p7 = x7_params({k, k}), p8 = x8_params({e2, e2});
        if (rev) {
            u.add_ext(EXT_FIX_REC, r3::blk4());
            u.add_ext(8, p8);
            u.add_ext(7, p7);
        } else {
            u.add_ext(7, p7);
            u.add_ext(8, p8);
            u.add_ext(EXT_FIX_REC, r3::blk4());
        }
        return u;
    };
    Setup f1 = build(false), f2 = build(true);
    Inst X(f1.config()), Y(f2.config());
    if (!X.p || !Y.p) return;
    Tr tr;
    X.p->test_ext_trace = &tr.t;
    for (int i = 1; i <= 30; ++i) {
        Output ox(4, 0), oy(4, 0);
        FrameSpec fs = frame_spec(i);
        fs.force[0][0].y = 0.3f;
        CHECK_EQ(step_spec(X.p, f1.m, fs, &ox), MIYURA_OK);
        CHECK_EQ(step_spec(Y.p, f2.m, fs, &oy), MIYURA_OK);
        CHECK(ox.bytes() == oy.bytes());
        if (i == 1) {
            using namespace miyura::ext;
            int seq[5] = {-1, -1, -1, -1, -1};  // K1, F1, K3B, H1, K3E 的首个事件下标
            for (uint32_t q = 0; q < tr.t.event_count; ++q) {
                const auto& ev = tr.ev[q];
                if (ev.ext_id != EXT_FIX_REC) continue;
                if (ev.point == PT_K1 && seq[0] < 0) seq[0] = static_cast<int>(q);
                if (ev.point == PT_F1 && seq[1] < 0) seq[1] = static_cast<int>(q);
                if (ev.point == PT_K3 && ev.aux == K3_PHASE_B && seq[2] < 0) seq[2] = static_cast<int>(q);
                if (ev.point == PT_H1 && seq[3] < 0) seq[3] = static_cast<int>(q);
                if (ev.point == PT_K3 && ev.aux == K3_PHASE_E_LMIN && seq[4] < 0) seq[4] = static_cast<int>(q);
            }
            for (int q = 0; q < 5; ++q) CHECK(seq[q] >= 0);
            CHECK(seq[0] < seq[1] && seq[1] < seq[2] && seq[2] < seq[3]);
            CHECK(seq[3] < seq[4]);  // K3 下限在该链第一个非根节点之前、H1 之后
        }
    }
    CHECK(base_area(X.p) == base_area(Y.p));
    CHECK(r3::state_eq(X.p, Y.p));
}

// ================================================================ 注册表与快照扩展区
TEST(x8_registry_snapshot_sgex_entry) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    bool found = false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == 8u && v.supported_extensions[i].version == 1u) found = true;
    CHECK(found);
    Setup s;
    s.m = line_model(2, 1.0f);
    s.add_ext(8, x8_params({Elas{}, Elas{}}));
    Inst I(s.config());
    if (!I.p) return;
    Bytes snap = r3::save(I.p);
    const size_t sgex = 128 + I.p->layout.float_end;
    CHECK(std::memcmp(snap.data() + sgex, "SGEX", 4) == 0);
    CHECK_EQ(r3::rd32(snap, sgex + 8), 8u);
    CHECK_EQ(r3::rd32(snap, sgex + 12), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 16), 0u);
    Bytes bad = snap;
    r3::wr32(bad, sgex + 16, 4u);
    r3::fix_checksum(bad);
    CHECK_EQ(r3::load(I.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
}

// ================================================================ 零堆分配
TEST(x8_zero_heap_allocation) {
    Setup s;
    r3::build_base_model(s.m);
    Elas e{1.4f, 0.5f, 0.3f};
    s.add_ext(8, x8_params(std::vector<Elas>(7, e)));
    Setup hot = s;
    r3::tweak_hot(hot.m);
    hot.pr[0] = x8_params(std::vector<Elas>(7, Elas{2.0f, 0.4f, 0.6f}));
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
        CHECK_EQ(sc.count(), 0u);
    }
}

TFW_MAIN()
