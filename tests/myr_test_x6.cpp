// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// oracle 为测试侧按规格逐步骤独立书写的单侧算子（只用 sfmath 的 sqrt_f32，不用 libm 超越函数）；
// 对 F1 回调的逐位核对经 HookCtx 直接调用（可控位置、父变换与有效重力标量），端到端用规格给出的等价关系。
#include <cstdint>
#include <cstring>
#include <vector>

#include "r4_alloc.h"
#include "myr_r4_common.h"

// 按编号 / 版本升序（X4 有版本 1/2/3，同编号按版本严格升序）
static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace r4;
using miyura::M4;
using miyura::V3;
using miyura::ext::F1View;
using miyura::ext::K1View;
using miyura::ext::PT_F1;
using miyura::ext::PT_K1;

namespace {

constexpr uint32_t X6 = 6u;
constexpr uint32_t X1 = 1u;
constexpr uint32_t F_RA = 0x80000021u;
constexpr float kGPreset = 0.002725f;  // 0x3B3295EA

Setup mk(const Params* p) {
    Setup s;
    r3::build_base_model(s.m);
    if (p) s.add_ext(X6, *p);
    return s;
}
std::vector<X6Chain> neutral_chains() { return std::vector<X6Chain>(kM); }
Params neutral_a0() { return x6_block(neutral_chains(), {}); }
Params neutral_aT() { return x6_block(neutral_chains(), std::vector<X6Att>(kT)); }

Bytes drive(MiyuraInstance* inst, const Model& m) {
    Bytes all;
    auto app = [&](const Bytes& b) { all.insert(all.end(), b.begin(), b.end()); };
    warm(inst, m, 2);
    app(step_n(inst, m, 6));
    {
        Frame f = r3::mkframe(m, completed(inst) + 1, 1.0f);
        f.ctl[1].reset_mode = 1;
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        app(o.bytes());
    }
    {
        Frame f = r3::mkframe(m, completed(inst) + 1, 1.0f);
        f.in.pause = 1;
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        app(o.bytes());
    }
    app(step_n(inst, m, 1, 0.0f));
    app(r3::advance_out(inst, m, 0, 5.0f / 64.0f, nullptr));
    app(step_n(inst, m, 3));
    app(r3::read_out(inst, m));
    return all;
}
bool same_behaviour(Setup& a, Setup& b) {
    r3::Inst A(a.config()), B(b.config());
    if (!A.p || !B.p) return false;
    const Bytes x = drive(A.p, a.m), y = drive(B.p, b.m);
    return x == y && base_eq(A.p, B.p);
}
bool differs(Setup& a, Setup& b) {
    r3::Inst A(a.config()), B(b.config());
    return drive(A.p, a.m) != drive(B.p, b.m);
}
size_t find_sgex(const Bytes& b) {
    for (size_t i = 128; i + 4 <= b.size(); ++i)
        if (std::memcmp(b.data() + i, "SGEX", 4) == 0) return i;
    return 0;
}

// ---------------------------------------------------------------- 单侧算子 oracle（逐步骤，单次舍入）
float o_len2(V3 v) {
    float a = v.x * v.x;
    float b = v.y * v.y;
    float c = v.z * v.z;
    float ab = a + b;
    return ab + c;
}
float o_dot(V3 u, V3 v) {
    float a = u.x * v.x;
    float b = u.y * v.y;
    float c = u.z * v.z;
    float ab = a + b;
    return ab + c;
}
V3 o_fx(V3 p, V3 q, V3 gh, float G, float w) {
    const float tau = ff(0x0da24260u);
    if (!(G >= tau)) return V3{0.0f, 0.0f, 0.0f};
    V3 d{p.x - q.x, p.y - q.y, p.z - q.z};
    float L = miyura::sqrt_f32(o_len2(d));
    const V3 u{-gh.x, -gh.y, -gh.z};
    if (L <= G) {
        const float c = o_dot(d, u);
        const float delta = G - c;
        const float ux = u.x * delta, uy = u.y * delta, uz = u.z * delta;
        d = V3{d.x + ux, d.y + uy, d.z + uz};
        L = miyura::sqrt_f32(o_len2(d));
    }
    if (!(L >= tau)) return V3{0.0f, 0.0f, 0.0f};
    const float sinv = 1.0f / L;
    const V3 n{sinv * d.x, sinv * d.y, sinv * d.z};
    const float s = o_dot(gh, n);
    const float gw = G * w;
    const float k = s * gw;
    const float ax = gh.x * gw, ay = gh.y * gw, az = gh.z * gw;
    const float bx = n.x * k, by = n.y * k, bz = n.z * k;
    return V3{ax + bx, ay + by, az + bz};
}
// 整节点：f_i = (fX(p_i,p_{i-1}) + fX(p_i,p_{i+1})) * 0.5f（末节点仅前驱项）
V3 o_node(const std::vector<V3>& p, uint32_t i, V3 gh, float Gp, float w) {
    V3 f = o_fx(p[i], p[i - 1], gh, Gp, w);
    if (i + 1 < p.size()) {
        const V3 b = o_fx(p[i], p[i + 1], gh, Gp, w);
        const V3 s{f.x + b.x, f.y + b.y, f.z + b.z};
        f = V3{s.x * 0.5f, s.y * 0.5f, s.z * 0.5f};
    }
    return f;
}
float o_clamp01(float x) { return !(x >= 0.0f) ? 0.0f : (!(x <= 1.0f) ? 1.0f : x); }

bool v3_bits_eq(V3 a, V3 b) { return fb(a.x) == fb(b.x) && fb(a.y) == fb(b.y) && fb(a.z) == fb(b.z); }

// ---------------------------------------------------------------- 直接调用 F1 回调的单链夹具
struct Single {
    Setup s;
    explicit Single(uint32_t N, float L, const Params& p, float g = kGPreset) {
        s.m.add_chain(N, L);
        s.m.chains[0].gravity = g;
        s.m.chains[0].stiffness = 0.0f;
        s.m.chains[0].base_root_rotation = MiyuraVec3{0.0f, 0.0f, 0.0f};
        s.m.finalize();
        s.add_ext(X6, p);
    }
};
// 在实例状态中写入链 0 节点位置后调用 X6 的 F1；f 初值为哨兵 (7,7,7)
std::vector<V3> call_f1(MiyuraInstance* inst, const std::vector<V3>& pos, float Gval, const M4& Mp, V3 scale,
                        const float* Gper = nullptr, uint32_t ext_slot = 0) {
    const uint32_t N = static_cast<uint32_t>(pos.size());
    miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
    for (uint32_t i = 0; i < N; ++i) S.p[inst->model.chains[0].flat + i] = pos[i];
    float G[16];
    V3 f[16];
    for (uint32_t i = 0; i < 16; ++i) {
        G[i] = Gper ? Gper[i] : Gval;
        f[i] = V3{7.0f, 7.0f, 7.0f};
    }
    F1View v{N, 1.0f, G, &Mp, scale, f};
    const miyura::ext::ExtSlot& slot = inst->ext.slots[ext_slot];
    miyura::ext::HookCtx ctx{inst, inst->state, 0, slot.params, slot.params_bytes, nullptr, 0, nullptr, false, &v};
    slot.d->hook(PT_F1, ctx);
    return std::vector<V3>(f, f + N);
}
M4 ident() { return miyura::m4_identity(); }

// 单帧输出中的节点位置（浮点）
std::vector<float> pos_floats(const Output& o) {
    std::vector<float> r;
    for (const MiyuraVec3& v : o.pos) {
        r.push_back(v.x);
        r.push_back(v.y);
        r.push_back(v.z);
    }
    return r;
}

}  // namespace

// ----------------------------------------------------------------
TEST(cx6_1_neutral_bitwise_vs_disabled_scenario) {
    std::vector<std::pair<uint32_t, Params>> none, b{{X6, neutral_a0()}}, c{{X6, neutral_aT()}};
    World wa(none), wb(b), wc(c);
    ScenarioResult ra, rb, rc;
    r3::Inst A(wa.base.config()), B(wb.base.config()), C(wc.base.config());
    run_scenario(A.p, wa, &ra);
    run_scenario(B.p, wb, &rb);
    run_scenario(C.p, wc, &rc);
    CHECK(ra.outs.size() > 60u);
    CHECK(ra.outs == rb.outs && ra.st == rb.st);
    CHECK(ra.outs == rc.outs && ra.st == rc.st);
    CHECK(base_eq(A.p, B.p));
    CHECK(base_eq(A.p, C.p));
}

// ----------------------------------------------------------------
TEST(cx6_2_custom_direction_hand_values) {
    // (a) 方向 (0,0,-1)：f_1 = (+0.0f, +0.0f, -0.002725f)
    {
        std::vector<X6Chain> ch(1);
        ch[0].dir[0] = 0.0f; ch[0].dir[1] = 0.0f; ch[0].dir[2] = -1.0f;
        Single S(2, 0.2f, x6_block(ch, {}));
        r3::Inst I(S.s.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        std::vector<V3> pos{V3{0, 0, 0}, V3{0.2f, 0, 0}};
        std::vector<V3> f = call_f1(I.p, pos, kGPreset, ident(), V3{1, 1, 1});
        CHECK_EQ(fb(f[1].x), fb(0.0f));
        CHECK_EQ(fb(f[1].y), fb(0.0f));
        CHECK_EQ(fb(f[1].z), fb(-kGPreset));
        CHECK_EQ(fb(kGPreset), 0x3B3295EAu);
        CHECK(v3_bits_eq(f[1], o_node(pos, 1, V3{0, 0, -1}, kGPreset * 1.0f * 1.0f, 1.0f)));
    }
    // (b) 斜向 (0.6,-0.8,0)：f_1 = ((0.6·g_w)+k, -0.8·g_w, +0)，k = 0.6·g_w
    {
        std::vector<X6Chain> ch(1);
        ch[0].dir[0] = 0.6f; ch[0].dir[1] = -0.8f; ch[0].dir[2] = 0.0f;
        Single S(2, 0.2f, x6_block(ch, {}));
        r3::Inst I(S.s.config());
        std::vector<V3> pos{V3{0, 0, 0}, V3{0.2f, 0, 0}};
        std::vector<V3> f = call_f1(I.p, pos, kGPreset, ident(), V3{1, 1, 1});
        const float gw = kGPreset * 1.0f;
        const float k = 0.6f * gw;
        const float ex = (0.6f * gw) + k, ey = -0.8f * gw;
        CHECK_EQ(fb(f[1].x), fb(ex));
        CHECK_EQ(fb(f[1].y), fb(ey));
        CHECK_EQ(fb(f[1].z), fb(0.0f));
        CHECK(v3_bits_eq(f[1], o_node(pos, 1, V3{0.6f, -0.8f, 0}, kGPreset, 1.0f)));
        // 端到端：整帧步进可运行且与中性方向结果不同
        Setup a = mk(nullptr), b = mk(nullptr);
        std::vector<X6Chain> mc(kM);
        for (auto& c : mc) {
            c.dir[0] = 0.6f; c.dir[1] = -0.8f; c.dir[2] = 0.0f;
        }
        Params pp = x6_block(mc, {});
        a.add_ext(X6, pp);
        CHECK(differs(a, b));
    }
}

// ----------------------------------------------------------------
TEST(cx6_3_minus_y_real_equivalence_tolerance) {
    std::vector<X6Chain> mc(kM);
    for (auto& c : mc) c.mag = 2.0f;
    Params p = x6_block(mc, {});
    Setup a = mk(&p), b = mk(nullptr);
    for (auto& c : b.m.chains) c.gravity = c.gravity * 2.0f;
    r3::Inst A(a.config()), B(b.config());
    warm(A.p, a.m, 2);
    warm(B.p, b.m, 2);
    float worst = 0.0f;
    for (int i = 0; i < 40; ++i) {
        Frame fa = r3::mkframe(a.m, completed(A.p) + 1, 1.0f), fbb = r3::mkframe(b.m, completed(B.p) + 1, 1.0f);
        Output oa(total_nodes(a.m), total_terminals(a.m)), ob(total_nodes(b.m), total_terminals(b.m));
        CHECK_EQ(miyura_step(A.p, &fa.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(B.p, &fbb.in, &ob.out), MIYURA_OK);
        const std::vector<float> x = pos_floats(oa), y = pos_floats(ob);
        for (size_t k = 0; k < x.size(); ++k) {
            float d = x[k] - y[k];
            if (d < 0) d = -d;
            if (d > worst) worst = d;
        }
    }
    CHECK(worst <= 1e-5f);
    CHECK(worst >= 0.0f);
}

// ----------------------------------------------------------------
TEST(cx6_4_singular_branch_and_tiny_gravity_zero) {
    // (a) 预设重力短骨段：L = 0.001 <= G = 0.002725，方向 (0,0,-1)
    {
        std::vector<X6Chain> ch(1);
        ch[0].dir[0] = 0.0f; ch[0].dir[1] = 0.0f; ch[0].dir[2] = -1.0f;
        Single S(2, 0.001f, x6_block(ch, {}));
        r3::Inst I(S.s.config());
        std::vector<V3> pos{V3{0, 0, 0}, V3{0.001f, 0, 0}};
        std::vector<V3> f = call_f1(I.p, pos, kGPreset, ident(), V3{1, 1, 1});
        CHECK(v3_bits_eq(f[1], o_node(pos, 1, V3{0, 0, -1}, kGPreset, 1.0f)));
        CHECK(f[1].z != 0.0f);  // 进入奇异保护分支后 d_z = G，重力有方向分量
        // 校验改写的确使 d_z = G：手算 L' = sqrt(0.001² + G²)，n_z = G/L'
        V3 d{0.001f, 0.0f, kGPreset};
        const float L2 = miyura::sqrt_f32(o_len2(d));
        const float sinv = 1.0f / L2;
        const V3 n{sinv * d.x, sinv * d.y, sinv * d.z};
        const float s = o_dot(V3{0, 0, -1}, n);
        const float gw = kGPreset * 1.0f;
        const float k = s * gw;
        CHECK_EQ(fb(f[1].z), fb((-1.0f * gw) + (n.z * k)));
    }
    // (b) 高倍重力：L = 0.1，G' = 1.3625 > L
    {
        std::vector<X6Chain> ch(1);
        ch[0].dir[0] = 0.0f; ch[0].dir[1] = 0.0f; ch[0].dir[2] = -1.0f;
        ch[0].mag = 500.0f;
        Single S(2, 0.1f, x6_block(ch, {}));
        r3::Inst I(S.s.config());
        std::vector<V3> pos{V3{0, 0, 0}, V3{0.1f, 0, 0}};
        std::vector<V3> f = call_f1(I.p, pos, kGPreset, ident(), V3{1, 1, 1});
        const volatile float mag = 500.0f;
        const float Gp = (kGPreset * mag) * 1.0f;
        CHECK(v3_bits_eq(f[1], o_node(pos, 1, V3{0, 0, -1}, Gp, 1.0f)));
        CHECK(Gp > 0.1f);
    }
    // (c) 极小重力归零：g = 1e-31 与 magnitude_scale = +0.0f，均与同方向 g = +0.0f 对照逐位相同
    {
        std::vector<X6Chain> mc(kM);
        for (auto& c : mc) {
            c.dir[0] = 0.0f; c.dir[1] = 0.0f; c.dir[2] = -1.0f;
        }
        Params p = x6_block(mc, {});
        Setup ref = mk(&p);
        for (auto& c : ref.m.chains) c.gravity = 0.0f;
        Setup tiny = mk(&p);
        for (auto& c : tiny.m.chains) c.gravity = 1.0e-31f;
        CHECK(same_behaviour(tiny, ref));
        std::vector<X6Chain> m0 = mc;
        for (auto& c : m0) c.mag = 0.0f;
        Params p0 = x6_block(m0, {});
        Setup zero = mk(&p0);
        Setup ref2 = mk(&p);
        for (auto& c : ref2.m.chains) c.gravity = 0.0f;
        CHECK(same_behaviour(zero, ref2));
        // 直接调用：零向量精确 +0
        Single S(2, 0.1f, x6_block(std::vector<X6Chain>{m0[0]}, {}));
        r3::Inst I(S.s.config());
        std::vector<V3> pos{V3{0, 0, 0}, V3{0.1f, 0, 0}};
        std::vector<V3> f = call_f1(I.p, pos, kGPreset, ident(), V3{1, 1, 1});
        CHECK_EQ(fb(f[1].x), fb(0.0f));
        CHECK_EQ(fb(f[1].y), fb(0.0f));
        CHECK_EQ(fb(f[1].z), fb(0.0f));
    }
}

// ----------------------------------------------------------------
TEST(cx6_5_rest_shape_attenuation) {
    const float c45 = 0.70710678f;
    M4 Mp = miyura::m4_identity();  // 绕 Z 旋转 π/4（行主序）
    Mp.m[0] = c45; Mp.m[1] = -c45; Mp.m[4] = c45; Mp.m[5] = c45;
    X6Att a{};
    a.c[0] = 0.2f; a.c[1] = 0.0f; a.c[2] = 0.0f;
    a.radius = 0.1f;
    a.minf = 0.25f;
    std::vector<X6Chain> ch(1);
    ch[0].dir[0] = 0.0f; ch[0].dir[1] = 0.0f; ch[0].dir[2] = -1.0f;
    Single S(2, 0.2f, x6_block(ch, {a}));
    Single D(2, 0.2f, x6_block(ch, {}));  // 关闭衰减的同方向对照
    r3::Inst I(S.s.config()), R(D.s.config());
    CHECK(I.p && R.p);
    if (!I.p || !R.p) return;
    // 链根基矩阵：base_root_rotation = 0，local_root_offset = 0，故 M_root 平移列 = 父变换平移（0）；c_1 = transform(Mp, e_1)
    const V3 e{0.2f, 0.0f, 0.0f};
    const V3 c1 = miyura::transform_point(Mp, e);
    auto run = [&](V3 p1) {
        std::vector<V3> pos{V3{0, 0, 0}, p1};
        return call_f1(I.p, pos, kGPreset, Mp, V3{1, 1, 1});
    };
    auto off = [&](float dist) { return V3{c1.x + dist, c1.y, c1.z}; };
    // δ = 0：a = f_min
    {
        const V3 p1 = off(0.0f);
        std::vector<V3> pos{V3{0, 0, 0}, p1};
        const float Gp = (kGPreset * 1.0f) * 0.25f;
        CHECK(v3_bits_eq(run(p1)[1], o_node(pos, 1, V3{0, 0, -1}, Gp, 1.0f)));
    }
    // δ = 0.5ρ：t = 0.5f，a = 0.625f
    {
        const V3 p1 = off(0.05f);
        std::vector<V3> pos{V3{0, 0, 0}, p1};
        const V3 r{p1.x - c1.x, p1.y - c1.y, p1.z - c1.z};
        const float delta = miyura::sqrt_f32(o_len2(r));
        const float t = o_clamp01(delta / 0.1f);
        const float av = 0.25f + ((1.0f - 0.25f) * t);
        const float Gp = (kGPreset * 1.0f) * av;
        CHECK(v3_bits_eq(run(p1)[1], o_node(pos, 1, V3{0, 0, -1}, Gp, 1.0f)));
        CHECK(av > 0.25f && av < 1.0f);
    }
    // δ >= ρ：a = 1，与关闭衰减的同方向对照逐位一致
    for (float dist : {0.1f, 0.2f, 0.7f}) {
        const V3 p1 = off(dist);
        std::vector<V3> pos{V3{0, 0, 0}, p1};
        std::vector<V3> f = run(p1);
        std::vector<V3> g = call_f1(R.p, pos, kGPreset, Mp, V3{1, 1, 1});
        CHECK(v3_bits_eq(f[1], g[1]));
    }
    // 3 节点链：节点 1 radius = -1（禁用），节点 2 radius = 0.1：两节点独立求值
    {
        X6Att a1{};  // 禁用，但 rest_center/min_factor 仍须合法
        a1.radius = -1.0f;
        X6Att a2 = a;
        Single T3(3, 0.2f, x6_block(ch, {a1, a2}));
        Single T3off(3, 0.2f, x6_block(ch, {}));
        r3::Inst J(T3.s.config()), K(T3off.s.config());
        const V3 p1{0.1f, -0.05f, 0.02f};
        const V3 p2 = off(0.03f);
        std::vector<V3> pos{V3{0, 0, 0}, p1, p2};
        std::vector<V3> f = call_f1(J.p, pos, kGPreset, Mp, V3{1, 1, 1});
        std::vector<V3> g = call_f1(K.p, pos, kGPreset, Mp, V3{1, 1, 1});
        CHECK(v3_bits_eq(f[1], g[1]));  // 节点 1 不衰减：与关闭衰减逐位一致
        const V3 r{p2.x - c1.x, p2.y - c1.y, p2.z - c1.z};
        const float t = o_clamp01(miyura::sqrt_f32(o_len2(r)) / 0.1f);
        const float av = 0.25f + ((1.0f - 0.25f) * t);
        CHECK(v3_bits_eq(f[2], o_node(pos, 2, V3{0, 0, -1}, (kGPreset * 1.0f) * av, 1.0f)));
        CHECK(!v3_bits_eq(f[2], g[2]));
    }
}

// ----------------------------------------------------------------
TEST(cx6_6_validation_table_and_location) {
    auto val = [&](const Params& p) {
        Setup s = mk(&p);
        Det d = validate(s.config());
        MiyuraInstance* h = nullptr;
        CHECK_EQ(miyura_create(&s.m.cfg, &h), d.st);
        if (h) miyura_destroy(h);
        return d;
    };
    auto atts = [&]() { return std::vector<X6Att>(kT); };
    // L1：params_bytes == 15（逐字节构造）
    {
        Setup s = mk(nullptr);
        uint8_t raw[15] = {15, 0, 0, 0};
        MiyuraExtensionSelection e{};
        e.struct_size = sizeof e;
        e.extension_id = X6;
        e.version = 1;
        e.params_bytes = 15;
        e.params = raw;
        s.m.finalize();
        s.m.cfg.extension_count = 1;
        s.m.cfg.extensions = &e;
        Det d = validate(&s.m.cfg);
        CHECK(loc_neg(d, MIYURA_ERR_INVALID_STRUCT_SIZE, X6, 0x0001));
    }
    CHECK(loc_neg(val(Params{{16u, 1u, 0u, 0u}}), MIYURA_ERR_INVALID_STRUCT_SIZE, X6, 0x0001));  // 公式不符
    CHECK(loc_neg(val(x6_block(neutral_chains(), {}, 1u)), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, X6, 0x0020));
    CHECK(loc_neg(val(x6_block(std::vector<X6Chain>(2), {})), MIYURA_ERR_INVALID_ARGUMENT, X6, 0x0003));
    CHECK(loc_neg(val(x6_block(neutral_chains(), std::vector<X6Att>(kT - 1))), MIYURA_ERR_INVALID_ARGUMENT, X6, 0x0004));
    // L6 direction：零向量、模长偏离、NaN；定位 element = chain = c
    {
        auto ch = neutral_chains();
        ch[1].dir[0] = ch[1].dir[1] = ch[1].dir[2] = 0.0f;
        CHECK(loc_is(val(x6_block(ch, {})), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0040, 1, 1, -1));
        ch = neutral_chains();
        ch[2].dir[1] = -1.0002f;
        CHECK(loc_is(val(x6_block(ch, {})), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0040, 2, 2, -1));
        ch = neutral_chains();
        ch[0].dir[0] = ff(0x7fc00000u);
        CHECK(loc_is(val(x6_block(ch, {})), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0040, 0, 0, -1));
        ch = neutral_chains();
        ch[0].dir[1] = -1.00005f;  // 容差内通过
        CHECK_EQ(val(x6_block(ch, {})).st, MIYURA_OK);
    }
    // magnitude_scale
    {
        auto ch = neutral_chains();
        ch[1].mag = ff(0x80000000u);
        CHECK(loc_is(val(x6_block(ch, {})), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0041, 1, 1, -1));
        ch[1].mag = ff(0x447A0001u);
        CHECK(loc_is(val(x6_block(ch, {})), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0041, 1, 1, -1));
        ch[1].mag = 1000.0f;
        CHECK_EQ(val(x6_block(ch, {})).st, MIYURA_OK);
    }
    // rest_center / radius / min_factor；j = 4 → 链 1 节点 2
    {
        auto a = atts();
        a[4].c[2] = ff(0x7f800000u);
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0042, 4, 1, 2));
        const uint32_t bad[] = {0x00000000u, 0x80000000u, fb(-0.5f), fb(-2.0f), 0x358637BCu, 0x49742401u, 0x7f800000u, 0x7fc00000u};
        for (uint32_t b : bad) {
            a = atts();
            a[5].radius = ff(b);
            CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0043, 5, 2, 1));
        }
        for (uint32_t ok : {0xBF800000u, 0x358637BDu, 0x49742400u}) {
            a = atts();
            a[5].radius = ff(ok);
            CHECK_EQ(val(x6_block(neutral_chains(), a)).st, MIYURA_OK);
        }
        a = atts();
        a[6].minf = ff(0x80000000u);
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0044, 6, 2, 2));
        a[6].minf = ff(0x3F800001u);
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0044, 6, 2, 2));
        // radius == -1.0f 的节点其 rest_center、min_factor 仍须合法
        a = atts();
        a[0].radius = -1.0f;
        a[0].c[0] = ff(0x7fc00000u);
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0042, 0, 0, 1));
        a = atts();
        a[0].radius = -1.0f;
        a[0].minf = 2.0f;
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0044, 0, 0, 1));
    }
    // 复合错误按全序：reserved 先于 chain_count；链记录先于节点记录；同层偏移升序
    {
        auto ch = neutral_chains();
        auto a = atts();
        a[0].radius = 0.0f;
        ch[2].mag = -1.0f;
        CHECK(loc_is(val(x6_block(ch, a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0041, 2, 2, -1));  // 链记录先于节点记录
        ch[2].dir[1] = 0.0f;
        CHECK(loc_is(val(x6_block(ch, a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0040, 2, 2, -1));  // 同记录内 direction 先于 magnitude
        CHECK(loc_neg(val(x6_block(std::vector<X6Chain>(2), a, 1u)), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, X6, 0x0020));
        a = atts();
        a[1].c[0] = ff(0x7f800000u);
        a[1].minf = -0.0f;
        a[1].radius = 0.0f;
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0042, 1, 0, 2));
        a = atts();
        a[1].radius = 0.0f;
        a[1].minf = -0.0f;
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0043, 1, 0, 2));
        a = atts();
        a[1].minf = -0.0f;
        a[0].minf = 0.5f;
        a[3].radius = 0.0f;  // 节点序 j 升序：先报 j = 1 的 0x0044
        CHECK(loc_is(val(x6_block(neutral_chains(), a)), MIYURA_ERR_INVALID_DOMAIN, X6, 0x0044, 1, 0, 2));
    }
    CHECK_EQ(val(neutral_a0()).st, MIYURA_OK);
    CHECK_EQ(val(neutral_aT()).st, MIYURA_OK);
}

// ----------------------------------------------------------------
TEST(cx6_7_pipelines_warmup_and_gates) {
    std::vector<X6Chain> mc(kM);
    for (auto& c : mc) {
        c.dir[0] = 0.6f; c.dir[1] = -0.8f; c.dir[2] = 0.0f;
        c.mag = 1.5f;
    }
    std::vector<X6Att> at(kT);
    for (uint32_t j = 0; j < kT; ++j) {
        at[j].c[0] = 0.01f * static_cast<float>(j);
        at[j].c[1] = -0.1f;
        at[j].radius = 0.05f;
        at[j].minf = 0.5f;
    }
    Params p = x6_block(mc, at);
    Setup s = mk(&p);
    s.m.chains[1].first_pass_priority = 0;                               // 阶段 B′
    s.m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;  // 单链顺序管线
    Setup n = mk(nullptr);
    n.m.chains[1].first_pass_priority = 0;
    n.m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    CHECK(differs(s, n));
    {  // (b) 立即/延迟预热
        r3::Inst A(s.config()), B(s.config());
        CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
        warm(B.p, s.m, 3);
        CHECK(step_n(A.p, s.m, 1) == step_n(B.p, s.m, 1));
        CHECK(step_n(A.p, s.m, 3) == step_n(B.p, s.m, 3));
        // rounds = 0 初始姿态构建不触发 F1：与未启用实例的基础区逐字节相同
        r3::Inst C(s.config()), D(n.config());
        warm(C.p, s.m, 0);
        warm(D.p, n.m, 0);
        CHECK(base_eq(C.p, D.p));
        // 预热收敛轮照常触发 F1
        r3::Inst E(s.config()), F(n.config());
        warm(E.p, s.m, 2);
        warm(F.p, n.m, 2);
        CHECK(!base_eq(E.p, F.p));
    }
    {  // (c) 暂停、零步长、零步长重置放行帧：与未启用逐位一致
        r3::Inst A(s.config()), B(n.config());
        warm(A.p, s.m, 0);
        warm(B.p, n.m, 0);
        Bytes x, y;
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 2; ++k) {
                MiyuraInstance* inst = k == 0 ? A.p : B.p;
                const Model& m = k == 0 ? s.m : n.m;
                Frame f = r3::mkframe(m, completed(inst) + 1, i < 1 ? 1.0f : 0.0f);
                if (i < 1) f.in.pause = 1;
                if (i == 3) f.ctl[0].reset_mode = 1;  // 零步长重置放行帧
                Output o(total_nodes(m), total_terminals(m));
                CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
                Bytes b = o.bytes();
                Bytes& dst = (k == 0) ? x : y;
                dst.insert(dst.end(), b.begin(), b.end());
            }
        CHECK(x == y);
        CHECK(base_eq(A.p, B.p));
    }
}

// ----------------------------------------------------------------
TEST(cx6_8_determinism_snapshot_and_hot_update) {
    std::vector<X6Chain> mc(kM);
    for (auto& c : mc) {
        c.dir[0] = 0.6f; c.dir[1] = -0.8f; c.dir[2] = 0.0f;
        c.mag = 1.25f;
    }
    std::vector<X6Att> at(kT);
    for (auto& a : at) {
        a.radius = 0.05f;
        a.minf = 0.5f;
    }
    Params p = x6_block(mc, at);
    Setup s = mk(&p);
    {  // 重复运行
        r3::Inst A(s.config()), B(s.config());
        CHECK(drive(A.p, s.m) == drive(B.p, s.m));
        CHECK(base_eq(A.p, B.p));
    }
    {  // 存档恢复
        r3::Inst A(s.config()), B(s.config());
        warm(A.p, s.m, 2);
        step_n(A.p, s.m, 5);
        const Bytes snap = r3::save(A.p);
        const Bytes ra = step_n(A.p, s.m, 6);
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        CHECK(step_n(B.p, s.m, 6) == ra);
    }
    {  // 批量
        r3::Inst I0(s.config()), I1(s.config()), I2(s.config()), I3(s.config()), R(s.config());
        MiyuraInstance* arr[4] = {I0.p, I1.p, I2.p, I3.p};
        for (auto* q : arr) warm(q, s.m, 1);
        warm(R.p, s.m, 1);
        for (int step = 0; step < 5; ++step) {
            Frame f = r3::mkframe(s.m, completed(R.p) + 1, 1.0f);
            std::vector<Output> outs;
            for (int i = 0; i < 4; ++i) outs.emplace_back(total_nodes(s.m), total_terminals(s.m));
            MiyuraFrameInput in[4] = {f.in, f.in, f.in, f.in};
            MiyuraFrameOutput so[4] = {outs[0].out, outs[1].out, outs[2].out, outs[3].out};
            uint32_t first = 0;
            CHECK_EQ(miyura_step_batch(arr, in, so, 4, &first), MIYURA_OK);
            Output ro(total_nodes(s.m), total_terminals(s.m));
            CHECK_EQ(miyura_step(R.p, &f.in, &ro.out), MIYURA_OK);
            for (int i = 0; i < 4; ++i) CHECK(outs[static_cast<size_t>(i)].bytes() == ro.bytes());
        }
    }
    // 热更新与快照
    r3::Inst A(s.config());
    warm(A.p, s.m, 2);
    step_n(A.p, s.m, 4);
    const Bytes snap = r3::save(A.p);
    const size_t sg = find_sgex(snap);
    CHECK(sg != 0u);
    if (sg) {
        CHECK_EQ(r3::rd32(snap, sg + 4), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 8), 6u);
        CHECK_EQ(r3::rd32(snap, sg + 12), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 16), 0u);
    }
    {  // direction 差 1 ULP 的热更新
        auto m2 = mc;
        m2[0].dir[0] = ff(fb(m2[0].dir[0]) + 1u);
        Params p2 = x6_block(m2, at);
        Setup s2 = mk(&p2);
        MiyuraDigestSet d0 = r3::digests(A.p);
        CHECK_EQ(miyura_update_params(A.p, s2.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = r3::digests(A.p);
        CHECK(r3::digest_eq(d0.config_topology_digest, d1.config_topology_digest));
        CHECK(r3::digest_eq(d0.topology_digest, d1.topology_digest));
        CHECK(!r3::digest_eq(d0.config_ext_digest, d1.config_ext_digest));
        CHECK(!r3::digest_eq(d0.params_digest, d1.params_digest));
        CHECK_EQ(r3::load(A.p, snap), MIYURA_OK);  // 既有快照仍可加载
        // radius 热更新成功
        auto a3 = at;
        a3[2].radius = 0.07f;
        Params p3 = x6_block(m2, a3);
        Setup s3 = mk(&p3);
        CHECK_EQ(miyura_update_params(A.p, s3.config(), nullptr), MIYURA_OK);
        // radius = +0.0f 被拒且参数原样
        MiyuraDigestSet d2 = r3::digests(A.p);
        auto a4 = a3;
        a4[2].radius = 0.0f;
        Params p4 = x6_block(m2, a4);
        Setup s4 = mk(&p4);
        MiyuraErrorDetail ed = r3::sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, s4.config(), &ed), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(ed.field_code, (X6 << 16) | 0x0043u);
        MiyuraDigestSet d3 = r3::digests(A.p);
        CHECK(std::memcmp(&d2, &d3, sizeof d2) == 0);
        // attenuation_count 改变：⑨(j) 拒收于 stage 9 substage 10
        Params p5 = x6_block(m2, {});
        Setup s5 = mk(&p5);
        ed = r3::sentinel_detail();
        CHECK(miyura_update_params(A.p, s5.config(), &ed) != MIYURA_OK);
        CHECK_EQ(ed.stage, 9u);
        CHECK_EQ(ed.substage, 10u);
        CHECK_EQ(ed.field_code, (X6 << 16) | 0x7FFFu);
    }
    {  // 快照：1 ULP 实例加载成功；attenuation_count 不同 / 未启用 / 篡改 SGEX 拒收
        auto a2 = at;
        a2[1].minf = ff(fb(a2[1].minf) + 1u);
        Params p2 = x6_block(mc, a2);
        Setup s2 = mk(&p2);
        r3::Inst B(s2.config());
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        Params p3 = x6_block(mc, {});
        Setup s3 = mk(&p3);
        r3::Inst C(s3.config());
        CHECK_EQ(r3::load(C.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        Setup sn = mk(nullptr);
        r3::Inst N(sn.config());
        CHECK_EQ(r3::load(N.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        if (sg) {
            Bytes t = snap;
            r3::wr32(t, sg + 16, 4u);
            r3::fix_checksum(t);
            r3::Inst D(s.config());
            CHECK_EQ(r3::load(D.p, t), MIYURA_ERR_INVALID_STATE_BLOB);
        }
    }
    {  // 版本清单含 {6,1}
        MiyuraVersionInfo v{};
        v.struct_size = sizeof v;
        CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
        bool has = false;
        for (uint32_t i = 0; i < v.supported_extension_count; ++i) {
            if (v.supported_extensions[i].extension_id == 6u && v.supported_extensions[i].version == 1u) has = true;
            if (i > 0) CHECK(miyura_ext_order_ok(v.supported_extensions[i - 1], v.supported_extensions[i]));
        }
        CHECK(has);
    }
}

// ----------------------------------------------------------------
TEST(cx6_9_joint_with_x1) {
    // 直接调用：K1（X1）→ F1（X6），G'_i = ((g·s^g_j)·m)·a_i
    const float sg[2] = {0.5f, 1.5f};
    std::vector<X6Chain> ch(1);
    ch[0].dir[0] = 0.0f; ch[0].dir[1] = 0.0f; ch[0].dir[2] = -1.0f;
    ch[0].mag = 2.0f;
    X6Att a1{}, a2{};
    a1.c[0] = 0.1f; a1.radius = 0.1f; a1.minf = 0.25f;
    a2.radius = -1.0f;
    Single S(3, 0.1f, x6_block(ch, {a1, a2}));
    S.s.add_ext(X1, x1_block({}, {}, {sg[0], sg[1]}));
    r3::Inst I(S.s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    CHECK_EQ(I.p->ext.count, 2u);  // id 升序：X1, X6
    CHECK_EQ(I.p->ext.slots[0].d->id, 1u);
    CHECK_EQ(I.p->ext.slots[1].d->id, 6u);
    float G[16], F[16], K[16];
    for (int i = 0; i < 3; ++i) {
        G[i] = kGPreset;
        F[i] = 0.95f;
        K[i] = 0.0f;
    }
    K1View kv{3, 1.0f, G, F, K};
    const miyura::ext::ExtSlot& s1 = I.p->ext.slots[0];
    miyura::ext::HookCtx c1{I.p, I.p->state, 0, s1.params, s1.params_bytes, nullptr, 0, nullptr, false, &kv};
    s1.d->hook(PT_K1, c1);
    CHECK_EQ(fb(G[1]), fb(kGPreset * sg[0]));
    CHECK_EQ(fb(G[2]), fb(kGPreset * sg[1]));
    const std::vector<V3> pos{V3{0, 0, 0}, V3{0.05f, -0.03f, 0.04f}, V3{0.1f, 0.0f, 0.02f}};
    std::vector<V3> f = call_f1(I.p, pos, 0.0f, ident(), V3{1, 1, 1}, G, 1);
    // 节点 1：衰减 a_1；rest_center = (0.1,0,0) 经 M_root（base_root_rotation = 0）变换
    const V3 c = miyura::transform_point(miyura::build_root_basis(ident(), V3{0, 0, 0}, V3{0, 0, 0}), V3{0.1f, 0, 0});
    const V3 r{pos[1].x - c.x, pos[1].y - c.y, pos[1].z - c.z};
    const float t = o_clamp01(miyura::sqrt_f32(o_len2(r)) / 0.1f);
    const float av = 0.25f + ((1.0f - 0.25f) * t);
    const float G1 = ((kGPreset * sg[0]) * 2.0f) * av;
    const float G2 = ((kGPreset * sg[1]) * 2.0f) * 1.0f;
    CHECK(v3_bits_eq(f[1], o_node(pos, 1, V3{0, 0, -1}, G1, 1.0f)));
    CHECK(v3_bits_eq(f[2], o_node(pos, 2, V3{0, 0, -1}, G2, 1.0f)));
    // 排列无关：[X1, X6] 与 [X6, X1] 状态块逐字节相同、输出逐位相同
    Params px1 = x1_block(fill_n(kT, 0.5f), fill_n(kT, 0.5f), fill_n(kT, 0.5f));
    std::vector<X6Chain> mc(kM);
    for (auto& c2 : mc) {
        c2.dir[0] = 0.6f; c2.dir[1] = -0.8f; c2.dir[2] = 0.0f;
    }
    Params px6 = x6_block(mc, {});
    Setup a = mk(nullptr), b = mk(nullptr);
    a.add_ext(X1, px1);
    a.add_ext(X6, px6);
    b.add_ext(X6, px6);
    b.add_ext(X1, px1);
    r3::Inst A(a.config()), B(b.config());
    CHECK(drive(A.p, a.m) == drive(B.p, b.m));
    CHECK_EQ(A.p->state_bytes, B.p->state_bytes);
    CHECK(std::memcmp(A.p->state, B.p->state, A.p->state_bytes) == 0);
    // 调用顺序：同链 K1 事件先于 F1 事件（记录夹具）
    Setup t2 = a;
    t2.add_ext(F_RA, r3::blk4());
    r3::Inst J(t2.config());
    miyura::ext::ExtTrace tr{};
    std::vector<miyura::ext::ExtTraceEvent> ev(4096);
    std::vector<float> pool(64);
    tr.events = ev.data();
    tr.event_capacity = 4096;
    tr.pool = pool.data();
    tr.pool_capacity = 64;
    J.p->test_ext_trace = &tr;
    warm(J.p, t2.m, 0);
    const uint32_t before = tr.event_count;
    step_n(J.p, t2.m, 1);
    for (uint32_t c3 = 0; c3 < 3; ++c3) {
        int k1 = -1, f1 = -1;
        for (uint32_t i = before; i < tr.event_count; ++i) {
            if (ev[i].chain != c3) continue;
            if (ev[i].point == PT_K1) k1 = static_cast<int>(i);
            if (ev[i].point == PT_F1) f1 = static_cast<int>(i);
        }
        CHECK(k1 >= 0 && f1 > k1);
    }
    J.p->test_ext_trace = nullptr;
}

// ---------------------------------------------------------------- 零堆分配
TEST(cx6_alloc_zero_heap_in_hot_paths) {
    std::vector<X6Chain> mc(kM);
    for (auto& c : mc) {
        c.dir[0] = 0.6f; c.dir[1] = -0.8f; c.dir[2] = 0.0f;
    }
    std::vector<X6Att> at(kT);
    for (auto& a : at) {
        a.radius = 0.05f;
        a.minf = 0.5f;
    }
    Params p = x6_block(mc, at);
    Setup s = mk(&p), hot = mk(&p);
    r3::tweak_hot(hot.m);
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    Frame f = r3::mkframe(s.m, 1, 1.0f);
    Frame wf = r3::mkframe(s.m, 0, 1.0f);
    MiyuraWarmupInput wi = warm_of(wf);
    Output o(total_nodes(s.m), total_terminals(s.m));
    const MiyuraInstanceConfig* hc = hot.config();
    Bytes buf(r3::save(I.p).size());
    {
        AllocScope a;
        CHECK_EQ(miyura_warmup(I.p, &wi, 2, nullptr), MIYURA_OK);
        for (int i = 0; i < 5; ++i) {
            f.in.frame_index = completed(I.p) + 1;
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        }
        CHECK_EQ(miyura_update_params(I.p, hc, nullptr), MIYURA_OK);
        uint32_t n = 0;
        CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
        CHECK_EQ(miyura_save_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(a.count(), 0u);
    }
}

TFW_MAIN()
