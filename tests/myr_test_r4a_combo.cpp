// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 跨扩展联合测试：X1（K1）、X6（F1）、X7（H1）、X8（K3）四扩展联用。
// 依据：规格（中性等价与组合矩阵）、（表序）、设计约定（四种回放方式逐位一致）。
// 模型：{4,3,3,5} 四链（T = 11 个非根节点，M = 4）；链 0/1/2 为分阶段群组（链 2 依附链 0），链 3 为单链顺序链；
// first_pass_priority 取 1/0/1/0；X1/X6/X7/X8 全部取非中性参数。
#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "r4_alloc.h"
#include "myr_r4_common.h"
#include "myr_x78_common.h"

using namespace r4;
using x78::Cone;
using x78::Elas;
using x78::x7_params;
using x78::x8_params;

namespace {

constexpr uint32_t X1 = 1u, X6 = 6u, X7 = 7u, X8 = 8u;
constexpr uint32_t FX_REC = 0x80000021u;   // 全 12 点调用序列记录夹具（未列表）
constexpr uint32_t FX_LIST = 0x80000024u;  // 同上，静态表序 1（“已列项”）
constexpr uint32_t FX_K1 = 0x80000030u;    // K1 改写夹具
constexpr uint32_t FX_F1 = 0x80000031u;    // F1 改写夹具
constexpr uint32_t FX_K3 = 0x80000032u;    // K3 改写夹具
constexpr uint32_t kMc = 4, kTc = 11;

enum Mode { ABSENT = -1, NEUTRAL = 0, ACTIVE = 1 };
constexpr uint32_t kIds[4] = {X1, X6, X7, X8};

// ---------------------------------------------------------------- 模型与参数
void build_model(Model& m) {
    r3::build_base_model(m);
    m.add_chain(5, 0.1f);  // 链 3：单链顺序管线（默认 SINGLE_CHAIN_ONLY）、外部父
    m.chains[0].first_pass_priority = 1;
    m.chains[1].first_pass_priority = 0;
    m.chains[2].first_pass_priority = 1;
    m.chains[3].first_pass_priority = 0;
    m.finalize();
}
// 核心热参数（HP）变体：0 = 基线；1、2 = 两组不同的热改动
void core_hp(Model& m, int v) {
    if (v == 0) return;
    if (v == 1) {
        r3::tweak_hot(m);
        m.chains[3].gravity = 0.007f;
        m.nodes[3][2].weight = 1.4f;
    } else {
        m.chains[0].gravity = 0.003f;
        m.chains[1].stiffness = 0.04f;
        m.chains[2].air_resistance = 0.02f;
        m.chains[3].stiffness = 0.03f;
        m.chains[3].wind_coeff = 0.3f;
        m.nodes[2][1].weight = 1.2f;
        m.nodes[0][0].hinge_max[0] = 2.0f;
        m.prim[0][0].radius = 0.055f;
    }
    m.finalize();
}

Params p_x1(Mode md, int v, bool alt) {
    if (md == NEUTRAL)
        return alt ? x1_block({}, {}, {}) : x1_block(fill_n(kTc, 1.0f), fill_n(kTc, 1.0f), fill_n(kTc, 1.0f));
    std::vector<float> k(kTc), d(kTc), g(kTc);
    const float fv = static_cast<float>(v);
    for (uint32_t j = 0; j < kTc; ++j) {
        const float fj = static_cast<float>(j);
        k[j] = 0.5f + 0.09f * fj + 0.15f * fv;
        d[j] = 0.6f + 0.05f * static_cast<float>(j % 4) + 0.1f * fv;
        g[j] = 0.8f + 0.1f * static_cast<float>(j % 3) + 0.2f * fv;
    }
    return x1_block(k, d, g);
}
Params p_x6(Mode md, int v, bool alt) {
    if (md == NEUTRAL) return alt ? x6_block(std::vector<X6Chain>(kMc), {}) : x6_block(std::vector<X6Chain>(kMc), std::vector<X6Att>(kTc));
    static const float dirs[4][3] = {{0.6f, -0.8f, 0.0f}, {0.0f, -0.6f, 0.8f}, {0.8f, -0.6f, 0.0f}, {-0.6f, -0.8f, 0.0f}};
    const float fv = static_cast<float>(v);
    std::vector<X6Chain> ch(kMc);
    for (uint32_t c = 0; c < kMc; ++c) {
        const uint32_t di = (c + static_cast<uint32_t>(v)) % 4u;
        for (int a = 0; a < 3; ++a) ch[c].dir[a] = dirs[di][a];
        ch[c].mag = 1.0f + 0.25f * static_cast<float>(c) + 0.1f * fv;
    }
    std::vector<X6Att> at(kTc);
    for (uint32_t j = 0; j < kTc; ++j) {
        at[j].c[0] = 0.01f * static_cast<float>(j);
        at[j].c[1] = -0.05f;
        at[j].radius = 0.12f + 0.01f * static_cast<float>(j);
        at[j].minf = 0.4f + 0.05f * fv;
    }
    return x6_block(ch, at);
}
Params p_x7(Mode md, int v, bool alt) {
    if (md == NEUTRAL) return alt ? x7_params({}) : x7_params(std::vector<Cone>(kTc));
    const float fv = static_cast<float>(v);
    std::vector<Cone> c(kTc);
    for (uint32_t j = 0; j < kTc; ++j) {
        if (j % 3u == 2u) continue;  // 该节点保持禁用（a0 = a1 = -1）
        c[j].c0 = 0.02f * fv;
        c[j].c1 = -0.03f * fv;
        c[j].a0 = 0.25f + 0.02f * static_cast<float>(j);
        c[j].a1 = 0.2f + 0.03f * static_cast<float>(j % 4);
        c[j].beta = (j % 2u == 0u) ? 0.0f : 0.15f + 0.05f * fv;
    }
    return x7_params(c);
}
Params p_x8(Mode md, int v, bool alt, float kmax = 1.0f, float kmin = 1.0f) {
    if (md == NEUTRAL) return alt ? x8_params({}) : x8_params(std::vector<Elas>(kTc));
    const float fv = static_cast<float>(v);
    std::vector<Elas> e(kTc);
    for (uint32_t j = 0; j < kTc; ++j) {
        e[j].rmax = (1.1f + 0.05f * static_cast<float>(j % 3)) * kmax;
        e[j].rmin = (0.9f - 0.04f * static_cast<float>(j % 2)) * kmin;
        e[j].k = (j % 4u == 3u) ? 0.0f : 0.1f + 0.05f * fv;
    }
    return x8_params(e);
}
Params p_of(uint32_t id, Mode md, int v, bool alt) {
    switch (id) {
        case X1: return p_x1(md, v, alt);
        case X6: return p_x6(md, v, alt);
        case X7: return p_x7(md, v, alt);
        default: return p_x8(md, v, alt);
    }
}

struct Cfg {
    Mode m[4] = {ACTIVE, ACTIVE, ACTIVE, ACTIVE};
    int v = 0;        // 参数时间表版本（扩展热字段与核心 HP 同步）
    bool rev = false; // extensions[] 逆序
    bool alt = false; // 中性的另一种编码（计数 0）
    std::vector<std::pair<uint32_t, Params>> extra;
};
Cfg cfg_with(Mode a, Mode b, Mode c, Mode d) {
    Cfg x;
    x.m[0] = a;
    x.m[1] = b;
    x.m[2] = c;
    x.m[3] = d;
    return x;
}
Setup make(const Cfg& c) {
    Setup s;
    build_model(s.m);
    core_hp(s.m, c.v);
    for (uint32_t q = 0; q < 4; ++q) {
        const uint32_t k = c.rev ? 3u - q : q;
        if (c.m[k] != ABSENT) s.add_ext(kIds[k], p_of(kIds[k], c.m[k], c.v, c.alt));
    }
    for (const auto& e : c.extra) s.add_ext(e.first, e.second);
    return s;
}
Cfg at_v(Cfg c, int v) {
    c.v = v;
    return c;
}
void set_param(Setup& s, uint32_t id, const Params& p) {
    for (size_t i = 0; i < s.ids.size(); ++i)
        if (s.ids[i] == id) s.pr[i] = p;
}
Params fx_k1(uint32_t mask, float G, float F, float K) {
    Params p;
    p.w = {20u, mask, fb(G), fb(F), fb(K)};
    return p;
}
Params fx_k3(uint32_t mode, float smax, float smin) {
    Params p;
    p.w = {16u, mode, fb(smax), fb(smin)};
    return p;
}

// ---------------------------------------------------------------- 帧与场景
void add_forces(Frame& f, const Model& m, int seed) {
    for (size_t c = 0; c < m.chains.size(); ++c) {
        f.forces[c].clear();
        for (uint32_t n = 1; n < m.chains[c].node_count; ++n) {
            const int a = seed * 3 + static_cast<int>(c) * 5 + static_cast<int>(n);
            const int b = seed + 2 * static_cast<int>(n);
            const int d = seed + static_cast<int>(c);
            f.forces[c].push_back(MiyuraVec3{0.02f * static_cast<float>(a % 7 - 3), 0.02f * static_cast<float>(b % 5 - 2),
                                             0.015f * static_cast<float>(d % 3 - 1)});
        }
    }
    f.finalize();
}

struct Rec {
    std::vector<Bytes> out, snap, base;
    std::vector<int> st;
    std::vector<uint32_t> subs;
    std::vector<MiyuraDigestSet> dg;
    Rec() : out(61), snap(61), base(61), st(61, 0), subs(61, 0), dg(61) {}
};

void prelude(MiyuraInstance* inst, const Model& m) { warm(inst, m, 2); }

// 第 i 帧（1..60）：重置、暂停、零步长、延迟/立即预热、策略 2 多子步、可选热更新
MiyuraStatus do_frame(MiyuraInstance* inst, Setup& S, Setup* upd, int i, bool batch, Bytes* out, uint32_t* subs) {
    const Model& m = S.m;
    if (i == 15) CHECK_EQ(miyura_set_deferred_warmup(inst, 2), MIYURA_OK);
    if (i == 25) warm(inst, m, 1);
    if (upd && i == 35) CHECK_EQ(miyura_update_params(inst, upd->config(), nullptr), MIYURA_OK);
    float dt = 1.0f;
    bool pause = false;
    uint8_t rs[kMc] = {0, 0, 0, 0};
    if (i % 11 == 0) rs[i % 4] = 1;
    if (i % 13 == 0) pause = true;
    if (i % 7 == 0 && !pause) dt = 0.0f;
    if (i % 19 == 0) dt = 0.5f;
    if (i == 38 || i == 52) {  // 零步长重置帧
        dt = 0.0f;
        pause = false;
        for (uint8_t& r : rs) r = 1;
    }
    float delta = -1.0f;
    if (i == 30) delta = 2.5f / 64.0f;
    if (i == 31) delta = 5.0f / 64.0f;
    if (i == 41) delta = 9.5f / 64.0f;
    if (i == 46) {
        delta = 3.0f / 64.0f;
        pause = true;
    }
    if (i == 54) {
        delta = 1.0f / 64.0f;
        rs[2] = 1;
    }
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraStatus st;
    if (delta >= 0.0f) {
        Frame f = r3::mkframe(m, 0);
        add_forces(f, m, i);
        for (size_t c = 0; c < kMc; ++c) f.ctl[c].reset_mode = rs[c];
        MiyuraTimeAdvanceInput a = r3::adv_of(f);
        a.pause = pause ? 1 : 0;
        uint32_t n = 0;
        st = miyura_advance_time(inst, delta, &a, &o.out, &n);
        *subs = n;
    } else {
        Frame f = r3::mkframe(m, completed(inst) + 1, dt);
        f.in.pause = pause ? 1 : 0;
        for (size_t c = 0; c < kMc; ++c) f.ctl[c].reset_mode = rs[c];
        add_forces(f, m, i);
        if (batch) {
            MiyuraInstance* arr[1] = {inst};
            uint32_t bad = 0;
            st = miyura_step_batch(arr, &f.in, &o.out, 1, &bad);
        } else {
            st = miyura_step(inst, &f.in, &o.out);
        }
        *subs = 0;
    }
    *out = o.bytes();
    return st;
}

void run_range(MiyuraInstance* inst, Setup& S, Setup* upd, int from, int to, bool obs, bool batch, Rec* rec) {
    for (int i = from; i <= to; ++i) {
        const size_t k = static_cast<size_t>(i);
        rec->st[k] = static_cast<int>(do_frame(inst, S, upd, i, batch, &rec->out[k], &rec->subs[k]));
        CHECK_EQ(rec->st[k], static_cast<int>(MIYURA_OK));
        rec->base[k] = x78::base_area(inst);
        if (obs) {
            rec->snap[k] = r3::save(inst);
            rec->dg[k] = r3::digests(inst);
        }
    }
}
Rec run_full(Setup& S, Setup* upd, bool obs, bool batch = false) {
    Rec r;
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return r;
    prelude(I.p, S.m);
    run_range(I.p, S, upd, 1, 60, obs, batch, &r);
    return r;
}

Bytes cat_out(const Rec& r) {
    Bytes b;
    for (int i = 1; i <= 60; ++i) b.insert(b.end(), r.out[static_cast<size_t>(i)].begin(), r.out[static_cast<size_t>(i)].end());
    return b;
}
// 比较 [lo, hi] 帧：输出、状态码、子步数；snaps 为真时再比较存档字节与五项摘要。返回首个不同的帧号（0 = 全同）
int first_diff(const Rec& a, const Rec& b, int lo, int hi, bool snaps, bool bases = false) {
    for (int i = lo; i <= hi; ++i) {
        const size_t k = static_cast<size_t>(i);
        if (a.out[k] != b.out[k] || a.st[k] != b.st[k] || a.subs[k] != b.subs[k]) return i;
        if (bases && a.base[k] != b.base[k]) return i;
        if (snaps) {
            if (a.snap[k] != b.snap[k]) return i;
            if (std::memcmp(&a.dg[k], &b.dg[k], sizeof a.dg[k]) != 0) return i;
        }
    }
    return 0;
}

}  // namespace

// ================================================================ 1(a)
TEST(r4a_1a_four_ext_active_permutation_independent_and_each_contributes) {
    const Cfg all = Cfg();
    Cfg rv;
    rv.rev = true;
    Setup sf = make(all), hf = make(at_v(all, 1)), sr = make(rv), hr = make(at_v(rv, 1));
    Rec a = run_full(sf, &hf, true), b = run_full(sr, &hr, true);
    CHECK_EQ(first_diff(a, b, 1, 60, true, true), 0);
    for (int i = 1; i <= 60; ++i) CHECK_EQ(a.st[static_cast<size_t>(i)], static_cast<int>(MIYURA_OK));
    // 非中性确实生效：整体与“无扩展”不同，且去掉任一扩展都与整体不同
    const Cfg none = cfg_with(ABSENT, ABSENT, ABSENT, ABSENT);
    Setup sn = make(none), hn = make(at_v(none, 1));
    Rec rn = run_full(sn, &hn, false);
    CHECK(cat_out(a) != cat_out(rn));
    for (int k = 0; k < 4; ++k) {
        Cfg d = all;
        d.m[k] = ABSENT;
        Setup sd = make(d), hd = make(at_v(d, 1));
        Rec rd = run_full(sd, &hd, false);
        CHECK(cat_out(a) != cat_out(rd));
    }
    // 重复运行逐位确定
    Setup sf2 = make(all), hf2 = make(at_v(all, 1));
    Rec c = run_full(sf2, &hf2, true);
    CHECK_EQ(first_diff(a, c, 1, 60, true, true), 0);
}

// ================================================================ 1(b)
TEST(r4a_1b_online_rewind_whole_offline_segmented_offline_bitwise_equal) {
    Setup S = make(Cfg());
    // 在线
    Rec on;
    {
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        prelude(I.p, S.m);
        run_range(I.p, S, nullptr, 1, 60, true, false, &on);
    }
    // 回溯：第 30 帧存档，继续到 60，再载入第 30 帧存档重跑 31..60
    {
        Rec a, b;
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        prelude(I.p, S.m);
        run_range(I.p, S, nullptr, 1, 30, true, false, &a);
        const Bytes s30 = r3::save(I.p);
        const MiyuraDigestSet d30 = r3::digests(I.p);
        run_range(I.p, S, nullptr, 31, 60, true, false, &a);
        CHECK_EQ(r3::load(I.p, s30), MIYURA_OK);
        CHECK(r3::save(I.p) == s30);
        const MiyuraDigestSet d30b = r3::digests(I.p);
        CHECK(std::memcmp(&d30, &d30b, sizeof d30) == 0);
        run_range(I.p, S, nullptr, 31, 60, true, false, &b);
        CHECK_EQ(first_diff(on, a, 1, 60, true, true), 0);
        CHECK_EQ(first_diff(a, b, 31, 60, true, true), 0);
        CHECK_EQ(first_diff(on, b, 31, 60, true, true), 0);
    }
    // 整段离线：新实例一次跑完（不观察、走批量入口），只比较末态与逐帧输出
    {
        Rec off;
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        prelude(I.p, S.m);
        run_range(I.p, S, nullptr, 1, 60, false, true, &off);
        CHECK_EQ(first_diff(on, off, 1, 60, false, true), 0);
        CHECK(r3::save(I.p) == on.snap[60]);
        const MiyuraDigestSet d = r3::digests(I.p);
        CHECK(std::memcmp(&d, &on.dg[60], sizeof d) == 0);
    }
    // 分段离线：A 跑 0..20 存档，另一新实例 B 载入后跑 21..60
    {
        Rec ra, rb;
        r3::Inst A(S.config()), B(S.config());
        CHECK(A.p != nullptr && B.p != nullptr);
        if (!A.p || !B.p) return;
        prelude(A.p, S.m);
        run_range(A.p, S, nullptr, 1, 20, true, false, &ra);
        const Bytes s20 = r3::save(A.p);
        CHECK_EQ(r3::load(B.p, s20), MIYURA_OK);
        CHECK(r3::save(B.p) == s20);
        run_range(B.p, S, nullptr, 21, 60, true, false, &rb);
        CHECK_EQ(first_diff(on, ra, 1, 20, true, true), 0);
        CHECK_EQ(first_diff(on, rb, 21, 60, true, true), 0);
        CHECK(r3::state_eq(B.p, B.p));
    }
}

// ================================================================ 1(c)
namespace {
// 规格单精度镜像（同 test_m5）：n 与 acc_next
void mirror(float acc, float delta, float rate, float h, uint32_t maxs, uint32_t* n_out, float* acc_out) {
    float cap = static_cast<float>(maxs) * h;
    float dref = delta * rate;
    float raw = acc + dref;
    float work = raw > cap ? cap : raw;
    float q = work / h;
    uint32_t n = static_cast<uint32_t>(q);
    if (n > maxs) n = maxs;
    float nh = static_cast<float>(n) * h;
    float nx = work - nh;
    if (nx < 0.0f) nx = 0.0f;
    if (nx >= h && n < maxs) {
        ++n;
        float t = nx - h;
        nx = t > 0.0f ? t : 0.0f;
    } else if (nx >= h && n == maxs) {
        nx = 0.0f;
    }
    *n_out = n;
    *acc_out = nx;
}
}  // namespace

TEST(r4a_1c_advance_time_policy2_equals_manual_substeps) {
    Setup S = make(Cfg());
    const Model& m = S.m;
    r3::Inst A(S.config()), B(S.config());
    CHECK(A.p != nullptr && B.p != nullptr);
    if (!A.p || !B.p) return;
    prelude(A.p, m);
    prelude(B.p, m);
    struct Ev {
        float dref;       // 参考帧数（delta_seconds = dref / 64，二的幂，精确）
        int reset_chain;  // -1 无
    };
    const Ev evs[] = {{2.0f, -1}, {3.0f, 1}, {1.5f, -1}, {0.5f, 2}, {0.0f, -1}, {6.0f, 2}, {0.0f, 0}, {1.0f, -1},
                      {2.5f, 3}, {0.25f, -1}, {0.75f, -1}, {4.0f, -1}, {0.0f, 3}, {3.0f, 0}};
    float acc = 0.0f;
    int seed = 100;
    bool any_diff_from_none = false;
    for (const Ev& e : evs) {
        ++seed;
        const float delta = e.dref / 64.0f;
        uint32_t n = 0;
        float acc_next = 0.0f;
        mirror(acc, delta, 64.0f, 1.0f, 4u, &n, &acc_next);
        acc = acc_next;
        const bool any_reset = e.reset_chain >= 0;
        // A：advance_time
        Output oa(total_nodes(m), total_terminals(m));
        oa.fill(0xAB);
        uint32_t subs = 0;
        {
            Frame f = r3::mkframe(m, 0);
            add_forces(f, m, seed);
            if (any_reset) f.ctl[static_cast<size_t>(e.reset_chain)].reset_mode = 1;
            MiyuraTimeAdvanceInput a = r3::adv_of(f);
            CHECK_EQ(miyura_advance_time(A.p, delta, &a, &oa.out, &subs), MIYURA_OK);
        }
        const uint32_t expect_subs = (n == 0 && any_reset) ? 1u : n;
        CHECK_EQ(subs, expect_subs);
        // B：手动子步（第 0 步保留重置；n == 0 且有重置时为零步长重置步）
        Output ob(total_nodes(m), total_terminals(m));
        ob.fill(0xAB);
        if (n == 0 && any_reset) {
            Frame f = r3::mkframe(m, completed(B.p) + 1, 0.0f);
            add_forces(f, m, seed);
            f.ctl[static_cast<size_t>(e.reset_chain)].reset_mode = 1;
            CHECK_EQ(miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        }
        for (uint32_t k = 0; k < n; ++k) {
            Frame f = r3::mkframe(m, completed(B.p) + 1, 1.0f);
            add_forces(f, m, seed);
            if (k == 0 && any_reset) f.ctl[static_cast<size_t>(e.reset_chain)].reset_mode = 1;
            CHECK_EQ(miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        }
        CHECK_EQ(completed(A.p), completed(B.p));
        CHECK(r3::read_out(A.p, m) == r3::read_out(B.p, m));  // 状态内最新子步输出逐位相同
        if (subs >= 1u && (acc_next == 0.0f || any_reset)) {  // 无插值余量时展示输出即最新子步输出
            CHECK(oa.bytes() == ob.bytes());
            if (oa.bytes() != Output(total_nodes(m), total_terminals(m)).bytes()) any_diff_from_none = true;
        }
    }
    CHECK(any_diff_from_none);
    CHECK(completed(A.p) > 10u);
    // 隐含状态（速度、扩展工作量）亦相同：此后两实例手动步进的输出逐位一致
    CHECK(step_n(A.p, m, 6) == step_n(B.p, m, 6));
}

// ================================================================ 2 调用序
namespace {
struct Tr {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Tr() : ev(65536), pool(1024) {
        t.events = ev.data();
        t.event_capacity = 65536;
        t.pool = pool.data();
        t.pool_capacity = 1024;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
};
}  // namespace

TEST(r4a_2_shared_point_call_order_k1_f1_k3_h1_and_unlisted_after_listed) {
    using namespace miyura::ext;
    Cfg c;
    c.extra.push_back({FX_REC, r3::blk4()});
    c.extra.push_back({FX_LIST, r3::blk4()});
    Setup S = make(c);
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    Tr tr;
    I.p->test_ext_trace = &tr.t;
    const Model& m = S.m;
    for (int fr = 1; fr <= 4; ++fr) {
        tr.clear();
        Frame f = r3::mkframe(m, completed(I.p) + 1, 1.0f);
        add_forces(f, m, fr);
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(tr.t.overflow, 0u);
        if (fr < 3) continue;  // 前两帧含初始姿态/首帧特例，取其后两帧
        for (uint32_t ch = 0; ch < kMc; ++ch) {
            long k1f = -1, k1l = -1, f1f = -1, f1l = -1, k3b = -1, k3bl = -1, h1 = -1, k3e = -1;
            for (uint32_t q = 0; q < tr.t.event_count; ++q) {
                const ExtTraceEvent& e = tr.ev[q];
                if (e.ext_id != FX_REC || e.chain != ch || (e.flags & 1u)) continue;
                const long ql = static_cast<long>(q);
                if (e.point == PT_K1) {
                    if (k1f < 0) k1f = ql;
                    k1l = ql;
                } else if (e.point == PT_F1) {
                    if (f1f < 0) f1f = ql;
                    f1l = ql;
                } else if (e.point == PT_K3 && e.aux == K3_PHASE_B) {
                    if (k3b < 0) k3b = ql;
                    k3bl = ql;
                } else if (e.point == PT_H1) {
                    if (h1 < 0) h1 = ql;
                } else if (e.point == PT_K3 && e.aux == K3_PHASE_E_LMIN) {
                    if (k3e < 0) k3e = ql;
                }
            }
            CHECK(k1f >= 0 && f1f >= 0 && k3b >= 0 && h1 >= 0 && k3e >= 0);
            CHECK(k1l < f1f);   // K1(X1) 先于 F1(X6)
            CHECK(f1l < k3b);   // F1(X6) 先于 K3 阶段 B(X8)
            CHECK(k3bl < h1);   // K3 阶段 B 先于 H1(X7)
            CHECK(h1 < k3e);    // 阶段 E 下限在 H1 之后
        }
        // 同一调用位置：已列项夹具（0x80000024）先于未列表夹具（0x80000021）
        std::map<std::array<uint32_t, 4>, std::pair<int, int>> cnt;
        for (uint32_t q = 0; q < tr.t.event_count; ++q) {
            const ExtTraceEvent& e = tr.ev[q];
            if (e.ext_id != FX_REC && e.ext_id != FX_LIST) continue;
            auto& pr = cnt[{e.point, e.chain, e.node, e.aux}];
            if (e.ext_id == FX_LIST) {
                ++pr.first;
            } else {
                ++pr.second;
                CHECK(pr.second <= pr.first);
            }
        }
        CHECK(!cnt.empty());
        for (const auto& kv : cnt) CHECK_EQ(kv.second.first, kv.second.second);
    }
}

TEST(r4a_2b_unlisted_fixture_runs_after_listed_x1_x6_x8_observed_by_rewrites) {
    const Cfg all;
    // K1：改写夹具（未列表）在 X1 之后覆盖 G/F/K → 与“无 X1 + 同夹具”逐位相同
    {
        Cfg trial = all, ref = all;
        ref.m[0] = ABSENT;
        const Params fx = fx_k1(7u, 0.7f, 0.9f, 1.3f);
        trial.extra.push_back({FX_K1, fx});
        ref.extra.push_back({FX_K1, fx});
        Setup st = make(trial), sr = make(ref), nofx = make(all);
        Rec a = run_full(st, nullptr, false), b = run_full(sr, nullptr, false), n = run_full(nofx, nullptr, false);
        CHECK_EQ(first_diff(a, b, 1, 60, false, true), 0);
        CHECK(cat_out(a) != cat_out(n));
    }
    // F1：改写夹具把 f 置零，覆盖 X6 → 与“无 X6 + 同夹具”逐位相同
    {
        Cfg trial = all, ref = all;
        ref.m[1] = ABSENT;
        trial.extra.push_back({FX_F1, r3::blk4()});
        ref.extra.push_back({FX_F1, r3::blk4()});
        Setup st = make(trial), sr = make(ref), nofx = make(all);
        Rec a = run_full(st, nullptr, false), b = run_full(sr, nullptr, false), n = run_full(nofx, nullptr, false);
        CHECK_EQ(first_diff(a, b, 1, 60, false, true), 0);
        CHECK(cat_out(a) != cat_out(n));
    }
    // K3：夹具对 X8 写入的 L_max/L_min 按二的幂缩放。X8 取 (2·rmax, 0.5·rmin) + 夹具 (×0.5, ×2) 与 X8 原值逐位相同
    {
        Cfg ref = all;
        Cfg trial = all;
        trial.extra.push_back({FX_K3, fx_k3(3u, 0.5f, 2.0f)});
        Setup sr = make(ref), st = make(trial);
        set_param(st, X8, p_x8(ACTIVE, 0, false, 2.0f, 0.5f));
        Setup wrong = make(ref);
        set_param(wrong, X8, p_x8(ACTIVE, 0, false, 2.0f, 0.5f));  // 无夹具时数值不同，证明夹具确在 X8 之后生效
        Rec a = run_full(st, nullptr, false), b = run_full(sr, nullptr, false), w = run_full(wrong, nullptr, false);
        CHECK_EQ(first_diff(a, b, 1, 60, false, true), 0);
        CHECK(cat_out(a) != cat_out(w));
    }
}

// ================================================================ 3 两两组合中性
TEST(r4a_3_pairwise_neutral_plus_active_equals_active_alone) {
    int combos = 0;
    for (int a = 0; a < 4; ++a) {
        for (int b = 0; b < 4; ++b) {
            if (a == b) continue;
            Cfg trial = cfg_with(ABSENT, ABSENT, ABSENT, ABSENT), ref = trial;
            trial.m[a] = NEUTRAL;
            trial.m[b] = ACTIVE;
            ref.m[b] = ACTIVE;
            trial.alt = ((a + b) % 2) == 1;  // 两种中性编码轮流覆盖（满计数 / 计数 0）
            Setup st = make(trial), ht = make(at_v(trial, 1)), sr = make(ref), hr = make(at_v(ref, 1));
            Rec x = run_full(st, &ht, true), y = run_full(sr, &hr, true);
            CHECK_EQ(first_diff(x, y, 1, 60, false, true), 0);
            ++combos;
        }
    }
    CHECK_EQ(combos, 12);
    // 三项中性 + 一项非中性（四项全集中任取一项）
    for (int b = 0; b < 4; ++b) {
        Cfg trial = cfg_with(NEUTRAL, NEUTRAL, NEUTRAL, NEUTRAL), ref = cfg_with(ABSENT, ABSENT, ABSENT, ABSENT);
        trial.m[b] = ACTIVE;
        ref.m[b] = ACTIVE;
        Setup st = make(trial), ht = make(at_v(trial, 1)), sr = make(ref), hr = make(at_v(ref, 1));
        Rec x = run_full(st, &ht, true), y = run_full(sr, &hr, true);
        CHECK_EQ(first_diff(x, y, 1, 60, false, true), 0);
    }
}

// ================================================================ 4 四扩展全中性
TEST(r4a_4_all_neutral_equals_no_extension_60_frames) {
    const Cfg none = cfg_with(ABSENT, ABSENT, ABSENT, ABSENT);
    Setup sn = make(none), hn = make(at_v(none, 1));
    Rec ref = run_full(sn, &hn, true);
    for (int alt = 0; alt < 2; ++alt) {
        Cfg c = cfg_with(NEUTRAL, NEUTRAL, NEUTRAL, NEUTRAL);
        c.alt = alt == 1;
        Setup s = make(c), h = make(at_v(c, 1));
        Rec r = run_full(s, &h, true);
        CHECK_EQ(first_diff(ref, r, 1, 60, false, true), 0);
        Cfg cr = c;
        cr.rev = true;
        Setup s2 = make(cr), h2 = make(at_v(cr, 1));
        Rec r2 = run_full(s2, &h2, true);
        CHECK_EQ(first_diff(ref, r2, 1, 60, false, true), 0);
    }
}

// ================================================================ 5 热更新联合
TEST(r4a_5_joint_hot_update_matches_recreate_and_load_and_rejects_topology) {
    const Cfg all;
    Setup S0 = make(all), S1 = make(at_v(all, 1)), S2 = make(at_v(all, 2));
    r3::Inst A(S0.config());
    CHECK(A.p != nullptr);
    if (!A.p) return;
    prelude(A.p, S0.m);
    Rec ra;
    Bytes snap20, snap40;
    uint64_t c20 = 0, c40 = 0;
    run_range(A.p, S0, nullptr, 1, 20, true, false, &ra);
    snap20 = r3::save(A.p);
    c20 = completed(A.p);
    const MiyuraDigestSet dg_before = r3::digests(A.p);
    CHECK_EQ(miyura_update_params(A.p, S1.config(), nullptr), MIYURA_OK);
    {  // 热更新只改参数摘要，不动拓扑摘要与状态
        const MiyuraDigestSet d = r3::digests(A.p);
        CHECK(r3::digest_eq(dg_before.topology_digest, d.topology_digest));
        CHECK(r3::digest_eq(dg_before.config_topology_digest, d.config_topology_digest));
        CHECK(!r3::digest_eq(dg_before.config_ext_digest, d.config_ext_digest));
        CHECK(!r3::digest_eq(dg_before.params_digest, d.params_digest));
    }
    run_range(A.p, S1, nullptr, 21, 40, true, false, &ra);
    snap40 = r3::save(A.p);
    c40 = completed(A.p);
    CHECK_EQ(miyura_update_params(A.p, S2.config(), nullptr), MIYURA_OK);
    run_range(A.p, S2, nullptr, 41, 60, true, false, &ra);
    // 参考一：以 S1 新建、载入热更新前（第 20 帧）快照，跑 21..40
    {
        Rec rb;
        r3::Inst B(S1.config());
        CHECK(B.p != nullptr);
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap20), MIYURA_OK);
        CHECK_EQ(completed(B.p), c20);
        run_range(B.p, S1, nullptr, 21, 40, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, 21, 40, false, true), 0);
        // 参考二（接续）：同一参考实例再热更新到 S2 → 41..60 与 A 一致
        CHECK_EQ(miyura_update_params(B.p, S2.config(), nullptr), MIYURA_OK);
        run_range(B.p, S2, nullptr, 41, 60, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, 41, 60, false, true), 0);
    }
    // 参考三：以 S2 新建、载入第 40 帧快照，跑 41..60
    {
        Rec rc;
        r3::Inst C(S2.config());
        CHECK(C.p != nullptr);
        if (!C.p) return;
        CHECK_EQ(r3::load(C.p, snap40), MIYURA_OK);
        CHECK_EQ(completed(C.p), c40);
        run_range(C.p, S2, nullptr, 41, 60, false, false, &rc);
        CHECK_EQ(first_diff(ra, rc, 41, 60, false, true), 0);
    }
    // 热更新确有影响：同一第 20 帧快照在不更新参数的实例上续跑，21..40 输出必然不同
    {
        Rec rd;
        r3::Inst D(S0.config());
        CHECK(D.p != nullptr);
        if (!D.p) return;
        CHECK_EQ(r3::load(D.p, snap20), MIYURA_OK);
        run_range(D.p, S0, nullptr, 21, 40, false, false, &rd);
        CHECK(first_diff(ra, rd, 21, 40, false, true) != 0);
    }

    // 拓扑字段改动被 ⑨(j) 拒收且实例不变；热字段非法被拒且实例不变
    auto fp = [&](MiyuraInstance* p, const Model& m) { return r3::fingerprint(p, m); };
    const r3::Fingerprint before = fp(A.p, S2.m);
    auto reject = [&](Setup bad, uint32_t id, bool topo) {
        MiyuraErrorDetail d = r3::sentinel_detail();
        const MiyuraStatus st = miyura_update_params(A.p, bad.config(), &d);
        CHECK(st != MIYURA_OK);
        CHECK_EQ(d.status, st);
        int32_t item = -1;  // item_index = 该扩展在 extensions[] 内的下标
        for (size_t q = 0; q < bad.ids.size(); ++q)
            if (bad.ids[q] == id) item = static_cast<int32_t>(q);
        CHECK_EQ(d.item_index, item);
        if (topo) {
            CHECK_EQ(d.stage, 9u);
            CHECK_EQ(d.substage, 10u);
            CHECK_EQ(d.field_code, (id << 16) | 0x7FFFu);
        } else {
            CHECK_EQ(d.stage, 9u);
            CHECK_EQ(d.substage, 8u);
            CHECK_EQ(d.field_code >> 16, id);
        }
        CHECK(r3::fp_equal(fp(A.p, S2.m), before));
    };
    {
        Setup b = S2;  // X1：数组计数（拓扑）
        set_param(b, X1, x1_block({}, fill_n(kTc, 1.0f), fill_n(kTc, 1.0f)));
        reject(b, X1, true);
        b = S2;  // X6：attenuation_count
        set_param(b, X6, x6_block(std::vector<X6Chain>(kMc), {}));
        reject(b, X6, true);
        b = S2;  // X7：cone_count
        set_param(b, X7, x7_params({}));
        reject(b, X7, true);
        b = S2;  // X8：elasticity_count
        set_param(b, X8, x8_params({}));
        reject(b, X8, true);
        // 热字段非法（X6 radius = +0.0f；X8 rmax < 1）：定位到各自扩展的 ⑨(h)
        b = S2;
        {
            std::vector<X6Att> at(kTc);
            for (auto& a : at) a.radius = 0.0f;
            set_param(b, X6, x6_block(std::vector<X6Chain>(kMc), at));
        }
        reject(b, X6, false);
        b = S2;
        set_param(b, X8, p_x8(ACTIVE, 2, false, 0.5f, 1.0f));
        reject(b, X8, false);
    }
    // 被拒之后实例仍可继续运行并与“从未被拒”的参考一致
    {
        r3::Inst R(S2.config());
        CHECK(R.p != nullptr);
        if (!R.p) return;
        CHECK_EQ(r3::load(R.p, r3::save(A.p)), MIYURA_OK);
        Bytes xa = step_n(A.p, S2.m, 3), xr = step_n(R.p, S2.m, 3);
        CHECK(xa == xr);
    }
}

// ================================================================ 6 零堆分配
TEST(r4a_6_zero_heap_allocation_four_extensions) {
    const Cfg all;
    Setup S = make(all), H = make(at_v(all, 1));
    Setup topo_bad = S;  // 拓扑改动（失败路径）
    set_param(topo_bad, X7, x7_params({}));
    Setup dom_bad = S;   // 热字段非法（失败路径）
    set_param(dom_bad, X8, p_x8(ACTIVE, 0, false, 0.5f, 1.0f));
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    const Model& m = S.m;
    const MiyuraInstanceConfig* hc = H.config();
    const MiyuraInstanceConfig* tc = topo_bad.config();
    const MiyuraInstanceConfig* dc = dom_bad.config();
    std::vector<Frame> frames;
    for (uint64_t i = 1; i <= 24; ++i) {
        Frame f = r3::mkframe(m, i, 1.0f);
        add_forces(f, m, static_cast<int>(i));
        frames.push_back(std::move(f));  // 移动保留向量缓冲区，in 内指针仍有效（拷贝会悬垂）
    }
    Frame wf = r3::mkframe(m, 0);
    add_forces(wf, m, 3);
    MiyuraWarmupInput wi = warm_of(wf);
    Frame af = r3::mkframe(m, 0);
    add_forces(af, m, 5);
    MiyuraTimeAdvanceInput ai = r3::adv_of(af);
    Frame bad = r3::nanframe(m, 1);
    Output o(total_nodes(m), total_terminals(m));
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
    Bytes buf(n), garbage(n, 0x5A), corrupt;
    {
        r3::Inst T(S.config());
        corrupt = r3::save(T.p);
        corrupt[corrupt.size() - 1] ^= 0xFFu;  // 负载末字节篡改 → 校验和失败
    }
    MiyuraErrorDetail det = r3::sentinel_detail();
    MiyuraDigestSet dg;
    std::memset(&dg, 0, sizeof dg);
    dg.struct_size = sizeof dg;
    uint32_t subs = 0;
    uint32_t bad_idx = 0;
    {
        AllocScope sc;
        CHECK_EQ(miyura_warmup(I.p, &wi, 2, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_set_deferred_warmup(I.p, 1), MIYURA_OK);
        for (size_t i = 0; i < 8; ++i) {
            frames[i].in.frame_index = completed(I.p) + 1;
            CHECK_EQ(miyura_step(I.p, &frames[i].in, &o.out), MIYURA_OK);
        }
        CHECK_EQ(miyura_advance_time(I.p, 2.5f / 64.0f, &ai, &o.out, &subs), MIYURA_OK);
        CHECK_EQ(miyura_update_params(I.p, hc, nullptr), MIYURA_OK);
        for (size_t i = 8; i < 12; ++i) {
            frames[i].in.frame_index = completed(I.p) + 1;
            MiyuraInstance* arr[1] = {I.p};
            CHECK_EQ(miyura_step_batch(arr, &frames[i].in, &o.out, 1, &bad_idx), MIYURA_OK);
        }
        CHECK_EQ(miyura_query_digests(I.p, &dg), MIYURA_OK);
        CHECK_EQ(miyura_save_state(I.p, buf.data(), n), MIYURA_OK);
        // 失败与回滚路径
        bad.in.frame_index = completed(I.p) + 1;
        CHECK(miyura_step(I.p, &bad.in, &o.out) != MIYURA_OK);
        CHECK(miyura_advance_time(I.p, -1.0f, &ai, &o.out, &subs) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, tc, &det) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, dc, &det) != MIYURA_OK);
        CHECK(miyura_load_state(I.p, corrupt.data(), n) != MIYURA_OK);
        CHECK(miyura_load_state(I.p, garbage.data(), n) != MIYURA_OK);
        CHECK(miyura_save_state(I.p, buf.data(), n - 1u) != MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_query_digests(I.p, &dg), MIYURA_OK);
        CHECK_EQ(miyura_read_output(I.p, &o.out), MIYURA_OK);
        CHECK_EQ(sc.count(), 0u);
    }
}

TFW_MAIN()
