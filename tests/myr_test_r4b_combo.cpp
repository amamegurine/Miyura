// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 跨扩展联合测试：（X1、X6、X7、X8）与 （X10、X2、X3、X9）共八个扩展联用。
// 依据：规格（P2 表序 X10 -> X2 -> X3 的整体先后、同点与 extensions[] 排列无关）、（P2/P3 骨长修复仍按
// s_x·L_i 且只作用于触及节点）、（中性等价与组合矩阵）、设计约定（四种回放方式逐位一致）。
// 模型：{4,3,3,4} 四链（T = 10 个非根节点，M = 4）全部进入分阶段群组管线（X3 的 E = T 要求全实例处于群组）；
// 链 2 依附链 0 的节点 2；八扩展全部取非中性参数；X10 每帧块随帧号变化。
// 联合场景中的“表序”只能由效果核验（真实扩展不写调用记录），故另设一个可手算的两链场景（r4b_1）。
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "r4_alloc.h"
#include "myr_r4_common.h"
#include "myr_x103_common.h"

using namespace r4;
using miyura::V3;
using x103::Blocks;
using x103::Tg;
using x78::Cone;
using x78::Elas;
using x78::FrameSpec;
using x78::x7_params;
using x78::x8_params;

namespace {

constexpr uint32_t X1 = 1u, X2 = 2u, X3 = 3u, X6 = 6u, X7 = 7u, X8 = 8u, X9 = 9u, X10 = 10u;
constexpr uint32_t kMc = 4, kTc = 10;
constexpr uint32_t kIds[8] = {X1, X6, X7, X8, X10, X2, X3, X9};
constexpr uint32_t kNodes[4] = {4, 3, 3, 4};
constexpr float kRootX[4] = {0.0f, 0.08f, 0.0f, -0.08f};

enum Mode { ABSENT = -1, NEUTRAL = 0, ACTIVE = 1 };

// ---------------------------------------------------------------- 参数块（四扩展）
Params p_x10_raw(uint32_t max_targets, float gws, float mpd) { return x103::x10_params(max_targets, gws, mpd); }

struct Lk {
    uint32_t a = 0, b = 1, fd = 1, pc = 1;
    float k = 0.5f, rho = 3.0f;
    std::vector<float> d0;
};
Params x2_params(uint32_t iters, const std::vector<Lk>& links) {
    std::vector<float> rest;
    uint32_t sum = 0;
    for (const Lk& l : links) {
        for (uint32_t m = 0; m < l.pc; ++m) rest.push_back(l.d0[m]);
        sum += l.pc;
    }
    Params p;
    p.w = {static_cast<uint32_t>(16 + 32 * links.size() + 4 * rest.size()), iters, static_cast<uint32_t>(links.size()), sum};
    for (const Lk& l : links) {
        p.w.push_back(l.a);
        p.w.push_back(l.b);
        p.w.push_back(l.fd);
        p.w.push_back(l.pc);
        p.w.push_back(fb(l.k));
        p.w.push_back(fb(l.rho));
        p.w.push_back(0u);
        p.w.push_back(0u);
    }
    for (float f : rest) p.w.push_back(fb(f));
    return p;
}

struct Pl {
    uint32_t chain = 0, first = 1, count = 1, flags = 0;
    float nx = 0.0f, ny = 0.0f, nz = 1.0f, off = 0.0f;
};
Params x3_params(const std::vector<V3>& centers, const std::vector<float>& radii, const std::vector<Pl>& planes) {
    Params p;
    const uint32_t e = static_cast<uint32_t>(centers.size());
    const uint32_t k = static_cast<uint32_t>(planes.size());
    p.w = {16u + 16u * e + 32u * k, e, k, 0u};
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

struct X9C {
    uint32_t gm = 0, cm = 0, fd = 1, flags = 0;
    float rs = 1.0f;
};
Params x9_params(const std::vector<X9C>& v, uint32_t iters, float k) {
    Params p;
    p.w = {static_cast<uint32_t>(16 + 20 * v.size()), static_cast<uint32_t>(v.size()), iters, fb(k)};
    for (const X9C& c : v) {
        p.w.push_back(c.gm);
        p.w.push_back(c.cm);
        p.w.push_back(c.fd);
        p.w.push_back(c.flags);
        p.w.push_back(fb(c.rs));
    }
    return p;
}

// ---------------------------------------------------------------- 模型（全部链进入群组管线）
void build_model(Model& m) {
    r3::build_base_model(m);
    m.add_chain(4, 0.1f);  // 链 3
    m.chains[3].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].first_pass_priority = 1;
    m.chains[1].first_pass_priority = 0;
    m.chains[2].first_pass_priority = 1;
    m.chains[3].first_pass_priority = 0;
    m.chains[1].local_root_offset = MiyuraVec3{kRootX[1], 0.0f, 0.0f};
    m.chains[3].local_root_offset = MiyuraVec3{kRootX[3], 0.0f, 0.0f};
    for (size_t c = 0; c < m.nodes.size(); ++c)
        for (auto& n : m.nodes[c]) n.collision_radius = 0.035f;
    m.finalize();
}
// 核心热参数变体：0 = 基线；1、2 = 两组热改动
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
        if (j % 3u == 2u) continue;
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
Params p_x10(Mode md, int v, bool alt) {
    if (md == NEUTRAL) return alt ? p_x10_raw(0, 1.0f, -1.0f) : p_x10_raw(16, 0.0f, -1.0f);
    static const float gws[3] = {1.0f, 0.85f, 0.7f};
    static const float mpd[3] = {-1.0f, 0.04f, 0.03f};
    return p_x10_raw(16, gws[v], mpd[v]);
}
Params p_x2(Mode md, int v, bool alt) {
    if (md == NEUTRAL) return alt ? x2_params(3, {}) : x2_params(1, {});
    const float fv = static_cast<float>(v);
    std::vector<Lk> L(4);
    L[0] = Lk{0, 1, 1, 2, 0.4f + 0.1f * fv, 3.0f - 0.2f * fv, {0.05f + 0.005f * fv, 0.05f}};
    L[1] = Lk{0, 3, 1, 3, 0.3f, 2.5f + 0.5f * fv, {0.05f, 0.06f, 0.07f + 0.01f * fv}};
    L[2] = Lk{1, 2, 1, 2, 0.5f, 4.0f, {0.04f, 0.04f + 0.005f * fv}};
    L[3] = Lk{1, 3, 1, 2, 0.2f + 0.05f * fv, 2.0f, {0.1f, 0.1f}};
    return x2_params(1u + static_cast<uint32_t>(v), L);
}
Params p_x3(Mode md, int v, bool alt) {
    if (md == NEUTRAL) {
        if (!alt) return x3_params({}, {}, {});
        return x3_params(std::vector<V3>(kTc, V3{0.1f, 0.0f, 0.0f}), std::vector<float>(kTc, 1.0e6f), {});  // 惰性包络
    }
    const float fv = static_cast<float>(v);
    std::vector<V3> c;
    std::vector<float> r;
    for (uint32_t ch = 0; ch < kMc; ++ch)
        for (uint32_t i = 1; i < kNodes[ch]; ++i) {
            c.push_back(V3{0.1f * static_cast<float>(i) + 0.003f * fv * static_cast<float>(i), 0.01f * fv, 0.0f});
            r.push_back(0.02f + 0.005f * fv);
        }
    std::vector<Pl> pl(2);
    pl[0] = Pl{0, 1, 3, 1, 0.0f, 0.0f, 1.0f, -0.004f - 0.001f * fv};
    pl[1] = Pl{3, 2, 2, 0, v == 2 ? 0.6f : 0.0f, 0.0f, v == 2 ? 0.8f : 1.0f, 0.0f};
    return x3_params(c, r, pl);
}
Params p_x9(Mode md, int v, bool alt) {
    if (md == NEUTRAL) {
        if (!alt) return x9_params({}, 1, 1.0f);
        return x9_params(std::vector<X9C>(kMc), 2, 0.5f);  // 掩码全 0：无候选链对
    }
    const float fv = static_cast<float>(v);
    std::vector<X9C> c(kMc);
    c[0] = X9C{1, 1, 1, 1, 1.0f};
    c[1] = X9C{1, 1, 1, 1, 1.0f + 0.1f * fv};
    c[2] = X9C{2, 2, 1, 0, 1.0f};
    c[3] = X9C{1, 1, 1, 0, 1.0f - 0.05f * fv};
    return x9_params(c, 1u + static_cast<uint32_t>(v), 1.0f - 0.15f * fv);
}
Params p_of(uint32_t id, Mode md, int v, bool alt) {
    switch (id) {
        case X1: return p_x1(md, v, alt);
        case X6: return p_x6(md, v, alt);
        case X7: return p_x7(md, v, alt);
        case X8: return p_x8(md, v, alt);
        case X10: return p_x10(md, v, alt);
        case X2: return p_x2(md, v, alt);
        case X3: return p_x3(md, v, alt);
        default: return p_x9(md, v, alt);
    }
}

struct Cfg {
    Mode m[8] = {ACTIVE, ACTIVE, ACTIVE, ACTIVE, ACTIVE, ACTIVE, ACTIVE, ACTIVE};  // 下标同 kIds
    int v = 0;
    bool alt = false;
    std::vector<int> perm;  // 创建顺序（kIds 下标）；空为正序
};
Cfg cfg_all() { return Cfg(); }
Cfg cfg_none() {
    Cfg c;
    for (Mode& m : c.m) m = ABSENT;
    return c;
}
Cfg at_v(Cfg c, int v) {
    c.v = v;
    return c;
}
Cfg with_perm(Cfg c, std::vector<int> p) {
    c.perm = std::move(p);
    return c;
}
Setup make(const Cfg& c) {
    Setup s;
    build_model(s.m);
    core_hp(s.m, c.v);
    for (int q = 0; q < 8; ++q) {
        const int k = c.perm.empty() ? q : c.perm[static_cast<size_t>(q)];
        if (c.m[k] != ABSENT) s.add_ext(kIds[k], p_of(kIds[k], c.m[k], c.v, c.alt));
    }
    return s;
}
void set_param(Setup& s, uint32_t id, const Params& p) {
    for (size_t i = 0; i < s.ids.size(); ++i)
        if (s.ids[i] == id) s.pr[i] = p;
}
// 是否给该实例送 X10 每帧块：已启用 X10 且 max_targets > 0（中性的另一种编码不送块）
bool sends_blocks(const Setup& s) {
    for (size_t i = 0; i < s.ids.size(); ++i)
        if (s.ids[i] == X10) return s.pr[i].w[1] > 0u;
    return false;
}

// ---------------------------------------------------------------- X10 每帧块（随帧号变化）
// 返回 false 表示本帧不送块（i % 6 == 0）；i % 9 == 0 送 K = 0 的块
bool x10_block(Blocks* b, int i) {
    if (i % 6 == 0) return false;
    std::vector<Tg> t;
    if (i % 9 != 0) {
        for (int q = 0; q < 3; ++q) {
            Tg g;
            g.chain = static_cast<uint32_t>((i + 2 * q) % 4);
            g.node = 1u + static_cast<uint32_t>((i / 2 + q) % static_cast<int>(kNodes[g.chain] - 1u));
            const float ybase = (g.chain == 2u) ? -0.2f : 0.0f;
            g.x = kRootX[g.chain] + 0.04f * static_cast<float>((i + q) % 5 - 2);
            g.y = ybase - 0.1f * static_cast<float>(g.node) + 0.02f * static_cast<float>((i + q) % 3 - 1);
            g.z = 0.03f * static_cast<float>(i % 4 - 1);
            g.w = 0.4f + 0.1f * static_cast<float>((i + q) % 4);
            g.cap = (q == 1) ? 0.03f : -1.0f;
            g.flags = static_cast<uint32_t>((i + q) & 1);
            bool dup = false;
            for (const Tg& o : t)
                if (o.chain == g.chain && o.node == g.node) dup = true;
            if (!dup) t.push_back(g);
        }
        std::sort(t.begin(), t.end(), [](const Tg& a, const Tg& c) { return a.chain != c.chain ? a.chain < c.chain : a.node < c.node; });
    }
    b->add(X10, x103::x10_words(t));
    return true;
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

// 第 i 帧（1..60）：重置、暂停、零步长、延迟/立即预热、策略 2 多子步、可选热更新；X10 块随帧变化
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
    if (i == 38 || i == 52) {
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
    Blocks blk;
    const bool has = sends_blocks(S) && x10_block(&blk, i);
    MiyuraStatus st;
    if (delta >= 0.0f) {
        Frame f = r3::mkframe(m, 0);
        add_forces(f, m, i);
        for (size_t c = 0; c < kMc; ++c) f.ctl[c].reset_mode = rs[c];
        MiyuraTimeAdvanceInput a = r3::adv_of(f);
        a.pause = pause ? 1 : 0;
        if (has) blk.attach(a);
        uint32_t n = 0;
        st = miyura_advance_time(inst, delta, &a, &o.out, &n);
        *subs = n;
    } else {
        Frame f = r3::mkframe(m, completed(inst) + 1, dt);
        f.in.pause = pause ? 1 : 0;
        for (size_t c = 0; c < kMc; ++c) f.ctl[c].reset_mode = rs[c];
        add_forces(f, m, i);
        if (has) blk.attach(f);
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
// 比较 [lo, hi] 帧：输出、状态码、子步数；bases 比较基础区；snaps 再比较存档字节与五项摘要。返回首个不同帧号（0 = 全同）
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

// ---------------------------------------------------------------- 手算场景用的小工具
V3 vpull(V3 p, V3 T, float w) {
    const V3 d{T.x - p.x, T.y - p.y, T.z - p.z};
    return V3{p.x + (w * d.x), p.y + (w * d.y), p.z + (w * d.z)};
}
// 单对投影（k、rho、d0）：就地更新 P、Q
void x2_pair(V3* P, V3* Q, float k, float rho, float d0) {
    const V3 d{Q->x - P->x, Q->y - P->y, Q->z - P->z};
    const float q = miyura::len2(d);
    if (!(q > 1.0e-6f)) return;
    const float L = miyura::sqrt_f32(q);
    const float e = L - d0;
    if (!(e > 0.0f)) return;
    const float cap = rho * d0;
    float w = e * k;
    if ((L - w) > cap) w = L - cap;
    if (!(w > 0.0f)) return;
    const float h = w * 0.5f;
    const float tau = h / L;
    const V3 c{tau * d.x, tau * d.y, tau * d.z};
    *P = V3{P->x + c.x, P->y + c.y, P->z + c.z};
    *Q = V3{Q->x - c.x, Q->y - c.y, Q->z - c.z};
}
V3 repair(V3 p, V3 pred, float sxL) { return miyura::limit(p, pred, sxL); }
float dist3(V3 a, V3 b) { return miyura::sqrt_f32(miyura::len2(miyura::sub(a, b))); }
bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }

}  // namespace

// ================================================================ 1 P2 表序（可手算的两链场景）
namespace {
struct P2Res {
    std::vector<float> p2[2], p3[2];
    Bytes snap, outs;
    bool ok = false;
};
// order：extensions[] 创建顺序，元素取 X10 / X2 / X3 / FA / FB（FA、FB 为 P2、P3 位置记录夹具）
constexpr uint32_t FA = 0x80000025u, FB = 0x80000026u;
V3 kC0{0.5f, 0.2f, 0.0f};  // X3 链 0 节点 1 的包络中心（半径 +0）
P2Res ord_run(const std::vector<uint32_t>& order) {
    P2Res r;
    Setup s;
    s.m = x103::grab_model({3, 3}, {2, 2}, 1.0f);
    bool has10 = false;
    for (uint32_t id : order) {
        if (id == X10) {
            s.add_ext(X10, p_x10_raw(4, 1.0f, -1.0f));
            has10 = true;
        } else if (id == X2) {
            Lk l;
            l.a = 0;
            l.b = 1;
            l.fd = 1;
            l.pc = 1;
            l.k = 0.5f;
            l.rho = 1000.0f;
            l.d0 = {0.1f};
            s.add_ext(X2, x2_params(1, {l}));
        } else if (id == X3) {
            // E = T = 4：链 0 节点 1 半径 +0 中心 kC0，其余 1.0e6f（惰性）
            s.add_ext(X3, x3_params({kC0, V3{1.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{2.0f, 0.0f, 0.0f}}, {0.0f, 1.0e6f, 1.0e6f, 1.0e6f}, {}));
        } else if (id == FA) {
            s.add_ext(FA, x103::rec_params(x103::PT_P2));
        } else if (id == FB) {
            s.add_ext(FB, x103::rec_params(x103::PT_P3));
        }
    }
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return r;
    x103::Trace tr;
    tr.attach(I.p);
    x103::prime_poses(I.p, s.m, {{V3{0.9f, 0.0f, 0.0f}, V3{1.8f, 0.0f, 0.0f}}, {V3{0.8f, 0.4f, 0.0f}, V3{1.6f, 0.8f, 0.0f}}});
    tr.clear();
    Blocks b;
    if (has10) b.add(X10, x103::x10_words({Tg{0, 1, 0.9f, 0.0f, 0.3f, 1.0f, -1.0f, 0}, Tg{1, 1, 0.8f, 0.4f, 0.2f, 0.5f, -1.0f, 0}}));
    Output o(total_nodes(s.m), 0);
    o.fill(0xAB);
    CHECK_EQ(x103::step_blk(I.p, s.m, FrameSpec{}, has10 ? &b : nullptr, &o), MIYURA_OK);
    bool ok = true;
    for (uint32_t c = 0; c < 2; ++c) {
        ok = tr.pos(x103::PT_P2, c, FA, &r.p2[c]) && ok;
        ok = tr.pos(x103::PT_P3, c, FB, &r.p3[c]) && ok;
    }
    r.snap = r3::save(I.p);
    r.outs = o.bytes();
    r.ok = ok;
    return r;
}
}  // namespace

TEST(r4b_1a_p2_order_x10_then_x2_then_x3_by_staged_oracle) {
    const P2Res c0 = ord_run({FA, FB});
    const P2Res a = ord_run({X10, FA, FB});
    const P2Res b = ord_run({X10, X2, FA, FB});
    const P2Res d = ord_run({X10, X2, X3, FA, FB});
    CHECK(c0.ok && a.ok && b.ok && d.ok);
    if (!(c0.ok && a.ok && b.ok && d.ok)) return;
    CHECK(c0.p2[0].size() == 6 && d.p2[0].size() == 6 && d.p2[1].size() == 6);
    if (c0.p2[0].size() != 6 || d.p2[0].size() != 6 || d.p2[1].size() != 6) return;
    const V3 root{0.0f, 0.0f, 0.0f};
    const V3 P0 = x103::v3at(c0.p2[0], 0), Q0 = x103::v3at(c0.p2[1], 0);
    const V3 P2n = x103::v3at(c0.p2[0], 1), Q2n = x103::v3at(c0.p2[1], 1);
    // X10 单独：（权重 1.0 与 0.5，无上限），触及节点按 s_x·L = 1 修复
    const V3 A1 = repair(vpull(P0, V3{0.9f, 0.0f, 0.3f}, 1.0f), root, 1.0f);
    const V3 B1 = repair(vpull(Q0, V3{0.8f, 0.4f, 0.2f}, 0.5f), root, 1.0f);
    CHECK(x103::same_v3(x103::v3at(a.p2[0], 0), A1));
    CHECK(x103::same_v3(x103::v3at(a.p2[1], 0), B1));
    CHECK(x103::same_v3(x103::v3at(a.p2[0], 1), P2n) && x103::same_v3(x103::v3at(a.p2[1], 1), Q2n));  // 未触及节点位模式不变
    // X10 + X2：X2 读到的是 X10 之后的位置（链 0 与链 1 的 X10 均已完成，整体先后）
    V3 xp = A1, xq = B1;
    x2_pair(&xp, &xq, 0.5f, 1000.0f, 0.1f);
    const V3 XP = repair(xp, root, 1.0f), XQ = repair(xq, root, 1.0f);
    CHECK(x103::same_v3(x103::v3at(b.p2[0], 0), XP));
    CHECK(x103::same_v3(x103::v3at(b.p2[1], 0), XQ));
    CHECK(!x103::same_v3(XP, A1) && !x103::same_v3(XQ, B1));  // X2 确有作用
    // 全部三个：X3（R = +0）最后把链 0 节点 1 收回包络中心；链 1 节点 1 保持 X2 结果（X2 读到的是收回之前的位置）
    CHECK(x103::same_v3(x103::v3at(d.p2[0], 0), kC0));
    CHECK(x103::same_v3(x103::v3at(d.p2[1], 0), XQ));
    CHECK(x103::same_v3(x103::v3at(d.p2[0], 1), P2n) && x103::same_v3(x103::v3at(d.p2[1], 1), Q2n));
    CHECK(!x103::same_v3(kC0, XP));
    // 反例对照：若 X3 先于 X2（颠倒表序），链 1 节点 1 将被拉向包络中心而非 X10 之后的位置
    V3 wp = kC0, wq = B1;
    x2_pair(&wp, &wq, 0.5f, 1000.0f, 0.1f);
    CHECK(!x103::same_v3(repair(wq, root, 1.0f), XQ));
    // 若 X2 先于 X10：X10 将覆盖 X2 对链 0 节点 1 的牵引
    V3 vp = P0, vq = Q0;
    x2_pair(&vp, &vq, 0.5f, 1000.0f, 0.1f);
    CHECK(!x103::same_v3(repair(vpull(vq, V3{0.8f, 0.4f, 0.2f}, 0.5f), root, 1.0f), XQ));
    // P3 位置记录无碰撞体：与 P2 末尾位模式相同
    CHECK(d.p3[0] == d.p2[0] && d.p3[1] == d.p2[1]);
}

TEST(r4b_1b_p2_extension_array_all_permutations_bitwise) {
    std::vector<uint32_t> base = {X10, X2, X3, FA, FB};
    std::sort(base.begin(), base.end());
    P2Res ref;
    bool have = false;
    int n = 0;
    do {
        const P2Res r = ord_run(base);
        CHECK(r.ok);
        if (!have) {
            ref = r;
            have = true;
            continue;
        }
        ++n;
        CHECK(r.snap == ref.snap);   // 快照（基础区 + 扩展区 + 元信息）逐字节一致
        CHECK(r.outs == ref.outs);   // 输出逐字节一致
        for (int c = 0; c < 2; ++c) CHECK(r.p2[c] == ref.p2[c] && r.p3[c] == ref.p3[c]);
    } while (std::next_permutation(base.begin(), base.end()));
    CHECK_EQ(n, 119);
}

// ================================================================ 2：P2/P3 修复只截断被触及节点
namespace {
struct StretchRes {
    std::vector<float> p2[2], p3[2];
    bool ok = false;
};
// 两链（N = 3）；X8 允许伸长至 2.0；外力把节点 1 推到 1.6、节点 2 推到 2.6（链 1 节点 2 另推向 +Y 以避开互撞）
// which: 0 = 对照（仅 X8），1 = X10，2 = X2，3 = X3，4 = X9
StretchRes stretch_run(int which) {
    StretchRes r;
    Setup s;
    s.m = x103::grab_model({3, 3}, {2, 2}, 1.0f);
    for (auto& cn : s.m.nodes)
        for (auto& n : cn) n.collision_radius = 0.03f;
    s.m.finalize();
    Elas e;
    e.rmax = 2.0f;
    s.add_ext(X8, x8_params(std::vector<Elas>(4, e)));
    bool has10 = false;
    if (which == 1) {
        s.add_ext(X10, p_x10_raw(4, 1.0f, -1.0f));
        has10 = true;
    } else if (which == 2) {
        Lk l;
        l.k = 0.5f;
        l.rho = 1000.0f;
        l.d0 = {0.01f};
        s.add_ext(X2, x2_params(1, {l}));
    } else if (which == 3) {
        s.add_ext(X3, x3_params({V3{1.2f, 0.0f, 0.1f}, V3{1.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{2.0f, 0.0f, 0.0f}},
                                {0.0f, 1.0e6f, 1.0e6f, 1.0e6f}, {}));
    } else if (which == 4) {
        s.add_ext(X9, x9_params({X9C{1, 1, 1, 0, 1.0f}, X9C{1, 1, 1, 0, 1.0f}}, 1, 1.0f));
    }
    s.add_ext(FA, x103::rec_params(x103::PT_P2));
    s.add_ext(FB, x103::rec_params(x103::PT_P3));
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return r;
    x103::Trace tr;
    tr.attach(I.p);
    x103::prime_poses(I.p, s.m, {{V3{1.0f, 0.0f, 0.0f}, V3{2.0f, 0.0f, 0.0f}}, {V3{1.0f, 0.05f, 0.0f}, V3{2.0f, 0.05f, 0.0f}}});
    tr.clear();
    FrameSpec fs;
    fs.force = {{MiyuraVec3{0.6f, 0.0f, 0.0f}, MiyuraVec3{0.6f, 0.0f, 0.0f}}, {MiyuraVec3{0.6f, 0.0f, 0.0f}, MiyuraVec3{0.6f, 1.0f, 0.0f}}};
    Blocks b;
    if (has10) b.add(X10, x103::x10_words({Tg{0, 1, 1.2f, 0.0f, 0.1f, 1.0f, -1.0f, 0}}));
    Output o(total_nodes(s.m), 0);
    CHECK_EQ(x103::step_blk(I.p, s.m, fs, has10 ? &b : nullptr, &o), MIYURA_OK);
    bool ok = true;
    for (uint32_t c = 0; c < 2; ++c) {
        ok = tr.pos(x103::PT_P2, c, FA, &r.p2[c]) && ok;
        ok = tr.pos(x103::PT_P3, c, FB, &r.p3[c]) && ok;
    }
    r.ok = ok;
    return r;
}
}  // namespace

TEST(r4b_2_x8_07_repair_only_touched_nodes_p2_and_p3) {
    const V3 root{0.0f, 0.0f, 0.0f};
    const StretchRes ctl = stretch_run(0);
    CHECK(ctl.ok);
    if (!ctl.ok) return;
    const V3 c0n1 = x103::v3at(ctl.p3[0], 0), c0n2 = x103::v3at(ctl.p3[0], 1);
    const V3 c1n1 = x103::v3at(ctl.p3[1], 0), c1n2 = x103::v3at(ctl.p3[1], 1);
    CHECK(ctl.p2[0] == ctl.p3[0] && ctl.p2[1] == ctl.p3[1]);
    // 前提：X8 使骨长超过 s_x·L = 1（节点 1 距根 1.6，节点 2 距节点 1 约 1.0；链 1 节点 2 与节点 1 相距 > 1.4）
    CHECK(dist3(c0n1, root) > 1.5f);
    CHECK(dist3(c1n2, c1n1) > 1.4f);
    // (a) X10：触及链 0 节点 1，按 1.0 修复；链 0 节点 2、链 1 两节点未触及，位模式与对照相同（伸长保留）
    {
        const StretchRes r = stretch_run(1);
        CHECK(r.ok);
        if (r.ok) {
            const V3 want = repair(vpull(c0n1, V3{1.2f, 0.0f, 0.1f}, 1.0f), root, 1.0f);
            CHECK(x103::same_v3(x103::v3at(r.p2[0], 0), want));
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 0), want));
            CHECK(near(dist3(x103::v3at(r.p3[0], 0), root), 1.0f, 2e-6f));
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 1), c0n2));
            CHECK(x103::same_v3(x103::v3at(r.p3[1], 0), c1n1) && x103::same_v3(x103::v3at(r.p3[1], 1), c1n2));
            CHECK(dist3(x103::v3at(r.p3[0], 1), x103::v3at(r.p3[0], 0)) > 1.0f);  // 触及节点之后的伸长不被截断
        }
    }
    // (b) X3：包络 R = +0 收回链 0 节点 1（触及），同样按 1.0 修复；其余未触及
    {
        const StretchRes r = stretch_run(3);
        CHECK(r.ok);
        if (r.ok) {
            const V3 want = repair(V3{1.2f, 0.0f, 0.1f}, root, 1.0f);
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 0), want));
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 1), c0n2));
            CHECK(x103::same_v3(x103::v3at(r.p3[1], 0), c1n1) && x103::same_v3(x103::v3at(r.p3[1], 1), c1n2));
        }
    }
    // (c) X2：连携触及两链节点 1，按 1.0 修复；两链节点 2 未触及
    {
        const StretchRes r = stretch_run(2);
        CHECK(r.ok);
        if (r.ok) {
            V3 pp = c0n1, qq = c1n1;
            x2_pair(&pp, &qq, 0.5f, 1000.0f, 0.01f);
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 0), repair(pp, root, 1.0f)));
            CHECK(x103::same_v3(x103::v3at(r.p3[1], 0), repair(qq, root, 1.0f)));
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 1), c0n2) && x103::same_v3(x103::v3at(r.p3[1], 1), c1n2));
        }
    }
    // (d) X9（P3）：两链节点 1 重叠互撞（触及），修复后距根不大于 s_x·L；节点 2 未触及保留 X8 伸长，位模式与对照相同
    {
        const StretchRes r = stretch_run(4);
        CHECK(r.ok);
        if (r.ok) {
            const V3 a1 = x103::v3at(r.p3[0], 0), b1 = x103::v3at(r.p3[1], 0);
            CHECK(!x103::same_v3(a1, c0n1) && !x103::same_v3(b1, c1n1));   // 确有互撞
            CHECK(dist3(a1, root) <= 1.0f + 1e-5f && dist3(b1, root) <= 1.0f + 1e-5f);
            CHECK(x103::same_v3(x103::v3at(r.p3[0], 1), c0n2) && x103::same_v3(x103::v3at(r.p3[1], 1), c1n2));
            CHECK(dist3(x103::v3at(r.p3[0], 1), a1) > 1.0f);
            CHECK(r.p2[0] == ctl.p2[0] && r.p2[1] == ctl.p2[1]);           // P2 阶段不受 X9 影响
        }
    }
}

// ================================================================ 3 八扩展全开：排列无关与逐扩展贡献
TEST(r4b_3_eight_ext_permutations_bitwise_and_each_contributes) {
    const Cfg all = cfg_all();
    Setup sf = make(all), hf = make(at_v(all, 1));
    Rec a = run_full(sf, &hf, true);
    for (int i = 1; i <= 60; ++i) CHECK_EQ(a.st[static_cast<size_t>(i)], static_cast<int>(MIYURA_OK));
    const std::vector<std::vector<int>> perms = {{7, 6, 5, 4, 3, 2, 1, 0}, {5, 2, 7, 0, 3, 6, 1, 4}, {3, 7, 1, 4, 0, 6, 2, 5}, {4, 5, 6, 7, 0, 1, 2, 3}};
    for (const auto& p : perms) {
        const Cfg c = with_perm(all, p);
        Setup s = make(c), h = make(at_v(c, 1));
        Rec b = run_full(s, &h, true);
        CHECK_EQ(first_diff(a, b, 1, 60, true, true), 0);
    }
    // 重复运行逐位确定
    Setup sf2 = make(all), hf2 = make(at_v(all, 1));
    Rec c2 = run_full(sf2, &hf2, true);
    CHECK_EQ(first_diff(a, c2, 1, 60, true, true), 0);
    // 非中性确实生效：整体与“无扩展”不同，且去掉任一扩展都与整体不同
    Setup sn = make(cfg_none()), hn = make(at_v(cfg_none(), 1));
    Rec rn = run_full(sn, &hn, false);
    CHECK(cat_out(a) != cat_out(rn));
    for (int k = 0; k < 8; ++k) {
        Cfg d = all;
        d.m[k] = ABSENT;
        Setup sd = make(d), hd = make(at_v(d, 1));
        Rec rd = run_full(sd, &hd, false);
        const bool differs = cat_out(a) != cat_out(rd);
        if (!differs) tfw::report_fail(__FILE__, __LINE__, std::string("removing extension ") + std::to_string(kIds[k]) + " does not change output");
        CHECK(differs);
    }
}

// ================================================================ 4 四种回放方式（含 X10 每帧块随帧变化）
TEST(r4b_4_online_rewind_whole_offline_segmented_offline_bitwise_equal) {
    Setup S = make(cfg_all());
    CHECK(sends_blocks(S));
    Rec on;
    {
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        prelude(I.p, S.m);
        run_range(I.p, S, nullptr, 1, 60, true, false, &on);
    }
    // 每帧块随帧变化：改变送块规则（全帧不送块）输出必然不同，且送块帧间块内容互不相同
    {
        Setup S2 = make(cfg_all());
        set_param(S2, X10, p_x10_raw(0, 1.0f, -1.0f));  // max_targets = 0：不送块（另一种创建）
        Rec noblk = run_full(S2, nullptr, false);
        CHECK(cat_out(on) != cat_out(noblk));
        Blocks b1, b2;
        CHECK(x10_block(&b1, 7) && x10_block(&b2, 8));
        CHECK(b1.data[0] != b2.data[0]);
        Blocks b3;
        CHECK(!x10_block(&b3, 12));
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
    // 整段离线：新实例一次跑完（不观察、走批量入口）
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
    // 分段离线：A 跑 1..20 存档，另一新实例 B 载入后跑 21..60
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
    }
}

// ================================================================ 5 中性组合
TEST(r4b_5a_all_eight_neutral_equals_no_extension_60_frames) {
    Setup sn = make(cfg_none()), hn = make(at_v(cfg_none(), 1));
    Rec ref = run_full(sn, &hn, true);
    for (int alt = 0; alt < 2; ++alt) {
        Cfg c = cfg_all();
        for (Mode& m : c.m) m = NEUTRAL;
        c.alt = alt == 1;
        Setup s = make(c), h = make(at_v(c, 1));
        Rec r = run_full(s, &h, true);
        CHECK_EQ(first_diff(ref, r, 1, 60, false, true), 0);
        Cfg cr = with_perm(c, {7, 6, 5, 4, 3, 2, 1, 0});
        Setup s2 = make(cr), h2 = make(at_v(cr, 1));
        Rec r2 = run_full(s2, &h2, true);
        CHECK_EQ(first_diff(ref, r2, 1, 60, false, true), 0);
    }
}

TEST(r4b_5b_one_neutral_others_active_equals_without_it) {
    for (int k = 0; k < 8; ++k) {
        for (int alt = 0; alt < 2; ++alt) {
            Cfg trial = cfg_all(), ref = cfg_all();
            trial.m[k] = NEUTRAL;
            ref.m[k] = ABSENT;
            // alt 仅影响中性扩展的编码；其余扩展 ACTIVE 不读 alt
            trial.alt = alt == 1;
            Setup st = make(trial), ht = make(at_v(trial, 1)), sr = make(ref), hr = make(at_v(ref, 1));
            Rec x = run_full(st, &ht, true), y = run_full(sr, &hr, true);
            const int fd = first_diff(x, y, 1, 60, false, true);
            if (fd != 0) tfw::report_fail(__FILE__, __LINE__, std::string("neutral ext ") + std::to_string(kIds[k]) + " alt " + std::to_string(alt) + " differs at frame " + std::to_string(fd));
            CHECK_EQ(fd, 0);
        }
    }
}

// ================================================================ 6 联合热更新
TEST(r4b_6_joint_hot_update_matches_recreate_and_load_and_rejects_topology) {
    const Cfg all = cfg_all();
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
    {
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
    // 参考一：以 S1 新建、载入热更新前（第 20 帧）快照，跑 21..40；再热更新到 S2 跑 41..60
    {
        Rec rb;
        r3::Inst B(S1.config());
        CHECK(B.p != nullptr);
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap20), MIYURA_OK);
        CHECK_EQ(completed(B.p), c20);
        run_range(B.p, S1, nullptr, 21, 40, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, 21, 40, false, true), 0);
        CHECK_EQ(miyura_update_params(B.p, S2.config(), nullptr), MIYURA_OK);
        run_range(B.p, S2, nullptr, 41, 60, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, 41, 60, false, true), 0);
    }
    // 参考二：以 S2 新建、载入第 40 帧快照，跑 41..60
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
    // 热更新确有影响
    {
        Rec rd;
        r3::Inst D(S0.config());
        CHECK(D.p != nullptr);
        if (!D.p) return;
        CHECK_EQ(r3::load(D.p, snap20), MIYURA_OK);
        run_range(D.p, S0, nullptr, 21, 40, false, false, &rd);
        CHECK(first_diff(ra, rd, 21, 40, false, true) != 0);
    }
    // 每个扩展的热字段单独改动也能被接受（逐个）
    for (int k = 0; k < 8; ++k) {
        Setup one = S2;
        set_param(one, kIds[k], p_of(kIds[k], ACTIVE, 1, false));
        CHECK_EQ(miyura_update_params(A.p, one.config(), nullptr), MIYURA_OK);
    }
    CHECK_EQ(miyura_update_params(A.p, S2.config(), nullptr), MIYURA_OK);

    // 拓扑字段改动被 ⑨(j) 拒收（(id << 16) | 0x7FFF）且实例不变；热字段非法被 ⑨(h) 拒收且实例不变
    auto fp = [&](MiyuraInstance* p, const Model& m) { return r3::fingerprint(p, m); };
    const r3::Fingerprint before = fp(A.p, S2.m);
    auto reject = [&](Setup bad, uint32_t id, bool topo) {
        MiyuraErrorDetail d = r3::sentinel_detail();
        const MiyuraStatus st = miyura_update_params(A.p, bad.config(), &d);
        CHECK(st != MIYURA_OK);
        CHECK_EQ(d.status, st);
        int32_t item = -1;
        for (size_t q = 0; q < bad.ids.size(); ++q)
            if (bad.ids[q] == id) item = static_cast<int32_t>(q);
        CHECK_EQ(d.item_index, item);
        CHECK_EQ(d.stage, 9u);
        if (topo) {
            CHECK_EQ(d.substage, 10u);
            CHECK_EQ(d.field_code, (id << 16) | 0x7FFFu);
        } else {
            CHECK_EQ(d.substage, 8u);
            CHECK_EQ(d.field_code >> 16, id);
        }
        CHECK(r3::fp_equal(fp(A.p, S2.m), before));
    };
    {
        Setup b = S2;
        set_param(b, X1, x1_block({}, fill_n(kTc, 1.0f), fill_n(kTc, 1.0f)));
        reject(b, X1, true);
        b = S2;
        set_param(b, X6, x6_block(std::vector<X6Chain>(kMc), {}));
        reject(b, X6, true);
        b = S2;
        set_param(b, X7, x7_params({}));
        reject(b, X7, true);
        b = S2;
        set_param(b, X8, x8_params({}));
        reject(b, X8, true);
        b = S2;  // X10：max_targets_per_frame 为拓扑字段
        set_param(b, X10, p_x10_raw(17, 0.7f, 0.03f));
        reject(b, X10, true);
        b = S2;  // X2：连接 0 的 pair_count 变化（拓扑），其余自洽
        {
            std::vector<Lk> L(4);
            L[0] = Lk{0, 1, 1, 1, 0.4f, 3.0f, {0.05f}};
            L[1] = Lk{0, 3, 1, 3, 0.3f, 2.5f, {0.05f, 0.06f, 0.07f}};
            L[2] = Lk{1, 2, 1, 2, 0.5f, 4.0f, {0.04f, 0.04f}};
            L[3] = Lk{1, 3, 1, 2, 0.2f, 2.0f, {0.1f, 0.1f}};
            set_param(b, X2, x2_params(3, L));
        }
        reject(b, X2, true);
        b = S2;  // X3：平面数量变化（拓扑）
        {
            Params q = p_x3(ACTIVE, 2, false);
            std::vector<V3> c;
            std::vector<float> r;
            for (uint32_t ch = 0; ch < kMc; ++ch)
                for (uint32_t i = 1; i < kNodes[ch]; ++i) {
                    c.push_back(V3{0.1f * static_cast<float>(i), 0.0f, 0.0f});
                    r.push_back(0.03f);
                }
            set_param(b, X3, x3_params(c, r, {Pl{0, 1, 3, 1, 0.0f, 0.0f, 1.0f, -0.004f}}));
            (void)q;
        }
        reject(b, X3, true);
        b = S2;  // X9：group_mask 为拓扑字段
        {
            std::vector<X9C> c(kMc);
            c[0] = X9C{1, 1, 1, 1, 1.0f};
            c[1] = X9C{1, 1, 1, 1, 1.2f};
            c[2] = X9C{4, 2, 1, 0, 1.0f};
            c[3] = X9C{1, 1, 1, 0, 0.9f};
            set_param(b, X9, x9_params(c, 3, 0.7f));
        }
        reject(b, X9, true);
        // 热字段非法：X6 radius = +0；X8 rmax < 1；X10 global_weight_scale > 1；X9 iteration_count = 9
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
        b = S2;
        set_param(b, X10, p_x10_raw(16, 1.5f, -1.0f));
        reject(b, X10, false);
        b = S2;
        {
            std::vector<X9C> c(kMc);
            c[0] = X9C{1, 1, 1, 1, 1.0f};
            c[1] = X9C{1, 1, 1, 1, 1.2f};
            c[2] = X9C{2, 2, 1, 0, 1.0f};
            c[3] = X9C{1, 1, 1, 0, 0.9f};
            set_param(b, X9, x9_params(c, 9, 0.7f));
        }
        reject(b, X9, false);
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

// ================================================================ 7 零堆分配
TEST(r4b_7_zero_heap_allocation_eight_extensions) {
    const Cfg all = cfg_all();
    Setup S = make(all), H = make(at_v(all, 1));
    Setup topo_bad = S;  // 拓扑改动（失败路径）
    set_param(topo_bad, X9, x9_params(std::vector<X9C>(kMc, X9C{1, 1, 1, 0, 1.0f}), 1, 1.0f));
    Setup dom_bad = S;   // 热字段非法（失败路径）
    set_param(dom_bad, X8, p_x8(ACTIVE, 0, false, 0.5f, 1.0f));
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    const Model& m = S.m;
    const MiyuraInstanceConfig* hc = H.config();
    const MiyuraInstanceConfig* tc = topo_bad.config();
    const MiyuraInstanceConfig* dc = dom_bad.config();
    std::vector<std::unique_ptr<Blocks>> blks;
    std::vector<Frame> frames;
    for (uint64_t i = 1; i <= 24; ++i) {
        Frame f = r3::mkframe(m, i, 1.0f);
        add_forces(f, m, static_cast<int>(i));
        blks.emplace_back(new Blocks());
        if (x10_block(blks.back().get(), static_cast<int>(i))) blks.back()->attach(f);
        frames.push_back(std::move(f));  // 移动保留向量缓冲区，in 内指针仍有效（拷贝会悬垂）
    }
    Frame wf = r3::mkframe(m, 0);
    add_forces(wf, m, 3);
    MiyuraWarmupInput wi = warm_of(wf);
    Frame af = r3::mkframe(m, 0);
    add_forces(af, m, 5);
    MiyuraTimeAdvanceInput ai = r3::adv_of(af);
    Blocks ab;
    CHECK(x10_block(&ab, 7));
    ab.attach(ai);
    Frame bad = r3::nanframe(m, 1);
    Frame badblk = r3::mkframe(m, 1, 1.0f);  // X10 块键乱序：⑨(i2) 失败路径
    add_forces(badblk, m, 2);
    Blocks bb;
    bb.add(X10, x103::x10_words({Tg{1, 1, 0.0f, 0.0f, 0.0f, 1.0f, -1.0f, 0}, Tg{0, 1, 0.0f, 0.0f, 0.0f, 1.0f, -1.0f, 0}}));
    bb.attach(badblk);
    Output o(total_nodes(m), total_terminals(m));
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
    Bytes buf(n), garbage(n, 0x5A), corrupt;
    {
        r3::Inst T(S.config());
        corrupt = r3::save(T.p);
        corrupt[corrupt.size() - 1] ^= 0xFFu;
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
        badblk.in.frame_index = completed(I.p) + 1;
        CHECK(miyura_step(I.p, &badblk.in, &o.out) != MIYURA_OK);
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
