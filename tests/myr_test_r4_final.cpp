// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 十扩展联合收尾测试：X1..X10 全部启用后的排列无关、四种回放、X4 + X5 联合、碰撞骨骼并集上限、
// 中性组合、联合热更新与零堆分配。
// 依据：规格、
// 设计约定（四种回放方式逐位一致）。
// 模型：{4,3,3,4} 四链（T = 10 个非根节点，M = 4）全部进入分阶段群组管线；链 2 依附链 0 的节点 2；十扩展全部取非中性参数。
// X4 的 bone_id_a/b（20、21、22）与 X5 的 reference_bone_id（30、31）并入模型静态骨骼 {7,8,9,10}（并集 9 个），每帧输入按并集给出，
// 骨骼与父变换随帧变化（含 X5 可检出的平移突变窗口与时间适配层瞬移窗口）；X10 每帧块随帧变化。
#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <numeric>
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
using x78::x7_params;
using x78::x8_params;

namespace {

constexpr uint32_t X1 = 1u, X2 = 2u, X3 = 3u, X4 = 4u, X5 = 5u, X6 = 6u, X7 = 7u, X8 = 8u, X9 = 9u, X10 = 10u;
constexpr uint32_t NONE = MIYURA_BONE_ID_NONE;
constexpr uint32_t REC_SEQ = 0x80000021u;  // 全 12 点调用序列记录夹具
constexpr uint32_t kMc = 4, kTc = 10;
constexpr int kNE = 10;
// 内部下标 0..9 -> 扩展编号（顺序刻意打乱，不等于表序）
constexpr uint32_t kIds[kNE] = {X1, X6, X7, X8, X10, X2, X3, X9, X4, X5};
constexpr uint32_t kNodes[4] = {4, 3, 3, 4};
constexpr float kRootX[4] = {0.0f, 0.08f, 0.0f, -0.08f};
constexpr int kNF = 130;  // 联合场景帧数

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


// ---------------------------------------------------------------- X4 参数块（扩展碰撞体）
struct C4 {
    uint32_t chain = 0, kind = 1, ba = NONE, bb = NONE;
    float pa[3] = {0, 0, 0}, pb[3] = {0, 0, 0};
    float ra = 0.0f, rb = 0.0f, fr = 1.0f, tf = 0.5f;
    uint32_t flags = 0;
};
void setv(float* d, V3 v) {
    d[0] = v.x;
    d[1] = v.y;
    d[2] = v.z;
}
C4 mk_cone(uint32_t ch, V3 A, V3 B, float ra, float rb) {
    C4 c;
    c.chain = ch;
    c.kind = 1;
    setv(c.pa, A);
    setv(c.pb, B);
    c.ra = ra;
    c.rb = rb;
    return c;
}
C4 mk_isph(uint32_t ch, V3 C, float r) {
    C4 c;
    c.chain = ch;
    c.kind = 2;
    setv(c.pa, C);
    c.ra = r;
    return c;
}
C4 mk_icap(uint32_t ch, V3 A, V3 B, float r) {
    C4 c;
    c.chain = ch;
    c.kind = 3;
    setv(c.pa, A);
    setv(c.pb, B);
    c.ra = r;
    return c;
}
C4 mk_plane(uint32_t ch, V3 P, V3 n, float margin) {
    C4 c;
    c.chain = ch;
    c.kind = 4;
    setv(c.pa, P);
    setv(c.pb, n);
    c.ra = margin;
    return c;
}
// 记录内字下标：chain 0、kind 1、bone_a 2、bone_b 3、point_a 4..6、point_b 7..9、radius_a 10、radius_b 11、friction 12、tangential 13、flags 14
constexpr size_t x4w(size_t k, size_t f) { return 4 + 15 * k + f; }
Params x4_params(const std::vector<C4>& v) {
    Params p;
    p.w = {static_cast<uint32_t>(16 + 60 * v.size()), static_cast<uint32_t>(v.size()), 0u, 0u};
    for (const C4& c : v) {
        p.w.push_back(c.chain);
        p.w.push_back(c.kind);
        p.w.push_back(c.ba);
        p.w.push_back(c.bb);
        for (float f : c.pa) p.w.push_back(fb(f));
        for (float f : c.pb) p.w.push_back(fb(f));
        p.w.push_back(fb(c.ra));
        p.w.push_back(fb(c.rb));
        p.w.push_back(fb(c.fr));
        p.w.push_back(fb(c.tf));
        p.w.push_back(c.flags);
    }
    return p;
}

// ---------------------------------------------------------------- X5 参数块（参考系解算）
struct X5C {
    float tr = -1.0f, rr = -1.0f, cap = -1.0f, w = 0.0f, tt = 0.0f, tq = 0.0f;
    uint32_t ref = NONE, pol = 0, ff = 0;
};
// 链记录内字下标：translation_ratio 0、rotation_ratio 1、inertia_cap 2、blend_weight 3、两阈值 4、5、reference_bone_id 6、jump_policy 7、fade_frames 8
constexpr size_t x5w(size_t c, size_t f) { return 4 + 9 * c + f; }
Params x5_block(const std::vector<X5C>& v) {
    Params p;
    p.w = {static_cast<uint32_t>(16 + 36 * v.size()), static_cast<uint32_t>(v.size()), 0u, 0u};
    for (const X5C& c : v) {
        p.w.push_back(fb(c.tr));
        p.w.push_back(fb(c.rr));
        p.w.push_back(fb(c.cap));
        p.w.push_back(fb(c.w));
        p.w.push_back(fb(c.tt));
        p.w.push_back(fb(c.tq));
        p.w.push_back(c.ref);
        p.w.push_back(c.pol);
        p.w.push_back(c.ff);
    }
    return p;
}

constexpr uint32_t kRef0 = 30, kRef2 = 31;                   // X5 参考骨
constexpr uint32_t kB4Plane = 20, kB4Sph = 21, kB4Cap = 22;  // X4 骨骼绑定碰撞体的骨骼

Params p_x4(Mode md, int v, bool) {
    if (md == NEUTRAL) return x4_params({});
    const float fv = static_cast<float>(v);
    std::vector<C4> c;
    {  // 链 0：世界绑定锥形胶囊（apply_in_segment：链 0 非线段碰撞，运行期按门限跳过）
        C4 a = mk_cone(0, V3{-0.2f, -0.25f, 0.0f}, V3{0.2f, -0.25f, 0.0f}, 0.05f + 0.01f * fv, 0.03f);
        a.fr = 0.3f;
        a.tf = 0.5f - 0.1f * fv;
        a.flags = 1;
        c.push_back(a);
    }
    {  // 链 1：骨骼绑定内含球
        C4 b = mk_isph(1, V3{0.0f, -0.1f, 0.0f}, 0.12f + 0.01f * fv);
        b.ba = kB4Sph;
        b.fr = 0.2f;
        b.tf = 0.4f;
        c.push_back(b);
    }
    {  // 链 1：骨骼绑定内含胶囊（线段 + 二级环境层）
        C4 d = mk_icap(1, V3{0.0f, 0.0f, 0.0f}, V3{0.0f, -0.4f, 0.0f}, 0.1f + 0.005f * fv);
        d.ba = kB4Sph;
        d.bb = kB4Cap;
        d.flags = 3;
        d.tf = 0.2f + 0.1f * fv;
        c.push_back(d);
    }
    {  // 链 2：世界绑定平面
        C4 e = mk_plane(2, V3{0.0f, -0.32f, 0.0f}, V3{0.0f, 1.0f, 0.0f}, 0.0f);
        e.tf = 0.6f - 0.2f * fv;
        c.push_back(e);
    }
    {  // 链 3：骨骼绑定平面（骨骼随帧上下摆动）
        C4 g = mk_plane(3, V3{0.0f, -0.18f, 0.0f}, V3{0.0f, 1.0f, 0.0f}, 0.0f);
        g.ba = kB4Plane;
        g.flags = 1;
        g.fr = 0.5f;
        g.tf = 0.3f + 0.2f * fv;
        c.push_back(g);
    }
    {  // 链 3：世界绑定锥形胶囊
        C4 h = mk_cone(3, V3{-0.3f, -0.36f, 0.0f}, V3{0.3f, -0.36f, 0.0f}, 0.04f + 0.01f * fv, 0.04f);
        h.tf = 0.1f * fv;
        c.push_back(h);
    }
    return x4_params(c);
}
Params p_x5(Mode md, int v, bool alt) {
    if (md == NEUTRAL) {
        std::vector<X5C> n(kMc);
        if (alt)
            for (X5C& q : n) {
                q.tt = 2.0f;  // 策略 0：阈值无意义，仍为中性形态
                q.tq = 1.0f;
            }
        return x5_block(n);
    }
    const float fv = static_cast<float>(v);
    std::vector<X5C> c(kMc);
    c[0].tr = 0.5f + 0.1f * fv;
    c[0].rr = (v == 1) ? 0.2f : -1.0f;
    c[0].cap = 0.06f + 0.01f * fv;
    c[0].w = 0.6f - 0.1f * fv;
    c[0].tt = 1.0f;
    c[0].tq = (v == 2) ? 0.9f : 0.8f;
    c[0].ref = kRef0;
    c[0].pol = 3;
    c[0].ff = 4;
    c[1].rr = 0.3f + 0.05f * fv;
    c[1].tt = 1.0f;
    c[1].pol = 3;
    c[1].ff = 3;
    c[2].tr = 0.25f + 0.05f * fv;
    c[2].rr = 0.5f;
    c[2].cap = 0.1f;
    c[2].w = 0.4f + 0.05f * fv;
    c[2].tt = 1.0f;
    c[2].tq = 0.5f;
    c[2].ref = kRef2;
    c[2].pol = 3;
    c[2].ff = 5;
    c[3].rr = 0.5f + 0.1f * fv;
    c[3].tt = 2.0f - 0.2f * fv;
    c[3].pol = 1;
    return x5_block(c);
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
        case X4: return p_x4(md, v, alt);
        case X5: return p_x5(md, v, alt);
        default: return p_x9(md, v, alt);
    }
}

struct Cfg {
    Mode m[kNE];  // 下标同 kIds
    int v = 0;
    bool alt = false;
    std::vector<int> perm;  // 创建顺序（kIds 下标）；空为正序
    Cfg() {
        for (Mode& x : m) x = ACTIVE;
    }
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
// fix：0 无夹具，1 夹具排在 extensions[] 末尾，2 排在最前
Setup make(const Cfg& c, int fix = 0) {
    Setup s;
    build_model(s.m);
    core_hp(s.m, c.v);
    if (fix == 2) s.add_ext(REC_SEQ, r3::blk4());
    for (int q = 0; q < kNE; ++q) {
        const int k = c.perm.empty() ? q : c.perm[static_cast<size_t>(q)];
        if (c.m[k] != ABSENT) s.add_ext(kIds[k], p_of(kIds[k], c.m[k], c.v, c.alt));
    }
    if (fix == 1) s.add_ext(REC_SEQ, r3::blk4());
    return s;
}
std::vector<int> shuffled(uint32_t seed) {
    std::vector<int> p(kNE);
    std::iota(p.begin(), p.end(), 0);
    for (int i = kNE - 1; i > 0; --i) {
        seed = seed * 1664525u + 1013904223u;
        std::swap(p[static_cast<size_t>(i)], p[(seed >> 16) % static_cast<uint32_t>(i + 1)]);
    }
    return p;
}
void set_param(Setup& s, uint32_t id, const Params& p) {
    for (size_t i = 0; i < s.ids.size(); ++i)
        if (s.ids[i] == id) s.pr[i] = p;
}
const Params* param_of(const Setup& s, uint32_t id) {
    for (size_t i = 0; i < s.ids.size(); ++i)
        if (s.ids[i] == id) return &s.pr[i];
    return nullptr;
}
// 是否给该实例送 X10 每帧块：已启用 X10 且 max_targets > 0
bool sends_blocks(const Setup& s) {
    const Params* p = param_of(s, X10);
    return p != nullptr && p->w[1] > 0u;
}

// 每帧 collision_bones[] 必须提供的骨骼全集：模型静态碰撞体 并 X4 全部 bone_id_a/b 并 X5 全部 reference_bone_id
std::vector<uint32_t> bone_ids(const Setup& s) {
    std::vector<uint32_t> v;
    auto add = [&v](uint32_t id) {
        if (id != NONE) v.push_back(id);
    };
    for (const auto& cc : s.m.prim)
        for (const auto& q : cc) {
            add(q.bone_id_a);
            add(q.bone_id_b);
        }
    for (const auto& cc : s.m.sec)
        for (const auto& q : cc) {
            add(q.bone_id_a);
            add(q.bone_id_b);
        }
    if (const Params* p = param_of(s, X4))
        for (size_t k = 0; k < p->w[1]; ++k) {
            add(p->w[x4w(k, 2)]);
            add(p->w[x4w(k, 3)]);
        }
    if (const Params* p = param_of(s, X5))
        for (size_t c = 0; c < p->w[1]; ++c) add(p->w[x5w(c, 6)]);
    std::sort(v.begin(), v.end());
    v.erase(std::unique(v.begin(), v.end()), v.end());
    return v;
}

// ---------------------------------------------------------------- 随帧变化的骨骼与父变换
MiyuraMat4x4 bone_tf(uint32_t id, int i) {
    const float a = static_cast<float>(i);
    switch (id) {
        case kB4Plane: return mat_translate(0.0f, 0.01f * static_cast<float>(i % 7 - 3), 0.0f);
        case kB4Sph: return mat_rot_z(0.04 * static_cast<double>(i % 5 - 2), 0.01f * static_cast<float>(i % 3), 0.0f, 0.0f);
        case kB4Cap: return mat_translate(0.02f * static_cast<float>(i % 4 - 1), 0.0f, 0.0f);
        case kRef0: {  // 帧 50..55 参考骨平移突变 1.2 米（X5 参考骨路径可检出）
            const float y = (i >= 50 && i < 56) ? 1.2f : 0.0f;
            return mat_rot_z(0.01 * static_cast<double>(i % 7), 0.004f * a, y, 0.0f);
        }
        case kRef2: return mat_rot_z(0.02 * static_cast<double>(i % 4), 0.0f, 0.003f * a, 0.0f);
        default: return mat_translate(0.05f, -0.1f, 0.0f);
    }
}
// 父变换：窗口 [18,30) 平移突变 1.5 米；窗口 [60,64) 旋转突变 1.0 弧度；窗口 [41,45) 与 [100,104) 平移 6 米（越过时间适配层瞬移阈值 5 米）
MiyuraMat4x4 parent_tf(uint32_t k, int i) {
    float off = 0.0f;
    if (i >= 18 && i < 30) off += 1.5f;
    if ((i >= 41 && i < 45) || (i >= 100 && i < 104)) off += 6.0f;
    const int kk = static_cast<int>(k);
    double ang = 0.01 * static_cast<double>((i + kk) % 3);
    if (i >= 60 && i < 64) ang += 1.0;
    const float tx = 0.01f * static_cast<float>((i + 2 * kk) % 5 - 2) + off;
    const float ty = 0.008f * static_cast<float>((i + kk) % 4 - 1);
    return mat_rot_z(ang, tx, ty, 0.0f);
}
Frame mkf(const Setup& S, uint64_t idx, float dt, int i) {
    Frame f = make_frame(S.m, idx, dt);
    for (size_t k = 0; k < f.parents.size(); ++k) f.parents[k] = parent_tf(static_cast<uint32_t>(k), i);
    for (uint32_t id : bone_ids(S)) f.bones.push_back(MiyuraBoneTransform{id, bone_tf(id, i)});
    f.finalize();
    return f;
}
void warm_i(MiyuraInstance* inst, const Setup& S, uint32_t rounds, int i = 0) {
    Frame f = mkf(S, 0, 1.0f, i);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(inst, &w, rounds, nullptr), MIYURA_OK);
}

// ---------------------------------------------------------------- 扩展状态读取与不变量
const miyura::ext::ExtSlot* slot_of(const MiyuraInstance* in, uint32_t id) {
    for (uint32_t k = 0; k < in->ext.count; ++k)
        if (in->ext.slots[k].d->id == id) return &in->ext.slots[k];
    return nullptr;
}
bool x4_clean(const MiyuraInstance* in) {  // 类别 S 暂存任意调用边界处全零
    const miyura::ext::ExtSlot* s = slot_of(in, X4);
    if (!s) return true;
    for (uint32_t i = 0; i < s->state_bytes; ++i)
        if (in->state[s->state_offset + i] != 0u) return false;
    return true;
}
uint32_t x5_u32(const MiyuraInstance* in, uint32_t c, size_t off) {
    const miyura::ext::ExtSlot* s = slot_of(in, X5);
    uint32_t v = 0;
    if (s) std::memcpy(&v, in->state + s->state_offset + 72u * c + off, 4);
    return v;
}
// 不变量（对照参数块）：has_prev_ref 为 0 或 1；无参考骨 => 0；策略 3 => fade < ff，否则 fade == 0；has == 0 => 矩阵全零
bool x5_inv_ok(const MiyuraInstance* in, const Setup& S) {
    const Params* p = param_of(S, X5);
    const miyura::ext::ExtSlot* sl = slot_of(in, X5);
    if (!p || !sl) return true;
    for (uint32_t c = 0; c < p->w[1]; ++c) {
        const uint32_t has = x5_u32(in, c, 0), fade = x5_u32(in, c, 68);
        const uint32_t ref = p->w[x5w(c, 6)], pol = p->w[x5w(c, 7)], ff = p->w[x5w(c, 8)];
        if (has > 1u) return false;
        if (ref == NONE && has != 0u) return false;
        if (pol == 3u ? !(fade < ff) : fade != 0u) return false;
        if (has == 0u)
            for (size_t q = 4; q < 68; q += 4)
                if (x5_u32(in, c, q) != 0u) return false;
    }
    return true;
}


// ---------------------------------------------------------------- 场景记录与逐帧驱动
struct Rec {
    std::vector<Bytes> out, snap, base;
    std::vector<int> st;
    std::vector<uint32_t> subs;
    std::vector<MiyuraDigestSet> dg;
    std::vector<std::array<uint32_t, 4>> fade;  // 帧末各链 X5 fade_remaining
    Rec()
        : out(kNF + 1), snap(kNF + 1), base(kNF + 1), st(kNF + 1, 0), subs(kNF + 1, 0), dg(kNF + 1), fade(kNF + 1) {}
};

// 第 i 帧（1..kNF）：重置、暂停、零步长、延迟/立即预热、策略 2 多子步与时间适配层瞬移、可选两次热更新；X10 块随帧变化
MiyuraStatus do_frame(MiyuraInstance* inst, Setup& S, Setup* u1, Setup* u2, int i, bool batch, Bytes* out, uint32_t* subs) {
    const Model& m = S.m;
    if (i == 15) CHECK_EQ(miyura_set_deferred_warmup(inst, 2), MIYURA_OK);
    if (i == 25) warm_i(inst, S, 1, i);
    if (u1 && i == 35) CHECK_EQ(miyura_update_params(inst, u1->config(), nullptr), MIYURA_OK);
    if (u2 && i == 85) CHECK_EQ(miyura_update_params(inst, u2->config(), nullptr), MIYURA_OK);
    float dt = 1.0f;
    bool pause = false;
    uint8_t rs[kMc] = {0, 0, 0, 0};
    if (i % 11 == 0) rs[i % 4] = 1;
    if (i % 13 == 0) pause = true;
    if (i % 7 == 0 && !pause) dt = 0.0f;
    if (i % 19 == 0) dt = 0.5f;
    if (i == 38 || i == 52 || i == 98) {
        dt = 0.0f;
        pause = false;
        for (uint8_t& r : rs) r = 1;
    }
    float delta = -1.0f;
    if (i == 30) delta = 2.5f / 64.0f;
    if (i == 31) delta = 5.0f / 64.0f;
    if (i == 41) delta = 9.5f / 64.0f;  // 父变换 6 米突变：时间适配层瞬移
    if (i == 46) {
        delta = 3.0f / 64.0f;
        pause = true;
    }
    if (i == 54) {
        delta = 1.0f / 64.0f;
        rs[2] = 1;
    }
    if (i == 70) delta = 4.0f / 64.0f;
    if (i == 100) delta = 7.5f / 64.0f;  // 第二次瞬移
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    Blocks blk;
    const bool has = sends_blocks(S) && x10_block(&blk, i);
    MiyuraStatus st;
    if (delta >= 0.0f) {
        Frame f = mkf(S, 0, 1.0f, i);
        add_forces(f, m, i);
        for (size_t c = 0; c < kMc; ++c) f.ctl[c].reset_mode = rs[c];
        MiyuraTimeAdvanceInput a = r3::adv_of(f);
        a.pause = pause ? 1 : 0;
        if (has) blk.attach(a);
        uint32_t n = 0;
        st = miyura_advance_time(inst, delta, &a, &o.out, &n);
        *subs = n;
    } else {
        Frame f = mkf(S, completed(inst) + 1, dt, i);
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

void run_range(MiyuraInstance* inst, Setup& S, Setup* u1, Setup* u2, int from, int to, bool obs, bool batch, Rec* rec) {
    for (int i = from; i <= to; ++i) {
        const size_t k = static_cast<size_t>(i);
        rec->st[k] = static_cast<int>(do_frame(inst, S, u1, u2, i, batch, &rec->out[k], &rec->subs[k]));
        CHECK_EQ(rec->st[k], static_cast<int>(MIYURA_OK));
        rec->base[k] = x78::base_area(inst);
        for (uint32_t c = 0; c < 4; ++c) rec->fade[k][c] = x5_u32(inst, c, 68);
        // 类别 S 清洁态与类别 H 不变量：每个调用边界
        CHECK(x4_clean(inst));
        CHECK(x5_inv_ok(inst, S));
        if (obs) {
            rec->snap[k] = r3::save(inst);
            rec->dg[k] = r3::digests(inst);
        }
    }
}
Rec run_full(Setup& S, Setup* u1, Setup* u2, bool obs, bool batch = false) {
    Rec r;
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return r;
    warm_i(I.p, S, 2);
    run_range(I.p, S, u1, u2, 1, kNF, obs, batch, &r);
    return r;
}
Bytes cat_out(const Rec& r) {
    Bytes b;
    for (int i = 1; i <= kNF; ++i) b.insert(b.end(), r.out[static_cast<size_t>(i)].begin(), r.out[static_cast<size_t>(i)].end());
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
bool fade_any(const Rec& r, int i) {
    for (uint32_t v : r.fade[static_cast<size_t>(i)])
        if (v > 0u) return true;
    return false;
}

// X4 热字段“关闭”变体：全部扩展碰撞体移出场景（锥形胶囊整体上移、平面下移、内含体半径取极大），拓扑不变，可热更新/载入同一快照。
// 与 ACTIVE 变体在同一前态下单步输出不同，即证明该步 X4 有接触（扩展碰撞的命中不计入帧统计，同类的不可观测性）。
Params p_x4_off() {
    Params p = p_x4(ACTIVE, 0, false);
    const uint32_t K = p.w[1];
    for (size_t k = 0; k < K; ++k) {
        const uint32_t kind = p.w[x4w(k, 1)];
        if (kind == 1u) {
            p.w[x4w(k, 5)] = fb(tfw::ffrom(p.w[x4w(k, 5)]) + 1000.0f);
            p.w[x4w(k, 8)] = fb(tfw::ffrom(p.w[x4w(k, 8)]) + 1000.0f);
        } else if (kind == 2u || kind == 3u) {
            p.w[x4w(k, 10)] = fb(1.0e5f);
        } else {
            p.w[x4w(k, 5)] = fb(-1000.0f);
        }
    }
    return p;
}
Setup with_x4_off(const Setup& S) {
    Setup o = S;
    set_param(o, X4, p_x4_off());
    return o;
}
// 从第 prev 帧存档出发单步第 i 帧：X4 开启与关闭（热字段）输出不同 <=> 第 i 步 X4 有接触
bool x4_touches(Setup& S, Setup& Soff, const Bytes& snap_prev, int i) {
    r3::Inst A(S.config()), B(Soff.config());
    if (!A.p || !B.p) return false;
    if (r3::load(A.p, snap_prev) != MIYURA_OK || r3::load(B.p, snap_prev) != MIYURA_OK) return false;
    Bytes oa, ob;
    uint32_t sa = 0, sb = 0;
    if (do_frame(A.p, S, nullptr, nullptr, i, false, &oa, &sa) != MIYURA_OK) return false;
    if (do_frame(B.p, Soff, nullptr, nullptr, i, false, &ob, &sb) != MIYURA_OK) return false;
    return oa != ob;
}

// 快照读取：定位存档中某扩展的 SGEX 条目私有状态（扩展区 = “SGEX”、count，随后每项 extension_id、version、state_bytes 与私有状态）
bool sgex_find(const Bytes& b, const MiyuraInstance* in, uint32_t id, size_t* data_off, uint32_t* nbytes) {
    const size_t base = 128u + in->layout.float_end;
    if (base + 8u > b.size() || std::memcmp(b.data() + base, "SGEX", 4) != 0 || r3::rd32(b, base + 4) != in->ext.count) return false;
    size_t pos = base + 8u;
    for (uint32_t k = 0; k < in->ext.count; ++k) {
        if (pos + 12u > b.size()) return false;
        const uint32_t eid = r3::rd32(b, pos), nb = r3::rd32(b, pos + 8);
        if (eid == id) {
            *data_off = pos + 12u;
            *nbytes = nb;
            return true;
        }
        pos += 12u + nb;
    }
    return false;
}

}  // namespace

// ================================================================ 1 十扩展全开：排列无关与逐扩展贡献
TEST(r4f_1a_ten_extensions_permutations_bitwise) {
    const Cfg all = cfg_all();
    Setup s0 = make(all), h1 = make(at_v(all, 1)), h2 = make(at_v(all, 2));
    Rec a = run_full(s0, &h1, &h2, true);
    for (int i = 1; i <= kNF; ++i) CHECK_EQ(a.st[static_cast<size_t>(i)], static_cast<int>(MIYURA_OK));
    // 场景确有覆盖：X5 衰减在途、X4 接触（逐帧用热字段关闭 X4 的孪生单步判定）、多子步与两次瞬移
    {
        Setup soff = with_x4_off(s0);
        int nfade = 0, ntouch = 0, nboth = 0;
        for (int i = 2; i <= kNF; ++i) {
            const bool fd = fade_any(a, i);
            const bool tc = x4_touches(s0, soff, a.snap[static_cast<size_t>(i - 1)], i);
            nfade += fd ? 1 : 0;
            ntouch += tc ? 1 : 0;
            nboth += (fd && tc) ? 1 : 0;
        }
        CHECK(nfade >= 10);
        CHECK(ntouch >= 10);
        CHECK(nboth >= 1);
    }
    CHECK(a.subs[41] >= 1u && a.subs[100] >= 1u && a.subs[30] >= 1u);
    {
        MiyuraInstanceLayout lay{};
        lay.struct_size = sizeof lay;
        r3::Inst I(s0.config());
        CHECK(I.p != nullptr);
        if (I.p) {
            CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
            CHECK_EQ(lay.collision_bone_count, 9u);  // {7,8,9,10} 并 {20,21,22} 并 {30,31}
            CHECK_EQ(bone_ids(s0).size(), 9u);
        }
    }
    std::vector<std::vector<int>> perms = {{9, 8, 7, 6, 5, 4, 3, 2, 1, 0}, shuffled(1), shuffled(2), shuffled(3), shuffled(7)};
    std::vector<int> ident(kNE), rev(kNE);
    std::iota(ident.begin(), ident.end(), 0);
    for (int q = 0; q < kNE; ++q) rev[static_cast<size_t>(q)] = kNE - 1 - q;
    for (const auto& p : perms) {
        CHECK(p != ident);
        std::vector<int> sorted = p;
        std::sort(sorted.begin(), sorted.end());
        CHECK(sorted == ident);  // 确为排列
        const Cfg c = with_perm(all, p);
        Setup s = make(c), x1 = make(at_v(c, 1)), x2 = make(at_v(c, 2));
        Rec b = run_full(s, &x1, &x2, true);
        const int fd = first_diff(a, b, 1, kNF, true, true);
        if (fd != 0) tfw::report_fail(__FILE__, __LINE__, "permutation differs at frame " + std::to_string(fd));
        CHECK_EQ(fd, 0);
    }
    CHECK(shuffled(1) != rev && shuffled(2) != rev);
    // 重复运行逐位确定
    Setup sb = make(all), hb1 = make(at_v(all, 1)), hb2 = make(at_v(all, 2));
    Rec c2 = run_full(sb, &hb1, &hb2, true);
    CHECK_EQ(first_diff(a, c2, 1, kNF, true, true), 0);
}

TEST(r4f_1b_removing_any_extension_changes_result_and_all_differ_from_none) {
    const Cfg all = cfg_all();
    Setup s0 = make(all), h1 = make(at_v(all, 1)), h2 = make(at_v(all, 2));
    Rec a = run_full(s0, &h1, &h2, false);
    Setup sn = make(cfg_none()), hn1 = make(at_v(cfg_none(), 1)), hn2 = make(at_v(cfg_none(), 2));
    Rec rn = run_full(sn, &hn1, &hn2, false);
    CHECK(cat_out(a) != cat_out(rn));
    {  // 时间适配层瞬移确有发生：阈值放宽到 1000 米后，首个输出差异恰在第 41 帧（父变换 6 米突变，策略 2 advance_time）
        Setup sl = make(all), hl1 = make(at_v(all, 1)), hl2 = make(at_v(all, 2));
        sl.m.cfg.time_adapter.teleport_distance_threshold = 1000.0f;
        hl1.m.cfg.time_adapter.teleport_distance_threshold = 1000.0f;
        hl2.m.cfg.time_adapter.teleport_distance_threshold = 1000.0f;
        Rec rl = run_full(sl, &hl1, &hl2, false);
        CHECK_EQ(first_diff(a, rl, 1, kNF, false, false), 41);
    }
    for (int k = 0; k < kNE; ++k) {
        Cfg d = all;
        d.m[k] = ABSENT;
        Setup sd = make(d), hd1 = make(at_v(d, 1)), hd2 = make(at_v(d, 2));
        Rec rd = run_full(sd, &hd1, &hd2, false);
        const bool differs = cat_out(a) != cat_out(rd);
        if (!differs) tfw::report_fail(__FILE__, __LINE__, std::string("removing extension ") + std::to_string(kIds[k]) + " does not change output");
        CHECK(differs);
    }
}

// ================================================================ 2 四种回放方式（十扩展全开）
TEST(r4f_2_online_rewind_whole_offline_segmented_offline_bitwise_equal) {
    Setup S = make(cfg_all());
    CHECK(sends_blocks(S));
    Rec on;
    {
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        warm_i(I.p, S, 2);
        run_range(I.p, S, nullptr, nullptr, 1, kNF, true, false, &on);
    }
    // 快照点：X5 fade_remaining > 0 且 X4 有接触的帧（取第 35 帧之后第一个）
    int N = 0;
    {
        Setup soff = with_x4_off(S);
        for (int i = 35; i <= 110 && N == 0; ++i)
            if (fade_any(on, i) && x4_touches(S, soff, on.snap[static_cast<size_t>(i - 1)], i)) N = i;
    }
    CHECK(N != 0);
    if (N == 0) N = 60;
    // 同一快照点需 X5 衰减在途、各链状态合法
    CHECK(fade_any(on, N));
    // 回溯：第 N 帧存档，继续到末帧，再载入第 N 帧存档重跑 N+1..末帧
    {
        Rec a, b;
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        warm_i(I.p, S, 2);
        run_range(I.p, S, nullptr, nullptr, 1, N, true, false, &a);
        const Bytes sN = r3::save(I.p);
        const MiyuraDigestSet dN = r3::digests(I.p);
        run_range(I.p, S, nullptr, nullptr, N + 1, kNF, true, false, &a);
        CHECK_EQ(r3::load(I.p, sN), MIYURA_OK);
        CHECK(r3::save(I.p) == sN);
        const MiyuraDigestSet dNb = r3::digests(I.p);
        CHECK(std::memcmp(&dN, &dNb, sizeof dN) == 0);
        CHECK(x4_clean(I.p) && x5_inv_ok(I.p, S));
        run_range(I.p, S, nullptr, nullptr, N + 1, kNF, true, false, &b);
        CHECK_EQ(first_diff(on, a, 1, kNF, true, true), 0);
        CHECK_EQ(first_diff(a, b, N + 1, kNF, true, true), 0);
        CHECK_EQ(first_diff(on, b, N + 1, kNF, true, true), 0);
    }
    // 整段离线：新实例一次跑完（走批量入口，不观察）
    {
        Rec off;
        r3::Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        warm_i(I.p, S, 2);
        run_range(I.p, S, nullptr, nullptr, 1, kNF, false, true, &off);
        CHECK_EQ(first_diff(on, off, 1, kNF, false, true), 0);
        CHECK(r3::save(I.p) == on.snap[kNF]);
        const MiyuraDigestSet d = r3::digests(I.p);
        CHECK(std::memcmp(&d, &on.dg[kNF], sizeof d) == 0);
    }
    // 分段离线：A 跑 1..N 存档，另一新实例 B 载入后跑 N+1..末帧；再取第 20 帧作另一分段点
    for (int cut : {N, 20, 75}) {
        Rec ra, rb;
        r3::Inst A(S.config()), B(S.config());
        CHECK(A.p != nullptr && B.p != nullptr);
        if (!A.p || !B.p) return;
        warm_i(A.p, S, 2);
        run_range(A.p, S, nullptr, nullptr, 1, cut, true, false, &ra);
        const Bytes sc = r3::save(A.p);
        CHECK_EQ(r3::load(B.p, sc), MIYURA_OK);
        CHECK(r3::save(B.p) == sc);
        CHECK(x4_clean(B.p) && x5_inv_ok(B.p, S));
        run_range(B.p, S, nullptr, nullptr, cut + 1, kNF, true, false, &rb);
        CHECK_EQ(first_diff(on, ra, 1, cut, true, true), 0);
        CHECK_EQ(first_diff(on, rb, cut + 1, kNF, true, true), 0);
    }
}

// ================================================================ 3：X4 与 X5（及 X1、X2、X3）联合启用
namespace {
void check_call_order(const x103::Trace& tr, const Model& m, int i) {
    namespace E = miyura::ext;
    for (uint32_t c = 0; c < 4; ++c) {
        const uint32_t NN = m.chains[c].node_count - 1u;
        uint32_t nK2 = 0, nC = 0, nD = 0, nV = 0, lastK2 = 0, firstC = 0xFFFFFFFFu, lastC = 0, firstD = 0xFFFFFFFFu, lastD = 0, firstV = 0xFFFFFFFFu;
        for (uint32_t k = 0; k < tr.t.event_count; ++k) {
            const E::ExtTraceEvent& e = tr.ev[k];
            if (e.ext_id != REC_SEQ || e.chain != c || (e.flags & 1u)) continue;
            if (e.point == E::PT_K2) {
                ++nK2;
                lastK2 = k;
            } else if (e.point == E::PT_C_INLINE) {
                ++nC;
                if (firstC == 0xFFFFFFFFu) firstC = k;
                lastC = k;
            } else if (e.point == E::PT_D_INLINE) {
                ++nD;
                if (firstD == 0xFFFFFFFFu) firstD = k;
                lastD = k;
            } else if (e.point == E::PT_V1) {
                ++nV;
                if (firstV == 0xFFFFFFFFu) firstV = k;
            }
        }
        const bool ok = nK2 == 1u && nC == NN && nV == NN && lastK2 < firstC && lastC < firstV && (nD == 0u || (lastC < firstD && lastD < firstV));
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__,
                             "call order frame " + std::to_string(i) + " chain " + std::to_string(c) + ": K2=" + std::to_string(nK2) + " C=" + std::to_string(nC) +
                                 " D=" + std::to_string(nD) + " V1=" + std::to_string(nV));
        ++tfw::checks();
    }
}
}  // namespace

TEST(r4f_3a_c_x4_11_x4_x5_with_x1_x2_x3_creation_order_and_call_sequence) {
    Cfg c = cfg_none();
    for (int k : {0, 5, 6, 8, 9}) c.m[k] = ACTIVE;  // X1、X2、X3、X4、X5
    Setup sa = make(c, 1), sb = make(with_perm(c, {9, 8, 7, 6, 5, 4, 3, 2, 1, 0}), 2), sc = make(with_perm(c, shuffled(5)), 1);
    CHECK_EQ(sa.ids.size(), 6u);
    CHECK(sb.ids.front() == REC_SEQ && sb.ids[1] == X5);
    Setup sd = with_x4_off(sa);
    r3::Inst A(sa.config()), B(sb.config()), C(sc.config()), D(sd.config());
    CHECK(A.p != nullptr && B.p != nullptr && C.p != nullptr && D.p != nullptr);
    if (!A.p || !B.p || !C.p || !D.p) return;
    x103::Trace tr;
    tr.attach(A.p);
    warm_i(A.p, sa, 2);
    warm_i(B.p, sb, 2);
    warm_i(C.p, sc, 2);
    warm_i(D.p, sd, 2);
    bool x4_effect = false;
    int checked = 0;
    for (int i = 1; i <= 70; ++i) {
        const float dt = (i % 7 == 0) ? 0.0f : 1.0f;
        const bool pause = (i % 13 == 0);
        Frame fa = mkf(sa, completed(A.p) + 1, dt, i), fb2 = mkf(sb, completed(B.p) + 1, dt, i), fc = mkf(sc, completed(C.p) + 1, dt, i);
        for (Frame* f : {&fa, &fb2, &fc}) {
            f->in.pause = pause ? 1 : 0;
            if (i % 11 == 0) f->ctl[static_cast<size_t>(i % 4)].reset_mode = 1;
            add_forces(*f, sa.m, i);
        }
        // Output 内含指向自身向量的指针：不得拷贝，分别构造
        Output oa(total_nodes(sa.m), total_terminals(sa.m)), ob2(total_nodes(sa.m), total_terminals(sa.m)), oc2(total_nodes(sa.m), total_terminals(sa.m));
        tr.clear();
        CHECK_EQ(miyura_step(A.p, &fa.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(B.p, &fb2.in, &ob2.out), MIYURA_OK);
        CHECK_EQ(miyura_step(C.p, &fc.in, &oc2.out), MIYURA_OK);
        CHECK(oa.bytes() == ob2.bytes());
        CHECK(oa.bytes() == oc2.bytes());
        CHECK(x4_clean(A.p) && x4_clean(B.p));
        CHECK(x5_inv_ok(A.p, sa) && x5_inv_ok(B.p, sb));
        CHECK(tr.t.overflow == 0u);
        if (dt > 0.0f && !pause) {
            check_call_order(tr, sa.m, i);
            ++checked;
        } else {
            // 暂停/零步长：K2 无条件进入，每链恰一次
            for (uint32_t ch = 0; ch < 4; ++ch) {
                uint32_t nK2 = 0;
                for (uint32_t k = 0; k < tr.t.event_count; ++k)
                    if (tr.ev[k].ext_id == REC_SEQ && tr.ev[k].point == miyura::ext::PT_K2 && tr.ev[k].chain == ch && !(tr.ev[k].flags & 1u)) ++nK2;
                CHECK_EQ(nK2, 1u);
            }
        }
        {  // 孪生实例（X4 热字段关闭）：输出一旦不同即证明 X4 在某步有接触
            Frame fd = mkf(sd, completed(D.p) + 1, dt, i);
            fd.in.pause = pause ? 1 : 0;
            if (i % 11 == 0) fd.ctl[static_cast<size_t>(i % 4)].reset_mode = 1;
            add_forces(fd, sd.m, i);
            Output od(total_nodes(sd.m), total_terminals(sd.m));
            CHECK_EQ(miyura_step(D.p, &fd.in, &od.out), MIYURA_OK);
            if (od.bytes() != oa.bytes()) x4_effect = true;
        }
    }
    CHECK(checked >= 40);
    CHECK(x4_effect);  // X4 确有接触
    // 基础区与扩展区逐字节一致（存档含扩展区；基础区另比较）
    CHECK(x78::base_area(A.p) == x78::base_area(B.p));
    CHECK(x78::base_area(A.p) == x78::base_area(C.p));
    CHECK(r3::state_eq(A.p, B.p));
    CHECK(r3::state_eq(A.p, C.p));
    CHECK(r3::save(A.p) == r3::save(B.p));
    CHECK(r3::save(A.p) == r3::save(C.p));
    const MiyuraDigestSet da = r3::digests(A.p), db = r3::digests(B.p);
    CHECK(std::memcmp(&da, &db, sizeof da) == 0);
}

TEST(r4f_3b_c_x4_11_shared_bone_dedup_frame_set_and_missing_bone) {
    auto mk = [](uint32_t x4_bone, uint32_t x5_ref) {
        Setup s;
        build_model(s.m);
        C4 pl = mk_plane(0, V3{0, -5, 0}, V3{0, 1, 0}, 0.0f);
        pl.ba = x4_bone;
        s.add_ext(X4, x4_params({pl}));
        std::vector<X5C> v(kMc);
        v[0].tr = 0.5f;
        v[0].w = 0.5f;
        v[0].ref = x5_ref;
        s.add_ext(X5, x5_block(v));
        return s;
    };
    for (int order = 0; order < 2; ++order) {
        for (uint32_t other : {30u, 31u}) {  // 同一骨骼：去重；不同骨骼：两个
            Setup s = mk(30, other);
            if (order == 1) {
                std::swap(s.ids[0], s.ids[1]);
                std::swap(s.pr[0], s.pr[1]);
            }
            r3::Inst I(s.config());
            CHECK(I.p != nullptr);
            if (!I.p) continue;
            MiyuraInstanceLayout lay{};
            lay.struct_size = sizeof lay;
            CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
            CHECK_EQ(lay.collision_bone_count, other == 30u ? 5u : 6u);  // {7,8,9,10} 并 {30} 或 {30,31}
            Output o(total_nodes(s.m), total_terminals(s.m));
            // 帧骨骼集合必须与并集完全一致：缺失、多余、重复均 INVALID_ARGUMENT，次序无关
            auto step_with = [&](std::vector<uint32_t> ids) {
                Frame f = make_frame(s.m, completed(I.p) + 1, 1.0f);
                for (uint32_t id : ids) f.bones.push_back(MiyuraBoneTransform{id, mat_identity()});
                f.finalize();
                return miyura_step(I.p, &f.in, &o.out);
            };
            std::vector<uint32_t> good = {7, 8, 9, 10, 30};
            if (other == 31u) good.push_back(31);
            CHECK_EQ(step_with({7, 8, 9, 10}), MIYURA_ERR_INVALID_ARGUMENT);
            if (other == 31u) CHECK_EQ(step_with({7, 8, 9, 10, 30}), MIYURA_ERR_INVALID_ARGUMENT);
            std::vector<uint32_t> extra = good;
            extra.push_back(99);
            CHECK_EQ(step_with(extra), MIYURA_ERR_INVALID_ARGUMENT);
            std::vector<uint32_t> dup = good;
            dup.push_back(30);
            CHECK_EQ(step_with(dup), MIYURA_ERR_INVALID_ARGUMENT);
            std::reverse(good.begin(), good.end());
            CHECK_EQ(step_with(good), MIYURA_OK);
            // 预热与时间适配层输入同样按并集校验
            Frame wf = make_frame(s.m, 0, 1.0f);
            for (uint32_t id : {7u, 8u, 9u, 10u}) wf.bones.push_back(MiyuraBoneTransform{id, mat_identity()});
            wf.finalize();
            MiyuraWarmupInput w = warm_of(wf);
            CHECK_EQ(miyura_warmup(I.p, &w, 1, nullptr), MIYURA_ERR_INVALID_ARGUMENT);
            MiyuraTimeAdvanceInput ai = r3::adv_of(wf);
            uint32_t subs = 0;
            CHECK_EQ(miyura_advance_time(I.p, 1.0f / 64.0f, &ai, &o.out, &subs), MIYURA_ERR_INVALID_ARGUMENT);
            CHECK(x4_clean(I.p) && x5_inv_ok(I.p, s));
        }
    }
}

// ================================================================ 4 骨骼并集多扩展上限
namespace {
// 66 条链（每链 2 节点）；模型静态碰撞体贡献 ids 1..model_bones（每链至多 63 个）
void big_model(Setup* s, uint32_t model_bones) {
    s->m = Model();
    for (uint32_t c = 0; c < 66; ++c) s->m.add_chain(2, 0.1f);
    uint32_t id = 1;
    for (uint32_t c = 0; c < 66 && id <= model_bones; ++c)
        for (uint32_t k = 0; k < 63 && id <= model_bones; ++k, ++id) {
            MiyuraStaticCollider sc{};
            sc.type = MIYURA_COLLIDER_SPHERE;
            sc.bone_id_a = id;
            sc.bone_id_b = NONE;
            sc.radius = 0.05f;
            s->m.prim[c].push_back(sc);
        }
    s->m.finalize();
}
std::vector<uint32_t> gen(uint32_t first, uint32_t n) {
    std::vector<uint32_t> v;
    for (uint32_t i = 0; i < n; ++i) v.push_back(first + i);
    return v;
}
// X4：第 j 条记录在链 j 上，bone_id_a = ids[j]（锥形胶囊，bone_id_b 为 NONE）
Params big_x4(const std::vector<uint32_t>& ids) {
    std::vector<C4> v;
    for (size_t j = 0; j < ids.size(); ++j) {
        C4 c = mk_cone(static_cast<uint32_t>(j), V3{0, 0, 0}, V3{1, 0, 0}, 0.1f, 0.1f);
        c.ba = ids[j];
        v.push_back(c);
    }
    return x4_params(v);
}
// X5：66 链记录；refs[c] 非 NONE 的链取 blend_weight 0.5 与该参考骨
Params big_x5(const std::vector<uint32_t>& refs) {
    std::vector<X5C> v(66);
    for (size_t c = 0; c < 66; ++c) {
        v[c].tr = 0.5f;
        if (c < refs.size() && refs[c] != NONE) {
            v[c].w = 0.5f;
            v[c].ref = refs[c];
        }
    }
    return x5_block(v);
}
Setup big_setup(uint32_t model_bones, const Params& p4, const Params& p5, bool x4_first) {
    Setup s;
    big_model(&s, model_bones);
    if (x4_first) {
        s.add_ext(X4, p4);
        s.add_ext(X5, p5);
    } else {
        s.add_ext(X5, p5);
        s.add_ext(X4, p4);
    }
    return s;
}
}  // namespace

TEST(r4f_4a_bone_union_over_4096_first_error_belongs_to_later_extension) {
    const Params p4 = big_x4(gen(100001, 50));    // 模型 4000 + X4 50 = 4050
    const Params p5 = big_x5(gen(200001, 66));    // 模型 4000 + X5 66 = 4066
    {  // 各自单独通过
        Setup a;
        big_model(&a, 4000);
        a.add_ext(X4, p4);
        CHECK_EQ(validate(a.config()).st, MIYURA_OK);
        Setup b;
        big_model(&b, 4000);
        b.add_ext(X5, p5);
        CHECK_EQ(validate(b.config()).st, MIYURA_OK);
    }
    {  // [X4, X5]：X4 并入后 4050 仍可，X5 并入时超限 -> 归于 X5（local 0x0004），item_index = 1
        Setup s = big_setup(4000, p4, p5, true);
        const Det d = validate(s.config());
        CHECK(loc_is(d, MIYURA_ERR_LIMIT_EXCEEDED, X5, 0x0004, -1, -1, -1, 1));
    }
    {  // [X5, X4]：X5 并入后 4066，X4 并入时超限 -> 归于 X4（local 0x0005），item_index = 1
        Setup s = big_setup(4000, p4, p5, false);
        const Det d = validate(s.config());
        CHECK(loc_is(d, MIYURA_ERR_LIMIT_EXCEEDED, X4, 0x0005, -1, -1, -1, 1));
    }
    {  // 创建同样失败且不产生实例
        Setup s = big_setup(4000, p4, p5, true);
        MiyuraInstance* p = nullptr;
        CHECK_EQ(miyura_create(s.config(), &p), MIYURA_ERR_LIMIT_EXCEEDED);
        CHECK(p == nullptr);
        if (p) miyura_destroy(p);
    }
    {  // 并集 4097 的边界：4000 + X4 48 + X5 49
        for (int order = 0; order < 2; ++order) {
            Setup s = big_setup(4000, big_x4(gen(100001, 48)), big_x5(gen(200001, 49)), order == 0);
            const Det d = validate(s.config());
            if (order == 0)
                CHECK(loc_is(d, MIYURA_ERR_LIMIT_EXCEEDED, X5, 0x0004, -1, -1, -1, 1));
            else
                CHECK(loc_is(d, MIYURA_ERR_LIMIT_EXCEEDED, X4, 0x0005, -1, -1, -1, 1));
        }
    }
}

TEST(r4f_4b_bone_union_exactly_4096_creates_and_dedup) {
    // 合计恰好 4096：4000 + X4 48 + X5 48
    for (int order = 0; order < 2; ++order) {
        Setup s = big_setup(4000, big_x4(gen(100001, 48)), big_x5(gen(200001, 48)), order == 0);
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        r3::Inst I(s.config());
        CHECK(I.p != nullptr);
        if (!I.p) continue;
        MiyuraInstanceLayout lay{};
        lay.struct_size = sizeof lay;
        CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
        CHECK_EQ(lay.collision_bone_count, 4096u);
        CHECK_EQ(bone_ids(s).size(), 4096u);
        Frame f = make_frame(s.m, 1, 1.0f);
        for (uint32_t id : bone_ids(s)) f.bones.push_back(MiyuraBoneTransform{id, mat_identity()});
        f.finalize();
        Output o(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        CHECK(x4_clean(I.p));
        // 少一个骨骼的帧被拒
        f.bones.pop_back();
        f.finalize();
        f.in.frame_index = completed(I.p) + 1;
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
    }
    // X4 与 X5 引用同一批骨骼：去重（不去重将是 4000 + 50 + 66 = 4116 > 4096）
    for (int order = 0; order < 2; ++order) {
        std::vector<uint32_t> shared = gen(100001, 50);
        std::vector<uint32_t> refs = shared;
        for (uint32_t id : gen(200001, 16)) refs.push_back(id);
        Setup s = big_setup(4000, big_x4(shared), big_x5(refs), order == 0);
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        r3::Inst I(s.config());
        CHECK(I.p != nullptr);
        if (!I.p) continue;
        MiyuraInstanceLayout lay{};
        lay.struct_size = sizeof lay;
        CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
        CHECK_EQ(lay.collision_bone_count, 4066u);  // 4000 并 50 并 16
    }
    {  // X5 引用模型已有骨骼：不增并集
        Setup s = big_setup(4000, big_x4(gen(100001, 50)), big_x5(gen(1, 66)), true);
        r3::Inst I(s.config());
        CHECK(I.p != nullptr);
        if (I.p) {
            MiyuraInstanceLayout lay{};
            lay.struct_size = sizeof lay;
            CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
            CHECK_EQ(lay.collision_bone_count, 4050u);
        }
    }
}

// ================================================================ 5 中性组合
TEST(r4f_5a_all_ten_neutral_equals_no_extension_130_frames) {
    Setup sn = make(cfg_none()), hn1 = make(at_v(cfg_none(), 1)), hn2 = make(at_v(cfg_none(), 2));
    Rec ref = run_full(sn, &hn1, &hn2, true);
    for (int alt = 0; alt < 2; ++alt) {
        Cfg c = cfg_all();
        for (Mode& m : c.m) m = NEUTRAL;
        c.alt = alt == 1;
        Setup s = make(c), h1 = make(at_v(c, 1)), h2 = make(at_v(c, 2));
        CHECK_EQ(bone_ids(s).size(), 4u);  // 中性 X4/X5 不引用骨骼：并集仍是模型骨骼
        Rec r = run_full(s, &h1, &h2, true);
        CHECK_EQ(first_diff(ref, r, 1, kNF, false, true), 0);
        Cfg cr = with_perm(c, {9, 8, 7, 6, 5, 4, 3, 2, 1, 0});
        Setup s2 = make(cr), g1 = make(at_v(cr, 1)), g2 = make(at_v(cr, 2));
        Rec r2 = run_full(s2, &g1, &g2, true);
        CHECK_EQ(first_diff(ref, r2, 1, kNF, false, true), 0);
        // 扩展区状态全程中性：X4 清洁、X5 全零（run_range 已逐帧校验）；终态再核一次
        r3::Inst I(s.config());
        CHECK(I.p != nullptr);
        if (I.p) {
            warm_i(I.p, s, 2);
            Rec t;
            run_range(I.p, s, nullptr, nullptr, 1, 40, false, false, &t);
            for (uint32_t ch = 0; ch < 4; ++ch) {
                CHECK_EQ(x5_u32(I.p, ch, 0), 0u);
                CHECK_EQ(x5_u32(I.p, ch, 68), 0u);
            }
        }
    }
}

TEST(r4f_5b_one_neutral_others_active_equals_without_it) {
    for (int k = 0; k < kNE; ++k) {
        for (int alt = 0; alt < 2; ++alt) {
            Cfg trial = cfg_all(), ref = cfg_all();
            trial.m[k] = NEUTRAL;
            ref.m[k] = ABSENT;
            trial.alt = alt == 1;
            Setup st = make(trial), ht1 = make(at_v(trial, 1)), ht2 = make(at_v(trial, 2));
            Setup sr = make(ref), hr1 = make(at_v(ref, 1)), hr2 = make(at_v(ref, 2));
            CHECK(bone_ids(st) == bone_ids(sr));  // X4/X5 中性：不改变并集与帧骨骼集合
            Rec x = run_full(st, &ht1, &ht2, true), y = run_full(sr, &hr1, &hr2, true);
            const int fd = first_diff(x, y, 1, kNF, false, true);
            if (fd != 0) tfw::report_fail(__FILE__, __LINE__, std::string("neutral ext ") + std::to_string(kIds[k]) + " alt " + std::to_string(alt) + " differs at frame " + std::to_string(fd));
            CHECK_EQ(fd, 0);
        }
    }
}

// ================================================================ 6 联合热更新
TEST(r4f_6a_joint_hot_update_matches_recreate_and_load) {
    const Cfg all = cfg_all();
    Setup S0 = make(all), S1 = make(at_v(all, 1)), S2 = make(at_v(all, 2));
    r3::Inst A(S0.config());
    CHECK(A.p != nullptr);
    if (!A.p) return;
    warm_i(A.p, S0, 2);
    Rec ra;
    const int c1 = 44, c2 = 88;
    run_range(A.p, S0, nullptr, nullptr, 1, c1, true, false, &ra);
    const Bytes snap1 = r3::save(A.p);
    const uint64_t n1 = completed(A.p);
    const MiyuraDigestSet dg_before = r3::digests(A.p);
    CHECK_EQ(miyura_update_params(A.p, S1.config(), nullptr), MIYURA_OK);  // 一次调用同时改十个扩展的热字段
    {
        const MiyuraDigestSet d = r3::digests(A.p);
        CHECK(r3::digest_eq(dg_before.topology_digest, d.topology_digest));
        CHECK(r3::digest_eq(dg_before.config_topology_digest, d.config_topology_digest));
        CHECK(!r3::digest_eq(dg_before.config_ext_digest, d.config_ext_digest));
        CHECK(!r3::digest_eq(dg_before.params_digest, d.params_digest));
        CHECK(x4_clean(A.p) && x5_inv_ok(A.p, S1));  // 热更新保持清洁态与不变量
    }
    run_range(A.p, S1, nullptr, nullptr, c1 + 1, c2, true, false, &ra);
    const Bytes snap2 = r3::save(A.p);
    const uint64_t n2 = completed(A.p);
    CHECK_EQ(miyura_update_params(A.p, S2.config(), nullptr), MIYURA_OK);
    CHECK(x4_clean(A.p) && x5_inv_ok(A.p, S2));
    run_range(A.p, S2, nullptr, nullptr, c2 + 1, kNF, true, false, &ra);
    // 参考一：S1 新建、载入热更新前快照，跑 c1+1..c2；再热更新到 S2 跑到末帧
    {
        Rec rb;
        r3::Inst B(S1.config());
        CHECK(B.p != nullptr);
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap1), MIYURA_OK);
        CHECK_EQ(completed(B.p), n1);
        CHECK(x4_clean(B.p) && x5_inv_ok(B.p, S1));  // load_state 往返后保持
        run_range(B.p, S1, nullptr, nullptr, c1 + 1, c2, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, c1 + 1, c2, false, true), 0);
        CHECK_EQ(miyura_update_params(B.p, S2.config(), nullptr), MIYURA_OK);
        run_range(B.p, S2, nullptr, nullptr, c2 + 1, kNF, false, false, &rb);
        CHECK_EQ(first_diff(ra, rb, c2 + 1, kNF, false, true), 0);
    }
    // 参考二：S2 新建、载入第 c2 帧快照
    {
        Rec rc;
        r3::Inst C(S2.config());
        CHECK(C.p != nullptr);
        if (!C.p) return;
        CHECK_EQ(r3::load(C.p, snap2), MIYURA_OK);
        CHECK_EQ(completed(C.p), n2);
        CHECK(x4_clean(C.p) && x5_inv_ok(C.p, S2));
        run_range(C.p, S2, nullptr, nullptr, c2 + 1, kNF, false, false, &rc);
        CHECK_EQ(first_diff(ra, rc, c2 + 1, kNF, false, true), 0);
    }
    // 热更新确有影响
    {
        Rec rd;
        r3::Inst D(S0.config());
        CHECK(D.p != nullptr);
        if (!D.p) return;
        CHECK_EQ(r3::load(D.p, snap1), MIYURA_OK);
        run_range(D.p, S0, nullptr, nullptr, c1 + 1, c2, false, false, &rd);
        CHECK(first_diff(ra, rd, c1 + 1, c2, false, true) != 0);
    }
    // 每个扩展的热字段单独改动也能被接受
    for (int k = 0; k < kNE; ++k) {
        Setup one = S2;
        set_param(one, kIds[k], p_of(kIds[k], ACTIVE, 1, false));
        CHECK_EQ(miyura_update_params(A.p, one.config(), nullptr), MIYURA_OK);
    }
    CHECK_EQ(miyura_update_params(A.p, S2.config(), nullptr), MIYURA_OK);
}

TEST(r4f_6b_topology_and_domain_rejections_leave_instance_unchanged) {
    const Cfg all = cfg_all();
    Setup S2 = make(at_v(all, 2));
    r3::Inst A(S2.config());
    CHECK(A.p != nullptr);
    if (!A.p) return;
    warm_i(A.p, S2, 2);
    Rec ra;
    run_range(A.p, S2, nullptr, nullptr, 1, 50, false, false, &ra);
    auto fp = [&](MiyuraInstance* p) { return r3::fingerprint(p, S2.m); };
    const r3::Fingerprint before = fp(A.p);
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
            CHECK_EQ(d.field_code, (id << 16) | 0x7FFFu);  // (id << 16) | 0x7FFF
        } else {
            CHECK_EQ(d.substage, 8u);
            CHECK_EQ(d.field_code >> 16, id);
        }
        CHECK(r3::fp_equal(fp(A.p), before));
        CHECK(x4_clean(A.p) && x5_inv_ok(A.p, S2));
    };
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
    b = S2;
    set_param(b, X10, p_x10_raw(17, 0.7f, 0.03f));
    reject(b, X10, true);
    b = S2;
    {
        std::vector<Lk> L(4);
        L[0] = Lk{0, 1, 1, 1, 0.4f, 3.0f, {0.05f}};
        L[1] = Lk{0, 3, 1, 3, 0.3f, 2.5f, {0.05f, 0.06f, 0.07f}};
        L[2] = Lk{1, 2, 1, 2, 0.5f, 4.0f, {0.04f, 0.04f}};
        L[3] = Lk{1, 3, 1, 2, 0.2f, 2.0f, {0.1f, 0.1f}};
        set_param(b, X2, x2_params(3, L));
    }
    reject(b, X2, true);
    b = S2;
    {
        std::vector<V3> c;
        std::vector<float> r;
        for (uint32_t ch = 0; ch < kMc; ++ch)
            for (uint32_t i = 1; i < kNodes[ch]; ++i) {
                c.push_back(V3{0.1f * static_cast<float>(i), 0.0f, 0.0f});
                r.push_back(0.03f);
            }
        set_param(b, X3, x3_params(c, r, {Pl{0, 1, 3, 1, 0.0f, 0.0f, 1.0f, -0.004f}}));
    }
    reject(b, X3, true);
    b = S2;
    {
        std::vector<X9C> c(kMc);
        c[0] = X9C{1, 1, 1, 1, 1.0f};
        c[1] = X9C{1, 1, 1, 1, 1.2f};
        c[2] = X9C{4, 2, 1, 0, 1.0f};
        c[3] = X9C{1, 1, 1, 0, 0.9f};
        set_param(b, X9, x9_params(c, 3, 0.7f));
    }
    reject(b, X9, true);
    // X4 拓扑字段：flags、bone_id_a、kind 各改一项（均仍是合法参数块）
    for (int which = 0; which < 3; ++which) {
        b = S2;
        Params p = p_x4(ACTIVE, 2, false);
        if (which == 0) p.w[x4w(0, 14)] = 0u;     // flags：apply_in_segment 1 -> 0
        if (which == 1) p.w[x4w(4, 2)] = kB4Cap;  // bone_id_a：20 -> 22
        if (which == 2) p.w[x4w(3, 1)] = 3u;      // kind：4 -> 3（point_b、radius_b 仍合法）
        set_param(b, X4, p);
        reject(b, X4, true);
    }
    {  // 恒等改动（与现配置完全相同）被接受
        b = S2;
        set_param(b, X4, p_x4(ACTIVE, 2, false));
        CHECK_EQ(miyura_update_params(A.p, b.config(), nullptr), MIYURA_OK);
    }
    // X5 拓扑字段：jump_policy、reference_bone_id、fade_frames
    for (int which = 0; which < 3; ++which) {
        b = S2;
        Params p = p_x5(ACTIVE, 2, false);
        if (which == 0) p.w[x5w(3, 7)] = 2u;       // jump_policy 1 -> 2
        if (which == 1) p.w[x5w(0, 6)] = kRef2;    // reference_bone_id 30 -> 31（仍合法）
        if (which == 2) p.w[x5w(0, 8)] = 5u;       // fade_frames 4 -> 5
        set_param(b, X5, p);
        reject(b, X5, true);
    }
    // 热字段非法：X4 tangential_friction > 1；X5 blend_weight > 1；X6 radius = +0；X8 rmax < 1；X10 gws > 1；X9 iteration_count = 9
    b = S2;
    {
        Params p = p_x4(ACTIVE, 2, false);
        p.w[x4w(0, 13)] = fb(1.5f);
        set_param(b, X4, p);
    }
    reject(b, X4, false);
    b = S2;
    {
        Params p = p_x4(ACTIVE, 2, false);
        p.w[x4w(1, 11)] = fb(0.25f);  // kind 2 的 radius_b 须为 +0.0f（L3 0x0025）：热字段未使用位非零
        set_param(b, X4, p);
    }
    reject(b, X4, false);
    b = S2;
    {
        Params p = p_x5(ACTIVE, 2, false);
        p.w[x5w(0, 3)] = fb(1.5f);
        set_param(b, X5, p);
    }
    reject(b, X5, false);
    b = S2;
    {
        Params p = p_x5(ACTIVE, 2, false);
        p.w[x5w(3, 4)] = fb(0.0f);  // jump_policy 1 的两阈值同为 +0（L3 0x0024）：X5 热更新约束
        p.w[x5w(3, 5)] = fb(0.0f);
        set_param(b, X5, p);
    }
    reject(b, X5, false);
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
    // 被拒之后实例仍可继续运行并与“从未被拒”的参考一致
    {
        r3::Inst R(S2.config());
        CHECK(R.p != nullptr);
        if (!R.p) return;
        CHECK_EQ(r3::load(R.p, r3::save(A.p)), MIYURA_OK);
        CHECK(x4_clean(R.p) && x5_inv_ok(R.p, S2));
        Rec xa, xr;
        run_range(A.p, S2, nullptr, nullptr, 51, 60, false, false, &xa);
        run_range(R.p, S2, nullptr, nullptr, 51, 60, false, false, &xr);
        CHECK_EQ(first_diff(xa, xr, 51, 60, false, true), 0);
    }
}

TEST(r4f_6c_x4_class_s_and_x5_class_h_snapshot_invariants_survive_roundtrip_and_reject_tampering) {
    Setup S = make(cfg_all());
    r3::Inst A(S.config()), B(S.config());
    CHECK(A.p != nullptr && B.p != nullptr);
    if (!A.p || !B.p) return;
    warm_i(A.p, S, 2);
    Rec ra;
    int N = 0;
    for (int i = 1; i <= 80 && N == 0; ++i) {
        run_range(A.p, S, nullptr, nullptr, i, i, false, false, &ra);
        if (i >= 19 && fade_any(ra, i)) N = i;  // X5 衰减在途
    }
    CHECK(N != 0);
    const Bytes good = r3::save(A.p);
    size_t off4 = 0, off5 = 0;
    uint32_t nb4 = 0, nb5 = 0;
    CHECK(sgex_find(good, A.p, X4, &off4, &nb4));
    CHECK(sgex_find(good, A.p, X5, &off5, &nb5));
    CHECK_EQ(nb4, 20u * kTc);
    CHECK_EQ(nb5, 72u * kMc);
    if (nb4 != 20u * kTc || nb5 != 72u * kMc) return;
    for (uint32_t i = 0; i < nb4; ++i) CHECK_EQ(good[off4 + i], 0u);  // X4 暂存全零
    // 往返后保持
    CHECK_EQ(r3::load(B.p, good), MIYURA_OK);
    CHECK(x4_clean(B.p) && x5_inv_ok(B.p, S));
    CHECK(r3::save(B.p) == good);
    for (uint32_t c = 0; c < 4; ++c) CHECK_EQ(x5_u32(B.p, c, 68), ra.fade[static_cast<size_t>(N)][c]);
    struct Case {
        const char* name;
        size_t off;
        uint32_t val;
    };
    const std::vector<Case> cases = {
        {"X4 scratch byte nonzero", off4 + 20, 0x00000001u},
        {"X4 last scratch word nonzero", off4 + nb4 - 4, 0x3F800000u},
        {"X5 has_prev_ref = 2", off5, 2u},
        {"X5 no-ref chain has_prev_ref = 1", off5 + 72, 1u},
        {"X5 pol 3 fade == fade_frames", off5 + 68, 4u},
        {"X5 pol 3 fade > fade_frames", off5 + 72 * 2 + 68, 6u},
        {"X5 pol != 3 fade != 0", off5 + 72 * 3 + 68, 1u},
    };
    for (const Case& cs : cases) {
        Bytes bad = good;
        r3::wr32(bad, cs.off, cs.val);
        r3::fix_checksum(bad);
        const Bytes keep = r3::save(B.p);
        ++tfw::checks();
        if (r3::load(B.p, bad) != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, std::string("accepted: ") + cs.name);
        CHECK(r3::save(B.p) == keep);  // 目标实例保持不变
    }
    CHECK_EQ(r3::load(B.p, good), MIYURA_OK);
}

// ================================================================ 7 零堆分配
TEST(r4f_7_zero_heap_allocation_ten_extensions) {
    const Cfg all = cfg_all();
    Setup S = make(all), H = make(at_v(all, 1));
    Setup topo_bad = S;  // 拓扑改动（失败路径）
    set_param(topo_bad, X9, x9_params(std::vector<X9C>(kMc, X9C{1, 1, 1, 0, 1.0f}), 1, 1.0f));
    Setup topo_bad5 = S;
    {
        Params p = p_x5(ACTIVE, 0, false);
        p.w[x5w(3, 7)] = 2u;
        set_param(topo_bad5, X5, p);
    }
    Setup dom_bad = S;  // 热字段非法（失败路径）
    set_param(dom_bad, X8, p_x8(ACTIVE, 0, false, 0.5f, 1.0f));
    Setup dom_bad4 = S;
    {
        Params p = p_x4(ACTIVE, 0, false);
        p.w[x4w(0, 13)] = fb(1.5f);
        set_param(dom_bad4, X4, p);
    }
    r3::Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    const Model& m = S.m;
    const MiyuraInstanceConfig* hc = H.config();
    const MiyuraInstanceConfig* tc = topo_bad.config();
    const MiyuraInstanceConfig* tc5 = topo_bad5.config();
    const MiyuraInstanceConfig* dc = dom_bad.config();
    const MiyuraInstanceConfig* dc4 = dom_bad4.config();
    std::vector<std::unique_ptr<Blocks>> blks;
    std::vector<Frame> frames;
    for (int i = 1; i <= 24; ++i) {
        Frame f = mkf(S, static_cast<uint64_t>(i), 1.0f, i);
        add_forces(f, m, i);
        blks.emplace_back(new Blocks());
        if (x10_block(blks.back().get(), i)) blks.back()->attach(f);
        frames.push_back(std::move(f));  // 移动保留向量缓冲区，in 内指针仍有效（拷贝会悬垂）
    }
    Frame wf = mkf(S, 0, 1.0f, 3);
    add_forces(wf, m, 3);
    MiyuraWarmupInput wi = warm_of(wf);
    Frame af = mkf(S, 0, 1.0f, 41);  // 含时间适配层瞬移
    add_forces(af, m, 5);
    MiyuraTimeAdvanceInput ai = r3::adv_of(af);
    Blocks ab;
    CHECK(x10_block(&ab, 7));
    ab.attach(ai);
    Frame bad = mkf(S, 1, 1.0f, 5);  // 非有限外力：整步回滚
    bad.forces[0] = {MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}};
    bad.finalize();
    Frame badblk = mkf(S, 1, 1.0f, 5);  // X10 块键乱序：⑨(i2) 失败路径
    add_forces(badblk, m, 2);
    Blocks bb;
    bb.add(X10, x103::x10_words({Tg{1, 1, 0.0f, 0.0f, 0.0f, 1.0f, -1.0f, 0}, Tg{0, 1, 0.0f, 0.0f, 0.0f, 1.0f, -1.0f, 0}}));
    bb.attach(badblk);
    Frame nobone = mkf(S, 1, 1.0f, 5);  // 缺 X5 参考骨：INVALID_ARGUMENT 失败路径
    nobone.bones.pop_back();
    nobone.finalize();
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
        CHECK_EQ(miyura_advance_time(I.p, 9.5f / 64.0f, &ai, &o.out, &subs), MIYURA_OK);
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
        nobone.in.frame_index = completed(I.p) + 1;
        CHECK(miyura_step(I.p, &nobone.in, &o.out) != MIYURA_OK);
        CHECK(miyura_advance_time(I.p, -1.0f, &ai, &o.out, &subs) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, tc, &det) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, tc5, &det) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, dc, &det) != MIYURA_OK);
        CHECK(miyura_update_params(I.p, dc4, &det) != MIYURA_OK);
        CHECK(miyura_load_state(I.p, corrupt.data(), n) != MIYURA_OK);
        CHECK(miyura_load_state(I.p, garbage.data(), n) != MIYURA_OK);
        CHECK(miyura_save_state(I.p, buf.data(), n - 1u) != MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_query_digests(I.p, &dg), MIYURA_OK);
        CHECK_EQ(miyura_read_output(I.p, &o.out), MIYURA_OK);
        CHECK_EQ(sc.count(), 0u);
    }
    CHECK(x4_clean(I.p));
}

TFW_MAIN()
