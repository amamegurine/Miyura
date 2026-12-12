// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X2 相邻链横向连携（P2，整实例一次，Gauss–Seidel）。覆盖（X1 + X2 联合）。
// 参考值（oracle）由测试侧按独立编码（四则运算 + 核心的正确舍入 sqrt，不使用 libm 超越函数）。
// 阶段内位置经位置记录夹具观察：0x80000025 记于 P3（拉拢之后、阶段 E 之前），0x80000026 记于 P2（表序在 X2 之后）。
// “同一前态未启用”对照以孪生实例实现：把启用实例的快照载入拓扑相同、仅静止距离全为 1.0e6f（永不作用）的孪生实例，
// 再对二者步进同一帧；X2 无私有状态，二者仅热字段不同，快照互相兼容。
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "myr_r4_common.h"
#include "myr_x78_common.h"

// 按编号 / 版本升序（X4 有版本 1/2/3，同编号按版本严格升序）
static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace x78;
using miyura::V3;
using miyura::ext::ExtTrace;
using miyura::ext::ExtTraceEvent;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t X2 = 2u, X1 = 1u;
constexpr uint32_t F_RECW = 0x80000022u;  // 全 12 点记录夹具，P1–P4 整实例粒度
constexpr uint32_t F_POSA = 0x80000025u, F_POSB = 0x80000026u;
constexpr uint32_t PTP2 = 5u, PTP3 = 8u;
constexpr float kEpsU = 1.1920929e-7f;  // 2^-23

float Fb(uint32_t u) { return tfw::ffrom(u); }
inline bool same_bits(const V3& a, const V3& b) { return fb(a.x) == fb(b.x) && fb(a.y) == fb(b.y) && fb(a.z) == fb(b.z); }
inline bool finite3(const V3& a) {
    return std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.z);
}
inline float dist(const V3& a, const V3& b) { return miyura::sqrt_f32(miyura::len2(miyura::sub(a, b))); }

// ------------------------------------------------------------------ 参数块
struct Lk {
    uint32_t a = 0, b = 1, fd = 1, pc = 1;
    float k = 1.0f, rho = 1000.0f;
    std::vector<float> d0;  // 空表示 pc 个 0.1f
    uint32_t kind = 0, rsv = 0;
    float d0_at(uint32_t m) const { return d0.empty() ? 0.1f : d0[m]; }
};
Lk mklk(uint32_t a, uint32_t b, uint32_t fd, uint32_t pc, float k, float rho, std::vector<float> d0 = {}) {
    Lk l;
    l.a = a;
    l.b = b;
    l.fd = fd;
    l.pc = pc;
    l.k = k;
    l.rho = rho;
    l.d0 = std::move(d0);
    return l;
}
struct Blk {
    uint32_t iters = 1;
    std::vector<Lk> links;
    int64_t ss = -1, lc = -1, tp = -1;  // 覆盖 struct_size / link_count / total_pair_count（构造反例）
};
Blk blk(uint32_t iters, std::vector<Lk> links) {
    Blk b;
    b.iters = iters;
    b.links = std::move(links);
    return b;
}
Params x2_params(const Blk& b) {
    std::vector<float> rest;
    uint32_t sum = 0;
    for (const Lk& l : b.links) {
        for (uint32_t m = 0; m < l.pc; ++m) rest.push_back(l.d0_at(m));
        sum += l.pc;
    }
    if (b.tp >= 0) rest.resize(static_cast<size_t>(b.tp), 0.1f);
    Params p;
    const uint32_t real = static_cast<uint32_t>(16 + 32 * b.links.size() + 4 * rest.size());
    p.w.push_back(b.ss >= 0 ? static_cast<uint32_t>(b.ss) : real);
    p.w.push_back(b.iters);
    p.w.push_back(b.lc >= 0 ? static_cast<uint32_t>(b.lc) : static_cast<uint32_t>(b.links.size()));
    p.w.push_back(b.tp >= 0 ? static_cast<uint32_t>(b.tp) : sum);
    for (const Lk& l : b.links) {
        p.w.push_back(l.a);
        p.w.push_back(l.b);
        p.w.push_back(l.fd);
        p.w.push_back(l.pc);
        p.w.push_back(fb(l.k));
        p.w.push_back(fb(l.rho));
        p.w.push_back(l.kind);
        p.w.push_back(l.rsv);
    }
    for (float f : rest) p.w.push_back(fb(f));
    return p;
}
// 孪生用：全部静止距离改为 1.0e6f（间距永远不超过，X2 永不作用，拓扑不变）
Blk disabled_twin(Blk b) {
    for (Lk& l : b.links) l.d0.assign(l.pc, 1.0e6f);
    return b;
}

// ------------------------------------------------------------------ 场景与实例
struct Scene {
    uint32_t N = 2;
    float L = 1.0f;
    std::vector<V3> roots;                // 每链 local_root_offset（外部父变换为单位阵，即世界坐标）
    std::vector<std::vector<V3>> pose;    // 每链节点 1.. 的重置姿态（亦为世界坐标）
};
Model mk_model(const Scene& s) {
    Model m;
    for (size_t c = 0; c < s.roots.size(); ++c) {
        m.add_chain(s.N, s.L);
        MiyuraChainDesc& ch = m.chains[c];
        ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        ch.wetness = 0.0f;
        ch.chain_friction = 0.0f;
        ch.local_root_offset = MiyuraVec3{s.roots[c].x, s.roots[c].y, s.roots[c].z};
    }
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = 5.0f;
    m.finalize();
    return m;
}
// 悬垂姿态：节点 i 位于根下方 i·L（世界坐标）
Scene hang(const std::vector<V3>& roots, uint32_t N, float L) {
    Scene s;
    s.N = N;
    s.L = L;
    s.roots = roots;
    for (const V3& r : roots) {
        std::vector<V3> p;
        for (uint32_t i = 1; i < N; ++i) p.push_back(V3{r.x, r.y - static_cast<float>(i) * L, r.z});
        s.pose.push_back(p);
    }
    return s;
}
Setup mk_setup(const Scene& sc, const Blk* x2, bool rec_p2p3 = true) {
    Setup s;
    s.m = mk_model(sc);
    if (x2) s.add_ext(X2, x2_params(*x2));
    if (rec_p2p3) {
        s.add_ext(F_POSA, Params{{8u, PTP3}});
        s.add_ext(F_POSB, Params{{8u, PTP2}});
    }
    return s;
}

struct Tr {
    std::vector<ExtTraceEvent> ev;
    std::vector<float> pool;
    ExtTrace t{};
    Tr() : ev(32768), pool(1u << 20) {
        t.events = ev.data();
        t.event_capacity = static_cast<uint32_t>(ev.size());
        t.pool = pool.data();
        t.pool_capacity = static_cast<uint32_t>(pool.size());
    }
    void clear() {
        t.event_count = 0;
        t.pool_count = 0;
        t.overflow = 0;
    }
};

struct Rig {
    Setup s;
    Tr tr;
    std::unique_ptr<Inst> in;
    Output out;
    std::vector<MiyuraBoneTransform> bones;
    std::vector<uint32_t> flat, nn;
    explicit Rig(Setup su) : s(std::move(su)), out(tu::total_nodes(s.m), tu::total_terminals(s.m)) {
        in.reset(new Inst(s.config()));
        if (in->p) in->p->test_ext_trace = &tr.t;
        uint32_t f = 0;
        for (const auto& c : s.m.chains) {
            flat.push_back(f);
            nn.push_back(c.node_count);
            f += c.node_count;
        }
    }
    ~Rig() {
        if (in && in->p) in->p->test_ext_trace = nullptr;
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
    MiyuraInstance* p() { return in->p; }
    uint32_t total() const { return flat.empty() ? 0u : flat.back() + nn.back(); }

    Frame frame(const FrameSpec& fs) {
        Frame f = build_frame(s.m, completed(p()) + 1, fs);
        for (auto& b : bones) f.bones.push_back(b);
        f.finalize();
        return f;
    }
    MiyuraStatus step(const FrameSpec& fs, const std::function<void(Frame&)>& tw = nullptr) {
        tr.clear();
        Frame f = frame(fs);
        if (tw) {
            tw(f);
            f.finalize();
        }
        out.fill(0xAB);
        return miyura_step(p(), &f.in, &out.out);
    }
    void prime(const Scene& sc, const std::function<void(Frame&)>& tw = nullptr) {
        FrameSpec fs;
        fs.dt = 0.0f;
        fs.reset.assign(sc.roots.size(), 2);
        for (const auto& c : sc.pose) {
            std::vector<MiyuraResetPose> v;
            for (const V3& q : c) v.push_back(rpose(q));
            fs.pose.push_back(v);
        }
        CHECK_EQ(step(fs, tw), MIYURA_OK);
    }
    std::vector<V3> pos() {
        std::vector<V3> r(total());
        for (uint32_t j = 0; j < total(); ++j) r[j] = node_p(p(), j);
        return r;
    }
    // 位置记录夹具（ext_id）：非根节点取记录值，根节点取当前状态
    std::vector<V3> rec(uint32_t ext_id) {
        std::vector<V3> r = pos();
        for (uint32_t e = 0; e < tr.t.event_count; ++e) {
            const ExtTraceEvent& ev = tr.ev[e];
            if (ev.ext_id != ext_id || ev.pos_count == 0 || (ev.flags & 1u)) continue;
            for (uint32_t i = 1; i < nn[ev.chain]; ++i) {
                const float* q = &tr.pool[ev.pos_first + 3u * (i - 1u)];
                r[flat[ev.chain] + i] = V3{q[0], q[1], q[2]};
            }
        }
        return r;
    }
    Bytes out_bytes() const { return out.bytes(); }
    MiyuraFrameStats stats(int32_t c) {
        MiyuraFrameStats st{};
        st.struct_size = sizeof st;
        miyura_read_frame_stats(p(), c, &st);
        return st;
    }
};

// 参考求值器。mode：0 Gauss–Seidel（规格）；1 Jacobi（对照）。order 非空时按其给出的连接次序（对照）
struct Geo {
    std::vector<uint32_t> flat, N;
    std::vector<float> L;
    std::vector<float> sx;
};
Geo geo_of(Rig& r, float L = 1.0f) {
    Geo g;
    g.flat = r.flat;
    g.N = r.nn;
    g.L.assign(r.nn.size(), L);
    g.sx.assign(r.nn.size(), 1.0f);
    return g;
}
bool oracle_pair(V3& P, V3& Q, float d0, float k, float rho) {
    float dx = Q.x - P.x, dy = Q.y - P.y, dz = Q.z - P.z;
    float q = ((dx * dx) + (dy * dy)) + (dz * dz);
    if (!(q > Fb(0x358637BDu))) return false;
    float L = miyura::sqrt_f32(q);
    float e = L - d0;
    if (!(e > 0.0f)) return false;
    float cap = rho * d0;
    float w = e * k;
    if ((L - w) > cap) w = L - cap;
    if (!(w > 0.0f)) return false;
    float h = w * 0.5f;
    float tau = h / L;
    V3 c{tau * dx, tau * dy, tau * dz};
    P = V3{P.x + c.x, P.y + c.y, P.z + c.z};
    Q = V3{Q.x - c.x, Q.y - c.y, Q.z - c.z};
    return true;
}
std::vector<V3> oracle_x2(std::vector<V3> p, const Geo& g, const Blk& b, const std::vector<char>& skip = {}, int mode = 0,
                          const std::vector<uint32_t>* order = nullptr, std::vector<char>* touched_out = nullptr) {
    std::vector<char> touched(p.size(), 0);
    std::vector<uint32_t> offs;
    uint32_t o = 0;
    for (const Lk& l : b.links) {
        offs.push_back(o);
        o += l.pc;
    }
    for (uint32_t t = 0; t < b.iters; ++t) {
        std::vector<V3> snap;
        if (mode == 1) snap = p;
        for (uint32_t ii = 0; ii < b.links.size(); ++ii) {
            const uint32_t li = order ? (*order)[ii] : ii;
            const Lk& l = b.links[li];
            if (!skip.empty() && (skip[l.a] || skip[l.b])) continue;
            for (uint32_t m = 0; m < l.pc; ++m) {
                const uint32_t ja = g.flat[l.a] + l.fd + m, jb = g.flat[l.b] + l.fd + m;
                bool hit;
                if (mode == 1) {
                    V3 P = snap[ja], Q = snap[jb];
                    hit = oracle_pair(P, Q, l.d0_at(m), l.k, l.rho);
                    if (hit) {
                        p[ja] = V3{p[ja].x + (P.x - snap[ja].x), p[ja].y + (P.y - snap[ja].y), p[ja].z + (P.z - snap[ja].z)};
                        p[jb] = V3{p[jb].x + (Q.x - snap[jb].x), p[jb].y + (Q.y - snap[jb].y), p[jb].z + (Q.z - snap[jb].z)};
                    }
                } else {
                    hit = oracle_pair(p[ja], p[jb], l.d0_at(m), l.k, l.rho);
                }
                if (hit) touched[ja] = touched[jb] = 1;
            }
        }
    }
    for (size_t c = 0; c < g.flat.size(); ++c)
        for (uint32_t i = 1; i < g.N[c]; ++i) {
            const uint32_t j = g.flat[c] + i;
            if (touched[j]) p[j] = miyura::limit(p[j], p[j - 1], g.sx[c] * g.L[c]);
        }
    if (touched_out) *touched_out = touched;
    return p;
}
// 非根节点逐位比较
bool eq_nonroot(const std::vector<V3>& a, const std::vector<V3>& b, const Geo& g) {
    if (a.size() != b.size()) return false;
    for (size_t c = 0; c < g.flat.size(); ++c)
        for (uint32_t i = 1; i < g.N[c]; ++i)
            if (!same_bits(a[g.flat[c] + i], b[g.flat[c] + i])) return false;
    return true;
}

// 孪生对照：把 E 的当前快照载入 T，随后 E、T 步进同一帧。返回 (E 的 P3 记录, T 的 P3 记录, T 的 P2 记录=X2 之前位置)
struct Pair3 {
    std::vector<V3> e3, t3, tpre;
};
Pair3 twin_step(Rig& E, Rig& T, const FrameSpec& fs, const std::function<void(Frame&)>& tw = nullptr) {
    const Bytes snap = r3::save(E.p());
    CHECK_EQ(r3::load(T.p(), snap), MIYURA_OK);
    CHECK_EQ(T.step(fs, tw), MIYURA_OK);
    CHECK_EQ(E.step(fs, tw), MIYURA_OK);
    Pair3 r;
    r.e3 = E.rec(F_POSA);
    r.t3 = T.rec(F_POSA);
    r.tpre = T.rec(F_POSB);
    return r;
}
// 两个实例本步全部 P3 记录事件（按序）的位置池逐位相等
bool p3_pool_equal(Rig& A, Rig& B) {
    auto grab = [](Rig& R) {
        std::vector<uint32_t> v;
        for (uint32_t e = 0; e < R.tr.t.event_count; ++e) {
            const ExtTraceEvent& ev = R.tr.ev[e];
            if (ev.ext_id != F_POSA || ev.pos_count == 0) continue;
            v.push_back(ev.chain);
            v.push_back(ev.flags);
            for (uint32_t k = 0; k < ev.pos_count; ++k) v.push_back(fb(R.tr.pool[ev.pos_first + k]));
        }
        return v;
    };
    return grab(A) == grab(B);
}

}  // namespace

// ================================================================ 中性关闭逐位回归（含无作用连接）
TEST(cx2_1_neutral_bitwise_regression) {
    auto mk = [](int kind) {
        Setup s;
        r3::build_base_model(s.m);
        if (kind == 1) s.add_ext(X2, x2_params(blk(1, {})));
        if (kind == 2) s.add_ext(X2, x2_params(blk(16, {})));
        if (kind == 3)  // 全部静止距离 1.0e6f：连接存在但永不作用（同构）
            s.add_ext(X2, x2_params(blk(4, {mklk(0, 1, 1, 2, 0.5f, 1.2f, {1.0e6f, 1.0e6f}),
                                             mklk(0, 2, 1, 2, 0.5f, 1.2f, {1.0e6f, 1.0e6f}),
                                             mklk(1, 2, 1, 2, 0.5f, 1.2f, {1.0e6f, 1.0e6f})})));
        return s;
    };
    Setup a = mk(0), b = mk(1), c = mk(2), d = mk(3);
    Setup ha = a, hb = b, hc = c, hd = d;
    r3::tweak_hot(ha.m);
    r3::tweak_hot(hb.m);
    r3::tweak_hot(hc.m);
    r3::tweak_hot(hd.m);
    equiv_sequence({&a, &b, &c, &d}, {&ha, &hb, &hc, &hd}, 120);
}

// ================================================================ 平行链拉拢
TEST(cx2_2_parallel_pull) {
    {  // (A) 压缩构型：骨长修复为恒等
        Scene sc;
        sc.N = 2;
        sc.L = 1.0f;
        sc.roots = {V3{0.0f, 0.0f, 0.0f}, V3{0.2f, 0.0f, 0.0f}};
        sc.pose = {{V3{-1.0f, 0.0f, 0.0f}}, {V3{1.2f, 0.0f, 0.0f}}};
        Blk b = blk(1, {mklk(0, 1, 1, 1, 1.0f, 1.0f, {0.2f})});
        Setup su = mk_setup(sc, &b);
        su.m.chains[0].base_root_rotation = MiyuraVec3{0.0f, 3.14159274f, 0.0f};  // 基础根旋转绕 Y 轴 pi
        Rig E(std::move(su));
        if (!E.p()) return;
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        CHECK(std::fabs(pre[1].x + 1.0f) <= 1e-6f && std::fabs(pre[3].x - 1.2f) <= 1e-6f);
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> r = E.rec(F_POSA);
        CHECK(std::fabs(r[1].x) <= 1e-5f && std::fabs(r[1].y) <= 1e-5f && std::fabs(r[1].z) <= 1e-5f);
        CHECK(std::fabs(r[3].x - 0.2f) <= 1e-5f && std::fabs(r[3].y) <= 1e-5f && std::fabs(r[3].z) <= 1e-5f);
        const std::vector<V3> post = E.pos();
        CHECK(same_bits(post[0], pre[0]) && same_bits(post[2], pre[2]));  // 根节点不动
        const Geo g = geo_of(E);
        CHECK(eq_nonroot(r, oracle_x2(pre, g, b), g));
    }
    {  // (B) 一般横向拉动构型：骨长修复生效，夹具位置与 oracle 逐位一致
        Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{5.0f, 0.0f, 0.0f}}, 3, 1.0f);
        Blk b = blk(2, {mklk(0, 1, 1, 2, 0.75f, 1.5f, {0.4f, 0.5f})});
        Rig E(mk_setup(sc, &b));
        if (!E.p()) return;
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> r = E.rec(F_POSA);
        const Geo g = geo_of(E);
        std::vector<char> touched;
        const std::vector<V3> want = oracle_x2(pre, g, b, {}, 0, nullptr, &touched);
        CHECK(eq_nonroot(r, want, g));
        const std::vector<V3> post = E.pos();
        for (uint32_t j : {0u, 3u, 6u}) CHECK(same_bits(post[j], pre[j]));  // 根节点不动
        for (uint32_t i : {6u + 1u, 6u + 2u}) CHECK(same_bits(r[i], pre[i]));  // 未链接的链 2：位模式不变
        const float lim = 1.0f * 1.0f * (1.0f + 4.0f * kEpsU);
        for (uint32_t c = 0; c < 2; ++c)
            for (uint32_t i = 1; i < 3; ++i) {
                const uint32_t j = E.flat[c] + i;
                CHECK(touched[j] != 0);
                CHECK(dist(r[j], r[j - 1]) <= lim);
            }
        CHECK(!same_bits(r[1], pre[1]));  // 确有作用
    }
}

// ================================================================ 单对投影五情形逐位核对
TEST(cx2_3_single_pair_five_cases) {
    struct Case {
        V3 ra, rb, pa, pb;
        float d0, k, rho;
    };
    // 竖直压缩构型：根在内侧，节点在外侧（链 a 向下、链 b 向上），骨长修复为恒等；重合情形两链同根
    const V3 R0{0.0f, 0.0f, 0.0f}, R1{0.0f, 0.2f, 0.0f}, A1{0.0f, -1.0f, 0.0f}, B1{0.0f, 1.2f, 0.0f};
    const Case cases[5] = {
        {R0, R1, A1, B1, 1.0f, 0.5f, 2.0f},   // 间距 > d0
        {R0, R0, A1, A1, 0.3f, 1.0f, 1.0f},   // 重合
        {R0, R1, A1, B1, 5.0f, 1.0f, 1.0f},   // 间距 < d0
        {R0, R1, A1, B1, 0.0f, 0.25f, 1.0f},  // d0 = 0 焊接
        {R0, R1, A1, B1, 0.5f, 0.0f, 1.2f},   // k = 0、触及硬上限
    };
    for (int ci = 0; ci < 5; ++ci) {
        const Case& cs = cases[ci];
        Scene sc;
        sc.N = 2;
        sc.L = 1.0f;
        sc.roots = {cs.ra, cs.rb};
        sc.pose = {{cs.pa}, {cs.pb}};
        Blk b = blk(1, {mklk(0, 1, 1, 1, cs.k, cs.rho, {cs.d0})});
        Rig E(mk_setup(sc, &b));
        if (!E.p()) return;
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> r = E.rec(F_POSA);
        const Geo g = geo_of(E);
        const std::vector<V3> want = oracle_x2(pre, g, b);
        CHECK(eq_nonroot(r, want, g));
        CHECK(finite3(r[1]) && finite3(r[3]));
        if (ci == 1 || ci == 2) CHECK(eq_nonroot(r, pre, g));  // 无作用：位置不改写
        if (ci == 0 || ci == 3 || ci == 4) CHECK(!eq_nonroot(r, pre, g));
        if (ci == 3) {  // 一次迭代拉至中点
            const float L0 = dist(pre[1], pre[3]);
            CHECK(dist(r[1], r[3]) <= 4.0f * kEpsU * L0);
        }
        if (ci == 4) CHECK(dist(r[1], r[3]) <= 1.2f * 0.5f * (1.0f + 4.0f * kEpsU));
    }
}

// ================================================================ 环形 8 链裙摆
namespace {
Scene ring_scene() {
    const uint32_t C = 8;
    std::vector<V3> roots;
    for (uint32_t c = 0; c < C; ++c) {
        const double th = 6.283185307179586 * static_cast<double>(c) / static_cast<double>(C);
        roots.push_back(V3{static_cast<float>(0.5 * std::cos(th)), 0.0f, static_cast<float>(0.5 * std::sin(th))});
    }
    return hang(roots, 6, 0.1f);
}
Blk ring_blk(const Scene& sc, bool disabled = false) {
    const uint32_t C = 8;
    const uint32_t pairs[8][2] = {{0, 1}, {0, 7}, {1, 2}, {2, 3}, {3, 4}, {4, 5}, {5, 6}, {6, 7}};
    Blk b;
    b.iters = 4;
    for (auto& pr : pairs) {
        const V3 d{sc.roots[pr[1]].x - sc.roots[pr[0]].x, sc.roots[pr[1]].y - sc.roots[pr[0]].y,
                   sc.roots[pr[1]].z - sc.roots[pr[0]].z};
        const float chord = miyura::sqrt_f32(miyura::len2(d));
        b.links.push_back(mklk(pr[0], pr[1], 1, 5, 0.5f, 1.2f, std::vector<float>(5, disabled ? 1.0e6f : chord)));
    }
    (void)C;
    return b;
}
Setup ring_setup(const Scene& sc, const Blk* b) {
    Setup s = mk_setup(sc, b);
    for (auto& c : s.m.chains) c.gravity = 0.004f;
    return s;
}
FrameSpec ring_frame(const Scene& sc, int t) {
    FrameSpec fs;
    fs.dt = 1.0f;
    fs.force.resize(sc.roots.size());
    for (size_t c = 0; c < sc.roots.size(); ++c)
        for (uint32_t i = 1; i < sc.N; ++i) {
            const int a = (t * 5 + static_cast<int>(c) * 3 + static_cast<int>(i) * 2) % 7 - 3;
            const int bq = (t * 3 + static_cast<int>(c) * 5 + static_cast<int>(i)) % 5 - 2;
            fs.force[c].push_back(MiyuraVec3{0.01f * static_cast<float>(a), 0.0f, 0.01f * static_cast<float>(bq)});
        }
    return fs;
}
}  // namespace

TEST(cx2_4_ring_skirt_oracle_determinism_restore) {
    Scene sc = ring_scene();
    const Blk b = ring_blk(sc);
    const Blk bt = ring_blk(sc, true);
    Rig E(ring_setup(sc, &b)), T(ring_setup(sc, &bt)), E2(ring_setup(sc, &b)), E3(ring_setup(sc, &b));
    Setup us = ring_setup(sc, nullptr);
    Rig U(std::move(us));
    if (!E.p() || !T.p() || !E2.p() || !E3.p() || !U.p()) return;
    for (Rig* r : {&E, &T, &E2, &E3, &U}) r->prime(sc);
    const Geo g = geo_of(E, 0.1f);
    Bytes snap;
    uint32_t acted = 0;
    float gmax_u = 0.0f, gmax_e = 0.0f;
    for (int t = 1; t <= 24; ++t) {
        const FrameSpec fs = ring_frame(sc, t);
        Pair3 pr = twin_step(E, T, fs);
        // 孪生 T 的 P2 记录为 X2 之前的位置，oracle 逐位对照 E 的 P3 记录
        const std::vector<V3> want = oracle_x2(pr.tpre, g, b);
        CHECK(eq_nonroot(pr.e3, want, g));
        if (!eq_nonroot(pr.e3, pr.t3, g)) ++acted;
        CHECK_EQ(E2.step(fs), MIYURA_OK);
        CHECK(E2.out_bytes() == E.out_bytes());
        CHECK_EQ(U.step(fs), MIYURA_OK);
        if (t == 12) snap = r3::save(E.p());
        if (t > 12) {
            if (t == 13) {
                CHECK_EQ(r3::load(E3.p(), snap), MIYURA_OK);
            }
            CHECK_EQ(E3.step(fs), MIYURA_OK);
            CHECK(E3.out_bytes() == E.out_bytes());
        }
        // 缝隙 G(t)：仅记录，不设门限
        for (const Lk& l : b.links)
            for (uint32_t m = 0; m < l.pc; ++m) {
                const MiyuraVec3 pa = E.out.pos[E.flat[l.a] + l.fd + m], qa = E.out.pos[E.flat[l.b] + l.fd + m];
                const MiyuraVec3 pu = U.out.pos[U.flat[l.a] + l.fd + m], qu = U.out.pos[U.flat[l.b] + l.fd + m];
                gmax_e = std::max(gmax_e, dist(V3{pa.x, pa.y, pa.z}, V3{qa.x, qa.y, qa.z}));
                gmax_u = std::max(gmax_u, dist(V3{pu.x, pu.y, pu.z}, V3{qu.x, qu.y, qu.z}));
            }
    }
    CHECK(acted > 0u);
    CHECK(std::isfinite(gmax_e) && std::isfinite(gmax_u));
    CHECK(r3::state_eq(E.p(), E2.p()));
}

// ================================================================ 与碰撞 / 地面 / 铰链先后
namespace {
// 两平行链：a 根 (0,0,0)，b 根 (0.3,0,0)，N = 3，L = 1；节点 2 的位置可调
Scene par_scene(V3 a2, V3 b2) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.3f, 0.0f, 0.0f}}, 3, 1.0f);
    sc.pose[0][1] = a2;
    sc.pose[1][1] = b2;
    return sc;
}
}  // namespace

TEST(cx2_5_collision_ground_hinge_have_final_say) {
    const Blk b = blk(1, {mklk(0, 1, 2, 1, 1.0f, 1000.0f, {0.1f})});
    {  // 主球覆盖拉拢到位点：碰撞压过拉拢
        Scene sc = par_scene(V3{0.0f, -2.0f, 0.0f}, V3{0.3f, -2.0f, 0.0f});
        Setup s = mk_setup(sc, &b);
        MiyuraStaticCollider sph{};
        sph.type = MIYURA_COLLIDER_SPHERE;
        sph.bone_id_a = 7;
        sph.bone_id_b = MIYURA_BONE_ID_NONE;
        sph.radius = 0.05f;
        s.m.prim[0].push_back(sph);
        s.m.prim[1].push_back(sph);
        Rig E(std::move(s));
        if (!E.p()) return;
        E.bones.push_back(MiyuraBoneTransform{7u, mat_translate(0.15f, -2.0f, 0.0f)});
        E.prime(sc);
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const V3 c{0.15f, -2.0f, 0.0f};
        const float R = 0.05f + 0.02f;
        const std::vector<V3> p2 = E.rec(F_POSB);  // X2 之后、阶段 C 之前
        const std::vector<V3> p3 = E.rec(F_POSA);  // 阶段 C、D 之后
        CHECK(dist(p2[2 + 3], c) < R && dist(p2[2], c) < R);  // (i) 拉拢到位点位于球内
        // (ii)只在 P3（阶段 C、D 之后、阶段 E 之前）检查距离不小于 R - 1e-4f：阶段 E 的可能沿前驱指向该节点的
        // 方向按骨长重新写入位置，最终输出处不再做距离断言
        CHECK(dist(p3[5], c) >= R - 1e-4f && dist(p3[2], c) >= R - 1e-4f);
        const MiyuraVec3 fa = E.out.pos[2], fbp = E.out.pos[5];
        const float gap = dist(V3{fa.x, fa.y, fa.z}, V3{fbp.x, fbp.y, fbp.z});
        CHECK(gap > 0.1f && gap > 0.0f);  // (iii)
        CHECK(E.stats(-1).point_hits_primary > 0u);
    }
    {  // 保底地面投影：链 a 的地面略高于拉拢后的节点 2；未启用的孪生无命中
        Scene sc = par_scene(V3{0.6f, -1.8f, 0.0f}, V3{0.3f, -2.0f, 0.0f});
        const Blk b2 = blk(1, {mklk(0, 1, 2, 1, 1.0f, 1000.0f, {0.1f})});
        const Blk bt = disabled_twin(b2);
        Rig E(mk_setup(sc, &b2)), T(mk_setup(sc, &bt));
        if (!E.p() || !T.p()) return;
        auto tw = [](Frame& f) { f.ctl[0].ground_rect = {-10.0f, -10.0f, 20.0f, 20.0f, -1.86f, -1.86f}; };
        E.prime(sc, tw);
        T.prime(sc, tw);
        FrameSpec fs;
        CHECK_EQ(E.step(fs, tw), MIYURA_OK);
        CHECK_EQ(T.step(fs, tw), MIYURA_OK);
        CHECK(E.stats(0).ground_projection_hits >= 1u);
        CHECK_EQ(T.stats(0).ground_projection_hits, 0u);
        const std::vector<V3> p3 = E.rec(F_POSA);
        CHECK(p3[2].y < -1.82f);  // 拉拢后位于地面以下，阶段 E 保底投影接手
    }
    {  // 铰链限位：链 b 节点 2 的铰链区间极窄
        Scene sc = par_scene(V3{0.0f, -2.0f, 0.0f}, V3{0.3f, -2.0f, 0.0f});
        Setup s = mk_setup(sc, &b);
        s.m.nodes[1][1].hinge_min[0] = s.m.nodes[1][1].hinge_min[1] = -0.001f;
        s.m.nodes[1][1].hinge_max[0] = s.m.nodes[1][1].hinge_max[1] = 0.001f;
        Rig E(std::move(s));
        if (!E.p()) return;
        E.prime(sc);
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> p3 = E.rec(F_POSA);
        CHECK(p3[5].x < 0.25f);  // 拉拢后明显偏离竖直
        CHECK(E.stats(1).hinge_clamps >= 1u);
        CHECK(std::fabs(E.out.pos[5].x - 0.3f) < 0.01f);  // 最终输出被铰链拉回
    }
}

// ================================================================ 确定性、存档恢复与批量
namespace {
Setup base_x2_setup(bool with_x1, bool x1_first, bool with_x2, bool neutral_x1 = false, bool neutral_x2 = false) {
    Setup s;
    r3::build_base_model(s.m);
    s.m.chains[1].local_root_offset = MiyuraVec3{0.3f, 0.0f, 0.0f};
    s.m.chains[2].local_root_offset = MiyuraVec3{-0.2f, 0.0f, 0.0f};
    Params x1 = neutral_x1 ? r4::x1_block(r4::fill_n(r4::kT, 1.0f), r4::fill_n(r4::kT, 1.0f), r4::fill_n(r4::kT, 1.0f))
                           : r4::x1_block(r4::fill_n(r4::kT, 0.5f), r4::fill_n(r4::kT, 0.5f), r4::fill_n(r4::kT, 1.5f));
    Blk b = neutral_x2 ? blk(2, {}) : blk(3, {mklk(0, 1, 1, 2, 0.6f, 1.3f, {0.05f, 0.05f}), mklk(0, 2, 1, 2, 0.6f, 1.3f, {0.05f, 0.05f}),
                                              mklk(1, 2, 1, 2, 0.6f, 1.3f, {0.05f, 0.05f})});
    if (with_x1 && x1_first) s.add_ext(X1, x1);
    if (with_x2) s.add_ext(X2, x2_params(b));
    if (with_x1 && !x1_first) s.add_ext(X1, x1);
    return s;
}
// 驱动序列：预热、步进、重置、暂停、零步长、策略 2 多子步、存档读取
Bytes drive(MiyuraInstance* inst, const Model& m) {
    Bytes all;
    auto app = [&](const Bytes& b) { all.insert(all.end(), b.begin(), b.end()); };
    r4::warm(inst, m, 2);
    app(r4::step_n(inst, m, 6));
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
    app(r4::step_n(inst, m, 1, 0.0f));
    app(r3::advance_out(inst, m, 0, 5.0f / 64.0f, nullptr));
    app(r4::step_n(inst, m, 3));
    app(r3::read_out(inst, m));
    return all;
}
}  // namespace

TEST(cx2_6_determinism_restore_batch) {
    Setup s = base_x2_setup(false, false, true);
    {
        r3::Inst A(s.config()), B(s.config());
        CHECK(A.p && B.p);
        if (!A.p || !B.p) return;
        CHECK(drive(A.p, s.m) == drive(B.p, s.m));
        CHECK(r4::base_eq(A.p, B.p));
        Setup n = base_x2_setup(false, false, false);  // X2 确有作用
        r3::Inst C(n.config());
        CHECK(drive(C.p, n.m) != drive(r3::Inst(s.config()).p, s.m));
    }
    {  // 存档恢复续跑
        r3::Inst A(s.config()), B(s.config());
        r4::warm(A.p, s.m, 2);
        r4::step_n(A.p, s.m, 5);
        const Bytes snap = r3::save(A.p);
        const Bytes ra = r4::step_n(A.p, s.m, 6);
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        CHECK(r4::step_n(B.p, s.m, 6) == ra);
        CHECK(r4::base_eq(A.p, B.p));
    }
    {  // 4 实例批量与单步逐位一致
        r3::Inst I0(s.config()), I1(s.config()), I2(s.config()), I3(s.config()), R(s.config());
        MiyuraInstance* arr[4] = {I0.p, I1.p, I2.p, I3.p};
        for (auto* q : arr) r4::warm(q, s.m, 1);
        r4::warm(R.p, s.m, 1);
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
        for (auto* q : arr) CHECK(r4::base_eq(q, R.p));
    }
}

// ================================================================ 创建期校验与逐项定位
namespace {
// 5 链：c0 N=4（群组）、c1 N=3（单链顺序）、c2 N=3、c3 N=4、c4 N=3（均群组）
Setup val_setup(const Blk* b) {
    Setup s;
    const uint32_t Ns[5] = {4, 3, 3, 4, 3};
    for (uint32_t c = 0; c < 5; ++c) {
        s.m.add_chain(Ns[c], 0.1f);
        s.m.chains[c].compute_mode = (c == 1) ? MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY : MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    }
    s.m.finalize();
    if (b) s.add_ext(X2, x2_params(*b));
    return s;
}
Lk second_link() { return mklk(3, 4, 1, 2, 0.5f, 1.2f, {0.1f, 0.1f}); }
Lk good_link() { return mklk(0, 3, 1, 3, 0.5f, 1.2f, {0.1f, 0.1f, 0.1f}); }
}  // namespace

TEST(cx2_7_validation_table_and_locations) {
    auto expect = [&](const char* name, const Blk& b, MiyuraStatus st, uint32_t local, int32_t elem, int32_t chain) {
        Setup s = val_setup(&b);
        r4::Det d = r4::validate(s.config());
        MiyuraInstance* h = nullptr;
        const MiyuraStatus cr = miyura_create(&s.m.cfg, &h);
        if (h) miyura_destroy(h);
        ++tfw::checks();
        const bool ok = (st == MIYURA_OK) ? (d.st == MIYURA_OK && cr == MIYURA_OK)
                                          : (r4::loc_is(d, st, X2, local, elem, chain, -1) && cr == st);
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(name) + ": st=" + std::to_string(d.st) + " create=" + std::to_string(cr) + " field=" +
                                 tfw::hex32(d.d.field_code) + " el=" + std::to_string(d.d.element_index) + " ch=" +
                                 std::to_string(d.d.chain_index) + " nd=" + std::to_string(d.d.node_index));
    };
    const MiyuraStatus SZ = MIYURA_ERR_INVALID_STRUCT_SIZE, EN = MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, AR = MIYURA_ERR_INVALID_ARGUMENT,
                       TP = MIYURA_ERR_INVALID_TOPOLOGY_REF, LM = MIYURA_ERR_LIMIT_EXCEEDED, DM = MIYURA_ERR_INVALID_DOMAIN;
    {  // 合法基线与边界
        Setup s = val_setup(nullptr);
        s.add_ext(X2, x2_params(blk(1, {good_link()})));
        CHECK_EQ(r4::validate(s.config()).st, MIYURA_OK);
        Setup z = val_setup(nullptr);
        z.add_ext(X2, x2_params(blk(16, {})));
        CHECK_EQ(r4::validate(z.config()).st, MIYURA_OK);
        Setup e = val_setup(nullptr);
        Lk l = good_link();
        l.k = 1.0f;
        l.rho = 1000.0f;
        l.d0 = {1.0e6f, 0.0f, 1.0e6f};
        e.add_ext(X2, x2_params(blk(16, {l})));
        CHECK_EQ(r4::validate(e.config()).st, MIYURA_OK);
        Lk l0 = good_link();
        l0.k = 0.0f;
        l0.rho = 1.0f;
        Setup e0 = val_setup(nullptr);
        e0.add_ext(X2, x2_params(blk(1, {l0})));
        CHECK_EQ(r4::validate(e0.config()).st, MIYURA_OK);
    }
    {  // L1：params_bytes < 16；struct_size 与总长公式不符
        Setup s = val_setup(nullptr);
        s.add_ext(X2, Params{{12u, 1u, 0u}});
        CHECK(r4::loc_neg(r4::validate(s.config()), SZ, X2, 0x0001));
        Setup s2 = val_setup(nullptr);
        s2.add_ext(X2, Params{{16u, 1u, 0u, 0u}});
        const MiyuraInstanceConfig* c2 = s2.config();
        s2.ex[0].params_bytes = 15;  // 15 字节（非 4 的倍数）
        CHECK_EQ(r4::validate(c2).st, SZ);  // 框架 ② 先于 ⑨(h1)：首 4 字节 != params_bytes 一律拒收
        Blk b;
        b = blk(1, {good_link()});
        b.lc = 2;
        expect("link_count 2 with 1 record", b, SZ, 0x0001, -1, -1);
        b = blk(1, {good_link()});
        b.lc = 0xFFFFFFFFu;  // 64 位防回绕
        expect("link_count 0xFFFFFFFF", b, SZ, 0x0001, -1, -1);
    }
    {  // L2
        Lk l = good_link();
        l.kind = 1;
        expect("kind 1", blk(1, {good_link(), l}), EN, 0x0020, 1, -1);
        Lk r = good_link();
        r.rsv = 7;
        expect("reserved", blk(1, {r}), EN, 0x0021, 0, -1);
        Lk both = good_link();
        both.kind = 2;
        both.rsv = 1;
        expect("kind before reserved", blk(1, {both}), EN, 0x0020, 0, -1);
        expect("L2 before L3 (pc=0)", blk(1, {mklk(0, 3, 1, 0, 0.5f, 1.2f), l}), EN, 0x0020, 1, -1);
    }
    {  // L3
        Blk b = blk(1, {good_link()});
        b.tp = 4;
        expect("total_pair_count mismatch", b, AR, 0x0003, -1, -1);
        expect("pair_count 0", blk(1, {mklk(0, 3, 1, 0, 0.5f, 1.2f)}), AR, 0x0022, 0, -1);
        expect("first_depth 0", blk(1, {mklk(0, 3, 0, 1, 0.5f, 1.2f)}), AR, 0x0023, 0, -1);
        expect("chain_a > chain_b", blk(1, {good_link(), mklk(3, 2, 1, 1, 0.5f, 1.2f)}), AR, 0x0024, 1, -1);
        expect("duplicate key", blk(1, {mklk(0, 3, 1, 1, 0.5f, 1.2f), mklk(0, 3, 1, 1, 0.5f, 1.2f)}), AR, 0x0025, 1, -1);
        expect("descending key", blk(1, {mklk(0, 3, 1, 1, 0.5f, 1.2f), mklk(0, 2, 1, 1, 0.5f, 1.2f)}), AR, 0x0025, 1, -1);
        expect("depth overlap", blk(1, {mklk(0, 3, 1, 2, 0.5f, 1.2f), mklk(0, 3, 2, 1, 0.5f, 1.2f)}), AR, 0x0026, 1, -1);
        expect("adjacent depth ok", blk(1, {mklk(0, 3, 1, 2, 0.5f, 1.2f), mklk(0, 3, 3, 1, 0.5f, 1.2f)}), MIYURA_OK, 0, -1, -1);
    }
    {  // L4
        expect("chain_a out of range", blk(1, {mklk(9, 10, 1, 1, 0.5f, 1.2f)}), TP, 0x0030, 0, -1);
        expect("chain_a 0xFFFFFFFF", blk(1, {mklk(0xFFFFFFFFu, 0xFFFFFFFFu, 1, 1, 0.5f, 1.2f)}), TP, 0x0030, 0, -1);
        expect("chain_b out of range", blk(1, {good_link(), mklk(3, 9, 1, 1, 0.5f, 1.2f)}), TP, 0x0031, 1, -1);
        expect("chain_a == chain_b", blk(1, {mklk(2, 2, 1, 1, 0.5f, 1.2f)}), TP, 0x0032, 0, 2);
        expect("chain_a single pipeline", blk(1, {mklk(1, 2, 1, 1, 0.5f, 1.2f)}), TP, 0x0033, 0, 1);
        expect("chain_b single pipeline", blk(1, {mklk(0, 1, 1, 1, 0.5f, 1.2f)}), TP, 0x0034, 0, 1);
        expect("depth exceeds b only", blk(1, {mklk(0, 2, 1, 3, 0.5f, 1.2f)}), TP, 0x0035, 0, 2);
        expect("depth exceeds a only", blk(1, {mklk(2, 3, 1, 3, 0.5f, 1.2f)}), TP, 0x0035, 0, 2);
        expect("depth exceeds both", blk(1, {mklk(2, 4, 3, 1, 0.5f, 1.2f)}), TP, 0x0035, 0, 2);
        expect("ref order: link0 L4 before link1", blk(1, {mklk(0, 9, 1, 1, 0.5f, 1.2f), mklk(1, 2, 1, 1, 0.5f, 1.2f)}), TP, 0x0031,
               0, -1);
    }
    {  // L6 与优先级
        expect("iteration 0", blk(0, {good_link()}), DM, 0x0002, -1, -1);
        expect("iteration 17", blk(17, {good_link()}), DM, 0x0002, -1, -1);
        Lk k1 = second_link();
        k1.k = Fb(0x3F800347u);  // 1.0001f
        expect("stiffness 1.0001", blk(1, {good_link(), k1}), DM, 0x0040, 1, -1);
        Lk k2 = good_link();
        k2.k = -0.0f;
        expect("stiffness -0", blk(1, {k2}), DM, 0x0040, 0, -1);
        Lk k3 = good_link();
        k3.k = Fb(0x7FC00000u);
        expect("stiffness nan", blk(1, {k3}), DM, 0x0040, 0, -1);
        Lk r1 = good_link();
        r1.rho = 0.99f;
        expect("rho 0.99", blk(1, {r1}), DM, 0x0041, 0, -1);
        Lk r2 = good_link();
        r2.rho = Fb(0x447A0001u);
        expect("rho 1000+ulp", blk(1, {r2}), DM, 0x0041, 0, -1);
        Lk r3v = good_link();
        r3v.rho = Fb(0x7F800000u);
        expect("rho inf", blk(1, {r3v}), DM, 0x0041, 0, -1);
        Lk d1 = good_link();
        d1.d0 = {0.1f, Fb(0x7FC00000u), 0.1f};
        expect("rest nan idx1", blk(1, {d1}), DM, 0x0050, 1, -1);
        Lk d2 = good_link();
        d2.d0 = {0.1f, 0.1f, -0.0f};
        expect("rest -0 idx2", blk(1, {d2}), DM, 0x0050, 2, -1);
        Lk d3 = good_link();
        d3.d0 = {1.0e6f, 0.0f, Fb(0x49742401u)};  // 1.0e6f = 0x49742400，后继值拒收
        expect("rest 1e6+ulp idx2", blk(1, {d3}), DM, 0x0050, 2, -1);
        Lk d4 = good_link();
        d4.d0 = {1.0e6f, 0.0f, 1.0e6f};
        expect("rest 1e6 ok", blk(1, {d4}), MIYURA_OK, 0, -1, -1);
        Lk d5 = good_link();
        d5.d0 = {0.1f, 0.1f, Fb(0x7F800000u)};
        expect("rest +inf", blk(1, {d5}), DM, 0x0050, 2, -1);
        // 多错并存取首个
        Lk m1 = second_link();
        m1.k = 2.0f;
        m1.d0 = {Fb(0x7FC00000u), 0.1f};
        expect("iteration before stiffness", blk(0, {m1}), DM, 0x0002, -1, -1);
        expect("stiffness before rest", blk(1, {good_link(), m1}), DM, 0x0040, 1, -1);
        expect("L4 before L6", blk(0, {mklk(9, 10, 1, 1, 2.0f, 0.1f)}), TP, 0x0030, 0, -1);
    }
    {  // L5：link_count = 4097（需 30 链 × 12 节点的合法拓扑，使 L1–L4 全部通过）
        Setup s;
        for (uint32_t c = 0; c < 30; ++c) {
            s.m.add_chain(12, 0.1f);
            s.m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        }
        s.m.finalize();
        Blk b;
        b.iters = 2;
        for (uint32_t a = 0; a < 30 && b.links.size() < 4097; ++a)
            for (uint32_t c = a + 1; c < 30 && b.links.size() < 4097; ++c)
                for (uint32_t d = 1; d <= 11 && b.links.size() < 4097; ++d) b.links.push_back(mklk(a, c, d, 1, 0.5f, 1.2f, {0.1f}));
        CHECK_EQ(b.links.size(), 4097u);
        Setup s2 = s;
        s2.add_ext(X2, x2_params(b));
        CHECK(r4::loc_neg(r4::validate(s2.config()), LM, X2, 0x0004));
        b.links.pop_back();
        Setup s3 = s;
        s3.add_ext(X2, x2_params(b));
        CHECK_EQ(r4::validate(s3.config()).st, MIYURA_OK);
    }
    {  // L5：total_pair_count > 1048576（65 链 × 512 节点，2053 对 × 511 = 1049083）
        Setup s;
        for (uint32_t c = 0; c < 65; ++c) {
            s.m.add_chain(512, 0.1f);
            s.m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        }
        s.m.finalize();
        Blk b;
        b.iters = 1;
        for (uint32_t a = 0; a < 65 && b.links.size() < 2053; ++a)
            for (uint32_t c = a + 1; c < 65 && b.links.size() < 2053; ++c) b.links.push_back(mklk(a, c, 1, 511, 0.5f, 1.2f, {}));
        s.add_ext(X2, x2_params(b));
        CHECK(r4::loc_neg(r4::validate(s.config()), LM, X2, 0x0005));
    }
    {  // “group_mode_enabled == false 且 compute_mode == 0（AUTO）”不属群组管线
        Setup s;
        for (uint32_t c = 0; c < 2; ++c) s.m.add_chain(3, 0.1f);
        for (auto& c : s.m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        s.add_ext(X2, x2_params(blk(1, {mklk(0, 1, 1, 1, 0.5f, 1.2f)})));
        CHECK(r4::loc_is(r4::validate(s.config()), TP, X2, 0x0033, 0, 0, -1));
    }
}

// ================================================================ 管线准入规则
TEST(cx2_8_pipeline_admission) {
    {  // 引用 compute_mode = 1 链：拒收；全链 compute_mode = 2 且 group_mode_enabled == false：创建成功
        Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}}, 3, 1.0f);
        Blk b = blk(1, {mklk(0, 1, 1, 2, 1.0f, 1000.0f, {0.1f, 0.1f})});
        Setup s = mk_setup(sc, &b);
        s.add_ext(F_RECW, r3::blk4());
        Rig E(std::move(s));
        CHECK(E.p() != nullptr);
        if (!E.p()) return;
        CHECK(!E.p()->model.group_mode_enabled);
        CHECK(E.p()->model.chains[0].in_group && E.p()->model.chains[1].in_group);
        E.prime(sc);
        for (int i = 0; i < 3; ++i) {
            FrameSpec fs;
            CHECK_EQ(E.step(fs), MIYURA_OK);
            uint32_t p2 = 0;
            for (uint32_t e = 0; e < E.tr.t.event_count; ++e)
                if (E.tr.ev[e].point == PTP2 && E.tr.ev[e].ext_id == F_RECW) {
                    ++p2;
                    CHECK_EQ(E.tr.ev[e].chain, 0xFFFFFFFFu);
                }
            CHECK_EQ(p2, 1u);  // P2 每帧恰 1 次
        }
        // 迭代 1 次、与 oracle 一致（X2 每帧恰作用一轮）
        Rig F(mk_setup(sc, &b));
        F.prime(sc);
        const std::vector<V3> pre = F.pos();
        FrameSpec fs;
        CHECK_EQ(F.step(fs), MIYURA_OK);
        const Geo g = geo_of(F);
        CHECK(eq_nonroot(F.rec(F_POSA), oracle_x2(pre, g, b), g));
    }
    {  // group_mode_enabled == true：引用 compute_mode = 0（AUTO）链亦允许
        Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}}, 3, 1.0f);
        Blk b = blk(1, {mklk(0, 1, 1, 2, 1.0f, 1000.0f, {0.1f, 0.1f})});
        Setup s = mk_setup(sc, &b);
        for (auto& c : s.m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        s.m.chains[2].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;  // 触发 group_mode_enabled
        Rig E(std::move(s));
        CHECK(E.p() != nullptr);
        if (!E.p()) return;
        CHECK(E.p()->model.group_mode_enabled);
        CHECK(E.p()->model.chains[0].in_group && E.p()->model.chains[1].in_group);
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const Geo g = geo_of(E);
        CHECK(eq_nonroot(E.rec(F_POSA), oracle_x2(pre, g, b), g));
    }
}

// ================================================================ 重置连接跳过
TEST(cx2_9_reset_skips_links) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}}, 3, 1.0f);
    const Blk b = blk(1, {mklk(0, 1, 1, 2, 1.0f, 1000.0f, {0.1f, 0.1f})});
    const Blk bt = disabled_twin(b);
    Rig E(mk_setup(sc, &b)), T(mk_setup(sc, &bt));
    if (!E.p() || !T.p()) return;
    E.prime(sc);
    {
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
    }
    const Geo g = geo_of(E);
    for (int which = 0; which < 3; ++which) {  // 0：仅链 a；1：两链；2：仅链 b
        FrameSpec fs;
        fs.reset = {static_cast<uint8_t>(which != 2 ? 1 : 0), static_cast<uint8_t>(which != 0 ? 1 : 0)};
        Pair3 pr = twin_step(E, T, fs);
        CHECK(eq_nonroot(pr.e3, pr.t3, g));  // 重置帧：与未启用逐位一致
        CHECK(p3_pool_equal(E, T));
        FrameSpec n;
        Pair3 q = twin_step(E, T, n);  // 次帧恢复生效
        CHECK(!eq_nonroot(q.e3, q.t3, g));
        CHECK(eq_nonroot(q.e3, oracle_x2(q.tpre, g, b), g));
    }
    {  // 时间适配层瞬移：force_teleport_reset，以及父变换跳变（先有一次 advance_time 建立上一帧父变换）
        for (int which = 0; which < 2; ++which) {
            auto adv = [&](Rig& R, bool jump, bool force, uint32_t* subs) {
                R.tr.clear();
                FrameSpec fs;
                Frame f = R.frame(fs);
                if (jump) {
                    f.parents[0] = mat_translate(50.0f, 0.0f, 0.0f);
                    f.parents[1] = mat_translate(50.0f, 0.0f, 0.0f);
                }
                f.finalize();
                MiyuraTimeAdvanceInput a = r3::adv_of(f);
                a.force_teleport_reset = force ? 1 : 0;
                R.out.fill(0xAB);
                return miyura_advance_time(R.p(), 1.0f / 64.0f, &a, &R.out.out, subs);
            };
            uint32_t se = 0, st = 0;
            if (which == 1) CHECK_EQ(adv(E, false, false, &se), MIYURA_OK);  // 建立上一帧父变换（仅 E 推进，随后重载孪生）
            const Bytes snap = r3::save(E.p());
            CHECK_EQ(r3::load(T.p(), snap), MIYURA_OK);
            CHECK_EQ(adv(T, which == 1, which == 0, &st), MIYURA_OK);
            CHECK_EQ(adv(E, which == 1, which == 0, &se), MIYURA_OK);
            CHECK(se >= 1u && se == st);
            CHECK(p3_pool_equal(E, T));
            CHECK(E.out_bytes() == T.out_bytes());
            FrameSpec n;
            Pair3 q = twin_step(E, T, n);
            CHECK(!eq_nonroot(q.e3, q.t3, g));  // 次帧恢复
        }
    }
}

// ================================================================ 暂停与零步长
TEST(cx2_10_pause_and_zero_step) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}}, 3, 1.0f);
    const Blk b = blk(2, {mklk(0, 1, 1, 2, 1.0f, 1000.0f, {0.1f, 0.1f})});
    const Blk bt = disabled_twin(b);
    Rig E(mk_setup(sc, &b)), T(mk_setup(sc, &bt));
    if (!E.p() || !T.p()) return;
    E.prime(sc);
    {
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
    }
    for (int kind = 0; kind < 3; ++kind) {
        FrameSpec fs;
        if (kind == 0) fs.pause = 1;
        if (kind == 1) fs.dt = 0.0f;
        if (kind == 2) {  // 零步长重置放行帧（姿态列表重置）
            fs.dt = 0.0f;
            fs.reset = {2, 2};
            fs.pose = {{rpose(V3{0.0f, -1.0f, 0.0f}), rpose(V3{0.0f, -2.0f, 0.0f})},
                       {rpose(V3{0.5f, -1.0f, 0.0f}), rpose(V3{0.5f, -2.0f, 0.0f})}};
        }
        const Bytes snap = r3::save(E.p());
        CHECK_EQ(r3::load(T.p(), snap), MIYURA_OK);
        CHECK_EQ(T.step(fs), MIYURA_OK);
        CHECK_EQ(E.step(fs), MIYURA_OK);
        CHECK(E.out_bytes() == T.out_bytes());
        CHECK(base_area(E.p()) == base_area(T.p()));
        CHECK(p3_pool_equal(E, T));
    }
    FrameSpec n;  // 对照：正常步进二者不同
    Pair3 q = twin_step(E, T, n);
    CHECK(!eq_nonroot(q.e3, q.t3, geo_of(E)));
}

// ================================================================ Gauss–Seidel 次序
TEST(cx2_11_gauss_seidel_order) {
    {  // 三链链式连接 (0,1)、(1,2)
        Scene sc;
        sc.N = 2;
        sc.L = 10.0f;
        sc.roots = {V3{0.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{2.0f, 0.0f, 0.0f}};
        sc.pose = {{V3{0.0f, -1.0f, 0.0f}}, {V3{1.0f, -1.0f, 0.0f}}, {V3{2.0f, -1.0f, 0.0f}}};
        Blk b = blk(1, {mklk(0, 1, 1, 1, 1.0f, 1000.0f, {0.2f}), mklk(1, 2, 1, 1, 1.0f, 1000.0f, {0.2f})});
        Rig E(mk_setup(sc, &b));
        if (!E.p()) return;
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> r = E.rec(F_POSA);
        const Geo g = geo_of(E, 10.0f);
        CHECK(eq_nonroot(r, oracle_x2(pre, g, b, {}, 0), g));
        CHECK(!eq_nonroot(r, oracle_x2(pre, g, b, {}, 1), g));  // 异于 Jacobi
    }
    {  // 环形共享节点：严格按连接数组顺序
        Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 1.0f}, V3{0.0f, 0.0f, 1.0f}}, 3, 10.0f);
        sc.pose[0][1] = V3{0.0f, -2.0f, 0.0f};
        sc.pose[2][1] = V3{1.0f, -2.5f, 1.0f};
        Blk b = blk(2, {mklk(0, 1, 1, 2, 0.5f, 1.2f, {0.3f, 0.4f}), mklk(0, 3, 1, 2, 0.5f, 1.2f, {0.3f, 0.4f}),
                        mklk(1, 2, 1, 2, 0.5f, 1.2f, {0.3f, 0.4f}), mklk(2, 3, 1, 2, 0.5f, 1.2f, {0.3f, 0.4f})});
        Rig E(mk_setup(sc, &b));
        if (!E.p()) return;
        E.prime(sc);
        const std::vector<V3> pre = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        const std::vector<V3> r = E.rec(F_POSA);
        const Geo g = geo_of(E, 10.0f);
        CHECK(eq_nonroot(r, oracle_x2(pre, g, b), g));
        const std::vector<uint32_t> perm = {3, 2, 1, 0};
        CHECK(!eq_nonroot(r, oracle_x2(pre, g, b, {}, 0, &perm), g));  // 次序确有影响
        CHECK(!eq_nonroot(r, oracle_x2(pre, g, b, {}, 1), g));
    }
}

// ================================================================ 无作用帧零写入
TEST(cx2_12_no_effect_frame_writes_nothing) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}, V3{1.0f, 0.0f, 0.0f}, V3{1.5f, 0.0f, 0.0f}}, 4, 1.0f);
    const Blk b = blk(3, {mklk(0, 1, 1, 3, 0.5f, 1.2f, {0.5f, 0.5f, 0.5f}), mklk(1, 2, 1, 3, 0.5f, 1.2f, {0.5f, 0.5f, 0.5f}),
                          mklk(2, 3, 1, 3, 0.5f, 1.2f, {0.5f, 0.5f, 0.5f})});
    const Blk bt = disabled_twin(b);
    Rig E(mk_setup(sc, &b)), T(mk_setup(sc, &bt));
    if (!E.p() || !T.p()) return;
    E.prime(sc);
    const Geo g = geo_of(E);
    for (int t = 0; t < 4; ++t) {  // 全对 L <= d0（相等）：基础区与输出与未启用逐位一致
        FrameSpec fs;
        const Bytes snap = r3::save(E.p());
        CHECK_EQ(r3::load(T.p(), snap), MIYURA_OK);
        CHECK_EQ(T.step(fs), MIYURA_OK);
        CHECK_EQ(E.step(fs), MIYURA_OK);
        CHECK(E.out_bytes() == T.out_bytes());
        CHECK(base_area(E.p()) == base_area(T.p()));
        CHECK(p3_pool_equal(E, T));
    }
    {  // 拉开链 1 的一对：自该帧起产生差异
        FrameSpec fs;
        fs.force.resize(4);
        fs.force[1] = {MiyuraVec3{0.2f, 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.0f, 0.0f}};
        Pair3 q = twin_step(E, T, fs);
        CHECK(!eq_nonroot(q.e3, q.t3, g));
        CHECK(eq_nonroot(q.e3, oracle_x2(q.tpre, g, b), g));
    }
}

// ================================================================ 零长度、焊接与硬上限
TEST(cx2_13_degenerate_weld_and_cap) {
    auto run = [&](V3 ra, V3 rb, V3 pa, V3 pb, const Blk& b, std::vector<V3>* pre_out, std::vector<V3>* r_out, Geo* g_out) {
        Scene sc;
        sc.N = 2;
        sc.L = 1.0f;
        sc.roots = {ra, rb};
        sc.pose = {{pa}, {pb}};
        Rig E(mk_setup(sc, &b));
        if (!E.p()) return false;
        E.prime(sc);
        *pre_out = E.pos();
        FrameSpec fs;
        CHECK_EQ(E.step(fs), MIYURA_OK);
        *r_out = E.rec(F_POSA);
        *g_out = geo_of(E);
        return true;
    };
    const V3 R0{0.0f, 0.0f, 0.0f}, R1{0.0f, 0.2f, 0.0f}, A1{0.0f, -1.0f, 0.0f}, B1{0.0f, 1.2f, 0.0f};
    std::vector<V3> pre, r;
    Geo g;
    {  // 重合节点：无 NaN、不写位置（含 d0 = 0、多次迭代）
        Blk b = blk(4, {mklk(0, 1, 1, 1, 1.0f, 1.0f, {0.0f})});
        if (!run(R0, R0, A1, A1, b, &pre, &r, &g)) return;
        CHECK(eq_nonroot(r, pre, g) && finite3(r[1]) && finite3(r[3]));
    }
    {  // d0 = 0，k = 1：一次迭代拉至中点（无骨长拉伸干扰的压缩构型）
        Blk b = blk(1, {mklk(0, 1, 1, 1, 1.0f, 1.0f, {0.0f})});
        if (!run(R0, R1, A1, B1, b, &pre, &r, &g)) return;
        CHECK(eq_nonroot(r, oracle_x2(pre, g, b), g));
        CHECK(dist(r[1], r[3]) <= 4.0f * kEpsU * dist(pre[1], pre[3]));
    }
    {  // k = 0、rho = 1.2：硬上限
        Blk b = blk(1, {mklk(0, 1, 1, 1, 0.0f, 1.2f, {0.5f})});
        if (!run(R0, R1, A1, B1, b, &pre, &r, &g)) return;
        CHECK(eq_nonroot(r, oracle_x2(pre, g, b), g));
        CHECK(dist(r[1], r[3]) <= 1.2f * 0.5f * (1.0f + 4.0f * kEpsU));
    }
}

// ================================================================ 仅触及节点骨长修复
TEST(cx2_14_repair_touched_only) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.6f, 0.0f, 0.0f}}, 4, 1.0f);
    const Blk b = blk(2, {mklk(0, 1, 2, 1, 1.0f, 1000.0f, {0.1f})});  // 仅深度 2
    const Blk bt = disabled_twin(b);
    Rig E(mk_setup(sc, &b)), T(mk_setup(sc, &bt));
    if (!E.p() || !T.p()) return;
    E.prime(sc);
    T.prime(sc);
    FrameSpec fs;
    Pair3 q = twin_step(E, T, fs);
    const Geo g = geo_of(E);
    CHECK(eq_nonroot(q.e3, oracle_x2(q.tpre, g, b), g));
    const float lim = 1.0f * (1.0f + 4.0f * kEpsU);
    for (uint32_t c = 0; c < 2; ++c) {
        const uint32_t j2 = E.flat[c] + 2;
        CHECK(dist(q.e3[j2], q.e3[j2 - 1]) <= lim);
        CHECK(!same_bits(q.e3[j2], q.t3[j2]));
        for (uint32_t i : {1u, 3u}) CHECK(same_bits(q.e3[E.flat[c] + i], q.t3[E.flat[c] + i]));  // 未触及节点位模式与未启用一致
    }
    // 注：当前核心帧校验要求 scale 恒为 (1,1,1)（frame.cpp），s_x != 1 的路径不可由公共 ABI 到达；X2 取 s_x 经 ext_util 与核心同源。
}

// ================================================================ 预热一致与不应用重置跳过
TEST(cx2_15_warmup_consistency) {
    Scene sc = hang({V3{0.0f, 0.0f, 0.0f}, V3{0.5f, 0.0f, 0.0f}}, 3, 1.0f);
    const Blk b = blk(2, {mklk(0, 1, 1, 2, 1.0f, 1000.0f, {0.1f, 0.1f})});
    auto mk = [&]() {
        Setup s = mk_setup(sc, &b, false);
        s.add_ext(F_RECW, r3::blk4());
        for (auto& c : s.m.chains) c.gravity = 0.004f;
        return s;
    };
    Rig D(mk()), I(mk());
    if (!D.p() || !I.p()) return;
    CHECK_EQ(miyura_set_deferred_warmup(D.p(), 3), MIYURA_OK);
    {
        FrameSpec fs;
        I.tr.clear();
        Frame f = I.frame(fs);
        MiyuraWarmupInput w = warm_input(f);
        CHECK_EQ(miyura_warmup(I.p(), &w, 3, nullptr), MIYURA_OK);
        uint32_t wp2 = 0;
        for (uint32_t e = 0; e < I.tr.t.event_count; ++e)
            if (I.tr.ev[e].point == PTP2 && I.tr.ev[e].ext_id == F_RECW) {
                CHECK((I.tr.ev[e].flags & 1u) != 0u);
                ++wp2;
            }
        CHECK_EQ(wp2, 3u);  // 立即预热每轮恰调用 P2 一次
    }
    FrameSpec fs;
    CHECK_EQ(I.step(fs), MIYURA_OK);
    CHECK_EQ(D.step(fs), MIYURA_OK);
    uint32_t wp2 = 0, np2 = 0;
    for (uint32_t e = 0; e < D.tr.t.event_count; ++e)
        if (D.tr.ev[e].point == PTP2 && D.tr.ev[e].ext_id == F_RECW) ((D.tr.ev[e].flags & 1u) ? wp2 : np2)++;
    CHECK_EQ(wp2, 3u);
    CHECK_EQ(np2, 1u);
    CHECK(D.out_bytes() == I.out_bytes());
    CHECK(r3::state_eq(D.p(), I.p()));
    // 预热轮确实应用了拉拢（不被重置跳过）：与无 X2 的同构实例不同
    Setup n = mk_setup(sc, nullptr, false);
    n.add_ext(F_RECW, r3::blk4());
    for (auto& c : n.m.chains) c.gravity = 0.004f;
    Rig N(std::move(n));
    {
        FrameSpec f0;
        Frame f = N.frame(f0);
        MiyuraWarmupInput w = warm_input(f);
        CHECK_EQ(miyura_warmup(N.p(), &w, 3, nullptr), MIYURA_OK);
        Rig W(mk());
        Frame f2 = W.frame(f0);
        MiyuraWarmupInput w2 = warm_input(f2);
        CHECK_EQ(miyura_warmup(W.p(), &w2, 3, nullptr), MIYURA_OK);
        bool diff = false;
        const std::vector<V3> pa = N.pos(), pb = W.pos();
        for (size_t j = 0; j < pa.size(); ++j)
            if (!same_bits(pa[j], pb[j])) diff = true;
        CHECK(diff);
    }
}

// ================================================================ 与 X1 联合及顺序无关
TEST(cx2_16_joint_with_x1_order_independent) {
    Setup a = base_x2_setup(true, true, true), b = base_x2_setup(true, false, true);
    r3::Inst A(a.config()), B(b.config());
    CHECK(A.p && B.p);
    if (!A.p || !B.p) return;
    CHECK(drive(A.p, a.m) == drive(B.p, b.m));
    CHECK_EQ(A.p->state_bytes, B.p->state_bytes);
    CHECK(std::memcmp(A.p->state, B.p->state, A.p->state_bytes) == 0);
    {  // 重复运行逐位一致
        r3::Inst C(a.config());
        r3::Inst D(a.config());
        CHECK(drive(C.p, a.m) == drive(D.p, a.m));
        CHECK(r4::base_eq(C.p, D.p));
    }
    {  // 存档恢复续跑
        r3::Inst C(a.config()), D(a.config());
        r4::warm(C.p, a.m, 2);
        r4::step_n(C.p, a.m, 5);
        const Bytes snap = r3::save(C.p);
        const Bytes rc = r4::step_n(C.p, a.m, 6);
        CHECK_EQ(r3::load(D.p, snap), MIYURA_OK);
        CHECK(r4::step_n(D.p, a.m, 6) == rc);
        CHECK(r4::base_eq(C.p, D.p));
    }
    {  // 两个扩展均确有作用：与仅 X1、仅 X2 不同
        Setup x1o = base_x2_setup(true, true, false), x2o = base_x2_setup(false, true, true);
        r3::Inst P(x1o.config()), Q(x2o.config()), R(a.config());
        CHECK(drive(R.p, a.m) != drive(P.p, x1o.m));
        CHECK(drive(R.p, a.m) != drive(r3::Inst(x2o.config()).p, x2o.m));
        (void)Q;
    }
}

TEST(cx1_10_x1_x2_joint_enable) {
    // X1 + X2 联合。排列无关已由验证；此处补中性等价与分项等价
    Setup a = base_x2_setup(true, true, true), b = base_x2_setup(true, false, true);
    {
        r3::Inst A(a.config()), B(b.config());
        CHECK(drive(A.p, a.m) == drive(B.p, b.m));
        CHECK(std::memcmp(A.p->state, B.p->state, A.p->state_bytes) == 0);
    }
    {  // 中性 X2 + 非中性 X1 == 仅 X1
        Setup n2 = base_x2_setup(true, true, true, false, true), x1o = base_x2_setup(true, true, false);
        r3::Inst P(n2.config()), Q(x1o.config());
        CHECK(drive(P.p, n2.m) == drive(Q.p, x1o.m));
        CHECK(r4::base_eq(P.p, Q.p));
    }
    {  // 中性 X1 + 非中性 X2 == 仅 X2
        Setup n1 = base_x2_setup(true, true, true, true, false), x2o = base_x2_setup(false, true, true);
        r3::Inst P(n1.config()), Q(x2o.config());
        CHECK(drive(P.p, n1.m) == drive(Q.p, x2o.m));
        CHECK(r4::base_eq(P.p, Q.p));
    }
}

// ================================================================ 快照拓扑兼容与热更新
namespace {
size_t find_sgex(const Bytes& b) {
    for (size_t i = 128; i + 4 <= b.size(); ++i)
        if (std::memcmp(b.data() + i, "SGEX", 4) == 0) return i;
    return 0;
}
Setup s17(const Blk& b) {
    Setup s;
    for (uint32_t c = 0; c < 3; ++c) {
        s.m.add_chain(4, 0.1f);
        s.m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        s.m.chains[c].local_root_offset = MiyuraVec3{0.2f * static_cast<float>(c), 0.0f, 0.0f};
    }
    s.m.finalize();
    s.add_ext(X2, x2_params(b));
    return s;
}
Blk b17() {
    return blk(3, {mklk(0, 1, 1, 3, 0.5f, 1.2f, {0.1f, 0.2f, 0.3f}), mklk(1, 2, 1, 3, 0.5f, 1.2f, {0.1f, 0.2f, 0.3f})});
}
void run_n(MiyuraInstance* inst, const Model& m, int n) {
    for (int i = 0; i < n; ++i) {
        Output o(total_nodes(m), total_terminals(m));
        FrameSpec fs;
        CHECK_EQ(step_spec(inst, m, fs, &o), MIYURA_OK);
    }
}
}  // namespace

TEST(cx2_17_snapshot_topology_compat_and_hot_update) {
    Blk base = b17();
    Setup s = s17(base);
    r3::Inst A(s.config());
    CHECK(A.p != nullptr);
    if (!A.p) return;
    run_n(A.p, s.m, 4);
    const Bytes snap = r3::save(A.p);
    const size_t sg = find_sgex(snap);
    CHECK(sg != 0u);
    if (sg) {  // 扩展区含条目 (2, 1, 0)
        CHECK_EQ(r3::rd32(snap, sg + 4), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 8), 2u);
        CHECK_EQ(r3::rd32(snap, sg + 12), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 16), 0u);
    }
    // (1) 仅热字段不同：加载成功
    auto load_ok = [&](const Blk& nb) {
        Setup t = s17(nb);
        r3::Inst B(t.config());
        CHECK(B.p != nullptr);
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        MiyuraDigestSet da = r3::digests(A.p), db = r3::digests(B.p);
        CHECK(r3::digest_eq(da.config_topology_digest, db.config_topology_digest));
        CHECK(!r3::digest_eq(da.params_digest, db.params_digest));
        run_n(B.p, t.m, 1);
    };
    {
        Blk n = base;
        n.links[0].d0[1] = Fb(fb(n.links[0].d0[1]) + 1u);  // 1 ULP
        load_ok(n);
        n = base;
        n.iters = 5;
        load_ok(n);
        n = base;
        n.links[1].k = 0.75f;
        load_ok(n);
        n = base;
        n.links[0].rho = 1.5f;
        load_ok(n);
    }
    // 热更新：热字段成功，旧快照持续可加载；非法热字段被拒且摘要不变；拓扑字段被 ⑨(j) 拒收
    {
        Blk n = base;
        n.iters = 7;
        n.links[0].k = 0.9f;
        n.links[1].d0[2] = 0.25f;
        Setup s3 = s17(n);
        MiyuraDigestSet d0 = r3::digests(A.p);
        CHECK_EQ(miyura_update_params(A.p, s3.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = r3::digests(A.p);
        CHECK(r3::digest_eq(d0.config_topology_digest, d1.config_topology_digest));
        CHECK(!r3::digest_eq(d0.config_ext_digest, d1.config_ext_digest));
        CHECK_EQ(r3::load(A.p, snap), MIYURA_OK);
        run_n(A.p, s.m, 2);
        Blk bad = n;
        bad.links[1].k = -0.0f;
        Setup sb = s17(bad);
        MiyuraErrorDetail ed = r3::sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, sb.config(), &ed), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(ed.field_code, (X2 << 16) | 0x0040u);
        CHECK_EQ(ed.element_index, 1);
        MiyuraDigestSet d2 = r3::digests(A.p);
        CHECK(std::memcmp(&d1, &d2, sizeof d1) == 0);
        // 拓扑字段变化
        std::vector<Blk> tops;
        Blk t1 = n;
        t1.links.pop_back();
        tops.push_back(t1);  // link_count / total_pair_count
        Blk t2 = n;
        t2.links[1].a = 0;
        t2.links[1].b = 2;
        tops.push_back(t2);  // chain_a/chain_b
        Blk t3 = n;
        t3.links[0].fd = 2;
        t3.links[0].pc = 2;
        t3.links[0].d0 = {0.1f, 0.2f};
        t3.links[1].d0 = {0.1f, 0.2f, 0.3f};
        tops.push_back(t3);  // first_depth/pair_count 变化
        for (const Blk& tb : tops) {
            Setup st = s17(tb);
            ed = r3::sentinel_detail();
            const MiyuraStatus us = miyura_update_params(A.p, st.config(), &ed);
            CHECK(us != MIYURA_OK);
            CHECK_EQ(ed.stage, 9u);
            CHECK_EQ(ed.substage, 10u);
            CHECK_EQ(ed.field_code, (X2 << 16) | 0x7FFFu);
            CHECK_EQ(ed.item_index, 0);
        }
        CHECK(std::memcmp(&d1, &d2, sizeof d1) == 0);
    }
    // (2) 拓扑不同、未启用 X2、篡改 SGEX 条目
    {
        Blk n = base;
        n.links[0].fd = 2;
        n.links[0].pc = 2;
        n.links[0].d0 = {0.1f, 0.2f};
        n.links[1].d0 = {0.1f, 0.2f, 0.3f};
        Setup t = s17(n);
        r3::Inst C(t.config());
        CHECK_EQ(r3::load(C.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        Blk n2 = base;
        n2.links.pop_back();
        Setup t2 = s17(n2);
        r3::Inst C2(t2.config());
        CHECK_EQ(r3::load(C2.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        Setup sn;
        sn.m = s.m;
        r3::Inst N(sn.config());
        CHECK_EQ(r3::load(N.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        if (sg) {
            Bytes tb = snap;
            r3::wr32(tb, sg + 16, 4u);
            r3::fix_checksum(tb);
            r3::Inst D(s.config());
            CHECK_EQ(r3::load(D.p, tb), MIYURA_ERR_INVALID_STATE_BLOB);
        }
    }
    {  // 版本清单含 {2,1} 且升序
        MiyuraVersionInfo v{};
        v.struct_size = sizeof v;
        CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
        bool has = false;
        for (uint32_t i = 0; i < v.supported_extension_count; ++i) {
            if (v.supported_extensions[i].extension_id == 2u && v.supported_extensions[i].version == 1u) has = true;
            if (i > 0) CHECK(miyura_ext_order_ok(v.supported_extensions[i - 1], v.supported_extensions[i]));
        }
        CHECK(has);
    }
}

// ================================================================ 拓扑投影长度与中性/拒收补充
TEST(cx2_topology_projection_bytes) {
    // 12 + 24 * L 字节：由摘要对拓扑字段变化敏感、对热字段不敏感间接验证；此处直接调用描述符
    const miyura::ext::ExtDescriptor* d = miyura::ext::find(2);
    CHECK(d != nullptr);
    if (!d) return;
    CHECK_EQ(d->id, 2u);
    CHECK_EQ(d->version, 1u);
    CHECK_EQ(d->intro_minor, 1u);
    CHECK_EQ(d->profile_mask, 1u);
    CHECK(d->state_class == miyura::ext::StateClass::N);
    CHECK_EQ(d->point_mask, 1u << miyura::ext::PT_P2);
    CHECK_EQ(d->whole_instance_mask, 1u << miyura::ext::PT_P2);
    CHECK_EQ(d->table_order[miyura::ext::PT_P2], 2u);
    Blk b = b17();
    Params p = x2_params(b);
    CHECK_EQ(d->topology_bytes(reinterpret_cast<const uint8_t*>(p.data()), p.bytes()), 12u + 24u * 2u);
    std::vector<uint8_t> out(12 + 24 * 2, 0xEE);
    d->write_topology(reinterpret_cast<const uint8_t*>(p.data()), p.bytes(), out.data());
    uint32_t w[3 + 12];
    std::memcpy(w, out.data(), sizeof w);
    CHECK_EQ(w[0], p.w[0]);
    CHECK_EQ(w[1], 2u);
    CHECK_EQ(w[2], 6u);
    CHECK_EQ(w[3], 0u);
    CHECK_EQ(w[4], 1u);
    CHECK_EQ(w[5], 1u);
    CHECK_EQ(w[6], 3u);
    CHECK_EQ(w[7], 0u);
    CHECK_EQ(w[8], 0u);
    CHECK_EQ(w[9], 1u);
    CHECK_EQ(w[10], 2u);
    CHECK_EQ(d->state_bytes(nullptr, reinterpret_cast<const uint8_t*>(p.data()), p.bytes()), 0u);
}

// ================================================================ 零堆分配
TEST(cx2_alloc_zero_heap_in_hot_paths) {
    Setup s = base_x2_setup(false, false, true);
    Setup hot = base_x2_setup(false, false, true);
    r3::tweak_hot(hot.m);
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    Frame f = r3::mkframe(s.m, 1, 1.0f);
    Frame wf = r3::mkframe(s.m, 0, 1.0f);
    MiyuraWarmupInput wi = warm_input(wf);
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
