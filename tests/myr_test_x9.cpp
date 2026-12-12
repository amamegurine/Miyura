// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参考值：测试侧按独立编码的 oracle（四则运算 + 核心正确舍入 sqrt，limit 取核心），
// 输入取自“未启用 X9 的孪生实例”在 P3 夹具（0x80000025，排在 X9 之后）所见的阶段 D 后位置，故阶段 A–D 全部行为自动一致。
#include <cmath>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "myr_x78_common.h"

using namespace x78;
using miyura::V3;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t REC_P3 = 0x80000025u;   // 位置记录夹具：参数块 {8, point}
constexpr uint32_t REC_SEQ = 0x80000021u;  // 全 12 点调用序列记录夹具
constexpr uint32_t PT_P3_V = 8u;           // miyura::ext::PT_P3
constexpr uint32_t SUB_H = 8u, SUB_J = 10u;

bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }

// ---------------------------------------------------------------- 参数块
struct X9C {
    uint32_t gm = 0, cm = 0, fd = 1, flags = 0;
    float rs = 1.0f;
};
Params x9_params(const std::vector<X9C>& v, uint32_t iters = 1, float k = 1.0f, int64_t ss = -1, int64_t count = -1) {
    Params p;
    p.w.push_back(ss >= 0 ? static_cast<uint32_t>(ss) : static_cast<uint32_t>(16 + 20 * v.size()));
    p.w.push_back(count >= 0 ? static_cast<uint32_t>(count) : static_cast<uint32_t>(v.size()));
    p.w.push_back(iters);
    p.w.push_back(fb(k));
    for (const X9C& c : v) {
        p.w.push_back(c.gm);
        p.w.push_back(c.cm);
        p.w.push_back(c.fd);
        p.w.push_back(c.flags);
        p.w.push_back(fb(c.rs));
    }
    return p;
}
Params x9_bits(const std::vector<X9C>& v, uint32_t iters, uint32_t kbits) {
    Params p = x9_params(v, iters, 0.0f);
    p.w[3] = kbits;
    return p;
}
Params x9_rs_bits(std::vector<X9C> v, size_t c, uint32_t bits) {
    Params p = x9_params(v);
    p.w[4 + 5 * c + 4] = bits;
    return p;
}

// ---------------------------------------------------------------- 场景
struct CSpec {
    uint32_t N = 2;
    float L = 3.0f;
    std::vector<float> r, w;  // 下标 i-1 对应节点 i
    V3 root{0.0f, 0.0f, 0.0f};
    std::vector<V3> pos;      // 节点 1.. 的初始位置（世界 = 父单位阵）
    uint8_t cmode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    int32_t target = -1;
    float rot[3] = {0.0f, 0.0f, -1.5707964f};  // base_root_rotation：骨轴 +X 的朝向（缺省朝 -Y）
};
// 令链骨轴朝向 '+x' '+y' '-y' '+z' '-z'（节点沿该轴排布时铰链角为 0，阶段 E 不触发盒形夹紧）
CSpec ax(CSpec c, const char* a) {
    const float h = 1.5707964f;
    float r[3] = {0.0f, 0.0f, 0.0f};
    if (a[1] == 'y') r[2] = (a[0] == '+') ? h : -h;
    if (a[1] == 'z') r[1] = (a[0] == '+') ? -h : h;
    for (int i = 0; i < 3; ++i) c.rot[i] = r[i];
    return c;
}
CSpec mk(V3 root, std::vector<V3> pos, float r, float w, float L = 3.0f, uint8_t cmode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED) {
    CSpec c;
    c.N = static_cast<uint32_t>(pos.size()) + 1;
    c.L = L;
    c.root = root;
    c.pos = std::move(pos);
    c.r.assign(c.N - 1, r);
    c.w.assign(c.N - 1, w);
    c.cmode = cmode;
    return c;
}

Setup make_setup(const std::vector<CSpec>& cs, const Params* x9, bool rec = true) {
    Setup s;
    for (size_t c = 0; c < cs.size(); ++c) {
        s.m.add_chain(cs[c].N, cs[c].L);
        MiyuraChainDesc& ch = s.m.chains[c];
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        ch.wetness = 0.0f;
        ch.chain_friction = 0.0f;
        ch.compute_mode = cs[c].cmode;
        ch.target_chain_index = cs[c].target;
        ch.base_root_rotation = MiyuraVec3{cs[c].rot[0], cs[c].rot[1], cs[c].rot[2]};
        ch.local_root_offset = MiyuraVec3{cs[c].root.x, cs[c].root.y, cs[c].root.z};
        for (uint32_t i = 1; i < cs[c].N; ++i) {
            MiyuraNodeDesc& nd = s.m.nodes[c][i - 1];
            nd.rest_length = cs[c].L;
            nd.collision_radius = cs[c].r[i - 1];
            nd.weight = cs[c].w[i - 1];
        }
    }
    s.m.finalize();
    if (x9) s.add_ext(9, *x9);
    if (rec) s.add_ext(REC_P3, Params{{8u, PT_P3_V}});
    return s;
}

struct Tr {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Tr() : ev(8192), pool(65536) {
        t.events = ev.data();
        t.event_capacity = 8192;
        t.pool = pool.data();
        t.pool_capacity = 65536;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
    uint32_t count(uint32_t pt, uint32_t id) const {
        uint32_t n = 0;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (ev[i].point == pt && ev[i].ext_id == id) ++n;
        return n;
    }
    std::vector<float> p3() const {  // P3 夹具记录（链序、节点序）
        std::vector<float> r;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (ev[i].point == PT_P3_V && ev[i].ext_id == REC_P3)
                r.insert(r.end(), pool.begin() + ev[i].pos_first, pool.begin() + ev[i].pos_first + ev[i].pos_count);
        return r;
    }
};

struct Sim {
    Setup s;
    std::vector<CSpec> cs;
    std::unique_ptr<Inst> I;
    std::unique_ptr<Tr> tr;
    std::function<void(Frame&)> tweak;
    Sim(Setup s0, std::vector<CSpec> c0, std::function<void(Frame&)> tw = {}) : s(std::move(s0)), cs(std::move(c0)), tweak(std::move(tw)) {
        I.reset(new Inst(s.config()));
        tr.reset(new Tr());
        if (I->p) I->p->test_ext_trace = &tr->t;
    }
    bool ok() const { return I && I->p; }
    MiyuraInstance* p() const { return I->p; }
    Frame frame(const FrameSpec& fs) {
        Frame f = build_frame(s.m, completed(I->p) + 1, fs);
        if (tweak) tweak(f);
        f.finalize();
        return f;
    }
    MiyuraStatus step(const FrameSpec& fs, Output& o) {
        Frame f = frame(fs);
        o.fill(0xAB);
        return miyura_step(I->p, &f.in, &o.out);
    }
    Output mkout() const { return Output(total_nodes(s.m), 0); }
    void prime() {
        FrameSpec fs;
        fs.dt = 0.0f;
        fs.reset.assign(cs.size(), 2);
        for (const CSpec& c : cs) {
            std::vector<MiyuraResetPose> ps;
            for (const V3& q : c.pos) ps.push_back(rpose(q));
            fs.pose.push_back(ps);
        }
        Output o = mkout();
        CHECK_EQ(step(fs, o), MIYURA_OK);
    }
    MiyuraFrameStats stats(int32_t c) const {
        MiyuraFrameStats f{};
        f.struct_size = sizeof f;
        miyura_read_frame_stats(I->p, c, &f);
        return f;
    }
};

// ---------------------------------------------------------------- oracle（测试侧独立编码）
using Pos = std::vector<std::vector<V3>>;  // [链][节点]，节点 0 为根

bool o_hit(V3 a, V3 b, float R, V3* dp) {
    V3 d{a.x - b.x, a.y - b.y, a.z - b.z};
    float xx = d.x * d.x, yy = d.y * d.y, zz = d.z * d.z;
    float q = (xx + yy) + zz;
    float RR = R * R;
    if (q > miyura::k::EPS_GEOM && q < RR) {
        float km = (R / miyura::sqrt_f32(q)) - 1.0f;
        *dp = V3{km * d.x, km * d.y, km * d.z};
        return true;
    }
    return false;
}
float o_dot(V3 a, V3 b) { return ((a.x * b.x) + (a.y * b.y)) + (a.z * b.z); }
V3 o_sub(V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 o_axpy(V3 a, float t, V3 u) { return V3{a.x + (t * u.x), a.y + (t * u.y), a.z + (t * u.z)}; }
float o_clamp(float x, float lo, float hi) { return !(x >= lo) ? lo : (!(x <= hi) ? hi : x); }

struct OSeg {
    V3 Q, C;
    float tA, tB;
};
OSeg o_seg(V3 A0, V3 A1, V3 B0, V3 B1) {
    const float eps = miyura::k::EPS_GEOM;
    OSeg r{};
    V3 uA = o_sub(A1, A0), uB = o_sub(B1, B0);
    float qA = o_dot(uA, uA), qB = o_dot(uB, uB);
    if (qA <= eps && qB <= eps) return OSeg{A1, B1, 1.0f, 1.0f};
    if (qB <= eps) {
        float t = o_clamp(o_dot(o_sub(B1, A0), uA) / qA, 0.0f, 1.0f);
        return OSeg{o_axpy(A0, t, uA), B1, t, 1.0f};
    }
    if (qA <= eps) {
        float t = o_clamp(o_dot(o_sub(A1, B0), uB) / qB, 0.0f, 1.0f);
        return OSeg{A1, o_axpy(B0, t, uB), 1.0f, t};
    }
    float La = miyura::sqrt_f32(qA), Lb = miyura::sqrt_f32(qB);
    float ia = 1.0f / La, ib = 1.0f / Lb;
    V3 ah{ia * uA.x, ia * uA.y, ia * uA.z}, bh{ib * uB.x, ib * uB.y, ib * uB.z};
    V3 c{(uA.y * uB.z) - (uA.z * uB.y), (uA.z * uB.x) - (uA.x * uB.z), (uA.x * uB.y) - (uA.y * uB.x)};
    float qc = o_dot(c, c);
    float d = o_dot(ah, bh);
    float Delta = 1.0f - (d * d);
    float aD = Delta < 0.0f ? -Delta : Delta;
    if (qc > eps && aD > eps) {
        V3 r0 = o_sub(A0, B0);
        float ea = o_dot(r0, ah), eb = o_dot(r0, bh);
        float su = ((d * eb) - ea) / Delta, uu = (eb - (d * ea)) / Delta;
        float s, u, ut;
        if (!(su >= 0.0f)) {
            s = 0.0f;
            ut = eb;
        } else if (!(su <= La)) {
            s = La;
            ut = eb + (d * La);
        } else {
            s = su;
            ut = uu;
        }
        if (!(ut >= 0.0f)) {
            u = 0.0f;
            s = o_clamp(-ea, 0.0f, La);
        } else if (!(ut <= Lb)) {
            u = Lb;
            s = o_clamp((d * Lb) - ea, 0.0f, La);
        } else {
            u = ut;
        }
        r.tA = o_clamp(s / La, 0.0f, 1.0f);
        r.tB = o_clamp(u / Lb, 0.0f, 1.0f);
        r.Q = o_axpy(A0, s, ah);
        r.C = o_axpy(B0, u, bh);
        return r;
    }
    // 四端点回退
    auto pj = [&](V3 P, V3 X0, V3 dh, float len, V3* Y, float* pp) {
        float p = o_clamp(o_dot(o_sub(P, X0), dh), 0.0f, len);
        *Y = o_axpy(X0, p, dh);
        *pp = p;
        V3 e = o_sub(P, *Y);
        return o_dot(e, e);
    };
    V3 Y0, Y1, Y2, Y3;
    float u0, u1, s2, s3;
    float qk[4];
    qk[0] = pj(A0, B0, bh, Lb, &Y0, &u0);
    qk[1] = pj(A1, B0, bh, Lb, &Y1, &u1);
    qk[2] = pj(B0, A0, ah, La, &Y2, &s2);
    qk[3] = pj(B1, A0, ah, La, &Y3, &s3);
    V3 Qk[4] = {A0, A1, Y2, Y3}, Ck[4] = {Y0, Y1, B0, B1};
    float tA[4] = {0.0f, 1.0f, o_clamp(s2 / La, 0.0f, 1.0f), o_clamp(s3 / La, 0.0f, 1.0f)};
    float tB[4] = {o_clamp(u0 / Lb, 0.0f, 1.0f), o_clamp(u1 / Lb, 0.0f, 1.0f), 0.0f, 1.0f};
    int m = 0;
    for (int j = 1; j < 4; ++j)
        if (qk[j] < qk[m]) m = j;
    return OSeg{Qk[m], Ck[m], tA[m], tB[m]};
}

void oracle_x9(Pos& P, const std::vector<CSpec>& cs, const std::vector<X9C>& x, uint32_t iters, float kr, float sx,
               const std::vector<char>& rst = {}) {
    const size_t M = cs.size();
    if (x.empty() || kr == 0.0f) return;
    std::vector<std::vector<char>> T(M);
    for (size_t c = 0; c < M; ++c) T[c].assign(cs[c].N, 0);
    auto ing = [&](size_t c) { return cs[c].cmode == MIYURA_COMPUTE_MODE_GROUP_PREFERRED; };
    auto cand = [&](size_t a, size_t b) {
        return ing(a) && ing(b) && (x[a].gm & x[b].cm) != 0 && (x[b].gm & x[a].cm) != 0 && cs[b].target != static_cast<int32_t>(a) &&
               cs[a].target != static_cast<int32_t>(b);
    };
    auto rad = [&](size_t c, uint32_t i) { return x[c].rs == 1.0f ? cs[c].r[i - 1] : cs[c].r[i - 1] * x[c].rs; };
    for (uint32_t t = 0; t < iters; ++t)
        for (size_t a = 0; a + 1 < M; ++a)
            for (size_t b = a + 1; b < M; ++b) {
                if (!cand(a, b)) continue;
                if ((a < rst.size() && rst[a]) || (b < rst.size() && rst[b])) continue;
                for (uint32_t i = x[a].fd; i < cs[a].N; ++i)
                    for (uint32_t j = x[b].fd; j < cs[b].N; ++j) {
                        float R = rad(a, i) + rad(b, j);
                        V3 dp;
                        if (!o_hit(P[a][i], P[b][j], R, &dp)) continue;
                        if (kr != 1.0f) dp = V3{kr * dp.x, kr * dp.y, kr * dp.z};
                        float wA = cs[a].w[i - 1], wB = cs[b].w[j - 1];
                        float ws = wA + wB, aA = wB / ws, aB = wA / ws;
                        P[a][i] = V3{P[a][i].x + (aA * dp.x), P[a][i].y + (aA * dp.y), P[a][i].z + (aA * dp.z)};
                        P[b][j] = V3{P[b][j].x - (aB * dp.x), P[b][j].y - (aB * dp.y), P[b][j].z - (aB * dp.z)};
                        T[a][i] = 1;
                        T[b][j] = 1;
                    }
                if (!((x[a].flags & 1u) && (x[b].flags & 1u))) continue;
                for (uint32_t i = x[a].fd; i < cs[a].N; ++i)
                    for (uint32_t j = x[b].fd; j < cs[b].N; ++j) {
                        float R = rad(a, i) + rad(b, j);
                        OSeg sg = o_seg(P[a][i - 1], P[a][i], P[b][j - 1], P[b][j]);
                        V3 dp;
                        if (!o_hit(sg.Q, sg.C, R, &dp)) continue;
                        if (kr != 1.0f) dp = V3{kr * dp.x, kr * dp.y, kr * dp.z};
                        float wA = cs[a].w[i - 1], wB = cs[b].w[j - 1];
                        float ws = wA + wB, aA = wB / ws, aB = wA / ws;
                        V3 dA{aA * dp.x, aA * dp.y, aA * dp.z};
                        V3 dB{-(aB * dp.x), -(aB * dp.y), -(aB * dp.z)};
                        auto add = [](V3& p, V3 d) { p = V3{p.x + d.x, p.y + d.y, p.z + d.z}; };
                        auto sc = [](float s, V3 d) { return V3{s * d.x, s * d.y, s * d.z}; };
                        if (i == 1) {
                            add(P[a][1], dA);
                            T[a][1] = 1;
                        } else {
                            add(P[a][i - 1], sc(1.0f - sg.tA, dA));
                            add(P[a][i], sc(sg.tA, dA));
                            T[a][i - 1] = T[a][i] = 1;
                        }
                        if (j == 1) {
                            add(P[b][1], dB);
                            T[b][1] = 1;
                        } else {
                            add(P[b][j - 1], sc(1.0f - sg.tB, dB));
                            add(P[b][j], sc(sg.tB, dB));
                            T[b][j - 1] = T[b][j] = 1;
                        }
                    }
            }
    for (size_t c = 0; c < M; ++c) {
        if (!ing(c)) continue;
        for (uint32_t i = 1; i < cs[c].N; ++i)
            if (T[c][i]) P[c][i] = miyura::limit(P[c][i], P[c][i - 1], sx * cs[c].L);
    }
}

Pos to_pos(const std::vector<CSpec>& cs, const std::vector<float>& flat) {
    Pos P;
    size_t k = 0;
    for (const CSpec& c : cs) {
        P.emplace_back();
        P.back().push_back(c.root);
        for (uint32_t i = 1; i < c.N; ++i) {
            if (k + 3 <= flat.size()) P.back().push_back(V3{flat[k], flat[k + 1], flat[k + 2]});
            else P.back().push_back(V3{0, 0, 0});
            k += 3;
        }
    }
    return P;
}
std::vector<float> to_flat(const Pos& P) {
    std::vector<float> r;
    for (const auto& c : P)
        for (size_t i = 1; i < c.size(); ++i) {
            r.push_back(c[i].x);
            r.push_back(c[i].y);
            r.push_back(c[i].z);
        }
    return r;
}
bool flat_eq(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

struct Twin {
    std::vector<float> off, on;
    Bytes out_off, out_on;
    Pos want;
};
// 单次测量：孪生实例（关/开 X9）各 prime 后步进一帧（dt = 1），返回 P3 夹具位置与 oracle
Twin twin_measure(const std::vector<CSpec>& cs, const std::vector<X9C>& x, uint32_t iters, float kr, float sx = 1.0f,
                  std::function<void(Frame&)> tw = {}, std::function<void(Setup&)> edit = {}) {
    Params p = x9_params(x, iters, kr);
    Setup soff = make_setup(cs, nullptr), son = make_setup(cs, &p);
    if (edit) {
        edit(soff);
        edit(son);
    }
    Sim A(std::move(soff), cs, tw), B(std::move(son), cs, tw);
    Twin r;
    if (!A.ok() || !B.ok()) return r;
    A.prime();
    B.prime();
    A.tr->clear();
    B.tr->clear();
    Output oa = A.mkout(), ob = B.mkout();
    FrameSpec fs;
    CHECK_EQ(A.step(fs, oa), MIYURA_OK);
    CHECK_EQ(B.step(fs, ob), MIYURA_OK);
    r.off = A.tr->p3();
    r.on = B.tr->p3();
    r.out_off = oa.bytes();
    r.out_on = ob.bytes();
    r.want = to_pos(cs, r.off);
    oracle_x9(r.want, cs, x, iters, kr, sx);
    return r;
}

// ---------------------------------------------------------------- 中性等价序列：equiv_sequence 的变体，各外部父链取不同平移使链间远离
void neutral_sequence(const std::vector<Setup*>& base, const std::vector<Setup*>& hot, int events, float spacing) {
    const Model& M = base[0]->m;
    std::vector<std::unique_ptr<Inst>> in;
    for (Setup* s : base) in.emplace_back(new Inst(s->config()));
    for (auto& i : in)
        if (!i->p) return;
    const size_t n = in.size();
    std::vector<Bytes> snap;
    auto fail = [&](const char* what, int e, size_t k) {
        tfw::report_fail(__FILE__, __LINE__, std::string(what) + " event " + std::to_string(e) + " inst " + std::to_string(k));
    };
    for (int e = 1; e <= events; ++e) {
        tfw::checks()++;
        if (e == 1)
            for (auto& i : in) miyura_set_deferred_warmup(i->p, 3);
        if (e == 50 || e == 90)
            for (size_t k = 0; k < n; ++k) {
                Setup* s = (e == 50) ? hot[k] : base[k];
                if (miyura_update_params(in[k]->p, s->config(), nullptr) != MIYURA_OK) fail("update_params", e, k);
            }
        if (e == 70)
            for (auto& i : in) snap.push_back(r3::save(i->p));
        if (e == 74)
            for (size_t k = 0; k < n; ++k)
                if (r3::load(in[k]->p, snap[k]) != MIYURA_OK) fail("load", e, k);
        FrameSpec fs;
        fs.dt = 1.0f;
        if (e % 7 == 0) fs.dt = 0.5f;
        if (e % 19 == 0) fs.dt = 2.0f;
        fs.reset.assign(M.chains.size(), 0);
        if (e % 13 == 0) fs.pause = 1;
        if (e % 11 == 0) {
            fs.dt = 0.0f;
            fs.reset[0] = 1;
        }
        if (e % 17 == 0) {
            fs.dt = 0.0f;
            fs.pause = 0;
            fs.pose.resize(M.chains.size());
            for (size_t c = 0; c < M.chains.size(); ++c) {
                fs.reset[c] = 2;
                for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                    fs.pose[c].push_back(rpose(V3{0.05f * static_cast<float>(i), -0.02f * static_cast<float>(i), 0.01f}));
            }
        }
        if (e % 23 == 0) fs.reset[1] = 1;  // 与其他链不同步的重置
        fs.force.resize(M.chains.size());
        for (size_t c = 0; c < M.chains.size(); ++c)
            for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                fs.force[c].push_back(MiyuraVec3{0.004f * static_cast<float>((e + static_cast<int>(i)) % 5), -0.003f * static_cast<float>(e % 3), 0.002f * static_cast<float>(c)});
        std::vector<Bytes> outs(n);
        std::vector<MiyuraStatus> sts(n);
        const uint64_t idx = completed(in[0]->p) + 1;
        Frame f = build_frame(M, idx, fs);
        for (size_t k = 0; k < f.parents.size(); ++k) f.parents[k] = mat_translate(0.0f, spacing * static_cast<float>(k), 0.0f);
        f.finalize();
        for (size_t k = 0; k < n; ++k) {
            Output o(total_nodes(M), 0);
            o.fill(0xAB);
            if (e == 30) {
                MiyuraWarmupInput w = warm_input(f);
                sts[k] = miyura_warmup(in[k]->p, &w, 4, &o.out);
            } else if (e % 5 == 0) {
                MiyuraTimeAdvanceInput a = r3::adv_of(f);
                uint32_t subs = 0;
                sts[k] = miyura_advance_time(in[k]->p, 0.04f, &a, &o.out, &subs);
            } else {
                sts[k] = miyura_step(in[k]->p, &f.in, &o.out);
            }
            outs[k] = o.bytes();
        }
        for (size_t k = 1; k < n; ++k) {
            if (sts[k] != sts[0]) fail("status", e, k);
            if (outs[k] != outs[0]) fail("output", e, k);
        }
    }
    const Bytes b0 = base_area(in[0]->p);
    for (size_t k = 1; k < n; ++k) {
        tfw::checks()++;
        if (base_area(in[k]->p) != b0) fail("base area", events, k);
        for (int32_t c = -1; c < static_cast<int32_t>(M.chains.size()); ++c) {
            MiyuraFrameStats a{}, b{};
            a.struct_size = b.struct_size = sizeof a;
            miyura_read_frame_stats(in[0]->p, c, &a);
            miyura_read_frame_stats(in[k]->p, c, &b);
            tfw::checks()++;
            if (std::memcmp(&a, &b, sizeof a) != 0) fail("frame stats", events, k);
        }
    }
}

// 四链分阶段模型：链 0..2 分阶段（GROUP_PREFERRED），链 3 单链顺序管线（SINGLE_CHAIN_ONLY，混合管线）
Setup four_chain(const Params* x9) {
    Setup s;
    for (int c = 0; c < 4; ++c) {
        s.m.add_chain(3, 0.3f);
        s.m.chains[static_cast<size_t>(c)].compute_mode = c < 3 ? MIYURA_COMPUTE_MODE_GROUP_PREFERRED : MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    }
    s.m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    s.m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    s.m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    s.m.cfg.time_adapter.max_substeps = 4;
    s.m.cfg.time_adapter.teleport_distance_threshold = 50.0f;
    s.m.finalize();
    if (x9) s.add_ext(9, *x9);
    return s;
}
void hot_tweak(Setup& s) {
    s.m.chains[0].gravity = 0.006f;
    s.m.nodes[0][1].weight = 1.5f;
    s.m.finalize();
}

}  // namespace

// ================================================================ 中性默认与无命中逐位等价
TEST(c_x9_1_neutral_and_no_hit_bitwise_equivalence) {
    std::vector<X9C> zero(4), paired(4);
    for (int c = 0; c < 3; ++c) paired[static_cast<size_t>(c)].gm = paired[static_cast<size_t>(c)].cm = 1u;  // 链 3（单链管线）必须全 0
    Params pi = x9_params({}, 5, 0.3f);                 // (ii) chain_count = 0
    Params pii = x9_params(zero, 4, 0.7f);              // (iii) 掩码全 0
    Params piv = x9_params(paired, 2, 0.0f);            // (iv) 掩码配对但 +0.0f
    Params pv = x9_params(paired, 2, 1.0f);             // (v) 掩码配对，链间距远大于 2R
    Setup a = four_chain(nullptr), b = four_chain(&pi), c = four_chain(&pii), d = four_chain(&piv), e = four_chain(&pv);
    // 热更新用变体：模型热参数改动 + X9 热字段改动（迭代数、半径倍乘；拓扑字段不变）
    auto hotp = [&](std::vector<X9C> v, uint32_t it, float k) {
        for (X9C& r : v) r.rs = 2.0f;
        return x9_params(v, it, k);
    };
    std::vector<X9C> none;
    Setup ha = four_chain(nullptr), hb = four_chain(&pi), hc = four_chain(&pii), hd = four_chain(&piv), he = four_chain(&pv);
    hb.pr[0] = hotp(none, 3, 0.9f);
    hc.pr[0] = hotp(zero, 3, 0.9f);
    hd.pr[0] = hotp(paired, 3, 0.0f);
    he.pr[0] = hotp(paired, 3, 0.5f);
    for (Setup* s : {&ha, &hb, &hc, &hd, &he}) hot_tweak(*s);
    neutral_sequence({&a, &b, &c, &d, &e}, {&ha, &hb, &hc, &hd, &he}, 120, 3.0f);
}

TEST(x9_11_no_hit_frame_zero_write_with_candidate_pairs) {
    // 存在候选链对但当帧全无命中：P3 夹具位置与未启用实例逐位一致，输出逐位一致，无骨长修复写入
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}}, 0.2f, 1.0f), mk(V3{5, 0, 0}, {V3{5, 1, 0}}, 0.2f, 1.0f)};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Twin t = twin_measure(cs, x, 3, 0.5f);
    CHECK(!t.on.empty());
    CHECK(flat_eq(t.on, t.off));
    CHECK(t.out_on == t.out_off);
    CHECK(flat_eq(to_flat(t.want), t.off));
}

// ================================================================ 位掩码分组与质量加权双边推开（可手算）
TEST(c_x9_2_bitmask_grouping_and_mass_weighted_bilateral) {
    // 规格原几何：三链节点 1 在 (x, 1.0f, 0)，L1 = 2.0f，重力、风、刚度、静态碰撞全部关闭
    // （“碰撞均关闭”指静态碰撞，不含 X9）。P3 夹具排在 X9 之后，读到的是 X9 互撞之后的位置；互撞后节点距根约 1.00125f，
    // 低于 s_x·L1 = 2.0f，不触发骨长修复。
    // 初态构造（修订）：创建后以第 (9) 类白盒初态注入写入非根节点的 p、p_prev、v，
    // 第 1 帧为 dt = 1.0f 的常规帧、不带重置。链 0 根在 (0, 0, 0)，链 1 根在 (0.2f, 0, 0)。
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{0, 1, 0}}, 0.2f, 3.0f, 2.0f), "+y"), ax(mk(V3{0.2f, 0, 0}, {V3{0.2f, 1, 0}}, 0.2f, 1.0f, 2.0f), "+y"),
                             ax(mk(V3{0.1f, 0, 0}, {V3{0.1f, 1, 0}}, 0.2f, 1.0f, 2.0f), "+y")};
    std::vector<X9C> x(3);
    x[0].gm = x[0].cm = 1;
    x[1].gm = x[1].cm = 1;
    x[2].gm = x[2].cm = 2;
    Params p = x9_params(x, 1, 1.0f);
    Setup soff = make_setup(cs, nullptr), son = make_setup(cs, &p);
    Sim A(std::move(soff), cs), B(std::move(son), cs);
    if (!A.ok() || !B.ok()) return;
    for (Sim* sim : {&A, &B}) {
        for (uint32_t c = 0; c < 3; ++c) {  // 根不注入：阶段 A 每帧按父变换重写根位置
            CHECK_EQ(miyura::test_inject_node_state(sim->p(), c, 1, cs[c].pos[0], cs[c].pos[0], V3{0.0f, 0.0f, 0.0f}),
                     MIYURA_OK);
        }
    }
    Output oa = A.mkout(), ob = B.mkout();
    FrameSpec fs;  // 第 1 帧：dt = 1.0f 的常规帧
    CHECK_EQ(A.step(fs, oa), MIYURA_OK);
    CHECK_EQ(B.step(fs, ob), MIYURA_OK);
    const std::vector<float> off = A.tr->p3(), on = B.tr->p3();
    CHECK_EQ(off.size(), 9u);
    CHECK_EQ(on.size(), 9u);
    if (off.size() != 9 || on.size() != 9) return;
    // 未启用时 P3 夹具位置即恢复位置（阶段 A–D 无作用）
    CHECK(near(off[0], 0.0f, 1e-6f) && near(off[1], 1.0f, 1e-6f) && near(off[3], 0.2f, 1e-6f) && near(off[4], 1.0f, 1e-6f) &&
          near(off[6], 0.1f, 1e-6f) && near(off[7], 1.0f, 1e-6f));
    // (1) P3 夹具观察值：间距 0.2 < R = 0.4，Δp = (-0.2, 0, 0)；α_0 = 1/(3+1) = 0.25、α_1 = 3/(3+1) = 0.75
    CHECK(near(on[0], -0.05f, 1e-5f) && near(on[1], 1.0f, 1e-5f) && near(on[2], 0.0f, 1e-6f));
    CHECK(near(on[3], 0.35f, 1e-5f) && near(on[4], 1.0f, 1e-5f) && near(on[5], 0.0f, 1e-6f));
    CHECK(near(on[3] - on[0], 0.4f, 1e-5f));  // 分离后间距 R
    CHECK(flat_eq(std::vector<float>(on.begin() + 6, on.end()), std::vector<float>(off.begin() + 6, off.end())));  // 链 2 位模式逐位不变（掩码隔离）
    Pos want = to_pos(cs, off);
    oracle_x9(want, cs, x, 1, 1.0f, 1.0f);
    CHECK(flat_eq(to_flat(want), on));
    // 互撞后距各自根的平方：1.0025f、1.0225f、1.0f（均 < L1^2 = 4.0f，不修复），链 0 距根约 1.00125f
    CHECK(near((on[0] - 0.0f) * (on[0] - 0.0f) + on[1] * on[1], 1.0025f, 1e-5f));
    CHECK(near((on[3] - 0.2f) * (on[3] - 0.2f) + on[4] * on[4], 1.0225f, 1e-5f));
    CHECK(near(std::sqrt((on[0] - 0.0f) * (on[0] - 0.0f) + on[1] * on[1]), 1.00125f, 1e-4f));
    // (2) 阶段 E：三链节点距根均小于 L1，被沿各自骨段射线（根 -> P3 位置）推至距根 2.0f 处；链 2 保持射线 +y
    for (uint32_t c = 0; c < 3; ++c) {
        const float rx = cs[c].root.x;
        const float ox = ob.pos[2 * c + 1].x - rx, oy = ob.pos[2 * c + 1].y;
        const float px = on[3 * c] - rx, py = on[3 * c + 1];
        CHECK(near(std::sqrt(ox * ox + oy * oy), 2.0f, 1e-4f));
        CHECK(near(ox * py, oy * px, 1e-4f));  // 与 P3 位置同射线
    }
    CHECK(near(ob.pos[5].x, 0.1f, 1e-4f) && near(ob.pos[5].y, 2.0f, 1e-4f));
    CHECK(oa.bytes() != ob.bytes());
    // (3) 核心碰撞计数均为 0，且与未启用实例一致
    for (int32_t c = -1; c < 3; ++c) {
        const MiyuraFrameStats fa = A.stats(c), fb2 = B.stats(c);
        CHECK(std::memcmp(&fa.point_hits_dynamic, &fb2.point_hits_dynamic, 6 * sizeof(uint32_t)) == 0);
        CHECK_EQ(fb2.point_hits_dynamic + fb2.point_hits_primary + fb2.point_hits_secondary, 0u);
        CHECK_EQ(fb2.segment_hits_primary + fb2.segment_hits_secondary, 0u);
        CHECK_EQ(fb2.target_repel_nodes, 0u);
    }
}

TEST(c_x9_2b_stage_e_compression_after_p3) {
    // 互撞沿骨轴径向压入：P3 后节点距根小于 L，阶段 E 将其沿射线推回距根 L 处
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{0, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y"), ax(mk(V3{0, 4, 0}, {V3{0, 2.1f, 0}}, 0.2f, 1.0f, 1.9f), "-y")};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Twin t = twin_measure(cs, x, 1, 1.0f);
    CHECK_EQ(t.on.size(), 6u);
    if (t.on.size() != 6) return;
    CHECK(flat_eq(to_flat(t.want), t.on));
    CHECK(near(t.on[1], 1.85f, 1e-5f) && near(t.on[4], 2.25f, 1e-5f));  // d = (0,-0.1,0)，Δp = (0,-0.3,0)，α = 0.5
    Params p = x9_params(x);
    Sim B(make_setup(cs, &p), cs);
    if (!B.ok()) return;
    B.prime();
    Output ob = B.mkout();
    FrameSpec fs;
    CHECK_EQ(B.step(fs, ob), MIYURA_OK);
    CHECK(near(ob.pos[1].y, 2.0f, 1e-4f));  // 距根 2.0（压缩下限）
    CHECK(near(ob.pos[3].y, 2.1f, 1e-4f));  // 距根 1.9
}

TEST(x9_06_counts_and_node_friction_untouched) {
    // 命中帧：碰撞命中计数、节点摩擦与帧统计均不被改写
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{0, 2, 0}}, 0.2f, 3.0f, 2.0f), "+y"), ax(mk(V3{0.2f, 0, 0}, {V3{0.2f, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y")};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Params p = x9_params(x, 1, 1.0f);
    Sim A(make_setup(cs, nullptr), cs), B(make_setup(cs, &p), cs);
    if (!A.ok() || !B.ok()) return;
    A.prime();
    B.prime();
    Output oa = A.mkout(), ob = B.mkout();
    FrameSpec fs;
    for (int i = 0; i < 3; ++i) {
        CHECK_EQ(A.step(fs, oa), MIYURA_OK);
        CHECK_EQ(B.step(fs, ob), MIYURA_OK);
        const auto SA = miyura::make_state_view(A.p()->layout, A.p()->state), SB = miyura::make_state_view(B.p()->layout, B.p()->state);
        const uint32_t n = A.p()->model.total_nodes;
        CHECK(std::memcmp(SA.hit_count, SB.hit_count, n * sizeof(float)) == 0);
        CHECK(std::memcmp(SA.friction, SB.friction, n * sizeof(float)) == 0);
        const MiyuraFrameStats fa = A.stats(-1), fb2 = B.stats(-1);
        CHECK(std::memcmp(&fa.point_hits_dynamic, &fb2.point_hits_dynamic, 6 * sizeof(uint32_t)) == 0);  // #0..#5 核心碰撞计数
        CHECK_EQ(fb2.point_hits_primary + fb2.segment_hits_primary, 0u);
    }
    CHECK(oa.bytes() != ob.bytes());  // X9 确实生效
}

// ================================================================ 与规格目标链推斥排重
TEST(c_x9_3_target_chain_pair_excluded) {
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{0, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y"), ax(mk(V3{0.1f, 0, 0}, {V3{0.1f, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y")};
    cs[1].target = 0;
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Twin t = twin_measure(cs, x, 2, 1.0f);
    CHECK(flat_eq(t.on, t.off));  // P3：链 0 节点完全不被反向推开，X9 零写入
    CHECK(flat_eq(to_flat(t.want), t.off));
    CHECK(t.out_on == t.out_off);  // 最终结果与未启用 X9 逐位一致（仅阶段 E 单向推斥）
    // 确在阶段 E 推离链 1
    Params p = x9_params(x);
    Sim B(make_setup(cs, &p), cs);
    if (!B.ok()) return;
    B.prime();
    Output ob = B.mkout();
    FrameSpec fs;
    CHECK_EQ(B.step(fs, ob), MIYURA_OK);
    CHECK_EQ(B.stats(1).target_repel_nodes, 1u);
    CHECK_EQ(B.stats(0).target_repel_nodes, 0u);
}

// ================================================================ 与同伴碰撞及地面保底投影的衔接
TEST(c_x9_4a_companion_collision_precedes_p3) {
    std::vector<CSpec> cs = {ax(mk(V3{0.7f, 0, 0}, {V3{0.7f, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y"), ax(mk(V3{0.1f, 0, 0}, {V3{0.1f, 2, 0}}, 0.2f, 1.0f, 2.0f), "+y")};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    auto edit = [](Setup& s) {
        MiyuraStaticCollider sp{};
        sp.type = MIYURA_COLLIDER_SPHERE;
        sp.bone_id_a = 7;
        sp.bone_id_b = MIYURA_BONE_ID_NONE;
        sp.radius = 0.3f;
        s.m.prim[0].push_back(sp);
        s.m.comps[0][0].push_back(MiyuraCompanionRef{1, 1});
        s.m.finalize();
    };
    auto tw = [](Frame& f) { f.bones.push_back(MiyuraBoneTransform{7, mat_translate(0.0f, 2.0f, 0.0f)}); };
    Twin t = twin_measure(cs, x, 1, 1.0f, 1.0f, tw, edit);
    CHECK_EQ(t.off.size(), 6u);
    if (t.off.size() != 6 || t.on.size() != 6) return;
    // 阶段 C 先把链 1 节点 1 推出球：原在 (0.1, 1, 0)（距球心 0.1），推至距球心 R = 0.2 + 0.3 = 0.5 处
    CHECK(near(t.off[3], 0.5f, 1e-5f) && near(t.off[4], 2.0f, 1e-5f));
    CHECK(near(t.off[0], 0.7f, 1e-6f));  // 链 0 自身节点（距球心 0.7 > R）未被推
    // P3 的 X9 再互推（间距 0.2 < 0.4）
    CHECK(!flat_eq(t.on, t.off));
    CHECK(flat_eq(to_flat(t.want), t.on));
}

TEST(c_x9_4b_ground_projection_after_p3) {
    // 两链垂向叠放：下方节点 y = 0.13（地面阈值 0.12），X9 压低至阈值以下；阶段 E 重新抬回并计数
    std::vector<CSpec> cs = {ax(mk(V3{0, -1.87f, 0}, {V3{0, 0.13f, 0}}, 0.1f, 1.0f, 2.0f), "+y"), ax(mk(V3{0, 2.2f, 0}, {V3{0, 0.2f, 0}}, 0.1f, 1.0f, 2.0f), "-y")};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    auto tw = [](Frame& f) {
        for (auto& c : f.ctl) c.ground_rect = MiyuraGroundRect{-100.0f, -100.0f, 200.0f, 200.0f, 0.0f, 0.0f};
    };
    Params p = x9_params(x);
    Sim A(make_setup(cs, nullptr), cs, tw), B(make_setup(cs, &p), cs, tw);
    if (!A.ok() || !B.ok()) return;
    A.prime();
    B.prime();
    A.tr->clear();
    B.tr->clear();
    Output oa = A.mkout(), ob = B.mkout();
    FrameSpec fs;
    CHECK_EQ(A.step(fs, oa), MIYURA_OK);
    CHECK_EQ(B.step(fs, ob), MIYURA_OK);
    const std::vector<float> off = A.tr->p3(), on = B.tr->p3();
    CHECK_EQ(on.size(), 6u);
    if (on.size() != 6 || off.size() != 6) return;
    const float thr = (0.0f + 0.02f) + 0.1f;  // y_base = y + r0；阈值 = y_base + r
    CHECK(off[1] > thr);
    CHECK(on[1] < thr);  // X9 把下方链节点压到阈值以下
    CHECK_EQ(A.stats(0).ground_projection_hits, 0u);
    CHECK(B.stats(0).ground_projection_hits >= 1u);  // 阶段 E 保底投影接管
}

// ================================================================ 轻量骨段-骨段互撞与固定根锁
TEST(c_x9_5_segment_crossing_hand_computed) {
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{10, 0, 0}, V3{20, 0, 0}}, 0.15f, 1.0f, 10.0f), "+x"),
                             ax(mk(V3{15, 0.1f, -30.0f}, {V3{15, 0.1f, -10.0f}, V3{15, 0.1f, 10.0f}}, 0.15f, 1.0f, 20.0f), "+z")};
    cs[0].w[1] = 2.0f;
    std::vector<X9C> x(2);
    for (X9C& c : x) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    Twin t = twin_measure(cs, x, 1, 1.0f);
    CHECK_EQ(t.on.size(), 12u);
    if (t.on.size() != 12) return;
    CHECK(flat_eq(to_flat(t.want), t.on));
    // 手算：Q = (1.5, 0, 0)，C = (1.5, 0.1, 0)，Δp = (0, -0.2, 0)；α_A = 1/3，α_B = 2/3；t = 0.5
    CHECK(near(t.on[1], -1.0f / 30.0f, 1e-5f) && near(t.on[4], -1.0f / 30.0f, 1e-5f));    // 链 0 节点 1、2
    CHECK(near(t.on[7], 0.1f + (2.0f / 30.0f), 1e-5f) && near(t.on[10], 0.1f + (2.0f / 30.0f), 1e-5f));  // 链 1 节点 1、2
    CHECK(near(t.on[0], 10.0f, 2e-4f) && near(t.on[3], 20.0f, 2e-4f));  // x 分量不变
}

TEST(c_x9_5_root_lock_segments_0_1) {
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{10, 0, 0}}, 0.15f, 1.0f, 10.0f), "+x"), ax(mk(V3{5, 0.1f, -10.0f}, {V3{5, 0.1f, 10.0f}}, 0.15f, 1.0f, 20.0f), "+z")};
    std::vector<X9C> x(2);
    for (X9C& c : x) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    Twin t = twin_measure(cs, x, 1, 1.0f);
    CHECK_EQ(t.on.size(), 6u);
    if (t.on.size() != 6) return;
    CHECK(flat_eq(to_flat(t.want), t.on));
    // 全额推斥落于节点 1：Δp_A = (0, -0.1, 0)，Δp_B = (0, +0.1, 0)；根节点不动（根不在夹具记录内，由节点位置与全额写回体现）
    CHECK(near(t.on[1], -0.1f, 1e-5f));
    CHECK(near(t.on[4], 0.2f, 1e-5f));
    CHECK(near(t.on[0], 10.0f, 1e-3f) && near(t.on[3], 5.0f, 1e-3f) && near(t.on[5], 10.0f, 1e-3f));
}

TEST(c_x9_5_near_parallel_fallback_and_first_depth) {
    // 近平行骨段（四端点回退）；含 (0,1) 骨段与跨段多重命中，逐位对齐 oracle
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{1, 0, 0}, V3{2, 0, 0}}, 0.15f, 1.0f, 1.0f), "+x"),
                             ax(mk(V3{0.5f, 0.1f, 0}, {V3{1.5f, 0.1f, 0}, V3{2.5f, 0.1f, 0}}, 0.15f, 1.0f, 1.0f), "+x")};
    cs[0].w = {1.0f, 3.0f};
    cs[1].w = {2.0f, 1.0f};
    std::vector<X9C> x(2);
    for (X9C& c : x) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    Twin t = twin_measure(cs, x, 2, 0.75f);
    CHECK(!flat_eq(t.on, t.off));
    CHECK(flat_eq(to_flat(t.want), t.on));
    // first_depth >= 2（注）：骨段 (1,2) 的近端节点 1 亦被写回
    std::vector<CSpec> cs2 = {ax(mk(V3{0, 0, 0}, {V3{1, 0, 0}, V3{2, 0, 0}, V3{3, 0, 0}}, 0.15f, 1.0f, 1.0f), "+x"),
                              ax(mk(V3{1.5f, 0.1f, -3.0f}, {V3{1.5f, 0.1f, -1.0f}, V3{1.5f, 0.1f, 1.0f}}, 0.15f, 1.0f, 2.0f), "+z")};
    std::vector<X9C> y(2);
    for (X9C& c : y) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    y[0].fd = 2;
    Twin t2 = twin_measure(cs2, y, 1, 1.0f);
    CHECK(flat_eq(to_flat(t2.want), t2.on));
    CHECK(!flat_eq(t2.on, t2.off));
    CHECK(tfw::fbits(t2.on[1]) != tfw::fbits(t2.off[1]));  // 链 0 节点 1（first_depth - 1）经骨段写回
}

// ================================================================ 重置跳过、暂停/零步长与预热
TEST(c_x9_6_reset_skip_pause_zero_dt_and_warmup) {
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}}, 0.2f, 3.0f, 2.0f), mk(V3{0.2f, 0, 0}, {V3{0.2f, 1, 0}}, 0.2f, 1.0f, 2.0f)};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Params p = x9_params(x);
    auto fresh = [&](Sim** a, Sim** b) {
        *a = new Sim(make_setup(cs, nullptr), cs);
        *b = new Sim(make_setup(cs, &p), cs);
    };
    {  // 链 0 重置、链 1 不置：重置帧跳过链对，次帧恢复互撞
        Sim *A, *B;
        fresh(&A, &B);
        std::unique_ptr<Sim> ua(A), ub(B);
        if (!A->ok() || !B->ok()) return;
        A->prime();
        B->prime();
        Output oa = A->mkout(), ob = B->mkout();
        FrameSpec fs;
        fs.reset = {1, 0};
        CHECK_EQ(A->step(fs, oa), MIYURA_OK);
        CHECK_EQ(B->step(fs, ob), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
        CHECK(base_area(A->p()) == base_area(B->p()));
        A->tr->clear();
        B->tr->clear();
        FrameSpec n;
        CHECK_EQ(A->step(n, oa), MIYURA_OK);
        CHECK_EQ(B->step(n, ob), MIYURA_OK);
        Pos want = to_pos(cs, A->tr->p3());
        oracle_x9(want, cs, x, 1, 1.0f, 1.0f);
        CHECK(flat_eq(to_flat(want), B->tr->p3()));
        CHECK(!flat_eq(A->tr->p3(), B->tr->p3()));
    }
    {  // 暂停、dt = +0.0f、零步长重置放行帧：零写入
        for (int kind = 0; kind < 3; ++kind) {
            Sim *A, *B;
            fresh(&A, &B);
            std::unique_ptr<Sim> ua(A), ub(B);
            if (!A->ok() || !B->ok()) return;
            A->prime();
            B->prime();
            Output oa = A->mkout(), ob = B->mkout();
            FrameSpec fs;
            if (kind == 0) fs.pause = 1;
            if (kind == 1) fs.dt = 0.0f;
            if (kind == 2) {
                fs.dt = 0.0f;
                fs.reset = {2, 2};
                fs.pose = {{rpose(V3{0.0f, 1.0f, 0.0f})}, {rpose(V3{0.2f, 1.0f, 0.0f})}};
            }
            A->tr->clear();
            B->tr->clear();
            CHECK_EQ(A->step(fs, oa), MIYURA_OK);
            CHECK_EQ(B->step(fs, ob), MIYURA_OK);
            CHECK(oa.bytes() == ob.bytes());
            CHECK(base_area(A->p()) == base_area(B->p()));
            CHECK(flat_eq(A->tr->p3(), B->tr->p3()));
        }
    }
    {  // 立即预热 3 轮与延迟预热 3 轮后同帧步进逐位一致；rounds = 0 不调用 P3
        std::vector<CSpec> w = {mk(V3{0, 0, 0}, {V3{0, -0.3f, 0}}, 0.2f, 3.0f, 0.3f), mk(V3{0.1f, 0, 0}, {V3{0.1f, -0.3f, 0}}, 0.2f, 1.0f, 0.3f)};
        Params pw = x9_params(x, 2, 0.8f);
        Sim Q(make_setup(w, &pw), w), P(make_setup(w, &pw), w), O(make_setup(w, nullptr), w), Z(make_setup(w, &pw), w);
        if (!Q.ok() || !P.ok() || !O.ok() || !Z.ok()) return;
        FrameSpec fs;
        Frame f = Q.frame(fs);
        MiyuraWarmupInput wi = warm_input(f);
        Output o1 = Q.mkout(), o2 = Q.mkout(), o3 = Q.mkout();
        CHECK_EQ(miyura_warmup(Z.p(), &wi, 0, &o1.out), MIYURA_OK);
        CHECK_EQ(Z.tr->count(PT_P3_V, REC_P3), 0u);
        CHECK_EQ(miyura_warmup(Q.p(), &wi, 3, &o1.out), MIYURA_OK);
        CHECK_EQ(Q.tr->count(PT_P3_V, REC_P3), 6u);  // 3 轮 × 2 个分阶段链（每链一次夹具调用）
        CHECK_EQ(miyura_step(Q.p(), &f.in, &o1.out), MIYURA_OK);
        CHECK_EQ(miyura_set_deferred_warmup(P.p(), 3), MIYURA_OK);
        Frame f2 = P.frame(fs);
        CHECK_EQ(miyura_step(P.p(), &f2.in, &o2.out), MIYURA_OK);
        CHECK(o1.bytes() == o2.bytes());
        CHECK(r3::state_eq(P.p(), Q.p()));
        Frame f3 = O.frame(fs);
        MiyuraWarmupInput wo = warm_input(f3);
        CHECK_EQ(miyura_warmup(O.p(), &wo, 3, &o3.out), MIYURA_OK);
        CHECK_EQ(miyura_step(O.p(), &f3.in, &o3.out), MIYURA_OK);
        CHECK(o3.bytes() != o1.bytes());  // 预热轮内 X9 确实生效
    }
}

// ================================================================ Gauss–Seidel 遍历序、迭代数、刚度与半径倍乘
TEST(x9_07_gauss_seidel_iterations_stiffness_radius_scale) {
    uint32_t seed = 12345u;
    auto rnd = [&]() {
        seed = seed * 1664525u + 1013904223u;
        return static_cast<float>(static_cast<int32_t>(seed >> 8) % 1000) / 1000.0f;  // [0, 1)
    };
    std::vector<CSpec> cs;
    for (int c = 0; c < 3; ++c) {
        V3 root{0.1f * rnd(), 0.0f, 0.1f * rnd()};
        std::vector<V3> pos;
        V3 q = root;
        for (int i = 1; i <= 2; ++i) {
            q = V3{q.x + (0.2f * rnd()) - 0.05f, q.y + 0.25f, q.z + (0.2f * rnd()) - 0.05f};
            pos.push_back(q);
        }
        CSpec cc = mk(root, pos, 0.1f + (0.05f * static_cast<float>(c)), 1.0f + static_cast<float>(c), 1.0f);
        cc.w[1] = 0.5f + static_cast<float>(c);
        cs.push_back(cc);
    }
    std::vector<X9C> x(3);
    x[0].gm = 1;
    x[0].cm = 3;
    x[0].rs = 1.5f;
    x[1].gm = 2;
    x[1].cm = 1;
    x[1].flags = 1;
    x[2].gm = 1;
    x[2].cm = 2;
    x[2].flags = 1;
    x[2].rs = 0.8f;
    for (uint32_t it : {1u, 3u, 8u})
        for (float k : {1.0f, 0.5f, 0.3f}) {
            Twin t = twin_measure(cs, x, it, k);
            ++tfw::checks();
            if (t.on.empty() || !flat_eq(to_flat(t.want), t.on))
                tfw::report_fail(__FILE__, __LINE__, "oracle mismatch iters=" + std::to_string(it) + " k=" + std::to_string(k));
            CHECK(!flat_eq(t.on, t.off));
        }
}

// ================================================================ 仅触及节点的骨长修复（s_x 缩放）
TEST(x9_09_repair_touched_only) {
    // L = 0.5：节点位于界上，互撞沿切向推出后被前向骨长修复拉回（s_x 在 v1 恒为 1.0f）
    std::vector<CSpec> cs = {ax(mk(V3{0, 0, 0}, {V3{0.5f, 0, 0}}, 0.15f, 1.0f, 0.5f), "+x"), ax(mk(V3{0, 0, 0}, {V3{0.48f, 0.14f, 0}}, 0.15f, 1.0f, 0.5f), "+x")};
    std::vector<X9C> x(2);
    x[0].gm = x[0].cm = x[1].gm = x[1].cm = 1;
    Twin t = twin_measure(cs, x, 1, 1.0f);
    CHECK_EQ(t.on.size(), 6u);
    if (t.on.size() != 6) return;
    CHECK(flat_eq(to_flat(t.want), t.on));
    const float d0 = miyura::sqrt_f32((t.on[0] * t.on[0]) + (t.on[1] * t.on[1]) + (t.on[2] * t.on[2]));
    const float d1 = miyura::sqrt_f32((t.on[3] * t.on[3]) + (t.on[4] * t.on[4]) + (t.on[5] * t.on[5]));
    CHECK(d0 <= 0.5f + 2e-7f && d1 <= 0.5f + 2e-7f);  // 修复后距根不超过 L
    CHECK(!flat_eq(t.on, t.off));
}

// ================================================================ 参数块校验与错误定位
TEST(c_x9_7_validation_table_and_locations) {
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}, V3{0, 2, 0}}, 0.1f, 1.0f), mk(V3{1, 0, 0}, {V3{1, 1, 0}, V3{1, 2, 0}}, 0.1f, 1.0f),
                             mk(V3{2, 0, 0}, {V3{2, 1, 0}, V3{2, 2, 0}}, 0.1f, 1.0f, 3.0f, MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY)};
    auto good = []() { return std::vector<X9C>(3); };
    auto vcheck = [&](const char* name, Params p, MiyuraStatus st, uint32_t local, int32_t elem, int32_t chain) {
        Setup s = make_setup(cs, nullptr, false);
        s.add_ext(9, std::move(p));
        Det r = validate(s.config());
        const bool ok = r.st == st && detail_is(r.d, st, 9, SUB_H, (9u << 16) | local, chain, -1, 0, elem);
        ++tfw::checks();
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(name) + ": st=" + std::to_string(r.st) + " field=" + tfw::hex32(r.d.field_code) +
                                 " chain=" + std::to_string(r.d.chain_index) + " node=" + std::to_string(r.d.node_index) +
                                 " elem=" + std::to_string(r.d.element_index));
    };
    auto with = [&](std::function<void(std::vector<X9C>&)> f) {
        auto v = good();
        f(v);
        return v;
    };
    {  // 合法边界与中性
        Setup s = make_setup(cs, nullptr, false);
        auto v = good();
        v[0].rs = tfw::ffrom(0x42C80000u);  // 100.0f
        v[1].rs = 0.0f;
        v[0].gm = 0xFFFFFFFFu;
        v[0].fd = 2;  // N - 1
        v[0].flags = 1;
        v[2].fd = 1;
        s.add_ext(9, x9_params(v, 8, 1.0f));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        Setup z = make_setup(cs, nullptr, false);
        z.add_ext(9, x9_params({}, 1, 1.0f));
        CHECK_EQ(validate(z.config()).st, MIYURA_OK);
        Setup z2 = make_setup(cs, nullptr, false);
        z2.add_ext(9, x9_params(good(), 1, 0.0f));
        CHECK_EQ(validate(z2.config()).st, MIYURA_OK);
    }
    // L1
    vcheck("params_bytes 12", Params{{12u, 0u, 1u}}, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    vcheck("size vs count", x9_params(good(), 1, 1.0f, -1, 2), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    // L2
    vcheck("flags 2 at chain 1", x9_params(with([](std::vector<X9C>& v) { v[1].flags = 2; })), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, 1, 1);
    vcheck("flags bit31", x9_params(with([](std::vector<X9C>& v) { v[0].flags = 0x80000001u; })), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, 0, 0);
    {  // chain_count > M 且超界记录出错：chain_index == -1
        std::vector<X9C> v(5);
        v[4].flags = 2;
        vcheck("flags 2 beyond M", x9_params(v), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, 4, -1);
        v[4].flags = 0;
        vcheck("chain_count M+2", x9_params(v), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1, -1);
    }
    // L3
    vcheck("chain_count M-1", x9_params(std::vector<X9C>(2)), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1, -1);
    // L4
    vcheck("single-chain group_mask", x9_params(with([](std::vector<X9C>& v) { v[2].gm = 1; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030, 2, 2);
    vcheck("single-chain collide_mask", x9_params(with([](std::vector<X9C>& v) { v[2].cm = 1; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031, 2, 2);
    vcheck("first_depth 0", x9_params(with([](std::vector<X9C>& v) { v[1].fd = 0; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 1, 1);
    vcheck("first_depth N", x9_params(with([](std::vector<X9C>& v) { v[0].fd = 3; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 0, 0);
    vcheck("single-chain flags 1", x9_params(with([](std::vector<X9C>& v) { v[2].flags = 1; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0033, 2, 2);
    vcheck("single-chain first_depth N", x9_params(with([](std::vector<X9C>& v) { v[2].fd = 9; })), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 2, 2);
    vcheck("L4 offset order", x9_params(with([](std::vector<X9C>& v) {
               v[2].gm = 1;
               v[2].cm = 1;
               v[2].fd = 0;
               v[2].flags = 1;
           })),
           MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030, 2, 2);
    vcheck("L4 chain order", x9_params(with([](std::vector<X9C>& v) {
               v[2].gm = 1;
               v[0].fd = 0;
           })),
           MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 0, 0);
    vcheck("L4 offset 8 before 12", x9_params(with([](std::vector<X9C>& v) {
               v[2].fd = 0;
               v[2].flags = 1;
           })),
           MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 2, 2);
    // L6
    vcheck("iteration 0", x9_params(good(), 0, 1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0002, -1, -1);
    vcheck("iteration 9", x9_params(good(), 9, 1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0002, -1, -1);
    vcheck("stiffness -0", x9_bits(good(), 1, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0004, -1, -1);
    vcheck("stiffness 1+ulp", x9_bits(good(), 1, 0x3F800001u), MIYURA_ERR_INVALID_DOMAIN, 0x0004, -1, -1);
    vcheck("stiffness nan", x9_bits(good(), 1, 0x7FC00000u), MIYURA_ERR_INVALID_DOMAIN, 0x0004, -1, -1);
    vcheck("stiffness inf", x9_bits(good(), 1, 0x7F800000u), MIYURA_ERR_INVALID_DOMAIN, 0x0004, -1, -1);
    vcheck("radius -0", x9_rs_bits(good(), 1, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 1, 1);
    vcheck("radius 100+ulp", x9_rs_bits(good(), 2, 0x42C80001u), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 2, 2);
    vcheck("radius nan", x9_rs_bits(good(), 0, 0x7FC00000u), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0, 0);
    vcheck("radius inf", x9_rs_bits(good(), 0, 0x7F800000u), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0, 0);
    {  // 复合错误取首个
        auto v = good();
        v[1].rs = -1.0f;
        vcheck("block L6 before record L6", x9_params(v, 0, 1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0002, -1, -1);
        vcheck("iteration before stiffness", x9_params(good(), 0, 2.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0002, -1, -1);
        v[0].rs = -2.0f;
        vcheck("radius first chain", x9_params(v, 1, 1.0f), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0, 0);
        auto w = good();
        w[1].flags = 2;
        w[0].fd = 0;
        vcheck("L2 before L4", x9_params(w), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, 1, 1);
        auto u = good();
        u[0].fd = 0;
        u[1].rs = -1.0f;
        vcheck("L4 before L6", x9_params(u), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032, 0, 0);
        vcheck("L3 before L4", x9_params(std::vector<X9C>(2, X9C{0, 0, 0, 0, 1.0f})), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1, -1);
    }
}

// ================================================================ 热更新、摘要、拓扑拒收与快照
TEST(c_x9_8_hot_update_topology_reject_and_snapshot) {
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}}, 0.2f, 3.0f, 2.0f), mk(V3{0.2f, 0, 0}, {V3{0.2f, 1, 0}}, 0.2f, 1.0f, 2.0f),
                             mk(V3{0.1f, 0, 0}, {V3{0.1f, 1, 0}}, 0.2f, 1.0f, 2.0f)};
    std::vector<X9C> x(3);
    for (X9C& c : x) c.gm = c.cm = 1;
    Setup s = make_setup(cs, nullptr, false);
    s.add_ext(9, x9_params(x, 2, 0.5f));
    Inst I(s.config());
    if (!I.p) return;
    const Bytes snap = r3::save(I.p);
    const MiyuraDigestSet d0 = r3::digests(I.p);
    auto upd = [&](Params p, MiyuraErrorDetail* d) {
        Setup u = s;
        u.pr[0] = std::move(p);
        return miyura_update_params(I.p, u.config(), d);
    };
    {  // 热字段：iteration_count、repulsion_stiffness、radius_scale
        auto y = x;
        y[1].rs = 2.0f;
        CHECK_EQ(upd(x9_params(y, 5, 0.25f), nullptr), MIYURA_OK);
        const MiyuraDigestSet d1 = r3::digests(I.p);
        CHECK(std::memcmp(d0.config_topology_digest, d1.config_topology_digest, 32) == 0);
        CHECK(std::memcmp(d0.params_digest, d1.params_digest, 32) != 0);
        CHECK(r3::load(I.p, snap) == MIYURA_OK);  // 既有快照仍可加载
        CHECK_EQ(upd(x9_params(x, 2, 0.5f), nullptr), MIYURA_OK);
    }
    const Bytes before = r3::save(I.p);
    auto reject = [&](const char* name, Params p, MiyuraStatus st, uint32_t sub, uint32_t local, int32_t ch = -1, int32_t el = -1) {
        MiyuraErrorDetail d = r3::sentinel_detail();
        const MiyuraStatus got = upd(std::move(p), &d);
        ++tfw::checks();
        if (got != st || !detail_is(d, st, 9, sub, (9u << 16) | local, ch, -1, 0, el))
            tfw::report_fail(__FILE__, __LINE__, std::string(name) + ": st=" + std::to_string(got) + " field=" + tfw::hex32(d.field_code) +
                                                     " sub=" + std::to_string(d.substage));
    };
    {  // 拓扑字段变更被 ⑨(j) 以 (id << 16) | 0x7FFF 拒收
        auto m1 = x;
        m1[0].gm = 3;
        reject("group_mask", x9_params(m1, 2, 0.5f), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF);
        auto m2 = x;
        m2[2].cm = 3;
        reject("collide_mask", x9_params(m2, 2, 0.5f), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF);
        auto m3 = x;
        m3[1].flags = 1;
        reject("flags", x9_params(m3, 2, 0.5f), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF);
        reject("chain_count 0", x9_params({}, 2, 0.5f), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF);
        // first_depth：N = 2，只有 1 合法，故以另一模型验证
        auto bad = x;
        bad[0].rs = -1.0f;
        reject("hot field invalid", x9_params(bad, 2, 0.5f), MIYURA_ERR_INVALID_DOMAIN, SUB_H, 0x0040, 0, 0);
    }
    CHECK(r3::save(I.p) == before);  // 拒收不改状态
    {  // first_depth 为拓扑字段（N = 3 的模型）
        std::vector<CSpec> c3 = {mk(V3{0, 0, 0}, {V3{0, 1, 0}, V3{0, 2, 0}}, 0.2f, 1.0f), mk(V3{1, 0, 0}, {V3{1, 1, 0}, V3{1, 2, 0}}, 0.2f, 1.0f)};
        Setup t = make_setup(c3, nullptr, false);
        t.add_ext(9, x9_params(std::vector<X9C>(2)));
        Inst J(t.config());
        if (!J.p) return;
        Setup u = t;
        std::vector<X9C> f(2);
        f[1].fd = 2;
        u.pr[0] = x9_params(f);
        MiyuraErrorDetail d = r3::sentinel_detail();
        CHECK_EQ(miyura_update_params(J.p, u.config(), &d), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(detail_is(d, MIYURA_ERR_INVALID_ARGUMENT, 9, SUB_J, (9u << 16) | 0x7FFFu, -1, -1, 0, -1));
    }
    // 快照 SGEX 条目：(extension_id = 9, version = 1, state_bytes = 0)；篡改拒收
    const size_t sgex = 128 + I.p->layout.float_end;
    CHECK(std::memcmp(snap.data() + sgex, "SGEX", 4) == 0);
    CHECK_EQ(r3::rd32(snap, sgex + 4), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 8), 9u);
    CHECK_EQ(r3::rd32(snap, sgex + 12), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 16), 0u);
    {
        Bytes bad = snap;
        r3::wr32(bad, sgex + 16, 4u);
        r3::fix_checksum(bad);
        CHECK_EQ(r3::load(I.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
        bad = snap;
        r3::wr32(bad, sgex + 12, 2u);
        r3::fix_checksum(bad);
        CHECK_EQ(r3::load(I.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
    }
    // 注册表
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    bool found = false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == 9u && v.supported_extensions[i].version == 1u) found = true;
    CHECK(found);
    // 拓扑摘要对拓扑字段敏感、对热字段不敏感
    {
        Setup a = make_setup(cs, nullptr, false), b = a, c = a;
        auto xb = x, xc = x;
        xb[0].gm = 3;
        xc[1].rs = 4.0f;
        a.add_ext(9, x9_params(x));
        b.add_ext(9, x9_params(xb));
        c.add_ext(9, x9_params(xc));
        Inst A(a.config()), B(b.config()), C(c.config());
        if (!A.p || !B.p || !C.p) return;
        const MiyuraDigestSet da = r3::digests(A.p), db = r3::digests(B.p), dc = r3::digests(C.p);
        CHECK(std::memcmp(da.config_topology_digest, db.config_topology_digest, 32) != 0);
        CHECK(std::memcmp(da.config_topology_digest, dc.config_topology_digest, 32) == 0);
        CHECK(std::memcmp(da.params_digest, dc.params_digest, 32) != 0);
        CHECK(r3::load(A.p, r3::save(C.p)) == MIYURA_OK);   // 仅热字段不同：放行
        CHECK(r3::load(A.p, r3::save(B.p)) == MIYURA_ERR_INVALID_STATE_BLOB);  // 拓扑字段不同：拒收
    }
}

TEST(c_x9_8b_repeat_restore_batch_and_extension_order) {
    // 互撞在途：连续运行 / 单帧 / 批量 / 中途存档恢复 逐位一致
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}, V3{0, 2, 0}}, 0.2f, 3.0f, 1.2f),
                             mk(V3{0.3f, 0, 0}, {V3{0.3f, 1, 0}, V3{0.3f, 2, 0}}, 0.2f, 1.0f, 1.2f),
                             mk(V3{0.15f, 0, 0}, {V3{0.15f, 1, 0}, V3{0.15f, 2, 0}}, 0.2f, 2.0f, 1.2f)};
    std::vector<X9C> x(3);
    for (X9C& c : x) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    Params p = x9_params(x, 2, 0.8f);
    Setup t = make_setup(cs, &p, false);
    Inst A(t.config()), B(t.config()), C(t.config());
    if (!A.p || !B.p || !C.p) return;
    Bytes mid;
    auto spec = [&](int i) {
        FrameSpec fs;
        for (size_t c = 0; c < 3; ++c)
            fs.force.push_back({MiyuraVec3{0.02f * static_cast<float>((i + static_cast<int>(c)) % 3), 0.0f, 0.01f * static_cast<float>(i % 4)},
                                MiyuraVec3{0.0f, 0.01f, 0.0f}});
        return fs;
    };
    for (int i = 1; i <= 40; ++i) {
        Output oa(7 + 2, 0), oc(9, 0);
        CHECK_EQ(step_spec(A.p, t.m, spec(i), &oa), MIYURA_OK);
        {
            Frame f = build_frame(t.m, completed(C.p) + 1, spec(i));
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
        Output ob(9, 0);
        CHECK_EQ(step_spec(B.p, t.m, spec(i), &ob), MIYURA_OK);
    }
    CHECK(r3::save(A.p) == r3::save(B.p));
    // 联合启用：X8 + X9 + 序列记录夹具，extensions[] 正逆序创建结果逐字节一致
    const uint32_t T = nonroot_total(t.m);
    Elas e{1.3f, 0.7f, 0.2f};
    auto build = [&](bool rev) {
        Setup u = make_setup(cs, nullptr, false);
        Params p8 = x8_params(std::vector<Elas>(T, e));
        if (rev) {
            u.add_ext(REC_SEQ, r3::blk4());
            u.add_ext(9, p);
            u.add_ext(8, p8);
        } else {
            u.add_ext(8, p8);
            u.add_ext(9, p);
            u.add_ext(REC_SEQ, r3::blk4());
        }
        return u;
    };
    Setup f1 = build(false), f2 = build(true);
    Inst X(f1.config()), Y(f2.config());
    if (!X.p || !Y.p) return;
    for (int i = 1; i <= 30; ++i) {
        Output ox(9, 0), oy(9, 0);
        CHECK_EQ(step_spec(X.p, f1.m, spec(i), &ox), MIYURA_OK);
        CHECK_EQ(step_spec(Y.p, f2.m, spec(i), &oy), MIYURA_OK);
        CHECK(ox.bytes() == oy.bytes());
    }
    CHECK(base_area(X.p) == base_area(Y.p));
    CHECK(r3::state_eq(X.p, Y.p));
}

// ================================================================ 零堆分配
TEST(x9_zero_heap_allocation) {
    std::vector<CSpec> cs = {mk(V3{0, 0, 0}, {V3{0, 1, 0}, V3{0, 2, 0}}, 0.2f, 3.0f, 1.2f), mk(V3{0.3f, 0, 0}, {V3{0.3f, 1, 0}, V3{0.3f, 2, 0}}, 0.2f, 1.0f, 1.2f),
                             mk(V3{0.15f, 0, 0}, {V3{0.15f, 1, 0}, V3{0.15f, 2, 0}}, 0.2f, 2.0f, 1.2f)};
    std::vector<X9C> x(3);
    for (X9C& c : x) {
        c.gm = c.cm = 1;
        c.flags = 1;
    }
    Setup s = make_setup(cs, nullptr, false);
    s.add_ext(9, x9_params(x, 3, 0.9f));
    Setup hot = s;
    auto y = x;
    y[0].rs = 1.5f;
    hot.pr[0] = x9_params(y, 5, 0.6f);
    Inst I(s.config());
    if (!I.p) return;
    const MiyuraInstanceConfig* hc = hot.config();
    Output o(total_nodes(s.m), 0);
    uint32_t n = 0;
    miyura_query_state_size(I.p, &n);
    Bytes buf(n);
    std::vector<Frame> frames;
    frames.reserve(30);
    for (uint64_t i = 1; i <= 30; ++i) {
        FrameSpec fs;
        fs.force.assign(3, std::vector<MiyuraVec3>{MiyuraVec3{0.01f * static_cast<float>(i % 3), 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.0f, 0.0f}});
        Frame f = build_frame(s.m, i, fs);
        frames.push_back(std::move(f));
    }
    for (Frame& f : frames) f.finalize();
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
