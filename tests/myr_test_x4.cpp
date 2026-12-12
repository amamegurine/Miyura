// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参考值：测试侧按独立编码的 oracle（四则运算 + 核心正确舍入 sqrt，点变换取核心）。
// 两种观测：
//  (1) 直接调用：经描述符 hook 以手工构造的视图（CInlineView/DInlineView/V1View）逐条核验求值、命中副作用与接触记录；
//  (2) 管线：位置记录夹具（0x80000025/26）与“未启用 X4 的孪生实例”对照，覆盖分阶段群组与单链顺序两条管线。
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "core/myr_collision.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "myr_r4_common.h"
#include "myr_x78_common.h"

using namespace x78;
using miyura::M4;
using miyura::V3;
namespace ex = miyura::ext;

X78_ALLOC_OVERRIDES()

namespace {

constexpr uint32_t REC_A = 0x80000025u;    // 位置记录夹具 A：参数块 {8, point}
constexpr uint32_t REC_B = 0x80000026u;    // 位置记录夹具 B
constexpr uint32_t REC_SEQ = 0x80000021u;  // 全 12 点调用序列记录夹具
constexpr uint32_t PT_C = 6u, PT_D = 7u, PT_P3 = 8u, PT_V1 = 10u;
constexpr uint32_t SUB_H = 8u, SUB_J = 10u;
constexpr uint32_t NONE = MIYURA_BONE_ID_NONE;
constexpr float EPS = miyura::k::EPS_GEOM;
constexpr uint32_t ANY = 0xFFFFFFFFu;

bool beq(float a, float b) { return fb(a) == fb(b); }
bool veq(V3 a, V3 b) { return beq(a.x, b.x) && beq(a.y, b.y) && beq(a.z, b.z); }
bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }
bool vnear(V3 a, V3 b, float tol) { return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol); }
std::string vs(V3 v) {
    char b[96];
    std::snprintf(b, sizeof b, "(%.9g, %.9g, %.9g)", static_cast<double>(v.x), static_cast<double>(v.y), static_cast<double>(v.z));
    return b;
}

// ---------------------------------------------------------------- 参数块
struct Col {
    uint32_t chain = 0, kind = 1, ba = NONE, bb = NONE;
    float pa[3] = {0, 0, 0}, pb[3] = {0, 0, 0};
    float ra = 0.0f, rb = 0.0f, fr = 1.0f, tf = 0.5f;
    uint32_t flags = 0;
};
// 记录内字（4 字节）下标
enum : size_t { W_CHAIN = 0, W_KIND = 1, W_BA = 2, W_BB = 3, W_PA = 4, W_PB = 7, W_RA = 10, W_RB = 11, W_FR = 12, W_TF = 13, W_FLAGS = 14 };
constexpr size_t wix(size_t k, size_t f) { return 4 + 15 * k + f; }

void setv(float* d, V3 v) {
    d[0] = v.x;
    d[1] = v.y;
    d[2] = v.z;
}
Col mk_cone(uint32_t ch, V3 A, V3 B, float ra, float rb) {
    Col c;
    c.chain = ch;
    c.kind = 1;
    setv(c.pa, A);
    setv(c.pb, B);
    c.ra = ra;
    c.rb = rb;
    return c;
}
Col mk_isph(uint32_t ch, V3 C, float r) {
    Col c;
    c.chain = ch;
    c.kind = 2;
    setv(c.pa, C);
    c.ra = r;
    return c;
}
Col mk_icap(uint32_t ch, V3 A, V3 B, float r) {
    Col c;
    c.chain = ch;
    c.kind = 3;
    setv(c.pa, A);
    setv(c.pb, B);
    c.ra = r;
    return c;
}
Col mk_plane(uint32_t ch, V3 P, V3 n, float margin) {
    Col c;
    c.chain = ch;
    c.kind = 4;
    setv(c.pa, P);
    setv(c.pb, n);
    c.ra = margin;
    return c;
}
Params x4_params(const std::vector<Col>& v, int64_t ss = -1, int64_t K = -1) {
    Params p;
    p.w.push_back(ss >= 0 ? static_cast<uint32_t>(ss) : static_cast<uint32_t>(16 + 60 * v.size()));
    p.w.push_back(K >= 0 ? static_cast<uint32_t>(K) : static_cast<uint32_t>(v.size()));
    p.w.push_back(0);
    p.w.push_back(0);
    for (const Col& c : v) {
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
Params patched(Params p, size_t k, size_t field, uint32_t bits) {
    p.w[wix(k, field)] = bits;
    return p;
}

// ---------------------------------------------------------------- 模型与场景
struct CS {
    uint32_t N = 2;
    float L = 3.0f, r = 0.05f, mu = 1.0f;
    bool zero_phys = true;
    uint8_t cmode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED, colmode = 0;
    float rot[3] = {0.0f, 0.0f, -1.5707964f};  // base_root_rotation（缺省骨轴 +X 朝 -Y）
    std::vector<V3> pos;  // 节点 1.. 的初始世界位置（父为单位阵，根在原点）
    std::vector<std::pair<uint32_t, MiyuraCompanionRef>> comps;  // (节点号 1.., 同伴引用)
};
struct Rec {
    uint32_t id, pt;
};
Setup make_setup(const std::vector<CS>& cs, const std::vector<uint32_t>& carry, const Params* x4, const std::vector<Rec>& recs,
                 const std::function<void(Setup&)>& edit = {}) {
    Setup s;
    for (size_t c = 0; c < cs.size(); ++c) {
        s.m.add_chain(cs[c].N, cs[c].L);
        MiyuraChainDesc& ch = s.m.chains[c];
        if (cs[c].zero_phys) {
            ch.gravity = 0.0f;
            ch.stiffness = 0.0f;
            ch.air_resistance = 0.0f;
            ch.wetness = 0.0f;
            ch.chain_friction = cs[c].mu;
        }
        ch.compute_mode = cs[c].cmode;
        ch.collision_mode = cs[c].colmode;
        ch.base_root_rotation = MiyuraVec3{cs[c].rot[0], cs[c].rot[1], cs[c].rot[2]};
        for (uint32_t i = 1; i < cs[c].N; ++i) {
            MiyuraNodeDesc& nd = s.m.nodes[c][i - 1];
            nd.rest_length = cs[c].L;
            nd.collision_radius = cs[c].r;
            nd.weight = 1.0f;
        }
        for (const auto& cp : cs[c].comps) s.m.comps[c][cp.first - 1].push_back(cp.second);
    }
    for (uint32_t id : carry) {  // 骨骼携带者：远处的微小静态球（使孪生实例的骨骼并集与 X4 实例一致，不产生命中）
        MiyuraStaticCollider sc{};
        sc.type = MIYURA_COLLIDER_SPHERE;
        sc.bone_id_a = id;
        sc.bone_id_b = NONE;
        sc.radius = 0.001f;
        sc.point_a = MiyuraVec3{500.0f, 500.0f, 500.0f};
        s.m.prim[0].push_back(sc);
    }
    if (edit) edit(s);
    s.m.finalize();
    if (x4) s.add_ext(4, *x4);
    for (const Rec& r : recs) s.add_ext(r.id, Params{{8u, r.pt}});
    return s;
}

struct Tr {
    std::vector<ex::ExtTraceEvent> ev;
    std::vector<float> pool;
    ex::ExtTrace t{};
    Tr() : ev(16384), pool(262144) {
        t.events = ev.data();
        t.event_capacity = 16384;
        t.pool = pool.data();
        t.pool_capacity = 262144;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
    uint32_t count(uint32_t pt, uint32_t id) const {
        uint32_t n = 0;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (ev[i].point == pt && ev[i].ext_id == id) ++n;
        return n;
    }
    // 记录夹具 id 在挂接点 pt、链 chain、节点 node（aux 为 D-内联的骨段所在链）的首个事件所记录的链位置（节点 1..）
    std::vector<V3> at(uint32_t id, uint32_t pt, uint32_t chain, uint32_t node, uint32_t aux = ANY) const {
        for (uint32_t i = 0; i < t.event_count; ++i) {
            const ex::ExtTraceEvent& e = ev[i];
            if (e.ext_id != id || e.point != pt || e.chain != chain || e.node != node) continue;
            if (aux != ANY && e.aux != aux) continue;
            std::vector<V3> r;
            for (uint32_t k = 0; k + 2 < e.pos_count; k += 3)
                r.push_back(V3{pool[e.pos_first + k], pool[e.pos_first + k + 1], pool[e.pos_first + k + 2]});
            return r;
        }
        return {};
    }
    // 链 chain 在 P3 的记录
    std::vector<V3> at_chain(uint32_t id, uint32_t pt, uint32_t chain) const {
        for (uint32_t i = 0; i < t.event_count; ++i) {
            const ex::ExtTraceEvent& e = ev[i];
            if (e.ext_id != id || e.point != pt || e.chain != chain) continue;
            std::vector<V3> r;
            for (uint32_t k = 0; k + 2 < e.pos_count; k += 3)
                r.push_back(V3{pool[e.pos_first + k], pool[e.pos_first + k + 1], pool[e.pos_first + k + 2]});
            return r;
        }
        return {};
    }
};

struct Sim {
    Setup s;
    std::vector<CS> cs;
    std::vector<MiyuraBoneTransform> bones;
    std::function<void(Frame&)> tweak;
    std::unique_ptr<Inst> I;
    std::unique_ptr<Tr> tr;
    Sim(Setup s0, std::vector<CS> c0, std::vector<MiyuraBoneTransform> b = {}, std::function<void(Frame&)> tw = {})
        : s(std::move(s0)), cs(std::move(c0)), bones(std::move(b)), tweak(std::move(tw)) {
        I.reset(new Inst(s.config()));
        tr.reset(new Tr());
        if (I->p) I->p->test_ext_trace = &tr->t;
    }
    bool ok() const { return I && I->p; }
    MiyuraInstance* p() const { return I->p; }
    Frame frame(const FrameSpec& fs) {
        Frame f = build_frame(s.m, completed(I->p) + 1, fs);
        for (const auto& b : bones) f.bones.push_back(b);
        if (tweak) tweak(f);
        f.finalize();
        return f;
    }
    MiyuraStatus step(const FrameSpec& fs, Output& o) {
        Frame f = frame(fs);
        tr->clear();
        o.fill(0xAB);
        return miyura_step(I->p, &f.in, &o.out);
    }
    Output mkout() const { return Output(total_nodes(s.m), 0); }
    void prime() {
        FrameSpec fs;
        fs.dt = 0.0f;
        fs.reset.assign(cs.size(), 2);
        for (const CS& c : cs) {
            std::vector<MiyuraResetPose> ps;
            for (const V3& q : c.pos) ps.push_back(rpose(q));
            fs.pose.push_back(ps);
        }
        Output o = mkout();
        CHECK_EQ(step(fs, o), MIYURA_OK);
    }
    miyura::StateView sv() const { return miyura::make_state_view(I->p->layout, I->p->state); }
};

const ex::ExtSlot* x4_slot(const MiyuraInstance* in) {
    for (uint32_t i = 0; i < in->ext.count; ++i)
        if (in->ext.slots[i].d->id == 4u) return &in->ext.slots[i];
    return nullptr;
}
bool ext_clean(const MiyuraInstance* in) {
    const ex::ExtSlot* s = x4_slot(in);
    if (!s) return true;
    for (uint32_t i = 0; i < s->state_bytes; ++i)
        if (in->state[s->state_offset + i] != 0u) return false;
    return true;
}

// ---------------------------------------------------------------- oracle（测试侧独立编码）
V3 o_sub(V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; }
V3 o_add(V3 a, V3 b) { return V3{a.x + b.x, a.y + b.y, a.z + b.z}; }
V3 o_mul(float s, V3 v) { return V3{s * v.x, s * v.y, s * v.z}; }
float o_dot(V3 a, V3 b) {
    const float xx = a.x * b.x;
    const float yy = a.y * b.y;
    const float zz = a.z * b.z;
    const float s = xx + yy;
    return s + zz;
}
float o_len2(V3 a) { return o_dot(a, a); }
float o_clamp(float x, float lo, float hi) { return !(x >= lo) ? lo : (!(x <= hi) ? hi : x); }
float o_min(float a, float b) { return (b < a) ? b : a; }
V3 o_v(const float* d) { return V3{d[0], d[1], d[2]}; }

M4 o_mat(const std::vector<MiyuraBoneTransform>& bones, uint32_t id) {
    for (const auto& b : bones)
        if (b.bone_id == id) {
            M4 r;
            std::memcpy(r.m, b.transform.m, sizeof r.m);
            return r;
        }
    return miyura::m4_identity();
}
struct OG {
    V3 A{}, B{}, n{};
};
OG o_geo(const Col& c, const std::vector<MiyuraBoneTransform>& bones) {
    OG g;
    const V3 pa = o_v(c.pa), pb = o_v(c.pb);
    if (c.ba == NONE) {
        g.A = pa;
        if (c.kind == 4) g.n = pb;
    } else {
        const M4 Ma = o_mat(bones, c.ba);
        g.A = miyura::transform_point(Ma, pa);
        if (c.kind == 4) g.n = miyura::transform(Ma, pb, 0.0f);
    }
    if (c.kind == 1 || c.kind == 3) g.B = (c.bb == NONE) ? pb : miyura::transform_point(o_mat(bones, c.bb), pb);
    return g;
}
// 最近轴点：返回 C 与 λ
void o_axis(V3 p, V3 A, V3 B, V3* C, float* lam) {
    const V3 u = o_sub(B, A);
    const float qu = o_len2(u);
    const V3 d = o_sub(p, A);
    if (qu <= EPS) {
        *lam = 0.0f;
        *C = A;
        return;
    }
    const float t = o_dot(d, u);
    float l;
    if (!(t >= 0.0f)) l = 0.0f;
    else if (!(t <= qu)) l = 1.0f;
    else l = t / qu;
    *lam = l;
    *C = o_add(A, o_mul(l, u));
}
bool o_point(const Col& c, const OG& g, V3 p, float rp, V3* dp) {
    if (c.kind == 1) {
        V3 C;
        float lam;
        o_axis(p, g.A, g.B, &C, &lam);
        float rc;
        if (o_len2(o_sub(g.B, g.A)) <= EPS) rc = c.ra;
        else rc = c.ra + ((c.rb - c.ra) * lam);
        const float R = rp + rc;
        const V3 w = o_sub(p, C);
        const float q = o_len2(w);
        if (q > EPS && q < (R * R)) {
            *dp = o_mul((R / miyura::sqrt_f32(q)) - 1.0f, w);
            return true;
        }
        return false;
    }
    if (c.kind == 2 || c.kind == 3) {
        V3 C = g.A;
        if (c.kind == 3) {
            float lam;
            o_axis(p, g.A, g.B, &C, &lam);
        }
        float Rin = c.ra - rp;
        if (!(Rin >= 0.0f)) Rin = 0.0f;
        const V3 d = o_sub(p, C);
        const float q = o_len2(d);
        if (q > (Rin * Rin) && q > EPS) {
            *dp = o_mul((Rin / miyura::sqrt_f32(q)) - 1.0f, d);
            return true;
        }
        return false;
    }
    const float R = rp + c.ra;
    const float h = (o_dot(p, g.n) - o_dot(g.A, g.n)) - R;
    if (h < 0.0f) {
        *dp = V3{-(g.n.x * h), -(g.n.y * h), -(g.n.z * h)};
        return true;
    }
    return false;
}
// 期望的接触记录（5 个 float）；返回是否写入
bool o_contact(const Col& c, const OG& g, V3 dp, float out[5]) {
    if (c.kind == 4) {
        out[0] = 1.0f;
        out[1] = g.n.x;
        out[2] = g.n.y;
        out[3] = g.n.z;
        out[4] = c.tf;
        return true;
    }
    const float qc = o_len2(dp);
    if (!(qc > EPS)) return false;
    const float s = 1.0f / miyura::sqrt_f32(qc);
    const V3 n = o_mul(s, dp);
    out[0] = 1.0f;
    out[1] = n.x;
    out[2] = n.y;
    out[3] = n.z;
    out[4] = c.tf;
    return true;
}
// 锥形胶囊线段碰撞。tag：0 轴退化、1 骨段退化、2 非平行、3..6 近平行候选 0..3
struct OSeg {
    bool hit = false;
    float t = 0.0f;
    V3 dp{};
    int tag = -1;
};
struct OPj {
    V3 Y;
    float p, q;
};
OPj o_proj(V3 P, V3 X0, V3 dh, float len) {
    const float p = o_clamp(o_dot(o_sub(P, X0), dh), 0.0f, len);
    const V3 Y = o_add(X0, o_mul(p, dh));
    const V3 e = o_sub(P, Y);
    return OPj{Y, p, o_dot(e, e)};
}
OSeg o_seg_cone(const Col& c, const OG& g, V3 S0, V3 S1, float rseg) {
    OSeg r;
    const V3 a = o_sub(S1, S0), b = o_sub(g.B, g.A);
    const float qa = o_len2(a), qb = o_len2(b);
    if (qb <= EPS) {  // 碰撞体轴退化：球体 (A, r_a)，R = r_seg + r_a
        r.tag = 0;
        V3 Q;
        if (qa <= EPS) {
            r.t = 1.0f;
            Q = S1;
        } else {
            r.t = o_clamp(o_dot(o_sub(g.A, S0), a) / qa, 0.0f, 1.0f);
            Q = o_add(S0, o_mul(r.t, a));
        }
        const float R = rseg + c.ra;
        const V3 d = o_sub(Q, g.A);
        const float q = o_len2(d);
        if (q > EPS && q < (R * R)) {
            r.dp = o_mul((R / miyura::sqrt_f32(q)) - 1.0f, d);
            r.hit = true;
        }
        return r;
    }
    if (qa <= EPS) {
        r.tag = 1;
        r.t = 1.0f;
        r.hit = o_point(c, g, S1, rseg, &r.dp);
        return r;
    }
    const float La = miyura::sqrt_f32(qa), Lb = miyura::sqrt_f32(qb);
    const V3 ah = o_mul(1.0f / La, a), bh = o_mul(1.0f / Lb, b);
    const V3 cr{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
    const float qc = o_len2(cr);
    const float d = o_dot(ah, bh);
    const float Delta = 1.0f - (d * d);
    const float aD = Delta < 0.0f ? -Delta : Delta;
    V3 Q, C;
    float lam, t;
    if (qc > EPS && aD > EPS) {
        r.tag = 2;
        const V3 r0 = o_sub(S0, g.A);
        const float ea = o_dot(r0, ah), eb = o_dot(r0, bh);
        const float su = ((d * eb) - ea) / Delta, uu = (eb - (d * ea)) / Delta;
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
        t = o_clamp(s / La, 0.0f, 1.0f);
        Q = o_add(S0, o_mul(s, ah));
        C = o_add(g.A, o_mul(u, bh));
        lam = o_clamp(u / Lb, 0.0f, 1.0f);
    } else {
        const OPj p0 = o_proj(S0, g.A, bh, Lb), p1 = o_proj(S1, g.A, bh, Lb);
        const OPj p2 = o_proj(g.A, S0, ah, La), p3 = o_proj(g.B, S0, ah, La);
        const V3 Qk[4] = {S0, S1, p2.Y, p3.Y}, Ck[4] = {p0.Y, p1.Y, g.A, g.B};
        const float qk[4] = {p0.q, p1.q, p2.q, p3.q};
        const float tk[4] = {0.0f, 1.0f, o_clamp(p2.p / La, 0.0f, 1.0f), o_clamp(p3.p / La, 0.0f, 1.0f)};
        const float lk[4] = {o_clamp(p0.p / Lb, 0.0f, 1.0f), o_clamp(p1.p / Lb, 0.0f, 1.0f), 0.0f, 1.0f};
        int m = 0;
        for (int j = 1; j < 4; ++j)
            if (qk[j] < qk[m]) m = j;
        r.tag = 3 + m;
        Q = Qk[m];
        C = Ck[m];
        t = tk[m];
        lam = lk[m];
    }
    r.t = t;
    const float rc = c.ra + ((c.rb - c.ra) * lam);
    const float R = rseg + rc;
    const V3 w = o_sub(Q, C);
    const float q = o_len2(w);
    if (q > EPS && q < (R * R)) {
        r.dp = o_mul((R / miyura::sqrt_f32(q)) - 1.0f, w);
        r.hit = true;
    }
    return r;
}
V3 o_tang(V3 v, V3 n, float mu) {
    const float vn = o_dot(v, n);
    const V3 vnv{vn * n.x, vn * n.y, vn * n.z};
    const V3 vt = o_sub(v, vnv);
    const float s = 1.0f - mu;
    return o_add(vnv, V3{vt.x * s, vt.y * s, vt.z * s});
}

struct Rng {
    uint32_t s;
    float next() {  // [-1, 1)
        s = s * 1664525u + 1013904223u;
        return static_cast<float>(static_cast<int32_t>((s >> 8) & 0xFFFFu) - 32768) / 32768.0f;
    }
    V3 v3(float scale) {
        const float x = next(), y = next(), z = next();
        return V3{scale * x, scale * y, scale * z};
    }
};

// ---------------------------------------------------------------- 直接调用夹具：经描述符 hook 以手工视图求值
struct Direct {
    Setup s;
    std::unique_ptr<Inst> I;
    std::vector<MiyuraBoneTransform> bones;
    const ex::ExtSlot* slot = nullptr;
    MiyuraChainFrameControl ctl = default_control();
    Direct(Setup s0, std::vector<MiyuraBoneTransform> b) : s(std::move(s0)), bones(std::move(b)) {
        I.reset(new Inst(s.config()));
        if (!I->p) return;
        MiyuraInstance* in = I->p;
        for (auto& bt : bones) in->bone_slots[ex::bone_slot(in->model, bt.bone_id)] = &bt;
        slot = x4_slot(in);
    }
    bool ok() const { return I && I->p && slot; }
    ex::HookCtx ctx(uint32_t chain, void* pd) {
        ex::HookCtx c{};
        c.inst = I->p;
        c.state = I->p->state;
        c.chain = chain;
        c.params = slot->params;
        c.params_bytes = slot->params_bytes;
        c.ext_state = I->p->state + slot->state_offset;
        c.ext_state_bytes = slot->state_bytes;
        c.frame_block = nullptr;
        c.warmup_round = false;
        c.point_data = pd;
        return c;
    }
    uint32_t gidx(uint32_t chain, uint32_t node) const { return I->p->model.chains[chain].node_first + node - 1u; }
    void get_rec(uint32_t chain, uint32_t node, float out[5]) const {
        std::memcpy(out, I->p->state + slot->state_offset + 20u * gidx(chain, node), 20);
    }
    void put_rec(uint32_t chain, uint32_t node, const float in[5]) {
        std::memcpy(I->p->state + slot->state_offset + 20u * gidx(chain, node), in, 20);
    }
    void clear_recs() { std::memset(I->p->state + slot->state_offset, 0, slot->state_bytes); }
    // 就地改写记录 0 的热字段（仅测试直接调用用；拓扑字段不动）
    void set_hot(const Col& c) {
        uint8_t* r = slot->params + 16;
        std::memcpy(r + 16, c.pa, 12);
        if (c.kind != 2) std::memcpy(r + 28, c.pb, 12);
        std::memcpy(r + 40, &c.ra, 4);
        if (c.kind == 1) std::memcpy(r + 44, &c.rb, 4);
        std::memcpy(r + 48, &c.fr, 4);
        std::memcpy(r + 52, &c.tf, 4);
    }
    bool rec_zero(uint32_t chain, uint32_t node) const {
        float r[5];
        get_rec(chain, node, r);
        for (float f : r)
            if (fb(f) != 0u) return false;
        return true;
    }
};

struct CRes {
    V3 p;
    float hit, fric;
    float rec[5];
};
CRes call_c(Direct& D, uint32_t chain, uint32_t node, V3 p, float rp, float hit0 = 0.0f, float fric0 = 1.0f, float dt = 1.0f) {
    CRes r{p, hit0, fric0, {0, 0, 0, 0, 0}};
    D.clear_recs();
    ex::CInlineView v{chain, node, dt, rp, &r.p, &r.hit, &r.fric, &D.ctl};
    ex::HookCtx c = D.ctx(chain, &v);
    ex::x4_descriptor()->hook(ex::PT_C_INLINE, c);
    D.get_rec(chain, node, r.rec);
    return r;
}
bool rec_is(const float got[5], const float want[5]) {
    for (int i = 0; i < 5; ++i)
        if (!beq(got[i], want[i])) return false;
    return true;
}
bool rec_all_zero(const float got[5]) {
    for (int i = 0; i < 5; ++i)
        if (fb(got[i]) != 0u) return false;
    return true;
}

// 单链 N = 3（节点 1、2）的直接调用场景；cols 为 chain 0 的记录
Direct* make_direct(const std::vector<Col>& cols, std::vector<MiyuraBoneTransform> bones = {}, uint32_t N = 3, uint8_t colmode = 0) {
    CS c;
    c.N = N;
    c.colmode = colmode;
    Params p = x4_params(cols);
    return new Direct(make_setup({c}, {}, &p, {}), std::move(bones));
}

}  // namespace

// ================================================================ 注册表属性
TEST(x4_01_descriptor_attributes) {
    const ex::ExtDescriptor* d = ex::find(4);
    CHECK(d != nullptr);
    if (!d) return;
    CHECK_EQ(d->id, 4u);
    CHECK_EQ(d->version, 1u);
    CHECK_EQ(d->intro_minor, 1u);
    CHECK_EQ(d->profile_mask, 3u);  // 档案 {1, 2}
    CHECK(d->state_class == ex::StateClass::S);
    CHECK_EQ(d->point_mask, (1u << ex::PT_C_INLINE) | (1u << ex::PT_D_INLINE) | (1u << ex::PT_V1));
    CHECK_EQ(d->whole_instance_mask, 0u);
    CHECK_EQ(d->table_order[ex::PT_C_INLINE], 1u);
    CHECK_EQ(d->table_order[ex::PT_D_INLINE], 1u);
    CHECK_EQ(d->table_order[ex::PT_V1], 1u);
    CHECK(d->collision_bones != nullptr && d->check_loaded_state != nullptr && d->hook != nullptr);
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    bool found = false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == 4u && v.supported_extensions[i].version == 1u) found = true;
    CHECK(found);
}

// ================================================================ 中性与无命中：120 事件逐位等价、暂存全程清洁
namespace {
// 与 x78::equiv_sequence 同序列，但帧携带可配置的碰撞骨骼集合，并在每个事件后核验各 X4 实例的暂存清洁
void neutral_sequence(const std::vector<Setup*>& base, const std::vector<Setup*>& hot, const std::vector<uint32_t>& bone_ids, int events) {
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
        fs.force.resize(M.chains.size());
        for (size_t c = 0; c < M.chains.size(); ++c)
            for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                fs.force[c].push_back(MiyuraVec3{0.004f * static_cast<float>((e + static_cast<int>(i)) % 5), -0.003f * static_cast<float>(e % 3), 0.002f * static_cast<float>(c)});
        std::vector<Bytes> outs(n);
        std::vector<MiyuraStatus> sts(n);
        const uint64_t idx = completed(in[0]->p) + 1;
        Frame f = build_frame(M, idx, fs);
        for (uint32_t id : bone_ids) f.bones.push_back(MiyuraBoneTransform{id, mat_translate(0.05f, -0.1f, 0.0f)});
        f.finalize();
        for (size_t k = 0; k < n; ++k) {
            Output o(total_nodes(M), total_terminals(M));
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
            tfw::checks()++;
            if (!ext_clean(in[k]->p)) fail("ext region not clean", e, k);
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
        if (r3::read_out(in[k]->p, M) != r3::read_out(in[0]->p, M)) fail("read_output", events, k);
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

// 远离全部节点的四种扩展碰撞体（含骨骼 7..12）；hotv 为 true 时给出热更新版本（仅热字段不同）
std::vector<Col> far_colliders(bool hotv) {
    std::vector<Col> v;
    Col a = mk_cone(0, V3{100.0f, 100.0f, 100.0f}, V3{101.0f, 100.0f, 100.0f}, hotv ? 0.15f : 0.1f, hotv ? 0.25f : 0.2f);
    a.ba = 11;
    a.bb = 12;
    a.flags = 1;
    a.fr = hotv ? 0.3f : 0.5f;
    v.push_back(a);
    Col b = mk_isph(0, V3{0.0f, 0.0f, 0.0f}, hotv ? 2.0e5f : 1.0e5f);  // 节点恒在球内：无命中
    b.flags = 3;
    v.push_back(b);
    Col c = mk_plane(1, V3{0.0f, -1000.0f, 0.0f}, V3{0.0f, 1.0f, 0.0f}, hotv ? 0.02f : 0.01f);
    c.ba = 7;
    c.flags = 1;
    c.tf = hotv ? 0.9f : 0.5f;
    v.push_back(c);
    Col d = mk_icap(2, V3{0.0f, 0.0f, 0.0f}, V3{0.0f, 1.0f, 0.0f}, hotv ? 3.0e5f : 2.0e5f);
    d.ba = 9;
    d.bb = 10;
    v.push_back(d);
    return v;
}
}  // namespace

TEST(c_x4_1_neutral_and_no_hit_bitwise_equivalence) {
    const std::vector<uint32_t> ids = {7, 8, 9, 10, 11, 12};
    auto mk = [&](const Params* x4, bool hotv) {
        Setup s;
        r3::build_base_model(s.m);
        if (hotv) r3::tweak_hot(s.m);
        for (uint32_t id : {11u, 12u}) {  // 骨骼携带者：使无 X4 实例的骨骼并集与 X4 实例一致
            MiyuraStaticCollider sc{};
            sc.type = MIYURA_COLLIDER_SPHERE;
            sc.bone_id_a = id;
            sc.bone_id_b = NONE;
            sc.radius = 0.001f;
            sc.point_a = MiyuraVec3{500.0f, 500.0f, 500.0f};
            s.m.prim[2].push_back(sc);
        }
        s.m.finalize();
        if (x4) s.add_ext(4, *x4);
        return s;
    };
    Params pk0 = x4_params({});                 // collider_count == 0
    Params pk0h = x4_params({});
    Params pk4 = x4_params(far_colliders(false));  // 全部远离
    Params pk4h = x4_params(far_colliders(true));
    Setup a = mk(nullptr, false), b = mk(&pk0, false), c = mk(&pk4, false);
    Setup ha = mk(nullptr, true), hb = mk(&pk0h, true), hc = mk(&pk4h, true);
    neutral_sequence({&a, &b, &c}, {&ha, &hb, &hc}, ids, 120);
}

// ================================================================ 锥形胶囊（可手算）
TEST(c_x4_2_cone_hand_computed_and_oracle) {
    Col cone = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.2f, 0.1f);
    std::unique_ptr<Direct> D(make_direct({cone}));
    if (!D->ok()) return;
    {  // λ = 0.5、r_c = 0.15、R = 0.2：边界不满足严格 q < R²，不命中
        CRes r = call_c(*D, 0, 1, V3{0.5f, 0.2f, 0.0f}, 0.05f);
        CHECK(veq(r.p, V3{0.5f, 0.2f, 0.0f}));
        CHECK(beq(r.hit, 0.0f) && beq(r.fric, 1.0f) && rec_all_zero(r.rec));
    }
    {  // p = (0.5, 0.19, 0)：Δp = ((0.2 / 0.19) - 1) · (0, 0.19, 0) = (0, 0.01, 0)
        CRes r = call_c(*D, 0, 1, V3{0.5f, 0.19f, 0.0f}, 0.05f);
        CHECK(vnear(r.p, V3{0.5f, 0.2f, 0.0f}, 1e-5f));
        CHECK(beq(r.hit, 1.0f));
        CHECK(beq(r.fric, 1.0f));  // min(1.0, friction = 1.0)
        CHECK(near(r.rec[0], 1.0f, 0.0f) && near(r.rec[2], 1.0f, 1e-6f) && near(r.rec[1], 0.0f, 1e-6f) && beq(r.rec[4], 0.5f));
    }
    {  // p = (1.5, 0, 0)：B 端半径 0.1 → R = 0.15，距离 0.5，不命中
        CRes r = call_c(*D, 0, 1, V3{1.5f, 0.0f, 0.0f}, 0.05f);
        CHECK(veq(r.p, V3{1.5f, 0.0f, 0.0f}) && rec_all_zero(r.rec));
    }
    {  // 一般情形与 oracle 逐位一致（含 A 端外侧、端点之间、碰撞计数累加与摩擦取小）
        Rng rg{12345u};
        int hits = 0;
        for (int n = 0; n < 400; ++n) {
            Col c = mk_cone(0, rg.v3(1.0f), rg.v3(1.0f), 0.05f + 0.2f * (rg.next() + 1.0f), 0.05f + 0.2f * (rg.next() + 1.0f));
            c.fr = 0.25f + 0.25f * (rg.next() + 1.0f);
            c.tf = 0.5f * (rg.next() + 1.0f);
            D->set_hot(c);
            const V3 p0 = rg.v3(0.8f);
            const float rp = 0.05f + 0.05f * (rg.next() + 1.0f);
            CRes r = call_c(*D, 0, 2, p0, rp, 3.0f, 0.75f);
            V3 dp{};
            const OG g = o_geo(c, {});
            const bool hit = o_point(c, g, p0, rp, &dp);
            hits += hit ? 1 : 0;
            ++tfw::checks();
            if (!hit) {
                if (!veq(r.p, p0) || !beq(r.hit, 3.0f) || !beq(r.fric, 0.75f) || !rec_all_zero(r.rec)) tfw::report_fail(__FILE__, __LINE__, "cone no-hit side effects");
                continue;
            }
            float want[5] = {0, 0, 0, 0, 0};
            const bool wrote = o_contact(c, g, dp, want);
            if (!veq(r.p, o_add(p0, dp)) || !beq(r.hit, 4.0f) || !beq(r.fric, o_min(0.75f, c.fr)))
                tfw::report_fail(__FILE__, __LINE__, "cone hit mismatch " + vs(r.p) + " vs " + vs(o_add(p0, dp)));
            if (wrote ? !rec_is(r.rec, want) : !rec_all_zero(r.rec)) tfw::report_fail(__FILE__, __LINE__, "cone contact record");
        }
        CHECK(hits > 30);
    }
    {  // 轴退化：q_u <= ε 时 λ = 0、C = A、r_c = r_a
        Col c = mk_cone(0, V3{0, 0, 0}, V3{0.0005f, 0, 0}, 0.2f, 0.9f);
        D->set_hot(c);
        CRes r = call_c(*D, 0, 1, V3{0.0f, 0.15f, 0.0f}, 0.05f);
        V3 dp{};
        CHECK(o_point(c, o_geo(c, {}), V3{0.0f, 0.15f, 0.0f}, 0.05f, &dp));
        CHECK(veq(r.p, o_add(V3{0.0f, 0.15f, 0.0f}, dp)));
        CHECK(near(r.p.y, 0.25f, 1e-5f));  // R = 0.05 + r_a = 0.25（B 端半径 0.9 不参与）
    }
}

// ================================================================ 内含球体与内含胶囊
TEST(c_x4_3_inclusive_sphere_and_capsule) {
    {
        Col s = mk_isph(0, V3{0, 0, 0}, 0.5f);
        std::unique_ptr<Direct> D(make_direct({s}));
        if (!D->ok()) return;
        {  // R_in = 0.45：距心 0.6 被拉回至 0.45
            const V3 p{0.6f, 0.0f, 0.0f};
            CRes r = call_c(*D, 0, 1, p, 0.05f);
            const V3 want = o_add(p, o_mul((0.45f / 0.6f) - 1.0f, p));
            CHECK(vnear(r.p, V3{0.45f, 0.0f, 0.0f}, 1e-6f));
            CHECK(beq(r.hit, 1.0f));
            if (!vnear(r.p, want, 2e-7f)) tfw::report_fail(__FILE__, __LINE__, "inclusive sphere " + vs(r.p));
        }
        {  // 距心 0.3：不作用
            CRes r = call_c(*D, 0, 1, V3{0.3f, 0.0f, 0.0f}, 0.05f);
            CHECK(veq(r.p, V3{0.3f, 0.0f, 0.0f}) && beq(r.hit, 0.0f) && rec_all_zero(r.rec));
        }
        {  // 紧邻球心（q <= ε）不作用
            CRes r = call_c(*D, 0, 1, V3{0.0005f, 0.0f, 0.0f}, 0.05f);
            CHECK(beq(r.hit, 0.0f));
        }
        {  // r_p > r_c：R_in = +0.0f，距心 > sqrt(ε) 时拉向中心
            Col t = mk_isph(0, V3{0, 0, 0}, 0.03f);
            D->set_hot(t);
            CRes r = call_c(*D, 0, 1, V3{0.2f, 0.0f, 0.0f}, 0.05f);
            CHECK(beq(r.hit, 1.0f));
            CHECK(vnear(r.p, V3{0.0f, 0.0f, 0.0f}, 1e-6f));
            CRes r2 = call_c(*D, 0, 1, V3{0.0009f, 0.0f, 0.0f}, 0.05f);  // q = 8.1e-7 <= ε
            CHECK(beq(r2.hit, 0.0f));
            CRes r3 = call_c(*D, 0, 1, V3{0.0011f, 0.0f, 0.0f}, 0.05f);  // q = 1.21e-6 > ε
            CHECK(beq(r3.hit, 1.0f));
        }
        Rng rg{777u};
        int hits = 0;
        for (int n = 0; n < 300; ++n) {
            Col c = mk_isph(0, rg.v3(0.5f), 0.1f + 0.4f * (rg.next() + 1.0f));
            c.fr = 0.5f * (rg.next() + 1.0f);
            c.tf = 0.25f * (rg.next() + 1.0f);
            D->set_hot(c);
            const V3 p0 = rg.v3(1.0f);
            const float rp = 0.05f * (rg.next() + 1.0f);
            CRes r = call_c(*D, 0, 2, p0, rp);
            V3 dp{};
            const OG g = o_geo(c, {});
            const bool hit = o_point(c, g, p0, rp, &dp);
            hits += hit ? 1 : 0;
            ++tfw::checks();
            if (hit != (r.hit == 1.0f) || (hit && !veq(r.p, o_add(p0, dp))) || (!hit && !veq(r.p, p0)))
                tfw::report_fail(__FILE__, __LINE__, "inclusive sphere oracle");
            if (hit) {
                float want[5];
                const bool wrote = o_contact(c, g, dp, want);
                if (wrote ? !rec_is(r.rec, want) : !rec_all_zero(r.rec)) tfw::report_fail(__FILE__, __LINE__, "inclusive sphere contact");
            }
        }
        CHECK(hits > 20);
    }
    {
        Col k = mk_icap(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.3f);
        std::unique_ptr<Direct> D(make_direct({k}));
        if (!D->ok()) return;
        {  // 沿轴同构：p = (0.5, 0.4, 0) → C = (0.5, 0, 0)，R_in = 0.25，Δp = (0, -0.15, 0)
            CRes r = call_c(*D, 0, 1, V3{0.5f, 0.4f, 0.0f}, 0.05f);
            CHECK(vnear(r.p, V3{0.5f, 0.25f, 0.0f}, 1e-6f));
        }
        {
            CRes r = call_c(*D, 0, 1, V3{0.5f, 0.2f, 0.0f}, 0.05f);
            CHECK(beq(r.hit, 0.0f));
        }
        {  // 轴外侧：λ = 1，C = B
            CRes r = call_c(*D, 0, 1, V3{1.5f, 0.0f, 0.0f}, 0.05f);
            CHECK(vnear(r.p, V3{1.25f, 0.0f, 0.0f}, 1e-6f));
        }
        {  // 轴退化降级为球
            Col t = mk_icap(0, V3{0, 0, 0}, V3{0.0005f, 0, 0}, 0.5f);
            D->set_hot(t);
            CRes r = call_c(*D, 0, 1, V3{0.6f, 0.0f, 0.0f}, 0.05f);
            CHECK(vnear(r.p, V3{0.45f, 0.0f, 0.0f}, 1e-6f));
        }
        Rng rg{4242u};
        int hits = 0;
        for (int n = 0; n < 300; ++n) {
            Col c = mk_icap(0, rg.v3(0.6f), rg.v3(0.6f), 0.15f + 0.3f * (rg.next() + 1.0f));
            c.fr = 0.5f * (rg.next() + 1.0f);
            c.tf = 0.25f * (rg.next() + 1.0f);
            D->set_hot(c);
            const V3 p0 = rg.v3(1.2f);
            const float rp = 0.05f * (rg.next() + 1.0f);
            CRes r = call_c(*D, 0, 1, p0, rp);
            V3 dp{};
            const OG g = o_geo(c, {});
            const bool hit = o_point(c, g, p0, rp, &dp);
            hits += hit ? 1 : 0;
            ++tfw::checks();
            if (hit != (r.hit == 1.0f) || (hit && !veq(r.p, o_add(p0, dp))) || (!hit && !veq(r.p, p0)))
                tfw::report_fail(__FILE__, __LINE__, "inclusive capsule oracle");
        }
        CHECK(hits > 20);
    }
}

// ================================================================ 世界绑定与骨骼绑定平面、微穿透、骨骼并集
TEST(c_x4_4_world_and_bone_plane_micro_penetration) {
    const V3 n{0.0f, 1.0f, 0.0f};
    Col w = mk_plane(0, V3{0, 0, 0}, n, 0.01f);
    Col b = w;
    b.ba = 30;
    Col b2 = mk_plane(0, V3{0, 0, 0}, n, 0.01f);
    std::vector<MiyuraBoneTransform> bones = {MiyuraBoneTransform{30, mat_identity()}};
    std::unique_ptr<Direct> DW(make_direct({w})), DB(make_direct({b}, bones));
    if (!DW->ok() || !DB->ok()) return;
    const V3 p{0.3f, 0.04f, 0.2f};  // R = 0.06，h = -0.02
    CRes rw = call_c(*DW, 0, 1, p, 0.05f), rb = call_c(*DB, 0, 1, p, 0.05f);
    CHECK(beq(rw.hit, 1.0f));
    CHECK(vnear(rw.p, V3{0.3f, 0.06f, 0.2f}, 1e-6f));
    CHECK(veq(rw.p, rb.p));  // 世界平面与单位矩阵骨骼平面逐位相同
    CHECK(rec_is(rw.rec, rb.rec));
    CHECK(rw.rec[0] == 1.0f && beq(rw.rec[1], 0.0f) && beq(rw.rec[2], 1.0f) && beq(rw.rec[3], 0.0f) && beq(rw.rec[4], 0.5f));
    {  // 骨骼平移后命中位置随之移动
        bones[0].transform = mat_translate(0.0f, 0.5f, 0.0f);
        std::unique_ptr<Direct> D2(make_direct({b}, bones));
        if (!D2->ok()) return;
        CRes r0 = call_c(*D2, 0, 1, V3{0.3f, 0.04f, 0.2f}, 0.05f);  // 平面抬至 y = 0.5：必命中
        CHECK(beq(r0.hit, 1.0f));
        CHECK(vnear(r0.p, V3{0.3f, 0.56f, 0.2f}, 1e-6f));
        CRes r1 = call_c(*D2, 0, 1, V3{0.3f, 0.54f, 0.2f}, 0.05f);  // h = -0.02
        CHECK(vnear(r1.p, V3{0.3f, 0.56f, 0.2f}, 1e-6f));
        V3 dp{};
        const OG g = o_geo(b, bones);
        CHECK(o_point(b, g, V3{0.3f, 0.54f, 0.2f}, 0.05f, &dp));
        CHECK(veq(r1.p, o_add(V3{0.3f, 0.54f, 0.2f}, dp)));
    }
    {  // 旋转骨骼：法向 transform(M, n, 0)；非轴对齐
        std::vector<MiyuraBoneTransform> rb2 = {MiyuraBoneTransform{30, mat_rot_z(0.6, 0.1f, 0.2f, 0.0f)}};
        std::unique_ptr<Direct> D3(make_direct({b}, rb2));
        if (!D3->ok()) return;
        Rng rg{99u};
        int hits = 0;
        for (int i = 0; i < 100; ++i) {
            const V3 q = rg.v3(0.6f);
            CRes r = call_c(*D3, 0, 2, q, 0.05f);
            V3 dp{};
            const OG g = o_geo(b, rb2);
            const bool hit = o_point(b, g, q, 0.05f, &dp);
            hits += hit ? 1 : 0;
            ++tfw::checks();
            if (hit != (r.hit == 1.0f) || (hit && !veq(r.p, o_add(q, dp)))) tfw::report_fail(__FILE__, __LINE__, "rotated plane oracle");
            if (hit && !(beq(r.rec[1], g.n.x) && beq(r.rec[2], g.n.y) && beq(r.rec[3], g.n.z))) tfw::report_fail(__FILE__, __LINE__, "rotated plane n_w");
        }
        CHECK(hits > 10);
    }
    {  // 微穿透 h = -1e-4（h² < ε）：绕过 q_c 门限仍写入接触记录；非平面形状同一量级穿透不写
        Col pl = mk_plane(0, V3{0, 0, 0}, n, 0.0f);
        std::unique_ptr<Direct> D(make_direct({pl}));
        if (!D->ok()) return;
        const V3 q{0.0f, 0.05f - 1.0e-4f, 0.0f};
        CRes r = call_c(*D, 0, 1, q, 0.05f);
        CHECK(beq(r.hit, 1.0f));
        CHECK(r.rec[0] == 1.0f && beq(r.rec[2], 1.0f) && beq(r.rec[4], 0.5f));
        // 非平面形状：同量级微穿透（q_c <= ε）仍命中并计数，但不改写接触记录
        Col cn = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.05f, 0.05f);
        std::unique_ptr<Direct> D2(make_direct({cn}));
        if (!D2->ok()) return;
        CRes r2 = call_c(*D2, 0, 1, V3{0.5f, 0.1f - 1.0e-4f, 0.0f}, 0.05f);
        CHECK(beq(r2.hit, 1.0f));
        CHECK(rec_all_zero(r2.rec));
    }
}

// 骨骼并集：layout 的 collision_bone_count、缺失/多余/重复骨骼的帧输入被拒（修订）
TEST(c_x4_4b_bone_union_layout_and_frame_check) {
    Setup s;
    r3::build_base_model(s.m);  // 模型骨骼 {7, 8, 9, 10}
    Col a = mk_plane(0, V3{0, -5, 0}, V3{0, 1, 0}, 0.0f);
    a.ba = 20;
    Col b = mk_cone(1, V3{0, 0, 50}, V3{0, 0, 51}, 0.1f, 0.1f);
    b.ba = 21;
    b.bb = 7;  // 与模型骨骼重叠：去重
    Col c = mk_icap(2, V3{0, 0, 0}, V3{0, 1, 0}, 1.0e5f);
    c.ba = 20;  // 与 a 重叠
    c.bb = 22;
    Params p = x4_params({a, b, c});
    s.add_ext(4, p);
    Inst I(s.config());
    if (!I.p) return;
    MiyuraInstanceLayout lay{};
    lay.struct_size = sizeof lay;
    CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
    CHECK_EQ(lay.collision_bone_count, 7u);  // {7,8,9,10} ∪ {20,21,22}
    Output o(total_nodes(s.m), total_terminals(s.m));
    auto stepwith = [&](std::vector<uint32_t> ids) {
        Frame f = make_frame(s.m, completed(I.p) + 1, 1.0f);
        for (uint32_t id : ids) f.bones.push_back(MiyuraBoneTransform{id, mat_identity()});
        f.finalize();
        return miyura_step(I.p, &f.in, &o.out);
    };
    CHECK_EQ(stepwith({7, 8, 9, 10}), MIYURA_ERR_INVALID_ARGUMENT);                    // 缺扩展骨骼
    CHECK_EQ(stepwith({7, 8, 9, 10, 20, 21}), MIYURA_ERR_INVALID_ARGUMENT);            // 缺 22
    CHECK_EQ(stepwith({7, 8, 9, 10, 20, 21, 22, 99}), MIYURA_ERR_INVALID_ARGUMENT);    // 多余
    CHECK_EQ(stepwith({7, 8, 9, 10, 20, 21, 22, 22}), MIYURA_ERR_INVALID_ARGUMENT);    // 重复
    CHECK_EQ(stepwith({22, 21, 20, 10, 9, 8, 7}), MIYURA_OK);                          // 次序无关
    // 无扩展实例的骨骼集合不变
    Setup s0;
    r3::build_base_model(s0.m);
    Inst I0(s0.config());
    if (!I0.p) return;
    CHECK_EQ(miyura_query_instance_layout(I0.p, &lay), MIYURA_OK);
    CHECK_EQ(lay.collision_bone_count, 4u);
}

// ================================================================ 点碰撞次序：动态 → X4 → 主缓存；skip_static_collision 与二级层开关
TEST(c_x4_5_point_order_dynamic_x4_static_and_switches) {
    // 链 0（分阶段群组）节点 1 位于 (0.5, 0, 0)：动态球（中心 (0.5,-0.1,0)，半径 0.2）→ X4 内含球（中心 (0.5,0,0)，半径 0.15）→ 静态主球（骨骼 7）
    CS c0;
    c0.N = 2;
    c0.L = 0.5f;  // 节点恰在距根 L 处：阶段 B/E 的骨长约束不改动位置
    c0.rot[0] = c0.rot[1] = c0.rot[2] = 0.0f;
    c0.pos = {V3{0.5f, 0.0f, 0.0f}};
    Col isph = mk_isph(0, V3{0.5f, 0.0f, 0.0f}, 0.15f);  // R_in = 0.1
    Col isph2 = isph;
    isph2.flags = 2;  // secondary_layer
    auto build = [&](const Params* x4, bool skip, bool sec_env) {
        auto edit = [&](Setup& s) {
            MiyuraStaticCollider sc{};
            sc.type = MIYURA_COLLIDER_SPHERE;
            sc.bone_id_a = 7;
            sc.bone_id_b = NONE;
            sc.radius = 0.4f;
            sc.point_a = MiyuraVec3{0.5f, 0.5f, 0.0f};
            s.m.prim[0].push_back(sc);
        };
        Setup s = make_setup({c0}, {}, x4, {Rec{REC_A, PT_C}, Rec{REC_B, PT_P3}}, edit);
        auto tw = [skip, sec_env](Frame& f) {
            MiyuraDynamicCollider d{};
            d.type = 1;
            d.radius = 0.2f;
            d.friction = 1.0f;
            d.point_a = MiyuraVec3{0.5f, -0.1f, 0.0f};
            f.dyn.push_back(d);
            f.ctl[0].dynamic_collider_offset = 0;
            f.ctl[0].dynamic_collider_count = 1;
            f.ctl[0].skip_static_collision = skip ? 1 : 0;
            f.ctl[0].enable_secondary_env = sec_env ? 1 : 0;
        };
        return std::unique_ptr<Sim>(new Sim(std::move(s), {c0}, {MiyuraBoneTransform{7, mat_identity()}}, tw));
    };
    Params px = x4_params({isph});
    Params ps = x4_params({isph2});
    FrameSpec fs;
    auto run = [&](const Params* x4, bool skip, bool sec, V3* c_rec, V3* p3_rec) {
        auto S = build(x4, skip, sec);
        if (!S->ok()) return false;
        S->prime();
        Output o = S->mkout();
        CHECK_EQ(S->step(fs, o), MIYURA_OK);
        const auto rc = S->tr->at(REC_A, PT_C, 0, 1);
        const auto r3p = S->tr->at_chain(REC_B, PT_P3, 0);
        CHECK_EQ(rc.size(), 1u);
        CHECK_EQ(r3p.size(), 1u);
        if (rc.size() != 1 || r3p.size() != 1) return false;
        *c_rec = rc[0];
        *p3_rec = r3p[0];
        return true;
    };
    V3 t_c{}, t_p3{}, x_c{}, x_p3{};
    if (!run(nullptr, false, false, &t_c, &t_p3) || !run(&px, false, false, &x_c, &x_p3)) return;
    // 孪生：动态球推至 y = 0.15（距球心 R = 0.25）
    CHECK(vnear(t_c, V3{0.5f, 0.15f, 0.0f}, 1e-6f));
    // X4 在动态之后：以孪生记录为输入的 oracle
    V3 dp{};
    const OG g = o_geo(isph, {});
    CHECK(o_point(isph, g, t_c, 0.05f, &dp));
    CHECK(veq(x_c, o_add(t_c, dp)));
    CHECK(vnear(x_c, V3{0.5f, 0.1f, 0.0f}, 1e-5f));
    // 静态主缓存在 X4 之后：P3 记录 = 静态球 (0.5,0.5,0) R = 0.45 对 X4 输出点的
    V3 sp{};
    CHECK(miyura::point_sphere(x_c, V3{0.5f, 0.5f, 0.0f}, 0.05f + 0.4f, &sp));
    CHECK(veq(x_p3, o_add(x_c, sp)));
    CHECK(vnear(x_p3, V3{0.5f, 0.05f, 0.0f}, 1e-5f));
    // 孪生的静态球直接作用于动态之后的点
    CHECK(vnear(t_p3, V3{0.5f, 0.05f, 0.0f}, 1e-5f));
    // skip_static_collision = 1：X4 全部跳过（与孪生逐位相同），动态球照常命中
    V3 s_c{}, s_p3{}, s0_c{}, s0_p3{};
    if (run(&px, true, false, &s_c, &s_p3) && run(nullptr, true, false, &s0_c, &s0_p3)) {
        CHECK(veq(s_c, s0_c));
        CHECK(veq(s_p3, s0_p3));
        CHECK(vnear(s_c, V3{0.5f, 0.15f, 0.0f}, 1e-6f));
    }
    // secondary_layer 记录：enable_secondary_env = 0 跳过，= 1 生效
    V3 e0_c{}, e0_p3{}, e1_c{}, e1_p3{};
    if (run(&ps, false, false, &e0_c, &e0_p3)) CHECK(veq(e0_c, t_c));
    if (run(&ps, false, true, &e1_c, &e1_p3)) CHECK(veq(e1_c, x_c));
}

// 两条管线（分阶段群组与单链顺序）下四种扩展图元与骨骼绑定的点碰撞，逐节点与 oracle 逐位一致
TEST(c_x4_5b_pipelines_point_collision_oracle) {
    for (uint8_t mode : {static_cast<uint8_t>(MIYURA_COMPUTE_MODE_GROUP_PREFERRED), static_cast<uint8_t>(MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY)}) {
        std::vector<CS> cs(2);
        cs[0].N = 4;
        cs[0].cmode = mode;
        cs[0].pos = {V3{0.5f, 0.19f, 0.0f}, V3{0.9f, 0.05f, 0.1f}, V3{-0.3f, 0.4f, 0.2f}};
        cs[1].N = 4;
        cs[1].cmode = mode;
        cs[1].pos = {V3{0.2f, 0.02f, 0.0f}, V3{0.1f, 0.6f, 0.0f}, V3{1.4f, 0.1f, 0.0f}};
        std::vector<Col> cols;
        for (uint32_t ch = 0; ch < 2; ++ch) {
            Col a = mk_cone(ch, V3{0, 0, 0}, V3{1, 0, 0}, 0.2f, 0.1f);
            a.ba = 20;
            a.bb = 21;
            a.fr = 0.7f;
            cols.push_back(a);
            Col b = mk_isph(ch, V3{0.0f, 0.0f, 0.0f}, 1.0f);
            b.ba = 20;
            b.tf = 0.25f;
            cols.push_back(b);
            Col c = mk_icap(ch, V3{0, 0.2f, 0}, V3{1, 0.2f, 0}, 0.45f);
            c.bb = 22;
            cols.push_back(c);
            Col d = mk_plane(ch, V3{0, 0.0f, 0}, V3{0.6f, 0.8f, 0.0f}, 0.01f);
            d.ba = 22;
            cols.push_back(d);
        }
        std::vector<MiyuraBoneTransform> bones = {MiyuraBoneTransform{20, mat_translate(0.0f, 0.02f, 0.0f)},
                                                  MiyuraBoneTransform{21, mat_translate(0.1f, -0.05f, 0.0f)},
                                                  MiyuraBoneTransform{22, mat_rot_z(0.3, 0.0f, -0.1f, 0.0f)}};
        Params p = x4_params(cols);
        Setup sx = make_setup(cs, {20, 21, 22}, &p, {Rec{REC_A, PT_C}});
        Setup st = make_setup(cs, {20, 21, 22}, nullptr, {Rec{REC_A, PT_C}});
        Sim X(std::move(sx), cs, bones), T(std::move(st), cs, bones);
        if (!X.ok() || !T.ok()) return;
        X.prime();
        T.prime();
        Output ox = X.mkout(), ot = T.mkout();
        FrameSpec fs;
        CHECK_EQ(X.step(fs, ox), MIYURA_OK);
        CHECK_EQ(T.step(fs, ot), MIYURA_OK);
        int changed = 0;
        for (uint32_t ch = 0; ch < 2; ++ch)
            for (uint32_t i = 1; i < 4; ++i) {
                const auto rt = T.tr->at(REC_A, PT_C, ch, i), rx = X.tr->at(REC_A, PT_C, ch, i);
                CHECK_EQ(rt.size(), 3u);
                CHECK_EQ(rx.size(), 3u);
                if (rt.size() != 3 || rx.size() != 3) return;
                V3 pn = rt[i - 1];
                for (const Col& c : cols) {
                    if (c.chain != ch) continue;
                    V3 dp{};
                    if (o_point(c, o_geo(c, bones), pn, 0.05f, &dp)) pn = o_add(pn, dp);
                }
                ++tfw::checks();
                if (!veq(rx[i - 1], pn)) tfw::report_fail(__FILE__, __LINE__, "pipeline mode " + std::to_string(mode) + " chain " + std::to_string(ch) + " node " + std::to_string(i) + ": " + vs(rx[i - 1]) + " vs " + vs(pn));
                if (!veq(rx[i - 1], rt[i - 1])) ++changed;
            }
        CHECK(changed >= 4);
        CHECK(ext_clean(X.p()));  // 同步内写入的记录由 V1 消费复位
    }
}

// ================================================================ 线段碰撞
TEST(c_x4_6_segment_cone_branches_direct) {
    Col base = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.2f, 0.4f);
    base.flags = 1;
    std::unique_ptr<Direct> D(make_direct({base}, {}, 3, MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1));
    if (!D->ok()) return;
    int tag_seen[7] = {0, 0, 0, 0, 0, 0, 0}, tag_hit[7] = {0, 0, 0, 0, 0, 0, 0};
    Rng rg{2024u};
    auto run_case = [&](const Col& c, V3 S0, V3 S1, float rseg, bool lock) {
        D->set_hot(c);
        D->clear_recs();
        V3 s0 = S0, s1 = S1;
        float hn = 2.0f, hf = 5.0f, mn = 0.9f, mf = 0.8f;
        const uint32_t node = lock ? 1u : 2u;
        ex::DInlineView v{0, 0, node, 1.0f, rseg, lock, &s0, &s1, &hn, &hf, &mn, &mf, &D->ctl};
        ex::HookCtx cx = D->ctx(0, &v);
        ex::x4_descriptor()->hook(ex::PT_D_INLINE, cx);
        const OG g = o_geo(c, {});
        const OSeg o = o_seg_cone(c, g, S0, S1, rseg);
        ++tfw::checks();
        if (o.tag >= 0) {
            ++tag_seen[o.tag];
            if (o.hit) ++tag_hit[o.tag];
        }
        V3 e0 = S0, e1 = S1;
        float ehn = 2.0f, ehf = 5.0f, emn = 0.9f, emf = 0.8f;
        float rf[5] = {0, 0, 0, 0, 0}, rn[5] = {0, 0, 0, 0, 0};
        bool wf = false, wn = false;
        if (o.hit) {
            if (lock) {
                e1 = o_add(S1, o.dp);
            } else {
                e0 = o_add(S0, o_mul(1.0f - o.t, o.dp));
                e1 = o_add(S1, o_mul(o.t, o.dp));
            }
            ehf = 6.0f;
            emf = o_min(0.8f, c.fr);
            wf = o_contact(c, g, o.dp, rf);
            if (!lock) {
                ehn = 3.0f;
                emn = o_min(0.9f, c.fr);
                wn = o_contact(c, g, o.dp, rn);
            }
        }
        float gf[5], gn[5];
        D->get_rec(0, node, gf);
        if (!lock) D->get_rec(0, node - 1, gn);
        else std::memset(gn, 0, sizeof gn);
        const bool ok = veq(s0, e0) && veq(s1, e1) && beq(hn, ehn) && beq(hf, ehf) && beq(mn, emn) && beq(mf, emf) &&
                        (wf ? rec_is(gf, rf) : rec_all_zero(gf)) && (wn ? rec_is(gn, rn) : rec_all_zero(gn));
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__, "segment cone mismatch tag " + std::to_string(o.tag) + " lock " + std::to_string(lock) + " S1 " + vs(s1) + " vs " + vs(e1));
    };
    for (int n = 0; n < 1500; ++n) {  // 非平行解析分支
        Col c = mk_cone(0, rg.v3(0.8f), rg.v3(0.8f), 0.05f + 0.2f * (rg.next() + 1.0f), 0.05f + 0.3f * (rg.next() + 1.0f));
        c.flags = 1;
        c.fr = 0.5f * (rg.next() + 1.0f);
        c.tf = 0.5f * (rg.next() + 1.0f);
        run_case(c, rg.v3(0.8f), rg.v3(0.8f), 0.05f + 0.1f * (rg.next() + 1.0f), (n % 3) == 0);
    }
    for (int n = 0; n < 200; ++n) {  // 碰撞体轴退化（q_b <= ε）
        const V3 A = rg.v3(0.5f);
        Col c = mk_cone(0, A, o_add(A, V3{0.0003f, 0.0f, 0.0f}), 0.1f + 0.2f * (rg.next() + 1.0f), 0.5f);
        c.flags = 1;
        run_case(c, rg.v3(0.6f), rg.v3(0.6f), 0.05f, (n % 2) == 0);
    }
    for (int n = 0; n < 200; ++n) {  // 骨段退化（q_a <= ε 且 q_b > ε）
        Col c = mk_cone(0, rg.v3(0.5f), rg.v3(0.5f), 0.1f + 0.2f * (rg.next() + 1.0f), 0.1f + 0.2f * (rg.next() + 1.0f));
        c.flags = 1;
        const V3 S0 = rg.v3(0.6f);
        run_case(c, S0, o_add(S0, V3{0.0f, 0.0004f, 0.0f}), 0.05f, (n % 2) == 1);
    }
    for (int n = 0; n < 3000; ++n) {  // 近平行四端点回退（候选 0..3）
        const V3 dir = V3{1.0f, 0.0f, 0.0f};
        const V3 A = rg.v3(0.3f);
        const float lb = 0.5f + 0.5f * (rg.next() + 1.0f);
        const float la = 0.2f + 0.8f * (rg.next() + 1.0f);
        Col c = mk_cone(0, A, o_add(A, o_mul(lb, dir)), 0.1f + 0.2f * (rg.next() + 1.0f), 0.05f + 0.3f * (rg.next() + 1.0f));
        c.flags = 1;
        const V3 S0 = o_add(A, V3{(rg.next() * 0.8f), 0.05f * rg.next(), 0.05f * rg.next()});
        const V3 S1 = o_add(S0, V3{la, 1.0e-6f * rg.next(), 1.0e-6f * rg.next()});
        run_case(c, S0, S1, 0.05f + 0.05f * (rg.next() + 1.0f), (n % 2) == 0);
    }
    for (int t = 0; t < 7; ++t) {
        ++tfw::checks();
        if (tag_seen[t] == 0) tfw::report_fail(__FILE__, __LINE__, "branch tag " + std::to_string(t) + " never evaluated");
    }
    CHECK(tag_hit[2] > 100);
    CHECK(tag_hit[0] > 5);
    CHECK(tag_hit[1] > 5);
    for (int t = 3; t < 7; ++t) CHECK(tag_hit[t] > 5);
}

TEST(c_x4_6b_segment_endpoint_kinds_and_lock_start) {
    for (uint32_t kind = 2; kind <= 4; ++kind) {
        Col base;
        switch (kind) {
            case 2: base = mk_isph(0, V3{0, 0, 0}, 0.5f); break;
            case 3: base = mk_icap(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.4f); break;
            default: base = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.02f); break;
        }
        base.flags = 1;
        std::unique_ptr<Direct> D(make_direct({base}, {}, 3, MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1));
        if (!D->ok()) return;
        Rng rg{static_cast<uint32_t>(555u + kind)};
        int hits_far = 0, hits_near = 0;
        for (int n = 0; n < 600; ++n) {
            Col c = base;
            if (kind == 2) c = mk_isph(0, rg.v3(0.4f), 0.2f + 0.4f * (rg.next() + 1.0f));
            else if (kind == 3) c = mk_icap(0, rg.v3(0.5f), rg.v3(0.5f), 0.2f + 0.3f * (rg.next() + 1.0f));
            else {
                V3 nn = rg.v3(1.0f);
                const float l = miyura::sqrt_f32(o_len2(nn));
                nn = o_mul(1.0f / (l > 0.1f ? l : 1.0f), nn);
                c = mk_plane(0, rg.v3(0.3f), nn, 0.02f);
            }
            c.flags = 1;
            c.fr = 0.5f * (rg.next() + 1.0f);
            c.tf = 0.5f * (rg.next() + 1.0f);
            D->set_hot(c);
            const bool lock = (n % 3) == 0;
            const uint32_t node = lock ? 1u : 2u;
            const V3 S0 = rg.v3(0.9f), S1 = rg.v3(0.9f);
            const float rseg = 0.05f * (rg.next() + 1.0f);
            D->clear_recs();
            V3 s0 = S0, s1 = S1;
            float hn = 1.0f, hf = 1.0f, mn = 1.0f, mf = 1.0f;
            ex::DInlineView v{0, 0, node, 1.0f, rseg, lock, &s0, &s1, &hn, &hf, &mn, &mf, &D->ctl};
            ex::HookCtx cx = D->ctx(0, &v);
            ex::x4_descriptor()->hook(ex::PT_D_INLINE, cx);
            // oracle：先 S1，后 S0（lock_start 跳过 S0）
            const OG g = o_geo(c, {});
            V3 e0 = S0, e1 = S1;
            float ehn = 1.0f, ehf = 1.0f, emn = 1.0f, emf = 1.0f;
            float rf[5] = {0, 0, 0, 0, 0}, rn[5] = {0, 0, 0, 0, 0};
            bool wf = false, wn = false;
            V3 dp{};
            if (o_point(c, g, S1, rseg, &dp)) {
                e1 = o_add(S1, dp);
                ehf = 2.0f;
                emf = o_min(1.0f, c.fr);
                wf = o_contact(c, g, dp, rf);
                ++hits_far;
            }
            if (!lock && o_point(c, g, S0, rseg, &dp)) {
                e0 = o_add(S0, dp);
                ehn = 2.0f;
                emn = o_min(1.0f, c.fr);
                wn = o_contact(c, g, dp, rn);
                ++hits_near;
            }
            float gf[5], gn[5] = {0, 0, 0, 0, 0};
            D->get_rec(0, node, gf);
            if (!lock) D->get_rec(0, node - 1, gn);
            ++tfw::checks();
            const bool ok = veq(s0, e0) && veq(s1, e1) && beq(hn, ehn) && beq(hf, ehf) && beq(mn, emn) && beq(mf, emf) &&
                            (wf ? rec_is(gf, rf) : rec_all_zero(gf)) && (wn ? rec_is(gn, rn) : rec_all_zero(gn));
            if (!ok) tfw::report_fail(__FILE__, __LINE__, "endpoint kind " + std::to_string(kind) + " lock " + std::to_string(lock) + " mismatch");
            if (lock && (!veq(s0, S0) || !beq(hn, 1.0f))) tfw::report_fail(__FILE__, __LINE__, "lock_start moved S0");
        }
        CHECK(hits_far > 30);
        CHECK(hits_near > 20);
    }
    // apply_in_segment = 0 的记录不参与；仅自身骨段（seg_chain != chain 跳过）；secondary_layer 需 enable_secondary_env
    Col c = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    Col c0 = c;
    Col c2 = c;
    c.flags = 0;
    c0.flags = 1;
    c2.flags = 3;
    auto run = [&](const Col& col, uint32_t seg_chain, uint8_t sec) {
        std::unique_ptr<Direct> D(make_direct({col}, {}, 3, MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1));
        if (!D->ok()) return false;
        D->ctl.enable_secondary_env = sec;
        V3 s0{0, 0.5f, 0}, s1{0, -0.2f, 0};
        float hn = 0, hf = 0, mn = 1, mf = 1;
        ex::DInlineView v{0, seg_chain, 2, 1.0f, 0.05f, false, &s0, &s1, &hn, &hf, &mn, &mf, &D->ctl};
        ex::HookCtx cx = D->ctx(0, &v);
        ex::x4_descriptor()->hook(ex::PT_D_INLINE, cx);
        return !beq(hf, 0.0f);
    };
    CHECK(!run(c, 0, 1));    // apply_in_segment = 0
    CHECK(run(c0, 0, 0));    // 参与
    CHECK(!run(c0, 1, 0));   // 同伴骨段（seg_chain != chain）不参与
    CHECK(!run(c2, 0, 0));   // secondary_layer 且 enable_secondary_env = 0
    CHECK(run(c2, 0, 1));
}

// 管线：D-内联仅作用于自身骨段，同伴骨段与同伴链不被触碰；逐骨段与 oracle 逐位一致
TEST(c_x4_6c_segment_pipeline_self_only) {
    std::vector<CS> cs(2);
    cs[0].N = 4;
    cs[0].colmode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    cs[0].pos = {V3{0.6f, 0.0f, 0.0f}, V3{0.6f, 0.8f, 0.0f}, V3{0.6f, 1.6f, 0.0f}};
    cs[0].comps = {{1, MiyuraCompanionRef{1, 1}}, {2, MiyuraCompanionRef{1, 2}}, {3, MiyuraCompanionRef{1, 3}}};
    cs[1].N = 4;
    cs[1].pos = {V3{0.0f, 0.0f, 0.3f}, V3{0.0f, 0.8f, 0.3f}, V3{0.0f, 1.6f, 0.3f}};
    Col a = mk_cone(0, V3{0.3f, 0.2f, 0.0f}, V3{0.3f, 1.4f, 0.0f}, 0.4f, 0.3f);  // 穿过链 0 的骨段，也包住链 1 的部分
    a.flags = 1;
    Col b = mk_cone(0, V3{-0.5f, 0.1f, 0.3f}, V3{0.5f, 1.2f, 0.3f}, 0.6f, 0.6f);
    b.flags = 1;
    Params p = x4_params({a, b});
    Setup sx = make_setup(cs, {}, &p, {Rec{REC_A, PT_D}, Rec{REC_B, PT_C}});
    Setup st = make_setup(cs, {}, nullptr, {Rec{REC_A, PT_D}});
    Sim X(std::move(sx), cs), T(std::move(st), cs);
    if (!X.ok() || !T.ok()) return;
    X.prime();
    T.prime();
    Output ox = X.mkout(), ot = T.mkout();
    FrameSpec fs;
    CHECK_EQ(X.step(fs, ox), MIYURA_OK);
    CHECK_EQ(T.step(fs, ot), MIYURA_OK);
    // 孪生：无命中，各调用位置的链位置恒为初值 P0
    const auto P0 = X.tr->at(REC_B, PT_C, 0, 3);  // X4 点碰撞（阶段 C）全部完成后的链位置 = 阶段 D 初值
    CHECK_EQ(P0.size(), 3u);
    if (P0.size() != 3) return;
    std::vector<V3> cur = P0;
    const V3 root{0.0f, 0.0f, 0.0f};
    int moved = 0;
    for (uint32_t j = 1; j <= 3; ++j) {
        V3 S0 = j == 1 ? root : cur[j - 2], S1 = cur[j - 1];
        const bool lock = (j == 1);
        for (const Col& c : {a, b}) {
            const OG g = o_geo(c, {});
            const OSeg o = o_seg_cone(c, g, S0, S1, 0.05f);
            if (!o.hit) continue;
            if (lock) {
                S1 = o_add(S1, o.dp);
            } else {
                S0 = o_add(S0, o_mul(1.0f - o.t, o.dp));
                S1 = o_add(S1, o_mul(o.t, o.dp));
            }
        }
        if (j >= 2) cur[j - 2] = S0;
        cur[j - 1] = S1;
        const auto rx = X.tr->at(REC_A, PT_D, 0, j, 0);
        CHECK_EQ(rx.size(), 3u);
        if (rx.size() != 3) return;
        for (uint32_t k = 0; k < 3; ++k) {
            ++tfw::checks();
            if (!veq(rx[k], cur[k])) tfw::report_fail(__FILE__, __LINE__, "segment pipeline j=" + std::to_string(j) + " node " + std::to_string(k + 1) + " " + vs(rx[k]) + " vs " + vs(cur[k]));
            if (!veq(rx[k], P0[k])) ++moved;
        }
        // 同伴骨段调用（aux = 链 1）：链 0 的 X4 不触碰链 1：位置记录中链 1 不在其中，改看链 1 的同伴调用后链 0 位置的延续
    }
    CHECK(moved >= 2);
    // 链 1 的 D 调用（seg_chain == 1，同伴骨段）发生时，X4 对链 1 骨段无作用：P3 前位置由核心推进，链 1 最终位置与孪生一致
    const auto x1 = X.tr->at_chain(REC_A, PT_D, 1);
    CHECK(x1.empty());  // 链 1 无 collision_mode，不产生 D-内联调用
    CHECK(ext_clean(X.p()));
}

// ================================================================ 切向摩擦（V1）
TEST(c_x4_7_tangential_friction_unit) {
    Col pl = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    std::unique_ptr<Direct> D(make_direct({pl}));
    if (!D->ok()) return;
    const V3 vel{0.1f, 0.05f, 0.0f};
    auto run = [&](V3 n, float mu, float has, V3 v0, float* rec_after_out = nullptr) {
        float rec[5] = {has, n.x, n.y, n.z, mu};
        D->clear_recs();
        D->put_rec(0, 1, rec);
        V3 v = v0;
        ex::V1View vv{0, 1, 1.0f, 1.0f, &v};
        ex::HookCtx cx = D->ctx(0, &vv);
        ex::x4_descriptor()->hook(ex::PT_V1, cx);
        float after[5];
        D->get_rec(0, 1, after);
        if (rec_after_out) std::memcpy(rec_after_out, after, 20);
        return v;
    };
    {  // 法向 (0,1,0)：v_n = 0.05，v_t = (0.1, 0, 0)，μ = 0.5 → (0.05, 0.05, 0)
        float after[5];
        V3 r = run(V3{0, 1, 0}, 0.5f, 1.0f, vel, after);
        CHECK(vnear(r, V3{0.05f, 0.05f, 0.0f}, 1e-7f));
        CHECK(veq(r, o_tang(vel, V3{0, 1, 0}, 0.5f)));
        CHECK(rec_all_zero(after));  // 记录复位
    }
    {  // 非轴对齐法向 (0.6, 0.8, 0)
        const V3 n{0.6f, 0.8f, 0.0f};
        float after[5];
        V3 r = run(n, 0.5f, 1.0f, vel, after);
        CHECK(veq(r, o_tang(vel, n, 0.5f)));
        CHECK(rec_all_zero(after));
    }
    {  // mu_t == +0.0f：跳过分解，v 逐位不变（对任意法向，含非轴对齐），记录复位
        for (V3 n : {V3{0, 1, 0}, V3{0.6f, 0.8f, 0.0f}, V3{0.36f, -0.48f, 0.8f}}) {
            float after[5];
            V3 r = run(n, 0.0f, 1.0f, vel, after);
            CHECK(veq(r, vel));
            CHECK(rec_all_zero(after));
        }
    }
    {  // has_contact == 0：零运算、零写入（记录其余字节不被触碰）
        float rec[5] = {0.0f, 0.6f, 0.8f, 0.0f, 0.5f};
        D->clear_recs();
        D->put_rec(0, 1, rec);
        V3 v = vel;
        ex::V1View vv{0, 1, 1.0f, 0.0f, &v};
        ex::HookCtx cx = D->ctx(0, &vv);
        ex::x4_descriptor()->hook(ex::PT_V1, cx);
        float after[5];
        D->get_rec(0, 1, after);
        CHECK(veq(v, vel));
        CHECK(rec_is(after, rec));
    }
    {  // μ_t = 1：切向全部衰减
        V3 r = run(V3{0, 1, 0}, 1.0f, 1.0f, vel);
        CHECK(vnear(r, V3{0.0f, 0.05f, 0.0f}, 1e-7f));
    }
    {  // 随机逐位 oracle
        Rng rg{31337u};
        for (int i = 0; i < 300; ++i) {
            V3 n = rg.v3(1.0f);
            const float l = miyura::sqrt_f32(o_len2(n));
            n = o_mul(1.0f / (l > 0.1f ? l : 1.0f), n);
            const float mu = 0.5f * (rg.next() + 1.0f);
            const V3 v0 = rg.v3(0.2f);
            V3 r = run(n, mu, 1.0f, v0);
            ++tfw::checks();
            if (!veq(r, mu > 0.0f ? o_tang(v0, n, mu) : v0)) tfw::report_fail(__FILE__, __LINE__, "V1 oracle");
        }
    }
}

// 管线：V1 在之后消费接触记录；两种管线下节点速度与 oracle 逐位一致，无接触节点不受影响
TEST(c_x4_7b_tangential_pipeline) {
    for (uint8_t mode : {static_cast<uint8_t>(MIYURA_COMPUTE_MODE_GROUP_PREFERRED), static_cast<uint8_t>(MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY)}) {
        for (int normal_kind = 0; normal_kind < 2; ++normal_kind) {
            // 节点恰在距前驱 L = 0.5 处（阶段 B/E 的骨长约束不改动位置），骨轴朝 +X
            std::vector<CS> cs(1);
            cs[0].N = 4;
            cs[0].L = 0.5f;
            cs[0].cmode = mode;
            cs[0].rot[0] = cs[0].rot[1] = cs[0].rot[2] = 0.0f;
            cs[0].pos = {V3{0.5f, 0.0f, 0.0f}, V3{0.5f, 0.5f, 0.0f}, V3{0.5f, 1.0f, 0.0f}};
            const V3 n = normal_kind == 0 ? V3{0, 1, 0} : V3{0.6f, 0.8f, 0.0f};
            auto mkp = [&](float tf) {
                Col c = mk_plane(0, V3{0.5f, 0.0f, 0.0f}, n, 0.0f);
                c.tf = tf;
                c.fr = 1.0f;
                return x4_params({c});
            };
            Params p0 = mkp(0.0f), p5 = mkp(0.5f);
            Sim A(make_setup(cs, {}, &p0, {}), cs), B(make_setup(cs, {}, &p5, {}), cs);
            if (!A.ok() || !B.ok()) return;
            A.prime();
            B.prime();
            Output oa = A.mkout(), ob = B.mkout();
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.0f, 0.0f, 0.05f}, MiyuraVec3{0.0f, 0.0f, 0.0f}, MiyuraVec3{0.0f, 0.0f, 0.0f}}};
            CHECK_EQ(A.step(fs, oa), MIYURA_OK);
            CHECK_EQ(B.step(fs, ob), MIYURA_OK);
            const auto SA = A.sv(), SB = B.sv();
            const uint32_t fl = A.p()->model.chains[0].flat;
            // 节点 1（接触）：B 的速度 = 切向衰减(A 的速度)；节点 2、3（无接触）：逐位不变
            const V3 vA = SA.v[fl + 1], vB = SB.v[fl + 1];
            ++tfw::checks();
            if (!veq(vB, o_tang(vA, n, 0.5f))) tfw::report_fail(__FILE__, __LINE__, "pipeline V1 node1 " + vs(vB) + " vs " + vs(o_tang(vA, n, 0.5f)));
            const float vnA = o_dot(vA, n);
            const V3 vt = o_sub(vA, V3{vnA * n.x, vnA * n.y, vnA * n.z});
            CHECK(o_len2(vt) > 1.0e-8f);  // 切向分量非平凡
            CHECK(!veq(vA, vB));
            CHECK(veq(SA.v[fl + 2], SB.v[fl + 2]));
            CHECK(veq(SA.v[fl + 3], SB.v[fl + 3]));
            CHECK(veq(SA.p[fl + 1], SB.p[fl + 1]));  // 位置不受切向摩擦影响
            CHECK(ext_clean(A.p()) && ext_clean(B.p()));
        }
    }
}

// ================================================================ 接触记录清洁性
TEST(c_x4_8_contact_cleanliness_snapshot_rollback) {
    std::vector<CS> cs(2);
    cs[0].N = 3;
    cs[0].zero_phys = false;
    cs[0].pos = {V3{0.3f, 0.02f, 0.0f}, V3{0.4f, 0.03f, 0.0f}};
    cs[1].N = 3;
    cs[1].cmode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    cs[1].pos = {V3{0.2f, 0.01f, 0.0f}, V3{0.3f, 0.5f, 0.0f}};
    Col a = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f), b = mk_plane(1, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    Params p = x4_params({a, b});
    Setup s = make_setup(cs, {}, &p, {}, [](Setup& st) {
        st.m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        st.m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
        st.m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
        st.m.cfg.time_adapter.max_substeps = 4;
        st.m.cfg.time_adapter.teleport_distance_threshold = 50.0f;
    });
    Sim S(std::move(s), cs);
    if (!S.ok()) return;
    // 新建实例：扩展区全零
    CHECK(ext_clean(S.p()));
    const ex::ExtSlot* sl = x4_slot(S.p());
    CHECK(sl != nullptr);
    if (!sl) return;
    CHECK_EQ(sl->state_bytes, 20u * 4u);  // T = 4
    S.prime();
    Output o = S.mkout();
    FrameSpec fs;
    CHECK_EQ(S.step(fs, o), MIYURA_OK);  // 含命中
    CHECK(ext_clean(S.p()));
    // 命中确实发生：节点被推出平面
    CHECK(S.sv().p[S.p()->model.chains[0].flat + 1].y > 0.04f);
    const Bytes snap = r3::save(S.p());
    // SGEX 条目：id 4、version 1、state_bytes = 20·T，私有状态全零
    const size_t sgex = 128 + S.p()->layout.float_end;
    CHECK(std::memcmp(snap.data() + sgex, "SGEX", 4) == 0);
    CHECK_EQ(r3::rd32(snap, sgex + 8), 4u);
    CHECK_EQ(r3::rd32(snap, sgex + 12), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 16), 80u);
    for (size_t i = 0; i < 80; ++i) CHECK_EQ(snap[sgex + 20 + i], 0u);
    CHECK_EQ(r3::load(S.p(), snap), MIYURA_OK);
    // 暂存任一字节改非零后加载失败
    for (size_t off : {size_t{0}, size_t{3}, size_t{20}, size_t{47}, size_t{79}}) {
        Bytes bad = snap;
        bad[sgex + 20 + off] = 0x01;
        r3::fix_checksum(bad);
        ++tfw::checks();
        if (r3::load(S.p(), bad) != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, "tampered byte " + std::to_string(off) + " accepted");
    }
    {  // state_bytes 篡改
        Bytes bad = snap;
        r3::wr32(bad, sgex + 16, 84u);
        r3::fix_checksum(bad);
        CHECK_EQ(r3::load(S.p(), bad), MIYURA_ERR_INVALID_STATE_BLOB);
    }
    CHECK_EQ(r3::load(S.p(), snap), MIYURA_OK);
    CHECK(ext_clean(S.p()));
    // NaN 回滚：同帧链 1 命中平面，链 0 受非有限外力使整步失败；回滚后状态逐字节不变、暂存仍清洁
    const Bytes before = r3::save(S.p());
    FrameSpec bad;
    bad.force = {{MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}}, {}};
    Output o2 = S.mkout();
    const MiyuraStatus st = S.step(bad, o2);
    CHECK(st != MIYURA_OK);
    CHECK(ext_clean(S.p()));
    CHECK(r3::save(S.p()) == before);
    // 重置请求、预热、时间适配层：调用结束时均清洁
    FrameSpec rs;
    rs.dt = 0.0f;
    rs.reset = {1, 1};
    CHECK_EQ(S.step(rs, o), MIYURA_OK);
    CHECK(ext_clean(S.p()));
    Frame f = S.frame(FrameSpec{});
    MiyuraWarmupInput w = warm_input(f);
    CHECK_EQ(miyura_warmup(S.p(), &w, 3, nullptr), MIYURA_OK);
    CHECK(ext_clean(S.p()));
    {
        Frame af = S.frame(FrameSpec{});
        MiyuraTimeAdvanceInput ta = r3::adv_of(af);
        uint32_t subs = 0;
        CHECK_EQ(miyura_advance_time(S.p(), 0.03f, &ta, &o.out, &subs), MIYURA_OK);
        CHECK(ext_clean(S.p()));
    }
    CHECK_EQ(miyura_set_deferred_warmup(S.p(), 2), MIYURA_OK);
    for (int i = 0; i < 3; ++i) {
        CHECK_EQ(S.step(FrameSpec{}, o), MIYURA_OK);
        CHECK(ext_clean(S.p()));
    }
}

// ================================================================ 参数块校验与定位
namespace {
// 三链模型：链 0 分阶段群组（collision_mode 0）、链 1 分阶段群组（线段碰撞）、链 2 单链顺序管线
std::vector<CS> val_model() {
    std::vector<CS> cs(3);
    cs[0].N = 3;
    cs[1].N = 3;
    cs[1].colmode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    cs[2].N = 3;
    cs[2].cmode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    return cs;
}
Col good_iso(uint32_t chain) { return mk_isph(chain, V3{0, 0, 0}, 1.0f); }
}  // namespace

TEST(c_x4_9_validation_table_and_locations) {
    const std::vector<CS> cs = val_model();
    auto vcheck = [&](const char* name, Params p, MiyuraStatus st, uint32_t local, int32_t elem, int32_t chain) {
        Setup s = make_setup(cs, {}, nullptr, {});
        s.add_ext(4, std::move(p));
        Det r = validate(s.config());
        const bool ok = r.st == st && detail_is(r.d, st, 9, SUB_H, (4u << 16) | local, chain, -1, 0, elem);
        ++tfw::checks();
        if (!ok)
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(name) + ": st=" + std::to_string(r.st) + " field=" + tfw::hex32(r.d.field_code) + " chain=" + std::to_string(r.d.chain_index) +
                                 " node=" + std::to_string(r.d.node_index) + " elem=" + std::to_string(r.d.element_index));
    };
    auto good2 = [&]() {
        Col a = good_iso(0), b = good_iso(1);
        return std::vector<Col>{a, b};
    };
    {  // 合法：四种图元、边界值
        Col a = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 1.0e6f, 0.0f);
        a.flags = 1;
        a.fr = 0.0f;
        a.tf = 1.0f;
        Col b = mk_isph(0, V3{1, 2, 3}, 0.0f);
        b.flags = 3;
        Col c = mk_icap(1, V3{0, 0, 0}, V3{0, 1, 0}, 0.5f);
        c.ba = 5;
        c.bb = NONE;
        c.flags = 1;
        Col d = mk_plane(2, V3{0, 0, 0}, V3{0.6f, 0.8f, 0.0f}, 0.0f);
        d.ba = 6;
        Setup s = make_setup(cs, {}, nullptr, {});
        s.add_ext(4, x4_params({a, b, c, d}));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        Setup z = make_setup(cs, {}, nullptr, {});
        z.add_ext(4, x4_params({}));
        CHECK_EQ(validate(z.config()).st, MIYURA_OK);
        Col e = mk_plane(0, V3{0, 0, 0}, V3{0.0f, 1.0f, 0.005f}, 0.0f);  // |len2 - 1| = 2.5e-5 <= 1e-4
        Setup z2 = make_setup(cs, {}, nullptr, {});
        z2.add_ext(4, x4_params({e}));
        CHECK_EQ(validate(z2.config()).st, MIYURA_OK);
    }
    // L1
    vcheck("params_bytes 12", Params{{12u, 0u, 0u}}, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    vcheck("struct_size vs K", x4_params(good2(), -1, 3), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    {  // 64 位长度公式：K = 0x11111112 时 16 + 60K 在 32 位下回绕为 72
        Params p;
        p.w = {72u, 0x11111112u, 0u, 0u};
        for (int i = 0; i < 14; ++i) p.w.push_back(0u);
        vcheck("64-bit length formula", p, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    }
    // L2
    {
        Params p = x4_params(good2());
        p.w[2] = 1;
        vcheck("reserved0", p, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1, -1);
        Params q = x4_params(good2());
        q.w[3] = 0x80000000u;
        vcheck("reserved1", q, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1, -1);
    }
    vcheck("kind 5", patched(x4_params(good2()), 1, W_KIND, 5), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 1, 1);
    vcheck("kind 0", patched(x4_params(good2()), 0, W_KIND, 0), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 0, 0);
    vcheck("flags bit 2", patched(x4_params(good2()), 0, W_FLAGS, 4), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0022, 0, 0);
    vcheck("flags bit 31", patched(x4_params(good2()), 1, W_FLAGS, 0x80000001u), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0022, 1, 1);
    vcheck("L2 chain beyond M: chain_index -1", patched(patched(x4_params(good2()), 1, W_CHAIN, 9), 1, W_KIND, 5), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 1, -1);
    // L3
    {
        std::vector<Col> v = {good_iso(1), good_iso(0)};
        vcheck("chain descending", x4_params(v), MIYURA_ERR_INVALID_ARGUMENT, 0x0026, 1, 0);
        // 0x0026（偏移 0）先于 0x0023..0x0025
        Col bad = good_iso(0);
        bad.bb = 4;
        bad.pb[0] = 1.0f;
        bad.rb = 1.0f;
        std::vector<Col> w = {good_iso(1), bad};
        vcheck("0x0026 before 0x0023", x4_params(w), MIYURA_ERR_INVALID_ARGUMENT, 0x0026, 1, 0);
        std::vector<Col> w2 = {good_iso(0), bad};
        vcheck("0x0023 before 0x0024/25", x4_params(w2), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 1, 0);
        bad.bb = NONE;
        std::vector<Col> w3 = {good_iso(0), bad};
        vcheck("0x0024 before 0x0025", x4_params(w3), MIYURA_ERR_INVALID_ARGUMENT, 0x0024, 1, 0);
    }
    vcheck("kind 4 bone_b", patched(x4_params({mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f), good_iso(1)}), 0, W_BB, 3), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 0, 0);
    vcheck("kind 2 point_b -0", patched(x4_params(good2()), 1, W_PB + 1, 0x80000000u), MIYURA_ERR_INVALID_ARGUMENT, 0x0024, 1, 1);
    vcheck("kind 2 point_b z", patched(x4_params(good2()), 0, W_PB + 2, 0x00000001u), MIYURA_ERR_INVALID_ARGUMENT, 0x0024, 0, 0);
    vcheck("kind 2 radius_b", patched(x4_params(good2()), 0, W_RB, fb(0.5f)), MIYURA_ERR_INVALID_ARGUMENT, 0x0025, 0, 0);
    vcheck("kind 4 radius_b -0", patched(x4_params({mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f)}), 0, W_RB, 0x80000000u), MIYURA_ERR_INVALID_ARGUMENT, 0x0025, 0, 0);
    vcheck("kind 3 radius_b", patched(x4_params({mk_icap(0, V3{0, 0, 0}, V3{0, 1, 0}, 1.0f)}), 0, W_RB, 1u), MIYURA_ERR_INVALID_ARGUMENT, 0x0025, 0, 0);
    // L4
    vcheck("chain >= M", patched(x4_params(good2()), 1, W_CHAIN, 3), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030, 1, -1);
    {
        Col a = good_iso(2);
        a.flags = 1;
        vcheck("apply_in_segment on single-chain", x4_params({a}), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031, 0, 2);
        Col b = good_iso(0);
        b.flags = 1;  // 群组链但 collision_mode == 0：刻意允许
        Setup s = make_setup(cs, {}, nullptr, {});
        s.add_ext(4, x4_params({b}));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
        // L4 次序：chain 越界先于 flags
        Col c = good_iso(2);
        c.flags = 1;
        vcheck("L4 0x0030 before 0x0031 over records", patched(x4_params({c, good_iso(2)}), 1, W_CHAIN, 7), MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031, 0, 2);
    }
    // L5：K > 4096
    {
        std::vector<Col> v(4097, good_iso(0));
        vcheck("K = 4097", x4_params(v), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004, -1, -1);
        v.pop_back();
        Setup s = make_setup(cs, {}, nullptr, {});
        s.add_ext(4, x4_params(v));
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
    }
    // L6
    const uint32_t NAN_ = 0x7FC00000u, INF_ = 0x7F800000u;
    vcheck("point_a nan", patched(x4_params(good2()), 1, W_PA + 2, NAN_), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 1, 1);
    vcheck("point_a inf", patched(x4_params(good2()), 0, W_PA, INF_), MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0, 0);
    {
        Col c = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 1.0f, 1.0f);
        vcheck("cone point_b nan", patched(x4_params({c}), 0, W_PB + 1, NAN_), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0, 0);
        Col pl = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
        vcheck("plane non-unit normal", patched(x4_params({pl}), 0, W_PB + 1, fb(1.001f)), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0, 0);
        vcheck("plane zero normal", patched(x4_params({pl}), 0, W_PB + 1, 0u), MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0, 0);
        vcheck("radius_a -0", patched(x4_params({c}), 0, W_RA, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0, 0);
        vcheck("radius_a 1e6+", patched(x4_params({c}), 0, W_RA, 0x49742401u), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0, 0);
        vcheck("radius_a nan", patched(x4_params({c}), 0, W_RA, NAN_), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0, 0);
        vcheck("radius_b 1e6+", patched(x4_params({c}), 0, W_RB, 0x49742401u), MIYURA_ERR_INVALID_DOMAIN, 0x0045, 0, 0);
        vcheck("radius_b -0", patched(x4_params({c}), 0, W_RB, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0045, 0, 0);
        vcheck("radius_b inf", patched(x4_params({c}), 0, W_RB, INF_), MIYURA_ERR_INVALID_DOMAIN, 0x0045, 0, 0);
        vcheck("friction -0", patched(x4_params({c}), 0, W_FR, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0043, 0, 0);
        vcheck("friction inf", patched(x4_params({c}), 0, W_FR, INF_), MIYURA_ERR_INVALID_DOMAIN, 0x0043, 0, 0);
        vcheck("tangential -0", patched(x4_params({c}), 0, W_TF, 0x80000000u), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0, 0);
        vcheck("tangential 1+ulp", patched(x4_params({c}), 0, W_TF, 0x3F800001u), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0, 0);
        vcheck("tangential nan", patched(x4_params({c}), 0, W_TF, NAN_), MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0, 0);
        // 记录内偏移序：point_a 先于 radius_a 先于 radius_b 先于 friction 先于 tangential
        Params m = x4_params({c});
        m = patched(m, 0, W_TF, 0x80000000u);
        m = patched(m, 0, W_FR, 0x80000000u);
        vcheck("friction before tangential", m, MIYURA_ERR_INVALID_DOMAIN, 0x0043, 0, 0);
        m = patched(m, 0, W_RB, 0x80000000u);
        vcheck("radius_b before friction", m, MIYURA_ERR_INVALID_DOMAIN, 0x0045, 0, 0);
        m = patched(m, 0, W_RA, 0x80000000u);
        vcheck("radius_a before radius_b", m, MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0, 0);
        m = patched(m, 0, W_PB, NAN_);
        vcheck("point_b before radius_a", m, MIYURA_ERR_INVALID_DOMAIN, 0x0041, 0, 0);
        m = patched(m, 0, W_PA, NAN_);
        vcheck("point_a first", m, MIYURA_ERR_INVALID_DOMAIN, 0x0040, 0, 0);
        // 多错误按层取首个：L2 < L3 < L4 < L6，且按记录下标升序
        Params ml = patched(patched(x4_params({good_iso(0), good_iso(1)}), 1, W_CHAIN, 9), 1, W_RA, 0x80000000u);
        vcheck("L4 before L6", ml, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030, 1, -1);
        Params m2 = x4_params({good_iso(0), good_iso(0)});
        m2 = patched(m2, 1, W_RA, 0x80000000u);
        m2 = patched(m2, 0, W_TF, 0x80000000u);
        vcheck("record 0 L6 before record 1 L6", m2, MIYURA_ERR_INVALID_DOMAIN, 0x0044, 0, 0);
    }
}

// 骨骼并集超 4096（模型骨骼 + X4 骨骼，/ L5 0x0005）
TEST(c_x4_9b_bone_union_limit) {
    auto bones_cols = [&](uint32_t first_id, uint32_t nbones) {
        std::vector<Col> v;
        for (uint32_t i = 0; i < nbones; i += 2) {
            Col c = mk_cone(0, V3{0, 0, 0}, V3{1, 0, 0}, 0.1f, 0.1f);
            c.ba = first_id + i;
            c.bb = (i + 1 < nbones) ? first_id + i + 1 : NONE;
            v.push_back(c);
        }
        return v;
    };
    auto run = [&](uint32_t model_bones, uint32_t x4_new) {
        std::vector<uint32_t> carry;
        for (uint32_t i = 0; i < model_bones; ++i) carry.push_back(1 + i);
        Setup s = make_setup(val_model(), {}, nullptr, {}, [&](Setup& st) {
            for (uint32_t id : carry) {
                MiyuraStaticCollider sc{};
                sc.type = MIYURA_COLLIDER_SPHERE;
                sc.bone_id_a = id;
                sc.bone_id_b = NONE;
                sc.radius = 0.001f;
                st.m.prim[0].push_back(sc);
            }
        });
        s.add_ext(4, x4_params(bones_cols(100000u, x4_new)));
        return validate(s.config());
    };
    // 单扩展：X4 自身 4096 个恰好通过，4097 个 LIMIT_EXCEEDED（块级定位）
    CHECK_EQ(run(0, 4096).st, MIYURA_OK);
    {
        Det r = run(0, 4097);
        CHECK(r.st == MIYURA_ERR_LIMIT_EXCEEDED && detail_is(r.d, MIYURA_ERR_LIMIT_EXCEEDED, 9, SUB_H, (4u << 16) | 0x0005u, -1, -1, 0, -1));
    }
    // 模型 10 + X4 4086 = 4096 通过；4087 失败（模型 + X4 联合并集）
    CHECK_EQ(run(10, 4086).st, MIYURA_OK);
    {
        Det r = run(10, 4087);
        CHECK(r.st == MIYURA_ERR_LIMIT_EXCEEDED && detail_is(r.d, MIYURA_ERR_LIMIT_EXCEEDED, 9, SUB_H, (4u << 16) | 0x0005u, -1, -1, 0, -1));
    }
}

// ================================================================ 确定性、摘要、热更新、拓扑拒收与快照
TEST(c_x4_10_determinism_digest_hot_update_and_topology) {
    std::vector<CS> cs(2);
    cs[0].N = 3;
    cs[0].colmode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    cs[0].pos = {V3{0.3f, 0.02f, 0.0f}, V3{0.5f, 0.03f, 0.0f}};
    cs[1].N = 3;
    cs[1].cmode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    cs[1].pos = {V3{0.2f, 0.01f, 0.0f}, V3{0.3f, 0.5f, 0.0f}};
    Col a = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    a.flags = 1;
    Col k = mk_cone(0, V3{0, 0, 1}, V3{1, 0, 1}, 0.2f, 0.1f);
    k.flags = 1;
    Col sp = mk_isph(1, V3{0, 0, 0}, 5.0f);
    Col b = mk_plane(1, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    b.ba = 30;
    const std::vector<MiyuraBoneTransform> bones = {MiyuraBoneTransform{30, mat_identity()}};
    Params p = x4_params({a, k, sp, b});
    Setup s = make_setup(cs, {}, &p, {});
    auto frames_run = [&](Sim& S, int n, std::vector<Bytes>* outs) {
        for (int i = 0; i < n; ++i) {
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.002f * static_cast<float>(i % 4), -0.004f, 0.0f}, MiyuraVec3{0.0f, -0.003f, 0.001f}},
                        {MiyuraVec3{0.0f, -0.004f, 0.0f}, MiyuraVec3{0.001f, 0.0f, 0.0f}}};
            Output o = S.mkout();
            CHECK_EQ(S.step(fs, o), MIYURA_OK);
            if (outs) outs->push_back(o.bytes());
        }
    };
    Sim A(s, cs, bones), B(s, cs, bones), C(s, cs, bones);
    if (!A.ok() || !B.ok() || !C.ok()) return;
    A.prime();
    B.prime();
    C.prime();
    std::vector<Bytes> oa, ob, oc;
    frames_run(A, 20, &oa);
    frames_run(B, 20, &ob);
    CHECK(oa == ob);  // 重复运行逐位一致
    // 存档恢复：在第 20 帧存档，继续 20 帧；C 载入后重跑 20 帧
    const Bytes mid = r3::save(A.p());
    frames_run(A, 20, &oa);
    CHECK_EQ(r3::load(C.p(), mid), MIYURA_OK);
    {
        std::vector<Bytes> tail;
        frames_run(C, 20, &tail);
        CHECK(std::equal(tail.begin(), tail.end(), oa.begin() + 20));
    }
    CHECK(r3::save(A.p()) == r3::save(C.p()));
    // 批量与单步逐位一致
    {
        Sim D(s, cs, bones);
        if (!D.ok()) return;
        D.prime();
        std::vector<Bytes> ob2;
        for (int i = 0; i < 20; ++i) {
            FrameSpec fs;
            fs.force = {{MiyuraVec3{0.002f * static_cast<float>(i % 4), -0.004f, 0.0f}, MiyuraVec3{0.0f, -0.003f, 0.001f}},
                        {MiyuraVec3{0.0f, -0.004f, 0.0f}, MiyuraVec3{0.001f, 0.0f, 0.0f}}};
            Frame f = D.frame(fs);
            Output o = D.mkout();
            MiyuraInstance* arr[1] = {D.p()};
            uint32_t badc = 0;
            CHECK_EQ(miyura_step_batch(arr, &f.in, &o.out, 1, &badc), MIYURA_OK);
            ob2.push_back(o.bytes());
        }
        CHECK(std::equal(ob2.begin(), ob2.end(), oa.begin()));
    }
    // 热更新与摘要
    Inst& I = *A.I;
    const MiyuraDigestSet d0 = r3::digests(I.p);
    auto upd = [&](Params np, MiyuraErrorDetail* d) {
        Setup u = s;
        u.pr[0] = std::move(np);
        return miyura_update_params(I.p, u.config(), d);
    };
    {  // 1 ULP：config_ext_digest 变，config_topology_digest 不变
        Params np = p;
        np.w[wix(1, W_RA)] += 1u;
        CHECK_EQ(upd(np, nullptr), MIYURA_OK);
        const MiyuraDigestSet d1 = r3::digests(I.p);
        CHECK(std::memcmp(d0.config_ext_digest, d1.config_ext_digest, 32) != 0);
        CHECK(std::memcmp(d0.config_topology_digest, d1.config_topology_digest, 32) == 0);
        CHECK(r3::load(I.p, mid) == MIYURA_OK);  // 既有快照仍可加载
    }
    {  // 全部热字段同时变更
        Params np = p;
        for (size_t kk = 0; kk < 4; ++kk) {
            for (size_t f : {size_t{W_PA}, size_t{W_RA}, size_t{W_FR}, size_t{W_TF}}) {
                if (f == W_PA) np.w[wix(kk, W_PA) + 1] = fb(0.0625f);  // point_a.y
                else if (f == W_RA) np.w[wix(kk, W_RA)] = fb(0.25f);
                else if (f == W_FR) np.w[wix(kk, W_FR)] = fb(0.5f);
                else np.w[wix(kk, W_TF)] = fb(0.75f);
            }
        }
        np.w[wix(1, W_PB)] = fb(0.5f);
        np.w[wix(1, W_RB)] = fb(0.3f);
        np.w[wix(3, W_PB)] = fb(0.0f);
        CHECK_EQ(upd(np, nullptr), MIYURA_OK);
        CHECK_EQ(upd(p, nullptr), MIYURA_OK);
    }
    const Bytes before = r3::save(I.p);
    auto reject = [&](const char* name, Params np, MiyuraStatus st, uint32_t sub, uint32_t local, int32_t el, int32_t ch) {
        MiyuraErrorDetail d = r3::sentinel_detail();
        const MiyuraStatus got = upd(std::move(np), &d);
        ++tfw::checks();
        if (got != st || !detail_is(d, st, 9, sub, (4u << 16) | local, ch, -1, 0, el))
            tfw::report_fail(__FILE__, __LINE__, std::string(name) + ": st=" + std::to_string(got) + " field=" + tfw::hex32(d.field_code) + " sub=" + std::to_string(d.substage) +
                                                     " el=" + std::to_string(d.element_index));
    };
    // 拓扑字段变更：⑨(j) 以 (4 << 16) | 0x7FFF 拒收
    reject("kind", patched(p, 2, W_KIND, 3), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF, -1, -1);
    reject("bone_id_a", patched(p, 3, W_BA, 31), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF, -1, -1);
    reject("flags", patched(p, 0, W_FLAGS, 0), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF, -1, -1);
    reject("chain", patched(p, 2, W_CHAIN, 0), MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF, -1, -1);
    {
        Params np = x4_params({a, k, sp});  // collider_count 变化
        reject("collider_count", np, MIYURA_ERR_INVALID_ARGUMENT, SUB_J, 0x7FFF, -1, -1);
    }
    // 热字段向 kind == 2 的 point_b 写非零、向 kind != 1 的 radius_b 写 -0.0f：被 L3 拒收
    reject("kind2 point_b nonzero", patched(p, 2, W_PB, fb(0.5f)), MIYURA_ERR_INVALID_ARGUMENT, SUB_H, 0x0024, 2, 1);
    reject("kind4 radius_b -0", patched(p, 3, W_RB, 0x80000000u), MIYURA_ERR_INVALID_ARGUMENT, SUB_H, 0x0025, 3, 1);
    reject("hot domain", patched(p, 0, W_TF, 0x3F800001u), MIYURA_ERR_INVALID_DOMAIN, SUB_H, 0x0044, 0, 0);
    CHECK(r3::save(I.p) == before);  // 拒收不改状态
    // 拓扑摘要对拓扑字段敏感、对热字段不敏感
    {
        Setup s1 = make_setup(cs, {}, &p, {}), s2 = s1, s3 = s1;
        s2.pr[0] = patched(p, 0, W_FLAGS, 0);
        s3.pr[0] = patched(p, 1, W_RA, fb(0.2f) + 1u);
        Inst X(s1.config()), Y(s2.config()), Z(s3.config());
        if (!X.p || !Y.p || !Z.p) return;
        const MiyuraDigestSet dx = r3::digests(X.p), dy = r3::digests(Y.p), dz = r3::digests(Z.p);
        CHECK(std::memcmp(dx.config_topology_digest, dy.config_topology_digest, 32) != 0);
        CHECK(std::memcmp(dx.config_topology_digest, dz.config_topology_digest, 32) == 0);
        CHECK(std::memcmp(dx.config_ext_digest, dz.config_ext_digest, 32) != 0);
        CHECK(r3::load(X.p, r3::save(Z.p)) == MIYURA_OK);
        CHECK(r3::load(X.p, r3::save(Y.p)) == MIYURA_ERR_INVALID_STATE_BLOB);
    }
}

// ================================================================ 联合启用与调用序
TEST(c_x4_11_joint_with_other_extensions_and_call_order) {
    std::vector<CS> cs(2);
    cs[0].N = 4;
    cs[0].colmode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    cs[0].pos = {V3{0.3f, 0.02f, 0.0f}, V3{0.5f, 0.03f, 0.0f}, V3{0.7f, 0.1f, 0.0f}};
    cs[1].N = 3;
    cs[1].cmode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    cs[1].pos = {V3{0.2f, 0.01f, 0.0f}, V3{0.3f, 0.5f, 0.0f}};
    Col a = mk_plane(0, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    a.flags = 1;
    a.ba = 30;
    Col c = mk_cone(0, V3{0, 0, 0.2f}, V3{1, 0, 0.2f}, 0.3f, 0.2f);
    c.flags = 1;
    Col b = mk_plane(1, V3{0, 0, 0}, V3{0, 1, 0}, 0.0f);
    Params p4 = x4_params({a, c, b});
    const uint32_t T = 3 + 2;
    Params p1 = r4::x1_block(r4::fill_n(T, 1.2f), r4::fill_n(T, 0.9f), r4::fill_n(T, 1.1f));
    Params p8 = x8_params(std::vector<Elas>(T, Elas{1.3f, 0.7f, 0.2f}));
    const std::vector<MiyuraBoneTransform> bones = {MiyuraBoneTransform{30, mat_translate(0.0f, 0.01f, 0.0f)}};
    auto build = [&](bool rev) {
        Setup u = make_setup(cs, {}, nullptr, {});
        std::vector<std::pair<uint32_t, Params>> e = {{1, p1}, {4, p4}, {8, p8}, {REC_SEQ, r3::blk4()}};
        if (rev) std::reverse(e.begin(), e.end());
        for (auto& x : e) u.add_ext(x.first, x.second);
        return u;
    };
    Sim X(build(false), cs, bones), Y(build(true), cs, bones);
    if (!X.ok() || !Y.ok()) return;
    X.prime();
    Y.prime();
    for (int i = 0; i < 30; ++i) {
        FrameSpec fs;
        fs.force = {{MiyuraVec3{0.003f, -0.002f, 0.0f}, MiyuraVec3{0.0f, -0.002f, 0.0f}, MiyuraVec3{0.0f, -0.002f, 0.0f}}, {MiyuraVec3{0.0f, -0.003f, 0.0f}, MiyuraVec3{0.0f, 0.0f, 0.0f}}};
        Output ox = X.mkout(), oy = Y.mkout();
        CHECK_EQ(X.step(fs, ox), MIYURA_OK);
        CHECK_EQ(Y.step(fs, oy), MIYURA_OK);
        CHECK(ox.bytes() == oy.bytes());
        if (i == 5) {  // 调用序：每步 C-内联（逐非根节点）→ D-内联 → V1（逐非根节点）；记录夹具列表
            const Tr& t = *X.tr;
            uint32_t lastC = 0, firstD = 0xFFFFFFFFu, lastD = 0, firstV = 0xFFFFFFFFu, nC = 0, nD = 0, nV = 0;
            for (uint32_t k = 0; k < t.t.event_count; ++k) {
                const auto& e = t.ev[k];
                if (e.ext_id != REC_SEQ) continue;
                if (e.point == PT_C && e.chain == 0) {
                    lastC = k;
                    ++nC;
                }
                if (e.point == PT_D && e.chain == 0) {
                    firstD = firstD == 0xFFFFFFFFu ? k : firstD;
                    lastD = k;
                    ++nD;
                }
                if (e.point == PT_V1 && e.chain == 0) {
                    firstV = firstV == 0xFFFFFFFFu ? k : firstV;
                    ++nV;
                }
            }
            CHECK_EQ(nC, 3u);
            CHECK_EQ(nD, 3u);
            CHECK_EQ(nV, 3u);
            CHECK(lastC < firstD);   // 阶段 C 先于阶段 D
            CHECK(lastD < firstV);   // 阶段 D 先于阶段 E 的 V1
        }
    }
    CHECK(base_area(X.p()) == base_area(Y.p()));
    CHECK(r3::state_eq(X.p(), Y.p()));
    CHECK(r3::save(X.p()) == r3::save(Y.p()));
    CHECK(ext_clean(X.p()));
}

// ================================================================ 零堆分配
TEST(x4_zero_heap_allocation) {
    std::vector<CS> cs(2);
    cs[0].N = 4;
    cs[0].colmode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    cs[0].pos = {V3{0.3f, 0.02f, 0.0f}, V3{0.5f, 0.03f, 0.0f}, V3{0.7f, 0.1f, 0.0f}};
    cs[1].N = 3;
    cs[1].cmode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    cs[1].pos = {V3{0.2f, 0.01f, 0.0f}, V3{0.3f, 0.5f, 0.0f}};
    Col a = mk_plane(0, V3{0, 0, 0}, V3{0.6f, 0.8f, 0}, 0.0f);
    a.flags = 1;
    a.ba = 30;
    Col c = mk_cone(0, V3{0, 0, 0.2f}, V3{1, 0, 0.2f}, 0.3f, 0.2f);
    c.flags = 1;
    Col b = mk_isph(1, V3{0, 0, 0}, 0.3f);
    Params p = x4_params({a, c, b});
    Params ph = p;
    ph.w[wix(1, W_RA)] = fb(0.35f);
    ph.w[wix(0, W_TF)] = fb(0.9f);
    Setup s = make_setup(cs, {}, &p, {});
    Setup hot = s;
    hot.pr[0] = ph;
    const std::vector<MiyuraBoneTransform> bones = {MiyuraBoneTransform{30, mat_translate(0.0f, 0.01f, 0.0f)}};
    Sim S(std::move(s), cs, bones);
    if (!S.ok()) return;
    S.prime();
    const MiyuraInstanceConfig* hc = hot.config();
    Output o = S.mkout();
    uint32_t n = 0;
    miyura_query_state_size(S.p(), &n);
    Bytes buf(n);
    std::vector<Frame> frames;
    frames.reserve(30);
    for (uint64_t i = 1; i <= 30; ++i) {
        FrameSpec fs;
        fs.force = {{MiyuraVec3{0.003f, -0.004f, 0.0f}, MiyuraVec3{0, -0.004f, 0}, MiyuraVec3{0, -0.004f, 0}}, {MiyuraVec3{0, -0.004f, 0}, MiyuraVec3{0, -0.002f, 0}}};
        Frame f = build_frame(S.s.m, completed(S.p()) + i, fs);
        for (const auto& bt : bones) f.bones.push_back(bt);
        frames.push_back(std::move(f));
    }
    for (Frame& f : frames) f.finalize();
    MiyuraWarmupInput w = warm_input(frames[0]);
    {
        AllocScope sc;
        for (size_t i = 0; i < frames.size(); ++i) {
            CHECK_EQ(miyura_step(S.p(), &frames[i].in, &o.out), MIYURA_OK);
            if (i == 10) CHECK_EQ(miyura_update_params(S.p(), hc, nullptr), MIYURA_OK);
        }
        CHECK_EQ(miyura_save_state(S.p(), buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_load_state(S.p(), buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_warmup(S.p(), &w, 2, nullptr), MIYURA_OK);
        CHECK_EQ(sc.count(), 0u);
    }
    CHECK(ext_clean(S.p()));
}

TFW_MAIN()
