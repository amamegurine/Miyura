// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 规格修订中 core 改动的合成向量测试。
// 本文件覆盖：（链标志位 5 SEG_CAPSULE_DIMLESS）。
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "core/myr_collision.h"
#include "core/myr_instance.h"
#include "core/myr_residual.h"
#include "core/myr_stages.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;
using miyura::V3;

namespace {

uint32_t fb(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }

// 以 MiyuraChainDescEx 布局重建模型；对象建好后不可移动
struct Ex {
    std::vector<MiyuraChainDescEx> chains;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    explicit Ex(const Model& m) {
        const size_t n = m.chains.size();
        chains.resize(n);
        for (size_t c = 0; c < n; ++c) {
            std::memset(&chains[c], 0, sizeof chains[c]);
            chains[c].base = m.chains[c];
            chains[c].base.struct_size = sizeof(MiyuraChainDescEx);
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains.data());
        cfg = m.cfg;
        cfg.model = &desc;
    }
};

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(const MiyuraInstanceConfig* c) { CHECK_EQ(miyura_create(c, &p), MIYURA_OK); }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

MiyuraErrorDetail vdetail(const MiyuraInstanceConfig* cfg) {
    MiyuraErrorDetail d{};
    d.struct_size = sizeof d;
    miyura_validate_config(cfg, &d);
    return d;
}

// 段对胶囊求值（或）
struct SegRes {
    bool hit;
    float t;
    V3 dp;
};
SegRes segcap(V3 S0, V3 S1, V3 A, V3 B, float R, bool dimless, V3 H, bool p2 = false) {
    SegRes r{};
    r.hit = miyura::seg_capsule_eval(S0, S1, A, B, R, p2, dimless, H, &r.t, &r.dp);
    return r;
}
bool same(const SegRes& a, const SegRes& b) {
    if (a.hit != b.hit) return false;
    if (!a.hit) return true;
    return fb(a.t) == fb(b.t) && fb(a.dp.x) == fb(b.dp.x) && fb(a.dp.y) == fb(b.dp.y) && fb(a.dp.z) == fb(b.dp.z);
}

// 简单确定性随机数（xorshift32）
struct Rng {
    uint32_t s;
    float u() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<float>(s >> 8) * (1.0f / 16777216.0f);
    }
    float range(float lo, float hi) { return lo + (hi - lo) * u(); }
    V3 unit() {
        for (;;) {
            V3 v{range(-1.0f, 1.0f), range(-1.0f, 1.0f), range(-1.0f, 1.0f)};
            float q = miyura::len2(v);
            if (q > 0.01f && q < 1.0f) return miyura::mul(1.0f / std::sqrt(q), v);
        }
    }
};

V3 cross_raw(V3 a, V3 b) {
    return V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
}
V3 unit_of(V3 v) { return miyura::mul(1.0f / std::sqrt(miyura::len2(v)), v); }

// 用与实现相同的运算判断 (a)、(b)
void branch_flags(V3 S0, V3 S1, V3 A, V3 B, bool* old_nonpar, bool* new_nonpar) {
    using namespace miyura;
    V3 a = sub(S1, S0), b = sub(B, A);
    float La = sqrt_f32(len2(a)), Lb = sqrt_f32(len2(b));
    V3 ah = mul(1.0f / La, a), bh = mul(1.0f / Lb, b);
    float qc = len2(cross_raw(a, b));
    float qn = len2(cross_raw(ah, bh));
    float d = dot(ah, bh);
    float Delta = 1.0f - (d * d);
    float aD = Delta < 0.0f ? -Delta : Delta;
    *old_nonpar = (qc > k::EPS_GEOM) && (aD > k::EPS_GEOM);
    *new_nonpar = (qn > k::EPS_PAR) && (aD > k::EPS_PAR);
}

}  // namespace

// ================================================================ 常量
TEST(w7e_eps_par_bits) {
    CHECK_EQ(fb(miyura::k::EPS_PAR), 0x358637bdu);
    CHECK_EQ(MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS, 0x20u);
}

// ================================================================ 验收 1：交叉短段
TEST(w7e_s3c10_crossing_short_segments) {
    // 骨段沿 x、胶囊轴沿 z，各长 0.01f，在中点成 90° 相交；R = 0.002f + 0.001f
    const V3 S0{-0.005f, 0.0f, 0.0f}, S1{0.005f, 0.0f, 0.0f};
    const V3 A{0.0f, 0.0f, -0.005f}, B{0.0f, 0.0f, 0.005f};
    const float R = 0.002f + 0.001f;
    // n_c = â × b̂ = (0, -1, 0)；远端节点上一位置位于公法线正侧
    const V3 H{0.005f, -0.001f, 0.0f};
    const SegRes off = segcap(S0, S1, A, B, R, false, H);
    CHECK(!off.hit);  // 旧判据：q_c 落入回退，漏检
    const SegRes on = segcap(S0, S1, A, B, R, true, H);
    CHECK(on.hit);
    CHECK(near(on.dp.x, 0.0f, 1e-6f));
    CHECK(near(on.dp.y, -0.003f, 1e-6f));  // 沿公法线正向 (0, -1, 0)，推出量 0.003f
    CHECK(near(on.dp.z, 0.0f, 1e-6f));
    CHECK(near(on.t, 0.5f, 1e-6f));
    // 档案 2 的判据只看 |Δ|：此例旧分支走非平行、q ≤ ε_geom 不推出
    CHECK(!segcap(S0, S1, A, B, R, false, H, true).hit);
}

// ================================================================ 验收 2：侧别决胜三级
TEST(w7e_s3c10_side_tiebreak) {
    const V3 S0{-0.005f, 0.0f, 0.0f}, S1{0.005f, 0.0f, 0.0f};
    const V3 A{0.0f, 0.0f, -0.005f}, B{0.0f, 0.0f, 0.005f};
    const float R = 0.003f;
    {  // 第 1 级：历史在负侧 → σ = -1，Δp = (-R - h)·n̂ = (0, +R, 0)
        SegRes r = segcap(S0, S1, A, B, R, true, V3{0.005f, 0.001f, 0.0f});
        CHECK(r.hit);
        CHECK_BITS(r.dp.y, R);
    }
    {  // 第 1 级：历史在正侧 → σ = +1
        SegRes r = segcap(S0, S1, A, B, R, true, V3{0.005f, -0.001f, 0.0f});
        CHECK(r.hit);
        CHECK_BITS(r.dp.y, -R);
    }
    {  // 第 2 级：历史恰在公法面内，当前偏移 h = dot(Q - C, n̂) = +1e-4 → σ = +1
        const V3 A2{0.0f, 1e-4f, -0.005f}, B2{0.0f, 1e-4f, 0.005f};
        SegRes r = segcap(S0, S1, A2, B2, R, true, V3{0.005f, 1e-4f, 0.0f});
        CHECK(r.hit);
        const float h = 1e-4f;  // d = (0, -1e-4, 0)，n̂ = (0, -1, 0)
        CHECK_BITS(r.dp.y, -(R - h));
    }
    {  // 第 3 级：历史与偏移皆零 → 轴序 y → x → z；n̂_y = -1 → σ = -1
        SegRes r = segcap(S0, S1, A, B, R, true, V3{0.005f, 0.0f, 0.0f});
        CHECK(r.hit);
        CHECK_BITS(r.dp.y, R);
    }
    {  // 第 3 级：n̂_y = 0 时看 n̂_x。骨段沿 y、胶囊沿 z：n_c = (1, 0, 0) → σ = +1
        const V3 T0{0.0f, -0.005f, 0.0f}, T1{0.0f, 0.005f, 0.0f};
        SegRes r = segcap(T0, T1, A, B, R, true, V3{0.0f, 0.005f, 0.0f});
        CHECK(r.hit);
        CHECK_BITS(r.dp.x, R);
        CHECK_BITS(r.dp.y, 0.0f);
    }
}

// ================================================================ 验收 3：逐位兼容
TEST(w7e_s3c10_bitwise_compat_random) {
    using namespace miyura;
    Rng rng{0x2468ace1u};
    uint32_t tested = 0, hits = 0;
    for (int n = 0; n < 20000; ++n) {
        const float scale = std::pow(10.0f, rng.range(-2.0f, 1.0f));  // 0.01–10 m
        const float ang = std::pow(10.0f, rng.range(-4.0f, -1.0f));   // 1e-4–1e-1 rad
        const V3 da = rng.unit();
        V3 perp = unit_of(cross_raw(da, rng.unit()));
        const V3 db = add(mul(std::cos(ang), da), mul(std::sin(ang), perp));
        const V3 nrm = unit_of(cross_raw(da, db));
        const float La = scale * rng.range(0.5f, 1.5f), Lb = scale * rng.range(0.5f, 1.5f);
        const float off = scale * rng.range(0.01f, 0.2f) + 0.002f;  // 沿公法线错开，保证 q > ε_geom
        const V3 S0 = mul(scale, rng.unit());
        const V3 S1 = add(S0, mul(La, da));
        const V3 A = add(add(S0, mul(rng.range(-0.5f, 0.5f) * La, da)), mul(off, nrm));
        const V3 B = add(A, mul(Lb, db));
        const float R = off * rng.range(0.5f, 2.0f);
        bool o, w;
        branch_flags(S0, S1, A, B, &o, &w);
        if (!(o && w)) continue;
        const V3 H = add(S1, mul(scale, rng.unit()));
        SegRes r0 = segcap(S0, S1, A, B, R, false, H);
        SegRes r1 = segcap(S0, S1, A, B, R, true, H);
        CHECK(same(r0, r1));
        ++tested;
        if (r0.hit) ++hits;
    }
    CHECK(tested > 1000u);
    CHECK(hits > 100u);
    // 只满足 (a)、不满足 (b)：长段近平行（各 10 m，q_c ≈ 1e-2 ≫ ε_geom）——只断言结果有限。
    // binary32 下 |Δ| > ε_geom 与 q_n ≤ ε_par 同时成立只出现在 sin²θ ≈ 1e-6 附近（Δ 的舍入误差带），故夹角取 1e-3 rad 附近。
    uint32_t only_a = 0;
    for (int n = 0; n < 20000; ++n) {
        const V3 da = rng.unit();
        V3 perp = unit_of(cross_raw(da, rng.unit()));
        const float ang = rng.range(0.00097f, 0.00103f);
        const V3 db = add(mul(std::cos(ang), da), mul(std::sin(ang), perp));
        const V3 S0 = mul(rng.range(0.0f, 1.0f), rng.unit());
        const V3 S1 = add(S0, mul(10.0f, da));
        const V3 A = add(S0, mul(rng.range(0.0f, 0.01f), perp));
        const V3 B = add(A, mul(10.0f, db));
        bool o, w;
        branch_flags(S0, S1, A, B, &o, &w);
        if (!(o && !w)) continue;
        ++only_a;
        for (int mode = 0; mode < 2; ++mode) {
            SegRes r = segcap(S0, S1, A, B, 0.05f, mode == 1, S1);
            CHECK(std::isfinite(r.t));
            if (r.hit) CHECK(std::isfinite(r.dp.x) && std::isfinite(r.dp.y) && std::isfinite(r.dp.z));
        }
    }
    CHECK(only_a > 10u);
}

// ================================================================ 验收 4：真平行与共线重叠
TEST(w7e_s3c10_parallel_and_collinear) {
    using namespace miyura;
    {  // 夹角 1e-5 rad 的长段：两种模式都走回退且结果相同
        const V3 S0{0.0f, 0.0f, 0.0f}, S1{0.5f, 0.0f, 0.0f};
        const V3 A{0.1f, 0.01f, 0.0f}, B{0.6f, 0.01f + 0.5f * 1e-5f, 0.0f};
        bool o, w;
        branch_flags(S0, S1, A, B, &o, &w);
        CHECK(!o);
        CHECK(!w);
        SegRes r0 = segcap(S0, S1, A, B, 0.02f, false, S1);
        SegRes r1 = segcap(S0, S1, A, B, 0.02f, true, S1);
        CHECK(r0.hit);
        CHECK(same(r0, r1));
    }
    {  // 共线重叠且 q ≤ ε_geom：两种模式都不推出
        const V3 S0{0.0f, 0.0f, 0.0f}, S1{1.0f, 0.0f, 0.0f};
        const V3 A{0.5f, 0.0f, 0.0f}, B{1.5f, 0.0f, 0.0f};
        CHECK(!segcap(S0, S1, A, B, 0.05f, false, V3{1.0f, 1.0f, 0.0f}).hit);
        CHECK(!segcap(S0, S1, A, B, 0.05f, true, V3{1.0f, 1.0f, 0.0f}).hit);
    }
}

// ================================================================ 增补二：位 5 的校验与整链逐位兼容
namespace {
MiyuraStaticCollider scapsule(float r, MiyuraVec3 a, MiyuraVec3 b) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_CAPSULE;
    c.bone_id_a = 1;
    c.bone_id_b = 1;
    c.radius = r;
    c.point_a = a;
    c.point_b = b;
    return c;
}
Model capsule_chain() {
    Model m = hanging_chain(4, 0.1f);
    MiyuraChainDesc& ch = m.chains[0];
    ch.collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.prim[0].push_back(scapsule(0.02f, {0.0f, -0.15f, -0.1f}, {0.0f, -0.15f, 0.1f}));
    m.finalize();
    return m;
}
}  // namespace

TEST(w7e_s3c10_flag_validation) {
    Model m = capsule_chain();
    Ex e(m);
    e.chains[0].flags = MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS;
    CHECK_EQ(vdetail(&e.cfg).status, MIYURA_OK);
    e.chains[0].flags = 0x80u;  // 位 6 已登记
    MiyuraErrorDetail d = vdetail(&e.cfg);
    CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_FLAGS);
}

TEST(w7e_s3c10_chain_bitwise_when_conditions_hold) {
    // 0.1 m 骨段与 0.2 m 胶囊轴近于垂直、推出后距离远大于 1 mm：每次调用都满足第 6 项三个条件
    Model m = capsule_chain();
    Ex e0(m), e1(m);
    e1.chains[0].flags = MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS;
    Inst I0(&e0.cfg), I1(&e1.cfg);
    uint32_t moved = 0;
    for (uint64_t f = 1; f <= 40; ++f) {
        Frame fr = make_frame(m, f, 1.0f);
        const float bx = 0.05f * std::sin(0.3f * static_cast<float>(f));
        fr.bones.assign(1, MiyuraBoneTransform{});
        fr.bones[0].bone_id = 1;
        fr.bones[0].transform = mat_translate(bx, 0.0f, 0.0f);
        fr.finalize();
        Output o0(total_nodes(m), total_terminals(m)), o1(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(I0.p, &fr.in, &o0.out), MIYURA_OK);
        CHECK_EQ(miyura_step(I1.p, &fr.in, &o1.out), MIYURA_OK);
        CHECK(o0.bytes() == o1.bytes());
        if (o0.pos[2].x != 0.0f) ++moved;
    }
    CHECK(moved > 0u);  // 胶囊确实推动了链
}

// ================================================================ HINGE_YIELD（链标志位 4）
namespace {

// 第 2 项验收 1 的不可行例：根在原点、骨长 0.1f、无重力 / 刚度 / 空气阻力；骨轴沿 +X（base 旋转为 0）。
// 轴序 ZY：θ1 = atan2(v_y, v_x) 为 x–y 平面内的仰角，θ0 为方位角。仰角盒形锁为使端点高 -0.025f 的单值。
// 地面：根在矩形内，y_base = y_in + r0，y_thr = y_base + r_1 = 0.005f。
const float kLockDown = static_cast<float>(std::asin(-0.25));
struct HyScene {
    Model m;
    std::unique_ptr<Ex> e;
    HyScene(bool group, uint32_t flags, float lock1 = kLockDown) {
        m = hanging_chain(2, 0.1f);
        MiyuraChainDesc& ch = m.chains[0];
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        if (group) ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        MiyuraNodeDesc& nd = m.nodes[0][0];
        nd.collision_radius = 0.005f;
        nd.hinge_min[1] = lock1;
        nd.hinge_max[1] = lock1;
        m.finalize();
        e.reset(new Ex(m));
        e->chains[0].flags = flags;
    }
    void set_prim(const std::vector<MiyuraStaticCollider>& v) {
        m.prim[0] = v;
        m.finalize();
        e->chains[0].base.primary_colliders = m.prim[0].data();
        e->chains[0].base.primary_collider_count = static_cast<uint32_t>(m.prim[0].size());
    }
};

struct HyOut {
    Output o{2, 0};
    V3 p{}, p_prev{}, v{};
};

void warm0(MiyuraInstance* p, const Model& m, bool with_bone = false) {
    Frame f0 = make_frame(m, 1, 1.0f);
    if (with_bone) {
        f0.bones.assign(1, MiyuraBoneTransform{});
        f0.bones[0].bone_id = 1;
        f0.bones[0].transform = mat_identity();
        f0.finalize();
    }
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
    w.external_parent_count = f0.in.external_parent_count;
    w.chain_count = f0.in.chain_count;
    w.external_parent_transforms = f0.in.external_parent_transforms;
    w.chains = f0.in.chains;
    w.collision_bone_count = f0.in.collision_bone_count;
    w.collision_bones = f0.in.collision_bones;
    CHECK_EQ(miyura_warmup(p, &w, 0, nullptr), MIYURA_OK);
}

// 初始姿态（0 轮预热）→ 白盒注入节点 1（p_prev = p，v = 0）→ 一帧
HyOut hy_run(HyScene& s, V3 p, float dt) {
    HyOut r;
    Inst I(&s.e->cfg);
    if (!I.p) return r;
    warm0(I.p, s.m, !s.m.prim[0].empty());
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p, p, V3{0.0f, 0.0f, 0.0f}), MIYURA_OK);
    Frame f = make_frame(s.m, 1, dt);
    f.ctl[0].ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
    if (!s.m.prim[0].empty()) {
        f.bones.assign(1, MiyuraBoneTransform{});
        f.bones[0].bone_id = 1;
        f.bones[0].transform = mat_identity();
    }
    f.finalize();
    CHECK_EQ(miyura_step(I.p, &f.in, &r.o.out), MIYURA_OK);
    const miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    r.p = S.p[1];
    r.p_prev = S.p_prev[1];
    r.v = S.v[1];
    return r;
}

V3 elev(float a) { return V3{0.1f * std::cos(a), 0.1f * std::sin(a), 0.0f}; }

}  // namespace

TEST(w7e_s3c9_infeasible_example) {
    for (bool group : {false, true}) {
        HyScene off(group, 0u), on(group, MIYURA_CHAIN_FLAG_HINGE_YIELD);
        const V3 p = elev(0.5f);  // 夹紧前方向在 x–y 平面内、高于地面
        HyOut a = hy_run(off, p, 1.0f);
        HyOut b = hy_run(on, p, 1.0f);
        // 标志关：铰链与段长胜，地面穿深 0.03
        CHECK(near(a.o.pos[1].y, -0.025f, 1e-6f));
        CHECK(near(0.005f - a.o.pos[1].y, 0.03f, 1e-6f));
        // 标志开：地面残差 0、段长 0.1f、仰角超出盒形 asin 0.05 + asin 0.25
        const MiyuraVec3 q = b.o.pos[1];
        CHECK(q.y >= 0.005f);
        const float len = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z);
        CHECK(near(len, 0.1f, 1e-7f));
        const double exceed = std::atan2(static_cast<double>(q.y), static_cast<double>(q.x)) - kLockDown;
        CHECK(std::fabs(exceed - (std::asin(0.05) + std::asin(0.25))) <= 1e-4);
        // 验收 5：节点位置与其矩阵平移列逐位相同
        CHECK_BITS(b.o.mu[1].m[3], q.x);
        CHECK_BITS(b.o.mu[1].m[7], q.y);
        CHECK_BITS(b.o.mu[1].m[11], q.z);
    }
}

TEST(w7e_s3c9_no_trigger_cases) {
    for (bool group : {false, true}) {
        {  // 夹紧后不穿入：仰角锁在 +0.3
            HyScene off(group, 0u, 0.3f), on(group, MIYURA_CHAIN_FLAG_HINGE_YIELD, 0.3f);
            CHECK(hy_run(off, elev(0.5f), 1.0f).o.bytes() == hy_run(on, elev(0.5f), 1.0f).o.bytes());
        }
        {  // Δt_eff == +0.0f：不执行
            HyScene off(group, 0u), on(group, MIYURA_CHAIN_FLAG_HINGE_YIELD);
            CHECK(hy_run(off, elev(0.5f), 0.0f).o.bytes() == hy_run(on, elev(0.5f), 0.0f).o.bytes());
        }
        {  // 夹紧前已穿入：节点先在地面以下、球体之外；阶段 E 地面投影把它送进球体（pen(0) 为真），夹紧后又低于地面
            std::vector<MiyuraStaticCollider> prim(1);
            prim[0].type = MIYURA_COLLIDER_SPHERE;
            prim[0].bone_id_a = 1;
            prim[0].bone_id_b = MIYURA_BONE_ID_NONE;
            prim[0].radius = 0.01f;
            prim[0].point_a = {0.0995f, 0.01f, 0.0f};
            HyScene off(group, 0u), on(group, MIYURA_CHAIN_FLAG_HINGE_YIELD);
            off.set_prim(prim);
            on.set_prim(prim);
            const V3 p{0.0954f, -0.03f, 0.0f};
            HyOut a = hy_run(off, p, 1.0f);
            HyOut b = hy_run(on, p, 1.0f);
            CHECK(a.o.bytes() == b.o.bytes());
            CHECK(a.o.pos[1].y < 0.005f);  // 对照：夹紧后确实穿入地面
        }
    }
}

TEST(w7e_s3c9_zero_inject_combos) {
    // 四种开关组合：ZERO_INJECT 开时写回同步平移上一位置，存储速度为零；关时留下写回速度
    for (bool group : {false, true}) {
        for (uint32_t zi : {0u, 1u}) {
            for (uint32_t hy : {0u, 1u}) {
                const uint32_t flags =
                    (zi ? MIYURA_CHAIN_FLAG_ZERO_INJECT : 0u) | (hy ? MIYURA_CHAIN_FLAG_HINGE_YIELD : 0u);
                HyScene s(group, flags);
                HyOut r = hy_run(s, elev(0.5f), 1.0f);
                const float sp = std::sqrt(miyura::len2(r.v));
                if (zi) CHECK(sp < 1e-6f);
                else CHECK(sp > 1e-3f);
                if (hy) CHECK(r.o.pos[1].y >= 0.005f);
                else CHECK(r.o.pos[1].y < 0.0f);
                CHECK_BITS(r.o.mu[1].m[7], r.o.pos[1].y);
            }
        }
    }
}

TEST(w7e_s3c9_downstream_consistency) {
    // 3 节点：节点 1 让步后，各节点位置与其矩阵平移列逐位相同（ZERO_INJECT 下游平移同时开启）
    for (bool group : {false, true}) {
        Model m = hanging_chain(3, 0.1f);
        MiyuraChainDesc& ch = m.chains[0];
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        if (group) ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        for (auto& nd : m.nodes[0]) nd.collision_radius = 0.005f;
        m.nodes[0][0].hinge_min[1] = kLockDown;
        m.nodes[0][0].hinge_max[1] = kLockDown;
        m.finalize();
        Ex e(m);
        e.chains[0].flags = MIYURA_CHAIN_FLAG_HINGE_YIELD | MIYURA_CHAIN_FLAG_ZERO_INJECT;
        Inst I(&e.cfg);
        warm0(I.p, m);
        const V3 p1 = elev(0.5f);
        const V3 p2{p1.x + 0.1f, p1.y + 0.02f, 0.0f};
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p1, p1, V3{}), MIYURA_OK);
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 2, p2, p2, V3{}), MIYURA_OK);
        Frame f = make_frame(m, 1, 1.0f);
        f.ctl[0].ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
        f.finalize();
        Output o(3, 0);
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        CHECK(o.pos[1].y >= 0.005f);
        // 被让步节点 1：写回位置与节点 1 矩阵（节点 2 段的起点标架）的平移列逐位相同
        CHECK_BITS(o.mu[1].m[3], o.pos[1].x);
        CHECK_BITS(o.mu[1].m[7], o.pos[1].y);
        CHECK_BITS(o.mu[1].m[11], o.pos[1].z);
        // 下游节点 2 不夹紧、不压缩时不写回（原条件），位置保留 ZERO_INJECT 平移后的值，与矩阵平移列只差舍入
        CHECK(near(o.mu[2].m[3], o.pos[2].x, 1e-6f));
        CHECK(near(o.mu[2].m[7], o.pos[2].y, 1e-6f));
        CHECK(near(o.mu[2].m[11], o.pos[2].z, 1e-6f));
    }
}

TEST(w7e_s3c9_flag_validation) {
    HyScene s(false, MIYURA_CHAIN_FLAG_HINGE_YIELD | MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS);
    CHECK_EQ(vdetail(&s.e->cfg).status, MIYURA_OK);
    CHECK_EQ(MIYURA_CHAIN_FLAGS_KNOWN, 0x7Fu);  // 位 6
}

// ================================================================ 提交后残差诊断
namespace {

using Bytes = std::vector<uint8_t>;

MiyuraFrameStats rstats(MiyuraInstance* p, int32_t c) {
    MiyuraFrameStats s{};
    s.struct_size = sizeof s;
    CHECK_EQ(miyura_read_frame_stats(p, c, &s), MIYURA_OK);
    return s;
}

struct RunOut {
    std::vector<MiyuraFrameStats> st;  // 每步后链 0 的记录
    std::vector<MiyuraFrameStats> sum; // 每步后汇总记录
    std::vector<Bytes> out;
    Bytes state;
};

// 0 轮预热 → 可选白盒注入节点 1 → steps 次 miyura_step（帧序 1..steps，地面 y_thr = 0.005f（r_1 = 0.005f）、可选骨骼 1 在原点、可选每帧块）
RunOut run_cfg(const MiyuraInstanceConfig* cfg, const Model& m, bool bone, const V3* inject, uint32_t steps,
               const std::vector<MiyuraExtensionFrameBlock>* fblk = nullptr) {
    RunOut r;
    Inst I(cfg);
    if (!I.p) return r;
    warm0(I.p, m, bone);
    if (inject) CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, *inject, *inject, V3{}), MIYURA_OK);
    for (uint32_t k = 1; k <= steps; ++k) {
        Frame f = make_frame(m, k, 1.0f);
        for (auto& cc : f.ctl) cc.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
        if (bone) {
            f.bones.assign(1, MiyuraBoneTransform{});
            f.bones[0].bone_id = 1;
            f.bones[0].transform = mat_identity();
        }
        f.finalize();
        if (fblk) {
            f.in.extension_frame_count = static_cast<uint32_t>(fblk->size());
            f.in.extension_frames = fblk->data();
        }
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        r.out.push_back(o.bytes());
        r.st.push_back(rstats(I.p, 0));
        r.sum.push_back(rstats(I.p, -1));
    }
    r.state.assign(I.p->state, I.p->state + I.p->state_bytes);
    return r;
}

// 2 节点链沿 +X（根在原点），无重力 / 刚度 / 空气阻力，r_1 = 0.005f；group 为真时走分阶段群组管线
Model diag_chain(bool group) {
    Model m = hanging_chain(2, 0.1f);
    MiyuraChainDesc& ch = m.chains[0];
    ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
    ch.gravity = 0.0f;
    ch.stiffness = 0.0f;
    ch.air_resistance = 0.0f;
    if (group) ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.nodes[0][0].collision_radius = 0.005f;
    m.finalize();
    return m;
}

MiyuraStaticCollider sphere_at(float r, MiyuraVec3 a) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = 1;
    c.bone_id_b = MIYURA_BONE_ID_NONE;
    c.radius = r;
    c.point_a = a;
    return c;
}

constexpr uint32_t kResidualBits = 0x1FFu;  // 有效族 0..8

}  // namespace

TEST(w7e_diag_infeasible_example) {
    // 验收 1 / 2：不可行例开 DIAG_RESIDUALS。HINGE_YIELD 关：族 2 = 0.03、worst_writer[2] = 14、每步冲突 +1（来自族 2）；
    // HINGE_YIELD 开：族 2 = 0、族 4 ≈ 0.3027、worst_writer[4] = 16、每步冲突 +1（来自族 4）
    for (bool group : {false, true}) {
        for (uint32_t hy : {0u, 1u}) {
            HyScene s(group, hy ? MIYURA_CHAIN_FLAG_HINGE_YIELD : 0u);
            s.e->cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
            const V3 p = elev(0.5f);
            RunOut r = run_cfg(&s.e->cfg, s.m, false, &p, 3);
            for (size_t k = 0; k < r.st.size(); ++k) {
                const MiyuraFrameStats& st = r.st[k];
                CHECK_EQ(st.residual_mask & ~kResidualBits, 0u);
                CHECK(st.residual_mask & (1u << 2));
                CHECK(st.residual_mask & (1u << 4));
                if (hy && k > 0 && r.out[k] == r.out[k - 1]) {
                    // 让步后的姿态已静止：本步无步骤改写节点，最后改写者码为 0，按规格不计冲突
                    CHECK_EQ(st.worst_writer[4], 0u);
                    CHECK_EQ(st.conflict_count, 0u);
                    CHECK_EQ(st.viol_count[4], 1u);
                    continue;
                }
                CHECK_EQ(st.conflict_count, 1u);
                if (!hy) {
                    CHECK(near(st.max_residual[2], 0.03f, 1e-6f));
                    CHECK_EQ(st.worst_writer[2], 14u);
                    CHECK_EQ(st.viol_count[2], 1u);
                    CHECK_EQ(st.viol_count[4], 0u);
                } else {
                    CHECK_EQ(st.max_residual[2], 0.0f);
                    CHECK_EQ(st.viol_count[2], 0u);
                    CHECK(std::fabs(static_cast<double>(st.max_residual[4]) - (std::asin(0.05) + std::asin(0.25))) <= 1e-4);
                    CHECK_EQ(st.worst_writer[4], 16u);
                    CHECK_EQ(st.viol_count[4], 1u);
                }
                for (uint32_t f = 9; f < 12; ++f) {
                    CHECK_EQ(st.max_residual[f], 0.0f);
                    CHECK_EQ(st.viol_count[f], 0u);
                    CHECK_EQ(st.worst_writer[f], 0u);
                }
                CHECK_EQ(st.reserved2, 0u);
                CHECK_EQ(st.saturation_mask, 0u);
            }
        }
    }
}

TEST(w7e_diag_feasible_example) {
    // 可行例：仰角不夹紧、无碰撞体 → 全部族 viol_count == 0、冲突 0
    for (bool group : {false, true}) {
        HyScene s(group, 0u, 0.0f);
        s.m.nodes[0][0].hinge_min[1] = -3.0f;
        s.m.nodes[0][0].hinge_max[1] = 3.0f;
        s.m.finalize();
        s.e.reset(new Ex(s.m));
        s.e->cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
        const V3 p = elev(0.5f);
        RunOut r = run_cfg(&s.e->cfg, s.m, false, &p, 3);
        for (const MiyuraFrameStats& st : r.st) {
            for (uint32_t f = 0; f < 12; ++f) CHECK_EQ(st.viol_count[f], 0u);
            CHECK_EQ(st.conflict_count, 0u);
            CHECK(st.residual_mask & (1u << 2));  // 地面与长度、铰链族照常参与
            CHECK(st.residual_mask & (1u << 3));
        }
    }
}

TEST(w7e_diag_x10_target_in_collider) {
    // X10 目标在静态球体内：X10（次序 3）之后的阶段 C 点碰撞把节点推出 → 族 8 残差、最后改写者为码 7、计冲突
    Model m = diag_chain(true);
    m.prim[0].push_back(sphere_at(0.03f, {0.1f, -0.02f, 0.0f}));
    m.finalize();
    Ex e(m);
    const uint32_t pw[5] = {20u, 4u, fb(1.0f), fb(-1.0f), 0u};
    MiyuraExtensionSelection sel{sizeof(MiyuraExtensionSelection), 10u, 1u, 20u, pw};
    e.cfg.extension_count = 1;
    e.cfg.extensions = &sel;
    e.cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    const uint32_t fw[11] = {44u, 1u, 0u, 0u, 1u, fb(0.1f), fb(-0.01f), fb(0.0f), fb(1.0f), fb(-1.0f), 0u};
    std::vector<MiyuraExtensionFrameBlock> blk(1);
    blk[0].struct_size = sizeof(MiyuraExtensionFrameBlock);
    blk[0].extension_id = 10u;
    blk[0].data_bytes = 44u;
    blk[0].data = fw;
    RunOut r = run_cfg(&e.cfg, m, true, nullptr, 2, &blk);
    for (const MiyuraFrameStats& st : r.st) {
        CHECK(st.residual_mask & (1u << 8));
        CHECK(st.max_residual[8] > 0.01f);
        // 本几何下点碰撞把节点推向根、段长被压缩，写回（码 14）成为最后改写者；二者都不在族 8 的本族码集 {2} 内
        CHECK(st.worst_writer[8] == 7u || st.worst_writer[8] == 14u);
        CHECK_EQ(st.viol_count[8], 1u);
        CHECK(st.conflict_count >= 1u);
    }
}

TEST(w7e_diag_x3_envelope_vs_collision) {
    // X3 包络（半径 5 mm）与静态球体互斥：碰撞（次序 6）晚于 X3（次序 5）→ 族 6 残差，最后改写者为码 7
    Model m = diag_chain(true);
    m.prim[0].push_back(sphere_at(0.03f, {0.1f, -0.02f, 0.0f}));
    m.finalize();
    Ex e(m);
    // 头 {struct_size, E = 1, P = 0, reserved}，rest_offset (0.1, 0, 0)，radius 0.005
    const uint32_t pw[8] = {32u, 1u, 0u, 0u, fb(0.1f), fb(0.0f), fb(0.0f), fb(0.005f)};
    MiyuraExtensionSelection sel{sizeof(MiyuraExtensionSelection), 3u, 1u, 32u, pw};
    e.cfg.extension_count = 1;
    e.cfg.extensions = &sel;
    e.cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    RunOut r = run_cfg(&e.cfg, m, true, nullptr, 2);
    for (const MiyuraFrameStats& st : r.st) {
        CHECK(st.residual_mask & (1u << 6));
        CHECK(st.max_residual[6] > 0.005f);
        CHECK_EQ(st.worst_writer[6], 7u);
        CHECK_EQ(st.viol_count[6], 1u);
        CHECK(st.conflict_count >= 1u);
        CHECK_EQ(st.viol_count[0], 0u);  // 碰撞自身满足
    }
}

TEST(w7e_diag_does_not_perturb) {
    // 验收 3：同输入下 DIAG_RESIDUALS 开与关的输出、状态块、九项计数逐位相同
    for (bool group : {false, true}) {
        for (uint32_t hy : {0u, 1u}) {
            HyScene a(group, hy ? MIYURA_CHAIN_FLAG_HINGE_YIELD : 0u), b(group, hy ? MIYURA_CHAIN_FLAG_HINGE_YIELD : 0u);
            b.e->cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
            const V3 p = elev(0.5f);
            RunOut ra = run_cfg(&a.e->cfg, a.m, false, &p, 4);
            RunOut rb = run_cfg(&b.e->cfg, b.m, false, &p, 4);
            CHECK(ra.out == rb.out);
            CHECK(ra.state == rb.state);
            for (size_t k = 0; k < ra.st.size(); ++k) {
                CHECK(std::memcmp(&ra.st[k], &rb.st[k], 72) == 0);
                CHECK_EQ(ra.st[k].residual_mask, 0u);  // 关闭时追加成员全 0
                CHECK(rb.st[k].residual_mask != 0u);
            }
        }
    }
}

TEST(w7e_diag_struct_sizes) {
    HyScene s(true, 0u);
    s.e->cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    {  // MiyuraInstanceConfig.struct_size：64 接受、65..71 拒收（0x0102）、72 接受
        MiyuraInstanceConfig c = s.e->cfg;
        c.struct_size = 64;
        CHECK_EQ(vdetail(&c).status, MIYURA_OK);
        for (uint32_t sz = 65; sz <= 71; ++sz) {
            c.struct_size = sz;
            MiyuraErrorDetail d = vdetail(&c);
            CHECK_EQ(d.status, MIYURA_ERR_INVALID_STRUCT_SIZE);
            CHECK_EQ(d.field_code, MIYURA_FIELD_CONFIG_STRUCT_SIZE);
        }
        c.struct_size = 72;
        CHECK_EQ(vdetail(&c).status, MIYURA_OK);
        // 64 时 diag 字段视为 0（即使内存里非零也不读）
        c.struct_size = 64;
        c.diag_flags = 0xFFu;
        c.diag_reserved = 7u;
        CHECK_EQ(vdetail(&c).status, MIYURA_OK);
        c.struct_size = 72;
        MiyuraErrorDetail d = vdetail(&c);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CONFIG_DIAG_FLAGS);
        c.diag_flags = 1u;
        d = vdetail(&c);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CONFIG_DIAG_RESERVED);
        c.run_mode = 7u;  // 0x0104 先于 0x0108
        c.diag_flags = 2u;
        CHECK_EQ(vdetail(&c).field_code, MIYURA_FIELD_CONFIG_RUN_MODE);
    }
    {  // MiyuraFrameStats.struct_size：72 / 100 只写前 72 字节，其后原样保留；192 全写
        Inst I(&s.e->cfg);
        warm0(I.p, s.m);
        const V3 p = elev(0.5f);
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p, p, V3{}), MIYURA_OK);
        Frame f = make_frame(s.m, 1, 1.0f);
        f.ctl[0].ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
        f.finalize();
        Output o(2, 0);
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        for (uint32_t sz : {72u, 100u, 192u}) {
            uint8_t buf[sizeof(MiyuraFrameStats)];
            std::memset(buf, 0xAB, sizeof buf);
            std::memcpy(buf, &sz, 4);
            CHECK_EQ(miyura_read_frame_stats(I.p, 0, reinterpret_cast<MiyuraFrameStats*>(buf)), MIYURA_OK);
            const uint32_t written = sz >= 192u ? 192u : 72u;
            bool tail_kept = true;
            for (uint32_t k = written; k < sizeof buf; ++k) tail_kept = tail_kept && buf[k] == 0xAB;
            CHECK(tail_kept);
            if (sz == 192u) {
                MiyuraFrameStats st;
                std::memcpy(&st, buf, sizeof st);
                CHECK(st.residual_mask != 0u);
            }
        }
    }
}

TEST(w7e_diag_hot_switch_and_multistep) {
    HyScene s(true, 0u);
    Inst I(&s.e->cfg);
    warm0(I.p, s.m);
    const V3 p = elev(0.5f);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p, p, V3{}), MIYURA_OK);
    auto step = [&](uint64_t k) {
        Frame f = make_frame(s.m, k, 1.0f);
        f.ctl[0].ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
        f.finalize();
        Output o(2, 0);
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    };
    step(1);
    CHECK_EQ(rstats(I.p, 0).residual_mask, 0u);
    // 热切换：update_params 开启后自下一步生效；未知位拒收 0x0108
    MiyuraInstanceConfig c = s.e->cfg;
    c.diag_flags = 2u;
    MiyuraErrorDetail d{};
    d.struct_size = sizeof d;
    CHECK_EQ(miyura_update_params(I.p, &c, &d), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    CHECK_EQ(d.field_code, MIYURA_FIELD_CONFIG_DIAG_FLAGS);
    c.diag_flags = MIYURA_DIAG_RESIDUALS;
    CHECK_EQ(miyura_update_params(I.p, &c, &d), MIYURA_OK);
    CHECK_EQ(rstats(I.p, 0).residual_mask, 0u);  // 热更新不触碰已提交记录
    step(2);
    MiyuraFrameStats st = rstats(I.p, 0);
    CHECK(st.residual_mask & (1u << 2));
    CHECK_EQ(st.conflict_count, 1u);
    // 汇总（单链）与链记录一致
    MiyuraFrameStats sm = rstats(I.p, -1);
    CHECK(std::memcmp(&sm.residual_mask, &st.residual_mask, 192 - 72) == 0);
    // 关闭后追加成员全写 0
    c.diag_flags = 0u;
    CHECK_EQ(miyura_update_params(I.p, &c, &d), MIYURA_OK);
    step(3);
    st = rstats(I.p, 0);
    CHECK_EQ(st.residual_mask, 0u);
    CHECK_EQ(st.conflict_count, 0u);
}

TEST(w7e_diag_advance_time_accumulates) {
    // 多内部步：max 取各步最大、viol / conflict 取和（策略 2，3 个内部步）
    HyScene s(true, 0u);
    s.m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    s.m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    s.m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    s.m.cfg.time_adapter.max_substeps = 4;
    s.m.finalize();
    s.m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    s.m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    s.m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    s.m.cfg.time_adapter.max_substeps = 4;
    s.e.reset(new Ex(s.m));
    s.e->chains[0].flags = 0u;
    s.e->cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    Inst I(&s.e->cfg);
    warm0(I.p, s.m);
    const V3 p = elev(0.5f);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p, p, V3{}), MIYURA_OK);
    Frame f = make_frame(s.m, 1, 1.0f);
    f.ctl[0].ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
    f.finalize();
    MiyuraTimeAdvanceInput ad{};
    ad.struct_size = sizeof ad;
    ad.role_wind = f.in.role_wind;
    ad.external_parent_count = f.in.external_parent_count;
    ad.chain_count = f.in.chain_count;
    ad.external_parent_transforms = f.in.external_parent_transforms;
    ad.chains = f.in.chains;
    Output o(2, 0);
    uint32_t subs = 0;
    CHECK_EQ(miyura_advance_time(I.p, 0.05f, &ad, &o.out, &subs), MIYURA_OK);
    CHECK_EQ(subs, 3u);
    const MiyuraFrameStats st = rstats(I.p, 0);
    CHECK_EQ(st.internal_steps, 3u);
    CHECK_EQ(st.viol_count[2], 3u);
    CHECK_EQ(st.conflict_count, 3u);
    CHECK(near(st.max_residual[2], 0.03f, 1e-6f));
    CHECK_EQ(st.worst_writer[2], 14u);
}

TEST(w7e_diag_summary_and_saturation) {
    // 两条链：链 0 不可行（族 2 违例），链 1 可行。汇总取最大值所在链的 worst_writer；计数饱和置位
    Model m = hanging_chain(2, 0.1f);
    m.add_chain(2, 0.1f);
    for (uint32_t c = 0; c < 2; ++c) {
        MiyuraChainDesc& ch = m.chains[c];
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        m.nodes[c][0].collision_radius = 0.005f;
    }
    m.nodes[0][0].hinge_min[1] = kLockDown;
    m.nodes[0][0].hinge_max[1] = kLockDown;
    m.finalize();
    Ex e(m);
    e.cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    Inst I(&e.cfg);
    warm0(I.p, m);
    const V3 p = elev(0.5f);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p, p, V3{}), MIYURA_OK);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 1, 1, p, p, V3{}), MIYURA_OK);
    // 预置：链 0 的 viol_count[2] 与 conflict_count 已到上限；链 1 的 viol_count[3] 为 2^31（汇总求和溢出）
    std::memset(I.p->test_stats_seed, 0, sizeof(miyura::ChainStats) * 2);
    I.p->test_stats_seed[0].viol_count[2] = 0xFFFFFFFFu;
    I.p->test_stats_seed[0].conflict_count = 0xFFFFFFFFu;
    I.p->test_stats_seed[0].viol_count[3] = 0x80000000u;
    I.p->test_stats_seed[1].viol_count[3] = 0x80000000u;
    I.p->test_stats_seed_valid = 1;
    Frame f = make_frame(m, 1, 1.0f);
    for (auto& cc : f.ctl) cc.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -0.02f, -0.02f};
    f.finalize();
    Output o(4, 0);
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    const MiyuraFrameStats s0 = rstats(I.p, 0), s1 = rstats(I.p, 1), sm = rstats(I.p, -1);
    CHECK_EQ(s0.viol_count[2], 0xFFFFFFFFu);
    CHECK(s0.saturation_mask & (1u << (9 + 2)));
    CHECK_EQ(s0.conflict_count, 0xFFFFFFFFu);
    CHECK(s0.saturation_mask & (1u << 21));
    CHECK_EQ(s1.viol_count[2], 0u);
    CHECK_EQ(s1.saturation_mask, 0u);
    // 汇总
    CHECK_EQ(sm.residual_mask, s0.residual_mask | s1.residual_mask);
    CHECK_EQ(sm.max_residual[2], s0.max_residual[2]);
    CHECK_EQ(sm.worst_writer[2], s0.worst_writer[2]);
    CHECK_EQ(sm.viol_count[2], 0xFFFFFFFFu);
    CHECK_EQ(sm.viol_count[3], 0xFFFFFFFFu);  // 2^31 + 2^31 溢出
    CHECK(sm.saturation_mask & (1u << (9 + 3)));
    CHECK(sm.saturation_mask & (1u << 21));
    // 72 字节读出的饱和位与全宽读出相同（单链与汇总）
    for (int32_t ci : {0, -1}) {
        MiyuraFrameStats s72{};
        s72.struct_size = 72;
        CHECK_EQ(miyura_read_frame_stats(I.p, ci, &s72), MIYURA_OK);
        CHECK_EQ(s72.saturation_mask, (ci < 0 ? sm : s0).saturation_mask);
    }
}

// 内联点上 6 / 8 只给 X4，其余扩展记 19；阶段间点的专码不变
TEST(w7e_diag_writer_codes_by_point) {
    namespace E = miyura::ext;
    CHECK_EQ(miyura::diag_phase_code(E::PT_C_INLINE, 4u), 6u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_D_INLINE, 4u), 8u);
    for (uint32_t id : {1u, 2u, 3u, 9u, 10u, 11u}) {
        CHECK_EQ(miyura::diag_phase_code(E::PT_C_INLINE, id), 19u);
        CHECK_EQ(miyura::diag_phase_code(E::PT_D_INLINE, id), 19u);
    }
    CHECK_EQ(miyura::diag_phase_code(E::PT_P2, 10u), 2u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P2, 2u), 3u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P2, 3u), 4u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P3, 9u), 10u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P3, 11u), 11u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P1, 4u), 19u);
    CHECK_EQ(miyura::diag_phase_code(E::PT_P4, 10u), 19u);
}

TFW_MAIN()
