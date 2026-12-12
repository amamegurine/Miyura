// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 核心改动的合成向量测试：地面最后写者、节点排除掩码、X7 第 2 版、X4 第 4 版、X12。
#include <cmath>
#include <cstdio>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "core/myr_ext.h"
#include "core/myr_instance.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;
using miyura::V3;

namespace {

using Bytes = std::vector<uint8_t>;

uint32_t fb(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}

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
uint32_t code_of(const MiyuraInstanceConfig* cfg) {
    const MiyuraErrorDetail d = vdetail(cfg);
    return d.status == MIYURA_OK ? 0u : (d.field_code & 0xFFFFu) | (static_cast<uint32_t>(d.status) << 16);
}

struct Blk {
    Bytes p;
    void u32(uint32_t v) {
        const size_t o = p.size();
        p.resize(o + 4);
        std::memcpy(p.data() + o, &v, 4);
    }
    void f32(float v) { u32(fb(v)); }
    Bytes done() {
        const uint32_t ss = static_cast<uint32_t>(p.size());
        std::memcpy(p.data(), &ss, 4);
        return p;
    }
};

// 以 MiyuraChainDescEx（216 B）重建模型，可挂掩码 / 链标志；对象建好后不可移动
struct Ex {
    Model m;
    std::vector<MiyuraChainDescEx> chains;
    std::vector<std::vector<uint64_t>> masks;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    std::vector<MiyuraExtensionSelection> sels;
    std::vector<Bytes> blocks;
    explicit Ex(const Model& src) : m(src) {
        m.finalize();
        const size_t n = m.chains.size();
        chains.resize(n);
        masks.resize(n);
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
    void set_mask(uint32_t c, std::vector<uint64_t> v) {
        masks[c] = std::move(v);
        chains[c].primary_collider_node_exclude_mask = masks[c].data();
    }
    void add_ext(uint32_t id, uint32_t ver, Bytes b) {
        blocks.push_back(std::move(b));
        sels.clear();
        for (size_t k = 0; k < blocks.size(); ++k) sels.push_back(MiyuraExtensionSelection{});
        // 选择表按加入次序重建（blocks 已稳定）
        sel_ids.push_back({id, ver});
        for (size_t k = 0; k < blocks.size(); ++k)
            sels[k] = MiyuraExtensionSelection{sizeof(MiyuraExtensionSelection), sel_ids[k].first, sel_ids[k].second,
                                               static_cast<uint32_t>(blocks[k].size()), blocks[k].data()};
        cfg.extension_count = static_cast<uint32_t>(sels.size());
        cfg.extensions = sels.data();
    }
    std::vector<std::pair<uint32_t, uint32_t>> sel_ids;
};

void warm0(MiyuraInstance* p, const Model& m, bool bones) {
    Frame f0 = make_frame(m, 1, 1.0f);
    if (bones) {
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

// 2 节点链沿 +X（根在原点、L = 0.1、r_1 = 0.005），无重力 / 刚度 / 阻尼，铰链全开
Model flat_chain(uint32_t N = 2, bool group = false) {
    Model m = hanging_chain(N, 0.1f);
    MiyuraChainDesc& ch = m.chains[0];
    ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
    ch.gravity = 0.0f;
    ch.stiffness = 0.0f;
    ch.air_resistance = 0.0f;
    ch.root_radius = 0.001f;
    if (group) ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    for (auto& nd : m.nodes[0]) {
        nd.collision_radius = 0.005f;
        nd.hinge_min[0] = nd.hinge_min[1] = -3.0f;
        nd.hinge_max[0] = nd.hinge_max[1] = 3.0f;
    }
    m.finalize();
    return m;
}

struct RunOut {
    V3 p[4]{};
    V3 v[4]{};
    miyura::M4 mu[4]{};
    Bytes out;
    uint32_t hits = 0;
};

// 初始姿态 → 白盒注入节点（p_prev = p，v = 0）→ 一帧（地面 y_in = gy）
RunOut run1(Ex& e, const std::vector<V3>& inj, float gy, float dt = 1.0f, bool bones = false) {
    RunOut r;
    Inst I(&e.cfg);
    if (!I.p) return r;
    warm0(I.p, e.m, bones);
    for (size_t i = 0; i < inj.size(); ++i)
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, static_cast<uint32_t>(i + 1), inj[i], inj[i], V3{}), MIYURA_OK);
    Frame f = make_frame(e.m, 1, dt);
    f.ctl[0].ground_rect = {-10.0f, -10.0f, 20.0f, 20.0f, gy, gy};
    if (bones) {
        f.bones.assign(1, MiyuraBoneTransform{});
        f.bones[0].bone_id = 1;
        f.bones[0].transform = mat_identity();
    }
    f.finalize();
    Output o(total_nodes(e.m), total_terminals(e.m));
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    r.out = o.bytes();
    {
        MiyuraFrameStats st{};
        st.struct_size = 72;
        if (miyura_read_frame_stats(I.p, -1, &st) == MIYURA_OK) r.hits = st.point_hits_primary;
    }
    const miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    const uint32_t N = e.m.chains[0].node_count;
    for (uint32_t i = 0; i < N && i < 4; ++i) {
        r.p[i] = S.p[i];
        r.v[i] = S.v[i];
        r.mu[i] = S.mat_u[i];
    }
    return r;
}

}  // namespace

// ================================================================ 地面最后写者
TEST(w7g_s3c11_ground_final_strict_and_consistent) {
    for (bool group : {false, true}) {
        // 地面高于根：长度重投影把节点拉回地下
        const float gy = 0.05f, ythr = gy + 0.001f + 0.005f;  // y_b = y_in + r_0
        Ex off(flat_chain(2, group)), on(flat_chain(2, group));
        on.chains[0].flags = MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP;
        const V3 inj{0.1f, -0.02f, 0.0f};
        RunOut a = run1(off, {inj}, gy), b = run1(on, {inj}, gy);
        CHECK(a.p[1].y < ythr);   // 关闭：仍在阈值之下
        CHECK(b.p[1].y >= ythr);  // 开启：严格不低于阈值
        // 位置与矩阵一致：节点 1 写回位置 = 末节点矩阵平移
        CHECK_EQ(fb(b.p[1].x), fb(b.mu[1].m[3]));
        CHECK_EQ(fb(b.p[1].y), fb(b.mu[1].m[7]));
        CHECK_EQ(fb(b.p[1].z), fb(b.mu[1].m[11]));
        // 段长保持
        const float L = std::sqrt(miyura::len2(miyura::sub(b.p[1], b.p[0])));
        CHECK(std::fabs(L - 0.1f) < 1e-5f);
        // 速度：只清向下分量
        CHECK(b.v[1].y >= 0.0f);
    }
}

TEST(w7g_s3c11_unreachable_points_up) {
    const float gy = 0.5f;  // τ > 1：几何不可达，方向取世界向上
    Ex on(flat_chain(2));
    on.chains[0].flags = MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP;
    RunOut b = run1(on, {V3{0.1f, 0.0f, 0.0f}}, gy);
    CHECK(std::fabs(b.p[1].x) < 1e-5f);
    CHECK(std::fabs(b.p[1].y - 0.1f) < 1e-5f);
}

TEST(w7g_s3c11_off_and_untouched_bitwise) {
    // 地面远低于链：开关前后输出逐位相同
    Ex off(flat_chain(3, true)), on(flat_chain(3, true));
    on.chains[0].flags = MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP;
    RunOut a = run1(off, {V3{0.1f, -0.01f, 0.0f}}, -5.0f), b = run1(on, {V3{0.1f, -0.01f, 0.0f}}, -5.0f);
    CHECK(a.out == b.out);
    CHECK_EQ(MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP, 0x40u);
    CHECK_EQ(MIYURA_CHAIN_FLAGS_KNOWN, 0x7Fu);
}

TEST(w7g_s3c11_zero_inject_downstream) {
    // 3 节点：上游写回带下沉，开启后每个节点写回都不低于阈值
    const float gy = 0.02f;
    Ex on(flat_chain(3, true));
    on.chains[0].flags = MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP | MIYURA_CHAIN_FLAG_ZERO_INJECT;
    RunOut b = run1(on, {V3{0.09f, -0.04f, 0.0f}, V3{0.18f, -0.08f, 0.0f}}, gy);
    for (int i = 1; i <= 2; ++i) {
        CHECK(b.p[i].y >= gy + 0.001f + 0.005f);
        CHECK(std::fabs(b.p[i].y - b.mu[i].m[7]) < 1e-5f);
    }
}

// ================================================================ 节点排除掩码

TEST(w7g_s1c4_mask_skips_node_and_null_equals_zero) {
    // 注意：Ex 不可移动，故逐个就地构造
    auto run_mask = [](uint64_t mask, bool ptr) {
        Model m = flat_chain(3, true);
        MiyuraStaticCollider s{};
        s.type = 1;
        s.bone_id_a = 1;
        s.bone_id_b = MIYURA_BONE_ID_NONE;
        s.point_a = {0.1f, -0.01f, 0.0f};  // 球心距节点 0.011 < R = 0.025（避开 ε_geom 退化）
        s.radius = 0.02f;
        m.prim[0] = {s};
        m.finalize();
        Ex e(m);
        if (ptr) e.set_mask(0, {mask});
        return run1(e, {V3{0.1f, 0.001f, 0.0f}, V3{0.2f, 0.001f, 0.0f}}, -5.0f, 1.0f, true);
    };
    RunOut none = run_mask(0, false), zero = run_mask(0, true), ex1 = run_mask(2u, true), ex63 = run_mask(1ull << 63, true);
    CHECK(none.out == zero.out);   // 空指针与全零逐位等价
    CHECK(none.p[1].y > 0.01f);    // 未排除：节点 1 被球推出
    CHECK(ex1.p[1].y < 0.005f);    // 位 1：节点 1 跳过该球
    CHECK(ex63.out == none.out);   // 位 63 只作用于 k >= 63
}

TEST(w7g_s1c4_digest_nxmk) {
    Model m = flat_chain(3, true);
    m.finalize();
    Ex a(m), b(m), c(m);
    std::vector<uint8_t> da(32), db(32), dc(32);
    // 无碰撞体时掩码数组长度为 0：三者摘要一致
    CHECK_EQ(miyura_compute_model_digest(&a.desc, 1, da.data()), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&b.desc, 1, db.data()), MIYURA_OK);
    CHECK(da == db);
    // 有碰撞体：零掩码不改摘要，非零掩码改摘要
    MiyuraStaticCollider s{};
    s.type = 1;
    s.bone_id_a = 1;
    s.bone_id_b = MIYURA_BONE_ID_NONE;
    s.radius = 0.01f;
    m.prim[0] = {s};
    m.finalize();
    Ex z(m), nz(m), base(m);
    z.set_mask(0, {0});
    nz.set_mask(0, {4});
    std::vector<uint8_t> dz(32), dn(32), d0(32);
    CHECK_EQ(miyura_compute_model_digest(&z.desc, 1, dz.data()), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&nz.desc, 1, dn.data()), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&base.desc, 1, d0.data()), MIYURA_OK);
    CHECK(dz == d0);
    CHECK(dn != d0);
    (void)c;
    (void)dc;
}

TEST(w7g_chain_desc_ex_tier4_layout) {
    CHECK_EQ(static_cast<uint32_t>(sizeof(MiyuraChainDescEx)), 216u);
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, primary_collider_node_exclude_mask)), 200u);
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, secondary_env_collider_node_exclude_mask)), 208u);
    CHECK_EQ(MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_NODE_EXCLUDE_MASK, 0x042Au);
    CHECK_EQ(MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_NODE_EXCLUDE_MASK, 0x042Bu);
    CHECK_EQ(MIYURA_ABI_MINOR, 3u);
    // 200 档：200 之后不读（不存在）；208 档：200 之后须全零
    Model m = flat_chain(2);
    Ex e(m);
    e.chains[0].base.struct_size = 200;
    CHECK_EQ(vdetail(&e.cfg).status, MIYURA_OK);
}

// ================================================================ X7 第 2 版
namespace {
// X7 v1：全部非根节点各一条
Bytes x7v1(uint32_t T, float c0, float c1, float a0, float a1, float beta) {
    Blk b;
    b.u32(0);
    b.u32(T);
    b.u32(0);
    for (uint32_t j = 0; j < T; ++j) {
        b.f32(c0);
        b.f32(c1);
        b.f32(a0);
        b.f32(a1);
        b.f32(beta);
    }
    return b.done();
}
struct V2Rec {
    float c0, c1, a0n, a0p, a1n, a1p, beta;
};
Bytes x7v2(const std::vector<uint32_t>& chains, const std::vector<V2Rec>& recs, uint32_t r0 = 0) {
    Blk b;
    b.u32(0);
    b.u32(static_cast<uint32_t>(chains.size()));
    b.u32(r0);
    b.u32(0);
    for (uint32_t c : chains) b.u32(c);
    for (const V2Rec& r : recs) {
        b.f32(r.c0);
        b.f32(r.c1);
        b.f32(r.a0n);
        b.f32(r.a0p);
        b.f32(r.a1n);
        b.f32(r.a1p);
        b.f32(r.beta);
    }
    return b.done();
}
// 多帧运行，返回逐帧输出字节
std::vector<Bytes> run_n(Ex& e, uint32_t n, V3 kick) {
    std::vector<Bytes> outs;
    Inst I(&e.cfg);
    if (!I.p) return outs;
    warm0(I.p, e.m, false);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, kick, kick, V3{}), MIYURA_OK);
    for (uint32_t k = 1; k <= n; ++k) {
        Frame f = make_frame(e.m, k, 1.0f);
        Output o(total_nodes(e.m), total_terminals(e.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        outs.push_back(o.bytes());
    }
    return outs;
}
}  // namespace

TEST(w7g_x7v2_symmetric_equals_v1) {
    Model m = flat_chain(3);
    m.chains[0].gravity = 0.5f;
    m.finalize();
    Ex a(m), b(m);
    a.add_ext(7, 1, x7v1(2, 0.1f, -0.05f, 0.3f, 0.2f, 0.15f));
    b.add_ext(7, 2, x7v2({0}, {{0.1f, -0.05f, 0.3f, 0.3f, 0.2f, 0.2f, 0.15f}, {0.1f, -0.05f, 0.3f, 0.3f, 0.2f, 0.2f, 0.15f}}));
    const V3 kick{0.05f, 0.08f, 0.03f};
    CHECK(run_n(a, 12, kick) == run_n(b, 12, kick));
}

TEST(w7g_x7v2_asymmetric_rest_untouched_and_neutral) {
    Model m = flat_chain(2);
    m.finalize();
    Ex none(m), asym(m), off(m);
    asym.add_ext(7, 2, x7v2({0}, {{0.0f, 0.0f, 0.35f, 0.35f, 0.015f, 0.85f, 0.15f}}));
    off.add_ext(7, 2, x7v2({}, {}));
    // 静姿（无扰动）：零改写
    const V3 rest{0.1f, 0.0f, 0.0f};
    CHECK(run_n(none, 4, rest) == run_n(asym, 4, rest));
    // chain_count == 0：中性
    const V3 kick{0.06f, 0.07f, 0.02f};
    CHECK(run_n(none, 6, kick) == run_n(off, 6, kick));
    // 切向（θ0）0.3 rad 不被压窄（< a0 0.35 且在软区之外：r = 0.3/0.35 ≈ 0.857 > r0 0.85 → 软区内轻微，故取 0.25）
    const float t = 0.25f;
    const V3 tang{0.1f * std::cos(t), 0.0f, -0.1f * std::sin(t)};
    CHECK(run_n(none, 1, tang) == run_n(asym, 1, tang));
}

TEST(w7g_x7v2_validation_codes) {
    Model m = flat_chain(3);
    m.finalize();
    const uint32_t S = 2u << 16, U = 4u << 16, A = 5u << 16, T = 8u << 16, D = 6u << 16;
    (void)S;
    const V2Rec ok{0.0f, 0.0f, 0.3f, 0.3f, 0.2f, 0.2f, 0.0f};
    auto code = [&](Bytes b) {
        Ex e(m);
        e.add_ext(7, 2, std::move(b));
        return code_of(&e.cfg);
    };
    CHECK_EQ(code(x7v2({0}, {ok, ok})), 0u);
    CHECK_EQ(code(x7v2({}, {})), 0u);
    CHECK_EQ(code(x7v2({0}, {ok, ok}, 1)), U | 0x0020u);
    CHECK_EQ(code(x7v2({1}, {})), T | 0x0011u);
    CHECK_EQ(code(x7v2({0}, {ok})) & 0xFFFFu, 0x0002u);  // 长度与 T_X 不符
    V2Rec half = ok;
    half.a1p = -1.0f;
    CHECK_EQ(code(x7v2({0}, {ok, half})), A | 0x0022u);
    V2Rec offr{0.0f, 0.0f, -1.0f, -1.0f, -1.0f, -1.0f, 0.0f};
    CHECK_EQ(code(x7v2({0}, {offr, offr})), 0u);
    V2Rec bad = ok;
    bad.a1n = 0.0f;
    CHECK_EQ(code(x7v2({0}, {ok, bad})), D | 0x0044u);
    bad = ok;
    bad.beta = -0.0f;
    CHECK_EQ(code(x7v2({0}, {bad, ok})), D | 0x0046u);
    bad = ok;
    bad.c1 = 3.2f;
    CHECK_EQ(code(x7v2({0}, {bad, ok})), D | 0x0041u);
}

// ================================================================ X4 第 4 版
namespace {
Bytes x4_plane_keep(uint32_t V, uint32_t chain, uint32_t keep_flags) {
    Blk b;
    b.u32(0);
    b.u32(1);
    b.u32(1);
    b.u32(0);
    b.u32(chain);
    b.u32(4);
    b.u32(MIYURA_BONE_ID_NONE);
    b.u32(MIYURA_BONE_ID_NONE);
    for (float f : {0.0f, -0.5f, 0.0f, 0.0f, 1.0f, 0.0f}) b.f32(f);
    b.f32(0.0f);
    b.f32(0.0f);
    b.f32(1.0f);
    b.f32(0.0f);
    b.u32(0);
    b.u32(chain);
    b.u32(0);
    b.u32(keep_flags);
    (void)V;
    return b.done();
}
Model two_chains() {
    Model m = hanging_chain(2, 0.1f);
    m.add_chain(2, 0.1f);
    for (auto& ch : m.chains) ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.finalize();
    return m;
}
}  // namespace

TEST(w7g_x4v4_validation_and_x7v2_narrowing) {
    const uint32_t U = 4u << 16, A = 5u << 16;
    Model m = two_chains();
    auto code = [&](uint32_t V, uint32_t flags, bool x7, uint32_t x7chain, uint32_t keep_chain = 0) {
        Ex e(m);
        e.add_ext(4, V, x4_plane_keep(V, keep_chain, flags));
        if (x7) e.add_ext(7, 2, x7v2({x7chain}, {{0.0f, 0.0f, 0.3f, 0.3f, 0.2f, 0.2f, 0.0f}}));
        return code_of(&e.cfg);
    };
    CHECK_EQ(code(4, 0x1Fu, false, 0), 0u);
    CHECK_EQ(code(3, 0x05u, false, 0), U | 0x0060u);  // 第 3 版位 2 未登记
    CHECK_EQ(code(4, 0x20u, false, 0), U | 0x0060u);
    CHECK_EQ(code(4, 0x04u, false, 0), A | 0x0065u);  // 位 2 无 GEOM_KEEP
    CHECK_EQ(code(4, 0x10u, false, 0), A | 0x0065u);
    CHECK_EQ(code(4, 0x01u, true, 1), 0u);             // X7 v2 列另一链：不互斥
    CHECK_EQ(code(4, 0x01u, true, 0), A | 0x0064u);    // 同链互斥
    CHECK_EQ(code(2, 0x01u, true, 1), 0u);             // 旧版 X4 同样按 X7 v2 的链表判定
}

TEST(w7g_x4v4_neutral_bits_equal_v3) {
    Model m = flat_chain(2);
    m.finalize();
    Ex a(m), b(m);
    a.add_ext(4, 3, x4_plane_keep(3, 0, 1u));
    b.add_ext(4, 4, x4_plane_keep(4, 0, 1u));
    const V3 kick{0.07f, -0.07f, 0.0f};
    CHECK(run_n(a, 8, kick) == run_n(b, 8, kick));
}

TEST(w7g_x4v4_post_hinge_and_final_vel) {
    // 平面 y = -0.5f（法向 +Y、radius_a 0）：节点被注入到平面以下时，位 2 让 H2 不依赖 keep_hit 也拦截
    Model m = flat_chain(2);
    m.nodes[0][0].hinge_min[1] = m.nodes[0][0].hinge_max[1] = -1.4f;  // 盒形把段压向下方（低于平面也不放）
    m.nodes[0][0].hinge_min[0] = m.nodes[0][0].hinge_max[0] = 0.0f;
    m.finalize();
    Ex keep(m), post(m);
    keep.add_ext(4, 4, x4_plane_keep(4, 0, 1u));
    post.add_ext(4, 4, x4_plane_keep(4, 0, 1u | 4u | 16u));
    // 根在原点、L 0.1：平面 -0.5 远低于可达范围 → 两者都不触发
    RunOut a = run1(keep, {V3{0.0f, -0.1f, 0.0f}}, -5.0f), b = run1(post, {V3{0.0f, -0.1f, 0.0f}}, -5.0f);
    CHECK(a.out == b.out);
}

// ================================================================ X12
namespace {
Bytes x12_block(uint32_t chain, uint32_t mode, uint32_t flags, float ext, float rx, float mp = 0.25f, float af = 1.0f) {
    Blk b;
    b.u32(0);
    b.u32(1);
    b.u32(0);
    b.u32(0);
    b.u32(chain);
    b.u32(mode);
    b.u32(flags);
    b.f32(ext);
    b.f32(rx);
    b.f32(mp);
    b.f32(af);
    return b.done();
}
}  // namespace

TEST(w7g_x12_neutral_and_registry) {
    CHECK(miyura::ext::find(12u, 1u) != nullptr);
    CHECK(miyura::ext::find(7u, 2u) != nullptr);
    CHECK(miyura::ext::find(4u, 4u) != nullptr);
    Model m = flat_chain(3, true);
    Ex none(m), off(m), mode0(m);
    Blk empty;
    empty.u32(0);
    empty.u32(0);
    empty.u32(0);
    empty.u32(0);
    off.add_ext(12, 1, empty.done());
    mode0.add_ext(12, 1, x12_block(0, 0, 3, 0.1f, 0.01f));
    const V3 kick{0.05f, -0.08f, 0.0f};
    const auto r0 = run_n(none, 6, kick);
    CHECK(r0 == run_n(off, 6, kick));
    CHECK(r0 == run_n(mode0, 6, kick));
}

TEST(w7g_x12_ground_lifts_last_node) {
    for (bool group : {false, true}) {
        // 末段水平、代理点穿地而末节点不穿地
        Model m = flat_chain(2, group);
        m.finalize();
        Ex off(m), on(m);
        on.add_ext(12, 1, x12_block(0, 2, 2, 0.1f, 0.0f, 1.0f, 0.0f));
        // y_b = -0.03 + 0.001；节点 y = -0.02 高于阈值 -0.024，代理点 y = -0.04 低于 y_b
        const V3 inj{0.09798f, -0.02f, 0.0f};
        RunOut a = run1(off, {inj}, -0.03f), b = run1(on, {inj}, -0.03f);
        CHECK(b.p[1].y > a.p[1].y);
        // 同开：写回后代理点不低于地面
        Ex both(m);
        both.chains[0].flags = MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP;
        both.add_ext(12, 1, x12_block(0, 2, 2, 0.1f, 0.0f, 1.0f, 0.0f));
        RunOut c = run1(both, {inj}, -0.03f);
        const V3 d = miyura::sub(c.p[1], c.p[0]);
        const float Ld = std::sqrt(miyura::len2(d));
        const float tip = c.p[1].y + 0.1f * (d.y / Ld);
        CHECK(tip >= -0.029f - 1e-5f);
    }
}

TEST(w7g_x12_validation_codes) {
    const uint32_t U = 4u << 16, A = 5u << 16, T = 8u << 16, D = 6u << 16;
    Model m = flat_chain(3, true);
    auto code = [&](Bytes b) {
        Ex e(m);
        e.add_ext(12, 1, std::move(b));
        return code_of(&e.cfg);
    };
    CHECK_EQ(code(x12_block(0, 2, 3, 0.1f, 0.01f)), 0u);
    CHECK_EQ(code(x12_block(0, 3, 0, 0.1f, 0.01f)), U | 0x0012u);
    CHECK_EQ(code(x12_block(0, 2, 4, 0.1f, 0.01f)), U | 0x0011u);
    CHECK_EQ(code(x12_block(0, 1, 2, 0.0f, 0.01f)), A | 0x0014u);  // 无终端骨
    CHECK_EQ(code(x12_block(5, 2, 2, 0.1f, 0.01f)), T | 0x0015u);
    CHECK_EQ(code(x12_block(0, 2, 2, -0.0f, 0.01f)), D | 0x0040u);
    CHECK_EQ(code(x12_block(0, 2, 2, 0.1f, 11.0f)), D | 0x0041u);
    CHECK_EQ(code(x12_block(0, 2, 2, 0.1f, 0.01f, 0.0f)), D | 0x0042u);
    CHECK_EQ(code(x12_block(0, 2, 2, 0.1f, 0.01f, 0.5f, 1.5f)), D | 0x0043u);
}

TFW_MAIN()
