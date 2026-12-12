// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M3 阶段 D 线段碰撞单元测试：线段部分、调度与同伴写回。
// 手工构造 Ctx，直接调用 segment_collide_chain，不依赖群组管线。
#include <cmath>
#include <cstring>

#include "core/myr_collision.h"
#include "core/myr_frame.h"
#include "core/myr_instance.h"
#include "core/myr_stages.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;
using miyura::M4;
using miyura::V3;

namespace {

bool near(float a, float b, float tol) { return std::fabs(a - b) <= tol; }
bool near3(V3 a, V3 b, float tol) { return near(a.x, b.x, tol) && near(a.y, b.y, tol) && near(a.z, b.z, tol); }
bool finite3(V3 v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }
constexpr float PZ = 0.0f;  // +0.0f
const uint32_t NONE = MIYURA_BONE_ID_NONE;

#define CHECK_V3_BITS(v, X, Y, Z) \
    do {                          \
        CHECK_BITS((v).x, (X));   \
        CHECK_BITS((v).y, (Y));   \
        CHECK_BITS((v).z, (Z));   \
    } while (0)

struct Harness {
    Model m;
    Frame f;
    MiyuraInstance* inst = nullptr;
    miyura::FrameView fv{};
    Harness() = default;
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;
    ~Harness() {
        if (inst) miyura_destroy(inst);
    }
    bool build() {
        m.finalize();
        if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return false;
        f.finalize();
        fv = miyura::view_of(&f.in);
        miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
        return miyura::frame_content(inst, fv, *S.completed_steps, *S.deferred_warmup, false) == MIYURA_OK;
    }
    miyura::Ctx ctx() {
        miyura::KernelOpts o;
        o.dt = 1.0f;
        return miyura::Ctx{inst, inst->model, miyura::make_state_view(inst->layout, inst->state), fv, o, 1.0f};
    }
};

MiyuraStaticCollider sc(uint32_t type, uint32_t ba, uint32_t bb, float r, V3 a, V3 b) {
    MiyuraStaticCollider c{};
    c.type = type;
    c.bone_id_a = ba;
    c.bone_id_b = bb;
    c.radius = r;
    c.point_a = {a.x, a.y, a.z};
    c.point_b = {b.x, b.y, b.z};
    return c;
}

// 单链模型：N 个节点、碰撞模式 mode、全部节点半径 r、分阶段管线（允许同伴引用）
void single_model(Harness& h, uint32_t N, uint8_t mode, float r) {
    h.m = hanging_chain(N, 0.1f);
    h.m.chains[0].collision_mode = mode;
    h.m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    for (auto& n : h.m.nodes[0]) n.collision_radius = r;
}
void bone(Harness& h, uint32_t id, float x, float y, float z) {
    h.f.bones.push_back(MiyuraBoneTransform{id, mat_translate(x, y, z)});
}

void put(miyura::Ctx& x, uint32_t c, uint32_t i, V3 v) { x.S.p[x.idx(c, i)] = v; }
V3 get(const miyura::Ctx& x, uint32_t c, uint32_t i) { return x.S.p[x.idx(c, i)]; }
float hits(const miyura::Ctx& x, uint32_t c, uint32_t i) { return x.S.hit_count[x.idx(c, i)]; }
void refresh_all(miyura::Ctx& x) {
    for (uint32_t c = 0; c < x.m.M; ++c) {
        x.S.cache_valid[c * 2] = 0;
        miyura::refresh_collision_cache(x, c);
    }
}
void zero_hits(miyura::Ctx& x) {
    for (uint32_t i = 0; i < x.m.total_nodes; ++i) x.S.hit_count[i] = 0.0f;
}

}  // namespace

// ------------------------------------------------------------------ 球体、固定根保护
TEST(m3_sphere_lock_start_mode2) {
    // 模式 2：节点 1 骨段 (0,1) 的 lock_start 为真，p0 不动，p1 权重 1
    Harness h;
    single_model(h, 3, 2, 0.5f);
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, 0, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 0, V3{-3, 0.5f, 0});
    put(x, 0, 1, V3{3, 0.5f, 0});
    put(x, 0, 2, V3{3, 50, 0});
    miyura::segment_collide_chain(x, 0);
    // t = 0.5，Q = (0,0.5,0)，R = 1，Δp = (0,0.5,0)
    CHECK_V3_BITS(get(x, 0, 0), -3.0f, 0.5f, PZ);  // 固定根不动
    CHECK_V3_BITS(get(x, 0, 1), 3.0f, 1.0f, PZ);   // 全额推斥
    CHECK_V3_BITS(get(x, 0, 2), 3.0f, 50.0f, PZ);
    CHECK_BITS(hits(x, 0, 0), PZ);
    CHECK_BITS(hits(x, 0, 1), 1.0f);
    CHECK_BITS(hits(x, 0, 2), PZ);
}

TEST(m3_sphere_weighted_non_lock) {
    // 模式 1 从节点 2 开始：骨段 (1,2)，t = 0.25，按 (1-t)、t 加权
    Harness h;
    single_model(h, 3, 1, 0.5f);
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, -1.5f, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 0, V3{0, 0, 100});
    put(x, 0, 1, V3{-3, 0.5f, 0});
    put(x, 0, 2, V3{3, 0.5f, 0});
    miyura::segment_collide_chain(x, 0);
    // Δp = (0,0.5,0)；acc0 = 0.75·Δp，acc1 = 0.25·Δp
    CHECK_V3_BITS(get(x, 0, 0), PZ, PZ, 100.0f);
    CHECK_V3_BITS(get(x, 0, 1), -3.0f, 0.875f, PZ);
    CHECK_V3_BITS(get(x, 0, 2), 3.0f, 0.625f, PZ);
    CHECK_BITS(hits(x, 0, 0), PZ);
    CHECK_BITS(hits(x, 0, 1), 1.0f);
    CHECK_BITS(hits(x, 0, 2), 1.0f);
}

TEST(m3_in_layer_average_and_counts) {
    // 同一层两个相同球体：累计 2 次后按 1/h 均分写回（不是叠加），计数加 2
    Harness h;
    single_model(h, 3, 1, 0.5f);
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, -1.5f, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 1, V3{-3, 0.5f, 0});
    put(x, 0, 2, V3{3, 0.5f, 0});
    miyura::segment_collide_chain(x, 0);
    CHECK_V3_BITS(get(x, 0, 1), -3.0f, 0.875f, PZ);
    CHECK_V3_BITS(get(x, 0, 2), 3.0f, 0.625f, PZ);
    CHECK_BITS(hits(x, 0, 1), 2.0f);
    CHECK_BITS(hits(x, 0, 2), 2.0f);
}

TEST(m3_layer_instant_transfer) {
    // 二级环境层先推动，主缓存层基于写回后的位置求值
    for (int enable = 1; enable >= 0; --enable) {
        Harness h;
        single_model(h, 3, 2, 0.5f);
        h.m.sec[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
        h.m.prim[0].push_back(sc(1, 8, NONE, 0.0f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        h.f.ctl[0].enable_secondary_env = static_cast<uint8_t>(enable);
        bone(h, 7, 0, 0, 0);
        bone(h, 8, 3, 1.4f, 0);
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        zero_hits(x);
        put(x, 0, 0, V3{-3, 0.5f, 0});
        put(x, 0, 1, V3{3, 0.5f, 0});
        put(x, 0, 2, V3{3, 50, 0});
        miyura::segment_collide_chain(x, 0);
        CHECK_V3_BITS(get(x, 0, 0), -3.0f, 0.5f, PZ);
        if (enable == 1) {
            // 二级层：p1 -> (3,1,0)；主层：原位置 (3,0.5) 距 (3,1.4) 为 0.9 > R = 0.5 不会命中，
            // 新位置 (3,1) 距最近点 0.4 < 0.5 命中，Δp = (0,-0.1,0)
            CHECK(near3(get(x, 0, 1), V3{3, 0.9f, 0}, 1e-6f));
            CHECK_BITS(hits(x, 0, 1), 2.0f);
        } else {
            // 二级环境关闭：不求值二级层，主层也不命中
            CHECK_V3_BITS(get(x, 0, 1), 3.0f, 0.5f, PZ);
            CHECK_BITS(hits(x, 0, 1), PZ);
        }
    }
}

// ------------------------------------------------------------------ 胶囊
TEST(m3_capsule_non_parallel) {
    Harness h;
    single_model(h, 3, 2, 0.5f);
    h.m.prim[0].push_back(sc(2, 7, 8, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, 0, 0, -5);
    bone(h, 8, 0, 0, 5);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 0, V3{-3, 0.5f, 0});
    put(x, 0, 1, V3{3, 0.5f, 0});
    put(x, 0, 2, V3{3, 50, 0});
    miyura::segment_collide_chain(x, 0);
    // 最近点对 Q = (0,0.5,0)，C = (0,0,0)，Δp = (0,0.5,0)，lock_start：全额给 p1
    CHECK_V3_BITS(get(x, 0, 0), -3.0f, 0.5f, PZ);
    CHECK(near3(get(x, 0, 1), V3{3, 1.0f, 0}, 1e-5f));
    CHECK_BITS(hits(x, 0, 1), 1.0f);
    CHECK_BITS(hits(x, 0, 0), PZ);
}

TEST(m3_capsule_parallel_fallback_order) {
    // 近平行四端点回退，固定决胜序 0 -> 1 -> 2 -> 3，严格小于才替换
    // 通用：模式 1，N = 3，骨段 (1,2) 非锁定；r_seg = 0.25、r_c = 0.25，R = 0.5
    auto run = [&](V3 A, V3 B, V3 s0, V3 s1, V3* o1, V3* o2, float* h1, float* h2) {
        Harness h;
        single_model(h, 3, 1, 0.25f);
        h.m.prim[0].push_back(sc(2, 7, 8, 0.25f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        bone(h, 7, A.x, A.y, A.z);
        bone(h, 8, B.x, B.y, B.z);
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        zero_hits(x);
        put(x, 0, 1, s0);
        put(x, 0, 2, s1);
        miyura::segment_collide_chain(x, 0);
        *o1 = get(x, 0, 1);
        *o2 = get(x, 0, 2);
        *h1 = hits(x, 0, 1);
        *h2 = hits(x, 0, 2);
    };
    V3 o1, o2;
    float h1, h2;
    // 完全平行（q_c = 0）且候选 0 与 1 平局（q = 0.25）：取候选 0，t = 0，推斥全部落在近端
    run(V3{0, 0, 0}, V3{1000, 0, 0}, V3{100, 0.3f, 0}, V3{200, 0.3f, 0}, &o1, &o2, &h1, &h2);
    // 候选 0：C = (100,0,0)，d = (0,0.3,0)，Δp = (0.5/0.3 - 1)·d = (0,0.2,0)
    CHECK(near3(o1, V3{100, 0.5f, 0}, 1e-5f));
    CHECK_V3_BITS(o2, 200.0f, 0.3f, PZ);  // t = 0：远端 acc1 = 0·Δp
    CHECK_BITS(h1, 1.0f);
    CHECK_BITS(h2, 1.0f);
    // 候选 1 严格更近：t = 1，推斥全部落在远端
    run(V3{0, 0, 0}, V3{1000, 0, 0}, V3{100, 0.4f, 0}, V3{200, 0.3f, 0}, &o1, &o2, &h1, &h2);
    CHECK_V3_BITS(o1, 100.0f, 0.4f, PZ);
    CHECK(near3(o2, V3{200, 0.5f, 0}, 1e-5f));
    // 候选 3 严格更近（B 到段的距离小于 S0 到胶囊的距离）：t3 = 0.4
    run(V3{0, 0, 0}, V3{10, 0, 0}, V3{9.8f, 0.3f, 0}, V3{10.3f, 0.29995f, 0}, &o1, &o2, &h1, &h2);
    {
        // 参数 t3 = 0.2/0.5 = 0.4；Q ≈ (10, 0.29998)，C = B，Δp.y ≈ 0.5 - 0.29998
        double dpy = 0.5 - 0.29998;
        CHECK(near(o1.y, static_cast<float>(0.3 + 0.6 * dpy), 2e-4f));
        CHECK(near(o2.y, static_cast<float>(0.29995 + 0.4 * dpy), 2e-4f));
        CHECK_BITS(h1, 1.0f);
        CHECK_BITS(h2, 1.0f);
    }
    // 候选 2 严格更近（A 到段的距离最小）：t2 = 5/5.2
    run(V3{0, 0, 0}, V3{2, 0, 0}, V3{-5, 0.3f, 0}, V3{0.2f, 0.3004f, 0}, &o1, &o2, &h1, &h2);
    {
        double ty = 0.3 + 5.0 * (0.0004 / 5.2);  // Q.y（Q.x ≈ 0）
        double dpy = 0.5 - ty;
        double t2 = 5.0 / 5.2;
        CHECK(near(o1.y, static_cast<float>(0.3 + (1.0 - t2) * dpy), 1e-3f));
        CHECK(near(o2.y, static_cast<float>(0.3004 + t2 * dpy), 1e-3f));
        CHECK(finite3(o1) && finite3(o2));
    }
}

TEST(c5_7_long_near_parallel_segment) {
    // 长度 1e3 量级、夹角约 5e-5 弧度：叉积平方 > 1e-6，但单位点积平方在单精度舍入为 1.0f，
    // 转入固定序四端点回退，结果有限
    const V3 S0{0, 0.5f, 0}, S1{1000, 0.55f, 0};
    {
        V3 a = miyura::sub(S1, S0), b = V3{1000, 0, 0};
        V3 c = V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
        CHECK(miyura::len2(c) > miyura::k::EPS_GEOM);
        V3 ah = miyura::mul(1.0f / miyura::sqrt_f32(miyura::len2(a)), a);
        V3 bh = miyura::mul(1.0f / miyura::sqrt_f32(miyura::len2(b)), b);
        float d = miyura::dot(ah, bh);
        CHECK_BITS(1.0f - (d * d), PZ);
    }
    Harness h;
    single_model(h, 3, 1, 0.5f);
    h.m.prim[0].push_back(sc(2, 7, 8, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, 0, 0, 0);
    bone(h, 8, 1000, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 1, S0);
    put(x, 0, 2, S1);
    miyura::segment_collide_chain(x, 0);
    CHECK(finite3(get(x, 0, 1)) && finite3(get(x, 0, 2)));
    // 候选 0 与 2 平局 q = 0.25（取候选 0，t = 0）：Δp = (0,0.5,0) 全部落在近端
    CHECK(near3(get(x, 0, 1), V3{0, 1.0f, 0}, 1e-5f));
    CHECK_V3_BITS(get(x, 0, 2), 1000.0f, 0.55f, PZ);
    CHECK_BITS(hits(x, 0, 1), 1.0f);
    CHECK_BITS(hits(x, 0, 2), 1.0f);
}

TEST(m3_degenerate_inputs) {
    // 胶囊 q_b <= eps 转调球体；段 q_a <= eps 时 t = 1 并以点 S1 求值
    {
        Harness h;  // 退化胶囊在缓存阶段已降级为球体；用端点距 0.02 但仍验证与球体结果一致
        single_model(h, 3, 2, 0.5f);
        h.m.prim[0].push_back(sc(2, 7, 8, 0.5f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        bone(h, 7, 0, 0, 0);
        bone(h, 8, 0, 0, 0);  // 重合 -> 缓存降级为球体
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        CHECK_EQ(x.S.cache_type[0], 1u);
        zero_hits(x);
        put(x, 0, 0, V3{-3, 0.5f, 0});
        put(x, 0, 1, V3{3, 0.5f, 0});
        put(x, 0, 2, V3{3, 50, 0});
        miyura::segment_collide_chain(x, 0);
        CHECK_V3_BITS(get(x, 0, 1), 3.0f, 1.0f, PZ);
    }
    // 零长度段（q_a <= eps）：球、胶囊、椭球分别与点测试逐位一致
    for (uint32_t type : {1u, 2u, 4u}) {
        Harness h;
        single_model(h, 2, 2, 0.5f);
        h.m.prim[0].push_back(sc(type, 7, type == 1 ? NONE : 8, 0.5f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        bone(h, 7, 0, 0, -5);
        if (type != 1) bone(h, 8, 0, 0, 5);
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        zero_hits(x);
        const V3 p{0.0f, 0.5f, 0.0f};
        put(x, 0, 0, p);
        put(x, 0, 1, p);
        miyura::segment_collide_chain(x, 0);
        V3 dp{};
        bool hit = false;
        if (type == 1) hit = miyura::point_sphere(p, V3{0, 0, -5}, 1.0f, &dp);
        if (type == 2) hit = miyura::point_capsule(p, V3{0, 0, -5}, V3{0, 0, 5}, 1.0f, &dp);
        if (type == 4) hit = miyura::point_ellipsoid(p, V3{0, 0, -5}, V3{0, 0, 5}, 1.0f, &dp);
        V3 expect = hit ? miyura::add(p, dp) : p;
        V3 got = get(x, 0, 1);
        CHECK_V3_BITS(got, expect.x, expect.y, expect.z);
        CHECK_V3_BITS(get(x, 0, 0), p.x, p.y, p.z);
        CHECK_BITS(hits(x, 0, 1), hit ? 1.0f : PZ);
    }
}

// ------------------------------------------------------------------ 椭球
TEST(m3_ellipsoid_segment) {
    // 半长轴 5（x）、半短轴 4：A=(-3,0,0)、B=(3,0,0)，R = r_seg + r_c = 4
    Harness h;
    single_model(h, 2, 2, 0.5f);
    h.m.prim[0].push_back(sc(4, 7, 8, 3.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, -3, 0, 0);
    bone(h, 8, 3, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    const V3 S0{1, 10, 1}, S1{1, -1, 1};
    put(x, 0, 0, S0);
    put(x, 0, 1, S1);
    miyura::segment_collide_chain(x, 0);
    CHECK_V3_BITS(get(x, 0, 0), 1.0f, 10.0f, 1.0f);  // 固定根
    CHECK_BITS(hits(x, 0, 1), 1.0f);
    CHECK(finite3(get(x, 0, 1)));
    // 参数 t = 110/121，Q ≈ (1,0,1)；推出后 Q + Δp 位于椭球面上（Δp = p1 的位移，lock 全额）
    double t = 110.0 / 121.0;
    V3 dp = miyura::sub(get(x, 0, 1), S1);
    double qx = 1.0, qy = 10.0 - t * 11.0, qz = 1.0;
    double nx = qx + dp.x, ny = qy + dp.y, nz = qz + dp.z;
    double surf = (nx * nx) / 25.0 + (ny * ny + nz * nz) / 16.0;
    CHECK(std::fabs(surf - 1.0) < 1e-3);
    // 椭球外：无命中
    put(x, 0, 0, V3{20, 10, 0});
    put(x, 0, 1, V3{20, -1, 0});
    zero_hits(x);
    miyura::segment_collide_chain(x, 0);
    CHECK_V3_BITS(get(x, 0, 1), 20.0f, -1.0f, PZ);
    CHECK_BITS(hits(x, 0, 1), PZ);
}

// ------------------------------------------------------------------ 平面 / 包围盒跳过
TEST(m3_plane_and_box_skipped) {
    Harness h;
    single_model(h, 3, 2, 0.5f);
    h.m.sec[0].push_back(sc(3, 7, NONE, 0.0f, {0, 0, 0}, {0, 1, 0}));
    h.m.prim[0].push_back(sc(3, 7, NONE, 0.0f, {0, 0, 0}, {0, 1, 0}));
    h.m.prim[0].push_back(sc(5, 7, NONE, 0.1f, {-10, -10, -10}, {10, 10, 10}));
    h.f = make_frame(h.m, 1, 1.0f);
    h.f.ctl[0].enable_secondary_env = 1;
    bone(h, 7, 0, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    CHECK_EQ(x.S.cache_valid[0], 2u);
    CHECK_EQ(x.S.cache_valid[1], 1u);
    zero_hits(x);
    // 节点位于平面下方、盒内：点碰撞会命中，线段碰撞必须零命中
    put(x, 0, 0, V3{0, -1, 0});
    put(x, 0, 1, V3{1, -2, 0});
    put(x, 0, 2, V3{2, -3, 0});
    miyura::segment_collide_chain(x, 0);
    CHECK_V3_BITS(get(x, 0, 0), 0.0f, -1.0f, PZ);
    CHECK_V3_BITS(get(x, 0, 1), 1.0f, -2.0f, PZ);
    CHECK_V3_BITS(get(x, 0, 2), 2.0f, -3.0f, PZ);
    for (uint32_t i = 0; i < 3; ++i) CHECK_BITS(hits(x, 0, i), PZ);
}

// ------------------------------------------------------------------ 调度
TEST(m3_mode1_starts_from_node2) {
    for (uint8_t mode : {uint8_t(1), uint8_t(2)}) {
        Harness h;
        single_model(h, 3, mode, 0.5f);
        h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        bone(h, 7, 0, 0, 0);
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        zero_hits(x);
        put(x, 0, 0, V3{-3, 0.5f, 0});
        put(x, 0, 1, V3{3, 0.5f, 0});
        put(x, 0, 2, V3{3, 50, 0});
        miyura::segment_collide_chain(x, 0);
        if (mode == 2) {
            CHECK_V3_BITS(get(x, 0, 1), 3.0f, 1.0f, PZ);
            CHECK_BITS(hits(x, 0, 1), 1.0f);
        } else {
            // 模式 1 跳过骨段 (0,1)；骨段 (1,2) 远离球体
            CHECK_V3_BITS(get(x, 0, 1), 3.0f, 0.5f, PZ);
            CHECK_BITS(hits(x, 0, 1), PZ);
        }
    }
}

TEST(m3_gating_not_executed) {
    // dt_eff = 0、collision_mode = 0、skip_static_collision = 1 时不执行
    for (int k = 0; k < 3; ++k) {
        Harness h;
        single_model(h, 3, k == 1 ? 0 : 2, 0.5f);
        h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        if (k == 2) h.f.ctl[0].skip_static_collision = 1;
        bone(h, 7, 0, 0, 0);
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        refresh_all(x);
        zero_hits(x);
        if (k == 0) x.dt_eff = 0.0f;
        put(x, 0, 0, V3{-3, 0.5f, 0});
        put(x, 0, 1, V3{3, 0.5f, 0});
        put(x, 0, 2, V3{3, 50, 0});
        miyura::segment_collide_chain(x, 0);
        CHECK_V3_BITS(get(x, 0, 1), 3.0f, 0.5f, PZ);
        CHECK_BITS(hits(x, 0, 1), PZ);
    }
}

// ------------------------------------------------------------------ 同伴骨段
TEST(m3_companion_segments_write_back_to_referenced_chain) {
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    h.m.add_chain(3, 0.1f);
    for (uint32_t c = 0; c < 2; ++c) {
        h.m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        for (auto& n : h.m.nodes[c]) n.collision_radius = 0.5f;
    }
    h.m.chains[0].collision_mode = 1;  // 从节点 2 开始，只处理节点 2
    h.m.chains[1].collision_mode = 0;
    // 链 0 节点 2 的同伴引用 (1,1)、(1,2)，声明顺序
    h.m.comps[0][1].push_back(MiyuraCompanionRef{1, 1});
    h.m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));  // 只有链 0 的主缓存有球体
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, 0, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 0, V3{0, 100, 0});
    put(x, 0, 1, V3{0, 200, 0});
    put(x, 0, 2, V3{0, 300, 0});
    const V3 q0{-3, 0.5f, 0}, q1{3, 0.5f, 0}, q2{-3, 0.25f, 0};
    put(x, 1, 0, q0);
    put(x, 1, 1, q1);
    put(x, 1, 2, q2);
    miyura::segment_collide_chain(x, 0);
    // 同伴 (1,1)：骨段 (q0,q1)，lock_start（j == 1）：q0 不动，q1 += (0,0.5,0)，q1 计数 1
    // 同伴 (1,2)：骨段 (q1',q2)，非锁定，按 t 加权
    CHECK_V3_BITS(get(x, 1, 0), -3.0f, 0.5f, PZ);
    CHECK_BITS(hits(x, 1, 0), PZ);
    {
        // 以双精度复算第二步：S0 = (3,1,0)，S1 = (-3,0.25,0)，球心 0，R = 1
        double s0x = 3, s0y = 1, ax = -6, ay = -0.75;
        double t = ((0 - s0x) * ax + (0 - s0y) * ay) / (ax * ax + ay * ay);
        double qx = s0x + t * ax, qy = s0y + t * ay;
        double q = qx * qx + qy * qy;
        double sc_ = 1.0 / std::sqrt(q) - 1.0;
        double dpx = sc_ * qx, dpy = sc_ * qy;
        V3 g1 = get(x, 1, 1), g2 = get(x, 1, 2);
        CHECK(near(g1.x, static_cast<float>(s0x + (1 - t) * dpx), 1e-4f));
        CHECK(near(g1.y, static_cast<float>(s0y + (1 - t) * dpy), 1e-4f));
        CHECK(near(g2.x, static_cast<float>(-3 + t * dpx), 1e-4f));
        CHECK(near(g2.y, static_cast<float>(0.25 + t * dpy), 1e-4f));
    }
    CHECK_BITS(hits(x, 1, 1), 2.0f);  // 第一步远端 + 第二步近端
    CHECK_BITS(hits(x, 1, 2), 1.0f);
    // 链 0 自身节点与计数不变（自身骨段远离球体）
    CHECK_V3_BITS(get(x, 0, 1), 0.0f, 200.0f, PZ);
    CHECK_V3_BITS(get(x, 0, 2), 0.0f, 300.0f, PZ);
    for (uint32_t i = 0; i < 3; ++i) CHECK_BITS(hits(x, 0, i), PZ);
    // 链 1 碰撞模式为 0：自身遍历不执行，也没有碰撞体（同伴写回不依赖链 1 自身环境）
    V3 before = get(x, 1, 1);
    miyura::segment_collide_chain(x, 1);
    CHECK_V3_BITS(get(x, 1, 1), before.x, before.y, before.z);
}

TEST(m3_companion_uses_current_chain_layers) {
    // 碰撞体放在被引用链 1 的主缓存而链 0 的主缓存为空：链 0 的同伴遍历不推动链 1
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    h.m.add_chain(3, 0.1f);
    for (uint32_t c = 0; c < 2; ++c) {
        h.m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        for (auto& n : h.m.nodes[c]) n.collision_radius = 0.5f;
    }
    h.m.chains[0].collision_mode = 1;
    h.m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
    h.m.prim[1].push_back(sc(1, 7, NONE, 0.5f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    bone(h, 7, 0, 0, 0);
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    refresh_all(x);
    zero_hits(x);
    put(x, 0, 1, V3{0, 200, 0});
    put(x, 0, 2, V3{0, 300, 0});
    put(x, 1, 1, V3{-3, 0.5f, 0});
    put(x, 1, 2, V3{3, 0.5f, 0});
    miyura::segment_collide_chain(x, 0);
    CHECK_V3_BITS(get(x, 1, 1), -3.0f, 0.5f, PZ);
    CHECK_V3_BITS(get(x, 1, 2), 3.0f, 0.5f, PZ);
    CHECK_BITS(hits(x, 1, 1), PZ);
    CHECK_BITS(hits(x, 1, 2), PZ);
}

TFW_MAIN()
