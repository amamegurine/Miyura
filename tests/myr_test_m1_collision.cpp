// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M1 碰撞部分：五形状点碰撞（点碰撞部分）、静态缓存刷新、动态附加点碰撞（带摩擦）、
// 经公开 C ABI 的集成测试。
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

#define CHECK_V3_BITS(v, X, Y, Z) \
    do {                          \
        CHECK_BITS((v).x, (X));   \
        CHECK_BITS((v).y, (Y));   \
        CHECK_BITS((v).z, (Z));   \
    } while (0)

}  // namespace

// ------------------------------------------------------------------ 形状函数（点碰撞部分）
TEST(c3_1_sphere) {
    V3 dp{};
    // 命中：d = (1,0,0)，q = 1 < R² = 4，Δp = (2/1 - 1)·d = (1,0,0)
    CHECK(miyura::point_sphere(V3{1, 0, 0}, V3{0, 0, 0}, 2.0f, &dp));
    CHECK_V3_BITS(dp, 1.0f, PZ, PZ);
    // 未命中：q = 9 >= 4
    CHECK(!miyura::point_sphere(V3{3, 0, 0}, V3{0, 0, 0}, 2.0f, &dp));
    // 边界：q == R² 不命中（严格小于）
    CHECK(!miyura::point_sphere(V3{2, 0, 0}, V3{0, 0, 0}, 2.0f, &dp));
    // 重合点 q <= eps：无命中
    CHECK(!miyura::point_sphere(V3{0, 0, 0}, V3{0, 0, 0}, 2.0f, &dp));
    // 任意内点：推出后距离 ≈ R
    V3 p{0.3f, -0.4f, 0.5f}, A{0.1f, 0.2f, -0.1f};
    CHECK(miyura::point_sphere(p, A, 1.5f, &dp));
    V3 np = miyura::add(p, dp);
    CHECK(near(std::sqrt(miyura::len2(miyura::sub(np, A))), 1.5f, 1e-5f));
}

TEST(c3_1_capsule) {
    V3 dp{};
    const V3 A{0, 0, 0}, B{0, 4, 0};
    // 中段：d=(1,2,0)，t=8，λ=0.5，r=(1,0,0)，q=|5-4|=1，Δp=(1,0,0)
    CHECK(miyura::point_capsule(V3{1, 2, 0}, A, B, 2.0f, &dp));
    CHECK_V3_BITS(dp, 1.0f, PZ, PZ);
    // 端点 A 侧（t<0）退化为球体 A
    CHECK(miyura::point_capsule(V3{0, -1, 0}, A, B, 2.0f, &dp));
    CHECK_V3_BITS(dp, PZ, -1.0f, PZ);
    // 端点 B 侧（t>q_u）退化为球体 B
    CHECK(miyura::point_capsule(V3{0, 5, 0}, A, B, 2.0f, &dp));
    CHECK_V3_BITS(dp, PZ, 1.0f, PZ);
    // 未命中：中段侧向 3 >= R
    CHECK(!miyura::point_capsule(V3{3, 2, 0}, A, B, 2.0f, &dp));
    // 端点外未命中
    CHECK(!miyura::point_capsule(V3{0, 7, 0}, A, B, 2.0f, &dp));
    // q_u <= eps：退化为球体 A
    CHECK(miyura::point_capsule(V3{1, 0, 0}, A, A, 2.0f, &dp));
    CHECK_V3_BITS(dp, 1.0f, PZ, PZ);
    // 轴上点（q = 0）不命中
    CHECK(!miyura::point_capsule(V3{0, 2, 0}, A, B, 2.0f, &dp));
}

TEST(c3_1_plane) {
    V3 dp{};
    const V3 A{0, 1, 0}, n{0, 1, 0};
    // h = (1.25 - 1) - 0.5 = -0.25，Δp = -(n·h) = (+0, 0.25, +0)
    CHECK(miyura::point_plane(V3{0, 1.25f, 0}, A, n, 0.5f, &dp));
    CHECK_V3_BITS(dp, PZ, 0.25f, PZ);
    CHECK(!miyura::point_plane(V3{0, 2.0f, 0}, A, n, 0.5f, &dp));
    // h == 0 不命中
    CHECK(!miyura::point_plane(V3{0, 1.5f, 0}, A, n, 0.5f, &dp));
    // 平面下方（深穿透）：推到平面 + R
    CHECK(miyura::point_plane(V3{3, -2.0f, 1}, A, n, 0.5f, &dp));
    CHECK(near(-2.0f + dp.y, 1.5f, 1e-6f));
}

TEST(c3_1_ellipsoid) {
    V3 dp{};
    const V3 A{-3, 0, 0}, B{3, 0, 0};
    const float R = 4.0f;  // c = 3，a² = 25，半长轴 5，短半轴 4
    auto surf = [](V3 p) { return (p.x * p.x) / 25.0f + (p.y * p.y + p.z * p.z) / 16.0f; };
    // 长轴端：p=(4,0,0) → 推到 (5,0,0)
    CHECK(miyura::point_ellipsoid(V3{4, 0, 0}, A, B, R, &dp));
    CHECK(near(dp.x, 1.0f, 1e-5f));
    CHECK_BITS(dp.y, PZ);
    CHECK_BITS(dp.z, PZ);
    // 短轴方向：p=(0,1,0) → 推到 (0,4,0)
    CHECK(miyura::point_ellipsoid(V3{0, 1, 0}, A, B, R, &dp));
    CHECK(near3(miyura::add(V3{0, 1, 0}, dp), V3{0, 4, 0}, 1e-5f));
    // 任意内点：推出后位于椭球面附近
    const V3 pts[] = {{1, 1, 1}, {-2, 0.5f, -1}, {2.5f, -1, 2}, {0.2f, 3, 0.1f}};
    for (const V3& p : pts) {
        CHECK(surf(p) < 1.0f);
        CHECK(miyura::point_ellipsoid(p, A, B, R, &dp));
        V3 np = miyura::add(p, dp);
        CHECK(near(surf(np), 1.0f, 1e-4f));
        CHECK(surf(np) > surf(p));
    }
    // 未命中：椭球外
    CHECK(!miyura::point_ellipsoid(V3{10, 0, 0}, A, B, R, &dp));
    CHECK(!miyura::point_ellipsoid(V3{0, 5, 0}, A, B, R, &dp));
    // 两焦点连线上（梯度和为 0）：无命中
    CHECK(!miyura::point_ellipsoid(V3{2, 0, 0}, A, B, R, &dp));
    // L <= eps：退化为球体 A
    CHECK(miyura::point_ellipsoid(V3{-2, 0, 0}, A, A, 2.0f, &dp));
    CHECK_V3_BITS(dp, 1.0f, PZ, PZ);
    // R <= eps：无命中
    CHECK(!miyura::point_ellipsoid(V3{0, 0.5f, 0}, A, B, 0.0f, &dp));
    // 点与焦点重合：无命中
    CHECK(!miyura::point_ellipsoid(A, A, B, R, &dp));
}

TEST(c3_1_aabb_outside_inside) {
    V3 dp{};
    const V3 lo{-1, -1, -1}, hi{1, 1, 1};
    // 盒外：e=(0.25,0,0)，s=0.25，pmag=0.25，s_inv=4，Δq.x=(0.25·4)·0.25
    CHECK(miyura::point_aabb(V3{1.25f, 0, 0}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, 0.25f, PZ, PZ);
    // 盒外（负侧）：e.x = -0.25
    CHECK(miyura::point_aabb(V3{-1.25f, 0, 0}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, -0.25f, PZ, PZ);
    // 盒外未命中：s >= R
    CHECK(!miyura::point_aabb(V3{2.0f, 0, 0}, lo, hi, 0.5f, &dp));
    // 盒外棱外：两轴外，方向沿棱向量；推出后距离盒 ≈ R
    {
        V3 p{1.3f, 1.4f, 0};
        CHECK(miyura::point_aabb(p, lo, hi, 1.0f, &dp));
        V3 np = miyura::add(p, dp);
        float ex = np.x - 1.0f, ey = np.y - 1.0f;
        CHECK(near(std::sqrt(ex * ex + ey * ey), 1.0f, 1e-5f));
        CHECK_BITS(dp.z, PZ);
    }
    // 盒内六面平局决胜：p=(0,0,0) 六面等距，取 -X（严格小于才替换，先到者胜）
    CHECK(miyura::point_aabb(V3{0, 0, 0}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, -1.5f, PZ, PZ);
    // +X 面最近
    CHECK(miyura::point_aabb(V3{0.5f, 0, 0}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, 1.0f, PZ, PZ);
    // +Y 与 +Z 平局 → +Y
    CHECK(miyura::point_aabb(V3{0, 0.5f, 0.5f}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, PZ, 1.0f, PZ);
    // -Y 最近
    CHECK(miyura::point_aabb(V3{0, -0.5f, 0}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, PZ, -1.0f, PZ);
    // -Z 与 +Z 平局 → -Z（盒 x、y 很宽）
    CHECK(miyura::point_aabb(V3{0, 0, 0}, V3{-10, -10, -1}, V3{10, 10, 1}, 0.5f, &dp));
    CHECK_V3_BITS(dp, PZ, PZ, -1.5f);
    // +Z 最近
    CHECK(miyura::point_aabb(V3{0, 0, 0.5f}, lo, hi, 0.5f, &dp));
    CHECK_V3_BITS(dp, PZ, PZ, 1.0f);
    // 盒内 p_out <= 0 不命中：R = 0 且点在面上
    CHECK(!miyura::point_aabb(V3{1, 0, 0}, lo, hi, 0.0f, &dp));
}

TEST(c3_1_obb_static_rotated) {
    // M_A：局部 X -> 世界 +Y，局部 Y -> 世界 -X（绕 Z 转 90 度，精确），平移 (1,0,0)
    M4 M = miyura::m4_identity();
    M.m[0] = 0.0f; M.m[1] = -1.0f; M.m[4] = 1.0f; M.m[5] = 0.0f;
    M.m[3] = 1.0f;
    const V3 lo{-1, -1, -1}, hi{1, 1, 1};
    V3 dp{};
    // 世界 (1,1.25,0) 对应局部 (1.25,0,0)：盒外 e=0.25 -> Δq=(0.25,0,0) -> Δp=(0,0.25,0)
    V3 p{1.0f, 1.25f, 0.0f};
    CHECK(miyura::point_obb(p, M, lo, hi, 0.5f, &dp));
    CHECK(near3(dp, V3{0, 0.25f, 0}, 1e-6f));
    V3 np = miyura::add(p, dp);
    V3 q = miyura::inverse_point(M, np);
    CHECK(near(q.x, 1.5f, 1e-6f));  // 盒面 + R
    // 未命中
    CHECK(!miyura::point_obb(V3{1.0f, 2.0f, 0.0f}, M, lo, hi, 0.5f, &dp));
    // 盒内：局部 (0.75,0,0) 离 +X 面最近 -> Δq=(+0.75,0,0) -> 世界 +Y 向
    CHECK(miyura::point_obb(V3{1.0f, 0.75f, 0.0f}, M, lo, hi, 0.5f, &dp));
    CHECK(near3(dp, V3{0, 0.75f, 0}, 1e-6f));
}

TEST(c5_8_box_micro_outside) {
    const V3 lo{0, 0, 0}, hi{1, 1, 1};
    V3 dq{};
    // 两轴重合（在盒内区间），第三轴外距 1e-20f（s^2 为非规格化数，s >= tau_min，走盒外分支）
    CHECK(miyura::point_box_local(V3{0.5f, 0.5f, -1e-20f}, lo, hi, 0.5f, &dq));
    CHECK_BITS(dq.x, PZ);
    CHECK_BITS(dq.y, PZ);
    CHECK(std::isfinite(dq.z));
    CHECK(near(dq.z, -0.5f, 1e-4f));  // s 由非规格化数开方，精度有限
    // 外距 1e-35f（s^2 下溢为 0，s < tau_min，退化到盒内最浅面）：-Z 面
    CHECK(miyura::point_box_local(V3{0.5f, 0.5f, -1e-35f}, lo, hi, 0.5f, &dq));
    CHECK_BITS(dq.x, PZ);
    CHECK_BITS(dq.y, PZ);
    CHECK(std::isfinite(dq.z));
    CHECK(near(dq.z, -0.5f, 1e-6f));
    // 动态 AABB 路径同
    CHECK(miyura::point_aabb(V3{0.5f, 0.5f, -1e-20f}, lo, hi, 0.5f, &dq));
    CHECK_BITS(dq.x, PZ);
    CHECK_BITS(dq.y, PZ);
    CHECK(finite3(dq));
    CHECK(miyura::point_aabb(V3{0.5f, 0.5f, -1e-35f}, lo, hi, 0.5f, &dq));
    CHECK_BITS(dq.x, PZ);
    CHECK_BITS(dq.y, PZ);
    CHECK(finite3(dq));
}

// ------------------------------------------------------------------ 缓存刷新、点碰撞（直接测内核函数）
namespace {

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
const uint32_t NONE = MIYURA_BONE_ID_NONE;

}  // namespace

TEST(m1_cache_refresh_layout_and_degrade) {
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    // 主碰撞体：0 球 1 胶囊 2 胶囊(端点距 0.005 -> 降级) 3 平面 4 椭球 5 OBB；二级 6 球
    auto& P = h.m.prim[0];
    P.push_back(sc(1, 7, NONE, 0.05f, {0, 0, 0}, {0, 0, 0}));
    P.push_back(sc(2, 7, 8, 0.03f, {0, 0, 0}, {0, 0, 0}));
    P.push_back(sc(2, 9, 10, 0.04f, {0, 0, 0}, {0, 0, 0}));
    P.push_back(sc(3, 7, NONE, 0.0f, {0, 1, 0}, {0, 1, 0}));
    P.push_back(sc(4, 7, 8, 0.02f, {0, 0, 0}, {0, 0, 0}));
    P.push_back(sc(5, 7, NONE, 0.01f, {-1, -2, -3}, {1, 2, 3}));
    h.m.sec[0].push_back(sc(1, 11, NONE, 0.07f, {0, 0, 0}, {0, 0, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    h.f.ctl[0].enable_secondary_env = 0;
    h.f.bones.push_back(MiyuraBoneTransform{7, mat_translate(1, 2, 3)});
    h.f.bones.push_back(MiyuraBoneTransform{8, mat_translate(1, 2.5f, 3)});
    h.f.bones.push_back(MiyuraBoneTransform{9, mat_translate(0, 0, 0)});
    h.f.bones.push_back(MiyuraBoneTransform{10, mat_translate(0.005f, 0, 0)});
    h.f.bones.push_back(MiyuraBoneTransform{11, mat_translate(5, 5, 5)});
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    auto E = [&](uint32_t j) { return x.S.cache + j * miyura::CACHE_FLOATS; };
    // 先把二级条目填入哨兵，确认 enable_secondary_env == 0 时不被改写
    for (uint32_t i = 0; i < miyura::CACHE_FLOATS; ++i) E(6)[i] = 7.0f;
    miyura::refresh_collision_cache(x, 0);
    CHECK_EQ(x.S.cache_valid[0], 6u);
    CHECK_EQ(x.S.cache_valid[1], 0u);
    for (uint32_t i = 0; i < miyura::CACHE_FLOATS; ++i) CHECK_BITS(E(6)[i], 7.0f);
    // 球
    CHECK_EQ(x.S.cache_type[0], 1u);
    CHECK_BITS(E(0)[0], 1.0f); CHECK_BITS(E(0)[1], 2.0f); CHECK_BITS(E(0)[2], 3.0f);
    CHECK_BITS(E(0)[6], 0.05f);
    for (int i = 3; i < 6; ++i) CHECK_BITS(E(0)[i], PZ);
    for (int i = 7; i < 24; ++i) CHECK_BITS(E(0)[i], PZ);
    // 胶囊
    CHECK_EQ(x.S.cache_type[1], 2u);
    CHECK_BITS(E(1)[1], 2.0f); CHECK_BITS(E(1)[4], 2.5f); CHECK_BITS(E(1)[6], 0.03f);
    // 降级胶囊：类型写 1，B 槽写 +0
    CHECK_EQ(x.S.cache_type[2], 1u);
    CHECK_BITS(E(2)[0], PZ); CHECK_BITS(E(2)[6], 0.04f);
    for (int i = 3; i < 6; ++i) CHECK_BITS(E(2)[i], PZ);
    // 平面：A、世界法向
    CHECK_EQ(x.S.cache_type[3], 3u);
    CHECK_BITS(E(3)[1], 3.0f);
    CHECK_BITS(E(3)[4], 1.0f);
    // 椭球
    CHECK_EQ(x.S.cache_type[4], 4u);
    CHECK_BITS(E(4)[4], 2.5f);
    // OBB：[0..15] 为 M_A，[16..18]=a，[19..21]=b，[22]=r
    CHECK_EQ(x.S.cache_type[5], 5u);
    CHECK_BITS(E(5)[3], 1.0f); CHECK_BITS(E(5)[7], 2.0f); CHECK_BITS(E(5)[11], 3.0f); CHECK_BITS(E(5)[15], 1.0f);
    CHECK_BITS(E(5)[16], -1.0f); CHECK_BITS(E(5)[17], -2.0f); CHECK_BITS(E(5)[18], -3.0f);
    CHECK_BITS(E(5)[19], 1.0f); CHECK_BITS(E(5)[20], 2.0f); CHECK_BITS(E(5)[21], 3.0f);
    CHECK_BITS(E(5)[22], 0.01f);
    CHECK_BITS(E(5)[23], PZ);
    // 启用二级环境后刷新二级条目
    h.f.ctl[0].enable_secondary_env = 1;
    miyura::Ctx x2 = h.ctx();
    miyura::refresh_collision_cache(x2, 0);
    CHECK_EQ(x2.S.cache_valid[1], 1u);
    CHECK_BITS(E(6)[0], 5.0f);
    CHECK_BITS(E(6)[6], 0.07f);
    CHECK_BITS(E(6)[7], PZ);
}

TEST(s5_23_3_degrade_threshold) {
    // 端点世界距离 0.0099 -> 降级；0.0101 -> 保持原类型
    for (int k = 0; k < 2; ++k) {
        Harness h;
        h.m = hanging_chain(3, 0.1f);
        h.m.prim[0].push_back(sc(2, 7, 8, 0.03f, {0, 0, 0}, {0, 0, 0}));
        h.m.prim[0].push_back(sc(4, 7, 8, 0.03f, {0, 0, 0}, {0, 0, 0}));
        h.f = make_frame(h.m, 1, 1.0f);
        h.f.bones.push_back(MiyuraBoneTransform{7, mat_translate(0, 0, 0)});
        h.f.bones.push_back(MiyuraBoneTransform{8, mat_translate(k == 0 ? 0.0099f : 0.0101f, 0, 0)});
        CHECK(h.build());
        miyura::Ctx x = h.ctx();
        miyura::refresh_collision_cache(x, 0);
        CHECK_EQ(x.S.cache_type[0], k == 0 ? 1u : 2u);
        CHECK_EQ(x.S.cache_type[1], k == 0 ? 1u : 4u);
    }
}

TEST(m1_point_collide_cache_layers) {
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    h.m.prim[0].push_back(sc(1, 7, NONE, 0.05f, {0, 0, 0}, {0, 0, 0}));
    h.m.sec[0].push_back(sc(3, 8, NONE, 0.0f, {0, 0, 0}, {0, 1, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    h.f.ctl[0].enable_secondary_env = 1;
    h.f.bones.push_back(MiyuraBoneTransform{7, mat_translate(0, -0.1f, 0)});
    h.f.bones.push_back(MiyuraBoneTransform{8, mat_translate(0, -1.0f, 0)});  // 平面 y = -1，法向 +Y
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    miyura::refresh_collision_cache(x, 0);
    CHECK_EQ(x.S.cache_valid[0], 1u);
    CHECK_EQ(x.S.cache_valid[1], 1u);
    const uint32_t ix = x.idx(0, 1);
    // 层 0：球 R = 0.02 + 0.05 = 0.07，节点在 (0.03,-0.1,0) -> 推到距球心 0.07
    x.S.p[ix] = V3{0.03f, -0.1f, 0.0f};
    x.S.hit_count[ix] = 2.0f;
    miyura::point_collide_cache(x, 0, 0, 0, 1, 0.02f);
    CHECK(near(x.S.p[ix].x, 0.07f, 1e-6f));
    CHECK_BITS(x.S.hit_count[ix], 3.0f);
    // 无命中：加 0.0f，位置不变
    V3 before = x.S.p[ix];
    miyura::point_collide_cache(x, 0, 0, 0, 1, 0.02f);
    CHECK_V3_BITS(x.S.p[ix], before.x, before.y, before.z);
    CHECK_BITS(x.S.hit_count[ix], 3.0f);
    // 层 1：平面 y = -1，节点在 y = -1.01：h = (-1.01+1) - 0.02 < 0 -> 推到 y = -0.98
    x.S.p[ix] = V3{0, -1.01f, 0};
    miyura::point_collide_cache(x, 0, 1, 0, 1, 0.02f);
    CHECK(near(x.S.p[ix].y, -0.98f, 1e-6f));
    CHECK_BITS(x.S.hit_count[ix], 4.0f);
}

TEST(m1_point_collide_cache_multi_hit_and_obb) {
    // 同一节点连续命中两个碰撞体（后者看到前者推出后的位置），命中数加 2；含静态旋转 OBB
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    h.m.prim[0].push_back(sc(5, 7, NONE, 0.0f, {-1, -1, -1}, {1, 1, 1}));
    h.m.prim[0].push_back(sc(3, 8, NONE, 0.0f, {0, 0, 0}, {0, 1, 0}));
    h.f = make_frame(h.m, 1, 1.0f);
    MiyuraMat4x4 rot = mat_identity();  // 局部 X -> 世界 +Y，局部 Y -> 世界 -X，平移 (1,0,0)
    rot.m[0] = 0.0f; rot.m[1] = -1.0f; rot.m[4] = 1.0f; rot.m[5] = 0.0f; rot.m[3] = 1.0f;
    h.f.bones.push_back(MiyuraBoneTransform{7, rot});
    h.f.bones.push_back(MiyuraBoneTransform{8, mat_translate(0, 1.6f, 0)});  // 平面 y = 1.6
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    miyura::refresh_collision_cache(x, 0);
    const uint32_t ix = x.idx(0, 1);
    // 世界 (1,1.25,0) 对应局部 (1.25,0,0)，R = 0.5：OBB 推到 y = 1.5；平面 y=1.6、R = 0.5 再推到 y = 2.1
    x.S.p[ix] = V3{1.0f, 1.25f, 0.0f};
    x.S.hit_count[ix] = 0.0f;
    miyura::point_collide_cache(x, 0, 0, 0, 1, 0.5f);
    CHECK_BITS(x.S.hit_count[ix], 2.0f);
    CHECK(near(x.S.p[ix].y, 2.1f, 1e-5f));
    CHECK(near(x.S.p[ix].x, 1.0f, 1e-6f));
}

TEST(m1_point_collide_dynamic_friction) {
    Harness h;
    h.m = hanging_chain(3, 0.1f);
    h.f = make_frame(h.m, 1, 1.0f);
    // 三个动态碰撞体：球（命中，mu=0.25）、远处球（不命中，mu=0.0625）、AABB（命中，mu=0.5）
    h.f.dyn.push_back(MiyuraDynamicCollider{1, 0.05f, 0.25f, {0.0f, -0.1f, 0.0f}, {0, 0, 0}});
    h.f.dyn.push_back(MiyuraDynamicCollider{1, 0.05f, 0.0625f, {5.0f, 5.0f, 5.0f}, {0, 0, 0}});
    h.f.dyn.push_back(MiyuraDynamicCollider{5, 0.0f, 0.5f, {-1, -5, -1}, {1, 5, 1}});
    h.f.ctl[0].dynamic_collider_offset = 0;
    h.f.ctl[0].dynamic_collider_count = 3;
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    const uint32_t ix = x.idx(0, 1);
    // 节点半径 0.02（default_node）。点 (0.03,-0.1,0)：球 R=0.07 -> x 推到 0.07；
    // 随后 AABB（R=0.02）：此点在盒内，最近面 +X -> x = 1.02
    x.S.p[ix] = V3{0.03f, -0.1f, 0.0f};
    x.S.hit_count[ix] = 0.0f;
    x.S.friction[ix] = 1.0f;
    miyura::point_collide_dynamic(x, 0, 1);
    CHECK(near(x.S.p[ix].x, 1.02f, 1e-5f));
    CHECK_BITS(x.S.hit_count[ix], 2.0f);
    CHECK_BITS(x.S.friction[ix], 0.25f);  // min(1, 0.25)，再 min(0.25, 0.5)；未命中者不参与
    // 只取第二项（不命中）：位置、摩擦不变，命中数加 +0.0f
    h.f.ctl[0].dynamic_collider_offset = 1;
    h.f.ctl[0].dynamic_collider_count = 1;
    miyura::Ctx x2 = h.ctx();
    x2.S.hit_count[ix] = 5.0f;
    V3 before = x2.S.p[ix];
    miyura::point_collide_dynamic(x2, 0, 1);
    CHECK_V3_BITS(x2.S.p[ix], before.x, before.y, before.z);
    CHECK_BITS(x2.S.hit_count[ix], 5.0f);
    CHECK_BITS(x2.S.friction[ix], 0.25f);
    // 空切片
    h.f.ctl[0].dynamic_collider_count = 0;
    miyura::Ctx x3 = h.ctx();
    miyura::point_collide_dynamic(x3, 0, 1);
    CHECK_BITS(x3.S.hit_count[ix], 5.0f);
}

// ------------------------------------------------------------------ 经公开 ABI 的集成测试
namespace {

struct Scenario {
    bool static_sphere = true;  // 主碰撞球
    bool sec_sphere = false;    // 二级环境球
    bool dyn_aabb = false;      // 第二帧动态 AABB
    uint8_t skip_static = 0;
    uint8_t enable_sec = 0;
    bool near_bone = true;      // 第二帧球靠近节点
};

struct Result {
    std::vector<uint8_t> bytes;    // 两帧全部输出
    std::vector<MiyuraVec3> pos2;  // 第二帧节点位置
    bool ok = false;
};

Result run_scenario(const Scenario& s) {
    Result r;
    Model m = hanging_chain(4, 0.1f);
    if (s.static_sphere) m.prim[0].push_back(sc(1, 7, NONE, 0.05f, {0, 0, 0}, {0, 0, 0}));
    if (s.sec_sphere) m.sec[0].push_back(sc(1, 8, NONE, 0.05f, {0, 0, 0}, {0, 0, 0}));
    m.finalize();
    MiyuraInstance* inst = nullptr;
    if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return r;
    for (int fr = 1; fr <= 2; ++fr) {
        Frame f = make_frame(m, static_cast<uint64_t>(fr), 1.0f);
        f.ctl[0].skip_static_collision = s.skip_static;
        f.ctl[0].enable_secondary_env = s.enable_sec;
        if (fr == 1) {  // 首帧用带列表重置安放静止姿态（同 M0），此后状态正常
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            for (uint32_t k = 1; k < 4; ++k)
                f.poses[0].push_back(MiyuraResetPose{{0.0f, -0.1f * static_cast<float>(k), 0.0f}, {0.0f, 0.0f, 0.0f}});
        }
        // 第 1 帧：球远离链（无碰撞命中，动态节点摩擦初值 +0 不影响）；第 2 帧：球落在节点附近
        bool nearf = (fr == 2) && s.near_bone;
        if (s.static_sphere)
            f.bones.push_back(MiyuraBoneTransform{7, mat_translate(nearf ? 0.03f : 5.0f, -0.2f, 0.0f)});
        if (s.sec_sphere)
            f.bones.push_back(MiyuraBoneTransform{8, mat_translate(nearf ? -0.03f : 5.0f, -0.3f, 0.0f)});
        if (fr == 2 && s.dyn_aabb) {
            f.dyn.push_back(MiyuraDynamicCollider{5, 0.0f, 0.5f, {-1.0f, -5.0f, -1.0f}, {0.02f, 5.0f, 1.0f}});
            f.ctl[0].dynamic_collider_offset = 0;
            f.ctl[0].dynamic_collider_count = 1;
        }
        f.finalize();
        Output o(4, 0);
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        if (st != MIYURA_OK) {
            std::printf("  step %d failed: %d\n", fr, st);
            miyura_destroy(inst);
            return r;
        }
        std::vector<uint8_t> b = o.bytes();
        r.bytes.insert(r.bytes.end(), b.begin(), b.end());
        if (fr == 2) r.pos2 = o.pos;
    }
    miyura_destroy(inst);
    r.ok = true;
    return r;
}

float dist(MiyuraVec3 a, float x, float y, float z) {
    float dx = a.x - x, dy = a.y - y, dz = a.z - z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

}  // namespace

TEST(m1_integration_static_sphere_pushes_nodes) {
    Scenario free_s;
    free_s.near_bone = false;
    Result base = run_scenario(free_s);
    Scenario hit_s;
    Result hit = run_scenario(hit_s);
    CHECK(base.ok && hit.ok);
    if (!(base.ok && hit.ok)) return;
    CHECK(base.pos2.size() == 4 && hit.pos2.size() == 4);
    // 节点 2 在 (0,-0.2,0) 附近，球心 (0.03,-0.2,0) 半径 0.05，节点半径 0.02：被推出球外
    float d_base = dist(base.pos2[2], 0.03f, -0.2f, 0.0f);
    float d_hit = dist(hit.pos2[2], 0.03f, -0.2f, 0.0f);
    std::printf("  d_base %.5f d_hit %.5f\n", d_base, d_hit);
    CHECK(d_base < 0.07f);          // 基线本就在球内（球移到了它旁边）
    CHECK(d_hit > d_base);          // 被推开
    CHECK(d_hit > 0.07f - 2e-3f);   // 推到合成半径附近（后续约束可有微小偏差）
    CHECK(hit.bytes != base.bytes);
}

TEST(m1_integration_skip_static_keeps_dynamic) {
    Scenario base_s;
    base_s.near_bone = false;
    Result base = run_scenario(base_s);
    // skip_static_collision = 1：静态球不生效 -> 与球远离时逐位相同
    Scenario skip_s;
    skip_s.skip_static = 1;
    Result skip = run_scenario(skip_s);
    CHECK(base.ok && skip.ok);
    CHECK(skip.bytes == base.bytes);
    // 同时给出动态 AABB：动态碰撞仍生效（不受 skip_static_collision 影响）
    Scenario dyn_s;
    dyn_s.skip_static = 1;
    dyn_s.dyn_aabb = true;
    Result dyn = run_scenario(dyn_s);
    CHECK(dyn.ok);
    CHECK(dyn.bytes != base.bytes);
    if (dyn.ok && base.ok) CHECK(dyn.pos2[1].x > base.pos2[1].x + 0.02f);
}

TEST(m1_integration_secondary_env_switch) {
    Scenario off;
    off.static_sphere = false;
    off.sec_sphere = true;
    off.enable_sec = 0;
    Scenario ref = off;
    ref.near_bone = false;
    Result a = run_scenario(off);
    Result b = run_scenario(ref);
    CHECK(a.ok && b.ok);
    // enable_secondary_env = 0：二级环境球不生效，与球远离时逐位相同
    CHECK(a.bytes == b.bytes);
    // enable_secondary_env = 1：生效
    Scenario on = off;
    on.enable_sec = 1;
    Result c = run_scenario(on);
    CHECK(c.ok);
    if (c.ok && b.ok) {
        CHECK(c.bytes != b.bytes);
        CHECK(dist(c.pos2[3], -0.03f, -0.3f, 0.0f) > dist(b.pos2[3], -0.03f, -0.3f, 0.0f));
    }
}

TEST(m1_integration_aabb_pushes_nodes) {
    Scenario s;
    s.static_sphere = false;
    s.dyn_aabb = true;
    Scenario base_s = s;
    base_s.dyn_aabb = false;
    Result base = run_scenario(base_s);
    Result hit = run_scenario(s);
    CHECK(base.ok && hit.ok);
    if (!(base.ok && hit.ok)) return;
    // 节点 1..3 原本位于盒内（x = 0 < 0.02），最近面为 +X：被推到 x = 0.02 + 0.02
    for (int i = 1; i < 4; ++i) {
        CHECK(near(base.pos2[i].x, 0.0f, 1e-3f));
        CHECK(near(hit.pos2[i].x, 0.04f, 2e-3f));
    }
}

TEST(m1_integration_bitwise_repeatable) {
    Scenario s;
    s.sec_sphere = true;
    s.enable_sec = 1;
    s.dyn_aabb = true;
    Result a = run_scenario(s);
    Result b = run_scenario(s);
    CHECK(a.ok && b.ok);
    long where = 0;
    CHECK(tfw::bytes_equal(a.bytes, b.bytes, &where));
}

TFW_MAIN()
