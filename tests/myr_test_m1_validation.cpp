// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M1 一致性检查：规格 S1 第 4 节中给出输入与期望错误码的条目。
// 期望值照规格原文转写；失败时只报告，不改期望、不改实现。
// 失败的步进同时检查：输出缓冲未被写（哨兵字节）、状态未变（expect_step）。
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

static const uint32_t BONE_NONE = MIYURA_BONE_ID_NONE;

static float nan_f() { return tfw::ffrom(0x7fc00000u); }

static MiyuraVec3 vec3(float x, float y, float z) {
    MiyuraVec3 v;
    v.x = x;
    v.y = y;
    v.z = z;
    return v;
}

static MiyuraStaticCollider scol(uint32_t type, uint32_t ba, uint32_t bb, float r, MiyuraVec3 a, MiyuraVec3 b) {
    MiyuraStaticCollider c{};
    c.type = type;
    c.bone_id_a = ba;
    c.bone_id_b = bb;
    c.radius = r;
    c.point_a = a;
    c.point_b = b;
    return c;
}

static MiyuraDynamicCollider dcol(uint32_t type, float r, float fr, MiyuraVec3 a, MiyuraVec3 b) {
    MiyuraDynamicCollider c{};
    c.type = type;
    c.radius = r;
    c.friction = fr;
    c.point_a = a;
    c.point_b = b;
    return c;
}

// 合法的动态球体（类型 1，point_b 全零）
static MiyuraDynamicCollider dsphere() { return dcol(1, 0.01f, 0.5f, vec3(0.0f, -50.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)); }

static MiyuraBoneTransform btf(uint32_t id) {
    MiyuraBoneTransform t{};
    t.bone_id = id;
    t.transform = mat_identity();
    return t;
}

static void set_bones(tu::Frame& f, const std::vector<uint32_t>& ids) {
    f.bones.clear();
    for (uint32_t id : ids) f.bones.push_back(btf(id));
}

// 创建失败时必须返回 code 且 *out_instance == NULL（例外 1）
static void expect_create(Model& m, MiyuraStatus code, int line) {
    m.finalize();
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(0x1);
    MiyuraStatus st = miyura_create(&m.cfg, &inst);
    ++tfw::checks();
    if (st != code)
        tfw::report_fail(__FILE__, line, "create status " + std::to_string(st) + " want " + std::to_string(code));
    if (code != MIYURA_OK && inst != nullptr) tfw::report_fail(__FILE__, line, "out_instance not NULL on failure");
    if (st == MIYURA_OK) miyura_destroy(inst);
}
#define EXPECT_CREATE(m, code) expect_create(m, code, __LINE__)

// 持有模型与实例；创建成功后才可步进
struct Inst {
    Model m;
    MiyuraInstance* inst = nullptr;
    explicit Inst(const Model& src) : m(src) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
        CHECK(inst != nullptr);
    }
    ~Inst() { miyura_destroy(inst); }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
    std::vector<uint8_t> snapshot() {
        Output o(total_nodes(m), 0);
        miyura_read_output(inst, &o.out);
        return o.bytes();
    }
};

// 失败时：返回码、out 不写、状态不变
static void expect_step(Inst& fx, tu::Frame& f, MiyuraStatus code, int line) {
    f.finalize();
    std::vector<uint8_t> before = fx.snapshot();
    Output o(total_nodes(fx.m), 0);
    o.fill(0x7B);
    std::vector<uint8_t> sentinel = o.bytes();
    MiyuraStatus st = miyura_step(fx.inst, &f.in, &o.out);
    ++tfw::checks();
    if (st != code)
        tfw::report_fail(__FILE__, line, "step status " + std::to_string(st) + " want " + std::to_string(code));
    if (code != MIYURA_OK) {
        if (o.bytes() != sentinel) tfw::report_fail(__FILE__, line, "output written on failure");
        if (fx.snapshot() != before) tfw::report_fail(__FILE__, line, "state changed on failure");
    }
}
#define EXPECT_STEP(fx, f, code) expect_step(fx, f, code, __LINE__)

// ---- 碰撞骨骼集合 ----
// 链 0 胶囊依附骨骼 3 与 5；链 1 胶囊依附骨骼 5 与 8（各一个类型 2 的主碰撞体）
static Model c1_1_model() {
    Model m = hanging_chain(4, 0.1f);
    m.add_chain(4, 0.1f);
    m.prim[0].push_back(scol(2, 3, 5, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
    m.prim[1].push_back(scol(2, 5, 8, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
    return m;
}

TEST(c1_1_bone_set_exact) {
    Model m = c1_1_model();
    {
        Inst fx(m);
        { tu::Frame f = make_frame(m, 1, 1.0f); set_bones(f, {3, 5}); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
        { tu::Frame f = make_frame(m, 1, 1.0f); set_bones(f, {3, 5, 8, 9}); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
        { tu::Frame f = make_frame(m, 1, 1.0f); set_bones(f, {3, 5, 5, 8}); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
        { tu::Frame f = make_frame(m, 1, 1.0f); set_bones(f, {3, 5, BONE_NONE}); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    }
    {
        // 乱序 {8,3,5} 接受，且输出与升序 {3,5,8} 逐字节相同
        Inst a(m);
        Inst b(m);
        tu::Frame fa = make_frame(m, 1, 1.0f);
        set_bones(fa, {8, 3, 5});
        fa.finalize();
        Output oa(total_nodes(m), 0);
        CHECK_EQ(miyura_step(a.inst, &fa.in, &oa.out), MIYURA_OK);

        tu::Frame fb = make_frame(m, 1, 1.0f);
        set_bones(fb, {3, 5, 8});
        fb.finalize();
        Output ob(total_nodes(m), 0);
        CHECK_EQ(miyura_step(b.inst, &fb.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
    }
}

// ---- 几何与数量 ----
TEST(c1_7_static_count_limit) {
    {
        Model x = hanging_chain(3, 0.1f);
        for (int i = 0; i < 64; ++i)
            x.prim[0].push_back(scol(1, 3, BONE_NONE, 0.01f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_ERR_LIMIT_EXCEEDED);
    }
    {
        Model x = hanging_chain(3, 0.1f);
        for (int i = 0; i < 63; ++i)
            x.prim[0].push_back(scol(1, 3, BONE_NONE, 0.01f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
}

TEST(c1_7_five_geometries_create) {
    {  // 球体（1）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(1, 3, BONE_NONE, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
    {  // 胶囊体（2）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(2, 3, 5, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
    {  // 无限平面（3）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(3, 3, BONE_NONE, 0.0f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 1.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
    {  // 椭球（4）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(4, 3, 5, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
    {  // 静态包围盒（5）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(5, 3, BONE_NONE, 0.0f, vec3(-0.1f, -0.1f, -0.1f), vec3(0.1f, 0.1f, 0.1f)));
        EXPECT_CREATE(x, MIYURA_OK);
    }
}

TEST(c1_7_dynamic_count_and_type) {
    Model m = hanging_chain(3, 0.1f);
    {  // 平坦数组 4097 项
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.assign(4097, dsphere());
        EXPECT_STEP(fx, f, MIYURA_ERR_LIMIT_EXCEEDED);
    }
    {  // 含 type == 0 的项
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.push_back(dcol(0, 0.01f, 0.5f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {  // 合法动态 AABB（类型 5），被链 0 引用
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.push_back(dcol(5, 0.0f, 0.5f, vec3(-10.0f, -10.0f, -10.0f), vec3(-9.0f, -9.0f, -9.0f)));
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 1;
        EXPECT_STEP(fx, f, MIYURA_OK);
    }
}

// ---- 动态切片 ----
static Model c1_8_model() {
    Model m = hanging_chain(3, 0.1f);
    m.add_chain(3, 0.1f);
    return m;
}

TEST(c1_8_dynamic_slices) {
    Model m = c1_8_model();
    {  // 5 项全部合法，链 0 切片 (0,3)、链 1 切片 (1,2) 重叠 → OK
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.assign(5, dsphere());
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 3;
        f.ctl[1].dynamic_collider_offset = 1;
        f.ctl[1].dynamic_collider_count = 2;
        EXPECT_STEP(fx, f, MIYURA_OK);
    }
    {  // 未被引用的第 5 项（下标 4）type 置 0 → UNKNOWN
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.assign(5, dsphere());
        f.dyn[4].type = 0;
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 3;
        f.ctl[1].dynamic_collider_offset = 1;
        f.ctl[1].dynamic_collider_count = 2;
        EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {  // 切片 offset=4 count=2 越界 → INVALID_ARGUMENT
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.assign(5, dsphere());
        f.ctl[0].dynamic_collider_offset = 4;
        f.ctl[0].dynamic_collider_count = 2;
        EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // 两链切片 count 之和 8192 > 4096 → LIMIT_EXCEEDED
        Inst fx(m);
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.assign(4096, dsphere());
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 4096;
        f.ctl[1].dynamic_collider_offset = 0;
        f.ctl[1].dynamic_collider_count = 4096;
        EXPECT_STEP(fx, f, MIYURA_ERR_LIMIT_EXCEEDED);
    }
}

// ---- 动态部分：未引用项的 NaN 半径 ----
TEST(c1_9_dynamic_unreferenced_nan_radius) {
    Model m = hanging_chain(3, 0.1f);
    Inst fx(m);
    tu::Frame f = make_frame(m, 1, 1.0f);
    f.dyn.push_back(dcol(1, nan_f(), 0.5f, vec3(0.0f, -50.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));  // 不被任何切片引用
    EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN);
}

// ---- 碰撞体未使用字段与校验顺序 ----
TEST(c1_10_static_sphere_point_b_negzero) {
    Model x = hanging_chain(3, 0.1f);
    x.prim[0].push_back(scol(1, 3, BONE_NONE, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(-0.0f, 0.0f, 0.0f)));
    EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT);
}

TEST(c1_10_dynamic_sphere_point_b_and_nan) {
    Model m = hanging_chain(3, 0.1f);
    Inst fx(m);
    {  // point_b 非零且半径 NaN → INVALID_ARGUMENT
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.push_back(dcol(1, nan_f(), 0.5f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
        EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // 同帧另加一个 type == 0 的项 → UNKNOWN_FLAG_OR_ENUM（第 11 项优先）
        tu::Frame f = make_frame(m, 1, 1.0f);
        f.dyn.push_back(dcol(1, nan_f(), 0.5f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
        f.dyn.push_back(dcol(0, 0.01f, 0.5f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
}

// ---- 静态碰撞体骨骼哨兵 ----
// 注：规格指出“类型 2 且 type = 9”字面冲突；按合理读法，此处用“任意静态碰撞体填 type = 9、bone_id_a 为有效骨骼、bone_id_b = 哨兵”。
TEST(c1_11_static_bone_sentinel) {
    {  // 类型 1 的 bone_id_a = 哨兵
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(1, BONE_NONE, BONE_NONE, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // 类型 2 的 bone_id_b = 哨兵
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(2, 3, BONE_NONE, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.1f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // 类型 5 的 bone_id_b = 3
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(5, 3, 3, 0.0f, vec3(-0.1f, -0.1f, -0.1f), vec3(0.1f, 0.1f, 0.1f)));
        EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // type = 9 且 bone_id_b = 哨兵 → UNKNOWN_FLAG_OR_ENUM（第 11 项优先）
        Model x = hanging_chain(3, 0.1f);
        x.prim[0].push_back(scol(9, 3, BONE_NONE, 0.05f, vec3(0.0f, 0.0f, 0.0f), vec3(0.0f, 0.0f, 0.0f)));
        EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
}

TFW_MAIN()
