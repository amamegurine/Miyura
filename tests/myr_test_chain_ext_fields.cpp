// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 规格修订中 core 改动的合成向量测试。
// 本文件覆盖：增补二（MiyuraChainDescEx 200 字节）与规格校验、增补二摘要尾段、
// 第 (9) 类白盒初态注入、（ROOT_EXIT）、与 X11、X4 第 2 / 3 版。
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "core/myr_collision.h"
#include "core/myr_ext.h"
#include "core/myr_x11.h"
#include "core/myr_x4.h"
#include "math/myr_sfmath.h"
#include "core/myr_instance.h"
#include "core/myr_retention_table.h"
#include "core/myr_sha256.h"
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
bool near(float a, float b, float tol) { return (a > b ? a - b : b - a) <= tol; }

// 以 MiyuraChainDescEx 布局（struct_size 可选）重建模型；对象建好后不可移动
struct Ex {
    std::vector<MiyuraChainDescEx> chains;
    std::vector<std::vector<uint8_t>> pmn, prf, srf;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    Ex(const Model& m, uint32_t size = sizeof(MiyuraChainDescEx)) {
        const size_t n = m.chains.size();
        chains.resize(n);
        pmn.resize(n);
        prf.resize(n);
        srf.resize(n);
        for (size_t c = 0; c < n; ++c) {
            std::memset(&chains[c], 0, sizeof chains[c]);
            chains[c].base = m.chains[c];
            chains[c].base.struct_size = size;
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains.data());
        cfg = m.cfg;
        cfg.model = &desc;
    }
    void set_min(size_t c, std::vector<uint8_t> v) {
        pmn[c] = std::move(v);
        chains[c].primary_collider_min_node = pmn[c].data();
    }
    void set_ref(size_t c, std::vector<uint8_t> v) {
        prf[c] = std::move(v);
        chains[c].primary_collider_ref_flags = prf[c].data();
    }
    void set_sec_ref(size_t c, std::vector<uint8_t> v) {
        srf[c] = std::move(v);
        chains[c].secondary_env_collider_ref_flags = srf[c].data();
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

MiyuraStaticCollider ssphere(float r, MiyuraVec3 a) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = 1;
    c.bone_id_b = MIYURA_BONE_ID_NONE;
    c.radius = r;
    c.point_a = a;
    return c;
}
MiyuraBoneTransform bone_at(float x, float y, float z) {
    MiyuraBoneTransform b{};
    b.bone_id = 1;
    b.transform = mat_translate(x, y, z);
    return b;
}

Model one_sphere_model() {
    Model m = hanging_chain(3, 0.1f);
    m.prim[0].push_back(ssphere(0.01f, {0.0f, -0.15f, 0.0f}));
    m.sec[0].push_back(ssphere(0.01f, {0.0f, -0.25f, 0.0f}));
    m.finalize();
    return m;
}

std::array<uint8_t, 32> digest_of(const MiyuraModelDesc* d, MiyuraStatus* st = nullptr) {
    std::array<uint8_t, 32> o{};
    MiyuraStatus s = miyura_compute_model_digest(d, MIYURA_PROFILE_VERSION_1, o.data());
    if (st) *st = s;
    return o;
}

// ---- 位置记录（第 5 项夹具 0x80000025，记录 P3 时全部非根节点位置）----
struct Trace {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Trace() : ev(4096), pool(1u << 14) {
        t.events = ev.data();
        t.event_capacity = static_cast<uint32_t>(ev.size());
        t.pool = pool.data();
        t.pool_capacity = static_cast<uint32_t>(pool.size());
    }
    void attach(MiyuraInstance* i) { i->test_ext_trace = &t; }
    bool pos(uint32_t pt, uint32_t chain, std::vector<float>* out) const {
        for (uint32_t i = 0; i < t.event_count; ++i) {
            const miyura::ext::ExtTraceEvent& e = ev[i];
            if (e.point != pt || e.chain != chain || e.ext_id != 0x80000025u) continue;
            out->assign(pool.begin() + e.pos_first, pool.begin() + e.pos_first + e.pos_count);
            return true;
        }
        return false;
    }
};

}  // namespace

// ================================================================ 增补二：布局与大小档位
TEST(w7d_chain_desc_ex_layout_and_tail_rules) {
    CHECK_EQ(static_cast<uint32_t>(sizeof(MiyuraChainDescEx)), 216u);  // 第四段
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, primary_collider_ref_flags)), 176u);
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, secondary_env_collider_ref_flags)), 184u);
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, retention_k)), 192u);
    CHECK_EQ(static_cast<uint32_t>(offsetof(MiyuraChainDescEx, reserved3)), 196u);
    Model m = one_sphere_model();
    // 176 <= struct_size < 200：176 之后须全零
    {
        Ex e(m, 184);
        CHECK_EQ(vdetail(&e.cfg).status, MIYURA_OK);
        uint8_t* raw = reinterpret_cast<uint8_t*>(&e.chains[0]);
        raw[180] = 1;
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_STRUCT_SIZE);
    }
    // struct_size >= 200：200 之后须全零（以 208 字节步长的缓冲构造）
    {
        std::vector<uint8_t> buf(208, 0);
        MiyuraChainDesc base = m.chains[0];
        base.struct_size = 208;
        std::memcpy(buf.data(), &base, sizeof base);
        MiyuraModelDesc d = m.desc;
        d.chains = reinterpret_cast<const MiyuraChainDesc*>(buf.data());
        MiyuraInstanceConfig cfg = m.cfg;
        cfg.model = &d;
        CHECK_EQ(vdetail(&cfg).status, MIYURA_OK);
        buf[204] = 7;
        CHECK_EQ(vdetail(&cfg).status, MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
}

// ================================================================ 增补二、新字段校验与字段码
TEST(w7d_ref_flags_reserved3_retention_k_field_codes) {
    Model m = one_sphere_model();
    {
        Ex e(m);
        e.set_ref(0, {0x02});
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS);
        CHECK_EQ(d.chain_index, 0);
        CHECK_EQ(d.item_index, 0);
        CHECK_EQ(d.substage, 3u);
    }
    {
        Ex e(m);
        e.set_sec_ref(0, {0x80});
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_REF_FLAGS);
    }
    {
        Ex e(m);
        e.chains[0].reserved3 = 1;
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_RESERVED3);
    }
    {  // 档案 1 下 retention_k 为未使用字段：⑨(d) INVALID_ARGUMENT
        Ex e(m);
        e.chains[0].retention_k = 64;
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_RETENTION_K);
        CHECK_EQ(d.substage, 4u);
    }
    {  // ROOT_EXIT 与任意 min_node 组合合法（不生效而已）
        Ex e(m);
        e.set_ref(0, {MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT});
        e.set_min(0, {2});
        CHECK_EQ(vdetail(&e.cfg).status, MIYURA_OK);
    }
    {  // ⑨(c) 先于 ⑨(f)：flags 未登记位与 min_node 越界并存时报 0x0424（验收 5 的 ABI 对应）
        Ex e(m);
        e.chains[0].flags = 128;  // 位 6 已登记，未登记探针改为位 7
        e.set_min(0, {200});
        MiyuraErrorDetail d = vdetail(&e.cfg);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_FLAGS);
    }
    {  // 176 字节档位不读 176 之后的字段（不存在），全默认合法
        Ex e(m, 176);
        CHECK_EQ(vdetail(&e.cfg).status, MIYURA_OK);
    }
}

// ================================================================ 增补二：摘要尾段
TEST(w7d_model_digest_tails) {
    Model m = one_sphere_model();
    const auto legacy = digest_of(&m.desc);
    Ex e176(m, 176), e200(m);
    CHECK(digest_of(&e176.desc) == legacy);
    CHECK(digest_of(&e200.desc) == legacy);  // 尾段是否存在只取决于数值，与 struct_size 无关
    Ex z(m);
    z.set_ref(0, {0});
    z.set_sec_ref(0, {0});
    CHECK(digest_of(&z.desc) == legacy);  // 显式写 0 与缺省等价
    Ex r(m);
    r.set_ref(0, {MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT});
    MiyuraStatus st;
    const auto dr = digest_of(&r.desc, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(dr != legacy);
    Ex r2(m);
    r2.set_sec_ref(0, {MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT});
    CHECK(digest_of(&r2.desc) != legacy);
    CHECK(digest_of(&r2.desc) != dr);  // 主 / 二级列表位置不同，摘要不同
    // 链 flags 只入 C1C2 尾段、不触发 C1EX：flags 非零时与“flags + 全零 ref_flags”同摘要
    Ex f1(m), f2(m);
    f1.chains[0].flags = MIYURA_CHAIN_FLAG_ZERO_INJECT;
    f2.chains[0].flags = MIYURA_CHAIN_FLAG_ZERO_INJECT;
    f2.set_ref(0, {0});
    CHECK(digest_of(&f1.desc) == digest_of(&f2.desc));
    CHECK(digest_of(&f1.desc) != legacy);
}

// ================================================================ 第 (9) 类：白盒初态注入
TEST(w7d_whitebox_injection_facility) {
    Model m = hanging_chain(3, 0.1f);
    Inst I(&m.cfg);
    if (!I.p) return;
    const V3 a{0.1f, -0.2f, 0.3f}, b{0.4f, 0.5f, -0.6f}, c{0.0f, 0.01f, 0.0f};
    CHECK_EQ(miyura::test_inject_node_state(nullptr, 0, 1, a, b, c), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 1, 1, a, b, c), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 0, a, b, c), MIYURA_ERR_INVALID_ARGUMENT);  // 根不可注入
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 3, a, b, c), MIYURA_ERR_INVALID_ARGUMENT);
    const float nan = std::nanf("");
    std::vector<uint8_t> before(I.p->state, I.p->state + I.p->state_bytes);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 2, a, b, V3{0.0f, nan, 0.0f}), MIYURA_ERR_INVALID_DOMAIN);
    CHECK(std::memcmp(before.data(), I.p->state, before.size()) == 0);  // 失败不写
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 2, a, b, c), MIYURA_OK);
    miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    CHECK(fb(S.p[2].x) == fb(a.x) && fb(S.p_prev[2].y) == fb(b.y) && fb(S.v[2].y) == fb(c.y));
    // 其它字节一律不变
    uint32_t diff = 0;
    for (uint32_t i = 0; i < I.p->state_bytes; ++i) diff += (before[i] != I.p->state[i]) ? 1u : 0u;
    CHECK(diff <= 36u);
}

// ================================================================：出口距离（验收 1）
TEST(w7d_s3c7_exit_distance_bisection) {
    float e[miyura::CACHE_FLOATS] = {};
    e[0] = 0.125f;  // 球心 (0.125, 0, 0)
    float tau = -1.0f;
    const bool ok = miyura::root_exit_tau(1, e, V3{0.0f, 0.0f, 0.0f}, V3{-1.0f, 0.0f, 0.0f}, 1.0f, 0.25f, &tau);
    CHECK(ok);
    CHECK(near(tau, 0.125f, 1.0f / 16777216.0f));
    // 无出口：参考段终点仍在体内
    CHECK(!miyura::root_exit_tau(1, e, V3{0.0f, 0.0f, 0.0f}, V3{-1.0f, 0.0f, 0.0f}, 0.05f, 0.25f, &tau));
    // 各类型的严格内部判据：边界上为假
    CHECK(!miyura::inside_entry(1, e, V3{0.375f, 0.0f, 0.0f}, 0.25f));
    CHECK(miyura::inside_entry(1, e, V3{0.37f, 0.0f, 0.0f}, 0.25f));
    float pl[miyura::CACHE_FLOATS] = {};
    pl[4] = 1.0f;  // 平面 A = 0、n = +Y
    CHECK(miyura::inside_entry(3, pl, V3{0.0f, 0.05f, 0.0f}, 0.1f));
    CHECK(!miyura::inside_entry(3, pl, V3{0.0f, 0.1f, 0.0f}, 0.1f));
    float bx[miyura::CACHE_FLOATS] = {};
    bx[0] = bx[5] = bx[10] = bx[15] = 1.0f;
    bx[16] = bx[17] = bx[18] = -0.1f;
    bx[19] = bx[20] = bx[21] = 0.1f;
    CHECK(miyura::inside_entry(5, bx, V3{0.0f, 0.0f, 0.0f}, 0.0f));  // 盒内（m 全为 +0.0f）
    CHECK(miyura::inside_entry(5, bx, V3{0.15f, 0.0f, 0.0f}, 0.1f));
    CHECK(!miyura::inside_entry(5, bx, V3{0.3f, 0.0f, 0.0f}, 0.1f));
}

namespace {

// ROOT_EXIT 合成场景：2 节点链（根在原点，首段静长 0.08，s_x = 1 → 封顶 c = 0.02），
// 参考方向 ê ≈ -Y（base_root_rotation 把骨轴 +X 转到 -Y）。节点 1 由白盒注入放在 (0.08, 0, 0)，速度 0；
// 静态球心 (ax, 0, 0)，合成半径 R = r_1 + r_c = 0.05；关闭全部其它运动来源。
// 返回 P3 时节点 1 的位置与第 1 帧后根位置。
struct ReOut {
    V3 p3;
    V3 root;
    Bytes out;
    bool ok = false;
};
ReOut root_exit_run(float ax, uint8_t ref_flags, uint8_t min_node, uint8_t collision_mode = 2,
                    uint32_t struct_size = sizeof(MiyuraChainDescEx), uint32_t nodes = 2) {
    Model m = hanging_chain(nodes, 0.08f);
    MiyuraChainDesc& ch = m.chains[0];
    ch.collision_mode = collision_mode;
    ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    ch.gravity = 0.0f;
    ch.stiffness = 0.0f;
    ch.air_resistance = 0.0f;
    ch.wetness = 0.0f;
    m.prim[0].push_back(ssphere(0.03f, {ax, 0.0f, 0.0f}));
    m.finalize();
    Ex e(m, struct_size);
    if (struct_size >= 176) e.set_min(0, {min_node});
    if (struct_size >= 200) e.set_ref(0, {ref_flags});
    uint8_t params[8];
    const uint32_t ps = 8, pt = miyura::ext::PT_P3;
    std::memcpy(params, &ps, 4);
    std::memcpy(params + 4, &pt, 4);
    MiyuraExtensionSelection sel{sizeof(MiyuraExtensionSelection), 0x80000025u, 1u, 8u, params};
    e.cfg.extension_count = 1;
    e.cfg.extensions = &sel;
    ReOut r;
    Inst I(&e.cfg);
    if (!I.p) return r;
    Trace tr;
    tr.attach(I.p);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, V3{0.08f, 0.0f, 0.0f}, V3{0.08f, 0.0f, 0.0f}, V3{0, 0, 0}),
             MIYURA_OK);
    Frame f = make_frame(m, 1, 1.0f);
    f.bones.assign(1, bone_at(0.0f, 0.0f, 0.0f));
    f.finalize();
    Output o(total_nodes(m), total_terminals(m));
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    std::vector<float> p3;
    if (!tr.pos(pt, 0, &p3) || p3.size() != 3u * (nodes - 1u)) return r;
    r.p3 = V3{p3[0], p3[1], p3[2]};
    r.root = V3{o.pos[0].x, o.pos[0].y, o.pos[0].z};
    r.out = o.bytes();
    I.p->test_ext_trace = nullptr;
    r.ok = true;
    return r;
}

}  // namespace

// ================================================================：全额推出与 1/4 封顶（验收 2 的合成对应）
TEST(w7d_s3c7_root_exit_push_and_cap) {
    // 未启用：根段跳过该引用（min_node == 1），节点 1 在 P3 原位
    ReOut off = root_exit_run(0.02f, 0, 1);
    CHECK(off.ok);
    CHECK(fb(off.p3.x) == fb(0.08f) && fb(off.p3.y) == fb(0.0f));
    // 球心 0.02：出口 τ = sqrt(0.05² - 0.02²)，尾段起点 (τ, 0, 0) 在体内，所需推出 0.05 - (τ - 0.02) ≈ 0.02417 > c → 封顶 0.02
    ReOut cap = root_exit_run(0.02f, MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT, 1);
    CHECK(cap.ok);
    CHECK(near(cap.p3.x, 0.10f, 1e-6f));
    CHECK(near(cap.p3.y, 0.0f, 1e-6f));
    CHECK(fb(cap.root.x) == fb(off.root.x) && fb(cap.root.y) == fb(off.root.y) && fb(cap.root.z) == fb(off.root.z));
    // 球心 0.01：所需推出 0.05 - (sqrt(0.0024) - 0.01) ≈ 0.011010 < c → 全额
    ReOut full = root_exit_run(0.01f, MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT, 1);
    CHECK(full.ok);
    const double tau = std::sqrt(0.05 * 0.05 - 0.01 * 0.01);
    CHECK(near(full.p3.x, static_cast<float>(0.08 + (0.05 - (tau - 0.01))), 2e-6f));
}

// ================================================================：不生效的组合与旧输出逐位相同（验收 8、9）
TEST(w7d_s3c7_neutral_combinations_bitwise) {
    // collision_mode == 1（根段不访问）
    CHECK(root_exit_run(0.02f, 1, 1, 1).out == root_exit_run(0.02f, 0, 1, 1).out);
    // min_node == 0：照常测接触，ROOT_EXIT 位不影响
    CHECK(root_exit_run(0.02f, 1, 0).out == root_exit_run(0.02f, 0, 0).out);
    // min_node == 2
    CHECK(root_exit_run(0.02f, 1, 2, 2, sizeof(MiyuraChainDescEx), 3).out ==
          root_exit_run(0.02f, 0, 2, 2, sizeof(MiyuraChainDescEx), 3).out);
    // 根点不在扩张体内（球心远离）
    CHECK(root_exit_run(0.2f, 1, 1).out == root_exit_run(0.2f, 0, 1).out);
    // 全部 ref_flags == 0：200 字节与 176 / 152 字节逐位相同
    const Bytes b200 = root_exit_run(0.02f, 0, 1).out;
    CHECK(b200 == root_exit_run(0.02f, 0, 1, 2, 176).out);
    CHECK(root_exit_run(0.02f, 0, 0, 2, 152).out == root_exit_run(0.02f, 0, 0).out);
}

// ================================================================ 求解器（W7-2R 验收 1）
TEST(w7d_s3c8_solver_vectors) {
    using miyura::ext::s3c8_solve;
    const V3 o{0.0f, 0.0f, 0.0f};
    {  // (a)
        const V3 n[2] = {V3{1.0f, 0.0f, 0.0f}, V3{-0.6f, 0.8f, 0.0f}};
        const float b[2] = {0.125f, 0.125f};
        V3 d{};
        CHECK(s3c8_solve(o, n, b, 2, &d));
        CHECK(near(d.x, 0.125f, 1e-6f) && near(d.y, 0.25f, 1e-6f) && near(d.z, 0.0f, 1e-6f));
    }
    {  // (b) 正交两约束：逐位
        const V3 n[2] = {V3{1.0f, 0.0f, 0.0f}, V3{0.0f, 1.0f, 0.0f}};
        const float b[2] = {0.1f, 0.2f};
        V3 d{};
        CHECK(s3c8_solve(o, n, b, 2, &d));
        CHECK(fb(d.x) == fb(0.1f) && fb(d.y) == fb(0.2f) && fb(d.z) == fb(0.0f));
    }
    {  // (c) 对向两约束、g 均为正：无解
        const V3 n[2] = {V3{1.0f, 0.0f, 0.0f}, V3{-1.0f, 0.0f, 0.0f}};
        const float b[2] = {0.1f, 0.1f};
        V3 d{};
        CHECK(!s3c8_solve(o, n, b, 2, &d));
    }
    {  // 三元素候选（三条正交约束）
        const V3 n[3] = {V3{1.0f, 0.0f, 0.0f}, V3{0.0f, 1.0f, 0.0f}, V3{0.0f, 0.0f, 1.0f}};
        const float b[3] = {0.1f, 0.2f, 0.3f};
        V3 d{};
        CHECK(s3c8_solve(o, n, b, 3, &d));
        CHECK(fb(d.x) == fb(0.1f) && fb(d.y) == fb(0.2f) && fb(d.z) == fb(0.3f));
    }
}

namespace {

// ---- X11 合成场景 ----
Bytes x11_params(const std::vector<std::pair<uint32_t, uint32_t>>& recs, uint32_t r0 = 0, uint32_t r1 = 0,
                 int32_t size_delta = 0) {
    Bytes p(16 + 8 * recs.size());
    auto put = [&](size_t off, uint32_t v) { std::memcpy(p.data() + off, &v, 4); };
    put(0, static_cast<uint32_t>(static_cast<int32_t>(p.size()) + size_delta));
    put(4, static_cast<uint32_t>(recs.size()));
    put(8, r0);
    put(12, r1);
    for (size_t k = 0; k < recs.size(); ++k) {
        put(16 + 8 * k, recs[k].first);
        put(20 + 8 * k, recs[k].second);
    }
    return p;
}

// 凹角构造（W7-2R 验收 2）：2 节点链沿 +X 伸出，根在原点，节点 1 在 (0.1, 0, 0)，r_1 = 0.02；
// 两个静态球 r_c = 0.03（R = 0.05），局部球心 (0.1, ∓0.03, 0)，min_node = 1；骨骼 1 平移 (bx, 0, 0)。
// 第 1 帧 bx = -0.2（两球在根后方，节点在外，提交历史），第 2 帧 bx = 0（节点落在两球的凹角里）。
struct X11Scene {
    Model m;
    std::unique_ptr<Ex> e;
    Bytes params;
    MiyuraExtensionSelection sel{};
    X11Scene(bool listed, uint32_t chain_flags, uint32_t x11_flags = 0) {
        m = hanging_chain(2, 0.1f);
        MiyuraChainDesc& ch = m.chains[0];
        ch.collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
        ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        m.prim[0].push_back(ssphere(0.03f, {0.1f, -0.03f, 0.0f}));
        m.prim[0].push_back(ssphere(0.03f, {0.1f, 0.03f, 0.0f}));
        m.finalize();
        e.reset(new Ex(m));
        e->set_min(0, {1, 1});
        e->chains[0].flags = chain_flags;
        params = listed ? x11_params({{0u, x11_flags}}) : x11_params({});
        sel = MiyuraExtensionSelection{sizeof(MiyuraExtensionSelection), 11u, 1u, static_cast<uint32_t>(params.size()),
                                       params.data()};
        e->cfg.extension_count = 1;
        e->cfg.extensions = &sel;
    }
    Frame frame(uint64_t idx, float bx) const {
        Frame f = make_frame(m, idx, 1.0f);
        f.bones.assign(1, bone_at(bx, 0.0f, 0.0f));
        f.finalize();
        return f;
    }
    // 初始姿态（骨骼远离）后 2 轮预热
    void warm(MiyuraInstance* p) const {
        Frame f = frame(1, 1000.0f);
        MiyuraWarmupInput w{};
        w.struct_size = sizeof w;
        w.role_wind = f.in.role_wind;
        w.external_parent_count = f.in.external_parent_count;
        w.chain_count = f.in.chain_count;
        w.collision_bone_count = f.in.collision_bone_count;
        w.dynamic_collider_count = f.in.dynamic_collider_count;
        w.external_parent_transforms = f.in.external_parent_transforms;
        w.chains = f.in.chains;
        w.collision_bones = f.in.collision_bones;
        w.dynamic_colliders = f.in.dynamic_colliders;
        CHECK_EQ(miyura_warmup(p, &w, 2, nullptr), MIYURA_OK);
    }
};

bool inside_sphere(MiyuraVec3 p, float cx, float cy, float R) {
    const float dx = p.x - cx, dy = p.y - cy, dz = p.z;
    return (dx * dx + dy * dy + dz * dz) < (R * R) * 0.9999f;
}

const uint8_t* x11_state(const MiyuraInstance* p) {
    for (uint32_t i = 0; i < p->ext.count; ++i)
        if (p->ext.slots[i].d->id == 11u) return p->state + p->ext.slots[i].state_offset;
    return nullptr;
}

}  // namespace

// ================================================================ 校验全序
TEST(w7d_x11_validation_codes) {
    X11Scene s(true, MIYURA_CHAIN_FLAG_POST_P3_STATIC);
    CHECK_EQ(vdetail(&s.e->cfg).status, MIYURA_OK);
    auto code = [&](const Bytes& p) {
        X11Scene t(true, 0);
        t.params = p;
        t.sel.params = t.params.data();
        t.sel.params_bytes = static_cast<uint32_t>(t.params.size());
        MiyuraErrorDetail d = vdetail(&t.e->cfg);
        return d.status == MIYURA_OK ? 0u : (d.field_code & 0xFFFFu) | (static_cast<uint32_t>(d.status) << 16);
    };
    const uint32_t S = static_cast<uint32_t>(MIYURA_ERR_INVALID_STRUCT_SIZE) << 16, U = 4u << 16, A = 5u << 16, T = 8u << 16;
    {
        Bytes bad = x11_params({{0u, 0u}});
        bad.resize(bad.size() + 4);  // 外层长度自洽、但 != 16 + 8·M
        const uint32_t sz = static_cast<uint32_t>(bad.size());
        std::memcpy(bad.data(), &sz, 4);
        CHECK_EQ(code(bad), S | 0x0001u);
    }
    CHECK_EQ(code(x11_params({{0u, 0u}}, 1, 0)), U | 0x0002u);
    CHECK_EQ(code(x11_params({{0u, 0u}}, 0, 1)), U | 0x0003u);
    CHECK_EQ(code(x11_params({{0u, 2u}})), U | 0x0011u);
    CHECK_EQ(code(x11_params({{0u, 0u}, {0u, 0u}})), A | 0x0012u);
    CHECK_EQ(code(x11_params({{5u, 0u}})), T | 0x0013u);
    CHECK_EQ(code(x11_params({{0u, 1u}})), 0u);
}

// ================================================================：chain_count == 0 且实例无 post_p3_static 链时中性
TEST(w7d_x11_neutral_empty_list) {
    X11Scene with(false, 0), none(false, 0);
    none.e->cfg.extension_count = 0;
    none.e->cfg.extensions = nullptr;
    Model& m = with.m;
    Inst A(&none.e->cfg), B(&with.e->cfg);
    if (!A.p || !B.p) return;
    with.warm(A.p);
    with.warm(B.p);
    for (uint64_t k = 1; k <= 4; ++k) {
        Frame f = with.frame(k, k == 1 ? -0.2f : 0.0f);
        Output oa(total_nodes(m), total_terminals(m)), ob(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(A.p, &f.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
    }
}

// ================================================================ X11 凹角：联合推出不换侧（W7-2R 验收 2 的合成对应）与快照分段续跑
// ================================================================：ABI 次版本 2；快照包头 abi_minor = max(1, 引入次版本)
TEST(w7d_abi_minor_and_snapshot_header) {
    CHECK_EQ(MIYURA_ABI_MINOR, 3u);  // v1.3
    auto header_minor = [](const MiyuraInstanceConfig* cfg, Bytes* out) {
        Inst I(cfg);
        if (!I.p) return 0u;
        uint32_t n = 0;
        CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
        out->assign(n, 0);
        CHECK_EQ(miyura_save_state(I.p, out->data(), n), MIYURA_OK);
        return static_cast<uint32_t>((*out)[0x12]) | (static_cast<uint32_t>((*out)[0x13]) << 8);
    };
    X11Scene with(true, MIYURA_CHAIN_FLAG_POST_P3_STATIC), none(false, 0);
    none.e->cfg.extension_count = 0;
    none.e->cfg.extensions = nullptr;
    Bytes a, b;
    CHECK_EQ(header_minor(&none.e->cfg, &a), 1u);   // 不启用新扩展：与 v1.1 快照相同
    CHECK_EQ(header_minor(&with.e->cfg, &b), 2u);   // 启用 X11
    {
        Inst J(&with.e->cfg);
        if (!J.p) return;
        CHECK_EQ(miyura_load_state(J.p, b.data(), static_cast<uint32_t>(b.size())), MIYURA_OK);
        b[0x12] = 4;  // 高于库的次版本（起为 3）：拒收
        CHECK_EQ(miyura_load_state(J.p, b.data(), static_cast<uint32_t>(b.size())), MIYURA_ERR_INVALID_STATE_BLOB);
    }
    // X4 第 2 版同样引入次版本 2，第 1 版仍为 1
    CHECK_EQ(miyura::ext::find(4, 1)->intro_minor, 1u);
    CHECK_EQ(miyura::ext::find(4, 2)->intro_minor, 2u);
    CHECK_EQ(miyura::ext::find(4, 3)->intro_minor, 2u);
    CHECK_EQ(miyura::ext::find(11, 1)->intro_minor, 2u);
}

TEST(w7d_x11_concave_corner_and_snapshot) {
    const uint32_t F = MIYURA_CHAIN_FLAG_POST_P3_STATIC;
    X11Scene on(true, F), old(false, F);
    Inst I(&on.e->cfg), O(&old.e->cfg);
    if (!I.p || !O.p) return;
    on.warm(I.p);
    old.warm(O.p);
    const Model& m = on.m;
    Output oi(total_nodes(m), total_terminals(m)), oo(total_nodes(m), total_terminals(m));
    Frame f1 = on.frame(1, -0.2f);
    CHECK_EQ(miyura_step(I.p, &f1.in, &oi.out), MIYURA_OK);
    CHECK_EQ(miyura_step(O.p, &f1.in, &oo.out), MIYURA_OK);
    const uint8_t* st = x11_state(I.p);
    CHECK(st != nullptr);
    if (st) {
        float hv;
        std::memcpy(&hv, st + 12, 4);
        CHECK(fb(hv) == fb(1.0f));  // 第 1 帧 Z1 后历史有效
    }
    Frame f2 = on.frame(2, 0.0f);
    CHECK_EQ(miyura_step(I.p, &f2.in, &oi.out), MIYURA_OK);
    CHECK_EQ(miyura_step(O.p, &f2.in, &oo.out), MIYURA_OK);
    const MiyuraVec3 pn = oi.pos[1], po = oo.pos[1];
    // 手算：X11 单约束推出到约 (0.14798, -0.01280, 0)；旧路径停在 (0.1, -0.02, 0)，仍在第 1 个球内
    CHECK(near(pn.x, 0.14798f, 1e-4f) && near(pn.y, -0.01280f, 1e-4f));
    // 旧 C4 逐体推出：仍在其中一个球内（同步内反向修正）
    CHECK(inside_sphere(po, 0.1f, -0.03f, 0.05f) || inside_sphere(po, 0.1f, 0.03f, 0.05f));
    // X11：两体之外，且沿第 1 帧侧别（+X 侧）推出
    CHECK(!inside_sphere(pn, 0.1f, -0.03f, 0.05f));
    CHECK(!inside_sphere(pn, 0.1f, 0.03f, 0.05f));
    CHECK(pn.x > 0.1f);
    // 快照分段续跑与不中断序列逐位一致
    Bytes snap(0);
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
    snap.resize(n);
    CHECK_EQ(miyura_save_state(I.p, snap.data(), n), MIYURA_OK);
    Inst J(&on.e->cfg);
    if (!J.p) return;
    CHECK_EQ(miyura_load_state(J.p, snap.data(), n), MIYURA_OK);
    for (uint64_t k = 3; k <= 6; ++k) {
        Frame f = on.frame(k, k % 2 ? 0.005f : 0.0f);
        Output a(total_nodes(m), total_terminals(m)), b(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(I.p, &f.in, &a.out), MIYURA_OK);
        CHECK_EQ(miyura_step(J.p, &f.in, &b.out), MIYURA_OK);
        CHECK(a.bytes() == b.bytes());
    }
    // load_state 核验：槽 fresh != 0、hist_valid 非 {0, 1}、S 区非清洁态，均整块拒收且目标实例不变
    uint8_t* xs = const_cast<uint8_t*>(x11_state(I.p));
    if (!xs) return;
    auto try_load = [&](uint32_t off, uint32_t val) {
        uint32_t keep;
        std::memcpy(&keep, xs + off, 4);
        std::memcpy(xs + off, &val, 4);
        Bytes b(n);
        CHECK_EQ(miyura_save_state(I.p, b.data(), n), MIYURA_OK);
        std::memcpy(xs + off, &keep, 4);
        std::vector<uint8_t> before(J.p->state, J.p->state + J.p->state_bytes);
        const MiyuraStatus st = miyura_load_state(J.p, b.data(), n);
        CHECK(std::memcmp(before.data(), J.p->state, before.size()) == 0);
        return st;
    };
    CHECK_EQ(try_load(16u + 4u, 1u), MIYURA_ERR_INVALID_STATE_BLOB);       // 槽 0 fresh
    CHECK_EQ(try_load(12u, 0x3f000000u), MIYURA_ERR_INVALID_STATE_BLOB);   // hist_valid = 0.5f
    CHECK_EQ(try_load(16u, 1u + (2u << 8)), MIYURA_ERR_INVALID_STATE_BLOB); // ref_code layer 2
    CHECK_EQ(try_load(16u, 1u + 5u), MIYURA_ERR_INVALID_STATE_BLOB);       // ref_code index 越界（主列表只有 2 项）
    CHECK_EQ(try_load(96u + 2u * 52u, 0x3f800000u), MIYURA_ERR_INVALID_STATE_BLOB);  // S 区 p3_in 非清洁
    CHECK_EQ(try_load(96u, 6u), MIYURA_ERR_INVALID_STATE_BLOB);           // 几何块 kind 越界
}

namespace {

// ---- X4 参数块构造----
struct X4Rec {
    uint32_t chain, kind, bone_a, bone_b;
    float pa[3], pb[3];
    float ra, rb, fric, tfric;
    uint32_t flags;
};
struct X4Keep {
    uint32_t chain, collider, flags;
};
struct X4Sec {
    uint32_t chain, node;
    float ax, az;
};
Bytes x4_block(uint32_t V, const std::vector<X4Rec>& recs, const std::vector<X4Keep>& keeps = {},
               const std::vector<X4Sec>& secs = {}, uint32_t r0 = 0, uint32_t r1 = 0) {
    Bytes p;
    auto u32 = [&](uint32_t v) {
        const size_t o = p.size();
        p.resize(o + 4);
        std::memcpy(p.data() + o, &v, 4);
    };
    auto f32 = [&](float v) {
        uint32_t u;
        std::memcpy(&u, &v, 4);
        u32(u);
    };
    u32(0);
    u32(static_cast<uint32_t>(recs.size()));
    u32(V >= 2 ? static_cast<uint32_t>(keeps.size()) : r0);
    u32(V >= 3 ? static_cast<uint32_t>(secs.size()) : r1);
    for (const X4Rec& r : recs) {
        u32(r.chain);
        u32(r.kind);
        u32(r.bone_a);
        u32(r.bone_b);
        for (float f : r.pa) f32(f);
        for (float f : r.pb) f32(f);
        f32(r.ra);
        f32(r.rb);
        f32(r.fric);
        f32(r.tfric);
        u32(r.flags);
    }
    for (const X4Keep& k : keeps) {
        u32(k.chain);
        u32(k.collider);
        u32(k.flags);
    }
    for (const X4Sec& s : secs) {
        u32(s.chain);
        u32(s.node);
        f32(s.ax);
        f32(s.az);
    }
    const uint32_t ss = static_cast<uint32_t>(p.size());
    std::memcpy(p.data(), &ss, 4);
    return p;
}
X4Rec plane_z(float z, float margin) {  // 世界绑定平面：参考点 (0, 0, z)、法向 +Z
    return X4Rec{0, 4, MIYURA_BONE_ID_NONE, MIYURA_BONE_ID_NONE, {0.0f, 0.0f, z}, {0.0f, 0.0f, 1.0f}, margin, 0.0f, 1.0f, 0.0f, 0};
}

// 2 节点链沿 +X 伸出（根在原点、节点 1 在 (0.1, 0, 0)、r_1 = 0.01），单链顺序管线，无重力 / 刚度 / 阻尼，无核心碰撞体
struct X4Scene {
    Model m;
    Bytes params;
    MiyuraExtensionSelection sel{};
    X4Scene(uint32_t V, Bytes blk) : params(std::move(blk)) {
        m = hanging_chain(2, 0.1f);
        MiyuraChainDesc& ch = m.chains[0];
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        m.nodes[0][0].collision_radius = 0.01f;
        m.finalize();
        sel = MiyuraExtensionSelection{sizeof(MiyuraExtensionSelection), 4u, V, static_cast<uint32_t>(params.size()),
                                       params.data()};
        m.cfg.extension_count = 1;
        m.cfg.extensions = &sel;
    }
    // 初始姿态（0 轮预热）后连续 n 帧，返回每帧输出字节与最后一帧节点 1 位置
    std::vector<Bytes> run(uint32_t n, MiyuraVec3* last = nullptr) {
        std::vector<Bytes> outs;
        Inst I(&m.cfg);
        if (!I.p) return outs;
        Frame f0 = make_frame(m, 1, 1.0f);
        MiyuraWarmupInput w{};
        w.struct_size = sizeof w;
        w.external_parent_count = f0.in.external_parent_count;
        w.chain_count = f0.in.chain_count;
        w.external_parent_transforms = f0.in.external_parent_transforms;
        w.chains = f0.in.chains;
        CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
        for (uint32_t k = 1; k <= n; ++k) {
            Frame f = make_frame(m, k, 1.0f);
            Output o(total_nodes(m), total_terminals(m));
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
            outs.push_back(o.bytes());
            if (last) *last = o.pos[1];
        }
        return outs;
    }
};

uint32_t x4_code(uint32_t V, const Bytes& blk, bool with_x7 = false) {
    X4Scene s(V, blk);
    std::vector<MiyuraExtensionSelection> sels(1, s.sel);
    Bytes x7;
    if (with_x7) {  // X7 全部非根节点各一条（锥角关闭）
        const uint32_t T = 1;
        x7.assign(12 + 20 * T, 0);
        const uint32_t ss = static_cast<uint32_t>(x7.size());
        std::memcpy(x7.data(), &ss, 4);
        std::memcpy(x7.data() + 4, &T, 4);
        const float off = -1.0f;
        std::memcpy(x7.data() + 12 + 8, &off, 4);
        std::memcpy(x7.data() + 12 + 12, &off, 4);
        sels.push_back(MiyuraExtensionSelection{sizeof(MiyuraExtensionSelection), 7u, 1u, ss, x7.data()});
    }
    s.m.cfg.extension_count = static_cast<uint32_t>(sels.size());
    s.m.cfg.extensions = sels.data();
    MiyuraErrorDetail d = vdetail(&s.m.cfg);
    return d.status == MIYURA_OK ? 0u : (d.field_code & 0xFFFFu) | (static_cast<uint32_t>(d.status) << 16);
}

}  // namespace

// ================================================================ 校验次序与字段码
TEST(w7d_x4_v2_v3_validation_codes) {
    const uint32_t U = 4u << 16, A = 5u << 16, T = 8u << 16, D = 6u << 16;
    const X4Rec pl = plane_z(0.0f, 0.0f);
    X4Rec sph = pl;
    sph.kind = 2;
    sph.pb[2] = 0.0f;
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 0, 3}})), 0u);
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {{0, 0, 3}}, {{0, 1, 0.01f, 0.02f}})), 0u);
    CHECK_EQ(x4_code(1, x4_block(1, {pl}, {}, {}, 1, 0)), U | 0x0020u);  // 版本 1 reserved0
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {}, {}, 0, 1)), U | 0x0020u);  // 版本 2 reserved1 仍为保留字段
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 0, 4}})), U | 0x0060u);
    CHECK_EQ(x4_code(2, x4_block(2, {pl, pl}, {{0, 0, 1}, {0, 1, 1}})), A | 0x0061u);
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 1, 1}})), T | 0x0062u);
    CHECK_EQ(x4_code(2, x4_block(2, {sph}, {{0, 0, 1}})), A | 0x0063u);
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 0, 1}}), true), A | 0x0064u);
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 0, 2}}), true), 0u);  // 只开速度历史不与 X7 冲突
    // 层序：flags 未登记位（第 1 层）先于 collider 越界（第 3 层）
    CHECK_EQ(x4_code(2, x4_block(2, {pl}, {{0, 5, 8}})), U | 0x0060u);
    // 版本 3
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {}, {{0, 1, 0.01f, 0.0f}, {0, 1, 0.01f, 0.0f}})), A | 0x0070u);
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {}, {{0, 2, 0.01f, 0.0f}})), T | 0x0071u);
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {}, {{0, 0, 0.01f, 0.0f}})), T | 0x0071u);
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {}, {{0, 1, -0.0f, 0.0f}})), D | 0x0072u);
    CHECK_EQ(x4_code(3, x4_block(3, {pl}, {}, {{0, 1, 0.0f, std::nanf("")}})), D | 0x0073u);
}

// ================================================================：中性
TEST(w7d_x4_v2_v3_neutral_bitwise) {
    const X4Rec pl = plane_z(0.0f, 0.005f);
    const auto v1 = X4Scene(1, x4_block(1, {pl})).run(4);
    CHECK_EQ(v1.size(), 4u);
    CHECK(X4Scene(2, x4_block(2, {pl})).run(4) == v1);                    // keep_count == 0
    CHECK(X4Scene(2, x4_block(2, {pl}, {{0, 0, 0}})).run(4) == v1);       // 保持记录 flags == 0
    CHECK(X4Scene(3, x4_block(3, {pl})).run(4) == v1);                    // 版本 3 且 section_count == 0
    CHECK(X4Scene(3, x4_block(3, {pl}, {{0, 0, 0}})).run(4) == v1);
}

// ================================================================：截面支撑（验收 1、2）
TEST(w7d_x4_v3_section_support) {
    // 节点标架：骨轴 +X、局部 Z = 世界 +Z；平面法向 +Z 时支撑 = radius_a + a_z（a_z = 0.104 > r_p = 0.01）
    MiyuraVec3 pz{}, p2{}, pr{};
    X4Scene(3, x4_block(3, {plane_z(0.0f, 0.0f)}, {}, {{0, 1, 0.019f, 0.104f}})).run(1, &pz);
    CHECK(near(pz.z, 0.104f, 1e-6f));
    X4Scene(2, x4_block(2, {plane_z(0.0f, 0.0f)})).run(1, &p2);
    CHECK(near(p2.z, 0.01f, 1e-6f));  // 无截面：r_p + radius_a
    // 节点半径大于两半轴：与版本 2 逐位相同
    CHECK(X4Scene(3, x4_block(3, {plane_z(0.0f, 0.0f)}, {}, {{0, 1, 0.002f, 0.003f}})).run(2, &pr) ==
          X4Scene(2, x4_block(2, {plane_z(0.0f, 0.0f)})).run(2));
}

// ================================================================ 方向改选（验收 1；复核未改）
TEST(w7d_x4_geom_keep_select_cases) {
    using miyura::ext::x4_geom_keep_select;
    using miyura::cos_f32;
    using miyura::sin_f32;
    // 平面法向世界 +Y、参考点原点、s = 0.1；前驱在 y = -0.5、L = 1 → τ = 0.6。M_cur 为平移（无旋转），n_l = n_w。
    const V3 nl{0.0f, 1.0f, 0.0f};
    auto u_of = [](uint8_t axis, const float t[2]) {
        const float c0 = cos_f32(t[0]), s0 = sin_f32(t[0]), c1 = cos_f32(t[1]), s1 = sin_f32(t[1]);
        return axis == 0 ? V3{c0 * c1, c0 * s1, -s0} : V3{c0 * c1, s1, (-s0) * c1};
    };
    {  // (a) 角盒全开：高度 >= 0.1、段长不变、角度在盒内，且离原方向最近（只转到恰好满足）
        const float thc[2] = {0.0f, 0.0f}, bmin[2] = {-3.0f, -3.0f}, bmax[2] = {3.0f, 3.0f};
        float th[2];
        CHECK(x4_geom_keep_select(0, thc, bmin, bmax, nl, 0.6f, th));
        const V3 u = u_of(0, th);
        CHECK(-0.5f + u.y >= 0.1f - 2.4e-7f);
        CHECK(u.y < 0.6f + 1e-5f);
        CHECK(th[0] >= bmin[0] && th[0] <= bmax[0] && th[1] >= bmin[1] && th[1] <= bmax[1]);
    }
    {  // (b) 仰角锁为 0（axis 1 的仰角为 θ1）：放宽角盒，高度恰为 0.1
        const float thc[2] = {0.0f, 0.0f}, bmin[2] = {-3.0f, 0.0f}, bmax[2] = {3.0f, 0.0f};
        float th[2];
        CHECK(x4_geom_keep_select(1, thc, bmin, bmax, nl, 0.6f, th));
        const V3 u = u_of(1, th);
        CHECK(near(-0.5f + u.y, 0.1f, 1e-6f));
        CHECK(near(len2(u), 1.0f, 1e-6f));
    }
    {  // (c) 前驱降到 y = -2.0（τ = 2.1）：方向为平面法向，写回高度 -1.0（实际位置）
        const float thc[2] = {0.0f, 0.0f}, bmin[2] = {-3.0f, -3.0f}, bmax[2] = {3.0f, 3.0f};
        float th[2];
        CHECK(x4_geom_keep_select(0, thc, bmin, bmax, nl, 2.1f, th));
        const V3 u = u_of(0, th);
        CHECK(near(-2.0f + u.y, -1.0f, 1e-6f));
    }
    {  // 不触发：候选方向已在支撑高度之上
        const float thc[2] = {0.0f, 1.5f}, bmin[2] = {-3.0f, -3.0f}, bmax[2] = {3.0f, 3.0f};
        float th[2];
        CHECK(!x4_geom_keep_select(0, thc, bmin, bmax, nl, 0.6f, th));
    }
}

// ================================================================ 接入：触地链的几何保持与速度历史（复核未改）
TEST(w7d_x4_v2_geom_keep_and_vel_history_integration) {
    // 2 节点链沿 +X，平面 z = 0（裕量 0）；铰链把仰角 θ0 锁在 0.3（骨段朝下 0.3 rad），盒形夹紧写回会把节点压到平面以下。
    // 几何保持开：写回后节点不低于支撑高度（r_p + radius_a = 0.01）；关闭时约在 -0.0296。
    // 速度历史开：写回造成的法向位移超过门限，存储速度的法向分量被清掉；关闭时为向下速度。
    float z_off = 0.0f, vz_off = 0.0f;
    for (uint32_t flags : {0u, 1u, 2u, 3u}) {
        X4Scene s(2, x4_block(2, {plane_z(0.0f, 0.0f)}, {{0, 0, flags}}));
        s.m.nodes[0][0].hinge_min[0] = 0.3f;
        s.m.nodes[0][0].hinge_max[0] = 0.3f;
        s.m.finalize();
        s.m.cfg.extension_count = 1;
        s.m.cfg.extensions = &s.sel;
        Inst I(&s.m.cfg);
        if (!I.p) return;
        Frame f0 = make_frame(s.m, 1, 1.0f);
        MiyuraWarmupInput w{};
        w.struct_size = sizeof w;
        w.external_parent_count = f0.in.external_parent_count;
        w.chain_count = f0.in.chain_count;
        w.external_parent_transforms = f0.in.external_parent_transforms;
        w.chains = f0.in.chains;
        CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, V3{0.1f, 0.0f, 0.01f}, V3{0.1f, 0.0f, 0.05f},
                                                V3{0.0f, 0.0f, -0.04f}),
                 MIYURA_OK);
        for (uint64_t k = 1; k <= 3; ++k) {
            Frame f = make_frame(s.m, k, 1.0f);
            Output o(total_nodes(s.m), total_terminals(s.m));
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
            if (flags & 1u) CHECK(o.pos[1].z >= 0.01f - 1e-6f);
            if (flags == 0u) z_off = o.pos[1].z;
            if (k == 1) {  // 第 1 帧：写回位移最大（之后进入稳态、速度本就为零）
                const miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
                if (flags == 0u) vz_off = S.v[1].z;
                if (flags == 2u) CHECK(near(S.v[1].z, 0.0f, 1e-6f));
            }
        }
    }
    CHECK(z_off < 0.0f);     // 对照：未保持时被夹紧写回压到平面以下
    CHECK(vz_off < -1e-3f);  // 对照：未清速度历史时留下向下速度
}

// ================================================================ 行为档案 2
namespace {

// 档案 2 的单链：节点 1 在远处（首段静长 10，长度约束不触发），无重力 / 刚度；retention_k 每链显式给出
struct P2Scene {
    Model m;
    std::unique_ptr<Ex> e;
    P2Scene(uint32_t k, uint32_t profile = MIYURA_PROFILE_VERSION_2) {
        m = hanging_chain(2, 10.0f);
        MiyuraChainDesc& ch = m.chains[0];
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        m.finalize();
        e.reset(new Ex(m));
        e->chains[0].retention_k = k;
        e->cfg.profile_version = profile;
    }
};

V3 p2_step_disp(uint32_t k, float h, V3 v0) {
    P2Scene s(k);
    Inst I(&s.e->cfg);
    if (!I.p) return V3{};
    Frame f0 = make_frame(s.m, 1, h);
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
    w.external_parent_count = f0.in.external_parent_count;
    w.chain_count = f0.in.chain_count;
    w.external_parent_transforms = f0.in.external_parent_transforms;
    w.chains = f0.in.chains;
    CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
    const miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    const V3 p0 = S.p[1];
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, p0, p0, v0), MIYURA_OK);
    Output o(total_nodes(s.m), total_terminals(s.m));
    CHECK_EQ(miyura_step(I.p, &f0.in, &o.out), MIYURA_OK);
    return V3{o.pos[1].x - p0.x, o.pos[1].y - p0.y, o.pos[1].z - p0.z};
}

}  // namespace

TEST(w7d_p2_retention_table) {
    uint8_t d[32];
    miyura::sha256(miyura::kRetentionBits, sizeof miyura::kRetentionBits, d);
    static const uint8_t want[32] = {0xB8, 0x03, 0x8A, 0xE2, 0x40, 0xC8, 0x08, 0xA0, 0xEB, 0x87, 0x92,
                                     0x4E, 0x99, 0xE1, 0x35, 0x2F, 0x3D, 0xC2, 0xD4, 0x4D, 0xC7, 0xF6,
                                     0x23, 0xD4, 0x88, 0xBD, 0x36, 0x71, 0xB2, 0x8E, 0x23, 0xB2};
    CHECK(std::memcmp(d, want, 32) == 0);
    auto T = [](uint32_t k, uint32_t j) { return fb(miyura::retention_rho(k, static_cast<float>(j) / 16.0f)); };
    CHECK_EQ(T(64, 8), 0x3f000000u);
    CHECK_EQ(T(1, 1), 0x3f3504f3u);
    CHECK_EQ(T(128, 8), 0x3f3504f3u);
    CHECK_EQ(T(1, 16), 0x3b800000u);
    CHECK_EQ(T(192, 4), 0x3f6e3c1fu);
    CHECK_EQ(T(255, 1), 0x3f7feff8u);
    for (uint32_t j = 1; j <= 16; ++j) CHECK_EQ(T(256, j), 0x3f800000u);
    for (uint32_t k = 1; k <= 256; ++k) CHECK_EQ(T(k, 16), fb(static_cast<float>(k) / 256.0f));
    // 验收 2：ρ_ref = 0.25（k = 64）、h = 0.5 → ρ_h = 0.5
    CHECK_EQ(fb(miyura::retention_rho(64, 0.5f)), fb(0.5f));
}

TEST(w7d_p2_free_displacement_caps) {
    // 节点在 (0, -10, 0)、首段静长 10；自由位移 dz 沿 +Z 之后，前驱距离限幅（几何修正，不受 D 约束）把节点拉回半径 10：
    // z = 10 · dz / sqrt(100 + dz²)。故比较的是“先按 D 限幅、再投影”的结果。
    auto proj = [](double dz) { return static_cast<float>(10.0 * dz / std::sqrt(100.0 + dz * dz)); };
    // 验收 3：自由速度达到 V（k = 256 不衰减）：h = 1 时自由位移被 D 限为 0.1（未限幅则为 0.2）；h = 0.25 时为 0.05
    const V3 d1 = p2_step_disp(256, 1.0f, V3{0.0f, 0.0f, 0.2f});
    CHECK(near(d1.z, proj(0.1), 2e-6f));
    const V3 dq = p2_step_disp(256, 0.25f, V3{0.0f, 0.0f, 0.2f});
    CHECK(near(dq.z, proj(0.05), 2e-6f));
    // 超过 V 的存储速度先被 clip_V 限到 0.2：h = 0.25 时仍为 0.05
    const V3 dv = p2_step_disp(256, 0.25f, V3{0.0f, 0.0f, 0.5f});
    CHECK(near(dv.z, proj(0.05), 2e-6f));
    // 阻尼只由 ρ_h：k = 64、h = 0.5 → ρ = 0.5，位移 = h · (ρ · v) = 0.5 · 0.05 = 0.025
    const V3 dr = p2_step_disp(64, 0.5f, V3{0.0f, 0.0f, 0.1f});
    CHECK(near(dr.z, proj(0.025), 2e-6f));
}

TEST(w7d_p2_step_domain_and_config) {
    P2Scene s(128);
    Inst I(&s.e->cfg);
    if (!I.p) return;
    auto step = [&](float dt, uint64_t idx) {
        Frame f = make_frame(s.m, idx, dt);
        Output o(total_nodes(s.m), total_terminals(s.m));
        return miyura_step(I.p, &f.in, &o.out);
    };
    CHECK_EQ(step(0.0625f, 1), MIYURA_OK);
    CHECK_EQ(step(std::nextafter(0.0625f, 1.0f), 2), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(step(1.0625f, 2), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(step(2.5f, 2), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(step(-0.0f, 2), MIYURA_OK);  // -0.0f 先规范为 +0.0f，按零步长接受
    CHECK_EQ(step(1.0f, 3), MIYURA_OK);
    // 档案 1 不受影响
    {
        P2Scene q(0, MIYURA_PROFILE_VERSION_1);
        Inst J(&q.e->cfg);
        if (!J.p) return;
        Frame f = make_frame(q.m, 1, 0.3f);
        Output o(total_nodes(q.m), total_terminals(q.m));
        CHECK_EQ(miyura_step(J.p, &f.in, &o.out), MIYURA_OK);
    }
    // 时间适配层：策略 2 的固定子步须在栅格上；策略 3 不属定义域
    {
        P2Scene q(128);
        MiyuraTimeAdapterConfig& t = q.e->cfg.time_adapter;
        t.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        t.ref_frame_rate_hz = 30.0f;
        t.fixed_step_ref_frames = 0.3f;
        t.max_substeps = 4;
        MiyuraErrorDetail d = vdetail(&q.e->cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(d.field_code, MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES);
        t.fixed_step_ref_frames = 0.5f;
        CHECK_EQ(vdetail(&q.e->cfg).status, MIYURA_OK);
        t.policy = MIYURA_TIME_POLICY_VARIABLE_DIRECT;
        t.fixed_step_ref_frames = 0.0f;
        t.max_substeps = 1;
        t.max_variable_step_ref_frames = 1.0f;
        d = vdetail(&q.e->cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(d.field_code, MIYURA_FIELD_TA_POLICY);
    }
    // retention_k：缺省 0 与越界在档案 2 下为 ⑨(f) INVALID_DOMAIN（0x0428）；struct_size < 200 读作 0
    for (uint32_t bad : {0u, 257u}) {
        P2Scene q(bad);
        MiyuraErrorDetail d = vdetail(&q.e->cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(d.field_code, MIYURA_FIELD_CHAIN_RETENTION_K);
    }
    {
        P2Scene q(128);
        q.m.cfg.profile_version = MIYURA_PROFILE_VERSION_2;  // 152 字节链描述
        CHECK_EQ(vdetail(&q.m.cfg).status, MIYURA_ERR_INVALID_DOMAIN);
    }
    // air_resistance 在档案 2 下照常校验、不参与计算：非零合法
    {
        P2Scene q(128);
        q.e->chains[0].base.air_resistance = 0.7f;
        CHECK_EQ(vdetail(&q.e->cfg).status, MIYURA_OK);
        q.e->chains[0].base.air_resistance = 1.5f;
        CHECK_EQ(vdetail(&q.e->cfg).status, MIYURA_ERR_INVALID_DOMAIN);
    }
}

TEST(w7d_p2_extension_applicability) {
    // X1、X2、X3、X6、X8、X10 在档案 2 下 ③ UNSUPPORTED_VERSION；X4、X5、X7、X9、X11 适用
    for (uint32_t id : {1u, 2u, 3u, 6u, 8u, 10u}) {
        const miyura::ext::ExtDescriptor* d = miyura::ext::find(id, 1u);
        CHECK(d != nullptr && d->profile_mask == 1u);
    }
    for (uint32_t id : {4u, 5u, 7u, 9u, 11u}) {
        const miyura::ext::ExtDescriptor* d = miyura::ext::find(id, 1u);
        CHECK(d != nullptr && d->profile_mask == 3u);
    }
    P2Scene q(128);
    Bytes x1(4 + 0);
    const uint32_t sz = 4;
    std::memcpy(x1.data(), &sz, 4);
    MiyuraExtensionSelection sel{sizeof(MiyuraExtensionSelection), 1u, 1u, 4u, x1.data()};
    q.e->cfg.extension_count = 1;
    q.e->cfg.extensions = &sel;
    MiyuraErrorDetail d = vdetail(&q.e->cfg);
    CHECK_EQ(d.status, MIYURA_ERR_UNSUPPORTED_VERSION);
    CHECK_EQ(d.field_code, MIYURA_FIELD_EXT_PROFILE_MISMATCH);
}

TEST(w7d_p2_warmup_and_damping_monotone) {
    // 单链顺序预热步长恒为 1.0f；稳定性第 (4) 条：无力无约束的单节点速度模单调不增、不变号
    P2Scene s(1);
    Inst I(&s.e->cfg);
    if (!I.p) return;
    Frame f0 = make_frame(s.m, 1, 1.0f);
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
    w.external_parent_count = f0.in.external_parent_count;
    w.chain_count = f0.in.chain_count;
    w.external_parent_transforms = f0.in.external_parent_transforms;
    w.chains = f0.in.chains;
    CHECK_EQ(miyura_warmup(I.p, &w, 3, nullptr), MIYURA_OK);
    miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    CHECK_EQ(fb(S.warm_dt[0]), fb(1.0f));
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, S.p[1], S.p[1], V3{0.0f, 0.0f, 0.15f}), MIYURA_OK);
    float prev = 0.15f;
    for (uint64_t k = 1; k <= 6; ++k) {
        Frame f = make_frame(s.m, k, (k % 2) ? 0.0625f : 1.0f);
        Output o(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        S = miyura::make_state_view(I.p->layout, I.p->state);
        CHECK(S.v[1].z >= 0.0f);
        CHECK(S.v[1].z <= prev);
        prev = S.v[1].z;
    }
}

TEST(w7d_p2_model_digest_rtnk) {
    P2Scene a(64), b(65);
    uint8_t da[32], db[32];
    CHECK_EQ(miyura_compute_model_digest(&a.e->desc, MIYURA_PROFILE_VERSION_2, da), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&b.e->desc, MIYURA_PROFILE_VERSION_2, db), MIYURA_OK);
    CHECK(std::memcmp(da, db, 32) != 0);  // RTNK 尾段区分 retention_k
    // 档案 1 下 retention_k 非零按 ⑨(d) 拒收
    CHECK_EQ(miyura_compute_model_digest(&a.e->desc, MIYURA_PROFILE_VERSION_1, da), MIYURA_ERR_INVALID_ARGUMENT);
}

// ================================================================ 与 X4 第 2 版 H2 同链（第 2 项验收 3）
namespace {
// X4Scene 的链（θ0 锁在 0.3，骨段朝下）加一个本链静态球体；flags 为链标志位；返回一帧后的节点 1 位置
MiyuraVec3 h2_hy_run(float plane_z_at, uint32_t keep_flags, uint32_t chain_flags, bool group, const MiyuraVec3* sphere,
                     float sphere_r) {
    X4Scene s(2, x4_block(2, {plane_z(plane_z_at, 0.0f)}, {{0, 0, keep_flags}}));
    s.m.nodes[0][0].hinge_min[0] = 0.3f;
    s.m.nodes[0][0].hinge_max[0] = 0.3f;
    if (group) s.m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    if (sphere) s.m.prim[0].push_back(ssphere(sphere_r, *sphere));
    s.m.finalize();
    s.m.cfg.extension_count = 1;
    s.m.cfg.extensions = &s.sel;
    Ex e(s.m);
    e.chains[0].flags = chain_flags;
    Inst I(&e.cfg);
    if (!I.p) return MiyuraVec3{};
    Frame f0 = make_frame(s.m, 1, 1.0f);
    if (sphere) {
        f0.bones.assign(1, bone_at(0.0f, 0.0f, 0.0f));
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
    CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, V3{0.1f, 0.0f, 0.01f}, V3{0.1f, 0.0f, 0.01f}, V3{}), MIYURA_OK);
    Frame f = make_frame(s.m, 1, 1.0f);
    if (sphere) f.bones.assign(1, bone_at(0.0f, 0.0f, 0.0f));
    f.finalize();
    Output o(total_nodes(s.m), total_terminals(s.m));
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    return o.pos[1];
}
float dist3(MiyuraVec3 a, MiyuraVec3 b) {
    const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
bool same3(MiyuraVec3 a, MiyuraVec3 b) { return fb(a.x) == fb(b.x) && fb(a.y) == fb(b.y) && fb(a.z) == fb(b.z); }
}  // namespace

TEST(w7e_s3c9_with_x4_h2_same_chain) {
    const uint32_t HY = MIYURA_CHAIN_FLAG_HINGE_YIELD;
    for (bool group : {false, true}) {
        // (1) 平面由 H2 处理的节点不再二分：球心放在 H2 的结果位置上，开关 HINGE_YIELD 结果逐位相同且仍在球内
        const MiyuraVec3 h2pos = h2_hy_run(0.0f, 1u, 0u, group, nullptr, 0.0f);
        CHECK(h2pos.z >= 0.01f - 1e-6f);
        const float rs = 0.005f, Rsum = 0.01f + rs;
        const MiyuraVec3 a = h2_hy_run(0.0f, 1u, 0u, group, &h2pos, rs);
        const MiyuraVec3 b = h2_hy_run(0.0f, 1u, HY, group, &h2pos, rs);
        CHECK(same3(a, b));
        CHECK(dist3(b, h2pos) < Rsum);
        // (2) 平面以外的球体由本标志处理：平面远在下方（H2 不改选），球心放在盒形夹紧后的位置
        // 球心比夹紧后的位置低 4 mm（避开球心死区）
        const MiyuraVec3 clamp_pos{0.1f * std::cos(0.3f), 0.0f, -0.1f * std::sin(0.3f) - 0.004f};
        const MiyuraVec3 c = h2_hy_run(-10.0f, 1u, 0u, group, &clamp_pos, rs);
        const MiyuraVec3 d = h2_hy_run(-10.0f, 1u, HY, group, &clamp_pos, rs);
        CHECK(dist3(c, clamp_pos) < Rsum);          // 对照：夹紧写回落在球内
        CHECK(dist3(d, clamp_pos) >= Rsum - 1e-6f);  // 让步后不穿入
        CHECK(near(dist3(d, MiyuraVec3{0.0f, 0.0f, 0.0f}), 0.1f, 1e-6f));  // 段长不让
    }
}

// ================================================================ 族 5（X4 碰撞体）与码 14 / 15
TEST(w7e_diag_x4_family) {
    // 平面 z = 0、θ0 锁在 0.3（骨段朝下）：几何保持关时盒形写回把节点压到平面以下 → 族 5 违例、最后改写者 14（不在 {6, 8, 15}）计冲突；
    // 几何保持开时 H2 改选写回（码 15）使节点留在平面上 → 族 5 不违例
    for (uint32_t keep : {0u, 1u}) {
        X4Scene s(2, x4_block(2, {plane_z(0.0f, 0.0f)}, {{0, 0, keep}}));
        s.m.nodes[0][0].hinge_min[0] = 0.3f;
        s.m.nodes[0][0].hinge_max[0] = 0.3f;
        s.m.finalize();
        s.m.cfg.extension_count = 1;
        s.m.cfg.extensions = &s.sel;
        s.m.cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
        Inst I(&s.m.cfg);
        if (!I.p) return;
        Frame f0 = make_frame(s.m, 1, 1.0f);
        MiyuraWarmupInput w{};
        w.struct_size = sizeof w;
        w.external_parent_count = f0.in.external_parent_count;
        w.chain_count = f0.in.chain_count;
        w.external_parent_transforms = f0.in.external_parent_transforms;
        w.chains = f0.in.chains;
        CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
        CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, V3{0.1f, 0.0f, 0.01f}, V3{0.1f, 0.0f, 0.01f}, V3{}), MIYURA_OK);
        Frame f = make_frame(s.m, 1, 1.0f);
        Output o(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        MiyuraFrameStats st{};
        st.struct_size = sizeof st;
        CHECK_EQ(miyura_read_frame_stats(I.p, 0, &st), MIYURA_OK);
        CHECK(st.residual_mask & (1u << 5));
        if (keep == 0u) {
            CHECK(st.max_residual[5] > 0.01f);
            CHECK_EQ(st.worst_writer[5], 14u);
            CHECK_EQ(st.viol_count[5], 1u);
            CHECK(st.conflict_count >= 1u);
        } else {
            CHECK_EQ(st.viol_count[5], 0u);
            CHECK_EQ(st.worst_writer[5], 15u);
        }
    }
}

// ================================================================：族 5 的截面标架取本子步冻结值
TEST(w7e_diag_x4_section_frame_frozen) {
    // 同上场景（θ0 锁 0.3、几何保持关），节点 1 带截面（a_x = 0.019、a_z = 0.104）。步前矩阵与阶段 E 写出的矩阵不同，
    // 族 5 的支撑须按步前（冻结）矩阵求，而不是按阶段 E 写出后的矩阵求
    X4Scene s(3, x4_block(3, {plane_z(0.0f, 0.0f)}, {}, {{0, 1, 0.019f, 0.104f}}));
    s.m.nodes[0][0].hinge_min[0] = 0.3f;
    s.m.nodes[0][0].hinge_max[0] = 0.3f;
    s.m.finalize();
    s.m.cfg.extension_count = 1;
    s.m.cfg.extensions = &s.sel;
    s.m.cfg.diag_flags = MIYURA_DIAG_RESIDUALS;
    Inst I(&s.m.cfg);
    if (!I.p) return;
    Frame f0 = make_frame(s.m, 1, 1.0f);
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
    w.external_parent_count = f0.in.external_parent_count;
    w.chain_count = f0.in.chain_count;
    w.external_parent_transforms = f0.in.external_parent_transforms;
    w.chains = f0.in.chains;
    CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);
    CHECK_EQ(miyura::test_inject_node_state(I.p, 0, 1, V3{0.1f, 0.0f, 0.01f}, V3{0.1f, 0.0f, 0.01f}, V3{}), MIYURA_OK);
    // 白盒：步前把节点 1 的矩阵置为未旋转标架（X = +X、Z = +Z）；本步阶段 E 会按锁定的 θ0 = 0.3 改写它
    miyura::M4 Mfrozen{};
    Mfrozen.m[0] = Mfrozen.m[5] = Mfrozen.m[10] = Mfrozen.m[15] = 1.0f;
    Mfrozen.m[3] = 0.1f;
    miyura::make_state_view(I.p->layout, I.p->state).mat_u[1] = Mfrozen;
    Frame f = make_frame(s.m, 1, 1.0f);
    Output o(total_nodes(s.m), total_terminals(s.m));
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    const miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    const miyura::M4 Mafter = S.mat_u[1];
    const float z = S.p[1].z;
    auto support = [](const miyura::M4& M) {  // R = radius_a + max(r_p, s_sec)，法向 +Z、radius_a = 0、r_p = 0.01
        const float nx = M.m[8], nz = M.m[10];
        const float sx = 0.019f * nx, sz = 0.104f * nz;
        const float ss = std::sqrt((sx * sx) + (sz * sz));
        return 0.01f >= ss ? 0.01f : ss;
    };
    const float r_frozen = support(Mfrozen) - z, r_after = support(Mafter) - z;
    CHECK(std::fabs(r_frozen - r_after) > 1e-3f);  // 两种取法可区分
    MiyuraFrameStats st{};
    st.struct_size = sizeof st;
    CHECK_EQ(miyura_read_frame_stats(I.p, 0, &st), MIYURA_OK);
    CHECK(st.residual_mask & (1u << 5));
    CHECK(near(st.max_residual[5], r_frozen, 2e-6f));
}

TFW_MAIN()
