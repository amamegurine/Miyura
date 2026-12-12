// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M7：模型摘要与配置摘要的逐字节验收（核心部分），以及摘要 / 查询入口的校验次序
// （的 ② 先 ③ 处置）。
// 期望值全部由本文件按规格编码表独立手写字节流，再用 SHA-256 求得；不调用核心内部的编码函数。
#include <cmath>
#include <cstdio>
#include <cstring>
#include <set>
#include <string>
#include <vector>

#include "core/myr_sha256.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

// 按编号 / 版本升序（X4 有版本 1/2/3，同编号按版本严格升序）
static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace tu;

namespace {

using Bytes = std::vector<uint8_t>;
using Digest = std::vector<uint8_t>;  // 32 字节

// ---------------------------------------------------------------- 字节流写入器（小端）
struct W {
    Bytes b;
    void u8(uint8_t v) { b.push_back(v); }
    void u32(uint32_t v) {
        for (int i = 0; i < 4; ++i) b.push_back(static_cast<uint8_t>((v >> (8 * i)) & 0xFFu));
    }
    void i32(int32_t v) { u32(static_cast<uint32_t>(v)); }
    void f32(float v) { u32(tfw::fbits(v)); }
    void f3(const MiyuraVec3& v) {
        f32(v.x);
        f32(v.y);
        f32(v.z);
    }
    void ascii(const char* s) {
        for (; *s; ++s) b.push_back(static_cast<uint8_t>(*s));
    }
};

Digest sha(const Bytes& b) {
    Digest d(32);
    miyura::sha256(b.data(), b.size(), d.data());
    return d;
}

void put_ref(W& w, const MiyuraNodeRef& r) {
    w.u32(r.chain_index);
    w.u32(r.node_index);
    w.u8(r.is_terminal);
}

void put_collider(W& w, const MiyuraStaticCollider& s) {
    w.u32(s.type);
    w.u32(s.bone_id_a);
    w.u32(s.bone_id_b);
    w.f32(s.radius);
    w.f3(s.point_a);
    w.f3(s.point_b);
}

// 逐链交错字节流
Bytes encode_model(const Model& m, uint32_t profile_version = 1) {
    W w;
    w.ascii("SOYOGIMD");
    w.u32(1);
    w.u32(profile_version);
    w.u32(static_cast<uint32_t>(m.chains.size()));
    for (size_t c = 0; c < m.chains.size(); ++c) {
        const MiyuraChainDesc& ch = m.chains[c];
        w.u8(ch.has_external_parent);
        if (ch.has_external_parent == 0) put_ref(w, ch.parent_ref);  // 外部父链时省略这 9 字节
        w.u8(ch.collision_mode);
        w.u8(ch.compute_mode);
        w.u8(ch.first_pass_priority);
        w.u8(ch.stage_a_refresh_matrices);
        w.u8(ch.has_terminal_bone);
        w.u32(ch.node_count);
        w.i32(ch.target_chain_index);
        w.f32(ch.root_radius);
        w.f32(ch.terminal_length);
        w.f3(ch.local_root_offset);
        w.f3(ch.base_root_rotation);
        w.f3(ch.init_root_rotation);
        w.f3(ch.directional_force_dir_local);
        w.f32(ch.gravity);
        w.f32(ch.stiffness);
        w.f32(ch.wind_coeff);
        w.f32(ch.chain_friction);
        w.f32(ch.air_resistance);
        w.f32(ch.wetness);
        w.f32(ch.move_cancel);
        for (uint32_t i = 0; i + 1 < ch.node_count; ++i) {
            const MiyuraNodeDesc& nd = m.nodes[c][i];
            w.f32(nd.rest_length);
            w.f32(nd.collision_radius);
            w.f32(nd.weight);
            w.f32(nd.inertia_cancel);
            w.f3(nd.rest_local_target);
            w.f32(nd.directional_force_mag);
            w.f32(nd.directional_force_scale);
            w.f32(nd.hinge_min[0]);
            w.f32(nd.hinge_min[1]);
            w.f32(nd.hinge_max[0]);
            w.f32(nd.hinge_max[1]);
            w.u8(nd.rotation_axis_order);
            const auto& cl = m.comps[c][i];
            w.u32(static_cast<uint32_t>(cl.size()));
            for (const auto& cr : cl) {
                w.u32(cr.chain_index);
                w.u32(cr.node_index);
            }
            w.u8(nd.orient_ref.enabled);
            if (nd.orient_ref.enabled == 1) {
                put_ref(w, nd.orient_ref.target_n);
                put_ref(w, nd.orient_ref.target_u);
                put_ref(w, nd.orient_ref.target_d);
                put_ref(w, nd.orient_ref.target_l);
                put_ref(w, nd.orient_ref.target_r);
                for (int k = 0; k < 16; ++k) w.f32(nd.orient_ref.local_correction.m[k]);
            }
        }
        w.u32(static_cast<uint32_t>(m.prim[c].size()));
        for (const auto& s : m.prim[c]) put_collider(w, s);
        w.u32(static_cast<uint32_t>(m.sec[c].size()));
        for (const auto& s : m.sec[c]) put_collider(w, s);
    }
    return w.b;
}

// 按规格各字段字节数独立推算的流长度（与 encode_model 交叉验证，防止两处同时抄错字段）
size_t expected_stream_len(const Model& m) {
    size_t n = 8 + 4 + 4 + 4;
    for (size_t c = 0; c < m.chains.size(); ++c) {
        const MiyuraChainDesc& ch = m.chains[c];
        n += 1 + (ch.has_external_parent ? 0 : 9);
        n += 5 + 4 + 4 + 4 + 4;       // 五个 uint8、node_count、target_chain_index、root_radius、terminal_length
        n += 4 * 12;                  // 四个三维向量
        n += 7 * 4;                   // gravity .. move_cancel
        for (uint32_t i = 0; i + 1 < ch.node_count; ++i) {
            n += 4 * 4 + 12 + 4 + 4 + 8 + 8 + 1;  // rest_length .. rotation_axis_order
            n += 4 + 8 * m.comps[c][i].size();
            n += 1;
            if (m.nodes[c][i].orient_ref.enabled == 1) n += 5 * 9 + 64;
        }
        n += 4 + 40 * m.prim[c].size();
        n += 4 + 40 * m.sec[c].size();
    }
    return n;
}

Bytes encode_cfg(const MiyuraTimeAdapterConfig& t) {
    W w;
    w.ascii("SOYOGICE");
    w.u32(1);
    w.u32(t.policy);
    w.f32(t.ref_frame_rate_hz);
    w.f32(t.fixed_step_ref_frames);
    w.u32(t.max_substeps);
    w.f32(t.max_variable_step_ref_frames);
    w.f32(t.teleport_distance_threshold);
    w.f32(t.teleport_angle_threshold_rad);
    w.u32(0);  // 参考档案 v1 无扩展
    return w.b;
}

// ---------------------------------------------------------------- 核心入口封装
Digest api_digest(const MiyuraModelDesc* d, MiyuraStatus* st = nullptr) {
    Digest out(32, 0xA5);
    MiyuraStatus s = miyura_compute_model_digest(d, MIYURA_PROFILE_VERSION_1, out.data());
    if (st) *st = s;
    else CHECK_EQ(s, MIYURA_OK);
    return out;
}

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(Model& m) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
    }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

Bytes save(const MiyuraInstance* inst) {
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(inst, &n), MIYURA_OK);
    Bytes b(n, 0xEE);
    CHECK_EQ(miyura_save_state(inst, b.data(), n), MIYURA_OK);
    return b;
}

bool slice_eq(const Bytes& b, size_t off, const Bytes& want) {
    if (b.size() < off + want.size()) return false;
    return std::memcmp(b.data() + off, want.data(), want.size()) == 0;
}

float ulp_up(float f) { return tfw::ffrom(tfw::fbits(f) + 1u); }

// ---------------------------------------------------------------- 三个模型
// (a) 单链默认模型（取若干非默认值使字节流非平凡）
Model model_a() {
    Model m = hanging_chain(5, 0.1f);
    m.chains[0].wind_coeff = 0.25f;
    m.chains[0].directional_force_dir_local = {0.0f, 1.0f, 0.0f};
    m.chains[0].init_root_rotation = {0.1f, -0.2f, 0.3f};
    m.chains[0].local_root_offset = {0.01f, 0.02f, -0.03f};
    m.nodes[0][1].directional_force_mag = 0.5f;
    m.nodes[0][1].directional_force_scale = 1.5f;
    m.nodes[0][2].rotation_axis_order = MIYURA_AXIS_ORDER_YZ;
    m.nodes[0][2].inertia_cancel = 0.3f;
    m.nodes[0][3].weight = 2.0f;
    m.nodes[0][3].hinge_min[1] = -1.25f;
    m.nodes[0][3].hinge_max[0] = 0.75f;
    m.finalize();
    return m;
}

// (b) 两链；链 1 依附链 0 的终端骨骼；含静态主 / 二级碰撞体（球、胶囊、平面、盒）
Model model_b() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.08f);
    m.chains[0].has_terminal_bone = 1;
    m.chains[0].terminal_length = 0.05f;
    m.chains[1].has_external_parent = 0;
    m.chains[1].parent_ref = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
    m.chains[1].gravity = 0.006f;
    m.chains[1].root_radius = 0.015f;
    m.prim[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1, MIYURA_BONE_ID_NONE, 0.04f, {0.02f, 0.9f, 0.0f}, {0, 0, 0}});
    m.prim[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 1, 2, 0.03f, {0.0f, 0.8f, 0.03f}, {0.0f, 0.7f, 0.03f}});
    m.prim[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_PLANE, 3, MIYURA_BONE_ID_NONE, 0.0f, {-0.1f, 0.0f, -0.1f}, {0.0f, 1.0f, 0.0f}});
    m.prim[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_BOX, 4, MIYURA_BONE_ID_NONE, 0.01f, {-0.1f, 0.0f, -0.1f}, {0.1f, 0.2f, 0.1f}});
    m.sec[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 5, MIYURA_BONE_ID_NONE, 0.2f, {0.0f, 0.1f, 0.0f}, {0, 0, 0}});
    m.sec[0].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_PLANE, 3, MIYURA_BONE_ID_NONE, 0.0f, {0.0f, -0.5f, 0.0f}, {0.0f, 1.0f, 0.0f}});
    m.prim[1].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 2, 6, 0.02f, {0.0f, 0.1f, 0.0f}, {0.0f, 0.3f, 0.0f}});
    m.sec[1].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_BOX, 4, MIYURA_BONE_ID_NONE, 0.0f, {-1.0f, -1.0f, -1.0f}, {1.0f, 1.0f, 1.0f}});
    m.finalize();
    return m;
}

// (c) 三链群组：同伴引用、朝向参考（非单位 local_correction）、target_chain_index >= 0
Model model_c() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.12f);
    m.add_chain(3, 0.09f);
    for (auto& ch : m.chains) ch.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.chains[0].has_terminal_bone = 1;
    m.chains[0].terminal_length = 0.04f;
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;
    m.chains[1].has_external_parent = 0;
    m.chains[1].parent_ref = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
    m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[1].target_chain_index = 0;
    m.chains[1].first_pass_priority = 0;
    m.chains[1].stage_a_refresh_matrices = 1;
    m.chains[2].has_external_parent = 0;
    m.chains[2].parent_ref = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
    m.chains[2].target_chain_index = 1;
    m.chains[2].wind_coeff = 0.4f;
    m.chains[2].move_cancel = -1.0f;
    // 同伴引用（目标节点序号 >= 1，且不指向本链）
    m.comps[0][0] = {MiyuraCompanionRef{1, 2}, MiyuraCompanionRef{2, 1}};
    m.comps[1][1] = {MiyuraCompanionRef{0, 3}};
    m.comps[2][0] = {MiyuraCompanionRef{0, 1}, MiyuraCompanionRef{1, 1}, MiyuraCompanionRef{1, 3}};
    // 朝向参考：链 1 非根节点 #1 启用，非单位局部修正（底行 0,0,0,1）
    {
        MiyuraOrientRefDesc& o = m.nodes[1][1].orient_ref;
        o.enabled = 1;
        o.target_n = MiyuraNodeRef{0, 1, 0, {0, 0, 0}};
        o.target_u = MiyuraNodeRef{2, 2, 0, {0, 0, 0}};
        o.target_d = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
        o.target_l = MiyuraNodeRef{1, 0, 0, {0, 0, 0}};
        o.target_r = MiyuraNodeRef{2, 0, 0, {0, 0, 0}};
        const float lc[16] = {0.0f, 1.0f, 0.0f, 0.1f, -1.0f, 0.0f, 0.0f, 0.2f, 0.0f, 0.0f, 2.0f, -0.3f, 0.0f, 0.0f, 0.0f, 1.0f};
        std::memcpy(o.local_correction.m, lc, sizeof lc);
    }
    // 链 2 非根节点 #0 启用，单位修正
    {
        MiyuraOrientRefDesc& o = m.nodes[2][0].orient_ref;
        o.enabled = 1;
        o.target_n = MiyuraNodeRef{1, 3, 0, {0, 0, 0}};
        o.target_u = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
        o.target_d = MiyuraNodeRef{1, 0, 0, {0, 0, 0}};
        o.target_l = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
        o.target_r = MiyuraNodeRef{2, 1, 0, {0, 0, 0}};
        o.local_correction = mat_identity();
    }
    for (uint32_t c = 0; c < 2; ++c) {
        m.prim[c].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1, MIYURA_BONE_ID_NONE, 0.04f,
                                                 {0.02f + 0.1f * static_cast<float>(c), 0.9f, 0.0f}, {0, 0, 0}});
        m.prim[c].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 1, 2, 0.03f, {0.0f, 0.8f, 0.03f}, {0.0f, 0.7f, 0.03f}});
    }
    m.sec[2].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_PLANE, 3, MIYURA_BONE_ID_NONE, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}});
    m.finalize();
    return m;
}

// ---------------------------------------------------------------- 大步长（struct_size 加大且尾部全零）的模型描述
struct Wide {
    Model store;  // 独立存储（同伴 / 碰撞体数组所在地址与原模型不同）
    std::vector<uint64_t> chainbuf;
    std::vector<std::vector<uint64_t>> nodebuf;
    uint64_t descbuf[3];  // 24 字节：struct_size 取 24，尾 8 字节全零
    MiyuraInstanceConfig cfg{};
    static constexpr uint32_t CS = 152 + 16, NS = 200 + 24;

    explicit Wide(const Model& m) : store(m) {
        store.finalize();
        const size_t n = store.chains.size();
        chainbuf.assign((CS * n + 7) / 8, 0);
        nodebuf.resize(n);
        uint8_t* cb = reinterpret_cast<uint8_t*>(chainbuf.data());
        for (size_t c = 0; c < n; ++c) {
            const uint32_t nn = store.chains[c].node_count - 1;
            nodebuf[c].assign((static_cast<size_t>(NS) * nn + 7) / 8, 0);
            uint8_t* nb = reinterpret_cast<uint8_t*>(nodebuf[c].data());
            for (uint32_t i = 0; i < nn; ++i) {
                MiyuraNodeDesc nd = store.nodes[c][i];
                nd.struct_size = NS;
                std::memcpy(nb + static_cast<size_t>(NS) * i, &nd, sizeof nd);
            }
            MiyuraChainDesc ch = store.chains[c];
            ch.struct_size = CS;
            ch.nodes = reinterpret_cast<const MiyuraNodeDesc*>(nb);
            std::memcpy(cb + static_cast<size_t>(CS) * c, &ch, sizeof ch);
        }
        std::memset(descbuf, 0, sizeof descbuf);
        MiyuraModelDesc d{};
        d.struct_size = 24;
        d.chain_count = static_cast<uint32_t>(n);
        d.chains = reinterpret_cast<const MiyuraChainDesc*>(cb);
        std::memcpy(descbuf, &d, sizeof d);
        cfg = store.cfg;
        cfg.model = desc();
    }
    const MiyuraModelDesc* desc() const { return reinterpret_cast<const MiyuraModelDesc*>(descbuf); }
};

// ---------------------------------------------------------------- 逐模型验收
void check_model_digest(Model m, const char* tag) {
    m.finalize();
    // 流长度交叉验证
    Bytes stream = encode_model(m);
    if (stream.size() != expected_stream_len(m))
        std::printf("  [%s] stream length %zu != formula %zu\n", tag, stream.size(), expected_stream_len(m));
    CHECK_EQ(stream.size(), expected_stream_len(m));
    CHECK(std::memcmp(stream.data(), "SOYOGIMD", 8) == 0);
    Digest want = sha(stream);

    Digest got = api_digest(&m.desc);
    long w = tfw::first_diff(want.data(), got.data(), 32);
    if (w >= 0) std::printf("  [%s] model_digest differs at byte %ld\n", tag, w);
    CHECK(w < 0);

    // 两次调用逐字节相同
    Digest got2 = api_digest(&m.desc);
    CHECK(got == got2);

    // 逐字段相同但独立分配内存的副本
    Model copy = m;
    copy.finalize();
    CHECK(api_digest(&copy.desc) == got);
    Model copy2;
    copy2.chains = m.chains;
    copy2.nodes = m.nodes;
    copy2.prim = m.prim;
    copy2.sec = m.sec;
    copy2.comps = m.comps;
    for (auto& v : copy2.prim) v.reserve(v.size() + 17);
    for (auto& v : copy2.nodes) v.reserve(v.size() + 9);
    copy2.finalize();
    CHECK(api_digest(&copy2.desc) == got);

    // 创建实例后存档包头 0x30..0x4F 与之相同；0x50..0x6F 为 MANUAL_ONLY 的手写流
    Inst I(m);
    if (I.p) {
        Bytes s = save(I.p);
        CHECK(slice_eq(s, 0x30, want));
        CHECK(slice_eq(s, 0x50, sha(encode_cfg(m.cfg.time_adapter))));
    }
}

// 已实现扩展清单（按实现集合推导，不硬编码）：升序、版本 1、计数为 0 时指针为空
static bool ext_list_ok(const MiyuraVersionInfo& v) {
    if ((v.supported_extension_count == 0u) != (v.supported_extensions == nullptr)) return false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i) {
        if (v.supported_extensions[i].version < 1u) return false;
        if (i > 0 && !miyura_ext_order_ok(v.supported_extensions[i - 1], v.supported_extensions[i])) return false;
    }
    return true;
}
static bool ext_supported(uint32_t id) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    if (miyura_query_version(&v) != MIYURA_OK) return false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == id) return true;
    return false;
}
// 1..10 中仍未实现的编号（核心发布扩展逐个落地，故按清单推导）
[[maybe_unused]] static uint32_t ext_unimplemented_id() {
    for (uint32_t id = 11; id >= 1; --id)  // X11 已登记
        if (!ext_supported(id)) return id;
    return 12u;
}

TEST(m7_c8_4_digest_a_single_default_chain) { check_model_digest(model_a(), "a"); }
TEST(m7_c8_4_digest_b_terminal_parent_and_static_colliders) { check_model_digest(model_b(), "b"); }
TEST(m7_c8_4_digest_c_group_companions_orient_target) { check_model_digest(model_c(), "c"); }

TEST(m7_c8_4_digest_minimal_two_node_stream_length) {
    // 最小模型：1 链、2 节点、外部父链、无碰撞体：头 20 + 链 98 + 节点 58 + 两个碰撞体计数 8 = 184
    Model m = hanging_chain(2, 0.1f);
    Bytes s = encode_model(m);
    CHECK_EQ(s.size(), static_cast<size_t>(20 + (1 + 5 + 16 + 48 + 28) + (16 + 12 + 8 + 16 + 1) + 4 + 1 + 4 + 4));
    CHECK(api_digest(&m.desc) == sha(s));
}

// ---------------------------------------------------------------- 摘要隔离
void check_isolation(const Model& base, const char* tag) {
    Model m = base;
    m.finalize();
    Digest d0 = api_digest(&m.desc);

    // 大步长（链 / 节点 struct_size 加大、尾部全零，模型描述本身 struct_size 加大）+ 全新内存：摘要不变
    Wide wd(m);
    MiyuraStatus st = MIYURA_OK;
    Digest dw = api_digest(wd.desc(), &st);
    if (st != MIYURA_OK) std::printf("  [%s] wide model rejected: %d\n", tag, static_cast<int>(st));
    CHECK_EQ(st, MIYURA_OK);
    if (st == MIYURA_OK) CHECK(dw == d0);
    // 同一模型经 miyura_create 后存档包头也相同
    {
        MiyuraInstance* p = nullptr;
        MiyuraStatus cs = miyura_create(&wd.cfg, &p);
        if (cs != MIYURA_OK) std::printf("  [%s] wide create rejected: %d\n", tag, static_cast<int>(cs));
        CHECK_EQ(cs, MIYURA_OK);
        if (p) {
            CHECK(slice_eq(save(p), 0x30, d0));
            miyura_destroy(p);
        }
    }
    // 仅各数组地址变化
    Model moved = base;
    for (auto& v : moved.nodes) v.reserve(v.size() + 33);
    for (auto& v : moved.prim) v.reserve(v.size() + 5);
    moved.chains.reserve(moved.chains.size() + 7);
    moved.finalize();
    CHECK(api_digest(&moved.desc) == d0);
}

TEST(m7_c8_4_isolation_struct_size_and_address) {
    check_isolation(model_a(), "a");
    check_isolation(model_b(), "b");
    check_isolation(model_c(), "c");
}

// 变更集：每一项都必须使摘要变化（且与编码期望一致、两两不同）
using Mut = void (*)(Model&);

void run_mutations(const Model& base, const std::vector<std::pair<const char*, Mut>>& muts, const char* tag) {
    Model b = base;
    b.finalize();
    Digest d0 = api_digest(&b.desc);
    std::set<Digest> seen;
    seen.insert(d0);
    for (const auto& mu : muts) {
        Model x = base;
        mu.second(x);
        x.finalize();
        MiyuraStatus st = MIYURA_OK;
        Digest d = api_digest(&x.desc, &st);
        if (st != MIYURA_OK) {
            std::printf("  [%s] mutation '%s' rejected with %d (test construction error)\n", tag, mu.first, static_cast<int>(st));
            CHECK_EQ(st, MIYURA_OK);
            continue;
        }
        if (d == d0) std::printf("  [%s] mutation '%s' did not change the digest\n", tag, mu.first);
        CHECK(d != d0);
        CHECK(seen.insert(d).second);  // 两两不同
        CHECK(d == sha(encode_model(x)));
    }
}

#define MUT(name, ...) {name, [](Model& m) { __VA_ARGS__; }}

TEST(m7_c8_4_physical_params_one_ulp_change_digest) {
    Model c = model_c();
    run_mutations(c,
                  {
                      MUT("c0.root_radius", m.chains[0].root_radius = ulp_up(m.chains[0].root_radius)),
                      MUT("c1.gravity", m.chains[1].gravity = ulp_up(m.chains[1].gravity)),
                      MUT("c2.stiffness", m.chains[2].stiffness = ulp_up(m.chains[2].stiffness)),
                      MUT("c0.terminal_length", m.chains[0].terminal_length = ulp_up(m.chains[0].terminal_length)),
                      MUT("c1.move_cancel(0 -> denormal)", m.chains[1].move_cancel = ulp_up(m.chains[1].move_cancel)),
                      MUT("c2.local_root_offset.z", m.chains[2].local_root_offset.z = ulp_up(m.chains[2].local_root_offset.z)),
                      MUT("c0.base_root_rotation.z", m.chains[0].base_root_rotation.z = ulp_up(m.chains[0].base_root_rotation.z)),
                      MUT("c0.init_root_rotation.x", m.chains[0].init_root_rotation.x = ulp_up(m.chains[0].init_root_rotation.x)),
                      MUT("c2.air_resistance", m.chains[2].air_resistance = ulp_up(m.chains[2].air_resistance)),
                      MUT("c2.wind_coeff", m.chains[2].wind_coeff = ulp_up(m.chains[2].wind_coeff)),
                      MUT("n[1][1].rest_local_target.x",
                          m.nodes[1][1].rest_local_target.x = ulp_up(m.nodes[1][1].rest_local_target.x)),
                      MUT("n[0][0].collision_radius", m.nodes[0][0].collision_radius = ulp_up(m.nodes[0][0].collision_radius)),
                      MUT("n[2][1].weight", m.nodes[2][1].weight = ulp_up(m.nodes[2][1].weight)),
                      MUT("n[1][2].hinge_max[1]", m.nodes[1][2].hinge_max[1] = ulp_up(m.nodes[1][2].hinge_max[1])),
                      MUT("n[1][1].orient.local_correction[3]",
                          m.nodes[1][1].orient_ref.local_correction.m[3] = ulp_up(m.nodes[1][1].orient_ref.local_correction.m[3])),
                      MUT("prim[0][1].point_a.y", m.prim[0][1].point_a.y = ulp_up(m.prim[0][1].point_a.y)),
                      MUT("prim[1][0].radius", m.prim[1][0].radius = ulp_up(m.prim[1][0].radius)),
                      MUT("sec[2][0].point_b.y", m.sec[2][0].point_b.y = ulp_up(m.sec[2][0].point_b.y)),
                  },
                  "c");
    Model a = model_a();
    run_mutations(a,
                  {
                      MUT("a.root_radius", m.chains[0].root_radius = ulp_up(m.chains[0].root_radius)),
                      MUT("a.gravity", m.chains[0].gravity = ulp_up(m.chains[0].gravity)),
                      MUT("a.dir_force_dir.y", m.chains[0].directional_force_dir_local.y = ulp_up(m.chains[0].directional_force_dir_local.y)),
                      MUT("a.n[0].rest_local_target.y", m.nodes[0][0].rest_local_target.y = ulp_up(m.nodes[0][0].rest_local_target.y)),
                      MUT("a.n[3].rest_local_target.x", m.nodes[0][3].rest_local_target.x = ulp_up(m.nodes[0][3].rest_local_target.x)),
                      MUT("a.n[1].directional_force_scale", m.nodes[0][1].directional_force_scale = ulp_up(m.nodes[0][1].directional_force_scale)),
                      MUT("a.n[2].inertia_cancel", m.nodes[0][2].inertia_cancel = ulp_up(m.nodes[0][2].inertia_cancel)),
                      MUT("a.n[3].hinge_min[1]", m.nodes[0][3].hinge_min[1] = ulp_up(m.nodes[0][3].hinge_min[1])),
                  },
                  "a");
    Model b = model_b();
    run_mutations(b,
                  {
                      MUT("b.prim[0][0].radius", m.prim[0][0].radius = ulp_up(m.prim[0][0].radius)),
                      MUT("b.prim[0][1].point_a.x", m.prim[0][1].point_a.x = ulp_up(m.prim[0][1].point_a.x)),
                      MUT("b.prim[0][1].point_b.z", m.prim[0][1].point_b.z = ulp_up(m.prim[0][1].point_b.z)),
                      MUT("b.prim[0][2].point_b.y(plane normal)", m.prim[0][2].point_b.y = tfw::ffrom(tfw::fbits(1.0f) + 1u)),
                      MUT("b.prim[0][3].point_b.x(box)", m.prim[0][3].point_b.x = ulp_up(m.prim[0][3].point_b.x)),
                      MUT("b.sec[0][0].point_a.y", m.sec[0][0].point_a.y = ulp_up(m.sec[0][0].point_a.y)),
                      MUT("b.sec[1][0].radius(0 -> denormal)", m.sec[1][0].radius = ulp_up(m.sec[1][0].radius)),
                  },
                  "b");
}

TEST(m7_c8_4_topology_changes_change_digest) {
    Model c = model_c();
    run_mutations(c,
                  {
                      MUT("companion node_index", m.comps[0][0][0].node_index = 3),
                      MUT("companion chain_index", m.comps[0][0][0].chain_index = 2),
                      MUT("companion removed", m.comps[2][0].pop_back()),
                      MUT("companion added", m.comps[1][0].push_back(MiyuraCompanionRef{0, 2})),
                      MUT("companion order swapped", std::swap(m.comps[2][0][0], m.comps[2][0][1])),
                      MUT("parent_ref.node_index", m.chains[1].parent_ref.node_index = 1),
                      MUT("parent_ref.is_terminal (terminal -> node 0)", m.chains[2].parent_ref.is_terminal = 0),
                      MUT("parent_ref -> chain 1 node 0", m.chains[2].parent_ref = MiyuraNodeRef{1, 0, 0, {0, 0, 0}}),
                      MUT("target_chain_index 1 -> 0", m.chains[2].target_chain_index = 0),
                      MUT("target_chain_index 0 -> -1", m.chains[1].target_chain_index = -1),
                      MUT("collision_mode", m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1),
                      MUT("compute_mode AUTO -> GROUP_PREFERRED", m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED),
                      MUT("first_pass_priority", m.chains[1].first_pass_priority = 1),
                      MUT("stage_a_refresh_matrices", m.chains[1].stage_a_refresh_matrices = 0),
                      MUT("rotation_axis_order", m.nodes[0][1].rotation_axis_order = MIYURA_AXIS_ORDER_YZ),
                      MUT("orient target_u.node_index", m.nodes[1][1].orient_ref.target_u.node_index = 1),
                      MUT("orient target_d is_terminal", m.nodes[1][1].orient_ref.target_d.is_terminal = 0),
                      MUT("orient target_r.chain_index", m.nodes[1][1].orient_ref.target_r.chain_index = 1),
                      MUT("orient disabled on chain 2 node 0",
                          m.nodes[2][0].orient_ref = MiyuraOrientRefDesc{}),
                      MUT("node appended to chain 2",
                          {
                              m.nodes[2].push_back(default_node(0.09f));
                              m.comps[2].push_back({});
                              m.chains[2].node_count += 1;
                          }),
                      MUT("collider appended", m.prim[1].push_back(m.prim[1][0])),
                      MUT("collider moved primary -> secondary", {
                          m.sec[0].push_back(m.prim[0].back());
                          m.prim[0].pop_back();
                      }),
                  },
                  "c-topo");
    Model b = model_b();
    run_mutations(b,
                  {
                      MUT("collider type plane -> box", m.prim[0][2].type = MIYURA_COLLIDER_BOX),
                      MUT("collider bone_id_a", m.prim[0][2].bone_id_a = 9),
                      MUT("capsule bone_id_b", m.prim[0][1].bone_id_b = 7),
                      MUT("capsule bone_id_a", m.prim[1][0].bone_id_a = 1),
                      MUT("secondary type sphere -> box (a<=b)", {
                          m.sec[0][0].type = MIYURA_COLLIDER_BOX;
                          m.sec[0][0].point_b = MiyuraVec3{1.0f, 1.0f, 1.0f};
                      }),
                      MUT("parent_ref terminal -> node 1", {
                          m.chains[1].parent_ref.is_terminal = 0;
                          m.chains[1].parent_ref.node_index = 1;
                      }),
                      MUT("chain 0 loses terminal bone (and chain 1 re-parents to node 3)", {
                          m.chains[0].has_terminal_bone = 0;
                          m.chains[0].terminal_length = 0.0f;
                          m.chains[1].parent_ref = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
                      }),
                      MUT("chain 1 gains external parent", {
                          m.chains[1].has_external_parent = 1;
                          m.chains[1].parent_ref = MiyuraNodeRef{};
                      }),
                      MUT("secondary collider removed", m.sec[1].clear()),
                  },
                  "b-topo");
}

// ---------------------------------------------------------------- config_ext_digest
MiyuraTimeAdapterConfig ta_manual() {
    MiyuraTimeAdapterConfig t{};
    t.struct_size = sizeof t;
    t.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    return t;
}
MiyuraTimeAdapterConfig ta_fixed() {
    MiyuraTimeAdapterConfig t{};
    t.struct_size = sizeof t;
    t.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    t.ref_frame_rate_hz = 60.0f;
    t.fixed_step_ref_frames = 1.0f;
    t.max_substeps = 4;
    t.teleport_distance_threshold = 2.0f;
    t.teleport_angle_threshold_rad = 1.0f;
    return t;
}
MiyuraTimeAdapterConfig ta_variable() {
    MiyuraTimeAdapterConfig t{};
    t.struct_size = sizeof t;
    t.policy = MIYURA_TIME_POLICY_VARIABLE_DIRECT;
    t.ref_frame_rate_hz = 30.0f;
    t.max_substeps = 1;
    t.max_variable_step_ref_frames = 2.5f;
    t.teleport_distance_threshold = 0.5f;
    t.teleport_angle_threshold_rad = 0.75f;
    return t;
}

Bytes header_of(Model& m, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    m.cfg.run_mode = run_mode;
    Inst I(m);
    return I.p ? save(I.p) : Bytes(0x80, 0);
}

uint32_t rd32(const Bytes& b, size_t off) {
    uint32_t v = 0;
    for (int i = 0; i < 4; ++i) v |= static_cast<uint32_t>(b[off + i]) << (8 * i);
    return v;
}

TEST(m7_s8_09a_config_ext_digest_three_policies) {
    const MiyuraTimeAdapterConfig cfgs[3] = {ta_manual(), ta_fixed(), ta_variable()};
    const char* names[3] = {"MANUAL_ONLY", "FIXED_SUBSTEP_INTERP", "VARIABLE_DIRECT"};
    std::set<Digest> seen;
    for (int i = 0; i < 3; ++i) {
        Model m = model_a();
        m.cfg.time_adapter = cfgs[i];
        Bytes want_stream = encode_cfg(cfgs[i]);
        CHECK_EQ(want_stream.size(), static_cast<size_t>(8 + 4 + 4 + 4 + 4 + 4 + 4 + 4 + 4 + 4));
        Digest want = sha(want_stream);
        Bytes h = header_of(m);
        if (!slice_eq(h, 0x50, want)) std::printf("  config_ext_digest mismatch for %s\n", names[i]);
        CHECK(slice_eq(h, 0x50, want));
        CHECK(seen.insert(want).second);
        // 模型摘要不随时间适配策略变化
        CHECK(slice_eq(h, 0x30, sha(encode_model(m))));
    }
    // 其它模型亦然
    {
        Model m = model_c();
        m.cfg.time_adapter = ta_fixed();
        CHECK(slice_eq(header_of(m), 0x50, sha(encode_cfg(ta_fixed()))));
        Model m2 = model_b();
        m2.cfg.time_adapter = ta_variable();
        CHECK(slice_eq(header_of(m2), 0x50, sha(encode_cfg(ta_variable()))));
    }
}

TEST(m7_s8_09a_run_mode_not_in_config_ext_digest) {
    const MiyuraTimeAdapterConfig cfgs[3] = {ta_manual(), ta_fixed(), ta_variable()};
    for (int i = 0; i < 3; ++i) {
        Model r = model_a();
        r.cfg.time_adapter = cfgs[i];
        Model f = r;
        Bytes hr = header_of(r, MIYURA_RUN_MODE_REFERENCE);
        Bytes hf = header_of(f, MIYURA_RUN_MODE_FAST);
        CHECK_EQ(rd32(hr, 0x1C), 0u);
        CHECK_EQ(rd32(hf, 0x1C), 1u);
        CHECK(std::memcmp(hr.data() + 0x50, hf.data() + 0x50, 32) == 0);
        CHECK(std::memcmp(hr.data() + 0x30, hf.data() + 0x30, 32) == 0);
    }
}

TEST(m7_s8_09a_config_field_changes_change_digest) {
    // 任一参与字段变化 -> config_ext_digest 变化（且仍与手写流一致）
    std::set<Digest> seen;
    auto probe = [&](MiyuraTimeAdapterConfig t) {
        Model m = model_a();
        m.cfg.time_adapter = t;
        Bytes h = header_of(m);
        Digest want = sha(encode_cfg(t));
        CHECK(slice_eq(h, 0x50, want));
        CHECK(seen.insert(want).second);
    };
    MiyuraTimeAdapterConfig f = ta_fixed();
    probe(f);
    MiyuraTimeAdapterConfig t = f;
    t.ref_frame_rate_hz = ulp_up(t.ref_frame_rate_hz);
    probe(t);
    t = f;
    t.fixed_step_ref_frames = ulp_up(t.fixed_step_ref_frames);
    probe(t);
    t = f;
    t.max_substeps = 5;
    probe(t);
    t = f;
    t.teleport_distance_threshold = ulp_up(t.teleport_distance_threshold);
    probe(t);
    t = f;
    t.teleport_angle_threshold_rad = ulp_up(t.teleport_angle_threshold_rad);
    probe(t);
    MiyuraTimeAdapterConfig v = ta_variable();
    probe(v);
    v.max_variable_step_ref_frames = ulp_up(v.max_variable_step_ref_frames);
    probe(v);
}

// ---------------------------------------------------------------- 与规格：miyura_compute_model_digest
struct DigestCall {
    MiyuraStatus st;
    Digest out;
};
DigestCall call_digest(const MiyuraModelDesc* d, uint32_t pv) {
    DigestCall r;
    r.out.assign(32, 0xA5);
    r.st = miyura_compute_model_digest(d, pv, r.out.data());
    return r;
}
void expect_fail(const MiyuraModelDesc* d, uint32_t pv, MiyuraStatus want, const char* what) {
    DigestCall r = call_digest(d, pv);
    if (r.st != want) std::printf("  %s: got status %d, want %d\n", what, static_cast<int>(r.st), static_cast<int>(want));
    CHECK_EQ(r.st, want);
    bool untouched = true;
    for (uint8_t b : r.out)
        if (b != 0xA5) untouched = false;
    if (!untouched) std::printf("  %s: out_digest was modified on failure\n", what);
    CHECK(untouched);
}

TEST(m7_c7_18_compute_model_digest_validation) {
    Model m = model_b();
    m.finalize();
    // 空指针
    expect_fail(nullptr, 1, MIYURA_ERR_NULL_POINTER, "model NULL");
    {
        uint8_t out[32];
        CHECK_EQ(miyura_compute_model_digest(&m.desc, 1, nullptr), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_compute_model_digest(nullptr, 1, nullptr), MIYURA_ERR_NULL_POINTER);
        std::memset(out, 0xA5, 32);
        CHECK_EQ(miyura_compute_model_digest(nullptr, 2, out), MIYURA_ERR_NULL_POINTER);  // ① 先于 ③
        for (int i = 0; i < 32; ++i) CHECK_EQ(out[i], 0xA5);
    }
    // struct_size == 0
    {
        MiyuraModelDesc d = m.desc;
        d.struct_size = 0;
        expect_fail(&d, 1, MIYURA_ERR_INVALID_STRUCT_SIZE, "model.struct_size == 0");
        d.struct_size = 15;
        expect_fail(&d, 1, MIYURA_ERR_INVALID_STRUCT_SIZE, "model.struct_size == 15");
    }
    // 版本
    expect_fail(&m.desc, 3, MIYURA_ERR_UNSUPPORTED_VERSION, "profile_version == 3");  // 档案 2 已支持
    expect_fail(&m.desc, 0, MIYURA_ERR_UNSUPPORTED_VERSION, "profile_version == 0");
    expect_fail(&m.desc, 0xFFFFFFFFu, MIYURA_ERR_UNSUPPORTED_VERSION, "profile_version == UINT32_MAX");
    // NaN 半径（各位置）
    {
        const float nan = std::nanf("");
        Model x = m;
        x.chains[0].root_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_DOMAIN, "NaN root_radius");
        x = m;
        x.nodes[1][1].collision_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_DOMAIN, "NaN node collision_radius");
        x = m;
        x.prim[0][0].radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_DOMAIN, "NaN collider radius");
        x = m;
        x.sec[1][0].point_a.x = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_DOMAIN, "NaN secondary collider point_a");
        x = m;
        x.chains[0].gravity = INFINITY;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_DOMAIN, "Inf gravity");
    }
    // chain_count == 0
    {
        MiyuraModelDesc d = m.desc;
        d.chain_count = 0;
        expect_fail(&d, 1, MIYURA_ERR_DEGENERATE_TOPOLOGY, "chain_count == 0 (chains non-null)");
        d.chains = nullptr;
        expect_fail(&d, 1, MIYURA_ERR_DEGENERATE_TOPOLOGY, "chain_count == 0 (chains NULL)");
        // 摘要入口与创建入口一致：chain_count == 0 的创建同样返回 DEGENERATE_TOPOLOGY
        MiyuraInstanceConfig cfg = m.cfg;
        cfg.model = &d;
        MiyuraInstance* p = reinterpret_cast<MiyuraInstance*>(0x1);
        CHECK_EQ(miyura_create(&cfg, &p), MIYURA_ERR_DEGENERATE_TOPOLOGY);
        CHECK(p == nullptr);
    }
    // 节点数 < 2
    {
        Model x = m;
        x.chains[1].node_count = 1;
        x.nodes[1].clear();
        x.comps[1].clear();
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_DEGENERATE_TOPOLOGY, "node_count == 1");
    }
    // 其它错误码分流（同 miyura_create 校验）：保留位、枚举、未使用字段、拓扑引用
    {
        Model x = m;
        x.chains[0].reserved0[0] = 1;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, "reserved0 != 0");
        x = m;
        x.prim[0][0].type = 9;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, "collider type 9");
        x = m;
        x.chains[1].terminal_length = 0.5f;  // has_terminal_bone == 0：要求全零
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_ARGUMENT, "unused terminal_length != 0");
        x = m;
        x.chains[0].parent_ref.node_index = 1;  // 外部父链：parent_ref 须全零
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_ARGUMENT, "external parent_ref != 0");
        x = m;
        x.chains[1].parent_ref.node_index = 99;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_TOPOLOGY_REF, "parent_ref.node_index out of range");
    }
    // 成功时写满 32 字节（哨兵被整体覆盖）
    {
        Digest ok(32, 0xA5);
        CHECK_EQ(miyura_compute_model_digest(&m.desc, 1, ok.data()), MIYURA_OK);
        CHECK(ok == sha(encode_model(m)));
    }
}

// 校验阶段次序：① 空指针 → ② 结构体大小 → ③ 版本 → ⑨(b) → (c) → (d) → (e) → (f)
TEST(m7_s7_32_compute_model_digest_stage_order) {
    const float nan = std::nanf("");
    Model m = model_b();
    m.finalize();

    // ③ 先于 ⑨：版本不支持且含 NaN -> UNSUPPORTED_VERSION
    {
        Model x = m;
        x.nodes[0][0].collision_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 3, MIYURA_ERR_UNSUPPORTED_VERSION, "③ before ⑨(f)");
    }
    // ② 先于 ⑨：链步长小于 152（单个入口只构造 ② 违反，不同时违反 ③）+ NaN
    {
        Model x = m;
        x.nodes[0][0].collision_radius = nan;
        x.chains[0].struct_size = 100;
        x.chains[1].struct_size = 100;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_STRUCT_SIZE, "② chain struct_size < 152 before ⑨(f)");
        x = m;
        x.nodes[0][1].struct_size = 100;
        x.nodes[0][0].struct_size = 100;
        x.nodes[0][2].struct_size = 100;
        x.prim[0][0].radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_STRUCT_SIZE, "② node struct_size < 200 before ⑨(f)");
    }
    // ⑨(b) 先于 (c)：链 1 节点数为 1（退化），链 0 含非法枚举
    {
        Model x = m;
        x.chains[0].collision_mode = 7;
        x.chains[1].node_count = 1;
        x.nodes[1].clear();
        x.comps[1].clear();
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_DEGENERATE_TOPOLOGY, "(b) before (c)");
    }
    // (c) 先于 (d)：非法枚举 + 未使用字段非零
    {
        Model x = m;
        x.chains[0].collision_mode = 7;
        x.chains[1].terminal_length = 0.5f;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, "(c) before (d)");
    }
    // (c) 先于 (f)
    {
        Model x = m;
        x.prim[0][0].type = 0;
        x.chains[0].root_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, "(c) before (f)");
    }
    // (d) 先于 (e)：未使用字段非零 + 拓扑引用越界
    {
        Model x = m;
        x.chains[1].terminal_length = 0.5f;
        x.chains[1].parent_ref.node_index = 99;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_ARGUMENT, "(d) before (e)");
    }
    // (d) 先于 (f)
    {
        Model x = m;
        x.chains[1].terminal_length = 0.5f;
        x.chains[0].root_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_ARGUMENT, "(d) before (f)");
    }
    // (e) 先于 (f)
    {
        Model x = m;
        x.chains[1].parent_ref.node_index = 99;
        x.chains[0].root_radius = nan;
        x.finalize();
        expect_fail(&x.desc, 1, MIYURA_ERR_INVALID_TOPOLOGY_REF, "(e) before (f)");
    }
}

// ---------------------------------------------------------------- miyura_query_instance_layout
TEST(m7_c7_18_query_instance_layout) {
    Model m = model_b();
    Inst I(m);
    if (!I.p) return;
    MiyuraInstanceLayout good{};
    good.struct_size = sizeof good;

    // 空指针
    {
        MiyuraInstanceLayout o{};
        o.struct_size = sizeof o;
        CHECK_EQ(miyura_query_instance_layout(nullptr, &o), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_query_instance_layout(I.p, nullptr), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_query_instance_layout(nullptr, nullptr), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(o.chain_count, 0u);
        CHECK_EQ(o.state_bytes, 0u);
    }
    // struct_size == 31 / 0：INVALID_STRUCT_SIZE，其余字节未改
    for (uint32_t bad : {31u, 0u, 16u}) {
        alignas(4) uint8_t raw[32];
        std::memset(raw, 0xA5, sizeof raw);
        std::memcpy(raw, &bad, 4);
        uint8_t before[32];
        std::memcpy(before, raw, 32);
        CHECK_EQ(miyura_query_instance_layout(I.p, reinterpret_cast<MiyuraInstanceLayout*>(raw)), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(std::memcmp(raw, before, 32) == 0);
    }
    // struct_size == 40：成功，字节 32..39 不改写，reserved 写 0，struct_size 保持原值
    {
        alignas(4) uint8_t raw[40];
        std::memset(raw, 0xA5, sizeof raw);
        const uint32_t sz = 40;
        std::memcpy(raw, &sz, 4);
        CHECK_EQ(miyura_query_instance_layout(I.p, reinterpret_cast<MiyuraInstanceLayout*>(raw)), MIYURA_OK);
        for (int i = 32; i < 40; ++i) CHECK_EQ(raw[i], 0xA5);
        const MiyuraInstanceLayout* L = reinterpret_cast<const MiyuraInstanceLayout*>(raw);
        CHECK_EQ(L->struct_size, 40u);
        CHECK_EQ(L->reserved, 0u);
        CHECK_EQ(L->chain_count, 2u);
        CHECK_EQ(L->external_parent_count, 1u);
        CHECK_EQ(L->total_node_count, 7u);
        CHECK_EQ(L->total_terminal_count, 1u);
        // 静态碰撞体引用的骨骼 {1,2,3,4,5,6}（去重）
        CHECK_EQ(L->collision_bone_count, 6u);
        uint32_t sb = 0;
        CHECK_EQ(miyura_query_state_size(I.p, &sb), MIYURA_OK);
        CHECK_EQ(L->state_bytes, sb);
        CHECK_EQ(static_cast<size_t>(L->state_bytes), save(I.p).size());
    }
    // struct_size == 32：成功
    {
        MiyuraInstanceLayout o;
        std::memset(&o, 0xA5, sizeof o);
        o.struct_size = 32;
        CHECK_EQ(miyura_query_instance_layout(I.p, &o), MIYURA_OK);
        CHECK_EQ(o.struct_size, 32u);
        CHECK_EQ(o.reserved, 0u);
        CHECK_EQ(o.chain_count, 2u);
    }
    // 重复调用结果逐字节相同
    {
        MiyuraInstanceLayout a, b;
        std::memset(&a, 0, sizeof a);
        std::memset(&b, 0, sizeof b);
        a.struct_size = b.struct_size = 32;
        CHECK_EQ(miyura_query_instance_layout(I.p, &a), MIYURA_OK);
        CHECK_EQ(miyura_query_instance_layout(I.p, &b), MIYURA_OK);
        CHECK(std::memcmp(&a, &b, sizeof a) == 0);
    }
    // 单链 / 群组模型的布局值
    {
        Model a = model_a();
        Inst IA(a);
        MiyuraInstanceLayout o{};
        o.struct_size = 32;
        CHECK_EQ(miyura_query_instance_layout(IA.p, &o), MIYURA_OK);
        CHECK_EQ(o.chain_count, 1u);
        CHECK_EQ(o.external_parent_count, 1u);
        CHECK_EQ(o.total_node_count, 5u);
        CHECK_EQ(o.total_terminal_count, 0u);
        CHECK_EQ(o.collision_bone_count, 0u);
        Model c = model_c();
        Inst IC(c);
        MiyuraInstanceLayout oc{};
        oc.struct_size = 32;
        CHECK_EQ(miyura_query_instance_layout(IC.p, &oc), MIYURA_OK);
        CHECK_EQ(oc.chain_count, 3u);
        CHECK_EQ(oc.external_parent_count, 1u);
        CHECK_EQ(oc.total_node_count, 11u);
        CHECK_EQ(oc.total_terminal_count, 1u);
    }
}

// ---------------------------------------------------------------- miyura_get_deferred_warmup
TEST(m7_c7_18_get_deferred_warmup) {
    Model m = model_a();
    Inst I(m);
    if (!I.p) return;
    int32_t r = -777;
    CHECK_EQ(miyura_get_deferred_warmup(nullptr, &r), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(r, -777);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_get_deferred_warmup(nullptr, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(r, -777);
    // 成功：写出状态块保存的原值（允许非正）
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 7), MIYURA_OK);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &r), MIYURA_OK);
    CHECK_EQ(r, 7);
    CHECK_EQ(miyura_set_deferred_warmup(I.p, -5), MIYURA_OK);
    r = 1234;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &r), MIYURA_OK);
    CHECK_EQ(r, -5);
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 0), MIYURA_OK);
    r = 1234;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &r), MIYURA_OK);
    CHECK_EQ(r, 0);
    // 超限设置失败不改变原值
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 4), MIYURA_OK);
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 10001), MIYURA_ERR_LIMIT_EXCEEDED);
    r = 0;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &r), MIYURA_OK);
    CHECK_EQ(r, 4);
}

// ---------------------------------------------------------------- miyura_query_version
TEST(m7_c7_18_query_version) {
    // 空指针
    CHECK_EQ(miyura_query_version(nullptr), MIYURA_ERR_NULL_POINTER);
    // struct_size 小于 40：失败且全部字节不变
    for (uint32_t bad : {0u, 39u, 4u}) {
        alignas(8) uint8_t raw[40];
        std::memset(raw, 0xA5, sizeof raw);
        std::memcpy(raw, &bad, 4);
        uint8_t before[40];
        std::memcpy(before, raw, 40);
        CHECK_EQ(miyura_query_version(reinterpret_cast<MiyuraVersionInfo*>(raw)), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(std::memcmp(raw, before, 40) == 0);
    }
    // 成功：两次调用逐字节相同（指针指向静态数组，故指针值也相同）
    alignas(8) uint8_t ra[40], rb[40];
    std::memset(ra, 0, sizeof ra);
    std::memset(rb, 0, sizeof rb);
    MiyuraVersionInfo* a = reinterpret_cast<MiyuraVersionInfo*>(ra);
    MiyuraVersionInfo* b = reinterpret_cast<MiyuraVersionInfo*>(rb);
    a->struct_size = b->struct_size = 40;
    CHECK_EQ(miyura_query_version(a), MIYURA_OK);
    CHECK_EQ(miyura_query_version(b), MIYURA_OK);
    CHECK(std::memcmp(ra, rb, 40) == 0);
    CHECK_EQ(a->struct_size, 40u);
    CHECK_EQ(static_cast<uint32_t>(a->abi_major), MIYURA_ABI_MAJOR);
    CHECK_EQ(static_cast<uint32_t>(a->abi_minor), MIYURA_ABI_MINOR);
    CHECK_EQ(a->supported_profile_count, 2u);
    CHECK(a->supported_profiles != nullptr);
    if (a->supported_profiles) CHECK_EQ(a->supported_profiles[0], 1u);
    CHECK(ext_list_ok(*a));  // 清单按已实现集合推导
    CHECK(a->build_id != nullptr);
    if (a->build_id) CHECK(a->build_id[0] != '\0');
    // 更大的 struct_size：尾部不改写
    alignas(8) uint8_t rc[48];
    std::memset(rc, 0xA5, sizeof rc);
    const uint32_t big = 48;
    std::memcpy(rc, &big, 4);
    CHECK_EQ(miyura_query_version(reinterpret_cast<MiyuraVersionInfo*>(rc)), MIYURA_OK);
    for (int i = 40; i < 48; ++i) CHECK_EQ(rc[i], 0xA5);
    CHECK(std::memcmp(rc + 4, ra + 4, 36) == 0);
}

}  // namespace

TFW_MAIN()
