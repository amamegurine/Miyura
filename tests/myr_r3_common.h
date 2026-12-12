// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 测试共用工具（快照、热更新、摘要测试共用）。头文件内联，不单独成为测试程序。
// 经公开 C ABI 使用核心；只在需要“戳状态块”“占用守卫”时才包含核心内部头文件（测试构建链接 miyura_test_static）。
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

#include "core/myr_instance.h"
#include "core/myr_sha256.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

namespace r3 {

using namespace tu;
using Bytes = std::vector<uint8_t>;

// 测试构建夹具编号（src/core/myr_ext.cpp，私有段）
constexpr uint32_t FX_EMPTY = 0x80000001u;     // 空夹具：参数块恰 4 字节、无状态
constexpr uint32_t FX_TOPO_HOT = 0x80000010u;  // 拓扑 topo_count + 热字段 hot[topo_count]
constexpr uint32_t FX_H = 0x80000011u;         // 类别 H：12 字节私有状态，初值 {1,2,3}
constexpr uint32_t FX_S = 0x80000012u;         // 类别 S：8 字节私有状态，清洁态全零

// ---------------------------------------------------------------- 扩展参数块
struct Params {
    std::vector<uint32_t> w;
    const void* data() const { return w.data(); }
    uint32_t bytes() const { return static_cast<uint32_t>(w.size() * 4); }
};
inline Params blk4() { return Params{{4u}}; }
// FX_TOPO_HOT 参数块：struct_size、topo_count、hot[topo_count]
inline Params topo_hot(const std::vector<float>& hot) {
    Params p;
    p.w.push_back(static_cast<uint32_t>(8 + 4 * hot.size()));
    p.w.push_back(static_cast<uint32_t>(hot.size()));
    for (float f : hot) p.w.push_back(tfw::fbits(f));
    return p;
}
// topo_count 声明值与实际 hot 个数分开给（构造“拓扑改变”的参数块：hot 个数随 topo_count）
inline Params topo_hot_n(uint32_t n, float fill) { return topo_hot(std::vector<float>(n, fill)); }

inline MiyuraExtensionSelection sel(uint32_t id, const Params& p) {
    MiyuraExtensionSelection e{};
    e.struct_size = sizeof e;
    e.extension_id = id;
    e.version = 1;
    e.params_bytes = p.bytes();
    e.params = p.data();
    return e;
}

// 模型 + 扩展选择。copy 之后必须经 config 重新挂接指针。
struct Setup {
    Model m;
    std::vector<uint32_t> ids;
    std::vector<Params> pr;
    std::vector<MiyuraExtensionSelection> ex;

    void add_ext(uint32_t id, Params p) {
        ids.push_back(id);
        pr.push_back(std::move(p));
    }
    const MiyuraInstanceConfig* config() {
        m.finalize();
        ex.clear();
        for (size_t i = 0; i < ids.size(); ++i) ex.push_back(sel(ids[i], pr[i]));
        m.cfg.extension_count = static_cast<uint32_t>(ex.size());
        m.cfg.extensions = ex.empty() ? nullptr : ex.data();
        return &m.cfg;
    }
};

// 三链模型（策略 2、分阶段群组）：链 0（4 节点，外部父，朝向参考，主球碰撞体骨骼 7）、链 1（3 节点，外部父，
// 线段碰撞，同伴 (0,2)，二级球碰撞体骨骼 8）、链 2（3 节点，依附链 0 的节点 2，主胶囊碰撞体骨骼 9/10）。
inline void build_base_model(Model& m) {
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    m.add_chain(3, 0.1f);
    for (auto& c : m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[2].has_external_parent = 0;
    m.chains[2].parent_ref = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
    m.comps[1][1].push_back(MiyuraCompanionRef{0, 2});
    MiyuraOrientRefDesc& o = m.nodes[0][0].orient_ref;
    o.enabled = 1;
    o.target_n = MiyuraNodeRef{0, 1, 0, {0, 0, 0}};
    o.target_u = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
    o.target_d = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
    o.target_l = MiyuraNodeRef{0, 1, 0, {0, 0, 0}};
    o.target_r = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
    o.local_correction = mat_identity();
    MiyuraStaticCollider s{};
    s.type = MIYURA_COLLIDER_SPHERE;
    s.bone_id_a = 7;
    s.bone_id_b = MIYURA_BONE_ID_NONE;
    s.radius = 0.05f;
    m.prim[0].push_back(s);
    s.bone_id_a = 8;
    m.sec[1].push_back(s);
    MiyuraStaticCollider cap{};  // 链 2 主碰撞体：胶囊（骨骼 9、10）
    cap.type = MIYURA_COLLIDER_CAPSULE;
    cap.bone_id_a = 9;
    cap.bone_id_b = 10;
    cap.radius = 0.03f;
    m.prim[2].push_back(cap);
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = 5.0f;
    m.finalize();
}

// 对基础模型改动全部种类的热参数（HP）：链级、节点级、静态碰撞体
inline void tweak_hot(Model& m) {
    m.chains[0].gravity = 0.006f;
    m.chains[0].stiffness = 0.03f;
    m.chains[1].wind_coeff = 0.5f;
    m.chains[1].air_resistance = 0.08f;
    m.chains[2].chain_friction = 0.25f;
    m.chains[0].local_root_offset = MiyuraVec3{0.001f, 0.0f, 0.0f};
    m.nodes[0][1].weight = 1.5f;
    m.nodes[0][2].rest_length = 0.11f;
    m.nodes[1][0].collision_radius = 0.03f;
    m.nodes[0][0].hinge_max[0] = 2.5f;
    m.prim[0][0].radius = 0.06f;
    m.prim[2][0].radius = 0.04f;
    m.sec[1][0].point_a = MiyuraVec3{0.0f, 0.01f, 0.0f};
    m.finalize();
}

// ---------------------------------------------------------------- 帧
inline Frame mkframe(const Model& m, uint64_t idx, float dt = 1.0f) {
    Frame f = make_frame(m, idx, dt);
    for (uint32_t id : {7u, 8u, 9u, 10u}) f.bones.push_back(MiyuraBoneTransform{id, mat_translate(0.05f, -0.1f, 0.0f)});
    f.finalize();
    return f;
}
inline Frame nanframe(const Model& m, uint64_t idx) {
    Frame f = mkframe(m, idx);
    f.forces[0] = {MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}};
    f.finalize();
    return f;
}
inline Bytes step_out(MiyuraInstance* inst, const Model& m, uint64_t idx, MiyuraStatus* st_out = nullptr) {
    Frame f = mkframe(m, idx);
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
    if (st_out) *st_out = st;
    else CHECK_EQ(st, MIYURA_OK);
    return o.bytes();
}
inline void run_steps(MiyuraInstance* inst, const Model& m, uint64_t from, uint64_t to) {
    for (uint64_t i = from; i <= to; ++i) step_out(inst, m, i);
}
inline MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof a;
    a.pause = f.in.pause;
    a.skip = f.in.skip;
    a.role_wind = f.in.role_wind;
    a.external_parent_count = f.in.external_parent_count;
    a.chain_count = f.in.chain_count;
    a.collision_bone_count = f.in.collision_bone_count;
    a.dynamic_collider_count = f.in.dynamic_collider_count;
    a.external_parent_transforms = f.in.external_parent_transforms;
    a.chains = f.in.chains;
    a.collision_bones = f.in.collision_bones;
    a.dynamic_colliders = f.in.dynamic_colliders;
    return a;
}
inline Bytes advance_out(MiyuraInstance* inst, const Model& m, uint64_t idx, float delta, uint32_t* subs) {
    Frame f = mkframe(m, idx);
    MiyuraTimeAdvanceInput a = adv_of(f);
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    CHECK_EQ(miyura_advance_time(inst, delta, &a, &o.out, subs), MIYURA_OK);
    return o.bytes();
}
inline Bytes read_out(const MiyuraInstance* inst, const Model& m) {
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xCD);
    CHECK_EQ(miyura_read_output(inst, &o.out), MIYURA_OK);
    return o.bytes();
}

// ---------------------------------------------------------------- 快照与摘要
inline Bytes save(const MiyuraInstance* inst) {
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(inst, &n), MIYURA_OK);
    Bytes b(n, 0xEE);
    CHECK_EQ(miyura_save_state(inst, b.data(), n), MIYURA_OK);
    return b;
}
inline MiyuraStatus load(MiyuraInstance* inst, const Bytes& b) {
    return miyura_load_state(inst, b.data(), static_cast<uint32_t>(b.size()));
}
inline bool state_eq(const MiyuraInstance* a, const MiyuraInstance* b) {
    uint8_t eq = 9;
    CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
    return eq == 1;
}
inline MiyuraDigestSet digests(const MiyuraInstance* inst) {
    MiyuraDigestSet d;
    std::memset(&d, 0x5A, sizeof d);
    d.struct_size = sizeof d;
    CHECK_EQ(miyura_query_digests(inst, &d), MIYURA_OK);
    return d;
}
inline bool digest_eq(const uint8_t* a, const uint8_t* b) { return std::memcmp(a, b, 32) == 0; }

// 实例的全部可观察量：整个快照字节（含包头摘要与元信息区）、五项摘要、全部帧统计记录、read_output
struct Fingerprint {
    Bytes snap;
    MiyuraDigestSet d;
    std::vector<MiyuraFrameStats> fs;  // [-1, 0.., M-1]
    Bytes out;
};
inline Fingerprint fingerprint(const MiyuraInstance* inst, const Model& m) {
    Fingerprint f;
    f.snap = save(inst);
    f.d = digests(inst);
    for (int32_t c = -1; c < static_cast<int32_t>(m.chains.size()); ++c) {
        MiyuraFrameStats s;
        std::memset(&s, 0, sizeof s);
        s.struct_size = sizeof s;
        CHECK_EQ(miyura_read_frame_stats(inst, c, &s), MIYURA_OK);
        f.fs.push_back(s);
    }
    f.out = read_out(inst, m);
    return f;
}
inline bool fp_equal(const Fingerprint& a, const Fingerprint& b) {
    return a.snap == b.snap && std::memcmp(&a.d, &b.d, sizeof a.d) == 0 && a.out == b.out &&
           a.fs.size() == b.fs.size() && std::memcmp(a.fs.data(), b.fs.data(), a.fs.size() * sizeof(MiyuraFrameStats)) == 0;
}

inline uint32_t rd32(const Bytes& b, size_t o) {
    return static_cast<uint32_t>(b[o]) | (static_cast<uint32_t>(b[o + 1]) << 8) | (static_cast<uint32_t>(b[o + 2]) << 16) |
           (static_cast<uint32_t>(b[o + 3]) << 24);
}
inline void wr32(Bytes& b, size_t o, uint32_t v) {
    for (int i = 0; i < 4; ++i) b[o + static_cast<size_t>(i)] = static_cast<uint8_t>(v >> (8 * i));
}
// 重算 payload_checksum（负载 = 128 字节之后全部字节）
inline void fix_checksum(Bytes& b) {
    uint8_t h[32];
    miyura::sha256(b.data() + 128, b.size() - 128, h);
    std::memcpy(b.data() + 0x70, h, 16);
}

// 哨兵
inline MiyuraErrorDetail sentinel_detail() {
    MiyuraErrorDetail d;
    std::memset(&d, 0x5A, sizeof d);
    d.struct_size = sizeof d;
    return d;
}
inline bool detail_untouched(const MiyuraErrorDetail& d) {
    MiyuraErrorDetail s = sentinel_detail();
    return std::memcmp(&d, &s, sizeof d) == 0;
}

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(const MiyuraInstanceConfig* cfg) {
        MiyuraStatus st = miyura_create(cfg, &p);
        CHECK_EQ(st, MIYURA_OK);
        if (st != MIYURA_OK) p = nullptr;
    }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

}  // namespace r3
