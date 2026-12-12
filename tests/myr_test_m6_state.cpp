// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M6：状态块快照（存档部分、
// ）。全部经公开 C ABI；只有第 10 步不变量用例为构造“校验和正确但内容非法”的负载而读取实例内部布局。
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

#include "core/myr_instance.h"
#include "core/myr_sha256.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

using Bytes = std::vector<uint8_t>;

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

// ---------------------------------------------------------------- 模型
Model single_model() {
    Model m = hanging_chain(5, 0.1f);
    m.chains[0].wetness = 0.0f;
    return m;
}

// 两条链，分阶段群组管线，各带静态球与胶囊碰撞体（骨骼 1、2）
Model group_model() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.12f);
    for (uint32_t c = 0; c < 2; ++c) {
        m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        m.chains[c].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
        m.chains[c].stiffness = 0.01f;
        m.prim[c].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_SPHERE, 1, MIYURA_BONE_ID_NONE, 0.04f,
                                                 {0.02f + 0.1f * static_cast<float>(c), 0.9f, 0.0f}, {0, 0, 0}});
        m.prim[c].push_back(MiyuraStaticCollider{MIYURA_COLLIDER_CAPSULE, 1, 2, 0.03f,
                                                 {0.0f, 0.8f, 0.03f}, {0.0f, 0.7f, 0.03f}});
    }
    m.finalize();
    return m;
}

Model fixed_model(float rate = 64.0f) {
    Model m = single_model();
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    t.ref_frame_rate_hz = rate;
    t.fixed_step_ref_frames = 1.0f;
    t.max_substeps = 4;
    m.finalize();
    return m;
}

// ---------------------------------------------------------------- 输入
Frame frame_at(const Model& m, uint64_t idx, float wind = 0.3f) {
    Frame f = make_frame(m, idx, 1.0f);
    const float t = static_cast<float>(idx);
    for (size_t k = 0; k < f.parents.size(); ++k)
        f.parents[k] = mat_translate(0.2f * static_cast<float>(k) + 0.01f * t, 1.0f, 0.005f * t);
    f.in.role_wind = MiyuraVec3{wind, 0.0f, 0.5f * wind};
    bool need_bones = false;
    for (auto& v : m.prim)
        if (!v.empty()) need_bones = true;
    if (need_bones) {
        f.bones.push_back(MiyuraBoneTransform{1, mat_translate(0.01f * t, 0.0f, 0.0f)});
        f.bones.push_back(MiyuraBoneTransform{2, mat_translate(0.0f, 0.0f, 0.01f * t)});
    }
    f.finalize();
    return f;
}

Bytes step_frame(MiyuraInstance* inst, const Model& m, uint64_t idx, float wind = 0.3f, MiyuraStatus* st = nullptr) {
    Frame f = frame_at(m, idx, wind);
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraStatus s = miyura_step(inst, &f.in, &o.out);
    if (st) *st = s;
    else CHECK_EQ(s, MIYURA_OK);
    return o.bytes();
}

MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof(MiyuraTimeAdvanceInput);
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

Bytes advance_at(MiyuraInstance* inst, const Model& m, uint64_t idx, float delta, uint32_t* subs) {
    Frame f = frame_at(m, idx);
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraTimeAdvanceInput a = adv_of(f);
    CHECK_EQ(miyura_advance_time(inst, delta, &a, &o.out, subs), MIYURA_OK);
    return o.bytes();
}

// ---------------------------------------------------------------- 快照辅助
Bytes save(const MiyuraInstance* inst) {
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(inst, &n), MIYURA_OK);
    Bytes b(n, 0xEE);
    CHECK_EQ(miyura_save_state(inst, b.data(), n), MIYURA_OK);
    return b;
}

MiyuraStatus load(MiyuraInstance* inst, const Bytes& b) { return miyura_load_state(inst, b.data(), static_cast<uint32_t>(b.size())); }

bool states_equal(const MiyuraInstance* a, const MiyuraInstance* b) {
    uint8_t eq = 9;
    CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
    return eq == 1;
}

bool same(const Bytes& a, const Bytes& b) {
    long w;
    return tfw::bytes_equal(a, b, &w);
}

uint32_t rd32(const Bytes& b, size_t o) {
    return static_cast<uint32_t>(b[o]) | (static_cast<uint32_t>(b[o + 1]) << 8) | (static_cast<uint32_t>(b[o + 2]) << 16) |
           (static_cast<uint32_t>(b[o + 3]) << 24);
}
uint64_t rd64(const Bytes& b, size_t o) { return static_cast<uint64_t>(rd32(b, o)) | (static_cast<uint64_t>(rd32(b, o + 4)) << 32); }
uint32_t rd16(const Bytes& b, size_t o) { return static_cast<uint32_t>(b[o]) | (static_cast<uint32_t>(b[o + 1]) << 8); }

void fix_checksum(Bytes& b) {
    uint8_t h[32];
    miyura::sha256(b.data() + 128, b.size() - 128, h);
    std::memcpy(b.data() + 0x70, h, 16);
}

}  // namespace

// ---------------------------------------------------------------------------------------------- 查询与存档入口
TEST(m6_query_and_save_entry) {
    Model m = single_model();
    Inst I(m);
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
    MiyuraInstanceLayout lay{};
    lay.struct_size = sizeof lay;
    CHECK_EQ(miyura_query_instance_layout(I.p, &lay), MIYURA_OK);
    CHECK_EQ(n, lay.state_bytes);
    CHECK(n > 128u);
    CHECK_EQ(miyura_query_state_size(nullptr, &n), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_query_state_size(I.p, nullptr), MIYURA_ERR_NULL_POINTER);

    Bytes buf(n, 0x5A);
    Bytes sentinel(buf);
    CHECK_EQ(miyura_save_state(I.p, buf.data(), n - 1), MIYURA_ERR_BUFFER_TOO_SMALL);
    CHECK(same(buf, sentinel));  // 缓冲不被写
    CHECK_EQ(miyura_save_state(I.p, buf.data(), 0), MIYURA_ERR_BUFFER_TOO_SMALL);
    CHECK(same(buf, sentinel));
    CHECK_EQ(miyura_save_state(nullptr, buf.data(), n), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_save_state(I.p, nullptr, n), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_load_state(nullptr, buf.data(), n), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_load_state(I.p, nullptr, n), MIYURA_ERR_NULL_POINTER);
    // 缓冲比需要的大：成功，且只写前 n 字节
    Bytes big(n + 16, 0x77);
    CHECK_EQ(miyura_save_state(I.p, big.data(), n + 16), MIYURA_OK);
    for (size_t i = n; i < big.size(); ++i) CHECK_EQ(big[i], 0x77);
    // 存档不改变实例
    Inst J(m);
    CHECK(states_equal(I.p, J.p));
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c8_1_header_layout) {
    Model m = group_model();
    Inst I(m);
    for (uint64_t i = 1; i <= 3; ++i) step_frame(I.p, m, i);
    Bytes b = save(I.p);
    CHECK(std::memcmp(b.data(), "SOYOGIST", 8) == 0);
    CHECK_EQ(rd32(b, 0x08), 128u);
    CHECK_EQ(rd32(b, 0x0C), static_cast<uint32_t>(b.size()));
    CHECK_EQ(rd16(b, 0x10), static_cast<uint32_t>(MIYURA_ABI_MAJOR));
    CHECK_EQ(rd16(b, 0x12), 1u);  // v1.1 包头 abi_minor = max(1, 启用扩展引入次版本)（原 过渡值 0）
    CHECK_EQ(rd32(b, 0x14), 1u);
    CHECK_EQ(rd32(b, 0x18), 1u);
    CHECK_EQ(rd32(b, 0x1C), 0u);  // run_mode == REFERENCE
    CHECK_EQ(rd32(b, 0x20), 2u);  // flags：位 1 META_REGION_PRESENT 恒 1，无扩展则位 0 为 0（原 1.0 为 0）
    CHECK_EQ(rd32(b, 0x24), 0u);
    CHECK_EQ(rd64(b, 0x28), 3ull);
    uint8_t md[32];
    CHECK_EQ(miyura_compute_model_digest(&m.desc, MIYURA_PROFILE_VERSION_1, md), MIYURA_OK);
    CHECK(std::memcmp(b.data() + 0x30, md, 32) == 0);
    // config_ext_digest：手工编码流（无扩展）
    {
        miyura::Sha256 h;
        h.update("SOYOGICE", 8);
        h.u32(1);
        const MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
        h.u32(t.policy);
        h.f32(t.ref_frame_rate_hz);
        h.f32(t.fixed_step_ref_frames);
        h.u32(t.max_substeps);
        h.f32(t.max_variable_step_ref_frames);
        h.f32(t.teleport_distance_threshold);
        h.f32(t.teleport_angle_threshold_rad);
        h.u32(0);
        uint8_t cd[32];
        h.finish(cd);
        CHECK(std::memcmp(b.data() + 0x50, cd, 32) == 0);
    }
    uint8_t sum[32];
    miyura::sha256(b.data() + 128, b.size() - 128, sum);
    CHECK(std::memcmp(b.data() + 0x70, sum, 16) == 0);
    // 摘要在不同步数下保持不变；completed_steps 随步进增长
    step_frame(I.p, m, 4);
    Bytes b2 = save(I.p);
    CHECK(std::memcmp(b.data() + 0x30, b2.data() + 0x30, 64) == 0);
    CHECK_EQ(rd64(b2, 0x28), 4ull);
    // run_mode == FAST 写入创建期取值
    Model f = single_model();
    f.cfg.run_mode = MIYURA_RUN_MODE_FAST;
    Inst F(f);
    CHECK_EQ(rd32(save(F.p), 0x1C), 1u);
}

TEST(m6_c8_1_header_and_payload_corruption_rejected) {
    Model m = group_model();
    Inst X(m), Y(m), Z(m);
    for (uint64_t i = 1; i <= 4; ++i) step_frame(X.p, m, i);
    for (uint64_t i = 1; i <= 2; ++i) {
        step_frame(Y.p, m, i);
        step_frame(Z.p, m, i);
    }
    Bytes good = save(X.p);
    CHECK(!states_equal(Y.p, X.p));
    Bytes before = save(Y.p);

    auto expect_reject = [&](const Bytes& bad, const char* what) {
        MiyuraStatus s = load(Y.p, bad);
        if (s != MIYURA_ERR_INVALID_STATE_BLOB) std::printf("  not rejected: %s (status %d)\n", what, static_cast<int>(s));
        CHECK_EQ(s, MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(states_equal(Y.p, Z.p));
        CHECK(same(save(Y.p), before));
    };
    auto flip = [&](size_t byte, int bit) {
        Bytes b(good);
        b[byte] = static_cast<uint8_t>(b[byte] ^ (1u << bit));
        return b;
    };
    expect_reject(flip(0x00, 0), "magic");
    expect_reject(flip(0x07, 7), "magic last byte");
    expect_reject(flip(0x08, 3), "header_size");
    expect_reject(flip(0x0C, 0), "total_bytes");
    expect_reject(flip(0x10, 0), "abi_major");
    expect_reject(flip(0x12, 2), "abi_minor");  // abi_minor 1 -> 5 > 当前核心次版本（起核心为 3）
    expect_reject(flip(0x14, 0), "state_schema_version");
    expect_reject(flip(0x18, 0), "profile_version");
    expect_reject(flip(0x1C, 0), "run_mode");
    expect_reject(flip(0x20, 0), "flags");
    expect_reject(flip(0x23, 7), "flags high bit");
    expect_reject(flip(0x24, 0), "reserved0");
    expect_reject(flip(0x27, 7), "reserved0 high bit");
    // 包头 model_digest / config_ext_digest 在 v1.1 为“导出时当前参数”的审计摘要，不参与兼容判定（(b)(ii)）：
    // 翻转它们不再拒收（原 1.0 口径：拒收）。对应的“放行”断言见本用例末尾。
    expect_reject(flip(0x70, 0), "payload_checksum first");
    expect_reject(flip(0x7F, 7), "payload_checksum last");
    expect_reject(flip(0x28, 0), "completed_steps (header only)");
    const size_t last = good.size() - 1;
    for (size_t off : {size_t(128), size_t(129), size_t(128 + 77), (good.size() + 128) / 2, last - 1, last})
        for (int bit : {0, 5, 7}) expect_reject(flip(off, bit), "payload bit");
    // 长度类
    for (size_t n : {size_t(0), size_t(1), size_t(127), size_t(128), good.size() - 1}) {
        Bytes t(good.begin(), good.begin() + static_cast<long>(n));
        if (n == 0) {
            // 非空指针但长度 0：缓冲区仍须通过校验步骤 1 被拒
            uint8_t dummy = 0;
            CHECK_EQ(miyura_load_state(Y.p, &dummy, 0), MIYURA_ERR_INVALID_STATE_BLOB);
            CHECK(states_equal(Y.p, Z.p));
        } else {
            expect_reject(t, "truncated");
        }
    }
    Bytes longer(good);
    longer.push_back(0);
    expect_reject(longer, "extended by 1 byte");
    // 对照：好的快照可以加载，之后与 X 相等
    CHECK_EQ(load(Y.p, good), MIYURA_OK);
    CHECK(states_equal(Y.p, X.p));
    // 审计摘要翻转放行（(b)(ii)）：包头 model_digest / config_ext_digest 任一位不参与兼容判定
    for (size_t off : {size_t(0x30), size_t(0x4F), size_t(0x50), size_t(0x6F)}) {
        CHECK_EQ(load(Y.p, flip(off, 0)), MIYURA_OK);
        CHECK(states_equal(Y.p, X.p));
    }
}

// 校验和重新算过但负载内容违反不变量
TEST(m6_step10_invariants) {
    Model m = group_model();
    Inst X(m), Y(m), Z(m);
    for (uint64_t i = 1; i <= 3; ++i) step_frame(X.p, m, i);
    step_frame(Y.p, m, 1);
    step_frame(Z.p, m, 1);
    Bytes good = save(X.p);
    const miyura::StateLayout& L = X.p->layout;
    auto expect_reject = [&](Bytes bad, const char* what) {
        fix_checksum(bad);
        MiyuraStatus s = load(Y.p, bad);
        if (s != MIYURA_ERR_INVALID_STATE_BLOB) std::printf("  not rejected: %s\n", what);
        CHECK_EQ(s, MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(states_equal(Y.p, Z.p));
    };
    {  // 对照：只重算校验和而不改内容 -> 接受
        Bytes same_blob(good);
        fix_checksum(same_blob);
        CHECK_EQ(load(Y.p, same_blob), MIYURA_OK);
        CHECK(states_equal(Y.p, X.p));
        CHECK_EQ(load(Y.p, save(Z.p)), MIYURA_OK);  // Z 的快照，恢复 Y 到初始对照态
        CHECK(states_equal(Y.p, Z.p));
    }
    Bytes b(good);
    b[128 + L.completed_steps] ^= 1;
    expect_reject(b, "payload completed_steps != header");
    // v1.1 快照：基础区内嵌的创建期摘要与包头摘要允许不同（热更新后必然不同），⑩ 不再核对（原 1.0 口径：拒收）。
    // 仅重算校验和后应放行；之后用 Z 的快照把 Y 恢复到对照态。
    b = good;
    b[128 + L.model_digest + 5] ^= 1;
    fix_checksum(b);
    CHECK_EQ(load(Y.p, b), MIYURA_OK);
    b = good;
    b[128 + L.config_digest + 31] ^= 0x80;
    fix_checksum(b);
    CHECK_EQ(load(Y.p, b), MIYURA_OK);
    CHECK_EQ(load(Y.p, save(Z.p)), MIYURA_OK);
    CHECK(states_equal(Y.p, Z.p));
    b = good;
    b[128 + L.has_interp] = 2;
    expect_reject(b, "has_interp = 2");
    b = good;
    b[128 + L.has_prev_ext] = 255;
    expect_reject(b, "has_prev_ext = 255");
    for (uint32_t f : {0u, 1u, 3u, 4u}) {
        b = good;
        b[128 + L.chain_flags + f] = 2;
        expect_reject(b, "chain flag = 2");
    }
    b = good;
    b[128 + L.chain_flags + miyura::CF_RESET_REQ] = 3;
    expect_reject(b, "reset_req = 3");
    b = good;
    b[128 + L.chain_flags + miyura::CF_COUNT + miyura::CF_DONE] = 9;  // 链 1
    expect_reject(b, "chain 1 flag = 9");
    b = good;
    b[128 + L.cache_valid + 0] = 3;  // 链 0 主缓存有效项数 3 > 2
    expect_reject(b, "cache_valid > collider count");
    b = good;
    b[128 + L.cache_valid + 4] = 1;  // 链 0 二级缓存有效项数 1 > 0
    expect_reject(b, "secondary cache_valid > 0");
    b = good;
    b[128 + L.cache_type] = 0;  // 有效条目类型 0
    expect_reject(b, "valid cache entry type 0");
    b = good;
    b[128 + L.cache_type + 4] = 6;
    expect_reject(b, "cache entry type 6");
    b = good;
    b[128 + L.cache_type + 4 * 3] = 9;
    expect_reject(b, "chain 1 cache entry type 9");
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c7_7_incompatible_snapshots_rejected) {
    Model m = group_model();
    Inst X(m);
    for (uint64_t i = 1; i <= 3; ++i) step_frame(X.p, m, i);
    Bytes snap = save(X.p);

    auto expect_foreign_rejected = [&](Model& other, const char* what) {
        Inst T(other), Ref(other);
        for (uint64_t i = 1; i <= 2; ++i) {
            step_frame(T.p, other, i);
            step_frame(Ref.p, other, i);
        }
        MiyuraStatus s = load(T.p, snap);
        if (s != MIYURA_ERR_INVALID_STATE_BLOB) std::printf("  not rejected: %s\n", what);
        CHECK_EQ(s, MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(states_equal(T.p, Ref.p));
    };
    {  // 拓扑不同：一个节点的 rotation_axis_order 取反（TI）。原 1.0 用例改一个节点半径 1 ULP：
       // 半径是 HP，v1.1 起只改变 model_digest，不改变拓扑摘要，快照可加载（对应放行断言见下）
        Model o = group_model();
        o.nodes[0][1].rotation_axis_order = static_cast<uint8_t>(1u - o.nodes[0][1].rotation_axis_order);
        expect_foreign_rejected(o, "topology differs (rotation_axis_order)");
    }
    {  // 仅 HP 不同（节点半径 1 ULP）：兼容锚定拓扑摘要，加载成功且不改变目标实例的当前参数
        Model o = group_model();
        uint32_t u = tfw::fbits(o.nodes[0][1].collision_radius) + 1u;
        o.nodes[0][1].collision_radius = tfw::ffrom(u);
        Inst T(o);
        MiyuraDigestSet before{}, after{};
        before.struct_size = after.struct_size = sizeof before;
        CHECK_EQ(miyura_query_digests(T.p, &before), MIYURA_OK);
        CHECK_EQ(load(T.p, snap), MIYURA_OK);
        CHECK_EQ(miyura_query_digests(T.p, &after), MIYURA_OK);
        CHECK(std::memcmp(&before, &after, sizeof before) == 0);
    }
    {  // 时间适配策略不同
        Model o = group_model();
        o.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        o.cfg.time_adapter.ref_frame_rate_hz = 60.0f;
        o.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
        o.cfg.time_adapter.max_substeps = 4;
        expect_foreign_rejected(o, "time policy differs");
    }
    {  // 时间适配参数不同（同策略）
        Model a = fixed_model(60.0f), b = fixed_model(64.0f);
        Inst A(a), B(b);
        Bytes sa = save(A.p);
        CHECK_EQ(load(B.p, sa), MIYURA_ERR_INVALID_STATE_BLOB);
    }
    {  // run_mode 不同：REFERENCE 快照 -> FAST 实例，及反向
        Model f = group_model();
        f.cfg.run_mode = MIYURA_RUN_MODE_FAST;
        expect_foreign_rejected(f, "run_mode differs");
        Inst F(f);
        Bytes sf = save(F.p);
        Inst R(m);
        Bytes rbefore = save(R.p);
        CHECK_EQ(load(R.p, sf), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(same(save(R.p), rbefore));
    }
    {  // 拓扑不同
        Model o = single_model();
        expect_foreign_rejected(o, "different topology");
    }
    {  // 截断 1 字节
        Inst T(m), Ref(m);
        step_frame(T.p, m, 1);
        step_frame(Ref.p, m, 1);
        Bytes cut(snap.begin(), snap.end() - 1);
        CHECK_EQ(load(T.p, cut), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(states_equal(T.p, Ref.p));
    }
}

// ----------------------------------------------------------------------------------------------
namespace {
void resume_check(Model& m, float wind) {
    Inst A(m), B(m);
    for (uint64_t i = 1; i <= 10; ++i) step_frame(A.p, m, i, wind);
    Bytes snap = save(A.p);
    // B 先走到别处，再恢复
    for (uint64_t i = 1; i <= 3; ++i) step_frame(B.p, m, i, wind + 1.0f);
    CHECK_EQ(load(B.p, snap), MIYURA_OK);
    CHECK(states_equal(A.p, B.p));
    // 恢复后立即再存档，与原存档逐字节相同
    CHECK(same(save(B.p), snap));
    for (uint64_t i = 11; i <= 15; ++i) {
        Bytes oa = step_frame(A.p, m, i, wind);
        Bytes ob = step_frame(B.p, m, i, wind);
        CHECK(same(oa, ob));
    }
    CHECK(states_equal(A.p, B.p));
    CHECK(same(save(A.p), save(B.p)));
    // 恢复到全新实例（尚未步进）同样成立
    Inst C(m);
    CHECK_EQ(load(C.p, snap), MIYURA_OK);
    for (uint64_t i = 11; i <= 15; ++i) step_frame(C.p, m, i, wind);
    CHECK(states_equal(A.p, C.p));
}
}  // namespace

TEST(m6_resume_single_chain) {
    Model m = single_model();
    resume_check(m, 0.3f);
}

TEST(m6_resume_group_with_collision) {
    Model m = group_model();
    resume_check(m, 0.4f);
    // 确认碰撞缓存在存档中确实有效项（用例不是空转）
    Inst A(m);
    for (uint64_t i = 1; i <= 3; ++i) step_frame(A.p, m, i);
    const miyura::StateLayout& L = A.p->layout;
    uint32_t v;
    std::memcpy(&v, A.p->state + L.cache_valid, 4);
    CHECK_EQ(v, 2u);
}

TEST(m6_resume_fixed_substep_with_accumulator) {
    Model m = fixed_model(64.0f);
    Inst A(m), B(m);
    const float d1 = 1.5f / 64.0f;
    uint32_t sa = 99, sb = 99;
    // 累加器非零：1.5 -> 1 子步，余 0.5
    advance_at(A.p, m, 1, d1, &sa);
    advance_at(A.p, m, 2, d1, &sa);
    advance_at(A.p, m, 3, 0.25f / 64.0f, &sa);
    CHECK_EQ(sa, 0u);  // 0.5 + 0.25 < 1，零子步纯插值
    Bytes snap = save(A.p);
    // 累加器非 +0：存档中浮点区 accumulator 字段非零
    float acc;
    std::memcpy(&acc, A.p->state + A.p->layout.accumulator, 4);
    CHECK(acc > 0.0f);
    CHECK_EQ(load(B.p, snap), MIYURA_OK);
    CHECK(states_equal(A.p, B.p));
    const float seq[] = {0.5f / 64.0f, 1.25f / 64.0f, 3.0f / 64.0f, 0.0f, 0.1f / 64.0f, 70.0f / 64.0f, 0.3f / 64.0f};
    uint64_t idx = 4;
    for (float d : seq) {
        Bytes oa = advance_at(A.p, m, idx, d, &sa);
        Bytes ob = advance_at(B.p, m, idx, d, &sb);
        CHECK_EQ(sa, sb);
        CHECK(same(oa, ob));
        ++idx;
    }
    CHECK(states_equal(A.p, B.p));
    // 存档后经 miyura_read_output 读到的上一帧输出也相同
    Output oa(total_nodes(m), total_terminals(m)), ob(total_nodes(m), total_terminals(m));
    CHECK_EQ(miyura_read_output(A.p, &oa.out), MIYURA_OK);
    CHECK_EQ(miyura_read_output(B.p, &ob.out), MIYURA_OK);
    CHECK(same(oa.bytes(), ob.bytes()));
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c5_2_determinism_final_state) {
    for (int g = 0; g < 2; ++g) {
        Model m = g ? group_model() : single_model();
        Inst A(m), B(m);
        for (uint64_t i = 1; i <= 12; ++i) {
            Bytes oa = step_frame(A.p, m, i, 0.25f);
            Bytes ob = step_frame(B.p, m, i, 0.25f);
            CHECK(same(oa, ob));
        }
        CHECK(states_equal(A.p, B.p));
        CHECK(same(save(A.p), save(B.p)));
    }
}

TEST(m6_c5_5_snapshot_portability_between_instances) {
    Model m = group_model();
    Inst X(m), Y(m);
    for (uint64_t i = 1; i <= 7; ++i) step_frame(X.p, m, i);
    for (uint64_t i = 1; i <= 2; ++i) step_frame(Y.p, m, i, 0.9f);
    Bytes snap = save(X.p);
    CHECK_EQ(load(Y.p, snap), MIYURA_OK);
    for (uint64_t i = 8; i <= 12; ++i) {
        Bytes ox = step_frame(X.p, m, i, 0.15f);
        Bytes oy = step_frame(Y.p, m, i, 0.15f);
        CHECK(same(ox, oy));
    }
    CHECK(states_equal(X.p, Y.p));
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c7_14_compare_state) {
    Model m = single_model();
    Model m2 = single_model();
    m2.chains[0].gravity = 0.005f;
    Inst A(m), B(m), C(m2);
    uint8_t eq = 9;
    CHECK_EQ(miyura_compare_state(A.p, A.p, &eq), MIYURA_OK);
    CHECK_EQ(eq, 1);
    eq = 9;
    CHECK_EQ(miyura_compare_state(A.p, B.p, &eq), MIYURA_OK);
    CHECK_EQ(eq, 1);
    eq = 9;
    CHECK_EQ(miyura_compare_state(A.p, C.p, &eq), MIYURA_OK);
    CHECK_EQ(eq, 0);
    step_frame(A.p, m, 1);
    eq = 9;
    CHECK_EQ(miyura_compare_state(A.p, B.p, &eq), MIYURA_OK);
    CHECK_EQ(eq, 0);
    CHECK_EQ(miyura_compare_state(nullptr, B.p, &eq), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_compare_state(A.p, nullptr, &eq), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_compare_state(A.p, B.p, nullptr), MIYURA_ERR_NULL_POINTER);
}

TEST(m6_c7_14_concurrent_compare_no_deadlock) {
    Model m = single_model();
    Inst A(m), B(m);
    step_frame(A.p, m, 1);
    step_frame(B.p, m, 1);
    constexpr int kIter = 100000;
    std::atomic<int> bad_status{0}, bad_eq{0}, ok_count{0}, busy_count{0};
    auto worker = [&](MiyuraInstance* a, MiyuraInstance* b) {
        for (int i = 0; i < kIter; ++i) {
            uint8_t eq = 9;
            MiyuraStatus s = miyura_compare_state(a, b, &eq);
            if (s == MIYURA_OK) {
                ++ok_count;
                if (eq != 1) ++bad_eq;
            } else if (s == MIYURA_ERR_INSTANCE_IN_USE) {
                ++busy_count;
            } else {
                ++bad_status;
            }
        }
    };
    std::thread t1(worker, A.p, B.p), t2(worker, B.p, A.p);
    t1.join();
    t2.join();
    CHECK_EQ(bad_status.load(), 0);
    CHECK_EQ(bad_eq.load(), 0);
    CHECK_EQ(ok_count.load() + busy_count.load(), 2 * kIter);
    CHECK(ok_count.load() > 0);
    std::printf("  compare: %d ok, %d in-use\n", ok_count.load(), busy_count.load());
    // 守卫已全部释放
    CHECK(states_equal(A.p, B.p));
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c7_10_step_vs_read_output_guard) {
    Model m = single_model();
    Inst A(m), Ref(m);
    constexpr uint64_t kFrames = 300;
    std::atomic<bool> done{false};
    std::atomic<int> reader_bad{0}, reader_ok{0}, reader_busy{0};
    int stepper_bad = 0, stepper_busy = 0;
    uint64_t succeeded = 0;

    std::thread reader([&] {
        Output o(total_nodes(m), total_terminals(m));
        while (!done.load()) {
            MiyuraStatus s = miyura_read_output(A.p, &o.out);
            if (s == MIYURA_OK) ++reader_ok;
            else if (s == MIYURA_ERR_INSTANCE_IN_USE) ++reader_busy;
            else ++reader_bad;
        }
    });
    std::thread stepper([&] {
        uint64_t idx = 1;
        Output o(total_nodes(m), total_terminals(m));
        while (idx <= kFrames) {
            Frame f = frame_at(m, idx);
            MiyuraStatus s = miyura_step(A.p, &f.in, &o.out);
            if (s == MIYURA_OK) {
                ++idx;
                ++succeeded;
            } else if (s == MIYURA_ERR_INSTANCE_IN_USE) {
                ++stepper_busy;
            } else {
                ++stepper_bad;
                break;
            }
        }
        done.store(true);
    });
    stepper.join();
    reader.join();
    CHECK_EQ(reader_bad.load(), 0);
    CHECK_EQ(stepper_bad, 0);
    CHECK_EQ(succeeded, kFrames);
    std::printf("  reader ok %d busy %d; stepper busy %d\n", reader_ok.load(), reader_busy.load(), stepper_busy);
    // 与成功次数一致的串行结果逐位相同
    for (uint64_t i = 1; i <= kFrames; ++i) step_frame(Ref.p, m, i);
    CHECK(states_equal(A.p, Ref.p));
}

TEST(m6_c7_10_two_readers_guard) {
    Model m = single_model();
    Inst A(m);
    step_frame(A.p, m, 1);
    constexpr int kIter = 50000;
    std::atomic<int> bad{0}, ok{0}, busy{0};
    auto worker = [&] {
        Output o(total_nodes(m), total_terminals(m));
        for (int i = 0; i < kIter; ++i) {
            MiyuraStatus s = miyura_read_output(A.p, &o.out);
            if (s == MIYURA_OK) ++ok;
            else if (s == MIYURA_ERR_INSTANCE_IN_USE) ++busy;
            else ++bad;
        }
    };
    std::thread t1(worker), t2(worker);
    t1.join();
    t2.join();
    CHECK_EQ(bad.load(), 0);
    CHECK_EQ(ok.load() + busy.load(), 2 * kIter);
    CHECK(ok.load() > 0);
    Inst Ref(m);
    step_frame(Ref.p, m, 1);
    CHECK(states_equal(A.p, Ref.p));  // 读取不改变状态
}

// ----------------------------------------------------------------------------------------------
TEST(m6_c5_4_parallel_instances_match_sequential) {
    constexpr int kInst = 4;
    constexpr uint64_t kFrames = 40;
    std::vector<Model> models;
    models.push_back(single_model());
    models.push_back(group_model());
    {
        Model a = hanging_chain(6, 0.08f);
        a.chains[0].gravity = 0.006f;
        models.push_back(std::move(a));
    }
    models.push_back(fixed_model(64.0f));
    for (auto& m : models) m.finalize();
    const float winds[kInst] = {0.3f, 0.5f, 0.1f, 0.7f};

    auto run_one = [&](int k, Bytes* out_stream, Bytes* out_snap) {
        const Model& m = models[static_cast<size_t>(k)];
        MiyuraInstance* inst = nullptr;
        if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return;
        Bytes stream;
        for (uint64_t i = 1; i <= kFrames; ++i) {
            Frame f = frame_at(m, i, winds[k]);
            Output o(total_nodes(m), total_terminals(m));
            MiyuraStatus s = miyura_step(inst, &f.in, &o.out);
            if (s != MIYURA_OK) {
                stream.push_back(0xFF);
                break;
            }
            Bytes b = o.bytes();
            stream.insert(stream.end(), b.begin(), b.end());
        }
        uint32_t n = 0;
        miyura_query_state_size(inst, &n);
        Bytes snap(n);
        miyura_save_state(inst, snap.data(), n);
        *out_stream = std::move(stream);
        *out_snap = std::move(snap);
        miyura_destroy(inst);
    };

    Bytes seq_stream[kInst], seq_snap[kInst], par_stream[kInst], par_snap[kInst];
    for (int k = 0; k < kInst; ++k) run_one(k, &seq_stream[k], &seq_snap[k]);
    {
        std::vector<std::thread> th;
        for (int k = 0; k < kInst; ++k) th.emplace_back(run_one, k, &par_stream[k], &par_snap[k]);
        for (auto& t : th) t.join();
    }
    for (int k = 0; k < kInst; ++k) {
        CHECK(!seq_stream[k].empty());
        CHECK(same(seq_stream[k], par_stream[k]));
        CHECK(same(seq_snap[k], par_snap[k]));
    }
    // 四个实例两两相异
    for (int a = 0; a < kInst; ++a)
        for (int b = a + 1; b < kInst; ++b) CHECK(!same(seq_snap[a], seq_snap[b]));
}

TFW_MAIN()
