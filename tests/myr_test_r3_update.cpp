// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_update_params 与 miyura_query_digests。
// 覆盖（两入口的失败路径哨兵）、（用夹具 0x80000010/0x80000011/0x80000012 代替 X1/X2）。
// 期望值均由规格条款手算，见各用例注释。
#include <atomic>
#include <cstdint>
#include <cstring>
#include <functional>
#include <thread>
#include <vector>

#include "myr_r3_common.h"

using namespace r3;

namespace {

struct Expect {
    MiyuraStatus st;
    uint32_t stage, substage, field;
    int32_t chain, node, item, element;
};

bool detail_is(const MiyuraErrorDetail& d, const Expect& e) {
    return d.struct_size == 36 && d.status == e.st && d.stage == e.stage && d.substage == e.substage &&
           d.field_code == e.field && d.chain_index == e.chain && d.node_index == e.node && d.item_index == e.item &&
           d.element_index == e.element;
}
void report_detail(const char* what, const MiyuraErrorDetail& d) {
    char b[256];
    std::snprintf(b, sizeof b, "%s: detail status=%d stage=%u sub=%u field=0x%X chain=%d node=%d item=%d elem=%d", what,
                  d.status, d.stage, d.substage, d.field_code, d.chain_index, d.node_index, d.item_index,
                  d.element_index);
    tfw::report_fail(__FILE__, __LINE__, b);
}

// 调用 update_params，核对返回码与完整定位；实例（状态块、快照字节、五项摘要、帧统计、read_output）逐位不变
void expect_rejected(const char* what, MiyuraInstance* inst, const Model& live_model, const MiyuraInstanceConfig* cfg,
                     const Expect& e) {
    Fingerprint before = fingerprint(inst, live_model);
    MiyuraErrorDetail d = sentinel_detail();
    MiyuraStatus st = miyura_update_params(inst, cfg, &d);
    ++tfw::checks();
    if (st != e.st) {
        tfw::report_fail(__FILE__, __LINE__, std::string(what) + ": status " + std::to_string(st) + " want " + std::to_string(e.st));
    }
    ++tfw::checks();
    if (!detail_is(d, e)) report_detail(what, d);
    ++tfw::checks();
    if (!fp_equal(before, fingerprint(inst, live_model)))
        tfw::report_fail(__FILE__, __LINE__, std::string(what) + ": instance changed by a rejected update");
}

}  // namespace

// ============================================================ 仅改 HP
TEST(r3_c7a_24_hp_only_update) {
    Setup base;
    build_base_model(base.m);
    Setup hot = base;
    tweak_hot(hot.m);
    Inst A(base.config()), C(base.config());
    if (!A.p || !C.p) return;
    run_steps(A.p, base.m, 1, 5);
    run_steps(C.p, base.m, 1, 5);
    Bytes snap0 = save(A.p);
    Bytes out0 = read_out(A.p, base.m);
    MiyuraDigestSet d0 = digests(A.p);

    MiyuraErrorDetail d = sentinel_detail();
    CHECK_EQ(miyura_update_params(A.p, hot.config(), &d), MIYURA_OK);
    // 成功写全 -1 / 0，struct_size 保持
    CHECK(detail_is(d, {MIYURA_OK, 0, 0, 0, -1, -1, -1, -1}));

    // 调用前后快照基础区与 read_output 逐位不变；状态块与未更新的参照实例逐位相同
    Bytes snap1 = save(A.p);
    const size_t base_len = A.p->layout.float_end;
    CHECK(snap0.size() == snap1.size());
    CHECK(std::memcmp(snap0.data() + 128, snap1.data() + 128, base_len) == 0);
    CHECK(read_out(A.p, base.m) == out0);
    CHECK(state_eq(A.p, C.p));
    // 元信息区拓扑摘要不变、params_digest 改变；包头全量摘要随当前参数改变（仅审计）
    CHECK(std::memcmp(snap0.data() + snap0.size() - 112, snap1.data() + snap1.size() - 112, 80) == 0);
    CHECK(std::memcmp(snap0.data() + snap0.size() - 32, snap1.data() + snap1.size() - 32, 32) != 0);
    CHECK(std::memcmp(snap0.data() + 0x30, snap1.data() + 0x30, 32) != 0);
    // 摘要：拓扑两项不变；model_digest、params_digest 变；本更新不含扩展参数与时间适配，config_ext_digest 不变
    MiyuraDigestSet d1 = digests(A.p);
    CHECK(digest_eq(d0.topology_digest, d1.topology_digest));
    CHECK(digest_eq(d0.config_topology_digest, d1.config_topology_digest));
    CHECK(!digest_eq(d0.model_digest, d1.model_digest));
    CHECK(digest_eq(d0.config_ext_digest, d1.config_ext_digest));
    CHECK(!digest_eq(d0.params_digest, d1.params_digest));

    // 下一步与“创建即用新参数、载入更新前状态”的实例 D 逐位一致；且与未更新参照 C 的输出不同（新参数确已生效）
    Inst D(hot.config());
    CHECK_EQ(load(D.p, snap0), MIYURA_OK);
    Bytes oa = step_out(A.p, base.m, 6), od = step_out(D.p, base.m, 6), oc = step_out(C.p, base.m, 6);
    CHECK(oa == od);
    CHECK(oa != oc);
    CHECK(state_eq(A.p, D.p));
    CHECK(!state_eq(A.p, C.p));
    // 之后的 digests 与 D 的当前参数摘要一致
    MiyuraDigestSet da = digests(A.p), dd = digests(D.p);
    CHECK(std::memcmp(&da, &dd, sizeof da) == 0);
}

// 空更新合法返回 OK，五项摘要全不变，实例逐位不变
TEST(r3_c7a_30_empty_update_changes_nothing) {
    Setup base;
    build_base_model(base.m);
    Inst A(base.config());
    if (!A.p) return;
    run_steps(A.p, base.m, 1, 3);
    Fingerprint before = fingerprint(A.p, base.m);
    CHECK_EQ(miyura_update_params(A.p, base.config(), nullptr), MIYURA_OK);
    CHECK(fp_equal(before, fingerprint(A.p, base.m)));
}

// ============================================================ 逐类改动 TI
TEST(r3_c7a_25_topology_changes_rejected) {
    Setup base;
    build_base_model(base.m);
    Inst A(base.config());
    if (!A.p) return;
    run_steps(A.p, base.m, 1, 3);

    struct Case {
        const char* name;
        std::function<void(Model&)> mut;
        Expect e;
    };
    auto J = [](uint32_t field, int32_t chain = -1, int32_t node = -1, int32_t item = -1) {
        return Expect{MIYURA_ERR_INVALID_ARGUMENT, 9, 10, field, chain, node, item, -1};
    };
    std::vector<Case> cases;
    cases.push_back({"run_mode", [](Model& m) { m.cfg.run_mode = MIYURA_RUN_MODE_FAST; }, J(MIYURA_FIELD_CONFIG_RUN_MODE)});
    cases.push_back({"ta.policy", [](Model& m) {
                         auto& t = m.cfg.time_adapter;
                         t.policy = MIYURA_TIME_POLICY_VARIABLE_DIRECT;
                         t.fixed_step_ref_frames = 0.0f;
                         t.max_substeps = 1;
                         t.max_variable_step_ref_frames = 2.0f;
                     }, J(MIYURA_FIELD_TA_POLICY)});
    cases.push_back({"ta.ref_frame_rate_hz", [](Model& m) { m.cfg.time_adapter.ref_frame_rate_hz = 60.0f; },
                     J(MIYURA_FIELD_TA_REF_FRAME_RATE_HZ)});
    cases.push_back({"ta.fixed_step_ref_frames", [](Model& m) { m.cfg.time_adapter.fixed_step_ref_frames = 2.0f; },
                     J(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES)});
    cases.push_back({"ta.max_substeps", [](Model& m) { m.cfg.time_adapter.max_substeps = 3; }, J(MIYURA_FIELD_TA_MAX_SUBSTEPS)});
    cases.push_back({"ta.teleport_distance", [](Model& m) { m.cfg.time_adapter.teleport_distance_threshold = 6.0f; },
                     J(MIYURA_FIELD_TA_TELEPORT_DISTANCE_THRESHOLD)});
    cases.push_back({"ta.teleport_angle", [](Model& m) { m.cfg.time_adapter.teleport_angle_threshold_rad = 1.0f; },
                     J(MIYURA_FIELD_TA_TELEPORT_ANGLE_THRESHOLD_RAD)});
    cases.push_back({"chain_count", [](Model& m) { m.add_chain(2, 0.1f); }, J(MIYURA_FIELD_MODEL_CHAIN_COUNT)});
    cases.push_back({"chain2.has_external_parent", [](Model& m) {
                         m.chains[2].has_external_parent = 1;
                         m.chains[2].parent_ref = MiyuraNodeRef{0, 0, 0, {0, 0, 0}};
                     }, J(MIYURA_FIELD_CHAIN_HAS_EXTERNAL_PARENT, 2)});
    cases.push_back({"chain1.collision_mode", [](Model& m) { m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2; },
                     J(MIYURA_FIELD_CHAIN_COLLISION_MODE, 1)});
    cases.push_back({"chain0.compute_mode", [](Model& m) { m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED; },
                     J(MIYURA_FIELD_CHAIN_COMPUTE_MODE, 0)});
    cases.push_back({"chain0.first_pass_priority", [](Model& m) { m.chains[0].first_pass_priority = 0; },
                     J(MIYURA_FIELD_CHAIN_FIRST_PASS_PRIORITY, 0)});
    cases.push_back({"chain0.stage_a_refresh_matrices", [](Model& m) { m.chains[0].stage_a_refresh_matrices = 1; },
                     J(MIYURA_FIELD_CHAIN_STAGE_A_REFRESH_MATRICES, 0)});
    cases.push_back({"chain0.has_terminal_bone", [](Model& m) { m.chains[0].has_terminal_bone = 1; },
                     J(MIYURA_FIELD_CHAIN_HAS_TERMINAL_BONE, 0)});
    cases.push_back({"chain2.parent_ref.chain_index", [](Model& m) { m.chains[2].parent_ref.chain_index = 1; },
                     J(MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, 2)});
    cases.push_back({"chain2.parent_ref.node_index", [](Model& m) { m.chains[2].parent_ref.node_index = 3; },
                     J(MIYURA_FIELD_CHAIN_PARENT_REF_NODE_INDEX, 2)});
    cases.push_back({"chain0.node_count", [](Model& m) {
                         m.chains[0].node_count = 5;
                         m.nodes[0].push_back(default_node(0.1f));
                     }, J(MIYURA_FIELD_CHAIN_NODE_COUNT, 0)});
    cases.push_back({"chain1.target_chain_index", [](Model& m) { m.chains[1].target_chain_index = 0; },
                     J(MIYURA_FIELD_CHAIN_TARGET_CHAIN_INDEX, 1)});
    cases.push_back({"chain1.primary_collider_count", [](Model& m) {
                         MiyuraStaticCollider s = m.prim[0][0];
                         m.prim[1].push_back(s);
                     }, J(MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_COUNT, 1)});
    cases.push_back({"chain0.secondary_collider_count", [](Model& m) {
                         MiyuraStaticCollider s = m.sec[1][0];
                         m.sec[0].push_back(s);
                     }, J(MIYURA_FIELD_CHAIN_SECONDARY_ENV_COLLIDER_COUNT, 0)});
    cases.push_back({"node.rotation_axis_order", [](Model& m) { m.nodes[0][1].rotation_axis_order = MIYURA_AXIS_ORDER_YZ; },
                     J(MIYURA_FIELD_NODE_ROTATION_AXIS_ORDER, 0, 2)});
    cases.push_back({"node.companion_count", [](Model& m) { m.comps[2][0].push_back(MiyuraCompanionRef{0, 1}); },
                     J(MIYURA_FIELD_NODE_COMPANION_COUNT, 2, 1)});
    cases.push_back({"node.companion.chain_index", [](Model& m) { m.comps[1][1][0].chain_index = 2; },
                     J(MIYURA_FIELD_NODE_COMPANION_CHAIN_INDEX, 1, 2, 0)});
    cases.push_back({"node.companion.node_index", [](Model& m) { m.comps[1][1][0].node_index = 3; },
                     J(MIYURA_FIELD_NODE_COMPANION_NODE_INDEX, 1, 2, 0)});
    cases.push_back({"node.orient.enabled", [](Model& m) { m.nodes[0][0].orient_ref = MiyuraOrientRefDesc{}; },
                     J(MIYURA_FIELD_NODE_ORIENT_ENABLED, 0, 1)});
    cases.push_back({"node.orient.target_n.node_index", [](Model& m) { m.nodes[0][0].orient_ref.target_n.node_index = 2; },
                     J(MIYURA_FIELD_NODE_ORIENT_TARGET(0u, 1u), 0, 1)});
    cases.push_back({"node.orient.target_r.chain_index", [](Model& m) { m.nodes[0][0].orient_ref.target_r.chain_index = 1; },
                     J(MIYURA_FIELD_NODE_ORIENT_TARGET(4u, 0u), 0, 1)});
    cases.push_back({"primary.type", [](Model& m) {
                         m.prim[0][0].type = MIYURA_COLLIDER_PLANE;
                         m.prim[0][0].point_b = MiyuraVec3{0.0f, 0.0f, 1.0f};
                     }, J(MIYURA_FIELD_PRIMARY_TYPE, 0, -1, 0)});
    cases.push_back({"primary.bone_id_a", [](Model& m) { m.prim[0][0].bone_id_a = 11; },
                     J(MIYURA_FIELD_PRIMARY_BONE_ID_A, 0, -1, 0)});
    cases.push_back({"primary.bone_id_b", [](Model& m) { m.prim[2][0].bone_id_b = 11; },
                     J(MIYURA_FIELD_PRIMARY_BONE_ID_B, 2, -1, 0)});
    cases.push_back({"secondary.bone_id_a", [](Model& m) { m.sec[1][0].bone_id_a = 11; },
                     J(MIYURA_FIELD_SECONDARY_BONE_ID_A, 1, -1, 0)});
    for (const Case& c : cases) {
        Setup t = base;
        c.mut(t.m);
        expect_rejected(c.name, A.p, base.m, t.config(), c.e);
    }
    // 对照：同样改动恢复为原值后仍可成功（拒收未留下任何痕迹）
    CHECK_EQ(miyura_update_params(A.p, base.config(), nullptr), MIYURA_OK);
}

// ============================================================ 扩展层 ⑨(j)
TEST(r3_c7a_25_extension_layer) {
    Setup base;
    build_base_model(base.m);
    base.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
    base.add_ext(FX_H, blk4());
    Inst A(base.config());
    if (!A.p) return;
    run_steps(A.p, base.m, 1, 3);
    auto J = [](uint32_t field, int32_t item = -1) {
        return Expect{MIYURA_ERR_INVALID_ARGUMENT, 9, 10, field, -1, -1, item, -1};
    };

    // extension_count 不等 → CONFIG_EXTENSION_COUNT，全索引 -1
    {
        Setup t = base;
        t.ids.pop_back();
        t.pr.pop_back();
        expect_rejected("count fewer", A.p, base.m, t.config(), J(MIYURA_FIELD_CONFIG_EXTENSION_COUNT));
        Setup u = base;
        u.add_ext(FX_S, blk4());
        expect_rejected("count more", A.p, base.m, u.config(), J(MIYURA_FIELD_CONFIG_EXTENSION_COUNT));
    }
    // id 不在启用集合：下标 k = 1 → EXT_ID，item_index = 1
    {
        Setup t = base;
        t.ids[1] = FX_S;
        expect_rejected("id not enabled", A.p, base.m, t.config(), J(MIYURA_FIELD_EXT_ID, 1));
    }
    // 拓扑字段 topo_count 改变 → 官方记 (id<<16)|0x7FFF，私有统一 0x0A01；item_index = 数组下标
    {
        Setup t = base;
        t.pr[0] = topo_hot({1.0f, 2.0f, 3.0f});
        expect_rejected("topology projection differs", A.p, base.m, t.config(), J(MIYURA_FIELD_EXT_PRIVATE_PARAMS, 0));
        // 换排列后下标变化：item_index 是新数组中的下标（k = 1）
        Setup u = base;
        std::swap(u.ids[0], u.ids[1]);
        std::swap(u.pr[0], u.pr[1]);
        u.pr[1] = topo_hot({1.0f, 2.0f, 3.0f});
        expect_rejected("topology differs (swapped order)", A.p, base.m, u.config(), J(MIYURA_FIELD_EXT_PRIVATE_PARAMS, 1));
    }
    // ⑨(b)–(h) 错误优先于 ⑨(j)：同时含 TI 改动与热字段非有限 → ⑨(h1) INVALID_DOMAIN，elem 为 hot 下标
    {
        Setup t = base;
        t.pr[0] = topo_hot({1.0f, tfw::ffrom(0x7fc00000u), 3.0f});
        expect_rejected("h1 before j", A.p, base.m, t.config(),
                        Expect{MIYURA_ERR_INVALID_DOMAIN, 9, 8, MIYURA_FIELD_EXT_PRIVATE_PARAMS, -1, -1, 0, 1});
        Setup w = base;
        w.m.chains[0].gravity = -1.0f;                 // ⑨(f) 数值域错误
        w.m.chains[1].first_pass_priority = 0;         // 同时含 TI 改动
        expect_rejected("f before j", A.p, base.m, w.config(),
                        Expect{MIYURA_ERR_INVALID_DOMAIN, 9, 6, MIYURA_FIELD_CHAIN_GRAVITY, 0, -1, -1, -1});
    }
    // 仅调换 extensions[] 顺序：成功（按 id 集合匹配），且等价于空更新（五项摘要不变）
    MiyuraDigestSet d0 = digests(A.p);
    {
        Setup t = base;
        std::swap(t.ids[0], t.ids[1]);
        std::swap(t.pr[0], t.pr[1]);
        CHECK_EQ(miyura_update_params(A.p, t.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = digests(A.p);
        CHECK(std::memcmp(&d0, &d1, sizeof d0) == 0);
    }
    // 改热字段成功：config_ext_digest 与 params_digest 变；拓扑两项与 model_digest 不变；扩展私有状态（类别 H 初值）不变
    {
        const miyura::ext::ExtSlot& hs = A.p->ext.slots[1];  // FX_H 排在 FX_TOPO_HOT 之后（id 升序）
        float before[3];
        std::memcpy(before, A.p->state + hs.state_offset, 12);
        Setup t = base;
        t.pr[0] = topo_hot({7.0f, 8.0f});
        CHECK_EQ(miyura_update_params(A.p, t.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = digests(A.p);
        CHECK(digest_eq(d0.topology_digest, d1.topology_digest));
        CHECK(digest_eq(d0.config_topology_digest, d1.config_topology_digest));
        CHECK(digest_eq(d0.model_digest, d1.model_digest));
        CHECK(!digest_eq(d0.config_ext_digest, d1.config_ext_digest));
        CHECK(!digest_eq(d0.params_digest, d1.params_digest));
        float after[3];
        std::memcpy(after, A.p->state + hs.state_offset, 12);
        CHECK(std::memcmp(before, after, 12) == 0);
        // 当前参数块已换成新值（内部可见）
        const miyura::ext::ExtSlot& ts = A.p->ext.slots[0];
        CHECK_EQ(ts.params_bytes, 16u);
        CHECK(std::memcmp(ts.params, t.pr[0].data(), 16) == 0);
        // 热更新后更新前导出的快照仍可加载
        Inst B(base.config());
        run_steps(B.p, base.m, 1, 2);
        Bytes snap = save(B.p);
        CHECK_EQ(load(A.p, snap), MIYURA_OK);
        MiyuraDigestSet d2 = digests(A.p);
        CHECK(std::memcmp(&d1, &d2, sizeof d1) == 0);  // 加载不改当前参数
        CHECK(std::memcmp(A.p->ext.slots[0].params, t.pr[0].data(), 16) == 0);
    }
}

// ============================================================ 校验与 out_detail 规则
TEST(r3_c7a_26_validation_and_out_detail) {
    Setup base;
    build_base_model(base.m);
    Inst A(base.config());
    if (!A.p) return;
    run_steps(A.p, base.m, 1, 2);
    Fingerprint fp = fingerprint(A.p, base.m);

    // NaN、负半径、weight < 1e-6f：与 create / validate 同码同定位
    struct Bad {
        const char* name;
        std::function<void(Model&)> mut;
        MiyuraStatus st;
    };
    std::vector<Bad> bad;
    bad.push_back({"NaN gravity", [](Model& m) { m.chains[0].gravity = tfw::ffrom(0x7fc00000u); }, MIYURA_ERR_INVALID_DOMAIN});
    bad.push_back({"negative radius", [](Model& m) { m.nodes[0][0].collision_radius = -0.01f; }, MIYURA_ERR_INVALID_DOMAIN});
    bad.push_back({"weight < 1e-6", [](Model& m) { m.nodes[1][0].weight = 1e-7f; }, MIYURA_ERR_INVALID_DOMAIN});
    bad.push_back({"collider radius NaN", [](Model& m) { m.prim[0][0].radius = tfw::ffrom(0x7fc00000u); }, MIYURA_ERR_INVALID_DOMAIN});
    for (const Bad& b : bad) {
        Setup t = base;
        b.mut(t.m);
        const MiyuraInstanceConfig* cfg = t.config();
        MiyuraErrorDetail dv = sentinel_detail(), du = sentinel_detail();
        MiyuraStatus sv = miyura_validate_config(cfg, &dv);
        MiyuraStatus su = miyura_update_params(A.p, cfg, &du);
        MiyuraInstance* created = nullptr;
        MiyuraStatus sc = miyura_create(cfg, &created);
        CHECK_EQ(sv, b.st);
        CHECK_EQ(su, b.st);
        CHECK_EQ(sc, b.st);
        CHECK(std::memcmp(&dv, &du, sizeof dv) == 0);  // 定位逐位相同
        CHECK(du.stage == 9 && du.substage == 6);
        CHECK(fp_equal(fp, fingerprint(A.p, base.m)));
    }
    // instance == NULL：NULL_POINTER 且不写 *out_detail
    {
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_update_params(nullptr, base.config(), &d), MIYURA_ERR_NULL_POINTER);
        CHECK(detail_untouched(d));
        CHECK_EQ(miyura_update_params(nullptr, nullptr, &d), MIYURA_ERR_NULL_POINTER);
        CHECK(detail_untouched(d));
    }
    // new_config == NULL：NULL_POINTER；按“对 new_config 的裁决”写出 CONFIG_PTR；out_detail 过小或为空则不写
    {
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, nullptr, &d), MIYURA_ERR_NULL_POINTER);
        CHECK(detail_is(d, {MIYURA_ERR_NULL_POINTER, 1, 0, MIYURA_FIELD_CONFIG_PTR, -1, -1, -1, -1}));
        MiyuraErrorDetail s = sentinel_detail();
        s.struct_size = 35;
        MiyuraErrorDetail s0 = s;
        CHECK_EQ(miyura_update_params(A.p, nullptr, &s), MIYURA_ERR_NULL_POINTER);
        CHECK(std::memcmp(&s, &s0, sizeof s) == 0);
        CHECK_EQ(miyura_update_params(A.p, nullptr, nullptr), MIYURA_ERR_NULL_POINTER);
    }
    // out_detail->struct_size == 35：② 最先报 INVALID_STRUCT_SIZE（即使配置合法），零写出，实例不变
    {
        MiyuraErrorDetail s = sentinel_detail();
        s.struct_size = 35;
        MiyuraErrorDetail s0 = s;
        CHECK_EQ(miyura_update_params(A.p, base.config(), &s), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(std::memcmp(&s, &s0, sizeof s) == 0);
        CHECK(fp_equal(fp, fingerprint(A.p, base.m)));
    }
    // new_config 自身 struct_size 非法：② 写出 CONFIG_STRUCT_SIZE
    {
        Setup t = base;
        const MiyuraInstanceConfig* cfg = t.config();
        t.m.cfg.struct_size = 63;
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, cfg, &d), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(detail_is(d, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_CONFIG_STRUCT_SIZE, -1, -1, -1, -1}));
        t.m.cfg.struct_size = 64;
        Setup u = base;
        const MiyuraInstanceConfig* ucfg = u.config();
        u.m.cfg.profile_version = 3;  // 档案 2 已支持
        d = sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, ucfg, &d), MIYURA_ERR_UNSUPPORTED_VERSION);
        CHECK(detail_is(d, {MIYURA_ERR_UNSUPPORTED_VERSION, 3, 0, MIYURA_FIELD_CONFIG_PROFILE_VERSION, -1, -1, -1, -1}));
    }
    // 并发守卫被占用：INSTANCE_IN_USE，零写出（⑤ 位于 ⑨ 之前，故即使配置非法也先报占用）
    {
        Setup t = base;
        t.m.chains[0].gravity = -1.0f;
        const MiyuraInstanceConfig* cfg = t.config();
        CHECK(miyura::guard_acquire(A.p));
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, cfg, &d), MIYURA_ERR_INSTANCE_IN_USE);
        CHECK(detail_untouched(d));
        CHECK_EQ(miyura_update_params(A.p, base.config(), &d), MIYURA_ERR_INSTANCE_IN_USE);
        CHECK(detail_untouched(d));
        // ①②③ 位于 ⑤ 之前：此时 new_config 为空仍先报空并写出
        CHECK_EQ(miyura_update_params(A.p, nullptr, &d), MIYURA_ERR_NULL_POINTER);
        miyura::guard_release(A.p);
        CHECK(fp_equal(fp, fingerprint(A.p, base.m)));
    }
    // out_detail->struct_size == 48：只写偏移 4..35，字节 36..47 与 struct_size 保持（成功与失败）
    {
        struct Big {
            MiyuraErrorDetail d;
            uint8_t tail[12];
        } b;
        std::memset(&b, 0xA5, sizeof b);
        b.d.struct_size = 48;
        Setup t = base;
        tweak_hot(t.m);
        CHECK_EQ(miyura_update_params(A.p, t.config(), &b.d), MIYURA_OK);
        CHECK_EQ(b.d.struct_size, 48u);
        for (int i = 0; i < 12; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
        CHECK_EQ(b.d.stage, 0u);
        Setup u = base;
        u.m.chains[0].gravity = -1.0f;
        std::memset(&b, 0xA5, sizeof b);
        b.d.struct_size = 48;
        CHECK_EQ(miyura_update_params(A.p, u.config(), &b.d), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(b.d.struct_size, 48u);
        for (int i = 0; i < 12; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
        CHECK_EQ(b.d.stage, 9u);
    }
}

// ============================================================ 与步进事务、延迟预热、策略 2
TEST(r3_c7a_27_update_vs_step_transactions) {
    Setup base;
    build_base_model(base.m);
    Setup hot = base;
    tweak_hot(hot.m);
    Inst A(base.config()), D(hot.config());
    if (!A.p || !D.p) return;
    run_steps(A.p, base.m, 1, 3);
    Bytes snap0 = save(A.p);
    CHECK_EQ(load(D.p, snap0), MIYURA_OK);  // D 以新参数起算同一状态
    CHECK_EQ(miyura_update_params(A.p, hot.config(), nullptr), MIYURA_OK);
    MiyuraDigestSet dup = digests(A.p);

    // 步进 NaN 回滚不撤销已生效的热更新：状态与统计回到调用前，摘要仍是更新后的摘要
    {
        Bytes pre = save(A.p);
        Frame f = nanframe(base.m, 4);
        Output o(total_nodes(base.m), total_terminals(base.m));
        CHECK_EQ(miyura_step(A.p, &f.in, &o.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK(save(A.p) == pre);
        MiyuraDigestSet now = digests(A.p);
        CHECK(std::memcmp(&now, &dup, sizeof now) == 0);
    }
    // skip == 1 的步进不消耗热更新（也不改状态）；之后的正常步进采用新参数，与 D 逐位一致
    {
        Frame f = mkframe(base.m, 4);
        f.in.skip = 1;
        Output o(total_nodes(base.m), total_terminals(base.m));
        Bytes pre = save(A.p);
        CHECK_EQ(miyura_step(A.p, &f.in, &o.out), MIYURA_OK);
        CHECK(save(A.p) == pre);
    }
    CHECK(step_out(A.p, base.m, 4) == step_out(D.p, base.m, 4));
    CHECK(state_eq(A.p, D.p));
    // 策略 2 多子步与延迟预热轮同用新参数：A（热更新）与 D（创建即新参数）逐位一致
    CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
    CHECK_EQ(miyura_set_deferred_warmup(D.p, 3), MIYURA_OK);
    uint32_t sa = 0, sd = 0;
    Bytes oa = advance_out(A.p, base.m, 5, 3.5f / 64.0f, &sa);
    Bytes od = advance_out(D.p, base.m, 5, 3.5f / 64.0f, &sd);
    CHECK(sa >= 2u);
    CHECK_EQ(sa, sd);
    CHECK(oa == od);
    CHECK(state_eq(A.p, D.p));
    // miyura_warmup 同样采用新参数
    {
        Frame f = mkframe(base.m, 6);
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
        CHECK_EQ(miyura_warmup(A.p, &w, 5, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_warmup(D.p, &w, 5, nullptr), MIYURA_OK);
        CHECK(state_eq(A.p, D.p));
    }
}

// ============================================================ 并发与批量
TEST(r3_c7a_28_concurrency_and_batch) {
    Setup base;
    build_base_model(base.m);
    Setup hot = base;
    tweak_hot(hot.m);
    // 不同实例并发热更新：全部成功
    {
        Inst A(base.config()), B(base.config());
        if (!A.p || !B.p) return;
        const MiyuraInstanceConfig* cfg = hot.config();
        std::atomic<int> bad{0};
        auto worker = [&](MiyuraInstance* p) {
            for (int i = 0; i < 2000; ++i)
                if (miyura_update_params(p, cfg, nullptr) != MIYURA_OK) ++bad;
        };
        std::thread t1(worker, A.p), t2(worker, B.p);
        t1.join();
        t2.join();
        CHECK_EQ(bad.load(), 0);
    }
    // 同实例：占用时冲突；两线程并发 update 与 step，结果只有 OK / INSTANCE_IN_USE，成功方等价串行
    {
        Inst A(base.config());
        if (!A.p) return;
        const MiyuraInstanceConfig* cfg = hot.config();
        CHECK(miyura::guard_acquire(A.p));
        CHECK_EQ(miyura_update_params(A.p, cfg, nullptr), MIYURA_ERR_INSTANCE_IN_USE);
        miyura::guard_release(A.p);
        std::atomic<int> bad_status{0}, upd_ok{0};
        std::atomic<bool> done{false};
        std::thread upd([&] {
            while (!done.load()) {
                MiyuraStatus s = miyura_update_params(A.p, cfg, nullptr);
                if (s == MIYURA_OK) ++upd_ok;
                else if (s != MIYURA_ERR_INSTANCE_IN_USE) ++bad_status;
            }
        });
        uint64_t idx = 1;
        Frame f;
        Output o(total_nodes(base.m), total_terminals(base.m));
        while (idx <= 60) {
            f = mkframe(base.m, idx);
            MiyuraStatus s = miyura_step(A.p, &f.in, &o.out);
            if (s == MIYURA_OK) ++idx;
            else if (s != MIYURA_ERR_INSTANCE_IN_USE) { ++bad_status; break; }
        }
        done.store(true);
        upd.join();
        CHECK_EQ(bad_status.load(), 0);
    }
    // 批量：批前各热更新与逐个单步逐位一致
    {
        Inst A1(base.config()), A2(base.config()), B1(base.config()), B2(base.config());
        if (!A1.p || !A2.p || !B1.p || !B2.p) return;
        for (MiyuraInstance* p : {A1.p, A2.p, B1.p, B2.p}) run_steps(p, base.m, 1, 3);
        const MiyuraInstanceConfig* cfg = hot.config();
        CHECK_EQ(miyura_update_params(A1.p, cfg, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_update_params(A2.p, cfg, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_update_params(B1.p, cfg, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_update_params(B2.p, cfg, nullptr), MIYURA_OK);
        Frame f = mkframe(base.m, 4);
        Output oa1(total_nodes(base.m), total_terminals(base.m)), oa2(total_nodes(base.m), total_terminals(base.m));
        MiyuraInstance* pair[2] = {A1.p, A2.p};
        MiyuraFrameInput ins[2] = {f.in, f.in};
        MiyuraFrameOutput outs[2] = {oa1.out, oa2.out};
        uint32_t first = 0;
        CHECK_EQ(miyura_step_batch(pair, ins, outs, 2, &first), MIYURA_OK);
        Bytes ob1 = step_out(B1.p, base.m, 4), ob2 = step_out(B2.p, base.m, 4);
        CHECK(oa1.bytes() == ob1);
        CHECK(oa2.bytes() == ob2);
        CHECK(state_eq(A1.p, B1.p));
        CHECK(state_eq(A2.p, B2.p));
        // 批内回滚不撤销已生效的参数：第 2 实例 NaN 使整批回滚，两实例状态不变，摘要仍为更新后值
        MiyuraDigestSet dd = digests(A1.p);
        Bytes s1 = save(A1.p), s2 = save(A2.p);
        Frame ok = mkframe(base.m, 5), nan = nanframe(base.m, 5);
        MiyuraFrameInput bi[2] = {ok.in, nan.in};
        CHECK_EQ(miyura_step_batch(pair, bi, outs, 2, &first), MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK_EQ(first, 1u);
        CHECK(save(A1.p) == s1 && save(A2.p) == s2);
        MiyuraDigestSet dn = digests(A1.p);
        CHECK(std::memcmp(&dd, &dn, sizeof dd) == 0);
    }
}

// ============================================================ 摘要查询
namespace {
// 手写字节流（小端）：与核心实现无关的独立编码，用于手算对照
struct Stream {
    miyura::Sha256 h;
    Bytes raw;
    void u8(uint8_t v) { raw.push_back(v); h.u8(v); }
    void u32(uint32_t v) { for (int i = 0; i < 4; ++i) raw.push_back(static_cast<uint8_t>(v >> (8 * i))); h.u32(v); }
    void f32(float v) { u32(tfw::fbits(v)); }
    void ascii(const char* s, size_t n) { for (size_t i = 0; i < n; ++i) raw.push_back(static_cast<uint8_t>(s[i])); h.update(s, n); }
    void digest(uint8_t out[32]) { h.finish(out); }
};
}  // namespace

TEST(r3_c7a_30_query_digests) {
    Setup base;
    build_base_model(base.m);
    base.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
    base.add_ext(FX_H, blk4());
    const MiyuraInstanceConfig* cfg = base.config();
    Inst A(cfg);
    if (!A.p) return;
    MiyuraDigestSet d = digests(A.p);

    // model_digest 与 miyura_compute_model_digest 一致
    uint8_t md[32];
    CHECK_EQ(miyura_compute_model_digest(cfg->model, cfg->profile_version, md), MIYURA_OK);
    CHECK(digest_eq(d.model_digest, md));
    // config_ext_digest（手算，含扩展 id/version/params_bytes/params，按 id 升序）
    {
        Stream s;
        const MiyuraTimeAdapterConfig& t = cfg->time_adapter;
        s.ascii("SOYOGICE", 8);
        s.u32(1);
        s.u32(t.policy); s.f32(t.ref_frame_rate_hz); s.f32(t.fixed_step_ref_frames); s.u32(t.max_substeps);
        s.f32(t.max_variable_step_ref_frames); s.f32(t.teleport_distance_threshold); s.f32(t.teleport_angle_threshold_rad);
        s.u32(2);
        s.u32(FX_TOPO_HOT); s.u32(1); s.u32(16);
        for (uint32_t w : base.pr[0].w) s.u32(w);
        s.u32(FX_H); s.u32(1); s.u32(4); s.u32(4);
        uint8_t cd[32];
        s.digest(cd);
        CHECK(digest_eq(d.config_ext_digest, cd));
        // params_digest
        Stream p;
        p.ascii("SOYOGIPR", 8);
        p.u32(1);
        for (int i = 0; i < 32; ++i) p.u8(md[i]);
        for (int i = 0; i < 32; ++i) p.u8(cd[i]);
        uint8_t pd[32];
        p.digest(pd);
        CHECK(digest_eq(d.params_digest, pd));
    }
    // config_topology_digest（手算）：时间适配 + 扩展按 id 升序 (id, version, topology_bytes, 投影)
    {
        Stream s;
        const MiyuraTimeAdapterConfig& t = cfg->time_adapter;
        s.ascii("SOYOGICT", 8);
        s.u32(1);
        s.u32(t.policy); s.f32(t.ref_frame_rate_hz); s.f32(t.fixed_step_ref_frames); s.u32(t.max_substeps);
        s.f32(t.max_variable_step_ref_frames); s.f32(t.teleport_distance_threshold); s.f32(t.teleport_angle_threshold_rad);
        s.u32(2);
        s.u32(FX_TOPO_HOT); s.u32(1); s.u32(4); s.u32(2);  // 投影 = topo_count = 2（4 字节）
        s.u32(FX_H); s.u32(1); s.u32(0);                   // 无拓扑字段：0 字节
        uint8_t cd[32];
        s.digest(cd);
        CHECK(digest_eq(d.config_topology_digest, cd));
    }

    // 热更新前后拓扑两项不变、其余三项变（含热字段扩展参数时 config_ext_digest 也变）
    {
        Setup hot = base;
        tweak_hot(hot.m);
        hot.pr[0] = topo_hot({1.5f, 2.0f});
        CHECK_EQ(miyura_update_params(A.p, hot.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = digests(A.p);
        CHECK(digest_eq(d.topology_digest, d1.topology_digest));
        CHECK(digest_eq(d.config_topology_digest, d1.config_topology_digest));
        CHECK(!digest_eq(d.model_digest, d1.model_digest));
        CHECK(!digest_eq(d.config_ext_digest, d1.config_ext_digest));
        CHECK(!digest_eq(d.params_digest, d1.params_digest));
        CHECK_EQ(miyura_compute_model_digest(hot.config()->model, 1, md), MIYURA_OK);
        CHECK(digest_eq(d1.model_digest, md));
        // 与创建即用新参数的实例一致
        Inst B(hot.config());
        MiyuraDigestSet db = digests(B.p);
        CHECK(std::memcmp(&d1, &db, sizeof d1) == 0);
    }

    // struct_size == 163：INVALID_STRUCT_SIZE，零写出（哨兵不变）
    {
        struct Buf {
            MiyuraDigestSet d;
            uint8_t tail[8];
        } b;
        std::memset(&b, 0x5A, sizeof b);
        Buf before = b;
        b.d.struct_size = 163;
        before.d.struct_size = 163;
        CHECK_EQ(miyura_query_digests(A.p, &b.d), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(std::memcmp(&b, &before, sizeof b) == 0);
        // struct_size == 168：写 4..163，尾部 164..167 与 struct_size 保持
        std::memset(&b, 0x5A, sizeof b);
        b.d.struct_size = 168;
        CHECK_EQ(miyura_query_digests(A.p, &b.d), MIYURA_OK);
        CHECK_EQ(b.d.struct_size, 168u);
        for (int i = 0; i < 4; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0x5Au);
        // 空指针
        MiyuraDigestSet s{};
        s.struct_size = sizeof s;
        CHECK_EQ(miyura_query_digests(nullptr, &s), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_query_digests(A.p, nullptr), MIYURA_ERR_NULL_POINTER);
        // 被占用：INSTANCE_IN_USE，零写出
        MiyuraDigestSet z;
        std::memset(&z, 0x5A, sizeof z);
        z.struct_size = sizeof z;
        MiyuraDigestSet z0 = z;
        CHECK(miyura::guard_acquire(A.p));
        CHECK_EQ(miyura_query_digests(A.p, &z), MIYURA_ERR_INSTANCE_IN_USE);
        miyura::guard_release(A.p);
        CHECK(std::memcmp(&z, &z0, sizeof z) == 0);
    }
}

// ============================================================（update_params / query_digests 部分）：全失败路径哨兵
TEST(r3_c7a_22_failure_paths_do_not_write) {
    Setup base;
    build_base_model(base.m);
    Inst A(base.config());
    if (!A.p) return;
    // query_digests 各失败路径已在 r3_c7a_30_query_digests 覆盖；此处核对 update_params 的“不写 out_detail”失败路径
    // 以及 query_digests 对 NULL 实例的 out 哨兵
    MiyuraDigestSet z;
    std::memset(&z, 0x5A, sizeof z);
    z.struct_size = sizeof z;
    MiyuraDigestSet z0 = z;
    CHECK_EQ(miyura_query_digests(nullptr, &z), MIYURA_ERR_NULL_POINTER);
    CHECK(std::memcmp(&z, &z0, sizeof z) == 0);
    MiyuraErrorDetail d = sentinel_detail();
    CHECK_EQ(miyura_update_params(nullptr, base.config(), &d), MIYURA_ERR_NULL_POINTER);
    CHECK(detail_untouched(d));
    // out_detail 为 NULL 时各路径返回码不变
    CHECK_EQ(miyura_update_params(A.p, nullptr, nullptr), MIYURA_ERR_NULL_POINTER);
    Setup t = base;
    t.m.chains[0].gravity = -1.0f;
    CHECK_EQ(miyura_update_params(A.p, t.config(), nullptr), MIYURA_ERR_INVALID_DOMAIN);
}

TFW_MAIN()
