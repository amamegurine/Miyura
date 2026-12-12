// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 五项摘要的编码与联动、v1.1 状态快照（SGEX 扩展区 + 112 字节元信息区）、load_state 全序校验、热更新与快照的关系。
// 覆盖（摘要部分）、快照部分；扩展用测试构建夹具
// 0x80000001（空）、0x80000010（拓扑+热字段，代替 X1）、0x80000011（类别 H，12 字节私有状态）、0x80000012（类别 S，8 字节）。
// 期望值均由规格条款手算。
#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

#include "myr_r3_common.h"

using namespace r3;

namespace {

float ulp(float f) { return tfw::ffrom(tfw::fbits(f) + 1u); }

// 手写小端字节流：独立于核心实现的编码，用于手算对照
struct Stream {
    miyura::Sha256 h;
    Bytes raw;
    void u8(uint8_t v) { raw.push_back(v); h.u8(v); }
    void u32(uint32_t v) { for (int i = 0; i < 4; ++i) raw.push_back(static_cast<uint8_t>(v >> (8 * i))); h.u32(v); }
    void i32(int32_t v) { u32(static_cast<uint32_t>(v)); }
    void ascii(const char* s, size_t n) { for (size_t i = 0; i < n; ++i) raw.push_back(static_cast<uint8_t>(s[i])); h.update(s, n); }
    void digest(uint8_t out[32]) { h.finish(out); }
};

// 字节流（按描述数组逐字段手写；interleaved 为真时逐链交错，否则“分段批写”：全链头、全节点、全碰撞体）
void topology_stream(const Model& m, bool interleaved, Stream& s) {
    s.ascii("SOYOGITP", 8);
    s.u32(1);
    s.u32(1);  // profile_version
    s.u32(static_cast<uint32_t>(m.chains.size()));
    auto head = [&](size_t c) {
        const MiyuraChainDesc& ch = m.chains[c];
        s.u8(ch.has_external_parent);
        if (ch.has_external_parent == 0) {
            s.u32(ch.parent_ref.chain_index);
            s.u32(ch.parent_ref.node_index);
            s.u8(ch.parent_ref.is_terminal);
        }
        s.u8(ch.collision_mode);
        s.u8(ch.compute_mode);
        s.u8(ch.first_pass_priority);
        s.u8(ch.stage_a_refresh_matrices);
        s.u8(ch.has_terminal_bone);
        s.u32(ch.node_count);
        s.i32(ch.target_chain_index);
        s.u32(static_cast<uint32_t>(m.prim[c].size()));
        s.u32(static_cast<uint32_t>(m.sec[c].size()));
    };
    auto nodes = [&](size_t c) {
        for (size_t i = 0; i < m.nodes[c].size(); ++i) {  // 非根节点 i+1
            const MiyuraNodeDesc& n = m.nodes[c][i];
            s.u8(n.rotation_axis_order);
            s.u32(n.companion_count);
            for (uint32_t k = 0; k < n.companion_count; ++k) {
                s.u32(m.comps[c][i][k].chain_index);
                s.u32(m.comps[c][i][k].node_index);
            }
            s.u8(n.orient_ref.enabled);
            if (n.orient_ref.enabled == 1) {
                const MiyuraNodeRef* t[5] = {&n.orient_ref.target_n, &n.orient_ref.target_u, &n.orient_ref.target_d,
                                             &n.orient_ref.target_l, &n.orient_ref.target_r};
                for (auto* r : t) { s.u32(r->chain_index); s.u32(r->node_index); s.u8(r->is_terminal); }
            }
        }
    };
    auto colls = [&](size_t c) {
        for (auto& x : m.prim[c]) { s.u32(x.type); s.u32(x.bone_id_a); s.u32(x.bone_id_b); }
        for (auto& x : m.sec[c]) { s.u32(x.type); s.u32(x.bone_id_a); s.u32(x.bone_id_b); }
    };
    if (interleaved) {
        for (size_t c = 0; c < m.chains.size(); ++c) { head(c); nodes(c); colls(c); }
    } else {
        for (size_t c = 0; c < m.chains.size(); ++c) head(c);
        for (size_t c = 0; c < m.chains.size(); ++c) nodes(c);
        for (size_t c = 0; c < m.chains.size(); ++c) colls(c);
    }
}

// 快照分区解析（自尾部反向）
struct Parts {
    size_t base_off, base_len, ext_off, ext_len, meta_off;
};
Parts parse_parts(const Bytes& b) {
    Parts p{};
    p.meta_off = b.size() - 112;
    p.ext_len = rd32(b, p.meta_off + 8);
    p.ext_off = p.meta_off - p.ext_len;
    p.base_off = 128;
    p.base_len = p.ext_off - 128;
    return p;
}

Setup ext_setup() {
    Setup s;
    build_base_model(s.m);
    s.add_ext(FX_S, blk4());  // 故意按“非升序”给出：快照与摘要必须按 id 升序
    s.add_ext(FX_H, blk4());
    s.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
    s.add_ext(FX_EMPTY, blk4());
    return s;
}

}  // namespace

// ============================================================ topology_digest：手算字节流与逐链交错
TEST(r3_c8a_4_topology_digest_hand_computed) {
    // 最小模型：1 链、2 节点（node_count == 2，仅 1 个非根节点）、外部父、单链顺序、无碰撞体。
    // 字节流手算（共 48 字节，十六进制）：
    //   头：53 4F 59 4F 47 49 54 50 ("SOYOGITP")  01 00 00 00 (digest_schema)  01 00 00 00 (profile_version)  01 00 00 00 (chain_count)
    //   链 0 链头：01 (has_external_parent；为 1 故省略 parent_ref 9 字节)  00 (collision_mode)  01 (compute_mode = SINGLE_CHAIN_ONLY)
    //             01 (first_pass_priority)  00 (stage_a_refresh_matrices)  00 (has_terminal_bone)  02 00 00 00 (node_count)
    //             FF FF FF FF (target_chain_index = -1)  00 00 00 00 (主碰撞体数)  00 00 00 00 (二级碰撞体数)
    //   节点 1（i = 1，对应描述数组 nodes[0]，与 0 基下标同一节点）：00 (rotation_axis_order = ZY)  00 00 00 00 (companion_count)  00 (orient_ref.enabled)
    //   碰撞体：无。
    static const uint8_t kStream[48] = {
        0x53, 0x4F, 0x59, 0x4F, 0x47, 0x49, 0x54, 0x50, 0x01, 0x00, 0x00, 0x00, 0x01, 0x00, 0x00, 0x00,
        0x01, 0x00, 0x00, 0x00,                                                      // 头 20 字节
        0x01, 0x00, 0x01, 0x01, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,                              // 链头 22 字节
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00};                                         // 节点 6 字节
    uint8_t want[32];
    miyura::sha256(kStream, sizeof kStream, want);
    Model m = hanging_chain(2, 0.1f);
    m.finalize();
    Inst A(&m.cfg);
    if (!A.p) return;
    CHECK(digest_eq(digests(A.p).topology_digest, want));
    // 独立手写流（Stream）与上面的字面量一致
    Stream s;
    topology_stream(m, true, s);
    CHECK(s.raw == Bytes(kStream, kStream + sizeof kStream));
}

TEST(r3_c8a_4_interleaved_vs_batched) {
    // 多链（不同节点数、含主/二级碰撞体、含 has_external_parent == 0 的 parent_ref、同伴与朝向参考）：
    // 摘要等于“逐链交错”流的 SHA-256，且严格不同于“分段批写”流的 SHA-256
    Setup s;
    build_base_model(s.m);
    Inst A(s.config());
    if (!A.p) return;
    Stream inter, batch;
    topology_stream(s.m, true, inter);
    topology_stream(s.m, false, batch);
    uint8_t di[32], db[32];
    inter.digest(di);
    batch.digest(db);
    MiyuraDigestSet d = digests(A.p);
    CHECK(digest_eq(d.topology_digest, di));
    CHECK(!digest_eq(d.topology_digest, db));
    CHECK(inter.raw.size() == batch.raw.size());  // 同样的字节，仅排列不同
    CHECK(inter.raw != batch.raw);
}

// ============================================================ HP / TI / 时间适配的联动
TEST(r3_c8a_4_hp_ti_linkage) {
    Setup base;
    build_base_model(base.m);
    Inst A(base.config());
    if (!A.p) return;
    MiyuraDigestSet d0 = digests(A.p);

    // 任一 HP 浮点 1 ULP：两项拓扑摘要不变，model_digest 与 params_digest 变化。
    // config_ext_digest 的输入只有时间适配层与扩展参数：核心模型 HP 不影响它。
    struct HP {
        const char* name;
        std::function<void(Model&)> mut;
    };
    std::vector<HP> hps;
    hps.push_back({"root_radius", [](Model& m) { m.chains[0].root_radius = ulp(m.chains[0].root_radius); }});
    hps.push_back({"local_root_offset.x", [](Model& m) { m.chains[1].local_root_offset.x = ulp(0.0f); }});
    hps.push_back({"base_root_rotation.z", [](Model& m) { m.chains[0].base_root_rotation.z = ulp(m.chains[0].base_root_rotation.z); }});
    hps.push_back({"init_root_rotation.y", [](Model& m) { m.chains[2].init_root_rotation.y = ulp(0.0f); }});
    hps.push_back({"gravity", [](Model& m) { m.chains[0].gravity = ulp(m.chains[0].gravity); }});
    hps.push_back({"stiffness", [](Model& m) { m.chains[1].stiffness = ulp(m.chains[1].stiffness); }});
    hps.push_back({"wind_coeff", [](Model& m) { m.chains[2].wind_coeff = ulp(0.0f); }});
    hps.push_back({"chain_friction", [](Model& m) { m.chains[0].chain_friction = ulp(m.chains[0].chain_friction); }});
    hps.push_back({"air_resistance", [](Model& m) { m.chains[1].air_resistance = ulp(m.chains[1].air_resistance); }});
    hps.push_back({"wetness", [](Model& m) { m.chains[2].wetness = ulp(0.0f); }});
    hps.push_back({"move_cancel", [](Model& m) { m.chains[0].move_cancel = ulp(0.0f); }});
    hps.push_back({"rest_length", [](Model& m) { m.nodes[0][0].rest_length = ulp(m.nodes[0][0].rest_length); }});
    hps.push_back({"collision_radius", [](Model& m) { m.nodes[1][1].collision_radius = ulp(m.nodes[1][1].collision_radius); }});
    hps.push_back({"weight", [](Model& m) { m.nodes[2][0].weight = ulp(m.nodes[2][0].weight); }});
    hps.push_back({"inertia_cancel", [](Model& m) { m.nodes[0][2].inertia_cancel = ulp(0.0f); }});
    hps.push_back({"rest_local_target.x", [](Model& m) { m.nodes[0][1].rest_local_target.x = ulp(m.nodes[0][1].rest_local_target.x); }});
    hps.push_back({"directional_force_mag", [](Model& m) { m.nodes[1][0].directional_force_mag = ulp(0.0f); }});
    hps.push_back({"directional_force_scale", [](Model& m) { m.nodes[1][1].directional_force_scale = ulp(0.0f); }});
    hps.push_back({"hinge_min", [](Model& m) { m.nodes[0][1].hinge_min[1] = ulp(m.nodes[0][1].hinge_min[1]); }});
    hps.push_back({"hinge_max", [](Model& m) { m.nodes[0][1].hinge_max[0] = ulp(m.nodes[0][1].hinge_max[0]); }});
    hps.push_back({"local_correction", [](Model& m) { m.nodes[0][0].orient_ref.local_correction.m[0] = ulp(1.0f); }});
    hps.push_back({"collider.radius", [](Model& m) { m.prim[0][0].radius = ulp(m.prim[0][0].radius); }});
    hps.push_back({"collider.point_a", [](Model& m) { m.sec[1][0].point_a.x = ulp(0.0f); }});
    hps.push_back({"capsule.point_b", [](Model& m) { m.prim[2][0].point_b.y = ulp(0.0f); }});
    for (const HP& hp : hps) {
        Setup t = base;
        hp.mut(t.m);
        Inst B(t.config());
        if (!B.p) continue;
        MiyuraDigestSet d = digests(B.p);
        if (!digest_eq(d0.topology_digest, d.topology_digest) || !digest_eq(d0.config_topology_digest, d.config_topology_digest) ||
            digest_eq(d0.model_digest, d.model_digest) || digest_eq(d0.params_digest, d.params_digest) ||
            !digest_eq(d0.config_ext_digest, d.config_ext_digest))
            tfw::report_fail(__FILE__, __LINE__, std::string("HP linkage: ") + hp.name);
        ++tfw::checks();
    }
    // 扩展热字段 1 ULP：config_ext_digest 与 params_digest 变化，拓扑两项与 model_digest 不变（的摘要部分）
    {
        Setup e0 = base, e1 = base;
        e0.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
        e1.add_ext(FX_TOPO_HOT, topo_hot({1.0f, ulp(2.0f)}));
        Inst X0(e0.config()), X1(e1.config());
        MiyuraDigestSet a = digests(X0.p), b = digests(X1.p);
        CHECK(!digest_eq(a.config_ext_digest, b.config_ext_digest));
        CHECK(!digest_eq(a.params_digest, b.params_digest));
        CHECK(digest_eq(a.config_topology_digest, b.config_topology_digest));
        CHECK(digest_eq(a.topology_digest, b.topology_digest));
        CHECK(digest_eq(a.model_digest, b.model_digest));
        // 改计数（拓扑）：config_ext 与 config_topology 皆变
        Setup e2 = base;
        e2.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f, 3.0f}));
        Inst X2(e2.config());
        MiyuraDigestSet c = digests(X2.p);
        CHECK(!digest_eq(a.config_ext_digest, c.config_ext_digest));
        CHECK(!digest_eq(a.config_topology_digest, c.config_topology_digest));
        // 缺省（无扩展）与有扩展不同；不同排列摘要相同
        CHECK(!digest_eq(d0.config_ext_digest, a.config_ext_digest));
        Setup e3 = base;
        e3.add_ext(FX_H, blk4());
        e3.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
        Setup e4 = base;
        e4.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
        e4.add_ext(FX_H, blk4());
        Inst X3(e3.config()), X4(e4.config());
        MiyuraDigestSet p = digests(X3.p), q = digests(X4.p);
        CHECK(std::memcmp(&p, &q, sizeof p) == 0);
    }

    // 任一 TI 字段改动：topology_digest 变化
    struct TI {
        const char* name;
        std::function<void(Model&)> mut;
    };
    std::vector<TI> tis;
    tis.push_back({"has_external_parent", [](Model& m) { m.chains[2].has_external_parent = 1; m.chains[2].parent_ref = MiyuraNodeRef{0, 0, 0, {0, 0, 0}}; }});
    tis.push_back({"parent_ref.node_index", [](Model& m) { m.chains[2].parent_ref.node_index = 3; }});
    tis.push_back({"collision_mode", [](Model& m) { m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2; }});
    tis.push_back({"compute_mode", [](Model& m) { m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED; }});
    tis.push_back({"first_pass_priority", [](Model& m) { m.chains[0].first_pass_priority = 0; }});
    tis.push_back({"stage_a_refresh_matrices", [](Model& m) { m.chains[1].stage_a_refresh_matrices = 1; }});
    tis.push_back({"has_terminal_bone", [](Model& m) { m.chains[1].has_terminal_bone = 1; }});
    tis.push_back({"node_count", [](Model& m) { m.chains[1].node_count = 4; m.nodes[1].push_back(default_node(0.1f)); }});
    tis.push_back({"target_chain_index", [](Model& m) { m.chains[1].target_chain_index = 0; }});
    tis.push_back({"collider counts", [](Model& m) { m.sec[0].push_back(m.sec[1][0]); }});
    tis.push_back({"rotation_axis_order", [](Model& m) { m.nodes[0][2].rotation_axis_order = MIYURA_AXIS_ORDER_YZ; }});
    tis.push_back({"companion", [](Model& m) { m.comps[1][1][0].node_index = 3; }});
    tis.push_back({"orient target", [](Model& m) { m.nodes[0][0].orient_ref.target_d.node_index = 1; }});
    tis.push_back({"collider type", [](Model& m) { m.prim[0][0].type = MIYURA_COLLIDER_PLANE; m.prim[0][0].point_b = MiyuraVec3{0, 0, 1}; }});
    tis.push_back({"collider bone_a", [](Model& m) { m.sec[1][0].bone_id_a = 11; }});
    tis.push_back({"collider bone_b", [](Model& m) { m.prim[2][0].bone_id_b = 11; }});
    for (const TI& ti : tis) {
        Setup t = base;
        ti.mut(t.m);
        Inst B(t.config());
        if (!B.p) { tfw::report_fail(__FILE__, __LINE__, std::string("TI case not creatable: ") + ti.name); continue; }
        ++tfw::checks();
        if (digest_eq(d0.topology_digest, digests(B.p).topology_digest))
            tfw::report_fail(__FILE__, __LINE__, std::string("TI did not change topology_digest: ") + ti.name);
    }
    // 时间适配层任一成员改动：config_topology_digest 变化（拓扑摘要不变）
    struct TA {
        const char* name;
        std::function<void(MiyuraTimeAdapterConfig&)> mut;
    };
    std::vector<TA> tas;
    tas.push_back({"policy", [](MiyuraTimeAdapterConfig& t) { t.policy = 3; t.fixed_step_ref_frames = 0.0f; t.max_substeps = 1; t.max_variable_step_ref_frames = 2.0f; }});
    tas.push_back({"ref_frame_rate_hz", [](MiyuraTimeAdapterConfig& t) { t.ref_frame_rate_hz = ulp(t.ref_frame_rate_hz); }});
    tas.push_back({"fixed_step_ref_frames", [](MiyuraTimeAdapterConfig& t) { t.fixed_step_ref_frames = ulp(t.fixed_step_ref_frames); }});
    tas.push_back({"max_substeps", [](MiyuraTimeAdapterConfig& t) { t.max_substeps = 5; }});
    tas.push_back({"teleport_distance_threshold", [](MiyuraTimeAdapterConfig& t) { t.teleport_distance_threshold = ulp(t.teleport_distance_threshold); }});
    tas.push_back({"teleport_angle_threshold_rad", [](MiyuraTimeAdapterConfig& t) { t.teleport_angle_threshold_rad = ulp(0.0f); }});
    for (const TA& ta : tas) {
        Setup t = base;
        ta.mut(t.m.cfg.time_adapter);
        Inst B(t.config());
        if (!B.p) { tfw::report_fail(__FILE__, __LINE__, std::string("TA case not creatable: ") + ta.name); continue; }
        MiyuraDigestSet d = digests(B.p);
        ++tfw::checks();
        if (digest_eq(d0.config_topology_digest, d.config_topology_digest) || !digest_eq(d0.topology_digest, d.topology_digest))
            tfw::report_fail(__FILE__, __LINE__, std::string("TA linkage: ") + ta.name);
    }
}

// ============================================================ 与布局
TEST(r3_c8a_10_state_size_and_layout) {
    // 无扩展：128 + 基础区 + 0 + 112；ext_region_bytes == 0；flags == 2；abi_minor == 1
    {
        Setup s;
        build_base_model(s.m);
        Inst A(s.config());
        if (!A.p) return;
        run_steps(A.p, s.m, 1, 4);
        uint32_t n = 0;
        CHECK_EQ(miyura_query_state_size(A.p, &n), MIYURA_OK);
        const uint32_t base_len = A.p->layout.float_end;
        CHECK_EQ(n, 128u + base_len + 112u);
        MiyuraInstanceLayout lay{};
        lay.struct_size = sizeof lay;
        CHECK_EQ(miyura_query_instance_layout(A.p, &lay), MIYURA_OK);
        CHECK_EQ(lay.state_bytes, n);
        Bytes b = save(A.p);
        CHECK_EQ(b.size(), static_cast<size_t>(n));
        Parts p = parse_parts(b);
        CHECK_EQ(p.ext_len, 0u);
        CHECK_EQ(p.base_len, static_cast<size_t>(base_len));
        CHECK(std::memcmp(b.data() + p.meta_off, "SGTP", 4) == 0);
        CHECK_EQ(rd32(b, p.meta_off + 4), 1u);
        CHECK_EQ(rd32(b, p.meta_off + 12), 0u);
        CHECK_EQ(rd32(b, 0x20), 2u);
        CHECK_EQ(static_cast<uint32_t>(b[0x12]) | (static_cast<uint32_t>(b[0x13]) << 8), 1u);
        CHECK_EQ(rd32(b, 0x0C), static_cast<uint32_t>(b.size()));
        // 元信息区摘要 = query_digests 的拓扑/配置拓扑/params；包头摘要 = 当前 model/config_ext
        MiyuraDigestSet d = digests(A.p);
        CHECK(std::memcmp(b.data() + p.meta_off + 16, d.topology_digest, 32) == 0);
        CHECK(std::memcmp(b.data() + p.meta_off + 48, d.config_topology_digest, 32) == 0);
        CHECK(std::memcmp(b.data() + p.meta_off + 80, d.params_digest, 32) == 0);
        CHECK(std::memcmp(b.data() + 0x30, d.model_digest, 32) == 0);
        CHECK(std::memcmp(b.data() + 0x50, d.config_ext_digest, 32) == 0);
        // 校验和：负载全部字节的 SHA-256 前 16 字节
        uint8_t h[32];
        miyura::sha256(b.data() + 128, b.size() - 128, h);
        CHECK(std::memcmp(b.data() + 0x70, h, 16) == 0);
        // 基础区 = 1.0 状态块逐字节
        CHECK(std::memcmp(b.data() + 128, A.p->state, base_len) == 0);
    }
    // 4 个扩展（配置顺序 S、H、TOPO_HOT、EMPTY）：快照按 id 升序 EMPTY(0x...01)、TOPO_HOT(0x...10)、H(0x...11)、S(0x...12)
    {
        Setup s = ext_setup();
        Inst A(s.config());
        if (!A.p) return;
        run_steps(A.p, s.m, 1, 3);
        Bytes b = save(A.p);
        uint32_t n = 0;
        miyura_query_state_size(A.p, &n);
        // 扩展区 = "SGEX" 4 + count 4 + 4 条目头 48 + 私有状态（H 12 + S 8）= 76
        const uint32_t want_ext = 8u + 12u * 4u + 12u + 8u;
        CHECK_EQ(want_ext, 76u);
        CHECK_EQ(n, 128u + A.p->layout.float_end + want_ext + 112u);
        Parts p = parse_parts(b);
        CHECK_EQ(p.ext_len, want_ext);
        CHECK_EQ(rd32(b, 0x20), 3u);  // 位 0 EXT_REGION_PRESENT、位 1 META_REGION_PRESENT
        CHECK(std::memcmp(b.data() + p.ext_off, "SGEX", 4) == 0);
        CHECK_EQ(rd32(b, p.ext_off + 4), 4u);
        size_t q = p.ext_off + 8;
        const uint32_t ids[4] = {FX_EMPTY, FX_TOPO_HOT, FX_H, FX_S};
        const uint32_t sb[4] = {0, 0, 12, 8};
        for (int i = 0; i < 4; ++i) {  // 无状态扩展的 0 字节条目也存在
            CHECK_EQ(rd32(b, q), ids[i]);
            CHECK_EQ(rd32(b, q + 4), 1u);
            CHECK_EQ(rd32(b, q + 8), sb[i]);
            q += 12 + sb[i];
        }
        CHECK_EQ(q, p.meta_off);
        // 类别 H 私有状态初值 {1.0, 2.0, 3.0}，类别 S 清洁态全零
        float hv[3];
        std::memcpy(hv, b.data() + p.ext_off + 8 + 12 * 3, 12);  // H 的状态紧随第 3 个条目头（EMPTY、TOPO_HOT 无状态）
        CHECK_BITS(hv[0], 1.0f);
        CHECK_BITS(hv[1], 2.0f);
        CHECK_BITS(hv[2], 3.0f);
        // abi_minor == max(1, 引入次版本) == 1
        CHECK_EQ(static_cast<uint32_t>(b[0x12]), 1u);
        // 基础区位于负载起点，长度与无扩展同形；私有状态在状态块内紧随其后
        CHECK(std::memcmp(b.data() + 128, A.p->state, A.p->layout.float_end) == 0);
    }
}

// ============================================================ 扩展快照的兼容、往返与拒收
TEST(r3_c10a_6_extension_snapshot) {
    Setup src;
    build_base_model(src.m);
    src.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
    src.add_ext(FX_H, blk4());
    Inst A(src.config());
    if (!A.p) return;
    run_steps(A.p, src.m, 1, 6);
    Bytes snap = save(A.p);

    // (iii) 恢复续跑逐位一致
    {
        Inst B(src.config());
        run_steps(B.p, src.m, 1, 2);
        CHECK_EQ(load(B.p, snap), MIYURA_OK);
        CHECK(state_eq(A.p, B.p));
        CHECK(save(B.p) == snap);
        for (uint64_t i = 7; i <= 10; ++i) CHECK(step_out(A.p, src.m, i) == step_out(B.p, src.m, i));
        CHECK(state_eq(A.p, B.p));
    }
    // (iv) 兼容性锚定 config_topology_digest
    auto compat = [&](const char* what, Setup& t, bool ok) {
        Inst T(t.config());
        if (!T.p) { tfw::report_fail(__FILE__, __LINE__, std::string("cannot create target: ") + what); return; }
        Fingerprint before = fingerprint(T.p, t.m);
        MiyuraStatus st = load(T.p, snap);
        ++tfw::checks();
        if (ok) {
            if (st != MIYURA_OK) tfw::report_fail(__FILE__, __LINE__, std::string("should load: ") + what);
            // 加载不改当前参数
            MiyuraDigestSet after = digests(T.p);
            ++tfw::checks();
            if (std::memcmp(&before.d, &after, sizeof after) != 0)
                tfw::report_fail(__FILE__, __LINE__, std::string("load changed current params: ") + what);
        } else {
            if (st != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, std::string("should reject: ") + what);
            ++tfw::checks();
            if (!fp_equal(before, fingerprint(T.p, t.m)))
                tfw::report_fail(__FILE__, __LINE__, std::string("rejected load changed instance: ") + what);
        }
    };
    {
        Setup t;  // 目标扩展选择不同：{H}
        build_base_model(t.m);
        t.add_ext(FX_H, blk4());
        compat("{H}", t, false);
    }
    {
        Setup t;  // {TOPO_HOT, H, S}
        build_base_model(t.m);
        t.add_ext(FX_TOPO_HOT, topo_hot({1.0f, 2.0f}));
        t.add_ext(FX_H, blk4());
        t.add_ext(FX_S, blk4());
        compat("{TOPO_HOT,H,S}", t, false);
    }
    {
        Setup t;  // 空扩展
        build_base_model(t.m);
        compat("{}", t, false);
    }
    {
        Setup t = src;  // 拓扑字段（topo_count）不同
        t.pr[0] = topo_hot({1.0f, 2.0f, 3.0f});
        compat("topo_count differs", t, false);
    }
    {
        Setup t = src;  // 仅热字段不同：放行；扩展顺序不同：放行
        t.pr[0] = topo_hot({9.0f, 8.0f});
        compat("hot differs", t, true);
        Setup u = src;
        std::swap(u.ids[0], u.ids[1]);
        std::swap(u.pr[0], u.pr[1]);
        compat("permuted extensions", u, true);
    }
    {
        Setup t = src;  // 核心拓扑不同（TI）
        t.m.nodes[0][1].rotation_axis_order = MIYURA_AXIS_ORDER_YZ;
        compat("core TI differs", t, false);
        Setup u = src;  // 核心 HP 不同：放行
        tweak_hot(u.m);
        compat("core HP differs", u, true);
    }
    // 空扩展快照载入扩展实例同样拒收（flags 位 0 不一致）
    {
        Setup e;
        build_base_model(e.m);
        Inst E(e.config());
        run_steps(E.p, e.m, 1, 2);
        Bytes es = save(E.p);
        Fingerprint before = fingerprint(A.p, src.m);
        CHECK_EQ(load(A.p, es), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(fp_equal(before, fingerprint(A.p, src.m)));
    }

    // (v) 篡改：flags、"SGEX"、条目、ext_region_bytes → 拒收（重算校验和以排除 ⑧ 的干扰；包头字段不在负载内）
    Inst Y(src.config());
    run_steps(Y.p, src.m, 1, 1);
    Fingerprint fy = fingerprint(Y.p, src.m);
    auto expect_reject = [&](const char* what, Bytes b, bool refix) {
        if (refix) fix_checksum(b);
        MiyuraStatus st = load(Y.p, b);
        ++tfw::checks();
        if (st != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, std::string("not rejected: ") + what);
        ++tfw::checks();
        if (!fp_equal(fy, fingerprint(Y.p, src.m))) tfw::report_fail(__FILE__, __LINE__, std::string("instance changed: ") + what);
    };
    Parts p = parse_parts(snap);
    auto flip = [&](size_t off, uint8_t mask) {
        Bytes b = snap;
        b[off] = static_cast<uint8_t>(b[off] ^ mask);
        return b;
    };
    expect_reject("flags bit0 cleared", [&] { Bytes b = snap; wr32(b, 0x20, 2); return b; }(), false);
    expect_reject("flags bit1 cleared (abi_minor 1)", [&] { Bytes b = snap; wr32(b, 0x20, 1); return b; }(), false);
    expect_reject("flags high bit", [&] { Bytes b = snap; wr32(b, 0x20, 3 | 4); return b; }(), false);
    expect_reject("SGEX magic", flip(p.ext_off, 1), true);
    expect_reject("SGEX count", flip(p.ext_off + 4, 1), true);
    expect_reject("entry extension_id", flip(p.ext_off + 8, 1), true);
    expect_reject("entry version", flip(p.ext_off + 12, 1), true);
    expect_reject("entry state_bytes", flip(p.ext_off + 16, 4), true);
    expect_reject("second entry id", flip(p.ext_off + 8 + 12, 2), true);
    expect_reject("ext_region_bytes +4", [&] { Bytes b = snap; wr32(b, p.meta_off + 8, rd32(snap, p.meta_off + 8) + 4); return b; }(), true);
    expect_reject("ext_region_bytes -4", [&] { Bytes b = snap; wr32(b, p.meta_off + 8, rd32(snap, p.meta_off + 8) - 4); return b; }(), true);
    expect_reject("ext_region_bytes < 8", [&] { Bytes b = snap; wr32(b, p.meta_off + 8, 4); return b; }(), true);
    expect_reject("ext_region_bytes > payload-112", [&] { Bytes b = snap; wr32(b, p.meta_off + 8, static_cast<uint32_t>(snap.size() - 128 - 111)); return b; }(), true);
    // 对照：校验和重算但内容未变 → 接受（证明上面的拒收确由被改字段引起）
    {
        Bytes b = snap;
        fix_checksum(b);
        CHECK_EQ(load(Y.p, b), MIYURA_OK);
        CHECK(save(Y.p) == snap);
    }
}

// ============================================================ 类别 H 与类别 S；扩展选择不同的比较
TEST(r3_c10a_7_state_classes_and_compare) {
    Setup s;
    build_base_model(s.m);
    s.add_ext(FX_H, blk4());
    s.add_ext(FX_S, blk4());
    Inst A(s.config()), B(s.config());
    if (!A.p || !B.p) return;
    run_steps(A.p, s.m, 1, 3);
    run_steps(B.p, s.m, 1, 3);
    const miyura::ext::ExtSlot& hs = A.p->ext.slots[0];  // FX_H（0x...11）在 FX_S（0x...12）之前
    const miyura::ext::ExtSlot& ss = A.p->ext.slots[1];
    CHECK_EQ(hs.state_bytes, 12u);
    CHECK_EQ(ss.state_bytes, 8u);
    CHECK(state_eq(A.p, B.p));

    // 类别 H：私有状态往返；compare_state 对其敏感；整区参与比较
    {
        float v[3] = {4.0f, 5.0f, 6.0f};
        std::memcpy(A.p->state + hs.state_offset, v, 12);
        CHECK(!state_eq(A.p, B.p));
        Bytes snap = save(A.p);
        CHECK_EQ(load(B.p, snap), MIYURA_OK);
        CHECK(state_eq(A.p, B.p));
        float got[3];
        std::memcpy(got, B.p->state + B.p->ext.slots[0].state_offset, 12);
        CHECK(std::memcmp(got, v, 12) == 0);
        CHECK(save(B.p) == snap);
        // 任一字节差异都被 compare_state 发现（逐字节翻转）
        for (uint32_t i = 0; i < 12; ++i) {
            B.p->state[hs.state_offset + i] ^= 0x01;
            CHECK(!state_eq(A.p, B.p));
            B.p->state[hs.state_offset + i] ^= 0x01;
        }
        // 私有状态含 NaN：步进的检查覆盖扩展私有 float，整步回滚、实例不变
        const uint32_t nan = 0x7fc00000u;
        std::memcpy(A.p->state + hs.state_offset + 4, &nan, 4);
        Bytes pre = save(A.p);
        MiyuraStatus st = MIYURA_OK;
        step_out(A.p, s.m, 4, &st);
        CHECK_EQ(st, MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK(save(A.p) == pre);
        // 含 NaN 的私有状态不得经快照载入（类别 H 不变量）
        Inst C(s.config());
        Fingerprint fc = fingerprint(C.p, s.m);
        CHECK_EQ(load(C.p, pre), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(fp_equal(fc, fingerprint(C.p, s.m)));
        std::memcpy(A.p->state + hs.state_offset + 4, &v[1], 4);  // 复原
    }
    // 类别 S：暂存区非清洁态的快照拒收；清洁态的快照接受
    {
        Inst C(s.config());
        run_steps(C.p, s.m, 1, 3);
        Bytes clean = save(C.p);
        Fingerprint fc = fingerprint(C.p, s.m);
        A.p->state[ss.state_offset + 5] = 1;
        Bytes dirty = save(A.p);
        A.p->state[ss.state_offset + 5] = 0;
        CHECK_EQ(load(C.p, dirty), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(fp_equal(fc, fingerprint(C.p, s.m)));
        CHECK_EQ(load(C.p, clean), MIYURA_OK);
    }
    // 扩展选择不同的两实例比较得 0：即使状态字节数与字节内容完全相同（{EMPTY} 与 {TOPO_HOT} 均无私有状态）
    {
        Setup a, b;
        build_base_model(a.m);
        build_base_model(b.m);
        a.add_ext(FX_EMPTY, blk4());
        b.add_ext(FX_TOPO_HOT, topo_hot({1.0f}));
        Inst X(a.config()), Y(b.config());
        CHECK(!state_eq(X.p, Y.p));
        Inst Z(a.config());
        CHECK(state_eq(X.p, Z.p));
        // 空扩展 vs 含零状态扩展
        Setup c;
        build_base_model(c.m);
        Inst W(c.config());
        CHECK(!state_eq(X.p, W.p));
    }
}

// ============================================================ 跨参数快照；热更新后既有快照有效
TEST(r3_c8a_5_6_cross_parameter_snapshots) {
    Setup pa, pb;
    build_base_model(pa.m);
    build_base_model(pb.m);
    tweak_hot(pb.m);
    Inst A(pa.config()), B(pb.config());
    if (!A.p || !B.p) return;
    run_steps(A.p, pa.m, 1, 10);
    Bytes S = save(A.p);
    run_steps(B.p, pb.m, 1, 4);
    // B 加载 A 的快照：成功；加载前后 query_digests 不变
    MiyuraDigestSet before = digests(B.p);
    CHECK_EQ(load(B.p, S), MIYURA_OK);
    MiyuraDigestSet after = digests(B.p);
    CHECK(std::memcmp(&before, &after, sizeof before) == 0);
    CHECK(!digest_eq(digests(A.p).params_digest, after.params_digest));
    // 各自继续步进：输出不同
    for (uint64_t i = 11; i <= 14; ++i) {
        Bytes oa = step_out(A.p, pa.m, i), ob = step_out(B.p, pb.m, i);
        if (i == 14) CHECK(oa != ob);
    }
    // 回到同一快照，把 A 的参数施加给 B，继续步进逐位一致
    CHECK_EQ(load(A.p, S), MIYURA_OK);
    CHECK_EQ(load(B.p, S), MIYURA_OK);
    CHECK_EQ(miyura_update_params(B.p, pa.config(), nullptr), MIYURA_OK);
    MiyuraDigestSet da = digests(A.p), db = digests(B.p);
    CHECK(std::memcmp(&da, &db, sizeof da) == 0);
    for (uint64_t i = 11; i <= 20; ++i) CHECK(step_out(A.p, pa.m, i) == step_out(B.p, pb.m, i));
    CHECK(state_eq(A.p, B.p));

    // A 导出快照 S2，热更新 HP 后加载 S2 成功（状态恢复、当前参数不变）；TI 热更新被拒收且 A 不变
    Bytes S2 = save(A.p);
    Bytes mid = S2;
    run_steps(A.p, pa.m, 21, 23);
    CHECK_EQ(miyura_update_params(A.p, pb.config(), nullptr), MIYURA_OK);
    MiyuraDigestSet dh = digests(A.p);
    CHECK_EQ(load(A.p, mid), MIYURA_OK);
    MiyuraDigestSet dl = digests(A.p);
    CHECK(std::memcmp(&dh, &dl, sizeof dh) == 0);
    Fingerprint fp = fingerprint(A.p, pa.m);
    Setup ti = pa;
    ti.m.cfg.time_adapter.max_substeps = 3;
    MiyuraErrorDetail d = sentinel_detail();
    CHECK_EQ(miyura_update_params(A.p, ti.config(), &d), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(d.field_code, static_cast<uint32_t>(MIYURA_FIELD_TA_MAX_SUBSTEPS));
    CHECK(fp_equal(fp, fingerprint(A.p, pa.m)));
}

// ============================================================ 篡改拒收与审计摘要分步验核
TEST(r3_c8a_7_tamper_matrix) {
    Setup s;
    build_base_model(s.m);
    Inst X(s.config()), Y(s.config());
    if (!X.p || !Y.p) return;
    run_steps(X.p, s.m, 1, 5);
    run_steps(Y.p, s.m, 1, 2);
    Bytes good = save(X.p);
    Fingerprint fy = fingerprint(Y.p, s.m);
    Parts p = parse_parts(good);
    auto flip = [&](Bytes b, size_t off, int bit) {
        b[off] = static_cast<uint8_t>(b[off] ^ (1u << bit));
        return b;
    };
    auto reject = [&](const char* what, Bytes b, bool refix) {
        if (refix) fix_checksum(b);
        MiyuraStatus st = load(Y.p, b);
        ++tfw::checks();
        if (st != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, std::string("not rejected: ") + what);
        ++tfw::checks();
        if (!fp_equal(fy, fingerprint(Y.p, s.m))) tfw::report_fail(__FILE__, __LINE__, std::string("instance changed: ") + what);
    };
    // (a) 元信息区字段翻转（含同步重算 payload_checksum）
    for (int bit : {0, 3, 7}) {
        reject("meta magic", flip(good, p.meta_off + 0, bit), true);
        reject("meta magic last", flip(good, p.meta_off + 3, bit), true);
        reject("meta_version", flip(good, p.meta_off + 4, bit), true);
        reject("meta reserved0", flip(good, p.meta_off + 12, bit), true);
        reject("meta ext_region_bytes", flip(good, p.meta_off + 8, bit), true);
        reject("topology_digest first", flip(good, p.meta_off + 16, bit), true);
        reject("topology_digest last", flip(good, p.meta_off + 47, bit), true);
        reject("config_topology_digest first", flip(good, p.meta_off + 48, bit), true);
        reject("config_topology_digest last", flip(good, p.meta_off + 79, bit), true);
    }
    // 无扩展区而 ext_region_bytes != 0
    reject("ext_region_bytes != 0 without ext region", [&] { Bytes b = good; wr32(b, p.meta_off + 8, 8); return b; }(), true);
    // payload_bytes < 112：负载只有 100 字节且 flags 位 1 为 1
    {
        Bytes b(good.begin(), good.begin() + 128 + 100);
        wr32(b, 0x0C, static_cast<uint32_t>(b.size()));
        fix_checksum(b);
        reject("payload_bytes < 112", b, false);
        Bytes b2(good.begin(), good.begin() + 128 + 111);
        wr32(b2, 0x0C, static_cast<uint32_t>(b2.size()));
        fix_checksum(b2);
        reject("payload_bytes == 111", b2, false);
        Bytes b3(good.begin(), good.begin() + 128);  // 无负载
        wr32(b3, 0x0C, 128);
        fix_checksum(b3);
        reject("payload_bytes == 0", b3, false);
    }
    // 翻转 payload_checksum 与负载任一位
    reject("checksum bit", flip(good, 0x70, 2), false);
    reject("payload base bit", flip(good, 128 + 33, 4), false);
    reject("payload meta bit", flip(good, p.meta_off + 90, 1), false);  // 未重算校验和：⑧ 失败
    // (b)(i) 仅翻转 params_digest 而不重算校验和 → ⑧ 拒收
    reject("params_digest without checksum", flip(good, p.meta_off + 80, 0), false);
    // (b)(ii) 翻转包头 model_digest / config_ext_digest，或翻转 params_digest 并重算校验和 → 加载成功（审计摘要不参与兼容判定）
    {
        Bytes b = flip(good, 0x30, 0);
        CHECK_EQ(load(Y.p, b), MIYURA_OK);
        CHECK(state_eq(X.p, Y.p));
        CHECK_EQ(load(Y.p, flip(good, 0x6F, 7)), MIYURA_OK);
        Bytes c = flip(good, p.meta_off + 80, 0);
        fix_checksum(c);
        CHECK_EQ(load(Y.p, c), MIYURA_OK);
        CHECK(state_eq(X.p, Y.p));
    }
    // (c) flags 位 1 与 abi_minor 矛盾
    {
        Fingerprint f2 = fingerprint(Y.p, s.m);
        Bytes b = good;
        wr32(b, 0x20, 0);  // abi_minor 仍为 1，位 1 为 0
        MiyuraStatus st = load(Y.p, b);
        CHECK_EQ(st, MIYURA_ERR_INVALID_STATE_BLOB);
        b = good;
        b[0x12] = 0;  // abi_minor 为 0，位 1 仍为 1
        CHECK_EQ(load(Y.p, b), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(fp_equal(f2, fingerprint(Y.p, s.m)));
    }
}

// ============================================================ 遗留 1.0 快照
namespace {
// 由无扩展实例的 v1.1 快照合成 1.0 格式快照：包头 abi_minor = 0、flags = 0，负载仅为基础区（无元信息区），重算校验和；
// 包头 model_digest / config_ext_digest 即导出时当前摘要（与 1.0 一致：创建期摘要）。
Bytes make_legacy(const MiyuraInstance* inst, const Bytes& v11) {
    const size_t base = inst->layout.float_end;
    Bytes out(v11.begin(), v11.begin() + static_cast<long>(128 + base));
    wr32(out, 0x0C, static_cast<uint32_t>(out.size()));
    out[0x12] = 0;
    out[0x13] = 0;
    wr32(out, 0x20, 0);
    fix_checksum(out);
    return out;
}
}  // namespace

TEST(r3_c8a_8_legacy_1_0_snapshot) {
    Setup s;
    build_base_model(s.m);
    Inst X(s.config()), A(s.config());
    if (!X.p || !A.p) return;
    run_steps(X.p, s.m, 1, 6);
    Bytes legacy = make_legacy(X.p, save(X.p));
    run_steps(A.p, s.m, 1, 2);
    // 未热更新的 1.1 实例：加载成功，且续跑逐位一致
    CHECK_EQ(load(A.p, legacy), MIYURA_OK);
    CHECK(state_eq(X.p, A.p));
    for (uint64_t i = 7; i <= 10; ++i) CHECK(step_out(X.p, s.m, i) == step_out(A.p, s.m, i));
    // 空更新不改变当前参数：仍可加载
    CHECK_EQ(miyura_update_params(A.p, s.config(), nullptr), MIYURA_OK);
    CHECK_EQ(load(A.p, legacy), MIYURA_OK);
    // 修改任一 HP 的热更新之后，遗留快照不可再加载；实例不变
    Setup hot = s;
    tweak_hot(hot.m);
    CHECK_EQ(miyura_update_params(A.p, hot.config(), nullptr), MIYURA_OK);
    Fingerprint fp = fingerprint(A.p, s.m);
    CHECK_EQ(load(A.p, legacy), MIYURA_ERR_INVALID_STATE_BLOB);
    CHECK(fp_equal(fp, fingerprint(A.p, s.m)));
    // 新格式（1.1）快照在热更新之后仍可加载
    CHECK_EQ(load(A.p, save(X.p)), MIYURA_OK);
    // abi_minor == 0 却置 flags 位 1 的畸形包头拒收
    {
        Inst B(s.config());
        Bytes bad = legacy;
        wr32(bad, 0x20, 2);
        CHECK_EQ(load(B.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
        // abi_minor == 0 且 flags 位 0 与目标不一致
        bad = legacy;
        wr32(bad, 0x20, 1);
        CHECK_EQ(load(B.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
        // 遗留快照包头摘要被篡改（不在负载校验和内）：不等于当前摘要 → 拒收
        bad = legacy;
        bad[0x30] ^= 1;
        CHECK_EQ(load(B.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
        bad = legacy;
        bad[0x50] ^= 1;
        CHECK_EQ(load(B.p, bad), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(load(B.p, legacy), MIYURA_OK);
    }
    // 遗留快照不可载入扩展非空的实例
    {
        Setup e;
        build_base_model(e.m);
        e.add_ext(FX_H, blk4());
        Inst E(e.config());
        Fingerprint fe = fingerprint(E.p, e.m);
        CHECK_EQ(load(E.p, legacy), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(fp_equal(fe, fingerprint(E.p, e.m)));
    }
}

// ============================================================ 连续、分段与回溯三方逐位一致
TEST(r3_c8a_9_continuous_segmented_rewind) {
    Setup P0, P1, P2, P3;
    build_base_model(P0.m);
    P1 = P0;
    tweak_hot(P1.m);
    P2 = P1;
    P2.m.chains[0].gravity = 0.009f;
    P2.m.nodes[0][0].weight = 1.2f;
    P2.m.prim[0][0].radius = 0.07f;
    P2.m.finalize();
    P3 = P2;
    P3.m.chains[1].stiffness = 0.05f;
    P3.m.chains[2].wetness = 0.3f;
    P3.m.finalize();
    // 参数时间表：第 50 帧前施加 P1，第 80 帧前 P2，第 120 帧前 P3
    auto apply = [&](MiyuraInstance* p, uint64_t frame) {
        if (frame == 50) CHECK_EQ(miyura_update_params(p, P1.config(), nullptr), MIYURA_OK);
        if (frame == 80) CHECK_EQ(miyura_update_params(p, P2.config(), nullptr), MIYURA_OK);
        if (frame == 120) CHECK_EQ(miyura_update_params(p, P3.config(), nullptr), MIYURA_OK);
    };
    Inst C(P0.config());
    if (!C.p) return;
    std::vector<Bytes> out(201);
    Bytes S50, S100;
    for (uint64_t i = 1; i <= 200; ++i) {
        apply(C.p, i);
        out[i] = step_out(C.p, P0.m, i);
        if (i == 50) S50 = save(C.p);
        if (i == 100) S100 = save(C.p);
    }
    // (ii) 第 100 帧存档，新建同拓扑实例、施加第 100 帧生效参数（P2）、加载续跑
    {
        Inst R(P0.config());
        CHECK_EQ(miyura_update_params(R.p, P2.config(), nullptr), MIYURA_OK);
        CHECK_EQ(load(R.p, S100), MIYURA_OK);
        bool same = true;
        for (uint64_t i = 101; i <= 200; ++i) {
            apply(R.p, i);
            same = same && (step_out(R.p, P0.m, i) == out[i]);
        }
        CHECK(same);
        CHECK(state_eq(R.p, C.p));
        Bytes a = save(R.p), b = save(C.p);
        CHECK(a == b);
    }
    // (iii) 回溯至第 50 帧快照、施加第 50 帧参数（P1）再重放第 51..200 帧
    {
        Inst W(P0.config());
        CHECK_EQ(miyura_update_params(W.p, P1.config(), nullptr), MIYURA_OK);
        CHECK_EQ(load(W.p, S50), MIYURA_OK);
        bool same = true;
        for (uint64_t i = 51; i <= 200; ++i) {
            apply(W.p, i);
            same = same && (step_out(W.p, P0.m, i) == out[i]);
        }
        CHECK(same);
        CHECK(state_eq(W.p, C.p));
        CHECK(save(W.p) == save(C.p));
    }
}

TFW_MAIN()
