// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// ABI v1.1 诊断入口与全序配置校验。
// 覆盖（穿插只读入口）、外层通道检查（①②⑨(b)(c)），
// 以及（用测试构建夹具 0x80000001/2/3、0x80000100..13F）。
// 期望值均由规格条款手算（见各用例注释）。
#include <atomic>
#include <cstdint>
#include <cstring>
#include <thread>
#include <vector>

#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

// 按编号 / 版本升序（X4 有版本 1/2/3，同编号按版本严格升序）
static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace tu;

namespace {

MiyuraErrorDetail sentinel_detail() {
    MiyuraErrorDetail d;
    std::memset(&d, 0x5A, sizeof d);
    d.struct_size = sizeof d;
    return d;
}

MiyuraStatus create_status(const MiyuraInstanceConfig* c) {
    MiyuraInstance* p = reinterpret_cast<MiyuraInstance*>(0x1);
    MiyuraStatus st = miyura_create(c, &p);
    if (st == MIYURA_OK) miyura_destroy(p);
    else CHECK(p == nullptr);
    return st;
}

struct Expect {
    MiyuraStatus st;
    uint32_t stage, substage, field;
    int32_t chain, node, item, element;
};

// validate 与 create 返回码全等，并按期望核对完整定位
void check_detail(const char* what, const MiyuraInstanceConfig* c, const Expect& e) {
    MiyuraErrorDetail d = sentinel_detail();
    MiyuraStatus v = miyura_validate_config(c, &d);
    MiyuraStatus cr = create_status(c);
    if (v != e.st || cr != e.st) tfw::report_fail(__FILE__, __LINE__, std::string(what) + ": status mismatch");
    ++tfw::checks();
    bool ok = d.status == e.st && d.stage == e.stage && d.substage == e.substage && d.field_code == e.field &&
              d.chain_index == e.chain && d.node_index == e.node && d.item_index == e.item &&
              d.element_index == e.element;
    ++tfw::checks();
    if (!ok) {
        char b[256];
        std::snprintf(b, sizeof b,
                      "%s: detail got status=%d stage=%u sub=%u field=0x%X chain=%d node=%d item=%d elem=%d", what,
                      d.status, d.stage, d.substage, d.field_code, d.chain_index, d.node_index, d.item_index,
                      d.element_index);
        tfw::report_fail(__FILE__, __LINE__, b);
    }
}

MiyuraExtensionSelection sel(uint32_t id, uint32_t ver, uint32_t bytes, const void* params) {
    MiyuraExtensionSelection e{};
    e.struct_size = sizeof e;
    e.extension_id = id;
    e.version = ver;
    e.params_bytes = bytes;
    e.params = params;
    return e;
}

// 注意：Model 含指向自身成员的指针，按值返回后必须重新 finalize，故用宏就地构造
#define GOOD(var)                          Model var = hanging_chain(3, 0.1f);     var.finalize()

}  // namespace

// ============================================================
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

TEST(r3_c7a_3_version) {
    CHECK_EQ(MIYURA_ABI_MINOR, 3u);  // v1.3
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    CHECK_EQ(static_cast<uint32_t>(v.abi_major), 1u);
    CHECK_EQ(static_cast<uint32_t>(v.abi_minor), 3u);
    // 公开注册表为空（夹具与私有扩展不列出）
    CHECK(ext_list_ok(v));  // 清单按已实现集合推导
    // struct_size == 48：字节 40..47 保持
    struct Big {
        MiyuraVersionInfo v;
        uint8_t tail[8];
    } b;
    std::memset(&b, 0xA5, sizeof b);
    b.v.struct_size = 48;
    CHECK_EQ(miyura_query_version(&b.v), MIYURA_OK);
    for (int i = 0; i < 8; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
    CHECK_EQ(static_cast<uint32_t>(b.v.abi_minor), 3u);
}

// ============================================================
TEST(r3_c7a_4_validate_equals_create) {
    auto agree = [](const char* what, const MiyuraInstanceConfig* c, MiyuraStatus want) {
        MiyuraErrorDetail d = sentinel_detail();
        MiyuraStatus v = miyura_validate_config(c, &d);
        MiyuraStatus cr = create_status(c);
        if (v != want || cr != want || d.status != want) {
            tfw::report_fail(__FILE__, __LINE__,
                             std::string(what) + ": validate=" + std::to_string(v) + " create=" + std::to_string(cr) +
                                 " want=" + std::to_string(want));
        }
        ++tfw::checks();
    };
    // 合法：*out 全 -1/0
    {
        GOOD(m);
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_validate_config(&m.cfg, &d), MIYURA_OK);
        CHECK_EQ(d.status, 0);
        CHECK_EQ(d.chain_index, -1);
        CHECK_EQ(d.node_index, -1);
        CHECK_EQ(d.item_index, -1);
        CHECK_EQ(d.element_index, -1);
        CHECK_EQ(d.field_code, 0u);
        CHECK_EQ(d.stage, 0u);
        CHECK_EQ(d.substage, 0u);
        CHECK_EQ(d.struct_size, 36u);
    }
    agree("1 NULL_POINTER", nullptr, MIYURA_ERR_NULL_POINTER);
    { GOOD(m); m.cfg.struct_size = 63; agree("2 INVALID_STRUCT_SIZE", &m.cfg, MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { GOOD(m); m.cfg.profile_version = 3; agree("3 UNSUPPORTED_VERSION", &m.cfg, MIYURA_ERR_UNSUPPORTED_VERSION); }
    { GOOD(m); m.cfg.run_mode = 2; agree("4 UNKNOWN_FLAG_OR_ENUM", &m.cfg, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { GOOD(m); m.cfg.time_adapter.max_substeps = 1; agree("5 INVALID_ARGUMENT", &m.cfg, MIYURA_ERR_INVALID_ARGUMENT); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].root_radius = tfw::ffrom(0x7fc00000u); m.finalize();
      agree("6 INVALID_DOMAIN", &m.cfg, MIYURA_ERR_INVALID_DOMAIN); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].node_count = 1; m.finalize(); m.chains[0].node_count = 1;
      agree("7 DEGENERATE_TOPOLOGY", &m.cfg, MIYURA_ERR_DEGENERATE_TOPOLOGY); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].has_external_parent = 0; m.chains[0].parent_ref.chain_index = 9;
      m.finalize(); agree("8 INVALID_TOPOLOGY_REF", &m.cfg, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model m; for (int i = 0; i < 257; ++i) m.add_chain(2, 0.1f); m.finalize();
      agree("9 LIMIT_EXCEEDED", &m.cfg, MIYURA_ERR_LIMIT_EXCEEDED); }
    // max_substeps > 64 归 ⑨(f) INVALID_DOMAIN（v1.0 为 LIMIT_EXCEEDED，D3 差异）
    {
        Model m = hanging_chain(3, 0.1f);
        m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        m.cfg.time_adapter.ref_frame_rate_hz = 60.0f;
        m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
        m.cfg.time_adapter.max_substeps = 65;
        m.finalize();
        m.cfg.time_adapter.max_substeps = 65;
        check_detail("max_substeps 65", &m.cfg,
                     {MIYURA_ERR_INVALID_DOMAIN, 9, 6, MIYURA_FIELD_TA_MAX_SUBSTEPS, -1, -1, -1, -1});
        m.cfg.time_adapter.max_substeps = 64;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
    }
}

// ============================================================
TEST(r3_c7a_5_first_error_location) {
    // (i) ① 早于 ②：链 0 的 nodes 为 NULL（①）与链 1 的 struct_size 错（②）并存 → ①
    {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(3, 0.1f);
        m.finalize();
        MiyuraChainDesc ch[2] = {m.chains[0], m.chains[1]};
        ch[0].nodes = nullptr;
        ch[1].struct_size = 160;
        MiyuraModelDesc md = m.desc;
        md.chains = ch;
        MiyuraInstanceConfig c = m.cfg;
        c.model = &md;
        check_detail("(i) 1 before 2", &c, {MIYURA_ERR_NULL_POINTER, 1, 0, MIYURA_FIELD_CHAIN_NODES, 0, -1, -1, -1});
    }
    // (ii) ⑨(b) 退化早于超限：链 0 有 513 个节点（LIMIT），链 1 只有 1 个节点（DEGENERATE）→ 退化，链 1
    {
        Model m = hanging_chain(513, 0.01f);
        m.add_chain(1, 0.1f);
        m.finalize();
        check_detail("(ii) degenerate before limit", &m.cfg,
                     {MIYURA_ERR_DEGENERATE_TOPOLOGY, 9, 2, MIYURA_FIELD_CHAIN_NODE_COUNT, 1, -1, -1, -1});
    }
    // (iii) 同层文档序：链 0 节点 5 铰链反转（NODE_HINGE_MAX）早于链 0 节点 6 权重非法与链 1 根半径负值
    {
        Model m;
        m.add_chain(8, 0.05f);
        m.add_chain(3, 0.1f);
        m.nodes[0][4].hinge_min[1] = 1.0f;  // nodes[0][4] 对应节点 5
        m.nodes[0][4].hinge_max[1] = -1.0f;
        m.nodes[0][5].weight = 0.0f;       // 节点 6：weight < 1e-6
        m.chains[1].root_radius = -1.0f;
        m.finalize();
        check_detail("(iii) document order", &m.cfg,
                     {MIYURA_ERR_INVALID_DOMAIN, 9, 6, MIYURA_FIELD_NODE_HINGE_MAX, 0, 5, -1, -1});
    }
    // (iv) 同伴 chain_index 越界：链 0 节点 2 的同伴 (7,1)
    {
        Model m;
        m.add_chain(3, 0.1f);
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.comps[0][1].push_back(MiyuraCompanionRef{7, 1});
        m.finalize();
        check_detail("(iv) companion chain_index", &m.cfg,
                     {MIYURA_ERR_INVALID_TOPOLOGY_REF, 9, 5, MIYURA_FIELD_NODE_COMPANION_CHAIN_INDEX, 0, 2, 0, -1});
    }
    // (v) ⑨(d) PRIMARY_BONE_ID_B 早于 ⑨(f) 负半径：胶囊缺 bone_id_b 且半径为负
    {
        Model m;
        m.add_chain(3, 0.1f);
        MiyuraStaticCollider s{};
        s.type = MIYURA_COLLIDER_CAPSULE;
        s.bone_id_a = 1;
        s.bone_id_b = MIYURA_BONE_ID_NONE;
        s.radius = -1.0f;
        m.prim[0].push_back(s);
        m.finalize();
        check_detail("(v) (d) before (f)", &m.cfg,
                     {MIYURA_ERR_INVALID_ARGUMENT, 9, 4, MIYURA_FIELD_PRIMARY_BONE_ID_B, 0, -1, 0, -1});
    }
    // 其余定位抽样
    { GOOD(m); MiyuraInstanceConfig* c = &m.cfg; c = nullptr;
      check_detail("config NULL", c, {MIYURA_ERR_NULL_POINTER, 1, 0, MIYURA_FIELD_CONFIG_PTR, -1, -1, -1, -1}); }
    { GOOD(m); m.cfg.struct_size = 63;
      check_detail("config size", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_CONFIG_STRUCT_SIZE, -1, -1, -1, -1}); }
    { GOOD(m); m.cfg.time_adapter.struct_size = 36;
      check_detail("ta size", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_TA_STRUCT_SIZE, -1, -1, -1, -1}); }
    { GOOD(m); m.nodes[0][1].struct_size = 199;  // 节点 2
      check_detail("node size", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_NODE_STRUCT_SIZE, 0, 2, -1, -1}); }
    { GOOD(m); m.cfg.profile_version = 3;
      check_detail("profile", &m.cfg, {MIYURA_ERR_UNSUPPORTED_VERSION, 3, 0, MIYURA_FIELD_CONFIG_PROFILE_VERSION, -1, -1, -1, -1}); }
    { GOOD(m); m.cfg.run_mode = 7;
      check_detail("run_mode", &m.cfg, {MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 9, 3, MIYURA_FIELD_CONFIG_RUN_MODE, -1, -1, -1, -1}); }
    { GOOD(m); m.chains[0].has_terminal_bone = 0; m.chains[0].terminal_length = 1.0f;
      check_detail("terminal_length", &m.cfg, {MIYURA_ERR_INVALID_ARGUMENT, 9, 4, MIYURA_FIELD_CHAIN_TERMINAL_LENGTH, 0, -1, -1, -1}); }
    { GOOD(m); m.chains[0].has_external_parent = 0; m.chains[0].parent_ref = {0, 0, 0, {0, 0, 0}};
      check_detail("self parent", &m.cfg, {MIYURA_ERR_INVALID_TOPOLOGY_REF, 9, 5, MIYURA_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX, 0, -1, -1, -1}); }
    { GOOD(m); m.chains[0].gravity = -1.0f;
      check_detail("gravity", &m.cfg, {MIYURA_ERR_INVALID_DOMAIN, 9, 6, MIYURA_FIELD_CHAIN_GRAVITY, 0, -1, -1, -1}); }
    { Model m; m.add_chain(3, 0.1f);
      MiyuraStaticCollider s{}; s.type = MIYURA_COLLIDER_SPHERE; s.bone_id_a = 1; s.bone_id_b = MIYURA_BONE_ID_NONE; s.radius = 0.1f;
      s.point_a = {0, 0, 0}; m.sec[0].push_back(s); m.sec[0].push_back(s); m.sec[0][1].radius = -1.0f; m.finalize();
      check_detail("secondary radius", &m.cfg, {MIYURA_ERR_INVALID_DOMAIN, 9, 6, MIYURA_FIELD_SECONDARY_RADIUS, 0, -1, 1, -1}); }
    // ⑨(b) 超限字段
    { Model m = hanging_chain(3, 0.1f); m.comps[0][0].assign(17, MiyuraCompanionRef{0, 1}); m.chains[0].compute_mode = 0; m.finalize();
      check_detail("companion_count 17", &m.cfg, {MIYURA_ERR_LIMIT_EXCEEDED, 9, 2, MIYURA_FIELD_NODE_COMPANION_COUNT, 0, 1, -1, -1}); }
}

// ============================================================
TEST(r3_c7a_6_validate_out_rules) {
    GOOD(m);
    // out == NULL：仅返回裁决码
    CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
    { GOOD(b); b.cfg.run_mode = 9; CHECK_EQ(miyura_validate_config(&b.cfg, nullptr), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    CHECK_EQ(miyura_validate_config(nullptr, nullptr), MIYURA_ERR_NULL_POINTER);
    // struct_size == 35：INVALID_STRUCT_SIZE 且零写出
    {
        MiyuraErrorDetail d = sentinel_detail();
        d.struct_size = 35;
        MiyuraErrorDetail before = d;
        CHECK_EQ(miyura_validate_config(&m.cfg, &d), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(std::memcmp(&d, &before, sizeof d) == 0);
        // 对配置也非法时 ① 先于 out 检查
        CHECK_EQ(miyura_validate_config(nullptr, &d), MIYURA_ERR_NULL_POINTER);
        CHECK(std::memcmp(&d, &before, sizeof d) == 0);
    }
    // config == NULL 配合法 out：NULL_POINTER 且写 CONFIG_PTR
    {
        MiyuraErrorDetail d = sentinel_detail();
        CHECK_EQ(miyura_validate_config(nullptr, &d), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(d.status, static_cast<int32_t>(MIYURA_ERR_NULL_POINTER));
        CHECK_EQ(d.field_code, MIYURA_FIELD_CONFIG_PTR);
        CHECK_EQ(d.stage, 1u);
        CHECK_EQ(d.chain_index, -1);
    }
    // struct_size == 48：字节 36..47 保持
    {
        struct Big {
            MiyuraErrorDetail d;
            uint8_t tail[12];
        } b;
        std::memset(&b, 0xA5, sizeof b);
        b.d.struct_size = 48;
        GOOD(bad);
        bad.chains[0].gravity = -1.0f;
        CHECK_EQ(miyura_validate_config(&bad.cfg, &b.d), MIYURA_ERR_INVALID_DOMAIN);
        for (int i = 0; i < 12; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
        CHECK_EQ(b.d.struct_size, 48u);
        CHECK_EQ(b.d.field_code, MIYURA_FIELD_CHAIN_GRAVITY);
        CHECK_EQ(miyura_validate_config(&m.cfg, &b.d), MIYURA_OK);
        CHECK_EQ(b.d.field_code, 0u);
        for (int i = 0; i < 12; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
    }
}

// ============================================================
// 十万次降为一万次以控制用时（逻辑相同）。
TEST(r3_c7a_7_purity_and_concurrency) {
    GOOD(m);
    std::vector<uint8_t> before(reinterpret_cast<uint8_t*>(&m.cfg), reinterpret_cast<uint8_t*>(&m.cfg) + sizeof m.cfg);
    GOOD(bad);
    bad.chains[0].wetness = 2.0f;
    for (int i = 0; i < 10000; ++i) {
        MiyuraErrorDetail d = sentinel_detail();
        if (miyura_validate_config(&m.cfg, &d) != MIYURA_OK) { CHECK(false); break; }
        if (miyura_validate_config(&bad.cfg, &d) != MIYURA_ERR_INVALID_DOMAIN) { CHECK(false); break; }
    }
    CHECK(std::memcmp(before.data(), &m.cfg, sizeof m.cfg) == 0);
    // 四线程并发读同一 config，结果一致；同时与 create 并发无死锁
    std::atomic<int> bad_results{0};
    auto worker = [&]() {
        for (int i = 0; i < 2000; ++i) {
            MiyuraErrorDetail d = sentinel_detail();
            if (miyura_validate_config(&bad.cfg, &d) != MIYURA_ERR_INVALID_DOMAIN ||
                d.field_code != MIYURA_FIELD_CHAIN_WETNESS)
                ++bad_results;
            if (miyura_validate_config(&m.cfg, &d) != MIYURA_OK) ++bad_results;
        }
    };
    std::vector<std::thread> th;
    for (int i = 0; i < 4; ++i) th.emplace_back(worker);
    std::thread creator([&]() {
        for (int i = 0; i < 200; ++i) {
            MiyuraInstance* p = nullptr;
            if (miyura_create(&m.cfg, &p) != MIYURA_OK) ++bad_results;
            else miyura_destroy(p);
        }
    });
    for (auto& t : th) t.join();
    creator.join();
    CHECK_EQ(bad_results.load(), 0);
}

// ============================================================
TEST(r3_c7a_8_validate_vs_model_digest) {
    auto cmp = [](const char* what, Model& m) {
        m.finalize();
        MiyuraStatus v = miyura_validate_config(&m.cfg, nullptr);
        uint8_t dg[32];
        MiyuraStatus d = miyura_compute_model_digest(&m.desc, MIYURA_PROFILE_VERSION_1, dg);
        if (v != d) tfw::report_fail(__FILE__, __LINE__, std::string(what) + ": validate vs digest differ");
        ++tfw::checks();
        return v;
    };
    { Model m = hanging_chain(3, 0.1f); CHECK_EQ(cmp("good", m), MIYURA_OK); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].gravity = -1.0f; CHECK_EQ(cmp("domain", m), MIYURA_ERR_INVALID_DOMAIN); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].has_external_parent = 0; m.chains[0].parent_ref.chain_index = 4;
      CHECK_EQ(cmp("ref", m), MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].collision_mode = 3; CHECK_EQ(cmp("enum", m), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model m = hanging_chain(3, 0.1f); m.chains[0].terminal_length = 1.0f; CHECK_EQ(cmp("unused", m), MIYURA_ERR_INVALID_ARGUMENT); }
    { Model m; for (int i = 0; i < 257; ++i) m.add_chain(2, 0.1f); CHECK_EQ(cmp("limit", m), MIYURA_ERR_LIMIT_EXCEEDED); }
    { Model m = hanging_chain(2, 0.1f); m.nodes[0][0].struct_size = 100; CHECK_EQ(cmp("size", m), MIYURA_ERR_INVALID_STRUCT_SIZE); }
}

// ============================================================
TEST(r3_c7a_9_query_chain_info) {
    // 3 链模型（手算）：
    //  链 0：外部父、N=4、终端骨、compute AUTO、collision_mode 1、1 主 + 2 二级碰撞体；节点 1 同伴 (1,2)；节点 3 朝向参考启用
    //  链 1：内部父 (0, 终端)、N=3、AUTO、target_chain_index 0
    //  链 2：内部父 (1, 节点 2)、N=2、compute SINGLE（单链顺序管线）
    // 扁平首节点：0、4、7；终端 0 号只属链 0；外部父 0 号属链 0。
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    m.add_chain(2, 0.1f);
    m.chains[0].has_terminal_bone = 1;
    m.chains[0].terminal_length = 0.05f;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;
    m.chains[0].first_pass_priority = 0;
    m.chains[0].stage_a_refresh_matrices = 1;
    MiyuraStaticCollider s{};
    s.type = MIYURA_COLLIDER_SPHERE;
    s.bone_id_a = 5;
    s.bone_id_b = MIYURA_BONE_ID_NONE;
    s.radius = 0.1f;
    m.prim[0].push_back(s);
    m.sec[0].push_back(s);
    m.sec[0].push_back(s);
    m.comps[0][0].push_back(MiyuraCompanionRef{1, 2});
    {
        MiyuraOrientRefDesc& o = m.nodes[0][2].orient_ref;  // 节点 3
        o.enabled = 1;
        o.target_n = {0, 1, 0, {0, 0, 0}};
        o.target_u = {0, 2, 0, {0, 0, 0}};
        o.target_d = {0, 3, 0, {0, 0, 0}};
        o.target_l = {0, 0, 1, {0, 0, 0}};  // 终端
        o.target_r = {0, 1, 0, {0, 0, 0}};
        o.local_correction = mat_identity();
    }
    m.chains[1].has_external_parent = 0;
    m.chains[1].parent_ref = {0, 0, 1, {0, 0, 0}};
    m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].target_chain_index = 0;
    m.chains[2].has_external_parent = 0;
    m.chains[2].parent_ref = {1, 2, 0, {0, 0, 0}};
    m.finalize();
    MiyuraInstance* p = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
    if (!p) return;

    MiyuraChainInfo ci;
    std::memset(&ci, 0xCD, sizeof ci);
    ci.struct_size = sizeof ci;
    CHECK_EQ(miyura_query_chain_info(p, 0, &ci), MIYURA_OK);
    CHECK_EQ(ci.chain_index, 0u);
    CHECK_EQ(ci.first_node_index, 0u);
    CHECK_EQ(ci.node_count, 4u);
    CHECK_EQ(ci.terminal_index, 0u);
    CHECK_EQ(ci.external_parent_index, 0u);
    CHECK_EQ(ci.parent_chain_index, -1);
    CHECK_EQ(ci.parent_node_index, -1);
    CHECK_EQ(ci.parent_is_terminal, 0u);
    CHECK_EQ(ci.target_chain_index, -1);
    CHECK_EQ(ci.primary_collider_count, 1u);
    CHECK_EQ(ci.secondary_env_collider_count, 2u);
    CHECK_EQ(ci.companion_total, 1u);
    CHECK_EQ(ci.orient_ref_count, 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.has_external_parent), 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.has_terminal_bone), 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.collision_mode), 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.compute_mode), 0u);
    CHECK_EQ(static_cast<uint32_t>(ci.pipeline), 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.first_pass_priority), 0u);
    CHECK_EQ(static_cast<uint32_t>(ci.stage_a_refresh_matrices), 1u);

    CHECK_EQ(miyura_query_chain_info(p, 1, &ci), MIYURA_OK);
    CHECK_EQ(ci.chain_index, 1u);
    CHECK_EQ(ci.first_node_index, 4u);
    CHECK_EQ(ci.node_count, 3u);
    CHECK_EQ(ci.terminal_index, MIYURA_INDEX_NONE);
    CHECK_EQ(ci.external_parent_index, MIYURA_INDEX_NONE);
    CHECK_EQ(ci.parent_chain_index, 0);
    CHECK_EQ(ci.parent_node_index, 0);  // 引终端：node_index == 0, is_terminal == 1
    CHECK_EQ(static_cast<uint32_t>(ci.parent_is_terminal), 1u);
    CHECK_EQ(ci.target_chain_index, 0);
    CHECK_EQ(ci.companion_total, 0u);
    CHECK_EQ(static_cast<uint32_t>(ci.pipeline), 1u);

    CHECK_EQ(miyura_query_chain_info(p, 2, &ci), MIYURA_OK);
    CHECK_EQ(ci.first_node_index, 7u);
    CHECK_EQ(ci.node_count, 2u);
    CHECK_EQ(ci.parent_chain_index, 1);
    CHECK_EQ(ci.parent_node_index, 2);
    CHECK_EQ(static_cast<uint32_t>(ci.parent_is_terminal), 0u);
    CHECK_EQ(static_cast<uint32_t>(ci.compute_mode), 1u);
    CHECK_EQ(static_cast<uint32_t>(ci.pipeline), 0u);  // 单链顺序管线

    // 稳定性
    MiyuraChainInfo c2 = ci;
    CHECK_EQ(miyura_query_chain_info(p, 2, &c2), MIYURA_OK);
    CHECK(std::memcmp(&ci, &c2, sizeof ci) == 0);

    // 失败路径零写出：chain_index == chain_count、out == NULL、struct_size == 59
    MiyuraChainInfo sent;
    std::memset(&sent, 0x77, sizeof sent);
    sent.struct_size = sizeof sent;
    MiyuraChainInfo keep = sent;
    CHECK_EQ(miyura_query_chain_info(p, 3, &sent), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK(std::memcmp(&sent, &keep, sizeof sent) == 0);
    CHECK_EQ(miyura_query_chain_info(p, 0, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_query_chain_info(nullptr, 0, &sent), MIYURA_ERR_NULL_POINTER);
    sent.struct_size = 59;
    keep = sent;
    CHECK_EQ(miyura_query_chain_info(p, 0, &sent), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK(std::memcmp(&sent, &keep, sizeof sent) == 0);
    // struct_size == 64：尾部 60..63 保持
    struct Big {
        MiyuraChainInfo c;
        uint8_t tail[4];
    } b;
    std::memset(&b, 0xA5, sizeof b);
    b.c.struct_size = 64;
    CHECK_EQ(miyura_query_chain_info(p, 1, &b.c), MIYURA_OK);
    for (int i = 0; i < 4; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
    miyura_destroy(p);
}

// ============================================================：只读诊断入口穿插不改状态
TEST(r3_c7a_1_readonly_entries_do_not_perturb) {
    Model m = hanging_chain(4, 0.1f);
    m.finalize();
    MiyuraInstance *a = nullptr, *b = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &a), MIYURA_OK);
    CHECK_EQ(miyura_create(&m.cfg, &b), MIYURA_OK);
    if (!a || !b) return;
    Output oa(total_nodes(m), 0), ob(total_nodes(m), 0);
    GOOD(bad);
    bad.chains[0].gravity = -1.0f;
    for (uint64_t i = 1; i <= 20; ++i) {
        Frame f = make_frame(m, i, 1.0f);
        f.parents[0] = mat_translate(0.01f * static_cast<float>(i), 0, 0);
        f.finalize();
        // A 穿插四个只读入口（含 validate 失败与 out == NULL）
        MiyuraErrorDetail d = sentinel_detail();
        miyura_validate_config(&bad.cfg, &d);
        miyura_validate_config(&m.cfg, nullptr);
        MiyuraChainInfo ci{};
        ci.struct_size = sizeof ci;
        miyura_query_chain_info(a, 0, &ci);
        MiyuraFrameStats fs{};
        fs.struct_size = sizeof fs;
        miyura_read_frame_stats(a, -1, &fs);
        CHECK_EQ(miyura_step(a, &f.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &f.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
        miyura_read_frame_stats(a, 0, &fs);
    }
    uint32_t na = 0, nb = 0;
    miyura_query_state_size(a, &na);
    miyura_query_state_size(b, &nb);
    CHECK_EQ(na, nb);
    std::vector<uint8_t> sa(na), sb(nb);
    miyura_save_state(a, sa.data(), na);
    miyura_save_state(b, sb.data(), nb);
    CHECK(sa == sb);
    uint8_t eq = 0;
    CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
    CHECK_EQ(static_cast<uint32_t>(eq), 1u);
    miyura_destroy(a);
    miyura_destroy(b);
}

// ============================================================（测试构建夹具）
TEST(r3_c10a_1_extension_ids) {
    uint32_t blk4 = 4;
    uint32_t blk8[2] = {8, 0};
    // 非法 / 未分配 / 保留 / 预留（公开注册表为空）/ 私有未知：UNSUPPORTED_VERSION 且 *out == NULL，定位 EXT_ID
    for (uint32_t id : {0u, 1u, 2u, 10u, 11u, 0x0FFFu, 0x1000u, 0x7FFFu, 0x8000u, 0x7FFFFFFFu, 0x80000099u, 0xFFFFFFFEu, 0xFFFFFFFFu}) {
        if (ext_supported(id)) continue;  // 已实现的核心扩展不再属于“未支持”
        GOOD(m);
        MiyuraExtensionSelection e = sel(id, 1, 4, &blk4);
        m.cfg.extension_count = 1;
        m.cfg.extensions = &e;
        MiyuraInstance* p = reinterpret_cast<MiyuraInstance*>(0x1);
        CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_ERR_UNSUPPORTED_VERSION);
        CHECK(p == nullptr);
        check_detail("ext id", &m.cfg,
                     {MIYURA_ERR_UNSUPPORTED_VERSION, 3, 0, MIYURA_FIELD_EXT_ID, -1, -1, 0, -1});
    }
    // 夹具编号（模拟“转有效”）：版本 1 可建，0/2 拒收（EXT_VERSION）
    {
        GOOD(m);
        MiyuraExtensionSelection e = sel(0x80000001u, 1, 4, &blk4);
        m.cfg.extension_count = 1;
        m.cfg.extensions = &e;
        MiyuraInstance* p = nullptr;
        CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
        if (p) {
            // 空夹具：状态块无扩展私有状态；实例照常步进
            Output o(total_nodes(m), 0);
            Frame f = make_frame(m, 1, 1.0f);
            CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
            miyura_destroy(p);
        }
        for (uint32_t ver : {0u, 2u}) {
            e.version = ver;
            check_detail("ext version", &m.cfg,
                         {MIYURA_ERR_UNSUPPORTED_VERSION, 3, 0, MIYURA_FIELD_EXT_VERSION, -1, -1, 0, -1});
        }
    }
    // 同条目 id 与 version 同错先报 EXT_ID
    {
        GOOD(m);
        MiyuraExtensionSelection e = sel(0x80000099u, 9, 4, &blk4);
        m.cfg.extension_count = 1;
        m.cfg.extensions = &e;
        check_detail("id before version", &m.cfg,
                     {MIYURA_ERR_UNSUPPORTED_VERSION, 3, 0, MIYURA_FIELD_EXT_ID, -1, -1, 0, -1});
    }
    // 重复 id（记后出现者）：INVALID_ARGUMENT / EXT_DUPLICATE_ID
    {
        GOOD(m);
        MiyuraExtensionSelection e[3] = {sel(0x80000001u, 1, 4, &blk4), sel(0x80000002u, 1, 8, blk8),
                                         sel(0x80000001u, 1, 4, &blk4)};
        m.cfg.extension_count = 3;
        m.cfg.extensions = e;
        check_detail("duplicate id", &m.cfg,
                     {MIYURA_ERR_INVALID_ARGUMENT, 9, 4, MIYURA_FIELD_EXT_DUPLICATE_ID, -1, -1, 2, -1});
        // 扩展的任意排列等价：[0x80000002, 0x80000001] 与 [0x80000001, 0x80000002] 都合法
        MiyuraExtensionSelection f1[2] = {sel(0x80000002u, 1, 8, blk8), sel(0x80000001u, 1, 4, &blk4)};
        m.cfg.extension_count = 2;
        m.cfg.extensions = f1;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
        CHECK_EQ(create_status(&m.cfg), MIYURA_OK);
    }
}

// ============================================================
TEST(r3_c10a_3_extension_entry_structure) {
    uint32_t blk4 = 4;
    uint32_t blk8[2] = {8, 0};
    auto cfg_with = [](Model& m, const MiyuraExtensionSelection* e, uint32_t n) {
        m.cfg.extension_count = n;
        m.cfg.extensions = e;
    };
    // 条目 struct_size == 23 → ②（EXT_STRUCT_SIZE，item 0）
    {
        GOOD(m);
        MiyuraExtensionSelection e = sel(0x80000001u, 1, 4, &blk4);
        e.struct_size = 23;
        cfg_with(m, &e, 1);
        check_detail("es 23", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_EXT_STRUCT_SIZE, -1, -1, 0, -1});
    }
    // 元素大小不等（24 与 32）→ 首个异元素 item 1；32 字节步长的数组
    {
        GOOD(m);
        struct E32 {
            MiyuraExtensionSelection e;
            uint8_t tail[8];
        };
        // 第 0 个元素 24 字节但以 24 字节步长排布第二个元素 struct_size = 32
        MiyuraExtensionSelection arr[2] = {sel(0x80000001u, 1, 4, &blk4), sel(0x80000002u, 1, 8, blk8)};
        arr[1].struct_size = 32;
        cfg_with(m, arr, 2);
        check_detail("es unequal", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_EXT_STRUCT_SIZE, -1, -1, 1, -1});
        // struct_size == 32 且尾部非零 → 拒收；全零尾须接受（步长 32）
        E32 w[1];
        std::memset(&w, 0, sizeof w);
        w[0].e = sel(0x80000001u, 1, 4, &blk4);
        w[0].e.struct_size = 32;
        w[0].tail[3] = 1;
        cfg_with(m, &w[0].e, 1);
        check_detail("es 32 dirty", &m.cfg, {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_EXT_STRUCT_SIZE, -1, -1, 0, -1});
        w[0].tail[3] = 0;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
        CHECK_EQ(create_status(&m.cfg), MIYURA_OK);
    }
    // params_bytes == 3 / 首 4 字节不符 → INVALID_STRUCT_SIZE（EXT_PARAMS_BLOCK_SIZE）
    {
        GOOD(m);
        uint32_t buf[2] = {3, 0};
        MiyuraExtensionSelection e = sel(0x80000001u, 1, 3, buf);
        cfg_with(m, &e, 1);
        check_detail("params_bytes 3", &m.cfg,
                     {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_EXT_PARAMS_BLOCK_SIZE, -1, -1, 0, -1});
        uint32_t bad4 = 5;
        e = sel(0x80000001u, 1, 4, &bad4);
        check_detail("params first4", &m.cfg,
                     {MIYURA_ERR_INVALID_STRUCT_SIZE, 2, 0, MIYURA_FIELD_EXT_PARAMS_BLOCK_SIZE, -1, -1, 0, -1});
    }
    // params_bytes > 0 && params == NULL → NULL_POINTER（①，EXT_PARAMS）
    {
        GOOD(m);
        MiyuraExtensionSelection e = sel(0x80000001u, 1, 4, nullptr);
        cfg_with(m, &e, 1);
        check_detail("params NULL", &m.cfg, {MIYURA_ERR_NULL_POINTER, 1, 0, MIYURA_FIELD_EXT_PARAMS, -1, -1, 0, -1});
    }
    // params_bytes = 16777217 且首 4 字节同为 16777217 → 通过 ②，⑨(b) LIMIT_EXCEEDED（EXT_PARAMS_BYTES）
    {
        GOOD(m);
        uint32_t big[2] = {16777217u, 0};
        MiyuraExtensionSelection e = sel(0x80000001u, 1, 16777217u, big);
        cfg_with(m, &e, 1);
        check_detail("params_bytes limit", &m.cfg,
                     {MIYURA_ERR_LIMIT_EXCEEDED, 9, 2, MIYURA_FIELD_EXT_PARAMS_BYTES, -1, -1, 0, -1});
    }
    // extension_count == 65 → ⑨(b) CONFIG_EXTENSION_COUNT（只读前 64 项；再多项不读取）
    {
        GOOD(m);
        std::vector<MiyuraExtensionSelection> arr;
        for (uint32_t i = 0; i < 65; ++i) arr.push_back(sel(0x80000100u + (i % 64), 1, 4, &blk4));
        cfg_with(m, arr.data(), 65);
        check_detail("ext count 65", &m.cfg,
                     {MIYURA_ERR_LIMIT_EXCEEDED, 9, 2, MIYURA_FIELD_CONFIG_EXTENSION_COUNT, -1, -1, -1, -1});
    }
    (void)blk8;
}

// ============================================================ 与 ⑨(h1)
TEST(r3_c10a_14_h1_h2) {
    uint32_t blk4 = 4;
    uint32_t okflag[2] = {8, 0}, badflag[2] = {8, 1};
    // ⑨(h1)：夹具 0x80000002 flag 非 0 → INVALID_DOMAIN、private 0x0A01、element_index 0、item = 数组下标
    {
        GOOD(m);
        MiyuraExtensionSelection e[2] = {sel(0x80000001u, 1, 4, &blk4), sel(0x80000002u, 1, 8, badflag)};
        m.cfg.extension_count = 2;
        m.cfg.extensions = e;
        check_detail("h1", &m.cfg,
                     {MIYURA_ERR_INVALID_DOMAIN, 9, 8, MIYURA_FIELD_EXT_PRIVATE_PARAMS, -1, -1, 1, 0});
        e[1].params = okflag;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
        // 模型错误先于 ⑨(h1)
        m.chains[0].gravity = -1.0f;
        e[1].params = badflag;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_ERR_INVALID_DOMAIN);
        MiyuraErrorDetail d = sentinel_detail();
        miyura_validate_config(&m.cfg, &d);
        CHECK_EQ(d.substage, 6u);
    }
    // (1) 单扩展 state_bytes = 67108868 > 64 MiB → ⑨(h2) LIMIT_EXCEEDED、0x0809、item = 下标、element -1
    {
        GOOD(m);
        MiyuraExtensionSelection e[2] = {sel(0x80000001u, 1, 4, &blk4), sel(0x80000003u, 1, 4, &blk4)};
        m.cfg.extension_count = 2;
        m.cfg.extensions = e;
        check_detail("h2(1)", &m.cfg,
                     {MIYURA_ERR_LIMIT_EXCEEDED, 9, 8, MIYURA_FIELD_EXT_STATE_BYTES, -1, -1, 1, -1});
        // 同时有 ⑨(h1) 错误：先报 ⑨(h1)（即使其下标在后）
        MiyuraExtensionSelection e2[2] = {sel(0x80000003u, 1, 4, &blk4), sel(0x80000002u, 1, 8, badflag)};
        m.cfg.extensions = e2;
        check_detail("h1 before h2", &m.cfg,
                     {MIYURA_ERR_INVALID_DOMAIN, 9, 8, MIYURA_FIELD_EXT_PRIVATE_PARAMS, -1, -1, 1, 0});
    }
    // (2) 全实例超 UINT32_MAX：64 个“恰 64 MiB”夹具（单扩展不超限），合计 64 * 64 MiB = 2^32 ≥ 上限 → 0x0903、全索引 -1
    {
        GOOD(m);
        std::vector<MiyuraExtensionSelection> e;
        for (uint32_t i = 0; i < 64; ++i) e.push_back(sel(0x80000100u + i, 1, 4, &blk4));
        m.cfg.extension_count = 64;
        m.cfg.extensions = e.data();
        check_detail("h2(2)", &m.cfg,
                     {MIYURA_ERR_LIMIT_EXCEEDED, 9, 8, MIYURA_FIELD_INSTANCE_STATE_BYTES, -1, -1, -1, -1});
        // 63 个：8 + 12*63 + 63*64MiB 加基础区仍 < 2^32，通过校验（不创建，避免 4 GiB 分配）
        m.cfg.extension_count = 63;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
    }
}

// ============================================================：每帧扩展通道外层检查（①②⑨(b)(c)）
// ⑨(i1)/(i2) 由 实现；此处接受情形只断言“不是通道外层错误”。
TEST(r3_c7a_31_channel_outer_checks) {
    Model m = hanging_chain(3, 0.1f);
    m.finalize();
    MiyuraInstance* p = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
    if (!p) return;
    Output o(total_nodes(m), 0);
    auto fresh = [&](uint64_t idx) { return make_frame(m, idx, 1.0f); };
    // (1) 旧大小 80 与 1.0 逐位一致；中间大小 84/88 拒收；>=96 接受（尾部全零 / 非零）
    {
        Frame f = fresh(1);
        MiyuraFrameInput in = f.in;
        in.struct_size = 80;
        CHECK_EQ(miyura_step(p, &in, &o.out), MIYURA_OK);
        Frame g = fresh(2);
        for (uint32_t sz : {84u, 88u, 95u}) {
            struct Big { MiyuraFrameInput in; uint8_t tail[16]; } b;
            std::memset(&b, 0, sizeof b);
            b.in = g.in;
            b.in.struct_size = sz;
            CHECK_EQ(miyura_step(p, &b.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        }
        struct Big { MiyuraFrameInput in; uint8_t tail[16]; } b;
        std::memset(&b, 0, sizeof b);
        b.in = g.in;
        b.in.struct_size = 96 + 8;
        b.tail[3] = 1;  // 偏移 96 + 3 超出 96 的尾部非零
        CHECK_EQ(miyura_step(p, &b.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        b.tail[3] = 0;
        CHECK_EQ(miyura_step(p, &b.in, &o.out), MIYURA_OK);  // 通道为空
    }
    // 取得下一帧号
    uint64_t next = 3;
    auto frame_with = [&](const MiyuraExtensionFrameBlock* blocks, uint32_t count) {
        Frame f = fresh(next);
        f.in.extension_frame_count = count;
        f.in.extension_frames = blocks;
        return f;
    };
    uint32_t data_ok[4] = {16, 0, 0, 0};  // 偏移 0 的 struct_size == data_bytes == 16
    auto blk = [&](uint32_t bytes, const void* data) {
        MiyuraExtensionFrameBlock b{};
        b.struct_size = sizeof b;
        b.extension_id = 0x80000001u;
        b.data_bytes = bytes;
        b.data = data;
        return b;
    };
    // (2) 空指针
    {
        Frame f = frame_with(nullptr, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_NULL_POINTER);
        MiyuraExtensionFrameBlock b = blk(16, nullptr);
        f = frame_with(&b, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_NULL_POINTER);
    }
    // (3) 块大小：23 / 不等 / 32 尾非零 / data_bytes < 4 / 首 4 字节不符
    {
        MiyuraExtensionFrameBlock b = blk(16, data_ok);
        b.struct_size = 23;
        Frame f = frame_with(&b, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        MiyuraExtensionFrameBlock two[2] = {blk(16, data_ok), blk(16, data_ok)};
        two[1].struct_size = 32;
        f = frame_with(two, 2);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        struct B32 { MiyuraExtensionFrameBlock b; uint8_t tail[8]; } w;
        std::memset(&w, 0, sizeof w);
        w.b = blk(16, data_ok);
        w.b.struct_size = 32;
        w.tail[1] = 1;
        f = frame_with(&w.b, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        w.tail[1] = 0;  // 32 全零尾须接受（不是 INVALID_STRUCT_SIZE）
        f = frame_with(&w.b, 1);
        MiyuraStatus acc = miyura_step(p, &f.in, &o.out);
        CHECK(acc != MIYURA_ERR_INVALID_STRUCT_SIZE);
        if (acc == MIYURA_OK) ++next;  // 成功则帧号前进
        MiyuraExtensionFrameBlock small = blk(3, data_ok);
        f = frame_with(&small, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        uint32_t wrong[4] = {12, 0, 0, 0};
        MiyuraExtensionFrameBlock mism = blk(16, wrong);
        f = frame_with(&mism, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    // (4) 容量：count == 65（含 0xFFFFFFFF，配前 64 个合法块）与 data_bytes == 16777217
    {
        std::vector<MiyuraExtensionFrameBlock> bl(64, blk(16, data_ok));
        Frame f = frame_with(bl.data(), 65);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
        f = frame_with(bl.data(), 0xFFFFFFFFu);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
        uint32_t huge[2] = {16777217u, 0};
        MiyuraExtensionFrameBlock b = blk(16777217u, huge);
        f = frame_with(&b, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
    }
    // (5) 保留位
    {
        MiyuraExtensionFrameBlock b = blk(16, data_ok);
        b.reserved = 1;
        Frame f = frame_with(&b, 1);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        b.reserved = 0;
        f = frame_with(&b, 0);
        f.in.reserved2 = 1;
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    // (6) skip == 1 短路：外层 ①② 之后短路跳过 ⑨(b)(c)（成功返回 OK）
    {
        MiyuraExtensionFrameBlock b = blk(16, data_ok);
        b.reserved = 1;
        Frame f = frame_with(&b, 1);
        f.in.skip = 1;
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        MiyuraExtensionFrameBlock bad = blk(16, data_ok);
        bad.struct_size = 23;  // ② 早于 ⑧：skip == 1 也拒收
        f = frame_with(&bad, 1);
        f.in.skip = 1;
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    // miyura_advance_time：72 / 88 规则（时间策略须非 MANUAL_ONLY）
    miyura_destroy(p);
    Model fm = hanging_chain(3, 0.1f);
    fm.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    fm.cfg.time_adapter.ref_frame_rate_hz = 60.0f;
    fm.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    fm.cfg.time_adapter.max_substeps = 4;
    fm.finalize();
    fm.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    fm.cfg.time_adapter.ref_frame_rate_hz = 60.0f;
    fm.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    fm.cfg.time_adapter.max_substeps = 4;
    CHECK_EQ(miyura_create(&fm.cfg, &p), MIYURA_OK);
    if (!p) return;
    Frame f = make_frame(fm, 1, 1.0f);
    auto adv = [&](uint32_t sz, const MiyuraExtensionFrameBlock* blocks, uint32_t count, uint32_t res2) {
        struct Big { MiyuraTimeAdvanceInput in; uint8_t tail[16]; } b;
        std::memset(&b, 0, sizeof b);
        b.in.struct_size = sz;
        b.in.external_parent_count = f.in.external_parent_count;
        b.in.chain_count = f.in.chain_count;
        b.in.external_parent_transforms = f.in.external_parent_transforms;
        b.in.chains = f.in.chains;
        b.in.extension_frame_count = count;
        b.in.reserved2 = res2;
        b.in.extension_frames = blocks;
        uint32_t subs = 0;
        return miyura_advance_time(p, 1.0f / 60.0f, &b.in, &o.out, &subs);
    };
    CHECK_EQ(adv(72, nullptr, 0, 0), MIYURA_OK);
    CHECK_EQ(adv(76, nullptr, 0, 0), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(adv(80, nullptr, 0, 0), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(adv(87, nullptr, 0, 0), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(adv(88, nullptr, 0, 0), MIYURA_OK);
    CHECK_EQ(adv(88, nullptr, 1, 0), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(adv(88, nullptr, 0, 1), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    MiyuraExtensionFrameBlock b = blk(16, data_ok);
    b.struct_size = 20;
    CHECK_EQ(adv(88, &b, 1, 0), MIYURA_ERR_INVALID_STRUCT_SIZE);
    b.struct_size = 24;
    b.data_bytes = 16777217u;
    CHECK_EQ(adv(88, &b, 1, 0), MIYURA_ERR_INVALID_STRUCT_SIZE);  // 首 4 字节 16 != 16777217：② 先于 ⑨(b)
    miyura_destroy(p);
}

TFW_MAIN()
