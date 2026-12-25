// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include <xmmintrin.h>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace tu;

static MiyuraStatus try_create(Model& m, MiyuraInstance** out) {
    m.finalize();
    return miyura_create(&m.cfg, out);
}

static void expect_create(Model& m, MiyuraStatus code, int line) {
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(0x1);
    MiyuraStatus st = try_create(m, &inst);
    ++tfw::checks();
    if (st != code) tfw::report_fail(__FILE__, line, "create status " + std::to_string(st) + " want " + std::to_string(code));
    if (code != MIYURA_OK && inst != nullptr) tfw::report_fail(__FILE__, line, "out_instance not NULL on failure");
    if (st == MIYURA_OK) miyura_destroy(inst);
}
#define EXPECT_CREATE(m, code) expect_create(m, code, __LINE__)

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
static uint32_t ext_unimplemented_id() {
    for (uint32_t id = 12; id >= 1; --id)
        if (!ext_supported(id)) return id;
    return 13u;
}

TEST(c7_9_query_version) {
    MiyuraVersionInfo a{}, b{};
    a.struct_size = b.struct_size = sizeof(MiyuraVersionInfo);
    CHECK_EQ(miyura_query_version(&a), MIYURA_OK);
    CHECK_EQ(miyura_query_version(&b), MIYURA_OK);
    CHECK(std::memcmp(&a, &b, sizeof a) == 0);
    CHECK_EQ(a.supported_profile_count, 2u);
    CHECK(a.supported_profiles && a.supported_profiles[0] == 1u && a.supported_profiles[1] == 2u);
    CHECK(ext_list_ok(a));
    unsigned char big[48];
    std::memset(big, 0xAB, sizeof big);
    uint32_t sz = 48;
    std::memcpy(big, &sz, 4);
    CHECK_EQ(miyura_query_version(reinterpret_cast<MiyuraVersionInfo*>(big)), MIYURA_OK);
    for (int i = 40; i < 48; ++i) CHECK(big[i] == 0xAB);
    MiyuraVersionInfo small{};
    small.struct_size = 39;
    CHECK_EQ(miyura_query_version(&small), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(miyura_query_version(nullptr), MIYURA_ERR_NULL_POINTER);
}

TEST(create_destroy_roundtrip) {
    Model m = hanging_chain(5, 0.1f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(try_create(m, &inst), MIYURA_OK);
    CHECK(inst != nullptr);
    MiyuraInstanceLayout L{};
    L.struct_size = sizeof L;
    CHECK_EQ(miyura_query_instance_layout(inst, &L), MIYURA_OK);
    CHECK_EQ(L.chain_count, 1u);
    CHECK_EQ(L.external_parent_count, 1u);
    CHECK_EQ(L.total_node_count, 5u);
    CHECK_EQ(L.total_terminal_count, 0u);
    CHECK_EQ(L.collision_bone_count, 0u);
    CHECK_EQ(L.reserved, 0u);
    CHECK(L.state_bytes > 0u);
    CHECK_EQ(miyura_destroy(inst), MIYURA_OK);
    CHECK_EQ(miyura_destroy(nullptr), MIYURA_OK);
    MiyuraInstance* a = nullptr;
    MiyuraInstance* b = nullptr;
    CHECK_EQ(try_create(m, &a), MIYURA_OK);
    CHECK_EQ(try_create(m, &b), MIYURA_OK);
    CHECK(a != b);
    miyura_destroy(a);
    miyura_destroy(b);
}

TEST(c7_18_layout_query_errors) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(try_create(m, &inst), MIYURA_OK);
    CHECK_EQ(miyura_query_instance_layout(inst, nullptr), MIYURA_ERR_NULL_POINTER);
    unsigned char buf[32];
    std::memset(buf, 0xCD, sizeof buf);
    uint32_t sz = 31;
    std::memcpy(buf, &sz, 4);
    CHECK_EQ(miyura_query_instance_layout(inst, reinterpret_cast<MiyuraInstanceLayout*>(buf)),
             MIYURA_ERR_INVALID_STRUCT_SIZE);
    for (int i = 4; i < 32; ++i) CHECK(buf[i] == 0xCD);
    CHECK_EQ(miyura_get_deferred_warmup(inst, nullptr), MIYURA_ERR_NULL_POINTER);
    int32_t r = 77;
    CHECK_EQ(miyura_get_deferred_warmup(inst, &r), MIYURA_OK);
    CHECK_EQ(r, 0);
    miyura_destroy(inst);
}

TEST(create_null_and_size_errors) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(0x1);
    CHECK_EQ(miyura_create(nullptr, &inst), MIYURA_ERR_NULL_POINTER);
    CHECK(inst == nullptr);
    m.finalize();
    CHECK_EQ(miyura_create(&m.cfg, nullptr), MIYURA_ERR_NULL_POINTER);
    { Model x = m; x.finalize(); x.cfg.model = nullptr; MiyuraInstance* i2 = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i2), MIYURA_ERR_NULL_POINTER); }
    { Model x = m; x.finalize(); x.cfg.struct_size = 63; MiyuraInstance* i2 = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i2), MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { Model x = m; x.finalize(); x.cfg.time_adapter.struct_size = 36; MiyuraInstance* i2 = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i2), MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { Model x = m; x.nodes[0][1].struct_size = 199; EXPECT_CREATE(x, MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { Model x = m; x.add_chain(3, 0.1f); x.chains[1].struct_size = 160; EXPECT_CREATE(x, MIYURA_ERR_INVALID_STRUCT_SIZE); }
}

TEST(c7_8_c7_16_version_and_enums) {
    Model base = hanging_chain(3, 0.1f);
    { Model x = base; x.cfg.profile_version = 3; x.finalize(); x.cfg.profile_version = 3;
      MiyuraInstance* i = reinterpret_cast<MiyuraInstance*>(0x1);
      CHECK_EQ(miyura_create(&x.cfg, &i), MIYURA_ERR_UNSUPPORTED_VERSION); CHECK(i == nullptr); }
    { Model x = base; x.finalize();
      MiyuraExtensionSelection e{}; e.struct_size = sizeof e; e.extension_id = ext_unimplemented_id(); e.version = 1;
      x.cfg.extension_count = 1; x.cfg.extensions = &e;
      MiyuraInstance* i = reinterpret_cast<MiyuraInstance*>(0x1);
      CHECK_EQ(miyura_create(&x.cfg, &i), MIYURA_ERR_UNSUPPORTED_VERSION); CHECK(i == nullptr); }
    { Model x = base; x.finalize(); x.cfg.run_mode = 2; MiyuraInstance* i = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.finalize(); x.cfg.time_adapter.policy = 0; MiyuraInstance* i = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.finalize(); x.cfg.time_adapter.max_substeps = 1; MiyuraInstance* i = nullptr;
      CHECK_EQ(miyura_create(&x.cfg, &i), MIYURA_ERR_INVALID_ARGUMENT); }
    { Model x = base; x.chains[0].reserved0[1] = 1; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.chains[0].collision_mode = 3; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.chains[0].has_terminal_bone = 2; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.nodes[0][0].rotation_axis_order = 2; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
}

TEST(c1_7_topology_limits) {
    { Model x = hanging_chain(3, 0.1f); x.chains.clear(); x.nodes.clear(); x.prim.clear(); x.sec.clear(); x.comps.clear();
      EXPECT_CREATE(x, MIYURA_ERR_DEGENERATE_TOPOLOGY); }
    { Model x = hanging_chain(3, 0.1f); x.chains[0].node_count = 1; EXPECT_CREATE(x, MIYURA_ERR_DEGENERATE_TOPOLOGY); }
    { Model x; for (int i = 0; i < 257; ++i) x.add_chain(2, 0.1f); EXPECT_CREATE(x, MIYURA_ERR_LIMIT_EXCEEDED); }
    { Model x = hanging_chain(513, 0.01f); EXPECT_CREATE(x, MIYURA_ERR_LIMIT_EXCEEDED); }
    { Model x = hanging_chain(512, 0.01f); EXPECT_CREATE(x, MIYURA_OK); }
    { Model x; for (int i = 0; i < 256; ++i) x.add_chain(2, 0.1f); EXPECT_CREATE(x, MIYURA_OK); }
}

TEST(c1_4_create_domain) {
    Model base = hanging_chain(3, 0.1f);
    { Model x = base; x.nodes[0][0].weight = 0.0f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][0].weight = 1e-7f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][0].weight = 1e-6f; EXPECT_CREATE(x, MIYURA_OK); }
    { Model x = base; x.nodes[0][0].inertia_cancel = 1.5f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][0].collision_radius = -0.1f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][1].rest_length = tfw::ffrom(0x7fc00000u); EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.chains[0].gravity = -1.0f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.chains[0].chain_friction = -0.5f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.chains[0].air_resistance = 1.01f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.chains[0].move_cancel = -1.0f; EXPECT_CREATE(x, MIYURA_OK); }
    { Model x = base; x.chains[0].move_cancel = -0.5f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.chains[0].directional_force_dir_local = {0.0f, 1.0f, 0.0f}; EXPECT_CREATE(x, MIYURA_OK); }
    { Model x = base; x.chains[0].directional_force_dir_local = {0.0f, 1.001f, 0.0f}; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][0].hinge_min[1] = 1.0f; x.nodes[0][0].hinge_max[1] = 0.5f;
      EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
    { Model x = base; x.nodes[0][0].directional_force_scale = -1.0f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_DOMAIN); }
}

TEST(c1_9_c1_10_unused_fields) {
    Model base = hanging_chain(3, 0.1f);
    { Model x = base; x.chains[0].parent_ref.chain_index = 1; EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT); }
    { Model x = base; x.chains[0].parent_ref.reserved[0] = 1; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.chains[0].terminal_length = -0.0f; EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT); }
    { Model x = base; x.chains[0].terminal_length = tfw::ffrom(0x7fc00000u); EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT); }
    { Model x = base; x.nodes[0][0].orient_ref.local_correction = mat_identity(); EXPECT_CREATE(x, MIYURA_ERR_INVALID_ARGUMENT); }
    { Model x = base; x.nodes[0][0].orient_ref.target_u.reserved[0] = 1; EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.chains[0].reserved1 = 1; x.chains[0].gravity = tfw::ffrom(0x7fc00000u);
      EXPECT_CREATE(x, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { Model x = base; x.chains[0].has_terminal_bone = 1; x.chains[0].terminal_length = 0.05f; EXPECT_CREATE(x, MIYURA_OK); }
}

TEST(c1_6_topology_refs) {
    Model base;
    base.add_chain(3, 0.1f);
    base.add_chain(3, 0.1f);
    base.chains[1].has_external_parent = 0;
    base.chains[1].parent_ref = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
    EXPECT_CREATE(base, MIYURA_OK);
    { Model x = base; x.chains[1].parent_ref.node_index = 3; EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model x = base; x.chains[1].parent_ref.chain_index = 1; EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model x = base; x.chains[1].parent_ref = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
      EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model x = base; x.chains[0].has_terminal_bone = 1; x.chains[0].terminal_length = 0.05f;
      x.chains[1].parent_ref = MiyuraNodeRef{0, 1, 1, {0, 0, 0}};
      EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF);
      x.chains[1].parent_ref = MiyuraNodeRef{0, 0, 1, {0, 0, 0}};
      EXPECT_CREATE(x, MIYURA_OK); }
    { Model x = base; x.chains[0].collision_mode = 1; EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model x = base; x.chains[1].target_chain_index = 0; EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
    { Model x = base; x.chains[0].target_chain_index = 0; x.chains[0].compute_mode = 0;
      EXPECT_CREATE(x, MIYURA_ERR_INVALID_TOPOLOGY_REF); }
}

static uint32_t chain_nodes(const Model& m) { return total_nodes(m); }

TEST(c1_5_initial_output) {
    Model m = hanging_chain(4, 0.1f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(try_create(m, &inst), MIYURA_OK);
    Output a(chain_nodes(m), 0), b(chain_nodes(m), 0);
    a.fill(0x55);
    b.fill(0x66);
    CHECK_EQ(miyura_read_output(inst, &a.out), MIYURA_OK);
    CHECK_EQ(miyura_read_output(inst, &b.out), MIYURA_OK);
    CHECK(a.bytes() == b.bytes());
    for (auto& p : a.pos) { CHECK_BITS(p.x, 0.0f); CHECK_BITS(p.y, 0.0f); CHECK_BITS(p.z, 0.0f); }
    MiyuraMat4x4 I = mat_identity();
    for (auto& mm : a.mu) CHECK(std::memcmp(&mm, &I, sizeof I) == 0);
    for (auto& mm : a.ms) CHECK(std::memcmp(&mm, &I, sizeof I) == 0);
    miyura_destroy(inst);
}

struct Fixture {
    Model m = hanging_chain(5, 0.1f);
    MiyuraInstance* inst = nullptr;
    Fixture() { m.finalize(); miyura_create(&m.cfg, &inst); }
    ~Fixture() { miyura_destroy(inst); }
    std::vector<uint8_t> snapshot() {
        Output o(total_nodes(m), 0);
        miyura_read_output(inst, &o.out);
        return o.bytes();
    }
};

static void expect_step(Fixture& fx, tu::Frame& f, MiyuraStatus code, int line) {
    f.finalize();
    std::vector<uint8_t> before = fx.snapshot();
    Output o(total_nodes(fx.m), 0);
    o.fill(0x7B);
    std::vector<uint8_t> sentinel = o.bytes();
    MiyuraStatus st = miyura_step(fx.inst, &f.in, &o.out);
    ++tfw::checks();
    if (st != code) tfw::report_fail(__FILE__, line, "step status " + std::to_string(st) + " want " + std::to_string(code));
    if (code != MIYURA_OK) {
        if (o.bytes() != sentinel) tfw::report_fail(__FILE__, line, "output written on failure");
        if (fx.snapshot() != before) tfw::report_fail(__FILE__, line, "state changed on failure");
    }
}
#define EXPECT_STEP(fx, f, code) expect_step(fx, f, code, __LINE__)

TEST(c1_2_c1_3_c1_4_frame_validation) {
    Fixture fx;
    CHECK(fx.inst != nullptr);
    { tu::Frame f = make_frame(fx.m, 2, 1.0f); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 0, 1.0f); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 1, -1.0f); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, tfw::ffrom(0x7f800000u)); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, tfw::ffrom(0x7fc00000u)); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.parents[0].m[12] = 0.0f; f.parents[0].m[14] = 1.0f;
      EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.parents[0].m[0] = 1.01f; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.parents[0].m[0] = -1.0f; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].scale.x = 1.01f; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].ground_rect.dx = -0.1f; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].move_cancel_override = 1.5f; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_DOMAIN); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].enable_secondary_env = 2; EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.in.pause = 2; EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.in.reserved[1] = 1; EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.parents.push_back(mat_identity());
      EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].reset_mode = 2; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.poses[0].resize(3); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].reset_mode = 2; f.poses[0].resize(3);
      EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 3, 1.0f); f.ctl[0].has_wind_override = 1; f.ctl[0].wind_override.x = tfw::ffrom(0x7fc00000u);
      EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 9, 1.0f); f.in.skip = 2; EXPECT_STEP(fx, f, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.finalize(); f.in.struct_size = 79;
      Output o(5, 0); CHECK_EQ(miyura_step(fx.inst, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.ctl[0].struct_size = 87; EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_STRUCT_SIZE); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.finalize(); f.in.struct_size = 0;
      CHECK_EQ(miyura_step(fx.inst, &f.in, nullptr), MIYURA_ERR_NULL_POINTER); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); f.finalize();
      Output o(5, 0); o.out.node_capacity = 4;
      CHECK_EQ(miyura_step(fx.inst, &f.in, &o.out), MIYURA_ERR_BUFFER_TOO_SMALL); }
    { tu::Frame f = make_frame(fx.m, 1, 1.0f); EXPECT_STEP(fx, f, MIYURA_OK); }
}

TEST(c1_2_skip_short_circuit) {
    Fixture fx;
    for (uint64_t i = 1; i <= 4; ++i) {
        tu::Frame f = make_frame(fx.m, i, 1.0f);
        f.finalize();
        Output o(5, 0);
        CHECK_EQ(miyura_step(fx.inst, &f.in, &o.out), MIYURA_OK);
    }
    std::vector<uint8_t> before = fx.snapshot();
    tu::Frame s = make_frame(fx.m, 999, tfw::ffrom(0x7fc00000u));
    s.in.skip = 1;
    s.finalize();
    Output o(5, 0);
    o.fill(0x11);
    CHECK_EQ(miyura_step(fx.inst, &s.in, &o.out), MIYURA_OK);
    CHECK(o.bytes() == before);
    CHECK(fx.snapshot() == before);
    { tu::Frame f = make_frame(fx.m, 4, 1.0f); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 6, 1.0f); EXPECT_STEP(fx, f, MIYURA_ERR_INVALID_ARGUMENT); }
    { tu::Frame f = make_frame(fx.m, 5, 1.0f); EXPECT_STEP(fx, f, MIYURA_OK); }
}

TEST(c1_3_negative_zero_dt) {
    std::vector<uint8_t> r[2];
    for (int k = 0; k < 2; ++k) {
        Fixture fx;
        for (uint64_t i = 1; i <= 6; ++i) {
            float dt = (i == 4) ? (k ? -0.0f : 0.0f) : 1.0f;
            tu::Frame f = make_frame(fx.m, i, dt);
            f.parents[0] = mat_rot_z(0.1 * static_cast<double>(i), 0.01f * static_cast<float>(i), 0.0f, 0.0f);
            if (i == 4) f.ctl[0].reset_mode = 1;
            f.finalize();
            Output o(5, 0);
            CHECK_EQ(miyura_step(fx.inst, &f.in, &o.out), MIYURA_OK);
            std::vector<uint8_t> b = o.bytes();
            r[k].insert(r[k].end(), b.begin(), b.end());
        }
    }
    CHECK(r[0] == r[1]);
}

TEST(c5_10_fp_env_rejected) {
    Fixture fx;
    std::vector<uint8_t> before = fx.snapshot();
    const unsigned int saved = _mm_getcsr();
    const unsigned int modes[] = {saved | (1u << 15), saved | (1u << 6), (saved & ~(3u << 13)) | (1u << 13),
                                  (saved & ~(3u << 13)) | (2u << 13), (saved & ~(3u << 13)) | (3u << 13)};
    for (unsigned int mode : modes) {
        tu::Frame f = make_frame(fx.m, 1, 1.0f);
        f.finalize();
        Output o(5, 0);
        _mm_setcsr(mode);
        MiyuraStatus st = miyura_step(fx.inst, &f.in, &o.out);
        _mm_setcsr(saved);
        CHECK_EQ(st, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
    }
    CHECK(fx.snapshot() == before);
}

TFW_MAIN()
