// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "miyura/miyura_v1.h"
#include "test_util.h"
#include "tfw.h"
#include "v1_fixture.h"

#if defined(_M_X64) || defined(__x86_64__)
#  include <xmmintrin.h>
#  define MYR_TEST_X64 1
#endif

using namespace tu2;

namespace {

constexpr uint32_t kNodes = 6u;

struct Scene {
    ModelBuilder mb;
    Scene() {
        mb.add_hanging_chain(kNodes, 0.05f);
        mb.finalize();
    }
};

MiyuraInstance* make(const MiyuraModelDesc* d, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = run_mode;
    ci.model = d;
    MiyuraInstance* p = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &p, nullptr), MIYURA_OK);
    return p;
}

void run(MiyuraInstance* p, uint32_t from, uint32_t n) {
    FrameBuilder fb(1, 0);
    OutputBuffer ob(kNodes);
    for (uint32_t k = from; k < from + n; ++k) {
        fb.roots[0] = mat_rot_y(0.07 * k, 0.03f * static_cast<float>(k), 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(p, &fb.in, &ob.out), MIYURA_OK);
    }
}

MiyuraStateCompare cmp(const MiyuraInstance* a, const MiyuraInstance* b) {
    MiyuraStateCompare r;
    std::memset(&r, 0xCD, sizeof r);
    r.struct_size = sizeof r;
    CHECK_EQ(miyura_compare_state(a, b, &r), MIYURA_OK);
    return r;
}

void chk(bool ok, int line, const char* what) {
    ++tfw::checks();
    if (!ok) tfw::report_fail(__FILE__, line, what);
}
void expect_reason(const MiyuraStateCompare& r, uint32_t reason, int line) {
    chk(r.reason == reason, line, ("reason " + std::to_string(r.reason)).c_str());
    chk(r.equal == (reason == MIYURA_COMPARE_SAME ? 1u : 0u), line, "equal");
    if (reason != MIYURA_COMPARE_BASE_STATE && reason != MIYURA_COMPARE_EXTENSION_STATE) {
        chk(r.region == 0u && r.element_index == 0u && r.byte_offset == 0u, line, "zero location");
    }
    chk(r.reserved0 == 0u, line, "reserved0");
}
#define EXPECT_REASON(r, reason) expect_reason(r, reason, __LINE__)

// layout computed from the table alone, for a chain-only model with N nodes, R root slots, no colliders.
struct Sn20 {
    size_t off[18] = {};
    size_t esz[18] = {};
};
size_t up(size_t x, size_t a) { return (x + a - 1u) / a * a; }
Sn20 sn20_chain_only(size_t N, size_t R) {
    Sn20 L;
    const size_t V = 12u, X = 64u;
    const size_t eb[14] = {0, 24, V, V, V, V, X, 1, X, 1, V, V, X, 1};
    const size_t al[14] = {0, 8, 16, 16, 16, 16, 16, 4, 16, 4, 16, 16, 16, 4};
    const size_t cnt[14] = {0, 1, N, N, N, N, N, N, R, R, 0, 0, 0, 0};
    size_t cur = 0;
    for (int i = 1; i <= 13; ++i) {
        cur = up(cur, al[i]);
        L.off[i] = cur;
        L.esz[i] = eb[i];
        cur += eb[i] * cnt[i];
    }
    return L;
}

// Load into p a copy of p's own v2 snapshot with one base-state byte changed (rehashed, so the load accepts it).
void poke_base_byte(MiyuraInstance* p, size_t base_off, uint8_t xor_mask) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_snapshot_size(p, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(p, b.data(), n, &w), MIYURA_OK);
    b[64u + base_off] ^= xor_mask;
    miyura::sha256(b.data(), n - 32u, b.data() + n - 32u);
    CHECK_EQ(miyura_snapshot_load(p, b.data(), n), MIYURA_OK);
}

}  // namespace

TEST(a21_35_same_instance_and_identical_runs) {
    Scene s;
    MiyuraInstance* a = make(&s.mb.desc);
    MiyuraInstance* b = make(&s.mb.desc);
    if (!a || !b) return;
    EXPECT_REASON(cmp(a, a), MIYURA_COMPARE_SAME);
    EXPECT_REASON(cmp(a, b), MIYURA_COMPARE_SAME);
    run(a, 0, 20);
    run(b, 0, 20);
    EXPECT_REASON(cmp(a, b), MIYURA_COMPARE_SAME);
    EXPECT_REASON(cmp(b, a), MIYURA_COMPARE_SAME);
    run(a, 20, 1);
    const MiyuraStateCompare r = cmp(a, b);
    EXPECT_REASON(r, MIYURA_COMPARE_BASE_STATE);
    CHECK_EQ(r.region, 1u);  // the header (completed substeps) is the first field that differs
    CHECK_EQ(r.element_index, 0u);
    CHECK_EQ(r.byte_offset, 0u);
    miyura_destroy(a);
    miyura_destroy(b);
}

TEST(a21_35_base_state_location_per_field) {
    Scene s;
    MiyuraInstance* a = make(&s.mb.desc);
    MiyuraInstance* b = make(&s.mb.desc);
    if (!a || !b) return;
    run(a, 0, 12);
    run(b, 0, 12);
    const Sn20 L = sn20_chain_only(kNodes, 1u);
    struct Case {
        uint32_t region, element;
        size_t byte_in_elem;
    };
    // vectors (2..5), matrices (6, 8), i8 / u8 (7, 9), header bytes (1)
    const Case cases[] = {{2, 0, 0}, {2, 5, 11}, {3, 3, 4}, {4, 2, 8}, {5, 4, 1}, {6, 1, 37},
                          {6, 5, 63}, {7, 3, 0}, {8, 0, 12}, {9, 0, 0}, {1, 0, 9}, {1, 0, 23}};
    for (const Case& c : cases) {
        size_t n = 0, w = 0;
        CHECK_EQ(miyura_snapshot_size(a, &n), MIYURA_OK);
        std::vector<uint8_t> snap(n);
        CHECK_EQ(miyura_snapshot_save(a, snap.data(), n, &w), MIYURA_OK);
        CHECK_EQ(miyura_snapshot_load(b, snap.data(), n), MIYURA_OK);
        EXPECT_REASON(cmp(a, b), MIYURA_COMPARE_SAME);
        const size_t off = L.off[c.region] + c.element * L.esz[c.region] + c.byte_in_elem;
        // header byte 23 is the reserved word and 16..19 the initialized flag: the load would refuse those; use the
        // load-accepted bytes only (counter bytes 0..7, accumulator 8..11, dropped 12..15)
        const bool header_ok = c.region != 1u || c.byte_in_elem < 16u;
        if (!header_ok) continue;
        // flip a low mantissa bit (floats stay finite); for i8 / u8 flags flip bit 0 (the v2 load does not check them)
        poke_base_byte(b, off, 0x01u);
        const MiyuraStateCompare r = cmp(a, b);
        EXPECT_REASON(r, MIYURA_COMPARE_BASE_STATE);
        CHECK_EQ(r.region, c.region);
        CHECK_EQ(r.element_index, c.element);
        CHECK_EQ(r.byte_offset, static_cast<uint64_t>(off));
    }
    miyura_destroy(a);
    miyura_destroy(b);
}

TEST(a21_35_order_identity_topology_config) {
    Scene s;
    MiyuraInstance* ref = make(&s.mb.desc);
    MiyuraInstance* fast = make(&s.mb.desc, MIYURA_RUN_MODE_FAST);
    Scene t;  // another topology
    t.mb.add_hanging_chain(3, 0.05f);
    t.mb.finalize();
    MiyuraInstance* topo = make(&t.mb.desc);
    Scene c;  // same topology, another C-class field
    c.mb.chains[0].collision_layer_mask = 1u;
    c.mb.finalize();
    MiyuraInstance* conf = make(&c.mb.desc);
    if (!ref || !fast || !topo || !conf) return;
    run(ref, 0, 5);
    run(fast, 0, 9);
    EXPECT_REASON(cmp(ref, fast), MIYURA_COMPARE_IDENTITY);  // identity first, even with other state
    EXPECT_REASON(cmp(fast, topo), MIYURA_COMPARE_IDENTITY);
    EXPECT_REASON(cmp(ref, topo), MIYURA_COMPARE_TOPOLOGY);
    EXPECT_REASON(cmp(topo, ref), MIYURA_COMPARE_TOPOLOGY);
    EXPECT_REASON(cmp(ref, conf), MIYURA_COMPARE_CONFIG);  // config before base state (states differ too)
    miyura_destroy(ref);
    miyura_destroy(fast);
    miyura_destroy(topo);
    miyura_destroy(conf);
}

TEST(a21_35_hot_parameters_do_not_count) {
    Scene s;
    Scene p;
    p.mb.chains[0].stiffness_rate *= 0.5f;  // P class
    p.mb.desc.gravity_mps2[1] = -9.0f;       // P class
    p.mb.finalize();
    MiyuraInstance* a = make(&s.mb.desc);
    MiyuraInstance* b = make(&p.mb.desc);
    if (!a || !b) return;
    EXPECT_REASON(cmp(a, b), MIYURA_COMPARE_SAME);
    run(a, 0, 10);
    run(b, 0, 10);
    // parameters differ, so the states differ: reported as base state, not config
    EXPECT_REASON(cmp(a, b), MIYURA_COMPARE_BASE_STATE);
    miyura_destroy(a);
    miyura_destroy(b);
}

TEST(a21_35_arguments_and_family) {
    Scene s;
    MiyuraInstance* a = make(&s.mb.desc);
    if (!a) return;
    MiyuraStateCompare r;
    std::memset(&r, 0xCD, sizeof r);
    r.struct_size = sizeof r;
    MiyuraStateCompare r0 = r;
    CHECK_EQ(miyura_compare_state(nullptr, a, &r), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_compare_state(a, nullptr, &r), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_compare_state(a, a, nullptr), MIYURA_ERR_INVALID_ARG);
    r.struct_size = 24u;
    CHECK_EQ(miyura_compare_state(a, a, &r), MIYURA_ERR_STRUCT_SIZE);
    r.struct_size = sizeof r;
    CHECK(std::memcmp(&r, &r0, sizeof r) == 0);  // nothing written on failure

    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_2;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.legacy_config = v1_fixture_config(2u, MIYURA_RUN_MODE_REFERENCE);
    ci.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
    MiyuraInstance* f = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &f, nullptr), MIYURA_OK);
    if (f) {
        CHECK_EQ(miyura_compare_state(a, f, &r), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        CHECK_EQ(miyura_compare_state(f, a, &r), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        CHECK_EQ(miyura_compare_state(f, f, &r), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        r.struct_size = 1u;  // family before size
        CHECK_EQ(miyura_compare_state(f, a, &r), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        miyura_destroy(f);
    }
    miyura_destroy(a);
}

#ifdef MYR_TEST_X64
TEST(a21_35_no_fp_env_check) {
    Scene s;
    MiyuraInstance* a = make(&s.mb.desc);
    MiyuraInstance* b = make(&s.mb.desc);
    if (!a || !b) return;
    run(a, 0, 3);
    const unsigned int saved = _mm_getcsr();
    _mm_setcsr(saved | (1u << 15) | (1u << 6) | (3u << 13));
    MiyuraStateCompare r{};
    r.struct_size = sizeof r;
    const MiyuraStatus st = miyura_compare_state(a, b, &r);
    const unsigned int after = _mm_getcsr();
    _mm_setcsr(saved);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(r.reason, MIYURA_COMPARE_BASE_STATE);
    CHECK_EQ(after, saved | (1u << 15) | (1u << 6) | (3u << 13));
    miyura_destroy(a);
    miyura_destroy(b);
}
#endif

TEST(a21_06_state_compare_feature_bit) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    CHECK(v.feature_flags & MIYURA_FEATURE_STATE_COMPARE);
    CHECK(v.feature_flags & MIYURA_FEATURE_SNAPSHOT_V3);
}

TFW_MAIN()
