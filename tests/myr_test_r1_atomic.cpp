// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

#if defined(_M_X64) || defined(__x86_64__)
#  include <xmmintrin.h>
#  define MYR_TEST_X64 1
#endif

// ---- allocation counter (whole executable, so the static library is counted too) ----
static std::atomic<uint64_t> g_allocs{0};
void* operator new(size_t n) {
    ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new[](size_t n) {
    ++g_allocs;
    if (void* p = std::malloc(n ? n : 1)) return p;
    throw std::bad_alloc();
}
void* operator new(size_t n, const std::nothrow_t&) noexcept {
    ++g_allocs;
    return std::malloc(n ? n : 1);
}
void* operator new[](size_t n, const std::nothrow_t&) noexcept {
    ++g_allocs;
    return std::malloc(n ? n : 1);
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }
void operator delete[](void* p, size_t) noexcept { std::free(p); }

using namespace tu2;

namespace {

struct Inst {
    ModelBuilder mb;
    MiyuraInstance* p = nullptr;
    uint32_t nodes = 0;
    explicit Inst(bool create = true) {
        mb.add_hanging_chain(6, 0.05f);
        mb.finalize();
        nodes = mb.total_chain_nodes();
        if (create) CHECK_EQ(miyura_create(&mb.desc, &p), MIYURA_OK);
    }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
};

std::vector<uint8_t> snapshot(const MiyuraInstance* p) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_snapshot_size(p, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(p, b.data(), n, &w), MIYURA_OK);
    return b;
}

std::vector<uint8_t> stats_bytes(const MiyuraInstance* p) {
    MiyuraFrameStats s;
    std::memset(&s, 0, sizeof s);
    s.struct_size = sizeof s;
    CHECK_EQ(miyura_read_stats(p, MIYURA_BODY_KIND_ALL, -1, &s), MIYURA_OK);
    std::vector<uint8_t> b(sizeof s);
    std::memcpy(b.data(), &s, sizeof s);
    MiyuraFrameStats c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sizeof c;
    CHECK_EQ(miyura_read_stats(p, MIYURA_BODY_KIND_CHAIN, 0, &c), MIYURA_OK);
    b.insert(b.end(), reinterpret_cast<uint8_t*>(&c), reinterpret_cast<uint8_t*>(&c) + sizeof c);
    return b;
}

void step_n(Inst& I, uint32_t from, uint32_t n) {
    FrameBuilder fb(1, 0);
    OutputBuffer ob(I.nodes);
    for (uint32_t k = from; k < from + n; ++k) {
        fb.roots[0] = mat_rot_y(0.05 * k, 0.02f * static_cast<float>(k), 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(I.p, &fb.in, &ob.out), MIYURA_OK);
    }
}

bool all_bytes(const std::vector<float>& v, uint8_t b) {
    const uint8_t* p = reinterpret_cast<const uint8_t*>(v.data());
    for (size_t i = 0; i < v.size() * sizeof(float); ++i)
        if (p[i] != b) return false;
    return true;
}

#ifdef MYR_TEST_X64
// Runs fn with the given MXCSR bits set, then restores the caller's control word.
template <class F>
void with_mxcsr(unsigned int set_bits, unsigned int rc, F fn) {
    const unsigned int saved = _mm_getcsr();
    _mm_setcsr((saved & ~(3u << 13)) | set_bits | (rc << 13));
    fn();
    _mm_setcsr(saved);
}
const unsigned int kFTZ = 1u << 15, kDAZ = 1u << 6;
#endif

}  // namespace

#ifdef MYR_TEST_X64
TEST(a21_20_each_bad_control_word_is_refused_by_create_and_step) {
    Inst I;
    if (!I.p) return;
    step_n(I, 0, 5);
    struct Bad {
        unsigned int bits, rc;
    };
    const Bad bads[] = {{kFTZ, 0}, {kDAZ, 0}, {0, 1}, {0, 2}, {0, 3}, {kFTZ | kDAZ, 0}};
    for (const Bad& b : bads) {
        const std::vector<uint8_t> before = snapshot(I.p), sb = stats_bytes(I.p);
        FrameBuilder fb(1, 0);
        fb.finalize();
        OutputBuffer ob(I.nodes);
        std::memset(ob.chain_mats.data(), 0xAB, ob.chain_mats.size() * sizeof(float));
        MiyuraInstance* q = nullptr;
        MiyuraStatus s_create = MIYURA_OK, s_ex = MIYURA_OK, s_dig = MIYURA_OK, s_step = MIYURA_OK,
                     s_reset = MIYURA_OK, s_warm = MIYURA_OK;
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = 3u;
        ci.model = &I.mb.desc;
        MiyuraDigestSet ds{};
        ds.struct_size = sizeof ds;
        unsigned int csr_in = 0, csr_out = 0;
        with_mxcsr(b.bits, b.rc, [&] {
            csr_in = _mm_getcsr();
            s_create = miyura_create(&I.mb.desc, &q);
            s_ex = miyura_create_ex(&ci, &q, &e);
            s_dig = miyura_compute_digests(&ci, &ds, nullptr);
            s_step = miyura_step(I.p, &fb.in, &ob.out);
            s_reset = miyura_reset(I.p, &fb.in, 2u);
            s_warm = miyura_warmup(I.p, &fb.in, 2u);
            csr_out = _mm_getcsr();
        });
        CHECK_EQ(s_create, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_ex, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(e.stage, MIYURA_STAGE_FP_ENV);
        CHECK_EQ(s_dig, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_step, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_reset, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_warm, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK(q == nullptr);
        CHECK_EQ(csr_out, csr_in);  // the library never changes the caller's control word
        CHECK(all_bytes(ob.chain_mats, 0xAB));
        CHECK(snapshot(I.p) == before);
        CHECK(stats_bytes(I.p) == sb);
    }
    step_n(I, 5, 3);  // still usable
}

TEST(a21_20_check_positions) {
    Inst I;
    if (!I.p) return;
    FrameBuilder fb(1, 0);
    fb.finalize();
    OutputBuffer ob(I.nodes);
    MiyuraFrameInput bad_in = fb.in;
    bad_in.struct_size = 3u;
    MiyuraModelDesc bad_desc = I.mb.desc;
    MiyuraInstance* q = nullptr;
    with_mxcsr(kFTZ, 0, [&] {
        // before: NULL instance, handle family (none here), descriptor size and version
        CHECK_EQ(miyura_step(nullptr, &fb.in, &ob.out), MIYURA_ERR_INVALID_ARG);
        CHECK_EQ(miyura_create(nullptr, &q), MIYURA_ERR_INVALID_ARG);
        bad_desc.struct_size = 4u;
        CHECK_EQ(miyura_create(&bad_desc, &q), MIYURA_ERR_STRUCT_SIZE);
        bad_desc = I.mb.desc;
        bad_desc.abi_minor = 9u;
        CHECK_EQ(miyura_create(&bad_desc, &q), MIYURA_ERR_UNSUPPORTED_VERSION);
        // after: model flags, step-count limits, frame input
        bad_desc = I.mb.desc;
        bad_desc.flags = 1u;
        CHECK_EQ(miyura_create(&bad_desc, &q), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(miyura_warmup(I.p, &fb.in, MIYURA_MAX_WARMUP_STEPS + 1u), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(miyura_reset(I.p, &fb.in, MIYURA_MAX_WARMUP_STEPS + 1u), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(miyura_step(I.p, &bad_in, &ob.out), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(miyura_step(I.p, nullptr, &ob.out), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
    });
}

TEST(a21_20_exempt_calls_ignore_the_control_word) {
    Inst I;
    if (!I.p) return;
    step_n(I, 0, 4);
    const std::vector<uint8_t> snap = snapshot(I.p);
    with_mxcsr(kFTZ | kDAZ, 3, [&] {
        size_t n = 0, w = 0;
        CHECK_EQ(miyura_snapshot_size(I.p, &n), MIYURA_OK);
        std::vector<uint8_t> b(n);
        CHECK_EQ(miyura_snapshot_save(I.p, b.data(), n, &w), MIYURA_OK);
        CHECK_EQ(miyura_snapshot_load(I.p, snap.data(), snap.size()), MIYURA_OK);
        MiyuraFrameStats s{};
        s.struct_size = sizeof s;
        CHECK_EQ(miyura_read_stats(I.p, MIYURA_BODY_KIND_ALL, -1, &s), MIYURA_OK);
        MiyuraVersionInfo v{};
        v.struct_size = sizeof v;
        CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
        MiyuraInstanceIdentity id{};
        id.struct_size = sizeof id;
        CHECK_EQ(miyura_query_identity(I.p, &id), MIYURA_OK);
        MiyuraDigestSet ds{};
        ds.struct_size = sizeof ds;
        CHECK_EQ(miyura_query_digests(I.p, &ds), MIYURA_OK);
    });
    Inst J(false);
    MiyuraInstance* q = nullptr;
    CHECK_EQ(miyura_create(&J.mb.desc, &q), MIYURA_OK);
    with_mxcsr(kFTZ, 0, [&] { CHECK_EQ(miyura_destroy(q), MIYURA_OK); });
}
#endif

// A finite input whose computation overflows: root translations near FLT_MAX with alternating signs. Before every
// call the state and stats are recorded; the call that reports NON_FINITE_COMPUTATION must leave both unchanged and
// write nothing.
TEST(a21_21_22_24_non_finite_computation_rolls_back) {
    Inst I;
    if (!I.p) return;
    step_n(I, 0, 6);
    FrameBuilder fb(1, 0);
    OutputBuffer ob(I.nodes);
    int failures = 0;
    for (int k = 0; k < 6 && failures == 0; ++k) {
        const float x = (k % 2 == 0) ? 3.0e38f : -3.0e38f;
        fb.roots[0] = mat_translate(x, x, 0.0f);
        fb.finalize();
        const std::vector<uint8_t> pre = snapshot(I.p), spre = stats_bytes(I.p);
        std::memset(ob.chain_mats.data(), 0xAB, ob.chain_mats.size() * sizeof(float));
        const MiyuraStatus st = miyura_step(I.p, &fb.in, &ob.out);
        if (st == MIYURA_OK) continue;
        CHECK_EQ(st, MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK(all_bytes(ob.chain_mats, 0xAB));  // no output byte
        CHECK(snapshot(I.p) == pre);            // persistent state as before
        CHECK(stats_bytes(I.p) == spre);        // stats of the last successful call
        ++failures;
    }
    CHECK_EQ(failures, 1);
    // the instance keeps working from its last good state
    step_n(I, 100, 3);
}

// reset and warmup: the chain sits at y = -3e38 and the frame's ground override at offset +3e38, so the first
// ground contact of the warmup pushes the nodes by 6e38 (finite inputs, overflowing computation).
TEST(a21_21_reset_and_warmup_are_checked_too) {
    auto make = [](Inst& I) {
        I.mb.chains[0].flags |= MIYURA_CHAIN_FLAG_GROUND;
        I.mb.finalize();
        CHECK_EQ(miyura_create(&I.mb.desc, &I.p), MIYURA_OK);
    };
    auto far_frame = [](FrameBuilder& fb) {
        fb.roots[0] = mat_translate(0.0f, -3.0e38f, 0.0f);
        fb.has_ground_ovr = true;
        fb.ground_ovr.flags = MIYURA_GROUND_FLAG_ENABLED;
        fb.ground_ovr.offset = 3.0e38f;
        fb.finalize();
    };
    Inst I(false);
    make(I);
    if (!I.p) return;
    step_n(I, 0, 3);
    const std::vector<uint8_t> before = snapshot(I.p), sb = stats_bytes(I.p);
    FrameBuilder fb(1, 0);
    far_frame(fb);
    CHECK_EQ(miyura_reset(I.p, &fb.in, 4u), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(snapshot(I.p) == before);
    CHECK(stats_bytes(I.p) == sb);
    // uninitialised instance: warmup places the pose, then warms up; the failure leaves it uninitialised
    Inst J(false);
    make(J);
    if (!J.p) return;
    const std::vector<uint8_t> jb = snapshot(J.p);
    CHECK_EQ(miyura_warmup(J.p, &fb.in, 4u), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(snapshot(J.p) == jb);
    // and step on a fresh instance (first-frame reset + default warmup inside step)
    OutputBuffer ob(J.nodes);
    std::memset(ob.chain_mats.data(), 0xAB, ob.chain_mats.size() * sizeof(float));
    fb.in.warmup_steps_override = 4u;
    CHECK_EQ(miyura_step(J.p, &fb.in, &ob.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(all_bytes(ob.chain_mats, 0xAB));
    CHECK(snapshot(J.p) == jb);
}

TEST(a21_23_no_heap_allocation_on_the_hot_path) {
    Inst I;
    if (!I.p) return;
    FrameBuilder fb(1, 0);
    OutputBuffer ob(I.nodes);
    fb.finalize();
    const uint64_t a0 = g_allocs.load();
    CHECK_EQ(miyura_reset(I.p, &fb.in, 8u), MIYURA_OK);
    CHECK_EQ(miyura_warmup(I.p, &fb.in, 8u), MIYURA_OK);
    for (uint32_t k = 0; k < 20u; ++k) {
        fb.roots[0] = mat_translate(0.01f * static_cast<float>(k), 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(I.p, &fb.in, &ob.out), MIYURA_OK);
    }
    // a failing call allocates nothing either
    fb.roots[0] = mat_translate(3.0e38f, 3.0e38f, 0.0f);
    fb.finalize();
    (void)miyura_step(I.p, &fb.in, &ob.out);
    fb.roots[0] = mat_translate(-3.0e38f, -3.0e38f, 0.0f);
    fb.finalize();
    (void)miyura_step(I.p, &fb.in, &ob.out);
    CHECK_EQ(g_allocs.load() - a0, 0u);
}

TEST(a21_06_fp_env_guard_feature_bit) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    CHECK(v.feature_flags & MIYURA_FEATURE_FP_ENV_GUARD);
}

TFW_MAIN()
