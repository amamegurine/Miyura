// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

#if defined(_M_X64) || defined(__x86_64__)
#  include <xmmintrin.h>
#  define MYR_TEST_X64 1
#endif

namespace {

// 2.0 values frozen, 2.1 values from 18
static_assert(MIYURA_RIG_OK == 0 && MIYURA_RIG_ERR_NULL_POINTER == 1 && MIYURA_RIG_ERR_INVALID_STRUCT_SIZE == 2 &&
                  MIYURA_RIG_ERR_INVALID_ARGUMENT == 3 && MIYURA_RIG_ERR_JSON_SYNTAX == 4 && MIYURA_RIG_ERR_SCHEMA == 5 &&
                  MIYURA_RIG_ERR_UNSUPPORTED_VERSION == 6 && MIYURA_RIG_ERR_BUFFER_TOO_SMALL == 8 &&
                  MIYURA_RIG_ERR_NOT_FOUND == 9 && MIYURA_RIG_ERR_LIMIT_EXCEEDED == 10 &&
                  MIYURA_RIG_ERR_OUT_OF_MEMORY == 11 && MIYURA_RIG_ERR_INTERNAL == 12 &&
                  MIYURA_RIG_ERR_WRONG_STATE == 13 && MIYURA_RIG_ERR_CORE_REJECTED == 14 &&
                  MIYURA_RIG_ERR_NO_CHAINS == 17,
              "rig 2.0 statuses");
static_assert(MIYURA_RIG_ERR_UNSUPPORTED_PROFILE == 18 && MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION == 19 &&
                  MIYURA_RIG_ERR_INCOMPATIBLE_FP_ENV == 20 && MIYURA_RIG_ERR_NON_FINITE_COMPUTATION == 21 &&
                  MIYURA_RIG_ERR_SNAPSHOT_MISMATCH == 22,
              "rig 2.1 statuses");
static_assert(MIYURA_RIG_CODE_CORE_RUNTIME_ERROR == 505u && MIYURA_RIG_CODE_PROFILE_SELECTION == 506u &&
                  MIYURA_RIG_CODE_EXTENSION_SELECTION == 507u && MIYURA_RIG_CODE_FP_ENV == 508u &&
                  MIYURA_RIG_CODE_NON_FINITE_COMPUTATION == 509u && MIYURA_RIG_CODE_SNAPSHOT_MISMATCH == 510u,
              "rig 2.1 detail codes");

MiyuraRigSessionIdentity ident(uint32_t profile, uint32_t mode) {
    MiyuraRigSessionIdentity id{};
    id.struct_size = sizeof id;
    id.profile_version = profile;
    id.run_mode = mode;
    return id;
}

struct Sess {
    MiyuraRigSession* s = nullptr;
    ~Sess() {
        if (s) miyura_rig_session_destroy(s);
    }
};

std::vector<uint8_t> snap(const MiyuraRigSession* s) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(s, &n), MIYURA_RIG_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_rig_session_snapshot_save(s, b.data(), n, &w), MIYURA_RIG_OK);
    return b;
}

// Steps a session through a short walk, collecting every output.
struct Walker {
    hs::Harness& h;
    std::vector<float> in, q, p;
    explicit Walker(hs::Harness& hh) : h(hh) {
        in = h.human.rig.pose();
        const uint32_t n = h.output_count();
        q.assign(static_cast<size_t>(n) * 4u, 0.0f);
        p.assign(static_cast<size_t>(n) * 3u, 0.0f);
    }
    MiyuraRigStatus step(MiyuraRigSession* s, int f, std::vector<float>* rec = nullptr) {
        in = h.human.rig.pose();
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += 0.02f * static_cast<float>(f);
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        const MiyuraRigStatus st = miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), p.data(), &h.err);
        if (rec) {
            rec->insert(rec->end(), q.begin(), q.end());
            rec->insert(rec->end(), p.begin(), p.end());
        }
        return st;
    }
};

}  // namespace

TEST(r21_02_version) {
    MiyuraRigVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_rig_query_version(&v), MIYURA_RIG_OK);
    CHECK_EQ(v.abi_major, 2u);
    CHECK_EQ(v.abi_minor, 1u);
    MiyuraVersionInfo cv{};
    cv.struct_size = sizeof cv;
    CHECK_EQ(miyura_query_version(&cv), MIYURA_OK);
    CHECK_EQ(v.core_abi_major, cv.abi_major);
    CHECK_EQ(v.core_abi_minor, cv.abi_minor);
    CHECK_EQ(v.core_abi_minor, 1u);
}

TEST(a21_17_public_core_build_reports_public_build) {
    // test_rig_* link the public miyura_static (no test fixtures), unlike the core tests.
    MiyuraCapabilities c{};
    c.struct_size = sizeof c;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_OK);
    CHECK_EQ(c.flags & MIYURA_CAPS_FLAG_PUBLIC_BUILD, MIYURA_CAPS_FLAG_PUBLIC_BUILD);
    // the public build lists the built-in extensions and no fixture
    for (uint32_t i = 0; c.extensions && i < c.extension_count; ++i) CHECK(c.extensions[i].id < 0x80000000u);
}

TEST(r21_03_create_ex_arguments) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    MiyuraRigSessionIdentity id = ident(3u, MIYURA_RUN_MODE_REFERENCE);
    MiyuraRigSession* s = reinterpret_cast<MiyuraRigSession*>(&h);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &id, nullptr, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    CHECK_EQ(miyura_rig_session_create_ex(nullptr, nullptr, &id, &s, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(s == nullptr);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, nullptr, &s, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigSessionIdentity bad = id;
    bad.struct_size = 24u;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    for (uint32_t prof : {0u, 1u, 2u, 4u}) {
        bad = ident(prof, MIYURA_RUN_MODE_REFERENCE);
        CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_UNSUPPORTED_PROFILE);
        CHECK_EQ(h.err.code, MIYURA_RIG_CODE_PROFILE_SELECTION);
        CHECK(s == nullptr);
    }
    bad = id;
    bad.reserved0 = 1u;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = id;
    bad.extension_count = 1u;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(h.err.code, MIYURA_RIG_CODE_EXTENSION_SELECTION);
    CHECK_EQ(h.err.core_status, 0);
    // the other mismatch, count 0 with a pointer: the same rig-side refusal
    MiyuraExtensionSelect stray{1001u, 1u};
    bad = id;
    bad.extensions = &stray;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(h.err.code, MIYURA_RIG_CODE_EXTENSION_SELECTION);
    CHECK_EQ(h.err.core_status, 0);
    CHECK(s == nullptr);
    bad = id;
    bad.extension_count = 1u;
    // core refusals: unknown extension (has none) -> 19 / 507 with the core status
    MiyuraExtensionSelect ext{1001u, 1u};
    bad.extensions = &ext;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err), MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(h.err.code, MIYURA_RIG_CODE_EXTENSION_SELECTION);
    CHECK_EQ(h.err.core_status, static_cast<int32_t>(MIYURA_ERR_UNSUPPORTED_EXTENSION));
    CHECK(s == nullptr);
    // unknown run mode: whatever the core says, mapped to a rig status, core status recorded
    bad = ident(3u, 7u);
    const MiyuraRigStatus st = miyura_rig_session_create_ex(h.ctx, nullptr, &bad, &s, &h.err);
    CHECK(st != MIYURA_RIG_OK);
    CHECK(h.err.core_status != 0);
    if (h.err.core_status == static_cast<int32_t>(MIYURA_ERR_UNSUPPORTED_PROFILE)) {
        CHECK_EQ(st, MIYURA_RIG_ERR_UNSUPPORTED_PROFILE);
        CHECK_EQ(h.err.code, MIYURA_RIG_CODE_PROFILE_SELECTION);
    }
    CHECK(s == nullptr);
    // a bad error block
    MiyuraRigError e{};
    e.struct_size = 8u;
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &id, &s, &e), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

TEST(r21_03_create_equals_create_ex_reference) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    Sess a, b, f;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &a.s, &h.err), MIYURA_RIG_OK);
    MiyuraRigSessionIdentity ref = ident(3u, MIYURA_RUN_MODE_REFERENCE), fast = ident(3u, MIYURA_RUN_MODE_FAST);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &ref, &b.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &fast, &f.s, &h.err), MIYURA_RIG_OK);
    if (!a.s || !b.s || !f.s) return;
    h.sess = a.s;
    Walker w(h);
    std::vector<float> ra, rb, rf;
    for (int i = 0; i < 40; ++i) {
        CHECK_EQ(w.step(a.s, i, &ra), MIYURA_RIG_OK);
        CHECK_EQ(w.step(b.s, i, &rb), MIYURA_RIG_OK);
        CHECK_EQ(w.step(f.s, i, &rf), MIYURA_RIG_OK);
    }
    h.sess = nullptr;
    CHECK(ra == rb);
    CHECK(ra == rf);  // FAST takes the same strict path
    const std::vector<uint8_t> sa = snap(a.s), sb = snap(b.s), sf = snap(f.s);
    CHECK(sa == sb);
    CHECK_EQ(sa[8], 2u);  // v2
    CHECK_EQ(sf[8], 3u);  // v3 (format by identity)
    // identity and digests pass through
    MiyuraInstanceIdentity ia{}, iF{};
    ia.struct_size = iF.struct_size = sizeof ia;
    CHECK_EQ(miyura_rig_session_query_identity(a.s, &ia), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_query_identity(f.s, &iF), MIYURA_RIG_OK);
    CHECK_EQ(ia.profile_version, 3u);
    CHECK_EQ(ia.run_mode, MIYURA_RUN_MODE_REFERENCE);
    CHECK(ia.flags & MIYURA_IDENTITY_FLAG_V2_COMPATIBLE);
    CHECK_EQ(iF.run_mode, MIYURA_RUN_MODE_FAST);
    CHECK(!(iF.flags & MIYURA_IDENTITY_FLAG_V2_COMPATIBLE));
    MiyuraDigestSet da{}, dF{};
    da.struct_size = dF.struct_size = sizeof da;
    CHECK_EQ(miyura_rig_session_query_digests(a.s, &da), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_query_digests(f.s, &dF), MIYURA_RIG_OK);
    CHECK(std::memcmp(da.topology, dF.topology, 32) == 0);
    CHECK(std::memcmp(da.config, dF.config, 32) != 0);
    CHECK(std::memcmp(sa.data() + 24, da.model_v2, 32) == 0);
    // the pass-through gives exactly the core's answer
    MiyuraInstanceIdentity ic{};
    ic.struct_size = sizeof ic;
    CHECK_EQ(miyura_query_identity(a.s->inst, &ic), MIYURA_OK);
    CHECK(std::memcmp(&ic, &ia, sizeof ic) == 0);
    MiyuraDigestSet dc{};
    dc.struct_size = sizeof dc;
    CHECK_EQ(miyura_query_digests(f.s->inst, &dc), MIYURA_OK);
    CHECK(std::memcmp(&dc, &dF, sizeof dc) == 0);
    // argument checks
    CHECK_EQ(miyura_rig_session_query_identity(nullptr, &ia), MIYURA_RIG_ERR_NULL_POINTER);
    CHECK_EQ(miyura_rig_session_query_digests(a.s, nullptr), MIYURA_RIG_ERR_NULL_POINTER);
    ia.struct_size = 4u;
    CHECK_EQ(miyura_rig_session_query_identity(a.s, &ia), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    da.struct_size = 4u;
    CHECK_EQ(miyura_rig_session_query_digests(a.s, &da), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

TEST(r21_04_snapshots_are_the_core_bytes) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    Sess a, f, f2;
    MiyuraRigSessionIdentity fast = ident(3u, MIYURA_RUN_MODE_FAST);
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &a.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &fast, &f.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_create_ex(h.ctx, nullptr, &fast, &f2.s, &h.err), MIYURA_RIG_OK);
    if (!a.s || !f.s || !f2.s) return;
    h.sess = a.s;
    Walker w(h);
    for (int i = 0; i < 20; ++i) {
        w.step(a.s, i);
        w.step(f.s, i);
    }
    h.sess = nullptr;
    for (MiyuraRigSession* s : {a.s, f.s}) {
        size_t n = 0, wr = 0;
        CHECK_EQ(miyura_snapshot_size(s->inst, &n), MIYURA_OK);
        std::vector<uint8_t> core(n);
        CHECK_EQ(miyura_snapshot_save(s->inst, core.data(), n, &wr), MIYURA_OK);
        CHECK(snap(s) == core);
    }
    const std::vector<uint8_t> v2 = snap(a.s), v3 = snap(f.s);
    // v3 resumes in another FAST session
    CHECK_EQ(miyura_rig_session_snapshot_load(f2.s, v3.data(), v3.size()), MIYURA_RIG_OK);
    CHECK(snap(f2.s) == v3);
    // cross-identity refusals leave the state untouched
    const std::vector<uint8_t> before = snap(f2.s);
    CHECK_EQ(miyura_rig_session_snapshot_load(f2.s, v2.data(), v2.size()), MIYURA_RIG_ERR_SNAPSHOT_MISMATCH);
    CHECK(snap(f2.s) == before);
    CHECK_EQ(miyura_rig_session_snapshot_load(a.s, v3.data(), v3.size()), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    std::vector<uint8_t> broken = v3;
    broken[300] ^= 1u;
    CHECK_EQ(miyura_rig_session_snapshot_load(f2.s, broken.data(), broken.size()), MIYURA_RIG_ERR_CORE_REJECTED);
}

TEST(r21_06_step_online_is_atomic) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    CHECK(h.make_session());
    if (!h.sess) return;
    Walker w(h);
    for (int i = 0; i < 10; ++i) CHECK_EQ(w.step(h.sess, i), MIYURA_RIG_OK);
    const std::vector<uint8_t> s0 = snap(h.sess);
#ifdef MYR_TEST_X64
    {
        std::fill(w.q.begin(), w.q.end(), 7.0f);
        const unsigned int saved = _mm_getcsr();
        _mm_setcsr(saved | (1u << 15));
        const MiyuraRigStatus st = w.step(h.sess, 10);
        _mm_setcsr(saved);
        CHECK_EQ(st, MIYURA_RIG_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(h.err.code, MIYURA_RIG_CODE_FP_ENV);
        CHECK_EQ(h.err.core_status, static_cast<int32_t>(MIYURA_ERR_INCOMPATIBLE_FP_ENV));
        for (float x : w.q) CHECK_EQ(x, 7.0f);
        CHECK(snap(h.sess) == s0);
    }
#endif
    // a finite pose whose simulation overflows: the whole skeleton far out, alternating sides
    int failed = 0;
    for (int k = 0; k < 6 && failed == 0; ++k) {
        std::vector<float> in = h.human.rig.pose();
        const float x = (k % 2 == 0) ? 3.0e38f : -3.0e38f;
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] = x;
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.frame_index = 100u + static_cast<uint64_t>(k);
        std::fill(w.q.begin(), w.q.end(), 7.0f);
        const std::vector<uint8_t> pre = snap(h.sess);
        const MiyuraRigStatus st =
            miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, w.q.data(), w.p.data(), &h.err);
        if (st == MIYURA_RIG_OK) continue;
        ++failed;
        CHECK_EQ(h.err.core_status, static_cast<int32_t>(MIYURA_ERR_NON_FINITE_COMPUTATION));
        CHECK_EQ(st, MIYURA_RIG_ERR_NON_FINITE_COMPUTATION);
        CHECK_EQ(h.err.code, MIYURA_RIG_CODE_NON_FINITE_COMPUTATION);
        bool untouched = true;
        for (float v : w.q) untouched = untouched && v == 7.0f;
        CHECK(untouched);
        CHECK(snap(h.sess) == pre);
    }
    CHECK_EQ(failed, 1);
}

TFW_MAIN()
