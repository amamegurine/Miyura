// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstdint>
#include <cstring>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
namespace xt = miyura::xtest;

namespace {

struct Scene {
    ModelBuilder mb;
    Scene() {
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(3, 0.05f, 0);
        mb.desc.warmup_steps_default = 2u;
        mb.finalize();
    }
};

struct Params {
    std::vector<std::vector<uint32_t>> blocks;
    std::vector<MiyuraExtensionParams> items;
    MiyuraExtensionParamSet set{};
    void add(uint32_t id, std::vector<uint32_t> w) {
        blocks.push_back(std::move(w));
        MiyuraExtensionParams p{};
        p.struct_size = sizeof p;
        p.id = id;
        items.push_back(p);
    }
    const MiyuraExtensionParamSet* get() {
        for (size_t i = 0; i < items.size(); ++i) {
            items[i].params_bytes = static_cast<uint32_t>(blocks[i].size() * 4u);
            items[i].params = blocks[i].data();
        }
        set.struct_size = sizeof set;
        set.count = static_cast<uint32_t>(items.size());
        set.items = items.data();
        return &set;
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, std::vector<uint32_t> ids, const MiyuraExtensionParamSet* ps = nullptr) {
    std::vector<MiyuraExtensionSelect> sel;
    for (uint32_t id : ids) sel.push_back({id, 1u});
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.model = &d;
    ci.extension_count = static_cast<uint32_t>(sel.size());
    ci.extensions = sel.data();
    ci.ext_params = ps;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
    return inst;
}

std::vector<uint8_t> snap(const MiyuraInstance* inst) {
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(inst, b.data(), n, &w), MIYURA_OK);
    CHECK_EQ(w, n);
    return b;
}
uint32_t u32(const std::vector<uint8_t>& b, size_t off) {
    uint32_t v;
    std::memcpy(&v, b.data() + off, 4u);
    return v;
}
uint64_t u64(const std::vector<uint8_t>& b, size_t off) {
    uint64_t v;
    std::memcpy(&v, b.data() + off, 8u);
    return v;
}
void reseal(std::vector<uint8_t>& b) { miyura::sha256(b.data(), b.size() - 32u, b.data() + b.size() - 32u); }

void pose(FrameBuilder& fb, uint32_t k) {
    fb.roots[0] = mat_rot_y(0.05 * static_cast<double>(k), 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.finalize();
}

// HIST state: {fc_count, 0, probe, 0}
uint32_t fc_count(const MiyuraInstance* inst) { return inst->ext.hist.empty() ? 0xFFFFFFFFu : inst->ext.hist[0]; }

bool scratch_clean(const MiyuraInstance* inst) {
    for (uint32_t w : inst->ext.scratch)
        if (w != 0u) return false;
    return true;
}

}  // namespace

// the v3 extension area holds one entry per selected extension; HIST carries its 16 state bytes, SCR none.
TEST(r2_v3_snapshot_holds_the_h_state) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kHist, xt::kScr});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 3u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    const std::vector<uint8_t> s = snap(inst);
    const size_t base = static_cast<size_t>(u64(s, 48u));
    CHECK_EQ(u32(s, 8u), 3u);
    CHECK_EQ(u32(s, 56u), 2u);
    CHECK_EQ(u32(s, 60u), 24u + 16u + 24u);
    CHECK_EQ(s.size(), 192u + base + 64u + 32u);
    const size_t x = 192u + base;
    CHECK_EQ(u32(s, x + 0u), xt::kHist);
    CHECK_EQ(u32(s, x + 8u), static_cast<uint32_t>(MIYURA_EXT_STATE_HISTORY));
    CHECK_EQ(u64(s, x + 16u), 16u);
    CHECK_EQ(u32(s, x + 24u), 3u);  // three regular frames reached FC
    CHECK_EQ(u32(s, x + 40u), xt::kScr);
    CHECK_EQ(u32(s, x + 48u), static_cast<uint32_t>(MIYURA_EXT_STATE_SCRATCH));
    CHECK_EQ(u64(s, x + 56u), 0u);
    miyura_destroy(inst);
}

// save at frame k, load into a new instance, run on: every later frame, the snapshot (H included) and
// compare_state agree with the run that never stopped.
TEST(r2_hist_resume_is_bit_identical) {
    Scene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kHist, xt::kScr});
    MiyuraInstance* b = make(sc.mb.desc, {xt::kHist, xt::kScr});
    FrameBuilder fb(1u, 0u);
    OutputBuffer oa(8u), ob(8u);
    std::vector<uint8_t> mid;
    for (uint32_t k = 1u; k <= 40u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        if (k == 20u) {
            mid = snap(a);
            CHECK_EQ(miyura_snapshot_load(b, mid.data(), mid.size()), MIYURA_OK);
        } else if (k > 20u) {
            CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
            CHECK(std::memcmp(oa.chain_mats.data(), ob.chain_mats.data(), oa.chain_mats.size() * 4u) == 0);
        }
    }
    CHECK(snap(a) == snap(b));
    CHECK_EQ(fc_count(b), 40u);
    MiyuraStateCompare cmp{};
    cmp.struct_size = sizeof cmp;
    CHECK_EQ(miyura_compare_state(a, b, &cmp), MIYURA_OK);
    CHECK_EQ(cmp.reason, static_cast<uint32_t>(MIYURA_COMPARE_SAME));
    // the H state is compared after the base state: region = id, element = selection index, offset in the state
    b->ext.hist[2] ^= 1u;
    CHECK_EQ(miyura_compare_state(a, b, &cmp), MIYURA_OK);
    CHECK_EQ(cmp.equal, 0u);
    CHECK_EQ(cmp.reason, static_cast<uint32_t>(MIYURA_COMPARE_EXTENSION_STATE));
    CHECK_EQ(cmp.region, xt::kHist);
    CHECK_EQ(cmp.element_index, 0u);
    CHECK_EQ(cmp.byte_offset, 8u);
    // a load replaces the H state as a whole
    CHECK_EQ(miyura_snapshot_load(b, mid.data(), mid.size()), MIYURA_OK);
    CHECK_EQ(fc_count(b), 20u);
    miyura_destroy(b);
    miyura_destroy(a);
}

// (c) and step 12: an entry whose class or size differs from the selection's, or whose H content fails the
// extension's check, is refused and changes nothing.
TEST(r2_v3_load_checks_the_extension_entries) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kHist});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    const std::vector<uint8_t> good = snap(inst);
    const size_t x = 192u + static_cast<size_t>(u64(good, 48u));
    auto expect = [&](std::vector<uint8_t> s, MiyuraStatus st, uint32_t off, int line) {
        reseal(s);
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        const MiyuraStatus got = miyura_snapshot_load_ex(inst, s.data(), s.size(), nullptr, &e);
        if (got != st || e.field_offset != off || e.object_index != 0)
            tfw::report_fail(__FILE__, line, "load status " + std::to_string(got) + " off " + std::to_string(e.field_offset));
        ++tfw::checks();
        CHECK(snap(inst) == good);
    };
    std::vector<uint8_t> s = good;
    s[x + 8u] = MIYURA_EXT_STATE_SCRATCH;  // id and version match: a contradicting state class is corrupt
    expect(s, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(x + 8u), __LINE__);
    s = good;
    s[x + 28u] = 1u;  // reserved word of the HIST state
    expect(s, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(x + 28u), __LINE__);
    s = good;
    const uint32_t nan = 0x7FC00000u;
    std::memcpy(s.data() + x + 32u, &nan, 4u);  // probe
    expect(s, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(x + 32u), __LINE__);
    miyura_destroy(inst);
}

// with H: HIST writes NaN into its probe at the 5th FC; that step fails with
// NON_FINITE_COMPUTATION, and the base state, the stats and the H state are as before the call.
TEST(r2_rollback_keeps_the_h_state) {
    Scene sc;
    Params ps;
    ps.add(xt::kHist, {16u, 5u, tfw::fbits(1.0f), 0u});
    ps.add(xt::kScr, {4u});
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kHist, xt::kScr}, ps.get());
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 4u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    const std::vector<uint8_t> before = snap(inst);
    const std::vector<float> out_before = ob.chain_mats;
    MiyuraFrameStats st0{};
    st0.struct_size = sizeof st0;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st0), MIYURA_OK);
    pose(fb, 5u);
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(snap(inst) == before);
    CHECK_EQ(fc_count(inst), 4u);
    CHECK(scratch_clean(inst));
    CHECK(std::memcmp(out_before.data(), ob.chain_mats.data(), out_before.size() * 4u) == 0);
    MiyuraFrameStats st1{};
    st1.struct_size = sizeof st1;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st1), MIYURA_OK);
    CHECK(std::memcmp(&st0, &st1, sizeof st0) == 0);
    // the same call fails the same way again
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(snap(inst) == before);
    miyura_destroy(inst);
}

// H back to its initial content on every pose reset (RESET_STATE, reset, warmup of an uninitialized instance).
TEST(r2_pose_reset_resets_the_h_state) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kHist});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 3u; ++k) CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    CHECK_EQ(fc_count(inst), 3u);
    fb.in.flags = MIYURA_FRAME_FLAG_RESET_STATE;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    CHECK_EQ(fc_count(inst), 0u);
    fb.in.flags = 0u;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    CHECK_EQ(fc_count(inst), 1u);
    CHECK_EQ(miyura_warmup(inst, &fb.in, 2u), MIYURA_OK);  // initialized: no pose reset
    CHECK_EQ(fc_count(inst), 1u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    CHECK_EQ(fc_count(inst), 0u);
    miyura_destroy(inst);
}

// SCR finds its scratch clean at the first SB of every call and the scratch is all zero after every call
// (successful or not), after a snapshot load included.
TEST(r2_scratch_is_clean_at_every_call_boundary) {
    Scene sc;
    Params ps;
    ps.add(xt::kHist, {16u, 6u, tfw::fbits(1.0f), 0u});
    ps.add(xt::kScr, {4u});
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kHist, xt::kScr}, ps.get());
    struct Sink {
        uint32_t calls = 0u, clean = 0u;
        static void f(void* u, bool c) {
            Sink* s = static_cast<Sink*>(u);
            ++s->calls;
            if (c) ++s->clean;
        }
    } sink;
    xt::set_scr_sink(Sink::f, &sink);
    FrameBuilder fb(1u, 0u, 1.0f / 30.0f);  // two substeps a frame
    OutputBuffer ob(8u);
    uint32_t expected = 0u;
    for (uint32_t k = 1u; k <= 8u; ++k) {
        pose(fb, k);
        const MiyuraStatus st = miyura_step(inst, &fb.in, &ob.out);
        CHECK(st == (k == 6u ? MIYURA_ERR_NON_FINITE_COMPUTATION : MIYURA_OK));
        if (k == 6u) {  // a failed step leaves fc_count at 5, so the next one fails as well: move past it
            const std::vector<uint8_t> s = snap(inst);
            CHECK_EQ(miyura_reset(inst, &fb.in, 1u), MIYURA_OK);
            ++expected;
            CHECK(scratch_clean(inst));
            CHECK_EQ(miyura_snapshot_load(inst, s.data(), s.size()), MIYURA_OK);
            CHECK(scratch_clean(inst));
            CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
        }
        ++expected;
        CHECK(scratch_clean(inst));
    }
    CHECK_EQ(miyura_warmup(inst, &fb.in, 3u), MIYURA_OK);
    ++expected;
    CHECK(scratch_clean(inst));
    xt::set_scr_sink(nullptr, nullptr);
    CHECK_EQ(sink.calls, expected);
    CHECK_EQ(sink.clean, expected);
    miyura_destroy(inst);
}

TFW_MAIN()
