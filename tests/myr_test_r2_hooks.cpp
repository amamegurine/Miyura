// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
namespace xt = miyura::xtest;

namespace {

constexpr uint32_t kNone = 0xFFFFFFFFu;
enum : uint32_t { FJ, SB, HA, SM, CA, CP, BX1, CC, BX2, CK, CV, SE, FC };

// Two hanging chains (5 and 3 nodes, root slot 0) and an open-grid sheet (4 x 3, root slot 1).
struct Scene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    MiyuraSheetDesc sd{};
    bool sheet = true;

    Scene() {
        mb.desc.root_transform_slot_count = 2u;
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(3, 0.05f, 0);
        const uint32_t C = 4u, R = 3u;
        rest.assign(static_cast<size_t>(C) * R * 3u, 0.0f);
        nf.assign(static_cast<size_t>(C) * R, 0u);
        for (uint32_t r = 0; r < R; ++r)
            for (uint32_t c = 0; c < C; ++c) {
                const size_t i = static_cast<size_t>(r) * C + c;
                rest[i * 3u + 0u] = 0.04f * static_cast<float>(c);
                rest[i * 3u + 1u] = -0.06f * static_cast<float>(r);
                rest[i * 3u + 2u] = 0.1f;
                if (r == 0u) nf[i] = MIYURA_SHEET_NODE_FLAG_PINNED;
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
        sd.subdiv_level = 1u;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY;
        sd.col_count = C;
        sd.row_count = R;
        sd.xpbd_iterations = 4u;
        sd.root_transform_slot = 1;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 0xFFFFFFFFu;
        sd.area_density = 0.2f;
        sd.warp_compliance = 5.0e-6f;
        sd.weft_compliance = 1.5e-5f;
        sd.shear_compliance = 3.0e-4f;
        sd.bend_compliance = 1.0e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = 2.5f;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = 1.0f;
        sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = 0.004f;
        sd.surface_friction = 0.1f;
        sd.max_speed_mps = 12.0f;
    }
    const MiyuraModelDesc& desc() {
        mb.finalize();
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        mb.desc.sheet_count = sheet ? 1u : 0u;
        mb.desc.sheets = sheet ? &sd : nullptr;
        return mb.desc;
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, std::vector<uint32_t> ids,
                     const MiyuraExtensionParamSet* ps = nullptr) {
    std::vector<MiyuraExtensionSelect> sel;
    for (uint32_t id : ids) sel.push_back({id, 1u});
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.model = &d;
    ci.extension_count = static_cast<uint32_t>(sel.size());
    ci.extensions = sel.empty() ? nullptr : sel.data();
    ci.ext_params = ps;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
    return inst;
}

struct Rec {
    std::vector<xt::RecEntry> e;
    static void sink(void* u, const xt::RecEntry& r) { static_cast<Rec*>(u)->e.push_back(r); }
    Rec() { xt::set_rec_sink(sink, this); }
    ~Rec() { xt::set_rec_sink(nullptr, nullptr); }
};

xt::RecEntry entry(uint32_t hook, uint32_t object, uint32_t node, uint32_t sub, bool warm, bool half,
                   uint32_t id = xt::kRec) {
    xt::RecEntry r{};
    r.id = id;
    r.hook = hook;
    r.object = object;
    r.node = node;
    r.substep = sub;
    r.warmup = warm ? 1u : 0u;
    r.first_half = half ? 1u : 0u;
    return r;
}

// for REC (it hooks BX1 and BX2, so the instance runs the phase order).
void expect_substep(std::vector<xt::RecEntry>& v, const std::vector<uint32_t>& nodes, uint32_t sheets, uint32_t sub,
                    bool warm, bool half) {
    v.push_back(entry(SB, kNone, kNone, sub, warm, half));
    for (uint32_t s = 0; s < sheets; ++s) v.push_back(entry(HA, s, kNone, sub, warm, half));
    v.push_back(entry(SM, kNone, kNone, sub, warm, half));
    for (uint32_t c = 0; c < nodes.size(); ++c) {
        v.push_back(entry(CA, c, kNone, sub, warm, half));
        v.push_back(entry(CP, c, kNone, sub, warm, half));
    }
    v.push_back(entry(BX1, kNone, kNone, sub, warm, half));
    for (uint32_t c = 0; c < nodes.size(); ++c) v.push_back(entry(CC, c, kNone, sub, warm, half));
    v.push_back(entry(BX2, kNone, kNone, sub, warm, half));
    for (uint32_t c = 0; c < nodes.size(); ++c) {
        v.push_back(entry(CK, c, kNone, sub, warm, half));
        for (uint32_t i = 1u; i < nodes[c]; ++i) v.push_back(entry(CV, c, i, sub, warm, half));  // node 0 is pinned
    }
    v.push_back(entry(SE, kNone, kNone, sub, warm, half));
}
void expect_warmup(std::vector<xt::RecEntry>& v, const std::vector<uint32_t>& nodes, uint32_t sheets, uint32_t n) {
    for (uint32_t s = 0; s < n; ++s) expect_substep(v, nodes, sheets, s, true, s < n / 2u);
}

bool same(const xt::RecEntry& a, const xt::RecEntry& b) {
    return a.id == b.id && a.hook == b.hook && a.object == b.object && a.node == b.node && a.substep == b.substep &&
           a.warmup == b.warmup && a.first_half == b.first_half;
}
void check_seq(const char* what, const std::vector<xt::RecEntry>& got, const std::vector<xt::RecEntry>& want,
               int line) {
    ++tfw::checks();
    size_t i = 0u;
    while (i < got.size() && i < want.size() && same(got[i], want[i])) ++i;
    if (i == got.size() && i == want.size()) return;
    std::string msg = std::string(what) + ": " + std::to_string(got.size()) + " calls, want " +
                      std::to_string(want.size()) + ", first difference at " + std::to_string(i);
    if (i < got.size()) {
        const auto& g = got[i];
        msg += " (got hook " + std::to_string(g.hook) + " obj " + std::to_string(g.object) + " node " +
               std::to_string(g.node) + " sub " + std::to_string(g.substep) + " warm " + std::to_string(g.warmup) +
               " half " + std::to_string(g.first_half) + ")";
    }
    tfw::report_fail(__FILE__, line, msg);
}
#define CHECK_SEQ(what, got, want) check_seq(what, got, want, __LINE__)

miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }

// The root of slot 0 walking and turning (the chains lag behind, so they swing).
void pose(FrameBuilder& fb, uint32_t k) {
    const double t = static_cast<double>(k);
    fb.roots[0] = mat_rot_y(0.05 * t, 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.finalize();
}

}  // namespace

// REC hooks all 13 points; every call in order, with the substep and warmup flags.
TEST(r2_rec_call_order) {
    Scene sc;
    sc.mb.desc.warmup_steps_default = 3u;
    const MiyuraModelDesc& d = sc.desc();
    const std::vector<uint32_t> nodes = {5u, 3u};
    MiyuraInstance* inst = make(d, {xt::kRec});
    FrameBuilder fb(2u, 0u, 1.0f / 30.0f);
    OutputBuffer ob(8u);
    Rec rec;

    // first frame: reset (uninitialized) with 3 warmup steps, then a regular frame of 2 substeps
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    std::vector<xt::RecEntry> want;
    expect_warmup(want, nodes, 1u, 3u);
    want.push_back(entry(FJ, kNone, kNone, 0u, false, false));
    for (uint32_t s = 0; s < 2u; ++s) expect_substep(want, nodes, 1u, s, false, false);
    want.push_back(entry(FC, kNone, kNone, 0u, false, false));
    CHECK_SEQ("first frame", rec.e, want);

    // paused and skipped frames reach no hook
    rec.e.clear();
    fb.in.flags = MIYURA_FRAME_FLAG_PAUSE;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    fb.in.flags = MIYURA_FRAME_FLAG_SKIP_SOLVE;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    CHECK_EQ(rec.e.size(), 0u);

    // a regular frame with 0 substeps: FJ and FC only
    fb.in.flags = 0u;
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    want.clear();
    want.push_back(entry(FJ, kNone, kNone, 0u, false, false));
    want.push_back(entry(FC, kNone, kNone, 0u, false, false));
    CHECK_SEQ("0 substeps", rec.e, want);

    // RESET_STATE: the warmup steps, then no FJ / FC
    rec.e.clear();
    fb.in.flags = MIYURA_FRAME_FLAG_RESET_STATE;
    fb.in.warmup_steps_override = 2u;
    fb.in.dt_seconds = 1.0f / 60.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    want.clear();
    expect_warmup(want, nodes, 1u, 2u);
    CHECK_SEQ("RESET_STATE", rec.e, want);

    // reset and warmup: their warmup steps only (the pose placement reaches no hook)
    fb.in.flags = 0u;
    fb.in.warmup_steps_override = 0u;
    rec.e.clear();
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    CHECK_EQ(rec.e.size(), 0u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 4u), MIYURA_OK);
    want.clear();
    expect_warmup(want, nodes, 1u, 4u);
    CHECK_SEQ("reset", rec.e, want);
    rec.e.clear();
    CHECK_EQ(miyura_warmup(inst, &fb.in, 1u), MIYURA_OK);
    want.clear();
    expect_warmup(want, nodes, 1u, 1u);
    CHECK_SEQ("warmup", rec.e, want);

    // a failed call reaches no hook
    rec.e.clear();
    fb.in.dt_seconds = -1.0f;
    CHECK(miyura_step(inst, &fb.in, &ob.out) != MIYURA_OK);
    CHECK_EQ(rec.e.size(), 0u);
    miyura_destroy(inst);
}

// without a barrier extension the chains run one after the other (no BX1 / BX2, CA..CV per chain).
TEST(r2_chain_first_order_without_barrier_fixtures) {
    Scene sc;
    sc.sheet = false;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* inst = make(d, {xt::kMoveD});
    FrameBuilder fb(2u, 0u);
    OutputBuffer ob(8u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    Rec rec;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    std::vector<xt::RecEntry> want = {entry(CP, 0u, kNone, 0u, false, false, xt::kMoveD),
                                      entry(CP, 1u, kNone, 0u, false, false, xt::kMoveD)};
    CHECK_SEQ("MOVE-D alone", rec.e, want);
    miyura_destroy(inst);
}

// at CP and BX1 the table order is MOVE-B, MOVE-C, MOVE-A; MOVE-D is in no row, so it runs after the
// rows (fallback order, ascending id). Selection order (ascending id) plays no part.
TEST(r2_move_table_and_fallback_order) {
    Scene sc;
    sc.sheet = false;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* inst = make(d, {xt::kMoveA, xt::kMoveB, xt::kMoveC, xt::kMoveD});
    FrameBuilder fb(2u, 0u, 1.0f / 30.0f);
    OutputBuffer ob(8u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    Rec rec;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    std::vector<xt::RecEntry> want;
    for (uint32_t s = 0; s < 2u; ++s) {
        for (uint32_t c = 0; c < 2u; ++c)
            for (uint32_t id : {xt::kMoveB, xt::kMoveC, xt::kMoveA, xt::kMoveD})
                want.push_back(entry(CP, c, kNone, s, false, false, id));
        for (uint32_t id : {xt::kMoveB, xt::kMoveC, xt::kMoveA}) want.push_back(entry(BX1, kNone, kNone, s, false, false, id));
    }
    CHECK_SEQ("MOVE-A..D", rec.e, want);
    miyura_destroy(inst);
}

namespace {

struct Run {
    std::vector<float> out;
    std::vector<miyura::V3> v;
};
// n frames of the walking pose from a reset; the outputs of the last frame and the chain velocities after it.
Run run(MiyuraInstance* inst, uint32_t frames, uint32_t nodes) {
    FrameBuilder fb(2u, 0u);
    OutputBuffer ob(nodes);
    pose(fb, 0u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    for (uint32_t k = 1u; k <= frames; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    Run r;
    r.out = ob.chain_mats;
    const miyura::StateView S = view(inst);
    r.v.assign(S.v, S.v + nodes);
    return r;
}
bool bits_equal(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

}  // namespace

// MOVE-* with their default blocks (dy = 0, k = 1) change nothing; a non-zero dy does.
TEST(r2_move_defaults_are_neutral) {
    Scene sc;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* off = make(d, {});
    MiyuraInstance* on = make(d, {xt::kMoveA, xt::kMoveB, xt::kMoveC, xt::kMoveD});
    const Run a = run(off, 30u, 8u), b = run(on, 30u, 8u);
    CHECK(bits_equal(a.out, b.out));
    miyura_destroy(on);
    std::vector<uint32_t> blk = {16u, 0u, tfw::fbits(0.01f), 0u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = xt::kMoveA;
    p.params_bytes = 16u;
    p.params = blk.data();
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    on = make(d, {xt::kMoveA}, &ps);
    const Run c = run(on, 30u, 8u);
    CHECK(!bits_equal(a.out, c.out));
    miyura_destroy(on);
    miyura_destroy(off);
}

// V-CA mode 0 writes alpha = 1, mode 1 takes the carry over and does nothing; either way no carry is
// applied, which is what a chain with inertia scales 1 gets.
TEST(r2_v_ca_alpha_writeback_and_take_carry) {
    Scene lag, one;
    lag.sheet = one.sheet = false;
    for (auto& ch : lag.mb.chains) {
        ch.root_linear_inertia_scale = 0.3f;
        ch.root_angular_inertia_scale = 0.4f;
    }
    const MiyuraModelDesc& dl = lag.desc();
    const MiyuraModelDesc& d1 = one.desc();
    MiyuraInstance* ref = make(d1, {});
    MiyuraInstance* base = make(dl, {});
    const Run r1 = run(ref, 20u, 8u), rl = run(base, 20u, 8u);
    CHECK(!bits_equal(r1.out, rl.out));  // the carry matters in this motion
    for (uint32_t mode = 0u; mode < 2u; ++mode) {
        std::vector<uint32_t> blk = {16u, mode, 0u, 0u};
        MiyuraExtensionParams p{};
        p.struct_size = sizeof p;
        p.id = xt::kVCA;
        p.params_bytes = 16u;
        p.params = blk.data();
        MiyuraExtensionParamSet ps{};
        ps.struct_size = sizeof ps;
        ps.count = 1u;
        ps.items = &p;
        MiyuraInstance* inst = make(dl, {xt::kVCA}, &ps);
        const Run r = run(inst, 20u, 8u);
        CHECK(bits_equal(r.out, r1.out));
        miyura_destroy(inst);
    }
    miyura_destroy(base);
    miyura_destroy(ref);
}

// V-CV writes (2 v_cap, 0, 0) on the last node of each chain; the speed cap that follows leaves (v_cap, 0, 0)
// and counts one hit per chain and substep.
TEST(r2_v_cv_velocity_writeback_is_capped) {
    Scene sc;
    sc.sheet = false;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* inst = make(d, {xt::kVCV});
    FrameBuilder fb(2u, 0u);
    OutputBuffer ob(8u);
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    const miyura::StateView S = view(inst);
    CHECK(S.v[4].x == 12.0f && S.v[4].y == 0.0f && S.v[4].z == 0.0f);
    CHECK(S.v[7].x == 12.0f && S.v[7].y == 0.0f && S.v[7].z == 0.0f);
    MiyuraFrameStats fs{};
    fs.struct_size = sizeof fs;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &fs), MIYURA_OK);
    CHECK_EQ(fs.hit_counts[MIYURA_HIT_SPEED_CAP], 2u);
    miyura_destroy(inst);
}

// an appended hit with n = (0, 1, 0), mu = 0 on the last node removes its downward velocity at the
// writeback (CC in chain-first order, BX2 in phase order), and is not counted in the stats.
TEST(r2_v_hit_appends_a_contact) {
    Scene sc;
    sc.sheet = false;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* off = make(d, {});
    const Run a = run(off, 40u, 8u);
    bool down = false;
    for (uint32_t i : {4u, 7u}) down = down || a.v[i].y < 0.0f;
    CHECK(down);  // the motion does move a tip downwards
    for (uint32_t id : {xt::kVHitC, xt::kVHitB}) {
        MiyuraInstance* inst = make(d, {id});
        FrameBuilder fb(2u, 0u);
        OutputBuffer ob(8u);
        pose(fb, 0u);
        CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= 40u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            const miyura::StateView S = view(inst);
            CHECK(S.v[4].y >= 0.0f && S.v[7].y >= 0.0f);
            MiyuraFrameStats fs{};
            fs.struct_size = sizeof fs;
            CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &fs), MIYURA_OK);
            CHECK_EQ(fs.hit_counts[MIYURA_HIT_COLLIDER_POINT], 0u);
        }
        miyura_destroy(inst);
    }
    miyura_destroy(off);
}

TFW_MAIN()
