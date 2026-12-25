// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "r4_alloc.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
namespace xt = miyura::xtest;

namespace {

// Two hanging chains (root slot 0) and an open-grid sheet (4 x 3, root slot 1). p1 changes P-class values only.
struct Scene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    MiyuraSheetDesc sd{};

    explicit Scene(float row_dy = 0.06f, bool auto_warp = false) {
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
                rest[i * 3u + 1u] = -row_dy * static_cast<float>(r);
                rest[i * 3u + 2u] = 0.1f;
                if (r == 0u) nf[i] = MIYURA_SHEET_NODE_FLAG_PINNED;
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
        sd.subdiv_level = 1u;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY | (auto_warp ? MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV : 0u);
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
    Scene(const Scene&) = delete;
    const MiyuraModelDesc& desc() {
        mb.finalize();
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        return mb.desc;
    }
    void p1() {
        mb.desc.gravity_mps2[1] = -7.5f;
        mb.chains[0].stiffness_rate = 9.0f;
        mb.chains[1].damping_rate = 3.0f;
        mb.nodes[0][2].mass = 2.5f;
        mb.nodes[1][1].radius = 0.02f;
        sd.damping_rate = 4.0f;
        sd.area_density = 0.35f;
        rest[3u * 5u + 2u] = 0.11f;  // a rest position (derived masses and rest lengths follow)
        mb.ground.offset = -0.5f;
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, std::vector<uint32_t> ids, uint32_t mode = MIYURA_RUN_MODE_REFERENCE,
                     const MiyuraExtensionParamSet* ps = nullptr) {
    std::vector<MiyuraExtensionSelect> sel;
    for (uint32_t id : ids) sel.push_back({id, 1u});
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = mode;
    ci.model = &d;
    ci.extension_count = static_cast<uint32_t>(sel.size());
    ci.extensions = sel.empty() ? nullptr : sel.data();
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
    return b;
}
MiyuraDigestSet digests(const MiyuraInstance* inst) {
    MiyuraDigestSet d{};
    d.struct_size = sizeof d;
    CHECK_EQ(miyura_query_digests(inst, &d), MIYURA_OK);
    return d;
}
bool same(const MiyuraDigestSet& a, const MiyuraDigestSet& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

void pose(FrameBuilder& fb, uint32_t k) {
    fb.roots[0] = mat_rot_y(0.05 * static_cast<double>(k), 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.roots[1] = fb.roots[0];
    fb.finalize();
}

struct Out {
    std::vector<float> cm, sb;
    MiyuraFrameOutput out{};
    Out() : cm(8u * 16u), sb(12u * 16u) {
        out.struct_size = sizeof out;
        out.chain_node_capacity = 8u;
        out.out_chain_transforms_4x4 = cm.data();
        out.sheet_bone_capacity = 12u;
        out.out_sheet_bone_transforms_4x4 = sb.data();
    }
    bool operator==(const Out& o) const {
        return std::memcmp(cm.data(), o.cm.data(), cm.size() * 4u) == 0 &&
               std::memcmp(sb.data(), o.sb.data(), sb.size() * 4u) == 0;
    }
};

struct Params {
    std::vector<std::vector<uint32_t>> blocks;
    std::vector<MiyuraExtensionParams> items;
    MiyuraExtensionParamSet set{};
    Params& add(uint32_t id, std::vector<uint32_t> w) {
        blocks.push_back(std::move(w));
        MiyuraExtensionParams p{};
        p.struct_size = sizeof p;
        p.id = id;
        items.push_back(p);
        return *this;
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

MiyuraErrorInfo err0() {
    MiyuraErrorInfo e{};
    e.struct_size = sizeof e;
    return e;
}

}  // namespace

// the counts, sizes and flags of an instance, and the argument checks.
TEST(r2_query_instance_layout) {
    Scene sc;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* plain = make(d, {});
    MiyuraInstance* ext = make(d, {xt::kE0 + 6u, xt::kHist, xt::kScr});  // E-BX1: phase order
    MiyuraInstanceLayout L{};
    L.struct_size = sizeof L;
    CHECK_EQ(miyura_query_instance_layout(plain, &L), MIYURA_OK);
    CHECK_EQ(L.flags, 0u);
    CHECK_EQ(L.chain_count, 2u);
    CHECK_EQ(L.chain_node_total, 8u);
    CHECK_EQ(L.sheet_count, 1u);
    CHECK_EQ(L.sheet_bone_total, 12u);
    CHECK_EQ(L.sheet_particle_total, 7u * 3u);  // level-1: 2C - 1 virtual columns
    CHECK_EQ(L.sheet_surface_vertex_total, 0u);
    CHECK_EQ(L.root_slot_count, 2u);
    CHECK_EQ(L.collider_slot_count, 0u);
    CHECK_EQ(L.collider_count, 0u);
    CHECK_EQ(L.extension_count, 0u);
    CHECK_EQ(L.extension_area_bytes, 0u);
    size_t n = 0u;
    CHECK_EQ(miyura_snapshot_size(plain, &n), MIYURA_OK);
    CHECK_EQ(L.snapshot_bytes, n);
    CHECK_EQ(L.snapshot_bytes, 64u + L.base_state_bytes + 32u);  // v2
    CHECK(L.rollback_reserved_bytes >= L.base_state_bytes);
    CHECK_EQ(L.reserved0, 0u);
    const uint64_t base = L.base_state_bytes;

    CHECK_EQ(miyura_query_instance_layout(ext, &L), MIYURA_OK);
    CHECK_EQ(L.flags, static_cast<uint32_t>(MIYURA_LAYOUT_FLAG_PHASE_ORDER));
    CHECK_EQ(L.extension_count, 3u);
    CHECK_EQ(L.base_state_bytes, base);
    CHECK_EQ(L.extension_area_bytes, 24u + (24u + 16u) + 24u);
    CHECK_EQ(miyura_snapshot_size(ext, &n), MIYURA_OK);
    CHECK_EQ(L.snapshot_bytes, n);
    // v3, with 13 bytes per sheet particle of contacts, padded to 8
    CHECK_EQ(L.snapshot_bytes, 192u + L.base_state_bytes + L.extension_area_bytes + (L.sheet_particle_total * 13u + 7u) / 8u * 8u + 32u);
    CHECK(L.rollback_reserved_bytes >= L.base_state_bytes + 16u);
    {  // a step with the reported capacities goes through
        Out o;
        FrameBuilder fb(2u, 0u);
        CHECK_EQ(miyura_step(ext, &fb.in, &o.out), MIYURA_OK);
    }

    MiyuraInstanceLayout bad{};
    bad.struct_size = 80u;
    CHECK_EQ(miyura_query_instance_layout(nullptr, &L), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_instance_layout(plain, nullptr), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_instance_layout(plain, &bad), MIYURA_ERR_STRUCT_SIZE);
    CHECK_EQ(bad.chain_count, 0u);
    miyura_destroy(ext);
    miyura_destroy(plain);
}

// U4: a FAST instance updated at frame k equals a new instance created with the new values that loads the snapshot
// taken at frame k (flagged PARAMS_DIFFER), for every later frame, the snapshots and the digests.
TEST(r2_update_matches_a_new_instance_from_the_snapshot) {
    Scene s0, s1;
    s1.p1();
    const MiyuraModelDesc& d0 = s0.desc();
    const MiyuraModelDesc& d1 = s1.desc();
    for (uint32_t mode : {static_cast<uint32_t>(MIYURA_RUN_MODE_FAST), static_cast<uint32_t>(MIYURA_RUN_MODE_REFERENCE)}) {
        MiyuraInstance* a = make(d0, {xt::kHist}, mode);
        MiyuraInstance* b = make(d1, {xt::kHist}, mode);
        MiyuraInstance* twin = make(d0, {xt::kHist}, mode);
        FrameBuilder fb(2u, 0u);
        Out oa, ob, ot;
        for (uint32_t k = 1u; k <= 15u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
            CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
        }
        const std::vector<uint8_t> s = snap(a);
        const MiyuraDigestSet before = digests(a);
        MiyuraErrorInfo e = err0();
        CHECK_EQ(miyura_update_params(a, &d1, nullptr, &e), MIYURA_OK);
        const MiyuraDigestSet after = digests(a);
        CHECK(same(after, digests(b)));
        CHECK(std::memcmp(after.topology, before.topology, 32u) == 0);
        CHECK(std::memcmp(after.config, before.config, 32u) == 0);
        CHECK(std::memcmp(after.params, before.params, 32u) != 0);
        CHECK(std::memcmp(after.model_v2, before.model_v2, 32u) != 0);
        // not stepped yet: the state is the twin's (hot values are not compared)
        MiyuraStateCompare cmp{};
        cmp.struct_size = sizeof cmp;
        CHECK_EQ(miyura_compare_state(a, twin, &cmp), MIYURA_OK);
        CHECK_EQ(cmp.reason, static_cast<uint32_t>(MIYURA_COMPARE_SAME));
        MiyuraSnapshotLoadReport rep{};
        rep.struct_size = sizeof rep;
        CHECK_EQ(miyura_snapshot_load_ex(b, s.data(), s.size(), &rep, nullptr), MIYURA_OK);
        CHECK(rep.flags & MIYURA_LOAD_REPORT_PARAMS_DIFFER);
        for (uint32_t k = 16u; k <= 40u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
            CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
            CHECK(oa == ob);
        }
        CHECK(snap(a) == snap(b));
        CHECK(!(oa == ot));  // and the new values do matter
        miyura_destroy(twin);
        miyura_destroy(b);
        miyura_destroy(a);
    }
}

// U1 / U2 / U3 / U5 (b) / U8: anything but P-class changes is refused, and the instance is exactly as before.
TEST(r2_update_refuses_tc_changes_and_changes_nothing) {
    Scene s0(0.06f, true);
    const MiyuraModelDesc& d0 = s0.desc();
    MiyuraInstance* a = make(d0, {});
    MiyuraInstance* twin = make(d0, {});
    FrameBuilder fb(2u, 0u);
    Out oa, ot;
    for (uint32_t k = 1u; k <= 5u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
    }
    const std::vector<uint8_t> s_before = snap(a);
    const MiyuraDigestSet d_before = digests(a);
    auto refuse = [&](void (*change)(Scene&), MiyuraStatus st, uint32_t stage, int line) {
        Scene s1(0.06f, true);
        change(s1);
        const MiyuraModelDesc& d1 = s1.desc();
        MiyuraErrorInfo e = err0();
        const MiyuraStatus got = miyura_update_params(a, &d1, nullptr, &e);
        if (got != st || e.stage != stage)
            tfw::report_fail(__FILE__, line, "update status " + std::to_string(got) + " stage " + std::to_string(e.stage));
        ++tfw::checks();
        CHECK(snap(a) == s_before);
        CHECK(same(digests(a), d_before));
    };
#define REFUSE(fn, st, stage) refuse(fn, st, stage, __LINE__)
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    // T / C differences name their first item: stage, descriptor offset, object, sub
    auto locate = [&](void (*change)(Scene&), uint32_t stage, uint32_t off, int32_t obj, int32_t sub, int line) {
        Scene s1(0.06f, true);
        change(s1);
        MiyuraErrorInfo e = err0();
        const MiyuraStatus got = miyura_update_params(a, &s1.desc(), nullptr, &e);
        if (got != MIYURA_ERR_VALIDATION_FAILED || e.stage != stage || e.field_offset != off || e.object_index != obj ||
            e.sub_index != sub)
            tfw::report_fail(__FILE__, line,
                             "update status " + std::to_string(got) + " stage " + std::to_string(e.stage) + " off " +
                                 std::to_string(e.field_offset) + " obj " + std::to_string(e.object_index) + " sub " +
                                 std::to_string(e.sub_index));
        ++tfw::checks();
        CHECK(snap(a) == s_before);
        CHECK(same(digests(a), d_before));
    };
#define LOCATE(fn, stage, off, obj, sub) locate(fn, stage, off, obj, sub, __LINE__)
#define OFF(S, f) static_cast<uint32_t>(offsetof(S, f))
    LOCATE([](Scene& s) { s.mb.chains[0].flags |= MIYURA_CHAIN_FLAG_ANGLE_LIMIT; }, MIYURA_STAGE_CHAIN,
           OFF(MiyuraChainDesc, flags), 0, -1);
    LOCATE([](Scene& s) { s.mb.time_cfg.max_substeps = 3u; }, MIYURA_STAGE_TIME, OFF(MiyuraTimeConfig, max_substeps),
           -1, -1);
    LOCATE([](Scene& s) { s.mb.chains[1].root_transform_slot = 1; }, MIYURA_STAGE_CHAIN,
           OFF(MiyuraChainDesc, root_transform_slot), 1, -1);
    LOCATE([](Scene& s) { s.sd.xpbd_iterations = 6u; }, MIYURA_STAGE_SHEET, OFF(MiyuraSheetDesc, xpbd_iterations), 0,
           -1);
    LOCATE([](Scene& s) { s.nf[5] = MIYURA_SHEET_NODE_FLAG_PINNED; }, MIYURA_STAGE_SHEET,
           OFF(MiyuraSheetDesc, node_flags), 0, 9);  // derived particle flags: sub = particle (level 1: node 5 is 9)
    LOCATE([](Scene& s) { s.mb.nodes[1][2].flags = MIYURA_NODE_FLAG_PINNED; }, MIYURA_STAGE_CHAIN_NODE,
           OFF(MiyuraChainNodeDesc, flags), 1, 2);
#undef OFF
#undef LOCATE
    REFUSE([](Scene& s) { s.mb.nodes[0].push_back(default_node(0.0f, -0.05f, 0.0f, 0.05f)); }, V, MIYURA_STAGE_CHAIN);
    REFUSE([](Scene& s) { s.sd.row_count = 2u; }, V, MIYURA_STAGE_SHEET);
    REFUSE([](Scene& s) {  // rows 0.12 m apart: warp subdivision turns on, the virtual grid would change (U5 b)
        for (size_t r = 0; r < 3u; ++r)
            for (size_t c = 0; c < 4u; ++c) s.rest[(r * 4u + c) * 3u + 1u] = -0.12f * static_cast<float>(r);
    }, V, MIYURA_STAGE_SHEET);
    // U3: a descriptor create refuses gets create's status and detail
    {
        Scene s1(0.06f, true);
        s1.mb.nodes[0][2].mass = -1.0f;
        const MiyuraModelDesc& d1 = s1.desc();
        MiyuraErrorInfo e1 = err0(), e2 = err0();
        const MiyuraStatus u = miyura_update_params(a, &d1, nullptr, &e1);
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.model = &d1;
        MiyuraInstance* none = nullptr;
        const MiyuraStatus c = miyura_create_ex(&ci, &none, &e2);
        CHECK(u != MIYURA_OK);
        CHECK_EQ(u, c);
        CHECK(e1.stage == e2.stage && e1.field_offset == e2.field_offset && e1.object_index == e2.object_index);
        CHECK(snap(a) == s_before);
        MiyuraModelDesc bad = d0;
        bad.struct_size = 8u;
        CHECK_EQ(miyura_update_params(a, &bad, nullptr, nullptr), MIYURA_ERR_STRUCT_SIZE);
        CHECK_EQ(miyura_update_params(nullptr, &d0, nullptr, nullptr), MIYURA_ERR_INVALID_ARG);
        CHECK_EQ(miyura_update_params(a, nullptr, nullptr, nullptr), MIYURA_ERR_INVALID_ARG);
        // a parameter set for an instance without extensions lists ids outside its selection
        Params ps;
        ps.add(xt::kMoveA, {16u, 0u, 0u, 0u});
        CHECK_EQ(miyura_update_params(a, &d0, ps.get(), nullptr), MIYURA_ERR_VALIDATION_FAILED);
    }
#undef REFUSE
    // U6, U8: refused updates leave no trace in what follows
    for (uint32_t k = 6u; k <= 20u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
        CHECK(oa == ot);
    }
    miyura_destroy(twin);
    miyura_destroy(a);
}

// HU-04 item 6, U11: the same values change nothing; p1 then p0 again (no step between) is as if never updated; a
// REFERENCE instance's v2 snapshot header carries the new model_v2 (U7).
TEST(r2_update_same_values_and_round_trip) {
    Scene s0, s1;
    s1.p1();
    const MiyuraModelDesc& d0 = s0.desc();
    const MiyuraModelDesc& d1 = s1.desc();
    MiyuraInstance* a = make(d0, {});
    MiyuraInstance* twin = make(d0, {});
    FrameBuilder fb(2u, 0u);
    Out oa, ot;
    const MiyuraDigestSet d_before = digests(a);
    for (uint32_t k = 1u; k <= 20u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_update_params(a, &d0, nullptr, nullptr), MIYURA_OK);
        if (k == 10u) {
            CHECK_EQ(miyura_update_params(a, &d1, nullptr, nullptr), MIYURA_OK);
            const std::vector<uint8_t> v2 = snap(a);
            const MiyuraDigestSet dd = digests(a);
            CHECK(std::memcmp(v2.data() + 24u, dd.model_v2, 32u) == 0);  // the v2 header's model digest
            CHECK_EQ(miyura_update_params(a, &d0, nullptr, nullptr), MIYURA_OK);
        }
        CHECK(same(digests(a), d_before));
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
        CHECK(oa == ot);
    }
    CHECK(snap(a) == snap(twin));
    miyura_destroy(twin);
    miyura_destroy(a);
}

// HU-06, U13: extension blocks. MOVE-A dy (P) can be changed and takes effect; reserved (T) is refused by the
// content check; HIST gain (P) changes, its H state does not; nan_at_fc (C) is refused at stage 4; an update without
// a parameter set keeps the blocks.
TEST(r2_update_extension_params) {
    Scene sc;
    const MiyuraModelDesc& d = sc.desc();
    MiyuraInstance* a = make(d, {xt::kMoveA, xt::kHist});
    MiyuraInstance* twin = make(d, {xt::kMoveA, xt::kHist});
    FrameBuilder fb(2u, 0u);
    Out oa, ot;
    for (uint32_t k = 1u; k <= 5u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
    }
    const std::vector<uint32_t> hist_before = a->ext.hist;
    const MiyuraDigestSet d0 = digests(a);
    {
        Params ps;
        ps.add(xt::kMoveA, {16u, 1u, 0u, 0u});
        MiyuraErrorInfo e = err0();
        CHECK_EQ(miyura_update_params(a, &d, ps.get(), &e), MIYURA_ERR_VALIDATION_FAILED);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.field_offset, 4u);
        Params pc;
        pc.add(xt::kHist, {16u, 7u, tfw::fbits(1.0f), 0u});
        e = err0();
        CHECK_EQ(miyura_update_params(a, &d, pc.get(), &e), MIYURA_ERR_VALIDATION_FAILED);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.object_index, 1);
        CHECK_EQ(e.field_offset, 4u);
        CHECK(same(digests(a), d0));
    }
    Params ps;
    ps.add(xt::kMoveA, {16u, 0u, tfw::fbits(0.002f), 0u}).add(xt::kHist, {16u, 0u, tfw::fbits(2.0f), 0u});
    CHECK_EQ(miyura_update_params(a, &d, ps.get(), nullptr), MIYURA_OK);
    const MiyuraDigestSet d1 = digests(a);
    CHECK(std::memcmp(d1.params, d0.params, 32u) != 0);
    CHECK(std::memcmp(d1.topology, d0.topology, 32u) == 0 && std::memcmp(d1.config, d0.config, 32u) == 0);
    CHECK(std::memcmp(d1.model_v2, d0.model_v2, 32u) == 0);
    CHECK(a->ext.hist == hist_before);
    CHECK_EQ(miyura_update_params(a, &d, nullptr, nullptr), MIYURA_OK);  // keeps the blocks
    CHECK(same(digests(a), d1));
    pose(fb, 6u);
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    CHECK_EQ(miyura_step(twin, &fb.in, &ot.out), MIYURA_OK);
    CHECK(!(oa == ot));
    // the same as an instance created with these blocks that loads the twin's state
    Params pn;
    pn.add(xt::kMoveA, {16u, 0u, tfw::fbits(0.002f), 0u}).add(xt::kHist, {16u, 0u, tfw::fbits(2.0f), 0u});
    MiyuraInstance* b = make(d, {xt::kMoveA, xt::kHist}, MIYURA_RUN_MODE_REFERENCE, pn.get());
    CHECK(same(digests(b), d1));
    miyura_destroy(b);
    miyura_destroy(twin);
    miyura_destroy(a);
}

// U15 / plan item 11: with fixtures selected (phase order, H and S state, frame blocks), step, reset, warmup and
// update_params allocate nothing.
TEST(r2_hot_paths_allocate_nothing) {
    Scene s0, s1;
    s1.p1();
    const MiyuraModelDesc& d0 = s0.desc();
    const MiyuraModelDesc& d1 = s1.desc();
    MiyuraInstance* a = make(d0, {xt::kE0 + 6u, xt::kRec, xt::kMoveA, xt::kHist, xt::kScr, xt::kBlk, xt::kVFJ});
    FrameBuilder fb(2u, 0u, 1.0f / 30.0f);
    Out o;
    std::vector<uint32_t> blk = {16u, 0u, tfw::fbits(0.001f), 0u}, fj = {16u, 1u, 0u, 0u};
    MiyuraExtensionFrameBlock fbk[2] = {};
    fbk[0].struct_size = fbk[1].struct_size = sizeof fbk[0];
    fbk[0].id = xt::kBlk;
    fbk[0].data_bytes = 16u;
    fbk[0].data = blk.data();
    fbk[1].id = xt::kVFJ;
    fbk[1].data_bytes = 16u;
    fbk[1].data = fj.data();
    MiyuraFrameExtInput xin{};
    xin.struct_size = sizeof xin;
    xin.block_count = 2u;
    xin.blocks = fbk;
    Params ps;
    ps.add(xt::kMoveA, {16u, 0u, tfw::fbits(0.001f), 0u});
    const MiyuraExtensionParamSet* pset = ps.get();
    pose(fb, 1u);
    CHECK_EQ(miyura_step(a, &fb.in, &o.out), MIYURA_OK);  // first call outside the count
    size_t n = 0u;
    {
        AllocScope sc;
        for (uint32_t k = 2u; k <= 6u; ++k) {
            pose(fb, k);
            fb.in.ext = &xin;
            miyura_step(a, &fb.in, &o.out);
        }
        fb.in.ext = nullptr;
        miyura_reset(a, &fb.in, 3u);
        miyura_warmup(a, &fb.in, 2u);
        miyura_update_params(a, &d1, pset, nullptr);
        miyura_update_params(a, &d0, nullptr, nullptr);
        miyura_step(a, &fb.in, &o.out);
        n = sc.count();
    }
    CHECK_EQ(n, 0u);
    // the calls did what they should (outside the count)
    MiyuraInstanceLayout L{};
    L.struct_size = sizeof L;
    CHECK_EQ(miyura_query_instance_layout(a, &L), MIYURA_OK);
    CHECK_EQ(L.extension_count, 7u);
    miyura_destroy(a);
}

TFW_MAIN()
