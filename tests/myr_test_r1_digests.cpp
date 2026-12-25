// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstdint>
#include <cstring>
#include <functional>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "miyura/miyura_v1.h"
#include "test_util.h"
#include "tfw.h"
#include "v1_fixture.h"

using namespace tu2;

namespace {

struct Dig {
    MiyuraStatus st = MIYURA_ERR_INVALID_ARG;
    MiyuraDigestSet d{};
    bool same(const uint8_t* a, const uint8_t* b) const { return std::memcmp(a, b, 32) == 0; }
};

MiyuraCreateInfo info3(const MiyuraModelDesc* model, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = run_mode;
    ci.model = model;
    return ci;
}

Dig compute(const MiyuraModelDesc& desc, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    Dig r;
    MiyuraCreateInfo ci = info3(&desc, run_mode);
    std::memset(&r.d, 0xCD, sizeof r.d);
    r.d.struct_size = sizeof r.d;
    r.st = miyura_compute_digests(&ci, &r.d, nullptr);
    return r;
}

// A scene with every object kind: two chains (one with an override), two colliders, one open-grid sheet with
// column attach optional.
struct Scene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    std::vector<MiyuraSheetColumnAttach> ca;
    MiyuraSheetDesc sd{};
    bool sheet = true, attach = false;

    Scene() {
        mb.desc.root_transform_slot_count = 3u;
        mb.desc.collider_transform_slot_count = 2u;
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(3, 0.05f, 1);
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.3f, 0.0f, 0.05f));
        mb.colliders.push_back(default_sphere_collider(1, 0x3u, 0.1f, -0.2f, 0.0f, 0.04f));
        MiyuraColliderOverride ov{};
        ov.struct_size = sizeof ov;
        ov.collider_index = 1u;
        ov.flags = MIYURA_COLL_OVR_TIGHTEN_RADIUS;
        ov.radius_scale = 0.9f;
        mb.overrides[0].push_back(ov);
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
        sd.root_transform_slot = 2;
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
        ca.assign(C, MiyuraSheetColumnAttach{});
        for (uint32_t c = 0; c < C; ++c) {
            ca[c].struct_size = sizeof(MiyuraSheetColumnAttach);
            ca[c].transform_slot = 2;
            for (int e = 0; e < 16; ++e) ca[c].root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
        }
    }
    const MiyuraModelDesc& desc() {
        mb.finalize();
        rest_ptrs();
        mb.desc.sheet_count = sheet ? 1u : 0u;
        mb.desc.sheets = sheet ? &sd : nullptr;
        return mb.desc;
    }
    void rest_ptrs() {
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        sd.column_attach = attach ? ca.data() : nullptr;
    }
};

enum Cls { kT, kC, kP };

// Applies one change and checks that model_v2 and exactly the expected class digest move.
void expect_class(const char* what, Cls cls, const std::function<void(Scene&)>& change, int line) {
    Scene a, b;
    const Dig da = compute(a.desc());
    change(b);
    const Dig db = compute(b.desc());
    if (da.st != MIYURA_OK || db.st != MIYURA_OK) {
        tfw::report_fail(__FILE__, line, std::string(what) + ": compute_digests failed " + std::to_string(da.st) + "/" +
                                             std::to_string(db.st));
        return;
    }
    const bool mv = !da.same(da.d.model_v2, db.d.model_v2);
    const bool t = !da.same(da.d.topology, db.d.topology);
    const bool c = !da.same(da.d.config, db.d.config);
    const bool p = !da.same(da.d.params, db.d.params);
    if (!mv || t != (cls == kT) || c != (cls == kC) || p != (cls == kP)) {
        tfw::report_fail(__FILE__, line,
                         std::string(what) + ": moved model_v2=" + std::to_string(mv) + " T=" + std::to_string(t) +
                             " C=" + std::to_string(c) + " P=" + std::to_string(p) + ", expected class " +
                             "TCP"[cls]);
    }
}
#define EXPECT_CLASS(what, cls, body) expect_class(what, cls, [](Scene & s) { body; }, __LINE__)

}  // namespace

TEST(a21_50_model_v2_is_the_v2_snapshot_digest) {
    Scene s;
    const MiyuraModelDesc& d = s.desc();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&d, &inst), MIYURA_OK);
    if (!inst) return;
    MiyuraDigestSet q{};
    q.struct_size = sizeof q;
    CHECK_EQ(miyura_query_digests(inst, &q), MIYURA_OK);
    CHECK_EQ(q.flags, MIYURA_DIGEST_FLAG_MODEL_V2_VALID);
    CHECK_EQ(q.reserved0[0], 0u);
    CHECK_EQ(q.reserved0[1], 0u);
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> snap(n);
    CHECK_EQ(miyura_snapshot_save(inst, snap.data(), n, &w), MIYURA_OK);
    CHECK(std::memcmp(snap.data() + 24, q.model_v2, 32) == 0);  // v2 header carries model_v2
    // descriptor abi_minor 0 or 1: the same four digests (the minor word is fixed at 0)
    MiyuraModelDesc d0 = d;
    d0.abi_minor = 0u;
    const Dig a = compute(d), b = compute(d0);
    CHECK_EQ(a.st, MIYURA_OK);
    CHECK_EQ(b.st, MIYURA_OK);
    CHECK(std::memcmp(&a.d, &b.d, sizeof a.d) == 0);
    CHECK(std::memcmp(&a.d, &q, sizeof q) == 0);  // compute == query
    miyura_destroy(inst);
}

TEST(a21_51_every_field_moves_exactly_its_class) {
    // model
    EXPECT_CLASS("root slots", kT, s.mb.desc.root_transform_slot_count = 4u);
    EXPECT_CLASS("collider slots", kT, s.mb.desc.collider_transform_slot_count = 3u);
    EXPECT_CLASS("warmup default", kC, s.mb.desc.warmup_steps_default = 3u);
    EXPECT_CLASS("time policy", kC, s.mb.time_cfg.max_substeps = 2u);
    EXPECT_CLASS("time scale", kC, s.mb.time_cfg.time_scale = 0.5f);
    EXPECT_CLASS("gravity", kP, s.mb.desc.gravity_mps2[1] = -9.0f);
    EXPECT_CLASS("ground offset", kP, s.mb.ground.offset = -0.5f);
    EXPECT_CLASS("ground flags", kP, s.mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED);
    // colliders
    EXPECT_CLASS("collider slot", kT, s.mb.colliders[0].transform_slot = 1);
    EXPECT_CLASS("collider kind", kT, s.mb.colliders[1].kind = MIYURA_COLLIDER_CAPSULE);
    EXPECT_CLASS("collider layer", kC, s.mb.colliders[0].layer_mask = 1u);
    EXPECT_CLASS("collider radius", kP, s.mb.colliders[1].radii[0] = 0.05f);
    // chains
    EXPECT_CLASS("chain root slot", kT, s.mb.chains[1].root_transform_slot = 0);
    EXPECT_CLASS("chain layer", kC, s.mb.chains[0].collision_layer_mask = 1u);
    EXPECT_CLASS("chain guard mask", kC, s.mb.chains[0].sheet_guard_mask = 1u);
    EXPECT_CLASS("chain flags", kC, s.mb.chains[0].flags ^= MIYURA_CHAIN_FLAG_WIND);
    EXPECT_CLASS("chain exclude mask", kC, s.mb.chains[0].node_exclude_global_mask = 0x2u);
    EXPECT_CLASS("chain stiffness", kP, s.mb.chains[0].stiffness_rate *= 0.5f);
    // nodes
    EXPECT_CLASS("node mass", kP, s.mb.nodes[0][2].mass = 0.5f);
    EXPECT_CLASS("node rest", kP, s.mb.nodes[1][1].rest_local_pos[0] = 0.01f);
    // overrides
    EXPECT_CLASS("override collider", kT, s.mb.overrides[0][0].collider_index = 0u);
    EXPECT_CLASS("override min node", kC, s.mb.overrides[0][0].min_node_index = 1u);
    EXPECT_CLASS("override radius", kP, s.mb.overrides[0][0].radius_scale = 0.5f);
    // sheet
    EXPECT_CLASS("sheet root slot", kT, s.sd.root_transform_slot = 1);
    EXPECT_CLASS("sheet iterations", kC, s.sd.xpbd_iterations = 6u);
    EXPECT_CLASS("sheet flags", kC, s.sd.flags |= MIYURA_SHEET_FLAG_WIND);
    EXPECT_CLASS("sheet damping", kP, s.sd.damping_rate = 3.0f);
    EXPECT_CLASS("sheet density", kP, s.sd.area_density = 0.3f);   // derived inverse masses
    EXPECT_CLASS("sheet rest pos", kP, s.rest[5] -= 0.01f);           // derived particle rest positions
}

// Changes whose derived items fall into more than one class ("derived quantities"): pinning a sheet node
// moves its static flags (C) and its default pin weight / inverse mass (P), never the topology; giving column_attach
// adds the per-column slot (T), rotation flag (C) and rest matrix (P), and the has-attach word (T).
TEST(a21_51_derived_items_follow_their_own_classes) {
    Scene a, b, c;
    const Dig da = compute(a.desc());
    b.nf[5] = MIYURA_SHEET_NODE_FLAG_PINNED;
    const Dig db = compute(b.desc());
    CHECK(std::memcmp(da.d.topology, db.d.topology, 32) == 0);
    CHECK(std::memcmp(da.d.config, db.d.config, 32) != 0);
    CHECK(std::memcmp(da.d.params, db.d.params, 32) != 0);
    c.attach = true;
    const Dig dc = compute(c.desc());
    CHECK(std::memcmp(da.d.topology, dc.d.topology, 32) != 0);
    CHECK(std::memcmp(da.d.model_v2, dc.d.model_v2, 32) != 0);
}

TEST(a21_51_column_attach_fields_split_by_class) {
    auto with_attach = [](const std::function<void(Scene&)>& f, Dig* out) {
        Scene s;
        s.attach = true;
        f(s);
        *out = compute(s.desc());
    };
    Dig base, slot, rot, mat;
    with_attach([](Scene&) {}, &base);
    with_attach([](Scene& s) { s.ca[1].transform_slot = 1; }, &slot);
    with_attach([](Scene& s) { s.ca[1].flags = MIYURA_SHEET_ATTACH_FLAG_ROTATION; }, &rot);
    with_attach([](Scene& s) { s.ca[1].root_in_slot_rest[3] = 0.02f; }, &mat);
    CHECK_EQ(base.st, MIYURA_OK);
    auto moved = [&](const Dig& x, const uint8_t* (*f)(const MiyuraDigestSet&)) {
        return std::memcmp(f(base.d), f(x.d), 32) != 0;
    };
    auto T = [](const MiyuraDigestSet& d) -> const uint8_t* { return d.topology; };
    auto C = [](const MiyuraDigestSet& d) -> const uint8_t* { return d.config; };
    auto P = [](const MiyuraDigestSet& d) -> const uint8_t* { return d.params; };
    CHECK(moved(slot, T) && !moved(slot, C) && !moved(slot, P));
    CHECK(!moved(rot, T) && moved(rot, C) && !moved(rot, P));
    CHECK(!moved(mat, T) && !moved(mat, C) && moved(mat, P));
}

TEST(a21_50_config_carries_identity) {
    Scene s;
    const MiyuraModelDesc& d = s.desc();
    const Dig r = compute(d, MIYURA_RUN_MODE_REFERENCE), f = compute(d, MIYURA_RUN_MODE_FAST);
    CHECK_EQ(f.st, MIYURA_OK);
    CHECK(std::memcmp(r.d.model_v2, f.d.model_v2, 32) == 0);
    CHECK(std::memcmp(r.d.topology, f.d.topology, 32) == 0);
    CHECK(std::memcmp(r.d.params, f.d.params, 32) == 0);
    CHECK(std::memcmp(r.d.config, f.d.config, 32) != 0);
}

// Independent recomputation of the topology digest for a chain-only model (no colliders, no
// sheets): MYRTOP21, the five model counts, then per chain node_count, root slot, ref slot, override count.
TEST(a21_50_topology_digest_layout_chain_only) {
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 2u;
    mb.add_hanging_chain(4, 0.05f, 0);
    mb.add_hanging_chain(6, 0.04f, 1);
    mb.chains[1].ref_frame_slot = 0;
    mb.finalize();
    const Dig got = compute(mb.desc);
    CHECK_EQ(got.st, MIYURA_OK);
    miyura::Sha256 h;
    h.update("MYRTOP21", 8);
    h.u32(2u);  // chains
    h.u32(0u);  // sheets
    h.u32(0u);  // colliders
    h.u32(2u);  // root slots
    h.u32(0u);  // collider slots
    for (uint32_t c = 0; c < 2u; ++c) {
        h.u32(mb.chains[c].node_count);
        h.i32(mb.chains[c].root_transform_slot);
        h.i32(mb.chains[c].ref_frame_slot);
        h.u32(0u);  // overrides
    }
    uint8_t want[32];
    h.finish(want);
    CHECK(std::memcmp(got.d.topology, want, 32) == 0);
    // config: MYRCFG21, profile, run mode, extension count, then C items
    miyura::Sha256 c;
    c.update("MYRCFG21", 8);
    c.u32(3u);
    c.u32(0u);
    c.u32(0u);
    c.u32(mb.desc.warmup_steps_default);
    c.u32(mb.time_cfg.policy);
    c.u32(mb.time_cfg.max_substeps);
    c.u32(mb.time_cfg.flags);
    c.f32(mb.time_cfg.fixed_dt_seconds);
    c.f32(mb.time_cfg.max_dt_clamp);
    c.f32(mb.time_cfg.time_scale);
    for (uint32_t k = 0; k < 2u; ++k) {
        const MiyuraChainDesc& ch = mb.chains[k];
        c.u32(ch.solver_profile);
        c.u32(ch.flags);
        c.u32(ch.collision_layer_mask);
        c.u32(ch.sheet_guard_mask);
        c.u32(static_cast<uint32_t>(ch.node_exclude_global_mask & 0xffffffffULL));
        c.u32(static_cast<uint32_t>(ch.node_exclude_global_mask >> 32));
    }
    for (uint32_t k = 0; k < 2u; ++k)
        for (const MiyuraChainNodeDesc& nd : mb.nodes[k]) c.u32(nd.flags);
    c.finish(want);
    CHECK(std::memcmp(got.d.config, want, 32) == 0);
}

TEST(a21_52_query_and_compute_arguments) {
    Scene s;
    const MiyuraModelDesc& d = s.desc();
    MiyuraDigestSet out{};
    out.struct_size = sizeof out;
    MiyuraCreateInfo ci = info3(&d);
    MiyuraErrorInfo e{};
    e.struct_size = sizeof e;
    CHECK_EQ(miyura_compute_digests(nullptr, &out, &e), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_compute_digests(&ci, nullptr, &e), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(e.stage, MIYURA_STAGE_ARGUMENT);
    out.struct_size = 143u;
    CHECK_EQ(miyura_compute_digests(&ci, &out, &e), MIYURA_ERR_STRUCT_SIZE);
    CHECK_EQ(e.stage, MIYURA_STAGE_STRUCT_SIZE);
    out.struct_size = sizeof out;
    // the create_ex checks, in order
    ci.flags = 1u;
    CHECK_EQ(miyura_compute_digests(&ci, &out, &e), MIYURA_ERR_VALIDATION_FAILED);
    ci.flags = 0u;
    MiyuraExtensionSelect sel{1u, 1u};
    ci.extension_count = 1u;
    ci.extensions = &sel;
    CHECK_EQ(miyura_compute_digests(&ci, &out, &e), MIYURA_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(e.object_index, 0);
    ci = info3(&d);
    MiyuraModelDesc bad = d;
    bad.flags = 2u;
    ci.model = &bad;
    CHECK_EQ(miyura_compute_digests(&ci, &out, &e), MIYURA_ERR_VALIDATION_FAILED);
    CHECK_EQ(e.stage, MIYURA_STAGE_MODEL);
    // profiles 1 and 2: their digests come through the v1 family
    for (uint32_t pv : {1u, 2u}) {
        MiyuraCreateInfo cf{};
        cf.struct_size = sizeof cf;
        cf.profile_version = pv;
        cf.legacy_config = v1_fixture_config(pv, 0u);
        cf.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
        CHECK_EQ(miyura_compute_digests(&cf, &out, &e), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        CHECK_EQ(e.stage, MIYURA_STAGE_IDENTITY);
        MiyuraInstance* f = nullptr;
        CHECK_EQ(miyura_create_ex(&cf, &f, nullptr), MIYURA_OK);
        if (!f) continue;
        CHECK_EQ(miyura_query_digests(f, &out), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        out.struct_size = 1u;  // the family check precedes the size check
        CHECK_EQ(miyura_query_digests(f, &out), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        out.struct_size = sizeof out;
        MiyuraV1DigestSet v1{};
        v1.struct_size = sizeof v1;
        CHECK_EQ(miyura_v1_query_digests(f, &v1), MIYURA_V1_OK);
        miyura_destroy(f);
    }
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&d, &inst), MIYURA_OK);
    CHECK_EQ(miyura_query_digests(nullptr, &out), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_digests(inst, nullptr), MIYURA_ERR_INVALID_ARG);
    out.struct_size = 145u;
    CHECK_EQ(miyura_query_digests(inst, &out), MIYURA_ERR_STRUCT_SIZE);
    miyura_destroy(inst);
}

TFW_MAIN()
