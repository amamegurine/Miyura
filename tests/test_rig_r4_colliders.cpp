// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/rigmodel.h"

namespace {

MiyuraRigStatus rebuild(hs::Harness& h, uint32_t flags = 0u) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = flags;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
MiyuraRigColliderDesc prim(uint32_t kind, uint32_t bone, uint32_t source = MIYURA_RIG_COLLIDER_SOURCE_HOST) {
    MiyuraRigColliderDesc d{};
    d.struct_size = sizeof d;
    d.kind = kind;
    d.bone = bone;
    d.source_kind = source;
    for (int k = 0; k < 16; ++k) d.local[k] = (k % 5 == 0) ? 1.0 : 0.0;
    d.surface_friction = 0.2f;
    return d;
}
// Row-major rigid frame: rotation by `ang` about axis (0 = X, 1 = Y, 2 = Z), then translation t.
void set_frame(MiyuraRigColliderDesc& d, int axis, double ang, double tx, double ty, double tz) {
    const double c = std::cos(ang), s = std::sin(ang);
    double R[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
    const int i = (axis + 1) % 3, j = (axis + 2) % 3;
    R[3 * i + i] = c;
    R[3 * i + j] = -s;
    R[3 * j + i] = s;
    R[3 * j + j] = c;
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k) d.local[4 * r + k] = R[3 * r + k];
    d.local[3] = tx;
    d.local[7] = ty;
    d.local[11] = tz;
}
uint32_t add(hs::Harness& h, const MiyuraRigColliderDesc& d) {
    uint32_t id = 0;
    CHECK_EQ(miyura_rig_add_collider(h.ctx, &d, &id, &h.err), MIYURA_RIG_OK);
    CHECK(id > 0u);
    return id;
}
MiyuraRigStatus try_add(hs::Harness& h, const MiyuraRigColliderDesc& d) {
    uint32_t id = 0;
    return miyura_rig_add_collider(h.ctx, &d, &id, &h.err);
}
std::vector<MiyuraRigDiagCollider> diag(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    for (auto& r : v) r.struct_size = sizeof r;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
std::vector<MiyuraRigDiagPushout> pushouts(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagPushout> v(n);
    for (auto& r : v) r.struct_size = sizeof r;
    CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
MiyuraRigModelCounts counts(hs::Harness& h) {
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    return mc;
}
int32_t core_chain_of(hs::Harness& h, const std::string& root) {
    const int bone = h.human.rig.find(root);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) != bone) continue;
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c, &bi), MIYURA_RIG_OK);
        return bi.core_chain_index;
    }
    return -1;
}
// Push-out rows of one core chain whose primary collider is k.
uint32_t hits(hs::Harness& h, int32_t chain, uint32_t k) {
    uint32_t n = 0;
    for (const MiyuraRigDiagPushout& p : pushouts(h))
        if (p.body_kind == MIYURA_BODY_KIND_CHAIN && static_cast<int32_t>(p.body_index) == chain &&
            p.primary_collider_index == static_cast<int32_t>(k) && p.raw_penetration_m > 0.0f)
            ++n;
    return n;
}
std::vector<float> walk(hs::Harness& h, int frames, MiyuraRigSession** keep = nullptr) {
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &s, &h.err), MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u), all;
    for (int f = 0; f < frames; ++f) {
        std::vector<float> in = h.human.rig.pose();
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += 0.03f * static_cast<float>(f);
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &h.err), MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
    }
    if (keep) *keep = s;
    else miyura_rig_session_destroy(s);
    return all;
}
bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}
bool all_finite(const std::vector<float>& v) {
    for (float x : v)
        if (!std::isfinite(x)) return false;
    return true;
}

}  // namespace

TEST(r42_add_collider_checks) {
    {  // no skeleton yet
        MiyuraRigContext* ctx = nullptr;
        CHECK_EQ(miyura_rig_create(&ctx), MIYURA_RIG_OK);
        const MiyuraRigHostConvention hc = hs::host_convention();
        MiyuraRigError e{};
        e.struct_size = sizeof e;
        CHECK_EQ(miyura_rig_set_host_convention(ctx, &hc, &e), MIYURA_RIG_OK);
        MiyuraRigColliderDesc d = prim(MIYURA_COLLIDER_SPHERE, 0u);
        d.radii[0] = 0.1;
        uint32_t id = 0;
        CHECK_EQ(miyura_rig_add_collider(ctx, &d, &id, &e), MIYURA_RIG_ERR_WRONG_STATE);
        miyura_rig_destroy(ctx);
    }
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const uint32_t head = static_cast<uint32_t>(h.human.head_bone);
    MiyuraRigColliderDesc ok = prim(MIYURA_COLLIDER_SPHERE, head);
    ok.radii[0] = 0.1;
    MiyuraRigColliderDesc d = ok;
    d.struct_size = 16;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    d = ok;
    d.kind = MIYURA_COLLIDER_ELLIPSOID;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_UNSUPPORTED);
    CHECK_EQ(h.err.code, MIYURA_RIG_CODE_UNSUPPORTED);
    d.kind = 9u;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_ASSET;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_WORLD;  // world needs BONE_NONE
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.bone = MIYURA_RIG_BONE_NONE;  // and a bone primitive needs a bone
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d.bone = 100000u;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.flags = 1u;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.radii[0] = 0.0;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.p0[1] = std::nan("");
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(h.err.code, MIYURA_RIG_CODE_NON_FINITE_INPUT);
    d = ok;
    d.local[0] = 2.0;
    d.local[5] = 2.0;
    d.local[10] = 2.0;  // scaled frame
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.local[1] = 0.5;  // sheared frame
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.surface_friction = 2.0f;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = ok;
    d.barrier_width = -1.0f;
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = prim(MIYURA_COLLIDER_OBB, head);
    d.radii[0] = d.radii[1] = 0.1;  // one half extent missing
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    d = prim(MIYURA_COLLIDER_HALF_SPACE_PLANE, MIYURA_RIG_BONE_NONE, MIYURA_RIG_COLLIDER_SOURCE_WORLD);
    CHECK_EQ(try_add(h, d), MIYURA_RIG_ERR_INVALID_ARGUMENT);  // zero normal
    // refused calls keep the model built; a good one invalidates it
    CHECK(counts(h).collider_count > 0u);
    const uint32_t id = add(h, ok);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_ERR_WRONG_STATE);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id + 7u, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, 7u, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
    // both source-mode bits at once
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY | MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY),
             MIYURA_RIG_ERR_INVALID_ARGUMENT);
}

TEST(r42_source_modes_and_dedup) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::vector<float> base = walk(h, 8);
    const std::vector<MiyuraRigDiagCollider> fitted = diag(h);
    const int32_t head = h.human.head_bone;
    uint32_t head_fits = 0;
    for (const MiyuraRigDiagCollider& r : fitted)
        if (r.bone_a == head) ++head_fits;
    CHECK_EQ(head_fits, 1u);
    // a host sphere 9 cm above the head bone's rest origin, turned (a sphere ignores it)
    MiyuraRigColliderDesc d = prim(MIYURA_COLLIDER_SPHERE, static_cast<uint32_t>(head));
    set_frame(d, 1, 0.3, 0.0, 0.09, 0.0);
    d.radii[0] = 0.13;  // reaches the twintail roots (x = +-0.12)
    const uint32_t id = add(h, d);
    // mixed (default): natives first, the head is no longer fitted
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v = diag(h);
    CHECK_EQ(v.size(), fitted.size());
    CHECK_EQ(v[0].source_kind, MIYURA_RIG_COLLIDER_SOURCE_HOST);
    CHECK_EQ(v[0].bone_a, head);
    CHECK_EQ(v[0].zone_layer_mask, MIYURA_RIG_ZONE_LAYER_HEAD);
    CHECK(std::fabs(v[0].point_a[0] - 0.0f) < 1e-5f);
    CHECK(std::fabs(v[0].point_a[1] - 1.67f) < 1e-5f);
    CHECK(std::fabs(v[0].point_a[2] - 0.0f) < 1e-5f);
    CHECK(std::fabs(v[0].effective_radius - 0.13f) < 1e-6f);
    CHECK((v[0].flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_DYNAMIC) != 0u);
    for (size_t i = 1; i < v.size(); ++i) {
        CHECK(v[i].bone_a != head);
        CHECK(v[i].source_kind == MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT || v[i].source_kind == MIYURA_RIG_COLLIDER_SOURCE_BONE_FIT);
    }
    {
        uint32_t n = 0;
        CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
        bool head_chain = false;
        for (uint32_t c = 0; c < n; ++c) {
            MiyuraRigChainBuildInfo bi{};
            bi.struct_size = sizeof bi;
            CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c, &bi), MIYURA_RIG_OK);
            if (bi.effective_layer_mask & MIYURA_RIG_ZONE_LAYER_HEAD) {
                CHECK((bi.collider_sources & (1u << MIYURA_RIG_COLLIDER_SOURCE_HOST)) != 0u);
                head_chain = true;
            }
        }
        CHECK(head_chain);
    }
    CHECK(!same_bits(base, walk(h, 8)));
    // fit only: the plain fitted list
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY), MIYURA_RIG_OK);
    v = diag(h);
    CHECK_EQ(v.size(), fitted.size());
    for (size_t i = 0; i < v.size() && i < fitted.size(); ++i) {
        CHECK_EQ(v[i].bone_a, fitted[i].bone_a);
        CHECK_EQ(v[i].source_kind, fitted[i].source_kind);
    }
    CHECK(same_bits(base, walk(h, 8)));
    // native only
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY), MIYURA_RIG_OK);
    v = diag(h);
    CHECK_EQ(v.size(), 1u);
    // clear by source: back to bit-identical
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, MIYURA_RIG_COLLIDER_SOURCE_VRM, &h.err), MIYURA_RIG_OK);  // other source
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK_EQ(diag(h)[0].source_kind, MIYURA_RIG_COLLIDER_SOURCE_HOST);
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, MIYURA_RIG_COLLIDER_SOURCE_HOST, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(same_bits(base, walk(h, 8)));
    // primitives go with the skeleton
    add(h, d);
    const MiyuraRigSkeletonDesc sd = h.human.rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(h.ctx, &sd, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, MIYURA_RIG_COLLIDER_SOURCE_HOST, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id + 1u, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
}

TEST(r42_primitive_kinds_reach_core_and_pushout) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const uint32_t slots0 = counts(h).collider_slot_count;
    const uint32_t ncol0 = counts(h).collider_count;
    const uint32_t chest = static_cast<uint32_t>(h.human.chest), hips = static_cast<uint32_t>(h.human.hips);
    // world floor plane at y = 1.15 under the ribbons (lowest ribbon node 1.07)
    MiyuraRigColliderDesc pl = prim(MIYURA_COLLIDER_HALF_SPACE_PLANE, MIYURA_RIG_BONE_NONE, MIYURA_RIG_COLLIDER_SOURCE_WORLD);
    set_frame(pl, 0, 0.0, 0.0, 1.15, 0.0);
    pl.p1[1] = 2.0;  // normalized by the rig
    add(h, pl);
    // turned world box around the left ribbon's lower nodes
    MiyuraRigColliderDesc wb = prim(MIYURA_COLLIDER_OBB, MIYURA_RIG_BONE_NONE, MIYURA_RIG_COLLIDER_SOURCE_WORLD);
    set_frame(wb, 2, 0.5, 0.09, 1.20, 0.13);
    wb.radii[0] = wb.radii[1] = wb.radii[2] = 0.03;
    add(h, wb);
    // turned box on the chest (own slot), tapered capsule on the hips, capsule on the chest (shares the chest slot)
    MiyuraRigColliderDesc cb = prim(MIYURA_COLLIDER_OBB, chest, MIYURA_RIG_COLLIDER_SOURCE_PMX);
    set_frame(cb, 1, 0.4, 0.0, 0.05, 0.0);
    cb.radii[0] = 0.12;
    cb.radii[1] = 0.08;
    cb.radii[2] = 0.09;
    add(h, cb);
    MiyuraRigColliderDesc tc = prim(MIYURA_COLLIDER_TAPERED_CAPSULE, hips, MIYURA_RIG_COLLIDER_SOURCE_VRM);
    tc.p1[1] = 0.1;
    tc.radii[0] = 0.14;
    tc.radii[1] = 0.10;
    add(h, tc);
    MiyuraRigColliderDesc cc = prim(MIYURA_COLLIDER_CAPSULE, chest);
    cc.p1[1] = 0.1;
    cc.radii[0] = 0.13;
    cc.barrier_width = 0.01f;
    cc.barrier_stiffness = 0.5f;
    add(h, cc);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const MiyuraRigModelCounts mc = counts(h);
    // 5 natives; chest and hips fits replaced; slots: + world box + chest box (chest and hips slots already existed)
    CHECK_EQ(mc.collider_count, ncol0 + 5u - 2u);
    CHECK_EQ(mc.collider_slot_count, slots0 + 2u);
    const std::vector<MiyuraRigDiagCollider> v = diag(h);
    CHECK_EQ(v[0].source_kind, MIYURA_RIG_COLLIDER_SOURCE_WORLD);
    CHECK_EQ(v[0].bone_a, -1);
    CHECK_EQ(v[0].zone_layer_mask, MIYURA_RIG_ZONE_LAYER_ALL);
    CHECK_EQ(v[0].flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_DYNAMIC, 0u);
    CHECK_EQ(v[2].source_kind, MIYURA_RIG_COLLIDER_SOURCE_PMX);
    CHECK_EQ(v[3].source_kind, MIYURA_RIG_COLLIDER_SOURCE_VRM);
    CHECK(std::fabs(v[3].effective_radius - 0.14f) < 1e-6f);
    // push-out meets the plane and the turned box
    const int32_t rib_l = core_chain_of(h, "ribbon_L_00"), rib_r = core_chain_of(h, "ribbon_R_00");
    CHECK(rib_l >= 0 && rib_r >= 0);
    CHECK(hits(h, rib_r, 0u) > 0u);
    CHECK(hits(h, rib_l, 0u) + hits(h, rib_l, 1u) > 0u);
    CHECK(hits(h, rib_l, 1u) > 0u);
    // the core takes every kind and steps
    const std::vector<float> out = walk(h, 10);
    CHECK(all_finite(out));
}

TEST(r42_hot_update_with_offset_slots) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    MiyuraRigColliderDesc cb = prim(MIYURA_COLLIDER_OBB, static_cast<uint32_t>(h.human.chest), MIYURA_RIG_COLLIDER_SOURCE_PMX);
    set_frame(cb, 1, 0.4, 0.0, 0.05, 0.0);
    cb.radii[0] = cb.radii[1] = cb.radii[2] = 0.1;
    add(h, cb);
    MiyuraRigColliderDesc wb = prim(MIYURA_COLLIDER_OBB, MIYURA_RIG_BONE_NONE, MIYURA_RIG_COLLIDER_SOURCE_WORLD);
    set_frame(wb, 0, 0.7, 0.0, 0.3, 0.0);
    wb.radii[0] = wb.radii[1] = wb.radii[2] = 0.2;
    add(h, wb);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    MiyuraRigSession* s = nullptr;
    const std::vector<float> a = walk(h, 4, &s);
    CHECK(s != nullptr);
    CHECK_EQ(miyura_rig_load_presets(h.ctx, h.presets_json.data(), h.presets_json.size(), &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(s, h.ctx, &h.err), MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
    CHECK(same_bits(a, walk(h, 4)));
}

TEST(r42_turned_box_matches_swapped_extents) {
    // A box turned 90 degrees about Y (own slot) behaves like the unturned box with x / z half extents swapped (bone
    // slot or no slot), on a bone and in the world; both differ from a run without the box.
    auto run = [](bool world, bool turned) {
        hs::Harness h;
        CHECK(h.build(hs::make_human()));
        MiyuraRigColliderDesc b = world ? prim(MIYURA_COLLIDER_OBB, MIYURA_RIG_BONE_NONE, MIYURA_RIG_COLLIDER_SOURCE_WORLD)
                                        : prim(MIYURA_COLLIDER_OBB, static_cast<uint32_t>(h.human.chest));
        const double cy = world ? 1.20 : 0.0;  // chest rest origin is at y = 1.20
        set_frame(b, 1, turned ? 1.5707963267948966 : 0.0, 0.09, cy, 0.13);
        b.radii[0] = turned ? 0.02 : 0.06;
        b.radii[1] = 0.03;
        b.radii[2] = turned ? 0.06 : 0.02;
        add(h, b);
        CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
        const MiyuraRigModelCounts mc = counts(h);
        std::vector<float> out = walk(h, 12);
        out.push_back(static_cast<float>(mc.collider_slot_count));
        return out;
    };
    hs::Harness g;
    CHECK(g.build(hs::make_human()));
    const std::vector<float> none = walk(g, 12);
    for (bool world : {false, true}) {
        const std::vector<float> a = run(world, false), b = run(world, true);
        CHECK_EQ(a.size(), b.size());
        // the turned box has a slot of its own (on the chest it replaces the chest slot the deduped fit left free)
        CHECK_EQ(b.back(), a.back() + (world ? 1.0f : 0.0f));
        float worst = 0.0f;
        for (size_t i = 0; i + 1 < a.size() && i + 1 < b.size(); ++i) worst = std::fmax(worst, std::fabs(a[i] - b[i]));
        CHECK(worst < 1e-4f);
        CHECK(!same_bits(std::vector<float>(a.begin(), a.end() - 1), none));
    }
}

// At rest the rig measures a tapered capsule as the core does in motion, or the first step pushes what the build cleared.
TEST(tapered_capsule_at_rest_is_the_hull_of_its_end_spheres) {
    const double radii[][3] = {{0.08, 0.05, 0.40}, {0.10, 0.05, 0.12}, {0.03, 0.09, 0.20}, {0.10, 0.03, 0.05}, {0.03, 0.10, 0.05}};
    for (const double* t : radii) {
        miyura_rig::Collider c;
        c.kind = MIYURA_COLLIDER_TAPERED_CAPSULE;
        c.a = miyura_rig::v3(0.0, 0.0, 0.0);
        c.b = miyura_rig::v3(0.0, t[2], 0.0);
        c.radii = miyura_rig::v3(t[0], t[1], 0.0);
        double worst = 0.0;
        for (int i = 0; i < 40; ++i)
            for (int j = 0; j < 12; ++j) {
                const miyura_rig::V3 p = miyura_rig::v3(0.01 + 0.014 * j, -0.12 + (t[2] + 0.24) * i / 39.0, 0.02);
                double best = 1.0e9;
                for (int k = 0; k <= 4000; ++k) {
                    const double s = k / 4000.0;
                    best = std::min(best, miyura_rig::len3(p - miyura_rig::v3(0.0, s * t[2], 0.0)) - (t[0] + s * (t[1] - t[0])));
                }
                miyura_rig::V3 n;
                const double d = miyura_rig::collider_depth(c, p, 1.0, 0.01, n);
                worst = std::max(worst, std::fabs(d - (0.01 - best)));
                CHECK(std::fabs(miyura_rig::len3(n) - 1.0) < 1.0e-9);
            }
        if (worst > 1.0e-6) std::printf("  radii %g / %g over %g m: off by %.3f mm\n", t[0], t[1], t[2], worst * 1000.0);
        CHECK(worst <= 1.0e-6);
    }
}

TFW_MAIN()
