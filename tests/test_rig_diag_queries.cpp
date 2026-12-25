// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

hs::Human full_human() {
    hs::HumanOptions o;
    o.ribbon_bones = 2;  // short ribbons: 3 nodes, 0.10 m, never reach the forearm zone
    return hs::make_human(o);
}

}  // namespace

TEST(diag_struct_sizes) {
    CHECK_EQ(sizeof(MiyuraRigDiagCollider), 64u);
    CHECK_EQ(sizeof(MiyuraRigDiagPushout), 48u);
    CHECK_EQ(sizeof(MiyuraRigDiagColliderAdjust), 48u);
    CHECK_EQ(alignof(MiyuraRigDiagColliderAdjust), 8u);
}

TEST(diag_colliders_zone_counts) {
    hs::Harness h;
    CHECK(h.build(full_human()));
    if (!h.ctx || h.status != MIYURA_RIG_OK) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof(mc);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.collider_count, 18u);
    CHECK_EQ(mc.diag_collider_count, 18u);

    uint32_t need = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &need), MIYURA_RIG_OK);
    CHECK_EQ(need, 18u);
    std::vector<MiyuraRigDiagCollider> rows(need);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, rows.data(), need, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, 18u);
    if (n != 18u)
        for (const MiyuraRigDiagCollider& r : rows)
            std::printf("  collider %u bone %d (%s) zone %u\n", r.collider_index, r.bone_a,
                        h.human.rig.names[static_cast<size_t>(r.bone_a)].c_str(), r.zone_layer_mask);
    for (int b : h.human.core) {
        bool have = false;
        for (const MiyuraRigDiagCollider& r : rows)
            if (r.bone_a == b) have = true;
        if (!have) std::printf("  missing collider on bone %d (%s)\n", b, h.human.rig.names[static_cast<size_t>(b)].c_str());
    }
    uint32_t zone_count[4] = {0, 0, 0, 0};
    for (const MiyuraRigDiagCollider& r : rows) {
        CHECK_EQ(r.struct_size, 64u);
        CHECK(r.effective_radius > r.fit_radius);
        CHECK(r.fit_radius > 0.0f);
        CHECK((r.flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_DYNAMIC) != 0u);
        for (int z = 0; z < 4; ++z)
            if (r.zone_layer_mask == (1u << z)) ++zone_count[z];
        const bool arm = r.zone_layer_mask == MIYURA_RIG_ZONE_LAYER_UPPER_ARM || r.zone_layer_mask == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND;
        CHECK_EQ((r.flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_SWEPT_CCD) != 0u, arm);
        CHECK_EQ(r.source_kind, MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT);
    }
    CHECK_EQ(zone_count[0], 1u);   // head
    CHECK_EQ(zone_count[1], 11u);  // hips .. neck, legs
    CHECK_EQ(zone_count[2], 2u);   // upper arms
    CHECK_EQ(zone_count[3], 4u);   // forearms + hands

    // too small a buffer reports the needed count and writes what fits
    std::vector<MiyuraRigDiagCollider> small(5);
    n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, small.data(), 5, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(n, 18u);
    CHECK_EQ(small[4].struct_size, 64u);
}

namespace {
std::vector<MiyuraRigDiagCollider> diag_rows(MiyuraRigContext* ctx) {
    uint32_t need = 0;
    miyura_rig_get_diag_colliders(ctx, nullptr, 0, &need);
    std::vector<MiyuraRigDiagCollider> rows(need);
    uint32_t n = 0;
    miyura_rig_get_diag_colliders(ctx, rows.data(), need, &n);
    return rows;
}
}  // namespace

TEST(arm_drape_reaching_past_the_hand_is_a_chain_and_fingers_stay_body) {
    // A drape on the upper arm (hanfu pibo) reaches farther than the hand: the arm walk must still follow the hand, so the
    // drape becomes a chain, the fingers stay excluded and the drape gets no body colliders.
    hs::HumanOptions o;
    o.ribbon_bones = 2;
    o.arm_drape = true;
    const hs::Human hu = hs::make_human(o);
    hs::Harness h;
    CHECK(h.build(hu));
    if (!h.ctx || h.status != MIYURA_RIG_OK) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.collider_count, 18u);
    uint32_t n = 0;
    miyura_rig_get_chain_count(h.ctx, &n);
    bool drape = false;
    for (uint32_t i = 0; i < n; ++i) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        miyura_rig_get_chain_info(h.ctx, i, &ci);
        const std::string& root = hu.rig.names[ci.root_bone];
        CHECK(root.find("finger") == std::string::npos);
        if (static_cast<int>(ci.root_bone) == hu.drape[0]) {
            drape = true;
            CHECK_EQ(ci.skip_reason, MIYURA_RIG_SKIP_NONE);
            CHECK_EQ(ci.anchor_bone, hu.upper_arm_l);
        }
    }
    CHECK(drape);
    for (const MiyuraRigDiagCollider& r : diag_rows(h.ctx))
        for (int b : hu.drape) CHECK(r.bone_a != b);
}

TEST(collider_overrides_adjust_disable_and_restore_across_rebuilds) {
    // Per-collider radius / margin / disable, kept by the context for every later build.
    CHECK_EQ(sizeof(MiyuraRigColliderOverride), 32u);
    hs::Harness h;
    CHECK(h.build(full_human()));
    if (!h.ctx || h.status != MIYURA_RIG_OK) return;
    const std::vector<MiyuraRigDiagCollider> base = diag_rows(h.ctx);
    CHECK_EQ(base.size(), 18u);
    const MiyuraRigDiagCollider& a = base[0];
    const MiyuraRigDiagCollider& d = base[5];
    MiyuraRigColliderOverride o{};
    o.struct_size = sizeof o;
    o.bone_a = a.bone_a;
    o.bone_b = a.bone_b;
    o.zone_layer_mask = a.zone_layer_mask;
    o.flags = MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS | MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN;
    o.radius = 0.123f;
    o.margin = 0.0f;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &o), MIYURA_RIG_OK);
    MiyuraRigColliderOverride off = o;
    off.bone_a = d.bone_a;
    off.bone_b = d.bone_b;
    off.zone_layer_mask = d.zone_layer_mask;
    off.flags = MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &off), MIYURA_RIG_OK);
    MiyuraRigError err{};
    err.struct_size = sizeof err;
    for (int pass = 0; pass < 2; ++pass) {  // the overrides survive a second build
        CHECK_EQ(miyura_rig_build_model(h.ctx, nullptr, &err), MIYURA_RIG_OK);
        const std::vector<MiyuraRigDiagCollider> rows = diag_rows(h.ctx);
        CHECK_EQ(rows.size(), 17u);
        bool found = false;
        for (const MiyuraRigDiagCollider& r : rows) {
            CHECK(!(r.bone_a == d.bone_a && r.bone_b == d.bone_b && r.zone_layer_mask == d.zone_layer_mask));
            if (r.bone_a == a.bone_a && r.bone_b == a.bone_b && r.zone_layer_mask == a.zone_layer_mask) {
                found = true;
                CHECK(r.fit_radius == 0.123f && r.effective_radius == 0.123f && r.inflation_margin == 0.0f);
                CHECK((r.flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_OVERRIDDEN) != 0u);
            } else {
                CHECK((r.flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_OVERRIDDEN) == 0u);
            }
        }
        CHECK(found);
    }
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.collider_count, 17u);
    // read back
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_collider_overrides(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, 2u);
    std::vector<MiyuraRigColliderOverride> got(n);
    CHECK_EQ(miyura_rig_get_collider_overrides(h.ctx, got.data(), n, &n), MIYURA_RIG_OK);
    CHECK(got[0].radius == 0.123f && got[0].flags == o.flags && got[1].flags == MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE);
    // invalid arguments
    MiyuraRigColliderOverride bad = o;
    bad.zone_layer_mask = 3u;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &bad), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = o;
    bad.radius = -1.0f;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &bad), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    bad = o;
    bad.flags = 0x10u;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &bad), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // flags 0 restores auto-fit for one collider; clear drops the rest
    off.flags = 0u;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &off), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_build_model(h.ctx, nullptr, &err), MIYURA_RIG_OK);
    CHECK_EQ(diag_rows(h.ctx).size(), 18u);
    CHECK_EQ(miyura_rig_clear_collider_overrides(h.ctx), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_build_model(h.ctx, nullptr, &err), MIYURA_RIG_OK);
    const std::vector<MiyuraRigDiagCollider> back = diag_rows(h.ctx);
    CHECK_EQ(back.size(), 18u);
    for (size_t i = 0; i < back.size() && i < base.size(); ++i)
        CHECK(back[i].effective_radius == base[i].effective_radius && back[i].flags == base[i].flags);
}

TEST(diag_pushout_rows_cover_every_node) {
    hs::Harness h;
    CHECK(h.build(full_human()));
    if (!h.ctx || h.status != MIYURA_RIG_OK) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof(mc);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.diag_pushout_count, mc.total_chain_nodes + mc.total_sheet_nodes);
    std::vector<MiyuraRigDiagPushout> rows(mc.diag_pushout_count);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, rows.data(), static_cast<uint32_t>(rows.size()), &n), MIYURA_RIG_OK);
    CHECK_EQ(n, mc.diag_pushout_count);
    uint32_t pinned = 0;
    for (const MiyuraRigDiagPushout& r : rows) {
        CHECK_EQ(r.struct_size, 48u);
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_ROOT_PINNED_SKIPPED) {
            ++pinned;
            CHECK(r.pushout_delta[0] == 0.0f && r.pushout_delta[1] == 0.0f && r.pushout_delta[2] == 0.0f);
        } else {
            CHECK(r.cap_limit_m > 0.0f);
            CHECK(r.cap_limit_m <= 0.015f + 1.0e-6f);
        }
    }
    // one pinned row per chain, one pinned row per sheet column
    CHECK_EQ(pinned, mc.chain_count + 12u * mc.sheet_count);
}

TEST(diag_adjust_table_is_body_by_collider) {
    hs::Harness h;
    CHECK(h.build(full_human()));
    if (!h.ctx || h.status != MIYURA_RIG_OK) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof(mc);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.diag_adjust_count, (mc.chain_count + mc.sheet_count) * mc.collider_count);
    std::vector<MiyuraRigDiagColliderAdjust> rows(mc.diag_adjust_count);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_collider_adjusts(h.ctx, rows.data(), static_cast<uint32_t>(rows.size()), &n), MIYURA_RIG_OK);
    CHECK_EQ(n, mc.diag_adjust_count);
    uint32_t masked = 0;
    for (const MiyuraRigDiagColliderAdjust& r : rows) {
        CHECK_EQ(r.struct_size, 48u);
        CHECK(r.tightened_radius <= r.fit_radius + 0.03f);
        if (r.filter_status == MIYURA_RIG_FILTER_LAYER_MASKED) {
            ++masked;
            CHECK((r.body_layer_mask & r.zone_layer_mask) == 0u);
        }
    }
    CHECK(masked > 0u);  // pendants and short ribbons skip the forearm zone
}

TEST(diag_cloth_debug_mesh_is_in_host_frame) {
    hs::Harness h;
    CHECK(h.build(full_human()));
    CHECK(h.make_session());
    if (!h.sess) return;
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof(si);
    CHECK_EQ(miyura_rig_session_query_info(h.sess, &si), MIYURA_RIG_OK);
    CHECK_EQ(si.sheet_count, 1u);
    std::vector<float> in = h.human.rig.pose();
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), nullptr, &h.err), MIYURA_RIG_OK);

    uint32_t np = 0, ne = 0;
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(h.sess, 0, nullptr, 0, &np, nullptr, 0, &ne), MIYURA_RIG_OK);
    CHECK_EQ(np, 120u);  // 12 columns subdivided to 24, 5 rows
    CHECK(ne > 0u);
    std::vector<MiyuraSheetDebugParticle> ps(np);
    std::vector<MiyuraSheetDebugEdge> es(ne);
    for (MiyuraSheetDebugParticle& p : ps) p.struct_size = sizeof(p);
    for (MiyuraSheetDebugEdge& e : es) e.struct_size = sizeof(e);
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(h.sess, 0, ps.data(), np, &np, es.data(), ne, &ne), MIYURA_RIG_OK);
    float ymin = 1.0e9f, ymax = -1.0e9f;
    for (const MiyuraSheetDebugParticle& p : ps) {
        ymin = p.pos[1] < ymin ? p.pos[1] : ymin;
        ymax = p.pos[1] > ymax ? p.pos[1] : ymax;
    }
    CHECK(ymax > 0.85f && ymax < 1.0f);  // skirt waist sits at hip height, in metres
    CHECK(ymin > 0.30f && ymin < ymax);
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(h.sess, 3, nullptr, 0, &np, nullptr, 0, &ne), MIYURA_RIG_ERR_NOT_FOUND);
}

TFW_MAIN()
