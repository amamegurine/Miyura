// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <vector>

#include "math/myr_sfmath.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

namespace {

// A hair chain of `bones` bones starting at head height and hanging at z = zc, which grazes the upper-chest collider.
hs::Human human_with_hair(float zc, int bones = 5) {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    o.skirt = false;
    hs::Human h = hs::make_human(o);
    const float root[3] = {0.0f, 1.68f, zc};
    const float down[3] = {0.0f, -1.0f, 0.0f};
    // a 2 cm strand mesh: the hair node radius follows the skin cross-section, here 20 mm as the preset root
    hs::add_chain(h.rig, "probe_hair", h.head_bone, root, down, 0.05f, bones, false, 0.02f);
    return h;
}

std::vector<MiyuraRigDiagPushout> pushouts(hs::Harness& h) {
    uint32_t n = 0;
    miyura_rig_get_diag_pushouts(h.ctx, nullptr, 0, &n);
    std::vector<MiyuraRigDiagPushout> v(n);
    miyura_rig_get_diag_pushouts(h.ctx, v.data(), n, &n);
    return v;
}

std::vector<MiyuraRigDiagColliderAdjust> adjusts(hs::Harness& h) {
    uint32_t n = 0;
    miyura_rig_get_diag_collider_adjusts(h.ctx, nullptr, 0, &n);
    std::vector<MiyuraRigDiagColliderAdjust> v(n);
    miyura_rig_get_diag_collider_adjusts(h.ctx, v.data(), n, &n);
    return v;
}

float len3f(const float v[3]) { return miyura::sqrt_f32(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

}  // namespace

TEST(root_node_is_never_pushed) {
    hs::Harness h;
    CHECK(h.build(human_with_hair(-0.10f)));  // deep penetration downstream
    if (h.status != MIYURA_RIG_OK) return;
    const std::vector<MiyuraRigDiagPushout> rows = pushouts(h);
    uint32_t pinned = 0;
    for (const MiyuraRigDiagPushout& r : rows)
        if (r.node_index == 0 && r.body_kind == 0u) {
            ++pinned;
            CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_ROOT_PINNED_SKIPPED) != 0u);
            CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED) == 0u);
            CHECK(len3f(r.pushout_delta) == 0.0f);
        }
    CHECK_EQ(pinned, 1u);
}

TEST(mild_penetration_is_pushed_with_clearance_and_keeps_bone_length) {
    hs::Harness h;
    CHECK(h.build(human_with_hair(-0.159f)));
    CHECK(h.make_session());
    if (!h.sess) return;
    const std::vector<MiyuraRigDiagPushout> rows = pushouts(h);
    uint32_t pushed = 0;
    for (const MiyuraRigDiagPushout& r : rows) {
        if (!(r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED)) continue;
        ++pushed;
        CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_CAP_CLAMPED) == 0u);
        CHECK(r.raw_penetration_m > 0.0f);
        CHECK(r.cap_limit_m > 0.0f && r.cap_limit_m <= 0.015f + 1.0e-6f);
        // delta = d_pen + 0.002 for the node itself; the re-projection to the bone length only adds a little
        CHECK(len3f(r.pushout_delta) >= r.raw_penetration_m);
        CHECK(len3f(r.pushout_delta) <= r.cap_limit_m + 0.01f);
    }
    CHECK(pushed >= 1u);

    // the output at reset carries the pushed rest pose: every bone keeps its length and the pushed chain turns (
    // the push-out shows as a rotation, so each bone still aims at its next node)
    std::vector<float> in = h.human.rig.pose();
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
    std::vector<MiyuraRigOutputBone> ob(nout);
    size_t need = 0;
    miyura_rig_session_get_output_bones(h.sess, ob.data(), ob.size(), &need);
    bool moved = false;
    for (uint32_t i = 0; i < nout; ++i) {
        const int bone = static_cast<int>(ob[i].bone);
        if (h.human.rig.names[static_cast<size_t>(bone)].rfind("probe_hair", 0) != 0 || ob[i].node_index == 0) continue;
        const float l = len3f(&p[static_cast<size_t>(i) * 3u]);
        CHECK(l > 0.0499f && l < 0.0501f);
        if (q[static_cast<size_t>(i) * 4u] < 0.99999f) moved = true;  // wxyz: w below 1 = a rotation
    }
    CHECK(moved);  // the chain no longer hangs straight down
}

// Hair rest clearance: a strand lying on the back of the head at rest narrows the fitted head capsule for itself
// (not below 0.80x) instead of being lifted off the scalp, so the reset output is the modelled rest pose.
TEST(hair_on_the_head_narrows_the_head_instead_of_lifting_the_strand) {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float root[3] = {0.0f, 1.74f, -0.105f}, down[3] = {0.0f, -1.0f, 0.0f};
    hs::add_chain(hu.rig, "probe_hair", hu.head_bone, root, down, 0.04f, 2, false, 0.02f);  // stays above the trunk
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK(h.make_session());
    if (!h.sess) return;
    uint32_t tightened = 0;
    for (const MiyuraRigDiagPushout& r : pushouts(h)) {
        if (r.body_kind != 0u || r.node_index == 0u) continue;
        CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED) == 0u);
        CHECK(len3f(r.pushout_delta) == 0.0f);
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED) {
            ++tightened;
            CHECK(r.raw_penetration_m > 0.0f);
        }
    }
    CHECK(tightened >= 1u);
    uint32_t nc = 0;
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &nc);
    std::vector<MiyuraRigDiagCollider> cols(nc);
    miyura_rig_get_diag_colliders(h.ctx, cols.data(), nc, &nc);
    uint32_t narrowed = 0;
    for (const MiyuraRigDiagColliderAdjust& a : adjusts(h)) {
        if (a.filter_status != MIYURA_RIG_FILTER_TIGHTENED) continue;
        const MiyuraRigDiagCollider& c = cols[a.collider_index];
        CHECK_EQ(c.bone_a, hu.head_bone);  // only the head: the trunk and the arms keep their size
        CHECK(a.tightened_radius >= 0.80f * c.effective_radius - 1.0e-5f);
        CHECK(a.tightened_radius < c.effective_radius);
        ++narrowed;
    }
    CHECK_EQ(narrowed, 1u);
    std::vector<float> in = h.human.rig.pose();
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
    std::vector<MiyuraRigOutputBone> ob(nout);
    size_t need = 0;
    miyura_rig_session_get_output_bones(h.sess, ob.data(), ob.size(), &need);
    uint32_t seen = 0;
    for (uint32_t i = 0; i < nout; ++i) {
        if (h.human.rig.names[static_cast<size_t>(ob[i].bone)].rfind("probe_hair", 0) != 0) continue;
        ++seen;
        CHECK(q[static_cast<size_t>(i) * 4u] > 0.99999f);  // hangs as modelled
    }
    CHECK_EQ(seen, 2u);
}

TEST(deep_penetration_is_capped_then_tightened_not_below_080) {
    hs::Harness h;
    CHECK(h.build(human_with_hair(-0.125f)));
    if (h.status != MIYURA_RIG_OK) return;
    const std::vector<MiyuraRigDiagPushout> rows = pushouts(h);
    bool clamped = false, tightened = false;
    for (const MiyuraRigDiagPushout& r : rows) {
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_CAP_CLAMPED) clamped = true;
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED) tightened = true;
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED) CHECK(len3f(r.pushout_delta) <= 0.015f + 0.01f);
    }
    CHECK(clamped);
    CHECK(tightened);

    uint32_t nc = 0;
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &nc);
    std::vector<MiyuraRigDiagCollider> cols(nc);
    miyura_rig_get_diag_colliders(h.ctx, cols.data(), nc, &nc);
    uint32_t tight_rows = 0;
    for (const MiyuraRigDiagColliderAdjust& a : adjusts(h)) {
        if (a.filter_status != MIYURA_RIG_FILTER_TIGHTENED && a.filter_status != MIYURA_RIG_FILTER_NODES_EXCLUDED) continue;
        if (a.tightened_radius >= cols[a.collider_index].effective_radius - 1.0e-6f) continue;
        ++tight_rows;
        CHECK(a.tightened_radius >= 0.80f * cols[a.collider_index].effective_radius - 1.0e-5f);
    }
    CHECK(tight_rows >= 1u);
}

TEST(buried_nodes_are_excluded_and_the_simulation_stays_finite) {
    hs::Harness h;
    CHECK(h.build(human_with_hair(-0.06f)));
    CHECK(h.make_session());
    if (!h.sess) return;
    bool buried = false;
    for (const MiyuraRigDiagPushout& r : pushouts(h))
        if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_DISABLED_FULLY_BURIED) {
            buried = true;
            CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_PARTIAL_NODE_EXCLUDED) != 0u);
        }
    CHECK(buried);
    bool excluded = false;
    for (const MiyuraRigDiagColliderAdjust& a : adjusts(h))
        if (a.filter_status == MIYURA_RIG_FILTER_NODES_EXCLUDED) {
            excluded = true;
            CHECK(a.node_exclude_mask != 0ull);
        }
    CHECK(excluded);

    std::vector<float> in = h.human.rig.pose();
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    for (int f = 0; f < 60; ++f) {
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        so.flags = 0u;
        so.frame_index = static_cast<uint64_t>(f + 1);
    }
    for (float v : q) CHECK(v == v && v - v == 0.0f);
    for (float v : p) CHECK(v == v && v - v == 0.0f);
}

TEST(disable_pushout_build_flag_leaves_rest_untouched) {
    hs::Harness h;
    CHECK(h.build(human_with_hair(-0.125f), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT));
    if (h.status != MIYURA_RIG_OK) return;
    for (const MiyuraRigDiagPushout& r : pushouts(h)) {
        CHECK((r.flags & (MIYURA_RIG_PUSHOUT_FLAG_PUSHED | MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED)) == 0u);
        CHECK(len3f(r.pushout_delta) == 0.0f);
    }
    for (const MiyuraRigDiagColliderAdjust& a : adjusts(h)) CHECK(a.filter_status != MIYURA_RIG_FILTER_TIGHTENED);
}

TEST(sheet_rows_are_pushed_but_row_zero_is_not) {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    o.skirt_radius = 0.125f;  // waist ring inside the hips collider
    hs::Harness h;
    CHECK(h.build(hs::make_human(o)));
    if (h.status != MIYURA_RIG_OK) return;
    uint32_t sheet_pushed = 0, sheet_pinned = 0;
    for (const MiyuraRigDiagPushout& r : pushouts(h)) {
        if (r.body_kind != 1u) continue;
        const uint32_t row = r.node_index / 12u;
        if (row == 0) {
            CHECK((r.flags & MIYURA_RIG_PUSHOUT_FLAG_ROOT_PINNED_SKIPPED) != 0u);
            ++sheet_pinned;
        } else if (r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED) {
            ++sheet_pushed;
        }
    }
    CHECK_EQ(sheet_pinned, 12u);
    CHECK(sheet_pushed > 0u);
}

// ---- the authored shape holds at rest

namespace {

// Nodes of the chain that starts at bone `root`, on the first frame and after `frames` still ones.
bool settle(hs::Harness& h, const char* root, int frames, std::vector<float>& first, std::vector<float>& last) {
    if (!h.make_session()) return false;
    uint32_t n = 0, chain = 0xFFFFFFFFu;
    miyura_rig_get_chain_count(h.ctx, &n);
    for (uint32_t i = 0; i < n; ++i) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        if (miyura_rig_get_chain_info(h.ctx, i, &ci) == MIYURA_RIG_OK && h.human.rig.names[ci.root_bone] == root) chain = i;
    }
    if (chain == 0xFFFFFFFFu) return false;
    const std::vector<float> in = h.human.rig.pose();
    std::vector<float> q(static_cast<size_t>(h.output_count()) * 4u);
    for (int f = 0; f < frames; ++f) {
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        if (miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), nullptr, &h.err) != MIYURA_RIG_OK) return false;
        std::vector<float>& out = f == 0 ? first : last;
        uint32_t k = 0;
        out.assign(64u * 3u, 0.0f);
        if (miyura_rig_session_get_chain_nodes(h.sess, chain, out.data(), 64u, &k) != MIYURA_RIG_OK) return false;
        out.resize(static_cast<size_t>(k) * 3u);
    }
    return true;
}

// Distance of node i from its authored place on a straight chain.
float off_rest(const std::vector<float>& p, size_t i, const float root[3], const float dir[3], float len) {
    float d[3];
    for (size_t k = 0; k < 3; ++k) d[k] = p[i * 3 + k] - (root[k] + dir[k] * len * static_cast<float>(i));
    return len3f(d);
}

}  // namespace

TEST(gravity_does_not_bend_the_authored_shape) {
    // one loop of a hair bow: five bones standing out sideways from the head, 20 cm long
    hs::HumanOptions o;
    o.twintail = o.ribbons = o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float root[3] = {0.15f, 1.75f, 0.0f}, side[3] = {1.0f, 0.0f, 0.0f};
    hs::add_chain(hu.rig, "ribbon_loop", hu.head_bone, root, side, 0.04f, 5);
    hs::Harness h;
    CHECK(h.build(hu));
    std::vector<float> a, b;
    CHECK(settle(h, "ribbon_loop_00", 240, a, b));
    if (b.size() < 15u) return;
    const size_t tip = b.size() / 3 - 1;
    CHECK(off_rest(b, tip, root, side, 0.04f) < 0.05f * 0.2f);  // within 5 % of the length
    CHECK(b[tip * 3 + 1] < a[tip * 3 + 1] - 0.001f);            // and it still has weight
}

TEST(a_mostly_buried_chain_ignores_the_collider) {
    // a bow tail at the throat, inside the capsule fitted to the chest
    hs::HumanOptions o;
    o.twintail = o.ribbons = o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float root[3] = {0.0f, 1.32f, 0.03f}, down[3] = {0.0f, -0.97f, 0.24f};
    hs::add_chain(hu.rig, "ribbon_bow", hu.chest, root, down, 0.015f, 8);
    hs::Harness h;
    CHECK(h.build(hu));
    std::vector<float> a, b;
    CHECK(settle(h, "ribbon_bow_00", 240, a, b));
    CHECK(b.size() >= 24u);
    for (size_t i = 0; i < b.size() / 3; ++i) CHECK(off_rest(b, i, root, down, 0.015f) < 0.012f);
}

// A tube skirt so narrow that the columns at the sides lie inside the thighs: only those columns let the thigh through.
// (gave the whole ring the exclusion and the smaller radius of its worst node.)
TEST(a_buried_skirt_column_does_not_switch_the_ring_off) {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    o.skirt_radius = 0.115f;
    const hs::Human hu = hs::make_human(o);
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK(h.make_session());
    if (!h.sess) return;
    const miyura_rig::BuiltModel& m = h.ctx->c.model;
    CHECK_EQ(m.core_sheets.size(), 1u);
    if (m.core_sheets.size() != 1u) return;
    const MiyuraSheetDesc& s = m.core_sheets[0];
    std::vector<uint32_t> excluded(s.col_count, 0u);
    for (uint32_t k = 0; k < s.collider_override_count; ++k) {
        const MiyuraColliderOverride& ov = s.collider_overrides[k];
        CHECK((ov.flags & MIYURA_COLL_OVR_COLUMN) != 0u);
        if (ov.node_exclude_mask != 0u) excluded[ov.column] = 1u;
    }
    uint32_t n = 0;
    std::vector<uint32_t> buried(s.col_count, 0u);
    for (const MiyuraRigDiagPushout& r : pushouts(h))
        if (r.body_kind == 1u && (r.flags & MIYURA_RIG_PUSHOUT_FLAG_PARTIAL_NODE_EXCLUDED)) buried[r.node_index % s.col_count] = 1u;
    for (uint32_t c = 0; c < s.col_count; ++c) {
        n += excluded[c];
        CHECK_EQ(excluded[c], buried[c]);
    }
    CHECK(n >= 2u && n <= s.col_count / 2u);
    // columns 3 (front) and 9 (back) lie clear of both legs and keep every collider at its full radius
    for (uint32_t k = 0; k < s.collider_override_count; ++k) CHECK(s.collider_overrides[k].column % 6u != 3u);

    // nothing jumps on the first frame of the rest pose
    const std::vector<float> in = h.human.rig.pose();
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u), q0;
    float jump = 0.0f;
    for (uint32_t f = 0; f < 2u; ++f) {
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0u ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        if (f == 0u) q0 = q;
    }
    for (size_t i = 0; i < q.size(); i += 4u) {
        float d = 0.0f;
        for (size_t e = 0; e < 4u; ++e) d += q[i + e] * q0[i + e];
        jump = std::max(jump, 1.0f - std::fabs(d));
    }
    CHECK(jump < 2.0e-3f);  // under 7 degrees
}

TFW_MAIN()
