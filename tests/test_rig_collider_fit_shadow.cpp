// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"

namespace {

hs::Human base_human() {
    hs::HumanOptions o;
    o.anonymous = true;
    o.twintail = false;
    o.skirt = false;  // the chest ribbons stay: a model needs something to simulate
    return hs::make_human(o);
}

// core = hips, spine, chest, upper chest, neck, head, then per side: upper leg, lower leg, foot, arm bones
int upper_leg(const hs::Human& h, int side) { return h.core[static_cast<size_t>(6 + 6 * side)]; }
int lower_leg(const hs::Human& h, int side) { return h.core[static_cast<size_t>(7 + 6 * side)]; }
int foot(const hs::Human& h, int side) { return h.core[static_cast<size_t>(8 + 6 * side)]; }
int toes(const hs::Human& h, int side) { return foot(h, side) + 1; }  // added right after the foot

int add_like(hs::Rig& r, int parent, int like) {
    const size_t k = 3 * static_cast<size_t>(like);
    const float h[3] = {r.head[k], r.head[k + 1], r.head[k + 2]}, t[3] = {r.tail[k], r.tail[k + 1], r.tail[k + 2]};
    return r.add("", parent, h, t);
}
// a helper the model drives by a constraint: never a chain
void constrained(hs::Rig& r, int bone) {
    r.bone_flags.resize(static_cast<size_t>(bone) + 1u, 0u);
    r.bone_flags[static_cast<size_t>(bone)] = MIYURA_RIG_BONE_HAS_CONSTRAINT;
}
void move_skin(hs::Rig& r, int from, int to) {
    for (uint32_t& b : r.skin_bone)
        if (b == static_cast<uint32_t>(from)) b = static_cast<uint32_t>(to);
}

std::vector<MiyuraRigDiagCollider> colliders(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    for (auto& r : v) r.struct_size = sizeof r;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
MiyuraRigDiagCollider of_bone(const std::vector<MiyuraRigDiagCollider>& v, int bone) {
    for (const auto& c : v)
        if (c.bone_a == bone) return c;
    CHECK(false);
    return MiyuraRigDiagCollider{};
}
bool is_chain_root(hs::Harness& h, int bone) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) return true;
    }
    return false;
}

}  // namespace

TEST(shadow_leg_skin_counts_for_the_legs) {
    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    for (int s = 0; s < 2; ++s) {
        r.skin_ring(toes(hu, s), 0.02f);  // the body legs keep a little skin, so they stay the legs of the body
        const int ul = add_like(r, hu.hips, upper_leg(hu, s));
        const int ll = add_like(r, ul, lower_leg(hu, s));
        const int ft = add_like(r, ll, foot(hu, s));
        move_skin(r, upper_leg(hu, s), ul);
        move_skin(r, lower_leg(hu, s), ll);
        move_skin(r, foot(hu, s), ft);
        // a shin helper rooted at the ankle, skinning up to the knee
        const float x = r.head[3 * static_cast<size_t>(ft)];
        const int shin = r.add("", ll, x, 0.10f, 0.0f, x, 0.50f, 0.0f);
        r.skin_ring(shin, 0.05f);
        for (int b : {ul, ll, ft, shin}) constrained(r, b);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    const auto v = colliders(h);
    const MiyuraRigDiagCollider pelvis = of_bone(v, h.human.hips);
    CHECK(pelvis.fit_radius > 0.10f && pelvis.fit_radius < 0.14f);
    for (int s = 0; s < 2; ++s) {
        const MiyuraRigDiagCollider thigh = of_bone(v, upper_leg(h.human, s)), calf = of_bone(v, lower_leg(h.human, s));
        const MiyuraRigDiagCollider ft = of_bone(v, foot(h.human, s));
        CHECK_EQ(thigh.source_kind, MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT);
        CHECK(std::fabs(thigh.fit_radius - 0.07f) < 0.005f);
        CHECK_EQ(calf.source_kind, MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT);
        CHECK(std::fabs(calf.fit_radius - 0.05f) < 0.005f);
        CHECK_EQ(ft.source_kind, MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT);
        CHECK(ft.fit_radius < 0.07f);
    }
}

TEST(ornaments_on_the_pelvis_feed_no_collider) {
    hs::Harness plain;
    CHECK(plain.build(base_human()));
    const auto before = colliders(plain);

    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    const float down[3] = {0.0f, -1.0f, 0.0f}, back[3] = {0.0f, -0.6f, -0.8f};
    // a chain whose root sits exactly on the pelvis, with wide skin
    const float at_hips[3] = {0.0f, 0.95f, 0.0f};
    const std::vector<int> tail = hs::add_chain(r, "", hu.hips, at_hips, back, 0.08f, 4);
    r.skin_ring(tail[0], 0.30f, 1, 36);
    // a skirt's mounting bone on the pelvis: not simulated itself, but chains hang from it
    const int mount = r.add("", hu.hips, 0.0f, 0.95f, 0.0f, 0.0f, 0.93f, 0.0f);
    constrained(r, mount);
    r.skin_ring(mount, 0.30f, 1, 36);
    const float left[3] = {-0.2f, 0.93f, 0.0f}, right[3] = {0.2f, 0.93f, 0.0f};
    const std::vector<int> a = hs::add_chain(r, "", mount, left, down, 0.08f, 4);
    const std::vector<int> b = hs::add_chain(r, "", mount, right, down, 0.08f, 4);
    // and one mounted through a relay: the chains hang two levels below the bone on the pelvis
    const int upper = r.add("", hu.hips, 0.0f, 0.95f, 0.0f, 0.0f, 0.94f, 0.0f);
    const int relay = r.add("", upper, 0.0f, 0.94f, -0.02f, 0.0f, 0.93f, -0.02f);
    constrained(r, upper);
    constrained(r, relay);
    r.skin_ring(upper, 0.30f, 1, 36);
    const float rear[3] = {0.0f, 0.93f, -0.2f};
    const std::vector<int> c2 = hs::add_chain(r, "", relay, rear, down, 0.08f, 4);

    hs::Harness h;
    CHECK(h.build(hu));
    CHECK(is_chain_root(h, tail[0]));
    CHECK(is_chain_root(h, a[0]));
    CHECK(is_chain_root(h, b[0]));
    CHECK(is_chain_root(h, c2[0]));
    const auto after = colliders(h);
    CHECK_EQ(after.size(), before.size());
    for (const auto& c : before) CHECK(std::fabs(of_bone(after, c.bone_a).fit_radius - c.fit_radius) < 0.005f);
}

TEST(skirt_columns_beside_the_hip_joints_are_chains) {
    hs::Harness plain;
    CHECK(plain.build(base_human()));
    const auto before = colliders(plain);

    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    const float down[3] = {0.0f, -1.0f, 0.0f};
    std::vector<int> roots, copies;
    for (int s = 0; s < 2; ++s) {
        // hung on the pelvis right beside the hip joint and reaching far down, like a copy of the leg
        const float top[3] = {s == 0 ? -0.09f : 0.09f, 0.95f, 0.045f};
        const std::vector<int> col = hs::add_chain(r, "", hu.hips, top, down, 0.13f, 5);
        r.skin_ring(col[0], 0.25f);
        r.skin_ring(col[1], 0.25f);
        roots.push_back(col[0]);
        // a real copy runs along the leg and stays excluded
        const int ul = add_like(r, hu.hips, upper_leg(hu, s));
        const int ll = add_like(r, ul, lower_leg(hu, s));
        add_like(r, ll, foot(hu, s));
        r.skin_ring(ul, 0.02f);
        copies.push_back(ul);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    for (int b : roots) CHECK(is_chain_root(h, b));
    for (int b : copies) CHECK(!is_chain_root(h, b));
    const auto after = colliders(h);
    CHECK_EQ(after.size(), before.size());
    for (const auto& c : before) CHECK(std::fabs(of_bone(after, c.bone_a).fit_radius - c.fit_radius) < 0.005f);
}

TEST(hanging_excluded_branch_feeds_no_collider) {
    hs::Harness plain;
    CHECK(plain.build(base_human()));
    const auto before = colliders(plain);

    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    const float back[3] = {0.0f, 0.0f, -1.0f};
    for (int s = 0; s < 2; ++s) {
        r.skin_ring(toes(hu, s), 0.02f);
        // a long train below the foot: excluded with everything under a foot, but no toe
        const float top[3] = {r.head[3 * static_cast<size_t>(foot(hu, s))], 0.07f, 0.0f};
        const std::vector<int> train = hs::add_chain(r, "", foot(hu, s), top, back, 0.12f, 5);
        r.skin_ring(train[3], 0.20f, 3, 36);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    const auto after = colliders(h);
    for (int s = 0; s < 2; ++s) CHECK(of_bone(after, foot(h.human, s)).fit_radius < 0.07f);
    CHECK_EQ(after.size(), before.size());
}

TEST(wide_pelvis_capsule_lies_across_the_body) {
    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    // hips skin 0.17 half wide and 0.14 half deep: wider than deep, not flat enough for the chest rule
    for (size_t v = 0; v < r.skin_bone.size(); ++v)
        if (r.skin_bone[v] == static_cast<uint32_t>(hu.hips)) {
            r.skin_pos[3 * v] *= 1.3f;
            r.skin_pos[3 * v + 2] *= 1.1f;
        }
    hs::Harness h;
    CHECK(h.build(hu));
    const MiyuraRigDiagCollider pelvis = of_bone(colliders(h), h.human.hips);
    CHECK(std::fabs(pelvis.point_a[0] - pelvis.point_b[0]) > 0.12f);
    CHECK(std::fabs(pelvis.point_a[1] - pelvis.point_b[1]) < 0.001f);
    CHECK(pelvis.fit_radius < 0.14f);  // not the half width
}

TEST(garment_skinned_to_a_thigh_stays_within_the_leg_bound) {
    hs::Human hu = base_human();
    for (int s = 0; s < 2; ++s) hu.rig.skin_ring(upper_leg(hu, s), 0.20f);
    hs::Harness h;
    CHECK(h.build(hu));
    const auto v = colliders(h);
    for (int s = 0; s < 2; ++s) {
        const float fit = of_bone(v, upper_leg(h.human, s)).fit_radius;
        CHECK(fit > 0.10f && fit < 0.12f);  // 0.065 of the body height
    }
}

TEST(pelvis_capsule_stays_within_its_skin) {
    hs::Human hu = base_human();
    hu.rig.tail[3 * static_cast<size_t>(hu.hips) + 1] = 2.2f;  // past the top of the head
    hs::Harness h;
    CHECK(h.build(hu));
    const MiyuraRigDiagCollider pelvis = of_bone(colliders(h), h.human.hips);
    for (float y : {pelvis.point_a[1], pelvis.point_b[1]}) CHECK(y > 0.94f && y < 1.06f);
    CHECK(pelvis.fit_radius > 0.10f && pelvis.fit_radius < 0.14f);
}

TEST(foot_capsule_reaches_the_toes_and_never_points_up) {
    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    for (int s = 0; s < 2; ++s) {
        r.skin_ring(toes(hu, s), 0.02f);
        const size_t k = 3 * static_cast<size_t>(foot(hu, s));
        r.tail[k + 1] = 0.30f;
        r.tail[k + 2] = 0.0f;
        r.skin_ring(foot(hu, s), 0.05f);  // a boot shaft above the ankle
    }
    hs::Harness h;
    CHECK(h.build(hu));
    const auto v = colliders(h);
    for (int s = 0; s < 2; ++s) {
        const MiyuraRigDiagCollider ft = of_bone(v, foot(h.human, s));
        CHECK(ft.point_b[1] <= ft.point_a[1] + 1.0e-4f);
        // neither round end reaches under the lowest foot vertex (0.0217, on the toes) by more than the allowed dip
        CHECK(ft.point_b[1] - ft.fit_radius > 0.0217f - 0.01f);
        CHECK(ft.point_a[1] - ft.fit_radius > 0.0217f - 0.01f);
        CHECK(ft.point_b[2] > 0.12f);
        CHECK(ft.point_b[2] + ft.effective_radius > 0.18f);  // the toe tips
    }
}

TFW_MAIN()
