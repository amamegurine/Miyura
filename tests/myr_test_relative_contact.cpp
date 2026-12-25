// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kN = 8u;
constexpr float kSeg = 0.06f;

Mat4 turned(float yaw, float x) {  // about +Y, then moved along x
    Mat4 m = mat_translate(x, 0.0f, 0.0f);
    m.m[0] = m.m[10] = std::cos(yaw);
    m.m[2] = std::sin(yaw);
    m.m[8] = -std::sin(yaw);
    return m;
}

struct Case {
    bool on = false;
    float mu = 0.2f;
    float inertia = 0.6f;
    float speed = 1.0f;     // m/s along x
    float turn = 0.0f;      // rad/s about y
    float back = 0.0f;      // m/s along -z, away from the chain
    bool capsule = false;   // a trunk instead of a flat wall
    float press = 30.0f;    // m/s^2 towards the wall
    uint32_t frames = 240u;
};

// A spring chain hanging in front of a body (wall z = 0.138 or trunk of radius 0.142, chain root at z = 0.15), both moved by
// one transform. Returns the node positions in the body frame at the last frame.
std::vector<float> hang(const Case& k) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(kN, kSeg);
    MiyuraChainDesc& ch = mb.chains[c];
    ch.solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | (k.on ? MIYURA_CHAIN_FLAG_RELATIVE_CONTACT : 0u);
    ch.collision_layer_mask = 1u;
    ch.stiffness_rate = 24.0f;
    ch.damping_rate = 43.2f;
    ch.gravity_scale = 0.55f;
    ch.root_linear_inertia_scale = k.inertia;
    ch.root_angular_inertia_scale = k.inertia;
    for (uint32_t i = 0; i < kN; ++i) mb.nodes[c][i].radius = 0.01f;
    mb.nodes[c][0].rest_local_pos[2] = 0.15f;
    MiyuraColliderDesc w{};
    w.struct_size = sizeof w;
    w.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
    w.layer_mask = 1u;
    w.transform_slot = 0;
    w.surface_friction = k.mu;
    if (k.capsule) {
        w.kind = MIYURA_COLLIDER_CAPSULE;
        w.p0[1] = 0.2f;
        w.p1[1] = -0.8f;
        w.radii[0] = w.radii[1] = w.radii[2] = 0.142f;
    } else {
        w.kind = MIYURA_COLLIDER_HALF_SPACE_PLANE;
        w.p0[2] = 0.138f;
        w.p1[2] = 1.0f;
        mb.desc.gravity_mps2[2] = -k.press;  // lean on the wall
    }
    mb.colliders.push_back(w);
    mb.desc.collider_transform_slot_count = 1u;
    mb.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    std::vector<float> out;
    if (!inst) return out;
    OutputBuffer ob(kN);
    Mat4 body{};
    for (uint32_t f = 0; f <= k.frames; ++f) {
        const float t = static_cast<float>(f) / 60.0f;
        body = turned(k.turn * t, k.speed * t);
        body.m[11] = -k.back * t;
        FrameBuilder fb(1u, 1u);
        fb.roots[0] = body;
        fb.coll_mats[0] = body;
        fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    for (uint32_t i = 0; i < kN; ++i) {
        float p[3];
        ob.node_pos(i, p);
        const float d[3] = {p[0] - body.m[3], p[1] - body.m[7], p[2] - body.m[11]};
        for (int a = 0; a < 3; ++a) out.push_back(body.m[a] * d[0] + body.m[4 + a] * d[1] + body.m[8 + a] * d[2]);
    }
    miyura_destroy(inst);
    return out;
}

// Largest distance in mm of the tip from where it hangs without friction.
float off_by(Case k) {
    const std::vector<float> a = hang(k);
    k.mu = 0.0f;
    const std::vector<float> b = hang(k);
    if (a.size() != b.size() || a.empty()) return 1.0e9f;
    const size_t t = a.size() - 3u;
    return 1000.0f * std::sqrt((a[t] - b[t]) * (a[t] - b[t]) + (a[t + 1] - b[t + 1]) * (a[t + 1] - b[t + 1]) +
                               (a[t + 2] - b[t + 2]) * (a[t + 2] - b[t + 2]));
}

}  // namespace

TEST(a_chain_on_a_moving_wall_is_not_left_behind) {
    for (float inertia : {1.0f, 0.6f, 0.0f}) {
        Case k;
        k.inertia = inertia;
        const float before = off_by(k);
        k.on = true;
        const float after = off_by(k);
        std::printf("  inertia %.1f: friction moves the tip %.1f mm -> %.2f mm\n", static_cast<double>(inertia),
                    static_cast<double>(before), static_cast<double>(after));
        CHECK(after < 0.5f);
        if (inertia > 0.5f) CHECK(before > 50.0f);
    }
}

TEST(a_turning_trunk_carries_the_chain_with_its_rotation) {
    Case k;
    k.capsule = true;
    k.speed = 0.0f;
    k.turn = 6.2831853f;
    const float before = off_by(k);
    k.on = true;
    const float after = off_by(k);
    std::printf("  360 deg/s: %.1f mm -> %.1f mm\n", static_cast<double>(before), static_cast<double>(after));
    CHECK(before > 15.0f);
    CHECK(after < 0.35f * before);
}

TEST(a_chain_follows_a_wall_that_draws_back) {
    Case k;
    k.speed = 0.0f;
    k.back = 2.0f;
    k.press = 2.0f;
    k.mu = 0.0f;
    k.inertia = 1.0f;
    const std::vector<float> still = [&] { Case s = k; s.back = 0.0f; return hang(s); }();
    const std::vector<float> off = hang(k);
    k.on = true;
    const std::vector<float> on = hang(k);
    const size_t z = still.size() - 1u;
    std::printf("  tip in front of its resting place: %.2f mm -> %.2f mm\n", static_cast<double>(1000.0f * (off[z] - still[z])),
                static_cast<double>(1000.0f * (on[z] - still[z])));
    CHECK(std::fabs(on[z] - still[z]) < 0.002f);
    CHECK(std::fabs(on[z] - still[z]) <= std::fabs(off[z] - still[z]) + 1.0e-6f);
}

TEST(a_still_collider_gives_the_same_bits) {
    for (bool capsule : {false, true}) {
        Case k;
        k.capsule = capsule;
        k.speed = 0.0f;
        k.inertia = 1.0f;
        const std::vector<float> off = hang(k);
        k.on = true;
        const std::vector<float> on = hang(k);
        CHECK(off.size() == on.size() && !on.empty() && std::memcmp(off.data(), on.data(), on.size() * sizeof(float)) == 0);
    }
}

namespace {

// An open sheet, 6 x 5 nodes 6 cm apart, flat in z = 0. With wall: it hangs in front of a wall and leans on it, and its lowest
// row is returned in the body frame. Without: every node is anchored, a guarded chain leans on it, and the chain tip is.
float dragged_mm(bool wall, bool on, float mu) {
    const uint32_t C = 6u, R = 5u;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    for (uint32_t r = 0; r < R; ++r)
        for (uint32_t c = 0; c < C; ++c) {
            rest.insert(rest.end(), {0.06f * (static_cast<float>(c) - 2.5f), -0.06f * static_cast<float>(r), 0.0f});
            nf.push_back(r == 0u || !wall ? MIYURA_SHEET_NODE_FLAG_PINNED : 0u);
        }
    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_REST_SHAPE | (on ? MIYURA_SHEET_FLAG_RELATIVE_CONTACT : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = wall ? 1u : 0u;
    sd.area_density = 0.18f;
    sd.warp_compliance = 5.0e-6f;
    sd.weft_compliance = 1.5e-5f;
    sd.shear_compliance = 3.0e-4f;
    sd.bend_compliance = 1.2e-2f;
    sd.edge_bend_boost = 1.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 0.8f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.005f;
    sd.surface_friction = mu;
    sd.max_speed_mps = 30.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nf.data();

    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(5u, 0.05f);
    MiyuraChainDesc& ch = mb.chains[c];
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | MIYURA_CHAIN_FLAG_SHEET_GUARD |
               (on ? MIYURA_CHAIN_FLAG_RELATIVE_CONTACT : 0u);
    ch.sheet_guard_mask = 1u;
    ch.stiffness_rate = 24.0f;
    ch.damping_rate = 43.2f;
    ch.root_linear_inertia_scale = 0.6f;
    for (MiyuraChainNodeDesc& n : mb.nodes[c]) n.radius = 0.01f;
    mb.nodes[c][0].rest_local_pos[2] = wall ? 1.0f : 0.016f;
    mb.desc.gravity_mps2[2] = -20.0f;
    MiyuraColliderDesc w{};
    w.struct_size = sizeof w;
    w.kind = MIYURA_COLLIDER_HALF_SPACE_PLANE;
    w.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
    w.layer_mask = 1u;
    w.p0[2] = -0.007f;
    w.p1[2] = 1.0f;
    mb.colliders.push_back(w);
    mb.desc.collider_transform_slot_count = 1u;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return 1.0e9f;
    OutputBuffer ob(5u);
    std::vector<float> sb(C * R * 16u);
    ob.out.sheet_bone_capacity = C * R;
    ob.out.out_sheet_bone_transforms_4x4 = sb.data();
    float x = 0.0f;
    for (uint32_t f = 0; f <= 180u; ++f) {
        x = static_cast<float>(f) / 60.0f;
        FrameBuilder fb(1u, 1u);
        fb.roots[0] = fb.coll_mats[0] = mat_translate(x, 0.0f, 0.0f);
        fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    miyura_destroy(inst);
    float tip[3];
    ob.node_pos(4u, tip);
    const float hem = sb[((R - 1u) * C + 2u) * 16u + 3u] - rest[((R - 1u) * C + 2u) * 3u];
    return 1000.0f * (x - (wall ? hem : tip[0]));  // how far it trails
}

}  // namespace

TEST(a_sheet_on_a_moving_wall_and_a_chain_on_a_moving_sheet) {
    for (bool wall : {true, false}) {
        const float free = dragged_mm(wall, true, 0.0f), before = dragged_mm(wall, false, 0.3f), after = dragged_mm(wall, true, 0.3f);
        std::printf("  %s trails: no friction %.2f mm, before %.1f mm, now %.2f mm\n", wall ? "sheet on wall " : "chain on sheet",
                    static_cast<double>(free), static_cast<double>(before), static_cast<double>(after));
        CHECK(before > free + 5.0f);
        CHECK(std::fabs(after - free) < 0.2f);
    }
}

TFW_MAIN()
