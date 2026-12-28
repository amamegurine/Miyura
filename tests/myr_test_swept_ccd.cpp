// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <vector>

#include "collision/myr_collision.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

TEST(swept_capsule_ccd_high_speed_no_tunnel) {
    // Hanging chain at x = 0, y in [1.0, 0.70] (5 segs x 0.06 m), node radius 0.01 m
    // Capsule radius = 0.025 m, sweeps from x = +0.15 to x = -0.15 in 1 frame (> 12 * radius!)
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(6u, 0.06f, 0);
    mb.desc.collider_transform_slot_count = 1u;
    mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY;
    mb.chains[c].stiffness_rate = 5.0f;
    mb.chains[c].damping_rate = 4.0f;
    mb.chains[c].collision_layer_mask = 1u;
    for (uint32_t i = 0; i < 6u; ++i) mb.nodes[c][i].radius = 0.01f;

    MiyuraColliderDesc cap = default_capsule_collider(0, 1u, 0.0f, 0.80f, -0.30f, 0.0f, 0.80f, 0.30f, 0.025f);
    cap.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | MIYURA_COLL_FLAG_SWEPT_CCD;
    mb.colliders.push_back(cap);
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    // Frame 0: capsule starts on +X side at x = +0.15
    FrameBuilder f0(1u, 1u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.coll_mats[0] = mat_translate(0.15f, 0.0f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    // Frame 1: capsule sweeps at 18 m/s (-0.30 m in 1/60 s = 12 * radius) to x = -0.15
    FrameBuilder f1(1u, 1u);
    f1.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f1.coll_mats[0] = mat_translate(-0.15f, 0.0f, 0.0f);
    f1.finalize();
    OutputBuffer ob(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &f1.in, &ob.out), MIYURA_OK);

    MiyuraFrameStats st{};
    st.struct_size = sizeof st;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st), MIYURA_OK);
    // Swept CCD must have detected the high-speed pass-through!
    CHECK(st.hit_counts[MIYURA_HIT_COLLIDER_SWEPT] >= 1u);

    // Node 3 (at y ≈ 0.82) must have been pushed toward -X (front of sweeping capsule), not left behind at x >= 0!
    float p3[3];
    ob.node_pos(3u, p3);
    CHECK(p3[0] < -0.05f);

    miyura_destroy(inst);
}

TEST(near_barrier_free_space_zero_gradient_bitwise) {
    auto run_barrier = [](bool enable_barrier, float gap_beyond_d0, std::vector<float>* out_mats) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(5u, 0.06f, 0);
        mb.desc.collider_transform_slot_count = 1u;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY;
        mb.chains[c].stiffness_rate = 10.0f;
        mb.chains[c].damping_rate = 4.0f;
        mb.chains[c].collision_layer_mask = 1u;
        for (uint32_t i = 0; i < 5u; ++i) mb.nodes[c][i].radius = 0.01f;

        const float cap_r = 0.05f;
        const float d0 = 0.02f;
        // Center capsule at x = cap_r + node_r + d0 + gap_beyond_d0
        const float cx = cap_r + 0.01f + d0 + gap_beyond_d0;
        MiyuraColliderDesc cap = default_capsule_collider(0, 1u, cx, 0.70f, -0.2f, cx, 0.95f, -0.2f, cap_r);
        cap.p0[2] = 0.0f;
        cap.p1[2] = 0.0f;
        cap.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | (enable_barrier ? MIYURA_COLL_FLAG_NEAR_BARRIER : 0u);
        cap.barrier_width = d0;
        cap.barrier_stiffness = 0.5f;
        mb.colliders.push_back(cap);
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f(1u, 1u);
        f.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
        f.coll_mats[0] = mat_identity();
        f.finalize();
        CHECK_EQ(miyura_reset(inst, &f.in, 0u), MIYURA_OK);

        OutputBuffer ob(mb.total_chain_nodes());
        for (uint32_t k = 1u; k <= 10u; ++k) {
            f.in.frame_index = k;
            CHECK_EQ(miyura_step(inst, &f.in, &ob.out), MIYURA_OK);
        }
        *out_mats = ob.chain_mats;
        miyura_destroy(inst);
    };

    // Outside barrier (d = d0 + 1e-5 m): MUST be 0-ULP bitwise identical to barrier disabled!
    std::vector<float> off_mats, far_mats, near_mats;
    run_barrier(false, 1.0e-5f, &off_mats);
    run_barrier(true, 1.0e-5f, &far_mats);
    CHECK_EQ(tfw::first_diff(off_mats.data(), far_mats.data(), off_mats.size() * sizeof(float)), -1L);

    // Inside barrier (d = d0 - 0.015 m): MUST smoothly push nodes toward -X
    run_barrier(true, -0.015f, &near_mats);
    CHECK(near_mats[3u * 16u + 3u] < off_mats[3u * 16u + 3u] - 0.001f);
}

TEST(dykstra_4_halfspace_concave_crevice) {
    // Two overlapping spheres at (+/-0.03, -0.10, +0.02), radius 0.04 + node_r 0.01 = 0.05,
    // forming a genuine concave V-crevice opening toward -Z (tangential to the 0.10 m bone arc).
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(2u, 0.10f, 0);
    mb.desc.collider_transform_slot_count = 1u;
    mb.chains[c].flags = 0u;
    mb.chains[c].stiffness_rate = 0.0f;
    mb.chains[c].damping_rate = 0.0f;
    mb.chains[c].collision_layer_mask = 1u;
    mb.nodes[c][1].radius = 0.01f;

    mb.colliders.push_back(default_sphere_collider(0, 1u, -0.03f, -0.10f, 0.02f, 0.04f));
    mb.colliders.push_back(default_sphere_collider(0, 1u, +0.03f, -0.10f, 0.02f, 0.04f));
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    FrameBuilder f0(1u, 1u);
    f0.coll_mats[0] = mat_translate(0.0f, 0.0f, 0.20f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    FrameBuilder f1(1u, 1u);
    f1.coll_mats[0] = mat_translate(0.0f, 0.0f, 0.0f);
    f1.finalize();
    OutputBuffer ob(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &f1.in, &ob.out), MIYURA_OK);

    float p1[3];
    ob.node_pos(1u, p1);
    const float R = 0.05f;
    const float d_lo = std::sqrt((p1[0] + 0.03f) * (p1[0] + 0.03f) +
                                 (p1[1] + 0.10f) * (p1[1] + 0.10f) +
                                 (p1[2] - 0.02f) * (p1[2] - 0.02f));
    const float d_hi = std::sqrt((p1[0] - 0.03f) * (p1[0] - 0.03f) +
                                 (p1[1] + 0.10f) * (p1[1] + 0.10f) +
                                 (p1[2] - 0.02f) * (p1[2] - 0.02f));
    CHECK(d_lo >= R - 1.0e-3f);
    CHECK(d_hi >= R - 1.0e-3f);
    CHECK(p1[2] < -0.015f);  // cleanly expelled out of the V-crevice toward -Z

    miyura_destroy(inst);
}

namespace {

using miyura::V3;

// The surface of a tapered capsule is the hull of its two end spheres: the distance to it is the least one to the spheres
// between them, whose radius runs linearly along the axis. Found by looking at all of them.
double true_distance(V3 p, V3 a, V3 b, double ra, double rb) {
    double best = 1.0e9;
    for (int k = 0; k <= 1000; ++k) {
        const double s = k / 1000.0;
        const double x = p.x - (a.x + s * (b.x - a.x)), y = p.y - (a.y + s * (b.y - a.y)), z = p.z - (a.z + s * (b.z - a.z));
        best = std::fmin(best, std::sqrt(x * x + y * y + z * z) - (ra + s * (rb - ra)));
    }
    return best;
}

struct Taper {
    float ra, rb, len;
};
// the two of the old error figures, thin end first, a steep one, one end inside the other, a plain capsule
const Taper kTapers[] = {{0.08f, 0.05f, 0.40f}, {0.10f, 0.05f, 0.12f}, {0.03f, 0.09f, 0.20f}, {0.10f, 0.02f, 0.09f},
                         {0.10f, 0.03f, 0.05f}, {0.03f, 0.10f, 0.05f}, {0.06f, 0.06f, 0.20f}};

float rnd(uint32_t& s, float lo, float hi) {
    s = s * 1664525u + 1013904223u;
    return lo + (hi - lo) * (static_cast<float>(s >> 8) / 16777216.0f);
}

miyura::ColliderParam taper_param(const Taper& t, bool swept) {
    miyura::ColliderParam cp{};
    cp.kind = MIYURA_COLLIDER_TAPERED_CAPSULE;
    cp.flags = swept ? MIYURA_COLL_FLAG_SWEPT_CCD : 0u;
    cp.transform_slot = -1;
    cp.radii = V3{t.ra, t.rb, 0.0f};
    return cp;
}

}  // namespace

TEST(tapered_capsule_distance_is_the_one_to_its_hull) {
    uint32_t seed = 7u;
    for (const Taper& t : kTapers) {
        const V3 a{0.01f, 0.30f, -0.02f}, b = miyura::add(a, miyura::mul(t.len, miyura::normalize_or(V3{0.3f, -1.0f, 0.2f}, V3{0, 1, 0})));
        double worst = 0.0;
        for (int k = 0; k < 400; ++k) {
            const V3 p{rnd(seed, -0.25f, 0.25f), rnd(seed, -0.25f, 0.55f), rnd(seed, -0.25f, 0.25f)};
            V3 q{};
            float r = 0.0f;
            const double d = miyura::eval_capsule_sdf(p, a, b, t.ra, t.rb, 0.01f, &q, &r);
            worst = std::fmax(worst, std::fabs(d - (true_distance(p, a, b, t.ra, t.rb) - 0.01)));
        }
        if (worst > 2.0e-6) std::printf("  radii %g / %g over %g m: off by %.3f mm\n", t.ra, t.rb, t.len, worst * 1000.0);
        CHECK(worst <= 2.0e-6);
    }
}

// A shallow hit (deeper ones, and strokes right through the axis, go by other rules that a plain capsule shares).
TEST(a_shallow_hit_on_a_tapered_capsule_ends_on_its_hull) {
    const miyura::M4 id = miyura::m4_identity();
    uint32_t seed = 11u;
    for (const Taper& t : kTapers) {
        const V3 a{0.0f, 0.0f, 0.0f}, b{0.0f, t.len, 0.0f};
        const double shallow = -0.4 * std::fmin(t.ra, t.rb);
        double point = 0.0, edge = 0.0;
        int points = 0, edges = 0;
        for (int k = 0; k < 1500; ++k) {
            const V3 from{rnd(seed, 0.13f, 0.2f), rnd(seed, -0.15f, t.len + 0.15f), rnd(seed, -0.05f, 0.05f)};
            const V3 to{rnd(seed, 0.01f, 0.12f), from.y, from.z};
            const double d = true_distance(to, a, b, t.ra, t.rb);
            if (d > 0.004 || d < shallow) continue;
            for (bool swept : {false, true}) {
                V3 p = to;
                uint32_t hits = 0;
                float pen = 0.0f;
                if (!miyura::resolve_point_collider(taper_param(t, swept), a, b, a, b, id, 1.0f, 0.005f, from, &p, nullptr, V3{}, false,
                                                    nullptr, &hits, &hits, &hits, &pen)) {
                    point = 1.0;  // it was inside
                    continue;
                }
                ++points;
                point = std::fmax(point, std::fabs(0.005 - true_distance(p, a, b, t.ra, t.rb)));
            }
            // an edge through the point: the depth is that of its deepest point
            const V3 half{0.02f, -0.06f, 0.03f}, u = miyura::sub(to, half), v = miyura::add(to, half);
            double least = 1.0e9;
            for (int e = 0; e <= 200; ++e)
                least = std::fmin(least, true_distance(miyura::add(u, miyura::mul(static_cast<float>(e) / 200.0f, miyura::sub(v, u))), a, b, t.ra, t.rb));
            if (least < shallow) continue;
            V3 u1 = u, v1 = v, n{};
            const V3 lo{-1.0f, -1.0f, -1.0f}, hi{1.0f, 1.0f, 1.0f};
            float pen = 0.0f;
            const bool hit = miyura::resolve_warp_edge_capsule_ccd(taper_param(t, false), a, b, a, b, id, 1.0f, 0.005f, false, lo, hi, u, v,
                                                                   &u1, &v1, 1.0f, 1.0f, &n, &pen);
            ++edges;
            edge = std::fmax(edge, std::fabs((hit ? pen : 0.0) - (0.005 - least)));
        }
        if (point > 5.0e-6 || edge > 5.0e-5)
            std::printf("  radii %g / %g over %g m: points end %.3f mm off the hull, the depth of edges is %.3f mm off\n", t.ra, t.rb, t.len,
                        point * 1000.0, edge * 1000.0);
        CHECK(points > 20 && edges > 10);
        CHECK(point <= 5.0e-6);
        CHECK(edge <= 5.0e-5);
    }
}

TFW_MAIN()
