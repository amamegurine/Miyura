// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <vector>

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

TFW_MAIN()
