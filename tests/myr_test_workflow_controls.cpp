// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

float measure_linear_trail_x(float lin_scale) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(6u, 0.06f, 0);
    mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY;
    mb.chains[c].stiffness_rate = 10.0f;
    mb.chains[c].damping_rate = 5.0f;
    mb.chains[c].root_linear_inertia_scale = lin_scale;
    mb.chains[c].root_angular_inertia_scale = 1.0f;
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(mb.total_chain_nodes());
    float max_lag = 0.0f;
    for (uint32_t k = 1u; k <= 20u; ++k) {
        FrameBuilder fb(1u, 0u);
        const float rx = 0.05f * static_cast<float>(k);  // 3.0 m/s along +X
        fb.roots[0] = mat_translate(rx, 1.5f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float rpos[3], tpos[3];
        ob.node_pos(0u, rpos);
        ob.node_pos(5u, tpos);
        const float lag = std::fabs(tpos[0] - rpos[0]);
        if (lag > max_lag) max_lag = lag;
    }
    miyura_destroy(inst);
    return max_lag;
}

float measure_rotational_lag(float lin_scale, float ang_scale) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(6u, 0.06f, 0);
    mb.chains[c].flags = 0u;  // zero gravity: isolate pure rotational inertia
    mb.chains[c].stiffness_rate = 0.0f;
    mb.chains[c].damping_rate = 2.0f;
    mb.chains[c].root_linear_inertia_scale = lin_scale;
    mb.chains[c].root_angular_inertia_scale = ang_scale;
    // Offset root radially from pivot so yaw generates rotational sweep
    mb.nodes[c][0].rest_local_pos[2] = -0.15f;
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(mb.total_chain_nodes());
    float max_dev = 0.0f;
    for (uint32_t k = 1u; k <= 15u; ++k) {
        FrameBuilder fb(1u, 0u);
        const double yaw = 0.15 * static_cast<double>(k);  // 9 rad/s spin
        fb.roots[0] = mat_rot_y(yaw, 0.0f, 1.5f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float rpos[3], tpos[3];
        ob.node_pos(0u, rpos);
        ob.node_pos(5u, tpos);
        // Expected rigid tip is directly below root (rpos.x, rpos.y - 0.30, rpos.z)
        const float dx = tpos[0] - rpos[0];
        const float dy = tpos[1] - (rpos[1] - 0.30f);
        const float dz = tpos[2] - rpos[2];
        const float dev = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (dev > max_dev) max_dev = dev;
    }
    miyura_destroy(inst);
    return max_dev;
}

}  // namespace

TEST(workflow_linear_and_angular_inertia_decoupling) {
    // 1. Linear inertia scale 0.0 / 0.5 / 1.0 under pure translation
    const float lag0 = measure_linear_trail_x(0.0f);
    const float lag5 = measure_linear_trail_x(0.5f);
    const float lag1 = measure_linear_trail_x(1.0f);
    CHECK(lag0 < 1.0e-5f);       // alpha_lin=0 eliminates linear trail completely
    CHECK(lag5 > lag0 + 0.01f);  // monotonic increase
    CHECK(lag1 > lag5 + 0.01f);

    // 2. Angular inertia preserved when alpha_lin=0, alpha_ang=1
    const float rot_lin0_ang1 = measure_rotational_lag(0.0f, 1.0f);
    const float rot_lin1_ang1 = measure_rotational_lag(1.0f, 1.0f);
    CHECK(rot_lin0_ang1 > 0.05f);
    CHECK(std::fabs(rot_lin0_ang1 - rot_lin1_ang1) < 1.0e-5f);

    // 3. Angular inertia scale 0.0 / 0.5 / 1.0 under spin; (0, 0) equals exact rigid follow
    const float rot_ang0 = measure_rotational_lag(0.0f, 0.0f);
    const float rot_ang5 = measure_rotational_lag(0.0f, 0.5f);
    CHECK(rot_ang0 < 1.0e-5f);
    CHECK(rot_ang5 > rot_ang0 + 0.01f);
    CHECK(rot_lin0_ang1 > rot_ang5 + 0.01f);
}

TEST(workflow_reset_state_teleport_100m_and_warmup_30) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(6u, 0.07f, 0);
    mb.desc.collider_transform_slot_count = 1u;
    // Place chain tilted 45 deg at rest so gravity produces clear settling during warmup
    for (uint32_t i = 1u; i < 6u; ++i) {
        mb.nodes[c][i].rest_local_pos[0] = 0.07f * 0.70710678f;
        mb.nodes[c][i].rest_local_pos[1] = -0.07f * 0.70710678f;
    }
    mb.chains[c].stiffness_rate = 10.0f;
    mb.chains[c].damping_rate = 8.0f;
    // Dynamic swept capsule placed at +0.50 m ahead of the character:
    // if RESET_STATE forgot to refresh prev_A/prev_B on a +100 m teleport, the capsule would sweep
    // across the chain at x=100..100.25 and trigger false swept hits; with refresh it stays clear.
    mb.colliders.push_back(default_capsule_collider(0, 1u, 0.50f, -0.05f, 0.0f, 0.50f, -0.40f, 0.0f, 0.05f));
    mb.chains[c].collision_layer_mask = 1u;
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    // 1. Warmup 30 steps puts frame 0 cleanly into gravity-drooped equilibrium
    FrameBuilder f0(1u, 1u);
    f0.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
    f0.coll_mats[0] = mat_translate(0.0f, 1.5f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);
    OutputBuffer ob_rest(mb.total_chain_nodes());
    f0.in.flags = MIYURA_FRAME_FLAG_PAUSE;
    CHECK_EQ(miyura_step(inst, &f0.in, &ob_rest.out), MIYURA_OK);
    float rest_tip[3];
    ob_rest.node_pos(5u, rest_tip);

    // Measure true static equilibrium after 120 steps from rest
    f0.in.flags = 0u;
    OutputBuffer ob_eq(mb.total_chain_nodes());
    for (uint32_t s = 0u; s < 120u; ++s) {
        CHECK_EQ(miyura_step(inst, &f0.in, &ob_eq.out), MIYURA_OK);
    }
    float eq_tip[3];
    ob_eq.node_pos(5u, eq_tip);
    const float cold_err = std::sqrt((rest_tip[0] - eq_tip[0]) * (rest_tip[0] - eq_tip[0]) +
                                     (rest_tip[1] - eq_tip[1]) * (rest_tip[1] - eq_tip[1]) +
                                     (rest_tip[2] - eq_tip[2]) * (rest_tip[2] - eq_tip[2]));
    CHECK(cold_err > 0.04f);

    f0.in.flags = MIYURA_FRAME_FLAG_PAUSE;
    CHECK_EQ(miyura_reset(inst, &f0.in, 30u), MIYURA_OK);
    OutputBuffer ob_warm(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &f0.in, &ob_warm.out), MIYURA_OK);
    float warm_tip[3];
    ob_warm.node_pos(5u, warm_tip);
    // Warmup must have drooped into gravity equilibrium (close to true 120-step equilibrium!)
    const float warm_err = std::sqrt((warm_tip[0] - eq_tip[0]) * (warm_tip[0] - eq_tip[0]) +
                                     (warm_tip[1] - eq_tip[1]) * (warm_tip[1] - eq_tip[1]) +
                                     (warm_tip[2] - eq_tip[2]) * (warm_tip[2] - eq_tip[2]));
    CHECK(warm_tip[1] < rest_tip[1] - 0.02f);
    CHECK(warm_err < cold_err * 0.25f);

    // Step 1 normal frame after 30 warmup steps -> almost stationary (already settled)
    f0.in.flags = 0u;
    OutputBuffer ob_next(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &f0.in, &ob_next.out), MIYURA_OK);
    float next_tip[3];
    ob_next.node_pos(5u, next_tip);
    const float warm_drift = std::sqrt((next_tip[0] - warm_tip[0]) * (next_tip[0] - warm_tip[0]) +
                                       (next_tip[1] - warm_tip[1]) * (next_tip[1] - warm_tip[1]) +
                                       (next_tip[2] - warm_tip[2]) * (next_tip[2] - warm_tip[2]));
    CHECK(warm_drift < 0.004f);

    // 2. Teleport 100 m with MIYURA_FRAME_FLAG_RESET_STATE: zero trail AND zero false CCD sweep across 100 m!
    FrameBuilder tele(1u, 1u);
    tele.roots[0] = mat_translate(100.0f, 1.5f, 0.0f);
    tele.coll_mats[0] = mat_translate(100.0f, 1.5f, 0.0f);
    tele.in.flags = MIYURA_FRAME_FLAG_RESET_STATE;
    tele.finalize();
    OutputBuffer ob_tele(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &tele.in, &ob_tele.out), MIYURA_OK);

    float tele_root[3], tele_tip[3];
    ob_tele.node_pos(0u, tele_root);
    ob_tele.node_pos(5u, tele_tip);
    CHECK(std::fabs(tele_root[0] - 100.0f) < 1e-4f);
    CHECK(std::fabs((tele_tip[0] - tele_root[0]) - (rest_tip[0] - 0.0f)) < 1e-4f);

    // Next normal step at x=100 must report zero swept collider hits (prev endpoints were refreshed!)
    tele.in.flags = 0u;
    CHECK_EQ(miyura_step(inst, &tele.in, &ob_tele.out), MIYURA_OK);
    MiyuraFrameStats st{};
    st.struct_size = sizeof st;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st), MIYURA_OK);
    CHECK_EQ(st.hit_counts[MIYURA_HIT_COLLIDER_SWEPT], 0u);

    miyura_destroy(inst);
}

TEST(stiffness_rate_is_mass_independent_and_stable_at_small_hair_mass) {
    // Regression: realistic hair/ribbon mass_kg (0.01..0.02 kg) with SI stiffness_rate (20.78 rad/s)
    // must match mass=1.0 kg identically on DIRECT_SPRING (never divide omega^2 by mass_kg).
    auto run_mass = [](float mass_kg, float out_tip[3]) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(8u, 0.06f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
        mb.chains[c].stiffness_rate = 20.7846f;
        mb.chains[c].damping_rate = 9.0494f;
        for (MiyuraChainNodeDesc& nd : mb.nodes[c]) nd.mass = mass_kg;
        mb.finalize();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
        fb.in.dt_seconds = 1.0f / 60.0f;
        fb.finalize();
        CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
        OutputBuffer ob(mb.total_chain_nodes());
        for (int f = 0; f < 60; ++f) {
            fb.roots[0] = mat_translate(0.05f * std::sin(static_cast<float>(f) * 0.2f), 1.5f, 0.0f);
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            float p[3];
            ob.node_pos(7u, p);
            CHECK(std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]));
            CHECK(std::fabs(p[0]) < 0.25f && p[1] > 0.8f && p[1] < 1.55f);
        }
        ob.node_pos(7u, out_tip);
        miyura_destroy(inst);
    };
    float tip_unit[3]{}, tip_hair[3]{};
    run_mass(1.0f, tip_unit);
    run_mass(0.01f, tip_hair);
    for (int k = 0; k < 3; ++k) CHECK(std::fabs(tip_unit[k] - tip_hair[k]) < 1.0e-5f);
}

TFW_MAIN()
