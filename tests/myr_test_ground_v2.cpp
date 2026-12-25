// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

TEST(ground_v2_validation_and_free_space_zero_suction) {
    // stiffness_scale <= 0 MUST return MIYURA_ERR_VALIDATION_FAILED
    ModelBuilder mb;
    mb.add_hanging_chain(3u, 0.10f, 0);
    mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
    mb.ground.stiffness_scale = 0.0f;
    mb.finalize();
    MiyuraInstance* bad_inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &bad_inst), MIYURA_ERR_VALIDATION_FAILED);

    mb.ground.stiffness_scale = -0.2f;
    CHECK_EQ(miyura_create(&mb.desc, &bad_inst), MIYURA_ERR_VALIDATION_FAILED);

    // Free space (ground well below chain): 0-ULP identical to ground disabled
    auto run_free = [](bool enable_ground) {
        ModelBuilder m2;
        const uint32_t c = m2.add_hanging_chain(5u, 0.06f, 0);
        m2.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND;
        m2.ground.flags = enable_ground ? (MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION) : 0u;
        m2.ground.offset = -10.0f;
        m2.ground.stiffness_scale = 1.0f;
        m2.finalize();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&m2.desc, &inst), MIYURA_OK);
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
        OutputBuffer ob(m2.total_chain_nodes());
        for (uint32_t k = 1u; k <= 20u; ++k) {
            fb.roots[0] = mat_translate(0.02f * static_cast<float>(k), 1.5f, 0.0f);
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        }
        miyura_destroy(inst);
        return ob.chain_mats;
    };
    const auto a = run_free(false);
    const auto b = run_free(true);
    CHECK_EQ(tfw::first_diff(a.data(), b.data(), a.size() * sizeof(float)), -1L);
}

TEST(ground_v2_tilted_plane_stiffness_restitution_deadzone_and_friction) {
    // 1. Tilted plane normal (0.3, 0.9, 0.2) normalized: zero penetration at stiffness_scale = 1.0
    const float nx = 0.3f, ny = 0.9f, nz = 0.2f;
    const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
    const float u[3] = {nx / nl, ny / nl, nz / nl};

    auto run_drop = [&](float stiffness_scale, float restitution, bool friction, float horiz_speed, uint32_t frames) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(4u, 0.10f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 0.2f;
        for (uint32_t i = 0; i < 4u; ++i) mb.nodes[c][i].radius = 0.02f;

        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | (friction ? MIYURA_GROUND_FLAG_TANGENT_FRICTION : 0u);
        mb.ground.normal[0] = u[0];
        mb.ground.normal[1] = u[1];
        mb.ground.normal[2] = u[2];
        mb.ground.offset = 0.0f;
        mb.ground.margin = 0.0f;
        mb.ground.restitution = restitution;
        mb.ground.static_friction = 0.6f;
        mb.ground.dynamic_friction = 0.4f;
        mb.ground.stiffness_scale = stiffness_scale;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        f0.roots[0] = mat_translate(0.0f, 0.22f, 0.0f);  // tip starts at y = -0.08 -> hits plane!
        f0.finalize();
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

        OutputBuffer ob(mb.total_chain_nodes());
        std::vector<float> tip_h;
        for (uint32_t k = 1u; k <= frames; ++k) {
            FrameBuilder fb(1u, 0u);
            const float x = (k <= 10u) ? (horiz_speed * static_cast<float>(k) / 60.0f)
                                       : (horiz_speed * 10.0f / 60.0f);
            fb.roots[0] = mat_translate(x, 0.22f, 0.0f);
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            float p[3];
            ob.node_pos(3u, p);
            const float signed_d = (u[0] * p[0] + u[1] * p[1] + u[2] * p[2]) - 0.02f;
            tip_h.push_back(signed_d);
        }
        miyura_destroy(inst);
        return tip_h;
    };

    const auto hard_h = run_drop(1.0f, 0.0f, true, 0.0f, 30u);
    const auto soft_h = run_drop(0.5f, 0.0f, true, 0.0f, 30u);
    // Hard ground (stiffness_scale = 1.0): zero penetration on frame 1..30
    for (float d : hard_h) CHECK(d >= -1.0e-5f);
    // Soft ground (stiffness_scale = 0.5): cushions below hard ground on initial frames before converging
    CHECK(soft_h[0] < hard_h[0] - 0.005f);

    // 2. Restitution = 0.0 vs 0.6 on horizontal ground drop + chatter deadzone
    auto run_bounce = [](float restitution, float& peak_rebound, float& late_jitter) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.25f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 0.0f;
        // Start tilted 45 deg above horizontal from pivot at y = 0.08 so impact angle allows clear upward rebound
        mb.nodes[c][1].rest_local_pos[0] = 0.25f * 0.70710678f;
        mb.nodes[c][1].rest_local_pos[1] = 0.25f * 0.70710678f;
        mb.nodes[c][1].radius = 0.02f;

        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
        mb.ground.normal[0] = 0.0f; mb.ground.normal[1] = 1.0f; mb.ground.normal[2] = 0.0f;
        mb.ground.offset = 0.0f;
        mb.ground.restitution = restitution;
        mb.ground.stiffness_scale = 1.0f;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, 0.08f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);

        OutputBuffer ob(mb.total_chain_nodes());
        bool hit_seen = false;
        peak_rebound = 0.0f;
        float prev_y = 0.25f;
        late_jitter = 0.0f;
        for (uint32_t k = 1u; k <= 240u; ++k) {
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            float p[3];
            ob.node_pos(1u, p);
            CHECK(p[1] >= 0.02f - 1.0e-5f);
            if (p[1] <= 0.022f) hit_seen = true;
            if (hit_seen && k <= 80u && p[1] > peak_rebound) peak_rebound = p[1];
            if (k >= 210u) {
                const float dy = std::fabs(p[1] - prev_y);
                if (dy > late_jitter) late_jitter = dy;
            }
            prev_y = p[1];
        }
        miyura_destroy(inst);
    };

    float reb0 = 0.0f, jit0 = 0.0f, reb6 = 0.0f, jit6 = 0.0f;
    run_bounce(0.0f, reb0, jit0);
    run_bounce(0.6f, reb6, jit6);
    CHECK(reb6 > reb0 + 0.02f);  // restitution=0.6 clearly bounces higher than 0.0
    CHECK(jit0 < 1.0e-4f);       // chatter deadzone eliminates resting micro-bounce
    CHECK(jit6 < 1.0e-3f);       // settles smoothly under deadzone

    // 3. Static/dynamic Coulomb friction damps horizontal sliding on ground
    auto run_slide_x = [](bool enable_friction) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.30f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 0.0f;
        mb.nodes[c][1].radius = 0.02f;

        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | (enable_friction ? MIYURA_GROUND_FLAG_TANGENT_FRICTION : 0u);
        mb.ground.normal[0] = 0.0f; mb.ground.normal[1] = 1.0f; mb.ground.normal[2] = 0.0f;
        mb.ground.offset = 0.0f;
        mb.ground.restitution = 0.0f;
        mb.ground.static_friction = 0.8f;
        mb.ground.dynamic_friction = 0.6f;
        mb.ground.stiffness_scale = 1.0f;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        f0.roots[0] = mat_translate(0.0f, 0.28f, 0.0f);  // tip pressed into ground
        f0.finalize();
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

        OutputBuffer ob(mb.total_chain_nodes());
        float prev_x = 0.0f;
        float final_speed = 0.0f;
        for (uint32_t k = 1u; k <= 40u; ++k) {
            FrameBuilder fb(1u, 0u);
            const float rx = (k <= 10u) ? (0.04f * static_cast<float>(k)) : 0.40f;
            fb.roots[0] = mat_translate(rx, 0.28f, 0.0f);
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            float p[3];
            ob.node_pos(1u, p);
            final_speed = std::fabs(p[0] - prev_x) * 60.0f;
            prev_x = p[0];
        }
        miyura_destroy(inst);
        return final_speed;
    };

    const float sp_nof = run_slide_x(false);
    const float sp_fric = run_slide_x(true);
    CHECK(sp_fric < sp_nof * 0.5f || sp_fric < 0.05f);
}

TFW_MAIN()
