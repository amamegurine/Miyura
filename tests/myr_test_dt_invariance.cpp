// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

float run_pendulum_tip_x_cfg(uint32_t policy, float fps, float time_scale, double total_sim_sec,
                             uint32_t n_nodes, uint32_t profile, float stiff, float damp) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(n_nodes, 0.30f / static_cast<float>(n_nodes - 1u), 0);
    mb.chains[c].solver_profile = profile;
    mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY;
    mb.chains[c].stiffness_rate = stiff;
    mb.chains[c].damping_rate = damp;
    mb.time_cfg.policy = policy;
    mb.time_cfg.fixed_dt_seconds = 1.0f / 60.0f;
    mb.time_cfg.max_substeps = 8u;
    mb.time_cfg.max_dt_clamp = 0.1f;
    mb.time_cfg.time_scale = time_scale;
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    FrameBuilder f0(1u, 0u, 1.0f / fps);
    f0.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    const uint32_t steps = static_cast<uint32_t>(std::lround(total_sim_sec * static_cast<double>(fps) /
                                                             static_cast<double>(time_scale)));
    OutputBuffer ob(mb.total_chain_nodes());
    for (uint32_t k = 1u; k <= steps; ++k) {
        const double t_sim = (static_cast<double>(k) / static_cast<double>(fps)) * static_cast<double>(time_scale);
        FrameBuilder fb(1u, 0u, 1.0f / fps);
        const float x = (t_sim < 0.25) ? static_cast<float>(2.0 * t_sim) : 0.5f;
        fb.roots[0] = mat_translate(x, 1.5f, 0.0f);
        fb.in.sim_time_seconds = t_sim;
        fb.in.frame_index = k;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    float tip[3];
    ob.node_pos(n_nodes - 1u, tip);
    miyura_destroy(inst);
    return tip[0];
}

float run_pendulum_tip_x(uint32_t policy, float fps, float time_scale, double total_sim_sec) {
    return run_pendulum_tip_x_cfg(policy, fps, time_scale, total_sim_sec,
                                  6u, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, 12.0f, 5.0f);
}

}  // namespace

TEST(dt_invariance_30_60_120_and_time_scale) {
    // 1. Multi-segment chain under SUBSTEP_FIXED: 30 / 60 / 120 fps invariance
    const float tip_60 = run_pendulum_tip_x(MIYURA_TIME_POLICY_SUBSTEP_FIXED, 60.0f, 1.0f, 0.5);
    const float tip_30 = run_pendulum_tip_x(MIYURA_TIME_POLICY_SUBSTEP_FIXED, 30.0f, 1.0f, 0.5);
    const float tip_120 = run_pendulum_tip_x(MIYURA_TIME_POLICY_SUBSTEP_FIXED, 120.0f, 1.0f, 0.5);
    CHECK(std::fabs(tip_30 - tip_60) < 0.006f);
    CHECK(std::fabs(tip_120 - tip_60) < 1.0e-5f);

    // 2. SI variable-dt convergence (h = 1/60 vs 1/120 vs 1/240) on single-link SI pendulum
    const float si_30 = run_pendulum_tip_x_cfg(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 30.0f, 1.0f, 0.5, 2u, 0u, 12.0f, 5.0f);
    const float si_60 = run_pendulum_tip_x_cfg(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 60.0f, 1.0f, 0.5, 2u, 0u, 12.0f, 5.0f);
    const float si_120 = run_pendulum_tip_x_cfg(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 120.0f, 1.0f, 0.5, 2u, 0u, 12.0f, 5.0f);
    const float si_240 = run_pendulum_tip_x_cfg(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 240.0f, 1.0f, 0.5, 2u, 0u, 12.0f, 5.0f);
    CHECK(std::fabs(si_30 - si_60) < 0.005f);
    CHECK(std::fabs(si_120 - si_60) < 0.008f);
    CHECK(std::fabs(si_240 - si_120) < std::fabs(si_120 - si_60));

    // 3. Multi-segment chain under VARIABLE_DT_CLAMPED: stable & convergent at 30 / 60 / 120 / 240 fps
    const float var_30 = run_pendulum_tip_x(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 30.0f, 1.0f, 0.5);
    const float var_60 = run_pendulum_tip_x(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 60.0f, 1.0f, 0.5);
    const float var_120 = run_pendulum_tip_x(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 120.0f, 1.0f, 0.5);
    const float var_240 = run_pendulum_tip_x(MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 240.0f, 1.0f, 0.5);
    CHECK(std::fabs(var_30 - var_60) < 0.006f);
    CHECK(std::fabs(var_240 - var_120) < std::fabs(var_120 - var_60));

    // 4. time_scale = 0.5 / 1.0 / 2.0 over identical simulated time (0.5 s)
    const float ts_05 = run_pendulum_tip_x(MIYURA_TIME_POLICY_SUBSTEP_FIXED, 60.0f, 0.5f, 0.5);
    const float ts_20 = run_pendulum_tip_x(MIYURA_TIME_POLICY_SUBSTEP_FIXED, 60.0f, 2.0f, 0.5);
    CHECK(std::fabs(ts_05 - tip_60) < 0.008f);
    CHECK(std::fabs(ts_20 - tip_60) < 0.008f);
}

TEST(max_dt_clamp_spike_stability_and_stats) {
    ModelBuilder mb;
    mb.add_hanging_chain(6u, 0.06f, 0);
    mb.time_cfg.policy = MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED;
    mb.time_cfg.fixed_dt_seconds = 1.0f / 60.0f;
    mb.time_cfg.max_dt_clamp = 0.05f;
    mb.time_cfg.max_substeps = 8u;
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    FrameBuilder f0(1u, 0u, 1.0f / 60.0f);
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    // Inject massive 1.0 s frame hitch
    FrameBuilder spike(1u, 0u, 1.0f);
    spike.roots[0] = mat_translate(0.2f, 1.5f, 0.0f);
    spike.in.frame_index = 1u;
    spike.finalize();
    OutputBuffer ob(mb.total_chain_nodes());
    CHECK_EQ(miyura_step(inst, &spike.in, &ob.out), MIYURA_OK);

    for (float v : ob.chain_mats) CHECK(std::isfinite(v));

    MiyuraFrameStats st{};
    st.struct_size = sizeof st;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st), MIYURA_OK);
    CHECK((st.saturation_mask & MIYURA_SAT_DT_CLAMPED) != 0u);
    CHECK(std::fabs(st.dt_input_seconds - 1.0f) < 1e-6f);
    CHECK(std::fabs(st.dt_clamped_seconds - 0.05f) < 1e-6f);
    CHECK(std::fabs(st.dt_dropped_seconds - 0.95f) < 1e-5f);
    CHECK(std::fabs(st.dt_dropped_total_seconds - 0.95f) < 1e-5f);

    // Verify segment lengths stayed exact despite hitch
    for (uint32_t i = 1u; i < 6u; ++i) {
        float a[3], b[3];
        ob.node_pos(i - 1u, a);
        ob.node_pos(i, b);
        const float d = std::sqrt((b[0] - a[0]) * (b[0] - a[0]) +
                                  (b[1] - a[1]) * (b[1] - a[1]) +
                                  (b[2] - a[2]) * (b[2] - a[2]));
        CHECK(std::fabs(d - 0.06f) < 1e-4f);
    }

    miyura_destroy(inst);
}

TFW_MAIN()
