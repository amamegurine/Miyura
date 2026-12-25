// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kN = 8u;

struct Run {
    std::vector<float> last;  // node matrices of the last frame
    float jump_mm = 0.0f;     // largest tip step between two frames of the last second
};

ModelBuilder model(float rate, float root_mul, bool cap) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(kN, 0.06f);
    MiyuraChainDesc& ch = mb.chains[c];
    ch.solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | (cap ? MIYURA_CHAIN_FLAG_STIFFNESS_CAP : 0u);
    ch.stiffness_rate = rate;
    ch.damping_rate = 1.8f * rate;
    ch.gravity_scale = 0.55f;
    ch.root_linear_inertia_scale = 0.6f;
    ch.root_angular_inertia_scale = 0.85f;
    for (uint32_t i = 0; i < kN; ++i)
        mb.nodes[c][i].stiffness_mul = mb.nodes[c][i].damping_mul =
            root_mul + (1.0f - root_mul) * static_cast<float>(i) / static_cast<float>(kN - 1u);
    return mb;
}

// The root sways for a second and then holds still for three. hot > 0: the rate changes to it after the first second.
Run sway(float rate, float root_mul, bool cap, float dt = 1.0f / 60.0f, uint32_t policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED,
         float hot = 0.0f) {
    Run r;
    ModelBuilder mb = model(rate, root_mul, cap);
    mb.time_cfg.policy = policy;
    mb.time_cfg.max_substeps = 1u;
    mb.time_cfg.max_dt_clamp = 0.1f;
    mb.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return r;
    OutputBuffer ob(kN);
    float prev[3] = {};
    const uint32_t frames = static_cast<uint32_t>(4.0f / dt + 0.5f);
    for (uint32_t f = 0; f <= frames; ++f) {
        const float t = std::min(1.0f, static_cast<float>(f) * dt);
        if (hot > 0.0f && f == frames / 4u) {
            ModelBuilder up = model(hot, root_mul, cap);
            up.time_cfg = mb.time_cfg;
            up.finalize();
            CHECK_EQ(miyura_update_params(inst, &up.desc, nullptr, nullptr), MIYURA_OK);
        }
        FrameBuilder fb(1u, 0u, dt);
        fb.roots[0] = mat_translate(0.1f * std::sin(9.0f * t), 0.0f, 0.0f);
        fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float p[3];
        ob.node_pos(kN - 1u, p);
        const float d = std::sqrt((p[0] - prev[0]) * (p[0] - prev[0]) + (p[1] - prev[1]) * (p[1] - prev[1]) + (p[2] - prev[2]) * (p[2] - prev[2]));
        if (static_cast<float>(frames - f) * dt < 1.0f) r.jump_mm = std::max(r.jump_mm, 1000.0f * d);
        std::memcpy(prev, p, sizeof p);
    }
    miyura_destroy(inst);
    r.last = ob.chain_mats;
    return r;
}

}  // namespace

TEST(a_chain_stiffer_than_the_substep_settles) {
    for (float rate : {72.0f, 100.0f, 1000.0f}) {
        const float off = sway(rate, 1.0f, false).jump_mm, on = sway(rate, 1.0f, true).jump_mm;
        std::printf("  rate %.0f /s: %.1f mm a frame -> %.4f mm\n", static_cast<double>(rate), static_cast<double>(off), static_cast<double>(on));
        CHECK(off > 10.0f);
        CHECK(on < 0.01f);
    }
}

TEST(up_to_the_cap_nothing_changes) {
    // 24 x 2.5 = 60 /s at 1/60 s: the default hair root sits exactly at the cap
    for (float rate : {14.0f, 24.0f}) {
        const Run off = sway(rate, 2.5f, false), on = sway(rate, 2.5f, true);
        CHECK(!on.last.empty() && std::memcmp(off.last.data(), on.last.data(), on.last.size() * sizeof(float)) == 0);
    }
}

TEST(the_cap_follows_the_substep_in_use_and_a_hot_update) {
    // variable step, one substep of 1/30 s: the cap is 30 /s there, so 45 /s has to be cut although 1/60 s would hold it
    const float off = sway(45.0f, 1.0f, false, 1.0f / 30.0f, MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED).jump_mm;
    const float on = sway(45.0f, 1.0f, true, 1.0f / 30.0f, MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED).jump_mm;
    CHECK(off > 10.0f);
    CHECK(on < 0.01f);
    CHECK(sway(24.0f, 1.0f, false, 1.0f / 60.0f, MIYURA_TIME_POLICY_SUBSTEP_FIXED, 120.0f).jump_mm > 10.0f);
    CHECK(sway(24.0f, 1.0f, true, 1.0f / 60.0f, MIYURA_TIME_POLICY_SUBSTEP_FIXED, 120.0f).jump_mm < 0.01f);
}

TFW_MAIN()
