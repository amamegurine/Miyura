// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kNodes = 6u;
constexpr float kSeg = 0.05f;

struct Result {
    float carry_lag = 0.0f;   // tip offset behind the root (along -x) at the end of the constant-speed carry
    float tail_step = 0.0f;   // largest tip step over the last 20 frames after the root stops
    float max_swing = 0.0f;   // largest tip offset from below the root after the stop
    bool finite = true;
};

// Hair-like chain (omega 24 /s, zeta 0.9) carried sideways at 1 m/s for 1 s, then held still for 1.5 s; 60 Hz.
Result run(bool relative) {
    ModelBuilder mb;
    mb.add_hanging_chain(kNodes, kSeg, 0);
    mb.chains[0].stiffness_rate = 24.0f;
    mb.chains[0].damping_rate = 43.2f;
    if (relative) mb.chains[0].flags |= MIYURA_CHAIN_FLAG_RELATIVE_DAMPING;
    mb.finalize();

    Result res;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return res;
    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(mb.total_chain_nodes());
    const uint32_t carry = 60u, frames = 150u;
    float prev[3] = {0.0f, 0.0f, 0.0f};
    for (uint32_t k = 1u; k <= frames; ++k) {
        const float x = static_cast<float>(k <= carry ? k : carry) / 60.0f;
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(x, 1.0f, 0.0f);
        fb.in.frame_index = k;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float tip[3];
        ob.node_pos(kNodes - 1u, tip);
        if (!(std::isfinite(tip[0]) && std::isfinite(tip[1]) && std::isfinite(tip[2]))) res.finite = false;
        if (k == carry) res.carry_lag = x - tip[0];
        if (k > carry) res.max_swing = std::fmax(res.max_swing, std::fabs(tip[0] - x));
        if (k + 20u > frames) {
            const float dx = tip[0] - prev[0], dy = tip[1] - prev[1], dz = tip[2] - prev[2];
            res.tail_step = std::fmax(res.tail_step, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        prev[0] = tip[0];
        prev[1] = tip[1];
        prev[2] = tip[2];
    }
    miyura_destroy(inst);
    return res;
}

}  // namespace

TEST(relative_damping_does_not_drag_a_carried_chain) {
    const Result abs_d = run(false);
    const Result rel_d = run(true);
    CHECK(abs_d.finite && rel_d.finite);
    // absolute damping at lambda 43 /s holds the tip ~lambda v / omega^2 behind; relative damping only keeps the
    // start-up transient, which has decayed after 1 s
    CHECK(abs_d.carry_lag > 0.02f);
    CHECK(rel_d.carry_lag < 0.25f * abs_d.carry_lag);
}

TEST(relative_damping_still_settles_the_swing) {
    const Result rel_d = run(true);
    CHECK(rel_d.finite);
    CHECK(rel_d.max_swing > 0.005f);    // the sudden stop still throws the chain forward
    CHECK(rel_d.tail_step < 1.0e-4f);   // and it comes to rest within 1.5 s
}

TFW_MAIN()
