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

constexpr float kCone = 0.7f;  // 40.1 degrees
constexpr uint32_t kN = 5u;

struct Bend {
    std::vector<float> deg;   // bend of the first segment, per frame
    std::vector<float> last;  // node matrices of the last frame
};

// A strip hanging from a still root; a sideways wind acceleration for 1.5 s, then nothing.
Bend blow(float push, float cone, float soft, bool cushion, uint32_t substeps = 1u, uint32_t frames = 240u) {
    Bend b;
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(kN, 0.10f);
    MiyuraChainDesc& ch = mb.chains[c];
    ch.solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING |
               (cone > 0.0f ? MIYURA_CHAIN_FLAG_ANGLE_LIMIT : 0u) | (cushion ? MIYURA_CHAIN_FLAG_CONE_CUSHION : 0u);
    ch.stiffness_rate = 14.0f;
    ch.damping_rate = 25.2f;
    ch.gravity_scale = 0.8f;
    ch.wind_response = 1.0f;
    ch.angle_limit_softness = soft;
    for (uint32_t i = 1; i < kN; ++i) {
        MiyuraChainNodeDesc& n = mb.nodes[c][i];
        n.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        n.cone_limit_pos_x = n.cone_limit_neg_x = n.cone_limit_pos_z = n.cone_limit_neg_z = cone;
    }
    mb.time_cfg.fixed_dt_seconds = 1.0f / (60.0f * static_cast<float>(substeps));
    mb.time_cfg.max_substeps = substeps + 1u;
    mb.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return b;
    OutputBuffer ob(kN);
    for (uint32_t f = 0; f <= frames; ++f) {
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_identity();
        fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.has_wind = f <= 90u;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
        fb.wind.base_velocity_mps[2] = push;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float a[3], p[3];
        ob.node_pos(0u, a);
        ob.node_pos(1u, p);
        b.deg.push_back(std::atan2(std::hypot(p[0] - a[0], p[2] - a[2]), a[1] - p[1]) * 57.29578f);
    }
    miyura_destroy(inst);
    b.last = ob.chain_mats;
    return b;
}

float top(const Bend& b) { return *std::max_element(b.deg.begin(), b.deg.end()); }
size_t frames_to_half(const Bend& b) {  // after the push ends
    size_t f = 91u;
    while (f < b.deg.size() && b.deg[f] > 0.5f * b.deg[90]) ++f;
    return f - 90u;
}

}  // namespace

TEST(a_steady_push_reaches_the_bend_it_would_without_a_limit) {
    const float freely = blow(15.0f, 0.0f, 0.0f, false).deg[90];
    const float pulled = blow(15.0f, kCone, 0.6f, false).deg[90], cushioned = blow(15.0f, kCone, 0.6f, true).deg[90];
    std::printf("  no limit %.1f, pushed back %.1f, cushion %.1f degrees (cone 40.1)\n", static_cast<double>(freely),
                static_cast<double>(pulled), static_cast<double>(cushioned));
    CHECK(freely < 38.0f);  // inside the cone
    CHECK(pulled < freely - 8.0f);
    CHECK(cushioned > freely - 1.0f && cushioned < freely + 0.1f);
}

TEST(the_cone_is_never_passed) {
    for (float push : {60.0f, 150.0f, 400.0f}) {
        CHECK(top(blow(push, 0.0f, 0.0f, false)) > 60.0f);
        for (float soft : {0.0f, 0.3f, 0.6f, 1.0f}) {
            const Bend b = blow(push, kCone, soft, true);
            CHECK(top(b) < 40.11f + 0.05f);
            CHECK(b.deg[90] > 39.0f);
        }
    }
}

TEST(the_bend_does_not_depend_on_the_substep) {
    for (float push : {15.0f, 40.0f}) {
        const float one = blow(push, kCone, 0.6f, true, 1u).deg[90], four = blow(push, kCone, 0.6f, true, 4u).deg[90];
        const float old1 = blow(push, kCone, 0.6f, false, 1u).deg[90], old4 = blow(push, kCone, 0.6f, false, 4u).deg[90];
        std::printf("  push %.0f: %.1f / %.1f degrees with 1 / 4 substeps (before %.1f / %.1f)\n", static_cast<double>(push),
                    static_cast<double>(one), static_cast<double>(four), static_cast<double>(old1), static_cast<double>(old4));
        CHECK(std::fabs(one - four) < 1.0f);
    }
}

TEST(the_way_back_is_free) {
    for (float push : {15.0f, 60.0f, 150.0f}) {
        const size_t hard = frames_to_half(blow(push, kCone, 0.0f, true)), soft = frames_to_half(blow(push, kCone, 0.6f, true));
        CHECK(soft <= hard + 1u);
    }
}

TEST(inside_the_free_range_nothing_changes) {
    const Bend off = blow(4.0f, kCone, 0.6f, false), on = blow(4.0f, kCone, 0.6f, true);  // under 16 degrees
    CHECK(top(off) < 15.0f);
    CHECK(!on.last.empty() && off.deg == on.deg && std::memcmp(off.last.data(), on.last.data(), on.last.size() * sizeof(float)) == 0);
}

TFW_MAIN()
