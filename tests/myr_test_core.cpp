// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

TEST(core_abi2_validation_and_version_rejection) {
    ModelBuilder mb;
    mb.add_hanging_chain(4u, 0.06f, 0);

    MiyuraInstance* inst = nullptr;

    // 1. Wrong struct_size
    mb.desc.struct_size = 16u;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_STRUCT_SIZE);
    mb.desc.struct_size = sizeof(MiyuraModelDesc);

    // 2. Non-zero reserved0
    mb.desc.reserved0 = 1u;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_VALIDATION_FAILED);
    mb.desc.reserved0 = 0u;

    // 3. v1 ABI rejected with MIYURA_ERR_UNSUPPORTED_VERSION
    mb.desc.abi_major = 1u;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_UNSUPPORTED_VERSION);
    mb.desc.abi_major = MIYURA_ABI_MAJOR;

    // 4. sheet_count > 0 without sheets returns MIYURA_ERR_UNSUPPORTED_VERSION
    MiyuraVersionInfo vi{};
    vi.struct_size = sizeof vi;
    CHECK_EQ(miyura_query_version(&vi), MIYURA_OK);
    if ((vi.feature_flags & MIYURA_FEATURE_SHEET_SOLVER) == 0u) {
        mb.desc.sheet_count = 1u;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_UNSUPPORTED_VERSION);
        mb.desc.sheet_count = 0u;
    }

    // 5. Non-finite gravity rejected with MIYURA_ERR_NON_FINITE_INPUT
    mb.desc.gravity_mps2[1] = tfw::ffrom(0x7fc00000u);
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_NON_FINITE_INPUT);
    mb.desc.gravity_mps2[1] = -9.81f;

    // 6. The fields that took the chain's reserved words must be 0 without MIYURA_CHAIN_FLAG_MOVING_BODY
    mb.chains[0].air_damping = 7.0f;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_VALIDATION_FAILED);
    mb.chains[0].air_damping = 0.0f;

    // 7. Valid create succeeds
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    CHECK(inst != nullptr);
    miyura_destroy(inst);
}

TEST(core_wetness_monotonic_mass_and_damping) {
    // Higher wetness must monotonically increase damping (smaller swing overshoot/amplitude under wind/impulse)
    // AND increase effective mass (smaller response to fixed external wind/spring acceleration).
    auto run_wet = [](float wetness) {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(5u, 0.06f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND |
                              MIYURA_CHAIN_FLAG_AERO_DRAG | MIYURA_CHAIN_FLAG_WETNESS;
        mb.chains[c].stiffness_rate = 6.0f;
        mb.chains[c].damping_rate = 4.0f;
        mb.chains[c].aero_drag = 1.0f;
        mb.chains[c].wind_response = 1.0f;
        mb.chains[c].wetness = wetness;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        f0.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
        f0.finalize();
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

        OutputBuffer ob(mb.total_chain_nodes());
        float max_x = 0.0f;
        for (uint32_t k = 1u; k <= 40u; ++k) {
            FrameBuilder fb(1u, 0u);
            fb.roots[0] = mat_translate(0.0f, 1.5f, 0.0f);
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
            fb.wind.base_velocity_mps[0] = 6.0f;
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            float tip[3];
            ob.node_pos(4u, tip);
            if (tip[0] > max_x) max_x = tip[0];
        }
        miyura_destroy(inst);
        return max_x;
    };

    const float x_dry = run_wet(0.0f);
    const float x_mid = run_wet(0.5f);
    const float x_wet = run_wet(1.0f);
    CHECK(x_dry > x_mid + 0.005f);
    CHECK(x_mid > x_wet + 0.005f);
}

TEST(core_elliptical_cone_angular_speed_cap_and_pin_blend) {
    // 1. Asymmetric smooth elliptical cone limit + softness
    {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.10f, 0);
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_ANGLE_LIMIT;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 1.0f;
        mb.chains[c].wind_response = 4.0f;
        mb.chains[c].angle_limit_softness = 0.1f;
        mb.nodes[c][1].flags = MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        mb.nodes[c][1].cone_limit_pos_x = 0.25f;
        mb.nodes[c][1].cone_limit_neg_x = 0.25f;
        mb.nodes[c][1].cone_limit_pos_z = 0.25f;
        mb.nodes[c][1].cone_limit_neg_z = 0.25f;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);
        OutputBuffer ob(mb.total_chain_nodes());
        for (uint32_t k = 1u; k <= 30u; ++k) {
            FrameBuilder fb(1u, 0u);
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
            fb.wind.base_velocity_mps[0] = 20.0f;
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        }
        float p0[3], p1[3];
        ob.node_pos(0u, p0);
        ob.node_pos(1u, p1);
        const float dx = p1[0] - p0[0], dy = p1[1] - p0[1], dz = p1[2] - p0[2];
        const float ang = std::atan2(std::sqrt(dx * dx + dz * dz), -dy);
        CHECK(ang <= 0.251f);
        miyura_destroy(inst);
    }

    // 2. INERTIAL_PENDULUM angular speed limit
    {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.10f, 0);
        mb.chains[c].solver_profile = MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM;
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_WIND;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 0.0f;
        mb.chains[c].wind_response = 4.0f;
        mb.nodes[c][1].flags = MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED;
        mb.nodes[c][1].max_angular_speed = 3.0f;  // max 3.0 / 60 = 0.05 rad per frame
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);
        OutputBuffer ob(mb.total_chain_nodes());
        FrameBuilder fb(1u, 0u);
        fb.has_wind = true;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
        fb.wind.base_velocity_mps[0] = 50.0f;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float p0[3], p1[3];
        ob.node_pos(0u, p0);
        ob.node_pos(1u, p1);
        const float ang = std::atan2(std::fabs(p1[0] - p0[0]), -(p1[1] - p0[1]));
        CHECK(ang <= 0.051f);
        miyura_destroy(inst);
    }

    // 3. Pinning / Blend pulls tip toward PinTarget
    {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.10f, 0);
        mb.chains[c].flags = MIYURA_CHAIN_FLAG_GRAVITY;
        mb.chains[c].pin_blend_weight = 1.0f;
        mb.nodes[c][1].flags = MIYURA_NODE_FLAG_ALLOW_PIN_BLEND;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

        FrameBuilder fb(1u, 0u);
        MiyuraPinTarget pt{};
        pt.struct_size = sizeof pt;
        pt.body_kind = MIYURA_BODY_KIND_CHAIN;
        pt.body_index = 0u;
        pt.node_index = 1u;
        pt.target_pos[0] = 0.10f;
        pt.target_pos[1] = 0.0f;
        pt.target_pos[2] = 0.0f;
        pt.weight = 1.0f;
        fb.pins.push_back(pt);
        fb.finalize();
        OutputBuffer ob(mb.total_chain_nodes());
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float p1[3];
        ob.node_pos(1u, p1);
        CHECK(std::fabs(p1[0] - 0.10f) < 1e-4f);
        CHECK(std::fabs(p1[1]) < 1e-4f);
        miyura_destroy(inst);
    }

    // 4. Pinning / Blend with pin_blend_weight == 0.0f MUST exert zero pull (zero magic sentinel!)
    {
        ModelBuilder mb;
        const uint32_t c = mb.add_hanging_chain(2u, 0.10f, 0);
        mb.chains[c].flags = 0u;
        mb.chains[c].stiffness_rate = 0.0f;
        mb.chains[c].damping_rate = 0.0f;
        mb.chains[c].pin_blend_weight = 0.0f;
        mb.nodes[c][1].flags = MIYURA_NODE_FLAG_ALLOW_PIN_BLEND;
        mb.finalize();

        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        FrameBuilder f0(1u, 0u);
        CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

        FrameBuilder fb(1u, 0u);
        MiyuraPinTarget pt{};
        pt.struct_size = sizeof pt;
        pt.body_kind = MIYURA_BODY_KIND_CHAIN;
        pt.body_index = 0u;
        pt.node_index = 1u;
        pt.target_pos[0] = 0.10f;
        pt.target_pos[1] = 0.0f;
        pt.target_pos[2] = 0.0f;
        pt.weight = 1.0f;
        fb.pins.push_back(pt);
        fb.finalize();
        OutputBuffer ob(mb.total_chain_nodes());
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        float p1[3];
        ob.node_pos(1u, p1);
        CHECK(std::fabs(p1[0]) < 1e-6f);
        CHECK(std::fabs(p1[1] + 0.10f) < 1e-6f);
        miyura_destroy(inst);
    }
}

TEST(core_snapshot_v2_roundtrip_and_corruption) {
    ModelBuilder mb;
    mb.add_hanging_chain(6u, 0.06f, 0);
    mb.finalize();

    MiyuraInstance *a = nullptr, *b = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &a), MIYURA_OK);
    CHECK_EQ(miyura_create(&mb.desc, &b), MIYURA_OK);

    FrameBuilder f0(1u, 0u);
    CHECK_EQ(miyura_reset(a, &f0.in, 0u), MIYURA_OK);
    OutputBuffer oa(mb.total_chain_nodes()), ob(mb.total_chain_nodes());
    for (uint32_t k = 1u; k <= 15u; ++k) {
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.03f * static_cast<float>(k), 1.5f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    }

    size_t sz = 0u, wr = 0u;
    CHECK_EQ(miyura_snapshot_size(a, &sz), MIYURA_OK);
    std::vector<uint8_t> snap(sz);
    CHECK_EQ(miyura_snapshot_save(a, snap.data(), snap.size(), &wr), MIYURA_OK);
    CHECK_EQ(wr, sz);
    CHECK(std::memcmp(snap.data(), "MIYURAST", 8) == 0);

    // Corrupt 1 bit -> MIYURA_ERR_CORRUPT_SNAPSHOT
    std::vector<uint8_t> bad = snap;
    bad[bad.size() / 2u] ^= 0x01u;
    CHECK_EQ(miyura_snapshot_load(b, bad.data(), bad.size()), MIYURA_ERR_CORRUPT_SNAPSHOT);

    // Valid load -> bitwise identical continuation
    CHECK_EQ(miyura_snapshot_load(b, snap.data(), snap.size()), MIYURA_OK);
    for (uint32_t k = 16u; k <= 40u; ++k) {
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.45f, 1.5f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
        CHECK_EQ(tfw::first_diff(oa.chain_mats.data(), ob.chain_mats.data(),
                                 oa.chain_mats.size() * sizeof(float)), -1L);
    }

    miyura_destroy(a);
    miyura_destroy(b);
}

TFW_MAIN()
