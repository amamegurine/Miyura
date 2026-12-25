// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct GroundSlideResult {
    float min_signed_d = 1.0e9f;
    float frame1_min_d = 1.0e9f;
    float peak_rebound = 0.0f;
    float slide_speed = 0.0f;
};

GroundSlideResult run_sheet_ground(float stiffness_scale, float restitution, bool friction, float wind_x,
                                   bool flat_drop, uint32_t frames) {
    const uint32_t C = 8u, R = 4u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.14f + 0.03f * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            if (flat_drop) {
                // Open strip tilted 45 deg upward from low pivot so free rows fall fast onto y = 0.01 and rebound cleanly
                rest[idx * 3u + 0u] = 0.08f * 0.70710678f * static_cast<float>(r);
                rest[idx * 3u + 1u] = 0.08f * 0.70710678f * static_cast<float>(r);
                rest[idx * 3u + 2u] = (static_cast<float>(c) - 3.5f) * 0.05f;
            } else {
                rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
                rest[idx * 3u + 1u] = -0.09f * static_cast<float>(r);
                rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
            }
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = flat_drop ? MIYURA_SHEET_TOPO_OPEN_GRID : MIYURA_SHEET_TOPO_CLOSED_RING;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_GROUND |
               ((wind_x != 0.0f) ? MIYURA_SHEET_FLAG_WIND : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-4f;
    sd.weft_compliance = (wind_x != 0.0f) ? 0.3f : 5.0e-5f;
    sd.shear_compliance = (wind_x != 0.0f) ? 0.8f : 2.0e-4f;
    sd.bend_compliance = flat_drop ? 10.0f : 2.0f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = flat_drop ? 0.0f : 0.4f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.01f;
    sd.surface_friction = 0.0f;
    sd.wind_response = (wind_x != 0.0f) ? 1.5f : 0.0f;
    sd.max_speed_mps = 15.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | (friction ? MIYURA_GROUND_FLAG_TANGENT_FRICTION : 0u);
    mb.ground.normal[0] = 0.0f;
    mb.ground.normal[1] = 1.0f;
    mb.ground.normal[2] = 0.0f;
    mb.ground.offset = 0.0f;
    mb.ground.margin = 0.0f;
    mb.ground.restitution = restitution;
    mb.ground.static_friction = 0.8f;
    mb.ground.dynamic_friction = 0.6f;
    mb.ground.stiffness_scale = stiffness_scale;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    // Start low enough that bottom rows rest with slack on ground (crouch pose y = 0.14 vs height 0.27 m)
    const float start_y = flat_drop ? 0.08f : ((wind_x != 0.0f) ? 0.12f : 0.20f);
    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, start_y, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    uint32_t p_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    GroundSlideResult res{};
    bool hit_seen = false;
    const uint32_t Cv = flat_drop ? (2u * C - 1u) : (2u * C);
    const uint32_t track_idx = (R - 1u) * Cv + (Cv / 2u);

    for (uint32_t k = 1u; k <= frames; ++k) {
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, start_y, 0.0f);
        fb.in.frame_index = k;
        if (wind_x != 0.0f) {
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
            fb.wind.base_velocity_mps[0] = wind_x;
        }
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &out), MIYURA_OK);

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
        float f_min = 1.0e9f;
        for (const auto& p : pts) {
            const float d = p.pos[1] - sd.thickness;
            if (d < f_min) f_min = d;
        }
        if (k == 1u) res.frame1_min_d = f_min;
        if (f_min < res.min_signed_d) res.min_signed_d = f_min;

        const float ty = pts[track_idx].pos[1];
        if (ty <= sd.thickness + 0.002f) hit_seen = true;
        if (hit_seen && k <= 60u && ty > res.peak_rebound) res.peak_rebound = ty;

        // Average bottom-row X displacement along ground under lateral wind
        float avg_x = 0.0f;
        for (uint32_t cv = 0; cv < Cv; ++cv) {
            avg_x += pts[(R - 1u) * Cv + cv].pos[0];
        }
        avg_x /= static_cast<float>(Cv);
        if (std::fabs(avg_x) > res.slide_speed) res.slide_speed = std::fabs(avg_x);
    }

    miyura_destroy(inst);
    return res;
}

}  // namespace

TEST(cloth_ground_slide_stiffness_restitution_and_coulomb_friction) {
    // 1. Hard ground (stiffness_scale = 1.0) zero penetration vs soft ground (stiffness_scale = 0.5) cushion
    const GroundSlideResult hard = run_sheet_ground(1.0f, 0.0f, true, 0.0f, false, 30u);
    const GroundSlideResult soft = run_sheet_ground(0.5f, 0.0f, true, 0.0f, false, 30u);
    CHECK(hard.min_signed_d >= -1.0e-5f);
    CHECK(soft.frame1_min_d < hard.frame1_min_d - 0.01f);

    // 2. Restitution = 0.0 vs 0.65 on flat cloth drop onto ground
    const GroundSlideResult reb0 = run_sheet_ground(1.0f, 0.0f, false, 0.0f, true, 70u);
    const GroundSlideResult reb6 = run_sheet_ground(1.0f, 0.65f, false, 0.0f, true, 70u);
    CHECK(reb0.min_signed_d >= -1.0e-5f);
    CHECK(reb6.min_signed_d >= -1.0e-5f);
    CHECK(reb6.peak_rebound > reb0.peak_rebound + 0.01f);

    // 3. Tangential Coulomb friction resists lateral sliding across ground under side wind
    const GroundSlideResult no_f = run_sheet_ground(1.0f, 0.0f, false, 8.0f, false, 45u);
    const GroundSlideResult with_f = run_sheet_ground(1.0f, 0.0f, true, 8.0f, false, 45u);
    CHECK(no_f.slide_speed > 0.03f);
    CHECK(with_f.slide_speed < no_f.slide_speed * 0.65f);
}

TFW_MAIN()
