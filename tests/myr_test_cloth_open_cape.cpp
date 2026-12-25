// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

struct OpenGridMetrics {
    float max_flutter_z = 0.0f;
    float boundary_curl = 0.0f;
};

OpenGridMetrics run_open_grid_gust(bool anti_curl, float edge_boost) {
    const uint32_t C = 6u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        for (uint32_t c = 0; c < C; ++c) {
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = (static_cast<float>(c) - 2.5f) * 0.08f;
            rest[idx * 3u + 1u] = -0.08f * static_cast<float>(r);
            rest[idx * 3u + 2u] = 0.0f;
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_WIND | MIYURA_SHEET_FLAG_AERO |
               (anti_curl ? MIYURA_SHEET_FLAG_EDGE_ANTI_CURL : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.20f;
    sd.warp_compliance = 1.0e-4f;
    sd.weft_compliance = 0.05f;
    sd.shear_compliance = 0.2f;
    sd.bend_compliance = 4.0f;
    sd.edge_bend_boost = edge_boost;
    sd.damping_rate = 1.8f;
    sd.aero_drag = 1.2f;
    sd.aero_lift = 0.3f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.005f;
    sd.wind_response = 1.5f;
    sd.max_speed_mps = 15.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, 1.4f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    uint32_t p_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
    CHECK_EQ(p_cnt, (2u * C - 1u) * R);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    OpenGridMetrics m{};
    const uint32_t Cv = 2u * C - 1u;

    for (uint32_t k = 1u; k <= 60u; ++k) {
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, 1.4f, 0.0f);
        fb.in.frame_index = k;
        fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
        fb.has_wind = true;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST | MIYURA_WIND_FLAG_SPATIAL_PHASE;
        fb.wind.base_velocity_mps[0] = 2.0f;
        fb.wind.base_velocity_mps[2] = 4.5f;
        fb.wind.gust_amplitude_mps = 2.5f;
        fb.wind.gust_freq_hz = 1.5f;
        fb.wind.spatial_wave_number = 6.0f;
        fb.wind.turbulence_amplitude_mps = 1.0f;
        fb.wind.turbulence_freq_hz = 3.2f;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &out), MIYURA_OK);

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
        for (const auto& p : pts) {
            CHECK(std::isfinite(p.pos[0]) && std::isfinite(p.pos[1]) && std::isfinite(p.pos[2]));
        }

        const float tip_z = std::fabs(pts[(R - 1u) * Cv + (Cv / 2u)].pos[2]);
        if (tip_z > m.max_flutter_z) m.max_flutter_z = tip_z;

        // Measure free bottom-edge curvature (shortening of 2-hop boundary chord relative to rest 0.08 m)
        const float rest_2hop = 0.08f;
        float curl_frame = 0.0f;
        for (uint32_t cv = 0; cv + 2u < Cv; ++cv) {
            const auto& pa = pts[(R - 1u) * Cv + cv].pos;
            const auto& pb = pts[(R - 1u) * Cv + (cv + 2u)].pos;
            const float dx = pb[0] - pa[0], dy = pb[1] - pa[1], dz = pb[2] - pa[2];
            const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
            const float deficit = rest_2hop - d;
            if (deficit > 0.0f) curl_frame += deficit;
        }
        if (curl_frame > m.boundary_curl) m.boundary_curl = curl_frame;
    }

    miyura_destroy(inst);
    return m;
}

}  // namespace

TEST(cloth_open_grid_gust_flutter_and_edge_anti_curl) {
    const OpenGridMetrics no_boost = run_open_grid_gust(false, 1.0f);
    const OpenGridMetrics boosted = run_open_grid_gust(true, 12.0f);

    // Must clearly flutter in gusting wind
    CHECK(no_boost.max_flutter_z > 0.08f);
    CHECK(boosted.max_flutter_z > 0.08f);
    // EDGE_ANTI_CURL with higher edge_bend_boost visibly reduces free-edge curling
    CHECK(boosted.boundary_curl < no_boost.boundary_curl * 0.85f);
}

TFW_MAIN()
