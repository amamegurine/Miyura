// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t C = 12u, R = 5u;
constexpr float kTopR = 0.15f, kHemR = 0.25f, kRowDy = 0.08f;

struct Result {
    float hem_r = 0.0f;      // mean hem radius after the run
    float tail_step = 0.0f;  // largest frame-to-frame hem particle displacement over the last 20 frames
    bool finite = true;
    float min_particle_y = 1.0e9f;  // lowest sheet particle over the run
    float min_bone_y = 1.0e9f;      // lowest output sheet bone position over the run
};

// Cotton-like fabric (SI tier values), root fixed or swinging sideways; 120 frames at 60 Hz.
// ground_y > -1e8: a horizontal ground plane (normal +Y) at that height, margin 0.012 m, full stiffness.
Result run_flared_ring(bool rest_shape, bool swing, float ground_y = -1.0e9f, float root_y = 1.0f) {
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = kTopR + (kHemR - kTopR) * static_cast<float>(r) / static_cast<float>(R - 1u);
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
            rest[idx * 3u + 1u] = -kRowDy * static_cast<float>(r);
            rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }
    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_CLOSED_RING;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | (rest_shape ? MIYURA_SHEET_FLAG_REST_SHAPE : 0u) |
               (ground_y > -1.0e8f ? MIYURA_SHEET_FLAG_GROUND : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.18f;
    sd.warp_compliance = 5.0e-6f;
    sd.weft_compliance = 1.5e-5f;
    sd.shear_compliance = 3.0e-4f;
    sd.bend_compliance = 1.2e-2f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 2.6f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.004f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    if (ground_y > -1.0e8f) {
        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
        mb.ground.normal[0] = 0.0f;
        mb.ground.normal[1] = 1.0f;
        mb.ground.normal[2] = 0.0f;
        mb.ground.offset = ground_y;
        mb.ground.margin = 0.012f;
        mb.ground.stiffness_scale = 1.0f;
    }
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    Result res;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return res;

    FrameBuilder f0(1u, 0u);
    f0.roots[0] = mat_translate(0.0f, root_y, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(0u);
    std::vector<float> sb(C * R * 16u, 0.0f);
    ob.out.sheet_bone_capacity = C * R;
    ob.out.out_sheet_bone_transforms_4x4 = sb.data();
    uint32_t p_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);
    std::vector<float> prev(p_cnt * 3u, 0.0f);

    const uint32_t frames = 120u;
    for (uint32_t k = 1u; k <= frames; ++k) {
        FrameBuilder fb(1u, 0u);
        const float x = swing ? 0.15f * static_cast<float>(std::sin(2.0 * kPi * 1.5 * k / 60.0)) * (k <= 60u ? 1.0f : 0.0f) : 0.0f;
        fb.roots[0] = mat_translate(x, root_y, 0.0f);
        fb.in.frame_index = k;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
        // hem = the lowest particles (last virtual row)
        float y_min = 1.0e9f;
        for (uint32_t q = 0; q < p_cnt; ++q) y_min = std::fmin(y_min, pts[q].pos[1]);
        res.min_particle_y = std::fmin(res.min_particle_y, y_min);
        for (uint32_t q = 0; q < C * R; ++q) res.min_bone_y = std::fmin(res.min_bone_y, sb[q * 16u + 7u]);
        float sum_r = 0.0f;
        uint32_t n = 0u;
        for (uint32_t q = 0; q < p_cnt; ++q) {
            const float* sp = pts[q].pos;
            if (!(std::isfinite(sp[0]) && std::isfinite(sp[1]) && std::isfinite(sp[2]))) res.finite = false;
            if (sp[1] < y_min + 0.02f) {
                const float dx = sp[0] - x;
                sum_r += std::sqrt(dx * dx + sp[2] * sp[2]);
                ++n;
            }
            if (k + 20u > frames && k > 1u) {
                const float ex = sp[0] - prev[q * 3u], ey = sp[1] - prev[q * 3u + 1u], ez = sp[2] - prev[q * 3u + 2u];
                const float st = std::sqrt(ex * ex + ey * ey + ez * ez);
                if (st > res.tail_step) res.tail_step = st;
            }
            prev[q * 3u] = sp[0];
            prev[q * 3u + 1u] = sp[1];
            prev[q * 3u + 2u] = sp[2];
        }
        res.hem_r = n ? sum_r / static_cast<float>(n) : 0.0f;
    }
    miyura_destroy(inst);
    return res;
}

}  // namespace

TEST(rest_shape_holds_a_flared_ring_and_settles) {
    const Result off = run_flared_ring(false, false);
    const Result on = run_flared_ring(true, false);
    CHECK(off.finite && on.finite);
    // cotton: static droop per row g / w^2 = 9.81 * 1.2e-2 * 0.18 ~ 2.1 cm. Edge lengths alone keep most of this flare
    // (off: ~24.5 cm) but leave an undamped wobble after 2 s; the restore holds the flare and the drape comes to rest.
    CHECK(on.hem_r > kHemR - 0.01f);
    CHECK(on.hem_r >= off.hem_r);
    CHECK(on.tail_step < 1.0e-5f);
    CHECK(off.tail_step > 10.0f * on.tail_step);
}

TEST(rest_shape_settles_after_a_swing) {
    // 1 s of 15 cm sideways swing, then 1 s still: the restoring mode is critically damped, so the ring settles.
    const Result on = run_flared_ring(true, true);
    CHECK(on.finite);
    CHECK(on.hem_r > kHemR - 0.04f);
    CHECK(on.tail_step < 5.0e-4f);
}

TEST(sheet_ground_holds_particles_and_output_bones) {
    // Root lowered so the hem (32 cm below the root) would hang 7 cm under the ground: every particle and every output
    // sheet bone must stay at or above ground + margin + thickness (Core S6 investigation).
    const float ground_y = 0.75f;
    const Result r = run_flared_ring(true, true, ground_y, 0.93f);  // hem rest height 0.93 - 0.32 = 0.61 m
    const float floor_y = ground_y + 0.012f + 0.004f - 1.0e-4f;
    CHECK(r.finite);
    CHECK(r.min_particle_y >= floor_y);
    CHECK(r.min_bone_y >= floor_y);
}

TFW_MAIN()
