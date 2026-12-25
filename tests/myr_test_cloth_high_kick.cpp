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

float seg_seg_dist(const float a0[3], const float a1[3], const float b0[3], const float b1[3]) {
    float best = 1.0e30f;
    for (int i = 0; i <= 16; ++i) {
        const float s = static_cast<float>(i) / 16.0f;
        const float px = a0[0] + s * (a1[0] - a0[0]);
        const float py = a0[1] + s * (a1[1] - a0[1]);
        const float pz = a0[2] + s * (a1[2] - a0[2]);
        const float ux = b1[0] - b0[0], uy = b1[1] - b0[1], uz = b1[2] - b0[2];
        const float uu = ux * ux + uy * uy + uz * uz;
        float t = (uu > 1e-12f) ? (((px - b0[0]) * ux + (py - b0[1]) * uy + (pz - b0[2]) * uz) / uu) : 0.0f;
        if (t < 0.0f) t = 0.0f;
        if (t > 1.0f) t = 1.0f;
        const float qx = b0[0] + t * ux, qy = b0[1] + t * uy, qz = b0[2] + t * uz;
        const float dx = px - qx, dy = py - qy, dz = pz - qz;
        const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (d < best) best = d;
    }
    return best;
}

Mat4 mat_rot_x(double angle_rad, float tx, float ty, float tz) {
    Mat4 m = mat_identity();
    const float c = static_cast<float>(std::cos(angle_rad));
    const float s = static_cast<float>(std::sin(angle_rad));
    m.m[5] = c;
    m.m[6] = -s;
    m.m[9] = s;
    m.m[10] = c;
    m.m[3] = tx;
    m.m[7] = ty;
    m.m[11] = tz;
    return m;
}

}  // namespace

TEST(cloth_high_kick_110_deg_smooth_lift_no_tunnel) {
    const uint32_t C = 12u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.14f + 0.035f * static_cast<float>(r);
        const float y = -0.09f * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = static_cast<float>(rad * std::sin(th));
            rest[idx * 3u + 1u] = y;
            rest[idx * 3u + 2u] = static_cast<float>(rad * std::cos(th));  // col 0 is front (+Z)
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_CLOSED_RING;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_SWEPT_CCD;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 6u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = 1u;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-4f;
    sd.weft_compliance = 0.02f;
    sd.shear_compliance = 0.1f;
    sd.bend_compliance = 1.5f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 3.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.008f;
    sd.surface_friction = 0.15f;
    sd.max_speed_mps = 15.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    // Leg capsule hinged at hip (0, 0.88, 0) -- 12 cm below pinned row 0 -- radius 0.055 m
    const float leg_r = 0.055f;
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.desc.collider_transform_slot_count = 1u;
    MiyuraColliderDesc leg = default_capsule_collider(0, 1u, 0.0f, -0.02f, 0.0f, 0.0f, -0.38f, 0.0f, leg_r);
    leg.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | MIYURA_COLL_FLAG_SWEPT_CCD;
    mb.colliders.push_back(leg);
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder f0(1u, 1u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.coll_mats[0] = mat_rot_x(0.0, 0.0f, 0.88f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 15u), MIYURA_OK);

    uint32_t p_cnt = 0u, e_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, &e_cnt), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);
    std::vector<MiyuraSheetDebugEdge> edges(e_cnt);
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, edges.data(), e_cnt, &e_cnt), MIYURA_OK);

    const uint32_t Cv = 2u * C;
    const float init_front_y = pts[(R - 1u) * Cv + 0u].pos[1];

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    // Swing leg smoothly from 0 deg to +110 deg (front kick toward +Z/+Y) over 22 frames, hold 10 frames
    const double max_rad = 110.0 * kPi / 180.0;
    float max_front_y = init_front_y;
    for (int f = 1; f <= 32; ++f) {
        const double frac = (f <= 22) ? (static_cast<double>(f) / 22.0) : 1.0;
        const double ang = -frac * max_rad;  // rot_x(-ang) swings -Y toward +Z and up toward +Y!
        const Mat4 M_leg = mat_rot_x(ang, 0.0f, 0.88f, 0.0f);

        FrameBuilder fb(1u, 1u);
        fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
        fb.coll_mats[0] = M_leg;
        fb.in.frame_index = static_cast<uint64_t>(f);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &out), MIYURA_OK);

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);

        // Compute world capsule endpoints
        const float a_loc[3] = {0.0f, -0.02f, 0.0f};
        const float b_loc[3] = {0.0f, -0.38f, 0.0f};
        float a_w[3], b_w[3];
        for (int r = 0; r < 3; ++r) {
            a_w[r] = M_leg.m[r * 4 + 0] * a_loc[0] + M_leg.m[r * 4 + 1] * a_loc[1] +
                     M_leg.m[r * 4 + 2] * a_loc[2] + M_leg.m[r * 4 + 3];
            b_w[r] = M_leg.m[r * 4 + 0] * b_loc[0] + M_leg.m[r * 4 + 1] * b_loc[1] +
                     M_leg.m[r * 4 + 2] * b_loc[2] + M_leg.m[r * 4 + 3];
        }

        const float min_clear = leg_r + sd.thickness - 5.0e-3f;
        for (const auto& p : pts) {
            CHECK(std::isfinite(p.pos[0]) && std::isfinite(p.pos[1]) && std::isfinite(p.pos[2]));
        }
        for (const auto& ed : edges) {
            if (ed.edge_kind != MIYURA_SHEET_DBG_EDGE_WARP) continue;
            const float d = seg_seg_dist(pts[ed.particle_a].pos, pts[ed.particle_b].pos, a_w, b_w);
            CHECK(d >= min_clear);
            // No local stretch blowup
            const float dx = pts[ed.particle_b].pos[0] - pts[ed.particle_a].pos[0];
            const float dy = pts[ed.particle_b].pos[1] - pts[ed.particle_a].pos[1];
            const float dz = pts[ed.particle_b].pos[2] - pts[ed.particle_a].pos[2];
            const float cur_l = std::sqrt(dx * dx + dy * dy + dz * dz);
            CHECK(cur_l < 0.14f);
        }

        const float fy = pts[(R - 1u) * Cv + 0u].pos[1];
        if (fy > max_front_y) max_front_y = fy;
    }

    // Front hem must be lifted smoothly upward by > 18 cm during 110-deg kick
    CHECK(max_front_y > init_front_y + 0.18f);

    miyura_destroy(inst);
}

TFW_MAIN()
