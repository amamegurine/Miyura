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

}  // namespace

TEST(cloth_arm_sweep_high_speed_dent_and_rebound) {
    const uint32_t C = 12u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.16f + 0.04f * static_cast<float>(r);
        const float y = -0.075f * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
            rest[idx * 3u + 1u] = y;
            rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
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
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = 1u;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-5f;
    sd.weft_compliance = 5.0e-5f;
    sd.shear_compliance = 5.0e-4f;
    sd.bend_compliance = 2.0e-3f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 3.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.008f;
    sd.surface_friction = 0.2f;
    sd.max_speed_mps = 15.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    const float cap_r = 0.035f;
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.desc.collider_transform_slot_count = 1u;
    MiyuraColliderDesc arm = default_capsule_collider(0, 1u, 0.0f, 0.78f, -0.25f, 0.0f, 0.78f, 0.25f, cap_r);
    arm.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | MIYURA_COLL_FLAG_SWEPT_CCD;
    mb.colliders.push_back(arm);
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    // Warmup with capsule safely outside at x = +0.55
    FrameBuilder f0(1u, 1u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.coll_mats[0] = mat_translate(0.55f, 0.0f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 20u), MIYURA_OK);

    uint32_t p_cnt = 0u, e_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, &e_cnt), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);
    std::vector<MiyuraSheetDebugEdge> edges(e_cnt);
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, edges.data(), e_cnt, &e_cnt), MIYURA_OK);

    // Column 0 is on +X side; record its initial row-3 X position before sweep
    const uint32_t Cv = 2u * C;
    const float init_x = pts[3u * Cv + 0u].pos[0];

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    uint64_t total_swept_hits = 0u;
    float dented_x = init_x;

    // High-speed sweep inward (> 4 * cap_r = 0.14 m per step? Use 0.16 m/step over 2 frames: 0.55 -> 0.39 -> 0.23 -> 0.17)
    const float cx_seq[12] = {0.55f, 0.39f, 0.23f, 0.17f, 0.17f, 0.17f, 0.17f, 0.25f, 0.40f, 0.55f, 0.55f, 0.55f};
    for (int f = 0; f < 40; ++f) {
        const float cx = (f < 12) ? cx_seq[f] : 0.55f;
        FrameBuilder fb(1u, 1u);
        fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
        fb.coll_mats[0] = mat_translate(cx, 0.0f, 0.0f);
        fb.in.frame_index = static_cast<uint64_t>(f + 1);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &out), MIYURA_OK);

        MiyuraFrameStats st{};
        st.struct_size = sizeof st;
        CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_SHEET, 0, &st), MIYURA_OK);
        total_swept_hits += st.hit_counts[MIYURA_HIT_COLLIDER_SWEPT];

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);

        // Verify zero penetration of every warp edge against current capsule pose
        const float cap_a[3] = {cx, 0.78f, -0.25f};
        const float cap_b[3] = {cx, 0.78f, 0.25f};
        const float min_clear = cap_r + sd.thickness - 4.0e-3f;
        for (const auto& ed : edges) {
            if (ed.edge_kind != MIYURA_SHEET_DBG_EDGE_WARP) continue;
            const float d = seg_seg_dist(pts[ed.particle_a].pos, pts[ed.particle_b].pos, cap_a, cap_b);
            CHECK(d >= min_clear);
        }

        if (f == 5) {
            dented_x = pts[3u * Cv + 0u].pos[0];
        }
    }

    const float rebounded_x = pts[3u * Cv + 0u].pos[0];
    CHECK(total_swept_hits >= 1u);
    CHECK(dented_x < init_x - 0.05f);       // natural inward dent during arm contact
    CHECK(rebounded_x > dented_x + 0.02f);  // natural outward rebound after arm departs

    miyura_destroy(inst);
}

TFW_MAIN()
