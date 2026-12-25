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
    for (int i = 0; i <= 20; ++i) {
        const float s = static_cast<float>(i) / 20.0f;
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

struct SparseRunResult {
    uint32_t particle_count = 0u;
    float min_edge_dist = 1.0e9f;
    float mid_dent_x = 0.0f;
    float col0_r1_x = 0.0f;
    float col0_r2_x = 0.0f;
    float min_col0_r1_x = 1.0e9f;
    uint64_t swept_hits = 0u;
};

SparseRunResult run_sparse_16cm_sweep(uint32_t subdiv_level, bool auto_warp) {
    // Sparse 3-row closed ring with EXACT 16 cm (0.16 m) real row spacing!
    // Row 0 at y = 1.00 (pinned), Row 1 at y = 0.84, Row 2 at y = 0.68.
    const uint32_t C = 10u, R = 3u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.18f + 0.04f * static_cast<float>(r);
        const float y = -0.16f * static_cast<float>(r);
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
    sd.subdiv_level = subdiv_level;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_SWEPT_CCD |
               (auto_warp ? MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = 1u;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-4f;
    sd.weft_compliance = 0.05f;
    sd.shear_compliance = 0.25f;
    sd.bend_compliance = 2.5f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 3.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.006f;
    sd.surface_friction = 0.2f;
    sd.max_speed_mps = 15.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    // Thin 2.5 cm radius forearm capsule sweeping directly through the middle of the 16 cm gap (y = 0.76)!
    const float cap_r = 0.025f;
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.desc.collider_transform_slot_count = 1u;
    MiyuraColliderDesc cap = default_capsule_collider(0, 1u, 0.0f, 0.76f, -0.22f, 0.0f, 0.76f, 0.22f, cap_r);
    cap.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | MIYURA_COLL_FLAG_SWEPT_CCD;
    mb.colliders.push_back(cap);
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder f0(1u, 1u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.coll_mats[0] = mat_translate(0.45f, 0.0f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 15u), MIYURA_OK);

    uint32_t p_cnt = 0u, e_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, &e_cnt), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);
    std::vector<MiyuraSheetDebugEdge> edges(e_cnt);
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, edges.data(), e_cnt, &e_cnt), MIYURA_OK);

    SparseRunResult res{};
    res.particle_count = p_cnt;

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    // Sweep rapidly from x = +0.45 -> +0.32 -> +0.19 -> +0.15 (> 5 * radius per frame!), then hold so hem wraps
    const float cx_seq[4] = {0.45f, 0.32f, 0.19f, 0.15f};
    for (int f = 0; f < 28; ++f) {
        const float cx = (f < 4) ? cx_seq[f] : 0.15f;
        FrameBuilder fb(1u, 1u);
        fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
        fb.coll_mats[0] = mat_translate(cx, 0.0f, 0.0f);
        fb.in.frame_index = static_cast<uint64_t>(f + 1);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &out), MIYURA_OK);

        MiyuraFrameStats st{};
        st.struct_size = sizeof st;
        CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_SHEET, 0, &st), MIYURA_OK);
        res.swept_hits += st.hit_counts[MIYURA_HIT_COLLIDER_SWEPT];

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
        const float cap_a[3] = {cx, 0.76f, -0.22f};
        const float cap_b[3] = {cx, 0.76f, 0.22f};
        for (const auto& ed : edges) {
            if (ed.edge_kind != MIYURA_SHEET_DBG_EDGE_WARP) continue;
            const float d = seg_seg_dist(pts[ed.particle_a].pos, pts[ed.particle_b].pos, cap_a, cap_b);
            if (d < res.min_edge_dist) res.min_edge_dist = d;
        }
        const uint32_t Cv_l = (subdiv_level == 1u) ? (2u * C) : C;
        const uint32_t rs_l = (subdiv_level == 1u && auto_warp) ? 2u : 1u;
        const float r1x_now = pts[(1u * rs_l) * Cv_l + 0u].pos[0];
        if (r1x_now < res.min_col0_r1_x) res.min_col0_r1_x = r1x_now;
    }

    const uint32_t Cv = (subdiv_level == 1u) ? (2u * C) : C;
    const uint32_t rs = (subdiv_level == 1u && auto_warp) ? 2u : 1u;
    res.col0_r1_x = pts[(1u * rs) * Cv + 0u].pos[0];
    res.col0_r2_x = pts[(2u * rs) * Cv + 0u].pos[0];
    res.mid_dent_x = (rs == 2u) ? pts[3u * Cv + 0u].pos[0] : (0.5f * (res.col0_r1_x + res.col0_r2_x));

    miyura_destroy(inst);
    return res;
}

}  // namespace

TEST(cloth_sparse_16cm_row_arm_sweep_zero_tunnel_and_auto_warp_subdiv) {
    // 1. subdiv_level == 0: warp-edge vs swept-capsule CCD strictly prevents tunneling across 16 cm gap!
    const SparseRunResult r0 = run_sparse_16cm_sweep(0u, false);
    CHECK_EQ(r0.particle_count, 10u * 3u);
    CHECK(r0.swept_hits >= 1u);
    CHECK(r0.min_edge_dist >= (0.025f + 0.006f) - 3.0e-3f);
    // Column 0 pushed to -X side of capsule (cx=0.15, radius+thickness=0.031 -> x <= 0.125!)
    CHECK(r0.mid_dent_x < 0.125f);

    // 2. subdiv_level == 1 + AUTO_WARP_SUBDIV: auto-inserts virtual warp rows (2*C*(2*R-1) = 100),
    // forms natural local concave dent at y = 0.76 with zero tunneling!
    const SparseRunResult r1 = run_sparse_16cm_sweep(1u, true);
    CHECK_EQ(r1.particle_count, 2u * 10u * (2u * 3u - 1u));
    CHECK(r1.swept_hits >= 1u);
    CHECK(r1.min_edge_dist >= (0.025f + 0.006f) - 3.0e-3f);
    CHECK(r1.mid_dent_x < 0.125f);
    // Natural local dent: virtual midpoint at y=0.76 indents inward past real row 1 and avoids
    // rigidly slamming real row 1 as far inward during impact as the unsubdivided coarse chord
    CHECK(r1.mid_dent_x < r1.col0_r1_x - 0.015f);
    CHECK(r1.min_col0_r1_x > r0.min_col0_r1_x + 0.01f);
}

TFW_MAIN()
