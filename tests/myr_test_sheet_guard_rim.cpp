// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

// A still sheet, 5 rows 8 cm apart from y = 0 down to -0.32: open, 6 columns over 40 cm in the plane z = 0, or a ring of 12
// columns and radius 13 cm. A guarded chain of n nodes, 5 cm apart, starts at `at`; push: gravity along z. Largest distance in
// mm of a node from where it hangs without the guard.
float moved(bool closed, float x, float y, float z, bool facing, uint32_t n = 4u, float push = 0.0f, float* last_z = nullptr) {
    const uint32_t C = closed ? 12u : 6u, R = 5u;
    std::vector<float> rest;
    for (uint32_t r = 0; r < R; ++r)
        for (uint32_t c = 0; c < C; ++c) {
            const float a = 6.2831853f * static_cast<float>(c) / static_cast<float>(C);
            rest.insert(rest.end(), {closed ? 0.13f * std::cos(a) : 0.08f * (static_cast<float>(c) - 2.5f), -0.08f * static_cast<float>(r),
                                     closed ? 0.13f * std::sin(a) : 0.0f});
        }
    const std::vector<uint32_t> nf(static_cast<size_t>(C) * R, MIYURA_SHEET_NODE_FLAG_PINNED);
    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = closed ? MIYURA_SHEET_TOPO_CLOSED_RING : MIYURA_SHEET_TOPO_OPEN_GRID;
    sd.subdiv_level = 1u;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 1u;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.18f;
    sd.edge_bend_boost = 1.0f;
    sd.thickness = 0.008f;
    sd.max_speed_mps = 30.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nf.data();
    std::vector<float> pos[2];
    for (int guard = 0; guard < 2; ++guard) {
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 2u;
        const uint32_t c = mb.add_hanging_chain(n, 0.05f, 1);
        MiyuraChainDesc& ch = mb.chains[c];
        ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | (guard ? MIYURA_CHAIN_FLAG_SHEET_GUARD : 0u) |
                   (facing ? MIYURA_CHAIN_FLAG_GUARD_FACING : 0u);
        ch.sheet_guard_mask = 1u;
        ch.stiffness_rate = 14.0f;
        ch.damping_rate = 25.0f;
        for (MiyuraChainNodeDesc& nd : mb.nodes[c]) nd.radius = 0.01f;
        mb.desc.gravity_mps2[2] = push;
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        if (!inst) return 1.0e9f;
        OutputBuffer ob(n);
        for (uint32_t f = 0; f <= 90u; ++f) {
            FrameBuilder fb(2u, 0u);
            fb.roots[0] = mat_identity();
            fb.roots[1] = mat_translate(x, y, z);
            fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        }
        miyura_destroy(inst);
        for (uint32_t i = 0; i < n; ++i) {
            float p[3];
            ob.node_pos(i, p);
            pos[guard].insert(pos[guard].end(), p, p + 3);
        }
    }
    float worst = 0.0f;
    for (size_t k = 0; k < pos[0].size(); k += 3u)
        worst = std::max(worst, std::sqrt((pos[0][k] - pos[1][k]) * (pos[0][k] - pos[1][k]) + (pos[0][k + 1] - pos[1][k + 1]) * (pos[0][k + 1] - pos[1][k + 1]) +
                                          (pos[0][k + 2] - pos[1][k + 2]) * (pos[0][k + 2] - pos[1][k + 2])));
    if (last_z) *last_z = pos[1].back();
    return 1000.0f * worst;
}

}  // namespace

TEST(a_chain_beside_an_open_sheet_is_left_alone) {
    for (float gap : {0.03f, 0.06f}) {
        const float before = moved(false, 0.2f + gap, -0.02f, 0.0f, false), now = moved(false, 0.2f + gap, -0.02f, 0.0f, true);
        std::printf("  %.0f cm beside the edge: moved %.1f mm before, %.1f mm now\n", static_cast<double>(100.0f * gap),
                    static_cast<double>(before), static_cast<double>(now));
        CHECK(before > 30.0f);
        CHECK_EQ(now, 0.0f);
    }
}

TEST(a_chain_below_the_hem_is_left_alone) {
    for (bool closed : {false, true}) {
        const float x = closed ? 0.13f : 0.0f;
        const float before = moved(closed, x, -0.32f, 0.0f, false, 3u), now = moved(closed, x, -0.32f, 0.0f, true, 3u);
        std::printf("  below the hem of %s sheet: moved %.1f mm before, %.1f mm now\n", closed ? "a closed" : "an open",
                    static_cast<double>(before), static_cast<double>(now));
        CHECK(before > 20.0f);
        CHECK_EQ(now, 0.0f);
    }
}

TEST(a_chain_in_front_is_still_held_on_its_side) {
    float z = 0.0f;
    CHECK(moved(false, 0.0f, -0.02f, 0.05f, true, 4u, -12.0f, &z) > 1.0f);  // pressed from the front
    CHECK(z > 0.017f);
    CHECK(moved(false, 0.0f, -0.02f, -0.05f, true, 4u, 12.0f, &z) > 1.0f);  // from behind
    CHECK(z < -0.017f);
    CHECK(moved(true, 0.0f, -0.02f, 0.18f, true, 4u, -12.0f, &z) > 1.0f);  // outside a ring
    CHECK(z > 0.13f + 0.005f);
}

TFW_MAIN()
