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
constexpr uint32_t C = 8u, R = 4u;
constexpr float kRad = 0.2f, kRowDy = 0.08f, kHipY = 1.0f, kLegX = 0.1f;
bool g_rotation = false;  // MIYURA_SHEET_ATTACH_FLAG_ROTATION on every column

struct Run {
    std::vector<float> top;  // real top-row particle positions after the run (C * 3)
    float max_seam = 0.0f;   // largest weft gap between neighbouring top-row particles over the run
    bool finite = true;
};

// Ring of C columns around the hips (slot 0). Columns with cos(theta) > 0 hang from the right leg (slot 1, x = +0.1),
// the others from the left leg (slot 2, x = -0.1). The left leg swings forward by `stride` (+z) over 30 frames.
Run run(bool attach, float stride, uint32_t subdiv, double left_roll = 0.0) {
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    std::vector<MiyuraSheetColumnAttach> ca(C);
    for (uint32_t r = 0; r < R; ++r) {
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * (c + 0.5)) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = static_cast<float>(kRad * std::cos(th));
            rest[idx * 3u + 1u] = -kRowDy * static_cast<float>(r);
            rest[idx * 3u + 2u] = static_cast<float>(kRad * std::sin(th));
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }
    for (uint32_t c = 0; c < C; ++c) {
        const bool right = std::cos((2.0 * kPi * (c + 0.5)) / C) > 0.0;
        MiyuraSheetColumnAttach& a = ca[c];
        a = MiyuraSheetColumnAttach{};
        a.struct_size = sizeof a;
        a.transform_slot = right ? 1 : 2;
        a.flags = g_rotation ? MIYURA_SHEET_ATTACH_FLAG_ROTATION : 0u;
        // root rest (hips at y = kHipY) in the leg's rest frame (leg at x = +-kLegX, y = kHipY): a pure translation
        for (int e = 0; e < 16; ++e) a.root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
        a.root_in_slot_rest[3] = right ? -kLegX : kLegX;
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_CLOSED_RING;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = subdiv;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_REST_SHAPE;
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
    sd.column_attach = attach ? ca.data() : nullptr;

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 3u;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    Run res;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return res;
    auto frame = [&](FrameBuilder& fb, float z_left) {
        fb.roots[0] = mat_translate(0.0f, kHipY, 0.0f);
        fb.roots[1] = mat_translate(kLegX, kHipY, 0.0f);
        fb.roots[2] = left_roll != 0.0 ? mat_rot_z(left_roll, -kLegX, kHipY, z_left) : mat_translate(-kLegX, kHipY, z_left);
    };
    FrameBuilder f0(3u, 0u);
    frame(f0, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(0u);
    std::vector<float> sb(C * R * 16u, 0.0f);
    ob.out.sheet_bone_capacity = C * R;
    ob.out.out_sheet_bone_transforms_4x4 = sb.data();
    for (uint32_t k = 1u; k <= 60u; ++k) {
        FrameBuilder fb(3u, 0u);
        frame(fb, stride * std::fmin(1.0f, static_cast<float>(k) / 30.0f));
        fb.in.frame_index = k;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        for (uint32_t c = 0; c < C; ++c) {
            const float* a = &sb[c * 16u];
            const float* b = &sb[((c + 1u) % C) * 16u];
            if (!(std::isfinite(a[3]) && std::isfinite(a[7]) && std::isfinite(a[11]))) res.finite = false;
            const float dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
            res.max_seam = std::fmax(res.max_seam, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
    }
    res.top.resize(C * 3u);
    for (uint32_t c = 0; c < C; ++c) {
        res.top[c * 3u] = sb[c * 16u + 3u];
        res.top[c * 3u + 1u] = sb[c * 16u + 7u];
        res.top[c * 3u + 2u] = sb[c * 16u + 11u];
    }
    miyura_destroy(inst);
    return res;
}

}  // namespace

TEST(column_attach_matches_the_single_root_at_rest) {
    for (uint32_t mode = 0u; mode < 4u; ++mode) {
        const uint32_t sub = mode & 1u;
        g_rotation = (mode & 2u) != 0u;
        const Run a = run(false, 0.0f, sub);
        const Run b = run(true, 0.0f, sub);
        CHECK(a.finite && b.finite);
        float d = 0.0f;
        for (size_t i = 0; i < a.top.size(); ++i) d = std::fmax(d, std::fabs(a.top[i] - b.top[i]));
        CHECK(d < 1.0e-5f);
    }
}

TEST(column_attach_moves_each_half_with_its_leg) {
    const float stride = 0.2f;
    for (uint32_t mode = 0u; mode < 4u; ++mode) {
        const uint32_t sub = mode & 1u;
        g_rotation = (mode & 2u) != 0u;
        const Run off = run(false, stride, sub);
        const Run on = run(true, stride, sub);
        CHECK(off.finite && on.finite);
        for (uint32_t c = 0; c < C; ++c) {
            const bool right = std::cos((2.0 * kPi * (c + 0.5)) / C) > 0.0;
            const float z0 = static_cast<float>(kRad * std::sin((2.0 * kPi * (c + 0.5)) / C));
            CHECK(std::fabs(off.top[c * 3u + 2u] - z0) < 1.0e-4f);                         // single root: nobody moves
            CHECK(std::fabs(on.top[c * 3u + 2u] - (z0 + (right ? 0.0f : stride))) < 1.0e-4f);  // attach: left half moves
        }
        // the two halves part at the seams by at most the stride (plus the rest spacing)
        const float rest_gap = static_cast<float>(2.0 * kRad * std::sin(kPi / C));
        CHECK(on.max_seam < rest_gap + stride + 1.0e-3f);
    }
}

TEST(column_attach_follows_the_slot_rotation_only_when_asked) {
    // The left leg rolls 0.4 rad about its own origin: translation-only columns stay where the root carries them,
    // rotation-following columns swing with the leg.
    float moved[2] = {0.0f, 0.0f};
    const Run ref = run(false, 0.0f, 0u);
    for (uint32_t rot = 0u; rot <= 1u; ++rot) {
        g_rotation = rot != 0u;
        const Run r = run(true, 0.0f, 0u, 0.4);
        CHECK(r.finite);
        for (size_t i = 0; i < r.top.size(); ++i) moved[rot] = std::fmax(moved[rot], std::fabs(r.top[i] - ref.top[i]));
    }
    g_rotation = false;
    CHECK(moved[0] < 1.0e-5f);
    CHECK(moved[1] > 0.02f);
}

TFW_MAIN()
