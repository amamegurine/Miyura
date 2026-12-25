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

constexpr uint32_t kC = 7u, kR = 5u;
constexpr float kDx = 0.06f, kDy = 0.07f, kRod = 0.05f, kThick = 0.008f;

struct Scene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    std::vector<MiyuraColliderOverride> ov;
    MiyuraSheetDesc sd{};

    Scene() {
        for (uint32_t r = 0; r < kR; ++r)
            for (uint32_t c = 0; c < kC; ++c) {
                rest.insert(rest.end(), {kDx * (static_cast<float>(c) - 3.0f), -kDy * static_cast<float>(r), 0.0f});
                nf.push_back(r == 0u ? MIYURA_SHEET_NODE_FLAG_PINNED : 0u);
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.subdiv_level = 1u;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_REST_SHAPE | MIYURA_SHEET_FLAG_SWEPT_CCD;
        sd.col_count = kC;
        sd.row_count = kR;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 1u;
        sd.area_density = 0.18f;
        sd.warp_compliance = 5.0e-6f;
        sd.weft_compliance = 1.0e-3f;
        sd.shear_compliance = 1.0e-2f;
        sd.bend_compliance = 1.2e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = 2.6f;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = kThick;
        sd.surface_friction = 0.2f;
        sd.max_speed_mps = 30.0f;
        MiyuraColliderDesc k = default_capsule_collider(0, 1u, -0.5f, -0.2f, 0.0f, 0.5f, -0.2f, 0.0f, kRod);
        k.flags |= MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
        mb.colliders.push_back(k);
        mb.desc.collider_transform_slot_count = 1u;
        mb.add_hanging_chain(2u, 0.05f);
    }
    void add(uint32_t flags, uint32_t column, uint64_t rows = 0u, float scale = 1.0f) {
        MiyuraColliderOverride o{};
        o.struct_size = sizeof o;
        o.flags = flags;
        o.column = column;
        o.node_exclude_mask = rows;
        o.radius_scale = scale;
        ov.push_back(o);
    }
    MiyuraStatus create(MiyuraInstance** inst) {
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        sd.collider_overrides = ov.empty() ? nullptr : ov.data();
        sd.collider_override_count = static_cast<uint32_t>(ov.size());
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        return miyura_create(&mb.desc, inst);
    }
    // A rod across the sheet comes from behind and stops 6 cm in front of it: matrices of the real nodes at the end.
    std::vector<float> push() {
        std::vector<float> out(static_cast<size_t>(kC) * kR * 16u, 0.0f);
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(create(&inst), MIYURA_OK);
        if (!inst) return out;
        OutputBuffer ob(2u);
        ob.out.sheet_bone_capacity = kC * kR;
        ob.out.out_sheet_bone_transforms_4x4 = out.data();
        for (uint32_t f = 0; f <= 120u; ++f) {
            FrameBuilder fb(1u, 1u);
            fb.coll_mats[0] = mat_translate(0.0f, 0.0f, -0.12f + 0.18f * std::min(1.0f, static_cast<float>(f) / 60.0f));
            fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
            fb.finalize();
            CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        }
        miyura_destroy(inst);
        return out;
    }
};

// z of the node at the rod's height (row 3) in column c.
float z_at(const std::vector<float>& m, uint32_t c) { return m[(3u * kC + c) * 16u + 11u]; }

constexpr uint64_t kFreeRows = ((1ull << kR) - 1ull) & ~1ull;

}  // namespace

TEST(one_buried_column_leaves_the_others_their_collider) {
    Scene all, one;
    all.add(MIYURA_COLL_OVR_EXCLUDE_NODES, 0u, kFreeRows);
    one.add(MIYURA_COLL_OVR_EXCLUDE_NODES | MIYURA_COLL_OVR_COLUMN, 0u, kFreeRows);
    const std::vector<float> a = all.push(), b = one.push();
    CHECK(z_at(a, 5u) < 0.02f);  // the whole sheet lets the rod through
    for (uint32_t c : {3u, 4u, 5u, 6u}) CHECK(z_at(b, c) > 0.06f);  // only the first column does
    CHECK(z_at(b, 0u) < z_at(b, 5u) - 0.02f);
}

TEST(a_narrower_radius_stays_in_its_column) {
    Scene none, one;
    one.add(MIYURA_COLL_OVR_TIGHTEN_RADIUS | MIYURA_COLL_OVR_COLUMN, 6u, 0u, 0.5f);
    const std::vector<float> a = none.push(), b = one.push();
    CHECK(z_at(b, 6u) < z_at(a, 6u) - 0.01f);
    CHECK(std::fabs(z_at(b, 0u) - z_at(a, 0u)) < 0.004f);
}

TEST(every_column_listed_is_the_sheet_wide_override) {
    // (single rows differ on purpose: an edge from an excluded node down to a free one is left alone too, see column_rule)
    for (const uint32_t fl : {MIYURA_COLL_OVR_EXCLUDE_NODES, MIYURA_COLL_OVR_TIGHTEN_RADIUS}) {
        Scene all, each;
        all.add(fl, 0u, kFreeRows, 0.8f);
        for (uint32_t c = 0; c < kC; ++c) each.add(fl | MIYURA_COLL_OVR_COLUMN, c, kFreeRows, 0.8f);
        const std::vector<float> a = all.push(), b = each.push();
        CHECK(std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
    }
}

TEST(a_column_override_replaces_the_sheet_wide_one) {
    Scene s;
    s.add(MIYURA_COLL_OVR_DISABLE_COLLIDER, 0u);
    s.add(MIYURA_COLL_OVR_COLUMN, 5u);
    s.add(MIYURA_COLL_OVR_COLUMN, 6u);
    const std::vector<float> m = s.push();
    CHECK(z_at(m, 6u) > 0.06f);
    CHECK(z_at(m, 1u) < 0.04f);
}

TEST(malformed_lists_are_refused) {
    auto refused = [](const std::vector<std::pair<uint32_t, uint32_t>>& list) {
        Scene s;
        for (const auto& e : list) s.add(e.first, e.second);
        MiyuraInstance* inst = nullptr;
        const MiyuraStatus st = s.create(&inst);
        if (inst) miyura_destroy(inst);
        return st == MIYURA_ERR_VALIDATION_FAILED;
    };
    const uint32_t col = MIYURA_COLL_OVR_COLUMN;
    CHECK(!refused({{col, 0u}, {col, 3u}, {col, 6u}}));
    CHECK(refused({{col, kC}}));            // no such column
    CHECK(refused({{0u, 2u}}));             // a column without the flag
    CHECK(refused({{col, 3u}, {col, 1u}}));  // not ascending
    CHECK(refused({{col, 3u}, {col, 3u}}));  // twice
    CHECK(refused({{1u << 5, 0u}}));
    Scene chain;  // not on a chain
    MiyuraColliderOverride o{};
    o.struct_size = sizeof o;
    o.flags = col;
    chain.mb.overrides[0].push_back(o);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(chain.create(&inst), MIYURA_ERR_VALIDATION_FAILED);
}

TFW_MAIN()
