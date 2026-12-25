// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "build/experiment.h"
#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

struct Built {
    size_t sheets = 0, columns = 0, attached = 0;  // attached: sheets with per-column anchors
    uint32_t cuts = 0;
};

// A ring of skirt columns, one per anchor name, built with the given switches (cleared again before returning).
// offset: every column hangs from its own bone with the head at the column root (as VRoid skirts do).
Built build_ring(const std::vector<std::string>& anchors, uint32_t bits, bool offset = false) {
    hs::HumanOptions o;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float down[3] = {0.0f, -1.0f, 0.0f};
    for (size_t c = 0; c < anchors.size(); ++c) {
        const float a = 6.2831853f * (static_cast<float>(c) + 0.5f) / static_cast<float>(anchors.size());
        const float root[3] = {0.17f * std::cos(a), 0.92f, 0.17f * std::sin(a)};
        int parent = anchors[c] == "hips" ? hu.hips : hu.rig.find(anchors[c]);
        if (offset) {
            const float tail[3] = {root[0], root[1] - 0.09f, root[2]};
            parent = hu.rig.add("offset_" + std::to_string(c), parent, root, tail);
        }
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c), parent, root, down, 0.09f, 5);
    }
    hs::Harness h;
    g_sheet_experiment.store(bits);
    CHECK(h.build(hu));
    g_sheet_experiment.store(0u);
    Built b;
    const BuiltModel& m = h.ctx->c.model;
    b.sheets = m.core_sheets.size();
    for (const MiyuraSheetDesc& s : m.core_sheets) b.columns += s.col_count;
    for (const auto& v : m.sheet_col_attach) b.attached += v.empty() ? 0u : 1u;
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c, &bi), MIYURA_RIG_OK);
        if (bi.group_flags & MIYURA_RIG_GROUP_FLAG_CUT_AFTER) ++b.cuts;
    }
    return b;
}

const std::string L = "upper_leg_L", R = "upper_leg_R", H = "hips";

}  // namespace

TEST(r6_ring_on_two_thighs_is_cut_unless_switched_off) {
    // columns at positive x on one thigh, the others on the opposite one: two pieces, each on a single anchor
    const std::vector<std::string> ring = {L, L, R, R, R, R, L, L};
    const Built full = build_ring(ring, 0u);
    CHECK_EQ(full.cuts, 2u);
    CHECK_EQ(full.sheets, 2u);
    CHECK_EQ(full.columns, 8u);
    CHECK_EQ(full.attached, 0u);
    const Built attach_only = build_ring(ring, kSheetNoLimbCut);
    CHECK_EQ(attach_only.cuts, 0u);
    CHECK_EQ(attach_only.sheets, 1u);
    CHECK_EQ(attach_only.columns, 8u);
    CHECK_EQ(attach_only.attached, 1u);
    const Built neither = build_ring(ring, kSheetNoLimbCut | kSheetNoColumnAttach);
    CHECK_EQ(neither.sheets, 1u);
    CHECK_EQ(neither.attached, 0u);
}

TEST(r6_mixed_anchors_on_one_limb_attach_unless_switched_off) {
    const std::vector<std::string> ring = {H, L, L, H, H, H, H, H};
    const Built full = build_ring(ring, 0u);
    CHECK_EQ(full.cuts, 0u);
    CHECK_EQ(full.sheets, 1u);
    CHECK_EQ(full.attached, 1u);
    const Built cut_only = build_ring(ring, kSheetNoColumnAttach);
    CHECK_EQ(cut_only.sheets, 1u);
    CHECK_EQ(cut_only.attached, 0u);
    // cleared switches give the default build again
    CHECK_EQ(build_ring(ring, 0u).attached, 1u);
}

TEST(r6_offset_bones_are_not_limbs) {
    for (const std::vector<std::string>& ring : {std::vector<std::string>{L, L, R, R, R, R, L, L}, {H, H, H, H, H, H, H, H}}) {
        const Built plain = build_ring(ring, 0u), off = build_ring(ring, 0u, true);
        CHECK_EQ(off.cuts, plain.cuts);
        CHECK_EQ(off.sheets, plain.sheets);
        CHECK_EQ(off.columns, 8u);
        CHECK_EQ(off.attached, off.sheets);  // each column follows its own offset bone
    }
}

TFW_MAIN()
