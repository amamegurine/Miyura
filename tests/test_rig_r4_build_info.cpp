// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

MiyuraRigChainBuildInfo build_info(hs::Harness& h, uint32_t chain) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain, &bi), MIYURA_RIG_OK);
    return bi;
}
uint32_t chain_count(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    return n;
}
// Rig chain whose root bone has this name; -1 when none.
int32_t chain_of(hs::Harness& h, const std::string& root) {
    const int bone = h.human.rig.find(root);
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) return static_cast<int32_t>(c);
    }
    return -1;
}
MiyuraRigStatus rebuild(hs::Harness& h, uint32_t flags = 0u) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = flags;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
MiyuraRigChainFilter filter(uint32_t flags, uint32_t mask, uint64_t exclude = 0) {
    MiyuraRigChainFilter f{};
    f.struct_size = sizeof f;
    f.flags = flags;
    f.layer_mask = mask;
    f.node_exclude_mask = exclude;
    return f;
}
MiyuraRigChainFilter get_filter(hs::Harness& h, uint32_t chain) {
    MiyuraRigChainFilter f{};
    f.struct_size = sizeof f;
    CHECK_EQ(miyura_rig_get_chain_filter_ex(h.ctx, chain, &f), MIYURA_RIG_OK);
    return f;
}
std::vector<MiyuraRigDiagColliderAdjust> adjusts(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_collider_adjusts(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagColliderAdjust> v(n);
    for (auto& a : v) a.struct_size = sizeof a;
    CHECK_EQ(miyura_rig_get_diag_collider_adjusts(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
std::vector<float> walk(hs::Harness& h, int frames) {
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &s, &h.err), MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u), all;
    for (int f = 0; f < frames; ++f) {
        std::vector<float> in = h.human.rig.pose();
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += 0.03f * static_cast<float>(f);
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &h.err), MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
    }
    miyura_rig_session_destroy(s);
    return all;
}
bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// Human without the built-in skirt; the test adds its own columns (root ring at waist height).
hs::Human bare_human() {
    hs::HumanOptions o;
    o.skirt = false;
    return hs::make_human(o);
}
void add_column(hs::Human& hu, const std::string& name, int parent, float ang, float radius, float outward, int rows) {
    const float root[3] = {radius * std::cos(ang), 0.92f, radius * std::sin(ang)};
    const float len = std::sqrt(1.0f + outward * outward);
    const float dir[3] = {outward * std::cos(ang) / len, -1.0f / len, outward * std::sin(ang) / len};
    hs::add_chain(hu.rig, name, parent, root, dir, 0.09f, rows);
}

}  // namespace

TEST(r42_ring_group_columns_and_flags) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const uint32_t n = static_cast<uint32_t>(h.human.skirt_roots.size());
    int32_t gid = -2;
    std::vector<int> seen(n, 0);
    for (uint32_t k = 0; k < n; ++k) {
        const int32_t c = chain_of(h, "skirt_" + std::to_string(k) + "_00");
        CHECK(c >= 0);
        const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(c));
        CHECK_EQ(bi.requested_solver, MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
        CHECK_EQ(bi.effective_solver, MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
        CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_NONE);
        CHECK(bi.group_id >= 0);
        if (gid == -2) gid = bi.group_id;
        CHECK_EQ(bi.group_id, gid);
        CHECK(bi.group_column >= 0 && bi.group_column < static_cast<int32_t>(n));
        if (bi.group_column >= 0 && bi.group_column < static_cast<int32_t>(n)) ++seen[static_cast<size_t>(bi.group_column)];
        CHECK_EQ(bi.group_flags, MIYURA_RIG_GROUP_FLAG_CLOSED);  // one anchor: no cut
        CHECK(bi.sheet_index >= 0);
        CHECK_EQ(bi.core_chain_index, -1);
    }
    for (uint32_t k = 0; k < n; ++k) CHECK_EQ(seen[k], 1);
    // a plain chain is in no group and never retreats
    const MiyuraRigChainBuildInfo tw = build_info(h, static_cast<uint32_t>(chain_of(h, "twintail_R_00")));
    CHECK_EQ(tw.group_id, -1);
    CHECK_EQ(tw.group_column, -1);
    CHECK_EQ(tw.group_flags, 0u);
    CHECK_EQ(tw.retreat_reason, MIYURA_RIG_RETREAT_NONE);
    CHECK(tw.core_chain_index >= 0);
    CHECK((tw.collider_sources & (1u << MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT)) != 0u);
    CHECK_EQ(tw.collider_sources & ~(1u << MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT), 0u);
}

TEST(r42_sheets_disabled_keeps_the_group) {
    hs::Harness h;
    CHECK(h.build(hs::make_human(), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS));
    std::vector<int> seen(h.human.skirt_roots.size(), 0);
    for (size_t k = 0; k < h.human.skirt_roots.size(); ++k) {
        const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_" + std::to_string(k) + "_00")));
        CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_SHEETS_DISABLED);
        CHECK(bi.group_id >= 0);
        CHECK(bi.group_column >= 0);
        if (bi.group_column >= 0 && static_cast<size_t>(bi.group_column) < seen.size()) ++seen[static_cast<size_t>(bi.group_column)];
        CHECK_EQ(bi.group_flags & MIYURA_RIG_GROUP_FLAG_CLOSED, MIYURA_RIG_GROUP_FLAG_CLOSED);
        CHECK(bi.core_chain_index >= 0);
        CHECK_EQ(bi.sheet_index, -1);
        CHECK_EQ(bi.requested_solver, MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
        CHECK_EQ(bi.effective_solver, MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON);
    }
    for (int v : seen) CHECK_EQ(v, 1);
}

TEST(r42_row_mismatch_and_flare) {
    // ring of 8 straight columns plus one shorter column at the same height
    {
        hs::Human hu = bare_human();
        for (int c = 0; c < 8; ++c) add_column(hu, "skirt_" + std::to_string(c), hu.hips, 0.785398f * static_cast<float>(c), 0.17f, 0.0f, 5);
        add_column(hu, "skirt_short", hu.hips, 0.4f, 0.17f, 0.0f, 3);
        hs::Harness h;
        CHECK(h.build(hu));
        const MiyuraRigChainBuildInfo s = build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_short_00")));
        const MiyuraRigChainBuildInfo a = build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_0_00")));
        CHECK_EQ(s.retreat_reason, MIYURA_RIG_RETREAT_ROW_MISMATCH);
        CHECK_EQ(s.group_id, a.group_id);
        CHECK(s.group_id >= 0);
        CHECK_EQ(s.group_column, -1);
        CHECK(s.core_chain_index >= 0);
        CHECK_EQ(a.retreat_reason, MIYURA_RIG_RETREAT_NONE);
        CHECK(a.sheet_index >= 0);
    }
    // ring whose hem flares outward: every column retreats with FLARE, columns still ordered by azimuth
    {
        hs::Human hu = bare_human();
        for (int c = 0; c < 8; ++c) add_column(hu, "skirt_" + std::to_string(c), hu.hips, 0.785398f * static_cast<float>(c), 0.17f, 1.2f, 5);
        hs::Harness h;
        CHECK(h.build(hu));
        std::vector<int32_t> col(8, -1);
        for (int c = 0; c < 8; ++c) {
            const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_" + std::to_string(c) + "_00")));
            CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_FLARE);
            CHECK(bi.group_id >= 0);
            CHECK_EQ(bi.group_flags, MIYURA_RIG_GROUP_FLAG_CLOSED);
            CHECK(bi.core_chain_index >= 0);
            col[static_cast<size_t>(c)] = bi.group_column;
        }
        // azimuth order: consecutive angles are consecutive columns (cyclically)
        for (int c = 0; c < 8; ++c) {
            const int32_t d = (col[static_cast<size_t>((c + 1) % 8)] - col[static_cast<size_t>(c)] + 8) % 8;
            CHECK(d == 1 || d == 7);
        }
    }
}

TEST(r42_limb_cut_flags_and_single_column) {
    // a ring hung on both thighs: three columns on the left thigh, one on the right
    hs::Human hu = bare_human();
    const int ul_l = hu.rig.find("upper_leg_L"), ul_r = hu.rig.find("upper_leg_R");
    const float angs[4] = {-0.6f, 0.0f, 0.6f, 3.14159f};
    for (int c = 0; c < 4; ++c) add_column(hu, "skirt_" + std::to_string(c), c < 3 ? ul_l : ul_r, angs[c], 0.17f, 0.0f, 5);
    hs::Harness h;
    CHECK(h.build(hu));
    uint32_t cut_flags = 0, in_sheet = 0;
    for (int c = 0; c < 4; ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_" + std::to_string(c) + "_00")));
        CHECK(bi.group_id >= 0);
        CHECK(bi.group_column >= 0);
        if (bi.group_flags & MIYURA_RIG_GROUP_FLAG_CUT_AFTER) ++cut_flags;
        if (c == 3) {
            CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_LIMB_CUT_SINGLE);
            CHECK(bi.core_chain_index >= 0);
        } else {
            CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_NONE);
            CHECK(bi.sheet_index >= 0);
            CHECK_EQ(bi.effective_solver, MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET);  // ring piece
            ++in_sheet;
        }
    }
    CHECK_EQ(cut_flags, 2u);  // before and after the lone column, around the ring
    CHECK_EQ(in_sheet, 3u);
}

TEST(r42_chain_filter_layer_mask_and_nodes) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::vector<float> base = walk(h, 6);
    const uint32_t tw = static_cast<uint32_t>(chain_of(h, "twintail_R_00"));
    const uint32_t sk = static_cast<uint32_t>(chain_of(h, "skirt_0_00"));
    // argument checks
    MiyuraRigChainFilter f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, MIYURA_RIG_ZONE_LAYER_HEAD);
    f.struct_size = 8;
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, tw, &f), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    f = filter(4u, 0u);
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, tw, &f), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, 1u);
    f.reserved0 = 1u;
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, tw, &f), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, 1u);
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, 9999u, &f), MIYURA_RIG_ERR_NOT_FOUND);
    f = filter(MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE, 0u, 0x6u);
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, sk, &f), MIYURA_RIG_ERR_UNSUPPORTED);
    // layer mask replaces the zones; node exclusion reaches every collider the body touches
    f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK | MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE,
               MIYURA_RIG_ZONE_LAYER_HEAD | MIYURA_RIG_ZONE_LAYER_TORSO_LEG, 0x6ULL | (1ULL << 63));
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, tw, &f), MIYURA_RIG_OK);
    const MiyuraRigChainFilter r = get_filter(h, tw);
    CHECK_EQ(r.flags, f.flags);
    CHECK_EQ(r.layer_mask, f.layer_mask);
    CHECK_EQ(r.node_exclude_mask, f.node_exclude_mask);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const MiyuraRigChainBuildInfo bi = build_info(h, tw);
    CHECK_EQ(bi.effective_layer_mask, MIYURA_RIG_ZONE_LAYER_HEAD | MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
    uint32_t excluded = 0, masked = 0;
    for (const MiyuraRigDiagColliderAdjust& a : adjusts(h)) {
        if (a.body_kind != MIYURA_BODY_KIND_CHAIN || a.body_index != static_cast<uint32_t>(bi.core_chain_index)) continue;
        if (a.zone_layer_mask & bi.effective_layer_mask) {
            CHECK_EQ(a.node_exclude_mask & 0x6ULL, 0x6ULL);
            CHECK_EQ(a.node_exclude_mask >> 63, 0ULL);  // beyond the chain's nodes: dropped
            ++excluded;
        } else {
            CHECK_EQ(a.filter_status, MIYURA_RIG_FILTER_LAYER_MASKED);
            ++masked;
        }
    }
    CHECK(excluded > 0u);
    CHECK(masked > 0u);
    CHECK(!same_bits(base, walk(h, 6)));
    // the filter follows the root bone name through a new discovery
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    const uint32_t tw2 = static_cast<uint32_t>(chain_of(h, "twintail_R_00"));
    CHECK_EQ(get_filter(h, tw2).layer_mask, f.layer_mask);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK_EQ(build_info(h, tw2).effective_layer_mask, f.layer_mask);
    // NULL restores the automatic mask: bit-identical to never having set a filter
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, tw2, nullptr), MIYURA_RIG_OK);
    CHECK_EQ(get_filter(h, tw2).flags, 0u);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(same_bits(base, walk(h, 6)));
}

TEST(r42_sheet_filter_merge) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const uint32_t c0 = static_cast<uint32_t>(chain_of(h, "skirt_0_00"));
    const uint32_t c1 = static_cast<uint32_t>(chain_of(h, "skirt_1_00"));
    const uint32_t c5 = static_cast<uint32_t>(chain_of(h, "skirt_5_00"));
    CHECK_EQ(build_info(h, c5).effective_layer_mask, MIYURA_RIG_ZONE_LAYER_ALL);
    CHECK_EQ(get_filter(h, c5).flags, 0u);
    MiyuraRigChainFilter f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, MIYURA_RIG_ZONE_LAYER_TORSO_LEG | MIYURA_RIG_ZONE_LAYER_HEAD);
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, c0, &f), MIYURA_RIG_OK);
    f = filter(MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, MIYURA_RIG_ZONE_LAYER_TORSO_LEG | MIYURA_RIG_ZONE_LAYER_UPPER_ARM);
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, c1, &f), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    // AND of the columns that set a mask; every column reads the sheet's value back
    for (uint32_t c : {c0, c1, c5}) {
        CHECK_EQ(build_info(h, c).effective_layer_mask, MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
        const MiyuraRigChainFilter r = get_filter(h, c);
        CHECK_EQ(r.flags, MIYURA_RIG_CHAIN_FILTER_LAYER_MASK);
        CHECK_EQ(r.layer_mask, MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
    }
    // one column with collision off turns the whole sheet off
    CHECK_EQ(miyura_rig_set_chain_collision_enabled(h.ctx, c5, 0u), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    for (uint32_t c : {c0, c1, c5}) CHECK_EQ(build_info(h, c).effective_layer_mask, 0u);
    // the filter is cleared with the skeleton
    const MiyuraRigSkeletonDesc sd = h.human.rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(h.ctx, &sd, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(get_filter(h, static_cast<uint32_t>(chain_of(h, "skirt_0_00"))).flags, 0u);
}

TFW_MAIN()
