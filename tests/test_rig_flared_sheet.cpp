// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

struct Ring {
    int cols = 8, rows = 5;
    float outward = 0.8f;                 // horizontal per vertical; 0 = straight
    int welds = 4;                        // vertices shared by each neighbouring pair, from the lowest row up
    int waist_rows = 0;                   // not 0: the shared vertices sit on this many top rows instead
    bool one_point = false;               // the shared vertices are copies of one
    std::vector<int> open;                // pairs (column k and k + 1) without them
    int stray_at = -1, stray_welds = 0;   // one pair with its own number of them
    int second_anchor_from = -1;          // columns from here on hang from the spine
    bool skin = true;
};

void add_vertex(hs::Rig& r, float x, float y, float z, int a, int b) {
    r.skin_pos.push_back(x);
    r.skin_pos.push_back(y);
    r.skin_pos.push_back(z);
    for (int bone : {a, b}) {
        r.skin_bone.push_back(static_cast<uint32_t>(bone));
        r.skin_w.push_back(0.5f);
    }
    r.skin_off.push_back(static_cast<uint32_t>(r.skin_bone.size()));
}

hs::Human make(const Ring& o) {
    hs::HumanOptions ho;
    ho.skirt = ho.twintail = ho.ribbons = false;
    hs::Human hu = hs::make_human(ho);
    const int spine = hu.rig.find("spine");
    std::vector<std::vector<int>> col;
    for (int c = 0; c < o.cols; ++c) {
        const float a = 6.2831853f * static_cast<float>(c) / static_cast<float>(o.cols);
        const float root[3] = {0.17f * std::cos(a), 0.92f, 0.17f * std::sin(a)};
        const float len = std::sqrt(1.0f + o.outward * o.outward);
        const float dir[3] = {o.outward * std::cos(a) / len, -1.0f / len, o.outward * std::sin(a) / len};
        const int parent = o.second_anchor_from >= 0 && c >= o.second_anchor_from ? spine : hu.hips;
        col.push_back(hs::add_chain(hu.rig, "skirt_" + std::to_string(c), parent, root, dir, 0.04f, o.rows));
    }
    for (int c = 0; c < o.cols; ++c) {
        int n = o.stray_at == c ? o.stray_welds : o.welds;
        for (int k : o.open)
            if (k == c) n = 0;
        const std::vector<int>& a = col[static_cast<size_t>(c)];
        const std::vector<int>& b = col[static_cast<size_t>((c + 1) % o.cols)];
        for (int v = 0; v < n; ++v) {
            const int u = o.one_point ? 0 : v;
            const int row = o.waist_rows != 0 ? u % o.waist_rows : o.rows - 1 - u % o.rows;
            const int ba = a[static_cast<size_t>(row)], bb = b[static_cast<size_t>(row)];
            const float* p = &hu.rig.head[3u * static_cast<size_t>(ba)];
            const float* q = &hu.rig.head[3u * static_cast<size_t>(bb)];
            // one position each between the two columns, unless they are copies
            const float t = static_cast<float>(o.one_point ? 1 : v + 1) / static_cast<float>(n + 1);
            add_vertex(hu.rig, p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1]), p[2] + t * (q[2] - p[2]), ba, bb);
        }
        // weighted to the parent above both columns: joins nothing
        const float* p = &hu.rig.head[3u * static_cast<size_t>(a[0])];
        add_vertex(hu.rig, p[0], p[1], p[2], hu.hips, a[0]);
    }
    if (!o.skin) {
        hu.rig.skin_pos.clear();
        hu.rig.skin_bone.clear();
        hu.rig.skin_w.clear();
        hu.rig.skin_off.assign(1u, 0u);
    }
    return hu;
}

uint32_t chain_of(hs::Harness& h, int column) {
    const int root = h.human.rig.find("skirt_" + std::to_string(column) + "_00");
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == root) return c;
    }
    CHECK(false);
    return 0;
}

MiyuraRigChainBuildInfo info(hs::Harness& h, int column) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain_of(h, column), &bi), MIYURA_RIG_OK);
    return bi;
}

void rebuild(hs::Harness& h) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
}

const BuiltModel& model(const hs::Harness& h) { return h.ctx->c.model; }

void expect_chains(hs::Harness& h, int cols) {
    CHECK_EQ(model(h).core_sheets.size(), 0u);
    for (int c = 0; c < cols; ++c) {
        const MiyuraRigChainBuildInfo bi = info(h, c);
        CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_FLARE);
        CHECK_EQ(bi.group_flags, MIYURA_RIG_GROUP_FLAG_CLOSED);
        CHECK(bi.core_chain_index >= 0);
    }
}

// The pair (column k, column k + 1) carries CUT_AFTER on whichever of the two comes first in ring order.
void expect_cuts(hs::Harness& h, int cols, const std::vector<int>& open) {
    int cuts = 0;
    for (int c = 0; c < cols; ++c)
        if (info(h, c).group_flags & MIYURA_RIG_GROUP_FLAG_CUT_AFTER) ++cuts;
    CHECK_EQ(cuts, static_cast<int>(open.size()));
    for (int k : open) {
        const MiyuraRigChainBuildInfo a = info(h, k), b = info(h, (k + 1) % cols);
        const bool a_first = (b.group_column - a.group_column + cols) % cols == 1;
        CHECK(((a_first ? a : b).group_flags & MIYURA_RIG_GROUP_FLAG_CUT_AFTER) != 0u);
    }
}

std::string compact_text(MiyuraRigContext* ctx) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    size_t n = 0;
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, nullptr, 0, &n, &e), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> b(n + 1u, '\0');
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, b.data(), b.size(), &n, &e), MIYURA_RIG_OK);
    return std::string(b.data(), n);
}

}  // namespace

TEST(a_joined_flared_ring_is_one_ring_sheet_without_links) {
    hs::Harness h;
    CHECK(h.build(make(Ring())));
    CHECK_EQ(model(h).core_sheets.size(), 1u);
    CHECK_EQ(model(h).core_sheets[0].topology_kind, MIYURA_SHEET_TOPO_CLOSED_RING);
    CHECK_EQ(model(h).core_sheets[0].col_count, 8u);
    CHECK_EQ(model(h).core_sheets[0].xpbd_iterations, 4u);
    CHECK(model(h).x2_links.empty());
    for (int c = 0; c < 8; ++c) {
        const MiyuraRigChainBuildInfo bi = info(h, c);
        CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_NONE);
        CHECK_EQ(bi.group_flags, MIYURA_RIG_GROUP_FLAG_CLOSED);
        CHECK(bi.sheet_index >= 0);
    }
}

TEST(a_long_sheet_solves_with_half_its_rows) {
    for (const int rows : {16, 28}) {
        Ring o;
        o.rows = rows;
        hs::Harness h;
        CHECK(h.build(make(o)));
        CHECK_EQ(model(h).core_sheets.size(), 1u);
        CHECK_EQ(model(h).core_sheets[0].row_count, static_cast<uint32_t>(rows));
        CHECK_EQ(model(h).core_sheets[0].xpbd_iterations, rows == 16 ? 8u : 12u);
    }
    // any number but the built-in one is the user's, more or less
    for (const uint32_t asked : {2u, 6u, 14u}) {
        Ring o;
        o.rows = 16;
        hs::Harness h;
        CHECK(h.build(make(o)));
        std::string doc = h.presets_json;
        const size_t at = doc.find("\"xpbd_iterations\": 4", doc.find("\"name\": \"skirt\""));
        CHECK(at != std::string::npos);
        if (at == std::string::npos) return;
        doc.replace(at, 20u, "\"xpbd_iterations\": " + std::to_string(asked));
        CHECK_EQ(miyura_rig_load_presets(h.ctx, doc.data(), doc.size(), &h.err), MIYURA_RIG_OK);  // rebuilds
        CHECK_EQ(model(h).core_sheets.size(), 1u);
        CHECK_EQ(model(h).core_sheets[0].xpbd_iterations, asked);
    }
}

TEST(one_or_two_openings_cut_the_ring) {
    {
        Ring o;
        o.open = {2};
        hs::Harness h;
        CHECK(h.build(make(o)));
        CHECK_EQ(model(h).core_sheets.size(), 1u);
        CHECK_EQ(model(h).core_sheets[0].topology_kind, MIYURA_SHEET_TOPO_OPEN_GRID);
        CHECK_EQ(model(h).core_sheets[0].col_count, 8u);
        CHECK_EQ(model(h).core_sheets[0].subdiv_level, 0u);  // a piece of a ring
        expect_cuts(h, 8, o.open);
    }
    {
        Ring o;
        o.open = {1, 5};
        hs::Harness h;
        CHECK(h.build(make(o)));
        CHECK_EQ(model(h).core_sheets.size(), 2u);
        for (const MiyuraSheetDesc& s : model(h).core_sheets) CHECK_EQ(s.col_count, 4u);
        CHECK(model(h).x2_links.empty());
        expect_cuts(h, 8, o.open);
    }
    {  // a column open on both sides is a chain
        Ring o;
        o.open = {3, 4};
        hs::Harness h;
        CHECK(h.build(make(o)));
        CHECK_EQ(model(h).core_sheets.size(), 1u);
        CHECK_EQ(model(h).core_sheets[0].col_count, 7u);
        CHECK_EQ(info(h, 4).retreat_reason, MIYURA_RIG_RETREAT_LIMB_CUT_SINGLE);
        CHECK(info(h, 4).core_chain_index >= 0);
        CHECK(model(h).x2_links.empty());
    }
}

TEST(a_stray_vertex_or_two_do_not_join_two_columns) {
    for (const int welds : {2, 3}) {
        Ring o;
        o.stray_at = 2;
        o.stray_welds = welds;
        hs::Harness h;
        CHECK(h.build(make(o)));
        CHECK_EQ(model(h).core_sheets.size(), 1u);
        CHECK_EQ(model(h).core_sheets[0].topology_kind,
                 welds == 2 ? MIYURA_SHEET_TOPO_OPEN_GRID : MIYURA_SHEET_TOPO_CLOSED_RING);
    }
}

TEST(a_waistband_or_copies_of_one_vertex_do_not_join_columns) {
    for (const int waist : {1, 2}) {
        Ring o;
        o.rows = 8;
        o.welds = 8;
        o.waist_rows = waist;
        hs::Harness h;
        CHECK(h.build(make(o)));
        expect_chains(h, o.cols);
    }
    Ring o;
    o.one_point = true;
    o.welds = 6;
    hs::Harness h;
    CHECK(h.build(make(o)));
    expect_chains(h, o.cols);
}

TEST(a_compact_asset_rebuilds_the_answer_without_and_with_a_skin) {
    Ring ring, cut, refused, bare;
    cut.open = {2};
    refused.open = {0, 3, 6};
    bare.skin = false;
    for (const Ring& o : {ring, cut, refused, bare}) {
        hs::Harness h;
        CHECK(h.build(make(o)));
        const std::string text = compact_text(h.ctx);
        Ring skinned = o;
        skinned.skin = true;  // also for the asset made without one: the host's skin changes nothing
        hs::Human host = make(skinned);
        for (const bool with_skin : {false, true}) {
            MiyuraRigContext* c = nullptr;
            CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
            const MiyuraRigHostConvention hc = hs::host_convention();
            MiyuraRigError e{};
            e.struct_size = sizeof e;
            CHECK_EQ(miyura_rig_set_host_convention(c, &hc, &e), MIYURA_RIG_OK);
            const MiyuraRigSkeletonDesc sd = host.rig.skeleton();
            CHECK_EQ(miyura_rig_load_skeleton(c, &sd, &e), MIYURA_RIG_OK);
            if (with_skin) {
                const MiyuraRigSkinDesc skin = host.rig.skin();
                CHECK_EQ(miyura_rig_set_skin(c, &skin, &e), MIYURA_RIG_OK);
            }
            const MiyuraRigStatus st = miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e);
            CHECK_EQ(st, MIYURA_RIG_OK);
            if (st == MIYURA_RIG_OK) {
                CHECK_EQ(c->c.model.core_sheets.size(), model(h).core_sheets.size());
                for (size_t s = 0; s < c->c.model.core_sheets.size() && s < model(h).core_sheets.size(); ++s) {
                    CHECK_EQ(c->c.model.core_sheets[s].topology_kind, model(h).core_sheets[s].topology_kind);
                    CHECK_EQ(c->c.model.core_sheets[s].col_count, model(h).core_sheets[s].col_count);
                }
                CHECK(compact_text(c) == text);
            }
            miyura_rig_destroy(c);
        }
    }
}

TEST(a_ring_that_is_not_one_cloth_stays_chains) {
    Ring three;  // more than two openings
    three.open = {0, 3, 6};
    Ring anchors;
    anchors.second_anchor_from = 4;
    Ring five;
    five.cols = 5;
    Ring bare;
    bare.skin = false;
    for (const Ring& o : {three, anchors, five, bare}) {
        hs::Harness h;
        CHECK(h.build(make(o)));
        expect_chains(h, o.cols);
    }
}

TEST(a_v2_asset_keeps_chains_and_preset_iterations) {
    Ring flared;
    Ring straight;
    straight.outward = 0.0f;
    straight.rows = 16;
    hs::Harness a, b;
    CHECK(a.build(make(flared)));
    CHECK(b.build(make(straight)));
    CHECK_EQ(model(b).core_sheets.size(), 1u);
    CHECK_EQ(model(b).core_sheets[0].xpbd_iterations, 8u);
    // what loading a v2 asset sets (the chains are already discovered)
    a.ctx->c.ov.only_declared = true;
    b.ctx->c.ov.only_declared = true;
    rebuild(a);
    rebuild(b);
    expect_chains(a, flared.cols);
    CHECK_EQ(model(b).core_sheets.size(), 1u);
    CHECK_EQ(model(b).core_sheets[0].xpbd_iterations, 4u);
}

TEST(a_user_preset_keeps_the_ring_without_asking_the_skin) {
    Ring o;
    o.welds = 0;
    hs::Harness h;
    CHECK(h.build(make(o)));
    expect_chains(h, o.cols);
    int32_t skirt = -1;
    CHECK_EQ(miyura_rig_find_preset(h.ctx, "skirt", &skirt), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_chain_preset(h.ctx, chain_of(h, 0), skirt), MIYURA_RIG_OK);
    rebuild(h);
    CHECK_EQ(model(h).core_sheets.size(), 1u);
    CHECK_EQ(model(h).core_sheets[0].topology_kind, MIYURA_SHEET_TOPO_CLOSED_RING);
    CHECK_EQ(model(h).core_sheets[0].col_count, 8u);
}

TFW_MAIN()
