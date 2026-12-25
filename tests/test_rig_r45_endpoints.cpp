// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "text/json.h"
#include "tfw.h"
#include "topo/context.h"

namespace {

const float kDown[3] = {0.0f, -1.0f, 0.0f};

// Skinned bones then weightless end bones, hung from `parent` at `root`, 3 cm each. Returns all bones, root first.
std::vector<int> strand(hs::Human& hu, const std::string& name, int parent, const float root[3], int skinned, int weightless) {
    std::vector<int> b = hs::add_chain(hu.rig, name, parent, root, kDown, 0.03f, skinned);
    if (weightless > 0) {
        const int last = b.empty() ? parent : b.back();
        float t[3] = {root[0], root[1], root[2]};
        if (!b.empty())
            for (int k = 0; k < 3; ++k) t[k] = hu.rig.tail[static_cast<size_t>(last) * 3 + static_cast<size_t>(k)];
        const std::vector<int> e = hs::add_chain(hu.rig, name + "_end", last, t, kDown, 0.03f, weightless, true);
        b.insert(b.end(), e.begin(), e.end());
    }
    return b;
}

hs::Human base() {
    hs::HumanOptions o;
    o.twintail = false;
    o.skirt = false;
    return hs::make_human(o);
}

uint32_t chain_count(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    return n;
}
// Chain whose root bone has this name (-1 = none) and its info.
int32_t chain_of(hs::Harness& h, const std::string& root, MiyuraRigChainInfo* out = nullptr) {
    const int bone = h.human.rig.find(root);
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) {
            if (out) *out = ci;
            return static_cast<int32_t>(c);
        }
    }
    return -1;
}
MiyuraRigChainInfo info(hs::Harness& h, const std::string& root) {
    MiyuraRigChainInfo ci{};
    CHECK(chain_of(h, root, &ci) >= 0);
    return ci;
}
MiyuraRigStatus rediscover(hs::Harness& h, uint32_t flags = 0u) {
    MiyuraRigStatus s = miyura_rig_discover_chains(h.ctx, flags, &h.err);
    if (s != MIYURA_RIG_OK) return s;
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
// SELECTION row of a chain in the build report.
miyura_rig::json::Value selection_row(hs::Harness& h, int32_t chain) {
    size_t n = 0;
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, MIYURA_RIG_REPORT_SELECTION, nullptr, 0, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> buf(n + 1u, '\0');
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, MIYURA_RIG_REPORT_SELECTION, buf.data(), buf.size(), &n), MIYURA_RIG_OK);
    miyura_rig::json::Value v;
    miyura_rig::Error e;
    CHECK(miyura_rig::json::parse(buf.data(), n, v, e));
    const miyura_rig::json::Value* s = v.find("selection");
    const miyura_rig::json::Value* rows = s ? s->find("chains") : nullptr;
    CHECK(rows != nullptr && chain >= 0 && static_cast<size_t>(chain) < rows->arr.size());
    return rows && chain >= 0 && static_cast<size_t>(chain) < rows->arr.size() ? rows->arr[static_cast<size_t>(chain)]
                                                                                : miyura_rig::json::Value();
}
int64_t num(const miyura_rig::json::Value& v, const char* k) {
    int64_t x = -999;
    const miyura_rig::json::Value* p = v.find(k);
    CHECK(p != nullptr && p->as_int64(x));
    return x;
}
std::string str(const miyura_rig::json::Value& v, const char* k) {
    const miyura_rig::json::Value* p = v.find(k);
    CHECK(p != nullptr);
    return p ? p->s : std::string();
}

}  // namespace

// Two skinned bones and a weightless end bone (VRoid front hair): two bones, the end bone's head is the tail node.
TEST(r45_weightless_end_cut_and_gives_the_tail) {
    for (uint32_t flags : {0u, static_cast<uint32_t>(MIYURA_RIG_DISCOVER_STRIP_NAMES)}) {
        hs::Human hu = base();
        const float root[3] = {0.0f, 1.30f, 0.15f};
        const std::vector<int> b = strand(hu, "strand", hu.chest, root, 2, 1);
        // the last skinned bone's own tail points back up (as in the 0513 skirt): the end bone's head gives the tail node
        float* t = &hu.rig.tail[static_cast<size_t>(b[1]) * 3];
        t[1] = hu.rig.head[static_cast<size_t>(b[1]) * 3 + 1] + 0.03f;
        hs::Harness h;
        CHECK(h.build(hu, flags));
        const MiyuraRigChainInfo ci = info(h, "strand_00");
        CHECK_EQ(ci.bone_count, 2u);
        CHECK_EQ(ci.node_count, 3u);
        CHECK_EQ(ci.skip_reason, MIYURA_RIG_SKIP_NONE);
        const int32_t c = chain_of(h, "strand_00");
        const miyura_rig::json::Value row = selection_row(h, c);
        CHECK_EQ(num(row, "trimmed_end_bones"), 1);
        CHECK(str(row, "tail_from") == h.human.rig.names[static_cast<size_t>(b[2])]);
        CHECK(num(row, "core_chain") >= 0);
        std::vector<uint32_t> bones(4, 0u);
        size_t nb = 0;
        CHECK_EQ(miyura_rig_get_chain_bones(h.ctx, static_cast<uint32_t>(c), bones.data(), bones.size(), &nb), MIYURA_RIG_OK);
        CHECK_EQ(nb, static_cast<size_t>(2));
        CHECK_EQ(bones[1], static_cast<uint32_t>(b[1]));
    }
}

// One skinned bone and a weightless end bone (VRoid short skirt column): a single bone plus the tail node is simulated.
TEST(r45_single_bone_with_weightless_end_is_simulated) {
    hs::Human hu = base();
    const float root[3] = {0.16f, 0.92f, 0.05f};
    strand(hu, "short_col", hu.hips, root, 1, 1);
    hs::Harness h;
    CHECK(h.build(hu));
    const MiyuraRigChainInfo ci = info(h, "short_col_00");
    CHECK_EQ(ci.bone_count, 1u);
    CHECK_EQ(ci.node_count, 2u);
    CHECK_EQ(ci.skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK(num(selection_row(h, chain_of(h, "short_col_00")), "core_chain") >= 0);
}

// A whole string without skin and without skinned descendants is skipped; an explicit preset keeps it, also across
// rediscovery. Weightless bones inside a chain, or above skinned bones, stay.
TEST(r45_weightless_string_skipped_middle_and_ancestors_kept) {
    hs::Human hu = base();
    const float r0[3] = {0.0f, 1.30f, 0.15f}, r1[3] = {0.04f, 1.30f, 0.15f}, r2[3] = {-0.04f, 1.30f, 0.15f};
    strand(hu, "dead", hu.chest, r0, 0, 3);
    // skinned, weightless, skinned
    std::vector<int> mid = hs::add_chain(hu.rig, "mid_a", hu.chest, r1, kDown, 0.03f, 1);
    mid = hs::add_chain(hu.rig, "mid_b", mid.back(), &hu.rig.tail[static_cast<size_t>(mid.back()) * 3], kDown, 0.03f, 1, true);
    hs::add_chain(hu.rig, "mid_c", mid.back(), &hu.rig.tail[static_cast<size_t>(mid.back()) * 3], kDown, 0.03f, 1);
    // weightless root above skinned bones (a valid descendant)
    std::vector<int> up = hs::add_chain(hu.rig, "up_a", hu.chest, r2, kDown, 0.03f, 2, true);
    hs::add_chain(hu.rig, "up_b", up.back(), &hu.rig.tail[static_cast<size_t>(up.back()) * 3], kDown, 0.03f, 1);
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(info(h, "dead_end_00").skip_reason, MIYURA_RIG_SKIP_NO_SKIN);
    CHECK_EQ(info(h, "dead_end_00").bone_count, 3u);
    CHECK_EQ(info(h, "mid_a_00").bone_count, 3u);
    CHECK_EQ(info(h, "mid_a_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(info(h, "up_a_00").bone_count, 3u);
    CHECK_EQ(info(h, "up_a_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(num(selection_row(h, chain_of(h, "dead_end_00")), "core_chain"), -1);

    int32_t ribbon = -1;
    CHECK_EQ(miyura_rig_find_preset(h.ctx, "ribbon", &ribbon), MIYURA_RIG_OK);
    const int32_t c = chain_of(h, "dead_end_00");
    CHECK_EQ(miyura_rig_set_chain_preset(h.ctx, static_cast<uint32_t>(c), ribbon), MIYURA_RIG_OK);
    CHECK_EQ(info(h, "dead_end_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(info(h, "dead_end_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK(num(selection_row(h, chain_of(h, "dead_end_00")), "core_chain") >= 0);
}

// No skin given: skin contribution unknown, nothing is cut or skipped.
TEST(r45_no_skin_is_unknown) {
    hs::Human hu = base();
    const float root[3] = {0.0f, 1.30f, 0.15f}, r1[3] = {0.04f, 1.30f, 0.15f};
    strand(hu, "strand", hu.chest, root, 2, 1);
    strand(hu, "dead", hu.chest, r1, 0, 3);
    hu.rig.skin_pos.clear();
    hu.rig.skin_off.assign(1, 0u);
    hu.rig.skin_bone.clear();
    hu.rig.skin_w.clear();
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(info(h, "strand_00").bone_count, 3u);
    CHECK_EQ(info(h, "dead_end_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(num(selection_row(h, chain_of(h, "strand_00")), "trimmed_end_bones"), 0);
}

// A manually added root keeps its chain as walked: the weightless end stays (explicit override).
TEST(r45_manual_root_keeps_the_weightless_end) {
    hs::Human hu = base();
    const float root[3] = {0.0f, 1.30f, 0.15f}, r1[3] = {0.04f, 1.30f, 0.15f};
    const std::vector<int> b = strand(hu, "strand", hu.chest, root, 2, 1);
    const std::vector<int> d = strand(hu, "dead", hu.chest, r1, 0, 3);
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(info(h, "strand_00").bone_count, 2u);
    CHECK_EQ(miyura_rig_manual_add_chain_root(h.ctx, static_cast<uint32_t>(b[0])), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_manual_add_chain_root(h.ctx, static_cast<uint32_t>(d[0])), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(info(h, "strand_00").bone_count, 3u);
    CHECK_EQ(info(h, "strand_00").node_count, 4u);
    CHECK_EQ(info(h, "dead_end_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(num(selection_row(h, chain_of(h, "strand_00")), "trimmed_end_bones"), 0);
}

// A chain end that continues into a host end marker (IS_END child, e.g. a PMX tip bone) is the author's extent: weightless
// end bones before the marker stay, and a weightless string ending at a marker is not skipped.
TEST(r45_end_marker_keeps_the_authored_extent) {
    hs::Human hu = base();
    const float root[3] = {0.0f, 1.30f, 0.15f}, r1[3] = {0.04f, 1.30f, 0.15f};
    const std::vector<int> b = strand(hu, "pmx_col", hu.chest, root, 2, 3);
    const std::vector<int> d = strand(hu, "pmx_dead", hu.chest, r1, 0, 3);
    hu.rig.bone_flags.assign(hu.rig.names.size(), 0u);
    hu.rig.bone_flags[static_cast<size_t>(b.back())] = MIYURA_RIG_BONE_IS_END;
    hu.rig.bone_flags[static_cast<size_t>(d.back())] = MIYURA_RIG_BONE_IS_END;
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(info(h, "pmx_col_00").bone_count, 4u);
    CHECK_EQ(info(h, "pmx_col_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(info(h, "pmx_dead_end_00").bone_count, 2u);
    CHECK_EQ(info(h, "pmx_dead_end_00").skip_reason, MIYURA_RIG_SKIP_NONE);
    CHECK_EQ(num(selection_row(h, chain_of(h, "pmx_col_00")), "trimmed_end_bones"), 0);
}

namespace {

// A ring of 8 hip columns: `skinned` skinned bones, then `weightless` bones; every third column has one more skinned bone
// instead of a weightless one when mixed is set.
hs::Human skirt_ring(int skinned, int weightless, bool mixed = false) {
    hs::Human hu = base();
    for (int c = 0; c < 8; ++c) {
        const float a = 6.2831853f * (static_cast<float>(c) + 0.5f) / 8.0f;
        const float root[3] = {0.17f * std::cos(a), 0.92f, 0.17f * std::sin(a)};
        const bool full = mixed && c % 3 == 0;
        std::vector<int> b = hs::add_chain(hu.rig, "skirt_" + std::to_string(c), hu.hips, root, kDown, 0.12f, skinned + (full ? 1 : 0));
        if (full) continue;
        const float* t = &hu.rig.tail[static_cast<size_t>(b.back()) * 3];
        const float at[3] = {t[0], t[1], t[2]};
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c) + "_end", b.back(), at, kDown, 0.12f, weightless, true);
    }
    return hu;
}

}  // namespace

// Cutting a weightless end off does not cost a sheet its row: the cut bone's head is the last row, without an output bone.
TEST(r6_weightless_ends_keep_the_sheet_row) {
    struct Case {
        int skinned, weightless;
        bool mixed;
        uint32_t rows, outputs;
    };
    for (const Case& k : {Case{1, 1, false, 2u, 8u}, Case{3, 1, false, 4u, 24u}, Case{3, 2, false, 4u, 24u}, Case{3, 1, true, 4u, 27u}}) {
        hs::Harness h;
        CHECK(h.build(skirt_ring(k.skinned, k.weightless, k.mixed)));
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
        CHECK_EQ(mc.sheet_count, 1u);
        const miyura_rig::BuiltModel& m = h.ctx->c.model;
        CHECK_EQ(m.core_sheets.size(), size_t{1});
        if (m.core_sheets.size() != 1u) continue;
        CHECK_EQ(m.core_sheets[0].row_count, k.rows);
        CHECK_EQ(m.core_sheets[0].col_count, 8u);
        uint32_t outputs = 0;
        for (const miyura_rig::OutRow& o : m.out_rows) {
            if (o.body_kind != MIYURA_BODY_KIND_SHEET) continue;
            ++outputs;
            CHECK(h.human.rig.names[o.bone].find("_end") == std::string::npos);
        }
        CHECK_EQ(outputs, k.outputs);
        const miyura_rig::BuiltBody& b = m.bodies[m.chain_count];
        for (uint32_t c = 0; c < 8u; ++c) {  // evenly spaced rows down to the cut bone's head
            const double seg = b.seg_len[(k.rows - 1u) * 8u + c];
            CHECK(std::fabs(seg - 0.12) < 1e-5);
        }
        CHECK(h.make_session());
        const std::vector<float> in = h.human.rig.pose();
        std::vector<float> q(static_cast<size_t>(h.output_count()) * 4u), p(static_cast<size_t>(h.output_count()) * 3u);
        for (int f = 0; f < 30; ++f) {
            MiyuraRigStepOptions so;
            miyura_rig_step_options_default(&so);
            so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
            so.frame_index = static_cast<uint64_t>(f);
            so.dt_seconds = 1.0f / 30.0f;
            CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        }
        for (float x : q) CHECK(std::isfinite(x));
    }
    // one skinned bone and nothing behind it: still too short for a sheet
    hs::Harness h;
    CHECK(h.build(skirt_ring(1, 0)));
    CHECK_EQ(h.ctx->c.model.sheet_count, 0u);
}

TFW_MAIN()

// Writeback: the output bones rebuilt by FK from the host-frame locals put every bone tail on the next core node
// (< 1 mm) while the anchor moves, also when the rest nodes were pushed out of a collider; the node readback is in the host frame and only covers core chains.
TEST(r45_chain_nodes_match_the_written_bone_tails) {
    hs::Human hu = base();
    const float root[3] = {0.0f, 1.30f, 0.15f}, r1[3] = {0.04f, 1.30f, 0.15f};
    const std::vector<int> b = strand(hu, "shawl", hu.chest, root, 5, 0);
    strand(hu, "dead", hu.chest, r1, 0, 3);
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK(h.make_session());
    if (!h.sess) return;
    const int32_t c = chain_of(h, "shawl_00");
    CHECK(c >= 0);
    uint32_t n = 0;
    float one[3];
    CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, static_cast<uint32_t>(c), one, 1u, &n),
             MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(n, 6u);
    CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, static_cast<uint32_t>(c), nullptr, 0u, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, 6u);
    CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, static_cast<uint32_t>(chain_of(h, "dead_end_00")), one, 1u, &n),
             MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(miyura_rig_session_get_chain_nodes(nullptr, 0u, one, 1u, &n), MIYURA_RIG_ERR_NULL_POINTER);

    const uint32_t no = h.output_count();
    std::vector<MiyuraRigOutputBone> rows(no);
    size_t need = 0;
    CHECK_EQ(miyura_rig_session_get_output_bones(h.sess, rows.data(), rows.size(), &need), MIYURA_RIG_OK);
    // the strand starts inside the chest: its rest nodes are pushed out, which the bones must show as a rotation
    uint32_t core = 0xFFFFFFFFu, pushed = 0;
    for (const MiyuraRigOutputBone& r : rows)
        if (static_cast<int32_t>(r.bone) == b[0]) core = r.body_index;
    uint32_t np = 0;
    CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, nullptr, 0u, &np), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagPushout> po(np);
    CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, po.data(), np, &np), MIYURA_RIG_OK);
    for (const MiyuraRigDiagPushout& r : po)
        if (r.body_kind == 0u && r.body_index == core && (r.flags & MIYURA_RIG_PUSHOUT_FLAG_PUSHED)) ++pushed;
    CHECK(pushed > 0u);
    std::vector<float> q(static_cast<size_t>(no) * 4u), p(static_cast<size_t>(no) * 3u), nodes(18);
    const hs::Rig& rg = h.human.rig;
    double worst = 0.0, swing = 0.0;
    for (int f = 0; f < 40; ++f) {
        std::vector<float> in = rg.pose();
        const float dx = 0.06f * std::sin(0.4f * static_cast<float>(f));  // the anchor swings sideways
        for (size_t k = 0; k < rg.names.size(); ++k) in[k * 16u + 3u] += dx;
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        if (f == 0) so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, static_cast<uint32_t>(c), nodes.data(), 6u, &n), MIYURA_RIG_OK);
        // node 0 sits on the first bone's head, which follows the anchor
        CHECK(std::fabs(nodes[0] - (rg.head[static_cast<size_t>(b[0]) * 3u] + dx)) < 1e-4f);
        swing = std::max(swing, static_cast<double>(std::fabs(nodes[15] - nodes[0])));
        // FK over the chain rows (parent-first), the first row's parent is the anchor bone's input world
        double W[16];
        const float* A = &in[static_cast<size_t>(hu.chest) * 16u];
        for (int k = 0; k < 16; ++k) W[k] = A[k];
        for (uint32_t i = 0; i < no; ++i) {
            if (rows[i].body_kind != 0u || static_cast<int32_t>(rows[i].bone) != b[rows[i].node_index]) continue;
            const float* qq = &q[i * 4u];
            const double w = qq[0], x = qq[1], y = qq[2], z = qq[3];
            const double L[16] = {1 - 2 * (y * y + z * z), 2 * (x * y - w * z),     2 * (x * z + w * y),     p[i * 3u],
                                  2 * (x * y + w * z),     1 - 2 * (x * x + z * z), 2 * (y * z - w * x),     p[i * 3u + 1u],
                                  2 * (x * z - w * y),     2 * (y * z + w * x),     1 - 2 * (x * x + y * y), p[i * 3u + 2u],
                                  0, 0, 0, 1};
            double M[16];
            for (int r = 0; r < 4; ++r)
                for (int k = 0; k < 4; ++k) {
                    M[r * 4 + k] = 0.0;
                    for (int j = 0; j < 4; ++j) M[r * 4 + k] += W[r * 4 + j] * L[j * 4 + k];
                }
            for (int k = 0; k < 16; ++k) W[k] = M[k];
            const size_t bi = static_cast<size_t>(rows[i].bone) * 3u;
            const double d[3] = {rg.tail[bi] - rg.head[bi], rg.tail[bi + 1] - rg.head[bi + 1], rg.tail[bi + 2] - rg.head[bi + 2]};
            const uint32_t nx = rows[i].node_index + 1u;
            double e = 0.0;
            for (int r = 0; r < 3; ++r) {
                const double t = W[r * 4] * d[0] + W[r * 4 + 1] * d[1] + W[r * 4 + 2] * d[2] + W[r * 4 + 3];
                e += (t - nodes[nx * 3u + static_cast<uint32_t>(r)]) * (t - nodes[nx * 3u + static_cast<uint32_t>(r)]);
            }
            worst = std::max(worst, std::sqrt(e));
        }
    }
    CHECK(swing > 0.005);   // the strand really lags behind the anchor
    CHECK(worst < 0.001);   // writeback < 1 mm
    std::printf("  chain node vs written bone tail: worst %.3f mm, end swing %.1f mm\n", worst * 1000.0, swing * 1000.0);
}

// Hair in sleeve: an upper arm whose own tail points away from the forearm (FBX / VRM local-axis tails) still gets
// a capsule from its head to the forearm's head, fitted to its skin (not to a stick pointing up).
TEST(r45_upper_arm_capsule_runs_to_the_forearm_head) {
    hs::Human hu = base();
    const size_t ua = static_cast<size_t>(hu.upper_arm_l) * 3u;
    const float head_y = hu.rig.head[ua + 1];
    hu.rig.tail[ua] = hu.rig.head[ua];
    hu.rig.tail[ua + 1] = head_y + 0.22f;  // tail straight up
    hu.rig.tail[ua + 2] = hu.rig.head[ua + 2];
    int lower = -1;
    for (size_t b = 0; b < hu.rig.parent.size(); ++b)
        if (hu.rig.parent[b] == hu.upper_arm_l) lower = static_cast<int>(b);
    CHECK(lower >= 0);
    hs::Harness h;
    CHECK(h.build(hu));
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0u, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    bool found = false;
    for (const MiyuraRigDiagCollider& c : v) {
        if (c.bone_a != hu.upper_arm_l) continue;
        found = true;
        const float* lh = &hu.rig.head[static_cast<size_t>(lower) * 3u];
        for (int k = 0; k < 3; ++k) CHECK(std::fabs(c.point_b[k] - lh[k]) < 1e-4f);
        CHECK_EQ(c.bone_b, -1);  // the forearm is another zone: the capsule stays on the upper arm
        CHECK(c.fit_radius > 0.025f && c.fit_radius < 0.045f);  // the arm's 4 cm skin ring, not a stick pointing up
    }
    CHECK(found);
}

// Hair strands collide with the radius of their own mesh: the node radius follows the skin cross-section (q75
// distance to the strand axis, 8..28 mm), seen here in the rest penetration of a strand laid against the head.
TEST(r45_hair_node_radius_follows_the_skin_cross_section) {
    double pen[2] = {0.0, 0.0};
    const float rings[2] = {0.005f, 0.02f};
    for (int k = 0; k < 2; ++k) {
        hs::HumanOptions o;
        o.twintail = false;
        o.ribbons = false;
        o.skirt = false;
        hs::Human hu = hs::make_human(o);
        const float root[3] = {0.0f, 1.68f, -0.159f}, down[3] = {0.0f, -1.0f, 0.0f};
        hs::add_chain(hu.rig, "probe_hair", hu.head_bone, root, down, 0.05f, 5, false, rings[k]);
        hs::Harness h;
        CHECK(h.build(hu));
        uint32_t n = 0;
        CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, nullptr, 0u, &n), MIYURA_RIG_OK);
        std::vector<MiyuraRigDiagPushout> v(n);
        CHECK_EQ(miyura_rig_get_diag_pushouts(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
        for (const MiyuraRigDiagPushout& r : v)
            if (r.body_kind == 0u) pen[k] = std::max(pen[k], static_cast<double>(r.raw_penetration_m));
    }
    // 8 mm (5 mm ring, clamped up) against 20 mm: the thin strand clears the head at rest, the thick one does not
    CHECK(pen[0] == 0.0);
    CHECK(pen[1] > 0.005 && pen[1] < 0.012);
}

// A flat, wide trunk piece on the midline (an upper chest twice as wide as deep) gets a capsule across the body through
// its cloud centre, slim enough to follow the back; a round one keeps the capsule along the bone.
TEST(r45_flat_trunk_piece_gets_a_lateral_capsule) {
    float r_round = 0.0f, r_flat = 0.0f;
    for (float depth : {-1.0f, 0.06f}) {
        hs::HumanOptions o;
        o.skirt = false;
        o.upper_chest_depth = depth;
        hs::Human hu = hs::make_human(o);
        int upper = -1;
        for (size_t b = 0; b < hu.rig.names.size(); ++b)
            if (hu.rig.names[b] == "upper_chest") upper = static_cast<int>(b);
        hs::Harness h;
        CHECK(h.build(hu));
        uint32_t n = 0;
        CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0u, &n), MIYURA_RIG_OK);
        std::vector<MiyuraRigDiagCollider> v(n);
        CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
        bool found = false;
        for (const MiyuraRigDiagCollider& c : v) {
            if (c.bone_a != upper) continue;
            found = true;
            const float dx = c.point_b[0] - c.point_a[0], dy = c.point_b[1] - c.point_a[1];
            if (depth < 0.0f) {
                r_round = c.fit_radius;
                CHECK(std::fabs(dx) < 1e-4f);  // along the bone (up)
                CHECK(dy > 0.1f);
            } else {
                r_flat = c.fit_radius;
                CHECK(std::fabs(dx) > 0.02f);  // across the body
                CHECK(std::fabs(dy) < 1e-4f);
                CHECK_EQ(c.bone_b, -1);
                CHECK(std::fabs(0.5f * (c.point_a[1] + c.point_b[1]) - 1.425f) < 0.01f);  // through the cloud centre
            }
        }
        CHECK(found);
    }
    CHECK(r_round > 0.12f);
    CHECK(r_flat > 0.05f && r_flat < 0.09f);
}

// The flat test is for the trunk only: a thigh whose skin is mostly a wide flat band (shorts, a garter frill) keeps the
// capsule along the bone.
TEST(r6_flat_band_on_a_thigh_keeps_the_limb_capsule) {
    hs::HumanOptions o;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const int thigh = hu.rig.find("upper_leg_L");
    for (int ring = 0; ring < 6; ++ring)
        for (int k = 0; k < 40; ++k) {
            const float a = 6.2831853f * static_cast<float>(k) / 40.0f;
            const float p[3] = {0.09f + 0.12f * std::cos(a), 0.78f + 0.01f * static_cast<float>(ring), 0.04f * std::sin(a)};
            hu.rig.skin_pos.insert(hu.rig.skin_pos.end(), p, p + 3);
            hu.rig.skin_bone.push_back(static_cast<uint32_t>(thigh));
            hu.rig.skin_w.push_back(1.0f);
            hu.rig.skin_off.push_back(static_cast<uint32_t>(hu.rig.skin_bone.size()));
        }
    hs::Harness h;
    CHECK(h.build(hu));
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0u, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    bool found = false;
    for (const MiyuraRigDiagCollider& c : v) {
        if (c.bone_a != thigh) continue;
        found = true;
        CHECK(std::fabs(c.point_b[0] - c.point_a[0]) < 1e-4f);
        CHECK(std::fabs(c.point_b[1] - c.point_a[1]) > 0.3f);
    }
    CHECK(found);
}
