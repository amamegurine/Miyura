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

// The default human (straight skirt ring, twintails, ribbons) with a cape of five columns on the back.
hs::Human caped() {
    hs::Human hu = hs::make_human();
    const float down[3] = {0.0f, -1.0f, 0.0f};
    for (int c = 0; c < 5; ++c) {
        const float root[3] = {-0.16f + 0.08f * static_cast<float>(c), 1.40f, -0.24f};
        hs::add_chain(hu.rig, "cape_" + std::to_string(c), hu.chest, root, down, 0.08f, 6);
    }
    return hu;
}

std::vector<uint32_t> x5_words(const MiyuraRigContext* c) {
    for (const BuiltModel::ExtBlock& b : c->c.model.ext)
        if (b.id == 5u) return b.words;
    return {};
}

std::string export_text(MiyuraRigContext* ctx, uint32_t flags) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    size_t n = 0;
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, nullptr, 0, &n, &e), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> b(n + 1u, '\0');
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, b.data(), b.size(), &n, &e), MIYURA_RIG_OK);
    return std::string(b.data(), n);
}

std::vector<uint32_t> loaded_words(hs::Rig& rig, const std::string& text) {
    MiyuraRigContext* c = nullptr;
    CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
    const MiyuraRigHostConvention hc = hs::host_convention();
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    CHECK_EQ(miyura_rig_set_host_convention(c, &hc, &e), MIYURA_RIG_OK);
    const MiyuraRigSkeletonDesc sd = rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(c, &sd, &e), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e), MIYURA_RIG_OK);
    const std::vector<uint32_t> w = x5_words(c);
    miyura_rig_destroy(c);
    return w;
}

// The pose turned a quarter about the vertical and moved 2 m along x.
std::vector<float> cut_pose(const hs::Human& hu) {
    std::vector<float> m = hu.rig.pose();
    for (size_t b = 0; b < m.size() / 16u; ++b)
        for (int k = 0; k < 4; ++k) {
            const float x = m[b * 16 + static_cast<size_t>(k)], z = m[b * 16 + 8 + static_cast<size_t>(k)];
            m[b * 16 + static_cast<size_t>(k)] = z + (k == 3 ? 2.0f : 0.0f);
            m[b * 16 + 8 + static_cast<size_t>(k)] = -x;
        }
    return m;
}

void step(MiyuraRigSession* s, const std::vector<float>& in, uint64_t f) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = f == 0u ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
    so.frame_index = f;
    so.dt_seconds = 1.0f / 30.0f;
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u);
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &e), MIYURA_RIG_OK);
}

std::vector<MiyuraSheetDebugParticle> particles(MiyuraRigSession* s, uint32_t sheet) {
    uint32_t n = 0u, edges = 0u;
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(s, sheet, nullptr, 0u, &n, nullptr, 0u, &edges), MIYURA_RIG_OK);
    std::vector<MiyuraSheetDebugParticle> p(n);
    for (MiyuraSheetDebugParticle& q : p) q.struct_size = sizeof q;
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(s, sheet, p.data(), n, &n, nullptr, 0u, &edges), MIYURA_RIG_OK);
    return p;
}

}  // namespace

TEST(sheets_get_records_like_the_chains) {
    hs::Harness h;
    CHECK(h.build(caped()));
    const BuiltModel& m = h.ctx->c.model;
    const std::vector<uint32_t> w = x5_words(h.ctx);
    CHECK_EQ(m.sheet_count, 2u);
    CHECK_EQ(w.size(), static_cast<size_t>(4u + 9u * (m.chain_count + 2u)));
    if (w.size() != 4u + 9u * (m.chain_count + 2u) || m.chain_count == 0u) return;
    CHECK_EQ(w[2], 2u);
    for (uint32_t s = 0; s < 2u; ++s) {
        const size_t r = 4u + 9u * (m.chain_count + s);
        CHECK_EQ(w[r + 4u], w[4u + 4u]);  // thresholds of the rule, as the first chain's
        CHECK_EQ(w[r + 5u], w[4u + 5u]);
        CHECK_EQ(w[r + 6u], 0xFFFFFFFFu);
        CHECK_EQ(w[r + 7u], 3u);
        CHECK_EQ(w[r + 8u], w[4u + 8u]);
    }
    for (const uint32_t flags : {static_cast<uint32_t>(MIYURA_RIG_ASSET_EXPORT_FULL), 0u})
        CHECK(loaded_words(h.human.rig, export_text(h.ctx, flags)) == w);
}

TEST(a_camera_cut_takes_the_skirt_along) {
    hs::Harness h;
    CHECK(h.build(caped()));
    MiyuraRigSession *cut = nullptr, *still = nullptr;
    // from the build: a plain session runs without extensions
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &cut, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &still, &h.err), MIYURA_RIG_OK);
    if (!cut || !still) return;
    const std::vector<float> here = h.human.rig.pose(), there = cut_pose(h.human);
    for (uint32_t f = 0u; f <= 60u; ++f) {
        step(cut, f < 60u ? here : there, f);
        step(still, here, f);
    }
    for (uint32_t s = 0u; s < 2u; ++s) {
        const std::vector<MiyuraSheetDebugParticle> a = particles(cut, s), b = particles(still, s);
        CHECK(!a.empty() && a.size() == b.size());
        float worst = 0.0f;
        for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
            const float x = -a[i].pos[2], y = a[i].pos[1], z = a[i].pos[0] - 2.0f;  // back into the body's frame
            const float dx = x - b[i].pos[0], dy = y - b[i].pos[1], dz = z - b[i].pos[2];
            worst = std::fmax(worst, std::sqrt(dx * dx + dy * dy + dz * dz));
        }
        CHECK(worst < 0.005f);
    }
    miyura_rig_session_destroy(cut);
    miyura_rig_session_destroy(still);
}

TEST(a_v2_asset_has_no_sheet_records) {
    hs::Harness h;
    CHECK(h.build(caped()));
    h.ctx->c.ov.only_declared = true;  // what loading a v2 asset sets (the chains are already discovered)
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
    const std::vector<uint32_t> w = x5_words(h.ctx);
    CHECK(!h.ctx->c.model.core_sheets.empty());
    CHECK_EQ(w.size(), static_cast<size_t>(4u + 9u * h.ctx->c.model.chain_count));
    if (w.size() > 2u) CHECK_EQ(w[2], 0u);
}

TFW_MAIN()
