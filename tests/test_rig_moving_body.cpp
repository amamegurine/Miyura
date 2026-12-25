// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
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

const BuiltModel& model(MiyuraRigContext* c) { return c->c.model; }

// The default presets with a value put into the block that follows `after` inside the preset `name`.
std::string with_value(std::string doc, const char* name, const std::string& after, const std::string& text) {
    const size_t at = doc.find(std::string("\"name\": \"") + name + "\"");
    CHECK(at != std::string::npos);
    const size_t p = doc.find(after, at);
    CHECK(p != std::string::npos);
    if (p != std::string::npos) doc.insert(p + after.size(), text);
    return doc;
}

std::string given(const std::string& doc) {
    std::string s = with_value(doc, "skirt", "\"sheet\": {", "\"air_follow\": 0.35, ");
    s = with_value(s, "cape", "\"sheet\": {", "\"air_follow\": 0.5, ");
    return with_value(s, "ponytail", "\"chain\": {", "\"air_follow\": 0.15, ");  // what the naming rules give a twintail
}

void reload(hs::Harness& h, const std::string& doc) {
    CHECK_EQ(miyura_rig_load_presets(h.ctx, doc.data(), doc.size(), &h.err), MIYURA_RIG_OK);  // rebuilds
}

uint32_t chain_of(hs::Harness& h, const std::string& root) {
    const int bone = h.human.rig.find(root);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) return c;
    }
    CHECK(false);
    return 0;
}

const MiyuraChainDesc& chain_desc(hs::Harness& h, const std::string& root) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain_of(h, root), &bi), MIYURA_RIG_OK);
    CHECK(bi.core_chain_index >= 0);
    return model(h.ctx).core_chains[static_cast<size_t>(bi.core_chain_index < 0 ? 0 : bi.core_chain_index)];
}

// Skirt ring and cape: every body has the flag, the sheets these values.
void expect_values(const BuiltModel& m, float ring, float cape) {
    CHECK_EQ(m.core_sheets.size(), 2u);
    for (const MiyuraSheetDesc& s : m.core_sheets) {
        CHECK((s.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u);
        CHECK(s.air_follow == (s.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING ? ring : cape));
    }
    CHECK(!m.core_chains.empty());
    for (const MiyuraChainDesc& d : m.core_chains) {
        CHECK((d.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u);
        CHECK(d.stiffness_length == 0.07f && d.air_damping == 2.0f);  // the strand material, the same for every preset
    }
}

void expect_same(const BuiltModel& a, const BuiltModel& b) {
    CHECK_EQ(a.core_chains.size(), b.core_chains.size());
    CHECK_EQ(a.core_sheets.size(), b.core_sheets.size());
    for (size_t i = 0; i < a.core_chains.size() && i < b.core_chains.size(); ++i) {
        CHECK_EQ(a.core_chains[i].flags, b.core_chains[i].flags);
        CHECK(a.core_chains[i].air_follow == b.core_chains[i].air_follow);
        CHECK(a.core_chains[i].stiffness_length == b.core_chains[i].stiffness_length);
        CHECK(a.core_chains[i].air_damping == b.core_chains[i].air_damping);
    }
    for (size_t i = 0; i < a.core_sheets.size() && i < b.core_sheets.size(); ++i) {
        CHECK_EQ(a.core_sheets[i].flags, b.core_sheets[i].flags);
        CHECK(a.core_sheets[i].air_follow == b.core_sheets[i].air_follow);
    }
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

// A fresh context with the host convention and skeleton only, with the asset loaded.
struct Loaded {
    MiyuraRigContext* c = nullptr;
    Loaded(hs::Rig& rig, const std::string& text) {
        CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
        const MiyuraRigHostConvention hc = hs::host_convention();
        MiyuraRigError e{};
        e.struct_size = sizeof e;
        CHECK_EQ(miyura_rig_set_host_convention(c, &hc, &e), MIYURA_RIG_OK);
        const MiyuraRigSkeletonDesc sd = rig.skeleton();
        CHECK_EQ(miyura_rig_load_skeleton(c, &sd, &e), MIYURA_RIG_OK);
        const MiyuraRigStatus st = miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e);
        CHECK_EQ(st, MIYURA_RIG_OK);
        if (st != MIYURA_RIG_OK) std::printf("  load: code %u at %s\n", e.code, e.path);
    }
    ~Loaded() { miyura_rig_destroy(c); }
    Loaded(const Loaded&) = delete;
    Loaded& operator=(const Loaded&) = delete;
};

}  // namespace

TEST(every_body_moves_with_the_body_and_the_value_follows_the_preset) {
    hs::Harness h;
    CHECK(h.build(caped()));
    expect_values(model(h.ctx), 0.8f, 0.0f);
    for (const MiyuraChainDesc& d : model(h.ctx).core_chains) CHECK(d.air_follow == 1.0f - d.root_linear_inertia_scale);
}

TEST(pieces_cut_from_a_ring_keep_the_ring_value) {
    hs::HumanOptions o;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float down[3] = {0.0f, -1.0f, 0.0f};
    for (int c = 0; c < 8; ++c) {
        const float a = 6.2831853f * (static_cast<float>(c) + 0.5f) / 8.0f;
        const float root[3] = {0.17f * std::cos(a), 0.92f, 0.17f * std::sin(a)};
        const int leg = hu.rig.find(root[0] > 0.0f ? "upper_leg_L" : "upper_leg_R");
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c), leg, root, down, 0.09f, 5);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(model(h.ctx).core_sheets.size(), 2u);
    for (const MiyuraSheetDesc& s : model(h.ctx).core_sheets) {
        CHECK_EQ(s.topology_kind, MIYURA_SHEET_TOPO_OPEN_GRID);
        CHECK(s.air_follow == 0.8f);
    }
}

TEST(a_given_value_wins_and_reaches_the_strips) {
    hs::Harness h;
    CHECK(h.build(caped()));
    reload(h, given(h.presets_json));
    expect_values(model(h.ctx), 0.35f, 0.5f);
    CHECK(chain_desc(h, "twintail_R_00").air_follow == 0.15f);
    // the skirt as strips: without a value the strip's own rule, with one the skirt preset's
    hs::Harness s;
    CHECK(s.build(caped(), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS));
    const MiyuraChainDesc& before = chain_desc(s, "skirt_0_00");
    CHECK(before.air_follow == 1.0f - before.root_linear_inertia_scale);
    reload(s, given(s.presets_json));
    CHECK(chain_desc(s, "skirt_0_00").air_follow == 0.35f);
    size_t n = 0;
    miyura_rig_get_build_report(s.ctx, MIYURA_RIG_REPORT_SELECTION, nullptr, 0, &n);
    std::string report(n + 1u, '\0');
    CHECK_EQ(miyura_rig_get_build_report(s.ctx, MIYURA_RIG_REPORT_SELECTION, &report[0], report.size(), &n), MIYURA_RIG_OK);
    CHECK(report.find("\"retreat_carried\":[\"air_follow\"]") != std::string::npos);
}

TEST(a_v2_asset_has_neither) {
    hs::Harness h;
    CHECK(h.build(caped()));
    reload(h, given(h.presets_json));
    h.ctx->c.ov.only_declared = true;  // what loading a v2 asset sets (the chains are already discovered)
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
    CHECK(!model(h.ctx).core_chains.empty());
    CHECK(!model(h.ctx).core_sheets.empty());
    for (const MiyuraChainDesc& d : model(h.ctx).core_chains)
        CHECK((d.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) == 0u && d.air_follow == 0.0f && d.stiffness_length == 0.0f &&
              d.air_damping == 0.0f);
    for (const MiyuraSheetDesc& s : model(h.ctx).core_sheets)
        CHECK((s.flags & MIYURA_SHEET_FLAG_MOVING_BODY) == 0u && s.air_follow == 0.0f);
}

TEST(both_asset_forms_carry_flag_and_value) {
    for (int edited = 0; edited < 2; ++edited) {
        hs::Harness h;
        CHECK(h.build(caped()));
        if (edited) reload(h, given(h.presets_json));
        for (const uint32_t flags : {static_cast<uint32_t>(MIYURA_RIG_ASSET_EXPORT_FULL), 0u}) {
            const std::string t = export_text(h.ctx, flags);
            if (flags != 0u) CHECK(t.find(edited ? "\"air_follow\":0.35" : "\"air_follow\":0.8") != std::string::npos);
            const Loaded a(h.human.rig, t);
            expect_same(model(a.c), model(h.ctx));
            CHECK(export_text(a.c, flags) == t);
        }
    }
}

TEST(a_full_asset_from_before_loads_as_it_was) {
    hs::Harness h;
    CHECK(h.build(caped()));
    // the model as the library wrote it before the flag existed
    for (MiyuraChainDesc& d : h.ctx->c.model.core_chains) {
        d.flags &= ~MIYURA_CHAIN_FLAG_MOVING_BODY;
        d.air_follow = 0.0f;
        d.stiffness_length = 0.0f;
        d.air_damping = 0.0f;
    }
    for (MiyuraSheetDesc& s : h.ctx->c.model.core_sheets) {
        s.flags &= ~MIYURA_SHEET_FLAG_MOVING_BODY;
        s.air_follow = 0.0f;
    }
    for (BuiltModel::ExtBlock& b : h.ctx->c.model.ext) {
        if (b.id != 5u) continue;  // nor did the X5 block have sheet records
        b.words.resize(4u + 9u * h.ctx->c.model.chain_count);
        b.words[0] = static_cast<uint32_t>(4u * b.words.size());
        b.words[2] = 0u;
    }
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    CHECK(t.find("\"air_follow\":") == std::string::npos);
    CHECK(t.find("\"stiffness_length\":") == std::string::npos && t.find("\"air_damping\":") == std::string::npos);
    const Loaded a(h.human.rig, t);
    expect_same(model(a.c), model(h.ctx));
    CHECK(export_text(a.c, MIYURA_RIG_ASSET_EXPORT_FULL) == t);
}

TFW_MAIN()
