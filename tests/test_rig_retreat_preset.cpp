// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

// The default presets with `insert` put after `anchor` inside the skirt preset; the anchor's own text can be replaced.
std::string skirt_doc(const std::vector<std::pair<std::string, std::string>>& edits) {
    std::string s = hs::read_text(hs::preset_dir() + "/default_presets.json");
    const size_t at = s.find("\"name\": \"skirt\"");
    CHECK(at != std::string::npos);
    for (const auto& e : edits) {
        const size_t p = s.find(e.first, at);
        CHECK(p != std::string::npos);
        if (p != std::string::npos) s.replace(p, e.first.size(), e.second);
    }
    return s;
}

struct Skirt {
    hs::Harness h;
    std::vector<MiyuraChainDesc> chains;  // the twelve columns
    std::vector<float> radius;            // node 1 of each
    std::string report;

    explicit Skirt(const std::string& doc) {
        hs::HumanOptions o;
        o.twintail = o.ribbons = false;
        CHECK(h.build(hs::make_human(o), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS));
        const MiyuraRigStatus st = miyura_rig_load_presets(h.ctx, doc.data(), doc.size(), &h.err);  // rebuilds the same model
        CHECK_EQ(st, MIYURA_RIG_OK);
        if (st != MIYURA_RIG_OK) std::printf("  %s %s\n", h.err.message, h.err.path);
        const Context& c = h.ctx->c;
        CHECK(c.built);
        for (size_t i = 0; i < c.model.core_chains.size(); ++i) {
            chains.push_back(c.model.core_chains[i]);
            radius.push_back(c.model.core_nodes[i][1].radius);
        }
        CHECK_EQ(chains.size(), 12u);
        size_t n = 0;
        miyura_rig_get_build_report(h.ctx, MIYURA_RIG_REPORT_SELECTION, nullptr, 0, &n);
        report.resize(n + 1u);
        CHECK_EQ(miyura_rig_get_build_report(h.ctx, MIYURA_RIG_REPORT_SELECTION, &report[0], report.size(), &n), MIYURA_RIG_OK);
    }
    bool says(const char* s) const { return report.find(s) != std::string::npos; }
};

bool close(float a, float b) { return std::fabs(a - b) <= 1.0e-4f * std::fabs(b) + 1.0e-7f; }

}  // namespace

TEST(an_untouched_skirt_runs_on_the_strip_preset_as_it_is) {
    const Skirt s(skirt_doc({}));
    for (size_t i = 0; i < s.chains.size(); ++i) {
        const MiyuraChainDesc& d = s.chains[i];
        CHECK(d.stiffness_rate == 14.0f && d.damping_rate == 25.2f && d.gravity_scale == 0.8f && d.wind_response == 0.5f);
        CHECK(d.root_linear_inertia_scale == 0.7f && d.root_angular_inertia_scale == 0.9f);
        CHECK(close(s.radius[i], 0.013f));  // radius_m 0.01 + collision_margin_m 0.003
    }
    CHECK(s.says("\"effective_preset\":\"cloth_strip\""));
    CHECK(s.says("\"retreat_carried\":[],\"retreat_ignored\":[]"));
}

TEST(changed_settings_with_a_chain_meaning_reach_the_chains) {
    const Skirt base(skirt_doc({}));
    const Skirt s(skirt_doc({{"\"wind_response\": 0.5", "\"wind_response\": 1.25, \"gravity_scale\": 0.3, \"max_speed_mps\": 4.0"},
                             {"\"thickness_m\": 0.008", "\"thickness_m\": 0.02, \"root_linear_inertia_scale\": 0.25, \"root_angular_inertia_scale\": 0.5"}}));
    for (size_t i = 0; i < s.chains.size(); ++i) {
        const MiyuraChainDesc& d = s.chains[i];
        CHECK(d.wind_response == 1.25f && d.gravity_scale == 0.3f && d.max_speed_mps == 4.0f);
        CHECK((d.flags & MIYURA_CHAIN_FLAG_SPEED_CAP) != 0u);
        CHECK(d.root_linear_inertia_scale == 0.25f && d.root_angular_inertia_scale == 0.5f);
        CHECK(close(s.radius[i], 0.02f));  // the whole distance, as on a sheet
        CHECK(d.stiffness_rate == 14.0f && d.damping_rate == 25.2f && d.aero_drag == base.chains[i].aero_drag);  // the strip's
    }
    CHECK(s.says("\"retreat_carried\":[\"gravity_scale\",\"wind_response\",\"max_speed_mps\",\"root_linear_inertia_scale\","
                 "\"root_angular_inertia_scale\",\"thickness_m\"]"));
}

TEST(the_fabric_goes_to_the_strip_and_not_to_a_silk_ribbon) {
    const Skirt base(skirt_doc({}));
    const Skirt s(skirt_doc({{"\"fabric_tier\": \"cotton_linen\"", "\"fabric_tier\": \"denim_wool\""}}));
    for (size_t i = 0; i < s.chains.size(); ++i) {
        CHECK(s.chains[i].stiffness_rate == 14.0f);  // not the ribbon's 12
        CHECK(close(s.chains[i].aero_drag, base.chains[i].aero_drag * 0.85f / 1.10f));
        CHECK(close(s.chains[i].damping_rate, 25.2f + 3.4f - 2.6f));
    }
    CHECK(s.says("\"effective_preset\":\"cloth_strip\""));
    CHECK(s.says("\"retreat_carried\":[\"fabric_tier\"]"));
}

TEST(extension_fields_of_the_skirt_preset_act_on_its_chains) {
    const Skirt s(skirt_doc({{"\"category\": \"skirt\"", "\"category\": \"skirt\", \"extensions\": {\"x5\": {\"translation_ratio\": 0.5}}"}}));
    const BuiltModel& m = s.h.ctx->c.model;
    bool seen = false;
    for (const BuiltModel::ExtBlock& b : m.ext) {
        if (b.id != 5u) continue;
        seen = true;
        for (size_t c = 0; c < m.chain_count; ++c) {
            float ratio = 0.0f;
            std::memcpy(&ratio, &b.words[4u + 9u * c], 4u);
            CHECK(ratio == 0.5f);
        }
    }
    CHECK(seen);
    CHECK(s.says("\"retreat_carried\":[\"x5\"]"));
}

TEST(settings_without_a_chain_meaning_are_named) {
    const Skirt base(skirt_doc({}));
    const Skirt s(skirt_doc({{"\"surface_friction\": 0.2", "\"surface_friction\": 0.6, \"bend_compliance\": 0.05"},
                             {"\"xpbd_iterations\": 4", "\"xpbd_iterations\": 8"}}));
    for (size_t i = 0; i < s.chains.size(); ++i) CHECK(s.chains[i].damping_rate == base.chains[i].damping_rate && s.radius[i] == base.radius[i]);
    CHECK(s.says("\"retreat_carried\":[],\"retreat_ignored\":[\"surface_friction\",\"bend_compliance\",\"xpbd_iterations\"]"));
}

TFW_MAIN()
