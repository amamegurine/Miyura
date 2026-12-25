// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "text/json.h"
#include "tfw.h"

namespace {

struct Sess {
    MiyuraRigSession* s = nullptr;
    ~Sess() {
        if (s) miyura_rig_session_destroy(s);
    }
};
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
MiyuraRigStatus rebuild(hs::Harness& h) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
std::vector<uint32_t> model_ext(hs::Harness& h) {
    size_t n = 0;
    std::vector<uint32_t> v(8);
    CHECK_EQ(miyura_rig_get_model_extensions(h.ctx, v.data(), v.size(), &n), MIYURA_RIG_OK);
    v.resize(n);
    return v;
}
bool has(const std::vector<uint32_t>& v, uint32_t id) {
    for (uint32_t x : v)
        if (x == id) return true;
    return false;
}
std::string with_ext(const std::string& doc, const std::string& preset, const std::string& ext) {
    const std::string tag = std::string("\"name\": \"") + preset + "\",";
    std::string s = doc;
    const size_t at = s.find(tag);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) s.insert(at + tag.size(), "\"extensions\": " + ext + ",");
    return s;
}
std::string preset_name(hs::Harness& h, int32_t index) {
    char buf[256] = {};
    size_t need = 0;
    CHECK_EQ(miyura_rig_get_preset_name(h.ctx, static_cast<uint32_t>(index), buf, sizeof buf, &need), MIYURA_RIG_OK);
    return buf;
}
uint32_t category_of(hs::Harness& h, int32_t preset) {
    uint32_t c = 99;
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, static_cast<uint32_t>(preset), &c), MIYURA_RIG_OK);
    return c;
}
uint32_t out_rows(MiyuraRigSession* s) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    return si.output_bone_count;
}
MiyuraRigStatus step(hs::Harness& h, MiyuraRigSession* s, const std::vector<float>& in, uint64_t f, uint32_t flags) {
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = flags;
    so.frame_index = f;
    so.dt_seconds = 1.0f / 30.0f;
    std::vector<float> q(static_cast<size_t>(out_rows(s)) * 4u);
    return miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &h.err);
}
std::vector<float> shifted(const hs::Human& hu, float dx) {
    std::vector<float> p = hu.rig.pose();
    for (size_t b = 0; b < hu.rig.names.size(); ++b) p[b * 16 + 3] += dx;
    return p;
}
// The same, turned by `a` radians about the vertical axis through the hips first.
std::vector<float> turned(const hs::Human& hu, float dx, float a) {
    std::vector<float> m = hu.rig.pose();
    const float c = std::cos(a), s = std::sin(a);
    for (size_t b = 0; b < m.size() / 16u; ++b)
        for (int k = 0; k < 4; ++k) {
            const float x = m[b * 16 + static_cast<size_t>(k)], z = m[b * 16 + 8 + static_cast<size_t>(k)];
            m[b * 16 + static_cast<size_t>(k)] = c * x + s * z + (k == 3 ? dx : 0.0f);
            m[b * 16 + 8 + static_cast<size_t>(k)] = -s * x + c * z;
        }
    return m;
}
// No sheet skirt; a narrow flared skirt ring of 8 columns that retreats to chains, and a long back hair down to the
// hips that hangs against its back columns (the twintails stay far from it).
hs::Human flared_skirt_human() {
    hs::HumanOptions o;
    o.skirt = false;
    o.long_hair = true;
    hs::Human hu = hs::make_human(o);
    for (int c = 0; c < 8; ++c) {
        const float ang = 0.785398f * static_cast<float>(c);
        const float root[3] = {0.12f * std::cos(ang), 0.92f, 0.12f * std::sin(ang)};  // the back column meets the hair
        const float len = std::sqrt(1.0f + 1.44f);
        const float dir[3] = {1.2f * std::cos(ang) / len, -1.0f / len, 1.2f * std::sin(ang) / len};
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c), hu.hips, root, dir, 0.09f, 5);
    }
    return hu;
}

// The build report parsed (all sections unless given).
miyura_rig::json::Value report(hs::Harness& h, uint32_t sections = 0u) {
    size_t n = 0;
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, sections, nullptr, 0, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> buf(n + 1u, 'x');
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, sections, buf.data(), n, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(buf[0], 'x');
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, sections, buf.data(), buf.size(), &n), MIYURA_RIG_OK);
    CHECK_EQ(buf[n], '\0');
    miyura_rig::json::Value v;
    miyura_rig::Error e;
    CHECK(miyura_rig::json::parse(buf.data(), n, v, e));
    return v;
}
const miyura_rig::json::Value& at(const miyura_rig::json::Value& v, const char* k) {
    static const miyura_rig::json::Value none;
    const miyura_rig::json::Value* p = v.find(k);
    CHECK(p != nullptr);
    return p ? *p : none;
}
int64_t num(const miyura_rig::json::Value& v, const char* k) {
    int64_t x = -999;
    CHECK(at(v, k).as_int64(x));
    return x;
}

}  // namespace

TEST(r44_x5_rule_thresholds_and_fade) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    CHECK(has(model_ext(h), 5u));
    // every built chain carries the rule's record
    int32_t c0 = -1;
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index < 0) continue;
        CHECK(bi.extension_mask & (1u << 4));
        if (c0 < 0) c0 = static_cast<int32_t>(c);
    }
    CHECK(c0 >= 0);
    Sess s;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, shifted(h.human, 0.0f), 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE), MIYURA_RIG_OK);
    // a walk-sized move (0.1 m in a frame) stays below 10 m/s x T x height / 1.6 m (about 0.33 m at 30 fps)
    CHECK_EQ(step(h, s.s, shifted(h.human, 0.1f), 1u, 0u), MIYURA_RIG_OK);
    MiyuraRigX5Stats x{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, -1, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.jump_count, 0u);
    // so do a fast kick or fall (0.3 m, 9 m/s) and a quick turn (40 degrees, 21 rad/s)
    CHECK_EQ(step(h, s.s, shifted(h.human, -0.2f), 2u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, turned(h.human, -0.2f, 0.7f), 3u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, turned(h.human, 0.1f, 0.0f), 4u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, -1, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.jump_count, 0u);
    // a 1 m teleport fires policy 3 with round(0.25 s x 30) = 8 fade frames, 7 left after the jump frame
    CHECK_EQ(step(h, s.s, shifted(h.human, 1.1f), 5u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, c0, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.fired_policy, 3u);
    CHECK_EQ(x.fade_remaining, 7u);
    CHECK_EQ(x.jump_count, 1u);
    // and a 60 degree turn on the spot fires again
    CHECK_EQ(step(h, s.s, turned(h.human, 1.1f, 1.05f), 6u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, c0, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.jump_count, 2u);
    // the frame interval scales the fade: at 60 fps, 15 frames (14 left)
    CHECK_EQ(miyura_rig_set_nominal_frame_dt(h.ctx, 1.0f / 60.0f, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    Sess t;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &t.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(step(h, t.s, shifted(h.human, 0.0f), 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE), MIYURA_RIG_OK);
    CHECK_EQ(step(h, t.s, shifted(h.human, 1.1f), 1u, 0u), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(t.s, 5u, c0, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.fired_policy, 3u);
    CHECK_EQ(x.fade_remaining, 14u);
}

TEST(r44_x5_preset_wins) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    int32_t c0 = -1, other = -1;
    std::string name;
    for (uint32_t c = 0; c < chain_count(h) && (c0 < 0 || other < 0); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index < 0) continue;
        if (c0 < 0) {
            c0 = static_cast<int32_t>(c);
            name = preset_name(h, bi.effective_preset);
        } else if (preset_name(h, bi.effective_preset) != name) {
            other = static_cast<int32_t>(c);
        }
    }
    CHECK(c0 >= 0 && other >= 0);
    CHECK_EQ(miyura_rig_load_presets(h.ctx, with_ext(h.presets_json, name, R"({"x5": {"jump_policy": 1, "jump_translation_threshold": 0.4}})").c_str(),
                                     with_ext(h.presets_json, name, R"({"x5": {"jump_policy": 1, "jump_translation_threshold": 0.4}})").size(), &h.err),
             MIYURA_RIG_OK);
    Sess s;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, shifted(h.human, 0.0f), 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, shifted(h.human, 1.1f), 1u, 0u), MIYURA_RIG_OK);
    MiyuraRigX5Stats x{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, c0, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.fired_policy, 1u);  // the preset's policy
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, other, &x, sizeof x), MIYURA_RIG_OK);
    CHECK_EQ(x.fired_policy, 3u);  // the rule's
}

TEST(r44_x9_x12_rule_only_with_on) {
    hs::Harness h;
    CHECK(h.build(flared_skirt_human()));
    // default OFF and INHERIT: no rule
    CHECK(!has(model_ext(h), 9u));
    CHECK(!has(model_ext(h), 12u));
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 12u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(has(model_ext(h), 9u));
    CHECK(has(model_ext(h), 12u));
    uint32_t skirt = 0, hair = 0;
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index < 0) continue;
        const uint32_t cat = category_of(h, bi.requested_preset);
        const bool x12 = (bi.extension_mask & (1u << 11)) != 0u;
        CHECK_EQ(x12, cat == MIYURA_RIG_CATEGORY_SKIRT || cat == MIYURA_RIG_CATEGORY_CAPE);
        if (cat == MIYURA_RIG_CATEGORY_SKIRT) {
            ++skirt;
            CHECK(bi.extension_mask & (1u << 8));  // in a group the hair or ribbons may hit
        }
        if (cat == MIYURA_RIG_CATEGORY_HAIR) ++hair;
    }
    CHECK_EQ(skirt, 8u);
    CHECK(hair > 0u);
    Sess s;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, shifted(h.human, 0.0f), 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE), MIYURA_RIG_OK);
    for (uint64_t f = 1; f < 20u; ++f) CHECK_EQ(step(h, s.s, shifted(h.human, 0.02f * static_cast<float>(f)), f, 0u), MIYURA_RIG_OK);
    MiyuraRigX9Stats x9{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 9u, -1, &x9, sizeof x9), MIYURA_RIG_OK);
    CHECK(x9.candidate_pairs > 0u);
    MiyuraRigX12Stats x12{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 12u, -1, &x12, sizeof x12), MIYURA_RIG_OK);
}

TEST(r44_report_sections_and_checks) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    size_t n = 0;
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, 1u << 6, nullptr, 0, &n), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_get_build_report(h.ctx, 0u, nullptr, 0, nullptr), MIYURA_RIG_ERR_NULL_POINTER);
    miyura_rig::json::Value v = report(h);
    CHECK(at(v, "format").s == "miyura.report/1");
    for (const char* k : {"preflight", "fit", "sources", "selection", "warnings", "extensions"}) CHECK(v.find(k) != nullptr);
    CHECK_EQ(static_cast<uint32_t>(at(at(v, "selection"), "chains").arr.size()), chain_count(h));
    CHECK(at(at(v, "preflight"), "built").b);
    // one section only
    v = report(h, MIYURA_RIG_REPORT_FIT);
    CHECK(v.find("fit") != nullptr && v.find("preflight") == nullptr && v.find("extensions") == nullptr);
    // before a build: PREFLIGHT only
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    v = report(h);
    CHECK(!at(at(v, "preflight"), "built").b);
    CHECK(v.find("extensions") == nullptr);
    // an X2 declaration on two sheet columns does not apply: reported, not an error
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    int32_t s0 = -1, s1 = -1;
    for (uint32_t c = 0; c < chain_count(h); ++c)
        if (build_info(h, c).sheet_index >= 0) (s0 < 0 ? s0 : s1) = static_cast<int32_t>(c);
    CHECK(s0 >= 0 && s1 >= 0);
    MiyuraRigX2Link l{};
    l.chain_a = static_cast<uint32_t>(s0);
    l.chain_b = static_cast<uint32_t>(s1);
    l.first_depth = 1;
    l.pair_count = 2;
    l.stiffness = 1.0f;
    l.max_stretch_ratio = 1.1f;
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, &l, 1u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    v = report(h, MIYURA_RIG_REPORT_WARNINGS);
    bool dropped = false;
    for (const miyura_rig::json::Value& w : at(v, "warnings").arr)
        if (at(w, "kind").s == "x2_declarations_not_applied") dropped = num(w, "count") == 1;
    CHECK(dropped);
}

TEST(r44_report_x5_values) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const miyura_rig::json::Value v = report(h);
    const double H = at(at(v, "preflight"), "body_height_m").f;
    CHECK(H > 1.0);
    const miyura_rig::json::Value& x5 = at(at(v, "extensions"), "x5_chains");
    uint32_t core = 0;
    for (uint32_t c = 0; c < chain_count(h); ++c) core += build_info(h, c).core_chain_index >= 0 ? 1u : 0u;
    CHECK_EQ(static_cast<uint32_t>(x5.arr.size()), core);
    for (const miyura_rig::json::Value& r : x5.arr) {
        CHECK(at(r, "source").s == "rule");
        CHECK_EQ(num(r, "policy"), 3);
        CHECK_EQ(num(r, "fade_frames"), 8);
        CHECK_EQ(num(r, "reference_bone"), -1);
        CHECK(std::fabs(at(r, "thr_t").f - 10.0 * (H / 1.6) / 30.0) < 1e-4);
        CHECK(std::fabs(at(r, "thr_r").f - 8.0 * 3.14159265 / 30.0) < 1e-5);
    }
    // X2 enabled by default, no link (the skirt is a sheet)
    CHECK(at(at(v, "extensions"), "x2_links").arr.empty());
}

TEST(r44_report_x9_x12_x2_rule) {
    hs::Harness h;
    CHECK(h.build(flared_skirt_human()));
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 12u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const miyura_rig::json::Value v = report(h);
    const miyura_rig::json::Value& ex = at(v, "extensions");
    // categories by discovery index
    std::vector<uint32_t> cat(chain_count(h), 99u);
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.requested_preset >= 0) cat[c] = category_of(h, bi.requested_preset);
    }
    const int32_t back = static_cast<int32_t>(h.human.long_hair.empty() ? -1 : h.human.long_hair[0]);
    uint32_t skirt_bits = 0, skirt = 0, hair_hits = 0;
    for (const miyura_rig::json::Value& r : at(ex, "x9_chains").arr) {
        const uint32_t c = static_cast<uint32_t>(num(r, "chain"));
        CHECK(at(r, "source").s == "rule");
        if (cat[c] == MIYURA_RIG_CATEGORY_SKIRT) {
            ++skirt;
            skirt_bits |= static_cast<uint32_t>(num(r, "group_mask"));
            CHECK(at(r, "shell").b);     // closed ring of 8 columns
            CHECK(at(r, "segments").b);  // skirt with skirt
        }
    }
    CHECK_EQ(skirt, 8u);
    CHECK(skirt_bits != 0u && (skirt_bits & (skirt_bits - 1u)) == 0u);  // one group bit
    for (const miyura_rig::json::Value& r : at(ex, "x9_chains").arr) {
        const uint32_t c = static_cast<uint32_t>(num(r, "chain"));
        if (cat[c] != MIYURA_RIG_CATEGORY_HAIR) continue;
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        const bool hits = (static_cast<uint32_t>(num(r, "collide_mask")) & skirt_bits) != 0u;
        // the back hair hangs against the skirt and keeps it; the twintails are gated off (3 cm clearance)
        CHECK_EQ(hits, static_cast<int32_t>(ci.root_bone) == back);
        hair_hits += hits ? 1u : 0u;
        CHECK(!at(r, "segments").b);
    }
    CHECK_EQ(hair_hits, 1u);
    CHECK(num(ex, "x9_pairs_estimate") >= 8);
    CHECK(at(ex, "x9_degraded").arr.empty());
    // X12: the skirt columns, 0.5 x 9 cm, the last node's radius, static and ground
    uint32_t px = 0;
    for (const miyura_rig::json::Value& r : at(ex, "x12_proxies").arr) {
        CHECK_EQ(cat[static_cast<size_t>(num(r, "chain"))], MIYURA_RIG_CATEGORY_SKIRT);
        CHECK(std::fabs(at(r, "ext_length").f - 0.045) < 1e-6);
        CHECK(at(r, "radius").f > 0.0f);
        CHECK_EQ(num(r, "flags"), 3);
        CHECK_EQ(num(r, "mode"), 2);
        ++px;
    }
    CHECK_EQ(px, 8u);
    // X2: the rule's links with their rest distances
    uint32_t links = 0;
    for (const miyura_rig::json::Value& r : at(ex, "x2_links").arr) {
        CHECK(at(r, "source").s == "auto");
        CHECK_EQ(static_cast<int64_t>(at(r, "rest").arr.size()), num(r, "pair_count"));
        ++links;
    }
    CHECK_EQ(links, 8u);  // evenly spaced closed ring: no slit
    // the enabled list carries the rule versions and modes
    uint32_t seen = 0;
    for (const miyura_rig::json::Value& e : at(ex, "enabled").arr) {
        CHECK_EQ(num(e, "rule_version"), num(e, "id") == 2 ? 2 : 1);
        const int64_t id = num(e, "id");
        CHECK(at(e, "mode").s == ((id == 9 || id == 12) ? "on" : "inherit"));
        ++seen;
    }
    CHECK_EQ(seen, 4u);
}

// Straps or ties that hang among the skirt roots ask for the skirt preset but have fewer bones, so
// their candidate group leaves them out (row mismatch). They are added first (lower chain indices). The ring's columns
// are still linked and keep one closed-shell X9 group; the straps get no link and a group bit of their own.
TEST(r44_rule_skips_row_mismatch_members) {
    hs::HumanOptions o;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    for (int s = 0; s < 2; ++s) {
        const float root[3] = {0.06f * (s ? 1.0f : -1.0f), 0.92f, 0.16f};
        const float dir[3] = {0.0f, -1.0f, 0.15f};
        hs::add_chain(hu.rig, "skirt_s" + std::to_string(s), hu.hips, root, dir, 0.09f, 3);
    }
    for (int c = 0; c < 8; ++c) {
        const float ang = 0.785398f * static_cast<float>(c);
        const float root[3] = {0.12f * std::cos(ang), 0.92f, 0.12f * std::sin(ang)};
        const float len = std::sqrt(1.0f + 1.44f);
        const float dir[3] = {1.2f * std::cos(ang) / len, -1.0f / len, 1.2f * std::sin(ang) / len};
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c), hu.hips, root, dir, 0.09f, 5);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    std::vector<int> role(chain_count(h), -1);  // 0 strap, 1 column
    int32_t gid = -2;
    uint32_t straps = 0, cols = 0;
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.requested_preset < 0 || category_of(h, bi.requested_preset) != MIYURA_RIG_CATEGORY_SKIRT) continue;
        if (bi.retreat_reason == MIYURA_RIG_RETREAT_ROW_MISMATCH) {
            role[c] = 0;
            ++straps;
            CHECK_EQ(bi.group_column, -1);
            CHECK(!(bi.extension_mask & (1u << 1)));  // no X2 link
        } else {
            role[c] = 1;
            ++cols;
            CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_FLARE);
            CHECK(bi.extension_mask & (1u << 1));
        }
        if (gid == -2) gid = bi.group_id;
        CHECK_EQ(bi.group_id, gid);  // one candidate group for all ten
    }
    CHECK_EQ(straps, 2u);
    CHECK_EQ(cols, 8u);
    const miyura_rig::json::Value v = report(h);
    const miyura_rig::json::Value& ex = at(v, "extensions");
    uint32_t links = 0;
    for (const miyura_rig::json::Value& r : at(ex, "x2_links").arr) {
        CHECK_EQ(role[static_cast<size_t>(num(r, "chain_a"))], 1);
        CHECK_EQ(role[static_cast<size_t>(num(r, "chain_b"))], 1);
        ++links;
    }
    CHECK_EQ(links, 8u);
    uint32_t col_bits = 0, strap_bits = 0;
    for (const miyura_rig::json::Value& r : at(ex, "x9_chains").arr) {
        const int k = role[static_cast<size_t>(num(r, "chain"))];
        if (k == 1) {
            col_bits |= static_cast<uint32_t>(num(r, "group_mask"));
            CHECK(at(r, "shell").b);
        } else if (k == 0) {
            strap_bits |= static_cast<uint32_t>(num(r, "group_mask"));
            CHECK(!at(r, "shell").b);
        }
    }
    CHECK(col_bits != 0u && (col_bits & (col_bits - 1u)) == 0u);
    CHECK(strap_bits != 0u && (strap_bits & col_bits) == 0u);
}

TFW_MAIN()
