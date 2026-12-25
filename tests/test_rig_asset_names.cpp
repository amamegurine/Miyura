// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura_rig/miyura_rig.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

MiyuraRigError new_err() {
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    return e;
}

// ------------------------------------------------------------ Unreal's two renaming rules, as observed
std::string drop_namespace(const std::string& s) {
    const size_t c = s.rfind(':');
    return c == std::string::npos ? s : s.substr(c + 1u);
}
std::string replace_any(std::string s, const char* set, char with) {
    for (char& c : s)
        if (c != '\0' && std::strchr(set, c)) c = with;
    return s;
}
// the older FBX importer: a few punctuation marks, blanks cut at the ends, the others '-'
std::string legacy_name(const std::string& in) {
    std::string s = replace_any(drop_namespace(in), ".,/`%", '_');
    const size_t a = s.find_first_not_of(" \t\r\n"), b = s.find_last_not_of(" \t\r\n");
    s = a == std::string::npos ? std::string() : s.substr(a, b - a + 1u);
    return replace_any(s, " ", '-');
}
// Interchange: blanks '-' (ends included), then '+' and whatever an object name may not hold '_'
std::string interchange_name(const std::string& in) {
    return replace_any(replace_any(drop_namespace(in), " ", '-'), "+\"',/.:|&!~\n\r\t@#(){}[]=;^%$`", '_');
}

// ------------------------------------------------------------ rigs
// PMX-like spellings: a leading blank, ".L", '+', Japanese with '.' and '!', a trailing blank.
std::string authored(const std::string& n, size_t i) {
    switch (i % 5u) {
        case 0: return " " + n;
        case 1: return n + ".L";
        case 2: return n + "+";
        case 3: return "足." + n + "!";
        default: return n + " ";
    }
}

hs::Human pmx_like() {
    hs::HumanOptions o;
    o.long_hair = true;
    hs::Human hu = hs::make_human(o);
    for (size_t i = 0; i < hu.rig.names.size(); ++i) hu.rig.names[i] = authored(hu.rig.names[i], i);
    return hu;
}

hs::Rig renamed(const hs::Rig& r, std::string (*rule)(const std::string&)) {
    hs::Rig u = r;
    for (std::string& n : u.names) n = rule(n);
    return u;
}

MiyuraRigContext* host_context(hs::Rig& rig) {
    MiyuraRigContext* c = nullptr;
    CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
    const MiyuraRigHostConvention hc = hs::host_convention();
    MiyuraRigError e = new_err();
    CHECK_EQ(miyura_rig_set_host_convention(c, &hc, &e), MIYURA_RIG_OK);
    const MiyuraRigSkeletonDesc sd = rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(c, &sd, &e), MIYURA_RIG_OK);
    return c;
}

std::string export_text(MiyuraRigContext* ctx, uint32_t flags) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e = new_err();
    size_t n = 0;
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, nullptr, 0, &n, &e), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<char> b(n + 1u, '\0');
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, b.data(), b.size(), &n, &e), MIYURA_RIG_OK);
    return std::string(b.data(), n);
}

uint32_t by_key(MiyuraRigContext* c) {
    MiyuraRigAssetInfo i{};
    i.struct_size = sizeof i;
    CHECK_EQ(miyura_rig_get_asset_info(c, &i), MIYURA_RIG_OK);
    return i.reserved[2];
}

// 40 frames of a swaying pose; bones are fed in the rig's order, so renaming changes nothing else.
std::vector<float> run(MiyuraRigContext* c, const hs::Rig& rig) {
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK_EQ(miyura_rig_session_create_from_build(c, nullptr, nullptr, &s, &e), MIYURA_RIG_OK);
    if (!s) return {};
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u), all;
    for (int f = 0; f < 40; ++f) {
        std::vector<float> in = rig.pose();
        const float dx = 0.25f * std::sin(0.3f * static_cast<float>(f));
        for (size_t b = 0; b < rig.names.size(); ++b) in[b * 16 + 3] += dx;
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        so.dt_seconds = 1.0f / 30.0f;
        CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &e), MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
    }
    miyura_rig_session_destroy(s);
    return all;
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && !a.empty() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// Loads `text` on `host`: refused with `code`, nothing committed.
void refused(hs::Rig host, const std::string& text, uint32_t code) {
    MiyuraRigContext* c = host_context(host);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, code);
    MiyuraRigAssetInfo i{};
    i.struct_size = sizeof i;
    CHECK_EQ(miyura_rig_get_asset_info(c, &i), MIYURA_RIG_OK);
    CHECK_EQ(i.reserved[0], 0u);
    miyura_rig_destroy(c);
}

}  // namespace

TEST(asset_binds_to_the_names_unreal_gives_bit_identically) {
    hs::Harness h;
    CHECK(h.build(pmx_like()));
    const std::vector<float> ref = run(h.ctx, h.human.rig);
    const std::string full = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL), compact = export_text(h.ctx, 0u);
    for (const std::string* text : {&full, &compact}) {
        const uint32_t flags = text == &full ? MIYURA_RIG_ASSET_EXPORT_FULL : 0u;
        std::string (*rules[3])(const std::string&) = {nullptr, legacy_name, interchange_name};
        for (auto rule : rules) {
            hs::Rig host = rule ? renamed(h.human.rig, rule) : h.human.rig;
            MiyuraRigContext* c = host_context(host);
            MiyuraRigError e = new_err();
            const MiyuraRigStatus st = miyura_rig_load_asset_ex(c, text->data(), text->size(), nullptr, &e);
            if (st != MIYURA_RIG_OK) std::printf("  load: code %u at %s, bone %d\n", e.code, e.path, e.bone_index);
            CHECK_EQ(st, MIYURA_RIG_OK);
            if (st == MIYURA_RIG_OK) {
                CHECK(rule ? by_key(c) > 0u : by_key(c) == 0u);
                CHECK(same_bits(run(c, h.human.rig), ref));
                CHECK(export_text(c, flags) == *text);  // the asset's names, not the host's
                if (flags == 0u) CHECK(export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL) == full);
            }
            miyura_rig_destroy(c);
        }
    }
}

TEST(asset_names_with_one_key_are_not_guessed) {
    hs::Human hu = hs::make_human();
    const int a = hu.ribbons[0][0], b = hu.ribbons[1][0];
    hu.rig.names[static_cast<size_t>(a)] = "tie.a";
    hu.rig.names[static_cast<size_t>(b)] = "tie_a";
    hs::Harness h;
    CHECK(h.build(hu));
    for (uint32_t flags : {0u, MIYURA_RIG_ASSET_EXPORT_FULL}) {
        const std::string text = export_text(h.ctx, flags);
        // both under their own names: exact, no key needed
        hs::Rig host = h.human.rig;
        MiyuraRigContext* c = host_context(host);
        MiyuraRigError e = new_err();
        CHECK_EQ(miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e), MIYURA_RIG_OK);
        CHECK_EQ(by_key(c), 0u);
        miyura_rig_destroy(c);
        // the import made "tie_a" of one and numbered the other: the asset's two names share a key
        hs::Rig u = h.human.rig;
        u.names[static_cast<size_t>(a)] = "tie_a";
        u.names[static_cast<size_t>(b)] = "tie_a_1";
        refused(u, text, MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS);
    }
}

TEST(asset_exact_name_wins_and_two_host_bones_of_one_key_are_refused) {
    hs::Human hu = hs::make_human();
    const size_t a = static_cast<size_t>(hu.ribbons[0][0]);
    hu.rig.names[a] = "tie.a";
    hs::Harness h;
    CHECK(h.build(hu));
    const std::vector<float> ref = run(h.ctx, h.human.rig);
    const float head[3] = {0.0f, 1.76f, 0.0f}, tail[3] = {0.0f, 1.80f, 0.0f};
    for (uint32_t flags : {0u, MIYURA_RIG_ASSET_EXPORT_FULL}) {
        const std::string text = export_text(h.ctx, flags);
        // the host has "tie.a" and also an unrelated "tie_a": the exact name is taken
        hs::Rig host = h.human.rig;
        host.add("tie_a", h.human.head_bone, head, tail);
        MiyuraRigContext* c = host_context(host);
        MiyuraRigError e = new_err();
        CHECK_EQ(miyura_rig_load_asset_ex(c, text.data(), text.size(), nullptr, &e), MIYURA_RIG_OK);
        CHECK_EQ(by_key(c), 0u);
        miyura_rig_destroy(c);
        // the host lacks "tie.a" and has two bones of its key
        host.names[a] = "tie-a";
        refused(host, text, MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS);
    }
}

TEST(asset_bound_by_key_still_checks_parents) {
    hs::Harness h;
    CHECK(h.build(pmx_like()));
    for (uint32_t flags : {0u, MIYURA_RIG_ASSET_EXPORT_FULL}) {
        const std::string text = export_text(h.ctx, flags);
        hs::Rig host = renamed(h.human.rig, legacy_name);
        host.parent[static_cast<size_t>(h.human.twintails[0][1])] = h.human.head_bone;
        refused(host, text, MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH);
    }
}

TFW_MAIN()
