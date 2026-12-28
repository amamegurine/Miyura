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

std::string export_text(MiyuraRigContext* ctx, uint32_t flags, MiyuraRigStatus* st_out = nullptr) {
    MiyuraRigAssetExportOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e = new_err();
    size_t n = 0;
    MiyuraRigStatus st = miyura_rig_export_asset(ctx, &o, nullptr, 0, &n, &e);
    if (st_out) *st_out = st;
    if (st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL) return std::string();
    std::vector<char> b(n + 1u, 'x');
    CHECK_EQ(miyura_rig_export_asset(ctx, &o, b.data(), n, &n, &e), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    st = miyura_rig_export_asset(ctx, &o, b.data(), b.size(), &n, &e);
    if (st_out) *st_out = st;
    CHECK_EQ(st, MIYURA_RIG_OK);
    CHECK_EQ(b[n], '\0');
    return std::string(b.data(), n);
}

// A context with the host convention and skeleton only (no rules, no presets, no skin).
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

MiyuraRigStatus load(MiyuraRigContext* c, const std::string& t, MiyuraRigError* e,
                     const MiyuraRigAssetImportOptions* o = nullptr) {
    return miyura_rig_load_asset_ex(c, t.data(), t.size(), o, e);
}

MiyuraRigAssetInfo info(MiyuraRigContext* c) {
    MiyuraRigAssetInfo i{};
    i.struct_size = sizeof i;
    CHECK_EQ(miyura_rig_get_asset_info(c, &i), MIYURA_RIG_OK);
    return i;
}

// 40 frames of a swaying, rising pose; outputs (rotations and positions) of every frame concatenated.
// map: the context's bone order as rig bone indices (a skeleton the asset brought), nullptr = the rig itself.
std::vector<float> run(MiyuraRigContext* c, const hs::Rig& rig, bool from_build, const std::vector<int>* map = nullptr) {
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = from_build ? miyura_rig_session_create_from_build(c, nullptr, nullptr, &s, &e)
                                          : miyura_rig_session_create(c, nullptr, &s, &e);
    CHECK_EQ(st, MIYURA_RIG_OK);
    if (st != MIYURA_RIG_OK) return {};
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u), p(static_cast<size_t>(si.output_bone_count) * 3u), all;
    for (int f = 0; f < 40; ++f) {
        std::vector<float> in = rig.pose();
        const float dx = 0.25f * std::sin(0.3f * static_cast<float>(f)), dy = 0.01f * static_cast<float>(f);
        for (size_t b = 0; b < rig.names.size(); ++b) {
            in[b * 16 + 3] += dx;
            in[b * 16 + 7] += dy;
        }
        if (map) {
            std::vector<float> g(map->size() * 16u);
            for (size_t k = 0; k < map->size(); ++k)
                std::memcpy(&g[k * 16u], &in[static_cast<size_t>((*map)[k]) * 16u], 16u * sizeof(float));
            in.swap(g);
        }
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        so.dt_seconds = 1.0f / 30.0f;
        CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), p.data(), &e), MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
        all.insert(all.end(), p.begin(), p.end());
    }
    miyura_rig_session_destroy(s);
    return all;
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && !a.empty() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// Default human: a sheet skirt and chains (X5 rule records). Flared ring: X2 links as well.
hs::Human flared() {
    hs::HumanOptions o;
    o.skirt = false;
    o.long_hair = true;
    hs::Human hu = hs::make_human(o);
    for (int c = 0; c < 8; ++c) {
        const float ang = 0.785398f * static_cast<float>(c);
        const float root[3] = {0.12f * std::cos(ang), 0.92f, 0.12f * std::sin(ang)};
        const float len = std::sqrt(1.0f + 1.44f);
        const float dir[3] = {1.2f * std::cos(ang) / len, -1.0f / len, 1.2f * std::sin(ang) / len};
        hs::add_chain(hu.rig, "skirt_" + std::to_string(c), hu.hips, root, dir, 0.09f, 5);
    }
    return hu;
}

// Columns of one skinned bone and one weightless end bone below a zero-length offset bone: a two-row sheet whose last
// row has no output bone.
hs::Human short_columns() {
    hs::HumanOptions o;
    o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float down[3] = {0.0f, -1.0f, 0.0f};
    for (int c = 0; c < 8; ++c) {
        const float ang = 0.785398f * (static_cast<float>(c) + 0.5f);
        const float root[3] = {0.17f * std::cos(ang), 0.92f, 0.17f * std::sin(ang)}, end[3] = {root[0], 0.72f, root[2]};
        const std::string n = "skirt_" + std::to_string(c);
        const int off = hu.rig.add(n + "_offset", hu.hips, root, end);
        const std::vector<int> b = hs::add_chain(hu.rig, n, off, root, down, 0.2f, 1);
        hs::add_chain(hu.rig, n + "_end", b[0], end, down, 0.05f, 1, true);
    }
    return hu;
}

std::string replace_once(std::string s, const std::string& a, const std::string& b) {
    const size_t at = s.find(a);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) s.replace(at, a.size(), b);
    return s;
}
// The number right after `key` (first occurrence) replaced by `value`.
std::string set_number(std::string s, const std::string& key, const std::string& value) {
    const size_t at = s.find(key);
    CHECK(at != std::string::npos);
    if (at == std::string::npos) return s;
    const size_t b = at + key.size();
    size_t e = b;
    while (e < s.size() && s[e] != ',' && s[e] != '}' && s[e] != ']') ++e;
    s.replace(b, e - b, value);
    return s;
}

}  // namespace

TEST(r51_full_form_round_trip_is_bit_identical) {
    const hs::Human cases[3] = {hs::make_human(), flared(), short_columns()};
    for (const hs::Human& hu : cases) {
        hs::Harness h;
        CHECK(h.build(hu));
        if (&hu == &cases[2]) {
            MiyuraRigModelCounts mc{};
            mc.struct_size = sizeof mc;
            CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
            CHECK_EQ(mc.sheet_count, 1u);
        }
        const std::vector<float> ref_b = run(h.ctx, h.human.rig, true), ref_c = run(h.ctx, h.human.rig, false);
        for (uint32_t enc : {0u, MIYURA_RIG_ASSET_EXPORT_HEX_F32}) {
            const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL | enc);
            CHECK(!t.empty() && t.back() == '\n');
            CHECK(t.find(enc ? "\"float_encoding\":\"hex_f32\"" : "\"float_encoding\":\"decimal_shortest\"") != std::string::npos);
            MiyuraRigContext* c = host_context(h.human.rig);
            MiyuraRigError e = new_err();
            const MiyuraRigStatus st = load(c, t, &e);
            if (st != MIYURA_RIG_OK) std::printf("  load: code %u at %s\n", e.code, e.path);
            CHECK_EQ(st, MIYURA_RIG_OK);
            const MiyuraRigAssetInfo in = info(c);
            CHECK_EQ(in.mode, 1u);
            CHECK_EQ(in.profile_version, 3u);
            CHECK_EQ(in.reserved[0], 3u);
            CHECK_EQ(in.reserved[1], 1u);
            CHECK(in.flags & MIYURA_RIG_ASSET_INFO_BINDING);
            CHECK(in.output_bone_count > 0u && in.collision_bone_count > 0u && in.chain_count > 0u);
            CHECK_EQ(in.rest_warn_count, 0u);
            CHECK(same_bits(run(c, h.human.rig, true), ref_b));   // the asset's extension blocks
            CHECK(same_bits(run(c, h.human.rig, false), ref_c));  // the 2.0 path
            CHECK(export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL | enc) == t);  // asset mode re-export: same text
            miyura_rig_destroy(c);
        }
    }
    // the flared ring carries X2 links and X5 records into metadata.extensions
    hs::Harness h;
    CHECK(h.build(flared()));
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    CHECK(t.find("{\"extension_id\":2,\"version\":2,\"params\":\"") != std::string::npos);
    CHECK(t.find("{\"extension_id\":5,\"version\":2,\"params\":\"") != std::string::npos);
}

TEST(r51_refusals_leave_the_context_unchanged) {
    hs::Harness h;
    CHECK(h.build(flared()));
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    MiyuraRigContext* c = host_context(h.human.rig);
    MiyuraRigError e = new_err();
    CHECK_EQ(load(c, t, &e), MIYURA_RIG_OK);
    const MiyuraRigAssetInfo before = info(c);
    auto refused = [&](const std::string& doc, MiyuraRigStatus want_st, uint32_t want_code, const char* path_prefix) {
        MiyuraRigError x = new_err();
        const MiyuraRigStatus st = load(c, doc, &x);
        CHECK_EQ(st, want_st);
        CHECK_EQ(x.code, want_code);
        if (path_prefix) CHECK(std::strncmp(x.path, path_prefix, std::strlen(path_prefix)) == 0);
        // unchanged: still in asset mode with the same asset, same text out
        const MiyuraRigAssetInfo now = info(c);
        CHECK(std::memcmp(&now, &before, sizeof now) == 0);
        CHECK(export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL) == t);
    };
    // a model value changed: the recomputed digests differ
    refused(set_number(t, "\"stiffness_rate\":", "0.123"), MIYURA_RIG_ERR_INVALID_ARGUMENT,
            MIYURA_RIG_CODE_ASSET_DIGEST_MISMATCH, "/metadata/digests/");
    // unknown keys in the strict parts
    refused(replace_once(t, "\"metadata\":{", "\"metadata\":{\"bogus\":1,"), MIYURA_RIG_ERR_SCHEMA,
            MIYURA_RIG_CODE_UNKNOWN_FIELD, "/metadata/bogus");
    refused(replace_once(t, "\"chains\":[{", "\"chains\":[{\"bogus\":1,"), MIYURA_RIG_ERR_SCHEMA,
            MIYURA_RIG_CODE_UNKNOWN_FIELD, "/model/chains/0/bogus");
    refused(replace_once(t, "\"miyura_rig\":{", "\"miyura_rig\":{\"bogus\":1,"), MIYURA_RIG_ERR_SCHEMA,
            MIYURA_RIG_CODE_UNKNOWN_FIELD, "/editor/miyura_rig/bogus");
    // a bone the host skeleton does not have; a binding of another format; no binding
    refused(replace_once(t, "\"bone_id\":0,\"name\":\"", "\"bone_id\":0,\"name\":\"zz_"), MIYURA_RIG_ERR_INVALID_ARGUMENT,
            MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND, "/bone_table/0/name");
    refused(replace_once(t, "\"format\":2", "\"format\":3"), MIYURA_RIG_ERR_INVALID_ARGUMENT, MIYURA_RIG_CODE_ASSET_NO_BINDING,
            "/editor/miyura_rig/format");
    refused(replace_once(t, "\"miyura_rig\":{", "\"other_tool\":{"), MIYURA_RIG_ERR_INVALID_ARGUMENT,
            MIYURA_RIG_CODE_ASSET_NO_BINDING, "/editor/miyura_rig");
    // encoding, parameter block, versions
    refused(replace_once(t, "\"float_encoding\":\"decimal_shortest\"", "\"float_encoding\":\"hex_f32\""),
            MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_TYPE_MISMATCH, "/model/gravity_mps2/0");
    refused(replace_once(t, "\"params\":\"", "\"params\":\"A"), MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_BAD_PATTERN,
            "/metadata/extensions/0/params");
    refused(replace_once(t, "\"profile_version\":3", "\"profile_version\":2"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION,
            MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION, "/metadata/profile_version");
    refused(replace_once(t, "\"extension_id\":2,\"version\":2", "\"extension_id\":2,\"version\":7"),
            MIYURA_RIG_ERR_UNSUPPORTED_VERSION, MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION, "/metadata/extensions/0/version");
    refused(replace_once(t, "miyura.asset/3", "miyura.asset/1"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION,
            MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema");
    refused(replace_once(t, "miyura.asset/3", "miyura.asset/9"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION,
            MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema");
    refused(replace_once(t, "\"schema\":\"miyura.asset/3\",", ""), MIYURA_RIG_ERR_UNSUPPORTED_VERSION,
            MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION, "/schema");
    refused(replace_once(t, "\"coordinate_system\":{\"handedness\":\"right\"", "\"coordinate_system\":{\"handedness\":\"left\""),
            MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_BAD_ENUM, "/coordinate_system/handedness");
    // free data is read and reported, not kept
    {
        std::string u = replace_once(t, "\"editor\":{", "\"editor\":{\"other_tool\":{\"a\":[1,2]},");
        u.insert(u.size() - 2, ",\"user_data\":{\"note\":\"x\"}");
        MiyuraRigContext* c2 = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c2, u, &x), MIYURA_RIG_OK);
        CHECK(info(c2).flags & MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA);
        CHECK(export_text(c2, MIYURA_RIG_ASSET_EXPORT_FULL) == t);
        miyura_rig_destroy(c2);
    }
    // export flags
    MiyuraRigStatus st = MIYURA_RIG_OK;
    export_text(c, MIYURA_RIG_ASSET_EXPORT_NO_SOURCES, &st);
    CHECK_EQ(st, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    export_text(c, 8u | MIYURA_RIG_ASSET_EXPORT_FULL, &st);
    CHECK_EQ(st, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    export_text(c, 0u, &st);  // a full asset's model has no rebuild recipe
    CHECK_EQ(st, MIYURA_RIG_ERR_WRONG_STATE);
    // the full form carries its edit state (the compact recipe); NO_SOURCES leaves it out, the rest is the same text
    const std::string bare = export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL | MIYURA_RIG_ASSET_EXPORT_NO_SOURCES);
    CHECK(t.find(",\"recipe\":{\"format\":2,\"form\":\"compact\"") != std::string::npos);
    CHECK(bare.find("\"recipe\"") == std::string::npos);
    CHECK(info(c).flags & MIYURA_RIG_ASSET_INFO_EDIT_STATE);
    {
        const size_t a = t.find(",\"recipe\":");
        CHECK(a != std::string::npos && t.compare(0, a, bare, 0, a) == 0 && bare.compare(a, std::string::npos, "}}}\n") == 0);
        MiyuraRigContext* c2 = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c2, bare, &x), MIYURA_RIG_OK);  // a full asset without edit state still runs
        CHECK(!(info(c2).flags & MIYURA_RIG_ASSET_INFO_EDIT_STATE));
        CHECK(export_text(c2, MIYURA_RIG_ASSET_EXPORT_FULL) == bare);
        // a recipe that is not a compact recipe is refused at the recipe
        const std::string bad = replace_once(t, "\"recipe\":{\"format\":2,\"form\":\"compact\"", "\"recipe\":{\"format\":2,\"form\":\"full\"");
        CHECK(load(c2, bad, &x) != MIYURA_RIG_OK);
        CHECK(std::strstr(x.path, "/editor/miyura_rig/recipe") != nullptr);
        miyura_rig_destroy(c2);
    }
    miyura_rig_destroy(c);
}

TEST(r51_rest_geometry_and_missing_host) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    // no skeleton yet: wrong state
    {
        MiyuraRigContext* c = nullptr;
        CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
        MiyuraRigError e = new_err();
        CHECK_EQ(load(c, t, &e), MIYURA_RIG_ERR_WRONG_STATE);
        miyura_rig_destroy(c);
    }
    // the host skeleton moved by 1 cm: refused at the default 1 mm, accepted (and counted) with ALLOW_REST_MISMATCH
    hs::Rig moved = h.human.rig;
    for (size_t b = 0; b < moved.names.size(); ++b) {
        moved.rest[b * 16 + 3] += 0.01f;
        moved.head[b * 3] += 0.01f;
        moved.tail[b * 3] += 0.01f;
    }
    MiyuraRigContext* c = host_context(moved);
    MiyuraRigError e = new_err();
    CHECK_EQ(load(c, t, &e), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_ASSET_REST_MISMATCH);
    CHECK(e.bone_index >= 0);
    CHECK_EQ(info(c).mode, 0u);
    MiyuraRigAssetImportOptions o;
    CHECK_EQ(miyura_rig_asset_import_options_default(&o), MIYURA_RIG_OK);
    CHECK_EQ(o.rest_warn_m, 1e-5f);
    CHECK_EQ(o.rest_fail_m, 1e-3f);
    o.flags = MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH;
    CHECK_EQ(load(c, t, &e, &o), MIYURA_RIG_OK);
    const MiyuraRigAssetInfo in = info(c);
    CHECK(in.rest_warn_count > 0u);
    CHECK(std::fabs(in.rest_max_dev_m - 0.01f) < 1e-4f);
    o.flags = 2u;
    CHECK_EQ(load(c, t, &e, &o), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_BAD_FLAGS);
    miyura_rig_destroy(c);
    // a bone name twice in the host skeleton (422)
    {
        const size_t a = t.find("\"bone_id\":0,\"name\":\"") + 20u;
        const std::string name = t.substr(a, t.find('"', a) - a);
        hs::Rig dup = h.human.rig;
        for (size_t b = 0; b < dup.names.size(); ++b)
            if (dup.names[b] != name && dup.names[b].find("skirt") != std::string::npos) {
                dup.names[b] = name;
                break;
            }
        MiyuraRigContext* c2 = host_context(dup);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c2, t, &x), MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(x.code, MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS);
        miyura_rig_destroy(c2);
    }
    // an output row with neither parent row nor anchor on a host bone that has a parent (423 at anchor_slot)
    {
        std::string u = t;
        size_t at = 0;
        bool done = false;
        while (!done && (at = u.find("\"parent_row\":-1,\"anchor_slot\":", at)) != std::string::npos) {
            const size_t v = at + 30u;  // after "parent_row":-1,"anchor_slot":
            const size_t end = u.find(',', v);
            if (u.compare(v, end - v, "-1") != 0) {
                u.replace(v, end - v, "-1");
                done = true;
            }
            at = v;
        }
        CHECK(done);
        MiyuraRigContext* c2 = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c2, u, &x), MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(x.code, MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH);
        CHECK(std::strstr(x.path, "/anchor_slot") != nullptr);
        miyura_rig_destroy(c2);
    }
    // an output row whose parent row is not its bone's parent (423)
    {
        size_t at = 0;
        std::string u = t;
        while ((at = u.find("\"parent_row\":", at)) != std::string::npos) {
            at += 13u;
            if (u[at] >= '2' && u[at] <= '9') {
                u.replace(at, 1, "0");
                break;
            }
        }
        MiyuraRigContext* c2 = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c2, u, &x), MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(x.code, MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH);
        CHECK(std::strstr(x.path, "/parent_row") != nullptr);
        miyura_rig_destroy(c2);
    }
}

TEST(r51_asset_mode_ends_with_modelling_and_refuses_updates) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    MiyuraRigContext* c = host_context(h.human.rig);
    MiyuraRigError e = new_err();
    CHECK_EQ(load(c, t, &e), MIYURA_RIG_OK);
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(c, nullptr, nullptr, &s, &e), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(s, c, &e), MIYURA_RIG_ERR_WRONG_STATE);  // no preset source
    // a pipeline session cannot take its parameters from an asset model either
    MiyuraRigSession* ps = nullptr;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &ps, &e), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(ps, c, &e), MIYURA_RIG_ERR_WRONG_STATE);
    miyura_rig_session_destroy(ps);
    // loading presets is a modelling call: asset mode ends, nothing is built
    CHECK_EQ(miyura_rig_load_presets(c, h.presets_json.data(), h.presets_json.size(), &e), MIYURA_RIG_OK);
    CHECK_EQ(info(c).mode, 0u);
    MiyuraRigStatus st = MIYURA_RIG_OK;
    export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL, &st);
    CHECK_EQ(st, MIYURA_RIG_ERR_WRONG_STATE);
    MiyuraRigSession* s2 = nullptr;
    CHECK_EQ(miyura_rig_session_create(c, nullptr, &s2, &e), MIYURA_RIG_ERR_WRONG_STATE);
    // the session made in asset mode keeps running
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
    // a new skeleton forgets the asset
    const MiyuraRigSkeletonDesc sd = h.human.rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(c, &sd, &e), MIYURA_RIG_OK);
    CHECK_EQ(info(c).reserved[0], 0u);
    miyura_rig_destroy(c);
}

TEST(r51_inspect_reports_every_version) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    auto inspect = [](const std::string& doc) {
        size_t n = 0;
        CHECK_EQ(miyura_rig_inspect_asset(doc.data(), doc.size(), nullptr, 0, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
        std::vector<char> b(n + 1u);
        CHECK_EQ(miyura_rig_inspect_asset(doc.data(), doc.size(), b.data(), b.size(), &n), MIYURA_RIG_OK);
        return std::string(b.data(), n);
    };
    const std::string r3 = inspect(t);
    CHECK(r3.find("\"schema_version\":3") != std::string::npos);
    CHECK(r3.find("\"form\":\"full\"") != std::string::npos);
    CHECK(r3.find("\"loadable\":true") != std::string::npos);
    CHECK(r3.find("\"binding\":true") != std::string::npos);
    const std::string r1 = inspect(
        "{\"schema\":\"miyura.asset/1\",\"metadata\":{\"created_abi\":{\"major\":1,\"minor\":3},\"profile_version\":1,"
        "\"extensions\":[{\"extension_id\":4,\"version\":1,\"params\":\"\"}],\"migration_history\":[]}}");
    CHECK(r1.find("\"schema_version\":1") != std::string::npos);
    CHECK(r1.find("\"loadable\":false") != std::string::npos);
    CHECK(r1.find("\"supported\":false") != std::string::npos);
    CHECK(r1.find("0.1.1") != std::string::npos);
    CHECK(r1.find("\"binding\":false") != std::string::npos);
    const std::string r0 = inspect("not json");
    CHECK(r0.find("\"loadable\":false") != std::string::npos);
    CHECK(r0.find("\"schema\":null") != std::string::npos);
}

TEST(r52_numbers_below_the_binary32_range_parse) {
    // a binary64 field (rest_local of a UE skeleton) can hold 3.5e-46: it rounds like any other number; overflow is refused
    auto version = [](const std::string& doc) {
        size_t n = 0;
        miyura_rig_inspect_asset(doc.data(), doc.size(), nullptr, 0, &n);
        std::vector<char> b(n + 1u);
        CHECK_EQ(miyura_rig_inspect_asset(doc.data(), doc.size(), b.data(), b.size(), &n), MIYURA_RIG_OK);
        return std::string(b.data(), n).find("\"schema_version\":1") != std::string::npos;
    };
    CHECK(version("{\"schema\":\"miyura.asset/1\",\"x\":[3.5e-46,-1e-50,1e-400,-2.5E-400,1.4e-45]}"));
    CHECK(!version("{\"schema\":\"miyura.asset/1\",\"x\":1e39}"));
    CHECK(!version("{\"schema\":\"miyura.asset/1\",\"x\":-1e400}"));
    // and a full-form asset whose binary64 rest_local carries such a value still loads
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    const size_t at = t.find("\"rest_local\":[1,0,");
    CHECK(at != std::string::npos);
    if (at == std::string::npos) return;
    t.replace(at + std::strlen("\"rest_local\":[1,"), 1, "3.5e-46");
    MiyuraRigContext* c = host_context(h.human.rig);
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = load(c, t, &e);
    if (st != MIYURA_RIG_OK) std::printf("  load: code %u at %s\n", e.code, e.path);
    CHECK_EQ(st, MIYURA_RIG_OK);
    miyura_rig_destroy(c);
}

TEST(r51_v2_through_load_asset_ex) {
    // v2 keeps its path: presets first, the asset's skeleton, every extension OFF; the info says it depends on the
    // current preset library
    hs::Harness h;
    CHECK(h.load_documents());
    const std::string v2 =
        "{\"schema\": \"miyura.asset/2\", \"name\": \"mini\", \"host_convention\": {\"matrix_order\": \"row_major\", "
        "\"element_type\": \"float32\", \"quat_order\": \"wxyz\", \"bone_axis\": \"+y\", \"output_rotation_ref\": "
        "\"parent_pose\", \"unit_scale\": 1.0}, \"bones\": [{\"name\": \"hips\", \"parent\": null, \"head\": [0, 1.0, 0], "
        "\"tail\": [0, 1.2, 0]}, {\"name\": \"head\", \"parent\": \"hips\", \"head\": [0, 1.2, 0], \"tail\": [0, 1.4, 0]}, "
        "{\"name\": \"lock_0\", \"parent\": \"head\", \"head\": [0.1, 1.4, 0], \"tail\": [0.1, 1.34, 0]}, {\"name\": "
        "\"lock_1\", \"parent\": \"lock_0\", \"head\": [0.1, 1.34, 0], \"tail\": [0.1, 1.28, 0]}, {\"name\": \"lock_2\", "
        "\"parent\": \"lock_1\", \"head\": [0.1, 1.28, 0], \"tail\": [0.1, 1.22, 0]}], \"chains\": [{\"root_bone\": "
        "\"lock_0\", \"preset\": \"long_hair\"}], \"colliders\": [{\"bone\": \"hips\", \"a\": [0, 1.0, 0], \"b\": [0, 1.2, 0], "
        "\"radius\": 0.12, \"zone\": \"torso_leg\"}]}";
    const MiyuraRigHostConvention hc = hs::host_convention();
    MiyuraRigError e = new_err();
    // a host with another buffer layout (float64 matrices) would feed buffers the document's convention misreads: 400
    {
        hs::Harness g;
        CHECK(g.load_documents());
        MiyuraRigHostConvention d64 = hc;
        d64.element_type = MIYURA_RIG_ELEMENT_FLOAT64;
        CHECK_EQ(miyura_rig_set_host_convention(g.ctx, &d64, &e), MIYURA_RIG_OK);
        CHECK_EQ(load(g.ctx, v2, &e), MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, MIYURA_RIG_CODE_BAD_HOST_CONVENTION);
        CHECK(std::strstr(e.path, "host_convention") != nullptr);
        CHECK_EQ(info(g.ctx).reserved[0], 0u);
    }
    CHECK_EQ(miyura_rig_set_host_convention(h.ctx, &hc, &e), MIYURA_RIG_OK);
    const MiyuraRigStatus st = load(h.ctx, v2, &e);
    if (st != MIYURA_RIG_OK) std::printf("  v2: code %u at %s\n", e.code, e.path);
    CHECK_EQ(st, MIYURA_RIG_OK);
    const MiyuraRigAssetInfo in = info(h.ctx);
    CHECK_EQ(in.mode, 0u);
    CHECK_EQ(in.reserved[0], 2u);
    CHECK(in.flags & MIYURA_RIG_ASSET_INFO_DEPENDS_ON_PRESETS);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &e), MIYURA_RIG_OK);
    // and a v2 model exports as v3 full
    const std::string t = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
    CHECK(t.find("\"schema\":\"miyura.asset/3\"") == 1u);
}

// ================================================================ compact form

namespace {

MiyuraRigContext* conv_context() {
    MiyuraRigContext* c = nullptr;
    CHECK_EQ(miyura_rig_create(&c), MIYURA_RIG_OK);
    const MiyuraRigHostConvention hc = hs::host_convention();
    MiyuraRigError e = new_err();
    CHECK_EQ(miyura_rig_set_host_convention(c, &hc, &e), MIYURA_RIG_OK);
    return c;
}

// Edits a compact recipe must carry: a collider override, a chain filter, an X2 declaration, X9 on with an instance
// field, and a modified preset.
void edit(hs::Harness& h) {
    MiyuraRigError e = new_err();
    uint32_t need = 0;
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &need);
    std::vector<MiyuraRigDiagCollider> rows(need);
    miyura_rig_get_diag_colliders(h.ctx, rows.data(), need, &need);
    CHECK(!rows.empty());
    MiyuraRigColliderOverride o{};
    o.struct_size = sizeof o;
    o.bone_a = rows[0].bone_a;
    o.bone_b = rows[0].bone_b;
    o.zone_layer_mask = rows[0].zone_layer_mask;
    o.flags = MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS;
    o.radius = 0.0915f;
    CHECK_EQ(miyura_rig_set_collider_override(h.ctx, &o), MIYURA_RIG_OK);
    MiyuraRigChainFilter f{};
    f.struct_size = sizeof f;
    f.flags = MIYURA_RIG_CHAIN_FILTER_LAYER_MASK;
    f.layer_mask = MIYURA_RIG_ZONE_LAYER_HEAD;
    CHECK_EQ(miyura_rig_set_chain_filter_ex(h.ctx, 0, &f), MIYURA_RIG_OK);
    MiyuraRigX2Link l{};
    l.chain_a = 0;
    l.chain_b = 1;
    l.first_depth = 1;
    l.pair_count = 2;
    l.stiffness = 0.5f;
    l.max_stretch_ratio = 1.2f;
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, &l, 1, &e), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &e), MIYURA_RIG_OK);
    const float rs = 0.75f;
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 9u, "repulsion_stiffness", 19, &rs, 1, &e), MIYURA_RIG_OK);
    // a modified preset: reloaded presets rebuild in place
    std::string p = h.presets_json;
    const size_t at = p.find("\"stiffness_rate\"");
    CHECK(at != std::string::npos);
    const size_t colon = p.find(':', at), end = p.find_first_of(",}", colon);
    p.replace(colon + 1, end - colon - 1, " 7.25");
    CHECK_EQ(miyura_rig_load_presets(h.ctx, p.data(), p.size(), &e), MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &e), MIYURA_RIG_OK);
}

}  // namespace

// The recipe's bones (editor.miyura_rig.bones[].name, in order) as rig bone indices.
std::vector<int> recipe_bones(const std::string& t, const hs::Rig& rig) {
    std::vector<int> out;
    size_t at = t.find("\"bones\":[{\"name\":");
    const size_t end = t.find("\"body_frame\"", at);
    while ((at = t.find("{\"name\":\"", at)) != std::string::npos && at < end) {
        at += 9u;
        const size_t q = t.find('"', at);
        out.push_back(rig.find(t.substr(at, q - at)));
        at = q;
    }
    return out;
}

TEST(r51b_compact_rebuilds_bit_identical) {
    const hs::Human cases[3] = {hs::make_human(), flared(), short_columns()};
    for (int edited = 0; edited < 2; ++edited)
        for (const hs::Human& hu : cases) {
            hs::Harness h;
            CHECK(h.build(hu));
            if (edited) edit(h);
            const std::vector<float> ref_b = run(h.ctx, h.human.rig, true), ref_c = run(h.ctx, h.human.rig, false);
            const std::string full = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL);
            for (uint32_t enc : {0u, MIYURA_RIG_ASSET_EXPORT_HEX_F32}) {
                const std::string t = export_text(h.ctx, enc);
                CHECK(t.find("\"model\"") == std::string::npos);
                CHECK(t.find("\"bone_table\":[]") != std::string::npos);
                CHECK(t.find("\"form\":\"compact\"") != std::string::npos);
                CHECK_EQ(t.find("\"preset\":{") != std::string::npos, edited == 1);  // only the modified one is embedded
                // with the host skeleton, and with the asset's own bones (host convention only)
                for (int own = 0; own < 2; ++own) {
                    MiyuraRigContext* c = own ? conv_context() : host_context(h.human.rig);
                    MiyuraRigError e = new_err();
                    const MiyuraRigStatus st = load(c, t, &e);
                    if (st != MIYURA_RIG_OK) std::printf("  compact load (own %d, edited %d): code %u at %s\n", own, edited, e.code, e.path);
                    CHECK_EQ(st, MIYURA_RIG_OK);
                    const MiyuraRigAssetInfo in = info(c);
                    CHECK_EQ(in.mode, 0u);
                    CHECK_EQ(in.reserved[0], 3u);
                    CHECK_EQ(in.reserved[1], 0u);
                    CHECK(in.flags & MIYURA_RIG_ASSET_INFO_EDIT_STATE);
                    const std::vector<int> rb = recipe_bones(t, h.human.rig);
                    const std::vector<int>* map = own ? &rb : nullptr;
                    CHECK(same_bits(run(c, h.human.rig, true, map), ref_b));
                    CHECK(same_bits(run(c, h.human.rig, false, map), ref_c));
                    CHECK(export_text(c, enc) == t);                              // the recipe again
                    CHECK(export_text(c, MIYURA_RIG_ASSET_EXPORT_FULL) == full);  // and the same full form
                    miyura_rig_destroy(c);
                }
            }
        }
}

TEST(r51b_compact_context_stays_editable) {
    hs::Harness h;
    CHECK(h.build(flared()));
    const std::string t = export_text(h.ctx, 0u);
    MiyuraRigContext* c = conv_context();
    MiyuraRigError e = new_err();
    CHECK_EQ(load(c, t, &e), MIYURA_RIG_OK);
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(c, nullptr, nullptr, &s, &e), MIYURA_RIG_OK);
    // presets reloaded (the library's, unchanged): rebuilt in place, the session takes the update
    CHECK_EQ(miyura_rig_load_presets(c, h.presets_json.data(), h.presets_json.size(), &e), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(s, c, &e), MIYURA_RIG_OK);
    CHECK_EQ(info(c).flags & MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED, 0u);
    miyura_rig_session_destroy(s);
    // an extension switched on: the restored colliders are kept for the rebuild
    CHECK_EQ(miyura_rig_set_extension_mode(c, 12u, MIYURA_RIG_EXT_MODE_ON, &e), MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(c, &bo, &e), MIYURA_RIG_OK);
    uint32_t n1 = 0, n2 = 0;
    miyura_rig_get_diag_colliders(c, nullptr, 0, &n1);
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n2);
    CHECK_EQ(n1, n2);
    miyura_rig_destroy(c);
    // a library preset that differs from the asset's copy is reported
    hs::Harness h2;
    CHECK(h2.build(flared()));
    edit(h2);
    const std::string t2 = export_text(h2.ctx, 0u);
    MiyuraRigContext* c2 = host_context(h2.human.rig);
    CHECK_EQ(miyura_rig_load_presets(c2, h2.presets_json.data(), h2.presets_json.size(), &e), MIYURA_RIG_OK);
    CHECK_EQ(load(c2, t2, &e), MIYURA_RIG_OK);
    CHECK(info(c2).flags & MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED);
    miyura_rig_destroy(c2);
}

TEST(r51b_compact_refusals) {
    hs::Harness h;
    CHECK(h.build(flared()));
    const std::string t = export_text(h.ctx, 0u);
    auto refused = [&](const std::string& doc, MiyuraRigStatus want_st, uint32_t want_code, const char* path_prefix) {
        MiyuraRigContext* c = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        const MiyuraRigStatus st = load(c, doc, &x);
        CHECK_EQ(st, want_st);
        CHECK_EQ(x.code, want_code);
        if (path_prefix && std::strncmp(x.path, path_prefix, std::strlen(path_prefix)) != 0)
            std::printf("  path %s (want %s)\n", x.path, path_prefix);
        if (path_prefix) CHECK(std::strncmp(x.path, path_prefix, std::strlen(path_prefix)) == 0);
        CHECK_EQ(info(c).reserved[0], 0u);  // nothing committed
        miyura_rig_destroy(c);
    };
    // a built-in preset this library ships differently
    refused(replace_once(t, "\"digest\":\"", "\"digest\":\"0"), MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_BAD_PATTERN,
            "/editor/miyura_rig/presets/0/digest");
    {
        const size_t a = t.find("\"presets\":[{\"name\":");
        const size_t d = t.find("\"digest\":\"", a) + 10u;
        std::string u = t;
        u[d] = u[d] == 'a' ? 'b' : 'a';
        refused(u, MIYURA_RIG_ERR_INVALID_ARGUMENT, MIYURA_RIG_CODE_ASSET_DIGEST_MISMATCH, "/editor/miyura_rig/presets/0/digest");
    }
    // the automatic rule versions: newer rules than this library's are refused, the rebuild is not tried
    refused(replace_once(t, "\"rule_version\":3", "\"rule_version\":9"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION,
            MIYURA_RIG_CODE_ASSET_RULE_VERSION, "/editor/miyura_rig/extensions/0/rule_version");
    {
        // older rules (0.1.2 wrote 2 for X2 and 1 for the others): the recipe is rebuilt, and loads when the result is the same
        std::string old = replace_once(t, "\"rule_version\":3", "\"rule_version\":1000");
        for (int k = 0; k < 3; ++k) old = replace_once(old, "\"rule_version\":2", "\"rule_version\":1");
        old = replace_once(old, "\"rule_version\":1000", "\"rule_version\":2");
        MiyuraRigContext* c = host_context(h.human.rig);
        MiyuraRigError x = new_err();
        CHECK_EQ(load(c, old, &x), MIYURA_RIG_OK);
        CHECK(export_text(c, 0u) == t);  // written again it carries this library's versions
        miyura_rig_destroy(c);
        // a rebuild that differs names the rules, not the digest or the extension set
        refused(set_number(old, "\"eff\":", "0.5"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION, MIYURA_RIG_CODE_ASSET_RULE_VERSION,
                "/editor/miyura_rig/extensions/0/rule_version");
        refused(replace_once(old, "{\"id\":5,\"mode\":\"inherit\"", "{\"id\":5,\"mode\":\"off\""),
                MIYURA_RIG_ERR_UNSUPPORTED_VERSION, MIYURA_RIG_CODE_ASSET_RULE_VERSION,
                "/editor/miyura_rig/extensions/0/rule_version");
    }
    // the recipe builds something else: the digests (or the extension set) tell
    refused(set_number(t, "\"eff\":", "0.5"), MIYURA_RIG_ERR_INVALID_ARGUMENT, MIYURA_RIG_CODE_ASSET_DIGEST_MISMATCH,
            "/metadata/digests/");
    refused(replace_once(t, "{\"id\":5,\"mode\":\"inherit\"", "{\"id\":5,\"mode\":\"off\""),
            MIYURA_RIG_ERR_INVALID_ARGUMENT, MIYURA_RIG_CODE_ASSET_DIGEST_MISMATCH, "/metadata/extensions");
    // compact metadata carries no parameter blocks; a node count that does not fit the bones
    refused(replace_once(t, "\"params\":\"\"", "\"params\":\"00000000\""), MIYURA_RIG_ERR_SCHEMA,
            MIYURA_RIG_CODE_BAD_PATTERN, "/metadata/extensions/0/params");
    refused(set_number(t, "\"node_count\":", "99"), MIYURA_RIG_ERR_INVALID_ARGUMENT, 300u /* rig code BAD_NODE_COUNT */,
            "/editor/miyura_rig/chains/0/node_count");
    refused(replace_once(t, "\"form\":\"compact\"", "\"form\":\"full\""), MIYURA_RIG_ERR_SCHEMA, MIYURA_RIG_CODE_BAD_ENUM,
            "/editor/miyura_rig/form");
    refused(replace_once(t, "\"world_up\":", "\"bogus\":1,\"world_up\":"), MIYURA_RIG_ERR_SCHEMA,
            MIYURA_RIG_CODE_UNKNOWN_FIELD, "/editor/miyura_rig/bogus");
}

TFW_MAIN()

namespace {
// UE-like host skeleton: the FBX armature node imported as an extra root bone above the asset's root; with
// other_tails every bone tail 50% further from its head (a host that derives tails cannot reproduce the authored ones).
hs::Rig ue_like(const hs::Rig& r, bool other_tails) {
    hs::Rig u;
    u.add("armature_node", -1, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.1f);
    for (size_t b = 0; b < r.names.size(); ++b) {
        const float* h = &r.head[b * 3];
        float t[3];
        for (int k = 0; k < 3; ++k) t[k] = other_tails ? h[k] + 1.5f * (r.tail[b * 3 + k] - h[k]) : r.tail[b * 3 + k];
        const int i = u.add(r.names[b], r.parent[b] < 0 ? 0 : r.parent[b] + 1, h, t);
        std::memcpy(&u.rest[static_cast<size_t>(i) * 16u], &r.rest[b * 16], 16u * sizeof(float));
    }
    if (!r.bone_flags.empty()) {
        u.bone_flags.assign(1u, 0u);
        u.bone_flags.insert(u.bone_flags.end(), r.bone_flags.begin(), r.bone_flags.end());
    }
    return u;
}
}  // namespace

TEST(r56_both_forms_bind_to_a_ue_like_skeleton) {
    const hs::Human cases[2] = {hs::make_human(), flared()};
    for (const hs::Human& hu : cases) {
        hs::Harness h;
        CHECK(h.build(hu));
        const std::vector<float> ref = run(h.ctx, h.human.rig, true);
        const std::string full = export_text(h.ctx, MIYURA_RIG_ASSET_EXPORT_FULL), compact = export_text(h.ctx, 0u);
        std::vector<int> map(h.human.rig.names.size() + 1u);
        for (size_t k = 1; k < map.size(); ++k) map[k] = static_cast<int>(k - 1u);
        // full form: extra root and other tails bind without rest warnings and run bit-identically
        hs::Rig u = ue_like(h.human.rig, true);
        MiyuraRigContext* c = host_context(u);
        MiyuraRigError e = new_err();
        MiyuraRigStatus st = load(c, full, &e);
        if (st != MIYURA_RIG_OK) std::printf("  full on ue-like: code %u at %s\n", e.code, e.path);
        CHECK_EQ(st, MIYURA_RIG_OK);
        CHECK_EQ(info(c).mode, 1u);
        CHECK_EQ(info(c).rest_warn_count, 0u);
        CHECK(same_bits(run(c, h.human.rig, true, &map), ref));
        miyura_rig_destroy(c);
        // compact form: the extra root alone binds and rebuilds bit-identically
        hs::Rig u0 = ue_like(h.human.rig, false);
        c = host_context(u0);
        st = load(c, compact, &e);
        if (st != MIYURA_RIG_OK) std::printf("  compact on extra root: code %u at %s\n", e.code, e.path);
        CHECK_EQ(st, MIYURA_RIG_OK);
        CHECK(same_bits(run(c, h.human.rig, true, &map), ref));
        miyura_rig_destroy(c);
        // compact form with other tails as well: rebuilt on the recipe's bones, bit-identical
        c = host_context(u);
        st = load(c, compact, &e);
        if (st != MIYURA_RIG_OK) std::printf("  compact on ue-like: code %u at %s\n", e.code, e.path);
        CHECK_EQ(st, MIYURA_RIG_OK);
        CHECK_EQ(info(c).rest_warn_count, 0u);
        CHECK(same_bits(run(c, h.human.rig, true, &map), ref));
        // the re-export describes this host (its extra root is an ancestor now) and loads back bit-identically
        const std::string again = export_text(c, 0u);
        CHECK(again.find("\"name\":\"armature_node\"") != std::string::npos);
        miyura_rig_destroy(c);
        c = host_context(u);
        CHECK_EQ(load(c, again, &e), MIYURA_RIG_OK);
        CHECK(same_bits(run(c, h.human.rig, true, &map), ref));
        CHECK(export_text(c, 0u) == again);
        miyura_rig_destroy(c);
        // a host bone moved by 2 mm is still refused (424), the context unchanged
        hs::Rig far = u;
        far.rest[16u * 5u + 3u] += 0.002f;
        far.head[3u * 5u] += 0.002f;
        far.tail[3u * 5u] += 0.002f;
        c = host_context(far);
        CHECK_EQ(load(c, compact, &e), MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK_EQ(e.code, MIYURA_RIG_CODE_ASSET_REST_MISMATCH);
        CHECK_EQ(info(c).reserved[0], 0u);
        miyura_rig_destroy(c);
    }
}
