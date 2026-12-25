// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "r4_alloc.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

struct Sess {
    MiyuraRigSession* s = nullptr;
    ~Sess() {
        if (s) miyura_rig_session_destroy(s);
    }
};

// Inserts "extensions": {...} (and optionally more keys) right after the preset's name.
std::string with_keys(const std::string& doc, const std::string& preset, const std::string& keys) {
    const std::string tag = std::string("\"name\": \"") + preset + "\",";
    std::string s = doc;
    const size_t at = s.find(tag);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) s.insert(at + tag.size(), keys + ",");
    return s;
}
std::string with_ext(const std::string& doc, const std::string& preset, const std::string& ext) {
    return with_keys(doc, preset, "\"extensions\": " + ext);
}

MiyuraRigStatus load(hs::Harness& h, const std::string& doc) {
    return miyura_rig_load_presets(h.ctx, doc.data(), doc.size(), &h.err);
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
int32_t preset_index(hs::Harness& h, const char* name) {
    int32_t i = -1;
    CHECK_EQ(miyura_rig_find_preset(h.ctx, name, &i), MIYURA_RIG_OK);
    return i;
}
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
// Name and index of the preset the first core chain was built with (the tests put extension fields on it).
std::string chain_preset(hs::Harness& h, int32_t* index = nullptr) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c, &bi), MIYURA_RIG_OK);
        if (bi.core_chain_index < 0) continue;
        char buf[256] = {};
        size_t need = 0;
        CHECK_EQ(miyura_rig_get_preset_name(h.ctx, static_cast<uint32_t>(bi.effective_preset), buf, sizeof buf, &need), MIYURA_RIG_OK);
        if (index) *index = bi.effective_preset;
        return buf;
    }
    CHECK(false);
    return "";
}

MiyuraRigSession* from_build(hs::Harness& h, const MiyuraRigSessionConfig* cfg = nullptr) {
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, cfg, nullptr, &s, &h.err), MIYURA_RIG_OK);
    return s;
}

// Steps a session through a short walk and returns every output quaternion.
std::vector<float> walk(hs::Harness& h, MiyuraRigSession* s, int frames) {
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
    return all;
}
bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}
std::vector<uint8_t> snap(MiyuraRigSession* s) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(s, &n), MIYURA_RIG_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_rig_session_snapshot_save(s, b.data(), n, &w), MIYURA_RIG_OK);
    return b;
}

const char* kX5 = R"({"x5": {"translation_ratio": 0.5, "jump_policy": 1, "jump_translation_threshold": 0.4}})";

}  // namespace

TEST(r41_registry) {
    CHECK_EQ(miyura_rig_extension_count(), 4u);
    const uint32_t ids[4] = {2u, 5u, 9u, 12u}, modes[4] = {MIYURA_RIG_EXT_MODE_ON, MIYURA_RIG_EXT_MODE_ON,
                                                              MIYURA_RIG_EXT_MODE_OFF, MIYURA_RIG_EXT_MODE_OFF};
    const char* keys[4] = {"x2", "x5", "x9", "x12"};
    for (uint32_t i = 0; i < 4; ++i) {
        MiyuraRigExtensionInfo e{};
        e.struct_size = sizeof e;
        CHECK_EQ(miyura_rig_get_extension_info(i, &e), MIYURA_RIG_OK);
        CHECK_EQ(e.extension_id, ids[i]);
        CHECK_EQ(e.version, 2u);
        CHECK_EQ(e.implemented, 1u);
        CHECK_EQ(e.default_mode, modes[i]);
        CHECK(std::strcmp(e.key, keys[i]) == 0);
        CHECK(e.field_count > 0u);
    }
    MiyuraRigExtensionInfo e{};
    e.struct_size = sizeof e;
    CHECK_EQ(miyura_rig_get_extension_info(4, &e), MIYURA_RIG_ERR_NOT_FOUND);
    e.struct_size = 32;
    CHECK_EQ(miyura_rig_get_extension_info(0, &e), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

TEST(r41_preset_category_and_extension_keys) {
    hs::Harness h;
    CHECK(h.load_documents());
    uint32_t c = 99;
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, static_cast<uint32_t>(preset_index(h, "cloth_strip")), &c), MIYURA_RIG_OK);
    CHECK_EQ(c, MIYURA_RIG_CATEGORY_CLOTH);
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, static_cast<uint32_t>(preset_index(h, "breast")), &c), MIYURA_RIG_OK);
    CHECK_EQ(c, MIYURA_RIG_CATEGORY_BREAST);
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, static_cast<uint32_t>(preset_index(h, "skirt")), &c), MIYURA_RIG_OK);
    CHECK_EQ(c, MIYURA_RIG_CATEGORY_SKIRT);

    auto one = [](const std::string& body) {
        return std::string(R"({"schema_version": 2, "presets": [{"name": "a", "solver_kind": "chain.soft_ribbon")") + body + "}]}";
    };
    // derived from the solver kind when absent
    CHECK_EQ(load(h, one("")), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, 0, &c), MIYURA_RIG_OK);
    CHECK_EQ(c, MIYURA_RIG_CATEGORY_RIBBON);
    struct Bad { const char* body; MiyuraRigStatus st; const char* path; uint32_t code; };
    const Bad bad[] = {
        {R"(, "category": "tail")", MIYURA_RIG_ERR_SCHEMA, "/presets/0/category", MIYURA_RIG_CODE_BAD_ENUM},
        {R"(, "extensions": {"x7": {}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x7", MIYURA_RIG_CODE_UNKNOWN_FIELD},
        {R"(, "extensions": {"x5": {"foo": 1}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x5/foo", MIYURA_RIG_CODE_UNKNOWN_FIELD},
        {R"(, "extensions": {"x5": {"jump_policy": 4}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x5/jump_policy", MIYURA_RIG_CODE_OUT_OF_RANGE},
        {R"(, "extensions": {"x5": {"jump_policy": 1.5}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x5/jump_policy", MIYURA_RIG_CODE_TYPE_MISMATCH},
        {R"(, "extensions": {"x5": {"blend_weight": -0.0}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x5/blend_weight", MIYURA_RIG_CODE_OUT_OF_RANGE},
        {R"(, "extensions": {"x5": {"translation_ratio": -0.5}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x5/translation_ratio", MIYURA_RIG_CODE_OUT_OF_RANGE},
        {R"(, "extensions": {"x12": {"max_push_ratio": 0}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x12/max_push_ratio", MIYURA_RIG_CODE_OUT_OF_RANGE},
        {R"(, "extensions": {"x9": {"group_mask": 4294967296}})", MIYURA_RIG_ERR_SCHEMA, "/presets/0/extensions/x9/group_mask", MIYURA_RIG_CODE_OUT_OF_RANGE},
    };
    for (const Bad& b : bad) {
        CHECK_EQ(load(h, one(b.body)), b.st);
        CHECK(std::strcmp(h.err.path, b.path) == 0);
        CHECK_EQ(h.err.code, b.code);
    }
    CHECK_EQ(load(h, one(R"(, "category": "hair", "extensions": {"x5": {"translation_ratio": -1}, "x9": {"group_mask": 4294967295}})")),
             MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_get_preset_category(h.ctx, 0, &c), MIYURA_RIG_OK);
    CHECK_EQ(c, MIYURA_RIG_CATEGORY_HAIR);
}

TEST(r41_all_off_is_bit_identical) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    // INHERIT enables the default-ON extensions (X2, X5) and runs their automatic rule; all off is bit-identical
    CHECK((model_ext(h) == std::vector<uint32_t>{2u, 5u}));
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 2u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 5u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(model_ext(h).empty());
    Sess a, b;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &a.s, &h.err), MIYURA_RIG_OK);
    b.s = from_build(h);
    size_t n = 7;
    CHECK_EQ(miyura_rig_session_get_extensions(b.s, nullptr, 0, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, static_cast<size_t>(0));
    CHECK(same_bits(walk(h, a.s, 40), walk(h, b.s, 40)));
    CHECK(snap(a.s) == snap(b.s));
    MiyuraDigestSet da{}, db{};
    da.struct_size = db.struct_size = sizeof da;
    CHECK_EQ(miyura_rig_session_query_digests(a.s, &da), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_query_digests(b.s, &db), MIYURA_RIG_OK);
    CHECK(std::memcmp(&da, &db, sizeof da) == 0);
    // explicit ON on an extension without any input: enabled with a neutral block, still bit-identical outputs
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(model_ext(h) == std::vector<uint32_t>{9u});
    Sess c;
    c.s = from_build(h);
    CHECK(same_bits(walk(h, a.s, 40), walk(h, c.s, 40)));
}

TEST(r41_modes_and_instance_fields) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 7u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, 3u, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    uint32_t req = 9, eff = 9;
    CHECK_EQ(miyura_rig_get_extension_mode(h.ctx, 5u, &req, &eff), MIYURA_RIG_OK);
    CHECK_EQ(req, MIYURA_RIG_EXT_MODE_INHERIT);
    CHECK_EQ(eff, 1u);  // default ON
    CHECK_EQ(miyura_rig_get_extension_mode(h.ctx, 9u, &req, &eff), MIYURA_RIG_OK);
    CHECK_EQ(eff, 0u);
    float v[2] = {0.0f, 0.0f};
    uint32_t cnt = 0;
    CHECK_EQ(miyura_rig_get_extension_param(h.ctx, 9u, "iteration_count", 15, v, 2, &cnt), MIYURA_RIG_OK);
    CHECK_EQ(cnt, 1u);
    CHECK_EQ(v[0], 1.0f);
    CHECK_EQ(miyura_rig_get_extension_param(h.ctx, 9u, "repulsion_stiffness", 19, nullptr, 0, &cnt), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(cnt, 1u);
    const float three = 3.0f, half = 2.5f, nine = 9.0f;
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 9u, "iteration_count", 15, &half, 1, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 9u, "iteration_count", 15, &nine, 1, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 9u, "iteration", 9, &three, 1, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 5u, "iteration_count", 15, &three, 1, &h.err), MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 8u, "iteration_count", 15, &three, 1, &h.err), MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_param(h.ctx, 9u, "iteration_count", 15, &three, 1, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_ERR_WRONG_STATE);  // setters invalidate the build
    CHECK_EQ(miyura_rig_get_extension_param(h.ctx, 9u, "iteration_count", 15, v, 2, &cnt), MIYURA_RIG_OK);
    CHECK_EQ(v[0], 3.0f);
    // instance fields alone never make a block non-neutral
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK((model_ext(h) == std::vector<uint32_t>{2u, 5u}));

    float dt = 0.0f;
    CHECK_EQ(miyura_rig_get_nominal_frame_dt(h.ctx, &dt), MIYURA_RIG_OK);
    CHECK_EQ(dt, 1.0f / 30.0f);
    CHECK_EQ(miyura_rig_set_nominal_frame_dt(h.ctx, 0.0f, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_nominal_frame_dt(h.ctx, 1.5f, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_nominal_frame_dt(h.ctx, 1.0f / 60.0f, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_ERR_WRONG_STATE);
    CHECK_EQ(miyura_rig_get_nominal_frame_dt(h.ctx, &dt), MIYURA_RIG_OK);
    CHECK_EQ(dt, 1.0f / 60.0f);
}

TEST(r41_enable_rule) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string base = h.presets_json;
    int32_t tw = -1;
    const std::string TW = chain_preset(h, &tw);
    // X5 fields on the twintail preset win over the automatic rule, which fills every other chain (default ON)
    CHECK_EQ(load(h, with_ext(base, TW, kX5)), MIYURA_RIG_OK);  // built context: rebuilt in place
    CHECK((model_ext(h) == std::vector<uint32_t>{2u, 5u}));
    uint32_t req = 9, eff = 9, tw_chains = 0, others = 0;
    CHECK_EQ(miyura_rig_get_extension_mode(h.ctx, 5u, &req, &eff), MIYURA_RIG_OK);
    CHECK_EQ(eff, 1u);
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index < 0) continue;
        CHECK_EQ(bi.extension_mask & (1u << 4), 1u << 4);
        if (bi.effective_preset == tw) ++tw_chains;
        else ++others;
    }
    CHECK(tw_chains >= 1u);
    CHECK(others > 0u);
    Sess s;
    s.s = from_build(h);
    size_t n = 0;
    uint32_t ids[4] = {};
    CHECK_EQ(miyura_rig_session_get_extensions(s.s, ids, 4, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, static_cast<size_t>(2));
    CHECK(ids[0] == 2u && ids[1] == 5u);
    MiyuraInstanceIdentity id{};
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_rig_session_query_identity(s.s, &id), MIYURA_RIG_OK);
    CHECK_EQ(id.extension_count, 2u);
    CHECK_EQ(walk(h, s.s, 10).size() > 0u, true);

    // OFF wins over preset fields; X2 / X5 stay off below so the default-OFF rule of X9 / X12 shows alone
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 5u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 2u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(model_ext(h).empty());
    CHECK_EQ(miyura_rig_get_extension_mode(h.ctx, 5u, &req, &eff), MIYURA_RIG_OK);
    CHECK_EQ(req, MIYURA_RIG_EXT_MODE_OFF);
    CHECK_EQ(eff, 0u);

    // X9: a group without anybody colliding with it stays neutral under INHERIT (the reload rebuilds in place)
    CHECK_EQ(load(h, with_ext(base, TW, R"({"x9": {"group_mask": 1}})")), MIYURA_RIG_OK);
    CHECK(model_ext(h).empty());
    CHECK_EQ(load(h, with_ext(base, TW, R"({"x9": {"group_mask": 1, "collide_mask": 1, "radius_scale": 1.5}})")),
             MIYURA_RIG_OK);
    CHECK(model_ext(h) == std::vector<uint32_t>{9u});
    Sess s9;
    s9.s = from_build(h);
    CHECK_EQ(walk(h, s9.s, 10).size() > 0u, true);

    // X12 records only for the chains whose preset writes x12
    CHECK_EQ(load(h, with_ext(base, TW,
                              R"({"x12": {"mode": 2, "flags": 1, "ext_length": 0.02, "proxy_radius": 0.01, "max_push_ratio": 0.5}})")),
             MIYURA_RIG_OK);
    CHECK(model_ext(h) == std::vector<uint32_t>{12u});
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index >= 0) CHECK_EQ(bi.extension_mask, bi.effective_preset == tw ? (1u << 11) : 0u);
    }
    Sess s12;
    s12.s = from_build(h);
    CHECK_EQ(walk(h, s12.s, 10).size() > 0u, true);
}

TEST(r41_core_refusal_maps_to_preset_path) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string base = h.presets_json;
    int32_t tw = -1;
    const std::string TW = chain_preset(h, &tw);
    const std::string pre = "/presets/" + std::to_string(tw) + "/extensions/x5/";
    // a reference bone needs a blend weight (the bone is set here, the preset leaves blend_weight at 0); a
    // protection policy needs a threshold. A blend weight alone now picks the suggested bone (test_rig_r4_x5ref).
    {
        uint32_t nc = 0;
        CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &nc), MIYURA_RIG_OK);
        std::vector<int32_t> rb(nc, -1);
        for (uint32_t c = 0; c < nc; ++c) rb[c] = 0;  // the skeleton root for every chain
        CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, rb.data(), nc, &h.err), MIYURA_RIG_OK);
        CHECK_EQ(rebuild(h), MIYURA_RIG_ERR_SCHEMA);
        CHECK(std::string(h.err.path).find("/extensions/x5/blend_weight") != std::string::npos);
        CHECK_EQ(h.err.object_kind, MIYURA_RIG_OBJECT_PRESET);
        CHECK(h.err.chain_index >= 0);
        CHECK_EQ(h.err.core_status, static_cast<int32_t>(MIYURA_ERR_VALIDATION_FAILED));
        CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, nullptr, 0u, &h.err), MIYURA_RIG_OK);
    }
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_ERR_WRONG_STATE);  // presets loaded, model unbuilt
    // the chains stay: the next reload rebuilds again
    CHECK_EQ(load(h, with_ext(base, TW, R"({"x5": {"jump_policy": 2}})")), MIYURA_RIG_ERR_SCHEMA);
    CHECK(std::string(h.err.path) == pre + "jump_translation_threshold");
    CHECK_EQ(load(h, base), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    // a preset in use that disappears drops the chains
    CHECK_EQ(load(h, R"({"schema_version": 2, "presets": [{"name": "a", "solver_kind": "chain.soft_ribbon"}]})"), MIYURA_RIG_OK);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(r41_hot_update) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string base = h.presets_json;
    const std::string TW = chain_preset(h);
    CHECK_EQ(load(h, with_ext(base, TW, kX5)), MIYURA_RIG_OK);
    MiyuraRigSessionConfig cfg;
    miyura_rig_session_config_default(&cfg);
    cfg.root_linear_inertia_scale = 0.5f;
    cfg.initial_warmup_steps = 3;
    Sess a, b;
    a.s = from_build(h, &cfg);
    b.s = from_build(h, &cfg);

    // same presets again: the update keeps the session config (outputs equal an untouched session)
    CHECK_EQ(load(h, with_ext(base, TW, kX5)), MIYURA_RIG_OK);
    {
        AllocScope sc;
        CHECK_EQ(miyura_rig_session_update_params(a.s, h.ctx, &h.err), MIYURA_RIG_OK);
        CHECK_EQ(sc.count(), static_cast<size_t>(0));
    }
    CHECK(same_bits(walk(h, a.s, 30), walk(h, b.s, 30)));

    // hot fields (X5 ratio, chain stiffness): the updated session equals a fresh one from the new build
    const std::string hot =
        with_ext(base, TW, R"({"x5": {"translation_ratio": 0.9, "jump_policy": 1, "jump_translation_threshold": 0.4}})");
    CHECK_EQ(load(h, hot), MIYURA_RIG_OK);
    {
        AllocScope sc;
        CHECK_EQ(miyura_rig_session_update_params(a.s, h.ctx, &h.err), MIYURA_RIG_OK);
        CHECK_EQ(sc.count(), static_cast<size_t>(0));
    }
    Sess c;
    c.s = from_build(h, &cfg);
    const std::vector<float> wa = walk(h, a.s, 30), wb = walk(h, b.s, 30), wc = walk(h, c.s, 30);
    CHECK(same_bits(wa, wc));
    CHECK(!same_bits(wa, wb));
    MiyuraDigestSet da{}, dc{};
    da.struct_size = dc.struct_size = sizeof da;
    CHECK_EQ(miyura_rig_session_query_digests(a.s, &da), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_query_digests(c.s, &dc), MIYURA_RIG_OK);
    CHECK(std::memcmp(&da, &dc, sizeof da) == 0);

    // a T-class field (jump_policy) or a different enabled set: re-create the session; the session is unchanged
    CHECK_EQ(load(h, with_ext(base, TW, R"({"x5": {"translation_ratio": 0.9, "jump_policy": 2, "jump_translation_threshold": 0.4}})")),
             MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(a.s, h.ctx, &h.err), MIYURA_RIG_ERR_WRONG_STATE);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 5u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(load(h, base), MIYURA_RIG_OK);
    CHECK(model_ext(h) == std::vector<uint32_t>{2u});
    CHECK_EQ(miyura_rig_session_update_params(a.s, h.ctx, &h.err), MIYURA_RIG_ERR_WRONG_STATE);
    CHECK(same_bits(walk(h, a.s, 30), wc));
    // context not built
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_ON, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(a.s, h.ctx, &h.err), MIYURA_RIG_ERR_WRONG_STATE);
    // a 2.0 session (no extensions selected) takes hot updates and ignores the build's extension blocks
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 9u, MIYURA_RIG_EXT_MODE_INHERIT, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 5u, MIYURA_RIG_EXT_MODE_INHERIT, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK((model_ext(h) == std::vector<uint32_t>{2u, 5u}));
    Sess d;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &d.s, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_update_params(d.s, h.ctx, &h.err), MIYURA_RIG_OK);
    size_t nd = 9;
    CHECK_EQ(miyura_rig_session_get_extensions(d.s, nullptr, 0, &nd), MIYURA_RIG_OK);
    CHECK_EQ(nd, static_cast<size_t>(0));
}

TEST(r41_m7_requested_vs_effective) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const int32_t skirt = preset_index(h, "skirt");
    uint32_t sheet_chains = 0, built_chains = 0;
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.sheet_index >= 0) {
            ++sheet_chains;
            CHECK_EQ(bi.core_chain_index, -1);
            CHECK_EQ(bi.requested_preset, skirt);
            CHECK_EQ(bi.effective_preset, skirt);
            CHECK(bi.effective_solver == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING || bi.effective_solver == MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET);
        } else if (bi.core_chain_index >= 0) {
            ++built_chains;
            CHECK_EQ(bi.requested_preset, bi.effective_preset);
            CHECK_EQ(bi.requested_solver, bi.effective_solver);
        }
    }
    CHECK_EQ(sheet_chains, 12u);
    CHECK(built_chains >= 4u);
    // a lone chain asking for a cloth preset joins no sheet: the request is kept, the body falls back to a chain preset
    uint32_t lone = 0xFFFFFFFFu;
    for (uint32_t c = 0; c < chain_count(h) && lone == 0xFFFFFFFFu; ++c)
        if (build_info(h, c).core_chain_index >= 0) lone = c;
    CHECK_EQ(miyura_rig_set_chain_preset(h.ctx, lone, skirt), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const MiyuraRigChainBuildInfo bi = build_info(h, lone);
    CHECK_EQ(bi.requested_preset, skirt);
    CHECK_EQ(bi.requested_solver, MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
    CHECK(bi.sheet_index >= 0 || (bi.effective_preset != skirt && bi.effective_solver != MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING));
    // the requested preset survives a preset reload by name
    CHECK_EQ(load(h, h.presets_json), MIYURA_RIG_OK);
    CHECK_EQ(build_info(h, lone).requested_preset, skirt);
}

TFW_MAIN()
