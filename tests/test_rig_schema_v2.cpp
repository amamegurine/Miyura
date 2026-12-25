// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"

namespace {

const char* kV1Message = "Schema v1 is not supported in Miyura v0.1.2; expected schema v2";

MiyuraRigError new_err() {
    MiyuraRigError e;
    std::memset(&e, 0, sizeof e);
    e.struct_size = sizeof e;
    return e;
}

MiyuraRigStatus load(MiyuraRigContext* ctx, const char* kind, const std::string& json, MiyuraRigError* e) {
    if (!std::strcmp(kind, "presets")) return miyura_rig_load_presets(ctx, json.data(), json.size(), e);
    if (!std::strcmp(kind, "rules")) return miyura_rig_load_rules(ctx, json.data(), json.size(), e);
    return miyura_rig_load_asset(ctx, json.data(), json.size(), e);
}

std::string preset_doc(const std::string& body, const char* version = "\"schema_version\": 2") {
    return std::string("{") + version + ", \"presets\": [" + body + "]}";
}

MiyuraRigStatus load_preset_body(const std::string& body, MiyuraRigError* e, const char* version = "\"schema_version\": 2") {
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    const MiyuraRigStatus st = load(ctx, "presets", preset_doc(body, version), e);
    miyura_rig_destroy(ctx);
    return st;
}

// Asset JSON (host convention: Y up, metres) for a bare skeleton with one hair chain and one body collider.
std::string asset_json(const char* tag = "miyura.asset/2") {
    std::string s = std::string("{\"schema\": \"") + tag + "\", \"name\": \"mini\",\n";
    s += "\"host_convention\": {\"matrix_order\": \"row_major\", \"element_type\": \"float32\", \"quat_order\": \"wxyz\", "
         "\"bone_axis\": \"+y\", \"output_rotation_ref\": \"parent_pose\", \"unit_scale\": 1.0},\n";
    s += "\"bones\": [\n";
    s += " {\"name\": \"hips\", \"parent\": null, \"head\": [0, 1.0, 0], \"tail\": [0, 1.2, 0]},\n";
    s += " {\"name\": \"head\", \"parent\": \"hips\", \"head\": [0, 1.2, 0], \"tail\": [0, 1.4, 0]},\n";
    for (int i = 0; i < 4; ++i) {
        const double y0 = 1.4 - 0.06 * i, y1 = y0 - 0.06;
        s += " {\"name\": \"lock_" + std::to_string(i) + "\", \"parent\": \"" + (i == 0 ? std::string("head") : "lock_" + std::to_string(i - 1)) +
             "\", \"head\": [0.1, " + std::to_string(y0) + ", 0], \"tail\": [0.1, " + std::to_string(y1) + ", 0]}" + (i < 3 ? ",\n" : "\n");
    }
    s += "],\n\"chains\": [{\"root_bone\": \"lock_0\", \"preset\": \"long_hair\"}],\n";
    s += "\"colliders\": [{\"bone\": \"hips\", \"a\": [0, 1.0, 0], \"b\": [0, 1.2, 0], \"radius\": 0.12, \"zone\": \"torso_leg\"}]}\n";
    return s;
}

}  // namespace

TEST(v1_presets_and_rules_are_rejected_with_the_exact_message) {
    MiyuraRigError e = new_err();
    CHECK_EQ(load_preset_body("", &e, "\"schema_version\": 1"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    CHECK(std::strcmp(e.message, kV1Message) == 0);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION);

    e = new_err();
    CHECK_EQ(load_preset_body("", &e, "\"note\": 1"), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);  // version missing
    CHECK(std::strcmp(e.message, kV1Message) == 0);

    e = new_err();
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    const std::string rules_v1 = "{\"schema_version\": 1, \"rules\": []}";
    CHECK_EQ(load(ctx, "rules", rules_v1, &e), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    CHECK(std::strcmp(e.message, kV1Message) == 0);
    const std::string rules_missing = "{\"rules\": []}";
    e = new_err();
    CHECK_EQ(load(ctx, "rules", rules_missing, &e), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    miyura_rig_destroy(ctx);
}

TEST(v1_assets_are_rejected) {
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    const std::string presets = hs::read_text(hs::preset_dir() + "/default_presets.json");
    CHECK_EQ(miyura_rig_load_presets(ctx, presets.data(), presets.size(), nullptr), MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    CHECK_EQ(load(ctx, "asset", asset_json("miyura.asset/1"), &e), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    CHECK(std::strcmp(e.message, kV1Message) == 0);
    e = new_err();
    CHECK_EQ(load(ctx, "asset", "{\"bones\": []}", &e), MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    miyura_rig_destroy(ctx);
}

TEST(default_documents_load_and_expose_si_fabric_tiers) {
    hs::Harness h;
    CHECK(h.load_documents());
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_preset_count(h.ctx, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, 11u);  // ten built-in groups plus cloth_strip (same-fabric fallback of rejected sheet columns)
    struct Want { const char* preset; uint32_t kind, fabric; float density, warp, weft, shear, bend, drag, lift, damp; };
    const Want w[] = {
        {"skirt", MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING, MIYURA_RIG_FABRIC_COTTON_LINEN, 0.18f, 5e-6f, 1.5e-5f, 3e-4f, 1.2e-2f, 1.10f, 0.25f, 2.6f},
        {"cape", MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET, MIYURA_RIG_FABRIC_COTTON_LINEN, 0.18f, 5e-6f, 1.5e-5f, 3e-4f, 1.2e-2f, 1.10f, 0.25f, 2.6f},
        {"ribbon", MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON, MIYURA_RIG_FABRIC_SILK_CHIFFON, 0.06f, 1e-5f, 3e-5f, 8e-4f, 5e-2f, 1.35f, 0.45f, 1.8f},
    };
    for (const Want& x : w) {
        int32_t idx = -1;
        CHECK_EQ(miyura_rig_find_preset(h.ctx, x.preset, &idx), MIYURA_RIG_OK);
        MiyuraRigPresetInfo pi{};
        pi.struct_size = sizeof pi;
        CHECK_EQ(miyura_rig_get_preset_info(h.ctx, static_cast<uint32_t>(idx), &pi), MIYURA_RIG_OK);
        CHECK_EQ(pi.solver_kind, x.kind);
        CHECK_EQ(pi.fabric_tier, x.fabric);
        CHECK(pi.area_density == x.density && pi.warp_compliance == x.warp && pi.weft_compliance == x.weft);
        CHECK(pi.shear_compliance == x.shear && pi.bend_compliance == x.bend);
        CHECK(pi.aero_drag == x.drag && pi.aero_lift == x.lift && pi.sheet_damping_rate == x.damp);
    }
    int32_t idx = -1;
    miyura_rig_find_preset(h.ctx, "twintail", &idx);
    MiyuraRigPresetInfo pi{};
    pi.struct_size = sizeof pi;
    miyura_rig_get_preset_info(h.ctx, static_cast<uint32_t>(idx), &pi);
    CHECK_EQ(pi.solver_kind, MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
    CHECK_EQ(pi.fabric_tier, MIYURA_RIG_FABRIC_NONE);
}

TEST(strict_field_and_range_checks) {
    MiyuraRigError e = new_err();
    const std::string hair = "{\"name\": \"h\", \"solver_kind\": \"chain.hair_snappy\"";
    CHECK_EQ(load_preset_body(hair + "}", &e), MIYURA_RIG_OK);
    e = new_err();
    CHECK_EQ(load_preset_body(hair + ", \"stiffness_profile\": 3}", &e), MIYURA_RIG_ERR_SCHEMA);  // implicit scaling is gone
    CHECK_EQ(e.code, MIYURA_RIG_CODE_UNKNOWN_FIELD);
    e = new_err();
    CHECK_EQ(load_preset_body(hair + ", \"fabric_tier\": \"denim_wool\"}", &e), MIYURA_RIG_ERR_SCHEMA);  // hair has no fabric
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"s\", \"solver_kind\": \"cloth_sheet.closed_ring\"}", &e), MIYURA_RIG_ERR_SCHEMA);  // cloth needs one
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"s\", \"solver_kind\": \"cloth_sheet.closed_ring\", \"fabric_tier\": \"tweed\"}", &e), MIYURA_RIG_ERR_SCHEMA);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_BAD_ENUM);
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"s\", \"solver_kind\": \"chain.legacy\"}", &e), MIYURA_RIG_ERR_SCHEMA);
    e = new_err();
    CHECK_EQ(load_preset_body(hair + ", \"chain\": {\"damping_rate\": -1}}", &e), MIYURA_RIG_ERR_SCHEMA);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_OUT_OF_RANGE);
    CHECK(std::strstr(e.path, "damping_rate") != nullptr);
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"s\", \"solver_kind\": \"cloth_sheet.closed_ring\", \"fabric_tier\": \"denim_wool\", "
                              "\"sheet\": {\"subdiv_level\": 2}}", &e), MIYURA_RIG_ERR_SCHEMA);  // core supports level 0..1
    e = new_err();
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    const std::string broken = "{\"schema_version\": 2, \"presets\": [";
    CHECK_EQ(load(ctx, "presets", broken, &e), MIYURA_RIG_ERR_JSON_SYNTAX);
    miyura_rig_destroy(ctx);
}

TEST(sheet_compliance_fields_override_the_fabric_tier_one_by_one) {
    // Optional per-preset compliances; an omitted field keeps the fabric tier value.
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    MiyuraRigError e = new_err();
    const std::string doc = preset_doc(
        "{\"name\": \"s\", \"solver_kind\": \"cloth_sheet.closed_ring\", \"fabric_tier\": \"cotton_linen\", "
        "\"sheet\": {\"bend_compliance\": 0.004}}");
    CHECK_EQ(load(ctx, "presets", doc, &e), MIYURA_RIG_OK);
    MiyuraRigPresetInfo pi{};
    pi.struct_size = sizeof pi;
    CHECK_EQ(miyura_rig_get_preset_info(ctx, 0, &pi), MIYURA_RIG_OK);
    CHECK(pi.bend_compliance == 0.004f);
    CHECK(pi.warp_compliance == 5e-6f && pi.weft_compliance == 1.5e-5f && pi.shear_compliance == 3e-4f);
    CHECK(pi.area_density == 0.18f);
    miyura_rig_destroy(ctx);
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"s\", \"solver_kind\": \"cloth_sheet.closed_ring\", \"fabric_tier\": \"cotton_linen\", "
                              "\"sheet\": {\"warp_compliance\": -1}}", &e), MIYURA_RIG_ERR_SCHEMA);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_OUT_OF_RANGE);
    e = new_err();
    CHECK_EQ(load_preset_body("{\"name\": \"h\", \"solver_kind\": \"chain.hair_snappy\", \"sheet\": {\"bend_compliance\": 0.01}}", &e),
             MIYURA_RIG_ERR_SCHEMA);  // chains have no sheet block
}

TEST(solver_kinds_map_to_the_documented_core_profiles) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    if (h.status != MIYURA_RIG_OK) return;
    const hs::Rig& r = h.human.rig;
    auto info = [&](const char* root) {
        uint32_t n = 0;
        miyura_rig_get_chain_count(h.ctx, &n);
        for (uint32_t c = 0; c < n; ++c) {
            MiyuraRigChainInfo ci{};
            ci.struct_size = sizeof ci;
            miyura_rig_get_chain_info(h.ctx, c, &ci);
            if (static_cast<int>(ci.root_bone) == r.find(root)) return ci;
        }
        return MiyuraRigChainInfo{};
    };
    CHECK_EQ(info("twintail_R_00").solver_kind, MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
    CHECK_EQ(info("ribbon_L_00").solver_kind, MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON);
    const MiyuraRigChainInfo sk = info("skirt_3_00");
    CHECK_EQ(sk.solver_kind, MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
    CHECK_EQ(sk.sheet_index, 0);
    CHECK_EQ(sk.skip_reason, MIYURA_RIG_SKIP_NONE);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(h.ctx, &mc);
    CHECK_EQ(mc.sheet_count, 1u);
    CHECK_EQ(mc.chain_count, 4u);          // 2 twin tails + 2 ribbons
    CHECK_EQ(mc.total_sheet_nodes, 60u);   // 12 x 5 lattice (virtual subdivision happens inside the core)
}

TEST(mismatched_cloth_columns_fall_back_to_a_plain_chain) {
    hs::HumanOptions o;
    hs::Human hu = hs::make_human(o);
    // one extra skirt-height chain with a different bone count cannot join the 5-row lattice
    const float root[3] = {0.0f, 0.92f, 0.20f};
    const float down[3] = {0.0f, -1.0f, 0.0f};
    hs::add_chain(hu.rig, "skirt_odd", hu.hips, root, down, 0.09f, 3);
    hs::Harness h;
    CHECK(h.build(hu));
    if (h.status != MIYURA_RIG_OK) return;
    uint32_t n = 0;
    miyura_rig_get_chain_count(h.ctx, &n);
    bool found = false;
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        miyura_rig_get_chain_info(h.ctx, c, &ci);
        if (static_cast<int>(ci.root_bone) == h.human.rig.find("skirt_odd_00")) {
            found = true;
            CHECK_EQ(ci.skip_reason, MIYURA_RIG_SKIP_SHEET_MISMATCH);
            CHECK_EQ(ci.sheet_index, -1);
        }
    }
    CHECK(found);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(h.ctx, &mc);
    CHECK_EQ(mc.sheet_count, 1u);
    CHECK_EQ(mc.chain_count, 5u);        // the odd chain is still simulated
    CHECK_EQ(mc.skipped_chain_count, 0u);  // shoulders are structural body bones; the odd chain is simulated
}

TEST(asset_v2_loads_builds_and_runs_ten_frames) {
    hs::Harness h;
    CHECK(h.load_documents(false));
    const std::string a = asset_json();
    CHECK_EQ(miyura_rig_load_asset(h.ctx, a.data(), a.size(), &h.err), MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.chain_count, 1u);
    CHECK_EQ(mc.collider_count, 1u);
    CHECK(h.make_session());
    if (!h.sess) return;
    const uint32_t nout = h.output_count();
    CHECK_EQ(nout, 4u);
    // identity-rotation rest matrices placed at each bone head
    const float heads[6][3] = {{0, 1.0f, 0}, {0, 1.2f, 0}, {0.1f, 1.4f, 0}, {0.1f, 1.34f, 0}, {0.1f, 1.28f, 0}, {0.1f, 1.22f, 0}};
    std::vector<float> in;
    for (const auto& p : heads) {
        const float m[16] = {1, 0, 0, p[0], 0, 1, 0, p[1], 0, 0, 1, p[2], 0, 0, 0, 1};
        in.insert(in.end(), m, m + 16);
    }
    std::vector<float> q(nout * 4u), p(nout * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    for (int f = 0; f < 10; ++f) {
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        so.flags = 0;
        so.frame_index = static_cast<uint64_t>(f + 1);
    }
    for (float v : q) CHECK(v == v && v - v == 0.0f);
    // unknown chain root / unknown preset are reported
    MiyuraRigContext* ctx = nullptr;
    miyura_rig_create(&ctx);
    const std::string presets = hs::read_text(hs::preset_dir() + "/default_presets.json");
    miyura_rig_load_presets(ctx, presets.data(), presets.size(), nullptr);
    std::string bad = a;
    bad.replace(bad.find("\"lock_0\", \"preset\""), 8, "\"nope_0\"");
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_asset(ctx, bad.data(), bad.size(), &e) != MIYURA_RIG_OK);
    CHECK_EQ(e.code, MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND);
    miyura_rig_destroy(ctx);
}

TEST(example_assets_follow_the_version_gate) {
    namespace fs = std::filesystem;
    const fs::path dir = fs::path(MIYURA_TEST_DATA_DIR).parent_path().parent_path() / "examples";
    std::error_code ec;
    if (!fs::is_directory(dir, ec)) return;
    const std::string presets = hs::read_text(hs::preset_dir() + "/default_presets.json");
    for (const fs::directory_entry& de : fs::directory_iterator(dir, ec)) {
        if (de.path().extension() != ".miyura") continue;
        const std::string text = hs::read_text(de.path().string());
        MiyuraRigContext* ctx = nullptr;
        miyura_rig_create(&ctx);
        miyura_rig_load_presets(ctx, presets.data(), presets.size(), nullptr);
        MiyuraRigError e = new_err();
        const MiyuraRigStatus st = miyura_rig_load_asset(ctx, text.data(), text.size(), &e);
        if (text.find("miyura.asset/2") != std::string::npos) {
            if (st != MIYURA_RIG_OK) std::printf("  %s: %s\n", de.path().string().c_str(), e.message);
            CHECK_EQ(st, MIYURA_RIG_OK);
        } else {
            CHECK(st == MIYURA_RIG_ERR_UNSUPPORTED_VERSION || st == MIYURA_RIG_ERR_JSON_SYNTAX);
        }
        miyura_rig_destroy(ctx);
    }
}

TFW_MAIN()
