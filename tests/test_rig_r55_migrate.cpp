// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "miyura_rig/miyura_rig.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

#ifndef MIYURA_TEST_DATA_DIR
#define MIYURA_TEST_DATA_DIR "tests/data"
#endif

std::string data(const char* name) { return hs::read_text(std::string(MIYURA_TEST_DATA_DIR) + "/v011/" + name); }

MiyuraRigError new_err() {
    MiyuraRigError e{};
    e.struct_size = sizeof e;
    return e;
}

struct Result {
    MiyuraRigStatus status = MIYURA_RIG_OK;
    std::string text, report;
    MiyuraRigError err{};
};

template <class F>
Result two_step(F&& call) {
    Result r;
    size_t n = 0, m = 0;
    r.err = new_err();
    MiyuraRigStatus st = call(nullptr, 0, &n, nullptr, 0, &m, &r.err);
    if (st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL) {
        // a failed migration still gives its report when the buffer fits
        std::vector<char> rb(m + 1u);
        size_t n2 = 0, m2 = 0;
        r.err = new_err();
        r.status = call(nullptr, 0, &n2, rb.data(), rb.size(), &m2, &r.err);
        r.report.assign(rb.data(), m2 <= m ? m2 : 0u);
        return r;
    }
    std::vector<char> tb(n + 1u), rb(m + 1u);
    r.err = new_err();
    r.status = call(tb.data(), tb.size(), &n, rb.data(), rb.size(), &m, &r.err);
    r.text.assign(tb.data(), n);
    r.report.assign(rb.data(), m);
    return r;
}

Result presets(const std::string& d) {
    return two_step([&](char* o, size_t c, size_t* n, char* r, size_t rc, size_t* m, MiyuraRigError* e) {
        return miyura_rig_migrate_presets(d.data(), d.size(), o, c, n, r, rc, m, e);
    });
}
Result rules(const std::string& d) {
    return two_step([&](char* o, size_t c, size_t* n, char* r, size_t rc, size_t* m, MiyuraRigError* e) {
        return miyura_rig_migrate_rules(d.data(), d.size(), o, c, n, r, rc, m, e);
    });
}
Result asset(const MiyuraRigContext* ctx, const std::string& d) {
    return two_step([&](char* o, size_t c, size_t* n, char* r, size_t rc, size_t* m, MiyuraRigError* e) {
        return miyura_rig_migrate_asset(ctx, d.data(), d.size(), 0u, o, c, n, r, rc, m, e);
    });
}

bool has(const std::string& s, const std::string& t) { return s.find(t) != std::string::npos; }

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

std::string hex(const std::vector<uint8_t>& b) {
    static const char k[] = "0123456789abcdef";
    std::string s;
    for (uint8_t x : b) {
        s.push_back(k[x >> 4]);
        s.push_back(k[x & 15]);
    }
    return s;
}
void put_u(std::vector<uint8_t>& b, uint32_t v) {
    for (int k = 0; k < 4; ++k) b.push_back(static_cast<uint8_t>(v >> (8 * k)));
}
void put_f(std::vector<uint8_t>& b, float f) {
    uint32_t v;
    std::memcpy(&v, &f, 4);
    put_u(b, v);
}

// A 0.1.1 asset with an editor binding for the two twintails: an X2 link between them, an X5 record with a reference bone
// on the right one, the left one without collision, and an X4 block (merged into the base).
std::string v1_bound_asset(const hs::Rig& rig, int twintail_bones) {
    std::vector<uint8_t> x2;
    put_u(x2, 16 + 32 + 4 * 3);
    put_u(x2, 4);
    put_u(x2, 1);
    put_u(x2, 3);
    for (uint32_t v : {0u, 1u, 1u, 3u}) put_u(x2, v);
    put_f(x2, 0.8f);
    put_f(x2, 1.2f);
    put_u(x2, 0);
    put_u(x2, 0);
    for (int k = 0; k < 3; ++k) put_f(x2, 0.2f);
    std::vector<uint8_t> x5;
    put_u(x5, 16 + 36 * 2);
    put_u(x5, 2);
    put_u(x5, 0);
    put_u(x5, 0);
    for (float f : {0.5f, 0.5f, 0.04f, 0.5f, 0.25f, 0.7f}) put_f(x5, f);
    put_u(x5, 0);  // bone_table id 0 = head
    put_u(x5, 3);
    put_u(x5, 6);
    for (float f : {-1.0f, -1.0f, -1.0f, 0.0f, 0.0f, 0.0f}) put_f(x5, f);
    put_u(x5, 0xFFFFFFFFu);
    put_u(x5, 0);
    put_u(x5, 0);
    auto bones = [&](const char* side) {
        std::string s = "[";
        for (int i = 0; i < twintail_bones; ++i) {
            char nm[64];
            std::snprintf(nm, sizeof nm, "%s\"twintail_%s_%02d\"", i ? "," : "", side, i);
            s += nm;
        }
        return s + "]";
    };
    const char* chain =
        R"({"gravity":0.002725,"stiffness":0.02,"air_resistance":0.9,"wind_coeff":0.4,"move_cancel":0.2,"chain_friction":0.1,)"
        R"("nodes":[{"collision_radius":0.015,"weight":1,"inertia_cancel":0.1,"hinge_min":[-0.3,-0.3],"hinge_max":[0.3,0.3]}]})";
    (void)rig;
    std::string d = R"({"schema":"miyura.asset/1","metadata":{"created_abi":{"major":1,"minor":5},"profile_version":1,"extensions":[)";
    d += R"({"extension_id":2,"version":1,"params":")" + hex(x2) + R"("},)";  // 0.1.1 registry: X2 and X5 are version 1
    d += R"({"extension_id":5,"version":1,"params":")" + hex(x5) + R"("},)";
    d += R"({"extension_id":4,"version":2,"params":""}],"migration_history":[]},)";
    d += R"("coordinate_system":{"handedness":"right","up_axis":"+Y","bone_axis":"+X","unit":"meter"},"float_encoding":"decimal_shortest",)";
    d += R"("bone_table":[{"bone_id":0,"name":"head"}],"model":{"chains":[)" + std::string(chain) + "," + chain + "]},";
    d += R"("editor":{"miyura_rig":{"format":1,"chains":[)";
    d += R"({"bones":)" + bones("R") + R"(,"parent_bone":"head","tail":true,"radial":null,"wind":{"seed":"0000000000000001","frequency":0.05,"amplitude":0.001,"sync":0.5},"group":"twintail","preset":"twintail","source":"auto"},)";
    d += R"({"bones":)" + bones("L") + R"(,"parent_bone":"head","tail":true,"radial":null,"wind":null,"group":"twintail","preset":"twintail","source":"auto","collision_enabled":false}]}}})";
    return d;
}

}  // namespace

TEST(r55_presets_v1_to_v2) {
    const std::string v1 = data("default_presets_v1.json");
    CHECK(!v1.empty());
    const Result r = presets(v1);
    CHECK_EQ(r.status, MIYURA_RIG_OK);
    CHECK(has(r.text, R"("schema_version":2)"));
    CHECK(has(r.report, R"("format":"miyura.migration/1","kind":"presets")"));
    for (const char* st : {R"("status":"converted")", R"("status":"approximate")", R"("status":"not_preserved")"}) CHECK(has(r.report, st));
    // the result loads, and long_hair's v1 stiffness 0.05 per 60 Hz step became an angular rate of sqrt(0.05) x 60
    MiyuraRigContext* c = nullptr;
    miyura_rig_create(&c);
    MiyuraRigError e = new_err();
    CHECK_EQ(miyura_rig_load_presets(c, r.text.data(), r.text.size(), &e), MIYURA_RIG_OK);
    int32_t i = -1;
    CHECK_EQ(miyura_rig_find_preset(c, "long_hair", &i), MIYURA_RIG_OK);
    MiyuraRigPresetInfo pi{};
    pi.struct_size = sizeof pi;
    CHECK_EQ(miyura_rig_get_preset_info(c, static_cast<uint32_t>(i), &pi), MIYURA_RIG_OK);
    CHECK(std::fabs(pi.stiffness_rate - static_cast<float>(std::sqrt(0.05) * 60.0)) < 1e-3f);
    CHECK(std::fabs(pi.damping_rate - static_cast<float>(-std::log(0.9) * 60.0)) < 1e-3f);
    // v1 stiffness and air resistance hold along the whole chain: the base preset's stiffer root does not come on top ...
    const PresetSet& ps = c->c.presets;
    const Preset& sh = ps.presets[static_cast<size_t>(ps.find("short_hair"))];
    for (float t : {0.0f, 0.3f, 1.0f}) CHECK(eval_curve(sh.stiffness_mul, t) == 1.0f && eval_curve(sh.damping_mul, t) == 1.0f);
    // ... unless the v1 preset has a stiffness profile: k = 0.32 (1 - u)^5 + 0.05 against 0.05
    const Preset& lh = ps.presets[static_cast<size_t>(ps.find("long_hair"))];
    CHECK(std::fabs(eval_curve(lh.stiffness_mul, 0.0f) - std::sqrt(0.37f / 0.05f)) < 1e-3f);
    CHECK(std::fabs(eval_curve(lh.stiffness_mul, 0.5f) - std::sqrt((0.32f * 0.03125f + 0.05f) / 0.05f)) < 1e-3f);
    CHECK(std::fabs(eval_curve(lh.stiffness_mul, 1.0f) - 1.0f) < 1e-3f);
    CHECK(eval_curve(lh.damping_mul, 0.0f) == 1.0f);
    CHECK(has(r.report, R"("object":"long_hair","field":"stiffness_profile","status":"approximate")"));
    miyura_rig_destroy(c);
    // a v2 document is not a migration input; nothing is written when a buffer is too small
    const std::string v2 = hs::read_text(hs::preset_dir() + "/default_presets.json");
    CHECK_EQ(presets(v2).status, MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    size_t n = 0, m = 0;
    std::vector<char> small(8, 'x');
    e = new_err();
    CHECK_EQ(miyura_rig_migrate_presets(v1.data(), v1.size(), small.data(), small.size(), &n, small.data(), small.size(), &m, &e),
             MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK(n == r.text.size() && m == r.report.size());
    CHECK_EQ(small[0], 'x');
}

TEST(r55_rules_v1_to_v2) {
    const Result r = rules(data("naming_rules_v1.json"));
    CHECK_EQ(r.status, MIYURA_RIG_OK);
    CHECK(has(r.text, R"("schema_version":2)"));
    CHECK(has(r.report, R"("kind":"rules")"));
    MiyuraRigContext* c = nullptr;
    miyura_rig_create(&c);
    MiyuraRigError e = new_err();
    CHECK_EQ(miyura_rig_load_rules(c, r.text.data(), r.text.size(), &e), MIYURA_RIG_OK);
    miyura_rig_destroy(c);
}

TEST(r55_v1_examples_without_binding) {
    hs::Human hu = hs::make_human();
    MiyuraRigContext* c = host_context(hu.rig);
    for (const char* f : {"minimal.miyura", "extension_keys.miyura"}) {
        const std::string d = data(f);
        const Result r = asset(c, d);
        CHECK_EQ(r.err.code, 420u);  // ASSET_NO_BINDING
        CHECK(r.text.empty());
        CHECK(has(r.report, R"("status":"not_preserved")"));
        CHECK(has(r.report, "0.1.1"));
        // inspect_asset lists the same items
        size_t n = 0;
        miyura_rig_inspect_asset(d.data(), d.size(), nullptr, 0, &n);
        std::vector<char> b(n + 1u);
        CHECK_EQ(miyura_rig_inspect_asset(d.data(), d.size(), b.data(), b.size(), &n), MIYURA_RIG_OK);
        const std::string rep(b.data(), n);
        CHECK(has(rep, R"("migration":{"format":"miyura.migration/1","kind":"asset")"));
        CHECK(has(rep, "migrate_asset"));
    }
    miyura_rig_destroy(c);
}

TEST(r55_v1_asset_with_binding) {
    hs::Human hu = hs::make_human();
    const std::string d = v1_bound_asset(hu.rig, 9);
    // the host skeleton is required
    MiyuraRigContext* bare = nullptr;
    miyura_rig_create(&bare);
    CHECK_EQ(asset(bare, d).err.code, 406u);  // WRONG_STATE
    miyura_rig_destroy(bare);

    MiyuraRigContext* c = host_context(hu.rig);
    const Result r = asset(c, d);
    if (r.status != MIYURA_RIG_OK) std::printf("  migrate: code %u %s @%s\n%s\n", r.err.code, r.err.message, r.err.path, r.report.c_str());
    CHECK_EQ(r.status, MIYURA_RIG_OK);
    CHECK(has(r.text, R"("schema":"miyura.asset/3")"));
    CHECK(has(r.text, R"("from_schema":"miyura.asset/1","from_profile":1)"));
    CHECK(has(r.report, R"("object":"x4")") && has(r.report, R"("status":"merged_into_base")"));
    CHECK(has(r.report, R"("field":"x5 reference bone","status":"converted")"));
    CHECK(has(r.report, R"("field":"wind","status":"not_preserved")"));
    // X5 inertia_cap: 0.04 m per frame in v1 -> m/s over the nominal frame interval (default 1/30 s): 1.2 m/s
    {
        const size_t at = r.text.find("\"inertia_cap\":");
        CHECK(at != std::string::npos);
        if (at != std::string::npos) CHECK(std::fabs(std::strtod(r.text.c_str() + at + 14, nullptr) - 1.2) < 1e-4);
    }
    // the host context is unchanged (no chains discovered there)
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(c, &n), MIYURA_RIG_ERR_WRONG_STATE);

    // the result loads on the host skeleton; it is marked as migrated and carries the binding's decisions
    MiyuraRigContext* h = host_context(hu.rig);
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_load_asset_ex(h, r.text.data(), r.text.size(), nullptr, &e);
    if (st != MIYURA_RIG_OK) std::printf("  load: code %u %s @%s\n", e.code, e.message, e.path);
    CHECK_EQ(st, MIYURA_RIG_OK);
    MiyuraRigAssetInfo ai{};
    ai.struct_size = sizeof ai;
    CHECK_EQ(miyura_rig_get_asset_info(h, &ai), MIYURA_RIG_OK);
    CHECK(ai.flags & MIYURA_RIG_ASSET_INFO_MIGRATED);
    uint32_t count = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h, &count), MIYURA_RIG_OK);
    CHECK_EQ(count, 2u);  // only the binding's chains
    int right = -1, left = -1;
    for (uint32_t i = 0; i < count; ++i) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h, i, &ci), MIYURA_RIG_OK);
        const std::string root = hu.rig.names[ci.root_bone];
        if (root == "twintail_R_00") right = static_cast<int>(i);
        if (root == "twintail_L_00") {
            left = static_cast<int>(i);
            CHECK(ci.flags & 2u);  // collision off
        }
    }
    CHECK(right >= 0 && left >= 0);
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h, static_cast<uint32_t>(right), &bi), MIYURA_RIG_OK);
    CHECK_EQ(bi.x5_reference_bone, hu.head_bone);
    size_t nl = 0;
    miyura_rig_get_x2_effective_links(h, nullptr, 0, &nl);
    std::vector<MiyuraRigX2EffectiveLink> links(nl);
    if (nl) CHECK_EQ(miyura_rig_get_x2_effective_links(h, links.data(), links.size(), &nl), MIYURA_RIG_OK);
    bool declared = false;
    for (const MiyuraRigX2EffectiveLink& l : links)
        declared |= l.source == MIYURA_RIG_X2_SOURCE_DECLARED && l.link.first_depth == 1u && l.link.pair_count == 3u &&
                    std::fabs(l.link.stiffness - 0.8f) < 1e-6f;
    CHECK(declared);
    // two presets: the chains' X5 records differ
    int32_t pi = -1;
    CHECK_EQ(miyura_rig_find_preset(h, "twintail", &pi), MIYURA_RIG_OK);
    CHECK(pi >= 0);
    CHECK_EQ(miyura_rig_find_preset(h, "twintail@twintail_L_00", &pi), MIYURA_RIG_OK);
    CHECK(pi >= 0);
    // the migrated asset bakes: a session from its build steps 30 frames of a swaying pose with finite outputs
    {
        MiyuraRigSession* s = nullptr;
        CHECK_EQ(miyura_rig_session_create_from_build(h, nullptr, nullptr, &s, &e), MIYURA_RIG_OK);
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof si;
        if (s) CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
        std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u);
        bool finite = s != nullptr && si.output_bone_count > 0u;
        for (int f = 0; s && f < 30; ++f) {
            std::vector<float> in = hu.rig.pose();
            for (size_t b = 0; b < hu.rig.names.size(); ++b) in[b * 16 + 3] += 0.2f * std::sin(0.3f * static_cast<float>(f));
            MiyuraRigStepOptions so;
            miyura_rig_step_options_default(&so);
            so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
            so.frame_index = static_cast<uint64_t>(f);
            so.dt_seconds = 1.0f / 30.0f;
            CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &e), MIYURA_RIG_OK);
            for (float x : q) finite = finite && std::isfinite(x);
        }
        CHECK(finite);
        if (s) miyura_rig_session_destroy(s);
    }
    miyura_rig_destroy(h);
    miyura_rig_destroy(c);
}

TFW_MAIN()
