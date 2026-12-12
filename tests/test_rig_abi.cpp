// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig C ABI：句柄生命周期、载入的原子性、分组 / 预设 / 曲线 / 风入口、错误记录、结构体版本化。
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

static std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}
static std::string preset_dir() { return MIYURA_RIG_PRESET_DIR; }

static MiyuraRigError new_err() {
    MiyuraRigError e;
    std::memset(&e, 0xAB, sizeof e);  // 故意填脏，检查库是否整体写入
    e.struct_size = sizeof e;
    return e;
}

static MiyuraRigContext* make_loaded() {
    MiyuraRigContext* ctx = nullptr;
    CHECK(miyura_rig_create(&ctx) == MIYURA_RIG_OK);
    std::string r = read_file(preset_dir() + "/naming_rules.json");
    std::string p = read_file(preset_dir() + "/default_presets.json");
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_load_rules(ctx, r.data(), r.size(), &e) == MIYURA_RIG_OK);
    CHECK(e.code == 0 && e.path[0] == '\0' && e.line == 0 && e.object_index == -1 && e.frame_index == -1);
    CHECK(miyura_rig_load_presets(ctx, p.data(), p.size(), &e) == MIYURA_RIG_OK);
    return ctx;
}

TEST(layout_and_version) {
    MiyuraRigVersionInfo v;
    std::memset(&v, 0, sizeof v);
    CHECK(miyura_rig_query_version(&v) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    v.struct_size = sizeof v;
    CHECK(miyura_rig_query_version(&v) == MIYURA_RIG_OK);
    CHECK(v.abi_major == 1 && v.abi_minor == 5 && v.build_id && v.build_id[0]);
    v.struct_size = sizeof v + 16;  // 更大的（未来版本）调用方结构体可接受
    CHECK(miyura_rig_query_version(&v) == MIYURA_RIG_OK);
    CHECK(miyura_rig_query_version(nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
}

TEST(lifecycle_and_null_handling) {
    CHECK(miyura_rig_create(nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_destroy(nullptr) == MIYURA_RIG_OK);
    MiyuraRigContext* a = nullptr;
    MiyuraRigContext* b = nullptr;
    CHECK(miyura_rig_create(&a) == MIYURA_RIG_OK && a);
    CHECK(miyura_rig_create(&b) == MIYURA_RIG_OK && b && a != b);
    MiyuraRigCounts c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sizeof c;
    CHECK(miyura_rig_query_counts(a, &c) == MIYURA_RIG_OK);
    CHECK(c.rule_count == 0 && c.preset_count == 0 && c.non_physical_count == 0);
    CHECK(miyura_rig_query_counts(nullptr, &c) == MIYURA_RIG_ERR_NULL_POINTER);
    c.struct_size = 4;
    CHECK(miyura_rig_query_counts(a, &c) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_load_rules(nullptr, "{}", 2, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_load_rules(a, nullptr, 5, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigError e = new_err();
    e.struct_size = 8;
    CHECK(miyura_rig_load_rules(a, "{}", 2, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK(miyura_rig_load_rules(a, "{}", 2, nullptr) == MIYURA_RIG_ERR_SCHEMA);  // err 可为 NULL
    CHECK(miyura_rig_load_rules(a, nullptr, 0, nullptr) == MIYURA_RIG_ERR_JSON_SYNTAX);  // 空文档
    CHECK(miyura_rig_destroy(a) == MIYURA_RIG_OK);
    CHECK(miyura_rig_destroy(b) == MIYURA_RIG_OK);
}

TEST(load_is_atomic_on_failure) {
    MiyuraRigContext* ctx = make_loaded();
    MiyuraRigCounts before, after;
    std::memset(&before, 0, sizeof before);
    before.struct_size = sizeof before;
    after = before;
    CHECK(miyura_rig_query_counts(ctx, &before) == MIYURA_RIG_OK);
    CHECK(before.rule_count > 0 && before.preset_count == 8);
    MiyuraRigError e = new_err();
    const char* bad_rules = "{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[],\"preset\":\"p\"}]}";
    CHECK(miyura_rig_load_rules(ctx, bad_rules, std::strlen(bad_rules), &e) == MIYURA_RIG_ERR_SCHEMA);
    CHECK(e.code == MIYURA_RIG_CODE_EMPTY_VALUE && std::string(e.path) == "/rules/0/patterns");
    CHECK(e.object_kind == MIYURA_RIG_OBJECT_RULE && e.object_index == 0);
    CHECK(e.line == 1 && e.column > 1 && e.message && e.message[0]);
    const char* bad_json = "{\"schema_version\":1,\n \"presets\": [,]}";
    CHECK(miyura_rig_load_presets(ctx, bad_json, std::strlen(bad_json), &e) == MIYURA_RIG_ERR_JSON_SYNTAX);
    CHECK(e.code == MIYURA_RIG_CODE_JSON_UNEXPECTED_CHARACTER && e.line == 2);
    CHECK(e.path_length == std::strlen(e.path) && std::string(e.path) == "/presets/0");
    CHECK(miyura_rig_query_counts(ctx, &after) == MIYURA_RIG_OK);
    CHECK(after.rule_count == before.rule_count && after.preset_count == before.preset_count &&
          after.non_physical_count == before.non_physical_count);
    // 成功载入后清零错误记录
    std::string p = read_file(preset_dir() + "/default_presets.json");
    CHECK(miyura_rig_load_presets(ctx, p.data(), p.size(), &e) == MIYURA_RIG_OK);
    CHECK(e.code == 0 && e.byte_offset == 0 && e.path[0] == '\0');
    miyura_rig_destroy(ctx);
}

TEST(status_mapping) {
    MiyuraRigContext* ctx = nullptr;
    CHECK(miyura_rig_create(&ctx) == MIYURA_RIG_OK);
    MiyuraRigError e = new_err();
    auto presets = [&](const std::string& s) { return miyura_rig_load_presets(ctx, s.data(), s.size(), &e); };
    CHECK(presets("{\"schema_version\":3,\"presets\":[]}") == MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    std::string x1 =
        "{\"schema_version\":1,\"presets\":[{\"name\":\"p\","
        "\"chain\":{\"gravity\":1,\"stiffness\":0.5,\"air_resistance\":0.1,\"wetness\":0,\"wind_coeff\":0.5,"
        "\"chain_friction\":0.2,\"move_cancel\":0,\"collision_mode\":1},"
        "\"nodes\":{\"collision_radius\":0.03,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-0.5,-0.5],"
        "\"hinge_max\":[0.5,0.5],\"directional_force_mag\":0,\"directional_force_scale\":1,\"gravity_scale\":2}}]}";
    // X1 已接入，nodes 下的旧写法直接生效（不再产生 NEEDS_EXTENSION）；越界值才报错
    CHECK(presets(x1) == MIYURA_RIG_OK);
    std::string x1_bad = x1;
    x1_bad.replace(x1_bad.find("\"gravity_scale\":2"), 17, "\"gravity_scale\":2000");
    CHECK(presets(x1_bad) == MIYURA_RIG_ERR_SCHEMA);
    CHECK(e.code == MIYURA_RIG_CODE_OUT_OF_RANGE && std::string(e.path) == "/presets/0/nodes/gravity_scale");
    CHECK(presets("{\"schema_version\":1,\"presets\":[1e99]}") == MIYURA_RIG_ERR_JSON_SYNTAX);
    CHECK(e.code == MIYURA_RIG_CODE_JSON_NUMBER_OUT_OF_RANGE);
    std::string deep(200, '[');
    CHECK(presets(deep) == MIYURA_RIG_ERR_JSON_SYNTAX && e.code == MIYURA_RIG_CODE_JSON_TOO_DEEP);
    // 长路径被截断，path_length 仍给出完整长度
    std::string key(400, 'k');
    CHECK(presets("{\"schema_version\":1,\"presets\":[],\"" + key + "\":1}") == MIYURA_RIG_ERR_SCHEMA);
    CHECK(e.path_length == key.size() + 1 && std::strlen(e.path) == sizeof(e.path) - 1);
    miyura_rig_destroy(ctx);
}

TEST(classify_default_rules) {
    MiyuraRigContext* ctx = make_loaded();
    MiyuraRigClassifyResult r;
    std::memset(&r, 0, sizeof r);
    r.struct_size = sizeof r;
    const std::string n = "b skirt l 01";
    CHECK(miyura_rig_classify_name(ctx, n.data(), n.size(), &r) == MIYURA_RIG_OK);
    CHECK(r.matched == 1 && r.rule_index >= 0 && r.side == MIYURA_RIG_SIDE_LEFT && r.token_count == 3);
    CHECK(r.pattern_kind == MIYURA_RIG_PATTERN_TOKEN && r.preset_index >= 0 && r.non_physical == 0);
    char buf[64];
    size_t need = 0;
    CHECK(miyura_rig_get_rule_text(ctx, static_cast<uint32_t>(r.rule_index), MIYURA_RIG_RULE_TEXT_NAME, 0, buf, sizeof buf, &need) == MIYURA_RIG_OK);
    CHECK(std::string(buf) == "skirt");
    CHECK(miyura_rig_get_rule_text(ctx, static_cast<uint32_t>(r.rule_index), MIYURA_RIG_RULE_TEXT_PATTERN,
                                   static_cast<uint32_t>(r.pattern_index), buf, sizeof buf, &need) == MIYURA_RIG_OK);
    CHECK(std::string(buf) == "tok:skirt");
    CHECK(miyura_rig_get_rule_text(ctx, static_cast<uint32_t>(r.rule_index), MIYURA_RIG_RULE_TEXT_PRESET, 0, buf, sizeof buf, &need) == MIYURA_RIG_OK);
    CHECK(std::string(buf) == "skirt");
    char pn[32];
    CHECK(miyura_rig_get_preset_text(ctx, static_cast<uint32_t>(r.preset_index), MIYURA_RIG_PRESET_TEXT_NAME, pn, sizeof pn, &need) == MIYURA_RIG_OK);
    CHECK(std::string(pn) == "skirt");

    // 未分组 + 非物理
    const std::string hips = "Hips";
    CHECK(miyura_rig_classify_name(ctx, hips.data(), hips.size(), &r) == MIYURA_RIG_OK);
    CHECK(r.matched == 0 && r.rule_index == -1 && r.pattern_index == -1 && r.preset_index == -1 && r.non_physical == 0);
    const std::string ik = "Leg_IK";
    CHECK(miyura_rig_classify_name(ctx, ik.data(), ik.size(), &r) == MIYURA_RIG_OK);
    CHECK(r.non_physical == 1 && r.non_physical_pattern >= 0);
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NON_PHYSICAL, static_cast<uint32_t>(r.non_physical_pattern), buf, sizeof buf, &need) == MIYURA_RIG_OK);
    CHECK(std::string(buf) == "tok:ik");
    // 非 UTF-8 不报错
    CHECK(miyura_rig_classify_name(ctx, "ab\xFF", 3, &r) == MIYURA_RIG_OK);
    // 参数检查
    CHECK(miyura_rig_classify_name(ctx, nullptr, 3, &r) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_classify_name(ctx, nullptr, 0, &r) == MIYURA_RIG_OK);
    r.struct_size = 4;
    CHECK(miyura_rig_classify_name(ctx, "a", 1, &r) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);

    // 规则指向的预设尚未载入时 preset_index = -1
    MiyuraRigContext* ctx2 = nullptr;
    CHECK(miyura_rig_create(&ctx2) == MIYURA_RIG_OK);
    std::string rtext = read_file(preset_dir() + "/naming_rules.json");
    CHECK(miyura_rig_load_rules(ctx2, rtext.data(), rtext.size(), nullptr) == MIYURA_RIG_OK);
    r.struct_size = sizeof r;
    CHECK(miyura_rig_classify_name(ctx2, n.data(), n.size(), &r) == MIYURA_RIG_OK);
    CHECK(r.matched == 1 && r.preset_index == -1);
    miyura_rig_destroy(ctx2);
    miyura_rig_destroy(ctx);
}

TEST(text_buffers_query_pattern) {
    MiyuraRigContext* ctx = make_loaded();
    size_t need = 0;
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK(need > 0);
    std::vector<char> buf(need + 1, 'x');
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, buf.data(), need, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);  // 不含结尾 NUL 的空间
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, buf.data(), buf.size(), &need) == MIYURA_RIG_OK);
    CHECK(std::strlen(buf.data()) == need);
    CHECK(miyura_rig_get_rule_text(ctx, 9999, MIYURA_RIG_RULE_TEXT_NAME, 0, buf.data(), buf.size(), &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_rule_text(ctx, 0, 99, 0, buf.data(), buf.size(), &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_PATTERN, 9999, buf.data(), buf.size(), &need) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(miyura_rig_get_rule_text(ctx, 0, MIYURA_RIG_RULE_TEXT_NAME, 0, buf.data(), buf.size(), nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigRuleInfo ri;
    std::memset(&ri, 0, sizeof ri);
    ri.struct_size = sizeof ri;
    CHECK(miyura_rig_get_rule_info(ctx, 0, &ri) == MIYURA_RIG_OK && ri.pattern_count > 0);
    CHECK(miyura_rig_get_rule_info(ctx, 9999, &ri) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // 预设备注含中文，长度按字节
    CHECK(miyura_rig_get_preset_text(ctx, 0, MIYURA_RIG_PRESET_TEXT_NOTE, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK(need > 10);
    miyura_rig_destroy(ctx);
}

TEST(preset_info_and_find) {
    MiyuraRigContext* ctx = make_loaded();
    int32_t idx = 7;
    CHECK(miyura_rig_find_preset(ctx, "skirt", 5, &idx) == MIYURA_RIG_OK && idx >= 0);
    CHECK(miyura_rig_find_preset(ctx, "skirt ", 6, &idx) == MIYURA_RIG_ERR_NOT_FOUND && idx == -1);
    CHECK(miyura_rig_find_preset(ctx, "ski", 3, &idx) == MIYURA_RIG_ERR_NOT_FOUND);
    CHECK(miyura_rig_find_preset(ctx, "skirt", 5, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_find_preset(ctx, "skirt", 5, &idx) == MIYURA_RIG_OK);
    MiyuraRigPresetInfo pi;
    std::memset(&pi, 0xCD, sizeof pi);
    pi.struct_size = sizeof pi;
    CHECK(miyura_rig_get_preset_info(ctx, static_cast<uint32_t>(idx), &pi) == MIYURA_RIG_OK);
    CHECK(pi.collision_mode <= 2 && pi.gravity >= 0.0f && pi.air_resistance >= 0.0f && pi.air_resistance <= 1.0f);
    CHECK(pi.has_wind == 1 && pi.wind.struct_size == sizeof(MiyuraRigWindParams) && pi.wind.sync <= 1.0f);
    CHECK(miyura_rig_get_preset_info(ctx, 9999, &pi) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    int32_t bi = -1;
    CHECK(miyura_rig_find_preset(ctx, "breast", 6, &bi) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_preset_info(ctx, static_cast<uint32_t>(bi), &pi) == MIYURA_RIG_OK && pi.has_wind == 0 && pi.wind.amplitude == 0.0f && pi.wind.sync == 1.0f);
    miyura_rig_destroy(ctx);
}

TEST(sample_curve_entry) {
    MiyuraRigContext* ctx = make_loaded();
    int32_t idx = -1;
    CHECK(miyura_rig_find_preset(ctx, "long_hair", 9, &idx) == MIYURA_RIG_OK);
    uint32_t pi = static_cast<uint32_t>(idx);
    float out[6];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_sample_curve(ctx, pi, MIYURA_RIG_CURVE_COLLISION_RADIUS, 6, nullptr, out, &e) == MIYURA_RIG_OK);
    CHECK(e.code == 0);
    CHECK(tfw::fbits(out[0]) == tfw::fbits(0.02f) && tfw::fbits(out[5]) == tfw::fbits(0.015f));
    for (int i = 1; i < 6; ++i) CHECK(out[i] <= out[i - 1]);
    // 弧长
    const float seg[5] = {0.1f, 0.1f, 0.1f, 0.1f, 0.1f};
    float out2[6];
    CHECK(miyura_rig_sample_curve(ctx, pi, MIYURA_RIG_CURVE_COLLISION_RADIUS, 6, seg, out2, &e) == MIYURA_RIG_OK);
    for (int i = 0; i < 6; ++i) CHECK(std::fabs(out[i] - out2[i]) < 1e-6f);
    const float zero[5] = {0, 0, 0, 0, 0};
    CHECK(miyura_rig_sample_curve(ctx, pi, 0, 6, zero, out2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_ZERO_ARC_LENGTH);
    CHECK(miyura_rig_sample_curve(ctx, pi, 0, 0, nullptr, out2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_NODE_COUNT);
    CHECK(miyura_rig_sample_curve(ctx, 9999, 0, 6, nullptr, out2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_INDEX);
    CHECK(miyura_rig_sample_curve(ctx, pi, 99, 6, nullptr, out2, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_CURVE_ID);
    CHECK(miyura_rig_sample_curve(ctx, pi, 0, 6, nullptr, nullptr, nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    // 每个曲线编号都可采样
    for (uint32_t c = 0; c < MIYURA_RIG_CURVE_COUNT; ++c)
        CHECK(miyura_rig_sample_curve(ctx, pi, c, 6, nullptr, out2, nullptr) == MIYURA_RIG_OK);
    miyura_rig_destroy(ctx);
}

TEST(sample_wind_entry_matches_vectors) {
    MiyuraRigWindParams wp;
    std::memset(&wp, 0, sizeof wp);
    wp.struct_size = sizeof wp;
    wp.seed = 42; wp.frequency = 0.1f; wp.amplitude = 2.0f; wp.sync = 0.5f;
    // 帧 0、1 各 2 条链，基础风 (1,0,-1)
    const float base[6] = {1, 0, -1, 1, 0, -1};
    float out[2 * 2 * 3];
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_sample_wind(&wp, base, 2, 0, 2, out, &e) == MIYURA_RIG_OK);
    // [帧][链][xyz]：(链0,帧0)、(链1,帧0)、(链0,帧1) 在 test_rig_wind 里有固定向量
    CHECK(tfw::fbits(out[0]) == 0x3e7feed0u && tfw::fbits(out[1]) == 0xbf5c1fdau && tfw::fbits(out[2]) == 0xbf8c9386u);
    CHECK(tfw::fbits(out[3]) == 0x402a66dcu && tfw::fbits(out[4]) == 0xbe7c5cc9u && tfw::fbits(out[5]) == 0x3ee54a4cu);
    CHECK(tfw::fbits(out[6]) == 0x3e7d5618u && tfw::fbits(out[7]) == 0xbf65d63eu && tfw::fbits(out[8]) == 0xbf87d4fcu);
    // 错误
    float keep[3] = {5, 5, 5};
    wp.sync = 2.0f;
    CHECK(miyura_rig_sample_wind(&wp, base, 1, 0, 1, keep, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(e.code == MIYURA_RIG_CODE_BAD_WIND_PARAM && keep[0] == 5.0f);
    wp.sync = 0.5f;
    CHECK(miyura_rig_sample_wind(nullptr, base, 1, 0, 1, keep, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_sample_wind(&wp, nullptr, 1, 0, 1, keep, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    wp.struct_size = 8;
    CHECK(miyura_rig_sample_wind(&wp, base, 1, 0, 1, keep, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

TEST(contexts_are_independent_across_threads) {
    std::string r = read_file(preset_dir() + "/naming_rules.json");
    std::string p = read_file(preset_dir() + "/default_presets.json");
    std::vector<int> results(4, 0);
    std::vector<std::thread> ts;
    for (int t = 0; t < 4; ++t)
        ts.emplace_back([&, t]() {
            MiyuraRigContext* ctx = nullptr;
            if (miyura_rig_create(&ctx) != MIYURA_RIG_OK) return;
            bool good = miyura_rig_load_rules(ctx, r.data(), r.size(), nullptr) == MIYURA_RIG_OK &&
                        miyura_rig_load_presets(ctx, p.data(), p.size(), nullptr) == MIYURA_RIG_OK;
            MiyuraRigClassifyResult cr;
            std::memset(&cr, 0, sizeof cr);
            cr.struct_size = sizeof cr;
            for (int i = 0; i < 200 && good; ++i)
                good = miyura_rig_classify_name(ctx, "Skirt_L_01", 10, &cr) == MIYURA_RIG_OK && cr.matched == 1;
            results[static_cast<size_t>(t)] = good ? 1 : 0;
            miyura_rig_destroy(ctx);
        });
    for (auto& t : ts) t.join();
    for (int v : results) CHECK(v == 1);
}

TFW_MAIN()
