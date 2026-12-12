// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.4 预设：逐字段校验（类型、范围、必填、未知字段、曲线、X1 预留字段）与默认预设文件。
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>

#include "json.h"
#include "preset.h"
#include "tfw.h"

using namespace miyura_rig;

static std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static bool load(const std::string& text, PresetSet& ps, Error& e) {
    json::Value doc;
    if (!json::parse(text.data(), text.size(), doc, e)) return false;
    return load_preset_set(doc, ps, e);
}

// 一份合法预设的 JSON 片段，测试里用字符串替换制造单点错误
static const char* kChain =
    "\"chain\":{\"gravity\":1.0,\"stiffness\":0.5,\"air_resistance\":0.1,\"wetness\":0.0,"
    "\"wind_coeff\":0.5,\"chain_friction\":0.2,\"move_cancel\":0.0,\"collision_mode\":1}";
static const char* kNodes =
    "\"nodes\":{\"collision_radius\":0.03,\"weight\":1.0,\"inertia_cancel\":0.1,"
    "\"hinge_min\":[-0.5,-0.5],\"hinge_max\":[0.5,0.5],"
    "\"directional_force_mag\":0.0,\"directional_force_scale\":1.0}";

static std::string doc_with(const std::string& chain, const std::string& nodes, const std::string& extra = "") {
    return "{\"schema_version\":1,\"presets\":[{\"name\":\"p\"," + chain + "," + nodes + extra + "}]}";
}
static std::string good() { return doc_with(kChain, kNodes); }

static std::string replace_once(std::string s, const std::string& from, const std::string& to) {
    size_t i = s.find(from);
    CHECK(i != std::string::npos);
    if (i != std::string::npos) s.replace(i, from.size(), to);
    return s;
}

static Error bad(const std::string& text) {
    PresetSet ps;
    Error e;
    bool r = load(text, ps, e);
    CHECK(!r);
    return e;
}

TEST(minimal_valid_preset) {
    PresetSet ps;
    Error e;
    CHECK(load(good(), ps, e));
    CHECK(ps.presets.size() == 1);
    const Preset& p = ps.presets[0];
    CHECK(p.name == "p" && p.note.empty() && !p.has_wind);
    CHECK(tfw::fbits(p.chain.gravity) == tfw::fbits(1.0f));
    CHECK(p.chain.collision_mode == 1);
    CHECK(p.curves[CURVE_COLLISION_RADIUS].is_constant);
    CHECK(tfw::fbits(p.curves[CURVE_HINGE_MIN_0].value) == tfw::fbits(-0.5f));
    CHECK(ps.find("p") == 0 && ps.find("q") == -1);
}

TEST(min_weight_constant_matches_s1_bit_pattern) {
    CHECK(tfw::fbits(kMinWeight) == 0x358637bdu);
}

TEST(top_level_errors) {
    Error e = bad("{\"presets\":[]}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/schema_version");
    e = bad("{\"schema_version\":2,\"presets\":[]}");
    CHECK(e.code == CODE_UNSUPPORTED_SCHEMA_VERSION && e.path == "/schema_version");
    e = bad("{\"schema_version\":1}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets");
    e = bad("{\"schema_version\":1,\"presets\":[],\"x\":0}");
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/x");
    e = bad("{\"schema_version\":1,\"presets\":[3]}");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0");
    e = bad("[1]");
    CHECK(e.code == CODE_TYPE_MISMATCH);
    PresetSet ps;
    CHECK(load("{\"schema_version\":1,\"presets\":[]}", ps, e));
    CHECK(ps.presets.empty());
}

TEST(preset_level_errors) {
    Error e = bad(replace_once(good(), "\"name\":\"p\"", "\"name\":\"\""));
    CHECK(e.code == CODE_EMPTY_VALUE && e.path == "/presets/0/name");
    e = bad(replace_once(good(), "\"name\":\"p\"", "\"name\":5"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/name");
    e = bad(replace_once(good(), "\"name\":\"p\",", ""));
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/name");
    e = bad(replace_once(good(), kChain, "\"zzz\":1"));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/zzz");
    e = bad(doc_with("\"zzz\":1", kNodes));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/zzz");
    e = bad("{\"schema_version\":1,\"presets\":[{\"name\":\"p\"," + std::string(kNodes) + "}]}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/chain");
    e = bad("{\"schema_version\":1,\"presets\":[{\"name\":\"p\"," + std::string(kChain) + "}]}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/nodes");
}

TEST(duplicate_preset_names) {
    std::string one = "{\"name\":\"p\"," + std::string(kChain) + "," + kNodes + "}";
    Error e = bad("{\"schema_version\":1,\"presets\":[" + one + "," + one + "]}");
    CHECK(e.code == CODE_DUPLICATE_NAME && e.path == "/presets/1/name" && e.object_index == 1 && e.object_kind == 3);
}

// 逐个链级字段：范围与类型
TEST(chain_field_ranges) {
    struct C { const char* key; const char* ok_val; const char* bad_val; };
    const C cs[] = {
        {"gravity", "0", "-0.1"}, {"stiffness", "0", "-1"}, {"wind_coeff", "0", "-0.001"},
        {"chain_friction", "0", "-5"}, {"air_resistance", "1", "1.01"}, {"air_resistance", "0", "-0.01"},
        {"wetness", "1", "2"},
    };
    for (const C& c : cs) {
        std::string key = std::string("\"") + c.key + "\":";
        // 取原值文本到下一个逗号或花括号
        size_t i = std::string(kChain).find(key);
        size_t j = std::string(kChain).find_first_of(",}", i);
        std::string orig = std::string(kChain).substr(i, j - i);
        std::string chain_ok = replace_once(kChain, orig, key + c.ok_val);
        PresetSet ps;
        Error e;
        CHECK(load(doc_with(chain_ok, kNodes), ps, e));
        std::string chain_bad = replace_once(kChain, orig, key + c.bad_val);
        e = bad(doc_with(chain_bad, kNodes));
        CHECK(e.code == CODE_OUT_OF_RANGE);
        CHECK(e.path == std::string("/presets/0/chain/") + c.key);
        std::string chain_str = replace_once(kChain, orig, key + "\"x\"");
        e = bad(doc_with(chain_str, kNodes));
        CHECK(e.code == CODE_TYPE_MISMATCH);
    }
}

TEST(chain_missing_fields) {
    const char* keys[] = {"gravity", "stiffness", "air_resistance", "wetness", "wind_coeff", "chain_friction", "move_cancel", "collision_mode"};
    for (const char* k : keys) {
        std::string chain = kChain;
        size_t i = chain.find(std::string("\"") + k + "\":");
        size_t j = chain.find_first_of(",}", i);
        chain.erase(i, j - i + (chain[j] == ',' ? 1 : 0));
        if (chain.back() == ',') chain.pop_back();
        std::string s = doc_with(chain, kNodes);
        size_t bad_comma = s.find(",}");
        if (bad_comma != std::string::npos) s.erase(bad_comma, 1);
        Error e = bad(s);
        CHECK(e.code == CODE_MISSING_REQUIRED);
        CHECK(e.path == std::string("/presets/0/chain/") + k);
    }
}

TEST(move_cancel_sentinel_and_collision_mode_enum) {
    PresetSet ps;
    Error e;
    CHECK(load(doc_with(replace_once(kChain, "\"move_cancel\":0.0", "\"move_cancel\":-1"), kNodes), ps, e));
    CHECK(tfw::fbits(ps.presets[0].chain.move_cancel) == tfw::fbits(-1.0f));
    CHECK(load(doc_with(replace_once(kChain, "\"move_cancel\":0.0", "\"move_cancel\":1"), kNodes), ps, e));
    e = bad(doc_with(replace_once(kChain, "\"move_cancel\":0.0", "\"move_cancel\":-0.5"), kNodes));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/chain/move_cancel");
    e = bad(doc_with(replace_once(kChain, "\"move_cancel\":0.0", "\"move_cancel\":1.5"), kNodes));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    for (int m = 0; m <= 2; ++m) {
        CHECK(load(doc_with(replace_once(kChain, "\"collision_mode\":1", "\"collision_mode\":" + std::to_string(m)), kNodes), ps, e));
        CHECK(ps.presets[0].chain.collision_mode == static_cast<uint32_t>(m));
    }
    e = bad(doc_with(replace_once(kChain, "\"collision_mode\":1", "\"collision_mode\":3"), kNodes));
    CHECK(e.code == CODE_BAD_ENUM && e.path == "/presets/0/chain/collision_mode");
    e = bad(doc_with(replace_once(kChain, "\"collision_mode\":1", "\"collision_mode\":-1"), kNodes));
    CHECK(e.code == CODE_BAD_ENUM);
    e = bad(doc_with(replace_once(kChain, "\"collision_mode\":1", "\"collision_mode\":1.0"), kNodes));
    CHECK(e.code == CODE_TYPE_MISMATCH);
    e = bad(doc_with(replace_once(kChain, "\"collision_mode\":1", "\"collision_mode\":true"), kNodes));
    CHECK(e.code == CODE_TYPE_MISMATCH);
}

TEST(node_curve_ranges) {
    PresetSet ps;
    Error e;
    auto with = [&](const char* field, const std::string& val) {
        std::string n = kNodes;
        size_t i = n.find(std::string("\"") + field + "\":");
        size_t j = n.find_first_of(",}", i);  // 只用于标量字段
        n.replace(i, j - i, std::string("\"") + field + "\":" + val);
        return doc_with(kChain, n);
    };
    CHECK(load(with("collision_radius", "0"), ps, e));
    e = bad(with("collision_radius", "-0.001"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/nodes/collision_radius");
    CHECK(load(with("weight", "0.000001"), ps, e));        // >= 1e-6f 位模式
    e = bad(with("weight", "0.0000009"));
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/nodes/weight");
    e = bad(with("weight", "0"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    CHECK(load(with("inertia_cancel", "1"), ps, e));
    e = bad(with("inertia_cancel", "1.0001"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    e = bad(with("inertia_cancel", "-0.1"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    CHECK(load(with("directional_force_mag", "-5"), ps, e));   // 只要求有限
    CHECK(load(with("directional_force_scale", "0"), ps, e));
    e = bad(with("directional_force_scale", "-1"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    e = bad(with("weight", "null"));
    CHECK(e.code == CODE_TYPE_MISMATCH);
    // 缺少曲线
    std::string n = replace_once(kNodes, "\"weight\":1.0,", "");
    e = bad(doc_with(kChain, n));
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/nodes/weight");
    e = bad(doc_with(kChain, replace_once(kNodes, "\"inertia_cancel\"", "\"inertia\"")));
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/nodes/inertia");
}

TEST(piecewise_curve_parsing_and_errors) {
    PresetSet ps;
    Error e;
    auto with_radius = [&](const std::string& v) {
        return doc_with(kChain, replace_once(kNodes, "\"collision_radius\":0.03", "\"collision_radius\":" + v));
    };
    CHECK(load(with_radius("{\"keys\":[[0,0.01],[0.5,0.03],[1,0.02]]}"), ps, e));
    const Curve& c = ps.presets[0].curves[CURVE_COLLISION_RADIUS];
    CHECK(!c.is_constant && c.keys.size() == 3);
    CHECK(tfw::fbits(c.keys[1].t) == tfw::fbits(0.5f) && tfw::fbits(c.keys[1].v) == tfw::fbits(0.03f));
    e = bad(with_radius("{\"keys\":[[0,0.01]]}"));                       // 少于 2 个点
    CHECK(e.code == CODE_BAD_CURVE && e.path == "/presets/0/nodes/collision_radius/keys");
    e = bad(with_radius("{\"keys\":[[0,0.01],[0,0.02]]}"));              // t 不严格升序
    CHECK(e.code == CODE_BAD_CURVE && e.path == "/presets/0/nodes/collision_radius/keys/1/0");
    e = bad(with_radius("{\"keys\":[[0.5,0.01],[0.2,0.02]]}"));
    CHECK(e.code == CODE_BAD_CURVE);
    e = bad(with_radius("{\"keys\":[[0,0.01],[1.5,0.02]]}"));            // t 越界
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/nodes/collision_radius/keys/1/0");
    e = bad(with_radius("{\"keys\":[[-0.1,0.01],[1,0.02]]}"));
    CHECK(e.code == CODE_OUT_OF_RANGE);
    e = bad(with_radius("{\"keys\":[[0,0.01],[1,-0.02]]}"));             // 值越界按字段范围
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/nodes/collision_radius/keys/1/1");
    e = bad(with_radius("{\"keys\":[[0,0.01,5],[1,0.02]]}"));
    CHECK(e.code == CODE_BAD_CURVE);
    e = bad(with_radius("{\"keys\":[0,1]}"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/nodes/collision_radius/keys/0");
    e = bad(with_radius("{\"keyz\":[]}"));
    CHECK(e.code == CODE_UNKNOWN_FIELD);
    e = bad(with_radius("{}"));
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/nodes/collision_radius/keys");
    e = bad(with_radius("[0.1]"));
    CHECK(e.code == CODE_TYPE_MISMATCH);
    e = bad(with_radius("\"0.1\""));
    CHECK(e.code == CODE_TYPE_MISMATCH);
    // 过多关键点
    std::string many = "{\"keys\":[";
    for (int i = 0; i < 65; ++i) many += (i ? "," : "") + std::string("[") + std::to_string(i / 100.0) + ",0.01]";
    many += "]}";
    e = bad(with_radius(many));
    CHECK(e.code == CODE_BAD_CURVE);
}

TEST(hinge_pairs) {
    PresetSet ps;
    Error e;
    e = bad(doc_with(kChain, replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":[-0.5]")));
    CHECK(e.code == CODE_BAD_CURVE && e.path == "/presets/0/nodes/hinge_min");
    e = bad(doc_with(kChain, replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":-0.5")));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/nodes/hinge_min");
    // min > max（常数）
    e = bad(doc_with(kChain, replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":[-0.5,0.6]")));
    CHECK(e.code == CODE_HINGE_ORDER && e.path == "/presets/0/nodes/hinge_min/1");
    // 曲线形式：min 在某点越过 max
    std::string n = replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":[{\"keys\":[[0,-0.5],[1,0.7]]},-0.5]");
    e = bad(doc_with(kChain, n));
    CHECK(e.code == CODE_HINGE_ORDER && e.path == "/presets/0/nodes/hinge_min/0");
    n = replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":[{\"keys\":[[0,-0.5],[1,0.4]]},-0.5]");
    CHECK(load(doc_with(kChain, n), ps, e));
    // min == max 允许
    n = replace_once(replace_once(kNodes, "\"hinge_min\":[-0.5,-0.5]", "\"hinge_min\":[0.1,0.1]"), "\"hinge_max\":[0.5,0.5]", "\"hinge_max\":[0.1,0.1]");
    CHECK(load(doc_with(kChain, n), ps, e));
    CHECK(ps.presets[0].curves[CURVE_HINGE_MAX_1].value == 0.1f);
}

TEST(x1_legacy_nodes_fields) {
    // nodes 下的旧写法等价于 extensions.x1；值域 [+0, 1000]，拒收 -0 与越界；不再产生 CODE_NEEDS_X1_EXTENSION
    PresetSet ps;
    Error e;
    for (const char* f : {"stiffness_scale", "damping_scale", "gravity_scale"}) {
        std::string add = std::string(",\"") + f + "\":";
        auto with = [&](const std::string& v) { return doc_with(kChain, std::string(kNodes).substr(0, strlen(kNodes) - 1) + add + v + "}"); };
        CHECK(load(with("1"), ps, e));
        CHECK(load(with("{\"keys\":[[0,1],[1,1.0]]}"), ps, e));
        CHECK(load(with("0.5"), ps, e));  // 以前是 CODE_NEEDS_X1_EXTENSION
        CHECK(ps.presets[0].ext[0].present && ps.presets[0].ext[0].fields.size() == 3);
        CHECK(load(with("{\"keys\":[[0,1],[1,1000]]}"), ps, e));
        CHECK(load(with("0"), ps, e));
        e = bad(with("1000.5"));
        CHECK(e.code == CODE_OUT_OF_RANGE && e.path == std::string("/presets/0/nodes/") + f);
        e = bad(with("-0.0"));
        CHECK(e.code == CODE_OUT_OF_RANGE);
        e = bad(with("-0.1"));
        CHECK(e.code == CODE_OUT_OF_RANGE);
        e = bad(with("{\"keys\":[[0,1],[1,1001]]}"));
        CHECK(e.code == CODE_OUT_OF_RANGE && e.path == std::string("/presets/0/nodes/") + f + "/keys/1/1");
        e = bad(with("\"x\""));
        CHECK(e.code == CODE_TYPE_MISMATCH);
    }
}

TEST(wind_and_note_fields) {
    PresetSet ps;
    Error e;
    std::string wind = ",\"wind\":{\"seed\":18446744073709551615,\"frequency\":0.1,\"amplitude\":2,\"sync\":0.5},\"note\":\"hi\"";
    CHECK(load(doc_with(kChain, kNodes, wind), ps, e));
    CHECK(ps.presets[0].has_wind && ps.presets[0].wind.seed == UINT64_MAX);
    CHECK(ps.presets[0].note == "hi");
    CHECK(tfw::fbits(ps.presets[0].wind.sync) == tfw::fbits(0.5f));
    auto badwind = [&](const std::string& w) { return bad(doc_with(kChain, kNodes, ",\"wind\":" + w)); };
    e = badwind("{\"seed\":-1,\"frequency\":0.1,\"amplitude\":2,\"sync\":0.5}");
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/wind/seed");
    e = badwind("{\"seed\":1.5,\"frequency\":0.1,\"amplitude\":2,\"sync\":0.5}");
    CHECK(e.code == CODE_TYPE_MISMATCH);
    e = badwind("{\"seed\":18446744073709551616,\"frequency\":0.1,\"amplitude\":2,\"sync\":0.5}");
    CHECK(e.code == CODE_OUT_OF_RANGE);
    e = badwind("{\"seed\":1,\"frequency\":-0.1,\"amplitude\":2,\"sync\":0.5}");
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/wind/frequency");
    e = badwind("{\"seed\":1,\"frequency\":0.1,\"amplitude\":-2,\"sync\":0.5}");
    CHECK(e.code == CODE_OUT_OF_RANGE);
    e = badwind("{\"seed\":1,\"frequency\":0.1,\"amplitude\":2,\"sync\":1.5}");
    CHECK(e.code == CODE_OUT_OF_RANGE && e.path == "/presets/0/wind/sync");
    e = badwind("{\"seed\":1,\"frequency\":0.1,\"amplitude\":2}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/presets/0/wind/sync");
    e = badwind("{\"seed\":1,\"frequency\":0.1,\"amplitude\":2,\"sync\":1,\"q\":1}");
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/presets/0/wind/q");
    e = bad(doc_with(kChain, kNodes, ",\"note\":5"));
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/presets/0/note");
}

TEST(failed_load_leaves_output_empty) {
    PresetSet ps;
    Error e;
    CHECK(!load(replace_once(good(), "\"gravity\":1.0", "\"gravity\":-1"), ps, e));
    CHECK(ps.presets.empty());
}

// ---- 默认预设文件 -----------------------------------------------------------------------------
TEST(default_presets_load_and_sample) {
    std::string text = read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json");
    CHECK(!text.empty());
    PresetSet ps;
    Error e;
    CHECK(load(text, ps, e));
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "ribbon", "stiff_accessory"};
    for (const char* n : names) {
        int32_t i = ps.find(n);
        CHECK(i >= 0);
        if (i < 0) continue;
        const Preset& p = ps.presets[static_cast<size_t>(i)];
        CHECK(p.note.find("\xE5\x88\x9D\xE5\xA7\x8B\xE5\x80\xBC\xEF\xBC\x8C\xE5\xBE\x85\xE7\xBE\x8E\xE6\x9C\xAF\xE8\xB0\x83\xE6\xA0\xA1") == 0);  // 初始值，待美术调校
        // 每条曲线都能按 8 个节点采样，值满足 S1 范围
        for (uint32_t c = 0; c < CURVE_COUNT; ++c) {
            float out[8];
            Error e2;
            CHECK(sample_curve(p.curves[c], 8, nullptr, out, e2));
            for (float v : out) {
                CHECK(std::isfinite(v));
                if (c == CURVE_WEIGHT) CHECK(v >= kMinWeight);
                if (c == CURVE_INERTIA_CANCEL) CHECK(v >= 0.0f && v <= 1.0f);
                if (c == CURVE_COLLISION_RADIUS || c == CURVE_DIRECTIONAL_FORCE_SCALE) CHECK(v >= 0.0f);
            }
        }
    }
    CHECK(ps.presets.size() == 8);
    // 稀疏骨段缩放：长发 / 马尾 / 丝带带 ref_seg_length，其余不带；硬饰品不配刚度曲线与曲率缩放
    for (const char* n : names) {
        const Preset& p = ps.presets[static_cast<size_t>(ps.find(n))];
        const bool scaled = std::strcmp(n, "long_hair") == 0 || std::strcmp(n, "ponytail") == 0 || std::strcmp(n, "ribbon") == 0;
        CHECK(p.stiffness_profile.present == scaled);
        CHECK(tfw::fbits(p.stiffness_profile.ref_seg_length) == tfw::fbits(scaled ? 0.09f : 0.0f));
        if (scaled) {
            CHECK(tfw::fbits(p.curves[CURVE_HINGE_MAX_0].value) == tfw::fbits(0.145f));
            CHECK(tfw::fbits(p.hinge_curvature.max_halfwidth) == tfw::fbits(0.45f));
            CHECK(tfw::fbits(p.hinge_curvature.curl_protect.max_halfwidth) == tfw::fbits(0.22f) || !p.hinge_curvature.curl_protect.present);
            CHECK(tfw::fbits(p.hinge_curvature.node_cap) == tfw::fbits(0.6f));
        }
    }
    const Preset& sa = ps.presets[static_cast<size_t>(ps.find("stiff_accessory"))];
    CHECK(sa.label == "\xE7\xA1\xAC\xE9\xA5\xB0\xE5\x93\x81");  // 硬饰品
    CHECK(!sa.stiffness_profile.present && !sa.hinge_curvature.present);
    CHECK(tfw::fbits(sa.chain.stiffness) == tfw::fbits(0.35f) && tfw::fbits(sa.chain.gravity) == tfw::fbits(0.0005f));
    CHECK(tfw::fbits(sa.curves[CURVE_HINGE_MIN_0].value) == tfw::fbits(-0.15f));
}

// stiffness_profile.ref_seg_length：缺省 0（关闭，导出不写）、解析、拒负值 / 非有限、导出往返逐位一致
TEST(stiffness_profile_ref_seg_length) {
    const std::string sp0 = ",\"stiffness_profile\":{\"k_root\":0.5,\"k_mid\":0.05,\"k_curl\":0.2,\"curl_lo\":0.26,\"curl_hi\":0.49}";
    const std::string sp1 = ",\"stiffness_profile\":{\"k_root\":0.5,\"k_mid\":0.05,\"k_curl\":0.2,\"curl_lo\":0.26,\"curl_hi\":0.49,\"ref_seg_length\":0.065}";
    PresetSet a, b;
    Error e;
    CHECK(load(doc_with(kChain, kNodes, sp0), a, e));
    if (a.presets.empty()) {
        std::fprintf(stderr, "load error code %u path %s\n", e.code, e.path.c_str());
        return;
    }
    CHECK(a.presets[0].stiffness_profile.present && tfw::fbits(a.presets[0].stiffness_profile.ref_seg_length) == tfw::fbits(0.0f));
    std::string ja, jb;
    export_preset_set(a, ja);
    CHECK(ja.find("ref_seg_length") == std::string::npos);  // 缺省不导出，旧导出逐字节兼容
    CHECK(load(doc_with(kChain, kNodes, sp1), b, e));
    CHECK(tfw::fbits(b.presets[0].stiffness_profile.ref_seg_length) == tfw::fbits(0.065f));
    export_preset_set(b, jb);
    CHECK(jb.find("\"curl_hi\":0.49,\"ref_seg_length\":0.065}") != std::string::npos);
    PresetSet c;
    std::string jc;
    CHECK(load(jb, c, e));
    export_preset_set(c, jc);
    CHECK(jc == jb && tfw::fbits(c.presets[0].stiffness_profile.ref_seg_length) == tfw::fbits(0.065f));
    // 显式 0 与缺省等价（导出不写）
    PresetSet z;
    CHECK(load(doc_with(kChain, kNodes, replace_once(sp1, "0.065", "0")), z, e));
    std::string jz;
    export_preset_set(z, jz);
    CHECK(jz == ja);
    // 非法：负值
    const Error en = bad(doc_with(kChain, kNodes, replace_once(sp1, "0.065", "-0.01")));
    CHECK(en.path.find("ref_seg_length") != std::string::npos);
    // 非法：类型
    bad(doc_with(kChain, kNodes, replace_once(sp1, "0.065", "\"x\"")));
}

TFW_MAIN()
