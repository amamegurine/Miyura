// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// S8A 文档种类分派、预设库、命名规则表与匹配；Unicode 15.1.0 C+S 折叠抽查；
// glob 病态输入性能与参考实现对照。
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "casefold.h"
#include "documents.h"
#include "miyura/miyura_field_codes.h"
#include "rigext.h"
#include "tfw.h"

using namespace miyura_rig;

// ---------------------------------------------------------------- 工具

static bool parse_text(const std::string& t, json::Value& v) {
    Error e;
    return parse_document_text(t.data(), t.size(), v, e);
}

// 预设库：返回 0 = 成功，否则错误码
static uint32_t pload(const std::string& text, PresetLibrary* lib = nullptr,
                      const PresetLoadOptions& opt = PresetLoadOptions()) {
    json::Value v;
    if (!parse_text(text, v)) return 1;  // 语法错误；本文件里的预设测试文本均应为合法 JSON
    PresetLibrary tmp;
    Error e;
    bool ok = load_preset_library(v, lib ? *lib : tmp, e, opt);
    return ok ? 0 : e.code;
}

static uint32_t nload(const std::string& text, NameRuleTable* tbl = nullptr) {
    json::Value v;
    if (!parse_text(text, v)) return 1;
    NameRuleTable tmp;
    Error e;
    bool ok = load_name_rules(v, tmp, e);
    if (ok && tbl) *tbl = tmp;
    return ok ? 0 : e.code;
}

static const char* kMeta =
    R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"lib.a","library_revision":1})";

static std::string pdoc(const std::string& presets, const std::string& enc = "decimal_shortest",
                        const std::string& extra = "", const std::string& meta = kMeta) {
    return std::string(R"({"schema":"miyura.preset/1",)") + meta + R"(,"float_encoding":")" + enc +
           R"(","presets":[)" + presets + "]" + extra + "}";
}

static std::string chain_preset(const std::string& params, const std::string& id = "p1") {
    return R"({"id":")" + id + R"(","scope":"chain","params":{)" + params + "}}";
}
static std::string node_preset(const std::string& params, const std::string& id = "n1") {
    return R"({"id":")" + id + R"(","scope":"node","params":{)" + params + "}}";
}

static const char* kNRMeta =
    R"("metadata":{"created_abi":{"major":1,"minor":0},"format_revision":1,"table_id":"t.1","table_revision":3})";

static std::string ndoc(const std::string& rules, const std::string& extra = "") {
    return std::string(R"({"schema":"miyura.namerules/1",)") + kNRMeta + R"(,"rules":[)" + rules + "]" + extra + "}";
}
static std::string rule(const std::string& id, const std::string& pattern_json, const std::string& kind,
                        const std::string& group = "g", const std::string& extra = "") {
    return R"({"id":")" + id + R"(","pattern":)" + pattern_json + R"(,"pattern_kind":")" + kind +
           R"(","group":")" + group + "\"" + (extra.empty() ? "" : "," + extra) + "}";
}
static std::string q(const std::string& s) { return "\"" + s + "\""; }

static std::vector<uint32_t> cps_of(const char* utf8) {
    std::vector<uint32_t> v;
    decode_scalars(utf8, v);
    return v;
}

// 假扩展表：id 7 version 1 —— uint 标量 iteration_count，float 标量 stiffness（>=0），float[3] normal
static ExtensionTable fake_ext() {
    ExtensionTable t;
    ExtensionSpec s;
    s.extension_id = 7;
    s.version = 1;
    ExtensionField a;
    a.name = "iteration_count";
    a.type = ParamType::Uint32;
    ExtensionField b;
    b.name = "stiffness";
    b.type = ParamType::Float;
    b.has_min = true;
    b.min = 0.0f;
    ExtensionField c;
    c.name = "normal";
    c.type = ParamType::FloatVec;
    c.count = 3;
    s.fields = {a, b, c};
    t.specs.push_back(s);
    return t;
}

static std::string ext_preset(const std::string& params, const std::string& ext =
                                  R"("extension":{"extension_id":7,"version":1})") {
    return R"({"id":"e1","scope":"extension",)" + ext + R"(,"params":{)" + params + "}}";
}

// ---------------------------------------------------------------- 种类分派

TEST(c8a1_three_kinds_classify) {
    DocKind k;
    Error e;
    json::Value v;
    CHECK(parse_text(R"({"schema":"miyura.asset/1"})", v));
    CHECK(classify_document(v, k, e) && k == DocKind::Asset);
    CHECK(parse_text(R"({"schema":"miyura.preset/1"})", v));
    CHECK(classify_document(v, k, e) && k == DocKind::Preset);
    CHECK(parse_text(R"({"schema":"miyura.namerules/1"})", v));
    CHECK(classify_document(v, k, e) && k == DocKind::NameRules);
}

TEST(c8a1_unknown_or_missing_schema_rejected) {
    DocKind k;
    Error e;
    json::Value v;
    const char* bad[] = {R"({"schema":"miyura.asset/2"})", R"({"schema":"miyura.preset/2"})",
                         R"({"schema":"miyura.presets/1"})", R"({"schema":"miyura.naming_rules/1"})",
                         R"({"schema":"foo"})", R"({"schema":""})", R"({"schema":"Miyura.asset/1"})"};
    for (const char* t : bad) {
        CHECK(parse_text(t, v));
        CHECK(!classify_document(v, k, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(DOC_UNKNOWN_SCHEMA));
    }
    CHECK(parse_text(R"({"metadata":{}})", v));
    CHECK(!classify_document(v, k, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK(parse_text(R"({"schema":1})", v));
    CHECK(!classify_document(v, k, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK(parse_text(R"([1])", v));
    CHECK(!classify_document(v, k, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_TYPE_MISMATCH));
}

TEST(c8a1_kind_mismatch_is_dedicated_error) {
    json::Value v;
    Error e;
    PresetLibrary lib;
    NameRuleTable tbl;
    AssetDocument ad;
    // 预设库交给角色资产加载器
    CHECK(parse_text(pdoc(""), v));
    CHECK(!load_asset_document(v, ad, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_KIND_MISMATCH));
    // 命名规则表交给预设库加载器
    CHECK(parse_text(ndoc(""), v));
    CHECK(!load_preset_library(v, lib, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_KIND_MISMATCH));
    // 预设库交给命名规则加载器
    CHECK(parse_text(pdoc(""), v));
    CHECK(!load_name_rules(v, tbl, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_KIND_MISMATCH));
    // 角色资产交给预设库 / 命名规则加载器
    CHECK(parse_text(R"({"schema":"miyura.asset/1"})", v));
    CHECK(!load_preset_library(v, lib, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_KIND_MISMATCH));
    CHECK(!load_name_rules(v, tbl, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_KIND_MISMATCH));
    // 种类不符不会因键集恰好合法而被接受：失败时输出为空
    CHECK(lib.presets.empty() && tbl.rules.empty());
}

TEST(c8a1_asset_dispatch_reaches_envelope) {
    json::Value v;
    Error e;
    AssetDocument ad;
    // 角色资产分派后进入信封解析：只有 schema 键时缺少其余必填键（不再是占位符）
    CHECK(parse_text(R"({"schema":"miyura.asset/1"})", v));
    CHECK(!load_asset_document(v, ad, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK(parse_text(R"({"schema":"miyura.asset/2"})", v));
    CHECK(!load_asset_document(v, ad, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_UNKNOWN_SCHEMA));
}

TEST(c8a1_bom_rejected) {
    std::string t = "\xEF\xBB\xBF" + pdoc("");
    json::Value v;
    Error e;
    CHECK(!parse_document_text(t.data(), t.size(), v, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_BOM_NOT_ALLOWED));
    std::string ok = pdoc("");
    CHECK(parse_document_text(ok.data(), ok.size(), v, e));
}

TEST(c8a1_duplicate_key_rejected_by_parser) {
    std::string t = R"({"schema":"miyura.preset/1","schema":"miyura.preset/1"})";
    json::Value v;
    Error e;
    CHECK(!parse_document_text(t.data(), t.size(), v, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
}

// ---------------------------------------------------------------- 预设库

TEST(c8a2_minimal_valid_and_empty) {
    PresetLibrary lib;
    CHECK_EQ(pload(pdoc(""), &lib), 0u);
    CHECK(lib.presets.empty());
    CHECK(lib.library_id == "lib.a");
    CHECK_EQ(lib.library_revision, 1u);
    CHECK_EQ(lib.abi_major, 1u);
    CHECK_EQ(lib.abi_minor, 1u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":0.5,"stiffness":2)")), &lib), 0u);
    CHECK_EQ(lib.presets.size(), static_cast<size_t>(1));
    CHECK(lib.presets[0].scope == PresetScope::Chain);
    CHECK(lib.find("p1") == 0 && lib.find("zz") == -1);
}

TEST(c8a2_unknown_keys_rejected_at_every_level) {
    const uint32_t U = CODE_UNKNOWN_FIELD;
    CHECK_EQ(pload(pdoc("", "decimal_shortest", R"(,"foo":1)")), U);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"a","library_revision":1,"x":1})")),
             U);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1,"patch":0},"format_revision":1,"library_id":"a","library_revision":1})")),
             U);
    CHECK_EQ(pload(pdoc(R"({"id":"a","scope":"chain","params":{"gravity":1},"note":"x"})")), U);
    // metadata 里常见写错的键：table_id 属于命名规则表
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"a","library_revision":1,"table_id":"a"})")),
             U);
    ExtensionTable et = fake_ext();
    PresetLoadOptions opt;
    opt.extensions = &et;
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":7,"version":1,"x":1})")),
                   nullptr, opt),
             U);
}

TEST(c8a2_free_key_objects_accepted) {
    std::string meta =
        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"a","library_revision":2,"import_provenance":{"tool":{"x":[1,2,{"y":null}]}}})";
    std::string p = R"({"id":"a","scope":"chain","params":{"gravity":1},"display":{"name":"x","tags":[1,2],"n":{"k":true}}})";
    CHECK_EQ(pload(pdoc(p, "decimal_shortest", R"(,"editor":{"a":{"b":[1]}},"user_data":{"z":1})", meta)), 0u);
    // 自由键位置必须是对象
    CHECK_EQ(pload(pdoc(p, "decimal_shortest", R"(,"editor":[1])")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(p, "decimal_shortest", R"(,"user_data":1)")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(R"({"id":"a","scope":"chain","params":{"gravity":1},"display":3})")),
             static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"a","library_revision":1,"import_provenance":5})")),
             static_cast<uint32_t>(CODE_TYPE_MISMATCH));
}

TEST(c8a2_required_keys_and_enums) {
    const uint32_t M = CODE_MISSING_REQUIRED;
    CHECK_EQ(pload(R"({"schema":"miyura.preset/1","float_encoding":"decimal_shortest","presets":[]})"), M);
    CHECK_EQ(pload(std::string(R"({"schema":"miyura.preset/1",)") + kMeta + R"(,"presets":[]})"), M);
    CHECK_EQ(pload(std::string(R"({"schema":"miyura.preset/1",)") + kMeta + R"(,"float_encoding":"decimal_shortest"})"), M);
    CHECK_EQ(pload(pdoc("", "binary32")), static_cast<uint32_t>(CODE_BAD_ENUM));
    CHECK_EQ(pload(pdoc(R"({"scope":"chain","params":{"gravity":1}})")), M);
    CHECK_EQ(pload(pdoc(R"({"id":"a","params":{"gravity":1}})")), M);
    CHECK_EQ(pload(pdoc(R"({"id":"a","scope":"chain"})")), M);
    CHECK_EQ(pload(pdoc(R"({"id":"a","scope":"bone","params":{"gravity":1}})")), static_cast<uint32_t>(CODE_BAD_ENUM));
    // metadata 必填键
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"format_revision":1,"library_id":"a","library_revision":1})")), M);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"library_id":"a","library_revision":1})")), M);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_revision":1})")), M);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1,"minor":1},"format_revision":1,"library_id":"a"})")), M);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "",
                        R"("metadata":{"created_abi":{"major":1},"format_revision":1,"library_id":"a","library_revision":1})")), M);
}

TEST(c8a2_metadata_domains) {
    auto md = [](const std::string& abi, const std::string& fr, const std::string& id, const std::string& rev) {
        return R"("metadata":{"created_abi":)" + abi + R"(,"format_revision":)" + fr + R"(,"library_id":)" + id +
               R"(,"library_revision":)" + rev + "}";
    };
    const std::string abi = R"({"major":1,"minor":1})";
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a"), "1"))), 0u);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(R"({"major":65535,"minor":65535})", "1", q("a"), "1"))), 0u);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(R"({"major":65536,"minor":0})", "1", q("a"), "1"))),
             static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(R"({"major":-1,"minor":0})", "1", q("a"), "1"))),
             static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(R"({"major":1.5,"minor":0})", "1", q("a"), "1"))),
             static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // format_revision：本版固定 1；超过加载器上限拒收
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "2", q("a"), "1"))),
             static_cast<uint32_t>(DOC_FORMAT_REVISION_TOO_NEW));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "0", q("a"), "1"))),
             static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    // library_id 字符集与长度
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("A"), "1"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q(""), "1"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q(std::string(64, 'a')), "1"))), 0u);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q(std::string(65, 'a')), "1"))),
             static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a/b"), "1"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a:b"), "1"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a._-9"), "1"))), 0u);
    // library_revision >= 1，uint32
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a"), "0"))), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a"), "4294967295"))), 0u);
    CHECK_EQ(pload(pdoc("", "decimal_shortest", "", md(abi, "1", q("a"), "4294967296"))), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
}

TEST(c8a2_preset_count_limits) {
    auto many = [](size_t n) {
        std::string s;
        for (size_t i = 0; i < n; ++i) {
            if (i) s += ",";
            s += chain_preset(R"("gravity":1)", "p" + std::to_string(i));
        }
        return s;
    };
    CHECK_EQ(pload(pdoc(many(4096))), 0u);
    CHECK_EQ(pload(pdoc(many(4097))), static_cast<uint32_t>(CODE_LIMIT_EXCEEDED));
}

TEST(c8a2_id_syntax_and_uniqueness) {
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", "A"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", ""))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", std::string(65, 'a')))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", std::string(64, 'a')))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", "a b"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", "a") + "," + chain_preset(R"("gravity":2)", "a"))),
             static_cast<uint32_t>(CODE_DUPLICATE_NAME));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)", "a") + "," + chain_preset(R"("gravity":2)", "b"))), 0u);
}

TEST(c8a2_params_whitelist_and_forbidden_keys) {
    const uint32_t U = CODE_UNKNOWN_FIELD;
    CHECK_EQ(pload(pdoc(chain_preset(""))), static_cast<uint32_t>(CODE_EMPTY_VALUE));
    // 拓扑字段名
    CHECK_EQ(pload(pdoc(chain_preset(R"("node_count":3)"))), U);
    CHECK_EQ(pload(pdoc(chain_preset(R"("compute_mode":1)"))), U);
    CHECK_EQ(pload(pdoc(node_preset(R"("companions":[])"))), U);
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"bone_id_a":1}})")), U);
    // 骨骼名 / 编号
    CHECK_EQ(pload(pdoc(chain_preset(R"("Hair_L":1)"))), U);
    CHECK_EQ(pload(pdoc(node_preset(R"("bone_id":3)"))), U);
    // 白名单外未知键，含大小写不同
    CHECK_EQ(pload(pdoc(chain_preset(R"("Gravity":1)"))), U);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1,"banana":2)"))), U);
    // 键属于另一个 scope
    CHECK_EQ(pload(pdoc(chain_preset(R"("weight":1)"))), U);
    CHECK_EQ(pload(pdoc(node_preset(R"("gravity":1)"))), U);
    // collider 只有 radius；point_a / point_b 排除
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"radius":0.1}})")), 0u);
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"radius":0.1,"point_a":[0,0,0]}})")), U);
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"point_b":[0,0,0]}})")), U);
    // 逐个接受全部白名单键
    CHECK_EQ(pload(pdoc(chain_preset(
                 R"("root_radius":0.1,"terminal_length":0.2,"local_root_offset":[0,0.1,0],"base_root_rotation":[0,0,0],)"
                 R"("init_root_rotation":[0,0,0],"directional_force_dir_local":[0,0,0],"gravity":0.01,"stiffness":1,)"
                 R"("wind_coeff":1,"chain_friction":0.5,"air_resistance":0.1,"wetness":0.2,"move_cancel":-1)"))),
             0u);
    CHECK_EQ(pload(pdoc(node_preset(
                 R"("rest_length":0.1,"collision_radius":0.02,"weight":1,"inertia_cancel":0.5,"rest_local_target":[0.1,0,0],)"
                 R"("directional_force_mag":0.3,"directional_force_scale":1,"hinge_min":[-1,-1],"hinge_max":[1,1],)"
                 R"("local_correction":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1])"))),
             0u);
}

TEST(c8a2_value_shapes) {
    const uint32_t L = DOC_BAD_ARRAY_LENGTH, T = CODE_TYPE_MISMATCH;
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":[0,0])"))), L);
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":[0,0,0,0])"))), L);
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":0)"))), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":[1])"))), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":true)"))), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"1")"))), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":null)"))), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":[0,"0",0])"))), T);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0,0,0])"))), L);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0])"))), L);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":0)"))), T);
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0])"))), L);
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0])"))), L);
}

TEST(c8a2_hinge_pair_check) {
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0.5,0],"hinge_max":[0.4,1])"))), static_cast<uint32_t>(CODE_HINGE_ORDER));
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0,0.5],"hinge_max":[1,0.4])"))), static_cast<uint32_t>(CODE_HINGE_ORDER));
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0.5,0.5],"hinge_max":[0.5,0.5])"))), 0u);
    // 只出现其一时不做成对校验
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[5,5])"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_max":[-5,-5])"))), 0u);
    // 键序无关
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_max":[0,0],"hinge_min":[1,0])"))), static_cast<uint32_t>(CODE_HINGE_ORDER));
}

TEST(c8a2_core_domains) {
    const uint32_t R = CODE_OUT_OF_RANGE;
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":-0.1)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("stiffness":-1)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("air_resistance":1.5)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("wetness":-0.5)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-0.5)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":1.5)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-1)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":0.25)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0.5,0,0])"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[1,0,0])"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0,0,0])"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("weight":0)"))), R);
    CHECK_EQ(pload(pdoc(node_preset(R"("weight":0.0000001)"))), R);
    CHECK_EQ(pload(pdoc(node_preset(R"("weight":0.000001)"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("inertia_cancel":1.01)"))), R);
    CHECK_EQ(pload(pdoc(node_preset(R"("collision_radius":-0.01)"))), R);
    CHECK_EQ(pload(pdoc(node_preset(R"("directional_force_scale":-1)"))), R);
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"radius":-1}})")), R);
    // 非有限数在 JSON 层就拒收（解析器）
    json::Value v;
    CHECK(!parse_text(pdoc(chain_preset(R"("gravity":1e999)")), v));
}

TEST(c8a2_float_roundtrip_decimal_and_hex) {
    PresetLibrary a, b;
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":0.1,"stiffness":3.4028235e38)")), &a), 0u);
    CHECK_BITS(a.presets[0].find("gravity")->value.f[0], tfw::ffrom(0x3dcccccdu));
    CHECK_BITS(a.presets[0].find("stiffness")->value.f[0], tfw::ffrom(0x7f7fffffu));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1.99999ap-4","stiffness":"0x1.fffffep+127")"), "hex_f32"), &b), 0u);
    CHECK(b.float_encoding == FloatEncoding::HexF32);
    CHECK_BITS(b.presets[0].find("gravity")->value.f[0], tfw::ffrom(0x3dcccccdu));
    CHECK_BITS(b.presets[0].find("stiffness")->value.f[0], tfw::ffrom(0x7f7fffffu));
    // 三维向量与矩阵分量在 hex 下也是字符串
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":["0x1p+0","-0x1p-1","0x0p+0"])"), "hex_f32"), &b), 0u);
    CHECK_BITS(b.presets[0].find("local_root_offset")->value.f[1], -0.5f);
    // 编码与内容不一致
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":0.5)"), "hex_f32")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1p-1")"), "decimal_shortest")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"3f800000")"), "hex_f32")), static_cast<uint32_t>(DOC_BAD_HEX_FLOAT));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1.000001p+0")"), "hex_f32")), static_cast<uint32_t>(DOC_BAD_HEX_FLOAT));
}

TEST(c8a2_hex_f32_parser) {
    float f = 0.0f;
    CHECK(parse_hex_f32("0x1p+0", f) && f == 1.0f);
    CHECK(parse_hex_f32("0x1.fffffep+127", f) && tfw::fbits(f) == 0x7f7fffffu);
    CHECK(parse_hex_f32("0x1p-126", f) && tfw::fbits(f) == 0x00800000u);
    CHECK(parse_hex_f32("0x1p-149", f) && tfw::fbits(f) == 0x00000001u);
    CHECK(parse_hex_f32("0x0.000002p-126", f) && tfw::fbits(f) == 0x00000001u);
    CHECK(parse_hex_f32("0x0p+0", f) && tfw::fbits(f) == 0u);
    CHECK(parse_hex_f32("-0x0p+0", f) && tfw::fbits(f) == 0x80000000u);
    CHECK(parse_hex_f32("0x0.0000000000000p+0", f) && tfw::fbits(f) == 0u);
    CHECK(parse_hex_f32("0x1.8000000000000p+1", f) && f == 3.0f);
    CHECK(parse_hex_f32("0x1.Fp+0", f) && f == 1.9375f);  // 十六进制数字大小写皆可
    CHECK(!parse_hex_f32("0X1P+0", f));                    // "0x" 与 "p" 必须小写
    CHECK(!parse_hex_f32("0X1p+0", f));
    CHECK(!parse_hex_f32("0x1P+0", f));
    CHECK(parse_hex_f32("0x10p-4", f) && f == 1.0f);
    CHECK(!parse_hex_f32("0x1.fffffep+128", f));  // 上溢
    CHECK(!parse_hex_f32("0x1p+128", f));
    CHECK(!parse_hex_f32("0x1p-150", f));          // 下溢
    CHECK(!parse_hex_f32("0x1.000001p+0", f));     // 25 位有效位
    CHECK(!parse_hex_f32("0x1p-149x", f));
    CHECK(!parse_hex_f32("0x1", f));               // 无 p 指数
    CHECK(!parse_hex_f32("1p+0", f));
    CHECK(!parse_hex_f32("0xp+0", f));
    CHECK(!parse_hex_f32("0x.p+0", f));
    CHECK(!parse_hex_f32("+0x1p+0", f));
    CHECK(!parse_hex_f32("inf", f));
    CHECK(!parse_hex_f32("nan", f));
    CHECK(!parse_hex_f32("", f));
    CHECK(!parse_hex_f32("0x1p", f));
    CHECK(!parse_hex_f32("0x1p+", f));
    CHECK(!parse_hex_f32("0x1p+999999999999", f));
    // 随机位模式：printf %a 输出再解析，逐位还原
    uint32_t x = 0x12345678u;
    int bad = 0;
    for (int i = 0; i < 20000; ++i) {
        x = x * 1664525u + 1013904223u;
        uint32_t bits = x ^ (x << 13);
        if (((bits >> 23) & 0xFFu) == 0xFFu) continue;  // 非有限
        float orig = tfw::ffrom(bits);
        char buf[64];
        std::snprintf(buf, sizeof buf, "%a", static_cast<double>(orig));
        float back = 0.0f;
        if (!parse_hex_f32(buf, back) || tfw::fbits(back) != bits) ++bad;
    }
    CHECK_EQ(bad, 0);
}

TEST(c8a2_negative_zero_option) {
    // 默认接受（与数值比较一致）
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":-0.0)"))), 0u);
    PresetLoadOptions opt;
    opt.reject_negative_zero = true;
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":-0.0)")), nullptr, opt), static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":0.0)")), nullptr, opt), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":[0,-0.0,0])")), nullptr, opt),
             static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"-0x0p+0")"), "hex_f32"), nullptr, opt),
             static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
}

TEST(c8a2_extension_scope_conditions) {
    const std::string ok = ext_preset(R"("iteration_count":3)");
    // 缺 extension 对象
    CHECK_EQ(pload(pdoc(R"({"id":"e","scope":"extension","params":{"iteration_count":3}})")),
             static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    // 非 extension scope 带 extension 对象
    CHECK_EQ(pload(pdoc(R"({"id":"a","scope":"chain","extension":{"extension_id":7,"version":1},"params":{"gravity":1}})")),
             static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    // 不注入表时用注册表生成的默认表（X1–X10 已接入）。判定按默认表推导：
    {
        ExtensionTable dt;
        make_extension_table(default_registry(), dt);
        // (a) 编号 7 / 版本 1：默认表里登记了则“扩展查找”通过，随后 iteration_count 不在其字段里
        //     -> CODE_UNKNOWN_FIELD（documents.cpp 先 find(id,version)、再逐键查字段）；未登记则 DOC_UNSUPPORTED_EXTENSION
        const ExtensionSpec* s7 = dt.find(7, 1);
        bool has_it = false;
        if (s7)
            for (const ExtensionField& f : s7->fields) has_it = has_it || f.name == "iteration_count";
        const uint32_t want7 = !s7 ? static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION)
                                   : (has_it ? 0u : static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
        CHECK_EQ(pload(pdoc(ok)), want7);
        // (b) 默认表里每个登记的 (id, version)：取首个浮点标量字段给合法值 -> 通过；表外键 -> CODE_UNKNOWN_FIELD
        for (const ExtensionSpec& sp : dt.specs) {
            const std::string xo = "\"extension\":{\"extension_id\":" + std::to_string(sp.extension_id) +
                                   ",\"version\":" + std::to_string(sp.version) + "}";
            CHECK_EQ(pload(pdoc(ext_preset(R"("no_such_field":1)", xo))), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
            for (const ExtensionField& f : sp.fields) {
                if (f.type != ParamType::Float) continue;
                char vb[40];
                std::snprintf(vb, sizeof vb, "%.9g", f.has_min ? static_cast<double>(f.min) : 0.0);
                CHECK_EQ(pload(pdoc(ext_preset("\"" + f.name + "\":" + vb, xo))), 0u);
                if (f.has_max) {  // 超上界 -> 值域错误
                    std::snprintf(vb, sizeof vb, "%.9g", static_cast<double>(f.max) * 2.0 + 1.0);
                    CHECK_EQ(pload(pdoc(ext_preset("\"" + f.name + "\":" + vb, xo))), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
                }
                break;
            }
        }
        // (c) 未登记的编号（注册表之外 / 0）与已登记编号的未知版本：DOC_UNSUPPORTED_EXTENSION
        const uint32_t beyond = default_registry().count + 1;
        for (uint32_t id : {beyond, 0u, 4294967295u})
            CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)",
                                           "\"extension\":{\"extension_id\":" + std::to_string(id) + ",\"version\":1}"))),
                     static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
        CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":1,"version":2})"))),
                 static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    }
    // 注入假表后接受
    ExtensionTable et = fake_ext();
    PresetLoadOptions opt;
    opt.extensions = &et;
    PresetLibrary lib;
    CHECK_EQ(pload(pdoc(ok), &lib, opt), 0u);
    CHECK(lib.presets[0].scope == PresetScope::Extension);
    CHECK_EQ(lib.presets[0].extension_id, 7u);
    CHECK_EQ(lib.presets[0].find("iteration_count")->value.u, 3u);
    // 未知 id / 未知版本 / 预留
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":8,"version":1})")), nullptr, opt),
             static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":7,"version":2})")), nullptr, opt),
             static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":0,"version":0})")), nullptr, opt),
             static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    // extension 对象内必填键与类型
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":7})")), nullptr, opt),
             static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":"7","version":1})")), nullptr, opt),
             static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)", R"("extension":{"extension_id":4294967296,"version":1})")), nullptr, opt),
             static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    // 扩展 params 里的核心键或表外键拒收
    CHECK_EQ(pload(pdoc(ext_preset(R"("gravity":1)")), nullptr, opt), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    CHECK_EQ(pload(pdoc(ext_preset(R"("rest_distance":1)")), nullptr, opt), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
}

TEST(c8a2_extension_uint_scalar_strict) {
    ExtensionTable et = fake_ext();
    PresetLoadOptions opt;
    opt.extensions = &et;
    const uint32_t T = CODE_TYPE_MISMATCH;
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":0)")), nullptr, opt), 0u);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":4294967295)")), nullptr, opt), 0u);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":4294967296)")), nullptr, opt), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":-1)")), nullptr, opt), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":1.5)")), nullptr, opt), T);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3.0)")), nullptr, opt), T);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":1e0)")), nullptr, opt), T);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":"3")")), nullptr, opt), T);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":true)")), nullptr, opt), T);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":[3])")), nullptr, opt), T);
    // 不受 float_encoding 影响：hex_f32 下仍是 JSON 整数
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":3)"), "hex_f32"), nullptr, opt), 0u);
    CHECK_EQ(pload(pdoc(ext_preset(R"("iteration_count":"0x1p+1")"), "hex_f32"), nullptr, opt), T);
}

TEST(c8a2_extension_float_and_vector_templates) {
    ExtensionTable et = fake_ext();
    PresetLoadOptions opt;
    opt.extensions = &et;
    PresetLibrary lib;
    // 单元素模板值：标量浮点接受，变长数组（含单元素数组）拒收
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":0.5)")), &lib, opt), 0u);
    CHECK_BITS(lib.presets[0].find("stiffness")->value.f[0], 0.5f);
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":[0.5,0.6])")), nullptr, opt), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":[0.5])")), nullptr, opt), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":[])")), nullptr, opt), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":-1)")), nullptr, opt), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    // 固定维向量：长度恰为 k
    CHECK_EQ(pload(pdoc(ext_preset(R"("normal":[0,1,0])")), &lib, opt), 0u);
    CHECK_EQ(lib.presets[0].find("normal")->value.count, 3u);
    CHECK_EQ(pload(pdoc(ext_preset(R"("normal":[0,1])")), nullptr, opt), static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("normal":[0,1,0,0])")), nullptr, opt), static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(pload(pdoc(ext_preset(R"("normal":1)")), nullptr, opt), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // 十六进制编码同样适用
    CHECK_EQ(pload(pdoc(ext_preset(R"("stiffness":"0x1p-1","normal":["0x0p+0","0x1p+0","0x0p+0"])"), "hex_f32"), &lib, opt), 0u);
    CHECK_BITS(lib.presets[0].find("stiffness")->value.f[0], 0.5f);
}

// ---------------------------------------------------------------- 命名规则表

TEST(c8a3_valid_table_and_envelope) {
    NameRuleTable t;
    CHECK_EQ(nload(ndoc(""), &t), 0u);
    CHECK(t.table_id == "t.1");
    CHECK_EQ(t.table_revision, 3u);
    CHECK_EQ(nload(ndoc(rule("r1", q("hair"), "prefix") + "," +
                        rule("r2", q("*_L"), "glob", "g2", R"("case_sensitive":false,"preset":"lib_a:p1","display":{"a":1})"),
                   R"(,"editor":{"x":1},"user_data":{"y":[1]})")),
             0u);
    // float_encoding 出现即拒收（按未知键）
    CHECK_EQ(nload(ndoc("", R"(,"float_encoding":"decimal_shortest")")), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    CHECK_EQ(nload(ndoc("", R"(,"foo":1)")), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    // rules 缺失 / metadata 键集
    CHECK_EQ(nload(std::string(R"({"schema":"miyura.namerules/1",)") + kNRMeta + "}"),
             static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK_EQ(nload(R"({"schema":"miyura.namerules/1","metadata":{"created_abi":{"major":1,"minor":0},"format_revision":1,"library_id":"a","table_revision":1},"rules":[]})"),
             static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    CHECK_EQ(nload(R"({"schema":"miyura.namerules/1","metadata":{"created_abi":{"major":1,"minor":0},"format_revision":1,"table_id":"a","table_revision":0},"rules":[]})"),
             static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    CHECK_EQ(nload(R"({"schema":"miyura.namerules/1","metadata":{"created_abi":{"major":1,"minor":0},"format_revision":2,"table_id":"a","table_revision":1},"rules":[]})"),
             static_cast<uint32_t>(DOC_FORMAT_REVISION_TOO_NEW));
    CHECK_EQ(nload(R"({"schema":"miyura.namerules/1","metadata":{"created_abi":{"major":1,"minor":0},"format_revision":1,"table_id":"A","table_revision":1},"rules":[]})"),
             static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
}

TEST(c8a3_rule_keys_and_enums) {
    // 未知键、缺必填键
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("note":1)"))), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    CHECK_EQ(nload(ndoc(R"({"pattern":"a","pattern_kind":"exact","group":"g"})")), static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK_EQ(nload(ndoc(R"({"id":"r","pattern_kind":"exact","group":"g"})")), static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK_EQ(nload(ndoc(R"({"id":"r","pattern":"a","group":"g"})")), static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    CHECK_EQ(nload(ndoc(R"({"id":"r","pattern":"a","pattern_kind":"exact"})")), static_cast<uint32_t>(CODE_MISSING_REQUIRED));
    // 非法 pattern_kind
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "regex"))), static_cast<uint32_t>(CODE_BAD_ENUM));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "Exact"))), static_cast<uint32_t>(CODE_BAD_ENUM));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "contains"))), static_cast<uint32_t>(CODE_BAD_ENUM));
    for (const char* k : {"exact", "prefix", "suffix", "glob"}) CHECK_EQ(nload(ndoc(rule("r", q("a"), k))), 0u);
    // id / group 语法与 id 唯一
    CHECK_EQ(nload(ndoc(rule("R", q("a"), "exact"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "G"))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", ""))), static_cast<uint32_t>(DOC_BAD_IDENTIFIER));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact") + "," + rule("r", q("b"), "exact"))), static_cast<uint32_t>(CODE_DUPLICATE_NAME));
    // case_sensitive 必须是布尔
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("case_sensitive":"false")"))), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("case_sensitive":0)"))), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    NameRuleTable t;
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact")), &t), 0u);
    CHECK(t.rules[0].case_sensitive);  // 缺省 true
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("case_sensitive":false)")), &t), 0u);
    CHECK(!t.rules[0].case_sensitive);
}

TEST(c8a3_preset_reference_syntax) {
    auto pr = [](const std::string& ref) {
        return nload(ndoc(rule("r", q("a"), "exact", "g", R"("preset":)" + q(ref))));
    };
    const uint32_t B = DOC_BAD_PRESET_REF;
    CHECK_EQ(pr(""), B);
    CHECK_EQ(pr("a:b:c"), B);
    CHECK_EQ(pr("::"), B);
    CHECK_EQ(pr(":"), B);
    CHECK_EQ(pr(":p1"), B);
    CHECK_EQ(pr("p1:"), B);
    CHECK_EQ(pr("P1"), B);
    CHECK_EQ(pr("lib a:p1"), B);
    CHECK_EQ(pr("lib:p/1"), B);
    CHECK_EQ(pr(std::string(65, 'a')), B);
    CHECK_EQ(pr(std::string(65, 'a') + ":p"), B);
    CHECK_EQ(pr("lib:" + std::string(65, 'a')), B);
    CHECK_EQ(pr("p1"), 0u);
    CHECK_EQ(pr("lib_a:p1"), 0u);
    CHECK_EQ(pr(std::string(64, 'a') + ":" + std::string(64, 'b')), 0u);
    // 非字符串
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("preset":1)"))), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // 省略 = 无引用；解析结果
    NameRuleTable t;
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact", "g", R"("preset":"lib_a:p1")")), &t), 0u);
    CHECK(t.rules[0].has_preset && t.rules[0].preset_library == "lib_a" && t.rules[0].preset_id == "p1");
    CHECK_EQ(nload(ndoc(rule("r", q("a"), "exact")), &t), 0u);
    CHECK(!t.rules[0].has_preset);
}

TEST(c8a3_pattern_syntax_and_length) {
    // 空串、超长
    CHECK_EQ(nload(ndoc(rule("r", q(""), "exact"))), static_cast<uint32_t>(DOC_BAD_PATTERN_LENGTH));
    CHECK_EQ(nload(ndoc(rule("r", q(std::string(256, 'a')), "exact"))), 0u);
    CHECK_EQ(nload(ndoc(rule("r", q(std::string(257, 'a')), "exact"))), static_cast<uint32_t>(DOC_BAD_PATTERN_LENGTH));
    // 按标量值计数而不是按字节：256 个 U+3042（每个 3 字节）合法，257 个不合法
    std::string a256, a257;
    for (int i = 0; i < 256; ++i) a256 += "\\u3042";
    a257 = a256 + "\\u3042";
    CHECK_EQ(nload(ndoc(rule("r", q(a256), "exact"))), 0u);
    CHECK_EQ(nload(ndoc(rule("r", q(a257), "exact"))), static_cast<uint32_t>(DOC_BAD_PATTERN_LENGTH));
    // 补充平面字符是一个标量值（代理对转义）
    std::string s128;
    for (int i = 0; i < 256; ++i) s128 += "\\ud801\\udc00";
    CHECK_EQ(nload(ndoc(rule("r", q(s128), "exact"))), 0u);
    CHECK_EQ(nload(ndoc(rule("r", q(s128 + "x"), "exact"))), static_cast<uint32_t>(DOC_BAD_PATTERN_LENGTH));
    // 类型
    CHECK_EQ(nload(ndoc(rule("r", "1", "exact"))), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // 非法 UTF-8 / 未配对代理在 JSON 层拒收
    json::Value v;
    CHECK(!parse_text(ndoc(rule("r", std::string("\"\xC3\x28\""), "exact")), v));
    CHECK(!parse_text(ndoc(rule("r", q("\\ud801"), "exact")), v));
}

TEST(c8a3_glob_trailing_backslash) {
    // 原始字符串里直接写 JSON 文本：JSON 的两个反斜杠解码为模式里的一个反斜杠。
    // 注释里不写反斜杠结尾，避免续行。
    const uint32_t G = DOC_BAD_GLOB;
    // 模式 = abc 加 1 个反斜杠：单个未转义反斜杠结尾，拒收
    CHECK_EQ(nload(ndoc(rule("r", R"("abc\\")", "glob"))), G);
    // 模式 = abc 加 2 个反斜杠：转义的反斜杠，合法
    CHECK_EQ(nload(ndoc(rule("r", R"("abc\\\\")", "glob"))), 0u);
    // 模式 = abc 加 3 个反斜杠：前两个是转义对，最后一个悬空，拒收
    CHECK_EQ(nload(ndoc(rule("r", R"("abc\\\\\\")", "glob"))), G);
    // 模式 = abc 加 4 个反斜杠：两个转义对，合法
    CHECK_EQ(nload(ndoc(rule("r", R"("abc\\\\\\\\")", "glob"))), 0u);
    // 模式 = 单个反斜杠：拒收；两个：合法
    CHECK_EQ(nload(ndoc(rule("r", R"("\\")", "glob"))), G);
    CHECK_EQ(nload(ndoc(rule("r", R"("\\\\")", "glob"))), 0u);
    // 模式 = a、两个反斜杠、星号：转义反斜杠后跟通配星号，合法
    CHECK_EQ(nload(ndoc(rule("r", R"("a\\\\*")", "glob"))), 0u);
    // 模式 = a、一个反斜杠、星号：转义星号，合法
    CHECK_EQ(nload(ndoc(rule("r", R"("a\\*")", "glob"))), 0u);
    // exact / prefix / suffix 中反斜杠没有转义语义，结尾反斜杠合法
    for (const char* k : {"exact", "prefix", "suffix"}) CHECK_EQ(nload(ndoc(rule("r", R"("abc\\")", k))), 0u);
    // 大小写不敏感的 glob 同样拒收
    CHECK_EQ(nload(ndoc(rule("r", R"("abc\\")", "glob", "g", R"("case_sensitive":false)"))), G);
}

TEST(c8a3_rule_count_limits) {
    auto many = [](size_t n) {
        std::string s;
        s.reserve(n * 90);
        for (size_t i = 0; i < n; ++i) {
            if (i) s += ",";
            s += rule("r" + std::to_string(i), q("a"), "exact");
        }
        return s;
    };
    CHECK_EQ(nload(ndoc(many(65536))), 0u);
    CHECK_EQ(nload(ndoc(many(65537))), static_cast<uint32_t>(CODE_LIMIT_EXCEEDED));
}

// 构造并加载一张表后做匹配
static NameRuleTable make_table(const std::string& rules) {
    NameRuleTable t;
    CHECK_EQ(nload(ndoc(rules), &t), 0u);
    return t;
}
static std::string grp(const NameRuleTable& t, const char* name) {
    NameRuleMatch m = match_name_rules(t, name);
    return m.assigned ? t.rules[static_cast<size_t>(m.rule_index)].group : "-";
}

TEST(c8a3_exact_prefix_suffix_matching) {
    NameRuleTable t = make_table(rule("a", q("Hair"), "exact", "ex") + "," + rule("b", q("skirt"), "prefix", "pre") + "," +
                                 rule("c", q("_L"), "suffix", "suf"));
    CHECK(grp(t, "Hair") == "ex");
    CHECK(grp(t, "hair") == "-");   // 缺省区分大小写
    CHECK(grp(t, "Hair2") == "-");
    CHECK(grp(t, "skirt_01") == "pre");
    CHECK(grp(t, "skirt") == "pre");
    CHECK(grp(t, "Skirt_01") == "-");
    CHECK(grp(t, "ear_L") == "suf");
    CHECK(grp(t, "_L") == "suf");
    CHECK(grp(t, "L") == "-");
    CHECK(grp(t, "ear_l") == "-");
    CHECK(grp(t, "") == "-");
    // exact / prefix / suffix 里 * ? \ 都是字面量
    NameRuleTable u = make_table(rule("a", q("a*b"), "exact", "e") + "," + rule("b", q("c?"), "prefix", "p") + "," +
                                 rule("c", R"("x\\y")", "suffix", "s"));
    CHECK(grp(u, "a*b") == "e");
    CHECK(grp(u, "axb") == "-");
    CHECK(grp(u, "c?zzz") == "p");
    CHECK(grp(u, "czzz") == "-");
    CHECK(grp(u, "..x\\y") == "s");
    CHECK(grp(u, "..xy") == "-");
}

TEST(c8a3_glob_matching_and_escapes) {
    NameRuleTable t = make_table(rule("a", q("hair_*_L"), "glob", "g1") + "," + rule("b", q("b?ne"), "glob", "g2") + "," +
                                 rule("c", R"("a\\*b")", "glob", "g3") + "," + rule("d", R"("q\\?")", "glob", "g4") + "," +
                                 rule("e", R"("w\\\\z")", "glob", "g5") + "," + rule("f", q("*mid*"), "glob", "g6"));
    CHECK(grp(t, "hair_01_L") == "g1");
    CHECK(grp(t, "hair__L") == "g1");   // * 匹配零个
    CHECK(grp(t, "hair_L") == "-");
    CHECK(grp(t, "bone") == "g2");
    CHECK(grp(t, "bne") == "-");
    CHECK(grp(t, "boone") == "-");
    CHECK(grp(t, "a*b") == "g3");       // \* 是字面星号
    CHECK(grp(t, "axb") == "-");
    CHECK(grp(t, "a**b") == "-");
    CHECK(grp(t, "q?") == "g4");        // \? 是字面问号
    CHECK(grp(t, "qa") == "-");
    CHECK(grp(t, "w\\z") == "g5");      // \\ 是字面反斜杠
    CHECK(grp(t, "wz") == "-");
    CHECK(grp(t, "xxmidyy") == "g6");
    CHECK(grp(t, "mid") == "g6");
    CHECK(grp(t, "mi") == "-");
}

TEST(c8a3_case_insensitive_folding) {
    NameRuleTable t = make_table(rule("a", q("HAIR"), "exact", "ex", R"("case_sensitive":false)") + "," +
                                 rule("b", q("Skirt"), "prefix", "pre", R"("case_sensitive":false)") + "," +
                                 rule("c", q("_L"), "suffix", "suf", R"("case_sensitive":false)") + "," +
                                 rule("d", q("T*_Ee?"), "glob", "gl", R"("case_sensitive":false)"));
    CHECK(grp(t, "hair") == "ex");
    CHECK(grp(t, "HAIR") == "ex");
    CHECK(grp(t, "HaIr") == "ex");
    CHECK(grp(t, "SKIRT_a") == "pre");
    CHECK(grp(t, "skirtX") == "pre");
    CHECK(grp(t, "arm_l") == "suf");
    CHECK(grp(t, "arm_L") == "suf");
    CHECK(grp(t, "tail_ees") == "gl");
    CHECK(grp(t, "TAIL_eeS") == "gl");
    // 转义字面量先解析再折叠：\A 是字面 A，折叠后匹配 a / A；\* 仍是字面星号
    NameRuleTable u = make_table(rule("a", R"("\\A\\*")", "glob", "e", R"("case_sensitive":false)") + "," +
                                 rule("b", R"("\\A")", "glob", "s", R"("case_sensitive":true)"));
    CHECK(grp(u, "a*") == "e");
    CHECK(grp(u, "A*") == "e");
    CHECK(grp(u, "ax") == "-");
    CHECK(grp(u, "A") == "s");     // 区分大小写规则：字面 A 只匹配 A
    CHECK(grp(u, "a") == "-");
    // 大小写不敏感规则对通配符本身无影响；* 在 exact 中仍是字面
    NameRuleTable w = make_table(rule("a", q("A*"), "exact", "e", R"("case_sensitive":false)"));
    CHECK(grp(w, "a*") == "e");
    CHECK(grp(w, "abc") == "-");
}

TEST(c8a3_unicode_folding_in_matching) {
    // U+00B5 -> U+03BC；U+1E9E -> U+00DF；U+212A -> k；U+10400 -> U+10428；U+0130 不折叠
    NameRuleTable t = make_table(
        rule("a", q("\\u00b5"), "exact", "micro", R"("case_sensitive":false)") + "," +
        rule("b", q("\\u1e9e"), "exact", "sharp", R"("case_sensitive":false)") + "," +
        rule("c", q("\\u212a"), "exact", "kelvin", R"("case_sensitive":false)") + "," +
        rule("d", q("\\ud801\\udc00"), "exact", "deseret", R"("case_sensitive":false)") + "," +
        rule("e", q("\\u0130"), "exact", "dot", R"("case_sensitive":false)") + "," +
        rule("f", q("caf\\u00e9"), "exact", "cafe", R"("case_sensitive":false)"));
    CHECK(grp(t, "\xCE\xBC") == "micro");               // U+03BC
    CHECK(grp(t, "\xC2\xB5") == "micro");               // U+00B5 自身
    CHECK(grp(t, "\xC3\x9F") == "sharp");               // U+00DF
    CHECK(grp(t, "\xE1\xBA\x9E") == "sharp");           // U+1E9E
    CHECK(grp(t, "k") == "kelvin");
    CHECK(grp(t, "K") == "kelvin");
    CHECK(grp(t, "\xE2\x84\xAA") == "kelvin");
    CHECK(grp(t, "\xF0\x90\x90\xA8") == "deseret");     // U+10428
    CHECK(grp(t, "\xF0\x90\x90\x80") == "deseret");     // U+10400
    CHECK(grp(t, "\xC4\xB0") == "dot");                 // U+0130 只匹配自身
    CHECK(grp(t, "i") == "-");
    CHECK(grp(t, "\xC4\xB1") == "-");                   // U+0131 不折叠到 i
    // 只用 C+S，不用 F：ß 不等于 ss
    CHECK(grp(t, "ss") == "-");
    // 不做 NFC / NFD：预组合 é 不匹配 e + U+0301
    CHECK(grp(t, "caf\xC3\xA9") == "cafe");
    CHECK(grp(t, "cafe\xCC\x81") == "-");
    CHECK(grp(t, "CAF\xC3\x89") == "cafe");             // É 折叠到 é
}

TEST(c8a3_unassigned_and_first_hit) {
    NameRuleTable t = make_table(rule("a", q("zzz"), "exact", "g_z") + "," + rule("b", q("hair*"), "glob", "g_first") + "," +
                                 rule("c", q("hair"), "prefix", "g_second") + "," + rule("d", q("*"), "glob", "g_any"));
    NameRuleMatch m = match_name_rules(t, "hair_L");
    CHECK(m.assigned && m.rule_index == 1);
    CHECK(grp(t, "hair_L") == "g_first");   // 多条命中取下标最小的一条
    CHECK(grp(t, "zzz") == "g_z");
    CHECK(grp(t, "other") == "g_any");
    m = match_name_rules(t, "");
    CHECK(m.assigned && m.rule_index == 3);  // "*" 也匹配空名
    // 全不命中 = 未分配
    NameRuleTable u = make_table(rule("a", q("zzz"), "exact"));
    m = match_name_rules(u, "yyy");
    CHECK(!m.assigned && m.rule_index == -1);
    NameRuleTable empty = make_table("");
    CHECK(!match_name_rules(empty, "anything").assigned);
    // 顺序决定结果：交换两条规则的次序，命中者随之交换
    NameRuleTable v = make_table(rule("a", q("hair"), "prefix", "second") + "," + rule("b", q("hair*"), "glob", "first"));
    CHECK(grp(v, "hairpin") == "second");
}

TEST(c8a3_bone_name_with_invalid_utf8_does_not_crash) {
    NameRuleTable t = make_table(rule("a", q("*"), "glob", "any"));
    CHECK(grp(t, "a\xFF\xFE" "b") == "any");
    NameRuleTable u = make_table(rule("a", q("a\\ufffdb"), "exact", "bad"));
    CHECK(grp(u, "a\xFF" "b") == "bad");  // 非法字节按 U+FFFD 处理
}

// ---------------------------------------------------------------- 折叠表

TEST(casefold_table_spot_checks) {
    CHECK_EQ(case_fold_cs(0x41u), 0x61u);
    CHECK_EQ(case_fold_cs(0x5Au), 0x7Au);
    CHECK_EQ(case_fold_cs(0x61u), 0x61u);
    CHECK_EQ(case_fold_cs(0x00B5u), 0x03BCu);
    CHECK_EQ(case_fold_cs(0x1E9Eu), 0x00DFu);   // S 状态
    CHECK_EQ(case_fold_cs(0x212Au), 0x006Bu);
    CHECK_EQ(case_fold_cs(0x10400u), 0x10428u);
    CHECK_EQ(case_fold_cs(0x0130u), 0x0130u);   // 只有 T / F 映射，C+S 不折叠
    CHECK_EQ(case_fold_cs(0x00DFu), 0x00DFu);   // ß 的 F 映射（ss）不使用
    CHECK_EQ(case_fold_cs(0x0049u), 0x0069u);   // 无土耳其语特例
    CHECK_EQ(case_fold_cs(0x0000u), 0x0000u);
    CHECK_EQ(case_fold_cs(0x10FFFFu), 0x10FFFFu);
    CHECK_EQ(case_fold_cs(0x3042u), 0x3042u);   // 假名无大小写
    CHECK_EQ(case_fold_cs(0x1E921u), 0x1E943u); // 表尾
    CHECK_EQ(case_fold_cs(0x13F8u), 0x13F0u);   // 切罗基小写折叠到大写（C 状态）
}

TEST(casefold_table_is_sorted_and_idempotent) {
    CHECK_EQ(case_fold_cs_entry_count(), static_cast<size_t>(1457));
    // 全量扫描 U+0000..U+10FFFF：折叠幂等，且折叠结果不会再变
    uint32_t changed = 0;
    for (uint32_t c = 0; c <= 0x10FFFFu; ++c) {
        uint32_t f = case_fold_cs(c);
        if (f != c) ++changed;
        if (case_fold_cs(f) != f) { CHECK(false); break; }
    }
    CHECK_EQ(changed, 1457u);  // 表中每个键都被查到且改变了值（单调升序且无重复键）
}

// ---------------------------------------------------------------- glob 性能与正确性

static bool ref_glob(const std::vector<GlobToken>& t, const std::vector<uint32_t>& s) {
    // 参考实现：O(n*m) 动态规划
    size_t n = t.size(), m = s.size();
    std::vector<std::vector<char>> dp(n + 1, std::vector<char>(m + 1, 0));
    dp[0][0] = 1;
    for (size_t i = 1; i <= n; ++i) {
        if (t[i - 1].kind == GlobToken::Star) dp[i][0] = dp[i - 1][0];
        for (size_t j = 1; j <= m; ++j) {
            if (t[i - 1].kind == GlobToken::Star) dp[i][j] = dp[i - 1][j] || dp[i][j - 1];
            else if (t[i - 1].kind == GlobToken::Any || t[i - 1].cp == s[j - 1]) dp[i][j] = dp[i - 1][j - 1];
        }
    }
    return dp[n][m] != 0;
}

TEST(glob_pathological_input_is_fast) {
    auto t0 = std::chrono::steady_clock::now();
    NameRuleTable t = make_table(rule("a", q("*a*a*a*a*b"), "glob", "g"));
    std::string name(1000, 'a');
    CHECK(grp(t, name.c_str()) == "-");
    name.push_back('b');
    CHECK(grp(t, name.c_str()) == "g");
    // 256 标量的多星号模式 vs 很长的名字
    std::string pat;
    for (int i = 0; i < 127; ++i) pat += "*a";
    pat += "*b";
    NameRuleTable u = make_table(rule("a", q(pat), "glob", "g"));
    std::string longname(20000, 'a');
    CHECK(grp(u, longname.c_str()) == "-");
    longname.push_back('b');
    CHECK(grp(u, longname.c_str()) == "g");
    // 大小写不敏感版本
    NameRuleTable w = make_table(rule("a", q("*A*A*A*A*B"), "glob", "g", R"("case_sensitive":false)"));
    CHECK(grp(w, std::string(1000, 'a').c_str()) == "-");
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    CHECK(ms < 3000);
}

TEST(glob_matches_reference_on_random_cases) {
    uint32_t x = 12345u;
    auto rnd = [&]() { x = x * 1664525u + 1013904223u; return x >> 16; };
    int mismatches = 0;
    for (int it = 0; it < 20000; ++it) {
        std::vector<GlobToken> t;
        size_t tl = rnd() % 8;
        for (size_t i = 0; i < tl; ++i) {
            uint32_t r = rnd() % 5;
            GlobToken g;
            if (r == 0) g.kind = GlobToken::Star;
            else if (r == 1) g.kind = GlobToken::Any;
            else { g.kind = GlobToken::Literal; g.cp = (r == 2) ? 'a' : (r == 3 ? 'b' : 'c'); }
            t.push_back(g);
        }
        std::vector<uint32_t> s;
        size_t sl = rnd() % 9;
        for (size_t i = 0; i < sl; ++i) s.push_back('a' + rnd() % 3);
        if (glob_match(t, s) != ref_glob(t, s)) ++mismatches;
    }
    CHECK_EQ(mismatches, 0);
}

TEST(utility_identifier_and_ref_parsers) {
    CHECK(is_valid_identifier("a.b_c-9"));
    CHECK(!is_valid_identifier(""));
    CHECK(!is_valid_identifier("A"));
    CHECK(!is_valid_identifier(std::string(65, 'a')));
    std::string lib, id;
    CHECK(parse_preset_ref("p1", lib, id) && lib.empty() && id == "p1");
    CHECK(parse_preset_ref("lib_a:p1", lib, id) && lib == "lib_a" && id == "p1");
    CHECK(!parse_preset_ref("a:b:c", lib, id));
    std::vector<uint32_t> v = cps_of("a\xF0\x90\x90\x80z");
    CHECK_EQ(v.size(), static_cast<size_t>(3));
    CHECK_EQ(v[1], 0x10400u);
    CHECK(!decode_scalars("\xC0\x80", v));
    CHECK(!decode_scalars("\xED\xA0\x80", v));
}

// ---------------------------------------------------------------- 共用小工具（新增测试）

static std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::string s((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    return s;
}
// 仓库根：MIYURA_RIG_PRESET_DIR 为 <根>/rig/presets
static std::string repo_root() { return std::string(MIYURA_RIG_PRESET_DIR) + "/../.."; }
static std::string replace_first(std::string s, const std::string& a, const std::string& b) {
    size_t p = s.find(a);
    CHECK(p != std::string::npos);
    if (p != std::string::npos) s.replace(p, a.size(), b);
    return s;
}

// ================================================================ ：hex_f32 读写

static std::string hx(float x) {
    std::string s;
    CHECK(format_hex_f32(x, s));
    return s;
}

TEST(q0061_hex_f32_grammar_accepts) {
    float f = -1.0f;
    CHECK(parse_hex_f32("0x1p+0", f) && f == 1.0f);
    CHECK(parse_hex_f32("0x1p0", f) && f == 1.0f);       // 指数符号可省
    CHECK(parse_hex_f32("0x1p+00", f) && f == 1.0f);     // D+ 允许前导零
    CHECK(parse_hex_f32("-0x1p-1", f) && f == -0.5f);
    CHECK(parse_hex_f32("0x.8p+0", f) && f == 0.5f);      // H*\.H+，整数部分为空
    CHECK(parse_hex_f32("0x1.p+0", f) && f == 1.0f);      // H+\.，小数部分为空
    CHECK(parse_hex_f32("0x.8p1", f) && f == 1.0f);
    CHECK(parse_hex_f32("0xA.8p-3", f) && f == 1.3125f);  // 10.5 / 8
    CHECK(parse_hex_f32("0xa.8p-3", f) && f == 1.3125f);  // 十六进制数字大小写皆可
    CHECK(parse_hex_f32("0x1.99999Ap-4", f) && tfw::fbits(f) == 0x3dcccccdu);
    CHECK(parse_hex_f32("0x1.99999ap-4", f) && tfw::fbits(f) == 0x3dcccccdu);
    // 零：任意指数、任意位数的零都是零
    CHECK(parse_hex_f32("0x0p+0", f) && tfw::fbits(f) == 0u);
    CHECK(parse_hex_f32("-0x0p+0", f) && tfw::fbits(f) == 0x80000000u);
    CHECK(parse_hex_f32("0x0.000p-5", f) && tfw::fbits(f) == 0u);
    CHECK(parse_hex_f32("0x0p+99999999999999999999", f) && tfw::fbits(f) == 0u);
    CHECK(parse_hex_f32("-0x.0p-99999999999999999999", f) && tfw::fbits(f) == 0x80000000u);
    // 前导零很多、但值精确
    CHECK(parse_hex_f32((std::string("0x") + std::string(500, '0') + "1p+0").c_str(), f) && f == 1.0f);
    CHECK(parse_hex_f32((std::string("0x1.") + std::string(500, '0') + "p+0").c_str(), f) && f == 1.0f);
    // 边界值
    CHECK(parse_hex_f32("0x1.fffffep+127", f) && tfw::fbits(f) == 0x7f7fffffu);
    CHECK(parse_hex_f32("0x1p-126", f) && tfw::fbits(f) == 0x00800000u);
    CHECK(parse_hex_f32("0x0.fffffep-126", f) && tfw::fbits(f) == 0x007fffffu);
    CHECK(parse_hex_f32("0x1p-149", f) && tfw::fbits(f) == 1u);
    CHECK(parse_hex_f32("0x0.000002p-126", f) && tfw::fbits(f) == 1u);
    CHECK(parse_hex_f32("0x1.8p-148", f) && tfw::fbits(f) == 3u);
}

TEST(q0061_hex_f32_grammar_rejects) {
    float f = 7.0f;
    const char* bad[] = {
        // 文法
        "+0x1p+0", " 0x1p+0", "0x1p+0 ", "0x1p+0\n", "\t0x1p+0", "--0x1p+0", "-+0x1p+0", "0x-1p+0", "0x+1p+0",
        "0X1p+0", "0x1P+0", "0X1P+0", "0x1p+", "0x1p-", "0x1p", "0x1", "0x", "0", "1.0", "1p+0",
        "0xp+0", "0x.p+0", "0x.p", "0x1.2.3p+0", "0x1p+1.5", "0x1p+0x1", "0x1pp0", "0x1p+ 0", "0x1 p+0",
        "0x1e+3", "0x1g", "0x1p+0f", "-", "-0x", "",
        // 非有限与其它记号
        "inf", "-inf", "+inf", "nan", "-nan", "NaN", "Infinity", "infinity", "0xinf", "0xnanp+0",
        // 8 位原始位模式
        "3f800000", "00000000", "7f800000", "ffffffff", "0x3f800000",
        // 需要舍入、上溢、下溢
        "0x1.000001p+0",      // 25 位有效位
        "0x1.0000008p+0",     // 需舍入
        "0x1.fffffep+128", "0x1p+128", "0x1.ffffffp+127", "0x1p+99999999999999999999",
        "0x1p-150", "0x0.8p-149", "0x0.000001p-126", "0x1p-99999999999999999999",
        "0x1.8p-149",         // 非规格化区的 1.5 个最小单位
        "0x0.1p-149",
    };
    for (const char* t : bad) {
        f = 7.0f;
        CHECK(!parse_hex_f32(std::string(t), f));
    }
    CHECK(!parse_hex_f32(std::string("0x1p+0\0", 7), f));  // 内嵌 NUL
    CHECK(f == 7.0f);                                        // 失败时不写输出
}

TEST(q0061_hex_f32_canonical_writer) {
    CHECK(hx(0.0f) == "0x0p+0");
    CHECK(hx(-0.0f) == "-0x0p+0");
    CHECK(hx(1.0f) == "0x1p+0");
    CHECK(hx(-1.0f) == "-0x1p+0");
    CHECK(hx(0.5f) == "0x1p-1");
    CHECK(hx(2.0f) == "0x1p+1");
    CHECK(hx(1.5f) == "0x1.8p+0");
    CHECK(hx(3.0f) == "0x1.8p+1");
    CHECK(hx(10.0f) == "0x1.4p+3");
    CHECK(hx(0.1f) == "0x1.99999ap-4");
    CHECK(hx(-0.1f) == "-0x1.99999ap-4");
    CHECK(hx(tfw::ffrom(0x3f800001u)) == "0x1.000002p+0");  // 1 + 2^-23：6 位小数
    CHECK(hx(tfw::ffrom(0x3f810000u)) == "0x1.02p+0");      // 去尾零
    CHECK(hx(tfw::ffrom(0x3f820000u)) == "0x1.04p+0");
    CHECK(hx(tfw::ffrom(0x3f808000u)) == "0x1.01p+0");
    CHECK(hx(tfw::ffrom(0x3f800800u)) == "0x1.001p+0");
    CHECK(hx(tfw::ffrom(0x3f800008u)) == "0x1.00001p+0");   // 5 位
    CHECK(hx(tfw::ffrom(0x3f800004u)) == "0x1.000008p+0");
    CHECK(hx(tfw::ffrom(0x7f7fffffu)) == "0x1.fffffep+127");  // FLT_MAX
    CHECK(hx(tfw::ffrom(0x00800000u)) == "0x1p-126");         // FLT_MIN
    CHECK(hx(tfw::ffrom(0x00800001u)) == "0x1.000002p-126");
    // 非规格化数也写成 1.f x 2^e
    CHECK(hx(tfw::ffrom(0x00000001u)) == "0x1p-149");         // 最小非规格化数
    CHECK(hx(tfw::ffrom(0x00000002u)) == "0x1p-148");
    CHECK(hx(tfw::ffrom(0x00000003u)) == "0x1.8p-148");
    CHECK(hx(tfw::ffrom(0x00000004u)) == "0x1p-147");
    CHECK(hx(tfw::ffrom(0x00000005u)) == "0x1.4p-147");
    CHECK(hx(tfw::ffrom(0x00400000u)) == "0x1p-127");
    CHECK(hx(tfw::ffrom(0x007fffffu)) == "0x1.fffffcp-127");  // 最大非规格化数
    CHECK(hx(tfw::ffrom(0x80000001u)) == "-0x1p-149");
    // 非有限数不可写
    std::string s = "keep";
    CHECK(!format_hex_f32(tfw::ffrom(0x7f800000u), s));
    CHECK(!format_hex_f32(tfw::ffrom(0xff800000u), s));
    CHECK(!format_hex_f32(tfw::ffrom(0x7fc00000u), s));
    CHECK(!format_hex_f32(tfw::ffrom(0x7f800001u), s));
}

// 规范形式的结构性质：无 '+' 前导、小数无尾零、指数带符号且无前导零
static bool is_canonical_hex(const std::string& s) {
    size_t i = 0;
    if (i < s.size() && s[i] == '-') ++i;
    if (s.compare(i, 3, "0x1") != 0 && s.compare(i, 5, "0x0p+") != 0) return false;
    if (s.compare(i, 3, "0x1") == 0) {
        i += 3;
        if (i < s.size() && s[i] == '.') {
            ++i;
            size_t st = i;
            while (i < s.size() && ((s[i] >= '0' && s[i] <= '9') || (s[i] >= 'a' && s[i] <= 'f'))) ++i;
            if (i == st || s[i - 1] == '0') return false;  // 小数非空且无尾零
        }
    } else {
        return s == "0x0p+0" || s == "-0x0p+0";
    }
    if (i >= s.size() || s[i] != 'p') return false;
    ++i;
    if (i >= s.size() || (s[i] != '+' && s[i] != '-')) return false;
    ++i;
    if (i >= s.size()) return false;
    if (s[i] == '0' && i + 1 != s.size()) return false;  // 无前导零
    for (; i < s.size(); ++i)
        if (s[i] < '0' || s[i] > '9') return false;
    return true;
}

TEST(q0061_hex_f32_roundtrip_exhaustive_edges_and_random) {
    int bad = 0;
    auto check_bits = [&](uint32_t bits) {
        float v = tfw::ffrom(bits);
        std::string s;
        if (!format_hex_f32(v, s)) { ++bad; return; }
        float back = 1.0f;
        if (!parse_hex_f32(s, back) || tfw::fbits(back) != bits) { ++bad; return; }
        if (!is_canonical_hex(s)) { ++bad; return; }
        std::string again;
        format_hex_f32(back, again);
        if (again != s) ++bad;  // 写出唯一
    };
    // 每个指数、尾数的各种边角
    for (uint32_t sign = 0; sign < 2; ++sign)
        for (uint32_t ex = 0; ex < 255; ++ex) {
            const uint32_t m_list[] = {0u, 1u, 2u, 3u, 0x400000u, 0x7fffffu, 0x7ffffeu, 0x200000u, 0x000800u, 0x555555u};
            for (uint32_t m : m_list) check_bits((sign << 31) | (ex << 23) | m);
        }
    // 全部非规格化数的前 2^17 个与后 2^17 个
    for (uint32_t m = 0; m < (1u << 17); ++m) {
        check_bits(m);
        check_bits(0x007fffffu - m);
    }
    // 随机位模式
    uint32_t x = 0x9e3779b9u;
    for (int i = 0; i < 300000; ++i) {
        x = x * 1664525u + 1013904223u;
        uint32_t bits = x ^ (x >> 15);
        if (((bits >> 23) & 0xFFu) == 0xFFu) continue;
        check_bits(bits);
    }
    CHECK_EQ(bad, 0);
}

TEST(q0061_hex_f32_in_preset_documents) {
    // hex_f32 文档里的值：数字、位模式串、大小写、空白、正号均拒收；规范串接受
    const uint32_t D = DOC_BAD_HEX_FLOAT, T = CODE_TYPE_MISMATCH;
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1p-1")"), "hex_f32")), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0X1P-1")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":" 0x1p-1")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"+0x1p-1")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"3f800000")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"inf")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"nan")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1.000001p+0")"), "hex_f32")), D);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1p+128")"), "hex_f32")), D);
    // 类型不匹配：decimal_shortest 读字符串、hex_f32 读 JSON 数字
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0x1p-1")"), "decimal_shortest")), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"0.5")"), "decimal_shortest")), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":0.5)"), "hex_f32")), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":1)"), "hex_f32")), T);
    CHECK_EQ(pload(pdoc(chain_preset(R"("local_root_offset":[0.5,"0x1p+0","0x1p+0"])"), "hex_f32")), T);
    // 用写出器生成的值读回逐位相同（含非规格化数、FLT_MAX）
    const uint32_t pats[] = {0x3dcccccdu, 0x7f7fffffu, 0x00000001u, 0x007fffffu, 0x00800000u, 0x3f800001u};
    for (uint32_t b : pats) {
        PresetLibrary lib;
        std::string v = "\"" + hx(tfw::ffrom(b)) + "\"";
        CHECK_EQ(pload(pdoc(chain_preset("\"gravity\":" + v), "hex_f32"), &lib), 0u);
        CHECK_BITS(lib.presets[0].find("gravity")->value.f[0], tfw::ffrom(b));
    }
}

// ================================================================ ：预设单字段校验

TEST(q0062_preset_single_field_domains_independent_of_topology) {
    const uint32_t R = CODE_OUT_OF_RANGE;
    // terminal_length >= 0，不看 has_terminal_bone（预设里根本没有该拓扑字段）
    CHECK_EQ(pload(pdoc(chain_preset(R"("terminal_length":0.25)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("terminal_length":0)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("terminal_length":-0.25)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("has_terminal_bone":0,"terminal_length":1)"))), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    // 方向力轴：数值全零或 |len2 - 1| <= 1e-4f
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0,0,0])"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[-0.0,0,-0.0])"))), 0u);  // 数值比较：-0.0f 也是零
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0,-1,0])"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[1.00004,0,0])"))), 0u);   // len2 ~ 1.00008
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[1.00006,0,0])"))), R);     // len2 ~ 1.00012
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0.99996,0,0])"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0.99994,0,0])"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[1e-9,0,0])"))), R);       // 非零且非单位
    CHECK_EQ(pload(pdoc(chain_preset(R"("directional_force_dir_local":[0.6,0.8,0.0001])"))), 0u);
    // weight >= 1e-6f（位模式 0x358637bd）：边界两侧
    PresetLibrary lib;
    const std::string w_ok = "\"weight\":\"" + hx(tfw::ffrom(0x358637bdu)) + "\"";
    const std::string w_lo = "\"weight\":\"" + hx(tfw::ffrom(0x358637bcu)) + "\"";
    CHECK_EQ(pload(pdoc(node_preset(w_ok), "hex_f32"), &lib), 0u);
    CHECK_BITS(lib.presets[0].find("weight")->value.f[0], tfw::ffrom(0x358637bdu));
    CHECK_EQ(pload(pdoc(node_preset(w_lo), "hex_f32")), R);
    CHECK_EQ(pload(pdoc(node_preset(R"("weight":0.000001)"))), 0u);
    // move_cancel == -1 或 [0, 1]
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-1)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-0.9999)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-1.0001)"))), R);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":0)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":1)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":1.0001)"))), R);
    // local_correction：只查 16 个分量有限（不要求底行 (0,0,0,1)，也不要求正交）
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0])"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[5,-3,2,1,0,0,0,0,9,9,9,9,7,7,7,7])"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0])"))),
             static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,"0x0p+0"])"))),
             static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // 其余系数区间；成对约束
    CHECK_EQ(pload(pdoc(node_preset(R"("inertia_cancel":0,"collision_radius":0,"directional_force_scale":0)"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[0,1],"hinge_max":[0,0.5])"))), static_cast<uint32_t>(CODE_HINGE_ORDER));
    // 拓扑相关校验（has_terminal_bone == 0 的未使用字段、orient_ref.enabled == 1 的底行）不在预设里做
    CHECK_EQ(pload(pdoc(node_preset(R"("local_correction":[1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16])"))), 0u);
}

TEST(q0063_negative_zero_follows_field_domains) {
    // 核心字段按数值比较：允许 -0.0f（默认选项）
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":-0.0,"stiffness":-0.0,"wind_coeff":-0.0,"chain_friction":-0.0)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("root_radius":-0.0,"terminal_length":-0.0,"air_resistance":-0.0,"wetness":-0.0)"))), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("move_cancel":-0.0,"local_root_offset":[-0.0,-0.0,-0.0])"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("rest_length":-0.0,"collision_radius":-0.0,"inertia_cancel":-0.0)"))), 0u);
    CHECK_EQ(pload(pdoc(node_preset(R"("hinge_min":[-0.0,-0.0],"hinge_max":[0.0,0.0])"))), 0u);  // -0.0 <= +0.0
    CHECK_EQ(pload(pdoc(R"({"id":"c","scope":"collider","params":{"radius":-0.0}})")), 0u);
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":"-0x0p+0")"), "hex_f32")), 0u);
    // 扩展字段按各扩展的定义域：X4 friction / tangential_friction 拒收 -0.0f
    const std::string x4 = R"("extension":{"extension_id":4,"version":1})";
    auto x4p = [&](const std::string& params, const std::string& enc = "decimal_shortest") {
        return pload(pdoc(R"({"id":"e","scope":"extension",)" + x4 + R"(,"params":{)" + params + "}}", enc));
    };
    CHECK_EQ(x4p(R"("friction":0.0)"), 0u);
    CHECK_EQ(x4p(R"("friction":0.5)"), 0u);
    CHECK_EQ(x4p(R"("friction":-0.0)"), static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
    CHECK_EQ(x4p(R"("tangential_friction":-0.0)"), static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
    CHECK_EQ(x4p(R"("friction":"-0x0p+0")", "hex_f32"), static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
    CHECK_EQ(x4p(R"("friction":-0.5)"), static_cast<uint32_t>(CODE_OUT_OF_RANGE));
    // 工具层选项 reject_negative_zero 仍可额外收紧核心字段（规格不规定）
    PresetLoadOptions opt;
    opt.reject_negative_zero = true;
    CHECK_EQ(pload(pdoc(chain_preset(R"("gravity":-0.0)")), nullptr, opt), static_cast<uint32_t>(DOC_NEGATIVE_ZERO));
}

// ================================================================ ：骨骼名非法 UTF-8、BOM、重复键

static std::string grp2(const NameRuleTable& t, const std::string& name) {
    NameRuleMatch m = match_name_rules(t, name);
    return m.assigned ? t.rules[static_cast<size_t>(m.rule_index)].group : "-";
}

TEST(q0064_bone_name_invalid_bytes_are_one_fffd_each) {
    NameRuleTable one = make_table(rule("a", q("\\ufffd"), "exact", "one"));
    NameRuleTable two = make_table(rule("a", q("\\ufffd\\ufffd"), "exact", "two"));
    NameRuleTable three = make_table(rule("a", q("\\ufffd\\ufffd\\ufffd"), "exact", "three"));
    NameRuleTable four = make_table(rule("a", q("\\ufffd\\ufffd\\ufffd\\ufffd"), "exact", "four"));
    // 单个孤立字节
    CHECK(grp2(one, "\xFF") == "one");
    CHECK(grp2(one, "\x80") == "one");   // 孤立续字节
    CHECK(grp2(one, "\xC0") == "one");
    CHECK(grp2(one, "\xF5") == "one");
    CHECK(grp2(one, "\xEF\xBF\xBD") == "one");  // 合法的 U+FFFD 本身同样是一个标量值
    CHECK(grp2(one, "\xFF\xFF") == "-");
    // 截断序列：每个字节各一个 U+FFFD（不合并成一个）
    CHECK(grp2(two, "\xE2\x82") == "two");              // 缺最后一字节的 3 字节序列
    CHECK(grp2(two, "\xFF\xFF") == "two");
    CHECK(grp2(two, "\xC0\x80") == "two");              // 过长编码
    CHECK(grp2(two, "\xC2") == "-");
    CHECK(grp2(three, "\xF0\x9F\x98") == "three");      // 缺最后一字节的 4 字节序列
    CHECK(grp2(three, "\xED\xA0\x80") == "three");      // UTF-16 代理码点的编码
    CHECK(grp2(four, "\xF4\x90\x80\x80") == "four");    // 超过 U+10FFFF
    // 非法字节与合法标量混排
    NameRuleTable mix = make_table(rule("a", q("a\\ufffd\\ufffdb"), "exact", "mix"));
    CHECK(grp2(mix, std::string("a\xE2\x82" "b")) == "mix");
    CHECK(grp2(mix, std::string("ab")) == "-");
    // 非法字节后面紧跟合法字符：只替换非法字节本身
    NameRuleTable tail = make_table(rule("a", q("\\ufffdA"), "exact", "tail"));
    CHECK(grp2(tail, "\xE2" "A") == "tail");
    // prefix / suffix / glob 同样按替换后的标量序列
    NameRuleTable pre = make_table(rule("a", q("\\ufffd\\ufffd"), "prefix", "pre") + "," +
                                   rule("b", q("*\\ufffd"), "glob", "glob"));
    CHECK(grp2(pre, "\xE2\x82xyz") == "pre");
    CHECK(grp2(pre, "xyz\xFF") == "glob");
    // 内嵌 NUL 也是合法标量
    NameRuleTable nul = make_table(rule("a", q("a\\u0000b"), "exact", "nul"));
    CHECK(grp2(nul, std::string("a\0b", 3)) == "nul");
    // 大小写不敏感规则下，U+FFFD 折叠后不变
    NameRuleTable ci = make_table(rule("a", q("\\ufffd"), "exact", "ci", R"("case_sensitive":false)"));
    CHECK(grp2(ci, "\xFF") == "ci");
}

TEST(q0064_rule_pattern_with_invalid_utf8_rejects_whole_document) {
    // 规则表自身的 pattern 含非法 UTF-8：文档不是合法 RFC 8259 文本，整份拒收（在 JSON 解析层）
    const std::string bad_bytes[] = {"\xFF", "\xC0\x80", "\xE2\x82", "\xED\xA0\x80", "\x80", "\xF4\x90\x80\x80"};
    for (const std::string& b : bad_bytes) {
        std::string doc = ndoc(rule("a", "\"x" + b + "y\"", "exact", "g"));
        json::Value v;
        Error e;
        CHECK(!parse_document_text(doc.data(), doc.size(), v, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_INVALID_UTF8));
    }
    // 转义写出的孤立代理项同样不是合法 Unicode 文本
    std::string lone = ndoc(rule("a", q("\\ud800"), "exact", "g"));
    json::Value v;
    Error e;
    CHECK(!parse_document_text(lone.data(), lone.size(), v, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_BAD_SURROGATE));
    // 合法的 UTF-8 / 代理对仍然接受
    CHECK_EQ(nload(ndoc(rule("a", q("\\ud83d\\ude00"), "exact", "g"))), 0u);
    CHECK_EQ(nload(ndoc(rule("a", "\"\xF0\x9F\x98\x80\"", "exact", "g"))), 0u);
    // 其它字符串（id、group、preset）里的非法 UTF-8 同样在解析层拒收
    std::string bad_group =
        ndoc(std::string(R"({"id":"a","pattern":"x","pattern_kind":"exact","group":"g)") + "\xFF" + "\"}");
    CHECK(!parse_document_text(bad_group.data(), bad_group.size(), v, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_INVALID_UTF8));
}

TEST(q0064_bom_and_duplicate_keys_rejected_for_all_three_kinds) {
    const std::string asset = read_file(repo_root() + "/examples/minimal.miyura");
    CHECK(!asset.empty());
    const std::string docs[3] = {asset, pdoc(""), ndoc("")};
    for (const std::string& d : docs) {
        json::Value v;
        Error e;
        CHECK(parse_document_text(d.data(), d.size(), v, e));  // 基线：无 BOM 可读
        std::string with_bom = "\xEF\xBB\xBF" + d;
        CHECK(!parse_document_text(with_bom.data(), with_bom.size(), v, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(DOC_BOM_NOT_ALLOWED));
        CHECK_EQ(e.offset, static_cast<uint64_t>(0));
        // 两个 BOM、半个 BOM、BOM 在中间：都不是合法文档（BOM 专属错误码只用于开头完整 BOM）
        std::string two = "\xEF\xBB\xBF\xEF\xBB\xBF" + d;
        CHECK(!parse_document_text(two.data(), two.size(), v, e));
        std::string half = "\xEF\xBB" + d;
        CHECK(!parse_document_text(half.data(), half.size(), v, e));
        std::string mid = d;
        mid.insert(1, "\xEF\xBB\xBF");
        CHECK(!parse_document_text(mid.data(), mid.size(), v, e));
        CHECK(e.code != static_cast<uint32_t>(DOC_BOM_NOT_ALLOWED));
    }
    // 角色资产文本入口：BOM 同样拒收
    std::string with_bom = "\xEF\xBB\xBF" + asset;
    AssetDocument ad;
    Error e;
    CHECK(!load_asset_text(with_bom.data(), with_bom.size(), ad, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(DOC_BOM_NOT_ALLOWED));
    CHECK(load_asset_text(asset.data(), asset.size(), ad, e));

    // 任一对象内的重复键：顶层、嵌套对象、自由键对象、params、display、转义后相同的键
    const std::string dup_asset[] = {
        replace_first(asset, "\"schema\": \"miyura.asset/1\",", "\"schema\": \"miyura.asset/1\", \"schema\": \"miyura.asset/1\","),
        replace_first(asset, "\"has_external_parent\": 1,", "\"has_external_parent\": 1, \"has_external_parent\": 1,"),
        replace_first(asset, "\"orient_ref\": {", "\"orient_ref\": { \"enabled\": 0,"),
        replace_first(asset, "\"bone_id\": 0, \"name\": \"root\"", "\"bone_id\": 0, \"bone_id\": 0, \"name\": \"root\""),
        replace_first(asset, "\"model\": {", "\"model\": { \"chains\": [],"),
        replace_first(asset, "\"major\": 1,", "\"major\": 1, \"\\u006dajor\": 2,"),  // "\u006d" = "m"
    };
    for (const std::string& d : dup_asset) {
        json::Value v;
        CHECK(!parse_document_text(d.data(), d.size(), v, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
        CHECK(!load_asset_text(d.data(), d.size(), ad, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
    }
    std::string free_dup = replace_first(asset, "\"bone_table\": [", "\"editor\": {\"a\": {\"k\": 1, \"k\": 2}},\n  \"bone_table\": [");
    CHECK(!load_asset_text(free_dup.data(), free_dup.size(), ad, e));
    CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
    const std::string dup_pre[] = {
        pdoc(chain_preset(R"("gravity":1,"gravity":2)")),
        pdoc("", "decimal_shortest", R"(,"editor":{"x":1,"x":2})"),
        pdoc(chain_preset(R"("gravity":1)").substr(0, chain_preset(R"("gravity":1)").size() - 1) + R"(,"display":{"n":1,"n":2}})"),
        pdoc("", "decimal_shortest", R"(,"presets":[])"),
    };
    for (const std::string& d : dup_pre) {
        json::Value v;
        CHECK(!parse_document_text(d.data(), d.size(), v, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
    }
    const std::string dup_nr[] = {
        ndoc(rule("a", q("x"), "exact", "g", R"("display":{"k":1,"k":1})")),
        ndoc(rule("a", q("x"), "exact", "g", R"("group":"h")")),
        ndoc("", R"(,"user_data":{"q":{"r":1,"r":1}})"),
    };
    for (const std::string& d : dup_nr) {
        json::Value v;
        CHECK(!parse_document_text(d.data(), d.size(), v, e));
        CHECK_EQ(e.code, static_cast<uint32_t>(CODE_JSON_DUPLICATE_KEY));
    }
}

// ================================================================ ：model 子树读写与角色资产

static MiyuraTimeAdapterConfig manual_time() {
    MiyuraTimeAdapterConfig t{};
    t.struct_size = sizeof t;
    t.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    return t;
}

static uint32_t aload(const std::string& text, AssetDocument* out = nullptr, Error* eo = nullptr) {
    AssetDocument d;
    Error e;
    bool ok = load_asset_text(text.data(), text.size(), d, e);
    if (eo) *eo = e;
    if (ok && out) *out = std::move(d);
    return ok ? 0 : e.code;
}

TEST(q0028_example_loads_validates_creates_and_steps) {
    const std::string text = read_file(repo_root() + "/examples/minimal.miyura");
    CHECK(!text.empty());
    AssetDocument d;
    Error e;
    CHECK(load_asset_text(text.data(), text.size(), d, e));
    CHECK_EQ(d.abi_major, 1u);
    CHECK_EQ(d.profile_version, 1u);
    CHECK(d.extensions.empty());
    CHECK(d.float_encoding == FloatEncoding::DecimalShortest);
    CHECK_EQ(d.bones.size(), static_cast<size_t>(2));
    CHECK(d.bones[1].bone_id == 1u && d.bones[1].name == "head");
    // 1 链、2 节点（只列非根节点 1 个）、1 个静态球体
    CHECK_EQ(d.model.desc.chain_count, 1u);
    const MiyuraChainDesc& c = d.model.desc.chains[0];
    CHECK_EQ(c.struct_size, static_cast<uint32_t>(sizeof(MiyuraChainDesc)));
    CHECK_EQ(c.node_count, 2u);
    CHECK_EQ(c.primary_collider_count, 1u);
    CHECK_EQ(c.secondary_env_collider_count, 0u);
    CHECK_EQ(c.target_chain_index, -1);
    CHECK_BITS(c.root_radius, 0.02f);
    CHECK_BITS(c.nodes[0].rest_length, 0.1f);
    CHECK_BITS(c.nodes[0].hinge_min[0], -0.5f);
    CHECK_EQ(c.nodes[0].struct_size, static_cast<uint32_t>(sizeof(MiyuraNodeDesc)));
    CHECK_EQ(c.primary_colliders[0].type, 1u);
    CHECK_EQ(c.primary_colliders[0].bone_id_b, static_cast<uint32_t>(MIYURA_BONE_ID_NONE));

    // 经 miyura_validate_config
    MiyuraErrorDetail det{};
    det.struct_size = sizeof det;
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, &det) == MIYURA_OK);
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, nullptr) == MIYURA_OK);

    // 创建实例、预热、步进
    std::vector<MiyuraExtensionSelection> sel;
    MiyuraInstanceConfig cfg;
    make_asset_config(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, sel, cfg);
    MiyuraInstance* inst = nullptr;
    CHECK(miyura_create(&cfg, &inst) == MIYURA_OK);
    if (!inst) return;
    MiyuraInstanceLayout il{};
    il.struct_size = sizeof il;
    CHECK(miyura_query_instance_layout(inst, &il) == MIYURA_OK);
    CHECK(il.chain_count == 1u && il.external_parent_count == 1u && il.collision_bone_count == 1u);

    MiyuraMat4x4 parent{};
    parent.m[0] = parent.m[5] = parent.m[10] = parent.m[15] = 1.0f;
    MiyuraBoneTransform bone{};
    bone.bone_id = 1;
    bone.transform = parent;
    MiyuraChainFrameControl ctl{};
    ctl.struct_size = sizeof ctl;
    ctl.scale = {1, 1, 1};
    ctl.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -100.0f, -100.0f};
    std::vector<MiyuraVec3> pos(il.total_node_count);
    std::vector<MiyuraMat4x4> mu(il.total_node_count), ms(il.total_node_count), tu(1), ts(1);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.node_capacity = il.total_node_count;
    out.terminal_capacity = il.total_terminal_count;
    out.node_positions = pos.data();
    out.node_matrices_unscaled = mu.data();
    out.node_matrices_scaled = ms.data();
    out.terminal_matrices_unscaled = il.total_terminal_count ? tu.data() : nullptr;
    out.terminal_matrices_scaled = il.total_terminal_count ? ts.data() : nullptr;

    MiyuraWarmupInput win{};
    win.struct_size = sizeof win;
    win.external_parent_count = 1;
    win.chain_count = 1;
    win.collision_bone_count = 1;
    win.external_parent_transforms = &parent;
    win.chains = &ctl;
    win.collision_bones = &bone;
    CHECK(miyura_warmup(inst, &win, 3, &out) == MIYURA_OK);
    for (uint64_t fr = 1; fr <= 5; ++fr) {  // frame_index == completed_steps + 1
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = fr;
        in.dt = 1.0f;
        in.external_parent_count = 1;
        in.chain_count = 1;
        in.collision_bone_count = 1;
        in.external_parent_transforms = &parent;
        in.chains = &ctl;
        in.collision_bones = &bone;
        const MiyuraStatus st = miyura_step(inst, &in, &out);
        CHECK(st == MIYURA_OK);
    }
    for (const MiyuraVec3& p : pos) CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    miyura_destroy(inst);
}

TEST(q0028_reading_does_not_validate_core_domains) {
    // 读取只做键名 / 类型 / 宽度 / 数组长度；值域由 miyura_validate_config 判
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    AssetDocument d;
    CHECK_EQ(aload(replace_first(base, "\"weight\": 1,", "\"weight\": 0,"), &d), 0u);
    MiyuraErrorDetail det{};
    det.struct_size = sizeof det;
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, &det) == MIYURA_ERR_INVALID_DOMAIN);
    // 枚举值越界但仍在 uint8 宽度内：读取接受，核心判 UNKNOWN_FLAG_OR_ENUM
    CHECK_EQ(aload(replace_first(base, "\"collision_mode\": 0,", "\"collision_mode\": 7,"), &d), 0u);
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, nullptr) == MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    // 未使用字段按零写出，非零由核心判 INVALID_ARGUMENT（has_terminal_bone == 0 时 terminal_length 非零）
    CHECK_EQ(aload(replace_first(base, "\"terminal_length\": 0,", "\"terminal_length\": 0.5,"), &d), 0u);
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, nullptr) == MIYURA_ERR_INVALID_ARGUMENT);
    // 未使用的朝向参考（enabled == 0）下，局部修正矩阵非零同样交给核心
    CHECK_EQ(aload(replace_first(base, "\"local_correction\": [0, 0,", "\"local_correction\": [1, 0,"), &d), 0u);
    CHECK(validate_asset_document(d, manual_time(), MIYURA_RUN_MODE_REFERENCE, nullptr) == MIYURA_ERR_INVALID_ARGUMENT);
}

// 删除一整行：该行去掉缩进后以 key 开头
static std::string erase_line(const std::string& s, const std::string& key) {
    std::string out;
    size_t pos = 0;
    bool done = false;
    while (pos < s.size()) {
        size_t nl = s.find('\n', pos);
        size_t end = nl == std::string::npos ? s.size() : nl + 1;
        std::string line = s.substr(pos, end - pos);
        size_t k = line.find_first_not_of(' ');
        if (!done && k != std::string::npos && line.compare(k, key.size(), key) == 0) done = true;
        else out += line;
        pos = end;
    }
    CHECK(done);
    return out;
}

TEST(q0028_unknown_keys_rejected_in_every_non_free_object) {
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    const uint32_t U = CODE_UNKNOWN_FIELD;
    const std::string z = "\"zzz\": 0, ";
    auto ins_before = [&](const char* anchor) { return replace_first(base, anchor, z + anchor); };
    auto ins_after = [&](const char* anchor) { return replace_first(base, anchor, std::string(anchor) + " \"zzz\": 0,"); };
    CHECK_EQ(aload(ins_before("\"schema\": \"miyura.asset/1\",")), U);
    CHECK_EQ(aload(ins_before("\"profile_version\": 1,")), U);
    CHECK_EQ(aload(ins_before("\"major\": 1,")), U);
    CHECK_EQ(aload(ins_before("\"handedness\": \"right\",")), U);
    CHECK_EQ(aload(ins_after("{ \"bone_id\": 0,")), U);
    CHECK_EQ(aload(ins_after("\"model\": {")), U);
    CHECK_EQ(aload(ins_before("\"has_external_parent\": 1,")), U);
    CHECK_EQ(aload(ins_after("\"parent_ref\": {")), U);
    CHECK_EQ(aload(ins_before("\"rest_length\": 0.1,")), U);
    CHECK_EQ(aload(ins_after("\"orient_ref\": {")), U);
    CHECK_EQ(aload(ins_after("\"target_n\": {")), U);
    CHECK_EQ(aload(ins_after("\"target_r\": {")), U);
    CHECK_EQ(aload(ins_before("\"type\": 1,")), U);
    CHECK_EQ(aload(replace_first(base, "\"extensions\": [],",
                                 "\"extensions\": [{\"extension_id\":1,\"version\":1,\"params\":\"\",\"zzz\":0}],")), U);
    CHECK_EQ(aload(replace_first(base, "\"companions\": []",
                                 "\"companions\": [{\"chain_index\":0,\"node_index\":1,\"zzz\":0}]")), U);
    // 本册约定省略的键：写出来也是未知键
    const char* omitted_chain[] = {"struct_size", "reserved0", "reserved1", "node_count", "primary_collider_count",
                                   "secondary_env_collider_count", "primary_collider_min_node", "min_nodes"};  // flags 已登记
    for (const char* k : omitted_chain)
        CHECK_EQ(aload(replace_first(base, "\"has_external_parent\": 1,",
                                     std::string("\"") + k + "\": 0, \"has_external_parent\": 1,")),
                 U);
    const char* omitted_node[] = {"struct_size", "reserved", "companion_count", "companions_count"};
    for (const char* k : omitted_node)
        CHECK_EQ(aload(replace_first(base, "\"rest_length\": 0.1,", std::string("\"") + k + "\": 0, \"rest_length\": 0.1,")), U);
    CHECK_EQ(aload(replace_first(base, "\"model\": {", "\"model\": { \"chain_count\": 1,")), U);
    CHECK_EQ(aload(replace_first(base, "\"model\": {", "\"model\": { \"struct_size\": 16,")), U);
    CHECK_EQ(aload(replace_first(base, "\"target_n\": {", "\"target_n\": { \"reserved\": 0,")), U);
    CHECK_EQ(aload(replace_first(base, "\"orient_ref\": {", "\"orient_ref\": { \"reserved\": 0,")), U);
    // 键名大小写敏感，且必须逐字取字段名
    CHECK_EQ(aload(replace_first(base, "\"gravity\"", "\"Gravity\"")), U);
    CHECK_EQ(aload(replace_first(base, "\"rest_length\"", "\"restLength\"")), U);
    // 自由键对象：editor / user_data / import_provenance 任意嵌套键接受
    const std::string free_doc = replace_first(
        replace_first(base, "\"bone_table\": [", "\"editor\": {\"ui\": {\"zzz\": [1, {\"deep\": null}]}},\n  \"user_data\": {\"zzz\": 1},\n  \"bone_table\": ["),
        "\"extensions\": [],", "\"extensions\": [], \"import_provenance\": {\"tool\": {\"zzz\": 1}},");
    AssetDocument d;
    CHECK_EQ(aload(free_doc, &d), 0u);
    CHECK(d.has_editor && d.has_user_data && d.has_import_provenance);
    CHECK_EQ(aload(replace_first(base, "\"bone_table\": [", "\"editor\": 1,\n  \"bone_table\": [")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // migration_history：必填数组，元素键未定，非空数组不校验元素
    CHECK_EQ(aload(replace_first(base, "\"migration_history\": []", "\"migration_history\": [{\"any\": 1}, 2, \"x\"]"), &d), 0u);
    CHECK_EQ(d.migration_history_count, 3u);
    CHECK_EQ(aload(replace_first(base, "\"migration_history\": []", "\"migration_history\": {}")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(aload(replace_first(base, "\"migration_history\": []", "\"migration_history\": null")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(aload(replace_first(base, ",\n    \"migration_history\": []", "")), static_cast<uint32_t>(CODE_MISSING_REQUIRED));
}

TEST(q0028_required_keys_all_present) {
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    const uint32_t M = CODE_MISSING_REQUIRED;
    const char* top[] = {"\"schema\":", "\"float_encoding\":"};
    for (const char* k : top) CHECK_EQ(aload(erase_line(base, k)), M);
    const char* meta[] = {"\"created_abi\":", "\"profile_version\":", "\"extensions\":"};
    for (const char* k : meta) CHECK_EQ(aload(erase_line(base, k)), M);
    const char* chain[] = {"\"has_external_parent\":", "\"collision_mode\":", "\"compute_mode\":", "\"first_pass_priority\":",
                           "\"stage_a_refresh_matrices\":", "\"has_terminal_bone\":", "\"parent_ref\":", "\"target_chain_index\":",
                           "\"root_radius\":", "\"terminal_length\":", "\"local_root_offset\":", "\"base_root_rotation\":",
                           "\"init_root_rotation\":", "\"directional_force_dir_local\":", "\"gravity\":", "\"stiffness\":",
                           "\"wind_coeff\":", "\"chain_friction\":", "\"air_resistance\":", "\"wetness\":", "\"move_cancel\":"};
    for (const char* k : chain) CHECK_EQ(aload(erase_line(base, k)), M);
    const char* node[] = {"\"rest_length\":", "\"collision_radius\":", "\"weight\":", "\"inertia_cancel\":",
                          "\"rest_local_target\":", "\"directional_force_mag\":", "\"directional_force_scale\":", "\"hinge_min\":",
                          "\"hinge_max\":", "\"rotation_axis_order\":", "\"companions\":"};
    for (const char* k : node) CHECK_EQ(aload(erase_line(base, k)), M);
    const char* orient[] = {"\"enabled\":", "\"target_n\":", "\"target_u\":", "\"target_d\":", "\"target_l\":", "\"target_r\":"};
    for (const char* k : orient) CHECK_EQ(aload(erase_line(base, k)), M);  // 未启用的朝向参考也必须写全
    const char* coll[] = {"\"type\":", "\"bone_id_a\":", "\"bone_id_b\":", "\"radius\":", "\"point_a\":"};
    for (const char* k : coll) CHECK_EQ(aload(erase_line(base, k)), M);
    // 嵌套对象的必填键
    CHECK_EQ(aload(replace_first(base, "\"parent_ref\": { \"chain_index\": 0,", "\"parent_ref\": {")), M);
    CHECK_EQ(aload(replace_first(base, "\"parent_ref\": { \"chain_index\": 0, \"node_index\": 0, \"is_terminal\": 0 }",
                                 "\"parent_ref\": { \"chain_index\": 0, \"node_index\": 0 }")), M);
    // model 的键必须是 chains
    CHECK_EQ(aload(replace_first(base, "\"chains\": [", "\"chainz\": [")), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
}

TEST(q0028_value_shapes_and_widths) {
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    const uint32_t T = CODE_TYPE_MISMATCH, R = CODE_OUT_OF_RANGE;
    auto rep = [&](const char* a, const char* b) { return aload(replace_first(base, a, b)); };
    // 整数 / 枚举字段：JSON 整数，宽度按结构体字段
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": 1.0,"), T);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": 1e0,"), T);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": true,"), T);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": \"1\","), T);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": 255,"), 0u);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": 256,"), R);
    CHECK_EQ(rep("\"has_external_parent\": 1,", "\"has_external_parent\": -1,"), R);
    CHECK_EQ(rep("\"rotation_axis_order\": 0,", "\"rotation_axis_order\": 256,"), R);
    CHECK_EQ(rep("\"is_terminal\": 0 }", "\"is_terminal\": 256 }"), R);
    CHECK_EQ(rep("\"bone_id_a\": 1,", "\"bone_id_a\": 4294967296,"), R);
    CHECK_EQ(rep("\"bone_id_a\": 1,", "\"bone_id_a\": 4294967295,"), 0u);
    CHECK_EQ(rep("\"type\": 1,", "\"type\": -1,"), R);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": 0,"), 0u);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": -2147483648,"), 0u);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": -2147483649,"), R);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": 2147483647,"), 0u);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": 2147483648,"), R);
    CHECK_EQ(rep("\"target_chain_index\": -1,", "\"target_chain_index\": -1.5,"), T);
    // 浮点字段：decimal_shortest 要 JSON 数字
    CHECK_EQ(rep("\"gravity\": 0.5,", "\"gravity\": \"0.5\","), T);
    CHECK_EQ(rep("\"gravity\": 0.5,", "\"gravity\": \"0x1p-1\","), T);
    CHECK_EQ(rep("\"gravity\": 0.5,", "\"gravity\": null,"), T);
    CHECK_EQ(rep("\"gravity\": 0.5,", "\"gravity\": 1e999,"), static_cast<uint32_t>(CODE_JSON_NUMBER_OUT_OF_RANGE));
    // float[k] 长度
    CHECK_EQ(rep("\"local_root_offset\": [0, 0, 0],", "\"local_root_offset\": [0, 0],"), static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(rep("\"hinge_min\": [-0.5, -0.5],", "\"hinge_min\": [-0.5, -0.5, 0],"), static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(rep("\"local_correction\": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]",
                 "\"local_correction\": [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]"),
             static_cast<uint32_t>(DOC_BAD_ARRAY_LENGTH));
    CHECK_EQ(rep("\"local_root_offset\": [0, 0, 0],", "\"local_root_offset\": {},"), T);
    CHECK_EQ(rep("\"companions\": []", "\"companions\": {}"), T);
    // 顶层与信封
    CHECK_EQ(rep("\"float_encoding\": \"decimal_shortest\"", "\"float_encoding\": \"decimal\""), static_cast<uint32_t>(CODE_BAD_ENUM));
    CHECK_EQ(rep("\"float_encoding\": \"decimal_shortest\"", "\"float_encoding\": 1"), T);
    CHECK_EQ(rep("\"profile_version\": 1", "\"profile_version\": 3"), static_cast<uint32_t>(DOC_UNSUPPORTED_PROFILE));
    // 档案 2 受支持，但每条链须显式给出 retention_k
    CHECK_EQ(rep("\"profile_version\": 1", "\"profile_version\": 2"), static_cast<uint32_t>(DOC_MODEL_EXT_FIELD));
    CHECK_EQ(rep("\"profile_version\": 1", "\"profile_version\": 1.5"), T);
    CHECK_EQ(rep("\"major\": 1", "\"major\": 65536"), R);
    CHECK_EQ(rep("\"schema\": \"miyura.asset/1\"", "\"schema\": \"miyura.asset/2\""), static_cast<uint32_t>(DOC_UNKNOWN_SCHEMA));
    // coordinate_system 精确匹配
    CHECK_EQ(rep("\"handedness\": \"right\"", "\"handedness\": \"left\""), static_cast<uint32_t>(DOC_BAD_COORDINATE_SYSTEM));
    CHECK_EQ(rep("\"up_axis\": \"+Y\"", "\"up_axis\": \"+Z\""), static_cast<uint32_t>(DOC_BAD_COORDINATE_SYSTEM));
    CHECK_EQ(rep("\"bone_axis\": \"+X\"", "\"bone_axis\": \"x\""), static_cast<uint32_t>(DOC_BAD_COORDINATE_SYSTEM));
    CHECK_EQ(rep("\"unit\": \"meter\"", "\"unit\": \"cm\""), static_cast<uint32_t>(DOC_BAD_COORDINATE_SYSTEM));
    CHECK_EQ(rep("\"unit\": \"meter\"", "\"unit\": 1"), T);
    // bone_table
    CHECK_EQ(rep("{ \"bone_id\": 1, \"name\": \"head\" }", "{ \"bone_id\": 0, \"name\": \"head\" }"), static_cast<uint32_t>(DOC_BAD_BONE_TABLE));
    CHECK_EQ(rep("{ \"bone_id\": 1, \"name\": \"head\" }", "{ \"bone_id\": 4294967295, \"name\": \"head\" }"),
             static_cast<uint32_t>(DOC_BAD_BONE_TABLE));
    CHECK_EQ(rep("{ \"bone_id\": 1, \"name\": \"head\" }", "{ \"bone_id\": 1, \"name\": 5 }"), T);
    CHECK_EQ(rep("{ \"bone_id\": 1, \"name\": \"head\" }", "{ \"bone_id\": 1, \"name\": \"\" }"), 0u);  // 名称仅用于宿主绑定
    // 扩展项：params 小写偶数长度十六进制、编号版本须受支持
    AssetDocument d;
    const char* ext0 = "\"extensions\": [],";
    auto ext = [&](const char* body) { return aload(replace_first(base, ext0, std::string("\"extensions\": [") + body + "],"), &d); };
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"01ab\"}"), 0u);
    CHECK_EQ(d.extensions.size(), static_cast<size_t>(1));
    CHECK(d.extensions[0].params.size() == 2 && d.extensions[0].params[0] == 1 && d.extensions[0].params[1] == 171);
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"\"}"), 0u);
    CHECK(d.extensions[0].params.empty());
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"01AB\"}"), static_cast<uint32_t>(DOC_BAD_PARAMS_HEX));
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"1ab\"}"), static_cast<uint32_t>(DOC_BAD_PARAMS_HEX));
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"0g\"}"), static_cast<uint32_t>(DOC_BAD_PARAMS_HEX));
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":\"0x01\"}"), static_cast<uint32_t>(DOC_BAD_PARAMS_HEX));
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":1,\"params\":1}"), T);
    CHECK_EQ(ext("{\"extension_id\":1,\"version\":2,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    // X4 接受版本 1、2，版本 3 仍拒收；写出照原版本
    CHECK_EQ(ext("{\"extension_id\":4,\"version\":1,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":4,\"version\":2,\"params\":\"\"}"), 0u);
    CHECK_EQ(d.extensions[0].version, 2u);
    {
        std::string w;
        CHECK(write_asset_document(d, w));
        AssetDocument d2;
        CHECK_EQ(aload(w, &d2), 0u);
        CHECK(d2.extensions.size() == 1 && d2.extensions[0].extension_id == 4u && d2.extensions[0].version == 2u);
    }
    // X4 第 3、4 版、X7 第 2 版、X11、X12 放行；超出版本集合仍拒收
    CHECK_EQ(ext("{\"extension_id\":4,\"version\":3,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":4,\"version\":4,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":7,\"version\":2,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":11,\"version\":1,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":12,\"version\":1,\"params\":\"\"}"), 0u);
    CHECK_EQ(ext("{\"extension_id\":4,\"version\":5,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(ext("{\"extension_id\":7,\"version\":3,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(ext("{\"extension_id\":12,\"version\":2,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(ext("{\"extension_id\":13,\"version\":1,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(ext("{\"extension_id\":32767,\"version\":1,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
    CHECK_EQ(ext("{\"extension_id\":2147483648,\"version\":1,\"params\":\"\"}"), static_cast<uint32_t>(DOC_UNSUPPORTED_EXTENSION));
}

// ---- 随机模型：往返逐位无损

static uint32_t g_rs = 0x1234567u;
static uint32_t rn() {
    g_rs = g_rs * 1664525u + 1013904223u;
    return g_rs ^ (g_rs >> 13);
}
static float rf() {
    uint32_t b = rn();
    switch (b % 9) {
        case 0: return -0.0f;
        case 1: return tfw::ffrom(0x7f7fffffu);
        case 2: return tfw::ffrom(0x00000001u);
        case 3: return tfw::ffrom(0x00800000u);
        case 4: return 0.0f;
        case 5: return -tfw::ffrom(0x7f7fffffu);
        default: {
            uint32_t x = rn();
            if (((x >> 23) & 0xFFu) == 0xFFu) x &= ~(1u << 30);
            return tfw::ffrom(x);
        }
    }
}
static MiyuraVec3 rv3() { return {rf(), rf(), rf()}; }
static MiyuraNodeRef rref() {
    MiyuraNodeRef r{};
    r.chain_index = rn();
    r.node_index = rn();
    r.is_terminal = static_cast<uint8_t>(rn());
    return r;
}

static void fill_random_model(AssetModel& m, uint32_t chains) {
    for (uint32_t c = 0; c < chains; ++c) {
        MiyuraChainDesc ch{};
        ch.struct_size = sizeof ch;
        ch.has_external_parent = static_cast<uint8_t>(rn());
        ch.collision_mode = static_cast<uint8_t>(rn());
        ch.compute_mode = static_cast<uint8_t>(rn());
        ch.first_pass_priority = static_cast<uint8_t>(rn());
        ch.stage_a_refresh_matrices = static_cast<uint8_t>(rn());
        ch.has_terminal_bone = static_cast<uint8_t>(rn());
        ch.parent_ref = rref();
        ch.node_count = 1 + (rn() % 5);  // 1..5：含 nodes 为空的情形
        ch.target_chain_index = static_cast<int32_t>(rn());
        ch.root_radius = rf();
        ch.terminal_length = rf();
        ch.local_root_offset = rv3();
        ch.base_root_rotation = rv3();
        ch.init_root_rotation = rv3();
        ch.directional_force_dir_local = rv3();
        ch.gravity = rf();
        ch.stiffness = rf();
        ch.wind_coeff = rf();
        ch.chain_friction = rf();
        ch.air_resistance = rf();
        ch.wetness = rf();
        ch.move_cancel = rf();
        ch.primary_collider_count = rn() % 4;
        ch.secondary_env_collider_count = rn() % 3;
        for (uint32_t i = 0; i + 1 < ch.node_count; ++i) {
            MiyuraNodeDesc n{};
            n.struct_size = sizeof n;
            n.rest_length = rf();
            n.collision_radius = rf();
            n.weight = rf();
            n.inertia_cancel = rf();
            n.rest_local_target = rv3();
            n.directional_force_mag = rf();
            n.directional_force_scale = rf();
            n.hinge_min[0] = rf();
            n.hinge_min[1] = rf();
            n.hinge_max[0] = rf();
            n.hinge_max[1] = rf();
            n.rotation_axis_order = static_cast<uint8_t>(rn());
            n.companion_count = rn() % 3;
            for (uint32_t k = 0; k < n.companion_count; ++k) m.companions.push_back({rn(), rn()});
            n.orient_ref.enabled = static_cast<uint8_t>(rn());
            n.orient_ref.target_n = rref();
            n.orient_ref.target_u = rref();
            n.orient_ref.target_d = rref();
            n.orient_ref.target_l = rref();
            n.orient_ref.target_r = rref();
            for (float& f : n.orient_ref.local_correction.m) f = rf();
            m.nodes.push_back(n);
        }
        for (uint32_t k = 0; k < ch.primary_collider_count + ch.secondary_env_collider_count; ++k) {
            MiyuraStaticCollider s{};
            s.type = rn();
            s.bone_id_a = rn();
            s.bone_id_b = rn();
            s.radius = rf();
            s.point_a = rv3();
            s.point_b = rv3();
            m.colliders.push_back(s);
        }
        m.chains.push_back(ch);
    }
    m.relink();
}

static bool same_model(const AssetModel& a, const AssetModel& b) {
    if (a.chains.size() != b.chains.size() || a.nodes.size() != b.nodes.size() ||
        a.companions.size() != b.companions.size() || a.colliders.size() != b.colliders.size())
        return false;
    for (size_t i = 0; i < a.chains.size(); ++i) {
        MiyuraChainDesc x = a.chains[i], y = b.chains[i];
        x.nodes = y.nodes = nullptr;
        x.primary_colliders = y.primary_colliders = nullptr;
        x.secondary_env_colliders = y.secondary_env_colliders = nullptr;
        if (std::memcmp(&x, &y, sizeof x) != 0) return false;
    }
    for (size_t i = 0; i < a.nodes.size(); ++i) {
        MiyuraNodeDesc x = a.nodes[i], y = b.nodes[i];
        x.companions = y.companions = nullptr;
        if (std::memcmp(&x, &y, sizeof x) != 0) return false;
    }
    if (!a.companions.empty() &&
        std::memcmp(a.companions.data(), b.companions.data(), a.companions.size() * sizeof(MiyuraCompanionRef)) != 0)
        return false;
    if (!a.colliders.empty() &&
        std::memcmp(a.colliders.data(), b.colliders.data(), a.colliders.size() * sizeof(MiyuraStaticCollider)) != 0)
        return false;
    return true;
}

TEST(q0028_model_roundtrip_bitwise_both_encodings) {
    for (int enc = 0; enc < 2; ++enc) {
        for (uint32_t chains : {0u, 1u, 3u, 8u}) {
            for (int rep = 0; rep < 20; ++rep) {
                AssetDocument d;
                d.abi_major = 1;
                d.abi_minor = 1;
                d.profile_version = 1;
                d.float_encoding = enc ? FloatEncoding::HexF32 : FloatEncoding::DecimalShortest;
                d.bones.push_back({0, "root"});
                d.bones.push_back({7, "name with \"quotes\", back\\slash, tab\t, ctrl\x01, \xE6\x97\xA5\xE6\x9C\xAC"});
                d.bones.push_back({4294967294u, ""});
                AssetExtension x;
                x.extension_id = 1;
                x.version = 1;
                x.params = {0x00, 0x01, 0xAB, 0xFF};
                d.extensions.push_back(x);
                fill_random_model(d.model, chains);
                std::string text;
                CHECK(write_asset_document(d, text));
                AssetDocument back;
                Error e;
                const bool ok = load_asset_text(text.data(), text.size(), back, e);
                CHECK(ok);
                if (!ok) return;
                CHECK(same_model(d.model, back.model));
                CHECK(back.float_encoding == d.float_encoding);
                CHECK_EQ(back.bones.size(), d.bones.size());
                CHECK(back.bones[1].name == d.bones[1].name && back.bones[1].bone_id == 7u);
                CHECK(back.bones[2].bone_id == 4294967294u && back.bones[2].name.empty());
                CHECK(back.extensions.size() == 1 && back.extensions[0].params == x.params);
                // 写出稳定：读回再写出得到同一文本
                std::string text2;
                CHECK(write_asset_document(back, text2));
                CHECK(text == text2);
                // 写出的文本里没有被省略的键
                for (const char* k : {"struct_size", "reserved", "chain_count", "node_count", "primary_collider_count",
                                      "secondary_env_collider_count", "companion_count"})
                    CHECK(text.find(std::string("\"") + k) == std::string::npos);
                // 只写 model 子树的入口与整份文档里的子树一致
                std::string sub;
                CHECK(write_model_json(d.model.desc, d.float_encoding, sub));
                CHECK(text.find("\"model\":" + sub) != std::string::npos);
            }
        }
    }
}

TEST(q0028_nodes_array_has_only_non_root_nodes) {
    // nodes 只收非根节点：长度 = node_count - 1；node_count 由数组长度推出
    AssetDocument d;
    d.abi_major = 1;
    d.profile_version = 1;
    fill_random_model(d.model, 4);
    std::string text;
    CHECK(write_asset_document(d, text));
    AssetDocument back;
    Error e;
    CHECK(load_asset_text(text.data(), text.size(), back, e));
    size_t total = 0;
    for (size_t i = 0; i < d.model.chains.size(); ++i) {
        CHECK_EQ(back.model.chains[i].node_count, d.model.chains[i].node_count);
        total += d.model.chains[i].node_count - 1;
    }
    CHECK_EQ(back.model.nodes.size(), total);
    // 空 nodes 数组 -> node_count == 1（核心再判 INVALID_DOMAIN）
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    size_t a = base.find("\"nodes\": [");
    size_t b = base.find("\"primary_colliders\"");
    CHECK(a != std::string::npos && b != std::string::npos);
    std::string empty_nodes = base.substr(0, a) + "\"nodes\": [],\n        " + base.substr(b);
    AssetDocument one;
    CHECK_EQ(aload(empty_nodes, &one), 0u);
    CHECK_EQ(one.model.chains[0].node_count, 1u);
    CHECK(validate_asset_document(one, manual_time(), MIYURA_RUN_MODE_REFERENCE, nullptr) != MIYURA_OK);
}

TEST(q0028_digest_is_independent_of_key_names_and_float_encoding) {
    const std::string text = read_file(repo_root() + "/examples/minimal.miyura");
    AssetDocument dec;
    CHECK_EQ(aload(text, &dec), 0u);
    std::string t1, t2;
    CHECK(write_asset_document(dec, t1));
    dec.float_encoding = FloatEncoding::HexF32;
    CHECK(write_asset_document(dec, t2));
    CHECK(t1 != t2);
    AssetDocument a, b;
    CHECK_EQ(aload(t1, &a), 0u);
    CHECK_EQ(aload(t2, &b), 0u);
    uint8_t da[32], db[32];
    CHECK(miyura_compute_model_digest(&a.model.desc, 1, da) == MIYURA_OK);
    CHECK(miyura_compute_model_digest(&b.model.desc, 1, db) == MIYURA_OK);
    CHECK(std::memcmp(da, db, 32) == 0);
    // 改缩进 / 键序（把文本压成一行、颠倒 metadata 与 coordinate_system 的位置不改值）不影响摘要
    std::string compact;
    for (char ch : text)
        if (ch != '\n' && ch != ' ') compact.push_back(ch);
    AssetDocument c;
    CHECK_EQ(aload(compact, &c), 0u);
    uint8_t dc[32];
    CHECK(miyura_compute_model_digest(&c.model.desc, 1, dc) == MIYURA_OK);
    CHECK(std::memcmp(da, dc, 32) == 0);
    // 改 bone_table 名称不影响；改一个半径 1 ULP 则变化
    AssetDocument r;
    CHECK_EQ(aload(replace_first(text, "\"name\": \"head\"", "\"name\": \"HEAD\""), &r), 0u);
    uint8_t dr[32];
    CHECK(miyura_compute_model_digest(&r.model.desc, 1, dr) == MIYURA_OK);
    CHECK(std::memcmp(da, dr, 32) == 0);
    AssetDocument u;
    std::string next_ulp;
    CHECK(format_decimal_f32(tfw::ffrom(tfw::fbits(0.02f) + 1u), next_ulp));
    CHECK_EQ(aload(replace_first(text, "\"collision_radius\": 0.02,", "\"collision_radius\": " + next_ulp + ","), &u), 0u);
    CHECK_BITS(u.model.nodes[0].collision_radius, tfw::ffrom(tfw::fbits(0.02f) + 1u));
    uint8_t du[32];
    CHECK(miyura_compute_model_digest(&u.model.desc, 1, du) == MIYURA_OK);
    CHECK(std::memcmp(da, du, 32) != 0);
}

// ---- schemas/miyura.asset.v1.schema.json 与示例

static bool schema_valid(const json::Value& root, const json::Value& sch, const json::Value& v) {
    if (const json::Value* ref = sch.find("$ref")) {
        const std::string pre = "#/$defs/";
        if (ref->s.compare(0, pre.size(), pre) != 0) return false;
        const json::Value* defs = root.find("$defs");
        const json::Value* t = defs ? defs->find(ref->s.substr(pre.size())) : nullptr;
        return t && schema_valid(root, *t, v);
    }
    if (const json::Value* c = sch.find("const")) {
        if (c->type != json::Type::String || v.type != json::Type::String || c->s != v.s) return false;
    }
    if (const json::Value* en = sch.find("enum")) {
        bool any = false;
        for (const json::Value& e : en->arr) any = any || (v.type == json::Type::String && e.s == v.s);
        if (!any) return false;
    }
    if (const json::Value* ty = sch.find("type")) {
        const std::string& t = ty->s;
        if (t == "object" && v.type != json::Type::Object) return false;
        if (t == "array" && v.type != json::Type::Array) return false;
        if (t == "string" && v.type != json::Type::String) return false;
        if (t == "number" && v.type != json::Type::Number) return false;
        if (t == "integer") {
            int64_t x = 0;
            if (v.type != json::Type::Number || !v.integral || !v.as_int64(x)) return false;
            int64_t lim = 0;
            if (const json::Value* mn = sch.find("minimum")) {
                if (!mn->as_int64(lim) || x < lim) return false;
            }
            if (const json::Value* mx = sch.find("maximum")) {
                if (!mx->as_int64(lim) || x > lim) return false;
            }
        }
    }
    if (const json::Value* oo = sch.find("oneOf")) {
        int hits = 0;
        for (const json::Value& s : oo->arr) hits += schema_valid(root, s, v) ? 1 : 0;
        if (hits != 1) return false;
    }
    if (v.type == json::Type::Object) {
        if (const json::Value* rq = sch.find("required"))
            for (const json::Value& k : rq->arr)
                if (!v.find(k.s)) return false;
        const json::Value* props = sch.find("properties");
        const json::Value* ap = sch.find("additionalProperties");
        for (size_t i = 0; i < v.keys.size(); ++i) {
            const json::Value* ps = props ? props->find(v.keys[i]) : nullptr;
            if (ps) {
                if (!schema_valid(root, *ps, v.vals[i])) return false;
            } else if (ap && ap->type == json::Type::Bool && !ap->b) {
                return false;
            }
        }
    }
    if (v.type == json::Type::Array) {
        int64_t lim = 0;
        if (const json::Value* mn = sch.find("minItems"))
            if (!mn->as_int64(lim) || static_cast<int64_t>(v.arr.size()) < lim) return false;
        if (const json::Value* mx = sch.find("maxItems"))
            if (!mx->as_int64(lim) || static_cast<int64_t>(v.arr.size()) > lim) return false;
        if (const json::Value* it = sch.find("items"))
            for (const json::Value& e : v.arr)
                if (!schema_valid(root, *it, e)) return false;
    }
    return true;
}

TEST(q0028_schema_file_validates_example_and_agrees_with_loader) {
    const std::string schema_text = read_file(repo_root() + "/schemas/miyura.asset.v1.schema.json");
    CHECK(!schema_text.empty());
    json::Value schema;
    Error e;
    CHECK(parse_document_text(schema_text.data(), schema_text.size(), schema, e));
    const json::Value* dialect = schema.find("$schema");
    CHECK(dialect && dialect->s == "https://json-schema.org/draft/2020-12/schema");
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    json::Value ex;
    CHECK(parse_document_text(base.data(), base.size(), ex, e));
    CHECK(schema_valid(schema, schema, ex));
    // 写出器的两种编码输出同样通过结构校验（hex_f32 串由字符串分支接受）
    AssetDocument d;
    CHECK_EQ(aload(base, &d), 0u);
    for (int enc = 0; enc < 2; ++enc) {
        d.float_encoding = enc ? FloatEncoding::HexF32 : FloatEncoding::DecimalShortest;
        std::string t;
        CHECK(write_asset_document(d, t));
        json::Value tv;
        CHECK(parse_document_text(t.data(), t.size(), tv, e));
        CHECK(schema_valid(schema, schema, tv));
    }
    // 结构性变异：schema 与读取器对“该不该收”结论一致
    const std::string z = "\"zzz\": 0, ";
    const std::string muts[] = {
        replace_first(base, "\"schema\": \"miyura.asset/1\",", "\"schema\": \"miyura.asset/1\", \"zzz\": 0,"),
        replace_first(base, "\"has_external_parent\": 1,", z + "\"has_external_parent\": 1,"),
        replace_first(base, "\"rest_length\": 0.1,", z + "\"rest_length\": 0.1,"),
        replace_first(base, "\"type\": 1,", z + "\"type\": 1,"),
        replace_first(base, "\"target_n\": {", "\"target_n\": { \"zzz\": 0,"),
        erase_line(base, "\"gravity\":"),
        erase_line(base, "\"weight\":"),
        erase_line(base, "\"bone_id_a\":"),
        erase_line(base, "\"enabled\":"),
        erase_line(base, "\"float_encoding\":"),
        replace_first(base, "\"has_external_parent\": 1,", "\"has_external_parent\": 256,"),
        replace_first(base, "\"bone_id_a\": 1,", "\"bone_id_a\": 4294967296,"),
        replace_first(base, "\"target_chain_index\": -1,", "\"target_chain_index\": 2147483648,"),
        replace_first(base, "\"local_root_offset\": [0, 0, 0],", "\"local_root_offset\": [0, 0],"),
        replace_first(base, "\"hinge_min\": [-0.5, -0.5],", "\"hinge_min\": [-0.5],"),
        replace_first(base, "\"float_encoding\": \"decimal_shortest\"", "\"float_encoding\": \"decimal\""),
        replace_first(base, "\"handedness\": \"right\"", "\"handedness\": \"left\""),
        replace_first(base, "\"migration_history\": []", "\"migration_history\": {}"),
    };
    for (const std::string& m : muts) {
        json::Value mv;
        CHECK(parse_document_text(m.data(), m.size(), mv, e));
        CHECK_EQ(schema_valid(schema, schema, mv), aload(m) == 0u);
    }
}

// ================================================================：model 子树可选扩展键（答复）
static std::array<uint8_t, 32> doc_digest(const AssetDocument& d) {
    std::array<uint8_t, 32> o{};
    CHECK(miyura_compute_model_digest(&d.model.desc, d.profile_version, o.data()) == MIYURA_OK);
    return o;
}
static Error doc_err(const std::string& text) {
    AssetDocument d;
    Error e;
    CHECK(!load_asset_text(text.data(), text.size(), d, e));
    return e;
}

TEST(w7d_s806a_optional_model_keys) {
    const std::string base = read_file(repo_root() + "/examples/minimal.miyura");
    const std::string coll = "\"point_b\": [0, 0, 0]\n          }";
    const std::string sec_one =
        "\"secondary_env_colliders\": [{\"type\": 1, \"bone_id_a\": 1, \"bone_id_b\": 4294967295, \"radius\": 0.02, "
        "\"point_a\": [0, 0.3, 0], \"point_b\": [0, 0, 0]XX}]";
    auto with_coll = [&](const std::string& keys) {
        return replace_first(base, coll, "\"point_b\": [0, 0, 0]" + keys + "\n          }");
    };
    auto with_chain = [&](const std::string& text, const std::string& keys) {
        return replace_first(text, "\"move_cancel\": 0,", "\"move_cancel\": 0," + keys);
    };
    auto with_sec = [&](const std::string& text, const std::string& keys) {
        return replace_first(text, "\"secondary_env_colliders\": []", replace_first(sec_one, "XX", keys));
    };
    // 验收 1：旧文档、显式写零、200 字节尾部全零的 ABI 链描述，摘要相同
    AssetDocument d0, dz;
    CHECK_EQ(aload(base, &d0), 0u);
    CHECK_EQ(aload(with_chain(with_coll(", \"min_node\": 0, \"ref_flags\": 0"), " \"flags\": 0, \"retention_k\": 0,"), &dz), 0u);
    CHECK(doc_digest(d0) == doc_digest(dz));
    CHECK_EQ(d0.model.desc.chains[0].struct_size, static_cast<uint32_t>(sizeof(MiyuraChainDesc)));  // 全零：仍为 152 字节
    {
        MiyuraChainDescEx ex{};
        ex.base = d0.model.chains[0];
        ex.base.struct_size = sizeof ex;
        MiyuraModelDesc md = d0.model.desc;
        md.chains = reinterpret_cast<const MiyuraChainDesc*>(&ex);
        std::array<uint8_t, 32> o{};
        CHECK(miyura_compute_model_digest(&md, 1, o.data()) == MIYURA_OK);
        CHECK(o == doc_digest(d0));
    }
    // 写出：全部取缺省值时与旧写出器逐字节相同（显式 0 不写出）
    {
        std::string a, b;
        CHECK(write_asset_document(d0, a));
        CHECK(write_asset_document(dz, b));
        CHECK(a == b);
    }
    // 验收 2：主 / 二级各一个非零 min_node 与 ref_flags = 1，链 flags 非零；保存读回逐字段相同、摘要相同
    {
        const std::string t = with_sec(with_chain(with_coll(", \"min_node\": 1, \"ref_flags\": 1"), " \"flags\": 1,"),
                                       ", \"min_node\": 1, \"ref_flags\": 1");
        AssetDocument d1, d2;
        CHECK_EQ(aload(t, &d1), 0u);
        CHECK_EQ(d1.model.desc.chains[0].struct_size, static_cast<uint32_t>(sizeof(MiyuraChainDescEx)));
        CHECK(d1.model.chain_flags == std::vector<uint32_t>{1u});
        CHECK(d1.model.min_node == std::vector<uint8_t>({1u, 1u}));
        CHECK(d1.model.ref_flags == std::vector<uint8_t>({1u, 1u}));
        std::string w1;
        CHECK(write_asset_document(d1, w1));
        CHECK(w1.find("\"min_node\":1") != std::string::npos && w1.find("\"ref_flags\":1") != std::string::npos &&
              w1.find("\"flags\":1") != std::string::npos);
        CHECK_EQ(aload(w1, &d2), 0u);
        CHECK(d2.model.chain_flags == d1.model.chain_flags && d2.model.min_node == d1.model.min_node &&
              d2.model.ref_flags == d1.model.ref_flags);
        CHECK(doc_digest(d1) == doc_digest(d2));
        CHECK(doc_digest(d1) != doc_digest(d0));
        MiyuraErrorDetail det{};
        det.struct_size = sizeof det;
        CHECK(validate_asset_document(d1, manual_time(), MIYURA_RUN_MODE_REFERENCE, &det) == MIYURA_OK);
    }
    // 验收 3：node_count = 2 的链 min_node 取值域 0..1
    CHECK_EQ(aload(with_coll(", \"min_node\": 1")), 0u);
    {
        const Error e = doc_err(with_coll(", \"min_node\": 2"));
        CHECK_EQ(e.code, static_cast<uint32_t>(DOC_MODEL_EXT_FIELD));
        CHECK_EQ(e.core_status, static_cast<int32_t>(MIYURA_ERR_INVALID_DOMAIN));
        CHECK_EQ(e.field_code, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_MIN_NODE);
        CHECK_EQ(e.chain_index, 0);
        CHECK_EQ(e.object_index, 0);
    }
    CHECK_EQ(doc_err(with_sec(base, ", \"min_node\": 2")).field_code, MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_MIN_NODE);
    // 验收 4
    {
        const Error e = doc_err(with_chain(base, " \"flags\": 128,"));  // 位 4、5 已登记
        CHECK_EQ(e.core_status, static_cast<int32_t>(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM));
        CHECK_EQ(e.field_code, MIYURA_FIELD_CHAIN_FLAGS);
    }
    CHECK_EQ(doc_err(with_coll(", \"ref_flags\": 2")).field_code, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS);
    CHECK_EQ(doc_err(with_sec(base, ", \"ref_flags\": 256")).field_code, MIYURA_FIELD_CHAIN_SECONDARY_COLLIDER_REF_FLAGS);
    CHECK_EQ(doc_err(with_chain(base, " \"flags\": 4294967296,")).field_code, MIYURA_FIELD_CHAIN_FLAGS);
    CHECK_EQ(doc_err(with_chain(base, " \"flags\": 99999999999999999999999,")).field_code, MIYURA_FIELD_CHAIN_FLAGS);
    CHECK_EQ(aload(with_coll(", \"min_node\": -1")), static_cast<uint32_t>(CODE_OUT_OF_RANGE));  // 既有整数键归类
    CHECK_EQ(aload(with_coll(", \"min_node\": 1.5")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    CHECK_EQ(aload(with_coll(", \"min_node\": \"1\"")), static_cast<uint32_t>(CODE_TYPE_MISMATCH));
    // 验收 5：⑨(c) 先于 ⑨(f)
    CHECK_EQ(doc_err(with_chain(with_coll(", \"min_node\": 300"), " \"flags\": 128,")).field_code, MIYURA_FIELD_CHAIN_FLAGS);
    // 元素内先 ref_flags 后 min_node（同属 ⑨(c) 时只有 ref_flags；跨子阶段时 ⑨(c) 先报）
    CHECK_EQ(doc_err(with_coll(", \"min_node\": 9, \"ref_flags\": 4")).field_code, MIYURA_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS);
    // 样例（增补）：examples/extension_keys.miyura 读入、校验通过
    {
        AssetDocument dx;
        CHECK_EQ(aload(read_file(repo_root() + "/examples/extension_keys.miyura"), &dx), 0u);
        CHECK(dx.model.chain_flags == std::vector<uint32_t>{1u});
        MiyuraErrorDetail det{};
        det.struct_size = sizeof det;
        CHECK(validate_asset_document(dx, manual_time(), MIYURA_RUN_MODE_REFERENCE, &det) == MIYURA_OK);
    }
    // 验收 6：未登记键
    CHECK_EQ(aload(with_coll(", \"min_nodes\": 1")), static_cast<uint32_t>(CODE_UNKNOWN_FIELD));
    // retention_k：档案 1 非零为 ⑨(d)；档案 2 必须 1..256
    CHECK_EQ(doc_err(with_chain(base, " \"retention_k\": 5,")).core_status, static_cast<int32_t>(MIYURA_ERR_INVALID_ARGUMENT));
    {
        const std::string p2 = replace_first(base, "\"profile_version\": 1", "\"profile_version\": 2");
        CHECK_EQ(doc_err(p2).field_code, MIYURA_FIELD_CHAIN_RETENTION_K);
        CHECK_EQ(doc_err(with_chain(p2, " \"retention_k\": 257,")).core_status, static_cast<int32_t>(MIYURA_ERR_INVALID_DOMAIN));
        AssetDocument d2;
        CHECK_EQ(aload(with_chain(p2, " \"retention_k\": 200,"), &d2), 0u);
        CHECK(d2.model.retention_k == std::vector<uint32_t>{200u});
        std::string w2;
        CHECK(write_asset_document(d2, w2));
        CHECK(w2.find("\"retention_k\":200") != std::string::npos);  // 档案 2 的规范写出总含该键
        MiyuraErrorDetail det{};
        det.struct_size = sizeof det;
        CHECK(validate_asset_document(d2, manual_time(), MIYURA_RUN_MODE_REFERENCE, &det) == MIYURA_OK);
    }
}

TFW_MAIN()
