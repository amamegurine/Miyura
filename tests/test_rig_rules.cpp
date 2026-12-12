// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.2 规则分组：通配符与词元匹配、排除、首条命中、模式校验、规则表校验、默认规则表。
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "json.h"
#include "rules.h"
#include "tfw.h"

using namespace miyura_rig;

static std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

static bool load(const std::string& text, RuleSet& rs, Error& e) {
    json::Value doc;
    if (!json::parse(text.data(), text.size(), doc, e)) return false;
    return load_rule_set(doc, rs, e);
}

static RuleSet must_load(const std::string& text) {
    RuleSet rs;
    Error e;
    bool r = load(text, rs, e);
    CHECK(r);
    return rs;
}

static std::string rule_of(const RuleSet& rs, const char* name) {
    RuleMatch m = match_rules(rs, normalize_name(name));
    return m.matched ? rs.rules[static_cast<size_t>(m.rule_index)].name : "-";
}

static const char* kSmall = R"({
  "schema_version": 1,
  "rules": [
    {"name": "ear", "patterns": ["tok:ear"], "preset": "p_ear"},
    {"name": "skirt", "patterns": ["tok:skirt", "*スカート*"], "exclude": ["tok:inner"], "preset": "p_skirt"},
    {"name": "any_s", "patterns": ["s*"], "preset": "p_s"}
  ],
  "non_physical": ["tok:twist", "*ik"]
})";

TEST(token_match_avoids_substring_hits) {
    RuleSet rs = must_load(kSmall);
    CHECK(rule_of(rs, "Ear_L") == "ear");
    CHECK(rule_of(rs, "wear") == "-");          // tok:ear 不会误中 wear
    CHECK(rule_of(rs, "ear1") == "ear");        // 数字边界切开
    CHECK(rule_of(rs, "earring") == "-");
    CHECK(rule_of(rs, "J_EAR_R_02") == "ear");
}

TEST(wildcard_semantics) {
    RuleSet rs = must_load(R"({"schema_version":1,"rules":[
        {"name":"a","patterns":["a?c"],"preset":"p"},
        {"name":"b","patterns":["*mid*"],"preset":"p"},
        {"name":"c","patterns":["x*y*z"],"preset":"p"},
        {"name":"d","patterns":["exact"],"preset":"p"},
        {"name":"e","patterns":["*"],"preset":"p"}]})");
    CHECK(rule_of(rs, "abc") == "a");
    CHECK(rule_of(rs, "ac") == "e");            // ? 恰好一个码点
    CHECK(rule_of(rs, "abbc") == "e");
    CHECK(rule_of(rs, "the MID part") == "b");  // 全名已转小写，模式也折叠
    CHECK(rule_of(rs, "xaybz") == "c");
    CHECK(rule_of(rs, "xyz") == "c");
    CHECK(rule_of(rs, "EXACT") == "d");
    CHECK(rule_of(rs, "exact1") == "e");        // 整串匹配
    CHECK(rule_of(rs, "") == "e");              // * 匹配空串
    // ? 按码点而不是字节：一个日文字符
    RuleSet jp = must_load("{\"schema_version\":1,\"rules\":[{\"name\":\"q\",\"patterns\":[\"?\xE9\xAB\xAA\"],\"preset\":\"p\"}]}");
    CHECK(rule_of(jp, "\xE5\x89\x8D\xE9\xAB\xAA") == "q");
    CHECK(rule_of(jp, "\xE9\xAB\xAA") == "-");
}

TEST(pattern_folding_fullwidth) {
    // 模式里的全角 ＊ 与大写同样被折叠
    RuleSet rs = must_load("{\"schema_version\":1,\"rules\":[{\"name\":\"s\",\"patterns\":[\"\xEF\xBC\xB3\xEF\xBC\xAB\xEF\xBC\xA9\xEF\xBC\xB2\xEF\xBC\xB4\xEF\xBC\x8A\"],\"preset\":\"p\"}]}");
    CHECK(rule_of(rs, "skirt_01") == "s");
}

TEST(first_hit_wins_and_reports_pattern) {
    RuleSet rs = must_load(kSmall);
    RuleMatch m = match_rules(rs, normalize_name("Mini_Skirt_L"));
    CHECK(m.matched && m.rule_index == 1 && m.pattern_index == 0 && m.kind == PatternKind::Token);
    m = match_rules(rs, normalize_name("\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88\xE5\xB7\xA6"));  // スカート左
    CHECK(m.matched && m.rule_index == 1 && m.pattern_index == 1 && m.kind == PatternKind::Wildcard);
    // 同时命中 skirt 与 any_s：靠前的规则赢
    CHECK(rule_of(rs, "skirt") == "skirt");
    CHECK(rule_of(rs, "sleeve") == "any_s");
    CHECK(rule_of(rs, "hair") == "-");
}

TEST(exclude_patterns_skip_the_rule) {
    RuleSet rs = must_load(kSmall);
    // 排除命中后，skirt 规则跳过，继续往下：any_s 命中 "skirt inner"
    CHECK(rule_of(rs, "skirt_inner") == "any_s");
    CHECK(rule_of(rs, "inner_skirt") == "-");  // 不以 s 开头
}

TEST(non_physical_patterns) {
    RuleSet rs = must_load(kSmall);
    RuleMatch m = match_non_physical(rs, normalize_name("arm_twist"));
    CHECK(m.matched && m.pattern_index == 0 && m.kind == PatternKind::Token);
    m = match_non_physical(rs, normalize_name("LegIK"));
    CHECK(m.matched && m.pattern_index == 1 && m.kind == PatternKind::Wildcard);
    CHECK(!match_non_physical(rs, normalize_name("skirt")).matched);
}

TEST(pattern_validation) {
    Pattern p;
    CHECK(parse_pattern("tok:skirt", p) && p.kind == PatternKind::Token && p.token == "skirt");
    CHECK(parse_pattern("tok:SKIRT", p) && p.token == "skirt");
    CHECK(!parse_pattern("tok:", p));
    CHECK(!parse_pattern("tok:a b", p));        // 两个词元
    CHECK(!parse_pattern("tok:a_b", p));
    CHECK(!parse_pattern("tok:hair1", p));      // 字母数字边界会变成两个词元
    CHECK(!parse_pattern("tok:l", p));          // 侧标记永远不会出现在词元里
    CHECK(!parse_pattern("tok:left", p));
    CHECK(!parse_pattern("tok:sk*", p));
    CHECK(!parse_pattern("tok:s?", p));
    CHECK(!parse_pattern("", p));
    CHECK(!parse_pattern("___", p));            // 折叠后为空
    CHECK(!parse_pattern("a\xFF", p));
    CHECK(parse_pattern("*", p) && p.kind == PatternKind::Wildcard);
}

static Error bad(const std::string& text) {
    RuleSet rs;
    Error e;
    CHECK(!load(text, rs, e));
    return e;
}

TEST(rule_set_validation_errors) {
    Error e = bad("[]");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path.empty());
    e = bad("{\"rules\":[]}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/schema_version");
    e = bad("{\"schema_version\":2,\"rules\":[]}");
    CHECK(e.code == CODE_UNSUPPORTED_SCHEMA_VERSION && e.path == "/schema_version");
    e = bad("{\"schema_version\":1.0,\"rules\":[]}");
    CHECK(e.code == CODE_UNSUPPORTED_SCHEMA_VERSION);
    e = bad("{\"schema_version\":\"1\",\"rules\":[]}");
    CHECK(e.code == CODE_TYPE_MISMATCH);
    e = bad("{\"schema_version\":1}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/rules");
    e = bad("{\"schema_version\":1,\"rules\":[],\"extra\":1}");
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/extra");
    e = bad("{\"schema_version\":1,\"rules\":{}}");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/rules");
    e = bad("{\"schema_version\":1,\"rules\":[5]}");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/rules/0");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"x\"]}]}");
    CHECK(e.code == CODE_MISSING_REQUIRED && e.path == "/rules/0/preset");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"\",\"patterns\":[\"x\"],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_EMPTY_VALUE && e.path == "/rules/0/name");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_EMPTY_VALUE && e.path == "/rules/0/patterns");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"x\",\"tok:a b\"],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_BAD_PATTERN && e.path == "/rules/0/patterns/1");
    CHECK(e.object_kind == 2 && e.object_index == 0);
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"x\"],\"exclude\":[3],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/rules/0/exclude/0");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"x\"],\"preset\":\"p\",\"zzz\":1}]}");
    CHECK(e.code == CODE_UNKNOWN_FIELD && e.path == "/rules/0/zzz");
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"x\"],\"preset\":\"p\"},"
            "{\"name\":\"b\",\"patterns\":[\"x\"],\"preset\":\"p\"},{\"name\":\"a\",\"patterns\":[\"y\"],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_DUPLICATE_NAME && e.path == "/rules/2/name" && e.object_index == 2);
    e = bad("{\"schema_version\":1,\"rules\":[],\"non_physical\":[\"tok:a b\"]}");
    CHECK(e.code == CODE_BAD_PATTERN && e.path == "/non_physical/0");
    e = bad("{\"schema_version\":1,\"rules\":[],\"non_physical\":\"x\"}");
    CHECK(e.code == CODE_TYPE_MISMATCH && e.path == "/non_physical");
    // 过长的模式
    e = bad("{\"schema_version\":1,\"rules\":[{\"name\":\"a\",\"patterns\":[\"" + std::string(300, 'x') + "\"],\"preset\":\"p\"}]}");
    CHECK(e.code == CODE_LIMIT_EXCEEDED);
}

TEST(minimal_rule_set_loads) {
    RuleSet rs = must_load("{\"schema_version\":1,\"rules\":[]}");
    CHECK(rs.rules.empty() && rs.non_physical.empty());
    CHECK(!match_rules(rs, normalize_name("anything")).matched);
}

// ---- 默认规则表 -------------------------------------------------------------------------------
static std::string preset_of(const RuleSet& rs, const char* name) {
    RuleMatch m = match_rules(rs, normalize_name(name));
    return m.matched ? rs.rules[static_cast<size_t>(m.rule_index)].preset : "-";
}

TEST(default_rules_load_and_classify) {
    std::string text = read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
    CHECK(!text.empty());
    RuleSet rs;
    Error e;
    CHECK(load(text, rs, e));
    CHECK(rs.rules.size() >= 10);
    CHECK(!rs.non_physical.empty());

    struct Case { const char* name; const char* preset; };
    const Case cases[] = {
        // 英文：Unity Humanoid / VRChat 习惯
        {"Skirt_Front_01", "skirt"}, {"skirt.L", "skirt"}, {"SkirtBack", "skirt"},
        {"Hair_Back_02", "long_hair"}, {"J_Sec_Hair1_L", "long_hair"}, {"hair.003", "long_hair"},
        {"Bangs_01", "short_hair"}, {"Fringe_L", "short_hair"},
        {"Ponytail1", "ponytail"}, {"PonyTail_02", "ponytail"}, {"Twintail_R_01", "ponytail"},
        {"Tail1", "ponytail"}, {"Tail_03", "ponytail"},
        {"Cape_L", "long_hair"}, {"Cloak", "long_hair"}, {"Manteau", "long_hair"},
        {"\xE3\x83\x9E\xE3\x83\xB3\xE3\x83\x88", "long_hair"}, {"\xE6\x8A\xAB\xE9\xA3\x8E", "long_hair"},  // katakana manto, cn pi-feng
        {"Ribbon_L", "accessory"}, {"Tie_01", "accessory"}, {"Necktie2", "accessory"}, {"Scarf_01", "accessory"},
        {"Sleeve_R", "accessory"}, {"Ear_L", "accessory"}, {"Ears_01", "accessory"},
        {"Breast_L", "breast"}, {"Bust.R", "breast"}, {"Hairpin_L", "accessory"}, {"HairBand", "accessory"},
        // 带空格 / 下划线的分段式命名
        {"b skirt l 01", "skirt"}, {"n tail l a x", "ponytail"}, {"b_skirt_l_01", "skirt"},
        // 日文命名习惯
        {"\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88", "skirt"},                              // スカート
        {"\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88" "1", "skirt"},
        {"\xE9\xAB\xAA", "long_hair"},                                                              // 髪
        {"\xE5\x89\x8D\xE9\xAB\xAA" "1", "short_hair"},                                             // 前髪1
        {"\xE5\xBE\x8C\xE9\xAB\xAA" "2", "long_hair"},                                              // 後髪2
        {"\xE6\xA8\xAA\xE9\xAB\xAA", "short_hair"},                                                 // 横髪
        {"\xE3\x82\x82\xE3\x81\xBF\xE3\x81\x82\xE3\x81\x92", "short_hair"},                         // もみあげ
        {"\xE5\xB7\xA6\xE3\x83\x8D\xE3\x82\xAF\xE3\x82\xBF\xE3\x82\xA4", "accessory"},              // 左ネクタイ
        {"\xE3\x83\xAA\xE3\x83\x9C\xE3\x83\xB3", "accessory"},  // リボン
        {"\xE8\xA2\x96", "accessory"},                                                              // 袖
        {"\xE5\x8F\xB3\xE8\xA2\x96", "accessory"},                                                  // 右袖
        {"\xE8\x83\xB8", "breast"},                                                                 // 胸
        {"\xE5\xB7\xA6\xE8\x83\xB8", "breast"},                                                     // 左胸
        {"\xE5\xB0\xBB\xE5\xB0\xBE", "ponytail"},                                                   // 尻尾
        {"\xE3\x83\x9D\xE3\x83\x8B\xE3\x83\xBC\xE3\x83\x86\xE3\x83\xBC\xE3\x83\xAB", "ponytail"},   // ポニーテール
        // 不应命中的常见人体 / 其他骨
        {"Hips", "-"}, {"Spine", "-"}, {"Chest", "-"}, {"UpperChest", "-"}, {"Neck", "-"}, {"Head", "-"},
        {"LeftUpperArm", "-"}, {"RightHand", "-"}, {"wear", "-"}, {"chair", "-"}, {"Detail_01", "-"},
        {"Bip001 L Thigh", "-"}, {"upper_arm.L", "-"}, {"Tie_dummy_unused_x", "accessory"},
        {"\xE4\xB8\x8A\xE5\x8D\x8A\xE8\xBA\xAB", "-"},                                             // 上半身
        {"\xE8\x83\xB8\xE9\xAA\xA8", "-"},                                                          // 胸骨（排除）
    };
    for (const Case& c : cases) {
        std::string got = preset_of(rs, c.name);
        if (got != c.preset) tfw::report_fail(__FILE__, __LINE__, std::string("name '") + c.name + "' -> " + got + ", want " + c.preset);
        ++tfw::checks();
    }

    // 侧信息不影响分组
    CHECK(preset_of(rs, "skirt_L") == preset_of(rs, "skirt_R"));

    // 非物理骨
    const char* nonphys[] = {"Arm_Twist", "twist_L", "Leg_IK", "\xE5\xB7\xA6\xE8\xB6\xB3IK", "\xE5\xB7\xA6\xE8\x85\x95\xE6\x8D\xA9",  // 左腕捩
                             "\xE3\x83\x80\xE3\x83\x9F\xE3\x83\xBC",  // ダミー
                             "Hand_Helper", "Dummy01", "\xE3\x81\xA4\xE3\x81\xBE\xE5\x85\x88",  // つま先
                             "\xE5\x8F\xB3\xE8\xB6\xB3\xEF\xBC\xA9\xEF\xBC\xAB",                // 右足ＩＫ（全角）
                             "\xE5\xB7\xA6\xE3\x81\xA4\xE3\x81\xBE\xE5\x85\x88\xEF\xBC\xA9\xEF\xBC\xAB",  // 左つま先ＩＫ
                             "\xE5\xB7\xA6\xE8\xB6\xB3\xE5\x85\x88",                            // 左足先
                             "\xE5\x8F\xB3\xE4\xBA\xBA\xE6\x8C\x87\xE5\x85\x88",                // 右人指先
                             "\xE5\xB7\xA6\xE8\x85\x95IK",                                      // 左腕IK（CJK 直连 IK）
                             "\xE4\xB8\xA1\xE7\x9B\xAE\xEF\xBC\xA9\xEF\xBC\xAB",                // 両目ＩＫ
                             "\xE5\x85\xA8\xE3\x81\xA6\xE3\x81\xAE\xE8\xA6\xAA", "\xE3\x82\xBB\xE3\x83\xB3\xE3\x82\xBF\xE3\x83\xBC",
                             // 口腔 / 颌 / 齿 / 舌 / 面部表情骨
                             "\xE8\x88\x8C\xEF\xBC\x91", "\xE8\x88\x8C\xEF\xBC\x94",          // 舌１, 舌４
                             "Tongue_01", "Jaw", "Teeth_Upper", "Mouth_Corner_L", "Lip_Lower",
                             "Chin", "Eyelid_L", "Eyebrow_R", "Cheek_L",
                             "\xE9\xA1\x8E", "\xE3\x81\x82\xE3\x81\x94", "\xE6\xAD\xAF", "\xE5\x94\x87",  // 顎, あご, 歯, 唇
                             "\xE3\x81\xBE\xE3\x81\xB6\xE3\x81\x9F", "\xE7\x9C\x89\xE6\xAF\x9B", "\xE7\x9D\xAB\xE6\xAF\x9B"};  // まぶた, 眉毛, 睫毛
    for (const char* n : nonphys) {
        if (!match_non_physical(rs, normalize_name(n)).matched)
            tfw::report_fail(__FILE__, __LINE__, std::string("not flagged non-physical: ") + n);
        ++tfw::checks();
    }
    const char* phys[] = {"Skirt_01", "Hair_L_01", "b skirt l 01", "Tail1", "Ribbon", "Bust_L", "Spine", "Hips",
                          "\xE9\xAB\xAA\xE5\x85\x88",                                      // 髪先
                          "\xE3\x82\xB9\xE3\x82\xAB\xE3\x83\xBC\xE3\x83\x88\xE5\x85\x88",  // スカート先
                          "\xE5\xBE\x8C\xE9\xAB\xAA\xE5\x85\x88_L",                        // 後髪先_L
                          "Erik_Hair", "Kick_Ribbon",
                          // 防误杀：袖口 / 結び目 / hairclip
                          "\xE8\xA2\x96\xE5\x8F\xA3", "\xE7\xB5\x90\xE3\x81\xB3\xE7\x9B\xAE", "HairClip_L", "hairclip"};
    for (const char* n : phys) {
        if (match_non_physical(rs, normalize_name(n)).matched)
            tfw::report_fail(__FILE__, __LINE__, std::string("wrongly flagged non-physical: ") + n);
        ++tfw::checks();
    }
}

TFW_MAIN()
