// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.2 规则分组。
// 规则表 JSON（schema_version = 1）：
//   { "schema_version": 1,
//     "rules": [ { "name": "...", "patterns": ["..."], "exclude": ["..."], "preset": "..." }, ... ],
//     "non_physical": ["..."] }          // 可选；4.3 启发式候选要排除的“非物理骨”模式
// 模式两种：
//   "tok:xxx"  词元匹配：xxx 经同样的折叠后必须恰为一个词元（不含分隔符、数字边界、通配符、侧标记），
//              且归一化名的某个词元与它完全相等。
//   其它       通配符：对归一化全名（NormalizedName::full）整串匹配；'*' 匹配任意个（含 0 个）码点，
//              '?' 匹配恰好一个码点；模式文本先做与全名相同的折叠。没有转义语法。
// 规则命中 = 至少一个 patterns 命中且没有 exclude 命中。从上到下首条命中生效。
#pragma once
#include <string>
#include <vector>

#include "errors.h"
#include "json.h"
#include "names.h"

namespace miyura_rig {

enum class PatternKind : uint8_t { Wildcard = 0, Token = 1 };

struct Pattern {
    PatternKind kind = PatternKind::Wildcard;
    std::string source;              // 文件里的原文，供界面显示
    std::vector<uint32_t> cps;       // Wildcard：折叠后的模式码点
    std::string token;               // Token：折叠后的词元文本
};

struct Rule {
    std::string name;
    std::vector<Pattern> patterns;
    std::vector<Pattern> excludes;
    std::string preset;
};

struct RuleSet {
    std::vector<Rule> rules;
    std::vector<Pattern> non_physical;
};

struct RuleMatch {
    bool matched = false;
    int32_t rule_index = -1;
    int32_t pattern_index = -1;      // 命中的 patterns 下标（non_physical 查询时为该表下标）
    PatternKind kind = PatternKind::Wildcard;
};

constexpr size_t kMaxRules = 4096;
constexpr size_t kMaxPatternsPerRule = 256;
constexpr size_t kMaxPatternBytes = 256;
constexpr size_t kMaxNameBytes = 255;

// 解析单条模式；失败返回 false 并置 code = CODE_BAD_PATTERN
bool parse_pattern(const std::string& source, Pattern& out);

bool pattern_matches(const Pattern& p, const NormalizedName& n);

RuleMatch match_rules(const RuleSet& rs, const NormalizedName& n);
RuleMatch match_non_physical(const RuleSet& rs, const NormalizedName& n);

bool load_rule_set(const json::Value& doc, RuleSet& out, Error& err);

}  // namespace miyura_rig
