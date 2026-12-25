// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <string>
#include <vector>

#include "common/errors.h"
#include "text/json.h"
#include "text/names.h"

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
    std::string canon;  // canonical text of the document (digest, embedding in assets)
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
