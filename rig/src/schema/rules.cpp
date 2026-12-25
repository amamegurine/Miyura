// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "schema/rules.h"

#include "text/schema.h"
#include "text/utf8.h"

namespace miyura_rig {

namespace {

bool wildcard_match(const std::vector<uint32_t>& p, const std::vector<uint32_t>& s) {
    const size_t npos = static_cast<size_t>(-1);
    size_t pi = 0, si = 0, star = npos, mark = 0;
    while (si < s.size()) {
        if (pi < p.size() && p[pi] == '*') {
            star = pi++;
            mark = si;
        } else if (pi < p.size() && (p[pi] == '?' || p[pi] == s[si])) {
            ++pi;
            ++si;
        } else if (star != npos) {
            pi = star + 1;
            si = ++mark;
        } else {
            return false;
        }
    }
    while (pi < p.size() && p[pi] == '*') ++pi;
    return pi == p.size();
}

}  // namespace

bool parse_pattern(const std::string& source, Pattern& out) {
    out = Pattern();
    out.source = source;
    bool bad_utf8 = false;
    if (source.compare(0, 4, "tok:") == 0) {
        std::string body = source.substr(4);
        if (body.find('*') != std::string::npos || body.find('?') != std::string::npos) return false;
        NormalizedName n = normalize_name(body);
        if (n.had_invalid_utf8) return false;
        if (n.side != Side::None || n.side_conflict) return false;
        if (n.tokens.size() != 1 || n.tokens[0].text != n.full) return false;
        out.kind = PatternKind::Token;
        out.token = n.tokens[0].text;
        return true;
    }
    out.kind = PatternKind::Wildcard;
    out.cps = fold_text(source, &bad_utf8);
    if (bad_utf8 || out.cps.empty()) return false;
    return true;
}

bool pattern_matches(const Pattern& p, const NormalizedName& n) {
    if (p.kind == PatternKind::Token) {
        for (const Token& t : n.tokens)
            if (t.text == p.token) return true;
        return false;
    }
    return wildcard_match(p.cps, n.full_cps);
}

RuleMatch match_rules(const RuleSet& rs, const NormalizedName& n) {
    RuleMatch m;
    for (size_t r = 0; r < rs.rules.size(); ++r) {
        const Rule& rule = rs.rules[r];
        int32_t hit = -1;
        for (size_t k = 0; k < rule.patterns.size(); ++k) {
            if (pattern_matches(rule.patterns[k], n)) { hit = static_cast<int32_t>(k); break; }
        }
        if (hit < 0) continue;
        bool excluded = false;
        for (const Pattern& e : rule.excludes)
            if (pattern_matches(e, n)) { excluded = true; break; }
        if (excluded) continue;
        m.matched = true;
        m.rule_index = static_cast<int32_t>(r);
        m.pattern_index = hit;
        m.kind = rule.patterns[static_cast<size_t>(hit)].kind;
        return m;
    }
    return m;
}

RuleMatch match_non_physical(const RuleSet& rs, const NormalizedName& n) {
    RuleMatch m;
    for (size_t k = 0; k < rs.non_physical.size(); ++k) {
        if (pattern_matches(rs.non_physical[k], n)) {
            m.matched = true;
            m.pattern_index = static_cast<int32_t>(k);
            m.kind = rs.non_physical[k].kind;
            return m;
        }
    }
    return m;
}

namespace {

bool load_pattern_list(Schema& sc, Error& err, const json::Value& arr, bool allow_empty,
                       std::vector<Pattern>& out, uint32_t object_kind, int32_t object_index) {
    if (!sc.array(arr)) return false;
    if (!allow_empty && arr.arr.empty()) return sc.fail(CODE_EMPTY_VALUE, &arr);
    if (arr.arr.size() > kMaxPatternsPerRule) return sc.fail(CODE_LIMIT_EXCEEDED, &arr);
    for (size_t i = 0; i < arr.arr.size(); ++i) {
        sc.push_index(i);
        std::string s;
        if (!sc.string(arr.arr[i], s, kMaxPatternBytes, true)) return false;
        Pattern p;
        if (!parse_pattern(s, p)) return sc.fail(CODE_BAD_PATTERN, &arr.arr[i]);
        out.push_back(std::move(p));
        sc.pop();
    }
    (void)err; (void)object_kind; (void)object_index;
    return true;
}

}  // namespace

bool load_rule_set(const json::Value& doc, RuleSet& out, Error& err) {
    Schema sc(err);
    err = Error();
    err.object_kind = 1;
    out = RuleSet();
    if (!sc.object(doc)) return false;
    if (!sc.known_fields(doc, {"schema_version", "rules", "non_physical"})) return false;

    const json::Value* ver = doc.find("schema_version");
    if (!ver) return sc.fail_key(CODE_UNSUPPORTED_SCHEMA_VERSION, "schema_version", &doc);
    sc.push("schema_version");
    uint64_t vnum = 0;
    if (ver->type != json::Type::Number) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, ver);
    if (!ver->as_uint64(vnum) || vnum != 2) return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, ver);
    sc.pop();

    const json::Value* rules = sc.require(doc, "rules");
    if (!rules) return false;
    sc.push("rules");
    if (!sc.array(*rules)) return false;
    if (rules->arr.size() > kMaxRules) return sc.fail(CODE_LIMIT_EXCEEDED, rules);
    for (size_t i = 0; i < rules->arr.size(); ++i) {
        const json::Value& rv = rules->arr[i];
        sc.push_index(i);
        err.object_kind = 2;
        err.object_index = static_cast<int32_t>(i);
        if (!sc.object(rv)) return false;
        if (!sc.known_fields(rv, {"name", "patterns", "exclude", "preset"})) return false;
        Rule rule;
        const json::Value* f = sc.require(rv, "name");
        if (!f) return false;
        sc.push("name");
        if (!sc.string(*f, rule.name, kMaxNameBytes, true)) return false;
        for (const Rule& prev : out.rules)
            if (prev.name == rule.name) return sc.fail(CODE_DUPLICATE_NAME, f);
        sc.pop();
        f = sc.require(rv, "preset");
        if (!f) return false;
        sc.push("preset");
        if (!sc.string(*f, rule.preset, kMaxNameBytes, true)) return false;
        sc.pop();
        f = sc.require(rv, "patterns");
        if (!f) return false;
        sc.push("patterns");
        if (!load_pattern_list(sc, err, *f, false, rule.patterns, 2, static_cast<int32_t>(i))) return false;
        sc.pop();
        if ((f = rv.find("exclude")) != nullptr) {
            sc.push("exclude");
            if (!load_pattern_list(sc, err, *f, true, rule.excludes, 2, static_cast<int32_t>(i))) return false;
            sc.pop();
        }
        out.rules.push_back(std::move(rule));
        sc.pop();
    }
    sc.pop();
    err.object_kind = 1;
    err.object_index = -1;

    if (const json::Value* np = doc.find("non_physical")) {
        sc.push("non_physical");
        if (!load_pattern_list(sc, err, *np, true, out.non_physical, 4, -1)) return false;
        sc.pop();
    }
    json::canonical(doc, out.canon);
    err = Error();
    return true;
}

}  // namespace miyura_rig
