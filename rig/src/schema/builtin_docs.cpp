// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "schema/builtin_docs.h"

#include "text/json.h"

namespace miyura_rig {

namespace {

#include "miyura_rig_builtin_docs.inc"

template <size_t N>
bool parse_doc(const unsigned char (&bytes)[N], json::Value& doc) {
    Error e;
    return json::parse(reinterpret_cast<const char*>(bytes), N, doc, e);
}

}  // namespace

const PresetSet& builtin_presets() {
    static const PresetSet ps = [] {
        PresetSet out;
        json::Value doc;
        Error e;
        if (!parse_doc(kBuiltin_default_presets, doc) || !load_preset_set(doc, out, e)) out = PresetSet();
        return out;
    }();
    return ps;
}

const RuleSet& builtin_rules() {
    static const RuleSet rs = [] {
        RuleSet out;
        json::Value doc;
        Error e;
        if (!parse_doc(kBuiltin_naming_rules, doc) || !load_rule_set(doc, out, e)) out = RuleSet();
        return out;
    }();
    return rs;
}

std::string preset_digest(const Preset& p) { return json::sha256_hex(p.canon); }
std::string rules_digest(const RuleSet& r) { return json::sha256_hex(r.canon); }

}  // namespace miyura_rig
