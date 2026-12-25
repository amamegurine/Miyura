// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace miyura_rig {

struct Context;
struct Error;
namespace json {
struct Value;
}

struct MigrationReport {
    struct Item {
        std::string object;  // preset / rule / chain / extension the item belongs to
        std::string field;
        std::string status;  // converted, approximate, not_preserved, merged_into_base, not_found
        std::string note;
    };
    std::string kind;  // presets, rules, asset
    std::vector<Item> items;
    std::vector<std::string> notes;  // free lines: inputs needed, how to reproduce the 0.1.1 result
    void add(const std::string& object, const std::string& field, const char* status, const std::string& note);
    std::string text() const;  // miyura.migration/1 JSON
};

// presets schema_version 1 -> 2 (built-in presets of the same name are the base; the v1 values are converted onto it)
bool migrate_presets_v1(const json::Value& doc, std::string& out, MigrationReport& rep, Error& err);
// naming rules schema_version 1 -> 2
bool migrate_rules_v1(const json::Value& doc, std::string& out, MigrationReport& rep, Error& err);
// miyura.asset/1 with an editor.miyura_rig binding -> a compact miyura.asset/3 rebuilt on the host skeleton of c (which
// is left unchanged). Without a binding: CODE_ASSET_NO_BINDING, the report says why.
bool migrate_asset_v1(const Context& c, const json::Value& doc, uint32_t flags, std::string& out, MigrationReport& rep,
                      Error& err);
// what migrate_asset_v1 would convert, approximate or drop, without a host skeleton (inspect_asset on /1)
void inspect_v1_items(const json::Value& doc, MigrationReport& rep);

}  // namespace miyura_rig
