// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>

#include "common/errors.h"
#include "text/json.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

// One scalar or fixed array field of a core descriptor, written under its C field name.
enum AssetFieldKind : uint8_t { AF_F32 = 0, AF_U32 = 1, AF_I32 = 2, AF_U64 = 3 };
struct AssetField {
    const char* name;
    uint32_t offset;
    uint8_t kind;
    uint8_t count;  // 1 = scalar, otherwise a JSON array of that length
    // Not 0: the field came with this bit of the descriptor's flags (the uint32 at flags_at). It is written only with the
    // bit set and may be absent on reading (0), so assets written before it read and re-export as they were.
    uint32_t with_flag;
    uint32_t flags_at;
};
struct AssetFieldTable {
    const AssetField* fields;
    uint32_t count;
};
const AssetFieldTable& asset_chain_fields();
const AssetFieldTable& asset_node_fields();
const AssetFieldTable& asset_override_fields();
const AssetFieldTable& asset_sheet_fields();
const AssetFieldTable& asset_attach_fields();
const AssetFieldTable& asset_collider_fields();

// Text codecs. Floats: shortest round-trip decimal, or a C99 hex string ("0x1.8p+0", "-0x0p+0") when hex.
void put_f32(std::string& o, float v, bool hex);
void put_f64(std::string& o, double v);  // shortest round-trip decimal
// Decodes a hex_f32 string; false unless the whole string is one finite value.
bool parse_hex_f32(const std::string& s, float& out);
// A JSON number re-read from the source text as binary64 (the parser keeps binary32 only).
bool parse_f64_at(const char* src, size_t len, const json::Value& v, double& out);
void put_json_string(std::string& o, const std::string& s);
std::string hex_bytes(const uint8_t* p, size_t n);  // lowercase

// Core digests of a built model on the basis: REFERENCE, no time config, no warm-up, inertia scale 1, the
// model's extension blocks.
bool asset_model_digests(const BuiltModel& m, MiyuraDigestSet& out, Error& err);

// Writer: full form only (flags MIYURA_RIG_ASSET_EXPORT_*). The context must be built.
bool asset_v3_export(const Context& c, uint32_t flags, std::string& out, Error& err);

// Writer of the compact form: a pipeline context, built (not asset mode).
bool asset_v3_export_compact(const Context& c, uint32_t flags, std::string& out, Error& err);

// Reader of both forms: on success a full asset leaves the context in asset mode, a compact one rebuilt (pipeline);
// on failure the context is unchanged.
bool asset_v3_load(Context& c, const json::Value& doc, const char* src, size_t len,
                   const MiyuraRigAssetImportOptions& opt, Error& err);

// Capability report ("miyura.inspect/1") of any asset text.
void asset_inspect(const char* data, size_t len, std::string& out);

}  // namespace miyura_rig
