// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <string>

namespace miyura_rig {

constexpr uint32_t kRigExtCount = 4;     // X2, X5, X9, X12
constexpr uint32_t kMaxExtFields = 16;   // per extension, preset fields and instance fields each

enum ExtFieldType : uint8_t { EXT_F32 = 0, EXT_U32 = 1 };

// One field of a parameter block. Preset fields live in the per-chain record (offset inside the record); instance
// fields live in the block header (offset inside the block). Values outside [lo, hi] are refused; -0.0f is refused
// when lo >= 0; minus_one additionally admits exactly -1 ("inherit" / "no limit").
struct ExtField {
    const char* name;
    uint32_t offset;
    uint8_t type;
    bool minus_one;
    float lo, hi;
    float def;  // neutral value of a record a preset does not write
};

struct ExtDef {
    uint32_t id, version;
    const char* key;            // preset "extensions" key
    uint32_t default_mode;      // MIYURA_RIG_EXT_MODE_OFF / ON for new projects
    uint32_t rule_version;      // automatic configuration rule version; 0 = none yet
    uint32_t stats_bytes;       // per-object statistics record; 0 = none yet
    const ExtField* chain_fields;
    uint32_t chain_field_count;
    const ExtField* inst_fields;
    uint32_t inst_field_count;
};

const ExtDef& ext_def(uint32_t index);           // index < kRigExtCount, ascending id
int32_t ext_index_of_id(uint32_t id);            // -1 when the rig does not handle the id
int32_t ext_index_of_key(const std::string& key);
int32_t ext_field_index(const ExtField* f, uint32_t n, const std::string& name);  // -1 when unknown

// Value check shared by the preset loader and the instance setters.
bool ext_value_ok(const ExtField& f, float v);
uint32_t ext_encode(const ExtField& f, float v);  // raw 32-bit word
float ext_decode(const ExtField& f, uint32_t w);

// Preset categories; the order is MIYURA_RIG_CATEGORY_*.
constexpr uint32_t kCategoryCount = 7;
const char* category_name(uint32_t c);
int32_t find_category(const std::string& name);
uint32_t category_from_solver(uint32_t solver_kind);  // rule v1 default when a preset has no "category"

}  // namespace miyura_rig
