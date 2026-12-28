// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "schema/ext_registry.h"

#include <cmath>
#include <cstring>

#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr float kU32Max = 4294967295.0f;
constexpr float kMinPos = 1.17549435e-38f;  // smallest normal float: "> 0"

// X2 per-chain fields feed the links of the chain's groups (automatic links); the block itself is per link.
// Tuned on two dense skirts. max_stretch_ratio is a hard limit applied every substep whatever the
// stiffness; at 1.1 (or with stiffness 1) the links pull the columns into the body, the collision pushes them out again,
// and the skirt never comes to rest. A soft link with a wide limit keeps most of the gain on open gaps without that:
// below 4 the swinging returns, above it a long dance drives the skirt deeper into the legs.
const ExtField kX2Chain[] = {
    {"stiffness", 16u, EXT_F32, false, 0.0f, 1.0f, 0.15f},
    {"max_stretch_ratio", 20u, EXT_F32, false, 1.0f, 1000.0f, 4.0f},
};
const ExtField kX2Inst[] = {
    {"iteration_count", 4u, EXT_U32, false, 1.0f, 16.0f, 1.0f},
};
// X5 record (36 B); reference_bone_id (offset 24) is the rig's root slot, not a preset field.
const ExtField kX5Chain[] = {
    {"translation_ratio", 0u, EXT_F32, true, 0.0f, 1.0f, -1.0f},
    {"rotation_ratio", 4u, EXT_F32, true, 0.0f, 1.0f, -1.0f},
    {"inertia_cap", 8u, EXT_F32, true, 0.0f, 1.0e6f, -1.0f},
    {"blend_weight", 12u, EXT_F32, false, 0.0f, 1.0f, 0.0f},
    {"jump_translation_threshold", 16u, EXT_F32, false, 0.0f, 1.0e6f, 0.0f},
    {"jump_rotation_threshold_rad", 20u, EXT_F32, false, 0.0f, 3.14159274f, 0.0f},
    {"jump_policy", 28u, EXT_U32, false, 0.0f, 3.0f, 0.0f},
    {"fade_frames", 32u, EXT_U32, false, 0.0f, 600.0f, 0.0f},
};
// X9 record (20 B)
const ExtField kX9Chain[] = {
    {"group_mask", 0u, EXT_U32, false, 0.0f, kU32Max, 0.0f},
    {"collide_mask", 4u, EXT_U32, false, 0.0f, kU32Max, 0.0f},
    {"first_depth", 8u, EXT_U32, false, 1.0f, kU32Max, 1.0f},
    {"flags", 12u, EXT_U32, false, 0.0f, 3.0f, 0.0f},
    {"radius_scale", 16u, EXT_F32, false, 0.0f, 100.0f, 1.0f},
};
const ExtField kX9Inst[] = {
    {"iteration_count", 8u, EXT_U32, false, 1.0f, 8.0f, 1.0f},
    {"repulsion_stiffness", 12u, EXT_F32, false, 0.0f, 1.0f, 1.0f},
};
// X12 record (28 B); chain (offset 0) is written by the rig.
const ExtField kX12Chain[] = {
    {"mode", 4u, EXT_U32, false, 0.0f, 2.0f, 0.0f},
    {"flags", 8u, EXT_U32, false, 0.0f, 3.0f, 0.0f},
    {"ext_length", 12u, EXT_F32, false, 0.0f, 10.0f, 0.0f},
    {"proxy_radius", 16u, EXT_F32, false, 0.0f, 10.0f, 0.0f},
    {"max_push_ratio", 20u, EXT_F32, false, kMinPos, 1.0f, 1.0f},
    {"axial_feedback", 24u, EXT_F32, false, 0.0f, 1.0f, 0.0f},
};

#define N_OF(a) static_cast<uint32_t>(sizeof(a) / sizeof((a)[0]))
// Rule versions: raise all four, once per release, when that release builds another model from the same recipe (any rule of the
// build, not only the extension's own). Compact assets record them: an older library refuses a newer asset by the version, and
// this library rebuilds an older asset and names the version when the result differs. 0.1.2: 2, 1, 1, 1; 0.1.3: 3, 2, 2, 2.
const ExtDef kDefs[kRigExtCount] = {
    {2u, 2u, "x2", MIYURA_RIG_EXT_MODE_ON, 3u, 16u, kX2Chain, N_OF(kX2Chain), kX2Inst, N_OF(kX2Inst)},
    {5u, 2u, "x5", MIYURA_RIG_EXT_MODE_ON, 2u, 16u, kX5Chain, N_OF(kX5Chain), nullptr, 0u},
    {9u, 2u, "x9", MIYURA_RIG_EXT_MODE_OFF, 2u, 16u, kX9Chain, N_OF(kX9Chain), kX9Inst, N_OF(kX9Inst)},
    {12u, 2u, "x12", MIYURA_RIG_EXT_MODE_OFF, 2u, 16u, kX12Chain, N_OF(kX12Chain), nullptr, 0u},
};
#undef N_OF

const char* const kCategoryNames[kCategoryCount] = {"hair", "skirt", "cape", "ribbon", "cloth", "accessory", "breast"};

}  // namespace

const ExtDef& ext_def(uint32_t index) { return kDefs[index]; }

int32_t ext_index_of_id(uint32_t id) {
    for (uint32_t i = 0; i < kRigExtCount; ++i)
        if (kDefs[i].id == id) return static_cast<int32_t>(i);
    return -1;
}

int32_t ext_index_of_key(const std::string& key) {
    for (uint32_t i = 0; i < kRigExtCount; ++i)
        if (key == kDefs[i].key) return static_cast<int32_t>(i);
    return -1;
}

int32_t ext_field_index(const ExtField* f, uint32_t n, const std::string& name) {
    for (uint32_t i = 0; i < n; ++i)
        if (name == f[i].name) return static_cast<int32_t>(i);
    return -1;
}

bool ext_value_ok(const ExtField& f, float v) {
    if (!std::isfinite(v)) return false;
    if (f.minus_one && v == -1.0f) return true;
    if (f.type == EXT_U32 && std::floor(v) != v) return false;
    if (f.lo >= 0.0f && std::signbit(v)) return false;
    return v >= f.lo && v <= f.hi;
}

uint32_t ext_encode(const ExtField& f, float v) {
    if (f.type == EXT_U32) return static_cast<uint32_t>(static_cast<double>(v));
    uint32_t w;
    std::memcpy(&w, &v, 4u);
    return w;
}

float ext_decode(const ExtField& f, uint32_t w) {
    if (f.type == EXT_U32) return static_cast<float>(w);
    float v;
    std::memcpy(&v, &w, 4u);
    return v;
}

const char* category_name(uint32_t c) { return c < kCategoryCount ? kCategoryNames[c] : ""; }

int32_t find_category(const std::string& name) {
    for (uint32_t i = 0; i < kCategoryCount; ++i)
        if (name == kCategoryNames[i]) return static_cast<int32_t>(i);
    return -1;
}

uint32_t category_from_solver(uint32_t solver_kind) {
    switch (solver_kind) {
        case MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON: return MIYURA_RIG_CATEGORY_RIBBON;
        case MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT: return MIYURA_RIG_CATEGORY_ACCESSORY;
        case MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING: return MIYURA_RIG_CATEGORY_SKIRT;
        case MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET: return MIYURA_RIG_CATEGORY_CAPE;
        default: return MIYURA_RIG_CATEGORY_HAIR;
    }
}

}  // namespace miyura_rig
