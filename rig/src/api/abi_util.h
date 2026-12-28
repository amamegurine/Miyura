// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstring>
#include <new>
#include <utility>
#include <vector>

#include "common/errors.h"
#include "miyura_rig/miyura_rig.h"
#include "text/json.h"
#include "topo/context.h"

#define RIG_TRY try {
#define RIG_CATCH                                                      \
    }                                                                  \
    catch (const std::bad_alloc&) { return MIYURA_RIG_ERR_OUT_OF_MEMORY; } \
    catch (...) { return MIYURA_RIG_ERR_INTERNAL; }

namespace miyura_rig {

inline MiyuraRigStatus status_from_code(uint32_t code) {
    if (code == CODE_NONE) return MIYURA_RIG_OK;
    if (code >= 100 && code <= 114) return MIYURA_RIG_ERR_JSON_SYNTAX;
    switch (code) {
        case CODE_ASSET_RULE_VERSION:
        case CODE_UNSUPPORTED_SCHEMA_VERSION: return MIYURA_RIG_ERR_UNSUPPORTED_VERSION;
        case CODE_LIMIT_EXCEEDED: return MIYURA_RIG_ERR_LIMIT_EXCEEDED;
        case CODE_NOT_FOUND: return MIYURA_RIG_ERR_NOT_FOUND;
        case CODE_WRONG_STATE: return MIYURA_RIG_ERR_WRONG_STATE;
        case CODE_CORE_REJECTED:
        case CODE_CORE_RUNTIME_ERROR: return MIYURA_RIG_ERR_CORE_REJECTED;
        case CODE_NO_CHAINS: return MIYURA_RIG_ERR_NO_CHAINS;
        case CODE_PROFILE_SELECTION: return MIYURA_RIG_ERR_UNSUPPORTED_PROFILE;
        case CODE_EXTENSION_SELECTION: return MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION;
        case CODE_FP_ENV: return MIYURA_RIG_ERR_INCOMPATIBLE_FP_ENV;
        case CODE_NON_FINITE_COMPUTATION: return MIYURA_RIG_ERR_NON_FINITE_COMPUTATION;
        case CODE_SNAPSHOT_MISMATCH: return MIYURA_RIG_ERR_SNAPSHOT_MISMATCH;
        case CODE_UNSUPPORTED: return MIYURA_RIG_ERR_UNSUPPORTED;
        default: break;
    }
    if (code >= 200 && code < 300) return MIYURA_RIG_ERR_SCHEMA;
    return MIYURA_RIG_ERR_INVALID_ARGUMENT;
}

// Bounded copy; always NUL-terminated.
inline void copy_cstr(char* dst, size_t cap, const char* src) {
    size_t i = 0;
    if (cap == 0) return;
    for (; src && src[i] != '\0' && i + 1 < cap; ++i) dst[i] = src[i];
    dst[i] = '\0';
}

inline void clear_error(MiyuraRigError* e) {
    if (!e) return;
    std::memset(e, 0, sizeof(*e));
    e->struct_size = sizeof(MiyuraRigError);
    e->object_index = -1;
    e->chain_index = -1;
    e->node_index = -1;
    e->bone_index = -1;
    e->frame_index = -1;
}

inline void fill_error(MiyuraRigError* e, const Error& err) {
    if (!e) return;
    clear_error(e);
    e->code = err.code;
    e->object_kind = err.object_kind;
    e->object_index = err.object_index;
    e->chain_index = err.chain_index;
    e->node_index = err.node_index;
    e->bone_index = err.bone_index;
    e->core_status = err.core_status;
    e->frame_index = err.frame_index;
    const char* msg = code_message(err.code);
    copy_cstr(e->message, sizeof(e->message), msg);
    copy_cstr(e->path, sizeof(e->path), err.path.c_str());
}

inline void fill_code(MiyuraRigError* e, uint32_t code, uint32_t kind = 0) {
    Error err;
    err.code = code;
    err.object_kind = kind;
    fill_error(e, err);
}

// Returns false when the caller-provided error block has the wrong struct_size.
inline bool err_ok(const MiyuraRigError* e) { return !e || e->struct_size == sizeof(MiyuraRigError); }

// Core status -> rig status: the 2.0 mapping, plus the 2.1 core values 9, 10, 11, 12 and 14 on their own
// rig values; core 13 and 15 (frozen backend only) fall back to CORE_REJECTED as any other core refusal.
inline MiyuraRigStatus map_core(MiyuraStatus st) {
    if (st == MIYURA_OK) return MIYURA_RIG_OK;
    if (st == MIYURA_ERR_UNSUPPORTED_VERSION) return MIYURA_RIG_ERR_UNSUPPORTED_VERSION;
    if (st == MIYURA_ERR_INVALID_ARG) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const uint32_t code = core_detail_code(st, CODE_CORE_REJECTED);
    return code == CODE_CORE_REJECTED ? MIYURA_RIG_ERR_CORE_REJECTED : status_from_code(code);
}

inline MiyuraRigStatus report(MiyuraRigError* e, const Error& err) {
    fill_error(e, err);
    return status_from_code(err.code);
}

inline MiyuraRigStatus report_code(MiyuraRigError* e, uint32_t code, uint32_t kind = 0) {
    fill_code(e, code, kind);
    return status_from_code(code);
}

// Re-calling an earlier stage invalidates everything after it.
inline void invalidate_from_convention(Context& c) {
    c.asset = AssetState();
    c.fixed_colliders = false;
    c.has_skel = false;
    c.skel = Skeleton();
    c.skin = SkinData();
    c.classified = false;
    c.has_chains = false;
    c.chains.clear();
    c.built_since_discovery = false;
    c.built = false;
    c.model = BuiltModel();
    c.asset_mode = false;
    c.fixed_joints = false;
    c.fixed_pmx_layers = false;
    c.fixed_joint_links.clear();
    c.colliders.clear();
    c.has_asset = false;
    c.asset_chains.clear();
    c.asset_colliders.clear();
    c.chain_filters.clear();
    c.prims.clear();
    c.phys = PhysRig();
    c.ref_bones.clear();
    c.x2_decl.clear();
}
inline void invalidate_from_skeleton(Context& c) {
    c.asset = AssetState();
    c.fixed_colliders = false;
    c.skin = SkinData();
    c.classified = false;
    c.has_chains = false;
    c.chains.clear();
    c.built_since_discovery = false;
    c.built = false;
    c.model = BuiltModel();
    c.asset_mode = false;
    c.fixed_joints = false;
    c.fixed_pmx_layers = false;
    c.fixed_joint_links.clear();
    c.colliders.clear();
    c.ov = Overrides();
    c.chain_filters.clear();
    c.prims.clear();
    c.phys = PhysRig();
    c.ref_bones.clear();
    c.x2_decl.clear();
}
inline void invalidate_chains(Context& c) {
    c.has_chains = false;
    c.chains.clear();
    c.built_since_discovery = false;
    c.built = false;
    c.model = BuiltModel();
    c.asset_mode = false;
    c.fixed_joints = false;
    c.fixed_pmx_layers = false;
    c.fixed_joint_links.clear();
    c.colliders.clear();
}

template <typename Row>
inline MiyuraRigStatus copy_rows(const std::vector<Row>& rows, Row* out, uint32_t cap, uint32_t* out_count) {
    if (!out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    const uint32_t need = static_cast<uint32_t>(rows.size());
    if (!out) {
        *out_count = need;
        return MIYURA_RIG_OK;
    }
    const uint32_t n = cap < need ? cap : need;
    for (uint32_t i = 0; i < n; ++i) out[i] = rows[i];
    *out_count = need;
    return cap < need ? MIYURA_RIG_ERR_BUFFER_TOO_SMALL : MIYURA_RIG_OK;
}

inline bool parse_document(const char* text, size_t len, json::Value& doc, Error& err) {
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    return json::parse(text, len, doc, err);
}

}  // namespace miyura_rig
