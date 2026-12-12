// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 内部错误码到英文消息文本的映射（接口见 errors.h）。
#include "errors.h"

namespace miyura_rig {

const char* code_message(uint32_t code) {
    switch (code) {
        case CODE_NONE: return "ok";
        case CODE_JSON_EMPTY_DOCUMENT: return "empty JSON document";
        case CODE_JSON_UNEXPECTED_END: return "unexpected end of JSON text";
        case CODE_JSON_UNEXPECTED_CHARACTER: return "unexpected character";
        case CODE_JSON_TRAILING_COMMA: return "trailing comma is not allowed";
        case CODE_JSON_COMMENT: return "comments are not allowed";
        case CODE_JSON_DUPLICATE_KEY: return "duplicate object key";
        case CODE_JSON_INVALID_UTF8: return "invalid UTF-8";
        case CODE_JSON_TOO_DEEP: return "nesting too deep";
        case CODE_JSON_BAD_NUMBER: return "malformed number";
        case CODE_JSON_NUMBER_OUT_OF_RANGE: return "number not representable as a finite float";
        case CODE_JSON_BAD_ESCAPE: return "invalid escape sequence";
        case CODE_JSON_BAD_SURROGATE: return "unpaired surrogate in \\u escape";
        case CODE_JSON_CONTROL_CHARACTER: return "unescaped control character in string";
        case CODE_JSON_TRAILING_GARBAGE: return "content after the top-level value";
        case CODE_JSON_DOCUMENT_TOO_LARGE: return "document too large";
        case CODE_TYPE_MISMATCH: return "wrong value type";
        case CODE_MISSING_REQUIRED: return "missing required field";
        case CODE_UNKNOWN_FIELD: return "unknown field";
        case CODE_OUT_OF_RANGE: return "value out of range";
        case CODE_BAD_ENUM: return "value not allowed";
        case CODE_UNSUPPORTED_SCHEMA_VERSION: return "unsupported schema_version";
        case CODE_DUPLICATE_NAME: return "duplicate name";
        case CODE_BAD_PATTERN: return "invalid match pattern";
        case CODE_BAD_CURVE: return "invalid curve";
        case CODE_NEEDS_X1_EXTENSION: return "requires the X1 extension (per-node stiffness/damping/gravity scaling)";
        case CODE_EMPTY_VALUE: return "empty value";
        case CODE_LIMIT_EXCEEDED: return "limit exceeded";
        case CODE_HINGE_ORDER: return "hinge_min exceeds hinge_max";
        case CODE_EXT_CONFLICT: return "extension field given both under nodes and extensions";
        case CODE_EXT_NOT_IMPLEMENTED: return "extension is registered but not yet implemented in this library";
        case CODE_EXT_INSTANCE_FIELD: return "instance-level extension field is not allowed in a preset";
        case CODE_BAD_NODE_COUNT: return "invalid node count";
        case CODE_BAD_SEGMENT_LENGTH: return "invalid segment length";
        case CODE_ZERO_ARC_LENGTH: return "total arc length is zero";
        case CODE_BAD_WIND_PARAM: return "invalid wind parameter";
        case CODE_NOT_FOUND: return "not found";
        case CODE_BAD_INDEX: return "index out of range";
        case CODE_BAD_CURVE_ID: return "unknown curve id";
        case CODE_BAD_TEXT_FIELD: return "unknown text field";
        case CODE_BAD_HOST_CONVENTION: return "invalid host convention";
        case CODE_BAD_MATRIX: return "matrix is not finite or its bottom row is not (0,0,0,1)";
        case CODE_NON_RIGID: return "matrix cannot be orthonormalized (degenerate or mirrored)";
        case CODE_BAD_SKELETON: return "invalid skeleton hierarchy";
        case CODE_BAD_BONE_INDEX: return "bone index out of range";
        case CODE_BAD_COLLIDER: return "invalid collider primitive";
        case CODE_WRONG_STATE: return "a previous stage has not been completed";
        case CODE_CHAIN_TOO_SHORT: return "chain has fewer than 2 nodes";
        case CODE_CHAIN_TOO_LONG: return "chain has more than 512 nodes";
        case CODE_TOO_MANY_CHAINS: return "more than 256 chains";
        case CODE_NO_PRESET: return "chain has no preset";
        case CODE_ZERO_LENGTH_SEGMENT: return "adjacent chain nodes coincide";
        case CODE_CORE_REJECTED: return "the core rejected the generated model";
        case CODE_NON_FINITE_INPUT: return "non-finite input value";
        case CODE_TOO_MANY_COLLISION_BONES: return "more than 4096 collision bones";
        case CODE_BAD_FLAGS: return "unknown flag or enum value";
        case CODE_NO_CHAINS: return "no buildable physics chains (static or prop model)";
        case CODE_NON_UNIFORM_SCALE: return "armature matrix has non-uniform scale or shear (apply scale first)";
        case CODE_UNSUPPORTED: return "operation is not yet supported";
        case CODE_BAD_SESSION_CONFIG: return "invalid session configuration";
        case CODE_BAD_FRAME_INFO: return "invalid frame info";
        case CODE_CACHE_MISS: return "target frame is outside snapshot cache coverage";
        case CODE_TOPOLOGY_MISMATCH: return "model topology does not match session";
        case CODE_CORE_RUNTIME_ERROR: return "core solver returned an error";
        case CODE_X4_KEEP_AMBIGUOUS_PLANE: return "X4 geom_keep / vel_history: the chain selects more than one bound plane";
        case CODE_X4_KEEP_X7_CONFLICT: return "X4 geom_keep cannot be combined with X7 in the same instance";
        case CODE_ASSET_NO_BINDING: return "asset has no editor.miyura_rig binding (or its format revision is newer)";
        case CODE_ASSET_BONE_NOT_FOUND: return "asset bone name not found in the host skeleton";
        case CODE_ASSET_BONE_AMBIGUOUS: return "asset bone name is not unique in the host skeleton";
        case CODE_ASSET_TOPOLOGY_MISMATCH: return "asset chain bones do not match the host skeleton topology";
        case CODE_ASSET_REST_MISMATCH: return "host rest pose deviates from the asset model beyond the rejection threshold";
        case CODE_BAD_CHAIN_REF: return "invalid cross-chain reference (self, duplicate, cycle, out of range, inactive chain or over limit)";
        case CODE_SCALE_MISMATCH: return "armature scale of this frame differs from the declared armature scale";
        default: return "unknown error";
    }
}

}  // namespace miyura_rig
