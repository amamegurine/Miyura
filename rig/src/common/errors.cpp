// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "common/errors.h"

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
        case CODE_UNSUPPORTED_SCHEMA_VERSION: return MIYURA_RIG_SCHEMA_V1_MESSAGE;
        case CODE_DUPLICATE_NAME: return "duplicate name";
        case CODE_BAD_PATTERN: return "invalid match pattern";
        case CODE_BAD_CURVE: return "invalid curve";
        case CODE_EMPTY_VALUE: return "empty value";
        case CODE_LIMIT_EXCEEDED: return "limit exceeded";
        case CODE_BAD_NODE_COUNT: return "invalid node count";
        case CODE_BAD_SEGMENT_LENGTH: return "invalid segment length";
        case CODE_ZERO_ARC_LENGTH: return "total arc length is zero";
        case CODE_NOT_FOUND: return "not found";
        case CODE_BAD_INDEX: return "index out of range";
        case CODE_BAD_HOST_CONVENTION: return "invalid host convention";
        case CODE_BAD_MATRIX: return "matrix is not finite or its bottom row is not (0,0,0,1)";
        case CODE_NON_RIGID: return "matrix cannot be orthonormalized (degenerate or mirrored)";
        case CODE_BAD_SKELETON: return "invalid skeleton hierarchy";
        case CODE_BAD_BONE_INDEX: return "bone index out of range";
        case CODE_BAD_COLLIDER: return "invalid collider primitive";
        case CODE_WRONG_STATE: return "a previous stage has not been completed";
        case CODE_CHAIN_TOO_SHORT: return "chain has fewer than 2 nodes";
        case CODE_CHAIN_TOO_LONG: return "chain has more than 64 nodes";
        case CODE_TOO_MANY_CHAINS: return "more than 256 chains";
        case CODE_NO_PRESET: return "chain has no preset";
        case CODE_ZERO_LENGTH_SEGMENT: return "adjacent chain nodes coincide";
        case CODE_CORE_REJECTED: return "the core rejected the generated model";
        case CODE_NON_FINITE_INPUT: return "non-finite input value";
        case CODE_BAD_FLAGS: return "unknown flag or enum value";
        case CODE_NO_CHAINS: return "no buildable simulation bodies";
        case CODE_NON_UNIFORM_SCALE: return "armature matrix has non-uniform scale or shear (apply scale first)";
        case CODE_ASSET_BONE_NOT_FOUND: return "asset bone name not found in the host skeleton";
        case CODE_ASSET_TOPOLOGY_MISMATCH: return "asset chain bones do not match the host skeleton topology";
        case CODE_ASSET_NO_BINDING: return "asset has no editor.miyura_rig binding of a supported format";
        case CODE_ASSET_BONE_AMBIGUOUS: return "asset bone name matches more than one bone";
        case CODE_ASSET_REST_MISMATCH: return "host rest geometry differs from the asset";
        case CODE_ASSET_DIGEST_MISMATCH: return "asset digest does not match the model";
        case CODE_ASSET_RULE_VERSION:
            return "compact asset of another version of the automatic rules, which this library does not rebuild to the same model";
        case CODE_BAD_SESSION_CONFIG: return "invalid session configuration";
        case CODE_BAD_STEP_OPTIONS: return "invalid step options";
        case CODE_CORE_RUNTIME_ERROR: return "core solver returned an error";
        case CODE_PROFILE_SELECTION: return "unsupported or invalid core profile selection";
        case CODE_EXTENSION_SELECTION: return "unsupported or invalid core extension selection";
        case CODE_FP_ENV: return "floating-point environment not supported (FTZ / DAZ on, or rounding not to nearest)";
        case CODE_NON_FINITE_COMPUTATION: return "the core computation produced a non-finite value; state rolled back";
        case CODE_SNAPSHOT_MISMATCH: return "snapshot belongs to another identity, topology or configuration";
        case CODE_UNSUPPORTED: return "request not supported by this version";
        default: return "unknown error";
    }
}

}  // namespace miyura_rig
