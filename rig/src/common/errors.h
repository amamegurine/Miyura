// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <string>

#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

enum Code : uint32_t {
    CODE_NONE = 0,
    CODE_JSON_EMPTY_DOCUMENT = 100,
    CODE_JSON_UNEXPECTED_END = 101,
    CODE_JSON_UNEXPECTED_CHARACTER = 102,
    CODE_JSON_TRAILING_COMMA = 103,
    CODE_JSON_COMMENT = 104,
    CODE_JSON_DUPLICATE_KEY = 105,
    CODE_JSON_INVALID_UTF8 = 106,
    CODE_JSON_TOO_DEEP = 107,
    CODE_JSON_BAD_NUMBER = 108,
    CODE_JSON_NUMBER_OUT_OF_RANGE = 109,
    CODE_JSON_BAD_ESCAPE = 110,
    CODE_JSON_BAD_SURROGATE = 111,
    CODE_JSON_CONTROL_CHARACTER = 112,
    CODE_JSON_TRAILING_GARBAGE = 113,
    CODE_JSON_DOCUMENT_TOO_LARGE = 114,
    CODE_TYPE_MISMATCH = 200,
    CODE_MISSING_REQUIRED = 201,
    CODE_UNKNOWN_FIELD = 202,
    CODE_OUT_OF_RANGE = 203,
    CODE_BAD_ENUM = 204,
    CODE_UNSUPPORTED_SCHEMA_VERSION = 205,
    CODE_DUPLICATE_NAME = 206,
    CODE_BAD_PATTERN = 207,
    CODE_BAD_CURVE = 208,
    CODE_EMPTY_VALUE = 210,
    CODE_LIMIT_EXCEEDED = 211,
    CODE_BAD_NODE_COUNT = 300,
    CODE_BAD_SEGMENT_LENGTH = 301,
    CODE_ZERO_ARC_LENGTH = 302,
    CODE_NOT_FOUND = 304,
    CODE_BAD_INDEX = 305,
    CODE_BAD_HOST_CONVENTION = 400,
    CODE_BAD_MATRIX = 401,
    CODE_NON_RIGID = 402,
    CODE_BAD_SKELETON = 403,
    CODE_BAD_BONE_INDEX = 404,
    CODE_BAD_COLLIDER = 405,
    CODE_WRONG_STATE = 406,
    CODE_CHAIN_TOO_SHORT = 407,
    CODE_CHAIN_TOO_LONG = 408,
    CODE_TOO_MANY_CHAINS = 409,
    CODE_NO_PRESET = 410,
    CODE_ZERO_LENGTH_SEGMENT = 411,
    CODE_CORE_REJECTED = 412,
    CODE_NON_FINITE_INPUT = 413,
    CODE_BAD_FLAGS = 415,
    CODE_NO_CHAINS = 416,
    CODE_NON_UNIFORM_SCALE = 417,
    CODE_ASSET_NO_BINDING = 420,
    CODE_ASSET_BONE_NOT_FOUND = 421,
    CODE_ASSET_BONE_AMBIGUOUS = 422,
    CODE_ASSET_TOPOLOGY_MISMATCH = 423,
    CODE_ASSET_REST_MISMATCH = 424,
    CODE_ASSET_DIGEST_MISMATCH = 425,
    CODE_ASSET_RULE_VERSION = 426,
    CODE_BAD_SESSION_CONFIG = 501,
    CODE_BAD_STEP_OPTIONS = 502,
    CODE_CORE_RUNTIME_ERROR = 505,
    // 2.1
    CODE_PROFILE_SELECTION = 506,
    CODE_EXTENSION_SELECTION = 507,
    CODE_FP_ENV = 508,
    CODE_NON_FINITE_COMPUTATION = 509,
    CODE_SNAPSHOT_MISMATCH = 510,
    CODE_UNSUPPORTED = 511,
};

// Detailed code for a core refusal: the 2.1 core statuses get their own codes, every other status the
// 2.0 code of the calling path (fallback).
inline uint32_t core_detail_code(int32_t core_status, uint32_t fallback) {
    switch (core_status) {
        case 9: return CODE_PROFILE_SELECTION;         // MIYURA_ERR_UNSUPPORTED_PROFILE
        case 10: return CODE_EXTENSION_SELECTION;      // MIYURA_ERR_UNSUPPORTED_EXTENSION
        case 11: return CODE_FP_ENV;                   // MIYURA_ERR_INCOMPATIBLE_FP_ENV
        case 12: return CODE_NON_FINITE_COMPUTATION;   // MIYURA_ERR_NON_FINITE_COMPUTATION
        case 14: return CODE_SNAPSHOT_MISMATCH;        // MIYURA_ERR_SNAPSHOT_MISMATCH
        default: return fallback;
    }
}

enum ObjectKind : uint32_t {
    OBJ_NONE = 0, OBJ_DOCUMENT = 1, OBJ_RULE = 2, OBJ_PRESET = 3, OBJ_NON_PHYSICAL = 4,
    OBJ_BONE = 5, OBJ_CHAIN = 6, OBJ_NODE = 7, OBJ_COLLIDER = 8, OBJ_MODEL = 9, OBJ_CONVENTION = 10,
    OBJ_SESSION = 11, OBJ_FRAME = 12,
};

struct Error {
    uint32_t code = CODE_NONE;
    std::string path;           // JSON pointer, empty for non-JSON sources
    uint64_t offset = 0;
    uint32_t line = 0;
    uint32_t column = 0;
    int32_t object_index = -1;
    uint32_t object_kind = 0;
    int32_t chain_index = -1;
    int32_t node_index = -1;
    int32_t bone_index = -1;
    int32_t core_status = 0;
    int64_t frame_index = -1;
    std::string bone_name;
};

const char* code_message(uint32_t code);  // static string, never NULL

// RFC 6901: append one reference token to a pointer
inline void pointer_append(std::string& path, const std::string& token) {
    path.push_back('/');
    for (char c : token) {
        if (c == '~') path += "~0";
        else if (c == '/') path += "~1";
        else path.push_back(c);
    }
}

}  // namespace miyura_rig
