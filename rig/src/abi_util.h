// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C ABI 薄封装共用的小工具（abi.cpp 与 abi_model.cpp 共用）。无全局可变状态。
#pragma once
#include <cstring>
#include <new>
#include <string>

#include "errors.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {
namespace abi {

inline MiyuraRigStatus status_from_code(uint32_t code) {
    switch (code) {
        case CODE_NONE: return MIYURA_RIG_OK;
        case CODE_JSON_DOCUMENT_TOO_LARGE: return MIYURA_RIG_ERR_LIMIT_EXCEEDED;
        case CODE_UNSUPPORTED_SCHEMA_VERSION: return MIYURA_RIG_ERR_UNSUPPORTED_VERSION;
        case CODE_NEEDS_X1_EXTENSION: return MIYURA_RIG_ERR_NEEDS_EXTENSION;
        case CODE_LIMIT_EXCEEDED: return MIYURA_RIG_ERR_LIMIT_EXCEEDED;
        case CODE_NOT_FOUND: return MIYURA_RIG_ERR_NOT_FOUND;
        case CODE_WRONG_STATE: return MIYURA_RIG_ERR_WRONG_STATE;
        case CODE_CORE_REJECTED: return MIYURA_RIG_ERR_CORE_REJECTED;
        case CODE_TOO_MANY_CHAINS:
        case CODE_CHAIN_TOO_LONG:
        case CODE_TOO_MANY_COLLISION_BONES: return MIYURA_RIG_ERR_LIMIT_EXCEEDED;
        case CODE_UNSUPPORTED: return MIYURA_RIG_ERR_UNSUPPORTED;
        case CODE_CACHE_MISS: return MIYURA_RIG_ERR_CACHE_MISS;
        case CODE_NO_CHAINS: return MIYURA_RIG_ERR_NO_CHAINS;
        case CODE_CORE_RUNTIME_ERROR: return MIYURA_RIG_ERR_CORE_REJECTED;
        default: break;
    }
    if (code >= 100 && code < 200) return MIYURA_RIG_ERR_JSON_SYNTAX;
    if (code >= 200 && code < 300) return MIYURA_RIG_ERR_SCHEMA;
    return MIYURA_RIG_ERR_INVALID_ARGUMENT;
}

inline bool err_size_ok(const MiyuraRigError* e) { return e == nullptr || e->struct_size >= sizeof(MiyuraRigError); }

inline void clear_error(MiyuraRigError* e) {
    if (!e) return;
    uint32_t sz = e->struct_size;
    std::memset(e, 0, sizeof(MiyuraRigError));
    e->struct_size = sz;
    e->object_index = -1;
    e->frame_index = -1;
    e->chain_index = e->node_index = e->bone_index = -1;
    e->message = code_message(CODE_NONE);
}

inline void fill_error(MiyuraRigError* e, const Error& src) {
    if (!e) return;
    clear_error(e);
    e->code = src.code;
    e->object_kind = src.object_kind;
    e->object_index = src.object_index;
    e->byte_offset = src.offset;
    e->line = src.line;
    e->column = src.column;
    e->message = code_message(src.code);
    e->path_length = static_cast<uint32_t>(src.path.size());
    size_t n = src.path.size() < sizeof(e->path) - 1 ? src.path.size() : sizeof(e->path) - 1;
    std::memcpy(e->path, src.path.data(), n);
    e->path[n] = '\0';
    e->chain_index = src.chain_index;
    e->node_index = src.node_index;
    e->bone_index = src.bone_index;
    e->core_status = src.core_status;
    e->reserved0 = src.field_code;  // 核心 MiyuraErrorDetail.field_code；无则 0
    size_t bn = src.bone_name.size() < sizeof(e->bone_name) - 1 ? src.bone_name.size() : sizeof(e->bone_name) - 1;
    std::memcpy(e->bone_name, src.bone_name.data(), bn);
    e->bone_name[bn] = '\0';
}

inline MiyuraRigStatus write_text(const std::string& s, char* buf, size_t cap, size_t* needed) {
    if (!needed) return MIYURA_RIG_ERR_NULL_POINTER;
    *needed = s.size();
    if (!buf || cap < s.size() + 1) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(buf, s.data(), s.size());
    buf[s.size()] = '\0';
    return MIYURA_RIG_OK;
}

// 数组输出：out 为 NULL 或 cap 不足 -> BUFFER_TOO_SMALL，*needed 为元素数
template <class T, class V>
inline MiyuraRigStatus write_array(const V& src, T* out, size_t cap, size_t* needed) {
    if (!needed) return MIYURA_RIG_ERR_NULL_POINTER;
    *needed = src.size();
    if (src.size() == 0) return MIYURA_RIG_OK;
    if (!out || cap < src.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < src.size(); ++i) out[i] = static_cast<T>(src[i]);
    return MIYURA_RIG_OK;
}

// 规则 / 预设变了之后：分组结果作废，并按此前的选项自动重新派生（abi.cpp 定义；载入与预设编辑共用）
void rederive_after_change(MiyuraRigContext* ctx);

template <class Fn>
inline MiyuraRigStatus guarded(Fn fn) {
    try {
        return fn();
    } catch (const std::bad_alloc&) {
        return MIYURA_RIG_ERR_OUT_OF_MEMORY;
    } catch (...) {
        return MIYURA_RIG_ERR_INTERNAL;
    }
}

template <class T>
inline bool size_ok(const T* p) { return p->struct_size >= sizeof(T); }

}  // namespace abi
}  // namespace miyura_rig
