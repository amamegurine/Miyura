// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 首个错误定位的内部记录器。
// 校验函数在返回首个错误码的同时调用 diag_fail 填写定位；dg 为空时零开销。
// 所有校验路径（miyura_create、miyura_validate_config、miyura_update_params、每帧 ⑨(i)）共用同一套函数，
// 保证返回码与定位在各入口间逐位一致。
#pragma once

#include <cstdint>

#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"

namespace miyura {

// 阶段号（stage）与 ⑨ 子层号（substage，(a)..(j) = 1..10）
enum : uint32_t {
    STAGE_NULL = 1,      // ①
    STAGE_SIZE = 2,      // ②
    STAGE_VERSION = 3,   // ③
    STAGE_CONTENT = 9,   // ⑨
};
enum : uint32_t {
    SUB_A = 1, SUB_B = 2, SUB_C = 3, SUB_D = 4, SUB_E = 5,
    SUB_F = 6, SUB_G = 7, SUB_H = 8, SUB_I = 9, SUB_J = 10,
};

// 内部定位记录（与 MiyuraErrorDetail 的 36 字节有效负载一一对应，不含 struct_size）
struct Diag {
    MiyuraStatus status = MIYURA_OK;
    int32_t chain_index = -1;
    int32_t node_index = -1;
    int32_t item_index = -1;
    uint32_t field_code = 0;
    uint32_t stage = 0;
    uint32_t substage = 0;
    int32_t element_index = -1;
};

// 记录首个错误并返回 status（调用方写 `return diag_fail(dg, ...)`）。
// 约定：只有第一次调用生效（防止外层覆盖内层更精确的定位）。
inline MiyuraStatus diag_fail(Diag* dg, MiyuraStatus st, uint32_t stage, uint32_t substage, uint32_t field_code,
                              int32_t chain = -1, int32_t node = -1, int32_t item = -1, int32_t element = -1) {
    if (dg && dg->status == MIYURA_OK) {
        dg->status = st;
        dg->stage = stage;
        dg->substage = (stage == STAGE_CONTENT) ? substage : 0u;
        dg->field_code = field_code;
        dg->chain_index = chain;
        dg->node_index = node;
        dg->item_index = item;
        dg->element_index = element;
    }
    return st;
}

// 把 Diag 写入调用方的 MiyuraErrorDetail：只写偏移 4..35，保留 struct_size 与 36 字节之后的尾部
inline void diag_write(const Diag& dg, MiyuraErrorDetail* out) {
    out->status = dg.status;
    out->chain_index = dg.chain_index;
    out->node_index = dg.node_index;
    out->item_index = dg.item_index;
    out->field_code = dg.field_code;
    out->stage = dg.stage;
    out->substage = dg.substage;
    out->element_index = dg.element_index;
}

// 官方扩展内部字段编码：(extension_id << 16) | local_code；私有扩展统一 0x0A01
inline uint32_t ext_field_code(uint32_t extension_id, uint32_t local_code) {
    return (extension_id >= MIYURA_EXTENSION_ID_PRIVATE_MIN) ? MIYURA_FIELD_EXT_PRIVATE_PARAMS
                                                             : ((extension_id << 16) | (local_code & 0xFFFFu));
}
constexpr uint32_t EXT_LOCAL_TOPOLOGY_DIFF = 0x7FFFu;  // ⑨(j) 专用，永久保留

}  // namespace miyura
