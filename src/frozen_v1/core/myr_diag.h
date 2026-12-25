// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"

namespace miyura {

enum : uint32_t {
    STAGE_NULL = 1,
    STAGE_SIZE = 2,
    STAGE_VERSION = 3,
    STAGE_CONTENT = 9,
};
enum : uint32_t {
    SUB_A = 1, SUB_B = 2, SUB_C = 3, SUB_D = 4, SUB_E = 5,
    SUB_F = 6, SUB_G = 7, SUB_H = 8, SUB_I = 9, SUB_J = 10,
};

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

inline uint32_t ext_field_code(uint32_t extension_id, uint32_t local_code) {
    return (extension_id >= MIYURA_EXTENSION_ID_PRIVATE_MIN) ? MIYURA_FIELD_EXT_PRIVATE_PARAMS
                                                             : ((extension_id << 16) | (local_code & 0xFFFFu));
}
constexpr uint32_t EXT_LOCAL_TOPOLOGY_DIFF = 0x7FFFu;

}
