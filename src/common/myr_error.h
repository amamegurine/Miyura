// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "miyura/miyura.h"

namespace miyura {

// Where a 2.1 call failed. Filled by the validation passes when a non-null pointer is supplied; the 2.0
// entry points pass nullptr and never see it.
struct ErrDetail {
    uint32_t stage = MIYURA_STAGE_ARGUMENT;
    uint32_t field_offset = MIYURA_ERROR_NO_FIELD;
    int32_t object_index = -1;
    int32_t sub_index = -1;
    int32_t legacy_status = 0;
};

inline MiyuraStatus efail(ErrDetail* e, MiyuraStatus st, uint32_t stage, uint32_t field_offset = MIYURA_ERROR_NO_FIELD,
                          int32_t object_index = -1, int32_t sub_index = -1) {
    if (e) {
        e->stage = stage;
        e->field_offset = field_offset;
        e->object_index = object_index;
        e->sub_index = sub_index;
    }
    return st;
}

// Writes the detail of a failed call when err is non-null and carries the exact 2.1 size.
inline void write_error_info(MiyuraErrorInfo* err, MiyuraStatus st, const ErrDetail& d) {
    if (!err || err->struct_size != sizeof(MiyuraErrorInfo) || st == MIYURA_OK) return;
    err->status = st;
    err->stage = d.stage;
    err->field_offset = d.field_offset;
    err->object_index = d.object_index;
    err->sub_index = d.sub_index;
    err->legacy_status = (st == MIYURA_ERR_LEGACY_BACKEND_REJECTED) ? d.legacy_status : 0;
    err->flags = 0u;
    err->reserved0[0] = 0u;
    err->reserved0[1] = 0u;
}

}  // namespace miyura

#define MYR_OFF(T, f) static_cast<uint32_t>(offsetof(T, f))
