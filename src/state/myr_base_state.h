// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "state/myr_instance.h"

namespace miyura {

struct BaseField {
    uint32_t region;     // number, 1..17
    size_t offset;       // from the start of the base state
    size_t elem_bytes;   // header: 24, vector: 12, matrix: 64, flag / sign: 1
    size_t count;
};

constexpr uint32_t kBaseLayoutVersion = 1u;
constexpr uint32_t kBaseFieldMax = 17u;

// Fields in address order; sheet fields (14..17) only when the model has sheets. Returns the count.
uint32_t base_state_fields(const Model& m, const StateLayout& ly, BaseField out[kBaseFieldMax]);

}  // namespace miyura
