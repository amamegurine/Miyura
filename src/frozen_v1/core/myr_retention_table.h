// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

namespace miyura {

extern const uint32_t kRetentionBits[4096];

inline float retention_rho(uint32_t k, float h) {
    const uint32_t j = static_cast<uint32_t>(h * 16.0f);
    float r;
    std::memcpy(&r, &kRetentionBits[(k - 1u) * 16u + (j - 1u)], 4);
    return r;
}

}
