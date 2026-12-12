// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 行为档案 2 保留率表。表内容由 tools/gen_retention_table.py 生成并核对 SHA-256。
#pragma once

#include <cstdint>
#include <cstring>

namespace miyura {

// kRetentionBits[(k - 1) * 16 + (j - 1)] 为 ρ_h = T[k][j] 的 binary32 位模式（k = 1..256，j = 1..16）
extern const uint32_t kRetentionBits[4096];

// ρ_h：k = retention_k（1..256），h = Δt_eff 在 {j / 16} 栅格上（已校验），j = h · 16
inline float retention_rho(uint32_t k, float h) {
    const uint32_t j = static_cast<uint32_t>(h * 16.0f);
    float r;
    std::memcpy(&r, &kRetentionBits[(k - 1u) * 16u + (j - 1u)], 4);
    return r;
}

}  // namespace miyura
