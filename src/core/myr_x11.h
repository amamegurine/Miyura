// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X11对外可测的纯函数。
#pragma once

#include <cstdint>

#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {

// 联合最小推出求解器：起点 x0 与 m 条半空间约束 dot(x, n_k) >= b_k（1 <= m <= 4，n_k 为单位向量）。
// 有解返回 true 并写出最小范数位移 δ；无解返回 false。
bool s3c8_solve(V3 x0, const V3* n, const float* b, uint32_t m, V3* delta_out);

}  // namespace ext
}  // namespace miyura
