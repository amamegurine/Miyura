// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {

bool s3c8_solve(V3 x0, const V3* n, const float* b, uint32_t m, V3* delta_out);

}
}
