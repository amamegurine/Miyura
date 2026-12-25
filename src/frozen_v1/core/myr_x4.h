// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {

bool x4_geom_keep_select(uint8_t axis, const float th_c[2], const float bmin[2], const float bmax[2], V3 nl, float tau,
                         float theta_out[2]);

}
}
