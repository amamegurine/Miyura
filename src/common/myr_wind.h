// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

// Sample deterministic continuous gust wind field at world point p and time t (zero CRT trig).
V3 sample_wind_field(const MiyuraWindFieldDesc* wind, V3 p, double sim_time_seconds);

}  // namespace miyura
