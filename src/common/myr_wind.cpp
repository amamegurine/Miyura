// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "common/myr_wind.h"

#include <cstdint>

namespace miyura {

namespace {

constexpr double kTwoPiD = 6.283185307179586476925286766559;

inline float reduce_angle_rad(double freq_hz, double sim_time_seconds) {
    if (freq_hz == 0.0 || sim_time_seconds == 0.0) return 0.0f;
    const double cycles = freq_hz * sim_time_seconds;
    const int64_t whole = static_cast<int64_t>(cycles);
    const double frac = cycles - static_cast<double>(whole);
    return static_cast<float>(frac * kTwoPiD);
}

}  // namespace

V3 sample_wind_field(const MiyuraWindFieldDesc* wind, V3 p, double sim_time_seconds) {
    if (!wind || (wind->flags & MIYURA_WIND_FLAG_ENABLED) == 0u) return v3_zero();
    const V3 v_base{wind->base_velocity_mps[0], wind->base_velocity_mps[1], wind->base_velocity_mps[2]};
    const V3 u_w = normalize_or(v_base, V3{1.0f, 0.0f, 0.0f});
    const float spatial = (wind->flags & MIYURA_WIND_FLAG_SPATIAL_PHASE)
                              ? (wind->spatial_wave_number * dot(u_w, p))
                              : 0.0f;
    const float phi0 = wind->phase_offset_rad + static_cast<float>(wind->seed & 1023u) * 0.006135923f;

    float mod = 0.0f;
    if ((wind->flags & MIYURA_WIND_FLAG_GUST) && wind->gust_amplitude_mps > 0.0f) {
        const float pg = reduce_angle_rad(static_cast<double>(wind->gust_freq_hz), sim_time_seconds);
        mod = mod + (wind->gust_amplitude_mps * sin_f32((pg + spatial) + phi0));
    }
    if (wind->turbulence_amplitude_mps > 0.0f) {
        const float pt = reduce_angle_rad(static_cast<double>(wind->turbulence_freq_hz), sim_time_seconds);
        const float turb_arg = (pt + (1.37f * spatial)) + (0.7f * phi0);
        mod = mod + (wind->turbulence_amplitude_mps * sin_f32(turb_arg));
    }
    return add(v_base, mul(mod, u_w));
}

}  // namespace miyura
