// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

namespace miyura::k {

inline float bits(uint32_t b) {
  float f;
  std::memcpy(&f, &b, sizeof f);
  return f;
}
inline uint32_t bits_of(float f) {
  uint32_t b;
  std::memcpy(&b, &f, sizeof b);
  return b;
}

inline constexpr float ZERO    = 0x0.0p+0f;
inline constexpr float ONE     = 0x1.0p+0f;
inline constexpr float NEG_ONE = -0x1.0p+0f;
inline constexpr float HALF    = 0x1.0p-1f;
inline constexpr float QUARTER = 0x1.0p-2f;
inline constexpr float TWO     = 0x1.0p+1f;

inline constexpr float PI      = 0x1.921fb6p+1f;
inline constexpr float PI_2    = 0x1.921fb6p+0f;
inline constexpr float DEG2RAD = 0x1.1df46ap-6f;
inline constexpr float RAD2DEG = 0x1.ca5dc2p+5f;
inline constexpr float PI_4    = 0x1.921fb6p-1f;
inline constexpr float PI3_4   = 0x1.2d97c8p+1f;

inline constexpr float EPS_GEOM  = 0x1.0c6f7ap-20f;
inline constexpr float EPS_ORTHO = 0x1.a36e2ep-14f;
inline constexpr float EPS_NORM  = 0x1.a36e2ep-14f;
inline constexpr float L_SHORT   = 0x1.47ae14p-7f;
inline constexpr float TAU_MIN   = 0x1.4484cp-100f;
inline constexpr float EPS_PAR   = 0x1.0c6f7ap-20f;

inline constexpr float W_MIN = 0x1.0c6f7ap-20f;

inline constexpr float V_MAX0     = 0x1.99999ap-3f;
inline constexpr float Y_SENTINEL = 0x1.f48p+9f;
inline constexpr float G0         = 0x1.39999ap+3f;

inline constexpr float WARM_DT0   = 0x1.0p+2f;
inline constexpr float WARM_DECAY = HALF;
inline constexpr float WARM_MIN   = ONE;
inline constexpr uint32_t DEFAULT_WARMUP_ROUNDS = 60u;

}
