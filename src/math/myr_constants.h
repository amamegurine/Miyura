// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// S6 常量表：全部按 IEEE 754 binary32 位模式定义。
// C++17 下没有 constexpr 的 bit_cast，因此常量改用十六进制浮点字面量书写；
// 每个字面量的位模式已逐一核对，与注释中的位模式完全一致（见 tests/test_math.cpp）。
#pragma once

#include <cstdint>
#include <cstring>

namespace miyura::k {

// 位模式与浮点数之间的互转（运行时使用；不参与常量初始化）。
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

// 基础常量
inline constexpr float ZERO    = 0x0.0p+0f;          // 0x00000000
inline constexpr float ONE     = 0x1.0p+0f;          // 0x3f800000
inline constexpr float NEG_ONE = -0x1.0p+0f;         // 0xbf800000
inline constexpr float HALF    = 0x1.0p-1f;          // 0x3f000000
inline constexpr float QUARTER = 0x1.0p-2f;          // 0x3e800000
inline constexpr float TWO     = 0x1.0p+1f;          // 0x40000000

// 圆周率与角度换算（换算因子不进入求解算式）
inline constexpr float PI      = 0x1.921fb6p+1f;     // 0x40490fdb
inline constexpr float PI_2    = 0x1.921fb6p+0f;     // 0x3fc90fdb
inline constexpr float DEG2RAD = 0x1.1df46ap-6f;     // 0x3c8efa35
inline constexpr float RAD2DEG = 0x1.ca5dc2p+5f;     // 0x42652ee1
// atan2 特殊值
inline constexpr float PI_4    = 0x1.921fb6p-1f;     // 0x3f490fdb
inline constexpr float PI3_4   = 0x1.2d97c8p+1f;     // 0x4016cbe4

// 校验容差与几何退化阈值
inline constexpr float EPS_GEOM  = 0x1.0c6f7ap-20f;  // 0x358637bd  (1e-6)
inline constexpr float EPS_ORTHO = 0x1.a36e2ep-14f;  // 0x38d1b717  (1e-4)
inline constexpr float EPS_NORM  = 0x1.a36e2ep-14f;  // 0x38d1b717  (1e-4)
inline constexpr float L_SHORT   = 0x1.47ae14p-7f;   // 0x3c23d70a  (0.01)
inline constexpr float TAU_MIN   = 0x1.4484cp-100f;  // 0x0da24260  (1e-30)
// 无量纲判据阈值 ε_par（与 EPS_GEOM 位模式相同、量纲不同；只用于）
inline constexpr float EPS_PAR   = 0x1.0c6f7ap-20f;  // 0x358637bd  (1e-6)

// 质量权重下界（与 EPS_GEOM 同一位模式 0x358637bd）
inline constexpr float W_MIN = 0x1.0c6f7ap-20f;      // 0x358637bd

// 速度上限、地面哨兵、参考默认重力
inline constexpr float V_MAX0     = 0x1.99999ap-3f;  // 0x3e4ccccd  (0.2)
inline constexpr float Y_SENTINEL = 0x1.f48p+9f;     // 0x447a4000  (1001.0)
inline constexpr float G0         = 0x1.39999ap+3f;  // 0x411ccccd  (9.8)

// 预热步长
inline constexpr float WARM_DT0   = 0x1.0p+2f;       // 0x40800000  (4.0)
inline constexpr float WARM_DECAY = HALF;             // 0.5
inline constexpr float WARM_MIN   = ONE;              // 1.0
inline constexpr uint32_t DEFAULT_WARMUP_ROUNDS = 60u;

}  // namespace miyura::k
