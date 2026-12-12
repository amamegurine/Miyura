// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X4（第 2、3 版）对外可测的纯函数。
#pragma once

#include <cstdint>

#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {

// 第 2–6 项：几何保持的写回方向改选（复核未改，定稿）。
// axis：axis_i；th_c：第 3 步结果；bmin / bmax：静态盒形区间；nl：局部平面法向（单位）；tau：门限。
// 未触发（η(θ^c) >= τ）返回 false；否则写出改选后的角度并返回 true。
bool x4_geom_keep_select(uint8_t axis, const float th_c[2], const float bmin[2], const float bmax[2], V3 nl, float tau,
                         float theta_out[2]);

}  // namespace ext
}  // namespace miyura
