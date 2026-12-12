// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

namespace miyura {

float sqrt_f32(float x);
float sin_f32(float x);
float cos_f32(float x);
float atan2_f32(float y, float x);

namespace sfm_detail {
// 仅供验证工具使用：直接走双双精度慢速路径的结果，以及快速路径是否被采纳。
float sin_slow(float x);
float cos_slow(float x);
float atan2_slow(float y, float x);
bool sin_fast_ok(float x);
bool cos_fast_ok(float x);
bool atan2_fast_ok(float y, float x);
}  // namespace sfm_detail

}  // namespace miyura
