// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.4 曲线：常数或分段线性关键点。求值顺序固定，保证逐位可复现。
// 采样点（n = 链的节点总数，含根节点 0；输出 out[0..n-1]，宿主取 out[1..n-1] 给非根节点）：
//   按序号模式：t_i = (float)i / (float)(n-1)，单次除法舍入；n = 1 时只有 t_0 = 0（约定）。
//   按弧长模式：seg[j]（j = 0..n-2）为节点 j 到 j+1 的静止骨长，要求有限且 >= 0；
//               s_0 = 0，s_i = s_{i-1} + seg[i-1]（从左向右逐项单精度相加）；S = s_{n-1}；
//               t_i = s_i / S；S = 0 报错 CODE_ZERO_ARC_LENGTH（不猜测）。n = 1 时 t_0 = 0。
// 求值 eval(t)：
//   常数曲线直接返回常数。
//   关键点曲线（K >= 2，t_k 严格升序，均在 [0,1]）：
//     t <= t_0 或 t 为 NaN 取 v_0；t >= t_{K-1} 取 v_{K-1}；
//     否则取满足 t < t_{k+1} 的最小 k（线性扫描），
//       du = t_{k+1} - t_k；u = (t - t_k) / du，夹到 [0,1]；
//       w0 = 1 - u；p = v_k * w0；q = v_{k+1} * u；r = p + q；
//       最后把 r 夹到 [min(v_k, v_{k+1}), max(v_k, v_{k+1})]（保证值域不越出关键点的合法范围）。
//   不使用 FMA、不使用 libm。
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "errors.h"

namespace miyura_rig {

struct KeyPoint {
    float t = 0.0f;
    float v = 0.0f;
};

struct Curve {
    bool is_constant = true;
    float value = 0.0f;
    std::vector<KeyPoint> keys;
};

constexpr uint32_t kMaxCurveNodes = 512;   // 与 S1 单链节点数上限一致
constexpr size_t kMaxCurveKeys = 64;

float eval_curve(const Curve& c, float t);

// 采样。seg_lengths 为 NULL 时按序号；否则按弧长，长度为 n-1（n = 1 时可为 NULL 或任意）。
// 失败不写 out；不分配内存。
bool sample_curve(const Curve& c, uint32_t n, const float* seg_lengths, float* out, Error& err);

}  // namespace miyura_rig
