// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>

#include "common/errors.h"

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
