// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>

#include "errors.h"

namespace miyura_rig {

struct WindParams {
    uint64_t seed = 0;
    float frequency = 0.0f;  // >= 0，有限
    float amplitude = 0.0f;  // >= 0，有限
    float sync = 1.0f;       // [0, 1]
};

constexpr uint64_t kSplitmixGamma = 0x9E3779B97F4A7C15ull;
constexpr uint32_t kMaxWindFrame = 1u << 24;   // 帧号转 float 仍精确的上界
constexpr float kMaxWindPosition = 8388608.0f; // 2^23：噪声位置上界
constexpr float kWindPresetRefHz = 60.0f;      // 预设 frequency 的数值按 60 Hz 标定；“格/秒”模式下换算基准

uint64_t splitmix64_mix(uint64_t z);
uint64_t counter_hash(uint64_t seed, uint64_t a, uint64_t b);
float lattice_value(uint64_t seed, uint64_t axis, int64_t cell);
float noise1d(uint64_t seed, uint64_t axis, float x);  // 要求 |x| < 2^31

// 参数校验（有限、范围）
bool wind_params_valid(const WindParams& p);

void wind_sample(const WindParams& p, uint32_t chain, uint32_t frame, const float base[3], float out[3]);

// 同上，但 pos = (float)frame * (frequency * step_scale)。step_scale = 1 时与 wind_sample 逐位相同。
// “格/秒”模式：frame 为参考栅格序号（1/ref_hz 秒一格），step_scale = kWindPresetRefHz / ref_hz，
// 即 frequency 在每秒内前进 frequency * 60 格，与宿主帧率无关。
void wind_sample_k(const WindParams& p, uint32_t chain, uint32_t frame, float step_scale, const float base[3],
                   float out[3]);

// 一次输出 [n_frames][n_chains][3]；base_per_frame 为 [n_frames][3]。
// 先校验全部输入，失败时不写 out。成功时每个输出都是有限值。
bool wind_fill(const WindParams& p, const float* base_per_frame, uint32_t n_chains,
               uint32_t first_frame, uint32_t n_frames, float* out, Error& err);

}  // namespace miyura_rig
