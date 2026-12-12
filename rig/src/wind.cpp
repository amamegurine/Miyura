// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 风与湍流的求值实现，纯函数、逐位可复现（接口见 wind.h）。
#include "wind.h"

#include <cmath>

namespace miyura_rig {

uint64_t splitmix64_mix(uint64_t z) {
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ull;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBull;
    return z ^ (z >> 31);
}

uint64_t counter_hash(uint64_t seed, uint64_t a, uint64_t b) {
    uint64_t h = splitmix64_mix(seed + kSplitmixGamma * (a + 1u));
    return splitmix64_mix(h + kSplitmixGamma * (b + 1u));
}

float lattice_value(uint64_t seed, uint64_t axis, int64_t cell) {
    uint64_t h = counter_hash(seed, axis, static_cast<uint64_t>(cell));
    float k = static_cast<float>(static_cast<uint32_t>(h >> 40));  // 0 .. 2^24-1，精确
    float v = k * 0x1p-23f;                                         // 精确
    return v - 1.0f;                                                // 精确
}

float noise1d(uint64_t seed, uint64_t axis, float x) {
    int64_t c = static_cast<int64_t>(x);  // 向零截断
    if (static_cast<float>(c) > x) --c;   // 变成 floor
    float t = x - static_cast<float>(c);
    float a = 2.0f * t;
    float b = 3.0f - a;
    float q = t * t;
    float s = q * b;
    if (!(s > 0.0f)) s = 0.0f;
    if (s > 1.0f) s = 1.0f;
    float v0 = lattice_value(seed, axis, c);
    float v1 = lattice_value(seed, axis, c + 1);
    float d = v1 - v0;
    float m = d * s;
    return v0 + m;
}

bool wind_params_valid(const WindParams& p) {
    if (!std::isfinite(p.frequency) || !(p.frequency >= 0.0f)) return false;
    if (!std::isfinite(p.amplitude) || !(p.amplitude >= 0.0f)) return false;
    if (!(p.sync >= 0.0f && p.sync <= 1.0f)) return false;  // NaN 同样失败
    return true;
}

void wind_sample(const WindParams& p, uint32_t chain, uint32_t frame, const float base[3], float out[3]) {
    wind_sample_k(p, chain, frame, 1.0f, base, out);
}

void wind_sample_k(const WindParams& p, uint32_t chain, uint32_t frame, float step_scale, const float base[3],
                   float out[3]) {
    float step = p.frequency * step_scale;  // step_scale == 1：精确
    float pos = static_cast<float>(frame) * step;
    float u = static_cast<float>(static_cast<uint32_t>(counter_hash(p.seed, 0x100u, chain) >> 40)) * 0x1p-24f;
    float span = u * 1024.0f;
    float off = (1.0f - p.sync) * span;
    float x = pos + off;
    for (uint64_t axis = 0; axis < 3; ++axis) {
        float n = noise1d(p.seed, axis, x);
        float t = p.amplitude * n;
        out[axis] = base[axis] + t;
    }
}

bool wind_fill(const WindParams& p, const float* base_per_frame, uint32_t n_chains,
               uint32_t first_frame, uint32_t n_frames, float* out, Error& err) {
    auto bad = [&](uint32_t code) { err = Error(); err.code = code; return false; };
    if (!wind_params_valid(p)) return bad(CODE_BAD_WIND_PARAM);
    if (n_frames == 0 || n_chains == 0) return bad(CODE_BAD_WIND_PARAM);
    if (first_frame > kMaxWindFrame || n_frames > kMaxWindFrame - first_frame + 1u) return bad(CODE_BAD_WIND_PARAM);
    uint32_t last = first_frame + (n_frames - 1u);
    float last_pos = static_cast<float>(last) * p.frequency;
    if (!(last_pos + 1024.0f <= kMaxWindPosition)) return bad(CODE_BAD_WIND_PARAM);
    for (size_t i = 0; i < static_cast<size_t>(n_frames) * 3u; ++i)
        if (!std::isfinite(base_per_frame[i])) return bad(CODE_BAD_WIND_PARAM);
    // 输出 = base + amplitude * [-1,1]；base 与 amplitude 均有限，但相加可能溢出，逐帧先核对上界
    for (uint32_t f = 0; f < n_frames; ++f)
        for (int a = 0; a < 3; ++a) {
            float lim = base_per_frame[f * 3 + a] + p.amplitude;
            float lim2 = base_per_frame[f * 3 + a] - p.amplitude;
            if (!std::isfinite(lim) || !std::isfinite(lim2)) return bad(CODE_BAD_WIND_PARAM);
        }
    for (uint32_t f = 0; f < n_frames; ++f)
        for (uint32_t c = 0; c < n_chains; ++c)
            wind_sample(p, c, first_frame + f, base_per_frame + static_cast<size_t>(f) * 3u,
                        out + (static_cast<size_t>(f) * n_chains + c) * 3u);
    return true;
}

}  // namespace miyura_rig
