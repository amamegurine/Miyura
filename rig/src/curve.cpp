// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 曲线（常数或分段线性）采样的实现，求值顺序固定（接口见 curve.h）。
#include "curve.h"

#include <cmath>

namespace miyura_rig {

float eval_curve(const Curve& c, float t) {
    if (c.is_constant) return c.value;
    const size_t K = c.keys.size();
    if (!(t > c.keys[0].t)) return c.keys[0].v;
    if (!(t < c.keys[K - 1].t)) return c.keys[K - 1].v;
    size_t k = 0;
    while (!(t < c.keys[k + 1].t)) ++k;
    const KeyPoint& a = c.keys[k];
    const KeyPoint& b = c.keys[k + 1];
    float du = b.t - a.t;
    float num = t - a.t;
    float u = num / du;
    if (!(u > 0.0f)) u = 0.0f;
    if (u > 1.0f) u = 1.0f;
    float w0 = 1.0f - u;
    float p = a.v * w0;
    float q = b.v * u;
    float r = p + q;
    float lo = a.v < b.v ? a.v : b.v;
    float hi = a.v < b.v ? b.v : a.v;
    if (r < lo) r = lo;
    if (r > hi) r = hi;
    return r;
}

bool sample_curve(const Curve& c, uint32_t n, const float* seg_lengths, float* out, Error& err) {
    auto bad = [&](uint32_t code) { err = Error(); err.code = code; return false; };
    if (n < 1 || n > kMaxCurveNodes) return bad(CODE_BAD_NODE_COUNT);
    if (!out) return bad(CODE_BAD_NODE_COUNT);
    if (n == 1) {
        out[0] = eval_curve(c, 0.0f);
        return true;
    }
    if (!seg_lengths) {
        const float denom = static_cast<float>(n - 1u);
        for (uint32_t i = 0; i < n; ++i) {
            float t = static_cast<float>(i) / denom;
            out[i] = eval_curve(c, t);
        }
        return true;
    }
    float total = 0.0f;
    for (uint32_t j = 0; j + 1 < n; ++j) {
        float L = seg_lengths[j];
        if (!std::isfinite(L) || !(L >= 0.0f)) {
            bad(CODE_BAD_SEGMENT_LENGTH);
            err.object_index = static_cast<int32_t>(j);
            return false;
        }
        total = total + L;
    }
    if (!std::isfinite(total)) return bad(CODE_BAD_SEGMENT_LENGTH);
    if (!(total > 0.0f)) return bad(CODE_ZERO_ARC_LENGTH);
    float s = 0.0f;
    out[0] = eval_curve(c, 0.0f);
    for (uint32_t i = 1; i < n; ++i) {
        s = s + seg_lengths[i - 1];
        float t = s / total;
        if (t > 1.0f) t = 1.0f;
        out[i] = eval_curve(c, t);
    }
    return true;
}

}  // namespace miyura_rig
