// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "myr_sfmath.h"

#include <cstdint>

#include "myr_dd_internal.h"

namespace miyura {

using namespace dd_detail;

namespace {

// ln(2) 的双双分解与拆分常数（gen_math_constants.py）
const DD DD_LN2  = {dfrom(0x3fe62e42fefa39efULL), dfrom(0x3c7abc9e3b39803fULL)};
const double INV_LN2 = dfrom(0x3ff71547652b82feULL);
const double LN2_HI_SPLIT = dfrom(0x3fe62e42fefa3000ULL);
const double LN2_LO_SPLIT = dfrom(0x3d53de6af278ece6ULL);

// ---------------------------------------------------------------- exp_f32
// Exact binary32 thresholds:
//   x >= 88.72283935546875f (0x42b17218) -> +Inf
//   x <= -103.97208404541016f (0xc2cff1b5) -> +0.0f
inline bool exp_special(float x, float* out) {
    uint32_t u = fbits(x);
    uint32_t a = u & 0x7fffffffu;
    if (a > 0x7f800000u) { *out = x + x; return true; }          // NaN -> quiet NaN
    if (a == 0x7f800000u) { *out = (u >> 31) ? 0.0f : x; return true; }  // -Inf -> +0, +Inf -> +Inf
    if (a == 0u) { *out = 1.0f; return true; }                   // ±0 -> 1
    if (x >= 88.72283935546875f) { *out = ffrom(0x7f800000u); return true; }
    if (x <= -103.97208404541016f) { *out = 0.0f; return true; }
    return false;
}

inline int exp_reduce_k(double xd) {
    double t = xd * INV_LN2;
    return static_cast<int>(t >= 0.0 ? (t + 0.5) : (t - 0.5));
}

bool exp_fast(float x, float* out) {
    double xd = static_cast<double>(x);
    int k = exp_reduce_k(xd);
    double kd = static_cast<double>(k);
    double r = (xd - (kd * LN2_HI_SPLIT)) - (kd * LN2_LO_SPLIT);
    double p = K.e[12];
    for (int n = 11; n >= 1; --n) p = (p * r) + K.e[n];
    p = 1.0 + (r * p);
    // Exact power-of-two scaling in binary64 (k in [-150, +128])
    double scale = dfrom(static_cast<uint64_t>(1023 + k) << 52);
    double y = p * scale;
    double e = y * 0x1p-47;
    return round_safe(y, e, out);
}

float exp_slow_impl(float x) {
    double xd = static_cast<double>(x);
    int k = exp_reduce_k(xd);
    DD r = dd_sub(DD{xd, 0.0}, dd_mul_d(DD_LN2, static_cast<double>(k)));
    DD inv[21];
    inv[0] = {1.0, 0.0};
    for (int n = 1; n <= 20; ++n) inv[n] = dd_div(inv[n - 1], DD{static_cast<double>(n), 0.0});
    DD p = inv[20];
    for (int n = 19; n >= 1; --n) p = dd_add(dd_mul(p, r), inv[n]);
    p = dd_add(DD{1.0, 0.0}, dd_mul(r, p));
    double scale = dfrom(static_cast<uint64_t>(1023 + k) << 52);
    DD y = {p.hi * scale, p.lo * scale};
    return dd_to_float_pos(y);
}

}  // namespace

float exp_f32(float x) {
    float r;
    if (exp_special(x, &r)) return r;
    if (exp_fast(x, &r)) return r;
    return exp_slow_impl(x);
}

namespace sfm_detail {
float exp_slow(float x) {
    float r;
    if (exp_special(x, &r)) return r;
    return exp_slow_impl(x);
}
bool exp_fast_ok(float x) {
    float r;
    if (exp_special(x, &r)) return true;
    return exp_fast(x, &r);
}
}  // namespace sfm_detail

}  // namespace miyura
