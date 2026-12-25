// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

#if defined(_M_X64) || defined(__x86_64__) || defined(_M_IX86) || defined(__i386__)
#  include <emmintrin.h>
#  define MIYURA_X86 1
#endif

namespace miyura {
namespace dd_detail {

inline uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
inline float ffrom(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
inline uint64_t dbits(double d) { uint64_t u; std::memcpy(&u, &d, 8); return u; }
inline double dfrom(uint64_t u) { double d; std::memcpy(&d, &u, 8); return d; }
inline double dabs(double d) { return dfrom(dbits(d) & 0x7fffffffffffffffULL); }

inline double sqrt_d(double x) {
#if defined(MIYURA_X86)
    return _mm_cvtsd_f64(_mm_sqrt_sd(_mm_setzero_pd(), _mm_set_sd(x)));
#elif defined(__aarch64__)
    double r;
    __asm__("fsqrt %d0, %d1" : "=w"(r) : "w"(x));
    return r;
#else
#  error "unsupported architecture"
#endif
}

// ---------------------------------------------------------------- 双双精度
struct DD { double hi, lo; };

inline DD fast_two_sum(double a, double b) {
    double s = a + b;
    double e = b - (s - a);
    return {s, e};
}
inline DD two_sum(double a, double b) {
    double s = a + b;
    double bb = s - a;
    double e = (a - (s - bb)) + (b - bb);
    return {s, e};
}
inline void split(double a, double* hi, double* lo) {
    double t = 134217729.0 * a;  // 2^27 + 1
    double h = t - (t - a);
    *hi = h;
    *lo = a - h;
}
inline DD two_prod(double a, double b) {
    double p = a * b;
    double ah, al, bh, bl;
    split(a, &ah, &al);
    split(b, &bh, &bl);
    double e = (((ah * bh - p) + ah * bl) + al * bh) + al * bl;
    return {p, e};
}
inline DD dd_add(DD a, DD b) {
    DD s = two_sum(a.hi, b.hi);
    DD t = two_sum(a.lo, b.lo);
    s.lo += t.hi;
    s = fast_two_sum(s.hi, s.lo);
    s.lo += t.lo;
    return fast_two_sum(s.hi, s.lo);
}
inline DD dd_neg(DD a) { return {-a.hi, -a.lo}; }
inline DD dd_sub(DD a, DD b) { return dd_add(a, dd_neg(b)); }
inline DD dd_mul(DD a, DD b) {
    DD p = two_prod(a.hi, b.hi);
    p.lo += a.hi * b.lo + a.lo * b.hi;
    return fast_two_sum(p.hi, p.lo);
}
inline DD dd_mul_d(DD a, double b) {
    DD p = two_prod(a.hi, b);
    p.lo += a.lo * b;
    return fast_two_sum(p.hi, p.lo);
}
inline DD dd_div(DD a, DD b) {
    double q1 = a.hi / b.hi;
    DD r = dd_sub(a, dd_mul_d(b, q1));
    double q2 = r.hi / b.hi;
    r = dd_sub(r, dd_mul_d(b, q2));
    double q3 = r.hi / b.hi;
    DD q = fast_two_sum(q1, q2);
    return dd_add(q, DD{q3, 0.0});
}
inline DD dd_sqrt(DD a) {
    if (!(a.hi > 0.0)) return {0.0, 0.0};
    double x = sqrt_d(a.hi);
    DD r = dd_sub(a, two_prod(x, x));
    double c = r.hi / (2.0 * x);
    return fast_two_sum(x, c);
}

// ---------------------------------------------------------------- 舍入到 binary32
// [y-e, y+e] 两端舍入结果相同则安全。调用方保证 e 远大于 y 的 binary64 舍入误差。
inline bool round_safe(double y, double e, float* out) {
    float lo = static_cast<float>(y - e);
    float hi = static_cast<float>(y + e);
    if (fbits(lo) == fbits(hi)) { *out = lo; return true; }
    return false;
}

// 非零有限 binary32 在数值方向上的相邻值（不调用 libm）
inline float next_toward(float f, bool up) {
    uint32_t u = fbits(f);
    bool neg = (u >> 31) != 0;
    if (up != neg) u += 1; else u -= 1;
    return ffrom(u);
}

// 双双值 hi + lo 的正确舍入（结果非零、不上溢）
inline float dd_to_float(DD v) {
    float f = static_cast<float>(v.hi);
    if (v.lo == 0.0) return f;
    double back = static_cast<double>(f);
    if (back == v.hi) return f;  // hi 恰为 binary32 值，|lo| 远小于半个 binary32 ulp
    float g = next_toward(f, v.hi > back);
    double mid = (back + static_cast<double>(g)) * 0.5;  // 精确
    if (v.hi != mid) return f;
    // hi 恰在中点：由 lo 的符号决定
    double gd = static_cast<double>(g);
    if (v.lo > 0.0) return (gd > back) ? g : f;
    return (gd < back) ? g : f;
}

// 正双双值（含次正规区间与 0 边界）的正确舍入
inline float dd_to_float_pos(DD v) {
    float f = static_cast<float>(v.hi);
    if (v.lo == 0.0) return f;
    double back = static_cast<double>(f);
    if (back == v.hi) return f;
    float g = (f == 0.0f) ? ffrom(1u) : next_toward(f, v.hi > back);
    double mid = (back + static_cast<double>(g)) * 0.5;
    if (v.hi != mid) return f;
    double gd = static_cast<double>(g);
    if (v.lo > 0.0) return (gd > back) ? g : f;
    return (gd < back) ? g : f;
}

// ---------------------------------------------------------------- 多项式（binary64）
// 泰勒系数 (-1)^n / k!，编译期由双精度除法生成
struct Coeffs {
    double s[10];  // s[n] = (-1)^n / (2n+1)!, n = 0..9
    double c[11];  // c[n] = (-1)^n / (2n)!,   n = 0..10
    double t[10];  // t[n] = (-1)^n / (2n+1),  n = 0..9
    double e[13];  // e[n] = 1 / n!,           n = 0..12
};
constexpr Coeffs make_coeffs() {
    Coeffs k{};
    double inv = 1.0;
    k.e[0] = 1.0;
    for (int n = 1; n <= 21; ++n) {
        inv = inv / static_cast<double>(n);
        if (n < 13) k.e[n] = inv;
        if (n % 2 == 1 && (n - 1) / 2 < 10) k.s[(n - 1) / 2] = (((n - 1) / 2) % 2 ? -inv : inv);
        if (n % 2 == 0 && n / 2 < 11) k.c[n / 2] = ((n / 2) % 2 ? -inv : inv);
    }
    k.s[0] = 1.0;
    k.c[0] = 1.0;
    for (int n = 0; n < 10; ++n) {
        double v = 1.0 / static_cast<double>(2 * n + 1);
        k.t[n] = (n % 2) ? -v : v;
    }
    return k;
}
inline constexpr Coeffs K = make_coeffs();

}  // namespace dd_detail
}  // namespace miyura
