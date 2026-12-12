// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 正确舍入的 sqrt_f32 / sin_f32 / cos_f32 / atan2_f32。
// 做法（实现者自己的设计，依据公开的数学与 IEEE 754 语义）：
//   1. 快速路径：在 binary64 中求近似值 y 及其误差上界 e；若 [y-e, y+e] 两端
//      舍入到 binary32 的结果相同，则该结果就是正确舍入值（舍入单调）。
//   2. 否则走慢速路径：双双精度（约 2^-100 相对误差）求值，再以精确的中点判定舍入。
//   3. 三角函数的辐角约简用 2/pi 的 448 个二进制位做整数乘法（误差 < 2^-160）。
// 2/pi 的位与 pi 的双双分解由 tools/gen_math_constants.py 从数学定义生成。
// 本文件不得启用浮点收缩；构建脚本对整个库关闭收缩。
#include "myr_sfmath.h"

#include <cstdint>
#include <cstring>

#if defined(_M_X64) || defined(__x86_64__) || defined(_M_IX86) || defined(__i386__)
#  include <emmintrin.h>
#  define MIYURA_X86 1
#endif

namespace miyura {
namespace {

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

// pi、pi/2 的双双分解（gen_math_constants.py）
const DD DD_PI   = {dfrom(0x400921fb54442d18ULL), dfrom(0x3ca1a62633145c07ULL)};
const DD DD_PIO2 = {dfrom(0x3ff921fb54442d18ULL), dfrom(0x3c91a62633145c07ULL)};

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
float dd_to_float(DD v) {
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

// ---------------------------------------------------------------- 辐角约简
// 2/pi 的第 1..448 个二进制小数位，高位在前
const uint64_t TWO_OVER_PI[7] = {
    0xa2f9836e4e441529ULL, 0xfc2757d1f534ddc0ULL, 0xdb6295993c439041ULL, 0xfe5163abdebbc561ULL,
    0xb7246e3a424dd2e0ULL, 0x06492eea09d1921cULL, 0xfe1deb1cb129a73eULL,
};

// 从第 p 位（1 起）开始的 64 位
inline uint64_t two_over_pi_bits64(int p) {
    int idx = (p - 1) / 64;
    int off = (p - 1) % 64;
    uint64_t v = TWO_OVER_PI[idx] << off;
    if (off != 0 && idx + 1 < 7) v |= TWO_OVER_PI[idx + 1] >> (64 - off);
    return v;
}

inline void mul_u64(uint64_t a, uint64_t b, uint64_t* hi, uint64_t* lo) {
    uint64_t a0 = a & 0xffffffffULL, a1 = a >> 32;
    uint64_t b0 = b & 0xffffffffULL, b1 = b >> 32;
    uint64_t p00 = a0 * b0, p01 = a0 * b1, p10 = a1 * b0, p11 = a1 * b1;
    uint64_t mid = (p00 >> 32) + (p01 & 0xffffffffULL) + (p10 & 0xffffffffULL);
    *lo = (mid << 32) | (p00 & 0xffffffffULL);
    *hi = p11 + (p01 >> 32) + (p10 >> 32) + (mid >> 32);
}

// 256 位整数 P（P[0] 最低）中第 [low, low + 32) 位；越界位为 0
inline uint32_t bits32_at(const uint64_t P[4], int low) {
    uint64_t r = 0;
    for (int j = 0; j < 32; ++j) {
        int b = low + j;
        if (b < 0 || b >= 256) continue;
        r |= ((P[b / 64] >> (b % 64)) & 1ULL) << j;
    }
    return static_cast<uint32_t>(r);
}

// 对有限 ax >= 0.5（binary32，非负）求 ax * 2/pi = 4j + q + r，r ∈ [-1/2, 1/2]；
// 返回 q 并给出 a = r * pi/2（双双精度）。
int reduce(float ax, DD* a_out) {
    uint32_t u = fbits(ax);
    int bexp = static_cast<int>((u >> 23) & 0xff);
    uint64_t m = (u & 0x7fffffu) | 0x800000u;  // ax >= 0.5 必为正规数
    int E = bexp - 127 - 23;                    // ax = m * 2^E
    int s = (E - 1 > 1) ? (E - 1) : 1;          // 第 s 位之前的位只贡献 4 的倍数
    uint64_t W[3] = {two_over_pi_bits64(s + 128), two_over_pi_bits64(s + 64), two_over_pi_bits64(s)};
    // P = m * W（W[2] 为最高 64 位），共 216 位
    uint64_t P[4] = {0, 0, 0, 0};
    uint64_t carry = 0;
    for (int i = 0; i < 3; ++i) {
        uint64_t hi, lo;
        mul_u64(m, W[i], &hi, &lo);
        uint64_t sum = lo + carry;
        uint64_t c1 = (sum < lo) ? 1u : 0u;
        P[i] = sum;
        carry = hi + c1;
    }
    P[3] = carry;
    // ax * 2/pi = P * 2^(E - s - 191)；整数部分在第 shift 位以上
    int shift = 191 - E + s;
    int q = static_cast<int>((P[shift / 64] >> (shift % 64)) & 1ULL)
          | (static_cast<int>((P[(shift + 1) / 64] >> ((shift + 1) % 64)) & 1ULL) << 1);
    bool upper_half = ((P[(shift - 1) / 64] >> ((shift - 1) % 64)) & 1ULL) != 0;
    // 小数部分 f = Σ chunk_j * 2^-(32(j+1))，从小到大累加
    DD f = {0.0, 0.0};
    for (int j = 5; j >= 0; --j) {
        uint32_t c = bits32_at(P, shift - 32 * (j + 1));
        double scale = dfrom(static_cast<uint64_t>(1023 - 32 * (j + 1)) << 52);
        f = dd_add(f, DD{static_cast<double>(c) * scale, 0.0});
    }
    if (upper_half) {
        f = dd_add(f, DD{-1.0, 0.0});
        q = (q + 1) & 3;
    }
    *a_out = dd_mul(f, DD_PIO2);
    return q;
}

// ---------------------------------------------------------------- 多项式（binary64）
// 泰勒系数 (-1)^n / k!，编译期由双精度除法生成
struct Coeffs {
    double s[10];  // s[n] = (-1)^n / (2n+1)!, n = 0..9
    double c[11];  // c[n] = (-1)^n / (2n)!,   n = 0..10
    double t[10];  // t[n] = (-1)^n / (2n+1),  n = 0..9
};
constexpr Coeffs make_coeffs() {
    Coeffs k{};
    double inv = 1.0;
    for (int n = 1; n <= 21; ++n) {
        inv = inv / static_cast<double>(n);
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
constexpr Coeffs K = make_coeffs();

// |a| <= pi/4
inline double sin_poly(double a) {
    double z = a * a;
    double p = K.s[9];
    for (int n = 8; n >= 1; --n) p = p * z + K.s[n];
    return a + (a * z) * p;
}
inline double cos_poly(double a) {
    double z = a * a;
    double p = K.c[10];
    for (int n = 9; n >= 1; --n) p = p * z + K.c[n];
    return 1.0 + z * p;
}
// t ∈ (0, 1]
inline double atan_poly(double t) {
    double u = t;
    for (int i = 0; i < 3; ++i) u = u / (1.0 + sqrt_d(1.0 + u * u));  // atan(t) = 8 atan(u)
    double z = u * u;
    double p = K.t[9];
    for (int n = 8; n >= 1; --n) p = p * z + K.t[n];
    return 8.0 * (u + (u * z) * p);
}

// ---------------------------------------------------------------- 多项式（双双精度）
inline DD sin_dd(DD a) {
    DD z = dd_mul(a, a);
    DD inv[32];
    inv[0] = {1.0, 0.0};
    for (int k2 = 1; k2 < 32; ++k2) inv[k2] = dd_div(inv[k2 - 1], DD{static_cast<double>(k2), 0.0});
    DD p = inv[29];  // n = 14
    for (int n = 13; n >= 1; --n) {
        DD c = inv[2 * n + 1];
        if (n % 2) c = dd_neg(c);
        p = dd_add(dd_mul(p, z), c);
    }
    return dd_add(a, dd_mul(dd_mul(a, z), p));
}
inline DD cos_dd(DD a) {
    DD z = dd_mul(a, a);
    DD inv[32];
    inv[0] = {1.0, 0.0};
    for (int k2 = 1; k2 < 32; ++k2) inv[k2] = dd_div(inv[k2 - 1], DD{static_cast<double>(k2), 0.0});
    DD p = dd_neg(inv[30]);  // n = 15，(-1)^15 / 30!
    for (int n = 14; n >= 1; --n) {
        DD c = inv[2 * n];
        if (n % 2) c = dd_neg(c);
        p = dd_add(dd_mul(p, z), c);
    }
    return dd_add(DD{1.0, 0.0}, dd_mul(z, p));
}
inline DD atan_dd(DD t) {
    DD u = t;
    for (int i = 0; i < 4; ++i) {
        DD w = dd_add(DD{1.0, 0.0}, dd_sqrt(dd_add(DD{1.0, 0.0}, dd_mul(u, u))));
        u = dd_div(u, w);  // atan(t) = 16 atan(u)
    }
    DD z = dd_mul(u, u);
    auto coef = [](int n) {
        DD c = dd_div(DD{1.0, 0.0}, DD{static_cast<double>(2 * n + 1), 0.0});
        return (n % 2) ? dd_neg(c) : c;
    };
    DD p = coef(14);
    for (int n = 13; n >= 1; --n) p = dd_add(dd_mul(p, z), coef(n));
    DD r = dd_add(u, dd_mul(dd_mul(u, z), p));
    return dd_mul_d(r, 16.0);
}

// ---------------------------------------------------------------- sin / cos 公共部分
struct TrigPrep {
    int q;     // 象限
    DD a;      // 约简后辐角，|a| <= pi/4
};
inline TrigPrep trig_prep(float ax) {
    TrigPrep p;
    if (fbits(ax) < 0x3f000000u) {  // |x| < 0.5：不约简
        p.q = 0;
        p.a = {static_cast<double>(ax), 0.0};
    } else {
        p.q = reduce(ax, &p.a);
    }
    return p;
}

// which = 0：sin(|x|)，1：cos(|x|)。结果按象限取函数与符号。
inline void trig_select(int which, int q, bool* use_cos, bool* neg) {
    if (which == 0) {  // sin: q0 sin, q1 cos, q2 -sin, q3 -cos
        *use_cos = (q & 1) != 0;
        *neg = (q & 2) != 0;
    } else {           // cos: q0 cos, q1 -sin, q2 -cos, q3 sin
        *use_cos = (q & 1) == 0;
        *neg = (q == 1) || (q == 2);
    }
}

bool trig_fast(int which, float x, float* out) {
    uint32_t ux = fbits(x);
    float ax = ffrom(ux & 0x7fffffffu);
    TrigPrep p = trig_prep(ax);
    bool use_cos, neg;
    trig_select(which, p.q, &use_cos, &neg);
    double y = use_cos ? cos_poly(p.a.hi) : sin_poly(p.a.hi);
    if (neg) y = -y;
    if (which == 0 && (ux >> 31)) y = -y;
    double e = dabs(y) * 0x1p-44;
    return round_safe(y, e, out);
}

float trig_slow(int which, float x) {
    uint32_t ux = fbits(x);
    float ax = ffrom(ux & 0x7fffffffu);
    TrigPrep p = trig_prep(ax);
    bool use_cos, neg;
    trig_select(which, p.q, &use_cos, &neg);
    DD y = use_cos ? cos_dd(p.a) : sin_dd(p.a);
    if (neg) y = dd_neg(y);
    if (which == 0 && (ux >> 31)) y = dd_neg(y);
    return dd_to_float(y);
}

// ---------------------------------------------------------------- atan2 公共部分
bool atan2_fast(float yf, float xf, float* out) {
    double y = static_cast<double>(yf), x = static_cast<double>(xf);
    double ay = dabs(y), ax = dabs(x);
    double th;
    if (ay <= ax) th = atan_poly(ay / ax);
    else th = dfrom(0x3ff921fb54442d18ULL) - atan_poly(ax / ay);
    if (x < 0.0) th = dfrom(0x400921fb54442d18ULL) - th;
    if (y < 0.0) th = -th;
    double e = dabs(th) * 0x1p-44;
    return round_safe(th, e, out);
}

float atan2_slow_impl(float yf, float xf) {
    double y = static_cast<double>(yf), x = static_cast<double>(xf);
    double ay = dabs(y), ax = dabs(x);
    DD th;
    if (ay <= ax) {
        th = atan_dd(dd_div(DD{ay, 0.0}, DD{ax, 0.0}));
    } else {
        th = dd_sub(DD_PIO2, atan_dd(dd_div(DD{ax, 0.0}, DD{ay, 0.0})));
    }
    if (x < 0.0) th = dd_sub(DD_PI, th);
    if (y < 0.0) th = dd_neg(th);
    return dd_to_float(th);
}

// 特殊值。返回 true 表示已处理。
bool atan2_special(float y, float x, float* out) {
    uint32_t uy = fbits(y), ux = fbits(x);
    uint32_t ay = uy & 0x7fffffffu, ax = ux & 0x7fffffffu;
    bool ny = (uy >> 31) != 0;
    auto sgn = [&](float v) { return ny ? ffrom(fbits(v) | 0x80000000u) : v; };
    if (ay > 0x7f800000u || ax > 0x7f800000u) { *out = x + y; return true; }  // NaN
    if (ay == 0) {
        bool x_pos = (ax != 0 && !(ux >> 31)) || (ax == 0 && !(ux >> 31));
        *out = x_pos ? y : sgn(ffrom(0x40490fdbu));
        return true;
    }
    if (ax == 0) { *out = sgn(ffrom(0x3fc90fdbu)); return true; }
    if (ay == 0x7f800000u) {
        if (ax < 0x7f800000u) *out = sgn(ffrom(0x3fc90fdbu));
        else if (!(ux >> 31)) *out = sgn(ffrom(0x3f490fdbu));
        else *out = sgn(ffrom(0x4016cbe4u));
        return true;
    }
    if (ax == 0x7f800000u) {
        *out = (ux >> 31) ? sgn(ffrom(0x40490fdbu)) : sgn(0.0f);
        return true;
    }
    return false;
}

}  // namespace

// ================================================================ 公开函数
float sqrt_f32(float x) {
#if defined(MIYURA_X86)
    return _mm_cvtss_f32(_mm_sqrt_ss(_mm_set_ss(x)));  // SSE sqrtss 为 IEEE 754 正确舍入
#elif defined(__aarch64__)
    float r;
    __asm__("fsqrt %s0, %s1" : "=w"(r) : "w"(x));
    return r;
#endif
}

float sin_f32(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u) return x - x;  // ±Inf -> NaN，NaN -> NaN
    if (a == 0) return x;                // ±0
    float r;
    if (trig_fast(0, x, &r)) return r;
    return trig_slow(0, x);
}

float cos_f32(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u) return x - x;
    if (a == 0) return 1.0f;
    float r;
    if (trig_fast(1, x, &r)) return r;
    return trig_slow(1, x);
}

float atan2_f32(float y, float x) {
    float r;
    if (atan2_special(y, x, &r)) return r;
    if (atan2_fast(y, x, &r)) return r;
    return atan2_slow_impl(y, x);
}

namespace sfm_detail {
float sin_slow(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u) return x - x;
    if (a == 0) return x;
    return trig_slow(0, x);
}
float cos_slow(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u) return x - x;
    if (a == 0) return 1.0f;
    return trig_slow(1, x);
}
float atan2_slow(float y, float x) {
    float r;
    if (atan2_special(y, x, &r)) return r;
    return atan2_slow_impl(y, x);
}
bool sin_fast_ok(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u || a == 0) return true;
    float r;
    return trig_fast(0, x, &r);
}
bool cos_fast_ok(float x) {
    uint32_t a = fbits(x) & 0x7fffffffu;
    if (a >= 0x7f800000u || a == 0) return true;
    float r;
    return trig_fast(1, x, &r);
}
bool atan2_fast_ok(float y, float x) {
    float r;
    if (atan2_special(y, x, &r)) return true;
    return atan2_fast(y, x, &r);
}
}  // namespace sfm_detail

}  // namespace miyura
