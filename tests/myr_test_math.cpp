// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （融合乘加检测）、（常量位模式）、（正确舍入黄金向量）、
// （预热步长递减序列）、atan2 特殊值表。
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>

#include "../src/math/myr_constants.h"
#include "../src/math/myr_sfmath.h"
#include "tfw.h"

using namespace miyura;

// a = b = 1 + 2^-12，c = -(1 + 2^-11)；先舍入的乘积加 c 必为 0，FMA 收缩会得 2^-24。
// volatile 防止常量折叠，令运算走与库相同的编译选项。
TEST(c5_1_no_fma_contraction) {
    volatile float a = 1.0f + 0x1p-12f;
    volatile float b = 1.0f + 0x1p-12f;
    volatile float c = -(1.0f + 0x1p-11f);
    float r = a * b + c;
    CHECK_BITS(r, 0.0f);
}

TEST(c6_1_constant_bit_patterns) {
    CHECK_EQ(k::bits_of(k::ZERO), 0x00000000u);
    CHECK_EQ(k::bits_of(k::ONE), 0x3f800000u);
    CHECK_EQ(k::bits_of(k::NEG_ONE), 0xbf800000u);
    CHECK_EQ(k::bits_of(k::HALF), 0x3f000000u);
    CHECK_EQ(k::bits_of(k::QUARTER), 0x3e800000u);
    CHECK_EQ(k::bits_of(k::TWO), 0x40000000u);
    CHECK_EQ(k::bits_of(k::PI), 0x40490fdbu);
    CHECK_EQ(k::bits_of(k::PI_2), 0x3fc90fdbu);
    CHECK_EQ(k::bits_of(k::DEG2RAD), 0x3c8efa35u);
    CHECK_EQ(k::bits_of(k::RAD2DEG), 0x42652ee1u);
    CHECK_EQ(k::bits_of(k::EPS_GEOM), 0x358637bdu);
    CHECK_EQ(k::bits_of(k::EPS_ORTHO), 0x38d1b717u);
    CHECK_EQ(k::bits_of(k::EPS_NORM), 0x38d1b717u);
    CHECK_EQ(k::bits_of(k::L_SHORT), 0x3c23d70au);
    CHECK_EQ(k::bits_of(k::TAU_MIN), 0x0da24260u);
    CHECK_EQ(k::bits_of(k::V_MAX0), 0x3e4ccccdu);
    CHECK_EQ(k::bits_of(k::Y_SENTINEL), 0x447a4000u);
    CHECK_EQ(k::bits_of(k::G0), 0x411ccccdu);
    CHECK_EQ(k::bits_of(k::WARM_DT0), 0x40800000u);
    // 位模式与十进制字面量的就近舍入一致
    CHECK_BITS(k::EPS_GEOM, 1e-6f);
    CHECK_BITS(k::EPS_ORTHO, 1e-4f);
    CHECK_BITS(k::L_SHORT, 0.01f);
    CHECK_BITS(k::TAU_MIN, 1e-30f);
    CHECK_BITS(k::V_MAX0, 0.2f);
    CHECK_BITS(k::Y_SENTINEL, 1001.0f);
    CHECK_BITS(k::G0, 9.8f);
    CHECK_BITS(k::PI, 3.14159274f);
}

// 4, 2, 1, 1, 1
TEST(c6_5_warmup_step_sequence) {
    float dt = k::WARM_DT0;
    const float want[5] = {4.0f, 2.0f, 1.0f, 1.0f, 1.0f};
    for (int i = 0; i < 5; ++i) {
        CHECK_BITS(dt, want[i]);
        float n = dt * k::WARM_DECAY;
        dt = (n < k::WARM_MIN) ? k::WARM_MIN : n;  // max(1.0f, dt·0.5f)
    }
}

static int run_golden(const char* fn_filter, int* count) {
    std::ifstream in(MIYURA_TEST_DATA_DIR "/math_golden.txt");
    if (!in) {
        tfw::report_fail(__FILE__, __LINE__, "cannot open math_golden.txt");
        return 1;
    }
    std::string line;
    int bad = 0;
    while (std::getline(in, line)) {
        std::istringstream ss(line);
        std::string fn;
        ss >> fn;
        if (fn != fn_filter) continue;
        uint32_t a = 0, b = 0, want = 0, got = 0;
        if (fn == "atan2") {
            ss >> std::hex >> a >> b >> want;
            got = tfw::fbits(atan2_f32(tfw::ffrom(a), tfw::ffrom(b)));
        } else {
            ss >> std::hex >> a >> want;
            float x = tfw::ffrom(a);
            if (fn == "sqrt") got = tfw::fbits(sqrt_f32(x));
            else if (fn == "sin") got = tfw::fbits(sin_f32(x));
            else got = tfw::fbits(cos_f32(x));
        }
        ++*count;
        ++tfw::checks();
        if (got != want) {
            if (bad < 10)
                std::printf("  %s(%08x %08x) = %08x, want %08x\n", fn.c_str(), a, b, got, want);
            ++bad;
        }
    }
    if (bad) tfw::report_fail(__FILE__, __LINE__, std::string(fn_filter) + " golden mismatches: " + std::to_string(bad));
    return bad;
}

TEST(c6_2_sqrt_golden) { int n = 0; run_golden("sqrt", &n); CHECK(n >= 10000); }
TEST(c6_4_sin_golden) { int n = 0; run_golden("sin", &n); CHECK(n >= 10000); }
TEST(c6_4_cos_golden) { int n = 0; run_golden("cos", &n); CHECK(n >= 10000); }
TEST(c6_3_atan2_golden) { int n = 0; run_golden("atan2", &n); CHECK(n >= 10000); }

TEST(c6_4_sin_cos_bounds_and_zero) {
    CHECK_BITS(sin_f32(0.0f), 0.0f);
    CHECK_BITS(sin_f32(-0.0f), -0.0f);
    CHECK_BITS(cos_f32(0.0f), 1.0f);
    CHECK_BITS(cos_f32(-0.0f), 1.0f);
    CHECK(sin_f32(tfw::ffrom(0x7f800000u)) != sin_f32(tfw::ffrom(0x7f800000u)));  // NaN
    for (uint32_t b = 0; b < 0x7f800000u; b += 0x00123457u) {
        float x = tfw::ffrom(b);
        float s = sin_f32(x), c = cos_f32(x);
        CHECK(s <= 1.0f && s >= -1.0f);
        CHECK(c <= 1.0f && c >= -1.0f);
    }
}

// ±0 保号，+Inf -> +Inf，负数与 NaN -> NaN
TEST(c6_2_sqrt_specials) {
    CHECK_BITS(sqrt_f32(0.0f), 0.0f);
    CHECK_BITS(sqrt_f32(-0.0f), -0.0f);
    CHECK_BITS(sqrt_f32(tfw::ffrom(0x7f800000u)), tfw::ffrom(0x7f800000u));
    float n = sqrt_f32(-1.0f);
    CHECK(n != n);
}

// 特殊值表（IEEE 754-2019 9.2.1）
TEST(c6_3_atan2_specials) {
    const float P0 = 0.0f, N0 = -0.0f;
    const float INF = tfw::ffrom(0x7f800000u), NINF = tfw::ffrom(0xff800000u);
    const float pi = tfw::ffrom(0x40490fdbu), pio2 = tfw::ffrom(0x3fc90fdbu);
    const float pio4 = tfw::ffrom(0x3f490fdbu), p3o4 = tfw::ffrom(0x4016cbe4u);
    CHECK_BITS(atan2_f32(P0, P0), P0);
    CHECK_BITS(atan2_f32(N0, P0), N0);
    CHECK_BITS(atan2_f32(P0, N0), pi);
    CHECK_BITS(atan2_f32(N0, N0), -pi);
    CHECK_BITS(atan2_f32(P0, 3.0f), P0);
    CHECK_BITS(atan2_f32(N0, 3.0f), N0);
    CHECK_BITS(atan2_f32(P0, -3.0f), pi);
    CHECK_BITS(atan2_f32(N0, -3.0f), -pi);
    CHECK_BITS(atan2_f32(P0, INF), P0);
    CHECK_BITS(atan2_f32(P0, NINF), pi);
    CHECK_BITS(atan2_f32(2.0f, P0), pio2);
    CHECK_BITS(atan2_f32(2.0f, N0), pio2);
    CHECK_BITS(atan2_f32(-2.0f, P0), -pio2);
    CHECK_BITS(atan2_f32(INF, N0), pio2);
    CHECK_BITS(atan2_f32(INF, 5.0f), pio2);
    CHECK_BITS(atan2_f32(NINF, -5.0f), -pio2);
    CHECK_BITS(atan2_f32(INF, INF), pio4);
    CHECK_BITS(atan2_f32(NINF, INF), -pio4);
    CHECK_BITS(atan2_f32(INF, NINF), p3o4);
    CHECK_BITS(atan2_f32(NINF, NINF), -p3o4);
    CHECK_BITS(atan2_f32(5.0f, INF), P0);
    CHECK_BITS(atan2_f32(-5.0f, INF), N0);
    CHECK_BITS(atan2_f32(5.0f, NINF), pi);
    CHECK_BITS(atan2_f32(-5.0f, NINF), -pi);
    float nan = tfw::ffrom(0x7fc00000u);
    float r1 = atan2_f32(nan, 1.0f), r2 = atan2_f32(1.0f, nan);
    CHECK(r1 != r1);
    CHECK(r2 != r2);
}

TFW_MAIN()
