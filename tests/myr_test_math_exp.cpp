// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>

#include "math/myr_sfmath.h"
#include "tfw.h"

using namespace miyura;

TEST(exp_f32_special_and_boundaries) {
    const float qnan = tfw::ffrom(0x7fc00000u);
    const float pinf = tfw::ffrom(0x7f800000u);
    const float ninf = tfw::ffrom(0xff800000u);

    CHECK(std::isnan(exp_f32(qnan)));
    CHECK_BITS(exp_f32(pinf), pinf);
    CHECK_BITS(exp_f32(ninf), 0.0f);
    CHECK_BITS(exp_f32(0.0f), 1.0f);
    CHECK_BITS(exp_f32(-0.0f), 1.0f);

    // Exact overflow boundary: 0x42b17217 -> finite, 0x42b17218 -> +Inf
    const float max_fin_in = tfw::ffrom(0x42b17217u);
    const float min_ovf_in = tfw::ffrom(0x42b17218u);
    CHECK(std::isfinite(exp_f32(max_fin_in)));
    CHECK_BITS(exp_f32(min_ovf_in), pinf);
    CHECK_BITS(exp_f32(100.0f), pinf);

    // Exact subnormal & underflow boundary: 0xc2cff1b4 -> 2^-149 (0x00000001), 0xc2cff1b5 -> +0.0f
    const float min_sub_in = tfw::ffrom(0xc2cff1b4u);
    const float max_zero_in = tfw::ffrom(0xc2cff1b5u);
    CHECK_EQ(tfw::fbits(exp_f32(min_sub_in)), 0x00000001u);
    CHECK_BITS(exp_f32(max_zero_in), 0.0f);
    CHECK_BITS(exp_f32(-200.0f), 0.0f);

    // Mid-subnormal point (-100.0f)
    const float sub_val = exp_f32(-100.0f);
    const float sub_ref = static_cast<float>(std::exp(-100.0));
    CHECK_BITS(sub_val, sub_ref);
    CHECK_BITS(sub_val, sfm_detail::exp_slow(-100.0f));
}

TEST(exp_f32_damping_domain_and_fast_slow_agreement) {
    // Sweep typical physics damping range [-20, 0] and general [-104, +88.7]
    const uint32_t test_inputs[] = {
        0x3f800000u,  // 1.0
        0xbf800000u,  // -1.0
        0x3e800000u,  // 0.25
        0xbe800000u,  // -0.25
        0x33800000u,  // 2^-24
        0xb3800000u,  // -2^-24
        0xc2aeac50u,  // -87.33655 (normal/subnormal border)
        0xc2ce8ed0u,  // -103.27893
        0x402df854u,  // e
        0xbf317218u,  // -ln(2)
        0x3f317218u,  // +ln(2)
    };
    for (uint32_t u : test_inputs) {
        const float x = tfw::ffrom(u);
        const float fast = exp_f32(x);
        const float slow = sfm_detail::exp_slow(x);
        CHECK_BITS(fast, slow);
        const float ref = static_cast<float>(std::exp(static_cast<double>(x)));
        CHECK_BITS(fast, ref);
    }

    // Check 60 fps retention exact roundtrip for typical retention_k values
    for (uint32_t k = 128u; k <= 255u; ++k) {
        const double rho60 = static_cast<double>(k) / 256.0;
        const float lambda = static_cast<float>(-60.0 * std::log(rho60));
        const float got = exp_f32(-(lambda * (1.0f / 60.0f)));
        CHECK(std::fabs(static_cast<double>(got) - rho60) < 1.0e-6);
    }

    // Sweep 200,000 samples across [-104, +88.7]
    uint64_t s = 0x123456789abcdef0ULL;
    for (uint32_t i = 0; i < 200000u; ++i) {
        s ^= s << 13; s ^= s >> 7; s ^= s << 17;
        const float t = static_cast<float>(static_cast<double>(s & 0xffffffULL) / static_cast<double>(0x1000000ULL));
        const float x = -104.0f + t * 192.7f;
        const float fast = exp_f32(x);
        const float slow = sfm_detail::exp_slow(x);
        CHECK_BITS(fast, slow);
    }
}

TFW_MAIN()
