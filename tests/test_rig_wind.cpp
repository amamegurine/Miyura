// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.8 风与湍流：SplitMix64、格点值、值噪声、湍流采样的逐位固定向量与性质。
#include <limits>
// 向量由 rig/tools/derive_vectors.py 独立推导（见 rig/TEST_VECTORS.md），不是从被测实现抄来的。
#include <cmath>
#include <vector>

#include "tfw.h"
#include "wind.h"

using namespace miyura_rig;

static uint32_t B(float f) { return tfw::fbits(f); }

TEST(splitmix_published_value) {
    // 公开的 SplitMix64 种子 0 的首个输出：mix(0 + GAMMA)
    CHECK(splitmix64_mix(kSplitmixGamma) == 0xE220A8397B1DCDAFull);
    CHECK(counter_hash(1, 2, 3) == 0x0ee3bb459e9e297bull);
}

TEST(lattice_vectors_and_range) {
    const uint32_t a0[6] = {0xbebc8780u, 0xbece05b4u, 0xbf77e540u, 0x3af7d400u, 0xbf251d44u, 0x3ed26484u};
    for (int i = 0; i < 6; ++i) CHECK(B(lattice_value(12345, 0, i - 2)) == a0[i]);
    const uint32_t a1[3] = {0xbe5961c0u, 0x3f05366cu, 0xbf100c66u};
    for (int i = 0; i < 3; ++i) CHECK(B(lattice_value(12345, 1, i)) == a1[i]);
    for (int64_t c = -500; c < 500; ++c) {
        float v = lattice_value(99, 2, c);
        CHECK(v >= -1.0f && v < 1.0f);
    }
}

TEST(noise_vectors) {
    const float xs[9] = {0.0f, 0.25f, 0.5f, 0.75f, 1.0f, 2.5f, -0.5f, 123.456f, 1000.001f};
    const uint32_t want[9] = {0xbf77e540u, 0xbf511612u, 0xbef76956u, 0xbe194d14u, 0x3af7d400u,
                              0xbdefac08u, 0xbf2f740du, 0xbd5ec27cu, 0xbf0c031fu};
    for (int i = 0; i < 9; ++i) CHECK(B(noise1d(12345, 0, xs[i])) == want[i]);
    // 整数位置恰为格点值
    CHECK(B(noise1d(12345, 0, 3.0f)) == B(lattice_value(12345, 0, 3)));
    // 相邻格点之间不越出两端点
    for (int i = 0; i < 200; ++i) {
        float x = 5.0f + static_cast<float>(i) * 0.01f;
        float n = noise1d(5, 1, x);
        float a = lattice_value(5, 1, 5), b = lattice_value(5, 1, 6);
        CHECK(n >= (a < b ? a : b) && n <= (a < b ? b : a));
    }
}

TEST(wind_sample_vectors) {
    WindParams p;
    p.seed = 42; p.frequency = 0.1f; p.amplitude = 2.0f; p.sync = 0.5f;
    const float base[3] = {1.0f, 0.0f, -1.0f};
    struct V { uint32_t chain, frame; uint32_t xyz[3]; };
    const V vs[] = {
        {0, 0, {0x3e7feed0u, 0xbf5c1fdau, 0xbf8c9386u}},
        {0, 1, {0x3e7d5618u, 0xbf65d63eu, 0xbf87d4fcu}},
        {1, 0, {0x402a66dcu, 0xbe7c5cc9u, 0x3ee54a4cu}},
        {2, 7, {0xbe9ab578u, 0xbf0e4b99u, 0x3ddf2a20u}},
        {5, 1000, {0x3f646c3cu, 0xbeb3a33au, 0xbfe10a8bu}},
        {255, 123456, {0x3f083e74u, 0xbd1314e0u, 0xbefee0c2u}},
    };
    for (const V& v : vs) {
        float out[3];
        wind_sample(p, v.chain, v.frame, base, out);
        for (int a = 0; a < 3; ++a) CHECK(B(out[a]) == v.xyz[a]);
    }
}

TEST(wind_sync_one_all_chains_in_phase) {
    WindParams p;
    p.seed = 7; p.frequency = 0.25f; p.amplitude = 1.0f; p.sync = 1.0f;
    const float base[3] = {0, 0, 0};
    const uint32_t want[3] = {0x3e893e90u, 0x3f0cc3b1u, 0x3f3527dbu};
    for (uint32_t chain : {0u, 9u, 200u}) {
        float out[3];
        wind_sample(p, chain, 5, base, out);
        for (int a = 0; a < 3; ++a) CHECK(B(out[a]) == want[a]);
    }
}

TEST(wind_sync_zero_decorrelates) {
    WindParams p;
    p.seed = 7; p.frequency = 0.25f; p.amplitude = 1.0f; p.sync = 0.0f;
    const float base[3] = {0, 0, 0};
    float a[3], b[3];
    wind_sample(p, 0, 5, base, a);
    wind_sample(p, 1, 5, base, b);
    CHECK(B(a[0]) != B(b[0]) || B(a[1]) != B(b[1]));
}

TEST(wind_fill_layout_matches_single_samples) {
    WindParams p;
    p.seed = 1234567890123ull; p.frequency = 0.07f; p.amplitude = 0.5f; p.sync = 0.3f;
    const uint32_t nf = 5, nc = 3, first = 10;
    std::vector<float> base(nf * 3), out(nf * nc * 3, -77.0f);
    for (uint32_t i = 0; i < nf * 3; ++i) base[i] = 0.25f * static_cast<float>(i);
    Error e;
    CHECK(wind_fill(p, base.data(), nc, first, nf, out.data(), e));
    for (uint32_t f = 0; f < nf; ++f)
        for (uint32_t c = 0; c < nc; ++c) {
            float ref[3];
            wind_sample(p, c, first + f, &base[f * 3], ref);
            for (int a = 0; a < 3; ++a) CHECK(B(out[(f * nc + c) * 3 + a]) == B(ref[a]));
        }
    // 分段调用与一次性调用逐位相同
    std::vector<float> o2(nf * nc * 3), o3(2 * nc * 3);
    CHECK(wind_fill(p, base.data(), nc, first, 2, o3.data(), e));
    CHECK(wind_fill(p, base.data() + 6, nc, first + 2, 3, o2.data(), e));
    for (size_t i = 0; i < o3.size(); ++i) CHECK(B(o3[i]) == B(out[i]));
    for (size_t i = 0; i < 3 * nc * 3; ++i) CHECK(B(o2[i]) == B(out[2 * nc * 3 + i]));
}

TEST(wind_fill_errors_write_nothing) {
    WindParams p;
    p.seed = 1; p.frequency = 0.1f; p.amplitude = 1.0f; p.sync = 1.0f;
    float base[3] = {0, 0, 0};
    float out[3] = {5, 5, 5};
    Error e;
    WindParams q = p; q.sync = 1.5f;
    CHECK(!wind_fill(q, base, 1, 0, 1, out, e)); CHECK(e.code == CODE_BAD_WIND_PARAM);
    q = p; q.amplitude = -1.0f; CHECK(!wind_fill(q, base, 1, 0, 1, out, e));
    q = p; q.frequency = std::nanf(""); CHECK(!wind_fill(q, base, 1, 0, 1, out, e));
    q = p; q.amplitude = std::numeric_limits<float>::infinity(); CHECK(!wind_fill(q, base, 1, 0, 1, out, e));
    CHECK(!wind_fill(p, base, 0, 0, 1, out, e));
    CHECK(!wind_fill(p, base, 1, 0, 0, out, e));
    CHECK(!wind_fill(p, base, 1, kMaxWindFrame, 2, out, e));         // 帧号超过 2^24
    q = p; q.frequency = 1.0e6f; CHECK(!wind_fill(q, base, 1, 100, 1, out, e));  // 位置超过 2^23
    float bad[3] = {0, std::nanf(""), 0};
    CHECK(!wind_fill(p, bad, 1, 0, 1, out, e));
    float huge[3] = {3.0e38f, 0, 0};
    q = p; q.amplitude = 3.0e38f; CHECK(!wind_fill(q, huge, 1, 0, 1, out, e));  // base + amp 溢出
    CHECK(B(out[0]) == B(5.0f) && B(out[1]) == B(5.0f) && B(out[2]) == B(5.0f));
    CHECK(wind_params_valid(p));
}

TEST(wind_amplitude_zero_returns_base_exactly) {
    WindParams p;
    p.seed = 3; p.frequency = 0.3f; p.amplitude = 0.0f; p.sync = 0.2f;
    const float base[3] = {0.5f, -2.0f, 3.25f};
    for (uint32_t f = 0; f < 20; ++f) {
        float out[3];
        wind_sample(p, 4, f, base, out);
        for (int a = 0; a < 3; ++a) CHECK(B(out[a]) == B(base[a]));
    }
}

TFW_MAIN()
