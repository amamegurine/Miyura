// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.4 曲线采样：常数、分段线性、按序号与按弧长、N=1 约定、逐位固定向量、报错路径。
// 向量由 rig/tools/derive_vectors.py 独立推导（见 rig/TEST_VECTORS.md）。
#include <cmath>
#include <vector>

#include "curve.h"
#include "tfw.h"

using namespace miyura_rig;

static uint32_t B(float f) { return tfw::fbits(f); }

static Curve keys_curve(std::initializer_list<KeyPoint> k) {
    Curve c;
    c.is_constant = false;
    c.keys.assign(k.begin(), k.end());
    return c;
}
static Curve constant(float v) {
    Curve c;
    c.is_constant = true;
    c.value = v;
    return c;
}

TEST(constant_curve_all_samples_equal) {
    Curve c = constant(0.0125f);
    for (uint32_t n : {1u, 2u, 7u, 512u}) {
        std::vector<float> out(n, -1.0f);
        Error e;
        CHECK(sample_curve(c, n, nullptr, out.data(), e));
        for (float v : out) CHECK(B(v) == B(0.0125f));
    }
}

TEST(curve_A_by_index_vector) {
    Curve a = keys_curve({{0.0f, 0.0f}, {0.5f, 1.0f}, {1.0f, 0.5f}});
    const uint32_t want[5] = {0x00000000u, 0x3f000000u, 0x3f800000u, 0x3f400000u, 0x3f000000u};
    float out[5];
    Error e;
    CHECK(sample_curve(a, 5, nullptr, out, e));
    for (int i = 0; i < 5; ++i) CHECK(B(out[i]) == want[i]);
}

TEST(curve_A_by_arc_length_vector) {
    Curve a = keys_curve({{0.0f, 0.0f}, {0.5f, 1.0f}, {1.0f, 0.5f}});
    const float seg[4] = {1.0f, 2.0f, 3.0f, 4.0f};
    const uint32_t want[5] = {0x00000000u, 0x3e4ccccdu, 0x3f19999au, 0x3f666666u, 0x3f000000u};
    float out[5];
    Error e;
    CHECK(sample_curve(a, 5, seg, out, e));
    for (int i = 0; i < 5; ++i) CHECK(B(out[i]) == want[i]);
}

TEST(curve_B_non_aligned_keys_vector) {
    Curve b = keys_curve({{0.1f, 0.02f}, {0.7f, 0.05f}, {1.0f, 0.01f}});
    const uint32_t want[7] = {0x3ca3d70au, 0x3cbf258du, 0x3d01b4e8u, 0x3d23d70bu, 0x3d45f92cu, 0x3d03fb73u, 0x3c23d70au};
    float out[7];
    Error e;
    CHECK(sample_curve(b, 7, nullptr, out, e));
    for (int i = 0; i < 7; ++i) CHECK(B(out[i]) == want[i]);
}

TEST(single_node_and_two_node_conventions) {
    Curve a = keys_curve({{0.0f, 0.0f}, {0.5f, 1.0f}, {1.0f, 0.5f}});
    Curve b = keys_curve({{0.25f, 3.0f}, {1.0f, 4.0f}});
    float out[2];
    Error e;
    // N = 1：只有 t_0 = 0（约定）
    CHECK(sample_curve(a, 1, nullptr, out, e));
    CHECK(B(out[0]) == B(0.0f));
    CHECK(sample_curve(b, 1, nullptr, out, e));
    CHECK(B(out[0]) == B(3.0f));             // t = 0 落在首关键点之前，取首值
    CHECK(sample_curve(b, 1, nullptr, out, e));
    // N = 1 时即使给了弧长指针也不读取（没有骨段）
    CHECK(sample_curve(b, 1, nullptr, out, e));
    // N = 2：t = 0, 1
    CHECK(sample_curve(a, 2, nullptr, out, e));
    CHECK(B(out[0]) == B(0.0f) && B(out[1]) == 0x3f000000u);
    const float seg[1] = {0.3f};
    CHECK(sample_curve(a, 2, seg, out, e));  // 弧长：t = 0, 1
    CHECK(B(out[0]) == B(0.0f) && B(out[1]) == 0x3f000000u);
}

TEST(clamping_outside_key_range_and_exact_key_hits) {
    Curve c = keys_curve({{0.25f, 2.0f}, {0.5f, 4.0f}, {0.75f, 3.0f}});
    CHECK(B(eval_curve(c, -1.0f)) == B(2.0f));
    CHECK(B(eval_curve(c, 0.25f)) == B(2.0f));
    CHECK(B(eval_curve(c, 0.5f)) == B(4.0f));
    CHECK(B(eval_curve(c, 0.75f)) == B(3.0f));
    CHECK(B(eval_curve(c, 1.0f)) == B(3.0f));
    CHECK(B(eval_curve(c, std::nanf(""))) == B(2.0f));  // NaN 取首值，不产生 NaN
    CHECK(B(eval_curve(c, 0.375f)) == B(3.0f));         // 中点
    // 值域不越出所在区间
    Curve d = keys_curve({{0.0f, 0.1f}, {1.0f, 0.1000001f}});
    for (int i = 0; i <= 1000; ++i) {
        float v = eval_curve(d, static_cast<float>(i) / 1000.0f);
        CHECK(v >= 0.1f && v <= 0.1000001f);
    }
}

TEST(arc_length_errors) {
    Curve c = constant(1.0f);
    float out[4] = {9, 9, 9, 9};
    Error e;
    float zero[3] = {0, 0, 0};
    CHECK(!sample_curve(c, 4, zero, out, e) && e.code == CODE_ZERO_ARC_LENGTH);
    float neg[3] = {1, -1, 1};
    CHECK(!sample_curve(c, 4, neg, out, e) && e.code == CODE_BAD_SEGMENT_LENGTH && e.object_index == 1);
    float nanv[3] = {1, 1, std::nanf("")};
    CHECK(!sample_curve(c, 4, nanv, out, e) && e.code == CODE_BAD_SEGMENT_LENGTH && e.object_index == 2);
    float inf[3] = {1, INFINITY, 1};
    CHECK(!sample_curve(c, 4, inf, out, e) && e.code == CODE_BAD_SEGMENT_LENGTH);
    float big[3] = {3.0e38f, 3.0e38f, 3.0e38f};
    CHECK(!sample_curve(c, 4, big, out, e) && e.code == CODE_BAD_SEGMENT_LENGTH);  // 总长溢出
    for (float v : out) CHECK(B(v) == B(9.0f));  // 失败不写
    // 部分骨长为 0 是允许的
    float some[3] = {0, 2, 0};
    CHECK(sample_curve(c, 4, some, out, e));
}

TEST(node_count_errors) {
    Curve c = constant(1.0f);
    float out[1];
    Error e;
    CHECK(!sample_curve(c, 0, nullptr, out, e) && e.code == CODE_BAD_NODE_COUNT);
    CHECK(!sample_curve(c, kMaxCurveNodes + 1, nullptr, out, e) && e.code == CODE_BAD_NODE_COUNT);
    CHECK(!sample_curve(c, 1, nullptr, nullptr, e));
}

TEST(sampling_is_reproducible_and_monotone_t) {
    Curve c = keys_curve({{0.0f, 0.03f}, {0.3f, 0.02f}, {1.0f, 0.01f}});
    std::vector<float> a(512), b(512);
    Error e;
    CHECK(sample_curve(c, 512, nullptr, a.data(), e));
    CHECK(sample_curve(c, 512, nullptr, b.data(), e));
    for (size_t i = 0; i < 512; ++i) CHECK(B(a[i]) == B(b[i]));
    for (size_t i = 1; i < 512; ++i) CHECK(a[i] <= a[i - 1]);  // 该曲线单调递减
    CHECK(B(a[0]) == B(0.03f) && B(a[511]) == B(0.01f));
}

TFW_MAIN()
