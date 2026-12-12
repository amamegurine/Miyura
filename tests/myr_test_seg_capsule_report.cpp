// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 验收 5（报告型，不设通过线）：段对胶囊求值与double 参考实现的对照。
// 参考实现只依据几何定义：线段与胶囊轴线段的最短距离按 double 计算（标准的线段—线段最近点求解），
// 距离小于 R 即为“内点”情形（骨段有一部分在胶囊内）；最短推出量 = R - 距离。
// 被测入口为 core 的 seg_capsule_eval（档案 1），SEG_CAPSULE_DIMLESS 关 / 开各报一次。
// 抽样口径：固定种子；骨段长、胶囊轴长在 [0.002, 0.02] m 均匀，
// 胶囊半径 + 节点半径 R 在 [0.001, 0.004] m 均匀，方向在单位球面均匀；骨段中点放在胶囊轴中点 R 范围的立方体内。
// 另有一组只取夹角小于 0.05 rad 的近平行样本，单独报告。

#include <cmath>
#include <cstdint>
#include <cstdio>

#include "core/myr_stages.h"
#include "math/myr_vecmath.h"
#include "tfw.h"

using miyura::V3;

namespace {

struct D3 {
    double x, y, z;
};
D3 dsub(D3 a, D3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
D3 dadd(D3 a, D3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
D3 dmul(D3 a, double s) { return {a.x * s, a.y * s, a.z * s}; }
double ddot(D3 a, D3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
double dclamp(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
D3 tod(V3 v) { return {v.x, v.y, v.z}; }

// 线段 P0P1 与 Q0Q1 的最短距离（double；按 s、t 的可行域分情形取最近点）
double seg_seg_dist(D3 p0, D3 p1, D3 q0, D3 q1) {
    const D3 d1 = dsub(p1, p0), d2 = dsub(q1, q0), r = dsub(p0, q0);
    const double a = ddot(d1, d1), e = ddot(d2, d2), f = ddot(d2, r);
    double s = 0.0, t = 0.0;
    if (a <= 1e-300 && e <= 1e-300) {
        s = t = 0.0;
    } else if (a <= 1e-300) {
        t = dclamp(f / e, 0.0, 1.0);
    } else {
        const double c = ddot(d1, r);
        if (e <= 1e-300) {
            s = dclamp(-c / a, 0.0, 1.0);
        } else {
            const double b = ddot(d1, d2), den = a * e - b * b;
            s = den > 0.0 ? dclamp((b * f - c * e) / den, 0.0, 1.0) : 0.0;
            t = (b * s + f) / e;
            if (t < 0.0) {
                t = 0.0;
                s = dclamp(-c / a, 0.0, 1.0);
            } else if (t > 1.0) {
                t = 1.0;
                s = dclamp((b - c) / a, 0.0, 1.0);
            }
        }
    }
    const D3 cp = dadd(p0, dmul(d1, s)), cq = dadd(q0, dmul(d2, t));
    const D3 w = dsub(cp, cq);
    return std::sqrt(ddot(w, w));
}

// 固定种子的 64 位线性同余发生器（结果只用于抽样，与平台无关）
struct Rng {
    uint64_t s;
    double u() {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        return static_cast<double>(s >> 11) * (1.0 / 9007199254740992.0);
    }
    double uni(double lo, double hi) { return lo + (hi - lo) * u(); }
    D3 dir() {
        const double z = uni(-1.0, 1.0), ph = uni(0.0, 6.283185307179586);
        const double rr = std::sqrt(1.0 - z * z);
        return {rr * std::cos(ph), rr * std::sin(ph), z};
    }
};

V3 tof(D3 v) { return V3{static_cast<float>(v.x), static_cast<float>(v.y), static_cast<float>(v.z)}; }

struct Tally {
    uint64_t interior = 0, miss = 0, hit = 0, outside_hit = 0;
    double ratio_sum = 0.0, ratio_min = 1e300, ratio_max = 0.0;
    uint64_t ratio_lt_099 = 0;  // 推出量不足最短推出的 99%
};

void run(bool near_parallel, uint64_t seed, uint32_t n, Tally* off, Tally* on) {
    Rng g{seed};
    for (uint32_t k = 0; k < n; ++k) {
        const double La = g.uni(0.002, 0.02), Lb = g.uni(0.002, 0.02), R = g.uni(0.001, 0.004);
        const D3 ua = g.dir();
        D3 ub = g.dir();
        if (near_parallel) {  // 夹角 < 0.05 rad：在 ua 上加小扰动后单位化
            const D3 pert = g.dir();
            const double ang = g.uni(0.0, 0.05);
            D3 v = dadd(ua, dmul(pert, std::tan(ang)));
            const double l = std::sqrt(ddot(v, v));
            ub = dmul(v, 1.0 / l);
        }
        const D3 ca{0.0, 0.0, 0.0};
        const D3 cb{g.uni(-R, R), g.uni(-R, R), g.uni(-R, R)};
        const V3 A = tof(dsub(ca, dmul(ua, 0.5 * La))), B = tof(dadd(ca, dmul(ua, 0.5 * La)));
        const V3 S0 = tof(dsub(cb, dmul(ub, 0.5 * Lb))), S1 = tof(dadd(cb, dmul(ub, 0.5 * Lb)));
        const float Rf = static_cast<float>(R);
        const V3 H = tof(dadd(tod(S1), dmul(g.dir(), 0.001)));  // 远端节点上一位置：当前位置附近 1 mm
        const double d = seg_seg_dist(tod(S0), tod(S1), tod(A), tod(B));
        const double Rd = static_cast<double>(Rf);
        const bool inside = d < Rd;
        for (int mode = 0; mode < 2; ++mode) {
            Tally& T = mode ? *on : *off;
            float t = 0.0f;
            V3 dp{};
            const bool hit = miyura::seg_capsule_eval(S0, S1, A, B, Rf, false, mode != 0, H, &t, &dp);
            if (!inside) {
                if (hit) ++T.outside_hit;
                continue;
            }
            ++T.interior;
            if (!hit) {
                ++T.miss;
                continue;
            }
            ++T.hit;
            const double push = std::sqrt(static_cast<double>(dp.x) * dp.x + static_cast<double>(dp.y) * dp.y +
                                          static_cast<double>(dp.z) * dp.z);
            const double ratio = push / (Rd - d);
            T.ratio_sum += ratio;
            if (ratio < T.ratio_min) T.ratio_min = ratio;
            if (ratio > T.ratio_max) T.ratio_max = ratio;
            if (ratio < 0.99) ++T.ratio_lt_099;
        }
    }
}

void report(const char* set, const char* mode, const Tally& T) {
    const double miss = T.interior ? 100.0 * static_cast<double>(T.miss) / static_cast<double>(T.interior) : 0.0;
    const double mean = T.hit ? T.ratio_sum / static_cast<double>(T.hit) : 0.0;
    const double lt = T.hit ? 100.0 * static_cast<double>(T.ratio_lt_099) / static_cast<double>(T.hit) : 0.0;
    std::printf("[ws11] %-12s %-11s interior=%llu miss=%llu (%.3f%%) hit=%llu ratio mean=%.4f min=%.4f max=%.4f "
                "<0.99=%.3f%% outside_hit=%llu\n",
                set, mode, static_cast<unsigned long long>(T.interior), static_cast<unsigned long long>(T.miss), miss,
                static_cast<unsigned long long>(T.hit), mean, T.hit ? T.ratio_min : 0.0, T.ratio_max, lt,
                static_cast<unsigned long long>(T.outside_hit));
}

}  // namespace

TEST(ws11_seg_capsule_double_reference_report) {
    Tally off{}, on{}, poff{}, pon{};
    run(false, 0x5359'4f47'4931'3133ull, 200000u, &off, &on);
    run(true, 0x5753'3131'5041'5231ull, 100000u, &poff, &pon);
    report("general", "DIMLESS=0", off);
    report("general", "DIMLESS=1", on);
    report("near-par", "DIMLESS=0", poff);
    report("near-par", "DIMLESS=1", pon);
    // 报告型：只断言样本确实覆盖了内点情形，不设通过线
    CHECK(off.interior > 0u && poff.interior > 0u);
    CHECK_EQ(off.interior, on.interior);
}

TFW_MAIN()
