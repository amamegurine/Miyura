// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C3 稳定域筛查与钳位（说明见 c3_screen.h）。
#include "c3_screen.h"

#include <cfloat>
#include <cmath>

#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr float kMargin = 0.02f;       // 判定余量（NEG_B / HK_UPPER / NEAR_NEUTRAL）
constexpr float kClampMargin = 0.20f;  // 钳位目标余量：钳位后 margin_b、margin_hk 按 0.20 计，而非 0.02

float clamp01(float x) {  // 与核心 clamp(x, 0, 1) 同语义（NaN 安全）
    if (!(x >= 0.0f)) return 0.0f;
    if (!(x <= 1.0f)) return 1.0f;
    return x;
}

struct Eval {
    float D, k, d, B;
};

// 与核心同序的 binary32 求值：F = clamp((1 - r_air)*s_d)，K = k_stiff*s_k，invD = 1/D，k = clamp(invD*K)，
// 线性化阻尼系数 d = ((1 - r_wet)*F + F)*invD。D 非法（<= 0 或非有限）返回 false。
bool eval_node(float w, float eta, float r_air, float r_wet, float k_stiff, float sk, float sd, Eval& e) {
    const float D = w - ((w - 1.0f) * eta);
    if (!(D > 0.0f) || !std::isfinite(D)) return false;
    const float invD = 1.0f / D;
    const float F = clamp01((1.0f - r_air) * sd);
    const float K = k_stiff * sk;
    const float k = clamp01(invD * K);
    const float c1 = (1.0f - r_wet) * F;
    // k_stiff > 0 时多一项 (v_i - v_{i-1})*F_i；k_stiff == 0 的链没有这一项（第 3 点）
    const float d = (k_stiff > 0.0f ? (c1 + F) : c1) * invD;
    e.D = D;
    e.k = k;
    e.d = d;
    e.B = (1.0f - k) * (1.0f - d);
    return std::isfinite(e.B) && std::isfinite(e.d) && std::isfinite(e.k);
}

struct Margins {
    float mb, mhk;
};

// m = 余量（判定与报告用 kMargin；钳位可行性判据用 kClampMargin）。k == 0 的节点（k0 路径，J = [[1, hB], [0, B]]）
// 不判 HK_UPPER：mhk 记 FLT_MAX。
Margins margins(const Eval& e, float h, float m = kMargin) {
    Margins r;
    r.mb = e.B - (-(1.0f - m));
    r.mhk = e.k > 0.0f ? (((2.0f * (1.0f + e.B)) - m) - (h * e.k)) : FLT_MAX;
    return r;
}

uint32_t classify(const Eval& e, const Margins& m, float h) {
    uint32_t f = 0;
    if (m.mb < 0.0f) f |= MIYURA_RIG_C3_NEG_B;
    if (e.k <= 0.0f) return f | MIYURA_RIG_C3_K0_PATH;  // k = 0：λ = 1 的中性模属正常，不判 HK_UPPER / NEAR_NEUTRAL
    if (m.mhk < 0.0f) f |= MIYURA_RIG_C3_HK_UPPER;
    const float hk = h * e.k;
    if (e.B > 1.0f - kMargin || (hk > 0.0f && hk < kMargin)) f |= MIYURA_RIG_C3_NEAR_NEUTRAL;
    return f;
}

struct Ctx {
    float w, eta, r_air, r_wet, k_stiff, h, margin;
};

bool feasible(const Ctx& c, float sk, float sd) {
    Eval e;
    if (!eval_node(c.w, c.eta, c.r_air, c.r_wet, c.k_stiff, sk, sd, e)) return false;
    const Margins m = margins(e, c.h, c.margin);
    return !(m.mb < 0.0f) && !(m.mhk < 0.0f);
}

constexpr int kBisect = 64;

// 对 t in [0, 1]：pred(t) 单调（0 一侧可行）。返回可行一侧的最大 t（binary32 二分，直到两端相邻）。
template <class Pred>
float bisect_max_feasible(Pred pred) {
    float lo = 0.0f, hi = 1.0f;
    for (int it = 0; it < kBisect; ++it) {
        const float mid = (lo + hi) * 0.5f;
        if (!(mid > lo) || !(mid < hi)) break;
        if (pred(mid)) lo = mid;
        else hi = mid;
    }
    return lo;
}

float nonneg(float x) { return x > 0.0f ? x : 0.0f; }  // 保证 +0.0f（拒收 -0.0f）

}  // namespace

float c3_sanitize_h(float h) { return (std::isfinite(h) && h > 0.0f) ? h : 1.0f; }

void c3_screen(BuiltModel& m, ExtBuildCtx& ec, float h_screen, bool report_only) {
    const float cmar = kClampMargin;
    const float h = c3_sanitize_h(h_screen);
    m.c3.clear();
    m.c3_clamped = m.c3_near_neutral = m.c3_screened = m.c3_skipped = 0;
    ec.x1_override.clear();
    std::vector<float> sk_arr, sd_arr;
    for (uint32_t mi = 0; mi < static_cast<uint32_t>(m.chains.size()); ++mi) {
        const MiyuraChainDesc& cd = m.chains[mi];
        const uint32_t N = cd.node_count;
        const uint32_t nonroot = N > 0 ? N - 1 : 0;
        const bool passive = mi < m.chain_flags.size() && (m.chain_flags[mi] & MIYURA_CHAIN_FLAG_PASSIVE_STIFF) != 0;
        if (!passive) {
            m.c3_skipped += nonroot;
            continue;
        }
        sk_arr.assign(N, 1.0f);
        sd_arr.assign(N, 1.0f);
        Error err;
        if (!x1_chain_scales(ec, mi, sk_arr.data(), sd_arr.data(), err)) {  // 取不到 X1 数组：交给 assemble 报错
            m.c3_skipped += nonroot;
            continue;
        }
        for (uint32_t i = 1; i < N; ++i) {
            const MiyuraNodeDesc& nd = m.nodes[mi][i - 1];
            Ctx c{nd.weight, nd.inertia_cancel, cd.air_resistance, cd.wetness, cd.stiffness, h, cmar};
            const float sk0 = sk_arr[i], sd0 = sd_arr[i];
            Eval e;
            if (!eval_node(c.w, c.eta, c.r_air, c.r_wet, c.k_stiff, sk0, sd0, e)) {
                ++m.c3_skipped;
                continue;
            }
            ++m.c3_screened;
            C3Entry en{};
            en.chain = ec.chains[mi].src_chain;
            en.node = i;
            const Margins mg = margins(e, h);
            en.flags = classify(e, mg, h);
            const Margins mg2 = margins(e, 2.0f);
            en.flags_h2 = classify(e, mg2, 2.0f);
            en.D = e.D;
            en.h_screen = h;
            en.k = e.k;
            en.d = e.d;
            en.B = e.B;
            en.margin_b = mg.mb;
            en.margin_hk = mg.mhk;
            en.margin_hk_h2 = mg2.mhk;
            float sk1 = sk0, sd1 = sd0;
            Eval ea = e;
            Margins ma = mg;
            if (!report_only && (en.flags & (MIYURA_RIG_C3_NEG_B | MIYURA_RIG_C3_HK_UPPER)) != 0) {
                // 先只压阻尼（s_d = sd0 * a，a 取可行一侧的最大值）；d = 0 仍越界时再降刚度（s_k = sk0 * b，b 取最大可行值），
                // 并在该刚度下重新取最大可行的 a。可行判据 = 不再 NEG_B 且不再 HK_UPPER；对 a、对 b 均单调。
                if (e.k <= 0.0f) {  // k0 路径：只压阻尼
                    const float a = bisect_max_feasible([&](float t) { return feasible(c, sk0, sd0 * t); });
                    sd1 = nonneg(sd0 * a);
                } else if (feasible(c, sk0, 0.0f)) {
                    const float a = bisect_max_feasible([&](float t) { return feasible(c, sk0, sd0 * t); });
                    sd1 = nonneg(sd0 * a);
                } else {
                    const float b = bisect_max_feasible([&](float t) { return feasible(c, sk0 * t, 0.0f); });
                    sk1 = nonneg(sk0 * b);
                    const float a = bisect_max_feasible([&](float t) { return feasible(c, sk1, sd0 * t); });
                    sd1 = nonneg(sd0 * a);
                }
                if (!eval_node(c.w, c.eta, c.r_air, c.r_wet, c.k_stiff, sk1, sd1, ea)) {
                    ea = e;  // 不可能发生（D 与倍乘无关）；保险起见回退
                    sk1 = sk0;
                    sd1 = sd0;
                }
                ma = margins(ea, h);  // 报告值恒按判定余量
                if (sk1 != sk0 || sd1 != sd0) {
                    en.flags |= MIYURA_RIG_C3_CLAMPED;
                    ++m.c3_clamped;
                    ec.x1_override.push_back({mi, i, sk1, sd1});
                }
            }
            if (en.flags & MIYURA_RIG_C3_NEAR_NEUTRAL) ++m.c3_near_neutral;
            en.k_after = ea.k;
            en.d_after = ea.d;
            en.B_after = ea.B;
            en.margin_b_after = ma.mb;
            en.margin_hk_after = ma.mhk;
            en.scale_k = sk1;
            en.scale_d = sd1;
            m.c3.push_back(en);
        }
    }
}

}  // namespace miyura_rig
