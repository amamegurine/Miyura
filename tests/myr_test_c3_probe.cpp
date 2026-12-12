// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C3（PASSIVE_STIFF）单段闭环线性化探针。只经公开 C ABI 调核心，不改核心。
// 静止根、单游离点、零重力、零风、宽铰链、切向小扰动。推导（Sol S-2，经 stages.cpp 独立核对）：
//   D = w - (w-1)·eta；k = clamp(K_i / D, 0, 1)；d = [(1-r_wet)·F_i + (k_stiff>0 ? F_i : 0)] / D；B = (1-k)(1-d)
//   [x'; v'] = [[1-h·k, h·B], [-k, B]] [x; v]（x 切向位移，v 为每参考帧速度；h = 本步 dt，位置按 h·v 推进，写回 v = dp/h）
// X1 生效时 F_i = clamp((1-r_air)·s_d, 0, 1)、K_i = k_stiff·s_k；否则 F_i = 1-r_air、K_i = k_stiff。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

struct Par {
    float K, r_air, r_wet, w, eta, h;
    float sd = 1.0f, sk = 1.0f;  // X1 倍乘；两者均为 1 且 use_x1 = false 时不启用 X1
    bool use_x1 = false;
};

struct Pred {
    double D, k, d, B, rho, tr, hk, hk_lim;
};

Pred predict(const Par& p) {
    Pred r{};
    double F = 1.0 - p.r_air, Kc = p.K;
    if (p.use_x1) {
        F = std::min(1.0, std::max(0.0, (1.0 - (double)p.r_air) * p.sd));
        Kc = (double)p.K * p.sk;
    }
    r.D = p.w - (p.w - 1.0) * p.eta;
    r.k = std::min(1.0, std::max(0.0, Kc / r.D));
    r.d = ((1.0 - p.r_wet) * F + (p.K > 0.0f ? F : 0.0)) / r.D;
    r.B = (1.0 - r.k) * (1.0 - r.d);
    r.tr = 1.0 - p.h * r.k + r.B;
    const double disc = r.tr * r.tr - 4.0 * r.B;
    if (disc >= 0.0) {
        const double s = std::sqrt(disc);
        r.rho = std::max(std::fabs((r.tr + s) / 2), std::fabs((r.tr - s) / 2));
    } else {
        r.rho = std::sqrt(std::fabs(r.B));
    }
    r.hk = p.h * r.k;
    r.hk_lim = 2.0 * (1.0 + r.B);
    return r;
}

// 跑 steps 步，返回 y_0（重置后）.. y_steps 的切向位置
std::vector<double> run(const Par& p, int steps, float y0, uint32_t extra_flags = 0) {
    const float L = 0.3f;
    Model m = hanging_chain(2, L);
    auto& ch = m.chains[0];
    ch.base_root_rotation = {0, 0, 0};
    ch.stiffness = p.K;
    ch.gravity = 0.0f;
    ch.air_resistance = p.r_air;
    ch.wetness = p.r_wet;
    m.nodes[0][0].weight = p.w;
    m.nodes[0][0].inertia_cancel = p.eta;
    m.finalize();
    MiyuraChainDescEx ex{};
    ex.base = m.chains[0];
    ex.base.struct_size = sizeof ex;
    ex.flags = MIYURA_CHAIN_FLAG_PASSIVE_STIFF | MIYURA_CHAIN_FLAG_ZERO_INJECT | extra_flags;
    MiyuraModelDesc desc = m.desc;
    desc.chains = reinterpret_cast<const MiyuraChainDesc*>(&ex);
    MiyuraInstanceConfig cfg = m.cfg;
    cfg.model = &desc;
    std::vector<uint8_t> x1;
    MiyuraExtensionSelection sel{};
    if (p.use_x1) {
        float blob[7];
        uint32_t hdr[4] = {28u + 0u, 1u, 1u, 1u};
        hdr[0] = 16u + 12u;
        std::memcpy(blob, hdr, 16);
        blob[4] = p.sk;  // 刚度倍乘（顺序：k、d、g）
        blob[5] = p.sd;
        blob[6] = 1.0f;
        x1.resize(28);
        std::memcpy(x1.data(), blob, 28);
        sel.struct_size = sizeof sel;
        sel.extension_id = 1u;
        sel.version = 1u;
        sel.params_bytes = 28u;
        sel.params = x1.data();
        cfg.extension_count = 1u;
        cfg.extensions = &sel;
    }
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&cfg, &inst), MIYURA_OK);
    std::vector<double> ys;
    if (!inst) return ys;
    Output out(total_nodes(m), total_terminals(m));
    for (int j = 0; j <= steps; ++j) {
        Frame f = make_frame(m, (uint64_t)j + 1, j == 0 ? 0.0f : p.h);
        if (j == 0) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0].push_back({{L, y0, 0.0f}, {0, 0, 0}});
        }
        f.finalize();
        CHECK_EQ(miyura_step(inst, &f.in, &out.out), MIYURA_OK);
        ys.push_back((double)out.pos[1].y);
    }
    miyura_destroy(inst);
    return ys;
}

struct Cmp {
    int n_lin = 0;
    double max_rel = 0, rho_emp = 0, tr_emp = 0, det_emp = 0;
};

// 与线性预测的逐步比较：仅在 |y| <= ymax 的线性区内；rho_emp 取线性区内能量包络的几何增长率
Cmp compare(const Par& p, const Pred& pr, int steps, float y0, double ymax) {
    Cmp c;
    const std::vector<double> ys = run(p, steps, y0);
    double x = y0, v = 0.0;
    std::vector<double> yp{x};
    for (int n = 1; n <= steps; ++n) {
        const double xn = (1 - pr.hk) * x + p.h * pr.B * v;
        const double vn = -pr.k * x + pr.B * v;
        x = xn;
        v = vn;
        yp.push_back(x);
    }
    int last = 0;
    for (int n = 0; n <= steps && n < (int)ys.size(); ++n) {
        if (std::fabs(ys[n]) > ymax) break;
        last = n;
        const double scale = std::max(std::fabs(yp[n]), 1e-7);
        if (std::fabs(yp[n]) < 1e-7) continue;  // 低于 float 分辨力的尾巴不比
        c.max_rel = std::max(c.max_rel, std::fabs(ys[n] - yp[n]) / scale);
    }
    c.n_lin = last;
    // 实测谱半径：在线性区内对 y_{n+2} = tr·y_{n+1} - det·y_n 做最小二乘，再取特征根（线性系统的精确递推）
    int m = 0;
    while (m + 1 < (int)ys.size() && m <= last && ys[m] * ys[m] + ys[m + 1] * ys[m + 1] > 1e-24) ++m;
    if (m >= 10) {
        double s11 = 0, s12 = 0, s22 = 0, r1 = 0, r2 = 0;  // 未知 (tr, -det)
        for (int n = 0; n + 2 < m; ++n) {
            const double a1 = ys[n + 1], a2 = ys[n], t = ys[n + 2];
            s11 += a1 * a1;
            s12 += a1 * a2;
            s22 += a2 * a2;
            r1 += a1 * t;
            r2 += a2 * t;
        }
        const double det = s11 * s22 - s12 * s12;
        if (std::fabs(det) < 1e-9 * s11 * s22) {  // 病态（两列共线，如 B = 0 的单实根）：改用相邻比的几何均值
            double lg = 0;
            int cnt = 0;
            for (int n = 0; n + 1 < m; ++n)
                if (ys[n] != 0.0 && ys[n + 1] != 0.0) {
                    lg += std::log(std::fabs(ys[n + 1] / ys[n]));
                    ++cnt;
                }
            if (cnt) c.rho_emp = std::exp(lg / cnt);
        } else {
            const double tr = (r1 * s22 - r2 * s12) / det, nd = (s11 * r2 - s12 * r1) / det;  // nd = -det(J)
            c.tr_emp = tr;
            c.det_emp = -nd;
            const double disc = tr * tr + 4.0 * nd;
            if (disc >= 0) {
                const double sq = std::sqrt(disc);
                c.rho_emp = std::max(std::fabs((tr + sq) / 2), std::fabs((tr - sq) / 2));
            } else {
                c.rho_emp = std::sqrt(std::fabs(nd));
            }
        }
    }
    return c;
}

const char* verdict(const Pred& r, float h) {
    const bool neg_b = r.B < -(1.0 - 0.02);
    const bool hk_up = (double)h * r.k > r.hk_lim - 0.02;
    return neg_b ? (hk_up ? "NEG_B+HK_UPPER" : "NEG_B") : (hk_up ? "HK_UPPER" : "ok");
}

}  // namespace

TEST(c3_probe_sol_counterexample) {
    Par p{.20f, .30f, 0.0f, .49f, 0.0f, 1.0f};
    const Pred r = predict(p);
    CHECK(std::fabs(r.k - 0.4082) < 1e-3);
    CHECK(std::fabs(r.d - 2.8571) < 1e-3);
    CHECK(std::fabs(r.B - (-1.0991)) < 1e-3);
    CHECK(std::fabs(r.rho - 1.3323) < 1e-3);
    const Cmp c = compare(p, r, 40, 1e-5f, 2e-3);
    std::printf("  sol: n_lin=%d max_rel=%.2e rho_emp=%.4f rho_pred=%.4f\n", c.n_lin, c.max_rel, c.rho_emp, r.rho);
    CHECK(c.n_lin >= 20);
    CHECK(c.max_rel < 1e-3);
    CHECK(std::fabs(c.rho_emp - r.rho) < 5e-3);
    // 1 mm 扰动、500 步：切向偏移增长到毫米以上量级（反例复现）
    const std::vector<double> ys = run(p, 500, 1e-3f);
    double mx = 0;
    for (double y : ys) mx = std::max(mx, std::fabs(y));
    std::printf("  sol 1mm/500 steps: max |y| = %.1f mm\n", mx * 1000);
    CHECK(mx > 0.02);
}

TEST(c3_probe_boundary_table) {
    const Par sets[] = {
        // NEG_B 一侧：B = -1 + 余量边界在 w ≈ .545
        {.2f, .3f, 0, .60f, 0, 1.0f}, {.2f, .3f, 0, .58f, 0, 1.0f}, {.2f, .3f, 0, .56f, 0, 1.0f},
        {.2f, .3f, 0, .51f, 0, 1.0f}, {.2f, .3f, 0, .49f, 0, 1.0f}, {.2f, .3f, 0, .45f, 0, 1.0f},
        // HK_UPPER 一侧：h·k < 2(1+B) - 0.02 的两侧（B 为小负值，|B| < 1）
        {.5f, .1f, 0, 1.0f, 0, 2.0f}, {.8f, .1f, 0, 1.0f, 0, 2.0f}, {.5f, .1f, 0, 1.0f, 0, 2.5f},
        {.9f, .0f, 0, 1.0f, 0, 2.5f}, {1.0f, .0f, 0, 1.0f, 0, 2.3f},
        // 纯 NEG_B（|B| 越过 0.98 余量但 h·k 仍在上界内）：D = 1，d = 2(1-r_air) = 1.99，k = .004
        {.004f, .005f, 0, 1.0f, 0, 1.0f},
        // 与 η、r_wet 的联合（D = w - (w-1)η，d 含 (1-r_wet) 项）
        {.3f, .2f, .3f, 0.5f, 0.5f, 1.0f}, {.3f, .2f, .3f, 0.3f, 0.5f, 1.0f},
        // k_stiff = 0：第二个阻尼项消失，J = [[1, hB], [0, B]]
        {0.0f, .3f, 0.0f, 1.0f, 0, 1.0f},
    };
    std::printf("  %-34s %7s %7s %7s %7s | %-14s | %7s %7s %7s %5s\n", "(K,ra,rw,w,eta,h)", "D", "k", "d", "B", "verdict",
                "rho_J", "rho_emp", "max_rel", "n_lin");
    for (const Par& p : sets) {
        const Pred r = predict(p);
        const Cmp c = compare(p, r, 300, 1e-5f, 2e-3);
        std::printf("  (%.2f,%.2f,%.2f,%.2f,%.2f,%.2f)%11s %7.4f %7.4f %7.4f %7.4f | %-14s | %7.4f %7.4f %7.1e %5d\n", p.K, p.r_air,
                    p.r_wet, p.w, p.eta, p.h, "", r.D, r.k, r.d, r.B, verdict(r, p.h), r.rho, c.rho_emp, c.max_rel, c.n_lin);
        if (p.K > 0) std::printf("      B_emp=%.5f (pred %.5f)  tr_emp=%.5f (pred %.5f)\n", c.det_emp, r.B, c.tr_emp, r.tr);
        CHECK(c.n_lin >= 8);
        CHECK(c.max_rel < 2e-3);
        if (p.K > 0) CHECK(c.rho_emp > 0 && std::fabs(c.rho_emp - r.rho) < 8e-3);
        // 稳定域判据与谱半径一致（余量带之外）：判定为 ok 时 rho < 1，NEG_B / HK_UPPER 时 rho >= 1 - 0.0x
        if (r.B > -1.0 + 0.02 && p.h * r.k < r.hk_lim - 0.02 && p.K > 0) CHECK(r.rho < 1.0 + 1e-9);
        if (r.B < -1.0) CHECK(r.rho > 1.0);
    }
}

TEST(c3_probe_x1_substitution) {
    // X1 生效：F_i = clamp((1-r_air)·s_d, 0, 1)，K_i = k_stiff·s_k；D 不变
    Par a{.2f, .3f, 0, .49f, 0, 1.0f};
    a.use_x1 = true;
    a.sd = 0.25f;  // 压低 F：F = .175，d = 2·.175/.49 = .714，B = (1-.408)(1-.714)
    a.sk = 1.0f;
    Par b = a;
    b.sd = 1.0f;
    b.sk = 0.5f;
    for (const Par& p : {a, b}) {
        const Pred r = predict(p);
        const Cmp c = compare(p, r, 120, 1e-5f, 2e-3);
        std::printf("  x1 (sd=%.2f sk=%.2f): k=%.4f d=%.4f B=%.4f rho=%.4f emp=%.4f max_rel=%.1e\n", p.sd, p.sk, r.k, r.d, r.B, r.rho,
                    c.rho_emp, c.max_rel);
        CHECK(c.n_lin >= 8);
        CHECK(c.max_rel < 2e-3);
    }
    // 中性 X1（全 1.0）与不启用 X1 逐位相同
    Par n0{.2f, .3f, 0, .49f, 0, 1.0f}, n1 = n0;
    n1.use_x1 = true;
    const std::vector<double> y0 = run(n0, 60, 1e-5f), y1 = run(n1, 60, 1e-5f);
    CHECK(y0.size() == y1.size());
    CHECK(std::memcmp(y0.data(), y1.data(), y0.size() * sizeof(double)) == 0);
}

TFW_MAIN()
