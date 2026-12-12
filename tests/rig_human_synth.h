// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 合成 VRoid 式人形（带蒙皮）：躯干、四肢、手指、12 串裙（4 串挂 Hips、8 串挂大腿，各 = 1 cm 零权重挂点 + 两节蒙皮裙骨），
// 以及不应进链的腿上辅助骨。原在 test_rig_skirt_ring.cpp，P2 起与 test_rig_skirt_links.cpp 共用。
// build 的 thigh_r_tail >= 0 时大腿蒙皮半径自 0.07 线性渐变到 thigh_r_tail（渐细肢体）；默认与 P1 逐位相同。
#pragma once
#include <cmath>
#include <cstdio>
#include <map>
#include <set>
#include <string>
#include <vector>

#include "rig_synth.h"
#include "miyura_rig/miyura_rig.h"

namespace rh {

constexpr double kPi = 3.14159265358979323846;

struct Gen {
    rs::Synth s;
    std::vector<double> pos;
    std::vector<uint32_t> prim;
    bool anon = false;
    std::string nm(const std::string& base) const {
        if (!anon) return base;
        char b[32];
        std::snprintf(b, sizeof b, "bone_%03d", static_cast<int>(s.bones.size()));
        return b;
    }
    // 沿 头->尾 在周围撒 n 个顶点（半径 r）；n = 0：无蒙皮
    int add(const std::string& base, int parent, const double h[3], const double t[3], double r, int n, double r_tail = -1.0) {
        const int b = s.add(nm(base).c_str(), parent, h[0], h[1], h[2], t[0], t[1], t[2], n > 0 ? MIYURA_RIG_BONE_IS_DEFORM : 0u);
        for (int i = 0; i < n; ++i) {
            const double u = (i + 0.5) / n, a = 2.4 * i;
            const double rr = r_tail < 0.0 ? r : r + u * (r_tail - r);  // r_tail >= 0：半径沿骨线性渐变
            pos.push_back(h[0] + u * (t[0] - h[0]) + rr * std::cos(a));
            pos.push_back(h[1] + u * (t[1] - h[1]));
            pos.push_back(h[2] + u * (t[2] - h[2]) + rr * std::sin(a));
            prim.push_back(static_cast<uint32_t>(b));
        }
        return b;
    }
    int add(const std::string& base, int parent, double hx, double hy, double hz, double tx, double ty, double tz, double r, int n,
            double r_tail = -1.0) {
        const double h[3] = {hx, hy, hz}, t[3] = {tx, ty, tz};
        return add(base, parent, h, t, r, n, r_tail);
    }
};

struct Model {
    std::set<int> forbid;                 // 不得进任何链的骨
    std::vector<std::vector<int>> skirt;  // 每串应成链的两节裙骨
    int hips = -1;
    std::map<int, int> host;              // 裙串首骨 -> 宿主（Hips / 大腿）
};

inline Model build(Gen& g, double thigh_r_tail = -1.0) {
    Model m;
    auto F = [&](int b) {
        m.forbid.insert(b);
        return b;
    };
    m.hips = F(g.add("Hips", -1, 0, 0.95, 0, 0, 1.1, 0, 0.09, 60));
    int sp = F(g.add("Spine", m.hips, 0, 1.1, 0, 0, 1.2, 0, 0.09, 60));
    sp = F(g.add("Chest", sp, 0, 1.2, 0, 0, 1.3, 0, 0.1, 60));
    sp = F(g.add("UpperChest", sp, 0, 1.3, 0, 0, 1.46, 0, 0.1, 60));
    const int neck = F(g.add("Neck", sp, 0, 1.46, 0, 0, 1.56, 0, 0.04, 40));
    F(g.add("Head", neck, 0, 1.56, 0, 0, 1.72, 0, 0.09, 80));
    int thigh[2] = {-1, -1};
    for (int si = 0; si < 2; ++si) {
        const double sg = si == 0 ? 1.0 : -1.0;
        const std::string S = si == 0 ? "Left" : "Right";
        const int th = thigh[si] = F(g.add(S + "UpperLeg", m.hips, sg * 0.09, 0.92, 0, sg * 0.09, 0.5, 0, 0.07, 60, thigh_r_tail));
        const int sh = F(g.add(S + "LowerLeg", th, sg * 0.09, 0.5, 0, sg * 0.09, 0.08, 0, 0.05, 60));
        const int ft = F(g.add(S + "Foot", sh, sg * 0.09, 0.08, 0, sg * 0.09, 0.03, 0.15, 0.04, 40));
        F(g.add(S + "Toes", ft, sg * 0.09, 0.03, 0.15, sg * 0.09, 0.02, 0.25, 0.03, 15));
        const int cl = F(g.add(S + "Shoulder", sp, sg * 0.03, 1.42, 0, sg * 0.17, 1.42, 0, 0.04, 40));
        const int ua = F(g.add(S + "UpperArm", cl, sg * 0.17, 1.42, 0, sg * 0.45, 1.42, 0, 0.05, 60));
        const int fa = F(g.add(S + "LowerArm", ua, sg * 0.45, 1.42, 0, sg * 0.72, 1.42, 0, 0.04, 60));
        const int hd = F(g.add(S + "Hand", fa, sg * 0.72, 1.42, 0, sg * 0.82, 1.42, 0, 0.04, 40));
        for (int f = 0; f < 5; ++f) {
            const double z = (f - 2) * 0.02;
            int p = hd;
            for (int k = 0; k < 3; ++k) {
                const double x0 = sg * (0.82 + 0.024 * k), x1 = sg * (0.82 + 0.024 * (k + 1));
                p = F(g.add(S + "Finger" + std::to_string(f) + "_" + std::to_string(k), p, x0, 1.42, z, x1, 1.42, z, 0.008, 6));
            }
        }
        // 不得被 豁免的腿上辅助骨：沿腿轴的扭转骨（单骨）、裙根高度带内水平朝前的两节腿包骨（下垂判据）、挂在小腿上的下垂饰片（腿根判据）
        F(g.add(S + "UpperLegTwist", th, sg * 0.09, 0.82, 0, sg * 0.09, 0.76, 0, 0.07, 15));
        const int kp = F(g.add(S + "ThighPouch", th, sg * 0.09, 0.84, 0.06, sg * 0.09, 0.84, 0.10, 0.01, 8));  // 裙根高度带内、水平朝前
        F(g.add(S + "ThighPouchTip", kp, sg * 0.09, 0.84, 0.10, sg * 0.09, 0.84, 0.13, 0.01, 8));
        const int sb = F(g.add(S + "ShinBelt", sh, sg * 0.09, 0.40, 0.05, sg * 0.09, 0.36, 0.05, 0.01, 8));
        F(g.add(S + "ShinBeltTip", sb, sg * 0.09, 0.36, 0.05, sg * 0.09, 0.32, 0.05, 0.01, 8));
    }
    // 12 串裙：方位角 15° + 30°k；|cos| > 0.7 的 4 串挂 Hips（侧），其余 8 串按左右挂大腿
    for (int k = 0; k < 12; ++k) {
        const double a = (15.0 + 30.0 * k) * kPi / 180.0, c = std::cos(a), s = std::sin(a);
        const int parent = std::fabs(c) > 0.7 ? m.hips : thigh[c > 0 ? 0 : 1];
        double h[3] = {0.15 * c, 0.90, 0.15 * s};
        const double dl = std::sqrt(0.35 * 0.35 + 1.0), d[3] = {0.35 * c / dl, -1.0 / dl, 0.35 * s / dl};
        char base[32];
        std::snprintf(base, sizeof base, "Skirt%02d", k);
        const double t0[3] = {h[0] + 0.01 * d[0], h[1] + 0.01 * d[1], h[2] + 0.01 * d[2]};
        const int mount = F(g.add(std::string(base) + "_Mount", parent, h, t0, 0, 0));  // 零权重、1 cm、与下一节头部重合
        std::vector<int> segs;
        int p = mount;
        for (int j = 0; j < 2; ++j) {
            const double t[3] = {h[0] + 0.12 * d[0], h[1] + 0.12 * d[1], h[2] + 0.12 * d[2]};
            p = g.add(std::string(base) + "_" + std::to_string(j + 1), p, h, t, 0.01, 10);
            segs.push_back(p);
            for (int q = 0; q < 3; ++q) h[q] = t[q];
        }
        m.skirt.push_back(segs);
        m.host[segs.front()] = parent;
    }
    return m;
}

}  // namespace rh
