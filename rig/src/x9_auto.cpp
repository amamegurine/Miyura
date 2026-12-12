// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X9 自动配置，见 x9_auto.h。
#include "x9_auto.h"

#include <algorithm>
#include <cmath>

#include "physics_rig.h"

namespace miyura_rig {

namespace {

constexpr double kGateMargin = 0.002;  // 静止门禁余量 2 mm
// 互撞计算量上限：核心每帧对每个候选链对做 (N_a - 1) * (N_b - 1) 次节点对与骨段对测试（再乘迭代数与子步数）。
// 超过上限时不自动启用并置 m.x9_skipped_pair_limit，避免实时开销失控；用户仍可手工配置。
constexpr double kMaxPairWork = 100000.0;
constexpr float kHairScale = 1.0f;
constexpr double kHairScaleMin = 0.65;      // 静止门禁对发 / 飘带侧单方回退的下限（保留基础物理半径）
constexpr double kHairScaleBackoff = 0.70;  // 需同时回退裙摆倍率时，发 / 飘带侧的目标下限
constexpr double kSkirtEffRadMax = 0.070;        // 非闭合开裙 / 披风：靠胶囊封缝，封顶 7 cm（r=2cm 恰 3.5x；薄片宽裙可扩至 8x）
constexpr double kClosedSkirtEffRadMax = 0.032;  // 闭合裙环：已有 C5-C 弦面连续封缝，成对胶囊保持物理包络 3.2 cm，不误伤外侧丝带/后发
constexpr double kSkirtScaleAbsMax = 8.0;
constexpr double kSkirtScaleMin = 1.0;
constexpr float kIterations = 3.0f;
constexpr float kStiffness = 1.0f;   // 定版：3 轮、排斥刚度 1.00
constexpr double kClothesAnchorMaxRelH = 0.78;
constexpr double kClothesMinLength = 0.15;
constexpr double kPiD = 3.14159265358979323846;
constexpr double kClosedRingMaxGapRad = 140.0 * kPiD / 180.0;  // >= 220° 方位角覆盖才视为闭合裙环（排除 3 链披风 / 半片下摆）
constexpr double kInnerLayerDepth = 0.005;                     // 静止即深陷闭合裙弦面内侧 > 5 mm 视为内衬 / 内飘带
enum : uint32_t { F_ITER = 0, F_STIFF = 1, F_GROUP = 2, F_COLL = 3, F_FIRST = 4, F_SEG = 5, F_SCALE = 6 };

struct Dv {
    double x, y, z;
};
Dv add_d(const Dv& a, const Dv& b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
Dv sub(const Dv& a, const Dv& b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
Dv mul_d(double s, const Dv& a) { return {s * a.x, s * a.y, s * a.z}; }
double dot(const Dv& a, const Dv& b) { return ((a.x * b.x) + (a.y * b.y)) + (a.z * b.z); }
Dv cross_d(const Dv& a, const Dv& b) {
    return {(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
}
Dv proj_perp_d(const Dv& v, const Dv& ax) { return sub(v, mul_d(dot(v, ax), ax)); }

// 两线段最近距离
double seg_seg_dist(const Dv& p0, const Dv& p1, const Dv& q0, const Dv& q1) {
    const Dv u = sub(p1, p0), v = sub(q1, q0), w = sub(p0, q0);
    const double a = dot(u, u), b = dot(u, v), c = dot(v, v), d = dot(u, w), e = dot(v, w);
    const double D = a * c - b * b;
    double sN, sD = D, tN, tD = D;
    if (D < 1e-12) {
        sN = 0.0;
        sD = 1.0;
        tN = e;
        tD = c;
    } else {
        sN = b * e - c * d;
        tN = a * e - b * d;
        if (sN < 0.0) {
            sN = 0.0;
            tN = e;
            tD = c;
        } else if (sN > sD) {
            sN = sD;
            tN = e + b;
            tD = c;
        }
    }
    if (tN < 0.0) {
        tN = 0.0;
        if (-d < 0.0) sN = 0.0;
        else if (-d > a) sN = sD;
        else {
            sN = -d;
            sD = a;
        }
    } else if (tN > tD) {
        tN = tD;
        if (-d + b < 0.0) sN = 0.0;
        else if (-d + b > a) sN = sD;
        else {
            sN = -d + b;
            sD = a;
        }
    }
    const double sc = std::fabs(sN) < 1e-12 ? 0.0 : sN / sD;
    const double tc = std::fabs(tN) < 1e-12 ? 0.0 : tN / tD;
    const Dv dp = {w.x + sc * u.x - tc * v.x, w.y + sc * u.y - tc * v.y, w.z + sc * u.z - tc * v.z};
    return std::sqrt(dot(dp, dp));
}

struct Info {
    X9Cat cat = X9_NONE;
    uint32_t mi = 0, n = 0;
    std::vector<Dv> p;
    std::vector<double> r;  // 基础节点半径（含根）
    double scale = 1.0;
    uint32_t group = 0, coll = 0;
    uint32_t first = 1;
    double len = 0.0;  // 链总骨段长（按 seg 顺序确定性累加，同 is_fbx_clothes_ribbon）
};

// PMX 动态链：取中下段刚体（索引 N/3 .. N-1）的主碰撞组 g 与允许掩码（低 16 位）
bool pmx_chain_group_and_target(const HostInPhys& h, const ChainTopo& c, uint32_t& out_g, uint32_t& out_target) {
    const size_t N = c.bones.size();
    uint32_t counts[16] = {};
    uint32_t allow = 0;
    bool any = false;
    for (size_t i = N / 3; i < N; ++i) {
        const uint32_t bone = c.bones[i];
        if (bone >= h.rep.size() || h.rep[bone] < 0) continue;
        const PhysBodyIn& b = h.bodies[static_cast<size_t>(h.rep[bone])];
        if (b.group <= 15) {
            ++counts[b.group];
            allow |= (~b.mask) & 0xFFFFu;
            any = true;
        }
    }
    if (!any) return false;
    uint32_t best_g = 0, best_c = 0;
    for (uint32_t g = 0; g < 16; ++g)
        if (counts[g] > best_c) {
            best_c = counts[g];
            best_g = g;
        }
    out_g = best_g;
    out_target = allow & ~(1u << best_g);  // 禁同组自撞
    return true;
}

// 估算体型向上轴与身高范围（优先使用蒙皮体型帧；无蒙皮时按骨架头尾 Y 跨度回退，并对 >= 20 根骨的骨架做 5%~95% 分位去离群）
bool body_height_span(const ModelState& st, double ey[3], double& ymin, double& H) {
    if (st.frame.valid && st.frame.H > 1.0e-4) {
        for (int k = 0; k < 3; ++k) ey[k] = st.frame.ey[k];
        ymin = st.frame.ymin;
        H = st.frame.H;
        return true;
    }
    ey[0] = 0.0;
    ey[1] = 1.0;
    ey[2] = 0.0;
    double band_lo = -1e30, band_hi = 1e30;
    if (st.skel.bones.size() >= 20u) {
        std::vector<double> ys;
        ys.reserve(st.skel.bones.size());
        for (const Bone& b : st.skel.bones) ys.push_back(static_cast<double>(b.head[1]));
        std::sort(ys.begin(), ys.end());
        const size_t pad = std::max<size_t>(1u, ys.size() / 20u);
        const double qlo = ys[pad], qhi = ys[ys.size() - 1u - pad];
        const double qspan = qhi - qlo;
        if (qspan > 0.1) {
            band_lo = qlo - 1.5 * qspan;
            band_hi = qhi + 1.5 * qspan;
        }
    }
    double lo = 1e30, hi = -1e30;
    for (const Bone& b : st.skel.bones) {
        const double hy = static_cast<double>(b.head[1]), ty = static_cast<double>(b.tail[1]);
        if (hy >= band_lo && hy <= band_hi) {
            lo = std::min(lo, hy);
            hi = std::max(hi, hy);
        }
        if (ty >= band_lo && ty <= band_hi) {
            lo = std::min(lo, ty);
            hi = std::max(hi, ty);
        }
    }
    if (!(hi - lo > 0.1)) return false;
    ymin = lo;
    H = hi - lo;
    return true;
}

// 锚点相对身高是否 <= 0.78 H（颈部以下，归属衣服飘带而非头部头发）
bool anchor_below_neck(const ModelState& st, const ExtChainInfo& ci, const ChainTopo& tc, bool has_h,
                       const double ey[3], double ymin, double H) {
    if (!has_h) return false;
    const float* ap = (tc.anchor_bone >= 0 && static_cast<size_t>(tc.anchor_bone) < st.skel.bones.size())
                          ? st.skel.bones[static_cast<size_t>(tc.anchor_bone)].head
                          : ci.rest_pos[0].data();
    const double y = ey[0] * ap[0] + ey[1] * ap[1] + ey[2] * ap[2];
    return (y - ymin) / H <= kClothesAnchorMaxRelH;
}

// FBX / 拓扑模式衣服飘带层（#1）：锚点高度 <= 0.78 H、预设非 skirt/bust、节数 >= 3 或总长 >= 15 cm
// （含升级为 long_hair 的长衣服飘带 / 披风）
bool is_fbx_clothes_ribbon(const ModelState& st, const ExtChainInfo& ci, const ChainTopo& tc, bool has_h,
                           const double ey[3], double ymin, double H) {
    const std::string& n = ci.preset->name;
    if (n == "skirt" || n == "breast" || n == "bust") return false;
    double len = 0.0;
    for (float s : ci.seg) len += static_cast<double>(s);
    const bool long_enough = (ci.node_count >= 4) || (len >= kClothesMinLength);
    if (!long_enough) return false;
    if (!has_h) return n == "accessory" && ci.node_count >= 4;
    return anchor_below_neck(st, ci, tc, has_h, ey, ymin, H);
}

uint32_t max_first_depth(uint32_t n) { return 1u + (n > 1 ? (n - 1u) / 3u : 0u); }

// 判定同 group 掩码的裙链集合是否围成闭合环（>= 4 链且围绕体型向上轴方位覆盖 >= 220°，最大缝隙 <= 140°）
bool is_closed_skirt_ring(const std::vector<Info>& ch, const std::vector<size_t>& members, const double ey[3]) {
    if (members.size() < 4u) return false;
    const Dv ax = {ey[0], ey[1], ey[2]};
    Dv cmid = {0.0, 0.0, 0.0};
    for (size_t idx : members) {
        const Info& f = ch[idx];
        const uint32_t mid = std::max(1u, f.n / 2u);
        cmid = add_d(cmid, f.p[mid]);
    }
    cmid = mul_d(1.0 / static_cast<double>(members.size()), cmid);
    // 构造垂直于 ax 的正交水平基 (u_ax, v_ax)
    const Dv ref = (std::fabs(ax.x) < 0.9) ? Dv{1.0, 0.0, 0.0} : Dv{0.0, 0.0, 1.0};
    Dv u_ax = cross_d(ax, ref);
    const double lu = std::sqrt(dot(u_ax, u_ax));
    if (!(lu > 1e-8)) return false;
    u_ax = mul_d(1.0 / lu, u_ax);
    const Dv v_ax = cross_d(ax, u_ax);

    std::vector<double> angs;
    angs.reserve(members.size());
    for (size_t idx : members) {
        const Info& f = ch[idx];
        const uint32_t mid = std::max(1u, f.n / 2u);
        const Dv d = proj_perp_d(sub(f.p[mid], cmid), ax);
        const double r = std::sqrt(dot(d, d));
        if (!(r > 1e-4)) continue;
        angs.push_back(std::atan2(dot(d, v_ax), dot(d, u_ax)));
    }
    if (angs.size() < 4u) return false;
    std::sort(angs.begin(), angs.end());
    double max_gap = (2.0 * kPiD) - (angs.back() - angs.front());
    for (size_t i = 0; i + 1 < angs.size(); ++i) max_gap = std::max(max_gap, angs[i + 1] - angs[i]);
    return max_gap <= kClosedRingMaxGapRad;
}

// 静止弦面内侧深度检测（与核心 C5-C 几何口径一致），若点 Q 在闭合裙环轴向带内返回其到包夹弦面的有向距离 sd（< 0 为裙内）
bool rest_chord_signed_dist(const std::vector<Info>& ch, const std::vector<size_t>& members, const Dv& Q, double& out_sd) {
    const size_t K = members.size();
    if (K < 4u) return false;
    Dv o_top = {0.0, 0.0, 0.0}, o_bot = {0.0, 0.0, 0.0};
    for (size_t idx : members) {
        o_top = add_d(o_top, ch[idx].p.front());
        o_bot = add_d(o_bot, ch[idx].p.back());
    }
    o_top = mul_d(1.0 / static_cast<double>(K), o_top);
    o_bot = mul_d(1.0 / static_cast<double>(K), o_bot);
    const Dv ax_raw = sub(o_bot, o_top);
    const double ax_len = std::sqrt(dot(ax_raw, ax_raw));
    if (!(ax_len > 1e-6)) return false;
    const Dv ax = mul_d(1.0 / ax_len, ax_raw);

    const double u = dot(sub(Q, o_top), ax);
    std::vector<Dv> Sk(K);
    std::vector<double> utop(K), ubot(K);
    double umin = 1e30, umax = -1e30;
    Dv O_u = {0.0, 0.0, 0.0};
    for (size_t k = 0; k < K; ++k) {
        const Info& f = ch[members[k]];
        double lo = dot(sub(f.p[0], o_top), ax), hi = lo;
        for (uint32_t j = 1u; j < f.n; ++j) {
            const double uj = dot(sub(f.p[j], o_top), ax);
            lo = std::min(lo, uj);
            hi = std::max(hi, uj);
        }
        utop[k] = lo;
        ubot[k] = hi;
        umin = std::min(umin, lo);
        umax = std::max(umax, hi);
        // 插值到轴向坐标 u（从真实腰根 0 起算，与核心 C5-C 一致）
        double u_prev = dot(sub(f.p[0], o_top), ax);
        Dv pt = f.p.back();
        if (u <= u_prev) {
            pt = f.p[0];
        } else {
            for (uint32_t j = 1u; j < f.n; ++j) {
                const double u_cur = dot(sub(f.p[j], o_top), ax);
                if ((u >= u_prev && u <= u_cur) || (u <= u_prev && u >= u_cur)) {
                    const double du = u_cur - u_prev;
                    const double t = std::fabs(du) > 1e-8 ? std::min(1.0, std::max(0.0, (u - u_prev) / du)) : 0.5;
                    pt = add_d(f.p[j - 1u], mul_d(t, sub(f.p[j], f.p[j - 1u])));
                    break;
                }
                u_prev = u_cur;
            }
        }
        Sk[k] = pt;
        O_u = add_d(O_u, pt);
    }
    if (u < umin || u > umax) return false;
    O_u = mul_d(1.0 / static_cast<double>(K), O_u);

    std::vector<Dv> Rk(K);
    for (size_t k = 0; k < K; ++k) Rk[k] = proj_perp_d(sub(Sk[k], O_u), ax);
    const Dv Rq = proj_perp_d(sub(Q, O_u), ax);
    const double q2 = dot(Rq, Rq);
    if (!(q2 > 1e-12)) {
        // 就在裙轴心上：严格在裙内，取最近弦面半径的负值
        double rmin = 1e30;
        for (size_t k = 0; k < K; ++k) rmin = std::min(rmin, std::sqrt(dot(Rk[k], Rk[k])));
        out_sd = -rmin;
        return rmin < 1e29;
    }
    const Dv q_hat = mul_d(1.0 / std::sqrt(q2), Rq);
    int best_L = -1, best_R = -1;
    double best_dL = -2.0, best_dR = -2.0;
    for (size_t k = 0; k < K; ++k) {
        const double rk2 = dot(Rk[k], Rk[k]);
        if (!(rk2 > 1e-12)) continue;
        const Dv rk_hat = mul_d(1.0 / std::sqrt(rk2), Rk[k]);
        const double ck = dot(cross_d(rk_hat, q_hat), ax);
        const double dk = dot(rk_hat, q_hat);
        if (ck >= 0.0) {
            if (dk > best_dL) {
                best_dL = dk;
                best_L = static_cast<int>(k);
            }
        } else {
            if (dk > best_dR) {
                best_dR = dk;
                best_R = static_cast<int>(k);
            }
        }
    }
    if (best_L < 0 || best_R < 0 || best_L == best_R) return false;
    const Dv& RL = Rk[static_cast<size_t>(best_L)];
    const Dv& RR = Rk[static_cast<size_t>(best_R)];
    if (!(dot(cross_d(RL, RR), ax) > 1e-12)) return false;

    const double wL = std::max(0.0, dot(cross_d(RL, Rq), ax));
    const double wR = std::max(0.0, -dot(cross_d(RR, Rq), ax));
    const double alpha = (wL + wR > 1e-12) ? std::min(1.0, std::max(0.0, wL / (wL + wR))) : 0.5;
    const double u_top_loc = (1.0 - alpha) * utop[static_cast<size_t>(best_L)] + alpha * utop[static_cast<size_t>(best_R)];
    const double u_bot_loc = (1.0 - alpha) * ubot[static_cast<size_t>(best_L)] + alpha * ubot[static_cast<size_t>(best_R)];
    if (u < u_top_loc || u > u_bot_loc) return false;

    const Dv n_raw = cross_d(sub(RR, RL), ax);
    const double n2 = dot(n_raw, n_raw);
    if (!(n2 > 1e-12)) return false;
    const Dv n_out = mul_d(1.0 / std::sqrt(n2), n_raw);
    out_sd = dot(sub(Rq, RL), n_out);
    return true;
}

}  // namespace

X9Cat x9_category(const std::string& n, uint32_t node_count) {
    if (n == "long_hair" || n == "ponytail" || n == "short_hair") return X9_HAIR;
    if (n == "skirt") return X9_SKIRT;
    if (n == "ribbon") return X9_RIBBON;
    if (n == "stiff_accessory") return X9_NONE;  // 硬饰品不参与链间互撞
    if (n == "accessory" && node_count >= 4) return X9_RIBBON;
    return X9_NONE;
}

X9Lock x9_capture_lock(const BuiltModel& m) {
    X9Lock lock;
    for (const BuiltModel::ExtBlockOut& b : m.ext_blocks) {
        if (b.id != 9 || b.bytes.size() < 16) continue;
        auto u32 = [&](size_t o) {
            return static_cast<uint32_t>(b.bytes[o]) | (static_cast<uint32_t>(b.bytes[o + 1]) << 8) |
                   (static_cast<uint32_t>(b.bytes[o + 2]) << 16) | (static_cast<uint32_t>(b.bytes[o + 3]) << 24);
        };
        const uint32_t C = u32(4);
        if (16 + 20 * static_cast<size_t>(C) != b.bytes.size() || C > m.src_of_model.size()) continue;
        for (uint32_t i = 0; i < C; ++i) {
            const size_t o = 16 + 20 * static_cast<size_t>(i);
            lock.entries.push_back({m.src_of_model[i], u32(o), u32(o + 4), u32(o + 8)});
        }
    }
    return lock;
}

void x9_auto_configure(const ModelState& st, BuiltModel& m, ExtBuildCtx& ec, bool pmx_strict_mask, uint32_t build_flags) {
    const uint32_t M = static_cast<uint32_t>(ec.chains.size());
    // 分阶段群组循环只在有链启用碰撞时成立；否则任何非零掩码都会被核心拒收
    bool group_mode = false;
    for (uint32_t mi = 0; mi < M; ++mi)
        if (m.chains[mi].collision_mode != 0) group_mode = true;
    if (!group_mode) return;

    const HostInPhys* h = hostin_phys_get(st);
    double ey[3] = {0.0, 1.0, 0.0}, ymin = 0.0, H = 0.0;
    const bool has_h = body_height_span(st, ey, ymin, H);

    std::vector<Info> ch;
    uint32_t hair_groups = 0, non_hair_groups = 0, skirt_groups = 0, non_skirt_groups = 0;
    bool has_explicit = false;
    for (uint32_t mi = 0; mi < M; ++mi) {
        const ExtChainInfo& ci = ec.chains[mi];
        if (!ci.preset) continue;
        if (ci.preset->ext[8].present) {  // 用户显式配置：不自动
            has_explicit = true;
            continue;
        }
        const ChainTopo& tc = st.chains[ci.src_chain];
        if (!tc.collision_enabled) continue;  // 单链关闭碰撞：跳过 X9 自动互撞与 C4/C5 注入
        const std::string& pname = ci.preset->name;
        if (pname == "breast" || pname == "bust") continue;

        Info f;
        f.mi = mi;
        f.n = ci.node_count;
        for (float s : ci.seg) f.len += static_cast<double>(s);
        f.cat = x9_category(pname, ci.node_count);

        if (h && (tc.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG)) {
            uint32_t g = 0, target = 0;
            if (!pmx_chain_group_and_target(*h, tc, g, target)) continue;
            // 锚点在颈部以下的非裙链归衣服飘带；头区极短非发链（X9_NONE 且高于颈线）与 FBX 分支对齐直接跳过，避免污染头发组 pure_hair
            const bool below_neck = anchor_below_neck(st, ci, tc, has_h, ey, ymin, H);
            if (f.cat == X9_NONE && !below_neck) continue;
            if (f.cat != X9_SKIRT && (f.cat == X9_NONE || below_neck))
                f.cat = X9_RIBBON;
            f.group = 1u << g;
            f.coll = target;
            if (f.cat == X9_HAIR) hair_groups |= f.group;
            else non_hair_groups |= f.group;
            if (f.cat == X9_SKIRT) skirt_groups |= f.group;
            else non_skirt_groups |= f.group;
        } else {
            if (f.cat != X9_SKIRT && is_fbx_clothes_ribbon(st, ci, tc, has_h, ey, ymin, H)) f.cat = X9_RIBBON;
            if (f.cat == X9_NONE) continue;
            if (f.cat == X9_HAIR) {
                f.group = kX9BitHair;
                f.coll = kX9BitSkirt | kX9BitRibbon;
            } else if (f.cat == X9_SKIRT) {
                f.group = kX9BitSkirt;
                f.coll = kX9BitHair | kX9BitRibbon;
            } else {
                f.group = kX9BitRibbon;
                f.coll = kX9BitSkirt | kX9BitHair;
            }
        }
        for (const Vec3f& q : ci.rest_pos) f.p.push_back({q[0], q[1], q[2]});
        f.r.assign(f.n, 0.0);
        f.r[0] = m.chains[mi].root_radius;
        for (uint32_t i = 1; i < f.n; ++i) f.r[i] = m.nodes[mi][i - 1].collision_radius;
        ch.push_back(std::move(f));
    }
    if (ch.empty()) return;

    // PMX 铁律：清掉同语义大类的互撞（发不碰发、裙不碰裙；同组已在上面清零）
    if (h) {
        const uint32_t pure_hair = hair_groups & ~non_hair_groups;
        const uint32_t pure_skirt = skirt_groups & ~non_skirt_groups;
        for (Info& a : ch) {
            if (a.cat == X9_HAIR) a.coll &= ~pure_hair;
            else if (a.cat == X9_SKIRT) a.coll &= ~pure_skirt;
        }
    }

    // 提前识别闭合裙环（>= 4 条同组裙链且围绕体型向上轴方位覆盖 >= 220°），用于：
    //  1. D1（默认开启，MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK 可关闭）：PMX 模式下对闭合裙环自动补齐外层发/丝带 <-> 裙摆互撞（由 内层门禁排除深埋裙内的衬裙/内飘带）；
    //  2. C：闭合裙环已有 C5-C 弦面连续封缝，成对胶囊采用物理包络 3.2 cm（不膨胀成 7 cm 气球），避免误伤贴裙外侧丝带/后发的 first_depth。
    std::vector<uint32_t> closed_ring_groups;
    std::vector<std::vector<size_t>> closed_ring_members;
    std::vector<uint8_t> in_closed_ring(ch.size(), 0);
    {
        std::vector<uint32_t> seen_g;
        for (size_t i = 0; i < ch.size(); ++i) {
            const Info& a = ch[i];
            if (a.cat != X9_SKIRT || a.group == 0) continue;
            if (std::find(seen_g.begin(), seen_g.end(), a.group) != seen_g.end()) continue;
            seen_g.push_back(a.group);
            std::vector<size_t> mem;
            for (size_t k = i; k < ch.size(); ++k)
                if (ch[k].cat == X9_SKIRT && ch[k].group == a.group) mem.push_back(k);
            if (is_closed_skirt_ring(ch, mem, ey)) {
                for (size_t idx : mem) in_closed_ring[idx] = 1;
                closed_ring_groups.push_back(a.group);
                closed_ring_members.push_back(std::move(mem));
            }
        }
    }

    // 热更新锁定检查（提前判定，锁定期间不改拓扑掩码）
    bool locked = !st.x9_lock.entries.empty();
    if (locked) {
        for (const Info& a : ch) {
            bool found = false;
            for (const X9LockEntry& e : st.x9_lock.entries)
                if (e.src_chain == ec.chains[a.mi].src_chain && (e.group == a.group || e.group == 0)) found = true;
            locked = locked && found;
        }
    }

    // D1：PMX 闭合裙环自动补齐外层发/丝带 <-> 裙摆互撞（解决 YYB 等作者为防 Bullet 炸飞禁用发/丝带-裙碰撞的问题；
    // 静止深埋裙内的内衬/内飘带在此预检跳过，不误开也不干扰外裙倍率）。
    if (h && !pmx_strict_mask && !locked && !closed_ring_groups.empty()) {
        for (size_t ri = 0; ri < closed_ring_groups.size(); ++ri) {
            const uint32_t g_ring = closed_ring_groups[ri];
            const std::vector<size_t>& mem = closed_ring_members[ri];
            for (Info& a : ch) {
                if ((a.cat != X9_HAIR && a.cat != X9_RIBBON) || a.group == 0 || a.group == g_ring) continue;
                if (a.n < 4u && a.len < kClothesMinLength) continue;  // 对齐 FBX 门禁：D1 不强行覆盖短袖/短饰品/短刘海的作者禁撞掩码
                uint32_t deep_in = 0;
                bool any_in = false;
                for (uint32_t i = a.first; i < a.n; ++i) {
                    double sd = 0.0;
                    if (rest_chord_signed_dist(ch, mem, a.p[i], sd) && sd < -kInnerLayerDepth) {
                        any_in = true;
                        deep_in = i;
                    }
                }
                if (any_in && !(deep_in + 1u <= max_first_depth(a.n) && deep_in + 1u < a.n)) continue;
                a.coll |= g_ring;
                for (size_t idx : mem) ch[idx].coll |= a.group;
            }
        }
    }

    // 检查是否存在候选互撞对并核算骨段对上限（用户显式配置链仍可能与自动链配对，故 has_explicit 时放行空自动对）
    double work = 0.0;
    bool any_pair = false;
    for (size_t a = 0; a + 1 < ch.size(); ++a) {
        for (size_t b = a + 1; b < ch.size(); ++b) {
            if ((ch[a].group & ch[b].coll) != 0 && (ch[b].group & ch[a].coll) != 0) {
                any_pair = true;
                work += static_cast<double>(ch[a].n - 1) * static_cast<double>(ch[b].n - 1);
            }
        }
    }
    if (!any_pair && !has_explicit) return;
    if (work > kMaxPairWork) {
        m.x9_skipped_pair_limit = true;  // 不静默吞掉：计数里可查
        return;
    }

    // 半径倍率：头发 / 衣服飘带 1.0；裙摆闭合环封顶 3.2 cm（已有 C5-C 弦面封缝），非闭合开裙封顶 7 cm 封洞
    for (size_t ai = 0; ai < ch.size(); ++ai) {
        Info& a = ch[ai];
        if (a.cat != X9_SKIRT) {
            a.scale = kHairScale;
            continue;
        }
        const uint32_t mid = std::max(1u, a.n / 2);
        double dmin = 1e30;
        for (const Info& b : ch) {
            if (b.cat != X9_SKIRT || b.mi == a.mi) continue;
            double best_dy = 1e30, d = 1e30;
            for (uint32_t j = 0; j < b.n; ++j) {
                const double dy = std::fabs(b.p[j].y - a.p[mid].y);
                if (dy < best_dy) {
                    best_dy = dy;
                    d = std::hypot(b.p[j].x - a.p[mid].x, b.p[j].z - a.p[mid].z);
                }
            }
            dmin = std::min(dmin, d);
        }
        const double rn = std::max(a.r[mid], 1e-4);
        const double eff_max = in_closed_ring[ai] ? kClosedSkirtEffRadMax : kSkirtEffRadMax;
        const double target_r = dmin < 1e29 ? std::min(eff_max, 0.55 * dmin) : 0.0;
        a.scale = dmin < 1e29 ? std::min(kSkirtScaleAbsMax, std::max(1.5, target_r / rn)) : 1.5;
    }

    if (locked) {
        for (Info& a : ch) {
            for (const X9LockEntry& e : st.x9_lock.entries) {
                if (e.src_chain != ec.chains[a.mi].src_chain) continue;
                a.group = e.group;
                a.coll = e.collide;
                a.first = e.first;
            }
        }
    }

    // 静止零穿插门禁（#3）：
    //  1. 先在不超过各自链长 1/3（first <= 1 + (n-1)/3）的前提下抬高 first_depth；
    //  2. 若一方为裙摆、另一方为发/飘带且深段仍轻微重叠：优先回退发/飘带倍率（>= 0.65，不削弱裙墙），
    //     不足再回退该裙链倍率（>= 1.0），仍重叠才清该发/飘带对裙组的 target；
    //  3. 其余跨类重叠：只让短链单方退群（清短链自身的 group 与 coll），严禁清掉长发对整个组的 target 以免连坐同组长飘带。
    auto rad_raw = [](const Info& f, uint32_t i) { return std::max(f.r[i - 1], f.r[i]); };
    auto rad = [&](const Info& f, uint32_t i) { return rad_raw(f, i) * f.scale; };
    auto try_backoff_skirt_pair = [&](Info& skirt, Info& other) -> bool {
        // 先试仅回退 non-skirt 倍率（保住裙链对其他发束的满倍率壁厚）
        double req_h = other.scale;
        bool ok_h = true;
        for (uint32_t i = other.first; i < other.n && ok_h; ++i) {
            const uint32_t i0 = i >= 2 ? i - 1 : 0;
            const double rh = rad_raw(other, i);
            for (uint32_t j = skirt.first; j < skirt.n; ++j) {
                const uint32_t j0 = j >= 2 ? j - 1 : 0;
                const double d = seg_seg_dist(other.p[i0], other.p[i], skirt.p[j0], skirt.p[j]);
                const double rs = rad(skirt, j);
                if (d < rh * req_h + rs + kGateMargin) {
                    if (rh <= 1e-6 || d - rs - kGateMargin <= 0.0) {
                        ok_h = false;
                        break;
                    }
                    req_h = std::min(req_h, (d - rs - kGateMargin) / rh - 1e-4);
                }
            }
        }
        if (ok_h && req_h >= kHairScaleMin && req_h < other.scale - 1e-5) {
            other.scale = req_h;
            return true;
        }
        // 再试 non-skirt 回退到 <= 0.70 并适当收缩该裙链倍率（>= 1.0）
        const double h_try = std::min(other.scale, kHairScaleBackoff);
        double req_s = skirt.scale;
        bool ok_s = true;
        for (uint32_t i = other.first; i < other.n && ok_s; ++i) {
            const uint32_t i0 = i >= 2 ? i - 1 : 0;
            const double rh = rad_raw(other, i) * h_try;
            for (uint32_t j = skirt.first; j < skirt.n; ++j) {
                const uint32_t j0 = j >= 2 ? j - 1 : 0;
                const double d = seg_seg_dist(other.p[i0], other.p[i], skirt.p[j0], skirt.p[j]);
                const double rs_raw = rad_raw(skirt, j);
                if (d < rh + rs_raw * req_s + kGateMargin) {
                    if (rs_raw <= 1e-6 || d - rh - kGateMargin <= 0.0) {
                        ok_s = false;
                        break;
                    }
                    req_s = std::min(req_s, (d - rh - kGateMargin) / rs_raw - 1e-4);
                }
            }
        }
        if (ok_s && req_s >= kSkirtScaleMin && (h_try < other.scale - 1e-5 || req_s < skirt.scale - 1e-5)) {
            other.scale = h_try;
            skirt.scale = req_s;
            return true;
        }
        return false;
    };
    for (int pass = 0; pass < 64 && !locked; ++pass) {
        bool changed = false;
        for (size_t ai = 0; ai + 1 < ch.size(); ++ai) {
            for (size_t bi = ai + 1; bi < ch.size(); ++bi) {
                Info& a = ch[ai];
                Info& b = ch[bi];
                if ((a.group & b.coll) == 0 || (b.group & a.coll) == 0) continue;
                uint32_t ia = 0, jb = 0;
                bool bad = false;
                for (uint32_t i = a.first; i < a.n; ++i) {
                    const uint32_t i0 = i >= 2 ? i - 1 : 0;
                    for (uint32_t j = b.first; j < b.n; ++j) {
                        const uint32_t j0 = j >= 2 ? j - 1 : 0;
                        const double d = seg_seg_dist(a.p[i0], a.p[i], b.p[j0], b.p[j]);
                        if (d < rad(a, i) + rad(b, j) + kGateMargin) {
                            bad = true;
                            ia = std::max(ia, i);
                            jb = std::max(jb, j);
                        }
                    }
                }
                if (!bad) continue;
                changed = true;
                // 闭合裙环（已有 C5-C 弦面封缝）：若仅因裙胶囊膨胀引起静止贴近，优先回退成对倍率以保住外侧丝带/后发的 first_depth = 1
                if (a.cat == X9_SKIRT && b.cat != X9_SKIRT && in_closed_ring[ai] && try_backoff_skirt_pair(a, b)) continue;
                if (b.cat == X9_SKIRT && a.cat != X9_SKIRT && in_closed_ring[bi] && try_backoff_skirt_pair(b, a)) continue;
                const bool a_can = (ia + 1 <= max_first_depth(a.n)) && (ia + 1 < a.n);
                const bool b_can = (jb + 1 <= max_first_depth(b.n)) && (jb + 1 < b.n);
                if (a_can && b_can) {
                    // 优先抬高非裙摆侧；同属非裙或同属裙时抬高跳过比例更小的一侧
                    if (a.cat == X9_SKIRT && b.cat != X9_SKIRT) b.first = jb + 1;
                    else if (b.cat == X9_SKIRT && a.cat != X9_SKIRT) a.first = ia + 1;
                    else if (static_cast<double>(ia) / (a.n - 1) <= static_cast<double>(jb) / (b.n - 1)) a.first = ia + 1;
                    else b.first = jb + 1;
                } else if (a_can) {
                    a.first = ia + 1;
                } else if (b_can) {
                    b.first = jb + 1;
                } else if (a.cat == X9_SKIRT && b.cat != X9_SKIRT) {
                    if (!try_backoff_skirt_pair(a, b)) b.coll &= ~a.group;
                } else if (b.cat == X9_SKIRT && a.cat != X9_SKIRT) {
                    if (!try_backoff_skirt_pair(b, a)) a.coll &= ~b.group;
                } else if (a.cat == b.cat) {
                    // 同语义大类跨组静止重叠（如左/右飘带分处组 5/6）：仅断开彼此组位，保住双方对头发 / 裙摆的互撞
                    a.coll &= ~b.group;
                    b.coll &= ~a.group;
                } else {
                    // 跨类重叠：短链单方退群（严禁清长链对整个组的 target）
                    Info& victim = (a.n < b.n) ? a : b;
                    victim.group = 0;
                    victim.coll = 0;
                }
            }
        }
        if (!changed) break;
    }
    if (locked) {
        // 热更新锁定拓扑时仍允许对裙摆-发/飘带对做热倍率回退，避免放大半径后静止弹开
        for (size_t ai = 0; ai + 1 < ch.size(); ++ai) {
            for (size_t bi = ai + 1; bi < ch.size(); ++bi) {
                Info& a = ch[ai];
                Info& b = ch[bi];
                if ((a.group & b.coll) == 0 || (b.group & a.coll) == 0) continue;
                if (a.cat == X9_SKIRT && b.cat != X9_SKIRT) try_backoff_skirt_pair(a, b);
                else if (b.cat == X9_SKIRT && a.cat != X9_SKIRT) try_backoff_skirt_pair(b, a);
            }
        }
    }

    // 闭合裙环的静止内层门禁，防止原本静止就在外裙弦面深处（如内衬裙/内飘带）的非裙链在第 1 帧被 C5-C 弦面强推出外裙。
    if (!locked) {
        for (size_t ri = 0; ri < closed_ring_groups.size(); ++ri) {
            const uint32_t g = closed_ring_groups[ri];
            const std::vector<size_t>& mem = closed_ring_members[ri];
            for (Info& a : ch) {
                if (a.group == 0 || a.coll == 0 || a.group == g || (a.coll & g) == 0) continue;
                uint32_t deep_in = 0;
                bool any_in = false;
                for (uint32_t i = a.first; i < a.n; ++i) {
                    double sd = 0.0;
                    if (rest_chord_signed_dist(ch, mem, a.p[i], sd) && sd < -kInnerLayerDepth) {
                        any_in = true;
                        deep_in = i;
                    }
                }
                if (!any_in) continue;
                if (deep_in + 1u <= max_first_depth(a.n) && deep_in + 1u < a.n) a.first = deep_in + 1u;
                else a.coll &= ~g;
            }
        }
    }

    // 写入自动字段（只有最终仍可能参与互撞的链）并注入链级标志（C4 POST_P3_STATIC + C5 X9_SHELL_OUTWARD）
    bool any = false;
    std::vector<uint8_t> has_partner(ch.size(), 0);
    for (size_t ai = 0; ai + 1 < ch.size(); ++ai) {
        for (size_t bi = ai + 1; bi < ch.size(); ++bi) {
            if ((ch[ai].group & ch[bi].coll) != 0 && (ch[bi].group & ch[ai].coll) != 0) {
                has_partner[ai] = 1;
                has_partner[bi] = 1;
            }
        }
    }
    for (size_t idx = 0; idx < ch.size(); ++idx) {
        const Info& a = ch[idx];
        if (a.group == 0 || a.coll == 0) continue;
        std::vector<ExtFieldValue>& f = ec.chains[a.mi].auto_fields[8];
        f.assign(7, ExtFieldValue());
        auto put = [&](uint32_t fi, float v) {
            f[fi].present = true;
            f[fi].v[0] = v;
        };
        put(F_GROUP, static_cast<float>(a.group));
        put(F_COLL, static_cast<float>(a.coll));
        put(F_FIRST, static_cast<float>(a.first));
        put(F_SEG, 1.0f);
        put(F_SCALE, static_cast<float>(a.scale));
        any = true;
        if (!(build_flags & MIYURA_RIG_BUILD_NO_POST_P3_STATIC) && (has_partner[idx] || has_explicit) && a.cat != X9_SKIRT && a.mi < m.chain_flags.size()) {
            m.chain_flags[a.mi] |= MIYURA_CHAIN_FLAG_POST_P3_STATIC;
        }
    }
    if (!any) return;
    for (size_t ri = 0; ri < closed_ring_groups.size(); ++ri) {
        bool ring_active = has_explicit;
        for (size_t idx : closed_ring_members[ri])
            if (has_partner[idx]) ring_active = true;
        if (!ring_active || (build_flags & MIYURA_RIG_BUILD_NO_X9_SHELL)) continue;
        for (size_t idx : closed_ring_members[ri]) {
            const uint32_t mi = ch[idx].mi;
            if (mi < m.chain_flags.size()) m.chain_flags[mi] |= MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD;
        }
    }
    std::vector<ExtFieldValue>& iv = ec.auto_inst[8];
    iv.assign(7, ExtFieldValue());
    iv[F_ITER].present = true;
    iv[F_ITER].v[0] = kIterations;
    iv[F_STIFF].present = true;
    iv[F_STIFF].v[0] = kStiffness;
}

}  // namespace miyura_rig
