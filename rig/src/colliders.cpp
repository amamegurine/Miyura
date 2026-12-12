// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.5 碰撞体映射与按链选择，4.6 初始穿插预检。几何判定在 double 下按命中条件复现（只报告，不改物理）。
#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>

#include "rigmodel.h"

namespace miyura_rig {

namespace {

constexpr double kFitShrinkFloor = 0.65;  // 网格拟合体按链局部收缩的下限（拟合半径的倍数，对齐）

bool fail(Error& e, uint32_t code, int32_t idx) {
    e = Error();
    e.code = code;
    e.object_kind = OBJ_COLLIDER;
    e.object_index = idx;
    return false;
}

struct WP {  // 世界空间（权威空间静止姿态）的碰撞体
    uint32_t shape = 0;
    double A[3] = {}, B[3] = {}, n[3] = {}, r = 0.0;
    double R[9] = {};  // bone_a 旋转（行主序）
    double t[3] = {};
    double lo[3] = {}, hi[3] = {};
};

double dot3(const double* a, const double* b) { return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]); }

void xf(const float M[16], const float p[3], double o[3]) {
    for (int r = 0; r < 3; ++r)
        o[r] = (((static_cast<double>(M[4 * r]) * p[0]) + (static_cast<double>(M[4 * r + 1]) * p[1])) +
                (static_cast<double>(M[4 * r + 2]) * p[2])) +
               M[4 * r + 3];
}

WP make_wp(const Skeleton& sk, const Prim& p) {
    WP w;
    w.shape = p.shape;
    w.r = p.radius;
    const float* Ma = sk.bones[p.bone_a].rest;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) w.R[3 * r + c] = Ma[4 * r + c];
        w.t[r] = Ma[4 * r + 3];
    }
    xf(Ma, p.a, w.A);
    if (p.shape == MIYURA_RIG_SHAPE_CAPSULE || p.shape == MIYURA_RIG_SHAPE_ELLIPSOID) {
        xf(sk.bones[p.bone_b].rest, p.b, w.B);
    } else if (p.shape == MIYURA_RIG_SHAPE_PLANE) {
        for (int r = 0; r < 3; ++r)
            w.n[r] = ((w.R[3 * r] * p.b[0]) + (w.R[3 * r + 1] * p.b[1])) + (w.R[3 * r + 2] * p.b[2]);
    } else if (p.shape == MIYURA_RIG_SHAPE_BOX) {
        for (int k = 0; k < 3; ++k) {
            w.lo[k] = p.a[k];
            w.hi[k] = p.b[k];
        }
    }
    return w;
}

void sub3(const double* a, const double* b, double* o) {
    for (int k = 0; k < 3; ++k) o[k] = a[k] - b[k];
}

double seg_dist(const double* p, const double* A, const double* B, bool* degenerate = nullptr) {
    double d[3], u[3];
    sub3(p, A, d);
    sub3(B, A, u);
    double qu = dot3(u, u);
    double t = dot3(d, u);
    if (degenerate) *degenerate = false;
    if (t <= 0.0 || qu <= 1e-12) return std::sqrt(dot3(d, d));
    if (t >= qu) {
        double e[3];
        sub3(p, B, e);
        return std::sqrt(dot3(e, e));
    }
    double l = t / qu, r[3];
    for (int k = 0; k < 3; ++k) r[k] = d[k] - l * u[k];
    return std::sqrt(dot3(r, r));
}

// 节点 p 到碰撞体的“表面距离”（不含节点半径）；box 为带符号距离（盒内为负）
double surface_distance(const WP& w, const double* p) {
    double d[3];
    switch (w.shape) {
        case MIYURA_RIG_SHAPE_SPHERE:
            sub3(p, w.A, d);
            return std::sqrt(dot3(d, d)) - w.r;
        case MIYURA_RIG_SHAPE_CAPSULE:
            return seg_dist(p, w.A, w.B) - w.r;
        case MIYURA_RIG_SHAPE_PLANE:
            sub3(p, w.A, d);
            return dot3(d, w.n) - w.r;
        case MIYURA_RIG_SHAPE_ELLIPSOID: {
            double b[3], v1[3], v2[3];
            sub3(w.B, w.A, b);
            double L = std::sqrt(dot3(b, b));
            sub3(p, w.A, v1);
            sub3(p, w.B, v2);
            double a0 = std::sqrt((w.r * w.r) + ((0.5 * L) * (0.5 * L)));
            return ((std::sqrt(dot3(v1, v1)) + std::sqrt(dot3(v2, v2))) * 0.5) - a0;
        }
        default: {  // box（OBB）
            double dd[3], q[3];
            sub3(p, w.t, dd);
            for (int k = 0; k < 3; ++k) q[k] = ((w.R[k] * dd[0]) + (w.R[3 + k] * dd[1])) + (w.R[6 + k] * dd[2]);
            double m2 = 0, inside = DBL_MAX;
            bool out = false;
            for (int k = 0; k < 3; ++k) {
                double m = 0;
                if (q[k] < w.lo[k]) m = w.lo[k] - q[k];
                else if (q[k] > w.hi[k]) m = q[k] - w.hi[k];
                if (m > 0) out = true;
                m2 += m * m;
                inside = std::min(inside, std::min(q[k] - w.lo[k], w.hi[k] - q[k]));
            }
            return (out ? std::sqrt(m2) : -inside) - w.r;
        }
    }
}

// 的命中条件；返回穿插深度（> 0 表示命中）。R = 节点半径 + 碰撞体半径
double overlap_depth(const WP& w, const double* p, double rp) {
    const double eps = 1e-6, tau = 1e-30;
    const double R = rp + w.r;
    auto sphere = [&](const double* C) {
        double d[3];
        sub3(p, C, d);
        double q = dot3(d, d);
        return (q > eps && q < R * R) ? R - std::sqrt(q) : 0.0;
    };
    switch (w.shape) {
        case MIYURA_RIG_SHAPE_SPHERE: return sphere(w.A);
        case MIYURA_RIG_SHAPE_CAPSULE: {
            double d[3], u[3];
            sub3(p, w.A, d);
            sub3(w.B, w.A, u);
            double qu = dot3(u, u), t = dot3(d, u);
            if (t < 0.0 || qu <= eps) return sphere(w.A);
            if (t > qu) return sphere(w.B);
            double l = t / qu;
            double q = std::fabs(dot3(d, d) - (l * t));
            return (q > eps && q < R * R) ? R - std::sqrt(q) : 0.0;
        }
        case MIYURA_RIG_SHAPE_PLANE: {
            double d[3];
            sub3(p, w.A, d);
            double h = dot3(d, w.n) - R;
            return h < 0.0 ? -h : 0.0;
        }
        case MIYURA_RIG_SHAPE_ELLIPSOID: {
            double b[3], v1[3], v2[3];
            sub3(w.B, w.A, b);
            double L = std::sqrt(dot3(b, b));
            if (L <= eps) return sphere(w.A);
            if (R <= eps) return 0.0;
            double c = 0.5 * L, a2 = (R * R) + (c * c), a = std::sqrt(a2);
            sub3(p, w.A, v1);
            sub3(p, w.B, v2);
            double q1 = dot3(v1, v1), q2 = dot3(v2, v2);
            if (q1 <= eps || q2 <= eps) return 0.0;
            double s = std::sqrt(q1) + std::sqrt(q2);
            return s < 2.0 * a ? a - 0.5 * s : 0.0;
        }
        default: {
            double dd[3], q[3], m[3];
            sub3(p, w.t, dd);
            for (int k = 0; k < 3; ++k) q[k] = ((w.R[k] * dd[0]) + (w.R[3 + k] * dd[1])) + (w.R[6 + k] * dd[2]);
            bool out = false;
            for (int k = 0; k < 3; ++k) {
                m[k] = 0;
                if (q[k] < w.lo[k]) m[k] = w.lo[k] - q[k];
                else if (q[k] > w.hi[k]) m[k] = q[k] - w.hi[k];
                if (m[k] > 0) out = true;
            }
            if (out) {
                double s = std::sqrt(dot3(m, m));
                if (s >= R) return 0.0;
                if (s >= tau) return R - s;
            }
            double df = DBL_MAX;
            for (int k = 0; k < 3; ++k) df = std::min(df, std::min(q[k] - w.lo[k], w.hi[k] - q[k]));
            double pout = df + R;
            return pout > 0.0 ? pout : 0.0;
        }
    }
}

// 线段 (p0, p1) 与碰撞原语（仅球 / 胶囊 / 椭球，对应核心 Stage D segment.cpp）的静止穿插深度（> 0 表示命中）
double seg_seg_dist_d(const double p0[3], const double p1[3], const double q0[3], const double q1[3]) {
    double u[3], v[3], w[3];
    sub3(p1, p0, u);
    sub3(q1, q0, v);
    sub3(p0, q0, w);
    const double a = dot3(u, u), b = dot3(u, v), c = dot3(v, v), d = dot3(u, w), e = dot3(v, w);
    const double D = (a * c) - (b * b);
    double sN, sD = D, tN, tD = D;
    if (D < 1e-12) {
        sN = 0.0;
        sD = 1.0;
        tN = e;
        tD = c;
    } else {
        sN = (b * e) - (c * d);
        tN = (a * e) - (b * d);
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
        if ((-d + b) < 0.0) sN = 0.0;
        else if ((-d + b) > a) sN = sD;
        else {
            sN = -d + b;
            sD = a;
        }
    }
    const double sc = std::fabs(sN) < 1e-12 ? 0.0 : sN / sD;
    const double tc = std::fabs(tN) < 1e-12 ? 0.0 : tN / tD;
    double dp[3];
    for (int k = 0; k < 3; ++k) dp[k] = w[k] + (sc * u[k]) - (tc * v[k]);
    return std::sqrt(dot3(dp, dp));
}

double seg_overlap_depth(const WP& w, const double p0[3], const double p1[3], double rp) {
    const double eps = 1e-6;
    const double R = rp + w.r;
    if (w.shape == MIYURA_RIG_SHAPE_SPHERE) {
        double a[3], u[3];
        sub3(p1, p0, a);
        const double qa = dot3(a, a);
        double Q[3];
        if (qa <= eps) {
            for (int k = 0; k < 3; ++k) Q[k] = p1[k];
        } else {
            sub3(w.A, p0, u);
            const double t = std::min(1.0, std::max(0.0, dot3(u, a) / qa));
            for (int k = 0; k < 3; ++k) Q[k] = p0[k] + (t * a[k]);
        }
        return overlap_depth(w, Q, rp);
    }
    if (w.shape == MIYURA_RIG_SHAPE_CAPSULE) {
        double b[3];
        sub3(w.B, w.A, b);
        if (dot3(b, b) <= eps) {
            WP sp = w;
            sp.shape = MIYURA_RIG_SHAPE_SPHERE;
            return seg_overlap_depth(sp, p0, p1, rp);
        }
        const double dist = seg_seg_dist_d(p0, p1, w.A, w.B);
        const double q = dist * dist;
        return (q > eps && q < R * R) ? R - dist : 0.0;
    }
    if (w.shape == MIYURA_RIG_SHAPE_ELLIPSOID) {
        double b[3], a[3];
        sub3(w.B, w.A, b);
        const double qb = dot3(b, b);
        if (qb <= eps) {
            WP sp = w;
            sp.shape = MIYURA_RIG_SHAPE_SPHERE;
            return seg_overlap_depth(sp, p0, p1, rp);
        }
        if (R <= eps) return 0.0;
        sub3(p1, p0, a);
        const double qa = dot3(a, a);
        double Q[3];
        if (qa <= eps) {
            for (int k = 0; k < 3; ++k) Q[k] = p1[k];
        } else {
            const double Lf = std::sqrt(qb);
            double e[3], O[3], w0[3], w0p[3], ap[3];
            for (int k = 0; k < 3; ++k) {
                e[k] = b[k] / Lf;
                O[k] = 0.5 * (w.A[k] + w.B[k]);
                w0[k] = p0[k] - O[k];
            }
            const double c = 0.5 * Lf;
            const double beta = (R * R) / ((R * R) + (c * c));
            const double p_0 = dot3(w0, e), pa = dot3(a, e);
            for (int k = 0; k < 3; ++k) {
                w0p[k] = w0[k] - (p_0 * e[k]);
                ap[k] = a[k] - (pa * e[k]);
            }
            const double num = -(dot3(w0p, ap) + (beta * (p_0 * pa)));
            const double den = dot3(ap, ap) + (beta * (pa * pa));
            const double t = den >= 1e-30 ? std::min(1.0, std::max(0.0, num / den)) : 1.0;
            for (int k = 0; k < 3; ++k) Q[k] = p0[k] + (t * a[k]);
        }
        return overlap_depth(w, Q, rp);
    }
    return 0.0;
}

}  // namespace

bool convert_colliders(const HostConvention& conv, const Skeleton& sk, const MiyuraRigColliderPrim* in, uint32_t n,
                       std::vector<Prim>& out, Error& err) {
    if (n > 0 && !in) return fail(err, CODE_BAD_COLLIDER, -1);
    if (n > (1u << 20)) return fail(err, CODE_LIMIT_EXCEEDED, -1);
    const uint32_t nb = static_cast<uint32_t>(sk.bones.size());
    std::vector<Prim> v(n);
    for (uint32_t i = 0; i < n; ++i) {
        const MiyuraRigColliderPrim& s = in[i];
        const int32_t ii = static_cast<int32_t>(i);
        if (s.shape < 1 || s.shape > 5) return fail(err, CODE_BAD_COLLIDER, ii);
        if (s.bone_a >= nb) return fail(err, CODE_BAD_BONE_INDEX, ii);
        const bool two = s.shape == MIYURA_RIG_SHAPE_CAPSULE || s.shape == MIYURA_RIG_SHAPE_ELLIPSOID;
        if (two && s.bone_b >= nb) return fail(err, CODE_BAD_BONE_INDEX, ii);
        if (!(s.group <= 15 || s.group == MIYURA_RIG_GROUP_UNSPECIFIED) || s.ignore_mask > 0xFFFFu)
            return fail(err, CODE_BAD_COLLIDER, ii);
        if (!std::isfinite(s.radius) || s.radius < 0.0) return fail(err, CODE_BAD_COLLIDER, ii);
        for (int k = 0; k < 3; ++k)
            if (!std::isfinite(s.point_a[k]) || !std::isfinite(s.point_b[k])) return fail(err, CODE_NON_FINITE_INPUT, ii);
        Prim p;
        p.shape = s.shape;
        p.bone_a = s.bone_a;
        p.bone_b = two ? s.bone_b : kNoBone;
        p.group = s.group;
        p.mask = s.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : s.ignore_mask;
        p.source = s.source;
        p.radius = to_f32(s.radius * conv.unit_scale);
        double a[3], b[3];
        convert_local_d(conv, s.point_a, a);
        for (int k = 0; k < 3; ++k) p.a[k] = to_f32(a[k]);
        if (s.shape == MIYURA_RIG_SHAPE_SPHERE) {
            // point_b 不参与计算：保持 +0
        } else if (s.shape == MIYURA_RIG_SHAPE_PLANE) {
            double nrm[3];
            convert_dir_d(conv, s.point_b, nrm);
            double l = std::sqrt(dot3(nrm, nrm));
            if (!(l > 1e-12)) return fail(err, CODE_BAD_COLLIDER, ii);
            for (int k = 0; k < 3; ++k) p.b[k] = to_f32(nrm[k] / l);
        } else {
            convert_local_d(conv, s.point_b, b);
            if (s.shape == MIYURA_RIG_SHAPE_BOX) {
                for (int k = 0; k < 3; ++k) {
                    double lo = std::min(a[k], b[k]), hi = std::max(a[k], b[k]);
                    p.a[k] = to_f32(lo);
                    p.b[k] = to_f32(hi);
                }
            } else {
                for (int k = 0; k < 3; ++k) p.b[k] = to_f32(b[k]);
            }
        }
        v[i] = p;
    }
    out = std::move(v);
    return true;
}

static void resolve_chain_colliders(const Skeleton& sk, std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                                    const PresetSet& presets, const std::vector<std::vector<float>>& base_r,
                                    std::vector<ChainSel>& sel, std::vector<std::vector<float>>& radii, bool ignore_masks);

// 链锚点骨及其全部祖先骨（按骨下标置 1）；无锚点时全 0（不豁免）。PMX 混合拟合里沿用作者静态刚体掩码的拟合体，
// 常被作者设为挂件忽略其所挂身体部位（Bullet 靠关节限位兜底，本库没有限位），故沿用的掩码不剔除锚点祖先链上的拟合体。
static std::vector<char> anchor_lineage(const Skeleton& sk, const ChainTopo& c) {
    std::vector<char> on(sk.bones.size(), 0);
    if (c.anchor_bone < 0) return on;
    int32_t b = c.anchor_bone;
    for (size_t guard = 0; b >= 0 && static_cast<size_t>(b) < on.size() && !on[static_cast<size_t>(b)] && guard <= on.size();
         ++guard) {
        on[static_cast<size_t>(b)] = 1;
        b = sk.bones[static_cast<size_t>(b)].parent;
    }
    return on;
}

// 仅沿用原语且 bone_a 或（有效的）bone_b 在锚点祖先链上时豁免掩码；其他原语恒不豁免
static bool mask_exempt(const Prim& pr, const std::vector<char>& lineage) {
    if (!pr.pmx_filter_inherited) return false;
    if (pr.bone_a < lineage.size() && lineage[pr.bone_a]) return true;
    return pr.bone_b != kNoBone && pr.bone_b < lineage.size() && lineage[pr.bone_b] != 0;
}

std::vector<std::vector<float>> chain_sample_radii(const std::vector<ChainTopo>& chains, const PresetSet& presets) {
    std::vector<std::vector<float>> radii(chains.size());
    for (size_t i = 0; i < chains.size(); ++i) {
        const ChainTopo& c = chains[i];
        if (c.skip_reason != 0 || c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= presets.presets.size()) continue;
        const Preset& pr = presets.presets[static_cast<size_t>(c.preset_index)];
        sample_radii(pr, c.node_count, radii[i]);
        for (size_t k = 0; k < radii[i].size() && k < c.node_radius.size(); ++k)
            if (c.node_radius[k] >= 0.0f) radii[i][k] = c.node_radius[k];  // 宿主覆盖
        if (!c.node_radius_margin_expanded && pr.collision_margin > 0.0f)
            for (float& r : radii[i]) r = to_f32(static_cast<double>(r) + static_cast<double>(pr.collision_margin));
    }
    return radii;
}

static void mark_root_exit(const Skeleton& sk, const std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                           const PresetSet& presets, const std::vector<std::vector<float>>& radii, const BodyFrame* frame,
                           std::vector<ChainSel>& sel);

void select_colliders(const Skeleton& sk, std::vector<ChainTopo>& chains, std::vector<Prim>& prims, uint32_t flags,
                      const PresetSet& presets, std::vector<ChainSel>& out, const BodyFrame* frame) {
    out.assign(chains.size(), ChainSel());
    std::vector<std::vector<float>> base_r(chains.size());
    for (size_t ci = 0; ci < chains.size(); ++ci) {  // Step 0：幂等基线恢复与原始半径分离
        ChainTopo& c = chains[ci];
        if (!c.node_radius_margin_expanded && !c.node_radius_derived && c.node_radius_raw.size() != c.node_radius.size())
            c.node_radius_raw = c.node_radius;
        c.node_radius = c.node_radius_raw;
        c.node_radius_margin_expanded = false;
        c.node_radius_derived = false;
        if (!c.collision_enabled || c.skip_reason != 0 || c.preset_index < 0 ||
            static_cast<size_t>(c.preset_index) >= presets.presets.size())
            continue;
        const Preset& pr = presets.presets[static_cast<size_t>(c.preset_index)];
        std::vector<float> curve_r;
        sample_radii(pr, c.node_count, curve_r);
        base_r[ci].resize(curve_r.size());
        for (size_t k = 0; k < curve_r.size(); ++k)
            base_r[ci][k] = (k < c.node_radius_raw.size() && c.node_radius_raw[k] >= 0.0f) ? c.node_radius_raw[k] : curve_r[k];
        if (!(pr.collision_margin > 0.0f)) continue;
        if (c.node_radius.empty()) c.node_radius.assign(c.node_count, -1.0f);
        for (size_t k = 0; k < c.node_radius.size() && k < base_r[ci].size(); ++k)
            c.node_radius[k] = to_f32(static_cast<double>(base_r[ci][k]) + static_cast<double>(pr.collision_margin));
        c.node_radius_margin_expanded = true;
    }
    std::vector<WP> wps;
    for (const Prim& p : prims) wps.push_back(make_wp(sk, p));
    for (size_t ci = 0; ci < chains.size(); ++ci) {
        const ChainTopo& c = chains[ci];
        ChainSel& cs = out[ci];
        std::vector<Vec3f> P = chain_node_positions(sk, c, false);
        std::set<uint32_t> own(c.bones.begin(), c.bones.end());
        cs.entries.resize(prims.size());
        if (!c.collision_enabled) {  // 单链关闭碰撞：全部标 DROP_DISABLED，不触发 empty_after_filter
            for (uint32_t i = 0; i < prims.size(); ++i) {
                SelEntry& e = cs.entries[i];
                e.collider = i;
                double best = DBL_MAX;
                for (size_t k = 1; k < P.size(); ++k) {
                    double p[3] = {P[k][0], P[k][1], P[k][2]};
                    best = std::min(best, surface_distance(wps[i], p));
                }
                e.distance = best == DBL_MAX ? FLT_MAX : static_cast<float>(best);
                e.status = MIYURA_RIG_SEL_DROP_DISABLED;
            }
            cs.kept = 0;
            cs.dropped[MIYURA_RIG_SEL_DROP_DISABLED] = static_cast<uint32_t>(prims.size());
            cs.empty_after_filter = false;
            continue;
        }
        std::vector<uint32_t> survivors;
        const std::vector<char> lineage = anchor_lineage(sk, c);
        for (uint32_t i = 0; i < prims.size(); ++i) {
            const Prim& pr = prims[i];
            SelEntry& e = cs.entries[i];
            e.collider = i;
            double best = DBL_MAX;
            for (size_t k = 1; k < P.size(); ++k) {
                double p[3] = {P[k][0], P[k][1], P[k][2]};
                best = std::min(best, surface_distance(wps[i], p));
            }
            e.distance = best == DBL_MAX ? FLT_MAX : static_cast<float>(best);
            e.status = MIYURA_RIG_SEL_KEPT;
            const bool chain_filtered = c.filter_group != MIYURA_RIG_GROUP_UNSPECIFIED;
            if (!(flags & MIYURA_RIG_SELECT_IGNORE_MASKS) && !mask_exempt(pr, lineage)) {
                if (chain_filtered && pr.group <= 15 && ((c.filter_mask >> pr.group) & 1u)) e.status = MIYURA_RIG_SEL_DROP_MASK;
                else if ((flags & MIYURA_RIG_SELECT_BIDIRECTIONAL) && chain_filtered && c.filter_group <= 15 &&
                         pr.group <= 15 && ((pr.mask >> c.filter_group) & 1u))
                    e.status = MIYURA_RIG_SEL_DROP_MASK;
            }
            if (e.status == MIYURA_RIG_SEL_KEPT && !(flags & MIYURA_RIG_SELECT_KEEP_OWN_BONES)) {
                if (own.count(pr.bone_a) || (pr.bone_b != kNoBone && own.count(pr.bone_b))) e.status = MIYURA_RIG_SEL_DROP_OWN_BONE;
            }
            if (e.status == MIYURA_RIG_SEL_KEPT && (flags & MIYURA_RIG_SELECT_EXCLUDE_ANCHOR) && c.anchor_bone >= 0) {
                uint32_t a = static_cast<uint32_t>(c.anchor_bone);
                if (pr.bone_a == a || (pr.bone_b != kNoBone && pr.bone_b == a)) e.status = MIYURA_RIG_SEL_DROP_ANCHOR;
            }
            if (e.status == MIYURA_RIG_SEL_KEPT) survivors.push_back(i);
        }
        cs.empty_after_filter = !prims.empty() && survivors.empty();
        if (survivors.size() > kMaxCollidersPerChain) {
            std::vector<uint32_t> order = survivors;
            std::stable_sort(order.begin(), order.end(), [&](uint32_t x, uint32_t y) {
                return cs.entries[x].distance < cs.entries[y].distance;  // 稳定：平局保持原语下标升序
            });
            for (size_t k = kMaxCollidersPerChain; k < order.size(); ++k) cs.entries[order[k]].status = MIYURA_RIG_SEL_DROP_TRUNCATED;
        }
        for (const SelEntry& e : cs.entries) {
            if (e.status == MIYURA_RIG_SEL_KEPT) ++cs.kept;
            else ++cs.dropped[e.status];
        }
    }
    std::vector<std::vector<float>> radii = chain_sample_radii(chains, presets);
    resolve_chain_colliders(sk, chains, prims, presets, base_r, out, radii, (flags & MIYURA_RIG_SELECT_IGNORE_MASKS) != 0u);
    mark_root_exit(sk, chains, prims, presets, radii, frame, out);  // ROOT_EXIT 候选（含闭合裙环 改造）
}

// 闭合裙环判定（的纯几何部分，与 collect_skirt_rings 统一分环）：>= 4 链，中段节点绕体型向上轴的方位最大缝隙 <= 140°
static std::vector<uint8_t> closed_skirt_ring_members(const Skeleton& sk, const std::vector<ChainTopo>& chains,
                                                      const PresetSet& presets, const BodyFrame* frame) {
    std::vector<uint8_t> in_ring(chains.size(), 0);
    double ax[3] = {0.0, 1.0, 0.0};
    if (frame && frame->valid)
        for (int k = 0; k < 3; ++k) ax[k] = frame->ey[k];
    constexpr double kPi = 3.14159265358979323846;
    const double ref[3] = {std::fabs(ax[0]) < 0.9 ? 1.0 : 0.0, 0.0, std::fabs(ax[0]) < 0.9 ? 0.0 : 1.0};
    double u[3] = {(ax[1] * ref[2]) - (ax[2] * ref[1]), (ax[2] * ref[0]) - (ax[0] * ref[2]), (ax[0] * ref[1]) - (ax[1] * ref[0])};
    const double lu = std::sqrt(dot3(u, u));
    if (!(lu > 1e-8)) return in_ring;
    for (int k = 0; k < 3; ++k) u[k] /= lu;
    const double v[3] = {(ax[1] * u[2]) - (ax[2] * u[1]), (ax[2] * u[0]) - (ax[0] * u[2]), (ax[0] * u[1]) - (ax[1] * u[0])};
    for (const std::vector<uint32_t>& ring : collect_skirt_rings(sk, chains, presets, "skirt", frame, false)) {
        if (ring.size() < 4u) continue;
        std::vector<std::array<double, 3>> mids;
        for (uint32_t ci : ring) {
            const std::vector<Vec3f> P = chain_node_positions(sk, chains[ci], false);
            if (P.size() < 2) continue;
            const size_t m = std::min(std::max<size_t>(1u, P.size() / 2u), P.size() - 1u);
            mids.push_back({static_cast<double>(P[m][0]), static_cast<double>(P[m][1]), static_cast<double>(P[m][2])});
        }
        if (mids.size() < 4u) continue;
        double cm[3] = {0.0, 0.0, 0.0};
        for (const auto& q : mids)
            for (int k = 0; k < 3; ++k) cm[k] += q[k];
        for (int k = 0; k < 3; ++k) cm[k] /= static_cast<double>(mids.size());
        std::vector<double> angs;
        for (const auto& q : mids) {
            double d[3] = {q[0] - cm[0], q[1] - cm[1], q[2] - cm[2]};
            const double h = dot3(d, ax);
            for (int k = 0; k < 3; ++k) d[k] -= h * ax[k];
            if (!(std::sqrt(dot3(d, d)) > 1e-4)) continue;
            angs.push_back(std::atan2(dot3(d, v), dot3(d, u)));
        }
        if (angs.size() < 4u) continue;
        std::sort(angs.begin(), angs.end());
        double max_gap = (2.0 * kPi) - (angs.back() - angs.front());
        for (size_t t = 0; t + 1 < angs.size(); ++t) max_gap = std::max(max_gap, angs[t + 1] - angs[t]);
        if (max_gap <= 140.0 * kPi / 180.0)
            for (uint32_t ci : ring) in_ring[ci] = 1;
    }
    return in_ring;
}

static void mark_root_exit(const Skeleton& sk, const std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                           const PresetSet& presets, const std::vector<std::vector<float>>& radii, const BodyFrame* frame,
                           std::vector<ChainSel>& sel) {
    const std::vector<uint8_t> in_ring = closed_skirt_ring_members(sk, chains, presets, frame);
    std::vector<WP> wps;
    wps.reserve(prims.size());
    for (const Prim& p : prims) wps.push_back(make_wp(sk, p));
    for (size_t ci = 0; ci < chains.size() && ci < sel.size() && ci < radii.size(); ++ci) {
        const ChainTopo& c = chains[ci];
        if (!c.collision_enabled || c.skip_reason != 0 || c.preset_index < 0 ||
            static_cast<size_t>(c.preset_index) >= presets.presets.size() || radii[ci].size() < 2)
            continue;
        if (presets.presets[static_cast<size_t>(c.preset_index)].chain.collision_mode != 2u) continue;  // 仅 start_i == 1
        if (!presets.presets[static_cast<size_t>(c.preset_index)].auto_root_exit) continue;  // 预设关闭
        const std::vector<Vec3f> P = chain_node_positions(sk, c, false);
        if (P.size() < 2) continue;
        const double p0[3] = {P[0][0], P[0][1], P[0][2]};
        const double p1[3] = {P[1][0], P[1][1], P[1][2]};
        const double r1 = static_cast<double>(radii[ci][1]);
        for (SelEntry& e : sel[ci].entries) {
            if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size()) continue;
            const uint32_t shp = prims[e.collider].shape;
            if (shp != MIYURA_RIG_SHAPE_SPHERE && shp != MIYURA_RIG_SHAPE_CAPSULE && shp != MIYURA_RIG_SHAPE_ELLIPSOID &&
                shp != MIYURA_RIG_SHAPE_BOX)
                continue;  // 平面（及未知形状）从不触发
            if (e.min_node > 1u) continue;
            WP w = wps[e.collider];
            if (e.radius_override >= 0.0f) w.r = e.radius_override;
            if (!(overlap_depth(w, p0, r1) > 0.0)) continue;  // 根点 p0 在体内（core inside(p0, c, R)，R = r_1 + r_c）
            if (overlap_depth(w, p1, r1) > 0.0) continue;     // 首游离点已嵌入：不置位
            if (e.min_node == 1u) {
                e.root_exit = 1;  // (A)
            } else if (in_ring[ci] && seg_overlap_depth(w, p0, p1, r1) > 0.0) {
                e.min_node = 1u;  // (B) 闭合裙环：根段间隙 < 0；记 2 = 由 0 抬到 1，关闭自动 ROOT_EXIT 时 builder 还原为 0（不出裸 min_node = 1）
                e.root_exit = 2;
            }
        }
    }
}

// 作者刚体掩码首个放行该碰撞体组的链骨序号（骨 i 的刚体 = 节点 i -> i+1 一段）；链内掩码一致时为 0
// 沿用原语在锚点祖先链上或置 IGNORE_MASKS 时返回 0，交由 Step 1 几何静姿预检统一求 min_node
// （避免被豁免的祖先拟合体在全节点屏蔽该组的混合链上被 k >= P.size 误标 DROP_PREFLIGHT）；其他原语逐位不变
static uint32_t mask_first_node(const ChainTopo& c, const Prim& pr, const std::vector<char>& lineage, bool ignore_masks) {
    if (pr.group > 15) return 0;
    if (pr.pmx_filter_inherited && (ignore_masks || mask_exempt(pr, lineage))) return 0;
    uint32_t k = 0;
    while (k < c.node_filter_mask.size() && ((c.node_filter_mask[k] >> pr.group) & 1u)) ++k;
    return k;
}

bool point_overlaps_prim(const Skeleton& sk, const Prim& pr, const double p[3], double rp) {
    return overlap_depth(make_wp(sk, pr), p, rp) > 0.0;
}

static void resolve_chain_colliders(const Skeleton& sk, std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                                    const PresetSet& presets, const std::vector<std::vector<float>>& base_r,
                                    std::vector<ChainSel>& sel, std::vector<std::vector<float>>& radii, bool ignore_masks) {
    constexpr double kClear = 1e-3, kFloor = 0.004, kRootGap = 0.005;
    constexpr double kMeshFitNodeFloorRatio = 0.65;  // MESH_FIT 节点半径受保护保底比例（与 kFitShrinkFloor = 0.65 对称）
    // 预建完整半径与下限半径（0.65x）两份只读 WP，全程不修改共享 Prim::radius
    std::vector<WP> wps_full, wps_floor;
    wps_full.reserve(prims.size());
    wps_floor.reserve(prims.size());
    for (const Prim& p : prims) {
        Prim pf = p;
        if (pf.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT && pf.fit_radius >= 0.0f) pf.radius = pf.fit_radius;
        wps_full.push_back(make_wp(sk, pf));
        Prim pl = p;
        if (pl.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT && pl.fit_radius >= 0.0f)
            pl.radius = to_f32(kFitShrinkFloor * static_cast<double>(pl.fit_radius));
        wps_floor.push_back(make_wp(sk, pl));
    }
    for (size_t ci = 0; ci < chains.size() && ci < sel.size() && ci < radii.size(); ++ci) {
        ChainTopo& c = chains[ci];
        if (!c.collision_enabled || radii[ci].empty()) continue;
        const std::vector<Vec3f> P = chain_node_positions(sk, c, false);
        const std::vector<char> lineage = anchor_lineage(sk, c);
        const uint32_t cm = (c.preset_index >= 0 && static_cast<size_t>(c.preset_index) < presets.presets.size())
                                ? presets.presets[static_cast<size_t>(c.preset_index)].chain.collision_mode
                                : 2u;
        const uint32_t seg_start = (cm == 1u) ? 2u : 1u;

        // Step 1：按链求 min_node（深埋前缀跳过）
        bool has_kept_mf = false;
        for (SelEntry& e : sel[ci].entries) {
            if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size()) continue;
            const Prim& pr = prims[e.collider];
            const bool is_mf = (pr.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT && pr.fit_radius >= 0.0f);
            uint32_t k = mask_first_node(c, pr, lineage, ignore_masks);
            for (; k < P.size() && k < radii[ci].size(); ++k) {
                const double p[3] = {P[k][0], P[k][1], P[k][2]};
                const double rk = k == 0 ? static_cast<double>(radii[ci][0]) + kRootGap : kFloor;
                const WP& w_use = (is_mf && k >= 1u) ? wps_floor[e.collider] : wps_full[e.collider];
                if (overlap_depth(w_use, p, rk) > 0.0) continue;
                if (cm != 0u && k + 1u < P.size() && k + 1u >= seg_start) {
                    const double pn[3] = {P[k + 1u][0], P[k + 1u][1], P[k + 1u][2]};
                    if (seg_overlap_depth(w_use, p, pn, kFloor) > 0.0) continue;
                }
                break;
            }
            if (k >= P.size() || k >= radii[ci].size() || k > 255u) {
                e.status = MIYURA_RIG_SEL_DROP_PREFLIGHT;
                --sel[ci].kept;
                ++sel[ci].dropped[MIYURA_RIG_SEL_DROP_PREFLIGHT];
                continue;
            }
            e.min_node = k;
            if (is_mf) has_kept_mf = true;
        }

        // Step 2：按链局部节点半径消解（非 MESH_FIT 保持既有路径逐位不变；MESH_FIT 对完整 fit_radius 先退 collision_margin 再缩至 kFloor）
        const bool has_orig_nr = !c.node_radius.empty();
        if (!has_kept_mf) {
            if (has_orig_nr) {
                for (size_t k = 1; k < P.size() && k < c.node_radius.size() && k < radii[ci].size(); ++k) {
                    if (!(c.node_radius[k] >= 0.0f)) continue;
                    double r = static_cast<double>(c.node_radius[k]);
                    if (!(r > kFloor)) continue;
                    const double p[3] = {P[k][0], P[k][1], P[k][2]};
                    const double pp[3] = {P[k - 1][0], P[k - 1][1], P[k - 1][2]};
                    for (const SelEntry& e : sel[ci].entries) {
                        if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size()) continue;
                        const bool chk_pt = k >= e.min_node;
                        const bool chk_seg = (cm != 0u) && (k >= seg_start) && ((k - 1) >= e.min_node);
                        if (!chk_pt && !chk_seg) continue;
                        auto hits = [&](double rad) {
                            if (chk_pt && overlap_depth(wps_full[e.collider], p, rad) > 0.0) return true;
                            if (chk_seg && seg_overlap_depth(wps_full[e.collider], pp, p, rad) > 0.0) return true;
                            return false;
                        };
                        if (!hits(r)) continue;
                        double lo = kFloor, hi = r;
                        if (hits(lo)) {
                            r = kFloor;
                        } else {
                            for (int it = 0; it < 24; ++it) {
                                const double mid = 0.5 * (lo + hi);
                                if (hits(mid)) hi = mid;
                                else lo = mid;
                            }
                            r = std::max(kFloor, lo - kClear);
                        }
                    }
                    c.node_radius[k] = to_f32(r);
                    radii[ci][k] = c.node_radius[k];
                }
            }
        } else {
            std::vector<float> next_r = radii[ci];
            bool any_modified = false;
            for (size_t k = 1; k < P.size() && k < radii[ci].size(); ++k) {
                double r = static_cast<double>(radii[ci][k]);
                const double r_start = r;
                const double base = (ci < base_r.size() && k < base_r[ci].size()) ? static_cast<double>(base_r[ci][k]) : r;
                const double core = (k < c.node_radius_core.size() && c.node_radius_core[k] >= 0.0f)
                                        ? std::min(base, static_cast<double>(c.node_radius_core[k]))
                                        : base;  // H1 链锚定 q50 核心截面；非 H1 链 core = base，逐位不变
                const double r_floor = std::min(core, std::max(kFloor, kMeshFitNodeFloorRatio * core));
                const double p[3] = {P[k][0], P[k][1], P[k][2]};
                const double pp[3] = {P[k - 1][0], P[k - 1][1], P[k - 1][2]};
                for (const SelEntry& e : sel[ci].entries) {
                    if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size()) continue;
                    const bool chk_pt = k >= e.min_node;
                    const bool chk_seg = (cm != 0u) && (k >= seg_start) && ((k - 1) >= e.min_node);
                    if (!chk_pt && !chk_seg) continue;
                    const Prim& pr = prims[e.collider];
                    const bool is_mf = (pr.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT && pr.fit_radius >= 0.0f);
                    auto hits_full = [&](double rad) {
                        if (chk_pt && overlap_depth(wps_full[e.collider], p, rad) > 0.0) return true;
                        if (chk_seg && seg_overlap_depth(wps_full[e.collider], pp, p, rad) > 0.0) return true;
                        return false;
                    };
                    if (!is_mf) {
                        if (!(has_orig_nr && k < c.node_radius.size() && c.node_radius[k] >= 0.0f)) continue;
                        if (!(r > kFloor) || !hits_full(r)) continue;
                        double lo = kFloor, hi = r;
                        if (hits_full(lo)) {
                            r = kFloor;
                        } else {
                            for (int it = 0; it < 24; ++it) {
                                const double mid = 0.5 * (lo + hi);
                                if (hits_full(mid)) hi = mid;
                                else lo = mid;
                            }
                            r = std::max(kFloor, lo - kClear);
                        }
                        continue;
                    }
                    // 阶段 ①：回退 collision_margin（仅在 base 之上必要回退，不动 base_r）
                    if (r > base && hits_full(r)) {
                        if (!hits_full(base)) {
                            double lo = base, hi = r;
                            for (int it = 0; it < 24; ++it) {
                                const double mid = 0.5 * (lo + hi);
                                if (hits_full(mid)) hi = mid;
                                else lo = mid;
                            }
                            r = std::max(base, lo - kClear);
                        } else {
                            r = base;
                        }
                    }
                    // 阶段 ②：受保护节点半径收缩至比例保底 r_floor（不再压到 4 mm，剩余压入交 Step 3 按链局部缩容）
                    if (r > r_floor && hits_full(r)) {
                        if (hits_full(r_floor)) {
                            r = r_floor;
                        } else {
                            double lo = r_floor, hi = r;
                            for (int it = 0; it < 24; ++it) {
                                const double mid = 0.5 * (lo + hi);
                                if (hits_full(mid)) hi = mid;
                                else lo = mid;
                            }
                            r = std::max(r_floor, lo - kClear);
                        }
                    }
                }
                if (r != r_start) {
                    next_r[k] = to_f32(r);
                    any_modified = true;
                }
            }
            if (any_modified) {
                if (c.node_radius.size() != c.node_count) c.node_radius = radii[ci];
                for (size_t k = 1; k < P.size() && k < next_r.size() && k < c.node_radius.size(); ++k) {
                    c.node_radius[k] = next_r[k];
                    radii[ci][k] = next_r[k];
                }
                c.node_radius_margin_expanded = true;
                c.node_radius_derived = true;
            }
        }

        // Step 3（Stage ③）：按链局部拟合体缩容（写 SelEntry::radius_override，禁止改全局 Prim）
        bool need_stage4 = false;
        if (has_kept_mf) {
            for (SelEntry& e : sel[ci].entries) {
                if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size()) continue;
                const Prim& pr = prims[e.collider];
                if (pr.source != MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT || !(pr.fit_radius >= 0.0f)) continue;
                const double floor_r = kFitShrinkFloor * static_cast<double>(pr.fit_radius);
                double need = static_cast<double>(pr.fit_radius);
                const WP& w_full = wps_full[e.collider];
                const WP& w_floor = wps_floor[e.collider];
                for (size_t k = std::max<uint32_t>(1u, e.min_node); k < P.size() && k < radii[ci].size(); ++k) {
                    const double p[3] = {P[k][0], P[k][1], P[k][2]};
                    const double d_pt = overlap_depth(w_full, p, radii[ci][k]);
                    double d_seg = 0.0;
                    const bool chk_seg = (cm != 0u) && (k >= seg_start) && ((k - 1u) >= e.min_node);
                    if (chk_seg) {
                        const double pp[3] = {P[k - 1][0], P[k - 1][1], P[k - 1][2]};
                        d_seg = seg_overlap_depth(w_full, pp, p, radii[ci][k]);
                    }
                    const double d = std::max(d_pt, d_seg);
                    if (d <= 0.0) continue;
                    const double req = static_cast<double>(pr.fit_radius) - d - kClear;
                    if (req < floor_r) {
                        // 识别 Regime 4a（仅因 r_floor 保底略超 0.65x 缩容空间）与真深埋节点（0.65x 内核里仍不可解）
                        const double d_pt_min = overlap_depth(w_floor, p, kFloor);
                        double d_seg_min = 0.0;
                        if (chk_seg) {
                            const double pp[3] = {P[k - 1][0], P[k - 1][1], P[k - 1][2]};
                            d_seg_min = seg_overlap_depth(w_floor, pp, p, kFloor);
                        }
                        if (std::max(d_pt_min, d_seg_min) <= 0.0) {
                            need = std::min(need, floor_r);
                            need_stage4 = true;
                        }
                        continue;
                    }
                    need = std::min(need, req);
                }
                if (need < static_cast<double>(pr.fit_radius)) e.radius_override = to_f32(need);
            }
        }

        // Stage ④：仅当 Regime 4a 触发时，对写了 radius_override 的 MESH_FIT 原语在 [kFloor, r] 上做最小二分残差精裁
        if (need_stage4) {
            std::vector<float> next_r4 = radii[ci];
            bool any_s4 = false;
            for (size_t k = 1; k < P.size() && k < radii[ci].size(); ++k) {
                double r = static_cast<double>(radii[ci][k]);
                const double r_start = r;
                if (!(r > kFloor)) continue;
                const double p[3] = {P[k][0], P[k][1], P[k][2]};
                const double pp[3] = {P[k - 1][0], P[k - 1][1], P[k - 1][2]};
                for (const SelEntry& e : sel[ci].entries) {
                    if (e.status != MIYURA_RIG_SEL_KEPT || e.collider >= prims.size() || !(e.radius_override >= 0.0f))
                        continue;
                    const Prim& pr = prims[e.collider];
                    if (pr.source != MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT || !(pr.fit_radius >= 0.0f)) continue;
                    const bool chk_pt = k >= e.min_node;
                    const bool chk_seg = (cm != 0u) && (k >= seg_start) && ((k - 1u) >= e.min_node);
                    if (!chk_pt && !chk_seg) continue;
                    WP w_eff = wps_full[e.collider];
                    w_eff.r = e.radius_override;
                    auto hits_eff = [&](double rad) {
                        if (chk_pt && overlap_depth(w_eff, p, rad) > 0.0) return true;
                        if (chk_seg && seg_overlap_depth(w_eff, pp, p, rad) > 0.0) return true;
                        return false;
                    };
                    if (!(r > kFloor) || !hits_eff(r)) continue;
                    if (hits_eff(kFloor)) {
                        r = kFloor;
                    } else {
                        double lo = kFloor, hi = r;
                        for (int it = 0; it < 24; ++it) {
                            const double mid = 0.5 * (lo + hi);
                            if (hits_eff(mid)) hi = mid;
                            else lo = mid;
                        }
                        r = std::max(kFloor, lo - kClear);
                    }
                }
                if (r != r_start) {
                    next_r4[k] = to_f32(r);
                    any_s4 = true;
                }
            }
            if (any_s4) {
                if (c.node_radius.size() != c.node_count) c.node_radius = radii[ci];
                for (size_t k = 1; k < P.size() && k < next_r4.size() && k < c.node_radius.size(); ++k) {
                    c.node_radius[k] = next_r4[k];
                    radii[ci][k] = next_r4[k];
                }
                c.node_radius_margin_expanded = true;
                c.node_radius_derived = true;
            }
        }
    }
}

void run_preflight(const Skeleton& sk, const std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                   const std::vector<std::vector<float>>& radii, bool auto_exclude, std::vector<ChainSel>& sel,
                   std::vector<PreEntry>& out) {
    out.clear();
    std::vector<WP> wps;
    for (const Prim& p : prims) wps.push_back(make_wp(sk, p));
    for (size_t ci = 0; ci < chains.size() && ci < sel.size(); ++ci) {
        if (!chains[ci].collision_enabled || ci >= radii.size() || radii[ci].empty()) continue;
        std::vector<Vec3f> P = chain_node_positions(sk, chains[ci], false);
        std::set<uint32_t> hit;
        for (size_t k = 1; k < P.size() && k < radii[ci].size(); ++k) {
            double p[3] = {P[k][0], P[k][1], P[k][2]};
            for (const SelEntry& e : sel[ci].entries) {
                if (e.status != MIYURA_RIG_SEL_KEPT || k < e.min_node) continue;
                WP w = wps[e.collider];
                if (e.radius_override >= 0.0f) w.r = e.radius_override;
                double d = overlap_depth(w, p, radii[ci][k]);
                if (d > 0.0) {
                    out.push_back({static_cast<uint32_t>(ci), static_cast<uint32_t>(k), e.collider, static_cast<float>(d)});
                    hit.insert(e.collider);
                }
            }
        }
        if (auto_exclude)
            for (SelEntry& e : sel[ci].entries)
                if (e.status == MIYURA_RIG_SEL_KEPT && hit.count(e.collider)) {
                    e.status = MIYURA_RIG_SEL_DROP_PREFLIGHT;
                    --sel[ci].kept;
                    ++sel[ci].dropped[MIYURA_RIG_SEL_DROP_PREFLIGHT];
                }
    }
}

}  // namespace miyura_rig
