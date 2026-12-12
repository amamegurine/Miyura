// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 蒙皮网格拟合身体碰撞体。确定性：只用比较、排序、加减乘除与 std::sqrt（IEEE 正确舍入）；
// 每骨的统计量全部取自排序后的数组（分位数 / 极值），不做跨顶点的浮点累加，所以结果与顶点输入顺序无关（逐位一致）。
#include "mesh_fit.h"
#include "hostin_x24.h"

#include <algorithm>
#include <cmath>

#include "hostconv.h"

namespace miyura_rig {

namespace {

double dot3(const double a[3], const double b[3]) { return ((a[0] * b[0]) + (a[1] * b[1])) + (a[2] * b[2]); }

// 修剪下标：floor(q * (n - 1))
size_t trim_index(double q, size_t n) { return static_cast<size_t>(std::floor(q * static_cast<double>(n - 1))); }

// 最近秩分位数：下标 ceil(q * n) - 1，夹到 [0, n-1]
size_t rank_index(double q, size_t n) {
    const double c = std::ceil(q * static_cast<double>(n));
    if (!(c >= 1.0)) return 0;
    const size_t k = static_cast<size_t>(c) - 1;
    return k < n ? k : n - 1;
}

// 收集骨骼 b 的直接 BODY_MAJOR 后代（容忍中间 0 顶点 NONPHYSICAL 透传骨；遇 BODY_MINOR / SECONDARY 停止）
void collect_major_children(const Skeleton& sk, const BoneClassification& bc, uint32_t b, std::vector<uint32_t>& out) {
    for (uint32_t c : sk.children[b]) {
        if (c >= bc.cls.size()) continue;
        if (bc.cls[c] == BONE_CLASS_BODY_MAJOR) {
            out.push_back(c);
        } else if (bc.cls[c] == BONE_CLASS_NONPHYSICAL) {
            collect_major_children(sk, bc, c, out);
        }
    }
}

// 沿 parent 向上跳过 NONPHYSICAL 透传骨，返回首个 BODY_MAJOR 祖先下标（遇 BODY_MINOR / SECONDARY / 根返回 -1）
int32_t find_major_parent(const Skeleton& sk, const BoneClassification& bc, uint32_t b) {
    int32_t p = sk.bones[b].parent;
    while (p >= 0 && static_cast<size_t>(p) < bc.cls.size()) {
        const uint8_t c = bc.cls[static_cast<size_t>(p)];
        if (c == BONE_CLASS_BODY_MAJOR) return p;
        if (c == BONE_CLASS_NONPHYSICAL) {
            p = sk.bones[static_cast<size_t>(p)].parent;
            continue;
        }
        return -1;
    }
    return -1;
}

void rotate_to_local_unit(const Bone& bone, const double vw[3], double out[3]) {
    for (int j = 0; j < 3; ++j)
        out[j] = ((static_cast<double>(bone.rest[j]) * vw[0]) + (static_cast<double>(bone.rest[4 + j]) * vw[1])) +
                 (static_cast<double>(bone.rest[8 + j]) * vw[2]);
    const double lh = std::sqrt(dot3(out, out));
    if (lh > kMinSegmentLength) {
        for (int j = 0; j < 3; ++j) out[j] /= lh;
    } else {
        out[0] = 0.0;
        out[1] = 1.0;
        out[2] = 0.0;
    }
}

struct AxisFit {
    double u_lo = 0.0, u_hi = 0.0, cx = 0.0, cy = 0.0, r = 0.0;
};

// 沿给定正交基 (hh, e1, e2) 对局部相对坐标 rl[0..n-1] 拟合修剪极值居中范围与分位数半径（与顶点顺序无关）
AxisFit fit_along_axis(const std::vector<std::array<double, 3>>& rl, const double hh[3], const double e1[3],
                       const double e2[3], double qe, double qr, double margin, double min_r) {
    const size_t n = rl.size();
    std::vector<double> U(n), X(n), Y(n), D(n);
    for (size_t i = 0; i < n; ++i) {
        const double* r = rl[i].data();
        U[i] = dot3(r, hh);
        X[i] = dot3(r, e1);
        Y[i] = dot3(r, e2);
    }
    std::vector<double> Us(U), Xs(X), Ys(Y);
    std::sort(Us.begin(), Us.end());
    std::sort(Xs.begin(), Xs.end());
    std::sort(Ys.begin(), Ys.end());
    const size_t lo = trim_index(qe, n), hi = n - 1 - lo;
    AxisFit out;
    out.u_lo = Us[lo];
    out.u_hi = Us[hi];
    out.cx = 0.5 * (Xs[lo] + Xs[hi]);
    out.cy = 0.5 * (Ys[lo] + Ys[hi]);
    for (size_t i = 0; i < n; ++i) {
        const double dx = X[i] - out.cx, dy = Y[i] - out.cy;
        D[i] = std::sqrt((dx * dx) + (dy * dy));
    }
    std::sort(D.begin(), D.end());
    double rad = D[rank_index(qr, n)] + margin;
    if (rad < min_r) rad = min_r;
    out.r = rad;
    return out;
}

void build_ortho_basis(const double hh[3], double e1[3], double e2[3]) {
    int ref = 0;
    for (int k = 1; k < 3; ++k)
        if (std::fabs(hh[k]) < std::fabs(hh[ref])) ref = k;
    double rv[3] = {0.0, 0.0, 0.0};
    rv[ref] = 1.0;
    e1[0] = (hh[1] * rv[2]) - (hh[2] * rv[1]);
    e1[1] = (hh[2] * rv[0]) - (hh[0] * rv[2]);
    e1[2] = (hh[0] * rv[1]) - (hh[1] * rv[0]);
    const double l1 = std::sqrt(dot3(e1, e1));
    for (int k = 0; k < 3; ++k) e1[k] /= l1;
    e2[0] = (hh[1] * e1[2]) - (hh[2] * e1[1]);
    e2[1] = (hh[2] * e1[0]) - (hh[0] * e1[2]);
    e2[2] = (hh[0] * e1[1]) - (hh[1] * e1[0]);
}

void canon_of_frame(const BodyFrame& fr, const float p[3], double out[3]) {
    const double pd[3] = {static_cast<double>(p[0]), static_cast<double>(p[1]), static_cast<double>(p[2])};
    out[0] = dot3(fr.ex, pd);
    out[1] = dot3(fr.ey, pd);
    out[2] = dot3(fr.ez, pd);
}

// mesh_fit 内部局部水平前向推演（不修改 classify.cpp::BodyFrame::has_forward）：
// 1) 优先复用 fr.has_forward；
// 2) 回退头区 BODY_MINOR（覆盖仅有 2 根眼骨的 VRoid/VRM）；
// 3) 回退脚区 BODY_MAJOR -> 非模拟身体子骨（覆盖无眼骨的 Mixamo/UE5）。
bool infer_torso_forward(const Skeleton& sk, const BoneClassification& bc, const BodyFrame& fr,
                         const std::vector<uint8_t>& active_sim, double& fx, double& fz) {
    if (fr.has_forward) {
        fx = fr.fx;
        fz = fr.fz;
        return true;
    }
    const size_t nb = sk.bones.size();
    if (!fr.valid || !fr.human || fr.zone.size() != nb || bc.cls.size() != nb || bc.body_host.size() != nb ||
        !(fr.H > 1e-4))
        return false;
    // 优先级 2：头区主骨（最高者）下的 BODY_MINOR 平均水平偏移（>= 2 骨，例如 2 眼骨）
    int32_t head_b = -1;
    double head_y = -1e30;
    double head_c[3] = {0.0, 0.0, 0.0};
    for (size_t u = 0; u < nb; ++u) {
        if (bc.cls[u] != BONE_CLASS_BODY_MAJOR || fr.zone[u] != 1u) continue;
        double uc[3];
        canon_of_frame(fr, sk.bones[u].head, uc);
        if (head_b < 0 || uc[1] > head_y) {
            head_b = static_cast<int32_t>(u);
            head_y = uc[1];
            for (int k = 0; k < 3; ++k) head_c[k] = uc[k];
        }
    }
    if (head_b >= 0) {
        double sx = 0.0, sz = 0.0;
        uint32_t cnt = 0;
        for (size_t u = 0; u < nb; ++u) {
            if (bc.cls[u] != BONE_CLASS_BODY_MINOR || bc.body_host[u] != head_b) continue;
            double uc[3];
            canon_of_frame(fr, sk.bones[u].head, uc);
            sx += uc[0] - head_c[0];
            sz += uc[2] - head_c[2];
            ++cnt;
        }
        if (cnt >= 2u) {
            const double m = std::sqrt((sx * sx) + (sz * sz));
            if (m > 0.015 * fr.H * static_cast<double>(cnt)) {
                fx = sx / m;
                fz = sz / m;
                return true;
            }
        }
    }
    // 优先级 3：脚区主骨（ry < 0.15）到其非 active_sim 身体子骨的单位水平向量合成
    {
        double sx = 0.0, sz = 0.0;
        uint32_t cnt = 0;
        for (size_t f = 0; f < nb; ++f) {
            if (bc.cls[f] != BONE_CLASS_BODY_MAJOR || fr.zone[f] != 3u) continue;
            double fc[3];
            canon_of_frame(fr, sk.bones[f].head, fc);
            if (!((fc[1] - fr.ymin) / fr.H < 0.15)) continue;
            for (uint32_t t : sk.children[f]) {
                if (t >= nb || active_sim[t]) continue;
                if (bc.cls[t] != BONE_CLASS_BODY_MAJOR && bc.cls[t] != BONE_CLASS_BODY_MINOR) continue;
                double tc[3];
                canon_of_frame(fr, sk.bones[t].head, tc);
                const double dx = tc[0] - fc[0], dz = tc[2] - fc[2];
                const double h_len = std::sqrt((dx * dx) + (dz * dz));
                if (h_len > 0.03 * fr.H) {
                    sx += dx / h_len;
                    sz += dz / h_len;
                    ++cnt;
                }
            }
        }
        if (cnt >= 1u) {
            const double m = std::sqrt((sx * sx) + (sz * sz));
            if (m > 0.5 * static_cast<double>(cnt)) {
                fx = sx / m;
                fz = sz / m;
                return true;
            }
        }
    }
    return false;
}

}  // namespace

MiyuraRigMeshFitOptions mesh_fit_default_options() {
    MiyuraRigMeshFitOptions o{};
    o.struct_size = sizeof(MiyuraRigMeshFitOptions);
    o.flags = 0;
    o.min_vertices = 12;
    o.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    o.ignore_mask = 0;
    o.reserved0 = 0;
    o.radius_quantile = 0.75f;
    o.end_quantile = 0.02f;
    o.min_weight = 0.35f;
    o.min_bone_length = 0.05f;
    o.min_radius = 0.004f;
    o.radius_margin = 0.0f;
    return o;
}

bool mesh_fit_run(const ModelState& st, const MiyuraRigMeshFitInput& in, const MiyuraRigMeshFitOptions& opt,
                  std::vector<Prim>& out_prims, MeshFitState& result, Error& err,
                  const BoneClassification* bc_override, const BodyFrame* frame_override,
                  std::vector<X4PrimIn>* out_tapered) {
    const Skeleton& sk = st.skel;
    const HostConvention& conv = st.arm_conv();  // 蒙皮点在骨架局部：U * s
    const uint32_t nb = static_cast<uint32_t>(sk.bones.size());
    const uint32_t nv = in.vertex_count;

    // ---- 骨分类有效（阶段 2 产出，或 混合模式临时局部产出）：只对身体主骨拟合（外加 未模拟紧凑胸区次级骨独立球），
    // 身体次要骨的顶点并入宿主骨，次级与非物理骨的顶点丢弃。
    // 分类无效（未交蒙皮 / 没有任何身体主骨的非人形）：最小回退——排除会参与模拟的链骨及其子孙（否则发丝骨上的顶点会拟合出碰撞体）
    const BoneClassification& bc = bc_override ? *bc_override : st.bone_class;
    const BodyFrame& fr = frame_override ? *frame_override : st.frame;
    bool wl = bc.valid && bc.cls.size() == nb && bc.body_host.size() == nb;
    if (wl) {
        bool any_major = false;
        for (uint32_t b = 0; b < nb && !any_major; ++b) any_major = bc.cls[b] == BONE_CLASS_BODY_MAJOR;
        wl = any_major;
    }
    // 活跃模拟骨标记：凡属于活跃模拟链（skip_reason == NONE）的骨及其子孙均置 1；
    // 任何活跃模拟骨（即使被 classify 标为 BODY_MINOR，如混合模式下的 PMX 短袖）一律视为次级排除，绝不并入身体拟合。
    std::vector<uint8_t> active_sim(nb, 0);
    for (const ChainTopo& c : st.chains)
        if (c.skip_reason == MIYURA_RIG_SKIP_NONE)
            for (uint32_t b : c.bones)
                if (b < nb) active_sim[b] = 1;
    for (uint32_t b : sk.topo) {  // 父骨在前
        const int32_t par = sk.bones[b].parent;
        if (par >= 0 && active_sim[static_cast<size_t>(par)]) active_sim[b] = 1;
    }
    std::vector<uint8_t> excl(nb, 0);
    if (!wl && (opt.flags & MIYURA_RIG_MESHFIT_INCLUDE_PHYSICS_BONES) == 0) excl = active_sim;

    // ---- 已有碰撞体引用的骨（MESH_FIT 自己的不算：重复调用会先清除它们）
    std::vector<uint8_t> has_prim(nb, 0);
    for (const Prim& p : st.prims) {
        if (p.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT) continue;
        if (p.bone_a < nb) has_prim[p.bone_a] = 1;
        if (p.shape == MIYURA_RIG_SHAPE_CAPSULE && p.bone_b < nb) has_prim[p.bone_b] = 1;
    }

    // ---- 未模拟对称紧凑胸区次级骨与顶层 BODY_MINOR 前胸对独立拟合门禁（零角色名硬编码）
    std::vector<uint8_t> is_bust_fit(nb, 0);
    std::vector<uint32_t> bust_root(nb, kNoBone);
    std::vector<uint32_t> bust_partner(nb, kNoBone);
    if (wl && fr.valid && fr.human && fr.zone.size() == nb && fr.H > 1e-4) {
        double fwd_x = 0.0, fwd_z = 0.0;
        const bool has_fwd = infer_torso_forward(sk, bc, fr, active_sim, fwd_x, fwd_z);
        struct BustCand {
            uint32_t root;
            double x, y, z;
            std::vector<uint32_t> sub;
        };
        std::vector<BustCand> cands;
        for (uint32_t b = 0; b < nb; ++b) {
            const uint8_t cls_b = bc.cls[b];
            if ((cls_b != BONE_CLASS_SECONDARY && cls_b != BONE_CLASS_BODY_MINOR) || has_prim[b]) continue;
            const int32_t p = sk.bones[b].parent;
            if (p < 0 || static_cast<uint32_t>(p) >= nb) continue;
            int32_t host = -1;
            if (cls_b == BONE_CLASS_SECONDARY) {
                if (bc.cls[static_cast<size_t>(p)] == BONE_CLASS_BODY_MAJOR) host = p;
                else if (bc.cls[static_cast<size_t>(p)] == BONE_CLASS_BODY_MINOR) host = bc.body_host[static_cast<size_t>(p)];
                else continue;
            } else {
                // BODY_MINOR 必须为顶层根（父为 BODY_MAJOR 或经 NONPHYSICAL 透传至 BODY_MAJOR），严防 Bust2 重复建球
                if (find_major_parent(sk, bc, b) < 0) continue;
                host = bc.body_host[b];
            }
            if (host < 0 || static_cast<uint32_t>(host) >= nb || fr.zone[static_cast<size_t>(host)] != 3u) continue;
            // 收集紧凑子树
            std::vector<uint32_t> sub;
            std::vector<uint32_t> stk{b};
            bool any_sim = false;
            while (!stk.empty()) {
                const uint32_t u = stk.back();
                stk.pop_back();
                if (active_sim[u]) {
                    any_sim = true;
                    break;
                }
                sub.push_back(u);
                if (sub.size() > 2u) break;
                for (uint32_t ch : sk.children[u]) stk.push_back(ch);
            }
            if (any_sim || sub.size() > 2u) continue;
            double bc_c[3];
            canon_of_frame(fr, sk.bones[b].head, bc_c);
            const double ry_b = (bc_c[1] - fr.ymin) / fr.H;
            if (ry_b < 0.60 || ry_b > 0.86) continue;
            const double dx_mid = std::fabs(bc_c[0] - fr.xmid) / fr.H;
            if (dx_mid < 0.01 || dx_mid > 0.14) continue;
            // 紧凑跨度与非垂落门禁
            bool compact = true;
            double min_sub_y = bc_c[1];
            const float* rh = sk.bones[b].head;
            for (uint32_t s : sub) {
                const float* pts[2] = {sk.bones[s].head, sk.bones[s].tail};
                for (const float* pf : pts) {
                    const double dv[3] = {static_cast<double>(pf[0]) - rh[0], static_cast<double>(pf[1]) - rh[1],
                                          static_cast<double>(pf[2]) - rh[2]};
                    if (!(std::sqrt(dot3(dv, dv)) < 0.10 * fr.H)) {
                        compact = false;
                        break;
                    }
                    double pc[3];
                    canon_of_frame(fr, pf, pc);
                    min_sub_y = std::min(min_sub_y, pc[1]);
                }
                if (!compact) break;
            }
            if (!compact || (bc_c[1] - min_sub_y) / fr.H >= 0.08) continue;
            // 特征质心与前向突出门禁
            double cx_b = bc_c[0], cz_b = bc_c[2];
            if (fr.own.size() == nb && fr.cen.size() >= static_cast<size_t>(nb) * 3u) {
                if (fr.own[b] >= 3u) {
                    cx_b = static_cast<double>(fr.cen[static_cast<size_t>(b) * 3u + 0u]);
                    cz_b = static_cast<double>(fr.cen[static_cast<size_t>(b) * 3u + 2u]);
                } else if (sub.size() == 2u && fr.own[sub[1]] >= 3u) {
                    cx_b = static_cast<double>(fr.cen[static_cast<size_t>(sub[1]) * 3u + 0u]);
                    cz_b = static_cast<double>(fr.cen[static_cast<size_t>(sub[1]) * 3u + 2u]);
                }
            }
            if (cls_b == BONE_CLASS_BODY_MINOR) {
                if (!has_fwd) continue;
                const double fwd = ((cx_b - fr.xmid) * fwd_x + (cz_b - fr.cz) * fwd_z) / fr.H;
                if (!(fwd > 0.01)) continue;
            } else if (has_fwd) {
                const double fwd = ((cx_b - fr.xmid) * fwd_x + (cz_b - fr.cz) * fwd_z) / fr.H;
                if (!(fwd > 0.0)) continue;
            }
            cands.push_back({b, bc_c[0], bc_c[1], bc_c[2], std::move(sub)});
        }
        for (size_t i = 0; i < cands.size(); ++i) {
            const BustCand& a = cands[i];
            size_t best_j = cands.size();
            double best_err = 0.0;
            for (size_t j = 0; j < cands.size(); ++j) {
                if (i == j) continue;
                const BustCand& b2 = cands[j];
                if (bc.cls[a.root] != bc.cls[b2.root]) continue;
                if ((a.x - fr.xmid) * (b2.x - fr.xmid) >= 0.0) continue;
                const double ex = std::fabs(a.x + b2.x - 2.0 * fr.xmid);
                const double ey = std::fabs(a.y - b2.y);
                const double ez = std::fabs(a.z - b2.z);
                if (ex < 0.04 * fr.H && ey < 0.03 * fr.H && ez < 0.04 * fr.H) {
                    const double err_m = ((ex * ex) + (ey * ey)) + (ez * ez);
                    if (best_j == cands.size() || err_m < best_err) {
                        best_j = j;
                        best_err = err_m;
                    }
                }
            }
            if (best_j < cands.size()) {
                is_bust_fit[a.root] = 1;
                bust_partner[a.root] = cands[best_j].root;
                for (uint32_t s : a.sub) bust_root[s] = a.root;
            }
        }
    }

    // ---- 顶点 -> 主骨骼
    MiyuraRigMeshFitInfo info{};
    info.struct_size = sizeof(MiyuraRigMeshFitInfo);
    info.vertex_count = nv;
    std::vector<uint32_t> vbone(nv, kNoBone);
    std::vector<uint32_t> cnt(nb, 0);
    // 网格级过滤（B2g）：仅分类有效且宿主给了 mesh_ids（struct_size >= 56）时启用。attach[b] = b 沿父链上溯首个身体骨的宿主主骨
    const uint32_t* mesh_ids = (in.struct_size >= sizeof(MiyuraRigMeshFitInput)) ? in.mesh_ids : nullptr;
    const bool mflt = wl && mesh_ids != nullptr;
    std::vector<uint32_t> attach, vhost;
    std::vector<uint8_t> vsec;
    if (mflt) {
        attach.assign(nb, kNoBone);
        for (uint32_t b : sk.topo) {  // 父骨在前
            uint32_t h = kNoBone;
            if (bc.cls[b] == BONE_CLASS_BODY_MAJOR) {
                h = b;
            } else if (bc.cls[b] == BONE_CLASS_BODY_MINOR) {
                const int32_t hh = bc.body_host[b];
                if (hh >= 0 && static_cast<uint32_t>(hh) < nb && bc.cls[static_cast<size_t>(hh)] == BONE_CLASS_BODY_MAJOR) h = static_cast<uint32_t>(hh);
            }
            const int32_t par = sk.bones[b].parent;
            attach[b] = h != kNoBone ? h : (par >= 0 ? attach[static_cast<size_t>(par)] : kNoBone);
        }
        vhost.assign(nv, kNoBone);
        vsec.assign(nv, 0);
    }
    if (!in.primary_bone) {
        const uint32_t* off = in.weight_offsets;
        for (uint32_t v = 0; v < nv; ++v)
            if (off[v] > off[v + 1]) {
                err = Error();
                err.code = CODE_BAD_INDEX;
                err.object_kind = OBJ_MODEL;
                err.object_index = static_cast<int32_t>(v);
                err.field_name = "weight_offsets";
                return false;
            }
    }
    for (uint32_t v = 0; v < nv; ++v) {
        bool finite = true;
        for (int k = 0; k < 3; ++k)
            finite = finite && std::isfinite(read_element(conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k)));
        uint32_t b = kNoBone;
        bool low = false;
        if (in.primary_bone) {
            b = in.primary_bone[v];
        } else {
            double best = 0.0;
            for (uint32_t k = in.weight_offsets[v]; k < in.weight_offsets[v + 1]; ++k) {
                const uint32_t bb = in.weight_bones[k];
                const double w = static_cast<double>(in.weights[k]);
                if (bb >= nb || !std::isfinite(w) || !(w > 0.0)) continue;
                if (b == kNoBone || w > best || (w == best && bb < b)) {
                    b = bb;
                    best = w;
                }
            }
            low = b != kNoBone && best < static_cast<double>(opt.min_weight);
        }
        if (!finite || b >= nb) {
            ++info.dropped_no_bone;
            continue;
        }
        if (low) {
            ++info.dropped_low_weight;
            continue;
        }
        if (wl) {
            if (active_sim[b]) {
                if (mflt) {
                    vhost[v] = attach[b];
                    vsec[v] = 1;
                }
                ++info.dropped_excluded;
                continue;
            }
            if (bust_root[b] != kNoBone) {
                // 归入独立胸区次级骨，不计入 UpperChest 的 B2g 污染统计（vhost[v] 保持 kNoBone）
                b = bust_root[b];
            } else {
                if (mflt) vhost[v] = attach[b];
                if (bc.cls[b] == BONE_CLASS_BODY_MINOR) {
                    const int32_t h = bc.body_host[b];
                    b = (h >= 0 && static_cast<uint32_t>(h) < nb) ? static_cast<uint32_t>(h) : kNoBone;
                }
                if (b == kNoBone || bc.cls[b] != BONE_CLASS_BODY_MAJOR) {
                    if (mflt) vsec[v] = 1;
                    ++info.dropped_excluded;
                    continue;
                }
            }
        } else if (excl[b]) {
            ++info.dropped_excluded;
            continue;
        }
        vbone[v] = b;
        ++cnt[b];
        ++info.used_vertex_count;
    }

    // ---- BODY_MINOR 来源的 候选主顶点充足性双侧对称回滚守卫（防低权重辅助骨丢失顶点或产出 SKIPPED_FEW）
    if (wl) {
        std::vector<uint8_t> bust_rb(nb, 0);
        bool any_rb = false;
        for (uint32_t u = 0; u < nb; ++u) {
            if (!is_bust_fit[u] || bc.cls[u] != BONE_CLASS_BODY_MINOR) continue;
            const uint32_t v = bust_partner[u];
            if (v >= nb || !is_bust_fit[v] || cnt[u] < opt.min_vertices || cnt[v] < opt.min_vertices) {
                bust_rb[u] = 1;
                if (v < nb && is_bust_fit[v] && bc.cls[v] == BONE_CLASS_BODY_MINOR) bust_rb[v] = 1;
                any_rb = true;
            }
        }
        if (any_rb) {
            for (uint32_t u = 0; u < nb; ++u) {
                if (!bust_rb[u]) continue;
                is_bust_fit[u] = 0;
                bust_partner[u] = kNoBone;
            }
            for (uint32_t s = 0; s < nb; ++s) {
                if (bust_root[s] < nb && bust_rb[bust_root[s]]) bust_root[s] = kNoBone;
            }
            for (uint32_t i = 0; i < nv; ++i) {
                const uint32_t b = vbone[i];
                if (b >= nb || !bust_rb[b]) continue;
                --cnt[b];
                const int32_t h = bc.body_host[b];
                if (h >= 0 && static_cast<uint32_t>(h) < nb && bc.cls[static_cast<size_t>(h)] == BONE_CLASS_BODY_MAJOR) {
                    const uint32_t hu = static_cast<uint32_t>(h);
                    vbone[i] = hu;
                    ++cnt[hu];
                    if (mflt) vhost[i] = hu;
                } else {
                    vbone[i] = kNoBone;
                    --info.used_vertex_count;
                    ++info.dropped_excluded;
                    if (mflt) {
                        vhost[i] = attach[b];
                        vsec[i] = 1;
                    }
                }
            }
        }
    }

    // ---- 桶（mesh_id, 宿主骨）：主骨为非身体骨的顶点占比 >= 1/4（sec * 4 >= tot）的桶，其宿主骨的顶点不参与拟合。
    // 对桶键排序归并（不用哈希表），整数判据，与顶点顺序无关。双守卫：before >= min_vertices 且 after < min_vertices
    // 或 after * 16 < before（留存 < 6.25%）的骨整骨恢复。
    if (mflt) {
        struct Rec {
            uint64_t key;
            uint8_t sec;
        };
        std::vector<Rec> recs;
        for (uint32_t v = 0; v < nv; ++v)
            if (vhost[v] != kNoBone) recs.push_back({(static_cast<uint64_t>(mesh_ids[v]) << 32) | vhost[v], vsec[v]});
        std::sort(recs.begin(), recs.end(), [](const Rec& x, const Rec& y) { return x.key < y.key; });
        std::vector<uint64_t> bad;  // 升序
        for (size_t i = 0; i < recs.size();) {
            size_t j = i;
            uint64_t tot = 0, sec = 0;
            for (; j < recs.size() && recs[j].key == recs[i].key; ++j) {
                ++tot;
                sec += recs[j].sec;
            }
            if (sec * 4u >= tot) bad.push_back(recs[i].key);
            i = j;
        }
        if (!bad.empty()) {
            std::vector<uint32_t> after(cnt);
            std::vector<uint8_t> cut(nv, 0);
            for (uint32_t v = 0; v < nv; ++v) {
                if (vbone[v] == kNoBone) continue;
                if (std::binary_search(bad.begin(), bad.end(), (static_cast<uint64_t>(mesh_ids[v]) << 32) | vbone[v])) {
                    cut[v] = 1;
                    --after[vbone[v]];
                }
            }
            std::vector<uint8_t> keep_all(nb, 0);
            for (uint32_t b = 0; b < nb; ++b)
                keep_all[b] = cnt[b] >= opt.min_vertices &&
                              (after[b] < opt.min_vertices || static_cast<uint64_t>(after[b]) * 16u < static_cast<uint64_t>(cnt[b]));
            for (uint32_t v = 0; v < nv; ++v) {
                if (!cut[v] || keep_all[vbone[v]]) continue;
                --cnt[vbone[v]];
                vbone[v] = kNoBone;
                --info.used_vertex_count;
                ++info.dropped_excluded;
            }
        }
    }

    // ---- 按骨分桶（顶点下标升序；每骨内统计量与顺序无关）
    std::vector<uint32_t> start(static_cast<size_t>(nb) + 1, 0);
    for (uint32_t b = 0; b < nb; ++b) start[b + 1] = start[b] + cnt[b];
    std::vector<uint32_t> fillp(start.begin(), start.end() - 1);
    std::vector<uint32_t> members(info.used_vertex_count);
    for (uint32_t v = 0; v < nv; ++v)
        if (vbone[v] != kNoBone) members[fillp[vbone[v]]++] = v;

    const double qr = static_cast<double>(opt.radius_quantile), qe = static_cast<double>(opt.end_quantile);
    const double min_len = static_cast<double>(opt.min_bone_length), min_r = static_cast<double>(opt.min_radius);
    const double margin = static_cast<double>(opt.radius_margin);

    // ---- 纯拓扑人形上半身内建基础裕量（零骨名硬编码；radius_margin 仍是调用方在内置拟合之上的额外裕量）。
    // 上半身 = 胸球、头区、臂区，以及能到达头 / 臂、且不通向腿的躯干骨（Spine / Chest / Neck / 上半身 ...）；
    // Hips / 腰 / 下半身（同时通向上肢与腿的分叉点）与腿 / 脚为下半身，逐位不变。非人形与未分类骨架全为 0。
    constexpr double kUpperBodyBaseMargin = 0.006;              // 权威空间 6.0 mm
    constexpr double kUpperBodyBaseMarginHeightRatio = 0.005;   // H < 1.2 m 的玩偶按 0.005 * H 平滑收窄
    std::vector<uint8_t> is_upper_body(nb, 0);
    double upper_margin = 0.0;
    if (wl && fr.valid && fr.human && fr.zone.size() == nb && fr.H > 1e-4) {
        upper_margin = std::min(kUpperBodyBaseMargin, kUpperBodyBaseMarginHeightRatio * fr.H);
        const bool has_leg = fr.in_leg.size() == nb;
        std::vector<uint8_t> reaches_upper(nb, 0), reaches_leg(nb, 0);
        for (uint32_t b = 0; b < nb; ++b) {
            reaches_upper[b] = (fr.zone[b] == 1u || fr.zone[b] == 2u) ? 1 : 0;
            reaches_leg[b] = (has_leg && fr.in_leg[b]) ? 1 : 0;
        }
        for (auto it = sk.topo.rbegin(); it != sk.topo.rend(); ++it) {  // 逆拓扑序：子骨先于父骨
            const uint32_t b = *it;
            const int32_t par = sk.bones[b].parent;
            if (par < 0 || static_cast<uint32_t>(par) >= nb) continue;
            reaches_upper[static_cast<size_t>(par)] |= reaches_upper[b];
            reaches_leg[static_cast<size_t>(par)] |= reaches_leg[b];
        }
        bool has_pelvis_split = false;
        for (uint32_t b = 0; b < nb && !has_pelvis_split; ++b) has_pelvis_split = reaches_upper[b] && reaches_leg[b];
        // 分离腿根兜底（腿根脱离 Hips 独立挂根）：躯干骨须高于最高顶层腿骨 0.03 H。缺腿区标记时躯干一律不加（保守）
        bool trunk_ok = has_pelvis_split;
        double max_leg_ry = -1e30;
        if (!has_pelvis_split && has_leg) {
            for (uint32_t b = 0; b < nb; ++b) {
                if (!fr.in_leg[b]) continue;
                const int32_t par = sk.bones[b].parent;
                if (par >= 0 && static_cast<uint32_t>(par) < nb && fr.in_leg[static_cast<size_t>(par)]) continue;
                double lc[3];
                canon_of_frame(fr, sk.bones[b].head, lc);
                max_leg_ry = std::max(max_leg_ry, (lc[1] - fr.ymin) / fr.H);
            }
            trunk_ok = true;
        }
        for (uint32_t b = 0; b < nb; ++b) {
            if (is_bust_fit[b] || fr.zone[b] == 1u || fr.zone[b] == 2u) {
                is_upper_body[b] = 1;
            } else if (fr.zone[b] == 3u && trunk_ok && reaches_upper[b] && !reaches_leg[b]) {
                if (has_pelvis_split) {
                    is_upper_body[b] = 1;
                } else {
                    double hc[3];
                    canon_of_frame(fr, sk.bones[b].head, hc);
                    is_upper_body[b] = ((hc[1] - fr.ymin) / fr.H > max_leg_ry + 0.03) ? 1 : 0;
                }
            }
        }
    }

    result.clear();
    out_prims.clear();

    for (uint32_t b = 0; b < nb; ++b) {
        const size_t n = cnt[b];
        if (n == 0) continue;
        MiyuraRigMeshFitEntry e{};
        e.bone = b;
        e.vertex_count = static_cast<uint32_t>(n);
        const Bone& bone = sk.bones[b];
        const double eff_margin = is_upper_body[b] ? margin + upper_margin : margin;  // 下半身 / 非人形逐位不变

        if (has_prim[b]) {
            e.status = MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING;
            ++info.skipped_existing;
            result.entries.push_back(e);
            continue;
        }
        // 骨局部：local_j = sum_i rest[i][j] * (p_i - t_i)（行主序，和式从左到右结合）
        const double t[3] = {static_cast<double>(bone.rest[3]), static_cast<double>(bone.rest[7]),
                             static_cast<double>(bone.rest[11])};
        auto to_local = [&](const double pa[3], double out[3]) {
            const double d[3] = {pa[0] - t[0], pa[1] - t[1], pa[2] - t[2]};
            for (int j = 0; j < 3; ++j)
                out[j] = ((static_cast<double>(bone.rest[j]) * d[0]) + (static_cast<double>(bone.rest[4 + j]) * d[1])) +
                         (static_cast<double>(bone.rest[8 + j]) * d[2]);
        };

        // 未模拟紧凑胸区次级骨：在骨局部空间直接拟合 3D 刚性球（不依赖骨尾朝向、不并入 UpperChest）
        if (is_bust_fit[b]) {
            if (n < opt.min_vertices) {
                e.status = MIYURA_RIG_MESHFIT_ST_SKIPPED_FEW;
                ++info.skipped_few;
                result.entries.push_back(e);
                continue;
            }
            std::vector<double> Lx(n), Ly(n), Lz(n), D3(n);
            for (size_t i = 0; i < n; ++i) {
                const uint32_t v = members[start[b] + i];
                double pp[3], pa[3], pl[3];
                for (int k = 0; k < 3; ++k)
                    pp[k] = read_element(conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k));
                convert_point_d(conv, pp, pa);
                to_local(pa, pl);
                Lx[i] = pl[0];
                Ly[i] = pl[1];
                Lz[i] = pl[2];
            }
            std::vector<double> Lxs(Lx), Lys(Ly), Lzs(Lz);
            std::sort(Lxs.begin(), Lxs.end());
            std::sort(Lys.begin(), Lys.end());
            std::sort(Lzs.begin(), Lzs.end());
            const size_t lo = trim_index(qe, n), hi = n - 1 - lo;
            const double c_loc[3] = {0.5 * (Lxs[lo] + Lxs[hi]), 0.5 * (Lys[lo] + Lys[hi]), 0.5 * (Lzs[lo] + Lzs[hi])};
            for (size_t i = 0; i < n; ++i) {
                const double dx = Lx[i] - c_loc[0], dy = Ly[i] - c_loc[1], dz = Lz[i] - c_loc[2];
                D3[i] = std::sqrt(((dx * dx) + (dy * dy)) + (dz * dz));
            }
            std::sort(D3.begin(), D3.end());
            double r = D3[rank_index(qr, n)] + eff_margin;
            const double max_r = 0.085 * fr.H;
            if (r > max_r) r = max_r;
            if (r < min_r) r = min_r;
            Prim p;
            p.bone_a = b;
            p.bone_b = kNoBone;
            p.group = opt.group;
            p.mask = opt.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : opt.ignore_mask;
            p.source = MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT;
            p.shape = MIYURA_RIG_SHAPE_SPHERE;
            p.radius = to_f32(r);
            p.fit_radius = p.radius;
            for (int j = 0; j < 3; ++j) p.a[j] = to_f32(c_loc[j]);
            e.status = MIYURA_RIG_MESHFIT_ST_FITTED;
            e.shape = p.shape;
            e.radius = p.radius;
            for (int j = 0; j < 3; ++j) {
                e.point_a[j] = p.a[j];
                e.point_b[j] = 0.0f;
            }
            ++info.sphere_count;
            ++info.fitted_count;
            out_prims.push_back(p);
            result.entries.push_back(e);
            continue;
        }

        const double hp[3] = {static_cast<double>(bone.head[0]), static_cast<double>(bone.head[1]),
                              static_cast<double>(bone.head[2])};
        const double tp[3] = {static_cast<double>(bone.tail[0]), static_cast<double>(bone.tail[1]),
                              static_cast<double>(bone.tail[2])};
        double hl[3], tl[3];
        to_local(hp, hl);
        to_local(tp, tl);
        const double dir[3] = {tl[0] - hl[0], tl[1] - hl[1], tl[2] - hl[2]};
        const double L = std::sqrt(dot3(dir, dir));
        const bool is_end = (bone.flags & MIYURA_RIG_BONE_IS_END) != 0;
        const bool keep_short = (opt.flags & MIYURA_RIG_MESHFIT_KEEP_SHORT_BONES) != 0;
        // BODY_MAJOR 非末端骨跳过基于旧 |tail - head| 的前置短骨剔除，改用拓扑主轴投影后的点云跨度复核 min_bone_length。
        const bool is_major = wl && bc.cls[b] == BONE_CLASS_BODY_MAJOR;
        const bool major_cloud_check = is_major && !is_end;
        const bool bone_short = !(L > kMinSegmentLength) || (!keep_short && (is_end || L < min_len));
        if (!major_cloud_check && bone_short) {
            e.status = MIYURA_RIG_MESHFIT_ST_SKIPPED_SHORT;
            ++info.skipped_short;
            result.entries.push_back(e);
            continue;
        }
        if (n < opt.min_vertices) {
            e.status = MIYURA_RIG_MESHFIT_ST_SKIPPED_FEW;
            ++info.skipped_few;
            result.entries.push_back(e);
            continue;
        }

        // 轴向 hh：BODY_MAJOR 按“唯一 BODY_MAJOR 子骨 > 多主子骨体型 ey > 叶骨 BODY_MINOR 质心 / 臂区父延伸 > 原骨尾”确定；
        // 非白名单模式保持原骨尾 dir/L。
        double hh[3] = {0.0, 1.0, 0.0};
        std::vector<uint32_t> m_ch;
        if (is_major) {
            const double eyw[3] = {fr.valid ? fr.ey[0] : 0.0, fr.valid ? fr.ey[1] : 1.0,
                                   fr.valid ? fr.ey[2] : 0.0};
            double ey_local[3];
            rotate_to_local_unit(bone, eyw, ey_local);
            collect_major_children(sk, bc, b, m_ch);
            bool axis_ok = false;
            if (m_ch.size() == 1u) {
                const Bone& cb = sk.bones[m_ch[0]];
                const double cp[3] = {static_cast<double>(cb.head[0]), static_cast<double>(cb.head[1]),
                                      static_cast<double>(cb.head[2])};
                double cl[3];
                to_local(cp, cl);
                const double dc[3] = {cl[0] - hl[0], cl[1] - hl[1], cl[2] - hl[2]};
                const double lc = std::sqrt(dot3(dc, dc));
                if (lc > kMinSegmentLength) {
                    for (int j = 0; j < 3; ++j) hh[j] = dc[j] / lc;
                    axis_ok = true;
                }
            } else if (m_ch.size() >= 2u && fr.valid) {
                for (int j = 0; j < 3; ++j) hh[j] = ey_local[j];
                axis_ok = true;
            } else if (m_ch.empty() && fr.valid && fr.zone.size() == nb && fr.H > 1e-4) {
                double hd_c[3];
                canon_of_frame(fr, bone.head, hd_c);
                const double ry_b = (hd_c[1] - fr.ymin) / fr.H;
                const bool is_arm_leaf = fr.zone[b] == 2u;
                const bool is_foot_leaf = fr.zone[b] == 3u && ry_b < 0.18;
                if (is_arm_leaf || is_foot_leaf) {
                    double p_dir[3] = {0.0, 0.0, 0.0};
                    bool has_pdir = false;
                    const int32_t mp = find_major_parent(sk, bc, b);
                    if (mp >= 0) {
                        const Bone& pb = sk.bones[static_cast<size_t>(mp)];
                        const double pp[3] = {static_cast<double>(pb.head[0]), static_cast<double>(pb.head[1]),
                                              static_cast<double>(pb.head[2])};
                        double pl[3];
                        to_local(pp, pl);
                        const double dp[3] = {hl[0] - pl[0], hl[1] - pl[1], hl[2] - pl[2]};
                        const double lp = std::sqrt(dot3(dp, dp));
                        if (lp > kMinSegmentLength) {
                            for (int j = 0; j < 3; ++j) p_dir[j] = dp[j] / lp;
                            has_pdir = true;
                        }
                    }
                    double sum_m[3] = {0.0, 0.0, 0.0};
                    uint32_t cnt_m = 0;
                    const double cos_min = is_arm_leaf ? 0.25 : -0.25;
                    for (uint32_t ch : sk.children[b]) {  // children 已按骨骼下标升序
                        if (bc.cls[ch] != BONE_CLASS_BODY_MINOR) continue;
                        if (active_sim[ch] || is_bust_fit[ch]) continue;
                        if (bc.body_host[ch] != static_cast<int32_t>(b)) continue;
                        const double cp[3] = {static_cast<double>(sk.bones[ch].head[0]),
                                              static_cast<double>(sk.bones[ch].head[1]),
                                              static_cast<double>(sk.bones[ch].head[2])};
                        double cl[3];
                        to_local(cp, cl);
                        const double dc[3] = {cl[0] - hl[0], cl[1] - hl[1], cl[2] - hl[2]};
                        const double lc = std::sqrt(dot3(dc, dc));
                        if (!(lc > kMinSegmentLength)) continue;
                        if (has_pdir && !(dot3(dc, p_dir) / lc > cos_min)) continue;
                        for (int j = 0; j < 3; ++j) sum_m[j] += static_cast<double>(sk.bones[ch].head[j]);
                        ++cnt_m;
                    }
                    if (cnt_m > 0u) {
                        const double avg[3] = {sum_m[0] / static_cast<double>(cnt_m),
                                               sum_m[1] / static_cast<double>(cnt_m),
                                               sum_m[2] / static_cast<double>(cnt_m)};
                        double ml[3];
                        to_local(avg, ml);
                        const double dm[3] = {ml[0] - hl[0], ml[1] - hl[1], ml[2] - hl[2]};
                        const double lm = std::sqrt(dot3(dm, dm));
                        if (lm > kMinSegmentLength) {
                            for (int j = 0; j < 3; ++j) hh[j] = dm[j] / lm;
                            axis_ok = true;
                        }
                    }
                    if (!axis_ok && is_arm_leaf && has_pdir) {
                        for (int j = 0; j < 3; ++j) hh[j] = p_dir[j];
                        axis_ok = true;
                    }
                }
            }
            if (!axis_ok) {
                if (L > kMinSegmentLength) {
                    for (int j = 0; j < 3; ++j) hh[j] = dir[j] / L;
                } else {
                    for (int j = 0; j < 3; ++j) hh[j] = ey_local[j];
                }
            }
        } else {
            hh[0] = dir[0] / L;
            hh[1] = dir[1] / L;
            hh[2] = dir[2] / L;
        }
        double e1[3], e2[3];
        build_ortho_basis(hh, e1, e2);

        std::vector<std::array<double, 3>> rl(n);
        for (size_t i = 0; i < n; ++i) {
            const uint32_t v = members[start[b] + i];
            double pp[3], pa[3], pl[3];
            for (int k = 0; k < 3; ++k)
                pp[k] = read_element(conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k));
            convert_point_d(conv, pp, pa);
            to_local(pa, pl);
            rl[i] = {pl[0] - hl[0], pl[1] - hl[1], pl[2] - hl[2]};
        }
        AxisFit fit = fit_along_axis(rl, hh, e1, e2, qe, qr, eff_margin, min_r);

        // 扁宽躯干中线 BODY_MAJOR 骨（如 UpperChest / Hips）：以抗离群 5-95% 跨度判定
        // span_x > 1.25 * span_z && span_x > 1.20 * span_y，改沿横向轴 ex_local 拟合标准胶囊（拟合仍严格尊重 end_quantile）；
        // 退化或未缩小截面半径时自动回退至 原纵向轴拟合结果。
        if (is_major && fr.valid && fr.human && fr.zone.size() == nb && fr.zone[b] == 3u && fr.H > 1e-4) {
            double hd_c[3];
            canon_of_frame(fr, bone.head, hd_c);
            const double ry_b = (hd_c[1] - fr.ymin) / fr.H;
            if (std::fabs(hd_c[0] - fr.xmid) < 0.08 * fr.H && ry_b >= 0.30 && ry_b <= 0.88) {
                double ex_l[3], ey_l[3], ez_l[3];
                rotate_to_local_unit(bone, fr.ex, ex_l);
                rotate_to_local_unit(bone, fr.ey, ey_l);
                rotate_to_local_unit(bone, fr.ez, ez_l);
                std::vector<double> Px(n), Py(n), Pz(n);
                for (size_t i = 0; i < n; ++i) {
                    const double* rv = rl[i].data();
                    Px[i] = dot3(rv, ex_l);
                    Py[i] = dot3(rv, ey_l);
                    Pz[i] = dot3(rv, ez_l);
                }
                std::sort(Px.begin(), Px.end());
                std::sort(Py.begin(), Py.end());
                std::sort(Pz.begin(), Pz.end());
                const double q_shape = std::max(qe, 0.05);
                const size_t lo_s = trim_index(q_shape, n), hi_s = n - 1 - lo_s;
                const double span_x = Px[hi_s] - Px[lo_s], span_y = Py[hi_s] - Py[lo_s], span_z = Pz[hi_s] - Pz[lo_s];
                if (span_x > 1.25 * span_z && span_x > 1.20 * span_y) {
                    const AxisFit lat = fit_along_axis(rl, ex_l, ey_l, ez_l, qe, qr, eff_margin, min_r);
                    const double L_lat = (lat.u_hi - lat.r) - (lat.u_lo + lat.r);
                    if (L_lat > std::max(kMinSegmentLength, 0.10 * lat.r) && lat.r < fit.r) {
                        for (int j = 0; j < 3; ++j) {
                            hh[j] = ex_l[j];
                            e1[j] = ey_l[j];
                            e2[j] = ez_l[j];
                        }
                        fit = lat;
                    }
                }
            }
        }

        const double u_lo = fit.u_lo, u_hi = fit.u_hi, cx = fit.cx, cy = fit.cy, r = fit.r;
        if (major_cloud_check && !keep_short && std::max(u_hi - u_lo, 2.0 * r) < min_len) {
            e.status = MIYURA_RIG_MESHFIT_ST_SKIPPED_SHORT;
            ++info.skipped_short;
            result.entries.push_back(e);
            continue;
        }

        double a_u = u_lo + r, b_u = u_hi - r;
        // 肢体骨判定（与 同一口径）：臂区，或腿区且离中线 >= 0.02 H
        bool limb_b = false;
        if (is_major && fr.valid && fr.human && fr.zone.size() == nb && fr.H > 1e-4) {
            if (fr.zone[b] == 2u) {
                limb_b = true;
            } else if (fr.zone[b] == 3u) {
                double uc[3];
                canon_of_frame(fr, sk.bones[b].head, uc);
                limb_b = std::fabs(uc[0] - fr.xmid) >= 0.02 * fr.H;
            }
        }
        // 纯拓扑串行 1 对 1 肢体关节端点内缩上限与关节桥接（零骨名硬编码，左右严格对称）
        if (is_major && fr.valid && fr.human && fr.zone.size() == nb && fr.H > 1e-4) {
            auto is_limb_bone = [&](uint32_t u) -> bool {
                if (u >= nb) return false;
                if (fr.zone[u] == 2u) return true;
                if (fr.zone[u] == 3u) {
                    double uc[3];
                    canon_of_frame(fr, sk.bones[u].head, uc);
                    return std::fabs(uc[0] - fr.xmid) >= 0.02 * fr.H;
                }
                return false;
            };
            if (is_limb_bone(b)) {
                constexpr double kLimbJointInset = 0.25;  // 串行肢体关节端点内缩比例上限
                double L_c = 0.0;
                bool has_distal_joint = false;
                if (m_ch.size() == 1u && is_limb_bone(m_ch[0])) {
                    const Bone& cb = sk.bones[m_ch[0]];
                    const double cp[3] = {static_cast<double>(cb.head[0]), static_cast<double>(cb.head[1]),
                                          static_cast<double>(cb.head[2])};
                    double cl[3];
                    to_local(cp, cl);
                    const double dc[3] = {cl[0] - hl[0], cl[1] - hl[1], cl[2] - hl[2]};
                    L_c = dot3(dc, hh);
                    has_distal_joint = L_c > kMinSegmentLength;
                }
                bool has_proximal_joint = false;
                const int32_t mp = find_major_parent(sk, bc, b);
                if (mp >= 0 && is_limb_bone(static_cast<uint32_t>(mp))) {
                    std::vector<uint32_t> p_ch;
                    collect_major_children(sk, bc, static_cast<uint32_t>(mp), p_ch);
                    has_proximal_joint = (p_ch.size() == 1u && p_ch[0] == b);
                }
                if (has_distal_joint && u_hi >= L_c - 1.5 * r) {
                    const double b_cap = std::min(L_c, u_hi + r);
                    const double b_tgt = std::min(b_cap, L_c - kLimbJointInset * r);
                    if (b_tgt > b_u) b_u = b_tgt;
                }
                if (has_proximal_joint && u_lo <= 1.5 * r) {
                    const double a_floor = std::max(0.0, u_lo - r);
                    const double a_tgt = std::max(a_floor, kLimbJointInset * r);
                    if (a_tgt < a_u) a_u = a_tgt;
                }
            }
        }
        auto point_at = [&](double u, float out[3]) {
            for (int j = 0; j < 3; ++j) out[j] = to_f32(((hl[j] + (hh[j] * u)) + (e1[j] * cx)) + (e2[j] * cy));
        };
        Prim p;
        p.bone_a = b;
        p.group = opt.group;
        p.mask = opt.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : opt.ignore_mask;
        p.source = MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT;
        p.radius = to_f32(r);
        p.fit_radius = p.radius;
        e.radius = p.radius;
        bool tapered = false;
        if (b_u - a_u > kMinSegmentLength) {
            p.shape = MIYURA_RIG_SHAPE_CAPSULE;
            p.bone_b = b;
            point_at(a_u, p.a);
            point_at(b_u, p.b);
            ++info.capsule_count;
            // TAPERED_LIMBS：肢体主骨近半段 / 远半段截面分位数半径比 >= 1.25 时改出 X4 渐细胶囊（替代等半径胶囊）
            if (out_tapered && (opt.flags & MIYURA_RIG_MESHFIT_TAPERED_LIMBS) && limb_b) {
                const double mid = 0.5 * (a_u + b_u);
                std::vector<double> dn, df;
                for (const std::array<double, 3>& q : rl) {
                    const double dx = dot3(q.data(), e1) - cx, dy = dot3(q.data(), e2) - cy;
                    (dot3(q.data(), hh) < mid ? dn : df).push_back(std::sqrt((dx * dx) + (dy * dy)));
                }
                if (dn.size() >= 4u && df.size() >= 4u) {
                    std::sort(dn.begin(), dn.end());
                    std::sort(df.begin(), df.end());
                    const double ra = std::max(dn[rank_index(qr, dn.size())] + eff_margin, min_r);
                    const double rb = std::max(df[rank_index(qr, df.size())] + eff_margin, min_r);
                    if (std::max(ra, rb) >= 1.25 * std::min(ra, rb)) {
                        X4PrimIn tcap;
                        tcap.kind = MIYURA_RIG_X4_TAPERED_CAPSULE;
                        tcap.bone_a = tcap.bone_b = b;
                        tcap.group = p.group;
                        tcap.mask = p.mask;
                        tcap.radius_a = to_f32(ra);
                        tcap.radius_b = to_f32(rb);
                        for (int j = 0; j < 3; ++j) {
                            tcap.a[j] = p.a[j];
                            tcap.b[j] = p.b[j];
                        }
                        tcap.origin = kX4OriginMeshFit;
                        out_tapered->push_back(tcap);
                        tapered = true;
                        e.radius = tcap.radius_a;
                        e.reserved0 = 1u;
                    }
                }
            }
        } else {
            p.shape = MIYURA_RIG_SHAPE_SPHERE;
            p.bone_b = kNoBone;
            point_at(0.5 * (u_lo + u_hi), p.a);
            ++info.sphere_count;
        }
        e.status = MIYURA_RIG_MESHFIT_ST_FITTED;
        e.shape = p.shape;
        for (int j = 0; j < 3; ++j) {
            e.point_a[j] = p.a[j];
            e.point_b[j] = p.shape == MIYURA_RIG_SHAPE_CAPSULE ? p.b[j] : 0.0f;
        }
        ++info.fitted_count;
        if (!tapered) out_prims.push_back(p);
        result.entries.push_back(e);
    }
    result.info = info;
    result.info.valid = 1;
    result.valid = true;
    return true;
}

// 次级链节点半径（FBX）：该骨蒙皮顶点（主权重骨）到骨轴线的距离的中位数，截到 [0.008, 0.022] m；
// 预设名为 long_hair / ponytail 的链改取最近秩 q75，截到 [0.008, 0.028] m。
// 节点 i 取 bones[min(i, n-1)] 的值；无法求出（末端骨无方向 / 顶点太少）的取链内前一个有值的骨，仍无则 -1。
void mesh_fit_chain_radii(ModelState& st, const PresetSet& presets, const MiyuraRigMeshFitInput& in) {
    const Skeleton& sk = st.skel;
    const uint32_t nb = static_cast<uint32_t>(sk.bones.size());
    std::vector<uint8_t> want(nb, 0);
    std::vector<std::array<double, 3>> seg_dir(nb);
    std::vector<uint8_t> has_seg_dir(nb, 0);
    bool any = false;
    for (const ChainTopo& c : st.chains) {
        if (c.skip_reason != MIYURA_RIG_SKIP_NONE || (c.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG)) continue;
        for (size_t j = 0; j < c.bones.size(); ++j) {
            const uint32_t b = c.bones[j];
            if (b >= nb) continue;
            want[b] = any = 1;
            // 链内非末骨优先使用 head[j+1] - head[j] 作骨段方向，避免 FBX 未修正骨尾扭曲截面半径
            if (j + 1 < c.bones.size() && c.bones[j + 1] < nb) {
                const Bone& cur = sk.bones[b];
                const Bone& nxt = sk.bones[c.bones[j + 1]];
                const double dv[3] = {static_cast<double>(nxt.head[0]) - cur.head[0],
                                      static_cast<double>(nxt.head[1]) - cur.head[1],
                                      static_cast<double>(nxt.head[2]) - cur.head[2]};
                const double dl = std::sqrt(dot3(dv, dv));
                if (dl > kMinSegmentLength) {
                    seg_dir[b] = {dv[0] / dl, dv[1] / dl, dv[2] / dl};
                    has_seg_dir[b] = 1;
                }
            }
        }
    }
    if (!any) return;
    const double min_w = static_cast<double>(mesh_fit_default_options().min_weight);
    std::vector<std::vector<double>> dist(nb);
    for (uint32_t v = 0; v < in.vertex_count; ++v) {
        uint32_t b = kNoBone;
        if (in.primary_bone) {
            b = in.primary_bone[v];
        } else {
            double best = 0.0;
            for (uint32_t k = in.weight_offsets[v]; k < in.weight_offsets[v + 1]; ++k) {
                const uint32_t bb = in.weight_bones[k];
                const double w = static_cast<double>(in.weights[k]);
                if (bb >= nb || !std::isfinite(w) || !(w > 0.0)) continue;
                if (b == kNoBone || w > best || (w == best && bb < b)) {
                    b = bb;
                    best = w;
                }
            }
            if (b != kNoBone && best < min_w) b = kNoBone;
        }
        if (b >= nb || !want[b]) continue;
        const Bone& bone = sk.bones[b];
        const double h[3] = {bone.head[0], bone.head[1], bone.head[2]};
        double d[3];
        if (has_seg_dir[b]) {
            d[0] = seg_dir[b][0];
            d[1] = seg_dir[b][1];
            d[2] = seg_dir[b][2];
        } else {
            d[0] = static_cast<double>(bone.tail[0]) - h[0];
            d[1] = static_cast<double>(bone.tail[1]) - h[1];
            d[2] = static_cast<double>(bone.tail[2]) - h[2];
            const double L = std::sqrt(dot3(d, d));
            if (!(L > kMinSegmentLength)) continue;
            for (int k = 0; k < 3; ++k) d[k] /= L;
        }
        double pp[3], pa[3];
        for (int k = 0; k < 3; ++k) pp[k] = read_element(st.conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k));
        if (!std::isfinite(pp[0]) || !std::isfinite(pp[1]) || !std::isfinite(pp[2])) continue;
        convert_point_d(st.arm_conv(), pp, pa);
        const double r[3] = {pa[0] - h[0], pa[1] - h[1], pa[2] - h[2]};
        const double t = dot3(r, d);
        const double q[3] = {r[0] - t * d[0], r[1] - t * d[1], r[2] - t * d[2]};
        dist[b].push_back(std::sqrt(dot3(q, q)));
    }
    // 常规链：中位数截到 [8, 22] mm（与此前逐位一致）；预设 long_hair / ponytail 的链：最近秩 q75 截到 [8, 28] mm
    constexpr double kChainRadiusMin = 0.008;
    constexpr double kChainRadiusMaxDefault = 0.022;
    constexpr double kChainRadiusMaxLongHair = 0.028;
    constexpr double kChainRadiusQuantileLongHair = 0.75;
    std::vector<double> rb_default(nb, -1.0), rb_long(nb, -1.0);
    for (uint32_t b = 0; b < nb; ++b) {
        if (dist[b].size() < 4) continue;
        std::sort(dist[b].begin(), dist[b].end());
        rb_default[b] = std::min(kChainRadiusMaxDefault, std::max(kChainRadiusMin, dist[b][dist[b].size() / 2]));
        rb_long[b] = std::min(kChainRadiusMaxLongHair,
                              std::max(kChainRadiusMin, dist[b][rank_index(kChainRadiusQuantileLongHair, dist[b].size())]));
    }
    for (ChainTopo& c : st.chains) {
        if (c.skip_reason != MIYURA_RIG_SKIP_NONE || (c.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG) || c.bones.empty()) continue;
        c.node_radius_core.clear();  // 防旧值残留；非 H1 链保持为空
        bool use_h1 = false;  // 纯预设语义判定，零骨名硬编码
        if (c.preset_index >= 0 && static_cast<size_t>(c.preset_index) < presets.presets.size()) {
            const std::string& pname = presets.presets[static_cast<size_t>(c.preset_index)].name;
            use_h1 = (pname == "long_hair" || pname == "ponytail");
        }
        const std::vector<double>& rb = use_h1 ? rb_long : rb_default;
        std::vector<double> per(c.bones.size(), -1.0);
        double last = -1.0;
        for (size_t j = 0; j < c.bones.size(); ++j) {
            if (c.bones[j] < nb && rb[c.bones[j]] >= 0.0) last = rb[c.bones[j]];
            per[j] = last;
        }
        if (per.back() < 0.0) continue;  // 整链没有任何有值的骨
        double first = -1.0;  // 链首若无值，取链内第一个有值的骨
        for (double x : per)
            if (x >= 0.0) {
                first = x;
                break;
            }
        for (double& x : per)
            if (x < 0.0) x = first;
        c.node_radius.assign(c.node_count, -1.0f);
        for (size_t i = 0; i < c.node_count; ++i) c.node_radius[i] = to_f32(per[std::min(i, per.size() - 1)]);
        c.node_radius_raw = c.node_radius;
        c.node_radius_margin_expanded = false;
        c.node_radius_derived = false;
        if (use_h1) {
            // 同一套骨段前后回退逻辑对 q50（rb_default，[8, 22] mm）求核心截面，供 阶段 ② 锚定 r_floor
            std::vector<double> per_core(c.bones.size(), -1.0);
            double last_core = -1.0;
            for (size_t j = 0; j < c.bones.size(); ++j) {
                if (c.bones[j] < nb && rb_default[c.bones[j]] >= 0.0) last_core = rb_default[c.bones[j]];
                per_core[j] = last_core;
            }
            double first_core = -1.0;
            for (double x : per_core)
                if (x >= 0.0) {
                    first_core = x;
                    break;
                }
            for (double& x : per_core)
                if (x < 0.0) x = first_core;
            c.node_radius_core.assign(c.node_count, -1.0f);
            for (size_t i = 0; i < c.node_count; ++i) c.node_radius_core[i] = to_f32(per_core[std::min(i, per_core.size() - 1)]);
        }
    }
}

// 链末段下摆延伸（ChainTopo::hem_ext）与节点椭圆截面（section_ax / section_az）的蒙皮推导。
// 只看权重 >= 0.2 的（顶点, 骨）对；纯几何，零骨名 / 角色名判断。结果只被 X12 auto_ext_length 与构建位 AUTO_X4_SECTION 读取。
void mesh_fit_chain_extents(ModelState& st, const MiyuraRigMeshFitInput& in) {
    constexpr double kMinW = 0.2;
    const Skeleton& sk = st.skel;
    const uint32_t nb = static_cast<uint32_t>(sk.bones.size());
    std::vector<uint8_t> want(nb, 0);
    std::vector<std::array<double, 3>> dir(nb), ax(nb), az(nb);
    std::vector<uint8_t> ok(nb, 0);
    auto norm = [](double v[3]) {
        const double l = std::sqrt(dot3(v, v));
        if (!(l > 1e-9)) return false;
        for (int k = 0; k < 3; ++k) v[k] /= l;
        return true;
    };
    for (const ChainTopo& c : st.chains) {
        if (c.skip_reason != MIYURA_RIG_SKIP_NONE || (c.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG)) continue;
        for (size_t j = 0; j < c.bones.size(); ++j) {
            const uint32_t b = c.bones[j];
            if (b >= nb || ok[b]) continue;
            const Bone& cur = sk.bones[b];
            double d[3];
            if (j + 1 < c.bones.size() && c.bones[j + 1] < nb) {
                const Bone& nxt = sk.bones[c.bones[j + 1]];
                for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(nxt.head[k]) - cur.head[k];
            } else {
                float t[3];
                chain_last_tail(sk, b, t);  // 末骨骨尾背向唯一子骨时取子骨头部，与尾端节点一致
                for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(t[k]) - cur.head[k];
            }
            if (!norm(d)) continue;
            // 静止标架第 0 / 2 列（行主序）对骨段方向正交化
            double x[3] = {cur.rest[0], cur.rest[4], cur.rest[8]};
            double z[3] = {cur.rest[2], cur.rest[6], cur.rest[10]};
            const double tx = dot3(x, d);
            for (int k = 0; k < 3; ++k) x[k] -= tx * d[k];
            if (!norm(x)) continue;
            const double tz = dot3(z, d), tzx = dot3(z, x);
            for (int k = 0; k < 3; ++k) z[k] -= (tz * d[k]) + (tzx * x[k]);
            if (!norm(z)) continue;
            dir[b] = {d[0], d[1], d[2]};
            ax[b] = {x[0], x[1], x[2]};
            az[b] = {z[0], z[1], z[2]};
            ok[b] = want[b] = 1;
        }
    }
    std::vector<std::vector<double>> ta(nb), sx(nb), sz(nb);
    for (uint32_t v = 0; v < in.vertex_count; ++v) {
        double pp[3], pa[3];
        for (int k = 0; k < 3; ++k) pp[k] = read_element(st.conv, in.positions, static_cast<size_t>(v) * 3 + static_cast<size_t>(k));
        if (!std::isfinite(pp[0]) || !std::isfinite(pp[1]) || !std::isfinite(pp[2])) continue;
        bool conv = false;
        // primary_bone 非空：每顶点一个骨、权重视为 1；否则 CSR 展开
        const uint32_t k0 = in.primary_bone ? 0u : in.weight_offsets[v];
        const uint32_t k1 = in.primary_bone ? 1u : in.weight_offsets[v + 1];
        for (uint32_t k = k0; k < k1; ++k) {
            const uint32_t b = in.primary_bone ? in.primary_bone[v] : in.weight_bones[k];
            const double w = in.primary_bone ? 1.0 : static_cast<double>(in.weights[k]);
            if (b >= nb || !want[b] || !std::isfinite(w) || !(w >= kMinW)) continue;
            if (!conv) {
                convert_point_d(st.arm_conv(), pp, pa);
                conv = true;
            }
            const Bone& bone = sk.bones[b];
            const double r[3] = {pa[0] - bone.head[0], pa[1] - bone.head[1], pa[2] - bone.head[2]};
            const double t = dot3(r, dir[b].data());
            const double q[3] = {r[0] - t * dir[b][0], r[1] - t * dir[b][1], r[2] - t * dir[b][2]};
            ta[b].push_back(t);
            sx[b].push_back(std::fabs(dot3(q, ax[b].data())));
            sz[b].push_back(std::fabs(dot3(q, az[b].data())));
        }
    }
    auto q_of = [](std::vector<double>& a, double q) {
        if (a.size() < 4) return -1.0;
        std::sort(a.begin(), a.end());
        return a[rank_index(q, a.size())];
    };
    std::vector<double> q75x(nb, -1.0), q75z(nb, -1.0), q90t(nb, -1.0);
    for (uint32_t b = 0; b < nb; ++b) {
        if (!want[b]) continue;
        q75x[b] = q_of(sx[b], 0.75);
        q75z[b] = q_of(sz[b], 0.75);
        q90t[b] = q_of(ta[b], 0.90);
    }
    for (ChainTopo& c : st.chains) {
        c.hem_ext = -1.0f;
        c.section_ax.clear();
        c.section_az.clear();
        if (c.skip_reason != MIYURA_RIG_SKIP_NONE || (c.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG) || c.bones.empty()) continue;
        // 末段：有尾端节点时为末骨 head -> 有效骨尾（chain_last_tail），否则为倒数第二骨 head -> 末骨 head
        const uint32_t n = static_cast<uint32_t>(c.bones.size());
        uint32_t seg_bone = c.bones[n - 1];
        double L = seg_bone < nb ? sk.bones[seg_bone].length : 0.0;
        if (seg_bone < nb && c.tail_node) {  // 末段长度按有效骨尾（与尾端节点一致）
            float t[3];
            chain_last_tail(sk, seg_bone, t);
            const Bone& sb = sk.bones[seg_bone];
            if (t[0] != sb.tail[0] || t[1] != sb.tail[1] || t[2] != sb.tail[2]) {  // 未改骨尾时 L 逐位不变
                double d[3];
                for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(t[k]) - sb.head[k];
                L = std::sqrt(dot3(d, d));
            }
        }
        if (!c.tail_node && n >= 2) {
            seg_bone = c.bones[n - 2];
            if (seg_bone < nb) {
                const Bone& a = sk.bones[seg_bone];
                const Bone& b = sk.bones[c.bones[n - 1]];
                double d[3];
                for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(b.head[k]) - a.head[k];
                L = std::sqrt(dot3(d, d));
            }
        }
        if (seg_bone < nb && q90t[seg_bone] >= 0.0 && L > kMinSegmentLength && q90t[seg_bone] > 1.3 * L)
            c.hem_ext = to_f32(std::min(L, std::max(0.0, q90t[seg_bone] - L)));
        c.section_ax.assign(c.node_count, -1.0f);
        c.section_az.assign(c.node_count, -1.0f);
        for (uint32_t i = 0; i < c.node_count; ++i) {
            const uint32_t b = c.bones[std::min<uint32_t>(i, n - 1)];
            if (b >= nb) continue;
            if (q75x[b] >= 0.0) c.section_ax[i] = to_f32(q75x[b]);
            if (q75z[b] >= 0.0) c.section_az[i] = to_f32(q75z[b]);
        }
    }
}

}  // namespace miyura_rig
