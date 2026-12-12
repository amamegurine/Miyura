// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 阶段 D 线段碰撞。球体 / 胶囊 / 椭球三形状的线段最近点与推斥，
// 层内累计均分写回、两端点加权累加与固定根保护。
// 点测试复用 collision.h 的 point_sphere、point_capsule、point_ellipsoid。
// 扩展贡献者经 D-内联扩展点调度（segment_bone），扩展全关时为空操作。
#include "core/myr_collision.h"
#include "core/myr_residual.h"
#include "core/myr_stages.h"

namespace miyura {

namespace {

V3 read_v3(const float* d) { return V3{d[0], d[1], d[2]}; }

// 球体（1）(A, r_c)。命中时写出参数 t 与推斥向量 Δp。
bool seg_sphere(V3 S0, V3 S1, V3 A, float R, float* t_out, V3* dp) {
    V3 a = sub(S1, S0);
    float qa = len2(a);
    float t;
    V3 Q;
    if (qa <= k::EPS_GEOM) {
        t = 1.0f;
        Q = S1;
    } else {
        V3 w = sub(A, S0);
        t = clamp(dot(w, a) / qa, 0.0f, 1.0f);
        Q = add(S0, mul(t, a));
    }
    *t_out = t;
    return point_sphere(Q, A, R, dp);  // d = Q - A，q = len2(d)，同规格
}

// 近平行回退用投影函数 proj(P, X0, dir_hat, len)
struct Proj {
    V3 Y;
    float p;
    float q;
};
Proj proj(V3 P, V3 X0, V3 dir_hat, float len) {
    V3 w = sub(P, X0);
    float p = clamp(dot(w, dir_hat), 0.0f, len);
    V3 Y = add(X0, mul(p, dir_hat));
    float q = len2(sub(P, Y));
    return Proj{Y, p, q};
}

// 胶囊体（2）(A, B, r_c)
// 档案 2 下近平行判据只判 |Δ| > ε_U（不再用 q_c）；档案 1 不变
bool seg_capsule(V3 S0, V3 S1, V3 A, V3 B, float R, float* t_out, V3* dp, bool p2 = false) {
    V3 a = sub(S1, S0);
    float qa = len2(a);
    V3 b = sub(B, A);
    float qb = len2(b);
    if (qb <= k::EPS_GEOM) return seg_sphere(S0, S1, A, R, t_out, dp);  // 转调球体（1）
    if (qa <= k::EPS_GEOM) {
        *t_out = 1.0f;
        return point_capsule(S1, A, B, R, dp);  // 以点 S1 调用
    }
    float La = sqrt_f32(qa);
    V3 ah = mul(1.0f / La, a);
    float Lb = sqrt_f32(qb);
    V3 bh = mul(1.0f / Lb, b);
    // 未单位化段向量叉积
    V3 c = V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
    float qc = len2(c);
    float d = dot(ah, bh);
    float Delta = 1.0f - (d * d);

    V3 Q, C;
    float t;
    if ((p2 || qc > k::EPS_GEOM) && coll_fabs(Delta) > k::EPS_GEOM) {
        // 非平行分支
        V3 r0 = sub(S0, A);
        float ea = dot(r0, ah);
        float eb = dot(r0, bh);
        float s_unc = ((d * eb) - ea) / Delta;
        float u_unc = (eb - (d * ea)) / Delta;
        float s, u, u_tmp;
        if (!(s_unc >= 0.0f)) {
            s = 0.0f;
            u_tmp = eb;
        } else if (!(s_unc <= La)) {
            s = La;
            u_tmp = eb + (d * La);
        } else {
            s = s_unc;
            u_tmp = u_unc;
        }
        if (!(u_tmp >= 0.0f)) {
            u = 0.0f;
            s = clamp(-ea, 0.0f, La);
        } else if (!(u_tmp <= Lb)) {
            u = Lb;
            s = clamp((d * Lb) - ea, 0.0f, La);
        } else {
            u = u_tmp;
        }
        t = clamp(s / La, 0.0f, 1.0f);
        Q = add(S0, mul(s, ah));
        C = add(A, mul(u, bh));
    } else {
        // 近平行四端点回退：候选 0..3，严格小于才替换
        Proj p0 = proj(S0, A, bh, Lb);
        Proj p1 = proj(S1, A, bh, Lb);
        Proj p2 = proj(A, S0, ah, La);
        Proj p3 = proj(B, S0, ah, La);
        V3 Qk[4] = {S0, S1, p2.Y, p3.Y};
        V3 Ck[4] = {p0.Y, p1.Y, A, B};
        float qk[4] = {p0.q, p1.q, p2.q, p3.q};
        float tk[4] = {0.0f, 1.0f, clamp(p2.p / La, 0.0f, 1.0f), clamp(p3.p / La, 0.0f, 1.0f)};
        int m = 0;
        for (int j = 1; j <= 3; ++j)
            if (qk[j] < qk[m]) m = j;
        Q = Qk[m];
        C = Ck[m];
        t = tk[m];
    }
    *t_out = t;
    return point_sphere(Q, C, R, dp);  // d = Q - C，q = len2(d)，同推斥计算
}

// 本链 SEG_CAPSULE_DIMLESS == 1 时的段对胶囊（替代）。
// H 为远端节点（S1 对应节点）当前的 p_prev（第 4、5 项侧别决胜第 1 级）。
bool seg_capsule_dimless(V3 S0, V3 S1, V3 A, V3 B, float R, V3 H, float* t_out, V3* dp) {
    V3 a = sub(S1, S0);
    float qa = len2(a);
    V3 b = sub(B, A);
    float qb = len2(b);
    if (qb <= k::EPS_GEOM) return seg_sphere(S0, S1, A, R, t_out, dp);  // 第 1 项：转调球体（1）
    if (qa <= k::EPS_GEOM) {
        *t_out = 1.0f;
        return point_capsule(S1, A, B, R, dp);  // 第 1 项：以点 S1 调用
    }
    // 第 2 项：L_a、â、L_b、b̂、d、Δ 与规格相同；单位叉积 n_c 与 q_n（不再计算 q_c）
    float La = sqrt_f32(qa);
    V3 ah = mul(1.0f / La, a);
    float Lb = sqrt_f32(qb);
    V3 bh = mul(1.0f / Lb, b);
    V3 nc = V3{(ah.y * bh.z) - (ah.z * bh.y), (ah.z * bh.x) - (ah.x * bh.z), (ah.x * bh.y) - (ah.y * bh.x)};
    float qn = len2(nc);
    float d = dot(ah, bh);
    float Delta = 1.0f - (d * d);

    V3 Q, C;
    float t;
    const bool nonpar = (qn > k::EPS_PAR) && (coll_fabs(Delta) > k::EPS_PAR);  // 第 3 项
    if (nonpar) {
        // 非平行分支：算式与钳制次序逐字沿用
        V3 r0 = sub(S0, A);
        float ea = dot(r0, ah);
        float eb = dot(r0, bh);
        float s_unc = ((d * eb) - ea) / Delta;
        float u_unc = (eb - (d * ea)) / Delta;
        float s, u, u_tmp;
        if (!(s_unc >= 0.0f)) {
            s = 0.0f;
            u_tmp = eb;
        } else if (!(s_unc <= La)) {
            s = La;
            u_tmp = eb + (d * La);
        } else {
            s = s_unc;
            u_tmp = u_unc;
        }
        if (!(u_tmp >= 0.0f)) {
            u = 0.0f;
            s = clamp(-ea, 0.0f, La);
        } else if (!(u_tmp <= Lb)) {
            u = Lb;
            s = clamp((d * Lb) - ea, 0.0f, La);
        } else {
            u = u_tmp;
        }
        t = clamp(s / La, 0.0f, 1.0f);
        Q = add(S0, mul(s, ah));
        C = add(A, mul(u, bh));
    } else {
        // 近平行四端点回退：算式与平局序逐字沿用
        Proj p0 = proj(S0, A, bh, Lb);
        Proj p1 = proj(S1, A, bh, Lb);
        Proj p2 = proj(A, S0, ah, La);
        Proj p3 = proj(B, S0, ah, La);
        V3 Qk[4] = {S0, S1, p2.Y, p3.Y};
        V3 Ck[4] = {p0.Y, p1.Y, A, B};
        float qk[4] = {p0.q, p1.q, p2.q, p3.q};
        float tk[4] = {0.0f, 1.0f, clamp(p2.p / La, 0.0f, 1.0f), clamp(p3.p / La, 0.0f, 1.0f)};
        int m = 0;
        for (int j = 1; j <= 3; ++j)
            if (qk[j] < qk[m]) m = j;
        Q = Qk[m];
        C = Ck[m];
        t = tk[m];
    }
    *t_out = t;
    // 第 4 项：推斥
    const V3 dd = sub(Q, C);
    const float q = len2(dd);
    const float RR = R * R;
    if (!(q < RR)) return false;
    if (q > k::EPS_GEOM) {
        float sq = sqrt_f32(q);
        float ratio = R / sq;
        float scale = ratio - 1.0f;
        *dp = mul(scale, dd);  // 与旧式（推斥）相同
        return true;
    }
    if (!nonpar) return false;  // 近平行回退：共线重叠，不推出（与旧行为相同）
    const float inv = 1.0f / sqrt_f32(qn);
    const V3 nh = mul(inv, nc);
    const float h = dot(dd, nh);
    const float h1 = dot(sub(H, C), nh);
    float sg;
    if (h1 > 0.0f) sg = 1.0f;          // 1. 历史
    else if (h1 < 0.0f) sg = -1.0f;
    else if (h > 0.0f) sg = 1.0f;      // 2. 当前偏移
    else if (h < 0.0f) sg = -1.0f;
    else if (nh.y != 0.0f) sg = (nh.y > 0.0f) ? 1.0f : -1.0f;  // 3. 固定轴序 y → x → z
    else if (nh.x != 0.0f) sg = (nh.x > 0.0f) ? 1.0f : -1.0f;
    else sg = (nh.z < 0.0f) ? -1.0f : 1.0f;  // q_n > ε_par 时 n̂ 不为零向量；含 NaN 时按 +1
    const float kk = (sg > 0.0f) ? (R - h) : ((-R) - h);
    *dp = mul(kk, nh);
    return true;
}

// 段对胶囊的选路：本链（碰撞层所属链）位 5 开启时按规格，否则按规格（档案 2 按）。
bool seg_capsule_sel(const Ctx& x, uint32_t flag_chain, V3 S0, V3 S1, V3 A, V3 B, float R, uint32_t far_ix,
                     float* t_out, V3* dp) {
    if (x.m.chains[flag_chain].seg_dimless) return seg_capsule_dimless(S0, S1, A, B, R, x.S.p_prev[far_ix], t_out, dp);
    return seg_capsule(S0, S1, A, B, R, t_out, dp, x.inst->profile_version == MIYURA_PROFILE_VERSION_2);
}

// 椭球（4）(A, B, r_c)
bool seg_ellipsoid(V3 S0, V3 S1, V3 A, V3 B, float R, float* t_out, V3* dp) {
    V3 a = sub(S1, S0);
    float qa = len2(a);
    V3 b = sub(B, A);
    float qb = len2(b);
    if (qb <= k::EPS_GEOM) return seg_sphere(S0, S1, A, R, t_out, dp);  // 转调球体（1）
    if (R <= k::EPS_GEOM) return false;
    float t;
    V3 Q;
    if (qa <= k::EPS_GEOM) {
        t = 1.0f;
        Q = S1;
    } else {
        float Lf = sqrt_f32(qb);
        V3 e = mul(1.0f / Lf, b);
        V3 O = mul(add(A, B), 0.5f);
        float c = 0.5f * Lf;
        float RR = R * R;
        float ae2 = RR + (c * c);
        float beta = RR / ae2;
        V3 w0 = sub(S0, O);
        float p0 = dot(w0, e);
        V3 w0p = sub(w0, mul(p0, e));
        float pa = dot(a, e);
        V3 ap = sub(a, mul(pa, e));
        float num = -(dot(w0p, ap) + (beta * (p0 * pa)));
        float den = len2(ap) + (beta * (pa * pa));
        if (den >= k::TAU_MIN) {
            t = clamp(num / den, 0.0f, 1.0f);
        } else {
            t = 1.0f;
        }
        Q = add(S0, mul(t, a));
    }
    *t_out = t;
    return point_ellipsoid(Q, A, B, R, dp);  // 以测试点 Q 调用
}

// 第 2–6 项：ROOT_EXIT 配对的求值（生效条件已由调用方判定）。
// c 为本链；S0 = p_0（根）、S1 = p_1；type / e 为该引用本步有效类型与缓存条目；R = r_1 + r_c。
// 命中返回 true 并写出已封顶的 Δp（全额作用于节点 1）。
bool root_exit_eval(const Ctx& x, uint32_t c, uint32_t type, const float* e, V3 S0, V3 S1, float R, V3* dp_out) {
    const ChainParam& ch = x.m.chains[c];
    const NodeParam& n1 = x.m.node(c, 1);
    const V3 sc = x.scale(c);
    const float L_ref = sc.x * n1.L;
    const V3 A = read_v3(e);
    const V3 B = read_v3(e + 3);
    // 第 2 项：参考方向与出口
    const M4 Mroot = build_root_basis(parent_matrix(x, c), hadamard(ch.t_local, sc), ch.a_base);
    const V3 e_raw = transform_dir(Mroot, n1.r_rest);
    const float q_e = len2(e_raw);
    bool have_e = false;
    V3 eh{};
    bool tail = false;
    float tau_e = 0.0f;
    if (q_e > k::EPS_GEOM) {
        eh = mul(1.0f / sqrt_f32(q_e), e_raw);
        have_e = true;
        tail = root_exit_tau(type, e, S0, eh, L_ref, R, &tau_e);
    }
    V3 dp{};
    bool hit = false;
    bool point_form = true;
    if (tail) {  // 第 3 项：尾段
        const V3 a = sub(S1, S0);
        const float qa = len2(a);
        if (qa > k::EPS_GEOM) {
            const float La = sqrt_f32(qa);
            if (!(tau_e >= La)) {
                const float te = tau_e / La;
                const V3 T0 = add(S0, mul(te, a));
                point_form = false;
                float t = 0.0f;  // 第 4 项：尾段测接触
                switch (type) {
                    case 1: hit = seg_sphere(T0, S1, A, R, &t, &dp); break;
                    case 2: hit = seg_capsule_sel(x, c, T0, S1, A, B, R, ch.flat + 1u, &t, &dp); break;
                    case 4: hit = seg_ellipsoid(T0, S1, A, B, R, &t, &dp); break;
                    default: {  // 5：远端点式代表尾段
                        M4 MA;
                        for (int i = 0; i < 16; ++i) MA.m[i] = e[i];
                        hit = point_obb(S1, MA, read_v3(e + 16), read_v3(e + 19), R, &dp);
                        break;
                    }
                }
                if (!hit) return false;
            }
        }
    }
    if (point_form) {  // 第 5 项：退化与无尾段，以 p_1 为测试点按规格点式
        switch (type) {
            case 1: hit = point_sphere(S1, A, R, &dp); break;
            case 2: hit = point_capsule(S1, A, B, R, &dp); break;
            case 4: hit = point_ellipsoid(S1, A, B, R, &dp); break;
            default: {
                M4 MA;
                for (int i = 0; i < 16; ++i) MA.m[i] = e[i];
                hit = point_obb(S1, MA, read_v3(e + 16), read_v3(e + 19), R, &dp);
                break;
            }
        }
        if (!hit) {
            if (!(have_e && inside_entry(type, e, S1, R))) return false;
            dp = mul(0.25f * L_ref, eh);  // Δp = c · ê
            hit = true;
        }
    }
    // 第 6 项：封顶 c = 0.25f · (s_x · L_1)
    const float cap = 0.25f * L_ref;
    const float q = len2(dp);
    if (q > (cap * cap)) dp = mul(cap / sqrt_f32(q), dp);
    *dp_out = dp;
    return true;
}

// 单层：对骨段 遍历 cache_chain 的一层缓存，累计后均分写回。
// near_ix / far_ix 为近端 / 远端节点在扁平数组中的下标。
// self_root：本链自身根段（i = 1、lock_start 为真且骨段属于碰撞层所属链），ROOT_EXIT 只在此时可能生效。
void segment_layer(Ctx& x, uint32_t cache_chain, int layer, uint32_t seg_chain, uint32_t near_ix, uint32_t far_ix,
                   float r_seg, bool lock_start, uint32_t gate_s, bool self_root = false) {
    const ChainParam& ch = x.m.chains[cache_chain];
    const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
    const uint32_t count = x.S.cache_valid[cache_chain * 2 + (layer == 0 ? 0 : 1)];
    const V3 S0 = x.S.p[near_ix];
    const V3 S1 = x.S.p[far_ix];
    V3 acc0 = V3{0.0f, 0.0f, 0.0f};
    V3 acc1 = V3{0.0f, 0.0f, 0.0f};
    uint32_t h = 0;
    for (uint32_t n = 0; n < count; ++n) {
        const uint32_t j = first + n;
        if (x.m.colliders[j].min_node > gate_s) {  // 第 s 段低于起始节点，跳过本碰撞体
            // ROOT_EXIT 例外（位 0、min_node == 1、有效类型 {1,2,4,5}、根点严格在扩张体内）
            const ColliderParam& cp = x.m.colliders[j];
            if (!(self_root && (cp.ref_flags & MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT) && cp.min_node == 1)) continue;
            if (node_excluded(cp.nx, 1u)) continue;  // 只看节点 1
            const uint32_t ty = x.S.cache_type[j];
            if (ty == 3 || ty < 1 || ty > 5) continue;
            const float* ee = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
            const float Rr = r_seg + (ty == 5 ? ee[22] : ee[6]);
            if (!inside_entry(ty, ee, S0, Rr)) continue;
            V3 dpr{};
            if (!root_exit_eval(x, cache_chain, ty, ee, S0, S1, Rr, &dpr)) continue;
            ++h;
            acc1 = add(acc1, dpr);  // lock_start：根不动，全额作用于节点 1
            continue;
        }
        if (seg_gate_skip(x.m.colliders[j], gate_s)) continue;
        const uint32_t type = x.S.cache_type[j];
        if (type != 1 && type != 2 && type != 4) continue;  // {3, 5} 按空操作跳过
        const float* e = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
        const float R = r_seg + e[6];  // R = r_seg + r_c
        const V3 A = read_v3(e);
        const V3 B = read_v3(e + 3);
        float t = 0.0f;
        V3 dp{};
        bool hit = false;
        switch (type) {
            case 1: hit = seg_sphere(S0, S1, A, R, &t, &dp); break;
            case 2: hit = seg_capsule_sel(x, cache_chain, S0, S1, A, B, R, far_ix, &t, &dp); break;
            default: hit = seg_ellipsoid(S0, S1, A, B, R, &t, &dp); break;
        }
        if (!hit) continue;
        ++h;
        if (lock_start) {
            acc1 = add(acc1, dp);  // 禁止累加至固定根，全额叠加于远端
        } else {
            acc0 = add(acc0, mul((1.0f - t), dp));
            acc1 = add(acc1, mul(t, dp));
        }
    }
    x.count(seg_chain, layer == 0 ? ST_SEGMENT_PRIMARY : ST_SEGMENT_SECONDARY, h);  // #3/#4，归骨段所在链
    if (h > 0) {
        const float fh = static_cast<float>(h);
        const float sinv = 1.0f / fh;
        x.S.p[far_ix] = add(S1, mul(acc1, sinv));
        if (x.first_zero(seg_chain)) x.S.p_prev[far_ix] = add(x.S.p_prev[far_ix], sub(x.S.p[far_ix], S1));
        x.S.hit_count[far_ix] = x.S.hit_count[far_ix] + fh;
        if (!lock_start) {
            x.S.p[near_ix] = add(S0, mul(acc0, sinv));
            if (x.first_zero(seg_chain)) x.S.p_prev[near_ix] = add(x.S.p_prev[near_ix], sub(x.S.p[near_ix], S0));
            x.S.hit_count[near_ix] = x.S.hit_count[near_ix] + fh;
        }
    }
}

// 一条骨段，先二级环境层（若启用），再基于写回后的端点处理主缓存层。
// cc 为碰撞层所属链（当前链），seg_chain 为骨段所在链。
void segment_bone(Ctx& x, uint32_t cc, uint32_t seg_chain, uint32_t j, float r_seg, bool lock_start, uint32_t gate_s,
                  bool self_root = false) {
    const uint32_t near_ix = x.idx(seg_chain, j - 1);
    const uint32_t far_ix = x.idx(seg_chain, j);
    if (has_ext(x, ext::PT_D_INLINE)) {  // 二级环境层之前先执行 D-内联并即时写回
        ext::DInlineView v{cc, seg_chain, j, x.dt_eff, r_seg, lock_start, &x.S.p[near_ix], &x.S.p[far_ix],
                           &x.S.hit_count[near_ix], &x.S.hit_count[far_ix], &x.S.friction[near_ix],
                           &x.S.friction[far_ix], &x.cc(cc)};
        const uint32_t mk[2] = {near_ix, far_ix};
        call_ext(x, ext::PT_D_INLINE, cc, &v, mk, 2u);  // 逐扩展记改写者码
    }
    if (x.cc(cc).enable_secondary_env == 1)
        segment_layer(x, cc, 1, seg_chain, near_ix, far_ix, r_seg, lock_start, gate_s, self_root);
    segment_layer(x, cc, 0, seg_chain, near_ix, far_ix, r_seg, lock_start, gate_s, self_root);
    dmark_node(x.inst, x.S, near_ix, WR_SEG);
    dmark_node(x.inst, x.S, far_ix, WR_SEG);
}

}  // namespace

// (b)(c)：节点 i 的候选位置 X 是否穿入本链静态缓存（只判定，不写任何量，不计命中）。
// P 为 M_cur 的平移列（骨段近端）。
bool hinge_pen_static(const Ctx& x, uint32_t c, uint32_t i, V3 P, V3 X) {
    const ChainParam& ch = x.m.chains[c];
    const MiyuraChainFrameControl& cc = x.cc(c);
    if (cc.skip_static_collision != 0) return false;
    const float r = x.m.node(c, i).r;
    const bool sec = cc.enable_secondary_env == 1;
    // (b) 点：二级环境缓存（启用时）→ 主缓存；门限节点为 i
    for (int pass = 0; pass < 2; ++pass) {
        const int layer = (pass == 0) ? 1 : 0;
        if (layer == 1 && !sec) continue;
        const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
        const uint32_t count = x.S.cache_valid[c * 2 + (layer == 0 ? 0 : 1)];
        for (uint32_t n = 0; n < count; ++n) {
            const uint32_t j = first + n;
            if (point_gate_skip(x.m.colliders[j], i)) continue;  // +
            const float* e = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
            const uint32_t type = x.S.cache_type[j];
            V3 dp{};
            bool hit = false;
            if (type == 5) {
                M4 MA;
                for (int k2 = 0; k2 < 16; ++k2) MA.m[k2] = e[k2];
                hit = point_obb(X, MA, read_v3(e + 16), read_v3(e + 19), r + e[22], &dp);
            } else {
                const float R = r + e[6];
                const V3 A = read_v3(e), B = read_v3(e + 3);
                switch (type) {
                    case 1: hit = point_sphere(X, A, R, &dp); break;
                    case 2: hit = point_capsule(X, A, B, R, &dp); break;
                    case 3: hit = point_plane(X, A, B, R, &dp); break;
                    case 4: hit = point_ellipsoid(X, A, B, R, &dp); break;
                    default: break;
                }
            }
            if (hit) return true;
        }
    }
    // (c) 骨段 (P, X)：i >= 2、collision_mode != 0、i >= start_i；类型 {1, 2, 4}；骨段下标 s = i - 1
    const uint32_t start_i = (ch.collision_mode == 1) ? 2u : 1u;
    if (i >= 2u && ch.collision_mode != 0 && i >= start_i) {
        const bool p2 = x.inst->profile_version == MIYURA_PROFILE_VERSION_2;
        const V3 H = x.S.p_prev[ch.flat + i];
        for (int pass = 0; pass < 2; ++pass) {
            const int layer = (pass == 0) ? 1 : 0;
            if (layer == 1 && !sec) continue;
            const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
            const uint32_t count = x.S.cache_valid[c * 2 + (layer == 0 ? 0 : 1)];
            for (uint32_t n = 0; n < count; ++n) {
                const uint32_t j = first + n;
                if (seg_gate_skip(x.m.colliders[j], i - 1u)) continue;  // +
                const uint32_t type = x.S.cache_type[j];
                if (type != 1 && type != 2 && type != 4) continue;
                const float* e = x.S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
                const float R = r + e[6];
                const V3 A = read_v3(e), B = read_v3(e + 3);
                float t = 0.0f;
                V3 dp{};
                bool hit = false;
                switch (type) {
                    case 1: hit = seg_sphere(P, X, A, R, &t, &dp); break;
                    case 2:
                        hit = ch.seg_dimless ? seg_capsule_dimless(P, X, A, B, R, H, &t, &dp)
                                             : seg_capsule(P, X, A, B, R, &t, &dp, p2);
                        break;
                    default: hit = seg_ellipsoid(P, X, A, B, R, &t, &dp); break;
                }
                if (hit) return true;
            }
        }
    }
    return false;
}

// 族 1：单个静态缓存条目（类型 {1, 2, 4}）对骨段 的求值（只读）
bool seg_entry_eval(uint32_t type, const float* e, V3 S0, V3 S1, float r_seg, bool p2, bool dimless, V3 H, float* t_out,
                    V3* dp) {
    const float R = r_seg + e[6];
    const V3 A = read_v3(e), B = read_v3(e + 3);
    switch (type) {
        case 1: return seg_sphere(S0, S1, A, R, t_out, dp);
        case 2: return dimless ? seg_capsule_dimless(S0, S1, A, B, R, H, t_out, dp) : seg_capsule(S0, S1, A, B, R, t_out, dp, p2);
        case 4: return seg_ellipsoid(S0, S1, A, B, R, t_out, dp);
        default: return false;
    }
}

// 测试与只读判据（(c)、族 1）用的段对胶囊求值入口
bool seg_capsule_eval(V3 S0, V3 S1, V3 A, V3 B, float R, bool p2, bool dimless, V3 H, float* t_out, V3* dp) {
    if (dimless) return seg_capsule_dimless(S0, S1, A, B, R, H, t_out, dp);
    return seg_capsule(S0, S1, A, B, R, t_out, dp, p2);
}

void segment_collide_chain(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    if (!(x.dt_eff > 0.0f && ch.collision_mode != 0 && x.cc(c).skip_static_collision == 0)) return;
    const uint32_t start_i = (ch.collision_mode == 1) ? 2u : 1u;
    for (uint32_t i = start_i; i < ch.N; ++i) {
        const NodeParam& np = x.m.node(c, i);
        const float r_seg = np.r;
        // 同伴骨段 (c', j-1, j)，使用当前链 c 的碰撞层，写回链 c'
        for (uint32_t n = 0; n < np.comp_count; ++n) {
            const NodeRefI& cp = x.m.companions[np.comp_first + n];
            segment_bone(x, c, cp.chain, cp.node, r_seg, cp.node == 1, i - 1);
        }
        // 自身骨段 (i-1, i)
        segment_bone(x, c, c, i, r_seg, i == 1, i - 1, i == 1);  // 自身根段
    }
}

// P3 之后、阶段 E 之前的纯静态自身骨段投影（复用阶段 C 已刷新的静态缓存，不触发 D-内联、不改同伴链）。
void segment_collide_self_static(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    if (!(x.dt_eff > 0.0f && ch.collision_mode != 0 && x.cc(c).skip_static_collision == 0)) return;
    const uint32_t start_i = (ch.collision_mode == 1) ? 2u : 1u;
    const bool sec = x.cc(c).enable_secondary_env == 1;
    for (uint32_t i = start_i; i < ch.N; ++i) {
        const float r_seg = x.m.node(c, i).r;
        const uint32_t near_ix = x.idx(c, i - 1u);
        const uint32_t far_ix = x.idx(c, i);
        const bool lock_start = (i == 1u);
        if (sec) segment_layer(x, c, 1, c, near_ix, far_ix, r_seg, lock_start, i - 1u, lock_start);  // 根段同规格
        segment_layer(x, c, 0, c, near_ix, far_ix, r_seg, lock_start, i - 1u, lock_start);
    }
}

}  // namespace miyura
