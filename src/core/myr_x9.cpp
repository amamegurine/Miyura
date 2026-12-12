// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 跨链节点-节点（复用）与可选骨段-骨段（复用）按质量反比双边推开，
// Gauss–Seidel 就地更新；全部迭代后仅对触及节点做前向骨长修复（ext_util.h）。
#include <cstring>

#include "core/myr_collision.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_constants.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;  // struct_size, chain_count, iteration_count, repulsion_stiffness
constexpr uint32_t kRec = 20u;  // group_mask, collide_mask, first_depth, flags, radius_scale

inline uint32_t rdu(const uint8_t* b, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, b + off, 4);
    return v;
}
inline float rdf(const uint8_t* b, uint32_t off) {
    float v;
    std::memcpy(&v, b + off, 4);
    return v;
}

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = -1;
    return st;
}

// L1 → L2 → L3 → L4 → L6（无 L5）
MiyuraStatus x9_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* md = cfg->model;
    const uint32_t M = md->chain_count;
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t ss = rdu(p, 0), C = rdu(p, 4);
    const uint64_t want = 16ull + 20ull * static_cast<uint64_t>(C);
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    // L2：flags 位 1..31 非零
    for (uint32_t c = 0; c < C; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        if ((rdu(r, 12) & ~1u) != 0u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, static_cast<int32_t>(c), c < M ? static_cast<int32_t>(c) : -1);
    }
    // L3
    if (C != 0u && C != M) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u);
    // L4
    const bool gm = group_mode_of(md);
    for (uint32_t c = 0; c < C; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        const MiyuraChainDesc* ch = chain_at(md, c);
        const bool in_g = chain_in_group(gm, ch->compute_mode);
        const int32_t ci = static_cast<int32_t>(c);
        if (!in_g && rdu(r, 0) != 0u) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030u, ci, ci);
        if (!in_g && rdu(r, 4) != 0u) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031u, ci, ci);
        const uint32_t fd = rdu(r, 8);
        if (fd == 0u || fd >= ch->node_count) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032u, ci, ci);
        if (!in_g && rdu(r, 12) != 0u) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0033u, ci, ci);
    }
    // L6
    const uint32_t it = rdu(p, 8);
    if (it < 1u || it > 8u) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0002u);
    {
        const uint32_t kb = rdu(p, 12);
        if ((kb & 0x7f800000u) == 0x7f800000u || (kb >> 31) != 0u || !(rdf(p, 12) <= 1.0f))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0004u);
    }
    for (uint32_t c = 0; c < C; ++c) {
        const uint8_t* r = p + kHdr + kRec * c;
        const uint32_t ub = rdu(r, 16);
        if ((ub & 0x7f800000u) == 0x7f800000u || (ub >> 31) != 0u || !(rdf(r, 16) <= 100.0f))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, static_cast<int32_t>(c), static_cast<int32_t>(c));
    }
    return MIYURA_OK;
}

uint64_t x9_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }

// 拓扑投影：struct_size、chain_count，随后每链 group_mask、collide_mask、first_depth、flags，共 8 + 16·C 字节
uint32_t x9_topo_bytes(const uint8_t* p, uint32_t bytes) {
    const uint32_t C = bytes >= 8u ? rdu(p, 4) : 0u;
    return 8u + 16u * C;
}
void x9_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    const uint32_t C = bytes >= 8u ? rdu(p, 4) : 0u;
    std::memset(out, 0, 8u + 16u * C);
    if (bytes >= 8u) std::memcpy(out, p, 8);
    for (uint32_t c = 0; c < C; ++c) {
        if (kHdr + kRec * (c + 1u) > bytes) break;
        std::memcpy(out + 8u + 16u * c, p + kHdr + kRec * c, 16);
    }
}

// ---------------------------------------------------------------- 求值
struct SegPick {
    V3 Q, C;
    float tA, tB;
};

// 近平行回退用投影（与 segment.cpp 的 proj 同式）
struct Proj {
    V3 Y;
    float p;
    float q;
};
inline Proj proj(V3 P, V3 X0, V3 dir_hat, float len) {
    V3 w = sub(P, X0);
    float p = clamp(dot(w, dir_hat), 0.0f, len);
    V3 Y = add(X0, mul(p, dir_hat));
    float q = len2(sub(P, Y));
    return Proj{Y, p, q};
}

// 骨段 A = (A0, A1)、骨段 B = (B0, B1) 的最近点与参数
// 档案 2 下近平行判据只判 |Δ| > ε_U（不再用 q_c）；档案 1 不变
SegPick seg_pick(V3 A0, V3 A1, V3 B0, V3 B1, bool prof2) {
    SegPick r{};
    const V3 uA = sub(A1, A0);
    const float qA = len2(uA);
    const V3 uB = sub(B1, B0);
    const float qB = len2(uB);
    if (qA <= k::EPS_GEOM && qB <= k::EPS_GEOM) {
        r.tA = 1.0f;
        r.tB = 1.0f;
        r.Q = A1;
        r.C = B1;
        return r;
    }
    if (qB <= k::EPS_GEOM) {
        r.tB = 1.0f;
        r.C = B1;
        const V3 w = sub(B1, A0);
        r.tA = clamp(dot(w, uA) / qA, 0.0f, 1.0f);
        r.Q = add(A0, mul(r.tA, uA));
        return r;
    }
    if (qA <= k::EPS_GEOM) {
        r.tA = 1.0f;
        r.Q = A1;
        const V3 w = sub(A1, B0);
        r.tB = clamp(dot(w, uB) / qB, 0.0f, 1.0f);
        r.C = add(B0, mul(r.tB, uB));
        return r;
    }
    // 两骨段均非退化：（A 充当，B 充当 (A, B)）
    const V3 a = uA, b = uB;
    const float La = sqrt_f32(qA);
    const V3 ah = mul(1.0f / La, a);
    const float Lb = sqrt_f32(qB);
    const V3 bh = mul(1.0f / Lb, b);
    const V3 c = V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
    const float qc = len2(c);
    const float d = dot(ah, bh);
    const float Delta = 1.0f - (d * d);
    if ((prof2 || qc > k::EPS_GEOM) && coll_fabs(Delta) > k::EPS_GEOM) {
        const V3 r0 = sub(A0, B0);
        const float ea = dot(r0, ah);
        const float eb = dot(r0, bh);
        const float s_unc = ((d * eb) - ea) / Delta;
        const float u_unc = (eb - (d * ea)) / Delta;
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
        r.tA = clamp(s / La, 0.0f, 1.0f);
        r.tB = clamp(u / Lb, 0.0f, 1.0f);
        r.Q = add(A0, mul(s, ah));
        r.C = add(B0, mul(u, bh));
        return r;
    }
    // 近平行四端点回退：候选 0..3，严格小于才替换
    const Proj p0 = proj(A0, B0, bh, Lb);
    const Proj p1 = proj(A1, B0, bh, Lb);
    const Proj p2 = proj(B0, A0, ah, La);
    const Proj p3 = proj(B1, A0, ah, La);
    const V3 Qk[4] = {A0, A1, p2.Y, p3.Y};
    const V3 Ck[4] = {p0.Y, p1.Y, B0, B1};
    const float qk[4] = {p0.q, p1.q, p2.q, p3.q};
    const float tAk[4] = {0.0f, 1.0f, clamp(p2.p / La, 0.0f, 1.0f), clamp(p3.p / La, 0.0f, 1.0f)};
    const float tBk[4] = {clamp(p0.p / Lb, 0.0f, 1.0f), clamp(p1.p / Lb, 0.0f, 1.0f), 0.0f, 1.0f};
    int m = 0;
    for (int j = 1; j <= 3; ++j)
        if (qk[j] < qk[m]) m = j;
    r.Q = Qk[m];
    r.C = Ck[m];
    r.tA = tAk[m];
    r.tB = tBk[m];
    return r;
}

inline V3 scale_dp(V3 dp, float kr) { return V3{kr * dp.x, kr * dp.y, kr * dp.z}; }
inline V3 cross3(V3 a, V3 b) { return V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)}; }
inline V3 proj_perp(V3 v, V3 axis_hat) { return sub(v, mul(dot(v, axis_hat), axis_hat)); }

// 同组闭合壳体环（>= 4 条含 X9_SHELL_OUTWARD 的活跃群组链），纯栈上定长结构，零堆分配、零三角函数。
constexpr uint32_t kMaxShellRings = MIYURA_MAX_CHAINS / 4u;  // 64

struct ShellRing {
    uint32_t group_mask;
    uint32_t member_first;
    uint32_t member_count;
    V3 o_top;
    V3 o_bot;
    V3 axis_hat;
    float u_min;
    float u_max;
    float r_max;
    float max_wall;
    bool valid;
};

struct ShellRings {
    uint32_t count = 0;
    uint32_t member_total = 0;
    ShellRing rings[kMaxShellRings];
    uint16_t members[MIYURA_MAX_CHAINS];
    float member_u_top[MIYURA_MAX_CHAINS];
    float member_u_bot[MIYURA_MAX_CHAINS];
    int8_t chain_ring[MIYURA_MAX_CHAINS];
};

// 从活跃壳体链按精确 group_mask 分组（仅保留 >= 4 链的闭合环，升序稳定）
void init_shell_rings(const Model& m, const StateView& S, const uint8_t* P, ShellRings& sr) {
    sr.count = 0;
    sr.member_total = 0;
    const uint32_t M = m.M;
    uint8_t visited[MIYURA_MAX_CHAINS];
    for (uint32_t c = 0; c < M; ++c) {
        sr.chain_ring[c] = -1;
        visited[c] = 0;
    }
    auto rec = [&](uint32_t c) { return P + kHdr + kRec * c; };
    for (uint32_t c = 0; c < M; ++c) {
        if (visited[c]) continue;
        if (!m.chains[c].in_group || m.chains[c].x9_shell_outward == 0 || chain_reset_done(S, c)) continue;
        const uint32_t g = rdu(rec(c), 0);
        if (g == 0u) continue;
        uint32_t cnt = 0;
        for (uint32_t k = c; k < M; ++k) {
            if (visited[k]) continue;
            if (!m.chains[k].in_group || m.chains[k].x9_shell_outward == 0 || chain_reset_done(S, k)) continue;
            if (rdu(rec(k), 0) != g) continue;
            visited[k] = 1;
            ++cnt;
        }
        if (cnt < 4u || sr.count >= kMaxShellRings) continue;
        ShellRing& R = sr.rings[sr.count];
        R.group_mask = g;
        R.member_first = sr.member_total;
        R.member_count = 0;
        R.valid = false;
        for (uint32_t k = c; k < M; ++k) {
            if (!m.chains[k].in_group || m.chains[k].x9_shell_outward == 0 || chain_reset_done(S, k)) continue;
            if (rdu(rec(k), 0) != g) continue;
            sr.members[sr.member_total++] = static_cast<uint16_t>(k);
            sr.chain_ring[k] = static_cast<int8_t>(sr.count);
            ++R.member_count;
        }
        ++sr.count;
    }
}

// 每轮刷新环的活体腰心、摆心、轴向单位向量与各链轴向区间
void refresh_shell_rings(const Model& m, const StateView& S, ShellRings& sr) {
    for (uint32_t ri = 0; ri < sr.count; ++ri) {
        ShellRing& R = sr.rings[ri];
        V3 sum_top = v3_zero();
        V3 sum_bot = v3_zero();
        for (uint32_t k = 0; k < R.member_count; ++k) {
            const uint32_t c = sr.members[R.member_first + k];
            const ChainParam& ch = m.chains[c];
            sum_top = add(sum_top, S.p[ch.flat]);
            sum_bot = add(sum_bot, S.p[ch.flat + ch.N - 1u]);
        }
        const float inv_k = 1.0f / static_cast<float>(R.member_count);
        R.o_top = mul(inv_k, sum_top);
        R.o_bot = mul(inv_k, sum_bot);
        const V3 ax = sub(R.o_bot, R.o_top);
        const float q = len2(ax);
        if (!(q > k::EPS_GEOM)) {
            R.valid = false;
            continue;
        }
        R.axis_hat = mul(1.0f / sqrt_f32(q), ax);
        float umin = 1.0e30f;
        float umax = -1.0e30f;
        float rmax2 = 0.0f;
        float maxw = 0.0f;
        for (uint32_t k = 0; k < R.member_count; ++k) {
            const uint32_t c = sr.members[R.member_first + k];
            const ChainParam& ch = m.chains[c];
            // C5-C 使用基础物理壁厚（不乘膨胀倍率），壳体表面从真实腰根节点 0 起连续延至摆端，避免 pairwise first_depth > 1 在裙腰留豁口
            if (ch.r0 > maxw) maxw = ch.r0;
            const V3 d0 = sub(S.p[ch.flat], R.o_top);
            float lo = dot(d0, R.axis_hat);
            float hi = lo;
            const float q0 = len2(sub(d0, mul(lo, R.axis_hat)));
            if (q0 > rmax2) rmax2 = q0;
            for (uint32_t j = 1u; j < ch.N; ++j) {
                const V3 dj = sub(S.p[ch.flat + j], R.o_top);
                const float uj = dot(dj, R.axis_hat);
                if (uj < lo) lo = uj;
                if (uj > hi) hi = uj;
                const float qj = len2(sub(dj, mul(uj, R.axis_hat)));
                if (qj > rmax2) rmax2 = qj;
                const float rj = m.node(c, j).r;
                if (rj > maxw) maxw = rj;
            }
            sr.member_u_top[R.member_first + k] = lo;
            sr.member_u_bot[R.member_first + k] = hi;
            if (lo < umin) umin = lo;
            if (hi > umax) umax = hi;
        }
        R.u_min = umin;
        R.u_max = umax;
        R.r_max = sqrt_f32(rmax2);
        R.max_wall = maxw;
        R.valid = true;
    }
}

// 壳链 c 在给定轴向坐标 u 处的插值点与基础物理壁厚半径（从腰根 0 起算，不乘 radius_scale，由弦面本身封住间隙）
void eval_shell_chain_at_u(const Model& m, const StateView& S, uint32_t c, const ShellRing& R, float u,
                           V3* out_pt, float* out_r) {
    const ChainParam& ch = m.chains[c];
    float u_prev = dot(sub(S.p[ch.flat], R.o_top), R.axis_hat);
    if (u <= u_prev) {
        *out_pt = S.p[ch.flat];
        *out_r = ch.r0;
        return;
    }
    for (uint32_t j = 1u; j < ch.N; ++j) {
        const float u_cur = dot(sub(S.p[ch.flat + j], R.o_top), R.axis_hat);
        if ((u >= u_prev && u <= u_cur) || (u <= u_prev && u >= u_cur)) {
            const float du = u_cur - u_prev;
            const float t = (coll_fabs(du) > 1.0e-6f) ? clamp((u - u_prev) / du, 0.0f, 1.0f) : 0.5f;
            const V3 p0 = S.p[ch.flat + j - 1u];
            const V3 p1 = S.p[ch.flat + j];
            *out_pt = add(p0, mul(t, sub(p1, p0)));
            *out_r = m.node(c, j).r;
            return;
        }
        u_prev = u_cur;
    }
    *out_pt = S.p[ch.flat + ch.N - 1u];
    *out_r = m.node(c, ch.N - 1u).r;
}

// C5-A：当非壳点 Q 径向落入壳点 C 之内（|Q_perp|^2 < |C_perp|^2，否则由柯西-施瓦茨不等式
// (Q_perp - C_perp)·Q_hat >= |Q_perp| - |C_perp| >= 0，常规双边推斥必不内推且允许裙侧自然让位）时，
// 禁止把非壳点向壳体轴心反推，且壳体侧零内陷反冲：
//  - Q 位于壳链顶缘之上（u_Q < u_top_shell）：翻转 dp_free_raw 的内向径向分量沿顶缘斜向外滑出；
//  - Q 处于壳链轴向带内且 sd_n < 0：直接将非壳点 Q 沿 +n_out 推出至壳外表面（R_sum - sd_n）。
// 返回 true 表示由 C5-A 接管写回（仅写非壳侧），false 沿用常规双边推斥。
bool apply_c5a_guard(const ShellRing& R, float u_top_shell, V3 Q, V3 C, float R_sum, V3 dp_free_raw, float k_repel,
                     V3* dp_free_out) {
    const V3 vc = proj_perp(sub(C, R.o_top), R.axis_hat);
    const float vc2 = len2(vc);
    if (!(vc2 > k::EPS_GEOM)) return false;
    const float vq2 = len2(proj_perp(sub(Q, R.o_top), R.axis_hat));
    if (!(vq2 < vc2)) return false;
    const V3 n_out = mul(1.0f / sqrt_f32(vc2), vc);
    const float sd_n = dot(sub(Q, C), n_out);
    const float u_q = dot(sub(Q, R.o_top), R.axis_hat);
    if (sd_n < 0.0f && u_q >= u_top_shell) {
        const float pen = R_sum - sd_n;
        const float mag = (k_repel == 1.0f) ? pen : (k_repel * pen);
        *dp_free_out = mul(mag, n_out);
        return true;
    }
    const float rad = dot(dp_free_raw, n_out);
    if (!(rad < 0.0f)) return false;
    V3 dp_flip = sub(dp_free_raw, mul(2.0f * rad, n_out));
    if (k_repel != 1.0f) dp_flip = scale_dp(dp_flip, k_repel);
    *dp_free_out = dp_flip;
    return true;
}

// C5-C：单点对闭合壳体环的活体弦面外向阻挡（无三角函数，严格 binary32，仅推出非壳点）
template <typename CandFn>
bool shell_chord_push(const Model& m, const StateView& S, const ShellRings& sr, uint32_t ri,
                      uint32_t chain_a, V3 Q, V3 Q_par, float rA, float k_repel, CandFn&& candidate, V3* dp_out) {
    const ShellRing& R = sr.rings[ri];
    if (!R.valid) return false;
    const float u = dot(sub(Q, R.o_top), R.axis_hat);
    if (u < R.u_min || u > R.u_max) return false;
    // 严格旋转不变柱面外包早退（三角不等式：|Sk-O_u| <= 2*r_max 且 |O_u-o_top|_perp <= r_max，不改任何一位结果）
    {
        const V3 dq = sub(Q, R.o_top);
        const float q_top2 = len2(sub(dq, mul(u, R.axis_hat)));
        const float cyl_r = (((3.0f * R.r_max) + R.max_wall) + rA) + 1.0e-4f;
        if (q_top2 >= (cyl_r * cyl_r)) return false;
    }

    const uint32_t K = R.member_count;
    V3 Sk[MIYURA_MAX_CHAINS];
    float rk[MIYURA_MAX_CHAINS];
    uint8_t cok[MIYURA_MAX_CHAINS];
    V3 sum_s = v3_zero();
    bool any_c = false;
    for (uint32_t k = 0; k < K; ++k) {
        const uint32_t mc = sr.members[R.member_first + k];
        const bool ok = (chain_a < mc) ? candidate(chain_a, mc) : candidate(mc, chain_a);
        cok[k] = ok ? 1u : 0u;
        if (ok) any_c = true;
        eval_shell_chain_at_u(m, S, mc, R, u, &Sk[k], &rk[k]);
        sum_s = add(sum_s, Sk[k]);
    }
    if (!any_c) return false;

    const V3 O_u = mul(1.0f / static_cast<float>(K), sum_s);
    V3 Rk[MIYURA_MAX_CHAINS];
    float max_rk2 = 0.0f;
    float max_wall = 0.0f;
    for (uint32_t k = 0; k < K; ++k) {
        Rk[k] = proj_perp(sub(Sk[k], O_u), R.axis_hat);
        const float d2 = len2(Rk[k]);
        if (d2 > max_rk2) max_rk2 = d2;
        if (rk[k] > max_wall) max_wall = rk[k];
    }
    const V3 Rq = proj_perp(sub(Q, O_u), R.axis_hat);
    const float q2 = len2(Rq);
    const float r_bound = (sqrt_f32(max_rk2) + rA) + max_wall;
    if (q2 >= (r_bound * r_bound)) return false;

    const bool on_axis = !(q2 > k::EPS_GEOM);
    V3 Rq_dir = Rq;
    if (on_axis) {
        const V3 Rpar = proj_perp(sub(Q_par, O_u), R.axis_hat);
        if (len2(Rpar) > k::EPS_GEOM) {
            Rq_dir = Rpar;
        } else {
            bool found = false;
            for (uint32_t k = 0; k < K; ++k) {
                if (len2(Rk[k]) > k::EPS_GEOM) {
                    Rq_dir = Rk[k];
                    found = true;
                    break;
                }
            }
            if (!found) return false;
        }
    }
    const float qd2 = len2(Rq_dir);
    if (!(qd2 > k::EPS_GEOM)) return false;
    const V3 q_hat = mul(1.0f / sqrt_f32(qd2), Rq_dir);

    int32_t best_L = -1, best_R = -1;
    float best_dL = -2.0f, best_dR = -2.0f;
    for (uint32_t k = 0; k < K; ++k) {
        const float rk2 = len2(Rk[k]);
        if (!(rk2 > k::EPS_GEOM)) continue;
        const V3 rk_hat = mul(1.0f / sqrt_f32(rk2), Rk[k]);
        const float ck = dot(cross3(rk_hat, q_hat), R.axis_hat);
        const float dk = dot(rk_hat, q_hat);
        if (ck >= 0.0f) {
            if (dk > best_dL) {
                best_dL = dk;
                best_L = static_cast<int32_t>(k);
            }
        } else {
            if (dk > best_dR) {
                best_dR = dk;
                best_R = static_cast<int32_t>(k);
            }
        }
    }
    if (best_L < 0 || best_R < 0 || best_L == best_R) return false;
    if (!cok[best_L] || !cok[best_R]) return false;

    const V3 RL = Rk[best_L];
    const V3 RR = Rk[best_R];
    const float cross_LR = dot(cross3(RL, RR), R.axis_hat);
    if (!(cross_LR > k::EPS_GEOM)) return false;  // 扇区角 >= 180°，非闭合壳

    float alpha = 0.5f;
    if (!on_axis) {
        float wL = dot(cross3(RL, Rq), R.axis_hat);
        float wR = -dot(cross3(RR, Rq), R.axis_hat);
        if (wL < 0.0f) wL = 0.0f;
        if (wR < 0.0f) wR = 0.0f;
        const float wsum = wL + wR;
        if (wsum > k::EPS_GEOM) alpha = clamp(wL / wsum, 0.0f, 1.0f);
    }
    const float u_top_loc = ((1.0f - alpha) * sr.member_u_top[R.member_first + static_cast<uint32_t>(best_L)]) +
                            (alpha * sr.member_u_top[R.member_first + static_cast<uint32_t>(best_R)]);
    const float u_bot_loc = ((1.0f - alpha) * sr.member_u_bot[R.member_first + static_cast<uint32_t>(best_L)]) +
                            (alpha * sr.member_u_bot[R.member_first + static_cast<uint32_t>(best_R)]);
    if (u < u_top_loc || u > u_bot_loc) return false;

    const V3 E = sub(RR, RL);
    const V3 n_raw = cross3(E, R.axis_hat);
    const float n2 = len2(n_raw);
    if (!(n2 > k::EPS_GEOM)) return false;
    const V3 n_out = mul(1.0f / sqrt_f32(n2), n_raw);

    const float sd = dot(sub(Rq, RL), n_out);
    const float r_wall = 0.5f * (rk[best_L] + rk[best_R]);
    const float clearance = rA + r_wall;
    const float pen = clearance - sd;
    if (!(pen > 0.0f)) return false;

    const float mag = (k_repel == 1.0f) ? pen : (k_repel * pen);
    *dp_out = mul(mag, n_out);
    return true;
}

void x9_hook(Point, HookCtx& ctx) {
    const PhaseView* v = static_cast<const PhaseView*>(ctx.point_data);
    if (v == nullptr) return;
    const uint8_t* P = ctx.params;
    const uint32_t C = rdu(P, 4);
    if (C == 0u) return;                             // (1)
    const float k_repel = rdf(P, 12);
    if (k_repel == 0.0f) return;                     // (2)
    if (v->dt_eff == 0.0f) return;                   // (3)
    const Model& m = ctx.inst->model;
    const uint32_t M = m.M;
    if (C != M) return;
    const uint32_t iters = rdu(P, 8);

    auto rec = [&](uint32_t c) { return P + kHdr + kRec * c; };
    // 候选互撞链对（静态）
    auto candidate = [&](uint32_t a, uint32_t b) -> bool {
        if (!m.chains[a].in_group || !m.chains[b].in_group) return false;
        const uint8_t* ra = rec(a);
        const uint8_t* rb = rec(b);
        if ((rdu(ra, 0) & rdu(rb, 4)) == 0u) return false;
        if ((rdu(rb, 0) & rdu(ra, 4)) == 0u) return false;
        if (m.chains[b].target == static_cast<int32_t>(a)) return false;
        if (m.chains[a].target == static_cast<int32_t>(b)) return false;
        return true;
    };
    bool any = false;
    for (uint32_t a = 0; a + 1 < M && !any; ++a)
        for (uint32_t b = a + 1; b < M; ++b)
            if (candidate(a, b)) {
                any = true;
                break;
            }
    if (!any) return;  // (1)

    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    TouchedBits touched;
    touched.clear_all(m.total_nodes);

    // 仅在存在含 X9_SHELL_OUTWARD 的闭合环（同组 >= 4 链）时激活，未启用的模型零额外开销且逐位不变
    bool any_shell_flag = false;
    for (uint32_t c = 0; c < M; ++c) {
        if (m.chains[c].in_group && m.chains[c].x9_shell_outward != 0 && !chain_reset_done(S, c) && rdu(rec(c), 0) != 0u) {
            any_shell_flag = true;
            break;
        }
    }
    ShellRings sr;
    float chain_u_top[MIYURA_MAX_CHAINS];
    if (any_shell_flag) {
        init_shell_rings(m, S, P, sr);
        if (sr.count == 0u) any_shell_flag = false;
    }

    // 保守链级 AABB（覆盖 fdc-1..N-1 含首段端点，并取最大缩放半径；任一链被改写后即刻刷新，逐位等价）
    V3 c_bmin[MIYURA_MAX_CHAINS];
    V3 c_bmax[MIYURA_MAX_CHAINS];
    float c_rmax[MIYURA_MAX_CHAINS];
    auto refresh_aabb = [&](uint32_t c) {
        const ChainParam& ch = m.chains[c];
        const uint8_t* rc = rec(c);
        const uint32_t fd = rdu(rc, 8);
        const float rs = rdf(rc, 16);
        const uint32_t i0 = (fd > 0u) ? (fd - 1u) : 0u;
        V3 lo = S.p[ch.flat + i0], hi = lo;
        float rm = 0.0f;
        for (uint32_t i = i0 + 1u; i < ch.N; ++i) {
            const V3 p = S.p[ch.flat + i];
            if (p.x < lo.x) lo.x = p.x;
            if (p.y < lo.y) lo.y = p.y;
            if (p.z < lo.z) lo.z = p.z;
            if (p.x > hi.x) hi.x = p.x;
            if (p.y > hi.y) hi.y = p.y;
            if (p.z > hi.z) hi.z = p.z;
        }
        for (uint32_t i = fd; i < ch.N; ++i) {
            const float ri = (rs == 1.0f) ? m.node(c, i).r : (m.node(c, i).r * rs);
            if (ri > rm) rm = ri;
        }
        c_bmin[c] = lo;
        c_bmax[c] = hi;
        c_rmax[c] = rm;
    };

    for (uint32_t t = 0; t < iters; ++t) {
        for (uint32_t c = 0; c < M; ++c) {
            if (!m.chains[c].in_group || chain_reset_done(S, c)) continue;
            const uint8_t* rc = rec(c);
            if (rdu(rc, 0) == 0u && rdu(rc, 4) == 0u) continue;
            refresh_aabb(c);
        }
        if (any_shell_flag) {
            refresh_shell_rings(m, S, sr);
            for (uint32_t ri = 0; ri < sr.count; ++ri) {
                const ShellRing& R = sr.rings[ri];
                for (uint32_t k = 0; k < R.member_count; ++k) {
                    chain_u_top[sr.members[R.member_first + k]] = sr.member_u_top[R.member_first + k];
                }
            }
        }
        for (uint32_t a = 0; a + 1 < M; ++a) {
            for (uint32_t b = a + 1; b < M; ++b) {
                if (!candidate(a, b)) continue;
                if (chain_reset_done(S, a) || chain_reset_done(S, b)) continue;
                const float pad = (c_rmax[a] + c_rmax[b]) + 1.0e-4f;
                if ((c_bmax[a].x + pad) < c_bmin[b].x || (c_bmax[b].x + pad) < c_bmin[a].x ||
                    (c_bmax[a].y + pad) < c_bmin[b].y || (c_bmax[b].y + pad) < c_bmin[a].y ||
                    (c_bmax[a].z + pad) < c_bmin[b].z || (c_bmax[b].z + pad) < c_bmin[a].z) continue;
                const ChainParam& ca = m.chains[a];
                const ChainParam& cb = m.chains[b];
                const uint8_t* ra = rec(a);
                const uint8_t* rb = rec(b);
                const uint32_t fda = rdu(ra, 8), fdb = rdu(rb, 8);
                const float rsa = rdf(ra, 16), rsb = rdf(rb, 16);
                const int8_t ring_a = any_shell_flag ? sr.chain_ring[a] : -1;
                const int8_t ring_b = any_shell_flag ? sr.chain_ring[b] : -1;
                const bool a_shell_only = (ring_a >= 0) && (ring_b < 0) && sr.rings[ring_a].valid;
                const bool b_shell_only = (ring_b >= 0) && (ring_a < 0) && sr.rings[ring_b].valid;
                bool hit_a = false, hit_b = false;
                // 子遍 1：节点-节点
                for (uint32_t i = fda; i < ca.N; ++i) {
                    const NodeParam& na = m.node(a, i);
                    const float rA = (rsa == 1.0f) ? na.r : (na.r * rsa);
                    for (uint32_t j = fdb; j < cb.N; ++j) {
                        const NodeParam& nb = m.node(b, j);
                        const float rB = (rsb == 1.0f) ? nb.r : (nb.r * rsb);
                        const float R = rA + rB;
                        V3 dp;
                        if (!point_sphere(S.p[ca.flat + i], S.p[cb.flat + j], R, &dp)) continue;
                        if (b_shell_only) {
                            V3 dp_free;
                            if (apply_c5a_guard(sr.rings[ring_b], chain_u_top[b], S.p[ca.flat + i], S.p[cb.flat + j],
                                                R, dp, k_repel, &dp_free)) {
                                S.p[ca.flat + i] = add(S.p[ca.flat + i], dp_free);
                                touched.set(ca.flat + i);
                                hit_a = true;
                                continue;
                            }
                        } else if (a_shell_only) {
                            V3 dp_free;
                            const V3 neg_dp = V3{-dp.x, -dp.y, -dp.z};
                            if (apply_c5a_guard(sr.rings[ring_a], chain_u_top[a], S.p[cb.flat + j], S.p[ca.flat + i],
                                                R, neg_dp, k_repel, &dp_free)) {
                                S.p[cb.flat + j] = add(S.p[cb.flat + j], dp_free);
                                touched.set(cb.flat + j);
                                hit_b = true;
                                continue;
                            }
                        }
                        if (k_repel != 1.0f) dp = scale_dp(dp, k_repel);
                        const float wA = na.w, wB = nb.w;
                        const float wsum = wA + wB;
                        const float aA = wB / wsum;
                        const float aB = wA / wsum;
                        V3& pa = S.p[ca.flat + i];
                        V3& pb = S.p[cb.flat + j];
                        pa = V3{pa.x + (aA * dp.x), pa.y + (aA * dp.y), pa.z + (aA * dp.z)};
                        pb = V3{pb.x - (aB * dp.x), pb.y - (aB * dp.y), pb.z - (aB * dp.z)};
                        touched.set(ca.flat + i);
                        touched.set(cb.flat + j);
                        hit_a = true;
                        hit_b = true;
                    }
                }
                // 子遍 2：骨段-骨段（双方 flags 位 0 均置 1）
                if ((rdu(ra, 12) & 1u) != 0u && (rdu(rb, 12) & 1u) != 0u) {
                    for (uint32_t i = fda; i < ca.N; ++i) {
                        const NodeParam& na = m.node(a, i);
                        const float rA = (rsa == 1.0f) ? na.r : (na.r * rsa);
                        const bool lock_a0 = (i == 1u);
                        for (uint32_t j = fdb; j < cb.N; ++j) {
                            const NodeParam& nb = m.node(b, j);
                            const float rB = (rsb == 1.0f) ? nb.r : (nb.r * rsb);
                            const float R = rA + rB;
                            const bool lock_b0 = (j == 1u);
                            const SegPick sp = seg_pick(S.p[ca.flat + i - 1u], S.p[ca.flat + i], S.p[cb.flat + j - 1u], S.p[cb.flat + j],
                                                         ctx.inst->profile_version == MIYURA_PROFILE_VERSION_2);
                            V3 dp;
                            if (!point_sphere(sp.Q, sp.C, R, &dp)) continue;
                            if (b_shell_only) {
                                V3 dA;
                                if (apply_c5a_guard(sr.rings[ring_b], chain_u_top[b], sp.Q, sp.C, R, dp, k_repel, &dA)) {
                                    if (lock_a0) {
                                        S.p[ca.flat + 1u] = add(S.p[ca.flat + 1u], dA);
                                        touched.set(ca.flat + 1u);
                                    } else {
                                        const float oa = 1.0f - sp.tA;
                                        S.p[ca.flat + i - 1u] = add(S.p[ca.flat + i - 1u], mul(oa, dA));
                                        S.p[ca.flat + i] = add(S.p[ca.flat + i], mul(sp.tA, dA));
                                        touched.set(ca.flat + i - 1u);
                                        touched.set(ca.flat + i);
                                    }
                                    hit_a = true;
                                    continue;
                                }
                            } else if (a_shell_only) {
                                V3 dB;
                                const V3 neg_dp = V3{-dp.x, -dp.y, -dp.z};
                                if (apply_c5a_guard(sr.rings[ring_a], chain_u_top[a], sp.C, sp.Q, R, neg_dp, k_repel, &dB)) {
                                    if (lock_b0) {
                                        S.p[cb.flat + 1u] = add(S.p[cb.flat + 1u], dB);
                                        touched.set(cb.flat + 1u);
                                    } else {
                                        const float ob = 1.0f - sp.tB;
                                        S.p[cb.flat + j - 1u] = add(S.p[cb.flat + j - 1u], mul(ob, dB));
                                        S.p[cb.flat + j] = add(S.p[cb.flat + j], mul(sp.tB, dB));
                                        touched.set(cb.flat + j - 1u);
                                        touched.set(cb.flat + j);
                                    }
                                    hit_b = true;
                                    continue;
                                }
                            }
                            if (k_repel != 1.0f) dp = scale_dp(dp, k_repel);
                            const float wA = na.w, wB = nb.w;
                            const float wsum = wA + wB;
                            const float aA = wB / wsum;
                            const float aB = wA / wsum;
                            const V3 dA{aA * dp.x, aA * dp.y, aA * dp.z};
                            const V3 dB{-(aB * dp.x), -(aB * dp.y), -(aB * dp.z)};
                            // 骨段 A（固定根锁）
                            if (lock_a0) {
                                V3& p1 = S.p[ca.flat + 1u];
                                p1 = add(p1, dA);
                                touched.set(ca.flat + 1u);
                            } else {
                                const float oa = 1.0f - sp.tA;
                                V3& p0 = S.p[ca.flat + i - 1u];
                                V3& p1 = S.p[ca.flat + i];
                                p0 = add(p0, mul(oa, dA));
                                p1 = add(p1, mul(sp.tA, dA));
                                touched.set(ca.flat + i - 1u);
                                touched.set(ca.flat + i);
                            }
                            // 骨段 B
                            if (lock_b0) {
                                V3& p1 = S.p[cb.flat + 1u];
                                p1 = add(p1, dB);
                                touched.set(cb.flat + 1u);
                            } else {
                                const float ob = 1.0f - sp.tB;
                                V3& p0 = S.p[cb.flat + j - 1u];
                                V3& p1 = S.p[cb.flat + j];
                                p0 = add(p0, mul(ob, dB));
                                p1 = add(p1, mul(sp.tB, dB));
                                touched.set(cb.flat + j - 1u);
                                touched.set(cb.flat + j);
                            }
                            hit_a = true;
                            hit_b = true;
                        }
                    }
                }
                if (hit_a) refresh_aabb(a);
                if (hit_b) refresh_aabb(b);
            }
        }
        // C5-C：闭合壳体环的活体弦面外向阻挡（每轮成对推斥之后执行，封住稀疏壳链间缝隙并单向外推）
        if (any_shell_flag) {
            for (uint32_t ri = 0; ri < sr.count; ++ri) {
                const ShellRing& R = sr.rings[ri];
                if (!R.valid) continue;
                for (uint32_t a = 0; a < M; ++a) {
                    if (!m.chains[a].in_group || sr.chain_ring[a] >= 0 || chain_reset_done(S, a)) continue;
                    const uint8_t* ra = rec(a);
                    if ((rdu(ra, 4) & R.group_mask) == 0u) continue;
                    const ChainParam& ca = m.chains[a];
                    const uint32_t fda = rdu(ra, 8);
                    const float rsa = rdf(ra, 16);
                    const bool seg_on = (rdu(ra, 12) & 1u) != 0u;
                    for (uint32_t i = fda; i < ca.N; ++i) {
                        const NodeParam& na = m.node(a, i);
                        const float rA = (rsa == 1.0f) ? na.r : (na.r * rsa);
                        V3 dp;
                        if (shell_chord_push(m, S, sr, ri, a, S.p[ca.flat + i], S.p[ca.flat + i - 1u], rA, k_repel,
                                             candidate, &dp)) {
                            S.p[ca.flat + i] = add(S.p[ca.flat + i], dp);
                            touched.set(ca.flat + i);
                        }
                        if (seg_on) {
                            const V3 mid = mul(0.5f, add(S.p[ca.flat + i - 1u], S.p[ca.flat + i]));
                            if (shell_chord_push(m, S, sr, ri, a, mid, S.p[ca.flat + i - 1u], rA, k_repel, candidate,
                                                 &dp)) {
                                if (i == 1u) {
                                    S.p[ca.flat + 1u] = add(S.p[ca.flat + 1u], dp);
                                    touched.set(ca.flat + 1u);
                                } else {
                                    const V3 half = mul(0.5f, dp);
                                    S.p[ca.flat + i - 1u] = add(S.p[ca.flat + i - 1u], half);
                                    S.p[ca.flat + i] = add(S.p[ca.flat + i], half);
                                    touched.set(ca.flat + i - 1u);
                                    touched.set(ca.flat + i);
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    // 仅触及节点的前向骨长修复（按链号升序）
    for (uint32_t c = 0; c < M; ++c) {
        if (!m.chains[c].in_group) continue;
        if (!touched.any_in_chain(m.chains[c])) continue;
        repair_touched_chain(m, S, c, chain_scale_x(*v, c), touched);
    }
}

const ExtDescriptor kX9 = [] {
    ExtDescriptor d{};
    d.id = 9;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 3u;  // 档案 {1, 2}
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_P3;
    d.whole_instance_mask = 1u << PT_P3;
    d.table_order[PT_P3] = 2;  // X11 为 P3 表序 1，X9 改为 2（相对次序不变）
    d.validate_params = x9_validate;
    d.state_bytes = x9_state_bytes;
    d.topology_bytes = x9_topo_bytes;
    d.write_topology = x9_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = nullptr;
    d.hook = x9_hook;
    return d;
}();

}  // namespace

const ExtDescriptor* x9_descriptor() { return &kX9; }

}  // namespace ext
}  // namespace miyura
