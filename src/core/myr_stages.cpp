// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 阶段 A、B、E（地面、写回）、F.1 与单链顺序管线、帧内核。
#include "core/myr_residual.h"
#include "core/myr_stages.h"
#include "core/myr_retention_table.h"

#include <cstring>

namespace miyura {
namespace {

inline M4 to_m4(const MiyuraMat4x4& s) {
    M4 r;
    std::memcpy(r.m, s.m, sizeof r.m);
    return r;
}

// 节点重力项 f_grav(p, q)
V3 f_grav(V3 p, V3 q, float g, float w) {
    if (g == 0.0f) return v3_zero();
    V3 d = sub(p, q);
    float L = sqrt_f32(len2(d));
    if (L <= g) {
        d.y = g;
        L = sqrt_f32(len2(d));
    }
    float u = 1.0f / L;
    V3 n = V3{u * d.x, u * d.y, u * d.z};
    float gw = g * w;
    float yg = n.y * gw;
    float ny2 = n.y * n.y;
    return V3{-(n.x * yg), (-gw) - (ny2 * gw), -(n.z * yg)};
}

}  // namespace

// ---------------------------------------------------------------- 父变换
M4 parent_matrix(const Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    if (ch.has_ext) return to_m4(x.f.external_parent_transforms[ch.ext_index]);
    const ChainParam& up = x.m.chains[ch.parent.chain];
    if (ch.parent.is_terminal) return x.S.term_u[up.terminal_index];
    return x.S.mat_u[up.flat + ch.parent.node];
}

M4 hist_matrix(const Ctx& x, uint32_t c) {
    const ChainParam& top = x.m.chains[x.m.chains[c].top_chain];
    return to_m4(x.f.external_parent_transforms[top.ext_index]);
}

// ---------------------------------------------------------------- C-内联
void run_c_inline(Ctx& x, uint32_t c, uint32_t i, float dt) {
    const uint32_t j = x.idx(c, i);
    ext::CInlineView v{c, i, dt, x.m.node(c, i).r, &x.S.p[j], &x.S.hit_count[j], &x.S.friction[j], &x.cc(c)};
    call_ext(x, ext::PT_C_INLINE, c, &v, &j, 1u);  // 逐扩展记改写者码
}

// ---------------------------------------------------------------- K2 受控重置动作 trigger_chain_reset
namespace {
struct K2Core {
    Ctx* x;
    uint32_t c;
    const M4* Mp;
    const M4* Mh;
};

void k2_trigger(void* core, ext::K2View* v) {
    K2Core& k = *static_cast<K2Core*>(core);
    Ctx& x = *k.x;
    const ChainParam& ch = x.m.chains[k.c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    // (a) 本链节点重置：消费内置恢复记录，重置非根节点位置与速度
    for (uint32_t i = 1; i < ch.N; ++i) {
        S.p[b + i] = transform_point(*k.Mp, S.p_rst[b + i]);
        S.v[b + i] = transform_dir(*k.Mp, S.v_rst[b + i]);
    }
    S.m_prev[k.c] = *k.Mh;                                      // (b) M_prev ← M_hist
    S.flag(k.c, CF_RESET_DONE) = 1;                             // (c) 本帧已重置
    if (S.flag(k.c, CF_RESET_REQ) == 0) S.flag(k.c, CF_RESET_REQ) = 1;  // (d) reset_req_c = 1；active_c 由该标志与 dt 派生，天然晋升
    v->override_move_cancel_loop = true;                        // (e) 跳过原搬移循环
}
}  // namespace

// ---------------------------------------------------------------- 阶段 A
void stage_a(Ctx& x, uint32_t c, const M4& Mp) {
    const ChainParam& ch = x.m.chains[c];
    const MiyuraChainFrameControl& cc = x.cc(c);
    StateView& S = x.S;
    const V3 s = x.scale(c);
    const uint32_t b = ch.flat;
    S.p[b] = transform_point(Mp, hadamard(ch.t_local, s));
    S.mc_override[c] = x.o.suppress_move_cancel_override ? 0.0f : cc.move_cancel_override;

    const M4 Mh = hist_matrix(x, c);
    uint8_t req = S.flag(c, CF_RESET_REQ);
    if (req != 0 && S.flag(c, CF_RESET_DONE) == 0) {
        S.flag(c, CF_RESET_DONE) = 1;
        S.m_prev[c] = Mh;
        if (req == 2 && !x.o.suppress_reset_poses) {  // 先覆写恢复槽
            for (uint32_t i = 1; i < ch.N; ++i) {
                const MiyuraResetPose& rp = cc.reset_poses[i - 1];
                S.p_rst[b + i] = V3{rp.local_position.x, rp.local_position.y, rp.local_position.z};
                S.v_rst[b + i] = V3{rp.local_velocity.x, rp.local_velocity.y, rp.local_velocity.z};
            }
        }
        for (uint32_t i = 1; i < ch.N; ++i) {
            S.p[b + i] = transform_point(Mp, S.p_rst[b + i]);
            S.v[b + i] = transform_dir(Mp, S.v_rst[b + i]);
        }
    }

    if (S.flag(c, CF_MOVE_CANCEL_DONE) == 0) {
        S.flag(c, CF_MOVE_CANCEL_DONE) = 1;
        float alpha;
        if (S.mc_override[c] == 1.0f) alpha = 1.0f;
        else if (ch.move_cancel < 0.0f) alpha = S.mc_override[c];
        else alpha = ch.move_cancel;
        bool skip_loop = false;
        if (has_ext(x, ext::PT_K2)) {  // α 之后、搬移循环之前；无 dt/α 门限，受上方每帧一次标志保护
            K2Core core{&x, c, &Mp, &Mh};
            ext::K2View v{};
            v.node_count = ch.N;
            v.alpha = alpha;
            v.dt_eff = x.chain_dt(c);
            v.m_parent = &Mp;
            v.m_hist = &Mh;
            v.m_prev = &S.m_prev[c];
            v.reset_done = &S.flag(c, CF_RESET_DONE);
            v.p = &S.p[b];
            v.override_move_cancel_loop = false;
            v.trigger_fn = k2_trigger;
            v.core = &core;
            call_ext(x, ext::PT_K2, c, &v);
            skip_loop = v.override_move_cancel_loop;
        }
        if (alpha > 0.0f && !skip_loop) {
            const M4 Mprev = S.m_prev[c];
            for (uint32_t i = 1; i < ch.N; ++i) {
                V3 pi = S.p[b + i];
                V3 pp = transform_point(Mh, inverse_point(Mprev, pi));
                S.p[b + i] = add(pi, mul(sub(pp, pi), alpha));
            }
        }
    }
    if (ch.stage_a_refresh) joint_writeback(x, c, Mp, true, 0.0f);
}

// ---------------------------------------------------------------- 阶段 B
// 扩展点：K1、F1、K3，均仅 dt > 0.0f；
// 表为空时 has_ext 为假，下列 k1/f1/k3 全为假，所有表达式与 v1 逐位相同。
// 行为档案 2：与规格。acc 入口为（及 F1）输出的 f_i。
namespace {
inline V3 clip_len(V3 y, float X) {
    const float q = len2(y);
    if (q > (X * X)) return mul(X / sqrt_f32(q), y);
    return y;
}
}  // namespace

void stage_b_profile2(Ctx& x, uint32_t c, const M4& Mp, float h, V3* acc, float* invD, const float* Kv, float* keff) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const uint32_t N = ch.N;
    const V3 s = x.scale(c);
    const float rho = retention_rho(ch.retention_k, h);
    // 第 1、3、4、6 步（第 2、5 步不执行）
    const V3 u_dir = transform_dir(Mp, ch.u_dir);
    const MiyuraChainFrameControl& cc = x.cc(c);
    const V3 wind = cc.has_wind_override ? V3{cc.wind_override.x, cc.wind_override.y, cc.wind_override.z}
                                         : V3{x.f.role_wind.x, x.f.role_wind.y, x.f.role_wind.z};
    for (uint32_t i = 1; i < N; ++i) {
        const NodeParam& np = x.m.node(c, i);
        V3 a = add(mul(mul(u_dir, np.f_dir), np.k_force), acc[i]);
        a = add(a, mul(S.f_ext[b + i], np.w));
        if (!x.o.warmup) a = add(mul(wind, ch.c_wind), a);
        float D = np.w - ((np.w - 1.0f) * np.eta);
        invD[i] = 1.0f / D;
        acc[i] = mul(a, invD[i]);
    }
    if (ch.k_stiff > 0.0f) {
        M4 M = build_root_basis(Mp, hadamard(ch.t_local, s), ch.a_base);
        V3 cprev = S.p[b];
        for (uint32_t i = 1; i < N; ++i) {
            const NodeParam& np = x.m.node(c, i);
            const V3 pi = S.p[b + i], vi = S.v[b + i];
            const float kk = Kv ? Kv[i] : ch.k_stiff;
            if (ch.passive_stiff) {
                // C3 被动刚度：档案 2 下沿用档案 1 的算式
                M.m[3] = cprev.x; M.m[7] = cprev.y; M.m[11] = cprev.z;
                V3 T = transform_point(M, np.r_rest);
                V3 Praw = add(pi, add(vi, acc[i]));
                float ki = clamp(invD[i] * kk, 0.0f, 1.0f);
                keff[i] = ki;
                V3 da = mul(sub(T, Praw), ki);
                acc[i] = add(acc[i], da);
                V3 Pp = add(Praw, da);
                bool unused;
                M = aim_segment(M, np.r_rest, np.axis, false, np.hmin, np.hmax, &unused);
                cprev = Pp;
            } else {
                V3 T = transform_point(M, np.r_rest);
                const V3 w = add(mul(rho, vi), mul(h, acc[i]));
                V3 P = limit(add(pi, mul(h, w)), cprev, s.x * np.L);
                V3 da = mul(invD[i], mul(sub(T, P), kk));
                V3 a_old = acc[i];
                acc[i] = add(acc[i], da);
                V3 Pp = add(mul(add(add(mul(rho, vi), mul(h, a_old)), mul(h, da)), h), pi);
                bool unused;
                M = aim_segment(M, inverse_point(M, Pp), np.axis, false, np.hmin, np.hmax, &unused);
                M = translate_x(M, sqrt_f32(len2(sub(cprev, Pp))));
                cprev = Pp;
            }
        }
    }
    // u = clip_V((ρ_h · v) + (h · a))；p ← p + clip_D(h · u)
    for (uint32_t i = 1; i < N; ++i) {
        const V3 u = clip_len(add(mul(rho, S.v[b + i]), mul(h, acc[i])), 0.2f);
        S.v[b + i] = u;
        S.p_prev[b + i] = S.p[b + i];
        S.p[b + i] = add(S.p[b + i], clip_len(mul(h, u), 0.1f));
    }
}

void stage_b_motion(Ctx& x, uint32_t c, const M4& Mp, float dt, bool group_branch, float* lmax_out, bool* k3_out) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const uint32_t N = ch.N;
    const V3 s = x.scale(c);
    const bool reset = S.flag(c, CF_RESET_REQ) != 0;
    if (k3_out) *k3_out = false;
    if (!(reset || dt > 0.0f)) return;  // !active：不做任何计算

    float lmax_local[MIYURA_MAX_NODES_PER_CHAIN];
    float* Lmax = lmax_out ? lmax_out : lmax_local;
    bool k3 = false;
    float keff[MIYURA_MAX_NODES_PER_CHAIN];
    if (ch.passive_stiff) {
        for (uint32_t i = 1; i < N; ++i) keff[i] = 0.0f;
    }

    if (dt > 0.0f) {
        V3 acc[MIYURA_MAX_NODES_PER_CHAIN];
        float invD[MIYURA_MAX_NODES_PER_CHAIN];
        const bool k1 = has_ext(x, ext::PT_K1);
        const bool f1 = has_ext(x, ext::PT_F1);
        float Gv[MIYURA_MAX_NODES_PER_CHAIN];
        float Fv[MIYURA_MAX_NODES_PER_CHAIN];
        float Kv[MIYURA_MAX_NODES_PER_CHAIN];
        if (k1 || f1) {
            for (uint32_t i = 1; i < N; ++i) Gv[i] = ch.g;
        }
        if (k1) {  // Δt_eff > 0 通过之后；初值 G_i = g、F_i = (1.0f - r_air)、K_i = k_stiff
            for (uint32_t i = 1; i < N; ++i) {
                Fv[i] = 1.0f - ch.r_air;
                Kv[i] = ch.k_stiff;
            }
            ext::K1View v{N, dt, Gv, Fv, Kv};
            call_ext(x, ext::PT_K1, c, &v);
        }
        // 重力项
        for (uint32_t i = 1; i < N; ++i) {
            const NodeParam& np = x.m.node(c, i);
            const float gi = k1 ? Gv[i] : ch.g;
            V3 fi = f_grav(S.p[b + i], S.p[b + i - 1], gi, np.w);
            if (i + 1 < N) fi = mul(add(fi, f_grav(S.p[b + i], S.p[b + i + 1], gi, np.w)), 0.5f);
            acc[i] = fi;
        }
        if (f1) {  // 只读 G（K1 写回后）
            const M4 Mpar = Mp;
            ext::F1View v{N, dt, Gv, &Mpar, s, acc};
            call_ext(x, ext::PT_F1, c, &v);
        }
        // 行为档案 2：阻尼只由保留率 ρ_h 表达，自由推进按 V、D 限幅
        if (x.inst->profile_version == MIYURA_PROFILE_VERSION_2) {
            stage_b_profile2(x, c, Mp, dt, acc, invD, k1 ? Kv : nullptr, keff);
        } else {
        // 合力与有效质量
        const V3 u_dir = transform_dir(Mp, ch.u_dir);
        const float c_fric = (1.0f - ch.r_wet) * (1.0f - ch.r_air);
        const MiyuraChainFrameControl& cc = x.cc(c);
        const V3 wind = cc.has_wind_override ? V3{cc.wind_override.x, cc.wind_override.y, cc.wind_override.z}
                                             : V3{x.f.role_wind.x, x.f.role_wind.y, x.f.role_wind.z};
        for (uint32_t i = 1; i < N; ++i) {
            const NodeParam& np = x.m.node(c, i);
            const V3 vi = S.v[b + i];
            const V3 vprev = (i == 1) ? v3_zero() : S.v[b + i - 1];  // v_0 ≡ (+0, +0, +0)
            V3 a = add(mul(mul(u_dir, np.f_dir), np.k_force), acc[i]);
            a = sub(a, mul(vi, k1 ? ((1.0f - ch.r_wet) * Fv[i]) : c_fric));
            a = add(a, mul(S.f_ext[b + i], np.w));
            if (!x.o.warmup) a = add(mul(wind, ch.c_wind), a);
            if (ch.k_stiff > 0.0f) a = sub(a, mul(sub(vi, vprev), k1 ? Fv[i] : (1.0f - ch.r_air)));
            float D = np.w - ((np.w - 1.0f) * np.eta);
            invD[i] = 1.0f / D;
            acc[i] = mul(a, invD[i]);
        }
        // 刚度回复遍
        if (ch.k_stiff > 0.0f) {
            M4 M = build_root_basis(Mp, hadamard(ch.t_local, s), ch.a_base);
            V3 cprev = S.p[b];
            for (uint32_t i = 1; i < N; ++i) {
                const NodeParam& np = x.m.node(c, i);
                const V3 pi = S.p[b + i], vi = S.v[b + i];
                if (ch.passive_stiff) {
                    // C3：标架旋转严格沿静止局部向量 np.r_rest 递推，平移锚定于 cprev；
                    // 既彻底切断变形父段旋转正反馈，又使中下段目标点随上游实际位置平移（绕裙不顶牛）。
                    M.m[3] = cprev.x; M.m[7] = cprev.y; M.m[11] = cprev.z;
                    V3 T = transform_point(M, np.r_rest);
                    V3 Praw = add(pi, add(vi, acc[i]));
                    float ki = clamp(invD[i] * (k1 ? Kv[i] : ch.k_stiff), 0.0f, 1.0f);
                    keff[i] = ki;
                    V3 da = mul(sub(T, Praw), ki);
                    acc[i] = add(acc[i], da);
                    V3 Pp = add(Praw, da);
                    bool unused;
                    M = aim_segment(M, np.r_rest, np.axis, false, np.hmin, np.hmax, &unused);
                    cprev = Pp;
                } else {
                    V3 T = transform_point(M, np.r_rest);
                    V3 P = limit(add(pi, add(vi, acc[i])), cprev, s.x * np.L);
                    V3 da = mul(invD[i], mul(sub(T, P), k1 ? Kv[i] : ch.k_stiff));
                    V3 a_old = acc[i];
                    acc[i] = add(acc[i], da);
                    V3 Pp = add(add(add(vi, a_old), da), pi);
                    bool unused;
                    M = aim_segment(M, inverse_point(M, Pp), np.axis, false, np.hmin, np.hmax, &unused);
                    M = translate_x(M, sqrt_f32(len2(sub(cprev, Pp))));
                    cprev = Pp;
                }
            }
        }
        // 显式推进
        for (uint32_t i = 1; i < N; ++i) {
            S.v[b + i] = add(S.v[b + i], acc[i]);
            S.p_prev[b + i] = S.p[b + i];
            S.p[b + i] = add(S.p[b + i], S.v[b + i]);
        }
        }  // 档案 1
        if (has_ext(x, ext::PT_K3)) {  // 上界初值 s_x·L_i
            for (uint32_t i = 1; i < N; ++i) Lmax[i] = s.x * x.m.node(c, i).L;
            ext::K3View v{ext::K3_PHASE_B, N, dt, s.x, &S.p[b], Lmax, nullptr};
            call_ext(x, ext::PT_K3, c, &v);
            k3 = true;
        }
    } else {
        for (uint32_t i = 1; i < N; ++i) S.p_prev[b + i] = S.p[b + i];
    }
    if (k3_out) *k3_out = k3;
    // 反向长度限幅（K3：用 L_max,i+1 取代 s_x·L_i+1）
    for (uint32_t i = N - 1; i-- > 1;) {
        const NodeParam& nx = x.m.node(c, i + 1);
        V3 lim_p = limit(S.p[b + i], S.p[b + i + 1], k3 ? Lmax[i + 1] : s.x * nx.L);
        if (ch.passive_stiff) {
            S.p[b + i] = add(S.p[b + i], mul(sub(lim_p, S.p[b + i]), 1.0f - keff[i]));
        } else {
            S.p[b + i] = lim_p;
        }
    }
    // 分阶段群组管线的前向处理
    if (group_branch) {
        const float yb = ground_base(x, c);
        for (uint32_t i = 1; i < N; ++i) {
            const NodeParam& np = x.m.node(c, i);
            if (dt > 0.0f && dt != 1.0f && x.inst->profile_version != MIYURA_PROFILE_VERSION_2) {
                V3 d = sub(S.p[b + i], S.p_prev[b + i]);
                float L = sqrt_f32(len2(d));
                if (L >= k::TAU_MIN) {
                    float sinv = 1.0f / L;
                    V3 dh = V3{sinv * d.x, sinv * d.y, sinv * d.z};
                    S.p[b + i] = add(S.p_prev[b + i], mul(L * dt, dh));
                }
            }
            S.p[b + i] = limit(S.p[b + i], S.p[b + i - 1], k3 ? Lmax[i] : s.x * np.L);
            ground_project(x, c, i, yb);
        }
    }
    S.flag(c, CF_PENDING_ADVANCE) = 0;
}

// ---------------------------------------------------------------- 地面
float ground_base(const Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    const MiyuraGroundRect& g = x.cc(c).ground_rect;
    const V3 p0 = x.S.p[ch.flat];
    const float r0 = ch.r0;
    bool inside = (p0.x >= (g.x_min - r0)) && (p0.z >= (g.z_min - r0)) && (p0.x <= ((g.x_min + g.dx) + r0)) &&
                  (p0.z <= ((g.z_min + g.dz) + r0));
    return inside ? (g.y_in + r0) : (g.y_out + r0);
}

void ground_project(Ctx& x, uint32_t c, uint32_t i, float y_base) {
    const ChainParam& ch = x.m.chains[c];
    const NodeParam& np = x.m.node(c, i);
    StateView& S = x.S;
    const uint32_t j = ch.flat + i;
    float y_thr = y_base + np.r;
    if (!(y_thr > S.p[j].y)) return;
    x.count(c, ST_GROUND_PROJ, 1);  // #6
    S.p[j].y = y_thr;
    V3 d = sub(S.p[j], S.p[j - 1]);
    float q = len2(d);
    float Ld = sqrt_f32(q);
    if (q > k::EPS_GEOM && Ld >= k::TAU_MIN) {
        float inv = 1.0f / Ld;
        V3 dh = mul(inv, d);
        S.p[j] = add(S.p[j - 1], mul(np.L, dh));
    }
    S.p_prev[j] = S.p[j];
    S.v[j] = v3_zero();
    S.hit_count[j] = S.hit_count[j] + 1.0f;
}

// ----------------------------------------------------------------
// 局部方向 v 按 axis 分解为双轴角
void aim_decompose(V3 v, uint8_t axis, float* th0_out, float* th1_out) {
    float th0, th1;
    if (axis == 0) {
        th1 = atan2_f32(v.y, v.x);
        float xx = v.x * v.x, yy = v.y * v.y;
        th0 = atan2_f32(-v.z, sqrt_f32(xx + yy));
    } else {
        th0 = atan2_f32(-v.z, v.x);
        float xx = v.x * v.x, zz = v.z * v.z;
        th1 = atan2_f32(v.y, sqrt_f32(xx + zz));
    }
    *th0_out = th0;
    *th1_out = th1;
}

// H1、得到第 3 步结果 (t0, t1)
void aim_angles(V3 v, uint8_t axis, bool clamp_on, const float hmin[2], const float hmax[2], bool* is_clamped,
                const AimMid* mid, bool* is_clamped_ext, float* t0_out, float* t1_out) {
    float th0, th1;
    aim_decompose(v, axis, &th0, &th1);
    if (is_clamped_ext) *is_clamped_ext = false;
    if (mid) mid->fn(mid->ctx, v, &th0, &th1, is_clamped_ext);  // H1：
    float t0 = th0, t1 = th1;
    *is_clamped = false;
    if (clamp_on) {
        t0 = clamp(th0, hmin[0], hmax[0]);
        t1 = clamp(th1, hmin[1], hmax[1]);
        *is_clamped = (th0 != t0) || (th1 != t1);
    }
    *t0_out = t0;
    *t1_out = t1;
}

// 以 (t0, t1) 旋转标架 M
M4 aim_build(const M4& M, uint8_t axis, float t0, float t1) {
    float c0 = cos_f32(t0), s0 = sin_f32(t0), c1 = cos_f32(t1), s1 = sin_f32(t1);
    if (axis == 0) return rot_y_right(rot_z_right(M, c1, s1), c0, s0);
    return rot_z_right(rot_y_right(M, c0, s0), c1, s1);
}

M4 aim_segment(const M4& M, V3 v, uint8_t axis, bool clamp_on, const float hmin[2], const float hmax[2],
               bool* is_clamped, const AimMid* mid, bool* is_clamped_ext) {
    float t0, t1;
    aim_angles(v, axis, clamp_on, hmin, hmax, is_clamped, mid, is_clamped_ext, &t0, &t1);
    return aim_build(M, axis, t0, t1);
}

// ---------------------------------------------------------------- 关节头对齐矩阵写回
namespace {
// H1 在 aim_segment 内的回调桥：构造 H1View、调度、取回 (θ0, θ1) 与 is_clamped_ext
struct H1Bridge {
    Ctx* x;
    uint32_t chain;
    uint32_t node;
    const NodeParam* np;
};
void h1_mid(void* ctx, V3 v, float* th0, float* th1, bool* ext_flag) {
    H1Bridge& hb = *static_cast<H1Bridge*>(ctx);
    ext::H1View hv{};
    hv.chain = hb.chain;
    hv.node = hb.node;
    hv.axis = hb.np->axis;
    hv.v = v;
    hv.box_min[0] = hb.np->hmin[0];
    hv.box_min[1] = hb.np->hmin[1];
    hv.box_max[0] = hb.np->hmax[0];
    hv.box_max[1] = hb.np->hmax[1];
    hv.theta[0] = *th0;
    hv.theta[1] = *th1;
    hv.is_clamped_ext = false;
    call_ext(*hb.x, ext::PT_H1, hb.chain, &hv);
    *th0 = hv.theta[0];
    *th1 = hv.theta[1];
    if (ext_flag) *ext_flag = hv.is_clamped_ext;
}

// 第 2、3 项：θ(m) 的候选位置 X(m) 及穿入判据 pen(m)
bool hy_pen(const Ctx& x, uint32_t c, uint32_t i, const M4& Mcur, uint8_t axis, const float th[2], const float tc[2],
            float m, float Lout, float ybase, float lx, float rx) {
    const float a0 = th[0] + (m * (tc[0] - th[0]));
    const float a1 = th[1] + (m * (tc[1] - th[1]));
    const M4 Ms = aim_build(Mcur, axis, a0, a1);
    const V3 X = translation(translate_x(Ms, Lout));
    const float y_thr = ybase + x.m.node(c, i).r;  // (a) 地面
    if (y_thr > X.y) return true;
    if (lx > 0.0f && i + 1u == x.m.chains[c].N) {  // (a) 增补：末节点纳入 X12 代理点
        if ((ybase + rx) > translation(translate_x(Ms, Lout + lx)).y) return true;
    }
    return hinge_pen_static(x, c, i, translation(Mcur), X);  // (b)(c)
}

// （铰链让步）。调用方已判定 Δt_eff > 0、非阶段 A 刷新、本节点 h2_forced == 0。
// v 为节点 i 的局部方向（的输入）；(t0, t1) 进入时为第 3 步与 H2 之后的角度，让步时被 θ(lo) 覆盖。
bool hinge_yield(const Ctx& x, uint32_t c, uint32_t i, const M4& Mcur, V3 v, float Lout, float ybase, float lx, float rx,
                 float* t0, float* t1) {
    const NodeParam& np = x.m.node(c, i);
    float th[2];
    aim_decompose(v, np.axis, &th[0], &th[1]);  // 的结果（H1 与盒形夹紧之前）
    const float tc[2] = {*t0, *t1};
    if (!((tc[0] != th[0]) || (tc[1] != th[1]))) return false;
    if (!hy_pen(x, c, i, Mcur, np.axis, th, tc, 1.0f, Lout, ybase, lx, rx)) return false;
    if (hy_pen(x, c, i, Mcur, np.axis, th, tc, 0.0f, Lout, ybase, lx, rx)) return false;
    float lo = 0.0f, hi = 1.0f;
    for (int it = 0; it < 24; ++it) {  // 第 4 项：固定 24 次二分
        const float mid = (lo + hi) * 0.5f;
        if (hy_pen(x, c, i, Mcur, np.axis, th, tc, mid, Lout, ybase, lx, rx)) hi = mid;
        else lo = mid;
    }
    *t0 = th[0] + (lo * (tc[0] - th[0]));
    *t1 = th[1] + (lo * (tc[1] - th[1]));
    return true;
}

// H2 视图的身体判据回调
struct BodyPenCtx {
    const Ctx* x;
    uint32_t c, i;
    const M4* Mcur;
    uint8_t axis;
    float L;
};
bool body_pen_cb(const void* core, float t0, float t1) {
    const BodyPenCtx& b = *static_cast<const BodyPenCtx*>(core);
    const V3 X = translation(translate_x(aim_build(*b.Mcur, b.axis, t0, t1), b.L));
    return hinge_pen_static(*b.x, b.c, b.i, translation(*b.Mcur), X);
}

// 角盒内可行端 θ*（以局部法向 nl 求，区间与 best 规则逐字相同）
void box_best(uint8_t axis, const float th_c[2], const float bmin[2], const float bmax[2], V3 nl, float ts[2]) {
    const float kElev = 1.57079637f, kAzim = 3.14159274f;
    float lo_k[2], hi_k[2];
    for (int kk = 0; kk < 2; ++kk) {
        const bool elev = (axis == 0) ? (kk == 0) : (kk == 1);
        const float l = elev ? -kElev : -kAzim, u = elev ? kElev : kAzim;
        lo_k[kk] = (bmin[kk] > l) ? bmin[kk] : l;
        hi_k[kk] = (bmax[kk] < u) ? bmax[kk] : u;
        if (!(lo_k[kk] <= hi_k[kk])) lo_k[kk] = hi_k[kk] = th_c[kk];
    }
    auto best = [&](float phi, int kk, auto f) {
        if (phi >= lo_k[kk] && phi <= hi_k[kk]) return phi;
        const float flo = f(lo_k[kk]), fhi = f(hi_k[kk]);
        return (fhi > flo) ? hi_k[kk] : lo_k[kk];
    };
    if (axis == 0) {
        auto f1 = [&](float t) { return (nl.x * cos_f32(t)) + (nl.y * sin_f32(t)); };
        ts[1] = best(atan2_f32(nl.y, nl.x), 1, f1);
        const float gs = f1(ts[1]);
        auto f0 = [&](float t) { return (gs * cos_f32(t)) - (nl.z * sin_f32(t)); };
        ts[0] = best(atan2_f32(-nl.z, gs), 0, f0);
    } else {
        auto f0 = [&](float t) { return (nl.x * cos_f32(t)) - (nl.z * sin_f32(t)); };
        ts[0] = best(atan2_f32(-nl.z, nl.x), 0, f0);
        const float hs = f0(ts[0]);
        auto f1 = [&](float t) { return (hs * cos_f32(t)) + (nl.y * sin_f32(t)); };
        ts[1] = best(atan2_f32(nl.y, hs), 1, f1);
    }
}

// （地面最后写者）。调用方已判定：非阶段 A 刷新、Δt_eff > 0、GROUND_FINAL_CLAMP、h2_forced == 0。
// (t0, t1) 进入时为将用于角度；返回 true 时已被覆盖。lx / rx 为代理点参数（lx == 0 表示无）。
bool ground_final(const Ctx& x, uint32_t c, uint32_t i, const M4& Mcur, uint8_t axis, const float bmin[2],
                  const float bmax[2], float L, float yb, float lx, float rx, float* t0, float* t1) {
    const float ythr = yb + x.m.node(c, i).r;
    const bool px = (lx > 0.0f) && (i + 1u == x.m.chains[c].N);
    const float yx = yb + rx;
    const V3 P = translation(Mcur);
    auto gpen = [&](const float th[2]) {
        const M4 Ms = aim_build(Mcur, axis, th[0], th[1]);
        if (ythr > translation(translate_x(Ms, L)).y) return true;
        return px && (yx > translation(translate_x(Ms, L + lx)).y);
    };
    auto bpen = [&](const float th[2]) {
        return hinge_pen_static(x, c, i, P, translation(translate_x(aim_build(Mcur, axis, th[0], th[1]), L)));
    };
    const float tc[2] = {*t0, *t1};
    if (!gpen(tc)) return false;
    const V3 nl = inverse_vector(Mcur, V3{0.0f, 1.0f, 0.0f});
    float tau = (ythr - P.y) / L;
    if (px) {
        const float tx = (yx - P.y) / (L + lx);
        tau = (tau >= tx) ? tau : tx;
    }
    float ts[2];
    box_best(axis, tc, bmin, bmax, nl, ts);
    auto bisect = [&](bool guard, float out[2]) {
        float lo = 0.0f, hi = 1.0f;
        for (int it = 0; it < 24; ++it) {
            const float m = (lo + hi) * 0.5f;
            const float th[2] = {tc[0] + (m * (ts[0] - tc[0])), tc[1] + (m * (ts[1] - tc[1]))};
            const bool ok = !gpen(th) && (!guard || !bpen(th));
            if (ok) hi = m;
            else lo = m;
        }
        if (hi == 1.0f) {  // θ^hi 在 hi == 1.0f 时即 θ*（同）
            out[0] = ts[0];
            out[1] = ts[1];
        } else {
            out[0] = tc[0] + (hi * (ts[0] - tc[0]));
            out[1] = tc[1] + (hi * (ts[1] - tc[1]));
        }
    };
    float th[2];
    if (!gpen(ts) && !bpen(ts)) {
        bisect(true, th);  // 第 5(a) 项
    } else if (!gpen(ts)) {
        bisect(false, th);  // 第 5(b) 项：地面优先于身体静态体
    } else {
        V3 dir;
        if (tau <= 1.0f) {  // 第 5(c) 项：放宽角盒（τ' = min(τ + 1e-6f, 1)）
            const float tp = ((tau + 1e-6f) <= 1.0f) ? (tau + 1e-6f) : 1.0f;
            const float c0 = cos_f32(tc[0]), s0 = sin_f32(tc[0]), c1 = cos_f32(tc[1]), s1 = sin_f32(tc[1]);
            V3 u0 = (axis == 0) ? V3{c0 * c1, c0 * s1, -s0} : V3{c0 * c1, s1, (-s0) * c1};
            V3 w = sub(u0, mul(dot(u0, nl), nl));
            if (len2(w) <= 1e-6f) {
                u0 = V3{0.0f, 1.0f, 0.0f};
                w = sub(u0, mul(dot(u0, nl), nl));
                if (len2(w) <= 1e-6f) {
                    u0 = V3{0.0f, 0.0f, 1.0f};
                    w = sub(u0, mul(dot(u0, nl), nl));
                }
            }
            const V3 wh = mul(1.0f / sqrt_f32(len2(w)), w);
            dir = add(mul(tp, nl), mul(sqrt_f32(1.0f - (tp * tp)), wh));
        } else {  // 第 5(d) 项：几何不可达，取向上
            dir = nl;
        }
        aim_decompose(dir, axis, &th[0], &th[1]);
    }
    *t0 = th[0];
    *t1 = th[1];
    return true;
}
}  // namespace

// 扩展点：H1 在与规格之间（仅非阶段 A 刷新）；K3 下限在（仅 dt > 0.0f 且非阶段 A 刷新）。
// 扩展表为空时 h1/k3 为假：本函数与 v1 逐位相同（仍用 s_x·L_i，写回判据中 ext_clamped 恒假）。
void joint_writeback(Ctx& x, uint32_t c, const M4& Mp, bool stage_a_refresh, float dt, StageEAux* aux) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const V3 s = x.scale(c);
    const bool h1 = !stage_a_refresh && has_ext(x, ext::PT_H1);
    const bool k3 = !stage_a_refresh && dt > 0.0f && has_ext(x, ext::PT_K3);
    const bool h2 = !stage_a_refresh && has_ext(x, ext::PT_H2);
    const bool hy = !stage_a_refresh && ch.hinge_yield != 0;      // 两条管线；阶段 A 刷新不执行
    const bool gfc = !stage_a_refresh && dt > 0.0f && ch.ground_final != 0;
    const float hy_ybase = ((hy && dt > 0.0f) || gfc) ? ground_base(x, c) : 0.0f;  // (a) /：本步阶段 E 的
    const float px_len = aux ? aux->proxy_len : 0.0f, px_r = aux ? aux->proxy_r : 0.0f;
    if (aux) aux->any_gforced = false;
    bool lmin_ready = false;
    float Lmin[MIYURA_MAX_NODES_PER_CHAIN];
    M4 Mcur = build_root_basis(Mp, hadamard(ch.t_local, s), ch.a_base);
    DiagTrack& dtk = x.inst->dtrack;
    const bool drec = dtk.on && !stage_a_refresh;  // 族 3、4、6：本步记录（只读）
    if (drec) {
        dtk.jw_ran[c] = 1;
        dtk.root_basis[c] = Mcur;
        // 族 5：截面标架在本子步内冻结，取本次阶段 E 写回之前的矩阵
        std::memcpy(&dtk.mat_frozen[b], &S.mat_u[b], sizeof(M4) * ch.N);
    }
    for (uint32_t i = 1; i < ch.N; ++i) {
        const NodeParam& np = x.m.node(c, i);
        V3 v = inverse_point(Mcur, S.p[b + i]);
        bool clamped;
        bool ext_clamped = false;
        bool h2_forced = false;     // 每个节点开始时为假，只有 H2 可置真
        bool yield_forced = false;  // 增补二：每个节点开始时为假，只有可置真
        bool ground_forced = false;  // 每个节点开始时为假，只有可置真
        float ut0 = 0.0f, ut1 = 0.0f;  // 实际所用角度（族 4）
        M4 Mseg;
        if (h2 || hy || gfc) {
            // H2 / 路径：第 3 步之后先按规格求 L_out（与角度无关），交 H2 改选方向、再按规格让步，
            // 最后构造 M_seg。运算次序与下方旧路径逐项相同（第 3 步 → K3 下限 →→ 构造），仅在第 3、4 步之间插入。
            float t0, t1;
            if (h1) {
                H1Bridge hb{&x, c, i, &np};
                AimMid mid{h1_mid, &hb};
                aim_angles(v, np.axis, true, np.hmin, np.hmax, &clamped, &mid, &ext_clamped, &t0, &t1);
            } else {
                aim_angles(v, np.axis, true, np.hmin, np.hmax, &clamped, nullptr, nullptr, &t0, &t1);
            }
            float q2 = len2(sub(S.p[b + i], S.p[b + i - 1]));
            if (k3 && !lmin_ready) {
                for (uint32_t j = 1; j < ch.N; ++j) Lmin[j] = s.x * x.m.node(c, j).L;
                ext::K3View kv{ext::K3_PHASE_E_LMIN, ch.N, dt, s.x, &S.p[b], nullptr, Lmin};
                call_ext(x, ext::PT_K3, c, &kv);
                lmin_ready = true;
            }
            const float Ld2 = k3 ? Lmin[i] : s.x * np.L;
            const float Lo2 = (q2 < (Ld2 * Ld2)) ? Ld2 : sqrt_f32(q2);
            if (h2) {
                const BodyPenCtx bctx{&x, c, i, &Mcur, np.axis, Lo2};
                ext::H2View hv{c, i, np.axis, {np.hmin[0], np.hmin[1]}, {np.hmax[0], np.hmax[1]}, {t0, t1}, &Mcur, Lo2, dt,
                               &S.p[b], ch.N, false, body_pen_cb, &bctx};
                call_ext(x, ext::PT_H2, c, &hv);
                if (hv.forced) {
                    t0 = hv.theta[0];
                    t1 = hv.theta[1];
                    h2_forced = true;
                }
            }
            if (hy && dt > 0.0f && !h2_forced)
                yield_forced = hinge_yield(x, c, i, Mcur, v, Lo2, hy_ybase, px_len, px_r, &t0, &t1);
            if (gfc && !h2_forced)
                ground_forced = ground_final(x, c, i, Mcur, np.axis, np.hmin, np.hmax, Lo2, hy_ybase, px_len, px_r, &t0, &t1);
            Mseg = aim_build(Mcur, np.axis, t0, t1);
            ut0 = t0;
            ut1 = t1;
        } else if (h1) {
            // aim_segment 的分步形式（逐项同式），以便取出实际所用角度
            H1Bridge hb{&x, c, i, &np};
            AimMid mid{h1_mid, &hb};
            aim_angles(v, np.axis, true, np.hmin, np.hmax, &clamped, &mid, &ext_clamped, &ut0, &ut1);
            Mseg = aim_build(Mcur, np.axis, ut0, ut1);
        } else {
            aim_angles(v, np.axis, !stage_a_refresh, np.hmin, np.hmax, &clamped, nullptr, nullptr, &ut0, &ut1);
            Mseg = aim_build(Mcur, np.axis, ut0, ut1);
        }
        if (drec) {  // 族 4：max(θ_min − θ, θ − θ_max, 0)，两轴取大
            float ex = 0.0f;
            const float th[2] = {ut0, ut1};
            for (int a = 0; a < 2; ++a) {
                const float lo = np.hmin[a] - th[a], hi = th[a] - np.hmax[a];
                if (lo > ex) ex = lo;
                if (hi > ex) ex = hi;
            }
            dtk.hexc[b + i] = ex;
        }
        if (clamped) x.count(c, ST_HINGE_CLAMP, 1);  // #7：仅 is_clamped_box；不统计压缩、不统计 H1 命中
        S.mat_u[b + i - 1] = Mseg;
        S.mat_s[b + i - 1] = scale_mat(Mseg, s);
        float q = len2(sub(S.p[b + i], S.p[b + i - 1]));
        if (k3 && !lmin_ready) {  // 每链一次：第一个非根节点之前（H1 之后），下限由扩展当场重算
            for (uint32_t j = 1; j < ch.N; ++j) Lmin[j] = s.x * x.m.node(c, j).L;
            ext::K3View kv{ext::K3_PHASE_E_LMIN, ch.N, dt, s.x, &S.p[b], nullptr, Lmin};
            call_ext(x, ext::PT_K3, c, &kv);
            lmin_ready = true;
        }
        float Ldes = k3 ? Lmin[i] : s.x * np.L;
        if (drec) dtk.ldes[b + i] = Ldes;  // 族 3：本步所用 L_des（含 K3 衔接）
        float qdes = Ldes * Ldes;
        bool compressed = q < qdes;
        float Lout = compressed ? Ldes : sqrt_f32(q);
        M4 Mnext = translate_x(Mseg, Lout);
        if (aux) {
            aux->gforced[i] = ground_forced ? 1 : 0;
            if (ground_forced) aux->any_gforced = true;
        }
        if (!stage_a_refresh && (clamped || ext_clamped || compressed || h2_forced || yield_forced || ground_forced)) {
            if (ch.zero_inject) {
                // 写回位移 d 同步平移上一位置，并携带同链下游节点 k = i+1..N-1（位置与上一位置）做同量平移，
                // 之后再处理第 i+1 节：夹紧不注入速度，下游相对角与骨长保持。
                const V3 pn = translation(Mnext);
                const V3 d = sub(pn, S.p[b + i]);
                S.p[b + i] = pn;
                S.p_prev[b + i] = add(S.p_prev[b + i], d);
                for (uint32_t k2 = i + 1; k2 < ch.N; ++k2) {
                    S.p[b + k2] = add(S.p[b + k2], d);
                    S.p_prev[b + k2] = add(S.p_prev[b + k2], d);
                }
            } else {
                S.p[b + i] = translation(Mnext);
            }
            if (drec) {  // 码 15 / 16 / 14；ZERO_INJECT 下游平移记 14
                dmark_node(x.inst, S, b + i,
                           h2_forced ? WR_H2 : (ground_forced ? WR_GROUND_FINAL : (yield_forced ? WR_YIELD : WR_HINGE)));
                for (uint32_t k2 = i + 1; k2 < ch.N; ++k2) dmark_node(x.inst, S, b + k2, WR_HINGE);
            }
        }
        Mcur = Mnext;
    }
    S.mat_u[b + ch.N - 1] = Mcur;
    S.mat_s[b + ch.N - 1] = scale_mat(Mcur, s);
    if (ch.has_terminal) {
        M4 Mt = translate_x(Mcur, s.x * ch.L_term);
        S.term_u[ch.terminal_index] = Mt;
        S.term_s[ch.terminal_index] = scale_mat(Mt, s);
    }
}

// ---------------------------------------------------------------- 速度限幅与恢复姿态写回
void velocity_writeback(Ctx& x, uint32_t c, const M4& Mp, float dt, const StageEAux* aux) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const float f_col = (1.0f - ch.r_wet) * ch.mu;
    float vmax;
    if (x.inst->profile_version == MIYURA_PROFILE_VERSION_2) vmax = 0.2f;  // V 恒为 0.2f
    else if (dt < 1.0f) vmax = 0.2f / (2.0f - dt);
    else vmax = k::V_MAX0;
    const float vmax2 = vmax * vmax;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const uint32_t j = b + i;
        V3 v;
        if (dt > 0.0f) {
            float sinv = 1.0f / dt;
            v = mul(sub(S.p[j], S.p_prev[j]), sinv);
        } else {
            v = v3_zero();
        }
        if (S.hit_count[j] > 0.0f) {
            const float kk = (S.friction[j] < f_col) ? S.friction[j] : f_col;  // 相等取 f_col
            v = mul(kk, v);
        }
        if (has_ext(x, ext::PT_V1)) {  // active_c 才进入本函数
            ext::V1View vv{c, i, dt, S.hit_count[j], &v, x.scale(c).x};
            call_ext(x, ext::PT_V1, c, &vv);
        }
        if (aux && aux->any_gforced && aux->gforced[i] && v.y < 0.0f) v.y = 0.0f;  // 增补：只清向下分量
        if (len2(v) > vmax2) {
            x.count(c, ST_SPEED_CAP, 1);  // #8
            v = mul(vmax / sqrt_f32(len2(v)), v);
        }
        S.v[j] = v;
        S.p_rst[j] = inverse_point(Mp, S.p[j]);
        S.v_rst[j] = inverse_vector(Mp, v);
    }
}

// ---------------------------------------------------------------- 阶段 F.1
void cleanup_f1(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    if (x.inst->dtrack.on) x.inst->dtrack.reset_done[c] = S.flag(c, CF_RESET_DONE);  // 族 8
    S.flag(c, CF_MOVE_CANCEL_DONE) = 0;
    S.flag(c, CF_RESET_REQ) = 0;
    S.flag(c, CF_RESET_DONE) = 0;
    S.mc_override[c] = 0.0f;
    S.flag(c, CF_PENDING_ADVANCE) = 1;
    S.m_prev[c] = hist_matrix(x, c);
    for (uint32_t i = 0; i < ch.N; ++i) {
        S.hit_count[ch.flat + i] = 0.0f;
        S.friction[ch.flat + i] = 1.0f;
    }
    if (!x.o.warmup)
        for (uint32_t i = 1; i < ch.N; ++i) S.f_ext[ch.flat + i] = v3_zero();
}

// ---------------------------------------------------------------- 单链顺序管线
void run_single_chain(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const V3 s = x.scale(c);
    const float dt = x.chain_dt(c);
    const M4 Mp = parent_matrix(x, c);  // 单链子链只在阶段 A 读一次
    stage_a(x, c, Mp);
    dmark_chain(x.inst, S, c, WR_A);
    refresh_collision_cache(x, c);
    float lmax[MIYURA_MAX_NODES_PER_CHAIN];
    bool k3 = false;
    stage_b_motion(x, c, Mp, dt, false, lmax, &k3);
    dmark_chain(x.inst, S, c, WR_B);
    const bool active = (S.flag(c, CF_RESET_REQ) != 0) || (dt > 0.0f);
    if (active) {
        const MiyuraChainFrameControl& cc = x.cc(c);
        const float yb = ground_base(x, c);
        for (uint32_t i = 1; i < ch.N; ++i) {
            const NodeParam& np = x.m.node(c, i);
            if (dt > 0.0f && dt != 1.0f && x.inst->profile_version != MIYURA_PROFILE_VERSION_2) {
                V3 d = sub(S.p[b + i], S.p_prev[b + i]);
                float L = sqrt_f32(len2(d));
                if (L >= k::TAU_MIN) {
                    float sinv = 1.0f / L;
                    V3 dh = V3{sinv * d.x, sinv * d.y, sinv * d.z};
                    S.p[b + i] = add(S.p_prev[b + i], mul(L * dt, dh));
                }
            }
            S.p[b + i] = limit(S.p[b + i], S.p[b + i - 1], k3 ? lmax[i] : s.x * np.L);  // 前驱限幅（K3 上界）
            dmark_node(x.inst, S, b + i, WR_SC_LIMIT);
            if (dt > 0.0f) {
                point_collide_dynamic(x, c, i);
                dmark_node(x.inst, S, b + i, WR_DYN);
                if (has_ext(x, ext::PT_C_INLINE)) {
                    run_c_inline(x, c, i, dt);  // 动态附加点之后、skip_static_collision 之前
                }
                if (cc.skip_static_collision == 0) {
                    if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, c, i, np.r);
                    point_collide_cache(x, c, 0, c, i, np.r);
                    dmark_node(x.inst, S, b + i, WR_STATIC_PT);
                }
                if (i + 1u == ch.N && has_ext(x, ext::PT_Q1)) {  // 末节点静态点碰撞之后
                    ext::Q1View qv{c, dt, x.first_zero(c), &cc, s.x};
                    const uint32_t mk = b + i;
                    call_ext(x, ext::PT_Q1, c, &qv, &mk, 1u);
                }
            }
            ground_project(x, c, i, yb);
            dmark_node(x.inst, S, b + i, WR_GROUND);
        }
        StageEAux aux;
        if (dt > 0.0f && has_ext(x, ext::PT_Q2)) {  // 末节点之后
            ext::Q2View qv{c, dt, yb, x.first_zero(c), &cc, 0.0f, 0.0f, s.x};
            const uint32_t mk = b + ch.N - 1u;
            call_ext(x, ext::PT_Q2, c, &qv, &mk, 1u);
            aux.proxy_len = qv.proxy_len;
            aux.proxy_r = qv.proxy_radius;
        }
        joint_writeback(x, c, Mp, false, dt, &aux);
        velocity_writeback(x, c, Mp, dt, &aux);
    }
    cleanup_f1(x, c);
    if (x.o.single_chain_warm_dt) {  // Δt_warm ← max(1.0f, Δt_warm · 0.5f)
        float n = S.warm_dt[c] * 0.5f;
        S.warm_dt[c] = (n < 1.0f) ? 1.0f : n;
    }
}

// ---------------------------------------------------------------- 帧内核
void step_kernel(MiyuraInstance* inst, uint8_t* state, const FrameView& f, const KernelOpts& o) {
    Ctx x{inst, inst->model, make_state_view(inst->layout, state), f, o, o.pause ? 0.0f : o.dt};
    const Model& m = inst->model;
    diag_step_begin(x);  // 常规内部步开始清最后改写者码
    // 步骤 1：帧首准备；外力冲量缓存由本帧输入整体覆写（补充规定 1）
    for (uint32_t c = 0; c < m.M; ++c) {
        x.S.flag(c, CF_DONE) = 0;
        x.S.flag(c, CF_RESET_REQ) = x.reset_mode(c);
        const ChainParam& ch = m.chains[c];
        const MiyuraVec3* fx = x.cc(c).node_external_forces;
        for (uint32_t i = 1; i < ch.N; ++i)
            x.S.f_ext[ch.flat + i] = fx ? V3{fx[i - 1].x, fx[i - 1].y, fx[i - 1].z} : v3_zero();
    }
    // 步骤 2：分阶段群组循环
    if (m.any_group_chain) run_group_pipeline(x);
    // 步骤 3：单链顺序循环
    for (uint32_t c = 0; c < m.M; ++c) {
        if (x.S.flag(c, CF_DONE)) {
            x.S.flag(c, CF_DONE) = 0;
            continue;
        }
        run_single_chain(x, c);
    }
    // 步骤 4：帧尾朝向参考遍、扩展点 P4（全实例帧尾；表空为零操作）、completed_steps 加 1
    orient_refs_f2(x);
    for (uint32_t c = 0; c < m.M; ++c) x.S.flag(c, CF_DONE) = 0;
    if (has_ext(x, ext::PT_P4)) call_phase(x, ext::PT_P4, false, x.dt_eff);
    diag_step_end(x);  // 提交后残差（只读）
    if (o.increment_steps) *x.S.completed_steps += 1;
}

}  // namespace miyura
