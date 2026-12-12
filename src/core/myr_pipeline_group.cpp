// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 分阶段群组管线（阶段 A 至 E + F.1）。
// 阶段优先、按链号升序；一律使用 x.dt_eff。
// 帧首准备、单链循环、F.2、completed_steps 由 step_kernel 负责。
#include "core/myr_collision.h"
#include "core/myr_residual.h"
#include "core/myr_stages.h"

namespace miyura {

void run_group_pipeline(Ctx& x) {
    const Model& m = x.m;
    StateView& S = x.S;
    const float dt = x.dt_eff;

    // 阶段 A
    for (uint32_t c = 0; c < m.M; ++c) {
        if (!m.chains[c].in_group) continue;
        stage_a(x, c, parent_matrix(x, c));
        dmark_chain(x.inst, S, c, WR_A);
    }
    if (has_ext(x, ext::PT_P1)) call_phase(x, ext::PT_P1, true, dt);  // P1：阶段 A 之后、阶段 B 之前

    // 阶段 B：仅 first_pass_priority == 1 的链，使用群组前向分支
    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group || ch.first_pass != 1) continue;
        stage_b_motion(x, c, parent_matrix(x, c), dt, true);
        dmark_chain(x.inst, S, c, WR_B);
    }

    // 阶段 B′：待推进标志仍激活的链集合非空时，按链序补推一遍
    {
        bool any = false;
        for (uint32_t c = 0; c < m.M; ++c)
            if (m.chains[c].in_group && S.flag(c, CF_PENDING_ADVANCE) != 0) any = true;
        if (any) {
            for (uint32_t c = 0; c < m.M; ++c) {
                if (!m.chains[c].in_group || S.flag(c, CF_PENDING_ADVANCE) == 0) continue;
                stage_b_motion(x, c, parent_matrix(x, c), dt, true);
                dmark_chain(x.inst, S, c, WR_B);
            }
        }
    }

    if (has_ext(x, ext::PT_P2)) call_phase(x, ext::PT_P2, true, dt);  // P2：阶段 B′（或被跳过的 B′）之后、阶段 C 之前

    // 阶段 C
    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group) continue;
        refresh_collision_cache(x, c);  // 无条件
        if (!(dt > 0.0f)) continue;
        const MiyuraChainFrameControl& cc = x.cc(c);
        for (uint32_t i = 1; i < ch.N; ++i) {
            const NodeParam& np = m.node(c, i);
            point_collide_dynamic(x, c, i);
            dmark_node(x.inst, S, x.idx(c, i), WR_DYN);
            if (has_ext(x, ext::PT_C_INLINE)) {
                run_c_inline(x, c, i, dt);  // 动态附加点之后、skip_static_collision 之前
            }
            if (cc.skip_static_collision != 0) continue;
            // 先同伴，使用当前链 c 的缓存与开关，写回 (c', j)
            for (uint32_t k = 0; k < np.comp_count; ++k) {
                const NodeRefI& cp = m.companions[np.comp_first + k];
                if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, cp.chain, cp.node, np.r, i);
                point_collide_cache(x, c, 0, cp.chain, cp.node, np.r, i);
                dmark_node(x.inst, S, x.idx(cp.chain, cp.node), WR_STATIC_PT);
            }
            // 再自身节点
            if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, c, i, np.r);
            point_collide_cache(x, c, 0, c, i, np.r);
            dmark_node(x.inst, S, x.idx(c, i), WR_STATIC_PT);
        }
        if (has_ext(x, ext::PT_Q1)) {  // 本链阶段 C 节点循环之后
            ext::Q1View qv{c, dt, x.first_zero(c), &cc, x.scale(c).x};
            const uint32_t mk = x.idx(c, ch.N - 1u);
            call_ext(x, ext::PT_Q1, c, &qv, &mk, 1u);
        }
    }

    // 阶段 D：条件判断在函数内部
    for (uint32_t c = 0; c < m.M; ++c)
        if (m.chains[c].in_group) segment_collide_chain(x, c);
    if (has_ext(x, ext::PT_P3)) {
        call_phase(x, ext::PT_P3, true, dt);  // P3：阶段 D 之后、阶段 E 之前
        // P3 之后的静态碰撞二次保护（仅对显式开启 POST_P3_STATIC 且本步非重置的链，复用阶段 C 缓存，零矩阵重算）
        if (dt > 0.0f) {
            for (uint32_t c = 0; c < m.M; ++c) {
                const ChainParam& ch = m.chains[c];
                if (!ch.in_group || ch.post_p3_static == 0) continue;
                if (S.flag(c, CF_RESET_DONE) != 0) continue;
                const MiyuraChainFrameControl& cc = x.cc(c);
                if (cc.skip_static_collision != 0) continue;
                // J1 接管点投影（X11 列出的链）；未接管时原样执行
                bool j1_points = false, j1_skip_segments = false;
                if (has_ext(x, ext::PT_J1)) {
                    ext::J1View jv{c, dt, x.first_zero(c), &cc, false, false};
                    call_ext(x, ext::PT_J1, c, &jv);
                    dmark_chain(x.inst, S, c, WR_C4);
                    j1_points = jv.handled;
                    j1_skip_segments = jv.handled && jv.skip_segments;
                }
                if (!j1_points) {
                    for (uint32_t i = 1; i < ch.N; ++i) {
                        const float r = m.node(c, i).r;
                        if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, c, i, r);
                        point_collide_cache(x, c, 0, c, i, r);
                    }
                    dmark_chain(x.inst, S, c, WR_C4);
                }
                if (!j1_skip_segments) segment_collide_self_static(x, c);
                dmark_chain(x.inst, S, c, WR_C4);
            }
        }
    }

    // 阶段 E + F.1
    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group) continue;
        const bool active = (S.flag(c, CF_RESET_REQ) != 0) || (dt > 0.0f);
        if (active) {
            // 入口重读 M_parent 并刷新 p0（引言）
            const M4 Mp = parent_matrix(x, c);
            S.p[ch.flat] = transform_point(Mp, hadamard(ch.t_local, x.scale(c)));
            // 跨链目标球推斥：仅保留最后一次命中，不计数、不改摩擦
            if (ch.target >= 0) {
                const uint32_t tc = static_cast<uint32_t>(ch.target);
                const ChainParam& tg = m.chains[tc];
                for (uint32_t i = 1; i < ch.N; ++i) {
                    const NodeParam& np = m.node(c, i);
                    const V3 pi = S.p[ch.flat + i];
                    V3 last = v3_zero();
                    bool any_hit = false;
                    for (uint32_t j = 1; j < tg.N; ++j) {
                        const float R = np.r + m.node(tc, j).r;
                        V3 dp;
                        if (point_sphere(pi, S.p[tg.flat + j], R, &dp)) {
                            last = dp;
                            any_hit = true;
                        }
                    }
                    S.p[ch.flat + i] = add(pi, last);
                    if (any_hit && x.first_zero(c)) S.p_prev[ch.flat + i] = add(S.p_prev[ch.flat + i], last);
                    if (any_hit) x.count(c, ST_TARGET_REPEL, 1);  // #5：每节点每步至多计 1
                }
                dmark_chain(x.inst, S, c, WR_TARGET);
            }
            // 保底地面投影（i = 1..N-1）
            const float yb = ground_base(x, c);
            for (uint32_t i = 1; i < ch.N; ++i) ground_project(x, c, i, yb);
            dmark_chain(x.inst, S, c, WR_GROUND);
            StageEAux aux;
            if (dt > 0.0f && has_ext(x, ext::PT_Q2)) {
                ext::Q2View qv{c, dt, yb, x.first_zero(c), &x.cc(c), 0.0f, 0.0f, x.scale(c).x};
                const uint32_t mk = x.idx(c, ch.N - 1u);
                call_ext(x, ext::PT_Q2, c, &qv, &mk, 1u);
                aux.proxy_len = qv.proxy_len;
                aux.proxy_r = qv.proxy_radius;
            }
            joint_writeback(x, c, Mp, false, dt, &aux);
            velocity_writeback(x, c, Mp, dt, &aux);
            if (has_ext(x, ext::PT_Z1)) {  // 阶段 E 末提交点
                ext::Z1View zv{c, dt, &x.cc(c)};
                call_ext(x, ext::PT_Z1, c, &zv);
                dmark_chain(x.inst, S, c, WR_C4);  // X11 的专码
            }
        }
        cleanup_f1(x, c);
        S.flag(c, CF_DONE) = 1;
    }
}

}  // namespace miyura
