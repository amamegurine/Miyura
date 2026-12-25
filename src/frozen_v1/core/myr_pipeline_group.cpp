// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "core/myr_collision.h"
#include "core/myr_residual.h"
#include "core/myr_stages.h"

namespace miyura {

void run_group_pipeline(Ctx& x) {
    const Model& m = x.m;
    StateView& S = x.S;
    const float dt = x.dt_eff;

    for (uint32_t c = 0; c < m.M; ++c) {
        if (!m.chains[c].in_group) continue;
        stage_a(x, c, parent_matrix(x, c));
        dmark_chain(x.inst, S, c, WR_A);
    }
    if (has_ext(x, ext::PT_P1)) call_phase(x, ext::PT_P1, true, dt);

    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group || ch.first_pass != 1) continue;
        stage_b_motion(x, c, parent_matrix(x, c), dt, true);
        dmark_chain(x.inst, S, c, WR_B);
    }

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

    if (has_ext(x, ext::PT_P2)) call_phase(x, ext::PT_P2, true, dt);

    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group) continue;
        refresh_collision_cache(x, c);
        if (!(dt > 0.0f)) continue;
        const MiyuraChainFrameControl& cc = x.cc(c);
        for (uint32_t i = 1; i < ch.N; ++i) {
            const NodeParam& np = m.node(c, i);
            point_collide_dynamic(x, c, i);
            dmark_node(x.inst, S, x.idx(c, i), WR_DYN);
            if (has_ext(x, ext::PT_C_INLINE)) {
                run_c_inline(x, c, i, dt);
            }
            if (cc.skip_static_collision != 0) continue;
            for (uint32_t k = 0; k < np.comp_count; ++k) {
                const NodeRefI& cp = m.companions[np.comp_first + k];
                if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, cp.chain, cp.node, np.r, i);
                point_collide_cache(x, c, 0, cp.chain, cp.node, np.r, i);
                dmark_node(x.inst, S, x.idx(cp.chain, cp.node), WR_STATIC_PT);
            }
            if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, c, i, np.r);
            point_collide_cache(x, c, 0, c, i, np.r);
            dmark_node(x.inst, S, x.idx(c, i), WR_STATIC_PT);
        }
        if (has_ext(x, ext::PT_Q1)) {
            ext::Q1View qv{c, dt, x.first_zero(c), &cc, x.scale(c).x};
            const uint32_t mk = x.idx(c, ch.N - 1u);
            call_ext(x, ext::PT_Q1, c, &qv, &mk, 1u);
        }
    }

    for (uint32_t c = 0; c < m.M; ++c)
        if (m.chains[c].in_group) segment_collide_chain(x, c);
    if (has_ext(x, ext::PT_P3)) {
        call_phase(x, ext::PT_P3, true, dt);
        if (dt > 0.0f) {
            for (uint32_t c = 0; c < m.M; ++c) {
                const ChainParam& ch = m.chains[c];
                if (!ch.in_group || ch.post_p3_static == 0) continue;
                if (S.flag(c, CF_RESET_DONE) != 0) continue;
                const MiyuraChainFrameControl& cc = x.cc(c);
                if (cc.skip_static_collision != 0) continue;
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

    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        if (!ch.in_group) continue;
        const bool active = (S.flag(c, CF_RESET_REQ) != 0) || (dt > 0.0f);
        if (active) {
            const M4 Mp = parent_matrix(x, c);
            S.p[ch.flat] = transform_point(Mp, hadamard(ch.t_local, x.scale(c)));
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
                    if (any_hit) x.count(c, ST_TARGET_REPEL, 1);
                }
                dmark_chain(x.inst, S, c, WR_TARGET);
            }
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
            if (has_ext(x, ext::PT_Z1)) {
                ext::Z1View zv{c, dt, &x.cc(c)};
                call_ext(x, ext::PT_Z1, c, &zv);
                dmark_chain(x.inst, S, c, WR_C4);
            }
        }
        cleanup_f1(x, c);
        S.flag(c, CF_DONE) = 1;
    }
}

}
