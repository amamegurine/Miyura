// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "core/myr_stages.h"

namespace miyura {
namespace {

inline M4 to_m4(const MiyuraMat4x4& s) {
    M4 r;
    std::memcpy(r.m, s.m, sizeof r.m);
    return r;
}

void build_initial_pose(Ctx& x, uint32_t c) {
    const ChainParam& ch = x.m.chains[c];
    StateView& S = x.S;
    const uint32_t b = ch.flat;
    const V3 s = x.scale(c);
    const M4 Mp = parent_matrix(x, c);

    refresh_collision_cache(x, c);

    const V3 p0 = transform_point(Mp, hadamard(ch.t_local, s));
    S.p[b] = p0;
    S.p_prev[b] = p0;
    S.v[b] = v3_zero();
    S.m_prev[c] = hist_matrix(x, c);

    const V3 ang = V3{ch.a_base.x + ch.a_init.x, ch.a_base.y + ch.a_init.y, ch.a_base.z + ch.a_init.z};
    const M4 Minit = build_root_basis(Mp, hadamard(ch.t_local, s), ang);
    V3 d = transform_dir(Minit, V3{1.0f, 0.0f, 0.0f});

    const float y_base = ground_base(x, c);

    const MiyuraChainFrameControl& cc = x.cc(c);

    V3 p_prev = p0;
    M4 Mcur = Minit;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const NodeParam& np = x.m.node(c, i);
        const uint32_t j = b + i;

        const float Ld = sqrt_f32(len2(d));
        if (Ld >= k::TAU_MIN) d = mul(1.0f / Ld, d);
        const float Lseg = s.x * np.L;
        V3 cand = add(p_prev, mul(Lseg, d));

        S.p[j] = cand;
        if (cc.enable_secondary_env == 1) point_collide_cache(x, c, 1, c, i, np.r);
        point_collide_cache(x, c, 0, c, i, np.r);
        cand = S.p[j];

        const float y_thr = y_base + np.r;
        if (cand.y < y_thr && y_thr < k::Y_SENTINEL) {
            cand.y = y_thr;
            V3 u = sub(cand, p_prev);
            const float Lu = sqrt_f32(len2(u));
            if (Lu >= k::TAU_MIN) u = mul(1.0f / Lu, u);
            cand = add(p_prev, mul(Lseg, u));
        }

        S.p[j] = cand;
        S.v[j] = v3_zero();
        bool clamped;
        const M4 Mseg = aim_segment(Mcur, inverse_point(Mcur, cand), np.axis, true, np.hmin, np.hmax, &clamped);
        S.mat_u[j - 1] = Mseg;
        S.mat_s[j - 1] = scale_mat(Mseg, s);
        const float q = len2(sub(cand, p_prev));
        const float Ldes = s.x * np.L;
        const float qdes = Ldes * Ldes;
        const float Lout = (q < qdes) ? Ldes : sqrt_f32(q);
        const M4 Mnext = translate_x(Mseg, Lout);
        const V3 pn = translation(Mnext);
        S.p[j] = pn;
        S.p_prev[j] = pn;
        d = sub(pn, p_prev);
        p_prev = pn;
        Mcur = Mnext;
    }

    S.mat_u[b + ch.N - 1] = Mcur;
    S.mat_s[b + ch.N - 1] = scale_mat(Mcur, s);
    if (ch.has_terminal) {
        const M4 Mt = translate_x(Mcur, s.x * ch.L_term);
        S.term_u[ch.terminal_index] = Mt;
        S.term_s[ch.terminal_index] = scale_mat(Mt, s);
    }

    for (uint32_t i = 1; i < ch.N; ++i) {
        const uint32_t j = b + i;
        S.p_rst[j] = inverse_point(Mp, S.p[j]);
        S.v_rst[j] = v3_zero();
        S.hit_count[j] = 0.0f;
        S.friction[j] = 1.0f;
    }
}

}

void run_warmup(MiyuraInstance* inst, uint8_t* state, const FrameView& f, uint32_t rounds) {
    const Model& m = inst->model;
    uint8_t zero_reset[MIYURA_MAX_CHAINS];
    std::memset(zero_reset, 0, sizeof zero_reset);

    KernelOpts o;
    o.dt = 1.0f;
    o.pause = 0;
    o.warmup = true;
    o.increment_steps = false;
    o.reset_override = zero_reset;
    o.suppress_move_cancel_override = true;
    Ctx xi{inst, m, make_state_view(inst->layout, state), f, o, 1.0f};
    StateView& S = xi.S;

    for (uint32_t c = 0; c < m.M; ++c) {
        for (uint32_t t = 0; t < CF_COUNT; ++t) S.chain_flags[c * CF_COUNT + t] = 0;
        S.mc_override[c] = 0.0f;
        const ChainParam& ch = m.chains[c];
        const MiyuraVec3* fx = xi.cc(c).node_external_forces;
        for (uint32_t i = 1; i < ch.N; ++i)
            S.f_ext[ch.flat + i] = fx ? V3{fx[i - 1].x, fx[i - 1].y, fx[i - 1].z} : v3_zero();
    }

    for (uint32_t c = 0; c < m.M; ++c) build_initial_pose(xi, c);

    for (uint32_t c = 0; c < m.M; ++c) {
        S.flag(c, CF_DONE) = 0;
        S.flag(c, CF_PENDING_ADVANCE) = 1;
    }

    for (uint32_t c = 0; c < m.M; ++c)
        S.warm_dt[c] = (inst->profile_version == MIYURA_PROFILE_VERSION_2) ? 1.0f : k::WARM_DT0;
    *S.accumulator = 0.0f;
    *S.has_interp = 0;
    if (m.total_nodes) {
        std::memset(S.snap_pos, 0, sizeof(V3) * m.total_nodes);
        std::memset(S.snap_mu, 0, sizeof(M4) * m.total_nodes);
        std::memset(S.snap_ms, 0, sizeof(M4) * m.total_nodes);
    }
    if (m.total_terminals) {
        std::memset(S.snap_tu, 0, sizeof(M4) * m.total_terminals);
        std::memset(S.snap_ts, 0, sizeof(M4) * m.total_terminals);
    }
    for (uint32_t e = 0; e < m.M_ext; ++e) S.prev_ext[e] = to_m4(f.external_parent_transforms[e]);
    *S.has_prev_ext = 1;
    for (uint32_t k = 0; k < inst->ext.count; ++k) {
        const ext::ExtSlot& sl = inst->ext.slots[k];
        if (sl.d->on_initial_pose && sl.state_bytes)
            sl.d->on_initial_pose(inst, sl.params, sl.params_bytes, state + sl.state_offset, sl.state_bytes);
    }

    for (uint32_t r = 0; r < rounds; ++r) {
        for (uint32_t c = 0; c < m.M; ++c) {
            S.flag(c, CF_DONE) = 0;
            S.flag(c, CF_RESET_REQ) = 0;
        }
        Ctx xg{inst, m, make_state_view(inst->layout, state), f, o, 1.0f};
        if (m.any_group_chain) run_group_pipeline(xg);
        KernelOpts o1 = o;
        o1.single_chain_warm_dt = true;
        Ctx xs{inst, m, make_state_view(inst->layout, state), f, o1, 1.0f};
        for (uint32_t c = 0; c < m.M; ++c) {
            if (S.flag(c, CF_DONE)) {
                S.flag(c, CF_DONE) = 0;
                continue;
            }
            run_single_chain(xs, c);
        }
    }

    orient_refs_f2(xi);
    for (uint32_t c = 0; c < m.M; ++c) {
        S.flag(c, CF_DONE) = 0;
        S.flag(c, CF_PENDING_ADVANCE) = 1;
    }
}

}
