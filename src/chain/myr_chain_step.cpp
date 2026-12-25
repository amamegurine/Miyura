// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "chain/myr_chain.h"

#include "collision/myr_collision.h"

namespace miyura {

void reset_chains_to_pose(const Model& m, const StateView& S, bool reset_to_pose) {
    for (uint32_t c = 0; c < m.chain_count; ++c) reset_chain_to_pose(m, S, c, reset_to_pose);
}

void reset_chain_to_pose(const Model& m, const StateView& S, uint32_t c, bool reset_to_pose) {
    {
        const ChainParam& ch = m.chains[c];
        const uint32_t b = ch.first_node;
        const uint32_t N = ch.node_count;
        const M4 M_root = S.root_target[ch.root_transform_slot];

        const NodeParam& nd0 = m.node(c, 0u);
        S.p[b] = transform_point(M_root, nd0.rest_local_pos);
        S.p_prev[b] = S.p[b];
        S.v[b] = v3_zero();
        S.side_sign[b] = 0;
        S.prev_seg_dir[b] = nd0.rest_unit_dir;

        M4 M_cur = M_root;
        M_cur.m[3] = S.p[b].x;
        M_cur.m[7] = S.p[b].y;
        M_cur.m[11] = S.p[b].z;

        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(c, i);
            V3 pi = transform_point(M_cur, nd.rest_local_pos);
            if (reset_to_pose && S.pin_active[b + i] != 0u) {
                pi = S.pin_pos[b + i];
            }
            S.p[b + i] = pi;
            S.p_prev[b + i] = pi;
            S.v[b + i] = v3_zero();
            S.side_sign[b + i] = 0;
            const V3 seg_w = sub(pi, S.p[b + i - 1u]);
            S.prev_seg_dir[b + i] = normalize_or(seg_w, transform_dir(M_cur, nd.rest_unit_dir));
            M_cur.m[3] = pi.x;
            M_cur.m[7] = pi.y;
            M_cur.m[11] = pi.z;
        }
        write_chain_matrices(m, S, c, M_root);
    }
}

namespace {

float chain_v_cap(const ChainParam& ch) { return (ch.flags & MIYURA_CHAIN_FLAG_SPEED_CAP) ? ch.max_speed_mps : 12.0f; }

void chain_hook(ExtHook hk, const Model& m, const StateView& S, uint32_t c, float h, const StepRuntimeOpts& opts,
                ChainContacts* contacts) {
    ExtCall x = ext_call(hk, m, S, opts, h);
    x.object = c;
    x.contacts = contacts;
    ext_dispatch(opts.ext, x);
}

}  // namespace

// Chain-first order: every chain runs all its stages before the next one. Phase order
// (only when a selected extension hooks BX1 or BX2): stages A and B of every chain, BX1, collision of every
// chain, BX2, stage E of every chain. Chains share no data, so both orders give the same bits when the hooks do
// nothing.
void step_chains_substep(const Model& m, const StateView& S, float h, const StepRuntimeOpts& opts) {
    ExtRuntime* rt = opts.ext;
    if (rt != nullptr && rt->barrier) {
        ChainContacts* cts = rt->contacts.data();
        const bool on_cp = rt->on(kHookCP), on_cc = rt->on(kHookCC);
        for (uint32_t c = 0; c < m.chain_count; ++c) {
            const ObjectWorld seen(m, S, opts, c, static_cast<uint32_t>(m.chains[c].root_transform_slot));
            integrate_chain(m, *seen.S, c, h, chain_v_cap(m.chains[c]), opts, cts[c]);
            if (on_cp) chain_hook(kHookCP, m, *seen.S, c, h, opts, nullptr);
        }
        if (rt->on(kHookBX1)) {
            ExtCall x = ext_call(kHookBX1, m, S, opts, h);
            ext_dispatch(rt, x);
        }
        for (uint32_t c = 0; c < m.chain_count; ++c) {
            const ObjectWorld seen(m, S, opts, c, static_cast<uint32_t>(m.chains[c].root_transform_slot));
            collide_chain(m, *seen.S, c, opts, cts[c]);
            if (on_cc) chain_hook(kHookCC, m, *seen.S, c, h, opts, &cts[c]);
        }
        if (rt->on(kHookBX2)) {
            ExtCall x = ext_call(kHookBX2, m, S, opts, h);
            x.contacts = cts;
            ext_dispatch(rt, x);
        }
        for (uint32_t c = 0; c < m.chain_count; ++c) {
            const ObjectWorld seen(m, S, opts, c, static_cast<uint32_t>(m.chains[c].root_transform_slot));
            constrain_chain(m, *seen.S, c, h, chain_v_cap(m.chains[c]), cts[c], opts);
        }
        return;
    }
    const bool on_cp = ext_on(opts, kHookCP), on_cc = ext_on(opts, kHookCC);
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        const float v_cap = chain_v_cap(m.chains[c]);
        ChainContacts contacts;
        const ObjectWorld seen(m, S, opts, c, static_cast<uint32_t>(m.chains[c].root_transform_slot));

        integrate_chain(m, *seen.S, c, h, v_cap, opts, contacts);
        if (on_cp) chain_hook(kHookCP, m, *seen.S, c, h, opts, nullptr);
        collide_chain(m, *seen.S, c, opts, contacts);
        if (on_cc) chain_hook(kHookCC, m, *seen.S, c, h, opts, &contacts);
        constrain_chain(m, *seen.S, c, h, v_cap, contacts, opts);
    }
}

}  // namespace miyura
