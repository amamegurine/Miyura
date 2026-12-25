// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_ext_run.h"

#include <algorithm>

#include "chain/myr_chain.h"
#include "cloth/myr_cloth.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

const M4& interp_start(const ExtCall& x, uint32_t r) {
    const ExtRuntime& rt = *x.rt;
    if (rt.trunc_any && rt.trunc_root[r] != 0u) return x.S->root_target[r];
    return x.S->prev_root[r];
}

// x' = R1 (R0^T (x - t0)) + t1 and d' = R1 (R0^T d), for T0 -> T1.
struct Carry {
    M4 T0, T1;
    V3 pt(V3 p) const { return transform_point(T1, inverse_point(T0, p)); }
    V3 dir(V3 d) const { return transform_dir(T1, inverse_vector(T0, d)); }
    // left-multiply by T1 T0^-1: the rotation columns as directions, the translation as a point
    void mat(M4& o) const {
        const V3 t = pt(translation(o));
        for (int j = 0; j < 3; ++j) {
            const V3 col = dir(V3{o.m[j], o.m[4 + j], o.m[8 + j]});
            o.m[j] = col.x;
            o.m[4 + j] = col.y;
            o.m[8 + j] = col.z;
        }
        o.m[3] = t.x;
        o.m[7] = t.y;
        o.m[11] = t.z;
    }
};

Carry carry_of(const ExtCall& x, uint32_t r) { return Carry{interp_start(x, r), x.S->root_target[r]}; }

// A B for rigid A, B (columns of B as directions under A, its translation as a point).
M4 compose(const M4& A, const M4& B) {
    M4 o = B;
    Carry{m4_identity(), A}.mat(o);
    return o;
}

// The attach frame of real column c of sheet sh under root slot transform Mr and slot transforms (the frame
// whose motion moves the column's attach points).
M4 column_frame(const SheetColumnAttachParam& ca, const M4& Mr, const M4* Ms) {
    if (ca.slot < 0) return Mr;
    if (ca.rotation) return compose(*Ms, ca.root_in_slot);
    M4 F = Mr;
    const V3 d = sub(translation(*Ms), transform_point(Mr, ca.slot_in_root));
    F.m[3] = F.m[3] + d.x;
    F.m[7] = F.m[7] + d.y;
    F.m[11] = F.m[11] + d.z;
    return F;
}

Carry column_carry(const ExtCall& x, const SheetParam& sh, uint32_t c) {
    const SheetColumnAttachParam& ca = x.m->sheet_col_attach[sh.first_col_attach + c];
    const uint32_t r = static_cast<uint32_t>(sh.root_transform_slot);
    const M4* s0 = ca.slot < 0 ? nullptr : &interp_start(x, static_cast<uint32_t>(ca.slot));
    const M4* s1 = ca.slot < 0 ? nullptr : &x.S->root_target[ca.slot];
    return Carry{column_frame(ca, interp_start(x, r), s0), column_frame(ca, x.S->root_target[r], s1)};
}

// Net-transform bookkeeping: object o (chains first, then sheets) carried by T1 T0^-1.
void record_carry(const ExtCall& x, size_t o, const Carry& k) {
    ExtRuntime& rt = *x.rt;
    if (!rt.act_valid || o >= rt.act_carry.size()) return;
    k.mat(rt.act_carry[o]);
}
void record_rehome(const ExtCall& x, size_t o) {
    ExtRuntime& rt = *x.rt;
    if (!rt.act_valid || o >= rt.act_carry.size()) return;
    rt.act_rehome[o] = 1u;
    rt.act_carry[o] = m4_identity();
}

}  // namespace

void ext_truncate_root(const ExtCall& x, uint32_t r) {
    if (x.hook != kHookFJ || r >= x.m->root_slot_count || x.rt->trunc_root.empty()) return;
    x.rt->trunc_root[r] = 1u;
    x.rt->trunc_any = true;
}

void ext_truncate_collider(const ExtCall& x, uint32_t k) {
    if (x.hook != kHookFJ || k >= x.m->collider_count || x.rt->trunc_coll.empty()) return;
    x.rt->trunc_coll[k] = 1u;
    x.rt->trunc_any = true;
}

void ext_rigid_carry_chain(const ExtCall& x, uint32_t c) {
    if (x.hook != kHookFJ || c >= x.m->chain_count) return;
    const ChainParam& ch = x.m->chains[c];
    const StateView& S = *x.S;
    const Carry k = carry_of(x, static_cast<uint32_t>(ch.root_transform_slot));
    for (uint32_t i = ch.first_node; i < ch.first_node + ch.node_count; ++i) {
        S.p[i] = k.pt(S.p[i]);
        S.p_prev[i] = k.pt(S.p_prev[i]);
        S.v[i] = k.dir(S.v[i]);
        S.prev_seg_dir[i] = k.dir(S.prev_seg_dir[i]);
        k.mat(S.mat_out[i]);
    }
    record_carry(x, c, k);
}

void ext_rehome_chain(const ExtCall& x, uint32_t c) {
    if (x.hook != kHookFJ || c >= x.m->chain_count) return;
    reset_chain_to_pose(*x.m, *x.S, c, false);
    record_rehome(x, c);
}

// With column attach the bone matrices are rebuilt from the carried particles (a frame without substeps would keep
// orientations that no longer match them), and the virtual-column blend of the direction carries keeps |d| (a plain
// blend shrinks it under large opposite column rotations).
void ext_rigid_carry_sheet(const ExtCall& x, uint32_t s) {
    if (x.hook != kHookFJ || s >= x.m->sheet_count) return;
    const SheetParam& sh = x.m->sheets[s];
    const StateView& S = *x.S;
    const Carry k = carry_of(x, static_cast<uint32_t>(sh.root_transform_slot));
    if (sh.has_col_attach == 0u) {
        for (uint32_t i = sh.first_particle; i < sh.first_particle + sh.particle_count; ++i) {
            S.sheet_p[i] = k.pt(S.sheet_p[i]);
            S.sheet_p_prev[i] = k.pt(S.sheet_p_prev[i]);
        }
        for (uint32_t b = sh.first_real_bone; b < sh.first_real_bone + sh.real_bone_count; ++b)
            k.mat(S.sheet_bone_mat_out[b]);
    } else {
        // relative to the attach point: x' = A1 + D (x - A0), A the (blended) attach point, D the blend of the
        // columns' direction carries; a point on its attach point stays on it
        for (uint32_t i = 0; i < sh.particle_count; ++i) {
            const SheetParticleParam& pp = x.m->sheet_particles[sh.first_particle + i];
            const Carry k0 = column_carry(x, sh, pp.attach_c0);
            const Carry k1 = (pp.attach_t == 0.0f) ? k0 : column_carry(x, sh, pp.attach_c1);
            auto blend = [&](V3 a, V3 b) { return pp.attach_t == 0.0f ? a : add(a, mul(pp.attach_t, sub(b, a))); };
            const V3 A0 = blend(transform_point(k0.T0, pp.rest_local_pos), transform_point(k1.T0, pp.rest_local_pos));
            const V3 A1 = blend(transform_point(k0.T1, pp.rest_local_pos), transform_point(k1.T1, pp.rest_local_pos));
            auto move = [&](V3 v) {
                const V3 d = sub(v, A0);
                if (pp.attach_t == 0.0f) return add(A1, k0.dir(d));
                const V3 e = blend(k0.dir(d), k1.dir(d));
                const float le = len2(e);
                return add(A1, le > k::EPS_GEOM ? mul(sqrt_f32(len2(d) / le), e) : e);
            };
            V3& p = S.sheet_p[sh.first_particle + i];
            V3& q = S.sheet_p_prev[sh.first_particle + i];
            p = move(p);
            q = move(q);
        }
        ExtRuntime& rt = *x.rt;
        const bool rec = rt.act_valid && sh.first_col_attach + sh.col_count <= rt.act_col_carry.size();
        if (rec)
            for (uint32_t c = 0; c < sh.col_count; ++c) column_carry(x, sh, c).mat(rt.act_col_carry[sh.first_col_attach + c]);
        build_sheet_bone_matrices(*x.m, S, s);
    }
    record_carry(x, static_cast<size_t>(x.m->chain_count) + s, k);
}

void ext_rehome_sheet(const ExtCall& x, uint32_t s) {
    if (x.hook != kHookFJ || s >= x.m->sheet_count) return;
    reset_sheet_to_pose(*x.m, *x.S, s, false);
    record_rehome(x, static_cast<size_t>(x.m->chain_count) + s);
    const SheetParam& sh = x.m->sheets[s];
    ExtRuntime& rt = *x.rt;
    if (rt.act_valid && sh.has_col_attach != 0u && sh.first_col_attach + sh.col_count <= rt.act_col_carry.size())
        std::fill(rt.act_col_carry.begin() + sh.first_col_attach,
                  rt.act_col_carry.begin() + sh.first_col_attach + sh.col_count, m4_identity());
}

void ext_actions_begin(ExtRuntime& rt) {
    std::fill(rt.trunc_root.begin(), rt.trunc_root.end(), static_cast<uint8_t>(0u));
    std::fill(rt.trunc_coll.begin(), rt.trunc_coll.end(), static_cast<uint8_t>(0u));
    rt.trunc_any = false;
    std::fill(rt.act_rehome.begin(), rt.act_rehome.end(), static_cast<uint8_t>(0u));
    std::fill(rt.act_carry.begin(), rt.act_carry.end(), m4_identity());
    std::fill(rt.act_held.begin(), rt.act_held.end(), static_cast<uint8_t>(0u));
    std::fill(rt.act_col_carry.begin(), rt.act_col_carry.end(), m4_identity());
    rt.act_valid = true;
}

void ext_hold_object(const ExtCall& x, size_t o) {
    ExtRuntime& rt = *x.rt;
    if (x.hook == kHookFJ && rt.act_valid && o < rt.act_held.size()) rt.act_held[o] = 1u;
}

bool ext_root_truncated(const ExtCall& x, uint32_t r) {
    return x.rt->act_valid && r < x.rt->trunc_root.size() && x.rt->trunc_root[r] != 0u;
}
bool ext_collider_truncated(const ExtCall& x, uint32_t k) {
    return x.rt->act_valid && k < x.rt->trunc_coll.size() && x.rt->trunc_coll[k] != 0u;
}
bool ext_chain_rehomed(const ExtCall& x, uint32_t c) {
    return x.rt->act_valid && c < x.m->chain_count && x.rt->act_rehome[c] != 0u;
}
bool ext_sheet_rehomed(const ExtCall& x, uint32_t s) {
    const size_t o = static_cast<size_t>(x.m->chain_count) + s;
    return x.rt->act_valid && s < x.m->sheet_count && x.rt->act_rehome[o] != 0u;
}
M4 ext_chain_net_carry(const ExtCall& x, uint32_t c) {
    if (!x.rt->act_valid || c >= x.m->chain_count) return m4_identity();
    return x.rt->act_carry[c];
}
M4 ext_sheet_net_carry(const ExtCall& x, uint32_t s) {
    if (!x.rt->act_valid || s >= x.m->sheet_count) return m4_identity();
    return x.rt->act_carry[static_cast<size_t>(x.m->chain_count) + s];
}
M4 ext_sheet_column_net_carry(const ExtCall& x, uint32_t s, uint32_t c) {
    if (!x.rt->act_valid || s >= x.m->sheet_count || c >= x.m->sheets[s].col_count) return m4_identity();
    const SheetParam& sh = x.m->sheets[s];
    if (sh.has_col_attach == 0u) return ext_sheet_net_carry(x, s);
    return x.rt->act_col_carry[sh.first_col_attach + c];
}

}  // namespace miyura
