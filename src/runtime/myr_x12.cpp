// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>

#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "runtime/myr_ext_builtin.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

constexpr uint32_t kHead = 16u, kRec = 28u;
constexpr uint32_t kStatic = 1u, kGround = 2u;

inline uint32_t rd(const uint8_t* b, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, b + off, 4u);
    return v;
}
inline float rf(const uint8_t* b, uint32_t off) {
    float v;
    std::memcpy(&v, b + off, 4u);
    return v;
}
inline bool nonneg_le(float x, float hi) { return is_finite_f32(x) && !std::signbit(x) && x <= hi; }

MiyuraStatus bad(ErrDetail* e, MiyuraStatus st, uint32_t off, int32_t sub = -1) {
    return efail(e, st, MIYURA_STAGE_EXTENSION, off, -1, sub);
}

MiyuraStatus x12_check(const Model& m, const uint8_t* b, uint32_t bytes, ErrDetail* e) {
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    if (bytes < kHead) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    const uint32_t n = rd(b, 4u);
    if (static_cast<uint64_t>(rd(b, 0u)) != 16ull + 28ull * n) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (rd(b, 8u) != 0u) return bad(e, V, 8u);
    if (rd(b, 12u) != 0u) return bad(e, V, 12u);
    auto o = [](uint32_t r) { return kHead + kRec * r; };
    for (uint32_t r = 0; r < n; ++r) {
        if (rd(b, o(r) + 8u) & ~(kStatic | kGround)) return bad(e, V, o(r) + 8u, static_cast<int32_t>(r));
        if (rd(b, o(r) + 4u) > 2u) return bad(e, V, o(r) + 4u, static_cast<int32_t>(r));
    }
    for (uint32_t r = 0; r < n; ++r) {
        if (r > 0u && rd(b, o(r)) <= rd(b, o(r - 1u))) return bad(e, V, o(r), static_cast<int32_t>(r));
        if (rd(b, o(r) + 4u) == 1u) return bad(e, V, o(r) + 4u, static_cast<int32_t>(r));  // no terminal bone
    }
    for (uint32_t r = 0; r < n; ++r)
        if (rd(b, o(r)) >= m.chain_count) return bad(e, V, o(r), static_cast<int32_t>(r));
    for (uint32_t r = 0; r < n; ++r) {
        const int32_t ri = static_cast<int32_t>(r);
        if (!nonneg_le(rf(b, o(r) + 12u), 10.0f)) return bad(e, V, o(r) + 12u, ri);
        if (!nonneg_le(rf(b, o(r) + 16u), 10.0f)) return bad(e, V, o(r) + 16u, ri);
        const float mp = rf(b, o(r) + 20u);
        if (!is_finite_f32(mp) || !(mp > 0.0f) || mp > 1.0f) return bad(e, V, o(r) + 20u, ri);
        if (!nonneg_le(rf(b, o(r) + 24u), 1.0f)) return bad(e, V, o(r) + 24u, ri);
    }
    return MIYURA_OK;
}

// header and each record's chain are T; mode, flags and the four floats are P.
char x12_word_class(const uint8_t*, uint32_t, uint32_t w) {
    if (w < 4u) return 'T';
    return ((w - 4u) % 7u) == 0u ? 'T' : 'P';
}

struct Rec {
    uint32_t chain, mode, flags;
    float ext_length, radius, max_push, axial;
};
// The record of chain c, if any (records ascend by chain).
bool find(const uint8_t* b, uint32_t c, Rec* out) {
    const uint32_t n = rd(b, 4u);
    for (uint32_t r = 0; r < n; ++r) {
        const uint32_t o = kHead + kRec * r;
        const uint32_t ch = rd(b, o);
        if (ch > c) return false;
        if (ch == c) {
            *out = Rec{ch, rd(b, o + 4u), rd(b, o + 8u), rf(b, o + 12u), rf(b, o + 16u), rf(b, o + 20u), rf(b, o + 24u)};
            return true;
        }
    }
    return false;
}

// the proxy point of the chain's last segment; false when degenerate.
struct Proxy {
    V3 x0, dhat;
    float Lc;
};
bool proxy(const StateView& S, uint32_t last, float ell, Proxy* p) {
    const V3 a = S.p[last - 1u], bb = S.p[last];
    const V3 d = sub(bb, a);
    const float q = len2(d);
    if (q <= k::EPS_GEOM) return false;
    p->Lc = sqrt_f32(q);
    p->dhat = mul(1.0f / p->Lc, d);
    p->x0 = add(bb, mul(ell, p->dhat));
    return true;
}

// the push Delta carried back to the last node. relen (after the stage E length projection): the last
// segment is projected back to the bone length so the carry cannot stretch or collapse it.
float carry_back(const StateView& S, uint32_t last, const Proxy& p, float ell, V3 delta, const Rec& r, float bone, bool relen) {
    const V3 before = S.p[last];
    const float dpar = dot(delta, p.dhat);
    const V3 dperp = sub(delta, mul(dpar, p.dhat));
    const float alpha = p.Lc / (p.Lc + ell);
    V3 dn = add(mul(alpha, dperp), mul(r.axial * dpar, p.dhat));
    const float D = r.max_push * bone;
    const float q = len2(dn);
    if (q > (D * D)) dn = mul(D / sqrt_f32(q), dn);
    S.p[last] = add(S.p[last], dn);
    if (relen) {  // a carry that reaches or passes node N-2 along the segment keeps the segment's direction
        const V3 a = S.p[last - 1u];
        const V3 d = sub(S.p[last], a);
        S.p[last] = add(a, mul(bone, (dot(d, p.dhat) > k::EPS_GEOM) ? normalize_or(d, p.dhat) : p.dhat));
    }
    return sqrt_f32(len2(sub(S.p[last], before)));
}

// Statistics: one static (word 0) or ground (word 1) hit of chain c that moved node N-1 by lift.
void count(const ExtCall& x, uint32_t c, uint32_t word, float lift) {
    if (ExtStats* s = x.rt->stats_of(*x.slot, c, x.warmup)) {
        stats_inc(*s, word);
        stats_fmax(*s, lift);
    }
}

void x12_hook(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t c = x.object;
    Rec r;
    if (!find(b, c, &r) || r.mode == 0u) return;
    const bool q1 = x.hook == kHookCC;
    if ((r.flags & (q1 ? kStatic : kGround)) == 0u) return;
    const Model& m = *x.m;
    const ChainParam& ch = m.chains[c];
    const uint32_t N = ch.node_count;
    if (N < 2u || !ext_node_free(m, c, N - 1u)) return;
    const float ell = r.ext_length;  // (mode 2)
    if (!(ell > k::EPS_GEOM)) return;
    if (!q1 && x.proxy_len) {  // item 1
        *x.proxy_len = ell;
        *x.proxy_radius = r.radius;
    }
    const StateView& S = *x.S;
    const uint32_t last = ch.first_node + N - 1u;
    Proxy p;
    if (!proxy(S, last, ell, &p)) return;
    const float bone = m.node(c, N - 1u).bone_length;
    if (q1) {
        if (m.collider_count == 0u || ch.collision_layer_mask == 0u) return;
        if ((ch.node_exclude_global_mask & (1ULL << (N - 1u))) != 0ULL) return;  // as the chain's own node N-1
        // Colliders act in order on the moving proxy as on a chain node: a near-barrier push moves it without a solid
        // hit, and the next collider sees the moved point; the whole move is carried back, a contact only on a solid
        // hit.
        V3 xp = p.x0;
        bool any = false, moved = false;
        V3 nrm = v3_zero(), vel = v3_zero();
        float mu = 0.0f;
        for (uint32_t k = 0; k < m.collider_count; ++k) {
            const ColliderParam& cp = m.colliders[k];
            if ((cp.layer_mask & ch.collision_layer_mask) == 0u) continue;
            float r_scale = 1.0f;
            OverrideParam ov{};
            if (find_chain_override(m, ch, k, &ov)) {
                if (ov.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER) continue;
                if ((ov.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) && ((ov.node_exclude_mask & (1ULL << (N - 1u))) != 0ULL))
                    continue;
                if ((ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) && (N - 1u < ov.min_node_index)) continue;
                if (ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) r_scale = ov.radius_scale;
            }
            ContactSet4 cs{};
            int8_t side = 0;
            uint32_t hp = 0u, hs = 0u, hb = 0u;
            float pen = 0.0f;
            const V3 before = xp;
            if (resolve_point_collider(cp, S.coll_sub_a0[k], S.coll_sub_b0[k], S.coll_sub_a1[k], S.coll_sub_b1[k],
                                       S.coll_sub_m1[k], r_scale, r.radius, before, &xp, &side, v3_zero(), false, &cs,
                                       &hp, &hs, &hb, &pen)) {
                any = true;
                if (cs.count > 0u) nrm = cs.planes[cs.count - 1u].normal;
                if (cp.surface_friction > mu) mu = cp.surface_friction;
                if (x.surface) vel = collider_surface_velocity(S, k, sub(xp, mul(r.radius, nrm)), *x.surface);
            }
            if (hb != 0u) moved = true;
        }
        if (!any && !moved) return;
        count(x, c, 0u, carry_back(S, last, p, ell, sub(xp, p.x0), r, bone, false));
        if (any && x.contacts) ext_add_hit(*x.contacts, N - 1u, nrm, mu, vel);
    } else {  // item 2, gated and scaled as stage E's ground
        if (!x.ground || (x.ground->flags & MIYURA_GROUND_FLAG_ENABLED) == 0u) return;
        if ((ch.flags & MIYURA_CHAIN_FLAG_GROUND) == 0u) return;
        const GroundParam& g = *x.ground;
        const float clear = (dot(g.normal, p.x0) - (g.offset + g.margin)) - r.radius;
        if (!(clear < 0.0f)) return;
        count(x, c, 1u, carry_back(S, last, p, ell, mul(-clear * g.stiffness_scale, g.normal), r, bone, true));
        const float mu = (g.flags & MIYURA_GROUND_FLAG_TANGENT_FRICTION) ? g.static_friction : 0.0f;
        if (x.contacts) ext_add_hit(*x.contacts, N - 1u, g.normal, mu);
    }
}

const uint32_t kX12Default[4] = {16u, 0u, 0u, 0u};  // no records (neutral)

}  // namespace

ExtDesc x12_desc() {
    ExtDesc d;
    d.id = kExtX12;
    d.version = 2u;
    d.profile_mask = 1u << MIYURA_PROFILE_VERSION_3;
    d.hooks = hook_bit(kHookCC) | hook_bit(kHookCK);
    d.default_params = kX12Default;
    d.word_class_of = x12_word_class;
    d.check_params = x12_check;
    d.hook = x12_hook;
    d.stats_scope = kStatsChain;
    return d;
}

}  // namespace miyura
