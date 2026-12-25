// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>

#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "runtime/myr_ext_builtin.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

constexpr uint32_t kHead = 16u, kLink = 32u;
constexpr uint32_t kMaxLinks = 4096u, kMaxPairs = 1048576u;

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
// finite, sign bit clear (rejects -0.0f), <= hi
inline bool nonneg_le(float x, float hi) { return is_finite_f32(x) && !std::signbit(x) && x <= hi; }

MiyuraStatus bad(ErrDetail* e, MiyuraStatus st, uint32_t off, int32_t sub = -1) {
    return efail(e, st, MIYURA_STAGE_EXTENSION, off, -1, sub);
}

MiyuraStatus x2_check(const Model& m, const uint8_t* b, uint32_t bytes, ErrDetail* e) {
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    // L1
    if (bytes < kHead) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    const uint32_t L = rd(b, 8u), P = rd(b, 12u);
    if (static_cast<uint64_t>(rd(b, 0u)) != 16ull + 32ull * L + 4ull * P) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    auto lo = [](uint32_t l) { return kHead + kLink * l; };
    // L2
    for (uint32_t l = 0; l < L; ++l) {
        if (rd(b, lo(l) + 24u) != 0u) return bad(e, V, lo(l) + 24u, static_cast<int32_t>(l));
        if (rd(b, lo(l) + 28u) != 0u) return bad(e, V, lo(l) + 28u, static_cast<int32_t>(l));
    }
    // L3
    uint64_t sum = 0u;
    for (uint32_t l = 0; l < L; ++l) sum += rd(b, lo(l) + 12u);
    if (sum != P) return bad(e, V, 12u);
    for (uint32_t l = 0; l < L; ++l) {
        const uint32_t a = rd(b, lo(l)), c = rd(b, lo(l) + 4u), f = rd(b, lo(l) + 8u), n = rd(b, lo(l) + 12u);
        const int32_t li = static_cast<int32_t>(l);
        if (n == 0u) return bad(e, V, lo(l) + 12u, li);
        if (f == 0u) return bad(e, V, lo(l) + 8u, li);
        if (a > c) return bad(e, V, lo(l), li);
        if (l > 0u) {
            const uint32_t pa = rd(b, lo(l - 1u)), pc = rd(b, lo(l - 1u) + 4u), pf = rd(b, lo(l - 1u) + 8u);
            const uint32_t pn = rd(b, lo(l - 1u) + 12u);
            const bool asc = (a > pa) || (a == pa && c > pc) || (a == pa && c == pc && f > pf);
            if (!asc) return bad(e, V, lo(l), li);
            if (a == pa && c == pc && static_cast<uint64_t>(pf) + pn - 1u >= f) return bad(e, V, lo(l) + 8u, li);
        }
    }
    // L4
    for (uint32_t l = 0; l < L; ++l) {
        const uint32_t a = rd(b, lo(l)), c = rd(b, lo(l) + 4u), f = rd(b, lo(l) + 8u), n = rd(b, lo(l) + 12u);
        const int32_t li = static_cast<int32_t>(l);
        if (a >= m.chain_count) return bad(e, V, lo(l), li);
        if (c >= m.chain_count) return bad(e, V, lo(l) + 4u, li);
        if (a == c) return bad(e, V, lo(l) + 4u, li);
        const uint32_t na = m.chains[a].node_count, nc = m.chains[c].node_count;
        const uint32_t nmin = na < nc ? na : nc;
        if (static_cast<uint64_t>(f) + n - 1u > static_cast<uint64_t>(nmin) - 1u) return bad(e, V, lo(l) + 12u, li);
    }
    // L5
    if (L > kMaxLinks) return bad(e, V, 8u);
    if (P > kMaxPairs) return bad(e, V, 12u);
    // L6
    const uint32_t it = rd(b, 4u);
    if (it < 1u || it > 16u) return bad(e, V, 4u);
    for (uint32_t l = 0; l < L; ++l) {
        const int32_t li = static_cast<int32_t>(l);
        if (!nonneg_le(rf(b, lo(l) + 16u), 1.0f)) return bad(e, V, lo(l) + 16u, li);
        const float rho = rf(b, lo(l) + 20u);
        if (!is_finite_f32(rho) || !(rho >= 1.0f) || rho > 1000.0f) return bad(e, V, lo(l) + 20u, li);
    }
    const uint32_t r0 = lo(L);
    for (uint32_t i = 0; i < P; ++i)
        if (!nonneg_le(rf(b, r0 + 4u * i), 1.0e6f)) return bad(e, V, r0 + 4u * i, static_cast<int32_t>(i));
    return MIYURA_OK;
}

// struct_size, link_count, total_pair_count and the link topology words are T; iteration_count, stiffness,
// max_stretch_ratio and every rest_distance are P.
char x2_word_class(const uint8_t* b, uint32_t, uint32_t w) {
    if (w < 4u) return w == 1u ? 'P' : 'T';
    const uint32_t L = rd(b, 8u);
    if (w < 4u + 8u * L) {
        const uint32_t k = (w - 4u) % 8u;
        return (k == 4u || k == 5u) ? 'P' : 'T';
    }
    return 'P';
}

uint32_t x2_state_bytes(const Model& m, const uint8_t*) { return (m.total_chain_nodes + 3u) & ~3u; }

// on one pair; returns whether it wrote (*moved: the length of the correction).
bool project(V3& P, V3& Q, bool fp, bool fq, float d0, float k, float rho, float* moved) {
    const V3 d = sub(Q, P);
    const float q = len2(d);
    if (!(q > k::EPS_GEOM)) return false;
    const float L = sqrt_f32(q);
    const float e = L - d0;
    if (!(e > 0.0f)) return false;
    const float cap = rho * d0;
    float w = e * k;
    if ((L - w) > cap) w = L - cap;
    if (!(w > 0.0f)) return false;
    const float h = (fp && fq) ? w * 0.5f : w;
    const float tau = h / L;
    const V3 c{tau * d.x, tau * d.y, tau * d.z};
    if (fp) P = add(P, c);
    if (fq) Q = sub(Q, c);
    *moved = w;
    return true;
}

// TODO: with MIYURA_CHAIN_FLAG_MOVING_BODY a link pulled far past its rest distance (soft strands, roots 30 cm apart, 5 cm link)
// never settles, 16 mm a frame: what the link moves after the strand solve becomes speed. Keep that part out of the write-back.
void x2_bx1(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t L = rd(b, 8u);
    if (L == 0u) return;  // neutral
    const Model& m = *x.m;
    const StateView& S = *x.S;
    uint8_t* touched = x.rt->state_ptr(*x.slot);
    std::memset(touched, 0, x.slot->state_bytes);
    bool any = false;
    const uint32_t iters = rd(b, 4u);
    const uint32_t r0 = kHead + kLink * L;
    ExtStats* st = x.rt->stats_of(*x.slot, kNoObject, x.warmup);
    if (st) {  // active pairs: stiffness above zero and a free end
        uint32_t active = 0u;
        for (uint32_t l = 0; l < L; ++l) {
            const uint32_t lo = kHead + kLink * l;
            const uint32_t a = rd(b, lo), c = rd(b, lo + 4u), f = rd(b, lo + 8u), n = rd(b, lo + 12u);
            if (!(rf(b, lo + 16u) > 0.0f)) continue;
            for (uint32_t j = 0; j < n; ++j)
                if (ext_node_free(m, a, f + j) || ext_node_free(m, c, f + j)) ++active;
        }
        st->w[0] = active;
    }
    for (uint32_t t = 0; t < iters; ++t) {
        uint32_t o = 0u;
        for (uint32_t l = 0; l < L; ++l) {
            const uint32_t lo = kHead + kLink * l;
            const uint32_t a = rd(b, lo), c = rd(b, lo + 4u), f = rd(b, lo + 8u), n = rd(b, lo + 12u);
            const float k = rf(b, lo + 16u), rho = rf(b, lo + 20u);
            for (uint32_t j = 0; j < n; ++j) {
                const uint32_t i = f + j;
                const bool fa = ext_node_free(m, a, i), fc = ext_node_free(m, c, i);
                if (fa || fc) {
                    const uint32_t ia = m.chains[a].first_node + i, ic = m.chains[c].first_node + i;
                    float moved = 0.0f;
                    if (project(S.p[ia], S.p[ic], fa, fc, rf(b, r0 + 4u * (o + j)), k, rho, &moved)) {
                        if (fa) touched[ia] = 1u;
                        if (fc) touched[ic] = 1u;
                        any = true;
                        if (st) {
                            stats_inc(*st, 1u);
                            stats_fmax(*st, moved);
                        }
                    }
                }
            }
            o += n;
        }
    }
    if (!any) return;  // nothing acted, nothing written
    // forward length limit of the touched nodes only
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        const uint32_t f0 = m.chains[c].first_node;
        for (uint32_t i = 1u; i < m.chains[c].node_count; ++i) {
            if (!touched[f0 + i]) continue;
            S.p[f0 + i] = limit(S.p[f0 + i], S.p[f0 + i - 1u], m.node(c, i).bone_length);
        }
    }
}

const uint32_t kX2Default[4] = {16u, 1u, 0u, 0u};  // one iteration, no links (neutral)

}  // namespace

ExtDesc x2_desc() {
    ExtDesc d;
    d.id = kExtX2;
    d.version = 2u;
    d.profile_mask = 1u << MIYURA_PROFILE_VERSION_3;
    d.state_class = MIYURA_EXT_STATE_SCRATCH;
    d.hooks = hook_bit(kHookBX1);
    d.default_params = kX2Default;
    d.stats_scope = kStatsInstance;
    d.word_class_of = x2_word_class;
    d.check_params = x2_check;
    d.state_bytes = x2_state_bytes;
    d.hook = x2_bx1;
    return d;
}

}  // namespace miyura
