// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>

#include "cloth/myr_cloth.h"
#include "common/myr_geom_util.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "runtime/myr_ext_builtin.h"
#include "runtime/myr_ext_run.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

constexpr uint32_t kHead = 16u, kRec = 36u, kNone = 0xFFFFFFFFu;
constexpr uint32_t kFull = 1u, kTrig = 2u, kRehomed = 4u;
constexpr uint32_t kPending = 8u;            // the velocity is relative to the body, waiting for the new motion
constexpr uint32_t kTracked = 0x4B525458u;   // trailer word: no fade count or flag word can be that large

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
inline bool is_minus_one(float x) { return x == -1.0f; }

struct Rec {
    float tr, rr, cap, w, thr_t, thr_r;
    uint32_t ref, policy, fade_frames;
};
Rec rec(const uint8_t* b, uint32_t c) {
    const uint32_t o = kHead + kRec * c;
    return Rec{rf(b, o),      rf(b, o + 4u),  rf(b, o + 8u),  rf(b, o + 12u), rf(b, o + 16u),
               rf(b, o + 20u), rd(b, o + 24u), rd(b, o + 28u), rd(b, o + 32u)};
}
// neutral record (blend +0.0f by bits)
bool neutral(const Rec& r) {
    uint32_t wb;
    std::memcpy(&wb, &r.w, 4u);
    return is_minus_one(r.tr) && is_minus_one(r.rr) && is_minus_one(r.cap) && wb == 0u && r.ref == kNone &&
           r.policy == 0u;
}

MiyuraStatus bad(ErrDetail* e, MiyuraStatus st, uint32_t off, int32_t sub = -1) {
    return efail(e, st, MIYURA_STAGE_EXTENSION, off, -1, sub);
}

MiyuraStatus x5_check(const Model& m, const uint8_t* b, uint32_t bytes, ErrDetail* e) {
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    if (bytes < kHead) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    const uint32_t n = rd(b, 4u);
    const uint32_t ns = rd(b, 8u);
    if (ns != 0u && ns != m.sheet_count) return bad(e, V, 8u);  // ahead of the size, which counts on it
    if (static_cast<uint64_t>(rd(b, 0u)) != 16ull + 36ull * (static_cast<uint64_t>(n) + ns)) {
        return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    }
    // L2
    if (rd(b, 12u) != 0u) return bad(e, V, 12u);
    for (uint32_t c = 0; c < n + ns; ++c)
        if (rd(b, kHead + kRec * c + 28u) > 3u) return bad(e, V, kHead + kRec * c + 28u, static_cast<int32_t>(c));
    // L3
    if (n != 0u && n != m.chain_count) return bad(e, V, 4u);
    for (uint32_t c = 0; c < n + ns; ++c) {
        const Rec r = rec(b, c);
        const uint32_t o = kHead + kRec * c;
        const int32_t ci = static_cast<int32_t>(c);
        if ((r.w > 0.0f && r.ref == kNone) || (r.ref != kNone && r.w == 0.0f)) return bad(e, V, o + 12u, ci);
        if (r.policy != 0u && r.thr_t == 0.0f && r.thr_r == 0.0f) return bad(e, V, o + 16u, ci);
        if ((r.policy == 3u && (r.fade_frames < 1u || r.fade_frames > 600u)) || (r.policy != 3u && r.fade_frames != 0u))
            return bad(e, V, o + 32u, ci);
        if (r.ref != kNone && r.ref >= m.root_slot_count) return bad(e, V, o + 24u, ci);  // replaces L5
    }
    // L6
    for (uint32_t c = 0; c < n + ns; ++c) {
        const Rec r = rec(b, c);
        const uint32_t o = kHead + kRec * c;
        const int32_t ci = static_cast<int32_t>(c);
        if (!is_minus_one(r.tr) && !nonneg_le(r.tr, 1.0f)) return bad(e, V, o, ci);
        if (!is_minus_one(r.rr) && !nonneg_le(r.rr, 1.0f)) return bad(e, V, o + 4u, ci);
        if (!is_minus_one(r.cap) && !nonneg_le(r.cap, 1.0e6f)) return bad(e, V, o + 8u, ci);
        if (!nonneg_le(r.w, 1.0f)) return bad(e, V, o + 12u, ci);
        if (!nonneg_le(r.thr_t, 1.0e6f)) return bad(e, V, o + 16u, ci);
        if (!nonneg_le(r.thr_r, 3.14159274f)) return bad(e, V, o + 20u, ci);
    }
    for (uint32_t s = 0; s < ns; ++s) {
        if (!neutral(rec(b, n + s)) && (m.sheets[s].flags & MIYURA_SHEET_FLAG_MOVING_BODY) == 0u) {
            return bad(e, V, kHead + kRec * (n + s), static_cast<int32_t>(s));
        }
    }
    return MIYURA_OK;
}

// header T; per record the six floats P, reference / policy / fade_frames T.
char x5_word_class(const uint8_t*, uint32_t, uint32_t w) {
    if (w < 4u) return 'T';
    return ((w - 4u) % 9u) < 6u ? 'P' : 'T';
}

// Whether some object needs the history of the body's motion: policy 2 or 3 and its MOVING_BODY flag.
bool tracks(const Model& m, const uint8_t* b) {
    const uint32_t n = rd(b, 4u), ns = rd(b, 8u);
    for (uint32_t c = 0; c < n; ++c)
        if (rec(b, c).policy >= 2u && (m.chains[c].flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u) return true;
    for (uint32_t s = 0; s < ns; ++s)
        if (rec(b, n + s).policy >= 2u) return true;  // a sheet record has the flag
    return false;
}
uint32_t x5_state_bytes(const Model& m, const uint8_t* b) {
    const uint32_t entries = m.chain_count + rd(b, 8u);
    if (!tracks(m, b)) return 8u * entries;
    return 16u * entries + 64u * m.root_slot_count + 16u;
}
void x5_state_init(const Model& m, const uint8_t* b, uint8_t* st, uint32_t bytes) {
    std::memset(st, 0, bytes);
    if (!tracks(m, b)) return;
    const uint32_t tail[2] = {kTracked, m.chain_count + rd(b, 8u)};
    std::memcpy(st + bytes - 8u, tail, sizeof tail);
}
// Between calls the frame flags are zero; fade_remaining is below fade_frames under policy 3 and zero otherwise, and
// zero for chains without a record.
uint32_t x5_state_check(const uint8_t* b, const uint8_t* st, uint32_t bytes) {
    const uint32_t n = rd(b, 4u);
    const bool tracked = bytes >= 16u && rd(st, bytes - 8u) == kTracked;
    uint32_t entries = bytes / 8u;
    if (tracked) {
        entries = rd(st, bytes - 4u);
        if (entries < rd(b, 8u) || 16ull * entries + 16ull > bytes || (bytes - 16u - 16u * entries) % 64u != 0u) return bytes - 4u;
        for (uint32_t o = 8u * entries; o + 8u < bytes; o += 4u) {
            if (o == 8u * entries + 4u) {
                if (rd(st, o) != 0u) return o;
            } else if (!is_finite_f32(rf(st, o))) {
                return o;
            }
        }
    }
    const uint32_t chains = entries - rd(b, 8u);
    for (uint32_t o = 0; o < 8u * entries; o += 8u) {
        if ((rd(st, o + 4u) & ~(tracked ? kPending : 0u)) != 0u) return o + 4u;
        const uint32_t c = o / 8u, fade = rd(st, o);
        const Rec r = c >= chains ? rec(b, n + (c - chains)) : (c < n ? rec(b, c) : Rec{});
        if (fade != 0u && !(r.policy == 3u && fade < r.fade_frames)) return o;
    }
    return kNoObject;
}

uint32_t* chain_state(const ExtCall& x, uint32_t c) {
    return reinterpret_cast<uint32_t*>(x.rt->state_ptr(*x.slot)) + 2u * c;
}
uint32_t* sheet_state(const ExtCall& x, uint32_t s) { return chain_state(x, x.m->chain_count + s); }

// The history of a tracked block, or null. o: the object's entry, chains first.
struct History {
    uint8_t* h = nullptr;  // float
    uint8_t* alphas = nullptr;
    uint8_t* slots = nullptr;
    float last_h() const { return rf(h, 0u); }
    void set_h(float v) const { std::memcpy(h, &v, 4u); }
};
History history(const ExtCall& x) {
    const uint32_t entries = x.m->chain_count + rd(x.rt->param_ptr(*x.slot), 8u);
    History out;
    if (x.slot->state_bytes <= 8u * entries) return out;
    out.h = x.rt->state_ptr(*x.slot) + 8u * entries;
    out.alphas = out.h + 8u;
    out.slots = out.alphas + 8u * entries;
    return out;
}

// What a particle at p holds, as velocity, of the body's motion over the substep from -> to (root slot transforms) that
// ended at p: `body` (what that substep moved a point welded to its attachment to p) less what the record's carry
// (follow fractions at / ar, reference blend, cap) took of it.
V3 held_share(const Rec& r, float at, float ar, float h, const M4* from, const M4* to, int32_t root, V3 p, V3 body) {
    const M4& M0 = from[root];
    const M4& M1 = to[root];
    const V3 q = sub(p, body);  // where it was before the substep
    const V3 t0 = translation(M0);
    const V3 rq0 = sub(q, t0);
    const V3 Om = sub(transform_dir(M1, inverse_vector(M0, rq0)), rq0);
    V3 shift = add(mul(at, sub(translation(M1), t0)), mul(ar, Om));
    if (r.w > 0.0f) {
        const M4& R0 = from[r.ref];
        const M4& R1 = to[r.ref];
        const V3 tr0 = translation(R0);
        const V3 rq = sub(q, tr0);
        const V3 OmR = sub(transform_dir(R1, inverse_vector(R0, rq)), rq);
        shift = add(shift, mul(r.w, add(mul(1.0f - at, sub(translation(R1), tr0)), mul(1.0f - ar, OmR))));
    }
    if (r.cap >= 0.0f) shift = sub(body, limit(sub(body, shift), v3_zero(), r.cap * h));
    return sub(body, shift);
}
V3 chain_share(const Rec& r, float at, float ar, float h, const M4* from, const M4* to, int32_t root, V3 p) {
    const V3 body = sub(p, transform_point(from[root], inverse_point(to[root], p)));
    return held_share(r, at, ar, h, from, to, root, p, body);
}
V3 sheet_share(const Model& m, const SheetParam& sh, const SheetParticleParam& pp, const Rec& r, float at, float ar, float h,
               const M4* from, const M4* to, V3 p) {
    const V3 body = neg(sheet_body_shift(m, sh, pp, to, from, p));  // its column's rigid motion, backwards from p
    return held_share(r, at, ar, h, from, to, sh.root_transform_slot, p, body);
}

// Takes the share of the last substep before this frame out of the velocity (S.root_sub0 holds that substep's start
// transforms, S.prev_root its end), before the cut carries what is left.
void take_out_chain(const ExtCall& x, uint32_t c, const Rec& r, const History& hist) {
    const StateView& S = *x.S;
    const ChainParam& ch = x.m->chains[c];
    const float h = hist.last_h();
    const float at = rf(hist.alphas, 8u * c), ar = rf(hist.alphas, 8u * c + 4u);
    const float inv_h = 1.0f / h;
    for (uint32_t i = 1u; i < ch.node_count; ++i) {
        if (x.m->node(c, i).flags & MIYURA_NODE_FLAG_PINNED) continue;
        const uint32_t n = ch.first_node + i;
        S.v[n] = sub(S.v[n], mul(inv_h, chain_share(r, at, ar, h, S.root_sub0, S.prev_root, ch.root_transform_slot, S.p[n])));
    }
}
void take_out_sheet(const ExtCall& x, uint32_t s, const Rec& r, const History& hist) {
    const StateView& S = *x.S;
    const Model& m = *x.m;
    const SheetParam& sh = m.sheets[s];
    const float h = hist.last_h();
    const uint32_t o = m.chain_count + s;
    const float at = rf(hist.alphas, 8u * o), ar = rf(hist.alphas, 8u * o + 4u);
    for (uint32_t i = sh.first_particle; i < sh.first_particle + sh.particle_count; ++i) {
        const SheetParticleParam& pp = m.sheet_particles[i];
        if (pp.inv_mass == 0.0f) continue;
        S.sheet_p_prev[i] =
            add(S.sheet_p_prev[i], sheet_share(m, sh, pp, r, at, ar, h, S.root_sub0, S.prev_root, S.sheet_p[i]));
    }
}

// on one transform pair: translation length over thr_t, or relative rotation trace under 1 + 2 cos(thr_r).
// Bitwise equal rotations never jump: their binary32 trace can round to 2.999999762f, under the bound for
// thr_r < 4.88e-4.
bool rot_equal(const M4& a, const M4& b) {
    for (int i = 0; i < 3; ++i)
        if (std::memcmp(&a.m[4 * i], &b.m[4 * i], 3u * sizeof(float)) != 0) return false;
    return true;
}
bool jumped(const M4& a, const M4& b, float thr_t, float thr_r) {
    if (thr_t > 0.0f) {
        const V3 d = sub(translation(b), translation(a));
        if (len2(d) > (thr_t * thr_t)) return true;
    }
    if (thr_r > 0.0f && !rot_equal(a, b)) {
        float tr = 0.0f;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j) tr = tr + (a.m[4 * i + j] * b.m[4 * i + j]);
        if (tr < (1.0f + (2.0f * cos_f32(thr_r)))) return true;
    }
    return false;
}

void x5_fj(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t n = rd(b, 4u);
    const StateView& S = *x.S;
    if (x.substeps == 0u) return;  // no root history committed this frame: the jump waits for a frame with substeps
    const History hist = history(x);
    const bool known = hist.h != nullptr && hist.last_h() > 0.0f;
    if (known) std::memcpy(S.root_sub0, hist.slots, sizeof(M4) * x.m->root_slot_count);  // scratch until the substeps
    for (uint32_t c = 0; c < n; ++c) {
        const Rec r = rec(b, c);
        if (r.policy == 0u) continue;
        const uint32_t slot = static_cast<uint32_t>(x.m->chains[c].root_transform_slot);
        bool jump = S.has_prev_root[slot] != 0u && jumped(S.prev_root[slot], S.root_target[slot], r.thr_t, r.thr_r);
        if (!jump && r.ref != kNone && S.has_prev_root[r.ref] != 0u)
            jump = jumped(S.prev_root[r.ref], S.root_target[r.ref], r.thr_t, r.thr_r);
        if (!jump) continue;
        if (ExtStats* s = x.rt->stats_of(*x.slot, c, x.warmup)) {
            s->w[0] = r.policy;
            stats_inc(*s, 2u);
        }
        uint32_t* st = chain_state(x, c);
        const bool hold = (x.m->chains[c].flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
        if (hold && r.policy != 1u && hist.h != nullptr) {
            // on a second cut in a row the velocity is relative already; without a history there is nothing to take out
            if (known && (st[1] & kPending) == 0u) {
                take_out_chain(x, c, r, hist);
                st[1] |= kPending;
            }
        }
        if (r.policy == 1u) {
            ext_rehome_chain(x, c);
            st[0] = 0u;
            st[1] = (st[1] & ~kPending) | kRehomed;
        } else {
            if (hold) ext_rigid_carry_chain(x, c);
            st[1] |= kFull;
            if (r.policy == 3u) {
                st[1] |= kTrig;
                st[0] = r.fade_frames - 1u;
            }
        }
        if (hold) ext_hold_object(x, c);
    }
    const uint32_t ns = rd(b, 8u);
    for (uint32_t s = 0; s < ns; ++s) {
        const Rec r = rec(b, n + s);
        if (r.policy == 0u) continue;
        const SheetParam& sh = x.m->sheets[s];
        auto slot_jumped = [&](uint32_t slot) {
            return S.has_prev_root[slot] != 0u && jumped(S.prev_root[slot], S.root_target[slot], r.thr_t, r.thr_r);
        };
        bool jump = slot_jumped(static_cast<uint32_t>(sh.root_transform_slot));
        for (uint32_t c = 0; !jump && sh.has_col_attach != 0u && c < sh.col_count; ++c) {
            const int32_t slot = x.m->sheet_col_attach[sh.first_col_attach + c].slot;
            if (slot >= 0) jump = slot_jumped(static_cast<uint32_t>(slot));
        }
        if (!jump && r.ref != kNone) jump = slot_jumped(r.ref);
        if (!jump) continue;
        uint32_t* st = sheet_state(x, s);
        if (r.policy != 1u && hist.h != nullptr) {
            if (known && (st[1] & kPending) == 0u) {
                take_out_sheet(x, s, r, hist);
                st[1] |= kPending;
            }
        }
        if (r.policy == 1u) {
            ext_rehome_sheet(x, s);
            st[0] = 0u;
            st[1] = (st[1] & ~kPending) | kRehomed;
        } else {
            ext_rigid_carry_sheet(x, s);
            st[1] |= kFull;
            if (r.policy == 3u) {
                st[1] |= kTrig;
                st[0] = r.fade_frames - 1u;
            }
        }
        ext_hold_object(x, static_cast<size_t>(x.m->chain_count) + s);  // a sheet record always has the flag
    }
    if (hist.h == nullptr) return;
    // the history this frame leaves behind: where its last substep will start, and how long it is
    hist.set_h(x.h);
    const float t = static_cast<float>(x.substeps - 1u) / static_cast<float>(x.substeps);
    for (uint32_t slot = 0; slot < x.m->root_slot_count; ++slot) {
        const M4& from = S.has_prev_root[slot] != 0u ? S.prev_root[slot] : S.root_target[slot];
        const M4 start = lerp_m4_ortho(from, S.root_target[slot], t);
        std::memcpy(hist.slots + sizeof(M4) * slot, &start, sizeof start);
    }
}

void x5_fc(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t n = rd(b, 4u);
    for (uint32_t c = 0; c < n; ++c) {
        uint32_t* st = chain_state(x, c);
        if ((st[1] & kTrig) == 0u && st[0] > 0u && x.substeps > 0u) --st[0];
        st[1] &= kPending;
        if (ExtStats* s = x.rt->stats_of(*x.slot, c, x.warmup)) s->w[1] = st[0];
    }
    for (uint32_t s = 0; s < rd(b, 8u); ++s) {
        uint32_t* st = sheet_state(x, s);
        if ((st[1] & kTrig) == 0u && st[0] > 0u && x.substeps > 0u) --st[0];
        st[1] &= kPending;
    }
}

void x5_ca(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t c = x.object;
    if (c >= rd(b, 4u)) return;
    const Rec r = rec(b, c);
    if (neutral(r)) return;  // the base carry, untouched
    uint32_t* st = chain_state(x, c);
    const bool full = !x.warmup && (st[1] & kFull) != 0u;
    // a re-homed chain rests under this frame's root and follows the slot rigidly
    const bool rehomed = !x.warmup && (st[1] & kRehomed) != 0u;
    const float at0 = (r.tr >= 0.0f) ? r.tr : (1.0f - *x.alpha_lin);
    const float ar0 = (r.rr >= 0.0f) ? r.rr : (1.0f - *x.alpha_ang);
    float at = at0, ar = ar0, w = r.w;
    if (full || rehomed) {
        at = 1.0f;
        ar = 1.0f;
        w = 0.0f;
    } else if (!x.warmup && r.policy == 3u && st[0] > 0u && r.fade_frames > 0u &&
               (x.m->chains[c].flags & MIYURA_CHAIN_FLAG_MOVING_BODY) == 0u) {
        const uint32_t fr = st[0] < r.fade_frames ? st[0] : r.fade_frames;
        const float f = static_cast<float>(fr) / static_cast<float>(r.fade_frames);
        at = at0 + ((1.0f - at0) * f);
        ar = ar0 + ((1.0f - ar0) * f);
    }
    *x.take_carry = true;
    *x.alpha_lin = 1.0f - at;
    *x.alpha_ang = 1.0f - ar;

    const Model& m = *x.m;
    const StateView& S = *x.S;
    const ChainParam& ch = m.chains[c];
    const M4& M0 = (rehomed && x.substep == 0u) ? S.root_target[ch.root_transform_slot]
                                                : S.root_sub0[ch.root_transform_slot];
    const M4& M1 = S.root_sub1[ch.root_transform_slot];
    const V3 t0 = translation(M0);
    const V3 T = sub(translation(M1), t0);
    const bool use_ref = w > 0.0f;
    const M4& R0 = S.root_sub0[use_ref ? r.ref : 0u];
    const M4& R1 = S.root_sub1[use_ref ? r.ref : 0u];
    const V3 tr0 = translation(R0);
    const V3 TR = sub(translation(R1), tr0);
    const bool capped = !rehomed && r.cap >= 0.0f;
    const float cap = r.cap * x.h;
    if (x.own_carry) *x.own_carry = use_ref || capped;  // a white-box call of the hook may pass none
    const History hist = history(x);
    if (hist.h != nullptr && r.policy >= 2u && (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u) {
        if (x.warmup) {  // frozen roots and damped velocities: nothing of an earlier motion holds afterwards
            hist.set_h(0.0f);
            st[1] &= ~kPending;
        } else {
            std::memcpy(hist.alphas + 8u * c, &at0, 4u);
            std::memcpy(hist.alphas + 8u * c + 4u, &ar0, 4u);
            if ((st[1] & kPending) != 0u && !full && !rehomed) {
                const float inv_h = 1.0f / x.h;
                for (uint32_t i = 1u; i < ch.node_count; ++i) {
                    if (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) continue;
                    const uint32_t n = ch.first_node + i;
                    const V3 held = chain_share(r, at0, ar0, x.h, S.root_sub0, S.root_sub1, ch.root_transform_slot, S.p[n]);
                    S.v[n] = add(S.v[n], mul(inv_h, held));
                }
                st[1] &= ~kPending;
            }
        }
    }
    for (uint32_t i = 1u; i < ch.node_count; ++i) {
        if (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) continue;
        const uint32_t n = ch.first_node + i;
        const V3 p = S.p[n];
        const V3 rp = sub(p, t0);
        const V3 Om = sub(transform_dir(M1, inverse_vector(M0, rp)), rp);
        V3 shift = add(mul(at, T), mul(ar, Om));
        if (use_ref) {  // second term
            const V3 rq = sub(p, tr0);
            const V3 OmR = sub(transform_dir(R1, inverse_vector(R0, rq)), rq);
            shift = add(shift, mul(w, add(mul(1.0f - at, TR), mul(1.0f - ar, OmR))));
        }
        if (capped) {
            const V3 SP = add(T, Om);
            const V3 dres = limit(sub(SP, shift), v3_zero(), cap);
            shift = sub(SP, dres);
        }
        S.p[n] = add(p, shift);
        const V3 v = S.v[n];
        const V3 v_rot = transform_dir(M1, inverse_vector(M0, v));
        S.v[n] = add(v, mul(ar, sub(v_rot, v)));
    }
}

// The carry of a sheet: what stage A would do with the record's ratios (the sheet root's motion), moved towards the rigid
// motion of each particle's own column by f: 1 on a full or re-homed substep. No fade: a sheet record has the flag.
void x5_ha(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t n = rd(b, 4u), s = x.object;
    if (s >= rd(b, 8u)) return;
    const Rec r = rec(b, n + s);
    if (neutral(r)) return;
    uint32_t* st = sheet_state(x, s);
    const bool full = !x.warmup && (st[1] & kFull) != 0u;
    const bool rehomed = !x.warmup && (st[1] & kRehomed) != 0u;
    const float at0 = (r.tr >= 0.0f) ? r.tr : (1.0f - *x.alpha_lin);
    const float ar0 = (r.rr >= 0.0f) ? r.rr : (1.0f - *x.alpha_ang);
    const float f = (full || rehomed) ? 1.0f : 0.0f;
    const float at = at0 + ((1.0f - at0) * f);
    const float ar = ar0 + ((1.0f - ar0) * f);
    const float w = (full || rehomed) ? 0.0f : r.w;
    *x.take_carry = true;
    *x.alpha_lin = 1.0f - at;
    *x.alpha_ang = 1.0f - ar;

    const Model& m = *x.m;
    const StateView& S = *x.S;
    const SheetParam& sh = m.sheets[s];
    const M4* from = S.root_sub0;  // a re-homed or carried sheet is held: it sees this frame's transforms only
    const M4& M0 = from[sh.root_transform_slot];
    const M4& M1 = S.root_sub1[sh.root_transform_slot];
    const V3 t0 = translation(M0);
    const V3 T = sub(translation(M1), t0);
    const bool use_ref = w > 0.0f;
    const M4& R0 = S.root_sub0[use_ref ? r.ref : 0u];
    const M4& R1 = S.root_sub1[use_ref ? r.ref : 0u];
    const V3 tr0 = translation(R0);
    const V3 TR = sub(translation(R1), tr0);
    const bool capped = !full && !rehomed && r.cap >= 0.0f;
    const float cap = r.cap * x.h;
    const History hist = history(x);
    if (hist.h != nullptr && r.policy >= 2u) {
        const uint32_t o = m.chain_count + s;
        if (x.warmup) {
            hist.set_h(0.0f);
            st[1] &= ~kPending;
        } else {
            std::memcpy(hist.alphas + 8u * o, &at0, 4u);
            std::memcpy(hist.alphas + 8u * o + 4u, &ar0, 4u);
            if ((st[1] & kPending) != 0u && !full && !rehomed) {
                for (uint32_t i = sh.first_particle; i < sh.first_particle + sh.particle_count; ++i) {
                    const SheetParticleParam& pp = m.sheet_particles[i];
                    if (pp.inv_mass == 0.0f) continue;
                    S.sheet_p_prev[i] = sub(S.sheet_p_prev[i], sheet_share(m, sh, pp, r, at0, ar0, x.h, S.root_sub0,
                                                                          S.root_sub1, S.sheet_p[i]));
                }
                st[1] &= ~kPending;
            }
        }
    }
    for (uint32_t i = 0; i < sh.particle_count; ++i) {  // anchored ones too: the solver reads their carry
        const SheetParticleParam& pp = m.sheet_particles[sh.first_particle + i];
        V3& p = S.sheet_p[sh.first_particle + i];
        V3& q = S.sheet_p_prev[sh.first_particle + i];
        const V3 rp = sub(p, t0);
        const V3 Om = sub(transform_dir(M1, inverse_vector(M0, rp)), rp);
        const V3 base = add(mul(at0, T), mul(ar0, Om));
        const V3 body = sheet_body_shift(m, sh, pp, from, S.root_sub1, p);
        V3 shift = add(base, mul(f, sub(body, base)));
        if (use_ref) {  // second term
            const V3 rq = sub(p, tr0);
            const V3 OmR = sub(transform_dir(R1, inverse_vector(R0, rq)), rq);
            shift = add(shift, mul(w, add(mul(1.0f - at, TR), mul(1.0f - ar, OmR))));
        }
        if (capped) shift = sub(body, limit(sub(body, shift), v3_zero(), cap));  // on what is left to the body
        // the particle's own movement turns with the body by the rotation ratio
        const V3 d = sub(p, q);
        const V3 turned = sub(add(d, body), sheet_body_shift(m, sh, pp, from, S.root_sub1, sub(p, d)));
        p = add(p, shift);
        q = sub(p, add(d, mul(ar, sub(turned, d))));
    }
}

void x5_hook(const ExtCall& x) {
    if (x.hook == kHookFJ) x5_fj(x);
    else if (x.hook == kHookCA) x5_ca(x);
    else if (x.hook == kHookHA) x5_ha(x);
    else x5_fc(x);
}

const uint32_t kX5Default[4] = {16u, 0u, 0u, 0u};  // no records: every chain neutral

}  // namespace

ExtDesc x5_desc() {
    ExtDesc d;
    d.id = kExtX5;
    d.version = 2u;
    d.profile_mask = 1u << MIYURA_PROFILE_VERSION_3;
    d.state_class = MIYURA_EXT_STATE_HISTORY;
    d.hooks = hook_bit(kHookFJ) | hook_bit(kHookHA) | hook_bit(kHookCA) | hook_bit(kHookFC);
    d.default_params = kX5Default;
    d.word_class_of = x5_word_class;
    d.check_params = x5_check;
    d.state_bytes = x5_state_bytes;
    d.state_check = x5_state_check;
    d.state_init = x5_state_init;
    d.hook = x5_hook;
    d.stats_scope = kStatsChain;
    d.stats_keep = 4u | 8u;  // jump_count and its saturation flag are session totals
    return d;
}

}  // namespace miyura
