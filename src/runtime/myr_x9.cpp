// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>

#include "collision/myr_collision.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "runtime/myr_ext_builtin.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

constexpr uint32_t kHead = 16u, kRec = 20u;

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

inline uint32_t ro(uint32_t c) { return kHead + kRec * c; }

MiyuraStatus x9_check(const Model& m, const uint8_t* b, uint32_t bytes, ErrDetail* e) {
    const MiyuraStatus V = MIYURA_ERR_VALIDATION_FAILED;
    if (bytes < kHead) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    const uint32_t n = rd(b, 4u);
    if (static_cast<uint64_t>(rd(b, 0u)) != 16ull + 20ull * n) return bad(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    for (uint32_t c = 0; c < n; ++c)  // L2
        if (rd(b, ro(c) + 12u) & ~3u) return bad(e, V, ro(c) + 12u, static_cast<int32_t>(c));
    if (n != 0u && n != m.chain_count) return bad(e, V, 4u);  // L3
    for (uint32_t c = 0; c < n; ++c) {                        // L4
        const uint32_t fd = rd(b, ro(c) + 8u);
        if (fd == 0u || fd >= m.chains[c].node_count) return bad(e, V, ro(c) + 8u, static_cast<int32_t>(c));
    }
    const uint32_t it = rd(b, 8u);  // L6
    if (it < 1u || it > 8u) return bad(e, V, 8u);
    if (!nonneg_le(rf(b, 12u), 1.0f)) return bad(e, V, 12u);
    for (uint32_t c = 0; c < n; ++c)
        if (!nonneg_le(rf(b, ro(c) + 16u), 100.0f)) return bad(e, V, ro(c) + 16u, static_cast<int32_t>(c));
    return MIYURA_OK;
}

// struct_size, chain_count and the record masks / first_depth / flags are T; iteration_count,
// repulsion_stiffness and radius_scale are P.
char x9_word_class(const uint8_t*, uint32_t, uint32_t w) {
    if (w < 4u) return w < 2u ? 'T' : 'P';
    return ((w - 4u) % 5u) == 4u ? 'P' : 'T';
}

constexpr uint32_t kNoRing = 0xFFFFFFFFu;
constexpr uint32_t kSegFlag = 1u, kShellFlag = 2u;
constexpr uint32_t kMinRing = 4u;

inline uint32_t touched_bytes(const Model& m) { return (m.total_chain_nodes + 3u) & ~3u; }
inline uint32_t max_rings(const Model& m) { return m.chain_count / kMinRing; }

uint32_t x9_state_bytes(const Model& m, const uint8_t*) {
    return touched_bytes(m) + 12u * m.chain_count + 24u * max_rings(m);
}

bool paired(const uint8_t* b, uint32_t a, uint32_t c) {
    const uint32_t ga = rd(b, ro(a)), ca = rd(b, ro(a) + 4u), gc = rd(b, ro(c)), cc = rd(b, ro(c) + 4u);
    return (ga & cc) != 0u && (gc & ca) != 0u;
}

inline float eff_radius(float r, float s) { return (s == 1.0f) ? r : (r * s); }

struct Ring {
    V3 o, ax;  // O0 and the unit axis; ax zero when degenerate
};

struct Ctx {
    const Model* m;
    const StateView* S;
    uint8_t* touched;
    float k;
    uint32_t* ring_of;  // per chain, kNoRing for non-members
    float* band;        // per chain: u_top, u_bot
    Ring* rings;
    uint32_t ring_count;
    const uint8_t* b;   // the parameter block (members' radius_scale)
    ExtRuntime* rt = nullptr;  // statistics (null slot: none)
    const ExtSlot* slot = nullptr;
    bool warmup = false;
};

// One acting contact for the statistics: the instance and chains a and c (c = kNoObject: a chord push on a).
void hit(const Ctx& x, uint32_t a, uint32_t c, V3 push) {
    if (!x.slot) return;
    const float l = sqrt_f32(len2(push));
    auto one = [&](uint32_t o) {
        if (ExtStats* s = x.rt->stats_of(*x.slot, o, x.warmup)) {
            stats_inc(*s, 1u);
            stats_fmax(*s, l);
        }
    };
    one(kNoObject);
    one(a);
    if (c != kNoObject) one(c);
}

inline V3 perp(V3 v, V3 ax) { return sub(v, mul(dot(v, ax), ax)); }

// The displacements of a shell point C (dsh) and a non-shell point Q (dns) of one hit, R the contact
// radius. Inside the shell radially and within the member's band, a non-shell point that sits inward of C is pushed
// out to the outer surface alone; above the band an inward radial part of its push is flipped. False: unchanged.
bool shell_adjust(const Ctx& x, uint32_t sh, V3 Q, V3 C, float R, V3* dns, V3* dsh) {
    const Ring& rg = x.rings[x.ring_of[sh]];
    if (len2(rg.ax) == 0.0f) return false;
    const V3 Qp = perp(sub(Q, rg.o), rg.ax), Cp = perp(sub(C, rg.o), rg.ax);
    const float qq = len2(Qp), cc = len2(Cp);
    if (!(qq < cc)) return false;
    const float u = dot(sub(Q, rg.o), rg.ax);
    const float ut = x.band[2u * sh], ub = x.band[2u * sh + 1u];
    if (u >= ut && u <= ub) {
        if (!(cc > k::EPS_GEOM)) return false;
        const V3 nout = mul(1.0f / sqrt_f32(cc), Cp);
        const float s = dot(sub(Q, C), nout);
        if (!(s < 0.0f)) return false;
        *dns = mul(R - s, nout);
        *dsh = v3_zero();
        return true;
    }
    // Above the top rim the non-shell push is flipped outward and the shell point keeps still, as in the band branch;
    // otherwise both move the same way and a light non-shell node sinks deeper .
    // No non-shell chain paired with a ring is meant to stay inside it (rig keeps inner
    // layers unpaired or in a ring of their own), so no inner-radius cutoff is needed.
    if (u < ut && qq > k::EPS_GEOM) {
        const V3 rh = mul(1.0f / sqrt_f32(qq), Qp);
        const float dn = dot(*dns, rh);
        if (!(dn < 0.0f)) return false;
        *dns = sub(*dns, mul(2.0f * dn, rh));
        *dsh = v3_zero();
        return true;
    }
    return false;
}

// Which side of a pair is the shell: 0 none, 1 a, 2 c.
inline int shell_side(const Ctx& x, uint32_t a, uint32_t c) {
    if (x.ring_count == 0u) return 0;
    const bool ra = x.ring_of[a] != kNoRing, rc = x.ring_of[c] != kNoRing;
    return (ra == rc) ? 0 : (ra ? 1 : 2);
}

// on node (a, i) vs node (c, j).
bool node_pair(const Ctx& x, uint32_t a, uint32_t i, uint32_t c, uint32_t j, float sa, float sc) {
    const Model& m = *x.m;
    const bool fa = ext_node_free(m, a, i), fc = ext_node_free(m, c, j);
    if (!fa && !fc) return false;
    const uint32_t ia = m.chains[a].first_node + i, ic = m.chains[c].first_node + j;
    V3& P = x.S->p[ia];
    V3& Q = x.S->p[ic];
    const float R = eff_radius(m.node(a, i).radius, sa) + eff_radius(m.node(c, j).radius, sc);
    const V3 d = sub(P, Q);
    const float q = len2(d);
    if (!(q > k::EPS_GEOM) || !(q < (R * R))) return false;
    const float kmag = (R / sqrt_f32(q)) - 1.0f;
    V3 dp = mul(kmag, d);
    if (x.k != 1.0f) dp = mul(x.k, dp);
    float alA = 1.0f, alB = 1.0f;
    if (fa && fc) {
        const float wA = m.node(a, i).mass, wB = m.node(c, j).mass;
        const float ws = wA + wB;
        alA = wB / ws;
        alB = wA / ws;
    }
    V3 dA = mul(alA, dp), dC = V3{-(alB * dp.x), -(alB * dp.y), -(alB * dp.z)};
    bool wa = fa, wc = fc;
    const int sh = shell_side(x, a, c);
    if (sh == 1 && fc) {
        if (shell_adjust(x, a, Q, P, R, &dC, &dA) && len2(dA) == 0.0f) wa = false;
    } else if (sh == 2 && fa) {
        if (shell_adjust(x, c, P, Q, R, &dA, &dC) && len2(dC) == 0.0f) wc = false;
    }
    if (wa) {
        P = add(P, dA);
        x.touched[ia] = 1u;
    }
    if (wc) {
        Q = add(Q, dC);
        x.touched[ic] = 1u;
    }
    hit(x, a, c, dp);
    return true;
}

// Writes the share D of one segment (near n0, far n1, closest parameter t) with the lock.
void seg_write(const Ctx& x, uint32_t ch, uint32_t i, float t, V3 D) {
    const Model& m = *x.m;
    const bool f0 = ext_node_free(m, ch, i - 1u), f1 = ext_node_free(m, ch, i);
    const uint32_t n0 = m.chains[ch].first_node + i - 1u, n1 = n0 + 1u;
    if (!f0) {
        x.S->p[n1] = add(x.S->p[n1], D);
        x.touched[n1] = 1u;
    } else if (!f1) {
        x.S->p[n0] = add(x.S->p[n0], D);
        x.touched[n0] = 1u;
    } else {
        x.S->p[n0] = add(x.S->p[n0], mul(1.0f - t, D));
        x.S->p[n1] = add(x.S->p[n1], mul(t, D));
        x.touched[n0] = 1u;
        x.touched[n1] = 1u;
    }
}

// on segment (a, i-1..i) vs segment (c, j-1..j).
bool seg_pair(const Ctx& x, uint32_t a, uint32_t i, uint32_t c, uint32_t j, float sa, float sc) {
    const Model& m = *x.m;
    const bool la = !ext_node_free(m, a, i - 1u) && !ext_node_free(m, a, i);
    const bool lc = !ext_node_free(m, c, j - 1u) && !ext_node_free(m, c, j);
    if (la && lc) return false;
    const StateView& S = *x.S;
    const uint32_t fa = m.chains[a].first_node, fc = m.chains[c].first_node;
    const V3 A0 = S.p[fa + i - 1u], A1 = S.p[fa + i], B0 = S.p[fc + j - 1u], B1 = S.p[fc + j];
    const V3 uA = sub(A1, A0), uB = sub(B1, B0);
    const float qA = len2(uA), qB = len2(uB);
    float tA = 1.0f, tB = 1.0f;
    V3 Q = A1, C = B1;
    if (qA <= k::EPS_GEOM && qB <= k::EPS_GEOM) {
    } else if (qB <= k::EPS_GEOM) {
        tA = clamp(dot(sub(B1, A0), uA) / qA, 0.0f, 1.0f);
        Q = add(A0, mul(tA, uA));
    } else if (qA <= k::EPS_GEOM) {
        tB = clamp(dot(sub(A1, B0), uB) / qB, 0.0f, 1.0f);
        C = add(B0, mul(tB, uB));
    } else {
        closest_points_segment_segment(A0, A1, B0, B1, &tA, &tB);
        Q = add(A0, mul(tA, uA));
        C = add(B0, mul(tB, uB));
    }
    const float R = eff_radius(m.node(a, i).radius, sa) + eff_radius(m.node(c, j).radius, sc);
    const V3 d = sub(Q, C);
    const float q = len2(d);
    if (!(q > k::EPS_GEOM) || !(q < (R * R))) return false;
    const float kmag = (R / sqrt_f32(q)) - 1.0f;
    V3 dp = mul(kmag, d);
    if (x.k != 1.0f) dp = mul(x.k, dp);
    float alA = 1.0f, alB = 1.0f;
    if (!la && !lc) {
        const float wA = m.node(a, i).mass, wB = m.node(c, j).mass;
        const float ws = wA + wB;
        alA = wB / ws;
        alB = wA / ws;
    }
    V3 dA = mul(alA, dp), dC = V3{-(alB * dp.x), -(alB * dp.y), -(alB * dp.z)};
    bool wa = !la, wc = !lc;
    const int sh = shell_side(x, a, c);
    if (sh == 1 && !lc) {
        if (la) dC = V3{-dp.x, -dp.y, -dp.z};
        if (shell_adjust(x, a, C, Q, R, &dC, &dA) && len2(dA) == 0.0f) wa = false;
    } else if (sh == 2 && !la) {
        if (lc) dA = dp;
        if (shell_adjust(x, c, Q, C, R, &dA, &dC) && len2(dC) == 0.0f) wc = false;
    }
    if (wa) seg_write(x, a, i, tA, dA);
    if (wc) seg_write(x, c, j, tB, dC);
    hit(x, a, c, dp);
    return true;
}

// Rings (static: the T fields) and, per iteration, their frames and the members' bands.
uint32_t build_rings(const uint8_t* b, const Model& m, uint32_t* ring_of) {
    const uint32_t n = rd(b, 4u);
    for (uint32_t c = 0; c < m.chain_count; ++c) ring_of[c] = kNoRing;
    uint32_t r = 0u;
    for (uint32_t c = 0; c < n; ++c) {
        if ((rd(b, ro(c) + 12u) & kShellFlag) == 0u || ring_of[c] != kNoRing) continue;
        const uint32_t g = rd(b, ro(c));
        uint32_t cnt = 0u;
        for (uint32_t k2 = c; k2 < n; ++k2)
            if ((rd(b, ro(k2) + 12u) & kShellFlag) != 0u && rd(b, ro(k2)) == g) ++cnt;
        if (cnt < kMinRing) continue;
        for (uint32_t k2 = c; k2 < n; ++k2)
            if ((rd(b, ro(k2) + 12u) & kShellFlag) != 0u && rd(b, ro(k2)) == g) ring_of[k2] = r;
        ++r;
    }
    return r;
}

void build_frames(const Ctx& x) {
    const Model& m = *x.m;
    const StateView& S = *x.S;
    for (uint32_t r = 0; r < x.ring_count; ++r) {
        V3 s0 = v3_zero(), s1 = v3_zero();
        uint32_t cnt = 0u;
        for (uint32_t c = 0; c < m.chain_count; ++c) {
            if (x.ring_of[c] != r) continue;
            const ChainParam& ch = m.chains[c];
            s0 = add(s0, S.p[ch.first_node]);
            s1 = add(s1, S.p[ch.first_node + ch.node_count - 1u]);
            ++cnt;
        }
        const float inv = 1.0f / static_cast<float>(cnt);
        Ring& rg = x.rings[r];
        rg.o = mul(inv, s0);
        const V3 a = sub(mul(inv, s1), rg.o);
        const float q = len2(a);
        rg.ax = (q > k::EPS_GEOM) ? mul(1.0f / sqrt_f32(q), a) : v3_zero();
        for (uint32_t c = 0; c < m.chain_count; ++c) {
            if (x.ring_of[c] != r) continue;
            const ChainParam& ch = m.chains[c];
            float lo = dot(sub(S.p[ch.first_node], rg.o), rg.ax), hi = lo;
            for (uint32_t i = 1u; i < ch.node_count; ++i) {
                const float u = dot(sub(S.p[ch.first_node + i], rg.o), rg.ax);
                if (u < lo) lo = u;
                if (u > hi) hi = u;
            }
            x.band[2u * c] = lo;
            x.band[2u * c + 1u] = hi;
        }
    }
}

// Member c of a ring at axial height u: the point and radius on its first segment spanning u. The radius takes the
// member's radius_scale as node pairs do.
bool member_at(const Ctx& x, const Ring& rg, uint32_t c, float u, V3* s, float* rad) {
    const Model& m = *x.m;
    const ChainParam& ch = m.chains[c];
    for (uint32_t i = 1u; i < ch.node_count; ++i) {
        const V3 p0 = x.S->p[ch.first_node + i - 1u], p1 = x.S->p[ch.first_node + i];
        const float u0 = dot(sub(p0, rg.o), rg.ax), u1 = dot(sub(p1, rg.o), rg.ax);
        const float lo = (u0 < u1) ? u0 : u1, hi = (u0 < u1) ? u1 : u0;
        if (!(u >= lo && u <= hi) || !((hi - lo) > k::EPS_GEOM)) continue;
        const float t = (u - u0) / (u1 - u0);
        *s = add(p0, mul(t, sub(p1, p0)));
        const float sc = rf(x.b, ro(c) + 16u);
        const float r0 = eff_radius(m.node(c, i - 1u).radius, sc), r1 = eff_radius(m.node(c, i).radius, sc);
        *rad = r0 + (t * (r1 - r0));
        return true;
    }
    return false;
}

// The ring push for one point p (radius rad) against ring r: the outward push, if any. Angles and the outward side are
// taken about the ring axis at height u, not the centroid of the members that reach u: with members on one side only
// the centroid leaves the axis and the chord normal could point inward.
bool chord_block(const Ctx& x, uint32_t r, V3 p, float rad, V3* D) {
    const Model& m = *x.m;
    const Ring& rg = x.rings[r];
    if (len2(rg.ax) == 0.0f) return false;
    const float u = dot(sub(p, rg.o), rg.ax);
    const V3 ou = add(rg.o, mul(u, rg.ax));
    const V3 w = perp(sub(p, ou), rg.ax);
    const float ww = len2(w);
    if (!(ww > k::EPS_GEOM)) return false;
    bool hl = false, hr = false;
    float cl = -2.0f, cr = -2.0f, rl = 0.0f, rr2 = 0.0f;
    V3 sl{}, sr{}, vl{}, vr{};
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        V3 s;
        float rr;
        if (x.ring_of[c] != r || !member_at(x, rg, c, u, &s, &rr)) continue;
        const V3 v = perp(sub(s, ou), rg.ax);
        const float vv = len2(v);
        if (!(vv > k::EPS_GEOM)) continue;
        const float cs = dot(w, v) / sqrt_f32(ww * vv);
        if (dot(rg.ax, cross(w, v)) >= 0.0f) {
            if (cs > cl) {
                hl = true;
                cl = cs;
                sl = s;
                vl = v;
                rl = rr;
            }
        } else if (cs > cr) {
            hr = true;
            cr = cs;
            sr = s;
            vr = v;
            rr2 = rr;
        }
    }
    if (!hl || !hr || !(dot(rg.ax, cross(vr, vl)) > 0.0f)) return false;  // sector under 180 degrees
    V3 nrm = cross(rg.ax, sub(sl, sr));
    const float nn = len2(nrm);
    if (!(nn > k::EPS_GEOM)) return false;
    nrm = mul(1.0f / sqrt_f32(nn), nrm);
    if (dot(nrm, sub(sl, ou)) < 0.0f) nrm = V3{-nrm.x, -nrm.y, -nrm.z};
    const float gap = ((rl + rr2) * 0.5f) + rad;
    const float dist = dot(sub(p, sr), nrm);
    if (!(dist < gap)) return false;
    *D = mul(gap - dist, nrm);
    return true;
}

// The ring push after one iteration's pairs: rings ascending, then the non-shell chains paired with the ring.
bool chord_pass(const Ctx& x, const uint8_t* b) {
    const Model& m = *x.m;
    const uint32_t n = rd(b, 4u);
    bool any = false;
    for (uint32_t r = 0; r < x.ring_count; ++r) {
        for (uint32_t c = 0; c < n; ++c) {
            if (x.ring_of[c] != kNoRing) continue;
            bool p = false;
            for (uint32_t k2 = 0; k2 < n && !p; ++k2) p = x.ring_of[k2] == r && paired(b, c, k2);
            if (!p) continue;
            const uint32_t fd = rd(b, ro(c) + 8u);
            const float sc = rf(b, ro(c) + 16u);
            const ChainParam& ch = m.chains[c];
            for (uint32_t i = fd; i < ch.node_count; ++i) {
                if (!ext_node_free(m, c, i)) continue;
                V3 D;
                const uint32_t id = ch.first_node + i;
                if (chord_block(x, r, x.S->p[id], eff_radius(m.node(c, i).radius, sc), &D)) {
                    x.S->p[id] = add(x.S->p[id], D);
                    x.touched[id] = 1u;
                    any = true;
                    hit(x, c, kNoObject, D);
                }
            }
            if ((rd(b, ro(c) + 12u) & kSegFlag) == 0u) continue;
            for (uint32_t i = fd; i < ch.node_count; ++i) {
                if (!ext_node_free(m, c, i - 1u) && !ext_node_free(m, c, i)) continue;
                const V3 mid = mul(0.5f, add(x.S->p[ch.first_node + i - 1u], x.S->p[ch.first_node + i]));
                V3 D;
                if (chord_block(x, r, mid, eff_radius(m.node(c, i).radius, sc), &D)) {
                    seg_write(x, c, i, 0.5f, D);
                    any = true;
                    hit(x, c, kNoObject, D);
                }
            }
        }
    }
    return any;
}

void x9_bx2(const ExtCall& x) {
    const uint8_t* b = x.rt->param_ptr(*x.slot);
    const uint32_t n = rd(b, 4u);
    const float k = rf(b, 12u);
    if (n == 0u || !(k > 0.0f)) return;  // items 1 and 2
    const Model& m = *x.m;
    bool pairs = false;
    for (uint32_t a = 0; a + 1u < n && !pairs; ++a)
        for (uint32_t c = a + 1u; c < n && !pairs; ++c) pairs = paired(b, a, c);
    if (!pairs) return;
    uint8_t* st = x.rt->state_ptr(*x.slot);
    std::memset(st, 0, x.slot->state_bytes);
    const uint32_t tb = touched_bytes(m);
    Ctx cx{&m, x.S, st, k, reinterpret_cast<uint32_t*>(st + tb), reinterpret_cast<float*>(st + tb + 4u * m.chain_count),
           reinterpret_cast<Ring*>(st + tb + 12u * m.chain_count), 0u, b, x.rt, x.slot, x.warmup};
    if (ExtStats* s = x.rt->stats_of(*x.slot, kNoObject, x.warmup)) {  // candidate chain pairs (set, not summed)
        uint32_t total = 0u;
        for (uint32_t a = 0; a < n; ++a) {
            uint32_t mine = 0u;
            for (uint32_t c = 0; c < n; ++c)
                if (c != a && paired(b, a, c)) ++mine;
            total += mine;
            x.rt->stats_of(*x.slot, a, false)->w[0] = mine;
        }
        s->w[0] = total / 2u;
    }
    cx.ring_count = build_rings(b, m, cx.ring_of);
    bool any = false;
    const uint32_t iters = rd(b, 8u);
    for (uint32_t t = 0; t < iters; ++t) {
        if (cx.ring_count > 0u) build_frames(cx);
        for (uint32_t a = 0; a + 1u < n; ++a) {
            for (uint32_t c = a + 1u; c < n; ++c) {
                if (!paired(b, a, c)) continue;
                const uint32_t da = rd(b, ro(a) + 8u), dc = rd(b, ro(c) + 8u);
                const float sa = rf(b, ro(a) + 16u), sc = rf(b, ro(c) + 16u);
                const uint32_t Na = m.chains[a].node_count, Nc = m.chains[c].node_count;
                for (uint32_t i = da; i < Na; ++i)
                    for (uint32_t j = dc; j < Nc; ++j) any = node_pair(cx, a, i, c, j, sa, sc) || any;
                if ((rd(b, ro(a) + 12u) & rd(b, ro(c) + 12u) & kSegFlag) != 0u)
                    for (uint32_t i = da; i < Na; ++i)
                        for (uint32_t j = dc; j < Nc; ++j) any = seg_pair(cx, a, i, c, j, sa, sc) || any;
            }
        }
        if (cx.ring_count > 0u) any = chord_pass(cx, b) || any;
    }
    if (!any) return;  // no hit, nothing written
    const StateView& S = *x.S;
    for (uint32_t c = 0; c < m.chain_count; ++c) {
        const uint32_t f0 = m.chains[c].first_node;
        for (uint32_t i = 1u; i < m.chains[c].node_count; ++i) {
            if (!cx.touched[f0 + i]) continue;
            S.p[f0 + i] = limit(S.p[f0 + i], S.p[f0 + i - 1u], m.node(c, i).bone_length);
        }
    }
}

const uint32_t kX9Default[4] = {16u, 0u, 1u, 0x3F800000u};  // no records, one iteration, stiffness 1 (neutral)

}  // namespace

ExtDesc x9_desc() {
    ExtDesc d;
    d.id = kExtX9;
    d.version = 2u;
    d.profile_mask = 1u << MIYURA_PROFILE_VERSION_3;
    d.state_class = MIYURA_EXT_STATE_SCRATCH;
    d.hooks = hook_bit(kHookBX2);
    d.default_params = kX9Default;
    d.word_class_of = x9_word_class;
    d.check_params = x9_check;
    d.state_bytes = x9_state_bytes;
    d.hook = x9_bx2;
    d.stats_scope = kStatsInstance | kStatsChain;
    return d;
}

}  // namespace miyura
