// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "chain/myr_chain.h"

#include "math/myr_dd_internal.h"

namespace miyura {

namespace {

constexpr int kRodRounds = 12;          // Newton rounds of a solve at most; a resting strand takes two, a running one three
constexpr double kRodDone = 1.0e-5;     // the solve ends when no node moved further than this in a round, m
constexpr double kRodStiff = 2000.0;    // length (and rigid joint) stiffness in units of 1 / h^2
// A held node comes out of a surface it began in at this speed at most, m/s: of a collider, and of a guarding sheet. Slow for the
// sheet: a strand shut in the folds of a skirt is inside whichever way it goes, and every push swings it (at 0.5 a ribbon in the
// lap of a squatting character thrashed by 5 cm a frame, for ever). Slow for limbs too, running hair stays in them too long.
constexpr double kRodOutBody = 0.5;
constexpr double kRodOutSheet = 0.05;
constexpr int kRodContactPasses = 3;    // solves with held nodes per substep, while new nodes are hit
// The collision looks at a node again when a solve moved it by more than this since the last look, m. So a solve can
// leave a node up to this far inside a surface it did not touch before; the next substep's collision finds it.
constexpr float kRodLookAgain = 0.002f;
constexpr double kRodCone = 200.0;      // stiffness of a joint past its cone in units of 1 / h^2; a tenth of a contact's
constexpr double kRodStray = 1.0e-4;    // a solve whose last round still moved a node further than this has not converged, m
constexpr double kRodMinLen = 1.0e-4;   // shortest segment the energy knows, m
constexpr double kRodMinDist = 1.0e-7;  // shortest node distance a direction is taken from, m
constexpr int kBand = 9;                // nodes i-2 .. i couple: half bandwidth 8, and the diagonal
constexpr int kRows = 3 * (MIYURA_MAX_NODES_PER_CHAIN - 1);

struct D3 {
    double v[3];
};
struct R3 {
    D3 r[3];  // rows
};

D3 d3(V3 a) { return D3{{a.x, a.y, a.z}}; }
V3 to_v3(const D3& a) { return V3{static_cast<float>(a.v[0]), static_cast<float>(a.v[1]), static_cast<float>(a.v[2])}; }
double dot_d(const D3& a, const D3& b) { return ((a.v[0] * b.v[0]) + (a.v[1] * b.v[1])) + (a.v[2] * b.v[2]); }
D3 cross_d(const D3& a, const D3& b) {
    return D3{{(a.v[1] * b.v[2]) - (a.v[2] * b.v[1]), (a.v[2] * b.v[0]) - (a.v[0] * b.v[2]),
               (a.v[0] * b.v[1]) - (a.v[1] * b.v[0])}};
}
// a + s b
D3 add_scaled(const D3& a, double s, const D3& b) {
    return D3{{a.v[0] + (s * b.v[0]), a.v[1] + (s * b.v[1]), a.v[2] + (s * b.v[2])}};
}
D3 scaled(double s, const D3& a) { return D3{{s * a.v[0], s * a.v[1], s * a.v[2]}}; }
D3 sub_d(const D3& a, const D3& b) { return D3{{a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2]}}; }
D3 unit_or(const D3& a, const D3& fallback) {
    const double q = dot_d(a, a);
    if (!(q > (kRodMinDist * kRodMinDist))) return fallback;
    return scaled(1.0 / dd_detail::sqrt_d(q), a);
}

D3 rotate(const R3& A, const D3& a) { return D3{{dot_d(A.r[0], a), dot_d(A.r[1], a), dot_d(A.r[2], a)}}; }
D3 rotate_back(const R3& A, const D3& a) {
    return add_scaled(add_scaled(scaled(a.v[0], A.r[0]), a.v[1], A.r[1]), a.v[2], A.r[2]);
}
R3 rows_of(const M4& M) {
    R3 o;
    for (int a = 0; a < 3; ++a) o.r[a] = D3{{M.m[4 * a], M.m[4 * a + 1], M.m[4 * a + 2]}};
    return o;
}
R3 product(const R3& A, const R3& B) {
    R3 o;
    for (int a = 0; a < 3; ++a) {
        for (int e = 0; e < 3; ++e) {
            o.r[a].v[e] = ((A.r[a].v[0] * B.r[0].v[e]) + (A.r[a].v[1] * B.r[1].v[e])) + (A.r[a].v[2] * B.r[2].v[e]);
        }
    }
    return o;
}
// Smallest rotation of the unit vector p to the unit vector q; a half turn about a fixed axis across p when they are opposed.
R3 turn(const D3& p, const D3& q) {
    R3 o;
    const double c = dot_d(p, q);
    if (!(c > -0.999999)) {
        const D3 ref = (p.v[0] < 0.9 && p.v[0] > -0.9) ? D3{{1.0, 0.0, 0.0}} : D3{{0.0, 1.0, 0.0}};
        const D3 u = unit_or(cross_d(p, ref), D3{{0.0, 0.0, 1.0}});
        for (int a = 0; a < 3; ++a) {
            for (int e = 0; e < 3; ++e) o.r[a].v[e] = ((2.0 * u.v[a]) * u.v[e]) - (a == e ? 1.0 : 0.0);
        }
        return o;
    }
    const D3 v = cross_d(p, q);
    const double f = 1.0 / (1.0 + c);
    for (int a = 0; a < 3; ++a) {
        for (int e = 0; e < 3; ++e) o.r[a].v[e] = (a == e ? c : 0.0) + ((f * v.v[a]) * v.v[e]);
    }
    o.r[0].v[1] -= v.v[2];
    o.r[0].v[2] += v.v[1];
    o.r[1].v[0] += v.v[2];
    o.r[1].v[2] -= v.v[0];
    o.r[2].v[0] -= v.v[1];
    o.r[2].v[1] += v.v[0];
    return o;
}

// Symmetric positive definite band matrix: a[i][k] is element (i, i - k).
struct Band {
    double a[kRows][kBand];
    double r[kRows];  // right-hand side, then the solution
    int n;
};

void band_clear(Band& K) {
    for (int i = 0; i < K.n; ++i) {
        K.r[i] = 0.0;
        for (int j = 0; j < kBand; ++j) K.a[i][j] = 0.0;
    }
}
// Lower triangle only: an element above the diagonal is its mirror's business.
void band_add(Band& K, int i, int j, double v) {
    if (j <= i) K.a[i][i - j] += v;
}
// Banded Cholesky, then the two triangular solves in place on r.
void band_solve(Band& K) {
    const int n = K.n;
    for (int i = 0; i < n; ++i) {
        const int lo = (i >= kBand - 1) ? i - (kBand - 1) : 0;
        for (int j = lo; j <= i; ++j) {
            double s = K.a[i][i - j];
            for (int k = lo; k < j; ++k) s -= K.a[i][i - k] * K.a[j][j - k];
            K.a[i][i - j] = (i == j) ? dd_detail::sqrt_d(s > 1.0e-30 ? s : 1.0e-30) : (s / K.a[j][0]);
        }
    }
    for (int i = 0; i < n; ++i) {
        double s = K.r[i];
        for (int k = 1; k < kBand && i - k >= 0; ++k) s -= K.a[i][k] * K.r[i - k];
        K.r[i] = s / K.a[i][0];
    }
    for (int i = n - 1; i >= 0; --i) {
        double s = K.r[i];
        for (int k = 1; k < kBand && i + k < n; ++k) s -= K.a[i + k][k] * K.r[i + k];
        K.r[i] = s / K.a[i][0];
    }
}

// What one substep knows about the strand. Entry 0 is the root (only x).
struct Strand {
    uint32_t n;
    D3 rest[MIYURA_MAX_NODES_PER_CHAIN];  // rest direction in the parent's frame, unit
    D3 q[MIYURA_MAX_NODES_PER_CHAIN];     // bending target in the parent's frame
    D3 x[MIYURA_MAX_NODES_PER_CHAIN];
    D3 y[MIYURA_MAX_NODES_PER_CHAIN];
    double len[MIYURA_MAX_NODES_PER_CHAIN];
    double mu[MIYURA_MAX_NODES_PER_CHAIN];
    double kt[MIYURA_MAX_NODES_PER_CHAIN];
    const NodeParam* cone[MIYURA_MAX_NODES_PER_CHAIN];  // the node when its joint has a cone limit, else null
};
// The strand at the current iterate.
struct Pose {
    D3 d[MIYURA_MAX_NODES_PER_CHAIN];  // segment
    D3 t[MIYURA_MAX_NODES_PER_CHAIN];  // where the parent's frame puts the rest direction, unit
    D3 u[MIYURA_MAX_NODES_PER_CHAIN];  // where it puts the bending target
    D3 e[MIYURA_MAX_NODES_PER_CHAIN];  // segment direction, unit
    D3 g[MIYURA_MAX_NODES_PER_CHAIN];  // gradient of the bending and length energy by the segment
    double l[MIYURA_MAX_NODES_PER_CHAIN];
    double kt[MIYURA_MAX_NODES_PER_CHAIN];  // bending stiffness, the cone's included
};

// Held nodes of the solve after a contact.
struct Holds {
    uint8_t count[MIYURA_MAX_NODES_PER_CHAIN];
    RodPlane plane[MIYURA_MAX_NODES_PER_CHAIN][kRodPlanes];  // the node is held at dot(n, x) >= off of every one
};

void build_strand(const Model& m, const StateView& S, uint32_t c, float h, const RodKeep& keep, const V3* y, Strand& s) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    s.n = N;
    double total = 0.0;
    for (uint32_t i = 1u; i < N; ++i) total += static_cast<double>(m.node(c, i).bone_length);
    double mean = total / static_cast<double>(N - 1u);
    if (!(mean > kRodMinLen)) mean = kRodMinLen;
    const double ref = ch.stiffness_length;
    const double ih2 = 1.0 / (static_cast<double>(h) * h);
    const double ks = kRodStiff * ih2;
    R3 F = rows_of(S.root_sub0[ch.root_transform_slot]);  // parent frames of the last committed pose
    s.x[0] = d3(S.p[b]);
    double len_up = 0.0;
    for (uint32_t i = 1u; i < N; ++i) {
        const NodeParam& nd = m.node(c, i);
        const double L = (nd.bone_length > kRodMinLen) ? static_cast<double>(nd.bone_length) : kRodMinLen;
        const double Ld = (i > 1u) ? (0.5 * (L + len_up)) : (0.5 * L);  // length the joint stands for: half a segment at the clamp
        len_up = L;
        const D3 r = unit_or(d3(nd.rest_unit_dir), D3{{0.0, 1.0, 0.0}});
        s.rest[i] = r;
        s.len[i] = L;
        s.mu[i] = (0.5 * L) / mean;
        if (i > 1u) s.mu[i - 1u] = s.mu[i - 1u] + s.mu[i];
        s.x[i] = d3(keep.start[i]);
        s.y[i] = d3(y[i]);
        const bool limited = (ch.flags & MIYURA_CHAIN_FLAG_ANGLE_LIMIT) != 0u && (nd.flags & MIYURA_NODE_FLAG_HAS_LOCAL_CONE) != 0u &&
                             (nd.flags & MIYURA_NODE_FLAG_PINNED) == 0u;
        s.cone[i] = limited ? &nd : nullptr;

        // one material: bending stiffness over mass per length = rate^2 * stiffness_length^4, whatever the node spacing
        const double om = (static_cast<double>(ch.stiffness_rate) * nd.stiffness_mul) * keep.stiffness_wet;
        const double lam = (static_cast<double>(ch.damping_rate) * nd.damping_mul) * keep.damping_wet;
        const double B = (((om * om) * (ref * ref)) * (ref * ref)) / mean;
        const double kb = B / ((Ld * L) * L);
        const double beta = (om > 1.0e-6) ? (lam / (om * om)) : 0.0;  // damping of the bending rate, same damping ratio
        const double kd = (kb * beta) / h;
        const double kt = kb + kd;

        const D3 dv = d3(sub(keep.before[i], keep.before[i - 1u]));
        const D3 t = unit_or(rotate(F, r), r);
        const D3 target = scaled(L, r);
        if (nd.flags & MIYURA_NODE_FLAG_PINNED) {  // rigid to its parent: stage E puts it at rest_local_pos in that frame
            s.q[i] = d3(nd.rest_local_pos);
            const double q = dd_detail::sqrt_d(dot_d(s.q[i], s.q[i]));
            s.len[i] = (q > kRodMinLen) ? q : kRodMinLen;
            s.kt[i] = ks;
        } else {
            const D3 bend = sub_d(rotate_back(F, dv), scaled(static_cast<double>(nd.bone_length), r));
            s.q[i] = add_scaled(target, (kt > 0.0) ? (kd / kt) : 0.0, bend);
            s.kt[i] = (kt < ks) ? kt : ks;
        }
        F = product(turn(t, unit_or(dv, t)), F);
    }
}

void pose_strand(const Strand& s, const R3& root, double kc, Pose& p) {
    R3 F = root;
    for (uint32_t i = 1u; i < s.n; ++i) {
        p.d[i] = sub_d(s.x[i], s.x[i - 1u]);
        p.t[i] = unit_or(rotate(F, s.rest[i]), s.rest[i]);
        p.kt[i] = s.kt[i];
        D3 q = s.q[i];
        V3 on_cone{};
        if (kc > 0.0 && s.cone[i] != nullptr && past_cone(to_v3(rotate_back(F, p.d[i])), *s.cone[i], &on_cone)) {
            // two springs on one joint are one, at their weighted mean
            p.kt[i] = s.kt[i] + kc;
            q = add_scaled(scaled(s.kt[i] / p.kt[i], q), (kc / p.kt[i]) * s.len[i], d3(on_cone));
        }
        p.u[i] = rotate(F, q);
        const double l = dd_detail::sqrt_d(dot_d(p.d[i], p.d[i]));
        p.e[i] = (l > kRodMinDist) ? scaled(1.0 / l, p.d[i]) : p.t[i];
        p.l[i] = (l > kRodMinDist) ? l : kRodMinDist;
        F = product(turn(p.t[i], p.e[i]), F);
    }
}

// Exact gradient by the segments: the torques are handed up the strand, twist included.
void strand_gradient(const Strand& s, double ks, Pose& p) {
    D3 A = D3{{0.0, 0.0, 0.0}};  // torque the nodes below put on the frame
    for (uint32_t i = s.n - 1u; i >= 1u; --i) {
        const D3 bend = scaled(p.kt[i], sub_d(p.d[i], p.u[i]));
        const double th = dot_d(p.t[i], p.e[i]);
        const D3 cc = scaled(-1.0 / (1.0 + (th > -0.999 ? th : -0.999)), cross_d(p.t[i], p.e[i]));
        const double tw = dot_d(A, p.e[i]);
        const D3 z = add_scaled(cross_d(A, p.e[i]), tw, cc);
        const double arm = (p.l[i] > (0.25 * s.len[i])) ? p.l[i] : (0.25 * s.len[i]);  // a collapsed segment has no lever
        D3 g = add_scaled(add_scaled(bend, 1.0 / arm, z), -(dot_d(z, p.e[i]) / arm), p.e[i]);
        g = add_scaled(g, ks * (p.l[i] - s.len[i]), p.e[i]);
        p.g[i] = g;
        A = add_scaled(add_scaled(scaled(-1.0, cross_d(p.u[i], bend)), tw, p.e[i]), -tw, cross_d(p.e[i], cc));
    }
}

// Inertia and contacts of node i: the diagonal block and the right-hand side.
void add_node(const Strand& s, const Pose& p, uint32_t i, double ih2, double ks, const Holds* holds, int round, Band& K) {
    const int I = 3 * static_cast<int>(i - 1u);
    const double w = s.mu[i] * ih2;
    for (int a = 0; a < 3; ++a) {
        band_add(K, I + a, I + a, w);
        const double below = (i + 1u < s.n) ? p.g[i + 1u].v[a] : 0.0;
        K.r[I + a] = -(((w * (s.x[i].v[a] - s.y[i].v[a])) + p.g[i].v[a]) - below);
    }
    if (holds == nullptr) return;
    for (uint32_t k = 0u; k < holds->count[i]; ++k) {
        const D3 n = d3(holds->plane[i][k].n);
        const double pen = dot_d(n, s.x[i]) - static_cast<double>(holds->plane[i][k].off);
        if (round > 0 && pen > 0.0) continue;  // one-sided from the second round on: it would be held back
        for (int a = 0; a < 3; ++a) {
            K.r[I + a] -= (ks * pen) * n.v[a];
            for (int e = 0; e < 3; ++e) band_add(K, I + a, I + e, (ks * n.v[a]) * n.v[e]);
        }
    }
}

// Segment i: length with its tension, and bending against the segment above.
void add_segment(const Strand& s, const Pose& p, uint32_t i, double ks, double tension, Band& K) {
    const int I = 3 * static_cast<int>(i - 1u);
    const double tg = tension / p.l[i];
    for (int a = 0; a < 3; ++a) {
        for (int e = 0; e < 3; ++e) {
            const double v = (((ks - tg) * p.e[i].v[a]) * p.e[i].v[e]) + (a == e ? tg : 0.0);
            band_add(K, I + a, I + e, v);
            if (i > 1u) {
                band_add(K, I - 3 + a, I - 3 + e, v);
                band_add(K, I + a, I - 3 + e, -v);
            }
        }
    }
    if (i == 1u) {
        for (int a = 0; a < 3; ++a) band_add(K, a, a, p.kt[i]);
        return;
    }
    // residual d_i - R d_{i-1}, R turning the parent segment to the target's direction (scaled to its length)
    const double ul = dd_detail::sqrt_d(dot_d(p.u[i], p.u[i]));
    const R3 R = turn(p.e[i - 1u], (ul > 1.0e-9) ? scaled(1.0 / ul, p.u[i]) : p.e[i - 1u]);
    const double arm = (p.l[i - 1u] > (0.25 * s.len[i - 1u])) ? p.l[i - 1u] : (0.25 * s.len[i - 1u]);
    const double sc = ul / arm;
    double J[3][9];  // by x_{i-2}, x_{i-1}, x_i
    for (int a = 0; a < 3; ++a) {
        for (int e = 0; e < 3; ++e) {
            const double one = (a == e) ? 1.0 : 0.0;
            const double v = sc * R.r[a].v[e];
            J[a][e] = v;
            J[a][3 + e] = -(one + v);
            J[a][6 + e] = one;
        }
    }
    const int off = I - 6;
    const int first = (i == 2u) ? 3 : 0;  // x_0 is the root, not an unknown
    for (int g = first; g < 9; ++g) {
        for (int f = first; f <= g; ++f) {
            band_add(K, off + g, off + f, p.kt[i] * (((J[0][g] * J[0][f]) + (J[1][g] * J[1][f])) + (J[2][g] * J[2][f])));
        }
    }
}

// Advances s.x, the first guess, by Newton rounds. kc: stiffness of a joint past its cone. False when the rounds ran out with the
// strand still on its way.
bool solve_strand(const Model& m, const StateView& S, uint32_t c, float h, const V3* acc, const Holds* holds, double kc, Strand& s) {
    const R3 root = rows_of(S.root_sub1[m.chains[c].root_transform_slot]);
    const double ih2 = 1.0 / (static_cast<double>(h) * h);
    const double ks = kRodStiff * ih2;
    Pose p;
    Band K;
    double T[MIYURA_MAX_NODES_PER_CHAIN];
    D3 before[MIYURA_MAX_NODES_PER_CHAIN];  // the last round's step
    double share = 1.0;
    double most = 0.0;  // the furthest a node went in the round, squared
    K.n = 3 * static_cast<int>(s.n - 1u);
    for (int round = 0; round < kRodRounds; ++round) {
        pose_strand(s, root, kc, p);
        if (round == 0) {  // tension of the hanging strand as a first guess
            D3 w = D3{{0.0, 0.0, 0.0}};
            for (uint32_t i = s.n - 1u; i >= 1u; --i) {
                w = add_scaled(w, s.mu[i], d3(acc[i]));
                const double q = dot_d(w, p.e[i]);
                T[i] = (q > 0.0) ? q : 0.0;
            }
        }
        strand_gradient(s, ks, p);
        band_clear(K);
        for (uint32_t i = 1u; i < s.n; ++i) {
            add_node(s, p, i, ih2, ks, holds, round, K);
            add_segment(s, p, i, ks, T[i], K);
        }
        band_solve(K);
        for (uint32_t i = 1u; i < s.n; ++i) {  // tension after this step, linearised
            const int I = 3 * static_cast<int>(i - 1u);
            D3 nd = add_scaled(p.d[i], 1.0, D3{{K.r[I], K.r[I + 1], K.r[I + 2]}});
            if (i > 1u) nd = add_scaled(nd, -1.0, D3{{K.r[I - 3], K.r[I - 2], K.r[I - 1]}});
            const double q = ks * (dot_d(p.e[i], nd) - s.len[i]);
            T[i] = (q > 0.0) ? q : 0.0;
        }
        // The matrix leaves out what a turned segment does to all the frames below it, so after a hard turn full steps of a
        // long curved strand overshoot, each further than the last. Aitken's rule: the share of the step to take, from how
        // the last two compare; 1 while they shrink as a Newton solve does.
        double along = 0.0, across = 0.0;
        most = 0.0;
        for (uint32_t i = 1u; i < s.n; ++i) {
            const int I = 3 * static_cast<int>(i - 1u);
            const D3 step = D3{{K.r[I], K.r[I + 1], K.r[I + 2]}};
            const double q = dot_d(step, step);
            if (q > most) most = q;
            if (round > 0) {
                const D3 change = sub_d(step, before[i]);
                along += dot_d(before[i], change);
                across += dot_d(change, change);
            }
            before[i] = step;
        }
        if (across > 0.0) share = -(share * (along / across));
        share = (share > 0.1) ? ((share < 1.0) ? share : 1.0) : 0.1;
        for (uint32_t i = 1u; i < s.n; ++i) s.x[i] = add_scaled(s.x[i], share, before[i]);
        if (round > 0 && !(most > (kRodDone * kRodDone))) return true;  // held nodes are one-sided from the second round on
    }
    return !(most > (kRodStray * kRodStray));
}

}  // namespace

// Stage B of a chain with MIYURA_CHAIN_FLAG_MOVING_BODY, in place of the cascade, the advance and the length limits. vd is the
// damped velocity and acc the acceleration of the forces; contacts.carry is what stage A did to the node.
void integrate_chain_strand(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, const V3* vd,
                            const V3* acc, float stiffness_wet, float damping_wet, ChainContacts& contacts) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    MiyuraFrameStats& cs = S.chain_stats[c];
    RodKeep& keep = contacts.rod;
    keep.stiffness_wet = stiffness_wet;
    keep.damping_wet = damping_wet;
    keep.before[0] = transform_point(S.root_sub0[ch.root_transform_slot], m.node(c, 0u).rest_local_pos);
    keep.start[0] = S.p[b];
    keep.y[0] = S.p[b];
    keep.acc[0] = v3_zero();
    keep.solved[0] = S.p[b];
    for (uint32_t i = 1u; i < N; ++i) {
        keep.before[i] = sub(S.p[b + i], contacts.carry[i]);
        keep.start[i] = S.p[b + i];
        keep.acc[i] = acc[i];
        keep.y[i] = add(S.p[b + i], mul(h, add(vd[i], mul(h, acc[i]))));
    }

    if (!(h > k::TAU_MIN)) {  // no time passes: nothing to solve
        for (uint32_t i = 1u; i < N; ++i) {
            S.p_prev[b + i] = S.p[b + i];
            S.v[b + i] = (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) ? v3_zero() : clip_len(vd[i], v_cap);
            keep.solved[i] = S.p[b + i];
        }
        return;
    }

    Strand s;
    build_strand(m, S, c, h, keep, keep.y, s);
    solve_strand(m, S, c, h, keep.acc, nullptr, 0.0, s);

    const float inv_h = 1.0f / h;
    for (uint32_t i = 1u; i < N; ++i) {
        S.p_prev[b + i] = S.p[b + i];
        if (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) {  // stage E writes it for good; the next node hangs on it meanwhile
            S.p[b + i] = to_v3(s.x[i]);
            S.v[b + i] = v3_zero();
            continue;
        }
        const V3 v_raw = mul(inv_h, sub(to_v3(s.x[i]), S.p[b + i]));
        if (len2(v_raw) > (v_cap * v_cap)) {
            cs.hit_counts[MIYURA_HIT_SPEED_CAP] += 1u;
            cs.saturation_mask |= MIYURA_SAT_SPEED_CAP;
        }
        S.v[b + i] = clip_len(v_raw, v_cap);
        S.p[b + i] = add(S.p[b + i], mul(h, S.v[b + i]));
    }
    for (uint32_t i = 1u; i < N; ++i) {
        if (!(m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED)) {
            S.p[b + i] = limit(S.p[b + i], S.p[b + i - 1u], m.node(c, i).bone_length);
        }
        keep.solved[i] = S.p[b + i];
    }
}

namespace {

// Holds node i on the planes one collision look found for it, each next to those of other surfaces found before; true when one
// is of a surface that did not hold the node yet. `look` is contacts itself the first time, with what extensions appended since.
bool hold_node(const Model& m, const StateView& S, uint32_t c, float h, const ChainContacts& contacts,
               const ChainContacts& look, uint32_t i, Holds& holds) {
    if ((m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) != 0u) return false;
    const RodKeep& r = look.rod;
    bool first = false;
    auto hold = [&](RodPlane p) {
        if (!(len2(p.n) > 0.0f)) return;
        // a node that starts inside comes out slowly; what the surface itself moves, beyond what stage A gave the node, is not
        // capped
        const D3 nd = d3(p.n);
        const double push = dot_d(nd, d3(sub(mul(h, p.vel), contacts.carry[i])));
        const double out = ((p.from == kRodFromSheet) ? kRodOutSheet : kRodOutBody) * h;
        const double lim = (dot_d(nd, d3(contacts.rod.start[i])) + (push > 0.0 ? push : 0.0)) + out;
        if (p.off > lim) p.off = static_cast<float>(lim);
        first = rod_merge_plane(holds.plane[i], holds.count[i], p) || first;
    };
    for (uint32_t k = 0u; k < r.planes[i]; ++k) hold(r.plane[i][k]);
    if (r.planes[i] == 0u || len2(sub(look.norm[i], r.seen_norm[i])) > 0.0f) {
        // a hit an extension appended has no position of its own: the plane goes through the node
        hold(RodPlane{look.norm[i], dot(look.norm[i], S.p[m.chains[c].first_node + i]), look.vel[i], kRodFromExt});
    }
    return first;
}

}  // namespace

// Before stage E: when a node of the strand was hit, the strand is solved again from the same start, the hit nodes held on
// their contact planes. What moved a node without a contact since the first solve (an extension, a push that records no
// contact) goes with it, as a shift of where it would fly. Holding some nodes can swing others into a surface, so the
// collision looks again and what it finds is held. S.v keeps the first solve's velocity: stage E
// compares with it.
void resolve_chain_strand_contacts(const Model& m, const StateView& S, uint32_t c, float h, const StepRuntimeOpts& opts,
                                   ChainContacts& contacts) {
    const ChainParam& ch = m.chains[c];
    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    if (!(h > k::TAU_MIN)) return;
    bool any = false;
    for (uint32_t i = 1u; i < N; ++i) any = any || contacts.hit[i] != 0u;
    if (!any) return;

    const RodKeep& keep = contacts.rod;
    V3 y[MIYURA_MAX_NODES_PER_CHAIN];
    Holds holds;
    V3 seen[MIYURA_MAX_NODES_PER_CHAIN];  // where the collision last looked at the node, or put it
    for (uint32_t i = 1u; i < N; ++i) {
        seen[i] = S.p[b + i];
        holds.count[i] = 0u;
        // what an extension moved goes with the node; without a contact plane, so does every push of the collision
        const V3 shift = (keep.planes[i] != 0u) ? add(sub(keep.came[i], keep.solved[i]), sub(S.p[b + i], keep.seen_at[i]))
                                               : sub(S.p[b + i], keep.solved[i]);
        y[i] = add(keep.y[i], shift);
        if (contacts.hit[i] != 0u) hold_node(m, S, c, h, contacts, contacts, i, holds);
    }

    Strand s;
    build_strand(m, S, c, h, keep, y, s);
    V3 guess[MIYURA_MAX_NODES_PER_CHAIN];
    for (uint32_t i = 1u; i < N; ++i) guess[i] = keep.solved[i];
    for (int pass = 0; pass < kRodContactPasses; ++pass) {
        for (uint32_t i = 1u; i < N; ++i) s.x[i] = d3(guess[i]);
        // The matrix does not know how the cones turn with the segments above them, so on a long strand that bends hard over
        // several held nodes the rounds can run away, a node going 0.4 m in the last one: the strand was flung off at 20 m/s.
        // Such a substep goes without the cones, and stage E turns the joints back as far as the contacts let it.
        if (!solve_strand(m, S, c, h, keep.acc, &holds, kRodCone / (static_cast<double>(h) * h), s)) {
            for (uint32_t i = 1u; i < N; ++i) s.x[i] = d3(guess[i]);
            solve_strand(m, S, c, h, keep.acc, &holds, 0.0, s);
        }
        uint64_t moved = 0ULL;
        for (uint32_t i = 1u; i < N; ++i) {
            S.p[b + i] = guess[i] = to_v3(s.x[i]);
            S.p_prev[b + i] = keep.start[i];
            if (len2(sub(S.p[b + i], seen[i])) > (kRodLookAgain * kRodLookAgain)) moved |= 1ULL << i;
        }
        if (moved == 0ULL) break;
        ChainContacts found;
        for (uint32_t i = 0u; i < N; ++i) found.carry[i] = contacts.carry[i];
        collide_chain(m, S, c, opts, found, moved);
        bool more = false;
        for (uint32_t i = 1u; i < N; ++i) {
            if ((moved >> i) & 1ULL) seen[i] = S.p[b + i];
            if (found.hit[i] == 0u) continue;
            more = hold_node(m, S, c, h, contacts, found, i, holds) || more;
            contacts.hit[i] = 1u;
            contacts.fric[i] = max_f(contacts.fric[i], found.fric[i]);
            contacts.norm[i] = found.norm[i];
            contacts.vel[i] = found.vel[i];
        }
        // the strand stays where it was solved: a push on single nodes would tear at the segments beside them
        for (uint32_t i = 1u; i < N; ++i) {
            S.p[b + i] = guess[i];
            S.p_prev[b + i] = keep.start[i];
        }
        if (!more) break;
    }
    // for stage E: what every node is held at
    for (uint32_t i = 1u; i < N; ++i) {
        contacts.rod.planes[i] = holds.count[i];
        for (uint32_t k = 0u; k < holds.count[i]; ++k) contacts.rod.plane[i][k] = holds.plane[i][k];
    }
}

}  // namespace miyura
