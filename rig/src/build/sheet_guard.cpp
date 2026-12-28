// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "build/build_internal.h"

namespace miyura_rig {

namespace {

constexpr double kRestClearance = 0.01;  // metres of rest clearance a chain node must keep from a sheet to be guarded
constexpr double kBoxPad = 0.05;         // broad-phase pad around the sheet box (matches the Core guard)

// Closest point on triangle abc to p (Voronoi-region walk).
V3 closest_on_triangle(const V3& p, const V3& a, const V3& b, const V3& c) {
    const V3 ab = b - a, ac = c - a, ap = p - a;
    const double d1 = dot3(ab, ap), d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const V3 bp = p - b;
    const double d3 = dot3(ab, bp), d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) return a + (d1 / (d1 - d3)) * ab;
    const V3 cp = p - c;
    const double d5 = dot3(ab, cp), d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) return a + (d2 / (d2 - d6)) * ac;
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) return b + ((d4 - d3) / ((d4 - d3) + (d5 - d6))) * (c - b);
    const double den = 1.0 / (va + vb + vc);
    return a + (vb * den) * ab + (vc * den) * ac;
}

struct SheetTri {
    V3 a, b, c, n;      // n: unit normal, of a ring radially outward
    bool rim[3] = {};   // edges ab, bc, ca on the rim of the sheet
};

std::vector<SheetTri> sheet_triangles(const BuiltBody& s, const V3& up, bool closed) {
    std::vector<SheetTri> tris;
    const uint32_t R = s.rows, C = s.cols;
    V3 ctr = v3(0.0, 0.0, 0.0);
    for (const V3& p : s.rest) ctr = ctr + p;
    ctr = (1.0 / static_cast<double>(s.rest.size())) * ctr;
    double radial = 0.0;
    for (uint32_t r = 0; r + 1 < R; ++r)
        for (uint32_t c = 0; c + (closed ? 0u : 1u) < C; ++c) {
            const uint32_t c1 = (c + 1) % C;
            const V3 p00 = s.rest[r * C + c], p10 = s.rest[r * C + c1];
            const V3 p01 = s.rest[(r + 1) * C + c], p11 = s.rest[(r + 1) * C + c1];
            // same winding as the Core sheet mesh: t_weft = p10 - p00, y_warp = p01 - p00, n = t_weft x y_warp
            const V3 q[2][3] = {{p00, p10, p01}, {p10, p11, p01}};
            for (int half = 0; half < 2; ++half) {
                const V3* t = q[half];
                const V3 n = cross3(t[1] - t[0], t[2] - t[0]);
                const double nl = len3(n);
                if (!(nl > 1e-12)) continue;
                SheetTri rt{t[0], t[1], t[2], (1.0 / nl) * n};
                if (half == 0) {  // p00 p10 p01: the row above, the diagonal, the column on the left
                    rt.rim[0] = r == 0;
                    rt.rim[2] = !closed && c == 0;
                } else {  // p10 p11 p01: the column on the right, the row below, the diagonal
                    rt.rim[0] = !closed && c + 2 == C;
                    rt.rim[1] = r + 2 == R;
                }
                const V3 mid = (1.0 / 3.0) * (t[0] + t[1] + t[2]);
                V3 rad = mid - ctr;
                rad = rad - dot3(rad, up) * up;
                radial += dot3(rt.n, rad);
                tris.push_back(rt);
            }
        }
    if (closed && radial < 0.0)
        for (SheetTri& t : tris) t.n = (-1.0) * t.n;
    return tris;
}

// Whether q, the point of t closest to a node, lies on the rim (as the Core guard tells it).
bool on_rim(const SheetTri& t, const V3& q) {
    const V3 v[3] = {t.a, t.b, t.c};
    for (int e = 0; e < 3; ++e) {
        if (!t.rim[e]) continue;
        const V3 d = v[(e + 1) % 3] - v[e];
        if (len3(cross3(q - v[e], d)) <= 1.0e-4 * dot3(d, d)) return true;
    }
    return false;
}

// True when every chain node (index >= 1) keeps at least thickness + radius + kRestClearance from the sheet at rest: outside a
// ring, on either side of an open sheet. A node beside the rim is not in front of the sheet and does not count.
// lying != nullptr: any distance does, as long as the node is not behind the sheet, and (*lying)[i] takes the distance of
// each node that counts if it is smaller.
bool clear_at_rest(const BuiltBody& ch, const std::vector<SheetTri>& tris, const V3& lo, const V3& hi, double thickness,
                   bool closed, bool rim_counts, std::vector<double>* lying) {
    for (uint32_t i = 1; i < ch.rows; ++i) {
        const V3 p = ch.rest[i];
        const double margin = thickness + ch.node_radius[i];
        const double pad = margin + kBoxPad;
        if (p.x < lo.x - pad || p.x > hi.x + pad || p.y < lo.y - pad || p.y > hi.y + pad || p.z < lo.z - pad || p.z > hi.z + pad)
            continue;
        double best = 1e300, d_signed = 0.0, beside = 0.0;
        const SheetTri* at = nullptr;
        V3 at_q;
        for (const SheetTri& t : tris) {
            const V3 q = closest_on_triangle(p, t.a, t.b, t.c);
            const V3 dq = p - q;
            const double d2 = dot3(dq, dq);
            if (d2 < best) {
                best = d2;
                d_signed = dot3(dq, t.n);
                beside = len3(dq - d_signed * t.n);
                at = &t;
                at_q = q;
            }
        }
        if (!rim_counts && at != nullptr && beside > margin && on_rim(*at, at_q)) continue;
        const double d = closed ? d_signed : std::fabs(d_signed);
        if (d < (lying != nullptr ? 0.0 : margin + kRestClearance)) return false;
        if (lying != nullptr) (*lying)[i] = min_d((*lying)[i], d);
    }
    return true;
}

}  // namespace

uint32_t assign_sheet_guards(const PresetSet& ps, const std::vector<ChainTopo>& chains, BuiltModel& m, bool closed_only) {
    const V3 up = (-1.0) * m.gravity_dir;
    uint32_t pairs = 0;
    for (uint32_t s = 0; s < m.sheet_count && s < 32u; ++s) {
        const BuiltBody& sb = m.bodies[m.chain_count + s];
        const bool closed = sb.solver_kind == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING;
        if ((closed_only && !closed) || sb.rows < 2) continue;
        const std::vector<SheetTri> tris = sheet_triangles(sb, up, closed);
        if (tris.empty()) continue;
        V3 lo = sb.rest[0], hi = sb.rest[0];
        for (const V3& p : sb.rest) {
            lo = v3(min_d(lo.x, p.x), min_d(lo.y, p.y), min_d(lo.z, p.z));
            hi = v3(max_d(hi.x, p.x), max_d(hi.y, p.y), max_d(hi.z, p.z));
        }
        const double thickness = static_cast<double>(ps.presets[static_cast<size_t>(sb.preset_index)].thickness_m);
        for (uint32_t bi = 0; bi < m.chain_count; ++bi) {
            const BuiltBody& cb = m.bodies[bi];
            const Preset& p = ps.presets[static_cast<size_t>(cb.preset_index)];
            const ChainTopo& c = chains[cb.src_chains[0]];
            // Hair, ribbons and accessories, not chest pendants.
            if (p.name == "breast") continue;
            if (p.solver_kind != MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY && p.solver_kind != MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON &&
                p.solver_kind != MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT)
                continue;
            // Rest-contact exemption: a chain resting on (or inside) the sheet would be pushed at the first frame. Not for the
            // cloth strips that found no sheet of their own (a sash, a flap, a bow on a cord): they are drawn along the skirt
            // they lie on, and gravity turns them down, straight into it. They keep the distance they are drawn at, but no
            // less than the thickness of the sheet.
            const bool strip = c.skip_reason == MIYURA_RIG_SKIP_SHEET_MISMATCH;
            if (strip && closed_only) continue;  // a v2 asset
            std::vector<double> gap(cb.rows, 1.0e9);
            if (!clear_at_rest(cb, tris, lo, hi, thickness, closed, closed_only, strip ? &gap : nullptr)) continue;
            for (uint32_t i = 1; strip && i < cb.rows; ++i) {
                MiyuraChainNodeDesc& nd = m.core_nodes[bi][i];
                const bool set = (nd.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) != 0u;  // by a sheet before this one
                const float r = static_cast<float>(max_d(gap[i] - thickness, 0.0));
                if (!(r < (set ? nd.guard_radius : nd.radius))) continue;
                nd.flags |= MIYURA_NODE_FLAG_GUARD_RADIUS;
                nd.guard_radius = r;
            }
            m.core_chains[bi].flags |= MIYURA_CHAIN_FLAG_SHEET_GUARD;
            m.core_chains[bi].sheet_guard_mask |= (1u << s);
            ++pairs;
        }
    }
    return pairs;
}

}  // namespace miyura_rig
