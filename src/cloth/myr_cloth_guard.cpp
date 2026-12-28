// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

#include "common/myr_geom_util.h"
#include "state/myr_ext.h"

namespace miyura {

namespace {

// Barycentric weights of point q on triangle tri (sp: the sheet's particles).
void triangle_weights(const V3* sp, const SheetTriangleParam& tri, V3 q, float w[3]) {
    const V3 a = sp[tri.a], b = sp[tri.b], c = sp[tri.c];
    const V3 n = cross(sub(b, a), sub(c, a));
    const float nn = len2(n);
    w[0] = 1.0f;
    w[1] = w[2] = 0.0f;
    if (nn > 0.0f) {
        w[1] = dot(cross(sub(a, c), sub(q, c)), n) / nn;
        w[2] = dot(cross(sub(b, a), sub(q, a)), n) / nn;
        w[0] = (1.0f - w[1]) - w[2];
    }
}

// Whether the sheet's closest point q (on triangle tri) lies on its rim: the top or bottom row, or a side of an open sheet.
bool on_rim(const Model& m, const SheetParam& sh, const SheetTriangleParam& tri, const float w[3]) {
    const uint32_t v[3] = {tri.a, tri.b, tri.c};
    const bool open = sh.topology_kind != MIYURA_SHEET_TOPO_CLOSED_RING;
    bool top = true, hem = true, first = open, last = open;
    for (int j = 0; j < 3; ++j) {
        if (w[j] < 1.0e-4f) continue;
        const SheetParticleParam& pp = m.sheet_particles[sh.first_particle + v[j]];
        top = top && pp.grid_row == 0u;
        hem = hem && pp.grid_row + 1u == sh.virt_rows;
        first = first && pp.grid_col == 0u;
        last = last && pp.grid_col + 1u == sh.virt_cols;
    }
    return top || hem || first || last;
}

// Velocity of the sheet's surface at the point of triangle tri with weights w over the substep: the resolved particle
// velocities plus the shift stage A gave the particles; an anchored particle moves with its attach frame. Under
// MIYURA_SHEET_FLAG_MOVING_BODY the substep has that motion already (sheet_body_shift), as the sheet saw it: none for a
// held sheet, whose jump the guarded chain, on the instance's own slots, would otherwise read as a velocity.
V3 sheet_surface_velocity(const Model& m, const StateView& S, const SheetParam& sh, const SheetTriangleParam& tri,
                          const float w[3], float inv_h) {
    const uint32_t v[3] = {tri.a, tri.b, tri.c};
    V3 out = v3_zero();
    for (int j = 0; j < 3; ++j) {
        const uint32_t k = sh.first_particle + v[j];
        const SheetParticleParam& pp = m.sheet_particles[k];
        V3 moved = add(sub(S.sheet_p[k], S.sheet_p_prev[k]), S.sheet_carry[k]);
        if (pp.inv_mass == 0.0f) {
            moved = (sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u
                        ? S.sheet_body_shift[k]
                        : sub(S.sheet_p[k], sheet_attach_point(m, sh, pp, S.root_sub0));
        }
        out = add(out, mul(w[j] * inv_h, moved));
    }
    return out;
}

// ---- Culling of the closest-triangle search ----

constexpr uint32_t kTriRun = 16u;  // triangles per box: eight quads along a row

// A box may be skipped only if no triangle in it can give a computed distance within sqrt(bound_d2). Where the point's
// projection is off the triangle, closest_point_on_triangle returns a vertex or an edge point with a parameter in
// [0, 1], whatever the rounding. Its face branch has no such clamp: there the barycentrics are trustworthy only while the
// rounding of va, vb, vc (about eps * L^2 * D^2, L the edge and D the distance to the point) is small against |n|^2.
// Requiring D^2 * kTriTrust <= |n|^2 / L^2 (kTriTrust is over 300 eps) keeps that ratio well under one, so the returned
// point is within one edge of the triangle, which the margin below adds. Slivers and collapsed triangles fail the test
// and are always searched.
constexpr float kTriTrust = 2.0e-5f;

inline float box_gap2(const SheetTriBlock& box, V3 x) {
    const float dx = max_f(max_f(box.lo.x - x.x, x.x - box.hi.x), 0.0f);
    const float dy = max_f(max_f(box.lo.y - x.y, x.y - box.hi.y), 0.0f);
    const float dz = max_f(max_f(box.lo.z - x.z, x.z - box.hi.z), 0.0f);
    return len2(V3{dx, dy, dz});
}

// True only if every triangle of the box is computed farther than sqrt(bound_d2) from x.
bool box_beyond(const SheetTriBlock& box, V3 x, float bound_d2) {
    const V3 corner{max_f(x.x - box.lo.x, box.hi.x - x.x), max_f(x.y - box.lo.y, box.hi.y - x.y), max_f(x.z - box.lo.z, box.hi.z - x.z)};
    if (!(len2(corner) * kTriTrust <= box.cond)) return false;
    const float scale = abs_f32(x.x) + abs_f32(x.y) + abs_f32(x.z) + abs_f32(box.hi.x) + abs_f32(box.hi.y) +
                        abs_f32(box.hi.z) + abs_f32(box.lo.x) + abs_f32(box.lo.y) + abs_f32(box.lo.z);
    const float reach = sqrt_f32(bound_d2) + box.edge + 1.0e-4f + 1.0e-5f * scale;
    return box_gap2(box, x) > reach * reach;
}

}  // namespace

void update_sheet_guard_blocks(const Model& m, const StateView& S, uint32_t s) {
    const SheetParam& sh = m.sheets[s];
    const V3* sp = S.sheet_p + sh.first_particle;
    SheetTriBlock* blocks = S.sheet_tri_blocks + sh.first_particle;
    V3 smin = sp[0], smax = sp[0];
    for (uint32_t first = 0; first < sh.triangle_count; first += kTriRun) {
        const uint32_t end = (first + kTriRun < sh.triangle_count) ? first + kTriRun : sh.triangle_count;
        SheetTriBlock box;
        box.lo = box.hi = sp[m.sheet_triangles[sh.first_triangle + first].a];
        box.cond = 1.0e30f;
        float edge2 = 0.0f;
        for (uint32_t t = first; t < end; ++t) {
            const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + t];
            const V3 ta = sp[tri.a], tb = sp[tri.b], tc = sp[tri.c];
            for (const V3 v : {ta, tb, tc}) {
                box.lo = V3{min_f(box.lo.x, v.x), min_f(box.lo.y, v.y), min_f(box.lo.z, v.z)};
                box.hi = V3{max_f(box.hi.x, v.x), max_f(box.hi.y, v.y), max_f(box.hi.z, v.z)};
            }
            const float e2 = max_f(len2(sub(tb, ta)), max_f(len2(sub(tc, ta)), len2(sub(tc, tb))));
            const float c = (e2 > 0.0f) ? len2(cross(sub(tb, ta), sub(tc, ta))) / e2 : 0.0f;
            box.cond = min_f(box.cond, c);
            edge2 = max_f(edge2, e2);
        }
        box.edge = sqrt_f32(edge2);
        blocks[first / kTriRun] = box;
        smin = V3{min_f(smin.x, box.lo.x), min_f(smin.y, box.lo.y), min_f(smin.z, box.lo.z)};
        smax = V3{max_f(smax.x, box.hi.x), max_f(smax.y, box.hi.y), max_f(smax.z, box.hi.z)};
    }
    S.sheet_box_lo[s] = smin;  // every particle is a triangle vertex
    S.sheet_box_hi[s] = smax;
}

// One-sided guard of chain nodes against the triangles of masked sheets.
//  - Closed rings keep nodes on the outward (+n) side. Open sheets keep each node on the side its previous substep
//    position was on (sign of (p_prev - q) . n against the same closest triangle), so no per-node state is stored. With
//    MIYURA_CHAIN_FLAG_MOVING_BODY q is taken back by what the sheet moved over the substep.
//  - The push moves p and p_prev by the same offset: projection alone adds no velocity. The contact is recorded
//    (normal, sheet surface friction) so constrain_chain removes the velocity into the sheet and keeps the tangential
//    slide, exactly as for collider contacts (relative to the moving sheet with MIYURA_CHAIN_FLAG_RELATIVE_CONTACT). A node already in collider contact keeps the collider record.
void apply_sheet_guard_to_chain(const Model& m, const StateView& S, uint32_t chain_idx, const StepRuntimeOpts& opts,
                                ChainContacts& contacts, uint64_t nodes) {
    if (m.sheet_count == 0u) return;
    const ChainParam& ch = m.chains[chain_idx];
    if ((ch.flags & MIYURA_CHAIN_FLAG_SHEET_GUARD) == 0u || ch.sheet_guard_mask == 0u) return;

    const uint32_t b = ch.first_node;
    const uint32_t N = ch.node_count;
    MiyuraFrameStats& cs = S.chain_stats[chain_idx];
    const bool moving = (ch.flags & MIYURA_CHAIN_FLAG_MOVING_BODY) != 0u;
    const float h = (opts.surface.inv_h > 0.0f) ? 1.0f / opts.surface.inv_h : 0.0f;

    for (uint32_t s = 0; s < m.sheet_count && s < 32u; ++s) {
        if ((ch.sheet_guard_mask & (1u << s)) == 0u) continue;
        const SheetParam& sh = m.sheets[s];
        const V3* sp = S.sheet_p + sh.first_particle;
        const bool is_closed = (sh.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING);

        // Boxes of the sheet and of its triangle runs, rebuilt when the sheet's substep ended
        const V3 smin = S.sheet_box_lo[s], smax = S.sheet_box_hi[s];
        const SheetTriBlock* blocks = S.sheet_tri_blocks + sh.first_particle;
        const uint32_t block_count = (sh.triangle_count + kTriRun - 1u) / kTriRun;

        for (uint32_t i = 1u; i < N; ++i) {
            const NodeParam& nd = m.node(chain_idx, i);
            if (nd.flags & MIYURA_NODE_FLAG_PINNED) continue;
            if (((ch.node_exclude_global_mask | ~nodes) & (1ULL << i)) != 0ULL) continue;

            const V3 pn = S.p[b + i];
            const float margin = sh.thickness + nd.guard_radius;
            const float pad = margin + 0.05f;
            if (pn.x < (smin.x - pad) || pn.x > (smax.x + pad) ||
                pn.y < (smin.y - pad) || pn.y > (smax.y + pad) ||
                pn.z < (smin.z - pad) || pn.z > (smax.z + pad)) {
                continue;
            }

            // Find closest triangle on sheet s
            float best_d2 = 1.0e30f;
            V3 best_q = v3_zero();
            V3 best_n = V3{0.0f, 1.0f, 0.0f};
            uint32_t best_t = 0u;
            bool found = false;

            auto consider = [&](uint32_t t) {
                const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + t];
                const V3 ta = sp[tri.a], tb = sp[tri.b], tc = sp[tri.c];
                const V3 q = closest_point_on_triangle(pn, ta, tb, tc);
                const float d2 = len2(sub(pn, q));
                if (d2 < best_d2) {
                    const V3 raw_n = mul(sh.normal_sign, cross(sub(tb, ta), sub(tc, ta)));
                    const float nl = sqrt_f32(len2(raw_n));
                    if (nl > k::TAU_MIN) {
                        best_d2 = d2;
                        best_q = q;
                        best_n = mul(1.0f / nl, raw_n);
                        best_t = t;
                        found = true;
                    }
                }
            };
            auto search = [&](uint32_t run) {
                const uint32_t end = (run + 1u) * kTriRun;
                for (uint32_t t = run * kTriRun; t < end && t < sh.triangle_count; ++t) consider(t);
            };

            // A first bound from the nearest box. It is only a bound: the search is then started over, so that the first
            // of equally near triangles still wins.
            uint32_t nearest = 0u;
            float nearest_gap = 1.0e30f;
            for (uint32_t j = 0; j < block_count; ++j) {
                const float gap = box_gap2(blocks[j], pn);
                if (gap < nearest_gap) {
                    nearest_gap = gap;
                    nearest = j;
                }
            }
            search(nearest);
            const float first_d2 = best_d2;
            best_d2 = 1.0e30f;
            found = false;

            // Skipped boxes hold only triangles strictly farther than a distance some valid triangle reaches
            for (uint32_t j = 0; j < block_count; ++j) {
                if (!box_beyond(blocks[j], pn, min_f(best_d2, first_d2))) search(j);
            }
            if (!found) continue;

            // side: +1 keeps the node on +n, -1 on -n
            float side = 1.0f;
            V3 was = sub(S.p_prev[b + i], best_q);
            if (!is_closed && moving) {
                // both where they were when the substep began: a sheet that sweeps past a node in one substep has not
                // changed sides with it
                const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + best_t];
                float w[3];
                triangle_weights(sp, tri, best_q, w);
                const V3 swept = mul(h, sheet_surface_velocity(m, S, sh, tri, w, opts.surface.inv_h));
                was = add(sub(was, contacts.carry[i]), swept);
            }
            if (!is_closed && dot(was, best_n) < 0.0f) side = -1.0f;
            const V3 n_side = mul(side, best_n);
            const float d_signed = dot(sub(pn, best_q), n_side);
            const bool inside_slab = is_closed ? (d_signed < margin)
                                               : (d_signed < margin && d_signed > -(margin + 0.05f));
            if (inside_slab) {
                const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + best_t];
                float w[3];
                triangle_weights(sp, tri, best_q, w);
                if (ch.flags & MIYURA_CHAIN_FLAG_GUARD_FACING) {
                    const V3 beside = sub(sub(pn, best_q), mul(d_signed, n_side));
                    if (len2(beside) > margin * margin && on_rim(m, sh, tri, w)) continue;
                }
                const float pen = margin - d_signed;
                const V3 target = add(best_q, mul(margin, n_side));
                const V3 shift = sub(target, pn);
                S.p[b + i] = target;
                S.p_prev[b + i] = add(S.p_prev[b + i], shift);
                if (moving) {  // the strand solve holds this plane, whatever collider the node touched before
                    const RodPlane pl{n_side, dot(n_side, target), sheet_surface_velocity(m, S, sh, tri, w, opts.surface.inv_h),
                                      kRodFromSheet};
                    rod_merge_plane(contacts.rod.plane[i], contacts.rod.planes[i], pl);
                }
                if (contacts.hit[i] == 0u) {
                    contacts.hit[i] = 1u;
                    contacts.norm[i] = n_side;
                    contacts.fric[i] = sh.surface_friction;
                    if (ch.flags & MIYURA_CHAIN_FLAG_RELATIVE_CONTACT) {
                        contacts.vel[i] = sheet_surface_velocity(m, S, sh, tri, w, opts.surface.inv_h);
                    }
                }
                cs.hit_counts[MIYURA_HIT_SHEET_GUARD] += 1u;
                cs.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
                // TODO: 4 is MIYURA_RESID_SHEET_WARP by name, the guard's own channel is MIYURA_RESID_SHEET_GUARD (6). The warp
                // error of a sheet goes to 0, the chains' segment length, and the two mix in the statistics of all bodies.
                if (opts.diag_residuals && pen > cs.max_residual[4]) {
                    cs.max_residual[4] = pen;
                    cs.residual_mask |= (1u << 4);
                }
            }
        }
    }
}

}  // namespace miyura
