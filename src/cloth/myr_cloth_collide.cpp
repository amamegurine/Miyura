// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"

namespace miyura {

namespace {

// What the overrides leave of one collider for one particle.
struct ParticleRule {
    bool skip = false;
    float r_scale = 1.0f;
};

// Active collider ai has column overrides: each of the particle's one or two real columns takes its own override, else the
// sheet's. A particle between columns or rows is skipped when either neighbour is: at rest it may be as deep as that one.
ParticleRule column_rule(const Model& m, const SheetParam& sh, const SheetActiveColliders& act, uint32_t ai,
                         const SheetParticleParam& pp) {
    ParticleRule out;
    const uint32_t row0 = static_cast<uint32_t>(pp.grid_row) / sh.row_stride;
    const uint32_t row1 = (static_cast<uint32_t>(pp.grid_row) + sh.row_stride - 1u) / sh.row_stride;
    for (const uint32_t col : {static_cast<uint32_t>(pp.attach_c0), static_cast<uint32_t>(pp.attach_c1)}) {
        bool off = act.off[ai] != 0u;
        float r_scale = act.rscale[ai];
        uint64_t exclude = act.exclude_mask[ai];
        uint32_t min_row = act.min_row[ai];
        for (uint32_t k = 0; k < act.col_count[ai]; ++k) {
            const OverrideParam& ov = m.sheet_overrides[act.col_first[ai] + k];
            if ((ov.flags & MIYURA_COLL_OVR_COLUMN) == 0u || ov.column != col) continue;
            off = (ov.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER) != 0u;
            r_scale = (ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) ? ov.radius_scale : 1.0f;
            exclude = (ov.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) ? ov.node_exclude_mask : 0ULL;
            min_row = (ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) ? ov.min_node_index : 0u;
            break;
        }
        for (const uint32_t r : {row0, row1}) out.skip = out.skip || r < min_row || (r < 64u && ((exclude >> r) & 1ULL) != 0ULL);
        out.skip = out.skip || off;
        out.r_scale = min_f(out.r_scale, r_scale);
    }
    return out;
}

// ---- Culling. Nothing here may change a result: a test says "no" only where the exact code would have done nothing. ----

// Warp edges per block. Block j of a column holds the edges between its particle rows j * kCullRows and
// (j + 1) * kCullRows, so neighbouring blocks share their end particle.
constexpr uint32_t kCullRows = 6u;

struct CullBlocks {
    V3* lo;
    V3* hi;
    uint32_t cols, rows, per_col;

    void grow(uint32_t b, V3 x) const {
        lo[b] = V3{min_f(lo[b].x, x.x), min_f(lo[b].y, x.y), min_f(lo[b].z, x.z)};
        hi[b] = V3{max_f(hi[b].x, x.x), max_f(hi[b].y, x.y), max_f(hi[b].z, x.z)};
    }
    // A particle moved to x: every block that contains it must hold x.
    void grow_particle(const SheetParticleParam& pp, V3 x) const {
        const uint32_t row = pp.grid_row, j = row / kCullRows, at = static_cast<uint32_t>(pp.grid_col) * per_col;
        if (j < per_col) grow(at + j, x);
        if (row % kCullRows == 0u && j > 0u) grow(at + j - 1u, x);
    }
    // Boxes over the substep-start and the current positions of every block's particles.
    void build(const V3* p_start, const V3* p) const {
        for (uint32_t c = 0; c < cols; ++c) {
            for (uint32_t j = 0; j < per_col; ++j) {
                const uint32_t b = c * per_col + j;
                const uint32_t first = j * kCullRows;
                const uint32_t last = (first + kCullRows < rows - 1u) ? first + kCullRows : rows - 1u;
                lo[b] = hi[b] = p_start[first * cols + c];
                for (uint32_t r = first; r <= last; ++r) {
                    grow(b, p_start[r * cols + c]);
                    grow(b, p[r * cols + c]);
                }
            }
        }
    }
};

inline float abs_sum(V3 v) { return abs_f32(v.x) + abs_f32(v.y) + abs_f32(v.z); }

// True only if the edge u-v (a particle: u == v) stays farther than `reach` from the capsule axis a-b for the whole
// substep, so every distance the resolvers sample is positive and they return without touching or counting anything.
// Over the substep no point of a segment is farther from its end position than its faster end travels, so
//   distance(t) >= distance(end) - edge travel - axis travel >= distance(edge midpoint, end axis) - half edge - travels.
// The last term of the bound covers binary32 rounding here and in the resolvers (some ulp of the coordinates) with
// two orders of magnitude to spare. A NaN compares false: not apart.
bool certainly_apart(V3 u0, V3 u1, V3 v0, V3 v1, V3 a0, V3 b0, V3 a1, V3 b1, bool swept, float reach) {
    float travel = 0.0f;
    if (swept) {
        travel = sqrt_f32(max_f(len2(sub(u1, u0)), len2(sub(v1, v0)))) +
                 sqrt_f32(max_f(len2(sub(a1, a0)), len2(sub(b1, b0))));
    }
    const V3 mid = mul(0.5f, add(u1, v1));
    const float half = 0.5f * sqrt_f32(len2(sub(v1, u1)));
    const float t = closest_point_on_segment_param(mid, a1, b1);
    const float d2 = len2(sub(mid, add(a1, mul(t, sub(b1, a1)))));
    const float scale = abs_sum(u0) + abs_sum(v0) + abs_sum(u1) + abs_sum(v1) + abs_sum(a0) + abs_sum(b0) + abs_sum(a1) +
                        abs_sum(b1);
    const float bound = reach + half + travel + 1.0e-4f + 1.0e-5f * scale;
    return d2 > bound * bound;
}

// Largest radius of a sphere / capsule / tapered capsule, as the resolvers compute its ends.
inline float collider_max_radius(const ColliderParam& cp, float r_scale) {
    const float ra = cp.radii.x * r_scale;
    const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
    return max_f(ra, rb);
}

// Net number of times the segment from a to b leaves the tube of a closed ring, through the cloth or through the opening at the
// anchored row (mid: the middle of that row). Coming back in counts -1. The hem is open: leaving there is not counted.
int32_t ways_out(const SheetParam& sh, const V3* p, V3 mid, V3 a, V3 b) {
    const V3 d = sub(b, a);
    const V3 lo{min_f(a.x, b.x), min_f(a.y, b.y), min_f(a.z, b.z)}, hi{max_f(a.x, b.x), max_f(a.y, b.y), max_f(a.z, b.z)};
    int32_t net = 0;
    auto triangle = [&](V3 t0, V3 t1, V3 t2) {
        const V3 e1 = sub(t1, t0), e2 = sub(t2, t0);
        const V3 q = cross(d, e2);
        const float det = dot(e1, q);
        if (!(abs_f32(det) > 1.0e-12f)) return;
        const float inv = 1.0f / det;
        const V3 w = sub(a, t0);
        const float u = inv * dot(w, q);
        if (u < 0.0f || u >= 1.0f) return;
        const V3 r = cross(w, e1);
        const float v = inv * dot(d, r);
        if (v < 0.0f || u + v >= 1.0f) return;
        const float t = inv * dot(e2, r);
        if (t < 0.0f || t >= 1.0f) return;
        net += (det > 0.0f) ? 1 : -1;
    };
    const uint32_t C = sh.virt_cols;
    for (uint32_t c = 0; c < C; ++c) {
        const uint32_t n = (c + 1u) % C;
        triangle(mid, p[c], p[n]);
        for (uint32_t r = 0; r + 1u < sh.virt_rows; ++r) {
            const V3 q0 = p[r * C + c], q1 = p[r * C + n], q2 = p[(r + 1u) * C + c], q3 = p[(r + 1u) * C + n];
            const V3 qlo{min_f(min_f(q0.x, q1.x), min_f(q2.x, q3.x)), min_f(min_f(q0.y, q1.y), min_f(q2.y, q3.y)),
                         min_f(min_f(q0.z, q1.z), min_f(q2.z, q3.z))};
            const V3 qhi{max_f(max_f(q0.x, q1.x), max_f(q2.x, q3.x)), max_f(max_f(q0.y, q1.y), max_f(q2.y, q3.y)),
                         max_f(max_f(q0.z, q1.z), max_f(q2.z, q3.z))};
            if (!aabb_overlap_v3(lo, hi, qlo, qhi)) continue;
            triangle(q0, q2, q1);
            triangle(q1, q2, q3);
        }
    }
    return net;
}

}  // namespace

// A leg stands in the tube of a skirt and leaves it by the hem. A kick above the waistband takes it out by the top opening, over
// the front of the skirt: from there every contact pushes the cloth further to the wrong side of it, on the way down too, and
// the skirt stays shut between the legs. Such a limb lets go of the cloth until its axis runs in the tube again. A raised thigh
// with the skirt over it is no such case: it leaves by the top and comes back in through the cloth that rises over it. Nor is
// cloth that sags between two thighs.
// Legs are the capsules with MIYURA_COLL_FLAG_LEG: one that starts near the anchored row, and those that go on from its end.
void find_limbs_outside(const Model& m, const StateView& S, uint32_t s, uint8_t* out) {
    const SheetParam& sh = m.sheets[s];
    for (uint32_t k = 0; k < m.collider_count; ++k) out[k] = 0u;
    if (sh.topology_kind != MIYURA_SHEET_TOPO_CLOSED_RING || (sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) == 0u) return;
    bool any = false;
    for (uint32_t k = 0; k < m.collider_count; ++k) any = any || (m.colliders[k].flags & MIYURA_COLL_FLAG_LEG) != 0u;
    if (!any || sh.collision_layer_mask == 0u) return;
    const V3* p = S.sheet_p + sh.first_particle;
    const uint32_t C = sh.virt_cols;
    const float share = 1.0f / static_cast<float>(C);
    V3 mid = v3_zero(), hem = v3_zero();  // of the anchored row, and of the last one as it hangs at rest
    for (uint32_t c = 0; c < C; ++c) {
        mid = add(mid, mul(share, p[c]));
        hem = add(hem, mul(share, sheet_attach_point(m, sh, m.sheet_particles[sh.first_particle + (sh.virt_rows - 1u) * C + c],
                                                     S.root_sub0)));
    }
    float ring2 = 0.0f;
    for (uint32_t c = 0; c < C; ++c) ring2 = max_f(ring2, len2(sub(p[c], mid)));
    const V3 up = normalize_or(sub(mid, hem), V3{0.0f, 1.0f, 0.0f});
    const V3 inwards = mul(-0.05f * sqrt_f32(ring2), up);
    const V3 in = add(mid, inwards);  // just inside the opening

    bool todo[MIYURA_MAX_COLLIDERS];
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        const ColliderParam& cp = m.colliders[k];
        todo[k] = (cp.flags & MIYURA_COLL_FLAG_LEG) != 0u && (cp.layer_mask & sh.collision_layer_mask) != 0u &&
                  (cp.kind == MIYURA_COLLIDER_CAPSULE || cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE);
    }
    // the capsule not yet looked at that starts nearest to x, within `reach`; its far end
    auto nearest = [&](V3 x, float reach2, V3* far_end) {
        uint32_t found = m.collider_count;
        for (uint32_t k = 0; k < m.collider_count; ++k) {
            if (!todo[k]) continue;
            const V3 a = S.coll_sub_a0[k], b = S.coll_sub_b0[k];
            const float da = len2(sub(a, x)), db = len2(sub(b, x));
            if (min_f(da, db) < reach2) {
                reach2 = min_f(da, db);
                found = k;
                *far_end = (da <= db) ? b : a;
            }
        }
        return found;
    };
    for (;;) {
        V3 at = in, end{};
        int32_t net = 0;
        float reach2 = 2.25f * ring2;  // a hip joint may lie some way below a high waistband
        for (;;) {
            const uint32_t k = nearest(at, reach2, &end);
            if (k == m.collider_count) break;
            todo[k] = false;
            const V3 a = S.coll_sub_a0[k], b = S.coll_sub_b0[k];
            V3 start = (len2(sub(end, a)) > 0.0f) ? a : b;
            // a hip joint can lie right in the plane of the opening, where rounding would decide: a little further in
            if (reach2 == 2.25f * ring2) start = add(start, inwards);
            net += ways_out(sh, p, mid, at, start) + ways_out(sh, p, mid, start, end);
            if (net != 0) out[k] = 1u;
            const float r = max_f(m.colliders[k].radii.x, m.colliders[k].radii.y);
            reach2 = r * r;
            at = end;
        }
        if (reach2 == 2.25f * ring2) return;  // no further leg
    }
}

void gather_sheet_active_colliders(const Model& m, const StateView& S, uint32_t s, const uint8_t* let_go, SheetActiveColliders& act) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t P = sh.particle_count;

    V3* p = S.sheet_p + bp;
    V3* p_start = S.sheet_p_sub_start + bp;

    auto& active_idx = act.idx;
    auto& active_rscale = act.rscale;
    auto& active_exclude_mask = act.exclude_mask;
    auto& active_min_row = act.min_row;
    auto& active_cmin = act.cmin;
    auto& active_cmax = act.cmax;
    auto& active_is_cap = act.is_cap;
    auto& active_swept = act.swept;
    uint32_t& active_count = act.count;

    if (m.collider_count > 0u && sh.collision_layer_mask != 0u) {
        V3 smin = p[0], smax = p[0];
        for (uint32_t k = 0; k < P; ++k) {
            smin.x = min_f(smin.x, min_f(p_start[k].x, p[k].x));
            smin.y = min_f(smin.y, min_f(p_start[k].y, p[k].y));
            smin.z = min_f(smin.z, min_f(p_start[k].z, p[k].z));
            smax.x = max_f(smax.x, max_f(p_start[k].x, p[k].x));
            smax.y = max_f(smax.y, max_f(p_start[k].y, p[k].y));
            smax.z = max_f(smax.z, max_f(p_start[k].z, p[k].z));
        }
        // Extra slack for XPBD constraint motion during the substep
        const float slack = 0.08f;
        smin = sub(smin, V3{slack, slack, slack});
        smax = add(smax, V3{slack, slack, slack});

        for (uint32_t ck = 0; ck < m.collider_count; ++ck) {
            const ColliderParam& cp = m.colliders[ck];
            if ((cp.layer_mask & sh.collision_layer_mask) == 0u || let_go[ck] != 0u) continue;
            float r_scale = 1.0f;
            uint64_t ex_mask = 0ULL;
            uint32_t min_row = 0u;
            uint32_t col_first = 0u, col_count = 0u;  // from the first to the last column override of this collider
            for (uint32_t k = 0; k < sh.override_count; ++k) {
                const OverrideParam& co = m.sheet_overrides[sh.first_override + k];
                if (co.collider_index != ck || (co.flags & MIYURA_COLL_OVR_COLUMN) == 0u) continue;
                if (col_count == 0u) col_first = sh.first_override + k;
                col_count = (sh.first_override + k + 1u) - col_first;
            }
            bool off = false;
            OverrideParam ov{};
            if (find_sheet_override(m, sh, ck, &ov)) {
                off = (ov.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER) != 0u;
                if (off && col_count == 0u) continue;
                if (ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) r_scale = ov.radius_scale;
                if (ov.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) ex_mask = ov.node_exclude_mask;
                if (ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) min_row = ov.min_node_index;
            }

            const bool is_cap = (cp.kind == MIYURA_COLLIDER_SPHERE ||
                                 cp.kind == MIYURA_COLLIDER_CAPSULE ||
                                 cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE);
            if (is_cap) {
                const float box_scale = (col_count == 0u) ? r_scale : 1.0f;  // columns may differ: the box holds them all
                const float ra = cp.radii.x * box_scale;
                const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * box_scale) : ra;
                const float bpad = ((cp.flags & MIYURA_COLL_FLAG_NEAR_BARRIER) != 0u) ? cp.barrier_width : 0.0f;
                const float pad = max_f(ra, rb) + sh.thickness + bpad;
                const V3 a0 = S.coll_sub_a0[ck];
                const V3 b0 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a0 : S.coll_sub_b0[ck];
                const V3 a1 = S.coll_sub_a1[ck];
                const V3 b1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a1 : S.coll_sub_b1[ck];
                const V3 cmin{min_f(min_f(a0.x, b0.x), min_f(a1.x, b1.x)) - pad,
                              min_f(min_f(a0.y, b0.y), min_f(a1.y, b1.y)) - pad,
                              min_f(min_f(a0.z, b0.z), min_f(a1.z, b1.z)) - pad};
                const V3 cmax{max_f(max_f(a0.x, b0.x), max_f(a1.x, b1.x)) + pad,
                              max_f(max_f(a0.y, b0.y), max_f(a1.y, b1.y)) + pad,
                              max_f(max_f(a0.z, b0.z), max_f(a1.z, b1.z)) + pad};
                if (!aabb_overlap_v3(smin, smax, cmin, cmax)) continue;
                active_cmin[active_count] = cmin;
                active_cmax[active_count] = cmax;
                active_is_cap[active_count] = 1u;
                active_swept[active_count] =
                    (((cp.flags & MIYURA_COLL_FLAG_SWEPT_CCD) != 0u) &&
                     ((sh.flags & MIYURA_SHEET_FLAG_SWEPT_CCD) != 0u)) ? 1u : 0u;
            } else {
                active_cmin[active_count] = V3{-1.0e9f, -1.0e9f, -1.0e9f};
                active_cmax[active_count] = V3{1.0e9f, 1.0e9f, 1.0e9f};
                active_is_cap[active_count] = 0u;
                active_swept[active_count] = 0u;
            }
            active_idx[active_count] = ck;
            active_rscale[active_count] = r_scale;
            active_exclude_mask[active_count] = ex_mask;
            active_min_row[active_count] = min_row;
            act.off[active_count] = off ? 1u : 0u;
            act.col_first[active_count] = col_first;
            act.col_count[active_count] = col_count;
            ++active_count;
        }
    }
}

void resolve_sheet_collisions(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act,
                              const StepRuntimeOpts& opts) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t P = sh.particle_count;
    const uint32_t bc = sh.first_constraint;
    MiyuraFrameStats& ss = S.sheet_stats[s];

    V3* p = S.sheet_p + bp;
    V3* p_start = S.sheet_p_sub_start + bp;
    V3* coll_norm = S.sheet_coll_norm + bp;
    float* coll_fric = S.sheet_coll_fric + bp;
    uint8_t* coll_hit = S.sheet_coll_hit + bp;
    uint8_t* cflags = S.sheet_contact_flags + bp;
    const SheetParticleParam* pp = m.sheet_particles.data() + bp;
    const SheetConstraintParam* cons = m.sheet_constraints.data() + bc;
    V3* coll_vel = S.sheet_coll_vel + bp;
    const bool rel_contact = (sh.flags & MIYURA_SHEET_FLAG_RELATIVE_CONTACT) != 0u;

    const auto& active_idx = act.idx;
    const auto& active_rscale = act.rscale;
    const auto& active_exclude_mask = act.exclude_mask;
    const auto& active_min_row = act.min_row;
    const auto& active_cmin = act.cmin;
    const auto& active_cmax = act.cmax;
    const auto& active_is_cap = act.is_cap;
    const auto& active_swept = act.swept;
    const uint32_t active_count = act.count;

    if (active_count > 0u) {
        const CullBlocks blocks{S.sheet_cull_lo + bp, S.sheet_cull_hi + bp, sh.virt_cols, sh.virt_rows,
                                (sh.virt_rows - 1u + kCullRows - 1u) / kCullRows};
        // Which colliders reach which block, at the positions the particle pass starts from. A particle only moves in
        // its own turn, so this holds for each particle until a collider moves it.
        uint64_t* reach_mask = S.sheet_cull_mask + bp;
        blocks.build(p_start, p);
        for (uint32_t b = 0; b < blocks.cols * blocks.per_col; ++b) {
            uint64_t bits = 0ULL;
            for (uint32_t ai = 0; ai < active_count && ai < 64u; ++ai) {
                if (!active_is_cap[ai] || aabb_overlap_v3(blocks.lo[b], blocks.hi[b], active_cmin[ai], active_cmax[ai])) {
                    bits |= 1ULL << ai;
                }
            }
            reach_mask[b] = bits;
        }

        for (uint32_t k = 0; k < P; ++k) {
            if (pp[k].inv_mass == 0.0f) continue;
            const uint32_t real_row = static_cast<uint32_t>(pp[k].grid_row) / sh.row_stride;
            const uint32_t jb = static_cast<uint32_t>(pp[k].grid_row) / kCullRows;
            uint64_t in_reach = reach_mask[static_cast<uint32_t>(pp[k].grid_col) * blocks.per_col +
                                       (jb < blocks.per_col ? jb : blocks.per_col - 1u)];
            ContactSet4 cset{};
            for (uint32_t ai = 0; ai < active_count; ++ai) {
                if (ai < 64u && ((in_reach >> ai) & 1ULL) == 0ULL) continue;
                if (active_is_cap[ai]) {
                    const V3 pmin{min_f(p_start[k].x, p[k].x),
                                  min_f(p_start[k].y, p[k].y),
                                  min_f(p_start[k].z, p[k].z)};
                    const V3 pmax{max_f(p_start[k].x, p[k].x),
                                  max_f(p_start[k].y, p[k].y),
                                  max_f(p_start[k].z, p[k].z)};
                    if (!aabb_overlap_v3(pmin, pmax, active_cmin[ai], active_cmax[ai])) continue;
                }
                float r_scale = active_rscale[ai];
                if (act.col_count[ai] != 0u) {
                    const ParticleRule rule = column_rule(m, sh, act, ai, pp[k]);
                    if (rule.skip) continue;
                    r_scale = rule.r_scale;
                } else {
                    if (real_row < active_min_row[ai]) continue;
                    if (real_row < 64u && ((active_exclude_mask[ai] & (1ULL << real_row)) != 0ULL)) continue;
                }
                const uint32_t ck = active_idx[ai];
                if (active_is_cap[ai]) {
                    const ColliderParam& cp = m.colliders[ck];
                    const bool barrier = (cp.flags & MIYURA_COLL_FLAG_NEAR_BARRIER) != 0u && cp.barrier_width > 0.0f;
                    if (certainly_apart(p_start[k], p[k], p_start[k], p[k], S.coll_sub_a0[ck],
                                        cp.kind == MIYURA_COLLIDER_SPHERE ? S.coll_sub_a0[ck] : S.coll_sub_b0[ck],
                                        S.coll_sub_a1[ck],
                                        cp.kind == MIYURA_COLLIDER_SPHERE ? S.coll_sub_a1[ck] : S.coll_sub_b1[ck],
                                        active_swept[ai] != 0u,
                                        collider_max_radius(cp, r_scale) + sh.thickness + (barrier ? cp.barrier_width : 0.0f))) {
                        continue;
                    }
                }
                ColliderParam cp_eff = m.colliders[ck];
                if ((sh.flags & MIYURA_SHEET_FLAG_SWEPT_CCD) == 0u) {
                    cp_eff.flags &= ~MIYURA_COLL_FLAG_SWEPT_CCD;
                }
                uint32_t hp = 0u, hs = 0u, hb = 0u;
                float pen = 0.0f;
                const bool hit = resolve_point_collider(
                    cp_eff, S.coll_sub_a0[ck], S.coll_sub_b0[ck],
                    S.coll_sub_a1[ck], S.coll_sub_b1[ck], S.coll_sub_m1[ck],
                    r_scale, sh.thickness, p_start[k], &p[k],
                    nullptr, v3_zero(), false,
                    &cset, &hp, &hs, &hb, &pen);
                ss.hit_counts[MIYURA_HIT_COLLIDER_POINT] += hp;
                ss.hit_counts[MIYURA_HIT_COLLIDER_SWEPT] += hs;
                ss.hit_counts[MIYURA_HIT_BARRIER] += hb;
                if (hit || hb != 0u) in_reach = ~0ULL;  // moved: it may now reach colliders its block did not
                if (hit) {
                    ss.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
                    cflags[k] |= static_cast<uint8_t>(MIYURA_SHEET_DBG_PARTICLE_COLLIDER_CONTACT);
                    coll_hit[k] = 1u;
                    const float fr = max_f(cp_eff.surface_friction, sh.surface_friction);
                    if (fr > coll_fric[k]) coll_fric[k] = fr;
                    if (cset.count > 0u) coll_norm[k] = cset.planes[cset.count - 1u].normal;
                    if (rel_contact) {
                        coll_vel[k] = collider_surface_velocity(S, ck, sub(p[k], mul(sh.thickness, coll_norm[k])), opts.surface);
                    }
                    if (opts.diag_residuals && pen > ss.max_residual[1]) {
                        ss.max_residual[1] = pen;
                        ss.residual_mask |= (1u << 1);
                    }
                }
            }
            if (cset.count >= 2u) {
                p[k] = project_halfspaces_dykstra4(p[k], cset);
            }
        }

        // 4. Edge vs swept-capsule continuous CCD projection (anti-gap tunneling between the particles). An edge is two
        // particles of the grid; the particle pass has moved them: fresh boxes, then grown with every edge that moves.
        blocks.build(p_start, p);
        auto collide_edge = [&](uint32_t ai, uint32_t u, uint32_t v) {
            const uint32_t ck = active_idx[ai];
            const ColliderParam& cp = m.colliders[ck];
            const bool use_swept = (active_swept[ai] != 0u);
            const float fr = max_f(cp.surface_friction, sh.surface_friction);
            if (pp[u].inv_mass <= 0.0f && pp[v].inv_mass <= 0.0f) return;
            // The resolver's own box test, ahead of the override lookup
            const V3 emin{min_f(min_f(p_start[u].x, p_start[v].x), min_f(p[u].x, p[v].x)),
                          min_f(min_f(p_start[u].y, p_start[v].y), min_f(p[u].y, p[v].y)),
                          min_f(min_f(p_start[u].z, p_start[v].z), min_f(p[u].z, p[v].z))};
            const V3 emax{max_f(max_f(p_start[u].x, p_start[v].x), max_f(p[u].x, p[v].x)),
                          max_f(max_f(p_start[u].y, p_start[v].y), max_f(p[u].y, p[v].y)),
                          max_f(max_f(p_start[u].z, p_start[v].z), max_f(p[u].z, p[v].z))};
            if (!aabb_overlap_v3(emin, emax, active_cmin[ai], active_cmax[ai])) return;
            const uint32_t row_v = static_cast<uint32_t>(pp[v].grid_row) / sh.row_stride;
            float r_scale = active_rscale[ai];
            if (act.col_count[ai] != 0u) {
                const ParticleRule ru = column_rule(m, sh, act, ai, pp[u]), rv = column_rule(m, sh, act, ai, pp[v]);
                if (ru.skip || rv.skip) return;  // an edge into a buried node passes through the surface at rest
                r_scale = min_f(ru.r_scale, rv.r_scale);
            } else {
                // TODO: the row of u is not looked at. Only sheets with overrides that name no column get here (v2 assets).
                if (row_v < active_min_row[ai]) return;
                if (row_v < 64u && ((active_exclude_mask[ai] & (1ULL << row_v)) != 0ULL)) return;
            }
            if (certainly_apart(p_start[u], p[u], p_start[v], p[v], S.coll_sub_a0[ck],
                                cp.kind == MIYURA_COLLIDER_SPHERE ? S.coll_sub_a0[ck] : S.coll_sub_b0[ck],
                                S.coll_sub_a1[ck],
                                cp.kind == MIYURA_COLLIDER_SPHERE ? S.coll_sub_a1[ck] : S.coll_sub_b1[ck],
                                use_swept, collider_max_radius(cp, r_scale) + sh.thickness)) {
                return;
            }
            // MIYURA_SHEET_FLAG_MOVING_BODY, an anchored end already inside: the edge cannot be pushed out there, only
            // its free end can, and the particle pass does that
            if ((sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u &&
                (pp[u].inv_mass <= 0.0f || pp[v].inv_mass <= 0.0f)) {
                const float ra = cp.radii.x * r_scale;
                const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
                const V3 a1 = S.coll_sub_a1[ck];
                const V3 b1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a1 : S.coll_sub_b1[ck];
                const V3 fixed_end = pp[u].inv_mass <= 0.0f ? p[u] : p[v];
                if (eval_capsule_sdf(fixed_end, a1, b1, ra, rb, sh.thickness, nullptr, nullptr) < 0.0f) return;
            }
            V3 n_edge{};
            float pen = 0.0f;
            if (resolve_warp_edge_capsule_ccd(
                    cp, S.coll_sub_a0[ck], S.coll_sub_b0[ck],
                    S.coll_sub_a1[ck], S.coll_sub_b1[ck], S.coll_sub_m1[ck],
                    r_scale, sh.thickness, use_swept,
                    active_cmin[ai], active_cmax[ai],
                    p_start[u], p_start[v], &p[u], &p[v],
                    pp[u].inv_mass, pp[v].inv_mass,
                    &n_edge, &pen)) {
                ss.hit_counts[use_swept ? MIYURA_HIT_COLLIDER_SWEPT : MIYURA_HIT_COLLIDER_POINT] += 1u;
                ss.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
                if (rel_contact) {  // at the point of the edge nearest to the collider's axis
                    float at_edge = 0.0f, at_axis = 0.0f;
                    const V3 b1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? S.coll_sub_a1[ck] : S.coll_sub_b1[ck];
                    closest_points_segment_segment(p[u], p[v], S.coll_sub_a1[ck], b1, &at_edge, &at_axis);
                    const V3 x_c = sub(lerp_v3(p[u], p[v], at_edge), mul(sh.thickness, n_edge));
                    coll_vel[u] = coll_vel[v] = collider_surface_velocity(S, ck, x_c, opts.surface);
                }
                if (pp[u].inv_mass > 0.0f) {
                    cflags[u] |= static_cast<uint8_t>(MIYURA_SHEET_DBG_PARTICLE_COLLIDER_CONTACT);
                    coll_hit[u] = 1u;
                    if (fr > coll_fric[u]) coll_fric[u] = fr;
                    coll_norm[u] = n_edge;
                }
                if (pp[v].inv_mass > 0.0f) {
                    cflags[v] |= static_cast<uint8_t>(MIYURA_SHEET_DBG_PARTICLE_COLLIDER_CONTACT);
                    coll_hit[v] = 1u;
                    if (fr > coll_fric[v]) coll_fric[v] = fr;
                    coll_norm[v] = n_edge;
                }
                if (opts.diag_residuals && pen > ss.max_residual[1]) {
                    ss.max_residual[1] = pen;
                    ss.residual_mask |= (1u << 1);
                }
                blocks.grow_particle(pp[u], p[u]);
                blocks.grow_particle(pp[v], p[v]);
            }
        };
        // Warp edges are stored column by column, top to bottom, so walking the blocks keeps their order.
        const uint32_t col_edges = sh.virt_rows - 1u;
        for (uint32_t ai = 0; ai < active_count; ++ai) {
            if (!active_is_cap[ai]) continue;
            for (uint32_t b = 0; b < blocks.cols * blocks.per_col; ++b) {
                if (!aabb_overlap_v3(blocks.lo[b], blocks.hi[b], active_cmin[ai], active_cmax[ai])) continue;
                const uint32_t first = (b % blocks.per_col) * kCullRows;
                const uint32_t last = (first + kCullRows < col_edges) ? first + kCullRows : col_edges;
                for (uint32_t e = (b / blocks.per_col) * col_edges + first, end = e + (last - first); e < end; ++e) {
                    collide_edge(ai, cons[e].a, cons[e].b);
                }
            }
        }
        // MIYURA_SHEET_FLAG_MOVING_BODY: the edges across as well, row by row, or a limb comes through between two columns.
        // TODO: nothing collides inside a quad: a limb end-on, thinner than the mesh, can still come through its middle.
        if ((sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u) {
            const uint32_t C = sh.virt_cols;
            const uint32_t across = sh.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING ? C : C - 1u;
            blocks.build(p_start, p);
            for (uint32_t ai = 0; ai < active_count; ++ai) {
                if (!active_is_cap[ai]) continue;
                for (uint32_t row = 1u; row < sh.virt_rows; ++row) {
                    const uint32_t jb = (row / kCullRows < blocks.per_col) ? row / kCullRows : blocks.per_col - 1u;
                    for (uint32_t c = 0; c < across; ++c) {
                        const uint32_t next = (c + 1u) % C;
                        const uint32_t ba = c * blocks.per_col + jb, bb = next * blocks.per_col + jb;
                        const V3 lo{min_f(blocks.lo[ba].x, blocks.lo[bb].x), min_f(blocks.lo[ba].y, blocks.lo[bb].y),
                                    min_f(blocks.lo[ba].z, blocks.lo[bb].z)};
                        const V3 hi{max_f(blocks.hi[ba].x, blocks.hi[bb].x), max_f(blocks.hi[ba].y, blocks.hi[bb].y),
                                    max_f(blocks.hi[ba].z, blocks.hi[bb].z)};
                        if (!aabb_overlap_v3(lo, hi, active_cmin[ai], active_cmax[ai])) continue;
                        collide_edge(ai, row * C + c, row * C + next);
                    }
                }
            }
        }
    }
}

float clear_length(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act, uint32_t k, V3 from, V3 dir, float len,
                   float most) {
    const SheetParam& sh = m.sheets[s];
    const SheetParticleParam& pp = m.sheet_particles[sh.first_particle + k];
    const uint32_t row = static_cast<uint32_t>(pp.grid_row) / sh.row_stride;
    for (uint32_t ai = 0; ai < act.count && len < most; ++ai) {
        if (!act.is_cap[ai]) continue;  // TODO: boxes, ellipsoids and planes: the limit still pulls into those
        float r_scale = act.rscale[ai];
        if (act.col_count[ai] != 0u) {
            const ParticleRule rule = column_rule(m, sh, act, ai, pp);
            if (rule.skip) continue;
            r_scale = rule.r_scale;
        } else if (row < act.min_row[ai] || (row < 64u && ((act.exclude_mask[ai] >> row) & 1ULL) != 0ULL)) {
            continue;
        }
        const uint32_t ck = act.idx[ai];
        const ColliderParam& cp = m.colliders[ck];
        const float ra = cp.radii.x * r_scale;
        const float rb = (cp.kind == MIYURA_COLLIDER_TAPERED_CAPSULE) ? (cp.radii.y * r_scale) : ra;
        const V3 a = S.coll_sub_a1[ck], b = (cp.kind == MIYURA_COLLIDER_SPHERE) ? a : S.coll_sub_b1[ck];
        auto inside = [&](float l) {
            return eval_capsule_sdf(add(from, mul(l, dir)), a, b, ra, rb, sh.thickness, nullptr, nullptr) < -1.0e-5f;
        };
        if (!inside(len)) continue;
        if (inside(most)) return most;
        float lo = len, hi = most;
        for (int it = 0; it < 8; ++it) {
            const float mid = 0.5f * (lo + hi);
            if (inside(mid)) lo = mid;
            else hi = mid;
        }
        len = hi;
    }
    return len;
}

void settle_sheet_contacts(const Model& m, const StateView& S, uint32_t s, float h, float inv_h, float inv_h2, const StepRuntimeOpts& opts) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t P = sh.particle_count;
    const uint32_t bc = sh.first_constraint;
    MiyuraFrameStats& ss = S.sheet_stats[s];

    V3* p = S.sheet_p + bp;
    V3* p_prev = S.sheet_p_prev + bp;
    V3* coll_norm = S.sheet_coll_norm + bp;
    float* coll_fric = S.sheet_coll_fric + bp;
    uint8_t* coll_hit = S.sheet_coll_hit + bp;
    uint8_t* cflags = S.sheet_contact_flags + bp;
    const SheetParticleParam* pp = m.sheet_particles.data() + bp;
    const SheetConstraintParam* cons = m.sheet_constraints.data() + bc;

    const float v_cap = sh.max_speed_mps;
    const float v_cap2 = v_cap * v_cap;

    // ---- Post-iteration velocity polish: collider friction, unified one-sided ground, warmup damp, speed cap ----
    const bool use_ground = ((sh.flags & MIYURA_SHEET_FLAG_GROUND) != 0u) &&
                            ((opts.ground.flags & MIYURA_GROUND_FLAG_ENABLED) != 0u);
    const bool rel_contact = (sh.flags & MIYURA_SHEET_FLAG_RELATIVE_CONTACT) != 0u;
    bool any_ground_hit = false;

    for (uint32_t k = 0; k < P; ++k) {
        if (pp[k].inv_mass == 0.0f) {
            p_prev[k] = p[k];
            continue;
        }
        V3 v_k = mul(inv_h, sub(p[k], p_prev[k]));

        if (coll_hit[k] != 0u) {
            const V3 n_c = coll_norm[k];
            // Velocity of the touched surface in the terms of the particle's: without what stage A carried it along
            V3 v_c = v3_zero();
            if (rel_contact) {
                v_c = sub(S.sheet_coll_vel[bp + k], mul(inv_h, S.sheet_carry[bp + k]));
                v_k = sub(v_k, v_c);
            }
            const float vn = dot(v_k, n_c);
            const V3 vt = sub(v_k, mul(vn, n_c));
            const float keep_t = 1.0f - coll_fric[k];
            const float vn_out = (vn < 0.0f) ? 0.0f : vn;
            v_k = add(mul(keep_t, vt), mul(vn_out, n_c));
            if (rel_contact) v_k = add(v_k, v_c);
        }

        if (use_ground) {
            float g_pen = 0.0f;
            if (resolve_ground_contact(opts.ground, sh.thickness, h, &p[k], &v_k, &g_pen)) {
                any_ground_hit = true;
                cflags[k] |= static_cast<uint8_t>(MIYURA_SHEET_DBG_PARTICLE_GROUND_CONTACT);
                ss.hit_counts[MIYURA_HIT_GROUND] += 1u;
                ss.saturation_mask |= MIYURA_SAT_GROUND_HIT;
                if (opts.diag_residuals && g_pen > ss.max_residual[2]) {
                    ss.max_residual[2] = g_pen;
                    ss.residual_mask |= (1u << 2);
                }
            }
        }

        if (opts.warmup_extra_damp) {
            v_k = mul(0.85f, v_k);
        }

        if (len2(v_k) > v_cap2) {
            v_k = clip_len(v_k, v_cap);
            ss.hit_counts[MIYURA_HIT_SPEED_CAP] += 1u;
            ss.saturation_mask |= MIYURA_SAT_SPEED_CAP;
        }
        // Write Verlet history consistently with resolved velocity
        p_prev[k] = sub(p[k], mul(h, v_k));
    }

    // Secondary warp-length preservation pass when ground contact occurred (preserves hard clearance)
    if (any_ground_hit) {
        const uint32_t W = sh.warp_constraint_count;
        for (uint32_t e = 0; e < W; ++e) {
            const SheetConstraintParam& ce = cons[e];
            const float wa = pp[ce.a].inv_mass;
            const float wb = pp[ce.b].inv_mass;
            const float wsum = wa + wb;
            if (!(wsum > 0.0f)) continue;
            const V3 d = sub(p[ce.b], p[ce.a]);
            const float L = sqrt_f32(len2(d));
            if (!(L > k::TAU_MIN)) continue;
            const float C_val = L - ce.rest_len;
            const float alpha_t = ce.compliance * inv_h2;
            const float dl = (-C_val) / (wsum + alpha_t);
            const V3 corr = mul(dl / L, d);
            if (wa > 0.0f) {
                const V3 v_save = mul(inv_h, sub(p[ce.a], p_prev[ce.a]));
                V3 pa_new = sub(p[ce.a], mul(wa, corr));
                if (opts.ground.stiffness_scale >= 1.0f) {
                    const float H = (opts.ground.offset + opts.ground.margin) + sh.thickness;
                    const float dg = dot(opts.ground.normal, pa_new) - H;
                    if (dg < 0.0f) pa_new = add(pa_new, mul(-dg, opts.ground.normal));
                }
                p[ce.a] = pa_new;
                p_prev[ce.a] = sub(pa_new, mul(h, v_save));
            }
            if (wb > 0.0f) {
                const V3 v_save = mul(inv_h, sub(p[ce.b], p_prev[ce.b]));
                V3 pb_new = add(p[ce.b], mul(wb, corr));
                if (opts.ground.stiffness_scale >= 1.0f) {
                    const float H = (opts.ground.offset + opts.ground.margin) + sh.thickness;
                    const float dg = dot(opts.ground.normal, pb_new) - H;
                    if (dg < 0.0f) pb_new = add(pb_new, mul(-dg, opts.ground.normal));
                }
                p[ce.b] = pb_new;
                p_prev[ce.b] = sub(pb_new, mul(h, v_save));
            }
        }
    }

    // Optional warp-length residual diagnostic
    if (opts.diag_residuals) {
        float max_err = 0.0f;
        for (uint32_t e = 0; e < sh.warp_constraint_count; ++e) {
            const SheetConstraintParam& ce = cons[e];
            const float cur_l = sqrt_f32(len2(sub(p[ce.b], p[ce.a])));
            const float err = abs_f32(cur_l - ce.rest_len);
            if (err > max_err) max_err = err;
        }
        if (max_err > ss.max_residual[0]) ss.max_residual[0] = max_err;
        ss.residual_mask |= (1u << 0);
    }

    // Last write to the particles is done: the chain guard's boxes hold until the next substep
    update_sheet_guard_blocks(m, S, s);
}

}  // namespace miyura
