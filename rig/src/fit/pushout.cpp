// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>

#include "fit/fit.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

constexpr double kClearance = 0.002;  // static clearance after the push, metres
constexpr double kAbsCap = 0.015;     // absolute displacement cap, metres
constexpr double kLenCap = 0.35;      // displacement cap as a fraction of the segment length
constexpr float kMinTighten = 0.80f;  // lower bound of any local radius tightening

struct Slot {
    uint32_t flags = 0;
    float scale = 1.0f;
    uint64_t exclude = 0;
    uint32_t min_node = 0;
    bool used = false;
};

struct Hit {
    double depth = 0.0;
    V3 normal;
    int32_t collider = -1;
};

V3 closest_on_segment(const V3& p, const V3& a, const V3& b) {
    const V3 ab = b - a;
    const double l2 = dot3(ab, ab);
    double t = 0.0;
    if (l2 > 1.0e-18) t = clamp_d(dot3(p - a, ab) / l2, 0.0, 1.0);
    return a + t * ab;
}

// Narrows the hit head collider, fitted or a PMX body, for this chain so that a penetration of `depth` clears by kClearance; false,
// leaving the slot alone, for any other zone (trunk: front hair lies on the bust and must not sink into it; arms: the
// sleeve is what the strand stays out of), a host / asset collider or an overridden radius (set on purpose), a
// primitive without a radius, or when it would go below kMinTighten.
bool rest_clear(const Collider& c, double depth, Slot& s) {
    if (collider_part(c) != MIYURA_RIG_ZONE_LAYER_HEAD) return false;
    if (c.overridden || (c.source != MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT && c.source != MIYURA_RIG_COLLIDER_SOURCE_BONE_FIT &&
                         c.source != MIYURA_RIG_COLLIDER_SOURCE_PMX))
        return false;
    if (!collider_tightenable(c) || !(c.effective > 0.0)) return false;
    const double want = (c.effective * static_cast<double>(s.scale) - depth - kClearance) / c.effective;
    if (want < static_cast<double>(kMinTighten)) return false;
    s.scale = static_cast<float>(want);
    s.flags |= MIYURA_COLL_OVR_TIGHTEN_RADIUS;
    s.used = true;
    return true;
}

}  // namespace

double collider_depth(const Collider& c, const V3& p, double scale, double r_node, V3& normal) {
    switch (c.kind) {
        case MIYURA_COLLIDER_TAPERED_CAPSULE: {  // the hull of the end spheres, as the core (closest_point_on_taper_param)
            const V3 ab = c.b - c.a;
            const double l2 = dot3(ab, ab), dr = (c.radii.x - c.radii.y) * scale, slope2 = l2 - dr * dr;
            double t = 0.0;
            if (dr != 0.0 && (!(slope2 > 1.0e-6 * l2) || !(l2 > 1.0e-12))) {
                t = dr > 0.0 ? 0.0 : 1.0;  // one end sphere holds the other
            } else if (l2 > 1.0e-18) {
                const double foot = dot3(p - c.a, ab) / l2;
                const double lean = dr != 0.0 ? len3((p - c.a) - foot * ab) * dr / sqrt_d(slope2 * l2) : 0.0;
                t = clamp_d(foot - lean, 0.0, 1.0);
            }
            const V3 d = p - (c.a + t * ab);
            const double dist = len3(d);
            const double r_c = (c.radii.x + t * (c.radii.y - c.radii.x)) * scale;
            normal = dist > 1.0e-9 ? (1.0 / dist) * d : norm3(cross3(norm3(ab, v3(0.0, 1.0, 0.0)), v3(0.0, 1.0, 0.0)), v3(1.0, 0.0, 0.0));
            return (r_c + r_node) - dist;
        }
        // TODO: round edges and corners here, sharp ones in the core (resolve_point_collider grows the box by the node radius on
        // every axis): a node this leaves alone can still be pushed in the first step, by up to 0.29 of its radius beside an
        // edge and 0.42 beside a corner.
        case MIYURA_COLLIDER_OBB: {
            const V3 l = m4_inv_point(c.frame, p) - c.p0;
            const double q[3] = {std::fabs(l.x) - c.radii.x, std::fabs(l.y) - c.radii.y, std::fabs(l.z) - c.radii.z};
            const double sg[3] = {l.x >= 0.0 ? 1.0 : -1.0, l.y >= 0.0 ? 1.0 : -1.0, l.z >= 0.0 ? 1.0 : -1.0};
            const V3 out = v3(q[0] > 0.0 ? sg[0] * q[0] : 0.0, q[1] > 0.0 ? sg[1] * q[1] : 0.0, q[2] > 0.0 ? sg[2] * q[2] : 0.0);
            const double od = len3(out);
            if (od > 0.0) {
                normal = m4_dir(c.frame, (1.0 / od) * out);
                return r_node - od;
            }
            int ax = 0;
            if (q[1] > q[ax]) ax = 1;
            if (q[2] > q[ax]) ax = 2;
            const V3 nl = v3(ax == 0 ? sg[0] : 0.0, ax == 1 ? sg[1] : 0.0, ax == 2 ? sg[2] : 0.0);
            normal = m4_dir(c.frame, nl);
            return r_node - q[ax];
        }
        case MIYURA_COLLIDER_HALF_SPACE_PLANE: {
            const V3 n = norm3(c.b - c.a, v3(0.0, 1.0, 0.0));
            normal = n;
            return r_node - (dot3(p - c.a, n) - static_cast<double>(c.one_sided));
        }
        default: {  // fitted, sphere, capsule: the original segment arithmetic
            const double r_c = c.effective * scale;
            const V3 q = closest_on_segment(p, c.a, c.b);
            const V3 d = p - q;
            const double dist = len3(d);
            if (dist > 1.0e-9) {
                normal = (1.0 / dist) * d;
            } else {
                const V3 axis = norm3(c.b - c.a, v3(0.0, 1.0, 0.0));
                const V3 side = cross3(axis, v3(0.0, 1.0, 0.0));
                normal = norm3(side, v3(1.0, 0.0, 0.0));
            }
            return (r_c + r_node) - dist;
        }
    }
}

void run_pushout(const std::vector<Collider>& cols, BuiltModel& m, bool per_column) {
    m.pushouts.clear();
    const bool disabled = (m.build_flags & MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT) != 0;
    const size_t nc = cols.size();

    for (uint32_t bi = 0; bi < m.bodies.size(); ++bi) {
        BuiltBody& body = m.bodies[bi];
        const uint32_t rows = body.rows, ncol = body.cols;
        const size_t total = static_cast<size_t>(rows) * ncol;
        // what the push-out decides about collider k: one record for a chain, one per column for a sheet
        const uint32_t lanes = per_column && body.kind == MIYURA_BODY_KIND_SHEET ? ncol : 1u;
        std::vector<Slot> slot(nc * lanes);
        for (const MiyuraColliderOverride& o : body.overrides) {
            if (o.collider_index >= nc) continue;
            for (uint32_t l = 0; l < lanes; ++l) {
                Slot& s = slot[l * nc + o.collider_index];
                s.used = true;
                s.flags |= o.flags;
                if (o.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) s.min_node = o.min_node_index;
                if (o.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) s.exclude |= o.node_exclude_mask;
            }
        }

        const std::vector<V3> orig = body.rest;
        std::vector<uint8_t> moved;
        std::vector<PushoutRow> out;
        std::vector<uint8_t> active(nc, 0);
        for (size_t k = 0; k < nc; ++k) active[k] = (body.layer_mask & cols[k].zone) ? 1 : 0;

        auto evaluate = [&](size_t idx, uint32_t row, double r_node, const Slot* sl, Hit& hit) {
            hit = Hit();
            const V3 p = body.rest[idx];
            for (size_t k = 0; k < nc; ++k) {
                if (!active[k]) continue;
                const Slot& s = sl[k];
                if ((s.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER)) continue;
                if ((s.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) && row < s.min_node) continue;
                if ((s.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) && row < 64 && ((s.exclude >> row) & 1ULL)) continue;
                V3 nrm;
                const double depth = collider_depth(cols[k], p, static_cast<double>(s.scale), r_node, nrm);
                if (depth > hit.depth) {
                    hit.depth = depth;
                    hit.collider = static_cast<int32_t>(k);
                    hit.normal = nrm;
                }
            }
        };

        // An ornament with half of its free nodes buried deeper than the push can lift them contradicts that collider: the fitted
        // shape stands off the body there (a bow at the throat inside the chest capsule). Leaving out only the buried nodes
        // would let the others lever the chain over, so the whole chain ignores the collider and is placed again without it.
        const std::vector<Slot> given = slot;
        std::vector<uint8_t> off(nc, 0);
        for (size_t round = 0; round <= nc; ++round) {
            slot = given;
            for (size_t k = 0; k < nc; ++k)  // ornaments are chains: one lane
                if (off[k]) {
                    slot[k].flags |= MIYURA_COLL_OVR_DISABLE_COLLIDER;
                    slot[k].used = true;
                }
            body.rest = orig;
            moved.assign(total, 0);
            out.assign(total, PushoutRow());
            for (uint32_t r = 0; r < rows; ++r) {
                for (uint32_t c = 0; c < ncol; ++c) {
                    const size_t idx = static_cast<size_t>(r) * ncol + c;
                    Slot* const lane = slot.data() + (lanes > 1u ? c * nc : 0u);
                    PushoutRow& row = out[idx];
                    row.body_kind = body.kind;
                    row.body_index = body.kind == MIYURA_BODY_KIND_CHAIN ? bi : bi - m.chain_count;
                    row.node_index = body.kind == MIYURA_BODY_KIND_CHAIN ? r : r * ncol + c;
                    row.bone_index = body.bone_of[idx];
                    row.primary = -1;
                    if (r == 0) {
                        row.flags |= MIYURA_RIG_PUSHOUT_FLAG_ROOT_PINNED_SKIPPED;
                        continue;
                    }
                    const double L = body.seg_len[idx];
                    row.cap = min_d(kLenCap * L, kAbsCap);
                    if (disabled || body.layer_mask == 0) continue;

                    const size_t pidx = idx - ncol;
                    auto reproject = [&]() {
                        const V3 dpar = body.rest[idx] - body.rest[pidx];
                        const V3 dir = norm3(dpar, v3(0.0, -1.0, 0.0));
                        body.rest[idx] = body.rest[pidx] + L * dir;
                    };
                    if (moved[pidx]) {
                        reproject();
                        moved[idx] = 1;
                    }
                    const double r_node = body.node_radius[idx];
                    Hit hit;
                    evaluate(idx, r, r_node, lane, hit);
                    row.raw_pen = hit.depth > 0.0 ? hit.depth : 0.0;
                    if (!(hit.depth > 0.0)) continue;
                    if (body.rest_clear && rest_clear(cols[static_cast<size_t>(hit.collider)], hit.depth, lane[hit.collider])) {
                        // Rest clearance (hair): the strand lies on the head at rest, so its penetration is the fitted head
                        // capsule standing off the scalp (the hair shell weighted to the head bone sets its P85): narrow the
                        // capsule for this strand instead of lifting the strand off the scalp.
                        row.flags |= MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED;
                        row.primary = hit.collider;
                        Hit again;
                        evaluate(idx, r, r_node, lane, again);
                        if (!(again.depth > 0.0)) continue;
                        hit = again;
                    }
                    row.primary = hit.collider;
                    const double req = hit.depth + kClearance;
                    const double delta = min_d(req, row.cap);
                    if (delta < req) row.flags |= MIYURA_RIG_PUSHOUT_FLAG_CAP_CLAMPED;
                    body.rest[idx] = body.rest[idx] + delta * hit.normal;
                    reproject();
                    moved[idx] = 1;
                    row.flags |= MIYURA_RIG_PUSHOUT_FLAG_PUSHED;

                    Hit rem;
                    evaluate(idx, r, r_node, lane, rem);
                    if (req > row.cap && rem.depth > 0.0) {
                        // residual penetration: tighten the offending collider for this body, never below 0.80x (a box or
                        // a plane has no radius to tighten: straight to the node exclusion)
                        const size_t k = static_cast<size_t>(rem.collider);
                        Hit rem2 = rem;
                        if (collider_tightenable(cols[k])) {
                            Slot& s = lane[k];
                            const double r_now = cols[k].effective * static_cast<double>(s.scale);
                            double want = (r_now - rem.depth) / cols[k].effective;
                            if (want < static_cast<double>(kMinTighten)) want = static_cast<double>(kMinTighten);
                            if (static_cast<float>(want) < s.scale) {
                                s.scale = static_cast<float>(want);
                                s.flags |= MIYURA_COLL_OVR_TIGHTEN_RADIUS;
                                s.used = true;
                            }
                            row.flags |= MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED;
                            evaluate(idx, r, r_node, lane, rem2);
                        }
                        if (rem2.depth > 0.0) {
                            const size_t k2 = static_cast<size_t>(rem2.collider);
                            Slot& s2 = lane[k2];
                            s2.flags |= MIYURA_COLL_OVR_EXCLUDE_NODES;
                            if (r < 64) s2.exclude |= (1ULL << r);
                            s2.used = true;
                            row.flags |= MIYURA_RIG_PUSHOUT_FLAG_DISABLED_FULLY_BURIED | MIYURA_RIG_PUSHOUT_FLAG_PARTIAL_NODE_EXCLUDED;
                            row.primary = rem2.collider;
                        }
                    }
                }
            }
            bool again = false;
            for (size_t k = 0; body.ornament && k < nc; ++k) {
                uint32_t buried = 0;
                for (uint32_t r = 1; r < rows && r < 64; ++r) buried += static_cast<uint32_t>((slot[k].exclude & ~given[k].exclude) >> r & 1ULL);
                if (off[k] || buried == 0 || 2u * buried < rows - 1u) continue;
                off[k] = 1;
                again = true;
            }
            if (!again) break;
        }

        // finalize rows
        for (size_t idx = 0; idx < total; ++idx) {
            PushoutRow& row = out[idx];
            const V3 d = body.rest[idx] - orig[idx];
            row.delta = d;
            m.pushouts.push_back(row);
        }
        // rebuild the override list: gates first (already present), then tighten / exclusions
        body.overrides.clear();
        for (size_t k = 0; k < nc; ++k) {
            for (uint32_t l = 0; l < lanes; ++l) {
                const Slot& s = slot[l * nc + k];
                if (!s.used) continue;
                MiyuraColliderOverride o{};
                o.struct_size = sizeof(MiyuraColliderOverride);
                o.collider_index = static_cast<uint32_t>(k);
                o.flags = s.flags | (lanes > 1u ? MIYURA_COLL_OVR_COLUMN : 0u);
                o.radius_scale = (s.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) ? s.scale : 1.0f;
                o.node_exclude_mask = (s.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) ? s.exclude : 0ULL;
                o.min_node_index = (s.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) ? s.min_node : 0u;
                o.column = lanes > 1u ? l : 0u;
                body.overrides.push_back(o);
            }
        }
    }
}

}  // namespace miyura_rig
