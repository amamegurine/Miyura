// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstdio>
#include <cstring>
#include <vector>

#include "cloth/myr_cloth.h"
#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"
#include "miyura/miyura.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
using namespace miyura;

namespace {

struct Rng {
    uint32_t x;
    uint32_t next() {
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return x;
    }
    uint32_t below(uint32_t n) { return next() % n; }
    bool one_in(uint32_t n) { return below(n) == 0u; }
    float range(float lo, float hi) { return lo + (hi - lo) * (static_cast<float>(next() >> 8) / 16777216.0f); }
    V3 cube(float r) {
        const float a = range(-r, r), b = range(-r, r), c = range(-r, r);
        return V3{a, b, c};
    }
};

constexpr uint32_t kNodes = 40u;

// One sheet (ring or open), a guarded chain and random colliders with random overrides.
struct Scene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    std::vector<MiyuraColliderOverride> ov;
    MiyuraSheetDesc sd{};
    MiyuraInstance* inst = nullptr;

    Scene(Rng& g, uint32_t colliders) {
        const bool closed = g.one_in(2u);
        const uint32_t C = 4u + g.below(14u), R = 2u + g.below(16u);
        const float row_gap = g.one_in(3u) ? 0.12f : g.range(0.02f, 0.08f);
        for (uint32_t r = 0; r < R; ++r)
            for (uint32_t c = 0; c < C; ++c) {
                const float a = 6.2831853f * static_cast<float>(c) / static_cast<float>(C);
                rest.insert(rest.end(), {closed ? 0.15f * std::cos(a) : 0.04f * static_cast<float>(c) - 0.02f * static_cast<float>(C),
                                         -row_gap * static_cast<float>(r), closed ? 0.15f * std::sin(a) : 0.0f});
                nf.push_back(r == 0u ? MIYURA_SHEET_NODE_FLAG_PINNED : 0u);
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = closed ? MIYURA_SHEET_TOPO_CLOSED_RING : MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.subdiv_level = g.below(2u);
        sd.flags = (g.one_in(4u) ? 0u : MIYURA_SHEET_FLAG_SWEPT_CCD) | (g.one_in(2u) ? MIYURA_SHEET_FLAG_RELATIVE_CONTACT : 0u) |
                   (g.one_in(2u) ? MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV : 0u);
        sd.col_count = C;
        sd.row_count = R;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 1u;
        sd.area_density = 0.18f;
        sd.weft_compliance = 1.0e-3f;
        sd.shear_compliance = 1.0e-2f;
        sd.bend_compliance = 1.0e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.flags |= MIYURA_SHEET_FLAG_GRAVITY;  // real steps: the sheet sags and swings
        sd.gravity_scale = 1.0f;
        sd.thickness = g.range(0.0f, 0.012f);
        sd.surface_friction = 0.2f;
        sd.max_speed_mps = 30.0f;

        for (uint32_t k = 0; k < colliders; ++k) {
            const uint32_t pick = g.below(12u);
            const uint32_t kind = pick < 6u ? MIYURA_COLLIDER_CAPSULE
                                  : pick < 8u ? MIYURA_COLLIDER_SPHERE
                                  : pick < 9u ? MIYURA_COLLIDER_TAPERED_CAPSULE
                                  : pick < 10u ? MIYURA_COLLIDER_ELLIPSOID
                                  : pick < 11u ? MIYURA_COLLIDER_OBB
                                               : MIYURA_COLLIDER_HALF_SPACE_PLANE;
            MiyuraColliderDesc d = default_capsule_collider(-1, 1u, 0.0f, 0.0f, 0.0f, 0.0f, 0.1f, 0.0f, g.range(0.005f, 0.08f));
            d.kind = kind;
            d.flags = (g.one_in(2u) ? MIYURA_COLL_FLAG_SWEPT_CCD : 0u) | (g.one_in(3u) ? MIYURA_COLL_FLAG_NEAR_BARRIER : 0u);
            d.barrier_width = g.range(0.0f, 0.03f);
            d.barrier_stiffness = 0.5f;
            d.radii[1] = g.range(0.005f, 0.08f);
            d.radii[2] = d.radii[0];
            d.surface_friction = g.range(0.0f, 1.0f);
            const V3 at = g.cube(0.25f);
            d.p0[0] = at.x;
            d.p0[1] = at.y - 0.2f;
            d.p0[2] = at.z;
            if (kind == MIYURA_COLLIDER_OBB) d.p1[0] = d.p1[1] = d.p1[2] = 0.05f;
            if (kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) d.p1[1] = 1.0f;
            mb.colliders.push_back(d);
        }
        for (uint32_t k = 0; k < colliders; ++k) {
            MiyuraColliderOverride o{};
            o.struct_size = sizeof o;
            o.collider_index = k;
            auto random_rule = [&](uint32_t extra) {
                o.flags = extra | (g.below(16u) & (g.one_in(4u) ? 0xFu : 0xBu));
                o.radius_scale = g.range(0.3f, 1.0f);
                o.node_exclude_mask = g.next() & g.next();
                o.min_node_index = g.below(3u);
                ov.push_back(o);
            };
            if (g.one_in(6u)) random_rule(0u);
            for (uint32_t c = 0; c < C; ++c)
                if (k % 3u == 0u && g.one_in(5u)) {
                    o.column = c;
                    random_rule(MIYURA_COLL_OVR_COLUMN);
                }
            o.column = 0u;
        }
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        sd.collider_overrides = ov.empty() ? nullptr : ov.data();
        sd.collider_override_count = static_cast<uint32_t>(ov.size());

        const uint32_t c = mb.add_hanging_chain(kNodes, 0.02f);
        mb.chains[c].flags |= MIYURA_CHAIN_FLAG_SHEET_GUARD | (g.one_in(2u) ? MIYURA_CHAIN_FLAG_GUARD_FACING : 0u) |
                              (g.one_in(2u) ? MIYURA_CHAIN_FLAG_RELATIVE_CONTACT : 0u);
        mb.chains[c].sheet_guard_mask = 1u;
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    }
    Scene(const Scene&) = delete;
    Scene& operator=(const Scene&) = delete;
    ~Scene() { miyura_destroy(inst); }
};

// ---- The loops of the collision pass as they were before culling ----

struct Rule {
    bool skip = false;
    float r_scale = 1.0f;
};

Rule column_rule(const Model& m, const SheetParam& sh, const SheetActiveColliders& act, uint32_t ai, const SheetParticleParam& pp) {
    Rule out;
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

void plain_collisions(const Model& m, const StateView& S, const SheetActiveColliders& act, const StepRuntimeOpts& opts) {
    const SheetParam& sh = m.sheets[0];
    MiyuraFrameStats& ss = S.sheet_stats[0];
    V3* p = S.sheet_p;
    V3* p_start = S.sheet_p_sub_start;
    const SheetParticleParam* pp = m.sheet_particles.data();
    const bool rel = (sh.flags & MIYURA_SHEET_FLAG_RELATIVE_CONTACT) != 0u;
    auto residual = [&](float pen) {
        if (opts.diag_residuals && pen > ss.max_residual[1]) {
            ss.max_residual[1] = pen;
            ss.residual_mask |= (1u << 1);
        }
    };
    auto rows_out = [&](uint32_t ai, uint32_t row) {
        return row < act.min_row[ai] || (row < 64u && ((act.exclude_mask[ai] & (1ULL << row)) != 0ULL));
    };
    auto touch = [&](uint32_t k) {
        S.sheet_contact_flags[k] |= static_cast<uint8_t>(MIYURA_SHEET_DBG_PARTICLE_COLLIDER_CONTACT);
        S.sheet_coll_hit[k] = 1u;
    };
    if (act.count == 0u) return;
    for (uint32_t k = 0; k < sh.particle_count; ++k) {
        if (pp[k].inv_mass == 0.0f) continue;
        ContactSet4 cset{};
        for (uint32_t ai = 0; ai < act.count; ++ai) {
            float r_scale = act.rscale[ai];
            if (act.col_count[ai] != 0u) {
                const Rule rule = column_rule(m, sh, act, ai, pp[k]);
                if (rule.skip) continue;
                r_scale = rule.r_scale;
            } else if (rows_out(ai, static_cast<uint32_t>(pp[k].grid_row) / sh.row_stride)) {
                continue;
            }
            const uint32_t ck = act.idx[ai];
            ColliderParam cp = m.colliders[ck];
            if ((sh.flags & MIYURA_SHEET_FLAG_SWEPT_CCD) == 0u) cp.flags &= ~MIYURA_COLL_FLAG_SWEPT_CCD;
            if (act.is_cap[ai]) {
                const V3 lo{min_f(p_start[k].x, p[k].x), min_f(p_start[k].y, p[k].y), min_f(p_start[k].z, p[k].z)};
                const V3 hi{max_f(p_start[k].x, p[k].x), max_f(p_start[k].y, p[k].y), max_f(p_start[k].z, p[k].z)};
                if (!aabb_overlap_v3(lo, hi, act.cmin[ai], act.cmax[ai])) continue;
            }
            uint32_t hp = 0u, hs = 0u, hb = 0u;
            float pen = 0.0f;
            const bool hit = resolve_point_collider(cp, S.coll_sub_a0[ck], S.coll_sub_b0[ck], S.coll_sub_a1[ck], S.coll_sub_b1[ck],
                                                    S.coll_sub_m1[ck], r_scale, sh.thickness, p_start[k], &p[k], nullptr,
                                                    v3_zero(), false, &cset, &hp, &hs, &hb, &pen);
            ss.hit_counts[MIYURA_HIT_COLLIDER_POINT] += hp;
            ss.hit_counts[MIYURA_HIT_COLLIDER_SWEPT] += hs;
            ss.hit_counts[MIYURA_HIT_BARRIER] += hb;
            if (hit) {
                ss.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
                touch(k);
                const float fr = max_f(cp.surface_friction, sh.surface_friction);
                if (fr > S.sheet_coll_fric[k]) S.sheet_coll_fric[k] = fr;
                if (cset.count > 0u) S.sheet_coll_norm[k] = cset.planes[cset.count - 1u].normal;
                if (rel) {
                    S.sheet_coll_vel[k] = collider_surface_velocity(S, ck, sub(p[k], mul(sh.thickness, S.sheet_coll_norm[k])),
                                                                    opts.surface);
                }
                residual(pen);
            }
        }
        if (cset.count >= 2u) p[k] = project_halfspaces_dykstra4(p[k], cset);
    }
    for (uint32_t ai = 0; ai < act.count; ++ai) {
        if (!act.is_cap[ai]) continue;
        const uint32_t ck = act.idx[ai];
        const ColliderParam& cp = m.colliders[ck];
        const bool swept = act.swept[ai] != 0u;
        const float fr = max_f(cp.surface_friction, sh.surface_friction);
        for (uint32_t e = 0; e < sh.warp_constraint_count; ++e) {
            const uint32_t u = m.sheet_constraints[e].a, v = m.sheet_constraints[e].b;
            float r_scale = act.rscale[ai];
            if (act.col_count[ai] != 0u) {
                const Rule ru = column_rule(m, sh, act, ai, pp[u]), rv = column_rule(m, sh, act, ai, pp[v]);
                if (ru.skip || rv.skip) continue;
                r_scale = min_f(ru.r_scale, rv.r_scale);
            } else if (rows_out(ai, static_cast<uint32_t>(pp[v].grid_row) / sh.row_stride)) {
                continue;
            }
            V3 n{};
            float pen = 0.0f;
            if (!resolve_warp_edge_capsule_ccd(cp, S.coll_sub_a0[ck], S.coll_sub_b0[ck], S.coll_sub_a1[ck], S.coll_sub_b1[ck],
                                               S.coll_sub_m1[ck], r_scale, sh.thickness, swept, act.cmin[ai], act.cmax[ai],
                                               p_start[u], p_start[v], &p[u], &p[v], pp[u].inv_mass, pp[v].inv_mass, &n, &pen)) {
                continue;
            }
            ss.hit_counts[swept ? MIYURA_HIT_COLLIDER_SWEPT : MIYURA_HIT_COLLIDER_POINT] += 1u;
            ss.saturation_mask |= MIYURA_SAT_COLLIDER_HIT;
            if (rel) {
                float at_edge = 0.0f, at_axis = 0.0f;
                const V3 b1 = (cp.kind == MIYURA_COLLIDER_SPHERE) ? S.coll_sub_a1[ck] : S.coll_sub_b1[ck];
                closest_points_segment_segment(p[u], p[v], S.coll_sub_a1[ck], b1, &at_edge, &at_axis);
                const V3 x_c = sub(lerp_v3(p[u], p[v], at_edge), mul(sh.thickness, n));
                S.sheet_coll_vel[u] = S.sheet_coll_vel[v] = collider_surface_velocity(S, ck, x_c, opts.surface);
            }
            for (const uint32_t w : {u, v}) {
                if (!(pp[w].inv_mass > 0.0f)) continue;
                touch(w);
                if (fr > S.sheet_coll_fric[w]) S.sheet_coll_fric[w] = fr;
                S.sheet_coll_norm[w] = n;
            }
            residual(pen);
        }
    }
}

template <class T>
void append(std::vector<uint8_t>& out, const T* a, size_t n) {
    const uint8_t* b = reinterpret_cast<const uint8_t*>(a);
    out.insert(out.end(), b, b + n * sizeof(T));
}

std::vector<uint8_t> whole_state(const MiyuraInstance* inst) {
    std::vector<uint8_t> out;
    const StateView S = make_state_view(inst->layout, inst->block);
    const size_t P = inst->model.total_sheet_particles;
    append(out, S.sheet_p, P);
    append(out, S.sheet_coll_norm, P);
    append(out, S.sheet_coll_fric, P);
    append(out, S.sheet_coll_hit, P);
    append(out, S.sheet_coll_vel, P);
    append(out, S.sheet_contact_flags, P);
    append(out, S.sheet_stats, 1u);
    return out;
}

// Sheet particles around the rest shape, colliders moving through it.
void scatter(Rng& g, const Model& m, const StateView& S) {
    const float noise = g.one_in(3u) ? 0.0f : g.range(0.0f, 0.03f);
    const float motion = g.one_in(3u) ? 0.0f : g.range(0.0f, 0.15f);
    for (uint32_t k = 0; k < m.total_sheet_particles; ++k) {
        const V3 p = add(m.sheet_particles[k].rest_local_pos, g.cube(noise));
        S.sheet_p[k] = p;
        S.sheet_p_prev[k] = add(p, g.cube(0.01f));
        S.sheet_p_sub_start[k] = add(p, g.cube(g.one_in(20u) ? 0.4f : motion));
        S.sheet_carry[k] = g.cube(0.01f);
        S.sheet_coll_norm[k] = V3{0.0f, 1.0f, 0.0f};
        S.sheet_coll_vel[k] = v3_zero();
        S.sheet_coll_fric[k] = 0.0f;
        S.sheet_coll_hit[k] = 0u;
        S.sheet_contact_flags[k] = 0u;
    }
    std::memset(S.sheet_lambda, 0, m.total_sheet_constraints * sizeof(float));
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        V3 a{}, b{};
        const V3 mid = add(m.sheet_particles[g.below(m.total_sheet_particles)].rest_local_pos, g.cube(0.12f));
        const V3 half = g.one_in(10u) ? v3_zero() : g.cube(0.15f);
        a = sub(mid, half);
        b = add(mid, half);
        if (m.colliders[k].kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
            a = V3{0.0f, g.range(-1.0f, -0.1f), 0.0f};
            b = V3{0.0f, 1.0f, 0.0f};
        }
        S.coll_sub_a1[k] = a;
        S.coll_sub_b1[k] = b;
        const V3 da = g.cube(motion), db = g.cube(motion);
        S.coll_sub_a0[k] = add(a, da);
        S.coll_sub_b0[k] = add(b, db);
        S.coll_sub_m1[k] = m4_identity();
    }
}

// ---- The chain guard as it was before culling: every triangle for every node, whole-sheet box from the particles ----
// Without MIYURA_SHEET_FLAG_MOVING_BODY, which no scene here sets.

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

V3 sheet_surface_velocity(const Model& m, const StateView& S, const SheetParam& sh, const SheetTriangleParam& tri,
                          const float w[3], float inv_h) {
    const uint32_t v[3] = {tri.a, tri.b, tri.c};
    V3 out = v3_zero();
    for (int j = 0; j < 3; ++j) {
        const uint32_t k = sh.first_particle + v[j];
        const SheetParticleParam& pp = m.sheet_particles[k];
        const V3 moved = (pp.inv_mass == 0.0f) ? sub(S.sheet_p[k], sheet_attach_point(m, sh, pp, S.root_sub0))
                                               : add(sub(S.sheet_p[k], S.sheet_p_prev[k]), S.sheet_carry[k]);
        out = add(out, mul(w[j] * inv_h, moved));
    }
    return out;
}

void plain_guard(const Model& m, const StateView& S, const StepRuntimeOpts& opts, ChainContacts& contacts) {
    const ChainParam& ch = m.chains[0];
    const uint32_t b = ch.first_node;
    MiyuraFrameStats& cs = S.chain_stats[0];
    const SheetParam& sh = m.sheets[0];
    const V3* sp = S.sheet_p + sh.first_particle;
    const bool is_closed = (sh.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING);

    V3 smin = sp[0], smax = sp[0];
    for (uint32_t k = 1u; k < sh.particle_count; ++k) {
        smin.x = min_f(smin.x, sp[k].x);
        smin.y = min_f(smin.y, sp[k].y);
        smin.z = min_f(smin.z, sp[k].z);
        smax.x = max_f(smax.x, sp[k].x);
        smax.y = max_f(smax.y, sp[k].y);
        smax.z = max_f(smax.z, sp[k].z);
    }

    for (uint32_t i = 1u; i < ch.node_count; ++i) {
        const NodeParam& nd = m.node(0u, i);
        if (nd.flags & MIYURA_NODE_FLAG_PINNED) continue;
        if ((ch.node_exclude_global_mask & (1ULL << i)) != 0ULL) continue;

        const V3 pn = S.p[b + i];
        const float margin = sh.thickness + nd.radius;
        const float pad = margin + 0.05f;
        if (pn.x < (smin.x - pad) || pn.x > (smax.x + pad) || pn.y < (smin.y - pad) || pn.y > (smax.y + pad) ||
            pn.z < (smin.z - pad) || pn.z > (smax.z + pad)) {
            continue;
        }

        float best_d2 = 1.0e30f;
        V3 best_q = v3_zero();
        V3 best_n = V3{0.0f, 1.0f, 0.0f};
        uint32_t best_t = 0u;
        bool found = false;

        for (uint32_t t = 0; t < sh.triangle_count; ++t) {
            const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + t];
            const V3 ta = sp[tri.a], tb = sp[tri.b], tc = sp[tri.c];
            const V3 q = closest_point_on_triangle(pn, ta, tb, tc);
            const float d2 = len2(sub(pn, q));
            if (d2 < best_d2) {
                const V3 raw_n = mul(sh.normal_sign, cross(sub(tb, ta), sub(tc, ta)));
                const float nl = sqrt_f32(len2(raw_n));
                if (nl > miyura::k::TAU_MIN) {
                    best_d2 = d2;
                    best_q = q;
                    best_n = mul(1.0f / nl, raw_n);
                    best_t = t;
                    found = true;
                }
            }
        }
        if (!found) continue;

        float side = 1.0f;
        if (!is_closed && dot(sub(S.p_prev[b + i], best_q), best_n) < 0.0f) side = -1.0f;
        const V3 n_side = mul(side, best_n);
        const float d_signed = dot(sub(pn, best_q), n_side);
        const bool inside_slab = is_closed ? (d_signed < margin) : (d_signed < margin && d_signed > -(margin + 0.05f));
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
            if (opts.diag_residuals && pen > cs.max_residual[4]) {
                cs.max_residual[4] = pen;
                cs.residual_mask |= (1u << 4);
            }
        }
    }
}

// Random chain nodes around the sheet as it is now, guarded by the product and by the copy above. The product uses
// whatever boxes the state holds. Adds the hits; false if a bit differs.
bool guard_matches(Rng& g, const MiyuraInstance* inst, uint64_t& hits) {
    const Model& m = inst->model;
    const StateView S = make_state_view(inst->layout, inst->block);
    const SheetParam& sh = m.sheets[0];
    V3 p[kNodes], prev[kNodes];
    for (uint32_t i = 0; i < kNodes; ++i) {
        const V3 v = S.sheet_p[g.below(sh.particle_count)];
        // beside a vertex along z (equal distances to its triangles on a flat sheet), next to the sheet, or well away
        p[i] = g.one_in(3u) ? add(v, V3{0.0f, 0.0f, g.range(-0.02f, 0.02f)})
                            : add(v, g.cube(g.one_in(5u) ? 0.4f : 0.03f));
        prev[i] = add(p[i], g.cube(0.02f));
    }
    StepRuntimeOpts opts{};
    opts.diag_residuals = true;
    opts.surface.inv_h = 120.0f;

    std::vector<uint8_t> result[2];
    const uint32_t first = m.chains[0].first_node;
    for (int plain = 0; plain < 2; ++plain) {
        for (uint32_t i = 0; i < kNodes; ++i) {
            S.p[first + i] = p[i];
            S.p_prev[first + i] = prev[i];
        }
        std::memset(S.chain_stats, 0, sizeof(MiyuraFrameStats));
        ChainContacts contacts{};
        if (plain) {
            plain_guard(m, S, opts, contacts);
        } else {
            apply_sheet_guard_to_chain(m, S, 0u, opts, contacts);
        }
        append(result[plain], S.p + first, kNodes);
        append(result[plain], S.p_prev + first, kNodes);
        append(result[plain], &contacts, 1u);
        append(result[plain], S.chain_stats, 1u);
    }
    hits += S.chain_stats[0].hit_counts[MIYURA_HIT_SHEET_GUARD];
    return result[0] == result[1];
}

}  // namespace

TEST(culled_collisions_give_the_bits_of_the_plain_loops) {
    Rng g{0x1234567u};
    uint64_t hits = 0u;
    for (uint32_t trial = 0; trial < 600u; ++trial) {
        Scene sc(g, trial % 20u == 0u ? 90u : 1u + g.below(14u));  // past 64 colliders the block masks end
        if (!sc.inst) return;
        const Model& m = sc.inst->model;
        const StateView S = make_state_view(sc.inst->layout, sc.inst->block);
        StepRuntimeOpts opts{};
        opts.diag_residuals = true;
        opts.surface.inv_h = 120.0f;
        opts.surface.moving = true;

        std::vector<uint8_t> result[2];
        const Rng start = g;
        for (int plain = 0; plain < 2; ++plain) {
            g = start;
            scatter(g, m, S);
            std::memset(S.sheet_stats, 0, sizeof(MiyuraFrameStats));
            SheetActiveColliders act;
            const uint8_t none[MIYURA_MAX_COLLIDERS] = {};
            gather_sheet_active_colliders(m, S, 0u, none, act);
            for (uint32_t it = 0; it < 4u; ++it) {
                project_sheet_constraints(m, S, 0u, 14400.0f);
                if (plain) {
                    plain_collisions(m, S, act, opts);
                } else {
                    resolve_sheet_collisions(m, S, 0u, act, opts);
                }
            }
            result[plain] = whole_state(sc.inst);
        }
        for (uint32_t h : {static_cast<uint32_t>(MIYURA_HIT_COLLIDER_POINT), static_cast<uint32_t>(MIYURA_HIT_COLLIDER_SWEPT),
                           static_cast<uint32_t>(MIYURA_HIT_BARRIER)}) {
            hits += S.sheet_stats[0].hit_counts[h];
        }
        const bool same = result[0] == result[1];
        CHECK(same);
        if (!same) {
            std::printf("  trial %u differs\n", trial);
            return;
        }
    }
    CHECK(hits > 1000u);
}

// Scattered sheets, far from anything a step would leave: crumpled, with collapsed and sliver triangles.
TEST(culled_guard_gives_the_bits_of_the_full_search) {
    Rng g{0x7654321u};
    uint64_t hits = 0u;
    for (uint32_t trial = 0; trial < 1500u; ++trial) {
        Scene sc(g, 0u);
        if (!sc.inst) return;
        const Model& m = sc.inst->model;
        const StateView S = make_state_view(sc.inst->layout, sc.inst->block);
        const SheetParam& sh = m.sheets[0];
        scatter(g, m, S);
        for (uint32_t k = g.below(4u); k > 0u; --k) {
            const uint32_t i = g.below(sh.particle_count - 1u);
            S.sheet_p[i] = g.one_in(2u) ? S.sheet_p[i + 1u] : add(S.sheet_p[i + 1u], g.cube(1.0e-5f));
        }
        update_sheet_guard_blocks(m, S, 0u);
        const bool same = guard_matches(g, sc.inst, hits);
        CHECK(same);
        if (!same) {
            std::printf("  trial %u differs\n", trial);
            return;
        }
    }
    CHECK(hits > 1000u);
}

// The boxes as the product makes them: a moving sheet stepped through the public API, never rebuilt here.
TEST(the_boxes_a_step_leaves_fit_the_sheet) {
    Rng g{0x2468aceu};
    uint64_t hits = 0u;
    for (uint32_t trial = 0; trial < 200u; ++trial) {
        Scene sc(g, g.below(6u));
        if (!sc.inst) return;
        OutputBuffer ob(kNodes);
        for (uint32_t f = 0; f < 12u; ++f) {
            FrameBuilder fb(1u, 0u);
            const float t = static_cast<float>(f);
            fb.roots[0] = mat_rot_z(0.08 * f, 0.03f * t, 0.01f * t, -0.02f * t);
            fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
            fb.in.frame_index = f;
            fb.finalize();
            CHECK_EQ(miyura_step(sc.inst, &fb.in, &ob.out), MIYURA_OK);
            if (f == 0u) continue;  // a reset frame runs no substep: no boxes yet, and no guard that would read them
            const bool same = guard_matches(g, sc.inst, hits);
            CHECK(same);
            if (!same) {
                std::printf("  trial %u frame %u differs\n", trial, f);
                return;
            }
        }
    }
    CHECK(hits > 1000u);
}

TFW_MAIN()
