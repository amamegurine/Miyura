// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "build/build_internal.h"
#include "build/experiment.h"
#include "fit/fit.h"

namespace miyura_rig {

namespace {

bool is_cloth_kind(uint32_t k) {
    return k == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING || k == MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET;
}

bool fail(Error& e, uint32_t code, uint32_t kind, int32_t chain = -1) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    e.chain_index = chain;
    return false;
}

struct SlotTable {
    std::vector<uint32_t> bones;
    std::vector<int32_t> of_bone;
    std::vector<M4> off;          // per slot (identity unless has_off)
    std::vector<uint8_t> has_off;
    int32_t get(uint32_t bone) {
        if (of_bone[bone] < 0) {
            of_bone[bone] = static_cast<int32_t>(bones.size());
            bones.push_back(bone);
            off.emplace_back();
            has_off.push_back(0u);
        }
        return of_bone[bone];
    }
    // A slot of its own: bone matrix times a fixed offset (bone MIYURA_RIG_BONE_NONE: the offset alone, static).
    int32_t add_offset(uint32_t bone, const M4& o) {
        bones.push_back(bone);
        off.push_back(o);
        has_off.push_back(1u);
        return static_cast<int32_t>(bones.size() - 1);
    }
};

bool rot_is_identity(const M4& a) {
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k)
            if (std::fabs(a.m[4 * r + k] - (r == k ? 1.0 : 0.0)) > 1e-9) return false;
    return true;
}

void put(float d[3], const V3& v) {
    d[0] = static_cast<float>(v.x);
    d[1] = static_cast<float>(v.y);
    d[2] = static_cast<float>(v.z);
}

constexpr double kOrnamentLength = 0.25;  // metres, along the chain
// Hair cross-section clamp. Tried 20 to 48 mm for the upper limit on four models, five runs each: below 28 mm long hair
// sinks into the sleeves more, above 30 mm the rest push-out moves strands and they stay inside the body. The lower limit
// (4 to 12 mm) makes no difference.
constexpr double kSectionMin = 0.008, kSectionMax = 0.028;

// Dominant bone of every skin vertex (weight >= 0.25, else none).
std::vector<uint32_t> dominant_bones(const SkinData& skin) {
    std::vector<uint32_t> dom(skin.vertex_count, kNoBone);
    for (uint32_t v = 0; v < skin.vertex_count; ++v) {
        float best = 0.25f;
        for (uint32_t k = skin.offsets[v]; k < skin.offsets[v + 1]; ++k)
            if (skin.weights[k] >= best) {
                best = skin.weights[k];
                dom[v] = skin.bones[k];
            }
    }
    return dom;
}

// Skin cross-section of a strand from the vertices whose dominant bone is in the chain, against the chain's rest
// polyline: per node, the q75 distance to the axis of the vertices nearest to the segments either side of it; a node
// with fewer than 8 such vertices takes the q75 over the whole strand (all 0 = fewer than 8 vertices in all).
std::vector<double> skin_section(const SkinData& skin, const std::vector<uint32_t>& dom, const ChainTopo& c,
                                 const std::vector<V3>& pos, std::vector<uint8_t>& mark) {
    std::vector<double> out(pos.size(), 0.0);
    if (pos.size() < 2) return out;
    for (uint32_t b : c.bones) mark[b] = 1;
    const size_t nseg = pos.size() - 1;
    std::vector<std::vector<double>> per(nseg);
    std::vector<double> all;
    for (uint32_t v = 0; v < skin.vertex_count; ++v) {
        if (dom[v] == kNoBone || !mark[dom[v]]) continue;
        const V3 p = v3(skin.pos[3 * static_cast<size_t>(v)], skin.pos[3 * static_cast<size_t>(v) + 1],
                        skin.pos[3 * static_cast<size_t>(v) + 2]);
        double best = 1.0e30;
        size_t bi = 0;
        for (size_t i = 1; i < pos.size(); ++i) {
            const V3 ab = pos[i] - pos[i - 1];
            const double l2 = dot3(ab, ab);
            const double t = l2 > 1.0e-18 ? clamp_d(dot3(p - pos[i - 1], ab) / l2, 0.0, 1.0) : 0.0;
            const double d = len3(p - (pos[i - 1] + t * ab));
            if (d < best) {
                best = d;
                bi = i - 1;
            }
        }
        per[bi].push_back(best);
        all.push_back(best);
    }
    for (uint32_t b : c.bones) mark[b] = 0;
    auto q75 = [](std::vector<double>& d) {
        std::sort(d.begin(), d.end());
        return d[static_cast<size_t>(0.75 * static_cast<double>(d.size() - 1))];
    };
    if (all.size() < 8) return out;
    const double whole = q75(all);
    for (size_t n = 0; n < pos.size(); ++n) {
        std::vector<double> d;
        if (n > 0) d.insert(d.end(), per[n - 1].begin(), per[n - 1].end());
        if (n < nseg) d.insert(d.end(), per[n].begin(), per[n].end());
        out[n] = d.size() >= 8 ? q75(d) : whole;
    }
    return out;
}

// Shortest rotation taking unit a onto unit b (row-major, no translation); identity when they already agree.
M4 rot_between(const V3& a, const V3& b) {
    M4 r;
    const V3 k = cross3(a, b);
    const double s = len3(k), c = dot3(a, b);
    if (s < 1e-12) return r;  // parallel (push-out never flips a segment)
    const V3 u = (1.0 / s) * k;
    const double t = 1.0 - c;
    const double x = u.x, y = u.y, z = u.z;
    const double m[9] = {c + t * x * x,     t * x * y - s * z, t * x * z + s * y,
                         t * x * y + s * z, c + t * y * y,     t * y * z - s * x,
                         t * x * z - s * y, t * y * z + s * x, c + t * z * z};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) r.m[4 * i + j] = m[3 * i + j];
    return r;
}

}  // namespace

bool build_model(const ModelInputs& in, std::vector<ChainTopo>& chains, BuiltModel& m, Error& err) {
    const Skeleton& sk = *in.sk;
    const BodyFrame& fr = *in.fr;
    const PresetSet& ps = *in.presets;
    const size_t nbones = sk.bones.size();
    m = BuiltModel();
    m.build_flags = in.flags;
    m.gravity_dir = (-1.0) * in.up;
    const double H = fr.valid ? fr.H : 1.7;

    // ---- colliders and transform slots
    m.colliders = *in.colliders;
    m.input_colliders = *in.colliders;
    if (m.colliders.size() > MIYURA_MAX_COLLIDERS) return fail(err, CODE_LIMIT_EXCEEDED, OBJ_COLLIDER);
    SlotTable cslots;
    cslots.of_bone.assign(nbones, -1);
    std::vector<M4> to_slot(m.colliders.size());  // native primitive frame -> its slot frame (or world without a slot)
    for (size_t i = 0; i < m.colliders.size(); ++i) {
        Collider& c = m.colliders[i];
        const bool world = c.prim_id != 0u && c.bone_a < 0;
        if (!world && (c.bone_a < 0 || static_cast<size_t>(c.bone_a) >= nbones)) return fail(err, CODE_BAD_BONE_INDEX, OBJ_COLLIDER);
        if (c.kind == Collider::kAutoKind) {
            c.slot = cslots.get(static_cast<uint32_t>(c.bone_a));
            continue;
        }
        // primitive frame relative to the bone's rest (world: the world frame); a box is axis-aligned in its slot frame,
        // so a turned one gets a slot of its own
        const M4 rel = world ? c.frame : m4_mul(m4_rigid_inv(bone_rest(sk, static_cast<uint32_t>(c.bone_a))), c.frame);
        const bool own = c.kind == MIYURA_COLLIDER_OBB && !rot_is_identity(rel);
        if (world) {
            if (own) {
                c.slot = cslots.add_offset(MIYURA_RIG_BONE_NONE, rel);
                to_slot[i] = M4();
            } else {
                c.slot = -1;
                to_slot[i] = rel;
            }
        } else {
            if (own) {
                c.slot = cslots.add_offset(static_cast<uint32_t>(c.bone_a), rel);
                to_slot[i] = M4();
            } else {
                c.slot = cslots.get(static_cast<uint32_t>(c.bone_a));
                to_slot[i] = rel;
            }
        }
    }
    m.collider_slot_bone = cslots.bones;
    for (uint8_t h : cslots.has_off)
        if (h) {
            m.collider_slot_has_off = cslots.has_off;
            m.collider_slot_off.assign(cslots.off.size() * 16u, 0.0f);
            for (size_t s = 0; s < cslots.off.size(); ++s)
                for (int e = 0; e < 16; ++e) m.collider_slot_off[s * 16u + static_cast<size_t>(e)] = static_cast<float>(cslots.off[s].m[e]);
            break;
        }
    for (size_t i = 0; i < m.colliders.size(); ++i) {
        const Collider& c = m.colliders[i];
        if (c.kind != Collider::kAutoKind) {  // native primitive
            const M4& G = to_slot[i];
            MiyuraColliderDesc d{};
            d.struct_size = sizeof(MiyuraColliderDesc);
            d.kind = c.kind;
            d.flags = c.core_flags;
            d.layer_mask = c.zone;
            d.transform_slot = c.slot;
            put(d.p0, m4_point(G, c.p0));
            switch (c.kind) {
                case MIYURA_COLLIDER_SPHERE:
                    d.radii[0] = d.radii[1] = d.radii[2] = static_cast<float>(c.radii.x);
                    break;
                case MIYURA_COLLIDER_CAPSULE:
                    put(d.p1, m4_point(G, c.p1));
                    d.radii[0] = d.radii[1] = d.radii[2] = static_cast<float>(c.radii.x);
                    break;
                case MIYURA_COLLIDER_TAPERED_CAPSULE:
                    put(d.p1, m4_point(G, c.p1));
                    d.radii[0] = static_cast<float>(c.radii.x);
                    d.radii[1] = static_cast<float>(c.radii.y);
                    break;
                case MIYURA_COLLIDER_OBB:
                    put(d.p1, c.radii);  // half extents; no rounding pad
                    break;
                default:
                    put(d.p1, m4_dir(G, c.p1));
                    break;
            }
            d.surface_friction = c.friction;
            d.barrier_width = c.barrier_w;
            d.barrier_stiffness = c.barrier_k;
            d.one_sided_margin = c.one_sided;
            m.core_colliders.push_back(d);
            continue;
        }
        const M4 Mi = m4_rigid_inv(bone_rest(sk, static_cast<uint32_t>(c.bone_a)));
        const V3 a = m4_point(Mi, c.a), b = m4_point(Mi, c.b);
        MiyuraColliderDesc d{};
        d.struct_size = sizeof(MiyuraColliderDesc);
        const bool sphere = len3(c.b - c.a) < 1.0e-4;
        d.kind = sphere ? MIYURA_COLLIDER_SPHERE : MIYURA_COLLIDER_CAPSULE;
        d.flags = c.core_flags;
        d.layer_mask = c.zone;
        d.transform_slot = c.slot;
        d.p0[0] = static_cast<float>(a.x);
        d.p0[1] = static_cast<float>(a.y);
        d.p0[2] = static_cast<float>(a.z);
        d.p1[0] = static_cast<float>(b.x);
        d.p1[1] = static_cast<float>(b.y);
        d.p1[2] = static_cast<float>(b.z);
        d.radii[0] = static_cast<float>(c.effective);
        d.radii[1] = d.radii[0];
        d.radii[2] = d.radii[0];
        d.surface_friction = 0.2f;
        m.core_colliders.push_back(d);
    }

    // ---- reset previous grouping results
    SlotTable rslots;
    rslots.of_bone.assign(nbones, -1);
    for (ChainTopo& c : chains) {
        c.sheet_index = -1;
        c.sheet_column = -1;
        c.flags &= ~MIYURA_RIG_CHAIN_FLAG_IN_SHEET;
        if (c.skip_reason == MIYURA_RIG_SKIP_SHEET_MISMATCH) c.skip_reason = 0;
        c.effective_preset = -1;
        c.core_chain_index = -1;
        c.group_id = -1;
        c.group_column = -1;
        c.group_flags = 0;
        c.retreat_reason = MIYURA_RIG_RETREAT_NONE;
        c.build_warn = 0;
    }
    auto filter_of = [&](const ChainTopo& c) -> const ChainFilter* {
        if (in.filters == nullptr || in.filters->empty()) return nullptr;
        return find_chain_filter(*in.filters, sk.bones[c.bones[0]].name);
    };
    std::vector<int32_t> eff(chains.size(), -1);
    std::vector<uint32_t> cloth_chains;
    for (size_t i = 0; i < chains.size(); ++i) {
        const ChainTopo& c = chains[i];
        if (c.skip_reason != 0 || c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= ps.presets.size()) continue;
        eff[i] = c.preset_index;
        if (is_cloth_kind(ps.presets[static_cast<size_t>(c.preset_index)].solver_kind))
            cloth_chains.push_back(static_cast<uint32_t>(i));
    }

    // ---- sheet grouping (single linkage on root height, same bone count per sheet)
    std::vector<SheetGroup> groups;
    std::vector<uint8_t> in_sheet;
    group_sheet_chains(in, H, cloth_chains, chains, eff, groups, in_sheet);

    // ---- chain bodies
    const bool skin_ok = in.skin != nullptr && in.skin->valid;
    const std::vector<uint32_t> dom = skin_ok ? dominant_bones(*in.skin) : std::vector<uint32_t>();
    std::vector<uint8_t> mark(nbones, 0);
    // cloth that runs as chains takes along what its preset says differently from the built-in one
    std::vector<int32_t> own(chains.size(), -1);
    if (!in.v2_asset) {
        std::vector<std::pair<int32_t, int32_t>> made;  // (cloth preset, strip preset) of m.own_presets
        for (size_t ci = 0; ci < chains.size(); ++ci) {
            if (in_sheet[ci] || eff[ci] < 0 || chains[ci].skip_reason != MIYURA_RIG_SKIP_SHEET_MISMATCH) continue;
            const std::pair<int32_t, int32_t> key(chains[ci].preset_index, eff[ci]);
            size_t k = 0;
            while (k < made.size() && made[k] != key) ++k;
            if (k == made.size()) {
                Preset q;
                retreat_preset(ps.presets[static_cast<size_t>(key.first)], ps.presets[static_cast<size_t>(key.second)], q);
                m.own_presets.push_back(std::move(q));
                made.push_back(key);
            }
            own[ci] = static_cast<int32_t>(k);
        }
    }
    for (size_t ci = 0; ci < chains.size(); ++ci) {
        ChainTopo& c = chains[ci];
        if (in_sheet[ci]) continue;
        if (eff[ci] < 0 || (c.skip_reason != 0 && c.skip_reason != MIYURA_RIG_SKIP_SHEET_MISMATCH)) {
            ++m.skipped;
            continue;
        }
        if (m.bodies.size() >= MIYURA_MAX_CHAINS) {
            c.skip_reason = MIYURA_RIG_SKIP_USER;
            ++m.skipped;
            continue;
        }
        BuiltBody b;
        b.kind = MIYURA_BODY_KIND_CHAIN;
        b.preset_index = eff[ci];
        b.own_preset = own[ci];
        const Preset& p = body_preset(ps, m, b);
        b.solver_kind = p.solver_kind;
        b.src_chains = {static_cast<uint32_t>(ci)};
        std::vector<V3> pos;
        chain_node_positions(sk, c, pos);
        b.rows = static_cast<uint32_t>(pos.size());
        b.cols = 1;
        b.rest = pos;
        b.seg_len.assign(b.rows, 0.0);
        b.node_radius.assign(b.rows, 0.0);
        b.bone_of.assign(b.rows, -1);
        // hair strands: the node radius follows the strand's skin cross-section at the node (q75 distance to the axis,
        // 8..28 mm) instead of the preset curve, so the collision surface sits where the hair mesh is
        const bool hair = p.category == MIYURA_RIG_CATEGORY_HAIR;
        // a strip that feels the air and has no cloth beside it takes its width from the same measurement
        const bool aero = !in.v2_asset && p.solver_kind != MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY && (p.aero_drag > 0.0f || p.aero_lift > 0.0f);
        const StripNeighbours nb = strip_neighbours(chains, static_cast<uint32_t>(ci));
        const bool measure = hair || (aero && nb.left < 0 && nb.right < 0);
        std::vector<double> r_sec = c.skin_radius_fixed && c.skin_radius.size() == pos.size() ? c.skin_radius
                                    : skin_ok && measure ? skin_section(*in.skin, dom, c, pos, mark)
                                                         : std::vector<double>(pos.size(), 0.0);
        if (!c.skin_radius_fixed) c.skin_radius = r_sec;  // recorded for a compact asset
        for (uint32_t i = 0; i < b.rows; ++i) {
            if (i > 0) b.seg_len[i] = len3(pos[i] - pos[i - 1]);
            const double r_body = i < c.node_radius_override.size() ? c.node_radius_override[i] : 0.0;  // PMX bodies
            const double r_skin = hair && r_sec[i] > 0.0 ? clamp_d(r_sec[i], kSectionMin, kSectionMax) : 0.0;
            b.node_radius[i] = (r_body > 0.0   ? r_body
                                : r_skin > 0.0 ? r_skin
                                               : static_cast<double>(eval_curve(p.node_radius, node_t(i, b.rows)))) +
                               static_cast<double>(p.collision_margin_m);
            if (i < c.bones.size()) b.bone_of[i] = static_cast<int32_t>(c.bones[i]);
        }
        b.rest_clear = hair;
        if (aero) b.aero_scale = strip_aero_scale(sk, chains, static_cast<uint32_t>(ci), p, r_sec);
        b.ornament = !in.v2_asset && c.total_length <= kOrnamentLength &&
                     (p.category == MIYURA_RIG_CATEGORY_RIBBON || p.category == MIYURA_RIG_CATEGORY_ACCESSORY ||
                      p.category == MIYURA_RIG_CATEGORY_BREAST);
        const uint32_t anchor = c.anchor_bone >= 0 ? static_cast<uint32_t>(c.anchor_bone) : c.bones[0];
        b.root_slot = rslots.get(anchor);
        uint32_t mask = 0, gate = 0;
        body_mask(p, c, fr, pos, m.colliders, mask, gate);
        if (in.pmx_layers) mask |= c.pmx_allow << MIYURA_RIG_PMX_LAYER_SHIFT;  // PMX groups the root body lets through
        const ChainFilter* f = filter_of(c);
        if (f != nullptr && (f->flags & MIYURA_RIG_CHAIN_FILTER_LAYER_MASK)) {  // user mask replaces the zones and gate
            mask = f->layer_mask;
            gate = 0;
        }
        b.layer_mask = (c.collision_enabled && !m.colliders.empty()) ? mask : 0u;
        add_gate_overrides(m.colliders, b.layer_mask, gate, b);
        if (f != nullptr && (f->flags & MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE)) {
            const uint64_t keep = b.rows >= 64 ? ~0ULL : ((1ULL << b.rows) - 1ULL);
            add_exclude_overrides(m.colliders, b.layer_mask, f->exclude & keep, b);
        }
        c.effective_preset = eff[ci];
        c.core_chain_index = static_cast<int32_t>(m.bodies.size());
        m.bodies.push_back(std::move(b));
    }
    m.chain_count = static_cast<uint32_t>(m.bodies.size());

    // ---- sheet bodies
    for (size_t gi = 0; gi < groups.size(); ++gi) {
        const SheetGroup& g = groups[gi];
        const Preset& p = ps.presets[static_cast<size_t>(g.preset)];
        BuiltBody b;
        b.kind = MIYURA_BODY_KIND_SHEET;
        // a ring cut into per-limb pieces is simulated as open sheets
        b.solver_kind = g.ring ? p.solver_kind : MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET;
        b.preset_index = g.preset;
        b.ring_piece = g.ring_piece;
        b.src_chains = g.chains;
        b.cols = static_cast<uint32_t>(g.chains.size());
        b.rows = chains[g.chains[0]].cloth_rows();
        const size_t n = static_cast<size_t>(b.rows) * b.cols;
        b.rest.assign(n, V3());
        b.seg_len.assign(n, 0.0);
        // TODO: PMX mode keeps the cloth thickness here; body radii (node_radius_override) only reach ribbon chains.
        b.node_radius.assign(n, static_cast<double>(p.thickness_m));
        b.bone_of.assign(n, -1);
        for (uint32_t col = 0; col < b.cols; ++col) {
            const ChainTopo& c = chains[g.chains[col]];
            for (uint32_t r = 0; r < b.rows; ++r) {
                const bool tail = r >= c.bones.size();  // the cut weightless end: a node, no output bone
                const Bone& bb = sk.bones[tail ? static_cast<size_t>(c.tail_bone) : static_cast<size_t>(c.bones[r])];
                b.rest[static_cast<size_t>(r) * b.cols + col] = v3(bb.head[0], bb.head[1], bb.head[2]);
                b.bone_of[static_cast<size_t>(r) * b.cols + col] = tail ? -1 : static_cast<int32_t>(c.bones[r]);
            }
        }
        for (uint32_t r = 1; r < b.rows; ++r)
            for (uint32_t col = 0; col < b.cols; ++col) {
                const size_t idx = static_cast<size_t>(r) * b.cols + col;
                b.seg_len[idx] = len3(b.rest[idx] - b.rest[idx - b.cols]);
            }
        // Sheet root: the columns' common anchor, or with several anchors (a ring around both legs) their lowest common
        // ancestor, so the rest-shape directions follow the body and not one leg; the columns then follow their own
        // anchors through the per-column attach below (Core S3).
        auto col_anchor = [&](uint32_t col) -> uint32_t {
            const ChainTopo& c = chains[g.chains[col]];
            return c.anchor_bone >= 0 ? static_cast<uint32_t>(c.anchor_bone) : c.bones[0];
        };
        uint32_t anchor = col_anchor(0);
        for (uint32_t col = 1; col < b.cols; ++col) {
            const uint32_t other = col_anchor(col);
            if (other == anchor) continue;
            std::vector<uint8_t> up(sk.bones.size(), 0u);
            for (int32_t x = static_cast<int32_t>(other); x >= 0; x = sk.bones[static_cast<size_t>(x)].parent) up[static_cast<size_t>(x)] = 1u;
            int32_t x = static_cast<int32_t>(anchor);
            while (x >= 0 && up[static_cast<size_t>(x)] == 0u) x = sk.bones[static_cast<size_t>(x)].parent;
            if (x < 0) {  // no common ancestor: keep the first column's anchor
                continue;
            }
            anchor = static_cast<uint32_t>(x);
        }
        b.root_slot = rslots.get(anchor);
        // The switch and the layer mask act on the whole sheet. A column with collision off turns it off; the mask is
        // the AND of the columns that set one; columns that disagree are reported, node exclusion is not applied.
        bool coll_on = true;
        uint32_t sheet_mask = MIYURA_RIG_ZONE_LAYER_ALL;
        uint32_t pmx_allow = 0xFFFFu;
        bool any_filter = false, mixed = false;
        for (uint32_t col = 0; col < b.cols; ++col) {
            const ChainTopo& c = chains[g.chains[col]];
            coll_on = coll_on && c.collision_enabled;
            pmx_allow &= c.pmx_allow;
            const ChainFilter* f = filter_of(c);
            const bool has = f != nullptr && (f->flags & MIYURA_RIG_CHAIN_FILTER_LAYER_MASK);
            if (has) {
                if (any_filter && f->layer_mask != sheet_mask) mixed = true;
                sheet_mask = any_filter ? (sheet_mask & f->layer_mask) : f->layer_mask;
            }
            if (col > 0 && has != any_filter) mixed = true;
            any_filter = any_filter || has;
        }
        if (!any_filter && in.pmx_layers) sheet_mask |= pmx_allow << MIYURA_RIG_PMX_LAYER_SHIFT;
        b.layer_mask = (m.colliders.empty() || !coll_on) ? 0u : sheet_mask;
        for (uint32_t col = 0; col < b.cols; ++col) {
            ChainTopo& c = chains[g.chains[col]];
            const ChainFilter* f = filter_of(c);
            if (mixed) c.build_warn |= kWarnFilterMerged;
            if (f != nullptr && (f->flags & MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE) && f->exclude != 0) c.build_warn |= kWarnExcludeIgnored;
        }
        for (uint32_t col = 0; col < b.cols; ++col) {
            ChainTopo& c = chains[g.chains[col]];
            c.sheet_index = static_cast<int32_t>(gi);
            c.sheet_column = static_cast<int32_t>(col);
            c.flags |= MIYURA_RIG_CHAIN_FLAG_IN_SHEET;
            c.effective_preset = g.preset;
        }
        m.bodies.push_back(std::move(b));
    }
    m.sheet_count = static_cast<uint32_t>(groups.size());
    if (m.bodies.empty()) return fail(err, CODE_NO_CHAINS, OBJ_MODEL);

    // ---- active push-out (before the core descriptors are written, so rest poses and rest_local_pos agree)
    run_pushout(m.colliders, m, !in.v2_asset);

    // ---- gravity against the rest shape
    for (uint32_t bi = 0; bi < m.chain_count; ++bi) {
        BuiltBody& b = m.bodies[bi];
        b.gravity_share = gravity_share(body_preset(ps, m, b), b, m.gravity_dir);
    }

    // ---- core descriptors
    // MIYURA_CHAIN_FLAG_MOVING_BODY strand material, the same for every preset so far.
    constexpr float kChainStiffnessLength = 0.07f;  // m: the segment length a preset's stiffness_rate is meant for
    constexpr float kChainAirDamping = 2.0f;        // 1/s: what air takes out of a swing
    // Core rules this version turns on; a v2 asset keeps the ones it was written with.
    // TODO: MIYURA_CHAIN_FLAG_CONE_CUSHION belongs here, so that cone_limit_rad is the largest bend and its softness a cushion.
    // Off for now: the old pull back also holds dense chains (segments of 1 to 2 cm) still where they lie on the body. Without it
    // 42 of 786 skirt chains of 46 models keep swinging at rest, 1 with it. Settle those first.
    const uint32_t chain_rules =
        in.v2_asset ? 0u
                    : MIYURA_CHAIN_FLAG_RELATIVE_CONTACT | MIYURA_CHAIN_FLAG_STIFFNESS_CAP | MIYURA_CHAIN_FLAG_GUARD_FACING |
                          MIYURA_CHAIN_FLAG_MOVING_BODY;
    const uint32_t sheet_rules = in.v2_asset ? 0u : MIYURA_SHEET_FLAG_RELATIVE_CONTACT | MIYURA_SHEET_FLAG_MOVING_BODY;
    m.core_chains.resize(m.chain_count);
    m.core_nodes.resize(m.chain_count);
    for (uint32_t bi = 0; bi < m.chain_count; ++bi) {
        const BuiltBody& b = m.bodies[bi];
        const Preset& p = body_preset(ps, m, b);
        make_chain_desc(p, b, m.core_chains[bi], m.core_nodes[bi], sk, rslots.bones[static_cast<size_t>(b.root_slot)]);
        m.core_chains[bi].flags |= chain_rules;
        if (!in.v2_asset) {
            m.core_chains[bi].air_follow = chain_air_follow(p);
            m.core_chains[bi].stiffness_length = kChainStiffnessLength;
            m.core_chains[bi].air_damping = kChainAirDamping;
        }
        m.total_chain_nodes += b.rows;
    }
    m.core_sheets.resize(m.sheet_count);
    m.sheet_rest.resize(m.sheet_count);
    m.sheet_node_flags.resize(m.sheet_count);
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const BuiltBody& b = m.bodies[m.chain_count + s];
        const Preset& p = ps.presets[static_cast<size_t>(b.preset_index)];
        make_sheet_desc(p, b, m.core_sheets[s], m.sheet_rest[s], m.sheet_node_flags[s], sk,
                        rslots.bones[static_cast<size_t>(b.root_slot)], b.solver_kind == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
        m.core_sheets[s].flags |= sheet_rules;
        if (!in.v2_asset) {
            m.core_sheets[s].xpbd_iterations = sheet_iterations(p, b.rows);
            m.core_sheets[s].air_follow = sheet_air_follow(p);
        }
        m.total_sheet_nodes += b.rows * b.cols;
    }
    // ---- per-column kinematic attach (Core S3): a column whose anchor is not the sheet root follows its own anchor's
    // translation (orientation stays with the sheet root, so a turning leg does not wind the top row through it)
    m.sheet_col_attach.assign(m.sheet_count, {});
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const BuiltBody& b = m.bodies[m.chain_count + s];
        const uint32_t root_bone = rslots.bones[static_cast<size_t>(b.root_slot)];
        const M4 root_rest = bone_rest(sk, root_bone);
        std::vector<MiyuraSheetColumnAttach> v(b.cols);
        bool differs = false;
        for (uint32_t col = 0; col < b.cols; ++col) {
            const ChainTopo& c = chains[b.src_chains[col]];
            const uint32_t anchor = c.anchor_bone >= 0 ? static_cast<uint32_t>(c.anchor_bone) : c.bones[0];
            MiyuraSheetColumnAttach& a = v[col];
            a = MiyuraSheetColumnAttach{};
            a.struct_size = sizeof(MiyuraSheetColumnAttach);
            M4 y;
            for (int e = 0; e < 16; ++e) y.m[e] = (e % 5 == 0) ? 1.0 : 0.0;
            if (anchor == root_bone) {
                a.transform_slot = -1;
            } else {
                differs = true;
                a.transform_slot = rslots.get(anchor);
                y = m4_mul(m4_rigid_inv(bone_rest(sk, anchor)), root_rest);
            }
            for (int e = 0; e < 16; ++e) a.root_in_slot_rest[e] = static_cast<float>(y.m[e]);
            a.root_in_slot_rest[12] = a.root_in_slot_rest[13] = a.root_in_slot_rest[14] = 0.0f;
            a.root_in_slot_rest[15] = 1.0f;
        }
        if (differs && !sheet_experiment(kSheetNoColumnAttach)) m.sheet_col_attach[s] = std::move(v);
    }
    assign_sheet_guards(ps, chains, m, in.v2_asset);

    // ---- output rows (chains first, then sheets in row-major order)
    // A row without a parent row is written relative to the bone's own parent. That is the anchor except in PMX mode, where
    // the anchor is the body a joint ends at.
    auto parent_slot = [&](const ChainTopo& c) -> int32_t {
        const int32_t p = sk.bones[c.bones[0]].parent;
        return p >= 0 && c.anchor_bone >= 0 ? rslots.get(static_cast<uint32_t>(p)) : -1;
    };
    for (uint32_t bi = 0; bi < m.bodies.size(); ++bi) {
        const BuiltBody& b = m.bodies[bi];
        const uint32_t body_index = b.kind == MIYURA_BODY_KIND_CHAIN ? bi : bi - m.chain_count;
        const uint32_t first_row = static_cast<uint32_t>(m.out_rows.size());
        if (b.kind == MIYURA_BODY_KIND_CHAIN) {
            const ChainTopo& c = chains[b.src_chains[0]];
            for (uint32_t i = 0; i < c.bones.size(); ++i) {
                OutRow r;
                r.bone = c.bones[i];
                r.body_kind = MIYURA_BODY_KIND_CHAIN;
                r.body_index = body_index;
                r.node_index = i;
                r.parent_row = i > 0 ? static_cast<int32_t>(first_row + i - 1) : -1;
                r.anchor_slot = i == 0 ? parent_slot(c) : -1;
                m.out_rows.push_back(r);
            }
        } else {
            // Rows 0..rows-2 have a bone in every column; the last one may mix bones and tail nodes, and no row hangs from it.
            for (uint32_t r = 0; r < b.rows; ++r)
                for (uint32_t col = 0; col < b.cols; ++col) {
                    const ChainTopo& c = chains[b.src_chains[col]];
                    if (r >= c.bones.size()) continue;
                    OutRow o;
                    o.bone = c.bones[r];
                    o.body_kind = MIYURA_BODY_KIND_SHEET;
                    o.body_index = body_index;
                    o.node_index = r * b.cols + col;
                    o.parent_row = r > 0 ? static_cast<int32_t>(first_row + (r - 1) * b.cols + col) : -1;
                    o.anchor_slot = r == 0 ? parent_slot(c) : -1;
                    m.out_rows.push_back(o);
                }
        }
    }
    // X5 reference bones: the chain's own, else the suggestion when its preset blends a reference in. The bone
    // joins the root slot table; nothing changes when no chain has one.
    m.x5_ref_slot.assign(m.chain_count, -1);
    if (in.ext && in.ext->mode[1] != MIYURA_RIG_EXT_MODE_OFF) {  // registry index 1 = X5
        std::vector<int32_t> sugg;
        for (uint32_t bi = 0; bi < m.chain_count; ++bi) {
            const BuiltBody& b = m.bodies[bi];
            const uint32_t ci = b.src_chains[0];
            int32_t bone = in.ref_bones ? find_ref_bone(*in.ref_bones, sk.bones[chains[ci].bones[0]].name) : -1;
            if (bone < 0 && b.preset_index >= 0 && preset_x5_blend(body_preset(ps, m, b)) > 0.0f) {
                if (sugg.empty()) suggest_reference_bones(sk, fr, chains, sugg);
                bone = sugg[ci];
            }
            if (bone >= 0) m.x5_ref_slot[bi] = rslots.get(static_cast<uint32_t>(bone));
        }
    }
    m.root_slot_bone = rslots.bones;
    rebind_model(m);

    // ---- adjust table (every body x collider pair)
    for (uint32_t bi = 0; bi < m.bodies.size(); ++bi) {
        const BuiltBody& b = m.bodies[bi];
        for (uint32_t k = 0; k < m.colliders.size(); ++k) {
            AdjustRow a;
            a.body_kind = b.kind;
            a.body_index = b.kind == MIYURA_BODY_KIND_CHAIN ? bi : bi - m.chain_count;
            a.collider = k;
            a.zone = m.colliders[k].zone;
            a.body_mask = b.layer_mask;
            a.fit_radius = m.colliders[k].fit_radius;
            a.tightened = m.colliders[k].effective;
            a.status = MIYURA_RIG_FILTER_ACTIVE;
            if (!(b.layer_mask & a.zone)) {
                a.status = MIYURA_RIG_FILTER_LAYER_MASKED;
            } else {
                for (const MiyuraColliderOverride& o : b.overrides) {
                    if (o.collider_index != k) continue;
                    if (o.flags & MIYURA_COLL_OVR_MIN_NODE_GATE) {
                        a.min_node = o.min_node_index;
                        a.status = MIYURA_RIG_FILTER_MIN_NODE_GATED;
                    }
                    if (o.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) {
                        a.tightened = min_d(a.tightened, m.colliders[k].effective * static_cast<double>(o.radius_scale));
                        a.status = MIYURA_RIG_FILTER_TIGHTENED;
                    }
                    if (o.flags & MIYURA_COLL_OVR_EXCLUDE_NODES) {
                        a.exclude |= o.node_exclude_mask;  // sheet: the rows excluded in any column
                        a.status = MIYURA_RIG_FILTER_NODES_EXCLUDED;
                    }
                    if (o.flags & MIYURA_COLL_OVR_DISABLE_COLLIDER) a.status = MIYURA_RIG_FILTER_DISABLED;
                }
            }
            m.adjusts.push_back(a);
        }
    }

    // ---- rest frames from a temporary core instance, then node-to-bone transforms
    MiyuraTimeConfig tc{};
    tc.struct_size = sizeof(MiyuraTimeConfig);
    tc.policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    tc.max_substeps = 4;
    tc.fixed_dt_seconds = 1.0f / 60.0f;
    tc.max_dt_clamp = 0.05f;
    tc.time_scale = 1.0f;
    MiyuraModelDesc md;
    fill_model_desc(m, 0u, &tc, md);
    MiyuraInstance* inst = nullptr;
    const MiyuraStatus cs = miyura_create(&md, &inst);
    if (cs != MIYURA_OK || !inst) {
        fail(err, core_detail_code(cs, CODE_CORE_REJECTED), OBJ_MODEL);
        err.core_status = cs;
        return false;
    }
    std::vector<float> rootm(m.root_slot_bone.size() * 16), collm(m.collider_slot_bone.size() * 16);
    for (size_t s = 0; s < m.root_slot_bone.size(); ++s)
        std::memcpy(&rootm[s * 16], sk.bones[m.root_slot_bone[s]].rest, 16 * sizeof(float));
    for (size_t s = 0; s < m.collider_slot_bone.size(); ++s) {
        float* dst = &collm[s * 16];
        if (m.collider_slot_bone[s] == MIYURA_RIG_BONE_NONE) {
            std::memcpy(dst, &m.collider_slot_off[s * 16], 16 * sizeof(float));
            continue;
        }
        std::memcpy(dst, sk.bones[m.collider_slot_bone[s]].rest, 16 * sizeof(float));
        if (!m.collider_slot_has_off.empty() && m.collider_slot_has_off[s]) apply_slot_offset(dst, &m.collider_slot_off[s * 16]);
    }
    std::vector<float> out_c(static_cast<size_t>(m.total_chain_nodes) * 16 + 16), out_s(static_cast<size_t>(m.total_sheet_nodes) * 16 + 16);
    MiyuraFrameInput fi{};
    fi.struct_size = sizeof(MiyuraFrameInput);
    fi.flags = MIYURA_FRAME_FLAG_RESET_STATE;
    fi.root_transform_count = static_cast<uint32_t>(m.root_slot_bone.size());
    fi.collider_transform_count = static_cast<uint32_t>(m.collider_slot_bone.size());
    fi.root_transforms_4x4 = rootm.data();
    fi.collider_transforms_4x4 = collm.empty() ? nullptr : collm.data();
    MiyuraFrameOutput fo{};
    fo.struct_size = sizeof(MiyuraFrameOutput);
    fo.chain_node_capacity = m.total_chain_nodes;
    fo.sheet_bone_capacity = m.total_sheet_nodes;
    fo.out_chain_transforms_4x4 = m.total_chain_nodes ? out_c.data() : nullptr;
    fo.out_sheet_bone_transforms_4x4 = m.total_sheet_nodes ? out_s.data() : nullptr;
    const MiyuraStatus ss = miyura_step(inst, &fi, &fo);
    miyura_destroy(inst);
    if (ss != MIYURA_OK) {
        fail(err, core_detail_code(ss, CODE_CORE_REJECTED), OBJ_MODEL);
        err.core_status = ss;
        return false;
    }
    std::vector<uint32_t> chain_first(m.chain_count, 0), sheet_first(m.sheet_count, 0);
    {
        uint32_t acc = 0;
        for (uint32_t bi = 0; bi < m.chain_count; ++bi) {
            chain_first[bi] = acc;
            acc += m.bodies[bi].rows;
        }
        acc = 0;
        for (uint32_t s = 0; s < m.sheet_count; ++s) {
            sheet_first[s] = acc;
            acc += m.bodies[m.chain_count + s].rows * m.bodies[m.chain_count + s].cols;
        }
    }
    // push-out of each chain node (authority), to recover the bone's own rest direction
    std::vector<std::vector<V3>> pushed(m.chain_count);
    for (const PushoutRow& r : m.pushouts) {
        if (r.body_kind != MIYURA_BODY_KIND_CHAIN || r.body_index >= m.chain_count) continue;
        std::vector<V3>& d = pushed[r.body_index];
        if (d.size() <= r.node_index) d.resize(r.node_index + 1u, v3(0.0, 0.0, 0.0));
        d[r.node_index] = r.delta;
    }
    for (size_t ri = 0; ri < m.out_rows.size(); ++ri) {
        OutRow& o = m.out_rows[ri];
        const size_t fi_idx = o.body_kind == MIYURA_BODY_KIND_CHAIN ? (chain_first[o.body_index] + o.node_index)
                                                                    : (sheet_first[o.body_index] + o.node_index);
        const float* f = o.body_kind == MIYURA_BODY_KIND_CHAIN ? &out_c[fi_idx * 16u] : &out_s[fi_idx * 16u];
        const M4 F = m4_from_f(f);
        const M4 B = bone_rest(sk, o.bone);
        // A pushed rest node turns the bone toward it: the bone keeps aiming at the next node (its tail on the node) and
        // the push-out shows up in the rotation, not only in the location.
        M4 Q;
        if (o.body_kind == MIYURA_BODY_KIND_CHAIN && o.node_index + 1u < m.bodies[o.body_index].rows) {
            const BuiltBody& b = m.bodies[o.body_index];
            const std::vector<V3>& d = pushed[o.body_index];
            auto delta = [&](uint32_t n) { return n < d.size() ? d[n] : v3(0.0, 0.0, 0.0); };
            const V3 p0 = b.rest[o.node_index], p1 = b.rest[o.node_index + 1u];
            const V3 u0 = p0 - delta(o.node_index), u1 = p1 - delta(o.node_index + 1u);
            const V3 dp = norm3(p1 - p0, v3(0.0, -1.0, 0.0)), du = norm3(u1 - u0, dp);
            Q = rot_between(du, dp);
        }
        // TODO: sheet rows still cancel a push-out's rotation (columns are pushed per node as well).
        M4 n2b = m4_mul(m4_rigid_inv(F), m4_mul(Q, B));
        // The node sits on the bone head by construction: only the rotation offset is kept, so a push-out of the rest node
        // shows up in the output pose instead of being cancelled by the offset.
        n2b.m[3] = 0.0;
        n2b.m[7] = 0.0;
        n2b.m[11] = 0.0;
        for (int k = 0; k < 16; ++k) o.n2b[k] = n2b.m[k];
        M4 loc = B;
        if (o.parent_row >= 0) loc = m4_mul(m4_rigid_inv(bone_rest(sk, m.out_rows[static_cast<size_t>(o.parent_row)].bone)), B);
        else if (sk.bones[o.bone].parent >= 0) loc = m4_mul(m4_rigid_inv(bone_rest(sk, static_cast<uint32_t>(sk.bones[o.bone].parent))), B);
        for (int k = 0; k < 16; ++k) o.rest_local[k] = loc.m[k];
    }
    return assemble_extensions(in, chains, m, err);
}

}  // namespace miyura_rig
