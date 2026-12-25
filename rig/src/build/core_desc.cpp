// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>

#include "build/build_internal.h"
#include "schema/builtin_docs.h"

namespace miyura_rig {

namespace {

uint32_t core_profile(uint32_t solver_kind) {
    switch (solver_kind) {
        case MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON: return MIYURA_CHAIN_PROFILE_AERO_STRIP;
        case MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT: return MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM;
        default: return MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    }
}

// How far a chain may leave its authored shape at rest under full gravity, as a share of the length along the chain.
constexpr double kRestSag = 0.05;

// v turned by the smallest rotation that takes the unit vector a to the unit vector b.
V3 turn(const V3& a, const V3& b, const V3& v) {
    const V3 c = cross3(a, b);
    const double w = 1.0 + dot3(a, b);
    if (w < 1.0e-9) return (-1.0) * v;
    return v + cross3(c, v) + (1.0 / w) * cross3(c, cross3(c, v));
}

// The largest deviation from the rest shape, relative to the length along the chain, when the chain hangs still with this
// share of gravity: every node settles where its spring towards the rest direction balances its weight, and the rest of the
// chain turns with it.
// TODO: that is the equilibrium of the cascaded spring of MIYURA_CHAIN_FLAG_MOVING_BODY off. The strand solve bends a short
// chain less (ornaments of 57 models stay within 1 % of their length at rest, median), so the share is on the low side.
double rest_sag(const Preset& p, const BuiltBody& b, const V3& down, double share) {
    const uint32_t N = b.rows;
    std::vector<V3> seg(N);
    for (uint32_t i = 1; i < N; ++i) seg[i] = b.rest[i] - b.rest[i - 1];
    V3 pos = b.rest[0];
    double arc = 0.0, worst = 0.0;
    for (uint32_t i = 1; i < N; ++i) {
        const double len = len3(seg[i]);
        if (len < 1.0e-9) continue;
        arc += len;
        const float t = node_t(i, N);
        const double w = static_cast<double>(p.stiffness_rate) * static_cast<double>(clamp_f(eval_curve(p.stiffness_mul, t), 0.0f, 4.0f));
        const double g = 9.81 * share * static_cast<double>(clamp_f(eval_curve(p.gravity_mul, t), 0.0f, 4.0f));
        const V3 u = (1.0 / len) * seg[i];
        const V3 q = seg[i] + (g / max_d(w * w, 1.0e-6)) * down;
        const V3 u2 = norm3(q, u);
        for (uint32_t k = i + 1; k < N; ++k) seg[k] = turn(u, u2, seg[k]);
        pos = pos + len * u2;
        worst = max_d(worst, len3(pos - b.rest[i]) / arc);
    }
    return worst;
}

}  // namespace

// The authored shape is how a bow, a collar or a pendant hangs already, so gravity must not fold it up. The share of its gravity
// a chain keeps is the largest one that leaves it within kRestSag of the rest shape. A chain that hangs straight down keeps
// all of it, and the preset's gravity_scale still scales it.
// TODO: only ornaments so far. Hair would need it as much: its authored curve sinks under full gravity. What stood in the
// way, a bent chain that never settled with less gravity, is gone with the strand solve (MIYURA_CHAIN_FLAG_MOVING_BODY).
double gravity_share(const Preset& p, const BuiltBody& b, const V3& down) {
    if (!b.ornament || p.stiffness_rate <= 0.0f || b.rows < 2 || rest_sag(p, b, down, 1.0) <= kRestSag) return 1.0;
    double lo = 0.0, hi = 1.0;
    for (int k = 0; k < 24; ++k) {
        const double mid = 0.5 * (lo + hi);
        (rest_sag(p, b, down, mid) <= kRestSag ? lo : hi) = mid;
    }
    return lo;
}

void make_chain_desc(const Preset& p, const BuiltBody& b, MiyuraChainDesc& d, std::vector<MiyuraChainNodeDesc>& nodes,
                     const Skeleton& sk, uint32_t root_bone) {
    const M4 Ma = bone_rest(sk, root_bone);
    const M4 Mi = m4_rigid_inv(Ma);
    const uint32_t N = b.rows;
    nodes.assign(N, MiyuraChainNodeDesc{});
    for (uint32_t i = 0; i < N; ++i) {
        MiyuraChainNodeDesc& n = nodes[i];
        n.struct_size = sizeof(MiyuraChainNodeDesc);
        const float t = node_t(i, N);
        V3 loc;
        double len = 0.0;
        if (i == 0) {
            loc = m4_point(Mi, b.rest[0]);
        } else {
            const V3 dv = b.rest[i] - b.rest[i - 1];
            len = len3(dv);
            loc = m4_dir(Mi, dv);
        }
        n.rest_local_pos[0] = static_cast<float>(loc.x);
        n.rest_local_pos[1] = static_cast<float>(loc.y);
        n.rest_local_pos[2] = static_cast<float>(loc.z);
        n.bone_length = static_cast<float>(len);
        n.mass = std::max(1.0e-6f, eval_curve(p.node_mass, t));
        n.radius = static_cast<float>(b.node_radius[i]);
        n.stiffness_mul = clamp_f(eval_curve(p.stiffness_mul, t), 0.0f, 4.0f);
        n.damping_mul = clamp_f(eval_curve(p.damping_mul, t), 0.0f, 4.0f);
        n.gravity_mul = clamp_f(eval_curve(p.gravity_mul, t), 0.0f, 4.0f);
        n.cone_limit_pos_x = p.cone_pos_x;
        n.cone_limit_neg_x = p.cone_neg_x;
        n.cone_limit_pos_z = p.cone_pos_z;
        n.cone_limit_neg_z = p.cone_neg_z;
        n.max_angular_speed = p.max_angular_speed;
        if (i >= 1 && p.has_cone) n.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        if (i >= 1 && p.max_angular_speed > 0.0f) n.flags |= MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED;
    }
    d = MiyuraChainDesc{};
    d.struct_size = sizeof(MiyuraChainDesc);
    d.solver_profile = core_profile(p.solver_kind);
    d.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING;
    if (p.wind_response > 0.0f) d.flags |= MIYURA_CHAIN_FLAG_WIND;
    if (p.has_cone) d.flags |= MIYURA_CHAIN_FLAG_ANGLE_LIMIT;
    if (p.root_exit_margin > 0.0f) d.flags |= MIYURA_CHAIN_FLAG_ROOT_EXIT;
    if (p.aero_drag > 0.0f || p.aero_lift > 0.0f) d.flags |= MIYURA_CHAIN_FLAG_AERO_DRAG;
    if (p.max_speed_mps > 0.0f) d.flags |= MIYURA_CHAIN_FLAG_SPEED_CAP;
    if (p.wetness > 0.0f) d.flags |= MIYURA_CHAIN_FLAG_WETNESS;
    d.node_count = N;
    d.root_transform_slot = b.root_slot;
    d.ref_frame_slot = -1;
    d.collision_layer_mask = b.layer_mask;
    d.stiffness_rate = p.stiffness_rate;
    d.damping_rate = p.damping_rate;
    d.gravity_scale = static_cast<float>(static_cast<double>(p.gravity_scale) * b.gravity_share);
    d.root_linear_inertia_scale = p.root_linear_inertia_scale;
    d.root_angular_inertia_scale = p.root_angular_inertia_scale;
    d.wetness = p.wetness;
    d.aero_drag = static_cast<float>(b.aero_scale * static_cast<double>(p.aero_drag));
    d.aero_lift = static_cast<float>(b.aero_scale * static_cast<double>(p.aero_lift));
    d.wind_response = p.wind_response;
    d.max_speed_mps = p.max_speed_mps;
    d.root_exit_margin = p.root_exit_margin;
    d.angle_limit_softness = p.angle_limit_softness;
    d.pin_blend_weight = p.pin_blend_weight;
    d.ref_frame_inertia_blend = p.ref_frame_inertia_blend;
    d.side_history_normal[1] = 1.0f;
}

// Constraint iterations of a sheet: 4 do not carry a correction down a long skirt. A preset still at the built-in number (of
// its name, else the field default) gets half its node rows, between that number and 12; any other number is the user's. The
// rows are the bone lattice's: the particle rows the core adds between rows more than 10 cm apart (warp subdivision) are
// not counted.
uint32_t sheet_iterations(const Preset& p, uint32_t rows) {
    const PresetSet& lib = builtin_presets();
    const int32_t i = lib.find(p.name);
    const uint32_t built_in = i >= 0 ? lib.presets[static_cast<size_t>(i)].xpbd_iterations : Preset().xpbd_iterations;
    if (p.xpbd_iterations != built_in) return p.xpbd_iterations;
    return std::max(built_in, std::min(std::max(rows / 2u, 4u), 12u));
}

// A chain that gives no value keeps what its root inertia scale amounted to at constant speed.
float chain_air_follow(const Preset& p) { return p.air_follow >= 0.0f ? p.air_follow : 1.0f - p.root_linear_inertia_scale; }

// Skirts (closed-ring presets, their cut pieces too) take most of the air along: at 0.7 and less a long skirt lifts off
// when running. Capes (open sheets) fly in still air.
float sheet_air_follow(const Preset& p) {
    if (p.air_follow >= 0.0f) return p.air_follow;
    return p.solver_kind == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING ? 0.8f : 0.0f;
}

void make_sheet_desc(const Preset& p, const BuiltBody& b, MiyuraSheetDesc& d, std::vector<float>& rest,
                     std::vector<uint32_t>& flags, const Skeleton& sk, uint32_t root_bone, bool ring) {
    const M4 Mi = m4_rigid_inv(bone_rest(sk, root_bone));
    const size_t n = static_cast<size_t>(b.rows) * b.cols;
    rest.assign(n * 3, 0.0f);
    flags.assign(n, 0u);
    for (size_t i = 0; i < n; ++i) {
        const V3 q = m4_point(Mi, b.rest[i]);
        rest[3 * i] = static_cast<float>(q.x);
        rest[3 * i + 1] = static_cast<float>(q.y);
        rest[3 * i + 2] = static_cast<float>(q.z);
        if (i < b.cols) flags[i] = MIYURA_SHEET_NODE_FLAG_PINNED;
    }
    const FabricTier& ft = fabric_tier(p.fabric);
    d = MiyuraSheetDesc{};
    d.struct_size = sizeof(MiyuraSheetDesc);
    d.topology_kind = ring ? MIYURA_SHEET_TOPO_CLOSED_RING : MIYURA_SHEET_TOPO_OPEN_GRID;
    d.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    // A piece cut from a ring wraps a limb: a straight virtual column between two real ones would cut through it.
    d.subdiv_level = b.ring_piece ? 0u : p.subdiv_level;
    d.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_GROUND | MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_SWEPT_CCD;
    if (p.wind_response > 0.0f) d.flags |= MIYURA_SHEET_FLAG_WIND;
    if (p.edge_anti_curl) d.flags |= MIYURA_SHEET_FLAG_EDGE_ANTI_CURL;
    if (p.auto_warp_subdiv) d.flags |= MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV;
    d.flags |= MIYURA_SHEET_FLAG_REST_SHAPE;  // fabric holds its rest drape (omega from the fabric tier, Core S2)
    d.col_count = b.cols;
    d.row_count = b.rows;
    d.xpbd_iterations = p.xpbd_iterations;
    d.root_transform_slot = b.root_slot;
    d.ref_frame_slot = -1;
    d.collision_layer_mask = b.layer_mask;
    d.area_density = ft.area_density;
    const SheetCompliance cc = sheet_compliance(p);
    d.warp_compliance = cc.warp;
    d.weft_compliance = cc.weft;
    d.shear_compliance = cc.shear;
    d.bend_compliance = cc.bend;
    d.edge_bend_boost = p.edge_bend_boost;
    d.damping_rate = ft.damping_rate;
    d.aero_drag = ft.aero_drag;
    d.aero_lift = ft.aero_lift;
    d.gravity_scale = p.gravity_scale;
    d.root_linear_inertia_scale = p.root_linear_inertia_scale;
    d.root_angular_inertia_scale = p.root_angular_inertia_scale;
    d.thickness = p.thickness_m;
    d.surface_friction = p.surface_friction;
    d.wind_response = p.wind_response;
    d.pin_blend_weight = p.pin_blend_weight;
    d.max_speed_mps = p.max_speed_mps > 0.0f ? p.max_speed_mps : 30.0f;
    d.ref_frame_inertia_blend = p.ref_frame_inertia_blend;
}

void rebind_model(BuiltModel& m) {
    for (size_t i = 0; i < m.core_chains.size(); ++i) {
        m.core_chains[i].nodes = m.core_nodes[i].data();
        m.core_chains[i].collider_overrides = m.bodies[i].overrides.empty() ? nullptr : m.bodies[i].overrides.data();
        m.core_chains[i].collider_override_count = static_cast<uint32_t>(m.bodies[i].overrides.size());
    }
    for (size_t s = 0; s < m.core_sheets.size(); ++s) {
        MiyuraSheetDesc& sd = m.core_sheets[s];
        const BuiltBody& body = m.bodies[m.chain_count + s];
        sd.rest_positions_xyz = m.sheet_rest[s].data();
        sd.node_flags = m.sheet_node_flags[s].data();
        sd.pin_weights = nullptr;
        sd.column_attach = (s < m.sheet_col_attach.size() && !m.sheet_col_attach[s].empty()) ? m.sheet_col_attach[s].data()
                                                                                             : nullptr;
        sd.collider_overrides = body.overrides.empty() ? nullptr : body.overrides.data();
        sd.collider_override_count = static_cast<uint32_t>(body.overrides.size());
    }
}

void fill_model_desc(const BuiltModel& m, uint32_t warmup_default, const MiyuraTimeConfig* tc, MiyuraModelDesc& d) {
    d = MiyuraModelDesc{};
    d.struct_size = sizeof(MiyuraModelDesc);
    d.abi_major = MIYURA_ABI_MAJOR;
    d.abi_minor = MIYURA_ABI_MINOR;
    d.chain_count = static_cast<uint32_t>(m.core_chains.size());
    d.sheet_count = static_cast<uint32_t>(m.core_sheets.size());
    d.collider_count = static_cast<uint32_t>(m.core_colliders.size());
    d.root_transform_slot_count = static_cast<uint32_t>(m.root_slot_bone.size());
    d.collider_transform_slot_count = static_cast<uint32_t>(m.collider_slot_bone.size());
    d.warmup_steps_default = warmup_default;
    d.gravity_mps2[0] = m.has_gravity_f ? m.gravity_f[0] : static_cast<float>(9.81 * m.gravity_dir.x);
    d.gravity_mps2[1] = m.has_gravity_f ? m.gravity_f[1] : static_cast<float>(9.81 * m.gravity_dir.y);
    d.gravity_mps2[2] = m.has_gravity_f ? m.gravity_f[2] : static_cast<float>(9.81 * m.gravity_dir.z);
    d.chains = m.core_chains.empty() ? nullptr : m.core_chains.data();
    d.sheets = m.core_sheets.empty() ? nullptr : m.core_sheets.data();
    d.colliders = m.core_colliders.empty() ? nullptr : m.core_colliders.data();
    d.time_config = tc;
}

}  // namespace miyura_rig
