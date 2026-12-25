// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>

#include "build/build_internal.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kChainZones = MIYURA_RIG_ZONE_LAYER_HEAD | MIYURA_RIG_ZONE_LAYER_TORSO_LEG | MIYURA_RIG_ZONE_LAYER_UPPER_ARM;

double seg_dist(const V3& p, const V3& a, const V3& b) {
    const V3 ab = b - a;
    const double l2 = dot3(ab, ab);
    double t = 0.0;
    if (l2 > 1.0e-18) t = clamp_d(dot3(p - a, ab) / l2, 0.0, 1.0);
    return len3(p - (a + t * ab));
}

}  // namespace

// Zone mask and forearm gate for one chain body.
void body_mask(const Preset& p, const ChainTopo& c, const BodyFrame& fr, const std::vector<V3>& pos,
               const std::vector<Collider>& cols, uint32_t& mask, uint32_t& gate) {
    gate = 0;
    const double H = fr.valid ? fr.H : 1.7;
    const V3 tip = pos.back();
    const double tip_y = dot3(tip, fr.up);
    double dir_y = 0.0;
    {
        const V3 d = pos.back() - pos.front();
        const double l = len3(d);
        if (l > 1.0e-9) dir_y = dot3(d, fr.up) / l;
    }
    const uint32_t gate_n = std::max<uint32_t>(2u, c.node_count / 3u);
    switch (p.solver_kind) {
        case MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY:
            mask = kChainZones;
            if (c.node_count >= 6 && dir_y < -0.5 && tip_y < fr.ymin + 0.72 * H) {
                mask |= MIYURA_RIG_ZONE_LAYER_FOREARM_HAND;
                gate = gate_n;
            }
            break;
        case MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON: {
            mask = kChainZones;
            if (c.anchor_zone == MIYURA_RIG_ZONE_LAYER_UPPER_ARM || c.anchor_zone == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND)
                mask &= ~c.anchor_zone;
            bool near_forearm = false;
            for (const Collider& k : cols)
                if (collider_part(k) == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND && seg_dist(tip, k.a, k.b) - k.effective < 0.04)
                    near_forearm = true;
            const bool shorty = c.total_length < 0.18 || near_forearm;
            if (!shorty && c.anchor_zone != MIYURA_RIG_ZONE_LAYER_FOREARM_HAND) {
                mask |= MIYURA_RIG_ZONE_LAYER_FOREARM_HAND;
                gate = gate_n;
            }
            break;
        }
        case MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT:
            mask = MIYURA_RIG_ZONE_LAYER_HEAD | MIYURA_RIG_ZONE_LAYER_TORSO_LEG;
            // A breast is part of the body surface: its nodes lie inside the torso collider, which would push them out.
            if (p.category == MIYURA_RIG_CATEGORY_BREAST) mask &= ~c.anchor_zone;
            break;
        default:
            mask = MIYURA_RIG_ZONE_LAYER_ALL;
            break;
    }
}

void add_gate_overrides(const std::vector<Collider>& cols, uint32_t mask, uint32_t gate, BuiltBody& b) {
    if (gate == 0 || !(mask & MIYURA_RIG_ZONE_LAYER_FOREARM_HAND)) return;
    for (size_t k = 0; k < cols.size(); ++k)
        if (collider_part(cols[k]) == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND && (cols[k].zone & mask) != 0u) {
            MiyuraColliderOverride o{};
            o.struct_size = sizeof(MiyuraColliderOverride);
            o.collider_index = static_cast<uint32_t>(k);
            o.flags = MIYURA_COLL_OVR_MIN_NODE_GATE;
            o.radius_scale = 1.0f;
            o.min_node_index = gate;
            b.overrides.push_back(o);
        }
}

// Per-chain node exclusion: every collider the body can touch skips the masked nodes; merged into the
// collider's existing override (one override per collider).
void add_exclude_overrides(const std::vector<Collider>& cols, uint32_t mask, uint64_t nodes, BuiltBody& b) {
    if (nodes == 0 || mask == 0) return;
    for (size_t k = 0; k < cols.size(); ++k) {
        if (!(cols[k].zone & mask)) continue;
        MiyuraColliderOverride* o = nullptr;
        for (MiyuraColliderOverride& x : b.overrides)
            if (x.collider_index == static_cast<uint32_t>(k)) o = &x;
        if (o == nullptr) {
            MiyuraColliderOverride n{};
            n.struct_size = sizeof(MiyuraColliderOverride);
            n.collider_index = static_cast<uint32_t>(k);
            n.radius_scale = 1.0f;
            b.overrides.push_back(n);
            o = &b.overrides.back();
        }
        o->flags |= MIYURA_COLL_OVR_EXCLUDE_NODES;
        o->node_exclude_mask |= nodes;
    }
}

}  // namespace miyura_rig
