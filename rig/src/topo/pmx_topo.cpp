// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>

#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

bool dynamic(const PhysBody& b) { return b.bone >= 0 && b.kind != MIYURA_RIG_PBODY_STATIC; }

double body_radius(const PhysBody& b) {
    switch (b.shape) {
        case MIYURA_RIG_SHAPE_SPHERE:
        case MIYURA_RIG_SHAPE_CAPSULE: return b.size[0];
        default: return std::min(b.size[0], std::min(b.size[1], b.size[2]));
    }
}

}  // namespace

void make_pmx_topo(const PhysRig& pr, const Skeleton& sk, PmxTopo& t) {
    const size_t n = sk.bones.size();
    t.rep.assign(n, -1);
    t.anchor.assign(n, -1);
    t.linked.assign(n, 0u);
    for (size_t i = 0; i < pr.bodies.size(); ++i) {
        const PhysBody& b = pr.bodies[i];
        if (dynamic(b) && t.rep[static_cast<size_t>(b.bone)] < 0) t.rep[static_cast<size_t>(b.bone)] = static_cast<int32_t>(i);
    }
    std::vector<int32_t> anchor_body(n, -1);  // lowest static body jointed to a dynamic body on the bone
    for (size_t j = 0; j < pr.joint_a.size(); ++j) {
        const uint32_t ia = pr.joint_a[j], ib = pr.joint_b[j];
        const PhysBody& a = pr.bodies[ia];
        const PhysBody& b = pr.bodies[ib];
        if (a.bone < 0 || b.bone < 0) continue;
        if (dynamic(a) && dynamic(b)) {
            if (sk.bones[static_cast<size_t>(b.bone)].parent == a.bone) t.linked[static_cast<size_t>(b.bone)] = 1u;
            else if (sk.bones[static_cast<size_t>(a.bone)].parent == b.bone) t.linked[static_cast<size_t>(a.bone)] = 1u;
            continue;
        }
        const bool a_dyn = dynamic(a), b_dyn = dynamic(b);
        if (a_dyn == b_dyn) continue;  // two static bodies
        const uint32_t s_idx = a_dyn ? ib : ia;
        const size_t d_bone = static_cast<size_t>(a_dyn ? a.bone : b.bone);
        if (anchor_body[d_bone] < 0 || static_cast<int32_t>(s_idx) < anchor_body[d_bone]) anchor_body[d_bone] = static_cast<int32_t>(s_idx);
    }
    for (size_t b = 0; b < n; ++b)
        if (anchor_body[b] >= 0) t.anchor[b] = pr.bodies[static_cast<size_t>(anchor_body[b])].bone;
}

void apply_pmx_chain_props(const PhysRig& pr, const PmxTopo& t, std::vector<ChainTopo>& chains) {
    for (ChainTopo& c : chains) {
        if (c.bones.empty()) continue;
        const int32_t r = t.rep[c.bones[0]];
        if (r < 0) continue;
        const PhysBody& root = pr.bodies[static_cast<size_t>(r)];
        c.pmx_allow = ~root.ignore & 0xFFFFu;
        for (uint32_t bone : c.bones) {
            const int32_t k = t.rep[bone];
            if (k < 0) continue;
            const PhysBody& b = pr.bodies[static_cast<size_t>(k)];
            if (b.group != root.group || b.ignore != root.ignore) c.flags |= MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED;
        }
        if (pr.flags & MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE) continue;
        c.node_radius_override.assign(c.node_count, 0.0);
        for (uint32_t i = 0; i < c.node_count; ++i) {
            const uint32_t bone = c.bones[std::min<size_t>(i, c.bones.size() - 1)];  // the tail node uses the last bone
            const int32_t k = t.rep[bone];
            if (k >= 0) c.node_radius_override[i] = body_radius(pr.bodies[static_cast<size_t>(k)]);
        }
    }
}

}  // namespace miyura_rig
