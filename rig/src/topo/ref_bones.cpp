// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

double height(const Skeleton& sk, const BodyFrame& fr, uint32_t b) {
    const float* h = sk.bones[b].head;
    return dot3(v3(h[0], h[1], h[2]), fr.up);
}

// The first core bone at or above b whose zone is in mask (0: any zone); -1 when the root is reached.
int32_t core_up(const Skeleton& sk, const BodyFrame& fr, int32_t b, uint32_t mask) {
    for (; b >= 0; b = sk.bones[static_cast<size_t>(b)].parent) {
        const size_t i = static_cast<size_t>(b);
        if (fr.core[i] && (mask == 0u || (fr.zone[i] & mask) != 0u)) return b;
    }
    return -1;
}

}  // namespace

void suggest_reference_bones(const Skeleton& sk, const BodyFrame& fr, const std::vector<ChainTopo>& chains,
                             std::vector<int32_t>& out) {
    out.assign(chains.size(), -1);
    if (!fr.human || fr.hips < 0 || fr.core.size() != sk.bones.size() || fr.zone.size() != sk.bones.size()) return;
    const double hips_h = height(sk, fr, static_cast<uint32_t>(fr.hips));
    for (size_t c = 0; c < chains.size(); ++c) {
        const int32_t a = chains[c].anchor_bone;
        if (a < 0) continue;
        const uint32_t z = fr.zone[static_cast<size_t>(a)];
        int32_t r = -1;
        if (z == MIYURA_RIG_ZONE_LAYER_HEAD) {
            r = fr.head >= 0 ? fr.head : core_up(sk, fr, a, 0u);
        } else if (z == MIYURA_RIG_ZONE_LAYER_UPPER_ARM || z == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND) {
            r = core_up(sk, fr, a, MIYURA_RIG_ZONE_LAYER_TORSO_LEG);  // the torso bone the arm hangs from
        } else {
            r = core_up(sk, fr, a, 0u);
            // the pelvis itself, or a bone at or below it (waist, skirt and leg anchors) -> the pelvis
            if (r < 0 || r == fr.hips || height(sk, fr, static_cast<uint32_t>(a)) <= hips_h) r = fr.hips;
        }
        out[c] = r;
    }
}

}  // namespace miyura_rig
