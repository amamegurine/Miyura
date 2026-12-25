// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>

#include "build/build_internal.h"

namespace miyura_rig {

// The columns of the same cloth on either side of chain ci, -1 for none: no group, the edge of an open sheet, a slit.
StripNeighbours strip_neighbours(const std::vector<ChainTopo>& chains, uint32_t ci) {
    StripNeighbours nb;
    const ChainTopo& c = chains[ci];
    if (c.group_id < 0 || c.group_column < 0) return nb;
    int32_t n = 0;
    for (const ChainTopo& o : chains) n += (o.group_id == c.group_id && o.group_column >= 0) ? 1 : 0;
    const bool ring = (c.group_flags & MIYURA_RIG_GROUP_FLAG_CLOSED) != 0u && n >= 3;
    const int32_t next = ring ? (c.group_column + 1) % n : c.group_column + 1;
    const int32_t prev = ring ? (c.group_column + n - 1) % n : c.group_column - 1;
    for (size_t k = 0; k < chains.size(); ++k) {
        const ChainTopo& o = chains[k];
        if (k == ci || o.group_id != c.group_id || o.group_column < 0) continue;
        if (o.group_column == next && (c.group_flags & MIYURA_RIG_GROUP_FLAG_SLIT_AFTER) == 0u) nb.right = static_cast<int32_t>(k);
        if (o.group_column == prev && (o.group_flags & MIYURA_RIG_GROUP_FLAG_SLIT_AFTER) == 0u) nb.left = static_cast<int32_t>(k);
    }
    return nb;
}

// Core drag factor of a coefficient of 1, from the mean area of the free nodes. The width at a node is half the distance to
// the columns beside it; a strip on its own takes twice its half width (its mesh, measured by the caller, else the node
// radius of the preset).
double strip_aero_scale(const Skeleton& sk, const std::vector<ChainTopo>& chains, uint32_t ci, const Preset& p,
                        const std::vector<double>& half_width) {
    constexpr double kHalfRhoAir = 0.6125;  // 0.5 * 1.225 kg/m^3, as in the core sheet solver
    const StripNeighbours nb = strip_neighbours(chains, ci);
    std::vector<V3> pos, side;
    chain_node_positions(sk, chains[ci], pos);
    if (pos.size() < 2) return 0.0;
    const uint32_t N = static_cast<uint32_t>(pos.size());
    std::vector<double> width(N, 0.0);
    for (int32_t o : {nb.left, nb.right}) {
        if (o < 0) continue;
        chain_node_positions(sk, chains[static_cast<size_t>(o)], side);
        if (side.empty()) continue;
        for (uint32_t i = 0; i < N; ++i) width[i] += 0.5 * len3(side[std::min<size_t>(i, side.size() - 1)] - pos[i]);
    }
    double area = 0.0;
    for (uint32_t i = 1; i < N; ++i) {
        double w = width[i];
        if (nb.left < 0 && nb.right < 0) {
            const double half = i < half_width.size() && half_width[i] > 0.0 ? half_width[i]
                                                                             : static_cast<double>(eval_curve(p.node_radius, node_t(i, N)));
            w = 2.0 * half;
        }
        area += w * len3(pos[i] - pos[i - 1]);
    }
    return kHalfRhoAir * area / static_cast<double>(N - 1u);
}

}  // namespace miyura_rig
