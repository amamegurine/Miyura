// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <utility>

#include "math/myr_sfmath.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {
// SHEET_MISMATCH only marks a cloth chain that fell back to a plain chain: it is still built.
bool usable(const ChainTopo& c) { return c.skip_reason == 0u || c.skip_reason == MIYURA_RIG_SKIP_SHEET_MISMATCH; }
}  // namespace

void sort_x2_links(std::vector<X2Link>& v) {
    std::stable_sort(v.begin(), v.end(), [](const X2Link& p, const X2Link& q) {
        if (p.a != q.a) return p.a < q.a;
        if (p.b != q.b) return p.b < q.b;
        return p.first < q.first;
    });
}

void suggest_x2_links(const Skeleton& sk, const std::vector<ChainTopo>& chains, bool close_loop, bool last_bone, float k,
                      float rho, std::vector<X2Link>& out) {
    out.clear();
    auto nodes = [&](const ChainTopo& c) {
        return last_bone ? static_cast<uint32_t>(c.bones.size()) : c.node_count;
    };
    std::vector<uint8_t> done(chains.size(), 0u);
    for (size_t i = 0; i < chains.size(); ++i) {
        if (done[i] || !usable(chains[i])) continue;
        std::vector<uint32_t> g;
        // TODO: columns that each hang from a zero-length offset bone have different anchors here and get no suggestion;
        // the sheet grouping looks past such bones (sheet_group.cpp).
        for (size_t j = i; j < chains.size(); ++j)
            if (!done[j] && usable(chains[j]) && chains[j].anchor_bone == chains[i].anchor_bone &&
                chains[j].rule_index == chains[i].rule_index) {
                g.push_back(static_cast<uint32_t>(j));
                done[j] = 1u;
            }
        if (g.size() < 2u) continue;
        // ring order in the authority XZ plane about the roots' centroid, from +X towards +Z; ties by chain index
        double cx = 0.0, cz = 0.0;
        for (uint32_t ci : g) {
            cx += sk.bones[chains[ci].bones[0]].head[0];
            cz += sk.bones[chains[ci].bones[0]].head[2];
        }
        cx /= static_cast<double>(g.size());
        cz /= static_cast<double>(g.size());
        std::vector<std::pair<float, uint32_t>> key;
        for (uint32_t ci : g) {
            const float* h = sk.bones[chains[ci].bones[0]].head;
            key.emplace_back(miyura::atan2_f32(static_cast<float>(h[2] - cz), static_cast<float>(h[0] - cx)), ci);
        }
        std::stable_sort(key.begin(), key.end());
        const size_t n = key.size();
        const size_t links = (close_loop && n >= 3u) ? n : n - 1u;
        for (size_t s = 0; s < links; ++s) {
            uint32_t a = key[s].second, b = key[(s + 1u) % n].second;
            if (a > b) std::swap(a, b);
            const uint32_t m = std::min(nodes(chains[a]), nodes(chains[b]));
            if (m < 2u) continue;
            X2Link l;
            l.a = a;
            l.b = b;
            l.first = 1u;
            l.n = m - 1u;
            l.k = k;
            l.rho = rho;
            out.push_back(l);
        }
    }
    sort_x2_links(out);
}

void joint_x2_links(const PhysRig& pr, const Skeleton& sk, const std::vector<ChainTopo>& chains, float k, float rho,
                    std::vector<X2Link>& out) {
    out.clear();
    if (!pr.active) return;
    std::vector<int32_t> chain_of(sk.bones.size(), -1), depth_of(sk.bones.size(), -1);
    for (size_t c = 0; c < chains.size(); ++c) {
        if (!usable(chains[c])) continue;
        for (size_t d = 0; d < chains[c].bones.size(); ++d) {
            chain_of[chains[c].bones[d]] = static_cast<int32_t>(c);
            depth_of[chains[c].bones[d]] = static_cast<int32_t>(d);
        }
    }
    struct P {
        uint32_t a, b, d;
    };
    std::vector<P> pairs;
    const size_t nb = pr.bodies.size();
    for (size_t j = 0; j < pr.joint_a.size(); ++j) {
        const uint32_t ia = pr.joint_a[j], ib = pr.joint_b[j];
        if (ia >= nb || ib >= nb) continue;
        const PhysBody& A = pr.bodies[ia];
        const PhysBody& B = pr.bodies[ib];
        if (A.kind == MIYURA_RIG_PBODY_STATIC || B.kind == MIYURA_RIG_PBODY_STATIC || A.bone < 0 || B.bone < 0) continue;
        const int32_t ca = chain_of[static_cast<size_t>(A.bone)], cb = chain_of[static_cast<size_t>(B.bone)];
        const int32_t da = depth_of[static_cast<size_t>(A.bone)], db = depth_of[static_cast<size_t>(B.bone)];
        if (ca < 0 || cb < 0 || ca == cb || da != db || da < 1) continue;  // same depth, below the root
        pairs.push_back({static_cast<uint32_t>(std::min(ca, cb)), static_cast<uint32_t>(std::max(ca, cb)),
                         static_cast<uint32_t>(da)});
    }
    std::sort(pairs.begin(), pairs.end(), [](const P& p, const P& q) {
        if (p.a != q.a) return p.a < q.a;
        if (p.b != q.b) return p.b < q.b;
        return p.d < q.d;
    });
    for (size_t i = 0; i < pairs.size();) {
        size_t j = i + 1;
        uint32_t last = pairs[i].d;
        while (j < pairs.size() && pairs[j].a == pairs[i].a && pairs[j].b == pairs[i].b && pairs[j].d <= last + 1u) {
            last = std::max(last, pairs[j].d);
            ++j;
        }
        X2Link l;
        l.a = pairs[i].a;
        l.b = pairs[i].b;
        l.first = pairs[i].d;
        l.n = last - pairs[i].d + 1u;
        l.k = k;
        l.rho = rho;
        out.push_back(l);
        i = j;
    }
}

}  // namespace miyura_rig
