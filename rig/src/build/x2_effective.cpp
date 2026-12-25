// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cstring>
#include <utility>

#include "build/build_internal.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kMaxLinks = 4096u, kMaxPairs = 1048576u;  // core limits
constexpr double kMinRest = 0.001;                           // automatic links skip depths closer than 1 mm (initial)

float f32_of(uint32_t w) {
    float v;
    std::memcpy(&v, &w, 4u);
    return v;
}

}  // namespace

void effective_x2_links(const ModelInputs& in, const std::vector<ChainTopo>& chains, bool use_decl, bool autofill,
                        BuiltModel& m) {
    m.x2_links.clear();
    m.x2_rest.clear();
    m.x2_decl_dropped = 0;
    const Skeleton& sk = *in.sk;
    const PresetSet& ps = *in.presets;
    const size_t nc = chains.size();
    auto core_of = [&](uint32_t ci) { return ci < nc ? chains[ci].core_chain_index : -1; };
    auto rows_of = [&](int32_t core) { return m.bodies[static_cast<size_t>(core)].rows; };
    auto rest_at = [&](int32_t core, uint32_t d) { return m.bodies[static_cast<size_t>(core)].rest[d]; };
    // stiffness and stretch of automatic links: X2 fields of chain a's effective preset
    auto preset_k = [&](uint32_t ci, X2Link& l) {
        const int32_t core = core_of(ci);
        if (core < 0) return;
        const BuiltBody& body = m.bodies[static_cast<size_t>(core)];
        if (body.preset_index < 0) return;
        const Preset& p = body_preset(ps, m, body);
        l.k = f32_of(chain_word(p, 0u, 0u));
        l.rho = f32_of(chain_word(p, 0u, 1u));
    };

    struct Cand {
        X2Link l;
        uint32_t source;
    };
    std::vector<Cand> cand;
    std::vector<uint8_t> declared(nc, 0u), jointed(nc, 0u);

    // 1. declarations, resolved by root bone name
    if (use_decl && in.x2_decl) {
        auto find = [&](const std::string& root) -> int32_t {
            for (size_t c = 0; c < nc; ++c)
                if (!chains[c].bones.empty() && sk.bones[chains[c].bones[0]].name == root) return static_cast<int32_t>(c);
            return -1;
        };
        for (const X2Decl& d : *in.x2_decl) {
            int32_t a = find(d.root_a), b = find(d.root_b);
            if (a < 0 || b < 0 || a == b) {
                ++m.x2_decl_dropped;
                continue;
            }
            if (a > b) std::swap(a, b);
            X2Link l;
            l.a = static_cast<uint32_t>(a);
            l.b = static_cast<uint32_t>(b);
            l.first = d.first;
            l.n = d.n;
            l.k = d.k;
            l.rho = d.rho;
            cand.push_back({l, MIYURA_RIG_X2_SOURCE_DECLARED});
            declared[l.a] = declared[l.b] = 1u;
        }
    }
    // PMX lateral joints as links, kept whether or not they apply (a compact asset records them for later builds)
    if (in.joint_links) m.x2_joint_links = *in.joint_links;
    else if (in.phys && in.phys->active) joint_x2_links(*in.phys, sk, chains, ext_def(0u).chain_fields[0].def, ext_def(0u).chain_fields[1].def, m.x2_joint_links);
    if (autofill) {
        // 2. PMX lateral joints (they take precedence over the geometric rule)
        if (in.joint_links || (in.phys && in.phys->active)) {
            std::vector<X2Link> jl = m.x2_joint_links;
            for (X2Link& l : jl) {
                if (declared[l.a] || declared[l.b]) continue;
                preset_k(l.a, l);
                cand.push_back({l, MIYURA_RIG_X2_SOURCE_JOINT});
                jointed[l.a] = jointed[l.b] = 1u;
            }
        }
        // 3. rule v2: candidate groups that retreated as flared rings, every column's requested category skirt,
        //    3 columns or more; neighbours joined in ring order except across a slit or a limb cut. A group where fewer
        //    than half of the neighbours can be joined stays unlinked: it is not one ring but overlapping layers
        //    (VRoid skirts share roots between strings), and the few links left tie unrelated strings together. Of 302
        //    linkable flared rings in the model survey none is below 0.57; the layered skirt of AvatarSample has 0.22.
        std::vector<int32_t> gids;
        for (const ChainTopo& c : chains)
            if (c.group_id >= 0) gids.push_back(c.group_id);
        std::sort(gids.begin(), gids.end());
        gids.erase(std::unique(gids.begin(), gids.end()), gids.end());
        for (int32_t gid : gids) {
            std::vector<std::pair<int32_t, uint32_t>> cols;
            bool ok = true;
            for (size_t c = 0; c < nc && ok; ++c) {
                const ChainTopo& t = chains[c];
                // a chain the group left out (row mismatch: a strap or tie among the columns) is not a column
                if (t.group_id != gid || t.group_column < 0) continue;
                const bool skirt = t.preset_index >= 0 &&
                                   ps.presets[static_cast<size_t>(t.preset_index)].category == MIYURA_RIG_CATEGORY_SKIRT;
                ok = t.retreat_reason == MIYURA_RIG_RETREAT_FLARE && skirt && t.core_chain_index >= 0 &&
                     t.group_column >= 0 && !declared[c] && !jointed[c];
                cols.emplace_back(t.group_column, static_cast<uint32_t>(c));
            }
            if (!ok || cols.size() < 3u) continue;
            std::sort(cols.begin(), cols.end());
            const size_t n = cols.size();
            const bool ring = (chains[cols[0].second].group_flags & MIYURA_RIG_GROUP_FLAG_CLOSED) != 0u;
            const size_t places = ring ? n : n - 1u, first_cand = cand.size();
            size_t joined = 0;
            for (size_t k = 0; k < places; ++k) {
                const uint32_t ca = cols[k].second, cb = cols[(k + 1u) % n].second;
                if (chains[ca].group_flags & (MIYURA_RIG_GROUP_FLAG_SLIT_AFTER | MIYURA_RIG_GROUP_FLAG_CUT_AFTER)) continue;
                const int32_t ka = core_of(ca), kb = core_of(cb);
                const uint32_t nmin = std::min(rows_of(ka), rows_of(kb));
                X2Link base;
                base.a = std::min(ca, cb);
                base.b = std::max(ca, cb);
                preset_k(ca, base);
                // runs of depths whose rest distance is at least kMinRest (zero-rest pairs are not linked)
                uint32_t d = 1u;
                const size_t before = cand.size();
                while (d < nmin) {
                    while (d < nmin && len3(rest_at(ka, d) - rest_at(kb, d)) < kMinRest) ++d;
                    const uint32_t s = d;
                    while (d < nmin && len3(rest_at(ka, d) - rest_at(kb, d)) >= kMinRest) ++d;
                    if (d > s) {
                        X2Link l = base;
                        l.first = s;
                        l.n = d - s;
                        cand.push_back({l, MIYURA_RIG_X2_SOURCE_AUTO});
                    }
                }
                if (cand.size() > before) ++joined;
            }
            if (2u * joined < places) cand.resize(first_cand);
        }
    }

    // core chains, core order (a < b ascending, then first depth), clamp to the shorter chain, drop overlaps
    std::vector<BuiltModel::X2Eff> eff;
    for (const Cand& c : cand) {
        const int32_t ka = core_of(c.l.a), kb = core_of(c.l.b);
        const bool decl = c.source == MIYURA_RIG_X2_SOURCE_DECLARED;
        if (ka < 0 || kb < 0) {  // not built, or merged into a sheet
            if (decl) ++m.x2_decl_dropped;
            continue;
        }
        BuiltModel::X2Eff x;
        x.link = c.l;
        x.source = c.source;
        x.core_a = static_cast<uint32_t>(std::min(ka, kb));
        x.core_b = static_cast<uint32_t>(std::max(ka, kb));
        if (ka > kb) std::swap(x.link.a, x.link.b);  // link.a stays on core_a
        const uint32_t nmin = std::min(rows_of(ka), rows_of(kb));
        if (x.link.first >= nmin) {
            if (decl) ++m.x2_decl_dropped;
            continue;
        }
        x.link.n = std::min(x.link.n, nmin - x.link.first);
        eff.push_back(x);
    }
    std::stable_sort(eff.begin(), eff.end(), [](const BuiltModel::X2Eff& p, const BuiltModel::X2Eff& q) {
        if (p.core_a != q.core_a) return p.core_a < q.core_a;
        if (p.core_b != q.core_b) return p.core_b < q.core_b;
        return p.link.first < q.link.first;
    });
    uint64_t pairs = 0u;
    for (const BuiltModel::X2Eff& x : eff) {
        const bool decl = x.source == MIYURA_RIG_X2_SOURCE_DECLARED;
        if (!m.x2_links.empty()) {
            const BuiltModel::X2Eff& p = m.x2_links.back();
            if (p.core_a == x.core_a && p.core_b == x.core_b && p.link.first + p.link.n - 1u >= x.link.first) {
                if (decl) ++m.x2_decl_dropped;
                continue;
            }
        }
        if (m.x2_links.size() >= kMaxLinks || pairs + x.link.n > kMaxPairs) {
            if (decl) ++m.x2_decl_dropped;
            continue;
        }
        m.x2_links.push_back(x);
        pairs += x.link.n;
        for (uint32_t d = x.link.first; d < x.link.first + x.link.n; ++d)
            m.x2_rest.push_back(static_cast<float>(
                len3(rest_at(static_cast<int32_t>(x.core_a), d) - rest_at(static_cast<int32_t>(x.core_b), d))));
    }
}

}  // namespace miyura_rig
