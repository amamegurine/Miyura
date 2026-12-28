// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <array>
#include <functional>
#include <utility>
#include <vector>

#include "build/build_internal.h"
#include "build/experiment.h"

namespace miyura_rig {

namespace {

// Whether two neighbouring columns of a flared ring are one cloth or flaps held together at the waistband. A vertex counts
// for a column from kMinShareWeight on the column's bones, at the row of the heaviest of them. The two are joined when at
// least kMinSharedPositions skin positions (copies of one vertex count once) move with both, and they reach below the
// waistband: the third lowest of them lies under the top row and more than a quarter of the way down the rows both columns
// have skin on. In the model survey one cloth reaches 0.29 of the way down or further (sparse meshes are the low end); a
// waistband of one or two rows on a long skirt stays at 0.13 or less.
constexpr float kMinShareWeight = 0.1f;
constexpr size_t kMinSharedPositions = 3;

// For every column of every ring (columns in ring order, no chain in two rings): 1 when it is joined with the next column of
// its ring, rings concatenated. Only a column's own node bones count: not a weightless end, not a bone two columns hold, not
// anything above them. One pass over the vertex influences.
std::vector<uint8_t> joined_with_next(const SkinData& skin, size_t nbones, const std::vector<ChainTopo>& chains,
                                      const std::vector<const std::vector<uint32_t>*>& rings) {
    constexpr int32_t kNone = -1, kSeveral = -2;
    std::vector<int32_t> owner(nbones, kNone);  // column of a bone
    std::vector<uint32_t> row(nbones, 0u);      // and its row there
    std::vector<uint32_t> next;                 // column -> the column after it
    for (const std::vector<uint32_t>* ring : rings) {
        const uint32_t first = static_cast<uint32_t>(next.size()), n = static_cast<uint32_t>(ring->size());
        for (uint32_t k = 0; k < n; ++k) {
            const int32_t col = static_cast<int32_t>(first + k);
            next.push_back(first + (k + 1u) % n);
            const std::vector<uint32_t>& bones = chains[(*ring)[k]].bones;
            for (uint32_t r = 0; r < bones.size(); ++r) {
                owner[bones[r]] = owner[bones[r]] == kNone || owner[bones[r]] == col ? col : kSeveral;
                row[bones[r]] = r;
            }
        }
    }
    struct Share {
        uint32_t col, row;
        float sum, heaviest;
    };
    struct Point {
        std::array<float, 3> at;
        uint32_t row;  // the higher of the two columns' rows
    };
    std::vector<uint32_t> skinned(next.size(), 0u);  // lowest row of a column with skin
    std::vector<std::vector<Point>> shared(next.size());
    std::vector<Share> of_vertex;
    for (uint32_t v = 0; v < skin.vertex_count; ++v) {
        of_vertex.clear();
        for (uint32_t i = skin.offsets[v]; i < skin.offsets[v + 1]; ++i) {
            const int32_t col = owner[skin.bones[i]];
            if (col < 0) continue;
            size_t k = 0;
            while (k < of_vertex.size() && of_vertex[k].col != static_cast<uint32_t>(col)) ++k;
            if (k == of_vertex.size()) of_vertex.push_back({static_cast<uint32_t>(col), 0u, 0.0f, 0.0f});
            Share& s = of_vertex[k];
            s.sum += skin.weights[i];
            if (skin.weights[i] > s.heaviest) {
                s.heaviest = skin.weights[i];
                s.row = row[skin.bones[i]];
            }
        }
        for (const Share& a : of_vertex) {
            if (a.sum < kMinShareWeight) continue;
            skinned[a.col] = std::max(skinned[a.col], a.row);
            for (const Share& b : of_vertex) {
                if (b.col != next[a.col] || b.sum < kMinShareWeight) continue;
                const size_t p = 3u * static_cast<size_t>(v);
                shared[a.col].push_back({{skin.pos[p], skin.pos[p + 1u], skin.pos[p + 2u]}, std::min(a.row, b.row)});
            }
        }
    }
    std::vector<uint8_t> joined(next.size(), 0u);
    std::vector<uint32_t> rows;
    for (size_t col = 0; col < next.size(); ++col) {
        std::vector<Point>& pts = shared[col];
        std::sort(pts.begin(), pts.end(), [](const Point& a, const Point& b) { return a.at != b.at ? a.at < b.at : a.row > b.row; });
        pts.erase(std::unique(pts.begin(), pts.end(), [](const Point& a, const Point& b) { return a.at == b.at; }), pts.end());
        if (pts.size() < kMinSharedPositions) continue;
        rows.clear();
        for (const Point& p : pts) rows.push_back(p.row);
        std::sort(rows.begin(), rows.end(), std::greater<uint32_t>());
        const uint32_t reach = rows[kMinSharedPositions - 1u];
        joined[col] = reach >= 1u && 4u * (reach + 1u) > std::min(skinned[col], skinned[next[col]]) + 1u;
    }
    return joined;
}

}  // namespace

void group_sheet_chains(const ModelInputs& in, double H, const std::vector<uint32_t>& cloth_chains,
                        std::vector<ChainTopo>& chains, std::vector<int32_t>& eff, std::vector<SheetGroup>& groups,
                        std::vector<uint8_t>& in_sheet) {
    const Skeleton& sk = *in.sk;
    const BodyFrame& fr = *in.fr;
    const PresetSet& ps = *in.presets;
    for (ChainTopo& t : chains)
        if (!t.joined_fixed) t.joined_bone = -1;

    auto root_pos = [&](uint32_t ci) {
        const Bone& b = sk.bones[chains[ci].bones[0]];
        return v3(b.head[0], b.head[1], b.head[2]);
    };
    auto fallback_preset = [&](uint32_t fabric) -> int32_t {
        int32_t any = -1;
        for (size_t k = 0; k < ps.presets.size(); ++k) {
            if (ps.presets[k].solver_kind != MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON) continue;
            if (ps.presets[k].fabric == fabric) return static_cast<int32_t>(k);
            if (any < 0) any = static_cast<int32_t>(k);
        }
        return any;
    };
    // A closed ring flares when its hem clearly reaches beyond its waist at rest (hem / waist radius above kFlareRatio,
    // radii taken horizontally about the roots' centroid). Flared rings are often drawn as separate flaps or stacked
    // layers, so they need the skin's word to be a sheet (below). A preset the user assigned to any of its columns keeps
    // the sheet without asking.
    constexpr double kFlareRatio = 1.25;
    auto ring_flares = [&](const std::vector<uint32_t>& cols) {
        V3 ctr = v3(0.0, 0.0, 0.0);
        for (uint32_t ci : cols) {
            if (chains[ci].user_preset) return false;
            ctr = ctr + root_pos(ci);
        }
        ctr = (1.0 / static_cast<double>(cols.size())) * ctr;
        auto radial = [&](const V3& p) {
            const V3 d = p - ctr;
            return len3(d - dot3(d, in.up) * in.up);
        };
        double r_waist = 0.0, r_hem = 0.0;
        std::vector<V3> pos;
        for (uint32_t ci : cols) {
            chain_node_positions(sk, chains[ci], pos);
            r_waist += radial(pos.front());
            r_hem += radial(pos.back());
        }
        return r_waist > 1.0e-6 && r_hem > kFlareRatio * r_waist;
    };
    // Candidate groups: every height cluster of cloth chains with the same solver kind, kept with its identity,
    // column order and cuts through every retreat below so the build info can report them. The accept / retreat
    // decisions are the same as before the bookkeeping (same tests, same order, same arithmetic).
    struct Cand {
        SheetGroup g;
        std::vector<uint32_t> orig;  // columns in formation order (the flare test reads them in this order)
        uint32_t rows = 0;
        int32_t id = -1;
        uint32_t reason = MIYURA_RIG_RETREAT_NONE;
        bool flared = false;
        bool asked = false;  // a flared ring that is a sheet if its columns are joined (below)
    };
    std::vector<Cand> cands;
    std::vector<uint32_t> reason(chains.size(), MIYURA_RIG_RETREAT_NONE);
    int32_t next_id = 0;
    for (int pass = 0; pass < 2; ++pass) {
        const uint32_t kind = pass == 0 ? MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING : MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET;
        std::vector<uint32_t> list;
        for (uint32_t ci : cloth_chains)
            if (ps.presets[static_cast<size_t>(eff[ci])].solver_kind == kind) list.push_back(ci);
        std::stable_sort(list.begin(), list.end(),
                         [&](uint32_t a, uint32_t b) { return dot3(root_pos(a), in.up) < dot3(root_pos(b), in.up); });
        size_t i = 0;
        while (i < list.size()) {
            size_t j = i + 1;
            while (j < list.size() && dot3(root_pos(list[j]), in.up) - dot3(root_pos(list[j - 1]), in.up) <= 0.12 * H) ++j;
            uint32_t best_rows = 0, best_cnt = 0;
            for (size_t a = i; a < j; ++a) {
                const uint32_t rows = chains[list[a]].cloth_rows();
                uint32_t cnt = 0;
                for (size_t b = i; b < j; ++b)
                    if (chains[list[b]].cloth_rows() == rows) ++cnt;
                if (cnt > best_cnt || (cnt == best_cnt && rows > best_rows)) {
                    best_cnt = cnt;
                    best_rows = rows;
                }
            }
            Cand cd;
            cd.g.ring = (kind == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
            cd.rows = best_rows;
            cd.id = j - i >= 2 ? next_id++ : -1;
            for (size_t a = i; a < j; ++a) {
                const uint32_t ci = list[a];
                bool taken = false;
                if (chains[ci].cloth_rows() == best_rows) {
                    if (cd.g.preset < 0) cd.g.preset = eff[ci];
                    if (eff[ci] == cd.g.preset) {
                        cd.g.chains.push_back(ci);
                        taken = true;
                    }
                }
                chains[ci].group_id = cd.id;
                if (!taken) reason[ci] = MIYURA_RIG_RETREAT_ROW_MISMATCH;
            }
            cd.orig = cd.g.chains;
            cands.push_back(std::move(cd));
            i = j;
        }
    }
    // TODO: two straight layers at one height with the same rows interleave into one sheet: only flared rings ask the skin.
    // column order: ring by azimuth about the roots' centroid, open sheets laterally
    for (Cand& cd : cands) {
        SheetGroup& g = cd.g;
        V3 ctr = v3(0.0, 0.0, 0.0);
        for (uint32_t ci : g.chains) ctr = ctr + root_pos(ci);
        ctr = (1.0 / static_cast<double>(g.chains.size())) * ctr;
        const V3 lat = fr.lat;
        const V3 fwd = cross3(in.up, lat);
        std::vector<std::pair<double, uint32_t>> key;
        for (uint32_t ci : g.chains) {
            const V3 d = root_pos(ci) - ctr;
            double k;
            if (g.ring) k = static_cast<double>(miyura::atan2_f32(static_cast<float>(dot3(d, fwd)), static_cast<float>(dot3(d, lat))));
            else k = dot3(d, lat);
            key.emplace_back(k, ci);
        }
        std::stable_sort(key.begin(), key.end(),
                         [](const std::pair<double, uint32_t>& a, const std::pair<double, uint32_t>& b) { return a.first < b.first; });
        for (size_t k = 0; k < key.size(); ++k) g.chains[k] = key[k].second;
        for (size_t k = 0; k < g.chains.size(); ++k) {
            ChainTopo& t = chains[g.chains[k]];
            t.group_column = static_cast<int32_t>(k);
            if (g.ring) t.group_flags |= MIYURA_RIG_GROUP_FLAG_CLOSED;
        }
        // Design slit: between neighbouring columns whose root azimuth gap
        // exceeds 2.5x the group's median gap (rings), or whose depth-1 rest distance exceeds 3x the median. Groups of
        // 3 columns or more; reported for every candidate group, used by the X2 automatic links.
        const size_t n = g.chains.size();
        if (n >= 3u) {
            const size_t gaps = g.ring ? n : n - 1u;
            std::vector<double> az(gaps, 0.0), d1(gaps, -1.0);
            std::vector<V3> pa, pb;
            for (size_t k = 0; k < gaps; ++k) {
                const size_t k2 = (k + 1u) % n;
                if (g.ring) az[k] = k2 > k ? key[k2].first - key[k].first : key[k2].first + 2.0 * 3.14159265358979323846 - key[k].first;
                chain_node_positions(sk, chains[g.chains[k]], pa);
                chain_node_positions(sk, chains[g.chains[k2]], pb);
                if (pa.size() >= 2u && pb.size() >= 2u) d1[k] = len3(pa[1] - pb[1]);
            }
            auto median = [](std::vector<double> v) {
                v.erase(std::remove_if(v.begin(), v.end(), [](double x) { return x < 0.0; }), v.end());
                if (v.empty()) return -1.0;
                std::sort(v.begin(), v.end());
                return v.size() % 2u ? v[v.size() / 2u] : 0.5 * (v[v.size() / 2u - 1u] + v[v.size() / 2u]);
            };
            const double maz = median(az), md = median(d1);
            for (size_t k = 0; k < gaps; ++k) {
                const bool wide = g.ring && maz > 0.0 && az[k] > 2.5 * maz;
                const bool far = md > 0.0 && d1[k] > 3.0 * md;
                if (wide || far) chains[g.chains[k]].group_flags |= MIYURA_RIG_GROUP_FLAG_SLIT_AFTER;
            }
        }
        // TODO: layered overlap and duplicate roots are not reported yet (report SELECTION section).
    }
    auto anchor_of = [&](uint32_t ci) -> int32_t {
        int32_t a = chains[ci].anchor_bone;
        if (a < 0) return static_cast<int32_t>(chains[ci].bones[0]);
        // A zero-length offset bone at the column root (chain discovery hands it to the anchor) is not a limb of its own:
        // look past it, to the bone it hangs from.
        const V3 root = root_pos(ci);
        for (;;) {
            const Bone& b = sk.bones[static_cast<size_t>(a)];
            const bool body = static_cast<size_t>(a) < fr.core.size() && fr.core[static_cast<size_t>(a)] != 0u;
            if (body || b.parent < 0 || !(len3(v3(b.head[0], b.head[1], b.head[2]) - root) < kMinSegmentLength)) return a;
            a = b.parent;
        }
    };
    // A flared ring becomes a sheet where its columns are really one cloth: they hang from one anchor, there are at least
    // kMinFlaredColumns of them, and every neighbouring pair is joined by the skin but at most kMaxOpenings, where it is cut
    // open. Anything else, a missing skin and a v2 asset stay plain chains. Which columns are joined is kept on the chains
    // (the next column's root bone), and a compact asset rebuilds from that without a skin.
    // TODO: a short party dress fails this and is a good case for a looser rule (make a synthetic skeleton of it): 6 places 15 to
    // 18 cm apart, each with 3 columns at the same place for 3 layers, the side ones on the hips, front and back on the left and
    // the right thigh. As strips the columns do not know each other: a hip twist leaves the front behind while the thighs
    // stand still, and a step puts a thigh 42 mm through the cloth between two columns, though no bone is inside. With the cloth
    // preset assigned by hand it is cut into a left and a right sheet, 7 and 6 columns, stiff (it sways 1 cm, 10 when softened), the
    // step goes as deep, and the inner layer shows through the outer one: the layers need a sheet each.
    constexpr size_t kMinFlaredColumns = 6, kMaxOpenings = 2;
    std::vector<uint8_t> apart(chains.size(), 0u);  // accepted flared ring: an opening after this column
    {
        std::vector<const std::vector<uint32_t>*> asked;
        for (Cand& cd : cands) {
            cd.flared = cd.g.ring && ring_flares(cd.orig);
            if (!cd.flared || in.v2_asset || cd.rows < 2 || cd.g.chains.size() < kMinFlaredColumns) continue;
            const int32_t anchor = anchor_of(cd.g.chains[0]);
            if (!std::all_of(cd.g.chains.begin(), cd.g.chains.end(), [&](uint32_t ci) { return anchor_of(ci) == anchor; })) continue;
            cd.asked = true;
            if (!chains[cd.g.chains[0]].joined_fixed && in.skin != nullptr && in.skin->valid) asked.push_back(&cd.g.chains);
        }
        if (!asked.empty()) {
            const std::vector<uint8_t> joined_next = joined_with_next(*in.skin, sk.bones.size(), chains, asked);
            size_t at = 0;
            for (const std::vector<uint32_t>* ring : asked)
                for (size_t k = 0; k < ring->size(); ++k, ++at)
                    if (joined_next[at] != 0u)
                        chains[(*ring)[k]].joined_bone = static_cast<int32_t>(chains[(*ring)[(k + 1u) % ring->size()]].bones[0]);
        }
    }
    // accept or retreat, in formation order
    {
        size_t accepted = 0;
        std::vector<uint32_t> open;  // columns of one ring not joined with the next
        for (Cand& cd : cands) {
            const size_t min_cols = cd.g.ring ? 3u : 2u, n = cd.g.chains.size();
            open.clear();
            if (cd.asked)
                for (size_t k = 0; k < n; ++k)
                    if (chains[cd.g.chains[k]].joined_bone != static_cast<int32_t>(chains[cd.g.chains[(k + 1u) % n]].bones[0]))
                        open.push_back(cd.g.chains[k]);
            if (cd.rows < 2 || n < min_cols) cd.reason = MIYURA_RIG_RETREAT_TOO_FEW_COLUMNS;
            else if (in.flags & MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS) cd.reason = MIYURA_RIG_RETREAT_SHEETS_DISABLED;
            else if (accepted >= MIYURA_MAX_SHEETS) cd.reason = MIYURA_RIG_RETREAT_SHEET_LIMIT;
            else if (cd.flared && (!cd.asked || open.size() > kMaxOpenings)) cd.reason = MIYURA_RIG_RETREAT_FLARE;
            else ++accepted;
            if (cd.reason != MIYURA_RIG_RETREAT_NONE) {
                for (uint32_t ci : cd.g.chains) reason[ci] = cd.reason;
            } else {
                for (uint32_t ci : open) apart[ci] = 1u;
            }
        }
    }
    // Columns hanging from different limbs (anchors neither ancestor nor descendant of each other, e.g. a coat hem around
    // both legs) are separate flaps: the sheet is cut between them into open sheets, one per limb, so a stride does not
    // stretch the cloth across the legs (Core S3). A flared ring is cut at its openings the same way. A piece of a single
    // column falls back to a chain.
    auto is_ancestor = [&](int32_t a, int32_t b) {  // a is b or above it
        for (int32_t x = b; x >= 0; x = sk.bones[static_cast<size_t>(x)].parent)
            if (x == a) return true;
        return false;
    };
    const bool no_cut = sheet_experiment(kSheetNoLimbCut);
    auto same_limb = [&](uint32_t ca, uint32_t cb) {
        if (no_cut) return true;
        const int32_t a = anchor_of(ca), b = anchor_of(cb);
        return is_ancestor(a, b) || is_ancestor(b, a);
    };
    // ca and the column cb after it stay in one piece
    auto joined = [&](uint32_t ca, uint32_t cb) { return apart[ca] == 0u && same_limb(ca, cb); };
    for (Cand& cd : cands) {
        SheetGroup& g = cd.g;
        const size_t n = g.chains.size();
        size_t start = n;  // first column after a cut
        for (size_t k = 0; k < n; ++k) {
            const size_t prev = (k + n - 1) % n;
            if ((g.ring || k > 0) && !joined(g.chains[prev], g.chains[k])) {
                chains[g.chains[prev]].group_flags |= MIYURA_RIG_GROUP_FLAG_CUT_AFTER;
                if (start == n) start = k;
            }
        }
        if (cd.reason != MIYURA_RIG_RETREAT_NONE) continue;
        if (start == n) {  // cut pieces of earlier rings may have used up the sheets
            if (groups.size() < MIYURA_MAX_SHEETS) groups.push_back(g);
            else
                for (uint32_t ci : g.chains) reason[ci] = MIYURA_RIG_RETREAT_SHEET_LIMIT;
            continue;
        }
        std::vector<uint32_t> order;
        if (g.ring) {
            for (size_t k = 0; k < n; ++k) order.push_back(g.chains[(start + k) % n]);
        } else {
            order = g.chains;
        }
        size_t i = 0;
        while (i < order.size()) {
            size_t j = i + 1;
            while (j < order.size() && joined(order[j - 1], order[j])) ++j;
            if (j - i >= 2 && groups.size() < MIYURA_MAX_SHEETS) {
                SheetGroup piece;
                piece.ring = false;
                piece.ring_piece = g.ring;
                piece.preset = g.preset;
                piece.chains.assign(order.begin() + static_cast<std::ptrdiff_t>(i), order.begin() + static_cast<std::ptrdiff_t>(j));
                groups.push_back(std::move(piece));
            } else {
                const uint32_t why = j - i >= 2 ? MIYURA_RIG_RETREAT_SHEET_LIMIT : MIYURA_RIG_RETREAT_LIMB_CUT_SINGLE;
                for (size_t a = i; a < j; ++a) reason[order[a]] = why;
            }
            i = j;
        }
    }
    in_sheet.assign(chains.size(), 0);
    for (const SheetGroup& g : groups)
        for (uint32_t ci : g.chains) in_sheet[ci] = 1;
    for (uint32_t ci : cloth_chains) {
        if (in_sheet[ci]) continue;
        const uint32_t fabric = ps.presets[static_cast<size_t>(eff[ci])].fabric;
        chains[ci].skip_reason = MIYURA_RIG_SKIP_SHEET_MISMATCH;
        chains[ci].retreat_reason = reason[ci] != MIYURA_RIG_RETREAT_NONE ? reason[ci] : MIYURA_RIG_RETREAT_TOO_FEW_COLUMNS;
        // plain chain; -1 = nothing to fall back to
        eff[ci] = in.v2_asset ? fallback_preset(fabric) : strip_preset_for(ps, ps.presets[static_cast<size_t>(eff[ci])]);
    }
}

}  // namespace miyura_rig
