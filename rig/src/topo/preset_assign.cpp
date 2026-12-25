// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>

#include "text/names.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

int32_t pick_named(const PresetSet& ps, const char* name, uint32_t solver) {
    int32_t i = ps.find(name);
    if (i >= 0) return i;
    for (size_t k = 0; k < ps.presets.size(); ++k)
        if (ps.presets[k].solver_kind == solver) return static_cast<int32_t>(k);
    return -1;
}

double max_gap_deg(std::vector<double>& ang) {
    // angles are in [0, 360); returns the largest circular gap in degrees
    std::sort(ang.begin(), ang.end());
    double gap = 0.0;
    for (size_t i = 0; i + 1 < ang.size(); ++i) gap = max_d(gap, ang[i + 1] - ang[i]);
    gap = max_d(gap, ang.front() + 360.0 - ang.back());
    return gap;
}

}  // namespace

void assign_presets(const Skeleton& sk, const BodyFrame& fr, const RuleSet* rules, bool strip_names, const PresetSet& presets,
                    const Overrides& ov, std::vector<ChainTopo>& chains) {
    const double H = fr.valid ? fr.H : 1.7;
    const V3 up = fr.up;
    const V3 lat = fr.lat;
    V3 head_c = v3(0.0, 0.0, 0.0);
    if (fr.head >= 0) {
        const Bone& hb = sk.bones[static_cast<size_t>(fr.head)];
        head_c = v3(hb.head[0], hb.head[1], hb.head[2]);
    }
    const double head_lat = dot3(head_c, lat);

    struct Feat { double root_y, len, dir_y, root_lat, az; V3 root; };
    std::vector<Feat> feat(chains.size());
    for (size_t i = 0; i < chains.size(); ++i) {
        const ChainTopo& c = chains[i];
        std::vector<V3> pos;
        chain_node_positions(sk, c, pos);
        Feat f{};
        f.root = pos.front();
        f.root_y = dot3(pos.front(), up);
        f.len = c.total_length;
        const V3 d = pos.back() - pos.front();
        const double dl = len3(d);
        f.dir_y = dl > 1.0e-9 ? dot3(d, up) / dl : 0.0;
        f.root_lat = dot3(pos.front(), lat) - head_lat;
        feat[i] = f;
    }

    // closed-ring / open-sheet cloth detection among torso-anchored hanging chains
    std::vector<int8_t> cloth(chains.size(), 0);  // 1 = closed ring, 2 = open sheet
    {
        std::vector<size_t> cand;
        for (size_t i = 0; i < chains.size(); ++i) {
            const ChainTopo& c = chains[i];
            if (c.skip_reason != 0 || c.bones.size() < 3) continue;
            if (feat[i].dir_y > -0.5 || feat[i].len < 0.08 * H) continue;
            if (c.anchor_zone != MIYURA_RIG_ZONE_LAYER_TORSO_LEG && c.anchor_zone != 0u) continue;
            cand.push_back(i);
        }
        std::vector<uint8_t> used(chains.size(), 0);
        for (size_t a : cand) {
            if (used[a]) continue;
            std::vector<size_t> grp;
            for (size_t b : cand)
                if (!used[b] && abs_d(feat[a].root_y - feat[b].root_y) <= 0.10 * H) grp.push_back(b);
            if (grp.size() < 3) continue;
            // closed ring test: azimuth coverage around the centroid in the plane perpendicular to up
            V3 ctr = v3(0.0, 0.0, 0.0);
            for (size_t b : grp) ctr = ctr + feat[b].root;
            ctr = (1.0 / static_cast<double>(grp.size())) * ctr;
            const V3 fwd = cross3(up, lat);
            std::vector<double> ang;
            for (size_t b : grp) {
                const V3 d = feat[b].root - ctr;
                const double x = dot3(d, lat), z = dot3(d, fwd);
                double a_deg = static_cast<double>(miyura::atan2_f32(static_cast<float>(z), static_cast<float>(x))) * 57.29577951308232;
                if (a_deg < 0.0) a_deg += 360.0;
                ang.push_back(a_deg);
            }
            const bool ring = grp.size() >= 6 && max_gap_deg(ang) <= 140.0;
            for (size_t b : grp) {
                cloth[b] = ring ? 1 : 2;
                used[b] = 1;
            }
        }
    }

    for (size_t i = 0; i < chains.size(); ++i) {
        ChainTopo& c = chains[i];
        if (c.skip_reason == MIYURA_RIG_SKIP_TOO_SHORT || c.skip_reason == MIYURA_RIG_SKIP_TOO_LONG ||
            c.skip_reason == MIYURA_RIG_SKIP_ZERO_SEGMENT)
            continue;
        int32_t pi = -1;
        bool forced = false;
        for (const Overrides::Pre& p : ov.preset)
            if (p.root == c.bones[0]) {
                pi = p.preset;
                forced = true;
            }
        if (!forced && !strip_names && rules && !rules->rules.empty()) {
            for (uint32_t b : c.bones) {
                const RuleMatch m = match_rules(*rules, normalize_name(sk.bones[b].name));
                if (m.matched) {
                    const int32_t idx = presets.find(rules->rules[static_cast<size_t>(m.rule_index)].preset);
                    if (idx >= 0) {
                        pi = idx;
                        c.rule_index = m.rule_index;
                        break;
                    }
                }
            }
        }
        if (!forced && pi < 0) {
            const Feat& f = feat[i];
            if (cloth[i] == 1) pi = pick_named(presets, "skirt", MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
            else if (cloth[i] == 2) pi = pick_named(presets, "cape", MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET);
            else if (c.anchor_zone == MIYURA_RIG_ZONE_LAYER_HEAD) {
                if (f.len < 0.05 * H) pi = pick_named(presets, "stiff_accessory", MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT);
                else if (abs_d(f.root_lat) >= 0.05 * H && f.len >= 0.12 * H && c.node_count >= 5)
                    pi = pick_named(presets, "twintail", MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
                else if (f.len >= 0.10 * H) pi = pick_named(presets, "long_hair", MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
                else pi = pick_named(presets, "short_hair", MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
            } else {
                if (f.len < 0.06 * H) pi = pick_named(presets, "accessory", MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT);
                else pi = pick_named(presets, "ribbon", MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON);
            }
        }
        if (pi < 0) {
            if (c.skip_reason == 0) c.skip_reason = forced ? MIYURA_RIG_SKIP_USER : MIYURA_RIG_SKIP_NO_PRESET;
        } else if (pi >= 0 && pi < static_cast<int32_t>(presets.presets.size())) {
            c.preset_index = pi;
            if (forced && c.skip_reason == MIYURA_RIG_SKIP_NO_SKIN) c.skip_reason = 0;  // explicit preset keeps a weightless chain
        }
    }
}

}  // namespace miyura_rig
