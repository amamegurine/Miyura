// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "build/build_internal.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

namespace {

constexpr double kPi = 3.14159265358979323846;

uint32_t enc(uint32_t e, uint32_t f, float v) { return ext_encode(ext_def(e).chain_fields[f], v); }

uint32_t requested_category(const ModelInputs& in, const ChainTopo& t) {
    if (t.preset_index < 0) return MIYURA_RIG_CATEGORY_COUNT;
    return in.presets->presets[static_cast<size_t>(t.preset_index)].category;
}

const ChainTopo& topo_of(const std::vector<ChainTopo>& chains, const BuiltModel& m, uint32_t c) {
    return chains[m.bodies[c].src_chains[0]];
}

// Closest rest distance between two chains' nodes minus both largest node radii (negative: overlapping at rest).
double clearance(const BuiltModel& m, uint32_t a, uint32_t b) {
    const BuiltBody& A = m.bodies[a];
    const BuiltBody& B = m.bodies[b];
    double d = 1.0e30;
    for (const V3& p : A.rest)
        for (const V3& q : B.rest) d = std::min(d, len3(p - q));
    double ra = 0.0, rb = 0.0;
    for (double r : A.node_radius) ra = std::max(ra, r);
    for (double r : B.node_radius) rb = std::max(rb, r);
    return d - ra - rb;
}

}  // namespace

void x5_auto_record(const ModelInputs& in, uint32_t* r) {
    // thresholds from an allowed speed, an allowed turn rate, the frame interval and the character size
    const double T = static_cast<double>(in.nominal_frame_dt);
    const double H = (in.fr && in.fr->valid && in.fr->H > 0.0) ? in.fr->H : 1.6;
    // In a dance and a gymnastics clip the bones hair and skirts hang from turn at up to 22 rad/s, a wrist at 40; a
    // cut of 0.4 m or 60 degrees between two frames at 30 fps is 12 m/s or 31 rad/s. These values fire on every cut
    // tried, from 0.4 m or 60 degrees up, and on 13 frames of the clips, none of them on hair or skirts.
    const double v_allow = 10.0 * (H / 1.6);  // m/s
    const double w_allow = 8.0 * kPi;         // rad/s
    const double t_fade = 0.25;               // s; 0.1 and 0.5 settle no sooner
    const double thr_t = v_allow * T;
    const double thr_r = std::min(kPi, std::max(1.0e-3, w_allow * T));
    // round half up; the epsilon keeps 0.25 s at a float 1/30 s (7.4999998) on 8 frames
    const double fade = std::min(600.0, std::max(1.0, std::floor(t_fade / T + 0.5 + 1.0e-6)));
    r[0] = enc(1u, 0u, -1.0f);  // translation_ratio: inherit
    r[1] = enc(1u, 1u, -1.0f);  // rotation_ratio
    r[2] = enc(1u, 2u, -1.0f);  // inertia_cap
    r[3] = enc(1u, 3u, 0.0f);   // blend_weight 0: no reference (as in 0.1.1)
    r[4] = enc(1u, 4u, static_cast<float>(thr_t));
    r[5] = enc(1u, 5u, static_cast<float>(std::min(thr_r, static_cast<double>(3.14159274f))));
    r[6] = 0xFFFFFFFFu;         // reference slot: none
    r[7] = enc(1u, 6u, 3.0f);   // jump_policy 3: fade in over several frames
    r[8] = enc(1u, 7u, static_cast<float>(fade));
}

void x9_auto(const ModelInputs& in, const std::vector<ChainTopo>& chains, const BuiltModel& m, X9Auto& out) {
    const uint32_t M = m.chain_count;
    out = X9Auto();
    out.group.assign(M, 0u);
    out.collide.assign(M, 0u);
    out.flags.assign(M, 0u);
    out.has.assign(M, 0u);
    // ---- 1. groups: one bit per skirt candidate group (loose skirt chains share one), four hair quadrants, ribbons
    enum Kind : uint8_t { NONE, SKIRT, HAIR, RIBBON };
    std::vector<uint8_t> kind(M, NONE);
    std::vector<int32_t> part(M, -1);  // skirt: group id (-1 loose); hair: quadrant 0..3
    const BodyFrame& fr = *in.fr;
    const Skeleton& sk = *in.sk;
    V3 head = v3(0.0, 0.0, 0.0);
    if (fr.head >= 0) {
        const float* h = sk.bones[static_cast<size_t>(fr.head)].head;
        head = v3(h[0], h[1], h[2]);
    }
    const V3 fwd = cross3(fr.up, fr.lat);
    for (uint32_t c = 0; c < M; ++c) {
        if (body_preset(*in.presets, m, m.bodies[c]).ext_set[2] != 0u) continue;  // user x9
        const ChainTopo& t = topo_of(chains, m, c);
        const uint32_t cat = requested_category(in, t);
        if (cat == MIYURA_RIG_CATEGORY_SKIRT) {
            kind[c] = SKIRT;
            part[c] = t.group_column >= 0 ? t.group_id : -1;  // left out of its group (row mismatch): loose
        } else if (cat == MIYURA_RIG_CATEGORY_HAIR) {
            kind[c] = HAIR;
            const V3 d = m.bodies[c].rest[0] - head;
            const double l = dot3(d, fr.lat), f = dot3(d, fwd);
            part[c] = std::fabs(f) >= std::fabs(l) ? (f >= 0.0 ? 0 : 1) : (l >= 0.0 ? 2 : 3);
        } else if (cat == MIYURA_RIG_CATEGORY_RIBBON) {
            kind[c] = RIBBON;
        }
    }
    // skirt groups ordered by mean root height (top first); merged with their height neighbour past 32 bits
    struct SG {
        int32_t id;
        double h;
        std::vector<int32_t> ids;  // candidate groups merged into this bit
        bool ring;
        uint32_t cols;
    };
    std::vector<SG> sg;
    for (uint32_t c = 0; c < M; ++c) {
        if (kind[c] != SKIRT) continue;
        size_t k = 0;
        while (k < sg.size() && sg[k].id != part[c]) ++k;
        if (k == sg.size()) {
            const ChainTopo& t = topo_of(chains, m, c);
            sg.push_back({part[c], 0.0, {part[c]}, part[c] >= 0 && (t.group_flags & MIYURA_RIG_GROUP_FLAG_CLOSED) != 0u, 0u});
        }
        sg[k].h += dot3(m.bodies[c].rest[0], fr.up);
        ++sg[k].cols;
    }
    for (SG& g : sg) g.h /= static_cast<double>(g.cols);
    std::stable_sort(sg.begin(), sg.end(), [](const SG& a, const SG& b) { return a.h > b.h; });
    bool quad_used[4] = {false, false, false, false};
    bool ribbon_used = false;
    for (uint32_t c = 0; c < M; ++c) {
        if (kind[c] == HAIR) quad_used[part[c]] = true;
        if (kind[c] == RIBBON) ribbon_used = true;
    }
    uint32_t fixed_bits = ribbon_used ? 1u : 0u;
    for (bool u : quad_used) fixed_bits += u ? 1u : 0u;
    while (!sg.empty() && sg.size() + fixed_bits > 32u) {
        size_t best = 0;
        for (size_t k = 1; k + 1 < sg.size(); ++k)
            if (sg[k].h - sg[k + 1].h < sg[best].h - sg[best + 1].h) best = k;
        SG& a = sg[best];
        SG& b = sg[best + 1];
        a.h = (a.h * a.cols + b.h * b.cols) / static_cast<double>(a.cols + b.cols);
        a.cols += b.cols;
        a.ids.insert(a.ids.end(), b.ids.begin(), b.ids.end());
        a.ring = false;  // two rings in one bit are no longer one ring
        sg.erase(sg.begin() + static_cast<std::ptrdiff_t>(best + 1));
        ++out.merged;
    }
    uint32_t next = 0;
    std::vector<uint32_t> sbit(sg.size());
    for (size_t k = 0; k < sg.size(); ++k) sbit[k] = 1u << next++;
    uint32_t qbit[4] = {0u, 0u, 0u, 0u};
    for (int q = 0; q < 4; ++q)
        if (quad_used[q]) qbit[q] = 1u << next++;
    const uint32_t rbit = ribbon_used ? (1u << next++) : 0u;
    uint32_t all_skirt = 0u;
    for (uint32_t b : sbit) all_skirt |= b;
    const uint32_t all_other = qbit[0] | qbit[1] | qbit[2] | qbit[3] | rbit;
    auto skirt_slot = [&](int32_t gid) -> size_t {
        for (size_t k = 0; k < sg.size(); ++k)
            for (int32_t x : sg[k].ids)
                if (x == gid) return k;
        return 0;
    };
    // ---- 2. masks: hair / ribbon <-> skirt; skirt groups with each other, not within; 4. segment tests skirt-skirt;
    //         5. shell on closed skirt groups of 4 columns or more
    for (uint32_t c = 0; c < M; ++c) {
        if (kind[c] == NONE) continue;
        out.has[c] = 1u;
        if (kind[c] == SKIRT) {
            const size_t k = skirt_slot(part[c]);
            out.group[c] = sbit[k];
            out.collide[c] = all_other | (all_skirt & ~sbit[k]);
            out.flags[c] = 1u;  // segment test (initial: skirt with skirt)
            if (sg[k].ring && sg[k].cols >= 4u) out.flags[c] |= 2u;
        } else {
            out.group[c] = kind[c] == HAIR ? qbit[part[c]] : rbit;
            out.collide[c] = all_skirt;
        }
    }
    // ---- 3. group gate: a hair quadrant / the ribbons and a skirt group that are far apart at rest stop colliding
    constexpr double kGateMargin = 0.03;  // m (initial)
    struct Gate {
        uint32_t other_bit, skirt_bit;
        double gap;
    };
    std::vector<Gate> gates;
    const uint32_t others[5] = {qbit[0], qbit[1], qbit[2], qbit[3], rbit};
    for (uint32_t ob : others) {
        if (ob == 0u) continue;
        for (uint32_t sb : sbit) {
            double gap = 1.0e30;
            for (uint32_t a = 0; a < M; ++a) {
                if (!out.has[a] || out.group[a] != ob) continue;
                for (uint32_t b = 0; b < M; ++b)
                    if (out.has[b] && out.group[b] == sb) gap = std::min(gap, clearance(m, a, b));
            }
            gates.push_back({ob, sb, gap});
        }
    }
    auto cut = [&](uint32_t ob, uint32_t sb) {
        for (uint32_t c = 0; c < M; ++c) {
            if (!out.has[c]) continue;
            if (out.group[c] == ob) out.collide[c] &= ~sb;
            if (out.group[c] == sb) out.collide[c] &= ~ob;
        }
    };
    for (const Gate& g : gates)
        if (g.gap > kGateMargin) cut(g.other_bit, g.skirt_bit);
    // ---- 6. size: candidate chain pairs; past the limit drop skirt-skirt segment tests, then the farthest
    //         hair / ribbon <-> skirt pairs; still past it: keep and report
    constexpr uint64_t kPairLimit = 4096u;  // (initial)
    auto estimate = [&]() {
        uint64_t n = 0;
        for (uint32_t a = 0; a < M; ++a)
            for (uint32_t b = a + 1u; b < M; ++b)
                if (out.has[a] && out.has[b] &&
                    ((out.collide[a] & out.group[b]) != 0u || (out.collide[b] & out.group[a]) != 0u))
                    ++n;
        return n;
    };
    out.estimate = estimate();
    if (out.estimate > kPairLimit) {
        for (uint32_t c = 0; c < M; ++c)
            if (kind[c] == SKIRT) out.flags[c] &= ~1u;
        out.degraded |= kX9DegradeSegments;
        std::stable_sort(gates.begin(), gates.end(), [](const Gate& a, const Gate& b) { return a.gap > b.gap; });
        for (const Gate& g : gates) {
            if (out.estimate <= kPairLimit) break;
            if (g.gap > kGateMargin) continue;  // already cut
            cut(g.other_bit, g.skirt_bit);
            out.degraded |= kX9DegradeGroups;
            out.estimate = estimate();
        }
        if (out.estimate > kPairLimit) out.degraded |= kX9DegradeOverLimit;
    }
    // a chain left with nothing to collide with keeps its group bit only (others may still hit it)
}

bool x12_auto_record(const ModelInputs& in, const std::vector<ChainTopo>& chains, const BuiltModel& m, uint32_t c,
                     uint32_t* r) {
    const Preset& p = body_preset(*in.presets, m, m.bodies[c]);
    if (p.ext_set[3] != 0u) return false;  // the preset writes x12
    const uint32_t cat = requested_category(in, topo_of(chains, m, c));
    if (cat != MIYURA_RIG_CATEGORY_SKIRT && cat != MIYURA_RIG_CATEGORY_CAPE) return false;
    const BuiltBody& b = m.bodies[c];
    if (b.rows < 2u || b.seg_len.size() < b.rows || b.node_radius.size() < b.rows) return false;
    const double last = b.seg_len[b.rows - 1u];
    const double ext = std::min(0.05, std::max(0.005, 0.5 * last));  // m (initial)
    const bool ground = (m.core_chains[c].flags & MIYURA_CHAIN_FLAG_GROUND) != 0u;
    r[0] = c;
    r[1] = enc(3u, 0u, 2.0f);                                       // mode 2: proxy point past the last node
    r[2] = enc(3u, 1u, static_cast<float>(1u | (ground ? 2u : 0u)));  // static colliders, ground when the chain has it
    r[3] = enc(3u, 2u, static_cast<float>(ext));
    r[4] = enc(3u, 3u, static_cast<float>(b.node_radius[b.rows - 1u]));
    r[5] = enc(3u, 4u, 1.0f);                                       // max_push_ratio
    r[6] = enc(3u, 5u, 0.0f);                                       // axial_feedback
    return true;
}

}  // namespace miyura_rig
