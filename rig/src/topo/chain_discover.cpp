// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <utility>

#include "text/names.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

void chain_node_positions(const Skeleton& sk, const ChainTopo& c, std::vector<V3>& out) {
    out.clear();
    for (uint32_t b : c.bones) out.push_back(v3(sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]));
    if (c.tail_node && !c.bones.empty()) {
        const Bone& t = c.tail_bone >= 0 ? sk.bones[static_cast<size_t>(c.tail_bone)] : sk.bones[c.bones.back()];
        if (c.tail_bone >= 0) out.push_back(v3(t.head[0], t.head[1], t.head[2]));
        else out.push_back(v3(t.tail[0], t.tail[1], t.tail[2]));
    }
}

namespace {

struct Ctx {
    const Skeleton& sk;
    const BodyFrame& fr;
    std::vector<uint8_t> blocked;    // core or name-hinted non-physical
    std::vector<uint8_t> eligible;   // chain material
    std::vector<uint32_t> sub_count; // eligible bones in subtree
};

void finish_chain(const Skeleton& sk, ChainTopo& c) {
    // Leading zero-length offset bones (head coincides with the next bone's head, e.g. VRoid "Skirt*0" roots) carry no
    // segment: hand them to the anchor so the chain starts at the first bone that spans length.
    auto head_of = [&](uint32_t b) { return v3(sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]); };
    while (c.bones.size() >= 2 && len3(head_of(c.bones[1]) - head_of(c.bones[0])) < kMinSegmentLength) {
        c.anchor_bone = static_cast<int32_t>(c.bones[0]);
        c.bones.erase(c.bones.begin());
    }
    c.node_count = static_cast<uint32_t>(c.bones.size());
    c.tail_node = false;
    const Bone& last = sk.bones[c.bones.back()];
    const bool tail_ok = c.tail_bone >= 0 ? len3(head_of(static_cast<uint32_t>(c.tail_bone)) - head_of(c.bones.back())) > kMinSegmentLength
                                          : last.length > kMinSegmentLength && !last.tail_unknown;
    if (tail_ok) {
        c.tail_node = true;
        c.node_count += 1;
    }
    c.total_length = 0.0;
    std::vector<V3> pos;
    chain_node_positions(sk, c, pos);
    uint32_t zero = 0;
    for (size_t i = 1; i < pos.size(); ++i) {
        const double d = len3(pos[i] - pos[i - 1]);
        c.total_length += d;
        if (d < kMinSegmentLength) ++zero;
    }
    if (c.node_count < 2) c.skip_reason = MIYURA_RIG_SKIP_TOO_SHORT;
    else if (c.node_count > MIYURA_MAX_NODES_PER_CHAIN) c.skip_reason = MIYURA_RIG_SKIP_TOO_LONG;
    else if (zero) c.skip_reason = MIYURA_RIG_SKIP_ZERO_SEGMENT;
}

void walk(Ctx& cx, uint32_t start, int32_t anchor, std::vector<ChainTopo>& out) {
    const Skeleton& sk = cx.sk;
    std::vector<uint32_t> path;
    uint32_t cur = start;
    for (;;) {
        path.push_back(cur);
        uint32_t primary = kNoBone;
        std::vector<uint32_t> strong;
        for (uint32_t k : sk.children[cur]) {
            if (!cx.eligible[k]) continue;
            if (cx.sub_count[k] >= 2) strong.push_back(k);
            if (primary == kNoBone || cx.sub_count[k] > cx.sub_count[primary]) primary = k;
        }
        if (primary == kNoBone) break;
        for (uint32_t k : strong)
            if (k != primary) {
                // a side branch starts its own chain anchored at the current bone
                walk(cx, k, static_cast<int32_t>(cur), out);
            }
        cur = primary;
    }
    ChainTopo c;
    c.bones = path;
    c.anchor_bone = anchor;
    finish_chain(sk, c);
    // TODO: a strand of a single bone with its own tail is skipped here, though a trimmed one (one bone and a cut weightless
    // end) is simulated. In the model survey 169 of 702 skinned models have nothing but such strands and fail to build.
    if (c.bones.size() < 2 && c.skip_reason == 0) c.skip_reason = MIYURA_RIG_SKIP_TOO_SHORT;
    out.push_back(std::move(c));
}

void start_here(Ctx& cx, uint32_t b, std::vector<ChainTopo>& out) {
    const Skeleton& sk = cx.sk;
    std::vector<uint32_t> strong;
    for (uint32_t k : sk.children[b])
        if (cx.eligible[k] && cx.sub_count[k] >= 2) strong.push_back(k);
    if (strong.size() >= 2) {
        // group root: it only anchors; every strong child starts a chain
        for (uint32_t k : strong) walk(cx, k, static_cast<int32_t>(b), out);
    } else {
        walk(cx, b, sk.bones[b].parent, out);
    }
}

// PMX mode: a chain follows the jointed dynamic bodies; at a fork the child with the larger linked subtree continues
// and every other linked child starts its own chain anchored at the fork bone.
void pmx_walk(const Skeleton& sk, const PmxTopo& t, const std::vector<uint32_t>& sub, uint32_t start, int32_t anchor,
              std::vector<ChainTopo>& out) {
    std::vector<uint32_t> path;
    uint32_t cur = start;
    for (;;) {
        path.push_back(cur);
        uint32_t primary = kNoBone;
        for (uint32_t k : sk.children[cur])
            if (t.linked[k] && (primary == kNoBone || sub[k] > sub[primary])) primary = k;
        if (primary == kNoBone) break;
        for (uint32_t k : sk.children[cur])
            if (t.linked[k] && k != primary) pmx_walk(sk, t, sub, k, static_cast<int32_t>(cur), out);
        cur = primary;
    }
    ChainTopo c;
    c.bones = path;
    c.anchor_bone = anchor;
    finish_chain(sk, c);
    out.push_back(std::move(c));
}

// Bones that a physical and a non-physical rule both name (Hair_Root, Skirt_Offset, but also Hair_IK, Skirt_Ctrl) are held back,
// except where that costs a strand its physics. The names do not tell the two kinds apart, their place does:
// - it carries skin, so it is a part of the garment (a control carries none);
// - it sits inside a strand, between two bones of it: without it every piece can be too short to swing;
// - it is the only thing above a strand of a single bone, which is no chain by itself.
// Everything else stays held: goals and handles beside or below a strand, and a root over a strand that stands without it, which
// would only gain a hinge above its first bone. In the model survey 391 bones have such names, half of them offset bones.
void release_named_twice(const std::vector<uint8_t>& twice, Ctx& cx) {
    const Skeleton& sk = cx.sk;
    const BodyFrame& fr = cx.fr;
    const bool skin = fr.skin_known && fr.own_verts.size() == sk.bones.size();
    auto children = [&](uint32_t b, uint32_t& last) {
        uint32_t n = 0;
        for (uint32_t k : sk.children[b])
            if (cx.eligible[k]) {
                ++n;
                last = k;
            }
        return n;
    };
    uint32_t k = 0, unused = 0;
    for (uint32_t b : sk.topo) {  // parents first
        if (!twice[b]) continue;
        const int32_t p = sk.bones[b].parent;
        const bool inside = p >= 0 && cx.eligible[static_cast<size_t>(p)] && children(b, k) > 0;
        if (inside || (skin && fr.own_verts[b] > 0u)) cx.eligible[b] = 1;
    }
    for (uint32_t b : sk.topo)
        if (twice[b] && !cx.eligible[b] && children(b, k) == 1u && children(k, unused) == 0u) cx.eligible[b] = 1;
}

// The end marker bit if the skeleton's markers can be believed, else 0. A tip has no child bone: an exporter that marks most
// of the weighted bones that do have children (a converted game model with no tails set) says nothing with the mark, and
// obeying it would leave the model without a single chain. One model of the survey is like that (0.72 of those bones
// marked, the next 0.31).
uint32_t end_marks(const Skeleton& sk, const BodyFrame& fr) {
    if (!fr.skin_known || fr.own_verts.size() != sk.bones.size()) return MIYURA_RIG_BONE_IS_END;
    uint32_t parents = 0, marked = 0;
    for (size_t b = 0; b < sk.bones.size(); ++b) {
        if (sk.children[b].empty() || fr.own_verts[b] == 0u) continue;
        ++parents;
        if ((sk.bones[b].flags & MIYURA_RIG_BONE_IS_END) != 0u) ++marked;
    }
    return parents >= 8u && 2u * marked > parents ? 0u : MIYURA_RIG_BONE_IS_END;
}

// Zero-weight ends (old 0508-4 / 0513 / 0519). A bone whose whole subtree carries no skin vertex moves nothing:
// - trailing such bones are cut off the chain end; the first one cut still gives the tail node (its head), so a weightless
//   end bone supplies the end geometry without being simulated;
// - a chain whose root subtree carries no skin (no skin contribution, no skinned descendant) is skipped (SKIP_NO_SKIN).
// Only with a known skin; explicit chains are left as given: manual roots, declared assets, PMX bodies, and chains whose
// last bone carries a host end marker (MIYURA_RIG_BONE_IS_END child, e.g. a PMX tip bone): the author fixed that extent.
void trim_weightless(const Skeleton& sk, const BodyFrame& fr, const Overrides& ov, uint32_t end_flag,
                     std::vector<ChainTopo>& chains) {
    const size_t n = sk.bones.size();
    if (!fr.skin_known || fr.own_verts.size() != n) return;
    std::vector<uint32_t> sub(n, 0);
    for (size_t t = n; t-- > 0;) {
        const uint32_t b = sk.topo[t];
        sub[b] = fr.own_verts[b];
        for (uint32_t k : sk.children[b]) sub[b] += sub[k];
    }
    for (ChainTopo& c : chains) {
        if (c.bones.empty() || (c.flags & MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED) != 0u) continue;
        bool named = false;  // a manual root inside an automatic chain keeps that chain as discovered
        for (uint32_t r : ov.add_roots)
            for (uint32_t b : c.bones)
                if (b == r) named = true;
        if (named) continue;
        bool marked = false;
        for (uint32_t k : sk.children[c.bones.back()])
            if ((sk.bones[k].flags & end_flag) != 0u) marked = true;
        if (marked) continue;
        size_t keep = c.bones.size();
        while (keep > 0 && sub[c.bones[keep - 1]] == 0u) --keep;
        if (keep == c.bones.size()) continue;
        if (keep == 0) {
            if (c.skip_reason == 0u) c.skip_reason = MIYURA_RIG_SKIP_NO_SKIN;
            continue;
        }
        c.trimmed_bones = static_cast<uint32_t>(c.bones.size() - keep);
        c.tail_bone = static_cast<int32_t>(c.bones[keep]);
        c.bones.resize(keep);
        const uint32_t prev = c.skip_reason;
        c.skip_reason = 0u;
        finish_chain(sk, c);
        // geometric skips follow the new shape; any other reason (user, sheet) stays
        if (prev != MIYURA_RIG_SKIP_TOO_SHORT && prev != MIYURA_RIG_SKIP_TOO_LONG && prev != MIYURA_RIG_SKIP_ZERO_SEGMENT &&
            c.skip_reason == 0u)
            c.skip_reason = prev;
    }
}

// A breast swings as one piece: of the two or three bones a model may give it, the first is the pendulum and the others ride
// on it. As a chain of its own the usual shape (forward, then down) never settles (TODO in gravity_share, core_desc.cpp).
void one_piece_breasts(const Skeleton& sk, const PresetSet& presets, std::vector<ChainTopo>& chains) {
    for (ChainTopo& c : chains) {
        if (c.skip_reason != 0u || c.bones.size() < 2 || c.bones.size() > 3 || c.preset_index < 0) continue;
        if ((c.flags & MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED) != 0u) continue;
        if (presets.presets[static_cast<size_t>(c.preset_index)].category != MIYURA_RIG_CATEGORY_BREAST) continue;
        c.trimmed_bones += static_cast<uint32_t>(c.bones.size()) - 1u;
        c.tail_bone = static_cast<int32_t>(c.bones[1]);
        c.bones.resize(1);
        finish_chain(sk, c);
    }
}

void discover_pmx(const Skeleton& sk, const PmxTopo& t, std::vector<ChainTopo>& chains) {
    const size_t n = sk.bones.size();
    std::vector<uint32_t> sub(n, 0);
    for (size_t i = n; i-- > 0;) {
        const uint32_t b = sk.topo[i];
        if (t.rep[b] < 0) continue;
        sub[b] = 1;
        for (uint32_t k : sk.children[b])
            if (t.linked[k]) sub[b] += sub[k];
    }
    for (uint32_t b : sk.topo) {
        if (t.rep[b] < 0 || t.linked[b]) continue;  // a chain root: dynamic, not linked to its parent
        const int32_t anchor = t.anchor[b] >= 0 ? t.anchor[b] : sk.bones[b].parent;
        pmx_walk(sk, t, sub, b, anchor, chains);
    }
}

}  // namespace

void discover_chains(const Skeleton& sk, const BodyFrame& fr, const RuleSet* rules, bool strip_names, const PresetSet& presets,
                     const Overrides& ov, std::vector<ChainTopo>& chains, const PmxTopo* pmx) {
    chains.clear();
    const size_t n = sk.bones.size();
    Ctx cx{sk, fr, std::vector<uint8_t>(n, 0), std::vector<uint8_t>(n, 0), std::vector<uint32_t>(n, 0)};
    std::vector<uint8_t> rule_phys(n, 0), named_twice(n, 0);
    const uint32_t end_flag = end_marks(sk, fr);
    for (size_t b = 0; b < n; ++b) {
        if (!fr.core.empty() && fr.core[b]) cx.blocked[b] = 1;
        if (!fr.structural.empty() && fr.structural[b]) cx.blocked[b] = 1;
        if ((sk.bones[b].flags & (MIYURA_RIG_BONE_HAS_ANIMATION | end_flag)) != 0u) cx.blocked[b] = 1;
        if (!strip_names && rules) {
            const NormalizedName nn = normalize_name(sk.bones[b].name);
            if (!rules->rules.empty() && match_rules(*rules, nn).matched) {
                rule_phys[b] = 1;
            }
            if (!rules->non_physical.empty() && match_non_physical(*rules, nn).matched) {
                const bool ex = !fr.excluded.empty() && fr.excluded[b];
                const bool driven = (sk.bones[b].flags & MIYURA_RIG_BONE_HAS_CONSTRAINT) != 0u;
                named_twice[b] = rule_phys[b] && !cx.blocked[b] && !ex && !driven ? 1 : 0;
                cx.blocked[b] = 1;
            }
        }
        // Structural constraints (IK, copy rotation/location, limits) mark rig-driven bones unless explicitly matched as physical.
        if ((sk.bones[b].flags & MIYURA_RIG_BONE_HAS_CONSTRAINT) != 0u && !rule_phys[b]) cx.blocked[b] = 1;
        const bool ex = !fr.excluded.empty() && fr.excluded[b];
        cx.eligible[b] = (!cx.blocked[b] && !ex) ? 1 : 0;
    }
    // Safety gate when humanoid body topology was not recognized: never convert an entire unrecognized skeleton
    // into physics chains. Only what a physical naming rule matched is kept, with its subtrees; without a match, or with the
    // names switched off, nothing is, and the user names the roots. In the model survey such skeletons are bodies in loose
    // pieces, whose shins, arms and fingers would swing.
    if (!fr.human) {
        std::vector<uint8_t> in_phys(n, 0);
        for (uint32_t b : sk.topo) {
            const int32_t p = sk.bones[b].parent;
            if (rule_phys[b] || (p >= 0 && in_phys[static_cast<size_t>(p)] && !cx.blocked[b])) in_phys[b] = 1;
        }
        for (size_t b = 0; b < n; ++b)
            if (!in_phys[b]) cx.eligible[b] = 0;
    }
    release_named_twice(named_twice, cx);
    for (size_t t = n; t-- > 0;) {
        const uint32_t b = sk.topo[t];
        cx.sub_count[b] = cx.eligible[b] ? 1u : 0u;
        for (uint32_t c : sk.children[b]) cx.sub_count[b] += cx.sub_count[c];
    }
    if (pmx != nullptr) discover_pmx(sk, *pmx, chains);
    for (uint32_t b : sk.topo) {
        if (ov.only_declared || pmx != nullptr) break;
        if (!cx.eligible[b]) continue;
        const int32_t p = sk.bones[b].parent;
        if (p >= 0 && cx.eligible[static_cast<size_t>(p)]) continue;  // reached through its parent
        // parent is core / blocked / absent; excluded subtrees never reach here
        if (p >= 0 && !fr.excluded.empty() && fr.excluded[static_cast<size_t>(p)]) continue;
        start_here(cx, b, chains);
    }

    // manual additions
    for (uint32_t b : ov.add_roots) {
        if (b >= n || pmx != nullptr) continue;
        bool used = false;
        for (const ChainTopo& c : chains)
            for (uint32_t x : c.bones)
                if (x == b) used = true;
        if (used) continue;
        // path along the largest subtree regardless of eligibility
        ChainTopo c;
        uint32_t cur = b;
        for (;;) {
            c.bones.push_back(cur);
            uint32_t pick = kNoBone;
            for (uint32_t k : sk.children[cur])
                if (pick == kNoBone || sk.children[k].size() >= sk.children[pick].size()) pick = k;
            if (pick == kNoBone) break;
            cur = pick;
        }
        c.anchor_bone = sk.bones[b].parent;
        c.flags |= MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED;
        finish_chain(sk, c);
        chains.push_back(std::move(c));
    }
    if (pmx == nullptr && !ov.only_declared) trim_weightless(sk, fr, ov, end_flag, chains);
    for (ChainTopo& c : chains) {
        for (uint32_t r : ov.remove_roots)
            if (c.bones[0] == r) c.skip_reason = MIYURA_RIG_SKIP_USER;
        for (uint32_t r : ov.collision_disabled)
            if (c.bones[0] == r) {
                c.collision_enabled = false;
                c.flags |= MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
            }
        if (c.anchor_bone >= 0 && static_cast<size_t>(c.anchor_bone) < fr.zone.size())
            c.anchor_zone = fr.zone[static_cast<size_t>(c.anchor_bone)];
    }
    assign_presets(sk, fr, rules, strip_names, presets, ov, chains);
    if (pmx == nullptr && !ov.only_declared) one_piece_breasts(sk, presets, chains);
}

}  // namespace miyura_rig
