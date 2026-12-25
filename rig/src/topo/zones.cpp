// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <functional>
#include <algorithm>

#include "topo/rigmodel.h"

namespace miyura_rig {

namespace {

struct Stats {
    uint32_t count = 0;       // bones in subtree
    uint32_t depth = 0;       // longest root-to-leaf path in bones
    double ymin = 0.0, ymax = 0.0;
    uint32_t verts = 0;       // own skin vertices summed over the subtree
};

struct LegCand {
    uint32_t bone = kNoBone;
    int32_t r1 = -1;          // immediate relay under pelvis hub (e.g. lower-body / hips split bone)
    int32_t r2 = -1;          // optional outer relay for 2-step split pelvis
};

double subtree_max_reach(const Skeleton& sk, uint32_t root, const V3& origin) {
    double best = 0.0;
    std::vector<uint32_t> stack{root};
    while (!stack.empty()) {
        const uint32_t b = stack.back();
        stack.pop_back();
        const Bone& bb = sk.bones[b];
        best = max_d(best, len3(v3(bb.head[0], bb.head[1], bb.head[2]) - origin));
        best = max_d(best, len3(v3(bb.tail[0], bb.tail[1], bb.tail[2]) - origin));
        for (uint32_t c : sk.children[b]) stack.push_back(c);
    }
    return best;
}

double subtree_max_abs_lat(const Skeleton& sk, uint32_t root, const V3& lat, double lat0, double& signed_far) {
    double best = 0.0;
    signed_far = 0.0;
    std::vector<uint32_t> stack{root};
    while (!stack.empty()) {
        const uint32_t b = stack.back();
        stack.pop_back();
        const Bone& bb = sk.bones[b];
        const double l0 = dot3(v3(bb.head[0], bb.head[1], bb.head[2]), lat) - lat0;
        const double l1 = dot3(v3(bb.tail[0], bb.tail[1], bb.tail[2]), lat) - lat0;
        if (abs_d(l0) > best) { best = abs_d(l0); signed_far = l0; }
        if (abs_d(l1) > best) { best = abs_d(l1); signed_far = l1; }
        for (uint32_t c : sk.children[b]) stack.push_back(c);
    }
    return best;
}

// From the first leg bone down to the tip: the lowest-reaching child each time, ties by skin.
std::vector<uint32_t> leg_path(const Skeleton& sk, const std::vector<Stats>& st, uint32_t leg) {
    std::vector<uint32_t> path;
    uint32_t cur = leg;
    for (;;) {
        path.push_back(cur);
        const auto& ch = sk.children[cur];
        if (ch.empty()) break;
        uint32_t pick = ch[0];
        for (uint32_t c : ch) {
            if (st[c].ymin < st[pick].ymin - 1.0e-4 ||
                (abs_d(st[c].ymin - st[pick].ymin) <= 1.0e-4 && st[c].verts > st[pick].verts))
                pick = c;
        }
        cur = pick;
    }
    return path;
}

// A copy of a leg (IK / FK / deform pair) runs along it: a bone of the branch sits on a joint further down the leg. A
// skirt column next to the hip joint starts at the same place and hangs as low, but passes the knee and ankle by. Over
// 50 character models the copies sit on those joints exactly, the columns mistaken for copies 0.11 H off.
bool follows_leg(const Skeleton& sk, const std::vector<uint32_t>& path, uint32_t root, double H) {
    auto head = [&](size_t b) { return v3(sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]); };
    std::vector<uint32_t> stack{root};
    while (!stack.empty()) {
        const uint32_t b = stack.back();
        stack.pop_back();
        for (uint32_t j : path)
            if (len3(head(j) - head(path[0])) > 0.1 * H && len3(head(b) - head(j)) <= 0.02 * H) return true;
        for (uint32_t c : sk.children[b]) stack.push_back(c);
    }
    return false;
}

void mark_subtree_excluded(const Skeleton& sk, uint32_t root, uint32_t zone, BodyFrame& fr) {
    std::vector<uint32_t> stack{root};
    while (!stack.empty()) {
        const uint32_t b = stack.back();
        stack.pop_back();
        fr.excluded[b] = 1;
        fr.zone[b] = static_cast<uint8_t>(zone);
        for (uint32_t c : sk.children[b]) stack.push_back(c);
    }
}

void mark_subtree(const Skeleton& sk, uint32_t root, std::vector<uint8_t>& mark) {
    std::vector<uint32_t> stack{root};
    while (!stack.empty()) {
        const uint32_t b = stack.back();
        stack.pop_back();
        mark[b] = 1;
        for (uint32_t c : sk.children[b]) stack.push_back(c);
    }
}

}  // namespace

bool classify_body(const Skeleton& sk, const SkinData& skin, const V3& up_in, BodyFrame& fr, bool v2_asset) {
    fr = BodyFrame();
    const size_t n = sk.bones.size();
    fr.up = norm3(up_in, v3(0.0, 1.0, 0.0));
    const V3 up = fr.up;
    fr.zone.assign(n, 0);
    fr.core.assign(n, 0);
    fr.structural.assign(n, 0);
    fr.excluded.assign(n, 0);
    fr.hung.assign(n, 0);
    fr.own_verts.assign(n, 0);
    if (n == 0) return false;

    auto head_of = [&](size_t b) { return v3(sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]); };
    auto tail_of = [&](size_t b) { return v3(sk.bones[b].tail[0], sk.bones[b].tail[1], sk.bones[b].tail[2]); };

    // bind box height
    double lo = 1.0e30, hi = -1.0e30;
    if (skin.valid) {
        for (uint32_t v = 0; v < skin.vertex_count; ++v) {
            const V3 p = v3(skin.pos[3 * static_cast<size_t>(v)], skin.pos[3 * static_cast<size_t>(v) + 1],
                            skin.pos[3 * static_cast<size_t>(v) + 2]);
            const double y = dot3(p, up);
            lo = min_d(lo, y);
            hi = max_d(hi, y);
        }
        for (uint32_t v = 0; v < skin.vertex_count; ++v)
            for (uint32_t k = skin.offsets[v]; k < skin.offsets[v + 1]; ++k)
                if (skin.weights[k] > 0.05f) ++fr.own_verts[skin.bones[k]];
        fr.skin_known = true;
    } else {
        for (size_t b = 0; b < n; ++b) {
            const double y0 = dot3(head_of(b), up), y1 = dot3(tail_of(b), up);
            lo = min_d(lo, min_d(y0, y1));
            hi = max_d(hi, max_d(y0, y1));
        }
    }
    fr.ymin = lo;
    fr.H = hi - lo;
    if (!(fr.H > 0.2)) return false;
    fr.valid = true;
    const double H = fr.H;

    // subtree statistics (children before parents) and bone depth from root (parents before children)
    std::vector<Stats> st(n);
    std::vector<double> yh(n);
    std::vector<uint32_t> bone_depth(n, 0);
    for (uint32_t b : sk.topo) {
        yh[b] = dot3(head_of(b), up);
        const int32_t p = sk.bones[b].parent;
        bone_depth[b] = p >= 0 ? bone_depth[static_cast<size_t>(p)] + 1u : 0u;
    }
    for (size_t t = n; t-- > 0;) {
        const uint32_t b = sk.topo[t];
        Stats& s = st[b];
        const double y0 = yh[b], y1 = dot3(tail_of(b), up);
        s.count = 1;
        s.depth = 1;
        s.ymin = min_d(y0, y1);
        s.ymax = max_d(y0, y1);
        s.verts = fr.own_verts[b];
        for (uint32_t c : sk.children[b]) {
            const Stats& cs = st[c];
            s.count += cs.count;
            s.depth = std::max(s.depth, cs.depth + 1);
            s.ymin = min_d(s.ymin, cs.ymin);
            s.ymax = max_d(s.ymax, cs.ymax);
            s.verts += cs.verts;
        }
    }

    auto is_leg_cand = [&](uint32_t c) {
        if (st[c].count < 2 || st[c].depth < 2) return false;
        if (st[c].ymax - st[c].ymin < 0.25 * H) return false;
        if (yh[c] < fr.ymin + 0.25 * H || yh[c] > fr.ymin + 0.72 * H) return false;
        if (st[c].ymin > fr.ymin + 0.22 * H) return false;
        return true;
    };

    // Pelvis hub: supports both single-pelvis (hips -> {spine, leg_L, leg_R}) and split-pelvis
    // (hub -> {spine, lower_body -> {leg_L, leg_R}}). Prefer the deepest valid hub in the tree, but legs stand on the
    // floor: sash ends or gun mounts hung on the upper body pass as a pair of legs one level deeper, with their feet
    // clearly higher than the real ones (0.10 H and 0.17 H on the two models of the survey that have such a pair). A v2
    // asset keeps the depth rule alone.
    int32_t hips = -1, pelvis_down = -1, pelvis_mid = -1, leg_a = -1, leg_b = -1, spine = -1;
    uint32_t best_hub_depth = 0;
    double best_hub_score = -1.0, best_hub_foot = 0.0;
    for (uint32_t b : sk.topo) {
        const auto& ch = sk.children[b];
        if (ch.size() < 2) continue;

        int32_t up_child = -1;
        double best_up_ymax = -1.0e30;
        for (uint32_t c : ch) {
            if (st[c].ymax - yh[b] < 0.25 * H) continue;
            if (st[c].ymax < fr.ymin + 0.72 * H) continue;
            if (up_child < 0 || st[c].ymax > best_up_ymax + 1.0e-4 ||
                (abs_d(st[c].ymax - best_up_ymax) <= 1.0e-4 && st[c].verts > st[static_cast<size_t>(up_child)].verts)) {
                best_up_ymax = st[c].ymax;
                up_child = static_cast<int32_t>(c);
            }
        }
        if (up_child < 0) continue;

        std::vector<LegCand> cands;
        for (uint32_t c : ch) {
            if (static_cast<int32_t>(c) == up_child) continue;
            if (is_leg_cand(c)) cands.push_back(LegCand{c, -1, -1});
            // Also inspect descending split-pelvis relay children (e.g. Center -> Hips/LowerBody -> Thigh_L/R):
            // a relay bone itself contains both legs so it may also satisfy is_leg_cand(c).
            if (st[c].ymin <= fr.ymin + 0.22 * H && !sk.children[c].empty()) {
                const size_t before_gc = cands.size();
                for (uint32_t gc : sk.children[c])
                    if (is_leg_cand(gc)) cands.push_back(LegCand{gc, static_cast<int32_t>(c), -1});
                if (cands.size() == before_gc) {
                    for (uint32_t r2 : sk.children[c]) {
                        if (st[r2].ymin > fr.ymin + 0.22 * H) continue;
                        for (uint32_t ggc : sk.children[r2])
                            if (is_leg_cand(ggc)) cands.push_back(LegCand{ggc, static_cast<int32_t>(r2), static_cast<int32_t>(c)});
                    }
                }
            }
        }
        if (cands.size() < 2) continue;

        double best_pair = -1.0;
        size_t pi = 0, pj = 0;
        for (size_t i = 0; i < cands.size(); ++i) {
            for (size_t j = i + 1; j < cands.size(); ++j) {
                if (cands[i].r1 != cands[j].r1 || cands[i].r2 != cands[j].r2) continue;
                const uint32_t la = cands[i].bone, lb = cands[j].bone;
                const V3 d = head_of(la) - head_of(lb);
                const double horiz = len3(d - dot3(d, up) * up);
                if (horiz < 0.02 * H || horiz > 0.45 * H) continue;
                if (abs_d(yh[la] - yh[lb]) > 0.10 * H) continue;
                double sc = 0.0;
                if (skin.valid && st[la].verts > 0 && st[lb].verts > 0) sc += 1000.0;
                if (st[la].depth >= 3 && st[lb].depth >= 3) sc += 100.0;
                if (cands[i].r1 < 0) sc += 10.0;
                const double reach = (fr.ymin + H - max_d(st[la].ymin, st[lb].ymin)) / H;
                const double span = min_d(st[la].ymax - st[la].ymin, st[lb].ymax - st[lb].ymin) / H;
                sc += 20.0 * reach + 10.0 * span;
                if (skin.valid) sc += 0.0001 * static_cast<double>(std::min(st[la].verts, st[lb].verts));
                if (sc > best_pair) {
                    best_pair = sc;
                    pi = i;
                    pj = j;
                }
            }
        }
        if (best_pair < 0.0) continue;
        const double foot = max_d(st[cands[pi].bone].ymin, st[cands[pj].bone].ymin);
        const bool lower = !v2_asset && foot < best_hub_foot - 0.05 * H, higher = !v2_asset && foot > best_hub_foot + 0.05 * H;
        const bool deeper = bone_depth[b] > best_hub_depth || (bone_depth[b] == best_hub_depth && best_pair > best_hub_score);
        if (hips < 0 || lower || (!higher && deeper)) {
            best_hub_foot = foot;
            hips = static_cast<int32_t>(b);
            pelvis_down = cands[pi].r1;
            pelvis_mid = cands[pi].r2;
            leg_a = static_cast<int32_t>(cands[pi].bone);
            leg_b = static_cast<int32_t>(cands[pj].bone);
            spine = up_child;
            best_hub_depth = bone_depth[b];
            best_hub_score = best_pair;
        }
    }
    if (hips < 0) {
        // unknown body: zones stay empty, inherited by nothing
        return true;
    }
    fr.human = true;
    fr.hips = pelvis_down >= 0 ? pelvis_down : hips;
    {
        const V3 d = head_of(static_cast<size_t>(leg_a)) - head_of(static_cast<size_t>(leg_b));
        fr.lat = norm3(d - dot3(d, up) * up, v3(1.0, 0.0, 0.0));
    }
    const double lat0 = 0.5 * (dot3(head_of(static_cast<size_t>(leg_a)), fr.lat) +
                               dot3(head_of(static_cast<size_t>(leg_b)), fr.lat));
    auto lat_of = [&](const V3& p) { return dot3(p, fr.lat) - lat0; };

    auto set_core = [&](uint32_t b, uint32_t zone) {
        fr.core[b] = 1;
        fr.zone[b] = static_cast<uint8_t>(zone);
    };
    auto set_struct = [&](uint32_t b, uint32_t zone) {
        fr.structural[b] = 1;
        fr.zone[b] = static_cast<uint8_t>(zone);
    };

    // Mark root/center/groove ancestors of the pelvis hub as structural and exclude floor-level IK targets under them.
    {
        int32_t child_on_path = hips;
        int32_t anc = sk.bones[static_cast<size_t>(hips)].parent;
        while (anc >= 0) {
            const uint32_t ua = static_cast<uint32_t>(anc);
            set_struct(ua, MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
            for (uint32_t c : sk.children[ua]) {
                if (static_cast<int32_t>(c) == child_on_path) continue;
                if (yh[c] < fr.ymin + 0.25 * H) mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_TORSO_LEG, fr);
            }
            child_on_path = anc;
            anc = sk.bones[ua].parent;
        }
    }

    if (pelvis_down < 0) {
        set_core(static_cast<uint32_t>(hips), MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
    } else {
        set_core(static_cast<uint32_t>(pelvis_down), MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
        if (pelvis_mid >= 0) set_struct(static_cast<uint32_t>(pelvis_mid), MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
        const double sep = len3(head_of(static_cast<size_t>(hips)) - head_of(static_cast<size_t>(pelvis_down)));
        if (sep >= 0.03 * H && fr.own_verts[static_cast<size_t>(hips)] >= 8u)
            set_core(static_cast<uint32_t>(hips), MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
        else
            set_struct(static_cast<uint32_t>(hips), MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
    }

    // Exclude floor-level IK targets and coincident duplicate legs (e.g. IK/FK leg pair parallel to deform leg pair).
    const std::vector<uint32_t> path_a = leg_path(sk, st, static_cast<uint32_t>(leg_a));
    const std::vector<uint32_t> path_b = leg_path(sk, st, static_cast<uint32_t>(leg_b));
    for (int32_t pbone : {hips, pelvis_mid, pelvis_down}) {
        if (pbone < 0) continue;
        for (uint32_t c : sk.children[static_cast<size_t>(pbone)]) {
            const int32_t ci = static_cast<int32_t>(c);
            if (ci == spine || ci == pelvis_down || ci == pelvis_mid || ci == leg_a || ci == leg_b) continue;
            if (yh[c] < fr.ymin + 0.25 * H) {
                mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_TORSO_LEG, fr);
                continue;
            }
            if (st[c].ymin <= fr.ymin + 0.22 * H && (st[c].ymax - st[c].ymin) >= 0.25 * H) {
                const double da = len3(head_of(c) - head_of(static_cast<size_t>(leg_a)));
                const double db = len3(head_of(c) - head_of(static_cast<size_t>(leg_b)));
                if (min_d(da, db) > 0.04 * H) continue;
                if (follows_leg(sk, path_a, c, H) || follows_leg(sk, path_b, c, H))
                    mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_TORSO_LEG, fr);
                else
                    mark_subtree(sk, c, fr.hung);
            }
        }
    }

    // legs
    for (int32_t leg : {leg_a, leg_b}) {
        const std::vector<uint32_t>& path = leg == leg_a ? path_a : path_b;
        size_t foot_idx = path.size() >= 3 ? 2 : (path.size() - 1);
        while (foot_idx + 1 < path.size() && foot_idx < 4 && yh[path[foot_idx]] > fr.ymin + 0.14 * H) ++foot_idx;
        for (size_t i = 0; i <= foot_idx; ++i) {
            if (i < foot_idx && sk.bones[path[i]].length < 0.01 * H && fr.own_verts[path[i]] < 8u)
                set_struct(path[i], MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
            else
                set_core(path[i], MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
            if (i < foot_idx) {
                for (uint32_t c : sk.children[path[i]]) {
                    if (c == path[i + 1]) continue;
                    if (subtree_max_reach(sk, c, head_of(c)) < 0.05 * H)
                        mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_TORSO_LEG, fr);
                }
            }
        }
        // everything hanging below the foot (toes) is excluded as a whole
        for (uint32_t c : sk.children[path[foot_idx]]) mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_TORSO_LEG, fr);
    }

    // trunk
    std::vector<uint32_t> trunk;
    {
        uint32_t cur = static_cast<uint32_t>(spine);
        for (;;) {
            trunk.push_back(cur);
            const auto& ch = sk.children[cur];
            if (ch.empty()) break;
            // The spine and neck run along the midline; a cannon or banner beside them can top the head. Only a bone
            // with no child near the midline sends the trunk off it (and a v2 asset walks as it did).
            uint32_t pick = kNoBone;
            for (int pass = 0; pass < 2 && pick == kNoBone; ++pass)
                for (uint32_t c : ch) {
                    if (pass == 0 && !v2_asset && abs_d(lat_of(head_of(c))) >= 0.05 * H) continue;
                    if (pick == kNoBone || st[c].ymax > st[pick].ymax + 1.0e-4 ||
                        (abs_d(st[c].ymax - st[pick].ymax) <= 1.0e-4 && st[c].verts > st[pick].verts))
                        pick = c;
                }
            if (!(st[pick].ymax > yh[cur] + 0.01 * H) && !(sk.children[cur].size() == 1)) break;
            cur = pick;
        }
    }

    // shoulder pair: two mirrored laterally reaching branches off one trunk bone below head height
    int32_t shoulder_idx = -1;
    uint32_t arm_a = kNoBone, arm_b = kNoBone;
    double best_score = 0.0;
    for (int pass = 0; pass < 2 && shoulder_idx < 0; ++pass) {
        const size_t lim = (pass == 0 && trunk.size() >= 2) ? (trunk.size() - 1) : trunk.size();
        for (size_t ti = 0; ti < lim; ++ti) {
            const uint32_t t = trunk[ti];
            const uint32_t next = ti + 1 < trunk.size() ? trunk[ti + 1] : kNoBone;
            uint32_t pos_c = kNoBone, neg_c = kNoBone;
            double pos_s = 0.0, neg_s = 0.0;
            for (uint32_t c : sk.children[t]) {
                if (c == next) continue;
                if (st[c].count < 3) continue;
                if (yh[c] > fr.ymin + 0.88 * H) continue;
                double far_signed = 0.0;
                const double lat_reach = subtree_max_abs_lat(sk, c, fr.lat, lat0, far_signed);
                if (lat_reach < 0.14 * H) continue;
                const double score = skin.valid
                    ? (static_cast<double>(st[c].verts) + 10.0 * lat_reach / H + 0.001 * st[c].count)
                    : (static_cast<double>(st[c].count) + 10.0 * lat_reach / H);
                double side = lat_of(head_of(c));
                if (abs_d(side) < 1.0e-4) side = lat_of(tail_of(c));
                if (abs_d(side) < 1.0e-4) side = far_signed;
                if (side > 0.0 && score > pos_s) { pos_s = score; pos_c = c; }
                if (side < 0.0 && score > neg_s) { neg_s = score; neg_c = c; }
            }
            if (pos_c == kNoBone || neg_c == kNoBone) continue;
            const double s = min_d(pos_s, neg_s);
            if (s > best_score) {
                best_score = s;
                shoulder_idx = static_cast<int32_t>(ti);
                arm_a = pos_c;
                arm_b = neg_c;
            }
        }
    }

    const size_t trunk_end = shoulder_idx >= 0 ? static_cast<size_t>(shoulder_idx) + 1 : trunk.size();
    for (size_t i = 0; i < trunk_end; ++i) set_core(trunk[i], MIYURA_RIG_ZONE_LAYER_TORSO_LEG);

    // head and neck above the shoulder bone
    std::vector<uint32_t> after;
    for (size_t i = trunk_end; i < trunk.size(); ++i) after.push_back(trunk[i]);
    if (!after.empty()) {
        uint32_t head = after.back();
        if (skin.valid) {
            // the head carries the most skin; ties go to the higher bone. Hair chains that the trunk walk may have
            // followed carry no skin and never win.
            uint32_t best = 0;
            for (uint32_t b : after)
                if (fr.own_verts[b] > 0u && fr.own_verts[b] >= best) {
                    best = fr.own_verts[b];
                    head = b;
                }
        } else if (after.size() >= 2) {
            head = after[1];
        } else {
            head = after[0];
        }
        for (uint32_t b : after) {
            if (b == head) break;
            set_core(b, MIYURA_RIG_ZONE_LAYER_TORSO_LEG);
        }
        set_core(head, MIYURA_RIG_ZONE_LAYER_HEAD);
        fr.head = static_cast<int32_t>(head);
    } else if (shoulder_idx >= 0) {
        fr.head = trunk[static_cast<size_t>(shoulder_idx)];
    }

    // arms
    // A hand: a bone with >= 3 children whose subtrees all stay short (palm + fingers). Sleeve drapes and long ribbons
    // hung on the upper arm can reach farther than the hand, so the walk prefers the child whose subtree holds a hand.
    auto hand_like = [&](uint32_t b) {
        const auto& ch = sk.children[b];
        if (ch.size() < 3) return false;
        for (uint32_t c : ch)
            if (subtree_max_reach(sk, c, head_of(b)) > 0.18 * H) return false;
        return true;
    };
    std::vector<int8_t> holds_hand(n, -1);
    std::function<bool(uint32_t)> leads_to_hand = [&](uint32_t b) -> bool {
        if (holds_hand[b] >= 0) return holds_hand[b] != 0;
        bool r = hand_like(b);
        for (uint32_t c : sk.children[b])
            if (!r && leads_to_hand(c)) r = true;
        holds_hand[b] = r ? 1 : 0;
        return r;
    };
    for (uint32_t arm : {arm_a, arm_b}) {
        if (arm == kNoBone) continue;
        std::vector<uint32_t> path;
        uint32_t cur = arm;
        size_t hand = 0;
        bool found_hand = false;
        const V3 arm_root = head_of(arm);
        for (;;) {
            path.push_back(cur);
            const auto& ch = sk.children[cur];
            if (ch.empty()) break;
            if (ch.size() >= 3 && path.size() >= 2) {
                double max_ch_reach = 0.0;
                for (uint32_t c : ch) max_ch_reach = max_d(max_ch_reach, subtree_max_reach(sk, c, head_of(cur)));
                if (max_ch_reach <= 0.18 * H) {
                    hand = path.size() - 1;
                    found_hand = true;
                    break;
                }
            }
            bool any_hand = false;
            for (uint32_t c : ch) any_hand = any_hand || leads_to_hand(c);
            uint32_t pick = kNoBone;
            double pick_r = -1.0;
            for (uint32_t c : ch) {
                if (any_hand && !leads_to_hand(c)) continue;  // a drape / ribbon branch never becomes the arm
                const double r = subtree_max_reach(sk, c, arm_root);
                if (pick == kNoBone || r > pick_r + 1.0e-4 || (abs_d(r - pick_r) <= 1.0e-4 && st[c].count > st[pick].count)) {
                    pick = c;
                    pick_r = r;
                }
            }
            cur = pick;
        }
        if (!found_hand) {
            if (path.size() >= 5 && sk.bones[path.back()].length < 0.08 * H) {
                hand = path.size() - 2;
                path.pop_back();
            } else {
                hand = path.size() - 1;
            }
        }
        if (hand <= 3) {
            for (size_t i = 0; i <= hand; ++i) {
                const bool forearm_hand = (i == hand) || (hand >= 1 && i + 1 == hand);
                const uint32_t zone = forearm_hand ? MIYURA_RIG_ZONE_LAYER_FOREARM_HAND : MIYURA_RIG_ZONE_LAYER_UPPER_ARM;
                const bool carries = i + 3 > hand;  // upper arm, forearm, hand
                if (carries) set_core(path[i], zone);
                else set_struct(path[i], zone);
            }
        } else {
            // Longer arm with clavicle helpers (shoulder_P/shoulder/shoulder_C) and/or forearm/upper-arm twist relays.
            size_t u0 = 0;
            while (u0 + 3 <= hand) {
                const bool inner = abs_d(lat_of(head_of(path[u0]))) < 0.07 * H;
                const bool tiny = sk.bones[path[u0]].length < 0.02 * H;
                if (u0 == 0 || inner || tiny) {
                    set_struct(path[u0], MIYURA_RIG_ZONE_LAYER_UPPER_ARM);
                    ++u0;
                } else {
                    break;
                }
            }
            const double arm_span = max_d(1.0e-6, len3(head_of(path[hand]) - head_of(path[u0])));
            // Elbow = the bone between shoulder and wrist whose head sits closest to mid-span (upper arm and forearm are of
            // similar length), not a fixed fraction: upper-arm twist relays often sit at 0.3-0.4 of the span.
            size_t elbow = hand;
            double elbow_gap = 2.0;
            for (size_t i = u0 + 1; i < hand; ++i) {
                const double gap = abs_d(len3(head_of(path[i]) - head_of(path[u0])) / arm_span - 0.5);
                if (gap < elbow_gap) {
                    elbow_gap = gap;
                    elbow = i;
                }
            }
            for (size_t i = u0; i <= hand; ++i) {
                const uint32_t zone = (i >= elbow || i + 1 == hand) ? MIYURA_RIG_ZONE_LAYER_FOREARM_HAND : MIYURA_RIG_ZONE_LAYER_UPPER_ARM;
                const bool zero_relay = (i < hand) &&
                    (sk.bones[path[i]].length < 0.015 * H ||
                     (len3(head_of(path[i + 1]) - head_of(path[i])) < 0.015 * H && fr.own_verts[path[i]] < 8u));
                if (zero_relay) set_struct(path[i], zone);
                else set_core(path[i], zone);
            }
        }
        // Exclude tiny twist/helper side leaves along the arm without touching sleeve/cuff ribbons.
        for (size_t i = 0; i < hand; ++i) {
            for (uint32_t c : sk.children[path[i]]) {
                if (c == path[i + 1]) continue;
                if (subtree_max_reach(sk, c, head_of(c)) < 0.03 * H)
                    mark_subtree_excluded(sk, c, fr.zone[path[i]], fr);
            }
        }
        // hand subtree (fingers) is excluded and belongs to the hand zone
        for (uint32_t c : sk.children[path[hand]]) mark_subtree_excluded(sk, c, MIYURA_RIG_ZONE_LAYER_FOREARM_HAND, fr);
    }

    // zone inheritance for non-core bones (parents first)
    for (uint32_t b : sk.topo) {
        if (fr.zone[b] != 0) continue;
        const int32_t p = sk.bones[b].parent;
        if (p >= 0) fr.zone[b] = fr.zone[static_cast<size_t>(p)];
    }
    return true;
}

}  // namespace miyura_rig
