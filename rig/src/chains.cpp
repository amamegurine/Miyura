// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.3 链发现 / 启发式候选 / 拓扑兜底，4.2 分组（含手动覆盖）。
#include <algorithm>
#include <cmath>

#include "classify.h"
#include "names.h"
#include "rigmodel.h"

namespace miyura_rig {

void suggest_candidates(const Skeleton& sk, const RuleSet& rules, const BoneClassification* bc, const BodyFrame* frame,
                        std::vector<Suggestion>& out) {
    const size_t n = sk.bones.size();
    out.assign(n, Suggestion());
    const bool classified = bc && bc->valid && bc->cls.size() == n;
    // 无分类时的最小回退：模型里有动画标志，或自身 / 祖先命中通用物理命名提示
    bool any_anim = false;
    std::vector<uint8_t> hint(n, 0);
    if (!classified) {
        for (const Bone& b : sk.bones)
            if (b.flags & MIYURA_RIG_BONE_HAS_ANIMATION) any_anim = true;
        for (uint32_t b : sk.topo) {
            const int32_t p = sk.bones[b].parent;
            hint[b] = (p >= 0 && hint[static_cast<size_t>(p)]) || match_rules(rules, normalize_name(sk.bones[b].name)).matched;
        }
    }
    for (size_t i = 0; i < n; ++i) {
        const Bone& b = sk.bones[i];
        Suggestion s;
        s.suggested = 0;
        if (b.flags & MIYURA_RIG_BONE_HAS_ANIMATION) s.reason = MIYURA_RIG_SUGGEST_REASON_HAS_ANIMATION;
        else if (b.flags & MIYURA_RIG_BONE_HAS_CONSTRAINT) s.reason = MIYURA_RIG_SUGGEST_REASON_HAS_CONSTRAINT;
        else if (b.flags & MIYURA_RIG_BONE_IS_END) s.reason = MIYURA_RIG_SUGGEST_REASON_END_FLAG;
        else if (b.length < kMinSegmentLength) s.reason = MIYURA_RIG_SUGGEST_REASON_ZERO_LENGTH;
        else {
            RuleMatch m = match_non_physical(rules, normalize_name(b.name));
            if (m.matched) {
                s.reason = MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL;
                s.pattern = m.pattern_index;
            } else if (classified ? bc->cls[i] != BONE_CLASS_SECONDARY : !(any_anim || hint[i])) {
                s.reason = MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL;
            } else {
                s.suggested = 1;
                s.reason = MIYURA_RIG_SUGGEST_REASON_OK;
            }
        }
        out[i] = s;
    }
    // 零权重挂点：顶层候选骨自身几乎无蒙皮、且有 >= 2 个候选子骨时只当锚点（子骨各自成链）；去掉一层后下一层可能成为新的顶层
    if (classified && frame && frame->valid && frame->own.size() == n) {
        for (uint32_t b : sk.topo) {
            if (!out[b].suggested) continue;
            const int32_t p = sk.bones[b].parent;
            if (p >= 0 && out[static_cast<size_t>(p)].suggested) continue;
            if (frame->own[b] >= kAnchorVerts) continue;
            uint32_t kids = 0;
            for (uint32_t c : sk.children[b]) kids += out[c].suggested;
            if (kids < 2) continue;
            out[b].suggested = 0;
            out[b].reason = MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL;
        }
        // 零权重重合根挂点：顶层候选骨恰有 1 个候选子骨、两者头部重合（< kMinSegmentLength）且自身有效顶点
        // < kDeadVerts（如 VRoid Skirt*0 零平移静态挂点）时只当锚点，免得一串裙拆成 1 骨短链 + 余下一段
        for (uint32_t b : sk.topo) {
            if (!out[b].suggested) continue;
            const int32_t p = sk.bones[b].parent;
            if (p >= 0 && out[static_cast<size_t>(p)].suggested) continue;
            if (frame->own[b] >= kDeadVerts) continue;
            int32_t only = -1;
            uint32_t kids = 0;
            for (uint32_t c : sk.children[b])
                if (out[c].suggested) {
                    ++kids;
                    only = static_cast<int32_t>(c);
                }
            if (kids != 1) continue;
            const Bone& cb = sk.bones[static_cast<size_t>(only)];
            double d2 = 0;
            for (int k = 0; k < 3; ++k) {
                const double d = static_cast<double>(cb.head[k]) - sk.bones[b].head[k];
                d2 += d * d;
            }
            if (std::sqrt(d2) >= kMinSegmentLength) continue;
            out[b].suggested = 0;
            out[b].reason = MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL;
        }
    }
}

void chain_last_tail(const Skeleton& sk, uint32_t bone, float out[3]) {
    const Bone& b = sk.bones[bone];
    for (int k = 0; k < 3; ++k) out[k] = b.tail[k];
    if (bone >= sk.children.size() || sk.children[bone].size() != 1u) return;
    const Bone& c = sk.bones[sk.children[bone][0]];
    double dc[3], dt[3];
    for (int k = 0; k < 3; ++k) {
        dc[k] = static_cast<double>(c.head[k]) - b.head[k];
        dt[k] = static_cast<double>(b.tail[k]) - b.head[k];
    }
    if (std::sqrt(dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2]) < kMinSegmentLength) return;
    if (!(dc[0] * dt[0] + dc[1] * dt[1] + dc[2] * dt[2] < 0.0)) return;
    for (int k = 0; k < 3; ++k) out[k] = c.head[k];
}

std::vector<Vec3f> chain_node_positions(const Skeleton& sk, const ChainTopo& c, bool terminal_mode) {
    std::vector<Vec3f> P;
    for (uint32_t b : c.bones) P.push_back({sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]});
    bool use_tail = c.tail_node && !(terminal_mode && c.bones.size() >= 2);
    if (use_tail) {
        float t[3];
        chain_last_tail(sk, c.bones.back(), t);
        P.push_back({t[0], t[1], t[2]});
    }
    return P;
}

std::vector<std::vector<uint32_t>> collect_skirt_rings(const Skeleton& sk, const std::vector<ChainTopo>& chains,
                                                       const PresetSet& presets, const std::string& preset_name,
                                                       const BodyFrame* frame, bool terminal_mode, bool any_zone) {
    constexpr double kRingBand = 0.15;  // 同环链根相邻高度差上限（H 比例）
    const size_t n = sk.bones.size();
    const bool fv = frame && frame->valid;
    double ey[3] = {0, 1, 0}, ex[3] = {1, 0, 0}, ez[3] = {0, 0, 1};
    if (fv)
        for (int k = 0; k < 3; ++k) {
            ey[k] = frame->ey[k];
            ex[k] = frame->ex[k];
            ez[k] = frame->ez[k];
        }
    auto dotv = [](const double* a, const float* p) {
        return a[0] * static_cast<double>(p[0]) + a[1] * static_cast<double>(p[1]) + a[2] * static_cast<double>(p[2]);
    };
    double H = fv ? frame->H : 0.0;
    if (!(H > 1e-6)) {
        double lo = 1e300, hi = -1e300;
        for (const Bone& b : sk.bones) {
            const double y = dotv(ey, b.head);
            lo = std::min(lo, y);
            hi = std::max(hi, y);
        }
        H = hi > lo ? hi - lo : 1.0;
    }
    const bool zoned = fv && frame->human && frame->zone.size() == n;
    struct Ent {
        uint32_t chain;
        double y, x, z;
    };
    std::vector<Ent> es;
    for (uint32_t ci = 0; ci < chains.size(); ++ci) {
        const ChainTopo& c = chains[ci];
        if (c.skip_reason != 0 || c.bones.empty() || c.preset_index < 0) continue;
        if (static_cast<size_t>(c.preset_index) >= presets.presets.size()) continue;
        if (presets.presets[static_cast<size_t>(c.preset_index)].name != preset_name) continue;
        if (zoned && !any_zone && c.anchor_bone >= 0 && static_cast<size_t>(c.anchor_bone) < n) {
            const uint8_t z = frame->zone[static_cast<size_t>(c.anchor_bone)];
            if (z == 1 || z == 2) continue;  // 头 / 臂宿主区
        }
        const std::vector<Vec3f> P = chain_node_positions(sk, c, terminal_mode);
        if (P.size() < 2) continue;
        es.push_back({ci, dotv(ey, P[0].data()), dotv(ex, P[0].data()), dotv(ez, P[0].data())});
    }
    std::sort(es.begin(), es.end(), [](const Ent& a, const Ent& b) { return a.y != b.y ? a.y < b.y : a.chain < b.chain; });
    std::vector<std::vector<uint32_t>> rings;
    for (size_t i = 0; i < es.size();) {
        size_t j = i + 1;
        while (j < es.size() && es[j].y - es[j - 1].y <= kRingBand * H) ++j;
        double cx = 0, cz = 0;
        for (size_t k = i; k < j; ++k) {
            cx += es[k].x;
            cz += es[k].z;
        }
        cx /= static_cast<double>(j - i);
        cz /= static_cast<double>(j - i);
        struct Az {
            uint32_t chain;
            int quad;
            double x, z;
        };
        std::vector<Az> g;
        for (size_t k = i; k < j; ++k) {
            Az a{es[k].chain, 0, es[k].x - cx, es[k].z - cz};
            if (a.x == 0.0 && a.z == 0.0) a.quad = -1;
            else if (a.x >= 0.0 && a.z >= 0.0) a.quad = 0;
            else if (a.x < 0.0 && a.z >= 0.0) a.quad = 1;
            else if (a.x < 0.0 && a.z < 0.0) a.quad = 2;
            else a.quad = 3;
            g.push_back(a);
        }
        std::sort(g.begin(), g.end(), [](const Az& a, const Az& b) {
            if (a.quad != b.quad) return a.quad < b.quad;
            const double cr = (a.x * b.z) - (a.z * b.x);
            if (cr != 0.0) return cr > 0.0;
            return a.chain < b.chain;
        });
        std::vector<uint32_t> r;
        for (const Az& a : g) r.push_back(a.chain);
        rings.push_back(std::move(r));
        i = j;
    }
    std::sort(rings.begin(), rings.end(), [](const std::vector<uint32_t>& a, const std::vector<uint32_t>& b) {
        return *std::min_element(a.begin(), a.end()) < *std::min_element(b.begin(), b.end());
    });
    return rings;
}

namespace {

double cos_between(const Bone& a, const Bone& b) {
    double u[3], v[3], nu = 0, nv = 0, d = 0;
    for (int k = 0; k < 3; ++k) {
        u[k] = static_cast<double>(a.tail[k]) - a.head[k];
        v[k] = static_cast<double>(b.tail[k]) - b.head[k];
        nu += u[k] * u[k];
        nv += v[k] * v[k];
        d += u[k] * v[k];
    }
    nu = std::sqrt(nu);
    nv = std::sqrt(nv);
    if (nv < kMinSegmentLength) return -2.0;
    if (nu < kMinSegmentLength) return 0.0;
    return d / (nu * nv);
}

}  // namespace

void discover_chains(const Skeleton& sk, const CandidateSet& cand, const Overrides& ov, const RuleSet& /*rules*/,
                     std::vector<ChainTopo>& chains, const std::vector<uint8_t>* link) {
    const size_t n = sk.bones.size();
    chains.clear();
    auto joined = [&](uint32_t b) { return link == nullptr || (*link)[b] != 0; };
    std::vector<uint8_t> eff(n, 0);
    for (size_t i = 0; i < n; ++i) eff[i] = cand.is.empty() ? 0 : cand.is[i];
    auto mark_subtree = [&](uint32_t root, uint8_t v) {
        std::vector<uint32_t> st{root};
        while (!st.empty()) {
            uint32_t b = st.back();
            st.pop_back();
            eff[b] = v;
            for (uint32_t c : sk.children[b]) st.push_back(c);
        }
    };
    for (uint32_t r : ov.add_roots)
        if (r < n) mark_subtree(r, 1);
    for (uint32_t r : ov.remove_roots)
        if (r < n) mark_subtree(r, 0);
    std::vector<uint32_t> height(n, 0);
    for (size_t k = sk.topo.size(); k-- > 0;) {
        uint32_t b = sk.topo[k];
        if (!eff[b]) continue;
        uint32_t h = 0;
        for (uint32_t c : sk.children[b])
            if (eff[c] && joined(c) && height[c] > h) h = height[c];
        height[b] = h + 1;
    }
    struct Task {
        uint32_t root;
        int32_t parent_chain, parent_node, parent_bone;
    };
    std::vector<Task> stack;
    std::vector<Task> tops;
    for (uint32_t b = 0; b < n; ++b)
        if (eff[b] && (sk.bones[b].parent < 0 || !eff[static_cast<size_t>(sk.bones[b].parent)] || !joined(b)))
            tops.push_back({b, -1, -1, sk.bones[b].parent});
    for (size_t k = tops.size(); k-- > 0;) stack.push_back(tops[k]);

    while (!stack.empty()) {
        Task t = stack.back();
        stack.pop_back();
        const int32_t idx = static_cast<int32_t>(chains.size());
        chains.emplace_back();
        ChainTopo c;
        c.parent_chain = t.parent_chain;
        c.parent_node = t.parent_node;
        c.parent_bone = t.parent_bone;
        std::vector<Task> branches;
        uint32_t b = t.root;
        for (;;) {
            c.bones.push_back(b);
            std::vector<uint32_t> kids;
            for (uint32_t ch : sk.children[b])
                if (eff[ch] && joined(ch)) kids.push_back(ch);
            // 主干不延伸到与当前骨头部重合的子骨；当前骨是宿主标记的末端骨时，“重合”放宽到 kEndJoinMin
            // （PMX 的“先端 + 錘”结构：錘骨紧贴先端时不成节点，离开足够远时照常接续，如胸骨 + 錘），
            // 这些子骨改作分支
            const double near = (sk.bones[b].flags & MIYURA_RIG_BONE_IS_END) ? kEndJoinMin : kMinSegmentLength;
            std::vector<uint32_t> cont;
            for (uint32_t ch : kids) {
                double d2 = 0;
                for (int k = 0; k < 3; ++k) {
                    const double d = static_cast<double>(sk.bones[ch].head[k]) - sk.bones[b].head[k];
                    d2 += d * d;
                }
                if (std::sqrt(d2) < near) {
                    // 无可延伸子骨的末端骨只有一个节点，不成链，直接略过
                    bool lone = (sk.bones[ch].flags & MIYURA_RIG_BONE_IS_END) != 0;
                    for (uint32_t g : sk.children[ch])
                        if (eff[g] && joined(g)) lone = false;
                    if (!lone) branches.push_back({ch, idx, static_cast<int32_t>(c.bones.size() - 1), static_cast<int32_t>(b)});
                } else
                    cont.push_back(ch);
            }
            kids.swap(cont);
            if (kids.empty()) break;
            uint32_t best = kids[0];
            double best_cos = cos_between(sk.bones[b], sk.bones[best]);
            for (size_t k = 1; k < kids.size(); ++k) {
                double cc = cos_between(sk.bones[b], sk.bones[kids[k]]);
                bool better = false;
                if (height[kids[k]] > height[best]) better = true;
                else if (height[kids[k]] == height[best] && cc - best_cos > 1e-9) better = true;
                if (better) {
                    best = kids[k];
                    best_cos = cc;
                }
            }
            for (uint32_t ch : kids)
                if (ch != best) branches.push_back({ch, idx, static_cast<int32_t>(c.bones.size() - 1), static_cast<int32_t>(b)});
            b = best;
        }
        for (size_t k = branches.size(); k-- > 0;) stack.push_back(branches[k]);

        // 锚点：最近的非候选祖先
        int32_t a = t.parent_bone;
        while (a >= 0 && eff[static_cast<size_t>(a)]) a = sk.bones[static_cast<size_t>(a)].parent;
        c.anchor_bone = a;
        const Bone& lb = sk.bones[c.bones.back()];
        bool runaway_tail = false;
        if (c.bones.size() >= 2) {
            const Bone& pb = sk.bones[c.bones[c.bones.size() - 2]];
            double d2 = 0.0;
            for (int k = 0; k < 3; ++k) {
                const double dk = static_cast<double>(lb.head[k]) - pb.head[k];
                d2 += dk * dk;
            }
            const double prev_len = std::sqrt(d2);
            if (prev_len >= kMinSegmentLength && lb.length > std::max(0.35, 6.0 * prev_len)) runaway_tail = true;
        }
        c.tail_node = !runaway_tail && lb.length >= kMinSegmentLength && !(lb.flags & MIYURA_RIG_BONE_IS_END);
        c.node_count = static_cast<uint32_t>(c.bones.size()) + (c.tail_node ? 1u : 0u);
        if (ov.add_roots.count(t.root)) c.flags |= MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED;
        if (ov.collision_disabled.count(t.root)) {
            c.collision_enabled = false;
            c.flags |= MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
        }
        if (c.node_count < 2) c.skip_reason = MIYURA_RIG_SKIP_TOO_SHORT;
        else if (c.node_count > kMaxNodesModel) c.skip_reason = MIYURA_RIG_SKIP_TOO_LONG;
        else {
            std::vector<Vec3f> P = chain_node_positions(sk, c, false);
            for (size_t i = 1; i < P.size(); ++i) {
                double d2 = 0;
                for (int k = 0; k < 3; ++k) {
                    double d = static_cast<double>(P[i][k]) - P[i - 1][k];
                    d2 += d * d;
                }
                if (std::sqrt(d2) < kMinSegmentLength) {
                    c.skip_reason = MIYURA_RIG_SKIP_ZERO_SEGMENT;
                    break;
                }
            }
        }
        // 碰撞滤波：覆盖优先，否则取根骨的候选条目
        auto fit = ov.filter.find(t.root);
        if (fit != ov.filter.end()) {
            c.filter_group = fit->second.first;
            c.filter_mask = fit->second.second;
        } else if (!cand.group.empty()) {
            c.filter_group = cand.group[t.root];
            c.filter_mask = cand.mask[t.root];
        }
        chains[static_cast<size_t>(idx)] = std::move(c);
    }
}

namespace {
constexpr const char* kGenericHairRule = "hair";  // naming_rules.json 里泛指头发的规则名（未指明短发 / 马尾子类）
}  // namespace

void group_chains(const Skeleton& sk, const RuleSet& rules, const PresetSet& presets, const Overrides& ov,
                  std::vector<ChainTopo>& chains, const BodyFrame* frame) {
    int32_t def = presets.find("default");
    if (def < 0) def = presets.find("accessory");
    const BodyFrame* fr = frame && frame->valid ? frame : nullptr;
    std::vector<uint32_t> unnamed;  // 名字不命中规则、也无手动指定的链：统一走几何分类器（classify.cpp）
    std::vector<uint8_t> unnamed_mode;  // 与 unnamed 并行：0 未命名；1 命中泛指 hair 规则（几何细分）；2 命中饰品（几何上长柔则升级）
    const int32_t p_accessory = presets.find("accessory");
    for (size_t ci = 0; ci < chains.size(); ++ci) {
        ChainTopo& c = chains[ci];
        if (c.skip_reason == MIYURA_RIG_SKIP_NO_PRESET || c.skip_reason == MIYURA_RIG_SKIP_USER) c.skip_reason = 0;
        c.group_source = MIYURA_RIG_GROUP_SOURCE_NONE;
        c.rule_index = c.pattern_index = -1;
        c.pattern_kind = c.side = c.side_conflict = 0;
        c.preset_index = -1;
        const uint32_t root = c.bones.front();
        auto it = ov.group.find(root);
        int32_t opreset = it != ov.group.end() ? it->second.preset : -2;
        int32_t orule = it != ov.group.end() ? it->second.rule : -1;
        if (opreset == -1) {
            if (c.skip_reason == 0) c.skip_reason = MIYURA_RIG_SKIP_USER;
            continue;
        }
        if (opreset >= 0 && static_cast<size_t>(opreset) < presets.presets.size()) {
            c.preset_index = opreset;
            c.group_source = MIYURA_RIG_GROUP_SOURCE_USER;
            if (orule >= 0 && static_cast<size_t>(orule) < rules.rules.size()) {
                c.rule_index = orule;
            } else {
                NormalizedName n = normalize_name(sk.bones[root].name);
                RuleMatch m = match_rules(rules, n);
                if (!m.matched && c.anchor_bone >= 0) m = match_rules(rules, normalize_name(sk.bones[static_cast<size_t>(c.anchor_bone)].name));
                if (m.matched) c.rule_index = m.rule_index;
            }
        } else if (orule >= 0 && static_cast<size_t>(orule) < rules.rules.size()) {
            c.rule_index = orule;
            c.preset_index = presets.find(rules.rules[static_cast<size_t>(orule)].preset);
            c.group_source = MIYURA_RIG_GROUP_SOURCE_USER;
        } else {
            NormalizedName n = normalize_name(sk.bones[root].name);
            RuleMatch m = match_rules(rules, n);
            uint32_t src = MIYURA_RIG_GROUP_SOURCE_ROOT;
            if (!m.matched && c.anchor_bone >= 0) {
                n = normalize_name(sk.bones[static_cast<size_t>(c.anchor_bone)].name);
                m = match_rules(rules, n);
                src = MIYURA_RIG_GROUP_SOURCE_ANCHOR;
            }
            if (m.matched) {
                c.group_source = src;
                c.rule_index = m.rule_index;
                c.pattern_index = m.pattern_index;
                c.pattern_kind = static_cast<uint32_t>(m.kind);
                c.side = static_cast<uint32_t>(n.side);
                c.side_conflict = n.side_conflict ? 1u : 0u;
                c.preset_index = presets.find(rules.rules[static_cast<size_t>(m.rule_index)].preset);
                // 命名定语义大类，几何定物理子预设：泛指 hair 规则 -> 细分短发 / 长发 / 马尾；饰品 -> 长柔链升级为长发
                const uint8_t md = rules.rules[static_cast<size_t>(m.rule_index)].name == kGenericHairRule ? 1
                                   : (c.preset_index >= 0 && c.preset_index == p_accessory) ? 2 : 0;
                if (md) {
                    unnamed.push_back(static_cast<uint32_t>(ci));
                    unnamed_mode.push_back(md);
                }
            } else {
                c.group_source = (c.flags & (MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED | MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG))
                                     ? MIYURA_RIG_GROUP_SOURCE_MANUAL
                                     : MIYURA_RIG_GROUP_SOURCE_TOPOLOGY;
                unnamed.push_back(static_cast<uint32_t>(ci));
                unnamed_mode.push_back(0);
            }
        }
    }
    // 名字不命中的链（候选已由分类 / 动画标志 / 名字提示筛过，或来自 PMX 刚体 / 手动添加）统一几何分类；
    // 裙环要看全部未命名链，所以整体分类后回写
    classify_chain_presets(sk, fr, presets, def, unnamed, unnamed_mode, chains);
    for (ChainTopo& c : chains)
        if (c.preset_index < 0 && c.skip_reason == 0) c.skip_reason = MIYURA_RIG_SKIP_NO_PRESET;
}

}  // namespace miyura_rig
