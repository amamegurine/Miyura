// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 跨链目标（G10）与同伴引用（G2）C ABI（miyura_rig.h 1.5）。设置按链根骨记在 Overrides，构建时由 builder 换算写入核心。
// 无全局可变状态。
#include <algorithm>
#include <array>
#include <cstring>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

#include "abi_util.h"
#include "context.h"
#include "hostconv.h"
#include "hostin_x24.h"
#include "rigmodel.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

MiyuraRigStatus fail_ref(MiyuraRigError* err, uint32_t code, int32_t chain, int32_t node = -1, const char* field = nullptr) {
    Error e;
    e.code = code;
    e.object_kind = node >= 0 ? OBJ_NODE : OBJ_CHAIN;
    e.object_index = chain;
    e.chain_index = chain;
    e.node_index = node;
    if (field) e.field_name = field;
    fill_error(err, e);
    return status_from_code(code);
}

}  // namespace

extern "C" {

MiyuraRigStatus miyura_rig_set_chain_target(MiyuraRigContext* ctx, uint32_t chain, int32_t target_chain, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    const int32_t ci = static_cast<int32_t>(chain);
    if (chain >= st.chains.size()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    if (target_chain < -1 || (target_chain >= 0 && static_cast<size_t>(target_chain) >= st.chains.size()))
        return fail_ref(err, CODE_BAD_INDEX, ci, -1, "target_chain");
    if (target_chain == ci) return fail_ref(err, CODE_BAD_CHAIN_REF, ci, -1, "target_chain");
    return guarded([&]() -> MiyuraRigStatus {
        const uint32_t root = st.chains[chain].bones.front();
        if (target_chain < 0) {
            st.ov.target.erase(root);
        } else {
            Overrides::Target t;
            t.root = st.chains[static_cast<size_t>(target_chain)].bones.front();
            t.gate = false;
            st.ov.target[root] = t;
        }
        st.built_valid = false;  // 不影响碰撞体选择与预检，只作废已构建模型
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_auto_target_chains(MiyuraRigContext* ctx, const char* preset_name, size_t preset_name_len,
                                              const MiyuraRigTargetAutoOptions* opts, MiyuraRigError* err) {
    if (!ctx || !opts || (!preset_name && preset_name_len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || opts->struct_size < sizeof(MiyuraRigTargetAutoOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid || !st.grouped) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (opts->flags & ~3u) return fail_ref(err, CODE_BAD_FLAGS, -1, -1, "flags");
    if (opts->reserved0 != 0 || opts->reserved1 != 0) return fail_ref(err, CODE_BAD_FLAGS, -1, -1, "reserved");
    return guarded([&]() -> MiyuraRigStatus {
        const std::string name(preset_name ? preset_name : "", preset_name_len);
        const bool gate = (opts->flags & MIYURA_RIG_TARGET_AUTO_NO_GATE) == 0;
        const bool term = (opts->flags & MIYURA_RIG_TARGET_AUTO_TERMINAL_LAST_BONE) != 0;
        // 先清除该预设全部链（含被跳过的链）的目标
        for (const ChainTopo& c : st.chains) {
            if (c.bones.empty() || c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= ctx->presets.presets.size())
                continue;
            if (ctx->presets.presets[static_cast<size_t>(c.preset_index)].name == name) st.ov.target.erase(c.bones.front());
        }
        const BodyFrame* fr = st.bone_class.valid ? &st.frame : nullptr;
        const std::vector<std::vector<uint32_t>> rings =
            collect_skirt_rings(st.skel, st.chains, ctx->presets, name, fr, term, /*any_zone=*/true);
        double ex[3] = {1, 0, 0}, ez[3] = {0, 0, 1};
        if (fr && fr->valid)
            for (int k = 0; k < 3; ++k) {
                ex[k] = fr->ex[k];
                ez[k] = fr->ez[k];
            }
        for (const std::vector<uint32_t>& ring : rings) {
            const size_t n = ring.size();
            if (n < 2) continue;
            // 环内各链根的方位角（环序已按方位排好）；在相邻（含首尾）方位角间隙最大处断开，平局取先出现者
            std::vector<double> x(n), z(n), az(n);
            double cx = 0, cz = 0;
            for (size_t k = 0; k < n; ++k) {
                const std::vector<Vec3f> P = chain_node_positions(st.skel, st.chains[ring[k]], term);
                const Vec3f& p = P[0];
                x[k] = ex[0] * p[0] + ex[1] * p[1] + ex[2] * p[2];
                z[k] = ez[0] * p[0] + ez[1] * p[1] + ez[2] * p[2];
                cx += x[k];
                cz += z[k];
            }
            cx /= static_cast<double>(n);
            cz /= static_cast<double>(n);
            for (size_t k = 0; k < n; ++k) az[k] = std::atan2(z[k] - cz, x[k] - cx);
            size_t start = 0;
            double best = -1.0;
            for (size_t k = 0; k < n; ++k) {
                const size_t nx = (k + 1) % n;
                double g = az[nx] - az[k];
                while (g < 0.0) g += 2.0 * 3.14159265358979323846;
                if (n == 2 && k == 1) break;  // 两条链只有一个间隙方向有意义：固定 ring[0] 为起点
                if (g > best + 1e-12) {
                    best = g;
                    start = nx;
                }
            }
            if (n == 2) start = 0;
            for (size_t k = 1; k < n; ++k) {
                const uint32_t self = ring[(start + k) % n];
                const uint32_t prev = ring[(start + k - 1) % n];
                Overrides::Target t;
                t.root = st.chains[prev].bones.front();
                t.gate = gate;
                st.ov.target[st.chains[self].bones.front()] = t;
            }
        }
        st.built_valid = false;  // 不影响碰撞体选择与预检，只作废已构建模型
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_chain_target(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigChainTargetInfo* out,
                                            MiyuraRigError* err) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || out->struct_size < sizeof(MiyuraRigChainTargetInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (chain >= st.chains.size()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    return guarded([&]() -> MiyuraRigStatus {
        const uint32_t sz = out->struct_size;
        *out = MiyuraRigChainTargetInfo{};
        out->struct_size = sz;
        out->target_chain = -1;
        out->built_target = -1;
        const auto it = st.ov.target.find(st.chains[chain].bones.front());
        if (it != st.ov.target.end()) {
            for (size_t c = 0; c < st.chains.size(); ++c)
                if (!st.chains[c].bones.empty() && st.chains[c].bones.front() == it->second.root) {
                    out->target_chain = static_cast<int32_t>(c);
                    break;
                }
            out->gate = it->second.gate ? 1u : 0u;
        }
        if (st.built_valid && st.built) {
            const BuiltModel& m = *st.built;
            const int32_t mi = chain < m.model_of_src.size() ? m.model_of_src[chain] : -1;
            if (mi >= 0 && static_cast<size_t>(mi) < m.target_src.size()) {
                out->built_target = m.target_src[static_cast<size_t>(mi)];
                out->gated = m.target_gated[static_cast<size_t>(mi)];
            }
        }
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_set_chain_companions(MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                const MiyuraRigCompanionRef* refs, uint32_t count, MiyuraRigError* err) {
    if (!ctx || (count > 0 && !refs)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (chain >= st.chains.size()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    const int32_t ci = static_cast<int32_t>(chain);
    if (node < 1u || node > 0x7FFFFFFFu) return fail_ref(err, CODE_BAD_CHAIN_REF, ci, -1, "node");
    const int32_t ni = static_cast<int32_t>(node);
    if (count > 16u) return fail_ref(err, CODE_BAD_CHAIN_REF, ci, ni, "count");
    for (uint32_t k = 0; k < count; ++k) {
        if (refs[k].chain >= st.chains.size()) return fail_ref(err, CODE_BAD_INDEX, ci, ni, "refs.chain");
        if (refs[k].chain == chain || refs[k].node < 1u) return fail_ref(err, CODE_BAD_CHAIN_REF, ci, ni, "refs");
        for (uint32_t j = 0; j < k; ++j)
            if (refs[j].chain == refs[k].chain && refs[j].node == refs[k].node)
                return fail_ref(err, CODE_BAD_CHAIN_REF, ci, ni, "refs");
    }
    return guarded([&]() -> MiyuraRigStatus {
        const std::pair<uint32_t, uint32_t> key(st.chains[chain].bones.front(), node);
        if (count == 0) {
            st.ov.companions.erase(key);
        } else {
            std::vector<std::pair<uint32_t, uint32_t>> v;
            for (uint32_t k = 0; k < count; ++k) v.emplace_back(st.chains[refs[k].chain].bones.front(), refs[k].node);
            st.ov.companions[key] = std::move(v);
        }
        st.built_valid = false;  // 不影响碰撞体选择与预检，只作废已构建模型
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_chain_companions(const MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                MiyuraRigCompanionRef* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() -> MiyuraRigStatus {
        std::vector<MiyuraRigCompanionRef> v;
        const auto it = st.ov.companions.find({st.chains[chain].bones.front(), node});
        if (it != st.ov.companions.end())
            for (const auto& r : it->second) {
                MiyuraRigCompanionRef o{UINT32_MAX, r.second};
                for (size_t c = 0; c < st.chains.size(); ++c)
                    if (!st.chains[c].bones.empty() && st.chains[c].bones.front() == r.first) {
                        o.chain = static_cast<uint32_t>(c);
                        break;
                    }
                v.push_back(o);
            }
        *needed = v.size();
        if (v.empty()) return MIYURA_RIG_OK;
        if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
        std::copy(v.begin(), v.end(), out);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_auto_x4_containment(MiyuraRigContext* ctx, uint32_t chain,
                                               const MiyuraRigX4ContainmentOptions* opts, MiyuraRigError* err) {
    if (!ctx || !opts) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || opts->struct_size < sizeof(MiyuraRigX4ContainmentOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (chain >= st.chains.size()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    const int32_t ci = static_cast<int32_t>(chain);
    if (opts->flags & ~7u) return fail_ref(err, CODE_BAD_FLAGS, ci, -1, "flags");
    if (opts->reserved0 != 0) return fail_ref(err, CODE_BAD_FLAGS, ci, -1, "reserved0");
    if (!std::isfinite(opts->margin)) return fail_ref(err, CODE_NON_FINITE_INPUT, ci, -1, "margin");
    if (!(opts->margin >= 0.0f) || !(opts->margin <= 1.0f)) return fail_ref(err, CODE_BAD_COLLIDER, ci, -1, "margin");
    return guarded([&]() -> MiyuraRigStatus {
        const ChainTopo& c = st.chains[chain];
        const uint32_t root = c.bones.front();
        X4PrimIn p;
        const bool clear = (opts->flags & MIYURA_RIG_X4_CONTAIN_CLEAR) != 0;
        if (!clear) {
            const int32_t ab = c.anchor_bone >= 0 ? c.anchor_bone : c.parent_bone;
            if (ab < 0 || static_cast<size_t>(ab) >= st.skel.bones.size()) return fail_ref(err, CODE_BAD_BONE_INDEX, ci, -1, "anchor");
            const std::vector<Vec3f> P =
                chain_node_positions(st.skel, c, (opts->flags & MIYURA_RIG_X4_CONTAIN_TERMINAL_LAST_BONE) != 0);
            if (P.size() < 2) return fail_ref(err, CODE_CHAIN_TOO_SHORT, ci);
            double lo[3] = {1e300, 1e300, 1e300}, hi[3] = {-1e300, -1e300, -1e300};
            for (const Vec3f& q : P)
                for (int k = 0; k < 3; ++k) {
                    lo[k] = std::min(lo[k], static_cast<double>(q[k]));
                    hi[k] = std::max(hi[k], static_cast<double>(q[k]));
                }
            double cen[3], A[3], B[3];
            for (int k = 0; k < 3; ++k) cen[k] = 0.5 * (lo[k] + hi[k]);
            const double margin = static_cast<double>(opts->margin);
            double R = 0.0;
            if (opts->flags & MIYURA_RIG_X4_CONTAIN_CAPSULE) {
                double up[3] = {0.0, 1.0, 0.0};
                if (st.bone_class.valid && st.frame.valid)
                    for (int k = 0; k < 3; ++k) up[k] = st.frame.ey[k];
                double ulo = 1e300, uhi = -1e300;
                for (const Vec3f& q : P) {
                    double d[3];
                    for (int k = 0; k < 3; ++k) d[k] = static_cast<double>(q[k]) - cen[k];
                    const double u = d[0] * up[0] + d[1] * up[1] + d[2] * up[2];
                    ulo = std::min(ulo, u);
                    uhi = std::max(uhi, u);
                    double h = 0.0;
                    for (int k = 0; k < 3; ++k) h += (d[k] - u * up[k]) * (d[k] - u * up[k]);
                    R = std::max(R, std::sqrt(h));
                }
                for (int k = 0; k < 3; ++k) {
                    A[k] = cen[k] + ulo * up[k];
                    B[k] = cen[k] + uhi * up[k];
                }
                p.kind = MIYURA_RIG_X4_INNER_CAPSULE;
            } else {
                for (const Vec3f& q : P) {
                    double h = 0.0;
                    for (int k = 0; k < 3; ++k) h += (static_cast<double>(q[k]) - cen[k]) * (static_cast<double>(q[k]) - cen[k]);
                    R = std::max(R, std::sqrt(h));
                }
                for (int k = 0; k < 3; ++k) A[k] = B[k] = cen[k];
                p.kind = MIYURA_RIG_X4_INNER_SPHERE;
            }
            // 换到锚点骨静止局部（静止矩阵已去缩放正交化：local = R^T (w - t)）
            const float* M = st.skel.bones[static_cast<size_t>(ab)].rest;
            auto to_local = [&](const double w[3], float out[3]) {
                const double d[3] = {w[0] - M[3], w[1] - M[7], w[2] - M[11]};
                for (int k = 0; k < 3; ++k)
                    out[k] = to_f32(d[0] * M[0 * 4 + k] + d[1] * M[1 * 4 + k] + d[2] * M[2 * 4 + k]);
            };
            to_local(A, p.a);
            if (p.kind == MIYURA_RIG_X4_INNER_CAPSULE) to_local(B, p.b);
            p.bone_a = static_cast<uint32_t>(ab);
            p.bone_b = p.kind == MIYURA_RIG_X4_INNER_CAPSULE ? static_cast<uint32_t>(ab) : kNoBone;
            p.radius_a = to_f32(R + margin);
            p.origin = kX4OriginContainment;
            p.owner_root = root;
        }
        std::shared_ptr<HostInX24> h = hostin_x24_edit(st);
        h->prims.erase(std::remove_if(h->prims.begin(), h->prims.end(),
                                      [&](const X4PrimIn& q) { return q.origin == kX4OriginContainment && q.owner_root == root; }),
                       h->prims.end());
        if (!clear) h->prims.push_back(p);
        st.hostin_x24 = h;
        st.built_valid = false;
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

// 静态主碰撞体的节点排除掩码
MiyuraRigStatus miyura_rig_set_collider_node_mask(MiyuraRigContext* ctx, uint32_t chain, uint32_t collider,
                                                 uint64_t exclude_mask, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (chain >= st.chains.size() || st.chains[chain].bones.empty()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    if (collider >= st.prims.size()) return fail_ref(err, CODE_BAD_INDEX, static_cast<int32_t>(chain), -1, "collider");
    return guarded([&]() -> MiyuraRigStatus {
        const std::pair<uint32_t, uint32_t> key{st.chains[chain].bones.front(), collider};
        if (exclude_mask == 0)
            st.ov.node_mask.erase(key);
        else
            st.ov.node_mask[key] = exclude_mask;
        st.built_valid = false;  // 不影响碰撞体选择与预检，只作废已构建模型
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_collider_node_mask(const MiyuraRigContext* ctx, uint32_t chain, uint32_t collider,
                                                 uint64_t* out_mask) {
    if (!ctx || !out_mask) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    *out_mask = 0;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || st.chains[chain].bones.empty()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    auto it = st.ov.node_mask.find({st.chains[chain].bones.front(), collider});
    if (it != st.ov.node_mask.end()) *out_mask = it->second;
    return MIYURA_RIG_OK;
}

// 五点朝向参考（按根骨记；目标链同样按根骨记，重新发现后仍跟随）
MiyuraRigStatus miyura_rig_set_node_orient_ref(MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                              const MiyuraRigOrientRef* ref, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (ref && ref->struct_size < sizeof(MiyuraRigOrientRef))) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return fail_ref(err, CODE_WRONG_STATE, -1);
    if (chain >= st.chains.size() || st.chains[chain].bones.empty()) return fail_ref(err, CODE_BAD_INDEX, -1, -1, "chain");
    if (node < 1 || node >= st.chains[chain].node_count)
        return fail_ref(err, CODE_BAD_INDEX, static_cast<int32_t>(chain), -1, "node");
    std::array<Overrides::OrientTarget, 5> tg{};
    if (ref) {
        if (ref->flags != 0u) return fail_ref(err, CODE_BAD_FLAGS, static_cast<int32_t>(chain), -1, "flags");
        const MiyuraRigOrientTarget* t[5] = {&ref->n, &ref->u, &ref->d, &ref->l, &ref->r};
        for (int j = 0; j < 5; ++j) {
            if (t[j]->chain >= st.chains.size() || st.chains[t[j]->chain].bones.empty() || t[j]->is_terminal > 1u ||
                (t[j]->is_terminal && t[j]->node != 0u) ||
                (!t[j]->is_terminal && t[j]->node >= st.chains[t[j]->chain].node_count))
                return fail_ref(err, CODE_BAD_CHAIN_REF, static_cast<int32_t>(chain), -1, "target");
            tg[static_cast<size_t>(j)] = {st.chains[t[j]->chain].bones.front(), t[j]->node, t[j]->is_terminal};
        }
    }
    return guarded([&]() -> MiyuraRigStatus {
        const std::pair<uint32_t, uint32_t> key{st.chains[chain].bones.front(), node};
        if (!ref)
            st.ov.orient.erase(key);
        else
            st.ov.orient[key] = tg;
        st.built_valid = false;
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_node_orient_ref(const MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                              MiyuraRigOrientRef* out, uint32_t* out_set) {
    if (!ctx || !out || !out_set) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigOrientRef)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    const uint32_t ss = out->struct_size;
    std::memset(out, 0, sizeof(MiyuraRigOrientRef));
    out->struct_size = ss;
    *out_set = 0;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || st.chains[chain].bones.empty()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const auto it = st.ov.orient.find({st.chains[chain].bones.front(), node});
    if (it == st.ov.orient.end()) return MIYURA_RIG_OK;
    MiyuraRigOrientTarget* t[5] = {&out->n, &out->u, &out->d, &out->l, &out->r};
    for (int j = 0; j < 5; ++j) {
        const Overrides::OrientTarget& o = it->second[static_cast<size_t>(j)];
        uint32_t c = 0;
        for (; c < st.chains.size(); ++c)
            if (!st.chains[c].bones.empty() && st.chains[c].bones.front() == o.root) break;
        if (c == st.chains.size()) return MIYURA_RIG_OK;  // 目标链已不存在：视为未设置
        t[j]->chain = c;
        t[j]->node = o.node;
        t[j]->is_terminal = o.term;
    }
    *out_set = 1;
    return MIYURA_RIG_OK;
}

}  // extern "C"
