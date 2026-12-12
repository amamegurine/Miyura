// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 世界空间定向碰撞体追加与按预设 X2 自动连携 C ABI（miyura_rig.h）。无全局可变状态。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <map>
#include <string_view>
#include <utility>
#include <vector>

#include "abi_util.h"
#include "context.h"
#include "hostconv.h"
#include "physics_rig.h"
#include "rigmodel.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

bool bad_unit_f(float v, float lo, float hi) {
    return !std::isfinite(v) || !(v >= lo) || !(v <= hi) || (v == 0.0f && std::signbit(v));
}

MiyuraRigStatus fail_state(MiyuraRigError* out) {
    Error e;
    e.code = CODE_WRONG_STATE;
    fill_error(out, e);
    return status_from_code(e.code);
}

MiyuraRigStatus fail_prim(MiyuraRigError* out, uint32_t code, int32_t idx, uint32_t bone_a, const Skeleton& skel) {
    Error e;
    e.code = code;
    e.object_kind = OBJ_COLLIDER;
    e.object_index = idx;
    if (bone_a < skel.bones.size()) {
        e.bone_index = static_cast<int32_t>(bone_a);
        e.bone_name = skel.bones[bone_a].name;
    } else if (bone_a <= static_cast<uint32_t>(std::numeric_limits<int32_t>::max())) {
        e.bone_index = static_cast<int32_t>(bone_a);
    }
    fill_error(out, e);
    return status_from_code(code);
}

MiyuraRigStatus fail_x2_arg(MiyuraRigError* out, uint32_t code, const char* field) {
    Error e;
    e.code = code;
    e.object_kind = OBJ_MODEL;
    e.object_index = -1;
    if (field) e.field_name = field;
    fill_error(out, e);
    return MIYURA_RIG_ERR_INVALID_ARGUMENT;
}

bool make_sphere_prim(const MiyuraRigWorldColliderPrim& s, const double center_auth[3], double r_auth, Prim& out) {
    Prim p;
    p.shape = MIYURA_RIG_SHAPE_SPHERE;
    p.bone_a = s.bone_a;
    p.bone_b = kNoBone;
    p.group = s.group;
    p.mask = s.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : s.ignore_mask;
    p.source = s.source;
    p.secondary = (s.flags & MIYURA_RIG_COLLIDER_LAYER_SECONDARY) != 0u;
    p.radius = to_f32(r_auth);
    if (!std::isfinite(p.radius)) return false;
    for (int j = 0; j < 3; ++j) {
        p.a[j] = to_f32(center_auth[j]);
        p.b[j] = 0.0f;
        if (!std::isfinite(p.a[j])) return false;
    }
    out = p;
    return true;
}

bool make_capsule_prim(const MiyuraRigWorldColliderPrim& s, const double pa_auth[3], const double pb_auth[3],
                       double r_auth, Prim& out) {
    Prim p;
    p.shape = MIYURA_RIG_SHAPE_CAPSULE;
    p.bone_a = s.bone_a;
    p.bone_b = s.bone_a;
    p.group = s.group;
    p.mask = s.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : s.ignore_mask;
    p.source = s.source;
    p.secondary = (s.flags & MIYURA_RIG_COLLIDER_LAYER_SECONDARY) != 0u;
    p.radius = to_f32(r_auth);
    if (!std::isfinite(p.radius)) return false;
    for (int j = 0; j < 3; ++j) {
        p.a[j] = to_f32(pa_auth[j]);
        p.b[j] = to_f32(pb_auth[j]);
        if (!std::isfinite(p.a[j]) || !std::isfinite(p.b[j])) return false;
    }
    out = p;
    return true;
}

}  // namespace

extern "C" {

MiyuraRigStatus miyura_rig_add_world_collider_prims(MiyuraRigContext* ctx, const MiyuraRigWorldColliderPrim* prims,
                                                    uint32_t count, MiyuraRigError* err) {
    if (!ctx || (count > 0 && !prims)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv || !st.has_skel) return fail_state(err);
    if (count == 0) {
        clear_error(err);
        return MIYURA_RIG_OK;
    }
    return guarded([&]() -> MiyuraRigStatus {
        if (count > (1u << 20)) return fail_prim(err, CODE_LIMIT_EXCEEDED, -1, kNoBone, st.skel);
        const uint32_t nb = static_cast<uint32_t>(st.skel.bones.size());
        const double U = st.conv.unit_scale;
        std::vector<Prim> added;
        added.reserve(count);

        for (uint32_t i = 0; i < count; ++i) {
            const MiyuraRigWorldColliderPrim& s = prims[i];
            const int32_t ii = static_cast<int32_t>(i);
            if (s.bone_a >= nb) return fail_prim(err, CODE_BAD_BONE_INDEX, ii, s.bone_a, st.skel);
            if (!(s.group <= 15u || s.group == MIYURA_RIG_GROUP_UNSPECIFIED) || s.ignore_mask > 0xFFFFu)
                return fail_prim(err, CODE_BAD_COLLIDER, ii, s.bone_a, st.skel);
            if (s.flags & ~MIYURA_RIG_COLLIDER_LAYER_SECONDARY) return fail_prim(err, CODE_BAD_FLAGS, ii, s.bone_a, st.skel);
            if (s.shape_hint != MIYURA_RIG_WORLD_COLLIDER_AUTO && s.shape_hint != MIYURA_RIG_WORLD_COLLIDER_SPHERE &&
                s.shape_hint != MIYURA_RIG_WORLD_COLLIDER_CAPSULE && s.shape_hint != MIYURA_RIG_WORLD_COLLIDER_BOX)
                return fail_prim(err, CODE_BAD_COLLIDER, ii, s.bone_a, st.skel);
            if (!std::isfinite(s.fallback_radius) || s.fallback_radius < 0.0)
                return fail_prim(err, CODE_BAD_COLLIDER, ii, s.bone_a, st.skel);
            for (int k = 0; k < 3; ++k) {
                if (!std::isfinite(s.dimensions[k])) return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                if (s.dimensions[k] < 0.0) return fail_prim(err, CODE_BAD_COLLIDER, ii, s.bone_a, st.skel);
            }

            double c[3]{};
            double a[3][3]{};
            const uint32_t fcode = world_frame_to_bone_local(st.conv, st.skel.bones[s.bone_a].rest, s.world_matrix,
                                                             s.ref_bone_world, c, a, st.arm_rest_world());
            if (fcode != CODE_NONE) return fail_prim(err, fcode, ii, s.bone_a, st.skel);

            // 维数退化处理
            if (s.dimensions[0] <= 1e-6 || s.dimensions[1] <= 1e-6 || s.dimensions[2] <= 1e-6) {
                if (s.fallback_radius > 0.0) {
                    Prim p;
                    if (!make_sphere_prim(s, c, s.fallback_radius * U, p))
                        return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                    added.push_back(p);
                }
                continue;
            }

            // 三轴按尺寸降序（平局按轴下标 0 < 1 < 2 确定性破平）
            int idx[3] = {0, 1, 2};
            std::sort(idx, idx + 3, [&](int p, int q) {
                if (s.dimensions[p] != s.dimensions[q]) return s.dimensions[p] > s.dimensions[q];
                return p < q;
            });
            const int k0 = idx[0], k1 = idx[1], k2 = idx[2];
            const double d0 = s.dimensions[k0], d1 = s.dimensions[k1], d2 = s.dimensions[k2];

            if (s.shape_hint == MIYURA_RIG_WORLD_COLLIDER_SPHERE ||
                (s.shape_hint == MIYURA_RIG_WORLD_COLLIDER_AUTO && d0 <= 1.05 * d2)) {
                Prim p;
                if (!make_sphere_prim(s, c, 0.5 * d1 * U, p))
                    return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                added.push_back(p);
            } else if (s.shape_hint == MIYURA_RIG_WORLD_COLLIDER_CAPSULE ||
                       (s.shape_hint == MIYURA_RIG_WORLD_COLLIDER_AUTO && d1 <= 1.15 * d2)) {
                const double r = 0.25 * (d1 + d2);
                const double h = std::max(0.0, 0.5 * d0 - r);
                if (h <= 1e-5) {
                    Prim p;
                    if (!make_sphere_prim(s, c, r * U, p))
                        return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                    added.push_back(p);
                } else {
                    const double h_auth = h * U;
                    double pa[3], pb[3];
                    for (int j = 0; j < 3; ++j) {
                        pa[j] = c[j] - h_auth * a[k0][j];
                        pb[j] = c[j] + h_auth * a[k0][j];
                    }
                    Prim p;
                    if (!make_capsule_prim(s, pa, pb, r * U, p))
                        return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                    added.push_back(p);
                }
            } else {
                // BOX：内切平行胶囊阵列
                const double r = 0.5 * d2;
                const double h0 = std::max(0.0, 0.5 * d0 - r);
                const double w1 = std::max(0.0, 0.5 * d1 - r);
                double offsets[3] = {0.0, 0.0, 0.0};
                int n_caps = 1;
                if (w1 <= 0.25 * r) {
                    n_caps = 1;
                    offsets[0] = 0.0;
                } else if (d1 <= 2.5 * d2) {
                    n_caps = 2;
                    offsets[0] = -w1;
                    offsets[1] = w1;
                } else {
                    n_caps = 3;
                    offsets[0] = -w1;
                    offsets[1] = 0.0;
                    offsets[2] = w1;
                }
                const double r_auth = r * U;
                const double h0_auth = h0 * U;
                for (int m = 0; m < n_caps; ++m) {
                    const double off_auth = offsets[m] * U;
                    double ck[3];
                    for (int j = 0; j < 3; ++j) ck[j] = c[j] + off_auth * a[k1][j];
                    if (h0 <= 1e-5) {
                        Prim p;
                        if (!make_sphere_prim(s, ck, r_auth, p))
                            return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                        added.push_back(p);
                    } else {
                        double pa[3], pb[3];
                        for (int j = 0; j < 3; ++j) {
                            pa[j] = ck[j] - h0_auth * a[k0][j];
                            pb[j] = ck[j] + h0_auth * a[k0][j];
                        }
                        Prim p;
                        if (!make_capsule_prim(s, pa, pb, r_auth, p))
                            return fail_prim(err, CODE_NON_FINITE_INPUT, ii, s.bone_a, st.skel);
                        added.push_back(p);
                    }
                }
            }
        }

        if (st.prims.size() > (1u << 20) || added.size() > (1u << 20) - st.prims.size())
            return fail_prim(err, CODE_LIMIT_EXCEEDED, -1, kNoBone, st.skel);

        st.prims.insert(st.prims.end(), added.begin(), added.end());
        st.has_prims = true;
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_auto_x2_for_preset(MiyuraRigContext* ctx, const char* preset_name, size_t preset_name_len,
                                               const MiyuraRigX2SuggestOptions* opts, uint32_t iteration_count,
                                               MiyuraRigError* err) {
    if (!ctx || !opts || (!preset_name && preset_name_len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || opts->struct_size < sizeof(MiyuraRigX2SuggestOptions))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.chains_valid || !st.grouped) return fail_state(err);
    if (opts->flags & ~3u) return fail_x2_arg(err, CODE_BAD_FLAGS, "flags");
    if (bad_unit_f(opts->stiffness, 0.0f, 1.0f)) return fail_x2_arg(err, CODE_OUT_OF_RANGE, "stiffness");
    if (!std::isfinite(opts->max_stretch_ratio) || !(opts->max_stretch_ratio >= 1.0f) ||
        !(opts->max_stretch_ratio <= 1000.0f))
        return fail_x2_arg(err, CODE_OUT_OF_RANGE, "max_stretch_ratio");
    if (iteration_count < 1u || iteration_count > 16u) return fail_x2_arg(err, CODE_OUT_OF_RANGE, "iteration_count");

    return guarded([&]() -> MiyuraRigStatus {
        bool any_group_pipeline = false;
        for (const ChainTopo& c : st.chains) {
            if (c.skip_reason != 0 || c.preset_index < 0) continue;
            const size_t pi = static_cast<size_t>(c.preset_index);
            if (c.collision_enabled && pi < ctx->presets.presets.size() && ctx->presets.presets[pi].chain.collision_mode != 0) {
                any_group_pipeline = true;
                break;
            }
        }
        if (!any_group_pipeline) return miyura_rig_set_x2_links(ctx, nullptr, 0, err);

        const bool term = (opts->flags & MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE) != 0;
        const std::string target_preset(preset_name ? preset_name : "", preset_name_len);
        // 跨锚点统一裙环分组（躯干 / 腿根 / 各自静态挂点上的同高度带链合成一个环），取代按 {锚点骨, 规则} 分组
        const std::vector<std::vector<uint32_t>> rings = collect_skirt_rings(
            st.skel, st.chains, ctx->presets, target_preset, st.bone_class.valid ? &st.frame : nullptr, term);
        struct Ent {
            uint32_t chain, nodes;
        };
        std::vector<MiyuraRigX2Link> links;
        for (const std::vector<uint32_t>& ring : rings) {
            if (ring.size() < 2) continue;
            std::vector<Ent> g;
            for (uint32_t ci : ring)
                g.push_back({ci, static_cast<uint32_t>(chain_node_positions(st.skel, st.chains[ci], term).size())});
            auto add = [&](const Ent& p, const Ent& q) {
                MiyuraRigX2Link l{};
                l.chain_a = p.chain < q.chain ? p.chain : q.chain;
                l.chain_b = p.chain < q.chain ? q.chain : p.chain;
                l.first_depth = 1;
                l.pair_count = (p.nodes < q.nodes ? p.nodes : q.nodes) - 1u;
                l.stiffness = opts->stiffness;
                l.max_stretch_ratio = opts->max_stretch_ratio;
                links.push_back(l);
            };
            for (size_t i = 0; i + 1 < g.size(); ++i) add(g[i], g[i + 1]);
            if ((opts->flags & MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP) && g.size() >= 3) add(g.back(), g.front());
        }

        if (!links.empty()) {
            const MiyuraRigStatus st_set =
                miyura_rig_set_x2_links(ctx, links.data(), static_cast<uint32_t>(links.size()), err);
            if (st_set != MIYURA_RIG_OK) return st_set;
            const float iter_f = static_cast<float>(iteration_count);
            return miyura_rig_set_extension_param(ctx, 2u, "iteration_count", 15, &iter_f, 1, err);
        }
        return miyura_rig_set_x2_links(ctx, nullptr, 0, err);
    });
}

}  // extern "C"
