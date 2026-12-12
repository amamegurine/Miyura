// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 蒙皮网格拟合身体碰撞体 C ABI（miyura_rig.h）。无全局可变状态。
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include "abi_util.h"
#include "hostin_x24.h"
#include "classify.h"
#include "context.h"
#include "mesh_fit.h"
#include "physics_rig.h"
#include "rigmodel.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

// PMX 混合拟合（PHYS_FLAG_SKIP_STATIC_COLLIDERS + fit_mesh_colliders）：网格拟合原语顶替被跳过的 PMX 静态刚体，
// 沿用作者给静态刚体设的碰撞组与忽略掩码。调用方未显式指定 group 时，每个拟合原语沿 bone_a 父链上溯，
// 取最近一根挂有合格静态刚体的骨，继承其下标最小者的 group / mask；祖先链上没有则保持 UNSPECIFIED（同旧行为，不漏碰）。
// 合格 = STATIC、所附骨有效、group <= 15、且未屏蔽全部 16 组（(mask & 0xFFFF) == 0xFFFF 的纯关节占位锚点刚体跳过）。
// 纯拓扑规则，不看骨名；非 PMX 模式、未跳过静态刚体或调用方显式给 group 时零改动。只改 group / mask / 标记，不动几何。
void inherit_pmx_filter(const ModelState& st, const MiyuraRigMeshFitOptions& o, std::vector<Prim>& fitted) {
    const HostInPhys* h = hostin_phys_get(st);
    if (!h || (h->flags & MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS) == 0u || o.group != MIYURA_RIG_GROUP_UNSPECIFIED) return;
    const size_t nb = st.skel.bones.size();
    std::vector<int32_t> stat(nb, -1);
    for (size_t i = 0; i < h->bodies.size(); ++i) {
        const PhysBodyIn& b = h->bodies[i];
        if (b.kind != MIYURA_RIG_PBODY_STATIC || b.bone == kNoBone || b.bone >= nb) continue;
        if (!(b.group <= 15u)) continue;
        if ((b.mask & 0xFFFFu) == 0xFFFFu) continue;  // 纯关节占位锚点刚体
        if (stat[b.bone] >= 0) continue;              // 同骨多个合格静态刚体：取下标最小者
        stat[b.bone] = static_cast<int32_t>(i);
    }
    for (Prim& p : fitted) {
        if (p.source != MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT || p.group != MIYURA_RIG_GROUP_UNSPECIFIED) continue;
        int32_t bone = (p.bone_a < nb) ? static_cast<int32_t>(p.bone_a) : -1;
        for (size_t guard = 0; bone >= 0 && static_cast<size_t>(bone) < nb && guard <= nb; ++guard) {
            const int32_t si = stat[static_cast<size_t>(bone)];
            if (si >= 0) {
                const PhysBodyIn& b = h->bodies[static_cast<size_t>(si)];
                p.group = b.group;
                p.mask = b.mask & 0xFFFFu;
                p.pmx_filter_inherited = true;
                break;
            }
            bone = st.skel.bones[static_cast<size_t>(bone)].parent;
        }
    }
}

MiyuraRigStatus fail_arg(MiyuraRigError* out, uint32_t code, const char* field) {
    Error e;
    e.code = code;
    e.object_kind = OBJ_MODEL;
    e.object_index = -1;
    if (field) e.field_name = field;
    fill_error(out, e);
    return (code == CODE_WRONG_STATE || code == CODE_LIMIT_EXCEEDED) ? status_from_code(code) : MIYURA_RIG_ERR_INVALID_ARGUMENT;
}

bool bad_f(float v, float lo, float hi, bool lo_open) {
    return !std::isfinite(v) || (lo_open ? !(v > lo) : !(v >= lo)) || !(v <= hi);
}

constexpr uint32_t kMaxPrims = 1u << 20;

}  // namespace

extern "C" {

MiyuraRigStatus miyura_rig_mesh_fit_options_default(MiyuraRigMeshFitOptions* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    *out = mesh_fit_default_options();
    return MIYURA_RIG_OK;
}

MiyuraRigMeshFitInput SkinData::as_input() const {
    MiyuraRigMeshFitInput in{};
    in.struct_size = sizeof in;
    in.vertex_count = vertex_count;
    in.positions = positions_raw.empty() ? nullptr : positions_raw.data();
    in.primary_bone = primary_bone.empty() ? nullptr : primary_bone.data();
    in.weight_offsets = weight_offsets.empty() ? nullptr : weight_offsets.data();
    in.weight_bones = weight_bones.empty() ? nullptr : weight_bones.data();
    in.weights = weights.empty() ? nullptr : weights.data();
    in.mesh_ids = mesh_id.empty() ? nullptr : mesh_id.data();
    return in;
}

MiyuraRigStatus miyura_rig_set_skin(MiyuraRigContext* ctx, const MiyuraRigMeshFitInput* in, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (in && in->struct_size < offsetof(MiyuraRigMeshFitInput, mesh_ids))) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv || !st.has_skel) return fail_arg(err, CODE_WRONG_STATE, nullptr);
    if (in && in->vertex_count > 0) {
        if (!in->positions) return MIYURA_RIG_ERR_NULL_POINTER;
        if (!in->primary_bone && (!in->weight_offsets || !in->weight_bones || !in->weights)) return MIYURA_RIG_ERR_NULL_POINTER;
        if (in->vertex_count > (1u << 28)) return fail_arg(err, CODE_LIMIT_EXCEEDED, "vertex_count");
    }
    return guarded([&]() -> MiyuraRigStatus {
        SkinData sd;
        if (in) {
            const uint32_t n = in->vertex_count;
            const size_t esz = st.conv.element_type ? sizeof(double) : sizeof(float);
            sd.valid = true;
            sd.vertex_count = n;
            const uint8_t* pb = static_cast<const uint8_t*>(in->positions);
            if (n) sd.positions_raw.assign(pb, pb + esz * 3u * n);
            if (in->primary_bone) sd.primary_bone.assign(in->primary_bone, in->primary_bone + n);
            if (n && in->struct_size >= sizeof(MiyuraRigMeshFitInput) && in->mesh_ids) sd.mesh_id.assign(in->mesh_ids, in->mesh_ids + n);
            if (in->weight_offsets && n) {
                sd.weight_offsets.assign(in->weight_offsets, in->weight_offsets + n + 1u);
                const uint32_t tot = sd.weight_offsets.back();
                sd.weight_bones.assign(in->weight_bones, in->weight_bones + tot);
                sd.weights.assign(in->weights, in->weights + tot);
            }
            sd.pos_auth.resize(static_cast<size_t>(n) * 3u);
            for (uint32_t v = 0; v < n; ++v) {
                double h[3], o[3];
                for (int k = 0; k < 3; ++k) h[k] = read_element(st.conv, in->positions, static_cast<size_t>(v) * 3u + static_cast<size_t>(k));
                convert_point_d(st.arm_conv(), h, o);  // 骨架局部：U * s，不减原点
                for (int k = 0; k < 3; ++k) sd.pos_auth[static_cast<size_t>(v) * 3u + static_cast<size_t>(k)] = to_f32(o[k]);
            }
        }
        st.skin = std::move(sd);
        st.bone_class.clear();
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_set_world_up(MiyuraRigContext* ctx, const float up[3], MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv) return fail_arg(err, CODE_WRONG_STATE, nullptr);
    double u[3] = {0, 1, 0};
    if (up) {
        double l2 = 0;
        for (int k = 0; k < 3; ++k) {
            u[k] = up[k];
            l2 += u[k] * u[k];
        }
        if (!std::isfinite(l2) || l2 < 1e-24) return fail_arg(err, CODE_NON_FINITE_INPUT, "up");
    }
    return guarded([&]() -> MiyuraRigStatus {
        st.has_world_up = up != nullptr;
        for (int k = 0; k < 3; ++k) st.world_up_host[k] = u[k];
        st.bone_class.clear();
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_fit_mesh_colliders(MiyuraRigContext* ctx, const MiyuraRigMeshFitInput* in,
                                              const MiyuraRigMeshFitOptions* opts, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (in && in->struct_size < offsetof(MiyuraRigMeshFitInput, mesh_ids)) ||
        (opts && opts->struct_size < sizeof(MiyuraRigMeshFitOptions)))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!in && !st.skin.valid) return MIYURA_RIG_ERR_NULL_POINTER;  // in 为空时复用 miyura_rig_set_skin 存下的蒙皮
    if (!st.has_conv || !st.has_skel || !st.chains_valid) return fail_arg(err, CODE_WRONG_STATE, nullptr);
    const MiyuraRigMeshFitInput skin_in = in ? MiyuraRigMeshFitInput{} : st.skin.as_input();
    in = in ? in : &skin_in;
    const MiyuraRigMeshFitOptions o = opts ? *opts : mesh_fit_default_options();
    if (o.flags & ~7u) return fail_arg(err, CODE_BAD_FLAGS, "flags");
    if (o.reserved0 != 0) return fail_arg(err, CODE_BAD_FLAGS, "reserved0");
    if (o.min_vertices < 1u) return fail_arg(err, CODE_OUT_OF_RANGE, "min_vertices");
    if (!(o.group <= 15u || o.group == MIYURA_RIG_GROUP_UNSPECIFIED) || o.ignore_mask > 0xFFFFu)
        return fail_arg(err, CODE_BAD_COLLIDER, "group");
    if (bad_f(o.radius_quantile, 0.0f, 1.0f, true)) return fail_arg(err, CODE_OUT_OF_RANGE, "radius_quantile");
    if (bad_f(o.end_quantile, 0.0f, 0.25f, false)) return fail_arg(err, CODE_OUT_OF_RANGE, "end_quantile");
    if (bad_f(o.min_weight, 0.0f, 1.0f, false)) return fail_arg(err, CODE_OUT_OF_RANGE, "min_weight");
    if (bad_f(o.min_bone_length, 0.0f, 1.0e6f, false)) return fail_arg(err, CODE_OUT_OF_RANGE, "min_bone_length");
    if (bad_f(o.min_radius, 0.0f, 1.0e6f, false)) return fail_arg(err, CODE_OUT_OF_RANGE, "min_radius");
    if (bad_f(o.radius_margin, 0.0f, 1.0e6f, false)) return fail_arg(err, CODE_OUT_OF_RANGE, "radius_margin");
    if (in->vertex_count > 0) {
        if (!in->positions) return MIYURA_RIG_ERR_NULL_POINTER;
        if (!in->primary_bone && (!in->weight_offsets || !in->weight_bones || !in->weights)) return MIYURA_RIG_ERR_NULL_POINTER;
        if (in->vertex_count > (1u << 28)) return fail_arg(err, CODE_LIMIT_EXCEEDED, "vertex_count");
    }

    return guarded([&]() -> MiyuraRigStatus {
        std::vector<Prim> fitted;
        MeshFitState res;
        Error e;
        std::vector<X4PrimIn> tapered;
        if (in->vertex_count == 0) {
            res.clear();
            res.valid = true;
            res.info.struct_size = sizeof(MiyuraRigMeshFitInfo);
            res.info.valid = 1;
        } else {
            // PMX 混合模式（跳过原生静态刚体后显式调用 fit_mesh_colliders）：按需在局部临时运行 classify_skeleton，
            // 不写回 st.bone_class / st.frame，避免干扰 PMX 链发现与分组。
            BoneClassification local_bc;
            BodyFrame local_fr;
            const BoneClassification* bc_ovr = nullptr;
            const BodyFrame* fr_ovr = nullptr;
            if (st.hostin_phys && !st.bone_class.valid && st.skin.valid) {
                double up[3] = {0.0, 1.0, 0.0};
                if (st.has_world_up) convert_dir_d(st.conv, st.world_up_host, up);
                else if (st.has_arm_up) convert_dir_d(st.conv, st.arm_up_host, up);
                if (classify_skeleton(st.skel, st.skin, ctx->rules, up, local_bc, local_fr) && local_bc.valid) {
                    bc_ovr = &local_bc;
                    fr_ovr = &local_fr;
                }
            }
            // 没有 primary_bone 时 weight_offsets 至少要有 vertex_count + 1 个元素（调用方保证）
            if (!mesh_fit_run(st, *in, o, fitted, res, e, bc_ovr, fr_ovr, &tapered)) {
                fill_error(err, e);
                return status_from_code(e.code);
            }
        }
        inherit_pmx_filter(st, o, fitted);
        size_t kept = 0;
        for (const Prim& p : st.prims) kept += p.source != MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT ? 1u : 0u;
        if (kept > kMaxPrims || fitted.size() > kMaxPrims - kept) return fail_arg(err, CODE_LIMIT_EXCEEDED, nullptr);

        st.prims.erase(std::remove_if(st.prims.begin(), st.prims.end(),
                                      [](const Prim& p) { return p.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT; }),
                       st.prims.end());
        st.prims.insert(st.prims.end(), fitted.begin(), fitted.end());
        st.has_prims = true;
        // 上一次拟合的渐细胶囊整体替换（无渐细结果且原本没有时不动 X4 存储，逐位同旧版）
        const HostInX24* h0 = hostin_x24_get(st);
        bool had = false;
        if (h0)
            for (const X4PrimIn& q : h0->prims) had = had || q.origin == kX4OriginMeshFit;
        if (had || !tapered.empty()) {
            std::shared_ptr<HostInX24> h = hostin_x24_edit(st);
            h->prims.erase(std::remove_if(h->prims.begin(), h->prims.end(),
                                          [](const X4PrimIn& q) { return q.origin == kX4OriginMeshFit; }),
                           h->prims.end());
            h->prims.insert(h->prims.end(), tapered.begin(), tapered.end());
            st.hostin_x24 = h;
        }
        res.last_opts = o;  // 保存本次生效拟合选项供 .miyura editor.mesh_fit 非默认写出
        st.meshfit = std::move(res);
        st.invalidate_from_chains();
        if (in->vertex_count > 0) mesh_fit_chain_radii(st, ctx->presets, *in);  // 次级链节点半径取蒙皮截面（[T3]）
        if (in->vertex_count > 0) mesh_fit_chain_extents(st, *in);  // X12 下摆延伸 / X4 截面推导
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_mesh_fit_info(const MiyuraRigContext* ctx, MiyuraRigMeshFitInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigMeshFitInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const uint32_t sz = out->struct_size;
    *out = ctx->model.meshfit.valid ? ctx->model.meshfit.info : MiyuraRigMeshFitInfo{};
    out->struct_size = sz;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_mesh_fit_entries(const MiyuraRigContext* ctx, MiyuraRigMeshFitEntry* out, size_t cap,
                                                size_t* needed) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    return write_array(ctx->model.meshfit.entries, out, cap, needed);
}

MiyuraRigStatus miyura_rig_get_collider_source(const MiyuraRigContext* ctx, uint32_t index, uint32_t* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.has_prims) return MIYURA_RIG_ERR_WRONG_STATE;
    if (index >= ctx->model.prims.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    *out = ctx->model.prims[index].source;
    return MIYURA_RIG_OK;
}

}  // extern "C"
