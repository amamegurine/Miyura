// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C ABI 薄封装：建模期（宿主约定、骨架、候选、链、碰撞体、预检、模型构建与映射表）。无全局可变状态；异常不越过边界。
#include <algorithm>
#include <cmath>
#include <cstring>

#include "classify.h"
#include "abi_util.h"
#include "c3_screen.h"
#include "context.h"
#include "physics_rig.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

Error make_err(uint32_t code, uint32_t kind = OBJ_NONE, int32_t idx = -1) {
    Error e;
    e.code = code;
    e.object_kind = kind;
    e.object_index = idx;
    return e;
}

MiyuraRigStatus fail_err(MiyuraRigError* out, const Error& e) {
    fill_error(out, e);
    return status_from_code(e.code);
}

MiyuraRigStatus wrong_state(MiyuraRigError* out) { return fail_err(out, make_err(CODE_WRONG_STATE)); }

MiyuraRigStatus bad_arg(MiyuraRigError* out, uint32_t code, uint32_t kind, int32_t idx) {
    return fail_err(out, make_err(code, kind, idx));
}

}  // namespace

extern "C" {

// ------------------------------------------------------------------ 宿主约定
MiyuraRigStatus miyura_rig_set_host_convention(MiyuraRigContext* ctx, const MiyuraRigHostConvention* conv,
                                               MiyuraRigError* err) {
    if (!ctx || !conv) return MIYURA_RIG_ERR_NULL_POINTER;
    if (conv->struct_size < sizeof(MiyuraRigHostConvention) || !err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return guarded([&]() -> MiyuraRigStatus {
        HostConvention hc;
        Error e;
        if (!make_host_convention(*conv, hc, e)) return fail_err(err, e);
        ModelState& st = ctx->model;
        st.conv = hc;
        st.has_conv = true;
        st.clear_armature_world();
        st.has_skel = false;
        st.skel = Skeleton();
        st.ov = Overrides();
        st.invalidate_from_skeleton();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

// 建模期骨架世界矩阵：只取均匀缩放换算骨架局部静态几何；派生体型向上轴；作废骨架及其后全部阶段
MiyuraRigStatus miyura_rig_set_armature_world(MiyuraRigContext* ctx, const void* arm_world, uint32_t flags,
                                              MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv) return wrong_state(err);
    if (flags & ~MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP) return bad_arg(err, CODE_BAD_FLAGS, OBJ_CONVENTION, -1);
    return guarded([&]() -> MiyuraRigStatus {
        const HostConvention& c = st.conv;
        double A[4][4], R[3][3], s = 1.0;
        if (arm_world) {
            const uint32_t code = extract_armature_scale_d(c, arm_world, A, s, R);
            if (code != CODE_NONE) return bad_arg(err, code, OBJ_CONVENTION, -1);
            if ((c.flags & MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE) && std::fabs(s - 1.0) > 1e-6)
                return bad_arg(err, CODE_BAD_HOST_CONVENTION, OBJ_CONVENTION, -1);
        }
        st.clear_armature_world();
        if (arm_world) {
            st.has_armature_world = true;
            st.armature_scale = s;
            st.conv_arm.unit_scale = c.unit_scale * s;
            for (int k = 0; k < 3; ++k) st.conv_arm.origin[k] = 0.0;
            // 权威空间 R = S R_host S^T，t = U * S * (t_host - origin)
            for (int j = 0; j < 3; ++j)
                for (int l = 0; l < 3; ++l) {
                    const double v = R[c.perm[j]][c.perm[l]];
                    st.arm_auth[3 * j + l] = (c.sign[j] * c.sign[l] > 0) ? v : -v;
                }
            const double t_host[3] = {A[0][3], A[1][3], A[2][3]};
            double t_auth[3];
            convert_point_d(c, t_host, t_auth);
            for (int k = 0; k < 3; ++k) st.arm_auth[9 + k] = t_auth[k];
            if (!(flags & MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP)) {
                // 宿主世界向上轴 = 权威 +Y 对应的宿主轴 sign[1] * e_{perm[1]}；骨架局部方向 = R_A^T * up
                st.has_arm_up = true;
                for (int i = 0; i < 3; ++i) st.arm_up_host[i] = c.sign[1] * R[c.perm[1]][i];
            }
        }
        st.has_skel = false;
        st.skel = Skeleton();
        st.ov = Overrides();
        st.invalidate_from_skeleton();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_host_preset(uint32_t id, MiyuraRigHostConvention* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigHostConvention)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    uint32_t sz = out->struct_size;
    MiyuraRigHostConvention c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sz;
    c.unit_scale = 1.0;
    if (id == MIYURA_RIG_HOST_PRESET_BLENDER) {
        // 右手、Z 向上：权威 X = x，Y = z，Z = -y（det = +1）
        const double S[9] = {1, 0, 0, 0, 0, 1, 0, -1, 0};
        std::memcpy(c.axis_map, S, sizeof S);
        c.matrix_order = MIYURA_RIG_MATRIX_COLUMN_MAJOR;
        c.element_type = MIYURA_RIG_ELEMENT_FLOAT32;
        c.quat_order = MIYURA_RIG_QUAT_WXYZ;
        c.bone_axis = MIYURA_RIG_AXIS_PLUS_Y;
        c.output_rotation_ref = MIYURA_RIG_OUTPUT_REL_OWN_REST;
        c.unit_scale = 1.0;
    } else if (id == MIYURA_RIG_HOST_PRESET_UE5) {
        // 左手、Z 向上（X 前、Y 右、Z 上）：权威 X = x，Y = z，Z = y（det = -1）；FMatrix 为行向量约定的行主序
        const double S[9] = {1, 0, 0, 0, 0, 1, 0, 1, 0};
        std::memcpy(c.axis_map, S, sizeof S);
        c.matrix_order = MIYURA_RIG_MATRIX_COLUMN_MAJOR;
        c.element_type = MIYURA_RIG_ELEMENT_FLOAT64;
        c.quat_order = MIYURA_RIG_QUAT_XYZW;
        c.bone_axis = MIYURA_RIG_AXIS_PLUS_X;
        c.output_rotation_ref = MIYURA_RIG_OUTPUT_REL_PARENT_POSE;
        c.unit_scale = 0.01;
    } else {
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    *out = c;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_convert_matrices(const MiyuraRigContext* ctx, const void* hm, uint32_t count, float* out,
                                            MiyuraRigError* err) {
    if (!ctx || (count > 0 && (!hm || !out))) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!ctx->model.has_conv) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        const HostConvention& c = ctx->model.conv;
        const size_t es = c.element_type ? sizeof(double) : sizeof(float);
        std::vector<float> tmp(static_cast<size_t>(count) * 16);
        for (uint32_t i = 0; i < count; ++i) {
            Error e;
            if (!convert_matrix(c, static_cast<const char*>(hm) + static_cast<size_t>(i) * 16 * es, &tmp[static_cast<size_t>(i) * 16], e)) {
                e.bone_index = static_cast<int32_t>(i);
                e.object_index = static_cast<int32_t>(i);
                return fail_err(err, e);
            }
        }
        if (count) std::memcpy(out, tmp.data(), tmp.size() * sizeof(float));
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_convert_points(const MiyuraRigContext* ctx, const void* hp, uint32_t count, float* out,
                                          MiyuraRigError* err) {
    if (!ctx || (count > 0 && (!hp || !out))) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!ctx->model.has_conv) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        const HostConvention& c = ctx->model.conv;
        std::vector<float> tmp(static_cast<size_t>(count) * 3);
        for (uint32_t i = 0; i < count; ++i) {
            double p[3], o[3];
            for (int k = 0; k < 3; ++k) {
                p[k] = read_element(c, hp, static_cast<size_t>(i) * 3 + static_cast<size_t>(k));
                if (!std::isfinite(p[k])) return bad_arg(err, CODE_NON_FINITE_INPUT, OBJ_NONE, static_cast<int32_t>(i));
            }
            convert_point_d(c, p, o);
            for (int k = 0; k < 3; ++k) tmp[static_cast<size_t>(i) * 3 + static_cast<size_t>(k)] = to_f32(o[k]);
        }
        if (count) std::memcpy(out, tmp.data(), tmp.size() * sizeof(float));
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

// ------------------------------------------------------------------ 骨架与候选
MiyuraRigStatus miyura_rig_load_skeleton(MiyuraRigContext* ctx, const MiyuraRigSkeletonDesc* sd, MiyuraRigError* err) {
    if (!ctx || !sd) return MIYURA_RIG_ERR_NULL_POINTER;
    if (sd->struct_size < sizeof(MiyuraRigSkeletonDesc) || !err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_conv) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        Skeleton sk;
        Error e;
        if (!build_skeleton(st.arm_conv(), *sd, sk, e)) return fail_err(err, e);  // 骨架局部：U * s
        st.skel = std::move(sk);
        st.has_skel = true;
        st.ov = Overrides();
        st.invalidate_from_skeleton();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_query_skeleton_diag(const MiyuraRigContext* ctx, MiyuraRigSkeletonDiag* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!ctx->model.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    const Skeleton& s = ctx->model.skel;
    out->bone_count = static_cast<uint32_t>(s.bones.size());
    out->axis_mismatch_count = s.axis_mismatch;
    out->first_axis_mismatch = s.first_axis_mismatch;
    out->head_mismatch_count = s.head_mismatch;
    out->first_head_mismatch = s.first_head_mismatch;
    out->zero_length_count = s.zero_length;
    out->reserved0 = 0;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_bone_name(const MiyuraRigContext* ctx, uint32_t bone, char* buf, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= ctx->model.skel.bones.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() { return write_text(ctx->model.skel.bones[bone].name, buf, cap, needed); });
}

MiyuraRigStatus miyura_rig_suggest_candidates(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    return guarded([&]() {
        ModelState& st = ctx->model;
        const bool classified = ensure_classification(st, ctx->rules);  // [T2] 拓扑模式 + 已交蒙皮时先分类
        suggest_candidates(st.skel, ctx->rules, classified ? &st.bone_class : nullptr, classified ? &st.frame : nullptr, st.sugg);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_suggestion(const MiyuraRigContext* ctx, uint32_t bone, MiyuraRigSuggestion* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.has_skel || st.sugg.size() != st.skel.bones.size()) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= st.sugg.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    out->suggested = st.sugg[bone].suggested;
    out->reason = st.sugg[bone].reason;
    out->pattern = st.sugg[bone].pattern;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_set_candidates(MiyuraRigContext* ctx, const MiyuraRigCandidate* cands, uint32_t count,
                                          MiyuraRigError* err) {
    if (!ctx || (count > 0 && !cands)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_skel) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        const size_t n = st.skel.bones.size();
        CandidateSet cs;
        cs.is.assign(n, 0);
        cs.group.assign(n, MIYURA_RIG_GROUP_UNSPECIFIED);
        cs.mask.assign(n, 0);
        for (uint32_t i = 0; i < count; ++i) {
            const MiyuraRigCandidate& c = cands[i];
            if (c.bone >= n) return bad_arg(err, CODE_BAD_BONE_INDEX, OBJ_BONE, static_cast<int32_t>(c.bone));
            if (cs.is[c.bone]) return bad_arg(err, CODE_DUPLICATE_NAME, OBJ_BONE, static_cast<int32_t>(c.bone));
            if (!(c.group <= 15 || c.group == MIYURA_RIG_GROUP_UNSPECIFIED) || c.ignore_mask > 0xFFFFu || c.reserved0 != 0)
                return bad_arg(err, CODE_BAD_FLAGS, OBJ_BONE, static_cast<int32_t>(c.bone));
            cs.is[c.bone] = 1;
            cs.group[c.bone] = c.group;
            cs.mask[c.bone] = c.group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : c.ignore_mask;
            ++cs.count;
        }
        st.cand = std::move(cs);
        st.has_cand = true;
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

// ------------------------------------------------------------------ 链
MiyuraRigStatus miyura_rig_discover_chains(MiyuraRigContext* ctx, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_skel) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        std::vector<ChainTopo> chains;
        ensure_classification(st, ctx->rules);  // [T2] 链发现前保证分类已算（分组要用体型参数）
        if (st.hostin_phys) phys_discover_chains(st, ctx->rules, chains);  // PMX 模式
        else discover_chains(st.skel, st.cand, st.ov, ctx->rules, chains);
        st.chains = std::move(chains);
        st.chains_valid = true;
        st.grouped = false;
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_group_chains(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    return guarded([&]() {
        group_chains(st.skel, ctx->rules, ctx->presets, st.ov, st.chains, st.bone_class.valid ? &st.frame : nullptr);
        st.grouped = true;
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_chain_info(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigChainInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const ChainTopo& c = st.chains[chain];
    out->bone_count = static_cast<uint32_t>(c.bones.size());
    out->root_bone = static_cast<int32_t>(c.bones.front());
    out->anchor_bone = c.anchor_bone;
    out->parent_chain = c.parent_chain;
    out->parent_node = c.parent_node;
    out->parent_bone = c.parent_bone;
    out->skip_reason = c.skip_reason;
    out->group_source = c.group_source;
    out->rule_index = c.rule_index;
    out->pattern_index = c.pattern_index;
    out->pattern_kind = c.pattern_kind;
    out->preset_index = c.preset_index;
    out->side = c.side;
    out->side_conflict = c.side_conflict;
    out->node_count = c.node_count;
    out->model_chain = st.built_valid && chain < st.built->model_of_src.size() ? st.built->model_of_src[chain] : -1;
    out->flags = c.flags;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_chain_bones(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out, size_t cap,
                                           size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return write_array(st.chains[chain].bones, out, cap, needed);
}

MiyuraRigStatus miyura_rig_set_chain_preset(MiyuraRigContext* ctx, uint32_t chain, int32_t preset) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || preset < -2 || (preset >= 0 && static_cast<size_t>(preset) >= ctx->presets.presets.size()))
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        const uint32_t root = st.chains[chain].bones.front();
        Overrides::Group& g = st.ov.group[root];
        g.preset = preset;
        if (g.preset == -2 && g.rule == -1) st.ov.group.erase(root);
        st.grouped = false;
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_set_chain_group(MiyuraRigContext* ctx, uint32_t chain, int32_t rule) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || rule < -1 || (rule >= 0 && static_cast<size_t>(rule) >= ctx->rules.rules.size()))
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        const uint32_t root = st.chains[chain].bones.front();
        Overrides::Group& g = st.ov.group[root];
        g.rule = rule;
        if (g.preset == -2 && g.rule == -1) st.ov.group.erase(root);
        st.grouped = false;
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_set_chain_filter(MiyuraRigContext* ctx, uint32_t chain, uint32_t group, uint32_t mask) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || !(group <= 15 || group == MIYURA_RIG_GROUP_UNSPECIFIED) || mask > 0xFFFFu)
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        const uint32_t root = st.chains[chain].bones.front();
        st.ov.filter[root] = {group, group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : mask};
        st.chains[chain].filter_group = group;
        st.chains[chain].filter_mask = group == MIYURA_RIG_GROUP_UNSPECIFIED ? 0u : mask;
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_set_chain_collision_enabled(MiyuraRigContext* ctx, uint32_t chain, uint32_t enabled) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.chains_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.chains.size() || enabled > 1u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        const uint32_t root = st.chains[chain].bones.front();
        if (enabled == 0u) {
            st.ov.collision_disabled.insert(root);
            st.chains[chain].collision_enabled = false;
            st.chains[chain].flags |= MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
        } else {
            st.ov.collision_disabled.erase(root);
            st.chains[chain].collision_enabled = true;
            st.chains[chain].flags &= ~MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
        }
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

// ------------------------------------------------------------------ 手动接口
MiyuraRigStatus miyura_rig_manual_add_chain_root(MiyuraRigContext* ctx, uint32_t bone) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= st.skel.bones.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        st.ov.remove_roots.erase(bone);
        st.ov.add_roots.insert(bone);
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_manual_remove_chain_root(MiyuraRigContext* ctx, uint32_t bone) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    if (!st.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= st.skel.bones.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() {
        if (st.ov.add_roots.erase(bone) == 0) st.ov.remove_roots.insert(bone);
        st.chains_valid = st.grouped = false;
        st.chains.clear();
        st.invalidate_from_chains();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_manual_clear(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ModelState& st = ctx->model;
    st.ov.add_roots.clear();
    st.ov.remove_roots.clear();
    st.chains_valid = st.grouped = false;
    st.chains.clear();
    st.invalidate_from_chains();
    return MIYURA_RIG_OK;
}

// ------------------------------------------------------------------ 碰撞体
MiyuraRigStatus miyura_rig_set_collider_prims(MiyuraRigContext* ctx, const MiyuraRigColliderPrim* prims, uint32_t count,
                                              MiyuraRigError* err) {
    if (!ctx || (count > 0 && !prims)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.has_skel) return wrong_state(err);
    return guarded([&]() -> MiyuraRigStatus {
        std::vector<Prim> v;
        Error e;
        if (!convert_colliders(st.arm_conv(), st.skel, prims, count, v, e)) return fail_err(err, e);  // 骨局部：U * s
        st.prims = std::move(v);
        st.meshfit.clear();
        st.has_prims = true;
        st.invalidate_from_chains();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_select_colliders(MiyuraRigContext* ctx, const MiyuraRigSelectOptions* opts, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (opts && opts->struct_size < sizeof(MiyuraRigSelectOptions))) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.chains_valid || !st.has_prims) return wrong_state(err);
    const uint32_t flags = opts ? opts->flags : 0u;
    if (flags & ~15u) return bad_arg(err, CODE_BAD_FLAGS, OBJ_NONE, -1);
    return guarded([&]() -> MiyuraRigStatus {
        select_colliders(st.skel, st.chains, st.prims, flags, ctx->presets, st.sel, st.bone_class.valid ? &st.frame : nullptr);  // 含间隙截断与拟合体收紧
        st.sel_valid = true;
        st.sel_flags = flags;
        st.pre_valid = false;
        st.pre.clear();
        st.built_valid = false;
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_selection_info(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigSelectionInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    if (!st.sel_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.sel.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const ChainSel& s = st.sel[chain];
    out->entry_count = static_cast<uint32_t>(s.entries.size());
    out->kept = s.kept;
    out->dropped_mask = s.dropped[MIYURA_RIG_SEL_DROP_MASK];
    out->dropped_own_bone = s.dropped[MIYURA_RIG_SEL_DROP_OWN_BONE];
    out->dropped_anchor = s.dropped[MIYURA_RIG_SEL_DROP_ANCHOR];
    out->dropped_truncated = s.dropped[MIYURA_RIG_SEL_DROP_TRUNCATED];
    out->dropped_preflight = s.dropped[MIYURA_RIG_SEL_DROP_PREFLIGHT];
    out->empty_after_filter = s.empty_after_filter ? 1u : 0u;
    out->reserved0 = 0;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_selection_entries(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigSelectionEntry* out,
                                                 size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    if (!st.sel_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= st.sel.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const auto& e = st.sel[chain].entries;
    *needed = e.size();
    if (e.empty()) return MIYURA_RIG_OK;
    if (!out || cap < e.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < e.size(); ++i) {
        out[i].collider = e[i].collider;
        out[i].status = e[i].status;
        out[i].distance = e[i].distance;
        out[i].reserved0 = 0;
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_run_preflight(MiyuraRigContext* ctx, uint32_t flags, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.sel_valid || !st.grouped) return wrong_state(err);
    if (flags & ~MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE) return bad_arg(err, CODE_BAD_FLAGS, OBJ_NONE, -1);
    return guarded([&]() -> MiyuraRigStatus {
        const std::vector<std::vector<float>> radii = chain_sample_radii(st.chains, ctx->presets);  // 截断已在选择阶段完成，这里只读
        run_preflight(st.skel, st.chains, st.prims, radii, (flags & MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE) != 0, st.sel, st.pre);
        st.pre_valid = true;
        st.had_pre = true;
        st.last_pre_flags = flags;
        st.built_valid = false;
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_preflight_entries(const MiyuraRigContext* ctx, MiyuraRigPreflightEntry* out, size_t cap,
                                                 size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    const ModelState& st = ctx->model;
    if (!st.pre_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    *needed = st.pre.size();
    if (st.pre.empty()) return MIYURA_RIG_OK;
    if (!out || cap < st.pre.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < st.pre.size(); ++i) {
        out[i].chain = st.pre[i].chain;
        out[i].node = st.pre[i].node;
        out[i].collider = st.pre[i].collider;
        out[i].depth = st.pre[i].depth;
    }
    return MIYURA_RIG_OK;
}

// ------------------------------------------------------------------ 构建与映射表
MiyuraRigStatus miyura_rig_build_model(MiyuraRigContext* ctx, const MiyuraRigBuildOptions* opts, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    // 旧布局（struct_size = 8，无 c3_screen_h）仍接受，按 h_s = 1 处理
    if (!err_size_ok(err) || (opts && opts->struct_size < offsetof(MiyuraRigBuildOptions, c3_screen_h))) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    ModelState& st = ctx->model;
    if (!st.grouped) return wrong_state(err);
    BuildOptions bo;
    bo.flags = opts ? opts->flags : 0u;
    bo.c3_screen_h = c3_sanitize_h(opts && opts->struct_size >= offsetof(MiyuraRigBuildOptions, c3_screen_h) + sizeof(float)
                                       ? opts->c3_screen_h : 0.0f);
    // 档案（旧布局 / 0 = 档案 1）
    bo.profile_version = (opts && opts->struct_size >= sizeof(MiyuraRigBuildOptions) && opts->profile_version != 0u)
                             ? opts->profile_version : MIYURA_PROFILE_VERSION_1;
    if (bo.profile_version != MIYURA_PROFILE_VERSION_1 && bo.profile_version != MIYURA_PROFILE_VERSION_2)
        return bad_arg(err, CODE_BAD_ENUM, OBJ_NONE, -1);
    if (bo.flags & ~(255u | MIYURA_RIG_BUILD_C3_REPORT_ONLY | MIYURA_RIG_BUILD_HINGE_YIELD | MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS |
                    MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT | MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP |
                    MIYURA_RIG_BUILD_AUTO_X4_SECTION))
        return bad_arg(err, CODE_BAD_FLAGS, OBJ_NONE, -1);  // 512u 仍为预留
    return guarded([&]() -> MiyuraRigStatus {
        std::unique_ptr<BuiltModel> m(new BuiltModel());
        Error e;
        st.built_valid = false;
        if (!build_model(st, ctx->presets, bo, *m, e)) {
            st.built.reset();
            return fail_err(err, e);
        }
        if (!validate_with_core(st, *m, e, nullptr, &ctx->presets)) {
            st.built.reset();
            return fail_err(err, e);
        }
        st.built = std::move(m);
        st.built_valid = true;
        st.had_built = true;
        st.last_build_flags = bo.flags;
        st.last_c3_screen_h = bo.c3_screen_h;
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_query_model_counts(const MiyuraRigContext* ctx, MiyuraRigModelCounts* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    // 旧布局（struct_size = 64）只回填前 64 字节；新增的 C3 计数在其后
    if (out->struct_size < offsetof(MiyuraRigModelCounts, c3_clamped_node_count)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ModelState& st = ctx->model;
    MiyuraRigModelCounts full;
    std::memset(&full, 0, sizeof full);
    MiyuraRigModelCounts* const dst = out;
    out = &full;
    out->struct_size = dst->struct_size;
    out->bone_count = static_cast<uint32_t>(st.skel.bones.size());
    out->candidate_count = st.cand.count;
    out->collider_count = static_cast<uint32_t>(st.prims.size());
    out->chain_count = static_cast<uint32_t>(st.chains.size());
    for (const ChainTopo& c : st.chains)
        if (c.skip_reason != 0) ++out->skipped_chain_count;
    out->preflight_overlap_count = static_cast<uint32_t>(st.pre.size());
    if (st.built_valid) {
        const BuiltModel& b = *st.built;
        out->built_chain_count = static_cast<uint32_t>(b.chains.size());
        out->total_nodes = b.total_nodes;
        out->total_terminals = b.total_terminals;
        out->external_parent_count = static_cast<uint32_t>(b.external_parent.size());
        out->collision_bone_count = static_cast<uint32_t>(b.collision_bones.size());
        out->output_bone_count = static_cast<uint32_t>(b.slots.size());
        out->hinge_violation_count = static_cast<uint32_t>(b.hinge.size());
        out->x9_skipped_pair_limit = b.x9_skipped_pair_limit ? 1u : 0u;
        out->c3_clamped_node_count = b.c3_clamped;
        out->c3_near_neutral_count = b.c3_near_neutral;
        out->c3_screened_node_count = b.c3_screened;
        out->c3_skipped_node_count = b.c3_skipped;
    }
    out->stage_flags = (st.has_conv ? 1u : 0u) | (st.has_skel ? 2u : 0u) | (st.has_cand ? 4u : 0u) |
                       (st.chains_valid ? 8u : 0u) | (st.grouped ? 16u : 0u) | (st.has_prims ? 32u : 0u) |
                       (st.sel_valid ? 64u : 0u) | (st.pre_valid ? 128u : 0u) | (st.built_valid ? 256u : 0u);
    const uint32_t copy = dst->struct_size < sizeof full ? dst->struct_size : static_cast<uint32_t>(sizeof full);
    std::memcpy(dst, &full, copy);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_model(const MiyuraRigContext* ctx, const struct MiyuraModelDesc** out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    *out = nullptr;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    *out = &ctx->model.built->desc;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_model_ex(const MiyuraRigContext* ctx, const struct MiyuraChainDescEx** out_chains,
                                        uint32_t* out_chain_count) {
    if (!ctx || !out_chains) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_chains = nullptr;
    if (out_chain_count) *out_chain_count = 0;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const BuiltModel& b = *ctx->model.built;
    *out_chains = b.chains_ex.empty() ? nullptr : b.chains_ex.data();
    if (out_chain_count) *out_chain_count = static_cast<uint32_t>(b.chains_ex.size());
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_model_chain_map(const MiyuraRigContext* ctx, int32_t* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    return write_array(ctx->model.built->model_of_src, out, cap, needed);
}

MiyuraRigStatus miyura_rig_get_chain_layout(const MiyuraRigContext* ctx, MiyuraRigChainLayout* out, size_t cap,
                                            size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const auto& v = ctx->model.built->layout;
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) {
        out[i].src_chain = v[i].src_chain;
        out[i].node_count = v[i].node_count;
        out[i].first_flat_node = v[i].first_flat_node;
        out[i].first_rest_pose = v[i].first_rest_pose;
        out[i].external_index = v[i].external_index;
        out[i].terminal_index = v[i].terminal_index;
        out[i].first_out_slot = v[i].first_out_slot;
        out[i].out_slot_count = v[i].out_slot_count;
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_external_parents(const MiyuraRigContext* ctx, int32_t* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    return write_array(ctx->model.built->external_parent, out, cap, needed);
}

MiyuraRigStatus miyura_rig_get_collision_bones(const MiyuraRigContext* ctx, uint32_t* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    return write_array(ctx->model.built->collision_bones, out, cap, needed);
}

MiyuraRigStatus miyura_rig_get_output_slots(const MiyuraRigContext* ctx, MiyuraRigOutputSlot* out, size_t cap,
                                            size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const auto& v = ctx->model.built->slots;
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) {
        out[i].bone = v[i].bone;
        out[i].model_chain = v[i].model_chain;
        out[i].node = v[i].node;
        out[i].flat_node = v[i].flat_node;
        std::memcpy(out[i].node_to_bone, v[i].node_to_bone, sizeof out[i].node_to_bone);
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_rest_poses(const MiyuraRigContext* ctx, float* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    return write_array(ctx->model.built->rest_poses, out, cap, needed);
}

MiyuraRigStatus miyura_rig_get_hinge_violations(const MiyuraRigContext* ctx, MiyuraRigHingeViolation* out, size_t cap,
                                                size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const auto& v = ctx->model.built->hinge;
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) {
        out[i].chain = v[i].chain;
        out[i].node = v[i].node;
        out[i].axis = v[i].axis;
        out[i].reserved0 = 0;
        out[i].rest_angle = v[i].rest_angle;
        out[i].limit_min = v[i].limit_min;
        out[i].limit_max = v[i].limit_max;
        out[i].widened = v[i].widened;
    }
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_c3_screen(const MiyuraRigContext* ctx, MiyuraRigC3ScreenEntry* out, size_t cap,
                                         size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const auto& v = ctx->model.built->c3;
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) {
        const C3Entry& e = v[i];
        MiyuraRigC3ScreenEntry o;
        std::memset(&o, 0, sizeof o);
        o.chain = e.chain;
        o.node = e.node;
        o.flags = e.flags;
        o.flags_h2 = e.flags_h2;
        o.D = e.D;
        o.h_screen = e.h_screen;
        o.k = e.k;
        o.d = e.d;
        o.B = e.B;
        o.margin_b = e.margin_b;
        o.margin_hk = e.margin_hk;
        o.margin_hk_h2 = e.margin_hk_h2;
        o.k_after = e.k_after;
        o.d_after = e.d_after;
        o.B_after = e.B_after;
        o.margin_b_after = e.margin_b_after;
        o.margin_hk_after = e.margin_hk_after;
        o.scale_k = e.scale_k;
        o.scale_d = e.scale_d;
        out[i] = o;
    }
    return MIYURA_RIG_OK;
}

}  // extern "C"
