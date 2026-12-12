// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展参数测试共用：合成场景（裙摆 4 链 + 马尾 1 链，含球 / 胶囊碰撞体）、带 extensions 的预设生成、
// 直接驱动核心实例的小工具（绕过会话，用于“与手工组装参数块的核心实例逐位一致”的对照）。
#pragma once
#include <cmath>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "rigext.h"
#include "session.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

namespace rx {

constexpr double kPi = 3.14159265358979323846;

// 预设库 JSON：七个标准预设名；ext_for(name) 返回要附加的 "extensions" 对象体（不含外层键，如 {"x1":{...}}），空串 = 不附加。
// gravity 参数可按预设名调整，便于测试“核心链参数 + X1”同时热更新。
inline std::string presets_with_ext(const std::function<std::string(const std::string&)>& ext_for, double skirt_gravity = 0.004,
                                    double stiffness_bump = 0.0) {
    (void)stiffness_bump;
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        std::string o = rs::preset_obj(names[i], i == 0 ? 1 : 0, i == 0 ? skirt_gravity : 0.004, 1.2);
        std::string ext = ext_for(names[i]);
        if (!ext.empty()) {
            o.pop_back();
            o += ",\"extensions\":" + ext + "}";
        }
        s += o;
    }
    return s + "]}";
}

inline std::string x1_obj(const std::string& stiff, const std::string& damp, const std::string& grav) {
    std::string b = "{";
    bool first = true;
    auto add = [&](const char* k, const std::string& v) {
        if (v.empty()) return;
        if (!first) b += ",";
        first = false;
        b += std::string("\"") + k + "\":" + v;
    };
    add("stiffness_scale", stiff);
    add("damping_scale", damp);
    add("gravity_scale", grav);
    return b + "}";
}

struct Scene {
    rs::Ctx ctx;
    rs::Synth syn;
    int ref = 0, hips = 0, spine = 0, head = 0;
    bool with_colliders = true;
    uint32_t extra_flags = 0;  // 附加构建标志（例如 C3_REPORT_ONLY：这些测试检验扩展参数块的原值，不应被 C3 稳定域钳位改写）

    explicit Scene(const std::string& presets_json, bool colliders = true, uint32_t extra_build_flags = 0)
        : with_colliders(colliders), extra_flags(extra_build_flags) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(presets_json);
        ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 4; ++i) {
            double a = 2.0 * kPi * i / 4.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        {
            double dn[3] = {0, -1, 0};
            double h[3] = {0.15, 1.55, 0};
            int p = head;
            for (int k = 0; k < 4; ++k) {
                std::string nm = "ponytail_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        ctx.skeleton(syn);
        // [T6] 构建期会自动启用 X9（头发 / 飘带与裙互撞）。这里的测试检验的是别的扩展与精确的块内容，所以预设没有显式配置 x9 时
        // 把 X9 刚度显式设为 +0 关闭（用户设置优先于自动值）；要测 X9 的用例自己设置或在预设里显式配置。
        if (presets_json.find("\"x9\"") == std::string::npos) {
            MiyuraRigError xe = rs::new_err();
            const float zero = 0.0f;
            CHECK(miyura_rig_set_extension_param(ctx.c, 9, "repulsion_stiffness", 19, &zero, 1, &xe) == MIYURA_RIG_OK);
        }
        ctx.accept_suggestions();
        ctx.discover_group();
        if (with_colliders) set_colliders();
        build();
    }

    void set_colliders() {
        MiyuraRigColliderPrim col[2]{};
        col[0].shape = MIYURA_RIG_SHAPE_SPHERE;
        col[0].bone_a = static_cast<uint32_t>(head);
        col[0].bone_b = MIYURA_RIG_BONE_NONE;
        col[0].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        col[0].radius = 0.1;
        col[0].point_a[0] = 0.1;
        col[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
        col[1].bone_a = static_cast<uint32_t>(hips);
        col[1].bone_b = static_cast<uint32_t>(spine);
        col[1].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        col[1].radius = 0.1;
        col[1].point_b[0] = 0.3;
        MiyuraRigError e = rs::new_err();
        CHECK(miyura_rig_set_collider_prims(ctx.c, col, 2, &e) == MIYURA_RIG_OK);
        select();
    }
    void select() {
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        MiyuraRigError e = rs::new_err();
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    }
    MiyuraRigStatus build(uint32_t flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, MiyuraRigError* err = nullptr) {
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = flags | extra_flags;
        MiyuraRigError e = rs::new_err();
        MiyuraRigStatus st = miyura_rig_build_model(ctx.c, &bo, err ? err : &e);
        return st;
    }
    // 载入新预设库后重新分组、选择碰撞体并构建（载入预设会使分组 / 选择 / 构建作废）。返回构建状态。
    MiyuraRigStatus reload_presets(const std::string& json, MiyuraRigError* err = nullptr) {
        ctx.load_presets(json);
        ctx.discover_group();
        if (with_colliders) select();
        return build(MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST, err);
    }
    const miyura_rig::BuiltModel& model() const { return *ctx.c->model.built; }
    const miyura_rig::Skeleton& skel() const { return ctx.c->model.skel; }
};

inline MiyuraRigSessionConfig make_cfg(uint32_t policy = MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP) {
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    cfg.time_policy = policy;
    if (policy == MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT) {
        cfg.fixed_step_ref_frames = 0.0f;
        cfg.max_substeps = 1u;
        cfg.max_variable_step_ref_frames = 4.0f;
    }
    return cfg;
}

inline MiyuraRigFrameInfo make_finfo(int64_t f, float dt = 1.0f / 60.0f) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.frame_index = f;
    fi.dt_seconds = dt;
    fi.time_scale = 1.0f;
    fi.global_wind[0] = 0.2f;
    fi.global_wind[2] = -0.1f;
    fi.blend_weight = 1.0f;
    return fi;
}

inline void anim_matrices(const rs::Synth& syn, int64_t frame, std::vector<double>& out) {
    out = syn.mats;
    double tx = 0.05 * std::sin(0.2 * static_cast<double>(frame));
    double tz = 0.03 * std::cos(0.15 * static_cast<double>(frame));
    for (size_t b = 0; b < syn.bones.size(); ++b) {
        out[b * 16 + 3] += tx;
        out[b * 16 + 11] += tz;
    }
}

// 直接驱动核心实例：按模型的外部父骨 / 碰撞骨表，用骨骼静止矩阵加一个随帧变化的平移；首帧按静止姿态表重置。
struct CoreDriver {
    // 构造时复制所需的模型数据（之后重新构建模型不会使本对象悬空）；骨架只引用（上下文里的骨架不变）
    std::vector<int32_t> ext_bones;
    std::vector<uint32_t> coll_bones;
    std::vector<miyura_rig::Layout> layout;
    const miyura_rig::Skeleton& sk;
    uint32_t chains = 0, ext_n = 0, coll_n = 0, nodes = 0, terms = 0;
    std::vector<MiyuraChainFrameControl> ctl;
    std::vector<MiyuraMat4x4> ext;
    std::vector<MiyuraBoneTransform> cb;
    std::vector<MiyuraResetPose> rest;
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, tu, ts;
    uint64_t steps = 0;

    CoreDriver(MiyuraInstance* inst, const miyura_rig::BuiltModel& bm, const miyura_rig::Skeleton& s)
        : ext_bones(bm.external_parent), coll_bones(bm.collision_bones), layout(bm.layout), sk(s) {
        MiyuraInstanceLayout il{};
        il.struct_size = sizeof il;
        CHECK(miyura_query_instance_layout(inst, &il) == MIYURA_OK);
        chains = il.chain_count;
        ext_n = il.external_parent_count;
        coll_n = il.collision_bone_count;
        nodes = il.total_node_count;
        terms = il.total_terminal_count;
        ctl.resize(chains);
        ext.resize(ext_n);
        cb.resize(coll_n);
        pos.resize(nodes);
        mu.resize(nodes);
        ms.resize(nodes);
        tu.resize(terms ? terms : 1);
        ts.resize(terms ? terms : 1);
        rest.resize(bm.rest_poses.size() / 3);
        for (size_t i = 0; i < rest.size(); ++i) {
            rest[i].local_position = {bm.rest_poses[3 * i], bm.rest_poses[3 * i + 1], bm.rest_poses[3 * i + 2]};
            rest[i].local_velocity = {0, 0, 0};
        }
        for (uint32_t c = 0; c < chains; ++c) {
            std::memset(&ctl[c], 0, sizeof(MiyuraChainFrameControl));
            ctl[c].struct_size = sizeof(MiyuraChainFrameControl);
            ctl[c].scale = {1, 1, 1};
            ctl[c].ground_rect = {0, 0, 0, 0, -1e6f, -1e6f};
        }
    }

    static void place(const float rest_m[16], double tx, double tz, MiyuraMat4x4& out) {
        std::memcpy(out.m, rest_m, 64);
        out.m[3] = static_cast<float>(static_cast<double>(rest_m[3]) + tx);
        out.m[11] = static_cast<float>(static_cast<double>(rest_m[11]) + tz);
    }

    MiyuraStatus step(MiyuraInstance* inst) {
        const double tx = 0.06 * std::sin(0.31 * static_cast<double>(steps));
        const double tz = 0.04 * std::cos(0.23 * static_cast<double>(steps));
        for (uint32_t k = 0; k < ext_n; ++k) {
            const int32_t b = ext_bones[k];
            static const float ident[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
            place(b >= 0 ? sk.bones[static_cast<size_t>(b)].rest : ident, tx, tz, ext[k]);
        }
        for (uint32_t j = 0; j < coll_n; ++j) {
            cb[j].bone_id = j;
            place(sk.bones[coll_bones[j]].rest, tx, tz, cb[j].transform);
        }
        for (uint32_t c = 0; c < chains; ++c) {
            if (steps == 0) {
                ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                ctl[c].reset_pose_count = layout[c].node_count - 1;
                ctl[c].reset_poses = &rest[layout[c].first_rest_pose];
            } else {
                ctl[c].reset_mode = 0;
                ctl[c].reset_pose_count = 0;
                ctl[c].reset_poses = nullptr;
            }
        }
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = steps + 1;
        in.dt = 1.0f / 60.0f;
        in.role_wind = {0.2f, 0.0f, -0.1f};
        in.external_parent_count = ext_n;
        in.chain_count = chains;
        in.collision_bone_count = coll_n;
        in.external_parent_transforms = ext_n ? ext.data() : nullptr;
        in.chains = ctl.data();
        in.collision_bones = coll_n ? cb.data() : nullptr;
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = nodes;
        out.terminal_capacity = terms;
        out.node_positions = pos.data();
        out.node_matrices_unscaled = mu.data();
        out.node_matrices_scaled = ms.data();
        out.terminal_matrices_unscaled = terms ? tu.data() : nullptr;
        out.terminal_matrices_scaled = terms ? ts.data() : nullptr;
        MiyuraStatus st = miyura_step(inst, &in, &out);
        if (st == MIYURA_OK) ++steps;
        return st;
    }
};

inline std::vector<uint8_t> save_state(const MiyuraInstance* inst) {
    uint32_t n = 0;
    CHECK(miyura_query_state_size(inst, &n) == MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK(miyura_save_state(inst, b.data(), n) == MIYURA_OK);
    return b;
}

}  // namespace rx
