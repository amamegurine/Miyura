// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 模型构建：合成骨架（裙摆环形 8 链、双马尾长链带分叉、拓扑兜底链、碰撞体）构建出的模型能被核心创建并步进；
// 静止姿态下零 dt 步进的输出与骨架静止头位置一致；字段取值、映射表、铰链静止角报告、选项、失败定位。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <set>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "miyura/miyura.h"

using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

// 静止姿态零 dt 步进的容差（米）：节点位置要经 float 父矩阵变换（每个坐标 3 次乘加）并受静止几何重建的 float 舍入影响，
// 每次舍入的误差不超过 ulp(2 m)/2 = 1.2e-7 m（场景坐标 <= 2 m）；按约 10 次舍入累积取 2e-6 m。实测最大偏差 < 1e-7 m。
constexpr float kRestTol = 2e-6f;

struct Scene {
    rs::Ctx x;
    rs::Synth s;
    int ref = 0, root = 0, hips = 0, spine = 0, head = 0;
    std::vector<int> skirt_roots;
    int tl_first = 0, tl_branch = 0, tr_first = 0, ahoge = 0;

    explicit Scene(double hinge = 1.2, bool with_colliders = true) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::test_presets_json(hinge));
        ref = s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        root = s.add("root", ref, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = s.add("hips", root, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        spine = s.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = s.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        // 裙摆：8 条链，每条 3 骨，沿外倾向下的直线
        for (int i = 0; i < 8; ++i) {
            double a = 2.0 * kPi * i / 8.0;
            double d[3] = {0.3 * std::cos(a), -1.0, 0.3 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, d, 0.1);
                if (k == 0) skirt_roots.push_back(p);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        // 双马尾左：6 骨长链，在第 3 骨分出一条 2 骨的分支
        {
            double dn[3] = {0, -1, 0};
            double h[3] = {0.2, 1.55, 0};
            int p = head;
            int l3 = -1;
            for (int k = 0; k < 6; ++k) {
                std::string nm = "twintail_L_" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, dn, 0.1);
                if (k == 0) tl_first = p;
                if (k == 2) l3 = p;
                h[1] -= 0.1;
            }
            double hb[3] = {0.2, 1.25, 0}, db[3] = {0.5, -1, 0};
            int b1 = s.add_dir("twintail_L_b1", l3, hb, db, 0.08);
            tl_branch = b1;
            double hb2[3] = {0.2 + 0.5 / std::sqrt(1.25) * 0.08, 1.25 - 1.0 / std::sqrt(1.25) * 0.08, 0};
            s.add_dir("twintail_L_b2", b1, hb2, db, 0.08);
        }
        // 双马尾右：6 骨直链
        {
            double dn[3] = {0, -1, 0};
            double h[3] = {-0.2, 1.55, 0};
            int p = head;
            for (int k = 0; k < 6; ++k) {
                std::string nm = "twintail_R_" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, dn, 0.1);
                if (k == 0) tr_first = p;
                h[1] -= 0.1;
            }
        }
        // 名字不命中任何规则、挂在头上的末端子树：按拓扑兜底
        {
            double up[3] = {0, 1, 0};
            double h[3] = {0, 1.65, 0};
            int p = head;
            for (int k = 0; k < 2; ++k) {
                std::string nm = "Bone.00" + std::to_string(k + 1);
                p = s.add_dir(nm.c_str(), p, h, up, 0.1);
                if (k == 0) ahoge = p;
                h[1] += 0.1;
            }
        }
        x.skeleton(s);
        x.accept_suggestions();
        x.discover_group();
        if (with_colliders) set_colliders();
    }

    void set_colliders() {
        std::vector<MiyuraRigColliderPrim> v(5);
        std::memset(v.data(), 0, v.size() * sizeof v[0]);
        for (auto& p : v) {
            p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
            p.bone_b = MIYURA_RIG_BONE_NONE;
        }
        // 头上的球（头骨局部 x 沿骨向上：世界 = (lz, lx, ly) + 头位置）
        v[0].shape = MIYURA_RIG_SHAPE_SPHERE;
        v[0].bone_a = static_cast<uint32_t>(head);
        v[0].radius = 0.1;
        v[0].point_a[0] = 0.12;
        // 躯干胶囊：髋 -> 脊柱
        v[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
        v[1].bone_a = static_cast<uint32_t>(hips);
        v[1].bone_b = static_cast<uint32_t>(spine);
        v[1].radius = 0.1;
        v[1].point_b[0] = 0.3;
        // 地面平面：ref 骨局部坐标 = 世界坐标
        v[2].shape = MIYURA_RIG_SHAPE_PLANE;
        v[2].bone_a = static_cast<uint32_t>(ref);
        v[2].point_b[1] = 1.0;
        // 脊柱上的盒
        v[3].shape = MIYURA_RIG_SHAPE_BOX;
        v[3].bone_a = static_cast<uint32_t>(spine);
        v[3].point_a[0] = 0.05;
        v[3].point_a[1] = -0.1;
        v[3].point_a[2] = -0.1;
        v[3].point_b[0] = 0.25;
        v[3].point_b[1] = 0.1;
        v[3].point_b[2] = 0.1;
        // 头上的椭球
        v[4].shape = MIYURA_RIG_SHAPE_ELLIPSOID;
        v[4].bone_a = static_cast<uint32_t>(head);
        v[4].bone_b = static_cast<uint32_t>(head);
        v[4].radius = 0.06;
        v[4].point_a[0] = 0.05;
        v[4].point_b[0] = 0.2;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_collider_prims(x.c, v.data(), 5, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions o{};
        o.struct_size = sizeof o;
        CHECK(miyura_rig_select_colliders(x.c, &o, &e) == MIYURA_RIG_OK);
    }

    bool build(uint32_t flags = 0, MiyuraRigError* err = nullptr) {
        MiyuraRigBuildOptions o{};
        o.struct_size = sizeof o;
        o.flags = flags;
        MiyuraRigError local = new_err();
        return miyura_rig_build_model(x.c, &o, err ? err : &local) == MIYURA_RIG_OK;
    }
};

template <class T, class Fn>
std::vector<T> fetch(Fn fn, MiyuraRigContext* c) {
    size_t n = 0;
    fn(c, nullptr, 0, &n);
    std::vector<T> v(n);
    if (n) CHECK(fn(c, v.data(), n, &n) == MIYURA_RIG_OK);
    return v;
}

std::vector<MiyuraRigChainLayout> layouts(MiyuraRigContext* c) { return fetch<MiyuraRigChainLayout>(miyura_rig_get_chain_layout, c); }
std::vector<MiyuraRigOutputSlot> slots(MiyuraRigContext* c) { return fetch<MiyuraRigOutputSlot>(miyura_rig_get_output_slots, c); }
std::vector<int32_t> ext_parents(MiyuraRigContext* c) { return fetch<int32_t>(miyura_rig_get_external_parents, c); }
std::vector<uint32_t> coll_bones(MiyuraRigContext* c) { return fetch<uint32_t>(miyura_rig_get_collision_bones, c); }
std::vector<float> rest_poses(MiyuraRigContext* c) { return fetch<float>(miyura_rig_get_rest_poses, c); }
std::vector<int32_t> chain_map(MiyuraRigContext* c) { return fetch<int32_t>(miyura_rig_get_model_chain_map, c); }

MiyuraRigModelCounts counts(MiyuraRigContext* c) {
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(c, &mc) == MIYURA_RIG_OK);
    return mc;
}

const MiyuraModelDesc* model_of(MiyuraRigContext* c) {
    const MiyuraModelDesc* m = nullptr;
    CHECK(miyura_rig_get_model(c, &m) == MIYURA_RIG_OK && m);
    return m;
}

// 会话层将要做的事的最小版本：用映射表组装核心输入，创建实例，先做一次零 dt 静止姿态步进，再按需步进
struct Runner {
    MiyuraRigContext* ctx;
    rs::Synth& syn;
    std::vector<float> mats;  // 骨架静止矩阵（权威空间 float 行主序）
    std::vector<MiyuraRigChainLayout> lay;
    std::vector<int32_t> ext;
    std::vector<uint32_t> cb;
    std::vector<float> rest;
    MiyuraInstance* inst = nullptr;
    const MiyuraModelDesc* model = nullptr;
    uint32_t total_nodes = 0, total_terms = 0;
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, tu, ts;

    Runner(MiyuraRigContext* c, rs::Synth& s) : ctx(c), syn(s) {
        syn.build();
        mats.resize(syn.bones.size() * 16);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_convert_matrices(ctx, syn.mats.data(), static_cast<uint32_t>(syn.bones.size()), mats.data(), &e) ==
              MIYURA_RIG_OK);
        lay = layouts(ctx);
        ext = ext_parents(ctx);
        cb = coll_bones(ctx);
        rest = rest_poses(ctx);
        model = model_of(ctx);
        MiyuraInstanceConfig cfg{};
        cfg.struct_size = sizeof cfg;
        cfg.profile_version = MIYURA_PROFILE_VERSION_1;
        cfg.model = model;
        cfg.time_adapter.struct_size = sizeof(MiyuraTimeAdapterConfig);
        cfg.time_adapter.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
        CHECK(miyura_create(&cfg, &inst) == MIYURA_OK);
        MiyuraInstanceLayout il{};
        il.struct_size = sizeof il;
        CHECK(miyura_query_instance_layout(inst, &il) == MIYURA_OK);
        total_nodes = il.total_node_count;
        total_terms = il.total_terminal_count;
        CHECK(il.chain_count == lay.size() && il.external_parent_count == ext.size() && il.collision_bone_count == cb.size());
        pos.resize(total_nodes);
        mu.resize(total_nodes);
        ms.resize(total_nodes);
        tu.resize(total_terms ? total_terms : 1);
        ts.resize(total_terms ? total_terms : 1);
    }
    ~Runner() { miyura_destroy(inst); }

    MiyuraStatus step(uint64_t frame, float dt, bool reset_rest) {
        std::vector<MiyuraMat4x4> parents(ext.size());
        for (size_t k = 0; k < ext.size(); ++k) {
            if (ext[k] < 0) {
                std::memset(&parents[k], 0, sizeof parents[k]);
                parents[k].m[0] = parents[k].m[5] = parents[k].m[10] = parents[k].m[15] = 1.0f;
            } else {
                std::memcpy(parents[k].m, &mats[static_cast<size_t>(ext[k]) * 16], sizeof parents[k].m);
            }
        }
        std::vector<MiyuraBoneTransform> bones(cb.size());
        for (size_t j = 0; j < cb.size(); ++j) {
            bones[j].bone_id = static_cast<uint32_t>(j);
            std::memcpy(bones[j].transform.m, &mats[static_cast<size_t>(cb[j]) * 16], sizeof bones[j].transform.m);
        }
        std::vector<MiyuraChainFrameControl> ctl(lay.size());
        std::vector<MiyuraResetPose> poses;
        for (size_t c = 0; c < lay.size(); ++c) {
            MiyuraChainFrameControl& k = ctl[c];
            std::memset(&k, 0, sizeof k);
            k.struct_size = sizeof k;
            k.scale = {1, 1, 1};
            k.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -100.0f, -100.0f};
        }
        // 重置姿态数组要在 ctl 取指针前放好
        std::vector<std::vector<MiyuraResetPose>> per(lay.size());
        if (reset_rest)
            for (size_t c = 0; c < lay.size(); ++c) {
                for (uint32_t i = 0; i + 1 < lay[c].node_count; ++i) {
                    const float* q = &rest[(static_cast<size_t>(lay[c].first_rest_pose) + i) * 3];
                    MiyuraResetPose rp{};
                    rp.local_position = {q[0], q[1], q[2]};
                    per[c].push_back(rp);
                }
                ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                ctl[c].reset_pose_count = static_cast<uint32_t>(per[c].size());
                ctl[c].reset_poses = per[c].data();
            }
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = frame;
        in.dt = dt;
        in.external_parent_count = static_cast<uint32_t>(parents.size());
        in.chain_count = static_cast<uint32_t>(ctl.size());
        in.collision_bone_count = static_cast<uint32_t>(bones.size());
        in.external_parent_transforms = parents.data();
        in.chains = ctl.data();
        in.collision_bones = bones.empty() ? nullptr : bones.data();
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = total_nodes;
        out.terminal_capacity = total_terms;
        out.node_positions = pos.data();
        out.node_matrices_unscaled = mu.data();
        out.node_matrices_scaled = ms.data();
        out.terminal_matrices_unscaled = total_terms ? tu.data() : nullptr;
        out.terminal_matrices_scaled = total_terms ? ts.data() : nullptr;
        return miyura_step(inst, &in, &out);
    }

    // 期望的节点世界位置：节点 k（k < 骨数）= 第 k 骨的头；多出的尾端节点 = 末骨的尾
    float max_rest_error(const std::vector<uint32_t>* only_chains = nullptr) {
        float worst = 0.0f;
        for (const auto& L : lay) {
            if (only_chains && std::find(only_chains->begin(), only_chains->end(), L.src_chain) == only_chains->end()) continue;
            std::vector<uint32_t> bones;
            size_t n = 0;
            miyura_rig_get_chain_bones(ctx, L.src_chain, nullptr, 0, &n);
            bones.resize(n);
            miyura_rig_get_chain_bones(ctx, L.src_chain, bones.data(), n, &n);
            for (uint32_t k = 0; k < L.node_count; ++k) {
                double want[3];
                if (k < bones.size())
                    for (int c = 0; c < 3; ++c) want[c] = syn.bones[bones[k]].head[c];
                else
                    for (int c = 0; c < 3; ++c) want[c] = syn.bones[bones.back()].tail[c];
                const MiyuraVec3& p = pos[L.first_flat_node + k];
                float d = std::max({std::fabs(p.x - static_cast<float>(want[0])), std::fabs(p.y - static_cast<float>(want[1])),
                                    std::fabs(p.z - static_cast<float>(want[2]))});
                worst = std::max(worst, d);
            }
        }
        return worst;
    }

    // 骨骼世界姿态 = 节点矩阵 * node_to_bone，应还原静止骨骼矩阵
    float max_bone_error() {
        float worst = 0.0f;
        for (const auto& sl : slots(ctx)) {
            const float* A = mu[sl.flat_node].m;
            const float* B = sl.node_to_bone;
            for (int r = 0; r < 3; ++r)
                for (int c = 0; c < 4; ++c) {
                    float v = ((A[4 * r] * B[c]) + (A[4 * r + 1] * B[4 + c])) + (A[4 * r + 2] * B[8 + c]);
                    if (c == 3) v += A[4 * r + 3];
                    worst = std::max(worst, std::fabs(v - mats[sl.bone * 16 + 4 * r + c]));
                }
        }
        return worst;
    }
};

}  // namespace

TEST(synthetic_scene_builds_and_core_accepts_it) {
    Scene sc;
    CHECK(sc.build());
    MiyuraRigModelCounts mc = counts(sc.x.c);
    // 12 条链：裙摆 8 + 左马尾主干 + 左马尾分支 + 右马尾 + 拓扑兜底 1
    CHECK(mc.chain_count == 12 && mc.built_chain_count == 12 && mc.skipped_chain_count == 0);
    // 节点：裙摆 8 x (3 + 尾端) + 左主干 7 + 分支 3 + 右 7 + 兜底 3 = 52；全部外部父链 11（分支挂在上游节点上）
    CHECK(mc.total_nodes == 52 && mc.total_terminals == 0 && mc.external_parent_count == 11);
    CHECK(mc.output_bone_count == 8 * 3 + 6 + 2 + 6 + 2);
    CHECK(mc.collision_bone_count == 4);  // head、hips、spine、ref
    CHECK(mc.stage_flags == (1 | 2 | 4 | 8 | 16 | 32 | 64 | 256));
    CHECK(mc.hinge_violation_count == 0);
    const MiyuraModelDesc* m = model_of(sc.x.c);
    CHECK(m->struct_size == sizeof(MiyuraModelDesc) && m->chain_count == 12);

    // 链序：按根骨下标升序做先序遍历（上游在前）：裙摆 8、左主干、左分支、右主干、兜底
    auto cmap = chain_map(sc.x.c);
    CHECK(cmap.size() == 12);
    for (size_t i = 0; i < cmap.size(); ++i) CHECK(cmap[i] == static_cast<int32_t>(i));
    const MiyuraChainDescEx* ex_chains = nullptr;
    uint32_t ex_count = 0;
    CHECK(miyura_rig_get_model_ex(sc.x.c, &ex_chains, &ex_count) == MIYURA_RIG_OK && ex_chains && ex_count == 12);
    for (uint32_t c = 0; c < 12; ++c) {
        const MiyuraChainDesc& cd = m->chains[c];
        CHECK(cd.struct_size == sizeof(MiyuraChainDesc) && cd.compute_mode == MIYURA_COMPUTE_MODE_AUTO && cd.first_pass_priority == 1);
        const uint32_t base_flags = MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF;
        // 裙摆 0..7 围成闭合环置 X9_SHELL_OUTWARD（裙链不置 POST_P3_STATIC 避免腿部顶回发束）；
        // 链 9（马尾分支）与链 11（锚点 <= 0.78H 且长 0.20 m 归入飘带）均参与 X9 置 POST_P3_STATIC；
        // 链 8/10（左右马尾主干）静止下端紧贴裙腰由门禁清对裙目标位
        const uint32_t want_flags = c < 8u ? (base_flags | MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD)
                                  : ((c == 9u || c == 11u) ? (base_flags | MIYURA_CHAIN_FLAG_POST_P3_STATIC) : base_flags);
        CHECK(ex_chains[c].base.struct_size == sizeof(MiyuraChainDescEx) &&
              ex_chains[c].flags == want_flags &&
              ex_chains[c].base.node_count == cd.node_count && ex_chains[c].base.nodes == cd.nodes);
        CHECK(cd.target_chain_index == -1 && cd.has_terminal_bone == 0 && cd.terminal_length == 0.0f);
        CHECK(!std::signbit(cd.terminal_length) && cd.init_root_rotation.x == 0.0f && cd.init_root_rotation.y == 0.0f &&
              cd.init_root_rotation.z == 0.0f);
        CHECK(cd.directional_force_dir_local.x == 0.0f && cd.directional_force_dir_local.y == 0.0f &&
              cd.directional_force_dir_local.z == 0.0f);
        CHECK(cd.base_root_rotation.x == 0.0f);
        CHECK(cd.secondary_env_collider_count == 0 && cd.secondary_env_colliders == nullptr && cd.reserved1 == 0);
        CHECK(cd.primary_collider_count == 5);  // 5 个原语，默认选项下全部保留
        CHECK(cd.root_radius == 0.02f && cd.gravity == 0.004f && cd.stiffness == 0.02f && cd.air_resistance == 0.05f &&
              cd.wetness == 0.0f && cd.wind_coeff == 0.5f && cd.chain_friction == 0.5f && cd.move_cancel == 0.0f);
        for (uint32_t i = 0; i + 1 < cd.node_count; ++i) {
            const MiyuraNodeDesc& nd = cd.nodes[i];
            CHECK(nd.struct_size == sizeof nd && nd.collision_radius == 0.02f && nd.weight == 1.0f && nd.inertia_cancel == 0.0f);
            CHECK(std::fabs(nd.rest_length - 0.1f) < 1e-5f || std::fabs(nd.rest_length - 0.08f) < 1e-5f);
            // 限位以静止角为中心（笔直的链静止角约为 0）：[静止角 - 1.2, 静止角 + 1.2]
            CHECK(std::fabs(nd.hinge_min[0] + 1.2f) < 1e-5f && std::fabs(nd.hinge_max[1] - 1.2f) < 1e-5f &&
                  nd.rotation_axis_order == MIYURA_AXIS_ORDER_ZY);
            CHECK(nd.companion_count == 0 && nd.companions == nullptr && nd.orient_ref.enabled == 0);
            // 笔直的链：刚度静止目标点沿 +X，长度等于骨长
            CHECK(std::fabs(nd.rest_local_target.x - nd.rest_length) < 1e-5f && std::fabs(nd.rest_local_target.y) < 1e-5f &&
                  std::fabs(nd.rest_local_target.z) < 1e-5f);
        }
    }
    // 预设来源：裙摆用 skirt（线段碰撞），马尾用 ponytail，兜底用 default（点碰撞）
    for (int c = 0; c < 8; ++c) CHECK(m->chains[c].collision_mode == MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2);
    for (int c = 8; c < 12; ++c) CHECK(m->chains[c].collision_mode == MIYURA_COLLISION_MODE_POINT_ONLY);
    // 外部父 / 子链
    CHECK(m->chains[9].has_external_parent == 0 && m->chains[9].parent_ref.chain_index == 8 && m->chains[9].parent_ref.node_index == 2 &&
          m->chains[9].parent_ref.is_terminal == 0);
    for (uint32_t c = 0; c < 12; ++c)
        if (c != 9) {
            CHECK(m->chains[c].has_external_parent == 1);
            CHECK(m->chains[c].parent_ref.chain_index == 0 && m->chains[c].parent_ref.node_index == 0 &&
                  m->chains[c].parent_ref.is_terminal == 0);  // 外部父链的 parent_ref 必须全零
        }
    // 上游链（有子链）开启阶段 A 矩阵刷新，其余不开
    for (uint32_t c = 0; c < 12; ++c) CHECK(m->chains[c].stage_a_refresh_matrices == (c == 8 ? 1 : 0));
    // 链信息
    MiyuraRigChainInfo ci = sc.x.info(9);
    CHECK(ci.parent_chain == 8 && ci.parent_node == 2 && ci.model_chain == 9 && ci.node_count == 3);
    CHECK(sc.x.info(11).group_source == MIYURA_RIG_GROUP_SOURCE_TOPOLOGY);
    CHECK(sc.x.info(0).group_source == MIYURA_RIG_GROUP_SOURCE_ROOT && sc.x.info(8).side == MIYURA_RIG_SIDE_LEFT &&
          sc.x.info(10).side == MIYURA_RIG_SIDE_RIGHT);
}

TEST(index_tables_are_session_ready) {
    Scene sc;
    CHECK(sc.build());
    auto lay = layouts(sc.x.c);
    auto ext = ext_parents(sc.x.c);
    auto cb = coll_bones(sc.x.c);
    auto sl = slots(sc.x.c);
    auto rp = rest_poses(sc.x.c);
    CHECK(lay.size() == 12 && ext.size() == 11 && cb.size() == 4 && sl.size() == 8 * 3 + 16);
    // 外部父下标映射：按链号升序紧凑，指向骨架里的父骨（裙摆 -> hips，马尾 / 兜底 -> head）
    uint32_t k = 0, flat = 0, rest_base = 0, slot = 0;
    for (uint32_t c = 0; c < lay.size(); ++c) {
        CHECK(lay[c].src_chain == c && lay[c].first_flat_node == flat && lay[c].first_rest_pose == rest_base &&
              lay[c].first_out_slot == slot);
        if (c == 9) CHECK(lay[c].external_index == -1);
        else {
            CHECK(lay[c].external_index == static_cast<int32_t>(k));
            CHECK(ext[k] == (c < 8 ? sc.hips : sc.head));
            ++k;
        }
        CHECK(lay[c].terminal_index == -1);
        flat += lay[c].node_count;
        rest_base += lay[c].node_count - 1;
        slot += lay[c].out_slot_count;
    }
    CHECK(flat == 52 && rest_base == 52 - 12 && rp.size() == (52 - 12) * 3 && slot == sl.size());
    // 碰撞骨表：升序去重，id 即下标
    CHECK((cb == std::vector<uint32_t>{static_cast<uint32_t>(sc.ref), static_cast<uint32_t>(sc.hips), static_cast<uint32_t>(sc.spine),
                                       static_cast<uint32_t>(sc.head)}));
    const MiyuraModelDesc* m = model_of(sc.x.c);
    auto id_of = [&](int bone) { return static_cast<uint32_t>(std::find(cb.begin(), cb.end(), static_cast<uint32_t>(bone)) - cb.begin()); };
    for (uint32_t c = 0; c < 12; ++c) {
        const MiyuraStaticCollider* p = m->chains[c].primary_colliders;
        CHECK(p[0].type == MIYURA_COLLIDER_SPHERE && p[0].bone_id_a == id_of(sc.head) && p[0].bone_id_b == MIYURA_BONE_ID_NONE &&
              p[0].radius == 0.1f && p[0].point_a.x == 0.12f && p[0].point_b.x == 0.0f && !std::signbit(p[0].point_b.x));
        CHECK(p[1].type == MIYURA_COLLIDER_CAPSULE && p[1].bone_id_a == id_of(sc.hips) && p[1].bone_id_b == id_of(sc.spine) &&
              p[1].point_b.x == 0.3f);
        CHECK(p[2].type == MIYURA_COLLIDER_PLANE && p[2].bone_id_a == id_of(sc.ref) && p[2].bone_id_b == MIYURA_BONE_ID_NONE &&
              p[2].point_b.y == 1.0f);
        CHECK(p[3].type == MIYURA_COLLIDER_BOX && p[3].bone_id_b == MIYURA_BONE_ID_NONE && p[3].point_a.x == 0.05f &&
              p[3].point_b.x == 0.25f);
        CHECK(p[4].type == MIYURA_COLLIDER_ELLIPSOID && p[4].bone_id_a == id_of(sc.head) && p[4].bone_id_b == id_of(sc.head));
    }
    // 输出槽位：每根被驱动的骨骼一个，槽位顺序 = 链序 x 主干顺序；flat_node 与规格一致
    std::set<uint32_t> seen;
    for (const auto& s : sl) {
        CHECK(seen.insert(s.bone).second);
        const auto& L = lay[s.model_chain];
        CHECK(s.flat_node == L.first_flat_node + s.node && s.node < L.node_count);
        CHECK(s.node_to_bone[12] == 0.0f && s.node_to_bone[13] == 0.0f && s.node_to_bone[14] == 0.0f && s.node_to_bone[15] == 1.0f);
    }
    CHECK(seen.size() == sl.size() && seen.count(static_cast<uint32_t>(sc.hips)) == 0);
    // 表在重建之前一致：重复构建得到逐位相同的表
    Scene sc2;
    CHECK(sc2.build());
    CHECK(ext == ext_parents(sc2.x.c) && cb == coll_bones(sc2.x.c) && rp == rest_poses(sc2.x.c));
    auto sl2 = slots(sc2.x.c);
    CHECK(sl2.size() == sl.size() && std::memcmp(sl.data(), sl2.data(), sl.size() * sizeof sl[0]) == 0);
    // 容量查询与小缓冲
    size_t n = 0;
    CHECK(miyura_rig_get_output_slots(sc.x.c, nullptr, 0, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && n == sl.size());
    MiyuraRigOutputSlot one;
    CHECK(miyura_rig_get_output_slots(sc.x.c, &one, 1, &n) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
}

TEST(rest_pose_zero_dt_step_matches_skeleton_heads) {
    Scene sc;
    CHECK(sc.build());
    Runner r(sc.x.c, sc.s);
    // 静止姿态：首帧带列表重置 + 零 dt
    CHECK(r.step(1, 0.0f, true) == MIYURA_OK);
    float err = r.max_rest_error();
    CHECK(err < kRestTol);
    CHECK(r.max_bone_error() < 1e-5f);
    std::printf("    rest step max node error = %.3g m, bone frame error = %.3g\n", err, r.max_bone_error());
    // 步进若干帧不出错、输出有限（外部输入保持静止姿态）
    for (uint64_t f = 2; f <= 61; ++f) {
        CHECK(r.step(f, 1.0f, false) == MIYURA_OK);
        if (f % 20 == 1)
            for (const auto& p : r.pos) CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    }
    // 链长保持：任意相邻节点距离与静止骨长相差有限
    const MiyuraModelDesc* m = r.model;
    for (uint32_t c = 0; c < m->chain_count; ++c)
        for (uint32_t i = 1; i < m->chains[c].node_count; ++i) {
            const MiyuraVec3& a = r.pos[r.lay[c].first_flat_node + i - 1];
            const MiyuraVec3& b = r.pos[r.lay[c].first_flat_node + i];
            float d = std::sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
            CHECK(d <= m->chains[c].nodes[i - 1].rest_length * 1.05f);
        }
}

TEST(kinked_chains_reproduce_rest_and_hinge_is_rest_centered) {
    // 带折角的链：第二个关节折 80 度（超过预设铰链限位 1.2 rad），另一条在 XZ 平面外折
    auto make = [](rs::Ctx& x, rs::Synth& s) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::test_presets_json(1.2));
        s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int hips = s.add("hips", 0, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        double a = 80.0 * kPi / 180.0;
        // 链 A（XY 平面内折）
        int b1 = s.add("skirt_kinkA_1", hips, 0.3, 1.0, 0, 0.3, 0.9, 0);
        s.add("skirt_kinkA_2", b1, 0.3, 0.9, 0, 0.3 + 0.1 * std::sin(a), 0.9 - 0.1 * std::cos(a), 0);
        // 链 B（出平面折，并带少量滚转）
        int c1 = s.add("skirt_kinkB_1", hips, -0.3, 1.0, 0, -0.3, 0.9, 0);
        s.add("skirt_kinkB_2", c1, -0.3, 0.9, 0, -0.3, 0.9 - 0.1 * std::cos(a), 0.1 * std::sin(a));
        x.skeleton(s);
        x.accept_suggestions();
        x.discover_group();
    };
    rs::Ctx x1;
    rs::Synth s1;
    make(x1, s1);
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x1.c, &o, &e) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc = counts(x1.c);
    // 限位始终以静止角为中心，折角再大也不会越限，故不再有越限报告（此前这里期望每条链至少一处越限，是绝对语义的产物）
    CHECK(mc.hinge_violation_count == 0);
    const MiyuraModelDesc* m = model_of(x1.c);
    bool kinked_seen = false;
    for (uint32_t c = 0; c < m->chain_count; ++c)
        for (uint32_t i = 0; i + 1 < m->chains[c].node_count; ++i) {
            const MiyuraNodeDesc& nd = m->chains[c].nodes[i];
            for (int a = 0; a < 2; ++a) {
                const float mid = 0.5f * (nd.hinge_min[a] + nd.hinge_max[a]);  // = 静止角
                CHECK(std::fabs(nd.hinge_max[a] - nd.hinge_min[a] - 2.4f) < 1e-4f);
                if (std::fabs(mid) > 1.2f) kinked_seen = true;
            }
        }
    CHECK(kinked_seen);  // 80 度折角（1.396 rad）超过半宽 1.2，限位中心跟着静止角走

    // 放宽到静止角的标志与以静止为中心并存：不再有越限可放宽，核心步进的静止姿态与骨架一致（同时验证 rest_local_target 与基础根旋转）
    rs::Ctx x2;
    rs::Synth s2;
    make(x2, s2);
    o.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST | MIYURA_RIG_BUILD_HINGE_RELATIVE_TO_REST;
    CHECK(miyura_rig_build_model(x2.c, &o, &e) == MIYURA_RIG_OK);
    CHECK(counts(x2.c).hinge_violation_count == 0);
    Runner r(x2.c, s2);
    CHECK(r.step(1, 0.0f, true) == MIYURA_OK);
    float err = r.max_rest_error();
    CHECK(err < kRestTol);
    CHECK(r.max_bone_error() < 1e-5f);
    std::printf("    kinked rest step max node error = %.3g m\n", err);
}

TEST(terminal_bone_option) {
    Scene sc;
    CHECK(sc.build(MIYURA_RIG_BUILD_TERMINAL_LAST_BONE));
    MiyuraRigModelCounts mc = counts(sc.x.c);
    // 全部 12 条链的末骨都有长度且骨数 >= 2：节点数 = 骨数，各有一个终端骨骼
    CHECK(mc.built_chain_count == 12 && mc.total_nodes == 52 - 12 && mc.total_terminals == 12);
    const MiyuraModelDesc* m = model_of(sc.x.c);
    for (uint32_t c = 0; c < 12; ++c) {
        CHECK(m->chains[c].has_terminal_bone == 1 && m->chains[c].terminal_length > 0.0f);
        CHECK(std::fabs(m->chains[c].terminal_length - 0.1f) < 1e-5f || std::fabs(m->chains[c].terminal_length - 0.08f) < 1e-5f);
    }
    auto lay = layouts(sc.x.c);
    for (uint32_t c = 0; c < 12; ++c) CHECK(lay[c].terminal_index == static_cast<int32_t>(c));
    Runner r(sc.x.c, sc.s);
    CHECK(r.step(1, 0.0f, true) == MIYURA_OK);
    CHECK(r.max_bone_error() < 1e-5f);
    // 终端矩阵的平移 = 末骨的尾（直链）
    std::vector<uint32_t> bones;
    for (uint32_t c = 0; c < 12; ++c) {
        size_t n = 0;
        miyura_rig_get_chain_bones(sc.x.c, c, nullptr, 0, &n);
        bones.resize(n);
        miyura_rig_get_chain_bones(sc.x.c, c, bones.data(), n, &n);
        const auto& t = sc.s.bones[bones.back()].tail;
        const MiyuraMat4x4& tm = r.tu[c];
        CHECK(std::fabs(tm.m[3] - static_cast<float>(t[0])) < 2e-5f && std::fabs(tm.m[7] - static_cast<float>(t[1])) < 2e-5f &&
              std::fabs(tm.m[11] - static_cast<float>(t[2])) < 2e-5f);
    }
    // 骨数 < 2 的链退回尾端节点（不会出现 N = 1）
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    s.add("skirt_single", 0, 0, 1, 0, 0, 0.9, 0);
    x.skeleton(s);
    x.accept_suggestions();
    x.discover_group();
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    o.flags = MIYURA_RIG_BUILD_TERMINAL_LAST_BONE;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK);
    CHECK(counts(x.c).total_nodes == 2 && counts(x.c).total_terminals == 0);
}

TEST(curves_sample_by_index_or_arc_length) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    std::string p = rs::preset_obj("skirt", 0);
    std::string keyed = p;
    size_t at = keyed.find("\"collision_radius\":0.02");
    keyed.replace(at, std::strlen("\"collision_radius\":0.02"), "\"collision_radius\":{\"keys\":[[0,0.01],[1,0.05]]}");
    x.load_presets("{\"schema_version\":1,\"presets\":[" + keyed + "]}");
    s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    int b1 = s.add("skirt_1", 0, 0, 1, 0, 0, 0.9, 0);
    int b2 = s.add("skirt_2", b1, 0, 0.9, 0, 0, 0.8, 0);
    s.add("skirt_3", b2, 0, 0.8, 0, 0, 0.4, 0);  // 末骨长 0.4：节点 y = 1, 0.9, 0.8, 0.4
    x.skeleton(s);
    x.accept_suggestions();
    x.discover_group();
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK);
    const MiyuraNodeDesc* nd = model_of(x.c)->chains[0].nodes;
    // 按序号：t = 1/3, 2/3, 1
    CHECK(std::fabs(nd[0].collision_radius - (0.01f + 0.04f / 3.0f)) < 1e-6f && std::fabs(nd[2].collision_radius - 0.05f) < 1e-6f);
    CHECK(std::fabs(model_of(x.c)->chains[0].root_radius - 0.01f) < 1e-7f);
    o.flags = MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH;
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK);
    nd = model_of(x.c)->chains[0].nodes;
    // 按弧长：s = 0.1, 0.2, 0.6 -> t = 1/6, 1/3, 1
    CHECK(std::fabs(nd[0].collision_radius - (0.01f + 0.04f / 6.0f)) < 1e-6f && std::fabs(nd[1].collision_radius - (0.01f + 0.04f / 3.0f)) < 1e-6f);
}

TEST(selection_results_reach_the_model_without_relaxing) {
    // 70 个球（成对同距离）：模型里每链 63 个，按原语下标升序，被截掉的与选择报告一致
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    s.add("body", 0, 0, 1, 0, 0, 1.2, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    s.add("skirt_1", 1, 0.3, 1.0, 0, 0.3, 0.9, 0);
    s.add("skirt_2", 1, 0.6, 1.0, 0, 0.6, 0.9, 0);
    x.skeleton(s);
    MiyuraRigCandidate cc[2];
    std::memset(cc, 0, sizeof cc);
    cc[0].bone = 2;
    cc[0].group = 1;
    cc[0].ignore_mask = 0x0004;  // 链在组 1，忽略组 2
    cc[1].bone = 3;
    cc[1].group = MIYURA_RIG_GROUP_UNSPECIFIED;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_candidates(x.c, cc, 2, &e) == MIYURA_RIG_OK);
    x.discover_group();
    std::vector<MiyuraRigColliderPrim> v(70);
    std::memset(v.data(), 0, v.size() * sizeof v[0]);
    for (int i = 0; i < 70; ++i) {
        v[i].shape = MIYURA_RIG_SHAPE_SPHERE;
        v[i].bone_a = 0;
        v[i].bone_b = MIYURA_RIG_BONE_NONE;
        v[i].group = 0;
        v[i].radius = 0.01;
        v[i].point_a[0] = 0.5 + 0.01 * ((69 - i) / 2);
        v[i].point_a[1] = 0.9;
    }
    CHECK(miyura_rig_set_collider_prims(x.c, v.data(), 70, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK);
    const MiyuraChainDesc& cd = model_of(x.c)->chains[0];
    CHECK(cd.primary_collider_count == 63);
    std::set<uint32_t> dropped = {0, 1, 2, 3, 4, 5, 7};
    uint32_t k = 0;
    for (uint32_t i = 0; i < 70; ++i) {
        if (dropped.count(i)) continue;
        CHECK(cd.primary_colliders[k].point_a.x == static_cast<float>(0.5 + 0.01 * ((69 - static_cast<int>(i)) / 2)));
        ++k;
    }
    CHECK(k == 63);
    // 掩码排除组 2 的原语 -> 变成空；模型里如实为 0 个，不会放宽
    for (auto& p : v) p.group = 2;
    CHECK(miyura_rig_set_collider_prims(x.c, v.data(), 70, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_get_selection_info(x.c, 0, &si) == MIYURA_RIG_OK && si.empty_after_filter == 1);
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK);
    CHECK(model_of(x.c)->chains[0].primary_collider_count == 0 && model_of(x.c)->chains[0].primary_colliders == nullptr);
    CHECK(model_of(x.c)->chains[1].primary_collider_count == 63);  // 第二条链没有掩码：不受影响（带组 2 的 70 个里取 63 个）
    CHECK(counts(x.c).collision_bone_count == 1);                  // 碰撞骨表只含实际被引用的骨骼
}

TEST(build_errors_and_state) {
    rs::Ctx x;
    MiyuraRigError e = new_err();
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    const MiyuraModelDesc* m = nullptr;
    CHECK(miyura_rig_get_model(x.c, &m) == MIYURA_RIG_ERR_WRONG_STATE && m == nullptr);
    const MiyuraChainDescEx* ex = nullptr;
    uint32_t ex_n = 99;
    CHECK(miyura_rig_get_model_ex(x.c, &ex, &ex_n) == MIYURA_RIG_ERR_WRONG_STATE && ex == nullptr && ex_n == 0);
    // 没有任何可构建的链：如实报错，不生成空模型
    Scene sc(1.2, false);
    CHECK(miyura_rig_set_chain_preset(sc.x.c, 0, -1) == MIYURA_RIG_OK);
    for (uint32_t c = 1; c < 12; ++c) CHECK(miyura_rig_set_chain_preset(sc.x.c, c, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(sc.x.c) == MIYURA_RIG_OK);
    CHECK(!sc.build(0, &e));
    CHECK(e.code == MIYURA_RIG_CODE_NO_CHAINS && e.object_kind == MIYURA_RIG_OBJECT_MODEL);  // 专用码
    // 恢复自动后：被跳过的链数在计数里
    for (uint32_t c = 0; c < 12; ++c) CHECK(miyura_rig_set_chain_preset(sc.x.c, c, -2) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_chain_preset(sc.x.c, 3, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(sc.x.c) == MIYURA_RIG_OK);
    CHECK(sc.build());
    MiyuraRigModelCounts mc = counts(sc.x.c);
    CHECK(mc.built_chain_count == 11 && mc.skipped_chain_count == 1 && mc.total_nodes == 48);
    auto cmap = chain_map(sc.x.c);
    CHECK(cmap[3] == -1 && cmap[4] == 3 && cmap[11] == 10);
    // 上游被排除的子链：改挂外部父（被挂靠的骨骼）
    CHECK(miyura_rig_set_chain_preset(sc.x.c, 8, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(sc.x.c) == MIYURA_RIG_OK);
    CHECK(sc.build());
    const MiyuraModelDesc* md = model_of(sc.x.c);
    auto ext = ext_parents(sc.x.c);
    CHECK(md->chains[8 - 1].has_external_parent == 1);  // 原 9 号（左分支）前移一位：链 3 被排除后下标 8 -> 7
    CHECK(ext.size() == 10);  // 10 条链都是外部父链（被改挂的分支算在内）
    auto lay2 = layouts(sc.x.c);
    CHECK(lay2[7].external_index >= 0 && ext[static_cast<size_t>(lay2[7].external_index)] == sc.tl_first + 2);  // 挂在左马尾第 3 骨上
    // 未知选项位
    MiyuraRigBuildOptions bad = o;
    bad.flags = 512;  // 4096 / 16384 = GROUND_FINAL_CLAMP / AUTO_X4_SECTION；8 = HINGE_RELATIVE_TO_REST，16 = PMX_STRICT_X9_MASK，32 / 64 / 128 = 自动 X9 开关位，256 = C3_REPORT_ONLY，512 预留，1024 / 2048 = 链标志位 4 / 5（rig 1.1）
    CHECK(miyura_rig_build_model(sc.x.c, &bad, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
    bad.struct_size = 4;
    CHECK(miyura_rig_build_model(sc.x.c, &bad, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    // 上游规则 / 预设变化使构建结果作废
    CHECK(sc.build());
    CHECK(miyura_rig_get_model(sc.x.c, &m) == MIYURA_RIG_OK);
    std::string pj = rs::test_presets_json();
    CHECK(miyura_rig_load_presets(sc.x.c, pj.data(), pj.size(), &e) == MIYURA_RIG_OK);
    // 热更新约定：已构建过的上下文在载入预设 / 规则后自动用同样的选项重新派生（见 miyura_rig.h），模型仍可用
    CHECK(miyura_rig_get_model(sc.x.c, &m) == MIYURA_RIG_OK && m != nullptr);
    // 分组之后的上游阶段变化（改绑预设）仍使构建结果作废
    CHECK(miyura_rig_set_chain_preset(sc.x.c, 0, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_model(sc.x.c, &m) == MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(too_many_chains_is_rejected) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::test_presets_json());
    s.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    for (int i = 0; i < 257; ++i) {
        std::string nm = "skirt_" + std::to_string(i);
        s.add(nm.c_str(), 0, 0.01 * i, 1, 0, 0.01 * i, 0.9, 0);
    }
    x.skeleton(s);
    x.accept_suggestions();
    x.discover_group();
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_ERR_LIMIT_EXCEEDED && e.code == MIYURA_RIG_CODE_TOO_MANY_CHAINS);
    // 256 条恰好可以
    CHECK(miyura_rig_manual_remove_chain_root(x.c, 1) == MIYURA_RIG_OK);
    x.discover_group();
    CHECK(miyura_rig_build_model(x.c, &o, &e) == MIYURA_RIG_OK && counts(x.c).built_chain_count == 256);
}

TEST(core_rejection_is_mapped_back_to_chain_node_and_bone) {
    Scene sc;
    CHECK(sc.build());
    // 这里直接篡改已构建的模型（核心校验的前置检查不覆盖到的值），调用内部定位函数
    miyura_rig::ModelState& st = sc.x.c->model;
    miyura_rig::BuiltModel& bm = *st.built;
    miyura_rig::Error err;
    int32_t core = 0;
    CHECK(miyura_rig::validate_with_core(st, bm, err, &core) && core == MIYURA_OK);
    // 节点级：第 5 条模型链（发现序同号）第 2 个非根节点的铰链上下限颠倒
    bm.nodes[5][1].hinge_min[0] = 1.0f;
    bm.nodes[5][1].hinge_max[0] = -1.0f;
    CHECK(!miyura_rig::validate_with_core(st, bm, err, &core));
    CHECK(core == MIYURA_ERR_INVALID_DOMAIN && err.code == miyura_rig::CODE_CORE_REJECTED && err.core_status == core);
    CHECK(err.object_kind == miyura_rig::OBJ_NODE && err.chain_index == 5 && err.node_index == 2);
    CHECK(err.bone_index == static_cast<int32_t>(st.chains[5].bones[2]) && err.bone_name == "skirt_5_3");
    bm.nodes[5][1].hinge_min[0] = -1.2f;
    bm.nodes[5][1].hinge_max[0] = 1.2f;
    // 链级：空气阻力越界 -> 无法由单个节点替换修复，定位到链与根骨
    bm.chains[9].air_resistance = 2.0f;
    CHECK(!miyura_rig::validate_with_core(st, bm, err, &core));
    CHECK(core == MIYURA_ERR_INVALID_DOMAIN && err.object_kind == miyura_rig::OBJ_CHAIN && err.chain_index == 9 && err.node_index == -1);
    CHECK(err.bone_name == "twintail_L_b1" && err.bone_index == sc.tl_branch);
    bm.chains[9].air_resistance = 0.05f;
    CHECK(miyura_rig::validate_with_core(st, bm, err, &core));
    // 通过 ABI 的错误记录携带同样的定位信息
    MiyuraRigError e = new_err();
    CHECK(e.chain_index != 0);  // 填脏
    // 篡改后经公开入口构建仍然成功（构建会重新生成模型）
    CHECK(sc.build(0, &e) && e.chain_index == -1 && e.bone_name[0] == '\0' && e.core_status == 0);
}

// hinge_curvature.chain_min_total != 1.0 时须按 total_min / sum 缩放整链半宽合计
TEST(hinge_curvature_chain_min_total_scales_properly) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int head = s.add("head", -1, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 5 骨（6 节点）中等长发，每节长 0.055 m：单节被 max_halfwidth=0.22 封顶，5 节合计 1.10 < 2.00 -> 须放大到合计 2.00
    const double dn[3] = {0, -1, 0};
    double h[3] = {0.0, 1.5, -0.1};
    int p = head;
    for (int k = 0; k < 5; ++k) {
        p = s.add_dir(("long_hair_" + std::to_string(k + 1)).c_str(), p, h, dn, 0.055);
        h[1] -= 0.055;
    }
    x.skeleton(s);
    x.accept_suggestions();
    x.discover_group();
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_build_model(x.c, &bo, &e) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = model_of(x.c);
    CHECK(md && md->chain_count == 1 && md->chains[0].node_count == 6);
    double sum = 0.0;
    for (uint32_t i = 0; i + 1 < md->chains[0].node_count; ++i) {
        const double hw = 0.5 * (static_cast<double>(md->chains[0].nodes[i].hinge_max[0]) -
                                 static_cast<double>(md->chains[0].nodes[i].hinge_min[0]));
        sum += hw;
    }
    CHECK(std::fabs(sum - 2.0) < 1e-3);
}

TFW_MAIN()
