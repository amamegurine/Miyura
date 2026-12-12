// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// test_util.h 中测试构造工具（模型、帧、输出）的实现。
#include "test_util.h"

#include <cstring>

namespace tu {

MiyuraMat4x4 mat_identity() {
    MiyuraMat4x4 m{};
    m.m[0] = m.m[5] = m.m[10] = m.m[15] = 1.0f;
    return m;
}
MiyuraMat4x4 mat_translate(float x, float y, float z) {
    MiyuraMat4x4 m = mat_identity();
    m.m[3] = x;
    m.m[7] = y;
    m.m[11] = z;
    return m;
}
MiyuraMat4x4 mat_rot_z(double a, float tx, float ty, float tz) {
    MiyuraMat4x4 m = mat_translate(tx, ty, tz);
    float c = static_cast<float>(std::cos(a)), s = static_cast<float>(std::sin(a));
    m.m[0] = c;
    m.m[1] = -s;
    m.m[4] = s;
    m.m[5] = c;
    return m;
}

MiyuraNodeDesc default_node(float L) {
    MiyuraNodeDesc n{};
    n.struct_size = sizeof(MiyuraNodeDesc);
    n.rest_length = L;
    n.collision_radius = 0.02f;
    n.weight = 1.0f;
    n.inertia_cancel = 0.0f;
    n.rest_local_target = {L, 0.0f, 0.0f};
    n.hinge_min[0] = n.hinge_min[1] = -3.0f;
    n.hinge_max[0] = n.hinge_max[1] = 3.0f;
    n.rotation_axis_order = MIYURA_AXIS_ORDER_ZY;
    return n;
}

MiyuraChainDesc default_chain(uint32_t N) {
    MiyuraChainDesc c{};
    c.struct_size = sizeof(MiyuraChainDesc);
    c.has_external_parent = 1;
    c.collision_mode = MIYURA_COLLISION_MODE_POINT_ONLY;
    c.compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    c.first_pass_priority = 1;
    c.node_count = N;
    c.target_chain_index = -1;
    c.root_radius = 0.02f;
    c.base_root_rotation = {0.0f, 0.0f, -1.5707964f};  // 骨轴 +X 转到父空间 -Y：链向下悬垂
    c.gravity = 0.004f;
    c.stiffness = 0.02f;
    c.air_resistance = 0.05f;
    c.wetness = 0.0f;
    c.chain_friction = 0.5f;
    c.move_cancel = 0.0f;
    return c;
}

uint32_t Model::add_chain(uint32_t N, float L) {
    chains.push_back(default_chain(N));
    nodes.emplace_back();
    for (uint32_t i = 1; i < N; ++i) nodes.back().push_back(default_node(L));
    prim.emplace_back();
    sec.emplace_back();
    comps.emplace_back(N > 0 ? N - 1 : 0);
    finalize();
    return static_cast<uint32_t>(chains.size() - 1);
}

void Model::finalize() {
    for (size_t c = 0; c < chains.size(); ++c) {
        chains[c].nodes = nodes[c].empty() ? nullptr : nodes[c].data();
        chains[c].primary_colliders = prim[c].empty() ? nullptr : prim[c].data();
        chains[c].secondary_env_colliders = sec[c].empty() ? nullptr : sec[c].data();
        chains[c].primary_collider_count = static_cast<uint32_t>(prim[c].size());
        chains[c].secondary_env_collider_count = static_cast<uint32_t>(sec[c].size());
        for (size_t i = 0; i < nodes[c].size() && i < comps[c].size(); ++i) {
            nodes[c][i].companions = comps[c][i].empty() ? nullptr : comps[c][i].data();
            nodes[c][i].companion_count = static_cast<uint32_t>(comps[c][i].size());
        }
    }
    desc.struct_size = sizeof(MiyuraModelDesc);
    desc.chain_count = static_cast<uint32_t>(chains.size());
    desc.chains = chains.empty() ? nullptr : chains.data();
    cfg.struct_size = sizeof(MiyuraInstanceConfig);
    cfg.profile_version = MIYURA_PROFILE_VERSION_1;
    cfg.model = &desc;
    cfg.time_adapter.struct_size = sizeof(MiyuraTimeAdapterConfig);
    if (cfg.time_adapter.policy == 0) cfg.time_adapter.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
}

Model hanging_chain(uint32_t N, float L) {
    Model m;
    m.add_chain(N, L);
    return m;
}

uint32_t total_nodes(const Model& m) {
    uint32_t t = 0;
    for (auto& c : m.chains) t += c.node_count;
    return t;
}
uint32_t total_terminals(const Model& m) {
    uint32_t t = 0;
    for (auto& c : m.chains) t += c.has_terminal_bone;
    return t;
}
uint32_t external_count(const Model& m) {
    uint32_t t = 0;
    for (auto& c : m.chains) t += c.has_external_parent;
    return t;
}

MiyuraChainFrameControl default_control() {
    MiyuraChainFrameControl c{};
    c.struct_size = sizeof(MiyuraChainFrameControl);
    c.scale = {1.0f, 1.0f, 1.0f};
    c.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -100.0f, -100.0f};
    return c;
}

void Frame::finalize() {
    for (size_t c = 0; c < ctl.size(); ++c) {
        if (c < poses.size() && !poses[c].empty()) {
            ctl[c].reset_poses = poses[c].data();
            ctl[c].reset_pose_count = static_cast<uint32_t>(poses[c].size());
        }
        if (c < forces.size() && !forces[c].empty()) ctl[c].node_external_forces = forces[c].data();
    }
    in.struct_size = sizeof(MiyuraFrameInput);
    in.external_parent_count = static_cast<uint32_t>(parents.size());
    in.chain_count = static_cast<uint32_t>(ctl.size());
    in.collision_bone_count = static_cast<uint32_t>(bones.size());
    in.dynamic_collider_count = static_cast<uint32_t>(dyn.size());
    in.external_parent_transforms = parents.empty() ? nullptr : parents.data();
    in.chains = ctl.empty() ? nullptr : ctl.data();
    in.collision_bones = bones.empty() ? nullptr : bones.data();
    in.dynamic_colliders = dyn.empty() ? nullptr : dyn.data();
}

Frame make_frame(const Model& m, uint64_t frame_index, float dt) {
    Frame f;
    for (uint32_t k = 0; k < external_count(m); ++k) f.parents.push_back(mat_identity());
    for (size_t c = 0; c < m.chains.size(); ++c) f.ctl.push_back(default_control());
    f.poses.resize(m.chains.size());
    f.forces.resize(m.chains.size());
    f.in.frame_index = frame_index;
    f.in.dt = dt;
    f.finalize();
    return f;
}

Output::Output(uint32_t n, uint32_t t) : pos(n), mu(n), ms(n), tu(t), ts(t) {
    out.struct_size = sizeof(MiyuraFrameOutput);
    out.node_capacity = n;
    out.terminal_capacity = t;
    out.node_positions = pos.data();
    out.node_matrices_unscaled = mu.data();
    out.node_matrices_scaled = ms.data();
    out.terminal_matrices_unscaled = t ? tu.data() : nullptr;
    out.terminal_matrices_scaled = t ? ts.data() : nullptr;
}

void Output::fill(uint8_t b) {
    std::memset(pos.data(), b, pos.size() * sizeof(MiyuraVec3));
    std::memset(mu.data(), b, mu.size() * sizeof(MiyuraMat4x4));
    std::memset(ms.data(), b, ms.size() * sizeof(MiyuraMat4x4));
    if (!tu.empty()) std::memset(tu.data(), b, tu.size() * sizeof(MiyuraMat4x4));
    if (!ts.empty()) std::memset(ts.data(), b, ts.size() * sizeof(MiyuraMat4x4));
}

std::vector<uint8_t> Output::bytes() const {
    std::vector<uint8_t> r;
    auto app = [&r](const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        r.insert(r.end(), b, b + n);
    };
    app(pos.data(), pos.size() * sizeof(MiyuraVec3));
    app(mu.data(), mu.size() * sizeof(MiyuraMat4x4));
    app(ms.data(), ms.size() * sizeof(MiyuraMat4x4));
    app(tu.data(), tu.size() * sizeof(MiyuraMat4x4));
    app(ts.data(), ts.size() * sizeof(MiyuraMat4x4));
    return r;
}

}  // namespace tu
