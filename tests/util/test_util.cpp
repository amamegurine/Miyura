// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "test_util.h"

#include <cstring>

namespace tu2 {

Mat4 mat_identity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 mat_translate(float x, float y, float z) {
    Mat4 r = mat_identity();
    r.m[3] = x;
    r.m[7] = y;
    r.m[11] = z;
    return r;
}

Mat4 mat_rot_y(double angle_rad, float tx, float ty, float tz) {
    Mat4 r = mat_translate(tx, ty, tz);
    const float c = static_cast<float>(std::cos(angle_rad));
    const float s = static_cast<float>(std::sin(angle_rad));
    r.m[0] = c;
    r.m[2] = s;
    r.m[8] = -s;
    r.m[10] = c;
    return r;
}

Mat4 mat_rot_z(double angle_rad, float tx, float ty, float tz) {
    Mat4 r = mat_translate(tx, ty, tz);
    const float c = static_cast<float>(std::cos(angle_rad));
    const float s = static_cast<float>(std::sin(angle_rad));
    r.m[0] = c;
    r.m[1] = -s;
    r.m[4] = s;
    r.m[5] = c;
    return r;
}

MiyuraTimeConfig default_time_config() {
    MiyuraTimeConfig tc{};
    tc.struct_size = sizeof(MiyuraTimeConfig);
    tc.policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    tc.max_substeps = 4u;
    tc.flags = MIYURA_TIME_FLAG_CATCHUP_CLAMP;
    tc.fixed_dt_seconds = 1.0f / 60.0f;
    tc.max_dt_clamp = 0.05f;
    tc.time_scale = 1.0f;
    return tc;
}

MiyuraGroundPlane default_ground_disabled() {
    MiyuraGroundPlane gp{};
    gp.struct_size = sizeof(MiyuraGroundPlane);
    gp.flags = 0u;
    gp.normal[1] = 1.0f;
    gp.offset = 0.0f;
    gp.margin = 0.0f;
    gp.restitution = 0.0f;
    gp.static_friction = 0.5f;
    gp.dynamic_friction = 0.3f;
    gp.stiffness_scale = 1.0f;
    return gp;
}

MiyuraChainNodeDesc default_node(float rx, float ry, float rz, float bone_len) {
    MiyuraChainNodeDesc nd{};
    nd.struct_size = sizeof(MiyuraChainNodeDesc);
    nd.flags = 0u;
    nd.rest_local_pos[0] = rx;
    nd.rest_local_pos[1] = ry;
    nd.rest_local_pos[2] = rz;
    nd.bone_length = bone_len;
    nd.mass = 1.0f;
    nd.radius = 0.015f;
    nd.stiffness_mul = 1.0f;
    nd.damping_mul = 1.0f;
    nd.gravity_mul = 1.0f;
    nd.cone_limit_pos_x = 1.5708f;
    nd.cone_limit_neg_x = 1.5708f;
    nd.cone_limit_pos_z = 1.5708f;
    nd.cone_limit_neg_z = 1.5708f;
    nd.max_angular_speed = 0.0f;
    return nd;
}

MiyuraChainDesc default_chain(uint32_t node_count) {
    MiyuraChainDesc ch{};
    ch.struct_size = sizeof(MiyuraChainDesc);
    ch.solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY;
    ch.node_count = node_count;
    ch.root_transform_slot = 0;
    ch.ref_frame_slot = -1;
    ch.collision_layer_mask = 0xFFFFFFFFu;
    ch.sheet_guard_mask = 0u;
    ch.stiffness_rate = 13.416408f;
    ch.damping_rate = 6.321631f;
    ch.gravity_scale = 1.0f;
    ch.root_linear_inertia_scale = 1.0f;
    ch.root_angular_inertia_scale = 1.0f;
    ch.wetness = 0.0f;
    ch.aero_drag = 0.0f;
    ch.aero_lift = 0.0f;
    ch.wind_response = 0.0f;
    ch.max_speed_mps = 12.0f;
    ch.root_exit_margin = 0.0f;
    ch.angle_limit_softness = 0.0f;
    ch.pin_blend_weight = 1.0f;
    return ch;
}

MiyuraColliderDesc default_capsule_collider(int32_t transform_slot, uint32_t layer_mask,
                                            float ax, float ay, float az,
                                            float bx, float by, float bz, float radius) {
    MiyuraColliderDesc c{};
    c.struct_size = sizeof(MiyuraColliderDesc);
    c.kind = MIYURA_COLLIDER_CAPSULE;
    c.flags = (transform_slot >= 0 ? MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM : 0u) | MIYURA_COLL_FLAG_SWEPT_CCD;
    c.layer_mask = layer_mask;
    c.transform_slot = transform_slot;
    c.p0[0] = ax; c.p0[1] = ay; c.p0[2] = az;
    c.p1[0] = bx; c.p1[1] = by; c.p1[2] = bz;
    c.radii[0] = radius;
    c.radii[1] = radius;
    c.surface_friction = 0.1f;
    return c;
}

MiyuraColliderDesc default_sphere_collider(int32_t transform_slot, uint32_t layer_mask,
                                           float cx, float cy, float cz, float radius) {
    MiyuraColliderDesc c{};
    c.struct_size = sizeof(MiyuraColliderDesc);
    c.kind = MIYURA_COLLIDER_SPHERE;
    c.flags = (transform_slot >= 0 ? MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM : 0u);
    c.layer_mask = layer_mask;
    c.transform_slot = transform_slot;
    c.p0[0] = cx; c.p0[1] = cy; c.p0[2] = cz;
    c.radii[0] = radius;
    c.surface_friction = 0.1f;
    return c;
}

ModelBuilder::ModelBuilder() {
    time_cfg = default_time_config();
    ground = default_ground_disabled();
    desc.struct_size = sizeof(MiyuraModelDesc);
    desc.abi_major = MIYURA_ABI_MAJOR;
    desc.abi_minor = MIYURA_ABI_MINOR;
    desc.gravity_mps2[0] = 0.0f;
    desc.gravity_mps2[1] = -9.81f;
    desc.gravity_mps2[2] = 0.0f;
    desc.root_transform_slot_count = 1u;
    desc.collider_transform_slot_count = 0u;
}

uint32_t ModelBuilder::add_hanging_chain(uint32_t node_count, float seg_len, int32_t root_slot) {
    MiyuraChainDesc ch = default_chain(node_count);
    ch.root_transform_slot = root_slot;
    if (root_slot >= 0 && static_cast<uint32_t>(root_slot) + 1u > desc.root_transform_slot_count) {
        desc.root_transform_slot_count = static_cast<uint32_t>(root_slot) + 1u;
    }
    chains.push_back(ch);
    std::vector<MiyuraChainNodeDesc> nv;
    nv.reserve(node_count);
    MiyuraChainNodeDesc root_nd = default_node(0.0f, 0.0f, 0.0f, 0.0f);
    root_nd.flags = MIYURA_NODE_FLAG_PINNED;
    nv.push_back(root_nd);
    for (uint32_t i = 1u; i < node_count; ++i) {
        nv.push_back(default_node(0.0f, -seg_len, 0.0f, seg_len));
    }
    nodes.push_back(std::move(nv));
    overrides.emplace_back();
    finalize();
    return static_cast<uint32_t>(chains.size() - 1u);
}

void ModelBuilder::finalize() {
    for (size_t c = 0; c < chains.size(); ++c) {
        chains[c].node_count = static_cast<uint32_t>(nodes[c].size());
        chains[c].nodes = nodes[c].empty() ? nullptr : nodes[c].data();
        chains[c].collider_override_count = static_cast<uint32_t>(overrides[c].size());
        chains[c].collider_overrides = overrides[c].empty() ? nullptr : overrides[c].data();
    }
    desc.struct_size = sizeof(MiyuraModelDesc);
    desc.abi_major = MIYURA_ABI_MAJOR;
    desc.abi_minor = MIYURA_ABI_MINOR;
    desc.chain_count = static_cast<uint32_t>(chains.size());
    desc.chains = chains.empty() ? nullptr : chains.data();
    desc.collider_count = static_cast<uint32_t>(colliders.size());
    desc.colliders = colliders.empty() ? nullptr : colliders.data();
    desc.time_config = &time_cfg;
    desc.ground_plane = &ground;
}

uint32_t ModelBuilder::total_chain_nodes() const {
    uint32_t t = 0u;
    for (const auto& nv : nodes) t += static_cast<uint32_t>(nv.size());
    return t;
}

FrameBuilder::FrameBuilder(uint32_t root_slots, uint32_t coll_slots, float dt)
    : roots(root_slots, mat_identity()), coll_mats(coll_slots, mat_identity()) {
    std::memset(&in, 0, sizeof in);
    in.struct_size = sizeof(MiyuraFrameInput);
    in.dt_seconds = dt;
    in.override_linear_inertia_scale = 1.0f;
    wind.struct_size = sizeof(MiyuraWindFieldDesc);
    ground_ovr = default_ground_disabled();
    finalize();
}

void FrameBuilder::finalize() {
    in.struct_size = sizeof(MiyuraFrameInput);
    in.root_transform_count = static_cast<uint32_t>(roots.size());
    in.root_transforms_4x4 = roots.empty() ? nullptr : roots[0].m;
    in.collider_transform_count = static_cast<uint32_t>(coll_mats.size());
    in.collider_transforms_4x4 = coll_mats.empty() ? nullptr : coll_mats[0].m;
    in.pin_target_count = static_cast<uint32_t>(pins.size());
    in.pin_targets = pins.empty() ? nullptr : pins.data();
    in.wind = has_wind ? &wind : nullptr;
    in.ground_override = has_ground_ovr ? &ground_ovr : nullptr;
}

OutputBuffer::OutputBuffer(uint32_t chain_node_cap) : chain_mats(static_cast<size_t>(chain_node_cap) * 16u, 0.0f) {
    std::memset(&out, 0, sizeof out);
    out.struct_size = sizeof(MiyuraFrameOutput);
    out.chain_node_capacity = chain_node_cap;
    out.out_chain_transforms_4x4 = chain_mats.empty() ? nullptr : chain_mats.data();
}

void OutputBuffer::node_pos(uint32_t flat_idx, float out_xyz[3]) const {
    const float* m = &chain_mats[static_cast<size_t>(flat_idx) * 16u];
    out_xyz[0] = m[3];
    out_xyz[1] = m[7];
    out_xyz[2] = m[11];
}

}  // namespace tu2
