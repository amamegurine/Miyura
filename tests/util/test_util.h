// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "miyura/miyura.h"

namespace tu2 {

struct Mat4 {
    float m[16];
};

Mat4 mat_identity();
Mat4 mat_translate(float x, float y, float z);
Mat4 mat_rot_y(double angle_rad, float tx, float ty, float tz);
Mat4 mat_rot_z(double angle_rad, float tx, float ty, float tz);

MiyuraTimeConfig default_time_config();
MiyuraGroundPlane default_ground_disabled();
MiyuraChainNodeDesc default_node(float rest_x, float rest_y, float rest_z, float bone_len);
MiyuraChainDesc default_chain(uint32_t node_count);
MiyuraColliderDesc default_capsule_collider(int32_t transform_slot, uint32_t layer_mask,
                                            float ax, float ay, float az,
                                            float bx, float by, float bz, float radius);
MiyuraColliderDesc default_sphere_collider(int32_t transform_slot, uint32_t layer_mask,
                                           float cx, float cy, float cz, float radius);

struct ModelBuilder {
    std::vector<MiyuraChainDesc> chains;
    std::vector<std::vector<MiyuraChainNodeDesc>> nodes;
    std::vector<std::vector<MiyuraColliderOverride>> overrides;
    std::vector<MiyuraColliderDesc> colliders;
    MiyuraTimeConfig time_cfg{};
    MiyuraGroundPlane ground{};
    MiyuraModelDesc desc{};

    ModelBuilder();
    uint32_t add_hanging_chain(uint32_t node_count, float seg_len, int32_t root_slot = 0);
    void finalize();
    uint32_t total_chain_nodes() const;
};

struct FrameBuilder {
    std::vector<Mat4> roots;
    std::vector<Mat4> coll_mats;
    std::vector<MiyuraPinTarget> pins;
    MiyuraWindFieldDesc wind{};
    bool has_wind = false;
    MiyuraGroundPlane ground_ovr{};
    bool has_ground_ovr = false;
    MiyuraFrameInput in{};

    FrameBuilder(uint32_t root_slots, uint32_t coll_slots, float dt = 1.0f / 60.0f);
    // finalize points `in` at this object's own members: a copy or move would leave them dangling.
    FrameBuilder(const FrameBuilder&) = delete;
    FrameBuilder& operator=(const FrameBuilder&) = delete;
    void finalize();
};

struct OutputBuffer {
    std::vector<float> chain_mats;  // [total_nodes * 16]
    MiyuraFrameOutput out{};

    explicit OutputBuffer(uint32_t chain_node_cap);
    OutputBuffer(const OutputBuffer&) = delete;  // `out` points into this object's buffer
    OutputBuffer& operator=(const OutputBuffer&) = delete;
    void node_pos(uint32_t flat_idx, float out_xyz[3]) const;
};

}  // namespace tu2
