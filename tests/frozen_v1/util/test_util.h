// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "miyura/miyura.h"

namespace tu {

MiyuraMat4x4 mat_identity();
MiyuraMat4x4 mat_translate(float x, float y, float z);
MiyuraMat4x4 mat_rot_z(double angle, float tx, float ty, float tz);

MiyuraNodeDesc default_node(float rest_length);
MiyuraChainDesc default_chain(uint32_t node_count);

struct Model {
    std::vector<MiyuraChainDesc> chains;
    std::vector<std::vector<MiyuraNodeDesc>> nodes;
    std::vector<std::vector<MiyuraStaticCollider>> prim, sec;
    std::vector<std::vector<std::vector<MiyuraCompanionRef>>> comps;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};

    uint32_t add_chain(uint32_t node_count, float rest_length);
    void finalize();
};

Model hanging_chain(uint32_t node_count, float rest_length);

uint32_t total_nodes(const Model& m);
uint32_t total_terminals(const Model& m);
uint32_t external_count(const Model& m);

struct Frame {
    std::vector<MiyuraMat4x4> parents;
    std::vector<MiyuraChainFrameControl> ctl;
    std::vector<MiyuraBoneTransform> bones;
    std::vector<MiyuraDynamicCollider> dyn;
    std::vector<std::vector<MiyuraResetPose>> poses;
    std::vector<std::vector<MiyuraVec3>> forces;
    MiyuraFrameInput in{};
    void finalize();
};
MiyuraChainFrameControl default_control();
Frame make_frame(const Model& m, uint64_t frame_index, float dt);

struct Output {
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, tu, ts;
    MiyuraFrameOutput out{};
    Output(uint32_t nodes, uint32_t terminals);
    void fill(uint8_t byte);
    std::vector<uint8_t> bytes() const;
};

}
