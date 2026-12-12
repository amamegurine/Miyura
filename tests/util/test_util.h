// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 测试用的模型 / 帧 / 输出构造工具。只经由公开 C ABI 使用核心。
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "miyura/miyura.h"

namespace tu {

MiyuraMat4x4 mat_identity();
MiyuraMat4x4 mat_translate(float x, float y, float z);
// 绕 Z 轴旋转 angle（弧度）并平移；三角函数在测试侧用 double 计算后舍入，只作输入数据
MiyuraMat4x4 mat_rot_z(double angle, float tx, float ty, float tz);

MiyuraNodeDesc default_node(float rest_length);
MiyuraChainDesc default_chain(uint32_t node_count);

// 持有全部存储的模型
struct Model {
    std::vector<MiyuraChainDesc> chains;
    std::vector<std::vector<MiyuraNodeDesc>> nodes;
    std::vector<std::vector<MiyuraStaticCollider>> prim, sec;
    std::vector<std::vector<std::vector<MiyuraCompanionRef>>> comps;  // [chain][node]
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};

    // 追加一条链（节点按 rest_length 均分），返回链号
    uint32_t add_chain(uint32_t node_count, float rest_length);
    void finalize();  // 重新挂接全部指针（修改向量后必须调用）
};

// 单链悬垂模型：外部父链、单链顺序管线、MANUAL_ONLY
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
// 与模型匹配的合法帧（父变换为单位阵、地面远低于场景）
Frame make_frame(const Model& m, uint64_t frame_index, float dt);

struct Output {
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, tu, ts;
    MiyuraFrameOutput out{};
    Output(uint32_t nodes, uint32_t terminals);
    void fill(uint8_t byte);  // 预置哨兵字节
    std::vector<uint8_t> bytes() const;
};

}  // namespace tu
