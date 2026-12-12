// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 物理刚体拓扑（PMX 模式）的内部数据与几何换算（挂在 ModelState::hostin_phys 上的不透明对象）。
// 只用几何与拓扑：链划分、碰撞滤波、静态碰撞原语、节点半径；不换算任何弹簧 / 阻尼 / 质量。
#pragma once
#include <cstdint>
#include <memory>
#include <utility>
#include <vector>

#include "rigmodel.h"

namespace miyura_rig {

struct PhysBodyIn {
    uint32_t bone = kNoBone, kind = 0, shape = 0, group = 0, mask = 0;
    float node_radius = -1.0f;  // 权威单位；< 0 = 无（取预设）。仅动态刚体有意义
};

struct HostInPhys {
    std::vector<PhysBodyIn> bodies;
    std::vector<std::pair<uint32_t, uint32_t>> joints;  // 刚体下标对
    uint32_t flags = 0, static_prims = 0, ignored = 0;
    CandidateSet cand;                  // 候选 = 动态刚体所附骨；组 / 掩码取该骨的代表刚体
    std::vector<uint8_t> link;          // 每骨：与父骨之间是否有关节相连（两端都是动态刚体）
    std::vector<int32_t> rep;           // 每骨：代表动态刚体（下标最小者），无则 -1
    std::vector<int32_t> anchor_of;     // 每骨：与其动态刚体有关节的静态刚体所附骨（刚体下标最小者），无则 -1
};

inline const HostInPhys* hostin_phys_get(const ModelState& st) { return static_cast<const HostInPhys*>(st.hostin_phys.get()); }

inline bool phys_is_dynamic(const PhysBodyIn& b) { return b.kind != 0 && b.bone != kNoBone; }

// 宿主世界变换 -> 所附骨静止矩阵局部的刚体中心 c 与三条单位轴 a[k]（刚体局部第 k 轴在骨局部的方向）。
// ref_bone_world 全零 = 同帧静止姿态；否则按给定骨当前世界矩阵换算（非静止姿态下局部几何不变）。
// 返回 CODE_NONE，或 CODE_BAD_MATRIX / CODE_NON_RIGID。world_matrix / ref_bone_world 按 conv.matrix_order 解析。
// arm_rest（ModelState::arm_rest_world，可空）非空且 ref_bone_world 全零时，参考骨世界矩阵 = arm_rest * rest
// （权威空间：arm_rest = [R 行主序 | t]）；为空时保持旧行为（rest 直接当作世界矩阵）。
uint32_t world_frame_to_bone_local(const HostConvention& conv, const float rest[16], const double world_matrix[16],
                                   const double ref_bone_world[16], double c[3], double a[3][3],
                                   const double* arm_rest = nullptr);

// 由 hostin 的候选 / 连通边发现链，并写入锚点、滤波标记与节点半径覆盖。
void phys_discover_chains(const ModelState& st, const RuleSet& rules, std::vector<ChainTopo>& out);

}  // namespace miyura_rig
