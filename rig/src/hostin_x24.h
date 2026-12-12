// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X2 连接声明与 X4 扩展碰撞原语的宿主输入存储（挂在 ModelState::hostin_x24 上的不透明对象）。
// 写入采用复制后替换（调用方持有的旧对象不被原地修改）。
#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "rigmodel.h"

namespace miyura_rig {

struct X2LinkIn {
    uint32_t chain_a = 0, chain_b = 0, first_depth = 1, pair_count = 1;  // 发现序链号，已归一化 a < b
    float stiffness = 0.0f, max_stretch_ratio = 1.0f;
};

struct X4PrimIn {
    uint32_t kind = 0, bone_a = kNoBone, bone_b = kNoBone, group = MIYURA_RIG_GROUP_UNSPECIFIED, mask = 0, flags = 0;
    float radius_a = 0.0f, radius_b = 0.0f;
    float a[3] = {}, b[3] = {};   // 权威空间（骨骼绑定为所附骨局部量）
    // 来源：宿主下发 / 网格拟合渐细胶囊（TAPERED_LIMBS）/ 自动内含形状（auto_x4_containment，只给 owner_root 为根骨的链）。
    // 非宿主来源在 set_x4_prims 整体替换时保留（排在宿主原语之后）。
    uint32_t origin = 0, owner_root = kNoBone;
};
constexpr uint32_t kX4OriginHost = 0, kX4OriginMeshFit = 1, kX4OriginContainment = 2;

struct HostInX24 {
    std::vector<X2LinkIn> links;  // 按 (a, b, first_depth) 稳定升序
    std::vector<X4PrimIn> prims;
};

inline const HostInX24* hostin_x24_get(const ModelState& st) { return static_cast<const HostInX24*>(st.hostin_x24.get()); }
inline std::shared_ptr<HostInX24> hostin_x24_edit(const ModelState& st) {
    const HostInX24* old = hostin_x24_get(st);
    return old ? std::make_shared<HostInX24>(*old) : std::make_shared<HostInX24>();
}

// 某条链（发现序）选中的 X4 原语下标（升序，不截断）
void x4_select_for_chain(const ModelState& st, uint32_t src_chain, std::vector<uint32_t>& out);

// 在模型默认构建的节点数下，链的节点数
uint32_t x24_chain_node_count(const ModelState& st, uint32_t src_chain, bool terminal_mode);

}  // namespace miyura_rig
