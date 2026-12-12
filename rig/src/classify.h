// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// [T2] 不依赖骨名的通用骨架分类与链预设几何分类（重构阶段 2）。
// 判据只用拓扑、静止几何、蒙皮权重；骨名只在“未识别出人形”的回退里作为通用物理命名提示。
#pragma once
#include <vector>

#include "rigmodel.h"

namespace miyura_rig {

constexpr uint32_t kDeadVerts = 3;    // 子树有效顶点数 < 此值 = 死枝（A2）；也是重合根挂点剥离的自身顶点上限
constexpr uint32_t kAnchorVerts = 5;  // 候选：自身有效顶点 < 5 且有 >= 2 个候选子骨的顶层骨 = 零权重挂点（A2）

// 由骨架 + 蒙皮算出每骨分类与体型参数。up = 权威空间的世界向上轴（宿主传入，NULL = +Y）。蒙皮为空或包围盒退化时返回 false（输出为空 = 未分类）。
bool classify_skeleton(const Skeleton& sk, const SkinData& skin, const RuleSet& rules, const double up[3], BoneClassification& bc,
                       BodyFrame& frame);

// 拓扑模式（非 PMX）且已交蒙皮、尚未分类时计算 st.bone_class / st.frame；返回分类是否有效。
bool ensure_classification(ModelState& st, const RuleSet& rules);

// 链的预设几何分类（bust / skirt / short_hair / long_hair / ponytail / accessory）。
// idx 为待分类的链下标，mode[k] 为 idx[k] 的命名状态：0 = 名字不命中（全部几何判定，找不到对应预设时用 def）；
// 1 = 名字命中泛指 hair（默认长发，几何细分短发 / 马尾）；2 = 名字命中饰品（几何上是长柔链才升级为长发）。
// mode 1 / 2 的链调用前须已写入名字给的 preset_index，几何不改判时保持不变。结果写入 chains[i].preset_index。
void classify_chain_presets(const Skeleton& sk, const BodyFrame* frame, const PresetSet& presets, int32_t def,
                            const std::vector<uint32_t>& idx, const std::vector<uint8_t>& mode, std::vector<ChainTopo>& chains);

}  // namespace miyura_rig
