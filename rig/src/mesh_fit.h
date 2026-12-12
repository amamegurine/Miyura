// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <vector>

#include "rigmodel.h"

namespace miyura_rig {

// 默认选项（与 miyura_rig_mesh_fit_options_default 一致）
MiyuraRigMeshFitOptions mesh_fit_default_options();

// 已校验的输入与选项 -> 待追加的原语（按骨骼下标升序）与结果。不修改 st。
// bc_override / frame_override 非空时代替 st.bone_class / st.frame 使用（用于 PMX 混合模式下按需局部骨架分类，不污染 st）。
// 返回 false 并填 err：只可能是 CODE_BAD_INDEX（weight_offsets 不单调）。
bool mesh_fit_run(const ModelState& st, const MiyuraRigMeshFitInput& in, const MiyuraRigMeshFitOptions& opt,
                  std::vector<Prim>& out_prims, MeshFitState& result, Error& err,
                  const BoneClassification* bc_override = nullptr, const BodyFrame* frame_override = nullptr,
                  std::vector<struct X4PrimIn>* out_tapered = nullptr);  // TAPERED_LIMBS 时收渐细胶囊（不进 out_prims）

// [T3] 次级链（非 PMX 刚体链）的节点碰撞半径：取该骨蒙皮截面半径（顶点到骨轴距离的中位数），截到 [0.008, 0.022] m，
// 写入 ChainTopo::node_radius。须在链发现、分组之后、构建之前调用（由 miyura_rig_fit_mesh_colliders 在拟合成功后调用）。
// 生效预设名为 long_hair / ponytail 的链改取最近秩 q75，截到 [0.008, 0.028] m（presets 用于按 preset_index 查名）。
void mesh_fit_chain_radii(ModelState& st, const PresetSet& presets, const MiyuraRigMeshFitInput& in);

// 蒙皮推导下摆延伸长度（ChainTopo::hem_ext）与节点椭圆截面（section_ax / az）；只在 mesh_fit_chain_radii 之后调用。
void mesh_fit_chain_extents(ModelState& st, const MiyuraRigMeshFitInput& in);

}  // namespace miyura_rig
