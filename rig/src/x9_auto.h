// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <string>

#include "rigmodel.h"

namespace miyura_rig {

// 24 位分组掩码：bit16 = 头发，bit17 = 裙，bit18 = 飘带
constexpr uint32_t kX9BitHair = 1u << 16, kX9BitSkirt = 1u << 17, kX9BitRibbon = 1u << 18;

enum X9Cat : uint8_t { X9_NONE = 0, X9_HAIR = 1, X9_SKIRT = 2, X9_RIBBON = 3 };
X9Cat x9_category(const std::string& preset_name, uint32_t node_count);

// 在 build_model 里、扩展启用集合推导之前调用。m 提供节点半径与 collision_mode；ec.chains 已填好。
// 骨段对数超上限整体跳过时置 m.x9_skipped_pair_limit；st.x9_lock 非空时沿用上次构建的链级掩码与 first_depth（只重算倍率）。
// pmx_strict_mask = false（默认）：对闭合裙环自动补齐外层发/丝带 <-> 裙摆互撞（由 内层门禁排除内衬）；true：严格尊重 PMX 禁撞掩码。
void x9_auto_configure(const ModelState& st, BuiltModel& m, ExtBuildCtx& ec, bool pmx_strict_mask = false, uint32_t build_flags = 0u);
// 从已构建模型的 X9 参数块取出每条链的掩码与 first_depth（热更新重新派生前调用）；无 X9 块 = 空。
X9Lock x9_capture_lock(const BuiltModel& m);

}  // namespace miyura_rig
