// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "rigext.h"
#include "rigmodel.h"

namespace miyura_rig {

// 在 build_model 里、扩展启用集合推导之前调用（此时 m 的链 / 节点参数与 ec 的预设、静止信息均已就绪）。
// 结果写入 m.c3 与计数；非 report_only 时把钳位写入 ec.x1_override。
// 判定余量 0.02；钳位目标余量 0.20（c3_screen.cpp 的 kClampMargin）。k == 0 的节点（k0 路径）只检 NEG_B、只压 s_d，同样按 0.20 钳位。
void c3_screen(BuiltModel& m, ExtBuildCtx& ec, float h_screen, bool report_only);

// 筛查步长归一：struct_size 不含该字段、为 0、非有限或非正时取 1.0
float c3_sanitize_h(float h);

}  // namespace miyura_rig
