// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C3（PASSIVE_STIFF）建链期稳定域筛查与钳位（见 miyura_rig.h 的 MiyuraRigC3ScreenEntry）。
// 单段闭环（静止根、单游离点、无外力）：D = w - (w-1)*eta；k = clamp(K_i/D, 0, 1)；d = ((1-r_wet)*F_i + F_i)/D；B = (1-k)(1-d)；
// J = [[1-h*k, h*B], [-k, B]]（det J = B，tr J = 1 - h*k + B）；稳定域 |B| < 1、0 < h*k < 2(1+B)，余量 0.02。
// 多段链无反向反馈时为块下三角，逐节点用本节点的对角块筛查。F_i = clamp((1-r_air)*s_d, 0, 1)、K_i = k_stiff*s_k 取 X1 作用之后的值。
// 钳位只改 X1 逐节点倍乘（s_d 压低阻尼、s_k 降低刚度），不改任何核心参数；全部 binary32，无超越函数。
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
