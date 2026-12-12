// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_update_params 的核心：⑨(j) 拓扑一致性校验、HP 暂存构建、原子提交、摘要重算。
// 调用方（api.cpp）已完成 ① → ② → ③ → ⑤（守卫）→ ⑨(b)..(h) 并持有守卫；本函数只做 ⑨(j) 及其后的提交。
// 全程零堆分配。失败时实例（状态块、当前参数、摘要、帧统计）逐位不变。
#pragma once

#include "core/myr_diag.h"
#include "core/myr_instance.h"

namespace miyura {

MiyuraStatus update_params_apply(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg, Diag* dg);

}  // namespace miyura
