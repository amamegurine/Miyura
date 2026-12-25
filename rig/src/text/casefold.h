// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstddef>
#include <cstdint>

namespace miyura_rig {

// 折叠一个 Unicode 标量值：表内有映射则返回目标，否则原样返回。二分查找 O(log n)。
uint32_t case_fold_cs(uint32_t cp);

// 表条目数（测试用）
size_t case_fold_cs_entry_count();

}  // namespace miyura_rig
