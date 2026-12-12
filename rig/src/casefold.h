// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// Unicode 15.1.0 CaseFolding.txt 的 C + S（Common + Simple）单标量折叠（步骤 2）。
// 不含 F / T 状态；不做规范化。表由 tools/gen_casefold_cs.py 生成（casefold_cs_table.inc，升序）。
#pragma once
#include <cstddef>
#include <cstdint>

namespace miyura_rig {

// 折叠一个 Unicode 标量值：表内有映射则返回目标，否则原样返回。二分查找 O(log n)。
uint32_t case_fold_cs(uint32_t cp);

// 表条目数（测试用）
size_t case_fold_cs_entry_count();

}  // namespace miyura_rig
