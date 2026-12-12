// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// Unicode 简单大小写折叠的实现（接口与数据来源见 casefold.h，折叠表见 casefold_cs_table.inc）。
#include "casefold.h"

#include <cstdint>

namespace miyura_rig {

namespace {
#include "casefold_cs_table.inc"
}  // namespace

uint32_t case_fold_cs(uint32_t cp) {
    size_t lo = 0, hi = kCaseFoldCSCount;  // 在 [lo, hi) 内查找
    while (lo < hi) {
        size_t mid = lo + (hi - lo) / 2;
        uint32_t k = kCaseFoldCS[mid][0];
        if (k == cp) return kCaseFoldCS[mid][1];
        if (k < cp) lo = mid + 1;
        else hi = mid;
    }
    return cp;
}

size_t case_fold_cs_entry_count() { return kCaseFoldCSCount; }

}  // namespace miyura_rig
