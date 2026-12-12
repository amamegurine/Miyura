// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 帧统计的内部接口。
// 计数写入“候选记录”（实例内存），随状态块一起提交；回滚时丢弃。计数绝不影响物理输出与状态块。
#pragma once

#include <cstdint>

#include "core/myr_instance.h"

namespace miyura {

// 把 n 次事件计入链 chain 的第 id 项：以 64 位求和，超过 UINT32_MAX 时写 UINT32_MAX 并置饱和位。
// arr 为空（预热轮、非记录调用）时零操作。
inline void stat_add(ChainStats* arr, uint32_t chain, StatId id, uint32_t n) {
    if (arr == nullptr || n == 0) return;
    ChainStats& c = arr[chain];
    const uint64_t t = static_cast<uint64_t>(c.v[id]) + static_cast<uint64_t>(n);
    if (t > 0xFFFFFFFFull) {
        c.v[id] = 0xFFFFFFFFu;
        c.saturation_mask |= (1u << id);
    } else {
        c.v[id] = static_cast<uint32_t>(t);
    }
}

// 记录更新调用开始：把候选记录清零并置来源码（测试构建下若有预置则先装入预置值）
void stats_begin(MiyuraInstance* inst, uint32_t source);
// 记录更新调用在提交点：以候选记录整体替换已提交记录
void stats_commit(MiyuraInstance* inst, uint32_t internal_steps, uint64_t completed_steps);
// 创建 / load_state：直接把已提交记录置为“来源 source、全零、completed_steps_at_record”
void stats_reset_committed(MiyuraInstance* inst, uint32_t source, uint64_t completed_steps);
// 在候选记录上登记本次调用的丢弃量 e 与类别位（仅 miyura_advance_time）
inline void stats_time_drop(MiyuraInstance* inst, float e, uint32_t mask) {
    inst->stats_candidate.time_dropped = e;
    inst->stats_candidate.time_drop_mask = mask;
}
// miyura_read_frame_stats 的写出部分（入参已校验）
void stats_write(const MiyuraInstance* inst, int32_t chain_index, MiyuraFrameStats* out);

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
namespace testing {
// 计数累积器预置钩子。下一次记录更新调用开始时，链 chain 的第 id 项以 value 起算。
// 不导出、不进公开构建。
void preset_stats(MiyuraInstance* inst, uint32_t chain, StatId id, uint32_t value);
// 验收 7：白盒设置累计丢弃量（饱和标志不变）
void preset_time_dropped_total(MiyuraInstance* inst, float total);
}  // namespace testing
#endif

}  // namespace miyura
