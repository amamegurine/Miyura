// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_instance.h"

namespace miyura {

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

void stats_begin(MiyuraInstance* inst, uint32_t source);
void stats_commit(MiyuraInstance* inst, uint32_t internal_steps, uint64_t completed_steps);
void stats_reset_committed(MiyuraInstance* inst, uint32_t source, uint64_t completed_steps);
inline void stats_time_drop(MiyuraInstance* inst, float e, uint32_t mask) {
    inst->stats_candidate.time_dropped = e;
    inst->stats_candidate.time_drop_mask = mask;
}
void stats_write(const MiyuraInstance* inst, int32_t chain_index, MiyuraFrameStats* out);

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
namespace testing {
void preset_stats(MiyuraInstance* inst, uint32_t chain, StatId id, uint32_t value);
void preset_time_dropped_total(MiyuraInstance* inst, float total);
}
#endif

}
