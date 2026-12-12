// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧统计记录的生命周期与读出。全部在实例预留内存内，零堆分配。
#include "core/myr_stats.h"

#include <cmath>
#include <cstring>

namespace miyura {

void stats_begin(MiyuraInstance* inst, uint32_t source) {
    const uint32_t M = inst->model.M;
    StatsRecord& c = inst->stats_candidate;
    std::memset(c.chains, 0, sizeof(ChainStats) * M);
    c.source = source;
    c.internal_steps = 0;
    c.completed_steps_at_record = 0;
    c.time_dropped = 0.0f;
    c.time_drop_mask = 0;
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    if (inst->test_stats_seed_valid) {
        std::memcpy(c.chains, inst->test_stats_seed, sizeof(ChainStats) * M);
        inst->test_stats_seed_valid = 0;
    }
#endif
}

void stats_commit(MiyuraInstance* inst, uint32_t internal_steps, uint64_t completed_steps) {
    const uint32_t M = inst->model.M;
    StatsRecord& c = inst->stats_candidate;
    c.internal_steps = internal_steps;
    c.completed_steps_at_record = completed_steps;
    StatsRecord& r = inst->stats;
    r.source = c.source;
    r.internal_steps = c.internal_steps;
    r.completed_steps_at_record = c.completed_steps_at_record;
    std::memcpy(r.chains, c.chains, sizeof(ChainStats) * M);
    r.time_dropped = c.time_dropped;
    r.time_drop_mask = c.time_drop_mask;
    // 成功提交时累加本次丢弃量
    const float e = c.time_dropped;
    if (e > 0.0f) {
        const float t = inst->time_dropped_total;
        const float s = t + e;
        uint32_t sb, tb;
        std::memcpy(&sb, &s, 4);
        std::memcpy(&tb, &t, 4);
        if (std::isinf(s)) {
            inst->time_dropped_total = 3.40282347e38f;  // 0x7f7fffff
            inst->time_drop_total_sat = 1;
        } else if (sb == tb) {
            inst->time_drop_total_sat = 1;  // 被舍入吸收，累计值不再增长
        } else {
            inst->time_dropped_total = s;
        }
    }
}

void stats_reset_committed(MiyuraInstance* inst, uint32_t source, uint64_t completed_steps) {
    StatsRecord& r = inst->stats;
    std::memset(r.chains, 0, sizeof(ChainStats) * inst->model.M);
    r.source = source;
    r.internal_steps = 0;
    r.completed_steps_at_record = completed_steps;
    r.time_dropped = 0.0f;
    r.time_drop_mask = 0;
    // 创建、load_state 成功、warmup 成功时累计值与位 22 一并归零
    inst->time_dropped_total = 0.0f;
    inst->time_drop_total_sat = 0;
}

void stats_write(const MiyuraInstance* inst, int32_t chain_index, MiyuraFrameStats* out) {
    const StatsRecord& r = inst->stats;
    uint32_t v[ST_COUNT];
    uint32_t mask = 0;
    if (chain_index >= 0) {
        const ChainStats& c = r.chains[chain_index];
        for (uint32_t i = 0; i < ST_COUNT; ++i) v[i] = c.v[i];
        mask = c.saturation_mask;
    } else {
        // 汇总按各链真实值之和（64 位）计算后再饱和；任一链已饱和则汇总亦饱和
        for (uint32_t i = 0; i < ST_COUNT; ++i) {
            uint64_t sum = 0;
            for (uint32_t c = 0; c < inst->model.M; ++c) {
                sum += r.chains[c].v[i];
                mask |= (r.chains[c].saturation_mask & (1u << i));
            }
            if (sum > 0xFFFFFFFFull) {
                v[i] = 0xFFFFFFFFu;
                mask |= (1u << i);
            } else {
                v[i] = static_cast<uint32_t>(sum);
            }
        }
    }
    // 残差记录先于写出求值：汇总的位 9..21 按各链计数之和判定，与 struct_size 无关
    // 残差记录（第 3 项汇总：最大值取各链最大、worst_writer 取达到汇总最大值的链（同值取链下标最小）、
    // 计数按各链未饱和真实值之和再饱和、residual_mask 按位或）
    uint32_t rmask = 0, conflict = 0;
    float mx[DIAG_SLOTS] = {};
    uint32_t vc[DIAG_SLOTS] = {};
    uint8_t ww[DIAG_SLOTS] = {};
    uint32_t dsat = 0;  // 位 9..21
    if (chain_index >= 0) {
        const ChainStats& c = r.chains[chain_index];
        rmask = c.residual_mask;
        conflict = c.conflict_count;
        for (uint32_t f = 0; f < DIAG_SLOTS; ++f) {
            mx[f] = c.max_residual[f];
            vc[f] = c.viol_count[f];
            ww[f] = c.worst_writer[f];
        }
    } else {
        uint64_t csum = 0;
        uint64_t vsum[DIAG_SLOTS] = {};
        bool have[DIAG_SLOTS] = {};
        for (uint32_t ci = 0; ci < inst->model.M; ++ci) {
            const ChainStats& c = r.chains[ci];
            rmask |= c.residual_mask;
            csum += c.conflict_count;
            dsat |= (c.saturation_mask & 0x003FFE00u);
            for (uint32_t f = 0; f < DIAG_SLOTS; ++f) {
                vsum[f] += c.viol_count[f];
                if (!(c.residual_mask & (1u << f))) continue;
                if (!have[f] || c.max_residual[f] > mx[f]) {
                    mx[f] = c.max_residual[f];
                    ww[f] = c.worst_writer[f];
                    have[f] = true;
                }
            }
        }
        if (csum > 0xFFFFFFFFull) {
            conflict = 0xFFFFFFFFu;
            dsat |= (1u << 21);
        } else {
            conflict = static_cast<uint32_t>(csum);
        }
        for (uint32_t f = 0; f < DIAG_SLOTS; ++f) {
            if (vsum[f] > 0xFFFFFFFFull) {
                vc[f] = 0xFFFFFFFFu;
                dsat |= (1u << (9u + f));
            } else {
                vc[f] = static_cast<uint32_t>(vsum[f]);
            }
        }
    }
    out->chain_index = chain_index;
    out->source = r.source;
    out->internal_steps = r.internal_steps;
    out->completed_steps_at_record = r.completed_steps_at_record;
    // 位 22 为实例级量，随每份记录写出（单链 / 汇总、各档 struct_size 相同）
    const uint32_t tsat = inst->time_drop_total_sat ? (1u << SAT_BIT_TIME_DROP_TOTAL) : 0u;
    mask |= tsat | dsat;
    out->saturation_mask = mask;
    out->reserved0 = 0;
    out->point_hits_dynamic = v[ST_POINT_DYNAMIC];
    out->point_hits_primary = v[ST_POINT_PRIMARY];
    out->point_hits_secondary = v[ST_POINT_SECONDARY];
    out->segment_hits_primary = v[ST_SEGMENT_PRIMARY];
    out->segment_hits_secondary = v[ST_SEGMENT_SECONDARY];
    out->target_repel_nodes = v[ST_TARGET_REPEL];
    out->ground_projection_hits = v[ST_GROUND_PROJ];
    out->hinge_clamps = v[ST_HINGE_CLAMP];
    out->speed_cap_hits = v[ST_SPEED_CAP];
    out->reserved1 = 0;
    if (out->struct_size < 192u) return;  // 72 <= struct_size < 192 时其后字节原样保留
    out->residual_mask = rmask;
    out->conflict_count = conflict;
    for (uint32_t f = 0; f < DIAG_SLOTS; ++f) {
        out->max_residual[f] = mx[f];
        out->viol_count[f] = vc[f];
        out->worst_writer[f] = ww[f];
    }
    out->reserved2 = 0;
    if (out->struct_size < 208u) return;  // 192 <= struct_size < 208 时只写前 192 字节
    out->time_dropped_ref_frames = r.time_dropped;
    out->time_drop_mask = r.time_drop_mask;
    out->time_dropped_total_ref_frames = inst->time_dropped_total;
    out->reserved3 = 0;
}

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
namespace testing {
void preset_stats(MiyuraInstance* inst, uint32_t chain, StatId id, uint32_t value) {
    if (!inst->test_stats_seed_valid) {
        std::memset(inst->test_stats_seed, 0, sizeof(ChainStats) * inst->model.M);
        inst->test_stats_seed_valid = 1;
    }
    inst->test_stats_seed[chain].v[id] = value;
}
void preset_time_dropped_total(MiyuraInstance* inst, float total) { inst->time_dropped_total = total; }
}  // namespace testing
#endif

}  // namespace miyura
