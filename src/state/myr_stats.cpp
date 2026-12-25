// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "state/myr_stats.h"

#include <cstring>

namespace miyura {

void reset_frame_stats(const Model& m, const StateView& S) {
    std::memset(S.agg_stats, 0, sizeof(MiyuraFrameStats));
    S.agg_stats->struct_size = sizeof(MiyuraFrameStats);
    S.agg_stats->body_index = -1;
    S.agg_stats->body_kind = MIYURA_BODY_KIND_ALL;
    S.agg_stats->active_chain_nodes = m.total_chain_nodes;
    S.agg_stats->active_sheet_particles = m.total_sheet_particles;
    S.agg_stats->active_colliders = m.collider_count;

    for (uint32_t c = 0; c < m.chain_count; ++c) {
        MiyuraFrameStats& cs = S.chain_stats[c];
        std::memset(&cs, 0, sizeof(MiyuraFrameStats));
        cs.struct_size = sizeof(MiyuraFrameStats);
        cs.body_index = static_cast<int32_t>(c);
        cs.body_kind = MIYURA_BODY_KIND_CHAIN;
        cs.active_chain_nodes = m.chains[c].node_count;
        cs.active_sheet_particles = 0u;
        cs.active_colliders = m.collider_count;
    }
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        MiyuraFrameStats& ss = S.sheet_stats[s];
        std::memset(&ss, 0, sizeof(MiyuraFrameStats));
        ss.struct_size = sizeof(MiyuraFrameStats);
        ss.body_index = static_cast<int32_t>(s);
        ss.body_kind = MIYURA_BODY_KIND_SHEET;
        ss.active_chain_nodes = 0u;
        ss.active_sheet_particles = m.sheets[s].particle_count;
        ss.active_colliders = m.collider_count;
    }
}

void finalize_frame_stats(const Model& m, const StateView& S,
                          uint32_t substeps, float dt_in, float dt_clamped, float dt_dropped,
                          bool hit_max_sub) {
    MiyuraFrameStats& agg = *S.agg_stats;
    agg.substeps_executed = substeps;
    agg.total_steps_completed = S.hdr->total_steps_completed;
    agg.dt_input_seconds = dt_in;
    agg.dt_clamped_seconds = dt_clamped;
    agg.dt_dropped_seconds = dt_dropped;
    agg.dt_dropped_total_seconds = S.hdr->dt_dropped_total_sec;
    if (dt_dropped > 0.0f) agg.saturation_mask |= MIYURA_SAT_DT_CLAMPED;
    if (hit_max_sub) agg.saturation_mask |= MIYURA_SAT_MAX_SUBSTEPS;

    for (uint32_t c = 0; c < m.chain_count; ++c) {
        MiyuraFrameStats& cs = S.chain_stats[c];
        cs.substeps_executed = substeps;
        cs.total_steps_completed = S.hdr->total_steps_completed;
        cs.dt_input_seconds = dt_in;
        cs.dt_clamped_seconds = dt_clamped;
        cs.dt_dropped_seconds = dt_dropped;
        cs.dt_dropped_total_seconds = S.hdr->dt_dropped_total_sec;
        if (dt_dropped > 0.0f) cs.saturation_mask |= MIYURA_SAT_DT_CLAMPED;
        if (hit_max_sub) cs.saturation_mask |= MIYURA_SAT_MAX_SUBSTEPS;

        agg.saturation_mask |= cs.saturation_mask;
        agg.residual_mask |= cs.residual_mask;
        agg.conflict_count += cs.conflict_count;
        for (int k = 0; k < 8; ++k) {
            agg.hit_counts[k] += cs.hit_counts[k];
            agg.viol_count[k] += cs.viol_count[k];
            if (cs.max_residual[k] > agg.max_residual[k]) {
                agg.max_residual[k] = cs.max_residual[k];
            }
        }
    }

    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        MiyuraFrameStats& ss = S.sheet_stats[s];
        ss.substeps_executed = substeps;
        ss.total_steps_completed = S.hdr->total_steps_completed;
        ss.dt_input_seconds = dt_in;
        ss.dt_clamped_seconds = dt_clamped;
        ss.dt_dropped_seconds = dt_dropped;
        ss.dt_dropped_total_seconds = S.hdr->dt_dropped_total_sec;
        if (dt_dropped > 0.0f) ss.saturation_mask |= MIYURA_SAT_DT_CLAMPED;
        if (hit_max_sub) ss.saturation_mask |= MIYURA_SAT_MAX_SUBSTEPS;

        agg.saturation_mask |= ss.saturation_mask;
        agg.residual_mask |= ss.residual_mask;
        agg.conflict_count += ss.conflict_count;
        for (int k = 0; k < 8; ++k) {
            agg.hit_counts[k] += ss.hit_counts[k];
            agg.viol_count[k] += ss.viol_count[k];
            if (ss.max_residual[k] > agg.max_residual[k]) {
                agg.max_residual[k] = ss.max_residual[k];
            }
        }
    }
}

MiyuraStatus read_stats(const MiyuraInstance* inst, uint32_t body_kind, int32_t body_index,
                        MiyuraFrameStats* out) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    if (out->struct_size != sizeof(MiyuraFrameStats)) return MIYURA_ERR_STRUCT_SIZE;

    const StateView S = make_state_view(inst->layout, inst->block);
    if (body_index == -1 || body_kind == MIYURA_BODY_KIND_ALL) {
        *out = *S.agg_stats;
        return MIYURA_OK;
    }
    if (body_kind == MIYURA_BODY_KIND_CHAIN) {
        if (body_index < 0 || static_cast<uint32_t>(body_index) >= inst->model.chain_count) {
            return MIYURA_ERR_INVALID_ARG;
        }
        *out = S.chain_stats[static_cast<uint32_t>(body_index)];
        return MIYURA_OK;
    }
    if (body_kind == MIYURA_BODY_KIND_SHEET) {
        if (body_index < 0 || static_cast<uint32_t>(body_index) >= inst->model.sheet_count) {
            return MIYURA_ERR_INVALID_ARG;
        }
        *out = S.sheet_stats[static_cast<uint32_t>(body_index)];
        return MIYURA_OK;
    }
    return MIYURA_ERR_INVALID_ARG;
}

}  // namespace miyura
