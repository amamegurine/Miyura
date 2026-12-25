// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_atomic.h"

#include <cstring>

namespace miyura {

namespace {

inline bool fin(float x) {
    uint32_t b;
    std::memcpy(&b, &x, 4);
    return (b & 0x7F800000u) != 0x7F800000u;
}
bool all_fin(const float* f, size_t n) {
    uint32_t bad = 0u;  // branch-free accumulation; the scan always covers everything once
    for (size_t i = 0; i < n; ++i) {
        uint32_t b;
        std::memcpy(&b, &f[i], 4);
        bad |= static_cast<uint32_t>((b & 0x7F800000u) == 0x7F800000u);
    }
    return bad == 0u;
}
template <class T>
bool arr_fin(const T* p, size_t n) {
    static_assert(sizeof(T) % sizeof(float) == 0, "float aggregate");
    return n == 0u || all_fin(reinterpret_cast<const float*>(p), n * (sizeof(T) / sizeof(float)));
}

}  // namespace

void rollback_save(MiyuraInstance* inst) {
    const StateView S = make_state_view(inst->layout, inst->block);
    std::memcpy(inst->rollback, inst->block, inst->layout.persistent_bytes);
    MiyuraFrameStats* dst = reinterpret_cast<MiyuraFrameStats*>(inst->rollback + inst->rollback_stats_off);
    const Model& m = inst->model;
    std::memcpy(dst, S.agg_stats, sizeof(MiyuraFrameStats));
    if (m.chain_count) std::memcpy(dst + 1, S.chain_stats, m.chain_count * sizeof(MiyuraFrameStats));
    if (m.sheet_count) std::memcpy(dst + 1 + m.chain_count, S.sheet_stats, m.sheet_count * sizeof(MiyuraFrameStats));
    // the H-class extension state is rolled back with the base state (S is cleared at every return anyway)
    ExtRuntime& rt = inst->ext;
    if (!rt.hist.empty()) std::memcpy(rt.hist_rollback.data(), rt.hist.data(), rt.hist.size() * sizeof(uint32_t));
    if (!rt.stats.empty()) std::memcpy(rt.stats_rollback.data(), rt.stats.data(), rt.stats.size() * sizeof(ExtStats));
}

void rollback_restore(MiyuraInstance* inst) {
    const StateView S = make_state_view(inst->layout, inst->block);
    std::memcpy(inst->block, inst->rollback, inst->layout.persistent_bytes);
    const MiyuraFrameStats* src = reinterpret_cast<const MiyuraFrameStats*>(inst->rollback + inst->rollback_stats_off);
    const Model& m = inst->model;
    std::memcpy(S.agg_stats, src, sizeof(MiyuraFrameStats));
    if (m.chain_count) std::memcpy(S.chain_stats, src + 1, m.chain_count * sizeof(MiyuraFrameStats));
    if (m.sheet_count) std::memcpy(S.sheet_stats, src + 1 + m.chain_count, m.sheet_count * sizeof(MiyuraFrameStats));
    ExtRuntime& rt = inst->ext;
    if (!rt.hist.empty()) std::memcpy(rt.hist.data(), rt.hist_rollback.data(), rt.hist.size() * sizeof(uint32_t));
    if (!rt.stats.empty()) std::memcpy(rt.stats.data(), rt.stats_rollback.data(), rt.stats.size() * sizeof(ExtStats));
}

void ext_scratch_clear(MiyuraInstance* inst) {
    ExtRuntime& rt = inst->ext;
    if (!rt.scratch.empty()) std::memset(rt.scratch.data(), 0, rt.scratch.size() * sizeof(uint32_t));
}

void ext_hist_reset(MiyuraInstance* inst) {
    ExtRuntime& rt = inst->ext;
    if (rt.hist.empty()) return;
    std::memset(rt.hist.data(), 0, rt.hist.size() * sizeof(uint32_t));
    for (const ExtSlot& s : rt.slots) {
        if (s.d->state_class == MIYURA_EXT_STATE_HISTORY && s.d->state_init) {
            s.d->state_init(inst->model, rt.param_ptr(s), rt.state_ptr(s), s.state_bytes);
        }
    }
}

bool ext_hist_finite(const MiyuraInstance* inst) {
    const ExtRuntime& rt = inst->ext;
    bool ok = true;
    for (const ExtSlot& s : rt.slots) {
        if (s.d->state_class != MIYURA_EXT_STATE_HISTORY || !s.d->state_finite) continue;
        const uint8_t* st = reinterpret_cast<const uint8_t*>(rt.hist.data()) + s.state_off;
        ok = s.d->state_finite(st, s.state_bytes) && ok;
    }
    return ok;
}

float* normals_scratch(MiyuraInstance* inst) {
    return reinterpret_cast<float*>(inst->rollback + inst->rollback_normals_off);
}

bool candidate_finite(const MiyuraInstance* inst, const StateView& S, const float* normals, bool normals_written) {
    const Model& m = inst->model;
    const size_t N = m.total_chain_nodes, R = m.root_slot_count, C = m.collider_count;
    bool ok = fin(S.hdr->accumulator_sec) && fin(S.hdr->dt_dropped_total_sec);
    ok = arr_fin(S.p, N) && ok;
    ok = arr_fin(S.p_prev, N) && ok;
    ok = arr_fin(S.v, N) && ok;
    ok = arr_fin(S.prev_seg_dir, N) && ok;
    ok = arr_fin(S.mat_out, N) && ok;
    ok = arr_fin(S.prev_root, R) && ok;
    ok = arr_fin(S.coll_prev_a, C) && ok;
    ok = arr_fin(S.coll_prev_b, C) && ok;
    ok = arr_fin(S.coll_prev_m, C) && ok;
    if (m.sheet_count > 0u) {
        ok = arr_fin(S.sheet_p, m.total_sheet_particles) && ok;
        ok = arr_fin(S.sheet_p_prev, m.total_sheet_particles) && ok;
        ok = arr_fin(S.sheet_bone_mat_out, m.total_sheet_bones) && ok;
    }
    if (normals_written) ok = all_fin(normals, static_cast<size_t>(m.total_surface_mesh_particles) * 3u) && ok;
    if (!inst->ext.hist.empty()) ok = ext_hist_finite(inst) && ok;
    return ok;
}

}  // namespace miyura
