// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <atomic>
#include <cstdint>

#include "core/myr_diag.h"
#include "core/myr_ext.h"
#include "core/myr_model.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

enum StatId : uint32_t {
    ST_POINT_DYNAMIC = 0, ST_POINT_PRIMARY, ST_POINT_SECONDARY, ST_SEGMENT_PRIMARY, ST_SEGMENT_SECONDARY,
    ST_TARGET_REPEL, ST_GROUND_PROJ, ST_HINGE_CLAMP, ST_SPEED_CAP, ST_COUNT
};
constexpr uint32_t DIAG_FAMILIES = 9;
constexpr uint32_t DIAG_SLOTS = 12;
struct ChainStats {
    uint32_t v[ST_COUNT];
    uint32_t saturation_mask;
    uint32_t residual_mask;
    uint32_t conflict_count;
    float max_residual[DIAG_SLOTS];
    uint32_t viol_count[DIAG_SLOTS];
    uint8_t worst_writer[DIAG_SLOTS];
};

struct DiagTrack {
    uint32_t flags;
    uint8_t on;
    V3* snap;
    uint8_t* writer;
    float* ldes;
    float* hexc;
    uint8_t* jw_ran;
    uint8_t* reset_done;
    M4* root_basis;
    M4* mat_frozen;
};
struct StatsRecord {
    uint32_t source;
    uint32_t internal_steps;
    uint64_t completed_steps_at_record;
    ChainStats* chains;
    float time_dropped;
    uint32_t time_drop_mask;
};
constexpr uint32_t SAT_BIT_TIME_DROP_TOTAL = 22;

struct DigestCache {
    uint8_t model_digest[32];
    uint8_t config_ext_digest[32];
    uint8_t topology_digest[32];
    uint8_t config_topology_digest[32];
    uint8_t params_digest[32];
};

enum ChainFlag : uint32_t {
    CF_PENDING_ADVANCE = 0,
    CF_DONE = 1,
    CF_RESET_REQ = 2,
    CF_RESET_DONE = 3,
    CF_MOVE_CANCEL_DONE = 4,
    CF_COUNT = 8,
};

constexpr uint32_t CACHE_FLOATS = 24;

struct StateLayout {
    uint32_t completed_steps;
    uint32_t deferred_warmup;
    uint32_t has_interp;
    uint32_t has_prev_ext;
    uint32_t model_digest;
    uint32_t config_digest;
    uint32_t chain_flags;
    uint32_t cache_valid;
    uint32_t cache_type;
    uint32_t float_begin;
    uint32_t accumulator;
    uint32_t prev_ext;
    uint32_t snap_pos;
    uint32_t snap_mu;
    uint32_t snap_ms;
    uint32_t snap_tu;
    uint32_t snap_ts;
    uint32_t m_prev;
    uint32_t warm_dt;
    uint32_t mc_override;
    uint32_t p;
    uint32_t p_prev;
    uint32_t v;
    uint32_t hit_count;
    uint32_t friction;
    uint32_t p_rst;
    uint32_t v_rst;
    uint32_t f_ext;
    uint32_t mat_u;
    uint32_t mat_s;
    uint32_t term_u;
    uint32_t term_s;
    uint32_t cache;
    uint32_t float_end;
};

StateLayout make_state_layout(const ModelCounts& c);

struct StateView {
    uint8_t* base;
    uint64_t* completed_steps;
    int32_t* deferred_warmup;
    uint8_t* has_interp;
    uint8_t* has_prev_ext;
    uint8_t* model_digest;
    uint8_t* config_digest;
    uint8_t* chain_flags;
    uint32_t* cache_valid;
    uint32_t* cache_type;
    float* accumulator;
    M4* prev_ext;
    V3* snap_pos;
    M4* snap_mu;
    M4* snap_ms;
    M4* snap_tu;
    M4* snap_ts;
    M4* m_prev;
    float* warm_dt;
    float* mc_override;
    V3* p;
    V3* p_prev;
    V3* v;
    float* hit_count;
    float* friction;
    V3* p_rst;
    V3* v_rst;
    V3* f_ext;
    M4* mat_u;
    M4* mat_s;
    M4* term_u;
    M4* term_s;
    float* cache;

    uint8_t& flag(uint32_t chain, ChainFlag f) const { return chain_flags[chain * CF_COUNT + f]; }
};

StateView make_state_view(const StateLayout& L, uint8_t* base);

}

struct MiyuraInstance {
    std::atomic<uint32_t> guard;
    uint32_t alloc_bytes;
    uint32_t run_mode;
    uint32_t profile_version;
    MiyuraTimeAdapterConfig ta;
    miyura::Model model;
    miyura::StateLayout layout;
    uint32_t state_bytes;
    uint8_t* state;
    uint8_t* candidate;
    const MiyuraBoneTransform** bone_slots;
    uint8_t* bone_seen;

    miyura::ext::ExtTable ext;
    miyura::StatsRecord stats;
    miyura::StatsRecord stats_candidate;
    float time_dropped_total;
    uint32_t time_drop_total_sat;
    miyura::DiagTrack dtrack;
    miyura::Model model_staging;
    miyura::DigestCache digests;
    uint8_t* topo_scratch;
    uint32_t topo_half;
    const MiyuraExtensionFrameBlock** frame_blocks_by_slot;
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    MiyuraErrorDetail* test_frame_error_sink;
    miyura::ext::ExtTrace* test_ext_trace;
    miyura::ChainStats* test_stats_seed;
    uint32_t test_stats_seed_valid;
#endif
};

namespace miyura {

MiyuraInstance* instance_create(const MiyuraInstanceConfig* cfg, const ModelCounts& counts);
void instance_destroy(MiyuraInstance* inst);

void state_init(MiyuraInstance* inst, uint8_t* state);

inline bool guard_acquire(const MiyuraInstance* inst) {
    uint32_t expected = 0;
    return const_cast<MiyuraInstance*>(inst)->guard.compare_exchange_strong(expected, 1u, std::memory_order_acquire);
}
inline void guard_release(const MiyuraInstance* inst) {
    const_cast<MiyuraInstance*>(inst)->guard.store(0u, std::memory_order_release);
}
struct GuardScope {
    const MiyuraInstance* inst;
    bool held;
    explicit GuardScope(const MiyuraInstance* i) : inst(i), held(guard_acquire(i)) {}
    ~GuardScope() { if (held) guard_release(inst); }
    GuardScope(const GuardScope&) = delete;
    GuardScope& operator=(const GuardScope&) = delete;
};

bool state_all_finite(const MiyuraInstance* inst, const uint8_t* state);

MiyuraStatus test_inject_node_state(MiyuraInstance* inst, uint32_t chain, uint32_t node, V3 p, V3 p_prev, V3 v);

}
