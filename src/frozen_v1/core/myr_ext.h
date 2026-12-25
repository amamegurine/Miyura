// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_diag.h"
#include "core/myr_model.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {

enum Point : uint32_t {
    PT_K2 = 0,
    PT_P1 = 1,
    PT_K1 = 2,
    PT_F1 = 3,
    PT_K3 = 4,
    PT_P2 = 5,
    PT_C_INLINE = 6,
    PT_D_INLINE = 7,
    PT_P3 = 8,
    PT_H1 = 9,
    PT_V1 = 10,
    PT_P4 = 11,
    PT_J1 = 12,
    PT_Z1 = 13,
    PT_H2 = 14,
    PT_Q1 = 15,
    PT_Q2 = 16,
    PT_COUNT = 17,
};
constexpr uint32_t PT_COUNT_V11 = 12;

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
struct ExtTraceEvent {
    uint32_t point;
    uint32_t chain;
    uint32_t ext_id;
    uint32_t node;
    uint32_t flags;
    uint32_t aux;
    uint32_t pos_first;
    uint32_t pos_count;
};
struct ExtTrace {
    ExtTraceEvent* events;
    uint32_t event_capacity;
    uint32_t event_count;
    float* pool;
    uint32_t pool_capacity;
    uint32_t pool_count;
    uint32_t overflow;
};
#endif

enum class Granularity : uint8_t { PerChain = 0, WholeInstance = 1 };
enum class StateClass : uint8_t { N = 0, S = 1, H = 2 };

struct HookCtx {
    MiyuraInstance* inst;
    uint8_t* state;
    uint32_t chain;
    const uint8_t* params;
    uint32_t params_bytes;
    uint8_t* ext_state;
    uint32_t ext_state_bytes;
    const MiyuraExtensionFrameBlock* frame_block;
    bool warmup_round;
    void* point_data;
    uint8_t* scratch;
};

struct ExtErr {
    MiyuraStatus status;
    uint32_t local_code;
    int32_t element_index;
    int32_t chain_index;
    int32_t node_index;
};

struct BoneUnion {
    static constexpr uint32_t kTable = 8192;
    uint32_t table[kTable];
    uint32_t count;
    void init() {
        for (uint32_t i = 0; i < kTable; ++i) table[i] = MIYURA_BONE_ID_NONE;
        count = 0;
    }
    bool add(uint32_t id) {
        if (id == MIYURA_BONE_ID_NONE) return true;
        uint32_t h = (id * 2654435761u) >> 19;
        while (true) {
            if (table[h] == MIYURA_BONE_ID_NONE) {
                table[h] = id;
                ++count;
                return count <= MIYURA_MAX_COLLISION_BONES;
            }
            if (table[h] == id) return true;
            h = (h + 1) & (kTable - 1);
        }
    }
};

struct ValidateCtx {
    BoneUnion* bones;
};

struct DiagView {
    const MiyuraInstance* inst;
    uint8_t* state;
    uint32_t chain;
    const uint8_t* params;
    uint32_t params_bytes;
    const uint8_t* ext_state;
    const MiyuraExtensionFrameBlock* frame_block;
    float dt_eff;
    const MiyuraChainFrameControl* control;
    const M4* root_basis;
    const M4* sec_frame;
    bool reset_done;
};

struct ExtDescriptor {
    uint32_t id;
    uint32_t version;
    uint32_t intro_minor;
    uint32_t profile_mask;
    StateClass state_class;
    uint32_t point_mask;
    uint32_t whole_instance_mask;
    uint32_t table_order[PT_COUNT];

    MiyuraStatus (*validate_params)(const MiyuraInstanceConfig* cfg, ValidateCtx* vctx,
                                    const uint8_t* params, uint32_t bytes, ExtErr* err);
    uint64_t (*state_bytes)(const MiyuraInstanceConfig* cfg, const uint8_t* params, uint32_t bytes);
    uint32_t (*topology_bytes)(const uint8_t* params, uint32_t bytes);
    void (*write_topology)(const uint8_t* params, uint32_t bytes, uint8_t* out);
    MiyuraStatus (*validate_frame)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                                   const uint8_t* data, uint32_t data_bytes, ExtErr* err);
    void (*init_state)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                       uint8_t* ext_state, uint32_t ext_state_bytes);
    bool (*check_loaded_state)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes,
                               const uint8_t* ext_state, uint32_t ext_state_bytes);
    void (*hook)(Point pt, HookCtx& ctx);
    void (*collision_bones)(const uint8_t* params, uint32_t bytes, void* sink, void (*emit)(void* sink, uint32_t bone_id));
    void (*on_initial_pose)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes, uint8_t* ext_state,
                            uint32_t ext_state_bytes);
    uint32_t float_stride;
    uint32_t float_off;
    uint32_t float_len;
    bool (*state_finite)(const MiyuraInstance* inst, const uint8_t* params, uint32_t params_bytes, const uint8_t* ext_state,
                         uint32_t ext_state_bytes);
    uint32_t (*scratch_bytes)(const MiyuraInstanceConfig* cfg, const uint8_t* params, uint32_t bytes);
    uint32_t diag_family;
    bool (*diag_residual)(const DiagView& v, float* max_out, uint32_t* node_out);
};

constexpr uint32_t W7D_INTRO_MINOR = 2u;
static_assert(W7D_INTRO_MINOR <= MIYURA_ABI_MINOR, "引入次版本不得超过库的 ABI 次版本");

const ExtDescriptor* find(uint32_t extension_id);
const ExtDescriptor* find(uint32_t extension_id, uint32_t version);
const MiyuraExtensionVersion* supported_list(uint32_t* count);

struct ExtSlot {
    const ExtDescriptor* d;
    uint32_t params_bytes;
    uint8_t* params;
    uint8_t* params_staging;
    uint32_t state_offset;
    uint32_t state_bytes;
    uint32_t topology_bytes;
    uint8_t* scratch;
    uint32_t scratch_bytes;
};

struct ExtTable {
    uint32_t count = 0;
    ExtSlot slots[MIYURA_MAX_EXTENSIONS];
    uint8_t dispatch_count[PT_COUNT] = {};
    uint8_t dispatch[PT_COUNT][MIYURA_MAX_EXTENSIONS] = {};
    uint32_t ext_region_state_bytes = 0;
    uint32_t abi_minor = 1;
};

uint64_t total_state_bytes(const MiyuraInstanceConfig* cfg);
uint32_t sgex_region_bytes(const ExtTable& t);

void table_build(const MiyuraInstanceConfig* cfg, uint32_t state_base_offset, uint8_t* arena, ExtTable* out);

void dispatch(MiyuraInstance* inst, Point pt, uint8_t* state, uint32_t chain,
              const MiyuraExtensionFrameBlock* const* frame_blocks_by_slot, bool warmup_round, void* point_data,
              const uint32_t* mark_ix = nullptr, uint32_t mark_n = 0);

void dispatch_phase(MiyuraInstance* inst, Point pt, uint8_t* state, bool group_only, bool warmup_round,
                    void* point_data);

}
}
