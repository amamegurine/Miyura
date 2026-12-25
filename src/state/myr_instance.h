// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "common/myr_model.h"
#include "miyura/miyura.h"
#include "state/myr_ext.h"

namespace miyura {

struct PersistentHeader {
    uint64_t total_steps_completed;
    float accumulator_sec;
    float dt_dropped_total_sec;
    uint32_t initialized;
    uint32_t reserved0;
};

// Culling box of a run of consecutive sheet triangles for the chain guard (scratch, rebuilt at the end of every sheet
// substep). cond and edge tell the guard how far a computed closest point can be trusted to stay inside the box.
struct SheetTriBlock {
    V3 lo;
    V3 hi;
    float cond;  // smallest |n|^2 / longest edge^2 of the run
    float edge;  // longest edge of the run
};

struct StateLayout {
    // Persistent offsets (serialized into MIYURAST v2 snapshots)
    size_t off_hdr = 0u;
    size_t off_p = 0u;
    size_t off_p_prev = 0u;
    size_t off_v = 0u;
    size_t off_prev_seg_dir = 0u;
    size_t off_mat_out = 0u;
    size_t off_side_sign = 0u;
    size_t off_prev_root = 0u;
    size_t off_has_prev_root = 0u;
    size_t off_coll_prev_a = 0u;
    size_t off_coll_prev_b = 0u;
    size_t off_coll_prev_m = 0u;
    size_t off_coll_has_prev = 0u;
    size_t off_sheet_p = 0u;
    size_t off_sheet_p_prev = 0u;
    size_t off_sheet_bone_mat_out = 0u;
    size_t off_sheet_contact_flags = 0u;
    size_t persistent_bytes = 0u;

    // Non-persistent scratch offsets (same single contiguous 64-byte aligned block)
    size_t off_coll_cur_a = 0u;
    size_t off_coll_cur_b = 0u;
    size_t off_coll_cur_m = 0u;
    size_t off_coll_sub_a0 = 0u;
    size_t off_coll_sub_b0 = 0u;
    size_t off_coll_sub_a1 = 0u;
    size_t off_coll_sub_b1 = 0u;
    size_t off_coll_sub_m1 = 0u;
    size_t off_held_prev_a = 0u, off_held_prev_b = 0u, off_held_prev_m = 0u;
    size_t off_held_sub_a0 = 0u, off_held_sub_b0 = 0u, off_held_sub_a1 = 0u, off_held_sub_b1 = 0u, off_held_sub_m1 = 0u;
    size_t off_root_target = 0u;
    size_t off_root_sub0 = 0u;
    size_t off_root_sub1 = 0u;
    size_t off_pin_pos = 0u;
    size_t off_pin_weight = 0u;
    size_t off_pin_active = 0u;
    size_t off_agg_stats = 0u;
    size_t off_chain_stats = 0u;
    size_t off_sheet_p_sub_start = 0u;
    size_t off_sheet_v_est = 0u;
    size_t off_sheet_f_ext = 0u;
    size_t off_sheet_coll_norm = 0u;
    size_t off_sheet_coll_fric = 0u;
    size_t off_sheet_coll_hit = 0u;
    size_t off_sheet_coll_vel = 0u;
    size_t off_sheet_carry = 0u;
    size_t off_sheet_body_shift = 0u;
    size_t off_sheet_lambda = 0u;
    size_t off_sheet_pin_pos = 0u;
    size_t off_sheet_pin_weight = 0u;
    size_t off_sheet_pin_active = 0u;
    size_t off_sheet_stats = 0u;
    size_t off_sheet_cull_lo = 0u;
    size_t off_sheet_cull_hi = 0u;
    size_t off_sheet_cull_mask = 0u;
    size_t off_sheet_tri_blocks = 0u;
    size_t off_sheet_box_lo = 0u;
    size_t off_sheet_box_hi = 0u;
    size_t total_bytes = 0u;
};

struct StateView {
    PersistentHeader* hdr = nullptr;
    V3* p = nullptr;
    V3* p_prev = nullptr;
    V3* v = nullptr;
    V3* prev_seg_dir = nullptr;
    M4* mat_out = nullptr;
    int8_t* side_sign = nullptr;
    M4* prev_root = nullptr;
    uint8_t* has_prev_root = nullptr;
    V3* coll_prev_a = nullptr;
    V3* coll_prev_b = nullptr;
    M4* coll_prev_m = nullptr;
    uint8_t* coll_has_prev = nullptr;
    V3* sheet_p = nullptr;
    V3* sheet_p_prev = nullptr;
    M4* sheet_bone_mat_out = nullptr;
    uint8_t* sheet_contact_flags = nullptr;

    // Scratch views
    V3* coll_cur_a = nullptr;
    V3* coll_cur_b = nullptr;
    M4* coll_cur_m = nullptr;
    V3* coll_sub_a0 = nullptr;
    V3* coll_sub_b0 = nullptr;
    V3* coll_sub_a1 = nullptr;
    V3* coll_sub_b1 = nullptr;
    M4* coll_sub_m1 = nullptr;
    // The colliders as a held object sees them (ObjectWorld), filled just before it uses them
    V3* held_prev_a = nullptr;
    V3* held_prev_b = nullptr;
    M4* held_prev_m = nullptr;
    V3* held_sub_a0 = nullptr;
    V3* held_sub_b0 = nullptr;
    V3* held_sub_a1 = nullptr;
    V3* held_sub_b1 = nullptr;
    M4* held_sub_m1 = nullptr;
    M4* root_target = nullptr;
    M4* root_sub0 = nullptr;
    M4* root_sub1 = nullptr;
    V3* pin_pos = nullptr;
    float* pin_weight = nullptr;
    uint8_t* pin_active = nullptr;
    MiyuraFrameStats* agg_stats = nullptr;
    MiyuraFrameStats* chain_stats = nullptr;
    V3* sheet_p_sub_start = nullptr;
    V3* sheet_v_est = nullptr;
    V3* sheet_f_ext = nullptr;
    V3* sheet_coll_norm = nullptr;
    float* sheet_coll_fric = nullptr;
    uint8_t* sheet_coll_hit = nullptr;
    V3* sheet_coll_vel = nullptr;  // velocity of the touched collider surface (MIYURA_SHEET_FLAG_RELATIVE_CONTACT)
    V3* sheet_carry = nullptr;     // stage A shift of the substep, not part of the particle velocities
    V3* sheet_body_shift = nullptr;  // where the substep takes a particle welded to its attachment (MIYURA_SHEET_FLAG_MOVING_BODY)
    float* sheet_lambda = nullptr;
    V3* sheet_pin_pos = nullptr;
    float* sheet_pin_weight = nullptr;
    uint8_t* sheet_pin_active = nullptr;
    MiyuraFrameStats* sheet_stats = nullptr;
    // Collision culling. Per sheet the block arrays start at first_particle (there are never more blocks than particles).
    V3* sheet_cull_lo = nullptr;  // boxes of the column runs of particles / warp edges
    V3* sheet_cull_hi = nullptr;
    uint64_t* sheet_cull_mask = nullptr;  // which of the first 64 active colliders reach a box
    SheetTriBlock* sheet_tri_blocks = nullptr;
    V3* sheet_box_lo = nullptr;  // box of the whole sheet, one per sheet
    V3* sheet_box_hi = nullptr;
};

StateLayout compute_state_layout(const Model& m);
StateView make_state_view(const StateLayout& ly, uint8_t* base);

}  // namespace miyura

// One handle type for both families. family selects which half is live: the native profile-3 solver
// (model / layout / block) or a frozen 0.1.1 backend (legacy, owned by the v1 bridge).
struct MiyuraInstance {
    uint32_t family = 0u;                 // miyura::kFamilyNative or miyura::kFamilyFrozen
    uint32_t profile_version = 3u;        // locked at creation
    uint32_t run_mode = 0u;               // MIYURA_RUN_MODE_*
    std::vector<MiyuraExtensionSelect> extensions;  // 2.x selection, ascending ids
    void* legacy = nullptr;               // frozen backend instance (family == kFamilyFrozen)
    miyura::DigestSet digests{};                // fixed at creation (profile 3; params changes with hot updates)
    miyura::Model model;
    miyura::StateLayout layout;
    uint8_t* block = nullptr;  // Single 64-byte aligned contiguous buffer
    // rollback area allocated once at creation: a copy of the persistent region, a copy of every stats
    // record (aggregate, chains, sheets), and the surface-normal scratch the non-finite check reads before any
    // output is written. Hot paths never allocate.
    uint8_t* rollback = nullptr;
    size_t rollback_stats_off = 0u;    // within rollback
    size_t rollback_normals_off = 0u;  // within rollback (floats, total_surface_mesh_particles * 3)
    size_t rollback_bytes = 0u;        // size of the rollback allocation
    miyura::ExtRuntime ext;            // extension runtime (empty selection: nothing allocated, nothing called)
    // hot-update workspace (runtime layer, myr_update.cpp), allocated at creation so an update never allocates.
    void* update_work = nullptr;
    void (*update_work_free)(void*) = nullptr;
};

namespace miyura {
constexpr uint32_t kFamilyNative = 0u;
constexpr uint32_t kFamilyFrozen = 1u;

inline bool is_frozen_handle(const MiyuraInstance* inst) { return inst->family == kFamilyFrozen; }
// profile 3, REFERENCE, empty extension selection.
inline bool is_v2_compatible(const MiyuraInstance* inst) {
    return inst->family == kFamilyNative && inst->run_mode == MIYURA_RUN_MODE_REFERENCE && inst->extensions.empty();
}
// Takes ownership of a built model and allocates its state block.
MiyuraStatus create_instance(Model&& model, MiyuraInstance** out_inst);
void destroy_instance(MiyuraInstance* inst);
}  // namespace miyura
