// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_runtime_opts.h"
#include "miyura/miyura.h"
#include "state/myr_instance.h"

namespace miyura {

// Kinematic attach of a sheet particle (Core S3): the sheet root, or with column_attach the particle's two real columns
// (blended for virtual columns). A column follows its slot's translation on top of the sheet root (default) or the slot
// frame fully (MIYURA_SHEET_ATTACH_FLAG_ROTATION). slots: S.root_sub0 / root_sub1 / root_target.
inline V3 sheet_attach_point(const Model& m, const SheetParam& sh, const SheetParticleParam& pp, const M4* slots) {
    const M4& Mr = slots[sh.root_transform_slot];
    if (sh.has_col_attach == 0u) return transform_point(Mr, pp.rest_local_pos);
    auto one = [&](uint32_t c) -> V3 {
        const SheetColumnAttachParam& ca = m.sheet_col_attach[sh.first_col_attach + c];
        if (ca.slot < 0) return transform_point(Mr, pp.rest_local_pos);
        const M4& Ms = slots[ca.slot];
        if (ca.rotation) return transform_point(Ms, transform_point(ca.root_in_slot, pp.rest_local_pos));
        return add(transform_point(Mr, pp.rest_local_pos), sub(translation(Ms), transform_point(Mr, ca.slot_in_root)));
    };
    const V3 pa = one(pp.attach_c0);
    if (pp.attach_t == 0.0f) return pa;
    return add(pa, mul(pp.attach_t, sub(one(pp.attach_c1), pa)));
}

inline V3 sheet_attach_dir(const Model& m, const SheetParam& sh, const SheetParticleParam& pp, const M4* slots, V3 d) {
    const M4& Mr = slots[sh.root_transform_slot];
    if (sh.has_col_attach == 0u) return transform_dir(Mr, d);
    auto one = [&](uint32_t c) -> V3 {
        const SheetColumnAttachParam& ca = m.sheet_col_attach[sh.first_col_attach + c];
        return (ca.slot < 0 || !ca.rotation) ? transform_dir(Mr, d)
                                             : transform_dir(slots[ca.slot], transform_dir(ca.root_in_slot, d));
    };
    const V3 da = one(pp.attach_c0);
    if (pp.attach_t == 0.0f) return da;
    return add(da, mul(pp.attach_t, sub(one(pp.attach_c1), da)));
}

// Displacement of a point at p that is welded to the attachment of particle pp while the slots move from -> to: the rigid
// motion of its column (of its two columns, blended), about the slot the column follows.
inline V3 sheet_body_shift(const Model& m, const SheetParam& sh, const SheetParticleParam& pp, const M4* from, const M4* to, V3 p) {
    auto rigid = [&](const M4& turn0, const M4& turn1, const M4& at0, const M4& at1) -> V3 {
        const V3 r = sub(p, translation(at0));
        return add(sub(translation(at1), translation(at0)), sub(transform_dir(turn1, inverse_vector(turn0, r)), r));
    };
    const int32_t root = sh.root_transform_slot;
    auto one = [&](uint32_t c) -> V3 {
        const SheetColumnAttachParam& ca = m.sheet_col_attach[sh.first_col_attach + c];
        const int32_t at = ca.slot < 0 ? root : ca.slot;
        const int32_t turn = (ca.slot < 0 || !ca.rotation) ? root : ca.slot;
        return rigid(from[turn], to[turn], from[at], to[at]);
    };
    if (sh.has_col_attach == 0u) return rigid(from[root], to[root], from[root], to[root]);
    const V3 da = one(pp.attach_c0);
    if (pp.attach_t == 0.0f) return da;
    return add(da, mul(pp.attach_t, sub(one(pp.attach_c1), da)));
}

// Colliders that survived the per-substep broad phase of one sheet (stack storage, only [0, count) is valid).
struct SheetActiveColliders {
    uint32_t idx[MIYURA_MAX_COLLIDERS];
    float rscale[MIYURA_MAX_COLLIDERS];
    uint64_t exclude_mask[MIYURA_MAX_COLLIDERS];
    uint32_t min_row[MIYURA_MAX_COLLIDERS];
    uint8_t off[MIYURA_MAX_COLLIDERS];          // disabled for the columns without an override of their own
    uint32_t col_first[MIYURA_MAX_COLLIDERS];  // the collider's column overrides: index into m.sheet_overrides ...
    uint32_t col_count[MIYURA_MAX_COLLIDERS];  // ... and how many, 0 = none
    V3 cmin[MIYURA_MAX_COLLIDERS];
    V3 cmax[MIYURA_MAX_COLLIDERS];
    uint8_t is_cap[MIYURA_MAX_COLLIDERS];
    uint8_t swept[MIYURA_MAX_COLLIDERS];
    uint32_t count = 0u;
};

// Reset all cloth sheets to their rest local geometry under current root transforms.
void reset_sheets_to_pose(const Model& m, const StateView& S, bool reset_to_pose);
// The pose placement of reset_sheets_to_pose for sheet s alone (output matrices rebuilt).
void reset_sheet_to_pose(const Model& m, const StateView& S, uint32_t s, bool reset_to_pose);

// Advance all cloth sheets by one substep h (Stage 2 of dual-solver pipeline).
void step_sheets_substep(const Model& m, const StateView& S, float h, const StepRuntimeOpts& opts);

// Rebuild the guard's triangle boxes of sheet s. Must follow the last write to the sheet's particles in a substep: the
// chains are guarded against these boxes.
void update_sheet_guard_blocks(const Model& m, const StateView& S, uint32_t s);

// Apply the one-sided surface guard from masked sheets onto chain c (Stage 3 synergy) and record the contacts
// (hit / friction / normal / surface velocity per node) for the velocity pass of constrain_chain.
void apply_sheet_guard_to_chain(const Model& m, const StateView& S, uint32_t chain_idx, const StepRuntimeOpts& opts,
                                ChainContacts& contacts, uint64_t nodes = ~0ULL);

// Write real bone transforms and optional SURFACE_MESH positions/normals (Stage 4 output).
// surface normals are computed into nrm_all (indexed by surface vertex offset) when they will be written,
// so the check sees them before any output byte is written.
bool sheet_surface_normals_wanted(const Model& m, const MiyuraFrameInput* input, const MiyuraFrameOutput* output);
void compute_sheet_surface_normals(const Model& m, const StateView& S, float* nrm_all);
void write_sheet_outputs(const Model& m, const StateView& S,
                         const MiyuraFrameInput* input, MiyuraFrameOutput* output, const float* normals);

// Read-only zero-allocation debug mesh export for subdivided sheet particles and constraints.
MiyuraStatus read_sheet_debug_mesh(
    const MiyuraInstance* inst,
    uint32_t sheet_index,
    MiyuraSheetDebugParticle* out_particles, uint32_t particle_cap, uint32_t* out_particle_count,
    MiyuraSheetDebugEdge* out_edges, uint32_t edge_cap, uint32_t* out_edge_count);

// Colliders that let go of sheet s for the coming substep: limbs whose axis has left the tube of a closed ring through the cloth
// (MIYURA_SHEET_FLAG_MOVING_BODY). Call before advance_sheet_free_motion: the cloth and the colliders then stand as the last
// substep left them. out: MIYURA_MAX_COLLIDERS entries, nonzero = let go.
void find_limbs_outside(const Model& m, const StateView& S, uint32_t s, uint8_t* out);

// ---- Per-sheet substep passes, called by step_sheets_substep in this order ----
// Stage A inertia, anchored particles, external forces and the damped Verlet advance.
void advance_sheet_free_motion(const Model& m, const StateView& S, uint32_t s, float h, float inv_h, const StepRuntimeOpts& opts);
// Broad phase: swept AABB pre-filter of the colliders.
void gather_sheet_active_colliders(const Model& m, const StateView& S, uint32_t s, const uint8_t* let_go, SheetActiveColliders& act);
// One XPBD iteration over the constraint table followed by real-node pin blending.
void project_sheet_constraints(const Model& m, const StateView& S, uint32_t s, float inv_h2);
// Particle and edge collision projection of one XPBD iteration.
void resolve_sheet_collisions(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act, const StepRuntimeOpts& opts);
// MIYURA_SHEET_FLAG_MOVING_BODY, after the last iteration: no warp edge stays longer than a little over its rest length.
void limit_sheet_stretch(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act);
// Then, once: the speed that still lengthens the edges at that limit is taken out by pulls along them, felt by both ends, so
// what hangs keeps its weight on the cloth above it and on what that lies over.
void stop_sheet_stretch(const Model& m, const StateView& S, uint32_t s);
// How long the edge from `from` along dir is left whose lower end, particle k, is to be cut back to len: a little more, up to
// `most`, where len would end inside an active capsule.
float clear_length(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act, uint32_t k, V3 from, V3 dir, float len,
                   float most);
// Contact velocity response, ground, secondary warp pass and residual diagnostic.
void settle_sheet_contacts(const Model& m, const StateView& S, uint32_t s, float h, float inv_h, float inv_h2, const StepRuntimeOpts& opts);
// Update curved surface-normal bone lattice transforms.
void build_sheet_bone_matrices(const Model& m, const StateView& S, uint32_t s);

}  // namespace miyura
