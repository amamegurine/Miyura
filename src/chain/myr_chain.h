// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_runtime_opts.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"
#include "state/myr_ext.h"
#include "state/myr_instance.h"

namespace miyura {

// ChainContacts (per-node contact records of one chain substep, filled by collide_chain) is in state/myr_ext.h.

// Reset all chains to rest pose under current S.root_target (or PinTarget when reset_to_pose).
void reset_chains_to_pose(const Model& m, const StateView& S, bool reset_to_pose);
// The same for chain c alone (the FJ "re-home" action uses it with reset_to_pose false).
void reset_chain_to_pose(const Model& m, const StateView& S, uint32_t c, bool reset_to_pose);

// Execute one deterministic substep of length h for all chains (Stages A -> B -> C/D -> E).
void step_chains_substep(const Model& m, const StateView& S, float h, const StepRuntimeOpts& opts);

// ---- Per-chain substep passes, called by step_chains_substep in this order ----
// Stages A and B: root anchor, inertia scaling, forces, elastic restore, advance and first length limits. Fills
// contacts.carry for a chain with MIYURA_CHAIN_FLAG_RELATIVE_CONTACT or MIYURA_CHAIN_FLAG_MOVING_BODY.
void integrate_chain(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, const StepRuntimeOpts& opts,
                     ChainContacts& contacts);
// MIYURA_CHAIN_FLAG_MOVING_BODY (myr_chain_rod.cpp): the strand solve of stage B, and the second solve with the pushed nodes
// held, which constrain_chain runs first.
void integrate_chain_strand(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, const V3* vd,
                            const V3* acc, float stiffness_wet, float damping_wet, ChainContacts& contacts);
void resolve_chain_strand_contacts(const Model& m, const StateView& S, uint32_t c, float h, const StepRuntimeOpts& opts,
                                   ChainContacts& contacts);
// Stages C and D: node vs collider projection, root exit and the sheet guard. nodes: bit i = look at node i.
void collide_chain(const Model& m, const StateView& S, uint32_t c, const StepRuntimeOpts& opts, ChainContacts& contacts,
                   uint64_t nodes = ~0ULL);
// Stage E: cone limit, segment length, pin, velocity writeback, ground and bone matrices.
void constrain_chain(const Model& m, const StateView& S, uint32_t c, float h, float v_cap, ChainContacts& contacts,
                     const StepRuntimeOpts& opts);

// Write the cascaded 4x4 bone transforms of chain c from the current node positions.
void write_chain_matrices(const Model& m, const StateView& S, uint32_t c, const M4& M_root);

// Whether the direction dir of a segment, in the frame of its parent, lies past the node's elliptical cone limit; on_cone is then
// the unit direction on the cone towards it (myr_chain_constraints.cpp).
bool past_cone(V3 dir, const NodeParam& nd, V3* on_cone);

}  // namespace miyura
