// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "state/myr_instance.h"

namespace miyura {

// Copies the persistent region and every stats record into the rollback area (allocated at creation).
void rollback_save(MiyuraInstance* inst);
// Puts them back: the instance is as it was before the failed call.
void rollback_restore(MiyuraInstance* inst);
// Surface-normal scratch inside the rollback area (total_surface_mesh_particles * 3 floats).
float* normals_scratch(MiyuraInstance* inst);
// one full check after all computation and before commit / output: every float of the candidate persistent
// state and, when they will be written, the surface normals. True when all are finite. Chain matrices,
// sheet bone matrices and surface positions are copied from the persistent state and are covered by it.
// the H-class extension state of the selection is part of the candidate (its float fields).
bool candidate_finite(const MiyuraInstance* inst, const StateView& S, const float* normals, bool normals_written);

// ---- extension state ----
// S class: all zero at every return of a state-changing call (reset / warmup / step / snapshot load / update).
void ext_scratch_clear(MiyuraInstance* inst);
// H class: back to its initial content (state_init, else zero), on every pose reset.
void ext_hist_reset(MiyuraInstance* inst);
// H class: the float fields of every H extension are finite.
bool ext_hist_finite(const MiyuraInstance* inst);

}  // namespace miyura
