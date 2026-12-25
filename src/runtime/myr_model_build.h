// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "common/myr_model.h"
#include "topo/myr_sheet_topo.h"

namespace miyura {

// Validates from the model flags on (the caller has checked NULL, size, version and the FP environment) and builds.
// out must be a default Model; it is untouched on failure.
MiyuraStatus build_model(const MiyuraModelDesc* desc, Model* out, ErrDetail* e = nullptr);
// The same into m, reusing m's vectors and the grid scratch (null: a local one). With the structure m already has
// (check_same_structure passed) nothing is allocated. m is untouched when validation fails.
MiyuraStatus build_model_into(const MiyuraModelDesc* desc, Model& m, SheetVirtualGrid* grid, ErrDetail* e);
// Hot update precheck: every count that sizes the model, and the sheet derived values that size its virtual grid
// (column attach given, warp subdivision active), equal those of m. VALIDATION_FAILED at the object otherwise.
MiyuraStatus check_same_structure(const Model& m, const MiyuraModelDesc* d, ErrDetail* e);

}  // namespace miyura
