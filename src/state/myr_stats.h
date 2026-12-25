// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "state/myr_instance.h"
#include "miyura/miyura.h"

namespace miyura {

void reset_frame_stats(const Model& m, const StateView& S);
void finalize_frame_stats(const Model& m, const StateView& S,
                          uint32_t substeps, float dt_in, float dt_clamped, float dt_dropped,
                          bool hit_max_sub);
MiyuraStatus read_stats(const MiyuraInstance* inst, uint32_t body_kind, int32_t body_index,
                        MiyuraFrameStats* out);

}  // namespace miyura
