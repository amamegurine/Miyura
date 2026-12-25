// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_model.h"
#include "miyura/miyura.h"
#include "state/myr_instance.h"

namespace miyura {

MiyuraStatus run_reset(MiyuraInstance* inst, const MiyuraFrameInput* pose_input, uint32_t warmup_steps);
MiyuraStatus run_warmup(MiyuraInstance* inst, const MiyuraFrameInput* pose_input, uint32_t steps);
MiyuraStatus run_step(MiyuraInstance* inst, const MiyuraFrameInput* input, MiyuraFrameOutput* output);

// ---- Frame input / output checks and pose loading (myr_frame_validate.cpp) ----
MiyuraStatus validate_frame_input(const Model& m, const MiyuraFrameInput* input);
MiyuraStatus validate_frame_output(const Model& m, const MiyuraFrameOutput* output);
void populate_inputs(const Model& m, const StateView& S, const MiyuraFrameInput* input);
GroundParam effective_ground(const Model& m, const MiyuraFrameInput* input);

}  // namespace miyura
