// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "common/myr_model.h"
#include "miyura/miyura.h"

namespace miyura {

struct ExtRuntime;

// Motion of the colliders over one substep, for contacts that count the velocity of the surface they touch.
struct SurfaceMotion {
    bool moving = false;              // false in warmup: the colliders stand still
    float inv_h = 0.0f;               // 1 / substep length
    float t0 = 0.0f;                  // substep start in the frame's collider interpolation
    const uint8_t* trunc = nullptr;   // as in prepare_substep_colliders
};

struct StepRuntimeOpts {
    bool override_linear_inertia = false;
    float override_linear_inertia_scale = 1.0f;
    bool diag_residuals = false;
    bool is_warmup = false;
    bool warmup_extra_damp = false;
    double sim_time_seconds = 0.0;
    const MiyuraWindFieldDesc* wind = nullptr;
    GroundParam ground{};
    SurfaceMotion surface{};
    // extensions: null when the instance selects none (then no hook is ever reached).
    ExtRuntime* ext = nullptr;
    uint32_t substep = 0u, substeps = 0u;
};

}  // namespace miyura
