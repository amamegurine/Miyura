// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_error.h"
#include "miyura/miyura.h"

namespace miyura {

// 2.1 feature bits reported by miyura_query_version, each set once its feature is in.
constexpr uint32_t kFeatureFlags21 =
    MIYURA_FEATURE_PROFILE_SELECTION | MIYURA_FEATURE_SNAPSHOT_V3 | MIYURA_FEATURE_FP_ENV_GUARD |
    MIYURA_FEATURE_STATE_COMPARE | MIYURA_FEATURE_EXTENSION_PARAMS | MIYURA_FEATURE_FRAME_EXT |
    MIYURA_FEATURE_UPDATE_PARAMS | MIYURA_FEATURE_INSTANCE_LAYOUT | MIYURA_FEATURE_EXTENSION_STATS;

// Builds a profile-3 instance (validation from the model flags on: NULL, size, version and the FP environment are
// the caller's) and locks its identity.
MiyuraStatus create_native(const MiyuraModelDesc* desc, uint32_t run_mode, const MiyuraExtensionSelect* ext,
                           uint32_t ext_count, const MiyuraExtensionParamSet* ext_params, MiyuraInstance** out,
                           ErrDetail* e);

}  // namespace miyura
