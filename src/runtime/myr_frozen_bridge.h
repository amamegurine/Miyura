// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>

#include "miyura/miyura.h"

namespace miyura {

// Size of the frozen ABI 1.3 instance configuration (MiyuraV1InstanceConfig), the only legacy_config_size
// create_ex accepts for profiles 1 and 2.
size_t frozen_config_size();
// Profile and run mode written in a frozen configuration.
void frozen_config_identity(const void* config, uint32_t* profile_version, uint32_t* run_mode);
// Creates a frozen-backend handle from a frozen configuration. The caller has already checked the FP environment
// and (create_ex) the identity match. kFrozenRejected: the backend refused, *legacy_status = its 1.x status;
// kFrozenNoMemory: the handle wrapper could not be allocated, *legacy_status = 1.x INTERNAL (what the v1 family
// reports, the backend's own allocation-failure status) while create_ex reports OUT_OF_MEMORY.
enum FrozenCreate { kFrozenCreated = 0, kFrozenRejected = 1, kFrozenNoMemory = 2 };
FrozenCreate frozen_create_handle(const void* config, MiyuraInstance** out, int32_t* legacy_status);
// Destroys a frozen-backend handle; false (and the handle kept) when the backend refuses (1.x INSTANCE_IN_USE).
bool frozen_destroy_handle(MiyuraInstance* inst);

}  // namespace miyura
