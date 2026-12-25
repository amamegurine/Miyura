// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_instance.h"

namespace miyura {

uint32_t snapshot_size(const MiyuraInstance* inst);
void snapshot_write(const MiyuraInstance* inst, uint8_t* buf);
MiyuraStatus snapshot_load(MiyuraInstance* inst, const uint8_t* buf, uint32_t bytes);

}
