// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <vector>

#include "miyura/miyura_v1.h"

const MiyuraV1InstanceConfig* v1_fixture_config(uint32_t profile_version, uint32_t run_mode);
MiyuraV1Status v1_fixture_step(MiyuraInstance* inst, uint32_t profile_version, uint32_t run_mode, uint64_t idx,
                               std::vector<uint8_t>* out_bytes);
