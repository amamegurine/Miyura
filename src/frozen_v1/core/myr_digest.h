// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_ext.h"
#include "core/myr_instance.h"
#include "miyura/miyura.h"

namespace miyura {

void compute_topology_digest(const MiyuraModelDesc* model, uint32_t profile_version, uint8_t out[32]);

void compute_config_topology_digest(const MiyuraTimeAdapterConfig& ta, const ext::ExtTable& table, uint8_t* scratch,
                                    uint8_t out[32]);

void compute_params_digest(const uint8_t model_digest[32], const uint8_t config_ext_digest[32], uint8_t out[32]);

void digests_init(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg);
void digests_refresh_params(MiyuraInstance* inst, const MiyuraInstanceConfig* new_cfg);

}
