// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "miyura/miyura.h"
#include "miyura/miyura_v1.h"

MiyuraV1Status myr_v1_compat_create_via_ex(const MiyuraV1InstanceConfig* config, MiyuraInstance** out_instance) {
    if (!config || !out_instance) return miyura_v1_create(config, out_instance);
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = config->profile_version;
    ci.run_mode = config->run_mode;
    ci.legacy_config = config;
    ci.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
    MiyuraErrorInfo err{};
    err.struct_size = sizeof err;
    const MiyuraStatus st = miyura_create_ex(&ci, out_instance, &err);
    if (st == MIYURA_OK) return MIYURA_V1_OK;
    if (st == MIYURA_ERR_LEGACY_BACKEND_REJECTED) return static_cast<MiyuraV1Status>(err.legacy_status);
    return MIYURA_V1_ERR_INTERNAL;
}
