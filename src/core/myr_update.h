// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include "core/myr_diag.h"
#include "core/myr_instance.h"

namespace miyura {

MiyuraStatus update_params_apply(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg, Diag* dg);

}  // namespace miyura
