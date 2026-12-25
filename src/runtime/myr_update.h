// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

struct MiyuraInstance;

namespace miyura {

// Allocates the hot-update workspace of a native instance (a staging copy of its model, the sheet grid scratch and
// the staged extension parameters), after its extension runtime is set up.
void update_work_create(MiyuraInstance* inst);

}  // namespace miyura
