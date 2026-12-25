// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>

#include "state/myr_instance.h"
#include "miyura/miyura.h"

namespace miyura {

MiyuraStatus query_snapshot_size(const MiyuraInstance* inst, size_t* out_bytes);
// extension area of the instance's v3 snapshot (0 for a v2-compatible instance).
size_t snapshot_ext_area_bytes(const MiyuraInstance* inst);
MiyuraStatus save_snapshot(const MiyuraInstance* inst, void* buf, size_t cap, size_t* out_written);
struct ErrDetail;
// dispatch: v2-compatible instances read and write v2, every other profile-3 instance v3
// Frozen handles never get here. On failure e (may be null) gets stage SNAPSHOT and the
// offending snapshot offset; on success out_format is 2 or 3 and out_params_differ tells whether the snapshot's
// params digest differs from the instance's.
MiyuraStatus load_snapshot(MiyuraInstance* inst, const void* buf, size_t size, ErrDetail* e = nullptr,
                           uint32_t* out_format = nullptr, bool* out_params_differ = nullptr);

}  // namespace miyura
