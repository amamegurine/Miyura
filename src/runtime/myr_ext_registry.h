// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_error.h"
#include "common/myr_model.h"
#include "miyura/miyura.h"
#include "state/myr_ext.h"

struct MiyuraInstance;

namespace miyura {

// Registered entries, ascending (id, version). The public build registers none; test builds add the fixtures.
uint32_t ext_registry_count();
const ExtDesc* ext_registry_entry(uint32_t i);
const ExtDesc* ext_find(uint32_t id, uint32_t version);
// The MiyuraCapabilities extension table (null when empty).
const MiyuraExtensionInfo* ext_info_table(uint32_t* count);

// rules 1..6, entry by entry: the first entry that breaks any rule is reported.
MiyuraStatus check_extension_selection(const MiyuraExtensionSelect* sel, uint32_t count, ErrDetail* e);
// Outer and per-item structure of a parameter set (step 3, simplified): stage 1 for the set's size, else 4.
MiyuraStatus check_param_set(const MiyuraExtensionParamSet* set, const MiyuraExtensionSelect* sel, uint32_t count,
                             ErrDetail* e);
// The effective block of each selected extension (given in set, else the default) and its content check (
// step 5) and the H-class state size limit. out: count entries.
MiyuraStatus resolve_ext_params(const Model& m, const MiyuraExtensionSelect* sel, uint32_t count,
                                const MiyuraExtensionParamSet* set, ExtBlockRef* out, ErrDetail* e);
// Content check of one given block (hot update).
MiyuraStatus check_ext_block_content(const Model& m, const ExtDesc* d, const uint8_t* blk, uint32_t bytes,
                                     uint32_t sel_index, ErrDetail* e);

// Builds inst->ext from the resolved selection: parameter copies, S / H storage (H at its initial content), the
// rollback copy of H, the per-hook order and the barrier choice.
void ext_runtime_init(MiyuraInstance* inst, const ExtBlockRef* blocks, uint32_t count);
// MiyuraFrameInput.ext (simplified): structure and content of the frame blocks against the selection. Only
// the status is reported. NULL is no blocks.
MiyuraStatus check_frame_ext(const MiyuraInstance* inst, const MiyuraFrameExtInput* x);
// Points each slot at its frame block of this call (regular step frame only) / back at none.
void ext_blocks_bind(ExtRuntime& rt, const MiyuraFrameExtInput* x);
void ext_blocks_clear(ExtRuntime& rt);
// The effective blocks of an instance's selection (for the digests).
void ext_runtime_blocks(const MiyuraInstance* inst, ExtBlockRef* out);

// Built-in extensions (myr_ext_builtin.cpp): entries ascending (id, version) and their priority table.
uint32_t ext_builtin_count();
const ExtDesc* ext_builtin_entry(uint32_t i);
const uint32_t* ext_builtin_table(ExtHook h, uint32_t* n);

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
// Test-build fixtures (myr_ext_fixtures.cpp): entries ascending (id, version) and the test priority table.
uint32_t ext_fixture_count();
const ExtDesc* ext_fixture_entry(uint32_t i);
const uint32_t* ext_fixture_table(ExtHook h, uint32_t* n);
#endif

}  // namespace miyura
