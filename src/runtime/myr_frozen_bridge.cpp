// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_frozen_bridge.h"

#include <new>

#include "miyura/miyura_v1.h"
#include "state/myr_instance.h"

extern "C" {
// Frozen backend entry points (C linkage, defined in src/frozen_v1/core/myr_api.cpp under myr_frozen_rename.h).
struct MyrFrz_MiyuraInstance;
typedef MyrFrz_MiyuraInstance FrzInst;
MiyuraV1Status myr_frz_miyura_query_version(MiyuraV1VersionInfo* out_info);
MiyuraV1Status myr_frz_miyura_query_instance_layout(const FrzInst* instance, MiyuraV1InstanceLayout* out_layout);
MiyuraV1Status myr_frz_miyura_compute_model_digest(const MiyuraV1ModelDesc* model, uint32_t profile_version,
                                                   uint8_t out_digest[32]);
MiyuraV1Status myr_frz_miyura_create(const MiyuraV1InstanceConfig* config, FrzInst** out_instance);
MiyuraV1Status myr_frz_miyura_destroy(FrzInst* instance);
MiyuraV1Status myr_frz_miyura_warmup(FrzInst* instance, const MiyuraV1WarmupInput* input, uint32_t rounds,
                                     MiyuraV1FrameOutput* out_optional);
MiyuraV1Status myr_frz_miyura_set_deferred_warmup(FrzInst* instance, int32_t rounds);
MiyuraV1Status myr_frz_miyura_get_deferred_warmup(const FrzInst* instance, int32_t* out_rounds);
MiyuraV1Status myr_frz_miyura_step(FrzInst* instance, const MiyuraV1FrameInput* input, MiyuraV1FrameOutput* out);
MiyuraV1Status myr_frz_miyura_step_batch(FrzInst* const* instances, const MiyuraV1FrameInput* inputs,
                                         MiyuraV1FrameOutput* outputs, uint32_t count,
                                         uint32_t* out_first_error_index);
MiyuraV1Status myr_frz_miyura_read_output(const FrzInst* instance, MiyuraV1FrameOutput* out);
MiyuraV1Status myr_frz_miyura_query_state_size(const FrzInst* instance, uint32_t* out_bytes);
MiyuraV1Status myr_frz_miyura_save_state(const FrzInst* instance, void* out_buffer, uint32_t buffer_bytes);
MiyuraV1Status myr_frz_miyura_load_state(FrzInst* instance, const void* buffer, uint32_t buffer_bytes);
MiyuraV1Status myr_frz_miyura_compare_state(const FrzInst* a, const FrzInst* b, uint8_t* out_equal);
MiyuraV1Status myr_frz_miyura_advance_time(FrzInst* instance, float delta_seconds,
                                           const MiyuraV1TimeAdvanceInput* input, MiyuraV1FrameOutput* out,
                                           uint32_t* out_substeps_executed);
MiyuraV1Status myr_frz_miyura_validate_config(const MiyuraV1InstanceConfig* config, MiyuraV1ErrorDetail* out);
MiyuraV1Status myr_frz_miyura_query_chain_info(const FrzInst* instance, uint32_t chain_index, MiyuraV1ChainInfo* out);
MiyuraV1Status myr_frz_miyura_read_frame_stats(const FrzInst* instance, int32_t chain_index, MiyuraV1FrameStats* out);
MiyuraV1Status myr_frz_miyura_update_params(FrzInst* instance, const MiyuraV1InstanceConfig* new_config,
                                            MiyuraV1ErrorDetail* out_detail);
MiyuraV1Status myr_frz_miyura_query_digests(const FrzInst* instance, MiyuraV1DigestSet* out);
}

namespace {

// Unwraps a handle for the v1 family. NULL stays NULL (the backend reports its own NULL_POINTER); a profile-3
// handle is refused with 1.x INVALID_ARGUMENT.
inline bool unwrap(const MiyuraInstance* inst, FrzInst** out) {
    if (!inst) {
        *out = nullptr;
        return true;
    }
    if (!miyura::is_frozen_handle(inst)) return false;
    *out = static_cast<FrzInst*>(inst->legacy);
    return true;
}

#define MYR_UNWRAP(h, var)                                         \
    FrzInst* var = nullptr;                                        \
    if (!unwrap((h), &var)) return MIYURA_V1_ERR_INVALID_ARGUMENT

}  // namespace

namespace miyura {

size_t frozen_config_size() { return sizeof(MiyuraV1InstanceConfig); }

void frozen_config_identity(const void* config, uint32_t* profile_version, uint32_t* run_mode) {
    const MiyuraV1InstanceConfig* c = static_cast<const MiyuraV1InstanceConfig*>(config);
    *profile_version = c->profile_version;
    *run_mode = c->run_mode;
}

FrozenCreate frozen_create_handle(const void* config, MiyuraInstance** out, int32_t* legacy_status) {
    const MiyuraV1InstanceConfig* c = static_cast<const MiyuraV1InstanceConfig*>(config);
    FrzInst* fi = nullptr;
    const MiyuraV1Status st = myr_frz_miyura_create(c, &fi);
    if (st != MIYURA_V1_OK) {
        *legacy_status = st;
        return kFrozenRejected;
    }
    MiyuraInstance* inst = new (std::nothrow) MiyuraInstance();
    if (!inst) {
        myr_frz_miyura_destroy(fi);
        *legacy_status = MIYURA_V1_ERR_INTERNAL;  // the backend's own allocation-failure status
        return kFrozenNoMemory;
    }
    inst->family = kFamilyFrozen;
    inst->profile_version = c->profile_version;
    inst->run_mode = c->run_mode;
    inst->legacy = fi;
    *out = inst;
    return kFrozenCreated;
}

bool frozen_destroy_handle(MiyuraInstance* inst) {
    if (myr_frz_miyura_destroy(static_cast<FrzInst*>(inst->legacy)) != MIYURA_V1_OK) return false;
    inst->legacy = nullptr;
    delete inst;
    return true;
}

}  // namespace miyura

extern "C" {

MIYURA_V1_API MiyuraV1Status miyura_v1_query_version(MiyuraV1VersionInfo* out_info) {
    return myr_frz_miyura_query_version(out_info);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_query_instance_layout(const MiyuraInstance* instance,
                                                             MiyuraV1InstanceLayout* out_layout) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_query_instance_layout(fi, out_layout);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_compute_model_digest(const MiyuraV1ModelDesc* model, uint32_t profile_version,
                                                            uint8_t out_digest[32]) {
    return myr_frz_miyura_compute_model_digest(model, profile_version, out_digest);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_create(const MiyuraV1InstanceConfig* config, MiyuraInstance** out_instance) {
    if (!out_instance) return myr_frz_miyura_create(config, nullptr);
    *out_instance = nullptr;
    int32_t legacy = MIYURA_V1_OK;
    if (miyura::frozen_create_handle(config, out_instance, &legacy) != miyura::kFrozenCreated) return legacy;
    return MIYURA_V1_OK;
}

MIYURA_V1_API MiyuraV1Status miyura_v1_destroy(MiyuraInstance* instance) {
    if (!instance) return myr_frz_miyura_destroy(nullptr);
    if (!miyura::is_frozen_handle(instance)) return MIYURA_V1_ERR_INVALID_ARGUMENT;
    FrzInst* fi = static_cast<FrzInst*>(instance->legacy);
    const MiyuraV1Status st = myr_frz_miyura_destroy(fi);
    if (st != MIYURA_V1_OK) return st;
    instance->legacy = nullptr;
    delete instance;
    return MIYURA_V1_OK;
}

MIYURA_V1_API MiyuraV1Status miyura_v1_warmup(MiyuraInstance* instance, const MiyuraV1WarmupInput* input,
                                              uint32_t rounds, MiyuraV1FrameOutput* out_optional) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_warmup(fi, input, rounds, out_optional);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_set_deferred_warmup(MiyuraInstance* instance, int32_t rounds) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_set_deferred_warmup(fi, rounds);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_get_deferred_warmup(const MiyuraInstance* instance, int32_t* out_rounds) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_get_deferred_warmup(fi, out_rounds);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_step(MiyuraInstance* instance, const MiyuraV1FrameInput* input,
                                            MiyuraV1FrameOutput* out) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_step(fi, input, out);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_step_batch(MiyuraInstance* const* instances, const MiyuraV1FrameInput* inputs,
                                                  MiyuraV1FrameOutput* outputs, uint32_t count,
                                                  uint32_t* out_first_error_index) {
    // The backend's own first checks run before any handle is looked at.
    if (count == 0u || !instances || !inputs || !outputs) {
        return myr_frz_miyura_step_batch(nullptr, inputs, outputs, count, out_first_error_index);
    }
    // Handles are unwrapped into a local array. A profile-3 handle becomes NULL there, so the backend meets it at
    // its own per-instance NULL check (phase one, ascending index), after its count / NULL / duplicate checks;
    // that NULL_POINTER at a profile-3 index is reported as 1.x INVALID_ARGUMENT. Unwrapping keeps pointer
    // identity (one wrapper per backend instance), so the backend's duplicate check sees the same equalities.
    // Up to kStack handles without heap allocation.
    constexpr uint32_t kStack = 256u;
    FrzInst* stack_buf[kStack];
    FrzInst** arr = stack_buf;
    if (count > kStack) {
        arr = new (std::nothrow) FrzInst*[count];
        if (!arr) {
            if (out_first_error_index) *out_first_error_index = UINT32_MAX;
            return MIYURA_V1_ERR_INTERNAL;
        }
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (!unwrap(instances[i], &arr[i])) arr[i] = nullptr;
    }
    uint32_t idx = UINT32_MAX;
    MiyuraV1Status st = myr_frz_miyura_step_batch(arr, inputs, outputs, count, &idx);
    if (st == MIYURA_V1_ERR_NULL_POINTER && idx < count && instances[idx] && !miyura::is_frozen_handle(instances[idx])) {
        st = MIYURA_V1_ERR_INVALID_ARGUMENT;
    }
    if (out_first_error_index) *out_first_error_index = idx;  // the backend writes it on every return
    if (arr != stack_buf) delete[] arr;
    return st;
}

MIYURA_V1_API MiyuraV1Status miyura_v1_read_output(const MiyuraInstance* instance, MiyuraV1FrameOutput* out) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_read_output(fi, out);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_query_state_size(const MiyuraInstance* instance, uint32_t* out_bytes) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_query_state_size(fi, out_bytes);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_save_state(const MiyuraInstance* instance, void* out_buffer,
                                                  uint32_t buffer_bytes) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_save_state(fi, out_buffer, buffer_bytes);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_load_state(MiyuraInstance* instance, const void* buffer,
                                                  uint32_t buffer_bytes) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_load_state(fi, buffer, buffer_bytes);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_compare_state(const MiyuraInstance* a, const MiyuraInstance* b,
                                                     uint8_t* out_equal) {
    MYR_UNWRAP(a, fa);
    MYR_UNWRAP(b, fb);
    return myr_frz_miyura_compare_state(fa, fb, out_equal);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_advance_time(MiyuraInstance* instance, float delta_seconds,
                                                    const MiyuraV1TimeAdvanceInput* input, MiyuraV1FrameOutput* out,
                                                    uint32_t* out_substeps_executed) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_advance_time(fi, delta_seconds, input, out, out_substeps_executed);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_validate_config(const MiyuraV1InstanceConfig* config, MiyuraV1ErrorDetail* out) {
    return myr_frz_miyura_validate_config(config, out);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_query_chain_info(const MiyuraInstance* instance, uint32_t chain_index,
                                                        MiyuraV1ChainInfo* out) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_query_chain_info(fi, chain_index, out);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_read_frame_stats(const MiyuraInstance* instance, int32_t chain_index,
                                                        MiyuraV1FrameStats* out) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_read_frame_stats(fi, chain_index, out);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_update_params(MiyuraInstance* instance, const MiyuraV1InstanceConfig* new_config,
                                                     MiyuraV1ErrorDetail* out_detail) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_update_params(fi, new_config, out_detail);
}

MIYURA_V1_API MiyuraV1Status miyura_v1_query_digests(const MiyuraInstance* instance, MiyuraV1DigestSet* out) {
    MYR_UNWRAP(instance, fi);
    return myr_frz_miyura_query_digests(fi, out);
}

}  // extern "C"
