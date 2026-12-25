// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "miyura/miyura.h"

#include "cloth/myr_cloth.h"
#include "common/myr_error.h"
#include "common/myr_fpenv.h"
#include "runtime/myr_api21.h"
#include "runtime/myr_frozen_bridge.h"
#include "runtime/myr_frame.h"
#include "state/myr_instance.h"
#include "state/myr_state_io.h"
#include "state/myr_stats.h"

#ifndef MIYURA_BUILD_ID
#  define MIYURA_BUILD_ID "miyura-0.1.2-unknown"
#endif

extern "C" {

MIYURA_API MiyuraStatus miyura_query_version(MiyuraVersionInfo* out) {
    if (!out) return MIYURA_ERR_INVALID_ARG;
    if (out->struct_size != sizeof(MiyuraVersionInfo)) return MIYURA_ERR_STRUCT_SIZE;
    out->abi_major = MIYURA_ABI_MAJOR;
    out->abi_minor = MIYURA_ABI_MINOR;
    out->patch = MIYURA_VERSION_PATCH;
    out->feature_flags = MIYURA_FEATURE_CHAIN_SOLVER | MIYURA_FEATURE_SWEPT_CCD |
                         MIYURA_FEATURE_UNIFIED_GROUND | MIYURA_FEATURE_SHEET_SOLVER |
                         miyura::kFeatureFlags21;
    out->reserved0 = 0u;
    out->build_id = MIYURA_BUILD_ID;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_create(const MiyuraModelDesc* desc, MiyuraInstance** out_inst) {
    // create_ex(profile 3, REFERENCE, no extensions, model = desc) without the error detail; the
    // checks keep the 2.0 order with the FP-environment check after the version.
    if (!desc || !out_inst) return MIYURA_ERR_INVALID_ARG;
    *out_inst = nullptr;
    MiyuraStatus st = miyura::validate_model_head(desc, nullptr);
    if (st != MIYURA_OK) return st;
    if (!miyura::fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    return miyura::create_native(desc, MIYURA_RUN_MODE_REFERENCE, nullptr, 0u, nullptr, out_inst, nullptr);
}

MIYURA_API MiyuraStatus miyura_destroy(MiyuraInstance* inst) {
    if (inst && miyura::is_frozen_handle(inst)) {  // destroy takes both families
        return miyura::frozen_destroy_handle(inst) ? MIYURA_OK : MIYURA_ERR_LEGACY_BACKEND_REJECTED;
    }
    miyura::destroy_instance(inst);
    return MIYURA_OK;
}

// the 2.0 entry points take profile-3 handles only; the family check follows the NULL checks of the first
// step and precedes every size check.
#define MYR_FAMILY_CHECK(inst) \
    if (miyura::is_frozen_handle(inst)) return MIYURA_ERR_WRONG_PROFILE_FAMILY

MIYURA_API MiyuraStatus miyura_reset(MiyuraInstance* inst,
                                     const MiyuraFrameInput* pose_input,
                                     uint32_t warmup_steps) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    if (!miyura::fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;  // item 3
    return miyura::run_reset(inst, pose_input, warmup_steps);
}

MIYURA_API MiyuraStatus miyura_warmup(MiyuraInstance* inst,
                                      const MiyuraFrameInput* pose_input,
                                      uint32_t steps) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    if (!miyura::fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;  // item 3
    return miyura::run_warmup(inst, pose_input, steps);
}

MIYURA_API MiyuraStatus miyura_step(MiyuraInstance* inst,
                                    const MiyuraFrameInput* input,
                                    MiyuraFrameOutput* output) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    if (!miyura::fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;  // item 3
    return miyura::run_step(inst, input, output);
}

MIYURA_API MiyuraStatus miyura_read_stats(const MiyuraInstance* inst,
                                          uint32_t body_kind,
                                          int32_t body_index,
                                          MiyuraFrameStats* out) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    return miyura::read_stats(inst, body_kind, body_index, out);
}

MIYURA_API MiyuraStatus miyura_snapshot_size(const MiyuraInstance* inst, size_t* out_bytes) {
    if (!inst || !out_bytes) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    return miyura::query_snapshot_size(inst, out_bytes);
}

MIYURA_API MiyuraStatus miyura_snapshot_save(const MiyuraInstance* inst,
                                             void* buf,
                                             size_t cap,
                                             size_t* out_written) {
    if (!inst || !buf) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    return miyura::save_snapshot(inst, buf, cap, out_written);
}

MIYURA_API MiyuraStatus miyura_snapshot_load(MiyuraInstance* inst,
                                             const void* buf,
                                             size_t size) {
    if (!inst || !buf) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    return miyura::load_snapshot(inst, buf, size);
}

MIYURA_API MiyuraStatus miyura_snapshot_load_ex(MiyuraInstance* inst, const void* buf, size_t size,
                                                MiyuraSnapshotLoadReport* report, MiyuraErrorInfo* err) {
    miyura::ErrDetail d;
    MiyuraStatus st;
    uint32_t format = 0u;
    bool params_differ = false;
    if (!inst || !buf) {
        st = miyura::efail(&d, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT);
    } else if (miyura::is_frozen_handle(inst)) {
        st = miyura::efail(&d, MIYURA_ERR_WRONG_PROFILE_FAMILY, MIYURA_STAGE_IDENTITY);
    } else if (report && report->struct_size != sizeof(MiyuraSnapshotLoadReport)) {
        st = miyura::efail(&d, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE,
                           MYR_OFF(MiyuraSnapshotLoadReport, struct_size));
    } else {
        st = miyura::load_snapshot(inst, buf, size, &d, &format, &params_differ);
    }
    if (st != MIYURA_OK) {
        miyura::write_error_info(err, st, d);
        return st;
    }
    if (report) {
        report->format = format;
        report->flags = params_differ ? MIYURA_LOAD_REPORT_PARAMS_DIFFER : 0u;
        report->reserved0 = 0u;
    }
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_read_sheet_debug_mesh(
    const MiyuraInstance* inst,
    uint32_t sheet_index,
    MiyuraSheetDebugParticle* out_particles, uint32_t particle_cap, uint32_t* out_particle_count,
    MiyuraSheetDebugEdge* out_edges, uint32_t edge_cap, uint32_t* out_edge_count) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    MYR_FAMILY_CHECK(inst);
    return miyura::read_sheet_debug_mesh(inst, sheet_index,
                                         out_particles, particle_cap, out_particle_count,
                                         out_edges, edge_cap, out_edge_count);
}

}  // extern "C"
