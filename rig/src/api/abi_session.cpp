// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <vector>

#include "api/abi_util.h"
#include "session/session.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

/* ------------------------------------------------------------------ session */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_config_default(MiyuraRigSessionConfig* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    default_session_config(*out);
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_step_options_default(MiyuraRigStepOptions* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    default_step_options(*out);
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create(const MiyuraRigContext* ctx, const MiyuraRigSessionConfig* cfg,
                                                         MiyuraRigSession** out_sess, MiyuraRigError* err) {
    if (!out_sess) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_sess = nullptr;
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    MiyuraRigSessionConfig def;
    if (!cfg) {
        default_session_config(def);
        cfg = &def;
    }
    Error e;
    MiyuraRigSession* s = nullptr;
    if (!session_make(ctx->c, *cfg, nullptr, s, e)) return report(err, e);
    *out_sess = s;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_destroy(MiyuraRigSession* sess) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    session_free(sess);
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_info(const MiyuraRigSession* sess, MiyuraRigSessionInfo* out) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigSessionInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const BuiltModel& m = sess->model;
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigSessionInfo);
    out->chain_count = m.chain_count;
    out->sheet_count = m.sheet_count;
    out->total_chain_nodes = m.total_chain_nodes;
    out->total_sheet_nodes = m.total_sheet_nodes;
    out->skeleton_bone_count = sess->bone_count;
    out->output_bone_count = static_cast<uint32_t>(m.out_rows.size());
    out->root_slot_count = static_cast<uint32_t>(m.root_slot_bone.size());
    out->collider_slot_count = static_cast<uint32_t>(m.collider_slot_bone.size());
    out->collider_count = static_cast<uint32_t>(m.colliders.size());
    out->state_bytes = sess->state_bytes;
    out->input_space = sess->cfg.input_space;
    out->quat_order = sess->conv.quat_order;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_output_bones(const MiyuraRigSession* sess, MiyuraRigOutputBone* out, size_t cap,
                                                                   size_t* needed) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    const std::vector<MiyuraRigOutputBone>& v = sess->out_info;
    if (needed) *needed = v.size();
    if (!out) return needed ? MIYURA_RIG_OK : MIYURA_RIG_ERR_NULL_POINTER;
    if (cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) out[i] = v[i];
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_ground(MiyuraRigSession* sess, const MiyuraRigGround* g, MiyuraRigError* err) {
    if (!sess) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Error e;
    if (!session_set_ground(*sess, g, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_step_online(MiyuraRigSession* sess, const void* in_matrices, const void* arm_world,
                                                              const MiyuraRigStepOptions* opts, float* out_local_quats,
                                                              float* out_local_pos, MiyuraRigError* err) {
    if (!sess || !in_matrices || !out_local_quats) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Error e;
    if (!session_step(*sess, in_matrices, arm_world, opts, out_local_quats, out_local_pos, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_warmup(MiyuraRigSession* sess, const void* in_matrices,
                                                        const void* arm_world, uint32_t steps, MiyuraRigError* err) {
    if (!sess || !in_matrices) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Error e;
    if (!session_warmup(*sess, in_matrices, arm_world, steps, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_read_extension_stats(const MiyuraRigSession* sess, uint32_t id,
                                                                       int32_t object, void* out, uint32_t size) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (size != 16u) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    bool enabled = false;
    for (const BuiltModel::ExtBlock& b : sess->model.ext) enabled = enabled || b.id == id;
    if (!enabled) return MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION;
    int32_t core = -1;  // discovered chain -> core chain (bodies [0, chain_count) are the core chains)
    if (object >= 0) {
        const BuiltModel& m = sess->model;
        for (uint32_t bi = 0; bi < m.chain_count && core < 0; ++bi)
            if (!m.bodies[bi].src_chains.empty() && m.bodies[bi].src_chains[0] == static_cast<uint32_t>(object))
                core = static_cast<int32_t>(bi);
        if (core < 0) return MIYURA_RIG_ERR_NOT_FOUND;  // not built, or a column of a sheet
    } else if (object != -1) {
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    // the rig records have the core layouts (both 16 B: counters, a float, flags)
    return map_core(miyura_read_extension_stats(sess->inst, id, core, out, size));
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_bake_offline(MiyuraRigSession* sess, const void* in_matrices_all,
                                                               const void* arm_world_all, const MiyuraRigStepOptions* opts_all,
                                                               uint32_t n_frames, float* out_local_quats_all, float* out_local_pos_all,
                                                               MiyuraRigError* err) {
    if (!sess || !in_matrices_all || !out_local_quats_all) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Error e;
    if (!session_bake(*sess, in_matrices_all, arm_world_all, opts_all, n_frames, out_local_quats_all, out_local_pos_all, e))
        return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

static_assert(sizeof(MiyuraRigX2Stats) == sizeof(MiyuraX2Stats) && sizeof(MiyuraRigX5Stats) == sizeof(MiyuraX5Stats) &&
                  sizeof(MiyuraRigX9Stats) == sizeof(MiyuraX9Stats) && sizeof(MiyuraRigX12Stats) == sizeof(MiyuraX12Stats),
              "rig extension statistics mirror the core records");

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_read_core_stats(const MiyuraRigSession* sess, uint32_t body_kind, int32_t body_index,
                                                                  void* out, uint32_t out_size, MiyuraRigError* err) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    if (out_size != sizeof(MiyuraFrameStats)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    MiyuraFrameStats* st = static_cast<MiyuraFrameStats*>(out);
    st->struct_size = sizeof(MiyuraFrameStats);
    const MiyuraStatus cs = miyura_read_stats(sess->inst, body_kind, body_index, st);
    if (cs != MIYURA_OK && err) {
        err->code = CODE_CORE_RUNTIME_ERROR;
        err->core_status = static_cast<int32_t>(cs);
        copy_cstr(err->message, sizeof(err->message), code_message(CODE_CORE_RUNTIME_ERROR));
    }
    return map_core(cs);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_size(const MiyuraRigSession* sess, size_t* out_bytes) {
    if (!sess || !out_bytes) return MIYURA_RIG_ERR_NULL_POINTER;
    const MiyuraStatus st = miyura_snapshot_size(sess->inst, out_bytes);
    if (st == MIYURA_OK) *out_bytes += nest_bytes(*sess);
    return map_core(st);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_save(const MiyuraRigSession* sess, void* buf, size_t cap, size_t* out_written) {
    if (!sess || !buf || !out_written) return MIYURA_RIG_ERR_NULL_POINTER;
    const size_t own = nest_bytes(*sess);
    const MiyuraStatus st = miyura_snapshot_save(sess->inst, buf, cap < own ? 0u : cap - own, out_written);
    if (st == MIYURA_ERR_BUFFER_TOO_SMALL) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    if (st == MIYURA_OK && own != 0u) {
        nest_save(*sess, static_cast<uint8_t*>(buf) + *out_written);
        *out_written += own;
    }
    return map_core(st);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_load(MiyuraRigSession* sess, const void* buf, size_t size) {
    if (!sess || !buf) return MIYURA_RIG_ERR_NULL_POINTER;
    const uint8_t* bytes = static_cast<const uint8_t*>(buf);
    size_t own = 0u;
    if (!nest_split(bytes, size, own)) return MIYURA_RIG_ERR_CORE_REJECTED;
    const MiyuraStatus st = miyura_snapshot_load(sess->inst, buf, size - own);
    if (st == MIYURA_OK) {  // the roots of the loaded pose are not in the snapshot: known again with the next substep
        sess->posed = false;
        sess->started = true;
        nest_load(*sess, bytes + (size - own), own);
    }
    return map_core(st);
}

/* ------------------------------------------------------------------ 2.1 */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create_ex(const MiyuraRigContext* ctx, const MiyuraRigSessionConfig* cfg,
                                                            const MiyuraRigSessionIdentity* identity,
                                                            MiyuraRigSession** out_sess, MiyuraRigError* err) {
    if (!out_sess) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_sess = nullptr;
    if (!ctx || !identity) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    if (identity->struct_size != sizeof(MiyuraRigSessionIdentity)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    // This version builds profile-3 sessions only (frozen-backend projects:).
    if (identity->profile_version != MIYURA_PROFILE_VERSION_3) return report_code(err, CODE_PROFILE_SELECTION, OBJ_SESSION);
    if (identity->reserved0 != 0u) {
        fill_code(err, CODE_PROFILE_SELECTION, OBJ_SESSION);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    // Count and pointer must agree both ways: either mismatch is the caller's, not the core's.
    if ((identity->extension_count > 0u) != (identity->extensions != nullptr)) {
        fill_code(err, CODE_EXTENSION_SELECTION, OBJ_SESSION);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    MiyuraRigSessionConfig def;
    if (!cfg) {
        default_session_config(def);
        cfg = &def;
    }
    Error e;
    MiyuraRigSession* s = nullptr;
    if (!session_make(ctx->c, *cfg, identity, s, e)) return report(err, e);  // core refusals: via the code
    *out_sess = s;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create_from_build(const MiyuraRigContext* ctx,
                                                                    const MiyuraRigSessionConfig* cfg,
                                                                    const MiyuraRigSessionBuildOptions* opts,
                                                                    MiyuraRigSession** out_sess, MiyuraRigError* err) {
    if (!out_sess) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_sess = nullptr;
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    SessionFromBuild fb;
    if (opts) {
        if (opts->struct_size != sizeof(MiyuraRigSessionBuildOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
        if (opts->flags != 0u || opts->reserved0 != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        if (opts->run_mode != MIYURA_RUN_MODE_REFERENCE && opts->run_mode != MIYURA_RUN_MODE_FAST)
            return report_code(err, CODE_PROFILE_SELECTION, OBJ_SESSION);
        fb.run_mode = opts->run_mode;
    }
    MiyuraRigSessionConfig def;
    if (!cfg) {
        default_session_config(def);
        cfg = &def;
    }
    Error e;
    MiyuraRigSession* s = nullptr;
    if (!session_make(ctx->c, *cfg, nullptr, s, e, &fb)) return report(err, e);
    *out_sess = s;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_update_params(MiyuraRigSession* sess, const MiyuraRigContext* ctx,
                                                                MiyuraRigError* err) {
    if (!sess || !ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    Error e;
    if (!session_update_params(*sess, ctx->c, e)) return report(err, e);
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_identity(const MiyuraRigSession* sess, MiyuraInstanceIdentity* out) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraInstanceIdentity)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return map_core(miyura_query_identity(sess->inst, out));
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_digests(const MiyuraRigSession* sess, MiyuraDigestSet* out) {
    if (!sess || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraDigestSet)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return map_core(miyura_query_digests(sess->inst, out));
}

}  // extern "C"
