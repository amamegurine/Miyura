// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <new>

#include "core/myr_ext.h"
#include "core/myr_fpenv.h"
#include "core/myr_frame.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "core/myr_stages.h"
#include "core/myr_state_io.h"
#include "core/myr_stats.h"
#include "core/myr_update.h"
#include "miyura/miyura.h"

#ifndef MIYURA_BUILD_ID
#  define MIYURA_BUILD_ID "miyura-dev"
#endif

using namespace miyura;

namespace {

constexpr uint32_t SZ_VERSION = 40, SZ_LAYOUT = 32, SZ_WARM_IN = 64;
constexpr uint32_t SZ_FRAME_IN = 80, SZ_FRAME_IN_V11 = 96, SZ_ADV_IN = 72, SZ_ADV_IN_V11 = 88;
constexpr uint32_t SZ_ERROR_DETAIL = 36, SZ_CHAIN_INFO = 60, SZ_FRAME_STATS = 72, SZ_DIGEST_SET = 164;

const uint32_t kSupportedProfiles[2] = {MIYURA_PROFILE_VERSION_1, MIYURA_PROFILE_VERSION_2};
const char kBuildId[] = MIYURA_BUILD_ID;

#define TRY(expr)                              \
    do {                                       \
        MiyuraStatus st_ = (expr);             \
        if (st_ != MIYURA_OK) return st_;      \
    } while (0)

inline float normalize_zero(float v) { return (k::bits_of(v) == 0x80000000u) ? 0.0f : v; }

MiyuraStatus compute_step(MiyuraInstance* inst, const FrameView& f, const KernelOpts& o0) {
    std::memcpy(inst->candidate, inst->state, inst->state_bytes);
    stats_begin(inst, MIYURA_STATS_SOURCE_STEP);
    KernelOpts o = o0;
    o.stats = inst->stats_candidate.chains;
    StateView cand = make_state_view(inst->layout, inst->candidate);
    if (*cand.deferred_warmup > 0) {
        run_warmup(inst, inst->candidate, f, static_cast<uint32_t>(*cand.deferred_warmup));
        *cand.deferred_warmup = 0;
    }
    step_kernel(inst, inst->candidate, f, o);
    if (!state_all_finite(inst, inst->candidate)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
    return MIYURA_OK;
}

void commit_candidate(MiyuraInstance* inst, MiyuraFrameOutput* out) {
    std::memcpy(inst->state, inst->candidate, inst->state_bytes);
    stats_commit(inst, 1u, *make_state_view(inst->layout, inst->state).completed_steps);
    if (out) write_output(inst, inst->state, out);
}

MiyuraStatus step_check_pre(MiyuraInstance* instance, const MiyuraFrameInput* input, MiyuraFrameOutput* out,
                            FrameView* f) {
    if (instance == nullptr || input == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    *f = FrameView{};
    if (input->struct_size >= SZ_FRAME_IN) {
        *f = view_of(input);
        TRY(frame_null(*f));
    }
    TRY(output_null(instance, out));
    if (!channel_struct_size_ok(input, input->struct_size, SZ_FRAME_IN, SZ_FRAME_IN_V11))
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    TRY(frame_size(*f));
    TRY(output_size(out));
    TRY(output_capacity(instance, out));
    return MIYURA_OK;
}

MiyuraStatus step_check_post(MiyuraInstance* instance, const FrameView& f, bool* skip) {
    *skip = false;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    if (f.skip > 1) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    if (f.skip == 1) {
        *skip = true;
        return MIYURA_OK;
    }
    StateView live = make_state_view(instance->layout, instance->state);
    return frame_content(instance, f, *live.completed_steps, *live.deferred_warmup, true);
}

KernelOpts step_opts(const FrameView& f) {
    KernelOpts o;
    o.dt = normalize_zero(f.dt);
    o.pause = f.pause;
    return o;
}

}

extern "C" {

MIYURA_API MiyuraStatus miyura_query_version(MiyuraVersionInfo* out_info) {
    if (out_info == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (out_info->struct_size < SZ_VERSION) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    out_info->abi_major = MIYURA_ABI_MAJOR;
    out_info->abi_minor = MIYURA_ABI_MINOR;
    out_info->supported_profile_count = 2;
    uint32_t ext_count = 0;
    const MiyuraExtensionVersion* ext_list = ext::supported_list(&ext_count);
    out_info->supported_extension_count = ext_count;
    out_info->supported_profiles = kSupportedProfiles;
    out_info->supported_extensions = ext_count ? ext_list : nullptr;
    out_info->build_id = kBuildId;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_query_instance_layout(const MiyuraInstance* instance, MiyuraInstanceLayout* out_layout) {
    if (instance == nullptr || out_layout == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (out_layout->struct_size < SZ_LAYOUT) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    const Model& m = instance->model;
    out_layout->chain_count = m.M;
    out_layout->external_parent_count = m.M_ext;
    out_layout->collision_bone_count = m.n_bones;
    out_layout->total_node_count = m.total_nodes;
    out_layout->total_terminal_count = m.total_terminals;
    out_layout->state_bytes = snapshot_size(instance);
    out_layout->reserved = 0;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_compute_model_digest(const MiyuraModelDesc* model, uint32_t profile_version,
                                                    uint8_t out_digest[32]) {
    ModelCounts counts;
    TRY(validate_model_for_digest(model, profile_version, out_digest, &counts));
    compute_model_digest(model, profile_version, out_digest);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_create(const MiyuraInstanceConfig* config, MiyuraInstance** out_instance) {
    ModelCounts counts{};
    MiyuraStatus st = validate_create_config(config, out_instance, &counts, nullptr);
    if (st != MIYURA_OK) {
        if (out_instance) *out_instance = nullptr;
        return st;
    }
    MiyuraInstance* inst = instance_create(config, counts);
    if (inst == nullptr) {
        *out_instance = nullptr;
        return MIYURA_ERR_INTERNAL;
    }
    *out_instance = inst;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_destroy(MiyuraInstance* instance) {
    if (instance == nullptr) return MIYURA_OK;
    if (!guard_acquire(instance)) return MIYURA_ERR_INSTANCE_IN_USE;
    instance_destroy(instance);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_warmup(MiyuraInstance* instance, const MiyuraWarmupInput* input, uint32_t rounds,
                                      MiyuraFrameOutput* out_optional) {
    if (instance == nullptr || input == nullptr) return MIYURA_ERR_NULL_POINTER;
    FrameView f{};
    if (input->struct_size >= SZ_WARM_IN) {
        f = view_of(input);
        TRY(frame_null(f));
    }
    if (out_optional) TRY(output_null(instance, out_optional));
    if (input->struct_size < SZ_WARM_IN || !tail_zero(input, SZ_WARM_IN)) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    TRY(frame_size(f));
    if (out_optional) TRY(output_size(out_optional));
    if (out_optional) TRY(output_capacity(instance, out_optional));
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    if (rounds > MIYURA_MAX_WARMUP_ROUNDS) return MIYURA_ERR_LIMIT_EXCEEDED;
    StateView live = make_state_view(instance->layout, instance->state);
    TRY(frame_content(instance, f, *live.completed_steps, 0, false));
    std::memcpy(instance->candidate, instance->state, instance->state_bytes);
    run_warmup(instance, instance->candidate, f, rounds);
    if (!state_all_finite(instance, instance->candidate)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
    std::memcpy(instance->state, instance->candidate, instance->state_bytes);
    stats_reset_committed(instance, MIYURA_STATS_SOURCE_WARMUP,
                          *make_state_view(instance->layout, instance->state).completed_steps);
    if (out_optional) write_output(instance, instance->state, out_optional);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_set_deferred_warmup(MiyuraInstance* instance, int32_t rounds) {
    if (instance == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (rounds > static_cast<int32_t>(MIYURA_MAX_WARMUP_ROUNDS)) return MIYURA_ERR_LIMIT_EXCEEDED;
    StateView sv = make_state_view(instance->layout, instance->state);
    *sv.deferred_warmup = rounds;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_get_deferred_warmup(const MiyuraInstance* instance, int32_t* out_rounds) {
    if (instance == nullptr || out_rounds == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    StateView sv = make_state_view(instance->layout, instance->state);
    *out_rounds = *sv.deferred_warmup;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_step(MiyuraInstance* instance, const MiyuraFrameInput* input, MiyuraFrameOutput* out) {
    FrameView f;
    TRY(step_check_pre(instance, input, out, &f));
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    bool skip;
    TRY(step_check_post(instance, f, &skip));
    if (skip) {
        write_output(instance, instance->state, out);
        return MIYURA_OK;
    }
    TRY(compute_step(instance, f, step_opts(f)));
    commit_candidate(instance, out);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_step_batch(MiyuraInstance* const* instances, const MiyuraFrameInput* inputs,
                                          MiyuraFrameOutput* outputs, uint32_t count,
                                          uint32_t* out_first_error_index) {
    auto fail = [out_first_error_index](MiyuraStatus st, uint32_t idx) {
        if (out_first_error_index) *out_first_error_index = idx;
        return st;
    };
    if (count == 0) return fail(MIYURA_ERR_INVALID_ARGUMENT, UINT32_MAX);
    if (instances == nullptr || inputs == nullptr || outputs == nullptr) return fail(MIYURA_ERR_NULL_POINTER, UINT32_MAX);
    for (uint32_t j = 1; j < count; ++j) {
        if (instances[j] == nullptr) continue;
        for (uint32_t i = 0; i < j; ++i)
            if (instances[i] == instances[j]) return fail(MIYURA_ERR_DUPLICATE_HANDLE, j);
    }
    uint32_t held = 0;
    auto release = [&]() {
        for (uint32_t i = 0; i < held; ++i) guard_release(instances[i]);
    };
    for (uint32_t i = 0; i < count; ++i) {
        FrameView fv;
        MiyuraStatus st = step_check_pre(instances[i], &inputs[i], &outputs[i], &fv);
        if (st != MIYURA_OK) { release(); return fail(st, i); }
        if (!guard_acquire(instances[i])) { release(); return fail(MIYURA_ERR_INSTANCE_IN_USE, i); }
        held = i + 1;
        bool sk;
        st = step_check_post(instances[i], fv, &sk);
        if (st != MIYURA_OK) { release(); return fail(st, i); }
    }
    for (uint32_t i = 0; i < count; ++i) {
        const FrameView fv = view_of(&inputs[i]);
        if (fv.skip == 1) continue;
        MiyuraStatus st = compute_step(instances[i], fv, step_opts(fv));
        if (st != MIYURA_OK) { release(); return fail(st, i); }
    }
    for (uint32_t i = 0; i < count; ++i) {
        if (view_of(&inputs[i]).skip == 1) write_output(instances[i], instances[i]->state, &outputs[i]);
        else commit_candidate(instances[i], &outputs[i]);
    }
    release();
    return fail(MIYURA_OK, UINT32_MAX);
}

MIYURA_API MiyuraStatus miyura_read_output(const MiyuraInstance* instance, MiyuraFrameOutput* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    TRY(output_null(instance, out));
    TRY(output_size(out));
    TRY(output_capacity(instance, out));
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    write_output(instance, instance->state, out);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_query_state_size(const MiyuraInstance* instance, uint32_t* out_bytes) {
    if (instance == nullptr || out_bytes == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    *out_bytes = snapshot_size(instance);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_save_state(const MiyuraInstance* instance, void* out_buffer, uint32_t buffer_bytes) {
    if (instance == nullptr || out_buffer == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (buffer_bytes < snapshot_size(instance)) return MIYURA_ERR_BUFFER_TOO_SMALL;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    snapshot_write(instance, static_cast<uint8_t*>(out_buffer));
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_load_state(MiyuraInstance* instance, const void* buffer, uint32_t buffer_bytes) {
    if (instance == nullptr || buffer == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    MiyuraStatus lst = snapshot_load(instance, static_cast<const uint8_t*>(buffer), buffer_bytes);
    if (lst == MIYURA_OK)
        stats_reset_committed(instance, MIYURA_STATS_SOURCE_LOAD_STATE,
                              *make_state_view(instance->layout, instance->state).completed_steps);
    return lst;
}

MIYURA_API MiyuraStatus miyura_compare_state(const MiyuraInstance* a, const MiyuraInstance* b, uint8_t* out_equal) {
    if (a == nullptr || b == nullptr || out_equal == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (a == b) {
        GuardScope g(a);
        if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
        *out_equal = 1;
        return MIYURA_OK;
    }
    GuardScope ga(a);
    if (!ga.held) return MIYURA_ERR_INSTANCE_IN_USE;
    GuardScope gb(b);
    if (!gb.held) return MIYURA_ERR_INSTANCE_IN_USE;
    bool same_sel = (a->ext.count == b->ext.count);
    for (uint32_t i = 0; same_sel && i < a->ext.count; ++i)
        same_sel = (a->ext.slots[i].d->id == b->ext.slots[i].d->id &&
                    a->ext.slots[i].d->version == b->ext.slots[i].d->version);
    *out_equal =
        (same_sel && a->state_bytes == b->state_bytes && std::memcmp(a->state, b->state, a->state_bytes) == 0) ? 1 : 0;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_advance_time(MiyuraInstance* instance, float delta_seconds,
                                            const MiyuraTimeAdvanceInput* input, MiyuraFrameOutput* out,
                                            uint32_t* out_substeps_executed) {
    if (instance == nullptr || input == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    FrameView f{};
    if (input->struct_size >= SZ_ADV_IN) {
        f = view_of(input);
        TRY(frame_null(f));
    }
    TRY(output_null(instance, out));
    if (!channel_struct_size_ok(input, input->struct_size, SZ_ADV_IN, SZ_ADV_IN_V11))
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    TRY(frame_size(f));
    TRY(output_size(out));
    TRY(output_capacity(instance, out));
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    if (instance->ta.policy == MIYURA_TIME_POLICY_MANUAL_ONLY) return MIYURA_ERR_INVALID_ARGUMENT;
    if (f.skip > 1) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    if (f.skip == 1) {
        write_output(instance, instance->state, out);
        if (out_substeps_executed) *out_substeps_executed = 0;
        return MIYURA_OK;
    }
    f.dt = delta_seconds;
    StateView live = make_state_view(instance->layout, instance->state);
    TRY(frame_content(instance, f, *live.completed_steps, *live.deferred_warmup, false));
    return time_adapter_run(instance, f, out, out_substeps_executed);
}

MIYURA_API MiyuraStatus miyura_validate_config(const MiyuraInstanceConfig* config, MiyuraErrorDetail* out) {
    Diag dg;
    const bool out_small = (out != nullptr && out->struct_size < SZ_ERROR_DETAIL);
    MiyuraStatus st = validate_config(config, &dg, nullptr, out_small);
    if (out != nullptr && !out_small) {
        if (st == MIYURA_OK) dg = Diag{};
        dg.status = st;
        diag_write(dg, out);
    }
    return st;
}

MIYURA_API MiyuraStatus miyura_query_chain_info(const MiyuraInstance* instance, uint32_t chain_index,
                                                MiyuraChainInfo* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (out->struct_size < SZ_CHAIN_INFO) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    const Model& m = instance->model;
    if (chain_index >= m.M) return MIYURA_ERR_INVALID_ARGUMENT;
    const ChainParam& ch = m.chains[chain_index];
    uint32_t comp_total = 0, orient_n = 0;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const NodeParam& np = m.node(chain_index, i);
        comp_total += np.comp_count;
        if (np.orient_enabled == 1) ++orient_n;
    }
    out->chain_index = chain_index;
    out->first_node_index = ch.flat;
    out->node_count = ch.N;
    out->terminal_index = ch.has_terminal ? static_cast<uint32_t>(ch.terminal_index) : MIYURA_INDEX_NONE;
    out->external_parent_index = ch.has_ext ? ch.ext_index : MIYURA_INDEX_NONE;
    if (ch.has_ext) {
        out->parent_chain_index = -1;
        out->parent_node_index = -1;
        out->parent_is_terminal = 0;
    } else {
        out->parent_chain_index = static_cast<int32_t>(ch.parent.chain);
        out->parent_node_index = static_cast<int32_t>(ch.parent.is_terminal ? 0u : ch.parent.node);
        out->parent_is_terminal = ch.parent.is_terminal;
    }
    out->target_chain_index = ch.target;
    out->primary_collider_count = ch.prim_count;
    out->secondary_env_collider_count = ch.sec_count;
    out->companion_total = comp_total;
    out->orient_ref_count = orient_n;
    out->has_external_parent = ch.has_ext;
    out->has_terminal_bone = ch.has_terminal;
    out->collision_mode = ch.collision_mode;
    out->compute_mode = ch.compute_mode;
    out->pipeline = ch.in_group ? MIYURA_PIPELINE_GROUP : MIYURA_PIPELINE_SINGLE_CHAIN;
    out->first_pass_priority = ch.first_pass;
    out->stage_a_refresh_matrices = ch.stage_a_refresh;
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_read_frame_stats(const MiyuraInstance* instance, int32_t chain_index,
                                                MiyuraFrameStats* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (out->struct_size < SZ_FRAME_STATS) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (chain_index < -1 || chain_index >= static_cast<int32_t>(instance->model.M))
        return MIYURA_ERR_INVALID_ARGUMENT;
    stats_write(instance, chain_index, out);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_update_params(MiyuraInstance* instance, const MiyuraInstanceConfig* new_config,
                                             MiyuraErrorDetail* out_detail) {
    if (instance == nullptr) return MIYURA_ERR_NULL_POINTER;
    Diag dg;
    const bool out_small = (out_detail != nullptr && out_detail->struct_size < SZ_ERROR_DETAIL);
    auto finish = [&](MiyuraStatus st) {
        if (out_detail != nullptr && !out_small) {
            if (st == MIYURA_OK) dg = Diag{};
            dg.status = st;
            diag_write(dg, out_detail);
        }
        return st;
    };
    MiyuraStatus st = validate_config_pre(new_config, &dg, out_small);
    if (st != MIYURA_OK) return finish(st);
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    st = validate_config_content(new_config, &dg, nullptr);
    if (st == MIYURA_OK) st = update_params_apply(instance, new_config, &dg);
    return finish(st);
}

MIYURA_API MiyuraStatus miyura_query_digests(const MiyuraInstance* instance, MiyuraDigestSet* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    if (out->struct_size < SZ_DIGEST_SET) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    const DigestCache& d = instance->digests;
    std::memcpy(out->model_digest, d.model_digest, 32);
    std::memcpy(out->config_ext_digest, d.config_ext_digest, 32);
    std::memcpy(out->topology_digest, d.topology_digest, 32);
    std::memcpy(out->config_topology_digest, d.config_topology_digest, 32);
    std::memcpy(out->params_digest, d.params_digest, 32);
    return MIYURA_OK;
}

}
