// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 公开 C ABI 入口与统一调用框架（分阶段校验、失败零写入、提交前一次性非有限检查）。
// 计算入口的共同骨架：
//   ① 空指针 → ② 结构体大小 → ③ 版本 → ④ 输出容量 → ⑤ 并发守卫 → ⑥ 浮点环境 → ⑦ 入口标量
//   → ⑧ 跳过短路 → ⑨ 内容校验 → ⑩ 在候选状态块上计算、检查非有限数、一次性提交并写输出。
// 任一阶段失败：现行状态块与全部输出参数保持调用前字节（候选块是私有工作区）。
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
// v1.1：MiyuraFrameInput 接受 80（旧）或 >= 96；MiyuraTimeAdvanceInput 接受 72（旧）或 >= 88
constexpr uint32_t SZ_FRAME_IN = 80, SZ_FRAME_IN_V11 = 96, SZ_ADV_IN = 72, SZ_ADV_IN_V11 = 88;
constexpr uint32_t SZ_ERROR_DETAIL = 36, SZ_CHAIN_INFO = 60, SZ_FRAME_STATS = 72, SZ_DIGEST_SET = 164;

const uint32_t kSupportedProfiles[2] = {MIYURA_PROFILE_VERSION_1, MIYURA_PROFILE_VERSION_2};
const char kBuildId[] = MIYURA_BUILD_ID;

#define TRY(expr)                              \
    do {                                       \
        MiyuraStatus st_ = (expr);             \
        if (st_ != MIYURA_OK) return st_;      \
    } while (0)

// 负零规范化
inline float normalize_zero(float v) { return (k::bits_of(v) == 0x80000000u) ? 0.0f : v; }

// ⑩：在候选状态块上运行帧内核，通过检查后一次性提交
// deferred_rounds > 0 时先在候选块上按规格完成延迟预热并清零计数（与本帧步进构成一次原子操作）
MiyuraStatus compute_step(MiyuraInstance* inst, const FrameView& f, const KernelOpts& o0) {
    std::memcpy(inst->candidate, inst->state, inst->state_bytes);
    stats_begin(inst, MIYURA_STATS_SOURCE_STEP);  // 候选帧统计记录（延迟预热轮不计数，run_warmup 使用空计数指针）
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

// miyura_step 一行的 ① ② ④（守卫之前）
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

// miyura_step 一行的 ⑥ ⑦ ⑧ ⑨（守卫已持有）。*skip 为真表示 ⑧ 短路成功。
MiyuraStatus step_check_post(MiyuraInstance* instance, const FrameView& f, bool* skip) {
    *skip = false;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;  // 两种运行模式都校验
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

}  // namespace

extern "C" {

// ----------------------------------------------------------------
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

// ----------------------------------------------------------------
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
    out_layout->state_bytes = snapshot_size(instance);  // 128 + 基础区 + 扩展区 + 112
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

// ----------------------------------------------------------------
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

// ----------------------------------------------------------------
MIYURA_API MiyuraStatus miyura_destroy(MiyuraInstance* instance) {
    if (instance == nullptr) return MIYURA_OK;
    if (!guard_acquire(instance)) return MIYURA_ERR_INSTANCE_IN_USE;
    instance_destroy(instance);
    return MIYURA_OK;
}

// ----------------------------------------------------------------
MIYURA_API MiyuraStatus miyura_warmup(MiyuraInstance* instance, const MiyuraWarmupInput* input, uint32_t rounds,
                                      MiyuraFrameOutput* out_optional) {
    // ①（out_optional 可空）
    if (instance == nullptr || input == nullptr) return MIYURA_ERR_NULL_POINTER;
    FrameView f{};
    if (input->struct_size >= SZ_WARM_IN) {
        f = view_of(input);
        TRY(frame_null(f));
    }
    if (out_optional) TRY(output_null(instance, out_optional));
    // ②
    if (input->struct_size < SZ_WARM_IN || !tail_zero(input, SZ_WARM_IN)) return MIYURA_ERR_INVALID_STRUCT_SIZE;
    TRY(frame_size(f));
    if (out_optional) TRY(output_size(out_optional));
    // ④
    if (out_optional) TRY(output_capacity(instance, out_optional));
    // ⑤ ⑥
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    // ⑦
    if (rounds > MIYURA_MAX_WARMUP_ROUNDS) return MIYURA_ERR_LIMIT_EXCEEDED;
    // ⑨ (b)(c)(d)(f)(g)：预热不读延迟预热计数，传 0 使不适用
    StateView live = make_state_view(instance->layout, instance->state);
    TRY(frame_content(instance, f, *live.completed_steps, 0, false));
    // ⑩
    std::memcpy(instance->candidate, instance->state, instance->state_bytes);
    run_warmup(instance, instance->candidate, f, rounds);
    if (!state_all_finite(instance, instance->candidate)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
    std::memcpy(instance->state, instance->candidate, instance->state_bytes);
    // miyura_warmup 成功后清零记录，source = 3，internal_steps = 0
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
    *sv.deferred_warmup = rounds;  // rounds <= 0 原样存入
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

// ----------------------------------------------------------------
MIYURA_API MiyuraStatus miyura_step(MiyuraInstance* instance, const MiyuraFrameInput* input, MiyuraFrameOutput* out) {
    FrameView f;
    TRY(step_check_pre(instance, input, out, &f));  // ① ② ④
    GuardScope g(instance);                         // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    bool skip;
    TRY(step_check_post(instance, f, &skip));       // ⑥ ⑦ ⑧ ⑨
    if (skip) {
        write_output(instance, instance->state, out);
        return MIYURA_OK;
    }
    TRY(compute_step(instance, f, step_opts(f)));   // ⑩（含延迟预热消费）
    commit_candidate(instance, out);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_step_batch(MiyuraInstance* const* instances, const MiyuraFrameInput* inputs,
                                          MiyuraFrameOutput* outputs, uint32_t count,
                                          uint32_t* out_first_error_index) {
    auto fail = [out_first_error_index](MiyuraStatus st, uint32_t idx) {
        if (out_first_error_index) *out_first_error_index = idx;  // 例外 2
        return st;
    };
    if (count == 0) return fail(MIYURA_ERR_INVALID_ARGUMENT, UINT32_MAX);
    if (instances == nullptr || inputs == nullptr || outputs == nullptr) return fail(MIYURA_ERR_NULL_POINTER, UINT32_MAX);
    // 最小的 j，使存在 i < j 且 instances[j] == instances[i]（只对非空句柄判重）
    for (uint32_t j = 1; j < count; ++j) {
        if (instances[j] == nullptr) continue;
        for (uint32_t i = 0; i < j; ++i)
            if (instances[i] == instances[j]) return fail(MIYURA_ERR_DUPLICATE_HANDLE, j);
    }
    // 第一阶段：按下标升序对每个实例执行 miyura_step 一行的 ① 至 ⑨；守卫持有到结束
    // 零堆分配：帧视图为输入的纯函数，第二阶段由 view_of 重建；skip 标志即 view.skip == 1。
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
    // 第二阶段：按下标升序在各自候选块上计算（⑩），任一失败整批回滚
    for (uint32_t i = 0; i < count; ++i) {
        const FrameView fv = view_of(&inputs[i]);
        if (fv.skip == 1) continue;
        MiyuraStatus st = compute_step(instances[i], fv, step_opts(fv));
        if (st != MIYURA_OK) { release(); return fail(st, i); }
    }
    // 全部成功：一次性提交并写出
    for (uint32_t i = 0; i < count; ++i) {
        if (view_of(&inputs[i]).skip == 1) write_output(instances[i], instances[i]->state, &outputs[i]);
        else commit_candidate(instances[i], &outputs[i]);
    }
    release();
    return fail(MIYURA_OK, UINT32_MAX);
}

// ----------------------------------------------------------------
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

// ----------------------------------------------------------------
MIYURA_API MiyuraStatus miyura_query_state_size(const MiyuraInstance* instance, uint32_t* out_bytes) {
    if (instance == nullptr || out_bytes == nullptr) return MIYURA_ERR_NULL_POINTER;
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    *out_bytes = snapshot_size(instance);
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_save_state(const MiyuraInstance* instance, void* out_buffer, uint32_t buffer_bytes) {
    if (instance == nullptr || out_buffer == nullptr) return MIYURA_ERR_NULL_POINTER;  // ①
    if (buffer_bytes < snapshot_size(instance)) return MIYURA_ERR_BUFFER_TOO_SMALL;   // ④
    GuardScope g(instance);                                                           // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    snapshot_write(instance, static_cast<uint8_t*>(out_buffer));
    return MIYURA_OK;
}

MIYURA_API MiyuraStatus miyura_load_state(MiyuraInstance* instance, const void* buffer, uint32_t buffer_bytes) {
    if (instance == nullptr || buffer == nullptr) return MIYURA_ERR_NULL_POINTER;  // ①
    GuardScope g(instance);                                                       // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    MiyuraStatus lst = snapshot_load(instance, static_cast<const uint8_t*>(buffer), buffer_bytes);
    if (lst == MIYURA_OK)  // 成功清零记录并置 source = 4，completed_steps_at_record 为恢复步数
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
    GuardScope ga(a);  // 依次非阻塞获取，失败即释放已获守卫
    if (!ga.held) return MIYURA_ERR_INSTANCE_IN_USE;
    GuardScope gb(b);
    if (!gb.held) return MIYURA_ERR_INSTANCE_IN_USE;
    // 逐位比较整个状态块（基础区 + 扩展私有状态；不含元信息区与当前参数）；
    // 扩展选择不同的两实例得 0（编号/版本序列不同；状态字节数不同亦为 0）
    bool same_sel = (a->ext.count == b->ext.count);
    for (uint32_t i = 0; same_sel && i < a->ext.count; ++i)
        same_sel = (a->ext.slots[i].d->id == b->ext.slots[i].d->id &&
                    a->ext.slots[i].d->version == b->ext.slots[i].d->version);
    *out_equal =
        (same_sel && a->state_bytes == b->state_bytes && std::memcmp(a->state, b->state, a->state_bytes) == 0) ? 1 : 0;
    return MIYURA_OK;
}

// ----------------------------------------------------------------
MIYURA_API MiyuraStatus miyura_advance_time(MiyuraInstance* instance, float delta_seconds,
                                            const MiyuraTimeAdvanceInput* input, MiyuraFrameOutput* out,
                                            uint32_t* out_substeps_executed) {
    // ①（out_substeps_executed 可空）
    if (instance == nullptr || input == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;
    FrameView f{};
    if (input->struct_size >= SZ_ADV_IN) {
        f = view_of(input);
        TRY(frame_null(f));
    }
    TRY(output_null(instance, out));
    // ②
    if (!channel_struct_size_ok(input, input->struct_size, SZ_ADV_IN, SZ_ADV_IN_V11))
        return MIYURA_ERR_INVALID_STRUCT_SIZE;
    TRY(frame_size(f));
    TRY(output_size(out));
    // ④ ⑤ ⑥
    TRY(output_capacity(instance, out));
    GuardScope g(instance);
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (!fp_env_ok()) return MIYURA_ERR_INCOMPATIBLE_FP_ENV;
    // ⑦ 先策略、再 skip
    if (instance->ta.policy == MIYURA_TIME_POLICY_MANUAL_ONLY) return MIYURA_ERR_INVALID_ARGUMENT;
    if (f.skip > 1) return MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM;
    // ⑧
    if (f.skip == 1) {
        write_output(instance, instance->state, out);
        if (out_substeps_executed) *out_substeps_executed = 0;
        return MIYURA_OK;
    }
    // ⑨ (b)(c)(d)(f)(g)：无 (a)；delta_seconds 于 (f)
    f.dt = delta_seconds;
    StateView live = make_state_view(instance->layout, instance->state);
    TRY(frame_content(instance, f, *live.completed_steps, *live.deferred_warmup, false));
    // ⑩
    return time_adapter_run(instance, f, out, out_substeps_executed);
}

// ---------------------------------------------------------------- v1.1 新增入口
// 与 miyura_create 同序校验；无句柄、无守卫、不分配、不读时钟、不做检查。
MIYURA_API MiyuraStatus miyura_validate_config(const MiyuraInstanceConfig* config, MiyuraErrorDetail* out) {
    Diag dg;
    const bool out_small = (out != nullptr && out->struct_size < SZ_ERROR_DETAIL);
    MiyuraStatus st = validate_config(config, &dg, nullptr, out_small);
    // out 合法（NULL 或 >= 36）时，所有配置裁决（含 OK）写完整有效区；非法 out 绝不写
    if (out != nullptr && !out_small) {
        if (st == MIYURA_OK) dg = Diag{};  // status 0、各索引 -1、field_code 0、stage/substage 0
        dg.status = st;
        diag_write(dg, out);
    }
    return st;
}

MIYURA_API MiyuraStatus miyura_query_chain_info(const MiyuraInstance* instance, uint32_t chain_index,
                                                MiyuraChainInfo* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;           // ①
    if (out->struct_size < SZ_CHAIN_INFO) return MIYURA_ERR_INVALID_STRUCT_SIZE;         // ②
    GuardScope g(instance);                                                              // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    const Model& m = instance->model;
    if (chain_index >= m.M) return MIYURA_ERR_INVALID_ARGUMENT;                          // ⑦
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
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;           // ①
    if (out->struct_size < SZ_FRAME_STATS) return MIYURA_ERR_INVALID_STRUCT_SIZE;        // ②
    GuardScope g(instance);                                                              // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    if (chain_index < -1 || chain_index >= static_cast<int32_t>(instance->model.M))      // ⑦
        return MIYURA_ERR_INVALID_ARGUMENT;
    stats_write(instance, chain_index, out);  // struct_size >= 208 写 208 字节，>= 192 写 192 字节，否则只写前 72 字节
    return MIYURA_OK;
}

// 无重置参数热更新。
// 校验序：① instance 空 → NULL_POINTER（不写 out_detail）；new_config 及内部指针 → ② out_detail（非空时 >= 36）
// 再 new_config 全部 struct_size → ③ → ⑤ 并发守卫（冲突 INSTANCE_IN_USE，不写 out_detail）→ ⑨(b)..(h) → ⑨(j)。
// out_detail 写出：instance != NULL、out_detail != NULL 且 struct_size >= 36，且返回码是对 new_config 的裁决
// 时写完整有效区；INSTANCE_IN_USE、struct_size < 36 绝不写。
MIYURA_API MiyuraStatus miyura_update_params(MiyuraInstance* instance, const MiyuraInstanceConfig* new_config,
                                             MiyuraErrorDetail* out_detail) {
    if (instance == nullptr) return MIYURA_ERR_NULL_POINTER;  // ① 且严禁写 *out_detail
    Diag dg;
    const bool out_small = (out_detail != nullptr && out_detail->struct_size < SZ_ERROR_DETAIL);
    auto finish = [&](MiyuraStatus st) {
        if (out_detail != nullptr && !out_small) {
            if (st == MIYURA_OK) dg = Diag{};  // 成功写全 -1 / 0
            dg.status = st;
            diag_write(dg, out_detail);
        }
        return st;
    };
    MiyuraStatus st = validate_config_pre(new_config, &dg, out_small);  // ① ② ③
    if (st != MIYURA_OK) return finish(st);
    GuardScope g(instance);                                             // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    st = validate_config_content(new_config, &dg, nullptr);             // ⑨(b)..(h)
    if (st == MIYURA_OK) st = update_params_apply(instance, new_config, &dg);  // ⑨(j) 与提交
    return finish(st);
}

MIYURA_API MiyuraStatus miyura_query_digests(const MiyuraInstance* instance, MiyuraDigestSet* out) {
    if (instance == nullptr || out == nullptr) return MIYURA_ERR_NULL_POINTER;     // ①
    if (out->struct_size < SZ_DIGEST_SET) return MIYURA_ERR_INVALID_STRUCT_SIZE;   // ②
    GuardScope g(instance);                                                        // ⑤
    if (!g.held) return MIYURA_ERR_INSTANCE_IN_USE;
    const DigestCache& d = instance->digests;
    std::memcpy(out->model_digest, d.model_digest, 32);
    std::memcpy(out->config_ext_digest, d.config_ext_digest, 32);
    std::memcpy(out->topology_digest, d.topology_digest, 32);
    std::memcpy(out->config_topology_digest, d.config_topology_digest, 32);
    std::memcpy(out->params_digest, d.params_digest, 32);
    return MIYURA_OK;  // struct_size 与 164 字节之后的尾部保持不动
}

}  // extern "C"
