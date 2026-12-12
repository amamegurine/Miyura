// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C ABI 薄封装：把内部 C++ 模块接到 miyura_rig.h。无全局可变状态；异常不越过边界。
#include <cstring>
#include <new>
#include <string>
#include <string_view>
#include <utility>

#include "miyura_rig/miyura_rig.h"

#include "curve.h"
#include "json.h"
#include "names.h"
#include "preset.h"
#include "x9_auto.h"
#include "rules.h"
#include "wind.h"
#include "abi_util.h"
#include "context.h"

#ifndef MIYURA_RIG_BUILD_ID
#define MIYURA_RIG_BUILD_ID "miyura_rig"
#endif

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

// 载入：解析 -> 校验 -> 交换。T 为 RuleSet 或 PresetSet。
template <class Set, class Loader>
MiyuraRigStatus load_json(MiyuraRigContext* ctx, const char* json_text, size_t len, MiyuraRigError* err,
                          Set MiyuraRigContext::*member, Loader loader) {
    if (!ctx || (!json_text && len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return guarded([&]() -> MiyuraRigStatus {
        static const char kEmpty[1] = {0};
        const char* data = json_text ? json_text : kEmpty;
        json::Value doc;
        Error e;
        if (!json::parse(data, len, doc, e)) {
            fill_error(err, e);
            return status_from_code(e.code);
        }
        Set tmp;
        if (!loader(doc, tmp, e)) {
            if (e.line == 0) json::line_column(data, len, static_cast<size_t>(e.offset), e.line, e.column);
            fill_error(err, e);
            return status_from_code(e.code);
        }
        ctx->*member = std::move(tmp);
        miyura_rig::abi::rederive_after_change(ctx);
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

}  // namespace

namespace miyura_rig {
namespace abi {

// 规则 / 预设变了之后的统一处理（载入与预设编辑共用）：分组结果作废；
// 热更新约定（miyura_rig.h）：此前已构建过模型时，用同样的选项自动重新分组 / 选择 / 预检 / 构建，
// 使“载入预设 -> miyura_rig_session_update_params”可直接衔接。重新派生失败（如新预设使某链无法构建）时
// 上下文保持“已作废”，update_params 返回 WRONG_STATE，宿主应走完整流程并读取错误。
void rederive_after_change(MiyuraRigContext* ctx) {
    const bool was_built = ctx->model.built_valid && ctx->model.had_built;
    const bool was_sel = ctx->model.sel_valid, was_pre = ctx->model.pre_valid;
    const uint32_t sel_flags = ctx->model.sel_flags, pre_flags = ctx->model.last_pre_flags,
                   build_flags = ctx->model.last_build_flags;
    // 热更新锁定 X9 链级掩码与 first_depth：取自作废前的已构建模型，重新构建后即清除
    if (was_built) ctx->model.x9_lock = x9_capture_lock(*ctx->model.built);
    ctx->model.grouped = false;  // 规则 / 预设变了：分组结果作废
    ctx->model.invalidate_from_chains();
    if (was_built && ctx->model.chains_valid) {
        bool ok = miyura_rig_group_chains(ctx) == MIYURA_RIG_OK;
        if (ok && was_sel && ctx->model.has_prims) {
            MiyuraRigSelectOptions so{};
            so.struct_size = sizeof so;
            so.flags = sel_flags;
            ok = miyura_rig_select_colliders(ctx, &so, nullptr) == MIYURA_RIG_OK;
        }
        if (ok && was_pre) ok = miyura_rig_run_preflight(ctx, pre_flags, nullptr) == MIYURA_RIG_OK;
        if (ok) {
            MiyuraRigBuildOptions bo{};
            bo.struct_size = sizeof bo;
            bo.flags = build_flags;
            bo.c3_screen_h = ctx->model.last_c3_screen_h;
            miyura_rig_build_model(ctx, &bo, nullptr);
        }
    }
    ctx->model.x9_lock = X9Lock();
}

}  // namespace abi
}  // namespace miyura_rig

extern "C" {

MiyuraRigStatus miyura_rig_query_version(MiyuraRigVersionInfo* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigVersionInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    out->abi_major = MIYURA_RIG_ABI_MAJOR;
    out->abi_minor = MIYURA_RIG_ABI_MINOR;
    out->reserved0 = 0;
    out->build_id = MIYURA_RIG_BUILD_ID;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_create(MiyuraRigContext** out_ctx) {
    if (!out_ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_ctx = nullptr;
    return guarded([&]() -> MiyuraRigStatus {
        *out_ctx = new MiyuraRigContext();
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_destroy(MiyuraRigContext* ctx) {
    delete ctx;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_load_rules(MiyuraRigContext* ctx, const char* json_text, size_t json_len,
                                      MiyuraRigError* err) {
    const MiyuraRigStatus st = load_json(ctx, json_text, json_len, err, &MiyuraRigContext::rules,
                                         [](const json::Value& d, RuleSet& o, Error& e) { return load_rule_set(d, o, e); });
    if (st == MIYURA_RIG_OK) {
        try {
            ctx->rules_text.assign(json_text ? json_text : "", json_text ? json_len : 0);
        } catch (...) {
            ctx->rules_text.clear();  // 原文只用于导出，内存不足时放弃
        }
    }
    return st;
}

MiyuraRigStatus miyura_rig_load_presets(MiyuraRigContext* ctx, const char* json_text, size_t json_len,
                                        MiyuraRigError* err) {
    return load_json(ctx, json_text, json_len, err, &MiyuraRigContext::presets,
                     [](const json::Value& d, PresetSet& o, Error& e) { return load_preset_set(d, o, e); });
}

MiyuraRigStatus miyura_rig_query_counts(const MiyuraRigContext* ctx, MiyuraRigCounts* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    out->rule_count = static_cast<uint32_t>(ctx->rules.rules.size());
    out->non_physical_count = static_cast<uint32_t>(ctx->rules.non_physical.size());
    out->preset_count = static_cast<uint32_t>(ctx->presets.presets.size());
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_rule_info(const MiyuraRigContext* ctx, uint32_t rule_index, MiyuraRigRuleInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (rule_index >= ctx->rules.rules.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const Rule& r = ctx->rules.rules[rule_index];
    out->pattern_count = static_cast<uint32_t>(r.patterns.size());
    out->exclude_count = static_cast<uint32_t>(r.excludes.size());
    out->reserved0 = 0;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_rule_text(const MiyuraRigContext* ctx, uint32_t rule_index, uint32_t field,
                                         uint32_t item_index, char* buf, size_t buf_cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return guarded([&]() -> MiyuraRigStatus {
        if (field == MIYURA_RIG_RULE_TEXT_NON_PHYSICAL) {
            if (item_index >= ctx->rules.non_physical.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
            return write_text(ctx->rules.non_physical[item_index].source, buf, buf_cap, needed);
        }
        if (rule_index >= ctx->rules.rules.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        const Rule& r = ctx->rules.rules[rule_index];
        switch (field) {
            case MIYURA_RIG_RULE_TEXT_NAME: return write_text(r.name, buf, buf_cap, needed);
            case MIYURA_RIG_RULE_TEXT_PRESET: return write_text(r.preset, buf, buf_cap, needed);
            case MIYURA_RIG_RULE_TEXT_PATTERN:
                if (item_index >= r.patterns.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
                return write_text(r.patterns[item_index].source, buf, buf_cap, needed);
            case MIYURA_RIG_RULE_TEXT_EXCLUDE:
                if (item_index >= r.excludes.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
                return write_text(r.excludes[item_index].source, buf, buf_cap, needed);
            default: return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        }
    });
}

MiyuraRigStatus miyura_rig_classify_name(const MiyuraRigContext* ctx, const char* name, size_t name_len,
                                         MiyuraRigClassifyResult* out) {
    if (!ctx || !out || (!name && name_len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return guarded([&]() -> MiyuraRigStatus {
        NormalizedName n = normalize_name(std::string_view(name ? name : "", name_len));
        RuleMatch m = match_rules(ctx->rules, n);
        RuleMatch np = match_non_physical(ctx->rules, n);
        out->matched = m.matched ? 1u : 0u;
        out->rule_index = m.rule_index;
        out->pattern_index = m.pattern_index;
        out->pattern_kind = static_cast<uint32_t>(m.kind);
        out->side = static_cast<uint32_t>(n.side);
        out->side_conflict = n.side_conflict ? 1u : 0u;
        out->preset_index = -1;
        if (m.matched)
            out->preset_index = ctx->presets.find(ctx->rules.rules[static_cast<size_t>(m.rule_index)].preset);
        out->non_physical = np.matched ? 1u : 0u;
        out->non_physical_pattern = np.pattern_index;
        out->non_physical_kind = static_cast<uint32_t>(np.kind);
        out->token_count = static_cast<uint32_t>(n.tokens.size());
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_find_preset(const MiyuraRigContext* ctx, const char* name, size_t name_len,
                                       int32_t* out_index) {
    if (!ctx || !out_index || (!name && name_len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_index = -1;
    return guarded([&]() -> MiyuraRigStatus {
        int32_t i = ctx->presets.find(std::string(name ? name : "", name_len));
        if (i < 0) return MIYURA_RIG_ERR_NOT_FOUND;
        *out_index = i;
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_preset_info(const MiyuraRigContext* ctx, uint32_t preset_index,
                                           MiyuraRigPresetInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!size_ok(out)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (preset_index >= ctx->presets.presets.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const Preset& p = ctx->presets.presets[preset_index];
    out->collision_mode = p.chain.collision_mode;
    out->gravity = p.chain.gravity;
    out->stiffness = p.chain.stiffness;
    out->air_resistance = p.chain.air_resistance;
    out->wetness = p.chain.wetness;
    out->wind_coeff = p.chain.wind_coeff;
    out->chain_friction = p.chain.chain_friction;
    out->move_cancel = p.chain.move_cancel;
    out->has_wind = p.has_wind ? 1u : 0u;
    std::memset(&out->wind, 0, sizeof out->wind);
    out->wind.struct_size = sizeof(MiyuraRigWindParams);
    out->wind.seed = p.wind.seed;
    out->wind.frequency = p.wind.frequency;
    out->wind.amplitude = p.wind.amplitude;
    out->wind.sync = p.wind.sync;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_preset_text(const MiyuraRigContext* ctx, uint32_t preset_index, uint32_t field,
                                           char* buf, size_t buf_cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (preset_index >= ctx->presets.presets.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() -> MiyuraRigStatus {
        const Preset& p = ctx->presets.presets[preset_index];
        if (field == MIYURA_RIG_PRESET_TEXT_NAME) return write_text(p.name, buf, buf_cap, needed);
        if (field == MIYURA_RIG_PRESET_TEXT_NOTE) return write_text(p.note, buf, buf_cap, needed);
        if (field == MIYURA_RIG_PRESET_TEXT_LABEL_ZH) return write_text(p.label.empty() ? p.name : p.label, buf, buf_cap, needed);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    });
}

MiyuraRigStatus miyura_rig_sample_curve(const MiyuraRigContext* ctx, uint32_t preset_index, uint32_t curve_id,
                                        uint32_t node_count, const float* segment_lengths, float* out,
                                        MiyuraRigError* err) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    Error e;
    if (preset_index >= ctx->presets.presets.size()) {
        e.code = CODE_BAD_INDEX;
        fill_error(err, e);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    if (curve_id >= MIYURA_RIG_CURVE_COUNT) {
        e.code = CODE_BAD_CURVE_ID;
        fill_error(err, e);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    const Curve& c = ctx->presets.presets[preset_index].curves[curve_id];
    if (!sample_curve(c, node_count, node_count > 1 ? segment_lengths : nullptr, out, e)) {
        fill_error(err, e);
        return status_from_code(e.code);
    }
    clear_error(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_sample_wind(const MiyuraRigWindParams* params, const float* base_wind_xyz,
                                       uint32_t n_chains, uint32_t first_frame, uint32_t n_frames, float* out,
                                       MiyuraRigError* err) {
    if (!params || !base_wind_xyz || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (params->struct_size < sizeof(MiyuraRigWindParams) || !err_size_ok(err))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    WindParams p;
    p.seed = params->seed;
    p.frequency = params->frequency;
    p.amplitude = params->amplitude;
    p.sync = params->sync;
    Error e;
    if (!wind_fill(p, base_wind_xyz, n_chains, first_frame, n_frames, out, e)) {
        fill_error(err, e);
        return status_from_code(e.code);
    }
    clear_error(err);
    return MIYURA_RIG_OK;
}

}  // extern "C"
