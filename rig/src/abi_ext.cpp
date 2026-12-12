// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展注册表与实例级设置的 C ABI 薄封装。无全局可变状态。
#include <cstring>
#include <string_view>

#include "abi_util.h"
#include "context.h"
#include "rigext.h"
#include "session.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

MiyuraRigStatus ext_status(uint32_t code) {
    switch (code) {
        case CODE_NOT_FOUND: return MIYURA_RIG_ERR_NOT_FOUND;
        case CODE_EXT_NOT_IMPLEMENTED: return MIYURA_RIG_ERR_UNSUPPORTED;
        case CODE_LIMIT_EXCEEDED: return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
        default: return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
}

MiyuraRigStatus report(MiyuraRigError* err, const Error& e) {
    fill_error(err, e);
    return ext_status(e.code);
}

}  // namespace

extern "C" {

uint32_t miyura_rig_extension_count(void) { return default_registry().count; }

MiyuraRigStatus miyura_rig_get_extension_info(uint32_t index, MiyuraRigExtensionInfo* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigExtensionInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const ExtRegistry& reg = default_registry();
    if (index >= reg.count) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const ExtDesc& d = *reg.items[index];
    out->extension_id = d.id;
    out->version = d.version;
    out->implemented = d.wired ? 1u : 0u;
    out->field_count = d.field_count;
    out->reserved0 = 0;
    std::memset(out->key, 0, sizeof out->key);
    const size_t kn = std::strlen(d.key);
    std::memcpy(out->key, d.key, kn < sizeof out->key - 1 ? kn : sizeof out->key - 1);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_set_extension_param(MiyuraRigContext* ctx, uint32_t extension_id, const char* name,
                                               size_t name_len, const float* values, uint32_t count,
                                               MiyuraRigError* err) {
    if (!ctx || !name || !values) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return guarded([&]() -> MiyuraRigStatus {
        Error e;
        ModelState& st = ctx->model;
        if (!ext_set_instance_field(st.ext_inst, default_registry(), extension_id, std::string_view(name, name_len),
                                    values, count, e))
            return report(err, e);
        st.built_valid = false;  // 实例级设置变了：已构建的模型作废
        st.built.reset();
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_extension_param(const MiyuraRigContext* ctx, uint32_t extension_id, const char* name,
                                               size_t name_len, float* out, uint32_t cap, uint32_t* count) {
    if (!ctx || !name || !out || !count) return MIYURA_RIG_ERR_NULL_POINTER;
    Error e;
    if (!ext_get_instance_field(ctx->model.ext_inst, default_registry(), extension_id,
                                std::string_view(name, name_len), out, cap, count, e))
        return ext_status(e.code);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_set_extension_enabled(MiyuraRigContext* ctx, uint32_t extension_id, uint32_t enabled,
                                                 MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (enabled > 1u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    Error e;
    ModelState& st = ctx->model;
    if (!ext_set_enabled(st.ext_inst, default_registry(), extension_id, enabled != 0, e)) return report(err, e);
    st.built_valid = false;
    st.built.reset();
    clear_error(err);
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_get_model_extensions(const MiyuraRigContext* ctx, uint32_t* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->model.built_valid) return MIYURA_RIG_ERR_WRONG_STATE;
    const auto& v = ctx->model.built->ext_blocks;
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) out[i] = v[i].id;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_session_get_extensions(const MiyuraRigSession* sess, uint32_t* out, size_t cap,
                                                  size_t* needed) {
    if (!sess || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return write_array(sess->ext_ids, out, cap, needed);
}

}  // extern "C"
