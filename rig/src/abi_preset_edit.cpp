// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 预设编辑与导出的 C ABI 薄封装（miyura_rig.h）。无全局可变状态。
// 校验、取值范围与导出文本全部在 preset.{h,cpp}；这里只做参数检查、写入与“载入同一契约”的自动重新派生。
#include <string>
#include <string_view>
#include <utility>

#include "abi_util.h"
#include "context.h"

extern "C" {

MiyuraRigStatus miyura_rig_set_preset_param(MiyuraRigContext* ctx, uint32_t preset_index, const char* name,
                                            size_t name_len, const float* values, uint32_t count, MiyuraRigError* err) {
    using namespace miyura_rig;
    using namespace miyura_rig::abi;
    if (!ctx || !name || !values) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    return guarded([&]() -> MiyuraRigStatus {
        Error e;
        if (preset_index >= ctx->presets.presets.size()) {
            e.code = CODE_BAD_INDEX;
            e.object_kind = OBJ_PRESET;
            e.object_index = static_cast<int32_t>(preset_index);
            fill_error(err, e);
            return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        }
        if (!preset_set_param(ctx->presets.presets[preset_index], preset_index, std::string_view(name, name_len), values,
                              count, e)) {
            fill_error(err, e);
            return status_from_code(e.code);
        }
        rederive_after_change(ctx);
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_preset_param(const MiyuraRigContext* ctx, uint32_t preset_index, const char* name,
                                            size_t name_len, float* out, uint32_t cap, uint32_t* count,
                                            uint32_t* flags) {
    using namespace miyura_rig;
    using namespace miyura_rig::abi;
    if (!ctx || !name || !out || !count) return MIYURA_RIG_ERR_NULL_POINTER;
    if (preset_index >= ctx->presets.presets.size()) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    return guarded([&]() -> MiyuraRigStatus {
        Error e;
        if (!preset_get_param(ctx->presets.presets[preset_index], preset_index, std::string_view(name, name_len), out, cap,
                              count, flags, e))
            return e.code == CODE_LIMIT_EXCEEDED ? MIYURA_RIG_ERR_BUFFER_TOO_SMALL : status_from_code(e.code);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_export_presets(const MiyuraRigContext* ctx, char* buf, size_t cap, size_t* needed) {
    using namespace miyura_rig;
    using namespace miyura_rig::abi;
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return guarded([&]() -> MiyuraRigStatus {
        std::string text;
        export_preset_set(ctx->presets, text);
        return write_text(text, buf, cap, needed);
    });
}

}  // extern "C"
