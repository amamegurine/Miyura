// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （rig ABI 1.3）：角色资产 .miyura 的 C ABI 薄封装。逻辑在 asset.cpp。
#include <string>

#include "abi_util.h"
#include "asset.h"
#include "context.h"
#include "documents.h"

namespace {

using namespace miyura_rig;
using namespace miyura_rig::abi;

MiyuraRigStatus fail_doc(MiyuraRigError* out, const Error& e) {
    fill_error(out, e);
    if (out) out->message = doc_code_message(e.code);  // 700 段文档码的消息
    if (e.code == CODE_UNSUPPORTED) return MIYURA_RIG_ERR_UNSUPPORTED;
    if (e.code == DOC_UNSUPPORTED_EXTENSION || e.code == DOC_UNSUPPORTED_PROFILE) return MIYURA_RIG_ERR_UNSUPPORTED_VERSION;
    if (e.code >= 700 && e.code < 800) return MIYURA_RIG_ERR_SCHEMA;
    return status_from_code(e.code);
}

}  // namespace

extern "C" {

MiyuraRigStatus miyura_rig_export_asset(const MiyuraRigContext* ctx, const MiyuraRigAssetExportOptions* opt, char* buf,
                                        size_t buf_size, size_t* out_len, MiyuraRigError* err) {
    if (!ctx || !out_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (opt && opt->struct_size < sizeof(MiyuraRigAssetExportOptions)))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const uint32_t flags = opt ? opt->flags : 0u;
    if (flags & ~(MIYURA_RIG_ASSET_EXPORT_HEX_F32 | MIYURA_RIG_ASSET_EXPORT_NO_SOURCES)) {
        Error e;
        e.code = CODE_BAD_FLAGS;
        fill_error(err, e);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    return guarded([&]() -> MiyuraRigStatus {
        AssetExportOptions o;
        o.hex_f32 = (flags & MIYURA_RIG_ASSET_EXPORT_HEX_F32) != 0;
        o.no_sources = (flags & MIYURA_RIG_ASSET_EXPORT_NO_SOURCES) != 0;
        std::string text;
        Error e;
        if (!export_asset(*ctx, o, text, e)) return fail_doc(err, e);
        clear_error(err);
        return write_text(text, buf, buf_size, out_len);
    });
}

MiyuraRigStatus miyura_rig_asset_import_options_default(MiyuraRigAssetImportOptions* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    const AssetImportOptions d;
    out->struct_size = sizeof(MiyuraRigAssetImportOptions);
    out->flags = 0;
    out->rest_warn_m = d.rest_warn_m;
    out->rest_fail_m = d.rest_fail_m;
    return MIYURA_RIG_OK;
}

MiyuraRigStatus miyura_rig_load_asset(MiyuraRigContext* ctx, const char* data, size_t len,
                                      const MiyuraRigAssetImportOptions* opt, MiyuraRigError* err) {
    if (!ctx || (!data && len != 0)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_size_ok(err) || (opt && opt->struct_size < sizeof(MiyuraRigAssetImportOptions)))
        return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    AssetImportOptions o;
    if (opt) {
        if (opt->flags & ~MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH || !(opt->rest_warn_m >= 0.0f) ||
            !(opt->rest_fail_m >= opt->rest_warn_m) || !(opt->rest_fail_m < 1e30f)) {
            Error e;
            e.code = (opt->flags & ~MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH) ? CODE_BAD_FLAGS : CODE_OUT_OF_RANGE;
            fill_error(err, e);
            return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        }
        o.rest_warn_m = opt->rest_warn_m;
        o.rest_fail_m = opt->rest_fail_m;
        o.allow_rest_mismatch = (opt->flags & MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH) != 0;
    }
    return guarded([&]() -> MiyuraRigStatus {
        static const char kEmpty[1] = {0};
        Error e;
        if (!import_asset(*ctx, data ? data : kEmpty, len, o, e)) return fail_doc(err, e);
        clear_error(err);
        return MIYURA_RIG_OK;
    });
}

MiyuraRigStatus miyura_rig_get_asset_info(const MiyuraRigContext* ctx, MiyuraRigAssetInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size < sizeof(MiyuraRigAssetInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    MiyuraRigAssetInfo r{};
    r.struct_size = sizeof r;
    const ModelState& ms = ctx->model;
    if (ms.built_valid && ms.built && ms.built->from_asset) {
        const BuiltModel& b = *ms.built;
        r.mode = 1;
        r.profile_version = b.profile_version;
        r.created_abi_major = b.asset_abi_major;
        r.created_abi_minor = b.asset_abi_minor;
        r.chain_count = static_cast<uint32_t>(b.chains.size());
        r.collision_bone_count = static_cast<uint32_t>(b.collision_bones.size());
        r.output_bone_count = static_cast<uint32_t>(b.slots.size());
        r.extension_count = static_cast<uint32_t>(b.ext_blocks.size());
        r.rest_warn_count = b.asset_rest_warn;
        r.rest_max_dev_m = b.asset_rest_max_dev;
        r.flags = b.asset_info_flags;
    }
    *out = r;
    return MIYURA_RIG_OK;
}

}  // extern "C"
