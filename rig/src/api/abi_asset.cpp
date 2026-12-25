// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>

#include "api/abi_util.h"
#include "build/asset_v3.h"
#include "build/build.h"

using namespace miyura_rig;

namespace {

MiyuraRigStatus put_text(const std::string& s, char* buf, size_t cap, size_t* out_len) {
    *out_len = s.size();
    if (!buf || cap < s.size() + 1u) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(buf, s.data(), s.size());
    buf[s.size()] = '\0';
    return MIYURA_RIG_OK;
}

void default_import(MiyuraRigAssetImportOptions& o) {
    std::memset(&o, 0, sizeof o);
    o.struct_size = sizeof o;
    o.rest_warn_m = 1e-5f;
    o.rest_fail_m = 1e-3f;
}

}  // namespace

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_export_asset(const MiyuraRigContext* ctx, const MiyuraRigAssetExportOptions* opt,
                                                       char* buf, size_t buf_size, size_t* out_len, MiyuraRigError* err) {
    if (!ctx || !out_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (opt && opt->struct_size != sizeof(MiyuraRigAssetExportOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    *out_len = 0;
    const uint32_t flags = opt ? opt->flags : 0u;
    if ((flags & ~MIYURA_RIG_ASSET_EXPORT_FLAGS_KNOWN) != 0u ||
        ((flags & MIYURA_RIG_ASSET_EXPORT_NO_SOURCES) != 0u && (flags & MIYURA_RIG_ASSET_EXPORT_FULL) == 0u))
        return report_code(err, CODE_BAD_FLAGS);
    const Context& c = ctx->c;
    if (!c.built) return report_code(err, CODE_WRONG_STATE, OBJ_MODEL);
    std::string text;
    Error e;
    const bool ok = (flags & MIYURA_RIG_ASSET_EXPORT_FULL) != 0u ? asset_v3_export(c, flags, text, e)
                                                                 : asset_v3_export_compact(c, flags, text, e);
    if (!ok) return report(err, e);
    return put_text(text, buf, buf_size, out_len);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_asset_import_options_default(MiyuraRigAssetImportOptions* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    default_import(*out);
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_asset_ex(MiyuraRigContext* ctx, const char* data, size_t len,
                                                        const MiyuraRigAssetImportOptions* opt, MiyuraRigError* err) {
    if (!ctx || !data) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    MiyuraRigAssetImportOptions o;
    default_import(o);
    if (opt) {
        if (opt->struct_size != sizeof(MiyuraRigAssetImportOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
        o = *opt;
    }
    RIG_TRY
    clear_error(err);
    if ((o.flags & ~MIYURA_RIG_ASSET_IMPORT_FLAGS_KNOWN) != 0u) return report_code(err, CODE_BAD_FLAGS);
    if (!std::isfinite(o.rest_warn_m) || !std::isfinite(o.rest_fail_m) || o.rest_warn_m < 0.0f || !(o.rest_fail_m > 0.0f))
        return report_code(err, CODE_OUT_OF_RANGE);
    json::Value doc;
    Error e;
    if (!parse_document(data, len, doc, e)) return report(err, e);
    Context& c = ctx->c;
    const json::Value* sv = doc.type == json::Type::Object ? doc.find("schema") : nullptr;
    const std::string schema = (sv && sv->type == json::Type::String) ? sv->s : std::string();
    if (schema == MIYURA_RIG_SCHEMA_ASSET_V3) {
        if (!asset_v3_load(c, doc, data, len, o, e)) return report(err, e);
        return MIYURA_RIG_OK;
    }
    if (schema == MIYURA_RIG_SCHEMA_ASSET_V2) {
        // as miyura_rig_load_asset: profile 3, REFERENCE, every extension OFF
        if (!load_asset_document(doc, c, e)) return report(err, e);
        for (uint32_t& m : c.ext.mode) m = MIYURA_RIG_EXT_MODE_OFF;
        invalidate_chains(c);
        if (!asset_prepare_chains(c, e)) return report(err, e);
        c.asset = AssetState();
        MiyuraRigAssetInfo& in = c.asset.info;
        in.struct_size = sizeof in;
        in.profile_version = MIYURA_PROFILE_VERSION_3;
        in.flags = MIYURA_RIG_ASSET_INFO_DEPENDS_ON_PRESETS;
        in.reserved[0] = 2u;
        in.reserved[1] = 1u;
        return MIYURA_RIG_OK;
    }
    // v1 (inspect_asset reports it), anything else, or no schema
    Error u;
    u.code = CODE_UNSUPPORTED_SCHEMA_VERSION;
    u.path = "/schema";
    u.object_kind = OBJ_DOCUMENT;
    return report(err, u);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_asset_info(const MiyuraRigContext* ctx, MiyuraRigAssetInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigAssetInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const Context& c = ctx->c;
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(*out);
    if (c.asset.info.struct_size == sizeof(MiyuraRigAssetInfo)) *out = c.asset.info;
    out->mode = (c.asset_mode && c.built) ? 1u : 0u;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_inspect_asset(const char* data, size_t len, char* buf, size_t buf_size,
                                                        size_t* out_len) {
    if (!data || !out_len) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    std::string s;
    asset_inspect(data, len, s);
    return put_text(s, buf, buf_size, out_len);
    RIG_CATCH
}

}  // extern "C"
