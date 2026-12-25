// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <string>

#include "api/abi_util.h"
#include "build/asset_v3.h"
#include "build/migrate.h"

using namespace miyura_rig;

namespace {

void put(const std::string& s, char* buf) {
    std::memcpy(buf, s.data(), s.size());
    buf[s.size()] = '\0';
}

// Two-step output of a migration result and its report (see the header)
MiyuraRigStatus finish(bool ok, const std::string& text, const MigrationReport& rep, const Error& e, char* out, size_t cap,
                       size_t* out_len, char* report, size_t report_cap, size_t* report_len, MiyuraRigError* err) {
    const std::string r = rep.text();
    *report_len = r.size();
    *out_len = ok ? text.size() : 0u;
    if (!ok) {
        if (report && report_cap >= r.size() + 1u) put(r, report);
        return miyura_rig::report(err, e);
    }
    if (!out || cap < text.size() + 1u || !report || report_cap < r.size() + 1u) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    put(text, out);
    put(r, report);
    return MIYURA_RIG_OK;
}

}  // namespace

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_asset(const MiyuraRigContext* ctx, const char* data, size_t len, uint32_t flags,
                                                        char* out_asset, size_t asset_cap, size_t* out_len, char* out_report,
                                                        size_t report_cap, size_t* report_len, MiyuraRigError* err) {
    if (!ctx || !data || !out_len || !report_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    *out_len = *report_len = 0;
    if (flags != 0u) return report_code(err, CODE_BAD_FLAGS);
    json::Value doc;
    Error e;
    if (!parse_document(data, len, doc, e)) return report(err, e);
    MigrationReport rep;
    std::string text;
    const bool ok = migrate_asset_v1(ctx->c, doc, flags, text, rep, e);
    return finish(ok, text, rep, e, out_asset, asset_cap, out_len, out_report, report_cap, report_len, err);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_presets(const char* data, size_t len, char* out, size_t cap, size_t* out_len,
                                                          char* report, size_t report_cap, size_t* report_len, MiyuraRigError* err) {
    if (!data || !out_len || !report_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    *out_len = *report_len = 0;
    json::Value doc;
    Error e;
    if (!parse_document(data, len, doc, e)) return miyura_rig::report(err, e);
    MigrationReport rep;
    std::string text;
    const bool ok = migrate_presets_v1(doc, text, rep, e);
    return finish(ok, text, rep, e, out, cap, out_len, report, report_cap, report_len, err);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_rules(const char* data, size_t len, char* out, size_t cap, size_t* out_len,
                                                        char* report, size_t report_cap, size_t* report_len, MiyuraRigError* err) {
    if (!data || !out_len || !report_len) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    *out_len = *report_len = 0;
    json::Value doc;
    Error e;
    if (!parse_document(data, len, doc, e)) return miyura_rig::report(err, e);
    MigrationReport rep;
    std::string text;
    const bool ok = migrate_rules_v1(doc, text, rep, e);
    return finish(ok, text, rep, e, out, cap, out_len, report, report_cap, report_len, err);
    RIG_CATCH
}

}  // extern "C"
