// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <new>
#include <string>
#include <utility>

#include "api/abi_util.h"
#include "build/build.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_version(MiyuraRigVersionInfo* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigVersionInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    out->abi_major = MIYURA_RIG_ABI_MAJOR;
    out->abi_minor = MIYURA_RIG_ABI_MINOR;
    out->patch = MIYURA_RIG_PATCH;
    // the linked core's version, as the core reports it
    MiyuraVersionInfo cv{};
    cv.struct_size = sizeof cv;
    if (miyura_query_version(&cv) == MIYURA_OK) {
        out->core_abi_major = cv.abi_major;
        out->core_abi_minor = cv.abi_minor;
    } else {
        out->core_abi_major = MIYURA_ABI_MAJOR;
        out->core_abi_minor = MIYURA_ABI_MINOR;
    }
    out->build_id = "miyura-rig 0.1.2";
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_create(MiyuraRigContext** out_ctx) {
    if (!out_ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_ctx = nullptr;
    RIG_TRY
    MiyuraRigContext* c = new (std::nothrow) MiyuraRigContext();
    if (!c) return MIYURA_RIG_ERR_OUT_OF_MEMORY;
    *out_ctx = c;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_destroy(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    delete ctx;
    return MIYURA_RIG_OK;
}

/* ------------------------------------------------------------------ documents */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_rules(MiyuraRigContext* ctx, const char* json_text, size_t json_len,
                                                     MiyuraRigError* err) {
    if (!ctx || !json_text) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    json::Value doc;
    Error e;
    if (!parse_document(json_text, json_len, doc, e)) return report(err, e);
    RuleSet rs;
    if (!load_rule_set(doc, rs, e)) return report(err, e);
    ctx->c.rules = std::move(rs);
    ctx->c.has_rules = true;
    invalidate_chains(ctx->c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_presets(MiyuraRigContext* ctx, const char* json_text, size_t json_len,
                                                       MiyuraRigError* err) {
    if (!ctx || !json_text) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    json::Value doc;
    Error e;
    if (!parse_document(json_text, json_len, doc, e)) return report(err, e);
    PresetSet ps;
    if (!load_preset_set(doc, ps, e)) return report(err, e);
    bool rebuilt = false;
    if (!context_replace_presets(ctx->c, std::move(ps), rebuilt, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_asset(MiyuraRigContext* ctx, const char* json_text, size_t json_len,
                                                     MiyuraRigError* err) {
    if (!ctx || !json_text) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    json::Value doc;
    Error e;
    if (!parse_document(json_text, json_len, doc, e)) return report(err, e);
    Context& c = ctx->c;
    if (!load_asset_document(doc, c, e)) return report(err, e);
    // v2 assets do not follow the new-project extension defaults: every extension OFF.
    // TODO: asset format 3 records the modes, instance fields and nominal_frame_dt.
    for (uint32_t& m : c.ext.mode) m = MIYURA_RIG_EXT_MODE_OFF;
    invalidate_chains(c);
    if (!asset_prepare_chains(c, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_count(const MiyuraRigContext* ctx, uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_count = static_cast<uint32_t>(ctx->c.presets.presets.size());
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_find_preset(const MiyuraRigContext* ctx, const char* name, int32_t* out_index) {
    if (!ctx || !name || !out_index) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    *out_index = ctx->c.presets.find(name);
    return *out_index >= 0 ? MIYURA_RIG_OK : MIYURA_RIG_ERR_NOT_FOUND;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_info(const MiyuraRigContext* ctx, uint32_t index, MiyuraRigPresetInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigPresetInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (index >= ctx->c.presets.presets.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const Preset& p = ctx->c.presets.presets[index];
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigPresetInfo);
    out->solver_kind = p.solver_kind;
    out->fabric_tier = p.fabric;
    out->stiffness_rate = p.stiffness_rate;
    out->damping_rate = p.damping_rate;
    out->mass_kg = eval_curve(p.node_mass, 0.5f);
    out->collision_margin_m = p.collision_margin_m;
    if (p.fabric != MIYURA_RIG_FABRIC_NONE) {
        const FabricTier& f = fabric_tier(p.fabric);
        out->area_density = f.area_density;
        const SheetCompliance cc = sheet_compliance(p);  // effective values: preset where given, else fabric tier
        out->warp_compliance = cc.warp;
        out->weft_compliance = cc.weft;
        out->shear_compliance = cc.shear;
        out->bend_compliance = cc.bend;
        out->aero_drag = f.aero_drag;
        out->aero_lift = f.aero_lift;
        out->sheet_damping_rate = f.damping_rate;
    } else {
        out->aero_drag = p.aero_drag;
        out->aero_lift = p.aero_lift;
    }
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_name(const MiyuraRigContext* ctx, uint32_t index, char* buf, size_t cap,
                                                          size_t* needed) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (index >= ctx->c.presets.presets.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const std::string& n = ctx->c.presets.presets[index].name;
    if (needed) *needed = n.size() + 1;
    if (!buf) return needed ? MIYURA_RIG_OK : MIYURA_RIG_ERR_NULL_POINTER;
    if (cap < n.size() + 1) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::memcpy(buf, n.c_str(), n.size() + 1);
    return MIYURA_RIG_OK;
}

}  // extern "C"
