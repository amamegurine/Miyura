// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <utility>
#include <vector>

#include "api/abi_util.h"
#include "build/build.h"
#include "build/experiment.h"
#include "fit/fit.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

/* ------------------------------------------------------------------ modelling */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_host_convention(MiyuraRigContext* ctx, const MiyuraRigHostConvention* conv,
                                                              MiyuraRigError* err) {
    if (!ctx || !conv) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (conv->struct_size != sizeof(MiyuraRigHostConvention)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Error e;
    HostConvention hc;
    if (!make_host_convention(*conv, hc, e)) return report(err, e);
    ctx->c.conv = hc;
    ctx->c.has_conv = true;
    invalidate_from_convention(ctx->c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_skeleton(MiyuraRigContext* ctx, const MiyuraRigSkeletonDesc* skel, MiyuraRigError* err) {
    if (!ctx || !skel) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (skel->struct_size != sizeof(MiyuraRigSkeletonDesc)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_conv) return report_code(err, CODE_WRONG_STATE, OBJ_CONVENTION);
    Error e;
    Skeleton sk;
    if (!build_skeleton(c.conv, *skel, sk, e)) return report(err, e);
    c.skel = std::move(sk);
    c.has_skel = true;
    c.has_asset = false;
    c.asset_chains.clear();
    c.asset_colliders.clear();
    invalidate_from_skeleton(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_world_up(MiyuraRigContext* ctx, const double up_host[3], MiyuraRigError* err) {
    if (!ctx || !up_host) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_conv) return report_code(err, CODE_WRONG_STATE, OBJ_CONVENTION);
    for (int k = 0; k < 3; ++k)
        if (!finite_d(up_host[k])) return report_code(err, CODE_NON_FINITE_INPUT, OBJ_CONVENTION);
    double a[3];
    convert_dir_d(c.conv, up_host, a);
    const V3 u = v3(a[0], a[1], a[2]);
    if (!(len3(u) > 1.0e-9)) return report_code(err, CODE_BAD_HOST_CONVENTION, OBJ_CONVENTION);
    c.up = norm3(u, v3(0.0, 1.0, 0.0));
    c.has_up = true;
    c.classified = false;
    invalidate_chains(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_skin(MiyuraRigContext* ctx, const MiyuraRigSkinDesc* skin, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_skel) return report_code(err, CODE_WRONG_STATE, OBJ_MODEL);
    if (!skin) {
        c.skin = SkinData();
    } else {
        if (skin->struct_size != sizeof(MiyuraRigSkinDesc)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
        Error e;
        SkinData sd;
        if (!build_skin(c.conv, c.skel, *skin, sd, e)) return report(err, e);
        c.skin = std::move(sd);
    }
    c.fixed_colliders = false;  // a new skin refits the colliders
    c.classified = false;
    invalidate_chains(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_discover_chains(MiyuraRigContext* ctx, uint32_t flags, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if ((flags & ~MIYURA_RIG_DISCOVER_FLAGS_KNOWN) != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_conv || !c.has_skel) return report_code(err, CODE_WRONG_STATE, OBJ_MODEL);
    if (!c.has_presets) return report_code(err, CODE_WRONG_STATE, OBJ_PRESET);
    if (!classify_body(c.skel, c.skin, c.up, c.frame)) {
        // the body frame stays "invalid"; discovery still works on topology alone
    }
    c.classified = true;
    c.discover_flags = flags;
    if (c.phys.active) {  // PMX mode
        PmxTopo t;
        make_pmx_topo(c.phys, c.skel, t);
        discover_chains(c.skel, c.frame, c.has_rules ? &c.rules : nullptr, (flags & MIYURA_RIG_DISCOVER_STRIP_NAMES) != 0u,
                        c.presets, c.ov, c.chains, &t);
        apply_pmx_chain_props(c.phys, t, c.chains);
    } else {
        discover_chains(c.skel, c.frame, c.has_rules ? &c.rules : nullptr, (flags & MIYURA_RIG_DISCOVER_STRIP_NAMES) != 0u,
                        c.presets, c.ov, c.chains);
    }
    c.has_chains = true;
    c.built = false;
    c.built_since_discovery = false;
    c.model = BuiltModel();
    c.asset_mode = false;
    c.fixed_joints = false;
    c.fixed_pmx_layers = false;
    c.fixed_joint_links.clear();
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_count(const MiyuraRigContext* ctx, uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    *out_count = static_cast<uint32_t>(ctx->c.chains.size());
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_info(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigChainInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigChainInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const ChainTopo& t = c.chains[chain];
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigChainInfo);
    out->root_bone = t.bones[0];
    out->bone_count = static_cast<uint32_t>(t.bones.size());
    out->node_count = t.node_count;
    out->anchor_bone = t.anchor_bone;
    out->parent_chain = -1;
    out->preset_index = t.preset_index;
    out->solver_kind = (t.preset_index >= 0 && static_cast<size_t>(t.preset_index) < c.presets.presets.size())
                           ? c.presets.presets[static_cast<size_t>(t.preset_index)].solver_kind
                           : 0xFFFFFFFFu;
    out->skip_reason = t.skip_reason;
    out->flags = t.flags;
    out->sheet_index = t.sheet_index;
    out->sheet_column = t.sheet_column;
    if (c.built)
        for (const BuiltBody& b : c.model.bodies)
            for (uint32_t s : b.src_chains)
                if (s == chain) out->collision_layer_mask = b.layer_mask;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_bones(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out, size_t cap,
                                                          size_t* needed) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    const Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const std::vector<uint32_t>& b = c.chains[chain].bones;
    if (needed) *needed = b.size();
    if (!out) return needed ? MIYURA_RIG_OK : MIYURA_RIG_ERR_NULL_POINTER;
    if (cap < b.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < b.size(); ++i) out[i] = b[i];
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_preset(MiyuraRigContext* ctx, uint32_t chain, int32_t preset_index) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    if (preset_index < -1 || preset_index >= static_cast<int32_t>(c.presets.presets.size())) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    ChainTopo& t = c.chains[chain];
    if (t.skip_reason == MIYURA_RIG_SKIP_TOO_SHORT || t.skip_reason == MIYURA_RIG_SKIP_TOO_LONG ||
        t.skip_reason == MIYURA_RIG_SKIP_ZERO_SEGMENT)
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    t.preset_index = preset_index;
    t.user_preset = true;
    t.skip_reason = preset_index < 0 ? MIYURA_RIG_SKIP_USER : MIYURA_RIG_SKIP_NONE;
    bool found = false;
    for (Overrides::Pre& p : c.ov.preset)
        if (p.root == t.bones[0]) {
            p.preset = preset_index;
            found = true;
        }
    if (!found) c.ov.preset.push_back({t.bones[0], preset_index});
    c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_collider_override(MiyuraRigContext* ctx, const MiyuraRigColliderOverride* ov) {
    if (!ctx || !ov) return MIYURA_RIG_ERR_NULL_POINTER;
    if (ov->struct_size != sizeof(MiyuraRigColliderOverride)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if ((ov->flags & ~MIYURA_RIG_COLLIDER_OVERRIDE_FLAGS_KNOWN) != 0u || ov->reserved0 != 0u || ov->bone_a < 0)
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    const uint32_t z = ov->zone_layer_mask;
    if (z == 0u || (z & (z - 1u)) != 0u || (z & ~MIYURA_RIG_ZONE_LAYER_ALL) != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    if (((ov->flags & MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS) && !(ov->radius > 0.0f && std::isfinite(ov->radius))) ||
        ((ov->flags & MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN) && !(ov->margin >= 0.0f && std::isfinite(ov->margin))))
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    RIG_TRY
    Context& c = ctx->c;
    std::vector<Context::ColliderOverride>& v = c.collider_ov;
    for (size_t i = v.size(); i-- > 0;)
        if (v[i].bone_a == ov->bone_a && v[i].bone_b == ov->bone_b && v[i].zone == z) v.erase(v.begin() + static_cast<std::ptrdiff_t>(i));
    if (ov->flags != 0u) {
        Context::ColliderOverride o;
        o.bone_a = ov->bone_a;
        o.bone_b = ov->bone_b;
        o.zone = z;
        o.flags = ov->flags;
        o.radius = static_cast<double>(ov->radius) * c.conv.unit_scale;
        o.margin = static_cast<double>(ov->margin) * c.conv.unit_scale;
        v.push_back(o);
    }
    c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_collider_overrides(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    ctx->c.collider_ov.clear();
    ctx->c.built = false;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_collider_overrides(const MiyuraRigContext* ctx, MiyuraRigColliderOverride* out,
                                                                 uint32_t cap, uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    std::vector<MiyuraRigColliderOverride> rows(c.collider_ov.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        const Context::ColliderOverride& o = c.collider_ov[i];
        MiyuraRigColliderOverride& r = rows[i];
        std::memset(&r, 0, sizeof(r));
        r.struct_size = sizeof(MiyuraRigColliderOverride);
        r.bone_a = o.bone_a;
        r.bone_b = o.bone_b;
        r.zone_layer_mask = o.zone;
        r.flags = o.flags;
        r.radius = to_f32(o.radius / c.conv.unit_scale);
        r.margin = to_f32(o.margin / c.conv.unit_scale);
    }
    return copy_rows(rows, out, cap, out_count);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_collision_enabled(MiyuraRigContext* ctx, uint32_t chain, uint32_t enabled) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    ChainTopo& t = c.chains[chain];
    t.collision_enabled = enabled != 0u;
    if (enabled) t.flags &= ~MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
    else t.flags |= MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED;
    std::vector<uint32_t>& v = c.ov.collision_disabled;
    for (size_t i = v.size(); i-- > 0;)
        if (v[i] == t.bones[0]) v.erase(v.begin() + static_cast<std::ptrdiff_t>(i));
    if (!enabled) v.push_back(t.bones[0]);
    c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_add_chain_root(MiyuraRigContext* ctx, uint32_t bone) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    Context& c = ctx->c;
    if (!c.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= c.skel.bones.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    std::vector<uint32_t>& a = c.ov.add_roots;
    std::vector<uint32_t>& r = c.ov.remove_roots;
    for (size_t i = r.size(); i-- > 0;)
        if (r[i] == bone) r.erase(r.begin() + static_cast<std::ptrdiff_t>(i));
    bool have = false;
    for (uint32_t x : a)
        if (x == bone) have = true;
    if (!have) a.push_back(bone);
    invalidate_chains(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_remove_chain_root(MiyuraRigContext* ctx, uint32_t bone) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    Context& c = ctx->c;
    if (!c.has_skel) return MIYURA_RIG_ERR_WRONG_STATE;
    if (bone >= c.skel.bones.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    std::vector<uint32_t>& a = c.ov.add_roots;
    std::vector<uint32_t>& r = c.ov.remove_roots;
    for (size_t i = a.size(); i-- > 0;)
        if (a[i] == bone) a.erase(a.begin() + static_cast<std::ptrdiff_t>(i));
    bool have = false;
    for (uint32_t x : r)
        if (x == bone) have = true;
    if (!have) r.push_back(bone);
    invalidate_chains(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_build_model(MiyuraRigContext* ctx, const MiyuraRigBuildOptions* opts, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    uint32_t flags = 0;
    if (opts) {
        if (opts->struct_size != sizeof(MiyuraRigBuildOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
        if ((opts->flags & ~MIYURA_RIG_BUILD_FLAGS_KNOWN) != 0u || opts->reserved0[0] != 0u || opts->reserved0[1] != 0u)
            return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        const uint32_t both = MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY | MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY;
        if ((opts->flags & both) == both) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        flags = opts->flags;
    }
    RIG_TRY
    clear_error(err);
    Error e;
    if (!context_build(ctx->c, flags, e)) return report(err, e);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_model_counts(const MiyuraRigContext* ctx, MiyuraRigModelCounts* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigModelCounts)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!ctx->c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    const BuiltModel& m = ctx->c.model;
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigModelCounts);
    out->chain_count = m.chain_count;
    out->sheet_count = m.sheet_count;
    out->collider_count = static_cast<uint32_t>(m.colliders.size());
    out->root_slot_count = static_cast<uint32_t>(m.root_slot_bone.size());
    out->collider_slot_count = static_cast<uint32_t>(m.collider_slot_bone.size());
    out->total_chain_nodes = m.total_chain_nodes;
    out->total_sheet_nodes = m.total_sheet_nodes;
    out->output_bone_count = static_cast<uint32_t>(m.out_rows.size());
    out->skipped_chain_count = m.skipped;
    out->diag_collider_count = static_cast<uint32_t>(m.colliders.size());
    out->diag_pushout_count = static_cast<uint32_t>(m.pushouts.size());
    out->diag_adjust_count = static_cast<uint32_t>(m.adjusts.size());
    return MIYURA_RIG_OK;
}

#if defined(MIYURA_RIG_EXPERIMENTS)
/* Ablation builds only, not declared in the public header: bits of build/experiment.h. */
MIYURA_RIG_API void miyura_rig_experiment_sheet(uint32_t bits) { g_sheet_experiment.store(bits, std::memory_order_relaxed); }
#endif

}  // extern "C"
