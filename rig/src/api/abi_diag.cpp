// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <vector>

#include "api/abi_util.h"
#include "session/session.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

/* ------------------------------------------------------------------ diagnostics */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_colliders(const MiyuraRigContext* ctx, MiyuraRigDiagCollider* out, uint32_t cap,
                                                             uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    RIG_TRY
    const Context& c = ctx->c;
    std::vector<MiyuraRigDiagCollider> rows(c.model.colliders.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        const Collider& k = c.model.colliders[i];
        MiyuraRigDiagCollider& r = rows[i];
        std::memset(&r, 0, sizeof(r));
        r.struct_size = sizeof(MiyuraRigDiagCollider);
        r.collider_index = static_cast<uint32_t>(i);
        r.bone_a = k.bone_a;
        r.bone_b = k.bone_b;
        r.zone_layer_mask = k.zone;
        r.source_kind = k.source;
        const double a[3] = {k.a.x, k.a.y, k.a.z}, b[3] = {k.b.x, k.b.y, k.b.z};
        double h[3];
        authority_to_host_point(c.conv, a, h);
        for (int j = 0; j < 3; ++j) r.point_a[j] = to_f32(h[j]);
        authority_to_host_point(c.conv, b, h);
        for (int j = 0; j < 3; ++j) r.point_b[j] = to_f32(h[j]);
        r.fit_radius = to_f32(k.fit_radius / c.conv.unit_scale);
        r.effective_radius = to_f32(k.effective / c.conv.unit_scale);
        r.inflation_margin = to_f32(k.margin / c.conv.unit_scale);
        if (k.core_flags & MIYURA_COLL_FLAG_SWEPT_CCD) r.flags |= MIYURA_RIG_DIAG_COLLIDER_FLAG_SWEPT_CCD;
        if (k.core_flags & MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM) r.flags |= MIYURA_RIG_DIAG_COLLIDER_FLAG_DYNAMIC;
        if (k.overridden) r.flags |= MIYURA_RIG_DIAG_COLLIDER_FLAG_OVERRIDDEN;
    }
    return copy_rows(rows, out, cap, out_count);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_pushouts(const MiyuraRigContext* ctx, MiyuraRigDiagPushout* out, uint32_t cap,
                                                            uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    RIG_TRY
    const Context& c = ctx->c;
    std::vector<MiyuraRigDiagPushout> rows(c.model.pushouts.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        const PushoutRow& p = c.model.pushouts[i];
        MiyuraRigDiagPushout& r = rows[i];
        std::memset(&r, 0, sizeof(r));
        r.struct_size = sizeof(MiyuraRigDiagPushout);
        r.body_kind = p.body_kind;
        r.body_index = p.body_index;
        r.node_index = p.node_index;
        r.bone_index = p.bone_index;
        r.flags = p.flags;
        const double a[3] = {p.delta.x, p.delta.y, p.delta.z};
        double h[3];
        authority_to_host_length_vec(c.conv, a, h);
        for (int j = 0; j < 3; ++j) r.pushout_delta[j] = to_f32(h[j]);
        r.raw_penetration_m = to_f32(p.raw_pen);
        r.cap_limit_m = to_f32(p.cap);
        r.primary_collider_index = p.primary;
    }
    return copy_rows(rows, out, cap, out_count);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_collider_adjusts(const MiyuraRigContext* ctx, MiyuraRigDiagColliderAdjust* out,
                                                                    uint32_t cap, uint32_t* out_count) {
    if (!ctx || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    RIG_TRY
    const Context& c = ctx->c;
    std::vector<MiyuraRigDiagColliderAdjust> rows(c.model.adjusts.size());
    for (size_t i = 0; i < rows.size(); ++i) {
        const AdjustRow& a = c.model.adjusts[i];
        MiyuraRigDiagColliderAdjust& r = rows[i];
        std::memset(&r, 0, sizeof(r));
        r.struct_size = sizeof(MiyuraRigDiagColliderAdjust);
        r.body_kind = a.body_kind;
        r.body_index = a.body_index;
        r.collider_index = a.collider;
        r.zone_layer_mask = a.zone;
        r.body_layer_mask = a.body_mask;
        r.filter_status = a.status;
        r.min_node_index = a.min_node;
        r.fit_radius = to_f32(a.fit_radius / c.conv.unit_scale);
        r.tightened_radius = to_f32(a.tightened / c.conv.unit_scale);
        r.node_exclude_mask = a.exclude;
    }
    return copy_rows(rows, out, cap, out_count);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_cloth_debug_mesh(const MiyuraRigSession* sess, uint32_t sheet_index,
                                                                       struct MiyuraSheetDebugParticle* out_p, uint32_t cap_p,
                                                                       uint32_t* n_p, struct MiyuraSheetDebugEdge* out_e,
                                                                       uint32_t cap_e, uint32_t* n_e) {
    if (!sess || !n_p || !n_e) return MIYURA_RIG_ERR_NULL_POINTER;
    if (sheet_index >= sess->model.sheet_count) return MIYURA_RIG_ERR_NOT_FOUND;
    return map_core(session_debug_mesh(*sess, sheet_index, out_p, cap_p, n_p, out_e, cap_e, n_e));
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_chain_nodes(const MiyuraRigSession* sess, uint32_t chain_index,
                                                                  float* out_xyz, uint32_t cap, uint32_t* out_count) {
    if (!sess || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    const BuiltModel& m = sess->model;
    int32_t core = -1;  // discovered chain -> core chain (bodies [0, chain_count) are the core chains)
    for (uint32_t bi = 0; bi < m.chain_count && core < 0; ++bi)
        if (!m.bodies[bi].src_chains.empty() && m.bodies[bi].src_chains[0] == chain_index) core = static_cast<int32_t>(bi);
    if (core < 0) return MIYURA_RIG_ERR_NOT_FOUND;
    const uint32_t n = m.bodies[static_cast<size_t>(core)].rows;
    *out_count = n;
    if (!out_xyz) return MIYURA_RIG_OK;  // size query, as the other diagnostic queries
    if (cap < n) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    const float* f = &sess->out_chain[static_cast<size_t>(sess->chain_first[static_cast<size_t>(core)]) * 16u];
    for (uint32_t i = 0; i < n; ++i, f += 16) {
        const double a[3] = {f[3], f[7], f[11]};  // row-major frame (m4_pos)
        double h[3];
        authority_to_host_point(sess->conv, a, h);
        for (int j = 0; j < 3; ++j) out_xyz[i * 3u + static_cast<uint32_t>(j)] = to_f32(h[j]);
    }
    return MIYURA_RIG_OK;
}

}  // extern "C"
