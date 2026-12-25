// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <utility>
#include <vector>

#include "api/abi_util.h"
#include "build/build.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_physics_rig(MiyuraRigContext* ctx, const MiyuraRigPhysicsBody* bodies,
                                                          uint32_t body_count, const MiyuraRigPhysicsJoint* joints,
                                                          uint32_t joint_count, uint32_t flags, MiyuraRigError* err) {
    if (!ctx || (!bodies && body_count) || (!joints && joint_count)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if ((flags & ~MIYURA_RIG_PHYS_FLAGS_KNOWN) != 0u) return report_code(err, CODE_BAD_FLAGS, OBJ_MODEL);
    if (!c.has_skel) return report_code(err, CODE_WRONG_STATE, OBJ_MODEL);
    PhysRig pr;
    std::vector<NativePrim> made;
    Error e;
    if (!phys_from_host(c.conv, c.skel, bodies, body_count, joints, joint_count, flags, pr, made, e)) return report(err, e);
    size_t kept = 0;
    for (const NativePrim& p : c.prims)
        if (p.source != MIYURA_RIG_COLLIDER_SOURCE_PMX) ++kept;
    if (kept + made.size() > MIYURA_MAX_COLLIDERS) return report_code(err, CODE_LIMIT_EXCEEDED, OBJ_COLLIDER);
    // the PMX colliders are replaced; other sources stay
    std::vector<NativePrim> next;
    next.reserve(kept + made.size());
    for (const NativePrim& p : c.prims)
        if (p.source != MIYURA_RIG_COLLIDER_SOURCE_PMX) next.push_back(p);
    for (NativePrim& p : made) {
        p.id = c.next_prim_id++;
        next.push_back(p);
    }
    c.prims = std::move(next);
    c.phys = std::move(pr);
    invalidate_chains(c);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_physics_rig(MiyuraRigContext* ctx) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    Context& c = ctx->c;
    if (c.phys.active) {
        c.phys = PhysRig();
        invalidate_chains(c);
    }
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_physics_rig_info(const MiyuraRigContext* ctx, MiyuraRigPhysicsRigInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigPhysicsRigInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const Context& c = ctx->c;
    const PhysRig& p = c.phys;
    *out = MiyuraRigPhysicsRigInfo{};
    out->struct_size = sizeof(MiyuraRigPhysicsRigInfo);
    out->active = p.active ? 1u : 0u;
    out->body_count = static_cast<uint32_t>(p.bodies.size());
    out->joint_count = static_cast<uint32_t>(p.joint_a.size());
    out->dynamic_body_count = p.dynamic_count;
    out->static_prim_count = p.static_prims;
    out->ignored_body_count = p.ignored;
    out->flags = p.flags;
    if (p.active && c.has_chains)
        for (const ChainTopo& t : c.chains)
            if (t.flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) ++out->mixed_filter_chain_count;
    return MIYURA_RIG_OK;
}

}  // extern "C"
