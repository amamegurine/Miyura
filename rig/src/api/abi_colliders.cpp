// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "api/abi_util.h"
#include "build/build.h"
#include "topo/context.h"

using namespace miyura_rig;

extern "C" {

MIYURA_RIG_API MiyuraRigStatus miyura_rig_add_collider(MiyuraRigContext* ctx, const MiyuraRigColliderDesc* desc,
                                                       uint32_t* out_id, MiyuraRigError* err) {
    if (!ctx || !desc || !out_id) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (desc->struct_size != sizeof(MiyuraRigColliderDesc)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_skel) return report_code(err, CODE_WRONG_STATE, OBJ_COLLIDER);
    if (c.prims.size() >= MIYURA_MAX_COLLIDERS) return report_code(err, CODE_LIMIT_EXCEEDED, OBJ_COLLIDER);
    NativePrim p;
    Error e;
    if (!prim_from_desc(c.conv, c.skel, *desc, p, e)) return report(err, e);
    p.id = c.next_prim_id++;
    c.prims.push_back(p);
    c.built = false;
    *out_id = p.id;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_remove_collider(MiyuraRigContext* ctx, uint32_t id, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    Context& c = ctx->c;
    for (size_t i = 0; i < c.prims.size(); ++i)
        if (c.prims[i].id == id) {
            c.prims.erase(c.prims.begin() + static_cast<std::ptrdiff_t>(i));
            c.built = false;
            return MIYURA_RIG_OK;
        }
    return report_code(err, CODE_NOT_FOUND, OBJ_COLLIDER);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_colliders(MiyuraRigContext* ctx, uint32_t source_kind, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    if (source_kind < MIYURA_RIG_COLLIDER_SOURCE_HOST || source_kind > MIYURA_RIG_COLLIDER_SOURCE_WORLD)
        return report_code(err, CODE_BAD_COLLIDER, OBJ_COLLIDER);
    Context& c = ctx->c;
    for (size_t i = c.prims.size(); i-- > 0;)
        if (c.prims[i].source == source_kind) {
            c.prims.erase(c.prims.begin() + static_cast<std::ptrdiff_t>(i));
            c.built = false;
        }
    return MIYURA_RIG_OK;
}

}  // extern "C"
