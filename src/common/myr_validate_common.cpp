// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "common/myr_model.h"

namespace miyura {

// First non-finite float among `n` floats starting at byte offset `off` of `base`, as a byte offset; or
// MIYURA_ERROR_NO_FIELD when all are finite.
uint32_t first_nonfinite(const void* base, uint32_t off, uint32_t n) {
    const float* f = reinterpret_cast<const float*>(static_cast<const uint8_t*>(base) + off);
    for (uint32_t i = 0; i < n; ++i) {
        if (!is_finite_f32(f[i])) return off + i * 4u;
    }
    return MIYURA_ERROR_NO_FIELD;
}

MiyuraStatus validate_ground_plane(const MiyuraGroundPlane* gp, ErrDetail* e, uint32_t stage) {
    using G = MiyuraGroundPlane;
    if (!gp) return MIYURA_OK;
    if (gp->struct_size != sizeof(MiyuraGroundPlane)) return efail(e, MIYURA_ERR_STRUCT_SIZE, stage, MYR_OFF(G, struct_size));
    if (gp->reserved0 != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, reserved0));
    if ((gp->flags & ~MIYURA_GROUND_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, flags));
    // normal .. stiffness_scale are the nine consecutive floats from offset 8
    const uint32_t nf = first_nonfinite(gp, MYR_OFF(G, normal), 9u);
    if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, stage, nf);
    if (gp->margin < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, margin));
    if (!in_01(gp->restitution)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, restitution));
    if (!in_01(gp->static_friction)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, static_friction));
    if (!in_01(gp->dynamic_friction)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, dynamic_friction));
    if (!(gp->stiffness_scale > 0.0f && gp->stiffness_scale <= 1.0f)) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, stiffness_scale));
    }
    if (gp->flags & MIYURA_GROUND_FLAG_ENABLED) {
        const float nlen = sqrt_f32(len2(V3{gp->normal[0], gp->normal[1], gp->normal[2]}));
        if (abs_f32(nlen - 1.0f) > 1.0e-3f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, stage, MYR_OFF(G, normal));
    }
    return MIYURA_OK;
}

MiyuraStatus validate_wind_desc(const MiyuraWindFieldDesc* wd, ErrDetail* e) {
    using W = MiyuraWindFieldDesc;
    const uint32_t st = MIYURA_STAGE_FRAME_INPUT;
    if (!wd) return MIYURA_OK;
    if (wd->struct_size != sizeof(MiyuraWindFieldDesc)) return efail(e, MIYURA_ERR_STRUCT_SIZE, st, MYR_OFF(W, struct_size));
    if ((wd->flags & ~MIYURA_WIND_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, flags));
    for (int i = 0; i < 4; ++i) {
        if (wd->reserved0[i] != 0u) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, reserved0) + static_cast<uint32_t>(i) * 4u);
        }
    }
    // base_velocity_mps .. phase_offset_rad: nine consecutive floats from offset 8
    const uint32_t nf = first_nonfinite(wd, MYR_OFF(W, base_velocity_mps), 9u);
    if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, st, nf);
    if (wd->gust_amplitude_mps < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, gust_amplitude_mps));
    if (wd->gust_freq_hz < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, gust_freq_hz));
    if (wd->turbulence_amplitude_mps < 0.0f) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, turbulence_amplitude_mps));
    }
    if (wd->turbulence_freq_hz < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, st, MYR_OFF(W, turbulence_freq_hz));
    return MIYURA_OK;
}

// item 1, first three steps (after the NULL check): descriptor size, then version.
MiyuraStatus validate_model_head(const MiyuraModelDesc* desc, ErrDetail* e) {
    using M = MiyuraModelDesc;
    if (desc->struct_size != sizeof(MiyuraModelDesc)) {
        return efail(e, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, MYR_OFF(M, struct_size));
    }
    if (desc->abi_major != MIYURA_ABI_MAJOR) {
        return efail(e, MIYURA_ERR_UNSUPPORTED_VERSION, MIYURA_STAGE_VERSION, MYR_OFF(M, abi_major));
    }
    if (desc->abi_minor > 1u) {  // 0 (a 2.0 descriptor) or 1
        return efail(e, MIYURA_ERR_UNSUPPORTED_VERSION, MIYURA_STAGE_VERSION, MYR_OFF(M, abi_minor));
    }
    return MIYURA_OK;
}

// item 1 from the model flags on (size and version already checked).
MiyuraStatus validate_model_body(const MiyuraModelDesc* desc, ErrDetail* e) {
    using M = MiyuraModelDesc;
    const uint32_t sm = MIYURA_STAGE_MODEL;
    if (desc->flags != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, flags));
    if (desc->reserved0 != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, reserved0));
    if (desc->chain_count > MIYURA_MAX_CHAINS) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, chain_count));
    if (desc->sheet_count > MIYURA_MAX_SHEETS) return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, sheet_count));
    if (desc->collider_count > MIYURA_MAX_COLLIDERS) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, collider_count));
    }
    if (desc->warmup_steps_default > MIYURA_MAX_WARMUP_STEPS) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, sm, MYR_OFF(M, warmup_steps_default));
    }
    if (desc->chain_count > 0u && !desc->chains) return efail(e, MIYURA_ERR_INVALID_ARG, sm, MYR_OFF(M, chains));
    if (desc->sheet_count > 0u && !desc->sheets) return efail(e, MIYURA_ERR_INVALID_ARG, sm, MYR_OFF(M, sheets));
    if (desc->collider_count > 0u && !desc->colliders) return efail(e, MIYURA_ERR_INVALID_ARG, sm, MYR_OFF(M, colliders));
    {
        const uint32_t nf = first_nonfinite(desc, MYR_OFF(M, gravity_mps2), 3u);
        if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, sm, nf);
    }

    if (desc->time_config) {
        using T = MiyuraTimeConfig;
        const uint32_t s = MIYURA_STAGE_TIME;
        const MiyuraTimeConfig* tc = desc->time_config;
        if (tc->struct_size != sizeof(MiyuraTimeConfig)) return efail(e, MIYURA_ERR_STRUCT_SIZE, s, MYR_OFF(T, struct_size));
        if (tc->reserved0 != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, reserved0));
        if ((tc->flags & ~MIYURA_TIME_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, flags));
        if (tc->policy > MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, policy));
        }
        if (tc->max_substeps < 1u || tc->max_substeps > MIYURA_MAX_SUBSTEPS) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, max_substeps));
        }
        const uint32_t nf = first_nonfinite(tc, MYR_OFF(T, fixed_dt_seconds), 3u);
        if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, s, nf);
        if (!(tc->fixed_dt_seconds > 0.0f)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, fixed_dt_seconds));
        if (!(tc->max_dt_clamp > 0.0f)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, max_dt_clamp));
        if (!in_range(tc->time_scale, 0.0f, 4.0f)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(T, time_scale));
    }

    MiyuraStatus gst = validate_ground_plane(desc->ground_plane, e, MIYURA_STAGE_GROUND);
    if (gst != MIYURA_OK) return gst;

    for (uint32_t k = 0; k < desc->collider_count; ++k) {
        using C = MiyuraColliderDesc;
        const uint32_t s = MIYURA_STAGE_COLLIDER;
        const int32_t ki = static_cast<int32_t>(k);
        const MiyuraColliderDesc& c = desc->colliders[k];
        if (c.struct_size != sizeof(MiyuraColliderDesc)) return efail(e, MIYURA_ERR_STRUCT_SIZE, s, MYR_OFF(C, struct_size), ki);
        if (c.reserved0 != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, reserved0), ki);
        if (c.reserved1[0] != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, reserved1), ki);
        if (c.reserved1[1] != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, reserved1) + 4u, ki);
        if (c.kind > MIYURA_COLLIDER_HALF_SPACE_PLANE) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, kind), ki);
        if ((c.flags & ~MIYURA_COLL_FLAGS_KNOWN) != 0u) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, flags), ki);
        if (c.transform_slot < -1) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, transform_slot), ki);
        if (c.transform_slot >= 0 &&
            static_cast<uint32_t>(c.transform_slot) >= desc->collider_transform_slot_count) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, transform_slot), ki);
        }
        if ((c.flags & MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM) && c.transform_slot < 0) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, transform_slot), ki);
        }
        // p0, p1, radii, outward_hint, then the four scalars (the 2.0 test order; same status for all)
        uint32_t nf = first_nonfinite(&c, MYR_OFF(C, p0), 9u);
        if (nf == MIYURA_ERROR_NO_FIELD) nf = first_nonfinite(&c, MYR_OFF(C, outward_hint), 3u);
        if (nf == MIYURA_ERROR_NO_FIELD) nf = first_nonfinite(&c, MYR_OFF(C, barrier_width), 4u);
        if (nf != MIYURA_ERROR_NO_FIELD) return efail(e, MIYURA_ERR_NON_FINITE_INPUT, s, nf, ki);
        for (uint32_t r = 0; r < 3u; ++r) {
            if (c.radii[r] < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, radii) + r * 4u, ki);
        }
        if (c.barrier_width < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, barrier_width), ki);
        if (!in_01(c.barrier_stiffness)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, barrier_stiffness), ki);
        if (!in_01(c.surface_friction)) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, surface_friction), ki);
        if (c.one_sided_margin < 0.0f) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, one_sided_margin), ki);
        if (c.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
            const float nl = sqrt_f32(len2(V3{c.p1[0], c.p1[1], c.p1[2]}));
            if (nl < k::EPS_GEOM) return efail(e, MIYURA_ERR_VALIDATION_FAILED, s, MYR_OFF(C, p1), ki);
        }
    }

    const MiyuraStatus cst = validate_chains_desc(desc, e);
    if (cst != MIYURA_OK) return cst;

    const MiyuraStatus sst = validate_sheets_desc(desc, e);
    if (sst != MIYURA_OK) return sst;

    return MIYURA_OK;
}

MiyuraStatus validate_model_desc(const MiyuraModelDesc* desc, ErrDetail* e) {
    if (!desc) return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT);
    const MiyuraStatus st = validate_model_head(desc, e);
    if (st != MIYURA_OK) return st;
    return validate_model_body(desc, e);
}

}  // namespace miyura
