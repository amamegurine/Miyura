// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>

#include "build/build.h"
#include "build/build_internal.h"

namespace miyura_rig {

namespace {

bool bad(Error& err, uint32_t code) {
    err = Error();
    err.code = code;
    err.object_kind = OBJ_COLLIDER;
    return false;
}
bool finite(double v) { return std::isfinite(v); }

V3 local_v(const HostConvention& c, const double v[3]) {
    double o[3];
    convert_local_d(c, v, o);
    return v3(o[0], o[1], o[2]);
}

// Automatic zone of a bone: its own body zone, else the nearest ancestor's; none (a prop, or no body) -> every zone.
uint32_t auto_zone(const BodyFrame& fr, const Skeleton& sk, int32_t bone) {
    for (int32_t b = bone; b >= 0; b = sk.bones[static_cast<size_t>(b)].parent)
        if (static_cast<size_t>(b) < fr.zone.size() && fr.zone[static_cast<size_t>(b)] != 0)
            return fr.zone[static_cast<size_t>(b)];
    return MIYURA_RIG_ZONE_LAYER_ALL;
}

}  // namespace

// Host 4x4 (double, the convention's matrix order) -> rigid authority matrix. world: the translation is a position
// (reference origin removed); otherwise a local offset (unit scale only). any_scale false: the frame must be rigid
// with unit scale (a primitive's lengths are given in its own frame); true: any positive scale is dropped (PMX bodies).
uint32_t host_frame_to_authority(const HostConvention& c, const double m16[16], bool world, bool any_scale, M4& out) {
    double T[4][4];
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) {
            T[r][k] = c.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR ? m16[4 * r + k] : m16[4 * k + r];
            if (!finite(T[r][k])) return CODE_NON_FINITE_INPUT;
        }
    const double tol = 1e-6;
    if (std::fabs(T[3][0]) > tol || std::fabs(T[3][1]) > tol || std::fabs(T[3][2]) > tol || std::fabs(T[3][3] - 1.0) > tol)
        return CODE_BAD_MATRIX;
    double M[3][3], R[3][3], s = 0.0;
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 3; ++k) M[r][k] = T[r][k];
    if (any_scale) {  // columns normalized, then the uniform check on the result
        for (int k = 0; k < 3; ++k) {
            const double l = std::sqrt(M[0][k] * M[0][k] + M[1][k] * M[1][k] + M[2][k] * M[2][k]);
            if (!(l > 1e-12)) return CODE_NON_RIGID;
            for (int r = 0; r < 3; ++r) M[r][k] /= l;
        }
    }
    const uint32_t code = check_uniform_scale_3x3_d(M, s, R);
    if (code != CODE_NONE) return code;
    if (std::fabs(s - 1.0) > 1e-3) return CODE_NON_UNIFORM_SCALE;
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            const double v = R[c.perm[j]][c.perm[l]];
            out.m[4 * j + l] = (c.sign[j] * c.sign[l] > 0) ? v : -v;
        }
    const double t[3] = {T[0][3], T[1][3], T[2][3]};
    double ta[3];
    if (world) convert_point_d(c, t, ta);
    else convert_local_d(c, t, ta);
    out.m[3] = ta[0];
    out.m[7] = ta[1];
    out.m[11] = ta[2];
    out.m[12] = out.m[13] = out.m[14] = 0.0;
    out.m[15] = 1.0;
    return CODE_NONE;
}

bool prim_from_desc(const HostConvention& cv, const Skeleton& sk, const MiyuraRigColliderDesc& d, NativePrim& out, Error& err) {
    if (d.kind == MIYURA_COLLIDER_ELLIPSOID) return bad(err, CODE_UNSUPPORTED);
    if (d.kind > MIYURA_COLLIDER_HALF_SPACE_PLANE) return bad(err, CODE_BAD_COLLIDER);
    if (d.source_kind < MIYURA_RIG_COLLIDER_SOURCE_HOST || d.source_kind > MIYURA_RIG_COLLIDER_SOURCE_WORLD)
        return bad(err, CODE_BAD_COLLIDER);
    if (d.flags != 0u) return bad(err, CODE_BAD_FLAGS);
    const bool world = d.source_kind == MIYURA_RIG_COLLIDER_SOURCE_WORLD;
    if (world != (d.bone == MIYURA_RIG_BONE_NONE)) return bad(err, CODE_BAD_BONE_INDEX);
    if (!world && d.bone >= sk.bones.size()) return bad(err, CODE_BAD_BONE_INDEX);
    for (int k = 0; k < 3; ++k)
        if (!finite(d.p0[k]) || !finite(d.p1[k]) || !finite(d.radii[k])) return bad(err, CODE_NON_FINITE_INPUT);
    if (!std::isfinite(d.surface_friction) || !std::isfinite(d.barrier_width) || !std::isfinite(d.barrier_stiffness) ||
        !std::isfinite(d.one_sided_margin))
        return bad(err, CODE_NON_FINITE_INPUT);
    if (!(d.surface_friction >= 0.0f && d.surface_friction <= 1.0f) || !(d.barrier_stiffness >= 0.0f && d.barrier_stiffness <= 1.0f) ||
        !(d.barrier_width >= 0.0f) || !(d.one_sided_margin >= 0.0f))
        return bad(err, CODE_BAD_COLLIDER);
    switch (d.kind) {
        case MIYURA_COLLIDER_SPHERE:
        case MIYURA_COLLIDER_CAPSULE:
            if (!(d.radii[0] > 0.0)) return bad(err, CODE_BAD_COLLIDER);
            break;
        case MIYURA_COLLIDER_TAPERED_CAPSULE:
            if (!(d.radii[0] >= 0.0) || !(d.radii[1] >= 0.0) || !(d.radii[0] > 0.0 || d.radii[1] > 0.0)) return bad(err, CODE_BAD_COLLIDER);
            break;
        case MIYURA_COLLIDER_OBB:
            if (!(d.radii[0] > 0.0) || !(d.radii[1] > 0.0) || !(d.radii[2] > 0.0)) return bad(err, CODE_BAD_COLLIDER);
            break;
        default: {  // plane
            const double l = std::sqrt(d.p1[0] * d.p1[0] + d.p1[1] * d.p1[1] + d.p1[2] * d.p1[2]);
            if (!(l > 1e-9)) return bad(err, CODE_BAD_COLLIDER);
            break;
        }
    }
    NativePrim p;
    const uint32_t code = host_frame_to_authority(cv, d.local, world, false, p.local);
    if (code != CODE_NONE) return bad(err, code);
    p.kind = d.kind;
    p.source = d.source_kind;
    p.layer_mask = d.layer_mask;
    p.bone = world ? -1 : static_cast<int32_t>(d.bone);
    p.p0 = local_v(cv, d.p0);
    if (d.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
        double n[3];
        convert_dir_d(cv, d.p1, n);
        p.p1 = norm3(v3(n[0], n[1], n[2]), v3(0.0, 1.0, 0.0));
    } else {
        p.p1 = local_v(cv, d.p1);
    }
    if (d.kind == MIYURA_COLLIDER_OBB) {  // half extents follow the axis permutation
        const V3 h = local_v(cv, d.radii);
        p.radii = v3(std::fabs(h.x), std::fabs(h.y), std::fabs(h.z));
    } else {
        p.radii = v3(d.radii[0] * cv.unit_scale, d.radii[1] * cv.unit_scale, d.radii[2] * cv.unit_scale);
    }
    p.friction = d.surface_friction;
    p.barrier_w = static_cast<float>(static_cast<double>(d.barrier_width) * cv.unit_scale);
    p.barrier_k = d.barrier_stiffness;
    p.one_sided = static_cast<float>(static_cast<double>(d.one_sided_margin) * cv.unit_scale);
    out = p;
    return true;
}

Collider collider_from_prim(const NativePrim& p, const Skeleton& sk, const BodyFrame& fr) {
    Collider k;
    k.kind = p.kind;
    k.prim_id = p.id;
    k.source = p.source;
    k.bone_a = k.bone_b = p.bone;
    k.frame = p.bone >= 0 ? m4_mul(bone_rest(sk, static_cast<uint32_t>(p.bone)), p.local) : p.local;
    k.p0 = p.p0;
    k.p1 = p.p1;
    k.radii = p.radii;
    k.friction = p.friction;
    k.barrier_w = p.barrier_w;
    k.barrier_k = p.barrier_k;
    k.one_sided = p.one_sided;
    k.zone = p.layer_mask != 0u ? p.layer_mask : (p.bone >= 0 ? auto_zone(fr, sk, p.bone) : MIYURA_RIG_ZONE_LAYER_ALL);
    // A PMX body filters by its group bit, which says nothing about the limb: that is the zone of the bone it hangs on.
    if (p.source == MIYURA_RIG_COLLIDER_SOURCE_PMX && p.bone >= 0) k.part = auto_zone(fr, sk, p.bone);
    k.a = m4_point(k.frame, p.p0);
    switch (p.kind) {
        case MIYURA_COLLIDER_SPHERE:
            k.b = k.a;
            k.fit_radius = p.radii.x;
            break;
        case MIYURA_COLLIDER_CAPSULE:
            k.b = m4_point(k.frame, p.p1);
            k.fit_radius = p.radii.x;
            break;
        case MIYURA_COLLIDER_TAPERED_CAPSULE:
            k.b = m4_point(k.frame, p.p1);
            k.fit_radius = p.radii.x > p.radii.y ? p.radii.x : p.radii.y;
            break;
        case MIYURA_COLLIDER_OBB:
            k.b = k.a;
            k.fit_radius = 0.0;
            break;
        default:  // plane: b - a is the normal
            k.b = k.a + m4_dir(k.frame, p.p1);
            k.fit_radius = 0.0;
            break;
    }
    k.margin = 0.0;
    k.effective = k.fit_radius;
    if (p.bone >= 0) k.core_flags |= MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
    const bool round = p.kind == MIYURA_COLLIDER_SPHERE || p.kind == MIYURA_COLLIDER_CAPSULE || p.kind == MIYURA_COLLIDER_TAPERED_CAPSULE;
    const uint32_t part = collider_part(k);
    if (round && p.bone >= 0 && (part == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND || part == MIYURA_RIG_ZONE_LAYER_UPPER_ARM))
        k.core_flags |= MIYURA_COLL_FLAG_SWEPT_CCD;
    if (p.barrier_w > 0.0f) k.core_flags |= MIYURA_COLL_FLAG_NEAR_BARRIER;
    if (p.leg && p.bone >= 0) k.core_flags |= MIYURA_COLL_FLAG_LEG;
    return k;
}

void merge_collider_sources(const std::vector<NativePrim>& prims, const std::vector<Collider>& fitted, const Skeleton& sk,
                            const BodyFrame& fr, uint32_t flags, std::vector<Collider>& out, std::vector<uint32_t>& skipped) {
    out.clear();
    skipped.clear();
    const bool fit_only = (flags & MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY) != 0u;
    const bool native_only = (flags & MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY) != 0u;
    std::vector<uint8_t> covered;
    if (!fit_only && !prims.empty()) {
        covered.assign(sk.bones.size(), 0u);
        for (const NativePrim& p : prims) {
            out.push_back(collider_from_prim(p, sk, fr));
            if (p.bone >= 0) covered[static_cast<size_t>(p.bone)] = 1u;
        }
    }
    if (native_only) return;
    for (const Collider& k : fitted) {
        if (!covered.empty() && k.bone_a >= 0 && static_cast<size_t>(k.bone_a) < covered.size() && covered[static_cast<size_t>(k.bone_a)]) {
            skipped.push_back(static_cast<uint32_t>(k.bone_a));  // SKIPPED_EXISTING (report SOURCES section)
            continue;
        }
        out.push_back(k);
    }
}

}  // namespace miyura_rig
