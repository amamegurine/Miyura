// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>

#include "build/build.h"
#include "build/build_internal.h"

namespace miyura_rig {

namespace {

bool bad(Error& err, uint32_t code, int32_t index) {
    err = Error();
    err.code = code;
    err.object_kind = OBJ_COLLIDER;
    err.object_index = index;
    return false;
}

}  // namespace

bool phys_from_host(const HostConvention& cv, const Skeleton& sk, const MiyuraRigPhysicsBody* bodies, uint32_t body_count,
                    const MiyuraRigPhysicsJoint* joints, uint32_t joint_count, uint32_t flags, PhysRig& out,
                    std::vector<NativePrim>& prims, Error& err) {
    PhysRig pr;
    pr.active = true;
    pr.flags = flags;
    prims.clear();
    for (uint32_t i = 0; i < body_count; ++i) {
        const MiyuraRigPhysicsBody& b = bodies[i];
        const int32_t idx = static_cast<int32_t>(i);
        if (b.bone != MIYURA_RIG_BONE_NONE && b.bone >= sk.bones.size()) return bad(err, CODE_BAD_BONE_INDEX, idx);
        if (b.kind > MIYURA_RIG_PBODY_DYNAMIC_ALIGNED || b.shape > MIYURA_RIG_SHAPE_BOX || b.group > 15u ||
            b.ignore_mask > 0xFFFFu)
            return bad(err, CODE_BAD_COLLIDER, idx);
        if (b.flags != 0u) return bad(err, CODE_BAD_FLAGS, idx);
        for (int k = 0; k < 3; ++k) {
            if (!std::isfinite(b.size[k])) return bad(err, CODE_NON_FINITE_INPUT, idx);
            if (b.size[k] < 0.0) return bad(err, CODE_BAD_COLLIDER, idx);
        }
        PhysBody p;
        p.kind = b.kind;
        p.shape = b.shape;
        p.group = b.group;
        p.ignore = b.ignore_mask;
        for (int k = 0; k < 3; ++k) p.size[k] = b.size[k] * cv.unit_scale;
        M4 W;
        uint32_t code = host_frame_to_authority(cv, b.world_matrix, true, true, W);
        if (code != CODE_NONE) return bad(err, code, idx);
        bool has_ref = false;
        for (int k = 0; k < 16; ++k) has_ref = has_ref || b.ref_bone_world[k] != 0.0;
        M4 ref;
        if (has_ref) {
            code = host_frame_to_authority(cv, b.ref_bone_world, true, true, ref);
            if (code != CODE_NONE) return bad(err, code, idx);
        }
        if (b.bone == MIYURA_RIG_BONE_NONE) {
            ++pr.ignored;
        } else {
            p.bone = static_cast<int32_t>(b.bone);
            if (!has_ref) ref = bone_rest(sk, b.bone);
            p.rel = m4_mul(m4_rigid_inv(ref), W);
            if (b.kind != MIYURA_RIG_PBODY_STATIC) ++pr.dynamic_count;
        }
        pr.bodies.push_back(p);

        // static body -> PMX collider
        if (b.kind != MIYURA_RIG_PBODY_STATIC || b.bone == MIYURA_RIG_BONE_NONE || (flags & MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS))
            continue;
        NativePrim n;
        n.source = MIYURA_RIG_COLLIDER_SOURCE_PMX;
        n.bone = p.bone;
        n.local = p.rel;
        n.layer_mask = 1u << (MIYURA_RIG_PMX_LAYER_SHIFT + b.group);
        double v[3];
        bool ok = false;
        switch (b.shape) {
            case MIYURA_RIG_SHAPE_SPHERE:
                n.kind = MIYURA_COLLIDER_SPHERE;
                n.radii = v3(p.size[0], p.size[0], p.size[0]);
                ok = p.size[0] > 0.0;
                break;
            case MIYURA_RIG_SHAPE_CAPSULE: {
                n.kind = MIYURA_COLLIDER_CAPSULE;
                const double h[3] = {0.0, 0.5 * b.size[1], 0.0};
                convert_local_d(cv, h, v);
                n.p0 = v3(-v[0], -v[1], -v[2]);
                n.p1 = v3(v[0], v[1], v[2]);
                n.radii = v3(p.size[0], p.size[0], p.size[0]);
                ok = p.size[0] > 0.0;
                break;
            }
            default: {
                n.kind = MIYURA_COLLIDER_OBB;  // exact box (0.1.1 took the bone-axis bounding box)
                convert_local_d(cv, b.size, v);
                n.radii = v3(std::fabs(v[0]), std::fabs(v[1]), std::fabs(v[2]));
                ok = n.radii.x > 0.0 && n.radii.y > 0.0 && n.radii.z > 0.0;
                break;
            }
        }
        if (!ok) continue;
        prims.push_back(n);
        ++pr.static_prims;
    }
    for (uint32_t j = 0; j < joint_count; ++j) {
        const MiyuraRigPhysicsJoint& jt = joints[j];
        if (jt.body_a >= body_count || jt.body_b >= body_count || jt.body_a == jt.body_b) {
            err = Error();
            err.code = CODE_BAD_INDEX;
            err.object_kind = OBJ_COLLIDER;
            err.object_index = static_cast<int32_t>(j);
            return false;
        }
        pr.joint_a.push_back(jt.body_a);
        pr.joint_b.push_back(jt.body_b);
    }
    out = std::move(pr);
    return true;
}

}  // namespace miyura_rig
