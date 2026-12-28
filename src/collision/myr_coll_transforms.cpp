// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "collision/myr_collision.h"

#include <cstddef>
#include <cstring>

#include "common/myr_geom_util.h"
#include "state/myr_ext.h"

namespace miyura {

void update_collider_targets(const Model& m, const StateView& S,
                             const float* collider_transforms_4x4, uint32_t count) {
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        const ColliderParam& cp = m.colliders[k];
        if (cp.transform_slot >= 0 && collider_transforms_4x4 != nullptr &&
            static_cast<uint32_t>(cp.transform_slot) < count) {
            const M4 M = orthonormalize_m4(load_m4(collider_transforms_4x4 + static_cast<size_t>(cp.transform_slot) * 16u));
            S.coll_cur_m[k] = M;
            if (cp.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE) {
                S.coll_cur_a[k] = transform_point(M, cp.p0);
                S.coll_cur_b[k] = normalize_or(transform_dir(M, cp.p1), V3{0.0f, 1.0f, 0.0f});
            } else {
                S.coll_cur_a[k] = transform_point(M, cp.p0);
                S.coll_cur_b[k] = transform_point(M, cp.p1);
            }
        } else {
            S.coll_cur_m[k] = m4_identity();
            S.coll_cur_a[k] = cp.p0;
            S.coll_cur_b[k] = cp.p1;
        }
        if (S.coll_has_prev[k] == 0u) {
            S.coll_prev_a[k] = S.coll_cur_a[k];
            S.coll_prev_b[k] = S.coll_cur_b[k];
            S.coll_prev_m[k] = S.coll_cur_m[k];
            S.coll_has_prev[k] = 1u;
        }
    }
}

void prepare_substep_colliders(const Model& m, const StateView& S, float t0, float t1, const uint8_t* trunc) {
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        const bool cut = trunc != nullptr && trunc[k] != 0u;
        const V3& a = cut ? S.coll_cur_a[k] : S.coll_prev_a[k];
        const V3& b = cut ? S.coll_cur_b[k] : S.coll_prev_b[k];
        const M4& mm = cut ? S.coll_cur_m[k] : S.coll_prev_m[k];
        S.coll_sub_a0[k] = lerp_v3(a, S.coll_cur_a[k], t0);
        S.coll_sub_b0[k] = lerp_v3(b, S.coll_cur_b[k], t0);
        S.coll_sub_a1[k] = lerp_v3(a, S.coll_cur_a[k], t1);
        S.coll_sub_b1[k] = lerp_v3(b, S.coll_cur_b[k], t1);
        S.coll_sub_m1[k] = lerp_m4_ortho(mm, S.coll_cur_m[k], t1);
    }
}

ObjectWorld::ObjectWorld(const Model& m, const StateView& s, const StepRuntimeOpts& o, size_t object, uint32_t root_slot)
    : S(&s) {
    const ExtRuntime* rt = o.ext;
    if (rt == nullptr || !rt->act_valid || object >= rt->act_held.size() || rt->act_held[object] == 0u) return;
    held = s;
    held.root_sub0 = held.root_sub1 = s.root_target;
    const M4& before = s.prev_root[root_slot];  // the frame's history is committed after its substeps
    const M4& now = s.root_target[root_slot];
    auto pt = [&](V3 x) { return transform_point(now, inverse_point(before, x)); };
    auto dir = [&](V3 d) { return transform_dir(now, inverse_vector(before, d)); };
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        const ColliderParam& cp = m.colliders[k];
        V3 a = s.coll_prev_a[k], b = s.coll_prev_b[k];
        M4 M = s.coll_prev_m[k];
        if (cp.transform_slot >= 0) {
            const bool plane = cp.kind == MIYURA_COLLIDER_HALF_SPACE_PLANE;
            const V3 ca = pt(a), cb = plane ? dir(b) : pt(b);
            const float carried = len2(sub(s.coll_cur_a[k], ca)) + len2(sub(s.coll_cur_b[k], cb));
            const float stayed = len2(sub(s.coll_cur_a[k], a)) + len2(sub(s.coll_cur_b[k], b));
            if (carried <= stayed) {
                a = ca;
                b = cb;
                const V3 t = pt(translation(M));
                for (int j = 0; j < 3; ++j) {
                    const V3 col = dir(V3{M.m[j], M.m[4 + j], M.m[8 + j]});
                    M.m[j] = col.x;
                    M.m[4 + j] = col.y;
                    M.m[8 + j] = col.z;
                }
                M.m[3] = t.x;
                M.m[7] = t.y;
                M.m[11] = t.z;
            }
        }
        s.held_prev_a[k] = a;
        s.held_prev_b[k] = b;
        s.held_prev_m[k] = M;
    }
    held.coll_prev_a = s.held_prev_a;
    held.coll_prev_b = s.held_prev_b;
    held.coll_prev_m = s.held_prev_m;
    held.coll_sub_a0 = s.held_sub_a0;
    held.coll_sub_b0 = s.held_sub_b0;
    held.coll_sub_a1 = s.held_sub_a1;
    held.coll_sub_b1 = s.held_sub_b1;
    held.coll_sub_m1 = s.held_sub_m1;
    const float n = static_cast<float>(o.substeps);
    // TODO: no trunc here, while collider_surface_velocity reads it: a truncated collider would seem to move backwards to a
    // held object. Only the test fixtures truncate colliders so far.
    prepare_substep_colliders(m, held, static_cast<float>(o.substep) / n, static_cast<float>(o.substep + 1u) / n);
    S = &held;
}

void commit_collider_history(const Model& m, const StateView& S) {
    for (uint32_t k = 0; k < m.collider_count; ++k) {
        S.coll_prev_a[k] = S.coll_cur_a[k];
        S.coll_prev_b[k] = S.coll_cur_b[k];
        S.coll_prev_m[k] = S.coll_cur_m[k];
        S.coll_has_prev[k] = 1u;
    }
}

V3 collider_surface_velocity(const StateView& S, uint32_t k, V3 x, const SurfaceMotion& motion) {
    if (!motion.moving) return v3_zero();
    const bool cut = motion.trunc != nullptr && motion.trunc[k] != 0u;
    const M4 M0 = lerp_m4_ortho(cut ? S.coll_cur_m[k] : S.coll_prev_m[k], S.coll_cur_m[k], motion.t0);
    const M4& M1 = S.coll_sub_m1[k];
    if (std::memcmp(&M0, &M1, sizeof(M4)) == 0) return v3_zero();
    return mul(motion.inv_h, sub(x, transform_point(M0, inverse_point(M1, x))));
}

}  // namespace miyura
