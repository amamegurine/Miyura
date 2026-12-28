// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "common/myr_model.h"
#include "common/myr_runtime_opts.h"
#include "math/myr_vecmath.h"
#include "state/myr_instance.h"

namespace miyura {

struct HalfSpaceContact {
    V3 normal;
    float rhs;  // require dot(normal, p) >= rhs
    float friction;
};

struct ContactSet4 {
    HalfSpaceContact planes[4];
    uint32_t count = 0u;
    void add(V3 n, float rhs, float friction) {
        if (count < 4u) {
            planes[count++] = HalfSpaceContact{n, rhs, friction};
        }
    }
};

// Deterministic closest points between two 3D segments [p0, p1] and [q0, q1].
void closest_points_segment_segment(V3 p0, V3 p1, V3 q0, V3 q1, float* out_alpha, float* out_beta);

// Closest parameter s in [0, 1] on segment [a, b] to point p.
inline float closest_point_on_segment_param(V3 p, V3 a, V3 b) {
    const V3 u = sub(b, a);
    const float uu = len2(u);
    if (!(uu > 1.0e-12f)) return 0.0f;
    const float t = dot(sub(p, a), u) / uu;
    return clamp(t, 0.0f, 1.0f);
}

// Parameter of the sphere between the end spheres (a, ra) and (b, rb) whose surface is nearest to p. The hull's normal leans
// towards the thin end by asin((ra - rb) / length), so the centre lies that much behind the foot of p on the axis. Where one end
// sphere holds the other there is no cone between them: the larger one is the whole shape.
inline float closest_point_on_taper_param(V3 p, V3 a, V3 b, float ra, float rb) {
    const float dr = ra - rb;
    if (dr == 0.0f) return closest_point_on_segment_param(p, a, b);
    const V3 u = sub(b, a);
    const float uu = len2(u);
    const float slope2 = uu - (dr * dr);
    if (!(slope2 > 1.0e-6f * uu) || !(uu > 1.0e-12f)) return (dr > 0.0f) ? 0.0f : 1.0f;
    const V3 w = sub(p, a);
    const float t = dot(w, u) / uu;
    const float radial = sqrt_f32(len2(sub(w, mul(t, u))));
    return clamp(t - ((radial * dr) / sqrt_f32(slope2 * uu)), 0.0f, 1.0f);
}

// Signed distance of point p (inflated by node_r) to the tapered segment [a, b]: the hull of its two end spheres.
inline float eval_capsule_sdf(V3 p, V3 a, V3 b, float ra, float rb, float node_r, V3* out_q, float* out_r) {
    const float s = closest_point_on_taper_param(p, a, b, ra, rb);
    const V3 q = add(a, mul(s, sub(b, a)));
    const float rc = ra + (s * (rb - ra));
    const float R = rc + node_r;
    if (out_q) *out_q = q;
    if (out_r) *out_r = R;
    return sqrt_f32(len2(sub(p, q))) - R;
}

// Deterministic 3-iteration Dykstra projection onto up to 4 active contact half-spaces.
V3 project_halfspaces_dykstra4(V3 p, const ContactSet4& cs);

// Unified one-sided ground contact (Chain & Sheet shared exact binary32 formula).
// Strictly returns false without touching p or v when signed clearance d_g >= 0.0f.
bool resolve_ground_contact(const GroundParam& gp, float radius, float h, V3* p, V3* v, float* out_pen);

// Point vs single collider (near barrier + swept CCD or static projection).
// Returns true if collider contact occurred; appends contact half-space to cs if provided.
bool resolve_point_collider(const ColliderParam& cp,
                            V3 a0, V3 b0, V3 a1, V3 b1, const M4& m1,
                            float r_scale, float node_radius,
                            V3 p_prev, V3* p_cur,
                            int8_t* side_sign, V3 side_hint_n, bool use_side_hist,
                            ContactSet4* cs,
                            uint32_t* hit_point, uint32_t* hit_swept, uint32_t* hit_barrier,
                            float* max_pen);

// Root-exit relief for node i == 1 when root p0 starts inside collider.
bool resolve_root_exit_collider(const ColliderParam& cp,
                                V3 a1, V3 b1, const M4& m1,
                                float r_scale, float node_radius,
                                V3 p0, float seg_len, float exit_margin,
                                V3* p1);

// Refresh world-space collider endpoints from collider_transforms_4x4.
void update_collider_targets(const Model& m, const StateView& S,
                             const float* collider_transforms_4x4, uint32_t count);

// Interpolate collider endpoints for substep [t0, t1] in [0, 1].
// trunc (null: none): per collider, nonzero = this frame's interpolation starts from the current endpoints and
// transform instead of the committed ones (truncate).
void prepare_substep_colliders(const Model& m, const StateView& S, float t0, float t1,
                               const uint8_t* trunc = nullptr);

// What one object (o: chains first, then sheets; root_slot: its root) sees of the world in a substep: the instance's
// state, or, for a held object (ExtRuntime::act_held), a copy in which its root slots stand at this frame's final
// transforms and every driven collider starts the frame where it was, moved along with the object's body by the cut (or
// where it was in the world, when that is nearer to where it is now). The body stands, the colliders move against it as
// they do against the body, and nothing sweeps through the object from the old place.
struct ObjectWorld {
    const StateView* S;
    ObjectWorld(const Model& m, const StateView& s, const StepRuntimeOpts& o, size_t object, uint32_t root_slot);
    ObjectWorld(const ObjectWorld&) = delete;
    ObjectWorld& operator=(const ObjectWorld&) = delete;

private:
    StateView held;
};

// Commit current collider endpoints to prev history (and used on RESET_STATE!).
void commit_collider_history(const Model& m, const StateView& S);

// Velocity of the point of collider k that is at x at the end of the substep: its rigid motion over the substep, rotation
// included; zero for a collider that did not move.
V3 collider_surface_velocity(const StateView& S, uint32_t k, V3 x, const SurfaceMotion& motion);

// Continuous warp-edge vs swept sphere/capsule/tapered-capsule CCD with mass-weighted projection.
bool resolve_warp_edge_capsule_ccd(const ColliderParam& cp,
                                   V3 a0, V3 b0, V3 a1, V3 b1, const M4& m1,
                                   float r_scale, float half_thickness,
                                   bool use_swept,
                                   V3 cmin_exp, V3 cmax_exp,
                                   V3 p_u0, V3 p_v0,
                                   V3* p_u1, V3* p_v1,
                                   float w_u, float w_v,
                                   V3* out_normal, float* out_pen);

}  // namespace miyura
