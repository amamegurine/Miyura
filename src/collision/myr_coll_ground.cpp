// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "collision/myr_collision.h"

namespace miyura {

bool resolve_ground_contact(const GroundParam& gp, float radius, float h, V3* p, V3* v, float* out_pen) {
    if ((gp.flags & MIYURA_GROUND_FLAG_ENABLED) == 0u) return false;
    const float H = (gp.offset + gp.margin) + radius;
    const float d_g = dot(gp.normal, *p) - H;
    // Free space: strictly early return without modifying any bit.
    if (!(d_g < 0.0f)) return false;

    const float pen = -d_g;
    if (out_pen && pen > *out_pen) *out_pen = pen;

    // Unilateral stiffness-scaled position projection
    const float dp_n = pen * gp.stiffness_scale;
    *p = add(*p, mul(dp_n, gp.normal));

    // Unilateral normal restitution with -0.05 m/s chatter deadzone
    const float v_n = dot(*v, gp.normal);
    float v_n_new = v_n;
    if (v_n < -0.05f) {
        v_n_new = -(gp.restitution * v_n);
    } else if (v_n < 0.0f) {
        v_n_new = 0.0f;
    }

    // Tangential Coulomb friction
    const V3 v_t = sub(*v, mul(v_n, gp.normal));
    V3 v_t_new = v_t;
    if (gp.flags & MIYURA_GROUND_FLAG_TANGENT_FRICTION) {
        const float s_t = sqrt_f32(len2(v_t));
        const float inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
        // TODO: v_n holds the way into the ground already, dp_n * inv_h counts it again: friction comes out twice the coefficient
        // (5.89 for 2.94 m/s^2 at 0.3). The impulse is v_n_new - v_n. Strands need a second change with it: the callers leave out
        // what stage A carried the node along, so 40 % of the body's way takes hair on the ground with it without any friction.
        // Tried together, hair trails 5 cm less behind a character that walks in a crouch, a long skirt 3 cm. Left alone in 0.1.3:
        // little to see, but whatever lies on the ground gets more slippery, and the frozen reference of 0.1.2 changes.
        const float j_n = max_f(0.0f, (-v_n) + (dp_n * inv_h));
        if (s_t <= (gp.static_friction * j_n)) {
            v_t_new = v3_zero();
        } else if (s_t > k::TAU_MIN) {
            const float s_fric = max_f(0.0f, 1.0f - ((gp.dynamic_friction * j_n) / s_t));
            v_t_new = mul(s_fric, v_t);
        }
    }

    *v = add(v_t_new, mul(v_n_new, gp.normal));
    return true;
}

}  // namespace miyura
