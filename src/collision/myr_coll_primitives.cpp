// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "collision/myr_collision.h"

namespace miyura {

void closest_points_segment_segment(V3 p0, V3 p1, V3 q0, V3 q1, float* out_alpha, float* out_beta) {
    const V3 d1 = sub(p1, p0);
    const V3 d2 = sub(q1, q0);
    const V3 r = sub(p0, q0);
    const float a = len2(d1);
    const float e = len2(d2);
    const float f = dot(d2, r);
    float s = 0.0f;
    float t = 0.0f;

    if (a <= 1.0e-12f && e <= 1.0e-12f) {
        s = 0.0f;
        t = 0.0f;
    } else if (a <= 1.0e-12f) {
        s = 0.0f;
        t = clamp(f / e, 0.0f, 1.0f);
    } else {
        const float c = dot(d1, r);
        if (e <= 1.0e-12f) {
            t = 0.0f;
            s = clamp((-c) / a, 0.0f, 1.0f);
        } else {
            const float b = dot(d1, d2);
            const float denom = (a * e) - (b * b);
            if (denom > (1.0e-12f * (a * e))) {
                s = clamp(((b * f) - (c * e)) / denom, 0.0f, 1.0f);
            } else {
                s = 0.0f;
            }
            const float tnom = (b * s) + f;
            if (tnom < 0.0f) {
                t = 0.0f;
                s = clamp((-c) / a, 0.0f, 1.0f);
            } else if (tnom > e) {
                t = 1.0f;
                s = clamp((b - c) / a, 0.0f, 1.0f);
            } else {
                t = tnom / e;
            }
        }
    }
    *out_alpha = s;
    *out_beta = t;
}

V3 project_halfspaces_dykstra4(V3 p, const ContactSet4& cs) {
    if (cs.count == 0u) return p;
    V3 x = p;
    V3 inc[4] = {v3_zero(), v3_zero(), v3_zero(), v3_zero()};
    for (int it = 0; it < 3; ++it) {
        for (uint32_t k = 0; k < cs.count; ++k) {
            const V3 y = add(x, inc[k]);
            const float d = dot(cs.planes[k].normal, y) - cs.planes[k].rhs;
            V3 proj = y;
            if (d < 0.0f) {
                proj = add(y, mul(-d, cs.planes[k].normal));
            }
            inc[k] = sub(y, proj);
            x = proj;
        }
    }
    return x;
}

}  // namespace miyura
