// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

#include "common/myr_model.h"
#include "math/myr_vecmath.h"

namespace miyura {

inline M4 load_m4(const float* src16) {
    M4 r;
    std::memcpy(r.m, src16, sizeof r.m);
    return r;
}

inline V3 lerp_v3(V3 a, V3 b, float t) {
    return add(a, mul(t, sub(b, a)));
}

inline M4 lerp_m4_ortho(const M4& a, const M4& b, float t) {
    if (t <= 0.0f) return a;
    if (t >= 1.0f) return b;
    M4 r{};
    const float om = 1.0f - t;
    for (int i = 0; i < 12; ++i) {
        r.m[i] = (om * a.m[i]) + (t * b.m[i]);
    }
    r.m[12] = 0.0f;
    r.m[13] = 0.0f;
    r.m[14] = 0.0f;
    r.m[15] = 1.0f;
    return orthonormalize_m4(r);
}

inline bool aabb_overlap_v3(V3 amin, V3 amax, V3 bmin, V3 bmax) {
    if (amax.x < bmin.x || amin.x > bmax.x) return false;
    if (amax.y < bmin.y || amin.y > bmax.y) return false;
    if (amax.z < bmin.z || amin.z > bmax.z) return false;
    return true;
}

// Deterministic Voronoi-region closest point on triangle (a, b, c) to point p (strict binary32, zero CRT).
inline V3 closest_point_on_triangle(V3 p, V3 a, V3 b, V3 c) {
    const V3 ab = sub(b, a);
    const V3 ac = sub(c, a);
    const V3 ap = sub(p, a);
    const float d1 = dot(ab, ap);
    const float d2 = dot(ac, ap);
    if (d1 <= 0.0f && d2 <= 0.0f) return a;

    const V3 bp = sub(p, b);
    const float d3 = dot(ab, bp);
    const float d4 = dot(ac, bp);
    if (d3 >= 0.0f && d4 <= d3) return b;

    const float vc = (d1 * d4) - (d3 * d2);
    if (vc <= 0.0f && d1 >= 0.0f && d3 <= 0.0f) {
        const float denom = d1 - d3;
        const float v = (denom > k::TAU_MIN) ? (d1 / denom) : 0.0f;
        return add(a, mul(v, ab));
    }

    const V3 cp = sub(p, c);
    const float d5 = dot(ab, cp);
    const float d6 = dot(ac, cp);
    if (d6 >= 0.0f && d5 <= d6) return c;

    const float vb = (d5 * d2) - (d1 * d6);
    if (vb <= 0.0f && d2 >= 0.0f && d6 <= 0.0f) {
        const float denom = d2 - d6;
        const float w = (denom > k::TAU_MIN) ? (d2 / denom) : 0.0f;
        return add(a, mul(w, ac));
    }

    const float va = (d3 * d6) - (d5 * d4);
    if (va <= 0.0f && (d4 - d3) >= 0.0f && (d5 - d6) >= 0.0f) {
        const float denom = (d4 - d3) + (d5 - d6);
        const float w = (denom > k::TAU_MIN) ? ((d4 - d3) / denom) : 0.0f;
        return add(b, mul(w, sub(c, b)));
    }

    const float denom = va + vb + vc;
    if (!(denom > k::TAU_MIN)) return a;
    const float inv_d = 1.0f / denom;
    const float v = vb * inv_d;
    const float w = vc * inv_d;
    return add(add(a, mul(v, ab)), mul(w, ac));
}

inline bool find_chain_override(const Model& m, const ChainParam& ch, uint32_t collider_idx, OverrideParam* out) {
    for (uint32_t k = 0; k < ch.override_count; ++k) {
        const OverrideParam& ov = m.overrides[ch.first_override + k];
        if (ov.collider_index == collider_idx) {
            *out = ov;
            return true;
        }
    }
    return false;
}

// The sheet's own override of a collider; column overrides are looked up per particle.
inline bool find_sheet_override(const Model& m, const SheetParam& sh, uint32_t collider_idx, OverrideParam* out) {
    for (uint32_t k = 0; k < sh.override_count; ++k) {
        const OverrideParam& ov = m.sheet_overrides[sh.first_override + k];
        if (ov.collider_index == collider_idx && (ov.flags & MIYURA_COLL_OVR_COLUMN) == 0u) {
            *out = ov;
            return true;
        }
    }
    return false;
}

}  // namespace miyura
