// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

namespace miyura {

namespace {

// Longest a warp edge is left after the iterations, over its rest length: a few passes leave a long column unconverged, and
// the stretch adds up to a visibly lower hem.
constexpr float kMaxWarpStretch = 1.02f;
// The same where a cut to that length would end inside a limb. In a dance the longest skirt of the four test models then bares
// 180 to 460 cm^2 of leg at worst instead of 530 to 560. Its run pays with 1 mm: 10.8 mm deep at every step instead of 9.5, and so
// it does from 1.05 on, also with the allowance taken away as the limb gets faster or where it does not clear the limb. Sliding
// the particle out along the limb instead kept the length but turned columns over to its other side (a long hem jumped 30 cm).
constexpr float kMaxWarpStretchOnLimb = 1.12f;
constexpr uint32_t kMaxVirtRows = 511u;  // 256 rows, one virtual row between each two

// Whether the particle is a real node under an active pin of some weight: its place is the blend target's to decide.
bool pin_held(const SheetParam& sh, const StateView& S, const SheetParticleParam& pp) {
    if (S.sheet_pin_active == nullptr || pp.grid_row % sh.row_stride != 0u || pp.grid_col % sh.col_stride != 0u) return false;
    const uint32_t b = sh.first_real_bone + (pp.grid_row / sh.row_stride) * sh.col_count + pp.grid_col / sh.col_stride;
    return S.sheet_pin_active[b] != 0u && S.sheet_pin_weight[b] > 0.0f;
}

}  // namespace

void project_sheet_constraints(const Model& m, const StateView& S, uint32_t s, float inv_h2) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t bc = sh.first_constraint;
    const uint32_t K = sh.constraint_count;
    const uint32_t bb = sh.first_real_bone;

    V3* p = S.sheet_p + bp;
    const SheetParticleParam* pp = m.sheet_particles.data() + bp;
    float* lam = S.sheet_lambda + bc;
    const SheetConstraintParam* cons = m.sheet_constraints.data() + bc;
    const bool has_sheet_pins = (S.sheet_pin_active != nullptr);
    const bool moving = (sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u;

    // 1. Warp / Weft / Shear / Bend XPBD constraints
    for (uint32_t e = 0; e < K; ++e) {
        const SheetConstraintParam& ce = cons[e];
        const float wa = pp[ce.a].inv_mass;
        const float wb = pp[ce.b].inv_mass;
        const float wsum = wa + wb;
        if (!(wsum > 0.0f)) continue;

        const V3 d = sub(p[ce.b], p[ce.a]);
        const float L = sqrt_f32(len2(d));
        if (!(L > k::TAU_MIN)) continue;

        const float C_val = L - ce.rest_len;
        const float alpha_t = ce.compliance * inv_h2;
        float dl = ((-C_val) - (alpha_t * lam[e])) / (wsum + alpha_t);
        // MIYURA_SHEET_FLAG_MOVING_BODY: weft, shear and bend edges only pull (the accumulated multiplier stays <= 0)
        if (moving && ce.kind != MIYURA_SHEET_DBG_EDGE_WARP && lam[e] + dl > 0.0f) dl = -lam[e];
        lam[e] = lam[e] + dl;

        const V3 corr = mul(dl / L, d);
        if (wa > 0.0f) p[ce.a] = sub(p[ce.a], mul(wa, corr));
        if (wb > 0.0f) p[ce.b] = add(p[ce.b], mul(wb, corr));
    }

    // 2. Real-node Pinning / Blend
    if (has_sheet_pins) {
        for (uint32_t r = 0; r < sh.row_count; ++r) {
            for (uint32_t c = 0; c < sh.col_count; ++c) {
                const uint32_t bidx = r * sh.col_count + c;
                if (S.sheet_pin_active[bb + bidx] == 0u) continue;
                const uint32_t k = (r * sh.row_stride) * sh.virt_cols + (c * sh.col_stride);
                if (pp[k].inv_mass == 0.0f) continue;
                const float wp = clamp(S.sheet_pin_weight[bb + bidx], 0.0f, 1.0f);
                if (wp > 0.0f) {
                    p[k] = add(p[k], mul(wp, sub(S.sheet_pin_pos[bb + bidx], p[k])));
                }
            }
        }
    }
}

void limit_sheet_stretch(const Model& m, const StateView& S, uint32_t s, const SheetActiveColliders& act) {
    const SheetParam& sh = m.sheets[s];
    V3* p = S.sheet_p + sh.first_particle;
    V3* p_prev = S.sheet_p_prev + sh.first_particle;
    const SheetParticleParam* pp = m.sheet_particles.data() + sh.first_particle;
    const SheetConstraintParam* cons = m.sheet_constraints.data() + sh.first_constraint;
    // Warp edges are stored column by column, top to bottom: the upper particle is in its final place when its turn comes.
    // Nothing pulls back on that one, so the cut may not count as speed: cloth over a raised thigh lost its weight to it, and
    // the skirt of a character who stays down crept off the floor onto the knees. stop_sheet_stretch sees to the speed.
    // This has the last word after the collisions. Where a column is too short to go around a limb (a thigh raised to the
    // horizontal) a straight cut would pull the particle back inside, so the edge may stay a little longer there.
    // TODO: a hem held away by a pin target takes all the stretch in its last edge (4.2 times its length with the hem 20 cm too low,
    // 3.0 spread over the column without the limit). The hosts send no pin targets.
    for (uint32_t e = 0; e < sh.warp_constraint_count; ++e) {
        const SheetConstraintParam& ce = cons[e];
        if (pp[ce.b].inv_mass == 0.0f || pin_held(sh, S, pp[ce.b])) continue;
        const V3 d = sub(p[ce.b], p[ce.a]);
        const float L = sqrt_f32(len2(d));
        const float top = ce.rest_len * kMaxWarpStretch;
        if (!(L > top)) continue;
        const V3 dir = mul(1.0f / L, d);  // L > top >= 0, so never a division by zero
        const float most = min_f(L, ce.rest_len * kMaxWarpStretchOnLimb);
        const V3 to = add(p[ce.a], mul(clear_length(m, S, s, act, ce.b, p[ce.a], dir, top, most), dir));
        p_prev[ce.b] = add(p_prev[ce.b], sub(to, p[ce.b]));
        p[ce.b] = to;
    }
}

void stop_sheet_stretch(const Model& m, const StateView& S, uint32_t s) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t edges = sh.virt_rows - 1u;
    const V3* p = S.sheet_p + bp;
    V3* p_prev = S.sheet_p_prev + bp;
    const SheetParticleParam* pp = m.sheet_particles.data() + bp;
    const SheetConstraintParam* cons = m.sheet_constraints.data() + sh.first_constraint;
    float* pull = S.sheet_lambda + sh.first_constraint;  // the iterations are done with it
    // What the substep moves a particle by in all, an anchored one with its attachment.
    auto moved = [&](uint32_t k) {
        return pp[k].inv_mass == 0.0f ? S.sheet_body_shift[bp + k] : add(sub(p[k], p_prev[k]), S.sheet_carry[bp + k]);
    };
    for (uint32_t first = 0; first < sh.warp_constraint_count; first += edges) {
        V3 u[kMaxVirtRows];        // along the edge, unit
        float rate[kMaxVirtRows];  // its lengthening over the substep
        bool taut[kMaxVirtRows];
        bool any = false;
        for (uint32_t r = 0; r < edges; ++r) {
            const SheetConstraintParam& ce = cons[first + r];
            const V3 d = sub(p[ce.b], p[ce.a]);
            const float L = sqrt_f32(len2(d));
            taut[r] = L >= ce.rest_len * kMaxWarpStretch * 0.9999f && L > k::TAU_MIN && pp[ce.b].inv_mass > 0.0f && !pin_held(sh, S, pp[ce.b]);
            if (!taut[r]) continue;
            u[r] = mul(1.0f / L, d);
            rate[r] = dot(u[r], sub(moved(ce.b), moved(ce.a)));
            any = any || rate[r] > 0.0f;
        }
        if (!any) continue;
        // A pull moves its two particles along the column only, each in the mean direction of the taut edges beside it. The part
        // across it would straighten the column: explicit, that is unstable for many short rows, and the iterations do it.
        V3 along[kMaxVirtRows + 1u];
        for (uint32_t k = 0; k <= edges; ++k) {
            const bool above = k > 0u && taut[k - 1u], below = k < edges && taut[k];
            along[k] = (above && below) ? normalize_or(add(u[k - 1u], u[k]), v3_zero()) : above ? u[k - 1u] : below ? u[k] : v3_zero();
        }
        // Pulls x that end the lengthening of each taut edge: (wa ca^2 + wb cb^2) x_r - wa ca c' x_(r-1) - wb cb c" x_(r+1) = rate_r,
        // ca, cb the cosines between the edge and the ways of its ends, c', c" those of the edges above and below at the shared
        // particle. An edge at the limit is hardly ever shortening, so a push comes out only in a fold, and is left out.
        float next[kMaxVirtRows];  // eliminated upper diagonal
        for (uint32_t r = 0; r < edges; ++r) {
            next[r] = 0.0f;
            pull[first + r] = 0.0f;
            if (!taut[r]) continue;
            const float ca = dot(u[r], along[r]), cb = dot(u[r], along[r + 1u]);
            const float wa = pp[cons[first + r].a].inv_mass * ca, wb = pp[cons[first + r].b].inv_mass * cb;
            float diag = wa * ca + wb * cb, rhs = rate[r];
            if (r > 0u && taut[r - 1u]) {
                const float low = wa * dot(u[r - 1u], along[r]);
                diag = diag - low * next[r - 1u];
                rhs = rhs + low * pull[first + r - 1u];
            }
            if (!(diag > 1.0e-6f * pp[cons[first + r].b].inv_mass)) {  // folded back on itself at both ends: nothing to pull along
                taut[r] = false;
                continue;
            }
            if (r + 1u < edges && taut[r + 1u]) next[r] = (wb * dot(u[r + 1u], along[r + 1u])) / diag;
            pull[first + r] = rhs / diag;
        }
        for (uint32_t r = edges; r-- > 0u;) {
            if (!taut[r]) continue;
            if (r + 1u < edges && taut[r + 1u]) pull[first + r] = pull[first + r] + next[r] * pull[first + r + 1u];
            const SheetConstraintParam& ce = cons[first + r];
            const float x = max_f(pull[first + r], 0.0f);
            p_prev[ce.b] = add(p_prev[ce.b], mul(pp[ce.b].inv_mass * x * dot(u[r], along[r + 1u]), along[r + 1u]));
            p_prev[ce.a] = sub(p_prev[ce.a], mul(pp[ce.a].inv_mass * x * dot(u[r], along[r]), along[r]));
        }
    }
}

}  // namespace miyura
