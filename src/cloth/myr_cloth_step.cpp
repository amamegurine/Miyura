// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

#include "collision/myr_collision.h"

#include <cstring>

namespace miyura {

void reset_sheets_to_pose(const Model& m, const StateView& S, bool reset_to_pose) {
    for (uint32_t s = 0; s < m.sheet_count; ++s) reset_sheet_to_pose(m, S, s, reset_to_pose);
}

void reset_sheet_to_pose(const Model& m, const StateView& S, uint32_t s, bool reset_to_pose) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t bp = sh.first_particle;
    const uint32_t bb = sh.first_real_bone;

    for (uint32_t k = 0; k < sh.particle_count; ++k) {
        const SheetParticleParam& pp = m.sheet_particles[bp + k];
        V3 pw = sheet_attach_point(m, sh, pp, S.root_target);
        S.sheet_p[bp + k] = pw;
        S.sheet_p_prev[bp + k] = pw;
        S.sheet_contact_flags[bp + k] = 0u;
    }
    if (reset_to_pose) {
        for (uint32_t r = 0; r < sh.row_count; ++r) {
            for (uint32_t c = 0; c < sh.col_count; ++c) {
                const uint32_t bidx = r * sh.col_count + c;
                if (S.sheet_pin_active[bb + bidx] != 0u) {
                    const uint32_t k = (r * sh.row_stride) * sh.virt_cols + (c * sh.col_stride);
                    S.sheet_p[bp + k] = S.sheet_pin_pos[bb + bidx];
                    S.sheet_p_prev[bp + k] = S.sheet_pin_pos[bb + bidx];
                }
            }
        }
    }
    build_sheet_bone_matrices(m, S, s);
}

void step_sheets_substep(const Model& m, const StateView& S, float h, const StepRuntimeOpts& opts) {
    if (m.sheet_count == 0u) return;
    const float inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
    const float inv_h2 = inv_h * inv_h;

    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const SheetParam& sh = m.sheets[s];
        const uint32_t K = sh.constraint_count;
        float* lam = S.sheet_lambda + sh.first_constraint;

        const ObjectWorld seen(m, S, opts, static_cast<size_t>(m.chain_count) + s,
                               static_cast<uint32_t>(sh.root_transform_slot));
        uint8_t let_go[MIYURA_MAX_COLLIDERS];
        find_limbs_outside(m, *seen.S, s, let_go);
        advance_sheet_free_motion(m, *seen.S, s, h, inv_h, opts);

        // ---- Pre-filter active colliders & precompute swept AABBs once per substep (zero heap alloc) ----
        SheetActiveColliders act;
        gather_sheet_active_colliders(m, *seen.S, s, let_go, act);

        // ---- Deterministic serial XPBD loop (lambda zeroed at substep start) ----
        if (K > 0u) {
            std::memset(lam, 0, static_cast<size_t>(K) * sizeof(float));
        }

        for (uint32_t it = 0; it < sh.xpbd_iterations; ++it) {
            project_sheet_constraints(m, *seen.S, s, inv_h2);
            resolve_sheet_collisions(m, *seen.S, s, act, opts);
        }

        if ((sh.flags & MIYURA_SHEET_FLAG_MOVING_BODY) != 0u) {  // cut, collide what the cut moved, cut again
            limit_sheet_stretch(m, *seen.S, s, act);
            resolve_sheet_collisions(m, *seen.S, s, act, opts);
            limit_sheet_stretch(m, *seen.S, s, act);
            stop_sheet_stretch(m, *seen.S, s);
        }
        settle_sheet_contacts(m, *seen.S, s, h, inv_h, inv_h2, opts);

        // Update curved surface-normal bone lattice transforms
        build_sheet_bone_matrices(m, *seen.S, s);
    }
}

}  // namespace miyura
