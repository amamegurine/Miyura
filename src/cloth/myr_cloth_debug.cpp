// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

namespace miyura {

MiyuraStatus read_sheet_debug_mesh(
    const MiyuraInstance* inst,
    uint32_t sheet_index,
    MiyuraSheetDebugParticle* out_particles, uint32_t particle_cap, uint32_t* out_particle_count,
    MiyuraSheetDebugEdge* out_edges, uint32_t edge_cap, uint32_t* out_edge_count) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    const Model& m = inst->model;
    if (sheet_index >= m.sheet_count) return MIYURA_ERR_INVALID_ARG;

    const SheetParam& sh = m.sheets[sheet_index];
    if (out_particle_count) *out_particle_count = sh.particle_count;
    if (out_edge_count) *out_edge_count = sh.constraint_count;

    if (out_particles) {
        if (particle_cap < sh.particle_count) return MIYURA_ERR_BUFFER_TOO_SMALL;
        const StateView S = make_state_view(inst->layout, inst->block);
        const V3* sp = S.sheet_p + sh.first_particle;
        const uint8_t* cf = S.sheet_contact_flags + sh.first_particle;
        const SheetParticleParam* pp = m.sheet_particles.data() + sh.first_particle;
        for (uint32_t k = 0; k < sh.particle_count; ++k) {
            MiyuraSheetDebugParticle& dst = out_particles[k];
            dst.struct_size = sizeof(MiyuraSheetDebugParticle);
            dst.flags = pp[k].static_flags | static_cast<uint32_t>(cf[k]);
            dst.grid_col = pp[k].grid_col;
            dst.grid_row = pp[k].grid_row;
            dst.pos[0] = sp[k].x;
            dst.pos[1] = sp[k].y;
            dst.pos[2] = sp[k].z;
            dst.inv_mass = pp[k].inv_mass;
            dst.reserved0 = 0u;
        }
    }

    if (out_edges) {
        if (edge_cap < sh.constraint_count) return MIYURA_ERR_BUFFER_TOO_SMALL;
        const SheetConstraintParam* cons = m.sheet_constraints.data() + sh.first_constraint;
        for (uint32_t e = 0; e < sh.constraint_count; ++e) {
            MiyuraSheetDebugEdge& dst = out_edges[e];
            dst.struct_size = sizeof(MiyuraSheetDebugEdge);
            dst.particle_a = cons[e].a;
            dst.particle_b = cons[e].b;
            dst.edge_kind = cons[e].kind;
            dst.flags = cons[e].flags;
        }
    }

    return MIYURA_OK;
}

}  // namespace miyura
