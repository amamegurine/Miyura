// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "state/myr_base_state.h"

namespace miyura {

uint32_t base_state_fields(const Model& m, const StateLayout& ly, BaseField out[kBaseFieldMax]) {
    const size_t N = m.total_chain_nodes, R = m.root_slot_count, C = m.collider_count;
    const size_t V = 12u, X = 64u;
    uint32_t k = 0u;
    auto add = [&](size_t off, size_t eb, size_t n) {
        out[k] = BaseField{k + 1u, off, eb, n};
        ++k;
    };
    add(ly.off_hdr, sizeof(PersistentHeader), 1u);
    add(ly.off_p, V, N);
    add(ly.off_p_prev, V, N);
    add(ly.off_v, V, N);
    add(ly.off_prev_seg_dir, V, N);
    add(ly.off_mat_out, X, N);
    add(ly.off_side_sign, 1u, N);
    add(ly.off_prev_root, X, R);
    add(ly.off_has_prev_root, 1u, R);
    add(ly.off_coll_prev_a, V, C);
    add(ly.off_coll_prev_b, V, C);
    add(ly.off_coll_prev_m, X, C);
    add(ly.off_coll_has_prev, 1u, C);
    if (m.sheet_count > 0u) {
        add(ly.off_sheet_p, V, m.total_sheet_particles);
        add(ly.off_sheet_p_prev, V, m.total_sheet_particles);
        add(ly.off_sheet_bone_mat_out, X, m.total_sheet_bones);
        add(ly.off_sheet_contact_flags, 1u, m.total_sheet_particles);
    }
    return k;
}

}  // namespace miyura
