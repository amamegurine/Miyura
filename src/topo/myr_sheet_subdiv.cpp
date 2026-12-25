// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "topo/myr_sheet_topo.h"


namespace miyura {

namespace {

V3 real_pos(const MiyuraSheetDesc& src, uint32_t c, uint32_t r) {
    const size_t idx = static_cast<size_t>(r * src.col_count + c) * 3u;
    return V3{norm_zero_f32(src.rest_positions_xyz[idx + 0u]),
              norm_zero_f32(src.rest_positions_xyz[idx + 1u]),
              norm_zero_f32(src.rest_positions_xyz[idx + 2u])};
}

}  // namespace

bool sheet_auto_warp(const MiyuraSheetDesc& src) {
    // Measure max real warp row spacing for AUTO_WARP_SUBDIV (> 0.10 m)
    float max_row_len = 0.0f;
    for (uint32_t r = 0; r + 1u < src.row_count; ++r) {
        for (uint32_t c = 0; c < src.col_count; ++c) {
            const float dl = sqrt_f32(len2(sub(real_pos(src, c, r + 1u), real_pos(src, c, r))));
            if (dl > max_row_len) max_row_len = dl;
        }
    }
    const bool sub1 = (src.subdiv_level == 1u);
    return sub1 && ((src.flags & MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV) != 0u) && (max_row_len > 0.10f);
}

void subdivide_sheet(const MiyuraSheetDesc& src, Model& m, SheetParam& dst, SheetVirtualGrid& g) {
    const bool is_closed = (src.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING);
    const uint32_t C = src.col_count;
    const uint32_t R = src.row_count;

    auto load_real_pos = [&](uint32_t c, uint32_t r) -> V3 { return real_pos(src, c, r); };
    auto is_real_pinned = [&](uint32_t c, uint32_t r) -> bool {
        if (!src.node_flags) return (r == 0u);
        return (src.node_flags[r * C + c] & MIYURA_SHEET_NODE_FLAG_PINNED) != 0u;
    };

    const bool sub1 = (src.subdiv_level == 1u);
    const bool auto_warp = sheet_auto_warp(src);
    const uint32_t col_stride = sub1 ? 2u : 1u;
    const uint32_t row_stride = auto_warp ? 2u : 1u;
    const uint32_t Cv = sub1 ? (is_closed ? (2u * C) : (2u * C - 1u)) : C;
    const uint32_t Rv = auto_warp ? (2u * R - 1u) : R;

    dst.virt_cols = Cv;
    dst.virt_rows = Rv;
    dst.col_stride = col_stride;
    dst.row_stride = row_stride;
    dst.auto_warp_active = auto_warp ? 1u : 0u;
    dst.has_pin_weights = (src.pin_weights != nullptr) ? 1u : 0u;
    dst.first_particle = m.total_sheet_particles;
    dst.particle_count = Cv * Rv;
    dst.first_real_bone = m.total_sheet_bones;
    dst.has_col_attach = (src.column_attach != nullptr) ? 1u : 0u;
    dst.first_col_attach = static_cast<uint32_t>(m.sheet_col_attach.size());
    if (src.column_attach) {
        for (uint32_t c = 0; c < C; ++c) {
            SheetColumnAttachParam ca;
            ca.slot = src.column_attach[c].transform_slot;
            ca.rotation = (src.column_attach[c].flags & MIYURA_SHEET_ATTACH_FLAG_ROTATION) ? 1u : 0u;
            for (uint32_t e = 0; e < 16u; ++e) ca.root_in_slot.m[e] = norm_zero_f32(src.column_attach[c].root_in_slot_rest[e]);
            ca.slot_in_root = inverse_point(ca.root_in_slot, v3_zero());
            m.sheet_col_attach.push_back(ca);
        }
    }
    dst.real_bone_count = C * R;
    dst.first_override = static_cast<uint32_t>(m.sheet_overrides.size());
    dst.override_count = src.collider_override_count;
    if (src.binding_mode == MIYURA_SHEET_BIND_SURFACE_MESH) {
        dst.surface_vertex_offset = m.total_surface_mesh_particles;
        m.total_surface_mesh_particles += dst.particle_count;
    } else {
        dst.surface_vertex_offset = 0u;
    }

    // Mean ring warp axis & per-real-row centroids for convex polar-arc subdivision on CLOSED_RING
    std::vector<V3>& row_center = g.row_center;
    row_center.assign(R, v3_zero());
    for (uint32_t r = 0; r < R; ++r) {
        V3 sum = v3_zero();
        for (uint32_t c = 0; c < C; ++c) {
            sum = add(sum, load_real_pos(c, r));
        }
        row_center[r] = mul(1.0f / static_cast<float>(C), sum);
    }
    const V3 ring_axis = normalize_or(sub(row_center[R - 1u], row_center[0u]), V3{0.0f, -1.0f, 0.0f});

    // Build virtual grid rest positions & static flags
    std::vector<SheetParticleParam>& lp = g.lp;
    lp.assign(static_cast<size_t>(Cv) * Rv, SheetParticleParam{});
    for (uint32_t rv = 0; rv < Rv; ++rv) {
        const bool odd_r = auto_warp && ((rv & 1u) != 0u);
        const uint32_t r0 = auto_warp ? (rv / 2u) : rv;
        for (uint32_t cv = 0; cv < Cv; ++cv) {
            const bool odd_c = sub1 && ((cv & 1u) != 0u);
            const uint32_t c0 = sub1 ? (cv / 2u) : cv;
            const uint32_t idx = rv * Cv + cv;
            SheetParticleParam& pp = lp[idx];
            pp.grid_col = static_cast<uint16_t>(cv);
            pp.grid_row = static_cast<uint16_t>(rv);
            pp.static_flags = (odd_c || odd_r) ? MIYURA_SHEET_DBG_PARTICLE_IS_VIRTUAL : 0u;
            pp.default_pin_weight = 0.0f;
            pp.attach_c0 = static_cast<uint16_t>(c0);
            pp.attach_c1 = static_cast<uint16_t>(odd_c ? (is_closed ? ((c0 + 1u) % C) : (c0 + 1u)) : c0);
            pp.attach_t = odd_c ? 0.5f : 0.0f;

            if (!odd_r && !odd_c) {
                pp.rest_local_pos = load_real_pos(c0, r0);
                if (is_real_pinned(c0, r0)) {
                    pp.static_flags |= MIYURA_SHEET_DBG_PARTICLE_IS_PINNED;
                }
                if (src.pin_weights) {
                    pp.default_pin_weight = norm_zero_f32(src.pin_weights[r0 * C + c0]);
                }
            } else if (!odd_r && odd_c) {
                const uint32_t c1 = is_closed ? ((c0 + 1u) % C) : (c0 + 1u);
                const V3 pa = load_real_pos(c0, r0);
                const V3 pb = load_real_pos(c1, r0);
                V3 mid = mul(0.5f, add(pa, pb));
                if (is_closed) {
                    // Polar-arc average radius preservation to maintain outward circular convexity
                    const V3 ctr = row_center[r0];
                    const V3 da = sub(pa, ctr);
                    const V3 db = sub(pb, ctr);
                    const V3 dm = sub(mid, ctr);
                    const V3 ra_v = sub(da, mul(dot(da, ring_axis), ring_axis));
                    const V3 rb_v = sub(db, mul(dot(db, ring_axis), ring_axis));
                    const V3 rm_v = sub(dm, mul(dot(dm, ring_axis), ring_axis));
                    const float ra_l = sqrt_f32(len2(ra_v));
                    const float rb_l = sqrt_f32(len2(rb_v));
                    const float rm_l = sqrt_f32(len2(rm_v));
                    const float r_avg = 0.5f * (ra_l + rb_l);
                    if (rm_l > k::EPS_GEOM && r_avg > rm_l) {
                        const float axial = dot(dm, ring_axis);
                        mid = add(ctr, add(mul(axial, ring_axis), mul(r_avg / rm_l, rm_v)));
                    }
                }
                pp.rest_local_pos = mid;
                if (is_real_pinned(c0, r0) && is_real_pinned(c1, r0)) {
                    pp.static_flags |= MIYURA_SHEET_DBG_PARTICLE_IS_PINNED;
                }
            }
        }
    }
    // Populate odd rows from exact midpoints of already-resolved even rows
    if (auto_warp) {
        for (uint32_t rv = 1u; rv < Rv; rv += 2u) {
            for (uint32_t cv = 0; cv < Cv; ++cv) {
                const uint32_t idx = rv * Cv + cv;
                const SheetParticleParam& up = lp[(rv - 1u) * Cv + cv];
                const SheetParticleParam& dn = lp[(rv + 1u) * Cv + cv];
                lp[idx].rest_local_pos = mul(0.5f, add(up.rest_local_pos, dn.rest_local_pos));
                if ((up.static_flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED) &&
                    (dn.static_flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED)) {
                    lp[idx].static_flags |= MIYURA_SHEET_DBG_PARTICLE_IS_PINNED;
                }
            }
        }
    }

    g.is_closed = is_closed;
    g.auto_warp = auto_warp;
    g.Cv = Cv;
    g.Rv = Rv;
    g.ring_axis = ring_axis;
}

}  // namespace miyura
