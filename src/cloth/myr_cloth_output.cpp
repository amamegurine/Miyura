// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "cloth/myr_cloth.h"

#include <cstring>

namespace miyura {

void build_sheet_bone_matrices(const Model& m, const StateView& S, uint32_t s) {
    const SheetParam& sh = m.sheets[s];
    const uint32_t C = sh.col_count;
    const uint32_t R = sh.row_count;
    const uint32_t Cv = sh.virt_cols;
    const uint32_t cs = sh.col_stride;
    const uint32_t rs = sh.row_stride;
    const bool is_closed = (sh.topology_kind == MIYURA_SHEET_TOPO_CLOSED_RING);
    const V3* p = S.sheet_p + sh.first_particle;
    M4* out_mats = S.sheet_bone_mat_out + sh.first_real_bone;

    for (uint32_t r = 0; r < R; ++r) {
        const uint32_t rv = r * rs;
        for (uint32_t c = 0; c < C; ++c) {
            const uint32_t cv = c * cs;
            const V3 p_cr = p[rv * Cv + cv];

            // Warp bone axis y_hat
            V3 y_raw{};
            if (r + 1u < R) {
                y_raw = sub(p[(rv + rs) * Cv + cv], p_cr);
            } else {
                y_raw = sub(p_cr, p[(rv - rs) * Cv + cv]);
            }
            const V3 y_hat = normalize_or(y_raw, V3{0.0f, -1.0f, 0.0f});

            // Weft tangent t_weft
            V3 t_weft{};
            if (is_closed) {
                const uint32_t cv_prev = (cv + Cv - 1u) % Cv;
                const uint32_t cv_next = (cv + 1u) % Cv;
                t_weft = sub(p[rv * Cv + cv_next], p[rv * Cv + cv_prev]);
            } else if (cv == 0u) {
                t_weft = sub(p[rv * Cv + 1u], p_cr);
            } else if (cv + 1u == Cv) {
                t_weft = sub(p_cr, p[rv * Cv + (Cv - 2u)]);
            } else {
                t_weft = sub(p[rv * Cv + (cv + 1u)], p[rv * Cv + (cv - 1u)]);
            }

            // Curved outward surface normal and orthonormal right-handed frame
            const V3 n_raw = mul(sh.normal_sign, cross(t_weft, y_hat));
            const V3 n_hat = normalize_or(n_raw, V3{0.0f, 0.0f, 1.0f});
            const V3 x_hat = normalize_or(cross(y_hat, n_hat), V3{1.0f, 0.0f, 0.0f});
            const V3 z_hat = normalize_or(cross(x_hat, y_hat), n_hat);

            M4 M{};
            M.m[0] = x_hat.x;  M.m[1] = y_hat.x;  M.m[2] = z_hat.x;  M.m[3] = p_cr.x;
            M.m[4] = x_hat.y;  M.m[5] = y_hat.y;  M.m[6] = z_hat.y;  M.m[7] = p_cr.y;
            M.m[8] = x_hat.z;  M.m[9] = y_hat.z;  M.m[10] = z_hat.z; M.m[11] = p_cr.z;
            M.m[12] = 0.0f;    M.m[13] = 0.0f;    M.m[14] = 0.0f;    M.m[15] = 1.0f;
            out_mats[r * C + c] = M;
        }
    }
}

bool sheet_surface_normals_wanted(const Model& m, const MiyuraFrameInput* input, const MiyuraFrameOutput* output) {
    return output && m.sheet_count > 0u && input && ((input->flags & MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE) != 0u) &&
           (output->out_sheet_surface_positions_xyz != nullptr) && (output->out_sheet_surface_normals_xyz != nullptr) &&
           (m.total_surface_mesh_particles > 0u);
}

void compute_sheet_surface_normals(const Model& m, const StateView& S, float* nrm_all) {
    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const SheetParam& sh = m.sheets[s];
        if (sh.binding_mode != MIYURA_SHEET_BIND_SURFACE_MESH) continue;
        const V3* sp = S.sheet_p + sh.first_particle;
        float* nrm_dst = nrm_all + static_cast<size_t>(sh.surface_vertex_offset) * 3u;
        std::memset(nrm_dst, 0, static_cast<size_t>(sh.particle_count) * 3u * sizeof(float));

        // Area-weighted smooth vertex normals (magnitude of cross product == 2 * triangle area)
        for (uint32_t t = 0; t < sh.triangle_count; ++t) {
            const SheetTriangleParam& tri = m.sheet_triangles[sh.first_triangle + t];
            const V3 fn = mul(sh.normal_sign, cross(sub(sp[tri.b], sp[tri.a]), sub(sp[tri.c], sp[tri.a])));
            const uint32_t ids[3] = {tri.a, tri.b, tri.c};
            for (int j = 0; j < 3; ++j) {
                const size_t off = static_cast<size_t>(ids[j]) * 3u;
                nrm_dst[off + 0u] = nrm_dst[off + 0u] + fn.x;
                nrm_dst[off + 1u] = nrm_dst[off + 1u] + fn.y;
                nrm_dst[off + 2u] = nrm_dst[off + 2u] + fn.z;
            }
        }
        for (uint32_t k = 0; k < sh.particle_count; ++k) {
            const size_t off = static_cast<size_t>(k) * 3u;
            const V3 n = normalize_or(V3{nrm_dst[off + 0u], nrm_dst[off + 1u], nrm_dst[off + 2u]},
                                      V3{0.0f, 0.0f, 1.0f});
            nrm_dst[off + 0u] = n.x;
            nrm_dst[off + 1u] = n.y;
            nrm_dst[off + 2u] = n.z;
        }
    }
}

void write_sheet_outputs(const Model& m, const StateView& S,
                         const MiyuraFrameInput* input, MiyuraFrameOutput* output, const float* normals) {
    if (!output || m.sheet_count == 0u) return;

    if (output->out_sheet_bone_transforms_4x4 && m.total_sheet_bones > 0u) {
        std::memcpy(output->out_sheet_bone_transforms_4x4, S.sheet_bone_mat_out,
                    static_cast<size_t>(m.total_sheet_bones) * sizeof(M4));
    }

    // Zero-overhead optional SURFACE_MESH channel: skip entirely unless explicitly active
    const bool write_surf = input &&
                            ((input->flags & MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE) != 0u) &&
                            (output->out_sheet_surface_positions_xyz != nullptr) &&
                            (m.total_surface_mesh_particles > 0u);
    if (!write_surf) return;

    for (uint32_t s = 0; s < m.sheet_count; ++s) {
        const SheetParam& sh = m.sheets[s];
        if (sh.binding_mode != MIYURA_SHEET_BIND_SURFACE_MESH) continue;

        const V3* sp = S.sheet_p + sh.first_particle;
        float* pos_dst = output->out_sheet_surface_positions_xyz + static_cast<size_t>(sh.surface_vertex_offset) * 3u;
        for (uint32_t k = 0; k < sh.particle_count; ++k) {
            pos_dst[k * 3u + 0u] = sp[k].x;
            pos_dst[k * 3u + 1u] = sp[k].y;
            pos_dst[k * 3u + 2u] = sp[k].z;
        }
        // normals were computed (and checked) by compute_sheet_surface_normals before any output is written
        if (output->out_sheet_surface_normals_xyz && normals) {
            const size_t off = static_cast<size_t>(sh.surface_vertex_offset) * 3u;
            std::memcpy(output->out_sheet_surface_normals_xyz + off, normals + off,
                        static_cast<size_t>(sh.particle_count) * 3u * sizeof(float));
        }
    }
}

}  // namespace miyura
