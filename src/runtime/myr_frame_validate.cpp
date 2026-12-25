// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_frame.h"

#include <cstring>

#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"

namespace miyura {

MiyuraStatus validate_frame_input(const Model& m, const MiyuraFrameInput* input) {
    if (!input) return MIYURA_ERR_INVALID_ARG;
    if (input->struct_size != sizeof(MiyuraFrameInput)) return MIYURA_ERR_STRUCT_SIZE;
    if ((input->flags & ~MIYURA_FRAME_FLAGS_KNOWN) != 0u) return MIYURA_ERR_VALIDATION_FAILED;
    if (!is_finite_f32(input->dt_seconds) || !is_finite_f32(input->override_linear_inertia_scale) ||
        !is_finite_f64(input->sim_time_seconds)) {
        return MIYURA_ERR_NON_FINITE_INPUT;
    }
    if (input->dt_seconds < 0.0f) return MIYURA_ERR_VALIDATION_FAILED;
    if ((input->flags & MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA) &&
        !(input->override_linear_inertia_scale >= 0.0f && input->override_linear_inertia_scale <= 1.0f)) {
        return MIYURA_ERR_VALIDATION_FAILED;
    }
    if (input->warmup_steps_override > MIYURA_MAX_WARMUP_STEPS) return MIYURA_ERR_VALIDATION_FAILED;
    if (m.root_slot_count > 0u) {
        if (!input->root_transforms_4x4 || input->root_transform_count < m.root_slot_count) {
            return MIYURA_ERR_INVALID_ARG;
        }
        const uint32_t n_floats = m.root_slot_count * 16u;
        for (uint32_t i = 0; i < n_floats; ++i) {
            if (!is_finite_f32(input->root_transforms_4x4[i])) return MIYURA_ERR_NON_FINITE_INPUT;
        }
    }
    if (m.collider_slot_count > 0u) {
        if (!input->collider_transforms_4x4 || input->collider_transform_count < m.collider_slot_count) {
            return MIYURA_ERR_INVALID_ARG;
        }
        const uint32_t n_floats = m.collider_slot_count * 16u;
        for (uint32_t i = 0; i < n_floats; ++i) {
            if (!is_finite_f32(input->collider_transforms_4x4[i])) return MIYURA_ERR_NON_FINITE_INPUT;
        }
    }
    if (input->pin_target_count > 0u && !input->pin_targets) return MIYURA_ERR_INVALID_ARG;
    for (uint32_t k = 0; k < input->pin_target_count; ++k) {
        const MiyuraPinTarget& pt = input->pin_targets[k];
        if (pt.struct_size != sizeof(MiyuraPinTarget)) return MIYURA_ERR_STRUCT_SIZE;
        if (pt.body_kind != MIYURA_BODY_KIND_CHAIN && pt.body_kind != MIYURA_BODY_KIND_SHEET) {
            return MIYURA_ERR_VALIDATION_FAILED;
        }
        if (!is_finite_f32(pt.target_pos[0]) || !is_finite_f32(pt.target_pos[1]) ||
            !is_finite_f32(pt.target_pos[2]) || !is_finite_f32(pt.weight)) {
            return MIYURA_ERR_NON_FINITE_INPUT;
        }
        if (!(pt.weight >= 0.0f && pt.weight <= 1.0f)) return MIYURA_ERR_VALIDATION_FAILED;
        if (pt.body_kind == MIYURA_BODY_KIND_CHAIN) {
            if (pt.body_index >= m.chain_count || pt.node_index >= m.chains[pt.body_index].node_count) {
                return MIYURA_ERR_VALIDATION_FAILED;
            }
        } else {
            if (pt.body_index >= m.sheet_count || pt.node_index >= m.sheets[pt.body_index].real_bone_count) {
                return MIYURA_ERR_VALIDATION_FAILED;
            }
        }
    }
    MiyuraStatus wst = validate_wind_desc(input->wind, nullptr);
    if (wst != MIYURA_OK) return wst;
    MiyuraStatus gst = validate_ground_plane(input->ground_override, nullptr, MIYURA_STAGE_FRAME_INPUT);
    if (gst != MIYURA_OK) return gst;
    if (input->chain_pin_weights_override) {
        for (uint32_t i = 0; i < m.total_chain_nodes; ++i) {
            const float w = input->chain_pin_weights_override[i];
            if (!is_finite_f32(w)) return MIYURA_ERR_NON_FINITE_INPUT;
            if (!(w >= 0.0f && w <= 1.0f)) return MIYURA_ERR_VALIDATION_FAILED;
        }
    }
    if (input->sheet_pin_weights_override) {
        for (uint32_t i = 0; i < m.total_sheet_bones; ++i) {
            const float w = input->sheet_pin_weights_override[i];
            if (!is_finite_f32(w)) return MIYURA_ERR_NON_FINITE_INPUT;
            if (!(w >= 0.0f && w <= 1.0f)) return MIYURA_ERR_VALIDATION_FAILED;
        }
    }
    return MIYURA_OK;
}

MiyuraStatus validate_frame_output(const Model& m, const MiyuraFrameOutput* output) {
    if (!output) return MIYURA_OK;
    if (output->struct_size != sizeof(MiyuraFrameOutput)) return MIYURA_ERR_STRUCT_SIZE;
    if (output->flags != 0u || output->reserved0 != 0u || output->reserved1 != 0u) {
        return MIYURA_ERR_VALIDATION_FAILED;
    }
    if (output->out_chain_transforms_4x4 && output->chain_node_capacity < m.total_chain_nodes) {
        return MIYURA_ERR_BUFFER_TOO_SMALL;
    }
    if (output->out_sheet_bone_transforms_4x4 && output->sheet_bone_capacity < m.total_sheet_bones) {
        return MIYURA_ERR_BUFFER_TOO_SMALL;
    }
    if (output->out_sheet_surface_positions_xyz && m.total_surface_mesh_particles > 0u &&
        output->sheet_surface_vertex_capacity < m.total_surface_mesh_particles) {
        return MIYURA_ERR_BUFFER_TOO_SMALL;
    }
    return MIYURA_OK;
}

void populate_inputs(const Model& m, const StateView& S, const MiyuraFrameInput* input) {
    for (uint32_t r = 0; r < m.root_slot_count; ++r) {
        S.root_target[r] = orthonormalize_m4(load_m4(input->root_transforms_4x4 + static_cast<size_t>(r) * 16u));
        if (S.has_prev_root[r] == 0u) {
            S.prev_root[r] = S.root_target[r];
            S.has_prev_root[r] = 1u;
        }
    }
    update_collider_targets(m, S, input->collider_transforms_4x4, input->collider_transform_count);

    // Populate pin targets (zero heap allocation — uses scratch arrays inside StateLayout)
    if (m.total_chain_nodes > 0u) {
        std::memset(S.pin_active, 0, m.total_chain_nodes * sizeof(uint8_t));
    }
    if (m.total_sheet_bones > 0u) {
        std::memset(S.sheet_pin_active, 0, m.total_sheet_bones * sizeof(uint8_t));
    }
    for (uint32_t k = 0; k < input->pin_target_count; ++k) {
        const MiyuraPinTarget& pt = input->pin_targets[k];
        if (pt.body_kind == MIYURA_BODY_KIND_CHAIN) {
            const uint32_t idx = m.chains[pt.body_index].first_node + pt.node_index;
            S.pin_pos[idx] = V3{pt.target_pos[0], pt.target_pos[1], pt.target_pos[2]};
            float w = pt.weight;
            if (input->chain_pin_weights_override) {
                w = input->chain_pin_weights_override[idx];
            } else {
                w = w * m.chains[pt.body_index].pin_blend_weight;
            }
            S.pin_weight[idx] = clamp(w, 0.0f, 1.0f);
            S.pin_active[idx] = 1u;
        } else if (pt.body_kind == MIYURA_BODY_KIND_SHEET) {
            const SheetParam& sh = m.sheets[pt.body_index];
            const uint32_t idx = sh.first_real_bone + pt.node_index;
            S.sheet_pin_pos[idx] = V3{pt.target_pos[0], pt.target_pos[1], pt.target_pos[2]};
            float w = pt.weight;
            if (input->sheet_pin_weights_override) {
                w = input->sheet_pin_weights_override[idx];
            } else {
                w = w * sh.pin_blend_weight;
                if (sh.has_pin_weights != 0u) {
                    const uint32_t r = pt.node_index / sh.col_count;
                    const uint32_t c = pt.node_index % sh.col_count;
                    const uint32_t kp = sh.first_particle + (r * sh.row_stride) * sh.virt_cols + (c * sh.col_stride);
                    w = w * m.sheet_particles[kp].default_pin_weight;
                }
            }
            S.sheet_pin_weight[idx] = clamp(w, 0.0f, 1.0f);
            S.sheet_pin_active[idx] = 1u;
        }
    }
}

GroundParam effective_ground(const Model& m, const MiyuraFrameInput* input) {
    if (!input->ground_override) return m.ground;
    const MiyuraGroundPlane& src = *input->ground_override;
    GroundParam gp{};
    gp.flags = src.flags;
    V3 n{src.normal[0], src.normal[1], src.normal[2]};
    if (src.flags & MIYURA_GROUND_FLAG_ENABLED) {
        n = normalize_or(n, V3{0.0f, 1.0f, 0.0f});
    }
    gp.normal = n;
    gp.offset = norm_zero_f32(src.offset);
    gp.margin = norm_zero_f32(src.margin);
    gp.restitution = norm_zero_f32(src.restitution);
    gp.static_friction = norm_zero_f32(src.static_friction);
    gp.dynamic_friction = norm_zero_f32(src.dynamic_friction);
    gp.stiffness_scale = src.stiffness_scale;
    return gp;
}

}  // namespace miyura
