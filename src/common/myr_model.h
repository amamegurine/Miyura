// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "common/myr_error.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

struct NodeParam {
    uint32_t flags = 0u;
    V3 rest_local_pos{};
    V3 rest_unit_dir{};
    float bone_length = 0.0f;
    float mass = 1.0f;
    float radius = 0.0f;
    float stiffness_mul = 1.0f;
    float damping_mul = 1.0f;
    float gravity_mul = 1.0f;
    float cone_pos_x = 0.0f;
    float cone_neg_x = 0.0f;
    float cone_pos_z = 0.0f;
    float cone_neg_z = 0.0f;
    float max_angular_speed = 0.0f;
    float guard_radius = 0.0f;  // what a guarding sheet counts as the radius: `radius` without the flag
};

struct OverrideParam {
    uint32_t collider_index = 0u;
    uint32_t flags = 0u;
    float radius_scale = 1.0f;
    uint64_t node_exclude_mask = 0u;
    uint32_t min_node_index = 0u;
    uint32_t column = 0u;  // with MIYURA_COLL_OVR_COLUMN
};

struct ChainParam {
    uint32_t solver_profile = 0u;
    uint32_t flags = 0u;
    uint32_t node_count = 0u;
    uint32_t first_node = 0u;
    int32_t root_transform_slot = 0;
    int32_t ref_frame_slot = -1;
    uint32_t collision_layer_mask = 0u;
    uint32_t sheet_guard_mask = 0u;
    float stiffness_rate = 0.0f;
    float damping_rate = 0.0f;
    float gravity_scale = 1.0f;
    float root_linear_inertia_scale = 1.0f;
    float root_angular_inertia_scale = 1.0f;
    float wetness = 0.0f;
    float aero_drag = 0.0f;
    float aero_lift = 0.0f;
    float wind_response = 0.0f;
    float air_follow = 0.0f;
    float stiffness_length = 0.0f;
    float air_damping = 0.0f;
    float max_speed_mps = 12.0f;
    float root_exit_margin = 0.0f;
    float angle_limit_softness = 0.0f;
    float pin_blend_weight = 0.0f;
    uint64_t node_exclude_global_mask = 0u;
    V3 side_history_normal{};
    float side_history_threshold = 0.0f;
    float ref_frame_inertia_blend = 0.0f;
    uint32_t first_override = 0u;
    uint32_t override_count = 0u;
};

struct ColliderParam {
    uint32_t kind = 0u;
    uint32_t flags = 0u;
    uint32_t layer_mask = 0u;
    int32_t transform_slot = -1;
    V3 p0{};
    V3 p1{};
    V3 radii{};
    float barrier_width = 0.0f;
    float barrier_stiffness = 0.0f;
    float surface_friction = 0.0f;
    float one_sided_margin = 0.0f;
    V3 outward_hint{};
};

struct TimeParam {
    uint32_t policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    uint32_t max_substeps = 4u;
    uint32_t flags = MIYURA_TIME_FLAG_CATCHUP_CLAMP;
    float fixed_dt_seconds = 1.0f / 60.0f;
    float max_dt_clamp = 0.05f;
    float time_scale = 1.0f;
};

struct GroundParam {
    uint32_t flags = 0u;
    V3 normal{0.0f, 1.0f, 0.0f};
    float offset = 0.0f;
    float margin = 0.0f;
    float restitution = 0.0f;
    float static_friction = 0.0f;
    float dynamic_friction = 0.0f;
    float stiffness_scale = 1.0f;
};

struct SheetParticleParam {
    V3 rest_local_pos{};
    float inv_mass = 0.0f;
    float default_pin_weight = 0.0f;
    uint16_t grid_col = 0u;
    uint16_t grid_row = 0u;
    uint32_t static_flags = 0u;
    uint16_t attach_c0 = 0u;  // real columns whose attach frames this particle follows, blended by attach_t
    uint16_t attach_c1 = 0u;
    float attach_t = 0.0f;
};

struct SheetColumnAttachParam {
    int32_t slot = -1;      // root transform slot, -1 = the sheet root
    uint32_t rotation = 0u; // MIYURA_SHEET_ATTACH_FLAG_ROTATION
    M4 root_in_slot{};      // sheet root rest frame in the slot's rest frame
    V3 slot_in_root{};      // slot rest origin in the sheet root's rest frame
};

struct SheetConstraintParam {
    uint32_t a = 0u;
    uint32_t b = 0u;
    float rest_len = 0.0f;
    float compliance = 0.0f;
    uint16_t kind = 0u;
    uint16_t flags = 0u;
};

struct SheetTriangleParam {
    uint32_t a = 0u;
    uint32_t b = 0u;
    uint32_t c = 0u;
};

struct SheetParam {
    uint32_t topology_kind = 0u;
    uint32_t binding_mode = 0u;
    uint32_t subdiv_level = 0u;
    uint32_t flags = 0u;
    uint32_t col_count = 0u;
    uint32_t row_count = 0u;
    uint32_t xpbd_iterations = 4u;
    int32_t root_transform_slot = 0;
    int32_t ref_frame_slot = -1;
    uint32_t collision_layer_mask = 0u;
    float area_density = 0.25f;
    float warp_compliance = 0.0f;
    float weft_compliance = 0.0f;
    float shear_compliance = 0.0f;
    float bend_compliance = 0.0f;
    float edge_bend_boost = 1.0f;
    float damping_rate = 0.0f;
    float aero_drag = 0.0f;
    float aero_lift = 0.0f;
    float gravity_scale = 1.0f;
    float root_linear_inertia_scale = 1.0f;
    float root_angular_inertia_scale = 1.0f;
    float thickness = 0.0f;
    float surface_friction = 0.0f;
    float wind_response = 0.0f;
    float air_follow = 0.0f;
    float pin_blend_weight = 0.0f;
    float max_speed_mps = 12.0f;
    float ref_frame_inertia_blend = 0.0f;

    // Precomputed static subdivision & topology indices
    uint32_t virt_cols = 0u;
    uint32_t virt_rows = 0u;
    uint32_t col_stride = 1u;
    uint32_t row_stride = 1u;
    uint32_t auto_warp_active = 0u;
    uint32_t has_pin_weights = 0u;
    float normal_sign = 1.0f;
    uint32_t first_particle = 0u;
    uint32_t particle_count = 0u;
    uint32_t first_real_bone = 0u;
    uint32_t real_bone_count = 0u;
    uint32_t first_constraint = 0u;
    uint32_t constraint_count = 0u;
    uint32_t warp_constraint_count = 0u;
    uint32_t first_triangle = 0u;
    uint32_t triangle_count = 0u;
    uint32_t first_override = 0u;
    uint32_t override_count = 0u;
    uint32_t surface_vertex_offset = 0u;
    uint32_t has_col_attach = 0u;     // MiyuraSheetDesc.column_attach given
    uint32_t first_col_attach = 0u;   // into Model::sheet_col_attach, col_count entries
};

struct Model {
    uint32_t chain_count = 0u;
    uint32_t sheet_count = 0u;
    uint32_t collider_count = 0u;
    uint32_t root_slot_count = 0u;
    uint32_t collider_slot_count = 0u;
    uint32_t warmup_steps_default = 0u;
    uint32_t total_chain_nodes = 0u;
    uint32_t total_sheet_particles = 0u;
    uint32_t total_sheet_bones = 0u;
    uint32_t total_sheet_constraints = 0u;
    uint32_t total_surface_mesh_particles = 0u;
    V3 gravity_mps2{0.0f, -9.81f, 0.0f};
    TimeParam time{};
    GroundParam ground{};
    std::vector<ChainParam> chains;
    std::vector<NodeParam> nodes;
    std::vector<OverrideParam> overrides;
    std::vector<ColliderParam> colliders;
    std::vector<SheetParam> sheets;
    std::vector<SheetParticleParam> sheet_particles;
    std::vector<SheetConstraintParam> sheet_constraints;
    std::vector<SheetTriangleParam> sheet_triangles;
    std::vector<OverrideParam> sheet_overrides;
    std::vector<SheetColumnAttachParam> sheet_col_attach;
    uint8_t digest[32]{};

    const NodeParam& node(uint32_t c, uint32_t i) const {
        return nodes[chains[c].first_node + i];
    }
};

// Shared descriptor validation predicates.
inline bool finite3(const float v[3]) {
    return is_finite_f32(v[0]) && is_finite_f32(v[1]) && is_finite_f32(v[2]);
}

inline bool in_01(float x) {
    return is_finite_f32(x) && x >= 0.0f && x <= 1.0f;
}

inline bool in_range(float x, float lo, float hi) {
    return is_finite_f32(x) && x >= lo && x <= hi;
}

// Descriptor validation in the frozen 2.0 order. e (optional) receives the 2.1 error detail.
MiyuraStatus validate_model_desc(const MiyuraModelDesc* desc, ErrDetail* e = nullptr);
// Size and version (the steps before the FP-environment check of create) ...
MiyuraStatus validate_model_head(const MiyuraModelDesc* desc, ErrDetail* e);
// ... and everything from the model flags on.
MiyuraStatus validate_model_body(const MiyuraModelDesc* desc, ErrDetail* e);
// Per-body passes of validate_model_body (chains first, then sheets).
MiyuraStatus validate_chains_desc(const MiyuraModelDesc* desc, ErrDetail* e);
MiyuraStatus validate_sheets_desc(const MiyuraModelDesc* desc, ErrDetail* e);
MiyuraStatus validate_ground_plane(const MiyuraGroundPlane* gp, ErrDetail* e, uint32_t stage);
MiyuraStatus validate_wind_desc(const MiyuraWindFieldDesc* wd, ErrDetail* e);
uint32_t first_nonfinite(const void* base, uint32_t off, uint32_t n);
void compute_model_digest(const Model& m, uint8_t out_digest[32]);

// Where a T or C item of the field stream comes from: descriptor stage, field offset in that descriptor
// (MIYURA_ERROR_NO_FIELD if none), object index (chain, sheet, collider) and sub index (node, override, column,
// particle).
struct TcWhere {
    uint32_t stage;
    uint32_t field_offset;
    int32_t object_index;
    int32_t sub_index;
};
// The T and C items of the stream: their number, their words (into buf, cap words), and the first one of m that
// differs from a recorded stream (false: none). No allocation.
size_t tc_item_count(const Model& m);
void tc_record(const Model& m, uint32_t* buf, size_t cap);
bool tc_first_diff(const Model& m, const uint32_t* buf, size_t n, TcWhere* out);

// The four digests of a profile-3 model: model_v2 is m.digest; topology / config / params split the same
// field stream by class; config starts with the identity (profile, run mode, extension selection).
struct DigestSet {
    uint8_t model_v2[32];
    uint8_t topology[32];
    uint8_t config[32];
    uint8_t params[32];
};
// The effective parameter block of one selected extension (given or default) and the class of each 32-bit word.
struct ExtBlockRef {
    uint32_t id = 0u, version = 0u;
    const uint8_t* params = nullptr;
    uint32_t bytes = 0u;
    const char* word_class = nullptr;  // 'T', 'C' or 'P' per word
    char (*word_class_of)(const uint8_t* blk, uint32_t bytes, uint32_t w) = nullptr;  // blocks with inline arrays
};
// The class of word w of a parameter block: the function when there is one, else the string (words past its end
// are 'T').
inline char ext_word_class(const char* wc, char (*fn)(const uint8_t*, uint32_t, uint32_t), const uint8_t* blk,
                           uint32_t bytes, uint32_t w) {
    if (fn) return fn(blk, bytes, w);
    if (!wc) return 'T';
    for (uint32_t i = 0; i <= w; ++i)
        if (wc[i] == '\0') return 'T';
    return wc[w];
}
inline char ext_word_class(const ExtBlockRef& b, uint32_t w) {
    return ext_word_class(b.word_class, b.word_class_of, b.params, b.bytes, w);
}
// blocks: ext_count entries (the selection's effective parameter blocks), or null when ext_count is 0. With a
// non-empty selection topology / config / params each get, per extension, id, version, the byte count of its words
// of that class and those words; model_v2 never changes.
void compute_digest_set(const Model& m, uint32_t profile_version, uint32_t run_mode, const MiyuraExtensionSelect* ext,
                        uint32_t ext_count, const ExtBlockRef* blocks, DigestSet* out);

}  // namespace miyura
