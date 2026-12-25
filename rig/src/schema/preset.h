// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <string>
#include <vector>

#include "common/curve.h"
#include "common/errors.h"
#include "schema/ext_registry.h"
#include "text/json.h"

namespace miyura_rig {

// Fabric tier table (SI units). Index = MIYURA_RIG_FABRIC_*.
struct FabricTier {
    const char* name;
    float area_density;     // kg/m^2
    float warp_compliance;  // m/N
    float weft_compliance;
    float shear_compliance;
    float bend_compliance;
    float aero_drag;
    float aero_lift;
    float damping_rate;     // 1/s
};
const FabricTier& fabric_tier(uint32_t index);  // index < MIYURA_RIG_FABRIC_COUNT
int32_t find_fabric_tier(const std::string& name);  // -1 when unknown

// Per-node parameter given either as a constant or as a curve over the node fraction t = i / (N - 1).
struct Preset {
    std::string name, label;
    std::string canon;  // canonical text of the preset's JSON object (digest, embedding in assets)
    uint32_t solver_kind = 0;
    uint32_t fabric = 0xFFFFFFFFu;  // MIYURA_RIG_FABRIC_*

    // chain solvers
    float stiffness_rate = 0.0f;   // 1/s
    float damping_rate = 0.0f;     // 1/s
    float gravity_scale = 1.0f;
    float wetness = 0.0f;
    float wind_response = 0.0f;
    float max_speed_mps = 0.0f;    // 0 = no cap
    float aero_drag = 0.0f;        // surface coefficients, the same on chains and sheets: the builder adds the air density
    float aero_lift = 0.0f;        // and the cloth area of a node (strip_area.cpp)
    float root_exit_margin = 0.0f; // metres, 0 = ROOT_EXIT off
    float angle_limit_softness = 0.5f;
    float collision_margin_m = 0.002f;  // extra clearance added to node radii (metres)
    float pin_blend_weight = 0.0f;
    float ref_frame_inertia_blend = 0.0f;
    float root_linear_inertia_scale = 1.0f;   // per-group share of root motion kept as inertia (1 = physical, 0 = rigid follow)
    float root_angular_inertia_scale = 1.0f;  // multiplied by the session-wide scale at session creation
    float air_follow = -1.0f;  // share of the air around the body that moves with it, [0, 1]; negative = not given (core_desc.cpp)
    float max_angular_speed = 0.0f;  // rad/s, 0 = no cap
    Curve node_radius;               // metres
    Curve node_mass;                 // kg
    Curve stiffness_mul, damping_mul, gravity_mul;
    float cone_pos_x = 3.14159265f, cone_neg_x = 3.14159265f, cone_pos_z = 3.14159265f, cone_neg_z = 3.14159265f;
    bool has_cone = false;

    // cloth sheets
    uint32_t subdiv_level = 1;
    uint32_t xpbd_iterations = 4;
    float thickness_m = 0.004f;
    float surface_friction = 0.2f;
    float edge_bend_boost = 1.0f;
    float sheet_damping_rate = 0.0f;
    bool edge_anti_curl = false;
    bool auto_warp_subdiv = true;
    // Optional sheet compliances (m/N); negative = take the fabric tier's value (old documents unchanged).
    float warp_compliance = -1.0f;
    float weft_compliance = -1.0f;
    float shear_compliance = -1.0f;
    float bend_compliance = -1.0f;

    // category (explicit or derived from solver_kind) and per-chain extension fields.
    uint32_t category = 0;           // MIYURA_RIG_CATEGORY_*
    bool category_explicit = false;
    uint32_t ext_set[kRigExtCount] = {};                // bit f: chain field f of extension index e was written
    uint32_t ext_val[kRigExtCount][kMaxExtFields] = {};  // raw 32-bit words of the written fields
};

struct SheetCompliance {
    float warp, weft, shear, bend;
};
SheetCompliance sheet_compliance(const Preset& p);  // preset value where given, else the fabric tier's

struct PresetSet {
    std::vector<Preset> presets;
    int32_t find(const std::string& name) const;
};

constexpr size_t kMaxPresets = 1024;

bool load_preset_set(const json::Value& doc, PresetSet& out, Error& err);

}  // namespace miyura_rig
