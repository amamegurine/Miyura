// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>

#include "build/build_internal.h"
#include "schema/builtin_docs.h"

namespace miyura_rig {

namespace {

// The built-in preset a cloth preset is measured against: the same name, else the first of the same solver.
const Preset* reference_of(const Preset& cloth) {
    const PresetSet& lib = builtin_presets();
    const int32_t i = lib.find(cloth.name);
    if (i >= 0 && lib.presets[static_cast<size_t>(i)].solver_kind == cloth.solver_kind) return &lib.presets[static_cast<size_t>(i)];
    for (const Preset& p : lib.presets)
        if (p.solver_kind == cloth.solver_kind) return &p;
    return nullptr;
}

}  // namespace

// The strip for a cloth preset: a cloth strip of its fabric, else any cloth strip (the fabric is carried over), else, in a
// document without cloth strips, a ribbon of its fabric or any ribbon. -1 = none.
int32_t strip_preset_for(const PresetSet& ps, const Preset& cloth) {
    int32_t found[4] = {-1, -1, -1, -1};
    for (size_t k = 0; k < ps.presets.size(); ++k) {
        const Preset& p = ps.presets[k];
        if (p.solver_kind != MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON) continue;
        const int rank = (p.category == MIYURA_RIG_CATEGORY_CLOTH ? 0 : 2) + (p.fabric == cloth.fabric ? 0 : 1);
        if (found[rank] < 0) found[rank] = static_cast<int32_t>(k);
    }
    for (int32_t i : found)
        if (i >= 0) return i;
    return -1;
}

RetreatFields retreat_preset(const Preset& cloth, const Preset& strip, Preset& out) {
    RetreatFields f;
    out = strip;
    const Preset* ref = reference_of(cloth);
    if (ref == nullptr) return f;
    auto differs = [&](const char* name, bool d, std::vector<const char*>& list) {
        if (d) list.push_back(name);
        return d;
    };
    // the same quantity on both solvers
    struct Same { const char* name; float Preset::*v; };
    for (const Same& s : {Same{"gravity_scale", &Preset::gravity_scale}, Same{"wind_response", &Preset::wind_response},
                          Same{"max_speed_mps", &Preset::max_speed_mps},
                          Same{"root_linear_inertia_scale", &Preset::root_linear_inertia_scale},
                          Same{"root_angular_inertia_scale", &Preset::root_angular_inertia_scale},
                          Same{"air_follow", &Preset::air_follow}})
        if (differs(s.name, cloth.*s.v != ref->*s.v, f.carried)) out.*s.v = cloth.*s.v;
    // the thickness is the whole distance kept on one side: a node radius without a margin
    if (differs("thickness_m", cloth.thickness_m != ref->thickness_m, f.carried)) {
        out.node_radius = Curve();
        out.node_radius.value = cloth.thickness_m;
        out.collision_margin_m = 0.0f;
    }
    // the fabric: its air coefficients, and what it damps more or less than the strip's own fabric
    if (cloth.fabric != strip.fabric && cloth.fabric != MIYURA_RIG_FABRIC_NONE && differs("fabric_tier", true, f.carried)) {
        const FabricTier& to = fabric_tier(cloth.fabric);
        const float had = strip.fabric != MIYURA_RIG_FABRIC_NONE ? fabric_tier(strip.fabric).damping_rate : to.damping_rate;
        out.fabric = cloth.fabric;
        out.aero_drag = to.aero_drag;
        out.aero_lift = to.aero_lift;
        out.damping_rate = std::fmax(0.0f, strip.damping_rate + (to.damping_rate - had));
    }
    // extension fields act on chains only: written in the cloth preset, they can only mean this
    for (uint32_t e = 0; e < kRigExtCount; ++e) {
        for (uint32_t k = 0; k < kMaxExtFields; ++k)
            if (cloth.ext_set[e] & (1u << k)) out.ext_val[e][k] = cloth.ext_val[e][k];
        if (differs(ext_def(e).key, cloth.ext_set[e] != 0u, f.carried)) out.ext_set[e] |= cloth.ext_set[e];
    }
    // nothing on a chain to take these
    differs("surface_friction", cloth.surface_friction != ref->surface_friction, f.ignored);
    differs("warp_compliance", cloth.warp_compliance != ref->warp_compliance, f.ignored);
    differs("weft_compliance", cloth.weft_compliance != ref->weft_compliance, f.ignored);
    differs("shear_compliance", cloth.shear_compliance != ref->shear_compliance, f.ignored);
    differs("bend_compliance", cloth.bend_compliance != ref->bend_compliance, f.ignored);
    differs("subdiv_level", cloth.subdiv_level != ref->subdiv_level, f.ignored);
    differs("auto_warp_subdiv", cloth.auto_warp_subdiv != ref->auto_warp_subdiv, f.ignored);
    differs("xpbd_iterations", cloth.xpbd_iterations != ref->xpbd_iterations, f.ignored);
    differs("edge_anti_curl", cloth.edge_anti_curl != ref->edge_anti_curl, f.ignored);
    differs("edge_bend_boost", cloth.edge_bend_boost != ref->edge_bend_boost, f.ignored);
    differs("collision_margin_m", cloth.collision_margin_m != ref->collision_margin_m, f.ignored);
    differs("pin_blend_weight", cloth.pin_blend_weight != ref->pin_blend_weight, f.ignored);
    differs("ref_frame_inertia_blend", cloth.ref_frame_inertia_blend != ref->ref_frame_inertia_blend, f.ignored);
    return f;
}

}  // namespace miyura_rig
