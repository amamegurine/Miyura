// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "schema/preset.h"

#include "common/rmath.h"
#include "text/schema.h"

namespace miyura_rig {

namespace {

const FabricTier kTiers[MIYURA_RIG_FABRIC_COUNT] = {
    {"silk_chiffon", 0.06f, 1.0e-5f, 3.0e-5f, 8.0e-4f, 5.0e-2f, 1.35f, 0.45f, 1.8f},
    {"cotton_linen", 0.18f, 5.0e-6f, 1.5e-5f, 3.0e-4f, 1.2e-2f, 1.10f, 0.25f, 2.6f},
    {"denim_wool", 0.38f, 2.0e-6f, 6.0e-6f, 1.0e-4f, 2.5e-3f, 0.85f, 0.12f, 3.4f},
    {"leather_armor", 0.85f, 5.0e-7f, 1.5e-6f, 2.0e-5f, 3.0e-4f, 0.55f, 0.05f, 4.8f},
};

const char* const kSolverNames[MIYURA_RIG_SOLVER_COUNT] = {
    "chain.hair_snappy", "chain.soft_ribbon", "chain.semi_rigid_pendant", "cloth_sheet.closed_ring",
    "cloth_sheet.open_sheet"};

bool is_cloth(uint32_t k) { return k == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING || k == MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET; }

bool get_float(Schema& sc, const json::Value& v, float lo, float hi, float& out) {
    float f = 0.0f;
    if (!sc.finite_float(v, f)) return false;
    if (!(f >= lo && f <= hi)) return sc.fail(CODE_OUT_OF_RANGE, &v);
    out = f;
    return true;
}

bool get_curve(Schema& sc, const json::Value& v, float lo, float hi, Curve& out) {
    out = Curve();
    if (v.type == json::Type::Number) {
        float f = 0.0f;
        if (!get_float(sc, v, lo, hi, f)) return false;
        out.is_constant = true;
        out.value = f;
        return true;
    }
    if (!sc.object(v)) return false;
    if (!sc.known_fields(v, {"keys"})) return false;
    const json::Value* keys = sc.require(v, "keys");
    if (!keys) return false;
    sc.push("keys");
    if (!sc.array(*keys)) return false;
    if (keys->arr.size() < 2 || keys->arr.size() > kMaxCurveKeys) return sc.fail(CODE_BAD_CURVE, keys);
    out.is_constant = false;
    float prev_t = -1.0f;
    for (size_t i = 0; i < keys->arr.size(); ++i) {
        sc.push_index(i);
        const json::Value& kv = keys->arr[i];
        if (!sc.array(kv)) return false;
        if (kv.arr.size() != 2) return sc.fail(CODE_BAD_CURVE, &kv);
        KeyPoint kp;
        if (!get_float(sc, kv.arr[0], 0.0f, 1.0f, kp.t)) return false;
        if (!get_float(sc, kv.arr[1], lo, hi, kp.v)) return false;
        if (!(kp.t > prev_t)) return sc.fail(CODE_BAD_CURVE, &kv);
        prev_t = kp.t;
        out.keys.push_back(kp);
        sc.pop();
    }
    sc.pop();
    return true;
}

bool load_chain_block(Schema& sc, const json::Value& obj, Preset& p) {
    if (!sc.object(obj)) return false;
    if (!sc.known_fields(obj, {"stiffness_rate", "damping_rate", "gravity_scale", "wetness", "wind_response",
                               "max_speed_mps", "aero_drag", "aero_lift", "root_exit_margin_m", "angle_limit_softness",
                               "collision_margin_m", "pin_blend_weight", "ref_frame_inertia_blend",
                               "root_linear_inertia_scale", "root_angular_inertia_scale", "air_follow"}))
        return false;
    struct F { const char* key; float* dst; float lo, hi; };
    const F fields[] = {
        {"stiffness_rate", &p.stiffness_rate, 0.0f, 1000.0f},
        {"damping_rate", &p.damping_rate, 0.0f, 1000.0f},
        {"gravity_scale", &p.gravity_scale, -4.0f, 4.0f},
        {"wetness", &p.wetness, 0.0f, 1.0f},
        {"wind_response", &p.wind_response, 0.0f, 4.0f},
        {"max_speed_mps", &p.max_speed_mps, 0.0f, 1000.0f},
        {"aero_drag", &p.aero_drag, 0.0f, 100.0f},
        {"aero_lift", &p.aero_lift, 0.0f, 100.0f},
        {"root_exit_margin_m", &p.root_exit_margin, 0.0f, 1.0f},
        {"angle_limit_softness", &p.angle_limit_softness, 0.0f, 1.0f},
        {"collision_margin_m", &p.collision_margin_m, 0.0f, 0.1f},
        {"pin_blend_weight", &p.pin_blend_weight, 0.0f, 1.0f},
        {"ref_frame_inertia_blend", &p.ref_frame_inertia_blend, 0.0f, 1.0f},
        {"root_linear_inertia_scale", &p.root_linear_inertia_scale, 0.0f, 1.0f},
        {"root_angular_inertia_scale", &p.root_angular_inertia_scale, 0.0f, 1.0f},
        {"air_follow", &p.air_follow, 0.0f, 1.0f},
    };
    for (const F& f : fields) {
        if (const json::Value* v = obj.find(f.key)) {
            sc.push(f.key);
            if (!get_float(sc, *v, f.lo, f.hi, *f.dst)) return false;
            sc.pop();
        }
    }
    return true;
}

bool load_nodes_block(Schema& sc, const json::Value& obj, Preset& p) {
    if (!sc.object(obj)) return false;
    if (!sc.known_fields(obj, {"radius_m", "mass_kg", "stiffness_mul", "damping_mul", "gravity_mul", "cone_limit_rad",
                               "max_angular_speed_rad_s"}))
        return false;
    if (const json::Value* v = obj.find("radius_m")) {
        sc.push("radius_m");
        if (!get_curve(sc, *v, 0.0f, 0.5f, p.node_radius)) return false;
        sc.pop();
    }
    if (const json::Value* v = obj.find("mass_kg")) {
        sc.push("mass_kg");
        if (!get_curve(sc, *v, 1.0e-6f, 1000.0f, p.node_mass)) return false;
        sc.pop();
    }
    if (const json::Value* v = obj.find("stiffness_mul")) {
        sc.push("stiffness_mul");
        if (!get_curve(sc, *v, 0.0f, 4.0f, p.stiffness_mul)) return false;
        sc.pop();
    }
    if (const json::Value* v = obj.find("damping_mul")) {
        sc.push("damping_mul");
        if (!get_curve(sc, *v, 0.0f, 4.0f, p.damping_mul)) return false;
        sc.pop();
    }
    if (const json::Value* v = obj.find("gravity_mul")) {
        sc.push("gravity_mul");
        if (!get_curve(sc, *v, 0.0f, 4.0f, p.gravity_mul)) return false;
        sc.pop();
    }
    if (const json::Value* v = obj.find("cone_limit_rad")) {
        sc.push("cone_limit_rad");
        const float pi = 3.14159265f;
        if (v->type == json::Type::Number) {
            float f = 0.0f;
            if (!get_float(sc, *v, 0.0f, pi, f)) return false;
            p.cone_pos_x = p.cone_neg_x = p.cone_pos_z = p.cone_neg_z = f;
        } else {
            if (!sc.array(*v)) return false;
            if (v->arr.size() != 4) return sc.fail(CODE_BAD_CURVE, v);
            float* d[4] = {&p.cone_pos_x, &p.cone_neg_x, &p.cone_pos_z, &p.cone_neg_z};
            for (size_t i = 0; i < 4; ++i) {
                sc.push_index(i);
                if (!get_float(sc, v->arr[i], 0.0f, pi, *d[i])) return false;
                sc.pop();
            }
        }
        p.has_cone = true;
        sc.pop();
    }
    if (const json::Value* v = obj.find("max_angular_speed_rad_s")) {
        sc.push("max_angular_speed_rad_s");
        if (!get_float(sc, *v, 0.0f, 1000.0f, p.max_angular_speed)) return false;
        sc.pop();
    }
    return true;
}

bool load_sheet_block(Schema& sc, const json::Value& obj, Preset& p) {
    if (!sc.object(obj)) return false;
    if (!sc.known_fields(obj, {"subdiv_level", "xpbd_iterations", "thickness_m", "surface_friction", "edge_bend_boost",
                               "wind_response", "max_speed_mps", "gravity_scale", "collision_margin_m", "pin_blend_weight",
                               "ref_frame_inertia_blend", "root_linear_inertia_scale", "root_angular_inertia_scale",
                               "auto_warp_subdiv", "edge_anti_curl", "warp_compliance", "weft_compliance",
                               "shear_compliance", "bend_compliance", "air_follow"}))
        return false;
    if (const json::Value* v = obj.find("subdiv_level")) {
        sc.push("subdiv_level");
        uint64_t u = 0;
        if (!sc.uint_in(*v, 0, 1, u)) return false;
        p.subdiv_level = static_cast<uint32_t>(u);
        sc.pop();
    }
    if (const json::Value* v = obj.find("xpbd_iterations")) {
        sc.push("xpbd_iterations");
        uint64_t u = 0;
        if (!sc.uint_in(*v, 1, 16, u)) return false;
        p.xpbd_iterations = static_cast<uint32_t>(u);
        sc.pop();
    }
    struct F { const char* key; float* dst; float lo, hi; };
    const F fields[] = {
        {"thickness_m", &p.thickness_m, 0.0f, 0.1f},
        {"surface_friction", &p.surface_friction, 0.0f, 1.0f},
        {"edge_bend_boost", &p.edge_bend_boost, 1.0f, 16.0f},
        {"wind_response", &p.wind_response, 0.0f, 4.0f},
        {"max_speed_mps", &p.max_speed_mps, 0.0f, 1000.0f},
        {"gravity_scale", &p.gravity_scale, -4.0f, 4.0f},
        {"collision_margin_m", &p.collision_margin_m, 0.0f, 0.1f},
        {"pin_blend_weight", &p.pin_blend_weight, 0.0f, 1.0f},
        {"ref_frame_inertia_blend", &p.ref_frame_inertia_blend, 0.0f, 1.0f},
        {"root_linear_inertia_scale", &p.root_linear_inertia_scale, 0.0f, 1.0f},
        {"root_angular_inertia_scale", &p.root_angular_inertia_scale, 0.0f, 1.0f},
        {"warp_compliance", &p.warp_compliance, 0.0f, 1.0f},
        {"weft_compliance", &p.weft_compliance, 0.0f, 1.0f},
        {"shear_compliance", &p.shear_compliance, 0.0f, 1.0f},
        {"bend_compliance", &p.bend_compliance, 0.0f, 1.0f},
        {"air_follow", &p.air_follow, 0.0f, 1.0f},
    };
    for (const F& f : fields) {
        if (const json::Value* v = obj.find(f.key)) {
            sc.push(f.key);
            if (!get_float(sc, *v, f.lo, f.hi, *f.dst)) return false;
            sc.pop();
        }
    }
    if (const json::Value* v = obj.find("auto_warp_subdiv")) {
        sc.push("auto_warp_subdiv");
        if (v->type != json::Type::Bool) return sc.fail(CODE_TYPE_MISMATCH, v);
        p.auto_warp_subdiv = v->b;
        sc.pop();
    }
    if (const json::Value* v = obj.find("edge_anti_curl")) {
        sc.push("edge_anti_curl");
        if (v->type != json::Type::Bool) return sc.fail(CODE_TYPE_MISMATCH, v);
        p.edge_anti_curl = v->b;
        sc.pop();
    }
    return true;
}

// "extensions": { "<key>": { "<field>": number, ... }, ... } with the parameter block field names.
bool load_extensions_block(Schema& sc, const json::Value& obj, Preset& p) {
    if (!sc.object(obj)) return false;
    for (size_t k = 0; k < obj.keys.size(); ++k) {
        const int32_t ei = ext_index_of_key(obj.keys[k]);
        if (ei < 0) return sc.fail_key(CODE_UNKNOWN_FIELD, obj.keys[k], &obj.vals[k]);
        const ExtDef& d = ext_def(static_cast<uint32_t>(ei));
        const json::Value& ev = obj.vals[k];
        sc.push(obj.keys[k]);
        if (!sc.object(ev)) return false;
        for (size_t f = 0; f < ev.keys.size(); ++f) {
            const int32_t fi = ext_field_index(d.chain_fields, d.chain_field_count, ev.keys[f]);
            if (fi < 0) return sc.fail_key(CODE_UNKNOWN_FIELD, ev.keys[f], &ev.vals[f]);
            const ExtField& fd = d.chain_fields[fi];
            const json::Value& v = ev.vals[f];
            sc.push(ev.keys[f]);
            uint32_t word = 0;
            if (fd.type == EXT_U32) {
                const uint64_t hi = fd.hi >= 4294967295.0f ? 0xFFFFFFFFull : static_cast<uint64_t>(fd.hi);
                uint64_t u = 0;
                if (!sc.uint_in(v, static_cast<uint64_t>(fd.lo), hi, u)) return false;
                word = static_cast<uint32_t>(u);
            } else {
                float x = 0.0f;
                if (!sc.finite_float(v, x)) return false;
                if (!ext_value_ok(fd, x)) return sc.fail(CODE_OUT_OF_RANGE, &v);
                word = ext_encode(fd, x);
            }
            p.ext_set[ei] |= 1u << fi;
            p.ext_val[ei][fi] = word;
            sc.pop();
        }
        sc.pop();
    }
    return true;
}

}  // namespace

const FabricTier& fabric_tier(uint32_t index) { return kTiers[index < MIYURA_RIG_FABRIC_COUNT ? index : 0u]; }

SheetCompliance sheet_compliance(const Preset& p) {
    const FabricTier& f = fabric_tier(p.fabric);
    return {p.warp_compliance >= 0.0f ? p.warp_compliance : f.warp_compliance,
            p.weft_compliance >= 0.0f ? p.weft_compliance : f.weft_compliance,
            p.shear_compliance >= 0.0f ? p.shear_compliance : f.shear_compliance,
            p.bend_compliance >= 0.0f ? p.bend_compliance : f.bend_compliance};
}

int32_t find_fabric_tier(const std::string& name) {
    for (uint32_t i = 0; i < MIYURA_RIG_FABRIC_COUNT; ++i)
        if (name == kTiers[i].name) return static_cast<int32_t>(i);
    return -1;
}

int32_t PresetSet::find(const std::string& name) const {
    for (size_t i = 0; i < presets.size(); ++i)
        if (presets[i].name == name) return static_cast<int32_t>(i);
    return -1;
}

bool load_preset_set(const json::Value& doc, PresetSet& out, Error& err) {
    Schema sc(err);
    err = Error();
    err.object_kind = OBJ_DOCUMENT;
    out = PresetSet();
    if (!sc.object(doc)) return false;

    // Version first: a v1 document (or a missing field) is reported as an unsupported version, not as a field error.
    const json::Value* ver = doc.find("schema_version");
    if (!ver) return sc.fail_key(CODE_UNSUPPORTED_SCHEMA_VERSION, "schema_version", &doc);
    sc.push("schema_version");
    uint64_t vnum = 0;
    if (ver->type != json::Type::Number || !ver->as_uint64(vnum) || vnum != 2)
        return sc.fail(CODE_UNSUPPORTED_SCHEMA_VERSION, ver);
    sc.pop();

    if (!sc.known_fields(doc, {"schema_version", "presets"})) return false;
    const json::Value* arr = sc.require(doc, "presets");
    if (!arr) return false;
    sc.push("presets");
    if (!sc.array(*arr)) return false;
    if (arr->arr.size() > kMaxPresets) return sc.fail(CODE_LIMIT_EXCEEDED, arr);
    for (size_t i = 0; i < arr->arr.size(); ++i) {
        const json::Value& pv = arr->arr[i];
        sc.push_index(i);
        err.object_kind = OBJ_PRESET;
        err.object_index = static_cast<int32_t>(i);
        if (!sc.object(pv)) return false;
        if (!sc.known_fields(pv, {"name", "label", "solver_kind", "category", "fabric_tier", "chain", "nodes",
                                   "sheet", "extensions"})) return false;
        Preset p;
        const json::Value* f = sc.require(pv, "name");
        if (!f) return false;
        sc.push("name");
        if (!sc.string(*f, p.name, 255, true)) return false;
        for (const Preset& prev : out.presets)
            if (prev.name == p.name) return sc.fail(CODE_DUPLICATE_NAME, f);
        sc.pop();
        if ((f = pv.find("label")) != nullptr) {
            sc.push("label");
            if (!sc.string(*f, p.label, 255, false)) return false;
            sc.pop();
        }
        f = sc.require(pv, "solver_kind");
        if (!f) return false;
        sc.push("solver_kind");
        std::string kind;
        if (!sc.string(*f, kind, 64, true)) return false;
        uint32_t k = MIYURA_RIG_SOLVER_COUNT;
        for (uint32_t s = 0; s < MIYURA_RIG_SOLVER_COUNT; ++s)
            if (kind == kSolverNames[s]) k = s;
        if (k == MIYURA_RIG_SOLVER_COUNT) return sc.fail(CODE_BAD_ENUM, f);
        p.solver_kind = k;
        sc.pop();
        p.category = category_from_solver(k);
        if ((f = pv.find("category")) != nullptr) {
            sc.push("category");
            std::string cname;
            if (!sc.string(*f, cname, 64, true)) return false;
            const int32_t ci = find_category(cname);
            if (ci < 0) return sc.fail(CODE_BAD_ENUM, f);
            p.category = static_cast<uint32_t>(ci);
            p.category_explicit = true;
            sc.pop();
        }

        p.fabric = MIYURA_RIG_FABRIC_NONE;
        if ((f = pv.find("fabric_tier")) != nullptr) {
            sc.push("fabric_tier");
            std::string fname;
            if (!sc.string(*f, fname, 64, true)) return false;
            const int32_t fi = find_fabric_tier(fname);
            if (fi < 0) return sc.fail(CODE_BAD_ENUM, f);
            p.fabric = static_cast<uint32_t>(fi);
            sc.pop();
        }
        const bool cloth = is_cloth(k);
        if (cloth && p.fabric == MIYURA_RIG_FABRIC_NONE) return sc.fail_key(CODE_MISSING_REQUIRED, "fabric_tier", &pv);
        if (k == MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY && p.fabric != MIYURA_RIG_FABRIC_NONE)
            return sc.fail_key(CODE_BAD_ENUM, "fabric_tier", &pv);

        // defaults
        p.node_radius.is_constant = true;
        p.node_radius.value = 0.01f;
        p.node_mass.is_constant = true;
        p.node_mass.value = 1.0f;
        p.stiffness_mul.is_constant = p.damping_mul.is_constant = p.gravity_mul.is_constant = true;
        p.stiffness_mul.value = p.damping_mul.value = p.gravity_mul.value = 1.0f;
        if (p.fabric != MIYURA_RIG_FABRIC_NONE) {
            const FabricTier& ft = fabric_tier(p.fabric);
            p.damping_rate = ft.damping_rate;
            p.sheet_damping_rate = ft.damping_rate;
            p.aero_drag = ft.aero_drag;
            p.aero_lift = ft.aero_lift;
        }
        if (k == MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET) {
            p.edge_anti_curl = true;
            p.edge_bend_boost = 2.2f;
        }
        if ((f = pv.find("chain")) != nullptr) {
            if (cloth) return sc.fail_key(CODE_UNKNOWN_FIELD, "chain", f);
            sc.push("chain");
            if (!load_chain_block(sc, *f, p)) return false;
            sc.pop();
        }
        if ((f = pv.find("nodes")) != nullptr) {
            if (cloth) return sc.fail_key(CODE_UNKNOWN_FIELD, "nodes", f);
            sc.push("nodes");
            if (!load_nodes_block(sc, *f, p)) return false;
            sc.pop();
        }
        if ((f = pv.find("sheet")) != nullptr) {
            if (!cloth) return sc.fail_key(CODE_UNKNOWN_FIELD, "sheet", f);
            sc.push("sheet");
            if (!load_sheet_block(sc, *f, p)) return false;
            sc.pop();
        }
        if ((f = pv.find("extensions")) != nullptr) {
            sc.push("extensions");
            if (!load_extensions_block(sc, *f, p)) return false;
            sc.pop();
        }
        json::canonical(pv, p.canon);
        out.presets.push_back(std::move(p));
        sc.pop();
    }
    sc.pop();
    err = Error();
    return true;
}

}  // namespace miyura_rig
