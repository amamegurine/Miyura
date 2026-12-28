// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstring>

#include "build/asset_v3.h"
#include "build/build.h"
#include "schema/ext_registry.h"

namespace miyura_rig {

#define MYR_AF(T, f, k, n) {#f, static_cast<uint32_t>(offsetof(T, f)), k, n, 0u, 0u}
#define MYR_AF_WITH(T, f, k, bit) {#f, static_cast<uint32_t>(offsetof(T, f)), k, 1, bit, static_cast<uint32_t>(offsetof(T, flags))}

namespace {

const AssetField kChain[] = {
    MYR_AF(MiyuraChainDesc, solver_profile, AF_U32, 1),
    MYR_AF(MiyuraChainDesc, flags, AF_U32, 1),
    MYR_AF(MiyuraChainDesc, root_transform_slot, AF_I32, 1),
    MYR_AF(MiyuraChainDesc, ref_frame_slot, AF_I32, 1),
    MYR_AF(MiyuraChainDesc, collision_layer_mask, AF_U32, 1),
    MYR_AF(MiyuraChainDesc, sheet_guard_mask, AF_U32, 1),
    MYR_AF(MiyuraChainDesc, stiffness_rate, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, damping_rate, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, gravity_scale, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, root_linear_inertia_scale, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, root_angular_inertia_scale, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, wetness, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, aero_drag, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, aero_lift, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, wind_response, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, max_speed_mps, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, root_exit_margin, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, angle_limit_softness, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, pin_blend_weight, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, node_exclude_global_mask, AF_U64, 1),
    MYR_AF(MiyuraChainDesc, side_history_normal, AF_F32, 3),
    MYR_AF(MiyuraChainDesc, side_history_threshold, AF_F32, 1),
    MYR_AF(MiyuraChainDesc, ref_frame_inertia_blend, AF_F32, 1),
    MYR_AF_WITH(MiyuraChainDesc, air_follow, AF_F32, MIYURA_CHAIN_FLAG_MOVING_BODY),
    MYR_AF_WITH(MiyuraChainDesc, stiffness_length, AF_F32, MIYURA_CHAIN_FLAG_MOVING_BODY),
    MYR_AF_WITH(MiyuraChainDesc, air_damping, AF_F32, MIYURA_CHAIN_FLAG_MOVING_BODY),
};
const AssetField kNode[] = {
    MYR_AF(MiyuraChainNodeDesc, flags, AF_U32, 1),
    MYR_AF(MiyuraChainNodeDesc, rest_local_pos, AF_F32, 3),
    MYR_AF(MiyuraChainNodeDesc, bone_length, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, mass, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, radius, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, stiffness_mul, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, damping_mul, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, gravity_mul, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, cone_limit_pos_x, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, cone_limit_neg_x, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, cone_limit_pos_z, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, cone_limit_neg_z, AF_F32, 1),
    MYR_AF(MiyuraChainNodeDesc, max_angular_speed, AF_F32, 1),
    MYR_AF_WITH(MiyuraChainNodeDesc, guard_radius, AF_F32, MIYURA_NODE_FLAG_GUARD_RADIUS),
};
const AssetField kOverride[] = {
    MYR_AF(MiyuraColliderOverride, collider_index, AF_U32, 1),
    MYR_AF(MiyuraColliderOverride, flags, AF_U32, 1),
    MYR_AF(MiyuraColliderOverride, radius_scale, AF_F32, 1),
    MYR_AF(MiyuraColliderOverride, node_exclude_mask, AF_U64, 1),
    MYR_AF(MiyuraColliderOverride, min_node_index, AF_U32, 1),
};
const AssetField kSheet[] = {
    MYR_AF(MiyuraSheetDesc, topology_kind, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, binding_mode, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, subdiv_level, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, flags, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, col_count, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, row_count, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, xpbd_iterations, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, root_transform_slot, AF_I32, 1),
    MYR_AF(MiyuraSheetDesc, ref_frame_slot, AF_I32, 1),
    MYR_AF(MiyuraSheetDesc, collision_layer_mask, AF_U32, 1),
    MYR_AF(MiyuraSheetDesc, area_density, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, warp_compliance, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, weft_compliance, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, shear_compliance, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, bend_compliance, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, edge_bend_boost, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, damping_rate, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, aero_drag, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, aero_lift, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, gravity_scale, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, root_linear_inertia_scale, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, root_angular_inertia_scale, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, thickness, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, surface_friction, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, wind_response, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, pin_blend_weight, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, max_speed_mps, AF_F32, 1),
    MYR_AF(MiyuraSheetDesc, ref_frame_inertia_blend, AF_F32, 1),
    MYR_AF_WITH(MiyuraSheetDesc, air_follow, AF_F32, MIYURA_SHEET_FLAG_MOVING_BODY),
};
const AssetField kAttach[] = {
    MYR_AF(MiyuraSheetColumnAttach, transform_slot, AF_I32, 1),
    MYR_AF(MiyuraSheetColumnAttach, flags, AF_U32, 1),
    MYR_AF(MiyuraSheetColumnAttach, root_in_slot_rest, AF_F32, 16),
};
const AssetField kCollider[] = {
    MYR_AF(MiyuraColliderDesc, kind, AF_U32, 1),
    MYR_AF(MiyuraColliderDesc, flags, AF_U32, 1),
    MYR_AF(MiyuraColliderDesc, layer_mask, AF_U32, 1),
    MYR_AF(MiyuraColliderDesc, transform_slot, AF_I32, 1),
    MYR_AF(MiyuraColliderDesc, p0, AF_F32, 3),
    MYR_AF(MiyuraColliderDesc, p1, AF_F32, 3),
    MYR_AF(MiyuraColliderDesc, radii, AF_F32, 3),
    MYR_AF(MiyuraColliderDesc, barrier_width, AF_F32, 1),
    MYR_AF(MiyuraColliderDesc, barrier_stiffness, AF_F32, 1),
    MYR_AF(MiyuraColliderDesc, surface_friction, AF_F32, 1),
    MYR_AF(MiyuraColliderDesc, one_sided_margin, AF_F32, 1),
    MYR_AF(MiyuraColliderDesc, outward_hint, AF_F32, 3),
};

template <size_t N>
AssetFieldTable table(const AssetField (&f)[N]) {
    return AssetFieldTable{f, static_cast<uint32_t>(N)};
}

}  // namespace

#undef MYR_AF
#undef MYR_AF_WITH

const AssetFieldTable& asset_chain_fields() { static const AssetFieldTable t = table(kChain); return t; }
const AssetFieldTable& asset_node_fields() { static const AssetFieldTable t = table(kNode); return t; }
const AssetFieldTable& asset_override_fields() { static const AssetFieldTable t = table(kOverride); return t; }
const AssetFieldTable& asset_sheet_fields() { static const AssetFieldTable t = table(kSheet); return t; }
const AssetFieldTable& asset_attach_fields() { static const AssetFieldTable t = table(kAttach); return t; }
const AssetFieldTable& asset_collider_fields() { static const AssetFieldTable t = table(kCollider); return t; }

void put_f32(std::string& o, float v, bool hex) {
    char b[48];
    if (!hex) {
        const std::to_chars_result r = std::to_chars(b, b + sizeof b, v);
        o.append(b, r.ptr);
        return;
    }
    o += '"';
    if (std::signbit(v)) o += '-';
    o += "0x";
    const std::to_chars_result r = std::to_chars(b, b + sizeof b, std::fabs(v), std::chars_format::hex);
    o.append(b, r.ptr);
    o += '"';
}

void put_f64(std::string& o, double v) {
    char b[48];
    const std::to_chars_result r = std::to_chars(b, b + sizeof b, v);
    o.append(b, r.ptr);
}

bool parse_hex_f32(const std::string& s, float& out) {
    size_t i = 0;
    bool neg = false;
    if (i < s.size() && s[i] == '-') {
        neg = true;
        ++i;
    }
    if (s.size() < i + 3 || s[i] != '0' || (s[i + 1] != 'x' && s[i + 1] != 'X')) return false;
    i += 2;
    if (s[i] == '-' || s[i] == '+') return false;
    const char* b = s.data() + i;
    const char* e = s.data() + s.size();
    float v = 0.0f;
    const std::from_chars_result r = std::from_chars(b, e, v, std::chars_format::hex);
    if (r.ec != std::errc() || r.ptr != e || !std::isfinite(v)) return false;
    out = neg ? -v : v;
    return true;
}

bool parse_f64_at(const char* src, size_t len, const json::Value& v, double& out) {
    if (v.type != json::Type::Number || v.offset >= len) return false;
    const char* b = src + v.offset;
    const std::from_chars_result r = std::from_chars(b, src + len, out);
    return r.ec == std::errc() && std::isfinite(out);
}

void put_json_string(std::string& o, const std::string& s) {
    o += '"';
    for (unsigned char ch : s) {
        switch (ch) {
            case '"': o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n"; break;
            case '\r': o += "\\r"; break;
            case '\t': o += "\\t"; break;
            case '\b': o += "\\b"; break;
            case '\f': o += "\\f"; break;
            default:
                if (ch < 0x20) {
                    static const char* hx = "0123456789abcdef";
                    o += "\\u00";
                    o += hx[ch >> 4];
                    o += hx[ch & 15u];
                } else {
                    o += static_cast<char>(ch);
                }
        }
    }
    o += '"';
}

std::string hex_bytes(const uint8_t* p, size_t n) {
    static const char* hx = "0123456789abcdef";
    std::string s;
    s.reserve(n * 2u);
    for (size_t i = 0; i < n; ++i) {
        s += hx[p[i] >> 4];
        s += hx[p[i] & 15u];
    }
    return s;
}

bool asset_model_digests(const BuiltModel& m0, MiyuraDigestSet& out, Error& err) {
    BuiltModel m = m0;  // own copy: the descriptors point at its arrays
    rebind_model(m);
    MiyuraModelDesc desc;
    fill_model_desc(m, 0u, nullptr, desc);
    MiyuraExtensionSelect sel[kRigExtCount];
    MiyuraExtensionParams items[kRigExtCount];
    ext_param_items(m, sel, items);
    MiyuraExtensionParamSet set{};
    set.struct_size = sizeof set;
    set.count = static_cast<uint32_t>(m.ext.size());
    set.items = items;
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.extension_count = set.count;
    ci.extensions = set.count ? sel : nullptr;
    ci.model = &desc;
    ci.ext_params = set.count ? &set : nullptr;
    out = MiyuraDigestSet{};
    out.struct_size = sizeof out;
    const MiyuraStatus st = miyura_compute_digests(&ci, &out, nullptr);
    if (st != MIYURA_OK) {
        err = Error();
        err.code = core_detail_code(st, CODE_CORE_REJECTED);
        err.core_status = static_cast<int32_t>(st);
        err.object_kind = OBJ_MODEL;
        return false;
    }
    return true;
}

}  // namespace miyura_rig
