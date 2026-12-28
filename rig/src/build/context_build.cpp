// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <utility>

#include "build/build.h"
#include "fit/fit.h"

namespace miyura_rig {

bool context_build(Context& c, uint32_t flags, Error& err) {
    if (!c.has_chains) {
        err = Error();
        err.code = CODE_WRONG_STATE;
        err.object_kind = OBJ_MODEL;
        return false;
    }
    if (!(c.has_asset && !c.asset_colliders.empty()) && !c.fixed_colliders) {
        c.colliders.clear();
        fit_colliders(c.skel, c.skin, c.frame, c.chains, c.ov.only_declared, c.colliders);
        if (!c.ov.only_declared && c.frame.human) {
            const std::vector<uint8_t> leg = leg_bones(c.skel, c.frame);
            for (NativePrim& p : c.prims) p.leg = p.bone >= 0 && leg[static_cast<size_t>(p.bone)] != 0u;
        }
    }
    ModelInputs in;
    in.conv = &c.conv;
    in.sk = &c.skel;
    in.skin = &c.skin;
    in.fr = &c.frame;
    in.presets = &c.presets;
    std::vector<Collider> eff;  // fitted (or asset) colliders with the host overrides applied
    eff.reserve(c.colliders.size());
    for (const Collider& k0 : c.colliders) {
        Collider k = k0;
        const Context::ColliderOverride* o = nullptr;
        for (const Context::ColliderOverride& x : c.collider_ov)
            if (x.bone_a == k.bone_a && x.bone_b == k.bone_b && x.zone == k.zone) o = &x;
        if (o != nullptr) {
            if (o->flags & MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE) continue;
            if (o->flags & MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS) k.fit_radius = o->radius;
            if (o->flags & MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN) k.margin = o->margin;
            k.effective = k.fit_radius + k.margin;
            k.overridden = true;
        }
        eff.push_back(k);
    }
    std::vector<Collider> merged;  // native primitives and fitted colliders under the source mode
    std::vector<uint32_t> skipped;
    const bool plain = c.prims.empty() && (flags & (MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY | MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY)) == 0u;
    if (!plain) merge_collider_sources(c.prims, eff, c.skel, c.frame, flags, merged, skipped);
    in.colliders = plain ? &eff : &merged;
    in.up = c.up;
    in.flags = flags;
    in.ext = &c.ext;
    in.nominal_frame_dt = c.nominal_frame_dt;
    in.filters = &c.chain_filters;
    in.ref_bones = &c.ref_bones;
    in.x2_decl = &c.x2_decl;
    in.phys = &c.phys;
    in.pmx_layers = c.phys.active || c.fixed_pmx_layers;
    in.v2_asset = c.ov.only_declared;
    in.joint_links = c.fixed_joints ? &c.fixed_joint_links : nullptr;
    BuiltModel m;
    c.asset_mode = false;  // any build leaves asset mode
    if (!build_model(in, c.chains, m, err)) {
        c.built = false;
        c.model = BuiltModel();
        return false;
    }
    m.fit_skipped_bones = std::move(skipped);
    c.model = std::move(m);
    c.build_flags = flags;
    c.built = true;
    c.built_since_discovery = true;
    return true;
}

bool context_replace_presets(Context& c, PresetSet&& ps, bool& rebuilt, Error& err) {
    rebuilt = false;
    const bool was_built = c.built_since_discovery && c.has_chains;
    // Requested presets by name: they survive the reload when every name is still there.
    std::vector<int32_t> chain_new, ov_new;
    bool names_ok = was_built;
    if (names_ok) {
        auto remap = [&](int32_t old) -> int32_t {
            if (old < 0) return old;
            if (static_cast<size_t>(old) >= c.presets.presets.size()) return -2;
            const int32_t n = ps.find(c.presets.presets[static_cast<size_t>(old)].name);
            return n >= 0 ? n : -2;
        };
        for (const ChainTopo& t : c.chains) chain_new.push_back(remap(t.preset_index));
        for (const Overrides::Pre& p : c.ov.preset) ov_new.push_back(remap(p.preset));
        for (int32_t v : chain_new) names_ok = names_ok && v != -2;
        for (int32_t v : ov_new) names_ok = names_ok && v != -2;
    }
    c.presets = std::move(ps);
    c.has_presets = true;
    if (!names_ok) {  // first load, or a preset in use disappeared: start over from discovery
        c.ov.preset.clear();
        c.has_chains = false;
        c.chains.clear();
        c.built = false;
        c.built_since_discovery = false;
        c.model = BuiltModel();
        c.asset_mode = false;
        c.fixed_joints = false;
        c.fixed_pmx_layers = false;
        c.fixed_joint_links.clear();
        c.colliders.clear();
        c.fixed_colliders = false;
        return true;
    }
    for (size_t i = 0; i < c.chains.size(); ++i) c.chains[i].preset_index = chain_new[i];
    for (size_t i = 0; i < c.ov.preset.size(); ++i) c.ov.preset[i].preset = ov_new[i];
    rebuilt = true;
    return context_build(c, c.build_flags, err);
}

}  // namespace miyura_rig
