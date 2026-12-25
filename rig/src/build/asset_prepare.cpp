// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <string>
#include <vector>

#include "build/build.h"
#include "topo/context.h"

namespace miyura_rig {

bool asset_prepare_chains(Context& c, Error& err) {
    err = Error();
    if (!c.has_asset) {
        err.code = CODE_WRONG_STATE;
        return false;
    }
    const size_t n = c.skel.bones.size();
    auto bone_of = [&](const std::string& name) -> int32_t {
        for (size_t i = 0; i < n; ++i)
            if (c.skel.bones[i].name == name) return static_cast<int32_t>(i);
        return -1;
    };
    c.ov = Overrides();
    // v2 assets: declared chains are walked as given and keep their weightless end bones when the asset skeleton has
    // them (the v3 compact form records the cut end bones and the tail bone).
    c.ov.only_declared = true;
    std::vector<uint32_t> roots;
    for (const AssetChain& a : c.asset_chains) {
        const int32_t b = bone_of(a.root_name);
        if (b < 0) {
            err.code = CODE_ASSET_BONE_NOT_FOUND;
            err.object_kind = OBJ_BONE;
            return false;
        }
        roots.push_back(static_cast<uint32_t>(b));
        c.ov.add_roots.push_back(static_cast<uint32_t>(b));
        if (!a.preset.empty()) c.ov.preset.push_back({static_cast<uint32_t>(b), c.presets.find(a.preset)});
        if (!a.collision) c.ov.collision_disabled.push_back(static_cast<uint32_t>(b));
    }
    classify_body(c.skel, c.skin, c.up, c.frame, c.ov.only_declared);
    c.classified = true;
    discover_chains(c.skel, c.frame, c.has_rules ? &c.rules : nullptr, true, c.presets, c.ov, c.chains);
    c.has_chains = true;

    // explicit colliders
    c.colliders.clear();
    for (const AssetCollider& a : c.asset_colliders) {
        Collider k;
        k.bone_a = bone_of(a.bone);
        k.bone_b = k.bone_a;
        k.a = a.a;
        k.b = a.b;
        k.fit_radius = a.radius;
        k.margin = 0.0;
        k.effective = a.radius;
        k.zone = a.zone;
        k.source = MIYURA_RIG_COLLIDER_SOURCE_ASSET;
        k.core_flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM;
        if (a.zone == MIYURA_RIG_ZONE_LAYER_FOREARM_HAND || a.zone == MIYURA_RIG_ZONE_LAYER_UPPER_ARM)
            k.core_flags |= MIYURA_COLL_FLAG_SWEPT_CCD;
        c.colliders.push_back(k);
    }
    return true;
}

}  // namespace miyura_rig
