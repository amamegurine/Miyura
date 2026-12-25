// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <map>
#include <string>
#include <vector>

#include "build/asset_v3_io.h"
#include "text/names.h"

namespace miyura_rig {

uint32_t bind_asset_bones(const Skeleton& sk, const std::vector<std::string>& names, BoneBinding& out) {
    out = BoneBinding();
    struct Hits {
        uint32_t asset = 0, host = 0;  // how many names / bones have the key
        int32_t bone = -1;             // the last such host bone
    };
    std::map<std::string, Hits> keys;  // filled when the first name is missing
    for (size_t i = 0; i < names.size(); ++i) {
        out.failed = i;
        int32_t found = -1;
        for (size_t b = 0; b < sk.bones.size(); ++b) {
            if (sk.bones[b].name != names[i]) continue;
            if (found >= 0) {
                out.host_bone = static_cast<int32_t>(b);
                return CODE_ASSET_BONE_AMBIGUOUS;
            }
            found = static_cast<int32_t>(b);
        }
        if (found < 0) {
            if (keys.empty()) {
                for (const std::string& n : names) ++keys[canonical_bone_key(n)].asset;
                for (size_t b = 0; b < sk.bones.size(); ++b) {
                    Hits& h = keys[canonical_bone_key(sk.bones[b].name)];
                    ++h.host;
                    h.bone = static_cast<int32_t>(b);
                }
            }
            const std::string key = canonical_bone_key(names[i]);
            const Hits& h = keys[key];
            if (key.empty() || h.host == 0u) return CODE_ASSET_BONE_NOT_FOUND;
            if (h.host > 1u || h.asset > 1u) {
                out.host_bone = h.bone;
                return CODE_ASSET_BONE_AMBIGUOUS;
            }
            found = h.bone;
            ++out.by_key;
        }
        out.host.push_back(static_cast<uint32_t>(found));
    }
    return CODE_NONE;
}

}  // namespace miyura_rig
