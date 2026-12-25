// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"

namespace {

hs::Human base_human() {
    hs::HumanOptions o;
    o.anonymous = true;
    return hs::make_human(o);
}

std::vector<MiyuraRigDiagCollider> colliders(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    for (auto& r : v) r.struct_size = sizeof r;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
const MiyuraRigDiagCollider* of_bone(const std::vector<MiyuraRigDiagCollider>& v, int bone) {
    for (const auto& c : v)
        if (c.bone_a == bone) return &c;
    return nullptr;
}
// bones of the chain rooted at `bone`, 0 = no such chain
uint32_t chain_length(hs::Harness& h, int bone) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) return ci.bone_count;
    }
    return 0;
}

}  // namespace

TEST(sash_ends_on_the_spine_are_no_legs) {
    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    const int spine = hu.core[1];
    const float down[3] = {0.0f, -1.0f, 0.0f};
    std::vector<int> sashes;
    for (float x : {-0.17f, 0.17f}) {
        const float top[3] = {x, 1.00f, 0.08f};
        sashes.push_back(hs::add_chain(r, "", spine, top, down, 0.14f, 5)[0]);  // ends well above the feet
    }
    hs::Harness h;
    CHECK(h.build(hu));
    const auto v = colliders(h);
    CHECK(of_bone(v, h.human.hips) != nullptr);
    for (size_t side = 0; side < 2; ++side) CHECK(of_bone(v, h.human.core[6 + 6 * side]) != nullptr);  // upper legs
    for (int b : sashes) {
        CHECK(of_bone(v, b) == nullptr);
        CHECK_EQ(chain_length(h, b), 5u);
    }
}

TEST(mount_beside_the_head_is_not_the_head) {
    hs::Human hu = base_human();
    hs::Rig& r = hu.rig;
    const int upper_chest = hu.core[3];
    const float up[3] = {0.0f, 1.0f, 0.0f}, at[3] = {0.17f, 1.45f, -0.05f};
    const std::vector<int> mount = hs::add_chain(r, "", upper_chest, at, up, 0.28f, 2);  // tops the head
    hs::Harness h;
    CHECK(h.build(hu));
    const auto v = colliders(h);
    const MiyuraRigDiagCollider* head = of_bone(v, h.human.head_bone);
    CHECK(head != nullptr && head->zone_layer_mask == MIYURA_RIG_ZONE_LAYER_HEAD);
    for (int b : mount) CHECK(of_bone(v, b) == nullptr);
}

TEST(tip_marks_on_every_bone_say_nothing) {
    hs::Human hu = base_human();
    hu.rig.bone_flags.assign(hu.rig.names.size(), MIYURA_RIG_BONE_IS_END);
    hs::Harness h;
    CHECK(h.build(hu));
    for (int b : h.human.skirt_roots) CHECK_EQ(chain_length(h, b), 5u);
    CHECK_EQ(chain_length(h, h.human.twintails[0][0]), 9u);
}

TEST(a_few_tip_marks_still_end_a_chain) {
    hs::Human hu = base_human();
    hu.rig.bone_flags.assign(hu.rig.names.size(), 0u);
    hu.rig.bone_flags[static_cast<size_t>(hu.twintails[0][4])] = MIYURA_RIG_BONE_IS_END;
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK_EQ(chain_length(h, h.human.twintails[0][0]), 4u);
    CHECK_EQ(chain_length(h, h.human.twintails[1][0]), 9u);
}

TFW_MAIN()
