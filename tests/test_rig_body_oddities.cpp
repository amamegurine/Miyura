// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <string>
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

// the live chain that drives `bone`, by the name of its root; "" = none
std::string driven_by(hs::Harness& h, const std::string& bone) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    const int want = h.human.rig.find(bone);
    CHECK(want >= 0);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (ci.skip_reason != MIYURA_RIG_SKIP_NONE) continue;
        std::vector<uint32_t> b(ci.bone_count, 0u);
        size_t nb = 0;
        CHECK_EQ(miyura_rig_get_chain_bones(h.ctx, c, b.data(), b.size(), &nb), MIYURA_RIG_OK);
        for (uint32_t x : b)
            if (static_cast<int>(x) == want) return h.human.rig.names[ci.root_bone];
    }
    return std::string();
}

// A strand of 6 cm bones with these names; a name that starts with '-' gets no skin.
void named_strand(hs::Human& hu, int parent, float x, const std::vector<std::string>& names) {
    float y = 1.50f;
    for (const std::string& s : names) {
        const bool bare = s[0] == '-';
        parent = hu.rig.add(bare ? s.substr(1) : s, parent, x, y, -0.12f, x, y - 0.06f, -0.12f);
        if (!bare) hu.rig.skin_ring(parent, 0.005f, 1, 4);
        y -= 0.06f;
    }
}

hs::Human named_human() {
    hs::HumanOptions o;
    o.twintail = o.ribbons = o.skirt = false;
    return hs::make_human(o);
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

// "root" and "offset" keep a bone out of the physics, "hair" and "skirt" put it in. Holding such a bone back must not cost
// the strand its physics.
TEST(a_root_over_a_single_bone_joins_the_strand) {
    hs::Human hu = named_human();
    named_strand(hu, hu.head_bone, -0.05f, {"-Hair_Root", "Hair_A_1"});
    named_strand(hu, hu.head_bone, 0.05f, {"-HairB_Root", "Hair_B_1", "Hair_B_2", "Hair_B_3"});  // stands without its root
    hs::Harness h;
    CHECK(h.build(hu));
    CHECK(driven_by(h, "Hair_A_1") == "Hair_Root");
    CHECK(driven_by(h, "Hair_B_1") == "Hair_B_1" && driven_by(h, "Hair_B_3") == "Hair_B_1");
    CHECK(driven_by(h, "HairB_Root").empty());
}

TEST(offset_bones_inside_a_strand_do_not_cut_it) {
    // EX_ bones carry the skin, an offset bone sits before each of them (character models of a rhythm game)
    for (bool skin : {true, false}) {
        hs::Human hu = named_human();
        named_strand(hu, hu.head_bone, 0.0f, {"-Back_hair_01_offset", "EX_Back_hair_01", "-Back_hair_02_offset", "EX_Back_hair_02",
                                              "-Back_hair_03_offset", "EX_Back_hair_03"});
        if (!skin) {  // unknown weights: the same strand
            hu.rig.skin_pos.clear();
            hu.rig.skin_off.assign(1, 0u);
            hu.rig.skin_bone.clear();
            hu.rig.skin_w.clear();
        }
        hs::Harness h;
        CHECK(h.build(hu));
        for (const char* b : {"EX_Back_hair_01", "Back_hair_02_offset", "EX_Back_hair_02", "Back_hair_03_offset", "EX_Back_hair_03"})
            CHECK(driven_by(h, b) == "EX_Back_hair_01");
        CHECK(driven_by(h, "Back_hair_01_offset").empty());
    }
}

TEST(a_skinned_offset_bone_is_part_of_the_garment) {
    hs::Human hu = named_human();
    const float down[3] = {0.0f, -1.0f, 0.0f};
    for (int c = 0; c < 8; ++c) {
        const float a = 6.2831853f * (static_cast<float>(c) + 0.5f) / 8.0f, x = 0.17f * std::cos(a), z = 0.17f * std::sin(a);
        const std::string col = "Skirt_" + std::string(1, static_cast<char>('A' + c));
        const int top = hu.rig.add(col + "_Offset", hu.hips, x, 0.98f, z, x, 0.92f, z);
        hu.rig.skin_ring(top, 0.005f, 1, 4);
        const float root[3] = {x, 0.92f, z};
        hs::add_chain(hu.rig, col, top, root, down, 0.10f, 3);
    }
    hs::Harness h;
    CHECK(h.build(hu));
    for (const char* b : {"Skirt_A_Offset", "Skirt_A_00", "Skirt_A_02"}) CHECK(driven_by(h, b) == "Skirt_A_Offset");
    CHECK(driven_by(h, "Skirt_H_02") == "Skirt_H_Offset");
}

TEST(controls_named_after_a_strand_stay_controls) {
    hs::Human hu = named_human();
    named_strand(hu, hu.head_bone, 0.0f, {"Hair_1", "Hair_2", "Hair_3", "-Hair_IK"});         // a goal at the tip
    named_strand(hu, hu.head_bone, 0.1f, {"-Hair_Target", "-Hair_Target_end_ik"});            // goals of their own
    named_strand(hu, hu.head_bone, -0.1f, {"-Hair_Ctrl", "Hair_L_1", "Hair_L_2", "Hair_L_3"});  // a handle above a strand
    for (bool skin : {true, false}) {
        hs::Human x = hu;
        if (!skin) {
            x.rig.skin_pos.clear();
            x.rig.skin_off.assign(1, 0u);
            x.rig.skin_bone.clear();
            x.rig.skin_w.clear();
        }
        hs::Harness h;
        CHECK(h.build(x));
        CHECK(driven_by(h, "Hair_3") == "Hair_1" && driven_by(h, "Hair_L_3") == "Hair_L_1");
        for (const char* b : {"Hair_IK", "Hair_Target", "Hair_Target_end_ik", "Hair_Ctrl"}) CHECK(driven_by(h, b).empty());
    }
}

// A body exported in loose pieces is not recognized. Nothing then says which bones are hair and which are shins and fingers,
// unless a name does: without one (or with the names switched off) no bone may become physics by itself.
TEST(an_unrecognized_body_does_not_turn_into_chains) {
    for (bool hair : {false, true}) {
        hs::Human hu;
        hs::Rig& r = hu.rig;
        const float down[3] = {0.0f, -1.0f, 0.0f}, out[3] = {1.0f, 0.0f, 0.0f};
        const float hip[3] = {0.1f, 0.9f, 0.0f}, arm[3] = {0.2f, 1.4f, 0.0f}, finger[3] = {0.7f, 1.4f, 0.02f}, top[3] = {0.0f, 1.6f, -0.1f};
        const int torso = r.add("torso", -1, 0.0f, 1.0f, 0.0f, 0.0f, 1.4f, 0.0f);
        r.skin_ring(torso, 0.1f);
        hs::add_chain(r, "shin", -1, hip, down, 0.4f, 2, false, 0.05f);
        hs::add_chain(r, "forearm", -1, arm, out, 0.25f, 2, false, 0.04f);
        hs::add_chain(r, "finger", -1, finger, out, 0.03f, 3);
        const int strand = hs::add_chain(r, hair ? "hair" : "part", -1, top, down, 0.1f, 4)[0];
        for (uint32_t flags : {0u, static_cast<uint32_t>(MIYURA_RIG_DISCOVER_STRIP_NAMES)}) {
            hs::Harness h;
            const bool found = hair && flags == 0u;
            CHECK_EQ(h.build(hu, flags), found);
            uint32_t n = 99;
            CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
            CHECK_EQ(n, found ? 1u : 0u);
            if (found) CHECK_EQ(chain_length(h, strand), 4u);
            else CHECK_EQ(h.status, MIYURA_RIG_ERR_NO_CHAINS);
            // a root the user names is taken either way
            CHECK_EQ(miyura_rig_manual_add_chain_root(h.ctx, static_cast<uint32_t>(strand)), MIYURA_RIG_OK);
            CHECK_EQ(miyura_rig_discover_chains(h.ctx, flags, &h.err), MIYURA_RIG_OK);
            MiyuraRigBuildOptions bo{};
            bo.struct_size = sizeof bo;
            CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
            CHECK_EQ(chain_length(h, strand), 4u);
        }
    }
}

TFW_MAIN()
