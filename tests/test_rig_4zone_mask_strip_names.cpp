// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <map>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"

namespace {

constexpr uint32_t kHead = MIYURA_RIG_ZONE_LAYER_HEAD;
constexpr uint32_t kTorso = MIYURA_RIG_ZONE_LAYER_TORSO_LEG;
constexpr uint32_t kUpper = MIYURA_RIG_ZONE_LAYER_UPPER_ARM;
constexpr uint32_t kFore = MIYURA_RIG_ZONE_LAYER_FOREARM_HAND;

hs::Human zoo(bool anonymous) {
    hs::HumanOptions o;
    o.anonymous = anonymous;
    o.twintail_bones = 3;  // short twin tails
    o.ribbon_bones = 3;    // short ribbons on the chest (0.15 m)
    o.long_hair = true;    // 10 bones, hangs below the waist
    hs::Human h = hs::make_human(o);
    // a short head accessory
    const float root[3] = {0.0f, 1.74f, 0.08f};
    const float down[3] = {0.0f, -1.0f, 0.0f};
    hs::add_chain(h.rig, "hairpin_C", h.head_bone, root, down, 0.03f, 2);
    // a long ribbon that hangs along the left forearm line
    const float r2[3] = {0.45f, 1.46f, 0.0f};
    hs::add_chain(h.rig, "ribbon_long_L", h.lower_arm_l, r2, down, 0.05f, 5);
    return h;
}

struct Snap {
    std::map<uint32_t, uint32_t> mask_by_root;       // chain root bone -> collision layer mask
    std::map<uint32_t, uint32_t> kind_by_root;       // chain root bone -> solver kind
    std::map<uint32_t, int32_t> sheet_by_root;
    std::vector<uint32_t> zone_hist = std::vector<uint32_t>(4, 0u);
    uint32_t colliders = 0;
};

Snap snapshot(hs::Harness& h) {
    Snap s;
    uint32_t nc = 0;
    miyura_rig_get_chain_count(h.ctx, &nc);
    for (uint32_t c = 0; c < nc; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof(ci);
        miyura_rig_get_chain_info(h.ctx, c, &ci);
        s.mask_by_root[ci.root_bone] = ci.collision_layer_mask;
        s.kind_by_root[ci.root_bone] = ci.solver_kind;
        s.sheet_by_root[ci.root_bone] = ci.sheet_index;
    }
    uint32_t n = 0;
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n);
    std::vector<MiyuraRigDiagCollider> cols(n);
    miyura_rig_get_diag_colliders(h.ctx, cols.data(), n, &n);
    s.colliders = n;
    for (const MiyuraRigDiagCollider& c : cols)
        for (int z = 0; z < 4; ++z)
            if (c.zone_layer_mask == (1u << z)) ++s.zone_hist[static_cast<size_t>(z)];
    return s;
}

}  // namespace

TEST(masks_follow_the_documented_rules) {
    hs::Harness h;
    const hs::Human human = zoo(false);
    CHECK(h.build(human));
    if (h.status != MIYURA_RIG_OK) return;
    const Snap s = snapshot(h);
    const hs::Rig& r = h.human.rig;
    auto root = [&](const char* name) { return static_cast<uint32_t>(r.find(name)); };

    CHECK_EQ(s.mask_by_root.at(root("twintail_R_00")), kHead | kTorso | kUpper);  // short hair: no forearm zone
    CHECK_EQ(s.kind_by_root.at(root("twintail_R_00")), MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
    CHECK_EQ(s.mask_by_root.at(root("back_hair_00")), kHead | kTorso | kUpper | kFore);  // long hair reaches the forearm
    CHECK_EQ(s.mask_by_root.at(root("ribbon_R_00")), kHead | kTorso | kUpper);           // short chest ribbon
    CHECK_EQ(s.kind_by_root.at(root("ribbon_R_00")), MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON);
    CHECK_EQ(s.mask_by_root.at(root("hairpin_C_00")), kHead | kTorso);  // semi-rigid pendant: head + torso only
    CHECK_EQ(s.kind_by_root.at(root("hairpin_C_00")), MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT);
    CHECK_EQ(s.mask_by_root.at(root("skirt_0_00")), MIYURA_RIG_ZONE_LAYER_ALL);  // cloth: all four zones
    CHECK(s.sheet_by_root.at(root("skirt_0_00")) == 0);
    CHECK_EQ(s.colliders, 18u);
}

TEST(long_hair_gets_a_distal_gate_on_forearm_colliders) {
    hs::Harness h;
    CHECK(h.build(zoo(false)));
    if (h.status != MIYURA_RIG_OK) return;
    uint32_t n = 0;
    miyura_rig_get_diag_collider_adjusts(h.ctx, nullptr, 0, &n);
    std::vector<MiyuraRigDiagColliderAdjust> rows(n);
    miyura_rig_get_diag_collider_adjusts(h.ctx, rows.data(), n, &n);
    uint32_t gated = 0, forearm_rows = 0;
    for (const MiyuraRigDiagColliderAdjust& a : rows) {
        if (a.zone_layer_mask != kFore || !(a.body_layer_mask & kFore)) continue;
        ++forearm_rows;
        if (a.filter_status == MIYURA_RIG_FILTER_MIN_NODE_GATED) {
            ++gated;
            CHECK(a.min_node_index >= 2u);
        }
    }
    CHECK(forearm_rows > 0u);
    CHECK(gated > 0u);
    // the 11-node back hair gates at max(2, 11 / 3) = 3
    bool three = false;
    for (const MiyuraRigDiagColliderAdjust& a : rows)
        if (a.filter_status == MIYURA_RIG_FILTER_MIN_NODE_GATED && a.min_node_index == 3u) three = true;
    CHECK(three);
}

TEST(forearm_colliders_are_skin_tight_and_swept) {
    hs::Harness h;
    CHECK(h.build(zoo(false)));
    if (h.status != MIYURA_RIG_OK) return;
    uint32_t n = 0;
    miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n);
    std::vector<MiyuraRigDiagCollider> cols(n);
    miyura_rig_get_diag_colliders(h.ctx, cols.data(), n, &n);
    uint32_t seen = 0;
    for (const MiyuraRigDiagCollider& c : cols) {
        if (c.zone_layer_mask != kFore) continue;
        ++seen;
        CHECK(c.inflation_margin >= 0.0f && c.inflation_margin <= 0.002f + 1.0e-6f);
        CHECK((c.flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_SWEPT_CCD) != 0u);
    }
    CHECK_EQ(seen, 4u);
}

TEST(strip_names_gives_the_same_masks_as_named_discovery) {
    hs::Harness named, anon;
    CHECK(named.build(zoo(false)));
    CHECK(anon.build(zoo(true), MIYURA_RIG_DISCOVER_STRIP_NAMES, 0u, true));
    if (named.status != MIYURA_RIG_OK || anon.status != MIYURA_RIG_OK) return;
    // the anonymous skeleton has identical topology, so bone indices line up one to one
    CHECK_EQ(named.human.rig.names.size(), anon.human.rig.names.size());
    const Snap a = snapshot(named), b = snapshot(anon);
    CHECK_EQ(a.colliders, b.colliders);
    for (size_t z = 0; z < 4; ++z) CHECK_EQ(a.zone_hist[z], b.zone_hist[z]);
    CHECK_EQ(a.mask_by_root.size(), b.mask_by_root.size());
    for (const auto& kv : a.mask_by_root) {
        auto it = b.mask_by_root.find(kv.first);
        CHECK(it != b.mask_by_root.end());
        if (it == b.mask_by_root.end()) continue;
        if (it->second != kv.second) std::printf("  root %u (%s): mask %u vs %u\n", kv.first, named.human.rig.names[kv.first].c_str(), kv.second, it->second);
        CHECK_EQ(it->second, kv.second);
        CHECK_EQ(b.kind_by_root.at(kv.first), a.kind_by_root.at(kv.first));
        CHECK_EQ(b.sheet_by_root.at(kv.first), a.sheet_by_root.at(kv.first));
    }
}

TEST(strip_names_ignores_misleading_names) {
    // Bone names claim "skirt" for hair and "hair" for the skirt; with STRIP_NAMES geometry alone decides.
    hs::HumanOptions o;
    hs::Human hu = hs::make_human(o);
    for (std::string& n : hu.rig.names) {
        if (n.rfind("skirt_", 0) == 0) n = "hair_" + n;
        else if (n.rfind("twintail_", 0) == 0) n = "skirt_" + n;
    }
    hs::Harness h;
    CHECK(h.build(hu, MIYURA_RIG_DISCOVER_STRIP_NAMES));
    if (h.status != MIYURA_RIG_OK) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof(mc);
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    CHECK_EQ(mc.sheet_count, 1u);
    const Snap s = snapshot(h);
    CHECK_EQ(s.kind_by_root.at(static_cast<uint32_t>(h.human.rig.find("skirt_twintail_R_00"))), MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY);
    CHECK_EQ(s.kind_by_root.at(static_cast<uint32_t>(h.human.rig.find("hair_skirt_0_00"))), MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING);
}

TEST(split_pelvis_with_parallel_legs_twists_ik_and_flags_matches_strip_names) {
    // Pure-topology split-pelvis humanoid: root -> center -> groove -> waist -> {spine..head, lower_body -> {leg_ik, leg_def, 12x skirt}},
    // floor foot-IK targets on root, clavicle + twist helpers + terminal fingers on arms, and HAS_ANIMATION / HAS_CONSTRAINT / IS_END flags.
    auto make_split = [](bool anon) {
        hs::Human h;
        hs::Rig& r = h.rig;
        r.anonymous = anon;
        std::vector<uint32_t> flags;
        auto addb = [&](const std::string& nm, int par, float hx, float hy, float hz, float tx, float ty, float tz, uint32_t fl = 0u) {
            const int id = r.add(nm, par, hx, hy, hz, tx, ty, tz);
            flags.push_back(fl);
            return id;
        };
        const int root = addb("root_all", -1, 0.0f, 0.0f, 0.0f, 0.0f, 0.80f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int center = addb("center", root, 0.0f, 0.80f, 0.0f, 0.0f, 0.84f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int groove = addb("groove", center, 0.0f, 0.84f, 0.0f, 0.0f, 0.92f, 0.0f);
        const int waist = addb("waist", groove, 0.0f, 0.92f, 0.0f, 0.0f, 0.94f, 0.0f);
        const int lower = addb("lower_body", waist, 0.0f, 0.92f, 0.0f, 0.0f, 0.84f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        h.hips = lower;
        const int spine = addb("upper_body", waist, 0.0f, 0.95f, 0.0f, 0.0f, 1.15f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        h.chest = addb("upper_body2", spine, 0.0f, 1.15f, 0.0f, 0.0f, 1.38f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int neck = addb("neck", h.chest, 0.0f, 1.38f, 0.0f, 0.0f, 1.46f, 0.0f);
        h.head_bone = addb("head", neck, 0.0f, 1.46f, 0.0f, 0.0f, 1.66f, 0.0f, MIYURA_RIG_BONE_HAS_ANIMATION);
        r.skin_ring(lower, 0.13f);
        r.skin_ring(spine, 0.12f);
        r.skin_ring(h.chest, 0.13f);
        r.skin_ring(neck, 0.05f);
        r.skin_ring(h.head_bone, 0.09f);

        for (int s = -1; s <= 1; s += 2) {
            const float x = 0.085f * static_cast<float>(s);
            const char* sd = s < 0 ? "R" : "L";
            // Floor IK target under root_all (must be excluded, never a chain or leg)
            const int fik = addb(std::string("foot_ik_") + sd, root, x, 0.08f, 0.0f, x, 0.08f, 0.06f, MIYURA_RIG_BONE_HAS_CONSTRAINT);
            addb(std::string("toe_ik_") + sd, fik, x, 0.02f, 0.12f, x, 0.02f, 0.16f);
            // Parallel unskinned IK leg under lower_body
            const int lik0 = addb(std::string("leg_ik_") + sd, lower, x, 0.88f, 0.0f, x, 0.46f, 0.0f);
            const int lik1 = addb(std::string("knee_ik_") + sd, lik0, x, 0.46f, 0.0f, x, 0.08f, 0.0f);
            addb(std::string("ankle_ik_") + sd, lik1, x, 0.08f, 0.0f, x, 0.02f, 0.10f);
            // Skinned deform leg under lower_body (carries skin verts + COPY_ROTATION constraint)
            const int ld0 = addb(std::string("leg_def_") + sd, lower, x, 0.88f, 0.0f, x, 0.46f, 0.0f, MIYURA_RIG_BONE_HAS_CONSTRAINT);
            const int ld1 = addb(std::string("knee_def_") + sd, ld0, x, 0.46f, 0.0f, x, 0.08f, 0.0f, MIYURA_RIG_BONE_HAS_CONSTRAINT);
            const int ld2 = addb(std::string("ankle_def_") + sd, ld1, x, 0.08f, 0.0f, x, 0.02f, 0.10f);
            addb(std::string("toe_ex_") + sd, ld2, x, 0.02f, 0.10f, x, 0.01f, 0.16f);
            r.skin_ring(ld0, 0.065f);
            r.skin_ring(ld1, 0.048f);
            r.skin_ring(ld2, 0.040f);

            // Arm with clavicle + upper-arm twist relay + hand + 3 fingers
            const int sh = addb(std::string("clavicle_") + sd, h.chest, 0.04f * static_cast<float>(s), 1.34f, 0.0f,
                                0.14f * static_cast<float>(s), 1.34f, 0.0f);
            const int ua = addb(std::string("uarm_") + sd, sh, 0.14f * static_cast<float>(s), 1.34f, 0.0f,
                                0.36f * static_cast<float>(s), 1.24f, 0.0f);
            addb(std::string("uarm_tw1_") + sd, ua, 0.24f * static_cast<float>(s), 1.29f, 0.0f,
                 0.25f * static_cast<float>(s), 1.29f, 0.0f, MIYURA_RIG_BONE_HAS_CONSTRAINT);
            const int fa = addb(std::string("farm_") + sd, ua, 0.36f * static_cast<float>(s), 1.24f, 0.0f,
                                0.56f * static_cast<float>(s), 1.14f, 0.0f);
            const int hd = addb(std::string("wrist_") + sd, fa, 0.56f * static_cast<float>(s), 1.14f, 0.0f,
                                0.63f * static_cast<float>(s), 1.11f, 0.0f);
            for (int f = 0; f < 3; ++f) {
                const float z = 0.02f * static_cast<float>(f - 1);
                const int f0 = addb(std::string("dig") + std::to_string(f) + "_a_" + sd, hd,
                                    0.63f * static_cast<float>(s), 1.11f, z, 0.66f * static_cast<float>(s), 1.11f, z);
                addb(std::string("dig") + std::to_string(f) + "_b_" + sd, f0,
                     0.66f * static_cast<float>(s), 1.11f, z, 0.69f * static_cast<float>(s), 1.11f, z);
            }
            r.skin_ring(ua, 0.04f);
            r.skin_ring(fa, 0.032f);
            r.skin_ring(hd, 0.03f);
        }
        const size_t body_end = r.names.size();
        const float down[3] = {0.0f, -1.0f, 0.0f};
        for (int s = 0; s < 2; ++s) {
            const float root_p[3] = {s == 0 ? -0.11f : 0.11f, 1.58f, -0.03f};
            const std::vector<int> tw = hs::add_chain(r, s == 0 ? "twintail_R" : "twintail_L", h.head_bone, root_p, down, 0.07f, 8);
            for (size_t k = 0; k < tw.size(); ++k) flags.push_back(0u);
            // Tip dummy bone marked IS_END must be blocked
            addb(s == 0 ? "twintail_R_end" : "twintail_L_end", tw.back(), root_p[0], root_p[1] - 0.56f, root_p[2],
                 root_p[0], root_p[1] - 0.59f, root_p[2], MIYURA_RIG_BONE_IS_END);
        }
        for (int c = 0; c < 12; ++c) {
            const float ang = 6.2831853f * static_cast<float>(c) / 12.0f;
            const float rp[3] = {0.16f * std::cos(ang), 0.88f, 0.16f * std::sin(ang)};
            const std::vector<int> col = hs::add_chain(r, "skirt_" + std::to_string(c), lower, rp, down, 0.08f, 5);
            for (size_t k = 0; k < col.size(); ++k) flags.push_back(0u);
        }
        return std::pair<hs::Human, std::pair<std::vector<uint32_t>, size_t>>(std::move(h), {std::move(flags), body_end});
    };

    auto build_with_flags = [&](bool anon, uint32_t disc_flags, hs::Harness& hh, size_t& body_end) {
        auto built = make_split(anon);
        hh.human = std::move(built.first);
        const std::vector<uint32_t>& fl = built.second.first;
        body_end = built.second.second;
        CHECK(hh.load_documents(true));
        const MiyuraRigHostConvention hc = hs::host_convention();
        CHECK_EQ(miyura_rig_set_host_convention(hh.ctx, &hc, &hh.err), MIYURA_RIG_OK);
        MiyuraRigSkeletonDesc sd = hh.human.rig.skeleton();
        for (size_t i = 0; i < fl.size(); ++i) hh.human.rig.entries[i].flags = fl[i];
        sd.bones = hh.human.rig.entries.data();
        CHECK_EQ(miyura_rig_load_skeleton(hh.ctx, &sd, &hh.err), MIYURA_RIG_OK);
        const MiyuraRigSkinDesc sk = hh.human.rig.skin();
        CHECK_EQ(miyura_rig_set_skin(hh.ctx, &sk, &hh.err), MIYURA_RIG_OK);
        CHECK_EQ(miyura_rig_discover_chains(hh.ctx, disc_flags, &hh.err), MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        CHECK_EQ(miyura_rig_build_model(hh.ctx, &bo, &hh.err), MIYURA_RIG_OK);
    };

    hs::Harness named, anon;
    size_t body_end_a = 0, body_end_b = 0;
    build_with_flags(false, 0u, named, body_end_a);
    build_with_flags(true, MIYURA_RIG_DISCOVER_STRIP_NAMES, anon, body_end_b);
    const Snap sa = snapshot(named), sb = snapshot(anon);
    CHECK(sa.colliders >= 15u);
    CHECK_EQ(sa.colliders, sb.colliders);
    CHECK_EQ(sa.zone_hist[0], 1u);
    CHECK(sa.zone_hist[1] >= 9u);
    CHECK_EQ(sa.zone_hist[2], 2u);
    CHECK_EQ(sa.zone_hist[3], 4u);
    for (size_t z = 0; z < 4; ++z) CHECK_EQ(sa.zone_hist[z], sb.zone_hist[z]);

    MiyuraRigModelCounts mca{}, mcb{};
    mca.struct_size = sizeof mca;
    mcb.struct_size = sizeof mcb;
    CHECK_EQ(miyura_rig_query_model_counts(named.ctx, &mca), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_query_model_counts(anon.ctx, &mcb), MIYURA_RIG_OK);
    CHECK_EQ(mca.sheet_count, 1u);
    CHECK_EQ(mcb.sheet_count, 1u);
    CHECK_EQ(mca.chain_count, 2u);  // only the 2 twintails
    CHECK_EQ(mcb.chain_count, 2u);
    // Zero body / IK / deform-leg / arm / twist / finger bones may appear as chain roots!
    for (const auto& kv : sa.mask_by_root) CHECK(kv.first >= body_end_a);
    for (const auto& kv : sb.mask_by_root) CHECK(kv.first >= body_end_b);
    CHECK_EQ(sa.mask_by_root.size(), sb.mask_by_root.size());
    for (const auto& kv : sa.mask_by_root) CHECK_EQ(sb.mask_by_root.at(kv.first), kv.second);
}

TFW_MAIN()
