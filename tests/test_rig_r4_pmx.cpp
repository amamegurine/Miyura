// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

namespace {

MiyuraRigPhysicsBody body(int bone, uint32_t kind, uint32_t shape, uint32_t group, uint32_t ignore, double s0, double s1,
                          double s2, double x, double y, double z) {
    MiyuraRigPhysicsBody b{};
    b.bone = bone < 0 ? MIYURA_RIG_BONE_NONE : static_cast<uint32_t>(bone);
    b.kind = kind;
    b.shape = shape;
    b.group = group;
    b.ignore_mask = ignore;
    b.size[0] = s0;
    b.size[1] = s1;
    b.size[2] = s2;
    for (int k = 0; k < 16; ++k) b.world_matrix[k] = (k % 5 == 0) ? 1.0 : 0.0;
    b.world_matrix[3] = x;
    b.world_matrix[7] = y;
    b.world_matrix[11] = z;
    return b;
}

struct Pmx {
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    uint32_t head_body = 0;
    void joint(size_t a, size_t b) { joints.push_back({static_cast<uint32_t>(a), static_cast<uint32_t>(b)}); }
};

const float* head_of(const hs::Human& hu, int bone) { return &hu.rig.head[static_cast<size_t>(bone) * 3]; }

// Static head sphere, chest box, hips capsule; jointed dynamic bodies on twintail_R (anchored to the head), on
// twintail_L with the joint between bones 3 and 4 left out, and on every skirt column; one body without a bone.
Pmx make_pmx(const hs::Human& hu, double tail_r = 0.03) {
    Pmx p;
    p.head_body = 0;
    p.bodies.push_back(body(hu.head_bone, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.1, 0, 0, 0.0, 1.68, 0.0));
    p.bodies.push_back(body(hu.chest, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_BOX, 0, 0, 0.12, 0.08, 0.09, 0.0, 1.27, 0.0));
    p.bodies.push_back(body(hu.hips, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, 0, 0, 0.13, 0.1, 0, 0.0, 1.0, 0.0));
    p.bodies.push_back(body(-1, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.1, 0, 0, 0.0, 0.0, 0.0));
    for (int s = 0; s < 2; ++s) {
        size_t prev = 0;
        for (size_t i = 0; i < hu.twintails[s].size(); ++i) {
            const int bone = hu.twintails[s][i];
            const float* h = head_of(hu, bone);
            const size_t idx = p.bodies.size();
            p.bodies.push_back(body(bone, MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 1, 1u << 1, tail_r, 0, 0, h[0], h[1], h[2]));
            if (i == 0 && s == 0) p.joint(p.head_body, idx);
            if (i > 0 && !(s == 1 && i == 4)) p.joint(prev, idx);
            prev = idx;
        }
    }
    for (int root : hu.skirt_roots) {
        size_t prev = 0;
        int bone = root;
        for (int r = 0; bone >= 0; ++r) {
            const float* h = head_of(hu, bone);
            const size_t idx = p.bodies.size();
            p.bodies.push_back(body(bone, MIYURA_RIG_PBODY_DYNAMIC_ALIGNED, MIYURA_RIG_SHAPE_CAPSULE, 2, 0, 0.02, 0.05, 0, h[0], h[1], h[2]));
            if (r > 0) p.joint(prev, idx);
            prev = idx;
            int next = -1;
            for (size_t k = 0; k < hu.rig.parent.size(); ++k)
                if (hu.rig.parent[k] == bone) next = static_cast<int>(k);
            bone = next;
        }
    }
    return p;
}

MiyuraRigStatus set_pmx(hs::Harness& h, const Pmx& p, uint32_t flags = 0u) {
    return miyura_rig_set_physics_rig(h.ctx, p.bodies.data(), static_cast<uint32_t>(p.bodies.size()), p.joints.data(),
                                      static_cast<uint32_t>(p.joints.size()), flags, &h.err);
}
MiyuraRigPhysicsRigInfo info(hs::Harness& h) {
    MiyuraRigPhysicsRigInfo i{};
    i.struct_size = sizeof i;
    CHECK_EQ(miyura_rig_get_physics_rig_info(h.ctx, &i), MIYURA_RIG_OK);
    return i;
}
MiyuraRigStatus rebuild(hs::Harness& h, uint32_t flags = 0u) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = flags;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
MiyuraRigStatus rediscover(hs::Harness& h) { return miyura_rig_discover_chains(h.ctx, 0u, &h.err); }
uint32_t chain_count(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    return n;
}
MiyuraRigChainInfo chain_info(hs::Harness& h, uint32_t c) {
    MiyuraRigChainInfo ci{};
    ci.struct_size = sizeof ci;
    CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
    return ci;
}
int32_t chain_of(hs::Harness& h, int bone) {
    for (uint32_t c = 0; c < chain_count(h); ++c)
        if (static_cast<int>(chain_info(h, c).root_bone) == bone) return static_cast<int32_t>(c);
    return -1;
}
MiyuraRigChainBuildInfo build_info(hs::Harness& h, uint32_t chain) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain, &bi), MIYURA_RIG_OK);
    return bi;
}
std::vector<MiyuraRigDiagCollider> diag(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    std::vector<MiyuraRigDiagCollider> v(n);
    for (auto& r : v) r.struct_size = sizeof r;
    CHECK_EQ(miyura_rig_get_diag_colliders(h.ctx, v.data(), n, &n), MIYURA_RIG_OK);
    return v;
}
std::vector<float> walk(hs::Harness& h, int frames) {
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create(h.ctx, nullptr, &s, &h.err), MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4u), all;
    for (int f = 0; f < frames; ++f) {
        std::vector<float> in = h.human.rig.pose();
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += 0.03f * static_cast<float>(f);
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = static_cast<uint64_t>(f);
        CHECK_EQ(miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &h.err), MIYURA_RIG_OK);
        all.insert(all.end(), q.begin(), q.end());
    }
    miyura_rig_session_destroy(s);
    return all;
}
bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

}  // namespace

TEST(r42_pmx_input_checks) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const Pmx good = make_pmx(h.human);
    Pmx p = good;
    p.bodies[5].bone = 100000u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(h.err.object_index, 5);
    p = good;
    p.bodies[5].group = 16u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.bodies[5].ignore_mask = 0x10000u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.bodies[5].shape = 3u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.bodies[5].flags = 1u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.bodies[5].size[0] = -1.0;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.bodies[5].world_matrix[15] = 2.0;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.joints[0].body_b = 100000u;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    p = good;
    p.joints[0].body_b = p.joints[0].body_a;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(set_pmx(h, good, 4u), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_physics_rig(h.ctx, nullptr, 3u, nullptr, 0u, 0u, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    // all or nothing: refusals left the context as it was
    CHECK_EQ(info(h).active, 0u);
    CHECK(chain_count(h) > 0u);
    // scale in a body matrix is dropped
    p = good;
    for (int k : {0, 5, 10}) p.bodies[0].world_matrix[k] = 3.0;
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_OK);
    const MiyuraRigPhysicsRigInfo i = info(h);
    CHECK_EQ(i.active, 1u);
    CHECK_EQ(i.body_count, static_cast<uint32_t>(good.bodies.size()));
    CHECK_EQ(i.joint_count, static_cast<uint32_t>(good.joints.size()));
    CHECK_EQ(i.dynamic_body_count, static_cast<uint32_t>(good.bodies.size()) - 4u);
    CHECK_EQ(i.static_prim_count, 3u);
    CHECK_EQ(i.ignored_body_count, 1u);
    // chains were invalidated
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_ERR_WRONG_STATE);
}

TEST(r42_pmx_chains_colliders_and_masks) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::vector<float> base = walk(h, 8);
    const hs::Human& hu = h.human;
    CHECK_EQ(set_pmx(h, make_pmx(hu)), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    // chains: twintail_R whole (anchored at the head through its joint), twintail_L cut in two, one per skirt column,
    // no ribbons (they carry no bodies)
    CHECK_EQ(chain_count(h), 3u + static_cast<uint32_t>(hu.skirt_roots.size()));
    const int32_t tr = chain_of(h, hu.twintails[0][0]), tl0 = chain_of(h, hu.twintails[1][0]), tl1 = chain_of(h, hu.twintails[1][4]);
    CHECK(tr >= 0 && tl0 >= 0 && tl1 >= 0);
    CHECK_EQ(chain_of(h, hu.ribbons[0][0]), -1);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tr)).bone_count, static_cast<uint32_t>(hu.twintails[0].size()));
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tr)).anchor_bone, hu.head_bone);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tl0)).bone_count, 4u);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tl1)).anchor_bone, hu.twintails[1][3]);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tr)).flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED, 0u);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    // PMX colliders first, on their group bit; the head, chest and hips are not fitted again
    const std::vector<MiyuraRigDiagCollider> v = diag(h);
    for (int k = 0; k < 3; ++k) {
        CHECK_EQ(v[static_cast<size_t>(k)].source_kind, MIYURA_RIG_COLLIDER_SOURCE_PMX);
        CHECK_EQ(v[static_cast<size_t>(k)].zone_layer_mask, 1u << MIYURA_RIG_PMX_LAYER_SHIFT);
    }
    CHECK_EQ(v[0].bone_a, hu.head_bone);
    CHECK(std::fabs(v[0].point_a[1] - 1.68f) < 1e-5f);
    CHECK(std::fabs(v[0].effective_radius - 0.1f) < 1e-6f);
    CHECK(std::fabs(v[2].point_a[1] - 0.95f) < 1e-5f);  // capsule ends 5 cm either side along the body's Y
    CHECK(std::fabs(v[2].point_b[1] - 1.05f) < 1e-5f);
    for (size_t k = 3; k < v.size(); ++k)
        CHECK(v[k].bone_a != hu.head_bone && v[k].bone_a != hu.chest && v[k].bone_a != hu.hips);
    // masks: zones plus the groups the root body lets through (twintails ignore group 1, skirt bodies ignore none)
    const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(tr));
    CHECK_EQ(bi.effective_layer_mask >> MIYURA_RIG_PMX_LAYER_SHIFT, 0xFFFDu);
    CHECK((bi.collider_sources & (1u << MIYURA_RIG_COLLIDER_SOURCE_PMX)) != 0u);
    const MiyuraRigChainBuildInfo sk = build_info(h, static_cast<uint32_t>(chain_of(h, hu.skirt_roots[0])));
    CHECK(sk.sheet_index >= 0);
    CHECK_EQ(sk.effective_layer_mask, MIYURA_RIG_ZONE_LAYER_ALL | (0xFFFFu << MIYURA_RIG_PMX_LAYER_SHIFT));
    const std::vector<float> pmx = walk(h, 8);
    CHECK(!same_bits(base, pmx));
    // node radii from the bodies: the preset curve gives another result
    CHECK_EQ(set_pmx(h, make_pmx(hu), MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(!same_bits(pmx, walk(h, 8)));
    // mixed filters: one twintail_R body in another group
    Pmx m = make_pmx(hu);
    for (MiyuraRigPhysicsBody& b : m.bodies)
        if (b.bone == static_cast<uint32_t>(hu.twintails[0][5])) b.group = 3u;
    CHECK_EQ(set_pmx(h, m), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK((chain_info(h, static_cast<uint32_t>(chain_of(h, hu.twintails[0][0]))).flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) != 0u);
    CHECK_EQ(info(h).mixed_filter_chain_count, 1u);
}

// A joint may end at a body whose bone is not the chain root's parent. The chain hangs from that bone, but its output is
// still relative to the parent bone: the reset frame gives the rest pose whatever way the anchor bone points.
TEST(r6_pmx_output_is_relative_to_the_parent_bone) {
    hs::Human hu = hs::make_human();
    float* m = &hu.rig.rest[static_cast<size_t>(hu.chest) * 16];
    const float turned[9] = {0, 0, 1, 0, 1, 0, -1, 0, 0};  // 90 degrees about Y
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) m[r * 4 + c] = turned[r * 3 + c];
    hs::Harness h;
    CHECK(h.build(hu));
    Pmx p = make_pmx(hu);
    CHECK_EQ(p.joints[0].body_a, p.head_body);
    p.joints[0].body_a = 1u;  // twintail_R: jointed to the chest body instead of the head
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    const int32_t tr = chain_of(h, hu.twintails[0][0]);
    CHECK(tr >= 0);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(tr)).anchor_bone, hu.chest);
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT), MIYURA_RIG_OK);
    CHECK(h.make_session());
    const uint32_t n = h.output_count();
    std::vector<float> in = h.human.rig.pose(), q(n * 4u), t(n * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), t.data(), &h.err), MIYURA_RIG_OK);
    float worst = 0.0f;
    for (uint32_t i = 0; i < n; ++i) worst = std::fmax(worst, 1.0f - std::fabs(q[i * 4u]));  // w first
    CHECK(worst < 1e-5f);  // every output is the rest pose
}

TEST(r42_pmx_replace_skip_clear) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::vector<float> base = walk(h, 8);
    const hs::Human& hu = h.human;
    // a host primitive survives PMX replacement and clearing
    MiyuraRigColliderDesc d{};
    d.struct_size = sizeof d;
    d.kind = MIYURA_COLLIDER_SPHERE;
    d.bone = static_cast<uint32_t>(hu.lower_arm_l);
    d.source_kind = MIYURA_RIG_COLLIDER_SOURCE_HOST;
    for (int k = 0; k < 16; ++k) d.local[k] = (k % 5 == 0) ? 1.0 : 0.0;
    d.radii[0] = 0.05;
    uint32_t id = 0;
    CHECK_EQ(miyura_rig_add_collider(h.ctx, &d, &id, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(set_pmx(h, make_pmx(hu)), MIYURA_RIG_OK);
    CHECK_EQ(set_pmx(h, make_pmx(hu)), MIYURA_RIG_OK);  // replaces, does not add
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY), MIYURA_RIG_OK);
    CHECK_EQ(diag(h).size(), 4u);
    // SKIP_STATIC_COLLIDERS: anchors stay, no PMX colliders
    CHECK_EQ(set_pmx(h, make_pmx(hu), MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS), MIYURA_RIG_OK);
    CHECK_EQ(info(h).static_prim_count, 0u);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(chain_info(h, static_cast<uint32_t>(chain_of(h, hu.twintails[0][0]))).anchor_bone, hu.head_bone);
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY), MIYURA_RIG_OK);
    CHECK_EQ(diag(h).size(), 1u);
    CHECK_EQ(diag(h)[0].source_kind, MIYURA_RIG_COLLIDER_SOURCE_HOST);
    // leaving PMX mode keeps the colliders and drops the chains; discovery is back to normal
    CHECK_EQ(set_pmx(h, make_pmx(hu)), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_clear_physics_rig(h.ctx), MIYURA_RIG_OK);
    CHECK_EQ(info(h).active, 0u);
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_ERR_WRONG_STATE);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK(chain_of(h, hu.ribbons[0][0]) >= 0);
    CHECK_EQ(rebuild(h, MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY), MIYURA_RIG_OK);
    CHECK_EQ(diag(h).size(), 4u);
    // everything PMX and host gone: bit-identical to the plain build
    CHECK_EQ(miyura_rig_clear_colliders(h.ctx, MIYURA_RIG_COLLIDER_SOURCE_PMX, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_remove_collider(h.ctx, id, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(same_bits(base, walk(h, 8)));
    // load_skeleton leaves PMX mode and drops its colliders
    CHECK_EQ(set_pmx(h, make_pmx(hu)), MIYURA_RIG_OK);
    const MiyuraRigSkeletonDesc sd = h.human.rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(h.ctx, &sd, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(info(h).active, 0u);
    CHECK_EQ(info(h).body_count, 0u);
}

TEST(r42_pmx_ref_bone_world) {
    // a body sampled with its bone moved 1 m along X lands where the rest-pose body does
    hs::Harness a, b;
    CHECK(a.build(hs::make_human()));
    CHECK(b.build(hs::make_human()));
    Pmx p = make_pmx(a.human);
    CHECK_EQ(set_pmx(a, p), MIYURA_RIG_OK);
    MiyuraRigPhysicsBody& hb = p.bodies[0];
    hb.world_matrix[3] += 1.0;
    for (int k = 0; k < 16; ++k) hb.ref_bone_world[k] = (k % 5 == 0) ? 1.0 : 0.0;
    const float* hh = head_of(b.human, b.human.head_bone);
    hb.ref_bone_world[3] = hh[0] + 1.0;
    hb.ref_bone_world[7] = hh[1];
    hb.ref_bone_world[11] = hh[2];
    CHECK_EQ(set_pmx(b, p), MIYURA_RIG_OK);
    for (hs::Harness* h : {&a, &b}) {
        CHECK_EQ(rediscover(*h), MIYURA_RIG_OK);
        CHECK_EQ(rebuild(*h), MIYURA_RIG_OK);
    }
    const MiyuraRigDiagCollider ca = diag(a)[0], cb = diag(b)[0];
    for (int k = 0; k < 3; ++k) CHECK(std::fabs(ca.point_a[k] - cb.point_a[k]) < 1e-5f);
}

// A PMX body stands for the limb its bone belongs to, whatever collision group it is in: arms sweep, the root of long hair
// ignores the forearms, and hair lying on the head at rest narrows the head for itself.
TEST(pmx_bodies_are_the_limb_they_hang_on) {
    hs::HumanOptions o;
    o.ribbons = false;
    o.skirt = false;
    const hs::Human hu = hs::make_human(o);
    hs::Harness h;
    CHECK(h.build(hu));
    Pmx p = make_pmx(h.human);
    const int arm = hu.upper_arm_l, fore = hu.lower_arm_l;
    p.bodies.push_back(body(arm, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, 5, 0, 0.04, 0.2, 0, 0.27, 1.44, 0.0));
    p.bodies.push_back(body(fore, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 6, 0, 0.04, 0, 0, 0.50, 1.44, 0.0));
    p.bodies.push_back(body(fore, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_BOX, 6, 0, 0.03, 0.03, 0.03, 0.55, 1.44, 0.0));
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const std::vector<MiyuraRigDiagCollider> v = diag(h);
    uint32_t swept = 0, seen = 0;
    int32_t fore_index = -1, head_index = -1;
    for (size_t k = 0; k < v.size(); ++k) {
        if (v[k].source_kind != MIYURA_RIG_COLLIDER_SOURCE_PMX) continue;
        const bool on = (v[k].flags & MIYURA_RIG_DIAG_COLLIDER_FLAG_SWEPT_CCD) != 0u;
        ++seen;
        swept += on ? 1u : 0u;
        if (v[k].bone_a == hu.head_bone) CHECK(!on);
        if (v[k].bone_a == hu.head_bone) head_index = static_cast<int32_t>(k);
        if (v[k].bone_a == fore && on) fore_index = static_cast<int32_t>(k);
    }
    CHECK_EQ(swept, 2u);  // the arm capsule and the forearm sphere; the core does not sweep boxes
    CHECK(seen >= 4u && fore_index >= 0 && head_index >= 0);
    const int32_t tail = chain_of(h, hu.twintails[0][0]);
    CHECK(tail >= 0);
    if (tail < 0) return;
    const miyura_rig::Context& c = h.ctx->c;
    const miyura_rig::BuiltBody& b = c.model.bodies[static_cast<size_t>(c.chains[static_cast<size_t>(tail)].core_chain_index)];
    bool gated = false;
    for (const MiyuraColliderOverride& ov : b.overrides)
        if (static_cast<int32_t>(ov.collider_index) == fore_index && (ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE)) gated = ov.min_node_index >= 2u;
    bool fitted_gated = false;  // the other forearm has no body and is fitted: both must be gated alike
    for (const MiyuraColliderOverride& ov : b.overrides)
        fitted_gated = fitted_gated || (v[ov.collider_index].source_kind != MIYURA_RIG_COLLIDER_SOURCE_PMX && (ov.flags & MIYURA_COLL_OVR_MIN_NODE_GATE));
    CHECK_EQ(gated, fitted_gated);
    CHECK(gated);
}

TEST(hair_at_rest_narrows_a_pmx_head) {
    hs::HumanOptions o;
    o.twintail = o.ribbons = o.skirt = false;
    hs::Human hu = hs::make_human(o);
    const float root[3] = {0.0f, 1.70f, -0.105f}, down[3] = {0.0f, -1.0f, 0.0f};
    const std::vector<int> hair = hs::add_chain(hu.rig, "probe_hair", hu.head_bone, root, down, 0.02f, 3, false, 0.01f);  // ends above the shoulders
    hs::Harness h;
    CHECK(h.build(hu));
    Pmx p;
    p.bodies.push_back(body(hu.head_bone, MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.10, 0, 0, 0.0, 1.67, 0.0));
    for (size_t i = 0; i < hair.size(); ++i) {
        p.bodies.push_back(body(hair[i], MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.01, 0, 0, 0.0, 1.70 - 0.02 * static_cast<double>(i), -0.105));
        p.joint(i, i + 1u);
    }
    CHECK_EQ(set_pmx(h, p), MIYURA_RIG_OK);
    CHECK_EQ(rediscover(h), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const std::vector<MiyuraRigDiagCollider> v = diag(h);
    const int32_t ci = chain_of(h, hair[0]);
    CHECK(ci >= 0);
    if (ci < 0) return;
    const miyura_rig::Context& c = h.ctx->c;
    const int32_t core = c.chains[static_cast<size_t>(ci)].core_chain_index;
    bool narrowed = false;
    for (const MiyuraColliderOverride& ov : c.model.bodies[static_cast<size_t>(core)].overrides)
        if (v[ov.collider_index].source_kind == MIYURA_RIG_COLLIDER_SOURCE_PMX)
            narrowed = (ov.flags & MIYURA_COLL_OVR_TIGHTEN_RADIUS) != 0u && ov.radius_scale >= 0.8f && ov.radius_scale < 1.0f;
    CHECK(narrowed);
    for (const miyura_rig::PushoutRow& r : c.model.pushouts)  // and the strand stays where it was modelled
        if (r.body_kind == MIYURA_BODY_KIND_CHAIN && r.body_index == static_cast<uint32_t>(core)) CHECK(miyura_rig::len3(r.delta) < 1.0e-6);
}

TFW_MAIN()
