// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

MiyuraRigChainBuildInfo build_info(hs::Harness& h, uint32_t chain) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain, &bi), MIYURA_RIG_OK);
    return bi;
}
uint32_t chain_count(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    return n;
}
int32_t chain_of_bone(hs::Harness& h, int bone) {
    for (uint32_t c = 0; c < chain_count(h); ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) == bone) return static_cast<int32_t>(c);
    }
    return -1;
}
int32_t chain_of(hs::Harness& h, const std::string& root) { return chain_of_bone(h, h.human.rig.find(root)); }
MiyuraRigStatus rebuild(hs::Harness& h) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
std::vector<uint32_t> model_ext(hs::Harness& h) {
    size_t n = 0;
    std::vector<uint32_t> v(8);
    CHECK_EQ(miyura_rig_get_model_extensions(h.ctx, v.data(), v.size(), &n), MIYURA_RIG_OK);
    v.resize(n);
    return v;
}
bool has(const std::vector<uint32_t>& v, uint32_t id) {
    for (uint32_t x : v)
        if (x == id) return true;
    return false;
}
std::vector<MiyuraRigX2EffectiveLink> effective(hs::Harness& h) {
    size_t n = 0;
    CHECK_EQ(miyura_rig_get_x2_effective_links(h.ctx, nullptr, 0, &n), n ? MIYURA_RIG_ERR_BUFFER_TOO_SMALL : MIYURA_RIG_OK);
    std::vector<MiyuraRigX2EffectiveLink> v(n);
    if (n) CHECK_EQ(miyura_rig_get_x2_effective_links(h.ctx, v.data(), v.size(), &n), MIYURA_RIG_OK);
    return v;
}
std::vector<float> rests(hs::Harness& h) {
    size_t n = 0;
    std::vector<float> v(4096);
    CHECK_EQ(miyura_rig_get_x2_rest_distances(h.ctx, v.data(), v.size(), &n), MIYURA_RIG_OK);
    v.resize(n);
    return v;
}
std::vector<MiyuraRigX2Link> declared(hs::Harness& h) {
    size_t n = 0;
    std::vector<MiyuraRigX2Link> v(64);
    CHECK_EQ(miyura_rig_get_x2_links(h.ctx, v.data(), v.size(), &n), MIYURA_RIG_OK);
    v.resize(n);
    return v;
}
MiyuraRigX2Link link(uint32_t a, uint32_t b, uint32_t first, uint32_t n, float k = 1.0f, float rho = 1.1f) {
    MiyuraRigX2Link l{};
    l.chain_a = a;
    l.chain_b = b;
    l.first_depth = first;
    l.pair_count = n;
    l.stiffness = k;
    l.max_stretch_ratio = rho;
    return l;
}

hs::Human bare_human() {
    hs::HumanOptions o;
    o.skirt = false;
    return hs::make_human(o);
}
void add_column(hs::Human& hu, const std::string& name, int parent, float ang, float radius, float outward, int rows) {
    const float root[3] = {radius * std::cos(ang), 0.92f, radius * std::sin(ang)};
    const float len = std::sqrt(1.0f + outward * outward);
    const float dir[3] = {outward * std::cos(ang) / len, -1.0f / len, outward * std::sin(ang) / len};
    hs::add_chain(hu.rig, name, parent, root, dir, 0.09f, rows);
}
// Flared skirt ring of eight columns 30 degrees apart (0 .. 210): the 150-degree gap after the last is a design slit.
hs::Human flared_skirt() {
    hs::Human hu = bare_human();
    for (int c = 0; c < 8; ++c)
        add_column(hu, "skirt_" + std::to_string(c), hu.hips, 0.5235988f * static_cast<float>(c), 0.17f, 1.2f, 5);
    return hu;
}

std::vector<float> walk(hs::Harness& h, MiyuraRigSession* s, int frames) {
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
    return all;
}

}  // namespace

TEST(r44_x2_auto_flared_ring) {
    hs::Harness h;
    CHECK(h.build(flared_skirt()));
    std::vector<int32_t> ch(8, -1);
    uint32_t slits = 0;
    for (int c = 0; c < 8; ++c) {
        ch[static_cast<size_t>(c)] = chain_of(h, "skirt_" + std::to_string(c) + "_00");
        const MiyuraRigChainBuildInfo bi = build_info(h, static_cast<uint32_t>(ch[static_cast<size_t>(c)]));
        CHECK_EQ(bi.retreat_reason, MIYURA_RIG_RETREAT_FLARE);
        if (bi.group_flags & MIYURA_RIG_GROUP_FLAG_SLIT_AFTER) {
            ++slits;
            CHECK(c == 0 || c == 7);  // the wide gap is between the first and the last column (ring order either way)
        }
        CHECK(bi.extension_mask & (1u << 1));  // linked
    }
    CHECK_EQ(slits, 1u);
    // INHERIT with X2 default ON: the rule runs and enables X2
    CHECK(has(model_ext(h), 2u));
    const std::vector<MiyuraRigX2EffectiveLink> e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(7));
    uint32_t pairs = 0;
    for (const MiyuraRigX2EffectiveLink& x : e) {
        CHECK_EQ(x.source, MIYURA_RIG_X2_SOURCE_AUTO);
        CHECK_EQ(x.link.first_depth, 1u);
        CHECK(x.link.pair_count >= 4u);
        CHECK_EQ(x.link.stiffness, 0.15f);
        CHECK_EQ(x.link.max_stretch_ratio, 4.0f);
        // never across the slit (columns 7 and 0)
        const bool across = (x.link.chain_a == static_cast<uint32_t>(ch[0]) && x.link.chain_b == static_cast<uint32_t>(ch[7])) ||
                            (x.link.chain_a == static_cast<uint32_t>(ch[7]) && x.link.chain_b == static_cast<uint32_t>(ch[0]));
        CHECK(!across);
        pairs += x.link.pair_count;
    }
    const std::vector<float> r = rests(h);
    CHECK_EQ(r.size(), static_cast<size_t>(pairs));
    for (size_t i = 1; i < r.size(); ++i) CHECK(r[i] > 0.001f);
    // the session runs with the links
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s, &h.err), MIYURA_RIG_OK);
    CHECK(walk(h, s, 12).size() > 0u);
    MiyuraRigX2Stats st{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s, 2u, -1, &st, sizeof st), MIYURA_RIG_OK);
    CHECK(st.active_links > 0u);
    miyura_rig_session_destroy(s);
    // X2 OFF: no block, no links
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 2u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK(!has(model_ext(h), 2u));
    CHECK(effective(h).empty());
    size_t n = 7;
    CHECK_EQ(miyura_rig_get_x2_rest_distances(h.ctx, nullptr, 0, &n), MIYURA_RIG_OK);
    CHECK_EQ(n, static_cast<size_t>(0));
}

// Strings that share their roots and paths in layers (VRoid skirts) are not one ring: with three strings at each of five
// places a third of the neighbours can be joined, and the group stays unlinked. Two layers are the limit (half).
TEST(r6_x2_rule_needs_half_of_the_neighbours) {
    for (int layers : {1, 2, 3}) {
        hs::Human hu = bare_human();
        for (int c = 0; c < 5; ++c)
            for (int l = 0; l < layers; ++l)
                add_column(hu, "skirt_" + std::to_string(c) + "_" + std::to_string(l), hu.hips, 1.2566371f * static_cast<float>(c), 0.17f, 1.2f, 5);
        hs::Harness h;
        CHECK(h.build(hu));
        CHECK_EQ(build_info(h, static_cast<uint32_t>(chain_of(h, "skirt_0_0_00"))).retreat_reason, MIYURA_RIG_RETREAT_FLARE);
        CHECK_EQ(effective(h).size(), layers <= 2 ? size_t{5} : size_t{0});
    }
}

TEST(r44_x2_rule_leaves_sheets_and_short_rings) {
    // the default human: its skirt ring becomes a sheet, so nothing to link
    {
        hs::Harness h;
        CHECK(h.build(hs::make_human()));
        CHECK(effective(h).empty());
        CHECK(has(model_ext(h), 2u));  // enabled by default (INHERIT, default ON), no link
    }
    // a flared ring of two columns is not a group the rule links
    {
        hs::Human hu = bare_human();
        add_column(hu, "skirt_0", hu.hips, 0.0f, 0.17f, 1.2f, 5);
        add_column(hu, "skirt_1", hu.hips, 3.14159f, 0.17f, 1.2f, 5);
        hs::Harness h;
        CHECK(h.build(hu));
        CHECK(effective(h).empty());
    }
}

TEST(r44_x2_declarations) {
    hs::Harness h;
    CHECK(h.build(flared_skirt()));
    const uint32_t a = static_cast<uint32_t>(chain_of(h, "skirt_2_00")), b = static_cast<uint32_t>(chain_of(h, "skirt_3_00"));
    const uint32_t n = chain_count(h);
    // checks
    MiyuraRigX2Link bad[] = {link(a, a, 1, 2), link(a, n, 1, 2), link(a, b, 0, 2), link(a, b, 1, 0),
                             link(a, b, 1, 2, -0.0f), link(a, b, 1, 2, 1.0f, 0.5f), link(a, b, 1, 2, NAN)};
    for (const MiyuraRigX2Link& l : bad) CHECK_EQ(miyura_rig_set_x2_links(h.ctx, &l, 1u, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, nullptr, 1u, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    // swapped and sorted on the way in
    const MiyuraRigX2Link two[] = {link(b, a, 2, 2, 0.5f, 1.5f), link(a, b, 1, 1, 0.25f, 1.2f)};
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, two, 2u, &h.err), MIYURA_RIG_OK);
    std::vector<MiyuraRigX2Link> d = declared(h);
    CHECK_EQ(d.size(), static_cast<size_t>(2));
    CHECK(d[0].chain_a == std::min(a, b) && d[0].chain_b == std::max(a, b) && d[0].first_depth == 1u);
    CHECK(d[1].first_depth == 2u && d[1].stiffness == 0.5f);
    // a declaration on the group's chains takes it over: the rule does not link that group
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    std::vector<MiyuraRigX2EffectiveLink> e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(2));
    for (const MiyuraRigX2EffectiveLink& x : e) CHECK_EQ(x.source, MIYURA_RIG_X2_SOURCE_DECLARED);
    CHECK_EQ(rests(h).size(), static_cast<size_t>(3));
    // an overlapping declaration of the same pair and one past the shorter chain do not apply; a long one is shortened
    const MiyuraRigX2Link over[] = {link(a, b, 1, 3), link(a, b, 2, 1), link(a, b, 40, 1)};
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, over, 3u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(1));
    CHECK_EQ(e[0].link.pair_count, 3u);
    const MiyuraRigX2Link longer = link(a, b, 2, 100);
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, &longer, 1u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(1));
    CHECK(e[0].link.pair_count >= 1u && e[0].link.pair_count < 100u);
    // kept across rediscovery by root name; cleared by count 0
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(declared(h).size(), static_cast<size_t>(1));
    CHECK_EQ(miyura_rig_set_x2_links(h.ctx, nullptr, 0u, &h.err), MIYURA_RIG_OK);
    CHECK(declared(h).empty());
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK_EQ(effective(h).size(), static_cast<size_t>(7));  // the rule again
}

TEST(r44_x2_suggest) {
    hs::Harness h;
    CHECK(h.build(flared_skirt()));
    size_t n = 0;
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, nullptr, nullptr, 0, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<MiyuraRigX2Link> v(n);
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, nullptr, v.data(), v.size(), &n), MIYURA_RIG_OK);
    // the eight skirt columns hang from the hips under one rule: seven links, eight with the loop closed
    uint32_t skirt = 0;
    std::vector<int32_t> ch;
    for (int c = 0; c < 8; ++c) ch.push_back(chain_of(h, "skirt_" + std::to_string(c) + "_00"));
    auto is_skirt = [&](uint32_t c) {
        for (int32_t x : ch)
            if (static_cast<uint32_t>(x) == c) return true;
        return false;
    };
    for (const MiyuraRigX2Link& l : v) {
        CHECK(l.chain_a < l.chain_b);
        if (is_skirt(l.chain_a) && is_skirt(l.chain_b)) {
            ++skirt;
            CHECK_EQ(l.first_depth, 1u);
            CHECK_EQ(l.pair_count, 5u);  // five bones and the tail node
        }
    }
    CHECK_EQ(skirt, 7u);
    MiyuraRigX2SuggestOptions o{};
    o.struct_size = sizeof o;
    o.flags = MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP | MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE;
    o.stiffness = 0.5f;
    o.max_stretch_ratio = 1.3f;
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, &o, nullptr, 0, &n), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    v.assign(n, MiyuraRigX2Link{});
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, &o, v.data(), v.size(), &n), MIYURA_RIG_OK);
    skirt = 0;
    for (const MiyuraRigX2Link& l : v)
        if (is_skirt(l.chain_a) && is_skirt(l.chain_b)) {
            ++skirt;
            CHECK_EQ(l.pair_count, 4u);
            CHECK_EQ(l.stiffness, 0.5f);
        }
    CHECK_EQ(skirt, 8u);
    o.flags = 4u;
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, &o, v.data(), v.size(), &n), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    o.flags = 0u;
    o.stiffness = 2.0f;
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, &o, v.data(), v.size(), &n), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    o.struct_size = 8u;
    CHECK_EQ(miyura_rig_suggest_x2_links(h.ctx, &o, v.data(), v.size(), &n), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
}

TEST(r44_x2_pmx_lateral_joints) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const hs::Human& hu = h.human;
    CHECK_EQ(miyura_rig_physics_rig_auto_x2(h.ctx, nullptr, 2u, &h.err), MIYURA_RIG_ERR_WRONG_STATE);  // not PMX
    // dynamic spheres along both twintails, each anchored to a static head sphere, lateral joints at depths 1..3
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    auto add = [&](int bone, uint32_t kind) {
        MiyuraRigPhysicsBody b{};
        b.bone = static_cast<uint32_t>(bone);
        b.kind = kind;
        b.shape = MIYURA_RIG_SHAPE_SPHERE;
        b.size[0] = kind == MIYURA_RIG_PBODY_STATIC ? 0.1 : 0.03;
        for (int k = 0; k < 16; ++k) b.world_matrix[k] = (k % 5 == 0) ? 1.0 : 0.0;
        const float* p = &hu.rig.head[static_cast<size_t>(bone) * 3];
        b.world_matrix[3] = p[0];
        b.world_matrix[7] = p[1];
        b.world_matrix[11] = p[2];
        bodies.push_back(b);
        return static_cast<uint32_t>(bodies.size() - 1u);
    };
    const uint32_t head = add(hu.head_bone, MIYURA_RIG_PBODY_STATIC);
    std::vector<uint32_t> idx[2];
    for (int s = 0; s < 2; ++s)
        for (size_t i = 0; i < hu.twintails[s].size(); ++i) {
            const uint32_t b = add(hu.twintails[s][i], MIYURA_RIG_PBODY_DYNAMIC);
            joints.push_back({i == 0 ? head : idx[s].back(), b});
            idx[s].push_back(b);
        }
    for (size_t i = 1; i <= 3; ++i) joints.push_back({idx[0][i], idx[1][i]});
    joints.push_back({idx[0][1], idx[1][2]});  // different depths: not a link
    CHECK_EQ(miyura_rig_set_physics_rig(h.ctx, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(),
                                        static_cast<uint32_t>(joints.size()), 0u, &h.err),
             MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    const int32_t tr = chain_of_bone(h, hu.twintails[0][0]), tl = chain_of_bone(h, hu.twintails[1][0]);
    CHECK(tr >= 0 && tl >= 0);
    // INHERIT: the joints are adopted
    std::vector<MiyuraRigX2EffectiveLink> e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(1));
    CHECK_EQ(e[0].source, MIYURA_RIG_X2_SOURCE_JOINT);
    CHECK_EQ(e[0].link.first_depth, 1u);
    CHECK_EQ(e[0].link.pair_count, 3u);
    CHECK((e[0].link.chain_a == static_cast<uint32_t>(tr) && e[0].link.chain_b == static_cast<uint32_t>(tl)) ||
          (e[0].link.chain_a == static_cast<uint32_t>(tl) && e[0].link.chain_b == static_cast<uint32_t>(tr)));
    // physics_rig_auto_x2 turns them into declarations and sets the iteration count
    MiyuraRigX2SuggestOptions o{};
    o.struct_size = sizeof o;
    o.stiffness = 0.75f;
    o.max_stretch_ratio = 1.05f;
    CHECK_EQ(miyura_rig_physics_rig_auto_x2(h.ctx, &o, 17u, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_physics_rig_auto_x2(h.ctx, &o, 3u, &h.err), MIYURA_RIG_OK);
    const std::vector<MiyuraRigX2Link> d = declared(h);
    CHECK_EQ(d.size(), static_cast<size_t>(1));
    CHECK(d[0].first_depth == 1u && d[0].pair_count == 3u && d[0].stiffness == 0.75f);
    float it = 0.0f;
    uint32_t cnt = 0;
    CHECK_EQ(miyura_rig_get_extension_param(h.ctx, 2u, "iteration_count", 15, &it, 1, &cnt), MIYURA_RIG_OK);
    CHECK_EQ(it, 3.0f);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    e = effective(h);
    CHECK_EQ(e.size(), static_cast<size_t>(1));
    CHECK_EQ(e[0].source, MIYURA_RIG_X2_SOURCE_DECLARED);
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s, &h.err), MIYURA_RIG_OK);
    CHECK(walk(h, s, 8).size() > 0u);
    miyura_rig_session_destroy(s);
}

TFW_MAIN()
