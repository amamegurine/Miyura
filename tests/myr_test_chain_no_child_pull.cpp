// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr float kPi = 3.14159265f;

struct Trace {
    std::vector<std::vector<float>> p;  // per frame, x y z of every node
    std::string sha;                    // of every output matrix
};

Trace play(ModelBuilder& mb, uint32_t frames, Mat4 (*root)(uint32_t), Mat4 (*coll)(uint32_t)) {
    Trace t;
    mb.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    if (!inst) return t;
    const uint32_t n = mb.total_chain_nodes(), slots = coll ? 1u : 0u;
    miyura::Sha256 h;
    OutputBuffer ob(n);
    for (uint32_t k = 0; k <= frames; ++k) {
        FrameBuilder fb(1u, slots);
        fb.roots[0] = root(k);
        if (coll) fb.coll_mats[0] = coll(k);
        fb.in.frame_index = k;
        fb.finalize();
        if (k == 0u) {
            CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
            continue;
        }
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        h.update(ob.out.out_chain_transforms_4x4, static_cast<size_t>(n) * 64u);
        std::vector<float> row(static_cast<size_t>(n) * 3u);
        for (uint32_t i = 0; i < n; ++i) ob.node_pos(i, &row[static_cast<size_t>(i) * 3u]);
        t.p.push_back(std::move(row));
    }
    miyura_destroy(inst);
    uint8_t d[32];
    h.finish(d);
    char hex[3];
    for (uint8_t b : d) {
        std::snprintf(hex, sizeof hex, "%02x", b);
        t.sha += hex;
    }
    return t;
}

// Nine nodes on an arc that turns by 90 degrees; no gravity, no colliders, no angle limit. The root moves out by 0.1 mm
// and back in ten frames.
constexpr uint32_t kArc = 9u;
Mat4 nudge(uint32_t k) {
    const float s = 1.0e-4f * std::sin(kPi * static_cast<float>(std::min(k, 10u)) / 10.0f);
    return mat_translate(s, 1.0f, s);
}
ModelBuilder arc_model(bool flag) {
    ModelBuilder mb;
    mb.add_hanging_chain(kArc, 0.05f, 0);
    mb.chains[0].flags = flag ? MIYURA_CHAIN_FLAG_NO_CHILD_PULL : 0u;
    mb.chains[0].stiffness_rate = 30.0f;
    mb.chains[0].damping_rate = 12.0f;
    for (uint32_t i = 1; i < kArc; ++i) {
        const float th = 0.5f * kPi * static_cast<float>(i - 1u) / static_cast<float>(kArc - 2u);
        mb.nodes[0][i].rest_local_pos[0] = 0.05f * std::sin(th);
        mb.nodes[0][i].rest_local_pos[1] = -0.05f * std::cos(th);
        mb.nodes[0][i].rest_local_pos[2] = 0.0f;
    }
    return mb;
}
// Largest distance from the rest shape (metres) over the 30 frames that end with second `sec`.
float off_rest(const Trace& t, uint32_t sec) {
    float worst = 0.0f;
    for (size_t f = static_cast<size_t>(sec) * 60u - 30u; f < static_cast<size_t>(sec) * 60u && f < t.p.size(); ++f) {
        const std::vector<float>& q = t.p[f];
        float x = q[0], y = q[1];
        for (uint32_t i = 1; i < kArc; ++i) {
            const float th = 0.5f * kPi * static_cast<float>(i - 1u) / static_cast<float>(kArc - 2u);
            x += 0.05f * std::sin(th);
            y -= 0.05f * std::cos(th);
            const float dx = q[i * 3u] - x, dy = q[i * 3u + 1u] - y, dz = q[i * 3u + 2u] - q[2];
            const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
            worst = std::isfinite(d) ? std::fmax(worst, d) : 1.0e9f;
        }
    }
    return worst;
}

// A 1 m strand of hair (21 nodes, the hair preset, angle limit 0.7) and a leg-like capsule that pushes against its middle
// at 0.3 m/s, 2 cm past the rest line, and stays there for 3 s.
constexpr uint32_t kHair = 21u;
constexpr float kLegRadius = 0.07f, kHairRadius = 0.015f, kLegY = 1.0f;
float leg_x(uint32_t k) { return -0.2f + 0.3f * std::fmin(static_cast<float>(k) / 60.0f, 0.22f / 0.3f); }
Mat4 still(uint32_t) { return mat_translate(0.0f, 1.5f, 0.0f); }
Mat4 leg(uint32_t k) { return mat_translate(leg_x(k), kLegY, 0.0f); }
ModelBuilder push_model(bool flag) {
    ModelBuilder mb;
    mb.add_hanging_chain(kHair, 0.05f, 0);
    MiyuraChainDesc& ch = mb.chains[0];
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | MIYURA_CHAIN_FLAG_ANGLE_LIMIT |
               (flag ? MIYURA_CHAIN_FLAG_NO_CHILD_PULL : 0u);
    ch.stiffness_rate = 24.0f;
    ch.damping_rate = 43.2f;
    ch.gravity_scale = 0.55f;
    ch.root_linear_inertia_scale = 0.6f;
    ch.root_angular_inertia_scale = 0.85f;
    ch.angle_limit_softness = 0.6f;
    for (uint32_t i = 1; i < kHair; ++i) {
        MiyuraChainNodeDesc& nd = mb.nodes[0][i];
        nd.radius = kHairRadius;
        nd.stiffness_mul = nd.damping_mul = 2.5f - 1.5f * static_cast<float>(i) / static_cast<float>(kHair - 1u);
        nd.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        nd.cone_limit_pos_x = nd.cone_limit_neg_x = nd.cone_limit_pos_z = nd.cone_limit_neg_z = 0.7f;
    }
    mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, -0.3f, 0.0f, 0.0f, 0.3f, kLegRadius));
    mb.desc.collider_transform_slot_count = 1u;
    return mb;
}

std::string line(const char* name, const Trace& t) { return std::string(name) + " " + std::to_string(t.p.size()) + " " + t.sha; }
Trace arc(bool flag) {
    ModelBuilder mb = arc_model(flag);
    return play(mb, 360u, nudge, nullptr);
}
Trace push(bool flag) {
    ModelBuilder mb = push_model(flag);
    return play(mb, 224u, still, leg);
}

}  // namespace

TEST(a_bent_chain_settles_after_a_nudge) {
    // The nudge may swell on its way down the chain (to about 1 cm here), so only the windows count.
    CHECK(off_rest(arc(true), 3u) < 1.0e-4f);
    CHECK(off_rest(arc(false), 6u) > 1.0e-2f);  // the case the flag exists for
}

TEST(a_chain_pushed_by_a_capsule_stays_on_its_side) {
    const Trace t = push(true);
    CHECK_EQ(t.p.size(), 224u);
    float pen = 0.0f;
    uint32_t wrong = 0u;
    for (size_t f = 0; f < t.p.size(); ++f)
        for (uint32_t i = 1; i < kHair; ++i) {
            const float x = t.p[f][i * 3u] - leg_x(static_cast<uint32_t>(f) + 1u), y = t.p[f][i * 3u + 1u] - kLegY;
            pen = std::fmax(pen, kLegRadius + kHairRadius - std::sqrt(x * x + y * y));
            if (f + 1u == t.p.size() && std::fabs(y) < 0.05f && x < 0.0f) ++wrong;
        }
    CHECK_EQ(wrong, 0u);
    CHECK(pen < 0.025f);
    std::printf("  deepest penetration %.1f mm\n", static_cast<double>(pen) * 1000.0);
}

TEST(the_flag_is_a_cold_setting) {
    MiyuraInstance* inst = nullptr;
    {  // bit 11 is known, the bit above the known ones is not
        ModelBuilder mb = arc_model(false);
        mb.chains[0].flags = MIYURA_CHAIN_FLAGS_KNOWN + 1u;
        mb.finalize();
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_VALIDATION_FAILED);
        CHECK(inst == nullptr);
        CHECK_EQ(MIYURA_CHAIN_FLAG_NO_CHILD_PULL, 1u << 11);
        CHECK_EQ(MIYURA_CHAIN_FLAGS_KNOWN & MIYURA_CHAIN_FLAG_NO_CHILD_PULL, 1u << 11);
    }
    ModelBuilder off = arc_model(false), on = arc_model(true);
    off.finalize();
    on.finalize();
    for (uint32_t mode : {MIYURA_RUN_MODE_REFERENCE, MIYURA_RUN_MODE_FAST}) {  // v2 and v3 snapshots
        MiyuraInstance *a = nullptr, *b = nullptr;
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = mode;
        ci.model = &off.desc;
        CHECK_EQ(miyura_create_ex(&ci, &a, nullptr), MIYURA_OK);
        ci.model = &on.desc;
        CHECK_EQ(miyura_create_ex(&ci, &b, nullptr), MIYURA_OK);
        if (!a || !b) return;
        MiyuraDigestSet da{}, db{};
        da.struct_size = db.struct_size = sizeof da;
        CHECK_EQ(miyura_query_digests(a, &da), MIYURA_OK);
        CHECK_EQ(miyura_query_digests(b, &db), MIYURA_OK);
        CHECK(std::memcmp(da.config, db.config, 32) != 0);
        CHECK(std::memcmp(da.topology, db.topology, 32) == 0);
        CHECK(std::memcmp(da.params, db.params, 32) == 0);
        size_t n = 0, w = 0;
        CHECK_EQ(miyura_snapshot_size(a, &n), MIYURA_OK);
        std::vector<uint8_t> s(n);
        CHECK_EQ(miyura_snapshot_save(a, s.data(), n, &w), MIYURA_OK);
        CHECK_EQ(miyura_snapshot_load(b, s.data(), n),
                 mode == MIYURA_RUN_MODE_REFERENCE ? MIYURA_ERR_CORRUPT_SNAPSHOT : MIYURA_ERR_SNAPSHOT_MISMATCH);
        CHECK_EQ(miyura_snapshot_load(a, s.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_update_params(a, &on.desc, nullptr, nullptr), MIYURA_ERR_VALIDATION_FAILED);
        CHECK_EQ(miyura_update_params(b, &on.desc, nullptr, nullptr), MIYURA_OK);
        miyura_destroy(a);
        miyura_destroy(b);
    }
}

TEST(flagged_chains_match_their_recorded_output) {
    std::ifstream in(std::string(MIYURA_TEST_DATA_DIR) + "/golden_no_child_pull/manifest.txt");
    std::vector<std::string> want;
    std::string l;
    while (std::getline(in, l)) {
        if (!l.empty() && l.back() == '\r') l.pop_back();
        if (!l.empty() && l[0] != '#') want.push_back(l);
    }
    const std::vector<std::string> got = {line("arc_nudge", arc(true)), line("capsule_push", push(true))};
    CHECK(got == want);
    if (got != want)
        for (const std::string& g : got) std::printf("  got %s\n", g.c_str());
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--emit") == 0) {
        std::printf("%s\n%s\n", line("arc_nudge", arc(true)).c_str(), line("capsule_push", push(true)).c_str());
        return 0;
    }
    return tfw::run_all(argc, argv);
}
