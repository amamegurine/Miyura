// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "r1_scene.h"
#include "r4_alloc.h"
#include "runtime/myr_ext_builtin.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kNone = 0xFFFFFFFFu;

// Hot values: X2 stiffness, X5 translation ratio, X9 repulsion stiffness, X12 max push ratio.
struct Hot {
    float x2_k = 0.6f, x5_tr = 0.4f, x9_k = 0.8f, x12_push = 0.5f;
};

struct Blocks {
    std::vector<uint32_t> x2, x5, x9, x12;
    MiyuraExtensionParams p[4]{};
    MiyuraExtensionParamSet set{};
    explicit Blocks(const Hot& h) {
        // X2: link (0, 1) over depths 1..2, rest 0.1 each
        x2 = {16u + 32u + 8u, 2u, 1u, 2u, 0u, 1u, 1u, 2u, tfw::fbits(h.x2_k), tfw::fbits(1.05f), 0u, 0u,
              tfw::fbits(0.1f), tfw::fbits(0.1f)};
        // X5: both chains, ratios and a fade policy (no reference)
        x5 = {16u + 36u * 2u, 2u, 0u, 0u};
        for (int c = 0; c < 2; ++c)
            for (uint32_t w : {tfw::fbits(h.x5_tr), tfw::fbits(0.3f), tfw::fbits(-1.0f), 0u, tfw::fbits(1.0f), 0u, kNone, 3u,
                               4u})
                x5.push_back(w);
        // X9: both chains in group 1 colliding with group 1, segments on
        x9 = {16u + 20u * 2u, 2u, 2u, tfw::fbits(h.x9_k)};
        for (int c = 0; c < 2; ++c)
            for (uint32_t w : {1u, 1u, 1u, 1u, tfw::fbits(1.0f)}) x9.push_back(w);
        // X12: chain 0, static and ground
        x12 = {16u + 28u, 1u, 0u, 0u, 0u, 2u, 3u, tfw::fbits(0.05f), tfw::fbits(0.01f), tfw::fbits(h.x12_push), tfw::fbits(0.2f)};
        const std::vector<uint32_t>* b[4] = {&x2, &x5, &x9, &x12};
        const uint32_t ids[4] = {miyura::kExtX2, miyura::kExtX5, miyura::kExtX9, miyura::kExtX12};
        for (int i = 0; i < 4; ++i) {
            p[i].struct_size = sizeof p[i];
            p[i].id = ids[i];
            p[i].params_bytes = static_cast<uint32_t>(b[i]->size() * 4u);
            p[i].params = b[i]->data();
        }
        set.struct_size = sizeof set;
        set.count = 4u;
        set.items = p;
    }
};

struct Scene {
    AllKinds k;
    Scene() {
        k.mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
        k.mb.ground.offset = -0.3f;
        k.mb.ground.static_friction = 0.5f;
        for (MiyuraChainDesc& c : k.mb.chains) c.flags |= MIYURA_CHAIN_FLAG_GROUND;
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, uint32_t mode, const Blocks* b) {
    const MiyuraExtensionSelect sel[4] = {{miyura::kExtX2, 2u}, {miyura::kExtX5, 2u}, {miyura::kExtX9, 2u}, {miyura::kExtX12, 2u}};
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = mode;
    ci.model = &d;
    ci.extension_count = b ? 4u : 0u;
    ci.extensions = b ? sel : nullptr;
    ci.ext_params = b ? &b->set : nullptr;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
    return inst;
}

struct Out {
    std::vector<float> cm, sb;
    MiyuraFrameOutput out{};
    Out() : cm(8u * 16u), sb(12u * 16u) {
        out.struct_size = sizeof out;
        out.chain_node_capacity = 8u;
        out.out_chain_transforms_4x4 = cm.data();
        out.sheet_bone_capacity = 12u;
        out.out_sheet_bone_transforms_4x4 = sb.data();
    }
    bool operator==(const Out& o) const {
        return std::memcmp(cm.data(), o.cm.data(), cm.size() * 4u) == 0 && std::memcmp(sb.data(), o.sb.data(), sb.size() * 4u) == 0;
    }
    bool finite() const {
        for (float v : cm)
            if (!std::isfinite(v)) return false;
        for (float v : sb)
            if (!std::isfinite(v)) return false;
        return true;
    }
};

std::vector<uint8_t> snap(const MiyuraInstance* inst) {
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(inst, b.data(), n, &w), MIYURA_OK);
    return b;
}

}  // namespace

TEST(r3_combo_all_four_reference_and_fast) {
    Scene sc;
    const MiyuraModelDesc& d = sc.k.desc();
    const Blocks b0{Hot{}};
    Hot h1;
    h1.x2_k = 0.9f;
    h1.x5_tr = 0.7f;
    h1.x9_k = 0.5f;
    h1.x12_push = 0.8f;
    const Blocks b1{h1};
    for (uint32_t mode : {static_cast<uint32_t>(MIYURA_RUN_MODE_REFERENCE), static_cast<uint32_t>(MIYURA_RUN_MODE_FAST)}) {
        MiyuraInstance* on = make(d, mode, &b0);
        MiyuraInstance* off = make(d, mode, nullptr);
        MiyuraInstanceLayout L{};
        L.struct_size = sizeof L;
        CHECK_EQ(miyura_query_instance_layout(on, &L), MIYURA_OK);
        CHECK_EQ(L.extension_count, 4u);
        FrameBuilder fb(3u, 2u);
        Out a, o;
        bool differ = false;
        for (uint32_t k = 1u; k <= 60u; ++k) {
            all_kinds_frame(fb, k);
            CHECK_EQ(miyura_step(on, &fb.in, &a.out), MIYURA_OK);
            CHECK_EQ(miyura_step(off, &fb.in, &o.out), MIYURA_OK);
            CHECK(a.finite());
            differ = differ || !(a == o);
        }
        CHECK(differ);
        size_t n = 0u;
        {
            AllocScope scope;
            for (uint32_t k = 61u; k <= 65u; ++k) {
                all_kinds_frame(fb, k);
                miyura_step(on, &fb.in, &a.out);
            }
            miyura_reset(on, &fb.in, 3u);
            miyura_warmup(on, &fb.in, 2u);
            miyura_update_params(on, &d, &b1.set, nullptr);
            miyura_update_params(on, &d, &b0.set, nullptr);
            miyura_step(on, &fb.in, &a.out);
            n = scope.count();
        }
        CHECK_EQ(n, 0u);
        CHECK(a.finite());
        miyura_destroy(off);
        miyura_destroy(on);
    }
}

TEST(r3_combo_hot_update_then_old_snapshot) {
    Scene sc;
    const MiyuraModelDesc& d = sc.k.desc();
    const Blocks b0{Hot{}};
    Hot h1;
    h1.x2_k = 0.9f;
    h1.x5_tr = 0.7f;
    h1.x9_k = 0.5f;
    h1.x12_push = 0.8f;
    const Blocks b1{h1};
    for (uint32_t mode : {static_cast<uint32_t>(MIYURA_RUN_MODE_REFERENCE), static_cast<uint32_t>(MIYURA_RUN_MODE_FAST)}) {
        MiyuraInstance* a = make(d, mode, &b0);
        MiyuraInstance* fresh = make(d, mode, &b1);
        FrameBuilder fb(3u, 2u);
        Out oa, of;
        for (uint32_t k = 1u; k <= 20u; ++k) {
            all_kinds_frame(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        }
        const std::vector<uint8_t> old = snap(a);
        for (uint32_t k = 21u; k <= 25u; ++k) {  // move on, then update and go back
            all_kinds_frame(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        }
        CHECK_EQ(miyura_update_params(a, &d, &b1.set, nullptr), MIYURA_OK);
        MiyuraSnapshotLoadReport ra{}, rf{};
        ra.struct_size = rf.struct_size = sizeof ra;
        CHECK_EQ(miyura_snapshot_load_ex(a, old.data(), old.size(), &ra, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_snapshot_load_ex(fresh, old.data(), old.size(), &rf, nullptr), MIYURA_OK);
        CHECK(ra.flags & MIYURA_LOAD_REPORT_PARAMS_DIFFER);
        CHECK(rf.flags & MIYURA_LOAD_REPORT_PARAMS_DIFFER);
        for (uint32_t k = 21u; k <= 50u; ++k) {
            all_kinds_frame(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
            CHECK_EQ(miyura_step(fresh, &fb.in, &of.out), MIYURA_OK);
            CHECK(oa == of);
        }
        CHECK(snap(a) == snap(fresh));
        miyura_destroy(fresh);
        miyura_destroy(a);
    }
    // a v2-format instance (REFERENCE, no extension): its model digest covers the parameters, so after a hot update
    // the snapshot taken before it no longer matches (the 2.0 contract reports a model digest mismatch as corrupt)
    Scene s1;
    s1.k.mb.chains[0].stiffness_rate = 9.0f;
    const MiyuraModelDesc& d1 = s1.k.desc();
    MiyuraInstance* v2 = make(d, MIYURA_RUN_MODE_REFERENCE, nullptr);
    FrameBuilder fb(3u, 2u);
    Out o;
    for (uint32_t k = 1u; k <= 10u; ++k) {
        all_kinds_frame(fb, k);
        CHECK_EQ(miyura_step(v2, &fb.in, &o.out), MIYURA_OK);
    }
    const std::vector<uint8_t> old = snap(v2);
    CHECK_EQ(miyura_snapshot_load(v2, old.data(), old.size()), MIYURA_OK);
    CHECK_EQ(miyura_update_params(v2, &d1, nullptr, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_snapshot_load(v2, old.data(), old.size()), MIYURA_ERR_CORRUPT_SNAPSHOT);
    miyura_destroy(v2);
}

// C-1 extension statistics: argument checks, all zero before any call, X9 candidate pairs, X5 fired / fade / jump
// total across calls, X2 / X12 counts after contact, and a failed call keeps the previous call's values.
TEST(r3_combo_extension_stats) {
    Scene sc;
    const MiyuraModelDesc& d = sc.k.desc();
    const Blocks b0{Hot{}};
    MiyuraInstance* on = make(d, MIYURA_RUN_MODE_REFERENCE, &b0);
    MiyuraInstance* off = make(d, MIYURA_RUN_MODE_REFERENCE, nullptr);
    MiyuraX2Stats s2{};
    MiyuraX5Stats s5{};
    MiyuraX9Stats s9{};
    MiyuraX12Stats s12{};
    const uint32_t kX2 = miyura::kExtX2, kX5 = miyura::kExtX5, kX9 = miyura::kExtX9, kX12 = miyura::kExtX12;
    CHECK_EQ(miyura_read_extension_stats(off, kX2, -1, &s2, sizeof s2), MIYURA_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(miyura_read_extension_stats(on, 99u, -1, &s2, sizeof s2), MIYURA_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(miyura_read_extension_stats(on, kX2, -1, &s2, 12u), MIYURA_ERR_STRUCT_SIZE);
    CHECK_EQ(miyura_read_extension_stats(on, kX2, 0, &s2, sizeof s2), MIYURA_ERR_INVALID_ARG);  // instance only
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 2, &s5, sizeof s5), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, -2, &s5, sizeof s5), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_read_extension_stats(nullptr, kX5, -1, &s5, sizeof s5), MIYURA_ERR_INVALID_ARG);
    // before any call: zero
    CHECK_EQ(miyura_read_extension_stats(on, kX9, -1, &s9, sizeof s9), MIYURA_OK);
    CHECK(s9.candidate_pairs == 0u && s9.hit_pairs == 0u && s9.max_push_m == 0.0f && s9.flags == 0u);
    FrameBuilder fb(3u, 2u);
    Out o;
    uint32_t x2_pulled = 0u, x12_hits = 0u;
    for (uint32_t k = 1u; k <= 60u; ++k) {
        all_kinds_frame(fb, k);
        CHECK_EQ(miyura_step(on, &fb.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_read_extension_stats(on, kX2, -1, &s2, sizeof s2), MIYURA_OK);
        CHECK_EQ(s2.active_links, 2u);
        x2_pulled += s2.pulled_pairs;
        if (s2.pulled_pairs) CHECK(s2.max_correction_m > 0.0f);
        CHECK_EQ(miyura_read_extension_stats(on, kX9, -1, &s9, sizeof s9), MIYURA_OK);
        CHECK_EQ(s9.candidate_pairs, 1u);
        CHECK_EQ(miyura_read_extension_stats(on, kX9, 1, &s9, sizeof s9), MIYURA_OK);
        CHECK_EQ(s9.candidate_pairs, 1u);
        CHECK_EQ(miyura_read_extension_stats(on, kX12, -1, &s12, sizeof s12), MIYURA_OK);
        x12_hits += s12.static_hits + s12.ground_hits;
        CHECK_EQ(miyura_read_extension_stats(on, kX12, 1, &s12, sizeof s12), MIYURA_OK);
        CHECK(s12.static_hits == 0u && s12.ground_hits == 0u);  // chain 1 has no record
        CHECK_EQ(miyura_read_extension_stats(on, kX5, -1, &s5, sizeof s5), MIYURA_OK);
        CHECK_EQ(s5.jump_count, 0u);
    }
    CHECK(x2_pulled > 0u);
    (void)x12_hits;
    // a 2 m jump of root slot 0 fires policy 3 on chain 0 (fade 4: 3 left), slot 1 stays: chain 1 quiet
    all_kinds_frame(fb, 61u);
    fb.roots[0].m[3] += 2.0f;
    fb.finalize();
    CHECK_EQ(miyura_step(on, &fb.in, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 0, &s5, sizeof s5), MIYURA_OK);
    CHECK(s5.fired_policy == 3u && s5.fade_remaining == 3u && s5.jump_count == 1u);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 1, &s5, sizeof s5), MIYURA_OK);
    CHECK(s5.fired_policy == 0u && s5.jump_count == 0u);
    all_kinds_frame(fb, 62u);
    fb.roots[0].m[3] += 2.0f;
    fb.finalize();
    CHECK_EQ(miyura_step(on, &fb.in, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, -1, &s5, sizeof s5), MIYURA_OK);
    CHECK(s5.fired_policy == 0u && s5.fade_remaining == 2u && s5.jump_count == 1u);
    // a failed call (non-finite root) keeps every record
    MiyuraX9Stats before9{}, after9{};
    MiyuraX5Stats before5{}, after5{};
    CHECK_EQ(miyura_read_extension_stats(on, kX9, -1, &before9, sizeof before9), MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 0, &before5, sizeof before5), MIYURA_OK);
    all_kinds_frame(fb, 63u);
    fb.roots[1].m[3] = std::nanf("");
    fb.finalize();
    CHECK(miyura_step(on, &fb.in, &o.out) != MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX9, -1, &after9, sizeof after9), MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 0, &after5, sizeof after5), MIYURA_OK);
    CHECK(std::memcmp(&before9, &after9, sizeof after9) == 0);
    CHECK(std::memcmp(&before5, &after5, sizeof after5) == 0);
    // a reset clears this call's counts but not the jump total
    all_kinds_frame(fb, 64u);
    CHECK_EQ(miyura_reset(on, &fb.in, 2u), MIYURA_OK);
    CHECK_EQ(miyura_read_extension_stats(on, kX5, 0, &s5, sizeof s5), MIYURA_OK);
    CHECK(s5.fired_policy == 0u && s5.jump_count == 1u);
    CHECK_EQ(miyura_read_extension_stats(on, kX2, -1, &s2, sizeof s2), MIYURA_OK);
    CHECK(s2.pulled_pairs == 0u && s2.max_correction_m == 0.0f);  // warmup substeps are not counted
    miyura_destroy(off);
    miyura_destroy(on);
}

TFW_MAIN()
