// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "math/myr_vecmath.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_builtin.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
using miyura::V3;

namespace {

constexpr uint32_t kX9 = miyura::kExtX9;

struct Rec {
    uint32_t group = 1u, collide = 1u, first_depth = 1u, flags = 0u;
    float radius_scale = 1.0f;
};
std::vector<uint32_t> block(const std::vector<Rec>& recs, uint32_t iters = 1u, float k = 1.0f) {
    std::vector<uint32_t> w = {static_cast<uint32_t>(16u + 20u * recs.size()), static_cast<uint32_t>(recs.size()),
                               iters, tfw::fbits(k)};
    for (const Rec& r : recs) {
        w.push_back(r.group);
        w.push_back(r.collide);
        w.push_back(r.first_depth);
        w.push_back(r.flags);
        w.push_back(tfw::fbits(r.radius_scale));
    }
    return w;
}

MiyuraInstance* make(const MiyuraModelDesc& d, const std::vector<uint32_t>* blk, bool select = true,
                     MiyuraErrorInfo* err = nullptr, MiyuraStatus want = MIYURA_OK) {
    MiyuraExtensionSelect sel{kX9, 2u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX9;
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    if (blk) {
        p.params_bytes = static_cast<uint32_t>(blk->size() * 4u);
        p.params = blk->data();
        ps.count = 1u;
        ps.items = &p;
    }
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.model = &d;
    ci.extension_count = select ? 1u : 0u;
    ci.extensions = select ? &sel : nullptr;
    ci.ext_params = (select && blk) ? &ps : nullptr;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, err), want);
    return inst;
}

std::vector<uint8_t> snap(const MiyuraInstance* inst) {
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(inst, b.data(), n, &w), MIYURA_OK);
    return b;
}

miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }

void run_bx2(MiyuraInstance* inst, const miyura::StateView& S) {
    miyura::ExtCall x;
    x.hook = miyura::kHookBX2;
    x.m = &inst->model;
    x.S = &S;
    x.rt = &inst->ext;
    x.slot = &inst->ext.slots[0];
    x.object = miyura::kNoObject;
    inst->ext.slots[0].d->hook(x);
}

bool near3(V3 p, float x, float y, float z, float tol = 1e-5f) {
    return std::fabs(p.x - x) <= tol && std::fabs(p.y - y) <= tol && std::fabs(p.z - z) <= tol;
}

// Three chains of the hand case; slot c translated by x_c.
struct Scene {
    ModelBuilder mb;
    Scene(uint32_t chains, uint32_t nodes, float seg) {
        for (uint32_t c = 0; c < chains; ++c) mb.add_hanging_chain(nodes, seg, static_cast<int32_t>(c));
        mb.finalize();
    }
};

void pose(FrameBuilder& fb, uint32_t k, float gap) {
    const double a = 0.5 * std::sin(0.12 * static_cast<double>(k));
    for (uint32_t c = 0; c < fb.roots.size(); ++c)
        fb.roots[c] = mat_rot_z(c % 2u ? -a : a, gap * static_cast<float>(c), 0.0f, 0.0f);
    fb.finalize();
}

}  // namespace

// node 1 of chains 0 and 1 overlap (0.2 < R = 0.4) and split 1: 3 by mass (3 vs 1); chain 2 (other
// group) keeps its bits; bone lengths 2 leave the length repair inert. A pinned node gives its share to the other
// side; a pinned pair does nothing.
TEST(r3_x9_node_pair_by_hand) {
    Scene sc(3u, 2u, 2.0f);
    for (uint32_t c = 0; c < 3u; ++c) sc.mb.nodes[c][1].radius = 0.2f;
    sc.mb.nodes[0][1].mass = 3.0f;
    sc.mb.finalize();
    Rec r2;
    r2.group = r2.collide = 2u;
    const std::vector<uint32_t> blk = block({Rec{}, Rec{}, r2});
    MiyuraInstance* inst = make(sc.mb.desc, &blk);
    const miyura::StateView S = view(inst);
    const float xs[3] = {0.0f, 0.2f, 0.1f};
    for (uint32_t c = 0; c < 3u; ++c) {
        S.p[2u * c] = V3{xs[c], 0.0f, 0.0f};
        S.p[2u * c + 1u] = V3{xs[c], 1.0f, 0.0f};
    }
    const V3 p2 = S.p[5];
    run_bx2(inst, S);
    CHECK(near3(S.p[1], -0.05f, 1.0f, 0.0f));
    CHECK(near3(S.p[3], 0.35f, 1.0f, 0.0f));
    CHECK(std::memcmp(&S.p[5], &p2, sizeof(V3)) == 0);
    CHECK(S.p[0].x == 0.0f && S.p[2].x == 0.2f);  // roots never move
    miyura_destroy(inst);

    for (int t = 0; t < 2; ++t) {
        Scene s2(2u, 2u, 2.0f);
        for (uint32_t c = 0; c < 2u; ++c) s2.mb.nodes[c][1].radius = 0.2f;
        s2.mb.nodes[0][1].flags = MIYURA_NODE_FLAG_PINNED;
        if (t == 1) s2.mb.nodes[1][1].flags = MIYURA_NODE_FLAG_PINNED;
        s2.mb.finalize();
        const std::vector<uint32_t> b2 = block({Rec{}, Rec{}});
        MiyuraInstance* i2 = make(s2.mb.desc, &b2);
        const miyura::StateView S2 = view(i2);
        S2.p[0] = V3{0.0f, 0.0f, 0.0f};
        S2.p[1] = V3{0.0f, 1.0f, 0.0f};
        S2.p[2] = V3{0.2f, 0.0f, 0.0f};
        S2.p[3] = V3{0.2f, 1.0f, 0.0f};
        run_bx2(i2, S2);
        CHECK(near3(S2.p[1], 0.0f, 1.0f, 0.0f));
        CHECK(near3(S2.p[3], t == 0 ? 0.4f : 0.2f, 1.0f, 0.0f));
        miyura_destroy(i2);
    }
}

// segments (1, 2) of two chains cross 0.1 apart (R = 0.3), every node pair is farther than R: the segment
// pass pushes the four end points by (1 - t, t) with t = 0.5 and equal masses; without the segment flag on both
// chains nothing moves. The near end of a first-depth-1 segment is the root lock: the far end takes it all.
TEST(r3_x9_segment_pair_by_hand) {
    for (int t = 0; t < 3; ++t) {
        Scene sc(2u, 3u, 2.0f);
        for (uint32_t c = 0; c < 2u; ++c)
            for (uint32_t i = 1u; i < 3u; ++i) sc.mb.nodes[c][i].radius = 0.15f;
        sc.mb.finalize();
        Rec a, b;
        a.first_depth = b.first_depth = 2u;
        a.flags = 1u;
        b.flags = (t == 1) ? 0u : 1u;
        if (t == 2) a.first_depth = b.first_depth = 1u;
        const std::vector<uint32_t> blk = block({a, b});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        if (t < 2) {
            S.p[0] = V3{-0.5f, 2.0f, 0.0f};
            S.p[1] = V3{-0.5f, 1.0f, 0.0f};
            S.p[2] = V3{0.5f, 1.0f, 0.0f};
            S.p[3] = V3{0.0f, 2.1f, -0.5f};
            S.p[4] = V3{0.0f, 1.1f, -0.5f};
            S.p[5] = V3{0.0f, 1.1f, 0.5f};
        } else {  // segments (0, 1) cross; nodes 2 far apart
            S.p[0] = V3{-0.5f, 1.0f, 0.0f};
            S.p[1] = V3{0.5f, 1.0f, 0.0f};
            S.p[2] = V3{0.5f, 3.0f, 0.0f};
            S.p[3] = V3{0.0f, 1.1f, -0.5f};
            S.p[4] = V3{0.0f, 1.1f, 0.5f};
            S.p[5] = V3{0.0f, 1.1f, 2.5f};
        }
        std::vector<V3> p0(S.p, S.p + 6);
        run_bx2(inst, S);
        if (t == 0) {
            CHECK(near3(S.p[1], -0.5f, 0.95f, 0.0f) && near3(S.p[2], 0.5f, 0.95f, 0.0f));
            CHECK(near3(S.p[4], 0.0f, 1.15f, -0.5f) && near3(S.p[5], 0.0f, 1.15f, 0.5f));
        } else if (t == 1) {
            CHECK(std::memcmp(p0.data(), S.p, 6u * sizeof(V3)) == 0);
        } else {
            // roots unmoved, node 1 of each takes the whole share: (0, -0.1, 0) and (0, +0.1, 0)
            CHECK(std::memcmp(&S.p[0], &p0[0], sizeof(V3)) == 0 && std::memcmp(&S.p[3], &p0[3], sizeof(V3)) == 0);
            CHECK(near3(S.p[1], 0.5f, 0.9f, 0.0f) && near3(S.p[4], 0.0f, 1.2f, 0.5f));
        }
        miyura_destroy(inst);
    }
}

// chain_count 0, masks 0, stiffness 0 and pairs that never touch are bit-identical to no extension; with
// close chains and matching masks the run differs and the two chains end farther apart.
TEST(r3_x9_neutral_and_separation) {
    Scene sc(2u, 5u, 0.05f);
    for (uint32_t c = 0; c < 2u; ++c)
        for (uint32_t i = 1u; i < 5u; ++i) sc.mb.nodes[c][i].radius = 0.03f;
    sc.mb.finalize();
    Rec z;
    z.group = 0u;
    const std::vector<uint32_t> neutral[] = {block({}), block({z, z}), block({Rec{}, Rec{}}, 1u, 0.0f)};
    for (int far = 0; far < 2; ++far) {
        const float gap = far ? 0.02f : 1.0f;
        std::vector<MiyuraInstance*> v = {make(sc.mb.desc, nullptr, false)};
        for (const auto& b : neutral) v.push_back(make(sc.mb.desc, &b));
        const std::vector<uint32_t> on = block({Rec{}, Rec{}}, 3u);
        v.push_back(make(sc.mb.desc, &on));
        FrameBuilder fb(2u, 0u, 1.0f / 30.0f);
        std::vector<OutputBuffer*> o;
        for (size_t i = 0; i < v.size(); ++i) o.push_back(new OutputBuffer(10u));
        for (uint32_t k = 1u; k <= 60u; ++k) {
            pose(fb, k, gap);
            fb.in.flags = (k == 20u) ? MIYURA_FRAME_FLAG_RESET_STATE : (k == 25u ? MIYURA_FRAME_FLAG_PAUSE : 0u);
            for (size_t i = 0; i < v.size(); ++i) CHECK_EQ(miyura_step(v[i], &fb.in, &o[i]->out), MIYURA_OK);
            for (size_t i = 1; i + 1u < v.size(); ++i) CHECK(o[0]->chain_mats == o[i]->chain_mats);
            if (gap == 1.0f) CHECK(o[0]->chain_mats == o.back()->chain_mats);
        }
        if (gap != 1.0f) {
            CHECK(o[0]->chain_mats != o.back()->chain_mats);
            float a0[3], a1[3], b0[3], b1[3];
            o[0]->node_pos(4u, a0);
            o[0]->node_pos(9u, a1);
            o.back()->node_pos(4u, b0);
            o.back()->node_pos(9u, b1);
            const auto d = [](const float* p, const float* q) {
                return std::sqrt((p[0] - q[0]) * (p[0] - q[0]) + (p[1] - q[1]) * (p[1] - q[1]) +
                                 (p[2] - q[2]) * (p[2] - q[2]));
            };
            CHECK(d(b0, b1) > d(a0, a1));
        }
        for (size_t i = 0; i < v.size(); ++i) {
            delete o[i];
            miyura_destroy(v[i]);
        }
    }
}

// mapped: L1 STRUCT_SIZE, the rest VALIDATION_FAILED stage 4 at the field, sub_index = chain.
TEST(r3_x9_block_checks) {
    Scene sc(2u, 4u, 0.05f);
    struct Bad {
        std::vector<uint32_t> w;
        MiyuraStatus st;
        uint32_t off;
        int32_t sub;
    };
    std::vector<Bad> v;
    const uint32_t r1 = 16u + 20u;
    {
        auto w = block({Rec{}, Rec{}});
        w.push_back(0u);
        w[0] = static_cast<uint32_t>(w.size() * 4u);
        v.push_back({w, MIYURA_ERR_STRUCT_SIZE, 0u, -1});
    }
    Rec r;
    r.flags = 4u;  // bit 1 is the shell flag
    v.push_back({block({Rec{}, r}), MIYURA_ERR_VALIDATION_FAILED, r1 + 12u, 1});
    v.push_back({block({Rec{}, Rec{}, r}), MIYURA_ERR_VALIDATION_FAILED, r1 + 20u + 12u, 2});  // L2 before L3
    v.push_back({block({Rec{}}), MIYURA_ERR_VALIDATION_FAILED, 4u, -1});
    r = Rec{};
    r.first_depth = 0u;
    v.push_back({block({r, Rec{}}), MIYURA_ERR_VALIDATION_FAILED, 16u + 8u, 0});
    r.first_depth = 4u;
    v.push_back({block({Rec{}, r}), MIYURA_ERR_VALIDATION_FAILED, r1 + 8u, 1});
    v.push_back({block({Rec{}, Rec{}}, 0u), MIYURA_ERR_VALIDATION_FAILED, 8u, -1});
    v.push_back({block({Rec{}, Rec{}}, 9u), MIYURA_ERR_VALIDATION_FAILED, 8u, -1});
    v.push_back({block({Rec{}, Rec{}}, 1u, -0.0f), MIYURA_ERR_VALIDATION_FAILED, 12u, -1});
    v.push_back({block({Rec{}, Rec{}}, 1u, 1.0000001f), MIYURA_ERR_VALIDATION_FAILED, 12u, -1});
    r = Rec{};
    r.radius_scale = -0.0f;
    v.push_back({block({r, Rec{}}), MIYURA_ERR_VALIDATION_FAILED, 16u + 16u, 0});
    r.radius_scale = 100.00001f;
    v.push_back({block({Rec{}, r}), MIYURA_ERR_VALIDATION_FAILED, r1 + 16u, 1});
    for (const Bad& bd : v) {
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = make(sc.mb.desc, &bd.w, true, &e, bd.st);
        CHECK(inst == nullptr);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.field_offset, bd.off);
        CHECK_EQ(e.sub_index, bd.sub);
    }
    r = Rec{};
    r.radius_scale = 100.0f;
    r.first_depth = 3u;
    const std::vector<uint32_t> ok = block({r, Rec{}}, 8u, 1.0f);
    miyura_destroy(make(sc.mb.desc, &ok));
}

// iteration_count, repulsion_stiffness and radius_scale update hot (equal to a new instance continuing the
// snapshot); masks, first_depth and flags are refused. Repeat runs are bit-exact.
TEST(r3_x9_hot_update_and_snapshot) {
    Scene sc(2u, 5u, 0.05f);
    for (uint32_t c = 0; c < 2u; ++c)
        for (uint32_t i = 1u; i < 5u; ++i) sc.mb.nodes[c][i].radius = 0.03f;
    sc.mb.finalize();
    Rec a, b;
    a.flags = b.flags = 1u;
    const std::vector<uint32_t> b0 = block({a, b}, 2u, 0.8f);
    Rec a2 = a;
    a2.radius_scale = 1.5f;
    const std::vector<uint32_t> b1 = block({a2, b}, 4u, 0.5f);
    MiyuraInstance* x = make(sc.mb.desc, &b0);
    MiyuraInstance* rep = make(sc.mb.desc, &b0);
    FrameBuilder fb(2u, 0u);
    OutputBuffer ox(10u), orp(10u);
    for (uint32_t k = 1u; k <= 40u; ++k) {
        pose(fb, k, 0.02f);
        CHECK_EQ(miyura_step(x, &fb.in, &ox.out), MIYURA_OK);
        CHECK_EQ(miyura_step(rep, &fb.in, &orp.out), MIYURA_OK);
        CHECK(ox.chain_mats == orp.chain_mats);
    }
    const std::vector<uint8_t> s = snap(x);
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX9;
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    for (int t = 0; t < 4; ++t) {
        Rec y = a;
        if (t == 0) y.group = 3u;
        if (t == 1) y.collide = 3u;
        if (t == 2) y.first_depth = 2u;
        if (t == 3) y.flags = 0u;
        const std::vector<uint32_t> bt = block({y, b}, 2u, 0.8f);
        p.params_bytes = static_cast<uint32_t>(bt.size() * 4u);
        p.params = bt.data();
        CHECK_EQ(miyura_update_params(x, &sc.mb.desc, &ps, nullptr), MIYURA_ERR_VALIDATION_FAILED);
    }
    CHECK(snap(x) == s);
    p.params_bytes = static_cast<uint32_t>(b1.size() * 4u);
    p.params = b1.data();
    CHECK_EQ(miyura_update_params(x, &sc.mb.desc, &ps, nullptr), MIYURA_OK);
    MiyuraInstance* n = make(sc.mb.desc, &b1);
    CHECK_EQ(miyura_snapshot_load_ex(n, s.data(), s.size(), nullptr, nullptr), MIYURA_OK);
    OutputBuffer on(10u);
    for (uint32_t k = 41u; k <= 80u; ++k) {
        pose(fb, k, 0.02f);
        CHECK_EQ(miyura_step(x, &fb.in, &ox.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &on.out), MIYURA_OK);
        CHECK(ox.chain_mats == on.chain_mats);
    }
    CHECK(snap(x) == snap(n));
    miyura_destroy(n);
    miyura_destroy(rep);
    miyura_destroy(x);
}

namespace {

// scene: six 3-node shell chains (0.1 segments) hanging on a 0.1 m circle round the y axis, one hair chain
// (3 nodes, long bones so the length repair stays inert). Every non-root radius 0.02.
constexpr uint32_t kSkirt = 6u, kHair = 6u;
struct ShellScene {
    ModelBuilder mb;
    ShellScene() {
        for (uint32_t c = 0; c < kSkirt; ++c) mb.add_hanging_chain(3, 0.1f, static_cast<int32_t>(c));
        mb.add_hanging_chain(3, 1.0f, static_cast<int32_t>(kSkirt));
        for (auto& nv : mb.nodes)
            for (size_t i = 1; i < nv.size(); ++i) nv[i].radius = 0.02f;
        mb.finalize();
    }
};
V3 skirt_at(uint32_t c, float y) {
    const double a = 3.14159265358979 * static_cast<double>(c) / 3.0;
    return V3{static_cast<float>(0.1 * std::cos(a)), y, static_cast<float>(0.1 * std::sin(a))};
}
std::vector<uint32_t> shell_block(uint32_t shell_chains, uint32_t hair_flags = 0u) {
    std::vector<Rec> recs;
    for (uint32_t c = 0; c < kSkirt; ++c) {
        Rec r;
        r.group = 1u;
        r.collide = 3u;
        r.flags = c < shell_chains ? 2u : 0u;
        recs.push_back(r);
    }
    Rec h;
    h.group = 2u;
    h.collide = 1u;
    h.flags = hair_flags;
    recs.push_back(h);
    return block(recs);
}
void place_skirt(const miyura::StateView& S) {
    for (uint32_t c = 0; c < kSkirt; ++c)
        for (uint32_t i = 0; i < 3u; ++i) S.p[3u * c + i] = skirt_at(c, -0.1f * static_cast<float>(i));
}

}  // namespace

// a hair node just inside a shell node (radially, within its band) is pushed out to the outer surface
// alone (the shell node keeps its bits); without the shell flag the same hit pushes the hair inward.
TEST(r3_x9_shell_outward_pair) {
    ShellScene sc;
    for (int shell = 0; shell < 2; ++shell) {
        const std::vector<uint32_t> blk = shell_block(shell ? kSkirt : 0u);
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        place_skirt(S);
        const uint32_t h0 = 3u * kHair;
        S.p[h0] = V3{0.4f, 0.1f, 0.0f};
        S.p[h0 + 1u] = V3{0.3f, -0.05f, 0.0f};
        S.p[h0 + 2u] = V3{0.09f, -0.1f, 0.0f};
        const V3 skirt_node = S.p[1];
        run_bx2(inst, S);
        if (shell) {
            CHECK(std::memcmp(&S.p[1], &skirt_node, sizeof(V3)) == 0);
            CHECK(S.p[h0 + 2u].x >= 0.14f - 1e-5f);  // to the outer surface (the ring may push it further out)
        } else {
            CHECK(S.p[1].x > skirt_node.x);
            CHECK(S.p[h0 + 2u].x < 0.09f);
        }
        miyura_destroy(inst);
    }
}

// a hair node inside the ring between shell chains 0 and 1, touching no shell node, is pushed out along
// the chord's outward normal to gap = mean shell radius + its own radius past the chord. A ring needs 4 members:
// with the shell flag on 3 chains only nothing happens.
TEST(r3_x9_shell_chord_block) {
    ShellScene sc;
    for (int t = 0; t < 2; ++t) {
        const std::vector<uint32_t> blk = shell_block(t == 0 ? kSkirt : 3u);
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        place_skirt(S);
        const uint32_t h0 = 3u * kHair;
        S.p[h0] = V3{0.4f, 0.1f, 0.0f};
        S.p[h0 + 1u] = V3{0.3f, 0.0f, 0.0f};
        const V3 q{0.06f, -0.1f, 0.035f};
        S.p[h0 + 2u] = q;
        std::vector<V3> before(S.p, S.p + 21);
        run_bx2(inst, S);
        if (t == 0) {
            const double c30 = std::sqrt(3.0) * 0.5;
            const double apothem = 0.1 * c30;
            const double radial = 0.06 * c30 + 0.035 * 0.5;
            const double push = (0.04 + apothem) - radial;
            CHECK(near3(S.p[h0 + 2u], static_cast<float>(0.06 + push * c30), -0.1f,
                        static_cast<float>(0.035 + push * 0.5), 1e-4f));
            CHECK(std::memcmp(S.p, before.data(), 18u * sizeof(V3)) == 0);  // the shell is not pushed
            CHECK(std::memcmp(&S.p[h0 + 1u], &before[h0 + 1u], sizeof(V3)) == 0);
        } else {
            CHECK(std::memcmp(S.p, before.data(), 21u * sizeof(V3)) == 0);
        }
        miyura_destroy(inst);
    }
}

// a hair node above the top rim (u < u_top) and radially inside a shell node is pushed outward while
// the shell node keeps still (before, both moved outward together and the gap did not open).
TEST(r3_x9_shell_above_rim_keeps_shell) {
    ShellScene sc;
    const std::vector<uint32_t> blk = shell_block(kSkirt);
    MiyuraInstance* inst = make(sc.mb.desc, &blk);
    const miyura::StateView S = view(inst);
    place_skirt(S);
    S.p[1] = V3{0.1f, -0.005f, 0.0f};  // shell node C of chain 0 just under its root
    const uint32_t h0 = 3u * kHair;
    S.p[h0] = V3{0.4f, 0.3f, 0.0f};
    S.p[h0 + 1u] = V3{0.4f, 0.2f, 0.0f};
    S.p[h0 + 2u] = V3{0.08f, 0.01f, 0.0f};  // Q: above the rim, radially inside C, 0.025 from it (R = 0.04)
    const V3 c_before = S.p[1];
    run_bx2(inst, S);
    CHECK(std::memcmp(&S.p[1], &c_before, sizeof(V3)) == 0);
    CHECK(S.p[h0 + 2u].x > 0.08f);
    miyura_destroy(inst);
}

// only chains 0, 1, 2 (0, 60, 120 degrees) reach the hair's height. The chord push is taken about the
// ring axis, so it points outward (before, the centroid of the three left the axis and the push pointed inward);
// with radius_scale 1.5 on the shell the chord wall thickens with it (still clear of every shell node).
TEST(r3_x9_shell_chord_one_side) {
    ShellScene sc;
    for (int t = 0; t < 2; ++t) {
        std::vector<uint32_t> blk = shell_block(kSkirt);
        if (t == 1)
            for (uint32_t c = 0; c < kSkirt; ++c) blk[4u + 5u * c + 4u] = tfw::fbits(1.5f);
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        place_skirt(S);
        for (uint32_t c = 3u; c < kSkirt; ++c)  // chains 3..5 end just under their roots
            for (uint32_t i = 1u; i < 3u; ++i) S.p[3u * c + i] = skirt_at(c, -0.01f * static_cast<float>(i));
        const uint32_t h0 = 3u * kHair;
        S.p[h0] = V3{0.4f, 0.1f, 0.0f};
        S.p[h0 + 1u] = V3{0.3f, 0.0f, 0.0f};
        const V3 q{0.0267f, -0.1f, 0.0333f};
        S.p[h0 + 2u] = q;
        run_bx2(inst, S);
        const V3 p = S.p[h0 + 2u];
        const double c30 = std::sqrt(3.0) * 0.5;
        const double radial = q.x * c30 + q.z * 0.5;
        const double gap = (t == 1 ? 0.03 : 0.02) + 0.02;  // shell radius (scaled) + hair radius
        const double push = (gap + 0.1 * c30) - radial;
        CHECK(near3(p, static_cast<float>(q.x + push * c30), -0.1f, static_cast<float>(q.z + push * 0.5), 1e-4f));
        miyura_destroy(inst);
    }
}

// Without a ring (shell flag on fewer than 4 chains of a group) the run is bit-identical to no shell flag at all.
TEST(r3_x9_shell_without_ring_is_unchanged) {
    ShellScene sc;
    const std::vector<uint32_t> b0 = shell_block(0u), b3 = shell_block(3u);
    MiyuraInstance* a = make(sc.mb.desc, &b0);
    MiyuraInstance* c = make(sc.mb.desc, &b3);
    FrameBuilder fb(7u, 0u);
    OutputBuffer oa(21u), oc(21u);
    for (uint32_t k = 1u; k <= 60u; ++k) {
        const double ang = 0.4 * std::sin(0.1 * static_cast<double>(k));
        for (uint32_t s = 0; s < kSkirt; ++s) {
            const V3 p = skirt_at(s, 0.0f);
            fb.roots[s] = mat_rot_z(ang, p.x, 0.0f, p.z);
        }
        fb.roots[kHair] = mat_rot_z(-ang, 0.12f, 0.05f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(c, &fb.in, &oc.out), MIYURA_OK);
        CHECK(oa.chain_mats == oc.chain_mats);
    }
    miyura_destroy(c);
    miyura_destroy(a);
}

TFW_MAIN()
