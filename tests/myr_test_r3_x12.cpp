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

constexpr uint32_t kX12 = miyura::kExtX12;

struct Rec {
    uint32_t chain = 0u, mode = 2u, flags = 3u;
    float ext = 0.1f, radius = 0.0f, max_push = 1.0f, axial = 0.0f;
};
std::vector<uint32_t> block(const std::vector<Rec>& recs) {
    std::vector<uint32_t> w = {static_cast<uint32_t>(16u + 28u * recs.size()), static_cast<uint32_t>(recs.size()), 0u, 0u};
    for (const Rec& r : recs) {
        w.push_back(r.chain);
        w.push_back(r.mode);
        w.push_back(r.flags);
        for (float f : {r.ext, r.radius, r.max_push, r.axial}) w.push_back(tfw::fbits(f));
    }
    return w;
}

// Two 5-node chains (0.05 m segments) hanging from slots 0 and 1; slot 1 sits 1 m away on x.
struct Scene {
    ModelBuilder mb;
    explicit Scene(bool ground = false, bool sphere = false) {
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(5, 0.05f, 1);
        for (MiyuraChainDesc& c : mb.chains) c.flags |= MIYURA_CHAIN_FLAG_GROUND;  // follows stage E's gate
        if (ground) {
            mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
            mb.ground.offset = -0.27f;
        }
        if (sphere) mb.colliders.push_back(default_sphere_collider(-1, 0xFFFFFFFFu, 0.02f, -0.33f, 0.0f, 0.05f));
        mb.finalize();
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, const std::vector<uint32_t>* blk, bool select = true,
                     MiyuraErrorInfo* err = nullptr, MiyuraStatus want = MIYURA_OK) {
    MiyuraExtensionSelect sel{kX12, 2u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX12;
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

void pose(FrameBuilder& fb, uint32_t k) {
    const double a = 0.3 * std::sin(0.15 * static_cast<double>(k));
    fb.roots[0] = mat_rot_z(a, 0.0f, 0.0f, 0.0f);
    fb.roots[1] = mat_rot_z(-a, 1.0f, 0.0f, 0.0f);
    fb.finalize();
}

miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }

bool near(float a, float b, float tol = 1e-6f) { return std::fabs(a - b) <= tol; }

}  // namespace

// a horizontal last segment (L_c = 0.1, ell = 0.1) whose proxy is pushed up 0.1 by the ground: the last node
// rises 0.05 (alpha = 0.5); axial pushes are dropped with axial_feedback 0 and scaled with it; the cap clamps; a
// pinned last node, mode 0 and a cleared flag do nothing; a hit is recorded on node N-1. runs after stage E's
// length projection, so the moved segment is projected back to the bone length (0.05): the expected
// point is the hand-computed one pulled onto that length.
TEST(r3_x12_leverage_by_hand) {
    Scene sc;
    struct Case {
        V3 a, b;
        float gy, max_push, axial;
        V3 want;
    };
    // ground plane y = gy (offset), proxy radius 0
    const Case cases[] = {
        {{0.0f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}, 0.1f, 1.0f, 0.0f, {0.1f, 0.05f, 0.0f}},
        // capped: D = 0.2 * 0.05 = 0.01
        {{0.0f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}, 0.1f, 0.2f, 0.0f, {0.1f, 0.01f, 0.0f}},
        // vertical segment pointing down: the push is axial only
        {{0.0f, 0.0f, 0.0f}, {0.0f, -0.1f, 0.0f}, -0.15f, 1.0f, 0.0f, {0.0f, -0.1f, 0.0f}},
        {{0.0f, 0.0f, 0.0f}, {0.0f, -0.1f, 0.0f}, -0.15f, 1.0f, 0.5f, {0.0f, -0.075f, 0.0f}},
        // clear of the ground: nothing
        {{0.0f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}, -0.1f, 1.0f, 1.0f, {0.1f, 0.0f, 0.0f}},
    };
    for (uint32_t ci = 0; ci < 5u; ++ci) {
        const Case& cs = cases[ci];
        Rec r;
        r.max_push = cs.max_push;
        r.axial = cs.axial;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        S.p[3] = cs.a;
        S.p[4] = cs.b;
        miyura::GroundParam g;
        g.flags = MIYURA_GROUND_FLAG_ENABLED;
        g.offset = cs.gy;
        miyura::ChainContacts ct{};
        miyura::ExtCall x;
        x.hook = miyura::kHookCK;
        x.m = &inst->model;
        x.S = &S;
        x.rt = &inst->ext;
        x.slot = &inst->ext.slots[0];
        x.object = 0u;
        x.ground = &g;
        x.contacts = &ct;
        inst->ext.slots[0].d->hook(x);
        V3 want = cs.want;
        if (ci != 4u) {
            const V3 d = miyura::sub(want, cs.a);
            want = miyura::add(cs.a, miyura::mul(0.05f / std::sqrt(miyura::len2(d)), d));
        }
        CHECK(near(S.p[4].x, want.x) && near(S.p[4].y, want.y) && near(S.p[4].z, want.z));
        CHECK_EQ(ct.hit[4] != 0u, ci != 4u);
        CHECK(std::memcmp(&S.p[3], &cs.a, sizeof(V3)) == 0);
        // the same call on chain 1 (no record) and with the ground off: nothing
        const V3 before = S.p[4];
        x.object = 1u;
        inst->ext.slots[0].d->hook(x);
        x.object = 0u;
        g.flags = 0u;
        inst->ext.slots[0].d->hook(x);
        CHECK(std::memcmp(&S.p[4], &before, sizeof(V3)) == 0);
        miyura_destroy(inst);
    }
    // mode 0, flags without GROUND, a pinned last node: nothing
    for (int t = 0; t < 3; ++t) {
        Scene s2;
        if (t == 2) s2.mb.nodes[0][4].flags = MIYURA_NODE_FLAG_PINNED, s2.mb.finalize();
        Rec r;
        if (t == 0) r.mode = 0u;
        if (t == 1) r.flags = 1u;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* inst = make(s2.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        S.p[3] = V3{0.0f, 0.0f, 0.0f};
        S.p[4] = V3{0.1f, 0.0f, 0.0f};
        miyura::GroundParam g;
        g.flags = MIYURA_GROUND_FLAG_ENABLED;
        g.offset = 0.1f;
        miyura::ExtCall x;
        x.hook = miyura::kHookCK;
        x.m = &inst->model;
        x.S = &S;
        x.rt = &inst->ext;
        x.slot = &inst->ext.slots[0];
        x.object = 0u;
        x.ground = &g;
        inst->ext.slots[0].d->hook(x);
        CHECK(S.p[4].x == 0.1f && S.p[4].y == 0.0f);
        miyura_destroy(inst);
    }
}

// through real steps: the ground lies below the last node (-0.2) but above the proxy (-0.3); with GROUND the
// chain settles with its last node lifted / pushed aside, chain 1 (no record) equals the run without X12. The same for
// a static sphere under the proxy with STATIC only.
TEST(r3_x12_ground_and_static_through_steps) {
    for (int kind = 0; kind < 2; ++kind) {
        Scene sc(kind == 0, kind == 1);
        Rec r;
        r.flags = kind == 0 ? 2u : 1u;
        r.radius = 0.01f;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* on = make(sc.mb.desc, &blk);
        MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
        FrameBuilder fb(2u, 0u);
        OutputBuffer a(10u), b(10u);
        for (uint32_t k = 1u; k <= 120u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(on, &fb.in, &a.out), MIYURA_OK);
            CHECK_EQ(miyura_step(off, &fb.in, &b.out), MIYURA_OK);
            CHECK(std::memcmp(a.chain_mats.data() + 80, b.chain_mats.data() + 80, 80u * sizeof(float)) == 0);
        }
        CHECK(a.chain_mats != b.chain_mats);
        float pa[3], pb[3];
        a.node_pos(4u, pa);
        b.node_pos(4u, pb);
        if (kind == 0) {
            // the proxy (ell 0.1 past the last node along the last segment) is clear of the ground: y >= offset + r_x
            // (minus a small slack for the last substep's velocity), where the run without X12 leaves it 3 cm under
            CHECK(pa[1] > pb[1]);
            float p3[3];
            a.node_pos(3u, p3);
            const float dx = pa[0] - p3[0], dy = pa[1] - p3[1], dz = pa[2] - p3[2];
            const float l = std::sqrt(dx * dx + dy * dy + dz * dz);
            CHECK(std::fabs(l - 0.05f) < 1e-4f);
            CHECK(pa[1] + 0.1f * dy / l >= -0.27f + 0.01f - 2e-3f);
        } else {
            CHECK(std::fabs(pa[0] - pb[0]) + std::fabs(pa[1] - pb[1]) > 1e-3f);
        }
        miyura_destroy(off);
        miyura_destroy(on);
    }
}

// on chain 0 (bone length 0.05):
//  #3 an axial carry that would collapse the last segment keeps the bone length;
//  #4 skips a chain without the ground flag, scales the push by stiffness_scale, passes friction only with
//     TANGENT_FRICTION;
//  #5 skips node N-1 under the chain's global exclusion mask, carries a near-barrier-only push back without a
//     contact, and records a contact on a solid hit.
TEST(r3_x12_audit_fixes) {
    auto call = [](MiyuraInstance* inst, miyura::ExtHook hook, miyura::GroundParam* g, miyura::ChainContacts* ct) {
        const miyura::StateView S = view(inst);
        miyura::ExtCall x;
        x.hook = hook;
        x.m = &inst->model;
        x.S = &S;
        x.rt = &inst->ext;
        x.slot = &inst->ext.slots[0];
        x.object = 0u;
        x.ground = g;
        x.contacts = ct;
        inst->ext.slots[0].d->hook(x);
    };
    {  // #3: N-2 at y 0.06, N-1 at 0.01, ground y 0, ell 0.055, r_x 0.005, axial 1: the old carry reached length 0
        Scene sc;
        Rec r;
        r.ext = 0.055f;
        r.radius = 0.005f;
        r.axial = 1.0f;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        S.p[3] = V3{0.0f, 0.06f, 0.0f};
        S.p[4] = V3{0.0f, 0.01f, 0.0f};
        miyura::GroundParam g;
        g.flags = MIYURA_GROUND_FLAG_ENABLED;
        miyura::ChainContacts ct{};
        call(inst, miyura::kHookCK, &g, &ct);
        CHECK(near(std::sqrt(miyura::len2(miyura::sub(S.p[4], S.p[3]))), 0.05f));
        CHECK(near(S.p[4].x, 0.0f) && S.p[4].y < S.p[3].y);
        miyura_destroy(inst);
    }
    for (int t = 0; t < 3; ++t) {  // #4: horizontal segment, proxy 0.1 under the ground
        Scene sc;
        if (t == 0) sc.mb.chains[0].flags &= ~MIYURA_CHAIN_FLAG_GROUND, sc.mb.finalize();
        Rec r;
        r.ext = 0.05f;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        S.p[3] = V3{0.0f, 0.0f, 0.0f};
        S.p[4] = V3{0.05f, 0.0f, 0.0f};
        miyura::GroundParam g;
        g.flags = MIYURA_GROUND_FLAG_ENABLED | (t == 2 ? MIYURA_GROUND_FLAG_TANGENT_FRICTION : 0u);
        g.offset = 0.02f;
        g.static_friction = 0.8f;
        g.stiffness_scale = t == 1 ? 0.5f : 1.0f;
        miyura::ChainContacts ct{};
        call(inst, miyura::kHookCK, &g, &ct);
        if (t == 0) {
            CHECK(S.p[4].x == 0.05f && S.p[4].y == 0.0f);
            CHECK_EQ(ct.hit[4], 0u);
        } else {
            // full push 0.02 at the proxy, alpha 0.5: the node rises 0.01 (t 2) or 0.005 (soft ground, t 1), then
            // the segment is put back to 0.05
            const float rise = t == 1 ? 0.005f : 0.01f;
            const float l = std::sqrt(0.05f * 0.05f + rise * rise);
            CHECK(near(S.p[4].y, 0.05f * rise / l));
            CHECK(ct.hit[4] != 0u);
            CHECK(ct.fric[4] == (t == 2 ? 0.8f : 0.0f));
        }
        miyura_destroy(inst);
    }
    for (int t = 0; t < 3; ++t) {  // #5: static sphere under the proxy at (0.15, -0.3)
        Scene sc;
        // t 0: barrier zone only (distance 0.085, solid 0.05, barrier 0.04); t 1: same, node N-1 excluded; t 2: solid
        MiyuraColliderDesc cd = default_sphere_collider(-1, 0xFFFFFFFFu, 0.15f, t == 2 ? -0.33f : -0.385f, 0.0f, 0.05f);
        cd.flags |= MIYURA_COLL_FLAG_NEAR_BARRIER;
        cd.barrier_width = 0.04f;
        cd.barrier_stiffness = 0.5f;
        sc.mb.colliders.push_back(cd);
        if (t == 1) sc.mb.chains[0].node_exclude_global_mask = 1ULL << 4;
        sc.mb.finalize();
        Rec r;
        r.flags = 1u;
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        FrameBuilder fb(2u, 0u);
        OutputBuffer o(10u);
        pose(fb, 0u);
        CHECK_EQ(miyura_step(inst, &fb.in, &o.out), MIYURA_OK);  // fills the collider's substep transforms
        const miyura::StateView S = view(inst);
        S.p[3] = V3{0.0f, -0.3f, 0.0f};
        S.p[4] = V3{0.05f, -0.3f, 0.0f};
        miyura::ChainContacts ct{};
        call(inst, miyura::kHookCC, nullptr, &ct);
        if (t == 1) {
            CHECK(S.p[4].y == -0.3f);
        } else {
            CHECK(S.p[4].y > -0.3f + 1e-5f);
        }
        CHECK_EQ(ct.hit[4] != 0u, t == 2);
        miyura_destroy(inst);
    }
}

// no records, all mode 0 and all flags 0 are bit-identical to no extension.
TEST(r3_x12_neutral_equals_no_extension) {
    Scene sc(true, true);
    Rec r0;
    r0.mode = 0u;
    Rec r1;
    r1.chain = 1u;
    r1.flags = 0u;
    const std::vector<uint32_t> b1 = block({r0, r1});
    MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
    MiyuraInstance* def = make(sc.mb.desc, nullptr);
    MiyuraInstance* n = make(sc.mb.desc, &b1);
    FrameBuilder fb(2u, 0u, 1.0f / 30.0f);
    OutputBuffer a(10u), b(10u), c(10u);
    for (uint32_t k = 1u; k <= 60u; ++k) {
        pose(fb, k);
        fb.in.flags = (k == 20u) ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        CHECK_EQ(miyura_step(off, &fb.in, &a.out), MIYURA_OK);
        CHECK_EQ(miyura_step(def, &fb.in, &b.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &c.out), MIYURA_OK);
        CHECK(a.chain_mats == b.chain_mats);
        CHECK(a.chain_mats == c.chain_mats);
    }
    miyura_destroy(n);
    miyura_destroy(def);
    miyura_destroy(off);
}

// mapped: L1 STRUCT_SIZE, the rest VALIDATION_FAILED stage 4 at the field, sub_index = record.
TEST(r3_x12_block_checks) {
    Scene sc;
    struct Bad {
        std::vector<uint32_t> w;
        MiyuraStatus st;
        uint32_t off;
        int32_t sub;
    };
    std::vector<Bad> v;
    Rec a, b;
    b.chain = 1u;
    {
        auto w = block({a, b});
        w.push_back(0u);
        w[0] = static_cast<uint32_t>(w.size() * 4u);
        v.push_back({w, MIYURA_ERR_STRUCT_SIZE, 0u, -1});
        w = block({a, b});
        w[3] = 1u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 12u, -1});
    }
    auto with = [&](int idx, auto f) {
        Rec x = a, y = b;
        f(idx == 0 ? x : y);
        return block({x, y});
    };
    const uint32_t r1 = 16u + 28u;
    v.push_back({with(1, [](Rec& r) { r.flags = 4u; }), MIYURA_ERR_VALIDATION_FAILED, r1 + 8u, 1});
    v.push_back({with(1, [](Rec& r) { r.mode = 3u; }), MIYURA_ERR_VALIDATION_FAILED, r1 + 4u, 1});
    v.push_back({with(1, [](Rec& r) { r.chain = 0u; }), MIYURA_ERR_VALIDATION_FAILED, r1, 1});
    v.push_back({with(0, [](Rec& r) { r.mode = 1u; }), MIYURA_ERR_VALIDATION_FAILED, 16u + 4u, 0});
    v.push_back({with(1, [](Rec& r) { r.chain = 2u; }), MIYURA_ERR_VALIDATION_FAILED, r1, 1});
    v.push_back({with(0, [](Rec& r) { r.ext = -0.0f; }), MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    v.push_back({with(0, [](Rec& r) { r.ext = 10.5f; }), MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    v.push_back({with(1, [](Rec& r) { r.radius = NAN; }), MIYURA_ERR_VALIDATION_FAILED, r1 + 16u, 1});
    v.push_back({with(1, [](Rec& r) { r.max_push = 0.0f; }), MIYURA_ERR_VALIDATION_FAILED, r1 + 20u, 1});
    v.push_back({with(1, [](Rec& r) { r.max_push = 1.5f; }), MIYURA_ERR_VALIDATION_FAILED, r1 + 20u, 1});
    v.push_back({with(0, [](Rec& r) { r.axial = 1.0000001f; }), MIYURA_ERR_VALIDATION_FAILED, 16u + 24u, 0});
    for (const Bad& bd : v) {
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = make(sc.mb.desc, &bd.w, true, &e, bd.st);
        CHECK(inst == nullptr);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.field_offset, bd.off);
        CHECK_EQ(e.sub_index, bd.sub);
    }
    const std::vector<uint32_t> ok = block({b});  // one record, chain 1 only
    miyura_destroy(make(sc.mb.desc, &ok));
}

// mode, flags and the four floats update hot (equal to a new instance continuing the snapshot); the chain
// list is refused. Repeat runs are bit-exact.
TEST(r3_x12_hot_update_and_snapshot) {
    Scene sc(true, true);
    Rec r;
    r.radius = 0.01f;
    const std::vector<uint32_t> b0 = block({r});
    Rec r2 = r;
    r2.flags = 1u;
    r2.ext = 0.15f;
    r2.axial = 0.4f;
    const std::vector<uint32_t> b1 = block({r2});
    Rec r3 = r;
    r3.chain = 1u;
    const std::vector<uint32_t> bt = block({r3});
    MiyuraInstance* a = make(sc.mb.desc, &b0);
    MiyuraInstance* rep = make(sc.mb.desc, &b0);
    FrameBuilder fb(2u, 0u);
    OutputBuffer oa(10u), orp(10u);
    for (uint32_t k = 1u; k <= 40u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(rep, &fb.in, &orp.out), MIYURA_OK);
        CHECK(oa.chain_mats == orp.chain_mats);
    }
    const std::vector<uint8_t> s = snap(a);
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX12;
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    p.params_bytes = static_cast<uint32_t>(bt.size() * 4u);
    p.params = bt.data();
    CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_ERR_VALIDATION_FAILED);
    CHECK(snap(a) == s);
    p.params_bytes = static_cast<uint32_t>(b1.size() * 4u);
    p.params = b1.data();
    CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_OK);
    MiyuraInstance* n = make(sc.mb.desc, &b1);
    CHECK_EQ(miyura_snapshot_load_ex(n, s.data(), s.size(), nullptr, nullptr), MIYURA_OK);
    OutputBuffer on(10u);
    for (uint32_t k = 41u; k <= 80u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &on.out), MIYURA_OK);
        CHECK(oa.chain_mats == on.chain_mats);
    }
    CHECK(snap(a) == snap(n));
    miyura_destroy(n);
    miyura_destroy(rep);
    miyura_destroy(a);
}

// X12 with the stage E ground last writer: on a chain with the ground
// flag, after every step the proxy (ell past node N-1 on the last segment) stays above offset + margin + r_x, and
// the last segment keeps its length; without X12 the proxy sinks. Soft ground (stiffness_scale < 1) and a chain
// without the ground flag leave the writer off, so only the CK leverage push acts.
TEST(r3_x12_ground_last_writer) {
    for (int t = 0; t < 3; ++t) {
        Scene sc(true, false);
        sc.mb.chains[0].flags |= MIYURA_CHAIN_FLAG_GROUND;
        if (t == 1) sc.mb.ground.stiffness_scale = 0.5f;
        if (t == 2) sc.mb.chains[0].flags &= ~MIYURA_CHAIN_FLAG_GROUND;
        sc.mb.finalize();
        Rec r;
        r.flags = 2u;
        r.radius = 0.01f;
        r.max_push = 1.0e-6f;  // leverage push negligible: the writer does the work
        const std::vector<uint32_t> blk = block({r});
        MiyuraInstance* on = make(sc.mb.desc, &blk);
        MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
        FrameBuilder fb(2u, 0u);
        bool below_off = false, below_on = false;
        for (uint32_t k = 1u; k <= 120u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(on, &fb.in, nullptr), MIYURA_OK);
            CHECK_EQ(miyura_step(off, &fb.in, nullptr), MIYURA_OK);
            for (int w = 0; w < 2; ++w) {
                const miyura::StateView S = view(w ? on : off);
                const V3 a = S.p[3], b = S.p[4];
                const V3 d = miyura::sub(b, a);
                const float L = std::sqrt(miyura::len2(d));
                const float py = b.y + (0.1f * d.y / L);
                const bool below = py < (-0.27f + 0.01f - 1e-5f);
                (w ? below_on : below_off) |= below;
                if (w && t == 0) CHECK(std::fabs(L - 0.05f) < 1e-4f);
            }
        }
        CHECK(below_off);
        CHECK_EQ(below_on, t != 0);
        miyura_destroy(off);
        miyura_destroy(on);
    }
}

TFW_MAIN()
