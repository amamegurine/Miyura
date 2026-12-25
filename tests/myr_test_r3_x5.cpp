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
using miyura::M4;
using miyura::V3;

namespace {

constexpr uint32_t kX5 = miyura::kExtX5;
constexpr uint32_t kNone = 0xFFFFFFFFu;

// Two 5-node chains on root slot 0 and 1, a reference slot 2.
struct Scene {
    ModelBuilder mb;
    Scene() {
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(5, 0.05f, 1);
        mb.desc.root_transform_slot_count = 3u;
        mb.finalize();
    }
};

struct Rec {
    float tr = -1.0f, rr = -1.0f, cap = -1.0f, w = 0.0f, thr_t = 0.0f, thr_r = 0.0f;
    uint32_t ref = kNone, policy = 0u, fade = 0u;
};
std::vector<uint32_t> block(const std::vector<Rec>& recs) {
    std::vector<uint32_t> w = {static_cast<uint32_t>(16u + 36u * recs.size()), static_cast<uint32_t>(recs.size()), 0u, 0u};
    for (const Rec& r : recs) {
        for (float f : {r.tr, r.rr, r.cap, r.w, r.thr_t, r.thr_r}) w.push_back(tfw::fbits(f));
        w.push_back(r.ref);
        w.push_back(r.policy);
        w.push_back(r.fade);
    }
    return w;
}

MiyuraInstance* make(const MiyuraModelDesc& d, const std::vector<uint32_t>* blk, bool select = true,
                     MiyuraErrorInfo* err = nullptr, MiyuraStatus want = MIYURA_OK) {
    MiyuraExtensionSelect sel{kX5, 2u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX5;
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
std::vector<uint8_t> base_of(const std::vector<uint8_t>& s) {
    uint32_t ver = 0u;
    std::memcpy(&ver, s.data() + 8u, 4u);
    if (ver == 3u) {
        uint64_t n = 0u;
        std::memcpy(&n, s.data() + 48u, 8u);
        return std::vector<uint8_t>(s.begin() + 192, s.begin() + 192 + static_cast<ptrdiff_t>(n));
    }
    return std::vector<uint8_t>(s.begin() + 64, s.end() - 32);
}

void pose(FrameBuilder& fb, uint32_t k, float jump_x = 0.0f) {
    const double a = 0.4 * std::sin(0.2 * static_cast<double>(k));
    fb.roots[0] = mat_rot_y(a, 0.03f * static_cast<float>(k) + jump_x, 0.0f, 0.0f);
    fb.roots[1] = mat_rot_z(0.5 * a, 0.2f, 0.01f * static_cast<float>(k), 0.0f);
    fb.roots[2] = mat_rot_y(0.3 * a, 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.finalize();
}

miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }
uint32_t* hstate(MiyuraInstance* inst, uint32_t c) {
    return inst->ext.hist.data() + inst->ext.slots[0].state_off / 4u + 2u * c;
}

miyura::ExtCall call(MiyuraInstance* inst, const miyura::StateView& S, miyura::ExtHook h) {
    miyura::ExtCall x;
    x.hook = h;
    x.m = &inst->model;
    x.S = &S;
    x.rt = &inst->ext;
    x.slot = &inst->ext.slots[0];
    return x;
}

M4 m4(const Mat4& a) {
    M4 r;
    std::memcpy(r.m, a.m, sizeof r.m);
    return r;
}

// ---- oracle of X5 for one chain on one substep ----
struct Carry {
    std::vector<V3> p, v;
    float alpha_lin, alpha_ang;
};
Carry oracle(const miyura::Model& m, const miyura::StateView& S, uint32_t c, const Rec& r, float h, float alpha_lin,
             float alpha_ang, bool full, uint32_t fade) {
    using namespace miyura;
    const float at0 = (r.tr >= 0.0f) ? r.tr : (1.0f - alpha_lin);
    const float ar0 = (r.rr >= 0.0f) ? r.rr : (1.0f - alpha_ang);
    float at = at0, ar = ar0, w = r.w;
    if (full) {
        at = ar = 1.0f;
        w = 0.0f;
    } else if (r.policy == 3u && fade > 0u) {
        const float f = static_cast<float>(fade) / static_cast<float>(r.fade);
        at = at0 + ((1.0f - at0) * f);
        ar = ar0 + ((1.0f - ar0) * f);
    }
    Carry out{{}, {}, 1.0f - at, 1.0f - ar};
    const ChainParam& ch = m.chains[c];
    const M4 M0 = S.root_sub0[ch.root_transform_slot], M1 = S.root_sub1[ch.root_transform_slot];
    const V3 t0 = translation(M0), T = sub(translation(M1), t0);
    for (uint32_t i = 0; i < ch.node_count; ++i) {
        V3 p = S.p[ch.first_node + i], v = S.v[ch.first_node + i];
        if (i > 0u) {
            const V3 rp = sub(p, t0);
            const V3 Om = sub(transform_dir(M1, inverse_vector(M0, rp)), rp);
            V3 shift = add(mul(at, T), mul(ar, Om));
            if (w > 0.0f) {
                const M4 R0 = S.root_sub0[r.ref], R1 = S.root_sub1[r.ref];
                const V3 tr0 = translation(R0), TR = sub(translation(R1), tr0);
                const V3 rq = sub(p, tr0);
                const V3 OmR = sub(transform_dir(R1, inverse_vector(R0, rq)), rq);
                shift = add(shift, mul(w, add(mul(1.0f - at, TR), mul(1.0f - ar, OmR))));
            }
            if (r.cap >= 0.0f) {
                const V3 SP = add(T, Om);
                shift = sub(SP, limit(sub(SP, shift), v3_zero(), r.cap * h));
            }
            p = add(p, shift);
            const V3 v_rot = transform_dir(M1, inverse_vector(M0, v));
            v = add(v, mul(ar, sub(v_rot, v)));
        }
        out.p.push_back(p);
        out.v.push_back(v);
    }
    return out;
}

}  // namespace

// the CA carry equals the oracle bit for bit for ratios, inheritance, reference blend,
// the inertia cap, full follow and the fade; a neutral record leaves everything to the base.
TEST(r3_x5_carry_matches_the_oracle) {
    std::vector<Rec> cases;
    {
        Rec r;
        r.tr = 1.0f;
        r.rr = 0.0f;
        cases.push_back(r);
        r.tr = 0.25f;
        r.rr = -1.0f;
        cases.push_back(r);
        r.cap = 0.5f;
        cases.push_back(r);
        r = Rec{};
        r.tr = 0.0f;
        r.rr = 0.3f;
        r.w = 0.6f;
        r.ref = 2u;
        cases.push_back(r);
        r.cap = 2.0f;
        r.policy = 3u;
        r.fade = 4u;
        r.thr_t = 1.0f;
        cases.push_back(r);
    }
    for (uint32_t k = 0; k < cases.size() * 3u; ++k) {
        const Rec& r = cases[k / 3u];
        const bool full = (k % 3u) == 1u;
        const uint32_t fade = (k % 3u) == 2u ? 2u : 0u;
        Scene sc;
        const std::vector<uint32_t> blk = block({r, Rec{}});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        FrameBuilder fb(3u, 0u);
        for (uint32_t f = 1u; f <= 5u; ++f) {
            pose(fb, f);
            CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
        }
        S.root_sub0[0] = m4(mat_rot_y(0.1, 0.0f, 0.0f, 0.0f));
        S.root_sub1[0] = m4(mat_rot_z(0.3, 0.4f, -0.1f, 0.2f));
        S.root_sub0[2] = m4(mat_rot_y(-0.2, 0.0f, 0.1f, 0.0f));
        S.root_sub1[2] = m4(mat_rot_y(0.25, 0.3f, 0.0f, -0.1f));
        uint32_t* st = hstate(inst, 0u);
        st[0] = fade;
        st[1] = full ? 1u : 0u;
        const float h = 1.0f / 60.0f;
        const Carry want = oracle(inst->model, S, 0u, r, h, 0.7f, 0.4f, full, fade);
        miyura::ExtCall x = call(inst, S, miyura::kHookCA);
        x.object = 0u;
        x.h = h;
        float al = 0.7f, aa = 0.4f;
        bool take = false;
        x.alpha_lin = &al;
        x.alpha_ang = &aa;
        x.take_carry = &take;
        inst->ext.slots[0].d->hook(x);
        CHECK(take);
        CHECK(al == want.alpha_lin && aa == want.alpha_ang);
        for (uint32_t i = 0; i < 5u; ++i) {
            CHECK(std::memcmp(&want.p[i], &S.p[i], sizeof(V3)) == 0);
            CHECK(std::memcmp(&want.v[i], &S.v[i], sizeof(V3)) == 0);
        }
        // chain 1 is neutral: nothing touched
        std::vector<V3> p1(S.p + 5, S.p + 10);
        x.object = 1u;
        take = false;
        al = 0.7f;
        inst->ext.slots[0].d->hook(x);
        CHECK(!take && al == 0.7f);
        CHECK(std::memcmp(p1.data(), S.p + 5, 5u * sizeof(V3)) == 0);
        st[0] = st[1] = 0u;
        miyura_destroy(inst);
    }
    {  // hand values: a pure translation (1, 0, 0) / (3, 0, 0)
        Scene sc;
        Rec r;
        r.tr = 1.0f;
        r.rr = 0.0f;
        Rec q;
        q.tr = 0.0f;
        q.rr = 0.0f;
        q.cap = 30.0f;  // 0.5 m in a 1/60 s substep
        const std::vector<uint32_t> blk = block({r, q});
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        FrameBuilder fb(3u, 0u);
        pose(fb, 1u);
        CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
        S.root_sub0[0] = m4(mat_translate(0.0f, 0.0f, 0.0f));
        S.root_sub1[0] = m4(mat_translate(1.0f, 0.0f, 0.0f));
        S.root_sub0[1] = m4(mat_translate(0.0f, 0.0f, 0.0f));
        S.root_sub1[1] = m4(mat_translate(3.0f, 0.0f, 0.0f));
        std::vector<V3> p0(S.p, S.p + 10);
        miyura::ExtCall x = call(inst, S, miyura::kHookCA);
        x.h = 1.0f / 60.0f;
        float al = 0.0f, aa = 0.0f;
        bool take = false;
        x.alpha_lin = &al;
        x.alpha_ang = &aa;
        x.take_carry = &take;
        x.object = 0u;
        inst->ext.slots[0].d->hook(x);
        x.object = 1u;
        inst->ext.slots[0].d->hook(x);
        for (uint32_t i = 1u; i < 5u; ++i) {
            CHECK(std::fabs(S.p[i].x - p0[i].x - 1.0f) <= 1e-5f && std::fabs(S.p[i].y - p0[i].y) <= 1e-5f);
            CHECK(std::fabs(S.p[5u + i].x - p0[5u + i].x - 2.5f) <= 1e-5f);
        }
        miyura_destroy(inst);
    }
}

// at FJ,at FC, through real steps: policy 3 (fade 4) runs 3, 2, 1, 0, 0 frame by frame;
// a paused frame and a dt = 0 frame freeze it; a jump on the reference slot also fires; policy 2 marks the frame
// only; neither leaves flags behind. Rotation jumps fire on the trace test.
TEST(r3_x5_jump_detection_and_fade) {
    Scene sc;
    Rec r;
    r.tr = 0.2f;
    r.rr = 0.2f;
    r.thr_t = 1.0f;
    r.thr_r = 0.5f;
    r.policy = 3u;
    r.fade = 4u;
    Rec q = r;
    q.policy = 2u;
    q.fade = 0u;
    q.w = 0.5f;
    q.ref = 2u;
    const std::vector<uint32_t> blk = block({r, q});
    MiyuraInstance* inst = make(sc.mb.desc, &blk);
    FrameBuilder fb(3u, 0u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
        CHECK_EQ(hstate(inst, 0u)[0], 0u);
    }
    pose(fb, 11u, 5.0f);  // slot 0 jumps 5 m
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    CHECK_EQ(hstate(inst, 0u)[0], 3u);
    CHECK_EQ(hstate(inst, 0u)[1], 0u);
    const uint32_t want[] = {2u, 2u, 2u, 1u, 0u, 0u};
    for (uint32_t j = 0; j < 6u; ++j) {
        pose(fb, 12u + j, 5.0f);
        fb.in.flags = (j == 1u) ? MIYURA_FRAME_FLAG_PAUSE : 0u;
        fb.in.dt_seconds = (j == 2u) ? 0.0f : 1.0f / 60.0f;
        CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
        CHECK_EQ(hstate(inst, 0u)[0], want[j]);
        CHECK_EQ(hstate(inst, 0u)[1], 0u);
        CHECK_EQ(hstate(inst, 1u)[1], 0u);
    }
    fb.in.flags = 0u;
    fb.in.dt_seconds = 1.0f / 60.0f;
    // white-box FJ: a rotation jump of pi/2 on chain 0's slot, a translation jump on the reference slot of chain 1
    miyura::StateView S = view(inst);
    S.prev_root[0] = m4(mat_rot_y(0.0, 0.0f, 0.0f, 0.0f));
    S.root_target[0] = m4(mat_rot_y(1.5707964, 0.0f, 0.0f, 0.0f));
    S.prev_root[2] = m4(mat_translate(0.0f, 0.0f, 0.0f));
    S.root_target[2] = m4(mat_translate(2.0f, 0.0f, 0.0f));
    S.prev_root[1] = S.root_target[1];
    miyura::ExtCall x = call(inst, S, miyura::kHookFJ);
    x.substeps = 1u;  // FJ sees the frame's substep count; with none it fires nothing
    inst->ext.slots[0].d->hook(x);
    CHECK_EQ(hstate(inst, 0u)[0], 3u);
    CHECK_EQ(hstate(inst, 0u)[1], 3u);
    CHECK_EQ(hstate(inst, 1u)[1], 1u);
    x.hook = miyura::kHookFC;
    x.substeps = 1u;
    inst->ext.slots[0].d->hook(x);
    CHECK_EQ(hstate(inst, 0u)[0], 3u);  // fired this frame: not counted down
    CHECK_EQ(hstate(inst, 0u)[1], 0u);
    CHECK_EQ(hstate(inst, 1u)[1], 0u);
    // below both thresholds: nothing
    S.root_target[0] = m4(mat_rot_y(0.4, 0.9f, 0.0f, 0.0f));
    S.root_target[2] = S.prev_root[2];
    x.hook = miyura::kHookFJ;
    inst->ext.slots[0].d->hook(x);
    CHECK_EQ(hstate(inst, 0u)[1], 0u);
    CHECK_EQ(hstate(inst, 1u)[1], 0u);
    miyura_destroy(inst);
}

// policy 1: the chain that jumps is re-homed under the new root and follows the slot rigidly for the frame.
// A frame without substeps (dt = 0) commits no root history and fires nothing: the jump
// fires on the next frame with substeps, the chain then near a reset instance's; the other chain is untouched.
TEST(r3_x5_policy_1_rehomes) {
    Scene sc;
    Rec r;
    r.thr_t = 1.0f;
    r.policy = 1u;
    const std::vector<uint32_t> blk = block({r, Rec{}});
    MiyuraInstance* a = make(sc.mb.desc, &blk);
    MiyuraInstance* ref = make(sc.mb.desc, &blk);
    FrameBuilder fb(3u, 0u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
    }
    const miyura::StateView S = view(a);
    std::vector<V3> p0(S.p, S.p + 10), v0(S.v, S.v + 10);
    pose(fb, 11u, 5.0f);
    CHECK_EQ(miyura_reset(ref, &fb.in, 0u), MIYURA_OK);
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
    CHECK(std::memcmp(S.p, p0.data(), 10u * sizeof(V3)) == 0);
    CHECK(std::memcmp(S.v, v0.data(), 10u * sizeof(V3)) == 0);
    CHECK_EQ(hstate(a, 0u)[1], 0u);
    // the next frame with substeps sees the jump: node 0 on the new root, the chain moves on from rest
    fb.in.dt_seconds = 1.0f / 60.0f;
    CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
    const miyura::StateView R = view(ref);
    for (uint32_t i = 0; i < 5u; ++i) CHECK(std::fabs(S.p[i].x - R.p[i].x) < 0.01f);
    // with substeps on the jump frame itself: the same
    MiyuraInstance* b = make(sc.mb.desc, &blk);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(b, &fb.in, nullptr), MIYURA_OK);
    }
    pose(fb, 11u, 5.0f);
    CHECK_EQ(miyura_step(b, &fb.in, nullptr), MIYURA_OK);
    const miyura::StateView B = view(b);
    for (uint32_t i = 0; i < 5u; ++i) CHECK(std::fabs(B.p[i].x - R.p[i].x) < 0.01f);
    miyura_destroy(b);
    miyura_destroy(ref);
    miyura_destroy(a);
}

// a jump on a frame without substeps fires nothing, policy 1 or 3. When the root goes back before
// the next frame with substeps, nothing has happened: the run is bit-identical to one without the zero-step frame
// (the re-homed chain used to stay at the jump while node 0 went back; policy 3 used to start its fade early).
TEST(r3_x5_zero_step_jump_waits) {
    Scene sc;
    for (uint32_t pol = 1u; pol <= 3u; pol += 2u) {
        Rec r;
        r.thr_t = 1.0f;
        r.policy = pol;
        r.fade = pol == 3u ? 4u : 0u;
        const std::vector<uint32_t> blk = block({r, Rec{}});
        MiyuraInstance* a = make(sc.mb.desc, &blk);
        MiyuraInstance* c = make(sc.mb.desc, &blk);
        FrameBuilder fb(3u, 0u);
        for (uint32_t k = 1u; k <= 14u; ++k) {
            if (k == 11u) {  // only a: a zero-step frame with the root 5 m away
                pose(fb, k, 5.0f);
                fb.in.dt_seconds = 0.0f;
                CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
                CHECK_EQ(hstate(a, 0u)[0], 0u);
                CHECK_EQ(hstate(a, 0u)[1], 0u);
                fb.in.dt_seconds = 1.0f / 60.0f;
            }
            pose(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
            CHECK_EQ(miyura_step(c, &fb.in, nullptr), MIYURA_OK);
            const miyura::StateView S = view(a);
            const miyura::StateView C = view(c);
            CHECK(std::memcmp(S.p, C.p, 10u * sizeof(V3)) == 0);
            CHECK(std::memcmp(S.v, C.v, 10u * sizeof(V3)) == 0);
            CHECK_EQ(hstate(a, 0u)[0], hstate(c, 0u)[0]);
        }
        miyura_destroy(c);
        miyura_destroy(a);
    }
}

// policy 1 with a reference slot (blend 1, translation ratio 0) skips on the re-home frame. A
// jump of the root and the reference slot together, or of the reference slot alone, leaves the chain at rest under
// its root; the reference term used to fling the re-homed nodes by the reference jump once more.
TEST(r3_x5_policy_1_reference_skips_blend) {
    Scene sc;
    Rec r;
    r.tr = 0.0f;
    r.w = 1.0f;
    r.ref = 2u;
    r.thr_t = 1.0f;
    r.policy = 1u;
    const std::vector<uint32_t> blk = block({r, Rec{}});
    for (int both = 0; both < 2; ++both) {
        MiyuraInstance* a = make(sc.mb.desc, &blk);
        MiyuraInstance* ref = make(sc.mb.desc, &blk);
        FrameBuilder fb(3u, 0u);
        for (uint32_t k = 1u; k <= 10u; ++k) {
            pose(fb, k);
            CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
        }
        pose(fb, 11u, both ? 5.0f : 0.0f);
        fb.roots[2].m[3] += 5.0f;  // the reference slot jumps +5 m in x
        fb.finalize();
        CHECK_EQ(miyura_reset(ref, &fb.in, 0u), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
        const miyura::StateView S = view(a);
        const miyura::StateView R = view(ref);
        for (uint32_t i = 0; i < 5u; ++i) CHECK(std::fabs(S.p[i].x - R.p[i].x) < 0.01f);
        CHECK_EQ(hstate(a, 0u)[1], 0u);
        miyura_destroy(ref);
        miyura_destroy(a);
    }
}

// policy 1 no longer truncates a shared root slot. Chain 0 (policy 1) and chain 1 (no policy) hang
// from slot 0, which jumps +5 m on a 3-substep frame: chain 1 runs bit-identical to an instance whose chain 0 has no
// policy (it sees its own jump), chain 0 ends at rest under the new root with its segments kept.
TEST(r3_x5_policy_1_shared_slot) {
    ModelBuilder mb;
    mb.add_hanging_chain(5, 0.05f, 0);
    mb.add_hanging_chain(5, 0.05f, 0);
    mb.desc.root_transform_slot_count = 3u;
    mb.finalize();
    Rec r;
    r.thr_t = 1.0f;
    r.policy = 1u;
    const std::vector<uint32_t> blk = block({r, Rec{}});
    const std::vector<uint32_t> ctl = block({Rec{}, Rec{}});
    MiyuraInstance* a = make(mb.desc, &blk);
    MiyuraInstance* c = make(mb.desc, &ctl);
    MiyuraInstance* ref = make(mb.desc, &blk);
    FrameBuilder fb(3u, 0u, 0.05f);  // 3 substeps
    for (uint32_t k = 1u; k <= 14u; ++k) {
        pose(fb, k, k >= 11u ? 5.0f : 0.0f);
        if (k == 11u) CHECK_EQ(miyura_reset(ref, &fb.in, 0u), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &fb.in, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_step(c, &fb.in, nullptr), MIYURA_OK);
        const miyura::StateView S = view(a);
        const miyura::StateView C = view(c);
        CHECK(std::memcmp(S.p + 5, C.p + 5, 5u * sizeof(V3)) == 0);
        CHECK(std::memcmp(S.v + 5, C.v + 5, 5u * sizeof(V3)) == 0);
        if (k == 11u) {
            const miyura::StateView R = view(ref);
            for (uint32_t i = 0; i < 5u; ++i) CHECK(std::fabs(S.p[i].x - R.p[i].x) < 0.02f);
            for (uint32_t i = 1; i < 5u; ++i) {
                const V3 d = miyura::sub(S.p[i], S.p[i - 1u]);
                CHECK(std::fabs(std::sqrt(miyura::dot(d, d)) - 0.05f) < 1.0e-3f);
            }
        }
    }
    miyura_destroy(ref);
    miyura_destroy(c);
    miyura_destroy(a);
}

// the default block (no records) and all-neutral records are bit-identical to no extension, the H state
// stays zero.
// a root at rest under one of several fixed rotations never fires with a tiny thr_r (1e-4): the
// bitwise-equal rotation is not a jump even when its binary32 trace rounds under 3.
TEST(r3_x5_still_rotation_never_jumps) {
    Scene sc;
    Rec r;
    r.thr_r = 1.0e-4f;
    r.policy = 3u;
    r.fade = 4u;
    const std::vector<uint32_t> blk = block({r, r});
    for (uint32_t t = 0; t < 24u; ++t) {
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        FrameBuilder fb(3u, 0u);
        const double ang = 0.1 + 0.13 * static_cast<double>(t);
        double ax[3] = {1.0 + 0.3 * t, 1.0 - 0.07 * t, 1.0 + 0.11 * (t % 5)};
        const double l = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
        for (double& v : ax) v /= l;
        const double c = std::cos(ang), s1 = std::sin(ang), C = 1.0 - c;
        Mat4 m = mat_identity();
        m.m[0] = static_cast<float>(c + ax[0] * ax[0] * C);
        m.m[1] = static_cast<float>(ax[0] * ax[1] * C - ax[2] * s1);
        m.m[2] = static_cast<float>(ax[0] * ax[2] * C + ax[1] * s1);
        m.m[4] = static_cast<float>(ax[1] * ax[0] * C + ax[2] * s1);
        m.m[5] = static_cast<float>(c + ax[1] * ax[1] * C);
        m.m[6] = static_cast<float>(ax[1] * ax[2] * C - ax[0] * s1);
        m.m[8] = static_cast<float>(ax[2] * ax[0] * C - ax[1] * s1);
        m.m[9] = static_cast<float>(ax[2] * ax[1] * C + ax[0] * s1);
        m.m[10] = static_cast<float>(c + ax[2] * ax[2] * C);
        for (uint32_t k = 0; k < 3u; ++k) fb.roots[k] = m;
        fb.finalize();
        for (uint32_t f = 0; f < 4u; ++f) {
            CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
            CHECK_EQ(hstate(inst, 0u)[0], 0u);
            CHECK_EQ(hstate(inst, 1u)[0], 0u);
        }
        miyura_destroy(inst);
    }
}

// a snapshot whose fade_remaining breaks is refused: at or over fade_frames under policy 3,
// non-zero under another policy. A count inside the fade loads.
TEST(r3_x5_snapshot_fade_invariant) {
    Scene sc;
    Rec r;
    r.thr_t = 1.0f;
    r.policy = 3u;
    r.fade = 4u;
    Rec q = r;
    q.policy = 2u;
    q.fade = 0u;
    const std::vector<uint32_t> blk = block({r, q});
    MiyuraInstance* src = make(sc.mb.desc, &blk);
    MiyuraInstance* dst = make(sc.mb.desc, &blk);
    FrameBuilder fb(3u, 0u);
    pose(fb, 1u);
    CHECK_EQ(miyura_step(src, &fb.in, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_step(dst, &fb.in, nullptr), MIYURA_OK);
    const uint32_t cases[][2] = {{3u, 0u}, {4u, 0u}, {0xFFFFFFFFu, 0u}, {0u, 1u}};
    const MiyuraStatus want[] = {MIYURA_OK, MIYURA_ERR_CORRUPT_SNAPSHOT, MIYURA_ERR_CORRUPT_SNAPSHOT,
                                 MIYURA_ERR_CORRUPT_SNAPSHOT};
    for (uint32_t k = 0; k < 4u; ++k) {
        hstate(src, 0u)[0] = cases[k][0];
        hstate(src, 1u)[0] = cases[k][1];
        const std::vector<uint8_t> b = snap(src);
        CHECK_EQ(miyura_snapshot_load(dst, b.data(), b.size()), want[k]);
    }
    miyura_destroy(dst);
    miyura_destroy(src);
}

TEST(r3_x5_neutral_equals_no_extension) {
    Scene sc;
    const std::vector<uint32_t> neutral = block({Rec{}, Rec{}});
    MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
    MiyuraInstance* def = make(sc.mb.desc, nullptr);
    MiyuraInstance* n = make(sc.mb.desc, &neutral);
    FrameBuilder fb(3u, 0u, 1.0f / 30.0f);
    OutputBuffer a(10u), b(10u), c(10u);
    for (uint32_t k = 1u; k <= 60u; ++k) {
        pose(fb, k, k >= 30u ? 4.0f : 0.0f);
        fb.in.flags = (k == 20u) ? MIYURA_FRAME_FLAG_RESET_STATE : (k == 25u ? MIYURA_FRAME_FLAG_PAUSE : 0u);
        if (k == 40u) {
            CHECK_EQ(miyura_warmup(off, &fb.in, 3u), MIYURA_OK);
            CHECK_EQ(miyura_warmup(def, &fb.in, 3u), MIYURA_OK);
            CHECK_EQ(miyura_warmup(n, &fb.in, 3u), MIYURA_OK);
        }
        CHECK_EQ(miyura_step(off, &fb.in, &a.out), MIYURA_OK);
        CHECK_EQ(miyura_step(def, &fb.in, &b.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &c.out), MIYURA_OK);
        CHECK(a.chain_mats == b.chain_mats);
        CHECK(a.chain_mats == c.chain_mats);
    }
    CHECK(base_of(snap(off)) == base_of(snap(def)));
    CHECK(base_of(snap(off)) == base_of(snap(n)));
    for (uint32_t w : n->ext.hist) CHECK_EQ(w, 0u);
    miyura_destroy(n);
    miyura_destroy(def);
    miyura_destroy(off);
}

// (profile 3 mapping): L1 STRUCT_SIZE, the rest VALIDATION_FAILED stage 4 at the field.
TEST(r3_x5_block_checks) {
    Scene sc;
    struct Bad {
        std::vector<uint32_t> w;
        MiyuraStatus st;
        uint32_t off;
        int32_t sub;
    };
    std::vector<Bad> v;
    const uint32_t r1 = 16u + 36u;
    auto two = [](Rec a, Rec b) { return block({a, b}); };
    {
        auto w = two(Rec{}, Rec{});
        w.push_back(0u);
        w[0] = static_cast<uint32_t>(w.size() * 4u);
        v.push_back({w, MIYURA_ERR_STRUCT_SIZE, 0u, -1});
        w = two(Rec{}, Rec{});
        w[2] = 1u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 8u, -1});
        w = block({Rec{}});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 4u, -1});  // chain_count 1 of 2
    }
    Rec r;
    r.policy = 4u;
    v.push_back({two(Rec{}, r), MIYURA_ERR_VALIDATION_FAILED, r1 + 28u, 1});
    r = Rec{};
    r.w = 0.5f;  // blend without a reference
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    r = Rec{};
    r.ref = 2u;  // reference with zero blend
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    r = Rec{};
    r.policy = 2u;  // both thresholds zero
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 16u, 0});
    r.thr_t = 1.0f;
    r.policy = 3u;  // fade 0
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 32u, 0});
    r.fade = 601u;
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 32u, 0});
    r.policy = 1u;  // fade with another policy
    r.fade = 2u;
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 32u, 0});
    r = Rec{};
    r.w = 1.0f;
    r.ref = 3u;  // no such slot
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 24u, 0});
    const float bad_ratio[] = {-0.5f, -0.0f, 1.0000001f};
    for (float f : bad_ratio) {
        r = Rec{};
        r.tr = f;
        v.push_back({two(Rec{}, r), MIYURA_ERR_VALIDATION_FAILED, r1, 1});
        r = Rec{};
        r.rr = f;
        v.push_back({two(Rec{}, r), MIYURA_ERR_VALIDATION_FAILED, r1 + 4u, 1});
    }
    r = Rec{};
    r.cap = -2.0f;
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 8u, 0});
    r = Rec{};
    r.w = -0.0f;
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    r = Rec{};
    r.thr_t = 2.0e6f;
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 16u, 0});
    r = Rec{};
    r.thr_r = 3.1415930f;  // 0x40490FDC
    v.push_back({two(r, Rec{}), MIYURA_ERR_VALIDATION_FAILED, 16u + 20u, 0});
    for (const Bad& b : v) {
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = make(sc.mb.desc, &b.w, true, &e, b.st);
        CHECK(inst == nullptr);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.field_offset, b.off);
        CHECK_EQ(e.sub_index, b.sub);
    }
    r = Rec{};
    r.thr_r = 3.14159274f;  // 0x40490FDB is valid
    r.policy = 2u;
    const std::vector<uint32_t> ok = two(r, Rec{});
    miyura_destroy(make(sc.mb.desc, &ok));
}

// ratios, cap, blend and thresholds update hot; reference, policy and fade length are refused.
// Snapshot taken with a fade in flight continues bit for bit in a new instance; repeat runs are bit-exact; the
// non-neutral run differs from no extension.
TEST(r3_x5_hot_update_and_snapshot) {
    Scene sc;
    Rec r;
    r.tr = 0.1f;
    r.rr = 0.3f;
    r.cap = 3.0f;
    r.w = 0.7f;
    r.ref = 2u;
    r.thr_t = 1.0f;
    r.policy = 3u;
    r.fade = 6u;
    const std::vector<uint32_t> b0 = block({r, Rec{}});
    Rec r2 = r;
    r2.tr = 0.6f;
    r2.cap = -1.0f;
    r2.w = 0.2f;
    const std::vector<uint32_t> b1 = block({r2, Rec{}});
    MiyuraInstance* a = make(sc.mb.desc, &b0);
    MiyuraInstance* rep = make(sc.mb.desc, &b0);
    MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
    FrameBuilder fb(3u, 0u, 1.0f / 30.0f);
    OutputBuffer oa(10u), orp(10u), oo(10u);
    for (uint32_t k = 1u; k <= 22u; ++k) {
        pose(fb, k, k >= 20u ? 5.0f : 0.0f);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(rep, &fb.in, &orp.out), MIYURA_OK);
        CHECK_EQ(miyura_step(off, &fb.in, &oo.out), MIYURA_OK);
        CHECK(oa.chain_mats == orp.chain_mats);
    }
    CHECK(oa.chain_mats != oo.chain_mats);
    CHECK_EQ(hstate(a, 0u)[0], 3u);  // fade in flight
    const std::vector<uint8_t> s = snap(a);
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX5;
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    for (int t = 0; t < 3; ++t) {
        Rec x = r;
        if (t == 0) x.ref = 1u;
        if (t == 1) x.policy = 2u, x.fade = 0u;
        if (t == 2) x.fade = 7u;
        const std::vector<uint32_t> bt = block({x, Rec{}});
        p.params_bytes = static_cast<uint32_t>(bt.size() * 4u);
        p.params = bt.data();
        CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_ERR_VALIDATION_FAILED);
    }
    CHECK(snap(a) == s);
    p.params_bytes = static_cast<uint32_t>(b1.size() * 4u);
    p.params = b1.data();
    CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_OK);
    MiyuraInstance* n = make(sc.mb.desc, &b1);
    CHECK_EQ(miyura_snapshot_load_ex(n, s.data(), s.size(), nullptr, nullptr), MIYURA_OK);
    CHECK_EQ(hstate(n, 0u)[0], 3u);
    OutputBuffer on(10u);
    for (uint32_t k = 23u; k <= 50u; ++k) {
        pose(fb, k, 5.0f);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &on.out), MIYURA_OK);
        CHECK(oa.chain_mats == on.chain_mats);
    }
    CHECK(snap(a) == snap(n));
    miyura_destroy(n);
    miyura_destroy(off);
    miyura_destroy(rep);
    miyura_destroy(a);
}

TFW_MAIN()
