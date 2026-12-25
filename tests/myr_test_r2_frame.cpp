// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "cloth/myr_cloth.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_run.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
namespace xt = miyura::xtest;

namespace {

struct Scene {
    ModelBuilder mb;
    Scene() {
        mb.add_hanging_chain(5, 0.05f, 0);
        mb.add_hanging_chain(3, 0.05f, 0);
        mb.desc.warmup_steps_default = 2u;
        mb.finalize();
    }
};

MiyuraInstance* make(const MiyuraModelDesc& d, std::vector<uint32_t> ids) {
    std::vector<MiyuraExtensionSelect> sel;
    for (uint32_t id : ids) sel.push_back({id, 1u});
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.model = &d;
    ci.extension_count = static_cast<uint32_t>(sel.size());
    ci.extensions = sel.empty() ? nullptr : sel.data();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
    return inst;
}

std::vector<uint8_t> snap(const MiyuraInstance* inst) {
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_snapshot_save(inst, b.data(), n, &w), MIYURA_OK);
    return b;
}
// Base persistent state of a snapshot (v2 or v3).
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

void pose(FrameBuilder& fb, uint32_t k) {
    fb.roots[0] = mat_rot_y(0.05 * static_cast<double>(k), 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.finalize();
}

// A frame extension input of one or more blocks; the blocks' words are owned here.
struct Ext {
    std::vector<std::vector<uint32_t>> data;
    std::vector<MiyuraExtensionFrameBlock> blocks;
    MiyuraFrameExtInput in{};
    Ext& add(uint32_t id, std::vector<uint32_t> w) {
        data.push_back(std::move(w));
        MiyuraExtensionFrameBlock b{};
        b.struct_size = sizeof b;
        b.id = id;
        blocks.push_back(b);
        return *this;
    }
    const MiyuraFrameExtInput* get() {
        for (size_t i = 0; i < blocks.size(); ++i) {
            if (blocks[i].data_bytes == 0u) blocks[i].data_bytes = static_cast<uint32_t>(data[i].size() * 4u);
            if (!blocks[i].data) blocks[i].data = data[i].data();
        }
        in.struct_size = sizeof in;
        in.block_count = static_cast<uint32_t>(blocks.size());
        in.blocks = blocks.empty() ? nullptr : blocks.data();
        return &in;
    }
};
std::vector<uint32_t> blk(float dy) { return {16u, 0u, tfw::fbits(dy), 0u}; }

bool no_block_bound(const MiyuraInstance* inst) {
    for (const auto& s : inst->ext.slots)
        if (s.block != nullptr) return false;
    return true;
}

}  // namespace

// BLK adds its block's dy to node 1 of each chain at CP. A block changes the frame it is given to; it is not
// kept, so a zero block in the next frame gives what no block gives.
TEST(r2_blk_block_on_off_and_not_kept) {
    Scene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kBlk});
    MiyuraInstance* b = make(sc.mb.desc, {xt::kBlk});
    MiyuraInstance* c = make(sc.mb.desc, {xt::kBlk});
    FrameBuilder fb(1u, 0u);
    OutputBuffer oa(8u), ob(8u), oc(8u);
    Ext on, zero;
    on.add(xt::kBlk, blk(0.01f));
    zero.add(xt::kBlk, blk(0.0f));
    for (uint32_t k = 1u; k <= 12u; ++k) {
        pose(fb, k);
        fb.in.ext = nullptr;
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        fb.in.ext = (k == 5u) ? on.get() : nullptr;
        CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
        fb.in.ext = (k == 5u) ? on.get() : zero.get();
        CHECK_EQ(miyura_step(c, &fb.in, &oc.out), MIYURA_OK);
        CHECK(no_block_bound(b) && no_block_bound(c));
        const bool ab = std::memcmp(oa.chain_mats.data(), ob.chain_mats.data(), oa.chain_mats.size() * 4u) == 0;
        CHECK(ab == (k < 5u));
        CHECK(std::memcmp(ob.chain_mats.data(), oc.chain_mats.data(), ob.chain_mats.size() * 4u) == 0);
    }
    CHECK(base_of(snap(b)) == base_of(snap(c)));
    miyura_destroy(c);
    miyura_destroy(b);
    miyura_destroy(a);
}

// warmup steps see no block: reset, warmup and a RESET_STATE frame give the same state with or without
// one. A regular frame sees it, after the warmup of a first-frame reset as well.
TEST(r2_blocks_are_invisible_in_warmup) {
    Scene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kBlk});
    MiyuraInstance* b = make(sc.mb.desc, {xt::kBlk});
    FrameBuilder fb(1u, 0u);
    OutputBuffer oa(8u), ob(8u);
    Ext on;
    on.add(xt::kBlk, blk(0.05f));
    pose(fb, 3u);
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_reset(a, &fb.in, 6u), MIYURA_OK);
    fb.in.ext = on.get();
    CHECK_EQ(miyura_reset(b, &fb.in, 6u), MIYURA_OK);
    CHECK(snap(a) == snap(b));
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_warmup(a, &fb.in, 5u), MIYURA_OK);
    fb.in.ext = on.get();
    CHECK_EQ(miyura_warmup(b, &fb.in, 5u), MIYURA_OK);
    CHECK(snap(a) == snap(b));
    fb.in.flags = MIYURA_FRAME_FLAG_RESET_STATE;
    fb.in.warmup_steps_override = 4u;
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    fb.in.ext = on.get();
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    CHECK(snap(a) == snap(b));
    CHECK(no_block_bound(b));
    fb.in.flags = 0u;
    fb.in.warmup_steps_override = 0u;
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    CHECK(snap(a) != snap(b));
    miyura_destroy(b);
    miyura_destroy(a);
}

// A bad container or block fails step, reset and warmup with the documented status, and nothing changes.
TEST(r2_bad_frame_blocks_are_rejected) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kMoveA, xt::kBlk, xt::kVNaN});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 3u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    const std::vector<uint8_t> before = snap(inst);
    const std::vector<float> out_before = ob.chain_mats;
    pose(fb, 4u);
    auto expect = [&](const MiyuraFrameExtInput* x, MiyuraStatus st, int line) {
        fb.in.ext = x;
        const MiyuraStatus s1 = miyura_step(inst, &fb.in, &ob.out);
        const MiyuraStatus s2 = miyura_reset(inst, &fb.in, 2u);
        const MiyuraStatus s3 = miyura_warmup(inst, &fb.in, 2u);
        if (s1 != st || s2 != st || s3 != st)
            tfw::report_fail(__FILE__, line, "status " + std::to_string(s1) + " " + std::to_string(s2) + " " +
                                                 std::to_string(s3) + ", want " + std::to_string(st));
        ++tfw::checks();
        CHECK(snap(inst) == before);
        CHECK(std::memcmp(out_before.data(), ob.chain_mats.data(), out_before.size() * 4u) == 0);
        CHECK(no_block_bound(inst));
        fb.in.ext = nullptr;
    };
#define EXPECT(x, st) expect(x, st, __LINE__)
    {
        Ext e;
        e.add(xt::kBlk, blk(0.0f));
        const MiyuraFrameExtInput* x = e.get();
        e.in.struct_size = 8u;
        EXPECT(x, MIYURA_ERR_STRUCT_SIZE);
        e.in.struct_size = sizeof e.in;
        e.in.blocks = nullptr;
        EXPECT(x, MIYURA_ERR_INVALID_ARG);
        e.in.blocks = e.blocks.data();
        e.in.block_count = 0u;
        EXPECT(x, MIYURA_ERR_VALIDATION_FAILED);
    }
    auto one = [&](uint32_t id, std::vector<uint32_t> w, MiyuraStatus st, int line,
                   void (*edit)(MiyuraExtensionFrameBlock&) = nullptr) {
        Ext e;
        e.add(id, std::move(w));
        e.get();
        if (edit) edit(e.blocks[0]);
        expect(&e.in, st, line);
    };
    one(xt::kBlk, blk(0.0f), MIYURA_ERR_STRUCT_SIZE, __LINE__, [](MiyuraExtensionFrameBlock& b) { b.struct_size = 16u; });
    one(xt::kBlk, blk(0.0f), MIYURA_ERR_VALIDATION_FAILED, __LINE__, [](MiyuraExtensionFrameBlock& b) { b.reserved0 = 1u; });
    one(xt::kBlk, blk(0.0f), MIYURA_ERR_INVALID_ARG, __LINE__, [](MiyuraExtensionFrameBlock& b) { b.data = nullptr; });
    one(xt::kBlk, blk(0.0f), MIYURA_ERR_STRUCT_SIZE, __LINE__, [](MiyuraExtensionFrameBlock& b) { b.data_bytes = 2u; });
    one(xt::kBlk, {20u, 0u, 0u, 0u}, MIYURA_ERR_STRUCT_SIZE, __LINE__);         // first word != size
    one(xt::kBlk, {18u, 0u, 0u, 0u, 0u}, MIYURA_ERR_VALIDATION_FAILED, __LINE__, // not a multiple of 4
        [](MiyuraExtensionFrameBlock& b) { b.data_bytes = 18u; });
    one(xt::kHist, {4u}, MIYURA_ERR_VALIDATION_FAILED, __LINE__);                 // not selected
    one(xt::kMoveA, {16u, 0u, 0u, 0u}, MIYURA_ERR_VALIDATION_FAILED, __LINE__);   // takes no frame block
    one(xt::kBlk, {16u, 1u, 0u, 0u}, MIYURA_ERR_VALIDATION_FAILED, __LINE__);     // BLK content: reserved
    one(xt::kBlk, {16u, 0u, 0x7FC00000u, 0u}, MIYURA_ERR_NON_FINITE_INPUT, __LINE__);
    one(xt::kBlk, {12u, 0u, 0u}, MIYURA_ERR_STRUCT_SIZE, __LINE__);
    one(xt::kVNaN, {8u, 1u}, MIYURA_ERR_VALIDATION_FAILED, __LINE__);
    {
        Ext e;  // ids not strictly ascending
        e.add(xt::kVNaN, {8u, 0u}).add(xt::kBlk, blk(0.0f));
        EXPECT(e.get(), MIYURA_ERR_VALIDATION_FAILED);
        Ext f;
        f.add(xt::kBlk, blk(0.0f)).add(xt::kBlk, blk(0.0f));
        EXPECT(f.get(), MIYURA_ERR_VALIDATION_FAILED);
    }
#undef EXPECT
    // an empty container is no blocks, also for an instance without extensions
    MiyuraFrameExtInput none{};
    none.struct_size = sizeof none;
    fb.in.ext = &none;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    MiyuraInstance* plain = make(sc.mb.desc, {});
    CHECK_EQ(miyura_step(plain, &fb.in, &ob.out), MIYURA_OK);
    Ext e;
    e.add(xt::kBlk, blk(0.0f));
    fb.in.ext = e.get();
    CHECK_EQ(miyura_step(plain, &fb.in, &ob.out), MIYURA_ERR_VALIDATION_FAILED);
    miyura_destroy(plain);
    miyura_destroy(inst);
}

// V-NAN writes NaN into chain 0 node 1 at CP when it has a block: NON_FINITE_COMPUTATION, and the
// instance and the output are as before the call. Without a block the next call goes through.
TEST(r2_v_nan_fails_atomically) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kVNaN});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 3u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    const std::vector<uint8_t> before = snap(inst);
    const std::vector<float> out_before = ob.chain_mats;
    MiyuraFrameStats s0{};
    s0.struct_size = sizeof s0;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &s0), MIYURA_OK);
    Ext e;
    e.add(xt::kVNaN, {8u, 0u});
    pose(fb, 4u);
    fb.in.ext = e.get();
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(snap(inst) == before);
    CHECK(std::memcmp(out_before.data(), ob.chain_mats.data(), out_before.size() * 4u) == 0);
    MiyuraFrameStats s1{};
    s1.struct_size = sizeof s1;
    CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &s1), MIYURA_OK);
    CHECK(std::memcmp(&s0, &s1, sizeof s0) == 0);
    CHECK(no_block_bound(inst));
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    miyura_destroy(inst);
}

namespace {

struct V3f {
    float x, y, z;
};
// x' = R1 (R0^T (x - t0)) + t1 and v' = R1 (R0^T v), each sum from index 0 up, no fused multiply-add.
V3f inv(const float* M, V3f d) {
    V3f q;
    float a, b, c, s;
    a = M[0] * d.x; b = M[4] * d.y; c = M[8] * d.z; s = a + b; q.x = s + c;
    a = M[1] * d.x; b = M[5] * d.y; c = M[9] * d.z; s = a + b; q.y = s + c;
    a = M[2] * d.x; b = M[6] * d.y; c = M[10] * d.z; s = a + b; q.z = s + c;
    return q;
}
V3f fwd(const float* M, V3f q, float w) {
    float r[3];
    for (int i = 0; i < 3; ++i) {
        const float px = M[4 * i + 0] * q.x, py = M[4 * i + 1] * q.y, pz = M[4 * i + 2] * q.z, pw = w * M[4 * i + 3];
        float s = px + py;
        s = s + pz;
        r[i] = s + pw;
    }
    return V3f{r[0], r[1], r[2]};
}
V3f carry_pt(const float* T0, const float* T1, V3f x) {
    return fwd(T1, inv(T0, V3f{x.x - T0[3], x.y - T0[7], x.z - T0[11]}), 1.0f);
}
V3f carry_dir(const float* T0, const float* T1, V3f v) { return fwd(T1, inv(T0, v), 0.0f); }
bool eq(V3f a, miyura::V3 b) { return std::memcmp(&a.x, &b.x, 4) == 0 && std::memcmp(&a.y, &b.y, 4) == 0 && std::memcmp(&a.z, &b.z, 4) == 0; }
V3f f3(miyura::V3 v) { return V3f{v.x, v.y, v.z}; }
miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }

}  // namespace

// rigid carry: in a frame with 0 substeps (nothing else moves), chain 0 is carried from the committed root to
// this frame's root; positions, previous positions, velocities, segment directions and output matrices match the
// hand computation bit for bit. Chain 1 does not move.
TEST(r2_v_fj_rigid_carry_is_bit_exact) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(1u, 0u);
    OutputBuffer ob(8u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    miyura::StateView S = view(inst);
    float T0[16], T1[16];
    std::memcpy(T0, S.prev_root[0].m, sizeof T0);
    pose(fb, 30u);  // a jump
    std::memcpy(T1, fb.roots[0].m, sizeof T1);
    std::vector<miyura::V3> p(S.p, S.p + 8), pp(S.p_prev, S.p_prev + 8), v(S.v, S.v + 8), d(S.prev_seg_dir, S.prev_seg_dir + 8);
    std::vector<miyura::M4> mo(S.mat_out, S.mat_out + 8);
    Ext e;
    e.add(xt::kVFJ, {16u, 1u, 0u, 0u});
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    S = view(inst);
    for (uint32_t i = 0; i < 5u; ++i) {
        CHECK(eq(carry_pt(T0, T1, f3(p[i])), S.p[i]));
        CHECK(eq(carry_pt(T0, T1, f3(pp[i])), S.p_prev[i]));
        CHECK(eq(carry_dir(T0, T1, f3(v[i])), S.v[i]));
        CHECK(eq(carry_dir(T0, T1, f3(d[i])), S.prev_seg_dir[i]));
        const float* m = mo[i].m;
        const V3f t = carry_pt(T0, T1, V3f{m[3], m[7], m[11]});
        float want[16];
        std::memcpy(want, m, sizeof want);
        for (int j = 0; j < 3; ++j) {
            const V3f c = carry_dir(T0, T1, V3f{m[j], m[4 + j], m[8 + j]});
            want[j] = c.x;
            want[4 + j] = c.y;
            want[8 + j] = c.z;
        }
        want[3] = t.x;
        want[7] = t.y;
        want[11] = t.z;
        CHECK(std::memcmp(want, S.mat_out[i].m, sizeof want) == 0);
        CHECK(std::memcmp(want, ob.chain_mats.data() + 16u * i, sizeof want) == 0);
    }
    for (uint32_t i = 5u; i < 8u; ++i) {
        CHECK(std::memcmp(&p[i], &S.p[i], sizeof p[i]) == 0);
        CHECK(std::memcmp(&mo[i], &S.mat_out[i], sizeof mo[i]) == 0);
    }
    miyura_destroy(inst);
}

// truncate: every substep of the frame starts from this frame's root. Same as the run whose committed root was
// set to this frame's root before the step (white-box), and the root history is committed as usual.
TEST(r2_v_fj_truncate_matches_a_frame_without_interpolation) {
    Scene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kVFJ});
    MiyuraInstance* b = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(1u, 0u, 1.0f / 30.0f);
    OutputBuffer oa(8u), ob(8u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    }
    pose(fb, 25u);
    Ext e;
    e.add(xt::kVFJ, {16u, 0u, 0u, 0u});
    fb.in.ext = e.get();
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    fb.in.ext = nullptr;
    std::memcpy(view(b).prev_root[0].m, fb.roots[0].m, 16u * sizeof(float));
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    CHECK(std::memcmp(oa.chain_mats.data(), ob.chain_mats.data(), oa.chain_mats.size() * 4u) == 0);
    CHECK(snap(a) == snap(b));
    // the next frame interpolates again from the committed root
    pose(fb, 26u);
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    CHECK(snap(a) == snap(b));
    miyura_destroy(b);
    miyura_destroy(a);
}

// re-home: chain 1 alone goes to its rest pose under this frame's root (what a reset gives it); chain 0 and
// the time accumulator are untouched.
TEST(r2_v_fj_rehome_resets_one_chain) {
    Scene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kVFJ});
    MiyuraInstance* r = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(1u, 0u);
    OutputBuffer oa(8u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    }
    miyura::StateView S = view(a);
    std::vector<miyura::V3> p0(S.p, S.p + 5);
    const float acc = S.hdr->accumulator_sec;
    pose(fb, 12u);
    CHECK_EQ(miyura_reset(r, &fb.in, 0u), MIYURA_OK);
    Ext e;
    e.add(xt::kVFJ, {16u, 2u, 1u, 0u});
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    S = view(a);
    const miyura::StateView R = view(r);
    CHECK(std::memcmp(S.p + 5, R.p + 5, 3u * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.p_prev + 5, R.p_prev + 5, 3u * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.v + 5, R.v + 5, 3u * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.prev_seg_dir + 5, R.prev_seg_dir + 5, 3u * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.mat_out + 5, R.mat_out + 5, 3u * sizeof(miyura::M4)) == 0);
    CHECK(std::memcmp(S.side_sign + 5, R.side_sign + 5, 3u) == 0);
    CHECK(std::memcmp(S.p, p0.data(), 5u * sizeof(miyura::V3)) == 0);
    CHECK(S.hdr->accumulator_sec == acc);
    miyura_destroy(r);
    miyura_destroy(a);
}

namespace {

// A chain (root slot 0) and an open-grid sheet (4 x 3, level 1, root slot 1).
struct SheetScene {
    ModelBuilder mb;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    MiyuraSheetDesc sd{};
    SheetScene() {
        mb.desc.root_transform_slot_count = 2u;
        mb.add_hanging_chain(4, 0.05f, 0);
        const uint32_t C = 4u, R = 3u;
        rest.assign(static_cast<size_t>(C) * R * 3u, 0.0f);
        nf.assign(static_cast<size_t>(C) * R, 0u);
        for (uint32_t r = 0; r < R; ++r)
            for (uint32_t c = 0; c < C; ++c) {
                const size_t k = static_cast<size_t>(r) * C + c;
                rest[k * 3u + 0u] = 0.04f * static_cast<float>(c);
                rest[k * 3u + 1u] = -0.06f * static_cast<float>(r);
                rest[k * 3u + 2u] = 0.1f;
                if (r == 0u) nf[k] = MIYURA_SHEET_NODE_FLAG_PINNED;
            }
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
        sd.subdiv_level = 1u;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY;
        sd.col_count = C;
        sd.row_count = R;
        sd.xpbd_iterations = 4u;
        sd.root_transform_slot = 1;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 0xFFFFFFFFu;
        sd.area_density = 0.2f;
        sd.warp_compliance = 5.0e-6f;
        sd.weft_compliance = 1.5e-5f;
        sd.shear_compliance = 3.0e-4f;
        sd.bend_compliance = 1.0e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = 2.5f;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = 1.0f;
        sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = 0.004f;
        sd.surface_friction = 0.1f;
        sd.max_speed_mps = 12.0f;
        mb.finalize();
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
    }
    SheetScene(const SheetScene&) = delete;
};

void pose2(FrameBuilder& fb, uint32_t k) {
    fb.roots[0] = mat_rot_y(0.05 * static_cast<double>(k), 0.02f * static_cast<float>(k), 0.0f, 0.0f);
    fb.roots[1] = mat_rot_y(-0.04 * static_cast<double>(k), 0.0f, 0.01f * static_cast<float>(k), 0.0f);
    fb.finalize();
}

struct SheetOut {
    std::vector<float> cm, sb;
    MiyuraFrameOutput out{};
    SheetOut() : cm(4u * 16u), sb(12u * 16u) {
        out.struct_size = sizeof out;
        out.chain_node_capacity = 4u;
        out.out_chain_transforms_4x4 = cm.data();
        out.sheet_bone_capacity = 12u;
        out.out_sheet_bone_transforms_4x4 = sb.data();
    }
};

void carried_mat(const float* T0, const float* T1, const float* m, float* want) {
    std::memcpy(want, m, 16u * sizeof(float));
    const V3f t = carry_pt(T0, T1, V3f{m[3], m[7], m[11]});
    for (int j = 0; j < 3; ++j) {
        const V3f c = carry_dir(T0, T1, V3f{m[j], m[4 + j], m[8 + j]});
        want[j] = c.x;
        want[4 + j] = c.y;
        want[8 + j] = c.z;
    }
    want[3] = t.x;
    want[7] = t.y;
    want[11] = t.z;
}

}  // namespace

// truncate for a collider: a sphere that jumps onto the chain is not swept from where it was. Same as the run
// whose committed collider record was set to this frame's endpoints and transform (white-box); the record is
// committed as usual, and the jump does matter (an untruncated run differs).
TEST(r2_v_fj_truncate_collider) {
    Scene sc;
    sc.mb.desc.collider_transform_slot_count = 1u;
    sc.mb.colliders.push_back(default_sphere_collider(0, 0xFFFFFFFFu, 0.0f, -0.15f, 0.0f, 0.08f));
    sc.mb.finalize();
    MiyuraInstance* a = make(sc.mb.desc, {xt::kVFJ});
    MiyuraInstance* b = make(sc.mb.desc, {xt::kVFJ});
    MiyuraInstance* c = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(1u, 1u, 1.0f / 30.0f);
    OutputBuffer oa(8u), ob(8u), oc(8u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        fb.coll_mats[0] = mat_translate(0.6f, 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
        CHECK_EQ(miyura_step(c, &fb.in, &oc.out), MIYURA_OK);
    }
    pose(fb, 11u);
    fb.coll_mats[0] = mat_translate(0.22f, 0.0f, 0.01f);  // onto the chain
    fb.finalize();
    Ext e;
    e.add(xt::kVFJ, {16u, 3u, 0u, 0u});
    fb.in.ext = e.get();
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    fb.in.ext = nullptr;
    CHECK_EQ(miyura_step(c, &fb.in, &oc.out), MIYURA_OK);
    {
        const miyura::StateView A = view(a), B = view(b);
        B.coll_prev_a[0] = A.coll_cur_a[0];
        B.coll_prev_b[0] = A.coll_cur_b[0];
        B.coll_prev_m[0] = A.coll_cur_m[0];
    }
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    CHECK(std::memcmp(oa.chain_mats.data(), ob.chain_mats.data(), oa.chain_mats.size() * 4u) == 0);
    CHECK(snap(a) == snap(b));
    {  // the last substep started from this frame's endpoints, not halfway from the old ones
        const miyura::StateView A = view(a), C = view(c);
        CHECK(eq(f3(A.coll_cur_a[0]), A.coll_sub_a0[0]));
        CHECK(!eq(f3(C.coll_cur_a[0]), C.coll_sub_a0[0]));
    }
    CHECK(std::memcmp(oa.chain_mats.data(), oc.chain_mats.data(), oa.chain_mats.size() * 4u) != 0);
    CHECK(eq(f3(view(a).coll_cur_a[0]), view(a).coll_prev_a[0]));  // committed as usual
    // the next frame interpolates again from the committed record
    pose(fb, 12u);
    CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
    CHECK_EQ(miyura_step(b, &fb.in, &ob.out), MIYURA_OK);
    CHECK(snap(a) == snap(b));
    miyura_destroy(c);
    miyura_destroy(b);
    miyura_destroy(a);
}

namespace {

miyura::ExtCall fj_call(MiyuraInstance* inst, const miyura::StateView& S) {
    miyura::ExtCall x;
    x.hook = miyura::kHookFJ;
    x.m = &inst->model;
    x.S = &S;
    x.rt = &inst->ext;
    return x;
}
bool same_m4(const miyura::M4& a, const float* b) { return std::memcmp(a.m, b, 16u * sizeof(float)) == 0; }
const float kI[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};

}  // namespace

// rigid carry of a sheet: in a frame with 0 substeps, every particle (pinned and virtual included) and its
// previous position, and every bone output matrix, match the hand computation bit for bit; contact flags and the
// chain are untouched.
TEST(r2_v_fj_rigid_carry_sheet_is_bit_exact) {
    SheetScene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(2u, 0u);
    SheetOut o;
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose2(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, &o.out), MIYURA_OK);
    }
    miyura::StateView S = view(inst);
    const uint32_t NP = 7u * 3u, NB = 12u;
    float T0[16], T1[16];
    std::memcpy(T0, S.prev_root[1].m, sizeof T0);
    pose2(fb, 30u);
    std::memcpy(T1, fb.roots[1].m, sizeof T1);
    std::vector<miyura::V3> p(S.sheet_p, S.sheet_p + NP), pp(S.sheet_p_prev, S.sheet_p_prev + NP);
    std::vector<miyura::M4> bm(S.sheet_bone_mat_out, S.sheet_bone_mat_out + NB);
    std::vector<uint8_t> cf(S.sheet_contact_flags, S.sheet_contact_flags + NP);
    std::vector<miyura::V3> cp(S.p, S.p + 4);
    Ext e;
    e.add(xt::kVFJ, {16u, 4u, 0u, 0u});
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, &o.out), MIYURA_OK);
    S = view(inst);
    for (uint32_t i = 0; i < NP; ++i) {
        CHECK(eq(carry_pt(T0, T1, f3(p[i])), S.sheet_p[i]));
        CHECK(eq(carry_pt(T0, T1, f3(pp[i])), S.sheet_p_prev[i]));
    }
    for (uint32_t b = 0; b < NB; ++b) {
        float want[16];
        carried_mat(T0, T1, bm[b].m, want);
        CHECK(std::memcmp(want, S.sheet_bone_mat_out[b].m, sizeof want) == 0);
    }
    CHECK(std::memcmp(cf.data(), S.sheet_contact_flags, NP) == 0);
    CHECK(std::memcmp(cp.data(), S.p, 4u * sizeof(miyura::V3)) == 0);
    {  // without column attach every column reports the sheet's net transform
        const miyura::ExtCall x = fj_call(inst, S);
        float want[16];
        carried_mat(T0, T1, kI, want);
        for (uint32_t c = 0; c < 4u; ++c) CHECK(same_m4(miyura::ext_sheet_column_net_carry(x, 0u, c), want));
    }
    miyura_destroy(inst);
}

// re-home of a sheet: the sheet alone goes to its rest pose under this frame's roots (what a reset gives it);
// the chain and the time accumulator are untouched.
TEST(r2_v_fj_rehome_resets_one_sheet) {
    SheetScene sc;
    MiyuraInstance* a = make(sc.mb.desc, {xt::kVFJ});
    MiyuraInstance* r = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(2u, 0u);
    SheetOut o;
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose2(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &o.out), MIYURA_OK);
    }
    miyura::StateView S = view(a);
    const uint32_t NP = 7u * 3u, NB = 12u;
    std::vector<miyura::V3> cp(S.p, S.p + 4);
    std::vector<miyura::M4> cm(S.mat_out, S.mat_out + 4);
    const float acc = S.hdr->accumulator_sec;
    pose2(fb, 12u);
    CHECK_EQ(miyura_reset(r, &fb.in, 0u), MIYURA_OK);
    Ext e;
    e.add(xt::kVFJ, {16u, 5u, 0u, 0u});
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(a, &fb.in, &o.out), MIYURA_OK);
    S = view(a);
    const miyura::StateView R = view(r);
    CHECK(std::memcmp(S.sheet_p, R.sheet_p, NP * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.sheet_p_prev, R.sheet_p_prev, NP * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.sheet_contact_flags, R.sheet_contact_flags, NP) == 0);
    CHECK(std::memcmp(S.sheet_bone_mat_out, R.sheet_bone_mat_out, NB * sizeof(miyura::M4)) == 0);
    CHECK(std::memcmp(S.p, cp.data(), 4u * sizeof(miyura::V3)) == 0);
    CHECK(std::memcmp(S.mat_out, cm.data(), 4u * sizeof(miyura::M4)) == 0);
    CHECK(S.hdr->accumulator_sec == acc);
    // targets out of range are refused by the block check
    Ext bad;
    bad.add(xt::kVFJ, {16u, 4u, 1u, 0u});
    fb.in.ext = bad.get();
    CHECK_EQ(miyura_step(a, &fb.in, &o.out), MIYURA_ERR_VALIDATION_FAILED);
    Ext bad2;
    bad2.add(xt::kVFJ, {16u, 6u, 0u, 0u});
    fb.in.ext = bad2.get();
    CHECK_EQ(miyura_step(a, &fb.in, &o.out), MIYURA_ERR_VALIDATION_FAILED);
    miyura_destroy(r);
    miyura_destroy(a);
}


// after FJ the hooks see which roots were truncated, which objects were re-homed and each object's net
// rigid transform (T1 T0^-1 left-multiplied per carry, reset by a re-home). Through V-FJ steps, and white-box for a
// sequence of actions. Outside the frame's call the record reads as empty.
TEST(r2_v_fj_action_record) {
    Scene sc;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(1u, 0u);
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    }
    miyura::StateView S = view(inst);
    float T0[16], T1[16], want[16];
    std::memcpy(T0, S.prev_root[0].m, sizeof T0);
    pose(fb, 30u);
    std::memcpy(T1, fb.roots[0].m, sizeof T1);
    carried_mat(T0, T1, kI, want);
    Ext e;
    e.add(xt::kVFJ, {16u, 1u, 0u, 0u});  // carry chain 0
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    S = view(inst);
    miyura::ExtCall x = fj_call(inst, S);
    CHECK(same_m4(miyura::ext_chain_net_carry(x, 0u), want));
    CHECK(same_m4(miyura::ext_chain_net_carry(x, 1u), kI));
    CHECK(!miyura::ext_chain_rehomed(x, 0u) && !miyura::ext_chain_rehomed(x, 1u));
    CHECK(!miyura::ext_root_truncated(x, 0u));
    Ext t;
    t.add(xt::kVFJ, {16u, 0u, 0u, 0u});  // truncate root 0
    fb.in.ext = t.get();
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    CHECK(miyura::ext_root_truncated(x, 0u));
    CHECK(same_m4(miyura::ext_chain_net_carry(x, 0u), kI));  // a new frame starts a new record
    Ext r;
    r.add(xt::kVFJ, {16u, 2u, 1u, 0u});  // re-home chain 1
    fb.in.ext = r.get();
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    CHECK(miyura::ext_chain_rehomed(x, 1u) && !miyura::ext_chain_rehomed(x, 0u));
    CHECK(!miyura::ext_root_truncated(x, 0u));
    fb.in.ext = nullptr;
    fb.in.flags = MIYURA_FRAME_FLAG_PAUSE;  // no FJ: the record is empty
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    CHECK(!miyura::ext_chain_rehomed(x, 1u));
    fb.in.flags = 0u;
    // white-box: carry, re-home, carry, carry on chain 0 -> the last two carries only
    miyura::ext_actions_begin(inst->ext);
    std::memcpy(T0, S.prev_root[0].m, sizeof T0);
    std::memcpy(T1, S.root_target[0].m, sizeof T1);
    miyura::ext_rigid_carry_chain(x, 0u);
    miyura::ext_rehome_chain(x, 0u);
    CHECK(miyura::ext_chain_rehomed(x, 0u));
    CHECK(same_m4(miyura::ext_chain_net_carry(x, 0u), kI));
    miyura::ext_rigid_carry_chain(x, 0u);
    miyura::ext_rigid_carry_chain(x, 0u);
    float once[16], twice[16];
    carried_mat(T0, T1, kI, once);
    carried_mat(T0, T1, once, twice);
    CHECK(same_m4(miyura::ext_chain_net_carry(x, 0u), twice));
    inst->ext.act_valid = false;
    miyura_destroy(inst);
}

// rigid carry of a sheet with column attach: each column moves with its own attach frame. In a frame with 0
// substeps the pinned top row (which sat on its attach points) lands on the attach points under the new transforms,
// virtual columns included, and each bone keeps sitting on its real particle; the net transform recorded for the
// sheet is its root slot's.
TEST(r2_v_fj_rigid_carry_sheet_column_attach) {
    SheetScene sc;
    sc.mb.add_hanging_chain(2, 0.05f, 2);  // a third slot for column 3
    sc.mb.finalize();
    sc.mb.desc.root_transform_slot_count = 3u;
    sc.mb.desc.sheet_count = 1u;
    sc.mb.desc.sheets = &sc.sd;
    MiyuraSheetColumnAttach ca[4]{};
    for (auto& a : ca) {
        a.struct_size = sizeof a;
        std::memcpy(a.root_in_slot_rest, kI, sizeof kI);
    }
    ca[0].transform_slot = 0;
    ca[0].flags = MIYURA_SHEET_ATTACH_FLAG_ROTATION;
    ca[1].transform_slot = 0;
    ca[2].transform_slot = -1;
    ca[3].transform_slot = 2;
    ca[3].flags = MIYURA_SHEET_ATTACH_FLAG_ROTATION;
    ca[3].root_in_slot_rest[3] = 0.05f;
    sc.sd.column_attach = ca;
    MiyuraInstance* inst = make(sc.mb.desc, {xt::kVFJ});
    FrameBuilder fb(3u, 0u);
    auto pose3 = [&](uint32_t k) {
        fb.roots[2] = mat_rot_z(0.03 * static_cast<double>(k), 0.1f, 0.0f, 0.02f * static_cast<float>(k));
        pose2(fb, k);
    };
    for (uint32_t k = 1u; k <= 10u; ++k) {
        pose3(k);
        CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    }
    miyura::StateView S = view(inst);
    const miyura::Model& m = inst->model;
    const miyura::SheetParam& sh = m.sheets[0];
    CHECK(sh.has_col_attach != 0u);
    float T0[16], T1[16], want[16];
    std::memcpy(T0, S.prev_root[1].m, sizeof T0);
    pose3(30u);
    std::memcpy(T1, fb.roots[1].m, sizeof T1);
    carried_mat(T0, T1, kI, want);
    std::vector<miyura::V3> top_before;
    for (uint32_t c = 0; c < sh.col_count; ++c) top_before.push_back(S.sheet_p[sh.first_particle + c * sh.col_stride]);
    Ext e;
    e.add(xt::kVFJ, {16u, 4u, 0u, 0u});
    fb.in.ext = e.get();
    fb.in.dt_seconds = 0.0f;
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);
    S = view(inst);
    uint32_t pinned = 0u;
    for (uint32_t i = 0; i < sh.particle_count; ++i) {
        const miyura::SheetParticleParam& pp = m.sheet_particles[sh.first_particle + i];
        if ((pp.static_flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED) == 0u) continue;
        const miyura::V3 a = miyura::sheet_attach_point(m, sh, pp, S.root_target);
        const miyura::V3 p = S.sheet_p[sh.first_particle + i];
        CHECK(std::fabs(a.x - p.x) < 1e-5f && std::fabs(a.y - p.y) < 1e-5f && std::fabs(a.z - p.z) < 1e-5f);
        ++pinned;
    }
    CHECK_EQ(pinned, 7u);
    for (uint32_t r = 0; r < sh.row_count; ++r)
        for (uint32_t c = 0; c < sh.col_count; ++c) {
            const miyura::M4& b = S.sheet_bone_mat_out[sh.first_real_bone + r * sh.col_count + c];
            const miyura::V3 p = S.sheet_p[sh.first_particle + (r * sh.row_stride) * sh.virt_cols + c * sh.col_stride];
            CHECK(std::fabs(b.m[3] - p.x) < 1e-5f && std::fabs(b.m[7] - p.y) < 1e-5f && std::fabs(b.m[11] - p.z) < 1e-5f);
        }
    miyura::ExtCall x = fj_call(inst, S);
    CHECK(same_m4(miyura::ext_sheet_net_carry(x, 0u), want));
    // per column: each column's net transform takes its pinned real particle from where it was to where it is; the
    // column without slot carries exactly the sheet root's transform
    for (uint32_t c = 0; c < sh.col_count; ++c) {
        const miyura::M4 Mc = miyura::ext_sheet_column_net_carry(x, 0u, c);
        const uint32_t i = sh.first_particle + c * sh.col_stride;  // row 0, real column c
        const miyura::V3 q = miyura::transform_point(Mc, top_before[c]);
        const miyura::V3 p = S.sheet_p[i];
        CHECK(std::fabs(q.x - p.x) < 1e-5f && std::fabs(q.y - p.y) < 1e-5f && std::fabs(q.z - p.z) < 1e-5f);
    }
    CHECK(same_m4(miyura::ext_sheet_column_net_carry(x, 0u, 2u), want));
    CHECK(!same_m4(miyura::ext_sheet_column_net_carry(x, 0u, 0u), want));
    CHECK(same_m4(miyura::ext_sheet_column_net_carry(x, 0u, 4u), kI));  // out of range
    // a re-home resets every column
    x.hook = miyura::kHookFJ;
    miyura::ext_rehome_sheet(x, 0u);
    CHECK(miyura::ext_sheet_rehomed(x, 0u));
    for (uint32_t c = 0; c < sh.col_count; ++c) CHECK(same_m4(miyura::ext_sheet_column_net_carry(x, 0u, c), kI));
    inst->ext.act_valid = false;
    miyura_destroy(inst);
}

TFW_MAIN()
