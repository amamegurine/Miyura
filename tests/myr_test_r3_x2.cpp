// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_builtin.h"
#include "runtime/myr_ext_registry.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
using miyura::V3;

namespace {

constexpr uint32_t kX2 = miyura::kExtX2;

// Three 5-node chains hanging from root slots 0..2.
struct Scene {
    ModelBuilder mb;
    Scene() {
        for (int32_t s = 0; s < 3; ++s) mb.add_hanging_chain(5, 0.05f, s);
        mb.finalize();
    }
};

struct Link {
    uint32_t a, b, first, count;
    float k, rho;
};
// An X2 block: header, links, rest distances.
std::vector<uint32_t> block(uint32_t iters, const std::vector<Link>& links, const std::vector<float>& rest) {
    std::vector<uint32_t> w;
    w.push_back(static_cast<uint32_t>(16u + 32u * links.size() + 4u * rest.size()));
    w.push_back(iters);
    w.push_back(static_cast<uint32_t>(links.size()));
    w.push_back(static_cast<uint32_t>(rest.size()));
    for (const Link& l : links) {
        w.push_back(l.a);
        w.push_back(l.b);
        w.push_back(l.first);
        w.push_back(l.count);
        w.push_back(tfw::fbits(l.k));
        w.push_back(tfw::fbits(l.rho));
        w.push_back(0u);
        w.push_back(0u);
    }
    for (float r : rest) w.push_back(tfw::fbits(r));
    return w;
}
// Links (0,1) and (1,2), depths 1..4, rest 0.1.
std::vector<uint32_t> ring(float k, float rho, float d0 = 0.1f, uint32_t iters = 2u) {
    return block(iters, {{0, 1, 1, 4, k, rho}, {1, 2, 1, 4, k, rho}}, std::vector<float>(8, d0));
}

MiyuraInstance* make(const MiyuraModelDesc& d, const std::vector<uint32_t>* blk, bool select = true,
                     MiyuraErrorInfo* err = nullptr, MiyuraStatus want = MIYURA_OK) {
    MiyuraExtensionSelect sel{kX2, 2u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX2;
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

// Roots 0.1 m apart along x, splaying outward and swaying (chains 0 and 2 tilt away from chain 1).
void pose(FrameBuilder& fb, uint32_t k, float amp = 0.6f) {
    const double a = amp * std::sin(0.15 * static_cast<double>(k));
    fb.roots[0] = mat_rot_z(-a, -0.1f, 0.0f, 0.0f);
    fb.roots[1] = mat_rot_z(0.0, 0.0f, 0.0f, 0.0f);
    fb.roots[2] = mat_rot_z(a, 0.1f, 0.0f, 0.0f);
    fb.finalize();
}

miyura::StateView view(MiyuraInstance* inst) { return miyura::make_state_view(inst->layout, inst->block); }

// ---- the oracle, written out separately ----
bool o_project(V3& P, V3& Q, bool fp, bool fq, float d0, float k, float rho) {
    const float dx = Q.x - P.x, dy = Q.y - P.y, dz = Q.z - P.z;
    const float q = ((dx * dx) + (dy * dy)) + (dz * dz);
    if (!(q > miyura::k::EPS_GEOM)) return false;
    const float L = miyura::sqrt_f32(q);
    const float e = L - d0;
    if (!(e > 0.0f)) return false;
    const float cap = rho * d0;
    float w = e * k;
    if ((L - w) > cap) w = L - cap;
    if (!(w > 0.0f)) return false;
    const float h = (fp && fq) ? w * 0.5f : w;
    const float tau = h / L;
    const float cx = tau * dx, cy = tau * dy, cz = tau * dz;
    if (fp) P = V3{P.x + cx, P.y + cy, P.z + cz};
    if (fq) Q = V3{Q.x - cx, Q.y - cy, Q.z - cz};
    return true;
}
V3 o_limit(V3 p, V3 c, float R) {
    const float dx = p.x - c.x, dy = p.y - c.y, dz = p.z - c.z;
    const float q = ((dx * dx) + (dy * dy)) + (dz * dz);
    if (q <= R * R) return p;
    const float s = R / miyura::sqrt_f32(q);
    return V3{c.x + s * dx, c.y + s * dy, c.z + s * dz};
}
void oracle(const miyura::Model& m, std::vector<V3>& p, uint32_t iters, const std::vector<Link>& links,
            const std::vector<float>& rest) {
    std::vector<uint8_t> t(p.size(), 0u);
    bool any = false;
    for (uint32_t it = 0; it < iters; ++it) {
        uint32_t o = 0u;
        for (const Link& l : links) {
            for (uint32_t j = 0; j < l.count; ++j) {
                const uint32_t i = l.first + j;
                const bool fa = (m.node(l.a, i).flags & MIYURA_NODE_FLAG_PINNED) == 0u;
                const bool fb = (m.node(l.b, i).flags & MIYURA_NODE_FLAG_PINNED) == 0u;
                const uint32_t ia = m.chains[l.a].first_node + i, ib = m.chains[l.b].first_node + i;
                if ((fa || fb) && o_project(p[ia], p[ib], fa, fb, rest[o + j], l.k, l.rho)) {
                    if (fa) t[ia] = 1u;
                    if (fb) t[ib] = 1u;
                    any = true;
                }
            }
            o += l.count;
        }
    }
    if (!any) return;
    for (uint32_t c = 0; c < m.chain_count; ++c)
        for (uint32_t i = 1u; i < m.chains[c].node_count; ++i) {
            const uint32_t n = m.chains[c].first_node + i;
            if (t[n]) p[n] = o_limit(p[n], p[n - 1u], m.node(c, i).bone_length);
        }
}

// Calls the X2 hook of inst on its current positions.
void call_bx1(MiyuraInstance* inst) {
    const miyura::StateView S = view(inst);
    miyura::ExtCall x;
    x.hook = miyura::kHookBX1;
    x.m = &inst->model;
    x.S = &S;
    x.rt = &inst->ext;
    x.slot = &inst->ext.slots[0];
    inst->ext.slots[0].d->hook(x);
}

}  // namespace

// the hook on scattered positions equals the oracle bit for bit, for
// several parameter sets (stretched, coincident, inside d0, d0 = 0 weld, k = 0 at the cap, a pinned end).
TEST(r3_x2_hook_matches_the_oracle) {
    struct Case {
        uint32_t iters;
        std::vector<Link> links;
        std::vector<float> rest;
        bool pin_mid;
    };
    const std::vector<Case> cases = {
        {1u, {{0, 1, 1, 4, 1.0f, 1.0f}, {1, 2, 1, 4, 1.0f, 1.0f}}, std::vector<float>(8, 0.1f), false},
        {4u, {{0, 1, 1, 4, 0.5f, 1.2f}, {0, 2, 2, 2, 0.3f, 1.5f}, {1, 2, 1, 4, 0.5f, 1.2f}},
         {0.1f, 0.1f, 0.12f, 0.15f, 0.2f, 0.2f, 0.1f, 0.1f, 0.0f, 0.1f}, false},
        {2u, {{0, 1, 1, 2, 1.0f, 1.0f}, {0, 1, 3, 2, 0.0f, 1.2f}, {1, 2, 1, 4, 1.0f, 1.0f}},
         {0.0f, 0.0f, 0.05f, 0.05f, 1.0f, 1.0f, 1.0f, 1.0f}, false},
        {3u, {{0, 1, 1, 4, 0.7f, 1.1f}, {1, 2, 1, 4, 0.7f, 1.1f}}, std::vector<float>(8, 0.08f), true},
    };
    for (const Case& cs : cases) {
        Scene sc;
        if (cs.pin_mid) sc.mb.nodes[1][2].flags |= MIYURA_NODE_FLAG_PINNED;
        sc.mb.finalize();
        const std::vector<uint32_t> blk = block(cs.iters, cs.links, cs.rest);
        MiyuraInstance* inst = make(sc.mb.desc, &blk);
        const miyura::StateView S = view(inst);
        // scattered positions (chain 1 depth 3 coincides with chain 0 depth 3)
        for (uint32_t c = 0; c < 3u; ++c)
            for (uint32_t i = 0; i < 5u; ++i)
                S.p[5u * c + i] = V3{0.13f * static_cast<float>(c) + 0.011f * static_cast<float>(i * i),
                                     -0.047f * static_cast<float>(i), 0.02f * static_cast<float>((c + i) % 3u)};
        S.p[5u + 3u] = S.p[3u];
        std::vector<V3> want(S.p, S.p + 15);
        oracle(inst->model, want, cs.iters, cs.links, cs.rest);
        call_bx1(inst);
        for (uint32_t n = 0; n < 15u; ++n) CHECK(std::memcmp(&want[n], &S.p[n], sizeof(V3)) == 0);
        if (cs.pin_mid) {  // the pinned node was not written
            CHECK(std::memcmp(&want[7], &S.p[7], sizeof(V3)) == 0);
        }
        miyura_destroy(inst);
    }
}

// X2 with the default (no links) block, or a block of zero links, is bit-identical to no extension
// over steps, warmup, reset, pause and snapshot continuation (only the base state is compared: v3 vs v2 container).
TEST(r3_x2_neutral_equals_no_extension) {
    Scene sc;
    const std::vector<uint32_t> zero = block(16u, {}, {});
    MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
    MiyuraInstance* def = make(sc.mb.desc, nullptr);
    MiyuraInstance* z = make(sc.mb.desc, &zero);
    FrameBuilder fb(3u, 0u, 1.0f / 30.0f);
    OutputBuffer a(15u), b(15u), c(15u);
    for (uint32_t k = 1u; k <= 60u; ++k) {
        pose(fb, k);
        fb.in.flags = (k == 20u) ? MIYURA_FRAME_FLAG_RESET_STATE : (k == 30u ? MIYURA_FRAME_FLAG_PAUSE : 0u);
        if (k == 40u) {
            CHECK_EQ(miyura_warmup(off, &fb.in, 3u), MIYURA_OK);
            CHECK_EQ(miyura_warmup(def, &fb.in, 3u), MIYURA_OK);
            CHECK_EQ(miyura_warmup(z, &fb.in, 3u), MIYURA_OK);
        }
        CHECK_EQ(miyura_step(off, &fb.in, &a.out), MIYURA_OK);
        CHECK_EQ(miyura_step(def, &fb.in, &b.out), MIYURA_OK);
        CHECK_EQ(miyura_step(z, &fb.in, &c.out), MIYURA_OK);
        CHECK(a.chain_mats == b.chain_mats);
        CHECK(a.chain_mats == c.chain_mats);
    }
    CHECK(base_of(snap(off)) == base_of(snap(def)));
    CHECK(base_of(snap(off)) == base_of(snap(z)));
    miyura_destroy(z);
    miyura_destroy(def);
    miyura_destroy(off);
}

// links whose rest distance is never exceeded write nothing; once a pair stretches past d0 the
// run departs from the unextended one, and pulls the chains closer.
TEST(r3_x2_no_op_frames_and_the_pull) {
    Scene sc;
    const std::vector<uint32_t> slack = ring(1.0f, 1.0f, 5.0f);
    const std::vector<uint32_t> tight = ring(1.0f, 1.2f, 0.1f, 4u);
    MiyuraInstance* off = make(sc.mb.desc, nullptr, false);
    MiyuraInstance* s = make(sc.mb.desc, &slack);
    MiyuraInstance* t = make(sc.mb.desc, &tight);
    FrameBuilder fb(3u, 0u, 1.0f / 30.0f);
    OutputBuffer a(15u), b(15u), c(15u);
    float gap_off = 0.0f, gap_on = 0.0f;
    for (uint32_t k = 1u; k <= 60u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(off, &fb.in, &a.out), MIYURA_OK);
        CHECK_EQ(miyura_step(s, &fb.in, &b.out), MIYURA_OK);
        CHECK_EQ(miyura_step(t, &fb.in, &c.out), MIYURA_OK);
        CHECK(a.chain_mats == b.chain_mats);
        const miyura::StateView A = view(off), T = view(t);
        for (uint32_t i = 1u; i < 5u; ++i) {
            gap_off = std::fmax(gap_off, std::sqrt(miyura::len2(miyura::sub(A.p[i], A.p[5u + i]))));
            gap_on = std::fmax(gap_on, std::sqrt(miyura::len2(miyura::sub(T.p[i], T.p[5u + i]))));
        }
    }
    CHECK(gap_on < gap_off);
    CHECK(gap_off > 0.1f);  // the scene does stretch the links
    CHECK(base_of(snap(off)) != base_of(snap(t)));
    miyura_destroy(t);
    miyura_destroy(s);
    miyura_destroy(off);
}

// (profile 3 status mapping): L1 STRUCT_SIZE; L2..L6 VALIDATION_FAILED at stage 4, field_offset at the field,
// sub_index the link / element; the first violation wins.
TEST(r3_x2_block_checks) {
    Scene sc;
    struct Bad {
        std::vector<uint32_t> w;
        MiyuraStatus st;
        uint32_t off;
        int32_t sub;
    };
    std::vector<Bad> v;
    auto base = [] { return ring(0.5f, 1.2f); };
    {  // L1: size word wrong
        auto w = base();  // a trailing word: the size word matches the bytes, not 16 + 32 L + 4 P
        w.push_back(0u);
        w[0] = static_cast<uint32_t>(w.size() * 4u);
        v.push_back({w, MIYURA_ERR_STRUCT_SIZE, 0u, -1});
    }
    {  // L2: kind, reserved
        auto w = base();
        w[4 + 8 + 6] = 1u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 32u + 24u, 1});
        w = base();
        w[4 + 7] = 1u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 28u, 0});
    }
    {  // L3: total pair count, pair_count 0, first_depth 0, a > b, order, overlap
        auto w = block(1u, {{0, 1, 1, 2, 1.0f, 1.0f}}, {0.1f, 0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 12u, -1});  // header and size say 3, the link sums to 2
        w = block(1u, {{0, 1, 1, 2, 1.0f, 1.0f}, {1, 2, 1, 0, 1.0f, 1.0f}}, {0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 32u + 12u, 1});
        w = block(1u, {{0, 1, 0, 2, 1.0f, 1.0f}}, {0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 8u, 0});
        w = block(1u, {{1, 0, 1, 2, 1.0f, 1.0f}}, {0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u, 0});
        w = block(1u, {{1, 2, 1, 1, 1.0f, 1.0f}, {0, 1, 1, 1, 1.0f, 1.0f}}, {0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 32u, 1});
        w = block(1u, {{0, 1, 1, 2, 1.0f, 1.0f}, {0, 1, 2, 2, 1.0f, 1.0f}}, {0.1f, 0.1f, 0.1f, 0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 32u + 8u, 1});
    }
    {  // L4: chain out of range, a == b, depth beyond the shorter chain
        auto w = block(1u, {{0, 3, 1, 1, 1.0f, 1.0f}}, {0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 4u, 0});
        w = block(1u, {{1, 1, 1, 1, 1.0f, 1.0f}}, {0.1f});
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 4u, 0});
        w = block(1u, {{0, 1, 2, 4, 1.0f, 1.0f}}, std::vector<float>(4, 0.1f));
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 12u, 0});
    }
    {  // L6: iterations, stiffness, ratio, rest distance (-0.0f, NaN, too large)
        auto w = base();
        w[1] = 17u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 4u, -1});
        w = base();
        w[1] = 0u;
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 4u, -1});
        w = base();
        w[4 + 4] = tfw::fbits(1.0001f);
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 16u, 0});
        w = base();
        w[4 + 8 + 4] = tfw::fbits(-0.0f);
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 32u + 16u, 1});
        w = base();
        w[4 + 5] = tfw::fbits(0.99f);
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 20u, 0});
        w = base();
        w[4 + 16 + 3] = tfw::fbits(-0.0f);
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 64u + 12u, 3});
        w = base();
        w[4 + 16 + 5] = tfw::fbits(std::nanf(""));
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 64u + 20u, 5});
        w = base();
        w[4 + 16 + 7] = tfw::fbits(1.5e6f);
        v.push_back({w, MIYURA_ERR_VALIDATION_FAILED, 16u + 64u + 28u, 7});
    }
    for (const Bad& b : v) {
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = make(sc.mb.desc, &b.w, true, &e, b.st);
        CHECK(inst == nullptr);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        CHECK_EQ(e.field_offset, b.off);
        CHECK_EQ(e.object_index, 0);
        CHECK_EQ(e.sub_index, b.sub);
    }
    // the edges that are valid: k = 0, rho = 1000, d0 = 0, 16 iterations
    const std::vector<uint32_t> ok = block(16u, {{0, 1, 1, 4, 0.0f, 1000.0f}}, {0.0f, 0.0f, 1.0e6f, 0.1f});
    MiyuraInstance* inst = make(sc.mb.desc, &ok);
    miyura_destroy(inst);
}

// P words (iterations, k, rho, rest distances) update hot and take effect; T words (links) are refused with
// the instance unchanged. A run updated at frame k equals a new instance with the new block loading frame k's
// snapshot. Repeat and snapshot continuation are bit-exact.
TEST(r3_x2_hot_update_and_snapshot) {
    Scene sc;
    const std::vector<uint32_t> b0 = ring(0.5f, 1.2f), b1 = ring(0.9f, 1.05f, 0.08f, 3u);
    MiyuraInstance* a = make(sc.mb.desc, &b0);
    MiyuraInstance* rep = make(sc.mb.desc, &b0);
    FrameBuilder fb(3u, 0u, 1.0f / 30.0f);
    OutputBuffer oa(15u), orp(15u);
    for (uint32_t k = 1u; k <= 20u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(rep, &fb.in, &orp.out), MIYURA_OK);
        CHECK(oa.chain_mats == orp.chain_mats);
    }
    const std::vector<uint8_t> s20 = snap(a);
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX2;
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    {  // T change: a link's depth range
        const std::vector<uint32_t> t = block(2u, {{0, 1, 1, 3, 0.5f, 1.2f}, {1, 2, 1, 4, 0.5f, 1.2f}},
                                              std::vector<float>(7, 0.1f));
        p.params_bytes = static_cast<uint32_t>(t.size() * 4u);
        p.params = t.data();
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, &e), MIYURA_ERR_VALIDATION_FAILED);
        CHECK_EQ(e.stage, static_cast<uint32_t>(MIYURA_STAGE_EXTENSION));
        const std::vector<uint32_t> t2 = block(2u, {{0, 1, 1, 4, 0.5f, 1.2f}, {0, 2, 1, 4, 0.5f, 1.2f}},
                                               std::vector<float>(8, 0.1f));
        p.params_bytes = static_cast<uint32_t>(t2.size() * 4u);
        p.params = t2.data();
        CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_ERR_VALIDATION_FAILED);
        CHECK(snap(a) == s20);
    }
    p.params_bytes = static_cast<uint32_t>(b1.size() * 4u);
    p.params = b1.data();
    CHECK_EQ(miyura_update_params(a, &sc.mb.desc, &ps, nullptr), MIYURA_OK);
    MiyuraInstance* n = make(sc.mb.desc, &b1);
    MiyuraSnapshotLoadReport rp{};
    rp.struct_size = sizeof rp;
    CHECK_EQ(miyura_snapshot_load_ex(n, s20.data(), s20.size(), &rp, nullptr), MIYURA_OK);
    CHECK(rp.flags & MIYURA_LOAD_REPORT_PARAMS_DIFFER);
    OutputBuffer on(15u);
    for (uint32_t k = 21u; k <= 50u; ++k) {
        pose(fb, k);
        CHECK_EQ(miyura_step(a, &fb.in, &oa.out), MIYURA_OK);
        CHECK_EQ(miyura_step(n, &fb.in, &on.out), MIYURA_OK);
        CHECK_EQ(miyura_step(rep, &fb.in, &orp.out), MIYURA_OK);
        CHECK(oa.chain_mats == on.chain_mats);
    }
    CHECK(snap(a) == snap(n));
    CHECK(oa.chain_mats != orp.chain_mats);  // the new values matter
    miyura_destroy(n);
    miyura_destroy(rep);
    miyura_destroy(a);
}

TFW_MAIN()
