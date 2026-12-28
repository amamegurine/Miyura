// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kMoving = MIYURA_CHAIN_FLAG_MOVING_BODY;

struct P3 {
    float x, y, z;
};

// Direction (unit) of rest segment i, 1 based.
using Dir = P3 (*)(uint32_t);
P3 down(uint32_t) { return {0.0f, -1.0f, 0.0f}; }
P3 curved(uint32_t i) {
    const float a = 0.07f * static_cast<float>(i);
    const float x = std::sin(a), y = -std::cos(a), z = 0.3f * std::sin(2.0f * a);
    const float l = std::sqrt(x * x + y * y + z * z);
    return {x / l, y / l, z / l};
}
P3 helix(uint32_t i) {
    const float a = 0.5f * static_cast<float>(i);
    const float x = 0.6f * std::cos(a), y = -0.8f, z = 0.6f * std::sin(a);
    const float l = std::sqrt(x * x + y * y + z * z);
    return {x / l, y / l, z / l};
}

P3 arc60(uint32_t i) {  // of 43 segments
    const float a = 1.0471976f * static_cast<float>(i - 1u) / 42.0f;
    return {std::sin(a), -std::cos(a), 0.0f};
}

P3 along(uint32_t) { return {0.0f, 0.0f, 1.0f}; }

P3 slope(uint32_t) {
    const float l = std::sqrt(1.0f + 0.15f * 0.15f);
    return {1.0f / l, -0.15f / l, 0.0f};
}

// One chain of `segments` segments, `length` long in all.
struct Strand {
    ModelBuilder mb;
    uint32_t n;
    float seg;
    Strand(uint32_t segments, float length, Dir dir, uint32_t flags = kMoving) : n(segments + 1u) {
        seg = length / static_cast<float>(segments);
        mb.add_hanging_chain(n, seg);
        MiyuraChainDesc& ch = mb.chains[0];
        ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | flags;
        ch.stiffness_rate = 3.0f;
        ch.damping_rate = 6.0f;
        if (flags & kMoving) {
            ch.stiffness_length = 0.07f;
            ch.air_damping = 2.0f;
        }
        for (uint32_t i = 1u; i < n; ++i) {
            const P3 d = dir(i);
            MiyuraChainNodeDesc& nd = mb.nodes[0][i];
            nd.rest_local_pos[0] = seg * d.x;
            nd.rest_local_pos[1] = seg * d.y;
            nd.rest_local_pos[2] = seg * d.z;
            nd.radius = 0.005f;
        }
    }
    MiyuraChainDesc& chain() { return mb.chains[0]; }
};

// An instance of the strand with `fine` substeps per 1/60 s.
struct Run {
    Strand& s;
    MiyuraInstance* inst = nullptr;
    OutputBuffer ob;
    uint32_t fine;
    uint32_t frame = 0u;
    uint32_t root_slots = 1u;
    float root_x = 0.0f;
    float coll_x = 0.0f;
    float sheet_z = 0.0f;     // root slot 1
    float root_turn = 0.0f;   // root slot 0 turned about y, rad
    std::vector<P3> coll_at;  // where each collider slot is; empty: slot 0 at coll_x
    Run(Strand& st, uint32_t fine_steps = 1u, std::vector<uint32_t> ext = {}) : s(st), ob(st.n), fine(fine_steps) {
        s.mb.time_cfg.fixed_dt_seconds = 1.0f / (60.0f * static_cast<float>(fine));
        s.mb.finalize();
        std::vector<MiyuraExtensionSelect> sel;
        for (uint32_t id : ext) sel.push_back({id, 1u});
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.model = &s.mb.desc;
        ci.extension_count = static_cast<uint32_t>(sel.size());
        ci.extensions = sel.empty() ? nullptr : sel.data();
        CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
    }
    Run(const Run&) = delete;
    Run& operator=(const Run&) = delete;
    ~Run() { miyura_destroy(inst); }
    // One step of 1 / (60 fine) s.
    void step() {
        FrameBuilder fb(root_slots, s.mb.desc.collider_transform_slot_count, 1.0f / (60.0f * static_cast<float>(fine)));
        fb.roots[0] = mat_rot_y(root_turn, root_x, 0.0f, 0.0f);
        if (fb.roots.size() > 1u) fb.roots[1] = mat_translate(0.0f, 0.0f, sheet_z);
        if (!fb.coll_mats.empty()) fb.coll_mats[0] = mat_translate(coll_x, 0.0f, 0.0f);
        for (size_t k = 0u; k < coll_at.size() && k < fb.coll_mats.size(); ++k)
            fb.coll_mats[k] = mat_translate(coll_at[k].x, coll_at[k].y, coll_at[k].z);
        fb.in.flags = frame == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.in.frame_index = frame++;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    void steps(uint32_t count) {
        for (uint32_t i = 0u; i < count; ++i) step();
    }
    miyura::StateView state() const { return miyura::make_state_view(inst->layout, inst->block); }
    P3 pos(uint32_t i) const {
        float p[3];
        ob.node_pos(i, p);
        return {p[0], p[1], p[2]};
    }
    // Puts node i where `at(i)` says, at rest.
    template <class F>
    void place(F at) {
        const miyura::StateView S = state();
        for (uint32_t i = 1u; i < s.n; ++i) {
            const P3 p = at(i);
            S.p[i] = miyura::V3{p.x, p.y, p.z};
            S.p_prev[i] = S.p[i];
            S.v[i] = miyura::V3{0.0f, 0.0f, 0.0f};
        }
    }
    float top_speed() const {
        const miyura::StateView S = state();
        float m = 0.0f;
        for (uint32_t i = 1u; i < s.n; ++i)
            m = std::max(m, std::sqrt(S.v[i].x * S.v[i].x + S.v[i].y * S.v[i].y + S.v[i].z * S.v[i].z));
        return m;
    }
    bool finite_and_exact() const {
        for (uint32_t i = 1u; i < s.n; ++i) {
            const P3 a = pos(i - 1u), b = pos(i);
            const float l = std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
            const float want = s.mb.nodes[0][i].bone_length;
            if (!(std::fabs(l - want) < 3.0e-6f)) {
                std::printf("  node %u: length %g, want %g\n", i, static_cast<double>(l), static_cast<double>(want));
                return false;
            }
        }
        return true;
    }
};

struct Swing {
    float period = 0.0f;  // s, from the zero crossings of the tip
    uint32_t crossings = 0u;
    float tip_end = 0.0f;  // |x| after 8 s
};

// Lets a straight strand go at 30 degrees.
Swing swing(uint32_t segments, uint32_t fine, float rate = 3.0f) {
    Strand st(segments, 0.6f, down);
    st.chain().stiffness_rate = rate;
    Run r(st, fine);
    r.step();
    r.place([&](uint32_t i) {
        const float l = st.seg * static_cast<float>(i);
        return P3{0.5f * l, -0.8660254f * l, 0.0f};
    });
    Swing w;
    float first = 0.0f, last = 0.0f, before = 0.3f;
    for (uint32_t k = 1u; k <= 480u * fine; ++k) {
        r.step();
        const float x = r.pos(st.n - 1u).x;
        if ((x > 0.0f) != (before > 0.0f) && w.crossings < 3u) {
            const float t = (static_cast<float>(k - 1u) + before / (before - x)) / (60.0f * static_cast<float>(fine));
            if (w.crossings == 0u) first = t;
            last = t;
            ++w.crossings;
        }
        before = x;
    }
    if (w.crossings >= 2u) w.period = 2.0f * (last - first) / static_cast<float>(w.crossings - 1u);
    w.tip_end = std::fabs(before);
    return w;
}

// Tip deflection of the strand at rest under a sideways pull.
float sag(uint32_t segments) {
    Strand st(segments, 0.6f, down);
    st.chain().stiffness_rate = 6.0f;
    st.mb.desc.gravity_mps2[0] = 3.0f;
    Run r(st);
    r.steps(600u);
    return r.pos(st.n - 1u).x;
}

// Energy of the strand (per mean segment's mass): motion, height and bending about the rest shape. A node weighs half of
// each segment beside it, so the tip half a segment (all segments are equal here).
double energy(const Run& r, Dir dir) {
    const miyura::StateView S = r.state();
    const double om = r.s.mb.chains[0].stiffness_rate, ref = 0.07, L = r.s.seg;
    const double k = om * om * ref * ref * ref * ref / (L * L * L * L);  // B / (Ld L^2), Ld = L = mean
    double M[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
    double e = 0.0;
    for (uint32_t i = 1u; i < r.s.n; ++i) {
        const P3 q = dir(i);
        const double rest[3] = {q.x, q.y, q.z};
        const double d[3] = {static_cast<double>(S.p[i].x) - S.p[i - 1u].x, static_cast<double>(S.p[i].y) - S.p[i - 1u].y,
                             static_cast<double>(S.p[i].z) - S.p[i - 1u].z};
        const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        double t[3], u[3];
        for (int a = 0; a < 3; ++a) t[a] = M[a][0] * rest[0] + M[a][1] * rest[1] + M[a][2] * rest[2];
        for (int a = 0; a < 3; ++a) u[a] = d[a] / len;
        for (int a = 0; a < 3; ++a) e += 0.5 * k * (d[a] - L * t[a]) * (d[a] - L * t[a]);
        const double v2 = static_cast<double>(S.v[i].x) * S.v[i].x + static_cast<double>(S.v[i].y) * S.v[i].y +
                          static_cast<double>(S.v[i].z) * S.v[i].z;
        const double mu = (i + 1u < r.s.n) ? 1.0 : 0.5;
        e += mu * (0.5 * v2 + 9.81 * S.p[i].y);
        // M <- (smallest rotation t -> u) M
        const double c = t[0] * u[0] + t[1] * u[1] + t[2] * u[2];
        const double v[3] = {t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]};
        const double K[3][3] = {{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}};
        double R[3][3], out[3][3];
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) R[a][b] = (a == b ? c : 0.0) + K[a][b] + v[a] * v[b] / (1.0 + c);
        for (int a = 0; a < 3; ++a)
            for (int b = 0; b < 3; ++b) out[a][b] = R[a][0] * M[0][b] + R[a][1] * M[1][b] + R[a][2] * M[2][b];
        std::memcpy(M, out, sizeof M);
    }
    return e;
}

// A capsule along z in slot 0 (moved along x by Run::coll_x).
void add_capsule(Strand& st, float y, float radius) {
    st.mb.colliders.push_back(default_capsule_collider(0, 1u, 0.0f, y, -0.3f, 0.0f, y, 0.3f, radius));
    st.mb.desc.collider_transform_slot_count = 1u;
    st.chain().collision_layer_mask = 1u;
}

// Depth of the deepest node inside the capsule, m.
float depth(const Run& r, float cx, float cy, float radius) {
    float worst = 0.0f;
    for (uint32_t i = 1u; i < r.s.n; ++i) {
        const P3 p = r.pos(i);
        const float d = std::sqrt((p.x - cx) * (p.x - cx) + (p.y - cy) * (p.y - cy));
        worst = std::max(worst, radius + r.s.mb.nodes[0][i].radius - d);
    }
    return worst;
}

// A capsule in its own slot, from a to b when the slot is at the origin.
void add_capsule_slot(Strand& st, P3 a, P3 b, float radius) {
    const int32_t slot = static_cast<int32_t>(st.mb.colliders.size());
    st.mb.colliders.push_back(default_capsule_collider(slot, 1u, a.x, a.y, a.z, b.x, b.y, b.z, radius));
    st.mb.desc.collider_transform_slot_count = static_cast<uint32_t>(slot) + 1u;
    st.chain().collision_layer_mask = 1u;
}

// Depth of the deepest node inside the capsule from a to b, m.
float depth_in(const Run& r, P3 a, P3 b, float radius) {
    float worst = 0.0f;
    const P3 u{b.x - a.x, b.y - a.y, b.z - a.z};
    for (uint32_t i = 1u; i < r.s.n; ++i) {
        const P3 p = r.pos(i);
        float t = ((p.x - a.x) * u.x + (p.y - a.y) * u.y + (p.z - a.z) * u.z) / (u.x * u.x + u.y * u.y + u.z * u.z);
        t = std::min(std::max(t, 0.0f), 1.0f);
        const float x = p.x - a.x - t * u.x, y = p.y - a.y - t * u.y, z = p.z - a.z - t * u.z;
        worst = std::max(worst, radius + r.s.mb.nodes[0][i].radius - std::sqrt(x * x + y * y + z * z));
    }
    return worst;
}

// A sheet in the x-y plane, 0.3 m wide and 0.72 m down from the origin, every particle pinned to root slot 1: a wall that
// guards the strand. Attach before making the Run.
struct Wall {
    static constexpr uint32_t C = 7u, R = 13u;
    std::vector<float> rest;
    std::vector<uint32_t> nf;
    MiyuraSheetDesc sd{};
    explicit Wall(Strand& st) : nf(C * R, MIYURA_SHEET_NODE_FLAG_PINNED) {
        for (uint32_t row = 0u; row < R; ++row)
            for (uint32_t col = 0u; col < C; ++col)
                rest.insert(rest.end(), {0.05f * static_cast<float>(col) - 0.15f, -0.06f * static_cast<float>(row), 0.0f});
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.col_count = C;
        sd.row_count = R;
        sd.xpbd_iterations = 1u;
        sd.root_transform_slot = 1;
        sd.ref_frame_slot = -1;
        sd.area_density = 0.18f;
        sd.edge_bend_boost = 1.0f;
        sd.thickness = 0.008f;
        sd.max_speed_mps = 30.0f;
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nf.data();
        st.chain().flags |= MIYURA_CHAIN_FLAG_SHEET_GUARD | MIYURA_CHAIN_FLAG_GUARD_FACING | MIYURA_CHAIN_FLAG_RELATIVE_CONTACT;
        st.chain().sheet_guard_mask = 1u;
        st.mb.desc.root_transform_slot_count = 2u;
        st.mb.desc.sheet_count = 1u;
        st.mb.desc.sheets = &sd;
    }
};

// How far the step's result is from the implicit step it stands for, for a strand that was at rest in its rest shape, with no
// gravity and no damping: at the solution the gradient of inertia and bending, summed from the tip up to a segment, lies along
// that segment (the tension). Returns the largest part across, times h^2, in m.
double step_residual(const Run& r, Dir dir, const std::vector<P3>& start, const Mat4& root) {
    const uint32_t n = r.s.n;
    const double h = 1.0 / 60.0, ih2 = 1.0 / (h * h);
    const double om = r.s.mb.chains[0].stiffness_rate, ref = 0.07, L = r.s.seg;
    const double k = std::min(om * om * ref * ref * ref * ref / (L * L * L * L), 2000.0 * ih2);
    std::vector<double> x(3u * n);
    for (uint32_t i = 0u; i < n; ++i) {
        const P3 p = r.pos(i);
        x[3u * i] = p.x;
        x[3u * i + 1u] = p.y;
        x[3u * i + 2u] = p.z;
    }
    auto bending = [&]() {
        double M[3][3];
        for (int a = 0; a < 3; ++a)
            for (int c = 0; c < 3; ++c) M[a][c] = root.m[4 * a + c];
        double e = 0.0;
        for (uint32_t i = 1u; i < n; ++i) {
            const P3 q = dir(i);
            const double rest[3] = {q.x, q.y, q.z};
            double d[3], t[3], u[3];
            for (int a = 0; a < 3; ++a) d[a] = x[3u * i + a] - x[3u * (i - 1u) + a];
            const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            for (int a = 0; a < 3; ++a) t[a] = M[a][0] * rest[0] + M[a][1] * rest[1] + M[a][2] * rest[2];
            const double tl = std::sqrt(t[0] * t[0] + t[1] * t[1] + t[2] * t[2]);
            for (int a = 0; a < 3; ++a) t[a] /= tl;
            for (int a = 0; a < 3; ++a) u[a] = d[a] / len;
            // the clamped root stands for half a segment
            for (int a = 0; a < 3; ++a) e += 0.5 * (i == 1u ? 2.0 * k : k) * (d[a] - L * t[a]) * (d[a] - L * t[a]);
            const double c = t[0] * u[0] + t[1] * u[1] + t[2] * u[2];
            const double v[3] = {t[1] * u[2] - t[2] * u[1], t[2] * u[0] - t[0] * u[2], t[0] * u[1] - t[1] * u[0]};
            const double K[3][3] = {{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}};
            double R[3][3], out[3][3];
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) R[a][b] = (a == b ? c : 0.0) + K[a][b] + v[a] * v[b] / (1.0 + c);
            for (int a = 0; a < 3; ++a)
                for (int b = 0; b < 3; ++b) out[a][b] = R[a][0] * M[0][b] + R[a][1] * M[1][b] + R[a][2] * M[2][b];
            std::memcpy(M, out, sizeof M);
        }
        return e;
    };
    double sum[3] = {0.0, 0.0, 0.0}, worst = 0.0;
    for (uint32_t i = n - 1u; i >= 1u; --i) {
        const double mu = (i + 1u < n) ? 1.0 : 0.5;
        const P3 s = start[i];
        const double y[3] = {s.x, s.y, s.z};
        double d[3];
        for (int a = 0; a < 3; ++a) {
            const double keep = x[3u * i + a];
            x[3u * i + a] = keep + 1.0e-7;
            const double up = bending();
            x[3u * i + a] = keep - 1.0e-7;
            const double dn = bending();
            x[3u * i + a] = keep;
            sum[a] += mu * ih2 * (keep - y[a]) + (up - dn) / 2.0e-7;
            d[a] = keep - x[3u * (i - 1u) + a];
        }
        const double len = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        const double along = (sum[0] * d[0] + sum[1] * d[1] + sum[2] * d[2]) / len;
        double across = 0.0;
        for (int a = 0; a < 3; ++a) across += (sum[a] - along * d[a] / len) * (sum[a] - along * d[a] / len);
        worst = std::max(worst, std::sqrt(across) * h * h);
    }
    return worst;
}

std::vector<uint8_t> matrices(const Run& r) {
    std::vector<uint8_t> out;
    tfw::append_bytes(out, r.ob.chain_mats.data(), r.ob.chain_mats.size());
    return out;
}

// A strand draped over a capsule that pushes into it, the root swaying: both solves run.
struct Draped {
    Strand st{14u, 0.7f, curved};
    Draped() {
        add_capsule(st, -0.25f, 0.05f);
    }
    static void drive(Run& r) {
        r.root_x = 0.05f * std::sin(0.11f * static_cast<float>(r.frame));
        r.coll_x = 0.08f;
        r.step();
    }
};

}  // namespace

TEST(a_silk_strand_let_go_swings_through_and_settles) {
    const Swing w = swing(12u, 1u), fine = swing(12u, 8u);
    std::printf("  period %.3f s (fine %.3f), %u crossings, tip %.4f m after 8 s\n", static_cast<double>(w.period),
                static_cast<double>(fine.period), w.crossings, static_cast<double>(w.tip_end));
    CHECK(w.crossings >= 3u);
    CHECK(w.tip_end < 0.01f);  // measured 0.0000 m
    CHECK(fine.period > 0.0f && std::fabs(w.period - fine.period) < 0.05f * fine.period);  // measured 1.312 s, fine 1.302 s
}

TEST(the_node_spacing_does_not_change_the_material) {
    const float s6 = sag(6u), s12 = sag(12u), s48 = sag(48u);
    // The spacing can only be neutral where the segments resolve the bend at the clamped root, whose length is
    // (B / (rho g))^(1/3) = (rate^2 stiffness_length^4 / g)^(1/3): 28 mm at rate 3, under the 100 mm of 6 segments
    // (measured there 1.325 1.312 1.223 s), and 150 mm at rate 37, 1.5 of them.
    const float p6 = swing(6u, 1u, 37.0f).period, p12 = swing(12u, 1u, 37.0f).period, p48 = swing(48u, 1u, 37.0f).period;
    std::printf("  sag %.4f %.4f %.4f m, period %.3f %.3f %.3f s\n", static_cast<double>(s6), static_cast<double>(s12),
                static_cast<double>(s48), static_cast<double>(p6), static_cast<double>(p12), static_cast<double>(p48));
    CHECK(s12 > 0.02f);
    CHECK(std::fabs(s6 - s12) < 0.05f * s12);   // measured 0.1750, 0.1747 m
    CHECK(std::fabs(s48 - s12) < 0.05f * s12);  // measured 0.1728 m
    CHECK(p12 > 0.0f);
    CHECK(std::fabs(p6 - p12) < 0.05f * p12);
    CHECK(std::fabs(p48 - p12) < 0.05f * p12);
}

// A long curved strand as hair models have it: 43 segments of 12 mm in an arc of 60 degrees, the hair preset's values,
// stiffer towards the root.
TEST(a_curved_strand_at_rest_is_still) {
    for (const uint32_t flags : {kMoving, 0u}) {
        Strand st(43u, 0.516f, arc60, flags);
        st.chain().stiffness_rate = 24.0f;
        st.chain().damping_rate = 43.2f;
        st.chain().gravity_scale = 0.55f;
        for (uint32_t i = 1u; i < st.n; ++i) {
            const float mul = 2.5f - 1.5f * static_cast<float>(i - 1u) / static_cast<float>(st.n - 2u);
            st.mb.nodes[0][i].stiffness_mul = mul;
            st.mb.nodes[0][i].damping_mul = mul;
        }
        Run r(st);
        r.steps(600u);  // air damping 2/s halves a swing's speed every 0.7 s
        const float v = r.top_speed();
        std::printf("  flags 0x%x: %.5f m/s after 10 s\n", flags, static_cast<double>(v));
        if (flags != 0u) CHECK(v < 0.0005f);  // measured 0.00000
        else CHECK(v > 0.002f);               // measured 0.0048: the cascade never settles this shape at steps of 1/60 s
    }
}

TEST(energy_does_not_grow_without_contacts) {
    for (Dir dir : {curved, helix}) {
        Strand st(20u, 0.6f, dir);
        st.chain().stiffness_rate = 8.0f;
        st.chain().damping_rate = 0.0f;
        st.chain().air_damping = 0.0f;
        Run r(st);
        r.step();
        // a random shape with exact segment lengths
        uint32_t seed = 12345u;
        P3 at{0.0f, 0.0f, 0.0f};
        r.place([&](uint32_t) {
            float d[3];
            for (float& c : d) {
                seed = seed * 1664525u + 1013904223u;
                c = static_cast<float>(seed >> 16) / 32768.0f - 1.0f;
            }
            d[1] -= 1.0f;
            const float l = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            at = {at.x + st.seg * d[0] / l, at.y + st.seg * d[1] / l, at.z + st.seg * d[2] / l};
            return at;
        });
        const double e0 = energy(r, dir);
        double before = e0, rise = 0.0, low = e0;
        for (uint32_t k = 0u; k < 600u; ++k) {
            r.step();
            const double e = energy(r, dir);
            rise = std::max(rise, e - before);
            low = std::min(low, e);
            before = e;
        }
        std::printf("  energy %.4f -> %.4f (lowest %.4f), largest rise in a step %.6f\n", e0, before, low, rise);
        CHECK(before < e0);
        // Float positions near 0.6 m (3e-8 m of rounding) under the strand's forces and speeds explain about 1e-4 of
        // the 34 it holds; the four Newton rounds leave a little more on the helix (measured 0.000003 curved, 0.000655
        // helix, before the tip's mass was halved).
        CHECK(rise < 0.001);
    }
}

TEST(a_push_at_the_top_does_not_lift_the_tip) {
    Strand st(19u, 0.95f, down);
    st.chain().stiffness_rate = 6.0f;
    add_capsule(st, -0.1f, 0.05f);
    Run r(st);
    r.coll_x = -0.08f;
    r.step();
    for (uint32_t k = 1u; k <= 60u; ++k) {  // from 5 mm clear to 9 mm in
        r.coll_x = -0.060f + 0.014f * static_cast<float>(k) / 60.0f;
        r.step();
    }
    r.steps(420u);
    const P3 pushed = r.pos(2u), tip = r.pos(st.n - 1u);
    std::printf("  node 2 at x %.4f, tip at %.4f %.4f\n", static_cast<double>(pushed.x), static_cast<double>(tip.x),
                static_cast<double>(tip.y));
    CHECK(pushed.x > 0.005f);         // measured 9.0 mm
    CHECK(std::fabs(tip.x) < 0.03f);  // measured 9.2 mm
    CHECK(tip.y < -0.93f);            // measured -0.9496 m
}

TEST(a_strand_on_a_capsule_is_still_and_no_deeper) {
    float worst[2], speed[2];
    for (int on = 0; on < 2; ++on) {
        Strand st(14u, 0.7f, down, on ? kMoving : 0u);
        add_capsule(st, -0.25f, 0.05f);
        Run r(st);
        r.coll_x = 0.04f;  // the capsule reaches across the hanging strand
        r.steps(600u);
        worst[on] = depth(r, 0.04f, -0.25f, 0.05f);
        speed[on] = r.top_speed();
    }
    std::printf("  depth %.2f mm (off %.2f), speed %.5f m/s (off %.5f)\n", static_cast<double>(1000.0f * worst[1]),
                static_cast<double>(1000.0f * worst[0]), static_cast<double>(speed[1]), static_cast<double>(speed[0]));
    CHECK(speed[1] < 0.005f);              // measured 0
    CHECK(worst[1] < worst[0] + 0.0005f);  // measured 0.00 mm, flag off 0.03 mm
}

TEST(a_strand_against_a_sheet_is_still_and_in_front) {
    constexpr uint32_t C = 5u, R = 9u;
    std::vector<float> rest;
    std::vector<uint32_t> nf(C * R, MIYURA_SHEET_NODE_FLAG_PINNED);
    for (uint32_t row = 0u; row < R; ++row)
        for (uint32_t col = 0u; col < C; ++col)
            rest.insert(rest.end(), {0.05f * static_cast<float>(col) - 0.1f, -0.1f * static_cast<float>(row), 0.0f});
    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 1u;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.18f;
    sd.edge_bend_boost = 1.0f;
    sd.thickness = 0.008f;
    sd.max_speed_mps = 30.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nf.data();
    Strand st(10u, 0.5f, down);
    st.chain().flags |= MIYURA_CHAIN_FLAG_SHEET_GUARD | MIYURA_CHAIN_FLAG_GUARD_FACING;
    st.chain().sheet_guard_mask = 1u;
    st.mb.nodes[0][0].rest_local_pos[2] = 0.02f;
    st.mb.desc.gravity_mps2[2] = -3.0f;  // into the sheet
    st.mb.finalize();
    st.mb.desc.sheet_count = 1u;
    st.mb.desc.sheets = &sd;
    Run r(st);
    r.steps(600u);
    float nearest = 1.0f;
    for (uint32_t i = 2u; i < st.n; ++i) nearest = std::min(nearest, r.pos(i).z);
    std::printf("  nearest %.2f mm, speed %.5f m/s\n", static_cast<double>(1000.0f * nearest),
                static_cast<double>(r.top_speed()));
    CHECK(nearest > 0.012f);        // thickness + radius is 13 mm, measured 13.00 mm
    CHECK(r.top_speed() < 0.005f);  // measured 0
}

TEST(a_strand_lying_on_the_ground_is_still) {
    Strand st(20u, 1.0f, curved);
    st.chain().flags |= MIYURA_CHAIN_FLAG_GROUND;
    st.mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
    st.mb.ground.offset = -0.5f;
    Run r(st);
    r.steps(600u);
    const P3 a = r.pos(st.n - 1u);
    r.steps(120u);
    const P3 b = r.pos(st.n - 1u);
    std::printf("  speed %.5f m/s, tip moved %.3f mm in 2 s\n", static_cast<double>(r.top_speed()),
                static_cast<double>(1000.0f * std::sqrt((a.x - b.x) * (a.x - b.x) + (a.z - b.z) * (a.z - b.z))));
    CHECK(r.top_speed() < 0.01f);  // measured 0.0005 m/s
    CHECK(std::fabs(a.x - b.x) < 0.001f && std::fabs(a.z - b.z) < 0.001f);  // measured 0.7 mm in 2 s
}

// A capsule presses the strand from the front into a wall behind it. With 70 mm of travel there is room between the two; from
// 110 mm on the capsule's near side is behind the wall and no place satisfies both: then the wall holds, the node stays in
// front of it, and the strand is still.
TEST(a_strand_between_a_capsule_and_a_sheet_stays_in_front_of_the_sheet) {
    for (const float travel : {0.07f, 0.11f, 0.14f, 0.18f}) {
        for (const float rate : {3.0f, 24.0f}) {
            Strand st(10u, 0.5f, down);
            st.chain().stiffness_rate = rate;
            st.chain().damping_rate = 1.8f * rate;
            for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
            st.mb.nodes[0][0].rest_local_pos[2] = 0.025f;
            st.mb.desc.gravity_mps2[2] = -2.0f;
            add_capsule_slot(st, {-0.2f, -0.25f, 0.15f}, {0.2f, -0.25f, 0.15f}, 0.05f);
            Wall wall(st);
            Run r(st);
            r.root_slots = 2u;
            r.coll_at = {{0.0f, 0.0f, 0.0f}};
            float nearest = 1.0f, deep = 0.0f;
            for (uint32_t f = 0u; f < 240u; ++f) {
                const float z = -std::min(travel, 0.2f / 60.0f * static_cast<float>(f > 30u ? f - 30u : 0u));
                r.coll_at[0].z = z;
                r.step();
                for (uint32_t i = 2u; i < st.n; ++i) nearest = std::min(nearest, r.pos(i).z);
                deep = depth_in(r, {-0.2f, -0.25f, 0.15f + z}, {0.2f, -0.25f, 0.15f + z}, 0.05f);
            }
            std::printf("  travel %.0f mm, rate %.0f: nearest %.2f mm, depth %.2f mm, speed %.5f m/s\n",
                        static_cast<double>(1000.0f * travel), static_cast<double>(rate), static_cast<double>(1000.0f * nearest),
                        static_cast<double>(1000.0f * deep), static_cast<double>(r.top_speed()));
            CHECK(nearest > 0.015f);  // thickness + radius is 18 mm, measured 16.9 or more
            // where there is no room the two pushes trade the node: measured 0.0011 m/s at worst (0.055 when the sheet pushed
            // ten times faster), 0 with room
            CHECK(r.top_speed() < (travel < 0.1f ? 0.001f : 0.005f));
            if (travel < 0.1f) CHECK(deep < 0.0005f);  // measured 0
        }
    }
}

TEST(a_strand_in_a_wedge_of_two_capsules_is_in_neither_and_still) {
    for (const float rate : {3.0f, 24.0f}) {
        Strand st(12u, 0.6f, slope);
        st.chain().stiffness_rate = rate;
        st.chain().damping_rate = 1.8f * rate;
        for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
        st.mb.nodes[0][0].rest_local_pos[0] = -0.1f;
        add_capsule_slot(st, {-0.07f, -0.25f, -0.3f}, {-0.07f, -0.25f, 0.3f}, 0.06f);
        add_capsule_slot(st, {0.07f, -0.25f, -0.3f}, {0.07f, -0.25f, 0.3f}, 0.06f);
        Run r(st);
        r.coll_at = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
        r.steps(600u);
        const float d = std::max(depth_in(r, {-0.07f, -0.25f, -0.3f}, {-0.07f, -0.25f, 0.3f}, 0.06f),
                                 depth_in(r, {0.07f, -0.25f, -0.3f}, {0.07f, -0.25f, 0.3f}, 0.06f));
        std::printf("  rate %.0f: depth %.2f mm, speed %.5f m/s\n", static_cast<double>(rate), static_cast<double>(1000.0f * d),
                    static_cast<double>(r.top_speed()));
        CHECK(d < 0.0005f);             // measured 0.02 mm
        CHECK(r.top_speed() < 0.001f);  // measured 0
    }
}

// Two capsules that overlap, side by side: a strand along them lies in the crease and touches both with every node. The pair
// sways, so each of them pushes the strand towards the other in turn.
TEST(a_strand_in_the_crease_of_two_capsules_is_in_neither) {
    for (const float rate : {3.0f, 12.0f}) {
        for (const float speed : {0.0f, 0.5f, 1.5f}) {
            Strand st(10u, 0.5f, along);
            st.chain().stiffness_rate = rate;
            st.chain().damping_rate = 1.8f * rate;
            for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
            st.mb.nodes[0][0].rest_local_pos[2] = -0.25f;
            const P3 a0{-0.04f, -0.10f, -0.4f}, b0{-0.04f, -0.10f, 0.4f}, a1{0.04f, -0.10f, -0.4f}, b1{0.04f, -0.10f, 0.4f};
            add_capsule_slot(st, a0, b0, 0.06f);
            add_capsule_slot(st, a1, b1, 0.06f);
            Run r(st);
            r.coll_at = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
            r.steps(120u);
            float deep = 0.0f;
            for (uint32_t f = 1u; f <= 240u; ++f) {
                const float x = 0.04f * std::sin(speed / 0.04f * static_cast<float>(f) / 60.0f);  // this fast at most
                r.coll_at[0].x = r.coll_at[1].x = x;
                r.step();
                deep = std::max(deep, depth_in(r, {a0.x + x, a0.y, a0.z}, {b0.x + x, b0.y, b0.z}, 0.06f));
                deep = std::max(deep, depth_in(r, {a1.x + x, a1.y, a1.z}, {b1.x + x, b1.y, b1.z}, 0.06f));
            }
            std::printf("  rate %.0f, %.1f m/s: at most %.2f mm inside, speed %.5f m/s\n", static_cast<double>(rate),
                        static_cast<double>(speed), static_cast<double>(1000.0f * deep), static_cast<double>(r.top_speed()));
            CHECK(deep < 0.002f);
            if (speed == 0.0f) CHECK(r.top_speed() < 0.001f);
        }
    }
}

// A capsule pushes a strand with a bend limit sideways. Bending a little at every joint clears it, so the limit is no reason
// to put a node back inside. `bend` is the largest deflection of a joint over its limit.
struct Pushed {
    float deep, bend, still;  // still: the furthest a node goes in a frame at the end, m
};
Pushed push_limited_strand(float limit, float height, float speed, uint32_t flags) {
    Strand st(10u, 0.5f, down);
    st.chain().stiffness_rate = 6.0f;
    st.chain().damping_rate = 10.0f;
    st.chain().flags |= MIYURA_CHAIN_FLAG_ANGLE_LIMIT | flags;
    st.chain().angle_limit_softness = 0.2f;
    for (uint32_t i = 1u; i < st.n; ++i) {
        MiyuraChainNodeDesc& nd = st.mb.nodes[0][i];
        nd.radius = 0.01f;
        nd.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        nd.cone_limit_pos_x = nd.cone_limit_neg_x = nd.cone_limit_pos_z = nd.cone_limit_neg_z = limit;
    }
    add_capsule_slot(st, {-0.2f, -height, -0.3f}, {-0.2f, -height, 0.3f}, 0.06f);
    Run r(st);
    r.coll_at = {{0.0f, 0.0f, 0.0f}};
    r.steps(10u);
    Pushed out{0.0f, 0.0f, 0.0f};
    std::vector<P3> last(st.n);
    for (uint32_t f = 1u; f <= 420u; ++f) {
        const float x = std::min(0.23f, speed * static_cast<float>(f) / 60.0f);
        r.coll_at[0].x = x;
        r.step();
        out.deep = std::max(out.deep, depth_in(r, {-0.2f + x, -height, -0.3f}, {-0.2f + x, -height, 0.3f}, 0.06f));
        P3 was{0.0f, -1.0f, 0.0f}, from = r.pos(0u);
        for (uint32_t i = 1u; i < st.n; ++i) {
            const P3 p = r.pos(i);
            const P3 d{(p.x - from.x) / st.seg, (p.y - from.y) / st.seg, (p.z - from.z) / st.seg};
            const float c = d.x * was.x + d.y * was.y + d.z * was.z;
            out.bend = std::max(out.bend, std::acos(std::min(1.0f, std::max(-1.0f, c))) - limit);
            was = d;
            from = p;
            const P3 g{p.x - last[i].x, p.y - last[i].y, p.z - last[i].z};
            if (f > 390u) out.still = std::max(out.still, std::sqrt(g.x * g.x + g.y * g.y + g.z * g.z));
            last[i] = p;
        }
    }
    return out;
}

TEST(the_bend_limit_does_not_put_a_node_back_into_a_collider) {
    for (const float limit : {0.25f, 0.4f}) {
        for (const float height : {0.20f, 0.30f}) {
            for (const float speed : {0.3f, 1.0f}) {
                for (const uint32_t flags : {0u, static_cast<uint32_t>(MIYURA_CHAIN_FLAG_CONE_CUSHION)}) {
                    const Pushed p = push_limited_strand(limit, height, speed, flags);
                    std::printf("  limit %.2f, %.0f mm down, %.1f m/s, cushion %d: %.2f mm inside, %.3f rad over the limit, moves %.3f mm a frame at the end\n",
                                static_cast<double>(limit), static_cast<double>(1000.0f * height), static_cast<double>(speed),
                                flags != 0u ? 1 : 0, static_cast<double>(1000.0f * p.deep), static_cast<double>(p.bend),
                                static_cast<double>(1000.0f * p.still));
                    CHECK(p.deep < 0.002f);
                    CHECK(p.bend < 0.02f);
                    CHECK(p.still < 0.00002f);
                }
            }
        }
    }
}

// A long strand with bend limits lies on the ground while its root turns and a foot and a leg sweep through its lower half, all at
// random. Returns the top speed of a node, m/s.
float sweep_limited_strand(uint32_t seed) {
    uint32_t q = seed * 2654435761u + 12345u;
    auto rnd = [&](float a, float b) {
        q = q * 1664525u + 1013904223u;
        return a + (b - a) * static_cast<float>((q >> 8) & 0xffffu) / 65535.0f;
    };
    const float cone = rnd(0.15f, 0.8f), softness = rnd(0.0f, 1.0f), frames = rnd(40.0f, 240.0f);
    const float r_shape = rnd(0.0f, 1.0f), length = rnd(0.6f, 1.3f);
    const uint32_t segments = static_cast<uint32_t>(rnd(12.0f, 30.9f));
    Strand st(segments, length, r_shape > 0.5f ? curved : helix);
    st.chain().stiffness_rate = 24.0f;  // the twintail preset
    st.chain().damping_rate = 43.2f;
    st.chain().gravity_scale = 0.55f;
    st.chain().root_linear_inertia_scale = 0.6f;
    st.chain().root_angular_inertia_scale = 0.85f;
    st.chain().angle_limit_softness = softness;
    st.chain().flags |= MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_GROUND | MIYURA_CHAIN_FLAG_RELATIVE_CONTACT;
    for (uint32_t i = 1u; i < st.n; ++i) {
        MiyuraChainNodeDesc& nd = st.mb.nodes[0][i];
        nd.radius = 0.015f;
        nd.stiffness_mul = nd.damping_mul = 2.5f - 1.5f * static_cast<float>(i) / 20.0f;
        nd.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        nd.cone_limit_pos_x = nd.cone_limit_neg_x = nd.cone_limit_pos_z = nd.cone_limit_neg_z = cone;
    }
    const float ground = rnd(-0.95f, -0.6f), foot = rnd(0.04f, 0.07f), leg = rnd(0.04f, 0.07f);
    st.mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
    st.mb.ground.normal[1] = 1.0f;
    st.mb.ground.offset = ground;
    st.mb.ground.stiffness_scale = 1.0f;
    st.mb.ground.static_friction = 0.6f;
    st.mb.ground.dynamic_friction = 0.42f;
    add_capsule_slot(st, {-0.1f, ground + foot, 0.0f}, {0.1f, ground + foot, 0.0f}, foot);
    const float lean_x = rnd(-0.1f, 0.1f), lean_z = rnd(-0.2f, 0.2f);
    add_capsule_slot(st, {0.0f, ground + 0.05f, 0.0f}, {lean_x, ground + 0.45f, lean_z}, leg);
    const float x0 = rnd(-0.5f, 0.5f), z0 = rnd(-0.5f, 0.5f), x1 = rnd(0.0f, 0.5f), z1 = rnd(-0.3f, 0.3f);
    const float turn = rnd(-2.5f, 2.5f), dx = rnd(-0.1f, 0.1f), dz = rnd(-0.1f, 0.1f);
    Run r(st, 4u);
    r.coll_at = {{x0, 0.0f, z0}, {x0 + dx, 0.0f, z0 + dz}};
    r.steps(120u);
    float top = 0.0f;
    for (uint32_t f = 0u; f < 420u; ++f) {
        const float t = std::min(1.0f, static_cast<float>(f) / frames), e = t * t * (3.0f - 2.0f * t);
        const float x = x0 + (x1 - x0) * e, z = z0 + (z1 - z0) * e;
        r.coll_at[0] = {x, 0.0f, z};
        r.coll_at[1] = {x + dx, 0.0f, z + dz};
        r.root_turn = turn * e;
        r.step();
        top = std::max(top, r.top_speed());
    }
    return top;
}

TEST(a_long_limited_strand_swept_over_the_ground_is_not_flung_off) {
    // The solve with the bend limits did not converge in these, and the strand went off at 6 to 12 m/s, the speed cap.
    // TODO: 93 of 3000 such sweeps still pass 5 m/s, about as many as before the solve knew the limits (85): the solve without
    // them does not always converge either.
    for (const uint32_t seed : {65u, 139u, 184u, 229u, 726u, 950u, 987u, 1049u}) {
        const float v = sweep_limited_strand(seed);
        std::printf("  sweep %u: %.1f m/s at most\n", seed, static_cast<double>(v));
        CHECK(v < 3.0f);
    }
}

TEST(a_node_inside_a_capsule_comes_out_slowly_and_stays) {
    Strand st(10u, 0.5f, down);
    st.chain().stiffness_rate = 0.0f;
    st.chain().stiffness_length = 0.0f;
    st.mb.desc.gravity_mps2[1] = 0.0f;
    for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
    const float c = 0.947418f, sn = 0.32f;  // the strand is put at this angle; its tip is then 30 mm inside the capsule
    const P3 a{0.2f, -0.5f * c, -0.3f}, b{0.2f, -0.5f * c, 0.3f};
    add_capsule_slot(st, a, b, 0.06f);
    Run r(st);
    r.coll_at = {{0.0f, 0.0f, 0.0f}};
    r.step();
    r.place([&](uint32_t i) {
        const float l = st.seg * static_cast<float>(i);
        return P3{sn * l, -c * l, 0.0f};
    });
    P3 was{sn * 0.5f, -c * 0.5f, 0.0f};
    float fastest = 0.0f;
    for (uint32_t f = 0u; f < 40u; ++f) {
        r.step();
        const P3 p = r.pos(st.n - 1u);
        fastest = std::max(fastest, 60.0f * std::sqrt((p.x - was.x) * (p.x - was.x) + (p.y - was.y) * (p.y - was.y)));
        was = p;
    }
    const float left = depth_in(r, a, b, 0.06f);
    std::printf("  tip at most %.3f m/s, %.2f mm inside and %.5f m/s after 40 frames\n", static_cast<double>(fastest),
                static_cast<double>(1000.0f * left), static_cast<double>(r.top_speed()));
    CHECK(fastest < 0.55f);        // 0.5 m/s, measured 0.514
    CHECK(left < 0.0005f);         // measured 0
    CHECK(r.top_speed() < 0.02f);  // coming out leaves no speed: measured 0.010
}

// The same for a guarding sheet, ten times slower: in the folds of a skirt every push is one towards the next fold.
TEST(a_strand_close_to_a_sheet_is_not_flung_off_it) {
    Strand st(10u, 0.5f, down);
    st.chain().stiffness_rate = 0.0f;
    st.chain().stiffness_length = 0.0f;
    st.mb.desc.gravity_mps2[1] = 0.0f;
    for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
    st.mb.nodes[0][0].rest_local_pos[2] = 0.02f;
    Wall wall(st);
    Run r(st);
    r.root_slots = 2u;
    r.step();
    r.place([&](uint32_t i) { return P3{0.0f, -st.seg * static_cast<float>(i), i < 5u ? 0.02f : 0.002f}; });
    float at10 = 0.0f, fastest = 0.0f, was = 0.002f;
    for (uint32_t f = 1u; f <= 60u; ++f) {
        r.step();
        const float z = r.pos(st.n - 1u).z;
        fastest = std::max(fastest, 60.0f * (z - was));
        was = z;
        if (f == 10u) at10 = z;
    }
    std::printf("  tip at %.2f mm after 10 frames, %.2f after 60, at most %.3f m/s\n", static_cast<double>(1000.0f * at10),
                static_cast<double>(1000.0f * was), static_cast<double>(fastest));
    CHECK(at10 < 0.013f);
    CHECK(fastest < 0.08f);
    CHECK(was > 0.0175f);  // thickness + radius is 18 mm
}

TEST(a_sweeping_capsule_does_not_sink_into_the_strand) {
    for (const uint32_t rel : {0u, kMoving, kMoving | static_cast<uint32_t>(MIYURA_CHAIN_FLAG_RELATIVE_CONTACT)}) {
        for (const float speed : {1.0f, 4.0f, 8.0f}) {
            Strand st(10u, 0.5f, down, rel);
            for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
            add_capsule_slot(st, {-0.2f, -0.3f, -0.3f}, {-0.2f, -0.3f, 0.3f}, 0.04f);
            Run r(st);
            r.coll_at = {{0.0f, 0.0f, 0.0f}};
            r.steps(2u);
            const uint32_t frames = static_cast<uint32_t>(0.4f * 60.0f / speed + 0.5f);
            float deep = 0.0f;
            for (uint32_t f = 1u; f <= frames; ++f) {
                const float dx = speed * static_cast<float>(f) / 60.0f;
                r.coll_at[0].x = dx;
                r.step();
                deep = std::max(deep, depth_in(r, {-0.2f + dx, -0.3f, -0.3f}, {-0.2f + dx, -0.3f, 0.3f}, 0.04f));
            }
            std::printf("  flags 0x%x, %.0f m/s: at most %.2f mm inside\n", rel, static_cast<double>(speed),
                        static_cast<double>(1000.0f * deep));
            // Measured, mm, at 1 / 4 / 8 m/s: flag off 13 / 22 / 13, flag 0.04 / 16 / 17, with RELATIVE_CONTACT 0.05 / 9 / 31.
            // At 8 m/s the capsule goes 133 mm a step, three times its radius, among nodes 50 mm apart.
            if (rel != 0u) CHECK(deep < (speed < 2.0f ? 0.001f : speed < 5.0f ? 0.02f : 0.04f));
        }
    }
}

// 28 mm a frame past a strand 18 mm in front, 38 mm past its root in the end (node 2 hangs 100 mm below, so it can get in
// front): the strand must not be left on the other side.
TEST(a_sheet_that_sweeps_past_the_strand_in_one_step_keeps_it_on_its_side) {
    Strand st(10u, 0.5f, down);
    Wall wall(st);
    Run r(st);
    r.root_slots = 2u;
    r.sheet_z = -0.018f;
    r.steps(5u);
    float nearest = 1.0f;
    for (uint32_t f = 1u; f <= 30u; ++f) {
        r.sheet_z = -0.018f + 0.028f * static_cast<float>(std::min(f, 2u));
        r.step();
        for (uint32_t i = 2u; i < st.n; ++i) nearest = std::min(nearest, r.pos(i).z - r.sheet_z);
    }
    std::printf("  nearest %.2f mm in front of the sheet\n", static_cast<double>(1000.0f * nearest));
    CHECK(nearest > 0.012f);  // measured 13.00: thickness + radius
}

// A first capsule jumps 50 mm into the strand near its root; the strand held there swings a lower node into a second capsule
// that the free strand does not touch. The same step must find it.
TEST(a_node_swung_into_a_second_collider_is_held_in_the_same_step) {
    Strand st(10u, 0.5f, down);
    st.chain().stiffness_rate = 24.0f;
    st.chain().damping_rate = 43.2f;
    for (MiyuraChainNodeDesc& nd : st.mb.nodes[0]) nd.radius = 0.01f;
    add_capsule_slot(st, {-0.04f, -0.15f, -0.3f}, {-0.04f, -0.15f, 0.3f}, 0.02f);
    const P3 a{0.035f, -0.25f, -0.3f}, b{0.035f, -0.25f, 0.3f};
    add_capsule_slot(st, a, b, 0.02f);
    Run r(st);
    r.coll_at = {{0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};
    r.steps(30u);
    r.coll_at[0].x = 0.05f;
    r.step();
    const float deep = depth_in(r, a, b, 0.02f);
    std::printf("  node 3 pushed to %.1f mm, %.2f mm inside the second capsule\n",
                static_cast<double>(1000.0f * r.pos(3u).x), static_cast<double>(1000.0f * deep));
    CHECK(r.pos(3u).x > 0.02f);  // the first capsule does push: measured 39.9 mm
    CHECK(deep < 0.0005f);       // measured 0
}

// The root of a twisted strand turns 0.5 rad in one step and moves 48 mm: the solve must end at the implicit step. What is
// left (measured, mm, summed over the strand) is the length the penalty gives and the float output; each case has a part of
// the solve without which it is far worse.
TEST(the_solve_converges_after_a_hard_step) {
    struct Case {
        uint32_t segments;
        float rate;
        double bound;
    };
    const Case cases[] = {{20u, 2.0f, 5.0e-3},     // 3.1; 43 without the tension term of the matrix
                          {43u, 8.0f, 15.0e-3},    // 12.3; 18.3 without the twist term of the gradient
                          {43u, 24.0f, 60.0e-3}};  // 28; 2023 with full steps only
    for (const Case& c : cases) {
        constexpr float kTurn = 0.5f;
        Strand st(c.segments, 0.516f, helix);
        st.chain().stiffness_rate = c.rate;
        st.chain().damping_rate = 0.0f;
        st.chain().air_damping = 0.0f;
        st.mb.desc.gravity_mps2[1] = 0.0f;
        st.mb.nodes[0][0].rest_local_pos[0] = 0.1f;
        Run r(st);
        r.steps(2u);
        std::vector<P3> start;
        for (uint32_t i = 0u; i < st.n; ++i) start.push_back(r.pos(i));
        r.root_turn = kTurn;
        r.step();
        const double res = step_residual(r, helix, start, mat_rot_y(static_cast<double>(kTurn), 0.0f, 0.0f, 0.0f));
        std::printf("  %u segments, rate %.0f: residual %.3f mm\n", c.segments, static_cast<double>(c.rate), 1000.0 * res);
        CHECK(res < c.bound);
    }
}

TEST(hard_cases_stay_finite_with_exact_lengths) {
    {  // a pinned node inside the strand
        Strand st(12u, 0.6f, curved);
        st.mb.nodes[0][5].flags |= MIYURA_NODE_FLAG_PINNED;
        Run r(st);
        for (uint32_t k = 0u; k < 120u; ++k) {
            r.root_x = 0.1f * std::sin(0.2f * static_cast<float>(k));
            r.step();
            CHECK(r.finite_and_exact());
        }
    }
    for (const uint32_t segments : {1u, 63u}) {  // no stiffness: a rope
        Strand st(segments, 0.63f, curved);
        st.chain().stiffness_rate = 0.0f;
        st.chain().stiffness_length = 0.0f;
        Run r(st);
        for (uint32_t k = 0u; k < 120u; ++k) {
            r.root_x = k < 60u ? 0.0f : 0.2f;
            r.step();
        }
        CHECK(r.finite_and_exact());
    }
    {  // folded back on itself
        Strand st(16u, 0.64f, down);
        Run r(st);
        r.step();
        r.place([&](uint32_t i) { return P3{0.0f, (i & 1u) ? -st.seg : 0.0f, 0.0f}; });
        for (uint32_t k = 0u; k < 120u; ++k) {
            r.step();
            CHECK(r.finite_and_exact());
        }
    }
    {  // 0.1 mm segments among long ones
        Strand st(10u, 0.5f, curved);
        for (uint32_t i : {1u, 4u, 5u, 10u}) {
            MiyuraChainNodeDesc& nd = st.mb.nodes[0][i];
            const float f = 1.0e-4f / nd.bone_length;
            for (float& c : nd.rest_local_pos) c *= f;
            nd.bone_length = 1.0e-4f;
        }
        Run r(st);
        for (uint32_t k = 0u; k < 120u; ++k) {
            r.root_x = 0.05f * std::sin(0.3f * static_cast<float>(k));
            r.step();
            CHECK(r.finite_and_exact());
        }
    }
    {  // root jumps
        Strand st(20u, 0.6f, helix);
        Run r(st);
        for (uint32_t k = 0u; k < 90u; ++k) {
            r.root_x = (k / 15u) & 1u ? 10.0f : 0.0f;
            r.step();
        }
        r.steps(60u);
        CHECK(r.finite_and_exact());
    }
}

TEST(a_snapshot_and_a_second_run_give_the_same_bits) {
    Draped a, b;
    Run ra(a.st), rb(b.st);
    for (int k = 0; k < 90; ++k) Draped::drive(ra);
    size_t bytes = 0u;
    CHECK_EQ(miyura_snapshot_size(ra.inst, &bytes), MIYURA_OK);
    std::vector<uint8_t> snap(bytes);
    CHECK_EQ(miyura_snapshot_save(ra.inst, snap.data(), snap.size(), &bytes), MIYURA_OK);
    for (int k = 0; k < 90; ++k) Draped::drive(rb);
    CHECK(matrices(ra) == matrices(rb));
    for (int k = 0; k < 90; ++k) Draped::drive(ra);
    CHECK_EQ(miyura_snapshot_load(rb.inst, snap.data(), snap.size()), MIYURA_OK);
    rb.frame = 90u;
    for (int k = 0; k < 90; ++k) Draped::drive(rb);
    CHECK(matrices(ra) == matrices(rb));
}

TEST(the_phase_order_gives_the_same_bits) {
    Draped a, b;
    Run plain(a.st), phased(b.st, 1u, {miyura::xtest::kRec});  // the recorder hooks BX1 and BX2 and changes nothing
    for (int k = 0; k < 180; ++k) {
        Draped::drive(plain);
        Draped::drive(phased);
    }
    CHECK(matrices(plain) == matrices(phased));
}

TEST(the_strand_fields_are_checked) {
    const float nan = tfw::ffrom(0x7fc00000u);
    struct Bad {
        float length, air;
        bool flag;
        MiyuraStatus status;
        size_t field;
    };
    const size_t len = offsetof(MiyuraChainDesc, stiffness_length), air = offsetof(MiyuraChainDesc, air_damping);
    const Bad bad[] = {{nan, 2.0f, true, MIYURA_ERR_NON_FINITE_INPUT, len},
                       {0.07f, nan, true, MIYURA_ERR_NON_FINITE_INPUT, air},
                       {0.0f, 2.0f, true, MIYURA_ERR_VALIDATION_FAILED, len},
                       {-0.1f, 2.0f, true, MIYURA_ERR_VALIDATION_FAILED, len},
                       {0.07f, -1.0f, true, MIYURA_ERR_VALIDATION_FAILED, air},
                       {0.07f, 0.0f, false, MIYURA_ERR_VALIDATION_FAILED, len},
                       {0.0f, 2.0f, false, MIYURA_ERR_VALIDATION_FAILED, air}};
    for (const Bad& b : bad) {
        Strand st(3u, 0.15f, down, b.flag ? kMoving : 0u);
        st.chain().stiffness_length = b.length;
        st.chain().air_damping = b.air;
        st.mb.finalize();
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.model = &st.mb.desc;
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create_ex(&ci, &inst, &e), b.status);
        CHECK_EQ(e.field_offset, static_cast<uint32_t>(b.field));
        miyura_destroy(inst);
    }
}

TEST(the_strand_fields_are_parameters) {
    Strand st(3u, 0.15f, down);
    auto digests = [&]() {
        st.mb.finalize();
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.model = &st.mb.desc;
        MiyuraDigestSet d{};
        d.struct_size = sizeof d;
        CHECK_EQ(miyura_compute_digests(&ci, &d, nullptr), MIYURA_OK);
        return d;
    };
    const MiyuraDigestSet a = digests();
    st.chain().stiffness_length = 0.1f;
    const MiyuraDigestSet b = digests();
    st.chain().air_damping = 3.0f;
    const MiyuraDigestSet c = digests();
    CHECK(std::memcmp(a.params, b.params, sizeof a.params) != 0);
    CHECK(std::memcmp(b.params, c.params, sizeof b.params) != 0);
    CHECK(std::memcmp(a.topology, c.topology, sizeof a.topology) == 0);
    CHECK(std::memcmp(a.config, c.config, sizeof a.config) == 0);
}

// Without the flag the two fields are 0 (checked above) and stay out of the digest; the golden digests pin that.

TFW_MAIN()
