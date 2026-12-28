// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

constexpr int kCols = 8, kRows = 8;
constexpr float kBone = 0.04f, kWaist = 0.17f, kTop = 0.92f;
constexpr float kThickness = 0.008f;        // the skirt preset's
constexpr int kFrontBones = 6, kBackBones = 5;  // neither the ring's count: no sheet of their own

void add_vertex(hs::Rig& r, const float p[3], int a, int b) {
    for (int k = 0; k < 3; ++k) r.skin_pos.push_back(p[k]);
    for (int bone : {a, b}) {
        r.skin_bone.push_back(static_cast<uint32_t>(bone));
        r.skin_w.push_back(0.5f);
    }
    r.skin_off.push_back(static_cast<uint32_t>(r.skin_bone.size()));
}

// A strip from the waist down along the middle of the face at angle `phi`, d0 from the cloth at its root and d1 at its end
// (negative: inside the ring), in a ring flaring `outward` (horizontal per vertical).
void add_strip(hs::Human& hu, const std::string& name, float outward, float phi, int bones, float d0, float d1) {
    const float len = std::sqrt(1.0f + outward * outward), mid = std::cos(3.14159265f / kCols);
    const float k = outward * mid;  // the face's slope in its meridian plane
    const float m = std::sqrt(1.0f + k * k);
    auto at = [&](float s, float d, float out[3]) {  // s: length along the columns
        const float radial = (kWaist + s * outward / len) * mid + d / m;
        out[0] = radial * std::cos(phi);
        out[1] = kTop - s / len + d * k / m;
        out[2] = radial * std::sin(phi);
    };
    float a[3], b[3];
    at(0.0f, d0, a);
    at(0.045f * static_cast<float>(bones), d1, b);
    const float v[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const float all = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
    const float dir[3] = {v[0] / all, v[1] / all, v[2] / all};
    hs::add_chain(hu.rig, name, hu.hips, a, dir, all / static_cast<float>(bones), bones);
}

// A ring skirt of 8 columns joined by the skin, a strip on its front and one inside its back.
hs::Human make(float outward) {
    hs::HumanOptions ho;
    ho.skirt = ho.twintail = ho.ribbons = false;
    hs::Human hu = hs::make_human(ho);
    std::vector<std::vector<int>> col;
    const float len = std::sqrt(1.0f + outward * outward);
    for (int c = 0; c < kCols; ++c) {
        const float a = 6.2831853f * static_cast<float>(c) / static_cast<float>(kCols);
        const float root[3] = {kWaist * std::cos(a), kTop, kWaist * std::sin(a)};
        const float dir[3] = {outward * std::cos(a) / len, -1.0f / len, outward * std::sin(a) / len};
        col.push_back(hs::add_chain(hu.rig, "skirt_" + std::to_string(c), hu.hips, root, dir, kBone, kRows));
    }
    for (int c = 0; c < kCols; ++c) {
        const std::vector<int>& a = col[static_cast<size_t>(c)];
        const std::vector<int>& b = col[static_cast<size_t>((c + 1) % kCols)];
        for (int v = 0; v < 4; ++v) {
            const int ba = a[static_cast<size_t>(kRows - 1 - v)], bb = b[static_cast<size_t>(kRows - 1 - v)];
            const float t = static_cast<float>(v + 1) / 5.0f;
            float p[3];
            for (size_t e = 0; e < 3; ++e) {
                const float from = hu.rig.head[3u * static_cast<size_t>(ba) + e];
                p[e] = from + t * (hu.rig.head[3u * static_cast<size_t>(bb) + e] - from);
            }
            add_vertex(hu.rig, p, ba, bb);
        }
    }
    const float step = 6.2831853f / static_cast<float>(kCols);
    add_strip(hu, "skirt_flap", outward, 1.5f * step, kFrontBones, 0.010f, 0.020f);
    add_strip(hu, "skirt_lining", outward, 2.5f * step, kBackBones, -0.015f, -0.015f);
    return hu;
}

struct Strip {
    uint32_t chain = 0;  // discovered index
    int32_t core = -1;
};

Strip strip_of(hs::Harness& h, const std::string& name) {
    Strip s;
    const int root = h.human.rig.find(name + "_00");
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    for (uint32_t c = 0; c < n; ++c) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
        if (static_cast<int>(ci.root_bone) != root) continue;
        CHECK_EQ(ci.skip_reason, MIYURA_RIG_SKIP_SHEET_MISMATCH);  // the skirt preset, and no sheet: a strip
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c, &bi), MIYURA_RIG_OK);
        s.chain = c;
        s.core = bi.core_chain_index;
    }
    CHECK(s.core >= 0);
    return s;
}

const BuiltModel& model(const hs::Harness& h) { return h.ctx->c.model; }
bool guarded(const hs::Harness& h, const Strip& s) {
    return (model(h).core_chains[static_cast<size_t>(s.core)].flags & MIYURA_CHAIN_FLAG_SHEET_GUARD) != 0u;
}
const std::vector<MiyuraChainNodeDesc>& nodes(const hs::Harness& h, const Strip& s) {
    return model(h).core_nodes[static_cast<size_t>(s.core)];
}

void as_v2(hs::Harness& h, uint32_t flags) {
    h.ctx->c.ov.only_declared = true;  // what loading a v2 asset sets (the chains are already discovered)
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = flags;
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
}

struct P {
    double x, y, z;
};
P operator-(P a, P b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
P operator+(P a, P b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
P operator*(double s, P a) { return {s * a.x, s * a.y, s * a.z}; }
double dot(P a, P b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

// Closest point of triangle abc to p (p's foot on the plane if inside, else on the nearest edge).
P closest(P p, P a, P b, P c) {
    const P ab = b - a, ac = c - a;
    const P n{ab.y * ac.z - ab.z * ac.y, ab.z * ac.x - ab.x * ac.z, ab.x * ac.y - ab.y * ac.x};
    const double nn = dot(n, n);
    if (nn > 1e-18) {
        const P q = p - (dot(p - a, n) / nn) * n;
        const P aq = q - a;
        const double d00 = dot(ab, ab), d01 = dot(ab, ac), d11 = dot(ac, ac), d20 = dot(aq, ab), d21 = dot(aq, ac);
        const double den = d00 * d11 - d01 * d01;
        const double v = (d11 * d20 - d01 * d21) / den, w = (d00 * d21 - d01 * d20) / den;
        if (v >= 0.0 && w >= 0.0 && v + w <= 1.0) return q;
    }
    P best = a;
    const P edge[3][2] = {{a, b}, {b, c}, {c, a}};
    for (const auto& e : edge) {
        const P u = e[1] - e[0];
        const double t = std::min(std::max(dot(p - e[0], u) / std::max(dot(u, u), 1e-18), 0.0), 1.0);
        const P q = e[0] + t * u;
        if (dot(p - q, p - q) < dot(p - best, p - best)) best = q;
    }
    return best;
}

// Signed distance of p from the ring's current surface, outward positive (away from the vertical axis).
double outside(const std::vector<MiyuraSheetDebugParticle>& cloth, P p) {
    uint32_t cols = 0, rows = 0;
    for (const MiyuraSheetDebugParticle& c : cloth) {
        cols = std::max<uint32_t>(cols, c.grid_col + 1u);
        rows = std::max<uint32_t>(rows, c.grid_row + 1u);
    }
    std::vector<P> grid(static_cast<size_t>(cols) * rows, P{0.0, 0.0, 0.0});
    for (const MiyuraSheetDebugParticle& c : cloth)
        grid[c.grid_row * cols + c.grid_col] = {c.pos[0], c.pos[1], c.pos[2]};
    double best = 1e30, sign = 1.0;
    for (uint32_t r = 0; r + 1 < rows; ++r)
        for (uint32_t c = 0; c < cols; ++c) {
            const P a = grid[r * cols + c], b = grid[r * cols + (c + 1) % cols];
            const P d = grid[(r + 1) * cols + c], e = grid[(r + 1) * cols + (c + 1) % cols];
            const P tri[2][3] = {{a, b, d}, {b, e, d}};
            for (const auto& t : tri) {
                const P q = closest(p, t[0], t[1], t[2]), dq = p - q;
                if (dot(dq, dq) >= best) continue;
                const P u = t[1] - t[0], v = t[2] - t[0];
                P n{u.y * v.z - u.z * v.y, u.z * v.x - u.x * v.z, u.x * v.y - u.y * v.x};
                if (n.x * q.x + n.z * q.z < 0.0) n = -1.0 * n;
                best = dot(dq, dq);
                sign = dot(dq, n) < 0.0 ? -1.0 : 1.0;
            }
        }
    return sign * std::sqrt(best);
}

}  // namespace

TEST(a_strip_on_the_skirt_is_guarded_and_keeps_its_distance) {
    hs::Harness h, bare;
    CHECK(h.build(make(0.8f)));
    CHECK(bare.build(make(0.8f), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS));  // the radii without any sheet
    CHECK_EQ(model(h).core_sheets.size(), 1u);
    CHECK_EQ(model(h).core_sheets[0].topology_kind, MIYURA_SHEET_TOPO_CLOSED_RING);
    const Strip front = strip_of(h, "skirt_flap"), back = strip_of(h, "skirt_lining");
    const Strip front0 = strip_of(bare, "skirt_flap"), back0 = strip_of(bare, "skirt_lining");
    if (front.core < 0 || back.core < 0 || front0.core < 0 || back0.core < 0) return;
    CHECK(guarded(h, front));
    CHECK_EQ(model(h).core_chains[static_cast<size_t>(front.core)].sheet_guard_mask, 1u);
    CHECK_EQ(nodes(h, front).size(), static_cast<size_t>(kFrontBones + 1));
    bool nearer = false;
    for (size_t i = 1; i < nodes(h, front).size(); ++i) {
        const float drawn = 0.010f + 0.010f * static_cast<float>(i) / static_cast<float>(kFrontBones);
        const MiyuraChainNodeDesc& nd = nodes(h, front)[i];
        const float preset = nodes(bare, front0)[i].radius;
        CHECK_EQ(nd.radius, preset);  // what keeps the strip off the body and the ground is not the guard's to change
        const float want = std::max(0.0f, drawn - kThickness);
        if (want < preset) {
            CHECK((nd.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) != 0u);
            CHECK(std::fabs(nd.guard_radius - want) < 2.0e-4f);
            nearer = true;
        } else {
            CHECK((nd.flags & MIYURA_NODE_FLAG_GUARD_RADIUS) == 0u && nd.guard_radius == 0.0f);
        }
    }
    CHECK(nearer);
    CHECK(!guarded(h, back));
    CHECK_EQ(nodes(h, back).size(), nodes(bare, back0).size());
    for (size_t i = 0; i < nodes(h, back).size() && i < nodes(bare, back0).size(); ++i)
        CHECK_EQ(nodes(h, back)[i].radius, nodes(bare, back0)[i].radius);
}

// 4 s standing. Without the guard gravity turns the strip down, into the flared skirt: 77 mm behind the cloth.
TEST(a_guarded_strip_stays_on_the_skirt_and_settles) {
    hs::Harness h;
    CHECK(h.build(make(0.8f)));
    CHECK(h.make_session());
    const Strip front = strip_of(h, "skirt_flap");
    if (h.sess == nullptr || front.core < 0) return;
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    const std::vector<float> in = h.human.rig.pose();
    float xyz[3 * 16] = {}, was[3 * 16] = {};
    uint32_t n = 0;
    double moved = 0.0;
    for (int f = 0; f < 240; ++f) {
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, front.chain, xyz, 16u, &n), MIYURA_RIG_OK);
        for (uint32_t i = 0; i < n; ++i) {
            if (f >= 180) moved = std::max(moved, static_cast<double>(std::hypot(
                                      std::hypot(xyz[3u * i] - was[3u * i], xyz[3u * i + 1u] - was[3u * i + 1u]),
                                      xyz[3u * i + 2u] - was[3u * i + 2u])));
            for (uint32_t e = 0; e < 3u; ++e) was[3u * i + e] = xyz[3u * i + e];
        }
    }
    uint32_t np = 0, ne = 0;
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(h.sess, 0u, nullptr, 0u, &np, nullptr, 0u, &ne), MIYURA_RIG_OK);
    std::vector<MiyuraSheetDebugParticle> cloth(np);
    for (MiyuraSheetDebugParticle& c : cloth) c.struct_size = sizeof c;
    CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(h.sess, 0u, cloth.data(), np, &np, nullptr, 0u, &ne), MIYURA_RIG_OK);
    double behind = 1.0e9;
    for (uint32_t i = 1; i < n; ++i)
        behind = std::min(behind, outside(cloth, {xyz[3u * i], xyz[3u * i + 1u], xyz[3u * i + 2u]}));
    std::printf("  nearest node %.2f mm outside the cloth, at most %.3f mm a frame in the last second\n", 1000.0 * behind,
                1000.0 * moved);
    CHECK(behind > 0.005);  // measured 11.7 mm outside; drawn 10 to 20 mm outside
    CHECK(moved < 1.0e-5);  // measured 0
}

// A straight ring is a sheet in a v2 asset too; its strips are left as they were.
TEST(a_v2_asset_does_not_guard_its_strips) {
    hs::Harness h, now, bare;
    CHECK(h.build(make(0.0f)));
    CHECK(now.build(make(0.0f)));
    CHECK(bare.build(make(0.0f)));
    as_v2(h, 0u);
    as_v2(bare, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS);
    CHECK_EQ(model(h).core_sheets.size(), 1u);
    const Strip front = strip_of(h, "skirt_flap"), front0 = strip_of(bare, "skirt_flap"), current = strip_of(now, "skirt_flap");
    if (front.core < 0 || front0.core < 0 || current.core < 0) return;
    CHECK(guarded(now, current));  // the same strip in a current build
    CHECK(!guarded(h, front));
    CHECK_EQ(nodes(h, front).size(), nodes(bare, front0).size());
    for (size_t i = 0; i < nodes(h, front).size() && i < nodes(bare, front0).size(); ++i)
        CHECK_EQ(nodes(h, front)[i].radius, nodes(bare, front0)[i].radius);
}

TFW_MAIN()
