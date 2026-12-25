// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

enum Kind { kDirect, kPlainBetween, kThreeLevels, kSheet, kSplitSheet, kNoBranch };

const float kDown[3] = {0.0f, -1.0f, 0.0f};

// Long back hair (10 bones of 0.08 from y 1.68) with something hanging on one of its bones.
hs::Human branched(Kind kind) {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    o.skirt = false;
    o.long_hair = true;
    hs::Human hu = hs::make_human(o);
    hs::Rig& r = hu.rig;
    const int at = hu.long_hair[3];
    const float y = 1.68f - 4.0f * 0.08f;  // the far end of that bone
    const float root[3] = {0.06f, y, -0.09f};
    if (kind == kDirect) hs::add_chain(r, "side_hair", at, root, kDown, 0.07f, 4);
    if (kind == kPlainBetween) {  // a zero-length offset bone goes to the anchor and is not simulated
        const float tail[3] = {root[0], root[1] - 0.001f, root[2]};
        const int plain = r.add("side_offset", at, root, tail);
        hs::add_chain(r, "side_hair", plain, root, kDown, 0.07f, 4);
    }
    if (kind == kThreeLevels) {
        const std::vector<int> a = hs::add_chain(r, "side_hair", at, root, kDown, 0.07f, 4);
        const float second[3] = {0.11f, y - 0.14f, -0.09f};
        hs::add_chain(r, "tip_hair", a[1], second, kDown, 0.06f, 2);
    }
    if (kind == kSheet || kind == kSplitSheet) {  // split: two of the five columns hang on the next bone of the hair
        for (int c = 0; c < 5; ++c) {
            const float top[3] = {-0.16f + 0.08f * static_cast<float>(c), 1.68f - 3.0f * 0.08f, -0.22f};
            const int on = kind == kSplitSheet && c > 2 ? hu.long_hair[3] : hu.long_hair[2];
            hs::add_chain(r, "cape_" + std::to_string(c), on, top, kDown, 0.07f, 4);
        }
    }
    return hu;
}

// The whole body: pitch about X and yaw about Y at the hips, then a shift. Row-major.
M4 body(double pitch, double yaw = 0.0, double shift_x = 0.0) {
    const double cp = std::cos(pitch), sp = std::sin(pitch), cy = std::cos(yaw), sy = std::sin(yaw);
    M4 rx, ry, down, up;
    rx.m[5] = cp; rx.m[6] = -sp; rx.m[9] = sp; rx.m[10] = cp;
    ry.m[0] = cy; ry.m[2] = sy; ry.m[8] = -sy; ry.m[10] = cy;
    down.m[7] = -0.95;
    up.m[7] = 0.95;
    up.m[3] = shift_x;
    return m4_mul(up, m4_mul(ry, m4_mul(rx, down)));
}

// Bends over in one second and stays.
M4 bend(int frame, double angle = 0.7) {
    const double u = frame < 60 ? static_cast<double>(frame) / 60.0 : 1.0;
    return body(angle * u * u * (3.0 - 2.0 * u));
}

double dist(const V3& a, const V3& b) { return len3(a - b); }

struct Run {
    hs::Harness h;
    std::vector<MiyuraRigOutputBone> out;
    std::vector<int> row;  // per bone: output row, -1
    std::vector<float> in, q, p;
    std::vector<M4> shown;
    uint64_t frame = 0;
    uint32_t warmup = 0u;
    double turn = 0.0;  // the host turns the plain bone side_offset by this much, and all below it

    void start(const hs::Human& hu) {
        CHECK(h.build(hu));
        CHECK(h.make_session());
        out.resize(h.output_count());
        size_t n = 0;
        CHECK_EQ(miyura_rig_session_get_output_bones(h.sess, out.data(), out.size(), &n), MIYURA_RIG_OK);
        row.assign(h.human.rig.names.size(), -1);
        for (size_t i = 0; i < out.size(); ++i) row[out[i].bone] = static_cast<int>(i);
        q.assign(out.size() * 4u, 0.0f);
        p.assign(out.size() * 3u, 0.0f);
    }
    std::vector<float> pose(const M4& t) const {
        std::vector<float> v = h.human.rig.pose();
        const int plain = turn != 0.0 ? bone("side_offset") : -1;
        const M4 at = plain < 0 ? M4() : m4_from_f(&v[static_cast<size_t>(plain) * 16u]);
        M4 spin;
        spin.m[5] = spin.m[10] = std::cos(turn);
        spin.m[9] = std::sin(turn);
        spin.m[6] = -spin.m[9];
        const M4 turned = m4_mul(m4_mul(at, spin), m4_rigid_inv(at));
        for (size_t b = 0; b * 16u < v.size(); ++b) {
            int up = static_cast<int>(b);
            while (up >= 0 && up != plain) up = h.human.rig.parent[static_cast<size_t>(up)];
            const M4 rest = m4_from_f(&v[b * 16u]);
            const M4 w = m4_mul(t, up >= 0 ? m4_mul(turned, rest) : rest);
            for (int e = 0; e < 16; ++e) v[b * 16u + static_cast<size_t>(e)] = static_cast<float>(w.m[e]);
        }
        return v;
    }
    MiyuraRigStepOptions options(uint32_t flags = 0u) {
        MiyuraRigStepOptions o{};
        o.struct_size = sizeof o;
        o.flags = flags;
        o.dt_seconds = 1.0f / 60.0f;
        o.override_linear_inertia_scale = 1.0f;
        o.frame_index = frame;
        o.warmup_steps_override = warmup;
        o.sim_time_seconds = static_cast<double>(frame) / 60.0;
        return o;
    }
    void step(const M4& t, uint32_t flags = 0u) {
        in = pose(t);
        const MiyuraRigStepOptions o = options(flags);
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &o, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
        ++frame;
        show();
    }
    void run(int frames, double angle = 0.7) {
        for (int i = 0; i < frames; ++i) step(bend(static_cast<int>(frame), angle));
    }
    void show() {
        const std::vector<int32_t>& par = h.human.rig.parent;
        shown.assign(par.size(), M4());
        for (size_t b = 0; b < par.size(); ++b) {  // parents first
            const M4 world = m4_from_f(&in[b * 16u]);
            if (par[b] < 0) {
                shown[b] = world;
                continue;
            }
            const size_t up = static_cast<size_t>(par[b]);
            M4 local = m4_mul(m4_rigid_inv(m4_from_f(&in[up * 16u])), world);
            const int i = row[b];
            if (i >= 0) {
                const float* v = &q[static_cast<size_t>(i) * 4u];  // wxyz
                const double w = v[0], x = v[1], y = v[2], z = v[3];
                local.m[0] = 1 - 2 * (y * y + z * z); local.m[1] = 2 * (x * y - w * z); local.m[2] = 2 * (x * z + w * y);
                local.m[4] = 2 * (x * y + w * z); local.m[5] = 1 - 2 * (x * x + z * z); local.m[6] = 2 * (y * z - w * x);
                local.m[8] = 2 * (x * z - w * y); local.m[9] = 2 * (y * z + w * x); local.m[10] = 1 - 2 * (x * x + y * y);
                if (out[static_cast<size_t>(i)].body_kind == MIYURA_BODY_KIND_SHEET)
                    for (int k = 0; k < 3; ++k) local.m[4 * k + 3] = p[static_cast<size_t>(i) * 3u + static_cast<size_t>(k)];
            }
            shown[b] = m4_mul(shown[up], local);
        }
    }
    int bone(const std::string& name) const {
        const int b = h.human.rig.find(name);
        CHECK(b >= 0);
        return b < 0 ? 0 : b;
    }
    // Solver nodes of the chain that starts at `root`.
    std::vector<V3> nodes(const std::string& root) {
        uint32_t n = 0;
        CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
        for (uint32_t c = 0; c < n; ++c) {
            MiyuraRigChainInfo ci{};
            ci.struct_size = sizeof ci;
            CHECK_EQ(miyura_rig_get_chain_info(h.ctx, c, &ci), MIYURA_RIG_OK);
            if (static_cast<int>(ci.root_bone) != bone(root)) continue;
            float xyz[3 * 64];
            uint32_t count = 0;
            CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, c, xyz, 64u, &count), MIYURA_RIG_OK);
            std::vector<V3> v;
            for (uint32_t i = 0; i < count; ++i) v.push_back(v3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            return v;
        }
        CHECK(false);
        return std::vector<V3>(1);
    }
    // How far the chain's root is solved from where it is shown.
    double root_gap(const std::string& root) { return dist(nodes(root)[0], m4_pos(shown[static_cast<size_t>(bone(root))])); }
    // The same over every bone of a chain named prefix_00, _01, ...
    double chain_gap(const std::string& prefix, int bones) {
        const std::vector<V3> v = nodes(prefix + "_00");
        double worst = 0.0;
        for (int i = 0; i < bones && i < static_cast<int>(v.size()); ++i)
            worst = max_d(worst, dist(v[static_cast<size_t>(i)],
                                      m4_pos(shown[static_cast<size_t>(bone(prefix + "_0" + std::to_string(i)))])));
        return worst;
    }
};

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

double worst_diff(const std::vector<float>& a, const std::vector<float>& b) {
    double w = a.size() == b.size() ? 0.0 : 1.0;
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) w = max_d(w, std::fabs(static_cast<double>(a[i] - b[i])));
    return w;
}

void branch_case(Kind kind, const char* root) {
    Run on, off;
    on.start(branched(kind));
    off.start(branched(kind));
    CHECK(on.h.sess->nested);
    off.h.sess->nested = false;  // the old path: the branch hangs from the input pose
    double swing = 0.0, moved = 0.0;
    int bone = 0;
    while (on.h.human.rig.names[static_cast<size_t>(bone)] != root) ++bone;
    const size_t at = 3u * static_cast<size_t>(on.row[static_cast<size_t>(bone)]);
    on.run(1);
    const std::vector<float> first(on.p.begin() + static_cast<std::ptrdiff_t>(at), on.p.begin() + static_cast<std::ptrdiff_t>(at + 3u));
    for (int f = 1; f < 90; ++f) {
        on.run(1);
        swing = max_d(swing, on.root_gap(root));
        for (size_t e = 0; e < 3u; ++e) moved = max_d(moved, std::fabs(static_cast<double>(on.p[at + e] - first[e])));
    }
    CHECK(moved < 1.0e-6);  // the root sits on its parent: the frame of lag is not written as a location
    on.run(510);
    off.run(600);
    std::printf("  %s: gap swinging %.4f, still %.6f, without the rule %.4f\n", root, swing, on.root_gap(root),
                off.root_gap(root));
    CHECK(swing < 0.015);                 // one frame of the parent's swing: measured 8 mm
    CHECK(on.root_gap(root) < 1.0e-4);
    CHECK(off.root_gap(root) > 0.03);     // what the rule removes: measured 36 mm, and 61 for two
}

}  // namespace

TEST(a_branch_is_solved_where_its_parent_bone_is_shown) { branch_case(kDirect, "side_hair_00"); }

TEST(with_a_plain_bone_between) {
    Run r;
    r.start(branched(kPlainBetween));
    CHECK_EQ(r.row[static_cast<size_t>(r.bone("side_offset"))], -1);
    branch_case(kPlainBetween, "side_hair_00");
}

// The plain bone has a rotation of its own in the host's pose: the branch is written against the bone as shown with it.
TEST(with_a_plain_bone_that_turns) {
    Run r;
    r.start(branched(kPlainBetween));
    for (int f = 0; f < 600; ++f) {
        r.turn = 0.9 * std::sin(0.05 * f);
        r.run(1);
    }
    for (int f = 0; f < 300; ++f) r.run(1);
    std::printf("  whole branch gap %.6f\n", r.chain_gap("side_hair", 4));
    CHECK(std::fabs(r.turn) > 0.3);
    CHECK(r.chain_gap("side_hair", 4) < 1.0e-4);
}

TEST(a_chain_on_a_chain_on_a_chain) {
    branch_case(kThreeLevels, "side_hair_00");
    branch_case(kThreeLevels, "tip_hair_00");
}

// What the solver keeps outside a collider is then outside on screen too: the hair bent back against the torso.
TEST(at_rest_the_screen_shows_the_solved_nodes) {
    Run r;
    r.start(branched(kDirect));
    r.run(600, -0.6);
    std::printf("  whole branch gap %.6f\n", r.chain_gap("side_hair", 4));
    CHECK(r.chain_gap("side_hair", 4) < 1.0e-4);  // measured 0: rotations are exact, segment lengths as the core keeps them
}

TEST(a_sheet_on_a_simulated_bone_hangs_from_where_it_is_shown) {
    Run on, off;
    on.start(branched(kSheet));
    off.start(branched(kSheet));
    CHECK_EQ(on.h.ctx->c.model.sheet_count, 1u);  // the five capes make one sheet
    CHECK(on.h.sess->nested);
    off.h.sess->nested = false;
    on.run(600);
    off.run(600);
    auto gap = [](Run& r) {
        double worst = 0.0;
        for (int c = 0; c < 5; ++c) {
            const int b = r.bone("cape_" + std::to_string(c) + "_00");
            const int up = r.h.human.rig.parent[static_cast<size_t>(b)];
            const M4 hang = m4_mul(r.shown[static_cast<size_t>(up)], m4_mul(m4_rigid_inv(m4_from_f(&r.in[static_cast<size_t>(up) * 16u])),
                                                                             m4_from_f(&r.in[static_cast<size_t>(b) * 16u])));
            // the solver's frame of the row (authority space is the host's here)
            worst = max_d(worst, dist(m4_pos(r.h.sess->world[static_cast<size_t>(r.row[static_cast<size_t>(b)])]), m4_pos(hang)));
        }
        return worst;
    };
    std::printf("  sheet top row: gap %.6f, without the rule %.4f\n", gap(on), gap(off));
    CHECK(gap(on) < 1.0e-4);   // measured 0
    CHECK(gap(off) > 0.02);    // measured 32 mm
}

// Columns that hang on different bones have a slot each.
TEST(the_columns_of_a_sheet_on_two_simulated_bones) {
    Run on, off;
    on.start(branched(kSplitSheet));
    off.start(branched(kSplitSheet));
    CHECK_EQ(on.h.ctx->c.model.sheet_count, 1u);
    CHECK(!on.h.ctx->c.model.sheet_col_attach[0].empty());
    off.h.sess->nested = false;
    on.run(600);
    off.run(600);
    for (int c = 0; c < 5; ++c) {
        auto gap = [c](Run& r) {
            const size_t b = static_cast<size_t>(r.bone("cape_" + std::to_string(c) + "_00"));
            const size_t up = static_cast<size_t>(r.h.human.rig.parent[b]);
            const M4 hang = m4_mul(r.shown[up], m4_mul(m4_rigid_inv(m4_from_f(&r.in[up * 16u])), m4_from_f(&r.in[b * 16u])));
            return dist(m4_pos(r.h.sess->world[static_cast<size_t>(r.row[b])]), m4_pos(hang));
        };
        std::printf("  column %d: gap %.4f, without the rule %.4f\n", c, gap(on), gap(off));
        // measured 0 on the sheet root's bone, 1.5 mm on the other: a column takes its own bone's place, not its turn
        CHECK(gap(on) < (c > 2 ? 3.0e-3 : 1.0e-4));
        CHECK(gap(off) > 0.02);  // measured 31 mm
    }
}

TEST(a_reset_frame_starts_from_the_input_pose) {
    Run used, fresh;
    used.start(branched(kDirect));
    fresh.start(branched(kDirect));
    used.run(200);
    const M4 t = body(0.3, 0.5);
    used.step(t, MIYURA_RIG_STEP_FLAG_RESET_STATE);
    fresh.frame = used.frame - 1u;
    fresh.step(t, MIYURA_RIG_STEP_FLAG_RESET_STATE);
    std::printf("  reset against a new session: %.9f\n", worst_diff(used.q, fresh.q));
    CHECK(worst_diff(used.q, fresh.q) < 1.0e-6);  // measured 0
}

TEST(a_cut_does_not_disturb_it) {
    Run r;
    r.start(branched(kDirect));
    r.run(600);
    const M4 there = m4_mul(body(0.0, 1.5707963267948966, 3.0), bend(600));
    double worst = 0.0;
    for (int f = 0; f < 30; ++f) {
        r.step(there);
        worst = max_d(worst, r.root_gap("side_hair_00"));
    }
    for (int f = 0; f < 570; ++f) r.step(there);
    std::printf("  after the cut: gap %.4f, still %.6f\n", worst, r.root_gap("side_hair_00"));
    // Nothing shields the parent from the jump here (no X5), so it is flung: a frame of lag at 11 m/s. Measured 191 mm.
    CHECK(worst < 0.25);
    CHECK(r.root_gap("side_hair_00") < 1.0e-4);
}

TEST(a_paused_frame_keeps_the_local_rotations) {
    Run r;
    r.start(branched(kDirect));
    r.run(30);
    const std::vector<float> q = r.q;
    r.step(bend(55), MIYURA_RIG_STEP_FLAG_PAUSE);
    CHECK(same_bits(r.q, q));
}

TEST(two_runs_and_a_bake_are_bit_identical) {
    Run a, b, baked;
    a.start(branched(kThreeLevels));
    b.start(branched(kThreeLevels));
    baked.start(branched(kThreeLevels));
    const uint32_t n = 90;
    std::vector<float> in, q, p;
    std::vector<MiyuraRigStepOptions> opts;
    for (uint32_t f = 0; f < n; ++f) {
        baked.frame = f;
        opts.push_back(baked.options());
        const std::vector<float> pose = baked.pose(bend(static_cast<int>(f)));
        in.insert(in.end(), pose.begin(), pose.end());
        a.run(1);
        b.run(1);
        CHECK(same_bits(a.q, b.q) && same_bits(a.p, b.p));
        q.insert(q.end(), a.q.begin(), a.q.end());
        p.insert(p.end(), a.p.begin(), a.p.end());
    }
    std::vector<float> bq(q.size()), bp(p.size());
    CHECK_EQ(miyura_rig_session_bake_offline(baked.h.sess, in.data(), nullptr, opts.data(), n, bq.data(), bp.data(), &baked.h.err),
             MIYURA_RIG_OK);
    CHECK(same_bits(bq, q) && same_bits(bp, p));
}

TEST(a_snapshot_continues_bit_for_bit) {
    Run a, b;
    a.start(branched(kThreeLevels));
    b.start(branched(kThreeLevels));
    a.run(30);
    b.run(30);
    size_t n = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(a.h.sess, &n), MIYURA_RIG_OK);
    std::vector<uint8_t> snap(n);
    size_t written = 0;
    CHECK_EQ(miyura_rig_session_snapshot_save(a.h.sess, snap.data(), snap.size(), &written), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_snapshot_load(a.h.sess, snap.data(), written), MIYURA_RIG_OK);  // in the same state
    std::vector<float> first;
    for (int f = 0; f < 20; ++f) {
        a.run(1);
        b.run(1);
        CHECK(same_bits(a.q, b.q));
        first.insert(first.end(), a.q.begin(), a.q.end());
    }
    CHECK_EQ(miyura_rig_session_snapshot_load(a.h.sess, snap.data(), written), MIYURA_RIG_OK);  // and going back
    a.frame = 30;
    std::vector<float> again;
    for (int f = 0; f < 20; ++f) {
        a.run(1);
        again.insert(again.end(), a.q.begin(), a.q.end());
    }
    CHECK(same_bits(first, again));
}

// An earlier snapshot than the last one, a session that has not stepped, one that has gone elsewhere.
TEST(a_snapshot_continues_in_any_session) {
    Run a, fresh, other;
    a.start(branched(kThreeLevels));
    fresh.start(branched(kThreeLevels));
    other.start(branched(kThreeLevels));
    a.run(30);
    size_t n = 0, written = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(a.h.sess, &n), MIYURA_RIG_OK);
    std::vector<uint8_t> snap(n), later(n);
    CHECK_EQ(miyura_rig_session_snapshot_save(a.h.sess, snap.data(), n - 1u, &written), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(miyura_rig_session_snapshot_save(a.h.sess, snap.data(), n, &written), MIYURA_RIG_OK);
    CHECK_EQ(written, n);
    std::vector<float> first;
    for (int f = 0; f < 20; ++f) {
        a.run(1);
        first.insert(first.end(), a.q.begin(), a.q.end());
    }
    CHECK_EQ(miyura_rig_session_snapshot_save(a.h.sess, later.data(), n, &written), MIYURA_RIG_OK);
    other.run(45, -0.6);
    for (Run* r : {&a, &fresh, &other}) {
        CHECK_EQ(miyura_rig_session_snapshot_load(r->h.sess, snap.data(), n), MIYURA_RIG_OK);
        r->frame = 30;
        std::vector<float> again;
        for (int f = 0; f < 20; ++f) {
            r->run(1);
            again.insert(again.end(), r->q.begin(), r->q.end());
        }
        CHECK(same_bits(first, again));
    }
    // damaged: not a number where a bone was shown, and a count that does not fit
    std::vector<uint8_t> bad = snap;
    const double nan = std::nan("");
    std::memcpy(&bad[n - 16u - sizeof nan], &nan, sizeof nan);
    CHECK_EQ(miyura_rig_session_snapshot_load(a.h.sess, bad.data(), n), MIYURA_RIG_ERR_CORE_REJECTED);
    bad = snap;
    bad[n - 13u] = 0x7f;
    CHECK_EQ(miyura_rig_session_snapshot_load(a.h.sess, bad.data(), n), MIYURA_RIG_ERR_CORE_REJECTED);
}

// Warm-up steps at a start, or asked for later, leave the branch settled where it is shown: nothing jumps afterwards.
TEST(a_warm_up_settles_the_branch_too) {
    Run start, button;
    start.start(branched(kThreeLevels));
    button.start(branched(kThreeLevels));
    const M4 bent = body(0.7);
    start.warmup = 300u;
    start.step(bent, MIYURA_RIG_STEP_FLAG_RESET_STATE);
    start.warmup = 0u;
    button.step(bent, MIYURA_RIG_STEP_FLAG_RESET_STATE);
    CHECK_EQ(miyura_rig_session_warmup(button.h.sess, button.in.data(), nullptr, 300u, &button.h.err), MIYURA_RIG_OK);
    button.step(bent);
    for (Run* r : {&start, &button}) {
        const double gap = max_d(r->root_gap("side_hair_00"), r->root_gap("tip_hair_00"));
        std::vector<float> before = r->q;
        double jump = 0.0;
        for (int f = 0; f < 20; ++f) {
            r->step(bent);
            jump = max_d(jump, worst_diff(before, r->q));
            before = r->q;
        }
        std::printf("  gap %.5f, then at most %.5f a frame\n", gap, jump);
        CHECK(gap < 2.0e-3);
        CHECK(jump < 0.01);
    }
}

// Nothing else may change: without a branch the session never enters the new code (every use of it is behind nested).
TEST(a_model_without_branches_takes_the_old_path) {
    Run plain, human;
    plain.start(branched(kNoBranch));
    human.start(hs::make_human());
    CHECK(!plain.h.sess->nested);
    CHECK(!human.h.sess->nested);
}

TEST(a_v2_asset_is_as_before) {
    Run r;
    r.start(branched(kDirect));
    r.h.ctx->c.ov.only_declared = true;  // what loading a v2 asset sets
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK_EQ(miyura_rig_build_model(r.h.ctx, &bo, &r.h.err), MIYURA_RIG_OK);
    miyura_rig_session_destroy(r.h.sess);
    r.h.sess = nullptr;
    CHECK(r.h.make_session());
    CHECK(!r.h.sess->nested);
}

TFW_MAIN()
