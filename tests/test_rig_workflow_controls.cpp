// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "r4_alloc.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

struct Run {
    hs::Harness h;
    std::vector<float> in, q, p;
    uint32_t nout = 0;

    bool init(const MiyuraRigSessionConfig* cfg = nullptr, const hs::HumanOptions& o = hs::HumanOptions()) {
        if (!h.build(hs::make_human(o))) return false;
        if (!h.make_session(cfg)) return false;
        in = h.human.rig.pose();
        nout = h.output_count();
        q.assign(static_cast<size_t>(nout) * 4u, 0.0f);
        p.assign(static_cast<size_t>(nout) * 3u, 0.0f);
        return nout > 0;
    }
    // root (hips) translation on x, applied to every bone
    void shift(float dx) {
        in = h.human.rig.pose();
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += dx;
    }
    MiyuraRigStatus step(const MiyuraRigStepOptions& so) {
        return miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err);
    }
};

MiyuraRigStepOptions opts(uint32_t flags = 0, float dt = 1.0f / 60.0f, uint64_t frame = 0) {
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = flags;
    so.dt_seconds = dt;
    so.frame_index = frame;
    return so;
}

bool same(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// walk the hips sideways for a while
void run_motion(Run& r, int frames, uint32_t first_flags = MIYURA_RIG_STEP_FLAG_RESET_STATE, uint32_t extra = 0u) {
    for (int f = 0; f < frames; ++f) {
        r.shift(0.02f * static_cast<float>(f));
        MiyuraRigStepOptions so = opts((f == 0 ? first_flags : 0u) | extra, 1.0f / 60.0f, static_cast<uint64_t>(f));
        r.step(so);
    }
}

}  // namespace

TEST(session_config_is_validated) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    MiyuraRigSessionConfig c;
    miyura_rig_session_config_default(&c);
    MiyuraRigSession* s = nullptr;
    auto bad = [&](MiyuraRigSessionConfig cc) {
        s = nullptr;
        const MiyuraRigStatus st = miyura_rig_session_create(h.ctx, &cc, &s, &h.err);
        if (s) miyura_rig_session_destroy(s);
        return st != MIYURA_RIG_OK;
    };
    MiyuraRigSessionConfig x = c;
    x.time_scale = 5.0f; CHECK(bad(x));
    x = c; x.max_substeps = 0; CHECK(bad(x));
    x = c; x.max_substeps = 65; CHECK(bad(x));
    x = c; x.flags = MIYURA_RIG_SESSION_FLAGS_KNOWN + 1u; CHECK(bad(x));
    x = c; x.flags = MIYURA_RIG_SESSION_FLAG_DROP_LATE_TIME; CHECK(!bad(x));
    x = c; x.fixed_dt_seconds = 0.0f; CHECK(bad(x));
    x = c; x.max_dt_clamp = -1.0f; CHECK(bad(x));
    x = c; x.root_linear_inertia_scale = 1.5f; CHECK(bad(x));
    x = c; x.struct_size = 12; CHECK(bad(x));
    CHECK(!bad(c));
}

TEST(identity_pose_gives_identity_quaternions_in_a_z_up_centimetre_host) {
    // authority (x, y, z) = host (x, z, -y); host lengths in centimetres
    hs::Human hu = hs::make_human();
    hs::Rig& r = hu.rig;
    const double sc = 100.0;
    for (size_t b = 0; b < r.names.size(); ++b) {
        for (float* v : {&r.head[b * 3], &r.tail[b * 3]}) {
            const float x = v[0], y = v[1], z = v[2];
            v[0] = static_cast<float>(x * sc);
            v[1] = static_cast<float>(-z * sc);
            v[2] = static_cast<float>(y * sc);
        }
        float* m = &r.rest[b * 16];
        const float hx = r.head[b * 3], hy = r.head[b * 3 + 1], hz = r.head[b * 3 + 2];
        const float id[16] = {1, 0, 0, hx, 0, 1, 0, hy, 0, 0, 1, hz, 0, 0, 0, 1};
        std::memcpy(m, id, sizeof id);
    }
    for (size_t v = 0; v + 2 < r.skin_pos.size(); v += 3) {
        const float x = r.skin_pos[v], y = r.skin_pos[v + 1], z = r.skin_pos[v + 2];
        r.skin_pos[v] = static_cast<float>(x * sc);
        r.skin_pos[v + 1] = static_cast<float>(-z * sc);
        r.skin_pos[v + 2] = static_cast<float>(y * sc);
    }
    hs::Harness h;
    h.human = hu;
    CHECK(h.load_documents());
    MiyuraRigHostConvention hc = hs::host_convention();
    const double map[9] = {1, 0, 0, 0, 0, 1, 0, -1, 0};
    std::memcpy(hc.axis_map, map, sizeof map);
    hc.unit_scale = 0.01;
    hc.bone_axis = MIYURA_RIG_AXIS_PLUS_Z;
    hc.quat_order = MIYURA_RIG_QUAT_XYZW;
    CHECK_EQ(miyura_rig_set_host_convention(h.ctx, &hc, &h.err), MIYURA_RIG_OK);
    const MiyuraRigSkeletonDesc sd = h.human.rig.skeleton();
    CHECK_EQ(miyura_rig_load_skeleton(h.ctx, &sd, &h.err), MIYURA_RIG_OK);
    const MiyuraRigSkinDesc sk = h.human.rig.skin();
    CHECK_EQ(miyura_rig_set_skin(h.ctx, &sk, &h.err), MIYURA_RIG_OK);
    const double up_host[3] = {0, 0, 1};
    CHECK_EQ(miyura_rig_set_world_up(h.ctx, up_host, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof(bo);
    bo.flags = MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT;  // a pushed rest node turns its bone at reset
    CHECK_EQ(miyura_rig_build_model(h.ctx, &bo, &h.err), MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof(mc);
    miyura_rig_query_model_counts(h.ctx, &mc);
    CHECK_EQ(mc.collider_count, 18u);  // same body, found through a different frame and unit
    CHECK_EQ(mc.sheet_count, 1u);
    CHECK(h.make_session());
    const uint32_t n = h.output_count();
    std::vector<float> q(static_cast<size_t>(n) * 4u), p(static_cast<size_t>(n) * 3u);
    const MiyuraRigStepOptions so = opts(MIYURA_RIG_STEP_FLAG_RESET_STATE);
    CHECK_EQ(miyura_rig_session_step_online(h.sess, h.human.rig.rest.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
    for (uint32_t i = 0; i < n; ++i) {
        CHECK(q[i * 4 + 3] > 0.9999f);  // xyzw: w last
        CHECK(q[i * 4] < 1.0e-3f && q[i * 4] > -1.0e-3f);
        CHECK(q[i * 4 + 1] < 1.0e-3f && q[i * 4 + 1] > -1.0e-3f);
        CHECK(q[i * 4 + 2] < 1.0e-3f && q[i * 4 + 2] > -1.0e-3f);
    }
    // a hair bone below its parent: local translation is 5 cm along host -Z
    std::vector<MiyuraRigOutputBone> ob(n);
    size_t need = 0;
    miyura_rig_session_get_output_bones(h.sess, ob.data(), ob.size(), &need);
    bool checked = false;
    for (uint32_t i = 0; i < n && !checked; ++i) {
        const std::string& nm = h.human.rig.names[ob[i].bone];
        if (nm == "twintail_R_01") {
            CHECK(p[i * 3] < 0.05f && p[i * 3] > -0.05f);
            CHECK(p[i * 3 + 1] < 0.05f && p[i * 3 + 1] > -0.05f);
            CHECK(p[i * 3 + 2] < -4.9f && p[i * 3 + 2] > -5.1f);
            checked = true;
        }
    }
    CHECK(checked);
}

TEST(warmup_controls_pass_through_and_agree) {
    MiyuraRigSessionConfig w0, w30;
    miyura_rig_session_config_default(&w0);
    w30 = w0;
    w30.initial_warmup_steps = 30;
    Run a, b, c;
    CHECK(a.init(&w0));
    CHECK(b.init(&w30));
    CHECK(c.init(&w0));
    if (!a.h.sess || !b.h.sess || !c.h.sess) return;
    a.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE));
    b.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE));
    MiyuraRigStepOptions so = opts(MIYURA_RIG_STEP_FLAG_RESET_STATE);
    so.warmup_steps_override = 30;
    c.step(so);
    CHECK(!same(a.q, b.q) || !same(a.p, b.p));          // warm-up changes the settled pose
    CHECK(same(b.q, c.q) && same(b.p, c.p));            // override == session default of the same length
}

TEST(reset_state_restores_the_fresh_pose) {
    Run a, b;
    CHECK(a.init());
    CHECK(b.init());
    if (!a.h.sess || !b.h.sess) return;
    b.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE));
    run_motion(a, 40);
    CHECK(!same(a.q, b.q));
    a.in = a.h.human.rig.pose();
    a.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE, 1.0f / 60.0f, 99));
    CHECK(same(a.q, b.q) && same(a.p, b.p));
}

TEST(pause_holds_the_current_state) {
    Run a;
    CHECK(a.init());
    if (!a.h.sess) return;
    run_motion(a, 20);
    const std::vector<float> q0 = a.q, p0 = a.p;
    a.step(opts(MIYURA_RIG_STEP_FLAG_PAUSE, 1.0f / 60.0f, 21));
    CHECK(same(a.q, q0) && same(a.p, p0));
}

TEST(max_dt_clamp_limits_a_long_frame) {
    MiyuraRigSessionConfig c05, c10;
    miyura_rig_session_config_default(&c05);
    c05.max_dt_clamp = 0.05f;
    c10 = c05;
    c10.max_dt_clamp = 0.10f;
    Run a, b, c;
    CHECK(a.init(&c05));
    CHECK(b.init(&c05));
    CHECK(c.init(&c10));
    if (!a.h.sess || !b.h.sess || !c.h.sess) return;
    for (Run* r : {&a, &b, &c}) {
        r->step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE));
        r->shift(0.3f);
    }
    a.step(opts(0, 2.0f, 1));   // clamped to 0.05 s
    b.step(opts(0, 0.05f, 1));
    c.step(opts(0, 2.0f, 1));   // clamped to 0.10 s
    CHECK(same(a.q, b.q) && same(a.p, b.p));
    CHECK(!same(a.q, c.q) || !same(a.p, c.p));
}

TEST(inertia_scales_and_per_frame_override) {
    MiyuraRigSessionConfig full, rigid;
    miyura_rig_session_config_default(&full);
    rigid = full;
    rigid.root_linear_inertia_scale = 0.0f;
    Run a, b, c, d;
    CHECK(a.init(&full));
    CHECK(b.init(&rigid));
    CHECK(c.init(&full));
    CHECK(d.init(&full));
    if (!a.h.sess || !b.h.sess || !c.h.sess || !d.h.sess) return;
    run_motion(a, 30);
    run_motion(b, 30);
    run_motion(c, 30, MIYURA_RIG_STEP_FLAG_RESET_STATE, MIYURA_RIG_STEP_FLAG_OVERRIDE_LINEAR_INERTIA);  // override = 1.0 (default)
    CHECK(!same(a.q, b.q) || !same(a.p, b.p));
    // The per-frame override is absolute in the Core: 1.0 restores full inertia even for groups whose preset keeps less
    // (default hair groups use root_linear_inertia_scale < 1), so it differs from the plain default session.
    CHECK(!same(a.q, c.q) || !same(a.p, c.p));
    // override of 0 behaves like the rigid session
    for (int f = 0; f < 30; ++f) {
        d.shift(0.02f * static_cast<float>(f));
        MiyuraRigStepOptions so = opts(f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u, 1.0f / 60.0f, static_cast<uint64_t>(f));
        so.flags |= MIYURA_RIG_STEP_FLAG_OVERRIDE_LINEAR_INERTIA;
        so.override_linear_inertia_scale = 0.0f;
        d.step(so);
    }
    CHECK(same(b.q, d.q) && same(b.p, d.p));
}

TEST(bake_offline_is_bit_identical_to_online) {
    Run a, b;
    CHECK(a.init());
    CHECK(b.init());
    if (!a.h.sess || !b.h.sess) return;
    const uint32_t n_frames = 24;
    const size_t bones = a.h.human.rig.names.size();
    std::vector<float> in_all(static_cast<size_t>(n_frames) * bones * 16u), q_all(static_cast<size_t>(n_frames) * a.nout * 4u),
        p_all(static_cast<size_t>(n_frames) * a.nout * 3u);
    std::vector<MiyuraRigStepOptions> so(n_frames);
    std::vector<float> online_q, online_p;
    for (uint32_t f = 0; f < n_frames; ++f) {
        a.shift(0.015f * static_cast<float>(f));
        std::memcpy(&in_all[static_cast<size_t>(f) * bones * 16u], a.in.data(), bones * 16u * sizeof(float));
        so[f] = opts(f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u, 1.0f / 60.0f, f);
        a.step(so[f]);
        online_q.insert(online_q.end(), a.q.begin(), a.q.end());
        online_p.insert(online_p.end(), a.p.begin(), a.p.end());
    }
    CHECK_EQ(miyura_rig_session_bake_offline(b.h.sess, in_all.data(), nullptr, so.data(), n_frames, q_all.data(), p_all.data(), &b.h.err),
             MIYURA_RIG_OK);
    CHECK(same(q_all, online_q));
    CHECK(same(p_all, online_p));
}

TEST(snapshot_round_trip_resumes_identically) {
    Run a;
    CHECK(a.init());
    if (!a.h.sess) return;
    // the session the hosts create: X2 and X5 are on by default, so it writes the v3 format
    miyura_rig_session_destroy(a.h.sess);
    a.h.sess = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(a.h.ctx, nullptr, nullptr, &a.h.sess, &a.h.err), MIYURA_RIG_OK);
    if (!a.h.sess) return;
    run_motion(a, 15);
    size_t bytes = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(a.h.sess, &bytes), MIYURA_RIG_OK);
    std::vector<uint8_t> snap(bytes);
    size_t written = 0;
    CHECK_EQ(miyura_rig_session_snapshot_save(a.h.sess, snap.data(), snap.size(), &written), MIYURA_RIG_OK);
    CHECK_EQ(written, bytes);
    CHECK_EQ(static_cast<uint32_t>(snap[8]), 3u);
    for (int f = 15; f < 25; ++f) {
        a.shift(0.02f * static_cast<float>(f));
        a.step(opts(0, 1.0f / 60.0f, static_cast<uint64_t>(f)));
    }
    const std::vector<float> q_after = a.q, p_after = a.p;
    CHECK_EQ(miyura_rig_session_snapshot_load(a.h.sess, snap.data(), snap.size()), MIYURA_RIG_OK);
    for (int f = 15; f < 25; ++f) {
        a.shift(0.02f * static_cast<float>(f));
        a.step(opts(0, 1.0f / 60.0f, static_cast<uint64_t>(f)));
    }
    CHECK(same(a.q, q_after) && same(a.p, p_after));
    snap[0] ^= 0xFFu;  // foreign / corrupt snapshot is rejected
    CHECK(miyura_rig_session_snapshot_load(a.h.sess, snap.data(), snap.size()) != MIYURA_RIG_OK);
}

TEST(ground_and_wind_inputs_are_validated_and_applied) {
    Run a;
    CHECK(a.init());
    if (!a.h.sess) return;
    MiyuraRigGround g{};
    g.struct_size = sizeof(g);
    g.flags = MIYURA_RIG_GROUND_FLAG_ENABLED;
    g.normal[1] = 0.0;  // zero normal is invalid
    g.stiffness_scale = 1.0f;
    CHECK(miyura_rig_session_set_ground(a.h.sess, &g, &a.h.err) != MIYURA_RIG_OK);
    g.normal[1] = 1.0;
    g.point[1] = 0.0;
    CHECK_EQ(miyura_rig_session_set_ground(a.h.sess, &g, &a.h.err), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_set_ground(a.h.sess, nullptr, &a.h.err), MIYURA_RIG_OK);  // disables

    MiyuraRigStepOptions so = opts(MIYURA_RIG_STEP_FLAG_RESET_STATE);
    so.wind_flags = MIYURA_RIG_WIND_FLAG_ENABLED | MIYURA_RIG_WIND_FLAG_GUST;
    so.wind_velocity_mps[0] = 4.0f;
    so.gust_amplitude_mps = 2.0f;
    so.gust_freq_hz = 0.7f;
    CHECK_EQ(a.step(so), MIYURA_RIG_OK);
    for (int f = 1; f < 30; ++f) {
        so.flags = 0;
        so.frame_index = static_cast<uint64_t>(f);
        so.sim_time_seconds = f / 60.0;
        CHECK_EQ(a.step(so), MIYURA_RIG_OK);
    }
    // wind moves hair away from the rest pose
    Run b;
    CHECK(b.init());
    b.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE));
    for (int f = 1; f < 30; ++f) b.step(opts(0, 1.0f / 60.0f, static_cast<uint64_t>(f)));
    CHECK(!same(a.q, b.q));

    so.wind_flags = 0x80u;  // unknown bit
    CHECK(a.step(so) != MIYURA_RIG_OK);
    so.wind_flags = 0;
    so.dt_seconds = -1.0f;
    CHECK(a.step(so) != MIYURA_RIG_OK);
}

TEST(step_path_does_not_allocate) {
    Run a;
    CHECK(a.init());
    if (!a.h.sess) return;
    MiyuraRigStepOptions so = opts(MIYURA_RIG_STEP_FLAG_RESET_STATE);
    a.step(so);
    so.wind_flags = MIYURA_RIG_WIND_FLAG_ENABLED | MIYURA_RIG_WIND_FLAG_GUST;
    so.wind_velocity_mps[2] = 3.0f;
    so.gust_amplitude_mps = 1.0f;
    so.gust_freq_hz = 0.5f;
    size_t allocs = 0;
    for (int f = 1; f <= 120; ++f) {
        a.shift(0.01f * static_cast<float>(f % 30));
        so.flags = 0;
        so.frame_index = static_cast<uint64_t>(f);
        AllocScope scope;
        const MiyuraRigStatus st = miyura_rig_session_step_online(a.h.sess, a.in.data(), nullptr, &so, a.q.data(), a.p.data(), &a.h.err);
        allocs += scope.count();
        CHECK_EQ(st, MIYURA_RIG_OK);
    }
    CHECK_EQ(allocs, 0u);
}

// The physics runs at 60 Hz. A frame without a substep must not divide the old node positions by the new parent: the body
// moves on and the chain with it.
TEST(a_frame_without_a_substep_keeps_the_pose_relative_to_the_body) {
    for (float fps : {120.0f, 240.0f}) {
        Run r;
        CHECK(r.init());
        uint32_t held = 0, stepped = 0;
        std::vector<float> q0, p0, rest_p;
        std::vector<MiyuraRigOutputBone> bones(r.nout);
        size_t need = 0;
        CHECK_EQ(miyura_rig_session_get_output_bones(r.h.sess, bones.data(), bones.size(), &need), MIYURA_RIG_OK);
        for (int f = 0; f < 120; ++f) {
            r.shift(2.0f * static_cast<float>(f) / fps);  // 2 m/s
            q0 = r.q;
            p0 = r.p;
            CHECK_EQ(r.step(opts(f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u, 1.0f / fps, static_cast<uint64_t>(f))), MIYURA_RIG_OK);
            if (f == 0) {
                rest_p = r.p;
                continue;
            }
            MiyuraFrameStats st{};
            st.struct_size = sizeof st;
            CHECK_EQ(miyura_rig_session_read_core_stats(r.h.sess, MIYURA_BODY_KIND_ALL, -1, &st, sizeof st, nullptr), MIYURA_RIG_OK);
            if (st.substeps_executed == 0u) {
                ++held;
                CHECK(same(q0, r.q) && same(p0, r.p));
            } else {
                ++stepped;
            }
            float worst = 0.0f;  // the first bones hang from the body: their offset is the rest offset on every frame
            for (size_t k = 0; k < r.p.size(); ++k)
                if (bones[k / 3u].body_kind == MIYURA_BODY_KIND_CHAIN && bones[k / 3u].node_index == 0u)
                    worst = std::max(worst, std::fabs(r.p[k] - rest_p[k]));
            CHECK(worst < 1.0e-3f);  // 8 to 25 mm before
        }
        CHECK(held >= 59u && stepped >= 29u);
    }
}

TEST(a_paused_session_follows_the_body) {
    Run r;
    CHECK(r.init());
    run_motion(r, 30);
    const std::vector<float> q0 = r.q, p0 = r.p;
    r.shift(3.0f);  // the host scrubs while the physics is paused
    CHECK_EQ(r.step(opts(MIYURA_RIG_STEP_FLAG_PAUSE)), MIYURA_RIG_OK);
    CHECK(same(q0, r.q) && same(p0, r.p));
}

TEST(late_time_is_dropped_only_on_request) {
    for (bool drop : {false, true}) {
        MiyuraRigSessionConfig c;
        miyura_rig_session_config_default(&c);
        c.flags = drop ? MIYURA_RIG_SESSION_FLAG_DROP_LATE_TIME : 0u;
        Run r;
        CHECK(r.init(&c));
        CHECK_EQ(r.step(opts(MIYURA_RIG_STEP_FLAG_RESET_STATE)), MIYURA_RIG_OK);
        for (int f = 0; f < 36; ++f) CHECK_EQ(r.step(opts(0u, 1.0f / 12.0f)), MIYURA_RIG_OK);  // 3 s at 12 fps
        uint32_t busy = 0;
        MiyuraFrameStats st{};
        for (int f = 0; f < 30; ++f) {
            CHECK_EQ(r.step(opts()), MIYURA_RIG_OK);
            st.struct_size = sizeof st;
            CHECK_EQ(miyura_rig_session_read_core_stats(r.h.sess, MIYURA_BODY_KIND_ALL, -1, &st, sizeof st, nullptr), MIYURA_RIG_OK);
            busy += st.substeps_executed > 1u ? 1u : 0u;
        }
        // 5 substeps are due per slow frame and 4 fit: 36 are owed, 3 of them paid back per fast frame
        CHECK_EQ(busy, drop ? 0u : 12u);
        CHECK(drop ? st.dt_dropped_total_seconds > 0.55f : st.dt_dropped_total_seconds == 0.0f);
    }
}

TFW_MAIN()
