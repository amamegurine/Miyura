// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

using Edit = std::function<void(Frame&, int)>;

struct Snap {
    std::vector<MiyuraVec3> pos;
    std::vector<uint8_t> bytes;
};

struct Sim {
    Model m;
    MiyuraInstance* inst = nullptr;
    int n = 0;
    std::vector<MiyuraResetPose> start;

    Sim(const Model& model, const std::vector<MiyuraResetPose>& poses0) : m(model), start(poses0) {
        m.finalize();
        MiyuraStatus st = miyura_create(&m.cfg, &inst);
        CHECK_EQ(st, MIYURA_OK);
    }
    ~Sim() {
        if (inst) miyura_destroy(inst);
    }
    Sim(const Sim&) = delete;
    Sim& operator=(const Sim&) = delete;

    Snap step(const Edit& edit, MiyuraStatus* status = nullptr) {
        ++n;
        Frame f = make_frame(m, static_cast<uint64_t>(n), 1.0f);
        f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
        if (n == 1) {
            f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            f.poses[0] = start;
        }
        if (edit) edit(f, n);
        f.finalize();
        const uint32_t N = total_nodes(m);
        Output o(N, 0);
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        if (status) *status = st;
        else CHECK_EQ(st, MIYURA_OK);
        if (st != MIYURA_OK) --n;
        Snap s;
        s.pos = o.pos;
        s.bytes = o.bytes();
        return s;
    }
};

std::vector<MiyuraResetPose> hang_poses(uint32_t N, float L) {
    std::vector<MiyuraResetPose> p;
    for (uint32_t k = 1; k < N; ++k) p.push_back(MiyuraResetPose{{0.0f, -L * static_cast<float>(k), 0.0f}, {0.0f, 0.0f, 0.0f}});
    return p;
}
std::vector<MiyuraResetPose> horiz_poses(uint32_t N, float L) {
    std::vector<MiyuraResetPose> p;
    for (uint32_t k = 1; k < N; ++k) p.push_back(MiyuraResetPose{{L * static_cast<float>(k), 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}});
    return p;
}

constexpr uint32_t N4 = 4;
constexpr float L1 = 0.1f;

Model mk(float wind_coeff = 0.0f, float move_cancel = 0.0f, uint32_t N = N4, float L = L1) {
    Model m = hanging_chain(N, L);
    m.chains[0].wind_coeff = wind_coeff;
    m.chains[0].move_cancel = move_cancel;
    m.finalize();
    return m;
}

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

bool same_bytes(const Snap& a, const Snap& b) { return a.bytes.size() == b.bytes.size() && std::memcmp(a.bytes.data(), b.bytes.data(), a.bytes.size()) == 0; }
bool same_pos_bits(const Snap& a, const Snap& b) {
    return a.pos.size() == b.pos.size() && std::memcmp(a.pos.data(), b.pos.data(), a.pos.size() * sizeof(MiyuraVec3)) == 0;
}
bool same_pos_numeric(const Snap& a, const Snap& b) {
    if (a.pos.size() != b.pos.size()) return false;
    for (size_t i = 0; i < a.pos.size(); ++i)
        if (!(a.pos[i].x == b.pos[i].x && a.pos[i].y == b.pos[i].y && a.pos[i].z == b.pos[i].z)) return false;
    return true;
}
float dist(const MiyuraVec3& a, const MiyuraVec3& b) {
    const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}
float max_move(const Snap& a, const Snap& b) {
    float r = 0.0f;
    for (size_t i = 1; i < a.pos.size(); ++i) r = std::fmax(r, dist(a.pos[i], b.pos[i]));
    return r;
}
float max_local_move(const Snap& a, const Snap& b) {
    float r = 0.0f;
    for (size_t i = 1; i < a.pos.size(); ++i) {
        MiyuraVec3 la = v3(a.pos[i].x - a.pos[0].x, a.pos[i].y - a.pos[0].y, a.pos[i].z - a.pos[0].z);
        MiyuraVec3 lb = v3(b.pos[i].x - b.pos[0].x, b.pos[i].y - b.pos[0].y, b.pos[i].z - b.pos[0].z);
        r = std::fmax(r, dist(la, lb));
    }
    return r;
}
bool all_finite(const Snap& s) {
    for (const MiyuraVec3& p : s.pos)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    return true;
}

std::vector<Snap> run(const Model& m, const std::vector<MiyuraResetPose>& poses0, int frames, const Edit& edit) {
    Sim s(m, poses0);
    std::vector<Snap> r;
    for (int i = 0; i < frames; ++i) r.push_back(s.step(edit));
    return r;
}

}

TEST(m2_wind_direction_follows_role_wind) {
    Model m = mk(1.0f);
    auto base = run(m, hang_poses(N4, L1), 6, [](Frame&, int) {});
    struct Case { MiyuraVec3 w; int axis; float sign; };
    const Case cases[] = {{v3(0.01f, 0, 0), 0, 1.0f}, {v3(-0.01f, 0, 0), 0, -1.0f}, {v3(0, 0, 0.01f), 2, 1.0f}, {v3(0, 0, -0.01f), 2, -1.0f}};
    for (const Case& c : cases) {
        auto w = run(m, hang_poses(N4, L1), 6, [&](Frame& f, int) { f.in.role_wind = c.w; });
        const MiyuraVec3& tb = base.back().pos[N4 - 1];
        const MiyuraVec3& tw = w.back().pos[N4 - 1];
        const float d[3] = {tw.x - tb.x, tw.y - tb.y, tw.z - tb.z};
        std::printf("  wind axis %d sign %+.0f: tip delta (%+.5f %+.5f %+.5f)\n", c.axis, c.sign, d[0], d[1], d[2]);
        CHECK(c.sign * d[c.axis] > 0.01f);
        const int other = (c.axis == 0) ? 2 : 0;
        CHECK(std::fabs(d[other]) < 0.1f * std::fabs(d[c.axis]));
    }
    CHECK(std::fabs(base.back().pos[N4 - 1].x) < 1e-4f);
    CHECK(std::fabs(base.back().pos[N4 - 1].z) < 1e-4f);
}

TEST(m2_wind_override_uses_only_chain_value) {
    Model m = mk(1.0f);
    const MiyuraVec3 W1 = v3(0.01f, 0.0f, 0.0f), W2 = v3(0.0f, 0.0f, 0.012f);
    auto with_role = [&](MiyuraVec3 role, bool ovr, MiyuraVec3 ov) {
        return run(m, hang_poses(N4, L1), 6, [=](Frame& f, int) {
            f.in.role_wind = role;
            f.ctl[0].has_wind_override = ovr ? 1 : 0;
            if (ovr) f.ctl[0].wind_override = ov;
        });
    };
    auto A = with_role(W1, false, W1);
    auto B = with_role(W1, true, W1);
    auto C = with_role(W2, true, W1);
    auto D = with_role(W1, true, W2);
    auto E = with_role(W2, false, W2);
    for (size_t i = 0; i < A.size(); ++i) {
        CHECK(same_bytes(A[i], B[i]));
        CHECK(same_bytes(A[i], C[i]));
        CHECK(same_bytes(E[i], D[i]));
    }
    CHECK(!same_bytes(A.back(), D.back()));
    CHECK(!same_bytes(C.back(), D.back()));
    CHECK(!same_bytes(A.back(), E.back()));
    auto Z = with_role(v3(0, 0, 0), false, v3(0, 0, 0));
    auto Zo = with_role(W1, true, v3(0, 0, 0));
    for (size_t i = 0; i < Z.size(); ++i) CHECK(same_bytes(Z[i], Zo[i]));
}

TEST(m2_wind_coeff_zero_has_no_effect) {
    Model m = mk(0.0f);
    auto none = run(m, hang_poses(N4, L1), 8, [](Frame&, int) {});
    auto windy = run(m, hang_poses(N4, L1), 8, [](Frame& f, int) { f.in.role_wind = v3(-0.02f, 0.01f, 0.03f); });
    auto ovr = run(m, hang_poses(N4, L1), 8, [](Frame& f, int) {
        f.ctl[0].has_wind_override = 1;
        f.ctl[0].wind_override = v3(0.05f, -0.02f, -0.01f);
    });
    int bit_equal = 0;
    for (size_t i = 0; i < none.size(); ++i) {
        CHECK(same_pos_numeric(none[i], windy[i]));
        CHECK(same_pos_numeric(none[i], ovr[i]));
        if (same_bytes(none[i], windy[i]) && same_bytes(none[i], ovr[i])) ++bit_equal;
    }
    std::printf("  wind_coeff=0: %d/%zu frames bitwise equal to zero-wind (numeric equality asserted)\n", bit_equal, none.size());
}

TEST(m2_external_force_acts_one_frame_only) {
    Model m = mk(0.0f);
    constexpr int K = 4, F = 9;
    const std::vector<MiyuraVec3> force(N4 - 1, v3(0.0f, 0.0f, 0.02f));
    const std::vector<MiyuraVec3> zero(N4 - 1, v3(0.0f, 0.0f, 0.0f));
    auto none = run(m, hang_poses(N4, L1), F, [](Frame&, int) {});
    auto onlyk = run(m, hang_poses(N4, L1), F, [&](Frame& f, int i) { if (i == K) f.forces[0] = force; });
    auto fromk = run(m, hang_poses(N4, L1), F, [&](Frame& f, int i) { if (i >= K) f.forces[0] = force; });
    auto onlyk_z = run(m, hang_poses(N4, L1), F, [&](Frame& f, int i) { f.forces[0] = (i == K) ? force : zero; });
    for (int i = 1; i <= F; ++i) {
        const size_t j = static_cast<size_t>(i - 1);
        if (i < K) {
            CHECK(same_bytes(none[j], onlyk[j]));
            CHECK(same_bytes(none[j], fromk[j]));
        } else if (i == K) {
            CHECK(same_bytes(onlyk[j], fromk[j]));
            CHECK(!same_bytes(onlyk[j], none[j]));
        } else {
            CHECK(!same_bytes(onlyk[j], fromk[j]));
        }
        CHECK(same_bytes(onlyk[j], onlyk_z[j]));
    }
    const MiyuraVec3& a = onlyk[K - 1].pos[N4 - 1];
    const MiyuraVec3& b = none[K - 1].pos[N4 - 1];
    std::printf("  frame %d tip delta due to +z force: (%+.5f %+.5f %+.5f)\n", K, a.x - b.x, a.y - b.y, a.z - b.z);
    CHECK(a.z - b.z > 1e-3f);
    CHECK(std::fabs(a.x - b.x) < 0.1f * (a.z - b.z));
    for (uint32_t i = 1; i < N4; ++i) CHECK(onlyk[K - 1].pos[i].z - none[K - 1].pos[i].z > 0.0f);
    auto neg = run(m, hang_poses(N4, L1), K, [&](Frame& f, int i) {
        if (i == K) f.forces[0] = std::vector<MiyuraVec3>(N4 - 1, v3(-0.02f, 0.0f, 0.0f));
    });
    CHECK(neg[K - 1].pos[N4 - 1].x - none[K - 1].pos[N4 - 1].x < -1e-3f);
}

namespace {
MiyuraVec3 xf_point(const MiyuraMat4x4& M, const MiyuraVec3& v) {
    MiyuraVec3 r;
    float* o[3] = {&r.x, &r.y, &r.z};
    for (int k = 0; k < 3; ++k) {
        const float* m = &M.m[4 * k];
        float a = m[0] * v.x;
        a = a + m[1] * v.y;
        a = a + m[2] * v.z;
        *o[k] = a + 1.0f * m[3];
    }
    return r;
}
MiyuraMat4x4 rot90z(float tx, float ty, float tz) {
    MiyuraMat4x4 M = mat_translate(tx, ty, tz);
    M.m[0] = 0.0f; M.m[1] = -1.0f; M.m[4] = 1.0f; M.m[5] = 0.0f;
    return M;
}
std::vector<MiyuraResetPose> exact_pose() {
    return {MiyuraResetPose{{0.25f, 0.0f, 0.0f}, {0, 0, 0}}, MiyuraResetPose{{0.25f, -0.25f, 0.0f}, {0, 0, 0}},
            MiyuraResetPose{{0.5f, -0.25f, 0.0f}, {0, 0, 0}}};
}
}

TEST(m2_reset_with_list_pause_places_nodes_exactly) {
    Model m = mk(0.0f, 0.0f, N4, 0.25f);
    const MiyuraMat4x4 Mp = rot90z(0.5f, 1.0f, -0.25f);
    const std::vector<MiyuraResetPose> P = exact_pose();
    Sim s(m, hang_poses(N4, 0.25f));
    for (int i = 0; i < 3; ++i) s.step(nullptr);
    Snap r = s.step([&](Frame& f, int) {
        f.in.pause = 1;
        f.in.dt = 1.0f;
        f.parents[0] = Mp;
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = P;
    });
    CHECK_BITS(r.pos[0].x, Mp.m[3]);
    CHECK_BITS(r.pos[0].y, Mp.m[7]);
    CHECK_BITS(r.pos[0].z, Mp.m[11]);
    for (uint32_t k = 1; k < N4; ++k) {
        MiyuraVec3 e = xf_point(Mp, P[k - 1].local_position);
        CHECK_BITS(r.pos[k].x, e.x);
        CHECK_BITS(r.pos[k].y, e.y);
        CHECK_BITS(r.pos[k].z, e.z);
    }
    Model m2 = mk(0.0f, 0.0f, N4, 0.1f);
    Sim s2(m2, hang_poses(N4, 0.1f));
    MiyuraMat4x4 Mq = mat_rot_z(0.7, 0.3f, 1.2f, -0.4f);
    std::vector<MiyuraResetPose> Q;
    const float c3 = 0.1f / std::sqrt(3.0f);
    for (uint32_t k = 1; k < N4; ++k) Q.push_back(MiyuraResetPose{{c3 * static_cast<float>(k), -c3 * static_cast<float>(k), c3 * static_cast<float>(k)}, {0, 0, 0}});
    Snap r2 = s2.step([&](Frame& f, int) {
        f.in.pause = 1;
        f.parents[0] = Mq;
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = Q;
    });
    for (uint32_t k = 1; k < N4; ++k) {
        MiyuraVec3 e = xf_point(Mq, Q[k - 1].local_position);
        CHECK(dist(r2.pos[k], e) < 1e-5f);
    }
}

TEST(m2_reset_list_equals_prewritten_slots_then_saved_reset) {
    Model m = mk(0.0f, 0.0f, N4, 0.25f);
    const std::vector<MiyuraResetPose> P = exact_pose();
    const MiyuraMat4x4 Q3 = mat_translate(0.5f, 1.0f, -0.25f), Q4 = mat_translate(-0.25f, 2.0f, 0.5f);
    Sim A(m, horiz_poses(N4, 0.25f)), B(m, hang_poses(N4, 0.25f));
    for (int i = 0; i < 3; ++i) A.step(nullptr);
    for (int i = 0; i < 2; ++i) B.step(nullptr);
    B.step([&](Frame& f, int) {
        f.in.pause = 1;
        f.parents[0] = Q3;
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = P;
    });
    Snap a = A.step([&](Frame& f, int) {
        f.parents[0] = Q4;
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = P;
    });
    Snap b = B.step([&](Frame& f, int) {
        f.parents[0] = Q4;
        f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
    });
    CHECK(same_bytes(a, b));
    CHECK(all_finite(a));
}

TEST(m2_reset_illegal_combinations_rejected_atomically) {
    Model m = mk(0.0f);
    Sim s(m, hang_poses(N4, L1));
    for (int i = 0; i < 3; ++i) s.step(nullptr);
    Snap ref = s.step(nullptr);
    MiyuraStatus st = MIYURA_OK;
    s.step([](Frame& f, int) { f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST; }, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    s.step([](Frame& f, int) { f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST; f.poses[0] = hang_poses(3, L1); }, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    s.step([](Frame& f, int) { f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; f.poses[0] = hang_poses(N4, L1); }, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    s.step([](Frame& f, int) { f.poses[0] = hang_poses(N4, L1); }, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    Sim t(m, hang_poses(N4, L1));
    for (int i = 0; i < 4; ++i) t.step(nullptr);
    Snap a = s.step(nullptr), b = t.step(nullptr);
    CHECK(same_bytes(a, b));
    (void)ref;
}

namespace {
void warm6(Sim& s, Snap* last, Snap* prev = nullptr) {
    for (int i = 0; i < 6; ++i) {
        Snap x = s.step(nullptr);
        if (prev) *prev = *last;
        *last = x;
    }
}
}

TEST(m2_pause_reset_does_not_advance) {
    Model m = mk(0.0f);
    const auto start = horiz_poses(N4, L1);
    Sim A(m, start), B(m, start), C(m, start), D(m, start), F(m, start);
    Snap la, lb, lc, ld, lf;
    warm6(A, &la); warm6(B, &lb); warm6(C, &lc); warm6(D, &ld); warm6(F, &lf);
    CHECK(same_bytes(la, lb) && same_bytes(la, lc) && same_bytes(la, ld) && same_bytes(la, lf));
    Snap a = A.step([](Frame& f, int) { f.in.pause = 1; f.in.dt = 1.0f; });
    Snap b = B.step([](Frame& f, int) { f.in.pause = 1; f.in.dt = 1.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; });
    Snap c = C.step([](Frame& f, int) { f.in.pause = 0; f.in.dt = 0.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; });
    Snap d = D.step([](Frame& f, int) { f.in.pause = 0; f.in.dt = 1.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; });
    Snap e = F.step([](Frame& f, int) { f.in.pause = 0; f.in.dt = -0.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; });
    std::printf("  move vs previous frame: pause %.3g, pause+reset %.3g, dt0+reset %.3g, advance+reset %.3g\n", max_move(a, la),
                max_move(b, la), max_move(c, la), max_move(d, la));
    CHECK(same_pos_bits(a, la));
    CHECK(max_move(b, la) < 1e-5f);
    CHECK(max_move(d, la) > 1e-3f);
    CHECK(max_move(d, la) > 100.0f * max_move(b, la));
    CHECK(same_bytes(b, c));
    CHECK(same_bytes(c, e));
    CHECK(all_finite(b) && all_finite(d));
    Snap b2 = B.step([](Frame& f, int) { f.in.pause = 1; f.in.dt = 1.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; });
    CHECK(max_move(b2, b) < 1e-5f);
    Snap a8 = A.step(nullptr);
    Snap b8 = B.step(nullptr);
    const float mv_keep = max_move(a8, a), mv_zero = max_move(b8, b2);
    std::printf("  next-frame move: pause-only %.5f, pause+reset %.5f\n", mv_keep, mv_zero);
    CHECK(mv_keep > 1e-3f);
    CHECK(mv_zero < 0.25f * mv_keep);
}

TEST(m2_dt_half_vs_one_finite_and_different) {
    Model m = mk(0.0f);
    Sim A(m, horiz_poses(N4, L1)), B(m, horiz_poses(N4, L1));
    Snap a, b;
    for (int i = 0; i < 12; ++i) {
        a = A.step([](Frame& f, int) { f.in.dt = 0.5f; });
        b = B.step([](Frame& f, int) { f.in.dt = 1.0f; });
        CHECK(all_finite(a) && all_finite(b));
    }
    CHECK(!same_pos_bits(a, b));
    CHECK(max_move(a, b) > 1e-4f);
}

namespace {
struct McResult {
    Snap f5, f6;
};
McResult mc_run(float static_mc, float ovr, bool ovr_all_frames = true, int hold = 5) {
    Model m = mk(0.0f, static_mc);
    Sim s(m, hang_poses(N4, L1));
    McResult r;
    for (int i = 1; i <= 6; ++i) {
        Snap x = s.step([&](Frame& f, int n) {
            f.parents[0] = mat_translate(n > hold ? 0.5f : 0.0f, 1.0f, 0.0f);
            if (ovr_all_frames || n == hold + 1) f.ctl[0].move_cancel_override = ovr;
        });
        if (i == hold) r.f5 = x;
        if (i == hold + 1) r.f6 = x;
    }
    return r;
}
}

TEST(m2_move_cancel_static_follows_parent_shift) {
    McResult r0 = mc_run(0.0f, 0.0f), r1 = mc_run(1.0f, 0.0f), rh = mc_run(0.5f, 0.0f);
    const float noise = max_local_move(mc_run(0.0f, 0.0f, true, 5).f5, mc_run(0.0f, 0.0f, true, 4).f5);
    const float m0 = max_local_move(r0.f5, r0.f6), m1 = max_local_move(r1.f5, r1.f6), mh = max_local_move(rh.f5, rh.f6);
    std::printf("  local move: mc=0 %.5f, mc=0.5 %.5f, mc=1 %.5f (rest drift %.6f)\n", m0, mh, m1, noise);
    CHECK(m0 > 0.05f);
    CHECK(m1 < 0.01f);
    CHECK(m1 < 0.2f * m0);
    CHECK(mh < m0 && mh > m1);
    CHECK(r1.f6.pos[0].x == 0.5f);
    CHECK(r1.f6.pos[N4 - 1].x > 0.45f);
}

TEST(m2_move_cancel_override_semantics) {
    McResult o0 = mc_run(-1.0f, 0.0f), o1 = mc_run(-1.0f, 1.0f), s0 = mc_run(0.0f, 0.0f), s1 = mc_run(1.0f, 0.0f);
    CHECK(!same_bytes(o0.f6, o1.f6));
    CHECK(same_bytes(o1.f5, s1.f5) && same_bytes(o1.f6, s1.f6));
    CHECK(same_bytes(o0.f5, s0.f5) && same_bytes(o0.f6, s0.f6));
    CHECK(max_local_move(o1.f5, o1.f6) < 0.01f);
    CHECK(max_local_move(o0.f5, o0.f6) > 0.05f);
    McResult oh = mc_run(-1.0f, 0.5f);
    const float mh = max_local_move(oh.f5, oh.f6);
    CHECK(mh < max_local_move(o0.f5, o0.f6) && mh > max_local_move(o1.f5, o1.f6));
    McResult p = mc_run(0.3f, 1.0f);
    CHECK(same_bytes(p.f5, s1.f5) && same_bytes(p.f6, s1.f6));
    McResult q0 = mc_run(0.3f, 0.0f), q1 = mc_run(0.3f, 0.7f);
    CHECK(same_bytes(q0.f6, q1.f6));
    McResult only = mc_run(-1.0f, 1.0f, false);
    CHECK(max_move(only.f6, o1.f6) < 1e-4f);
}

TEST(m2_composite_sequence_bitwise_repeatable) {
    auto go = []() {
        Model m = mk(0.8f, -1.0f);
        Sim s(m, horiz_poses(N4, L1));
        std::vector<uint8_t> all;
        for (int i = 1; i <= 60; ++i) {
            Snap x = s.step([&](Frame& f, int n) {
                f.parents[0] = mat_rot_z(0.3 * std::sin(0.2 * n), 0.1f * static_cast<float>(std::sin(0.13 * n)), 1.0f, 0.0f);
                f.in.role_wind = v3(0.004f * static_cast<float>(std::sin(0.3 * n)), 0.0f, 0.002f);
                if (n % 7 == 0) { f.ctl[0].has_wind_override = 1; f.ctl[0].wind_override = v3(0.0f, 0.0f, -0.006f); }
                if (n % 5 == 0) f.forces[0] = std::vector<MiyuraVec3>(N4 - 1, v3(0.01f, 0.0f, 0.0f));
                f.ctl[0].move_cancel_override = (n % 3 == 0) ? 1.0f : 0.25f;
                if (n == 30) { f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST; f.poses[0] = hang_poses(N4, L1); }
                if (n == 40) f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
                if (n == 41) { f.in.pause = 1; }
                if (n == 42) { f.in.dt = 0.0f; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; }
                if (n >= 50) f.in.dt = 0.5f;
            });
            CHECK(all_finite(x));
            all.insert(all.end(), x.bytes.begin(), x.bytes.end());
        }
        return all;
    };
    long where = 0;
    CHECK(tfw::run_twice_identical(go, &where));
}

TEST(m2_read_output_matches_last_step) {
    Model m = mk(1.0f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    Frame f = make_frame(m, 1, 1.0f);
    f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
    f.poses[0] = hang_poses(N4, L1);
    f.in.role_wind = v3(0.01f, 0, 0);
    f.finalize();
    Output o(N4, 0), r(N4, 0);
    CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
    CHECK_EQ(miyura_read_output(inst, &r.out), MIYURA_OK);
    CHECK(o.bytes() == r.bytes());
    miyura_destroy(inst);
}

TFW_MAIN()
