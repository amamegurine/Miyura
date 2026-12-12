// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// （/ 风-D1）：宿主固定物理时间栅格。
//   1. GRID_STEP：每次调用恰为一个参考步；与 dt_seconds 无关；ref_hz=1、dt=1 时与旧路径逐位相同
//   2. 标志校验：GRID_STEP 只允许策略 1；未知位仍报 BAD_FLAGS
//   3. WIND_PER_SECOND：step_scale=1 与旧 wind_sample 逐位相同；F=60 与旧模式逐位相同；F=120 偶数序号与 F=60 同位置
//   4. online / offline / 分段烘焙与快照缓存重演在栅格模式下逐位一致
//   5. 栅格模式帧循环零堆分配
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

#if defined(_WIN32)
#  include <malloc.h>
#endif

#include "context.h"
#include "rig_synth.h"
#include "session.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"
#include "wind.h"

namespace {
thread_local bool g_track = false;
thread_local size_t g_cnt = 0;
void* raw_alloc(size_t sz) {
    if (g_track) ++g_cnt;
    size_t n = sz == 0 ? 1 : sz;
#if defined(_WIN32)
    return _aligned_malloc(n, 16);
#else
    return std::malloc(n);
#endif
}
void raw_free(void* p) noexcept {
    if (!p) return;
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}
}  // namespace
void* operator new(std::size_t sz) {
    if (void* p = raw_alloc(sz)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz) {
    if (void* p = raw_alloc(sz)) return p;
    throw std::bad_alloc();
}
void operator delete(void* p) noexcept { raw_free(p); }
void operator delete[](void* p) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t) noexcept { raw_free(p); }

using rs::new_err;
using namespace miyura_rig;

namespace {
constexpr uint32_t GRID = MIYURA_RIG_FRAME_FLAG_GRID_STEP, WSEC = MIYURA_RIG_FRAME_FLAG_WIND_PER_SECOND,
                   TURB = MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE;
constexpr double kPi = 3.14159265358979323846;

struct GridRig {
    rs::Ctx ctx;
    rs::Synth syn;
    GridRig() {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 3; ++i) {
            double a = 2.0 * kPi * i / 3.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
    uint32_t nb() const { return static_cast<uint32_t>(syn.bones.size()); }
    // 解析驱动：父骨按物理时刻 t（秒）做正弦平移，与帧率无关
    std::vector<double> mats_at(double t) const {
        std::vector<double> out = syn.mats;
        double tx = 0.05 * std::sin(2.0 * kPi * 1.5 * t), tz = 0.03 * std::cos(2.0 * kPi * 0.7 * t);
        for (size_t b = 0; b < syn.bones.size(); ++b) {
            out[b * 16 + 3] += tx;
            out[b * 16 + 11] += tz;
        }
        return out;
    }
};

MiyuraRigSessionConfig cfg_of(uint32_t policy, float ref_hz = 60.0f, uint32_t disc = MIYURA_RIG_DISCONTINUITY_RESET) {
    MiyuraRigSessionConfig c{};
    c.struct_size = sizeof c;
    CHECK(miyura_rig_session_config_default(&c) == MIYURA_RIG_OK);
    c.time_policy = policy;
    c.ref_frame_rate_hz = ref_hz;
    c.discontinuity_policy = disc;
    if (disc == MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE) {
        c.snapshot_interval = 4;
        c.max_snapshots = 8;
        c.history_capacity = 64;
    }
    return c;
}

MiyuraRigFrameInfo fi_of(int64_t f, float dt, uint32_t flags) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.flags = flags | MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE;
    fi.frame_index = f;
    fi.dt_seconds = dt;
    fi.time_scale = 1.0f;
    fi.global_wind[0] = 0.2f;
    fi.global_wind[2] = -0.1f;
    fi.blend_weight = 1.0f;
    return fi;
}

struct Run {
    std::vector<float> q, p;
    uint32_t nout = 0;
};

Run bake(const GridRig& g, const MiyuraRigSessionConfig& cfg, uint32_t flags, float dt, uint32_t n, double tstep) {
    MiyuraRigSession* s = nullptr;
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &cfg, &s, &err) == MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    Run r;
    r.nout = si.output_bone_count;
    r.q.resize(size_t(n) * r.nout * 4);
    r.p.resize(size_t(n) * r.nout * 3);
    std::vector<double> m(size_t(n) * g.nb() * 16);
    std::vector<MiyuraRigFrameInfo> fi(n);
    for (uint32_t i = 0; i < n; ++i) {
        auto mm = g.mats_at(double(i) * tstep);
        std::memcpy(&m[size_t(i) * g.nb() * 16], mm.data(), g.nb() * 16 * sizeof(double));
        fi[i] = fi_of(i, dt, flags);
    }
    CHECK(miyura_rig_session_bake_offline(s, m.data(), nullptr, fi.data(), n, r.q.data(), r.p.data(), nullptr, &err) ==
          MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);
    return r;
}
bool same(const Run& a, const Run& b) {
    return a.q.size() == b.q.size() && std::memcmp(a.q.data(), b.q.data(), a.q.size() * 4) == 0 &&
           std::memcmp(a.p.data(), b.p.data(), a.p.size() * 4) == 0;
}
}  // namespace

TEST(grid_step_is_unit_step_independent_of_dt_seconds) {
    GridRig g;
    const uint32_t N = 24;
    // 栅格模式：dt_seconds 只校验，不参与；24 / 120 fps 与 0 的 dt 得到同样的核心状态
    Run a = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), GRID | TURB | WSEC, 1.0f / 24.0f, N, 1.0 / 60.0);
    Run b = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), GRID | TURB | WSEC, 1.0f / 120.0f, N, 1.0 / 60.0);
    Run c = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), GRID | TURB | WSEC, 0.0f, N, 1.0 / 60.0);
    CHECK(same(a, b));
    CHECK(same(a, c));
    // ref_hz=1、dt=1 s：旧路径 core_dt = 1*1 = 1，应与栅格逐位相同（无风）
    Run d = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 1.0f), GRID, 1.0f, N, 1.0 / 60.0);
    Run e = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 1.0f), 0, 1.0f, N, 1.0 / 60.0);
    CHECK(same(d, e));
    // 状态确实在运动（防止全零通过）
    float mx = 0;
    for (float v : a.q) mx = std::fmax(mx, std::fabs(v));
    CHECK(mx > 0.5f);
}

TEST(grid_flag_validation) {
    GridRig g;
    MiyuraRigError err = new_err();
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSessionConfig c = cfg_of(pol);
        if (pol == MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT) {
            c.fixed_step_ref_frames = 0;
            c.max_substeps = 1;
            c.max_variable_step_ref_frames = 4.0f;
        }
        MiyuraRigSession* s = nullptr;
        CHECK(miyura_rig_session_create(g.ctx.c, &c, &s, &err) == MIYURA_RIG_OK);
        auto m = g.mats_at(0.0);
        MiyuraRigFrameInfo fi = fi_of(0, 0.0166f, GRID);
        std::vector<float> q(64 * 4), p(64 * 3);
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, q.data(), p.data(), nullptr, &err) ==
              MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(err.code == MIYURA_RIG_CODE_BAD_FLAGS);
        // WIND_PER_SECOND 在任何策略下都合法
        fi = fi_of(0, 0.0166f, WSEC | TURB);
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, q.data(), p.data(), nullptr, &err) == MIYURA_RIG_OK);
        fi = fi_of(1, 0.0166f, 32u);
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, q.data(), p.data(), nullptr, &err) ==
              MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(err.code == MIYURA_RIG_CODE_BAD_FLAGS);
        miyura_rig_session_destroy(s);
    }
}

TEST(wind_per_second_scaling) {
    WindParams p;
    p.seed = 42;
    p.frequency = 0.04f;
    p.amplitude = 1.0f;
    p.sync = 0.5f;
    const float base[3] = {0.1f, 0, -0.1f};
    // step_scale = 1 与旧函数逐位相同
    for (uint32_t c : {0u, 3u, 11u})
        for (uint32_t f : {0u, 1u, 77u, 5000u}) {
            float a[3], b[3];
            wind_sample(p, c, f, base, a);
            wind_sample_k(p, c, f, 1.0f, base, b);
            CHECK(std::memcmp(a, b, 12) == 0);
        }
    // F=120 的第 2n 格与 F=60 的第 n 格位置相同（60/120 = 0.5 精确）；F=30 的第 n 格与 F=60 的第 2n 格相同
    for (uint32_t n = 0; n < 200; n += 7)
        for (uint32_t c : {0u, 5u}) {
            float a[3], b[3], d[3], e[3];
            wind_sample_k(p, c, n, 1.0f, base, a);
            wind_sample_k(p, c, 2 * n, kWindPresetRefHz / 120.0f, base, b);
            CHECK(std::memcmp(a, b, 12) == 0);
            wind_sample_k(p, c, n, kWindPresetRefHz / 30.0f, base, d);
            wind_sample_k(p, c, 2 * n, 1.0f, base, e);
            CHECK(std::memcmp(d, e, 12) == 0);
        }
    // 会话级：F=60 时 WIND_PER_SECOND 与旧模式逐位相同；F=120 时旧模式（格/帧）与秒制不同
    GridRig g;
    Run a = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), TURB, 1.0f / 60.0f, 40, 1.0 / 60.0);
    Run b = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY), TURB | WSEC, 1.0f / 60.0f, 40, 1.0 / 60.0);
    CHECK(same(a, b));
    Run c = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 120.0f), TURB | WSEC, 1.0f / 120.0f, 40, 1.0 / 120.0);
    Run d = bake(g, cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 120.0f), TURB, 1.0f / 120.0f, 40, 1.0 / 120.0);
    CHECK(!same(c, d));
}

TEST(grid_online_offline_chunked_and_cache_replay_identical) {
    GridRig g;
    const uint32_t N = 20, nb = g.nb();
    const uint32_t fl = GRID | TURB | WSEC;
    MiyuraRigSessionConfig cfg = cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 60.0f);
    Run off = bake(g, cfg, fl, 0.01f, N, 1.0 / 60.0);
    MiyuraRigSession *s_on = nullptr, *s_chk = nullptr, *s_cache = nullptr;
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &cfg, &s_on, &err) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(g.ctx.c, &cfg, &s_chk, &err) == MIYURA_RIG_OK);
    MiyuraRigSessionConfig cc = cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, 60.0f, MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE);
    CHECK(miyura_rig_session_create(g.ctx.c, &cc, &s_cache, &err) == MIYURA_RIG_OK);
    const uint32_t no = off.nout;
    Run on, chk;
    on.q.resize(N * no * 4);
    on.p.resize(N * no * 3);
    chk.q = on.q;
    chk.p = on.p;
    std::vector<double> m(size_t(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        auto mm = g.mats_at(double(i) / 60.0);
        std::memcpy(&m[size_t(i) * nb * 16], mm.data(), nb * 16 * 8);
        fi[i] = fi_of(i, 0.01f, fl);
    }
    for (uint32_t i = 0; i < N; ++i)
        CHECK(miyura_rig_session_step_online(s_on, &m[size_t(i) * nb * 16], nullptr, &fi[i], &on.q[i * no * 4],
                                             &on.p[i * no * 3], nullptr, &err) == MIYURA_RIG_OK);
    uint32_t o = 0;
    for (uint32_t cnt : {3u, 7u, 10u}) {
        CHECK(miyura_rig_session_bake_offline(s_chk, &m[size_t(o) * nb * 16], nullptr, &fi[o], cnt, &chk.q[o * no * 4],
                                              &chk.p[o * no * 3], nullptr, &err) == MIYURA_RIG_OK);
        o += cnt;
    }
    CHECK(same(off, on));
    CHECK(same(off, chk));
    // 快照缓存：顺序到 N-1，再回跳到第 9 帧（重演），结果与顺序结果逐位相同
    std::vector<float> q(no * 4), p(no * 3);
    for (uint32_t i = 0; i < N; ++i)
        CHECK(miyura_rig_session_step_online(s_cache, &m[size_t(i) * nb * 16], nullptr, &fi[i], q.data(), p.data(),
                                             nullptr, &err) == MIYURA_RIG_OK);
    MiyuraRigFrameStats st{};
    st.struct_size = sizeof st;
    CHECK(miyura_rig_session_step_online(s_cache, &m[9 * nb * 16], nullptr, &fi[9], q.data(), p.data(), &st, &err) ==
          MIYURA_RIG_OK);
    CHECK(st.replayed_frames > 0u);
    CHECK(std::memcmp(q.data(), &off.q[9 * no * 4], no * 16) == 0);
    CHECK(std::memcmp(p.data(), &off.p[9 * no * 3], no * 12) == 0);
    miyura_rig_session_destroy(s_on);
    miyura_rig_session_destroy(s_chk);
    miyura_rig_session_destroy(s_cache);
}

TEST(grid_zero_heap_allocation) {
    GridRig g;
    const uint32_t N = 12, nb = g.nb();
    MiyuraRigSessionConfig cfg = cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_create(g.ctx.c, &cfg, &s, &err) == MIYURA_RIG_OK);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    std::vector<double> m(size_t(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fi(N);
    for (uint32_t i = 0; i < N; ++i) {
        auto mm = g.mats_at(double(i) / 60.0);
        std::memcpy(&m[size_t(i) * nb * 16], mm.data(), nb * 16 * 8);
        fi[i] = fi_of(i, 0.01f, GRID | TURB | WSEC);
    }
    std::vector<float> q(N * si.output_bone_count * 4), p(N * si.output_bone_count * 3);
    MiyuraRigFrameStats st{};
    st.struct_size = sizeof st;
    g_cnt = 0;
    g_track = true;
    MiyuraRigStatus rc =
        miyura_rig_session_bake_offline(s, m.data(), nullptr, fi.data(), N, q.data(), p.data(), &st, &err);
    g_track = false;
    CHECK(rc == MIYURA_RIG_OK);
    CHECK(g_cnt == 0u);
    miyura_rig_session_destroy(s);
}

TFW_MAIN()
