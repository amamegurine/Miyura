// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 帧级会话层测试：
//   1. 零堆分配可计数证明（MANUAL_ONLY 全链路 alloc_count == 0；策略 2/3 alloc_count == 调用 miyura_advance_time 次数）
//   2. 多会话多线程并发（与单线程逐位一致）
//   3. step_online / 一次性 bake_offline / 分段 bake_offline 三者逐位一致
//   4. 快照缓存跳帧回放与顺序播放逐位一致（含越界报错、FORCE_RESET 恢复、RESET 策略）
//   5. Blender 预置 vs UE5 预置（含大参考原点双精度单次舍入）物理逐位一致与局部骨位姿还原
//   6. 混合权重 w=0/0.5/1、时间倍率 0(冻结)/0.5/2.0、错误原子回滚、update_params 校验与端到端烘焙
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <new>
#include <thread>
#include <vector>

#if defined(_WIN32)
#  include <malloc.h>
#endif

#include "context.h"
#include "rig_synth.h"
#include "session.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

// ------------------------------------------------------------------ 全局堆分配计数器（线程局部，不干扰多线程）
namespace {
thread_local bool g_track_allocs = false;
thread_local size_t g_alloc_count = 0;

void* raw_alloc(size_t sz, size_t align) {
    if (g_track_allocs) ++g_alloc_count;
    size_t n = sz == 0 ? 1 : sz;
#if defined(_WIN32)
    return _aligned_malloc(n, align < 16 ? 16 : align);
#else
    if (align <= alignof(std::max_align_t)) return std::malloc(n);
    size_t rem = n % align;
    if (rem != 0) n += align - rem;
    return std::aligned_alloc(align, n);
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

struct AllocScope {
    size_t start = 0;
    explicit AllocScope() : start(g_alloc_count) {
        g_alloc_count = 0;
        g_track_allocs = true;
    }
    ~AllocScope() { g_track_allocs = false; }
    size_t count() const { return g_alloc_count; }
};
}  // namespace

void* operator new(std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new(std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}
void* operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}

void operator delete(void* p) noexcept { raw_free(p); }
void operator delete[](void* p) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t) noexcept { raw_free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }

using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

// 构建标准合成场景（含裙摆、马尾、分支、拓扑兜底、5 种碰撞体）
struct TestRig {
    rs::Ctx ctx;
    rs::Synth syn;
    int ref = 0, hips = 0, spine = 0, head = 0;

    explicit TestRig(bool with_colliders = true) {
        ctx.conv_identity();
        ctx.load_rules_file();
        std::string pj = rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json");
        ctx.load_presets(pj);
        build_bones(with_colliders);
    }

    void build_bones(bool with_colliders) {
        ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int i = 0; i < 4; ++i) {
            double a = 2.0 * kPi * i / 4.0;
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
        {
            double dn[3] = {0, -1, 0};
            double h[3] = {0.15, 1.55, 0};
            int p = head;
            for (int k = 0; k < 4; ++k) {
                std::string nm = "ponytail_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.1);
                h[1] -= 0.1;
            }
        }
        ctx.skeleton(syn);
        ctx.accept_suggestions();
        ctx.discover_group();
        if (with_colliders) {
            MiyuraRigColliderPrim col[2]{};
            col[0].shape = MIYURA_RIG_SHAPE_SPHERE;
            col[0].bone_a = static_cast<uint32_t>(head);
            col[0].bone_b = MIYURA_RIG_BONE_NONE;
            col[0].group = MIYURA_RIG_GROUP_UNSPECIFIED;
            col[0].radius = 0.1;
            col[0].point_a[0] = 0.1;
            col[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
            col[1].bone_a = static_cast<uint32_t>(hips);
            col[1].bone_b = static_cast<uint32_t>(spine);
            col[1].group = MIYURA_RIG_GROUP_UNSPECIFIED;
            col[1].radius = 0.1;
            col[1].point_b[0] = 0.3;
            MiyuraRigError e = new_err();
            CHECK(miyura_rig_set_collider_prims(ctx.c, col, 2, &e) == MIYURA_RIG_OK);
            MiyuraRigSelectOptions so{};
            so.struct_size = sizeof so;
            CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        }
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
};

MiyuraRigSessionConfig make_cfg(uint32_t policy, uint32_t discont = MIYURA_RIG_DISCONTINUITY_RESET,
                                uint32_t snap_k = 0, uint32_t snap_cap = 0, uint32_t hist_cap = 0) {
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    cfg.time_policy = policy;
    if (policy == MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT) {
        cfg.fixed_step_ref_frames = 0.0f;
        cfg.max_substeps = 1u;
        cfg.max_variable_step_ref_frames = 4.0f;
    }
    cfg.discontinuity_policy = discont;
    cfg.snapshot_interval = snap_k;
    cfg.max_snapshots = snap_cap;
    cfg.history_capacity = hist_cap;
    return cfg;
}

// 生成带动画平移的骨骼矩阵序列（double 行主序）
void make_anim_matrices(const rs::Synth& syn, int64_t frame, std::vector<double>& out) {
    out = syn.mats;
    double tx = 0.05 * std::sin(0.2 * static_cast<double>(frame));
    double tz = 0.03 * std::cos(0.15 * static_cast<double>(frame));
    for (size_t b = 0; b < syn.bones.size(); ++b) {
        out[b * 16 + 3] += tx;
        out[b * 16 + 11] += tz;
    }
}

MiyuraRigFrameInfo make_finfo(int64_t f, float dt = 1.0f / 60.0f, float w = 1.0f, uint32_t flags = 0,
                              float tscale = 1.0f) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.flags = flags;
    fi.frame_index = f;
    fi.dt_seconds = dt;
    fi.time_scale = tscale;
    fi.global_wind[0] = 0.2f;
    fi.global_wind[1] = 0.0f;
    fi.global_wind[2] = -0.1f;
    fi.blend_weight = w;
    return fi;
}

MiyuraRigSessionInfo query_info(const MiyuraRigSession* s) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    return si;
}

}  // namespace

// ------------------------------------------------------------------ 1. 零堆分配可计数证明
TEST(zero_heap_allocation_proof) {
    TestRig rig;
    const uint32_t nb = static_cast<uint32_t>(rig.syn.bones.size());
    std::vector<double> mats0, mats1;
    make_anim_matrices(rig.syn, 0, mats0);
    make_anim_matrices(rig.syn, 1, mats1);

    // 预备一批离线帧输入（在开启计数前分配）
    const uint32_t N = 12;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, 0.75f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
    }

    // 1A. MANUAL_ONLY：全链路严格 alloc_count == 0
    {
        MiyuraRigSessionConfig cfg =
            make_cfg(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE, 3, 8, 32);
        MiyuraRigSession* sess = nullptr;
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &sess, &err) == MIYURA_RIG_OK && sess);
        MiyuraRigSessionInfo info = query_info(sess);
        std::vector<float> q(info.output_bone_count * 4), p(info.output_bone_count * 3);
        std::vector<float> qa(N * info.output_bone_count * 4), pa(N * info.output_bone_count * 3);
        MiyuraRigFrameStats stats{};
        stats.struct_size = sizeof stats;

        {
            AllocScope sc;
            for (uint32_t i = 0; i < 6; ++i) {
                CHECK(miyura_rig_session_step_online(sess, &all_mats[i * nb * 16], nullptr, &finfos[i], q.data(),
                                                     p.data(), &stats, &err) == MIYURA_RIG_OK);
            }
            // 跳回帧 2（触发缓存加载 + 重演）
            CHECK(miyura_rig_session_step_online(sess, &all_mats[2 * nb * 16], nullptr, &finfos[2], q.data(),
                                                 p.data(), &stats, &err) == MIYURA_RIG_OK);
            CHECK(stats.replayed_frames == 2);
            // 强制重置
            MiyuraRigFrameInfo fr = finfos[3];
            fr.flags |= MIYURA_RIG_FRAME_FLAG_FORCE_RESET;
            CHECK(miyura_rig_session_step_online(sess, &all_mats[3 * nb * 16], nullptr, &fr, q.data(), p.data(),
                                                 &stats, &err) == MIYURA_RIG_OK);
            // 离线烘焙（用另一帧序列接着跑）
            MiyuraRigFrameInfo finfos_seq[4];
            for (uint32_t k = 0; k < 4; ++k) finfos_seq[k] = make_finfo(4 + k, 1.0f / 60.0f, 1.0f);
            CHECK(miyura_rig_session_bake_offline(sess, &all_mats[4 * nb * 16], nullptr, finfos_seq, 4, qa.data(),
                                                  pa.data(), &stats, &err) == MIYURA_RIG_OK);
            // 参数热更新（真实热更新；同一上下文 = 空更新，成功且严格零分配）
            CHECK(miyura_rig_session_update_params(sess, rig.ctx.c, &err) == MIYURA_RIG_OK);
            CHECK(sc.count() == 0);
        }
        miyura_rig_session_destroy(sess);
    }

    // 1B. FIXED_SUBSTEP_INTERP (2) & VARIABLE_DIRECT (3)：
    // 严格断言 total_alloc_count == 实际调用核心 miyura_advance_time 次数（rig 自身附加分配严格为 0）
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSessionConfig cfg = make_cfg(pol, MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE, 4, 8, 32);
        MiyuraRigSession* sess = nullptr;
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &sess, &err) == MIYURA_RIG_OK);
        MiyuraRigSessionInfo info = query_info(sess);
        std::vector<float> q(info.output_bone_count * 4), p(info.output_bone_count * 3);
        std::vector<float> qa(N * info.output_bone_count * 4), pa(N * info.output_bone_count * 3);
        MiyuraRigFrameStats stats{};
        stats.struct_size = sizeof stats;

        // 跑 0..7（8 次步进）
        {
            AllocScope sc;
            for (uint32_t i = 0; i < 8; ++i)
                CHECK(miyura_rig_session_step_online(sess, &all_mats[i * nb * 16], nullptr, &finfos[i], q.data(),
                                                     p.data(), &stats, &err) == MIYURA_RIG_OK);
            CHECK(sc.count() == 0u);  // 已解决，核心 miyura_advance_time 零堆分配
        }
        // 跳回帧 6（最近快照 4 -> 重演 2 帧 + 目标 1 帧 = 3 次 miyura_advance_time）
        {
            AllocScope sc;
            CHECK(miyura_rig_session_step_online(sess, &all_mats[6 * nb * 16], nullptr, &finfos[6], q.data(),
                                                 p.data(), &stats, &err) == MIYURA_RIG_OK);
            CHECK(stats.replayed_frames == 2u);
            CHECK(sc.count() == 0u);  // 同上
        }
        // 离线接续 8..11（4 帧，但从 6 跳到 8 会从快照 8 起始、重演 0 帧，或者先接 7 再 8..11）
        {
            AllocScope sc;
            CHECK(miyura_rig_session_bake_offline(sess, &all_mats[7 * nb * 16], nullptr, &finfos[7], 5, qa.data(),
                                                  pa.data(), &stats, &err) == MIYURA_RIG_OK);
            CHECK(sc.count() == 0u);  // 同上
        }
        // 校验报错路径 & update_params：0 次 miyura_advance_time -> 严格 0 次分配
        {
            std::vector<double> bad = mats0;
            bad[3] = std::nan("");
            AllocScope sc;
            CHECK(miyura_rig_session_step_online(sess, bad.data(), nullptr, &finfos[0], q.data(), p.data(), &stats,
                                                 &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
            CHECK(miyura_rig_session_update_params(sess, rig.ctx.c, &err) == MIYURA_RIG_OK);  // 真实热更新
            CHECK(sc.count() == 0u);
        }
        miyura_rig_session_destroy(sess);
    }
}

// ------------------------------------------------------------------ 2. 三者逐位一致（online / bake / chunked bake）
TEST(online_offline_chunked_bitwise_identical) {
    TestRig rig;
    const uint32_t nb = static_cast<uint32_t>(rig.syn.bones.size());
    const uint32_t N = 20;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, (i % 3 == 0) ? 1.0f : 0.6f,
                               MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
    }

    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT}) {
        MiyuraRigSessionConfig cfg = make_cfg(pol);
        MiyuraRigSession *s_on = nullptr, *s_off = nullptr, *s_chk = nullptr;
        MiyuraRigError err = new_err();
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s_on, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s_off, &err) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s_chk, &err) == MIYURA_RIG_OK);

        const uint32_t nout = query_info(s_on).output_bone_count;
        std::vector<float> q_on(N * nout * 4), p_on(N * nout * 3);
        std::vector<float> q_off(N * nout * 4), p_off(N * nout * 3);
        std::vector<float> q_chk(N * nout * 4), p_chk(N * nout * 3);

        for (uint32_t i = 0; i < N; ++i) {
            CHECK(miyura_rig_session_step_online(s_on, &all_mats[i * nb * 16], nullptr, &finfos[i],
                                                 &q_on[i * nout * 4], &p_on[i * nout * 3], nullptr, &err) ==
                  MIYURA_RIG_OK);
        }
        CHECK(miyura_rig_session_bake_offline(s_off, all_mats.data(), nullptr, finfos.data(), N, q_off.data(),
                                              p_off.data(), nullptr, &err) == MIYURA_RIG_OK);
        // 3 + 7 + 10 切分
        const uint32_t splits[3] = {3, 7, 10};
        uint32_t off = 0;
        for (uint32_t cnt : splits) {
            CHECK(miyura_rig_session_bake_offline(s_chk, &all_mats[off * nb * 16], nullptr, &finfos[off], cnt,
                                                  &q_chk[off * nout * 4], &p_chk[off * nout * 3], nullptr, &err) ==
                  MIYURA_RIG_OK);
            off += cnt;
        }
        CHECK(std::memcmp(q_on.data(), q_off.data(), q_on.size() * sizeof(float)) == 0);
        CHECK(std::memcmp(p_on.data(), p_off.data(), p_on.size() * sizeof(float)) == 0);
        CHECK(std::memcmp(q_on.data(), q_chk.data(), q_on.size() * sizeof(float)) == 0);
        CHECK(std::memcmp(p_on.data(), p_chk.data(), p_on.size() * sizeof(float)) == 0);

        miyura_rig_session_destroy(s_on);
        miyura_rig_session_destroy(s_off);
        miyura_rig_session_destroy(s_chk);
    }
}

// ------------------------------------------------------------------ 3. 多会话多线程并发
TEST(multithread_sessions_bitwise_identical) {
    TestRig rig;
    const uint32_t nb = static_cast<uint32_t>(rig.syn.bones.size());
    const uint32_t N = 30;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
    }

    MiyuraRigSessionConfig cfg = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    MiyuraRigSession* ref_sess = nullptr;
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &ref_sess, nullptr) == MIYURA_RIG_OK);
    const uint32_t nout = query_info(ref_sess).output_bone_count;
    std::vector<float> ref_q(N * nout * 4), ref_p(N * nout * 3);
    CHECK(miyura_rig_session_bake_offline(ref_sess, all_mats.data(), nullptr, finfos.data(), N, ref_q.data(),
                                          ref_p.data(), nullptr, nullptr) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(ref_sess);

    constexpr int kThreads = 4;
    std::vector<std::vector<float>> tq(kThreads, std::vector<float>(N * nout * 4));
    std::vector<std::vector<float>> tp(kThreads, std::vector<float>(N * nout * 3));
    std::vector<int> ok(kThreads, 0);
    std::vector<std::thread> ts;
    for (int t = 0; t < kThreads; ++t) {
        ts.emplace_back([&, t]() {
            MiyuraRigSession* s = nullptr;
            if (miyura_rig_session_create(rig.ctx.c, &cfg, &s, nullptr) != MIYURA_RIG_OK) return;
            bool good = true;
            if (t % 2 == 0) {
                for (uint32_t i = 0; i < N && good; ++i) {
                    good = miyura_rig_session_step_online(s, &all_mats[i * nb * 16], nullptr, &finfos[i],
                                                          &tq[t][i * nout * 4], &tp[t][i * nout * 3], nullptr,
                                                          nullptr) == MIYURA_RIG_OK;
                }
            } else {
                good = miyura_rig_session_bake_offline(s, all_mats.data(), nullptr, finfos.data(), N, tq[t].data(),
                                                       tp[t].data(), nullptr, nullptr) == MIYURA_RIG_OK;
            }
            miyura_rig_session_destroy(s);
            if (good) ok[t] = 1;
        });
    }
    for (auto& th : ts) th.join();
    for (int t = 0; t < kThreads; ++t) {
        CHECK(ok[t] == 1);
        CHECK(std::memcmp(tq[t].data(), ref_q.data(), ref_q.size() * sizeof(float)) == 0);
        CHECK(std::memcmp(tp[t].data(), ref_p.data(), ref_p.size() * sizeof(float)) == 0);
    }
}

// ------------------------------------------------------------------ 4. 快照缓存跳帧回放逐位一致 + RESET 策略 + 越界报错
TEST(snapshot_cache_replay_and_reset_policy) {
    TestRig rig;
    const uint32_t nb = static_cast<uint32_t>(rig.syn.bones.size());
    const uint32_t N = 40;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
    }

    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY}) {
        MiyuraRigSessionConfig cfg_seq = make_cfg(pol);
        MiyuraRigSessionConfig cfg_cache = make_cfg(pol, MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE, 5, 16, 64);

        MiyuraRigSession *s_seq = nullptr, *s_cache = nullptr;
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg_seq, &s_seq, nullptr) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg_cache, &s_cache, nullptr) == MIYURA_RIG_OK);

        const uint32_t nout = query_info(s_seq).output_bone_count;
        std::vector<float> ref_q(N * nout * 4), ref_p(N * nout * 3);
        CHECK(miyura_rig_session_bake_offline(s_seq, all_mats.data(), nullptr, finfos.data(), N, ref_q.data(),
                                              ref_p.data(), nullptr, nullptr) == MIYURA_RIG_OK);

        std::vector<float> q(nout * 4), p(nout * 3);
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        MiyuraRigError err = new_err();

        auto check_frame = [&](uint32_t f, uint32_t expected_replay) {
            CHECK(miyura_rig_session_step_online(s_cache, &all_mats[f * nb * 16], nullptr, &finfos[f], q.data(),
                                                 p.data(), &st, &err) == MIYURA_RIG_OK);
            CHECK(st.replayed_frames == expected_replay);
            CHECK(std::memcmp(q.data(), &ref_q[f * nout * 4], nout * 4 * sizeof(float)) == 0);
            CHECK(std::memcmp(p.data(), &ref_p[f * nout * 3], nout * 3 * sizeof(float)) == 0);
        };

        // 0..19 -> 跳回 7 -> 前进到 15 -> 跳回 3 -> 步进到 25 -> 跳回 0 -> 跳到 30 (接续至 39)
        for (uint32_t i = 0; i <= 19; ++i) check_frame(i, 0u);
        check_frame(7u, 2u);    // 最近快照 5 -> 重演 5, 6
        check_frame(15u, 0u);   // 最近快照 15 -> 重演 0
        check_frame(3u, 3u);    // 最近快照 0 -> 重演 0, 1, 2
        for (uint32_t i = 4; i <= 25; ++i) check_frame(i, 0u);
        check_frame(0u, 0u);    // 跳回 0 帧：最近快照 0，重演 0 帧
        for (uint32_t i = 1; i <= 39; ++i) check_frame(i, 0u);

        MiyuraRigSessionInfo si = query_info(s_cache);
        CHECK(si.has_stepped == 1u && si.last_frame_index == 39 && si.cache_min_frame == 0 && si.cache_max_frame == 39);

        miyura_rig_session_destroy(s_seq);
        miyura_rig_session_destroy(s_cache);
    }

    // 越界缓存报错与 FORCE_RESET 重新锚定
    {
        MiyuraRigSessionConfig cfg_small = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                                                    MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE, 4, 3, 12);
        MiyuraRigSession* s = nullptr;
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg_small, &s, nullptr) == MIYURA_RIG_OK);
        const uint32_t nout = query_info(s).output_bone_count;
        std::vector<float> q(nout * 4), p(nout * 3);
        MiyuraRigError err = new_err();
        for (uint32_t i = 0; i < 20; ++i) {
            CHECK(miyura_rig_session_step_online(s, &all_mats[i * nb * 16], nullptr, &finfos[i], q.data(), p.data(),
                                                 nullptr, &err) == MIYURA_RIG_OK);
        }
        MiyuraRigSessionInfo si = query_info(s);
        CHECK(si.cache_min_frame >= 8 && si.cache_max_frame == 19);

        // 跳回被驱逐的帧 2（未置 FORCE_RESET）-> MIYURA_RIG_ERR_CACHE_MISS，不改写输出与核心状态
        std::vector<float> keep_q(nout * 4, 123.0f);
        CHECK(miyura_rig_session_step_online(s, &all_mats[2 * nb * 16], nullptr, &finfos[2], keep_q.data(), nullptr,
                                             nullptr, &err) == MIYURA_RIG_ERR_CACHE_MISS);
        CHECK(err.code == MIYURA_RIG_CODE_CACHE_MISS && err.frame_index == 2);
        CHECK(keep_q[0] == 123.0f);
        // 向前跳到未曾模拟过的帧 25（> cache_max + 1）-> 同样报错
        CHECK(miyura_rig_session_step_online(s, &all_mats[25 * nb * 16], nullptr, &finfos[25], keep_q.data(), nullptr,
                                             nullptr, &err) == MIYURA_RIG_ERR_CACHE_MISS);
        CHECK(query_info(s).last_frame_index == 19);
        // 显式置 FORCE_RESET 跳到帧 2 -> 重置并重新锚定缓存
        MiyuraRigFrameInfo fr = finfos[2];
        fr.flags |= MIYURA_RIG_FRAME_FLAG_FORCE_RESET;
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        CHECK(miyura_rig_session_step_online(s, &all_mats[2 * nb * 16], nullptr, &fr, q.data(), p.data(), &st,
                                             &err) == MIYURA_RIG_OK);
        CHECK(st.reset_triggered == 1u);
        si = query_info(s);
        CHECK(si.cache_min_frame == 2 && si.cache_max_frame == 2 && si.last_frame_index == 2);
        miyura_rig_session_destroy(s);
    }

    // RESET 策略：跳帧 / 倒放 / 同帧重播触发重置，跳回 0 与首次第 0 帧逐位一致
    {
        MiyuraRigSessionConfig cfg_r = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_DISCONTINUITY_RESET);
        MiyuraRigSession* s = nullptr;
        CHECK(miyura_rig_session_create(rig.ctx.c, &cfg_r, &s, nullptr) == MIYURA_RIG_OK);
        const uint32_t nout = query_info(s).output_bone_count;
        std::vector<float> q0(nout * 4), q(nout * 4);
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        CHECK(miyura_rig_session_step_online(s, &all_mats[0], nullptr, &finfos[0], q0.data(), nullptr, &st,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(st.reset_triggered == 1u);
        for (uint32_t i = 1; i <= 5; ++i) {
            CHECK(miyura_rig_session_step_online(s, &all_mats[i * nb * 16], nullptr, &finfos[i], q.data(), nullptr,
                                                 &st, nullptr) == MIYURA_RIG_OK);
            CHECK(st.reset_triggered == 0u);
        }
        // 同帧重播 5 -> 5
        CHECK(miyura_rig_session_step_online(s, &all_mats[5 * nb * 16], nullptr, &finfos[5], q.data(), nullptr, &st,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(st.reset_triggered == 1u);
        // 跳跃 5 -> 10
        CHECK(miyura_rig_session_step_online(s, &all_mats[10 * nb * 16], nullptr, &finfos[10], q.data(), nullptr, &st,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(st.reset_triggered == 1u);
        // 倒放回第 0 帧：输出与首帧逐位一致
        CHECK(miyura_rig_session_step_online(s, &all_mats[0], nullptr, &finfos[0], q.data(), nullptr, &st,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(st.reset_triggered == 1u);
        CHECK(std::memcmp(q.data(), q0.data(), q0.size() * sizeof(float)) == 0);
        miyura_rig_session_destroy(s);
    }
}

// ------------------------------------------------------------------ 5. Blender 预置 vs UE5 预置逐位一致
namespace {

// 已知核心空间行主序 4x4 -> 宿主空间列主序（元素类型 float 或 double）
template <typename T>
void write_host_matrix(const MiyuraRigHostConvention& hc, const double core_rm[16], bool apply_origin_scale,
                       std::vector<T>& dst) {
    // core_rm = [R_c | t_c]; host: R_h = S^T R_c S, t_h = origin + S^T t_c / unit_scale
    int perm[3]{}, sign[3]{};
    for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k)
            if (hc.axis_map[3 * j + k] != 0.0) {
                perm[j] = k;
                sign[j] = hc.axis_map[3 * j + k] > 0.0 ? 1 : -1;
            }
    double Th[4][4]{};
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            double v = core_rm[4 * j + l];
            Th[perm[j]][perm[l]] = (sign[j] * sign[l] > 0) ? v : -v;
        }
    for (int j = 0; j < 3; ++j) {
        double v = sign[j] > 0 ? core_rm[4 * j + 3] : -core_rm[4 * j + 3];
        if (apply_origin_scale) Th[perm[j]][3] = hc.reference_origin[perm[j]] + v / hc.unit_scale;
        else Th[perm[j]][3] = v / hc.unit_scale;
    }
    Th[3][3] = 1.0;

    T m[16]{};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            size_t idx = (hc.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR) ? (4 * r + c) : (4 * c + r);
            m[idx] = static_cast<T>(Th[r][c]);
        }
    dst.insert(dst.end(), m, m + 16);
}

template <typename T>
void write_host_point(const MiyuraRigHostConvention& hc, const double core_p[3], std::vector<T>& dst) {
    int perm[3]{}, sign[3]{};
    for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k)
            if (hc.axis_map[3 * j + k] != 0.0) {
                perm[j] = k;
                sign[j] = hc.axis_map[3 * j + k] > 0.0 ? 1 : -1;
            }
    double hp[3]{};
    for (int j = 0; j < 3; ++j) {
        double v = sign[j] > 0 ? core_p[j] : -core_p[j];
        hp[perm[j]] = hc.reference_origin[perm[j]] + v / hc.unit_scale;
    }
    for (int k = 0; k < 3; ++k) dst.push_back(static_cast<T>(hp[k]));
}

// 仅在宿主局部空间将“骨段沿 +X”的矩阵右乘旋转置为骨段沿宿主 bone_axis（+Y 或 +X）
void core_bone_frame_for_axis(const double head[3], const double tail[3], uint32_t host_bone_axis_in_core,
                               double out_core[16]) {
    // 构造核心空间正交矩阵，使局部 +X 沿 bone（当 host_bone_axis == +X），或 +Y/+Z 等列对齐
    double x[3] = {tail[0] - head[0], tail[1] - head[1], tail[2] - head[2]};
    double l = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    if (l < 1e-12) { x[0] = 1; x[1] = x[2] = 0; }
    else { x[0] /= l; x[1] /= l; x[2] /= l; }
    double aux[3] = {0, 0, 1};
    if (std::fabs(x[2]) > 0.9) { aux[0] = 1; aux[1] = 0; aux[2] = 0; }
    // right-handed basis (dir, aux x dir, ...)
    double b[3] = {aux[1] * x[2] - aux[2] * x[1], aux[2] * x[0] - aux[0] * x[2], aux[0] * x[1] - aux[1] * x[0]};
    double bl = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    for (int k = 0; k < 3; ++k) b[k] /= bl;
    double c[3] = {x[1] * b[2] - x[2] * b[1], x[2] * b[0] - x[0] * b[2], x[0] * b[1] - x[1] * b[0]};

    std::memset(out_core, 0, 16 * sizeof(double));
    if (host_bone_axis_in_core == 0) {
        // +X 沿骨：col0=x, col1=b, col2=c
        for (int r = 0; r < 3; ++r) {
            out_core[4 * r + 0] = x[r];
            out_core[4 * r + 1] = b[r];
            out_core[4 * r + 2] = c[r];
        }
    } else {
        // 仅用于物理骨骼：使在 Blender 中宿主局部 +Y（对应核心某个轴）沿骨段，同时保持右手 det=+1
        // 简单做法：在 Blender S_bl 下宿主 +Y = 核心 -Z，故绕 Y_core 转 90 度或循环置换列 (b, x, -c)
        for (int r = 0; r < 3; ++r) {
            out_core[4 * r + 0] = c[r];
            out_core[4 * r + 1] = x[r];
            out_core[4 * r + 2] = b[r];
        }
    }
    out_core[3] = head[0];
    out_core[7] = head[1];
    out_core[11] = head[2];
    out_core[15] = 1.0;
}

void quat_to_mat3(const float q[4], uint32_t quat_order, double R[3][3]) {
    double w, x, y, z;
    if (quat_order == MIYURA_RIG_QUAT_WXYZ) { w = q[0]; x = q[1]; y = q[2]; z = q[3]; }
    else { x = q[0]; y = q[1]; z = q[2]; w = q[3]; }
    R[0][0] = 1.0 - 2.0 * (y * y + z * z); R[0][1] = 2.0 * (x * y - w * z); R[0][2] = 2.0 * (x * z + w * y);
    R[1][0] = 2.0 * (x * y + w * z);       R[1][1] = 1.0 - 2.0 * (x * x + z * z); R[1][2] = 2.0 * (y * z - w * x);
    R[2][0] = 2.0 * (x * z - w * y);       R[2][1] = 2.0 * (y * z + w * x);       R[2][2] = 1.0 - 2.0 * (x * x + y * y);
}

}  // namespace

TEST(blender_preset_vs_ue5_preset_bitwise_identical) {
    // 同一 3D 物理场景（选二进制精确坐标与 90 度旋转使 Blender float 与 UE5 double+原点+cm 转换后逐位一致）：
    //   根骨 ref (非物理)：(0, 0, 0) -> (1, 0, 0)
    //   父骨 hips (非物理)：(0, 1, 0) -> (0, 1.25, 0)
    //   物理链 skirt_1：(0.25, 1, 0) -> (0.25, 0.75, 0)
    //   物理链 skirt_2：(0.25, 0.75, 0) -> (0.25, 0.5, 0)
    //   碰撞球体附于 hips
    MiyuraRigHostConvention bl{}, ue{};
    bl.struct_size = sizeof bl;
    ue.struct_size = sizeof ue;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &bl) == MIYURA_RIG_OK);
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_UE5, &ue) == MIYURA_RIG_OK);
    // UE5 设大坐标非零参考原点（在 double 下与 cm 抵消，检验单次舍入）
    ue.reference_origin[0] = 1234567.0;
    ue.reference_origin[1] = -7654321.0;
    ue.reference_origin[2] = 98765.0;

    struct BoneDef { const char* name; int parent; uint32_t flags; double h[3], t[3]; };
    const BoneDef defs[4] = {
        {"ref", -1, MIYURA_RIG_BONE_HAS_ANIMATION, {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}},
        {"hips", 0, MIYURA_RIG_BONE_HAS_ANIMATION, {0.0, 1.0, 0.0}, {0.0, 1.25, 0.0}},
        {"skirt_1", 1, 0, {0.25, 1.0, 0.0}, {0.25, 0.75, 0.0}},
        {"skirt_2", 2, 0, {0.25, 0.75, 0.0}, {0.25, 0.5, 0.0}},
    };

    // 核心空间静止矩阵：外部父与碰撞骨取统一核心世界标架（单位旋转+head平移）；物理骨各自按宿主 bone_axis 朝向骨段
    double rest_core_bl[4][16]{}, rest_core_ue[4][16]{};
    for (int b = 0; b < 4; ++b) {
        if (b < 2) {
            std::memset(rest_core_bl[b], 0, sizeof rest_core_bl[b]);
            rest_core_bl[b][0] = rest_core_bl[b][5] = rest_core_bl[b][10] = rest_core_bl[b][15] = 1.0;
            rest_core_bl[b][3] = defs[b].h[0];
            rest_core_bl[b][7] = defs[b].h[1];
            rest_core_bl[b][11] = defs[b].h[2];
            std::memcpy(rest_core_ue[b], rest_core_bl[b], sizeof rest_core_ue[b]);
        } else {
            // 物理骨按宿主约定各自朝向骨段（Blender：宿主 +Y；UE5：宿主 +X）
            // 对 Blender：核心 (col0,col1,col2) 转回 Blender 宿主后让宿主 +Y 指向 (0,-1,0) 核心方向
            // S_bl: host = (cx, -cz, cy)，故宿主 +Y = 核心 -Z。令核心 -Z 沿 (0,-1,0) -> (col0=(1,0,0), col1=(0,0,-1), col2=(0,1,0))!
            // 对 UE5：S_ue: host = (cx, cz, cy)，宿主 +X = 核心 +X。令核心 +X 沿 (0,-1,0) -> (col0=(0,-1,0), col1=(1,0,0), col2=(0,0,1))!
            core_bone_frame_for_axis(defs[b].h, defs[b].t, 0, rest_core_ue[b]);
            // Blender 物理骨在核心空间使宿主 +Y（= 核心 -Z）沿 (0,-1,0)
            std::memset(rest_core_bl[b], 0, sizeof rest_core_bl[b]);
            rest_core_bl[b][0] = 1.0;   // col0 = (1,0,0) -> bl +X
            rest_core_bl[b][6] = -1.0;  // col1 = (0,0,-1) -> bl +Z
            rest_core_bl[b][9] = 1.0;   // col2 = (0,1,0) -> bl -Y = -(+Y_bl)，所以 bl +Y = (0,-1,0)
            rest_core_bl[b][3] = defs[b].h[0];
            rest_core_bl[b][7] = defs[b].h[1];
            rest_core_bl[b][11] = defs[b].h[2];
            rest_core_bl[b][15] = 1.0;
        }
    }

    auto build_sess = [&](const MiyuraRigHostConvention& hc, const double rest_c[4][16], bool is_ue,
                          MiyuraRigSession** out_s) {
        rs::Ctx cx;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_host_convention(cx.c, &hc, &e) == MIYURA_RIG_OK);
        cx.load_rules_file();
        cx.load_presets(rs::test_presets_json());

        MiyuraRigBoneEntry entries[4]{};
        for (int b = 0; b < 4; ++b) {
            entries[b].name = defs[b].name;
            entries[b].name_len = std::strlen(defs[b].name);
            entries[b].parent = defs[b].parent;
            entries[b].flags = defs[b].flags;
        }
        std::vector<float> mf, hf, tf;
        std::vector<double> md, hd, td;
        for (int b = 0; b < 4; ++b) {
            if (is_ue) {
                write_host_matrix(hc, rest_c[b], true, md);
                write_host_point(hc, defs[b].h, hd);
                write_host_point(hc, defs[b].t, td);
            } else {
                write_host_matrix(hc, rest_c[b], true, mf);
                write_host_point(hc, defs[b].h, hf);
                write_host_point(hc, defs[b].t, tf);
            }
        }
        MiyuraRigSkeletonDesc sd{};
        sd.struct_size = sizeof sd;
        sd.bone_count = 4;
        sd.bones = entries;
        sd.rest_matrices = is_ue ? static_cast<const void*>(md.data()) : static_cast<const void*>(mf.data());
        sd.head_positions = is_ue ? static_cast<const void*>(hd.data()) : static_cast<const void*>(hf.data());
        sd.tail_positions = is_ue ? static_cast<const void*>(td.data()) : static_cast<const void*>(tf.data());
        CHECK(miyura_rig_load_skeleton(cx.c, &sd, &e) == MIYURA_RIG_OK);
        cx.accept_suggestions();
        cx.discover_group();

        // 加一个附在 hips 上的球体碰撞体（局部坐标 0,0,0 -> 两种约定转换后均相同）
        MiyuraRigColliderPrim cp{};
        cp.shape = MIYURA_RIG_SHAPE_SPHERE;
        cp.bone_a = 1;
        cp.bone_b = MIYURA_RIG_BONE_NONE;
        cp.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        cp.radius = is_ue ? 5.0 : 0.05;
        CHECK(miyura_rig_set_collider_prims(cx.c, &cp, 1, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(cx.c, &so, &e) == MIYURA_RIG_OK);

        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        CHECK(miyura_rig_build_model(cx.c, &bo, &e) == MIYURA_RIG_OK);

        MiyuraRigSessionConfig sc = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
        sc.input_space = MIYURA_RIG_INPUT_SPACE_ARMATURE;
        CHECK(miyura_rig_session_create(cx.c, &sc, out_s, &e) == MIYURA_RIG_OK);
        // 函数返回时 cx 析构，同时验证 session 不依赖 ctx 生命周期
    };

    MiyuraRigSession *s_bl = nullptr, *s_ue = nullptr;
    build_sess(bl, rest_core_bl, false, &s_bl);
    build_sess(ue, rest_core_ue, true, &s_ue);

    // 同一 3D 动作：每帧 arm_world 沿核心 X 平移 +0.125*f 米（且在 UE5 含非零大坐标参考原点）
    const uint32_t F = 15;
    const uint32_t nout = query_info(s_bl).output_bone_count;
    CHECK(nout == 2u && query_info(s_ue).output_bone_count == 2u);

    for (uint32_t f = 0; f < F; ++f) {
        double arm_c[16]{};
        arm_c[0] = arm_c[5] = arm_c[10] = arm_c[15] = 1.0;
        arm_c[3] = 0.125 * static_cast<double>(f);
        arm_c[7] = 0.0625 * static_cast<double>(f % 4);
        arm_c[11] = -0.0625 * static_cast<double>(f % 3);

        std::vector<float> arm_bl, mats_bl;
        std::vector<double> arm_ue, mats_ue;
        write_host_matrix(bl, arm_c, true, arm_bl);
        write_host_matrix(ue, arm_c, true, arm_ue);
        for (int b = 0; b < 4; ++b) {
            write_host_matrix(bl, rest_core_bl[b], false, mats_bl);
            write_host_matrix(ue, rest_core_ue[b], false, mats_ue);
        }

        // 风向量同一核心向量 (0.25, 0.0, -0.125) 分别换算回各自宿主空间
        MiyuraRigFrameInfo fi_bl = make_finfo(f, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
        fi_bl.global_wind[0] = 0.25f;
        fi_bl.global_wind[1] = 0.125f;  // bl_y = -core_z = +0.125
        fi_bl.global_wind[2] = 0.0f;    // bl_z = core_y = 0

        MiyuraRigFrameInfo fi_ue = make_finfo(f, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
        fi_ue.global_wind[0] = 0.25f;
        fi_ue.global_wind[1] = -0.125f; // ue_y = core_z = -0.125
        fi_ue.global_wind[2] = 0.0f;    // ue_z = core_y = 0

        float q_bl[8]{}, p_bl[6]{}, q_ue[8]{}, p_ue[6]{};
        MiyuraRigFrameStats st_bl{}, st_ue{};
        st_bl.struct_size = st_ue.struct_size = sizeof st_bl;
        CHECK(miyura_rig_session_step_online(s_bl, mats_bl.data(), arm_bl.data(), &fi_bl, q_bl, p_bl, &st_bl,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(s_ue, mats_ue.data(), arm_ue.data(), &fi_ue, q_ue, p_ue, &st_ue,
                                             nullptr) == MIYURA_RIG_OK);

        // 1) 内部权威核心物理输出位置 & 节点矩阵逐位一致（memcmp == 0）！
        CHECK(std::memcmp(s_bl->core_out_pos.data(), s_ue->core_out_pos.data(),
                          s_bl->core_out_pos.size() * sizeof(MiyuraVec3)) == 0);
        CHECK(std::memcmp(s_bl->core_out_mu.data(), s_ue->core_out_mu.data(),
                          s_bl->core_out_mu.size() * sizeof(MiyuraMat4x4)) == 0);

        // 2) 各自的局部四元数 + 位置通过各自宿主 FK 还原骨段世界姿态与核心 node_positions 一致
        // 验证 UE5 局部输出重建世界矩阵与 s_ue->phys_slot_mats 一致
        double M_hips[16]{};
        M_hips[0] = M_hips[5] = M_hips[10] = M_hips[15] = 1.0;
        M_hips[3] = arm_c[3] + defs[1].h[0];
        M_hips[7] = arm_c[7] + defs[1].h[1];
        M_hips[11] = arm_c[11] + defs[1].h[2];

        double M_cur[16];
        std::memcpy(M_cur, M_hips, sizeof M_cur);
        for (int slot = 0; slot < 2; ++slot) {
            double Rh[3][3], Rc[3][3];
            quat_to_mat3(&q_ue[slot * 4], ue.quat_order, Rh);
            // Rc = S * Rh * S^T
            for (int j = 0; j < 3; ++j)
                for (int l = 0; l < 3; ++l)
                    Rc[j][l] = (s_ue->conv.sign[j] * s_ue->conv.sign[l] > 0)
                                   ? Rh[s_ue->conv.perm[j]][s_ue->conv.perm[l]]
                                   : -Rh[s_ue->conv.perm[j]][s_ue->conv.perm[l]];
            // 本地偏移从 ue cm -> core m
            double lc[3] = {p_ue[slot * 3 + 0] * 0.01, p_ue[slot * 3 + 2] * 0.01, p_ue[slot * 3 + 1] * 0.01};
            double M_next[16]{};
            for (int r = 0; r < 3; ++r) {
                for (int c = 0; c < 3; ++c)
                    M_next[4 * r + c] = M_cur[4 * r + 0] * Rc[0][c] + M_cur[4 * r + 1] * Rc[1][c] + M_cur[4 * r + 2] * Rc[2][c];
                M_next[4 * r + 3] = M_cur[4 * r + 3] + M_cur[4 * r + 0] * lc[0] + M_cur[4 * r + 1] * lc[1] + M_cur[4 * r + 2] * lc[2];
            }
            M_next[15] = 1.0;
            for (int i = 0; i < 16; ++i) CHECK(std::fabs(M_next[i] - s_ue->phys_slot_mats[slot][i]) < 2e-5);
            std::memcpy(M_cur, M_next, sizeof M_cur);
        }

        // 验证 Blender 局部四元数/位置（REL_OWN_REST）在首帧静止(或整体)与 FK 重建一致
        CHECK(st_bl.max_fk_head_error < 1e-4f && st_ue.max_fk_head_error < 1e-4f);
    }

    miyura_rig_session_destroy(s_bl);
    miyura_rig_session_destroy(s_ue);
}

// ------------------------------------------------------------------ 6. 混合权重、时间倍率/冻结、错误回滚、update_params 与端到端
TEST(blend_weights_time_scale_and_freeze) {
    TestRig rig(false);
    std::vector<double> mats;
    make_anim_matrices(rig.syn, 0, mats);

    MiyuraRigSessionConfig cfg = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    MiyuraRigSession *s0 = nullptr, *s_half = nullptr, *s1 = nullptr, *sfz = nullptr, *s2x = nullptr;
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s0, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s_half, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s1, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &sfz, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s2x, nullptr) == MIYURA_RIG_OK);

    const uint32_t nout = query_info(s0).output_bone_count;
    std::vector<float> q0(nout * 4), qh(nout * 4), q1(nout * 4), qfz(nout * 4), qfz2(nout * 4), q2x(nout * 4);
    std::vector<float> p0(nout * 3), ph(nout * 3), p1(nout * 3);

    // 跑 10 帧侧风吹动，使物理姿态偏离静止动画
    for (uint32_t f = 0; f < 10; ++f) {
        MiyuraRigFrameInfo fi0 = make_finfo(f, 1.0f / 60.0f, 0.0f);
        MiyuraRigFrameInfo fih = make_finfo(f, 1.0f / 60.0f, 0.5f);
        MiyuraRigFrameInfo fi1 = make_finfo(f, 1.0f / 60.0f, 1.0f);
        fi0.global_wind[0] = fih.global_wind[0] = fi1.global_wind[0] = 2.0f;
        CHECK(miyura_rig_session_step_online(s0, mats.data(), nullptr, &fi0, q0.data(), p0.data(), nullptr, nullptr) ==
              MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(s_half, mats.data(), nullptr, &fih, qh.data(), ph.data(), nullptr,
                                             nullptr) == MIYURA_RIG_OK);
        CHECK(miyura_rig_session_step_online(s1, mats.data(), nullptr, &fi1, q1.data(), p1.data(), nullptr, nullptr) ==
              MIYURA_RIG_OK);
    }
    // w=0 纯动画输出在静止姿态下应为局部恒等（REL_PARENT_POSE 时等于静止局部旋转；本场景为身份父骨后仍确定性）
    // 且 w=0.5 与 w=0 / w=1 不同，且位置恰为 (p0 + p1) * 0.5
    CHECK(std::memcmp(q0.data(), q1.data(), q0.size() * sizeof(float)) != 0);
    CHECK(std::memcmp(qh.data(), q0.data(), qh.size() * sizeof(float)) != 0);
    CHECK(std::memcmp(qh.data(), q1.data(), qh.size() * sizeof(float)) != 0);
    for (size_t i = 0; i < ph.size(); ++i) {
        CHECK(std::fabs(ph[i] - 0.5f * (p0[i] + p1[i])) < 1e-5f);
    }

    // 冻结 time_scale = 0（USE_TIME_SCALE）：步进后与静止零 dt 保持一致且物理位置不随风漂移
    MiyuraRigFrameInfo fifz = make_finfo(0, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE, 0.0f);
    fifz.global_wind[0] = 5.0f;
    CHECK(miyura_rig_session_step_online(sfz, mats.data(), nullptr, &fifz, qfz.data(), nullptr, nullptr, nullptr) ==
          MIYURA_RIG_OK);
    for (uint32_t f = 1; f <= 5; ++f) {
        fifz.frame_index = f;
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        CHECK(miyura_rig_session_step_online(sfz, mats.data(), nullptr, &fifz, qfz2.data(), nullptr, &st, nullptr) ==
              MIYURA_RIG_OK);
        CHECK(st.executed_substeps == 0u);
        CHECK(std::memcmp(qfz.data(), qfz2.data(), qfz.size() * sizeof(float)) == 0);
    }

    // 时间倍率 2.0：跑 5 帧的 dt=1/60 等效于 time_scale=1.0 跑 10 帧 dt=1/60（当 substeps=1 * 2 = 2 子步）
    for (uint32_t f = 0; f < 5; ++f) {
        MiyuraRigFrameInfo fi2 = make_finfo(f, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE, 2.0f);
        fi2.global_wind[0] = 2.0f;
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        CHECK(miyura_rig_session_step_online(s2x, mats.data(), nullptr, &fi2, q2x.data(), nullptr, &st, nullptr) ==
              MIYURA_RIG_OK);
        CHECK(st.executed_substeps == 2u);
    }
    CHECK(std::memcmp(q2x.data(), q1.data(), q1.size() * sizeof(float)) == 0);

    miyura_rig_session_destroy(s0);
    miyura_rig_session_destroy(s_half);
    miyura_rig_session_destroy(s1);
    miyura_rig_session_destroy(sfz);
    miyura_rig_session_destroy(s2x);
}

TEST(error_atomicity_and_update_params_validation) {
    TestRig rig;
    const uint32_t nb = static_cast<uint32_t>(rig.syn.bones.size());
    MiyuraRigSessionConfig cfg = make_cfg(MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP);
    MiyuraRigSession *s = nullptr, *s_ref = nullptr;
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s, nullptr) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &s_ref, nullptr) == MIYURA_RIG_OK);

    const uint32_t nout = query_info(s).output_bone_count;
    const uint32_t N = 6;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, 1.0f);
    }

    // 参考会话跑完 0..5
    std::vector<float> ref_q(N * nout * 4), ref_p(N * nout * 3);
    CHECK(miyura_rig_session_bake_offline(s_ref, all_mats.data(), nullptr, finfos.data(), N, ref_q.data(),
                                          ref_p.data(), nullptr, nullptr) == MIYURA_RIG_OK);

    // 离线烘焙在第 3 帧注入 NaN 矩阵：0..2 写入，3..5 保持哨兵不变，核心停在帧 2
    std::vector<double> bad_mats = all_mats;
    bad_mats[3 * nb * 16 + 5 * 16 + 3] = std::numeric_limits<double>::infinity();
    std::vector<float> out_q(N * nout * 4, -999.0f), out_p(N * nout * 3, -999.0f);
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_bake_offline(s, bad_mats.data(), nullptr, finfos.data(), N, out_q.data(), out_p.data(),
                                          nullptr, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(err.code == MIYURA_RIG_CODE_BAD_MATRIX && err.frame_index == 3 && err.bone_index == 5);
    CHECK(std::memcmp(out_q.data(), ref_q.data(), 3 * nout * 4 * sizeof(float)) == 0);
    for (size_t i = 3 * nout * 4; i < out_q.size(); ++i) CHECK(out_q[i] == -999.0f);
    for (size_t i = 3 * nout * 3; i < out_p.size(); ++i) CHECK(out_p[i] == -999.0f);
    CHECK(query_info(s).last_frame_index == 2);

    // 修复后从第 3..5 帧继续烘焙，结果与参考逐位一致
    CHECK(miyura_rig_session_bake_offline(s, &all_mats[3 * nb * 16], nullptr, &finfos[3], 3, &out_q[3 * nout * 4],
                                          &out_p[3 * nout * 3], nullptr, &err) == MIYURA_RIG_OK);
    CHECK(std::memcmp(out_q.data(), ref_q.data(), ref_q.size() * sizeof(float)) == 0);
    CHECK(std::memcmp(out_p.data(), ref_p.data(), ref_p.size() * sizeof(float)) == 0);

    // update_params 校验：空指针、坏 err size、未构建 ctx、拓扑改变、合法模型（同一上下文的空更新）返回 OK
    CHECK(miyura_rig_session_update_params(nullptr, rig.ctx.c, &err) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_session_update_params(s, nullptr, &err) == MIYURA_RIG_ERR_NULL_POINTER);
    err.struct_size = 8;
    CHECK(miyura_rig_session_update_params(s, rig.ctx.c, &err) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    err.struct_size = sizeof err;
    {
        rs::Ctx empty;
        CHECK(miyura_rig_session_update_params(s, empty.c, &err) == MIYURA_RIG_ERR_WRONG_STATE);
    }
    {
        TestRig rig_diff(false);  // 碰撞体数量不同 -> 拓扑不匹配
        CHECK(miyura_rig_session_update_params(s, rig_diff.ctx.c, &err) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(err.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    }
    CHECK(miyura_rig_session_update_params(s, rig.ctx.c, &err) == MIYURA_RIG_OK);  // 不再返回 UNSUPPORTED
    CHECK(err.code == MIYURA_RIG_CODE_NONE);

    miyura_rig_session_destroy(s);
    miyura_rig_session_destroy(s_ref);
}

TEST(end_to_end_pipeline_and_session_queries) {
    TestRig rig;
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    MiyuraRigSession* sess = nullptr;
    MiyuraRigError err = new_err();
    CHECK(miyura_rig_session_create(rig.ctx.c, &cfg, &sess, &err) == MIYURA_RIG_OK);

    // 验证会话查询接口与建模期上下文一致，且销毁 ctx 后会话仍独立工作
    MiyuraRigSessionInfo si = query_info(sess);
    CHECK(si.chain_count == 5 && si.output_bone_count == 16 && si.skeleton_bone_count == 20 && si.state_bytes > 128);
    size_t n_bones = 0, n_slots = 0, n_lay = 0;
    CHECK(miyura_rig_session_get_output_bones(sess, nullptr, 0, &n_bones) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    CHECK(n_bones == si.output_bone_count);
    std::vector<uint32_t> ob(n_bones);
    CHECK(miyura_rig_session_get_output_bones(sess, ob.data(), n_bones, &n_bones) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_get_output_slots(sess, nullptr, 0, &n_slots) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL &&
          n_slots == si.output_bone_count);
    CHECK(miyura_rig_session_get_chain_layout(sess, nullptr, 0, &n_lay) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL &&
          n_lay == si.chain_count);

    // 烘焙 30 帧
    const uint32_t nb = si.skeleton_bone_count;
    const uint32_t N = 30;
    std::vector<double> all_mats(N * nb * 16);
    std::vector<MiyuraRigFrameInfo> finfos(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> fm;
        make_anim_matrices(rig.syn, i, fm);
        std::memcpy(&all_mats[i * nb * 16], fm.data(), nb * 16 * sizeof(double));
        finfos[i] = make_finfo(i, 1.0f / 60.0f, 1.0f, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE);
    }
    std::vector<float> q(N * n_bones * 4), p(N * n_bones * 3);
    MiyuraRigFrameStats stats{};
    stats.struct_size = sizeof stats;
    CHECK(miyura_rig_session_bake_offline(sess, all_mats.data(), nullptr, finfos.data(), N, q.data(), p.data(),
                                          &stats, &err) == MIYURA_RIG_OK);
    CHECK(stats.executed_substeps == N);
    for (float v : q) CHECK(std::isfinite(v));
    for (float v : p) CHECK(std::isfinite(v));

    miyura_rig_session_destroy(sess);
}

TFW_MAIN()
