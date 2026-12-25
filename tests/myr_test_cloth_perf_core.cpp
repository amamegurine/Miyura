// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <new>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

namespace {
std::atomic<bool> g_track_alloc{false};
std::atomic<size_t> g_alloc_count{0u};
constexpr double kPi = 3.14159265358979323846;
}  // namespace

void* operator new(std::size_t sz) {
    if (g_track_alloc.load(std::memory_order_relaxed)) g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    void* p = std::malloc(sz ? sz : 1u);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new[](std::size_t sz) {
    if (g_track_alloc.load(std::memory_order_relaxed)) g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    void* p = std::malloc(sz ? sz : 1u);
    if (!p) throw std::bad_alloc();
    return p;
}
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    return std::malloc(sz ? sz : 1u);
}
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    return std::malloc(sz ? sz : 1u);
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace tu2;

TEST(cloth_perf_core_dual_solver_under_1ms_and_zero_alloc) {
    // Spec benchmark scene:
    // - 2 x 10-segment chains (11 nodes each)
    // - 1 x 12-col x 5-row level-1 subdivided CLOSED_RING sheet (24 x 5 = 120 particles, 4 XPBD iters)
    // - 18 swept capsules
    // - 600 consecutive frames: median step <= 1.0 ms AND strictly 0 heap allocations
    const uint32_t C = 12u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.14f + 0.035f * static_cast<float>(r);
        const float y = -0.08f * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            const size_t idx = static_cast<size_t>(r * C + c);
            rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
            rest[idx * 3u + 1u] = y;
            rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = MIYURA_SHEET_TOPO_CLOSED_RING;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_WIND | MIYURA_SHEET_FLAG_GROUND |
               MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_SWEPT_CCD;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 2;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = 0xFFFFFFFFu;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-5f;
    sd.weft_compliance = 5.0e-5f;
    sd.shear_compliance = 2.0e-4f;
    sd.bend_compliance = 5.0e-3f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 2.5f;
    sd.aero_drag = 0.8f;
    sd.aero_lift = 0.15f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 0.7f;
    sd.root_angular_inertia_scale = 0.9f;
    sd.thickness = 0.008f;
    sd.surface_friction = 0.2f;
    sd.wind_response = 0.8f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 3u;
    mb.desc.collider_transform_slot_count = 18u;
    mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
    mb.ground.offset = 0.0f;
    mb.ground.stiffness_scale = 1.0f;

    for (int ch_i = 0; ch_i < 2; ++ch_i) {
        const uint32_t ci = mb.add_hanging_chain(11u, 0.055f, ch_i);
        mb.chains[ci].solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
        mb.chains[ci].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND |
                              MIYURA_CHAIN_FLAG_GROUND | MIYURA_CHAIN_FLAG_ANGLE_LIMIT;
        mb.chains[ci].stiffness_rate = 12.0f;
        mb.chains[ci].damping_rate = 6.0f;
        mb.chains[ci].wind_response = 0.4f;
        mb.chains[ci].collision_layer_mask = 0xFFFFFFFFu;
    }

    // 18 dynamic swept capsules representing torso/limbs/head/shoulders around character
    for (uint32_t k = 0; k < 18u; ++k) {
        const double ang = (2.0 * kPi * k) / 18.0;
        const float cx = static_cast<float>(0.08 * std::cos(ang));
        const float cz = static_cast<float>(0.08 * std::sin(ang));
        const float cy = 0.65f + 0.05f * static_cast<float>(k % 12u);
        MiyuraColliderDesc cap = default_capsule_collider(
            static_cast<int32_t>(k), 0xFFFFFFFFu, cx, cy, cz, cx, cy - 0.16f, cz, 0.045f);
        cap.flags = MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM | MIYURA_COLL_FLAG_SWEPT_CCD | MIYURA_COLL_FLAG_NEAR_BARRIER;
        cap.barrier_width = 0.012f;
        cap.barrier_stiffness = 0.3f;
        mb.colliders.push_back(cap);
    }

    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder fb(3u, 18u, 1.0f / 60.0f);
    fb.roots[0] = mat_translate(-0.12f, 1.55f, 0.0f);
    fb.roots[1] = mat_translate(+0.12f, 1.55f, 0.0f);
    fb.roots[2] = mat_translate(0.0f, 0.95f, 0.0f);
    for (uint32_t k = 0; k < 18u; ++k) fb.coll_mats[k] = mat_identity();
    fb.has_wind = true;
    fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST;
    fb.wind.base_velocity_mps[0] = 1.2f;
    fb.wind.gust_amplitude_mps = 0.6f;
    fb.wind.gust_freq_hz = 0.8f;
    fb.finalize();

    CHECK_EQ(miyura_reset(inst, &fb.in, 10u), MIYURA_OK);

    OutputBuffer ob(mb.total_chain_nodes());
    std::vector<float> sb(C * R * 16u, 0.0f);
    ob.out.sheet_bone_capacity = C * R;
    ob.out.out_sheet_bone_transforms_4x4 = sb.data();

    // Warm caches for 60 frames
    for (uint32_t f = 1u; f <= 60u; ++f) {
        const float dx = 0.05f * static_cast<float>(std::sin(0.08 * f));
        fb.roots[0] = mat_translate(-0.12f + dx, 1.55f, 0.0f);
        fb.roots[1] = mat_translate(+0.12f + dx, 1.55f, 0.0f);
        fb.roots[2] = mat_translate(dx, 0.95f, 0.0f);
        for (uint32_t k = 0; k < 18u; ++k) {
            fb.coll_mats[k] = mat_translate(dx, 0.0f, 0.0f);
        }
        fb.in.frame_index = f;
        fb.in.sim_time_seconds = static_cast<double>(f) / 60.0;
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }

    // Measure 600 consecutive frames with zero heap allocation tracking
    std::vector<double> times_ms(600u, 0.0);
    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);

    MiyuraStatus st = MIYURA_OK;
    for (uint32_t f = 0; f < 600u; ++f) {
        const uint32_t kf = 61u + f;
        const float dx = 0.08f * static_cast<float>(std::sin(0.08 * kf));
        const double yaw = 0.25 * std::sin(0.05 * kf);
        fb.roots[0] = mat_rot_y(yaw, -0.12f + dx, 1.55f, 0.0f);
        fb.roots[1] = mat_rot_y(yaw, +0.12f + dx, 1.55f, 0.0f);
        fb.roots[2] = mat_rot_y(yaw, dx, 0.95f, 0.0f);
        for (uint32_t k = 0; k < 18u; ++k) {
            fb.coll_mats[k] = mat_rot_y(yaw, dx, 0.0f, 0.0f);
        }
        fb.in.frame_index = kf;
        fb.in.sim_time_seconds = static_cast<double>(kf) / 60.0;

        const auto t0 = std::chrono::steady_clock::now();
        st = miyura_step(inst, &fb.in, &ob.out);
        const auto t1 = std::chrono::steady_clock::now();
        if (st != MIYURA_OK) break;
        times_ms[f] = std::chrono::duration<double, std::milli>(t1 - t0).count();
    }

    g_track_alloc.store(false, std::memory_order_relaxed);
    const size_t allocs = g_alloc_count.load(std::memory_order_relaxed);

    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(allocs, static_cast<size_t>(0u));
    for (float v : ob.chain_mats) CHECK(std::isfinite(v));
    for (float v : sb) CHECK(std::isfinite(v));

    std::sort(times_ms.begin(), times_ms.end());
    const double median_ms = times_ms[300u];
    const double p95_ms = times_ms[570u];
    std::printf("  myr_test_cloth_perf_core: median=%.4f ms  p95=%.4f ms  allocs=%zu (gate <= 1.0000 ms)\n",
                median_ms, p95_ms, allocs);
    CHECK(median_ms <= 1.0);

    miyura_destroy(inst);
}

TFW_MAIN()
