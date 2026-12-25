// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <atomic>
#include <cstdlib>
#include <new>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

namespace {
std::atomic<bool> g_track_alloc{false};
std::atomic<size_t> g_alloc_count{0u};
}  // namespace

void* operator new(std::size_t sz) {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    void* p = std::malloc(sz ? sz : 1u);
    if (!p) throw std::bad_alloc();
    return p;
}

void* operator new[](std::size_t sz) {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    void* p = std::malloc(sz ? sz : 1u);
    if (!p) throw std::bad_alloc();
    return p;
}

void* operator new(std::size_t sz, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    return std::malloc(sz ? sz : 1u);
}

void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept {
    if (g_track_alloc.load(std::memory_order_relaxed)) {
        g_alloc_count.fetch_add(1u, std::memory_order_relaxed);
    }
    return std::malloc(sz ? sz : 1u);
}

void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace tu2;

TEST(hot_path_strict_zero_heap_allocations) {
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 2u;
    mb.desc.collider_transform_slot_count = 1u;
    const uint32_t c0 = mb.add_hanging_chain(8u, 0.06f, 0);
    const uint32_t c1 = mb.add_hanging_chain(6u, 0.05f, 1);
    mb.chains[c0].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_GROUND |
                          MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_WETNESS;
    mb.chains[c0].wetness = 0.3f;
    mb.chains[c1].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
    mb.chains[c1].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_AERO_DRAG | MIYURA_CHAIN_FLAG_GROUND;
    mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
    mb.ground.offset = 0.2f;
    mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, -0.05f, 0.7f, 0.0f, 0.05f, 0.7f, 0.0f, 0.04f));
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder fb(2u, 1u);
    fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    fb.roots[1] = mat_translate(0.2f, 1.0f, 0.0f);
    fb.coll_mats[0] = mat_identity();
    fb.has_wind = true;
    fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST;
    fb.wind.base_velocity_mps[0] = 1.0f;
    fb.wind.gust_amplitude_mps = 0.5f;
    fb.wind.gust_freq_hz = 1.0f;
    fb.finalize();

    OutputBuffer ob(mb.total_chain_nodes());
    MiyuraFrameStats st{};
    st.struct_size = sizeof st;

    size_t snap_sz = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &snap_sz), MIYURA_OK);
    std::vector<uint8_t> snap_buf(snap_sz, 0u);
    size_t written = 0u;

    // Begin strict zero-allocation measurement window
    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);

    const MiyuraStatus st_reset = miyura_reset(inst, &fb.in, 5u);
    const MiyuraStatus st_warm = miyura_warmup(inst, &fb.in, 5u);
    MiyuraStatus st_step = MIYURA_OK;
    for (uint32_t f = 0; f < 60u; ++f) {
        fb.in.frame_index = f + 1u;
        fb.in.sim_time_seconds = static_cast<double>(f) / 60.0;
        st_step = miyura_step(inst, &fb.in, &ob.out);
        if (st_step != MIYURA_OK) break;
    }
    const MiyuraStatus st_stats = miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &st);
    const MiyuraStatus st_save = miyura_snapshot_save(inst, snap_buf.data(), snap_buf.size(), &written);
    const MiyuraStatus st_load = miyura_snapshot_load(inst, snap_buf.data(), written);

    g_track_alloc.store(false, std::memory_order_relaxed);
    const size_t allocs = g_alloc_count.load(std::memory_order_relaxed);

    CHECK_EQ(st_reset, MIYURA_OK);
    CHECK_EQ(st_warm, MIYURA_OK);
    CHECK_EQ(st_step, MIYURA_OK);
    CHECK_EQ(st_stats, MIYURA_OK);
    CHECK_EQ(st_save, MIYURA_OK);
    CHECK_EQ(st_load, MIYURA_OK);
    CHECK_EQ(allocs, static_cast<size_t>(0u));

    miyura_destroy(inst);
}

TFW_MAIN()
