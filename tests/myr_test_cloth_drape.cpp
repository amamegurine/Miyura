// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <atomic>
#include <cmath>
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

namespace {

float measure_drape_bottom_radius(float weft_compliance, float shear_compliance, float bend_compliance, size_t* out_allocs) {
    const uint32_t C = 12u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.14f + 0.045f * static_cast<float>(r);
        const float y = -0.075f * static_cast<float>(r);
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
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_AERO;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-4f;
    sd.weft_compliance = weft_compliance;
    sd.shear_compliance = shear_compliance;
    sd.bend_compliance = bend_compliance;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 3.0f;
    sd.aero_drag = 0.5f;
    sd.aero_lift = 0.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.006f;
    sd.surface_friction = 0.2f;
    sd.wind_response = 0.0f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder fb(1u, 0u);
    fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    fb.finalize();

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();

    std::vector<MiyuraSheetDebugParticle> dbg_p(2u * C * R);
    uint32_t p_cnt = 0u;
    MiyuraFrameStats st{};
    st.struct_size = sizeof st;

    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);

    const MiyuraStatus sr = miyura_reset(inst, &fb.in, 0u);
    MiyuraStatus ss = MIYURA_OK;
    for (uint32_t k = 1u; k <= 90u; ++k) {
        fb.in.frame_index = k;
        fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
        ss = miyura_step(inst, &fb.in, &out);
        if (ss != MIYURA_OK) break;
    }
    const MiyuraStatus st_s = miyura_read_stats(inst, MIYURA_BODY_KIND_SHEET, 0, &st);
    const MiyuraStatus st_d = miyura_read_sheet_debug_mesh(
        inst, 0u, dbg_p.data(), static_cast<uint32_t>(dbg_p.size()), &p_cnt, nullptr, 0u, nullptr);

    g_track_alloc.store(false, std::memory_order_relaxed);
    if (out_allocs) *out_allocs = g_alloc_count.load(std::memory_order_relaxed);

    CHECK_EQ(sr, MIYURA_OK);
    CHECK_EQ(ss, MIYURA_OK);
    CHECK_EQ(st_s, MIYURA_OK);
    CHECK_EQ(st_d, MIYURA_OK);
    CHECK_EQ(p_cnt, 2u * C * R);

    for (float v : bone_mats) CHECK(std::isfinite(v));

    float sum_r = 0.0f;
    for (uint32_t c = 0; c < C; ++c) {
        const size_t base = static_cast<size_t>((R - 1u) * C + c) * 16u;
        const float x = bone_mats[base + 3u];
        const float z = bone_mats[base + 11u];
        sum_r += std::sqrt(x * x + z * z);
    }

    miyura_destroy(inst);
    return sum_r / static_cast<float>(C);
}

}  // namespace

TEST(cloth_drape_4_fabric_tiers_monotonic_and_zero_alloc) {
    // 4 SI fabric compliance tiers (for ~0.8 g cloth particles, inv_mass ~ 1250 kg^-1):
    // stiff (leather) -> structured (denim) -> medium (cotton) -> soft (silk)
    const float weft_tiers[4] = {0.002f, 0.08f, 0.40f, 2.0f};
    const float shear_tiers[4] = {0.005f, 0.15f, 0.80f, 4.0f};
    const float bend_tiers[4] = {0.01f, 0.40f, 2.5f, 15.0f};
    float bottom_r[4] = {};

    for (int t = 0; t < 4; ++t) {
        size_t allocs = 999u;
        bottom_r[t] = measure_drape_bottom_radius(weft_tiers[t], shear_tiers[t], bend_tiers[t], &allocs);
        CHECK_EQ(allocs, static_cast<size_t>(0u));
        CHECK(bottom_r[t] > 0.05f && bottom_r[t] < 0.35f);
    }

    // Softer compliance drapes monotonically closer inward under gravity
    CHECK(bottom_r[0] > bottom_r[1] + 0.002f);
    CHECK(bottom_r[1] > bottom_r[2] + 0.002f);
    CHECK(bottom_r[2] > bottom_r[3] + 0.002f);
}

TFW_MAIN()
