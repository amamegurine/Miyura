// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <cstring>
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

void check_sheet_topology(uint32_t topo, uint32_t C, uint32_t R, float row_spacing,
                          uint32_t subdiv_level, bool auto_warp_flag,
                          uint32_t expect_cv, uint32_t expect_rv) {
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float y = -row_spacing * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            const size_t idx = static_cast<size_t>(r * C + c);
            if (topo == MIYURA_SHEET_TOPO_CLOSED_RING) {
                const double th = (2.0 * kPi * c) / C;
                const float rad = 0.16f + 0.03f * static_cast<float>(r);
                rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
                rest[idx * 3u + 1u] = y;
                rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
            } else {
                rest[idx * 3u + 0u] = (static_cast<float>(c) - 0.5f * static_cast<float>(C - 1u)) * 0.08f;
                rest[idx * 3u + 1u] = y;
                rest[idx * 3u + 2u] = 0.0f;
            }
            if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }

    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = topo;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = subdiv_level;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY | (auto_warp_flag ? MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV : 0u);
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.25f;
    sd.warp_compliance = 1.0e-5f;
    sd.weft_compliance = 5.0e-5f;
    sd.shear_compliance = 2.0e-4f;
    sd.bend_compliance = 5.0e-3f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 2.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.006f;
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
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);
    CHECK_EQ(miyura_step(inst, &fb.in, nullptr), MIYURA_OK);

    // Save snapshot BEFORE debug query to prove read-only zero state mutation
    size_t snap_sz = 0u, w1 = 0u, w2 = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &snap_sz), MIYURA_OK);
    std::vector<uint8_t> snap_before(snap_sz), snap_after(snap_sz);
    CHECK_EQ(miyura_snapshot_save(inst, snap_before.data(), snap_sz, &w1), MIYURA_OK);

    // 1. NULL query returns exact counts
    uint32_t p_cnt = 0u, e_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, &e_cnt), MIYURA_OK);

    const uint32_t exp_p = expect_cv * expect_rv;
    const bool closed = (topo == MIYURA_SHEET_TOPO_CLOSED_RING);
    const uint32_t weft_cols = closed ? expect_cv : (expect_cv - 1u);
    const uint32_t exp_warp = expect_cv * (expect_rv - 1u);
    const uint32_t exp_weft = weft_cols * expect_rv;
    const uint32_t exp_shear = 2u * weft_cols * (expect_rv - 1u);
    const uint32_t exp_warp_bend = (expect_rv >= 3u) ? (expect_cv * (expect_rv - 2u)) : 0u;
    uint32_t exp_weft_bend = 0u;
    if (closed) {
        if (expect_cv >= 5u) exp_weft_bend = expect_cv * expect_rv;
        else if (expect_cv == 4u) exp_weft_bend = 2u * expect_rv;
    } else if (expect_cv >= 3u) {
        exp_weft_bend = (expect_cv - 2u) * expect_rv;
    }
    const uint32_t exp_e = exp_warp + exp_weft + exp_shear + exp_warp_bend + exp_weft_bend;

    CHECK_EQ(p_cnt, exp_p);
    CHECK_EQ(e_cnt, exp_e);

    // 2. Out-of-range sheet index and buffer-too-small error handling
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 1u, nullptr, 0u, &p_cnt, nullptr, 0u, &e_cnt), MIYURA_ERR_INVALID_ARG);
    std::vector<MiyuraSheetDebugParticle> pts(exp_p);
    std::vector<MiyuraSheetDebugEdge> edges(exp_e);
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), exp_p - 1u, &p_cnt, nullptr, 0u, nullptr),
             MIYURA_ERR_BUFFER_TOO_SMALL);
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, nullptr, edges.data(), exp_e - 1u, &e_cnt),
             MIYURA_ERR_BUFFER_TOO_SMALL);

    // 3. Full read with zero heap allocations
    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);
    const MiyuraStatus st = miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), exp_p, &p_cnt,
                                                         edges.data(), exp_e, &e_cnt);
    g_track_alloc.store(false, std::memory_order_relaxed);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(g_alloc_count.load(std::memory_order_relaxed), static_cast<size_t>(0u));

    // Verify per-kind edge counts and valid particle indices
    uint32_t kind_cnt[4] = {};
    for (const auto& ed : edges) {
        CHECK_EQ(ed.struct_size, static_cast<uint32_t>(sizeof(MiyuraSheetDebugEdge)));
        CHECK(ed.particle_a < exp_p);
        CHECK(ed.particle_b < exp_p);
        CHECK(ed.edge_kind <= MIYURA_SHEET_DBG_EDGE_BEND);
        kind_cnt[ed.edge_kind] += 1u;
    }
    CHECK_EQ(kind_cnt[MIYURA_SHEET_DBG_EDGE_WARP], exp_warp);
    CHECK_EQ(kind_cnt[MIYURA_SHEET_DBG_EDGE_WEFT], exp_weft);
    CHECK_EQ(kind_cnt[MIYURA_SHEET_DBG_EDGE_SHEAR], exp_shear);
    CHECK_EQ(kind_cnt[MIYURA_SHEET_DBG_EDGE_BEND], exp_warp_bend + exp_weft_bend);

    // Verify pinned row 0 has inv_mass == 0 and IS_PINNED, non-pinned rows have inv_mass > 0
    for (const auto& pt : pts) {
        CHECK_EQ(pt.struct_size, static_cast<uint32_t>(sizeof(MiyuraSheetDebugParticle)));
        CHECK_EQ(pt.reserved0, 0u);
        if (pt.grid_row == 0u) {
            CHECK((pt.flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED) != 0u);
            CHECK(pt.inv_mass == 0.0f);
        } else {
            CHECK((pt.flags & MIYURA_SHEET_DBG_PARTICLE_IS_PINNED) == 0u);
            CHECK(pt.inv_mass > 0.0f);
        }
    }

    // Snapshot AFTER must be bitwise identical to BEFORE (zero state mutation!)
    CHECK_EQ(miyura_snapshot_save(inst, snap_after.data(), snap_sz, &w2), MIYURA_OK);
    CHECK_EQ(tfw::first_diff(snap_before.data(), snap_after.data(), snap_sz), -1L);

    miyura_destroy(inst);
}

}  // namespace

TEST(cloth_debug_mesh_exact_counts_closed_open_regular_and_auto_warp) {
    // 1. Regular row spacing (0.08 m <= 0.10 m): CLOSED_RING -> 2*C*R, OPEN_GRID -> (2*C-1)*R
    check_sheet_topology(MIYURA_SHEET_TOPO_CLOSED_RING, 8u, 4u, 0.08f, 1u, true, 16u, 4u);
    check_sheet_topology(MIYURA_SHEET_TOPO_OPEN_GRID, 5u, 4u, 0.08f, 1u, true, 9u, 4u);

    // 2. Sparse row spacing (0.15 m > 0.10 m) WITH AUTO_WARP_SUBDIV:
    //    CLOSED_RING -> 2*C*(2*R-1), OPEN_GRID -> (2*C-1)*(2*R-1)
    check_sheet_topology(MIYURA_SHEET_TOPO_CLOSED_RING, 8u, 3u, 0.15f, 1u, true, 16u, 5u);
    check_sheet_topology(MIYURA_SHEET_TOPO_OPEN_GRID, 5u, 3u, 0.15f, 1u, true, 9u, 5u);

    // 3. Sparse row spacing (0.15 m > 0.10 m) WITHOUT AUTO_WARP_SUBDIV: keeps R_v = R
    check_sheet_topology(MIYURA_SHEET_TOPO_CLOSED_RING, 8u, 3u, 0.15f, 1u, false, 16u, 3u);

    // 4. subdiv_level == 0: exact C*R
    check_sheet_topology(MIYURA_SHEET_TOPO_CLOSED_RING, 6u, 4u, 0.15f, 0u, true, 6u, 4u);
    check_sheet_topology(MIYURA_SHEET_TOPO_OPEN_GRID, 5u, 4u, 0.15f, 0u, true, 5u, 4u);
}

TFW_MAIN()
