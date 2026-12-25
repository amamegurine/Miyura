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

MiyuraSheetDesc make_ring_desc(uint32_t C, uint32_t R, uint32_t binding_mode,
                               std::vector<float>& rest, std::vector<uint32_t>& nflags) {
    rest.assign(C * R * 3u, 0.0f);
    nflags.assign(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.15f + 0.03f * static_cast<float>(r);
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
    sd.binding_mode = binding_mode;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY |
               ((binding_mode == MIYURA_SHEET_BIND_SURFACE_MESH) ? MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT : 0u);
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
    sd.damping_rate = 2.5f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.006f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();
    return sd;
}

}  // namespace

TEST(cloth_bone_lattice_zero_alloc_and_orthonormal_frames) {
    const uint32_t C = 8u, R = 4u;
    std::vector<float> rest;
    std::vector<uint32_t> nflags;
    MiyuraSheetDesc sd = make_ring_desc(C, R, MIYURA_SHEET_BIND_BONE_LATTICE, rest, nflags);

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

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();
    // out_sheet_surface_positions_xyz == NULL -> zero surface normal computation & zero alloc

    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);
    MiyuraStatus st = MIYURA_OK;
    for (uint32_t k = 1u; k <= 20u; ++k) {
        fb.in.frame_index = k;
        st = miyura_step(inst, &fb.in, &out);
        if (st != MIYURA_OK) break;
    }
    g_track_alloc.store(false, std::memory_order_relaxed);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(g_alloc_count.load(std::memory_order_relaxed), static_cast<size_t>(0u));

    // Verify every real bone 4x4 matrix is strictly orthonormal right-handed (det == +1)
    for (uint32_t i = 0; i < C * R; ++i) {
        const float* m = bone_mats.data() + static_cast<size_t>(i) * 16u;
        const float c0[3] = {m[0], m[4], m[8]};
        const float c1[3] = {m[1], m[5], m[9]};
        const float c2[3] = {m[2], m[6], m[10]};
        const float l0 = std::sqrt(c0[0] * c0[0] + c0[1] * c0[1] + c0[2] * c0[2]);
        const float l1 = std::sqrt(c1[0] * c1[0] + c1[1] * c1[1] + c1[2] * c1[2]);
        const float l2 = std::sqrt(c2[0] * c2[0] + c2[1] * c2[1] + c2[2] * c2[2]);
        CHECK(std::fabs(l0 - 1.0f) < 1e-4f);
        CHECK(std::fabs(l1 - 1.0f) < 1e-4f);
        CHECK(std::fabs(l2 - 1.0f) < 1e-4f);
        const float cr[3] = {c0[1] * c1[2] - c0[2] * c1[1],
                             c0[2] * c1[0] - c0[0] * c1[2],
                             c0[0] * c1[1] - c0[1] * c1[0]};
        const float det = cr[0] * c2[0] + cr[1] * c2[1] + cr[2] * c2[2];
        CHECK(std::fabs(det - 1.0f) < 1e-4f);
    }

    miyura_destroy(inst);
}

TEST(cloth_surface_mesh_unit_outward_normals_and_zero_alloc) {
    const uint32_t C = 8u, R = 4u;
    const uint32_t V = 2u * C * R;
    std::vector<float> rest;
    std::vector<uint32_t> nflags;
    MiyuraSheetDesc sd = make_ring_desc(C, R, MIYURA_SHEET_BIND_SURFACE_MESH, rest, nflags);

    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 1u;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder fb(1u, 0u);
    fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    fb.in.flags = MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE;
    fb.finalize();
    CHECK_EQ(miyura_reset(inst, &fb.in, 0u), MIYURA_OK);

    std::vector<float> bone_mats(C * R * 16u, 0.0f);
    std::vector<float> surf_pos(V * 3u, 0.0f);
    std::vector<float> surf_nrm(V * 3u, 0.0f);

    // Too-small vertex buffer must return MIYURA_ERR_BUFFER_TOO_SMALL
    MiyuraFrameOutput small_out{};
    small_out.struct_size = sizeof small_out;
    small_out.sheet_surface_vertex_capacity = V - 1u;
    small_out.out_sheet_surface_positions_xyz = surf_pos.data();
    CHECK_EQ(miyura_step(inst, &fb.in, &small_out), MIYURA_ERR_BUFFER_TOO_SMALL);

    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.sheet_bone_capacity = C * R;
    out.out_sheet_bone_transforms_4x4 = bone_mats.data();
    out.sheet_surface_vertex_capacity = V;
    out.out_sheet_surface_positions_xyz = surf_pos.data();
    out.out_sheet_surface_normals_xyz = surf_nrm.data();

    g_alloc_count.store(0u, std::memory_order_relaxed);
    g_track_alloc.store(true, std::memory_order_relaxed);
    MiyuraStatus st = MIYURA_OK;
    for (uint32_t k = 1u; k <= 15u; ++k) {
        fb.in.frame_index = k;
        st = miyura_step(inst, &fb.in, &out);
        if (st != MIYURA_OK) break;
    }
    g_track_alloc.store(false, std::memory_order_relaxed);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(g_alloc_count.load(std::memory_order_relaxed), static_cast<size_t>(0u));

    std::vector<MiyuraSheetDebugParticle> dbg(V);
    uint32_t cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, dbg.data(), V, &cnt, nullptr, 0u, nullptr), MIYURA_OK);
    CHECK_EQ(cnt, V);

    // Every surface vertex position matches debug particle bitwise; every normal is unit-length & outward!
    for (uint32_t k = 0; k < V; ++k) {
        CHECK(std::memcmp(&surf_pos[k * 3u], dbg[k].pos, 12u) == 0);
        const float nx = surf_nrm[k * 3u + 0u];
        const float ny = surf_nrm[k * 3u + 1u];
        const float nz = surf_nrm[k * 3u + 2u];
        const float nl = std::sqrt(nx * nx + ny * ny + nz * nz);
        CHECK(std::fabs(nl - 1.0f) < 1e-4f);
        // Outward radial alignment on closed ring around x=0, z=0
        const float rad_dot = surf_pos[k * 3u + 0u] * nx + surf_pos[k * 3u + 2u] * nz;
        CHECK(rad_dot > 0.05f);
    }

    miyura_destroy(inst);
}

TFW_MAIN()
