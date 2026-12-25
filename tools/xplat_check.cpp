// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"

using namespace tu2;

namespace {

constexpr uint32_t kFrames = 240u;
constexpr uint32_t kCut = 120u;

struct Hash {  // FNV-1a 64
    uint64_t h = 1469598103934665603ULL;
    void add(const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) {
            h ^= b[i];
            h *= 1099511628211ULL;
        }
    }
};

struct Scene {
    ModelBuilder mb;
    std::vector<MiyuraSheetDesc> sheets;
    std::vector<std::vector<float>> sheet_rest;
    std::vector<std::vector<uint32_t>> sheet_flags;
    uint32_t total_sheet_bones = 0u;
    uint32_t total_surface_verts = 0u;

    Scene(uint32_t policy, bool with_sheets) {
        mb.desc.root_transform_slot_count = 3u;
        mb.desc.collider_transform_slot_count = 1u;
        mb.time_cfg.policy = policy;
        mb.time_cfg.max_substeps = 4u;
        mb.time_cfg.fixed_dt_seconds = 1.0f / 60.0f;
        mb.time_cfg.max_dt_clamp = 0.05f;
        mb.time_cfg.time_scale = 1.0f;

        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
        mb.ground.normal[0] = 0.0f;
        mb.ground.normal[1] = 1.0f;
        mb.ground.normal[2] = 0.0f;
        mb.ground.offset = 0.62f;
        mb.ground.restitution = 0.25f;
        mb.ground.static_friction = 0.4f;
        mb.ground.dynamic_friction = 0.2f;
        mb.ground.stiffness_scale = 1.0f;

        // Chain 0: DIRECT_SPRING + swept capsule + barrier + ground
        const uint32_t c0 = mb.add_hanging_chain(7u, 0.06f, 0);
        mb.chains[c0].solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
        mb.chains[c0].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_GROUND |
                              MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_WETNESS;
        mb.chains[c0].stiffness_rate = 13.416408f;
        mb.chains[c0].damping_rate = 6.321631f;
        mb.chains[c0].wind_response = 0.4f;
        mb.chains[c0].wetness = 0.25f;
        mb.chains[c0].angle_limit_softness = 0.15f;
        for (uint32_t i = 1u; i < mb.nodes[c0].size(); ++i) {
            mb.nodes[c0][i].flags = MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
            mb.nodes[c0][i].cone_limit_pos_x = 0.45f;
            mb.nodes[c0][i].cone_limit_neg_x = 0.45f;
            mb.nodes[c0][i].cone_limit_pos_z = 0.45f;
            mb.nodes[c0][i].cone_limit_neg_z = 0.45f;
        }

        // Chain 1: AERO_STRIP + root linear/angular inertia scaling
        const uint32_t c1 = mb.add_hanging_chain(6u, 0.065f, 1);
        mb.chains[c1].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
        mb.chains[c1].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_AERO_DRAG |
                              MIYURA_CHAIN_FLAG_GROUND;
        mb.chains[c1].stiffness_rate = 6.0f;
        mb.chains[c1].damping_rate = 3.0f;
        mb.chains[c1].aero_drag = 0.8f;
        mb.chains[c1].aero_lift = 0.2f;
        mb.chains[c1].wind_response = 1.0f;
        mb.chains[c1].root_linear_inertia_scale = 0.5f;
        mb.chains[c1].root_angular_inertia_scale = 0.75f;

        // Chain 2: INERTIAL_PENDULUM + angular speed cap
        const uint32_t c2 = mb.add_hanging_chain(4u, 0.05f, 2);
        mb.chains[c2].solver_profile = MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM;
        mb.chains[c2].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_SPEED_CAP;
        mb.chains[c2].stiffness_rate = 18.0f;
        mb.chains[c2].damping_rate = 5.0f;
        mb.chains[c2].max_speed_mps = 6.0f;
        for (uint32_t i = 1u; i < mb.nodes[c2].size(); ++i) {
            mb.nodes[c2][i].flags = MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED;
            mb.nodes[c2][i].max_angular_speed = 12.0f;
        }

        // Swept capsule + near barrier + sphere collider
        MiyuraColliderDesc cap = default_capsule_collider(0, 0xFFFFFFFFu, -0.06f, -0.18f, -0.02f, 0.06f, -0.16f, 0.03f, 0.035f);
        cap.flags |= MIYURA_COLL_FLAG_NEAR_BARRIER;
        cap.barrier_width = 0.015f;
        cap.barrier_stiffness = 0.35f;
        mb.colliders.push_back(cap);

        MiyuraColliderDesc sph = default_sphere_collider(0, 0xFFFFFFFFu, 0.02f, -0.28f, 0.0f, 0.045f);
        mb.colliders.push_back(sph);

        if (with_sheets) {
            mb.chains[c0].flags |= MIYURA_CHAIN_FLAG_SHEET_GUARD;
            mb.chains[c0].sheet_guard_mask = 1u;

            // Sheet 0: CLOSED_RING (8 cols x 4 rows, subdiv=1, SURFACE_MESH)
            {
                const uint32_t C = 8u, R = 4u;
                std::vector<float> rest(C * R * 3u, 0.0f);
                std::vector<uint32_t> nflags(C * R, 0u);
                for (uint32_t r = 0; r < R; ++r) {
                    const float rad = 0.14f + 0.04f * static_cast<float>(r);
                    const float y = -0.08f * static_cast<float>(r);
                    for (uint32_t c = 0; c < C; ++c) {
                        const double th = (2.0 * 3.14159265358979323846 * c) / C;
                        const size_t idx = static_cast<size_t>(r * C + c);
                        rest[idx * 3u + 0u] = static_cast<float>(rad * std::cos(th));
                        rest[idx * 3u + 1u] = y;
                        rest[idx * 3u + 2u] = static_cast<float>(rad * std::sin(th));
                        if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
                    }
                }
                sheet_rest.push_back(rest);
                sheet_flags.push_back(nflags);

                MiyuraSheetDesc sd{};
                sd.struct_size = sizeof sd;
                sd.topology_kind = MIYURA_SHEET_TOPO_CLOSED_RING;
                sd.binding_mode = MIYURA_SHEET_BIND_SURFACE_MESH;
                sd.subdiv_level = 1u;
                sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_WIND | MIYURA_SHEET_FLAG_GROUND |
                           MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_SWEPT_CCD | MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT;
                sd.col_count = C;
                sd.row_count = R;
                sd.xpbd_iterations = 4u;
                sd.root_transform_slot = 0;
                sd.ref_frame_slot = -1;
                sd.collision_layer_mask = 0xFFFFFFFFu;
                sd.area_density = 0.25f;
                sd.warp_compliance = 1.0e-5f;
                sd.weft_compliance = 2.0e-5f;
                sd.shear_compliance = 1.0e-4f;
                sd.bend_compliance = 5.0e-3f;
                sd.edge_bend_boost = 1.0f;
                sd.damping_rate = 2.5f;
                sd.aero_drag = 0.9f;
                sd.aero_lift = 0.2f;
                sd.gravity_scale = 1.0f;
                sd.root_linear_inertia_scale = 0.6f;
                sd.root_angular_inertia_scale = 0.8f;
                sd.thickness = 0.008f;
                sd.surface_friction = 0.25f;
                sd.wind_response = 1.0f;
                sd.max_speed_mps = 12.0f;
                sheets.push_back(sd);
                total_sheet_bones += C * R;
                total_surface_verts += (2u * C) * R;
            }

            // Sheet 1: OPEN_GRID (5 cols x 4 rows, subdiv=1, BONE_LATTICE, EDGE_ANTI_CURL)
            {
                const uint32_t C = 5u, R = 4u;
                std::vector<float> rest(C * R * 3u, 0.0f);
                std::vector<uint32_t> nflags(C * R, 0u);
                for (uint32_t r = 0; r < R; ++r) {
                    for (uint32_t c = 0; c < C; ++c) {
                        const size_t idx = static_cast<size_t>(r * C + c);
                        rest[idx * 3u + 0u] = (static_cast<float>(c) - 2.0f) * 0.07f;
                        rest[idx * 3u + 1u] = -0.07f * static_cast<float>(r);
                        rest[idx * 3u + 2u] = -0.25f;
                        if (r == 0u) nflags[idx] = MIYURA_SHEET_NODE_FLAG_PINNED;
                    }
                }
                sheet_rest.push_back(rest);
                sheet_flags.push_back(nflags);

                MiyuraSheetDesc sd{};
                sd.struct_size = sizeof sd;
                sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
                sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
                sd.subdiv_level = 1u;
                sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_WIND | MIYURA_SHEET_FLAG_GROUND |
                           MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_EDGE_ANTI_CURL | MIYURA_SHEET_FLAG_SWEPT_CCD;
                sd.col_count = C;
                sd.row_count = R;
                sd.xpbd_iterations = 4u;
                sd.root_transform_slot = 1;
                sd.ref_frame_slot = -1;
                sd.collision_layer_mask = 0xFFFFFFFFu;
                sd.area_density = 0.22f;
                sd.warp_compliance = 1.0e-5f;
                sd.weft_compliance = 2.0e-5f;
                sd.shear_compliance = 1.5e-4f;
                sd.bend_compliance = 8.0e-3f;
                sd.edge_bend_boost = 3.0f;
                sd.damping_rate = 2.0f;
                sd.aero_drag = 1.1f;
                sd.aero_lift = 0.3f;
                sd.gravity_scale = 1.0f;
                sd.root_linear_inertia_scale = 0.8f;
                sd.root_angular_inertia_scale = 1.0f;
                sd.thickness = 0.006f;
                sd.surface_friction = 0.2f;
                sd.wind_response = 1.2f;
                sd.max_speed_mps = 12.0f;
                sheets.push_back(sd);
                total_sheet_bones += C * R;
            }
        }

        mb.finalize();
        for (size_t i = 0; i < sheets.size(); ++i) {
            sheets[i].rest_positions_xyz = sheet_rest[i].data();
            sheets[i].node_flags = sheet_flags[i].data();
        }
        mb.desc.sheet_count = static_cast<uint32_t>(sheets.size());
        mb.desc.sheets = sheets.empty() ? nullptr : sheets.data();
    }
};

float delta_at(uint32_t k, bool variable) {
    if (!variable) return 1.0f / 60.0f;
    return (k % 3u == 0u) ? (1.0f / 120.0f) : ((k % 5u == 0u) ? (1.0f / 30.0f) : (1.0f / 60.0f));
}

// FrameBuilder is non-copyable (finalize points `in` at its own members): the caller constructs it with
// delta_at(k, variable) and this fills it in place.
void fill_frame_at(FrameBuilder& fb, uint32_t k) {
    fb.in.frame_index = k;
    fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
    fb.in.flags = MIYURA_FRAME_FLAG_DIAG_RESIDUALS;
    const double a = 0.55 * std::sin(0.07 * k) + 0.18 * std::sin(0.31 * k);
    for (uint32_t p = 0; p < 3u; ++p) {
        fb.roots[p] = mat_rot_z(a, 0.15f * static_cast<float>(p) + 0.04f * static_cast<float>(std::sin(0.05 * k)),
                                0.90f, 0.0f);
    }
    fb.coll_mats[0] = mat_translate(0.02f * static_cast<float>(std::sin(0.11 * k)), 0.90f, 0.0f);
    fb.has_wind = true;
    fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST | MIYURA_WIND_FLAG_SPATIAL_PHASE;
    fb.wind.base_velocity_mps[0] = 1.5f;
    fb.wind.base_velocity_mps[2] = 0.4f;
    fb.wind.gust_amplitude_mps = 0.8f;
    fb.wind.gust_freq_hz = 0.75f;
    fb.wind.spatial_wave_number = 2.0f;
    fb.wind.turbulence_amplitude_mps = 0.3f;
    fb.wind.turbulence_freq_hz = 2.1f;
    fb.wind.seed = 42u;
    fb.finalize();
}

bool one_frame(MiyuraInstance* inst, const Scene& s, uint32_t k, bool variable, Hash* h, uint64_t hits[4]) {
    FrameBuilder fb(3u, 1u, delta_at(k, variable));
    fill_frame_at(fb, k);
    if (s.total_surface_verts > 0u) {
        fb.in.flags |= MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE;
    }
    OutputBuffer ob(s.mb.total_chain_nodes());
    std::vector<float> sheet_bones(static_cast<size_t>(s.total_sheet_bones) * 16u, 0.0f);
    std::vector<float> surf_pos(static_cast<size_t>(s.total_surface_verts) * 3u, 0.0f);
    std::vector<float> surf_nrm(static_cast<size_t>(s.total_surface_verts) * 3u, 0.0f);
    if (s.total_sheet_bones > 0u) {
        ob.out.sheet_bone_capacity = s.total_sheet_bones;
        ob.out.out_sheet_bone_transforms_4x4 = sheet_bones.data();
    }
    if (s.total_surface_verts > 0u) {
        ob.out.sheet_surface_vertex_capacity = s.total_surface_verts;
        ob.out.out_sheet_surface_positions_xyz = surf_pos.data();
        ob.out.out_sheet_surface_normals_xyz = surf_nrm.data();
    }
    const MiyuraStatus st = miyura_step(inst, &fb.in, &ob.out);
    if (st != MIYURA_OK) {
        std::fprintf(stderr, "miyura_step failed at frame %u status=%d\n", k, static_cast<int>(st));
        return false;
    }
    h->add(&st, sizeof st);
    h->add(ob.chain_mats.data(), ob.chain_mats.size() * sizeof(float));
    if (!sheet_bones.empty()) h->add(sheet_bones.data(), sheet_bones.size() * sizeof(float));
    if (!surf_pos.empty()) h->add(surf_pos.data(), surf_pos.size() * sizeof(float));
    if (!surf_nrm.empty()) h->add(surf_nrm.data(), surf_nrm.size() * sizeof(float));

    MiyuraFrameStats agg{};
    agg.struct_size = sizeof agg;
    if (miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &agg) != MIYURA_OK) return false;
    h->add(&agg, sizeof agg);
    hits[0] += agg.hit_counts[MIYURA_HIT_COLLIDER_POINT] + agg.hit_counts[MIYURA_HIT_COLLIDER_SWEPT];
    hits[1] += agg.hit_counts[MIYURA_HIT_BARRIER];
    hits[2] += agg.hit_counts[MIYURA_HIT_GROUND];
    hits[3] += agg.hit_counts[MIYURA_HIT_ANGLE_LIMIT];
    return true;
}

std::vector<uint8_t> save_snap(MiyuraInstance* inst) {
    size_t sz = 0u;
    if (miyura_snapshot_size(inst, &sz) != MIYURA_OK) return {};
    std::vector<uint8_t> b(sz);
    size_t written = 0u;
    if (miyura_snapshot_save(inst, b.data(), b.size(), &written) != MIYURA_OK || written != sz) {
        return {};
    }
    return b;
}

const char* kNames[3] = {"substep_fixed", "variable_dt_clamped", "dual_solver_sheet"};

int run_mode(const char* snap_path) {
    std::FILE* fo = std::fopen(snap_path, "wb");
    if (!fo) return 2;
    for (int sc = 0; sc < 3; ++sc) {
        const bool variable = (sc == 1);
        const bool with_sheets = (sc == 2);
        Scene s(variable ? MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED : MIYURA_TIME_POLICY_SUBSTEP_FIXED, with_sheets);
        MiyuraInstance* inst = nullptr;
        if (miyura_create(&s.mb.desc, &inst) != MIYURA_OK || !inst) {
            std::fprintf(stderr, "miyura_create failed for %s\n", kNames[sc]);
            std::fclose(fo);
            return 3;
        }
        FrameBuilder f0(3u, 1u, delta_at(0u, variable));
        fill_frame_at(f0, 0u);
        if (miyura_reset(inst, &f0.in, 8u) != MIYURA_OK) {
            std::fprintf(stderr, "miyura_reset failed for %s\n", kNames[sc]);
            miyura_destroy(inst);
            std::fclose(fo);
            return 3;
        }

        Hash all, tail;
        uint64_t hits[4] = {};
        bool ok = true;
        std::vector<uint8_t> snap;
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            Hash fh;
            ok = one_frame(inst, s, k, variable, &fh, hits) && ok;
            all.add(&fh.h, sizeof fh.h);
            if (k > kCut) tail.add(&fh.h, sizeof fh.h);
            if (k == kCut) snap = save_snap(inst);
        }
        const std::vector<uint8_t> fin = save_snap(inst);
        Hash sh, fhash;
        sh.add(snap.data(), snap.size());
        fhash.add(fin.data(), fin.size());

        const uint32_t n = static_cast<uint32_t>(snap.size());
        std::fwrite(&n, 4, 1, fo);
        std::fwrite(snap.data(), 1, snap.size(), fo);

        std::printf("%s hits coll=%llu barrier=%llu ground=%llu angle=%llu\n", kNames[sc],
                    static_cast<unsigned long long>(hits[0]), static_cast<unsigned long long>(hits[1]),
                    static_cast<unsigned long long>(hits[2]), static_cast<unsigned long long>(hits[3]));
        std::printf("%s ok=%d all=%016llx tail=%016llx snap=%016llx(%u B) final_state=%016llx\n",
                    kNames[sc], ok ? 1 : 0,
                    static_cast<unsigned long long>(all.h),
                    static_cast<unsigned long long>(tail.h),
                    static_cast<unsigned long long>(sh.h), n,
                    static_cast<unsigned long long>(fhash.h));
        miyura_destroy(inst);
    }
    std::fclose(fo);
    return 0;
}

int resume_mode(const char* snap_path) {
    std::FILE* fi = std::fopen(snap_path, "rb");
    if (!fi) return 2;
    for (int sc = 0; sc < 3; ++sc) {
        const bool variable = (sc == 1);
        const bool with_sheets = (sc == 2);
        uint32_t n = 0u;
        if (std::fread(&n, 4, 1, fi) != 1) { std::fclose(fi); return 4; }
        std::vector<uint8_t> snap(n);
        if (std::fread(snap.data(), 1, n, fi) != n) { std::fclose(fi); return 4; }

        Scene s(variable ? MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED : MIYURA_TIME_POLICY_SUBSTEP_FIXED, with_sheets);
        MiyuraInstance* inst = nullptr;
        if (miyura_create(&s.mb.desc, &inst) != MIYURA_OK || !inst) { std::fclose(fi); return 3; }

        const MiyuraStatus ls = miyura_snapshot_load(inst, snap.data(), snap.size());
        Hash tail;
        uint64_t hits[4] = {};
        bool ok = (ls == MIYURA_OK);
        for (uint32_t k = kCut + 1u; k <= kFrames; ++k) {
            Hash fh;
            ok = one_frame(inst, s, k, variable, &fh, hits) && ok;
            tail.add(&fh.h, sizeof fh.h);
        }
        const std::vector<uint8_t> fin = save_snap(inst);
        Hash fhash;
        fhash.add(fin.data(), fin.size());
        std::printf("%s ok=%d tail=%016llx final_state=%016llx\n", kNames[sc], ok ? 1 : 0,
                    static_cast<unsigned long long>(tail.h),
                    static_cast<unsigned long long>(fhash.h));
        miyura_destroy(inst);
    }
    std::fclose(fi);
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    if (argc != 3) {
        std::fprintf(stderr, "usage: xplat_check run|resume <snapshot file>\n");
        return 1;
    }
    if (std::strcmp(argv[1], "run") == 0) return run_mode(argv[2]);
    if (std::strcmp(argv[1], "resume") == 0) return resume_mode(argv[2]);
    return 1;
}
