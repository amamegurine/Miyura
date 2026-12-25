// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Fnv64 {
    uint64_t h = 1469598103934665603ULL;
    void add(const void* p, size_t n) {
        const uint8_t* b = static_cast<const uint8_t*>(p);
        for (size_t i = 0; i < n; ++i) {
            h ^= b[i];
            h *= 1099511628211ULL;
        }
    }
};

// frames: windy frames pressing the chain into the ring. out_tail_step: largest frame-to-frame tip displacement over
// the last 20 frames (resting contact must settle, not buzz).
// pressed: no wind, a spring chain whose root hangs 0.5 cm outside the ring, i.e. 1.5 cm deep inside the guard margin
// (thickness 1 cm + node radius 1 cm) -> the guard pushes it out once and then holds a resting contact.
// out_overshoot: largest tip clearance minus the settled clearance of the last frame (velocity injected by the push
// launches the bent chain past its resting contact).
float run_outer_chain_vs_ring(bool enable_sheet_guard, uint64_t* out_guard_hits, uint32_t frames = 35u,
                              float* out_tail_step = nullptr, bool pressed = false, float* out_overshoot = nullptr,
                              float root_x_pressed = 0.205f, uint32_t topology = MIYURA_SHEET_TOPO_CLOSED_RING,
                              float* out_last_gap = nullptr) {
    const float root_x = pressed ? root_x_pressed : 0.24f;
    const uint32_t C = 12u, R = 5u;
    std::vector<float> rest(C * R * 3u, 0.0f);
    std::vector<uint32_t> nflags(C * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rad = 0.20f;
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
    sd.topology_kind = topology;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.area_density = 0.40f;
    sd.warp_compliance = 1.0e-5f;
    sd.weft_compliance = 1.0e-5f;
    sd.shear_compliance = 1.0e-4f;
    sd.bend_compliance = 1.0e-4f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 4.0f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.01f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nflags.data();

    // Outer 1D chain hanging at x = +0.24 (4 cm outside the r = 0.20 closed ring), blown inward along -X
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 2u;
    const uint32_t ch = mb.add_hanging_chain(6u, 0.06f, 1);
    mb.chains[ch].solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
    mb.chains[ch].flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND |
                          (enable_sheet_guard ? MIYURA_CHAIN_FLAG_SHEET_GUARD : 0u);
    mb.chains[ch].sheet_guard_mask = enable_sheet_guard ? 1u : 0u;
    mb.chains[ch].stiffness_rate = 0.0f;
    mb.chains[ch].damping_rate = 2.0f;
    mb.chains[ch].wind_response = 2.5f;
    if (pressed) {
        mb.chains[ch].solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
        mb.chains[ch].flags = MIYURA_CHAIN_FLAG_GRAVITY | (enable_sheet_guard ? MIYURA_CHAIN_FLAG_SHEET_GUARD : 0u);
        mb.chains[ch].stiffness_rate = 20.0f;
        mb.chains[ch].damping_rate = 36.0f;  // zeta = 0.9
    }
    for (uint32_t i = 0; i < 6u; ++i) mb.nodes[ch][i].radius = 0.01f;
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    FrameBuilder f0(2u, 0u);
    f0.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
    f0.roots[1] = mat_translate(root_x, 0.98f, 0.0f);
    f0.finalize();
    CHECK_EQ(miyura_reset(inst, &f0.in, 0u), MIYURA_OK);

    OutputBuffer ob(mb.total_chain_nodes());
    std::vector<float> sb(C * R * 16u, 0.0f);
    ob.out.sheet_bone_capacity = C * R;
    ob.out.out_sheet_bone_transforms_4x4 = sb.data();

    float min_gap = 1.0e9f;
    uint64_t guard_hits = 0u;
    uint32_t p_cnt = 0u;
    CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
    std::vector<MiyuraSheetDebugParticle> pts(p_cnt);
    // subdiv 1 doubles the columns: 2C on a closed ring, 2C - 1 on an open grid (no wrap column); rows stay R
    const uint32_t Cv = (topology == MIYURA_SHEET_TOPO_CLOSED_RING) ? 2u * C : 2u * C - 1u;
    CHECK_EQ(p_cnt, Cv * R);

    float prev_tip[3] = {0.0f, 0.0f, 0.0f}, tail_step = 0.0f, max_gap = -1.0e9f, last_gap = 0.0f;
    for (uint32_t k = 1u; k <= frames; ++k) {
        FrameBuilder fb(2u, 0u);
        fb.roots[0] = mat_translate(0.0f, 1.0f, 0.0f);
        fb.roots[1] = mat_translate(root_x, 0.98f, 0.0f);
        fb.has_wind = !pressed;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
        fb.wind.base_velocity_mps[0] = -8.0f;  // push outer chain directly inward into the closed ring
        fb.in.frame_index = k;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);

        MiyuraFrameStats cs{};
        cs.struct_size = sizeof cs;
        CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_CHAIN, 0, &cs), MIYURA_OK);
        guard_hits += cs.hit_counts[MIYURA_HIT_SHEET_GUARD];

        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, pts.data(), p_cnt, &p_cnt, nullptr, 0u, nullptr), MIYURA_OK);
        // Compute true radial clearance of chain tip relative to the closed ring's radial surface
        float ring_r_avg = 0.0f;
        for (uint32_t cv = 0; cv < Cv; ++cv) {
            const auto& sp = pts[(R - 1u) * Cv + cv].pos;  // bottom row
            ring_r_avg += std::sqrt(sp[0] * sp[0] + sp[2] * sp[2]);
        }
        ring_r_avg /= static_cast<float>(Cv);
        float tip[3];
        ob.node_pos(5u, tip);
        const float tip_r = std::sqrt(tip[0] * tip[0] + tip[2] * tip[2]);
        float gap = tip_r - ring_r_avg;
        if (topology != MIYURA_SHEET_TOPO_CLOSED_RING) {
            // an open sheet deforms as a whole: measure against the radius of the sheet particle nearest the tip
            float best = 1.0e30f, r_near = ring_r_avg;
            for (uint32_t q = 0; q < p_cnt; ++q) {
                const auto& sp = pts[q].pos;
                const float dx = sp[0] - tip[0], dy = sp[1] - tip[1], dz = sp[2] - tip[2];
                const float d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best) {
                    best = d2;
                    r_near = std::sqrt(sp[0] * sp[0] + sp[2] * sp[2]);
                }
            }
            gap = tip_r - r_near;
        }
        if (gap < min_gap) min_gap = gap;
        if (gap > max_gap) max_gap = gap;
        last_gap = gap;
        if (k + 20u > frames && k > 1u) {
            const float dx = tip[0] - prev_tip[0], dy = tip[1] - prev_tip[1], dz = tip[2] - prev_tip[2];
            const float st = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (st > tail_step) tail_step = st;
        }
        prev_tip[0] = tip[0];
        prev_tip[1] = tip[1];
        prev_tip[2] = tip[2];
    }
    if (out_guard_hits) *out_guard_hits = guard_hits;
    if (out_tail_step) *out_tail_step = tail_step;
    if (out_overshoot) *out_overshoot = max_gap - last_gap;
    if (out_last_gap) *out_last_gap = last_gap;
    miyura_destroy(inst);
    return min_gap;
}

}  // namespace

TEST(dual_solver_zero_sheet_0ulp_phase1_identity) {
    // The substep_fixed chain-only scene of xplat_check (sheet_count == 0)
    // must match the recorded hashes and the 2528 B snapshot bit for bit.
    ModelBuilder mb;
    mb.desc.root_transform_slot_count = 3u;
    mb.desc.collider_transform_slot_count = 1u;
    mb.time_cfg.policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    mb.time_cfg.max_substeps = 4u;
    mb.time_cfg.fixed_dt_seconds = 1.0f / 60.0f;
    mb.time_cfg.max_dt_clamp = 0.05f;
    mb.time_cfg.time_scale = 1.0f;

    mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
    mb.ground.normal[0] = 0.0f; mb.ground.normal[1] = 1.0f; mb.ground.normal[2] = 0.0f;
    mb.ground.offset = 0.62f;
    mb.ground.restitution = 0.25f;
    mb.ground.static_friction = 0.4f;
    mb.ground.dynamic_friction = 0.2f;
    mb.ground.stiffness_scale = 1.0f;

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

    MiyuraColliderDesc cap = default_capsule_collider(0, 0xFFFFFFFFu, -0.06f, -0.18f, -0.02f, 0.06f, -0.16f, 0.03f, 0.035f);
    cap.flags |= MIYURA_COLL_FLAG_NEAR_BARRIER;
    cap.barrier_width = 0.015f;
    cap.barrier_stiffness = 0.35f;
    mb.colliders.push_back(cap);
    mb.colliders.push_back(default_sphere_collider(0, 0xFFFFFFFFu, 0.02f, -0.28f, 0.0f, 0.045f));
    mb.finalize();

    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);

    auto fill_f = [](FrameBuilder& fb, uint32_t k) {  // filled in place: `fb.in` points at fb's own members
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
    };

    FrameBuilder f0(3u, 1u, 1.0f / 60.0f);
    fill_f(f0, 0u);
    CHECK_EQ(miyura_reset(inst, &f0.in, 8u), MIYURA_OK);

    Fnv64 all, tail;
    std::vector<uint8_t> mid_snap;
    for (uint32_t k = 1u; k <= 240u; ++k) {
        FrameBuilder fb(3u, 1u, 1.0f / 60.0f);
        fill_f(fb, k);
        OutputBuffer ob(mb.total_chain_nodes());
        const MiyuraStatus st = miyura_step(inst, &fb.in, &ob.out);
        CHECK_EQ(st, MIYURA_OK);
        Fnv64 fh;
        fh.add(&st, sizeof st);
        fh.add(ob.chain_mats.data(), ob.chain_mats.size() * sizeof(float));
        MiyuraFrameStats agg{};
        agg.struct_size = sizeof agg;
        CHECK_EQ(miyura_read_stats(inst, MIYURA_BODY_KIND_ALL, -1, &agg), MIYURA_OK);
        fh.add(&agg, sizeof agg);
        all.add(&fh.h, sizeof fh.h);
        if (k > 120u) tail.add(&fh.h, sizeof fh.h);
        if (k == 120u) {
            size_t sz = 0u, wr = 0u;
            CHECK_EQ(miyura_snapshot_size(inst, &sz), MIYURA_OK);
            mid_snap.resize(sz);
            CHECK_EQ(miyura_snapshot_save(inst, mid_snap.data(), sz, &wr), MIYURA_OK);
        }
    }

    size_t sz = 0u, wr = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &sz), MIYURA_OK);
    std::vector<uint8_t> fin_snap(sz);
    CHECK_EQ(miyura_snapshot_save(inst, fin_snap.data(), sz, &wr), MIYURA_OK);

    Fnv64 sh, fhash;
    sh.add(mid_snap.data(), mid_snap.size());
    fhash.add(fin_snap.data(), fin_snap.size());

    // Same snapshot and trajectory, bit for bit.
    CHECK_EQ(mid_snap.size(), static_cast<size_t>(2528u));
    CHECK_EQ(all.h, 0xb64e5e958b40235aULL);
    CHECK_EQ(tail.h, 0x89cf39adcec378d6ULL);
    CHECK_EQ(sh.h, 0x36b9c6189d707702ULL);
    CHECK_EQ(fhash.h, 0xb4d556b7b478fe72ULL);

    miyura_destroy(inst);
}

TEST(dual_solver_sheet_guard_blocks_outer_chain_penetration) {
    uint64_t hits_off = 0u, hits_on = 0u;
    const float min_gap_off = run_outer_chain_vs_ring(false, &hits_off);
    const float min_gap_on = run_outer_chain_vs_ring(true, &hits_on);

    CHECK_EQ(hits_off, 0u);
    CHECK(hits_on >= 1u);
    // Without SHEET_GUARD chain swings deeply inside the ring (gap < -0.05 m); with SHEET_GUARD stays outside!
    CHECK(min_gap_off < -0.05f);
    CHECK(min_gap_on > -0.005f);
    CHECK(min_gap_on > min_gap_off + 0.05f);
}

TEST(dual_solver_sheet_guard_push_adds_no_velocity) {
    // A spring chain starting 1.5 cm deep inside the guard margin: the projection moves p and p_prev together, so the
    // nodes are not launched outward by pen / h; the chain bends out onto its resting contact without overshooting it.
    uint64_t hits = 0u;
    float tail_step = 1.0f, overshoot = 1.0f;
    const float min_gap = run_outer_chain_vs_ring(true, &hits, 180u, &tail_step, true, &overshoot);
    CHECK(hits >= 1u);
    CHECK(min_gap > -0.005f);
    CHECK(overshoot < 0.002f);  // < 2 mm past the settled contact
    CHECK(tail_step < 2.0e-4f); // < 0.2 mm per frame once settled
}

TEST(dual_solver_open_sheet_guard_keeps_each_node_on_its_side) {
    // Open sheet: no outward direction exists, so each node stays on the side its previous substep was on. One chain
    // rests 0.5 cm outside the sheet (radius 0.205 m at angle pi), one 0.5 cm inside (0.195 m); both are inside the
    // 2 cm guard margin and must be pushed away on their own side, never through the sheet.
    uint64_t hits_out = 0u, hits_in = 0u;
    float gap_out = 0.0f, gap_in = 0.0f;
    run_outer_chain_vs_ring(true, &hits_out, 120u, nullptr, true, nullptr, -0.205f, MIYURA_SHEET_TOPO_OPEN_GRID, &gap_out);
    run_outer_chain_vs_ring(true, &hits_in, 120u, nullptr, true, nullptr, -0.195f, MIYURA_SHEET_TOPO_OPEN_GRID, &gap_in);
    CHECK(hits_out >= 1u);
    CHECK(hits_in >= 1u);
    CHECK(gap_out > 0.005f);
    CHECK(gap_in < -0.005f);
}

TFW_MAIN()
