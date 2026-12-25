// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kMoving = MIYURA_SHEET_FLAG_MOVING_BODY;

struct Fabric {
    float density, warp, weft, shear, bend, damping;
};
constexpr Fabric kCotton{0.18f, 5.0e-6f, 1.5e-5f, 3.0e-4f, 1.2e-2f, 2.6f};
constexpr Fabric kLeather{0.85f, 5.0e-7f, 1.5e-6f, 2.0e-5f, 3.0e-4f, 4.8f};

struct Spec {
    Fabric fabric = kCotton;
    uint32_t cols = 4u, rows = 4u, subdiv = 0u, flags = 0u;  // flags: on top of gravity and rest shape
    bool ring = false;
    bool rest_shape = true;
    float inertia = 1.0f;
    float fixed_dt = 1.0f / 60.0f;
    bool two_slots = false;  // the left half of the columns follows slot 1 (translation), the right half slot 2 (rotation)
    bool capsule = false;    // a capsule in collider slot 0
    bool air = false;        // air drag and ambient wind
    float air_follow = 0.0f;
};

constexpr float kSlotX[2] = {0.05f, 0.25f};

// One sheet with a pinned top row, stepped at 60 frames per second.
struct Sim {
    std::vector<float> rest, bones;
    std::vector<uint32_t> nflags;
    std::vector<MiyuraSheetColumnAttach> attach;
    MiyuraSheetDesc sd{};
    ModelBuilder mb;
    MiyuraInstance* inst = nullptr;
    OutputBuffer ob{0u};
    bool two_slots;
    uint64_t frame = 0u;
    float wind_z = 0.0f;  // ambient wind along +z, m/s

    Sim(const Spec& k, const std::vector<float>& positions) : rest(positions), two_slots(k.two_slots) {
        const uint32_t n = k.cols * k.rows;
        nflags.assign(n, 0u);
        for (uint32_t c = 0; c < k.cols; ++c) nflags[c] = MIYURA_SHEET_NODE_FLAG_PINNED;
        bones.assign(n * 16u, 0.0f);
        sd.struct_size = sizeof sd;
        sd.topology_kind = k.ring ? MIYURA_SHEET_TOPO_CLOSED_RING : MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.subdiv_level = k.subdiv;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY | (k.rest_shape ? MIYURA_SHEET_FLAG_REST_SHAPE : 0u) | k.flags;
        sd.col_count = k.cols;
        sd.row_count = k.rows;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = k.capsule ? 1u : 0u;
        sd.area_density = k.fabric.density;
        sd.warp_compliance = k.fabric.warp;
        sd.weft_compliance = k.fabric.weft;
        sd.shear_compliance = k.fabric.shear;
        sd.bend_compliance = k.fabric.bend;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = k.fabric.damping;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = k.inertia;
        sd.root_angular_inertia_scale = k.inertia;
        sd.thickness = 0.008f;
        sd.surface_friction = 0.2f;
        sd.max_speed_mps = 30.0f;
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nflags.data();
        if (k.air) {
            sd.flags |= MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_WIND;
            sd.aero_drag = 1.10f;
            sd.aero_lift = 0.25f;
            sd.wind_response = 1.0f;
        }
        sd.air_follow = k.air_follow;
        if (two_slots) {
            attach.assign(k.cols, MiyuraSheetColumnAttach{});
            for (uint32_t c = 0; c < k.cols; ++c) {
                const uint32_t half = c < k.cols / 2u ? 0u : 1u;
                MiyuraSheetColumnAttach& a = attach[c];
                a.struct_size = sizeof a;
                a.transform_slot = static_cast<int32_t>(1u + half);
                a.flags = half ? MIYURA_SHEET_ATTACH_FLAG_ROTATION : 0u;
                for (int e = 0; e < 16; ++e) a.root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
                a.root_in_slot_rest[3] = -kSlotX[half];
            }
            sd.column_attach = attach.data();
            mb.desc.root_transform_slot_count = 3u;
        }
        if (k.capsule) {
            MiyuraColliderDesc w = default_capsule_collider(0, 1u, -0.2f, -0.2f, 0.0f, 0.5f, -0.2f, 0.0f, 0.05f);
            w.surface_friction = 0.3f;
            mb.colliders.push_back(w);
            mb.desc.collider_transform_slot_count = 1u;
        }
        mb.time_cfg.fixed_dt_seconds = k.fixed_dt;
        mb.time_cfg.max_substeps = 8u;
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        ob.out.sheet_bone_capacity = n;
        ob.out.out_sheet_bone_transforms_4x4 = bones.data();
    }
    Sim(const Sim&) = delete;
    Sim& operator=(const Sim&) = delete;
    ~Sim() { miyura_destroy(inst); }

    // Body (all root slots) moved to (x, 0, z), collider to z = cz; returns the real node positions. `reset` on the first.
    std::vector<float> step(float x = 0.0f, float z = 0.0f, float cz = 0.0f, bool reset = false) {
        std::vector<Mat4> roots{mat_translate(x, 0.0f, z)};
        if (two_slots)
            for (float at : kSlotX) roots.push_back(mat_translate(x + at, 0.0f, z));
        return step_slots(roots, cz, reset);
    }
    // The same with every root slot given.
    std::vector<float> step_slots(const std::vector<Mat4>& roots, float cz, bool reset) {
        FrameBuilder fb(static_cast<uint32_t>(roots.size()), static_cast<uint32_t>(mb.colliders.size()));
        fb.roots = roots;
        if (!fb.coll_mats.empty()) fb.coll_mats[0] = mat_translate(0.0f, 0.0f, cz);
        fb.has_wind = wind_z != 0.0f;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
        fb.wind.base_velocity_mps[2] = wind_z;
        fb.in.flags = reset ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.in.frame_index = frame++;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        std::vector<float> p;
        for (size_t q = 0; q < bones.size(); q += 16u) p.insert(p.end(), {bones[q + 3u], bones[q + 7u], bones[q + 11u]});
        return p;
    }
};

// Vertical open sheet, nodes d apart, each row `flare` further out than the one above.
std::vector<float> grid(uint32_t cols, uint32_t rows, float d, float flare) {
    std::vector<float> p;
    for (uint32_t r = 0; r < rows; ++r)
        for (uint32_t c = 0; c < cols; ++c)
            p.insert(p.end(), {d * static_cast<float>(c), -d * static_cast<float>(r), flare * static_cast<float>(r)});
    return p;
}

// Largest movement of any node in one frame, in mm.
float largest_step_mm(const std::vector<float>& a, const std::vector<float>& b) {
    float m = 0.0f;
    for (size_t i = 0; i < a.size(); i += 3u) {
        const float x = a[i] - b[i], y = a[i + 1u] - b[i + 1u], z = a[i + 2u] - b[i + 2u];
        m = std::fmax(m, std::sqrt(x * x + y * y + z * z));
    }
    return 1000.0f * m;
}

// Plays `frames` frames with the body swaying by x(frame) and returns the largest node step over the last 30.
template <class Sway>
float tail_step_mm(Sim& s, uint32_t frames, Sway x) {
    std::vector<float> prev = s.step(x(0u), 0.0f, 0.0f, true);
    float m = 0.0f;
    for (uint32_t f = 1u; f <= frames; ++f) {
        const std::vector<float> p = s.step(x(f));
        if (f + 30u > frames) m = std::fmax(m, largest_step_mm(p, prev));
        prev = p;
    }
    return m;
}

struct Lead {
    float hem = 0.0f;    // mean of how far the hem is ahead of its rest place, mm
    float worst = 0.0f;  // largest distance of any node from its rest place along the motion, mm
};

// A flat sheet carried along +z at 4 m/s for 3 s, without air. root_still: only the columns' own slots move, not the root.
Lead carried(const Spec& k, bool root_still = false) {
    const std::vector<float> rest = grid(k.cols, k.rows, 0.1f, 0.0f);
    Sim s(k, rest);
    std::vector<float> p;
    float z = 0.0f;
    for (uint32_t f = 0u; f <= 180u; ++f) {
        z = 4.0f * static_cast<float>(f) / 60.0f;
        if (root_still)
            p = s.step_slots({mat_identity(), mat_translate(kSlotX[0], 0.0f, z), mat_translate(kSlotX[1], 0.0f, z)}, 0.0f,
                             f == 0u);
        else
            p = s.step(0.0f, z, 0.0f, f == 0u);
    }
    Lead out;
    for (size_t i = 0; i < p.size(); i += 3u) {
        const float e = 1000.0f * (p[i + 2u] - z);  // the sheet is flat: every rest z is 0
        out.worst = std::fmax(out.worst, std::fabs(e));
        if (i / 3u >= static_cast<size_t>(k.cols) * (k.rows - 1u)) out.hem += e / static_cast<float>(k.cols);
    }
    return out;
}

// A flat sheet with air drag after 3 s on a body running along +z at `speed` in wind `wind_z`, in the body's frame.
std::vector<float> aired(Spec k, float speed, float wind_z) {
    k.air = true;
    Sim s(k, grid(k.cols, k.rows, 0.1f, 0.0f));
    s.wind_z = wind_z;
    std::vector<float> p;
    float z = 0.0f;
    for (uint32_t f = 0u; f <= 180u; ++f) {
        z = speed * static_cast<float>(f) / 60.0f;
        p = s.step(0.0f, z, 0.0f, f == 0u);
    }
    for (size_t i = 2u; i < p.size(); i += 3u) p[i] -= z;
    return p;
}

// A sheet on a body turning half a turn per second about the vertical, after 3 s, in the body's frame.
std::vector<float> turned(const Spec& k, const std::vector<float>& rest) {
    Sim s(k, rest);
    std::vector<float> p;
    double angle = 0.0;
    for (uint32_t f = 0u; f <= 180u; ++f) {
        angle = kPi * f / 60.0;
        p = s.step_slots({mat_rot_y(angle, 0.0f, 0.0f, 0.0f)}, 0.0f, f == 0u);
    }
    const float c = static_cast<float>(std::cos(angle)), sn = static_cast<float>(std::sin(angle));
    for (size_t i = 0; i < p.size(); i += 3u) {
        const float x = p[i], z = p[i + 2u];
        p[i] = c * x - sn * z;
        p[i + 2u] = sn * x + c * z;
    }
    return p;
}

// A sheet released level behind its pinned row on a still body: how far the hem still swings between 2 s and 3 s, in mm.
float late_swing_mm(float damping) {
    Spec k;
    k.rest_shape = false;  // it would end the swing by itself
    k.flags = kMoving;
    k.fabric.damping = damping;
    std::vector<float> rest;
    for (uint32_t r = 0; r < 4u; ++r)
        for (uint32_t c = 0; c < 4u; ++c)
            rest.insert(rest.end(), {0.1f * static_cast<float>(c), 0.0f, 0.1f * static_cast<float>(r)});
    Sim s(k, rest);
    float m = 0.0f;
    for (uint32_t f = 0u; f <= 180u; ++f) {
        const std::vector<float> p = s.step(0.0f, 0.0f, 0.0f, f == 0u);
        if (f >= 120u)
            for (size_t i = p.size() - 12u; i < p.size(); i += 3u) m = std::fmax(m, std::fabs(p[i + 2u]));
    }
    return 1000.0f * m;
}

}  // namespace

TEST(a_stiff_fabric_comes_to_rest_at_any_step) {
    // Why the flag exists: the explicit restore overshoots on leather at 1/60 s and never stops (about 200 mm per frame).
    Spec k;
    k.fabric = kLeather;
    const std::vector<float> rest = grid(4u, 4u, 0.1f, 0.02f);
    const auto still = [](uint32_t) { return 0.0f; };
    Sim off(k, rest);
    CHECK(tail_step_mm(off, 240u, still) > 20.0f);
    k.flags = kMoving;
    for (float hz : {60.0f, 120.0f, 240.0f}) {
        k.fixed_dt = 1.0f / hz;
        Sim on(k, rest);
        CHECK(tail_step_mm(on, 240u, still) < 0.05f);
    }
}

TEST(a_bend_compliance_next_to_zero_stays_finite) {
    Spec k;
    k.flags = kMoving;
    k.fabric.bend = 1.0e-38f;  // w^2 = 1 / (bend density) does not fit binary32; step checks the status
    Sim s(k, grid(4u, 4u, 0.1f, 0.02f));
    for (uint32_t f = 0u; f < 10u; ++f) s.step(0.01f * static_cast<float>(f), 0.0f, 0.0f, f == 0u);
}

// A flared skirt ring 5 s after the body began to move by `move`(frame), in the body's frame.
template <class Move>
std::vector<float> ring_after(float inertia, Move move) {
    const uint32_t C = 12u, R = 10u;
    std::vector<float> rest;
    for (uint32_t r = 0; r < R; ++r) {
        const float t = static_cast<float>(r) / static_cast<float>(R - 1u), rad = 0.12f + 0.18f * t;
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            rest.insert(rest.end(), {rad * static_cast<float>(std::cos(th)), -0.6f * t, rad * static_cast<float>(std::sin(th))});
        }
    }
    Spec k;
    k.cols = C;
    k.rows = R;
    k.ring = true;
    k.subdiv = 1u;
    k.inertia = inertia;
    k.flags = kMoving;
    Sim s(k, rest);
    std::vector<float> p;
    double angle = 0.0;
    float x = 0.0f;
    for (uint32_t f = 0u; f < 300u; ++f) {
        move(f, angle, x);
        p = s.step_slots({mat_rot_y(angle, x, 0.0f, 0.0f)}, 0.0f, f == 0u);
    }
    const float c = static_cast<float>(std::cos(angle)), sn = static_cast<float>(std::sin(angle));
    for (size_t i = 0; i < p.size(); i += 3u) {
        const float px = p[i] - x, pz = p[i + 2u];
        p[i] = c * px - sn * pz;
        p[i + 2u] = sn * px + c * pz;
    }
    return p;
}

TEST(a_ring_comes_back_to_its_shape_after_a_stop_or_a_jump) {
    // TODO: not every case does. This ring stays folded (hem 31 cm off) after a 1 m jump without X5 at inertia 0.6, and
    // a 16 x 8 ring (radius 0.13 to 0.30, 0.45 long) ends 4 to 16 cm from its shape after a jump or a 12 rad/s stop.
    const auto still = [](uint32_t, double&, float&) {};
    for (float inertia : {1.0f, 0.6f}) {
        const std::vector<float> rest = ring_after(inertia, still);
        for (double rate : {2.0, 12.0}) {
            const uint32_t stop = rate < 5.0 ? 120u : 107u;  // turning from frame 60 to here, then still again
            const std::vector<float> p = ring_after(inertia, [&](uint32_t f, double& angle, float&) {
                angle = rate * static_cast<double>(f < 60u ? 0u : (f < stop ? f : stop) - 60u) / 60.0;
            });
            CHECK(largest_step_mm(p, rest) < 2.0f);
        }
    }
    const std::vector<float> jumped = ring_after(1.0f, [](uint32_t f, double&, float& x) { x = f < 60u ? 0.0f : 1.0f; });
    CHECK(largest_step_mm(jumped, ring_after(1.0f, still)) < 2.0f);
}

TEST(a_carried_sheet_is_not_pushed_ahead) {
    // Rows follow where the row above ends up, so a constant speed leaves no offset, whatever share of it stage A carries.
    // With two slots, subdivision adds virtual columns that blend the two attachments.
    for (bool two_slots : {false, true}) {
        for (float inertia : {1.0f, 0.6f, 0.0f}) {
            for (const Fabric& fabric : {kCotton, kLeather}) {
                Spec k;
                k.fabric = fabric;
                k.fabric.damping = 0.0f;
                k.inertia = inertia;
                k.two_slots = two_slots;
                k.subdiv = two_slots ? 1u : 0u;
                // only cotton: leather without the flag is unstable and its offset says nothing
                if (fabric.damping == kCotton.damping) CHECK(carried(k).hem > 20.0f);
                k.flags = kMoving;
                CHECK(carried(k).worst < 0.5f);
            }
        }
    }
}

TEST(damping_does_not_drag_a_carried_sheet) {
    for (float inertia : {1.0f, 0.6f, 0.0f}) {
        for (const Fabric& fabric : {kCotton, kLeather}) {
            Spec k;
            k.fabric = fabric;
            k.inertia = inertia;
            k.flags = kMoving;
            CHECK(carried(k).worst < 0.5f);
        }
    }
    // Without the flag it trails. No rest shape here, its old forward push hides the drag; with inertia 0 stage A carries the
    // whole motion and nothing trails either way.
    for (float inertia : {1.0f, 0.6f}) {
        Spec k;
        k.inertia = inertia;
        k.rest_shape = false;
        CHECK(carried(k).hem < -20.0f);
    }
}

TEST(running_through_still_air_is_standing_in_a_head_wind) {
    Spec standing;
    standing.flags = kMoving;
    const std::vector<float> calm = aired(standing, 0.0f, 0.0f);
    const std::vector<float> breeze = aired(standing, 0.0f, -1.0f), gale = aired(standing, 0.0f, -4.0f);
    CHECK(largest_step_mm(gale, calm) > 20.0f);  // the air does move the sheet (about 200 mm)
    for (float inertia : {1.0f, 0.6f, 0.3f}) {
        Spec k = standing;
        k.inertia = inertia;
        CHECK(largest_step_mm(aired(k, 4.0f, 0.0f), gale) < 0.5f);
        k.air_follow = 1.0f;  // all the air comes along
        CHECK(largest_step_mm(aired(k, 4.0f, 0.0f), calm) < 0.5f);
        k.air_follow = 0.75f;  // a quarter of 4 m/s is left
        CHECK(largest_step_mm(aired(k, 4.0f, 0.0f), breeze) < 0.5f);
        Spec off;
        off.inertia = inertia;
        CHECK(largest_step_mm(aired(off, 4.0f, 0.0f), aired(off, 0.0f, -4.0f)) > 20.0f);  // about 38, 180 and 270 mm
    }
}

TEST(damping_does_not_drag_against_a_turn) {
    // The centrifugal flare is real and is there without damping too; damping must not add a twist to it.
    std::vector<float> rest = grid(4u, 4u, 0.1f, 0.0f);
    for (size_t i = 0; i < rest.size(); i += 3u) rest[i] += 0.15f;  // 15 to 45 cm from the axis
    for (float inertia : {1.0f, 0.6f}) {
        for (uint32_t flags : {0u, kMoving}) {
            Spec k;
            k.inertia = inertia;
            k.flags = flags;
            const std::vector<float> damped = turned(k, rest);
            k.fabric.damping = 0.0f;
            const float apart = largest_step_mm(damped, turned(k, rest));
            if (flags == 0u) CHECK(apart > 5.0f);  // about 19 and 11 mm
            else CHECK(apart < 0.5f);
        }
    }
}

TEST(a_turning_flared_ring_is_not_twisted) {
    // Each row of a flared skirt turns on a larger circle than the one above. A restore damped against the velocity of the
    // row above alone reads that difference as motion and pushes against the turn, row after row.
    const uint32_t C = 16u, R = 8u;
    std::vector<float> rest;
    for (uint32_t r = 0; r < R; ++r) {
        const float t = static_cast<float>(r) / static_cast<float>(R - 1u), rad = 0.13f + 0.17f * t;
        for (uint32_t c = 0; c < C; ++c) {
            const double th = (2.0 * kPi * c) / C;
            rest.insert(rest.end(), {rad * static_cast<float>(std::cos(th)), -0.45f * t, rad * static_cast<float>(std::sin(th))});
        }
    }
    for (float inertia : {1.0f, 0.6f}) {
        for (uint32_t flags : {0u, kMoving}) {
            Spec k;
            k.cols = C;
            k.rows = R;
            k.ring = true;
            k.inertia = inertia;
            k.flags = flags;
            const std::vector<float> p = turned(k, rest);
            float twist = 0.0f;  // largest arc by which a hem node is off its column, mm
            for (size_t i = static_cast<size_t>(C) * (R - 1u) * 3u; i < p.size(); i += 3u) {
                const float cross = rest[i] * p[i + 2u] - rest[i + 2u] * p[i], dot = rest[i] * p[i] + rest[i + 2u] * p[i + 2u];
                twist = std::fmax(twist, 1000.0f * 0.30f * std::fabs(std::atan2(cross, dot)));
            }
            if (flags == 0u) CHECK(twist > 5.0f);  // about 16 and 9 mm
            else CHECK(twist < 2.0f);              // about 0.4 and 0.7 mm
        }
    }
}

TEST(damping_takes_each_columns_own_slot_as_the_body) {
    // The root stands still while both column slots (one translation-only, one with rotation) travel at 4 m/s: against the
    // root's motion the sheet would trail by centimetres. Subdivision adds columns that blend the two.
    Spec k;
    k.two_slots = true;
    k.subdiv = 1u;
    k.flags = kMoving;
    CHECK(carried(k, true).worst < 0.5f);
}

TEST(a_swing_against_a_still_body_still_decays) {
    const float undamped = late_swing_mm(0.0f), damped = late_swing_mm(kCotton.damping);
    CHECK(undamped > 50.0f);
    CHECK(damped < 0.25f * undamped);
}

TEST(equal_instances_stay_equal_while_in_contact) {
    // A 2.0 snapshot (what miyura_create instances write) does not carry the contact records of the last substep, and a
    // fresh instance has none. Loading into one therefore shows any dependence on them: without the flag the next step
    // differs on dozens of these frames although the states compare equal.
    for (uint32_t flags : {0u, kMoving}) {
        Spec k;
        k.cols = k.rows = 6u;
        k.capsule = true;
        k.flags = MIYURA_SHEET_FLAG_SWEPT_CCD | flags;
        const std::vector<float> rest = grid(6u, 6u, 0.06f, 0.01f);
        const auto at = [](uint32_t f) { return -0.10f + 0.12f * std::sin(static_cast<float>(f) / 9.0f); };
        Sim a(k, rest);
        a.step(0.0f, 0.0f, at(0u), true);
        uint32_t differing = 0u;
        for (uint32_t f = 1u; f <= 200u; ++f) {
            size_t bytes = 0u, written = 0u;
            CHECK_EQ(miyura_snapshot_size(a.inst, &bytes), MIYURA_OK);
            std::vector<uint8_t> snap(bytes);
            CHECK_EQ(miyura_snapshot_save(a.inst, snap.data(), bytes, &written), MIYURA_OK);
            Sim b(k, rest);
            CHECK_EQ(miyura_snapshot_load(b.inst, snap.data(), written), MIYURA_OK);
            MiyuraStateCompare r{};
            r.struct_size = sizeof r;
            CHECK_EQ(miyura_compare_state(a.inst, b.inst, &r), MIYURA_OK);
            CHECK_EQ(r.equal, 1u);
            const std::vector<float> pa = a.step(0.0f, 0.0f, at(f)), pb = b.step(0.0f, 0.0f, at(f));
            if (std::memcmp(pa.data(), pb.data(), pa.size() * sizeof(float)) != 0) ++differing;
        }
        if (flags == 0u) CHECK(differing > 0u);  // the way of loading does show the dependence, and the sheet does touch
        else CHECK_EQ(differing, 0u);
    }
}

TFW_MAIN()
