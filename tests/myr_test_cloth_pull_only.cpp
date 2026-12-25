// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "state/myr_instance.h"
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

constexpr float kSlotX = 0.25f;  // rest place of the two column slots: -kSlotX and +kSlotX

// Vertical open sheet in z = 0, centred on x = 0, the top row at y = 0.
std::vector<float> grid(uint32_t cols, uint32_t rows, float d) {
    std::vector<float> p;
    for (uint32_t r = 0; r < rows; ++r)
        for (uint32_t c = 0; c < cols; ++c)
            p.insert(p.end(), {d * (static_cast<float>(c) - 0.5f * static_cast<float>(cols - 1u)), -d * static_cast<float>(r), 0.0f});
    return p;
}

// Flared closed ring, waist at y = 0.
std::vector<float> ring(uint32_t cols, uint32_t rows) {
    std::vector<float> p;
    for (uint32_t r = 0; r < rows; ++r) {
        const float t = static_cast<float>(r) / static_cast<float>(rows - 1u), rad = 0.15f + 0.15f * t;
        for (uint32_t c = 0; c < cols; ++c) {
            const double th = (2.0 * kPi * c) / cols;
            p.insert(p.end(), {rad * static_cast<float>(std::cos(th)), -0.6f * t, rad * static_cast<float>(std::sin(th))});
        }
    }
    return p;
}

// One sheet with a pinned top row at 60 frames per second. Set the public members, then create.
struct Sheet {
    std::vector<float> rest, bones;
    std::vector<uint32_t> nflags;
    std::vector<MiyuraSheetColumnAttach> attach;
    MiyuraSheetDesc sd{};
    ModelBuilder mb;
    MiyuraInstance* inst = nullptr;
    OutputBuffer ob{0u};
    uint32_t cols, rows;
    uint64_t frame = 0u;
    std::vector<Mat4> coll;  // collider slots of the next frame; none: identity

    Sheet(uint32_t c, uint32_t r, std::vector<float> positions, const Fabric& f, uint32_t flags, uint32_t topology)
        : rest(std::move(positions)), cols(c), rows(r) {
        nflags.assign(static_cast<size_t>(c) * r, 0u);
        for (uint32_t k = 0; k < c; ++k) nflags[k] = MIYURA_SHEET_NODE_FLAG_PINNED;
        bones.assign(static_cast<size_t>(c) * r * 16u, 0.0f);
        sd.struct_size = sizeof sd;
        sd.topology_kind = topology;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_REST_SHAPE | flags;
        sd.col_count = c;
        sd.row_count = r;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.area_density = f.density;
        sd.warp_compliance = f.warp;
        sd.weft_compliance = f.weft;
        sd.shear_compliance = f.shear;
        sd.bend_compliance = f.bend;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = f.damping;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = 1.0f;
        sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = 0.008f;
        sd.surface_friction = 0.2f;
        sd.pin_blend_weight = 1.0f;
        sd.max_speed_mps = 30.0f;
    }
    Sheet(const Sheet&) = delete;
    Sheet& operator=(const Sheet&) = delete;
    ~Sheet() { miyura_destroy(inst); }

    // The left half of the columns on slot 1, the right half on slot 2.
    void two_slots() {
        attach.assign(cols, MiyuraSheetColumnAttach{});
        for (uint32_t c = 0; c < cols; ++c) {
            const bool right = c >= cols / 2u;
            MiyuraSheetColumnAttach& a = attach[c];
            a.struct_size = sizeof a;
            a.transform_slot = right ? 2 : 1;
            for (int e = 0; e < 16; ++e) a.root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
            a.root_in_slot_rest[3] = right ? -kSlotX : kSlotX;
        }
        sd.column_attach = attach.data();
        mb.desc.root_transform_slot_count = 3u;
    }
    // A capsule along x from -0.5 to 0.5 at height y, depth z.
    void capsule(float y, float z, float radius) {
        mb.colliders.push_back(default_capsule_collider(0, 1u, -0.5f, y, z, 0.5f, y, z, radius));
        mb.desc.collider_transform_slot_count = 1u;
        sd.collision_layer_mask = 1u;
    }
    void ground(float y) {
        sd.flags |= MIYURA_SHEET_FLAG_GROUND;
        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
        mb.ground.offset = y;
        mb.ground.margin = 0.012f;
        mb.ground.stiffness_scale = 1.0f;
    }
    void create() {
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nflags.data();
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
        ob.out.sheet_bone_capacity = cols * rows;
        ob.out.out_sheet_bone_transforms_4x4 = bones.data();
    }
    // One frame with every root slot given; the first one resets. Returns the real node positions.
    std::vector<float> step_roots(const std::vector<Mat4>& roots, const std::vector<MiyuraPinTarget>& pins = {}) {
        FrameBuilder fb(static_cast<uint32_t>(roots.size()), static_cast<uint32_t>(mb.colliders.size()));
        fb.roots = roots;
        fb.pins = pins;
        if (!coll.empty()) fb.coll_mats = coll;
        fb.in.flags = frame == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.in.frame_index = frame++;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        std::vector<float> p;
        for (size_t q = 0; q < bones.size(); q += 16u) p.insert(p.end(), {bones[q + 3u], bones[q + 7u], bones[q + 11u]});
        return p;
    }
    std::vector<float> step() { return step_roots({mat_identity()}); }
    // Every particle (virtual ones included) and the warp edges.
    void mesh(std::vector<MiyuraSheetDebugParticle>& p, std::vector<MiyuraSheetDebugEdge>& e) const {
        uint32_t np = 0u, ne = 0u;
        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, nullptr, 0u, &np, nullptr, 0u, &ne), MIYURA_OK);
        p.assign(np, MiyuraSheetDebugParticle{});
        e.assign(ne, MiyuraSheetDebugEdge{});
        CHECK_EQ(miyura_read_sheet_debug_mesh(inst, 0u, p.data(), np, &np, e.data(), ne, &ne), MIYURA_OK);
    }
};

// Longest warp edge over its length in `rest`.
float warp_ratio(const Sheet& s, const std::vector<MiyuraSheetDebugParticle>& rest) {
    std::vector<MiyuraSheetDebugParticle> p;
    std::vector<MiyuraSheetDebugEdge> e;
    s.mesh(p, e);
    auto len = [](const std::vector<MiyuraSheetDebugParticle>& q, const MiyuraSheetDebugEdge& g) {
        float d2 = 0.0f;
        for (int a = 0; a < 3; ++a) d2 += (q[g.particle_a].pos[a] - q[g.particle_b].pos[a]) * (q[g.particle_a].pos[a] - q[g.particle_b].pos[a]);
        return std::sqrt(d2);
    };
    float worst = 0.0f;
    for (const MiyuraSheetDebugEdge& g : e)
        if (g.edge_kind == MIYURA_SHEET_DBG_EDGE_WARP) worst = std::fmax(worst, len(p, g) / len(rest, g));
    return worst;
}

// Two halves of a 6 x 5 sheet on slots moved towards each other by 2 x in (negative: apart) and held there.
std::vector<float> halves(uint32_t flags, float in) {
    Sheet s(6u, 5u, grid(6u, 5u, 0.1f), kCotton, flags, MIYURA_SHEET_TOPO_OPEN_GRID);
    s.two_slots();
    s.create();
    std::vector<float> p;
    for (uint32_t f = 0u; f <= 240u; ++f) {
        const float x = in * std::fmin(1.0f, static_cast<float>(f) / 30.0f);
        p = s.step_roots({mat_identity(), mat_translate(-kSlotX + x, 0.0f, 0.0f), mat_translate(kSlotX - x, 0.0f, 0.0f)});
    }
    return p;
}

// The hard load: half a turn and more at 12 rad/s, then a 4 m/s dash with a stop. Poses of frame f.
Mat4 hard_pose(uint32_t f) {
    const float turning = f < 10u ? 0.0f : static_cast<float>((f < 50u ? f : 50u) - 10u);
    const float dashing = f < 60u ? 0.0f : static_cast<float>((f < 90u ? f : 90u) - 60u);
    return mat_rot_y(12.0 * turning / 60.0, 0.0f, 0.0f, 4.0f * dashing / 60.0f);
}

// Longest warp edge over its rest length at any frame of the hard load.
float hard_ratio(const Fabric& fabric, uint32_t flags, uint32_t subdiv) {
    Sheet s(12u, 8u, ring(12u, 8u), fabric, flags, MIYURA_SHEET_TOPO_CLOSED_RING);
    s.sd.subdiv_level = subdiv;
    s.create();
    std::vector<MiyuraSheetDebugParticle> rest;
    std::vector<MiyuraSheetDebugEdge> edges;
    float worst = 0.0f;
    for (uint32_t f = 0u; f <= 130u; ++f) {
        s.step_roots({hard_pose(f)});
        if (f == 0u) s.mesh(rest, edges);
        else worst = std::fmax(worst, warp_ratio(s, rest));
    }
    return worst;
}

// How far a 4 x 5 sheet ends from its rest shape next to a capsule, in m; `still` gets its last frame's movement.
float beside_capsule(uint32_t flags, float y, float z, float radius, float* still) {
    const std::vector<float> rest = grid(4u, 5u, 0.1f);
    Sheet s(4u, 5u, rest, kCotton, flags, MIYURA_SHEET_TOPO_OPEN_GRID);
    s.capsule(y, z, radius);
    s.create();
    std::vector<float> p, prev;
    for (uint32_t f = 0u; f <= 240u; ++f) {
        prev = p;
        p = s.step();
    }
    float far = 0.0f, moved = 0.0f;
    for (size_t i = 0; i < p.size(); ++i) {
        far = std::fmax(far, std::fabs(p[i] - rest[i]));
        moved = std::fmax(moved, std::fabs(p[i] - prev[i]));
    }
    if (still) *still = moved;
    return far;
}

// A character goes down and stays: the waist drops, both thighs come up to the horizontal, the feet go back under the hips,
// and the hem of a long skirt touches the floor. The skirt may slide off the knees, never up onto them. Few iterations for 19
// rows leave much to the length limit. On real skirts the hem rose by up to 58 cm in four seconds while the cut counted as speed.
struct Squat {
    float up = 0.0f;    // the highest any hem node rose in the last 6 s, m
    float deep = 0.0f;  // the deepest a warp edge was inside a thigh while they came up, m
    float longest = 0.0f;  // and the longest over its rest length
};
Squat squat(float floor_y, float drop) {
    constexpr uint32_t kCols = 26u, kRows = 10u;
    constexpr float kThigh = 0.42f, kHip = -0.15f;
    std::vector<float> rest;
    for (uint32_t r = 0; r < kRows; ++r) {
        const float t = static_cast<float>(r) / static_cast<float>(kRows - 1u), rad = 0.09f + 0.19f * std::sqrt(t);
        for (uint32_t c = 0; c < kCols; ++c) {
            const double th = (2.0 * kPi * c) / kCols;
            rest.insert(rest.end(), {rad * static_cast<float>(std::cos(th)), -0.88f * t, rad * static_cast<float>(std::sin(th))});
        }
    }
    Sheet s(kCols, kRows, rest, kCotton, kMoving | MIYURA_SHEET_FLAG_RELATIVE_CONTACT | MIYURA_SHEET_FLAG_AERO, MIYURA_SHEET_TOPO_CLOSED_RING);
    s.sd.subdiv_level = 1u;
    s.sd.xpbd_iterations = 3u;
    s.sd.aero_drag = 1.1f;
    s.sd.aero_lift = 0.25f;
    s.sd.air_follow = 0.8f;
    s.ground(floor_y);
    s.mb.ground.static_friction = 0.6f;
    s.mb.ground.dynamic_friction = 0.42f;
    for (int32_t side = 0; side < 2; ++side) {
        s.mb.colliders.push_back(default_capsule_collider(2 * side, 1u, 0.0f, 0.0f, 0.0f, 0.0f, -kThigh, 0.0f, 0.073f));
        s.mb.colliders.push_back(default_capsule_collider(2 * side + 1, 1u, 0.0f, 0.0f, 0.0f, 0.0f, -0.43f, 0.0f, 0.05f));
    }
    s.mb.desc.collider_transform_slot_count = 4u;
    s.sd.collision_layer_mask = 1u;
    s.create();
    Squat out;
    std::vector<float> down, p;
    std::vector<MiyuraSheetDebugParticle> first, q;
    std::vector<MiyuraSheetDebugEdge> edges;
    for (uint32_t f = 0u; f <= 400u; ++f) {
        const float u = std::fmin(1.0f, static_cast<float>(f) / 30.0f), go = u * u * (3.0f - 2.0f * u);
        const double bend = 0.5 * kPi * static_cast<double>(go), back = -0.72 * static_cast<double>(go);
        const float waist = -drop * go;
        s.coll.clear();
        for (const float z : {-0.07f, 0.07f}) {
            s.coll.push_back(mat_rot_z(bend, 0.0f, waist + kHip, z));  // a turn about z swings -y towards +x
            s.coll.push_back(mat_rot_z(back, kThigh * static_cast<float>(std::sin(bend)),
                                       waist + kHip - kThigh * static_cast<float>(std::cos(bend)), z));
        }
        p = s.step_roots({mat_translate(0.0f, waist, 0.0f)});
        if (f == 0u) s.mesh(first, edges);
        if (f == 40u) down = p;
        if (f != 20u) continue;
        out.longest = warp_ratio(s, first);
        s.mesh(q, edges);
        const float ax = 0.0f, ay = waist + kHip, bx = kThigh * static_cast<float>(std::sin(bend)), by = ay - kThigh * static_cast<float>(std::cos(bend));
        for (const MiyuraSheetDebugEdge& e : edges) {
            if (e.edge_kind != MIYURA_SHEET_DBG_EDGE_WARP) continue;
            const float *a = q[e.particle_a].pos, *b = q[e.particle_b].pos;
            for (const float side : {-0.07f, 0.07f}) {
                for (const float w : {0.0f, 0.5f, 1.0f}) {
                    const float x = a[0] + w * (b[0] - a[0]), y = a[1] + w * (b[1] - a[1]), z = a[2] + w * (b[2] - a[2]) - side;
                    const float t = std::fmin(1.0f, std::fmax(0.0f, ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / (kThigh * kThigh)));
                    const float dx = x - ax - t * (bx - ax), dy = y - ay - t * (by - ay);
                    out.deep = std::fmax(out.deep, 0.073f + s.sd.thickness - std::sqrt(dx * dx + dy * dy + z * z));
                }
            }
        }
    }
    for (uint32_t c = 0; c < kCols; ++c) {
        const size_t hem = 3u * ((kRows - 1u) * kCols + c) + 1u;
        out.up = std::fmax(out.up, p[hem] - down[hem]);
    }
    return out;
}

}  // namespace

TEST(columns_pushed_together_let_the_cloth_below_hang) {
    for (uint32_t flags : {0u, kMoving}) {
        const std::vector<float> p = halves(flags, 0.05f);
        float off_column = 0.0f;  // how far a node is from hanging under its anchored one, along x
        for (size_t i = 6u; i < 30u; ++i) off_column = std::fmax(off_column, std::fabs(p[i * 3u] - p[(i % 6u) * 3u]));
        if (flags) CHECK(off_column < 0.002f);  // 0.7 mm
        else CHECK(off_column > 0.04f);         // 64 mm
    }
}

TEST(columns_pulled_apart_are_still_drawn_in_by_the_weft) {
    for (uint32_t flags : {0u, kMoving}) {
        const std::vector<float> p = halves(flags, -0.05f);
        const float top = p[3u * 3u] - p[2u * 3u], hem = p[(24u + 3u) * 3u] - p[(24u + 2u) * 3u];
        CHECK(top > 0.19f);
        CHECK(hem < 0.11f);  // back at the 10 cm of the weft; 20 cm at the top
    }
}

TEST(no_warp_edge_is_left_stretched) {
    for (const Fabric& fabric : {kLeather, kCotton}) {
        for (uint32_t subdiv : {0u, 1u}) {
            CHECK(hard_ratio(fabric, kMoving, subdiv) < 1.0201f);
            CHECK(hard_ratio(fabric, 0u, subdiv) > 1.10f);  // 1.14 to 1.28
        }
    }
}

TEST(a_pinned_hem_node_is_not_held_back_by_the_length_limit) {
    for (float weight : {0.5f, 1.0f}) {
        for (uint32_t flags : {0u, kMoving}) {
            Sheet s(4u, 5u, grid(4u, 5u, 0.1f), kCotton, flags, MIYURA_SHEET_TOPO_OPEN_GRID);
            s.create();
            MiyuraPinTarget pin{};
            pin.struct_size = sizeof pin;
            pin.body_kind = MIYURA_BODY_KIND_SHEET;
            pin.node_index = 4u * 4u + 1u;  // hem, rest place 0.4 m below the top
            pin.target_pos[0] = -0.05f;
            pin.target_pos[1] = -1.0f;
            pin.weight = weight;
            std::vector<float> p;
            for (uint32_t f = 0u; f <= 60u; ++f) p = s.step_roots({mat_identity()}, {pin});
            for (float x : p) CHECK(std::isfinite(x));
            CHECK(p[pin.node_index * 3u + 1u] < -0.65f);  // -0.71 and -1.00; the limit would hold it at about -0.41
        }
    }
}

TEST(a_capsule_around_the_anchored_row_does_not_push_the_sheet_off) {
    for (uint32_t flags : {0u, kMoving}) {
        // the top row is inside, every other node outside
        float still = 0.0f;
        const float off = beside_capsule(flags, -0.03f, -0.03f, 0.05f, &still);
        if (flags) {
            CHECK(off < 0.002f);  // 0.9 mm
            CHECK(still < 1.0e-5f);
        } else {
            CHECK(off > 0.05f);     // 111 mm
            CHECK(still > 0.001f);  // 4.8 mm per frame, it never comes to rest
        }
    }
    // a capsule across the first edges with both their ends outside still pushes them
    CHECK(beside_capsule(kMoving, -0.05f, -0.02f, 0.02f, nullptr) > 0.01f);  // 17 mm, as without the flag
}

TEST(a_snapshot_under_the_hard_load_continues_bit_for_bit) {
    Sheet a(12u, 8u, ring(12u, 8u), kLeather, kMoving, MIYURA_SHEET_TOPO_CLOSED_RING);
    Sheet b(12u, 8u, ring(12u, 8u), kLeather, kMoving, MIYURA_SHEET_TOPO_CLOSED_RING);
    a.create();
    b.create();
    for (uint32_t f = 0u; f <= 30u; ++f) a.step_roots({hard_pose(f)});
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(a.inst, &n), MIYURA_OK);
    std::vector<uint8_t> snap(n);
    CHECK_EQ(miyura_snapshot_save(a.inst, snap.data(), n, &w), MIYURA_OK);
    CHECK_EQ(miyura_snapshot_load(b.inst, snap.data(), w), MIYURA_OK);
    b.frame = a.frame;
    for (uint32_t f = 31u; f <= 70u; ++f) {
        const std::vector<float> p = a.step_roots({hard_pose(f)}), q = b.step_roots({hard_pose(f)});
        CHECK(std::memcmp(p.data(), q.data(), p.size() * sizeof(float)) == 0);
    }
}

TEST(on_the_ground_the_second_warp_pass_may_lengthen_edges_again) {
    // The hem would hang 15 cm under the floor. The pass after the ground contact moves both ends of an edge and runs after
    // the length limit; this records how far it leaves them over rest.
    Sheet s(4u, 6u, grid(4u, 6u, 0.1f), kCotton, kMoving, MIYURA_SHEET_TOPO_OPEN_GRID);
    s.ground(-0.35f);
    s.create();
    std::vector<MiyuraSheetDebugParticle> rest;
    std::vector<MiyuraSheetDebugEdge> edges;
    float worst = 0.0f;
    for (uint32_t f = 0u; f <= 120u; ++f) {
        s.step();
        if (f == 0u) s.mesh(rest, edges);
        else worst = std::fmax(worst, warp_ratio(s, rest));
    }
    CHECK(worst < 1.03f);  // 1.022
}

TEST(a_skirt_over_raised_thighs_does_not_creep_up) {
    const float cases[5][2] = {{-1.12f, 0.52f}, {-1.09f, 0.52f}, {-1.15f, 0.52f}, {-1.12f, 0.45f}, {-1.12f, 0.48f}};
    for (const auto& c : cases) {
        const Squat q = squat(c[0], c[1]);
        std::printf("  floor at %.2f, down by %.2f: the hem rose by %.1f mm, on the way warp edges %.1f mm inside a thigh, %.4f long\n",
                    static_cast<double>(c[0]), static_cast<double>(c[1]), static_cast<double>(1000.0f * q.up),
                    static_cast<double>(1000.0f * q.deep), static_cast<double>(q.longest));
        CHECK(q.up < 0.005f);         // measured 0.7 mm or less; 15 to 25 when the length limit's cut counts as speed
        CHECK(q.deep < 0.008f);       // measured 4.2 mm or less; 13 when what the cut moved is not collided again
        CHECK(q.longest < 1.0201f);  // the cut has the last word
    }
}

// The cut leaves a long column that hangs still where it is, frame after frame. The speed gravity adds must be gone each time, by
// pulls that hand the weight up to the anchored row: kept, it drives the cloth down as soon as the waist gives way.
// Forty rows of light cotton also show pulls that act across the column: explicit, they shake it.
TEST(a_cloth_that_hangs_still_has_no_speed) {
    for (const Fabric& fabric : {kLeather, kCotton}) {
        for (uint32_t rows : {10u, 40u}) {
            const uint32_t iterations = 4u;
            const float d = 0.8f / static_cast<float>(rows - 1u);
            Sheet s(4u, rows, grid(4u, rows, d), fabric, kMoving, MIYURA_SHEET_TOPO_OPEN_GRID);
            s.sd.xpbd_iterations = iterations;
            s.create();
            std::vector<float> now, before;
            for (uint32_t f = 0u; f <= 600u; ++f) {
                before = now;
                now = s.step();
            }
            float moved = 0.0f;
            for (size_t k = 0; k < now.size(); ++k) moved = std::fmax(moved, std::fabs(now[k] - before[k]));
            const miyura::StateView S = miyura::make_state_view(s.inst->layout, s.inst->block);
            std::vector<MiyuraSheetDebugParticle> p;
            std::vector<MiyuraSheetDebugEdge> e;
            s.mesh(p, e);
            float fastest = 0.0f;
            for (size_t k = 0; k < p.size(); ++k) {
                if (p[k].inv_mass == 0.0f) continue;
                const miyura::V3 v = miyura::sub(S.sheet_p[k], S.sheet_p_prev[k]);
                fastest = std::fmax(fastest, 60.0f * std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z));
            }
            std::printf("  %u rows: %.4f m/s, moved %.4f mm in the last frame\n", rows, static_cast<double>(fastest),
                        static_cast<double>(1000.0f * moved));
            CHECK(fastest < 0.02f);    // measured 0.003 at most; 2 m/s when only the cut is there
            CHECK(moved < 1.0e-5f);    // measured 0; 0.9 mm when the pulls act across the column too
        }
    }
}

// A limb pushes through the middle of a mesh of 20 cm: between two columns no node and no edge down a column is in its way.
TEST(a_limb_does_not_come_through_between_two_columns) {
    for (uint32_t flags : {0u, kMoving}) {
        Sheet s(4u, 5u, grid(4u, 5u, 0.2f), kCotton, flags, MIYURA_SHEET_TOPO_OPEN_GRID);
        s.mb.colliders.push_back(default_capsule_collider(0, 1u, 0.0f, -0.4f, -0.6f, 0.0f, -0.4f, -0.1f, 0.05f));
        s.mb.desc.collider_transform_slot_count = 1u;
        s.sd.collision_layer_mask = 1u;
        s.create();
        std::vector<float> p;
        std::vector<MiyuraSheetDebugParticle> rest, q;
        std::vector<MiyuraSheetDebugEdge> edges;
        float longest = 0.0f;
        for (uint32_t f = 0u; f <= 180u; ++f) {
            s.coll = {mat_translate(0.0f, 0.0f, 0.15f * std::fmin(1.0f, static_cast<float>(f) / 60.0f))};
            p = s.step_roots({mat_identity()});
            if (f == 0u) s.mesh(rest, edges);
            else longest = std::fmax(longest, warp_ratio(s, rest));
        }
        const float z = 0.5f * (p[3u * (2u * 4u + 1u) + 2u] + p[3u * (2u * 4u + 2u) + 2u]);
        std::printf("  flags 0x%x: the cloth in front of the limb is at %.0f mm, its tip at 100\n", flags, static_cast<double>(1000.0f * z));
        std::printf("  longest warp edge %.4f of its rest length\n", static_cast<double>(longest));
        if (flags) CHECK(longest < 1.0201f);  // the cut has the last word over the collisions
        if (flags) CHECK(z > 0.1f);
        else CHECK(z < 0.02f);  // it is through
    }
}

TFW_MAIN()
