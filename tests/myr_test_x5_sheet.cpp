// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "runtime/myr_ext_builtin.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kX5 = miyura::kExtX5, kNone = 0xFFFFFFFFu;
constexpr uint32_t kCols = 16u, kRows = 6u, kJump = 120u;
constexpr float kSlotX[2] = {-0.1f, 0.1f};

struct Rec {
    float tr = -1.0f, rr = -1.0f, cap = -1.0f, w = 0.0f, thr_t = 0.0f, thr_r = 0.0f;
    uint32_t ref = kNone, policy = 0u, fade = 0u;
};
Rec jump_rec(uint32_t policy, uint32_t fade = 0u) {
    Rec r;
    r.thr_t = 1.0f;
    r.thr_r = 0.5f;
    r.policy = policy;
    r.fade = policy == 3u ? fade : 0u;
    return r;
}
std::vector<uint32_t> block(const std::vector<Rec>& chains, const std::vector<Rec>& sheets) {
    const uint32_t n = static_cast<uint32_t>(chains.size()), ns = static_cast<uint32_t>(sheets.size());
    std::vector<uint32_t> w = {16u + 36u * (n + ns), n, ns, 0u};
    for (const std::vector<Rec>* recs : {&chains, &sheets}) {
        for (const Rec& r : *recs) {
            for (float f : {r.tr, r.rr, r.cap, r.w, r.thr_t, r.thr_r}) w.push_back(tfw::fbits(f));
            w.insert(w.end(), {r.ref, r.policy, r.fade});
        }
    }
    return w;
}

MiyuraInstance* make(const MiyuraModelDesc& d, const std::vector<uint32_t>& blk, MiyuraErrorInfo* err = nullptr,
                     MiyuraStatus want = MIYURA_OK) {
    MiyuraExtensionSelect sel{kX5, 2u};
    MiyuraExtensionParams p{};
    p.struct_size = sizeof p;
    p.id = kX5;
    p.params_bytes = static_cast<uint32_t>(blk.size() * 4u);
    p.params = blk.data();
    MiyuraExtensionParamSet ps{};
    ps.struct_size = sizeof ps;
    ps.count = 1u;
    ps.items = &p;
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.model = &d;
    ci.extension_count = 1u;
    ci.extensions = &sel;
    ci.ext_params = &ps;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &inst, err), want);
    return inst;
}

// A flared skirt ring with an arm capsule 60 cm in front of it, or (flat) a small open sheet and a chain beside it, both
// resting on one capsule that runs behind them.
struct Scene {
    std::vector<float> rest, bones;
    std::vector<uint32_t> nflags;
    std::vector<MiyuraSheetColumnAttach> attach;
    MiyuraSheetDesc sd{};
    ModelBuilder mb;
    uint32_t cols, rows, chain_nodes = 0u;

    explicit Scene(bool flat = false, bool two_slots = false, uint32_t substeps = 1u, float arm = 0.6f)
        : cols(flat ? 4u : kCols), rows(flat ? 4u : kRows) {
        for (uint32_t r = 0; r < rows; ++r) {
            const float rad = 0.28f + 0.02f * static_cast<float>(r) / static_cast<float>(rows - 1u);
            for (uint32_t c = 0; c < cols; ++c) {
                const double th = (2.0 * kPi * c) / cols;
                if (flat)
                    rest.insert(rest.end(), {0.06f * static_cast<float>(c), -0.06f * static_cast<float>(r), 0.0f});
                else
                    rest.insert(rest.end(), {rad * static_cast<float>(std::cos(th)), -0.06f * static_cast<float>(r),
                                             rad * static_cast<float>(std::sin(th))});
                nflags.push_back(r == 0u ? MIYURA_SHEET_NODE_FLAG_PINNED : 0u);
            }
        }
        bones.assign(static_cast<size_t>(cols) * rows * 16u, 0.0f);
        sd.struct_size = sizeof sd;
        sd.topology_kind = flat ? MIYURA_SHEET_TOPO_OPEN_GRID : MIYURA_SHEET_TOPO_CLOSED_RING;
        sd.flags = MIYURA_SHEET_FLAG_GRAVITY | MIYURA_SHEET_FLAG_REST_SHAPE | MIYURA_SHEET_FLAG_SWEPT_CCD |
                   MIYURA_SHEET_FLAG_RELATIVE_CONTACT | MIYURA_SHEET_FLAG_MOVING_BODY;
        sd.col_count = cols;
        sd.row_count = rows;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.collision_layer_mask = 1u;
        sd.area_density = 0.18f;
        sd.warp_compliance = 5.0e-6f;
        sd.weft_compliance = 1.5e-5f;
        sd.shear_compliance = 3.0e-4f;
        sd.bend_compliance = 1.2e-2f;
        sd.edge_bend_boost = 1.0f;
        sd.damping_rate = 2.6f;
        sd.gravity_scale = 1.0f;
        sd.root_linear_inertia_scale = 1.0f;
        sd.root_angular_inertia_scale = 1.0f;
        sd.thickness = 0.008f;
        sd.surface_friction = 0.5f;
        sd.max_speed_mps = 30.0f;
        sd.rest_positions_xyz = rest.data();
        sd.node_flags = nflags.data();
        if (two_slots) {
            attach.assign(cols, MiyuraSheetColumnAttach{});
            for (uint32_t c = 0; c < cols; ++c) {
                const uint32_t half = c < cols / 2u ? 0u : 1u;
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
        if (flat) {
            chain_nodes = 6u;
            const uint32_t c = mb.add_hanging_chain(chain_nodes, 0.06f);
            MiyuraChainDesc& ch = mb.chains[c];
            ch.solver_profile = MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM;
            ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | MIYURA_CHAIN_FLAG_RELATIVE_CONTACT |
                       MIYURA_CHAIN_FLAG_MOVING_BODY;
            ch.collision_layer_mask = 1u;
            ch.stiffness_rate = 10.0f;
            ch.stiffness_length = 0.07f;  // required with MOVING_BODY
            ch.air_damping = 2.0f;
            ch.damping_rate = 20.0f;
            for (MiyuraChainNodeDesc& n : mb.nodes[c]) {
                n.mass = 0.02f;
                n.radius = 0.008f;
            }
            mb.nodes[c][0].rest_local_pos[0] = 0.3f;
        }
        MiyuraColliderDesc w =
            flat ? default_capsule_collider(0, 1u, -0.1f, -0.18f, -0.046f, 0.4f, -0.18f, -0.046f, 0.04f)
                 : default_capsule_collider(0, 1u, 0.0f, -0.05f, arm, 0.0f, -0.35f, arm, 0.04f);
        w.surface_friction = 0.5f;
        mb.colliders.push_back(w);
        mb.desc.collider_transform_slot_count = 1u;
        mb.time_cfg.fixed_dt_seconds = 1.0f / (60.0f * static_cast<float>(substeps));
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
    }
};

// The body at frame f: still at the origin, from `cut` on moved by (dx, 0, dz) and turned by `yaw`.
struct Jump {
    float dx = 2.0f, dz = 0.0f;
    double yaw = 0.5 * kPi;
    uint32_t cut = kJump;
};
const Jump kStay{0.0f, 0.0f, 0.0, kJump};

// One frame with the body at `body` and the collider with it, or at `coll`; returns the sheet's real nodes and then the
// chain's nodes, in the body's frame.
std::vector<float> step_body(Scene& s, MiyuraInstance* inst, uint32_t f, const Mat4& body, const Mat4* coll = nullptr) {
    FrameBuilder fb(s.attach.empty() ? 1u : 3u, 1u);
    fb.roots[0] = body;
    fb.coll_mats[0] = coll ? *coll : body;
    for (size_t k = 1; k < fb.roots.size(); ++k) {
        Mat4 m = body;
        m.m[3] += body.m[0] * kSlotX[k - 1u];
        m.m[11] += body.m[8] * kSlotX[k - 1u];
        fb.roots[k] = m;
    }
    fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
    fb.in.frame_index = f;
    fb.finalize();
    OutputBuffer ob(s.chain_nodes);
    ob.out.sheet_bone_capacity = s.cols * s.rows;
    ob.out.out_sheet_bone_transforms_4x4 = s.bones.data();
    CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    std::vector<float> out;
    auto put = [&](float x, float y, float z) {
        const float d[3] = {x - body.m[3], y - body.m[7], z - body.m[11]};
        for (int i = 0; i < 3; ++i) out.push_back(body.m[i] * d[0] + body.m[4 + i] * d[1] + body.m[8 + i] * d[2]);
    };
    for (size_t q = 0; q < s.bones.size(); q += 16u) put(s.bones[q + 3u], s.bones[q + 7u], s.bones[q + 11u]);
    for (uint32_t i = 0; i < s.chain_nodes; ++i) {
        float p[3];
        ob.node_pos(i, p);
        put(p[0], p[1], p[2]);
    }
    return out;
}

// One frame of the body that stands until the jump.
std::vector<float> step(Scene& s, MiyuraInstance* inst, uint32_t f, const Jump& j) {
    const bool gone = f >= j.cut;
    return step_body(s, inst, f, mat_rot_y(gone ? j.yaw : 0.0, gone ? j.dx : 0.0f, 0.0f, gone ? j.dz : 0.0f));
}

// The body walking at 4 m/s, facing the way it goes: straight, or on a circle of 4 m radius. From `cut` on the whole walk
// is put somewhere else: turned by 120 degrees and moved 3 m.
Mat4 walking(uint32_t f, uint32_t cut, bool circle) {
    const double t = static_cast<double>(f) / 60.0;
    const double a = circle ? t : 0.0;  // 1 rad/s
    float x = circle ? static_cast<float>(4.0 * (1.0 - std::cos(a))) : 0.0f;
    float z = static_cast<float>(circle ? 4.0 * std::sin(a) : 4.0 * t);
    if (f < cut) return mat_rot_y(a, x, 0.0f, z);
    const double turn = 2.0 * kPi / 3.0;
    const float c = static_cast<float>(std::cos(turn)), sn = static_cast<float>(std::sin(turn));
    return mat_rot_y(a + turn, c * x + sn * z + 3.0f, 0.0f, -sn * x + c * z);
}

// `body` with a point moved by dz along the body's own z.
Mat4 pushed(const Mat4& body, float dz) {
    Mat4 m = body;
    m.m[3] += body.m[2] * dz;
    m.m[11] += body.m[10] * dz;
    return m;
}

// The flat sheet and the chain with their capsule out of the way, at the given inertia scales.
void clear_of_the_capsule(Scene& s, float inertia) {
    s.mb.colliders[0].p0[2] = s.mb.colliders[0].p1[2] = -1.0f;
    s.sd.root_linear_inertia_scale = s.sd.root_angular_inertia_scale = inertia;
    s.mb.chains[0].root_linear_inertia_scale = s.mb.chains[0].root_angular_inertia_scale = inertia;
}

// Largest distance between two node sets, mm.
float apart_mm(const std::vector<float>& a, const std::vector<float>& b) {
    float m = 0.0f;
    for (size_t i = 0; i < a.size(); i += 3u) {
        const float x = a[i] - b[i], y = a[i + 1u] - b[i + 1u], z = a[i + 2u] - b[i + 2u];
        m = std::fmax(m, std::sqrt(x * x + y * y + z * z));
    }
    return 1000.0f * m;
}

uint32_t* sheet_state(MiyuraInstance* inst) {
    return inst->ext.hist.data() + inst->ext.slots[0].state_off / 4u + 2u * inst->model.chain_count;
}

}  // namespace

TEST(a_sheet_goes_with_a_camera_cut) {
    for (bool two_slots : {false, true}) {
        for (uint32_t substeps : {1u, 2u, 4u}) {
            for (uint32_t policy = 0u; policy <= 3u; ++policy) {  // 0: no sheet record
                if (policy == 0u && (two_slots || substeps != 1u)) continue;
                Scene s(false, two_slots, substeps);
                const std::vector<uint32_t> blk =
                    policy ? block({}, {jump_rec(policy, 8u)}) : block({}, {});
                MiyuraInstance* a = make(s.mb.desc, blk);
                MiyuraInstance* still = make(s.mb.desc, blk);
                if (!a || !still) continue;
                for (uint32_t f = 0u; f <= kJump + 60u; ++f) {
                    const std::vector<float> p = step(s, a, f, Jump{}), q = step(s, still, f, kStay);
                    if (f == kJump && policy == 0u) CHECK(apart_mm(p, q) > 300.0f);
                    // policy 1 starts again from the rest pose, 5.4 mm from where the ring hangs now that its weft does not hold it open
                    if (policy != 0u && f == kJump) CHECK(apart_mm(p, q) < (policy == 1u ? 6.0f : 0.1f));
                    if (policy != 0u && f == kJump + 60u) CHECK(apart_mm(p, q) < 1.0f);
                }
                miyura_destroy(a);
                miyura_destroy(still);
            }
        }
    }
}

TEST(a_cut_while_walking_goes_on_as_the_uncut_walk) {
    // The cut comes after 10 s of the walk: at 3 s the chain still swings from the walk's start (air damping 2/s leaves
    // e^-3 of the swing then, e^-10 now). Settled, in the body's frame the cut run must stay where the uncut one is.
    // Straight, only rounding separates them. On the circle the cut frame is solved against a standing body and misses one
    // frame of the walk's centripetal acceleration (4 m/s^2). The sheet and a chain that follows the body by 40 % are 1 to
    // 7 mm off by the time they have caught up. A chain that takes all of the motion (inertia 1) hangs freely: 4 m/s^2 for
    // 1/60 s is 0.07 m/s, and a 0.3 to 0.4 m strand (4.9 to 5.7 rad/s) swings 12 to 14 mm on that; measured 8.7 and 14.1.
    constexpr uint32_t kCut = 600u;
    for (bool circle : {false, true}) {
        for (uint32_t substeps : {1u, 2u}) {
            for (uint32_t policy = 2u; policy <= 3u; ++policy) {
                for (float inertia : {1.0f, 0.6f}) {
                    Scene s(true, false, substeps);
                    clear_of_the_capsule(s, inertia);
                    const std::vector<uint32_t> blk = block({jump_rec(policy, 8u)}, {jump_rec(policy, 8u)});
                    MiyuraInstance* a = make(s.mb.desc, blk);
                    MiyuraInstance* b = make(s.mb.desc, blk);
                    if (!a || !b) continue;
                    float worst = 0.0f;
                    for (uint32_t f = 0u; f <= kCut + 20u; ++f) {
                        const std::vector<float> p = step_body(s, a, f, walking(f, kCut, circle)),
                                                 q = step_body(s, b, f, walking(f, kCut + 1000u, circle));
                        if (f >= kCut) worst = std::fmax(worst, apart_mm(p, q));
                    }
                    CHECK(worst < (!circle ? 0.5f : inertia < 1.0f ? 7.0f : 16.0f));
                    miyura_destroy(a);
                    miyura_destroy(b);
                }
            }
        }
    }
}

TEST(a_cut_from_walking_to_standing_still_does_not_swing) {
    constexpr uint32_t kCut = 600u;
    for (uint32_t substeps : {1u, 2u}) {
        for (uint32_t policy = 2u; policy <= 3u; ++policy) {
            for (float inertia : {1.0f, 0.6f}) {
                Scene s(true, false, substeps);
                clear_of_the_capsule(s, inertia);
                const std::vector<uint32_t> blk = block({jump_rec(policy, 8u)}, {jump_rec(policy, 8u)});
                MiyuraInstance* a = make(s.mb.desc, blk);
                MiyuraInstance* still = make(s.mb.desc, blk);
                if (!a || !still) continue;
                float worst = 0.0f;
                for (uint32_t f = 0u; f <= kCut + 30u; ++f) {
                    const std::vector<float> p = step_body(s, a, f, f < kCut ? walking(f, kCut, false)
                                                                             : mat_rot_y(2.0, 3.0f, 0.0f, 0.0f)),
                                             q = step_body(s, still, f, mat_rot_y(0.0, 0.0f, 0.0f, 0.0f));
                    if (f >= kCut) worst = std::fmax(worst, apart_mm(p, q));
                }
                CHECK(worst < 1.0f);
                miyura_destroy(a);
                miyura_destroy(still);
            }
        }
    }
}

TEST(a_collider_moving_on_a_standing_body_is_the_same_through_a_cut) {
    // An arm swings 6 cm into the hem and out again, once a second; the cut comes while it is in.
    constexpr uint32_t kCut = 135u;
    for (uint32_t substeps : {1u, 2u}) {
        for (uint32_t policy = 2u; policy <= 3u; ++policy) {
            Scene s(false, false, substeps, 0.36f);
            const std::vector<uint32_t> blk = block({}, {jump_rec(policy, 8u)});
            MiyuraInstance* a = make(s.mb.desc, blk);
            MiyuraInstance* b = make(s.mb.desc, blk);
            if (!a || !b) continue;
            float worst = 0.0f;
            std::vector<float> before;
            for (uint32_t f = 0u; f <= kCut + 40u; ++f) {
                const float dz = f < 60u ? 0.0f : -0.06f * std::fmax(0.0f, static_cast<float>(std::sin(2.0 * kPi * (f - 60.0) / 60.0)));
                const Mat4 stays = mat_rot_y(0.0, 0.0f, 0.0f, 0.0f);
                const Mat4 moved = f < kCut ? stays : mat_rot_y(0.5 * kPi, 2.0f, 0.0f, 0.0f);
                const Mat4 arm_a = pushed(moved, dz), arm_b = pushed(stays, dz);
                const std::vector<float> p = step_body(s, a, f, moved, &arm_a), q = step_body(s, b, f, stays, &arm_b);
                if (f == 59u) before = q;
                if (f == kCut) CHECK(apart_mm(q, before) > 20.0f);  // the arm does push
                if (f >= kCut) worst = std::fmax(worst, apart_mm(p, q));
            }
            CHECK(worst < 1.0f);
            miyura_destroy(a);
            miyura_destroy(b);
        }
    }
}

TEST(a_threshold_that_trips_every_frame_still_lets_the_cloth_react) {
    // 1.5 m in every frame is a cut in every frame. Meanwhile the arm moves into the hem: the skirt must give way as it
    // does on a standing body, not ride along frozen.
    for (uint32_t substeps : {1u, 2u}) {
        for (uint32_t policy = 2u; policy <= 3u; ++policy) {
            Scene s(false, false, substeps, 0.36f);
            const std::vector<uint32_t> blk = block({}, {jump_rec(policy, 8u)});
            MiyuraInstance* a = make(s.mb.desc, blk);
            MiyuraInstance* b = make(s.mb.desc, blk);
            if (!a || !b) continue;
            float worst = 0.0f;
            std::vector<float> before;
            for (uint32_t f = 0u; f <= 160u; ++f) {
                const float in = f < 120u ? 0.0f : std::fmin(1.0f, static_cast<float>(f - 120u) / 20.0f);
                const Mat4 stays = mat_rot_y(0.0, 0.0f, 0.0f, 0.0f);
                const Mat4 runs = mat_rot_y(0.0, 0.0f, 0.0f, f < 120u ? 0.0f : 1.5f * static_cast<float>(f - 119u));
                const Mat4 arm_a = pushed(runs, -0.06f * in), arm_b = pushed(stays, -0.06f * in);
                const std::vector<float> p = step_body(s, a, f, runs, &arm_a), q = step_body(s, b, f, stays, &arm_b);
                if (f == 119u) before = p;
                if (f == 160u) CHECK(apart_mm(p, before) > 20.0f);
                if (f >= 120u) worst = std::fmax(worst, apart_mm(p, q));
            }
            CHECK(worst < 2.0f);
            miyura_destroy(a);
            miyura_destroy(b);
        }
    }
}

TEST(a_snapshot_between_the_cut_frame_and_the_next_continues_bit_for_bit) {
    constexpr uint32_t kCut = 180u;
    for (uint32_t policy = 2u; policy <= 3u; ++policy) {
        Scene s(true, false, 2u);
        clear_of_the_capsule(s, 0.8f);
        const std::vector<uint32_t> blk = block({jump_rec(policy, 8u)}, {jump_rec(policy, 8u)});
        MiyuraInstance* a = make(s.mb.desc, blk);
        MiyuraInstance* b = make(s.mb.desc, blk);
        if (!a || !b) continue;
        for (uint32_t f = 0u; f <= kCut; ++f) step_body(s, a, f, walking(f, kCut, true));
        CHECK_EQ(sheet_state(a)[1], 8u);  // the body's share is still out of the velocity
        size_t n = 0u, w = 0u;
        CHECK_EQ(miyura_snapshot_size(a, &n), MIYURA_OK);
        std::vector<uint8_t> snap(n);
        CHECK_EQ(miyura_snapshot_save(a, snap.data(), n, &w), MIYURA_OK);
        CHECK_EQ(miyura_snapshot_load(b, snap.data(), w), MIYURA_OK);
        for (uint32_t f = kCut + 1u; f <= kCut + 10u; ++f) {
            const std::vector<float> p = step_body(s, a, f, walking(f, kCut, true)),
                                     q = step_body(s, b, f, walking(f, kCut, true));
            CHECK(std::memcmp(p.data(), q.data(), p.size() * sizeof(float)) == 0);
        }
        CHECK_EQ(sheet_state(a)[1], 0u);
        miyura_destroy(a);
        miyura_destroy(b);
    }
}

TEST(an_arm_close_to_the_skirt_does_not_push_it_on_a_turning_cut) {
    // 1.2 cm of clearance to the hem, a 90 degree cut: a collider that swept, or ran along the chord between its old and
    // new placement, would pass inside the skirt.
    for (uint32_t substeps : {1u, 2u, 4u}) {
        for (uint32_t policy = 1u; policy <= 3u; ++policy) {
            Scene s(false, false, substeps, 0.36f);
            const std::vector<uint32_t> blk = block({}, {jump_rec(policy, 8u)});
            MiyuraInstance* a = make(s.mb.desc, blk);
            MiyuraInstance* still = make(s.mb.desc, blk);
            if (!a || !still) continue;
            for (uint32_t f = 0u; f <= kJump + 30u; ++f) {
                const std::vector<float> p = step(s, a, f, Jump{}), q = step(s, still, f, kStay);
                if (f == kJump) CHECK(apart_mm(p, q) < (policy == 1u ? 6.0f : 0.1f));  // policy 1: from the rest pose
                if (f == kJump + 30u) CHECK(apart_mm(p, q) < 1.0f);
            }
            miyura_destroy(a);
            miyura_destroy(still);
        }
    }
}

TEST(a_cut_sheet_is_not_faded_back_to_the_base_carry) {
    Scene s;
    MiyuraInstance* a = make(s.mb.desc, block({}, {jump_rec(3u, 4u)}));
    if (!a) return;
    for (uint32_t f = 0u; f < kJump; ++f) step(s, a, f, Jump{});
    for (uint32_t k = 0u; k <= 5u; ++k) {
        step(s, a, kJump + k, Jump{});
        CHECK_EQ(sheet_state(a)[0], k < 3u ? 3u - k : 0u);
    }
    // the countdown is kept, the follow fraction of the hook stays at the base (0 at inertia 1): the sheet's velocity
    // already holds the body's motion
    const miyura::StateView S = miyura::make_state_view(a->layout, a->block);
    for (uint32_t left = 0u; left <= 3u; ++left) {
        sheet_state(a)[0] = left;
        miyura::ExtCall x;
        x.hook = miyura::kHookHA;
        x.m = &a->model;
        x.S = &S;
        x.rt = &a->ext;
        x.slot = &a->ext.slots[0];
        x.object = 0u;
        x.h = 1.0f / 60.0f;
        float al = 1.0f, aa = 1.0f;
        bool take = false;
        x.alpha_lin = &al;
        x.alpha_ang = &aa;
        x.take_carry = &take;
        a->ext.slots[0].d->hook(x);
        CHECK(take);
        CHECK(al == 1.0f && aa == 1.0f);
    }
    miyura_destroy(a);
}

TEST(a_block_without_sheet_records_behaves_as_a_neutral_one) {
    Scene s;
    MiyuraInstance* none = make(s.mb.desc, block({}, {}));
    MiyuraInstance* neutral = make(s.mb.desc, block({}, {Rec{}}));
    if (!none || !neutral) return;
    for (uint32_t f = 0u; f <= kJump + 5u; ++f) {
        const std::vector<float> p = step(s, none, f, Jump{}), q = step(s, neutral, f, Jump{});
        CHECK(std::memcmp(p.data(), q.data(), p.size() * sizeof(float)) == 0);
    }
    miyura_destroy(none);
    miyura_destroy(neutral);
}

TEST(sheet_records_are_checked) {
    struct Bad {
        std::vector<uint32_t> blk;
        bool moving;
        MiyuraStatus status;
        uint32_t offset;
        int32_t sub;
    };
    std::vector<uint32_t> cut_short = block({}, {Rec{}});
    cut_short.resize(4u);
    cut_short[0] = 16u;
    const Bad bad[] = {{block({}, {Rec{}, Rec{}}), true, MIYURA_ERR_VALIDATION_FAILED, 8u, -1},
                       {cut_short, true, MIYURA_ERR_STRUCT_SIZE, 0u, -1},
                       {block({}, {jump_rec(1u)}), false, MIYURA_ERR_VALIDATION_FAILED, 16u, 0}};
    for (const Bad& b : bad) {
        Scene s;
        if (!b.moving) s.sd.flags &= ~MIYURA_SHEET_FLAG_MOVING_BODY;
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        make(s.mb.desc, b.blk, &e, b.status);
        CHECK_EQ(e.field_offset, b.offset);
        CHECK_EQ(e.sub_index, b.sub);
    }
}

TEST(a_snapshot_in_the_middle_of_a_sheet_fade_continues_bit_for_bit) {
    Scene s;
    const std::vector<uint32_t> blk = block({}, {jump_rec(3u, 20u)});
    MiyuraInstance* a = make(s.mb.desc, blk);
    MiyuraInstance* b = make(s.mb.desc, blk);
    if (!a || !b) return;
    for (uint32_t f = 0u; f <= kJump + 5u; ++f) step(s, a, f, Jump{});
    CHECK(sheet_state(a)[0] > 0u);
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(a, &n), MIYURA_OK);
    std::vector<uint8_t> snap(n);
    CHECK_EQ(miyura_snapshot_save(a, snap.data(), n, &w), MIYURA_OK);
    CHECK_EQ(miyura_snapshot_load(b, snap.data(), w), MIYURA_OK);
    for (uint32_t f = kJump + 6u; f <= kJump + 30u; ++f) {
        const std::vector<float> p = step(s, a, f, Jump{}), q = step(s, b, f, Jump{});
        CHECK(std::memcmp(p.data(), q.data(), p.size() * sizeof(float)) == 0);
    }
    miyura_destroy(a);
    miyura_destroy(b);
}

TEST(nothing_is_flung_off_a_collider_on_a_cut_with_substeps) {
    // A sheet and a chain resting on a capsule, the body moved 2 m in one frame of 3 substeps under policy 1: the capsule
    // must not sweep through them, nor drag them by the speed of the jump.
    Scene s(true, false, 3u);
    MiyuraInstance* a = make(s.mb.desc, block({jump_rec(1u)}, {jump_rec(1u)}));
    if (!a) return;
    const Jump j{0.0f, 2.0f, 0.0, kJump};
    std::vector<float> prev;
    float worst = 0.0f;
    for (uint32_t f = 0u; f <= kJump + 30u; ++f) {
        const std::vector<float> p = step(s, a, f, j);
        if (f == kJump - 1u) {  // both do touch: pushed forward out of the capsule
            CHECK(p[(3u * 4u + 1u) * 3u + 2u] > 0.001f);
            CHECK(p[(16u + 3u) * 3u + 2u] > 0.001f);
        }
        if (f > kJump) worst = std::fmax(worst, apart_mm(p, prev));
        prev = p;
    }
    CHECK(worst * 60.0f < 1000.0f);  // m/s times 1000
    miyura_destroy(a);
}

TEST(a_reference_bone_or_a_cap_leaves_a_carried_chain_under_its_root) {
    // A chain at 4 m/s. The reference bone (here the root itself, blend 1) and the inertia cap both change the carry, so
    // the inertia scales no longer say what relative damping still has to treat as the body's motion.
    Rec by_ref;
    by_ref.tr = 0.0f;
    by_ref.rr = 0.0f;
    by_ref.w = 1.0f;
    by_ref.ref = 0u;
    Rec capped;
    capped.cap = 0.5f;
    for (const Rec& rec : {by_ref, capped}) {
        for (uint32_t flags : {0u, static_cast<uint32_t>(MIYURA_CHAIN_FLAG_MOVING_BODY)}) {
            ModelBuilder mb;
            const uint32_t c = mb.add_hanging_chain(6u, 0.06f);
            MiyuraChainDesc& ch = mb.chains[c];
            ch.solver_profile = MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM;
            ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | flags;
            ch.stiffness_rate = 10.0f;
            ch.damping_rate = 20.0f;
            if (flags != 0u) {  // required with MOVING_BODY
                ch.stiffness_length = 0.07f;
                ch.air_damping = 2.0f;
            }
            for (MiyuraChainNodeDesc& n : mb.nodes[c]) {
                n.mass = 0.02f;
                n.radius = 0.01f;
            }
            mb.finalize();
            MiyuraInstance* inst = make(mb.desc, block({rec}, {}));
            if (!inst) continue;
            OutputBuffer ob(6u);
            float z = 0.0f;
            for (uint32_t f = 0u; f < 180u; ++f) {
                z = 4.0f * static_cast<float>(f) / 60.0f;
                FrameBuilder fb(1u, 0u);
                fb.roots[0] = mat_translate(0.0f, 0.0f, z);
                fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
                fb.finalize();
                CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
            }
            float tip[3];
            ob.node_pos(5u, tip);
            const float ahead = 1000.0f * (tip[2] - z);
            if (flags == 0u) CHECK(ahead > 200.0f);  // about 296 and 295 mm
            else CHECK(std::fabs(ahead) < 2.0f);
            miyura_destroy(inst);
        }
    }
}

TFW_MAIN()
