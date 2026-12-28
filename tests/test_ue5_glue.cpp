// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <xmmintrin.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "r4_alloc.h"
#include "tfw.h"
#include "MiyuraRigGlue.h"
#include "miyura_rig/miyura_rig.h"

#ifndef MIYURA_RIG_PRESET_DIR
#define MIYURA_RIG_PRESET_DIR "rig/presets"
#endif

namespace {

std::string read_text(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return std::string((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
}

// ------------------------------------------------------------------ Unreal-convention skeleton
struct UeRig {
    MiyuraHost::SkeletonData sk;
    int add(const std::string& name, int parent, const double h[3], const double t[3]) {
        const int i = static_cast<int>(sk.names.size());
        sk.names.push_back(name);
        sk.parents.push_back(parent);
        // local X along the bone (Unreal style), Y perpendicular, Z = X x Y; FMatrix layout: columns X, Y, Z, translation
        double x[3] = {t[0] - h[0], t[1] - h[1], t[2] - h[2]};
        const double len = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
        for (double& v : x) v /= len;
        const double ref[3] = {std::fabs(x[1]) < 0.9 ? 0.0 : 1.0, std::fabs(x[1]) < 0.9 ? 1.0 : 0.0, 0.0};
        double y[3] = {ref[1] * x[2] - ref[2] * x[1], ref[2] * x[0] - ref[0] * x[2], ref[0] * x[1] - ref[1] * x[0]};
        const double ly = std::sqrt(y[0] * y[0] + y[1] * y[1] + y[2] * y[2]);
        for (double& v : y) v /= ly;
        const double z[3] = {x[1] * y[2] - x[2] * y[1], x[2] * y[0] - x[0] * y[2], x[0] * y[1] - x[1] * y[0]};
        double m[16] = {x[0], x[1], x[2], 0.0, y[0], y[1], y[2], 0.0, z[0], z[1], z[2], 0.0, h[0], h[1], h[2], 1.0};
        sk.restMatrices.insert(sk.restMatrices.end(), m, m + 16);
        sk.heads.insert(sk.heads.end(), h, h + 3);
        sk.tails.insert(sk.tails.end(), t, t + 3);
        return i;
    }
    std::vector<int> chain(const std::string& prefix, int parent, const double root[3], const double dir[3], double len, int count) {
        std::vector<int> out;
        double h[3] = {root[0], root[1], root[2]};
        for (int i = 0; i < count; ++i) {
            const double t[3] = {h[0] + dir[0] * len, h[1] + dir[1] * len, h[2] + dir[2] * len};
            char nm[96];
            std::snprintf(nm, sizeof nm, "%s_%02d", prefix.c_str(), i);
            parent = add(nm, parent, h, t);
            out.push_back(parent);
            h[0] = t[0];
            h[1] = t[1];
            h[2] = t[2];
        }
        return out;
    }
    void finish() {
        std::vector<double> tails = sk.tails;
        std::vector<uint32_t> flags;
        MiyuraHost::FillTails(sk.parents, sk.heads, tails, flags);
        sk.flags = flags;  // end flags only; tails stay as authored
    }
};

struct Character {
    UeRig rig;
    int hips = -1, head = -1;
    int skirtBones = 0;
};

// Z-up, centimetres. Hips at 95 cm, head to 176 cm; two short twintails (R = +Y) above the arms, a ring skirt of 12 columns x 5 rows.
Character make_character(bool skirt = true, bool hairThroughArm = false) {
    Character c;
    UeRig& r = c.rig;
    const double up[3] = {0, 0, 1}, down[3] = {0, 0, -1};
    auto p = [](double x, double y, double z) { return std::vector<double>{x, y, z}; };
    c.hips = r.add("hips", -1, p(0, 0, 95).data(), p(0, 0, 105).data());
    const int spine = r.add("spine", c.hips, p(0, 0, 105).data(), p(0, 0, 120).data());
    const int chest = r.add("chest", spine, p(0, 0, 120).data(), p(0, 0, 135).data());
    const int upper = r.add("upper_chest", chest, p(0, 0, 135).data(), p(0, 0, 150).data());
    const int neck = r.add("neck", upper, p(0, 0, 150).data(), p(0, 0, 158).data());
    c.head = r.add("head", neck, p(0, 0, 158).data(), p(0, 0, 176).data());
    (void)up;
    // legs (down) and arms (out along Y; +Y is the character's right side), so the topology looks like a humanoid
    for (int side = -1; side <= 1; side += 2) {
        const char* tag = side > 0 ? "R" : "L";
        const double y = 9.0 * side;
        const int ul = r.add(std::string("upper_leg_") + tag, c.hips, p(0, y, 92).data(), p(0, y, 50).data());
        const int ll = r.add(std::string("lower_leg_") + tag, ul, p(0, y, 50).data(), p(0, y, 10).data());
        const int ft = r.add(std::string("foot_") + tag, ll, p(0, y, 10).data(), p(12, y, 3).data());
        r.add(std::string("toes_") + tag, ft, p(12, y, 3).data(), p(18, y, 2).data());
        const int sh = r.add(std::string("shoulder_") + tag, upper, p(0, 5.0 * side, 144).data(), p(0, 15.0 * side, 144).data());
        const int ua = r.add(std::string("upper_arm_") + tag, sh, p(0, 15.0 * side, 144).data(), p(0, 40.0 * side, 144).data());
        const int la = r.add(std::string("lower_arm_") + tag, ua, p(0, 40.0 * side, 144).data(), p(0, 65.0 * side, 144).data());
        const int hd = r.add(std::string("hand_") + tag, la, p(0, 65.0 * side, 144).data(), p(0, 73.0 * side, 144).data());
        for (int f = 0; f < 3; ++f) {
            const double x = 2.0 * (f - 1);
            const int a = r.add(std::string("finger") + std::to_string(f) + "_a_" + tag, hd, p(x, 73.0 * side, 144).data(), p(x, 76.0 * side, 144).data());
            r.add(std::string("finger") + std::to_string(f) + "_b_" + tag, a, p(x, 76.0 * side, 144).data(), p(x, 79.0 * side, 144).data());
        }
    }
    const double rootR[3] = {-2.0, 14.0, 170.0}, rootL[3] = {-2.0, -14.0, 170.0};
    if (hairThroughArm) {  // long hair that starts inside the arm collider: the first steps push it out
        const double longR[3] = {-2.0, 12.0, 168.0}, longL[3] = {-2.0, -12.0, 168.0};
        r.chain("twintail_R", c.head, longR, down, 5.0, 9);
        r.chain("twintail_L", c.head, longL, down, 5.0, 9);
    } else {
        r.chain("twintail_R", c.head, rootR, down, 2.5, 7);
    }
    if (!hairThroughArm) r.chain("twintail_L", c.head, rootL, down, 2.5, 7);
    if (skirt)
        for (int col = 0; col < 12; ++col) {
            const double a = 6.283185307179586 * col / 12.0;
            const double root[3] = {17.0 * std::cos(a), 17.0 * std::sin(a), 92.0};
            r.chain("skirt_" + std::to_string(col), c.hips, root, down, 9.0, 5);
            c.skirtBones += 5;
        }
    r.finish();
    return c;
}

MiyuraHost::BuildInput make_input(const MiyuraHost::SkeletonData& sk) {
    MiyuraHost::BuildInput in;
    in.skeleton = &sk;
    in.rulesJson = read_text(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
    in.presetsJson = read_text(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json");
    return in;
}

// Step helper: drives the runtime with the rest pose (optionally moving the whole character along X) and returns the output rows.
std::vector<float> run(MiyuraHost::RigRuntime& rt, const MiyuraHost::SkeletonData& sk, int frames, double xPerFrame = 0.0,
                       const float wind[3] = nullptr) {
    std::vector<float> all;
    for (int f = 0; f < frames; ++f) {
        double* in = rt.InMatrices();
        for (size_t i = 0; i < rt.SampleMap().size(); ++i) {
            std::memcpy(in + i * 16, &sk.restMatrices[static_cast<size_t>(rt.SampleMap()[i]) * 16], sizeof(double) * 16);
            in[i * 16 + 12] += xPerFrame * f;
        }
        MiyuraHost::FrameParams p;
        p.frameIndex = f;
        p.simTimeSeconds = f / 60.0;
        p.reset = f == 0;
        if (wind) {
            for (int k = 0; k < 3; ++k) p.wind[k] = wind[k];
        }
        const MiyuraHost::Failure fail = rt.Step(p);
        if (!fail.Ok()) {
            std::printf("  step failed: %s\n", fail.Describe().c_str());
            return {};
        }
        const size_t n = rt.OutputBones().size() * 4;
        all.insert(all.end(), rt.OutQuats(), rt.OutQuats() + n);
    }
    return all;
}

// parent-relative rest rotation of every bone as an xyzw quaternion (what the output rows hold when nothing moves)
std::vector<double> rest_local_quats(const MiyuraHost::SkeletonData& sk) {
    auto at = [&](size_t bone, int r, int k) { return sk.restMatrices[bone * 16 + static_cast<size_t>(4 * k + r)]; };
    std::vector<double> out(sk.Count() * 4, 0.0);
    for (size_t b = 0; b < sk.Count(); ++b) {
        double L[3][3];
        for (int r = 0; r < 3; ++r)
            for (int k = 0; k < 3; ++k) {
                double acc = 0.0;
                if (sk.parents[b] < 0)
                    acc = at(b, r, k);
                else
                    for (int j = 0; j < 3; ++j) acc += at(static_cast<size_t>(sk.parents[b]), j, r) * at(b, j, k);
                L[r][k] = acc;
            }
        double q[4];
        const double tr = L[0][0] + L[1][1] + L[2][2];
        if (tr > 0.0) {
            const double s = std::sqrt(tr + 1.0) * 2.0;
            q[3] = 0.25 * s; q[0] = (L[2][1] - L[1][2]) / s; q[1] = (L[0][2] - L[2][0]) / s; q[2] = (L[1][0] - L[0][1]) / s;
        } else if (L[0][0] > L[1][1] && L[0][0] > L[2][2]) {
            const double s = std::sqrt(1.0 + L[0][0] - L[1][1] - L[2][2]) * 2.0;
            q[3] = (L[2][1] - L[1][2]) / s; q[0] = 0.25 * s; q[1] = (L[0][1] + L[1][0]) / s; q[2] = (L[0][2] + L[2][0]) / s;
        } else if (L[1][1] > L[2][2]) {
            const double s = std::sqrt(1.0 + L[1][1] - L[0][0] - L[2][2]) * 2.0;
            q[3] = (L[0][2] - L[2][0]) / s; q[0] = (L[0][1] + L[1][0]) / s; q[1] = 0.25 * s; q[2] = (L[1][2] + L[2][1]) / s;
        } else {
            const double s = std::sqrt(1.0 + L[2][2] - L[0][0] - L[1][1]) * 2.0;
            q[3] = (L[1][0] - L[0][1]) / s; q[0] = (L[0][2] + L[2][0]) / s; q[1] = (L[1][2] + L[2][1]) / s; q[2] = 0.25 * s;
        }
        for (int k = 0; k < 4; ++k) out[b * 4 + static_cast<size_t>(k)] = q[k];
    }
    return out;
}

// forward kinematics of the whole skeleton from parent-relative rotations (xyzw per bone): world head positions in host space
// (solved: three values per bone, in the parent's frame, NaN = the rest offset)
std::vector<double> fk_heads(const MiyuraHost::SkeletonData& sk, const std::vector<double>& localQ, const std::vector<double>& solved = {}) {
    auto mul = [](const double* a, const double* b, double* o) {
        o[0] = a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1];
        o[1] = a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0];
        o[2] = a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3];
        o[3] = a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2];
    };
    auto rot = [](const double* q, const double* v, double* o) {
        const double tx = 2 * (q[1] * v[2] - q[2] * v[1]), ty = 2 * (q[2] * v[0] - q[0] * v[2]), tz = 2 * (q[0] * v[1] - q[1] * v[0]);
        o[0] = v[0] + q[3] * tx + (q[1] * tz - q[2] * ty);
        o[1] = v[1] + q[3] * ty + (q[2] * tx - q[0] * tz);
        o[2] = v[2] + q[3] * tz + (q[0] * ty - q[1] * tx);
    };
    const size_t n = sk.Count();
    std::vector<double> world(n * 4), pos(n * 3);
    for (size_t b = 0; b < n; ++b) {
        const int32_t p = sk.parents[b];
        if (p < 0) {
            std::memcpy(&world[b * 4], &localQ[b * 4], 4 * sizeof(double));
            std::memcpy(&pos[b * 3], &sk.heads[b * 3], 3 * sizeof(double));
            continue;
        }
        mul(&world[static_cast<size_t>(p) * 4], &localQ[b * 4], &world[b * 4]);
        // offset of the child head in the parent's rest frame: Rrest_p^T (h_b - h_p)
        double d[3], off[3];
        for (int k = 0; k < 3; ++k) d[k] = sk.heads[b * 3 + static_cast<size_t>(k)] - sk.heads[static_cast<size_t>(p) * 3 + static_cast<size_t>(k)];
        for (int k = 0; k < 3; ++k) off[k] = sk.restMatrices[static_cast<size_t>(p) * 16 + static_cast<size_t>(4 * k)] * d[0] + sk.restMatrices[static_cast<size_t>(p) * 16 + static_cast<size_t>(4 * k + 1)] * d[1] + sk.restMatrices[static_cast<size_t>(p) * 16 + static_cast<size_t>(4 * k + 2)] * d[2];
        if (!solved.empty() && !std::isnan(solved[b * 3])) std::memcpy(off, &solved[b * 3], sizeof off);
        double w[3];
        rot(&world[static_cast<size_t>(p) * 4], off, w);
        for (int k = 0; k < 3; ++k) pos[b * 3 + static_cast<size_t>(k)] = pos[static_cast<size_t>(p) * 3 + static_cast<size_t>(k)] + w[k];
    }
    return pos;
}

// head position of one bone after the given output rows (all other bones keep their rest rotation); at_solved: sheet bones at the
// positions of the last step, as the node writes them
std::vector<double> head_after(const MiyuraHost::SkeletonData& sk, MiyuraHost::RigRuntime& rt, const std::vector<float>& rows, size_t frame,
                               bool at_solved = false) {
    std::vector<double> q = rest_local_quats(sk), solved;
    const std::vector<int32_t> host = rt.OutputHostBones();
    for (size_t r = 0; r < host.size(); ++r)
        for (int k = 0; k < 4; ++k) q[static_cast<size_t>(host[r]) * 4 + static_cast<size_t>(k)] = rows[(frame * host.size() + r) * 4 + static_cast<size_t>(k)];
    if (at_solved) {
        solved.assign(sk.Count() * 3, std::nan(""));
        for (size_t r = 0; r < host.size(); ++r)
            for (size_t k = 0; k < 3 && rt.IsSheetRow(static_cast<int32_t>(r)); ++k)
                solved[static_cast<size_t>(host[r]) * 3 + k] = rt.OutPositions()[r * 3 + k];
    }
    return fk_heads(sk, q, solved);
}

int bone_index(const MiyuraHost::SkeletonData& sk, const char* name) {
    for (size_t i = 0; i < sk.Count(); ++i)
        if (sk.names[i] == name) return static_cast<int>(i);
    return -1;
}

bool bit_equal(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

}  // namespace

TEST(unreal_convention_matches_the_documented_contract) {
    const MiyuraRigHostConvention c = MiyuraHost::UnrealConvention();
    CHECK_EQ(c.struct_size, static_cast<uint32_t>(sizeof c));
    CHECK_EQ(c.matrix_order, MIYURA_RIG_MATRIX_COLUMN_MAJOR);  // FMatrix memory: translation in elements 12..14
    CHECK_EQ(c.element_type, MIYURA_RIG_ELEMENT_FLOAT64);
    CHECK_EQ(c.quat_order, MIYURA_RIG_QUAT_XYZW);
    CHECK_EQ(c.output_rotation_ref, MIYURA_RIG_OUTPUT_REL_PARENT_POSE);
    CHECK(c.unit_scale == 0.01);
    // left-handed Z-up -> the right-handed +Y-up authority frame: X stays, Y and Z swap
    const double want[9] = {1, 0, 0, 0, 0, 1, 0, 1, 0};
    for (int k = 0; k < 9; ++k) CHECK(c.axis_map[k] == want[k]);
    const double origin[3] = {1.0, 2.0, 3.0};
    const MiyuraRigHostConvention o = MiyuraHost::UnrealConvention(origin, MIYURA_RIG_AXIS_PLUS_Y);
    CHECK(o.reference_origin[2] == 3.0 && o.bone_axis == MIYURA_RIG_AXIS_PLUS_Y);
}

TEST(fill_tails_uses_first_child_and_marks_leaves) {
    std::vector<int32_t> parents = {-1, 0, 1, 1};
    std::vector<double> heads = {0, 0, 0, 0, 0, 10, 0, 0, 20, 0, 5, 20};
    std::vector<double> tails;
    std::vector<uint32_t> flags;
    MiyuraHost::FillTails(parents, heads, tails, flags);
    CHECK(tails[2] == 10.0);                    // bone 0 -> first child
    CHECK(tails[3 * 1 + 2] == 20.0);            // bone 1 -> its first child (bone 2)
    CHECK((flags[2] & MIYURA_RIG_BONE_IS_END) != 0 && (flags[3] & MIYURA_RIG_BONE_IS_END) != 0);
    CHECK((flags[0] & MIYURA_RIG_BONE_IS_END) == 0);
    CHECK(tails[3 * 2 + 2] > heads[3 * 2 + 2]);  // leaf extends its parent's direction
}

TEST(slot_plan_adds_followers_and_rejects_bad_order) {
    // 0 root, 1 child (output), 2 child of 1 (follower), 3 child of 2 (follower), 4 child of 0 (untouched)
    const std::vector<int32_t> parents = {-1, 0, 1, 2, 0};
    const MiyuraHost::SlotPlan plan = MiyuraHost::BuildSlotPlan({1}, parents);
    CHECK(plan.ok);
    CHECK_EQ(plan.ops.size(), static_cast<size_t>(3));
    CHECK(plan.ops[0].bone == 1 && plan.ops[0].slot == 0 && plan.ops[0].parentOp == -1 && plan.ops[0].parentBone == 0);
    CHECK(plan.ops[1].bone == 2 && plan.ops[1].slot == -1 && plan.ops[1].parentOp == 0);
    CHECK(plan.ops[2].bone == 3 && plan.ops[2].parentOp == 1);
    CHECK(!MiyuraHost::BuildSlotPlan({1}, {-1, 2, 0}).ok);   // child before parent
    CHECK(!MiyuraHost::BuildSlotPlan({7}, parents).ok);      // output bone out of range
}

TEST(session_is_kept_only_for_the_same_skeleton_and_asset) {
    const Character ch = make_character();
    const MiyuraHost::SkeletonData& sk = ch.rig.sk;
    const int asset = 0, other = 0;
    CHECK(MiyuraHost::CanKeepSession(true, sk, sk, &asset, &asset));
    CHECK(!MiyuraHost::CanKeepSession(false, sk, sk, &asset, &asset));   // first call, failed build
    CHECK(!MiyuraHost::CanKeepSession(true, sk, sk, &asset, &other));    // another asset
    CHECK(!MiyuraHost::CanKeepSession(true, sk, sk, &asset, nullptr));   // asset removed
    CHECK(!MiyuraHost::CanKeepSession(true, MiyuraHost::SkeletonData(), sk, &asset, &asset));
    MiyuraHost::SkeletonData changed = sk;
    changed.names[3] += "_x";
    CHECK(!MiyuraHost::CanKeepSession(true, sk, changed, &asset, &asset));
    changed = sk;
    changed.parents[3] = 0;
    CHECK(!MiyuraHost::CanKeepSession(true, sk, changed, &asset, &asset));
    changed = sk;
    changed.restMatrices[3 * 16 + 12] += 1.0e-9;  // a re-imported mesh
    CHECK(!MiyuraHost::CanKeepSession(true, sk, changed, &asset, &asset));
}

TEST(bones_missing_in_a_lod_follow_their_nearest_present_ancestor) {
    const Character ch = make_character();
    const MiyuraHost::SkeletonData& sk = ch.rig.sk;
    const size_t n = sk.Count();
    std::vector<int32_t> map(n);
    for (size_t i = 0; i < n; ++i) map[i] = static_cast<int32_t>(i);
    std::vector<uint8_t> present(n, 1u);
    CHECK(MiyuraHost::PlanMissingSamples(map, sk, present).empty());
    // a hand and everything below it goes: all of them hang on the forearm
    int hand = -1, forearm = -1;
    for (size_t i = 0; i < n; ++i) {
        if (sk.names[i] == "hand_R") hand = static_cast<int>(i);
        if (sk.names[i] == "lower_arm_R") forearm = static_cast<int>(i);
    }
    CHECK(hand >= 0 && forearm >= 0);
    size_t gone = 0;
    for (size_t i = 0; i < n; ++i) {
        const int32_t p = sk.parents[i];
        if (static_cast<int>(i) == hand || (p >= 0 && !present[static_cast<size_t>(p)])) {
            present[i] = 0u;
            ++gone;
        }
    }
    const std::vector<MiyuraHost::MissingSample> plan = MiyuraHost::PlanMissingSamples(map, sk, present);
    CHECK_EQ(plan.size(), gone);
    CHECK(gone > 1u);
    // the forearm turned a quarter about Z and moved: the derived matrix is the bone carried along rigidly
    const double move[16] = {0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1, 0, 7, -3, 2, 1};
    for (const MiyuraHost::MissingSample& m : plan) {
        CHECK_EQ(m.ancestor, forearm);
        double anc[16], got[16], want[16];
        MiyuraHost::Multiply(&sk.restMatrices[static_cast<size_t>(forearm) * 16u], move, anc);
        MiyuraHost::Multiply(m.relative, anc, got);
        MiyuraHost::Multiply(&sk.restMatrices[static_cast<size_t>(map[static_cast<size_t>(m.row)]) * 16u], move, want);
        for (int k = 0; k < 16; ++k) CHECK(std::fabs(got[k] - want[k]) < 1.0e-9);
    }
}

TEST(reference_translation_is_for_driven_bones_below_a_parent) {
    CHECK(MiyuraHost::TakesReferenceTranslation(true, 0, 3));
    CHECK(!MiyuraHost::TakesReferenceTranslation(false, 0, 3));  // option off: nothing changes
    CHECK(!MiyuraHost::TakesReferenceTranslation(true, -1, 3));  // a follower
    CHECK(!MiyuraHost::TakesReferenceTranslation(true, 0, -1));  // a root bone
    const double anim[3] = {1.0, 2.0, 3.0}, ref[3] = {0.1, 0.2, 0.3};
    double out[3];
    MiyuraHost::BlendTranslation(anim, ref, 1.0, out);
    CHECK(out[0] == ref[0] && out[1] == ref[1] && out[2] == ref[2]);
    MiyuraHost::BlendTranslation(anim, ref, 0.5, out);
    CHECK(std::fabs(out[2] - 1.65) < 1.0e-12);
}

TEST(warmup_request_waits_out_reset_frames) {
    MiyuraHost::WarmupRequest r;
    CHECK(!r.Take(false, false));
    // a plain request: once per rising edge
    CHECK(r.Take(true, false));
    CHECK(!r.Take(true, false));
    CHECK(!r.Take(false, false));
    // a one-frame pulse on a reset frame, the reset held for one more frame
    CHECK(!r.Take(true, true));
    CHECK(!r.Take(false, true));
    CHECK(r.Take(false, false));
    CHECK(!r.Take(false, false));
    // held through the reset: served once
    CHECK(!r.Take(true, true));
    CHECK(r.Take(true, false));
    CHECK(!r.Take(true, false));
}

TEST(solved_translation_is_for_sheet_bones_on_an_unscaled_component) {
    const float solved[3] = {9.0f, -1.0f, 0.5f};
    const double one[3] = {1.0, 1.0, 1.0}, hundred[3] = {100.0, 100.0, 100.0}, two[3] = {2.0, 2.0, 2.0}, skew[3] = {1.0, 2.0, 1.0};
    double out[3];
    CHECK(MiyuraHost::SolvedTranslation(true, 3, solved, one, one, out));
    CHECK(out[0] == 9.0 && out[1] == -1.0 && out[2] == 0.5);
    CHECK(MiyuraHost::SolvedTranslation(true, 3, solved, one, hundred, out));  // a scaled parent bone: its own units
    CHECK(std::fabs(out[0] - 0.09) < 1.0e-12);
    CHECK(!MiyuraHost::SolvedTranslation(false, 3, solved, one, one, out));  // a chain's bone or a follower
    CHECK(!MiyuraHost::SolvedTranslation(true, -1, solved, one, one, out));  // a root bone
    CHECK(!MiyuraHost::SolvedTranslation(true, 3, solved, two, one, out));   // a scaled component
    CHECK(!MiyuraHost::SolvedTranslation(true, 3, solved, one, skew, out));  // a parent scaled unevenly
}

TEST(sheet_rows_give_solved_positions_in_the_parents_frame) {
    const Character ch = make_character();
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(make_input(ch.rig.sk)).Ok());
    const size_t rows = rt.OutputBones().size();
    // the rest translation of every output bone along its parent's axes (the columns of the rest matrix)
    std::vector<double> rest(rows * 3u, 0.0);
    size_t cloth = 0;
    for (size_t k = 0; k < rows; ++k) {
        const size_t b = static_cast<size_t>(rt.SampleMap()[rt.OutputBones()[k].bone]);
        const int p = ch.rig.sk.parents[b];
        CHECK(p >= 0);
        if (p < 0) return;
        for (size_t a = 0; a < 3; ++a)
            for (size_t j = 0; j < 3; ++j)
                rest[k * 3u + a] += ch.rig.sk.restMatrices[static_cast<size_t>(p) * 16u + 4u * a + j] *
                                    (ch.rig.sk.heads[b * 3u + j] - ch.rig.sk.heads[static_cast<size_t>(p) * 3u + j]);
        const bool skirt = ch.rig.sk.names[b].rfind("skirt_", 0) == 0;
        CHECK(rt.IsSheetRow(static_cast<int32_t>(k)) == skirt);
        cloth += skirt ? 1u : 0u;
    }
    CHECK(cloth > 0u);
    CHECK(!rt.IsSheetRow(-1) && !rt.IsSheetRow(static_cast<int32_t>(rows)));
    size_t at_rest = 0;  // sheet bones within 0.1 mm of their rest translation
    auto off_rest = [&]() {
        double worst = 0.0;
        at_rest = 0;
        for (size_t k = 0; k < rows; ++k) {
            if (!rt.IsSheetRow(static_cast<int32_t>(k))) continue;
            double d = 0.0;
            for (size_t a = 0; a < 3; ++a) {
                const double e = static_cast<double>(rt.OutPositions()[k * 3u + a]) - rest[k * 3u + a];
                d += e * e;
            }
            worst = std::fmax(worst, std::sqrt(d));
            at_rest += d < 1.0e-4 ? 1u : 0u;
        }
        return worst;
    };
    CHECK(!run(rt, ch.rig.sk, 1).empty());
    CHECK(off_rest() < 1.5);  // centimetres: the body's colliders push two columns out by one
    CHECK(at_rest * 4u > cloth * 3u);  // the others come out as the rest translations
    CHECK(!run(rt, ch.rig.sk, 40, 2.0).empty());
    std::printf("  sheet bones leave their rest translation by up to %.3f cm\n", off_rest());
    CHECK(off_rest() > 0.01);
}

TEST(build_discovers_chains_and_cloth_sheets_from_the_unreal_skeleton) {
    const Character ch = make_character();
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    MiyuraHost::RigRuntime rt;
    MiyuraHost::BuildReport rep;
    const MiyuraHost::Failure f = rt.Build(in, &rep);
    CHECK(f.Ok());
    if (!f.Ok()) {
        std::printf("  build: %s\n", f.Describe().c_str());
        return;
    }
    CHECK(rt.Valid());
    CHECK(rep.chains >= 2u);
    CHECK(rep.sheets >= 1u);
    CHECK(rep.sheetNodes > 0u && rep.outputBones > 0u);
    CHECK_EQ(rt.SampleMap().size(), ch.rig.sk.Count());
    CHECK(rt.SampleMap()[5] == 5);
    CHECK_EQ(rt.Info().skeleton_bone_count, static_cast<uint32_t>(ch.rig.sk.Count()));

    // cloth bone mapping: every sheet bone is a skirt bone and every skirt bone that is simulated shows up
    const std::vector<MiyuraHost::ClothBone> cloth = rt.ClothBones();
    CHECK(!cloth.empty());
    for (const MiyuraHost::ClothBone& c : cloth) {
        CHECK(c.hostBone >= 0 && ch.rig.sk.names[static_cast<size_t>(c.hostBone)].rfind("skirt_", 0) == 0);
        CHECK(c.sheetIndex < rep.sheets);
    }
    CHECK(MiyuraHost::ReportLines(rep).size() == rep.chainList.size() + 2);  // summary, identity, one line per chain
    // output bones as host indices line up with the plan
    const std::vector<int32_t> out = rt.OutputHostBones();
    CHECK_EQ(out.size(), rt.OutputBones().size());
    CHECK(MiyuraHost::BuildSlotPlan(out, ch.rig.sk.parents).ok);
}

// Unreal gives every leaf bone the end mark. With a skin the weights say where a strand ends.
TEST(end_bones_of_a_skinned_mesh_do_not_shorten_the_strands) {
    Character ch = make_character(false);
    UeRig& r = ch.rig;
    const double down[3] = {0, 0, -1};
    std::vector<int> bare, skirt;  // weightless bones; the skinned bone of every column
    for (int col = 0; col < 12; ++col) {  // a short skirt: one skinned bone and an end bone per column
        const double a = 6.283185307179586 * col / 12.0;
        const double root[3] = {17.0 * std::cos(a), 17.0 * std::sin(a), 92.0};
        const std::vector<int> b = r.chain("skirt_" + std::to_string(col), ch.hips, root, down, 14.0, 2);
        skirt.push_back(b[0]);
        bare.push_back(b[1]);
    }
    const double at[3] = {-14.0, 0.0, 165.0};
    for (int b : r.chain("hair_spare", ch.head, at, down, 4.0, 3)) bare.push_back(b);  // no skin at all
    r.finish();
    MiyuraHost::SkinData skin;
    skin.weightOffsets.push_back(0u);
    for (size_t b = 0; b < r.sk.Count(); ++b) {
        if (std::find(bare.begin(), bare.end(), static_cast<int>(b)) != bare.end()) continue;
        const double* m = &r.sk.restMatrices[b * 16];
        double len = 0.0;
        for (size_t k = 0; k < 3; ++k) len += (r.sk.tails[b * 3 + k] - r.sk.heads[b * 3 + k]) * m[k];
        for (int v = 0; v < 12; ++v) {
            const double u = len * (0.25 + 0.25 * (v / 4)), w = 1.5707963267948966 * (v % 4), rad = static_cast<int>(b) < 40 ? 4.0 : 0.5;
            for (size_t k = 0; k < 3; ++k) skin.positions.push_back(m[12 + k] + u * m[k] + rad * (std::cos(w) * m[4 + k] + std::sin(w) * m[8 + k]));
            skin.weightBones.push_back(static_cast<uint32_t>(b));
            skin.weights.push_back(1.0f);
            skin.weightOffsets.push_back(static_cast<uint32_t>(skin.weights.size()));
        }
    }
    MiyuraHost::BuildInput in = make_input(r.sk);
    in.skin = &skin;
    MiyuraHost::RigRuntime rt;
    const MiyuraHost::Failure f = rt.Build(in);
    if (!f.Ok()) std::printf("  build: %s\n", f.Describe().c_str());
    CHECK(f.Ok());
    const std::vector<int32_t> out = rt.OutputHostBones();
    auto driven = [&](int b) { return std::find(out.begin(), out.end(), b) != out.end(); };
    for (int b : skirt) CHECK(driven(b));
    for (int b : bare) CHECK(!driven(b));
    CHECK(driven(bone_index(r.sk, "twintail_R_06")));  // a leaf with skin swings like the bones above it
}

TEST(output_rotations_are_unit_and_stay_near_rest_for_a_static_pose) {
    const Character ch = make_character();
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(make_input(ch.rig.sk)).Ok());
    const std::vector<float> q = run(rt, ch.rig.sk, 60);
    CHECK(!q.empty());
    const std::vector<double> rest = rest_local_quats(ch.rig.sk);
    const size_t rows = rt.OutputBones().size();
    for (size_t k = 0; k < q.size() / 4; ++k) {
        const float* r = &q[k * 4];
        const float n = r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3];
        CHECK(n > 0.999f && n < 1.001f);
        if (k < rows * 59) continue;
        // settled: every output row stays within ~50 degrees of the parent-relative rest rotation (sign-agnostic)
        const double* rr = &rest[static_cast<size_t>(rt.SampleMap()[rt.OutputBones()[k - rows * 59].bone]) * 4];
        const double dot = r[0] * rr[0] + r[1] * rr[1] + r[2] * rr[2] + r[3] * rr[3];
        if (std::fabs(dot) <= 0.9) std::printf("  row %zu %s dot %.4f\n", k - rows * 59, ch.rig.sk.names[static_cast<size_t>(rt.SampleMap()[rt.OutputBones()[k - rows * 59].bone])].c_str(), dot);
        CHECK(std::fabs(dot) > 0.9);
    }
}

TEST(two_runtimes_give_bit_identical_output) {
    const Character ch = make_character();
    MiyuraHost::RigRuntime a, b;
    CHECK(a.Build(make_input(ch.rig.sk)).Ok());
    CHECK(b.Build(make_input(ch.rig.sk)).Ok());
    const std::vector<float> qa = run(a, ch.rig.sk, 40, 0.8);
    const std::vector<float> qb = run(b, ch.rig.sk, 40, 0.8);
    CHECK(!qa.empty() && bit_equal(qa, qb));
}

// The editor and packaged games run animation threads with FTZ / DAZ on (seen in UE 5.8.4). The library refuses to compute there, so
// every call sets the default mode and hands the caller's back.
TEST(feel_sliders_match_the_blender_panel) {
    namespace mh = MiyuraHost;
    // values of hosts/blender/miyura_blender/tiers.py: slider -> stiffness (zeta 1), damping at 10 /s, gravity, inertia
    const double table[4][5] = {{0.0, 34.9066, 10.0, 1.0, 0.5}, {0.25, 21.7235, 12.5, 0.85, 0.625}, {0.5, 13.5193, 15.0, 0.7, 0.75}, {1.0, 5.236, 20.0, 0.4, 1.0}};
    for (const double* r : table) {
        mh::FeelFields f;
        f.stiffness = 10.0;
        f.damping = 20.0;
        mh::SetFeelSoft(f, r[0]);
        CHECK(std::fabs(f.stiffness - r[1]) < 1e-4 && std::fabs(f.damping - 2.0 * r[1]) < 2e-4);
        f.stiffness = 10.0;
        mh::SetFeelSettle(f, r[0]);
        CHECK(std::fabs(f.damping - r[2]) < 1e-4);
        mh::SetFeelFloat(f, r[0]);
        CHECK(std::fabs(f.gravity - r[3]) < 1e-9 && std::fabs(f.inertia - r[4]) < 1e-9);
        for (int k = 0; k < 3; ++k) {
            mh::SetFeelSwing(f, k);
            mh::SetFeelSoft(f, r[0]);
            mh::SetFeelSettle(f, 1.0 - r[0]);
            const mh::FeelSliders s = mh::SlidersOf(f);
            CHECK(std::fabs(s.soft - r[0]) < 1e-4 && std::fabs(s.settle - (1.0 - r[0])) < 1e-4 && std::fabs(s.floaty - r[0]) < 1e-4 && s.swing == k);
            CHECK(!s.customSoft && !s.customSettle && !s.customFloat && !s.customSwing);
        }
    }
    // the shipped long_hair: 0.1975 / 0.8 / 0.75 / medium, its inertia 0.6 is off the Float slider
    mh::FeelFields h;
    h.stiffness = 24.0; h.damping = 43.2; h.gravity = 0.55; h.inertia = 0.6; h.cone = 0.7; h.softness = 0.6;
    const mh::FeelSliders s = mh::SlidersOf(h);
    CHECK(std::fabs(s.soft - 0.1975) < 1e-4 && std::fabs(s.settle - 0.8) < 1e-9 && std::fabs(s.floaty - 0.75) < 1e-9 && s.swing == 1);
    CHECK(!s.customSoft && !s.customSettle && s.customFloat && !s.customSwing);
    // back to the shipped preset, one slider at a time
    mh::FeelFields m = h;
    mh::SetFeelSoft(m, 0.9);
    mh::SetFeelSettle(m, 0.2);
    mh::SetFeelFloat(m, 0.1);
    mh::SetFeelSwing(m, 2);
    for (int k = 0; k < 4; ++k) CHECK(!mh::SameFeel(m, h, k) && mh::SameFeel(h, h, k));
    mh::CopyFeel(m, h, 0);
    CHECK(m.stiffness == h.stiffness && std::fabs(mh::SlidersOf(m).settle - 0.2) < 1e-4 && mh::SameFeel(m, h, 0) && !mh::SameFeel(m, h, 1));
    for (int k = 1; k < 4; ++k) mh::CopyFeel(m, h, k);
    CHECK(m.stiffness == h.stiffness && std::fabs(m.damping - h.damping) < 1e-9 && m.gravity == h.gravity && m.inertia == h.inertia && m.cone == h.cone &&
          m.softness == h.softness);
    h.cone = -1.0;  // not a single number in the document
    CHECK(mh::SlidersOf(h).customSwing);
}

TEST(flushed_denormals_on_the_calling_thread_change_nothing) {
    const Character ch = make_character();
    MiyuraHost::RigRuntime a, b;
    CHECK(a.Build(make_input(ch.rig.sk)).Ok());
    const std::vector<float> qa = run(a, ch.rig.sk, 40, 0.8);
    const unsigned int saved = _mm_getcsr(), flushed = saved | (1u << 15) | (1u << 6);  // FTZ | DAZ
    _mm_setcsr(flushed);
    const bool built = b.Build(make_input(ch.rig.sk)).Ok();
    const unsigned int after_build = _mm_getcsr();
    const std::vector<float> qb = run(b, ch.rig.sk, 40, 0.8);
    const bool warm = b.Warmup(4u).Ok(), ground = b.SetGround(true, 0.0, 1.0).Ok();
    std::vector<uint8_t> state;
    const bool kept = b.SaveState(state).Ok() && b.LoadState(state).Ok();
    std::string doc;
    const bool exported = b.ExportAsset(doc).Ok();
    const unsigned int after = _mm_getcsr();
    _mm_setcsr(saved);
    CHECK(built && warm && ground && kept && exported);
    CHECK(!qa.empty() && bit_equal(qa, qb));
    const unsigned int mode = (1u << 15) | (1u << 6) | (3u << 13);
    CHECK((after_build & mode) == (flushed & mode) && (after & mode) == (flushed & mode));
}

TEST(wind_in_unreal_axes_moves_the_hair_and_flips_with_the_sign) {
    const Character ch = make_character(false);
    MiyuraHost::RigRuntime a, b, c;
    CHECK(a.Build(make_input(ch.rig.sk)).Ok());
    CHECK(b.Build(make_input(ch.rig.sk)).Ok());
    CHECK(c.Build(make_input(ch.rig.sk)).Ok());
    const float plusY[3] = {0.0f, 8.0f, 0.0f}, minusY[3] = {0.0f, -8.0f, 0.0f};
    const std::vector<float> still = run(a, ch.rig.sk, 90);
    const std::vector<float> qp = run(b, ch.rig.sk, 90, 0.0, plusY);
    const std::vector<float> qm = run(c, ch.rig.sk, 90, 0.0, minusY);
    CHECK(!bit_equal(qp, still) && !bit_equal(qm, still) && !bit_equal(qp, qm));
    // End to end: a wind along +Y of the Unreal world carries the right (+Y) hanging tip outward, toward +Y; a wind along -Y does the same for the
    // left tip toward -Y. The tips are rebuilt from the output rotations by plain forward kinematics in the host frame, so a wrong handedness /
    // unit conversion would flip or shrink the displacement. (The inward directions would run into the head collider, so they are not measured.)
    const int tipR = bone_index(ch.rig.sk, "twintail_R_06"), tipL = bone_index(ch.rig.sk, "twintail_L_06");
    CHECK(tipR >= 0 && tipL >= 0);
    const auto y_of = [&](MiyuraHost::RigRuntime& rt, const std::vector<float>& q, int bone) {
        return head_after(ch.rig.sk, rt, q, 89)[static_cast<size_t>(bone) * 3 + 1];
    };
    const double rStill = y_of(a, still, tipR), rPlus = y_of(b, qp, tipR);
    const double lStill = y_of(a, still, tipL), lMinus = y_of(c, qm, tipL);
    CHECK(std::fabs(rStill - 14.0) < 1e-3 && std::fabs(lStill + 14.0) < 1e-3);  // the rest pose reproduces exactly
    // 8 m/s is 3.2 m/s^2 on hair: a lock 15 cm long, of a material that bends over 16 cm, gives 3.9 mm
    CHECK(rPlus > rStill + 0.2);
    CHECK(lMinus < lStill - 0.2);
}

TEST(workflow_controls_reach_the_session) {
    const Character ch = make_character(false);
    auto build = [&](const MiyuraHost::SessionSettings& s, MiyuraHost::RigRuntime& rt) {
        MiyuraHost::BuildInput in = make_input(ch.rig.sk);
        in.session = s;
        return rt.Build(in);
    };
    // root linear inertia: with the character running along X the hair lags at 1 and follows rigidly at 0
    MiyuraHost::SessionSettings full, rigid;
    rigid.rootLinearInertiaScale = 0.0f;
    MiyuraHost::RigRuntime a, b;
    CHECK(build(full, a).Ok() && build(rigid, b).Ok());
    CHECK(!bit_equal(run(a, ch.rig.sk, 40, 1.5), run(b, ch.rig.sk, 40, 1.5)));
    // root angular inertia is accepted and changes nothing for pure translation... but must be a legal value
    MiyuraHost::SessionSettings ang;
    ang.rootAngularInertiaScale = 0.0f;
    MiyuraHost::RigRuntime c;
    CHECK(build(ang, c).Ok());
    // warm-up: hair that starts inside the arm is pushed out during the silent steps, so the first reset frame already differs
    const Character stuck = make_character(false, true);
    MiyuraHost::SessionSettings warm;
    warm.warmupSteps = 60;
    auto build_stuck = [&](const MiyuraHost::SessionSettings& s, MiyuraHost::RigRuntime& rt) {
        MiyuraHost::BuildInput in = make_input(stuck.rig.sk);
        in.session = s;
        return rt.Build(in);
    };
    MiyuraHost::RigRuntime d, e;
    CHECK(build_stuck(full, d).Ok() && build_stuck(warm, e).Ok());
    CHECK(!bit_equal(run(d, stuck.rig.sk, 1), run(e, stuck.rig.sk, 1)));
    // out-of-range values are refused by the library, not silently clamped
    MiyuraHost::SessionSettings bad;
    bad.maxDtClamp = -1.0f;
    MiyuraHost::RigRuntime f;
    CHECK(!build(bad, f).Ok());
    // time policies
    for (uint32_t policy : {MiyuraHost::kTimeFixed60, MiyuraHost::kTimeSubstepFixed, MiyuraHost::kTimeVariableDtClamped}) {
        MiyuraHost::SessionSettings s;
        s.timePolicy = policy;
        MiyuraHost::RigRuntime g;
        CHECK(build(s, g).Ok());
        CHECK(!run(g, ch.rig.sk, 5).empty());
    }
}

TEST(max_dt_clamp_drops_the_excess_and_reset_restores_the_start_state) {
    const Character ch = make_character(false);
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.session.maxDtClamp = 0.05f;
    MiyuraHost::RigRuntime a, b;
    CHECK(a.Build(in).Ok() && b.Build(in).Ok());
    // a hitch of 3 s is clamped to the limit: the result equals a 0.05 s step
    auto two_frames = [&](MiyuraHost::RigRuntime& rt, float dt) {
        std::vector<float> out;
        for (int f = 0; f < 2; ++f) {
            double* m = rt.InMatrices();
            for (size_t i = 0; i < rt.SampleMap().size(); ++i)
                std::memcpy(m + i * 16, &ch.rig.sk.restMatrices[i * 16], sizeof(double) * 16);
            MiyuraHost::FrameParams p;
            p.frameIndex = f;
            p.reset = f == 0;
            p.dtSeconds = f == 0 ? 1.0f / 60.0f : dt;
            CHECK(rt.Step(p).Ok());
            out.assign(rt.OutQuats(), rt.OutQuats() + rt.OutputBones().size() * 4);
        }
        return out;
    };
    CHECK(bit_equal(two_frames(a, 3.0f), two_frames(b, 0.05f)));

    // reset frame after a long run returns exactly the state of the very first reset frame
    MiyuraHost::RigRuntime c;
    CHECK(c.Build(make_input(ch.rig.sk)).Ok());
    const std::vector<float> first = run(c, ch.rig.sk, 1);
    run(c, ch.rig.sk, 50, 2.0);
    const std::vector<float> again = run(c, ch.rig.sk, 1);  // frame 0 of this call is a reset frame
    CHECK(!first.empty() && bit_equal(first, again));
}

TEST(inertia_override_and_pause_flags_are_applied_per_frame) {
    const Character ch = make_character(false);
    MiyuraHost::RigRuntime a, b;
    CHECK(a.Build(make_input(ch.rig.sk)).Ok() && b.Build(make_input(ch.rig.sk)).Ok());
    auto move = [&](MiyuraHost::RigRuntime& rt, float override_, bool pause) {
        std::vector<float> last;
        for (int f = 0; f < 30; ++f) {
            double* m = rt.InMatrices();
            for (size_t i = 0; i < rt.SampleMap().size(); ++i) {
                std::memcpy(m + i * 16, &ch.rig.sk.restMatrices[i * 16], sizeof(double) * 16);
                m[i * 16 + 12] += 0.1 * f * f;  // speeding up: at constant speed the hair hangs the same whatever the inertia
            }
            MiyuraHost::FrameParams p;
            p.frameIndex = f;
            p.reset = f == 0;
            p.linearInertiaOverride = override_;
            p.pause = pause && f > 10;
            CHECK(rt.Step(p).Ok());
            last.assign(rt.OutQuats(), rt.OutQuats() + rt.OutputBones().size() * 4);
        }
        return last;
    };
    CHECK(!bit_equal(move(a, -1.0f, false), move(b, 0.0f, false)));
    MiyuraHost::RigRuntime c, d;
    CHECK(c.Build(make_input(ch.rig.sk)).Ok() && d.Build(make_input(ch.rig.sk)).Ok());
    CHECK(!bit_equal(move(c, -1.0f, false), move(d, -1.0f, true)));
}

TEST(schema_v1_documents_are_refused_with_the_library_message) {
    const Character ch = make_character(false);
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.presetsJson = "{\"schema_version\": 1, \"presets\": []}";
    MiyuraHost::RigRuntime rt;
    const MiyuraHost::Failure f = rt.Build(in);
    CHECK(!f.Ok());
    CHECK_EQ(f.status, MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    CHECK(f.message.find(MIYURA_RIG_SCHEMA_V1_MESSAGE) != std::string::npos);
    CHECK(!rt.Valid());

    in = make_input(ch.rig.sk);
    in.assetText = "{\"schema\": \"miyura.asset/1\", \"bones\": []}";
    in.assetBones = {"hips"};
    const MiyuraHost::Failure g = rt.Build(in);
    CHECK_EQ(g.status, MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
}

TEST(fabric_tier_documents_and_chain_overrides_are_honoured) {
    const Character ch = make_character();
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.chainOverrides.push_back({"twintail_R_00", "short_hair", 0});
    MiyuraHost::RigRuntime rt;
    MiyuraHost::BuildReport rep;
    CHECK(rt.Build(in, &rep).Ok());
    bool found = false;
    for (const MiyuraHost::ChainSummary& c : rep.chainList)
        if (c.root == "twintail_R_00") found = true;
    CHECK(found);
    in.chainOverrides.push_back({"twintail_L_00", "no_such_preset", -1});
    CHECK(!rt.Build(in).Ok());
    // manual roots / removed roots / ground
    in = make_input(ch.rig.sk);
    in.manualRemoveRoots = {"twintail_L_00"};
    in.ground = true;
    in.groundHeight = 0.0;
    MiyuraHost::BuildReport rep2;
    CHECK(rt.Build(in, &rep2).Ok());
    CHECK(rep2.chains < rep.chains || rep2.chainNodes < rep.chainNodes);
    // a removed root stays removed when a chain override also names a preset for it
    in.chainOverrides.push_back({"twintail_L_00", "short_hair", -1});
    MiyuraHost::BuildReport rep3;
    CHECK(rt.Build(in, &rep3).Ok());
    CHECK_EQ(rep3.chains, rep2.chains);
    CHECK_EQ(rep3.chainNodes, rep2.chainNodes);
}

TEST(asset_mode_maps_document_bones_to_the_host_skeleton) {
    const Character ch = make_character(false);
    // compact v2 document (Unreal convention): the hair columns only, skeleton pruned to hips, head and the chains
    std::string doc =
        "{\"schema\": \"miyura.asset/2\", \"name\": \"ue\", "
        "\"host_convention\": {\"matrix_order\": \"column_major\", \"element_type\": \"float64\", \"quat_order\": \"xyzw\", "
        "\"bone_axis\": \"+x\", \"output_rotation_ref\": \"parent_pose\", \"axis_map\": [1,0,0,0,-1,0,0,0,1], \"unit_scale\": 0.01},\n"
        "\"world_up\": [0, 0, 1],\n\"chains\": [\n";
    doc += "{\"root_bone\": \"twintail_R_00\", \"preset\": \"long_hair\"},\n{\"root_bone\": \"twintail_L_00\", \"preset\": \"long_hair\"}\n],\n\"bones\": [\n";
    std::vector<std::string> names;
    std::vector<int> keep;
    for (size_t i = 0; i < ch.rig.sk.Count(); ++i) {
        const std::string& n = ch.rig.sk.names[i];
        if (n == "hips" || n == "head" || n.rfind("twintail_", 0) == 0) keep.push_back(static_cast<int>(i));
    }
    // asset order differs from the host order: put the L column first
    std::vector<int> order;
    for (int i : keep) if (ch.rig.sk.names[static_cast<size_t>(i)].rfind("twintail_L", 0) == 0) order.push_back(i);
    for (int i : keep) if (ch.rig.sk.names[static_cast<size_t>(i)].rfind("twintail_L", 0) != 0) order.push_back(i);
    // parents must precede children in the document: hips, head first
    std::vector<int> docOrder;
    for (int i : keep) if (ch.rig.sk.names[static_cast<size_t>(i)] == "hips" || ch.rig.sk.names[static_cast<size_t>(i)] == "head") docOrder.push_back(i);
    for (int i : order) if (ch.rig.sk.names[static_cast<size_t>(i)] != "hips" && ch.rig.sk.names[static_cast<size_t>(i)] != "head") docOrder.push_back(i);
    for (size_t k = 0; k < docOrder.size(); ++k) {
        const size_t i = static_cast<size_t>(docOrder[k]);
        const int32_t p = ch.rig.sk.parents[i];
        // the parent of "head" in the host is "neck": the pruned document hangs it under hips
        std::string parent = "null";
        if (ch.rig.sk.names[i] == "head") parent = "\"hips\"";
        else if (p >= 0) parent = "\"" + ch.rig.sk.names[static_cast<size_t>(p)] + "\"";
        char line[512];
        std::snprintf(line, sizeof line, "{\"name\": \"%s\", \"parent\": %s, \"head\": [%g, %g, %g], \"tail\": [%g, %g, %g]}%s\n",
                      ch.rig.sk.names[i].c_str(), parent.c_str(), ch.rig.sk.heads[i * 3], ch.rig.sk.heads[i * 3 + 1], ch.rig.sk.heads[i * 3 + 2],
                      ch.rig.sk.tails[i * 3], ch.rig.sk.tails[i * 3 + 1], ch.rig.sk.tails[i * 3 + 2], k + 1 < docOrder.size() ? "," : "");
        doc += line;
        names.push_back(ch.rig.sk.names[i]);
    }
    doc += "]}\n";

    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.assetText = doc;
    in.assetBones = names;
    MiyuraHost::RigRuntime rt;
    MiyuraHost::BuildReport rep;
    const MiyuraHost::Failure f = rt.Build(in, &rep);
    CHECK(f.Ok());
    if (!f.Ok()) {
        std::printf("  asset build: %s\n", f.Describe().c_str());
        return;
    }
    CHECK(rep.assetMode);
    CHECK_EQ(rt.SampleMap().size(), names.size());
    for (size_t i = 0; i < names.size(); ++i) CHECK(ch.rig.sk.names[static_cast<size_t>(rt.SampleMap()[i])] == names[i]);
    CHECK(rep.chains == 2u);
    const std::vector<float> q = run(rt, ch.rig.sk, 30);
    CHECK(!q.empty());
    for (size_t k = 0; k < q.size() / 4; ++k) {
        const float* r = &q[k * 4];
        const float n = r[0] * r[0] + r[1] * r[1] + r[2] * r[2] + r[3] * r[3];
        CHECK(n > 0.999f && n < 1.001f);
    }

    // a document bone the skeleton does not have is reported by name
    MiyuraHost::BuildInput bad = in;
    bad.assetBones.back() = "no_such_bone";
    const MiyuraHost::Failure g = rt.Build(bad);
    CHECK(!g.Ok());
    CHECK_EQ(g.code, MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND);
    CHECK(g.message.find("no_such_bone") != std::string::npos);
    CHECK(!rt.Valid());
    // and an empty bone list is refused too
    bad = in;
    bad.assetBones.clear();
    CHECK_EQ(rt.Build(bad).code, MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND);
}

TEST(ground_holds_the_skirt_up) {
    // The lowest skirt bones the solver places hang at 65 cm, the end bones below them, which only follow their parent, at 56. A
    // ground at 70 cm holds every placed bone on the plane; an end bone may still point below it, the cloth folds there.
    const Character ch = make_character();
    struct Low {
        double placed = 1e9, ends = 1e9;
    };
    auto lowest = [&](MiyuraHost::RigRuntime& rt, const std::vector<float>& rows) {
        const std::vector<double> pos = head_after(ch.rig.sk, rt, rows, 39, true);
        const std::vector<int32_t> host = rt.OutputHostBones();
        Low low;
        for (size_t b = 0; b < ch.rig.sk.Count(); ++b) {
            if (ch.rig.sk.names[b].rfind("skirt_", 0) != 0) continue;
            const auto row = std::find(host.begin(), host.end(), static_cast<int32_t>(b));
            double& m = row != host.end() && rt.IsSheetRow(static_cast<int32_t>(row - host.begin())) ? low.placed : low.ends;
            m = std::min(m, pos[b * 3 + 2]);
        }
        return low;
    };
    MiyuraHost::RigRuntime free_rt;
    CHECK(free_rt.Build(make_input(ch.rig.sk)).Ok());
    const Low free_low = lowest(free_rt, run(free_rt, ch.rig.sk, 40));
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.ground = true;
    in.groundHeight = 70.0;
    in.groundMargin = 1.2;
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(in).Ok());
    const Low low = lowest(rt, run(rt, ch.rig.sk, 40));
    std::printf("  lowest skirt bone at frame 39, placed / end: free %.2f / %.2f cm, ground at 70 cm -> %.2f / %.2f cm\n", free_low.placed,
                free_low.ends, low.placed, low.ends);
    CHECK(free_low.placed < 66.0 && free_low.ends < 60.0);
    CHECK(low.placed > 70.0 + 1.2 + 0.8 - 0.05);  // the ground margin plus the cloth thickness of the skirt preset
    CHECK(low.ends > 60.0);                       // 63.3
}

TEST(asset_v3_export_and_reload_are_bit_identical) {
    const Character ch = make_character();
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    MiyuraHost::RigRuntime rt;
    MiyuraHost::BuildReport rep;
    CHECK(rt.Build(in, &rep).Ok());
    // session identity: profile 3, reference mode, the three digests
    CHECK_EQ(rep.profileVersion, 3u);
    CHECK_EQ(rep.runMode, 0u);
    for (const std::string& d : rep.digests) CHECK_EQ(d.size(), static_cast<size_t>(64));
    CHECK(MiyuraHost::ReportLines(rep)[1].rfind("identity profile=3 run_mode=0 extensions=", 0) == 0);
    const std::vector<float> ref = run(rt, ch.rig.sk, 40, 0.8);
    CHECK(!ref.empty());
    const uint32_t forms[3] = {0u, MIYURA_RIG_ASSET_EXPORT_FULL, MIYURA_RIG_ASSET_EXPORT_HEX_F32};
    std::string compact;
    for (uint32_t flags : forms) {
        std::string text;
        const MiyuraHost::Failure ef = rt.ExportAsset(text, flags);
        CHECK(ef.Ok());
        if (!ef.Ok()) {
            std::printf("  export %u: %s\n", flags, ef.Describe().c_str());
            continue;
        }
        CHECK(text.find("\"miyura.asset/3\"") != std::string::npos);
        CHECK_EQ(MiyuraHost::AssetSchemaVersion(text), 3u);
        CHECK((text.find("\"model\"") != std::string::npos) == (flags == MIYURA_RIG_ASSET_EXPORT_FULL));
        if (flags == 0u) compact = text;
        MiyuraHost::BuildInput ai = make_input(ch.rig.sk);
        ai.assetText = text;  // v3 needs no bone list: the rig binds by name
        MiyuraHost::RigRuntime ra;
        MiyuraHost::BuildReport ar;
        const MiyuraHost::Failure lf = ra.Build(ai, &ar);
        CHECK(lf.Ok());
        if (!lf.Ok()) {
            std::printf("  load %u: %s\n", flags, lf.Describe().c_str());
            continue;
        }
        CHECK(ar.assetMode);
        CHECK_EQ(ar.assetSchema, 3u);
        CHECK_EQ(ar.assetForm, flags == MIYURA_RIG_ASSET_EXPORT_FULL ? 1u : 0u);
        CHECK_EQ(ar.restWarnCount, 0u);
        for (int k = 0; k < 3; ++k) CHECK(ar.digests[k] == rep.digests[k]);
        CHECK(ar.extensions == rep.extensions);
        CHECK(bit_equal(run(ra, ch.rig.sk, 40, 0.8), ref));
        // a compact load is an editable pipeline build: it exports the same text again
        std::string again;
        if (flags == 0u) {
            CHECK(ra.ExportAsset(again).Ok());
            CHECK(again == compact);
        }
    }
    // the full form runs its stored model: it can be exported in full form only
    std::string full, dummy;
    CHECK(rt.ExportAsset(full, MIYURA_RIG_ASSET_EXPORT_FULL).Ok());
    MiyuraHost::BuildInput fi = make_input(ch.rig.sk);
    fi.assetText = full;
    MiyuraHost::RigRuntime rf;
    CHECK(rf.Build(fi).Ok());
    CHECK_EQ(rf.ExportAsset(dummy).status, MIYURA_RIG_ERR_WRONG_STATE);
    // a skeleton without one of the recipe's bones is refused by name
    Character other = make_character();
    for (std::string& n : other.rig.sk.names)
        if (n == "head") n = "renamed_head";
    MiyuraHost::BuildInput bi = make_input(other.rig.sk);
    bi.assetText = compact;
    MiyuraHost::RigRuntime rb;
    const MiyuraHost::Failure bf = rb.Build(bi);
    CHECK_EQ(bf.code, MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND);
    CHECK(!rb.Valid());
    // nothing built: export refuses
    MiyuraHost::RigRuntime empty;
    CHECK(!empty.ExportAsset(dummy).Ok());
}

TEST(r4_declarations_reach_the_build) {
    const Character ch = make_character();
    MiyuraHost::RigRuntime base;
    MiyuraHost::BuildReport br;
    CHECK(base.Build(make_input(ch.rig.sk), &br).Ok());
    const std::vector<MiyuraRigDiagCollider> baseCols = base.DiagColliders();
    CHECK(!br.extensions.empty());  // X2 / X5 default on for new projects

    // extension modes off: no extension in the session
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    for (const MiyuraHost::ExtensionDescriptor& d : MiyuraHost::LibraryExtensions()) in.extensionModes.push_back({d.id, MIYURA_RIG_EXT_MODE_OFF});
    MiyuraHost::RigRuntime off;
    MiyuraHost::BuildReport orep;
    CHECK(off.Build(in, &orep).Ok());
    CHECK(orep.extensions.empty());
    CHECK(MiyuraHost::ReportLines(orep)[1].find("extensions=none") != std::string::npos);

    // nominal frame interval is a build input (X5 fade frames are topology): another T digest
    in = make_input(ch.rig.sk);
    in.nominalFrameDt = 1.0f / 60.0f;
    MiyuraHost::RigRuntime dt;
    MiyuraHost::BuildReport drep;
    CHECK(dt.Build(in, &drep).Ok());
    CHECK(drep.digests[0] != br.digests[0]);

    // native colliders: a sphere on the head, a world floor plane; a missing bone is listed, not an error
    in = make_input(ch.rig.sk);
    MiyuraHost::ColliderSpec sphere;
    sphere.bone = "head";
    sphere.kind = MiyuraHost::kColliderSphere;
    sphere.radii[0] = 9.0;
    MiyuraHost::ColliderSpec plane;
    plane.kind = MiyuraHost::kColliderPlane;
    plane.p0[2] = 1.0;
    plane.p1[2] = 1.0;
    MiyuraHost::ColliderSpec lost = sphere;
    lost.bone = "no_such_bone";
    in.colliders = {sphere, plane, lost};
    MiyuraHost::RigRuntime nat;
    MiyuraHost::BuildReport nrep;
    const MiyuraHost::Failure nf = nat.Build(in, &nrep);
    CHECK(nf.Ok());
    if (!nf.Ok()) std::printf("  native colliders: %s\n", nf.Describe().c_str());
    uint32_t host = 0, world = 0;
    for (const MiyuraRigDiagCollider& c : nat.DiagColliders()) {
        host += c.source_kind == MIYURA_RIG_COLLIDER_SOURCE_HOST ? 1u : 0u;
        world += c.source_kind == MIYURA_RIG_COLLIDER_SOURCE_WORLD ? 1u : 0u;
    }
    CHECK_EQ(host, 1u);
    CHECK_EQ(world, 1u);
    CHECK(nrep.ignored.size() == 1u && nrep.ignored[0] == "collider bone no_such_bone");
    CHECK(MiyuraHost::ReportLines(nrep).back() == "ignored collider bone no_such_bone");

    // collider override: disable one fitted collider, read it back
    if (!baseCols.empty()) {
        const MiyuraRigDiagCollider& c0 = baseCols[0];
        in = make_input(ch.rig.sk);
        MiyuraHost::ColliderOverrideSpec o;
        o.boneA = ch.rig.sk.names[static_cast<size_t>(c0.bone_a)];
        o.boneB = c0.bone_b >= 0 ? ch.rig.sk.names[static_cast<size_t>(c0.bone_b)] : std::string();
        o.zoneMask = c0.zone_layer_mask;
        o.flags = MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE;
        in.colliderOverrides = {o};
        MiyuraHost::RigRuntime ov;
        CHECK(ov.Build(in).Ok());
        CHECK_EQ(ov.DiagColliders().size() + 1u, baseCols.size());
        const std::vector<MiyuraRigColliderOverride> back = ov.ColliderOverrides();
        CHECK(back.size() == 1u && (back[0].flags & MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE));
    }

    // chain filter, reference bone and an X2 declaration by root name
    in = make_input(ch.rig.sk);
    in.chainFilters = {{"twintail_R_00", MIYURA_RIG_CHAIN_FILTER_LAYER_MASK, 1u, 0u}, {"gone_root", 0u, 0u, 0u}};
    in.x2Links = {{"twintail_R_00", "twintail_L_00", 1u, 2u, 1.0f, 1.1f}};
    MiyuraHost::RigRuntime dec;
    MiyuraHost::BuildReport dr;
    const MiyuraHost::Failure df = dec.Build(in, &dr);
    if (!df.Ok()) std::printf("  declarations: %s\n", df.Describe().c_str());
    CHECK(df.Ok());
    CHECK(dr.ignored.size() == 1u && dr.ignored[0] == "chain filter gone_root");
    bool filtered = false;
    for (const MiyuraRigChainBuildInfo& bi : dec.ChainBuildInfos())
        if (dec.ChainRoot(bi.chain) == "twintail_R_00") filtered = bi.effective_layer_mask == 1u;
    CHECK(filtered);
    bool declared = false;
    for (const MiyuraRigX2EffectiveLink& l : dec.X2EffectiveLinks())
        declared |= l.source == MIYURA_RIG_X2_SOURCE_DECLARED && dec.ChainRoot(l.link.chain_a).rfind("twintail_", 0) == 0;
    CHECK(declared);
    const std::vector<std::string> status = dec.ChainStatusLines();
    CHECK(!status.empty());
    bool skirt = false, hair = false;
    for (const std::string& l : status) {
        skirt |= l.find("root=skirt_0_00 requested=skirt/closed_ring") != std::string::npos;
        hair |= l.find("root=twintail_R_00 requested=") != std::string::npos && l.find("zones=0x1 ") != std::string::npos;
    }
    if (!skirt || !hair) for (const std::string& l : status) std::printf("  %s\n", l.c_str());
    CHECK(skirt);
    CHECK(hair);
    const std::string rep = dec.BuildReportJson();
    CHECK(rep.rfind("{\"format\":\"miyura.report/1\"", 0) == 0);
    CHECK(rep.find("\"x2_links\"") != std::string::npos);
    // a reference bone needs a preset with x5.blend_weight > 0: refused, with the preset field in the message
    MiyuraHost::BuildInput rin = make_input(ch.rig.sk);
    rin.referenceBones = {{"twintail_L_00", "head"}, {"gone_root", "head"}};
    MiyuraHost::RigRuntime rr;
    const MiyuraHost::Failure rf = rr.Build(rin);
    CHECK(!rf.Ok());
    CHECK(rf.message.find("blend_weight") != std::string::npos);
    if (rf.message.find("blend_weight") == std::string::npos) std::printf("  reference refusal: %s\n", rf.Describe().c_str());
    // suggestions: reference bones as host bones
    const std::vector<int32_t> refs = dec.SuggestedReferenceBones();
    CHECK(!refs.empty());
    bool head = false;
    for (int32_t b : refs) head |= b == ch.head;
    CHECK(head);
}

TEST(hot_update_warmup_state_and_stats) {
    const Character ch = make_character();
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    MiyuraHost::RigRuntime a, b;
    CHECK(a.Build(in).Ok());
    CHECK(b.Build(in).Ok());
    const std::vector<float> qa = run(a, ch.rig.sk, 20, 0.5);
    // hot update: a stiffer long_hair preset, same session
    const std::vector<float> qb0 = run(b, ch.rig.sk, 20, 0.5);
    CHECK(bit_equal(qa, qb0));
    std::string doc = in.presetsJson;
    // every "stiffness_rate" of the document doubled is a parameter-only change
    size_t pos = 0;
    int changed = 0;
    while ((pos = doc.find("\"stiffness_rate\":", pos)) != std::string::npos) {
        pos += std::strlen("\"stiffness_rate\":");
        while (doc[pos] == ' ') ++pos;
        size_t end = pos;
        while (end < doc.size() && (std::isdigit(static_cast<unsigned char>(doc[end])) || doc[end] == '.')) ++end;
        const double v = std::atof(doc.substr(pos, end - pos).c_str());
        const std::string nv = std::to_string(v * 2.0);
        doc.replace(pos, end - pos, nv);
        pos += nv.size();
        ++changed;
    }
    CHECK(changed > 0);
    const MiyuraHost::Failure uf = b.UpdatePresets(doc);
    if (!uf.Ok()) std::printf("  update: %s\n", uf.Describe().c_str());
    CHECK(uf.Ok());
    CHECK(b.Valid());
    const std::vector<float> qa2 = run(a, ch.rig.sk, 20, 0.5), qb2 = run(b, ch.rig.sk, 20, 0.5);
    CHECK(!bit_equal(qa2, qb2));

    // stats of the last step; residuals only when the step asks for them
    MiyuraHost::FrameStatsRecord fs;
    CHECK(a.ReadFrameStats(0u, -1, fs));
    CHECK(fs.total_steps_completed > 0u);
    CHECK_EQ(fs.residual_mask, 0u);
    {
        // residual diagnostics do not change the simulation
        MiyuraHost::RigRuntime r1, r2;
        CHECK(r1.Build(in).Ok());
        CHECK(r2.Build(in).Ok());
        std::vector<float> o1, o2;
        for (int f = 0; f < 30; ++f) {
            for (MiyuraHost::RigRuntime* rt : {&r1, &r2}) {
                double* m = rt->InMatrices();
                for (size_t i = 0; i < rt->SampleMap().size(); ++i) {
                    std::memcpy(m + i * 16, &ch.rig.sk.restMatrices[static_cast<size_t>(rt->SampleMap()[i]) * 16], sizeof(double) * 16);
                    m[i * 16 + 12] += 0.5 * f;
                }
                MiyuraHost::FrameParams p;
                p.frameIndex = f;
                p.diagResiduals = rt == &r2 && f >= 10;
                CHECK(rt->Step(p).Ok());
                std::vector<float>& o = rt == &r1 ? o1 : o2;
                o.insert(o.end(), rt->OutQuats(), rt->OutQuats() + rt->OutputBones().size() * 4);
            }
        }
        MiyuraHost::FrameStatsRecord s2;
        CHECK(r2.ReadFrameStats(0u, -1, s2));
        CHECK(s2.residual_mask != 0u);
        CHECK(bit_equal(o1, o2));
    }
    MiyuraHost::ExtensionStatsRecord es;
    CHECK(a.ReadExtensionStats(5u, -1, es));  // X5 runs by default
    {
        // an update without a substep clears the per-call counters: the diagnostics keep the last step's
        MiyuraHost::RigRuntime r;
        CHECK(r.Build(in).Ok());
        MiyuraHost::FrameStatsRecord s;
        auto update = [&](int f, float dt, bool reset) {
            double* m = r.InMatrices();
            for (size_t i = 0; i < r.SampleMap().size(); ++i)
                std::memcpy(m + i * 16, &ch.rig.sk.restMatrices[static_cast<size_t>(r.SampleMap()[i]) * 16], sizeof(double) * 16);
            MiyuraHost::FrameParams p;
            p.frameIndex = f;
            p.dtSeconds = dt;
            p.reset = reset;
            p.diagResiduals = true;
            CHECK(r.Step(p).Ok());
            CHECK(r.ReadFrameStats(0u, -1, s));
        };
        update(0, 1.0f / 60.0f, true);
        CHECK(MiyuraHost::TakesFrameStats(s, true, true));   // a reset clears
        for (int f = 1; f < 10; ++f) update(f, 1.0f / 60.0f, false);
        CHECK(s.residual_mask != 0u);
        CHECK(MiyuraHost::TakesFrameStats(s, false, true));
        update(10, 0.0f, false);
        CHECK_EQ(s.residual_mask, 0u);
        CHECK(!MiyuraHost::TakesFrameStats(s, false, true));
        CHECK(MiyuraHost::TakesFrameStats(s, false, false));  // nothing to keep yet
        update(11, 1.0f / 240.0f, false);                     // shorter than the fixed step
        CHECK_EQ(s.substeps_executed, 0u);
        CHECK(!MiyuraHost::TakesFrameStats(s, false, true));
    }
    // node positions of a hair chain (host units)
    float xyz[3 * 16];
    uint32_t nodes = 0;
    for (uint32_t c = 0; c < 64 && nodes == 0; ++c)
        if (a.ChainRoot(c) == "twintail_R_00") nodes = a.ChainNodes(c, xyz, 16);
    CHECK(nodes >= 2u);
    CHECK(xyz[2] > 150.0f && xyz[2] < 180.0f);

    // state snapshot: save, run on, restore, run again: the same frames
    std::vector<uint8_t> snap;
    CHECK(a.SaveState(snap).Ok());
    CHECK(!snap.empty());
    auto step_from = [&](MiyuraHost::RigRuntime& rt, int f0) {
        std::vector<float> out;
        for (int f = f0; f < f0 + 10; ++f) {
            double* m = rt.InMatrices();
            for (size_t i = 0; i < rt.SampleMap().size(); ++i) {
                std::memcpy(m + i * 16, &ch.rig.sk.restMatrices[static_cast<size_t>(rt.SampleMap()[i]) * 16], sizeof(double) * 16);
                m[i * 16 + 12] += 0.5 * f + 3.0 * std::sin(0.8 * f);  // speeds up and slows down
            }
            MiyuraHost::FrameParams p;
            p.frameIndex = f;
            CHECK(rt.Step(p).Ok());
            out.insert(out.end(), rt.OutQuats(), rt.OutQuats() + rt.OutputBones().size() * 4);
        }
        return out;
    };
    const std::vector<float> first = step_from(a, 40);
    CHECK(a.LoadState(snap).Ok());
    CHECK(bit_equal(step_from(a, 40), first));
    std::vector<uint8_t> bad = snap;
    bad[0] ^= 0xFFu;
    CHECK(!a.LoadState(bad).Ok());

    // a state restored into another session of the same build (perturbed by a warm-up) continues like the saving one
    {
        MiyuraHost::RigRuntime c, d;
        CHECK(c.Build(in).Ok());
        CHECK(d.Build(in).Ok());
        run(c, ch.rig.sk, 39, 0.5);
        run(d, ch.rig.sk, 38, 0.5);
        CHECK(d.Warmup(20).Ok());
        step_from(d, 38);  // the perturbed session steps on (frames 38..47), as an animation node would
        std::vector<uint8_t> sc;
        CHECK(c.SaveState(sc).Ok());
        CHECK(d.LoadState(sc).Ok());
        const std::vector<float> fc = step_from(c, 39), fd = step_from(d, 39);
        CHECK(bit_equal(fc, fd));
    }
    // immediate warm-up moves the state without a frame
    CHECK(a.LoadState(snap).Ok());
    CHECK(a.Warmup(30).Ok());
    CHECK(!bit_equal(step_from(a, 40), first));
    CHECK(!a.Warmup(1000000).Ok());
}

TEST(presets_only_changes_are_told_apart) {
    const Character ch = make_character();
    const MiyuraHost::BuildInput a = make_input(ch.rig.sk);
    MiyuraHost::BuildInput b = a;
    CHECK(MiyuraHost::SameBuildExceptPresets(a, b));
    b.presetsJson += " ";
    CHECK(MiyuraHost::SameBuildExceptPresets(a, b));
    b.ground = true;
    CHECK(!MiyuraHost::SameBuildExceptPresets(a, b));
    b = a;
    b.x2Links.push_back({"twintail_R_00", "twintail_L_00", 1u, 1u, 1.0f, 1.1f});
    CHECK(!MiyuraHost::SameBuildExceptPresets(a, b));
    b = a;
    b.colliders.emplace_back();
    CHECK(!MiyuraHost::SameBuildExceptPresets(a, b));
    b = a;
    b.extensionModes.push_back({2u, MIYURA_RIG_EXT_MODE_OFF});
    CHECK(!MiyuraHost::SameBuildExceptPresets(a, b));
    b = a;
    b.nominalFrameDt = 0.02f;
    CHECK(!MiyuraHost::SameBuildExceptPresets(a, b));
}

TEST(migration_of_011_documents) {
    // 0.1.1 presets: one v1 preset (per-step values) becomes a v2 preset that loads
    const std::string v1 =
        R"({"schema_version":1,"presets":[{"name":"long_hair","chain":{"gravity":0.002725,"stiffness":0.05,"air_resistance":0.9,)"
        R"("wind_coeff":0.4,"move_cancel":0.0,"collision_mode":2},"nodes":{"collision_radius":0.02},"wind":{"seed":1,"frequency":0.1,)"
        R"("amplitude":0.001,"sync":0.5}}]})";
    const MiyuraHost::Migration m = MiyuraHost::MigrateDocument(v1, false);
    CHECK(m.failure.Ok());
    CHECK(m.text.find(R"("schema_version":2)") != std::string::npos);
    CHECK(m.report.find(R"("field":"wind","status":"not_preserved")") != std::string::npos);
    const Character ch = make_character(false);
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.presetsJson = m.text;
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(in).Ok());
    // a v2 document is not migrated
    CHECK_EQ(MiyuraHost::MigrateDocument(in.rulesJson, true).failure.status, MIYURA_RIG_ERR_UNSUPPORTED_VERSION);
    // a v1 asset without a binding is refused with a report naming every chain
    const std::string asset = R"({"schema":"miyura.asset/1","metadata":{"created_abi":{"major":1,"minor":1},"profile_version":1,)"
                              R"("extensions":[],"migration_history":[]},"bone_table":[],"model":{"chains":[{"gravity":0.002725}]}})";
    MiyuraHost::RigRuntime mr;
    const MiyuraHost::Migration a = mr.MigrateAsset(make_input(ch.rig.sk), asset);
    CHECK_EQ(a.failure.code, MIYURA_RIG_CODE_ASSET_NO_BINDING);
    CHECK(a.text.empty());
    CHECK(a.report.find(R"("status":"not_preserved")") != std::string::npos);
    CHECK(!mr.Valid());
}

TEST(library_version_probe) {
    MiyuraRigVersionInfo v;
    std::memset(&v, 0, sizeof v);
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_rig_query_version(&v), MIYURA_RIG_OK);
    CHECK(MiyuraHost::LibraryMeetsHeader(v));
    MiyuraRigVersionInfo old = v;
    old.abi_minor = 0;
    CHECK(!MiyuraHost::LibraryMeetsHeader(old));
    old = v;
    old.patch = MIYURA_RIG_PATCH - 1u;
    CHECK(!MiyuraHost::LibraryMeetsHeader(old));
    old = v;
    old.core_abi_minor = 0;
    CHECK(!MiyuraHost::LibraryMeetsHeader(old));
    old = v;
    old.core_abi_major = 1;  // a 1.x core under a 2.x rig is refused even with a high minor
    old.core_abi_minor = 9;
    CHECK(!MiyuraHost::LibraryMeetsHeader(old));
    old = v;
    old.abi_minor = MIYURA_RIG_ABI_MINOR + 1u;
    old.patch = 0;
    CHECK(MiyuraHost::LibraryMeetsHeader(old));
    CHECK(MiyuraHost::VersionText(v).rfind("Rig ABI 2.", 0) == 0);
    CHECK_EQ(MiyuraHost::AssetSchemaVersion("{\"schema\":\"miyura.asset/1\"}"), 1u);
    CHECK_EQ(MiyuraHost::AssetSchemaVersion("not json"), 0u);
}

TEST(hot_path_performs_no_heap_allocation) {
    const Character ch = make_character();
    MiyuraHost::BuildInput in = make_input(ch.rig.sk);
    in.ground = true;
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(in).Ok());
    // first steps outside the scope (lazy library state), then count
    run(rt, ch.rig.sk, 3);
    MiyuraHost::FrameParams p;
    size_t allocations = 0;
    {
        AllocScope scope;
        for (int f = 0; f < 120; ++f) {
            p.frameIndex = 10 + f;
            p.simTimeSeconds = (10 + f) / 60.0;
            p.reset = f == 60;
            p.pause = f % 41 == 40;
            p.linearInertiaOverride = f % 7 == 0 ? 0.5f : -1.0f;
            p.wind[1] = f % 2 ? 4.0f : 0.0f;
            p.gustAmplitude = f % 3 ? 2.0f : 0.0f;
            rt.InMatrices()[12] += 0.05;
            if (!rt.Step(p).Ok()) {
                CHECK(false);
                break;
            }
            // the per-frame reads a host may do (statistics, node positions for debug drawing) and the warm-up
            MiyuraHost::FrameStatsRecord fs;
            MiyuraHost::ExtensionStatsRecord es;
            float xyz[3 * 32];
            CHECK(rt.ReadFrameStats(0u, -1, fs));
            rt.ReadExtensionStats(5u, -1, es);
            rt.ChainNodes(0u, xyz, 32u);
            if (f == 90) CHECK(rt.Warmup(10).Ok());
        }
        allocations = scope.count();
    }
    CHECK_EQ(allocations, static_cast<size_t>(0));
    // a failing step (non-finite input) is reported and writes nothing
    rt.InMatrices()[12] = std::nan("");
    const MiyuraHost::Failure f = rt.Step(p);
    CHECK(!f.Ok());
    CHECK(!rt.Step(p).Ok());
}

int main(int argc, char** argv) { return tfw::run_all(argc, argv); }
