// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "miyura_rig/miyura_rig.h"

namespace hs {

inline std::string read_text(const std::string& path) {
    std::string out;
    std::ifstream f(path, std::ios::binary);
    if (!f) return out;
    out.assign(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
    return out;
}

inline std::string preset_dir() {
#ifdef MIYURA_RIG_PRESET_DIR
    return MIYURA_RIG_PRESET_DIR;
#else
    return "rig/presets";
#endif
}

struct Rig {
    std::vector<std::string> names;
    std::vector<int32_t> parent;
    std::vector<float> head, tail;  // 3 per bone
    std::vector<float> rest;        // 16 per bone, row-major
    std::vector<MiyuraRigBoneEntry> entries;
    std::vector<float> skin_pos;
    std::vector<uint32_t> skin_off{0u}, skin_bone;
    std::vector<float> skin_w;
    bool anonymous = false;  // names replaced by bone_NNN (pure-topology runs)
    std::vector<uint32_t> bone_flags;  // optional MIYURA_RIG_BONE_* per bone (missing = 0)

    int add(const std::string& name, int par, const float h[3], const float t[3]) {
        const int i = static_cast<int>(names.size());
        char nm[32];
        std::snprintf(nm, sizeof nm, "bone_%03d", i);
        names.push_back(anonymous ? std::string(nm) : name);
        parent.push_back(par);
        for (int k = 0; k < 3; ++k) head.push_back(h[k]);
        for (int k = 0; k < 3; ++k) tail.push_back(t[k]);
        const float m[16] = {1, 0, 0, h[0], 0, 1, 0, h[1], 0, 0, 1, h[2], 0, 0, 0, 1};
        rest.insert(rest.end(), m, m + 16);
        return i;
    }
    int add(const std::string& name, int par, float hx, float hy, float hz, float tx, float ty, float tz) {
        const float h[3] = {hx, hy, hz}, t[3] = {tx, ty, tz};
        return add(name, par, h, t);
    }
    // Ring of vertices around the bone axis (all weighted 1.0 to the bone); rz < 0 = round, else an ellipse r x rz.
    void skin_ring(int bone, float r, int rings = 3, int per = 12, float rz = -1.0f) {
        const float* h = &head[static_cast<size_t>(bone) * 3];
        const float* t = &tail[static_cast<size_t>(bone) * 3];
        for (int a = 0; a < rings; ++a) {
            const float u = (static_cast<float>(a) + 0.5f) / static_cast<float>(rings);
            for (int k = 0; k < per; ++k) {
                const float ang = 6.2831853f * static_cast<float>(k) / static_cast<float>(per);
                skin_pos.push_back(h[0] + u * (t[0] - h[0]) + r * std::cos(ang));
                skin_pos.push_back(h[1] + u * (t[1] - h[1]));
                skin_pos.push_back(h[2] + u * (t[2] - h[2]) + (rz < 0.0f ? r : rz) * std::sin(ang));
                skin_bone.push_back(static_cast<uint32_t>(bone));
                skin_w.push_back(1.0f);
                skin_off.push_back(static_cast<uint32_t>(skin_bone.size()));
            }
        }
    }
    void finish() {
        entries.assign(names.size(), MiyuraRigBoneEntry{});
        for (size_t i = 0; i < names.size(); ++i) {
            entries[i].name = names[i].c_str();
            entries[i].name_len = names[i].size();
            entries[i].parent = parent[i];
            entries[i].flags = i < bone_flags.size() ? bone_flags[i] : 0u;
        }
    }
    MiyuraRigSkeletonDesc skeleton() {
        finish();
        MiyuraRigSkeletonDesc d{};
        d.struct_size = sizeof(d);
        d.bone_count = static_cast<uint32_t>(names.size());
        d.bones = entries.data();
        d.rest_matrices = rest.data();
        d.head_positions = head.data();
        d.tail_positions = tail.data();
        return d;
    }
    MiyuraRigSkinDesc skin() const {
        MiyuraRigSkinDesc s{};
        s.struct_size = sizeof(s);
        s.vertex_count = static_cast<uint32_t>(skin_pos.size() / 3);
        s.positions = skin_pos.data();
        s.weight_offsets = skin_off.data();
        s.weight_bones = skin_bone.data();
        s.weights = skin_w.data();
        return s;
    }
    int find(const std::string& n) const {
        for (size_t i = 0; i < names.size(); ++i)
            if (names[i] == n) return static_cast<int>(i);
        return -1;
    }
    // World matrices for the rest pose (what the host feeds per frame): [bone_count x 16], row-major.
    std::vector<float> pose() const { return rest; }
};

// A straight chain of `count` bones hanging along `dir` from `root`, each `len` long. Returns the bone indices.
// Each bone carries a thin ring of 4 skin vertices (the strand's own mesh), so the chain moves skin like a real accessory;
// weightless = false leaves the chain unskinned (zero-weight helper bones).
inline std::vector<int> add_chain(Rig& r, const std::string& prefix, int parent, const float root[3], const float dir[3], float len,
                                  int count, bool weightless = false, float ring_r = 0.005f) {
    std::vector<int> out;
    float h[3] = {root[0], root[1], root[2]};
    int par = parent;
    for (int i = 0; i < count; ++i) {
        const float t[3] = {h[0] + dir[0] * len, h[1] + dir[1] * len, h[2] + dir[2] * len};
        char nm[96];
        std::snprintf(nm, sizeof nm, "%s_%02d", prefix.c_str(), i);
        par = r.add(nm, par, h, t);
        if (!weightless) r.skin_ring(par, ring_r, 1, 4);
        out.push_back(par);
        h[0] = t[0];
        h[1] = t[1];
        h[2] = t[2];
    }
    return out;
}

struct HumanOptions {
    bool skin = true;
    bool anonymous = false;
    bool twintail = true;
    int twintail_bones = 9;     // 9 bones + tail node = 10 nodes
    bool ribbons = true;
    int ribbon_bones = 5;       // 5 bones + tail node = 6 nodes
    bool skirt = true;
    float upper_chest_depth = -1.0f;  // > 0: the upper chest skin is a flat ellipse 0.14 wide (half) by this deep
    int skirt_cols = 12;
    int skirt_rows = 5;
    float skirt_row_len = 0.09f;
    float skirt_radius = 0.17f;
    bool long_hair = false;     // one long back-hair chain down to the hip line
    bool sleeve_ribbon = false; // short ribbon hanging near the forearm
    bool arm_drape = false;     // long drape hung on the upper arm that reaches farther than the hand (hanfu pibo)
};

struct Human {
    Rig rig;
    int hips = -1, head_bone = -1, chest = -1, lower_arm_l = -1, upper_arm_l = -1;
    std::vector<int> twintails[2], ribbons[2], skirt_roots, long_hair, drape;
    std::vector<int> core;  // bones expected to carry a body collider (18)
};

inline Human make_human(const HumanOptions& o = HumanOptions()) {
    Human h;
    Rig& r = h.rig;
    r.anonymous = o.anonymous;
    h.hips = r.add("hips", -1, 0.0f, 0.95f, 0.0f, 0.0f, 1.05f, 0.0f);
    const int spine = r.add("spine", h.hips, 0.0f, 1.05f, 0.0f, 0.0f, 1.20f, 0.0f);
    h.chest = r.add("chest", spine, 0.0f, 1.20f, 0.0f, 0.0f, 1.35f, 0.0f);
    const int upper = r.add("upper_chest", h.chest, 0.0f, 1.35f, 0.0f, 0.0f, 1.50f, 0.0f);
    const int neck = r.add("neck", upper, 0.0f, 1.50f, 0.0f, 0.0f, 1.58f, 0.0f);
    h.head_bone = r.add("head", neck, 0.0f, 1.58f, 0.0f, 0.0f, 1.76f, 0.0f);
    for (int c : {h.hips, spine, h.chest, upper, neck, h.head_bone}) h.core.push_back(c);
    const float rad_trunk[6] = {0.13f, 0.12f, 0.14f, 0.14f, 0.05f, 0.09f};
    int k = 0;
    for (int c : {h.hips, spine, h.chest, upper, neck, h.head_bone})
        r.skin_ring(c, rad_trunk[k++], 3, 12, c == upper ? o.upper_chest_depth : -1.0f);

    for (int s = -1; s <= 1; s += 2) {
        const float x = 0.09f * static_cast<float>(s);
        const char* side = s < 0 ? "R" : "L";
        const int ul = r.add(std::string("upper_leg_") + side, h.hips, x, 0.92f, 0.0f, x, 0.50f, 0.0f);
        const int ll = r.add(std::string("lower_leg_") + side, ul, x, 0.50f, 0.0f, x, 0.10f, 0.0f);
        const int ft = r.add(std::string("foot_") + side, ll, x, 0.10f, 0.0f, x, 0.03f, 0.12f);
        r.add(std::string("toes_") + side, ft, x, 0.03f, 0.12f, x, 0.02f, 0.18f);
        r.skin_ring(ul, 0.07f);
        r.skin_ring(ll, 0.05f);
        r.skin_ring(ft, 0.04f);
        for (int c : {ul, ll, ft}) h.core.push_back(c);

        const float sx = 0.05f * static_cast<float>(s);
        const int sh = r.add(std::string("shoulder_") + side, upper, sx, 1.44f, 0.0f, 0.15f * static_cast<float>(s), 1.44f, 0.0f);
        const float ax = 0.15f * static_cast<float>(s), ex = 0.40f * static_cast<float>(s), wx = 0.65f * static_cast<float>(s);
        const int ua = r.add(std::string("upper_arm_") + side, sh, ax, 1.44f, 0.0f, ex, 1.44f, 0.0f);
        const int la = r.add(std::string("lower_arm_") + side, ua, ex, 1.44f, 0.0f, wx, 1.44f, 0.0f);
        const int hd = r.add(std::string("hand_") + side, la, wx, 1.44f, 0.0f, wx + 0.08f * static_cast<float>(s), 1.44f, 0.0f);
        for (int f = 0; f < 3; ++f) {
            const float z = 0.02f * static_cast<float>(f - 1);
            const float fx = wx + 0.08f * static_cast<float>(s);
            const int f0 = r.add(std::string("finger") + std::to_string(f) + "_a_" + side, hd, fx, 1.44f, z,
                                 fx + 0.03f * static_cast<float>(s), 1.44f, z);
            r.add(std::string("finger") + std::to_string(f) + "_b_" + side, f0, fx + 0.03f * static_cast<float>(s), 1.44f, z,
                  fx + 0.06f * static_cast<float>(s), 1.44f, z);
        }
        if (s > 0) h.lower_arm_l = la;
        if (s > 0) h.upper_arm_l = ua;
        r.skin_ring(ua, 0.04f);
        r.skin_ring(la, 0.035f);
        r.skin_ring(hd, 0.03f);
        for (int c : {ua, la, hd}) h.core.push_back(c);
    }

    const float down[3] = {0.0f, -1.0f, 0.0f};
    if (o.twintail)
        for (int s = 0; s < 2; ++s) {
            const float root[3] = {s == 0 ? -0.12f : 0.12f, 1.68f, -0.02f};
            h.twintails[s] = add_chain(r, s == 0 ? "twintail_R" : "twintail_L", h.head_bone, root, down, 0.05f, o.twintail_bones);
        }
    if (o.long_hair) {
        const float root[3] = {0.0f, 1.68f, -0.09f};
        h.long_hair = add_chain(r, "back_hair", h.head_bone, root, down, 0.08f, 10);
    }
    if (o.ribbons)
        for (int s = 0; s < 2; ++s) {
            const float root[3] = {s == 0 ? -0.09f : 0.09f, 1.32f, 0.13f};
            h.ribbons[s] = add_chain(r, s == 0 ? "ribbon_R" : "ribbon_L", h.chest, root, down, 0.05f, o.ribbon_bones);
        }
    if (o.sleeve_ribbon) {
        const float root[3] = {0.55f, 1.44f, 0.03f};
        add_chain(r, "cuff_ribbon_L", h.lower_arm_l, root, down, 0.03f, 3);
    }
    if (o.arm_drape) {
        const float root[3] = {0.30f, 1.42f, 0.03f};
        const float out_down[3] = {0.6f, -0.8f, 0.0f};
        h.drape = add_chain(r, "drape_L", h.upper_arm_l, root, out_down, 0.07f, 14);
    }
    if (o.skirt)
        for (int c = 0; c < o.skirt_cols; ++c) {
            const float ang = 6.2831853f * static_cast<float>(c) / static_cast<float>(o.skirt_cols);
            const float root[3] = {o.skirt_radius * std::cos(ang), 0.92f, o.skirt_radius * std::sin(ang)};
            const std::vector<int> col =
                add_chain(r, "skirt_" + std::to_string(c), h.hips, root, down, o.skirt_row_len, o.skirt_rows);
            h.skirt_roots.push_back(col[0]);
        }
    return h;
}

// Standard host convention of the tests: row-major float32, identity axis map, metres, wxyz, +Y bones, parent-pose rotations.
inline MiyuraRigHostConvention host_convention() {
    MiyuraRigHostConvention c{};
    c.struct_size = sizeof(c);
    c.matrix_order = MIYURA_RIG_MATRIX_ROW_MAJOR;
    c.element_type = MIYURA_RIG_ELEMENT_FLOAT32;
    c.quat_order = MIYURA_RIG_QUAT_WXYZ;
    c.bone_axis = MIYURA_RIG_AXIS_PLUS_Y;
    c.output_rotation_ref = MIYURA_RIG_OUTPUT_REL_PARENT_POSE;
    c.axis_map[0] = c.axis_map[4] = c.axis_map[8] = 1.0;
    c.unit_scale = 1.0;
    return c;
}

// Everything a test needs: context with presets + rules, convention, skeleton, optional skin, discovered chains, built model.
struct Harness {
    MiyuraRigContext* ctx = nullptr;
    MiyuraRigSession* sess = nullptr;
    MiyuraRigError err{};
    MiyuraRigStatus status = MIYURA_RIG_OK;
    Human human;
    std::string presets_json, rules_json;

    Harness() { err.struct_size = sizeof(err); }
    ~Harness() {
        if (sess) miyura_rig_session_destroy(sess);
        if (ctx) miyura_rig_destroy(ctx);
    }
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;

    bool load_documents(bool with_rules = true) {
        presets_json = read_text(preset_dir() + "/default_presets.json");
        rules_json = read_text(preset_dir() + "/naming_rules.json");
        if (presets_json.empty() || rules_json.empty()) return false;
        if (miyura_rig_create(&ctx) != MIYURA_RIG_OK) return false;
        status = miyura_rig_load_presets(ctx, presets_json.data(), presets_json.size(), &err);
        if (status != MIYURA_RIG_OK) return false;
        if (with_rules) {
            status = miyura_rig_load_rules(ctx, rules_json.data(), rules_json.size(), &err);
            if (status != MIYURA_RIG_OK) return false;
        }
        return true;
    }
    // Full pipeline up to build_model.
    bool build(const Human& hu, uint32_t discover_flags = 0u, uint32_t build_flags = 0u, bool with_rules = true) {
        human = hu;
        if (!load_documents(with_rules)) return false;
        const MiyuraRigHostConvention hc = host_convention();
        status = miyura_rig_set_host_convention(ctx, &hc, &err);
        if (status != MIYURA_RIG_OK) return false;
        const MiyuraRigSkeletonDesc sd = human.rig.skeleton();
        status = miyura_rig_load_skeleton(ctx, &sd, &err);
        if (status != MIYURA_RIG_OK) return false;
        if (!human.rig.skin_pos.empty()) {
            const MiyuraRigSkinDesc sk = human.rig.skin();
            status = miyura_rig_set_skin(ctx, &sk, &err);
            if (status != MIYURA_RIG_OK) return false;
        }
        status = miyura_rig_discover_chains(ctx, discover_flags, &err);
        if (status != MIYURA_RIG_OK) return false;
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof(bo);
        bo.flags = build_flags;
        status = miyura_rig_build_model(ctx, &bo, &err);
        return status == MIYURA_RIG_OK;
    }
    bool make_session(const MiyuraRigSessionConfig* cfg = nullptr) {
        status = miyura_rig_session_create(ctx, cfg, &sess, &err);
        return status == MIYURA_RIG_OK;
    }
    uint32_t output_count() const {
        MiyuraRigSessionInfo si{};
        si.struct_size = sizeof(si);
        if (!sess || miyura_rig_session_query_info(sess, &si) != MIYURA_RIG_OK) return 0;
        return si.output_bone_count;
    }
};

}  // namespace hs
