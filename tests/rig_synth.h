// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 建模期测试用的合成骨架与上下文构造工具。宿主约定取“与权威空间相同”（double、行主序、骨段沿 +X、米），
// 其他约定的组合在 test_rig_hostconv.cpp 里单独验证。
#pragma once
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "miyura_rig/miyura_rig.h"
#include "tfw.h"
#include "miyura/miyura.h"

namespace rs {

inline std::string read_file(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

inline MiyuraRigError new_err() {
    MiyuraRigError e;
    std::memset(&e, 0xAB, sizeof e);
    e.struct_size = sizeof e;
    return e;
}

inline MiyuraRigHostConvention identity_conv() {
    MiyuraRigHostConvention c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sizeof c;
    c.matrix_order = MIYURA_RIG_MATRIX_ROW_MAJOR;
    c.element_type = MIYURA_RIG_ELEMENT_FLOAT64;
    c.quat_order = MIYURA_RIG_QUAT_WXYZ;
    c.bone_axis = MIYURA_RIG_AXIS_PLUS_X;
    c.output_rotation_ref = MIYURA_RIG_OUTPUT_REL_PARENT_POSE;
    c.axis_map[0] = c.axis_map[4] = c.axis_map[8] = 1.0;
    c.unit_scale = 1.0;
    return c;
}

struct SynBone {
    std::string name;
    int parent;
    uint32_t flags;
    double head[3], tail[3];
};

// 骨骼矩阵：+X 沿 头->尾，滚转由固定辅助向量决定
inline void bone_matrix(const SynBone& b, double m[16]) {
    double x[3], l = 0;
    for (int k = 0; k < 3; ++k) {
        x[k] = b.tail[k] - b.head[k];
        l += x[k] * x[k];
    }
    l = std::sqrt(l);
    if (l < 1e-12) {
        x[0] = 1;
        x[1] = x[2] = 0;
    } else {
        for (int k = 0; k < 3; ++k) x[k] /= l;
    }
    double h[3] = {0, 1, 0};
    if (std::fabs(x[1]) > 0.9) {
        h[0] = 0;
        h[1] = 0;
        h[2] = 1;
    }
    double z[3] = {x[1] * h[2] - x[2] * h[1], x[2] * h[0] - x[0] * h[2], x[0] * h[1] - x[1] * h[0]};
    double zl = std::sqrt(z[0] * z[0] + z[1] * z[1] + z[2] * z[2]);
    for (int k = 0; k < 3; ++k) z[k] /= zl;
    double y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
    for (int r = 0; r < 3; ++r) {
        m[4 * r + 0] = x[r];
        m[4 * r + 1] = y[r];
        m[4 * r + 2] = z[r];
        m[4 * r + 3] = b.head[r];
    }
    m[12] = m[13] = m[14] = 0;
    m[15] = 1;
}

struct Synth {
    std::vector<SynBone> bones;
    std::vector<MiyuraRigBoneEntry> entries;
    std::vector<double> mats, heads, tails;
    MiyuraRigSkeletonDesc desc{};

    int add(const char* name, int parent, double hx, double hy, double hz, double tx, double ty, double tz,
            uint32_t flags = 0) {
        bones.push_back({name, parent, flags, {hx, hy, hz}, {tx, ty, tz}});
        return static_cast<int>(bones.size()) - 1;
    }
    // 沿给定方向加一根骨：头 = 给定点，尾 = 头 + 方向 * 长度
    int add_dir(const char* name, int parent, const double h[3], const double d[3], double len, uint32_t flags = 0) {
        double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        return add(name, parent, h[0], h[1], h[2], h[0] + d[0] / dl * len, h[1] + d[1] / dl * len, h[2] + d[2] / dl * len,
                   flags);
    }
    const MiyuraRigSkeletonDesc& build() {
        entries.clear();
        mats.clear();
        heads.clear();
        tails.clear();
        for (const SynBone& b : bones) {
            MiyuraRigBoneEntry e{};
            e.name = b.name.data();
            e.name_len = b.name.size();
            e.parent = b.parent;
            e.flags = b.flags;
            entries.push_back(e);
            double m[16];
            bone_matrix(b, m);
            mats.insert(mats.end(), m, m + 16);
            heads.insert(heads.end(), b.head, b.head + 3);
            tails.insert(tails.end(), b.tail, b.tail + 3);
        }
        desc.struct_size = sizeof desc;
        desc.bone_count = static_cast<uint32_t>(bones.size());
        desc.bones = entries.data();
        desc.rest_matrices = mats.data();
        desc.head_positions = heads.data();
        desc.tail_positions = tails.data();
        return desc;
    }
};

// 测试用预设：数值取温和值，铰链 +-1.2 rad
inline std::string preset_obj(const char* name, int collision_mode, double gravity = 0.004, double hinge = 1.2) {
    std::ostringstream o;
    o << "{\"name\":\"" << name << "\",\"chain\":{\"gravity\":" << gravity
      << ",\"stiffness\":0.02,\"air_resistance\":0.05,\"wetness\":0,\"wind_coeff\":0.5,\"chain_friction\":0.5,"
         "\"move_cancel\":0,\"collision_mode\":"
      << collision_mode << "},\"nodes\":{\"collision_radius\":0.02,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-" << hinge
      << ",-" << hinge << "],\"hinge_max\":[" << hinge << "," << hinge
      << "],\"directional_force_mag\":0,\"directional_force_scale\":1}}";
    return o.str();
}

inline std::string test_presets_json(double hinge = 1.2) {
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        s += preset_obj(names[i], i == 0 ? 1 : 0, 0.004, hinge);
    }
    return s + "]}";
}

struct Ctx {
    MiyuraRigContext* c = nullptr;
    Ctx() { CHECK(miyura_rig_create(&c) == MIYURA_RIG_OK); }
    ~Ctx() { miyura_rig_destroy(c); }
    Ctx(const Ctx&) = delete;
    Ctx& operator=(const Ctx&) = delete;
    void load_rules_file() {
        std::string r = read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_load_rules(c, r.data(), r.size(), &e) == MIYURA_RIG_OK);
    }
    void load_presets(const std::string& json) {
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_load_presets(c, json.data(), json.size(), &e) == MIYURA_RIG_OK);
    }
    void conv_identity() {
        MiyuraRigHostConvention hc = identity_conv();
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_host_convention(c, &hc, &e) == MIYURA_RIG_OK);
    }
    void skeleton(Synth& s) {
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_load_skeleton(c, &s.build(), &e) == MIYURA_RIG_OK);
    }
    void candidates(const std::vector<uint32_t>& bones) {
        std::vector<MiyuraRigCandidate> v;
        for (uint32_t b : bones) {
            MiyuraRigCandidate k{};
            k.bone = b;
            k.group = MIYURA_RIG_GROUP_UNSPECIFIED;
            v.push_back(k);
        }
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_candidates(c, v.data(), static_cast<uint32_t>(v.size()), &e) == MIYURA_RIG_OK);
    }
    // 接受全部建议
    void accept_suggestions() {
        CHECK(miyura_rig_suggest_candidates(c) == MIYURA_RIG_OK);
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(c, &mc) == MIYURA_RIG_OK);
        std::vector<uint32_t> v;
        for (uint32_t i = 0; i < mc.bone_count; ++i) {
            MiyuraRigSuggestion s{};
            s.struct_size = sizeof s;
            CHECK(miyura_rig_get_suggestion(c, i, &s) == MIYURA_RIG_OK);
            if (s.suggested) v.push_back(i);
        }
        candidates(v);
    }
    void discover_group() {
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_discover_chains(c, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_group_chains(c) == MIYURA_RIG_OK);
    }
    uint32_t chain_count() {
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(c, &mc) == MIYURA_RIG_OK);
        return mc.chain_count;
    }
    MiyuraRigChainInfo info(uint32_t i) {
        MiyuraRigChainInfo ci{};
        ci.struct_size = sizeof ci;
        CHECK(miyura_rig_get_chain_info(c, i, &ci) == MIYURA_RIG_OK);
        return ci;
    }
    std::vector<uint32_t> bones_of(uint32_t chain) {
        size_t n = 0;
        miyura_rig_get_chain_bones(c, chain, nullptr, 0, &n);
        std::vector<uint32_t> v(n);
        CHECK(miyura_rig_get_chain_bones(c, chain, v.data(), v.size(), &n) == MIYURA_RIG_OK);
        return v;
    }
};

}  // namespace rs
