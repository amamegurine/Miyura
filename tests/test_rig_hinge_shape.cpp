// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 铰链形状（T5）：
//  1. 核心两轴铰链对第 1 节点（相对链根基矩阵）生效——2 节点单链在重力下的最大下垂角由铰链限位决定；
//  2. 两个铰链角的方向约定（theta0 绕局部 Y、theta1 绕局部 Z）与径向非对称限位：前后左右各一片裙，向内锁、向外放开；
//  3. 曲率缩放数据化（预设 hinge_curvature）后，默认参数的结果与历史硬编码算式逐位一致；
//  4. 默认预设文件载入、导出再载入往返，裙摆带径向铰链与 X5 默认值。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "miyura/miyura.h"

using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

const MiyuraModelDesc* model_of(MiyuraRigContext* c) {
    const MiyuraModelDesc* m = nullptr;
    CHECK(miyura_rig_get_model(c, &m) == MIYURA_RIG_OK && m);
    return m;
}

bool build(MiyuraRigContext* c, uint32_t flags = 0) {
    MiyuraRigBuildOptions o{};
    o.struct_size = sizeof o;
    o.flags = flags;
    MiyuraRigError e = new_err();
    return miyura_rig_build_model(c, &o, &e) == MIYURA_RIG_OK;
}

std::string preset_json(const std::string& body) { return "{\"schema_version\":1,\"presets\":[" + body + "]}"; }

// 单个预设对象；hinge 为对称半宽；extra 为追加的顶层字段（以逗号开头）
std::string preset(const char* name, double hinge, const std::string& extra = "", double gravity = 0.004, double stiff = 0.02) {
    std::ostringstream o;
    o << "{\"name\":\"" << name << "\",\"chain\":{\"gravity\":" << gravity << ",\"stiffness\":" << stiff
      << ",\"air_resistance\":0.05,\"wetness\":0,\"wind_coeff\":0,\"chain_friction\":0.5,\"move_cancel\":0,\"collision_mode\":0},"
         "\"nodes\":{\"collision_radius\":0.02,\"weight\":1,\"inertia_cancel\":0,\"hinge_min\":[-"
      << hinge << ",-" << hinge << "],\"hinge_max\":[" << hinge << "," << hinge
      << "],\"directional_force_mag\":0,\"directional_force_scale\":1}" << extra << "}";
    return o.str();
}

// ---- 最小的核心步进器：只要节点位置 ----
struct Stepper {
    MiyuraRigContext* ctx;
    std::vector<float> mats;
    std::vector<MiyuraRigChainLayout> lay;
    std::vector<int32_t> ext;
    std::vector<uint32_t> cb;
    std::vector<float> rest;
    MiyuraInstance* inst = nullptr;
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms;
    uint32_t total = 0;

    template <class T, class Fn>
    static std::vector<T> fetch(Fn fn, MiyuraRigContext* c) {
        size_t n = 0;
        fn(c, nullptr, 0, &n);
        std::vector<T> v(n);
        if (n) CHECK(fn(c, v.data(), n, &n) == MIYURA_RIG_OK);
        return v;
    }

    Stepper(MiyuraRigContext* c, rs::Synth& s) : ctx(c) {
        s.build();
        mats.resize(s.bones.size() * 16);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_convert_matrices(c, s.mats.data(), static_cast<uint32_t>(s.bones.size()), mats.data(), &e) ==
              MIYURA_RIG_OK);
        lay = fetch<MiyuraRigChainLayout>(miyura_rig_get_chain_layout, c);
        ext = fetch<int32_t>(miyura_rig_get_external_parents, c);
        cb = fetch<uint32_t>(miyura_rig_get_collision_bones, c);
        rest = fetch<float>(miyura_rig_get_rest_poses, c);
        MiyuraInstanceConfig cfg{};
        cfg.struct_size = sizeof cfg;
        cfg.profile_version = MIYURA_PROFILE_VERSION_1;
        cfg.model = model_of(c);
        cfg.time_adapter.struct_size = sizeof(MiyuraTimeAdapterConfig);
        cfg.time_adapter.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
        CHECK(miyura_create(&cfg, &inst) == MIYURA_OK);
        MiyuraInstanceLayout il{};
        il.struct_size = sizeof il;
        CHECK(miyura_query_instance_layout(inst, &il) == MIYURA_OK);
        total = il.total_node_count;
        pos.resize(total);
        mu.resize(total);
        ms.resize(total);
    }
    ~Stepper() { miyura_destroy(inst); }

    MiyuraStatus step(uint64_t frame, float dt, bool reset_rest) {
        std::vector<MiyuraMat4x4> parents(ext.size());
        for (size_t k = 0; k < ext.size(); ++k) {
            std::memset(&parents[k], 0, sizeof parents[k]);
            if (ext[k] < 0) parents[k].m[0] = parents[k].m[5] = parents[k].m[10] = parents[k].m[15] = 1.0f;
            else std::memcpy(parents[k].m, &mats[static_cast<size_t>(ext[k]) * 16], sizeof parents[k].m);
        }
        std::vector<MiyuraBoneTransform> bones(cb.size());
        for (size_t j = 0; j < cb.size(); ++j) {
            bones[j].bone_id = static_cast<uint32_t>(j);
            std::memcpy(bones[j].transform.m, &mats[static_cast<size_t>(cb[j]) * 16], sizeof bones[j].transform.m);
        }
        std::vector<MiyuraChainFrameControl> ctl(lay.size());
        std::vector<std::vector<MiyuraResetPose>> per(lay.size());
        for (size_t c = 0; c < lay.size(); ++c) {
            MiyuraChainFrameControl& k = ctl[c];
            std::memset(&k, 0, sizeof k);
            k.struct_size = sizeof k;
            k.scale = {1, 1, 1};
            k.ground_rect = {-1.0f, -1.0f, 2.0f, 2.0f, -100.0f, -100.0f};
            if (!reset_rest) continue;
            for (uint32_t i = 0; i + 1 < lay[c].node_count; ++i) {
                const float* q = &rest[(static_cast<size_t>(lay[c].first_rest_pose) + i) * 3];
                MiyuraResetPose rp{};
                rp.local_position = {q[0], q[1], q[2]};
                per[c].push_back(rp);
            }
            k.reset_mode = MIYURA_RESET_POSE_LIST;
            k.reset_pose_count = static_cast<uint32_t>(per[c].size());
            k.reset_poses = per[c].data();
        }
        MiyuraFrameInput in{};
        in.struct_size = sizeof in;
        in.frame_index = frame;
        in.dt = dt;
        in.external_parent_count = static_cast<uint32_t>(parents.size());
        in.chain_count = static_cast<uint32_t>(ctl.size());
        in.collision_bone_count = static_cast<uint32_t>(bones.size());
        in.external_parent_transforms = parents.data();
        in.chains = ctl.data();
        in.collision_bones = bones.empty() ? nullptr : bones.data();
        MiyuraFrameOutput out{};
        out.struct_size = sizeof out;
        out.node_capacity = total;
        out.node_positions = pos.data();
        out.node_matrices_unscaled = mu.data();
        out.node_matrices_scaled = ms.data();
        return miyura_step(inst, &in, &out);
    }
};

// 单骨水平链（头在 (0,1,0)，沿 +X 延伸 0.3 m），N = 2 个节点。返回重力下的稳态下垂角（弧度，向下为正）。
double droop_angle(double hinge) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(preset("p", hinge, "", 0.01, 0.0)));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int b = s.add("flap", 0, 0, 1, 0, 0.3, 1, 0);
    x.skeleton(s);
    x.candidates({static_cast<uint32_t>(b)});
    x.discover_group();
    CHECK(x.chain_count() == 1);
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    CHECK(model_of(x.c)->chains[0].node_count == 2);
    Stepper r(x.c, s);
    CHECK(r.step(1, 0.0f, true) == MIYURA_OK);
    for (uint64_t f = 2; f < 400; ++f) CHECK(r.step(f, 1.0f, false) == MIYURA_OK);
    const MiyuraVec3 p = r.pos[1];
    return std::atan2(1.0 - static_cast<double>(p.y), static_cast<double>(p.x));
}

}  // namespace

// 核心铰链对第 1 节点（第 0 段，相对链根基矩阵）生效：窄限位下垂角被限在 限位 + 少量越界内，宽限位则明显下垂
TEST(hinge_is_effective_on_first_node) {
    const double narrow = droop_angle(0.05), wide = droop_angle(1.2);
    std::printf("    droop narrow(0.05) = %.4f rad, wide(1.2) = %.4f rad\n", narrow, wide);
    CHECK(narrow <= 0.05 + 0.02);
    CHECK(wide > 0.3);
}

namespace {

// 行主序 3x3 + 平移，局部右乘算子
struct Frame {
    double m[12];  // 行主序 3x4
};
Frame right_rot_z(Frame f, double a) {
    const double c = std::cos(a), s = std::sin(a);
    for (int r = 0; r < 3; ++r) {
        const double x0 = f.m[4 * r], x1 = f.m[4 * r + 1];
        f.m[4 * r] = x0 * c + x1 * s;
        f.m[4 * r + 1] = x1 * c - x0 * s;
    }
    return f;
}
Frame right_rot_y(Frame f, double a) {
    const double c = std::cos(a), s = std::sin(a);
    for (int r = 0; r < 3; ++r) {
        const double x0 = f.m[4 * r], x2 = f.m[4 * r + 2];
        f.m[4 * r] = x0 * c - x2 * s;
        f.m[4 * r + 2] = x0 * s + x2 * c;
    }
    return f;
}
Frame right_rot_x(Frame f, double a) {
    const double c = std::cos(a), s = std::sin(a);
    for (int r = 0; r < 3; ++r) {
        const double x1 = f.m[4 * r + 1], x2 = f.m[4 * r + 2];
        f.m[4 * r + 1] = x1 * c + x2 * s;
        f.m[4 * r + 2] = x2 * c - x1 * s;
    }
    return f;
}

}  // namespace

// 前后左右四片裙：局部 +Y 对准径向外法线；向内的偏移被锁（theta1 低于下限），向外的偏移放开（theta1 在限位内）
TEST(radial_hinge_direction_front_back_left_right) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(
        preset("skirt_like", 1.5708, ",\"hinge_radial\":{\"inward\":0.015,\"outward\":0.85,\"tangent\":0.35}")));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = s.add("hips", 0, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 四片裙：+Z、-Z、+X（左）、-X（右）；每片 3 骨，向外倾 0.3 再向下，起点距中轴 0.15
    const double dirs[4][2] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
    std::vector<uint32_t> roots;
    for (int i = 0; i < 4; ++i) {
        double d[3] = {0.3 * dirs[i][0], -1.0, 0.3 * dirs[i][1]};
        double h[3] = {0.15 * dirs[i][0], 1.0, 0.15 * dirs[i][1]};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = hips;
        for (int k = 0; k < 3; ++k) {
            std::string nm = "sk" + std::to_string(i) + "_" + std::to_string(k);
            p = s.add_dir(nm.c_str(), p, h, d, 0.1);
            if (k == 0) roots.push_back(static_cast<uint32_t>(p));
            for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
        }
    }
    x.skeleton(s);
    x.candidates([&] {
        std::vector<uint32_t> v;
        for (size_t b = 2; b < s.bones.size(); ++b) v.push_back(static_cast<uint32_t>(b));
        return v;
    }());
    x.discover_group();
    CHECK(x.chain_count() == 4);
    for (uint32_t c = 0; c < 4; ++c) CHECK(miyura_rig_set_chain_preset(x.c, c, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    const MiyuraModelDesc* m = model_of(x.c);
    CHECK(m->chain_count == 4);
    std::vector<float> mats(s.bones.size() * 16);
    s.build();
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_convert_matrices(x.c, s.mats.data(), static_cast<uint32_t>(s.bones.size()), mats.data(), &e) ==
          MIYURA_RIG_OK);
    for (uint32_t ci = 0; ci < 4; ++ci) {
        const MiyuraChainDesc& cd = m->chains[ci];
        const uint32_t src = x.bones_of(ci)[0];
        // 找出链的方位：按根骨的头位置
        const double* head = s.bones[src].head;
        double ox = head[0], oz = head[2];
        const double hl = std::sqrt(ox * ox + oz * oz);
        ox /= hl;
        oz /= hl;
        // 重建根基矩阵：父骨（hips）静止矩阵，平移到链根，依次右乘 Z、Y、X
        Frame f{};
        const float* P = &mats[static_cast<size_t>(s.bones[src].parent) * 16];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) f.m[4 * r + c] = P[4 * r + c];
        for (int r = 0; r < 3; ++r) f.m[4 * r + 3] = head[r];
        f = right_rot_z(f, cd.base_root_rotation.z);
        f = right_rot_y(f, cd.base_root_rotation.y);
        f = right_rot_x(f, cd.base_root_rotation.x);
        // 局部 +Y（第 1 列）对准径向外法线
        const double yx = f.m[1], yy = f.m[5], yz = f.m[9];
        CHECK(yx * ox + yz * oz > 0.9);
        CHECK(std::fabs(yy) < 0.4);
        // 限位：相对静止角 theta1 in [-0.015, 0.85]，theta0 in [-0.35, 0.35]
        const MiyuraNodeDesc& nd = cd.nodes[0];
        const double rest0 = 0.5 * (static_cast<double>(nd.hinge_min[0]) + nd.hinge_max[0]);
        const double rest1 = nd.hinge_max[1] - 0.85;
        CHECK(std::fabs(nd.hinge_max[0] - nd.hinge_min[0] - 0.70) < 1e-5);
        CHECK(std::fabs(nd.hinge_max[1] - nd.hinge_min[1] - 0.865) < 1e-5);
        CHECK(std::fabs(rest0) < 1e-4 && std::fabs(rest1) < 1e-4);  // 直链：静止角为 0
        // 节点 1 的静止位置在根基标架里沿 +X；把它沿径向向内 / 向外挪 5 cm，用求 theta1
        const double L = nd.rest_length;
        for (int dir = -1; dir <= 1; dir += 2) {
            // 世界位置 = 根位置 + 骨段方向 * L + 径向偏移
            const double bx = f.m[0], by = f.m[4], bz = f.m[8];
            double w[3] = {head[0] + bx * L + dir * 0.05 * ox, head[1] + by * L, head[2] + bz * L + dir * 0.05 * oz};
            double v[3];
            for (int c = 0; c < 3; ++c)
                v[c] = f.m[c] * (w[0] - head[0]) + f.m[4 + c] * (w[1] - head[1]) + f.m[8 + c] * (w[2] - head[2]);
            const double th1 = std::atan2(v[1], v[0]);
            if (dir < 0) {
                CHECK(th1 < nd.hinge_min[1]);  // 向内：越过 -0.015 下限，被锁
            } else {
                CHECK(th1 > 0.0 && th1 >= nd.hinge_min[1] && th1 <= nd.hinge_max[1]);  // 向外：在限位内
            }
        }
    }
}

// 历史曲率缩放算式（builder.cpp 原硬编码）的独立复现，用来验证数据化后默认参数逐位一致
namespace {

std::vector<float> legacy_halfwidths(const std::vector<float>& L, double w_curve, bool short_acc) {
    const size_t n = L.size();
    std::vector<float> hw(n, -1.0f);
    double sum = 0;
    for (size_t i = 0; i < n; ++i) {
        // 两轴同宽：0.25 * ((max0 - min0) + (max1 - min1)) = 半宽（float 值转 double，运算精确）
        const double hf = static_cast<double>(static_cast<float>(w_curve));
        const double w = 0.25 * ((hf - (-hf)) + (hf - (-hf)));
        if (short_acc) hw[i] = i == 0 ? 0.7f : 0.35f;
        else if (w <= 0.45)
            hw[i] = static_cast<float>(std::min(0.45, std::max(0.14, w * static_cast<double>(L[i]) / 0.035)));
        if (hw[i] >= 0.0f) sum += hw[i];
    }
    if (!short_acc && sum > 0.0 && sum < 1.0)
        for (size_t i = 0; i < n; ++i)
            if (hw[i] >= 0.0f) hw[i] = static_cast<float>(std::min(0.6, static_cast<double>(hw[i]) / sum));
    return hw;
}

struct HingeCase {
    std::vector<std::vector<float>> mn, mx;  // 每链每节点：[节点][轴]
};

}  // namespace

// 数据化：默认曲率参数（hinge_curvature）下的限位与历史硬编码算式逐位一致（含饰品短链与整链放大分支）
TEST(curvature_data_defaults_match_legacy_bit_exact) {
    const std::string curv =
        ",\"hinge_curvature\":{\"ref_length\":0.035,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,"
        "\"max_halfwidth\":0.45,\"chain_min_total\":1.0,\"node_cap\":0.6";
    const std::string curv_plain = curv + "}";
    const std::string curv_short = curv + ",\"short_chain\":{\"max_nodes\":3,\"first\":0.7,\"rest\":0.35}}";
    // 预设 0..3：曲率（半宽 0.2）、曲率（半宽 0.05，触发整链放大）、饰品短链（半宽 0.2）、半宽 1.0（超过 0.45，不缩放）
    const std::string with_curv = preset_json(preset("a", 0.2, curv_plain) + "," + preset("b", 0.05, curv_plain) + "," +
                                              preset("c", 0.2, curv_short) + "," + preset("d", 1.0, curv_plain));
    // 对照：同样的预设，但铰链半宽取 0 且无曲率块，得到各节点的静止角（hinge_min == hinge_max == 静止角）
    const std::string zero = preset_json(preset("a", 0.0) + "," + preset("b", 0.0) + "," + preset("c", 0.0) + "," + preset("d", 0.0));
    const double halves[4] = {0.2, 0.05, 0.2, 1.0};
    // 链：0 弯折 3 骨（预设 a）、1 两骨 0.035 m（预设 b）、2 两骨（预设 c，N = 3，触发短链）、3 三骨（预设 c，N = 4，不是短链）、4 弯折 3 骨（预设 d）
    struct Spec { int preset; int bones; double seg; double bend; };
    const Spec specs[5] = {{0, 3, 0.1, 0.4}, {1, 2, 0.035, 0.0}, {2, 2, 0.08, 0.2}, {2, 3, 0.06, 0.3}, {3, 3, 0.1, 0.5}};
    auto make = [&](rs::Ctx& x, rs::Synth& s, const std::string& pj) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(pj);
        s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        s.add("hips", 0, 0, 1, 0, 0, 1.1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        std::vector<uint32_t> cand;
        for (int ci = 0; ci < 5; ++ci) {
            double h[3] = {0.2 * (ci + 1), 1.0, 0};
            double ang = 0;
            int p = 1;
            for (int k = 0; k < specs[ci].bones; ++k) {
                const double d[3] = {std::sin(ang), -std::cos(ang), 0};
                std::string nm = "c" + std::to_string(ci) + "_" + std::to_string(k);
                p = s.add_dir(nm.c_str(), p, h, d, specs[ci].seg);
                cand.push_back(static_cast<uint32_t>(p));
                for (int c = 0; c < 3; ++c) h[c] += d[c] * specs[ci].seg;
                ang += specs[ci].bend;
            }
        }
        x.skeleton(s);
        x.candidates(cand);
        x.discover_group();
        CHECK(x.chain_count() == 5);
        for (uint32_t c = 0; c < 5; ++c) CHECK(miyura_rig_set_chain_preset(x.c, c, specs[c].preset) == MIYURA_RIG_OK);
        CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
        CHECK(build(x.c, MIYURA_RIG_BUILD_HINGE_RELATIVE_TO_REST));
    };
    rs::Ctx xa, xb;
    rs::Synth sa, sb;
    make(xa, sa, with_curv);
    make(xb, sb, zero);
    const MiyuraModelDesc* ma = model_of(xa.c);
    const MiyuraModelDesc* mb = model_of(xb.c);
    CHECK(ma->chain_count == 5 && mb->chain_count == 5);
    for (uint32_t c = 0; c < 5; ++c) {
        const MiyuraChainDesc& ca = ma->chains[c];
        const MiyuraChainDesc& cb = mb->chains[c];
        const uint32_t n = ca.node_count - 1;
        CHECK(cb.node_count == ca.node_count);
        std::vector<float> L(n);
        for (uint32_t i = 0; i < n; ++i) L[i] = ca.nodes[i].rest_length;
        const bool short_acc = specs[c].preset == 2 && ca.node_count <= 3;
        const std::vector<float> hw = legacy_halfwidths(L, halves[specs[c].preset], short_acc);
        for (uint32_t i = 0; i < n; ++i) {
            for (int a = 0; a < 2; ++a) {
                const double ang = cb.nodes[i].hinge_min[a];  // 静止角
                CHECK(cb.nodes[i].hinge_max[a] == cb.nodes[i].hinge_min[a]);
                // 未缩放时取曲线值（float 常量）；缩放时取对称半宽
                const double half = hw[i] >= 0.0f ? static_cast<double>(hw[i])
                                                  : static_cast<double>(static_cast<float>(halves[specs[c].preset]));
                const float want_min = static_cast<float>(std::max(-3.14159, ang + (-half)));
                const float want_max = static_cast<float>(std::min(3.14159, ang + half));
                CHECK(std::memcmp(&want_min, &ca.nodes[i].hinge_min[a], 4) == 0);
                CHECK(std::memcmp(&want_max, &ca.nodes[i].hinge_max[a], 4) == 0);
            }
        }
    }
}

// 默认预设文件：裙摆带径向铰链与 X5，头发带 X5；导出再载入往返不变；构建的裙摆限位非对称
TEST(default_presets_file_roundtrip_and_values) {
    rs::Ctx x;
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    size_t need = 0;
    CHECK(miyura_rig_export_presets(x.c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::string a(need + 1, '\0');
    CHECK(miyura_rig_export_presets(x.c, a.data(), a.size(), &need) == MIYURA_RIG_OK);
    a.resize(need);
    CHECK(a.find("\"hinge_radial\":{\"inward\":0.015,\"outward\":0.85,\"tangent\":0.35}") != std::string::npos);
    CHECK(a.find("\"short_chain\":{\"max_nodes\":3,\"first\":0.7,\"rest\":0.35}") != std::string::npos);
    CHECK(a.find("\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.11,\"min_halfwidth\":0.04,\"max_halfwidth\":0.22}") != std::string::npos);
    CHECK(a.find("\"stiffness_profile\":{\"k_root\":0.55,\"k_mid\":0.05,\"k_curl\":0.2,\"curl_lo\":0.26,\"curl_hi\":0.49,\"ref_seg_length\":0.09}") != std::string::npos);  // 默认马尾带 ref_seg_length
    CHECK(a.find("\"collision_margin\":0.01") != std::string::npos);
    CHECK(a.find("\"collision_margin\":0.008") != std::string::npos);
    CHECK(a.find("\"collision_margin\":0.004") != std::string::npos);
    rs::Ctx y;
    y.load_presets(a);
    size_t need2 = 0;
    CHECK(miyura_rig_export_presets(y.c, nullptr, 0, &need2) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && need2 == need);
    std::string b(need2 + 1, '\0');
    CHECK(miyura_rig_export_presets(y.c, b.data(), b.size(), &need2) == MIYURA_RIG_OK);
    b.resize(need2);
    CHECK(a == b);
    // 裙摆 stiffness = 0.08；X5 跟随比例：裙摆 0.55、头发 0.40
    float v = 0;
    uint32_t cnt = 0, fl = 0;
    CHECK(miyura_rig_get_preset_param(x.c, 0, "stiffness", 9, &v, 1, &cnt, &fl) == MIYURA_RIG_OK && v == 0.08f);
    CHECK(miyura_rig_get_preset_param(x.c, 0, "x5.translation_ratio", 20, &v, 1, &cnt, &fl) == MIYURA_RIG_OK && v == 0.55f);
    CHECK(miyura_rig_get_preset_param(x.c, 1, "x5.translation_ratio", 20, &v, 1, &cnt, &fl) == MIYURA_RIG_OK && v == 0.4f);
}

// 载入校验：未知键、范围、顺序
TEST(hinge_blocks_validation) {
    rs::Ctx x;
    MiyuraRigError e = new_err();
    auto bad = [&](const std::string& extra) {
        const std::string j = preset_json(preset("p", 0.2, extra));
        return miyura_rig_load_presets(x.c, j.data(), j.size(), &e) != MIYURA_RIG_OK;
    };
    CHECK(bad(",\"hinge_radial\":{\"inward\":-0.1,\"outward\":0.85,\"tangent\":0.35}"));
    CHECK(bad(",\"hinge_radial\":{\"inward\":0.1,\"outward\":0.85}"));
    CHECK(bad(",\"hinge_radial\":{\"inward\":0.1,\"outward\":0.85,\"tangent\":0.3,\"x\":1}"));
    CHECK(bad(",\"hinge_curvature\":{\"ref_length\":0,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.12,\"max_halfwidth\":0.45,"
              "\"chain_min_total\":1,\"node_cap\":0.6}"));
    CHECK(bad(",\"hinge_curvature\":{\"ref_length\":0.035,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.5,\"max_halfwidth\":0.45,"
              "\"chain_min_total\":1,\"node_cap\":0.6}"));
    CHECK(!bad(",\"hinge_curvature\":{\"ref_length\":0.035,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.12,\"max_halfwidth\":0.45,"
               "\"chain_min_total\":1,\"node_cap\":0.6,\"short_chain\":{\"max_nodes\":3,\"first\":0.7,\"rest\":0.35}}"));
    // curl_protect 校验
    CHECK(bad(",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,\"max_halfwidth\":0.28,"
              "\"chain_min_total\":1,\"node_cap\":0.6,\"curl_protect\":{\"min_angle\":-0.1,\"ratio\":0.32,\"min_halfwidth\":0.1,\"max_halfwidth\":0.22}}"));
    CHECK(bad(",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,\"max_halfwidth\":0.28,"
              "\"chain_min_total\":1,\"node_cap\":0.6,\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.32,\"min_halfwidth\":0.25,\"max_halfwidth\":0.22}}"));
    CHECK(bad(",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,\"max_halfwidth\":0.28,"
              "\"chain_min_total\":1,\"node_cap\":0.6,\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.32,\"min_halfwidth\":0.1}}"));
    CHECK(!bad(",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,\"max_halfwidth\":0.28,"
               "\"chain_min_total\":1,\"node_cap\":0.6,\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.32,\"min_halfwidth\":0.1,\"max_halfwidth\":0.22}}"));
}

// 新曲率斜率（0.040 rad/cm）、max_halfwidth 0.28 与静止卷曲保护（>= 0.26 rad -> clamp(0.32*theta, 0.10, 0.22)）
TEST(w4b_curl_protect_and_capped_curvature) {
    const std::string hc =
        ",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,"
        "\"max_halfwidth\":0.28,\"chain_min_total\":1.0,\"node_cap\":0.6,"
        "\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.32,\"min_halfwidth\":0.1,\"max_halfwidth\":0.22}}";
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(preset("ponytail", 0.2, hc)));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 6 骨（7 节点）：前 4 骨几乎笔直（0.08 m 长节 -> 封顶 0.28；0.035 m 密节 -> 0.14），后两关节折角 0.443 rad (25.4°) 与 0.555 rad (31.8°)
    const double segs[6] = {0.035, 0.08, 0.08, 0.08, 0.08, 0.08};
    const double bends[6] = {0.0, 0.05, 0.05, 0.05, 0.443, 0.555};
    double h[3] = {0.1, 1.5, 0.0}, ang = 0.0;
    int p = head;
    std::vector<uint32_t> cand;
    for (int k = 0; k < 6; ++k) {
        ang += bends[k];
        const double d[3] = {std::sin(ang), -std::cos(ang), 0.0};
        p = s.add_dir(("ponytail_" + std::to_string(k)).c_str(), p, h, d, segs[k]);
        cand.push_back(static_cast<uint32_t>(p));
        for (int c = 0; c < 3; ++c) h[c] += d[c] * segs[k];
    }
    x.skeleton(s);
    x.candidates(cand);
    x.discover_group();
    CHECK(x.chain_count() == 1);
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    const MiyuraChainDesc& cd = model_of(x.c)->chains[0];
    CHECK(cd.node_count == 7);
    auto hw_of = [&](uint32_t node_idx) { return 0.5f * (cd.nodes[node_idx - 1].hinge_max[0] - cd.nodes[node_idx - 1].hinge_min[0]); };
    CHECK(std::fabs(hw_of(1) - 0.14f) < 1e-5f);          // 3.5 cm 密节 = 0.14
    CHECK(std::fabs(hw_of(2) - 0.28f) < 1e-5f);          // 8 cm 长节且无卷曲 = 封顶 0.28
    CHECK(std::fabs(hw_of(5) - 0.32f * 0.443f) < 1e-3f); // 25.4° 卷曲节 -> ~0.1418 rad (8.1°)
    CHECK(std::fabs(hw_of(6) - 0.32f * 0.555f) < 1e-3f); // 31.8° 卷曲节 -> ~0.1776 rad (10.2°)
}

// stiffness_profile 驱动 X1 逐节点刚度曲线（根部托举、中段柔顺、卷曲定型）及显式 x1 优先
TEST(w4c_x1_stiffness_profile) {
    const std::string sp = ",\"stiffness_profile\":{\"k_root\":0.55,\"k_mid\":0.05,\"k_curl\":0.3,\"curl_lo\":0.21,\"curl_hi\":0.49}";
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(preset("ponytail", 0.2, sp, 0.004, 0.05)));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const double bends[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.55};  // 末节静止折角 0.55 > 0.49 -> smoothstep = 1
    double h[3] = {0.1, 1.5, 0.0}, ang = 0.0;
    int p = head;
    std::vector<uint32_t> cand;
    for (int k = 0; k < 6; ++k) {
        ang += bends[k];
        const double d[3] = {std::sin(ang), -std::cos(ang), 0.0};
        p = s.add_dir(("ponytail_" + std::to_string(k)).c_str(), p, h, d, 0.08);
        cand.push_back(static_cast<uint32_t>(p));
        for (int c = 0; c < 3; ++c) h[c] += d[c] * 0.08;
    }
    x.skeleton(s);
    x.candidates(cand);
    x.discover_group();
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    uint32_t ids[4] = {};
    size_t n_ext = 0;
    CHECK(miyura_rig_get_model_extensions(x.c, ids, 4, &n_ext) == MIYURA_RIG_OK && n_ext == 1 && ids[0] == 1u);
    const auto& blk = x.c->model.built->ext_blocks[0];
    CHECK(blk.id == 1 && blk.bytes.size() == 16 + 12 * 6);
    float sc[6] = {};
    std::memcpy(sc, blk.bytes.data() + 16, sizeof sc);
    // 根节 u=0: k=0.60 -> scale=12；中后直节 u=4/5: k=0.55*(0.2)^3.5+0.05 ≈ 0.052 -> scale≈1.04；末卷曲节 u=1, bend=0.55: k=0.35 -> scale=7
    CHECK(std::fabs(sc[0] - 12.0f) < 1e-4f);
    CHECK(sc[4] > 1.0f && sc[4] < 1.1f);
    CHECK(std::fabs(sc[5] - 7.0f) < 1e-4f);
    // 校验非法 curl_hi <= curl_lo
    MiyuraRigError e = new_err();
    const std::string bad_j = preset_json(preset("p", 0.2, ",\"stiffness_profile\":{\"k_root\":0.55,\"k_mid\":0.05,\"k_curl\":0.3,\"curl_lo\":0.49,\"curl_hi\":0.21}"));
    CHECK(miyura_rig_load_presets(x.c, bad_j.data(), bad_j.size(), &e) != MIYURA_RIG_OK);
}

// collision_margin 先外扩、后静止间隙截断，且反复 select_colliders 幂等
TEST(w4d_collision_margin_expand_then_clamp_idempotent) {
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(preset("ponytail", 0.2, ",\"collision_margin\":0.01")));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 2 骨链（3 节点）：节点 0 在 (0.1,1.5,0)，节点 1 在 (0.1,1.4,0)，节点 2 在 (0.1,1.3,0)
    const int b0 = s.add("ponytail_0", head, 0.1, 1.5, 0, 0.1, 1.4, 0);
    const int b1 = s.add("ponytail_1", b0, 0.1, 1.4, 0, 0.1, 1.3, 0);
    x.skeleton(s);
    x.candidates({static_cast<uint32_t>(b0), static_cast<uint32_t>(b1)});
    x.discover_group();
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    // 在节点 1 左侧放一个静态球：球心 (-0.015, 1.4, 0)，半径 0.09 -> 距节点 1 表面间隙 = 0.115 - 0.09 = 0.025 m
    // 节点 1 曲线半径 0.02 + margin 0.01 = 0.030 > 0.025 -> 应被截到 0.024 m；节点 2 远离球 -> 保留完整 0.030 m
    MiyuraRigColliderPrim prim{};
    prim.shape = MIYURA_RIG_SHAPE_SPHERE;
    prim.bone_a = static_cast<uint32_t>(head);
    prim.bone_b = MIYURA_RIG_BONE_NONE;
    prim.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    prim.radius = 0.09;
    // head 局部系：+X 沿 (0,1,0)，+Y 沿 (-1,0,0) 或 +Z；直接挂 ref（ref 的 +X 沿 +Y，平移 (0,0,0)）
    prim.bone_a = 0;
    // 用 bone_matrix(ref): x=(0,1,0), h=(0,0,1), z=(1,0,0), y=(0,0,-1) -> 世界 (-0.015, 1.4, 0) = 局部 (1.4, 0, -0.015)
    prim.point_a[0] = 1.4;
    prim.point_a[1] = 0.0;
    prim.point_a[2] = -0.015;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_collider_prims(x.c, &prim, 1, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    const float r1_a = model_of(x.c)->chains[0].nodes[0].collision_radius;
    const float r2_a = model_of(x.c)->chains[0].nodes[1].collision_radius;
    CHECK(std::fabs(r1_a - 0.024f) < 5e-4f);  // 间隙 0.025 - 0.001 = 0.024
    CHECK(std::fabs(r2_a - 0.030f) < 1e-6f);  // 0.02 + 0.01 = 0.030
    // 再次 select_colliders 必须逐位幂等
    CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    CHECK(model_of(x.c)->chains[0].nodes[0].collision_radius == r1_a);
    CHECK(model_of(x.c)->chains[0].nodes[1].collision_radius == r2_a);
}

// 短链 (N=2,3,4) 无除零/无下溢；长链 (N=26) 中段拱 (i < N-6) 与高折角 (>0.79 rad) 均不触发 curl_protect 与 k_curl，
// 边界节点 i == N - 6 精确触发两者，且刚度按 (1-u)^5 衰减。
TEST(w5_distal_curl_scope_short_chains_and_p5_decay) {
    const std::string extra =
        ",\"hinge_curvature\":{\"ref_length\":0.05,\"apply_max_halfwidth\":0.45,\"min_halfwidth\":0.14,"
        "\"max_halfwidth\":0.22,\"chain_min_total\":1.0,\"node_cap\":0.6,"
        "\"curl_protect\":{\"min_angle\":0.26,\"ratio\":0.11,\"min_halfwidth\":0.04,\"max_halfwidth\":0.22}},"
        "\"stiffness_profile\":{\"k_root\":0.55,\"k_mid\":0.05,\"k_curl\":0.2,\"curl_lo\":0.26,\"curl_hi\":0.49}";

    // (a) 短链 N = 2, 3, 4（1, 2, 3 骨）无除零、无下溢、输出有限
    for (int bones : {1, 2, 3}) {
        rs::Ctx x;
        rs::Synth s;
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(preset_json(preset("ponytail", 0.2, extra, 0.004, 0.05)));
        s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        double h[3] = {0.1, 1.5, 0.0}, ang = 0.0;
        int p = head;
        std::vector<uint32_t> cand;
        for (int k = 0; k < bones; ++k) {
            if (k > 0) ang += 0.45;
            const double d[3] = {std::sin(ang), -std::cos(ang), 0.0};
            p = s.add_dir(("ponytail_" + std::to_string(k)).c_str(), p, h, d, 0.06);
            cand.push_back(static_cast<uint32_t>(p));
            for (int c = 0; c < 3; ++c) h[c] += d[c] * 0.06;
        }
        x.skeleton(s);
        x.candidates(cand);
        x.discover_group();
        CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
        CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
        CHECK(build(x.c));
        const MiyuraChainDesc& cd = model_of(x.c)->chains[0];
        CHECK(cd.node_count == static_cast<uint32_t>(bones + 1));
        for (uint32_t i = 0; i + 1 < cd.node_count; ++i) {
            CHECK(std::isfinite(cd.nodes[i].hinge_min[0]) && std::isfinite(cd.nodes[i].hinge_max[0]));
            CHECK(cd.nodes[i].hinge_min[0] <= cd.nodes[i].hinge_max[0]);
        }
        const auto& blk = x.c->model.built->ext_blocks[0];
        CHECK(blk.id == 1 && blk.bytes.size() == 16 + 12 * static_cast<size_t>(bones));
        for (int i = 0; i < bones; ++i) {
            float sc = 0.0f;
            std::memcpy(&sc, blk.bytes.data() + 16 + 4 * static_cast<size_t>(i), 4);
            CHECK(std::isfinite(sc) && sc >= 0.0f && sc <= 1000.0f);
        }
    }

    // (b) 长链 N = 26（25 骨，distal_start = 20）：
    //   - i = 5 (< 20): 中段拱 bend = 0.50 rad -> 不触发 curl_protect（保留 0.22），不触发 k_curl
    //   - i = 20 (== N - 6 边界): bend = 0.443 rad (25.4°) -> 精确触发 curl_protect (~0.0665 rad) 与 k_curl
    //   - i = 23 (>= 20): 高折角 bend = 0.95 rad (> 0.79 rad) -> 不触发 curl_protect（保留 0.22），不触发 k_curl
    constexpr int kBones = 25;
    rs::Ctx x;
    rs::Synth s;
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(preset_json(preset("ponytail", 0.2, extra, 0.004, 0.05)));
    s.add("ref", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = s.add("head", 0, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    double h[3] = {0.1, 1.5, 0.0}, ang = 0.0;
    int p = head;
    std::vector<uint32_t> cand;
    for (int k = 0; k < kBones; ++k) {
        // 节点 i = k + 1 的折角是第 k 骨相对第 k-1 骨的转角
        if (k == 4) ang += 0.50;         // node i = 5 (< distal_start = 20)
        else if (k == 19) ang += 0.443;  // node i = 20 (== distal_start = N - 6)
        else if (k == 22) ang += 0.95;   // node i = 23 (> 0.79 rad)
        const double d[3] = {std::sin(ang), -std::cos(ang), 0.0};
        p = s.add_dir(("ponytail_" + std::to_string(k)).c_str(), p, h, d, 0.08);
        cand.push_back(static_cast<uint32_t>(p));
        for (int c = 0; c < 3; ++c) h[c] += d[c] * 0.08;
    }
    x.skeleton(s);
    x.candidates(cand);
    x.discover_group();
    CHECK(miyura_rig_set_chain_preset(x.c, 0, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(x.c) == MIYURA_RIG_OK);
    CHECK(build(x.c));
    const MiyuraChainDesc& cd = model_of(x.c)->chains[0];
    CHECK(cd.node_count == 26);
    auto hw_of = [&](uint32_t node_idx) {
        return 0.5f * (cd.nodes[node_idx - 1].hinge_max[0] - cd.nodes[node_idx - 1].hinge_min[0]);
    };
    // 8 cm 节无 curl_protect 时曲率半宽封顶为 0.22
    CHECK(std::fabs(hw_of(5) - 0.22f) < 1e-5f);          // 中段拱 i=5 < 20：不触发 curl_protect
    CHECK(std::fabs(hw_of(20) - 0.11f * 0.443f) < 1e-3f); // 边界 i=20 == N-6：精确触发 curl_protect (~0.0487)
    CHECK(std::fabs(hw_of(23) - 0.22f) < 1e-5f);          // 高折角 i=23 (0.95 > 0.79)：不触发 curl_protect

    // X1 刚度检查：(1-u)^5 衰减 + 仅 i=20 触发 k_curl
    const auto& blk = x.c->model.built->ext_blocks[0];
    CHECK(blk.id == 1 && blk.bytes.size() == 16 + 12 * kBones);
    auto k_of = [&](uint32_t node_idx) {
        float sc = 0.0f;
        std::memcpy(&sc, blk.bytes.data() + 16 + 4 * static_cast<size_t>(node_idx - 1), 4);
        return sc * 0.05f;
    };
    const float u5 = 4.0f / 24.0f;
    const float om5 = 1.0f - u5;
    const float want_k5 = 0.55f * (om5 * om5 * om5 * om5 * om5) + 0.05f;
    CHECK(std::fabs(k_of(5) - want_k5) < 1e-4f);   // 中段拱不加 k_curl，且精确符合 (1-u)^5
    const float u20 = 19.0f / 24.0f;
    const float om20 = 1.0f - u20;
    const float base_k20 = 0.55f * (om20 * om20 * om20 * om20 * om20) + 0.05f;
    CHECK(k_of(20) > base_k20 + 0.10f);            // 边界 i=20 触发 k_curl (smoothstep(0.26, 0.49, 0.443) ≈ 0.89 -> +0.178)
    const float u23 = 22.0f / 24.0f;
    const float om23 = 1.0f - u23;
    const float want_k23 = 0.55f * (om23 * om23 * om23 * om23 * om23) + 0.05f;
    CHECK(std::fabs(k_of(23) - want_k23) < 1e-4f); // 高折角 > 0.79 不触发 k_curl
}

TFW_MAIN()
