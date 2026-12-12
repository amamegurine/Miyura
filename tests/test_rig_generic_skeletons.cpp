// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// [T7] 通用 FBX 骨架合成验证：5 类通用命名骨架 + 合成蒙皮，走 rig 完整流程
//   set_skin -> suggest -> discover -> group -> fit -> select -> preflight -> build，零配置一次通过。
//   1. Mixamo 风格：Hips/Spine/Spine1/Spine2/Neck/Head、四肢、每手 15 根指骨，披风 3 条 + 马尾 1 条；
//   2. VRM 风格：胸骨对（各 2 节）、裙环 8 条、发束 6 条，另加一对双马尾；
//   3. UE5 / Rigify 风格：upperarm / thigh / lowerarm 扭转骨、IK 极向量空骨、root 与 ik_hand_root 控制器链；
//   4. 全默认名 Bone.###：粗模角色 + 1 节长刀鞘 + 4 节粗发；
//   5. 纯静态道具（塔 / 旗杆）：无人形，0 条链。
// 每类断言：四肢 / 手指 / 扭转骨 / 控制器都不进任何发现的链；披风 / 马尾 / 裙 / 发 / 胸被构建并拿到正确预设；刀鞘 = 饰品。
// 1 与 3 另做一次“骨名全改成 bone_###”的去名对照，类别、链与预设逐项一致（判据不依赖骨名）。
#include <cmath>
#include <cstdio>
#include <set>
#include <string>
#include <vector>

#include "context.h"
#include "rig_synth.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

enum class Style { Mixamo, Vrm, Ue, Default };

// 合成骨架 + 蒙皮。anon = true 时骨名全部改成 bone_###（去名对照）；Style::Default 一律用 Blender 默认名 Bone.###。
struct Gen {
    rs::Synth s;
    std::vector<double> pos;
    std::vector<uint32_t> prim;
    std::vector<int> sec;  // 每顶点的第二蒙皮骨（-1 无）：面部骨与头骨混合蒙皮（0.4 / 0.6）
    bool anon = false, deform = true;
    Style style = Style::Mixamo;

    std::string name_of(const std::string& base) const {
        char b[32];
        if (style == Style::Default) {
            std::snprintf(b, sizeof b, "Bone.%03d", static_cast<int>(s.bones.size()));
            return b;
        }
        if (anon) {
            std::snprintf(b, sizeof b, "bone_%03d", static_cast<int>(s.bones.size()));
            return b;
        }
        return base;
    }
    // 沿 头->尾 在周围撒 n 个顶点（半径 r）；n = 0：无蒙皮
    int add(const std::string& base, int parent, const double h[3], const double t[3], double r, int n) {
        const int b = s.add(name_of(base).c_str(), parent, h[0], h[1], h[2], t[0], t[1], t[2],
                            deform && n > 0 ? MIYURA_RIG_BONE_IS_DEFORM : 0u);
        for (int i = 0; i < n; ++i) {
            const double u = (i + 0.5) / n, a = 2.4 * i;
            pos.push_back(h[0] + u * (t[0] - h[0]) + r * std::cos(a));
            pos.push_back(h[1] + u * (t[1] - h[1]));
            pos.push_back(h[2] + u * (t[2] - h[2]) + r * std::sin(a));
            prim.push_back(static_cast<uint32_t>(b));
            sec.push_back(-1);
        }
        return b;
    }
    int add(const std::string& base, int parent, double hx, double hy, double hz, double tx, double ty, double tz, double r, int n) {
        const double h[3] = {hx, hy, hz}, t[3] = {tx, ty, tz};
        return add(base, parent, h, t, r, n);
    }
    // 球状点云（眼 / 胸）
    void ball(int b, const double* c, double r, int n, int mix = -1) {
        const double ga = kPi * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < n; ++i) {
            const double y = 1.0 - 2.0 * (i + 0.5) / n, rr = std::sqrt(1.0 - y * y), a = ga * i;
            pos.push_back(c[0] + r * rr * std::cos(a));
            pos.push_back(c[1] + r * y);
            pos.push_back(c[2] + r * rr * std::sin(a));
            prim.push_back(static_cast<uint32_t>(b));
            sec.push_back(mix);
        }
    }
    // 沿给定路径依次接 k 根骨（每根长 len，方向 d，起点 h），返回各骨下标
    std::vector<int> strand(const std::string& base, int parent, double h0[3], const double d[3], double len, int k, double r, int n) {
        std::vector<int> out;
        double h[3] = {h0[0], h0[1], h0[2]};
        const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
        int p = parent;
        for (int i = 0; i < k; ++i) {
            const double t[3] = {h[0] + d[0] / dl * len, h[1] + d[1] / dl * len, h[2] + d[2] / dl * len};
            p = add(base + "_" + std::to_string(i + 1), p, h, t, r, n);
            out.push_back(p);
            h[0] = t[0];
            h[1] = t[1];
            h[2] = t[2];
        }
        return out;
    }
};

// 预期：一组“应成为物理链”的骨（每个子数组 = 一条链）及其预设名；以及“不得进任何链”的骨
struct Expect {
    std::vector<std::vector<int>> chains;
    std::vector<std::string> preset;
    std::set<int> forbid;
    void want(const std::vector<int>& bones, const char* p) {
        chains.push_back(bones);
        preset.push_back(p);
    }
};

struct Human {
    int root = -1, hips = -1, head = -1, chest = -1;
};

// 人形躯干 + 四肢 + 手指 + 脚趾；风格决定骨名与是否带扭转骨 / 控制器。所有非次级骨登记到 ex.forbid。
Human build_human(Gen& g, Expect& ex, bool eyes) {
    const Style st = g.style;
    auto N = [&](const char* mx, const char* vrm, const char* ue) -> std::string {
        return st == Style::Mixamo ? mx : st == Style::Vrm ? vrm : ue;
    };
    auto F = [&](int b) {
        ex.forbid.insert(b);
        return b;
    };
    Human hu;
    int parent = -1;
    if (st == Style::Ue) {
        hu.root = F(g.add("root", -1, 0, 0, 0, 0, 0.1, 0, 0, 0));  // 控制器链的根：零蒙皮
        parent = hu.root;
    }
    hu.hips = F(g.add(N("Hips", "Hips", "pelvis"), parent, 0, 0.95, 0, 0, 1.1, 0, 0.09, 60));
    int sp = F(g.add(N("Spine", "Spine", "spine_01"), hu.hips, 0, 1.1, 0, 0, 1.2, 0, 0.09, 60));
    if (st == Style::Ue) {
        sp = F(g.add("spine_02", sp, 0, 1.2, 0, 0, 1.28, 0, 0.09, 60));
        sp = F(g.add("spine_03", sp, 0, 1.28, 0, 0, 1.36, 0, 0.1, 60));
        sp = F(g.add("spine_04", sp, 0, 1.36, 0, 0, 1.42, 0, 0.1, 60));
        sp = F(g.add("spine_05", sp, 0, 1.42, 0, 0, 1.46, 0, 0.1, 60));
    } else if (st == Style::Vrm) {
        sp = F(g.add("Chest", sp, 0, 1.2, 0, 0, 1.3, 0, 0.1, 60));
        sp = F(g.add("UpperChest", sp, 0, 1.3, 0, 0, 1.46, 0, 0.1, 60));
    } else {
        sp = F(g.add("Spine1", sp, 0, 1.2, 0, 0, 1.3, 0, 0.1, 60));
        sp = F(g.add("Spine2", sp, 0, 1.3, 0, 0, 1.46, 0, 0.1, 60));
    }
    hu.chest = sp;
    const int neck = F(g.add(N("Neck", "Neck", "neck_01"), sp, 0, 1.46, 0, 0, 1.56, 0, 0.04, 40));
    hu.head = F(g.add(N("Head", "Head", "head"), neck, 0, 1.56, 0, 0, 1.72, 0, 0.09, 80));
    if (eyes)
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0, ec[3] = {sg * 0.03, 1.64, 0.08};
            const int e = F(g.add(si == 0 ? "LeftEye" : "RightEye", hu.head, ec[0], ec[1], ec[2], ec[0], ec[1], ec[2] + 0.02, 0, 0));
            g.ball(e, ec, 0.012, 14, hu.head);
        }
    for (int si = 0; si < 2; ++si) {
        const double sg = si == 0 ? 1.0 : -1.0;
        const char* sd = si == 0 ? "L" : "R";
        const std::string S = sd;
        const std::string Sl = si == 0 ? "_l" : "_r";
        auto SN = [&](const char* mx, const char* vrm, const char* ue) {  // Mixamo / VRM：Left 前缀换 Right；UE：_l / _r 后缀
            std::string n = N(mx, vrm, ue);
            if (st == Style::Ue) return n + Sl;
            return si == 0 ? n : "Right" + n.substr(4);
        };
        const int th = F(g.add(SN("LeftUpLeg", "LeftUpperLeg", "thigh"), hu.hips, sg * 0.09, 0.92, 0, sg * 0.09, 0.5, 0, 0.07, 60));
        const int sh = F(g.add(SN("LeftLeg", "LeftLowerLeg", "calf"), th, sg * 0.09, 0.5, 0, sg * 0.09, 0.08, 0, 0.05, 60));
        const int ft = F(g.add(SN("LeftFoot", "LeftFoot", "foot"), sh, sg * 0.09, 0.08, 0, sg * 0.09, 0.03, 0.15, 0.04, 40));
        F(g.add(SN("LeftToeBase", "LeftToes", "ball"), ft, sg * 0.09, 0.03, 0.15, sg * 0.09, 0.02, 0.25, 0.03, 15));
        const int cl = F(g.add(SN("LeftShoulder", "LeftShoulder", "clavicle"), sp, sg * 0.03, 1.42, 0, sg * 0.17, 1.42, 0, 0.04, 40));
        const int ua = F(g.add(SN("LeftArm", "LeftUpperArm", "upperarm"), cl, sg * 0.17, 1.42, 0, sg * 0.45, 1.42, 0, 0.05, 60));
        const int fa = F(g.add(SN("LeftForeArm", "LeftLowerArm", "lowerarm"), ua, sg * 0.45, 1.42, 0, sg * 0.72, 1.42, 0, 0.04, 60));
        const int hd = F(g.add(SN("LeftHand", "LeftHand", "hand"), fa, sg * 0.72, 1.42, 0, sg * 0.82, 1.42, 0, 0.04, 40));
        // 15 根指骨：5 指 x 3 节
        for (int f = 0; f < 5; ++f) {
            const double z = (f - 2) * 0.02;
            double h[3] = {sg * 0.82, 1.42, z};
            const double d[3] = {sg, 0, 0};
            for (int id : g.strand("finger" + std::to_string(f) + S, hd, h, d, 0.024, 3, 0.008, 6)) F(id);
        }
        if (st == Style::Ue) {  // 扭转骨：上臂 x2、前臂 x1、大腿 x2、小腿 x1（均挂在肢体骨上，沿肢体轴线）
            F(g.add("upperarm_twist_01" + Sl, ua, sg * 0.28, 1.42, 0, sg * 0.34, 1.42, 0, 0.05, 15));
            F(g.add("upperarm_twist_02" + Sl, ua, sg * 0.36, 1.42, 0, sg * 0.42, 1.42, 0, 0.05, 15));
            F(g.add("lowerarm_twist_01" + Sl, fa, sg * 0.55, 1.42, 0, sg * 0.61, 1.42, 0, 0.04, 15));
            F(g.add("thigh_twist_01" + Sl, th, sg * 0.09, 0.82, 0, sg * 0.09, 0.76, 0, 0.07, 15));
            F(g.add("thigh_twist_02" + Sl, th, sg * 0.09, 0.68, 0, sg * 0.09, 0.62, 0, 0.07, 15));
            F(g.add("calf_twist_01" + Sl, sh, sg * 0.09, 0.30, 0, sg * 0.09, 0.24, 0, 0.05, 15));
        }
    }
    return hu;
}

// 流程结果（去名对照用）
struct Result {
    std::vector<uint8_t> cls;
    std::vector<std::vector<uint32_t>> chain_bones;
    std::vector<std::string> preset;
    std::vector<int32_t> built;  // 发现序 -> 模型链下标（被跳过为 -1）
    uint32_t model_chains = 0;
    bool human = false;
    bool operator==(const Result& o) const {
        return cls == o.cls && chain_bones == o.chain_bones && preset == o.preset && built == o.built && model_chains == o.model_chains &&
               human == o.human;
    }
};

// 零配置全流程：set_skin -> suggest -> discover -> group -> fit -> select -> preflight -> build
Result run(Gen& g, rs::Ctx& x) {
    x.conv_identity();
    x.load_rules_file();
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    x.skeleton(g.s);
    std::vector<uint32_t> off{0}, wb;
    std::vector<float> wt;
    for (size_t v = 0; v < g.prim.size(); ++v) {
        wb.push_back(g.prim[v]);
        wt.push_back(g.sec[v] >= 0 ? 0.4f : 1.0f);
        if (g.sec[v] >= 0) {
            wb.push_back(static_cast<uint32_t>(g.sec[v]));
            wt.push_back(0.6f);
        }
        off.push_back(static_cast<uint32_t>(wb.size()));
    }
    MiyuraRigMeshFitInput in{};
    in.struct_size = sizeof in;
    in.vertex_count = static_cast<uint32_t>(g.prim.size());
    in.positions = g.pos.data();
    in.weight_offsets = off.data();
    in.weight_bones = wb.data();
    in.weights = wt.data();
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(x.c, &in, &e) == MIYURA_RIG_OK);
    x.accept_suggestions();
    x.discover_group();
    if (x.chain_count() == 0) {  // 没有链：核心不接受空模型（EMPTY_VALUE），宿主应在这之前就看到 0 条链
        e = new_err();
        MiyuraRigBuildOptions b0{};
        b0.struct_size = sizeof b0;
        CHECK(miyura_rig_build_model(x.c, &b0, &e) != MIYURA_RIG_OK);
        Result r0;
        r0.cls = x.c->model.bone_class.cls;
        r0.human = x.c->model.frame.human;
        return r0;
    }
    e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(x.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    e = new_err();
    CHECK(miyura_rig_select_colliders(x.c, &so, &e) == MIYURA_RIG_OK);
    e = new_err();
    CHECK(miyura_rig_run_preflight(x.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    e = new_err();
    const MiyuraRigStatus bs = miyura_rig_build_model(x.c, &bo, &e);
    if (bs != MIYURA_RIG_OK) std::fprintf(stderr, "    build_model status %d code %u: %s\n", bs, e.code, e.message);
    CHECK(bs == MIYURA_RIG_OK);

    Result r;
    r.cls = x.c->model.bone_class.cls;
    r.human = x.c->model.frame.human;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(x.c, &mc) == MIYURA_RIG_OK);
    r.model_chains = mc.built_chain_count;
    for (uint32_t i = 0; i < x.chain_count(); ++i) {
        const MiyuraRigChainInfo ci = x.info(i);
        r.chain_bones.push_back(x.bones_of(i));
        r.preset.push_back(ci.preset_index >= 0 ? x.c->presets.presets[static_cast<size_t>(ci.preset_index)].name : std::string("-"));
        r.built.push_back(ci.skip_reason == MIYURA_RIG_SKIP_NONE ? ci.model_chain : -1);
    }
    return r;
}

// 逐条核对预期
void verify(const Result& r, const Expect& ex) {
    // 1. 任何发现的链（含被跳过的）都不含四肢 / 手指 / 扭转骨 / 控制器
    for (const auto& bones : r.chain_bones)
        for (uint32_t b : bones) CHECK(ex.forbid.count(static_cast<int>(b)) == 0);
    // 2. 每个预期的次级链：其全部骨在同一条已构建链里，预设类别正确
    for (size_t k = 0; k < ex.chains.size(); ++k) {
        int found = -1;
        for (size_t c = 0; c < r.chain_bones.size(); ++c)
            for (uint32_t b : r.chain_bones[c])
                if (static_cast<int>(b) == ex.chains[k].front()) found = static_cast<int>(c);
        CHECK(found >= 0);
        if (found < 0) continue;
        CHECK(r.built[static_cast<size_t>(found)] >= 0);
        if (r.preset[static_cast<size_t>(found)] != ex.preset[k])
            std::fprintf(stderr, "    chain root bone %d (nodes %zu): preset %s, want %s\n", ex.chains[k].front(),
                         r.chain_bones[static_cast<size_t>(found)].size(), r.preset[static_cast<size_t>(found)].c_str(), ex.preset[k].c_str());
        CHECK(r.preset[static_cast<size_t>(found)] == ex.preset[k]);
        std::set<uint32_t> in_chain(r.chain_bones[static_cast<size_t>(found)].begin(), r.chain_bones[static_cast<size_t>(found)].end());
        for (int b : ex.chains[k]) CHECK(in_chain.count(static_cast<uint32_t>(b)) == 1);
    }
    // 3. 链总数 = 预期次级链数（没有多余的链）
    CHECK(r.chain_bones.size() == ex.chains.size());
    CHECK(r.model_chains == ex.chains.size());
}

// ① Mixamo 风格 + 披风 3 条 + 马尾 1 条
struct Mixamo {
    Gen g;
    Expect ex;
    explicit Mixamo(bool anon) {
        g.anon = anon;
        g.style = Style::Mixamo;
        const Human hu = build_human(g, ex, false);
        for (int k = 0; k < 3; ++k) {  // 披风：挂在上背，每条 5 节，向下垂到小腿
            double h[3] = {(k - 1) * 0.1, 1.40, -0.12};
            const double d[3] = {0, -1, 0};
            ex.want(g.strand("Flap" + std::to_string(k), hu.chest, h, d, 0.22, 5, 0.02, 12), "long_hair");
        }
        double h[3] = {0, 1.68, -0.09};  // 马尾：1 条，4 节，向后下方
        const double d[3] = {0, -0.6, -0.8};
        ex.want(g.strand("Tuft", hu.head, h, d, 0.1, 4, 0.02, 12), "ponytail");  // 单条居中的马尾（5 节 / 总长 > 0.20 H，同高度带无别的独立发根）：归 ponytail
    }
};

// ② VRM 风格：胸骨对 + 裙环 8 + 发束 6 + 双马尾
struct Vrm {
    Gen g;
    Expect ex;
    explicit Vrm(bool anon) {
        g.anon = anon;
        g.style = Style::Vrm;
        const Human hu = build_human(g, ex, true);
        for (int si = 0; si < 2; ++si) {  // 胸：前胸两侧各 2 节短骨，蒙皮是半径 8 cm 的球
            const double sg = si == 0 ? 1.0 : -1.0;
            const int b1 = g.add("J_Sec_Bust1", hu.chest, sg * 0.07, 1.30, 0.10, sg * 0.07, 1.285, 0.125, 0, 0);
            const int b2 = g.add("J_Sec_Bust2", b1, sg * 0.07, 1.285, 0.125, sg * 0.07, 1.27, 0.15, 0, 0);
            const double c1[3] = {sg * 0.07, 1.30, 0.12}, c2[3] = {sg * 0.07, 1.28, 0.145};
            g.ball(b1, c1, 0.08, 14);
            g.ball(b2, c2, 0.08, 14);
            ex.want({b1, b2}, "breast");
        }
        for (int k = 0; k < 8; ++k) {  // 裙环：8 条，每条 2 节，绕腰一圈
            const double a = 2.0 * kPi * k / 8.0, cx = 0.18 * std::cos(a), cz = 0.18 * std::sin(a);
            const int s1 = g.add("J_Sec_Skirt" + std::to_string(k) + "_1", hu.hips, cx, 0.9, cz, cx * 1.2, 0.65, cz * 1.2, 0.01, 10);
            const int s2 = g.add("J_Sec_Skirt" + std::to_string(k) + "_2", s1, cx * 1.2, 0.65, cz * 1.2, cx * 1.4, 0.45, cz * 1.4, 0.01, 10);
            ex.want({s1, s2}, "skirt");
        }
        for (int k = 0; k < 6; ++k) {  // 发束：6 条，每条 2 节，挂头上
            const double x = (k - 2.5) * 0.04;
            double h[3] = {x, 1.68, -0.09};
            const double d[3] = {0, -1, -0.15};
            ex.want(g.strand("J_Sec_Hair" + std::to_string(k), hu.head, h, d, 0.12, 2, 0.015, 12), "long_hair");
        }
        for (int si = 0; si < 2; ++si) {  // 双马尾：高挂、左右成对、长 0.44 m
            const double sg = si == 0 ? 1.0 : -1.0;
            double h[3] = {sg * 0.12, 1.68, -0.03};
            const double d[3] = {sg * 0.3, -1, -0.2};
            ex.want(g.strand("J_Sec_Twin" + std::to_string(si), hu.head, h, d, 0.11, 4, 0.02, 12), "ponytail");
        }
    }
};

// ③ UE5 / Rigify 风格：扭转骨、IK 极向量空骨、root 与 ik_hand_root 控制器链
struct Ue {
    Gen g;
    Expect ex;
    explicit Ue(bool anon) {
        g.anon = anon;
        g.style = Style::Ue;
        const Human hu = build_human(g, ex, false);
        auto ctrl = [&](const char* nm, int parent, double hx, double hy, double hz, double tx, double ty, double tz) {
            const int b = g.add(nm, parent, hx, hy, hz, tx, ty, tz, 0, 0);
            ex.forbid.insert(b);
            return b;
        };
        const int ikf = ctrl("ik_foot_root", hu.root, 0, 0, 0, 0, 0.05, 0);
        ctrl("ik_foot_l", ikf, 0.09, 0.03, 0, 0.09, 0.03, 0.12);
        ctrl("ik_foot_r", ikf, -0.09, 0.03, 0, -0.09, 0.03, 0.12);
        const int ikh = ctrl("ik_hand_root", hu.root, 0, 0, 0, 0, 0.05, 0);
        const int gun = ctrl("ik_hand_gun", ikh, 0.82, 1.42, 0, 0.92, 1.42, 0);
        ctrl("ik_hand_l", gun, 0.82, 1.42, 0, 0.92, 1.42, 0);
        ctrl("ik_hand_r", gun, -0.82, 1.42, 0, -0.92, 1.42, 0);
        // 极向量空骨（零蒙皮、不变形）：膝 / 肘的前方
        ctrl("pole_knee_l", hu.root, 0.09, 0.5, 0.5, 0.09, 0.5, 0.55);
        ctrl("pole_knee_r", hu.root, -0.09, 0.5, 0.5, -0.09, 0.5, 0.55);
        ctrl("pole_elbow_l", hu.root, 0.45, 1.42, -0.5, 0.45, 1.42, -0.55);
        ctrl("pole_elbow_r", hu.root, -0.45, 1.42, -0.5, -0.45, 1.42, -0.55);
        // 次级：裙摆 6 条（裙骨挂在 pelvis 下）+ 左右成对的高挂长发 2 条（几何上是双马尾）
        for (int k = 0; k < 6; ++k) {
            const double a = 2.0 * kPi * k / 6.0, cx = 0.18 * std::cos(a), cz = 0.18 * std::sin(a);
            const int s1 = g.add("skirt_" + std::to_string(k) + "_01", hu.hips, cx, 0.9, cz, cx * 1.2, 0.65, cz * 1.2, 0.01, 10);
            const int s2 = g.add("skirt_" + std::to_string(k) + "_02", s1, cx * 1.2, 0.65, cz * 1.2, cx * 1.4, 0.45, cz * 1.4, 0.01, 10);
            ex.want({s1, s2}, "skirt");
        }
        for (int k = 0; k < 2; ++k) {
            double h[3] = {(k - 0.5) * 0.08, 1.68, -0.09};
            const double d[3] = {0, -1, -0.1};
            ex.want(g.strand("tuft_" + std::to_string(k), hu.head, h, d, 0.1, 4, 0.015, 12), "ponytail");
        }
    }
};

// ④ 全默认名 Bone.###：粗模角色（无手指、无扭转）+ 1 节长刀鞘 + 4 节粗发
struct Rough {
    Gen g;
    Expect ex;
    int sheath = -1;
    Rough() {
        g.style = Style::Default;
        g.deform = false;  // 手工绑定：没有变形标志
        auto F = [&](int b) {
            ex.forbid.insert(b);
            return b;
        };
        const int hips = F(g.add("", -1, 0, 0.95, 0, 0, 1.1, 0, 0.1, 60));
        const int sp = F(g.add("", hips, 0, 1.1, 0, 0, 1.3, 0, 0.1, 60));
        const int ch = F(g.add("", sp, 0, 1.3, 0, 0, 1.46, 0, 0.1, 60));
        const int neck = F(g.add("", ch, 0, 1.46, 0, 0, 1.56, 0, 0.05, 40));
        const int head = F(g.add("", neck, 0, 1.56, 0, 0, 1.72, 0, 0.09, 80));
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            const int th = F(g.add("", hips, sg * 0.09, 0.92, 0, sg * 0.09, 0.5, 0, 0.08, 60));
            const int sh = F(g.add("", th, sg * 0.09, 0.5, 0, sg * 0.09, 0.08, 0, 0.06, 60));
            F(g.add("", sh, sg * 0.09, 0.08, 0, sg * 0.09, 0.03, 0.18, 0.05, 40));
            const int ua = F(g.add("", ch, sg * 0.1, 1.42, 0, sg * 0.45, 1.42, 0, 0.06, 60));
            const int fa = F(g.add("", ua, sg * 0.45, 1.42, 0, sg * 0.72, 1.42, 0, 0.05, 60));
            F(g.add("", fa, sg * 0.72, 1.42, 0, sg * 0.84, 1.42, 0, 0.05, 40));
        }
        // 刀鞘：挂在髋侧，1 节长骨，斜向下
        sheath = g.add("", hips, 0.2, 0.95, 0.04, 0.26, 0.36, 0.1, 0.02, 40);
        ex.want({sheath}, "accessory");
        // 粗发：4 节，从头顶后侧垂下，较粗
        double h[3] = {0, 1.70, -0.07};
        const double d[3] = {0, -1, -0.1};
        ex.want(g.strand("hair", head, h, d, 0.09, 4, 0.035, 20), "ponytail");  // 头顶后侧的单条 4 节长发（5 节 / 0.21 H，同高度带无别的发根）：单条居中马尾
    }
};

// ⑤ 纯静态道具：塔身（5 节主干）+ 4 条旗杆；无人形、无动画
struct Prop {
    Gen g;
    Expect ex;
    Prop() {
        g.style = Style::Default;
        g.deform = false;
        double h[3] = {0, 0, 0};
        const double d[3] = {0, 1, 0};
        const std::vector<int> tower = g.strand("t", -1, h, d, 0.5, 5, 0.3, 40);
        for (int k = 0; k < 4; ++k) {
            const double a = kPi * 0.5 * k, hh[3] = {0.35 * std::cos(a), 2.5, 0.35 * std::sin(a)};
            double h2[3] = {hh[0], hh[1], hh[2]};
            const double dd[3] = {std::cos(a), 0.1, std::sin(a)};
            g.strand("flag" + std::to_string(k), tower.back(), h2, dd, 0.3, 3, 0.02, 12);
        }
    }
};

Result run_case(Gen& g) {
    rs::Ctx x;
    return run(g, x);
}

}  // namespace

TEST(mixamo_style) {
    Mixamo m(false);
    const Result r = run_case(m.g);
    CHECK(r.human);
    verify(r, m.ex);
}

TEST(vrm_style) {
    Vrm m(false);
    const Result r = run_case(m.g);
    CHECK(r.human);
    verify(r, m.ex);
}

TEST(ue5_rigify_style) {
    Ue m(false);
    const Result r = run_case(m.g);
    CHECK(r.human);
    verify(r, m.ex);
}

TEST(default_names_rough_character) {
    Rough m;
    const Result r = run_case(m.g);
    CHECK(r.human);
    verify(r, m.ex);
}

TEST(static_prop_has_no_chains) {
    Prop m;
    const Result r = run_case(m.g);
    CHECK(!r.human);
    CHECK(r.chain_bones.empty());
    CHECK(r.model_chains == 0);
}

// 去名对照：骨名全部改成 bone_###，类别 / 链 / 预设逐项一致，且同样通过全部断言
TEST(stripped_names_mixamo) {
    Mixamo a(false), b(true);
    const Result ra = run_case(a.g), rb = run_case(b.g);
    verify(rb, b.ex);
    CHECK(ra == rb);
}

TEST(stripped_names_ue5) {
    Ue a(false), b(true);
    const Result ra = run_case(a.g), rb = run_case(b.g);
    verify(rb, b.ex);
    CHECK(ra == rb);
}

TEST(stripped_names_vrm) {
    Vrm a(false), b(true);
    const Result ra = run_case(a.g), rb = run_case(b.g);
    verify(rb, b.ex);
    CHECK(ra == rb);
}

// 同一输入两次得到逐位相同的结果
TEST(deterministic) {
    Ue a(false), b(false);
    CHECK(run_case(a.g) == run_case(b.g));
}

TFW_MAIN()
