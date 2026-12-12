// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// [T2] 通用骨架分类（rig/src/classify.cpp）测试，全部使用合成人形骨架 + 合成蒙皮，不看骨名：
//   1. 人形识别：脊柱 / 头 / 双腿 / 双臂 = BODY_MAJOR，手指、扭转骨、面部骨 = BODY_MINOR（宿主为 BODY_MAJOR），
//      IK 控制骨与无蒙皮的根 = NONPHYSICAL，发束 / 裙片 / 胸 = SECONDARY；
//   2. 候选与分组：发束（带零权重挂点）、裙环、胸按几何分类，挂点不进候选；
//   3. 骨名全部是 Bone.### 时，分类与链预设与正常骨名时逐项一致；
//   4. 骨架不是 +Y 向上（例如 -Z 向上）时仍能识别并给出同样的类别；
//   5. 静态道具骨架（无人形）：全部 NONPHYSICAL；有动画标志或通用命名提示时才放行；
//   6. 死枝：蒙皮顶点数 < 3 的子树 = NONPHYSICAL。
#include <cmath>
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

struct Rig {
    rs::Synth s;
    bool named;
    // 每个概念骨的下标（-1 = 无）
    int root = -1, ik = -1, hips = -1, spine = -1, chest = -1, neck = -1, head = -1;
    int thigh[2] = {-1, -1}, shin[2] = {-1, -1}, foot[2] = {-1, -1};
    int clav[2] = {-1, -1}, uarm[2] = {-1, -1}, farm[2] = {-1, -1}, hand[2] = {-1, -1}, finger[2][4] = {{-1, -1, -1, -1}, {-1, -1, -1, -1}};
    int twist[2] = {-1, -1}, eye[2] = {-1, -1}, mouth = -1;
    int hair_mount = -1, hair[3][2] = {{-1, -1}, {-1, -1}, {-1, -1}};
    int skirt[6][2] = {};
    int bust[2] = {-1, -1};
    std::vector<double> pos;
    std::vector<uint32_t> prim;
    std::vector<int> sec;  // 每顶点的第二蒙皮骨（-1 无）：与主骨各占 0.5，用于面部 / 关节过渡骨与身体骨的混合蒙皮
    // 轴映射：宿主坐标 = 体型坐标 (x, y, z) 经此变换。0 = 恒等（+Y 向上）；1 = -Z 向上（体型 y -> 宿主 -z，体型 z -> 宿主 y）
    int axes = 0;

    std::string nm(const char* base) const {
        char b[32];
        std::snprintf(b, sizeof b, "Bone.%03d", static_cast<int>(s.bones.size()));
        return named ? std::string(base) : std::string(b);
    }
    void map(double& /*x*/, double& y, double& z) const {
        if (axes == 1) {
            const double ny = z, nz = -y;
            y = ny;
            z = nz;
        }
    }
    int add(const char* base, int parent, double hx, double hy, double hz, double tx, double ty, double tz) {
        map(hx, hy, hz);
        map(tx, ty, tz);
        static std::vector<std::string> keep;
        keep.push_back(nm(base));
        return s.add(keep.back().c_str(), parent, hx, hy, hz, tx, ty, tz);
    }
    // 在线段周围撒 n 个点（半径 r）
    void verts(int b, const double* h, const double* t, double r, int n) {
        for (int i = 0; i < n; ++i) {
            const double u = (i + 0.5) / n, a = 2.4 * i;
            double x = h[0] + u * (t[0] - h[0]) + r * std::cos(a), y = h[1] + u * (t[1] - h[1]), z = h[2] + u * (t[2] - h[2]) + r * std::sin(a);
            map(x, y, z);
            pos.push_back(x);
            pos.push_back(y);
            pos.push_back(z);
            prim.push_back(static_cast<uint32_t>(b));
            sec.push_back(-1);
        }
    }
    int seg(const char* base, int parent, double hx, double hy, double hz, double tx, double ty, double tz, double r, int n) {
        const int b = add(base, parent, hx, hy, hz, tx, ty, tz);
        if (n > 0) {
            const double h[3] = {hx, hy, hz}, t[3] = {tx, ty, tz};
            verts(b, h, t, r, n);
        }
        return b;
    }
    // 球状点云（面部 / 胸）：中心 c，半径 r
    void ball(int b, const double* c, double r, int n, int mix = -1) {
        const double ga = kPi * (3.0 - std::sqrt(5.0));
        for (int i = 0; i < n; ++i) {
            const double y = 1.0 - 2.0 * (i + 0.5) / n, rr = std::sqrt(1.0 - y * y), a = ga * i;
            double x = c[0] + r * rr * std::cos(a), yy = c[1] + r * y, z = c[2] + r * rr * std::sin(a);
            map(x, yy, z);
            pos.push_back(x);
            pos.push_back(yy);
            pos.push_back(z);
            prim.push_back(static_cast<uint32_t>(b));
            sec.push_back(mix);
        }
    }

    // flags：kOneArm = 只有 +x 侧一条臂（摆拍不对称）；kNoHair = 不建默认发束
    static constexpr int kOneArm = 1, kNoHair = 2;
    explicit Rig(bool named_, int axes_ = 0, int flags = 0) : named(named_), axes(axes_) {
        root = add("root", -1, 0, 0, 0, 0, 0.1, 0);
        ik = add("ik_target", root, 0.3, 0, 0, 0.3, 0.1, 0);  // 无蒙皮的 IK 控制骨
        hips = seg("Hips", root, 0, 0.95, 0, 0, 1.1, 0, 0.09, 60);
        spine = seg("Spine", hips, 0, 1.1, 0, 0, 1.25, 0, 0.09, 60);
        chest = seg("Chest", spine, 0, 1.25, 0, 0, 1.45, 0, 0.1, 60);
        neck = seg("Neck", chest, 0, 1.45, 0, 0, 1.55, 0, 0.04, 40);
        head = seg("Head", neck, 0, 1.55, 0, 0, 1.7, 0, 0.09, 80);
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            thigh[si] = seg("Thigh", hips, sg * 0.09, 0.92, 0, sg * 0.09, 0.5, 0, 0.07, 60);
            shin[si] = seg("Shin", thigh[si], sg * 0.09, 0.5, 0, sg * 0.09, 0.08, 0, 0.05, 60);
            foot[si] = seg("Foot", shin[si], sg * 0.09, 0.08, 0, sg * 0.09, 0.03, 0.15, 0.04, 40);
            if (si == 1 && (flags & kOneArm)) goto no_arm;
            clav[si] = seg("Clavicle", chest, sg * 0.03, 1.42, 0, sg * 0.17, 1.42, 0, 0.04, 40);
            uarm[si] = seg("UpperArm", clav[si], sg * 0.17, 1.42, 0, sg * 0.45, 1.42, 0, 0.05, 60);
            farm[si] = seg("ForeArm", uarm[si], sg * 0.45, 1.42, 0, sg * 0.72, 1.42, 0, 0.04, 60);
            hand[si] = seg("Hand", farm[si], sg * 0.72, 1.42, 0, sg * 0.82, 1.42, 0, 0.04, 40);
            for (int f = 0; f < 4; ++f) {
                const double z = (f - 1.5) * 0.02;
                finger[si][f] = seg("Finger", hand[si], sg * 0.82, 1.42, z, sg * 0.90, 1.42, z, 0.01, 8);
            }
            twist[si] = seg("Twist", uarm[si], sg * 0.30, 1.42, 0, sg * 0.40, 1.42, 0, 0.05, 15);
        no_arm:
            const double ec[3] = {sg * 0.03, 1.62, 0.08};
            eye[si] = add("Eye", head, ec[0], ec[1], ec[2], ec[0], ec[1], ec[2] + 0.02);
            ball(eye[si], ec, 0.012, 14, head);
        }
        const double mc[3] = {0, 1.58, 0.08};
        mouth = add("Mouth", head, mc[0], mc[1], mc[2], mc[0], mc[1] - 0.005, mc[2] + 0.02);
        ball(mouth, mc, 0.012, 14, head);
        // 发束：零权重挂点 + 3 束各 2 节
        if (!(flags & kNoHair)) hair_mount = add("HairRoot", head, 0, 1.68, -0.08, 0, 1.6, -0.08);
        for (int k = 0; k < 3 && !(flags & kNoHair); ++k) {
            const double x = (k - 1) * 0.06;
            hair[k][0] = seg("HairStrand", hair_mount, x, 1.66, -0.1, x, 1.54, -0.12, 0.015, 12);
            hair[k][1] = seg("HairStrand", hair[k][0], x, 1.54, -0.12, x, 1.42, -0.12, 0.015, 12);
        }
        // 裙：6 条，每条 2 节，绕腰一圈
        for (int k = 0; k < 6; ++k) {
            const double a = 2.0 * kPi * k / 6.0, cx = 0.18 * std::cos(a), cz = 0.18 * std::sin(a);
            skirt[k][0] = seg("SkirtPiece", hips, cx, 0.9, cz, cx * 1.2, 0.65, cz * 1.2, 0.01, 10);
            skirt[k][1] = seg("SkirtPiece", skirt[k][0], cx * 1.2, 0.65, cz * 1.2, cx * 1.4, 0.45, cz * 1.4, 0.01, 10);
        }
        // 胸：胸前两侧各一根短骨，蒙皮是半径 8 cm 的球（质心在骨头前上方）
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            bust[si] = add("Bust", chest, sg * 0.07, 1.30, 0.10, sg * 0.07, 1.28, 0.15);
            const double bc[3] = {sg * 0.07, 1.30, 0.13};
            ball(bust[si], bc, 0.08, 20);
        }
    }

    void load(rs::Ctx& x, bool with_skin = true) {
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::test_presets_json());
        x.skeleton(s);
        if (axes == 1) {  // 宿主告知世界向上轴：体型 +y 对应宿主 -z
            const float up[3] = {0, 0, -1};
            MiyuraRigError e = new_err();
            CHECK(miyura_rig_set_world_up(x.c, up, &e) == MIYURA_RIG_OK);
        }
        if (with_skin) {
            std::vector<uint32_t> off{0}, wb;
            std::vector<float> w;
            for (size_t v = 0; v < prim.size(); ++v) {
                const bool mix = sec[v] >= 0;
                wb.push_back(prim[v]);
                w.push_back(mix ? 0.4f : 1.0f);
                if (mix) {
                    wb.push_back(static_cast<uint32_t>(sec[v]));
                    w.push_back(0.6f);
                }
                off.push_back(static_cast<uint32_t>(wb.size()));
            }
            MiyuraRigMeshFitInput in{};
            in.struct_size = sizeof in;
            in.vertex_count = static_cast<uint32_t>(prim.size());
            in.positions = pos.data();
            in.weight_offsets = off.data();
            in.weight_bones = wb.data();
            in.weights = w.data();
            MiyuraRigError e = new_err();
            CHECK(miyura_rig_set_skin(x.c, &in, &e) == MIYURA_RIG_OK);
        }
    }
};

std::vector<uint8_t> classes_of(rs::Ctx& x) { return x.c->model.bone_class.cls; }

int preset_of(rs::Ctx& x, const char* name) {
    int32_t idx = -1;
    CHECK(miyura_rig_find_preset(x.c, name, std::strlen(name), &idx) == MIYURA_RIG_OK);
    return idx;
}

void check_classes(const Rig& r, const std::vector<uint8_t>& c) {
    CHECK(c.size() == r.s.bones.size());
    auto is = [&](int b, uint8_t k) { return b >= 0 && static_cast<size_t>(b) < c.size() && c[static_cast<size_t>(b)] == k; };
    CHECK(is(r.root, BONE_CLASS_NONPHYSICAL) && is(r.ik, BONE_CLASS_NONPHYSICAL));
    for (int b : {r.hips, r.spine, r.chest, r.head}) CHECK(is(b, BONE_CLASS_BODY_MAJOR));
    for (int s = 0; s < 2; ++s)
        for (int b : {r.thigh[s], r.shin[s], r.uarm[s], r.farm[s]}) CHECK(is(b, BONE_CLASS_BODY_MAJOR));
    for (int s = 0; s < 2; ++s) {
        for (int f = 0; f < 4; ++f) CHECK(is(r.finger[s][f], BONE_CLASS_BODY_MINOR));
        CHECK(is(r.twist[s], BONE_CLASS_BODY_MINOR));
        CHECK(is(r.eye[s], BONE_CLASS_BODY_MINOR));
        CHECK(is(r.bust[s], BONE_CLASS_SECONDARY));
    }
    CHECK(is(r.mouth, BONE_CLASS_BODY_MINOR));
    CHECK(is(r.hair_mount, BONE_CLASS_SECONDARY));
    for (int k = 0; k < 3; ++k) CHECK(is(r.hair[k][0], BONE_CLASS_SECONDARY) && is(r.hair[k][1], BONE_CLASS_SECONDARY));
    for (int k = 0; k < 6; ++k) CHECK(is(r.skirt[k][0], BONE_CLASS_SECONDARY) && is(r.skirt[k][1], BONE_CLASS_SECONDARY));
}

struct ChainSummary {
    std::vector<std::vector<uint32_t>> bones;
    std::vector<int32_t> preset;
    bool operator==(const ChainSummary& o) const { return bones == o.bones && preset == o.preset; }
};

ChainSummary run_chains(rs::Ctx& x) {
    x.accept_suggestions();
    x.discover_group();
    ChainSummary cs;
    for (uint32_t i = 0; i < x.chain_count(); ++i) {
        cs.bones.push_back(x.bones_of(i));
        cs.preset.push_back(x.info(i).preset_index);
    }
    return cs;
}

}  // namespace

TEST(humanoid_classes_and_hosts) {
    Rig r(true);
    rs::Ctx x;
    r.load(x);
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    const BoneClassification& bc = x.c->model.bone_class;
    CHECK(bc.valid && x.c->model.frame.human);
    check_classes(r, bc.cls);
    // 手指 / 扭转骨 / 面部骨的并入目标是 BODY_MAJOR
    for (int b : {r.finger[0][0], r.finger[1][1], r.twist[0], r.twist[1], r.eye[0], r.eye[1], r.mouth}) {
        const int32_t h = bc.body_host[static_cast<size_t>(b)];
        CHECK(h >= 0 && bc.cls[static_cast<size_t>(h)] == BONE_CLASS_BODY_MAJOR);
    }
    CHECK(bc.body_host[static_cast<size_t>(r.hair[0][0])] == -1);
}

TEST(candidates_only_secondary_and_strip_zero_weight_mount) {
    Rig r(true);
    rs::Ctx x;
    r.load(x);
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    auto sug = [&](int b) {
        MiyuraRigSuggestion s{};
        s.struct_size = sizeof s;
        CHECK(miyura_rig_get_suggestion(x.c, static_cast<uint32_t>(b), &s) == MIYURA_RIG_OK);
        return s.suggested;
    };
    CHECK(!sug(r.hips) && !sug(r.head) && !sug(r.finger[0][0]) && !sug(r.eye[0]) && !sug(r.ik) && !sug(r.twist[1]));
    CHECK(!sug(r.hair_mount));  // 零权重挂点 + 3 个候选子骨：只当锚点
    for (int k = 0; k < 3; ++k) CHECK(sug(r.hair[k][0]) && sug(r.hair[k][1]));
    for (int k = 0; k < 6; ++k) CHECK(sug(r.skirt[k][0]));
    CHECK(sug(r.bust[0]) && sug(r.bust[1]));
}

TEST(geometric_presets_hair_skirt_bust) {
    Rig r(true);
    rs::Ctx x;
    r.load(x);
    const ChainSummary cs = run_chains(x);
    CHECK(cs.bones.size() == 3 + 6 + 2);
    const int p_hair = preset_of(x, "long_hair"), p_skirt = preset_of(x, "skirt"), p_bust = preset_of(x, "breast");
    int nh = 0, ns = 0, nb = 0;
    for (size_t i = 0; i < cs.bones.size(); ++i) {
        const uint32_t root = cs.bones[i].front();
        bool hair = false, skirt = false, bust = false;
        for (int k = 0; k < 3; ++k) hair |= static_cast<int>(root) == r.hair[k][0];
        for (int k = 0; k < 6; ++k) skirt |= static_cast<int>(root) == r.skirt[k][0];
        for (int s = 0; s < 2; ++s) bust |= static_cast<int>(root) == r.bust[s];
        if (hair) { CHECK(cs.preset[i] == p_hair); ++nh; }
        if (skirt) { CHECK(cs.preset[i] == p_skirt); ++ns; }
        if (bust) { CHECK(cs.preset[i] == p_bust); ++nb; }
    }
    CHECK(nh == 3 && ns == 6 && nb == 2);
}

// 人形自动 X5 参考骨：发 → 头，裙 → 骨盆（双腿根公共祖先），胸 → 挂接的胸骨；骨名改成 Bone.### 结果不变
TEST(h4_auto_reference_bones) {
    for (bool named : {true, false}) {
        Rig r(named);
        rs::Ctx x;
        r.load(x);
        const ChainSummary cs = run_chains(x);
        size_t need = 0;
        CHECK(miyura_rig_suggest_chain_reference_bones(x.c, nullptr, 0, &need) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
        CHECK(need == cs.bones.size());
        std::vector<int32_t> ref(need, -2);
        CHECK(miyura_rig_suggest_chain_reference_bones(x.c, ref.data(), ref.size(), &need) == MIYURA_RIG_OK);
        int nh = 0, ns = 0, nb = 0;
        for (size_t i = 0; i < cs.bones.size(); ++i) {
            const int root = static_cast<int>(cs.bones[i].front());
            for (int k = 0; k < 3; ++k)
                if (root == r.hair[k][0]) { CHECK(ref[i] == r.head); ++nh; }
            for (int k = 0; k < 6; ++k)
                if (root == r.skirt[k][0]) { CHECK(ref[i] == r.hips); ++ns; }
            for (int s = 0; s < 2; ++s)
                if (root == r.bust[s]) { CHECK(ref[i] == r.chest); ++nb; }
        }
        CHECK(nh == 3 && ns == 6 && nb == 2);
        // 宿主未指定参考骨时 get 仍为空（自动推导只在构建时按 blend_weight > 0 采用）
        CHECK(miyura_rig_get_chain_reference_bones(x.c, nullptr, 0, &need) == MIYURA_RIG_OK && need == 0);
    }
    // 裙预设 x5.blend_weight > 0、宿主未给参考骨：构建不再报 0x0022（自动取骨盆）
    {
        Rig r(true);
        rs::Ctx x;
        r.load(x);
        std::string pj = rs::test_presets_json();
        const std::string key = "{\"name\":\"skirt\",";
        const size_t at = pj.find(key);
        CHECK(at != std::string::npos);
        pj.insert(at + key.size(), "\"extensions\":{\"x5\":{\"blend_weight\":0.5}},");
        x.load_presets(pj);
        run_chains(x);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_build_model(x.c, nullptr, &e) == MIYURA_RIG_OK);
    }
    // 未发现链：needed = 0
    rs::Ctx y;
    size_t n0 = 7;
    CHECK(miyura_rig_suggest_chain_reference_bones(y.c, nullptr, 0, &n0) == MIYURA_RIG_OK && n0 == 0);
}

// 判据只看几何：同一骨架全部改名成 Bone.### 后，类别与链预设与有正常骨名时一致
TEST(names_do_not_matter) {
    Rig a(true), b(false);
    rs::Ctx xa, xb;
    a.load(xa);
    b.load(xb);
    CHECK(xa.c != nullptr && xb.c != nullptr);
    const ChainSummary ca = run_chains(xa), cb = run_chains(xb);
    CHECK(classes_of(xa) == classes_of(xb));
    check_classes(b, classes_of(xb));
    CHECK(ca == cb);
}

// 骨架不是 +Y 向上（体型向上轴 = 宿主 -Z）：宿主用 miyura_rig_set_world_up 传向上轴，结果与 +Y 向上时一致
TEST(non_y_up_skeleton) {
    Rig a(false), b(false, 1);
    rs::Ctx xa, xb;
    a.load(xa);
    b.load(xb);
    const ChainSummary ca = run_chains(xa), cb = run_chains(xb);
    CHECK(xb.c->model.frame.human);
    CHECK(classes_of(xa) == classes_of(xb));
    CHECK(ca == cb);
}

TEST(static_prop_not_split_unless_animated_or_hinted) {
    auto make = [](rs::Synth& s, const char* n1, uint32_t flags, std::vector<double>& pos, std::vector<uint32_t>& prim) {
        s.add(n1, -1, 0, 0, 0, 0, 0.3, 0, flags);
        s.add("part_b", 0, 0, 0.3, 0, 0, 0.6, 0);
        s.add("part_c", 1, 0, 0.6, 0, 0, 0.9, 0);
        for (int b = 0; b < 3; ++b)
            for (int i = 0; i < 20; ++i) {
                pos.push_back(0.02 * std::cos(i));
                pos.push_back(0.3 * b + 0.3 * (i + 0.5) / 20.0);
                pos.push_back(0.02 * std::sin(i));
                prim.push_back(static_cast<uint32_t>(b));
            }
    };
    auto run = [&](const char* n1, uint32_t flags) {
        rs::Synth s;
        std::vector<double> pos;
        std::vector<uint32_t> prim;
        make(s, n1, flags, pos, prim);
        rs::Ctx x;
        x.conv_identity();
        x.load_rules_file();
        x.load_presets(rs::test_presets_json());
        x.skeleton(s);
        MiyuraRigMeshFitInput in{};
        in.struct_size = sizeof in;
        in.vertex_count = static_cast<uint32_t>(prim.size());
        in.positions = pos.data();
        in.primary_bone = prim.data();
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_skin(x.c, &in, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
        CHECK(x.c->model.bone_class.valid && !x.c->model.frame.human);
        uint32_t n = 0;
        for (size_t b = 0; b < 3; ++b) {
            MiyuraRigSuggestion g{};
            g.struct_size = sizeof g;
            CHECK(miyura_rig_get_suggestion(x.c, static_cast<uint32_t>(b), &g) == MIYURA_RIG_OK);
            n += g.suggested;
        }
        return n;
    };
    CHECK(run("part_a", 0) == 0);                                 // 静态道具：不拆
    CHECK(run("part_a", MIYURA_RIG_BONE_HAS_ANIMATION) == 2);     // 有动画标志：根被驱动，其余两节可模拟
    CHECK(run("hair_a", 0) == 3);                                 // 通用物理命名提示（hair）：放行
}

TEST(dead_branch_is_nonphysical) {
    Rig r(false);
    rs::Ctx x;
    r.load(x);
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    CHECK(x.c->model.bone_class.cls[static_cast<size_t>(r.ik)] == BONE_CLASS_NONPHYSICAL);
}

TEST(no_skin_falls_back_to_animation_or_name_hint) {
    // 无蒙皮：无分类（bone_class 为空），候选回退为“动画标志 + 通用名字提示”
    Rig r(true);
    rs::Ctx x;
    r.load(x, false);
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    CHECK(!x.c->model.bone_class.valid);
    MiyuraRigSuggestion g{};
    g.struct_size = sizeof g;
    CHECK(miyura_rig_get_suggestion(x.c, static_cast<uint32_t>(r.hair[0][0]), &g) == MIYURA_RIG_OK && g.suggested);   // 名字提示 hair
    CHECK(miyura_rig_get_suggestion(x.c, static_cast<uint32_t>(r.spine), &g) == MIYURA_RIG_OK && !g.suggested);       // 无动画、无提示
}

// ---- 末梢自由度判据 / 单侧臂 / 单条居中马尾 / 命名与几何协同

namespace {
// 链根骨 root 所在链的预设下标；找不到链返回 -2
int chain_preset_of(const ChainSummary& cs, int root) {
    for (size_t i = 0; i < cs.bones.size(); ++i)
        if (!cs.bones[i].empty() && static_cast<int>(cs.bones[i].front()) == root) return cs.preset[i];
    return -2;
}
// 链：从 parent 起沿 dy / dz 方向的 n 节骨，每节 len 米，返回根骨下标
int add_chain(Rig& r, const char* base, int parent, double x, double y, double z, double dy, double dz, int n) {
    int root = -1, prev = parent;
    for (int i = 0; i < n; ++i) {
        prev = r.seg(base, prev, x, y + i * dy, z + i * dz, x, y + (i + 1) * dy, z + (i + 1) * dz, 0.012, 12);
        if (i == 0) root = prev;
    }
    return root;
}
}  // namespace

// 耳环（自由悬垂的小吊坠）保留为物理链；腋下 / 手肘等嵌在身体网格里的过渡骨是 BODY_MINOR
TEST(earring_kept_armpit_and_elbow_excluded) {
    Rig r(false);
    const int earring = r.seg("Earring", r.head, 0.14, 1.62, 0, 0.14, 1.57, 0, 0.008, 12);
    const double ac[3] = {0.12, 1.40, 0};
    const int armpit = r.add("Armpit", r.chest, ac[0], ac[1], ac[2], ac[0], ac[1] - 0.04, ac[2]);
    r.ball(armpit, ac, 0.012, 14, r.chest);
    const double ec[3] = {0.45, 1.42, 0};
    const int elbow = r.add("Elbow", r.uarm[0], ec[0], ec[1], ec[2], ec[0] + 0.03, ec[1], ec[2]);
    r.ball(elbow, ec, 0.012, 14, r.farm[0]);
    rs::Ctx x;
    r.load(x);
    const ChainSummary cs = run_chains(x);
    const std::vector<uint8_t> c = classes_of(x);
    CHECK(c[static_cast<size_t>(earring)] == BONE_CLASS_SECONDARY);
    CHECK(c[static_cast<size_t>(armpit)] == BONE_CLASS_BODY_MINOR);
    CHECK(c[static_cast<size_t>(elbow)] == BONE_CLASS_BODY_MINOR);
    CHECK(chain_preset_of(cs, earring) != -2);
    CHECK(chain_preset_of(cs, armpit) == -2 && chain_preset_of(cs, elbow) == -2);
}

// 摆拍帧只有一侧臂也识别为人形，那条臂与手指照常归身体骨
TEST(single_arm_is_still_humanoid) {
    Rig r(false, 0, Rig::kOneArm);
    rs::Ctx x;
    r.load(x);
    CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
    CHECK(x.c->model.frame.human);
    const std::vector<uint8_t>& c = x.c->model.bone_class.cls;
    CHECK(c[static_cast<size_t>(r.uarm[0])] == BONE_CLASS_BODY_MAJOR && c[static_cast<size_t>(r.farm[0])] == BONE_CLASS_BODY_MAJOR);
    CHECK(c[static_cast<size_t>(r.finger[0][0])] == BONE_CLASS_BODY_MINOR);
    CHECK(c[static_cast<size_t>(r.thigh[1])] == BONE_CLASS_BODY_MAJOR);
}

// 单条居中马尾：头骨后上区、同高度带没有别的独立发根、节数 >= 5 且总长 > 0.20 H；更短的同位置链是普通长发
TEST(single_central_ponytail) {
    Rig a(false, 0, Rig::kNoHair), b(false, 0, Rig::kNoHair);
    const int pony = add_chain(a, "Pony", a.head, 0, 1.68, -0.09, -0.07, -0.005, 6);
    const int shorter = add_chain(b, "Pony", b.head, 0, 1.68, -0.09, -0.07, -0.005, 4);
    rs::Ctx xa, xb;
    a.load(xa);
    b.load(xb);
    const ChainSummary ca = run_chains(xa), cb = run_chains(xb);
    CHECK(chain_preset_of(ca, pony) == preset_of(xa, "ponytail"));
    CHECK(chain_preset_of(cb, shorter) == preset_of(xb, "long_hair"));
}

// 命名定语义大类、几何定子预设：披风 -> 长发；泛指 hair 太短 -> 短发；饰品是长柔链 -> 长发
TEST(names_and_geometry_cooperate) {
    Rig r(true, 0, Rig::kNoHair);
    const int cape = add_chain(r, "Cape", r.chest, 0, 1.40, -0.12, -0.05, 0, 2);
    const int hair_short = add_chain(r, "Hair", r.head, 0.05, 1.66, 0.08, -0.06, 0, 1);
    const int rib_long = add_chain(r, "Ribbon", r.chest, 0.1, 1.40, -0.12, -0.07, 0, 5);
    const int rib_short = add_chain(r, "Ribbon", r.chest, -0.1, 1.40, -0.12, -0.04, 0, 2);
    rs::Ctx x;
    r.load(x);
    const ChainSummary cs = run_chains(x);
    CHECK(chain_preset_of(cs, cape) == preset_of(x, "long_hair"));
    CHECK(chain_preset_of(cs, hair_short) == preset_of(x, "short_hair"));
    CHECK(chain_preset_of(cs, rib_long) == preset_of(x, "long_hair"));
    CHECK(chain_preset_of(cs, rib_short) == preset_of(x, "accessory"));
}

// 默认预设下：长丝带归 ribbon（不混入 long_hair），马尾中下段分叉子链沿 parent_chain 继承 ponytail（盲测同样生效）
TEST(ribbon_separation_and_ponytail_child_inheritance) {
    auto run_case = [](bool named) {
        Rig r(named, 0, Rig::kNoHair);
        // 左右成对高马尾（6 骨、长 0.60 m > 0.22 H）+ 从第 4 节分叉出来的低位短子链（2 骨、ry < 0.88）
        int pony_l = -1, child_l = -1, pony_r = -1, child_r = -1;
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            int p = r.head, fork_b = -1;
            double y = 1.66;
            for (int k = 0; k < 6; ++k) {
                p = r.seg("HairMain", p, sg * 0.10, y, -0.05, sg * 0.10, y - 0.10, -0.05, 0.015, 10);
                if (k == 0) (si == 0 ? pony_l : pony_r) = p;
                if (k == 3) fork_b = p;
                y -= 0.10;
            }
            int c = r.seg("HairBranch", fork_b, sg * 0.10, 1.26, -0.05, sg * 0.15, 1.16, -0.08, 0.012, 10);
            r.seg("HairBranch", c, sg * 0.15, 1.16, -0.08, sg * 0.18, 1.06, -0.10, 0.012, 10);
            (si == 0 ? child_l : child_r) = c;
        }
        const int rib_long = add_chain(r, "Ribbon", r.chest, 0.0, 1.40, 0.10, -0.08, 0.0, 6);
        rs::Ctx x;
        r.load(x);
        x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const ChainSummary cs = run_chains(x);
        CHECK(chain_preset_of(cs, pony_l) == preset_of(x, "ponytail"));
        CHECK(chain_preset_of(cs, pony_r) == preset_of(x, "ponytail"));
        CHECK(chain_preset_of(cs, child_l) == preset_of(x, "ponytail"));
        CHECK(chain_preset_of(cs, child_r) == preset_of(x, "ponytail"));
        if (named) CHECK(chain_preset_of(cs, rib_long) == preset_of(x, "ribbon"));
    };
    run_case(true);
    run_case(false);
}

// 纯无名称骨架：Hips 已有完整 6 链裙环时，挂在 Spine 腰后的 2 条丝带不得被误吸进 skirt 环，应保持非 skirt 以参与裙-丝带 X9 互撞
TEST(nameless_waist_ribbons_not_merged_into_skirt_ring) {
    Rig r(false);
    const int rib_l = add_chain(r, "BackRibbonL", r.spine, +0.06, 0.94, -0.20, -0.08, -0.02, 5);
    const int rib_r = add_chain(r, "BackRibbonR", r.spine, -0.06, 0.94, -0.20, -0.08, -0.02, 5);
    rs::Ctx x;
    r.load(x);
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const ChainSummary cs = run_chains(x);
    const int p_skirt = preset_of(x, "skirt"), p_ribbon = preset_of(x, "ribbon");
    for (int k = 0; k < 6; ++k) CHECK(chain_preset_of(cs, r.skirt[k][0]) == p_skirt);
    CHECK(chain_preset_of(cs, rib_l) == p_ribbon);
    CHECK(chain_preset_of(cs, rib_r) == p_ribbon);
}

// [②] 头上的前发与眼骨（VRoid 型）：
//   ① 一排紧挨的 3 节短刘海（点云紧凑、彼此嵌在相邻发束里）是垂挂链，进物理链；
//   ② 眼骨：骨头在头内部、骨尾是竖直朝上的默认值（伸出头壳），眼球顶点刚性绑定、贴在脸前、四周是脸皮网格 -> BODY_MINOR，不进链。
// 骨名不参与判定，有名 / 无名结果一致
TEST(q0508_bangs_chain_and_eye_minor) {
    for (bool named : {true, false}) {
        Rig r(named);
        int bang[5], eye[2];
        for (int k = 0; k < 5; ++k)
            bang[k] = add_chain(r, "Bang", r.head, (k - 2) * 0.012, 1.69, 0.075, -0.015, 0.002, 3);
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            eye[si] = r.add("EyeAdj", r.head, sg * 0.035, 1.62, 0.0, sg * 0.035, 1.77, 0.0);
            const double ec[3] = {sg * 0.035, 1.62, 0.06};
            r.ball(eye[si], ec, 0.012, 24);         // 眼球：刚性绑定
            r.ball(r.head, ec, 0.02, 60);           // 眼周脸皮：头骨蒙皮
        }
        rs::Ctx x;
        r.load(x);
        const ChainSummary cs = run_chains(x);
        const std::vector<uint8_t> c = classes_of(x);
        CHECK(c.size() == r.s.bones.size());
        if (c.size() != r.s.bones.size()) continue;
        for (int k = 0; k < 5; ++k) {
            CHECK(c[static_cast<size_t>(bang[k])] == BONE_CLASS_SECONDARY);
            CHECK(chain_preset_of(cs, bang[k]) != -2);
        }
        for (int si = 0; si < 2; ++si) {
            CHECK(c[static_cast<size_t>(eye[si])] == BONE_CLASS_BODY_MINOR);
            CHECK(chain_preset_of(cs, eye[si]) == -2);
        }
    }
}

// 胸判据排除外套前片：胸前左右成对的短链若根低于 0.70 H（腰部前片）或根→末明显下垂（净垂落 > 0.7 链长），
// 不判 breast；真胸（前上方短骨）仍判 breast。骨名不参与判定，有名 / 无名结果一致
TEST(q0508_jacket_front_not_bust) {
    for (bool named : {true, false}) {
        Rig r(named);
        int low[2], droop[2];
        for (int si = 0; si < 2; ++si) {
            const double sg = si == 0 ? 1.0 : -1.0;
            low[si] = add_chain(r, "Panel", r.spine, sg * 0.07, 1.12, 0.11, -0.01, 0.02, 2);    // 根 0.66 H，略朝前下
            droop[si] = add_chain(r, "Panel", r.chest, sg * 0.10, 1.33, 0.12, -0.035, 0.005, 2);  // 根 0.78 H，几乎竖直下垂
        }
        rs::Ctx x;
        r.load(x);
        const ChainSummary cs = run_chains(x);
        const int p_bust = preset_of(x, "breast");
        for (int s = 0; s < 2; ++s) {
            CHECK(chain_preset_of(cs, r.bust[s]) == p_bust);
            CHECK(chain_preset_of(cs, low[s]) != -2 && chain_preset_of(cs, low[s]) != p_bust);
            CHECK(chain_preset_of(cs, droop[s]) != -2 && chain_preset_of(cs, droop[s]) != p_bust);
        }
    }
}

// 纯无名称骨架：跨中线连续 5 束长后发帘归 long_hair，左右独立高挂双马尾归 ponytail
TEST(nameless_backhair_curtain_vs_twintails) {
    Rig r(false, 0, Rig::kNoHair);
    int bh[5];
    for (int k = 0; k < 5; ++k) {
        const double x = (k - 2) * 0.04;
        bh[k] = add_chain(r, "BackHair", r.head, x, 1.56, -0.11, -0.09, -0.01, 6);
    }
    const int tw_l = add_chain(r, "TwinL", r.head, +0.13, 1.60, -0.05, -0.09, -0.01, 6);
    const int tw_r = add_chain(r, "TwinR", r.head, -0.13, 1.60, -0.05, -0.09, -0.01, 6);
    rs::Ctx x;
    r.load(x);
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const ChainSummary cs = run_chains(x);
    const int p_long = preset_of(x, "long_hair"), p_pony = preset_of(x, "ponytail");
    for (int k = 0; k < 5; ++k) CHECK(chain_preset_of(cs, bh[k]) == p_long);
    CHECK(chain_preset_of(cs, tw_l) == p_pony);
    CHECK(chain_preset_of(cs, tw_r) == p_pony);
}

// 头顶翘立多骨硬饰品（stiff_accessory）：纯几何（实骨头部：2..4 骨、根 ry >= 0.88、折线长 >= 2 cm、首段仰角 > 0.15、不垂落）；
// 命名与否都生效；单骨链、5 骨以上、微短、末端垂落、下垂发束都不触发
TEST(stiff_accessory_upright_multibone) {
    for (const bool named : {true, false}) {
        Rig r(named, 0, Rig::kNoHair);
        const int ear_l = add_chain(r, "Ear", r.head, +0.07, 1.68, 0.0, +0.03, 0.0, 3);
        const int ear_r = add_chain(r, "Ear", r.head, -0.07, 1.68, 0.0, +0.03, 0.0, 3);
        const int single_up = add_chain(r, "Tuft", r.head, 0.0, 1.70, 0.05, +0.03, 0.0, 1);
        const int five_up = add_chain(r, "Tall", r.head, 0.0, 1.66, -0.06, +0.03, 0.0, 5);
        const int tiny_up = add_chain(r, "Tiny", r.head, 0.10, 1.70, 0.04, +0.008, 0.0, 2);
        const int hang3 = add_chain(r, "Hang", r.head, 0.12, 1.66, -0.02, -0.06, -0.005, 3);
        // 先翘后垂：首段向上，但末实骨头部比根低 > 0.01 H（drop_real 取末实骨头部）
        const int droop = r.seg("Droop", r.head, -0.12, 1.66, 0.04, -0.12, 1.70, 0.04, 0.012, 12);
        const int droop2 = r.seg("Droop", droop, -0.12, 1.70, 0.04, -0.12, 1.60, 0.04, 0.012, 12);
        r.seg("Droop", droop2, -0.12, 1.60, 0.04, -0.12, 1.45, 0.04, 0.012, 12);
        rs::Ctx x;
        r.load(x);
        x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const ChainSummary cs = run_chains(x);
        const int p_stiff = preset_of(x, "stiff_accessory");
        CHECK(p_stiff >= 0);
        CHECK(chain_preset_of(cs, ear_l) == p_stiff);
        CHECK(chain_preset_of(cs, ear_r) == p_stiff);
        for (int b : {single_up, five_up, tiny_up, hang3, droop}) CHECK(chain_preset_of(cs, b) != p_stiff);
    }
}

// 预设集里没有 stiff_accessory 时回落到 accessory
TEST(stiff_accessory_falls_back_to_accessory) {
    Rig r(false, 0, Rig::kNoHair);
    const int ear = add_chain(r, "Ear", r.head, +0.07, 1.68, 0.0, +0.03, 0.0, 3);
    rs::Ctx x;
    r.load(x);
    const ChainSummary cs = run_chains(x);
    int32_t idx = -1;
    CHECK(miyura_rig_find_preset(x.c, "stiff_accessory", 15, &idx) != MIYURA_RIG_OK || idx < 0);
    CHECK(chain_preset_of(cs, ear) == preset_of(x, "accessory"));
}

// accessory -> ribbon 升级：挂在头上的链只看实骨（下垂 > 0.02 H 且长），平伸 / 上翘的长饰品保持 accessory；
// 躯干上的链（高度虽在头区，宿主是躯干）恢复前条件，不看垂落
TEST(accessory_ribbon_upgrade_uses_real_bones) {
    Rig r(true, 0, Rig::kNoHair);
    const int flat = add_chain(r, "Ear", r.head, 0.0, 1.66, -0.12, 0.0, -0.07, 6);
    const int hang = add_chain(r, "Ear", r.head, -0.10, 1.66, -0.12, -0.07, 0.0, 6);
    rs::Ctx x;
    r.load(x);
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const ChainSummary cs = run_chains(x);
    CHECK(chain_preset_of(cs, flat) == preset_of(x, "accessory"));
    CHECK(chain_preset_of(cs, hang) == preset_of(x, "ribbon"));
}

// 头区短饰品不升级；头区长饰品升级；臂上的长袖（含高抬手臂的平伸段）升级；躯干长飘带升级；无人形分类时走高度判据
TEST(r4b2_head_gate_and_nonhead_restore) {
    Rig r(true, 0, Rig::kNoHair);
    const int head_short = add_chain(r, "Ear", r.head, 0.10, 1.66, -0.05, -0.03, 0.0, 3);   // 实骨折线 0.06 m，nn = 4
    const int head_long = add_chain(r, "Ear", r.head, -0.10, 1.66, -0.12, -0.06, 0.0, 6);   // 垂落 0.3 m
    const int head_long_flat = add_chain(r, "Ear", r.head, 0.0, 1.70, -0.14, 0.0, -0.08, 6);  // 平伸，不垂落
    // 水平长袖：挂在左前臂上沿 +x 平伸（手臂高抬到 ry = 0.83 > 0.75，仍按拓扑算非头区）
    int sleeve = -1, prev = r.farm[0];
    for (int i = 0; i < 6; ++i) {
        prev = r.seg("Ear", prev, 0.45 + 0.07 * i, 1.40, 0.04, 0.45 + 0.07 * (i + 1), 1.40, 0.04, 0.012, 2);  // 蒙皮稀疏：不够厚，不会被并入肢体主干
        if (i == 0) sleeve = prev;
    }
    const int torso_flat = add_chain(r, "Ear", r.chest, 0.10, 1.40, -0.12, 0.0, -0.07, 6);   // 躯干上平伸的长饰带
    const int torso_hang = add_chain(r, "Ear", r.spine, -0.10, 1.25, -0.12, -0.07, 0.0, 6);
    rs::Ctx x;
    r.load(x);
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const ChainSummary cs = run_chains(x);
    const int p_acc = preset_of(x, "accessory"), p_rib = preset_of(x, "ribbon");
    CHECK(chain_preset_of(cs, head_short) == p_acc);
    CHECK(chain_preset_of(cs, head_long) == p_rib);
    CHECK(chain_preset_of(cs, head_long_flat) == p_acc);
    CHECK(chain_preset_of(cs, sleeve) == p_rib);
    CHECK(chain_preset_of(cs, torso_flat) == p_rib);
    CHECK(chain_preset_of(cs, torso_hang) == p_rib);
    // 宿主区本身只来自拓扑 / 权重 / 分类结果（不看骨名）
    CHECK(x.c->model.frame.human);
    CHECK(x.c->model.frame.zone.size() == r.s.bones.size());
    CHECK(x.c->model.frame.zone[static_cast<size_t>(r.head)] == 1);
    CHECK(x.c->model.frame.zone[static_cast<size_t>(r.eye[0])] == 1);
    CHECK(x.c->model.frame.zone[static_cast<size_t>(r.farm[0])] == 2);
    CHECK(x.c->model.frame.zone[static_cast<size_t>(r.finger[0][0])] == 2);
    CHECK(x.c->model.frame.zone[static_cast<size_t>(r.chest)] == 3);
}

// 无人形分类（不交蒙皮）：回退 kHeadZone 高度判据（ry > 0.75 视为头区）
TEST(r4b2_no_classification_height_fallback) {
    Rig r(true, 0, Rig::kNoHair);
    const int high_flat = add_chain(r, "Ear", r.chest, 0.10, 1.40, -0.12, 0.0, -0.07, 6);  // ry 高、不垂落 -> 头区门槛 -> accessory
    const int high_hang = add_chain(r, "Ear", r.chest, -0.10, 1.50, -0.12, -0.07, 0.0, 6);  // ry 高、垂落 -> ribbon
    const int low_flat = add_chain(r, "Ear", r.hips, 0.12, 0.95, -0.12, 0.0, -0.07, 6);    // ry 低、不垂落 -> 前条件 -> ribbon
    rs::Ctx x;
    r.load(x, false);
    x.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const ChainSummary cs = run_chains(x);
    CHECK(!x.c->model.frame.human);
    CHECK(chain_preset_of(cs, high_flat) == preset_of(x, "accessory"));
    CHECK(chain_preset_of(cs, high_hang) == preset_of(x, "ribbon"));
    CHECK(chain_preset_of(cs, low_flat) == preset_of(x, "ribbon"));
}

// 全无名称盲测：4 节口腔内部舌骨（头壳椭球下前内腔）判为 BODY_MINOR；
// 根骨藏在头壳内但中末段垂出头壳外的刘海、头壳外侧耳环与头顶呆毛均保留为 SECONDARY（不误杀）。
TEST(r4_head_cavity_excludes_tongue_and_preserves_bangs) {
    Rig r(false, 0, Rig::kNoHair);
    // 4 节口腔舌骨（Rig 头壳中心约 (0, 1.625, 0)、半轴约 (0.09, 0.072, 0.09)；放在口腔下前内腔）
    int t0 = -1, p = r.head;
    for (int k = 0; k < 4; ++k) {
        const double z0 = 0.005 + 0.011 * k, z1 = z0 + 0.011;
        p = r.seg("Tongue", p, 0.0, 1.595, z0, 0.0, 1.595, z1, 0.005, 8);
        if (k == 0) t0 = p;
    }
    // 根骨藏在头骨内部、中末段垂出额头外表面的 4 节刘海（必须保留 SECONDARY）
    int bang0 = r.seg("Bang", r.head, 0.02, 1.62, 0.04, 0.02, 1.60, 0.12, 0.010, 10);
    int bp = bang0;
    bp = r.seg("Bang", bp, 0.02, 1.60, 0.12, 0.02, 1.54, 0.13, 0.010, 10);
    bp = r.seg("Bang", bp, 0.02, 1.54, 0.13, 0.02, 1.48, 0.13, 0.010, 10);
    r.seg("Bang", bp, 0.02, 1.48, 0.13, 0.02, 1.43, 0.13, 0.010, 10);
    // 头壳外侧耳环与头顶呆毛
    const int earring = r.seg("Ear", r.head, 0.14, 1.58, 0.0, 0.14, 1.53, 0.0, 0.008, 12);
    const int ahoge = add_chain(r, "Ahoge", r.head, 0.0, 1.70, 0.02, +0.03, 0.0, 2);

    rs::Ctx x;
    r.load(x);
    const ChainSummary cs = run_chains(x);
    const std::vector<uint8_t> c = classes_of(x);
    CHECK(c[static_cast<size_t>(t0)] == BONE_CLASS_BODY_MINOR);
    CHECK(chain_preset_of(cs, t0) == -2);
    CHECK(c[static_cast<size_t>(bang0)] == BONE_CLASS_SECONDARY);
    CHECK(chain_preset_of(cs, bang0) != -2);
    CHECK(c[static_cast<size_t>(earring)] == BONE_CLASS_SECONDARY);
    CHECK(chain_preset_of(cs, earring) != -2);
    CHECK(c[static_cast<size_t>(ahoge)] == BONE_CLASS_SECONDARY);
    CHECK(chain_preset_of(cs, ahoge) != -2);
}

// VRoid 4/5+ 子骨大腿与上臂防误截断 + 手掌准停（具名 & Bone.### 匿名双跑，结果逐项一致）
TEST(r8a_limb_trunk_hand_fan_and_skirt_guard) {
    auto run_variant = [](bool named, bool extra_skirts) {
        Rig r(named, 0, Rig::kNoHair);
        // 增厚躯干/头顶点，令单侧 Shin+Foot 与 ForeArm+Hand 权重占比均 < kThick (3%)，
        // 确保其 BODY_MAJOR 资格完全依赖肢体主干游走而非第 435 行厚骨直标。
        const double hc[3] = {0.0, 1.62, 0.0};
        r.ball(r.head, hc, 0.09, 1800);
        const double cc[3] = {0.0, 1.35, 0.0};
        r.ball(r.chest, cc, 0.10, 1800);
        // 为大腿根补足权重使其保持 >= 3%（确保仍被识别为合法腿根）
        const double tl_h[3] = {0.09, 0.92, 0.0}, tl_t[3] = {0.09, 0.50, 0.0};
        const double tr_h[3] = {-0.09, 0.92, 0.0}, tr_t[3] = {-0.09, 0.50, 0.0};
        r.verts(r.thigh[0], tl_h, tl_t, 0.07, 160);
        r.verts(r.thigh[1], tr_h, tr_t, 0.07, 160);

        // 1) UpperLeg (+x) 下挂 LowerLeg + 3 条活 Skirt（VRoid 典型 4 子骨）；变体再追加 4 条短裙 + 1 条落地长裙
        const int n_short = extra_skirts ? 7 : 3;
        for (int k = 0; k < n_short; ++k) {
            const double ang = 0.7 * k;
            const double ox = 0.09 + 0.07 * std::cos(ang), oz = 0.07 * std::sin(ang);
            const int s0 = r.seg("SkirtLeg", r.thigh[0], ox, 0.88, oz, ox, 0.78, oz, 0.01, 10);
            r.seg("SkirtLeg", s0, ox, 0.78, oz, ox, 0.68, oz, 0.01, 10);
        }
        int long_skirt = -1;
        if (extra_skirts) {
            int p = r.thigh[0];
            double y = 0.88;
            for (int k = 0; k < 6; ++k) {
                p = r.seg("SkirtLong", p, 0.14, y, 0.06, 0.14, y - 0.13, 0.06, 0.01, 10);
                if (k == 0) long_skirt = p;
                y -= 0.13;
            }
        }

        // 2) UpperArm (+x) 下挂 LowerArm + 3 根扭转/袖骨（含既有 twist[0] 共 5 活子骨）
        r.seg("TwistAuxA", r.uarm[0], 0.22, 1.42, 0.02, 0.28, 1.42, 0.02, 0.02, 10);
        r.seg("TwistAuxB", r.uarm[0], 0.24, 1.40, -0.02, 0.30, 1.40, -0.02, 0.02, 10);
        r.seg("SleeveAux", r.uarm[0], 0.25, 1.39, 0.0, 0.25, 1.28, 0.0, 0.02, 10);

        // 3) Hand (+x) 已有 4 指，再补第 5 指与 1 条长腕带（起点紧贴手腕、3 节长 0.42 m > 0.22 H）
        const int finger5 = r.seg("Thumb", r.hand[0], 0.80, 1.40, 0.04, 0.86, 1.40, 0.06, 0.01, 8);
        int wr = r.hand[0], wrist_ribbon = -1;
        for (int k = 0; k < 3; ++k) {
            wr = r.seg("WristRibbon", wr, 0.74, 1.38 - 0.14 * k, -0.02, 0.74, 1.24 - 0.14 * k, -0.02, 0.01, 10);
            if (k == 0) wrist_ribbon = wr;
        }

        rs::Ctx x;
        r.load(x);
        CHECK(miyura_rig_suggest_candidates(x.c) == MIYURA_RIG_OK);
        const std::vector<uint8_t> cls = classes_of(x);
        CHECK(x.c->model.frame.human);
        CHECK(cls[static_cast<size_t>(r.thigh[0])] == BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(r.shin[0])] == BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(r.foot[0])] == BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(r.uarm[0])] == BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(r.farm[0])] == BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(r.hand[0])] == BONE_CLASS_BODY_MAJOR);
        for (int f = 0; f < 4; ++f) CHECK(cls[static_cast<size_t>(r.finger[0][f])] != BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(finger5)] != BONE_CLASS_BODY_MAJOR);
        CHECK(cls[static_cast<size_t>(wrist_ribbon)] != BONE_CLASS_BODY_MAJOR);
        if (long_skirt >= 0) CHECK(cls[static_cast<size_t>(long_skirt)] != BONE_CLASS_BODY_MAJOR);
        return cls;
    };

    const std::vector<uint8_t> c_base_named = run_variant(true, false);
    const std::vector<uint8_t> c_base_anon = run_variant(false, false);
    CHECK(c_base_named == c_base_anon);

    const std::vector<uint8_t> c_ext_named = run_variant(true, true);
    const std::vector<uint8_t> c_ext_anon = run_variant(false, true);
    CHECK(c_ext_named == c_ext_anon);
}

TFW_MAIN()
