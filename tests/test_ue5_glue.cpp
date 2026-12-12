// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <vector>

#include "r4_alloc.h"
#include "context.h"
#include "rig_synth.h"
#include "session.h"
#include "MiyuraRigGlue.h"
#include "miyura_rig/miyura_rig.h"

using rs::new_err;

namespace {

// 步进并在失败时打印定位信息
bool step_ok(MiyuraHost::RigRuntime& rt, const MiyuraHost::FrameParams& p) {
    MiyuraHost::RigFailure f = rt.Step(p);
    if (!f.Ok()) std::printf("  step failed: %s\n", f.Describe().c_str());
    return f.Ok();
}

// ------------------------------------------------------------------ 宿主空间转换（测试侧造数据用，与 rig 的转换互为逆）
void perm_sign(const MiyuraRigHostConvention& hc, int perm[3], int sign[3]) {
    for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k)
            if (hc.axis_map[3 * j + k] != 0.0) {
                perm[j] = k;
                sign[j] = hc.axis_map[3 * j + k] > 0.0 ? 1 : -1;
            }
}

// 核心空间行主序 4x4 -> 宿主矩阵（按约定的存储顺序），追加到 dst
template <typename T>
void write_host_matrix(const MiyuraRigHostConvention& hc, const double core_rm[16], bool apply_origin, std::vector<T>& dst) {
    int perm[3]{}, sign[3]{};
    perm_sign(hc, perm, sign);
    double Th[4][4]{};
    for (int j = 0; j < 3; ++j)
        for (int l = 0; l < 3; ++l) {
            double v = core_rm[4 * j + l];
            Th[perm[j]][perm[l]] = (sign[j] * sign[l] > 0) ? v : -v;
        }
    for (int j = 0; j < 3; ++j) {
        double v = sign[j] > 0 ? core_rm[4 * j + 3] : -core_rm[4 * j + 3];
        Th[perm[j]][3] = (apply_origin ? hc.reference_origin[perm[j]] : 0.0) + v / hc.unit_scale;
    }
    Th[3][3] = 1.0;
    T m[16]{};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            size_t idx = (hc.matrix_order == MIYURA_RIG_MATRIX_ROW_MAJOR) ? (4 * r + c) : (4 * c + r);
            m[idx] = static_cast<T>(Th[r][c]);
        }
    dst.insert(dst.end(), m, m + 16);
}

template <typename T>
void write_host_point(const MiyuraRigHostConvention& hc, const double core_p[3], std::vector<T>& dst) {
    int perm[3]{}, sign[3]{};
    perm_sign(hc, perm, sign);
    double hp[3]{};
    for (int j = 0; j < 3; ++j) {
        double v = sign[j] > 0 ? core_p[j] : -core_p[j];
        hp[perm[j]] = hc.reference_origin[perm[j]] + v / hc.unit_scale;
    }
    for (int k = 0; k < 3; ++k) dst.push_back(static_cast<T>(hp[k]));
}

// 以 head->tail 为 +X 的核心空间刚体矩阵（行主序）
void core_frame_plus_x(const double head[3], const double tail[3], double out[16]) {
    double x[3] = {tail[0] - head[0], tail[1] - head[1], tail[2] - head[2]};
    double l = std::sqrt(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);
    for (int k = 0; k < 3; ++k) x[k] /= l;
    double aux[3] = {0, 0, 1};
    if (std::fabs(x[2]) > 0.9) { aux[0] = 1; aux[1] = 0; aux[2] = 0; }
    double b[3] = {aux[1] * x[2] - aux[2] * x[1], aux[2] * x[0] - aux[0] * x[2], aux[0] * x[1] - aux[1] * x[0]};
    double bl = std::sqrt(b[0] * b[0] + b[1] * b[1] + b[2] * b[2]);
    for (int k = 0; k < 3; ++k) b[k] /= bl;
    double c[3] = {x[1] * b[2] - x[2] * b[1], x[2] * b[0] - x[0] * b[2], x[0] * b[1] - x[1] * b[0]};
    std::memset(out, 0, 16 * sizeof(double));
    for (int r = 0; r < 3; ++r) {
        out[4 * r + 0] = x[r];
        out[4 * r + 1] = b[r];
        out[4 * r + 2] = c[r];
    }
    out[3] = head[0];
    out[7] = head[1];
    out[11] = head[2];
    out[15] = 1.0;
}

MiyuraRigHostConvention ue_conv() {
    MiyuraRigHostConvention c{};
    c.struct_size = sizeof c;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_UE5, &c) == MIYURA_RIG_OK);
    return c;
}

MiyuraRigFrameInfo make_fi(int64_t f, uint32_t flags, float wx, float wy, float wz) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.flags = flags;
    fi.frame_index = f;
    fi.dt_seconds = 1.0f / 60.0f;
    fi.time_scale = 1.0f;
    fi.global_wind[0] = wx;
    fi.global_wind[1] = wy;
    fi.global_wind[2] = wz;
    fi.blend_weight = 1.0f;
    return fi;
}

// ------------------------------------------------------------------ 合成 UE5 骨架（核心空间设计，再按 UE5 预置转成宿主数据）
struct UeScene {
    rs::Synth syn;
    MiyuraHost::SkeletonData sk;
    MiyuraRigHostConvention ue = ue_conv();
    std::vector<std::vector<double>> frames;  // 每帧 [n x 16] UE 宿主矩阵（分量空间，不含参考原点）
    std::vector<std::vector<double>> arms;    // 每帧 [16] 组件到世界

    UeScene(uint32_t nframes, double origin_scale = 0.0) {
        ue.reference_origin[0] = 1234.0 * origin_scale;
        ue.reference_origin[1] = -4321.0 * origin_scale;
        ue.reference_origin[2] = 98.0 * origin_scale;
        const double kPi = 3.14159265358979323846;
        int ref = syn.add("ref", -1, 0, 0, 0, 1, 0, 0);
        int hips = syn.add("hips", ref, 0, 1, 0, 0, 1.1, 0);
        int spine = syn.add("spine", hips, 0, 1.1, 0, 0, 1.4, 0);
        syn.add("head", spine, 0, 1.4, 0, 0, 1.65, 0);
        for (int i = 0; i < 3; ++i) {
            double a = 2.0 * kPi * i / 3.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 4; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + (k < 3 ? std::to_string(k + 1) : std::string("tip"));
                p = syn.add_dir(nm.c_str(), p, h, d, k < 3 ? 0.1 : 0.05);
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
        syn.build();
        const uint32_t n = static_cast<uint32_t>(syn.bones.size());
        for (const rs::SynBone& b : syn.bones) {
            sk.names.push_back(b.name);
            sk.parents.push_back(b.parent);
        }
        std::vector<double> core_heads;
        for (uint32_t b = 0; b < n; ++b) {
            write_host_matrix(ue, &syn.mats[b * 16], true, sk.restMatrices);
            write_host_point(ue, syn.bones[b].head, sk.heads);
        }
        MiyuraHost::FillTails(sk.parents, sk.heads, sk.tails, sk.flags);
        for (uint32_t f = 0; f < nframes; ++f) {
            std::vector<double> fm;
            double tx = 0.05 * std::sin(0.2 * f), tz = 0.03 * std::cos(0.15 * f);
            for (uint32_t b = 0; b < n; ++b) {
                double m[16];
                std::memcpy(m, &syn.mats[b * 16], sizeof m);
                m[3] += tx;
                m[11] += tz;
                write_host_matrix(ue, m, false, fm);
            }
            frames.push_back(fm);
            double arm[16]{};
            arm[0] = arm[5] = arm[10] = arm[15] = 1.0;
            arm[3] = 0.1 * f;
            std::vector<double> am;
            write_host_matrix(ue, arm, true, am);
            arms.push_back(am);
        }
    }

    MiyuraHost::BuildInput input() const {
        MiyuraHost::BuildInput in;
        in.skeleton = &sk;
        in.rulesJson = rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
        in.presetsJson = rs::test_presets_json();
        for (int k = 0; k < 3; ++k) in.referenceOrigin[k] = ue.reference_origin[k];
        MiyuraHost::ColliderDef c;
        c.boneA = "head";
        c.radius = 10.0;  // cm
        in.colliders.push_back(c);
        return in;
    }
};

void feed(MiyuraHost::RigRuntime& rt, const UeScene& sc, uint32_t f) {
    std::memcpy(rt.InMatrices(), sc.frames[f].data(), sc.frames[f].size() * sizeof(double));
    std::memcpy(rt.ArmWorld(), sc.arms[f].data(), 16 * sizeof(double));
}

MiyuraHost::FrameParams fp(int64_t f) {
    MiyuraHost::FrameParams p;
    p.frameIndex = f;
    p.dtSeconds = 1.0f / 60.0f;
    p.wind[0] = 0.2f;
    p.wind[2] = -0.1f;
    p.turbulence = true;
    return p;
}

}  // namespace

// ------------------------------------------------------------------ 1. 纯胶水
TEST(ue5_preset_convention) {
    MiyuraRigHostConvention c = ue_conv();
    const double* S = c.axis_map;
    double det = S[0] * (S[4] * S[8] - S[5] * S[7]) - S[1] * (S[3] * S[8] - S[5] * S[6]) + S[2] * (S[3] * S[7] - S[4] * S[6]);
    CHECK(det == -1.0);  // 左手
    CHECK(c.unit_scale == 0.01);
    CHECK(c.element_type == MIYURA_RIG_ELEMENT_FLOAT64);
    CHECK(c.quat_order == MIYURA_RIG_QUAT_XYZW);
    CHECK(c.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR);
    CHECK(c.bone_axis == MIYURA_RIG_AXIS_PLUS_X);
    CHECK(c.output_rotation_ref == MIYURA_RIG_OUTPUT_REL_PARENT_POSE);
}

TEST(buffer_plan_and_slot_plan) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    si.skeleton_bone_count = 7;
    si.output_bone_count = 3;
    MiyuraHost::BufferPlan bp = MiyuraHost::BufferPlan::From(si);
    CHECK(bp.inMatrixDoubles == 7u * 16u && bp.outQuatFloats == 12u && bp.outPosFloats == 9u && bp.armWorldDoubles == 16u);

    // 骨架：0 根；1<-0；2<-1（槽位）；3<-2（槽位）；4<-3（随动）；5<-1（无关）；6<-4（随动的随动）
    std::vector<int32_t> parents = {-1, 0, 1, 2, 3, 1, 4};
    std::vector<uint32_t> outs = {3, 2};  // 槽位 0 = 骨 3，槽位 1 = 骨 2（顺序故意与骨下标相反）
    MiyuraHost::SlotPlan sp = MiyuraHost::BuildSlotPlan(outs, parents);
    CHECK(sp.ok);
    CHECK(sp.ops.size() == 4u);  // 骨 2、3（槽位）+ 4、6（随动）；骨 5 的父 1 不在表内且自身非槽位
    if (sp.ops.size() == 4u) {
        CHECK(sp.ops[0].bone == 2u && sp.ops[0].slot == 1 && sp.ops[0].parentOp == -1 && sp.ops[0].parentBone == 1);
        CHECK(sp.ops[1].bone == 3u && sp.ops[1].slot == 0 && sp.ops[1].parentOp == 0);
        CHECK(sp.ops[2].bone == 4u && sp.ops[2].slot == -1 && sp.ops[2].parentOp == 1);
        CHECK(sp.ops[3].bone == 6u && sp.ops[3].slot == -1 && sp.ops[3].parentOp == 2);
    }
    // 父下标不小于子下标：拒绝
    std::vector<int32_t> bad = {1, -1};
    CHECK(!MiyuraHost::BuildSlotPlan({0}, bad).ok);
    // 重复槽位骨：拒绝
    CHECK(!MiyuraHost::BuildSlotPlan({2, 2}, parents).ok);
}

TEST(fill_tails_uses_first_child) {
    std::vector<int32_t> parents = {-1, 0, 1, 1};
    std::vector<double> heads = {0, 0, 0, 10, 0, 0, 20, 0, 0, 10, 5, 0};
    std::vector<double> tails;
    std::vector<uint32_t> flags;
    MiyuraHost::FillTails(parents, heads, tails, flags);
    CHECK(tails[0] == 10.0 && tails[3] == 20.0);              // 骨 0 -> 骨 1；骨 1 -> 首个子（骨 2）
    CHECK(tails[6] == 20.0 && tails[9] == 10.0);              // 叶骨尾 = 头
    CHECK(flags[0] == 0u && flags[1] == 0u && (flags[2] & MIYURA_RIG_BONE_IS_END) && (flags[3] & MIYURA_RIG_BONE_IS_END));
}

TEST(param_metadata_layout) {
    std::vector<MiyuraHost::ParamMeta> meta = MiyuraHost::LoadParamMeta();
    CHECK(meta.size() == miyura_rig_param_count());
    CHECK(!meta.empty());
    size_t seen = 0;
    bool has_basic = false, has_adv = false;
    for (uint32_t tier : {MIYURA_RIG_PARAM_TIER_BASIC, MIYURA_RIG_PARAM_TIER_ADVANCED}) {
        auto groups = MiyuraHost::BuildParamLayout(meta, tier);
        (tier == MIYURA_RIG_PARAM_TIER_BASIC ? has_basic : has_adv) = !groups.empty();
        uint32_t last_group = 0;
        bool first = true;
        for (const auto& g : groups) {
            CHECK(!g.name.empty() && !g.items.empty());
            CHECK(first || g.uiGroup > last_group);
            first = false;
            last_group = g.uiGroup;
            uint32_t last_order = 0;
            for (size_t k = 0; k < g.items.size(); ++k) {
                const auto& m = meta[g.items[k]];
                CHECK(m.info.tier == tier && m.info.ui_group == g.uiGroup);
                CHECK(k == 0 || m.info.ui_order >= last_order);
                last_order = m.info.ui_order;
                ++seen;
            }
        }
    }
    CHECK(has_basic && has_adv);
    CHECK(seen == meta.size());  // 每个参数恰好出现一次
    // 元数据表驱动的 JSON 目标：不手写清单
    bool st = false, hmin1 = false, seed = false, pend_invalid = true;
    for (const auto& m : meta) {
        MiyuraHost::JsonTarget t = MiyuraHost::ResolveJsonTarget(m);
        if (m.name == "stiffness") st = t.valid && t.section == "chain" && t.key == "stiffness" && t.arrayIndex < 0;
        if (m.name == "hinge_min[1]") hmin1 = t.valid && t.section == "nodes" && t.key == "hinge_min" && t.arrayIndex == 1;
        if (m.name == "wind.seed") seed = t.valid && t.section == "wind" && t.key == "seed";
        if (m.Pending() && t.valid) pend_invalid = false;
    }
    CHECK(st && hmin1 && seed && pend_invalid);
    // 扩展参数：一律进 advanced 层；带扩展键前缀的名字解析为 extensions.<xN>.<key>
    for (const auto& m : meta) {
        if (!m.Extension()) continue;
        CHECK(m.Advanced() && m.UiTier() == MIYURA_RIG_PARAM_TIER_ADVANCED);
        MiyuraHost::JsonTarget t = MiyuraHost::ResolveJsonTarget(m);
        if (!m.Pending() && m.name.find('.') != std::string::npos)
            CHECK(t.valid && t.section == "extensions" && !t.sub.empty() && t.key == m.name.substr(m.name.find('.') + 1));
    }
}

// ------------------------------------------------------------------ 2. UE5 约定 vs Blender 约定：同一物理场景核心输出逐位一致
TEST(ue5_vs_blender_same_physics_bitwise) {
    MiyuraRigHostConvention bl{}, ue = ue_conv();
    bl.struct_size = sizeof bl;
    CHECK(miyura_rig_get_host_preset(MIYURA_RIG_HOST_PRESET_BLENDER, &bl) == MIYURA_RIG_OK);
    ue.reference_origin[0] = 1234567.0;
    ue.reference_origin[1] = -7654321.0;
    ue.reference_origin[2] = 98765.0;

    struct BoneDef { const char* name; int parent; uint32_t flags; double h[3], t[3]; };
    const BoneDef defs[4] = {
        {"ref", -1, MIYURA_RIG_BONE_HAS_ANIMATION, {0, 0, 0}, {1, 0, 0}},
        {"hips", 0, MIYURA_RIG_BONE_HAS_ANIMATION, {0, 1, 0}, {0, 1.25, 0}},
        {"skirt_1", 1, 0, {0.25, 1, 0}, {0.25, 0.75, 0}},
        {"skirt_2", 2, 0, {0.25, 0.75, 0}, {0.25, 0.5, 0}},
    };
    double core_ue[4][16], core_bl[4][16];
    for (int b = 0; b < 4; ++b) {
        if (b < 2) {
            std::memset(core_ue[b], 0, sizeof core_ue[b]);
            core_ue[b][0] = core_ue[b][5] = core_ue[b][10] = core_ue[b][15] = 1.0;
            core_ue[b][3] = defs[b].h[0];
            core_ue[b][7] = defs[b].h[1];
            core_ue[b][11] = defs[b].h[2];
            std::memcpy(core_bl[b], core_ue[b], sizeof core_bl[b]);
        } else {
            core_frame_plus_x(defs[b].h, defs[b].t, core_ue[b]);
            // Blender 骨段沿宿主 +Y（= 核心 -Z）：令核心 -Z 沿 (0,-1,0)
            std::memset(core_bl[b], 0, sizeof core_bl[b]);
            core_bl[b][0] = 1.0;
            core_bl[b][6] = -1.0;
            core_bl[b][9] = 1.0;
            core_bl[b][3] = defs[b].h[0];
            core_bl[b][7] = defs[b].h[1];
            core_bl[b][11] = defs[b].h[2];
            core_bl[b][15] = 1.0;
        }
    }

    // UE5：经胶水
    MiyuraHost::SkeletonData sk;
    for (int b = 0; b < 4; ++b) {
        sk.names.push_back(defs[b].name);
        sk.parents.push_back(defs[b].parent);
        write_host_matrix(ue, core_ue[b], true, sk.restMatrices);
        write_host_point(ue, defs[b].h, sk.heads);
        write_host_point(ue, defs[b].t, sk.tails);
    }
    sk.flags.assign(4, 0u);
    MiyuraHost::BuildInput in;
    in.skeleton = &sk;
    in.rulesJson = rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/naming_rules.json");
    in.presetsJson = rs::test_presets_json();
    for (int k = 0; k < 3; ++k) in.referenceOrigin[k] = ue.reference_origin[k];
    MiyuraHost::ColliderDef cd;
    cd.boneA = "hips";
    cd.radius = 5.0;
    in.colliders.push_back(cd);
    MiyuraHost::RigRuntime rt;
    MiyuraHost::BuildReport rep;
    MiyuraHost::RigFailure f = rt.Build(in, &rep);
    if (!f.Ok()) std::printf("  ue build: %s\n", f.Describe().c_str());
    CHECK(f.Ok());
    CHECK(rep.builtChains == 1u && rep.outputBones == 2u && rep.colliders == 1u);

    // Blender：直接走 rig
    MiyuraRigSession* s_bl = nullptr;
    {
        rs::Ctx cx;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_host_convention(cx.c, &bl, &e) == MIYURA_RIG_OK);
        cx.load_rules_file();
        cx.load_presets(rs::test_presets_json());
        MiyuraRigBoneEntry entries[4]{};
        std::vector<float> mf, hf, tf;
        for (int b = 0; b < 4; ++b) {
            entries[b].name = defs[b].name;
            entries[b].name_len = std::strlen(defs[b].name);
            entries[b].parent = defs[b].parent;
            entries[b].flags = defs[b].flags;
            write_host_matrix(bl, core_bl[b], true, mf);
            write_host_point(bl, defs[b].h, hf);
            write_host_point(bl, defs[b].t, tf);
        }
        MiyuraRigSkeletonDesc sd{};
        sd.struct_size = sizeof sd;
        sd.bone_count = 4;
        sd.bones = entries;
        sd.rest_matrices = mf.data();
        sd.head_positions = hf.data();
        sd.tail_positions = tf.data();
        CHECK(miyura_rig_load_skeleton(cx.c, &sd, &e) == MIYURA_RIG_OK);
        cx.accept_suggestions();
        cx.discover_group();
        MiyuraRigColliderPrim cp{};
        cp.shape = MIYURA_RIG_SHAPE_SPHERE;
        cp.bone_a = 1;
        cp.bone_b = MIYURA_RIG_BONE_NONE;
        cp.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        cp.radius = 0.05;
        CHECK(miyura_rig_set_collider_prims(cx.c, &cp, 1, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(cx.c, &so, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        CHECK(miyura_rig_build_model(cx.c, &bo, &e) == MIYURA_RIG_OK);
        MiyuraRigSessionConfig sc = MiyuraHost::DefaultSessionConfig();
        CHECK(miyura_rig_session_create(cx.c, &sc, &s_bl, &e) == MIYURA_RIG_OK);
    }
    if (!rt.Valid() || !s_bl) return;

    for (uint32_t fr = 0; fr < 15; ++fr) {
        double arm_c[16]{};
        arm_c[0] = arm_c[5] = arm_c[10] = arm_c[15] = 1.0;
        arm_c[3] = 0.125 * fr;
        arm_c[7] = 0.0625 * (fr % 4);
        arm_c[11] = -0.0625 * (fr % 3);
        std::vector<float> arm_bl, mats_bl;
        std::vector<double> arm_ue, mats_ue;
        write_host_matrix(bl, arm_c, true, arm_bl);
        write_host_matrix(ue, arm_c, true, arm_ue);
        for (int b = 0; b < 4; ++b) {
            write_host_matrix(bl, core_bl[b], false, mats_bl);
            write_host_matrix(ue, core_ue[b], false, mats_ue);
        }
        std::memcpy(rt.InMatrices(), mats_ue.data(), mats_ue.size() * sizeof(double));
        std::memcpy(rt.ArmWorld(), arm_ue.data(), 16 * sizeof(double));
        MiyuraHost::FrameParams p;
        p.frameIndex = fr;
        p.dtSeconds = 1.0f / 60.0f;
        p.wind[0] = 0.25f;
        p.wind[1] = -0.125f;  // UE 的 Y = 核心 Z
        p.turbulence = true;
        CHECK(step_ok(rt, p));
        MiyuraRigFrameInfo fi = make_fi(fr, MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE, 0.25f, 0.125f, 0.0f);
        float q[8]{}, pos[6]{};
        CHECK(miyura_rig_session_step_online(s_bl, mats_bl.data(), arm_bl.data(), &fi, q, pos, nullptr, nullptr) == MIYURA_RIG_OK);
        MiyuraRigSession* s_ue = rt.Session();
        CHECK(s_ue->core_out_pos.size() == s_bl->core_out_pos.size());
        CHECK(std::memcmp(s_bl->core_out_pos.data(), s_ue->core_out_pos.data(), s_bl->core_out_pos.size() * sizeof(MiyuraVec3)) == 0);
        CHECK(std::memcmp(s_bl->core_out_mu.data(), s_ue->core_out_mu.data(), s_bl->core_out_mu.size() * sizeof(MiyuraMat4x4)) == 0);
        for (int k = 0; k < 8; ++k) CHECK(std::isfinite(rt.OutQuats()[k]));
    }
    miyura_rig_session_destroy(s_bl);
}

// ------------------------------------------------------------------ 3. 逐帧 step_online 与 bake_offline 逐位一致
TEST(step_online_equals_bake_offline) {
    const uint32_t F = 18;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime a, b;
    MiyuraHost::BuildReport rep;
    MiyuraHost::RigFailure f = a.Build(in, &rep);
    if (!f.Ok()) std::printf("  build: %s\n", f.Describe().c_str());
    CHECK(f.Ok());
    CHECK(b.Build(in).Ok());
    if (!a.Valid() || !b.Valid()) return;
    CHECK(rep.builtChains == 3u && rep.colliders == 1u);
    CHECK(a.OutputBones().size() == 9u);  // 3 条链 x 3 根物理骨（tip 为末端骨，不在候选里）
    const uint32_t nb = a.Info().skeleton_bone_count, no = a.Info().output_bone_count;
    CHECK(nb == sc.sk.Count());

    std::vector<float> online(static_cast<size_t>(F) * no * 4);
    for (uint32_t i = 0; i < F; ++i) {
        feed(a, sc, i);
        CHECK(step_ok(a, fp(i)));
        std::memcpy(&online[static_cast<size_t>(i) * no * 4], a.OutQuats(), no * 4 * sizeof(float));
    }
    std::vector<double> all_m, all_a;
    std::vector<MiyuraRigFrameInfo> fis;
    for (uint32_t i = 0; i < F; ++i) {
        all_m.insert(all_m.end(), sc.frames[i].begin(), sc.frames[i].end());
        all_a.insert(all_a.end(), sc.arms[i].begin(), sc.arms[i].end());
        MiyuraRigFrameInfo fi = make_fi(i, MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE | MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE, 0.2f, 0.0f, -0.1f);
        fis.push_back(fi);
    }
    std::vector<float> baked(static_cast<size_t>(F) * no * 4);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_bake_offline(b.Session(), all_m.data(), all_a.data(), fis.data(), F, baked.data(), nullptr, nullptr, &e) ==
          MIYURA_RIG_OK);
    CHECK(std::memcmp(online.data(), baked.data(), online.size() * sizeof(float)) == 0);
    // 物理确实在动（不是全部原样输出静止姿态）
    bool moved = false;
    for (size_t i = 4 * no; i < online.size() && !moved; ++i) moved = online[i] != online[i % (4 * no)];
    CHECK(moved);
}

// ------------------------------------------------------------------ 4. 帧循环零堆分配
TEST(frame_loop_zero_allocation) {
    const uint32_t F = 12;
    UeScene sc(F, 1.0);
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                         MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT,
                         MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY}) {
        MiyuraHost::BuildInput in = sc.input();
        in.session.time_policy = pol;
        if (pol == MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT) {
            in.session.fixed_step_ref_frames = 0.0f;
            in.session.max_substeps = 1u;
            in.session.max_variable_step_ref_frames = 4.0f;
        }
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(in);
        if (!f.Ok()) std::printf("  build(policy %u): %s\n", pol, f.Describe().c_str());
        CHECK(f.Ok());
        if (!rt.Valid()) continue;
        size_t allocs = 0;
        {
            AllocScope scope;
            for (uint32_t i = 0; i < F; ++i) {
                feed(rt, sc, i);
                MiyuraHost::RigFailure sf = rt.Step(fp(i));
                if (!sf.Ok()) ++allocs;  // 失败路径会构造字符串；成功路径下此处恒不执行
            }
            allocs += scope.count();
        }
        CHECK(allocs == 0u);
        // 重置帧同样零分配
        {
            AllocScope scope;
            MiyuraHost::FrameParams p = fp(F);
            p.reset = true;
            feed(rt, sc, 0);
            CHECK(step_ok(rt, p));
            CHECK(scope.count() == 0u);
        }
    }
}

// ------------------------------------------------------------------ 5. 参数热更新：热更新或重建两条路径
TEST(update_params_hot_or_rebuild) {
    const uint32_t F = 6;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(in).Ok());
    if (!rt.Valid()) return;
    for (uint32_t i = 0; i < 3; ++i) {
        feed(rt, sc, i);
        CHECK(step_ok(rt, fp(i)));
    }
    MiyuraHost::RigFailure uf;
    std::string np = rs::test_presets_json(0.9);  // 铰链限位改变：参数类改动
    MiyuraHost::RigRuntime::UpdateResult r = rt.UpdateParams(np, &uf);
    std::printf("  update_params path: %s\n", r == MiyuraHost::RigRuntime::UpdateResult::Hot ? "hot" : "rebuild-or-failed");
    if (r == MiyuraHost::RigRuntime::UpdateResult::Failed) std::printf("  update: %s\n", uf.Describe().c_str());
    CHECK(r == MiyuraHost::RigRuntime::UpdateResult::Hot || r == MiyuraHost::RigRuntime::UpdateResult::NeedsRebuild);
    if (r == MiyuraHost::RigRuntime::UpdateResult::NeedsRebuild) {
        in.presetsJson = np;  // 重建路径：同样的输入描述换上新预设
        CHECK(rt.Build(in).Ok());
    }
    for (uint32_t i = 3; i < F; ++i) {
        feed(rt, sc, i);
        CHECK(step_ok(rt, fp(i)));
    }
    // 非法预设：失败且会话仍可用
    MiyuraHost::RigFailure bad;
    CHECK(rt.UpdateParams("{not json", &bad) == MiyuraHost::RigRuntime::UpdateResult::Failed);
    CHECK(!bad.Ok());
    feed(rt, sc, 0);
    CHECK(step_ok(rt, fp(F)));
    // 重建路径（节点在 NeedsRebuild 时的做法）：同一个对象上再次 Build，旧会话被替换
    in.presetsJson = rs::test_presets_json(1.0);
    CHECK(rt.Build(in).Ok());
    feed(rt, sc, 0);
    CHECK(step_ok(rt, fp(0)));
}

// ------------------------------------------------------------------ 6. 组件缩放
namespace {

// 同一物理形体、组件缩放 s 的一组数据：骨架（组件空间厘米）= 对照组 / s，每帧组件矩阵 = 对照组旋转平移 x 缩放 s
struct ScaledScene {
    UeScene base;
    double s;
    MiyuraHost::SkeletonData sk;
    std::vector<std::vector<double>> frames, arms;

    ScaledScene(uint32_t nframes, double scale) : base(nframes, 0.0), s(scale) {
        sk = base.sk;
        const size_t n = sk.Count();
        for (size_t i = 0; i < n; ++i)
            for (size_t k = 0; k < 3; ++k) {
                sk.restMatrices[16 * i + 12 + k] /= s;
                sk.heads[3 * i + k] /= s;
                sk.tails[3 * i + k] /= s;
            }
        frames = base.frames;
        for (std::vector<double>& fm : frames)
            for (size_t i = 0; i < n; ++i)
                for (size_t k = 0; k < 3; ++k) fm[16 * i + 12 + k] /= s;
        // 旋转 Rz(30 deg) * Rx(90 deg) 加每帧平移（厘米，列主序）
        const double kPi = 3.14159265358979323846, a = 30.0 * kPi / 180.0;
        const double Rz[3][3] = {{std::cos(a), -std::sin(a), 0}, {std::sin(a), std::cos(a), 0}, {0, 0, 1}};
        const double Rx[3][3] = {{1, 0, 0}, {0, 0, -1}, {0, 1, 0}};
        double R[3][3]{};
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c)
                for (int k = 0; k < 3; ++k) R[r][c] += Rz[r][k] * Rx[k][c];
        for (uint32_t f = 0; f < nframes; ++f) arms.push_back(ArmAt(R, s, f));
    }

    static std::vector<double> ArmAt(const double R[3][3], double scale, uint32_t f) {
        std::vector<double> m(16, 0.0);
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) m[static_cast<size_t>(4 * c + r)] = R[r][c] * scale;
        m[12] = 50.0 + 10.0 * f;
        m[13] = -20.0;
        m[14] = 30.0;
        m[15] = 1.0;
        return m;
    }

    MiyuraHost::BuildInput input() const {
        MiyuraHost::BuildInput in = base.input();
        in.skeleton = &sk;
        for (MiyuraHost::ColliderDef& c : in.colliders) c.radius /= s;  // 碰撞体半径是骨架局部（组件空间）长度
        in.hasArmatureWorld = true;
        std::memcpy(in.armatureWorld, arms[0].data(), 16 * sizeof(double));
        return in;
    }
};

struct RunOut {
    std::vector<float> quat, pos;
    uint32_t no = 0;
};

// 直接走 ABI 步进，同时取位置输出（胶水本身不取位置）
bool run_frames(MiyuraHost::RigRuntime& rt, const ScaledScene& sc, uint32_t F, RunOut& out) {
    out.no = rt.Info().output_bone_count;
    out.quat.assign(static_cast<size_t>(F) * out.no * 4, 0.0f);
    out.pos.assign(static_cast<size_t>(F) * out.no * 3, 0.0f);
    for (uint32_t i = 0; i < F; ++i) {
        MiyuraRigFrameInfo fi = make_fi(i, MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE | MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE, 0.2f, 0.0f, -0.1f);
        MiyuraRigError e = new_err();
        if (miyura_rig_session_step_online(rt.Session(), sc.frames[i].data(), sc.arms[i].data(), &fi, &out.quat[static_cast<size_t>(i) * out.no * 4],
                                           &out.pos[static_cast<size_t>(i) * out.no * 3], nullptr, &e) != MIYURA_RIG_OK) {
            std::printf("  step %u failed: code %u\n", i, e.code);
            return false;
        }
    }
    return true;
}

}  // namespace

TEST(ue5_armature_world_scale_equivalence) {
    const uint32_t F = 20;
    ScaledScene ref(F, 1.0);
    MiyuraHost::RigRuntime r0;
    MiyuraHost::BuildReport rep0;
    MiyuraHost::RigFailure f0 = r0.Build(ref.input(), &rep0);
    if (!f0.Ok()) std::printf("  build(s=1): %s\n", f0.Describe().c_str());
    CHECK(f0.Ok());
    if (!r0.Valid()) return;
    RunOut o0;
    CHECK(run_frames(r0, ref, F, o0));
    bool moved = false;
    for (size_t i = 4 * o0.no; i < o0.quat.size() && !moved; ++i) moved = o0.quat[i] != o0.quat[i % (4 * o0.no)];
    CHECK(moved);

    for (double s : {2.0, 0.01}) {
        ScaledScene sc(F, s);
        MiyuraHost::RigRuntime r1;
        MiyuraHost::BuildReport rep1;
        MiyuraHost::RigFailure f1 = r1.Build(sc.input(), &rep1);
        if (!f1.Ok()) std::printf("  build(s=%g): %s\n", s, f1.Describe().c_str());
        CHECK(f1.Ok());
        if (!r1.Valid()) continue;
        CHECK(rep1.discoveredChains == rep0.discoveredChains && rep1.builtChains == rep0.builtChains);
        CHECK(rep1.totalNodes == rep0.totalNodes && rep1.outputBones == rep0.outputBones && rep1.colliders == rep0.colliders);
        CHECK(r1.OutputBones() == r0.OutputBones());
        RunOut o1;
        CHECK(run_frames(r1, sc, F, o1));
        CHECK(o1.quat.size() == o0.quat.size());
        double maxq = 0.0, maxp = 0.0;
        for (size_t i = 0; i < o0.quat.size() && i < o1.quat.size(); i += 4) {
            double dot = 0.0;
            for (size_t k = 0; k < 4; ++k) dot += static_cast<double>(o0.quat[i + k]) * o1.quat[i + k];
            const double sg = dot < 0.0 ? -1.0 : 1.0;
            for (size_t k = 0; k < 4; ++k) maxq = std::fmax(maxq, std::fabs(o0.quat[i + k] - sg * o1.quat[i + k]));
        }
        for (size_t i = 0; i < o0.pos.size() && i < o1.pos.size(); ++i) {
            const double want = static_cast<double>(o0.pos[i]) / s;  // 局部位置按 1/s 一致
            maxp = std::fmax(maxp, std::fabs(want - o1.pos[i]) / std::fmax(1.0, std::fabs(want)));
        }
        std::printf("  s=%g: max quat diff %.3g, max rel pos diff %.3g\n", s, maxq, maxp);
        CHECK(maxq < 1e-4);
        CHECK(maxp < 1e-4);
    }
}

TEST(ue5_armature_world_scale_guards) {
    const uint32_t F = 4;
    const float sentinel = 777.0f;
    // 声明 s = 2：帧级传 2.01 -> 506，输出缓冲不被写；回到 2.0 恢复
    {
        ScaledScene sc(F, 2.0);
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(sc.input()).Ok());
        if (!rt.Valid()) return;
        const uint32_t no = rt.Info().output_bone_count;
        std::vector<float> q(static_cast<size_t>(no) * 4, sentinel), p(static_cast<size_t>(no) * 3, sentinel);
        ScaledScene bad(F, 2.01);
        MiyuraRigFrameInfo fi = make_fi(0, MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE, 0.0f, 0.0f, 0.0f);
        MiyuraRigError e = new_err();
        MiyuraRigStatus st = miyura_rig_session_step_online(rt.Session(), sc.frames[0].data(), bad.arms[0].data(), &fi, q.data(), p.data(), nullptr, &e);
        CHECK(st == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(e.code == MIYURA_RIG_CODE_SCALE_MISMATCH);
        bool untouched = true;
        for (float v : q) untouched = untouched && v == sentinel;
        for (float v : p) untouched = untouched && v == sentinel;
        CHECK(untouched);
        // 经胶水 Step：失败信息带出 506
        std::memcpy(rt.InMatrices(), sc.frames[0].data(), sc.frames[0].size() * sizeof(double));
        std::memcpy(rt.ArmWorld(), bad.arms[0].data(), 16 * sizeof(double));
        MiyuraHost::RigFailure sf = rt.Step(fp(0));
        CHECK(!sf.Ok() && sf.code == MIYURA_RIG_CODE_SCALE_MISMATCH && sf.status == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        // 失败不改会话：声明值的帧仍可步进
        std::memcpy(rt.ArmWorld(), sc.arms[0].data(), 16 * sizeof(double));
        CHECK(step_ok(rt, fp(0)));
        // 容差内（相对 5e-4）放行
        ScaledScene tol(F, 2.0 * 1.0005);
        std::memcpy(rt.ArmWorld(), tol.arms[1].data(), 16 * sizeof(double));
        CHECK(step_ok(rt, fp(1)));
    }
    // 不声明、帧级 s = 2 -> 506
    {
        ScaledScene sc(F, 2.0);
        MiyuraHost::BuildInput in = sc.input();
        in.hasArmatureWorld = false;
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure bf = rt.Build(in);
        if (!bf.Ok()) std::printf("  build(undeclared): %s\n", bf.Describe().c_str());
        CHECK(bf.Ok());
        if (!rt.Valid()) return;
        std::memcpy(rt.InMatrices(), sc.frames[0].data(), sc.frames[0].size() * sizeof(double));
        std::memcpy(rt.ArmWorld(), sc.arms[0].data(), 16 * sizeof(double));
        MiyuraHost::RigFailure sf = rt.Step(fp(0));
        CHECK(!sf.Ok() && sf.code == MIYURA_RIG_CODE_SCALE_MISMATCH);
    }
    // 非均匀缩放的 armatureWorld -> Build 返回 417，且不留下会话
    {
        ScaledScene sc(F, 1.0);
        MiyuraHost::BuildInput in = sc.input();
        for (size_t k = 0; k < 3; ++k) in.armatureWorld[4 + k] *= 1.5;  // 第二列多拉伸 1.5 倍
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure bf = rt.Build(in);
        CHECK(!bf.Ok() && bf.code == MIYURA_RIG_CODE_NON_UNIFORM_SCALE && bf.status == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(!rt.Valid());
    }
    // 辅助函数
    {
        ScaledScene sc(F, 0.01);
        CHECK(std::fabs(MiyuraHost::UniformScaleOf(sc.arms[0].data()) - 0.01) < 1e-12);
        CHECK(MiyuraHost::ScaleChanged(2.0, 2.01) && !MiyuraHost::ScaleChanged(2.0, 2.001) && !MiyuraHost::ScaleChanged(2.0, 2.0));
    }
}

// ------------------------------------------------------------------ rig ABI 1.5 对齐
namespace {

// 跑 F 帧，返回全部输出四元数
std::vector<float> run_frames(MiyuraHost::RigRuntime& rt, const UeScene& sc, uint32_t F, uint32_t from = 0) {
    std::vector<float> out;
    for (uint32_t i = from; i < F; ++i) {
        feed(rt, sc, i);
        CHECK(step_ok(rt, fp(i)));
        out.insert(out.end(), rt.OutQuats(), rt.OutQuats() + rt.Plan().outQuatFloats);
    }
    return out;
}

bool same_floats(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}

std::vector<double> host_pt(const UeScene& sc, double x, double y, double z) {
    std::vector<double> v;
    const double p[3] = {x, y, z};
    write_host_point(sc.ue, p, v);
    return v;
}

// 在核心空间线段周围撒点，转成 UE 宿主空间并挂到 bone（权重 1）
void ring_verts(const UeScene& sc, MiyuraHost::SkinData& s, uint32_t bone, const double h[3], const double t[3], double r, int n) {
    for (int i = 0; i < n; ++i) {
        const double u = (i + 0.5) / n, a = 2.4 * i;
        const double p[3] = {h[0] + u * (t[0] - h[0]) + r * std::cos(a), h[1] + u * (t[1] - h[1]), h[2] + u * (t[2] - h[2]) + r * std::sin(a)};
        write_host_point(sc.ue, p, s.positions);
        if (s.weightOffsets.empty()) s.weightOffsets.push_back(0);
        s.weightBones.push_back(bone);
        s.weights.push_back(1.0f);
        s.weightOffsets.push_back(static_cast<uint32_t>(s.weightBones.size()));
    }
}

uint32_t bone_of(const UeScene& sc, const char* nm) {
    for (uint32_t i = 0; i < sc.sk.Count(); ++i)
        if (sc.sk.names[i] == nm) return i;
    return 0xFFFFFFFFu;
}

}  // namespace

// 帧信息尾部：逐帧 Step 与一次 BakeOffline 逐位一致；暂停 / 跳过 / mc 覆盖都改变输出
TEST(p6_frame_tail_step_equals_bake) {
    const uint32_t F = 14;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    auto params = [&](uint32_t i) {
        MiyuraHost::FrameParams p = fp(i);
        if (i == 4) p.pause = true;
        if (i == 6) p.skip = true;
        if (i >= 8) p.moveCancelOverride = 0.6f;
        return p;
    };
    MiyuraHost::RigRuntime a, b, c;
    CHECK(a.Build(in).Ok() && b.Build(in).Ok() && c.Build(in).Ok());
    if (!a.Valid() || !b.Valid() || !c.Valid()) return;
    std::vector<float> online, plain;
    std::vector<double> allM, allA;
    std::vector<MiyuraHost::FrameParams> fps;
    for (uint32_t i = 0; i < F; ++i) {
        feed(a, sc, i);
        CHECK(step_ok(a, params(i)));
        online.insert(online.end(), a.OutQuats(), a.OutQuats() + a.Plan().outQuatFloats);
        allM.insert(allM.end(), sc.frames[i].begin(), sc.frames[i].end());
        allA.insert(allA.end(), sc.arms[i].begin(), sc.arms[i].end());
        fps.push_back(params(i));
    }
    std::vector<float> baked;
    MiyuraHost::RigFailure f = b.BakeOffline(allM, allA, fps, baked);
    if (!f.Ok()) std::printf("  bake: %s\n", f.Describe().c_str());
    CHECK(f.Ok());
    CHECK(same_floats(online, baked));
    plain = run_frames(c, sc, F);
    CHECK(!same_floats(online, plain));
    // 越界 mc 覆盖被拒
    MiyuraHost::FrameParams bad = fp(F);
    bad.moveCancelOverride = 1.5f;
    feed(c, sc, 0);
    CHECK(!c.Step(bad).Ok());
    std::vector<float> o2;
    CHECK(!b.BakeOffline(allM, std::vector<double>(16), fps, o2).Ok());
}

// 会话级输入：都能经胶水设置、改变输出，非法值被拒且不改状态
TEST(p6_session_inputs) {
    const uint32_t F = 16;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime base;
    CHECK(base.Build(in).Ok());
    if (!base.Valid()) return;
    const std::vector<float> ref = run_frames(base, sc, F);

    {  // 地面（构建期开）：地面抬到裙摆中段
        MiyuraHost::BuildInput g = in;
        g.hasGround = true;
        // 构建位 HINGE_YIELD | GROUND_FINAL_CLAMP 由胶水按 hasGround 自动叠加，宿主不必再写
        std::vector<double> gp = host_pt(sc, 0, 0.85, 0), gn0 = host_pt(sc, 0, 0, 0), gn1 = host_pt(sc, 0, 1, 0);
        for (int k = 0; k < 3; ++k) {
            g.groundPoint[k] = gp[k];
            g.groundNormal[k] = gn1[k] - gn0[k];
        }
        g.groundMargin = 0.0;
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(g);
        if (!f.Ok()) std::printf("  ground build: %s\n", f.Describe().c_str());
        CHECK(f.Ok());
        if (rt.Valid()) CHECK(!same_floats(ref, run_frames(rt, sc, F)));
        // 关闭后与基线逐位相同
        MiyuraHost::RigRuntime off;
        CHECK(off.Build(g).Ok());
        if (off.Valid()) {
            CHECK(off.SetGround(false, nullptr, nullptr, 0.0).Ok());
            CHECK(same_floats(ref, run_frames(off, sc, F)));
        }
    }
    {  // 动态球：放在裙链 0 的中段
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(in).Ok());
        MiyuraRigDynamicCollider d;
        std::memset(&d, 0, sizeof d);
        d.type = 1;
        d.radius = 12.0f;
        std::vector<double> c = host_pt(sc, 0.3, 0.85, 0.0);
        for (int k = 0; k < 3; ++k) d.point_a[k] = c[k];
        CHECK(rt.SetDynamicColliders({d}).Ok());
        CHECK(!same_floats(ref, run_frames(rt, sc, F)));
        MiyuraRigDynamicCollider bad = d;
        bad.type = 9;
        CHECK(!rt.SetDynamicColliders({bad}).Ok());
        CHECK(rt.SetDynamicColliders({}).Ok());
    }
    {  // 逐节点外力
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(in).Ok());
        std::vector<float> fz(static_cast<size_t>(rt.Info().total_node_count) * 3, 0.0f);
        for (size_t i = 0; i < fz.size(); i += 3) fz[i] = 0.05f;
        CHECK(rt.SetNodeForces(fz.data()).Ok());
        CHECK(!same_floats(ref, run_frames(rt, sc, F)));
        CHECK(rt.SetNodeForces(nullptr).Ok());
    }
    {  // 逐链帧标志与逐链 mc 覆盖
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(in).Ok());
        CHECK(rt.SetChainFrameFlags(-1, MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION).Ok());
        CHECK(!rt.SetChainFrameFlags(99, 0).Ok());
        CHECK(rt.SetChainMoveCancelOverride(0, 1.0f).Ok());
        CHECK(!rt.SetChainMoveCancelOverride(0, 2.0f).Ok());
        CHECK(!same_floats(ref, run_frames(rt, sc, F)));
    }
    {  // 预热：立即与推迟
        MiyuraHost::RigRuntime w, d;
        CHECK(w.Build(in).Ok() && d.Build(in).Ok());
        feed(w, sc, 0);
        MiyuraHost::RigFailure wf = w.Warmup(8);
        if (!wf.Ok()) std::printf("  warmup: %s\n", wf.Describe().c_str());
        CHECK(wf.Ok());
        CHECK(!same_floats(ref, run_frames(w, sc, F)));
        CHECK(d.SetDeferredWarmup(8).Ok());
        CHECK(!same_floats(ref, run_frames(d, sc, F)));
    }
}

// .miyura：分析模式导出 → 资产模式建会话，逐帧输出逐位相同；资产信息标识资产模式
TEST(p6_asset_roundtrip) {
    const uint32_t F = 12;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime a;
    CHECK(a.Build(in).Ok());
    if (!a.Valid()) return;
    std::string doc;
    MiyuraHost::RigFailure ef = a.ExportAsset(doc);
    if (!ef.Ok()) std::printf("  export: %s\n", ef.Describe().c_str());
    CHECK(ef.Ok() && !doc.empty());
    CHECK(a.AssetInfo().mode == 0u);
    MiyuraHost::BuildInput ai;
    ai.skeleton = &sc.sk;
    for (int k = 0; k < 3; ++k) ai.referenceOrigin[k] = sc.ue.reference_origin[k];
    ai.assetText = doc;
    MiyuraHost::RigRuntime b;
    MiyuraHost::BuildReport rep;
    MiyuraHost::RigFailure bf = b.Build(ai, &rep);
    if (!bf.Ok()) std::printf("  asset build: %s\n", bf.Describe().c_str());
    CHECK(bf.Ok());
    if (!b.Valid()) return;
    CHECK(b.AssetInfo().mode == 1u && rep.builtChains == 3u);
    CHECK(same_floats(run_frames(a, sc, F), run_frames(b, sc, F)));
    std::string doc2;
    CHECK(b.ExportAsset(doc2).Ok() && doc2 == doc);
    ai.assetText = "{";
    MiyuraHost::RigRuntime c;
    CHECK(!c.Build(ai).Ok() && !c.Valid());
}

// 构建期能力：蒙皮 + 网格拟合、世界碰撞体（含二级层）、X4、实例级扩展参数、自动 X2 / 跨链目标、选择 / 构建位、参考骨推导 推导查询
TEST(p6_build_capabilities) {
    const uint32_t F = 10;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime base;
    CHECK(base.Build(in).Ok());
    if (!base.Valid()) return;
    const std::vector<float> ref = run_frames(base, sc, F);

    {  // 蒙皮 + 网格拟合：脊柱与头各拟合出原语
        MiyuraHost::SkinData skin;
        const double sh[3] = {0, 1.1, 0}, st[3] = {0, 1.4, 0}, hh[3] = {0, 1.4, 0}, ht[3] = {0, 1.65, 0};
        ring_verts(sc, skin, bone_of(sc, "spine"), sh, st, 0.12, 40);
        ring_verts(sc, skin, bone_of(sc, "head"), hh, ht, 0.09, 40);
        MiyuraHost::BuildInput m = in;
        m.skin = &skin;
        m.meshFit.enabled = true;
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(m);
        if (!f.Ok()) std::printf("  meshfit build: %s\n", f.Describe().c_str());
        CHECK(f.Ok());
        if (rt.Valid()) {
            MiyuraRigMeshFitInfo mi;
            std::memset(&mi, 0, sizeof mi);
            mi.struct_size = sizeof mi;
            CHECK(miyura_rig_get_mesh_fit_info(rt.Context(), &mi) == MIYURA_RIG_OK);
            CHECK(mi.valid == 1u && mi.fitted_count >= 1u && mi.vertex_count == 80u);
        }
        // [宿主对齐] Blender 口径：没有蒙皮、或有世界碰撞体时不跑拟合（不报错），结果与不开拟合逐位相同
        MiyuraHost::BuildInput nm = in;
        nm.meshFit.enabled = true;
        MiyuraHost::RigRuntime noSkin;
        CHECK(noSkin.Build(nm).Ok());
        if (noSkin.Valid()) CHECK(same_floats(ref, run_frames(noSkin, sc, F)));
        MiyuraHost::BuildInput wm = m;
        MiyuraHost::WorldColliderDef far;
        far.bone = "hips";
        far.shapeHint = MIYURA_RIG_WORLD_COLLIDER_SPHERE;
        far.dimensions[0] = far.dimensions[1] = far.dimensions[2] = 1.0;
        far.worldMatrix[12] = 1.0e4;  // 远离全部节点，只用来触发“有世界碰撞体”
        wm.worldColliders.push_back(far);
        MiyuraHost::RigRuntime withWorld;
        CHECK(withWorld.Build(wm).Ok());
        if (withWorld.Valid()) {
            MiyuraRigMeshFitInfo mi;
            std::memset(&mi, 0, sizeof mi);
            mi.struct_size = sizeof mi;
            miyura_rig_get_mesh_fit_info(withWorld.Context(), &mi);
            CHECK(mi.valid == 0u && mi.fitted_count == 0u);
        }
    }
    {  // 世界碰撞体：主层改变输出；二级层不开帧标志时与基线逐位相同，开了才生效
        MiyuraHost::WorldColliderDef w;
        w.bone = "hips";
        w.shapeHint = MIYURA_RIG_WORLD_COLLIDER_SPHERE;
        w.dimensions[0] = w.dimensions[1] = w.dimensions[2] = 24.0;
        std::vector<double> c = host_pt(sc, 0.3, 0.85, 0.0);
        for (int k = 0; k < 3; ++k) w.worldMatrix[12 + k] = c[k];  // UE：列主序，平移在 12..14
        MiyuraHost::BuildInput p1 = in;
        p1.worldColliders.push_back(w);
        MiyuraHost::RigRuntime r1;
        MiyuraHost::RigFailure f1 = r1.Build(p1);
        if (!f1.Ok()) std::printf("  world build: %s\n", f1.Describe().c_str());
        CHECK(f1.Ok());
        if (r1.Valid()) CHECK(!same_floats(ref, run_frames(r1, sc, F)));
        MiyuraHost::BuildInput p2 = p1;
        p2.worldColliders[0].layerFlags = MIYURA_RIG_COLLIDER_LAYER_SECONDARY;
        MiyuraHost::RigRuntime r2, r3;
        CHECK(r2.Build(p2).Ok() && r3.Build(p2).Ok());
        if (r2.Valid() && r3.Valid()) {
            CHECK(same_floats(ref, run_frames(r2, sc, F)));
            CHECK(r3.SetChainFrameFlags(-1, MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV).Ok());
            CHECK(!same_floats(ref, run_frames(r3, sc, F)));
        }
    }
    {  // X4 世界平面、实例级扩展参数、自动 X2 + 跨链目标、选择 / 构建位、档案 1 显式
        MiyuraHost::BuildInput x = in;
        MiyuraHost::X4PrimDef pl;
        pl.kind = 4;
        std::vector<double> o = host_pt(sc, 0, 0.8, 0), n0 = host_pt(sc, 0, 0, 0), n1 = host_pt(sc, 0, 1, 0);
        for (int k = 0; k < 3; ++k) {
            pl.pointA[k] = o[k];
            pl.pointB[k] = n1[k] - n0[k];
        }
        x.x4Prims.push_back(pl);
        x.autoX2.push_back(MiyuraHost::AutoX2Def{"skirt", 4, true, 0.5f, 1.1f});
        x.autoTargetPresets.push_back("skirt");
        x.selectFlags = MIYURA_RIG_SELECT_BIDIRECTIONAL;
        x.buildFlags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        x.profileVersion = 1;
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(x);
        if (!f.Ok()) std::printf("  x4/x2 build: %s\n", f.Describe().c_str());
        CHECK(f.Ok());
        if (rt.Valid()) {
            CHECK(!same_floats(ref, run_frames(rt, sc, F)));
            size_t need = 0;
            CHECK(miyura_rig_get_x2_links(rt.Context(), nullptr, 0, &need) != MIYURA_RIG_ERR_NULL_POINTER && need >= 2u);
            // 非人形骨架，推导全为 -1，数量 = 发现链数
            const std::vector<int32_t> r = rt.SuggestReferenceBones();
            CHECK(r.size() == 3u);
            for (int32_t b : r) CHECK(b == -1);
        }
        MiyuraHost::BuildInput bad = in;
        bad.extParams.push_back(MiyuraHost::ExtParamDef{2u, "no_such_field", {1.0f}});
        MiyuraHost::RigRuntime rb;
        CHECK(!rb.Build(bad).Ok());
        MiyuraHost::BuildInput bp = in;
        bp.profileVersion = 7;
        MiyuraHost::RigRuntime rp;
        CHECK(!rp.Build(bp).Ok());
    }
}

// 清理后：参数类预设改动直接热更新（不再整段重跑模型阶段）
TEST(p6_update_params_hot_without_rerun) {
    const uint32_t F = 6;
    UeScene sc(F, 1.0);
    MiyuraHost::RigRuntime rt;
    CHECK(rt.Build(sc.input()).Ok());
    if (!rt.Valid()) return;
    run_frames(rt, sc, 3);
    MiyuraHost::RigFailure uf;
    std::string np = rs::test_presets_json();
    const size_t at = np.find("\"stiffness\":0.02");
    CHECK(at != std::string::npos);
    np.replace(at, 16, "\"stiffness\":0.05");
    const MiyuraHost::RigRuntime::UpdateResult r = rt.UpdateParams(np, &uf);
    if (r != MiyuraHost::RigRuntime::UpdateResult::Hot) std::printf("  update: %s\n", uf.Describe().c_str());
    CHECK(r == MiyuraHost::RigRuntime::UpdateResult::Hot);
    run_frames(rt, sc, F, 3);
}

// 宿主对齐：逐链覆盖、X2 手动连接、扩展启停、候选建议、会话级输入、资产模式口径、诊断与预设编辑
TEST(align011_glue_entries) {
    const uint32_t F = 12;
    UeScene sc(F, 1.0);
    MiyuraHost::BuildInput in = sc.input();
    MiyuraHost::RigRuntime base;
    MiyuraHost::BuildReport baseRep;
    CHECK(base.Build(in, &baseRep).Ok());
    if (!base.Valid()) return;
    const std::vector<float> ref = run_frames(base, sc, F);
    auto chainIdx = [&](MiyuraHost::RigRuntime& rt, const char* root) {
        for (uint32_t c = 0; c < rt.Info().chain_count + 8; ++c) {
            MiyuraRigChainInfo ci{};
            ci.struct_size = sizeof ci;
            if (miyura_rig_get_chain_info(rt.Context(), c, &ci) != MIYURA_RIG_OK) break;
            if (ci.root_bone >= 0 && sc.sk.names[static_cast<size_t>(ci.root_bone)] == root) return static_cast<int32_t>(c);
        }
        return -1;
    };

    {  // 逐链覆盖：碰撞开关 / 过滤 / 跨链目标 / 节点掩码 / 同伴 / 朝向参考 / 内含形状，逐项读回
        MiyuraHost::BuildInput o = in;
        MiyuraHost::ChainOverrideDef c;
        c.rootBone = "skirt_0_1";
        c.collisionEnabled = 1;
        c.hasFilter = true;
        c.group = 3;
        c.ignoreMask = 0;
        c.targetRoot = "skirt_1_1";
        c.companions.push_back(MiyuraHost::CompanionDef{1, "skirt_1_1", 1});
        MiyuraHost::OrientRefDef od;
        od.node = 1;
        const char* rr[5] = {"skirt_0_1", "skirt_0_1", "skirt_0_1", "skirt_1_1", "skirt_2_1"};
        const uint32_t nn[5] = {1, 0, 2, 1, 1};
        for (int k = 0; k < 5; ++k) od.t[k] = MiyuraHost::OrientTargetDef{rr[k], nn[k], false};
        c.orientRefs.push_back(od);
        c.contain = true;
        c.containMargin = 0.02f;
        c.nodeMasks.push_back(MiyuraHost::NodeMaskDef{0, 0x6});
        o.chainOverrides.push_back(c);
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(o);
        if (!f.Ok()) std::printf("  overrides: %s\n", f.Describe().c_str());
        CHECK(f.Ok());
        if (rt.Valid()) {
            const int32_t c0 = chainIdx(rt, "skirt_0_1"), c1 = chainIdx(rt, "skirt_1_1");
            CHECK(c0 >= 0 && c1 >= 0);
            MiyuraRigChainTargetInfo ti{};
            ti.struct_size = sizeof ti;
            CHECK(miyura_rig_get_chain_target(rt.Context(), static_cast<uint32_t>(c0), &ti, nullptr) == MIYURA_RIG_OK && ti.target_chain == c1);
            uint64_t m = 0;
            CHECK(miyura_rig_get_collider_node_mask(rt.Context(), static_cast<uint32_t>(c0), 0, &m) == MIYURA_RIG_OK && m == 0x6u);
            size_t need = 0;
            miyura_rig_get_chain_companions(rt.Context(), static_cast<uint32_t>(c0), 1, nullptr, 0, &need);
            CHECK(need == 1u);
            MiyuraRigOrientRef orf{};
            orf.struct_size = sizeof orf;
            uint32_t set = 0;
            CHECK(miyura_rig_get_node_orient_ref(rt.Context(), static_cast<uint32_t>(c0), 1, &orf, &set) == MIYURA_RIG_OK && set == 1u);
            need = 0;
            miyura_rig_get_x4_selection(rt.Context(), static_cast<uint32_t>(c0), nullptr, 0, &need);
            CHECK(need >= 1u);
            const std::vector<std::string> L = rt.Diagnostics();
            bool hasChain = false, hasSess = false, hasMask = false;
            for (const std::string& ln : L) {
                hasChain = hasChain || ln.rfind("[chain0]", 0) == 0;
                hasSess = hasSess || ln.rfind("[session]", 0) == 0;
                hasMask = hasMask || ln.rfind("[nmask] skirt_0_1 col0=0x6", 0) == 0;
            }
            CHECK(!L.empty() && hasChain && hasSess && hasMask);
        }
        MiyuraHost::BuildInput bad = in;
        MiyuraHost::ChainOverrideDef nc;
        nc.rootBone = "no_such_root";
        nc.collisionEnabled = 0;
        bad.chainOverrides.push_back(nc);
        MiyuraHost::RigRuntime rb;
        const MiyuraHost::RigFailure bf = rb.Build(bad);
        CHECK(!bf.Ok() && bf.boneName == "no_such_root");
    }
    {  // X2 手动连接：用建议值建模，读回条数一致
        MiyuraHost::BuildInput x = in;
        x.autoX2.push_back(MiyuraHost::AutoX2Def{"skirt"});
        MiyuraHost::RigRuntime sug;
        CHECK(sug.Build(x).Ok());
        const std::vector<MiyuraHost::X2LinkDef> links = sug.SuggestX2Links();
        CHECK(links.size() >= 2u);
        MiyuraHost::BuildInput m = in;
        m.x2Links = links;
        m.extParams.push_back(MiyuraHost::ExtParamDef{2u, "iteration_count", {4.0f}});  // 实例级（自动 X2 会顺带设置）
        MiyuraHost::RigRuntime rt;
        MiyuraHost::RigFailure f = rt.Build(m);
        if (!f.Ok()) std::printf("  x2 links: %s\n", f.Describe().c_str());
        CHECK(f.Ok());
        if (rt.Valid()) {
            size_t need = 0;
            miyura_rig_get_x2_links(rt.Context(), nullptr, 0, &need);
            CHECK(need == links.size());
            CHECK(same_floats(run_frames(sug, sc, F), run_frames(rt, sc, F)));  // 手动填建议值 = 自动 X2
        }
        CHECK(MiyuraHost::AutoX2Def{}.maxStretchRatio == 1.2f);  // 照抄 Blender
    }
    {  // 候选建议：标出有动画的身体骨后，与只按命名规则建出同一组链
        MiyuraHost::SkeletonData sk2 = sc.sk;
        for (size_t i = 0; i < sk2.names.size(); ++i)
            if (sk2.names[i].rfind("skirt_", 0) != 0) sk2.flags[i] |= MIYURA_RIG_BONE_HAS_ANIMATION;
        MiyuraHost::BuildInput s = in;
        s.skeleton = &sk2;
        s.candidateMode = MiyuraHost::CandidateMode::Suggest;
        MiyuraHost::RigRuntime rt;
        MiyuraHost::BuildReport rep;
        MiyuraHost::RigFailure f = rt.Build(s, &rep);
        if (!f.Ok()) std::printf("  suggest: %s\n", f.Describe().c_str());
        CHECK(f.Ok() && rep.builtChains == baseRep.builtChains);
    }
    {  // 扩展启停：显式打开 X2 扩展可建模
        MiyuraHost::BuildInput e = in;
        e.extEnabled.push_back({2u, true});
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(e).Ok());
    }
    {  // 会话级输入：延迟预热、move_cancel 覆盖、逐节点外力都改变输出；帧标志可读回
        MiyuraHost::BuildInput w = in;
        w.deferredWarmup = 8;
        MiyuraHost::RigRuntime r1;
        CHECK(r1.Build(w).Ok());
        if (r1.Valid()) CHECK(!same_floats(ref, run_frames(r1, sc, F)));
        MiyuraHost::BuildInput mc = in;
        mc.moveCancelOverride = 1.0f;
        mc.chainFrameFlags = MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION;
        MiyuraHost::RigRuntime r2;
        CHECK(r2.Build(mc).Ok());
        if (r2.Valid()) {
            uint32_t ff = 0;
            CHECK(miyura_rig_session_get_chain_frame_flags(r2.Session(), 0, &ff, nullptr) == MIYURA_RIG_OK &&
                  ff == MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION);
            CHECK(!same_floats(ref, run_frames(r2, sc, F)));
        }
        MiyuraHost::BuildInput nf = in;
        nf.nodeForce[0] = 0.05f;
        MiyuraHost::RigRuntime r3;
        CHECK(r3.Build(nf).Ok());
        if (r3.Valid()) CHECK(!same_floats(ref, run_frames(r3, sc, F)));
    }
    {  // 资产模式照 Blender：不载规则 / 预设、不声明向上轴、骨骼标志全 0 —— 给了也不影响结果
        std::string asset;
        CHECK(base.ExportAsset(asset).Ok());
        MiyuraHost::BuildInput a = in;
        a.assetText = asset;
        MiyuraHost::BuildInput b = a;
        b.presetsJson = "not json";
        b.rulesJson.clear();
        b.hasWorldUp = true;
        MiyuraHost::RigRuntime ra, rb;
        CHECK(ra.Build(a).Ok() && rb.Build(b).Ok());
        if (ra.Valid() && rb.Valid()) CHECK(same_floats(run_frames(ra, sc, F), run_frames(rb, sc, F)));
    }
    {  // 预设编辑走 rig 的 set_preset_param + export_presets；实例级字段被 215 拦下
        std::string out;
        MiyuraHost::RigFailure f = MiyuraHost::ApplyPresetParams(in.presetsJson, {{"skirt", "stiffness", {0.07f}}}, out);
        if (!f.Ok()) std::printf("  preset edit: %s\n", f.Describe().c_str());
        CHECK(f.Ok() && !out.empty() && out != in.presetsJson);
        MiyuraHost::RigRuntime rt;
        CHECK(rt.Build(in).Ok());
        if (rt.Valid()) CHECK(rt.UpdateParams(out) == MiyuraHost::RigRuntime::UpdateResult::Hot);
        std::string inst;
        for (const MiyuraHost::ParamMeta& m : MiyuraHost::LoadParamMeta())
            if ((m.info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) && inst.empty()) inst = m.name;
        CHECK(!inst.empty());
        std::string out2;
        const MiyuraHost::RigFailure f2 = MiyuraHost::ApplyPresetParams(in.presetsJson, {{"", inst, {1.0f}}}, out2);
        CHECK(!f2.Ok() && f2.code == MIYURA_RIG_CODE_EXT_INSTANCE_FIELD);
    }
}

TFW_MAIN()
