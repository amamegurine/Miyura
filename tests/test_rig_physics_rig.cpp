// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig（物理刚体拓扑，PMX 模式）测试，全部为合成数据：
//   1. 三种形状精确映射（球 / 胶囊 / 轴对齐盒 / 斜置盒外接）、组与掩码、来源、单位换算、非静止姿态不变性、被忽略的刚体；
//   2. 按关节成链与断链、与骨名无关、锚点取静态刚体所附骨、预设仍按名字分组；
//   3. 横向关节 -> X2 连携（深度 0 与不同深度的关节忽略、连续深度合并、确定性）；
//   4. 节点半径覆盖与关闭；链内滤波不一致的标记；set_chain_filter 覆盖在重新发现后保留；
//   5. 掩码语义（头发根在头部刚体内但被掩码排除：零初始穿插、与“无头部刚体”逐位一致；不掩则报穿插并推开）；
//   6. 与直接用核心 API 手工组装同一模型的会话逐位一致；在线 / 离线 / 分段三者逐位一致；120 帧稳定；零堆分配帧循环；
//   7. 参数错误与失败原子性、clear_physics_rig。
#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "context.h"
#include "r4_alloc.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kHeadGroup = 1, kHipsGroup = 2, kSkirtGroup = 3, kHairGroup = 4;

// 骨静止矩阵（行主序 double，来自 Synth）乘局部变换 [Lrot | c]
void world_of(const double rest[16], const double Lrot[3][3], const double c[3], double out[16]) {
    double L[16] = {Lrot[0][0], Lrot[0][1], Lrot[0][2], c[0], Lrot[1][0], Lrot[1][1], Lrot[1][2], c[1],
                    Lrot[2][0], Lrot[2][1], Lrot[2][2], c[2], 0, 0, 0, 1};
    for (int r = 0; r < 4; ++r)
        for (int k = 0; k < 4; ++k) {
            double s = 0;
            for (int j = 0; j < 4; ++j) s += rest[4 * r + j] * L[4 * j + k];
            out[4 * r + k] = s;
        }
}

const double kI3[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};

MiyuraRigPhysicsBody make_body(uint32_t bone, uint32_t kind, uint32_t shape, uint32_t group, uint32_t mask, double s0,
                               double s1, double s2, const double* rest = nullptr, const double Lrot[3][3] = kI3,
                               const double c[3] = nullptr) {
    MiyuraRigPhysicsBody b;
    std::memset(&b, 0, sizeof b);
    b.bone = bone;
    b.kind = kind;
    b.shape = shape;
    b.group = group;
    b.ignore_mask = mask;
    b.size[0] = s0;
    b.size[1] = s1;
    b.size[2] = s2;
    const double z3[3] = {0, 0, 0};
    if (rest) world_of(rest, Lrot, c ? c : z3, b.world_matrix);
    else {
        b.world_matrix[0] = b.world_matrix[5] = b.world_matrix[10] = b.world_matrix[15] = 1.0;
    }
    return b;
}

// ------------------------------------------------------------------ 综合场景：头部静态球、髋部静态胶囊、3 条头发、4 条裙摆
struct Scene {
    rs::Ctx ctx;
    rs::Synth syn;
    int root = 0, hips = 0, head = 0;
    int hair[3][3] = {}, skirt[4][3] = {};
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    uint32_t hair_mask = 1u << kHeadGroup;  // 头发：不与头部组碰撞
    bool head_has_bone = true;
    bool garbage_names = true;

    void make_bones() {
        root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        hips = syn.add("hips", root, 0, 0.875, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", root, 0, 1.5, 0, 0, 1.7, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int s = 0; s < 3; ++s) {
            const double a = 2.0 * kPi * s / 3.0, hx = 0.06 * std::cos(a), hz = 0.06 * std::sin(a);
            int p = head;
            for (int k = 0; k < 3; ++k) {
                std::string nm = garbage_names ? "Bone." + std::to_string(s * 3 + k) : "hair_" + std::to_string(s) + "_" + std::to_string(k);
                const double y = 1.62 - 0.08 * k;
                p = syn.add(nm.c_str(), p, hx, y, hz, hx, y - 0.08, hz);
                hair[s][k] = p;
            }
        }
        for (int i = 0; i < 4; ++i) {
            const double a = 2.0 * kPi * i / 4.0;
            double d[3] = {0.25 * std::cos(a), -1.0, 0.25 * std::sin(a)};
            double h[3] = {0.15 * std::cos(a), 1.0, 0.15 * std::sin(a)};
            const double dl = std::sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2]);
            int p = hips;
            for (int k = 0; k < 3; ++k) {
                std::string nm = "skirt_" + std::to_string(i) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, d, 0.1);
                skirt[i][k] = p;
                for (int c = 0; c < 3; ++c) h[c] += d[c] / dl * 0.1;
            }
        }
    }

    void make_bodies() {
        const std::vector<double>& M = syn.mats;
        syn.build();
        // 头部静态球（骨局部中心 (0.125, 0, 0) = 世界 y 1.625），髋部静态胶囊（轴 = 骨局部 x = 世界向上）。
        // 数值取二进制精确值，使手工组装的核心 API 输入与本库换算结果逐位相同。
        const double ch[3] = {0.125, 0, 0};
        bodies.push_back(make_body(head_has_bone ? static_cast<uint32_t>(head) : MIYURA_RIG_BONE_NONE, MIYURA_RIG_PBODY_STATIC,
                                   MIYURA_RIG_SHAPE_SPHERE, kHeadGroup, 0, 0.125, 0, 0, &M[static_cast<size_t>(head) * 16], kI3, ch));
        const double cc[3] = {-0.0625, 0, 0};
        const double Rc[3][3] = {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}};  // 刚体局部 y -> 骨局部 x
        bodies.push_back(make_body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, kHipsGroup, 0,
                                   0.125, 0.125, 0, &M[static_cast<size_t>(hips) * 16], Rc, cc));
        uint32_t hair_body[3][3], skirt_body[4][3];
        for (int s = 0; s < 3; ++s)
            for (int k = 0; k < 3; ++k) {
                hair_body[s][k] = static_cast<uint32_t>(bodies.size());
                bodies.push_back(make_body(static_cast<uint32_t>(hair[s][k]), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_CAPSULE,
                                           kHairGroup, hair_mask, 0.015 + 0.001 * k, 0.05, 0));
            }
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 3; ++k) {
                skirt_body[i][k] = static_cast<uint32_t>(bodies.size());
                bodies.push_back(make_body(static_cast<uint32_t>(skirt[i][k]), k == 2 ? MIYURA_RIG_PBODY_DYNAMIC_ALIGNED : MIYURA_RIG_PBODY_DYNAMIC,
                                           MIYURA_RIG_SHAPE_SPHERE, kSkirtGroup, 1u << kHeadGroup, 0.025, 0, 0));
            }
        for (int s = 0; s < 3; ++s) {
            joints.push_back({0u, hair_body[s][0]});
            for (int k = 0; k < 2; ++k) joints.push_back({hair_body[s][k], hair_body[s][k + 1]});
        }
        for (int i = 0; i < 4; ++i) {
            joints.push_back({1u, skirt_body[i][0]});
            for (int k = 0; k < 2; ++k) joints.push_back({skirt_body[i][k], skirt_body[i][k + 1]});
            for (int k = 0; k < 3; ++k) joints.push_back({skirt_body[i][k], skirt_body[(i + 1) % 4][k]});  // 横向（深度 0 的被忽略）
        }
    }

    explicit Scene(bool garbage = true, uint32_t hmask = 1u << kHeadGroup, bool head_bone = true) : hair_mask(hmask), head_has_bone(head_bone), garbage_names(garbage) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        make_bones();
        make_bodies();
        ctx.skeleton(syn);
    }

    MiyuraRigStatus set_rig(uint32_t flags = 0) {
        MiyuraRigError e = new_err();
        return miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(),
                                          static_cast<uint32_t>(joints.size()), flags, &e);
    }
    void auto_x2() {
        MiyuraRigX2SuggestOptions o{};
        o.struct_size = sizeof o;
        o.stiffness = 0.5f;
        o.max_stretch_ratio = 1.2f;
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_physics_rig_auto_x2(ctx.c, &o, 4, &e) == MIYURA_RIG_OK);
    }
    // 整条流水线；返回预检穿插数
    uint32_t finish(uint32_t flags = 0, bool x2 = true) {
        CHECK(set_rig(flags) == MIYURA_RIG_OK);
        ctx.discover_group();
        if (x2) auto_x2();
        MiyuraRigError e = new_err();
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(ctx.c, &mc) == MIYURA_RIG_OK);
        return mc.preflight_overlap_count;
    }
};

std::vector<MiyuraRigX2Link> get_links(MiyuraRigContext* c) {
    size_t n = 0;
    miyura_rig_get_x2_links(c, nullptr, 0, &n);
    std::vector<MiyuraRigX2Link> v(n);
    if (n) CHECK(miyura_rig_get_x2_links(c, v.data(), n, &n) == MIYURA_RIG_OK);
    return v;
}

// ------------------------------------------------------------------ 会话工具
void anim_mats(const rs::Synth& syn, int64_t f, std::vector<double>& out) {
    out = syn.mats;
    const double tx = 0.05 * std::sin(0.2 * static_cast<double>(f)), tz = 0.03 * std::cos(0.15 * static_cast<double>(f));
    for (size_t b = 0; b < syn.bones.size(); ++b) {
        out[b * 16 + 3] += tx;
        out[b * 16 + 11] += tz;
    }
}

MiyuraRigSessionConfig cfg_of(uint32_t policy) {
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    cfg.time_policy = policy;
    return cfg;
}

MiyuraRigFrameInfo finfo_of(int64_t f) {
    MiyuraRigFrameInfo fi{};
    fi.struct_size = sizeof fi;
    fi.frame_index = f;
    fi.dt_seconds = 1.0f / 60.0f;
    fi.time_scale = 1.0f;
    fi.global_wind[0] = 0.2f;
    fi.global_wind[2] = -0.1f;
    fi.blend_weight = 1.0f;
    return fi;
}

struct Run {
    std::vector<float> q;
    uint32_t nout = 0;
};

// 在线跑 N 帧
Run run_online(MiyuraRigContext* c, const rs::Synth& syn, uint32_t N, uint32_t policy = MIYURA_RIG_TIME_POLICY_MANUAL_ONLY) {
    MiyuraRigSessionConfig cfg = cfg_of(policy);
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    Run r;
    r.nout = si.output_bone_count;
    r.q.assign(static_cast<size_t>(N) * r.nout * 4, 0.0f);
    std::vector<double> m;
    for (uint32_t i = 0; i < N; ++i) {
        anim_mats(syn, i, m);
        const MiyuraRigFrameInfo fi = finfo_of(i);
        CHECK(miyura_rig_session_step_online(s, m.data(), nullptr, &fi, &r.q[static_cast<size_t>(i) * r.nout * 4], nullptr, nullptr, &e) ==
              MIYURA_RIG_OK);
    }
    miyura_rig_session_destroy(s);
    return r;
}

bool same_bits(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0;
}

// 帧 f 与帧 0 的最大旋转角（弧度）
double max_angle_vs_first(const Run& r, uint32_t N) {
    double worst = 0;
    for (uint32_t f = 0; f < N; ++f)
        for (uint32_t b = 0; b < r.nout; ++b) {
            double d = 0;
            for (int k = 0; k < 4; ++k) {
                const float v = r.q[(static_cast<size_t>(f) * r.nout + b) * 4 + k];
                CHECK(std::isfinite(v));
                d += static_cast<double>(v) * r.q[static_cast<size_t>(b) * 4 + k];
            }
            worst = std::max(worst, 2.0 * std::acos(std::min(1.0, std::fabs(d))));
        }
    return worst;
}

// ------------------------------------------------------------------ 1. 形状精确映射
TEST(shapes_exact_mapping) {
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    rs::Synth syn;
    syn.add("a", -1, 0.2, 0.5, 0.1, 0.5, 0.9, 0.3);  // 斜置骨，滚转非平凡
    syn.build();
    ctx.skeleton(syn);
    const double* R = syn.mats.data();
    const double s45 = std::sqrt(0.5);
    std::vector<MiyuraRigPhysicsBody> bs;
    const double c0[3] = {0.05, 0.02, -0.03}, c1[3] = {0.1, 0, 0.01}, c2[3] = {-0.04, 0.03, 0.02}, c3[3] = {0.02, -0.05, 0.01};
    bs.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_SPHERE, 7, 0x1234, 0.07, 0, 0, R, kI3, c0));
    const double Rz30[3][3] = {{std::cos(kPi / 6), -std::sin(kPi / 6), 0}, {std::sin(kPi / 6), std::cos(kPi / 6), 0}, {0, 0, 1}};
    bs.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_CAPSULE, 3, 0, 0.04, 0.2, 0, R, Rz30, c1));
    const double Rperm[3][3] = {{0, 0, 1}, {1, 0, 0}, {0, 1, 0}};  // 刚体 x -> 骨 y，y -> 骨 z，z -> 骨 x
    bs.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_BOX, 5, 0xFFFE, 0.03, 0.05, 0.07, R, Rperm, c2));
    const double R45[3][3] = {{s45, -s45, 0}, {s45, s45, 0}, {0, 0, 1}};
    bs.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_BOX, 6, 0, 0.04, 0.02, 0.03, R, R45, c3));
    bs.push_back(make_body(MIYURA_RIG_BONE_NONE, 0, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.1, 0, 0));   // 无骨：忽略
    bs.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.0, 0, 0, R));                   // 零尺寸：忽略
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bs.data(), static_cast<uint32_t>(bs.size()), nullptr, 0, 0, &e) == MIYURA_RIG_OK);
    const std::vector<Prim>& P = ctx.c->model.prims;
    CHECK(P.size() == 4);
    if (P.size() == 4) {
        const double tol = 1e-6;
        CHECK(P[0].shape == MIYURA_RIG_SHAPE_SPHERE && P[0].bone_a == 0 && P[0].bone_b == kNoBone);
        CHECK(P[0].group == 7 && P[0].mask == 0x1234 && P[0].source == MIYURA_RIG_COLLIDER_SOURCE_PMX);
        CHECK(std::fabs(P[0].radius - 0.07) < tol);
        for (int j = 0; j < 3; ++j) CHECK(std::fabs(P[0].a[j] - c0[j]) < tol);
        CHECK(P[1].shape == MIYURA_RIG_SHAPE_CAPSULE && P[1].bone_a == 0 && P[1].bone_b == 0 && std::fabs(P[1].radius - 0.04) < tol);
        const double ax[3] = {Rz30[0][1], Rz30[1][1], Rz30[2][1]};  // 刚体 y 轴在骨局部
        for (int j = 0; j < 3; ++j) {
            CHECK(std::fabs(P[1].a[j] - (c1[j] - 0.1 * ax[j])) < tol);
            CHECK(std::fabs(P[1].b[j] - (c1[j] + 0.1 * ax[j])) < tol);
        }
        // 轴对齐盒：精确置换（半边长 x,y,z = 0.03,0.05,0.07 -> 骨局部 (0.07, 0.03, 0.05)）
        const double ext[3] = {0.07, 0.03, 0.05};
        CHECK(P[2].shape == MIYURA_RIG_SHAPE_BOX && P[2].bone_b == kNoBone && P[2].radius == 0.0f);
        CHECK(P[2].group == 5 && P[2].mask == 0xFFFE);
        for (int j = 0; j < 3; ++j) {
            CHECK(std::fabs(P[2].a[j] - (c2[j] - ext[j])) < tol);
            CHECK(std::fabs(P[2].b[j] - (c2[j] + ext[j])) < tol);
        }
        // 斜置盒：骨局部轴对齐外接盒 ext_x = ext_y = 0.04 cos45 + 0.02 sin45，ext_z = 0.03
        const double ex = 0.04 * s45 + 0.02 * s45;
        const double ext2[3] = {ex, ex, 0.03};
        CHECK(P[3].shape == MIYURA_RIG_SHAPE_BOX);
        for (int j = 0; j < 3; ++j) {
            CHECK(std::fabs(P[3].a[j] - (c3[j] - ext2[j])) < tol);
            CHECK(std::fabs(P[3].b[j] - (c3[j] + ext2[j])) < tol);
        }
    }
    MiyuraRigPhysicsRigInfo inf{};
    inf.struct_size = sizeof inf;
    CHECK(miyura_rig_get_physics_rig_info(ctx.c, &inf) == MIYURA_RIG_OK);
    CHECK(inf.active == 1 && inf.body_count == 6 && inf.static_prim_count == 4 && inf.ignored_body_count == 2 &&
          inf.dynamic_body_count == 0 && inf.joint_count == 0);

    // 非静止姿态：骨与刚体同刚性运动（ref_bone_world 给出骨当前世界矩阵），局部几何不变
    std::vector<MiyuraRigPhysicsBody> moved(bs.begin(), bs.begin() + 4);
    const double th = 0.7, cs = std::cos(th), sn = std::sin(th);
    const double G[16] = {cs, 0, sn, 0.3, 0, 1, 0, -0.2, -sn, 0, cs, 0.1, 0, 0, 0, 1};
    for (auto& b : moved) {
        double w[16], r[16];
        for (int i = 0; i < 4; ++i)
            for (int k = 0; k < 4; ++k) {
                double sw = 0, sr = 0;
                for (int j = 0; j < 4; ++j) {
                    sw += G[4 * i + j] * b.world_matrix[4 * j + k];
                    sr += G[4 * i + j] * R[4 * j + k];
                }
                w[4 * i + k] = sw;
                r[4 * i + k] = sr;
            }
        std::memcpy(b.world_matrix, w, sizeof w);
        std::memcpy(b.ref_bone_world, r, sizeof r);
    }
    rs::Ctx ctx2;
    ctx2.conv_identity();
    ctx2.skeleton(syn);
    CHECK(miyura_rig_set_physics_rig(ctx2.c, moved.data(), 4, nullptr, 0, 0, &e) == MIYURA_RIG_OK);
    const std::vector<Prim>& Q = ctx2.c->model.prims;
    CHECK(Q.size() == 4);
    if (Q.size() == 4 && P.size() == 4)
        for (size_t i = 0; i < 4; ++i)
            for (int j = 0; j < 3; ++j) {
                CHECK(std::fabs(Q[i].a[j] - P[i].a[j]) < 1e-5);
                CHECK(std::fabs(Q[i].b[j] - P[i].b[j]) < 1e-5);
            }

    // 单位换算：厘米宿主（unit_scale 0.01），位置与尺寸都按厘米给出
    rs::Ctx ctx3;
    MiyuraRigHostConvention hc = rs::identity_conv();
    hc.unit_scale = 0.01;
    CHECK(miyura_rig_set_host_convention(ctx3.c, &hc, &e) == MIYURA_RIG_OK);
    rs::Synth cm;
    cm.add("a", -1, 0, 0, 0, 100, 0, 0);
    ctx3.skeleton(cm);
    std::vector<MiyuraRigPhysicsBody> one;
    const double cc[3] = {10, 0, 0};
    one.push_back(make_body(0, 0, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 7.0, 0, 0, cm.mats.data(), kI3, cc));
    CHECK(miyura_rig_set_physics_rig(ctx3.c, one.data(), 1, nullptr, 0, 0, &e) == MIYURA_RIG_OK);
    CHECK(ctx3.c->model.prims.size() == 1 && std::fabs(ctx3.c->model.prims[0].radius - 0.07) < 1e-6 &&
          std::fabs(ctx3.c->model.prims[0].a[0] - 0.1) < 1e-6);
}

// ------------------------------------------------------------------ 2. 成链 / 断链 / 锚点 / 与骨名无关
TEST(chains_from_joints_and_names_independent) {
    Scene a(true), b(false);
    for (Scene* sc : {&a, &b}) {
        CHECK(sc->set_rig() == MIYURA_RIG_OK);
        sc->ctx.discover_group();
        CHECK(sc->ctx.chain_count() == 7);
        for (uint32_t i = 0; i < 7; ++i) {
            const MiyuraRigChainInfo ci = sc->ctx.info(i);
            CHECK(ci.flags & MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG);
            CHECK(ci.bone_count == 3 && ci.node_count == 4 && ci.skip_reason == 0 && ci.preset_index >= 0);
            const std::vector<uint32_t> bs = sc->ctx.bones_of(i);
            if (i < 3) {
                CHECK(ci.anchor_bone == sc->head);  // 与静态头部刚体有关节：锚点 = 其所附骨
                for (int k = 0; k < 3; ++k) CHECK(bs.size() == 3 && bs[static_cast<size_t>(k)] == static_cast<uint32_t>(sc->hair[i][k]));
            } else {
                CHECK(ci.anchor_bone == sc->hips);
                for (int k = 0; k < 3; ++k) CHECK(bs.size() == 3 && bs[static_cast<size_t>(k)] == static_cast<uint32_t>(sc->skirt[i - 3][k]));
            }
        }
    }
    // 头发名字乱取：归入默认预设（来源 MANUAL）；裙摆名字命中规则：来源 ROOT
    CHECK(a.ctx.info(0).group_source == MIYURA_RIG_GROUP_SOURCE_MANUAL);
    CHECK(a.ctx.info(3).group_source == MIYURA_RIG_GROUP_SOURCE_ROOT);
    CHECK(a.ctx.info(3).preset_index != a.ctx.info(0).preset_index);

    // 断链：去掉发束 0 的第 1-2 骨之间的关节 -> 该束拆成 [b0 b1] 与 [b2] 两条链
    Scene c(true);
    std::vector<MiyuraRigPhysicsJoint> kept;
    for (const auto& j : c.joints) {
        const bool cut = (j.body_a == 3 && j.body_b == 4) || (j.body_a == 4 && j.body_b == 3);  // 发束 0 的 k=1 <-> k=2（刚体 2,3,4）
        if (!cut) kept.push_back(j);
    }
    CHECK(kept.size() + 1 == c.joints.size());
    c.joints = kept;
    CHECK(c.set_rig() == MIYURA_RIG_OK);
    c.ctx.discover_group();
    CHECK(c.ctx.chain_count() == 8);
    CHECK(c.ctx.bones_of(0).size() == 2 && c.ctx.bones_of(1).size() == 1);
    // 没有关节的父子边：新根 b2 的锚点不来自静态刚体，保持“最近的非候选祖先”之外的默认语义（这里是 head 之下的动态骨 b1 -> 向上到 head）
    CHECK(c.ctx.info(1).anchor_bone == c.head);
    // 手动增链根在 PMX 模式下无效：链数不变
    CHECK(miyura_rig_manual_add_chain_root(c.ctx.c, static_cast<uint32_t>(c.root)) == MIYURA_RIG_OK);
    c.ctx.discover_group();
    CHECK(c.ctx.chain_count() == 8);
}

// ------------------------------------------------------------------ 3. 横向关节 -> X2
TEST(lateral_joints_to_x2) {
    Scene s;
    CHECK(s.set_rig() == MIYURA_RIG_OK);
    s.ctx.discover_group();
    s.auto_x2();
    const std::vector<MiyuraRigX2Link> L = get_links(s.ctx.c);
    // 裙摆链 3..6 成环：(3,4) (3,6) (4,5) (5,6)；深度 0 的关节忽略，深度 1..2 合并为一条
    CHECK(L.size() == 4);
    const uint32_t exp[4][2] = {{3, 4}, {3, 6}, {4, 5}, {5, 6}};
    for (size_t i = 0; i < L.size() && i < 4; ++i) {
        CHECK(L[i].chain_a == exp[i][0] && L[i].chain_b == exp[i][1]);
        CHECK(L[i].first_depth == 1 && L[i].pair_count == 2);
        CHECK(L[i].stiffness == 0.5f && L[i].max_stretch_ratio == 1.2f);
    }
    // 不同深度的关节忽略：加一条深度 1 <-> 深度 2 的横向关节，结果不变
    Scene t;
    t.joints.push_back({11u + 1u, 11u + 3u + 2u});
    CHECK(t.set_rig() == MIYURA_RIG_OK);
    t.ctx.discover_group();
    t.auto_x2();
    CHECK(get_links(t.ctx.c).size() == 4);
    // 只有 depth 2 的横向关节：first_depth = 2，pair_count = 1
    Scene u;
    std::vector<MiyuraRigPhysicsJoint> js;
    for (const auto& j : u.joints) {
        const bool lateral = j.body_a >= 11 && j.body_b >= 11 && (j.body_b - 11) / 3 != (j.body_a - 11) / 3;
        if (!lateral) js.push_back(j);
    }
    js.push_back({11u + 2u, 11u + 3u + 2u});
    u.joints = js;
    CHECK(u.set_rig() == MIYURA_RIG_OK);
    u.ctx.discover_group();
    u.auto_x2();
    const std::vector<MiyuraRigX2Link> L2 = get_links(u.ctx.c);
    CHECK(L2.size() == 1 && L2[0].chain_a == 3 && L2[0].chain_b == 4 && L2[0].first_depth == 2 && L2[0].pair_count == 1);
    // 状态：未设置物理刚体拓扑时 WRONG_STATE
    rs::Ctx plain;
    MiyuraRigX2SuggestOptions o{};
    o.struct_size = sizeof o;
    o.stiffness = 0.5f;
    o.max_stretch_ratio = 1.2f;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_physics_rig_auto_x2(plain.c, &o, 4, &e) == MIYURA_RIG_ERR_WRONG_STATE);
}

// ------------------------------------------------------------------ 4. 节点半径、滤波标记
TEST(node_radius_override_and_filter_mix) {
    Scene s;
    CHECK(s.finish() == 0);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(s.ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 7);
    if (md && md->chain_count == 7) {
        for (uint32_t c = 0; c < 3; ++c) {  // 头发：胶囊 r = 0.015 + 0.001 k + 预设 collision_margin；节点 i 取 bones[i] 的刚体，尾端取末骨
            const MiyuraChainDesc& cd = md->chains[c];
            const float margin = s.ctx.c->presets.presets[static_cast<size_t>(s.ctx.c->model.chains[c].preset_index)].collision_margin;
            CHECK(cd.node_count == 4);
            const float exp[4] = {0.015f, 0.016f, 0.017f, 0.017f};
            CHECK(std::fabs(cd.root_radius - (exp[0] + margin)) < 1e-6f);
            for (uint32_t n = 1; n < 4; ++n) CHECK(std::fabs(cd.nodes[n - 1].collision_radius - (exp[n] + margin)) < 1e-6f);
        }
        for (uint32_t c = 3; c < 7; ++c) {  // 裙：刚体半径 0.025 + 预设 collision_margin
            const float margin = s.ctx.c->presets.presets[static_cast<size_t>(s.ctx.c->model.chains[c].preset_index)].collision_margin;
            for (uint32_t n = 1; n < 4; ++n) CHECK(std::fabs(md->chains[c].nodes[n - 1].collision_radius - (0.025f + margin)) < 1e-6f);
        }
    }
    // 关闭覆盖：回落预设曲线
    Scene t;
    CHECK(t.finish(MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE) == 0);
    const MiyuraModelDesc* md2 = nullptr;
    CHECK(miyura_rig_get_model(t.ctx.c, &md2) == MIYURA_RIG_OK && md2 && md2->chain_count == 7);
    if (md2 && md2->chain_count == 7) {
        bool any_differs = false;
        for (uint32_t c = 0; c < 7; ++c)
            for (uint32_t n = 1; n < 4; ++n) {
                const float r1 = md ? md->chains[c].nodes[n - 1].collision_radius : 0.0f;
                if (std::fabs(md2->chains[c].nodes[n - 1].collision_radius - r1) > 1e-7f) any_differs = true;
            }
        CHECK(any_differs);
        // 预设曲线值与手工模型一致（见 manual_assembly 测试的逐位比较）；这里只确认不再等于刚体尺寸
        CHECK(std::fabs(md2->chains[0].nodes[0].collision_radius - 0.016f) > 1e-7f);
    }
    // 链内滤波不一致：把发束 1 的第 2 个刚体改成另一个组 -> 链带 FILTER_MIXED，组取中段（第 2 个）刚体的，掩码取全部刚体的并集；
    // 各骨原掩码存进 node_filter_mask（定每个碰撞体的起始节点），链内一致的链为空
    Scene m;
    m.bodies[2 + 3 + 1].group = 9;
    CHECK(m.set_rig() == MIYURA_RIG_OK);
    m.ctx.discover_group();
    CHECK((m.ctx.info(1).flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) != 0);
    CHECK((m.ctx.info(0).flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) == 0);
    CHECK(m.ctx.c->model.chains[1].filter_group == 9 && m.ctx.c->model.chains[1].filter_mask == (1u << kHeadGroup));
    CHECK(m.ctx.c->model.chains[1].node_filter_mask.size() == 3 && m.ctx.c->model.chains[1].node_filter_mask[0] == (1u << kHeadGroup));
    CHECK(m.ctx.c->model.chains[0].node_filter_mask.empty() && m.ctx.c->model.chains[0].filter_group == kHairGroup);
    MiyuraRigPhysicsRigInfo inf{};
    inf.struct_size = sizeof inf;
    CHECK(miyura_rig_get_physics_rig_info(m.ctx.c, &inf) == MIYURA_RIG_OK && inf.mixed_filter_chain_count == 1);
    // set_chain_filter 覆盖在重新发现后保留
    CHECK(miyura_rig_set_chain_filter(m.ctx.c, 2, 12, 0x0F0F) == MIYURA_RIG_OK);
    m.ctx.discover_group();
    CHECK(m.ctx.c->model.chains[2].filter_group == 12 && m.ctx.c->model.chains[2].filter_mask == 0x0F0F);
}

// ------------------------------------------------------------------ 5. 掩码语义
TEST(mask_semantics_and_zero_initial_penetration) {
    // 基准：头部刚体无骨（被忽略）= 没有头部碰撞体
    Scene base(true, 1u << kHeadGroup, false);
    CHECK(base.finish() == 0);
    // 排除：头发组的掩码含头部组 -> 头部碰撞体被该链丢弃，零穿插
    Scene masked(true, 1u << kHeadGroup, true);
    CHECK(masked.finish() == 0);
    MiyuraRigSelectionInfo si{};
    si.struct_size = sizeof si;
    for (uint32_t c = 0; c < 3; ++c) {
        CHECK(miyura_rig_get_selection_info(masked.ctx.c, c, &si) == MIYURA_RIG_OK);
        CHECK(si.entry_count == 2 && si.dropped_mask == 1 && si.kept == 1 && si.empty_after_filter == 0);
    }
    // 未排除：头部碰撞体保留；头发根静止时深埋在头部刚体内 -> 该碰撞体的起始节点跳过深埋的前缀节点（core C1），
    // 不再报告初始穿插、也不在第 0 帧把发根硬推出去（旧行为：如实报告穿插并推出）
    Scene open(true, 0u, true);
    const uint32_t overlaps = open.finish();
    CHECK(overlaps == 0);
    CHECK(miyura_rig_get_selection_info(open.ctx.c, 0, &si) == MIYURA_RIG_OK && si.dropped_mask == 0 && si.kept == 2);
    uint32_t head_min = 0;
    for (const miyura_rig::SelEntry& se : open.ctx.c->model.sel[0].entries)
        if (se.status == MIYURA_RIG_SEL_KEPT && open.ctx.c->model.prims[se.collider].group == kHeadGroup) head_min = se.min_node;
    CHECK(head_min >= 1);

    const uint32_t N = 120;
    const Run rb = run_online(base.ctx.c, base.syn, N), rm = run_online(masked.ctx.c, masked.syn, N),
              ro = run_online(open.ctx.c, open.syn, N);
    CHECK(rb.nout == rm.nout && rb.nout == ro.nout);
    CHECK(same_bits(rb.q, rm.q));  // 被掩码排除的碰撞体对结果零影响
    const double ang = max_angle_vs_first(rm, N);
    CHECK(ang < 1.5);  // 120 帧内有界、无 NaN
    // 不排除：深埋前缀被跳过，头发不会在第 0 帧被弹开，同样有界
    CHECK(max_angle_vs_first(ro, N) < 1.5);
}

// ------------------------------------------------------------------ 5b. PMX 根段贴着父骨碰撞体
TEST(pmx_root_segment_touching_parent_collider_stays_put) {
    // 单节裙片：根骨头部贴在髋部胶囊表面内侧，第 1 节点在胶囊外；静止动画下 120 帧不应被持续翻起
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    rs::Synth syn;
    const int root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hips = syn.add("hips", root, 0, 1.0, 0, 0, 0.9, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int s1 = syn.add("skirt_a", hips, 0, 1.0, -0.08, 0, 0.83, -0.125);
    syn.add("skirt_b", s1, 0, 0.83, -0.125, 0, 0.91, -0.125, MIYURA_RIG_BONE_IS_END);
    syn.build();
    ctx.skeleton(syn);
    const std::vector<double>& M = syn.mats;
    // 髋部胶囊：中心世界 (0, 0.965, 0.007)，轴沿世界 x，半径 0.0914，半高 0.04
    const double Rc[3][3] = {{0, 1, 0}, {1, 0, 0}, {0, 0, -1}};
    std::vector<MiyuraRigPhysicsBody> bodies;
    bodies.push_back(make_body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, kHipsGroup, 0,
                               0.0914, 0.0813, 0, nullptr));
    double* W = bodies[0].world_matrix;
    const double w[16] = {0, 1, 0, 0, 1, 0, 0, 0.965, 0, 0, -1, 0.007, 0, 0, 0, 1};
    (void)Rc;
    std::memcpy(W, w, sizeof w);
    bodies.push_back(make_body(static_cast<uint32_t>(s1), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_BOX, kSkirtGroup, 0, 0.06, 0.008, 0.04));
    bodies.push_back(make_body(static_cast<uint32_t>(s1 + 1), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_BOX, kSkirtGroup, 0, 0.06, 0.008, 0.04));
    std::vector<MiyuraRigPhysicsJoint> joints = {{0u, 1u}, {1u, 2u}};
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), 3, joints.data(), 2, 0, &e) == MIYURA_RIG_OK);
    ctx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(ctx.c, &mc) == MIYURA_RIG_OK && mc.built_chain_count == 1 && mc.preflight_overlap_count == 0);
    // 静止（不动的）动画：节点 1 只应在重力下轻微下垂，不应被翻起
    MiyuraRigSessionConfig cfg = cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession* s = nullptr;
    CHECK(miyura_rig_session_create(ctx.c, &cfg, &s, &e) == MIYURA_RIG_OK && s);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK && si.output_bone_count >= 1);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4);
    double worst = 0;
    for (int f = 0; f < 120; ++f) {
        MiyuraRigFrameInfo fi = finfo_of(f);
        fi.global_wind[0] = fi.global_wind[2] = 0.0f;
        CHECK(miyura_rig_session_step_online(s, M.data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
        worst = std::max(worst, 2.0 * std::acos(std::min(1.0, std::fabs(static_cast<double>(q[0])))));
    }
    miyura_rig_session_destroy(s);
    CHECK(worst < 0.35);  // 约 20°；旧行为（根段线段碰撞）会把裙片一路翻到接近水平
}

// ------------------------------------------------------------------ [T4]链内掩码不一致：并集掩码 + 每碰撞体起始节点（C1）
TEST(t4_mixed_filter_union_and_root_near_keeps_collider) {
    // 发束 1（刚体 5,6,7）：根刚体屏蔽头部组，其余节点放行 -> 并集掩码为 0，头部球不应被整链剔除；
    // 发根（节点 0、1）静止时压在头部球里，节点 2 在球外 -> 头部球的起始节点 = 2，预检无穿插；线段碰撞保持模式 2（删 ）。
    Scene m;
    m.bodies[2 + 3 + 0].ignore_mask = (1u << kHeadGroup);
    m.bodies[2 + 3 + 1].ignore_mask = 0;
    m.bodies[2 + 3 + 2].ignore_mask = 0;
    CHECK(m.set_rig() == MIYURA_RIG_OK);
    m.ctx.discover_group();
    const miyura_rig::ChainTopo& c1 = m.ctx.c->model.chains[1];
    CHECK((c1.flags & MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED) != 0 && c1.filter_mask == 0u);
    CHECK(c1.node_filter_mask.size() == c1.bones.size() && c1.node_filter_mask[0] == (1u << kHeadGroup));
    MiyuraRigError e = new_err();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(m.ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_get_selection_info(m.ctx.c, 1, &si) == MIYURA_RIG_OK && si.dropped_mask == 0);
    CHECK(miyura_rig_run_preflight(m.ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(m.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const miyura_rig::BuiltModel* bm = m.ctx.c->model.built.get();
    CHECK(bm && bm->chains.size() == 7 && bm->chains_ex.size() == 7);
    CHECK(bm->chains[1].collision_mode == 2 && bm->chains[0].collision_mode == 2);  // 不再降级
    // 头部球（组 kHeadGroup）对发束 1 的起始节点 = 2：节点 0 被根刚体屏蔽，节点 1 静止深埋
    uint32_t head_min = 0xFFu, n_head = 0;
    for (const miyura_rig::SelEntry& se : m.ctx.c->model.sel[1].entries)
        if (se.status == MIYURA_RIG_SEL_KEPT && m.ctx.c->model.prims[se.collider].group == kHeadGroup) {
            head_min = se.min_node;
            ++n_head;
        }
    CHECK(n_head == 1 && head_min == 2u);
    const MiyuraChainDescEx& x1 = bm->chains_ex[1];
    CHECK(x1.base.struct_size == sizeof(MiyuraChainDescEx) && (x1.flags & MIYURA_CHAIN_FLAG_ZERO_INJECT) != 0);
    CHECK(x1.primary_collider_min_node == bm->min_node[1].data());
}

// 并集：全部节点刚体掩码按位与（任一节点放行即保留该组），各骨原掩码留在 node_filter_mask
TEST(t4_mixed_filter_mask_is_union_of_tail_nodes) {
    Scene m;
    m.bodies[2 + 3 + 1].ignore_mask = (1u << kHeadGroup) | (1u << kHipsGroup);
    m.bodies[2 + 3 + 2].ignore_mask = (1u << kHeadGroup);
    CHECK(m.set_rig() == MIYURA_RIG_OK);
    m.ctx.discover_group();
    const miyura_rig::ChainTopo& c1 = m.ctx.c->model.chains[1];
    CHECK(c1.node_filter_mask.size() == 3);
    CHECK(c1.filter_mask == (c1.node_filter_mask[0] & c1.node_filter_mask[1] & c1.node_filter_mask[2]));
    CHECK(c1.node_filter_mask[1] == ((1u << kHeadGroup) | (1u << kHipsGroup)) && c1.node_filter_mask[2] == (1u << kHeadGroup));
}

// ------------------------------------------------------------------ 6. 手工组装逐位一致、在线 / 离线 / 分段、零分配
TEST(manual_assembly_bitwise_equal) {
    Scene pmx;
    CHECK(pmx.finish(MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE) == 0);
    const std::vector<MiyuraRigX2Link> links = get_links(pmx.ctx.c);

    // 手工：核心 API 组装同一模型（候选 + 组 / 掩码、碰撞原语、X2 连接）
    Scene man;
    MiyuraRigError e = new_err();
    // 根段线段碰撞的降级按根节点贴近度判定，PMX 与手工组装走同一规则，无需改预设
    std::vector<MiyuraRigCandidate> cands;
    for (const MiyuraRigPhysicsBody& b : man.bodies) {
        if (b.kind == 0 || b.bone == MIYURA_RIG_BONE_NONE) continue;
        MiyuraRigCandidate k{};
        k.bone = b.bone;
        k.group = b.group;
        k.ignore_mask = b.ignore_mask;
        cands.push_back(k);
    }
    std::sort(cands.begin(), cands.end(), [](const MiyuraRigCandidate& x, const MiyuraRigCandidate& y) { return x.bone < y.bone; });
    CHECK(miyura_rig_set_candidates(man.ctx.c, cands.data(), static_cast<uint32_t>(cands.size()), &e) == MIYURA_RIG_OK);
    man.ctx.discover_group();
    const double* Mh = &man.syn.mats[static_cast<size_t>(man.head) * 16];
    const double* Mp = &man.syn.mats[static_cast<size_t>(man.hips) * 16];
    (void)Mh;
    (void)Mp;
    // 本地几何取自 Scene 的构造（头：骨局部中心 (0.125,0,0)；髋：中心 (-0.0625,0,0)，轴 = 骨局部 x）
    MiyuraRigColliderPrim pr[2]{};
    pr[0].shape = MIYURA_RIG_SHAPE_SPHERE;
    pr[0].bone_a = static_cast<uint32_t>(man.head);
    pr[0].bone_b = MIYURA_RIG_BONE_NONE;
    pr[0].group = kHeadGroup;
    pr[0].ignore_mask = 0;
    pr[0].source = MIYURA_RIG_COLLIDER_SOURCE_PMX;
    pr[0].radius = 0.125;
    pr[0].point_a[0] = 0.125;
    pr[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
    pr[1].bone_a = pr[1].bone_b = static_cast<uint32_t>(man.hips);
    pr[1].group = kHipsGroup;
    pr[1].source = MIYURA_RIG_COLLIDER_SOURCE_PMX;
    pr[1].radius = 0.125;
    pr[1].point_a[0] = -0.0625 - 0.0625;
    pr[1].point_b[0] = -0.0625 + 0.0625;
    CHECK(miyura_rig_set_collider_prims(man.ctx.c, pr, 2, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_set_x2_links(man.ctx.c, links.data(), static_cast<uint32_t>(links.size()), &e) == MIYURA_RIG_OK);
    const float it = 4.0f;
    CHECK(miyura_rig_set_extension_param(man.ctx.c, 2u, "iteration_count", 15, &it, 1, &e) == MIYURA_RIG_OK);
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(man.ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(man.ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(man.ctx.c, &bo, &e) == MIYURA_RIG_OK);

    const uint32_t N = 60;
    for (uint32_t pol : {MIYURA_RIG_TIME_POLICY_MANUAL_ONLY, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP}) {
        const Run a = run_online(pmx.ctx.c, pmx.syn, N, pol), b = run_online(man.ctx.c, man.syn, N, pol);
        CHECK(a.nout == b.nout && a.nout > 0);
        CHECK(same_bits(a.q, b.q));
    }

    // 在线 / 离线 / 分段三者逐位一致（PMX 模型）
    const uint32_t nb = static_cast<uint32_t>(pmx.syn.bones.size());
    std::vector<double> all(static_cast<size_t>(N) * nb * 16);
    std::vector<MiyuraRigFrameInfo> fis(N);
    for (uint32_t i = 0; i < N; ++i) {
        std::vector<double> m;
        anim_mats(pmx.syn, i, m);
        std::memcpy(&all[static_cast<size_t>(i) * nb * 16], m.data(), nb * 16 * sizeof(double));
        fis[i] = finfo_of(i);
    }
    const Run on = run_online(pmx.ctx.c, pmx.syn, N);
    MiyuraRigSessionConfig cfg = cfg_of(MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    MiyuraRigSession *s1 = nullptr, *s2 = nullptr;
    CHECK(miyura_rig_session_create(pmx.ctx.c, &cfg, &s1, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_session_create(pmx.ctx.c, &cfg, &s2, &e) == MIYURA_RIG_OK);
    std::vector<float> q1(on.q.size()), q2(on.q.size());
    CHECK(miyura_rig_session_bake_offline(s1, all.data(), nullptr, fis.data(), N, q1.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
    const uint32_t cuts[3] = {17, 25, 18};
    uint32_t off = 0;
    for (uint32_t cnt : cuts) {
        CHECK(miyura_rig_session_bake_offline(s2, &all[static_cast<size_t>(off) * nb * 16], nullptr, &fis[off], cnt,
                                              &q2[static_cast<size_t>(off) * on.nout * 4], nullptr, nullptr, &e) == MIYURA_RIG_OK);
        off += cnt;
    }
    CHECK(same_bits(on.q, q1));
    CHECK(same_bits(on.q, q2));
    miyura_rig_session_destroy(s1);
    miyura_rig_session_destroy(s2);

    // 零堆分配帧循环（MANUAL_ONLY）
    MiyuraRigSession* sz = nullptr;
    CHECK(miyura_rig_session_create(pmx.ctx.c, &cfg, &sz, &e) == MIYURA_RIG_OK);
    std::vector<float> qq(static_cast<size_t>(on.nout) * 4);
    size_t allocs = 0;
    {
        AllocScope scope;
        for (uint32_t i = 0; i < 30; ++i)
            CHECK(miyura_rig_session_step_online(sz, &all[static_cast<size_t>(i) * nb * 16], nullptr, &fis[i], qq.data(), nullptr, nullptr,
                                                 nullptr) == MIYURA_RIG_OK);
        allocs = scope.count();
    }
    CHECK(allocs == 0);
    miyura_rig_session_destroy(sz);

    // 重复构建确定性：同一输入再建一遍，逐位相同
    Scene again;
    CHECK(again.finish(MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE) == 0);
    CHECK(same_bits(run_online(again.ctx.c, again.syn, 30).q, run_online(pmx.ctx.c, pmx.syn, 30).q));
}

// ------------------------------------------------------------------ 7. 参数错误、原子性、退出 PMX 模式
TEST(errors_atomicity_and_clear) {
    MiyuraRigError e = new_err();
    {
        rs::Ctx c0;
        MiyuraRigPhysicsBody b = make_body(0, 0, MIYURA_RIG_SHAPE_SPHERE, 0, 0, 0.1, 0, 0);
        CHECK(miyura_rig_set_physics_rig(c0.c, &b, 1, nullptr, 0, 0, &e) == MIYURA_RIG_ERR_WRONG_STATE);
        CHECK(miyura_rig_set_physics_rig(nullptr, &b, 1, nullptr, 0, 0, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    }
    Scene s;
    CHECK(s.set_rig() == MIYURA_RIG_OK);
    s.ctx.discover_group();
    const uint32_t chains_before = s.ctx.chain_count();
    const size_t prims_before = s.ctx.c->model.prims.size();
    const MiyuraRigPhysicsBody good = s.bodies[0];
    auto bad_case = [&](const char* what, MiyuraRigPhysicsBody b, MiyuraRigStatus want) {
        std::vector<MiyuraRigPhysicsBody> v = s.bodies;
        v[0] = b;
        MiyuraRigError er = new_err();
        const MiyuraRigStatus st = miyura_rig_set_physics_rig(s.ctx.c, v.data(), static_cast<uint32_t>(v.size()), s.joints.data(),
                                                              static_cast<uint32_t>(s.joints.size()), 0, &er);
        if (st != want) std::printf("  case %s: status %d\n", what, static_cast<int>(st));
        CHECK(st == want);
        CHECK(er.object_index == 0);
        CHECK(s.ctx.c->model.prims.size() == prims_before && s.ctx.chain_count() == chains_before);  // 原子：状态不变
    };
    MiyuraRigPhysicsBody b = good;
    b.bone = 9999;
    bad_case("bone", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.kind = 3;
    bad_case("kind", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.shape = MIYURA_RIG_SHAPE_PLANE;
    bad_case("shape", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.group = 16;
    bad_case("group", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.ignore_mask = 0x10000;
    bad_case("mask", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.flags = 1;
    bad_case("flags", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.size[0] = -1.0;
    bad_case("size", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.size[1] = std::nan("");
    bad_case("nan", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    b = good;
    b.world_matrix[15] = 2.0;
    bad_case("matrix", b, MIYURA_RIG_ERR_INVALID_ARGUMENT);
    {
        std::vector<MiyuraRigPhysicsJoint> jv = s.joints;
        jv.push_back({0u, 9999u});
        MiyuraRigError er = new_err();
        CHECK(miyura_rig_set_physics_rig(s.ctx.c, s.bodies.data(), static_cast<uint32_t>(s.bodies.size()), jv.data(),
                                         static_cast<uint32_t>(jv.size()), 0, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(s.ctx.chain_count() == chains_before);
        CHECK(miyura_rig_set_physics_rig(s.ctx.c, s.bodies.data(), static_cast<uint32_t>(s.bodies.size()), s.joints.data(),
                                         static_cast<uint32_t>(s.joints.size()), 4u, &er) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    }
    // 退出 PMX 模式：链作废，回到候选驱动的发现（无候选 -> 0 链）
    CHECK(miyura_rig_clear_physics_rig(s.ctx.c) == MIYURA_RIG_OK);
    MiyuraRigPhysicsRigInfo inf{};
    inf.struct_size = sizeof inf;
    CHECK(miyura_rig_get_physics_rig_info(s.ctx.c, &inf) == MIYURA_RIG_OK && inf.active == 0);
    CHECK(miyura_rig_set_candidates(s.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
    s.ctx.discover_group();
    CHECK(s.ctx.chain_count() == 0);
    // 重新载入骨架清除物理刚体拓扑
    CHECK(s.set_rig() == MIYURA_RIG_OK);
    s.ctx.skeleton(s.syn);
    CHECK(miyura_rig_get_physics_rig_info(s.ctx.c, &inf) == MIYURA_RIG_OK && inf.active == 0);
    // 零刚体也合法（0 链）
    CHECK(miyura_rig_set_physics_rig(s.ctx.c, nullptr, 0, nullptr, 0, 0, &e) == MIYURA_RIG_OK);
    s.ctx.discover_group();
    CHECK(s.ctx.chain_count() == 0);
}

}  // namespace

// ------------------------------------------------------------------ [T3] ：盒刚体取最小横向半厚；节点半径按静止间隙截上限
TEST(box_radius_is_transverse_and_clamped_by_gap) {
    float skirt_margin = 0.0f;  // 预设 collision_margin：选择阶段并入节点半径，故用预设值而不写死
    auto run = [&skirt_margin](double hips_r, float* r_before, float* r_after, uint32_t* overlaps, float* r_sel_only = nullptr) {
        rs::Ctx ctx;
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        rs::Synth syn;
        const int root = syn.add("root", -1, 0, 0, 0, 0, 1, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hips = syn.add("hips", root, 0, 1.0, 0, 0, 0.9, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int s1 = syn.add("skirt_a", hips, 0, 1.0, -0.08, 0, 0.83, -0.125);
        syn.add("skirt_b", s1, 0, 0.83, -0.125, 0, 0.91, -0.125, MIYURA_RIG_BONE_IS_END);
        syn.build();
        ctx.skeleton(syn);
        std::vector<MiyuraRigPhysicsBody> bodies;
        bodies.push_back(make_body(static_cast<uint32_t>(hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, kHipsGroup, 0,
                                   hips_r, 0.0813, 0, nullptr));
        const double w[16] = {0, 1, 0, 0, 1, 0, 0, 0.965, 0, 0, -1, 0.007, 0, 0, 0, 1};
        std::memcpy(bodies[0].world_matrix, w, sizeof w);
        // 盒：半宽 0.06（x）、半厚 0.008（y，沿骨方向的是世界 y）、0.04（z）。沿骨轴那一轴不计入 -> min(0.06, 0.04)
        bodies.push_back(make_body(static_cast<uint32_t>(s1), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_BOX, kSkirtGroup, 0, 0.06, 0.008, 0.04));
        bodies.push_back(make_body(static_cast<uint32_t>(s1 + 1), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_BOX, kSkirtGroup, 0, 0.06, 0.008, 0.04));
        std::vector<MiyuraRigPhysicsJoint> joints = {{0u, 1u}, {1u, 2u}};
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), 3, joints.data(), 2, 0, &e) == MIYURA_RIG_OK);
        ctx.discover_group();
        CHECK(ctx.c->model.chains.size() == 1 && ctx.c->model.chains[0].node_radius.size() == 2);
        skirt_margin = ctx.c->presets.presets[static_cast<size_t>(ctx.c->model.chains[0].preset_index)].collision_margin;
        *r_before = ctx.c->model.chains[0].node_radius[1];
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        // 截断在选择阶段生效（不预检也拿到截断半径）；raw 不变，反复选择幂等
        if (r_sel_only) *r_sel_only = ctx.c->model.chains[0].node_radius[1];
        const std::vector<float> raw = ctx.c->model.chains[0].node_radius_raw;
        CHECK(raw.size() == 2 && std::fabs(raw[1] - 0.04f) < 1e-7f);
        for (int rep = 0; rep < 3; ++rep) {
            CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
            CHECK(ctx.c->model.chains[0].node_radius[1] == (r_sel_only ? *r_sel_only : ctx.c->model.chains[0].node_radius[1]));
            CHECK(ctx.c->model.chains[0].node_radius_raw == raw);
        }
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        *r_after = ctx.c->model.chains[0].node_radius[1];  // 预检只读：半径与选择后一致
        MiyuraRigModelCounts mc{};
        mc.struct_size = sizeof mc;
        CHECK(miyura_rig_query_model_counts(ctx.c, &mc) == MIYURA_RIG_OK);
        *overlaps = mc.preflight_overlap_count;
    };
    float b0 = 0, a0 = 0, b1 = 0, a1 = 0;
    uint32_t o0 = 99, o1 = 99;
    run(0.0914, &b0, &a0, &o0);  // 间隙宽裕：半径 = 0.04，不截
    CHECK(std::fabs(b0 - 0.04f) < 1e-7f && std::fabs(a0 - (0.04f + skirt_margin)) < 1e-6f && o0 == 0);
    // 髋胶囊半径 0.17：节点 1 到胶囊轴 0.18883 -> 间隙 0.01883 -> 半径截到 0.01783；预检不再有穿插
    float s1 = 0;
    run(0.17, &b1, &a1, &o1, &s1);
    CHECK(std::fabs(b1 - 0.04f) < 1e-7f);
    CHECK(std::fabs(s1 - 0.01783f) < 5e-4f && s1 == a1);  // 选择阶段已截断
    CHECK(std::fabs(a1 - 0.01783f) < 5e-4f && o1 == 0);
}

// ------------------------------------------------------------------ 异常 PMX 刚体脱骨与超长末骨尾防护
TEST(detached_dynamic_body_ignored_and_runaway_leaf_tail_disabled) {
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    rs::Synth syn;
    const int root = syn.add("root", -1, 0, 0, 0, 0, 1.0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int chest = syn.add("chest", root, 0, 1.2, 0, 0, 1.35, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    // 正常 3 骨链，但末骨尾端飞到 y = 2.25 m（1.0 m 长 >> 6 * 0.05 m）：应关闭 tail_node（node_count == 3）
    const int c0 = syn.add("ribbon_0", chest, 0.0, 1.30, 0.1, 0.0, 1.25, 0.1);
    const int c1 = syn.add("ribbon_1", c0, 0.0, 1.25, 0.1, 0.0, 1.20, 0.1);
    const int c2 = syn.add("ribbon_2", c1, 0.0, 1.20, 0.1, 0.0, 2.25, 0.1);
    // 严重脱骨的异常动态骨：骨头在 y = 2.25 m，但其动态刚体中心在 y = 1.20 m（偏离 1.05 m > 0.45 m）
    const int bad = syn.add("bad_detached", c2, 0.0, 2.25, 0.1, 0.0, 2.33, 0.1);
    syn.build();
    ctx.skeleton(syn);
    const std::vector<double>& M = syn.mats;
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    bodies.push_back(make_body(static_cast<uint32_t>(chest), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0, 0.08, 0, 0, &M[static_cast<size_t>(chest) * 16]));
    for (int b : {c0, c1, c2})
        bodies.push_back(make_body(static_cast<uint32_t>(b), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 5, 0, 0.02, 0, 0, &M[static_cast<size_t>(b) * 16]));
    // 脱骨刚体：world_matrix 放在 (0, 1.20, 0.1)，距离 bad 骨头 1.05 m
    MiyuraRigPhysicsBody det = make_body(static_cast<uint32_t>(bad), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_SPHERE, 5, 0, 0.02, 0, 0);
    det.world_matrix[7] = 1.20;
    det.world_matrix[11] = 0.10;
    bodies.push_back(det);
    joints.push_back({0u, 1u});
    joints.push_back({1u, 2u});
    joints.push_back({2u, 3u});
    joints.push_back({3u, 4u});
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) == MIYURA_RIG_OK);
    MiyuraRigPhysicsRigInfo inf{};
    inf.struct_size = sizeof inf;
    CHECK(miyura_rig_get_physics_rig_info(ctx.c, &inf) == MIYURA_RIG_OK);
    CHECK(inf.ignored_body_count == 1 && inf.dynamic_body_count == 3);
    ctx.discover_group();
    CHECK(ctx.chain_count() == 1);
    const MiyuraRigChainInfo ci = ctx.info(0);
    CHECK(ci.bone_count == 3 && ci.node_count == 3);  // 超长末骨尾被关闭：3 骨 -> 3 节点
}

// ------------------------------------------------------------------ SKIP_STATIC_COLLIDERS：保留锚点与 X2，支持零碰撞与混合拟合
TEST(r7_skip_static_colliders_preserves_anchors_and_x2_supports_zero_and_meshfit) {
    Scene s;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_physics_rig(s.ctx.c, s.bodies.data(), static_cast<uint32_t>(s.bodies.size()), s.joints.data(),
                                     static_cast<uint32_t>(s.joints.size()),
                                     MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS, &e) == MIYURA_RIG_OK);
    MiyuraRigPhysicsRigInfo inf{};
    inf.struct_size = sizeof inf;
    CHECK(miyura_rig_get_physics_rig_info(s.ctx.c, &inf) == MIYURA_RIG_OK);
    CHECK(inf.active == 1 && inf.static_prim_count == 0 && inf.dynamic_body_count > 0);
    CHECK((inf.flags & MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS) != 0u);
    s.ctx.discover_group();
    CHECK(s.ctx.chain_count() >= 4);
    // 动态链锚点仍正确绑定至静态刚体所附骨
    for (uint32_t ci = 0; ci < s.ctx.chain_count(); ++ci) {
        const MiyuraRigChainInfo ci_info = s.ctx.info(ci);
        if (ci_info.skip_reason == 0) CHECK(ci_info.anchor_bone >= 0);
    }
    // X2 横向连携照常生成
    MiyuraRigX2SuggestOptions xo{};
    xo.struct_size = sizeof xo;
    xo.stiffness = 0.5f;
    xo.max_stretch_ratio = 1.2f;
    CHECK(miyura_rig_physics_rig_auto_x2(s.ctx.c, &xo, 2, &e) == MIYURA_RIG_OK);
    size_t nx2 = 0;
    CHECK(miyura_rig_get_x2_links(s.ctx.c, nullptr, 0, &nx2) == MIYURA_RIG_ERR_BUFFER_TOO_SMALL && nx2 > 0);
    // 1. 零碰撞体模式直接选择 -> 构建成功（collider_count == 0）
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    so.flags = MIYURA_RIG_SELECT_BIDIRECTIONAL;
    CHECK(miyura_rig_select_colliders(s.ctx.c, &so, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    CHECK(miyura_rig_build_model(s.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(s.ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.collider_count == 0 && mc.built_chain_count >= 4);

    // 2. 全部链关闭碰撞后，physics_rig_auto_x2 自动清空 X2 且不报错
    for (uint32_t ci = 0; ci < s.ctx.chain_count(); ++ci)
        CHECK(miyura_rig_set_chain_collision_enabled(s.ctx.c, ci, 0) == MIYURA_RIG_OK);
    CHECK(miyura_rig_physics_rig_auto_x2(s.ctx.c, &xo, 2, &e) == MIYURA_RIG_OK);
    nx2 = 99;
    CHECK(miyura_rig_get_x2_links(s.ctx.c, nullptr, 0, &nx2) == MIYURA_RIG_OK && nx2 == 0);
    CHECK(miyura_rig_select_colliders(s.ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_build_model(s.ctx.c, &bo, &e) == MIYURA_RIG_OK);
}

TFW_MAIN()
