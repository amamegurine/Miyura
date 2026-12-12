// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M4：初始姿态构建与收敛预热。全部经公开 C ABI。
// 预热输入各链 reset_mode 恒为 0、move_cancel_override 恒为 0.0f（临时处置）。
// 状态块整体字节比较需要 M6 的 compare_state；本文件只比较输出（含位置、两类矩阵、终端矩阵）。
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

MiyuraWarmupInput warm_of(const Frame& f) {
    MiyuraWarmupInput w{};
    w.struct_size = sizeof(MiyuraWarmupInput);
    w.role_wind = f.in.role_wind;
    w.external_parent_count = f.in.external_parent_count;
    w.chain_count = f.in.chain_count;
    w.collision_bone_count = f.in.collision_bone_count;
    w.dynamic_collider_count = f.in.dynamic_collider_count;
    w.external_parent_transforms = f.in.external_parent_transforms;
    w.chains = f.in.chains;
    w.collision_bones = f.in.collision_bones;
    w.dynamic_colliders = f.in.dynamic_colliders;
    return w;
}

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(Model& m) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
    }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

// 基础帧：每条外部链的父变换为平移 (0.2k, 1, 0)；wind / force 可选
Frame base_frame(const Model& m, uint64_t idx, float wind = 0.0f, float force = 0.0f) {
    Frame f = make_frame(m, idx, 1.0f);
    for (size_t k = 0; k < f.parents.size(); ++k) f.parents[k] = mat_translate(0.2f * static_cast<float>(k), 1.0f, 0.0f);
    f.in.role_wind = v3(wind, 0.0f, 0.5f * wind);
    for (size_t c = 0; c < m.chains.size(); ++c) {
        if (force != 0.0f) f.forces[c].assign(m.chains[c].node_count - 1, v3(force, 0.0f, 0.0f));
    }
    f.finalize();
    return f;
}

uint32_t term_count(const Model& m) { return total_terminals(m); }

std::vector<uint8_t> do_warm(MiyuraInstance* inst, const Model& m, const Frame& f, uint32_t rounds, MiyuraStatus* st,
                             Output* keep = nullptr) {
    Output o(total_nodes(m), term_count(m));
    o.fill(0xAB);
    MiyuraWarmupInput w = warm_of(f);
    *st = miyura_warmup(inst, &w, rounds, &o.out);
    if (keep) *keep = o;
    return o.bytes();
}

std::vector<uint8_t> do_step(MiyuraInstance* inst, const Model& m, Frame& f, MiyuraStatus* st, uint8_t skip = 0) {
    Output o(total_nodes(m), term_count(m));
    o.fill(0xAB);
    f.in.skip = skip;
    *st = miyura_step(inst, &f.in, &o.out);
    return o.bytes();
}

std::vector<uint8_t> read_out(MiyuraInstance* inst, const Model& m) {
    Output o(total_nodes(m), term_count(m));
    o.fill(0xCD);
    CHECK_EQ(miyura_read_output(inst, &o.out), MIYURA_OK);
    return o.bytes();
}

bool all_finite_bytes(const std::vector<uint8_t>& b) {
    for (size_t i = 0; i + 4 <= b.size(); i += 4) {
        float f;
        std::memcpy(&f, &b[i], 4);
        if (!std::isfinite(f)) return false;
    }
    return true;
}

float dist(const MiyuraVec3& a, const MiyuraVec3& b) {
    const float dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

Model group_two() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.1f);
    for (auto& c : m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.finalize();
    return m;
}
Model group_target() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.1f);
    for (auto& c : m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].target_chain_index = 0;
    m.finalize();
    return m;
}

MiyuraNodeRef ref(uint32_t chain, uint32_t node, uint8_t term = 0) {
    MiyuraNodeRef r{};
    r.chain_index = chain;
    r.node_index = node;
    r.is_terminal = term;
    return r;
}

// 水平伸出的单链（骨轴 +X 对齐父空间 +X），父变换 (0, 0.5, 0)
Model horizontal_chain(uint32_t N, float L) {
    Model m = hanging_chain(N, L);
    m.chains[0].base_root_rotation = v3(0.0f, 0.0f, 0.0f);
    m.finalize();
    return m;
}

}  // namespace

// ----------------------------------------------------------------------------------------------
TEST(m4_c4_1_zero_round_ground_sentinel_and_reproject) {
    for (int mode = 0; mode < 2; ++mode) {
        const float gy = (mode == 0) ? 1001.0f : 0.5f;
        Model m = horizontal_chain(4, 0.1f);
        Inst I(m);
        Frame f = base_frame(m, 1);
        f.parents[0] = mat_translate(0.0f, 0.5f, 0.0f);
        f.ctl[0].ground_rect = MiyuraGroundRect{-1.0f, -1.0f, 2.0f, 2.0f, gy, gy};
        f.finalize();
        MiyuraStatus st;
        Output keep(4, 0);
        do_warm(I.p, m, f, 0, &st, &keep);
        CHECK_EQ(st, MIYURA_OK);
        const MiyuraVec3* p = keep.pos.data();
        if (mode == 0) {
            // 哨兵 1001.0f：地面不禁用上推，节点 1 水平伸出
            CHECK(std::fabs(p[1].x - 0.1f) < 1e-5f);
            CHECK(std::fabs(p[1].y - 0.5f) < 1e-5f);
        } else {
            // y_thr = 0.5 + 0.02 + 0.02 = 0.54；候选 (0.1, 0.5) 抬到 0.54 后按 0.1 重投影
            const double dx = 0.1, dy = 0.04, L = std::sqrt(dx * dx + dy * dy);
            CHECK(std::fabs(p[1].x - 0.1 * dx / L) < 2e-5);
            CHECK(std::fabs(p[1].y - (0.5 + 0.1 * dy / L)) < 2e-5);
            CHECK(std::fabs(dist(p[1], p[0]) - 0.1f) < 2e-5f);
        }
        // 前半：关节头矩阵平移列与节点位置逐位相等（全部 k）
        for (uint32_t k = 0; k < 4; ++k) {
            CHECK_BITS(keep.mu[k].m[3], p[k].x);
            CHECK_BITS(keep.mu[k].m[7], p[k].y);
            CHECK_BITS(keep.mu[k].m[11], p[k].z);
        }
        // completed_steps 不变：下一帧 frame_index = 1 被接受
        Frame f1 = base_frame(m, 1);
        std::vector<uint8_t> o = do_step(I.p, m, f1, &st);
        CHECK_EQ(st, MIYURA_OK);
        Frame f2 = base_frame(m, 2);
        do_step(I.p, m, f2, &st);
        CHECK_EQ(st, MIYURA_OK);
    }
}

TEST(m4_c4_1_zero_round_orient_refs_and_terminal) {
    Model m = hanging_chain(4, 0.1f);
    m.chains[0].has_terminal_bone = 1;
    m.chains[0].terminal_length = 0.05f;
    auto& n = m.nodes[0][1];  // 节点 2
    n.orient_ref.enabled = 1;
    n.orient_ref.target_n = ref(0, 2);
    n.orient_ref.target_u = ref(0, 0);
    n.orient_ref.target_d = ref(0, 3);
    n.orient_ref.target_l = ref(0, 0, 0);
    n.orient_ref.target_r = ref(0, 1);
    n.orient_ref.local_correction = mat_identity();
    m.finalize();
    Inst I(m);
    Frame f = base_frame(m, 1);
    MiyuraStatus st;
    Output keep(4, 1);
    do_warm(I.p, m, f, 0, &st, &keep);
    CHECK_EQ(st, MIYURA_OK);
    // 终端矩阵由 M_{N-1} 沿 +X 右平移 sx * L_term 得到（hanging：+X 指向 -Y）
    CHECK(std::fabs(keep.tu[0].m[7] - (keep.pos[3].y - 0.05f)) < 1e-5f);
    // 朝向参考节点 2：含缩放矩阵已由 F.2 写出（行列式 1、平移列 = p_N = 节点 2）
    const MiyuraMat4x4& ms = keep.ms[2];
    CHECK_BITS(ms.m[3], keep.pos[2].x);
    CHECK_BITS(ms.m[7], keep.pos[2].y);
    CHECK_BITS(ms.m[15], 1.0f);
    float det = ms.m[0] * (ms.m[5] * ms.m[10] - ms.m[6] * ms.m[9]) - ms.m[1] * (ms.m[4] * ms.m[10] - ms.m[6] * ms.m[8]) +
                ms.m[2] * (ms.m[4] * ms.m[9] - ms.m[5] * ms.m[8]);
    CHECK(std::fabs(det - 1.0f) < 1e-4f);
    // 与同位置无朝向参考的 mu 比较：旋转部分与 mu 不同或至少非零
    bool nonzero = false;
    for (int i = 0; i < 12; ++i) nonzero = nonzero || ms.m[i] != 0.0f;
    CHECK(nonzero);
}

// ----------------------------------------------------------------------------------------------
TEST(m4_c4_2_wind_masked_force_applied_limit) {
    Model m = hanging_chain(4, 0.1f);
    m.chains[0].wind_coeff = 1.0f;
    Inst I(m);
    MiyuraStatus st;
    auto run = [&](float wind, float force) {
        Inst J(m);
        Frame f = base_frame(m, 1, wind, force);
        return do_warm(J.p, m, f, 60, &st);
    };
    std::vector<uint8_t> a = run(0.0f, 0.0f), b = run(0.05f, 0.0f);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(a == b);  // 预热屏蔽风：逐位相同
    CHECK(all_finite_bytes(a));
    std::vector<uint8_t> c = run(0.0f, 0.002f);
    CHECK(a != c);  // 外力每轮施加
    std::vector<uint8_t> c2 = run(0.05f, 0.002f);
    CHECK(c == c2);
    // 外力推动：外力为 +x 时末节点 x 偏移
    {
        Inst J(m);
        Frame f = base_frame(m, 1, 0.0f, 0.002f);
        Output keep(4, 0);
        do_warm(J.p, m, f, 60, &st, &keep);
        CHECK(keep.pos[3].x > 1e-4f);
    }
    // 上限
    Frame f = base_frame(m, 1);
    Output o(4, 0);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(I.p, &w, 10001u, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
    CHECK_EQ(miyura_warmup(I.p, &w, 10000u, nullptr), MIYURA_OK);
}

// 群组管线同样屏蔽风
TEST(m4_c4_2_group_wind_masked) {
    Model m = group_two();
    for (auto& c : m.chains) c.wind_coeff = 1.0f;
    m.finalize();
    MiyuraStatus st;
    auto run = [&](float wind) {
        Inst J(m);
        Frame f = base_frame(m, 1, wind, 0.001f);
        return do_warm(J.p, m, f, 30, &st);
    };
    CHECK(run(0.0f) == run(0.05f));
    CHECK_EQ(st, MIYURA_OK);
}

// ----------------------------------------------------------------------------------------------
namespace {
void deferred_vs_immediate(Model m, int rounds, const char* label) {
    m.finalize();
    for (auto& c : m.chains) c.wind_coeff = 1.0f;
    m.finalize();
    Inst A(m), B(m);
    Frame fa = base_frame(m, 1, 0.01f, 0.001f);
    Frame fb = base_frame(m, 1, 0.01f, 0.001f);
    MiyuraStatus st;
    CHECK_EQ(miyura_set_deferred_warmup(A.p, rounds), MIYURA_OK);
    std::vector<uint8_t> oa = do_step(A.p, m, fa, &st);
    CHECK_EQ(st, MIYURA_OK);
    int32_t cnt = 99;
    CHECK_EQ(miyura_get_deferred_warmup(A.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 0);

    MiyuraWarmupInput w = warm_of(fb);
    CHECK_EQ(miyura_warmup(B.p, &w, static_cast<uint32_t>(rounds), nullptr), MIYURA_OK);
    std::vector<uint8_t> ob = do_step(B.p, m, fb, &st);
    CHECK_EQ(st, MIYURA_OK);
    if (oa != ob) std::printf("  mismatch in %s\n", label);
    CHECK(oa == ob);
    CHECK(all_finite_bytes(oa));

    // 同一输入但不预热：结果应不同（预热确实发生）
    Inst C(m);
    Frame fc = base_frame(m, 1, 0.01f, 0.001f);
    std::vector<uint8_t> oc = do_step(C.p, m, fc, &st);
    CHECK(oc != oa);
}
}  // namespace

TEST(m4_c4_3_deferred_equals_immediate_single) { deferred_vs_immediate(hanging_chain(4, 0.1f), 3, "single"); }
TEST(m4_c4_3_deferred_equals_immediate_group_two_chains) { deferred_vs_immediate(group_two(), 3, "group_two"); }
TEST(m4_c4_3_deferred_equals_immediate_group_target) { deferred_vs_immediate(group_target(), 3, "group_target"); }
TEST(m4_c4_3_deferred_equals_immediate_mixed_parent_child) {
    // 链 0 群组（compute_mode 2）+ 子链 1 单链（依附链 0 末节点）+ 子链 2 群组
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    m.chains[1].has_external_parent = 0;
    m.chains[1].parent_ref.chain_index = 0;
    m.chains[1].parent_ref.node_index = 3;
    m.chains[1].parent_ref.is_terminal = 0;
    m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;  // 触发群组总标志
    m.finalize();
    deferred_vs_immediate(m, 4, "mixed");
}

TEST(m4_c4_3_negative_count_no_warmup) {
    Model m = hanging_chain(4, 0.1f);
    Inst A(m), B(m);
    MiyuraStatus st;
    CHECK_EQ(miyura_set_deferred_warmup(A.p, -3), MIYURA_OK);
    Frame fa = base_frame(m, 1, 0.0f, 0.001f), fb = base_frame(m, 1, 0.0f, 0.001f);
    std::vector<uint8_t> oa = do_step(A.p, m, fa, &st);
    CHECK_EQ(st, MIYURA_OK);
    int32_t cnt = 0;
    CHECK_EQ(miyura_get_deferred_warmup(A.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, -3);
    std::vector<uint8_t> ob = do_step(B.p, m, fb, &st);  // 计数 0，未预热
    CHECK(oa == ob);
    CHECK_EQ(miyura_set_deferred_warmup(A.p, 10001), MIYURA_ERR_LIMIT_EXCEEDED);
    CHECK_EQ(miyura_get_deferred_warmup(A.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, -3);
}

// ----------------------------------------------------------------------------------------------
TEST(m4_c4_6_skip_zero_side_effect) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    MiyuraStatus st;
    for (uint64_t k = 1; k <= 4; ++k) {
        Frame f = base_frame(m, k, 0.0f, 0.001f);
        do_step(I.p, m, f, &st);
        CHECK_EQ(st, MIYURA_OK);
    }
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 3), MIYURA_OK);
    std::vector<uint8_t> before = read_out(I.p, m);
    Frame fs = base_frame(m, 77, 0.0f, 0.001f);  // skip 帧内容不校验
    fs.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
    fs.finalize();
    std::vector<uint8_t> os = do_step(I.p, m, fs, &st, 1);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(os == before);
    CHECK(read_out(I.p, m) == before);
    int32_t cnt = 0;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);
    Frame f5 = base_frame(m, 5, 0.0f, 0.001f);
    do_step(I.p, m, f5, &st);
    CHECK_EQ(st, MIYURA_OK);  // frame_index = 5 被接受
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 0);
}

// ----------------------------------------------------------------------------------------------
TEST(m4_c4_7_validation_before_warmup_and_rollback) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    MiyuraStatus st;
    for (uint64_t k = 1; k <= 4; ++k) {
        Frame f = base_frame(m, k, 0.0f, 0.001f);
        do_step(I.p, m, f, &st);
        CHECK_EQ(st, MIYURA_OK);
    }
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 3), MIYURA_OK);
    std::vector<uint8_t> before = read_out(I.p, m);
    int32_t cnt = 0;

    // (1) 帧号错误
    Frame f6 = base_frame(m, 6, 0.0f, 0.001f);
    std::vector<uint8_t> o = do_step(I.p, m, f6, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    CHECK(read_out(I.p, m) == before);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);

    // (2) 带列表重置 + 正延迟预热
    Frame fr = base_frame(m, 5, 0.0f, 0.001f);
    fr.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
    fr.poses[0].assign(3, MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0.0f, 0.0f, 0.0f}});
    fr.finalize();
    do_step(I.p, m, fr, &st);
    CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
    CHECK(read_out(I.p, m) == before);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);

    // (2') 外部父变换计数错误
    Frame fp = base_frame(m, 5, 0.0f, 0.001f);
    fp.parents.push_back(mat_identity());
    fp.finalize();
    do_step(I.p, m, fp, &st);
    CHECK(st != MIYURA_OK);
    CHECK(read_out(I.p, m) == before);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);
}

TEST(m4_c4_7_non_finite_rollback_keeps_count) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    MiyuraStatus st;
    for (uint64_t k = 1; k <= 4; ++k) {
        Frame f = base_frame(m, k, 0.0f, 0.001f);
        do_step(I.p, m, f, &st);
        CHECK_EQ(st, MIYURA_OK);
    }
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 3), MIYURA_OK);
    std::vector<uint8_t> before = read_out(I.p, m);
    // 巨大但有限的外力：预热中加速度溢出为非有限
    Frame f = base_frame(m, 5, 0.0f, 3.0e38f);
    Output o(4, 0);
    o.fill(0xAB);
    std::vector<uint8_t> sentinel = o.bytes();
    st = miyura_step(I.p, &f.in, &o.out);
    CHECK_EQ(st, MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(o.bytes() == sentinel);  // out 未写入
    CHECK(read_out(I.p, m) == before);
    int32_t cnt = 0;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);
}

// ----------------------------------------------------------------------------------------------
TEST(m4_c4_8_degenerate_direction_and_radius) {
    {
        Model m = hanging_chain(4, 0.1f);
        m.nodes[0][0].rest_length = 0.0f;  // 节点 1 静止骨长 0
        m.nodes[0][0].rest_local_target = {0.0f, 0.0f, 0.0f};
        Inst I(m);
        Frame f = base_frame(m, 1);
        MiyuraStatus st;
        Output keep(4, 0);
        do_warm(I.p, m, f, 0, &st, &keep);
        CHECK_EQ(st, MIYURA_OK);
        CHECK(all_finite_bytes(keep.bytes()));
        CHECK_BITS(keep.pos[1].x, keep.pos[0].x);
        CHECK_BITS(keep.pos[1].y, keep.pos[0].y);
        // 节点 2 候选点 = p1（方向为零向量）；随后压缩分支取 L_out = L_des，
        // 瞄准方向由零向量的 atan2_f32（零符号）决定，故只断言段长
        CHECK(std::fabs(dist(keep.pos[2], keep.pos[1]) - 0.1f) < 1e-5f);
    }
    // 静态球体推出量按 R = r2 + rc 计算
    const float rc = 0.06f;
    const float r2s[2] = {0.0f, 0.1f};
    for (float r2 : r2s) {
        Model m = hanging_chain(4, 0.1f);
        m.nodes[0][1].collision_radius = r2;
        MiyuraStaticCollider s{};
        s.type = MIYURA_COLLIDER_SPHERE;
        s.bone_id_a = 7;
        s.bone_id_b = MIYURA_BONE_ID_NONE;
        s.radius = rc;
        s.point_a = v3(0.0f, 0.0f, 0.0f);
        s.point_b = v3(0.0f, 0.0f, 0.0f);
        m.prim[0].push_back(s);
        Inst I(m);
        Frame f = base_frame(m, 1);
        f.bones.push_back(MiyuraBoneTransform{7, mat_translate(-0.05f, 0.8f, 0.0f)});
        f.finalize();
        MiyuraStatus st;
        Output keep(4, 0);
        do_warm(I.p, m, f, 0, &st, &keep);
        CHECK_EQ(st, MIYURA_OK);
        const MiyuraVec3 C = v3(-0.05f, 0.8f, 0.0f);
        // 节点 1 在 (0, 0.9, 0)，距球心 0.112 > 0.02 + 0.06：不受影响
        CHECK(std::fabs(keep.pos[1].y - 0.9f) < 1e-5f);
        CHECK(std::fabs(dist(keep.pos[2], C) - (r2 + rc)) < 2e-4f);
    }
}

// ---------------------------------------------------------------------------------------------- 后半
TEST(m4_c4_9_history_discarded) {
    for (int kind = 0; kind < 2; ++kind) {
        Model m = (kind == 0) ? hanging_chain(4, 0.1f) : group_two();
        for (auto& c : m.chains) c.wind_coeff = 1.0f;
        m.finalize();
        Inst A(m), B(m);
        MiyuraStatus st;
        for (uint64_t k = 1; k <= 5; ++k) {
            Frame f = base_frame(m, k, 0.02f * static_cast<float>(k), 0.0005f * static_cast<float>(k));
            f.parents[0] = mat_translate(0.05f * static_cast<float>(k), 1.0f, 0.0f);
            f.finalize();
            if (k == 1) {
                f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
                f.poses[0].assign(3, MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0.0f, 0.0f, 0.0f}});
                for (int q = 0; q < 3; ++q) f.poses[0][q].local_position.x = 0.05f * static_cast<float>(q);
                f.finalize();
            }
            do_step(A.p, m, f, &st);
            CHECK_EQ(st, MIYURA_OK);
        }
        Frame f6 = base_frame(m, 6, 0.03f, 0.001f);
        f6.parents[0] = mat_translate(0.4f, 1.1f, 0.0f);
        f6.finalize();
        CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
        std::vector<uint8_t> oa = do_step(A.p, m, f6, &st);
        CHECK_EQ(st, MIYURA_OK);

        Frame g = f6;
        g.in.frame_index = 1;
        MiyuraWarmupInput w = warm_of(g);
        CHECK_EQ(miyura_warmup(B.p, &w, 3, nullptr), MIYURA_OK);
        std::vector<uint8_t> ob = do_step(B.p, m, g, &st);
        CHECK_EQ(st, MIYURA_OK);
        CHECK(oa == ob);
        // 之后继续步进，A 为 frame 7，B 为 frame 2：仍逐位一致
        Frame h7 = base_frame(m, 7, 0.01f, 0.0f), h2 = base_frame(m, 2, 0.01f, 0.0f);
        CHECK(do_step(A.p, m, h7, &st) == do_step(B.p, m, h2, &st));
    }
}

// ---------------------------------------------------------------------------------------------- (2)
TEST(m4_c4_10_immediate_warmup_keeps_deferred_count) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    MiyuraStatus st;
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 3), MIYURA_OK);
    Frame f = base_frame(m, 1, 0.0f, 0.001f);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(I.p, &w, 5, nullptr), MIYURA_OK);
    int32_t cnt = 0;
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);
    do_step(I.p, m, f, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(miyura_get_deferred_warmup(I.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 0);
}

// ---------------------------------------------------------------------------------------------- 确定性
TEST(m4_same_sequence_twice_bit_identical) {
    for (int kind = 0; kind < 3; ++kind) {
        auto run = [&]() {
            Model m = (kind == 0) ? hanging_chain(5, 0.1f) : (kind == 1 ? group_two() : group_target());
            Inst I(m);
            std::vector<uint8_t> all;
            MiyuraStatus st;
            Frame fw = base_frame(m, 1, 0.01f, 0.002f);
            std::vector<uint8_t> a = do_warm(I.p, m, fw, 25, &st);
            all.insert(all.end(), a.begin(), a.end());
            for (uint64_t k = 1; k <= 4; ++k) {
                Frame f = base_frame(m, k, 0.01f, 0.001f);
                std::vector<uint8_t> o = do_step(I.p, m, f, &st);
                all.insert(all.end(), o.begin(), o.end());
            }
            CHECK(all_finite_bytes(all));
            return all;
        };
        long where = 0;
        CHECK(tfw::run_twice_identical(run, &where));
    }
}

TFW_MAIN()
