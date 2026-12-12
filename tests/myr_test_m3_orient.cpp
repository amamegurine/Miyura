// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M3 阶段 F.2 五点朝向参考基组重算。
// 单元测试手工构造 Ctx，直接写入无缩放矩阵后调用 orient_refs_f2；集成测试经公开 C ABI。
#include <cmath>
#include <cstring>

#include "core/myr_frame.h"
#include "core/myr_instance.h"
#include "core/myr_stages.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;
using miyura::M4;
using miyura::V3;

namespace {

constexpr float PZ = 0.0f;

MiyuraNodeRef ref(uint32_t chain, uint32_t node, uint8_t term = 0) {
    MiyuraNodeRef r{};
    r.chain_index = chain;
    r.node_index = node;
    r.is_terminal = term;
    return r;
}

void enable_orient(MiyuraNodeDesc& n, MiyuraNodeRef N, MiyuraNodeRef U, MiyuraNodeRef D, MiyuraNodeRef L,
                   MiyuraNodeRef R, const MiyuraMat4x4& M) {
    n.orient_ref.enabled = 1;
    n.orient_ref.target_n = N;
    n.orient_ref.target_u = U;
    n.orient_ref.target_d = D;
    n.orient_ref.target_l = L;
    n.orient_ref.target_r = R;
    n.orient_ref.local_correction = M;
}

struct Harness {
    Model m;
    Frame f;
    MiyuraInstance* inst = nullptr;
    miyura::FrameView fv{};
    Harness() = default;
    Harness(const Harness&) = delete;
    Harness& operator=(const Harness&) = delete;
    ~Harness() {
        if (inst) miyura_destroy(inst);
    }
    bool build() {
        m.finalize();
        if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return false;
        f.finalize();
        fv = miyura::view_of(&f.in);
        return true;
    }
    miyura::Ctx ctx() {
        miyura::KernelOpts o;
        o.dt = 1.0f;
        return miyura::Ctx{inst, inst->model, miyura::make_state_view(inst->layout, inst->state), fv, o, 1.0f};
    }
};

M4 trans4(float x, float y, float z) {
    M4 r = miyura::m4_identity();
    r.m[3] = x; r.m[7] = y; r.m[11] = z;
    return r;
}

M4 sentinel(float base) {
    M4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = base + static_cast<float>(i) * 0.25f;
    return r;
}

bool same_bytes(const M4& a, const M4& b) { return std::memcmp(a.m, b.m, sizeof a.m) == 0; }

float det3(const M4& a) {
    const float* m = a.m;
    return m[0] * (m[5] * m[10] - m[6] * m[9]) - m[1] * (m[4] * m[10] - m[6] * m[8]) +
           m[2] * (m[4] * m[9] - m[5] * m[8]);
}
float col_dot(const M4& a, int i, int j) {
    return a.m[i] * a.m[j] + a.m[4 + i] * a.m[4 + j] + a.m[8 + i] * a.m[8 + j];
}

// 模型：链 0 四节点（节点 1、2 启用朝向参考，节点 3 不启用），链 1 三节点带终端
// 链 0 节点 1：N = 链0节点1，U = 链0节点0（本链其它节点），D = 链1终端，L = 链1节点1，R = 链1节点2
void build_model(Harness& h, const MiyuraMat4x4& Mref1, const MiyuraMat4x4& Mref2) {
    h.m = hanging_chain(4, 0.1f);
    h.m.add_chain(3, 0.1f);
    h.m.chains[1].has_terminal_bone = 1;
    h.m.chains[1].terminal_length = 0.1f;
    enable_orient(h.m.nodes[0][0], ref(0, 1), ref(0, 0), ref(1, 0, 1), ref(1, 1), ref(1, 2), Mref1);
    // 链 0 节点 2：全部目标取他链节点（含链 1 终端作 N）
    enable_orient(h.m.nodes[0][1], ref(1, 0, 1), ref(1, 0), ref(1, 2), ref(0, 1), ref(0, 3), Mref2);
    h.f = make_frame(h.m, 1, 1.0f);
}

// 写入各目标的无缩放矩阵（平移列）
void set_positions(miyura::Ctx& x, V3 c0n0, V3 c0n1, V3 c0n2, V3 c0n3, V3 c1n0, V3 c1n1, V3 c1n2, V3 term) {
    const miyura::ChainParam& a = x.m.chains[0];
    const miyura::ChainParam& b = x.m.chains[1];
    x.S.mat_u[a.flat + 0] = trans4(c0n0.x, c0n0.y, c0n0.z);
    x.S.mat_u[a.flat + 1] = trans4(c0n1.x, c0n1.y, c0n1.z);
    x.S.mat_u[a.flat + 2] = trans4(c0n2.x, c0n2.y, c0n2.z);
    x.S.mat_u[a.flat + 3] = trans4(c0n3.x, c0n3.y, c0n3.z);
    x.S.mat_u[b.flat + 0] = trans4(c1n0.x, c1n0.y, c1n0.z);
    x.S.mat_u[b.flat + 1] = trans4(c1n1.x, c1n1.y, c1n1.z);
    x.S.mat_u[b.flat + 2] = trans4(c1n2.x, c1n2.y, c1n2.z);
    x.S.term_u[b.terminal_index] = trans4(term.x, term.y, term.z);
}

void fill_sentinels(miyura::Ctx& x) {
    for (uint32_t k = 0; k < x.m.total_nodes; ++k) x.S.mat_s[k] = sentinel(100.0f + static_cast<float>(k));
}

}  // namespace

// ------------------------------------------------------------------ M_ref = I，右手正交、平移 = p_N
TEST(c3_6_identity_right_handed_orthonormal) {
    Harness h;
    build_model(h, mat_identity(), mat_identity());
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    // 目标位置任意（非退化）：D 指向终端骨骼
    set_positions(x, V3{0.1f, 1.0f, 0.2f}, V3{0.3f, 0.5f, -0.1f}, V3{0.0f, 0.0f, 0.0f}, V3{0.2f, -0.4f, 0.3f},
                  V3{1.0f, 1.0f, 1.0f}, V3{0.5f, 0.2f, 0.9f}, V3{-0.6f, 0.4f, 0.1f}, V3{0.7f, -1.2f, 0.4f});
    fill_sentinels(x);
    miyura::orient_refs_f2(x);
    const M4& o = x.S.mat_s[x.idx(0, 1)];
    const V3 pN = V3{0.3f, 0.5f, -0.1f};
    CHECK(std::fabs(det3(o) - 1.0f) <= 1e-4f);
    for (int i = 0; i < 3; ++i) {
        CHECK(std::fabs(col_dot(o, i, i) - 1.0f) <= 1e-5f);
        for (int j = i + 1; j < 3; ++j) CHECK(std::fabs(col_dot(o, i, j)) <= 1e-5f);
    }
    CHECK_BITS(o.m[3], pN.x);
    CHECK_BITS(o.m[7], pN.y);
    CHECK_BITS(o.m[11], pN.z);
    CHECK_BITS(o.m[12], PZ);
    CHECK_BITS(o.m[13], PZ);
    CHECK_BITS(o.m[14], PZ);
    CHECK_BITS(o.m[15], 1.0f);
    // 列 2 = â 指向 p_D(终端) − p_U(本链节点 0)
    V3 a{0.7f - 0.1f, -1.2f - 1.0f, 0.4f - 0.2f};
    float inv = 1.0f / std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
    CHECK(std::fabs(o.m[2] - a.x * inv) <= 1e-5f);
    CHECK(std::fabs(o.m[6] - a.y * inv) <= 1e-5f);
    CHECK(std::fabs(o.m[10] - a.z * inv) <= 1e-5f);
    // 列 1 = b̂ 与 v = p_R − p_L 的关系：右手外积 â × v 同向（点积为正）
    V3 v{-0.6f - 0.5f, 0.4f - 0.2f, 0.1f - 0.9f};
    float s = o.m[1] * (a.y * v.z - a.z * v.y) + o.m[5] * (a.z * v.x - a.x * v.z) + o.m[9] * (a.x * v.y - a.y * v.x);
    CHECK(s > 0.0f);
    // 节点 2（目标全为他链节点、终端作 N）：平移列等于终端位置
    const M4& o2 = x.S.mat_s[x.idx(0, 2)];
    CHECK(std::fabs(det3(o2) - 1.0f) <= 1e-4f);
    CHECK_BITS(o2.m[3], 0.7f);
    CHECK_BITS(o2.m[7], -1.2f);
    CHECK_BITS(o2.m[11], 0.4f);
}

// ------------------------------------------------------------------ 精确数值：M_ref 非单位，手算逐位
TEST(c3_6_general_mref_exact_product_and_scale) {
    MiyuraMat4x4 R = mat_identity();
    const float rows[3][4] = {{1, 2, 3, 4}, {5, 6, 7, 8}, {9, 10, 11, 12}};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 4; ++c) R.m[4 * r + c] = rows[r][c];
    Harness h;
    build_model(h, R, mat_identity());
    h.f.ctl[0].scale = {2.0f, 0.5f, 4.0f};
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    // 链 0 节点 1：p_N = 链0节点1 = (10,20,30)；a = p_D − p_U = (4,0,0)；v = p_R − p_L = (0,0,2)
    // 终端 D = (4,0,0)，U = 链0节点0 = (0,0,0)；L = 链1节点1 = (0,0,0)，R = 链1节点2 = (0,0,2)
    set_positions(x, V3{0, 0, 0}, V3{10, 20, 30}, V3{1, 1, 1}, V3{2, 2, 2}, V3{5, 5, 5}, V3{0, 0, 0}, V3{0, 0, 2},
                  V3{4, 0, 0});
    fill_sentinels(x);
    miyura::orient_refs_f2(x);
    // â = (1,0,0)，b̂ = (0,-1,0)，ĉ = (0,0,1)；B 行：(0,0,1,10)、(0,-1,0,20)、(1,0,0,30)
    // M_out 行0 = R 行2 + 10·底行；行1 = −R 行1 + 20·底行；行2 = R 行0 + 30·底行
    // 缩放 (2, 0.5, 4) 乘第 0、1、2 列
    const float exp[16] = {18, 5, 44, 22, -10, -3, -28, 12, 2, 1, 12, 34, 0, 0, 0, 1};
    const M4& o = x.S.mat_s[x.idx(0, 1)];
    for (int i = 0; i < 16; ++i) CHECK_BITS(o.m[i], exp[i]);
    // 链 1 的缩放不影响链 0 的节点；其余未启用节点、根节点不变
    CHECK(same_bytes(x.S.mat_s[x.idx(0, 0)], sentinel(100.0f)));
    CHECK(same_bytes(x.S.mat_s[x.idx(0, 3)], sentinel(103.0f)));
}

// ------------------------------------------------------------------ 退化：含缩放矩阵字节不变
TEST(c3_6_degenerate_keeps_scaled_matrix) {
    Harness h;
    build_model(h, mat_identity(), mat_identity());
    h.f.ctl[0].scale = {2.0f, 0.5f, 4.0f};
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    const uint32_t idx1 = x.idx(0, 1);

    // (1) p_D == p_U：节点 1 的 D = 终端，U = 链 0 节点 0
    set_positions(x, V3{1, 2, 3}, V3{10, 20, 30}, V3{1, 1, 1}, V3{2, 2, 2}, V3{5, 5, 5}, V3{0, 0, 0}, V3{0, 0, 2},
                  V3{1, 2, 3});
    fill_sentinels(x);
    M4 before = x.S.mat_s[idx1];
    miyura::orient_refs_f2(x);
    CHECK(same_bytes(x.S.mat_s[idx1], before));

    // (2) 0 < |a|² <= eps_geom：|a| = 5e-4，q_a = 2.5e-7
    set_positions(x, V3{0, 0, 0}, V3{10, 20, 30}, V3{1, 1, 1}, V3{2, 2, 2}, V3{5, 5, 5}, V3{0, 0, 0}, V3{0, 0, 2},
                  V3{5e-4f, 0, 0});
    fill_sentinels(x);
    before = x.S.mat_s[idx1];
    miyura::orient_refs_f2(x);
    CHECK(same_bytes(x.S.mat_s[idx1], before));

    // (3) p_R − p_L 与 â 平行（外积 b 为零）
    set_positions(x, V3{0, 0, 0}, V3{10, 20, 30}, V3{1, 1, 1}, V3{2, 2, 2}, V3{5, 5, 5}, V3{0, 0, 0}, V3{3, 0, 0},
                  V3{4, 0, 0});
    fill_sentinels(x);
    before = x.S.mat_s[idx1];
    miyura::orient_refs_f2(x);
    CHECK(same_bytes(x.S.mat_s[idx1], before));
    // 同一遍中非退化的节点 2 仍被写出：节点 2 的 U = 链1节点0，D = 链1节点2，L = 链0节点1，R = 链0节点3
    // a = (3,0,0)... 本例 p_D − p_U = (3,0,0)−(5,5,5) 非零；v = (2,2,2)−(0,0,0)，不平行 → 写出
    CHECK(!same_bytes(x.S.mat_s[x.idx(0, 2)], sentinel(102.0f)));
    // 无缩放矩阵不被改写
    CHECK(same_bytes(x.S.mat_u[x.idx(0, 1)], trans4(10, 20, 30)));
}

// ------------------------------------------------------------------ 未启用节点不被改写
TEST(c3_6_disabled_nodes_untouched) {
    Harness h;
    build_model(h, mat_identity(), mat_identity());
    CHECK(h.build());
    miyura::Ctx x = h.ctx();
    set_positions(x, V3{0.1f, 1.0f, 0.2f}, V3{0.3f, 0.5f, -0.1f}, V3{0.0f, 0.0f, 0.0f}, V3{0.2f, -0.4f, 0.3f},
                  V3{1.0f, 1.0f, 1.0f}, V3{0.5f, 0.2f, 0.9f}, V3{-0.6f, 0.4f, 0.1f}, V3{0.7f, -1.2f, 0.4f});
    fill_sentinels(x);
    miyura::orient_refs_f2(x);
    // 启用的节点 (0,1)、(0,2) 被写出；其余全部节点（含根与链 1）字节不变
    for (uint32_t k = 0; k < x.m.total_nodes; ++k) {
        const bool enabled = (k == x.idx(0, 1)) || (k == x.idx(0, 2));
        CHECK(same_bytes(x.S.mat_s[k], sentinel(100.0f + static_cast<float>(k))) != enabled);
    }
}

// ------------------------------------------------------------------ 集成：经公开 ABI 的单步
TEST(m3_orient_integration_step) {
    Model m = hanging_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    enable_orient(m.nodes[0][1], ref(0, 2), ref(0, 0), ref(0, 3), ref(0, 0), ref(1, 0), mat_identity());
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK(miyura_create(&m.cfg, &inst) == MIYURA_OK);
    if (!inst) return;
    Frame f = make_frame(m, 1, 1.0f);
    f.parents[1] = mat_translate(0.3f, 0.0f, 0.0f);
    f.finalize();
    Output o(7, 0);
    MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
    CHECK(st == MIYURA_OK);
    if (st == MIYURA_OK) {
        // 链 0 节点 2 位于扁平下标 2
        const MiyuraMat4x4& ms = o.ms[2];
        const MiyuraMat4x4& mu = o.mu[2];
        M4 g;
        std::memcpy(g.m, ms.m, sizeof g.m);
        CHECK(std::fabs(det3(g) - 1.0f) <= 1e-4f);
        CHECK_BITS(ms.m[3], mu.m[3]);
        CHECK_BITS(ms.m[7], mu.m[7]);
        CHECK_BITS(ms.m[11], mu.m[11]);
        CHECK_BITS(ms.m[12], PZ);
        CHECK_BITS(ms.m[15], 1.0f);
    }
    miyura_destroy(inst);
}

// ------------------------------------------------------------------（D4）：底行同样按算式求值
// M_ref 底行为 (-0.0f, 0, 0, 1)，列 0 为 (-1, -1, -1, -0.0f)：底行元素 m_{3,0} = (((0·(-1) + 0·(-1)) + 0·(-1)) + 1·(-0.0f))
// 逐项为 -0.0f，和为 -0.0f（直接赋值 +0.0f 的旧做法与此不同）；其余底行元素为 +0.0f、末元素 1.0f。
TEST(c3_6_bottom_row_evaluated_by_formula_negative_zero) {
    MiyuraMat4x4 R = mat_identity();
    R.m[0] = -1.0f;
    R.m[4] = -1.0f;
    R.m[8] = -1.0f;
    R.m[12] = -0.0f;
    Harness h;
    build_model(h, R, mat_identity());
    CHECK(h.build());
    if (!h.inst) return;
    miyura::Ctx x = h.ctx();
    set_positions(x, V3{0.1f, 1.0f, 0.2f}, V3{0.3f, 0.5f, -0.1f}, V3{0.0f, 0.0f, 0.0f}, V3{0.2f, -0.4f, 0.3f},
                  V3{1.0f, 1.0f, 1.0f}, V3{0.5f, 0.2f, 0.9f}, V3{-0.6f, 0.4f, 0.1f}, V3{0.7f, -1.2f, 0.4f});
    fill_sentinels(x);
    miyura::orient_refs_f2(x);
    const M4& o = x.S.mat_s[x.idx(0, 1)];
    CHECK_EQ(tfw::fbits(o.m[12]), 0x80000000u);
    CHECK_EQ(tfw::fbits(o.m[13]), 0u);
    CHECK_EQ(tfw::fbits(o.m[14]), 0u);
    CHECK_BITS(o.m[15], 1.0f);
}

TFW_MAIN()
