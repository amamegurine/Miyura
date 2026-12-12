// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M3：分阶段群组管线（阶段 A/B/B′/C/D 调用/E/F.1）。全部经公开 C ABI（仅少数用例读 in_group 作内部旁证）。
// 依据：规格。
// 备注（D1 之后）：状态块创建后 pending_advance 激活、M_prev 为单位阵、动态节点摩擦为 1.0f。
//   每个序列第 1 帧用 reset_mode == 2 安放姿态；碰撞体从第 2 帧起才放到位。
// 本文件不依赖线段碰撞（segment.cpp）与朝向参考（orient.cpp）的效果：collision_mode != 0 仅用于触发群组总标志。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <set>
#include <string>
#include <vector>

#include "core/myr_ext.h"
#include "core/myr_instance.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

const uint32_t NONE = MIYURA_BONE_ID_NONE;

struct Snap {
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu;
    std::vector<uint8_t> bytes;
};

bool finite_snap(const Snap& s) {
    for (auto& p : s.pos)
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    for (auto& m : s.mu)
        for (float f : m.m)
            if (!std::isfinite(f)) return false;
    return true;
}

MiyuraStaticCollider sphere(uint32_t bone, float r) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = bone;
    c.bone_id_b = NONE;
    c.radius = r;
    return c;
}

// 追加一条依附链 up 的第 node 个节点的子链
uint32_t add_child(Model& m, uint32_t up, uint32_t node, uint32_t N, float L) {
    uint32_t c = m.add_chain(N, L);
    m.chains[c].has_external_parent = 0;
    m.chains[c].parent_ref.chain_index = up;
    m.chains[c].parent_ref.node_index = node;
    m.chains[c].parent_ref.is_terminal = 0;
    m.finalize();
    return c;
}

uint32_t flat_of(const Model& m, uint32_t c) {
    uint32_t t = 0;
    for (uint32_t k = 0; k < c; ++k) t += m.chains[k].node_count;
    return t;
}

std::vector<MiyuraResetPose> poses_dir(uint32_t N, float L, float dx, float dy) {
    std::vector<MiyuraResetPose> p;
    for (uint32_t k = 1; k < N; ++k)
        p.push_back(MiyuraResetPose{{dx * L * static_cast<float>(k), dy * L * static_cast<float>(k), 0.0f}, {0, 0, 0}});
    return p;
}

using Edit = std::function<void(Frame&, int)>;

struct Sim {
    Model m;
    MiyuraInstance* inst = nullptr;
    int n = 0;
    std::vector<MiyuraMat4x4> parents0;                // 外部父变换（按外部链序）
    std::vector<std::vector<MiyuraResetPose>> poses0;  // 第 1 帧各链带列表重置姿态

    Sim(const Model& model, const std::vector<MiyuraMat4x4>& par, const std::vector<std::vector<MiyuraResetPose>>& poses,
        MiyuraStatus* create_status = nullptr)
        : m(model), parents0(par), poses0(poses) {
        m.finalize();
        MiyuraStatus st = miyura_create(&m.cfg, &inst);
        if (create_status) *create_status = st;
        else CHECK_EQ(st, MIYURA_OK);
        if (st != MIYURA_OK) inst = nullptr;
    }
    ~Sim() {
        if (inst) miyura_destroy(inst);
    }
    Sim(const Sim&) = delete;
    Sim& operator=(const Sim&) = delete;

    static void set_bone(Frame& f, uint32_t id, const MiyuraMat4x4& t) {
        for (auto& b : f.bones)
            if (b.bone_id == id) b.transform = t;
    }

    Snap step(const Edit& edit, float dt = 1.0f, MiyuraStatus* status = nullptr) {
        ++n;
        Frame f = make_frame(m, static_cast<uint64_t>(n), dt);
        for (size_t k = 0; k < f.parents.size() && k < parents0.size(); ++k) f.parents[k] = parents0[k];
        std::set<uint32_t> ids;
        for (auto* v : {&m.prim, &m.sec})
            for (auto& cv : *v)
                for (auto& c : cv) {
                    if (c.bone_id_a != NONE) ids.insert(c.bone_id_a);
                    if (c.bone_id_b != NONE) ids.insert(c.bone_id_b);
                }
        for (uint32_t id : ids) f.bones.push_back(MiyuraBoneTransform{id, mat_translate(100.0f, 100.0f, 100.0f)});
        if (n == 1) {
            for (size_t c = 0; c < m.chains.size(); ++c) {
                f.ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                f.poses[c] = poses0[c];
            }
        }
        if (edit) edit(f, n);
        f.finalize();
        Output o(total_nodes(m), total_terminals(m));
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        if (status) *status = st;
        else CHECK_EQ(st, MIYURA_OK);
        if (st != MIYURA_OK) --n;
        Snap s;
        s.pos = o.pos;
        s.mu = o.mu;
        s.bytes = o.bytes();
        return s;
    }
};

// 外部父变换：k 个并排（x = dx * i）
std::vector<MiyuraMat4x4> par_row(uint32_t k, float dx = 1.0f) {
    std::vector<MiyuraMat4x4> v;
    for (uint32_t i = 0; i < k; ++i) v.push_back(mat_translate(dx * static_cast<float>(i), 1.0f, 0.0f));
    return v;
}

bool same3(const MiyuraVec3& a, const MiyuraVec3& b) {
    return tfw::fbits(a.x) == tfw::fbits(b.x) && tfw::fbits(a.y) == tfw::fbits(b.y) && tfw::fbits(a.z) == tfw::fbits(b.z);
}
float dist3(const MiyuraVec3& a, const MiyuraVec3& b) {
    double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    return static_cast<float>(std::sqrt(dx * dx + dy * dy + dz * dz));
}

}  // namespace

// ------------------------------------------------------------------ 阶段 B′
// 三条外部链全部 compute_mode = 2（显式子集进群组管线）。链 1 first_pass_priority = 0 时走 B′。
// D1：创建后 pending_advance 即激活，所以 first_pass = 0 的链从第 1 帧起就由 B′ 推进；
// 三条外部链互相独立，B / B′ 的先后只改变“逐链 K1 调用的次序”，不改变任何链的位置（原先“首遍 0 与 1 结果不同”的差异
// 全部来自 1.0 创建态 pending_advance = 0 的首帧，D1 之后不再成立）。
// 因此本用例核验三件事：(1) 各帧位置与 first_pass 取值无关，且链 1 在每一帧（含第 1 帧）都被推进；
// (2) 用调用序列夹具观测：链 1 first_pass = 1 时每帧 K1 次序为 0 1 2，first_pass = 0 时为 0 2 1（B 之后 B′）；
// (3) 链 1 在 6 帧中恰被调用 6 次（B′ 每帧恰推进一次）。
TEST(m3_c2_2_stage_b_prime) {
    std::vector<uint32_t> blk{4u};  // 记录夹具 0x80000021 的参数块：仅 struct_size
    MiyuraExtensionSelection sel{};
    sel.struct_size = sizeof sel;
    sel.extension_id = 0x80000021u;
    sel.version = 1;
    sel.params_bytes = 4;
    sel.params = blk.data();
    auto build = [&sel](uint8_t fp1) {
        Model m;
        for (int c = 0; c < 3; ++c) {
            m.add_chain(4, 0.1f);
            m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        }
        m.chains[1].first_pass_priority = fp1;
        m.cfg.extension_count = 1;
        m.cfg.extensions = &sel;
        m.finalize();
        return m;
    };
    std::vector<std::vector<MiyuraResetPose>> poses(3, poses_dir(4, 0.1f, 1.0f, 0.0f));  // 水平伸出，会摆动
    Sim A(build(1), par_row(3), poses), B(build(0), par_row(3), poses);
    CHECK(A.inst && B.inst);
    if (!A.inst || !B.inst) return;
    std::vector<miyura::ext::ExtTraceEvent> evA(4096), evB(4096);
    std::vector<float> poolA(4096), poolB(4096);
    miyura::ext::ExtTrace trA{evA.data(), 4096, 0, poolA.data(), 4096, 0, 0}, trB{evB.data(), 4096, 0, poolB.data(), 4096, 0, 0};
    A.inst->test_ext_trace = &trA;
    B.inst->test_ext_trace = &trB;
    auto k1_order = [](const miyura::ext::ExtTrace& t) {
        std::string r;
        for (uint32_t i = 0; i < t.event_count; ++i)
            if (t.events[i].point == miyura::ext::PT_K1) r += std::to_string(t.events[i].chain);
        return r;
    };
    const uint32_t f0 = flat_of(A.m, 0), f1 = flat_of(A.m, 1), f2 = flat_of(A.m, 2);
    Snap sb_prev;
    uint32_t chain1_calls = 0;
    for (int fr = 1; fr <= 6; ++fr) {
        trA.event_count = trA.pool_count = 0;
        trB.event_count = trB.pool_count = 0;
        Snap a = A.step(nullptr), b = B.step(nullptr);
        CHECK(finite_snap(a));
        CHECK(finite_snap(b));
        // 三条外部链互相独立：全部位置与 first_pass 取值无关，逐位相同
        for (uint32_t i = 0; i < 4; ++i) {
            CHECK(same3(a.pos[f0 + i], b.pos[f0 + i]));
            CHECK(same3(a.pos[f1 + i], b.pos[f1 + i]));
            CHECK(same3(a.pos[f2 + i], b.pos[f2 + i]));
        }
        CHECK(k1_order(trA) == "012");
        CHECK(k1_order(trB) == "021");  // 链 0、2 在 B；链 1 在 B′，第 1 帧起即如此
        for (uint32_t i = 0; i < trB.event_count; ++i)
            if (trB.events[i].point == miyura::ext::PT_K1 && trB.events[i].chain == 1) ++chain1_calls;
        if (fr >= 2) {
            bool moved = false;
            for (uint32_t i = 1; i < 4; ++i)
                if (!same3(b.pos[f1 + i], sb_prev.pos[f1 + i])) moved = true;
            CHECK(moved);  // 链 1 逐帧由 B′ 推进（若 B′ 未执行它将静止）
        }
        sb_prev = b;
    }
    CHECK_EQ(chain1_calls, 6u);
    A.inst->test_ext_trace = nullptr;
    B.inst->test_ext_trace = nullptr;
}

// ------------------------------------------------------------------ 自动推导、目标链与父子零脱节
TEST(m3_c2_8a_explicit_subset) {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.1f);
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses(2, poses_dir(4, 0.1f, 0.0f, -1.0f));
    Sim s(m, par_row(2), poses);
    CHECK(s.inst != nullptr);
    if (!s.inst) return;
    CHECK(!s.inst->model.group_mode_enabled);
    CHECK(s.inst->model.chains[0].in_group == 1);
    CHECK(s.inst->model.chains[1].in_group == 0);
    for (int i = 0; i < 5; ++i) CHECK(finite_snap(s.step(nullptr)));
}

TEST(m3_c2_8b_target_push) {
    for (uint8_t mode : {MIYURA_COMPUTE_MODE_AUTO, MIYURA_COMPUTE_MODE_GROUP_PREFERRED}) {
        auto build = [mode](int32_t tgt) {
            Model m;
            m.add_chain(2, 0.1f);
            m.add_chain(2, 0.1f);
            for (int c = 0; c < 2; ++c) {
                m.chains[c].compute_mode = mode;
                m.nodes[c][0].collision_radius = 0.05f;
            }
            m.chains[1].target_chain_index = tgt;
            m.finalize();
            return m;
        };
        // 链 0 在 x = 0 悬垂（节点 1 于 (0, 0.9, 0)）；链 1 根在 (0.1, 0.95, 0)，节点 1 在 (0, 0.95, 0)，
        // 与链 0 节点 1 相距 0.05，落入合成半径 0.1 球内
        std::vector<MiyuraMat4x4> par = {mat_translate(0, 1, 0), mat_translate(0.1f, 0.95f, 0)};
        std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(2, 0.1f, 0.0f, -1.0f),
                                                           {MiyuraResetPose{{-0.1f, 0.0f, 0.0f}, {0, 0, 0}}}};
        Sim with(build(0), par, poses), without(build(-1), par, poses);
        CHECK(with.inst && without.inst);
        if (!with.inst || !without.inst) return;
        CHECK(with.inst->model.group_mode_enabled);  // 目标链触发群组总标志
        CHECK(with.inst->model.chains[0].in_group == 1 && with.inst->model.chains[1].in_group == 1);
        Snap a = with.step(nullptr), b = without.step(nullptr);
        CHECK(finite_snap(a) && finite_snap(b));
        const float R = 0.05f + 0.05f;
        float dw = dist3(a.pos[3], a.pos[1]);  // 链 1 节点 1（扁平下标 3）到链 0 节点 1
        float dn = dist3(b.pos[3], b.pos[1]);
        CHECK(dn < R - 0.01f);  // 无目标链：留在球内（对照）
        CHECK(dw > R - 1e-4f);  // 有目标链：被推出合成半径球外
        CHECK(dw < R + 1e-3f);  // 且恰在球面（单次推斥）
    }
}

// 前半：同时命中目标链两个球时只施加末次命中（下标较大者）的推斥
TEST(m3_c3_3_last_hit_only) {
    Model m;
    m.add_chain(3, 0.1f);
    m.add_chain(2, 0.1f);
    for (int c = 0; c < 2; ++c) {
        m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        for (auto& nd : m.nodes[c]) nd.collision_radius = 0.05f;
    }
    m.chains[1].target_chain_index = 0;
    m.finalize();
    // 链 0 节点 1 (0,0.9,0)、节点 2 (0,0.8,0)；链 1 节点放在 (0, 0.85, 0.03)：与两球距离都小于 0.1
    std::vector<MiyuraMat4x4> par = {mat_translate(0, 1, 0), mat_translate(0.1f, 0.85f, 0.03f)};
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(3, 0.1f, 0.0f, -1.0f),
                                                       {MiyuraResetPose{{-0.1f, 0.0f, 0.0f}, {0, 0, 0}}}};
    Sim s(m, par, poses);
    if (!s.inst) return;
    Snap a = s.step(nullptr);
    CHECK(finite_snap(a));
    // 链 0 扁平 0..2，链 1 扁平 3..4；链 1 节点 1 = 下标 4
    const float R = 0.1f;
    float d2 = dist3(a.pos[4], a.pos[2]);  // 与末次命中球（链 0 节点 2）：恰在球面
    float d1 = dist3(a.pos[4], a.pos[1]);  // 与首个球（链 0 节点 1）：未被单独推出，仍在球内
    CHECK(std::fabs(d2 - R) < 1e-3f);
    CHECK(d1 < R - 0.01f);
}

TEST(m3_c2_8c_child_root_glue) {
    Model m;
    m.add_chain(4, 0.1f);
    uint32_t c1 = add_child(m, 0, 3, 4, 0.1f);
    for (int c = 0; c < 2; ++c) m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(4, 0.1f, 0.0f, -1.0f), poses_dir(4, 0.1f, 1.0f, 0.0f)};
    Sim s(m, par_row(1), poses);
    if (!s.inst) return;
    CHECK(s.inst->model.chains[0].in_group == 1 && s.inst->model.chains[c1].in_group == 1);
    for (int fr = 1; fr <= 8; ++fr) {
        Snap a = s.step([](Frame& f, int n) { f.parents[0] = mat_translate(0.01f * static_cast<float>(n), 1.0f, 0.0f); });
        CHECK(finite_snap(a));
        const MiyuraMat4x4& tip = a.mu[3];  // 链 0 末节点无缩放矩阵
        MiyuraVec3 p0 = a.pos[4];           // 子链根 p0
        CHECK_BITS(p0.x, tip.m[3]);
        CHECK_BITS(p0.y, tip.m[7]);
        CHECK_BITS(p0.z, tip.m[11]);
    }
}

// ------------------------------------------------------------------ 前半：群组为真时单链子链读到链 0 本帧末端
TEST(m3_c2_11_single_child_of_group) {
    Model m;
    m.add_chain(4, 0.1f);                       // 链 0：群组
    uint32_t c1 = add_child(m, 0, 3, 4, 0.1f);  // 链 1：compute_mode = 1 单链，依附链 0 末节点
    uint32_t c2 = m.add_chain(3, 0.1f);         // 链 2：有目标链，使 group_mode_enabled = true
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;  // 默认链为 compute_mode = 1，须显式改为 0
    m.chains[c1].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    m.chains[c2].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[c2].target_chain_index = 0;
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(4, 0.1f, 0.0f, -1.0f), poses_dir(4, 0.1f, 1.0f, 0.0f),
                                                       poses_dir(3, 0.1f, 0.0f, -1.0f)};
    Sim s(m, par_row(2, 1.0f), poses);
    if (!s.inst) return;
    CHECK(s.inst->model.group_mode_enabled);
    CHECK(s.inst->model.chains[0].in_group == 1);
    CHECK(s.inst->model.chains[c1].in_group == 0);
    for (int fr = 1; fr <= 8; ++fr) {
        Snap a = s.step([](Frame& f, int n) { f.parents[0] = mat_translate(0.01f * static_cast<float>(n), 1.0f, 0.0f); });
        CHECK(finite_snap(a));
        const MiyuraMat4x4& tip = a.mu[3];
        MiyuraVec3 p0 = a.pos[4];
        CHECK_BITS(p0.x, tip.m[3]);
        CHECK_BITS(p0.y, tip.m[7]);
        CHECK_BITS(p0.z, tip.m[11]);
    }
}

// ------------------------------------------------------------------ 同伴碰撞所用碰撞层归属
// 链 0 节点 2 持有同伴 (1, 2)。球放在链 0 或链 1 的主缓存；链 1 的 skip_static_collision 屏蔽其自身遍历，
// 使“谁推动了链 1 节点 2”可观察。球心相对链 1 节点 2 偏 +x 0.01，避免重合点无命中。
namespace {
struct CompResult {
    float dist;  // 链 1 节点 2 到球心距离
    float R;
};
CompResult comp_case(bool sphere_in_chain0, uint8_t skip0, uint8_t skip1) {
    Model m;
    m.add_chain(3, 0.1f);
    m.add_chain(3, 0.1f);
    m.chains[0].compute_mode = m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;  // 被同伴引用的链不得为 1
    m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});  // 链 0 节点 2（comps 下标 = 节点号 - 1）
    const float rs = 0.1f;
    (sphere_in_chain0 ? m.prim[0] : m.prim[1]).push_back(sphere(7, rs));
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses(2, poses_dir(3, 0.1f, 0.0f, -1.0f));
    Sim s(m, par_row(2, 0.3f), poses);
    CompResult r{0.0f, 0.02f + rs};
    if (!s.inst) return r;
    Snap a;
    for (int fr = 1; fr <= 2; ++fr) {
        a = s.step([&](Frame& f, int n) {
            if (n >= 2) {
                Sim::set_bone(f, 7, mat_translate(0.31f, 0.8f, 0.0f));  // 链 1 节点 2 悬垂位置 (0.3, 0.8, 0) 附近
                f.ctl[0].skip_static_collision = skip0;
                f.ctl[1].skip_static_collision = skip1;
            }
        });
        CHECK(finite_snap(a));
    }
    MiyuraVec3 c{0.31f, 0.8f, 0.0f};
    r.dist = dist3(a.pos[3 + 2], c);
    return r;
}
}  // namespace

TEST(m3_c3_7_companion_layer_ownership) {
    // (1) 球在链 0 主缓存；链 1 自身遍历被屏蔽；链 0 的同伴遍历用链 0 缓存推动链 1 节点 2
    CompResult r1 = comp_case(true, 0, 1);
    CHECK(r1.dist > r1.R - 1e-3f);
    // (2) 同上，但链 0 自己 skip_static_collision = 1：同伴遍历取当前链（链 0）的开关，不推动
    CompResult r2 = comp_case(true, 1, 1);
    CHECK(r2.dist < r2.R - 0.03f);
    // (3) 球移到链 1 主缓存、链 0 缓存为空：链 0 的同伴遍历不再推动；链 1 自身遍历被屏蔽 -> 不被推动
    CompResult r3 = comp_case(false, 0, 1);
    CHECK(r3.dist < r3.R - 0.03f);
    // (4) 球在链 1 主缓存且链 1 自身遍历启用：仅由链 1 自身遍历推动
    CompResult r4 = comp_case(false, 0, 0);
    CHECK(r4.dist > r4.R - 1e-3f);
}

// ------------------------------------------------------------------ 后半：分阶段链不得依附单链链
TEST(m3_c1_11_group_child_of_single_rejected) {
    auto build = [](uint8_t mode0, uint8_t mode1) {
        Model m;
        m.add_chain(4, 0.1f);
        add_child(m, 0, 3, 4, 0.1f);
        uint32_t c2 = m.add_chain(4, 0.1f);
        m.chains[c2].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        m.chains[c2].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;  // 使群组总标志为真
        m.chains[0].compute_mode = mode0;
        m.chains[1].compute_mode = mode1;
        m.finalize();
        return m;
    };
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(4, 0.1f, 0.0f, -1.0f), poses_dir(4, 0.1f, 1.0f, 0.0f),
                                                       poses_dir(4, 0.1f, 0.0f, -1.0f)};
    MiyuraStatus st = MIYURA_OK;
    {
        Sim bad(build(MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY, MIYURA_COMPUTE_MODE_GROUP_PREFERRED), par_row(2), poses, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_TOPOLOGY_REF);
        CHECK(bad.inst == nullptr);
    }
    {
        Sim good(build(MIYURA_COMPUTE_MODE_GROUP_PREFERRED, MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY), par_row(2), poses, &st);
        CHECK_EQ(st, MIYURA_OK);
        if (good.inst)
            for (int i = 0; i < 4; ++i) CHECK(finite_snap(good.step(nullptr)));
    }
}

// ------------------------------------------------------------------ 前半：dt = +0 帧只对子链置重置
TEST(m3_c2_9_zero_dt_child_reset) {
    Model m;
    m.add_chain(4, 0.1f);
    add_child(m, 0, 3, 4, 0.1f);
    for (int c = 0; c < 2; ++c) m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(4, 0.1f, 0.0f, -1.0f), poses_dir(4, 0.1f, 1.0f, 0.0f)};
    Sim s(m, par_row(1), poses);
    if (!s.inst) return;
    s.step(nullptr);
    Snap prev = s.step(nullptr);
    MiyuraStatus st = MIYURA_OK;
    Snap z = s.step([](Frame& f, int) { f.ctl[1].reset_mode = MIYURA_RESET_SAVED_POSE; }, 0.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(finite_snap(z));
    // 链 0 跳过阶段 E：节点位置不变；子链阶段 E 入口读到的 M_parent 即链 0 状态块当前矩阵
    for (uint32_t i = 0; i < 4; ++i) CHECK(same3(z.pos[i], prev.pos[i]));
    CHECK_BITS(z.pos[4].x, z.mu[3].m[3]);
    CHECK_BITS(z.pos[4].y, z.mu[3].m[7]);
    CHECK_BITS(z.pos[4].z, z.mu[3].m[11]);
}

// ------------------------------------------------------------------ 确定性与显式子集
namespace {
std::vector<uint8_t> run_group_model(int frames) {
    Model m;
    m.add_chain(5, 0.1f);                // 0：外部链
    add_child(m, 0, 4, 4, 0.1f);         // 1：依附链 0 末节点
    uint32_t c2 = m.add_chain(4, 0.1f);  // 2：目标链 0，同伴 (1, 2)，线段碰撞（仅触发群组标志）
    for (auto& ch : m.chains) ch.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[c2].target_chain_index = 0;
    m.chains[c2].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;
    m.comps[c2][1].push_back(MiyuraCompanionRef{1, 2});
    m.chains[0].first_pass_priority = 0;
    m.prim[c2].push_back(sphere(7, 0.08f));
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(5, 0.1f, 0.0f, -1.0f), poses_dir(4, 0.1f, 1.0f, 0.0f),
                                                       poses_dir(4, 0.1f, 0.0f, -1.0f)};
    Sim s(m, par_row(2, 0.15f), poses);
    std::vector<uint8_t> out;
    if (!s.inst) return out;
    for (int fr = 1; fr <= frames; ++fr) {
        Snap a = s.step([](Frame& f, int n) {
            float t = static_cast<float>(n);
            f.parents[0] = mat_translate(0.02f * std::sin(0.3f * t), 1.0f, 0.0f);
            f.parents[1] = mat_translate(0.15f, 1.0f + 0.01f * std::cos(0.2f * t), 0.0f);
            if (n >= 2) Sim::set_bone(f, 7, mat_translate(0.1f, 0.75f + 0.05f * std::sin(0.5f * t), 0.0f));
            f.ctl[0].has_wind_override = 1;
            f.ctl[0].wind_override = {0.0005f * std::sin(t), 0.0f, 0.0003f};
        });
        CHECK(finite_snap(a));
        out.insert(out.end(), a.bytes.begin(), a.bytes.end());
    }
    return out;
}
}  // namespace

TEST(m3_group_determinism_60_frames) {
    long where = 0;
    bool same = tfw::run_twice_identical([] { return run_group_model(60); }, &where);
    CHECK(same);
    CHECK(!run_group_model(3).empty());
}

TEST(m3_single_chain_as_explicit_group_subset) {
    auto run = [](uint8_t mode) {
        Model m = hanging_chain(5, 0.1f);
        m.chains[0].compute_mode = mode;
        m.finalize();
        Sim s(m, par_row(1), {poses_dir(5, 0.1f, 1.0f, 0.0f)});
        std::vector<Snap> v;
        if (!s.inst) return v;
        for (int fr = 1; fr <= 40; ++fr) {
            Snap a = s.step([](Frame& f, int n) { f.parents[0] = mat_translate(0.01f * static_cast<float>(n % 7), 1.0f, 0.0f); });
            CHECK(finite_snap(a));
            v.push_back(a);
        }
        return v;
    };
    auto single = run(MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY);
    auto grp = run(MIYURA_COMPUTE_MODE_GROUP_PREFERRED);
    CHECK(single.size() == 40 && grp.size() == 40);  // 两条管线的结果允许不同，只要求有限
}

TFW_MAIN()
