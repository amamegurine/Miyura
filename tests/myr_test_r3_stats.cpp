// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧统计。覆盖（仅做轻量并发冲突检查）。
// 几何构造方法（预期值手算依据）：链为“悬垂”链（骨轴向下，节点沿 -Y，每段 0.1，节点半径 0.02）。
// 先对同一模型（静态碰撞体放在远处）做一次对照运行，读出第 k 个节点的输出位置 P；再把碰撞体的球心放在 P 附近
// （偏移 0.005 以避开球心退化），在第二个实例上用同样的预热 + 单步，碰撞体就恰好覆盖目标节点。
// 预热时碰撞骨骼平移到远处（1000），使预热不受碰撞体影响（预热本来也不计数）。
#include <cstdint>
#include <cstring>
#include <thread>
#include <atomic>
#include <vector>

#include "core/myr_stats.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

MiyuraStaticCollider ssphere(float r, MiyuraVec3 a) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = 1;
    c.bone_id_b = MIYURA_BONE_ID_NONE;
    c.radius = r;
    c.point_a = a;
    return c;
}
MiyuraStaticCollider sbox(MiyuraVec3 lo, MiyuraVec3 hi) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_BOX;
    c.bone_id_a = 1;
    c.bone_id_b = MIYURA_BONE_ID_NONE;
    c.radius = 0.0f;
    c.point_a = lo;
    c.point_b = hi;
    return c;
}
MiyuraDynamicCollider dsphere(float r, MiyuraVec3 a) {
    MiyuraDynamicCollider d{};
    d.type = MIYURA_COLLIDER_SPHERE;
    d.radius = r;
    d.friction = 0.5f;
    d.point_a = a;
    return d;
}
MiyuraBoneTransform bone(float tx) {
    MiyuraBoneTransform b{};
    b.bone_id = 1;
    b.transform = mat_translate(tx, 0, 0);
    return b;
}

MiyuraWarmupInput warm_of(const Frame& f) {
    MiyuraWarmupInput w{};
    w.struct_size = sizeof w;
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
MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof a;
    a.pause = f.in.pause;
    a.skip = f.in.skip;
    a.role_wind = f.in.role_wind;
    a.external_parent_count = f.in.external_parent_count;
    a.chain_count = f.in.chain_count;
    a.collision_bone_count = f.in.collision_bone_count;
    a.dynamic_collider_count = f.in.dynamic_collider_count;
    a.external_parent_transforms = f.in.external_parent_transforms;
    a.chains = f.in.chains;
    a.collision_bones = f.in.collision_bones;
    a.dynamic_colliders = f.in.dynamic_colliders;
    return a;
}

MiyuraFrameStats rd(const MiyuraInstance* i, int32_t chain) {
    MiyuraFrameStats s;
    std::memset(&s, 0xEE, sizeof s);
    s.struct_size = sizeof s;
    CHECK_EQ(miyura_read_frame_stats(i, chain, &s), MIYURA_OK);
    return s;
}
bool same(const MiyuraFrameStats& a, const MiyuraFrameStats& b) { return std::memcmp(&a, &b, sizeof a) == 0; }

// 九项计数向量
struct C9 {
    uint32_t v[9];
};
C9 c9(const MiyuraFrameStats& s) {
    return C9{{s.point_hits_dynamic, s.point_hits_primary, s.point_hits_secondary, s.segment_hits_primary,
               s.segment_hits_secondary, s.target_repel_nodes, s.ground_projection_hits, s.hinge_clamps,
               s.speed_cap_hits}};
}
bool all_zero(const MiyuraFrameStats& s) {
    C9 c = c9(s);
    for (uint32_t x : c.v)
        if (x) return false;
    return s.saturation_mask == 0 && s.reserved0 == 0 && s.reserved1 == 0;
}

// 模型生成器：参数 = 球心（世界坐标，也是碰撞骨骼局部点，骨骼变换为平移）
struct Scene {
    Model m;
    MiyuraInstance* inst = nullptr;
    ~Scene() { if (inst) miyura_destroy(inst); }
};

MiyuraStatus create(Model& m, MiyuraInstance** p) {
    m.finalize();
    return miyura_create(&m.cfg, p);
}

bool has_static(const Model& m) {
    for (size_t c = 0; c < m.chains.size(); ++c)
        if (!m.prim[c].empty() || !m.sec[c].empty()) return true;
    return false;
}

// 为链 0 配置动态碰撞体切片（offset 0，count = n）
void give_dyn(Frame& f, const std::vector<MiyuraDynamicCollider>& d) {
    f.dyn = d;
    f.ctl[0].dynamic_collider_offset = 0;
    f.ctl[0].dynamic_collider_count = static_cast<uint32_t>(d.size());
}

// 预热（碰撞骨骼在远处）后返回实例
MiyuraInstance* make_warm(Model& m, uint32_t rounds = 60) {
    MiyuraInstance* p = nullptr;
    CHECK_EQ(create(m, &p), MIYURA_OK);
    if (!p) return nullptr;
    Frame f = make_frame(m, 1, 1.0f);
    if (has_static(m)) f.bones.assign(1, bone(1000.0f));
    f.finalize();
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(p, &w, rounds, nullptr), MIYURA_OK);
    return p;
}

// 对照运行：返回“无碰撞”一步之后第 flat 个节点的输出位置
MiyuraVec3 ref_pos(Model& m, uint32_t flat, uint32_t parent_count_translate = 0, float tx = 0.0f) {
    MiyuraInstance* p = make_warm(m);
    Frame f = make_frame(m, 1, 1.0f);
    if (parent_count_translate && !f.parents.empty()) f.parents[parent_count_translate] = mat_translate(tx, 0, 0);
    if (has_static(m)) f.bones.assign(1, bone(1000.0f));
    f.finalize();
    Output o(total_nodes(m), total_terminals(m));
    CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
    MiyuraVec3 r = o.pos[flat];
    miyura_destroy(p);
    return r;
}

// 单链 N=3 的点碰撞场景：三个同心球（动态 r=0.01、二级 0.02、主 0.03；节点半径 0.02）。
// 节点 2 距球心约 0.005，节点 1 距球心 ≈ 0.1 > 0.05，不会被命中。
// 命中次序：动态 → 二级 → 主。每个球把节点推到其边界（距心 0.03 / 0.04 / 0.05），
// 推出后仍落在后一个更大的球内，因此每类恰命中 1 次。
Model point_model(MiyuraVec3 c, bool group) {
    Model m = hanging_chain(3, 0.1f);
    m.prim[0].push_back(ssphere(0.03f, c));
    m.sec[0].push_back(ssphere(0.02f, c));
    if (group) {
        m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;  // 启用分阶段群组管线
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    }
    m.finalize();
    return m;
}

struct PointResult {
    MiyuraFrameStats s;
    MiyuraStatus st;
};

PointResult point_run(bool group, bool sec_on, bool skip_static, bool pause) {
    Model m0 = point_model(v3(0, 0, 0), group);
    MiyuraVec3 p2 = ref_pos(m0, 2);
    MiyuraVec3 c = v3(p2.x + 0.005f, p2.y, p2.z);
    Model m = point_model(c, group);
    MiyuraInstance* p = make_warm(m);
    Frame f = make_frame(m, 1, 1.0f);
    f.bones.assign(1, bone(0.0f));
    give_dyn(f, {dsphere(0.01f, c)});
    f.ctl[0].enable_secondary_env = sec_on ? 1 : 0;
    f.ctl[0].skip_static_collision = skip_static ? 1 : 0;
    f.in.pause = pause ? 1 : 0;
    f.finalize();
    Output o(total_nodes(m), 0);
    PointResult r{};
    r.st = miyura_step(p, &f.in, &o.out);
    r.s = rd(p, 0);
    miyura_destroy(p);
    return r;
}

}  // namespace

// ============================================================ 点碰撞计数（单链与分阶段两种管线）
TEST(r3_c7a_10_point_hits) {
    for (int group = 0; group < 2; ++group) {
        // 二级开：动态、主、二级各 1
        PointResult a = point_run(group, true, false, false);
        CHECK_EQ(a.st, MIYURA_OK);
        CHECK_EQ(a.s.point_hits_dynamic, 1u);
        CHECK_EQ(a.s.point_hits_primary, 1u);
        CHECK_EQ(a.s.point_hits_secondary, 1u);
        CHECK_EQ(a.s.source, 1u);
        CHECK_EQ(a.s.internal_steps, 1u);
        CHECK_EQ(a.s.completed_steps_at_record, 1u);
        CHECK_EQ(a.s.chain_index, 0);
        if (!group) {  // 单链管线无线段/目标推斥/地面（地面在 -100）
            CHECK_EQ(a.s.segment_hits_primary + a.s.segment_hits_secondary + a.s.target_repel_nodes, 0u);
            CHECK_EQ(a.s.ground_projection_hits, 0u);
        }
        // 二级关：二级为 0，其余不变
        PointResult b = point_run(group, false, false, false);
        CHECK_EQ(b.s.point_hits_dynamic, 1u);
        CHECK_EQ(b.s.point_hits_primary, 1u);
        CHECK_EQ(b.s.point_hits_secondary, 0u);
        // skip_static_collision = 1：二级与主为 0，动态为 1
        PointResult c = point_run(group, true, true, false);
        CHECK_EQ(c.s.point_hits_dynamic, 1u);
        CHECK_EQ(c.s.point_hits_primary, 0u);
        CHECK_EQ(c.s.point_hits_secondary, 0u);
        // pause = 1：全 0（dt_eff = +0，不做碰撞）；记录仍替换为 source 1、internal_steps 1
        PointResult d = point_run(group, true, false, true);
        CHECK_EQ(d.st, MIYURA_OK);
        CHECK(all_zero(d.s));
        CHECK_EQ(d.s.source, 1u);
        CHECK_EQ(d.s.internal_steps, 1u);
    }
    // 预热不计数：warmup 之后记录为 source 3、全零
    {
        Model m0 = point_model(v3(0, 0, 0), false);
        MiyuraInstance* p = make_warm(m0);
        MiyuraFrameStats s = rd(p, -1);
        CHECK_EQ(s.source, 3u);
        CHECK_EQ(s.internal_steps, 0u);
        CHECK(all_zero(s));
        miyura_destroy(p);
    }
}

// ============================================================ 同伴命中归属被推节点所在链
TEST(r3_c7a_11_companion_attribution) {
    auto build = [](MiyuraVec3 c) {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(3, 0.1f);
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});  // 链 0 节点 2 的同伴：链 1 节点 2
        m.prim[0].push_back(ssphere(0.03f, c));             // 仅链 0 的主缓存有球
        m.finalize();
        return m;
    };
    // 链 1 悬挂点在 x = 1.0，链 0 在 x = 0；球心放在链 1 节点 2（扁平下标 3 + 2 = 5）附近。
    // 对照运行的预热与步进都必须用链 1 的真实悬挂点。
    Model m0 = build(v3(0, 0, 0));
    MiyuraInstance* pr = nullptr;
    CHECK_EQ(create(m0, &pr), MIYURA_OK);
    if (!pr) return;
    Frame frw = make_frame(m0, 1, 1.0f);
    frw.parents[1] = mat_translate(1.0f, 0, 0);
    frw.bones.assign(1, bone(1000.0f));
    frw.finalize();
    MiyuraWarmupInput wr = warm_of(frw);
    CHECK_EQ(miyura_warmup(pr, &wr, 60, nullptr), MIYURA_OK);
    Output orf(total_nodes(m0), 0);
    CHECK_EQ(miyura_step(pr, &frw.in, &orf.out), MIYURA_OK);
    MiyuraVec3 P = orf.pos[5];
    miyura_destroy(pr);
    Model m = build(v3(P.x + 0.005f, P.y, P.z));
    // 预热也必须用链 1 的真实悬挂点 x = 1.0
    MiyuraInstance* p = nullptr;
    CHECK_EQ(create(m, &p), MIYURA_OK);
    if (!p) return;
    Frame fw = make_frame(m, 1, 1.0f);
    fw.parents[1] = mat_translate(1.0f, 0, 0);
    fw.bones.assign(1, bone(1000.0f));
    fw.finalize();
    MiyuraWarmupInput w = warm_of(fw);
    CHECK_EQ(miyura_warmup(p, &w, 60, nullptr), MIYURA_OK);
    Frame f = make_frame(m, 1, 1.0f);
    f.parents[1] = mat_translate(1.0f, 0, 0);
    f.bones.assign(1, bone(0.0f));
    f.finalize();
    Output o(total_nodes(m), 0);
    CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
    CHECK_EQ(rd(p, 1).point_hits_primary, 1u);  // 被推节点（链 1 节点 2）所在链
    CHECK_EQ(rd(p, 0).point_hits_primary, 0u);
    CHECK_EQ(rd(p, -1).point_hits_primary, 1u);  // 汇总
    miyura_destroy(p);
}

// ============================================================ 线段碰撞计数
TEST(r3_c7a_12_segment_hits) {
    // 单链 N=3，collision_mode = 2（自节点 1 起，骨段 (0,1) 与 (1,2)）。
    // 球 q1、q2 分别取在对照运行的 p1→p2 的 40% 与 60% 处（半径 0.005，段半径 0.02，R = 0.025）：
    //  球心距骨段 0.01（> 1e-3）< R，命中 2 次；距两端节点约 0.04 > 点碰撞 R = 0.025，故无点碰撞；
    //  距骨段 (0,1) 的端点 p1 约 0.041 > R，不命中该段。盒体（类型 5）位于段中点，不计线段命中（仅类型 1、2、4）。
    auto build = [](MiyuraVec3 q1, MiyuraVec3 q2, MiyuraVec3 mid, bool secondary) {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        auto& L = secondary ? m.sec[0] : m.prim[0];
        L.push_back(ssphere(0.005f, q1));
        L.push_back(ssphere(0.005f, q2));
        L.push_back(sbox(v3(mid.x - 0.01f, mid.y - 0.01f, mid.z - 0.01f), v3(mid.x + 0.01f, mid.y + 0.01f, mid.z + 0.01f)));
        m.finalize();
        return m;
    };
    Model m0 = build(v3(0, 0, 0), v3(0, 0, 0), v3(0, 0, 0), false);
    MiyuraVec3 p1 = ref_pos(m0, 1), p2 = ref_pos(m0, 2);
    // 球心取在骨段上再沿 +X 偏 0.01（球心到骨段最近点的距离须 > 1e-3，见 point_sphere 的 q > EPS_GEOM）
    auto lerp = [&](float t) { return v3(p1.x + t * (p2.x - p1.x) + 0.01f, p1.y + t * (p2.y - p1.y), p1.z + t * (p2.z - p1.z)); };
    for (int secondary = 0; secondary < 2; ++secondary) {
        MiyuraVec3 mid = lerp(0.5f);
        mid.x -= 0.01f;  // 盒体居中于骨段（不计线段命中，也不触碰节点）
        Model m = build(lerp(0.4f), lerp(0.6f), mid, secondary != 0);
        MiyuraInstance* p = make_warm(m);
        Frame f = make_frame(m, 1, 1.0f);
        f.bones.assign(1, bone(0.0f));
        f.ctl[0].enable_secondary_env = secondary ? 1 : 0;
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        MiyuraFrameStats s = rd(p, 0);
        CHECK_EQ(s.segment_hits_primary, secondary ? 0u : 2u);
        CHECK_EQ(s.segment_hits_secondary, secondary ? 2u : 0u);
        CHECK_EQ(s.point_hits_primary + s.point_hits_secondary + s.point_hits_dynamic, 0u);
        miyura_destroy(p);
    }
}

// ============================================================ 目标链推斥节点计数
TEST(r3_c7a_13_target_repel) {
    auto run = [](Model& m, float x1, uint32_t chain1) {
        MiyuraInstance* p = nullptr;
        CHECK_EQ(create(m, &p), MIYURA_OK);
        if (!p) return MiyuraFrameStats{};
        Frame fw = make_frame(m, 1, 1.0f);
        fw.parents[1] = mat_translate(x1, 0, 0);
        fw.bones.clear();
        fw.finalize();
        MiyuraWarmupInput w = warm_of(fw);
        CHECK_EQ(miyura_warmup(p, &w, 60, nullptr), MIYURA_OK);
        Frame f = make_frame(m, 1, 1.0f);
        f.parents[1] = mat_translate(x1, 0, 0);
        // 预热会把重叠的链 1 推到 R 边界之外；步进帧给链 1 的非根节点一个朝链 0 的侧向外力（-X，0.02），
        // 使其重新落入目标球（位移约 0.02 > 边界余量），命中与否不再依赖预热残差
        f.forces[1].assign(m.chains[1].node_count - 1, v3(-0.02f, 0, 0));
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        MiyuraFrameStats r = rd(p, static_cast<int32_t>(chain1));
        CHECK_EQ(rd(p, 0).target_repel_nodes, 0u);  // 链 0 无目标链
        MiyuraFrameStats agg = rd(p, -1);
        CHECK_EQ(agg.target_repel_nodes, r.target_repel_nodes);
        miyura_destroy(p);
        return r;
    };
    // 两节点各落一个目标球：链 1 悬挂点偏 x = 0.03，节点 k 与链 0 同号节点距 0.03 < R = 0.02 + 0.02，
    // 与异号节点距 sqrt(0.03² + 0.1²) > R。计 2。
    {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(3, 0.1f);
        for (int c = 0; c < 2; ++c) m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.chains[1].target_chain_index = 0;
        CHECK_EQ(run(m, 0.03f, 1).target_repel_nodes, 2u);
        CHECK_EQ(run(m, 5.0f, 1).target_repel_nodes, 0u);  // 零球：计 0
    }
    // 节点同落两个目标球：链 1 只有 1 个非根节点（半径 0.05），悬挂于 x = 0，rest 0.15：
    // 到链 0 节点 1、2 的距离均约 0.05 < R = 0.05 + 0.02。计 1（每节点至多计 1）。
    {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(2, 0.15f);
        m.nodes[1][0].collision_radius = 0.05f;
        for (int c = 0; c < 2; ++c) m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.chains[1].target_chain_index = 0;
        CHECK_EQ(run(m, 0.0f, 1).target_repel_nodes, 1u);
    }
}

// ============================================================ 地面投影、铰链夹紧、限速
TEST(r3_c7a_14_ground_hinge_speed) {
    // (i) 地面：y_in = y_out = -0.18；基准 = -0.18 + 根半径 0.02 = -0.16；阈值 = -0.16 + 节点半径 0.02 = -0.14。
    //     节点 1（y ≈ -0.1）不触发，节点 2（y ≈ -0.2）触发。单链管线每步投影一次；
    //     分阶段管线在阶段 B与阶段 E各一次，节点 2 被投影后按骨长回到约 -0.2，两次都命中。
    for (int group = 0; group < 2; ++group) {
        Model m = hanging_chain(3, 0.1f);
        if (group) {
            m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;
            m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        }
        MiyuraInstance* p = make_warm(m);
        Frame f = make_frame(m, 1, 1.0f);
        f.ctl[0].ground_rect.y_in = -0.18f;
        f.ctl[0].ground_rect.y_out = -0.18f;
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(rd(p, 0).ground_projection_hits, group ? 2u : 1u);
        miyura_destroy(p);
    }
    // (ii) 铰链：极窄铰链 ±1e-4；侧向外力使 2 个非根节点都偏离，hinge_clamps == 2，与 stage_a_refresh_matrices 无关
    for (int refresh = 0; refresh < 2; ++refresh) {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].stage_a_refresh_matrices = static_cast<uint8_t>(refresh);
        for (auto& nd : m.nodes[0]) {
            nd.hinge_min[0] = nd.hinge_min[1] = -1e-4f;
            nd.hinge_max[0] = nd.hinge_max[1] = 1e-4f;
        }
        MiyuraInstance* p = make_warm(m);
        Frame f = make_frame(m, 1, 1.0f);
        f.forces[0] = {v3(0.002f, 0, 0), v3(0.002f, 0, 0)};
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(rd(p, 0).hinge_clamps, 2u);
        miyura_destroy(p);
    }
    // 零步长重置帧：hinge_clamps 可非 0，speed_cap_hits == 0（v = 0），点/线段为 0
    {
        Model m = hanging_chain(3, 0.1f);
        for (auto& nd : m.nodes[0]) {
            nd.hinge_min[0] = nd.hinge_min[1] = -1e-4f;
            nd.hinge_max[0] = nd.hinge_max[1] = 1e-4f;
        }
        MiyuraInstance* p = make_warm(m);
        Frame f = make_frame(m, 1, 0.0f);
        f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        MiyuraFrameStats s = rd(p, 0);
        CHECK_EQ(s.speed_cap_hits, 0u);
        CHECK_EQ(s.point_hits_dynamic + s.point_hits_primary + s.point_hits_secondary + s.segment_hits_primary, 0u);
    }
    // (iii) 限速：dt = 0.1，向上 5.0 的外力使两个节点位移分别约 0.2、0.4，v = 位移 / dt ≥ 2 > vmax = 0.2 / (2 - 0.1) ≈ 0.105 → 2
    {
        Model m = hanging_chain(3, 0.1f);
        MiyuraInstance* p = make_warm(m);
        Frame f = make_frame(m, 1, 0.1f);
        f.forces[0] = {v3(0, 5.0f, 0), v3(0, 5.0f, 0)};
        f.finalize();
        Output o(total_nodes(m), 0);
        CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(rd(p, 0).speed_cap_hits, 2u);
        miyura_destroy(p);
    }
}

// ============================================================ 多子步累加、纯插值替换
TEST(r3_c7a_15_substeps_and_interp) {
    // 策略 2：ref 64 Hz、h = 1、max_substeps = 4；delta = 0.05 s → delta_ref = 3.2 → 3 个内部步进。
    // 累加语义：单次 advance_time 的各项计数 = 同一输入连续 3 次 miyura_step 的计数之和（孪生实例逐次读取）。
    auto build = [](MiyuraVec3 c) {
        Model m = hanging_chain(3, 0.1f);
        m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
        m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
        m.cfg.time_adapter.max_substeps = 4;
        m.prim[0].push_back(ssphere(0.03f, c));
        m.finalize();
        m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
        m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
        m.cfg.time_adapter.max_substeps = 4;
        return m;
    };
    Model m0 = build(v3(0, 0, 0));
    m0.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    MiyuraVec3 P = ref_pos(m0, 2);
    Model m = build(v3(P.x + 0.005f, P.y, P.z));
    Frame f = make_frame(m, 1, 1.0f);
    f.bones.assign(1, bone(0.0f));
    f.finalize();
    // A：advance_time；B：孪生实例单步三次
    MiyuraInstance *a = make_warm(m), *b = make_warm(m);
    Output o(total_nodes(m), 0);
    MiyuraTimeAdvanceInput ad = adv_of(f);
    uint32_t subs = 0;
    CHECK_EQ(miyura_advance_time(a, 0.05f, &ad, &o.out, &subs), MIYURA_OK);
    CHECK_EQ(subs, 3u);
    MiyuraFrameStats sa = rd(a, 0);
    CHECK_EQ(sa.source, 2u);
    CHECK_EQ(sa.internal_steps, 3u);
    CHECK_EQ(sa.completed_steps_at_record, 3u);
    uint32_t sum_prim = 0;
    for (uint64_t i = 1; i <= 3; ++i) {
        Frame g = make_frame(m, i, 1.0f);
        g.bones.assign(1, bone(0.0f));
        g.finalize();
        CHECK_EQ(miyura_step(b, &g.in, &o.out), MIYURA_OK);
        MiyuraFrameStats sb = rd(b, 0);
        CHECK_EQ(sb.source, 1u);
        CHECK_EQ(sb.internal_steps, 1u);
        sum_prim += sb.point_hits_primary;
    }
    CHECK(sum_prim >= 1u);  // 非空洞：至少命中一次
    CHECK_EQ(sa.point_hits_primary, sum_prim);
    // n == 0 且无重置：纯插值替换记录，source = 2、internal_steps = 0、全 0
    CHECK_EQ(miyura_advance_time(a, 0.1f / 64.0f, &ad, &o.out, &subs), MIYURA_OK);
    CHECK_EQ(subs, 0u);
    MiyuraFrameStats s0 = rd(a, 0);
    CHECK_EQ(s0.source, 2u);
    CHECK_EQ(s0.internal_steps, 0u);
    CHECK(all_zero(s0));
    miyura_destroy(a);
    miyura_destroy(b);
}

// ============================================================ 延迟预热与立即预热
TEST(r3_c7a_16_warmup_not_counted) {
    Model m0 = point_model(v3(0, 0, 0), false);
    MiyuraVec3 P = ref_pos(m0, 2);
    MiyuraVec3 c = v3(P.x + 0.005f, P.y, P.z);
    Model m = point_model(c, false);
    Frame f = make_frame(m, 1, 1.0f);
    f.bones.assign(1, bone(0.0f));  // 碰撞体就位：预热轮的碰撞（不计数）与步进的碰撞（计数）都会发生
    give_dyn(f, {dsphere(0.01f, c)});
    f.finalize();
    Output o(total_nodes(m), 0);
    // 延迟预热 5 轮，随后常规步进只统计该步（internal_steps == 1）
    MiyuraInstance *d = nullptr, *e = nullptr;
    CHECK_EQ(create(m, &d), MIYURA_OK);
    CHECK_EQ(create(m, &e), MIYURA_OK);
    if (!d || !e) return;
    CHECK_EQ(miyura_set_deferred_warmup(d, 5), MIYURA_OK);
    CHECK_EQ(miyura_step(d, &f.in, &o.out), MIYURA_OK);
    MiyuraFrameStats sd = rd(d, -1);
    CHECK_EQ(sd.source, 1u);
    CHECK_EQ(sd.internal_steps, 1u);
    // 孪生：立即预热 5 轮（同一帧数据），再同一帧步进：记录逐位一致（延迟预热轮既不计数也不改变随后的计数）
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(e, &w, 5, nullptr), MIYURA_OK);
    {
        MiyuraFrameStats sw = rd(e, -1);
        CHECK_EQ(sw.source, 3u);  // miyura_warmup 成功：source = 3、全零
        CHECK_EQ(sw.internal_steps, 0u);
        CHECK(all_zero(sw));
    }
    CHECK_EQ(miyura_step(e, &f.in, &o.out), MIYURA_OK);
    CHECK(same(sd, rd(e, -1)));
    // miyura_warmup(..., 60, NULL)：source = 3、全零、completed_steps_at_record 等于当前步数
    CHECK_EQ(miyura_warmup(d, &w, 60, nullptr), MIYURA_OK);
    MiyuraFrameStats s3 = rd(d, -1);
    CHECK_EQ(s3.source, 3u);
    CHECK_EQ(s3.completed_steps_at_record, 1u);
    CHECK(all_zero(s3));
    miyura_destroy(d);
    miyura_destroy(e);
}

// ============================================================ 失败、跳过、回滚保持原记录
TEST(r3_c7a_17_failures_keep_record) {
    Model m0 = point_model(v3(0, 0, 0), false);
    MiyuraVec3 P = ref_pos(m0, 2);
    MiyuraVec3 c = v3(P.x + 0.005f, P.y, P.z);
    Model m = point_model(c, false);
    MiyuraInstance* p = make_warm(m);
    Output o(total_nodes(m), 0);
    auto mk = [&](uint64_t idx) {
        Frame f = make_frame(m, idx, 1.0f);
        f.bones.assign(1, bone(0.0f));
        give_dyn(f, {dsphere(0.01f, c)});
        f.finalize();
        return f;
    };
    Frame f1 = mk(1);
    CHECK_EQ(miyura_step(p, &f1.in, &o.out), MIYURA_OK);
    MiyuraFrameStats base = rd(p, -1);
    CHECK(base.point_hits_dynamic >= 1u);
    // 帧号错
    Frame bad = mk(5);
    CHECK_EQ(miyura_step(p, &bad.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK(same(base, rd(p, -1)));
    // NaN 回滚：极大外力使位置/速度溢出
    Frame nan = mk(2);
    nan.forces[0] = {v3(3.0e38f, 3.0e38f, 3.0e38f), v3(3.0e38f, 3.0e38f, 3.0e38f)};
    nan.finalize();
    CHECK_EQ(miyura_step(p, &nan.in, &o.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(same(base, rd(p, -1)));
    // skip == 1：成功返回，记录（含 source）不变
    Frame sk = mk(2);
    sk.in.skip = 1;
    CHECK_EQ(miyura_step(p, &sk.in, &o.out), MIYURA_OK);
    CHECK(same(base, rd(p, -1)));
    // 坏快照
    {
        uint32_t n = 0;
        miyura_query_state_size(p, &n);
        std::vector<uint8_t> buf(n);
        miyura_save_state(p, buf.data(), n);
        buf[n / 2] ^= 0x40;
        CHECK_EQ(miyura_load_state(p, buf.data(), n), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(same(base, rd(p, -1)));
    }
    // 批量：第 2 个实例回滚 → 整批回滚，第 1 个实例的记录不变
    {
        MiyuraInstance* q = make_warm(m);
        MiyuraFrameStats qbase = rd(q, -1);
        MiyuraInstance* inst[2] = {q, p};
        Frame ok = mk(1);  // 对 q 合法；对 p（已 1 步）的帧号 2
        Frame ok2 = mk(2);
        MiyuraFrameInput in[2] = {ok.in, nan.in};
        in[1] = nan.in;  // p：帧号 2 + 极大外力 → NON_FINITE
        Output o2(total_nodes(m), 0);
        MiyuraFrameOutput outs[2] = {o.out, o2.out};
        uint32_t idx = 0;
        CHECK_EQ(miyura_step_batch(inst, in, outs, 2, &idx), MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK_EQ(idx, 1u);
        CHECK(same(qbase, rd(q, -1)));
        CHECK(same(base, rd(p, -1)));
        // 同一批在两个实例都合法时：两个记录同时提交（q 为 1 步，p 为 2 步）
        MiyuraFrameInput in2[2] = {ok.in, ok2.in};
        CHECK_EQ(miyura_step_batch(inst, in2, outs, 2, &idx), MIYURA_OK);
        CHECK_EQ(rd(q, -1).completed_steps_at_record, 1u);
        CHECK_EQ(rd(p, -1).completed_steps_at_record, 2u);
        miyura_destroy(q);
    }
    miyura_destroy(p);
}

// ============================================================ 创建与 load_state
TEST(r3_c7a_18_create_and_load) {
    Model m0 = point_model(v3(0, 0, 0), false);
    MiyuraVec3 P = ref_pos(m0, 2);
    MiyuraVec3 c = v3(P.x + 0.005f, P.y, P.z);
    Model m = point_model(c, false);
    MiyuraInstance* a = nullptr;
    CHECK_EQ(create(m, &a), MIYURA_OK);
    if (!a) return;
    {
        MiyuraFrameStats s = rd(a, -1);
        CHECK_EQ(s.source, 0u);
        CHECK_EQ(s.internal_steps, 0u);
        CHECK_EQ(s.completed_steps_at_record, 0u);
        CHECK(all_zero(s));
        CHECK_EQ(s.chain_index, -1);
    }
    CHECK_EQ(miyura_warmup(a, nullptr, 0, nullptr), MIYURA_ERR_NULL_POINTER);  // 失败不改记录
    CHECK_EQ(rd(a, -1).source, 0u);
    auto mk = [&](uint64_t idx) {
        Frame f = make_frame(m, idx, 1.0f);
        f.bones.assign(1, bone(0.0f));
        give_dyn(f, {dsphere(0.01f, c)});
        f.finalize();
        return f;
    };
    Output o(total_nodes(m), 0);
    for (uint64_t i = 1; i <= 3; ++i) {
        Frame f = mk(i);
        CHECK_EQ(miyura_step(a, &f.in, &o.out), MIYURA_OK);
    }
    uint32_t n = 0;
    miyura_query_state_size(a, &n);
    std::vector<uint8_t> snap(n);
    miyura_save_state(a, snap.data(), n);
    MiyuraFrameStats before = rd(a, -1);
    CHECK_EQ(before.source, 1u);
    // 存档不改记录
    CHECK(same(before, rd(a, -1)));
    MiyuraInstance* b = nullptr;
    CHECK_EQ(create(m, &b), MIYURA_OK);
    if (!b) return;
    CHECK_EQ(miyura_load_state(b, snap.data(), n), MIYURA_OK);
    MiyuraFrameStats lb = rd(b, -1);
    CHECK_EQ(lb.source, 4u);
    CHECK_EQ(lb.internal_steps, 0u);
    CHECK_EQ(lb.completed_steps_at_record, 3u);
    CHECK(all_zero(lb));
    // 状态块相同、记录不同 → compare_state 相等；快照逐字节相同
    uint8_t eq = 0;
    CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
    CHECK_EQ(static_cast<uint32_t>(eq), 1u);
    std::vector<uint8_t> snap_b(n);
    miyura_save_state(b, snap_b.data(), n);
    CHECK(snap == snap_b);
    // 续跑同输入，记录逐位一致
    for (uint64_t i = 4; i <= 6; ++i) {
        Frame f = mk(i);
        CHECK_EQ(miyura_step(a, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &f.in, &o.out), MIYURA_OK);
        CHECK(same(rd(a, -1), rd(b, -1)));
        CHECK(same(rd(a, 0), rd(b, 0)));
    }
    miyura_destroy(a);
    miyura_destroy(b);
}

// ============================================================ 饱和不回绕
TEST(r3_c7a_20_saturation) {
    // 三个同心动态球（半径 0.01/0.02/0.03，节点半径 0.02）：节点被依次推出并仍落在下一个更大的球内，共 3 次命中
    Model m0 = point_model(v3(0, 0, 0), false);
    MiyuraVec3 P = ref_pos(m0, 2);
    MiyuraVec3 c = v3(P.x + 0.005f, P.y, P.z);
    Model m = point_model(c, false);
    MiyuraInstance* p = make_warm(m);
    Frame f = make_frame(m, 1, 1.0f);
    f.bones.assign(1, bone(1000.0f));
    give_dyn(f, {dsphere(0.01f, c), dsphere(0.02f, c), dsphere(0.03f, c)});
    f.finalize();
    Output o(total_nodes(m), 0);
    miyura::testing::preset_stats(p, 0, miyura::ST_POINT_DYNAMIC, 0xFFFFFFFEu);  // UINT32_MAX - 1
    CHECK_EQ(miyura_step(p, &f.in, &o.out), MIYURA_OK);
    MiyuraFrameStats s = rd(p, 0);
    CHECK_EQ(s.point_hits_dynamic, 0xFFFFFFFFu);
    CHECK_EQ(s.saturation_mask, 1u);  // 仅编号 0 的位
    CHECK_EQ(s.point_hits_primary, 0u);
    // 预置只对下一次记录更新调用生效，之后的记录从零起算
    Frame g = make_frame(m, 2, 1.0f);
    g.bones.assign(1, bone(1000.0f));
    g.finalize();
    CHECK_EQ(miyura_step(p, &g.in, &o.out), MIYURA_OK);
    CHECK_EQ(rd(p, 0).saturation_mask, 0u);
    miyura_destroy(p);
    // 汇总按各链真实值之和判饱和：链 0 = UINT32_MAX - 1，链 1 = 5 → 汇总饱和；各链自身不饱和
    {
        Model m2;
        m2.add_chain(3, 0.1f);
        m2.add_chain(3, 0.1f);
        MiyuraInstance* q = make_warm(m2);
        Frame h = make_frame(m2, 1, 1.0f);
        h.finalize();
        miyura::testing::preset_stats(q, 0, miyura::ST_POINT_PRIMARY, 0xFFFFFFFEu);
        miyura::testing::preset_stats(q, 1, miyura::ST_POINT_PRIMARY, 5u);
        Output o2(total_nodes(m2), 0);
        CHECK_EQ(miyura_step(q, &h.in, &o2.out), MIYURA_OK);
        MiyuraFrameStats a0 = rd(q, 0), a1 = rd(q, 1), ag = rd(q, -1);
        CHECK_EQ(a0.point_hits_primary, 0xFFFFFFFEu);
        CHECK_EQ(a0.saturation_mask, 0u);
        CHECK_EQ(a1.point_hits_primary, 5u);
        CHECK_EQ(ag.point_hits_primary, 0xFFFFFFFFu);
        CHECK_EQ(ag.saturation_mask, 2u);  // 编号 1 的位
        miyura_destroy(q);
    }
}

// ============================================================（轻量）并发：同实例步进与读取冲突
TEST(r3_c7a_21_concurrent_conflict) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* p = make_warm(m);
    std::atomic<bool> stop{false};
    std::atomic<int> bad{0};
    std::thread reader([&]() {
        while (!stop.load()) {
            MiyuraFrameStats s{};
            s.struct_size = sizeof s;
            MiyuraStatus st = miyura_read_frame_stats(p, -1, &s);
            if (st != MIYURA_OK && st != MIYURA_ERR_INSTANCE_IN_USE) ++bad;
            MiyuraChainInfo ci{};
            ci.struct_size = sizeof ci;
            st = miyura_query_chain_info(p, 0, &ci);
            if (st != MIYURA_OK && st != MIYURA_ERR_INSTANCE_IN_USE) ++bad;
        }
    });
    Output o(total_nodes(m), 0);
    for (uint64_t i = 1; i <= 300; ++i) {
        Frame f = make_frame(m, i, 1.0f);
        MiyuraStatus st = miyura_step(p, &f.in, &o.out);
        if (st != MIYURA_OK && st != MIYURA_ERR_INSTANCE_IN_USE) ++bad;
        if (st == MIYURA_ERR_INSTANCE_IN_USE) --i;  // 冲突方未执行，重试同一帧
    }
    stop = true;
    reader.join();
    CHECK_EQ(bad.load(), 0);
    miyura_destroy(p);
}

// ============================================================：读统计失败路径零写出；单步与批量记录一致
TEST(r3_c7a_22_23_failures_and_batch) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* p = make_warm(m);
    MiyuraFrameStats s;
    std::memset(&s, 0x66, sizeof s);
    s.struct_size = sizeof s;
    MiyuraFrameStats keep = s;
    CHECK_EQ(miyura_read_frame_stats(p, -2, &s), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_read_frame_stats(p, 1, &s), MIYURA_ERR_INVALID_ARGUMENT);  // chain_count == 1
    CHECK_EQ(miyura_read_frame_stats(nullptr, -1, &s), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(miyura_read_frame_stats(p, -1, nullptr), MIYURA_ERR_NULL_POINTER);
    s.struct_size = 71;
    keep.struct_size = 71;
    CHECK_EQ(miyura_read_frame_stats(p, -1, &s), MIYURA_ERR_INVALID_STRUCT_SIZE);
    CHECK(same(s, keep));
    // struct_size == 80：尾部 72..79 保持
    struct Big {
        MiyuraFrameStats s;
        uint8_t tail[8];
    } b;
    std::memset(&b, 0xA5, sizeof b);
    b.s.struct_size = 80;
    CHECK_EQ(miyura_read_frame_stats(p, 0, &b.s), MIYURA_OK);
    for (int i = 0; i < 8; ++i) CHECK_EQ(static_cast<uint32_t>(b.tail[i]), 0xA5u);
    CHECK_EQ(b.s.struct_size, 80u);
    CHECK_EQ(b.s.reserved0, 0u);
    CHECK_EQ(b.s.reserved1, 0u);
    miyura_destroy(p);
    // 单步与批量（两个相同实例）记录逐位一致
    Model m0 = point_model(v3(0, 0, 0), false);
    MiyuraVec3 P = ref_pos(m0, 2);
    MiyuraVec3 c = v3(P.x + 0.005f, P.y, P.z);
    Model mm = point_model(c, false);
    MiyuraInstance *x = make_warm(mm), *y1 = make_warm(mm), *y2 = make_warm(mm);
    Frame f = make_frame(mm, 1, 1.0f);
    f.bones.assign(1, bone(0.0f));
    give_dyn(f, {dsphere(0.01f, c)});
    f.finalize();
    Output o(total_nodes(mm), 0), o2(total_nodes(mm), 0);
    CHECK_EQ(miyura_step(x, &f.in, &o.out), MIYURA_OK);
    MiyuraInstance* inst[2] = {y1, y2};
    MiyuraFrameInput in[2] = {f.in, f.in};
    MiyuraFrameOutput outs[2] = {o.out, o2.out};
    uint32_t idx = 0;
    CHECK_EQ(miyura_step_batch(inst, in, outs, 2, &idx), MIYURA_OK);
    CHECK(same(rd(x, -1), rd(y1, -1)));
    CHECK(same(rd(x, -1), rd(y2, -1)));
    CHECK(same(rd(x, 0), rd(y2, 0)));
    miyura_destroy(x);
    miyura_destroy(y1);
    miyura_destroy(y2);
}

TFW_MAIN()
