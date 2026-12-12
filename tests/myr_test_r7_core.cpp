// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
//   D1 创建初态与预热首轮前的 pending_advance；
//   D2 风覆盖关闭时 wind_override 逐字节全零，预热输入同规则；
//   D3 相等时的取值（以 -0.0f 摩擦的零符号观察）；
//   活动碰撞骨骼计数只计 type ∈ {1..5}，(d) 违例项照计；
//   嵌套结构体的 ①② 门限取“所在结构体整体最小合法大小”。
// D4在 test_m3_orient.cpp，D5在 test_x5.cpp。全部经公开 C ABI，仅少数用例读内部状态块。
#include <cstdint>
#include <cstring>
#include <vector>

#include "core/myr_instance.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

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

Model two_chain_model() {
    Model m = hanging_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    m.finalize();
    return m;
}

}  // namespace

// ------------------------------------------------------------------ D1：创建初态（清单）
TEST(r7_d1_created_state_fields) {
    Model m = two_chain_model();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    if (!inst) return;
    const miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
    const miyura::Model& cm = inst->model;
    for (uint32_t i = 0; i < cm.total_nodes; ++i) {
        CHECK_EQ(tfw::fbits(S.friction[i]), tfw::fbits(1.0f));  // 动态节点摩擦全部 1.0f
        CHECK_EQ(tfw::fbits(S.hit_count[i]), 0u);
        CHECK_EQ(tfw::fbits(S.p[i].x) | tfw::fbits(S.p[i].y) | tfw::fbits(S.p[i].z), 0u);
        CHECK_EQ(tfw::fbits(S.v[i].x) | tfw::fbits(S.v[i].y) | tfw::fbits(S.v[i].z), 0u);
    }
    for (uint32_t c = 0; c < cm.M; ++c) {
        CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_PENDING_ADVANCE)), 1u);  // pending_advance 激活
        CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_DONE)), 0u);
        CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_RESET_REQ)), 0u);
        CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_RESET_DONE)), 0u);
        CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_MOVE_CANCEL_DONE)), 0u);
        const miyura::M4 I = miyura::m4_identity();
        CHECK(std::memcmp(S.m_prev[c].m, I.m, sizeof I.m) == 0);  // M_prev 单位阵
    }
    CHECK_EQ(*S.completed_steps, 0ull);
    CHECK_EQ(*S.deferred_warmup, 0);
    CHECK_EQ(static_cast<uint32_t>(*S.has_interp), 0u);
    miyura_destroy(inst);
}

// 预热首轮开始前清 done_flag、激活 pending_advance（末句）：把标志置成相反值后预热 0 轮 / 3 轮，结束时 pending == 1、done == 0
TEST(r7_d1_warmup_flags) {
    for (uint32_t rounds : {0u, 1u, 3u}) {
        Model m = two_chain_model();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
        if (!inst) return;
        miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
        for (uint32_t c = 0; c < inst->model.M; ++c) {
            S.flag(c, miyura::CF_PENDING_ADVANCE) = 0;
            S.flag(c, miyura::CF_DONE) = 1;
        }
        Frame f = make_frame(m, 1, 1.0f);
        const MiyuraWarmupInput w = warm_of(f);
        CHECK_EQ(miyura_warmup(inst, &w, rounds, nullptr), MIYURA_OK);
        S = miyura::make_state_view(inst->layout, inst->state);
        for (uint32_t c = 0; c < inst->model.M; ++c) {
            CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_PENDING_ADVANCE)), 1u);
            CHECK_EQ(static_cast<uint32_t>(S.flag(c, miyura::CF_DONE)), 0u);
        }
        miyura_destroy(inst);
    }
}

// ------------------------------------------------------------------ D2：wind_override 与 has_wind_override
namespace {
MiyuraStatus step_with_wind(uint8_t has, MiyuraVec3 wind) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* inst = nullptr;
    if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return MIYURA_ERR_INTERNAL;
    Frame f = make_frame(m, 1, 1.0f);
    f.ctl[0].has_wind_override = has;
    f.ctl[0].wind_override = wind;
    f.finalize();
    Output o(total_nodes(m), total_terminals(m));
    const MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
    miyura_destroy(inst);
    return st;
}
MiyuraStatus warm_with_wind(uint8_t has, MiyuraVec3 wind, uint8_t reset_mode = 0, float mc = 0.0f) {
    Model m = hanging_chain(3, 0.1f);
    MiyuraInstance* inst = nullptr;
    if (miyura_create(&m.cfg, &inst) != MIYURA_OK) return MIYURA_ERR_INTERNAL;
    Frame f = make_frame(m, 1, 1.0f);
    f.ctl[0].has_wind_override = has;
    f.ctl[0].wind_override = wind;
    f.ctl[0].reset_mode = reset_mode;
    f.ctl[0].move_cancel_override = mc;
    f.finalize();
    const MiyuraWarmupInput w = warm_of(f);
    const MiyuraStatus st = miyura_warmup(inst, &w, 1, nullptr);
    miyura_destroy(inst);
    return st;
}
}  // namespace

TEST(r7_d2_wind_override_unused_bytes_must_be_zero) {
    const float nan = tfw::ffrom(0x7fc00000u);
    const MiyuraVec3 zero{0.0f, 0.0f, 0.0f};
    // has_wind_override == 0：12 字节须逐字节全零，其余一律 INVALID_ARGUMENT；NaN 亦然（取代有限性检查）
    CHECK_EQ(step_with_wind(0, zero), MIYURA_OK);
    CHECK_EQ(step_with_wind(0, MiyuraVec3{-0.0f, 0.0f, 0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(step_with_wind(0, MiyuraVec3{0.0f, 0.0f, -0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(step_with_wind(0, MiyuraVec3{0.0f, 0.5f, 0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(step_with_wind(0, MiyuraVec3{nan, 0.0f, 0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(step_with_wind(0, MiyuraVec3{0.0f, 0.0f, tfw::ffrom(0x7f800000u)}), MIYURA_ERR_INVALID_ARGUMENT);
    // has_wind_override == 1：有限性，非有限 INVALID_DOMAIN；有限值（含 -0.0f）接受
    CHECK_EQ(step_with_wind(1, MiyuraVec3{0.5f, -0.25f, 0.125f}), MIYURA_OK);
    CHECK_EQ(step_with_wind(1, MiyuraVec3{-0.0f, 0.0f, 0.0f}), MIYURA_OK);
    CHECK_EQ(step_with_wind(1, MiyuraVec3{nan, 0.0f, 0.0f}), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(step_with_wind(1, MiyuraVec3{0.0f, tfw::ffrom(0xff800000u), 0.0f}), MIYURA_ERR_INVALID_DOMAIN);
    // has_wind_override 超出 {0,1}：(c) 枚举错误先于 (d)/(f)
    CHECK_EQ(step_with_wind(2, MiyuraVec3{nan, 0.0f, 0.0f}), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
}

TEST(r7_d2_warmup_input_rules_q0027) {
    const float nan = tfw::ffrom(0x7fc00000u);
    const MiyuraVec3 zero{0.0f, 0.0f, 0.0f};
    CHECK_EQ(warm_with_wind(0, zero), MIYURA_OK);
    // 风覆盖同
    CHECK_EQ(warm_with_wind(0, MiyuraVec3{0.0f, 0.1f, 0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(0, MiyuraVec3{nan, 0.0f, 0.0f}), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(1, MiyuraVec3{nan, 0.0f, 0.0f}), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(warm_with_wind(1, MiyuraVec3{0.2f, 0.0f, 0.0f}), MIYURA_OK);
    // reset_mode：枚举范围外 (c) UNKNOWN_FLAG_OR_ENUM；合法集合内的非 0 值 (g) INVALID_ARGUMENT
    CHECK_EQ(warm_with_wind(0, zero, 3), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    CHECK_EQ(warm_with_wind(0, zero, 1), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(0, zero, 2), MIYURA_ERR_INVALID_ARGUMENT);
    // move_cancel_override 任一非零字节 (d) INVALID_ARGUMENT（含 -0.0f）；先于 (f) 的定义域检查
    CHECK_EQ(warm_with_wind(0, zero, 0, 0.5f), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(0, zero, 0, -0.0f), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(0, zero, 0, 2.0f), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(warm_with_wind(0, zero, 0, nan), MIYURA_ERR_INVALID_ARGUMENT);
}

// ------------------------------------------------------------------ D3：相等时取值（-0.0f 摩擦的零符号）
// 动态碰撞体摩擦 -0.0f、链摩擦 +0.0f：末段 (-0.0f < 1.0f) 置 mu_node = -0.0f；(mu_node < f_col) 为假，
// 相等取 f_col = +0.0f，故速度各分量 = (+0.0f)·v（符号随 v）；旧的 min 记号会取 mu_node = -0.0f，符号相反。
TEST(r7_d3_friction_equal_picks_f_col) {
    Model m = hanging_chain(3, 0.1f);
    m.chains[0].chain_friction = 0.0f;
    m.chains[0].wetness = 0.0f;
    for (auto& n : m.nodes[0]) n.collision_radius = 0.05f;
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    if (!inst) return;
    Output o(total_nodes(m), total_terminals(m));
    {  // 第 1 帧：姿态列表重置，节点 1、2 垂在根 (0,1,0) 下方
        Frame f = make_frame(m, 1, 1.0f);
        f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = {MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}}, MiyuraResetPose{{0.0f, -0.2f, 0.0f}, {0, 0, 0}}};
        f.finalize();
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
    }
    {  // 第 2 帧：球体（摩擦 -0.0f）压在节点 1 左侧，节点被推向 +X
        Frame f = make_frame(m, 2, 1.0f);
        f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
        MiyuraDynamicCollider d{};
        d.type = MIYURA_COLLIDER_SPHERE;
        d.radius = 0.05f;
        d.friction = -0.0f;
        d.point_a = MiyuraVec3{-0.05f, 0.9f, 0.0f};
        f.dyn.push_back(d);
        f.ctl[0].dynamic_collider_offset = 0;
        f.ctl[0].dynamic_collider_count = 1;
        f.finalize();
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
    }
    MiyuraFrameStats st{};
    st.struct_size = sizeof st;
    CHECK_EQ(miyura_read_frame_stats(inst, 0, &st), MIYURA_OK);
    CHECK(st.point_hits_dynamic >= 1u);
    const miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
    const float dx = S.p[1].x - S.p_prev[1].x, dy = S.p[1].y - S.p_prev[1].y, dz = S.p[1].z - S.p_prev[1].z;
    CHECK(dx > 0.0f);  // 确被推向 +X，保证存在符号非零的分量
    CHECK_EQ(tfw::fbits(S.v[1].x), tfw::fbits(0.0f * dx));
    CHECK_EQ(tfw::fbits(S.v[1].y), tfw::fbits(0.0f * dy));
    CHECK_EQ(tfw::fbits(S.v[1].z), tfw::fbits(0.0f * dz));
    miyura_destroy(inst);
}

// ------------------------------------------------------------------ 活动碰撞骨骼计数口径
namespace {
// 66 条 2 节点链，每链至多 63 个主碰撞体，共 total 个类型 1（球）的碰撞体，bone_id_a = 1..total
Model bone_count_model(uint32_t total) {
    Model m;
    uint32_t id = 1;
    for (uint32_t c = 0; id <= total; ++c) {
        m.add_chain(2, 0.1f);
        for (uint32_t k = 0; k < 63 && id <= total; ++k, ++id) {
            MiyuraStaticCollider s{};
            s.type = MIYURA_COLLIDER_SPHERE;
            s.bone_id_a = id;
            s.bone_id_b = MIYURA_BONE_ID_NONE;
            s.radius = 0.05f;
            m.prim[c].push_back(s);
        }
    }
    m.add_chain(2, 0.1f);  // 末链：放额外的碰撞体
    m.finalize();
    return m;
}
MiyuraStatus validate(Model& m) {
    MiyuraErrorDetail d{};
    d.struct_size = sizeof d;
    m.finalize();
    return miyura_validate_config(&m.cfg, &d);
}
}  // namespace

TEST(r7_q0006_active_collision_bone_count) {
    {  // 恰 4096 个有效去重骨骼：通过
        Model m = bone_count_model(4096);
        CHECK_EQ(validate(m), MIYURA_OK);
    }
    {  // + 1 个非法 type（9），骨骼号唯一：排除，不计数；由 (c) 报枚举错误而不是 LIMIT_EXCEEDED
        Model m = bone_count_model(4096);
        MiyuraStaticCollider s{};
        s.type = 9;
        s.bone_id_a = 100000;
        s.bone_id_b = MIYURA_BONE_ID_NONE;
        s.radius = 0.05f;
        m.prim.back().push_back(s);
        CHECK_EQ(validate(m), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {  // + 1 个 type = 0（非法）：同样排除
        Model m = bone_count_model(4096);
        MiyuraStaticCollider s{};
        s.type = 0;
        s.bone_id_a = 100000;
        s.bone_id_b = MIYURA_BONE_ID_NONE;
        m.prim.back().push_back(s);
        CHECK_EQ(validate(m), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {  // + 1 个合法 type 且骨骼号唯一，同时违反 (d)（球体的 bone_id_b 非哨兵）：照计数 -> (b) LIMIT_EXCEEDED
        Model m = bone_count_model(4096);
        MiyuraStaticCollider s{};
        s.type = MIYURA_COLLIDER_SPHERE;
        s.bone_id_a = 100000;
        s.bone_id_b = 7;  // 球体不使用 bone_id_b：(d) 违例
        s.radius = 0.05f;
        m.prim.back().push_back(s);
        CHECK_EQ(validate(m), MIYURA_ERR_LIMIT_EXCEEDED);
    }
    {  // 球体的非哨兵 bone_id_b（唯一值）不计入：计数仍为 4096，通过 (b)，由 (d) 报 INVALID_ARGUMENT
        Model m = bone_count_model(4096);
        MiyuraStaticCollider s{};
        s.type = MIYURA_COLLIDER_SPHERE;
        s.bone_id_a = 1;  // 已计
        s.bone_id_b = 100000;
        s.radius = 0.05f;
        m.prim.back().push_back(s);
        CHECK_EQ(validate(m), MIYURA_ERR_INVALID_ARGUMENT);
    }
    {  // 胶囊（type 2）的 bone_id_b 计入
        Model m = bone_count_model(4096);
        MiyuraStaticCollider s{};
        s.type = MIYURA_COLLIDER_CAPSULE;
        s.bone_id_a = 1;
        s.bone_id_b = 100000;
        s.radius = 0.05f;
        m.prim.back().push_back(s);
        CHECK_EQ(validate(m), MIYURA_ERR_LIMIT_EXCEEDED);
    }
}

// ------------------------------------------------------------------ 嵌套结构体 ①② 门限
// 所在结构体 struct_size 小于其整体最小合法大小时，内部指针跳过 ① 检查，由 ② 报 INVALID_STRUCT_SIZE（不报 NULL_POINTER）。
TEST(r7_t7_a1_nested_struct_gate_is_whole_struct_minimum) {
    {  // config 过小（不足 64），model 为空
        Model m = hanging_chain(3, 0.1f);
        MiyuraInstanceConfig c = m.cfg;
        c.struct_size = 60;
        c.model = nullptr;
        CHECK_EQ(miyura_validate_config(&c, nullptr), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {  // model 过小（不足 16），chains 为空
        Model m = hanging_chain(3, 0.1f);
        MiyuraModelDesc d = m.desc;
        d.struct_size = 12;
        d.chain_count = 2;
        d.chains = nullptr;
        MiyuraInstanceConfig c = m.cfg;
        c.model = &d;
        CHECK_EQ(miyura_validate_config(&c, nullptr), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {  // chain 过小（不足 152），nodes 为空
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].struct_size = 100;
        m.chains[0].nodes = nullptr;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {  // node 过小（不足 200），companions 为空而计数非 0
        Model m = hanging_chain(3, 0.1f);
        m.nodes[0][0].struct_size = 100;
        m.nodes[0][0].companion_count = 2;
        m.nodes[0][0].companions = nullptr;
        CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {  // 扩展选择过小（不足 24），params 为空而 params_bytes 非 0
        Model m = hanging_chain(3, 0.1f);
        MiyuraExtensionSelection e{};
        e.struct_size = 16;
        e.extension_id = 0x80000001u;
        e.version = 1;
        e.params_bytes = 8;
        e.params = nullptr;
        MiyuraInstanceConfig c = m.cfg;
        c.extension_count = 1;
        c.extensions = &e;
        CHECK_EQ(miyura_validate_config(&c, nullptr), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {  // 每帧：chains[] 元素过小（不足 88），reset_poses 为空而计数非 0
        Model m = hanging_chain(3, 0.1f);
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
        if (!inst) return;
        Frame f = make_frame(m, 1, 1.0f);
        f.ctl[0].struct_size = 80;
        f.ctl[0].reset_pose_count = 2;
        f.ctl[0].reset_poses = nullptr;
        f.finalize();
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        // 每帧扩展块过小（不足 24），data 为空而 data_bytes 非 0
        Frame g = make_frame(m, 1, 1.0f);
        MiyuraExtensionFrameBlock b{};
        b.struct_size = 16;
        b.extension_id = 0x80000001u;
        b.data_bytes = 8;
        b.data = nullptr;
        g.finalize();
        g.in.extension_frame_count = 1;
        g.in.extension_frames = &b;
        CHECK_EQ(miyura_step(inst, &g.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        // MiyuraFrameInput 处于中间非法大小（80 < 88 < 96）：通道指针不读取，② 报大小错误
        Frame h = make_frame(m, 1, 1.0f);
        h.finalize();
        h.in.struct_size = 88;
        h.in.extension_frame_count = 2;
        h.in.extension_frames = nullptr;
        CHECK_EQ(miyura_step(inst, &h.in, &o.out), MIYURA_ERR_INVALID_STRUCT_SIZE);
        miyura_destroy(inst);
    }
}

TFW_MAIN()
