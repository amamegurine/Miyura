// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 规格修订中 core 改动的合成向量测试。
// 本文件覆盖：（丢时间记录，验收 1 至 7）；
// （时间适配策略 4，验收 1 至 3；验收 4 由冻结黄金数据覆盖）。
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "core/myr_stats.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

uint32_t fb(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
float bf(uint32_t u) {
    float f;
    std::memcpy(&f, &u, 4);
    return f;
}

constexpr uint32_t BIT22 = 1u << 22;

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

// policy 2 / 4：fixed、maxs；policy 3：maxvar
Model tmodel(uint32_t policy, float rate, float fixed, uint32_t maxs, float maxvar, float tdist = 0.0f) {
    Model m = hanging_chain(4, 0.1f);
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = policy;
    t.ref_frame_rate_hz = rate;
    t.fixed_step_ref_frames = fixed;
    t.max_substeps = maxs;
    t.max_variable_step_ref_frames = maxvar;
    t.teleport_distance_threshold = tdist;
    m.finalize();
    return m;
}
Model var_model() { return tmodel(MIYURA_TIME_POLICY_VARIABLE_DIRECT, 60.0f, 0.0f, 1, 1.0f); }
Model fixed_model(uint32_t maxs = 2, float tdist = 0.0f) {
    return tmodel(MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP, 60.0f, 1.0f, maxs, 0.0f, tdist);
}

Frame base_frame(const Model& m, uint64_t idx) {
    Frame f = make_frame(m, idx, 1.0f);
    for (size_t k = 0; k < f.parents.size(); ++k) f.parents[k] = mat_translate(0.2f * static_cast<float>(k), 1.0f, 0.0f);
    f.in.role_wind = MiyuraVec3{0.3f, 0.0f, 0.15f};
    f.finalize();
    return f;
}

MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof(MiyuraTimeAdvanceInput);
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

MiyuraStatus advance(MiyuraInstance* inst, const Model& m, const Frame& f, float delta, uint8_t pause = 0,
                     uint8_t skip = 0, uint8_t force = 0, uint32_t* subs = nullptr) {
    Output o(total_nodes(m), total_terminals(m));
    MiyuraTimeAdvanceInput a = adv_of(f);
    a.pause = pause;
    a.skip = skip;
    a.force_teleport_reset = force;
    return miyura_advance_time(inst, delta, &a, &o.out, subs);
}

MiyuraFrameStats stats(MiyuraInstance* inst, int32_t c = -1, uint32_t size = sizeof(MiyuraFrameStats),
                       uint8_t fill = 0xEE) {
    MiyuraFrameStats s;
    std::memset(&s, fill, sizeof s);
    s.struct_size = size;
    CHECK_EQ(miyura_read_frame_stats(inst, c, &s), MIYURA_OK);
    return s;
}

}  // namespace

// ---------------------------------------------------------------------------------------------- 验收 1
TEST(w7f_policy3_step_clamp) {
    Model m = var_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    for (int i = 0; i < 24; ++i) {
        CHECK_EQ(advance(I.p, m, f, bf(0x3d2aaaabu)), MIYURA_OK);
        MiyuraFrameStats s = stats(I.p);
        CHECK_EQ(s.source, MIYURA_STATS_SOURCE_ADVANCE);
        CHECK_EQ(fb(s.time_dropped_ref_frames), fb(1.5f));
        CHECK_EQ(s.time_drop_mask, MIYURA_TIME_DROP_STEP_CLAMP);
        CHECK_EQ(fb(s.time_dropped_total_ref_frames), fb(1.5f * static_cast<float>(i + 1)));
    }
    CHECK_EQ(fb(stats(I.p).time_dropped_total_ref_frames), fb(36.0f));
    CHECK_EQ(advance(I.p, m, f, bf(0x3c888889u)), MIYURA_OK);
    MiyuraFrameStats s = stats(I.p);
    CHECK_EQ(fb(s.time_dropped_ref_frames), fb(0.0f));
    CHECK_EQ(s.time_drop_mask, 0u);
    CHECK_EQ(fb(s.time_dropped_total_ref_frames), fb(36.0f));
    CHECK_EQ(s.saturation_mask & BIT22, 0u);  // 验收 7 对照：从 +0 起丢 24 次，位 22 为 0
    CHECK_EQ(s.reserved3, 0u);
}

// ---------------------------------------------------------------------------------------------- 验收 2
TEST(w7f_policy2_backlog_clamp) {
    Model m = fixed_model(2);
    Inst I(m);
    Frame f = base_frame(m, 1);
    uint32_t subs = 0;
    CHECK_EQ(advance(I.p, m, f, 0.1f, 0, 0, 0, &subs), MIYURA_OK);
    CHECK_EQ(subs, 2u);
    MiyuraFrameStats s = stats(I.p);
    CHECK_EQ(fb(s.time_dropped_ref_frames), fb(4.0f));
    CHECK_EQ(s.time_drop_mask, MIYURA_TIME_DROP_BACKLOG);
    CHECK_EQ(fb(s.time_dropped_total_ref_frames), fb(4.0f));
    // n == 0 的纯插值调用不丢
    CHECK_EQ(advance(I.p, m, f, 0.5f / 60.0f, 0, 0, 0, &subs), MIYURA_OK);
    CHECK_EQ(subs, 0u);
    s = stats(I.p);
    CHECK_EQ(fb(s.time_dropped_ref_frames), fb(0.0f));
    CHECK_EQ(s.time_drop_mask, 0u);
    CHECK_EQ(fb(s.time_dropped_total_ref_frames), fb(4.0f));
}

// ---------------------------------------------------------------------------------------------- 验收 3
TEST(w7f_not_counted_cases) {
    Model m = fixed_model(2, 0.5f);
    Inst I(m);
    Frame f = base_frame(m, 1);
    CHECK_EQ(advance(I.p, m, f, 0.1f), MIYURA_OK);  // 累计 4.0f
    auto unchanged = [&](const char* what) {
        MiyuraFrameStats s = stats(I.p);
        if (fb(s.time_dropped_ref_frames) != fb(0.0f) || s.time_drop_mask != 0u ||
            fb(s.time_dropped_total_ref_frames) != fb(4.0f))
            tfw::report_fail(__FILE__, __LINE__, what);
    };
    // 强制瞬移，大 delta
    CHECK_EQ(advance(I.p, m, f, 1.0f, 0, 0, 1), MIYURA_OK);
    unchanged("teleport (forced)");
    // 距离瞬移
    Frame ft = base_frame(m, 2);
    for (auto& p : ft.parents) p = mat_translate(5.0f, 1.0f, 0.0f);
    ft.finalize();
    CHECK_EQ(advance(I.p, m, ft, 1.0f), MIYURA_OK);
    unchanged("teleport (distance)");
    // 暂停（无重置、有重置）
    CHECK_EQ(advance(I.p, m, ft, 1.0f, 1), MIYURA_OK);
    unchanged("pause");
    Frame fr = base_frame(m, 3);
    for (auto& p : fr.parents) p = mat_translate(5.0f, 1.0f, 0.0f);
    fr.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
    fr.finalize();
    CHECK_EQ(advance(I.p, m, fr, 1.0f, 1), MIYURA_OK);
    unchanged("pause + reset");
    // 特殊零子步重置：累加器 +0 起，delta 不足一个子步
    uint32_t subs = 0;
    CHECK_EQ(advance(I.p, m, fr, 0.25f / 60.0f, 0, 0, 0, &subs), MIYURA_OK);
    CHECK_EQ(subs, 1u);
    unchanged("zero-substep reset");
    // skip == 1：整份记录不变
    CHECK_EQ(advance(I.p, m, ft, 0.1f), MIYURA_OK);  // 再丢 4.0f -> 累计 8.0f
    MiyuraFrameStats before = stats(I.p);
    CHECK_EQ(fb(before.time_dropped_total_ref_frames), fb(8.0f));
    CHECK_EQ(advance(I.p, m, ft, 1.0f, 0, 1), MIYURA_OK);
    MiyuraFrameStats after = stats(I.p);
    CHECK(std::memcmp(&before, &after, sizeof before) == 0);
}

// ---------------------------------------------------------------------------------------------- 验收 4
TEST(w7f_total_lifecycle) {
    Model m = var_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    MiyuraFrameStats s0 = stats(I.p);  // 创建后
    CHECK_EQ(s0.source, MIYURA_STATS_SOURCE_CREATE);
    CHECK_EQ(fb(s0.time_dropped_total_ref_frames), fb(0.0f));
    CHECK_EQ(s0.time_drop_mask, 0u);

    uint32_t bytes = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &bytes), MIYURA_OK);
    std::vector<uint8_t> snap(bytes);
    CHECK_EQ(miyura_save_state(I.p, snap.data(), bytes), MIYURA_OK);

    for (int i = 0; i < 4; ++i) CHECK_EQ(advance(I.p, m, f, bf(0x3d2aaaabu)), MIYURA_OK);
    CHECK_EQ(fb(stats(I.p).time_dropped_total_ref_frames), fb(6.0f));
    // update_params（同一配置）与延迟预热设置不改变累计值
    CHECK_EQ(miyura_update_params(I.p, &m.cfg, nullptr), MIYURA_OK);
    CHECK_EQ(fb(stats(I.p).time_dropped_total_ref_frames), fb(6.0f));
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 2), MIYURA_OK);
    CHECK_EQ(fb(stats(I.p).time_dropped_total_ref_frames), fb(6.0f));
    CHECK_EQ(miyura_set_deferred_warmup(I.p, 0), MIYURA_OK);
    // load_state
    CHECK_EQ(miyura_load_state(I.p, snap.data(), bytes), MIYURA_OK);
    MiyuraFrameStats s1 = stats(I.p);
    CHECK_EQ(s1.source, MIYURA_STATS_SOURCE_LOAD_STATE);
    CHECK_EQ(fb(s1.time_dropped_total_ref_frames), fb(0.0f));
    CHECK_EQ(fb(s1.time_dropped_ref_frames), fb(0.0f));
    // warmup
    for (int i = 0; i < 2; ++i) CHECK_EQ(advance(I.p, m, f, bf(0x3d2aaaabu)), MIYURA_OK);
    CHECK_EQ(fb(stats(I.p).time_dropped_total_ref_frames), fb(3.0f));
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(I.p, &w, 3, nullptr), MIYURA_OK);
    MiyuraFrameStats s2 = stats(I.p);
    CHECK_EQ(s2.source, MIYURA_STATS_SOURCE_WARMUP);
    CHECK_EQ(fb(s2.time_dropped_total_ref_frames), fb(0.0f));
    CHECK_EQ(advance(I.p, m, f, bf(0x3d2aaaabu)), MIYURA_OK);
    MiyuraFrameStats before = stats(I.p);
    CHECK(advance(I.p, m, f, -1.0f) != MIYURA_OK);  // 失败调用：记录保持原值
    MiyuraFrameStats after = stats(I.p);
    CHECK(std::memcmp(&before, &after, sizeof before) == 0);
}

// ---------------------------------------------------------------------------------------------- 验收 6
TEST(w7f_write_ranges_and_chain_index) {
    Model m = var_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    CHECK_EQ(advance(I.p, m, f, bf(0x3d2aaaabu)), MIYURA_OK);
    // 208：全部写出
    MiyuraFrameStats a = stats(I.p, -1, 208);
    MiyuraFrameStats c0 = stats(I.p, 0, 208);
    CHECK_EQ(fb(a.time_dropped_ref_frames), fb(1.5f));
    CHECK_EQ(fb(c0.time_dropped_ref_frames), fb(1.5f));
    CHECK_EQ(a.time_drop_mask, c0.time_drop_mask);
    CHECK_EQ(fb(a.time_dropped_total_ref_frames), fb(c0.time_dropped_total_ref_frames));
    CHECK_EQ(a.reserved3, 0u);
    CHECK_EQ(c0.reserved3, 0u);
    // 192..207：只写前 192 字节，其后保持哨兵
    for (uint32_t sz : {192u, 200u, 207u}) {
        for (int32_t c : {-1, 0}) {
            MiyuraFrameStats s = stats(I.p, c, sz);
            const uint8_t* b = reinterpret_cast<const uint8_t*>(&s);
            for (size_t k = 192; k < sizeof s; ++k) CHECK_EQ(b[k], 0xEEu);
            CHECK_EQ(s.reserved2, 0u);
        }
    }
    // 72..191：只写前 72 字节
    for (uint32_t sz : {72u, 191u}) {
        for (int32_t c : {-1, 0}) {
            MiyuraFrameStats s = stats(I.p, c, sz);
            const uint8_t* b = reinterpret_cast<const uint8_t*>(&s);
            for (size_t k = 72; k < sizeof s; ++k) CHECK_EQ(b[k], 0xEEu);
        }
    }
}

// ---------------------------------------------------------------------------------------------- 验收 7
TEST(w7f_total_saturation) {
    Model m = var_model();
    // 溢出：0x7f7fffff + 1.0f -> +inf，钳回 0x7f7fffff 并置位 22
    {
        Inst I(m);
        Frame f = base_frame(m, 1);
        miyura::testing::preset_time_dropped_total(I.p, bf(0x7f7fffffu));
        CHECK_EQ(advance(I.p, m, f, 2.0f / 60.0f), MIYURA_OK);
        MiyuraFrameStats s = stats(I.p);
        CHECK_EQ(fb(s.time_dropped_ref_frames), fb(1.0f));
        CHECK_EQ(fb(s.time_dropped_total_ref_frames), 0x7f7fffffu);
        CHECK(s.saturation_mask & BIT22);
        // 位 22 在各种读出中照写，且与单链 / 汇总无关
        for (uint32_t sz : {72u, 192u, 208u})
            for (int32_t c : {-1, 0}) CHECK(stats(I.p, c, sz).saturation_mask & BIT22);
        // 不丢弃的调用不清除位 22；非 advance 来源的记录也照写
        CHECK_EQ(advance(I.p, m, f, 1.0f / 60.0f), MIYURA_OK);
        CHECK(stats(I.p).saturation_mask & BIT22);
        // warmup 成功时连同累计值一起归零（TW7F-B12）
        MiyuraWarmupInput w = warm_of(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 1, nullptr), MIYURA_OK);
        MiyuraFrameStats z = stats(I.p);
        CHECK_EQ(z.saturation_mask & BIT22, 0u);
        CHECK_EQ(fb(z.time_dropped_total_ref_frames), fb(0.0f));
    }
    // 吸收：2^25 + 1.0f == 2^25，累计值不变并置位 22
    {
        Inst I(m);
        Frame f = base_frame(m, 1);
        miyura::testing::preset_time_dropped_total(I.p, bf(0x4c000000u));
        CHECK_EQ(advance(I.p, m, f, 2.0f / 60.0f), MIYURA_OK);
        MiyuraFrameStats s = stats(I.p);
        CHECK_EQ(fb(s.time_dropped_ref_frames), fb(1.0f));
        CHECK_EQ(fb(s.time_dropped_total_ref_frames), 0x4c000000u);
        CHECK(s.saturation_mask & BIT22);
        CHECK_EQ(s.saturation_mask & ~BIT22, 0u);
    }
    // 2^24 + 1.0f：舍入到偶数，同样被吸收
    {
        Inst I(m);
        Frame f = base_frame(m, 1);
        miyura::testing::preset_time_dropped_total(I.p, 16777216.0f);
        CHECK_EQ(advance(I.p, m, f, 2.0f / 60.0f), MIYURA_OK);
        CHECK(stats(I.p).saturation_mask & BIT22);
    }
}

// ==================================================================================：策略 4
namespace {

constexpr uint32_t P2 = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
constexpr uint32_t P4 = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY;

struct Adv {
    MiyuraStatus st;
    uint32_t subs;
    std::vector<uint8_t> out;
    std::vector<MiyuraVec3> pos;
};
Adv advance_out(MiyuraInstance* inst, const Model& m, const Frame& f, float delta, uint8_t pause = 0,
                uint8_t force = 0) {
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraTimeAdvanceInput a = adv_of(f);
    a.pause = pause;
    a.force_teleport_reset = force;
    Adv r;
    r.subs = 0xDEADBEEFu;
    r.st = miyura_advance_time(inst, delta, &a, &o.out, &r.subs);
    r.out = o.bytes();
    r.pos = o.pos;
    return r;
}
std::vector<uint8_t> read_out(MiyuraInstance* inst, const Model& m, std::vector<MiyuraVec3>* pos = nullptr) {
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xCD);
    CHECK_EQ(miyura_read_output(inst, &o.out), MIYURA_OK);
    if (pos) *pos = o.pos;
    return o.bytes();
}

// 摆动夹具：单链两节点，有重力，根固定；首帧以姿态列表重置到偏离平衡位置
Model pendulum(uint32_t policy) {
    Model m = hanging_chain(2, 0.1f);
    m.chains[0].gravity = 0.01f;  // 弱阻尼摆：去掉回复力；速度衰减系数 (1 - r_air) 取 0.05，使末端来回过零
    m.chains[0].stiffness = 0.0f;
    m.chains[0].air_resistance = 0.95f;
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = policy;
    t.ref_frame_rate_hz = 60.0f;
    t.fixed_step_ref_frames = 1.0f;
    t.max_substeps = 4;
    t.teleport_distance_threshold = 0.5f;
    m.finalize();
    return m;
}
Frame pend_frame(const Model& m, uint64_t idx, bool reset) {
    Frame f = make_frame(m, idx, 1.0f);
    f.parents[0] = mat_translate(0.0f, 1.0f, 0.0f);
    if (reset) {
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = {MiyuraResetPose{{0.08f, -0.06f, 0.0f}, {0.0f, 0.0f, 0.0f}}};
    }
    f.finalize();
    return f;
}

int crossings(const std::vector<float>& xs) {
    int n = 0, last = 0;
    for (float x : xs) {
        int sg = (x > 0.0f) ? 1 : (x < 0.0f ? -1 : 0);
        if (sg == 0) continue;
        if (last != 0 && sg != last) ++n;
        last = sg;
    }
    return n;
}

// 以 MiyuraChainDescEx 布局重建模型（档案 2 需要 retention_k）
struct Ex {
    std::vector<MiyuraChainDescEx> chains;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    explicit Ex(const Model& m) {
        chains.resize(m.chains.size());
        for (size_t c = 0; c < m.chains.size(); ++c) {
            std::memset(&chains[c], 0, sizeof chains[c]);
            chains[c].base = m.chains[c];
            chains[c].base.struct_size = sizeof(MiyuraChainDescEx);
            chains[c].retention_k = 128;
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains.data());
        cfg = m.cfg;
        cfg.model = &desc;
        cfg.profile_version = MIYURA_PROFILE_VERSION_2;
    }
};
MiyuraErrorDetail vdetail(const MiyuraInstanceConfig* cfg) {
    MiyuraErrorDetail d{};
    d.struct_size = sizeof d;
    miyura_validate_config(cfg, &d);
    return d;
}

}  // namespace

// ---------------------------------------------------------------------------------------------- 验收 1
TEST(w7f_policy4_pendulum_constant_delay) {
    for (uint32_t policy : {P4, P2}) {
        Model m = pendulum(policy);
        Inst I(m);
        std::vector<MiyuraVec3> cur;
        std::vector<uint8_t> prev_state = read_out(I.p, m);  // 最新子步之前的子步输出 s_{m-1}
        std::vector<float> out_x, s_x;
        int zero_alpha = 0;
        for (int i = 1; i <= 240; ++i) {
            Frame f = pend_frame(m, static_cast<uint64_t>(i), i == 1);
            Adv r = advance_out(I.p, m, f, bf(0x3c088889u));
            CHECK_EQ(r.st, MIYURA_OK);
            std::vector<uint8_t> now = read_out(I.p, m, &cur);
            if (i == 1) {
                // 显式重置（特殊零子步重置）：两种策略都输出最新状态
                CHECK(r.out == now);
                s_x.push_back(cur[1].x);
            } else if (r.subs == 1) {
                // α == 0 的稳态调用：s_m = now，s_{m-1} = prev_state
                ++zero_alpha;
                if (policy == P4) CHECK(r.out == prev_state);
                else CHECK(r.out == now);
                s_x.push_back(cur[1].x);
            } else {
                // α == 0.5、n == 0：s_{m-1} 与 s_m 之间按 α 插值
                CHECK_EQ(r.subs, 0u);
            }
            out_x.push_back(r.pos[1].x);            if (r.subs >= 1) prev_state = now;
        }
        CHECK(zero_alpha >= 100);
        const int cs = crossings(s_x), co = crossings(out_x);
        CHECK(cs > 0);        if (policy == P4) {
            CHECK_EQ(co, cs);
        } else {
            std::printf("[report] policy 2 crossings: out %d, s_m %d\n", co, cs);  // 报告型，不设通过线
        }
    }
}

// ---------------------------------------------------------------------------------------------- 验收 2
TEST(w7f_policy4_matches_policy2_state) {
    Model m2 = pendulum(P2), m4 = pendulum(P4);
    Inst A(m2), B(m4);
    const float d05 = bf(0x3c088889u), d10 = bf(0x3c888889u);  // Δref = 0.5f、1.0f
    float acc = 0.0f;  // 镜像累加器（每次调用 n <= 1）
    int b_cases = 0;
    for (int i = 1; i <= 60; ++i) {
        const bool reset = (i == 1 || i == 23);
        const uint8_t pause = (i == 31) ? 1 : 0;
        const uint8_t force = (i == 44) ? 1 : 0;
        const float delta = (i % 3 == 0) ? d10 : d05;
        Frame f2 = pend_frame(m2, static_cast<uint64_t>(i), reset);
        Frame f4 = pend_frame(m4, static_cast<uint64_t>(i), reset);
        std::vector<uint8_t> prev4 = read_out(B.p, m4);
        Adv a = advance_out(A.p, m2, f2, delta, pause, force);
        Adv b = advance_out(B.p, m4, f4, delta, pause, force);
        CHECK_EQ(a.st, MIYURA_OK);
        CHECK_EQ(b.st, MIYURA_OK);
        CHECK_EQ(a.subs, b.subs);
        // 状态块逐位相同；配置摘要按规格编码策略值，两者必然不同，比较时除外
        CHECK_EQ(A.p->state_bytes, B.p->state_bytes);
        const uint32_t cd = A.p->layout.config_digest;
        CHECK(std::memcmp(A.p->state, B.p->state, cd) == 0);
        CHECK(std::memcmp(A.p->state + cd + 32, B.p->state + cd + 32, A.p->state_bytes - cd - 32) == 0);
        MiyuraFrameStats sa = stats(A.p), sb = stats(B.p);
        CHECK(std::memcmp(&sa, &sb, sizeof sa) == 0);
        // 镜像判定 (b)：稳态、本次恰一个子步、α == 0
        bool steady = false;
        if (force) {
            acc = 0.0f;
        } else if (pause) {
            if (reset) acc = 0.0f;
        } else {
            const float raw = acc + ((delta == d10) ? 1.0f : 0.5f);
            const uint32_t n = (raw >= 1.0f) ? 1u : 0u;
            if (n == 0 && reset) {
                acc = 0.0f;
            } else {
                acc = raw - static_cast<float>(n);
                steady = !reset;
            }
        }
        const bool case_b = steady && acc == 0.0f && a.subs == 1;
        if (case_b) {
            ++b_cases;
            CHECK(b.out == prev4);  // 上一子步快照（每次调用 n <= 1）
            CHECK(!(a.out == b.out));
        } else {
            CHECK(a.out == b.out);
        }
    }
    CHECK(b_cases >= 10);
}

// ---------------------------------------------------------------------------------------------- 验收 3
TEST(w7f_policy4_validation) {
    auto run = [](uint32_t policy, void (*mut)(MiyuraTimeAdapterConfig&)) {
        Model m = pendulum(policy);
        mut(m.cfg.time_adapter);
        m.finalize();
        return vdetail(&m.cfg);
    };
    void (*muts[])(MiyuraTimeAdapterConfig&) = {
        [](MiyuraTimeAdapterConfig&) {},
        [](MiyuraTimeAdapterConfig& t) { t.max_variable_step_ref_frames = 1.0f; },
        [](MiyuraTimeAdapterConfig& t) { t.fixed_step_ref_frames = 0.0f; },
        [](MiyuraTimeAdapterConfig& t) { t.fixed_step_ref_frames = -1.0f; },
        [](MiyuraTimeAdapterConfig& t) { t.max_substeps = 0; },
        [](MiyuraTimeAdapterConfig& t) { t.max_substeps = 65; },
        [](MiyuraTimeAdapterConfig& t) { t.ref_frame_rate_hz = 0.0f; },
        [](MiyuraTimeAdapterConfig& t) { t.teleport_distance_threshold = -1.0f; },
        [](MiyuraTimeAdapterConfig& t) { t.teleport_angle_threshold_rad = 4.0f; },
    };
    for (auto mut : muts) {
        MiyuraErrorDetail d2 = run(P2, mut), d4 = run(P4, mut);
        CHECK_EQ(d4.status, d2.status);
        CHECK_EQ(d4.field_code, d2.field_code);
    }
    CHECK_EQ(run(P4, muts[0]).status, MIYURA_OK);
    CHECK(run(P4, muts[1]).status != MIYURA_OK);
    // 未知枚举
    {
        MiyuraErrorDetail d = run(5u, muts[0]);
        CHECK_EQ(d.status, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        CHECK_EQ(d.field_code, static_cast<uint32_t>(MIYURA_FIELD_TA_POLICY));
    }
    // 行为档案 2：fixed_step_ref_frames 须在栅格上
    {
        Model m = hanging_chain(2, 10.0f);
        m.chains[0].gravity = 0.0f;
        m.chains[0].stiffness = 0.0f;
        MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
        t.policy = P4;
        t.ref_frame_rate_hz = 30.0f;
        t.fixed_step_ref_frames = 0.3f;
        t.max_substeps = 4;
        m.finalize();
        std::unique_ptr<Ex> e(new Ex(m));
        MiyuraErrorDetail d = vdetail(&e->cfg);
        CHECK_EQ(d.status, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(d.field_code, static_cast<uint32_t>(MIYURA_FIELD_TA_FIXED_STEP_REF_FRAMES));
        MiyuraInstance* p = nullptr;
        CHECK_EQ(miyura_create(&e->cfg, &p), MIYURA_ERR_INVALID_DOMAIN);
        CHECK(p == nullptr);
        e->cfg.time_adapter.fixed_step_ref_frames = 0.5f;
        CHECK_EQ(vdetail(&e->cfg).status, MIYURA_OK);
    }
}

TFW_MAIN()
