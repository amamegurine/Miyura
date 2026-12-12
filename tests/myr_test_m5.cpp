// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M5：时间适配层（(1)）。全部经公开 C ABI。
// 为使子步数可手算，多数用例取 ref_frame_rate_hz = 64（2 的幂）与 k/64 形式的 delta（单精度精确可表示）；
// 另有一例用 60 Hz，期望值按规格的单精度算式在测试侧镜像计算。
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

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

Model tmodel(uint32_t policy, float rate = 64.0f, float fixed = 1.0f, uint32_t maxs = 4, float maxvar = 0.0f,
             float tdist = 0.0f, float tang = 0.0f) {
    Model m = hanging_chain(4, 0.1f);
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = policy;
    if (policy != MIYURA_TIME_POLICY_MANUAL_ONLY) {
        t.ref_frame_rate_hz = rate;
        t.fixed_step_ref_frames = fixed;
        t.max_substeps = maxs;
        t.max_variable_step_ref_frames = maxvar;
        t.teleport_distance_threshold = tdist;
        t.teleport_angle_threshold_rad = tang;
    }
    m.finalize();
    return m;
}
Model manual_model() { return tmodel(MIYURA_TIME_POLICY_MANUAL_ONLY); }
Model fixed_model(float tdist = 0.0f, float tang = 0.0f) {
    return tmodel(MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP, 64.0f, 1.0f, 4, 0.0f, tdist, tang);
}

Frame base_frame(const Model& m, uint64_t idx, float wind = 0.3f, float force = 0.0f) {
    Frame f = make_frame(m, idx, 1.0f);
    for (size_t k = 0; k < f.parents.size(); ++k) f.parents[k] = mat_translate(0.2f * static_cast<float>(k), 1.0f, 0.0f);
    f.in.role_wind = v3(wind, 0.0f, 0.5f * wind);
    for (size_t c = 0; c < m.chains.size(); ++c)
        if (force != 0.0f) f.forces[c].assign(m.chains[c].node_count - 1, v3(force, 0.0f, 0.0f));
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

constexpr uint32_t SENT = 0xDEADBEEFu;

struct AdvRes {
    MiyuraStatus st;
    uint32_t subs;
    std::vector<uint8_t> out;
};

AdvRes advance(MiyuraInstance* inst, const Model& m, const Frame& f, float delta, uint8_t pause = 0, uint8_t skip = 0,
               uint8_t force = 0) {
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraTimeAdvanceInput a = adv_of(f);
    a.pause = pause;
    a.skip = skip;
    a.force_teleport_reset = force;
    AdvRes r;
    r.subs = SENT;
    r.st = miyura_advance_time(inst, delta, &a, &o.out, &r.subs);
    r.out = o.bytes();
    return r;
}

std::vector<uint8_t> read_out(MiyuraInstance* inst, const Model& m) {
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xCD);
    CHECK_EQ(miyura_read_output(inst, &o.out), MIYURA_OK);
    return o.bytes();
}

MiyuraStatus step(MiyuraInstance* inst, const Model& m, Frame& f, uint64_t idx, float dt, uint8_t pause = 0,
                  uint8_t reset_all = 0) {
    Output o(total_nodes(m), total_terminals(m));
    f.in.frame_index = idx;
    f.in.dt = dt;
    f.in.pause = pause;
    for (auto& c : f.ctl) c.reset_mode = reset_all;
    MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
    for (auto& c : f.ctl) c.reset_mode = 0;
    return st;
}

bool same(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b) {
    long w;
    return tfw::bytes_equal(a, b, &w);
}

// 规格单精度镜像：返回 n 与 acc_next
void mirror(float acc, float delta, float rate, float h, uint32_t maxs, uint32_t* n_out, float* acc_out) {
    float cap = static_cast<float>(maxs) * h;
    float dref = delta * rate;
    float raw = acc + dref;
    float work = raw > cap ? cap : raw;
    float q = work / h;
    uint32_t n = static_cast<uint32_t>(q);
    if (n > maxs) n = maxs;
    float nh = static_cast<float>(n) * h;
    float nx = work - nh;
    if (nx < 0.0f) nx = 0.0f;
    if (nx >= h && n < maxs) {
        ++n;
        float t = nx - h;
        nx = t > 0.0f ? t : 0.0f;
    } else if (nx >= h && n == maxs) {
        nx = 0.0f;
    }
    *n_out = n;
    *acc_out = nx;
}

MiyuraMat4x4 lerp_mat(float ab, float a, const MiyuraMat4x4& p, const MiyuraMat4x4& c) {
    MiyuraMat4x4 r{};
    for (int j = 0; j < 12; ++j) {
        float t0 = ab * p.m[j];
        float t1 = a * c.m[j];
        r.m[j] = t0 + t1;
    }
    r.m[12] = 0.0f; r.m[13] = 0.0f; r.m[14] = 0.0f; r.m[15] = 1.0f;
    return r;
}

}  // namespace

// ---------------------------------------------------------------------------------------------- 入口门禁
TEST(m5_entry_manual_only_rejected) {
    Model m = manual_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    for (uint8_t skip : {0, 1, 2}) {
        AdvRes r = advance(I.p, m, f, 1.0f / 64.0f, 0, skip);
        CHECK_EQ(r.st, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(r.subs, SENT);
    }
}

TEST(m5_entry_skip_and_delta_domain) {
    Model m = fixed_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    // 先步进出非平凡状态
    AdvRes r0 = advance(I.p, m, f, 1.0f / 64.0f);
    CHECK_EQ(r0.st, MIYURA_OK);
    CHECK_EQ(r0.subs, 1u);
    std::vector<uint8_t> before = read_out(I.p, m);
    // skip == 1：输出为 read_output，子步 0，状态不变；delta 非法也不校验
    AdvRes r1 = advance(I.p, m, f, -5.0f, 0, 1);
    CHECK_EQ(r1.st, MIYURA_OK);
    CHECK_EQ(r1.subs, 0u);
    CHECK(same(r1.out, before));
    CHECK(same(read_out(I.p, m), before));
    // skip == 2 非法枚举
    AdvRes r2 = advance(I.p, m, f, 0.0f, 0, 2);
    CHECK_EQ(r2.st, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    // 负数 / NaN / Inf（非有限）：INVALID_DOMAIN，不写输出
    const float bad[] = {-1.0f, -1e-30f, std::nanf(""), INFINITY};
    for (float d : bad) {
        AdvRes r = advance(I.p, m, f, d);
        CHECK_EQ(r.st, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(r.subs, SENT);
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        CHECK(same(r.out, o.bytes()));
        CHECK(same(read_out(I.p, m), before));
    }
}

TEST(m5_entry_negative_zero_equals_positive_zero) {
    Model m = fixed_model();
    Inst A(m);
    Inst B(m);
    Frame f = base_frame(m, 1);
    CHECK_EQ(advance(A.p, m, f, 1.5f / 64.0f).st, MIYURA_OK);
    CHECK_EQ(advance(B.p, m, f, 1.5f / 64.0f).st, MIYURA_OK);
    AdvRes ra = advance(A.p, m, f, -0.0f);
    AdvRes rb = advance(B.p, m, f, 0.0f);
    CHECK_EQ(ra.st, MIYURA_OK);
    CHECK_EQ(rb.st, MIYURA_OK);
    CHECK_EQ(ra.subs, rb.subs);
    CHECK(same(ra.out, rb.out));
    CHECK(same(read_out(A.p, m), read_out(B.p, m)));
    // 之后的累加器也相同：同一 delta 继续推进得到相同子步数与输出
    AdvRes sa = advance(A.p, m, f, 0.5f / 64.0f);
    AdvRes sb = advance(B.p, m, f, 0.5f / 64.0f);
    CHECK_EQ(sa.subs, sb.subs);
    CHECK(same(sa.out, sb.out));
}

// ---------------------------------------------------------------------------------------------- 子步数
TEST(m5_c7_12_substep_counts_64hz) {
    Model m = fixed_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    struct Step { float d; uint32_t n; };  // d 以 1/64 s 为单位
    // acc: 0 -> .5(0 步) -> 0(1 步) -> 0(3 步) -> 0(4 步，钳制丢弃) -> .5(2 步) -> .25(1 步) -> 0(4 步) -> 0(0 步)
    const Step seq[] = {{0.5f, 0}, {0.5f, 1}, {3.0f, 3}, {64.0f, 4}, {2.5f, 2}, {0.75f, 1}, {4.75f, 4}, {0.0f, 0}};
    float acc = 0.0f;
    for (const Step& s : seq) {
        float delta = s.d / 64.0f;
        uint32_t mn;
        float macc;
        mirror(acc, delta, 64.0f, 1.0f, 4, &mn, &macc);
        AdvRes r = advance(I.p, m, f, delta);
        CHECK_EQ(r.st, MIYURA_OK);
        CHECK_EQ(r.subs, s.n);
        CHECK_EQ(mn, s.n);
        acc = macc;
    }
}

TEST(m5_c7_12_overlimit_clamp_discards_backlog) {
    Model m = fixed_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    AdvRes r = advance(I.p, m, f, 1.0f);  // 64 参考帧 -> 钳制到 cap = 4
    CHECK_EQ(r.st, MIYURA_OK);
    CHECK_EQ(r.subs, 4u);
    AdvRes z = advance(I.p, m, f, 0.0f);  // 积压已丢弃：无子步
    CHECK_EQ(z.subs, 0u);
    // 余量 .75 + 加 .5 -> 1.25，4 步前先放入 3.5：n = 3 余 .5；再加 3.75 -> 4.25 -> 4 步，余量 .25 < h
    AdvRes a = advance(I.p, m, f, 3.5f / 64.0f);
    CHECK_EQ(a.subs, 3u);
    AdvRes b = advance(I.p, m, f, 3.75f / 64.0f);  // 0.5 + 3.75 = 4.25 > cap -> work = 4，n = 4，余量 0
    CHECK_EQ(b.subs, 4u);
    AdvRes c = advance(I.p, m, f, 0.0f);
    CHECK_EQ(c.subs, 0u);
}

TEST(m5_c7_12_60hz_matches_mirror) {
    Model m = tmodel(MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP, 60.0f, 1.0f, 4);
    Inst I(m);
    Frame f = base_frame(m, 1);
    const float ds[] = {1.0f / 120.0f, 1.0f / 120.0f, 3.0f / 60.0f, 1.0f / 60.0f, 0.0166f, 0.05f, 1.0f, 0.001f};
    float acc = 0.0f;
    for (float d : ds) {
        uint32_t mn;
        float macc;
        mirror(acc, d, 60.0f, 1.0f, 4, &mn, &macc);
        AdvRes r = advance(I.p, m, f, d);
        CHECK_EQ(r.st, MIYURA_OK);
        CHECK_EQ(r.subs, mn);
        acc = macc;
    }
}

// ---------------------------------------------------------------------------------------------- 与 miyura_step 等价
TEST(m5_equals_manual_steps_when_whole_multiples) {
    Model ma = fixed_model(), mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1, 0.3f, 0.8f);
    Frame g = base_frame(mb, 1, 0.3f, 0.8f);
    uint64_t idx = 0;
    const uint32_t ns[] = {3, 1, 2, 4};
    for (uint32_t n : ns) {
        AdvRes r = advance(A.p, ma, f, static_cast<float>(n) / 64.0f);
        CHECK_EQ(r.st, MIYURA_OK);
        CHECK_EQ(r.subs, n);
        for (uint32_t k = 0; k < n; ++k) CHECK_EQ(step(B.p, mb, g, ++idx, 1.0f), MIYURA_OK);
        std::vector<uint8_t> ob = read_out(B.p, mb);
        CHECK(same(read_out(A.p, ma), ob));
        CHECK(same(r.out, ob));  // 余量 0：直接拷贝当前输出
    }
}

// ---------------------------------------------------------------------------------------------- 插值输出
TEST(m5_interp_output_formula_bitwise) {
    Model m = fixed_model();
    Inst I(m);
    Frame f = base_frame(m, 1);
    CHECK_EQ(advance(I.p, m, f, 1.0f / 64.0f).st, MIYURA_OK);
    f.in.role_wind = v3(0.9f, 0.1f, -0.4f);
    std::vector<uint8_t> pre = read_out(I.p, m);  // n == 1 时即插值快照
    AdvRes r = advance(I.p, m, f, 1.5f / 64.0f);  // acc = 1.5 -> n = 1，余量 .5，alpha = .5
    CHECK_EQ(r.st, MIYURA_OK);
    CHECK_EQ(r.subs, 1u);
    std::vector<uint8_t> cur = read_out(I.p, m);
    CHECK(!same(pre, cur));
    CHECK(!same(r.out, cur));
    const uint32_t N = total_nodes(m), T = total_terminals(m);
    // 把字节流还原为输出
    auto unpack = [&](const std::vector<uint8_t>& b, Output& o) {
        size_t off = 0;
        std::memcpy(o.pos.data(), &b[off], N * sizeof(MiyuraVec3)); off += N * sizeof(MiyuraVec3);
        std::memcpy(o.mu.data(), &b[off], N * sizeof(MiyuraMat4x4)); off += N * sizeof(MiyuraMat4x4);
        std::memcpy(o.ms.data(), &b[off], N * sizeof(MiyuraMat4x4)); off += N * sizeof(MiyuraMat4x4);
        if (T) { std::memcpy(o.tu.data(), &b[off], T * sizeof(MiyuraMat4x4)); off += T * sizeof(MiyuraMat4x4); }
        if (T) { std::memcpy(o.ts.data(), &b[off], T * sizeof(MiyuraMat4x4)); }
    };
    Output P(N, T), C(N, T), R(N, T);
    unpack(pre, P);
    unpack(cur, C);
    unpack(r.out, R);
    const float alpha = 0.5f, ab = 1.0f - alpha;
    for (uint32_t i = 0; i < N; ++i) {
        float t0 = ab * P.pos[i].x, t1 = alpha * C.pos[i].x;
        CHECK_BITS(R.pos[i].x, t0 + t1);
        t0 = ab * P.pos[i].y; t1 = alpha * C.pos[i].y;
        CHECK_BITS(R.pos[i].y, t0 + t1);
        t0 = ab * P.pos[i].z; t1 = alpha * C.pos[i].z;
        CHECK_BITS(R.pos[i].z, t0 + t1);
        MiyuraMat4x4 e = lerp_mat(ab, alpha, P.mu[i], C.mu[i]);
        MiyuraMat4x4 es = lerp_mat(ab, alpha, P.ms[i], C.ms[i]);
        CHECK(std::memcmp(e.m, R.mu[i].m, sizeof e.m) == 0);
        CHECK(std::memcmp(es.m, R.ms[i].m, sizeof es.m) == 0);
    }
    for (uint32_t i = 0; i < T; ++i) {
        MiyuraMat4x4 e = lerp_mat(ab, alpha, P.tu[i], C.tu[i]);
        CHECK(std::memcmp(e.m, R.tu[i].m, sizeof e.m) == 0);
    }
    // 节点位置中至少有一个分量严格介于快照与当前之间
    bool strictly_between = false;
    for (uint32_t i = 1; i < N; ++i) {
        float a = P.pos[i].x, b = C.pos[i].x, x = R.pos[i].x;
        if (a != b && ((x > a && x < b) || (x < a && x > b))) strictly_between = true;
    }
    CHECK(strictly_between);
}

// ---------------------------------------------------------------------------------------------- 瞬移
// 瞬移：与“dt = 0、全链 reset_mode = 1（无列表重置）”的单步等价
static void teleport_case(Model ma, uint8_t force, const MiyuraMat4x4& jump, bool expect_teleport) {
    Model mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1);
    Frame g = base_frame(mb, 1);
    // 第 1 次调用：无历史父变换，不判瞬移；恰一个子步
    AdvRes r0 = advance(A.p, ma, f, 1.0f / 64.0f);
    CHECK_EQ(r0.st, MIYURA_OK);
    CHECK_EQ(r0.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 1, 1.0f), MIYURA_OK);
    CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
    // 第 2 次调用：父变换跳变
    f.parents[0] = jump;
    g.parents[0] = jump;
    AdvRes r1 = advance(A.p, ma, f, 1.0f / 64.0f, 0, 0, force);
    CHECK_EQ(r1.st, MIYURA_OK);
    CHECK_EQ(r1.subs, 1u);
    if (expect_teleport) CHECK_EQ(step(B.p, mb, g, 2, 0.0f, 0, 1), MIYURA_OK);
    else CHECK_EQ(step(B.p, mb, g, 2, 1.0f, 0, 0), MIYURA_OK);
    std::vector<uint8_t> ob = read_out(B.p, mb);
    CHECK(same(read_out(A.p, ma), ob));
    CHECK(same(r1.out, ob));
    // 瞬移清零累加器：随后 0.5 参考帧不会凑出子步；非瞬移（余量 0）同样无子步
    AdvRes r2 = advance(A.p, ma, f, 0.5f / 64.0f);
    CHECK_EQ(r2.subs, 0u);
}

TEST(m5_c7_12_teleport_translation) {
    teleport_case(fixed_model(5.0f, 0.0f), 0, mat_translate(0.0f, 11.0f, 0.0f), true);
}
TEST(m5_c7_12_teleport_translation_below_threshold) {
    teleport_case(fixed_model(5.0f, 0.0f), 0, mat_translate(0.0f, 2.0f, 0.0f), false);
}
TEST(m5_c7_12_teleport_rotation) {
    teleport_case(fixed_model(0.0f, 0.5f), 0, mat_rot_z(1.0, 0.0f, 1.0f, 0.0f), true);
}
TEST(m5_c7_12_teleport_rotation_below_threshold) {
    teleport_case(fixed_model(0.0f, 0.5f), 0, mat_rot_z(0.1, 0.0f, 1.0f, 0.0f), false);
}
TEST(m5_c7_12_force_teleport_reset) {
    // 无阈值，父变换不变，force_teleport_reset = 1 仍判瞬移
    teleport_case(fixed_model(), 1, mat_translate(0.0f, 1.0f, 0.0f), true);
}
TEST(m5_c7_12_no_thresholds_no_teleport) {
    teleport_case(fixed_model(), 0, mat_translate(0.0f, 100.0f, 0.0f), false);
}

// ---------------------------------------------------------------------------------------------- 暂停
TEST(m5_pause_keeps_accumulator) {
    Model ma = fixed_model(), mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1);
    Frame g = base_frame(mb, 1);
    AdvRes r0 = advance(A.p, ma, f, 0.5f / 64.0f);  // 余量 .5，无子步
    CHECK_EQ(r0.subs, 0u);
    AdvRes r1 = advance(A.p, ma, f, 5.0f / 64.0f, 1);  // 暂停：恰 1 个步进，累加器不变
    CHECK_EQ(r1.st, MIYURA_OK);
    CHECK_EQ(r1.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 1, 0.0f, 1), MIYURA_OK);
    CHECK(same(r1.out, read_out(B.p, mb)));
    AdvRes r2 = advance(A.p, ma, f, 0.5f / 64.0f);  // .5 + .5 = 1.0 -> 1 步（若累加器被清则 0 步）
    CHECK_EQ(r2.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 2, 1.0f), MIYURA_OK);
    CHECK(same(r2.out, read_out(B.p, mb)));
    CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
}

TEST(m5_pause_with_reset_clears_accumulator) {
    Model ma = fixed_model();
    Inst A(ma);
    Frame f = base_frame(ma, 1);
    CHECK_EQ(advance(A.p, ma, f, 0.5f / 64.0f).subs, 0u);
    f.ctl[0].reset_mode = 1;
    AdvRes r1 = advance(A.p, ma, f, 5.0f / 64.0f, 1);
    CHECK_EQ(r1.subs, 1u);
    f.ctl[0].reset_mode = 0;
    AdvRes r2 = advance(A.p, ma, f, 0.5f / 64.0f);  // 累加器已归零：.5 -> 无子步
    CHECK_EQ(r2.subs, 0u);
}

TEST(m5_zero_substep_reset_runs_one_step) {
    Model ma = fixed_model(), mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1);
    Frame g = base_frame(mb, 1);
    CHECK_EQ(advance(A.p, ma, f, 1.0f / 64.0f).subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 1, 1.0f), MIYURA_OK);
    f.ctl[0].reset_mode = 1;
    AdvRes r = advance(A.p, ma, f, 0.5f / 64.0f);  // n == 0 且有重置：dt = 0 的 1 次步进
    CHECK_EQ(r.st, MIYURA_OK);
    CHECK_EQ(r.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 2, 0.0f, 0, 1), MIYURA_OK);
    CHECK(same(r.out, read_out(B.p, mb)));
    f.ctl[0].reset_mode = 0;
    CHECK_EQ(advance(A.p, ma, f, 0.5f / 64.0f).subs, 0u);  // 累加器已归零
}

TEST(m5_reset_only_first_substep) {
    // k == 0 保留 reset_mode，k >= 1 置 0：与 [reset 步, 普通步, 普通步] 的手工序列一致
    Model ma = fixed_model(), mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1, 0.3f, 0.5f);
    Frame g = base_frame(mb, 1, 0.3f, 0.5f);
    CHECK_EQ(advance(A.p, ma, f, 1.0f / 64.0f).subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 1, 1.0f), MIYURA_OK);
    f.ctl[0].reset_mode = 1;
    AdvRes r = advance(A.p, ma, f, 3.0f / 64.0f);
    CHECK_EQ(r.subs, 3u);
    CHECK_EQ(step(B.p, mb, g, 2, 1.0f, 0, 1), MIYURA_OK);
    CHECK_EQ(step(B.p, mb, g, 3, 1.0f), MIYURA_OK);
    CHECK_EQ(step(B.p, mb, g, 4, 1.0f), MIYURA_OK);
    CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
    CHECK(same(r.out, read_out(B.p, mb)));  // any_reset：直接拷贝
}

// ---------------------------------------------------------------------------------------------- 策略 3
TEST(m5_variable_direct_clamps_and_small_dt) {
    Model ma = tmodel(MIYURA_TIME_POLICY_VARIABLE_DIRECT, 64.0f, 0.0f, 1, 2.0f);
    Model mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1, 0.3f, 0.2f);
    Frame g = base_frame(mb, 1, 0.3f, 0.2f);
    const struct { float delta; float dt; } seq[] = {
        {1.0f / 64.0f, 1.0f},   // 正常
        {10.0f / 64.0f, 2.0f},  // 钳制到 2
        {0.25f / 64.0f, 0.25f}, // 小于 1
        {1.0f, 2.0f},
        {0.0f, 0.0f},
        {-0.0f, 0.0f},
    };
    uint64_t idx = 0;
    for (auto& s : seq) {
        AdvRes r = advance(A.p, ma, f, s.delta);
        CHECK_EQ(r.st, MIYURA_OK);
        CHECK_EQ(r.subs, 1u);
        CHECK_EQ(step(B.p, mb, g, ++idx, s.dt), MIYURA_OK);
        CHECK(same(r.out, read_out(B.p, mb)));
        CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
    }
}

TEST(m5_variable_direct_pause_and_teleport) {
    Model ma = tmodel(MIYURA_TIME_POLICY_VARIABLE_DIRECT, 64.0f, 0.0f, 1, 2.0f, 5.0f, 0.0f);
    Model mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1);
    Frame g = base_frame(mb, 1);
    CHECK_EQ(advance(A.p, ma, f, 1.0f / 64.0f).subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 1, 1.0f), MIYURA_OK);
    AdvRes p = advance(A.p, ma, f, 1.0f / 64.0f, 1);
    CHECK_EQ(p.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 2, 0.0f, 1), MIYURA_OK);
    CHECK(same(p.out, read_out(B.p, mb)));
    f.parents[0] = mat_translate(0.0f, 20.0f, 0.0f);
    g.parents[0] = f.parents[0];
    AdvRes t = advance(A.p, ma, f, 1.0f / 64.0f);
    CHECK_EQ(t.subs, 1u);
    CHECK_EQ(step(B.p, mb, g, 3, 0.0f, 0, 1), MIYURA_OK);
    CHECK(same(t.out, read_out(B.p, mb)));
}

// ---------------------------------------------------------------------------------------------- 延迟预热
static void deferred_vs_immediate(float force, uint32_t rounds, float delta, uint32_t expect_n) {
    Model ma = fixed_model(), mb = fixed_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1, 0.3f, force);
    Frame g = base_frame(mb, 1, 0.3f, force);
    CHECK_EQ(miyura_set_deferred_warmup(A.p, static_cast<int32_t>(rounds)), MIYURA_OK);
    AdvRes ra = advance(A.p, ma, f, delta);
    CHECK_EQ(ra.st, MIYURA_OK);
    CHECK_EQ(ra.subs, expect_n);  // 不计预热轮数
    int32_t cnt = -1;
    CHECK_EQ(miyura_get_deferred_warmup(A.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 0);
    MiyuraWarmupInput w = warm_of(g);
    CHECK_EQ(miyura_warmup(B.p, &w, rounds, nullptr), MIYURA_OK);
    AdvRes rb = advance(B.p, mb, g, delta);
    CHECK_EQ(rb.st, MIYURA_OK);
    CHECK_EQ(rb.subs, expect_n);
    CHECK(same(ra.out, rb.out));
    CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
    // 再次调用不重复预热
    AdvRes sa = advance(A.p, ma, f, delta);
    AdvRes sb = advance(B.p, mb, g, delta);
    CHECK_EQ(sa.subs, sb.subs);
    CHECK(same(sa.out, sb.out));
    CHECK(same(read_out(A.p, ma), read_out(B.p, mb)));
}

TEST(m5_c7_13_deferred_warmup_equals_immediate) { deferred_vs_immediate(0.0f, 3, 2.0f / 64.0f, 2); }
TEST(m5_c4_10_deferred_warmup_with_force_three_substeps) { deferred_vs_immediate(0.8f, 2, 3.0f / 64.0f, 3); }

TEST(m5_c4_10_force_applied_every_substep) {
    // 与“仅首个子步施加外力”的手工序列不同（规格：每个子步重新载入外力）
    Model ma = fixed_model(), mb = manual_model();
    Inst A(ma);
    Inst B(mb);
    Frame f = base_frame(ma, 1, 0.0f, 0.8f);
    Frame g = base_frame(mb, 1, 0.0f, 0.8f);
    AdvRes r = advance(A.p, ma, f, 3.0f / 64.0f);
    CHECK_EQ(r.subs, 3u);
    Frame g0 = base_frame(mb, 1, 0.0f, 0.0f);
    CHECK_EQ(step(B.p, mb, g, 1, 1.0f), MIYURA_OK);
    CHECK_EQ(step(B.p, mb, g0, 2, 1.0f), MIYURA_OK);
    CHECK_EQ(step(B.p, mb, g0, 3, 1.0f), MIYURA_OK);
    CHECK(!same(read_out(A.p, ma), read_out(B.p, mb)));
}

TEST(m5_c7_13_rollback_on_non_finite_keeps_deferred_and_outputs) {
    Model ma = fixed_model();
    Inst A(ma);
    Frame f = base_frame(ma, 1);
    CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
    std::vector<uint8_t> before = read_out(A.p, ma);
    AdvRes r = advance(A.p, ma, f, 3.0e38f);  // delta 有限，delta * 64 溢出为 +Inf
    CHECK_EQ(r.st, MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK_EQ(r.subs, SENT);
    Output o(total_nodes(ma), total_terminals(ma));
    o.fill(0xAB);
    CHECK(same(r.out, o.bytes()));
    int32_t cnt = -1;
    CHECK_EQ(miyura_get_deferred_warmup(A.p, &cnt), MIYURA_OK);
    CHECK_EQ(cnt, 3);
    CHECK(same(read_out(A.p, ma), before));
    // 策略 3 同理
    Model mv = tmodel(MIYURA_TIME_POLICY_VARIABLE_DIRECT, 64.0f, 0.0f, 1, 2.0f);
    Inst V(mv);
    AdvRes rv = advance(V.p, mv, f, 3.0e38f);
    CHECK_EQ(rv.st, MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK_EQ(rv.subs, SENT);
}

// ---------------------------------------------------------------------------------------------- 确定性
TEST(m5_run_twice_identical) {
    auto run = []() {
        Model m = fixed_model(5.0f, 0.5f);
        Inst I(m);
        Frame f = base_frame(m, 1, 0.3f, 0.2f);
        std::vector<uint8_t> all;
        CHECK_EQ(miyura_set_deferred_warmup(I.p, 2), MIYURA_OK);
        const float ds[] = {0.7f / 64.0f, 1.3f / 64.0f, 2.2f / 64.0f, 0.0f, 9.0f / 64.0f, 0.016f, 1.0f};
        int i = 0;
        for (float d : ds) {
            if (i == 3) f.parents[0] = mat_translate(0.0f, 30.0f, 0.0f);
            if (i == 4) f.ctl[0].reset_mode = 1;
            if (i == 5) f.ctl[0].reset_mode = 0;
            AdvRes r = advance(I.p, m, f, d, i == 5 ? 1 : 0);
            all.push_back(static_cast<uint8_t>(r.st));
            all.insert(all.end(), reinterpret_cast<uint8_t*>(&r.subs), reinterpret_cast<uint8_t*>(&r.subs) + 4);
            all.insert(all.end(), r.out.begin(), r.out.end());
            ++i;
        }
        return all;
    };
    long where;
    CHECK(tfw::run_twice_identical(run, &where));
}

TFW_MAIN()
