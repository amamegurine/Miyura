// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参考值全部来自规格推出的精确等价（静态参数对照）或测试侧独立按公式逐步计算的 oracle，不使用 libm 超越函数。
// 的 X2 部分待 X2 落地后补测；此处以夹具扩展验证排列无关。
#include <cstdint>
#include <cstring>
#include <vector>

#include "r4_alloc.h"
#include "myr_r4_common.h"

// 按编号 / 版本升序（X4 有版本 1/2/3，同编号按版本严格升序）
static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace r4;
using miyura::ext::K1View;
using miyura::ext::PT_F1;
using miyura::ext::PT_K1;

namespace {

constexpr uint32_t X1 = 1u;
constexpr uint32_t F_RA = 0x80000021u;  // 全 12 点调用序列记录夹具（参数块 4 字节）

Setup mk(const Params* p) {
    Setup s;
    r3::build_base_model(s.m);
    if (p) s.add_ext(X1, *p);
    return s;
}
Params ones() { return x1_block(fill_n(kT, 1.0f), fill_n(kT, 1.0f), fill_n(kT, 1.0f)); }

// 驱动序列：预热、步进、重置、暂停、零步长、策略 2 多子步
Bytes drive(MiyuraInstance* inst, const Model& m) {
    Bytes all;
    auto app = [&](const Bytes& b) { all.insert(all.end(), b.begin(), b.end()); };
    warm(inst, m, 2);
    app(step_n(inst, m, 6));
    {
        Frame f = r3::mkframe(m, completed(inst) + 1, 1.0f);
        f.ctl[1].reset_mode = 1;
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        app(o.bytes());
    }
    {
        Frame f = r3::mkframe(m, completed(inst) + 1, 1.0f);
        f.in.pause = 1;
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
        app(o.bytes());
    }
    app(step_n(inst, m, 1, 0.0f));
    app(r3::advance_out(inst, m, 0, 5.0f / 64.0f, nullptr));
    app(step_n(inst, m, 3));
    app(r3::read_out(inst, m));
    return all;
}
// 两个配置的驱动结果逐位一致且基础区逐字节一致
bool same_behaviour(Setup& a, Setup& b) {
    r3::Inst A(a.config()), B(b.config());
    if (!A.p || !B.p) return false;
    const Bytes x = drive(A.p, a.m), y = drive(B.p, b.m);
    return x == y && base_eq(A.p, B.p);
}
bool differs(Setup& a, Setup& b) {
    r3::Inst A(a.config()), B(b.config());
    return drive(A.p, a.m) != drive(B.p, b.m);
}

size_t find_sgex(const Bytes& b) {
    for (size_t i = 128; i + 4 <= b.size(); ++i)
        if (std::memcmp(b.data() + i, "SGEX", 4) == 0) return i;
    return 0;
}

}  // namespace

// ----------------------------------------------------------------
TEST(cx1_1_neutral_bitwise_vs_disabled_scenario) {
    std::vector<std::pair<uint32_t, Params>> none, all1{{X1, ones()}}, empty{{X1, x1_block({}, {}, {})}},
        only_g{{X1, x1_block({}, {}, fill_n(kT, 1.0f))}};
    World wa(none), wb(all1), wc(empty), wd(only_g);
    ScenarioResult ra, rb, rc, rd;
    r3::Inst A(wa.base.config()), B(wb.base.config()), C(wc.base.config()), D(wd.base.config());
    run_scenario(A.p, wa, &ra);
    run_scenario(B.p, wb, &rb);
    run_scenario(C.p, wc, &rc);
    run_scenario(D.p, wd, &rd);
    CHECK(ra.outs.size() > 60u);
    CHECK(ra.outs == rb.outs && ra.st == rb.st);
    CHECK(ra.outs == rc.outs && ra.st == rc.st);
    CHECK(ra.outs == rd.outs && ra.st == rd.st);
    CHECK(base_eq(A.p, B.p));
    CHECK(base_eq(A.p, C.p));
    CHECK(base_eq(A.p, D.p));
    for (int which = 0; which < 2; ++which) {  // 单数组（刚度 / 阻尼）全 1.0
        std::vector<std::pair<uint32_t, Params>> e{
            {X1, which == 0 ? x1_block(fill_n(kT, 1.0f), {}, {}) : x1_block({}, fill_n(kT, 1.0f), {})}};
        World w(e);
        ScenarioResult r;
        r3::Inst I(w.base.config());
        run_scenario(I.p, w, &r);
        CHECK(r.outs == ra.outs && r.st == ra.st);
        CHECK(base_eq(A.p, I.p));
    }
}

// ----------------------------------------------------------------
TEST(cx1_2_validation_and_location) {
    auto val = [&](const Params& p) {
        Setup s = mk(&p);
        Det d = validate(s.config());
        MiyuraInstance* h = nullptr;
        const MiyuraStatus cr = miyura_create(&s.m.cfg, &h);
        CHECK_EQ(cr, d.st);  // validate 与 create 同码
        if (h) miyura_destroy(h);
        return d;
    };
    const uint32_t T = kT;
    // (i) params_bytes == 12
    CHECK(loc_neg(val(Params{{12u, 0u, 0u}}), MIYURA_ERR_INVALID_STRUCT_SIZE, X1, 0x0001));
    //     块头自洽但长度公式不符
    CHECK(loc_neg(val(Params{{16u, 1u, 0u, 0u}}), MIYURA_ERR_INVALID_STRUCT_SIZE, X1, 0x0001));
    // (ii) 计数非法
    CHECK(loc_neg(val(x1_block(fill_n(T - 1, 1.0f), {}, {})), MIYURA_ERR_INVALID_ARGUMENT, X1, 0x0002));
    CHECK(loc_neg(val(x1_block({}, fill_n(3, 1.0f), {})), MIYURA_ERR_INVALID_ARGUMENT, X1, 0x0003));
    CHECK(loc_neg(val(x1_block({}, {}, fill_n(T + 1, 1.0f))), MIYURA_ERR_INVALID_ARGUMENT, X1, 0x0004));
    // (iii) 阻尼数组第 5 项（j = 4）为 NaN：链 1 节点 2（链长 {4,3,3}，非根数 {3,2,2}）
    {
        std::vector<float> d = fill_n(T, 1.0f);
        d[4] = ff(0x7fc00000u);
        CHECK(loc_is(val(x1_block({}, d, {})), MIYURA_ERR_INVALID_DOMAIN, X1, 0x0011, 4, 1, 2));
    }
    // (iv) 刚度数组含 -0.0f（j = 0）
    {
        std::vector<float> k = fill_n(T, 1.0f);
        k[0] = ff(0x80000000u);
        CHECK(loc_is(val(x1_block(k, {}, {})), MIYURA_ERR_INVALID_DOMAIN, X1, 0x0010, 0, 0, 1));
    }
    // (v) 上界：1000.0f 通过，紧邻更大值拒收（重力数组 j = 6：链 2 节点 2）；+Inf、负值同拒
    {
        std::vector<float> g = fill_n(T, 1.0f);
        g[6] = ff(0x447A0000u);
        CHECK_EQ(val(x1_block({}, {}, g)).st, MIYURA_OK);
        g[6] = ff(0x447A0001u);
        CHECK(loc_is(val(x1_block({}, {}, g)), MIYURA_ERR_INVALID_DOMAIN, X1, 0x0012, 6, 2, 2));
        g[6] = ff(0x7f800000u);
        CHECK_EQ(val(x1_block({}, {}, g)).st, MIYURA_ERR_INVALID_DOMAIN);
        g[6] = -1.0f;
        CHECK_EQ(val(x1_block({}, {}, g)).st, MIYURA_ERR_INVALID_DOMAIN);
        g[6] = 0.0f;
        CHECK_EQ(val(x1_block({}, {}, g)).st, MIYURA_OK);
    }
    // (vi) 多错并存按全序
    {
        std::vector<float> bad = fill_n(T, 1.0f), bad2 = bad, bad3 = bad;
        bad[5] = -1.0f;
        bad[2] = ff(0x7fc00000u);  // 同数组按 j 升序：先报 j = 2（链 0 节点 3）
        bad2[0] = -1.0f;
        bad3[0] = -1.0f;
        CHECK(loc_is(val(x1_block(bad, bad2, bad3)), MIYURA_ERR_INVALID_DOMAIN, X1, 0x0010, 2, 0, 3));
        CHECK(loc_is(val(x1_block({}, bad2, bad3)), MIYURA_ERR_INVALID_DOMAIN, X1, 0x0011, 0, 0, 1));
        Params p = x1_block(bad, bad2, fill_n(5, 1.0f));  // n_g = 5 非法：计数错先于域错
        CHECK(loc_neg(val(p), MIYURA_ERR_INVALID_ARGUMENT, X1, 0x0004));
    }
    CHECK_EQ(val(ones()).st, MIYURA_OK);
    CHECK_EQ(val(x1_block({}, {}, {})).st, MIYURA_OK);
}

// ----------------------------------------------------------------
TEST(cx1_3_zero_gravity_scale_equals_static_zero_gravity) {
    Params p = x1_block({}, {}, fill_n(kT, 0.0f));
    Setup a = mk(&p), b = mk(nullptr);
    for (auto& c : b.m.chains) c.gravity = 0.0f;
    CHECK(same_behaviour(a, b));
    Setup n = mk(nullptr);
    CHECK(differs(a, n));  // 倍数确有作用
}

// ----------------------------------------------------------------
TEST(cx1_4_zero_damping_and_upper_clamp) {
    Params z = x1_block({}, fill_n(kT, 0.0f), {});
    for (float a : {0.0f, 0.05f, 0.5f, 1.0f}) {
        Setup x = mk(&z), y = mk(nullptr);
        for (auto& c : x.m.chains) c.air_resistance = a;
        for (auto& c : y.m.chains) c.air_resistance = 1.0f;
        CHECK(same_behaviour(x, y));
    }
    Params u = x1_block({}, fill_n(kT, 1000.0f), {});
    Setup x = mk(&u), y = mk(nullptr);
    for (auto& c : x.m.chains) c.air_resistance = 0.5f;
    for (auto& c : y.m.chains) c.air_resistance = 0.0f;
    CHECK(same_behaviour(x, y));
}

// ---------------------------------------------------------------- 逐节点 oracle（K1 视图，逐位）与局部性
TEST(cx1_5_per_node_oracle_and_locality) {
    std::vector<float> k(kT), d(kT), g(kT);
    for (uint32_t j = 0; j < kT; ++j) {
        k[j] = 0.25f * static_cast<float>(j + 1);
        d[j] = 0.5f + 0.375f * static_cast<float>(j);
        g[j] = (j == 1) ? 0.0f : 1.0f + 0.1f * static_cast<float>(j);
    }
    Params p = x1_block(k, d, g);
    Setup s = mk(&p);
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    CHECK_EQ(I.p->ext.count, 1u);
    const miyura::ext::ExtSlot& slot = I.p->ext.slots[0];
    uint32_t base = 0;
    for (uint32_t c = 0; c < kM; ++c) {
        const MiyuraChainDesc& ch = s.m.chains[c];
        const uint32_t N = ch.node_count;
        float G[8], F[8], K[8];
        for (uint32_t i = 1; i < N; ++i) {
            G[i] = ch.gravity;
            F[i] = 1.0f - ch.air_resistance;
            K[i] = ch.stiffness;
        }
        K1View v{N, 1.0f, G, F, K};
        miyura::ext::HookCtx ctx{I.p, I.p->state, c, slot.params, slot.params_bytes, nullptr, 0, nullptr, false, &v};
        slot.d->hook(PT_K1, ctx);
        for (uint32_t i = 1; i < N; ++i) {
            const uint32_t j = base + i - 1;
            const float eG = ch.gravity * g[j];
            const float eF0 = (1.0f - ch.air_resistance) * d[j];
            const float eF = !(eF0 >= 0.0f) ? 0.0f : (!(eF0 <= 1.0f) ? 1.0f : eF0);
            const float eK = ch.stiffness * k[j];
            CHECK_EQ(fb(G[i]), fb(eG));
            CHECK_EQ(fb(F[i]), fb(eF));
            CHECK_EQ(fb(K[i]), fb(eK));
        }
        base += N - 1;
    }
    // 缺省数组保持初值；j = 1（链 0 节点 2）重力倍数 +0.0f 仅令该节点 G 为 +0.0f
    Params q = x1_block({}, {}, g);
    Setup s2 = mk(&q);
    r3::Inst J(s2.config());
    const miyura::ext::ExtSlot& sl2 = J.p->ext.slots[0];
    float G[8] = {0}, F[8] = {0}, K[8] = {0};
    for (uint32_t i = 1; i < 4; ++i) {
        G[i] = 0.004f;
        F[i] = 0.95f;
        K[i] = 0.02f;
    }
    K1View v{4, 1.0f, G, F, K};
    miyura::ext::HookCtx ctx{J.p, J.p->state, 0, sl2.params, sl2.params_bytes, nullptr, 0, nullptr, false, &v};
    sl2.d->hook(PT_K1, ctx);
    CHECK_EQ(fb(F[2]), fb(0.95f));
    CHECK_EQ(fb(K[3]), fb(0.02f));
    CHECK_EQ(fb(G[2]), fb(0.0f));
    CHECK(G[1] > 0.0f && G[3] > 0.0f);
    // 端到端：非中性确改变结果
    Setup n = mk(nullptr);
    CHECK(differs(s, n));
}

// ----------------------------------------------------------------
TEST(cx1_6_gradient_equals_static_products_all_pipelines) {
    const float sg[3] = {0.5f, 0.25f, 2.0f}, sd[3] = {1.5f, 0.5f, 1.0f}, sk[3] = {0.5f, 4.0f, 0.125f};
    const uint32_t cnt[3] = {3, 2, 2};
    std::vector<float> G, D, K;
    for (uint32_t c = 0; c < 3; ++c)
        for (uint32_t i = 0; i < cnt[c]; ++i) {
            G.push_back(sg[c]);
            D.push_back(sd[c]);
            K.push_back(sk[c]);
        }
    for (int mode = 0; mode < 3; ++mode) {  // 0 重力 1 阻尼 2 刚度
        Params p = x1_block(mode == 2 ? K : std::vector<float>{}, mode == 1 ? D : std::vector<float>{},
                            mode == 0 ? G : std::vector<float>{});
        Setup a = mk(&p), b = mk(nullptr);
        for (uint32_t c = 0; c < 3; ++c) {
            a.m.chains[c].air_resistance = 0.5f;
            b.m.chains[c].air_resistance = 0.5f;
            if (mode == 0) b.m.chains[c].gravity = b.m.chains[c].gravity * sg[c];
            if (mode == 1) b.m.chains[c].air_resistance = 1.0f - (0.5f * sd[c]);
            if (mode == 2) b.m.chains[c].stiffness = b.m.chains[c].stiffness * sk[c];
        }
        CHECK(same_behaviour(a, b));
    }
    Params p = x1_block(K, D, G);
    Setup a = mk(&p), b = mk(nullptr);
    for (uint32_t c = 0; c < 3; ++c) {
        a.m.chains[c].air_resistance = 0.5f;
        b.m.chains[c].air_resistance = 1.0f - (0.5f * sd[c]);
        b.m.chains[c].gravity = b.m.chains[c].gravity * sg[c];
        b.m.chains[c].stiffness = b.m.chains[c].stiffness * sk[c];
    }
    CHECK(same_behaviour(a, b));
}

// ----------------------------------------------------------------
TEST(cx1_7_static_chain_gates_unchanged) {
    Params ks = x1_block(fill_n(kT, 500.0f), {}, {});
    Setup a = mk(&ks), b = mk(nullptr);
    for (auto& c : a.m.chains) c.stiffness = 0.0f;
    for (auto& c : b.m.chains) c.stiffness = 0.0f;
    CHECK(same_behaviour(a, b));
    Params gs = x1_block({}, {}, fill_n(kT, 500.0f));
    Setup c = mk(&gs), d = mk(nullptr);
    for (auto& ch : c.m.chains) ch.gravity = 0.0f;
    for (auto& ch : d.m.chains) ch.gravity = 0.0f;
    CHECK(same_behaviour(c, d));
}

// ----------------------------------------------------------------
TEST(cx1_8_both_pipelines_and_stage_b_prime_once) {
    Params p = x1_block(fill_n(kT, 2.0f), fill_n(kT, 0.5f), fill_n(kT, 0.5f));
    Setup s = mk(&p);
    s.m.chains[0].first_pass_priority = 1;
    s.m.chains[1].first_pass_priority = 0;                               // 阶段 B′
    s.m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;  // 单链顺序管线
    {
        r3::Inst I(s.config());
        CHECK(I.p != nullptr);
        if (I.p) CHECK(I.p->model.chains[1].in_group && !I.p->model.chains[2].in_group);
    }
    // 调用次数：加记录夹具，步进一帧：每链 K1 恰一次
    Setup t = s;
    t.add_ext(F_RA, r3::blk4());
    r3::Inst J(t.config());
    miyura::ext::ExtTrace tr{};
    std::vector<miyura::ext::ExtTraceEvent> ev(4096);
    std::vector<float> pool(4096);
    tr.events = ev.data();
    tr.event_capacity = 4096;
    tr.pool = pool.data();
    tr.pool_capacity = 4096;
    J.p->test_ext_trace = &tr;
    warm(J.p, t.m, 0);
    const uint32_t before = tr.event_count;
    step_n(J.p, t.m, 1);
    uint32_t k1[3] = {0, 0, 0};
    for (uint32_t i = before; i < tr.event_count; ++i)
        if (ev[i].point == PT_K1 && ev[i].chain < 3) ++k1[ev[i].chain];
    for (int c = 0; c < 3; ++c) CHECK_EQ(k1[c], 1u);
    // 暂停帧与零步长帧不调用 K1
    const uint32_t mid = tr.event_count;
    {
        Frame f = r3::mkframe(t.m, completed(J.p) + 1, 1.0f);
        f.in.pause = 1;
        Output o(total_nodes(t.m), total_terminals(t.m));
        CHECK_EQ(miyura_step(J.p, &f.in, &o.out), MIYURA_OK);
    }
    step_n(J.p, t.m, 1, 0.0f);
    for (uint32_t i = mid; i < tr.event_count; ++i) CHECK(ev[i].point != PT_K1);
    J.p->test_ext_trace = nullptr;
    // 非中性路径与未启用输出不同；静态等价对照在已逐位验证（含分阶段与单链顺序管线）
    Setup n = mk(nullptr);
    n.m.chains[1].first_pass_priority = 0;
    n.m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    CHECK(differs(s, n));
}

// ----------------------------------------------------------------
TEST(cx1_9_warmup_pause_zero_step) {
    Params p = x1_block(fill_n(kT, 0.5f), fill_n(kT, 0.5f), fill_n(kT, 0.5f));
    Setup s = mk(&p);
    {  // (i) 延迟预热 3 轮与立即预热 3 轮后同帧步进逐位一致
        r3::Inst A(s.config()), B(s.config());
        CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
        warm(B.p, s.m, 3);
        CHECK(step_n(A.p, s.m, 1) == step_n(B.p, s.m, 1));
        CHECK(step_n(A.p, s.m, 3) == step_n(B.p, s.m, 3));
    }
    {  // 预热轮 K1 生效
        Params z = x1_block({}, {}, fill_n(kT, 0.0f));
        Setup a = mk(&z), b = mk(nullptr);
        for (auto& c : b.m.chains) c.gravity = 0.0f;
        r3::Inst A(a.config()), B(b.config());
        warm(A.p, a.m, 3);
        warm(B.p, b.m, 3);
        CHECK(r3::read_out(A.p, a.m) == r3::read_out(B.p, b.m));
        CHECK(base_eq(A.p, B.p));
        Setup n = mk(nullptr);
        r3::Inst C(n.config());
        warm(C.p, n.m, 3);
        CHECK(r3::read_out(A.p, a.m) != r3::read_out(C.p, n.m));
    }
    {  // (ii) 自创建态暂停与零步长：非中性实例与未启用实例逐位相同
        Setup n = mk(nullptr);
        r3::Inst A(s.config()), B(n.config());
        Bytes x, y;
        for (int i = 0; i < 4; ++i) {
            for (int k = 0; k < 2; ++k) {
                MiyuraInstance* inst = k == 0 ? A.p : B.p;
                const Model& m = k == 0 ? s.m : n.m;
                Frame f = r3::mkframe(m, completed(inst) + 1, i < 2 ? 1.0f : 0.0f);
                if (i < 2) f.in.pause = 1;
                Output o(total_nodes(m), total_terminals(m));
                CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_OK);
                Bytes b = o.bytes();
                Bytes& dst = (k == 0) ? x : y;
                dst.insert(dst.end(), b.begin(), b.end());
            }
        }
        CHECK(x == y);
        CHECK(base_eq(A.p, B.p));
    }
}

// ----------------------------------------------------------------
TEST(cx1_10_joint_enable_order_independent) {
    // X2 尚未实现：以 [X1, 夹具] 与 [夹具, X1] 验证排列无关；X1+X2 联合待 X2 落地后补测
    Params p = x1_block(fill_n(kT, 0.5f), fill_n(kT, 0.5f), fill_n(kT, 0.5f));
    Setup a = mk(nullptr), b = mk(nullptr);
    a.add_ext(X1, p);
    a.add_ext(F_RA, r3::blk4());
    b.add_ext(F_RA, r3::blk4());
    b.add_ext(X1, p);
    r3::Inst A(a.config()), B(b.config());
    CHECK(drive(A.p, a.m) == drive(B.p, b.m));
    CHECK_EQ(A.p->state_bytes, B.p->state_bytes);
    CHECK(std::memcmp(A.p->state, B.p->state, A.p->state_bytes) == 0);
    Setup c = mk(nullptr), d = mk(nullptr);  // 中性 X1 + 夹具 == 仅夹具
    c.add_ext(X1, ones());
    c.add_ext(F_RA, r3::blk4());
    d.add_ext(F_RA, r3::blk4());
    CHECK(same_behaviour(c, d));
}

// ----------------------------------------------------------------
TEST(cx1_11_determinism_restore_and_batch) {
    std::vector<float> k(kT), d(kT), g(kT);
    for (uint32_t j = 0; j < kT; ++j) {
        k[j] = 0.5f + 0.0625f * static_cast<float>(j);
        d[j] = 0.25f + 0.1f * static_cast<float>(j);
        g[j] = 1.5f - 0.1f * static_cast<float>(j);
    }
    Params p = x1_block(k, d, g);
    Setup s = mk(&p);
    {
        r3::Inst A(s.config()), B(s.config());
        CHECK(drive(A.p, s.m) == drive(B.p, s.m));
        CHECK(base_eq(A.p, B.p));
    }
    {  // 存档恢复续跑
        r3::Inst A(s.config()), B(s.config());
        warm(A.p, s.m, 2);
        step_n(A.p, s.m, 5);
        const Bytes snap = r3::save(A.p);
        const Bytes ra = step_n(A.p, s.m, 6);
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        CHECK(step_n(B.p, s.m, 6) == ra);
        CHECK(base_eq(A.p, B.p));
    }
    {  // 4 实例批量与单步逐位一致
        r3::Inst I0(s.config()), I1(s.config()), I2(s.config()), I3(s.config()), R(s.config());
        MiyuraInstance* arr[4] = {I0.p, I1.p, I2.p, I3.p};
        for (auto* q : arr) warm(q, s.m, 1);
        warm(R.p, s.m, 1);
        for (int step = 0; step < 5; ++step) {
            Frame f = r3::mkframe(s.m, completed(R.p) + 1, 1.0f);
            std::vector<Output> outs;
            for (int i = 0; i < 4; ++i) outs.emplace_back(total_nodes(s.m), total_terminals(s.m));
            MiyuraFrameInput in[4] = {f.in, f.in, f.in, f.in};
            MiyuraFrameOutput so[4] = {outs[0].out, outs[1].out, outs[2].out, outs[3].out};
            uint32_t first = 0;
            CHECK_EQ(miyura_step_batch(arr, in, so, 4, &first), MIYURA_OK);
            Output ro(total_nodes(s.m), total_terminals(s.m));
            CHECK_EQ(miyura_step(R.p, &f.in, &ro.out), MIYURA_OK);
            for (int i = 0; i < 4; ++i) CHECK(outs[static_cast<size_t>(i)].bytes() == ro.bytes());
        }
        for (auto* q : arr) CHECK(base_eq(q, R.p));
    }
}

// ----------------------------------------------------------------
TEST(cx1_12_snapshot_topology_compat_and_hot_update) {
    std::vector<float> k(kT, 0.75f), d(kT, 0.5f), g(kT, 1.25f);
    Params p = x1_block(k, d, g);
    Setup s = mk(&p);
    r3::Inst A(s.config());
    warm(A.p, s.m, 2);
    step_n(A.p, s.m, 4);
    const Bytes snap = r3::save(A.p);
    const size_t sg = find_sgex(snap);  // 扩展区含条目 (1, 1, 0)
    CHECK(sg != 0u);
    if (sg) {
        CHECK_EQ(r3::rd32(snap, sg + 4), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 8), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 12), 1u);
        CHECK_EQ(r3::rd32(snap, sg + 16), 0u);
    }
    {  // (1) 仅热字段差 1 ULP：加载成功
        std::vector<float> g2 = g;
        g2[3] = ff(fb(g2[3]) + 1u);
        Params p2 = x1_block(k, d, g2);
        Setup s2 = mk(&p2);
        r3::Inst B(s2.config());
        CHECK_EQ(r3::load(B.p, snap), MIYURA_OK);
        MiyuraDigestSet da = r3::digests(A.p), db = r3::digests(B.p);
        CHECK(r3::digest_eq(da.topology_digest, db.topology_digest));
        CHECK(r3::digest_eq(da.config_topology_digest, db.config_topology_digest));
        CHECK(!r3::digest_eq(da.config_ext_digest, db.config_ext_digest));
        CHECK(!r3::digest_eq(da.params_digest, db.params_digest));
    }
    {  // 热更新倍数后重新加载更新前快照
        std::vector<float> k2(kT, 0.5f);
        Params p3 = x1_block(k2, d, g);
        Setup s3 = mk(&p3);
        MiyuraDigestSet d0 = r3::digests(A.p);
        CHECK_EQ(miyura_update_params(A.p, s3.config(), nullptr), MIYURA_OK);
        MiyuraDigestSet d1 = r3::digests(A.p);
        CHECK(r3::digest_eq(d0.config_topology_digest, d1.config_topology_digest));
        CHECK(!r3::digest_eq(d0.config_ext_digest, d1.config_ext_digest));
        CHECK_EQ(r3::load(A.p, snap), MIYURA_OK);
        step_n(A.p, s.m, 2);
        // 热字段非法（-0.0f）被拒且参数摘要不变
        std::vector<float> kb = k2;
        kb[2] = ff(0x80000000u);
        Params pb = x1_block(kb, d, g);
        Setup sb = mk(&pb);
        MiyuraErrorDetail ed = r3::sentinel_detail();
        CHECK_EQ(miyura_update_params(A.p, sb.config(), &ed), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(ed.field_code, (X1 << 16) | 0x0010u);
        MiyuraDigestSet d2 = r3::digests(A.p);
        CHECK(std::memcmp(&d1, &d2, sizeof d1) == 0);
        // 拓扑字段（计数）改变：⑨(j) 拒收，stage 9 substage 10，field (id<<16)|0x7FFF
        Params pt = x1_block({}, d, g);
        Setup st = mk(&pt);
        ed = r3::sentinel_detail();
        const MiyuraStatus us = miyura_update_params(A.p, st.config(), &ed);
        CHECK(us != MIYURA_OK);
        CHECK_EQ(ed.stage, 9u);
        CHECK_EQ(ed.substage, 10u);
        CHECK_EQ(ed.field_code, (X1 << 16) | 0x7FFFu);
        CHECK_EQ(ed.item_index, 0);
    }
    {  // (2) 计数不同、未启用 X1、篡改 SGEX 条目
        Params pc = x1_block({}, d, g);
        Setup sc = mk(&pc);
        r3::Inst C(sc.config());
        CHECK_EQ(r3::load(C.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        Setup sn = mk(nullptr);
        r3::Inst N(sn.config());
        CHECK_EQ(r3::load(N.p, snap), MIYURA_ERR_INVALID_STATE_BLOB);
        if (sg) {
            Bytes t = snap;
            r3::wr32(t, sg + 16, 4u);  // state_bytes != 0
            r3::fix_checksum(t);
            r3::Inst D(s.config());
            CHECK_EQ(r3::load(D.p, t), MIYURA_ERR_INVALID_STATE_BLOB);
        }
    }
    {  // 版本清单含 {1,1} 且升序
        MiyuraVersionInfo v{};
        v.struct_size = sizeof v;
        CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
        bool has = false;
        for (uint32_t i = 0; i < v.supported_extension_count; ++i) {
            if (v.supported_extensions[i].extension_id == 1u && v.supported_extensions[i].version == 1u) has = true;
            if (i > 0) CHECK(miyura_ext_order_ok(v.supported_extensions[i - 1], v.supported_extensions[i]));
        }
        CHECK(has);
    }
}

// ---------------------------------------------------------------- 零堆分配
TEST(cx1_alloc_zero_heap_in_hot_paths) {
    Params p = x1_block(fill_n(kT, 0.5f), fill_n(kT, 0.5f), fill_n(kT, 0.5f));
    Setup s = mk(&p);
    Setup hot = mk(&p);
    r3::tweak_hot(hot.m);
    r3::Inst I(s.config());
    CHECK(I.p != nullptr);
    if (!I.p) return;
    Frame f = r3::mkframe(s.m, 1, 1.0f);
    Frame wf = r3::mkframe(s.m, 0, 1.0f);
    MiyuraWarmupInput wi = warm_of(wf);
    Output o(total_nodes(s.m), total_terminals(s.m));
    const MiyuraInstanceConfig* hc = hot.config();
    Bytes buf(r3::save(I.p).size());
    {
        AllocScope a;
        CHECK_EQ(miyura_warmup(I.p, &wi, 2, nullptr), MIYURA_OK);
        for (int i = 0; i < 5; ++i) {
            f.in.frame_index = completed(I.p) + 1;
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        }
        CHECK_EQ(miyura_update_params(I.p, hc, nullptr), MIYURA_OK);
        uint32_t n = 0;
        CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
        CHECK_EQ(miyura_save_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(a.count(), 0u);
    }
}

TFW_MAIN()
