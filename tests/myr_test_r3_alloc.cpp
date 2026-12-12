// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 热路径零堆分配。
// 本可执行文件替换全局 operator new / delete 并按线程计数；创建实例之后，对全表入口
// （步进、批量、时间推进、预热、延迟预热设置/读取、存取/比较状态、读输出、链信息、帧统计、布局/状态大小查询，
// 含失败与回滚路径）的分配次数必须为 0。起另测 miyura_update_params / miyura_query_digests
// 以及含扩展（SGEX 区）的快照存取（成功与失败路径）。
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <new>
#include <vector>

#include "myr_r3_common.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

// ------------------------------------------------------------------ 全局堆分配计数器（线程局部）
namespace {
thread_local bool g_track = false;
thread_local size_t g_count = 0;

void* raw_alloc(size_t sz, size_t align) {
    if (g_track) ++g_count;
    size_t n = sz == 0 ? 1 : sz;
#if defined(_WIN32)
    return _aligned_malloc(n, align < 16 ? 16 : align);
#else
    if (align <= alignof(std::max_align_t)) return std::malloc(n);
    size_t rem = n % align;
    if (rem != 0) n += align - rem;
    return std::aligned_alloc(align, n);
#endif
}
void raw_free(void* p) noexcept {
    if (!p) return;
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

struct AllocScope {
    AllocScope() {
        g_count = 0;
        g_track = true;
    }
    ~AllocScope() { g_track = false; }
    size_t count() const { return g_count; }
};
}  // namespace

void* operator new(std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new(std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}
void* operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}
void operator delete(void* p) noexcept { raw_free(p); }
void operator delete[](void* p) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t) noexcept { raw_free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }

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
MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof a;
    a.pause = f.in.pause;
    a.skip = f.in.skip;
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

uint64_t completed_steps_of(const MiyuraInstance* inst) {
    return *miyura::make_state_view(inst->layout, inst->state).completed_steps;
}

// 两条链的模型（含单链与群组，时间策略 2）：覆盖时间适配层瞬移/暂停/多子步/插值各分支
Model make_model() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = 5.0f;
    m.finalize();
    return m;
}

}  // namespace

TEST(r3_c7a_29_zero_heap_allocation) {
    Model m = make_model();
    m.finalize();
    MiyuraInstance *a = nullptr, *b = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &a), MIYURA_OK);
    CHECK_EQ(miyura_create(&m.cfg, &b), MIYURA_OK);
    if (!a || !b) return;
    Frame f = make_frame(m, 1, 1.0f);
    Frame fnan = make_frame(m, 1, 1.0f);
    fnan.forces[0] = {MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}};
    fnan.finalize();
    Output o(total_nodes(m), 0), o2(total_nodes(m), 0);
    MiyuraWarmupInput w = warm_of(f);
    MiyuraTimeAdvanceInput ad = adv_of(f);
    uint32_t sbytes = 0;
    miyura_query_state_size(a, &sbytes);
    std::vector<uint8_t> snap(sbytes), bad(sbytes);
    uint8_t eq = 0;
    uint32_t subs = 0, idx = 0;
    int32_t rounds = 0;

    // ---- 预先在作用域外做一次完整预热，之后的全部调用在计数区内 ----
    MiyuraInstance* pair[2] = {a, b};
    MiyuraFrameOutput outs[2] = {o.out, o2.out};
    MiyuraFrameInput ins[2] = {f.in, f.in};
    MiyuraFrameInput ins_nan[2] = {f.in, fnan.in};
    MiyuraInstance* dup[2] = {a, a};
    MiyuraVersionInfo vi{};
    vi.struct_size = sizeof vi;
    MiyuraInstanceLayout lay{};
    lay.struct_size = sizeof lay;
    MiyuraChainInfo ci{};
    ci.struct_size = sizeof ci;
    MiyuraFrameStats fs{};
    fs.struct_size = sizeof fs;
    MiyuraFrameInput bad_idx = f.in;
    bad_idx.frame_index = 99;
    MiyuraFrameInput skip_in = f.in;
    skip_in.skip = 1;

    size_t total = 0;
    {
        AllocScope sc;
        // 查询
        CHECK_EQ(miyura_query_version(&vi), MIYURA_OK);
        CHECK_EQ(miyura_query_instance_layout(a, &lay), MIYURA_OK);
        CHECK_EQ(miyura_query_state_size(a, &sbytes), MIYURA_OK);
        // 预热（立即）与延迟预热设置/读取
        CHECK_EQ(miyura_warmup(a, &w, 20, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_warmup(a, &w, 20001u, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
        CHECK_EQ(miyura_set_deferred_warmup(b, 3), MIYURA_OK);
        CHECK_EQ(miyura_get_deferred_warmup(b, &rounds), MIYURA_OK);
        // 步进：延迟预热 + 常规步；失败（帧号）；NaN 回滚；skip
        CHECK_EQ(miyura_step(b, &f.in, &o2.out), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &f.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &bad_idx, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        {
            MiyuraFrameInput nanin = fnan.in;
            nanin.frame_index = 2;
            CHECK_EQ(miyura_step(a, &nanin, &o.out), MIYURA_ERR_NON_FINITE_COMPUTATION);
        }
        CHECK_EQ(miyura_step(a, &skip_in, &o.out), MIYURA_OK);
        // 批量：成功、重复句柄、整批回滚
        CHECK_EQ(miyura_step_batch(dup, ins, outs, 2, &idx), MIYURA_ERR_DUPLICATE_HANDLE);
        ins[0].frame_index = 2;
        ins[1].frame_index = 2;
        CHECK_EQ(miyura_step_batch(pair, ins, outs, 2, &idx), MIYURA_OK);
        ins_nan[0].frame_index = 3;
        ins_nan[1] = fnan.in;
        ins_nan[1].frame_index = 3;
        CHECK_EQ(miyura_step_batch(pair, ins_nan, outs, 2, &idx), MIYURA_ERR_NON_FINITE_COMPUTATION);
        // 时间推进：多子步、纯插值、暂停、瞬移（force_teleport_reset）、失败路径
        CHECK_EQ(miyura_advance_time(a, 0.05f, &ad, &o.out, &subs), MIYURA_OK);
        CHECK_EQ(miyura_advance_time(a, 0.1f / 64.0f, &ad, &o.out, &subs), MIYURA_OK);
        MiyuraTimeAdvanceInput pad = ad;
        pad.pause = 1;
        CHECK_EQ(miyura_advance_time(a, 0.05f, &pad, &o.out, &subs), MIYURA_OK);
        MiyuraTimeAdvanceInput tel = ad;
        tel.force_teleport_reset = 1;
        CHECK_EQ(miyura_advance_time(a, 0.05f, &tel, &o.out, &subs), MIYURA_OK);
        CHECK_EQ(miyura_advance_time(a, -1.0f, &ad, &o.out, &subs), MIYURA_ERR_INVALID_DOMAIN);
        {
            MiyuraTimeAdvanceInput nad = adv_of(fnan);
            CHECK_EQ(miyura_advance_time(a, 0.05f, &nad, &o.out, &subs), MIYURA_ERR_NON_FINITE_COMPUTATION);
        }
        // 存取 / 比较 / 读输出 / 链信息 / 帧统计（含失败）
        CHECK_EQ(miyura_save_state(a, snap.data(), sbytes), MIYURA_OK);
        CHECK_EQ(miyura_save_state(a, snap.data(), sbytes - 1), MIYURA_ERR_BUFFER_TOO_SMALL);
        CHECK_EQ(miyura_load_state(b, snap.data(), sbytes), MIYURA_OK);
        std::memcpy(bad.data(), snap.data(), sbytes);
        bad[sbytes / 2] ^= 0x10;
        CHECK_EQ(miyura_load_state(b, bad.data(), sbytes), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
        CHECK_EQ(miyura_read_output(a, &o.out), MIYURA_OK);
        for (uint32_t c = 0; c < 2; ++c) CHECK_EQ(miyura_query_chain_info(a, c, &ci), MIYURA_OK);
        CHECK_EQ(miyura_query_chain_info(a, 2, &ci), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(miyura_read_frame_stats(a, -1, &fs), MIYURA_OK);
        CHECK_EQ(miyura_read_frame_stats(a, 0, &fs), MIYURA_OK);
        CHECK_EQ(miyura_read_frame_stats(a, 5, &fs), MIYURA_ERR_INVALID_ARGUMENT);
        total = sc.count();
    }
    CHECK_EQ(total, 0u);
    CHECK_EQ(static_cast<uint32_t>(eq), 1u);
    miyura_destroy(a);
    miyura_destroy(b);
}

// 补测 update_params、query_digests 与含扩展的快照路径（含全部失败路径）。创建之后分配次数必须为 0。
TEST(r3_c7a_29_update_digests_snapshot_zero_heap) {
    r3::Setup base;
    r3::build_base_model(base.m);
    base.add_ext(r3::FX_TOPO_HOT, r3::topo_hot({1.0f, 2.0f}));
    base.add_ext(r3::FX_H, r3::blk4());
    base.add_ext(r3::FX_S, r3::blk4());
    r3::Setup hot = base;
    r3::tweak_hot(hot.m);
    hot.pr[0] = r3::topo_hot({3.0f, 4.0f});
    r3::Setup bad_dom = base;
    bad_dom.m.chains[0].gravity = -1.0f;
    r3::Setup bad_ti = base;
    bad_ti.m.cfg.time_adapter.max_substeps = 3;
    r3::Setup bad_ext_ti = base;
    bad_ext_ti.pr[0] = r3::topo_hot({1.0f, 2.0f, 3.0f});
    r3::Setup bad_h1 = base;
    bad_h1.pr[0] = r3::topo_hot({1.0f, tfw::ffrom(0x7fc00000u)});
    r3::Setup bad_size = base;
    const MiyuraInstanceConfig* c_base = base.config();
    const MiyuraInstanceConfig* c_hot = hot.config();
    const MiyuraInstanceConfig* c_dom = bad_dom.config();
    const MiyuraInstanceConfig* c_ti = bad_ti.config();
    const MiyuraInstanceConfig* c_ext_ti = bad_ext_ti.config();
    const MiyuraInstanceConfig* c_h1 = bad_h1.config();
    const MiyuraInstanceConfig* c_size = bad_size.config();
    bad_size.m.cfg.struct_size = 63;

    MiyuraInstance *a = nullptr, *b = nullptr;
    CHECK_EQ(miyura_create(c_base, &a), MIYURA_OK);
    CHECK_EQ(miyura_create(c_base, &b), MIYURA_OK);
    if (!a || !b) return;
    r3::run_steps(a, base.m, 1, 3);
    r3::run_steps(b, base.m, 1, 1);
    uint32_t sbytes = 0;
    miyura_query_state_size(a, &sbytes);
    r3::Bytes snap(sbytes), tamper(sbytes), dirty(sbytes);
    CHECK_EQ(miyura_save_state(a, snap.data(), sbytes), MIYURA_OK);
    tamper = snap;
    tamper[sbytes - 112 - 20] ^= 0x01;  // 扩展区内一位（校验和失配）
    r3::Bytes sgex_bad = snap;          // 校验和重算后的 SGEX 条目篡改
    sgex_bad[sbytes - 112 - 64 + 4] ^= 0x01;  // 扩展区 64 字节："SGEX"、count、3 个条目头 36、私有状态 20；翻转 count
    r3::fix_checksum(sgex_bad);
    // 类别 S 非清洁态快照（暂存区脏）：⑩ 拒收
    {
        const auto& ss = a->ext.slots[2];
        a->state[ss.state_offset] = 1;
        CHECK_EQ(miyura_save_state(a, dirty.data(), sbytes), MIYURA_OK);
        a->state[ss.state_offset] = 0;
    }
    Frame f = r3::nanframe(base.m, 5), ok = r3::mkframe(base.m, 4);
    MiyuraFrameInput bad_idx = ok.in;
    bad_idx.frame_index = 99;
    Output o(total_nodes(base.m), total_terminals(base.m));
    MiyuraDigestSet dg;
    std::memset(&dg, 0, sizeof dg);
    dg.struct_size = sizeof dg;
    MiyuraDigestSet dg_small = dg;
    dg_small.struct_size = 163;
    MiyuraErrorDetail det = r3::sentinel_detail();
    MiyuraErrorDetail det_small = r3::sentinel_detail();
    det_small.struct_size = 35;
    uint8_t eq = 0;

    size_t total = 0;
    {
        AllocScope sc;
        // update_params：成功（HP + 扩展热字段）、空更新、各失败路径
        CHECK_EQ(miyura_update_params(a, c_hot, &det), MIYURA_OK);
        CHECK_EQ(miyura_update_params(a, c_hot, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_update_params(a, c_base, &det), MIYURA_OK);
        CHECK_EQ(miyura_update_params(a, c_dom, &det), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(miyura_update_params(a, c_ti, &det), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(miyura_update_params(a, c_ext_ti, &det), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(miyura_update_params(a, c_h1, &det), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(miyura_update_params(a, c_size, &det), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK_EQ(miyura_update_params(a, nullptr, &det), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_update_params(nullptr, c_hot, &det), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_update_params(a, c_hot, &det_small), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(miyura::guard_acquire(a));
        CHECK_EQ(miyura_update_params(a, c_hot, &det), MIYURA_ERR_INSTANCE_IN_USE);
        miyura::guard_release(a);
        // query_digests：成功与失败
        CHECK_EQ(miyura_query_digests(a, &dg), MIYURA_OK);
        CHECK_EQ(miyura_query_digests(a, &dg_small), MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK_EQ(miyura_query_digests(nullptr, &dg), MIYURA_ERR_NULL_POINTER);
        CHECK_EQ(miyura_query_digests(a, nullptr), MIYURA_ERR_NULL_POINTER);
        CHECK(miyura::guard_acquire(a));
        CHECK_EQ(miyura_query_digests(a, &dg), MIYURA_ERR_INSTANCE_IN_USE);
        miyura::guard_release(a);
        // 更新之后的步进（含 NaN 回滚）
        CHECK_EQ(miyura_update_params(a, c_hot, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &ok.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_update_params(a, c_base, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &bad_idx, &o.out), MIYURA_ERR_INVALID_ARGUMENT);  // 帧号错
        CHECK_EQ(miyura_step(a, &f.in, &o.out), MIYURA_ERR_NON_FINITE_COMPUTATION);  // NaN 回滚（不撤销热更新）
        // 含扩展快照：存、取、篡改拒收（校验和 / SGEX 条目 / 类别 S 脏）、比较
        CHECK_EQ(miyura_save_state(a, snap.data(), sbytes), MIYURA_OK);
        CHECK_EQ(miyura_save_state(a, snap.data(), sbytes - 1), MIYURA_ERR_BUFFER_TOO_SMALL);
        CHECK_EQ(miyura_load_state(b, snap.data(), sbytes), MIYURA_OK);
        CHECK_EQ(miyura_load_state(b, tamper.data(), sbytes), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(miyura_load_state(b, sgex_bad.data(), sbytes), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(miyura_load_state(b, dirty.data(), sbytes), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(miyura_load_state(b, snap.data(), 100), MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK_EQ(miyura_compare_state(a, b, &eq), MIYURA_OK);
        total = sc.count();
    }
    CHECK_EQ(total, 0u);
    CHECK_EQ(static_cast<uint32_t>(eq), 1u);
    miyura_destroy(a);
    miyura_destroy(b);
}

// 挂载带夹具扩展（十二点调用序列记录、每帧块、改写夹具、类别 S/H）的步进路径同样零堆分配。
// 含：常规步进（带块）、⑨(i) 失败（块序、启用态、块内容）、NaN 回滚、延迟预热、立即预热、策略 2 多子步、批量、快照存取。
// 记录缓冲区与接收端由测试在计数区外预先分配，夹具只写入其中。
TEST(r33_zero_heap_with_fixture_extensions) {
    r3::Setup s;
    s.m = make_model();
    const uint32_t ids[] = {0x80000021u, 0x80000022u, 0x80000027u, 0x80000029u, 0x8000002Au};
    s.add_ext(0x80000021u, r3::blk4());
    s.add_ext(0x80000022u, r3::blk4());
    s.add_ext(0x80000027u, r3::blk4());
    s.add_ext(0x80000029u, r3::blk4());
    {
        r3::Params p;
        p.w = {8u, 0u};
        s.add_ext(0x8000002Au, p);
    }
    {  // 改写夹具：K1、F1、K3、K2、H1、V1、C 内联、D 内联
        auto mk = [](std::initializer_list<uint32_t> body) {
            r3::Params p;
            p.w.push_back(static_cast<uint32_t>(4u * (1u + body.size())));
            for (uint32_t b : body) p.w.push_back(b);
            return p;
        };
        s.add_ext(0x80000030u, mk({7u, tfw::fbits(0.004f), tfw::fbits(0.95f), tfw::fbits(0.02f)}));
        s.add_ext(0x80000032u, mk({3u, tfw::fbits(1.0f), tfw::fbits(1.0f)}));
        s.add_ext(0x80000034u, mk({0u, 0u, 0u, 0u}));
        s.add_ext(0x80000035u, mk({tfw::fbits(0.0f), tfw::fbits(0.0f), 0u}));
        s.add_ext(0x80000036u, mk({tfw::fbits(1.0f)}));
        s.add_ext(0x80000037u, mk({tfw::fbits(0.0f), tfw::fbits(0.0f), tfw::fbits(0.0f)}));
        s.add_ext(0x80000038u, mk({tfw::fbits(0.0f), tfw::fbits(0.0f), tfw::fbits(0.0f)}));
    }
    (void)ids;
    const Model& m = s.m;
    MiyuraInstance *a = nullptr, *b = nullptr;
    CHECK_EQ(miyura_create(s.config(), &a), MIYURA_OK);
    CHECK_EQ(miyura_create(s.config(), &b), MIYURA_OK);
    if (!a || !b) return;
    std::vector<miyura::ext::ExtTraceEvent> ev(1u << 16);
    std::vector<float> pool(1u << 18);
    miyura::ext::ExtTrace tr{};
    tr.events = ev.data();
    tr.event_capacity = static_cast<uint32_t>(ev.size());
    tr.pool = pool.data();
    tr.pool_capacity = static_cast<uint32_t>(pool.size());
    MiyuraErrorDetail sink{};
    a->test_ext_trace = &tr;
    b->test_ext_trace = &tr;
    a->test_frame_error_sink = &sink;
    b->test_frame_error_sink = &sink;

    // 每帧块：0x80000027 的数据 {8, dx}
    uint32_t good_data[2] = {8u, tfw::fbits(0.0f)};
    uint32_t bad_data[2] = {8u, 1u};
    MiyuraExtensionFrameBlock good[1], order_bad[2], enabled_bad[1], content_bad[2];
    auto blk = [](uint32_t id, const uint32_t* d) {
        MiyuraExtensionFrameBlock x{};
        x.struct_size = sizeof x;
        x.extension_id = id;
        x.data_bytes = 8;
        x.data = d;
        return x;
    };
    good[0] = blk(0x80000027u, good_data);
    order_bad[0] = blk(0x80000027u, good_data);
    order_bad[1] = blk(0x80000027u, good_data);
    enabled_bad[0] = blk(0x80000099u, good_data);
    content_bad[0] = blk(0x80000027u, good_data);
    content_bad[1] = blk(0x80000028u, bad_data);  // 0x80000028 未挂载 → 启用态失败

    Frame f = make_frame(m, 1, 1.0f);
    f.in.extension_frame_count = 1;
    f.in.extension_frames = good;
    Frame f_order = f, f_en = f, f_nan = f;
    f_order.in.extension_frame_count = 2;
    f_order.in.extension_frames = order_bad;
    f_en.in.extension_frame_count = 1;
    f_en.in.extension_frames = enabled_bad;
    f_nan.forces[0] = {MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}, MiyuraVec3{3e38f, 3e38f, 3e38f}};
    f_nan.finalize();
    f_nan.in.extension_frame_count = 1;
    f_nan.in.extension_frames = good;
    Frame f_content = f;
    f_content.in.extension_frame_count = 2;
    f_content.in.extension_frames = content_bad;
    Output o(total_nodes(m), 0), o2(total_nodes(m), 0);
    MiyuraWarmupInput w = warm_of(f);
    MiyuraTimeAdvanceInput ad = adv_of(f);
    ad.extension_frame_count = 1;
    ad.extension_frames = good;
    uint32_t sbytes = 0;
    miyura_query_state_size(a, &sbytes);
    std::vector<uint8_t> snap(sbytes);
    MiyuraInstance* pair[2] = {a, b};
    MiyuraFrameOutput outs[2] = {o.out, o2.out};
    Frame f1b = f;
    MiyuraFrameInput ins[2] = {f.in, f1b.in};
    uint32_t subs = 0, first = 0;
    size_t total = 0;
    Frame f2 = f, f3 = f_nan, f4 = f, f5 = f;  // 帧副本在计数区外构造（Frame 含 vector）
    {
        AllocScope sc;
        CHECK_EQ(miyura_warmup(a, &w, 3, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_warmup(b, &w, 3, &o2.out), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &f.in, &o.out), MIYURA_OK);
        f2.in.frame_index = 2;
        CHECK_EQ(miyura_step(a, &f2.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_step(a, &f_order.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);  // 块序
        CHECK_EQ(miyura_step(a, &f_en.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);     // 启用态
        CHECK_EQ(miyura_step(a, &f_content.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        f3.in.frame_index = 3;
        CHECK_EQ(miyura_step(a, &f3.in, &o.out), MIYURA_ERR_NON_FINITE_COMPUTATION);  // 回滚
        CHECK_EQ(miyura_set_deferred_warmup(b, 3), MIYURA_OK);
        CHECK_EQ(miyura_step(b, &f.in, &o2.out), MIYURA_OK);  // 延迟预热 + 带块步进
        CHECK_EQ(miyura_advance_time(a, 3.0f / 64.0f, &ad, &o.out, &subs), MIYURA_OK);  // 策略 2 多子步
        f4.in.frame_index = completed_steps_of(a) + 1;
        f5.in.frame_index = completed_steps_of(b) + 1;
        MiyuraFrameInput bins[2] = {f4.in, f5.in};
        CHECK_EQ(miyura_step_batch(pair, bins, outs, 2, &first), MIYURA_OK);
        (void)ins;
        CHECK_EQ(miyura_save_state(a, snap.data(), sbytes), MIYURA_OK);
        CHECK_EQ(miyura_load_state(b, snap.data(), sbytes), MIYURA_OK);
        total = sc.count();
    }
    CHECK_EQ(total, 0u);
    CHECK(subs >= 1u);
    CHECK(tr.event_count > 100u);
    miyura_destroy(a);
    miyura_destroy(b);
}

TFW_MAIN()
