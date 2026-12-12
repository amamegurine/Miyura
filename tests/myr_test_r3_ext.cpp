// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 十二个扩展点调度接入、每帧扩展通道 ⑨(i)、预热抑制与规格夹具的测试。
// (5)(6)(7)(8)。
// 全部行为验证依赖测试构建夹具（src/core/myr_ext.cpp，0x80000020 起）；阶段核心没有真实扩展。
// （X2/X9 跨链依赖）、（X1–X10 全集中性）随 真实扩展补测。
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "core/myr_ext.h"
#include "core/myr_sha256.h"
#include "myr_r3_common.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;
using r3::Params;
using r3::Setup;
using miyura::ext::ExtTrace;
using miyura::ext::ExtTraceEvent;

namespace {

constexpr uint32_t F_ALL = 0x80000020u, F_RA = 0x80000021u, F_RW = 0x80000022u, F_RB = 0x80000023u, F_RL = 0x80000024u;
constexpr uint32_t F_POS_A = 0x80000025u, F_POS_B = 0x80000026u, F_FRAME = 0x80000027u, F_FRAME_FAIL = 0x80000028u;
constexpr uint32_t F_S = 0x80000029u, F_H = 0x8000002Au;
constexpr uint32_t F_MK1 = 0x80000030u, F_MF1 = 0x80000031u, F_MK3 = 0x80000032u, F_MMOVE = 0x80000033u;
constexpr uint32_t F_MK2 = 0x80000034u, F_MH1 = 0x80000035u, F_MV1 = 0x80000036u, F_MC = 0x80000037u, F_MD = 0x80000038u;
constexpr uint32_t NONE = 0xFFFFFFFFu;

using miyura::ext::PT_C_INLINE;
using miyura::ext::PT_D_INLINE;
using miyura::ext::PT_F1;
using miyura::ext::PT_H1;
using miyura::ext::PT_K1;
using miyura::ext::PT_K2;
using miyura::ext::PT_K3;
using miyura::ext::PT_P1;
using miyura::ext::PT_P2;
using miyura::ext::PT_P3;
using miyura::ext::PT_P4;
using miyura::ext::PT_V1;

inline uint32_t fb(float f) { return tfw::fbits(f); }
Params pk(std::initializer_list<uint32_t> body) {
    Params p;
    p.w.push_back(static_cast<uint32_t>(4u * (1u + body.size())));
    for (uint32_t b : body) p.w.push_back(b);
    return p;
}

// ---------------------------------------------------------------- 调用序列记录缓冲区（测试侧）
struct Tr {
    std::vector<ExtTraceEvent> ev;
    std::vector<float> pool;
    ExtTrace t{};
    explicit Tr(uint32_t ne = 8192, uint32_t np = 65536) : ev(ne), pool(np) {
        t.events = ev.data();
        t.event_capacity = ne;
        t.pool = pool.data();
        t.pool_capacity = np;
    }
    void attach(MiyuraInstance* i) { i->test_ext_trace = &t; }
    void clear() {
        t.event_count = 0;
        t.pool_count = 0;
        t.overflow = 0;
    }
    uint32_t n() const { return t.event_count; }
};

const char* kPointName[12] = {"K2", "P1", "K1", "F1", "K3", "P2", "C", "D", "P3", "H1", "V1", "P4"};

std::string fmt(const ExtTraceEvent& e, bool with_id) {
    std::string s = kPointName[e.point];
    if (e.point == PT_K3) s += (e.aux == 0 ? "B" : "E");
    s += ":";
    s += (e.chain == NONE) ? std::string("*") : std::to_string(e.chain);
    if (e.node != NONE) s += "." + std::to_string(e.node);
    if (with_id) {
        char b[8];
        std::snprintf(b, sizeof b, "@%02x", e.ext_id & 0xFFu);
        s += b;
    }
    return s;
}
// 事件序列：以空格分隔；only_id != 0 时只取该扩展；skip_id != 0 时丢弃该扩展；only_warm: 0 全部，1 仅预热轮，2 仅非预热
std::string seq(const Tr& tr, bool with_id = false, uint32_t only_id = 0, uint32_t skip_id = 0, int only_warm = 0) {
    std::string r;
    for (uint32_t i = 0; i < tr.n(); ++i) {
        const ExtTraceEvent& e = tr.ev[i];
        if (only_id && e.ext_id != only_id) continue;
        if (skip_id && e.ext_id == skip_id) continue;
        if (only_warm == 1 && !(e.flags & 1u)) continue;
        if (only_warm == 2 && (e.flags & 1u)) continue;
        if (!r.empty()) r += " ";
        r += fmt(e, with_id);
    }
    return r;
}
uint32_t count_point(const Tr& tr, uint32_t pt, uint32_t chain = NONE - 1, bool warm_only = false) {
    uint32_t n = 0;
    for (uint32_t i = 0; i < tr.n(); ++i) {
        const ExtTraceEvent& e = tr.ev[i];
        if (e.point != pt) continue;
        if (chain != NONE - 1 && e.chain != chain) continue;
        if (warm_only && !(e.flags & 1u)) continue;
        ++n;
    }
    return n;
}

// ---------------------------------------------------------------- 模型与帧
// 三链模型：链 0（分阶段，first_pass 1，collision_mode 2）、链 1（分阶段，first_pass 0，collision_mode 2）、
// 链 2（单链顺序，compute_mode = 1）。每链 2 节点（根 + 1 个非根），使“逐节点点”每链恰一次。
Setup mk3() {
    Setup s;
    Model& m = s.m;
    for (int i = 0; i < 3; ++i) m.add_chain(2, 0.1f);
    for (auto& c : m.chains) c.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[0].first_pass_priority = 1;
    m.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[1].first_pass_priority = 0;
    m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = 5.0f;
    m.finalize();
    return s;
}
// G 为空的两链模型（全部 compute_mode = 1，无碰撞、无同伴）：P1–P3 永不调用
Setup mk_nogroup() {
    Setup s;
    for (int i = 0; i < 2; ++i) s.m.add_chain(2, 0.1f);
    s.m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    s.m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    s.m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    s.m.cfg.time_adapter.max_substeps = 4;
    s.m.cfg.time_adapter.teleport_distance_threshold = 5.0f;
    s.m.finalize();
    return s;
}

struct FrOpt {
    float dt = 1.0f;
    uint8_t pause = 0;
    uint32_t reset_mask = 0;
    uint8_t skip = 0;
};
uint64_t completed(const MiyuraInstance* inst) { return *miyura::make_state_view(inst->layout, inst->state).completed_steps; }

Frame mkf(const Model& m, uint64_t idx, FrOpt o = FrOpt{}) {
    Frame f = make_frame(m, idx, o.dt);
    f.in.pause = o.pause;
    f.in.skip = o.skip;
    for (size_t c = 0; c < f.ctl.size(); ++c) f.ctl[c].reset_mode = static_cast<uint8_t>((o.reset_mask >> c) & 1u);
    return f;
}
MiyuraStatus stepf(MiyuraInstance* inst, Frame& f, Output* out_opt = nullptr, const Model* m = nullptr) {
    if (out_opt) return miyura_step(inst, &f.in, &out_opt->out);
    Output o(total_nodes(*m), total_terminals(*m));
    return miyura_step(inst, &f.in, &o.out);
}
r3::Bytes step_o(MiyuraInstance* inst, const Model& m, FrOpt o = FrOpt{}, MiyuraStatus* st = nullptr) {
    Frame f = mkf(m, completed(inst) + 1, o);
    Output out(total_nodes(m), total_terminals(m));
    out.fill(0xAB);
    MiyuraStatus s = miyura_step(inst, &f.in, &out.out);
    if (st) *st = s;
    else CHECK_EQ(s, MIYURA_OK);
    return out.bytes();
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
void warm(MiyuraInstance* inst, const Model& m, uint32_t rounds) {
    Frame f = mkf(m, 0);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(inst, &w, rounds, nullptr), MIYURA_OK);
}
// 基础区（排除创建期内嵌摘要，二者含扩展摘要）逐字节相等
bool base_eq(const MiyuraInstance* a, const MiyuraInstance* b) {
    const miyura::StateLayout& L = a->layout;
    return std::memcmp(a->state, b->state, L.model_digest) == 0 &&
           std::memcmp(a->state + L.chain_flags, b->state + L.chain_flags, L.float_end - L.chain_flags) == 0;
}
uint32_t stat_of(const MiyuraInstance* inst, int32_t chain, uint32_t MiyuraFrameStats::*f) {
    MiyuraFrameStats s;
    std::memset(&s, 0, sizeof s);
    s.struct_size = sizeof s;
    CHECK_EQ(miyura_read_frame_stats(inst, chain, &s), MIYURA_OK);
    return s.*f;
}
// 事件携带的位置（第 k 个浮点）
float pos_f(const Tr& tr, const ExtTraceEvent& e, uint32_t k) { return tr.pool[e.pos_first + k]; }
const ExtTraceEvent* find_ev(const Tr& tr, uint32_t pt, uint32_t chain, uint32_t ext_id) {
    for (uint32_t i = 0; i < tr.n(); ++i)
        if (tr.ev[i].point == pt && tr.ev[i].chain == chain && tr.ev[i].ext_id == ext_id) return &tr.ev[i];
    return nullptr;
}

// 每帧块
struct FB {
    std::vector<std::vector<uint32_t>> data;
    std::vector<MiyuraExtensionFrameBlock> blk;
    void add(std::vector<uint32_t> words) {  // words[0] 自动设为总字节数
        words.insert(words.begin(), 0u);
        words[0] = static_cast<uint32_t>(4 * words.size());
        data.push_back(std::move(words));
    }
    std::vector<uint32_t> ids;
    void build() {
        blk.clear();
        for (size_t i = 0; i < data.size(); ++i) {
            MiyuraExtensionFrameBlock b{};
            b.struct_size = sizeof b;
            b.extension_id = ids[i];
            b.data_bytes = static_cast<uint32_t>(4 * data[i].size());
            b.data = data[i].data();
            blk.push_back(b);
        }
    }
    void attach(Frame& f) {
        build();
        f.in.extension_frame_count = static_cast<uint32_t>(blk.size());
        f.in.extension_frames = blk.empty() ? nullptr : blk.data();
    }
    void push(uint32_t id, std::vector<uint32_t> words) {
        ids.push_back(id);
        add(std::move(words));
    }
};

}  // namespace

// ================================================================ 精确事件轨迹
TEST(r33_c2a3_exact_trajectory) {
    Setup s = mk3();
    s.add_ext(F_RA, r3::blk4());
    r3::Inst I(s.config());
    warm(I.p, s.m, 0);
    Tr tr;
    tr.attach(I.p);
    Frame f = mkf(s.m, 1);
    CHECK_EQ(stepf(I.p, f, nullptr, &s.m), MIYURA_OK);
    // 分阶段群组循环：A → P1 → B(链 0) → B'(链 1) → P2 → C → D → P3 → E(+F.1)；单链链 2；帧尾 P4（completed_steps 递增前）
    const char* expect =
        "K2:0 K2:1 P1:0 P1:1 K1:0 F1:0 K3B:0 K1:1 F1:1 K3B:1 P2:0 P2:1 C:0.1 C:1.1 D:0.1 D:1.1 P3:0 P3:1 "
        "H1:0.1 K3E:0 V1:0.1 H1:1.1 K3E:1 V1:1.1 K2:2 K1:2 F1:2 K3B:2 C:2.1 H1:2.1 K3E:2 V1:2.1 P4:0 P4:1 P4:2";
    CHECK(seq(tr) == std::string(expect));
    if (seq(tr) != expect) std::printf("  got: %s\n", seq(tr).c_str());
    CHECK_EQ(completed(I.p), 1u);
    CHECK_EQ(tr.t.overflow, 0u);
}

// ================================================================ 粒度与整体先后
TEST(r33_c2a4_granularity_and_order) {
    // (1) P2 表序 E_a(按链) → E_b(整实例) → E_c(按链)；extensions[] 逆序结果逐位一致
    std::string base_seq;
    r3::Fingerprint base_fp;
    for (int rev = 0; rev < 2; ++rev) {
        Setup s = mk3();
        if (!rev) {
            s.add_ext(F_RA, r3::blk4());
            s.add_ext(F_RW, r3::blk4());
            s.add_ext(F_RB, r3::blk4());
        } else {
            s.add_ext(F_RB, r3::blk4());
            s.add_ext(F_RW, r3::blk4());
            s.add_ext(F_RA, r3::blk4());
        }
        r3::Inst I(s.config());
        warm(I.p, s.m, 0);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        const std::string p2 = [&] {
            std::string r;
            for (uint32_t i = 0; i < tr.n(); ++i)
                if (tr.ev[i].point == PT_P2) r += (r.empty() ? "" : " ") + fmt(tr.ev[i], true);
            return r;
        }();
        CHECK(p2 == "P2:0@21 P2:1@21 P2:*@22 P2:0@23 P2:1@23");
        // (2) K1 同链内表序：F_a(0) F_b(0) … F_a(1) F_b(1)（RW 按链于 B 类点，同样按表序）
        std::string k1;
        for (uint32_t i = 0; i < tr.n(); ++i)
            if (tr.ev[i].point == PT_K1) k1 += (k1.empty() ? "" : " ") + fmt(tr.ev[i], true);
        CHECK(k1 == "K1:0@21 K1:0@22 K1:0@23 K1:1@21 K1:1@22 K1:1@23 K1:2@21 K1:2@22 K1:2@23");
        // P1/P3/P4 的整实例者只调用一次
        std::string p4;
        for (uint32_t i = 0; i < tr.n(); ++i)
            if (tr.ev[i].point == PT_P4) p4 += (p4.empty() ? "" : " ") + fmt(tr.ev[i], true);
        CHECK(p4 == "P4:0@21 P4:1@21 P4:2@21 P4:*@22 P4:0@23 P4:1@23 P4:2@23");
        if (!rev) {
            base_seq = seq(tr, true);
            base_fp = r3::fingerprint(I.p, s.m);
        } else {
            CHECK(seq(tr, true) == base_seq);
            CHECK(r3::fp_equal(base_fp, r3::fingerprint(I.p, s.m)));
        }
    }
    // (3) G 为空：P1/P2/P3 调用 0 次；其余按预期；P4 对全部链
    {
        Setup s = mk_nogroup();
        s.add_ext(F_RA, r3::blk4());
        r3::Inst I(s.config());
        warm(I.p, s.m, 0);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        CHECK_EQ(count_point(tr, PT_P1), 0u);
        CHECK_EQ(count_point(tr, PT_P2), 0u);
        CHECK_EQ(count_point(tr, PT_P3), 0u);
        CHECK_EQ(count_point(tr, PT_D_INLINE), 0u);
        const char* expect =
            "K2:0 K1:0 F1:0 K3B:0 C:0.1 H1:0.1 K3E:0 V1:0.1 K2:1 K1:1 F1:1 K3B:1 C:1.1 H1:1.1 K3E:1 V1:1.1 P4:0 P4:1";
        CHECK(seq(tr) == std::string(expect));
    }
}

// ================================================================ 暂停、零步长重置、K2 晋升、阶段 A 刷新
TEST(r33_c2a5_pause_zero_step_promotion_refresh) {
    Setup s = mk3();
    s.add_ext(F_RA, r3::blk4());
    r3::Inst I(s.config());
    warm(I.p, s.m, 0);
    Tr tr;
    tr.attach(I.p);
    // 1. pause = 1：仅 K2、P1–P4 到达
    step_o(I.p, s.m, FrOpt{1.0f, 1, 0, 0});
    CHECK(seq(tr) == "K2:0 K2:1 P1:0 P1:1 P2:0 P2:1 P3:0 P3:1 K2:2 P4:0 P4:1 P4:2");
    tr.clear();
    // 2. dt = +0.0f、全链 reset_mode = 1：K2、P1–P3、H1、V1、P4 到达；K1/F1/K3/C/D 不到达
    step_o(I.p, s.m, FrOpt{0.0f, 0, 7u, 0});
    CHECK(seq(tr) ==
          "K2:0 K2:1 P1:0 P1:1 P2:0 P2:1 P3:0 P3:1 H1:0.1 V1:0.1 H1:1.1 V1:1.1 K2:2 H1:2.1 V1:2.1 P4:0 P4:1 P4:2");
    tr.clear();
    // 4a. pause = 1、reset_mode = 0：K2 夹具仅对链 1 调用 trigger_chain_reset，链 1 晋升
    {
        Setup s2 = mk3();
        s2.add_ext(F_RA, r3::blk4());
        s2.add_ext(F_MK2, pk({2u, 0u, 0u, fb(0.0f)}));
        r3::Inst J(s2.config());
        warm(J.p, s2.m, 0);
        Tr t2;
        t2.attach(J.p);
        step_o(J.p, s2.m, FrOpt{1.0f, 1, 0, 0});
        const std::string r = seq(t2, false, F_RA);
        CHECK(r == "K2:0 K2:1 P1:0 P1:1 P2:0 P2:1 P3:0 P3:1 H1:1.1 V1:1.1 K2:2 P4:0 P4:1 P4:2");
        CHECK_EQ(count_point(t2, PT_H1, 1), 1u);
        CHECK_EQ(count_point(t2, PT_V1, 1), 1u);
        CHECK_EQ(count_point(t2, PT_H1, 0), 0u);
        CHECK_EQ(count_point(t2, PT_H1, 2), 0u);
    }
    // 3. stage_a_refresh_matrices = 1：阶段 A 刷新不触发 H1 与 K3 下限（正常阶段 E 各触发一次）
    {
        Setup s3 = mk3();
        s3.m.chains[2].stage_a_refresh_matrices = 1;
        s3.add_ext(F_RA, r3::blk4());
        r3::Inst J(s3.config());
        warm(J.p, s3.m, 0);
        Tr t3;
        t3.attach(J.p);
        step_o(J.p, s3.m);
        CHECK_EQ(count_point(t3, PT_H1, 2), 1u);
        CHECK_EQ(count_point(t3, PT_K3, 2), 2u);  // 阶段 B 主调用 + 阶段 E 下限各一次（无阶段 A 刷新触发）
        CHECK_EQ(count_point(t3, PT_V1, 2), 1u);
    }
}

// K2 受控重置与外部 reset_mode = 1 等价（五项原子语义 (a)..(e)）；零步长/暂停帧晋升等价于零步长重置放行
TEST(r33_k2_trigger_chain_reset_equals_external_reset) {
    for (int variant = 0; variant < 3; ++variant) {
        Setup sa = mk3();
        Setup sb = mk3();
        sa.add_ext(F_MK2, pk({variant == 2 ? 1u : 2u, 0u, 0u, 0u}));
        r3::Inst A(sa.config()), B(sb.config());
        warm(A.p, sa.m, 2);
        warm(B.p, sb.m, 2);
        for (int i = 0; i < 3; ++i) {
            CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
        }
        FrOpt oa, ob;
        if (variant == 0) {  // 暂停帧：链 1 晋升 ≡ 链 1 外部重置放行
            oa = FrOpt{1.0f, 1, 0, 0};
            ob = FrOpt{1.0f, 1, 2u, 0};
        } else if (variant == 1) {  // 零步长帧
            oa = FrOpt{0.0f, 0, 0, 0};
            ob = FrOpt{0.0f, 0, 2u, 0};
        } else {  // 常规帧：链 0 受控重置 ≡ 链 0 外部重置
            oa = FrOpt{1.0f, 0, 0, 0};
            ob = FrOpt{1.0f, 0, 1u, 0};
        }
        CHECK(step_o(A.p, sa.m, oa) == step_o(B.p, sb.m, ob));
        CHECK(base_eq(A.p, B.p));
        for (int i = 0; i < 3; ++i) CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
        CHECK(base_eq(A.p, B.p));
        for (int c = -1; c < 3; ++c)
            CHECK_EQ(stat_of(A.p, c, &MiyuraFrameStats::hinge_clamps), stat_of(B.p, c, &MiyuraFrameStats::hinge_clamps));
    }
}

// ================================================================ 预热收敛轮与初始姿态构建
TEST(r33_c2a6_warmup_rounds) {
    Setup s = mk3();
    // 链 1 保持 first_pass_priority = 0（mk3）：D1之后预热首轮开始前各链 pending_advance 均已激活，
    // 链 1 在 B′ 中每轮都被推进，3 轮中 K1/F1/K3 各调用 3 次（原文）。
    s.add_ext(F_RA, r3::blk4());
    r3::Inst I(s.config());
    Tr tr;
    tr.attach(I.p);
    warm(I.p, s.m, 0);  // rounds = 0：12 点均 0 次（初始姿态构建、不调用）
    CHECK_EQ(tr.n(), 0u);
    warm(I.p, s.m, 3);
    for (uint32_t i = 0; i < tr.n(); ++i) CHECK((tr.ev[i].flags & 1u) != 0u);  // 全为预热轮
    CHECK_EQ(count_point(tr, PT_P4), 0u);                                     // 末尾 F.2 不触发 P4
    for (uint32_t c = 0; c < 3; ++c) {
        CHECK_EQ(count_point(tr, PT_K2, c), 3u);  // 含单链链 2 每轮阶段 A 触发 K2
        CHECK_EQ(count_point(tr, PT_K1, c), 3u);
        CHECK_EQ(count_point(tr, PT_F1, c), 3u);
        CHECK_EQ(count_point(tr, PT_K3, c), 6u);  // 阶段 B 主调用 + 阶段 E 下限，每轮各一次
        CHECK_EQ(count_point(tr, PT_C_INLINE, c), 3u);
        CHECK_EQ(count_point(tr, PT_H1, c), 3u);
        CHECK_EQ(count_point(tr, PT_V1, c), 3u);
    }
    for (uint32_t c = 0; c < 2; ++c) {
        CHECK_EQ(count_point(tr, PT_P1, c), 3u);
        CHECK_EQ(count_point(tr, PT_P2, c), 3u);
        CHECK_EQ(count_point(tr, PT_P3, c), 3u);
        CHECK_EQ(count_point(tr, PT_D_INLINE, c), 3u);
    }
    CHECK_EQ(count_point(tr, PT_P1, 2), 0u);
    CHECK_EQ(count_point(tr, PT_D_INLINE, 2), 0u);
    CHECK_EQ(completed(I.p), 0u);
}

// ================================================================ H1 写回与诊断计数隔离
TEST(r33_c2a7_h1_writeback_and_hinge_clamp_isolation) {
    auto run = [&](float box, uint32_t h1_flag, bool with_h1, uint32_t* clamps) {
        Setup s = mk3();
        for (auto& v : s.m.nodes)
            for (auto& n : v) {
                n.hinge_min[0] = n.hinge_min[1] = -box;
                n.hinge_max[0] = n.hinge_max[1] = box;
            }
        if (with_h1) s.add_ext(F_MH1, pk({fb(0.1f), fb(0.0f), h1_flag}));
        r3::Inst I(s.config());
        warm(I.p, s.m, 3);
        Frame f = mkf(s.m, 1);
        Output o(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        *clamps = stat_of(I.p, 0, &MiyuraFrameStats::hinge_clamps);
        // 链 0 节点 1 的位置与 M_1 平移列
        const MiyuraVec3& p = o.pos[1];
        const MiyuraMat4x4& M = o.mu[1];
        return std::vector<float>{p.x, p.y, p.z, M.m[3], M.m[7], M.m[11]};
    };
    uint32_t c0, c1, c2;
    const float wide = 3.1415925f;
    std::vector<float> base = run(wide, 0, false, &c0);
    std::vector<float> w1 = run(wide, 1, true, &c1);   // 宽盒形，H1 改角并置 is_clamped_ext
    std::vector<float> w0 = run(wide, 0, true, &c2);   // 同样改角但不置标志：不触发写回
    CHECK_EQ(c0, 0u);
    CHECK_EQ(c1, 0u);  // hinge_clamps 仅计 is_clamped_box
    CHECK_EQ(c2, 0u);
    for (int k = 0; k < 3; ++k) CHECK_BITS(w1[k], w1[3 + k]);  // 写回使位置与 M_1 平移列逐位相等
    bool differs = false;
    for (int k = 0; k < 3; ++k) differs = differs || tfw::fbits(w0[k]) != tfw::fbits(w0[3 + k]);
    CHECK(differs);  // 未置 is_clamped_ext 则不写回，位置仍为物理位置
    (void)base;
    // 窄盒形：H1 输出角超出盒形，核心盒形夹紧仍执行并计数
    uint32_t cb0, cb1;
    run(0.05f, 0, false, &cb0);
    run(0.05f, 1, true, &cb1);
    CHECK_EQ(cb0, 0u);
    CHECK_EQ(cb1, 1u);
}

// ================================================================ K2 接管标志
TEST(r33_c2a8_k2_override_flag) {
    // 两链均 move_cancel = 1.0（α > 0）；第二帧外部父变换平移使搬移循环确有位移
    auto run = [&](bool with_k2, std::vector<float>* p1x, float* ref_p1x_chain1) {
        Setup s = mk3();
        for (auto& c : s.m.chains) c.move_cancel = 1.0f;
        if (with_k2) s.add_ext(F_MK2, pk({0u, 2u, 2u, fb(5.0f)}));  // 仅链 1：override 并写 p_1.x = 5.0f
        s.add_ext(F_POS_A, pk({static_cast<uint32_t>(PT_P1)}));
        r3::Inst I(s.config());
        warm(I.p, s.m, 3);
        step_o(I.p, s.m);
        Tr tr;
        tr.attach(I.p);
        Frame f = mkf(s.m, completed(I.p) + 1);
        for (auto& pm : f.parents) pm = mat_translate(0.3f, 0.0f, 0.0f);
        Output o(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        const ExtTraceEvent* e0 = find_ev(tr, PT_P1, 0, F_POS_A);
        const ExtTraceEvent* e1 = find_ev(tr, PT_P1, 1, F_POS_A);
        CHECK(e0 && e1);
        if (!(e0 && e1)) return;
        p1x->push_back(pos_f(tr, *e0, 0));
        p1x->push_back(pos_f(tr, *e1, 0));
        (void)ref_p1x_chain1;
    };
    std::vector<float> ref, ext;
    run(false, &ref, nullptr);
    run(true, &ext, nullptr);
    CHECK_EQ(ref.size(), 2u);
    CHECK_EQ(ext.size(), 2u);
    if (ref.size() == 2 && ext.size() == 2) {
        CHECK_BITS(ext[0], ref[0]);          // 链 0：override 为 false，与原逐位一致
        CHECK_BITS(ext[1], 5.0f);            // 链 1：true，跳过搬移循环，保留夹具位置
        CHECK(tfw::fbits(ref[1]) != tfw::fbits(5.0f));
    }
}

// ================================================================ 夹具改写：测试侧 oracle 验证扩展点确实生效
// K1：G/F/K 三数组改写 ≡ 把链静态参数设为相同取值（K1 视图覆盖第 2/5 步）
TEST(r33_k1_overrides_equal_static_params) {
    Setup sa = mk3();
    sa.add_ext(F_MK1, pk({7u, fb(0.01f), fb(0.75f), fb(0.04f)}));
    Setup sb = mk3();
    for (auto& c : sb.m.chains) {
        c.gravity = 0.01f;
        c.air_resistance = 0.25f;
        c.stiffness = 0.04f;
    }
    r3::Inst A(sa.config()), B(sb.config());
    warm(A.p, sa.m, 3);
    warm(B.p, sb.m, 3);
    for (int i = 0; i < 20; ++i) CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
    CHECK(base_eq(A.p, B.p));
    // 对照：不挂 K1 的原参数实例的输出不同（确证改写确实生效）
    Setup sc = mk3();
    r3::Inst C(sc.config());
    warm(C.p, sc.m, 3);
    r3::Bytes oc, oa;
    for (int i = 0; i < 20; ++i) oc = step_o(C.p, sc.m);
    r3::Inst A2(sa.config());
    warm(A2.p, sa.m, 3);
    for (int i = 0; i < 20; ++i) oa = step_o(A2.p, sa.m);
    CHECK(oa != oc);
}
// F1：f_i 置零 ≡ 重力为 0
TEST(r33_f1_overrides_equal_zero_gravity) {
    Setup sa = mk3();
    sa.add_ext(F_MF1, r3::blk4());
    Setup sb = mk3();
    for (auto& c : sb.m.chains) c.gravity = 0.0f;
    r3::Inst A(sa.config()), B(sb.config());
    warm(A.p, sa.m, 3);
    warm(B.p, sb.m, 3);
    for (int i = 0; i < 20; ++i) CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
    CHECK(base_eq(A.p, B.p));
}
// K3：上界在生效（P2 记录位置）；下限在生效（最终段长）；单链消费上界
TEST(r33_k3_bounds) {
    {  // 上界 0.5·s_x·L：阶段 B 之后（P2）的分阶段链骨长 ≤ 0.5 L
        Setup s = mk3();
        s.add_ext(F_POS_A, pk({static_cast<uint32_t>(PT_P2)}));
        s.add_ext(F_MK3, pk({1u, fb(0.5f), fb(1.0f)}));
        r3::Inst I(s.config());
        warm(I.p, s.m, 3);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        const ExtTraceEvent* e = find_ev(tr, PT_P2, 0, F_POS_A);
        CHECK(e != nullptr);
        if (e) {
            // 根节点 p0 = 外部父单位阵 · t_local（0）；非根节点 1 的位置到根的距离
            const float d = std::sqrt(pos_f(tr, *e, 0) * pos_f(tr, *e, 0) + pos_f(tr, *e, 1) * pos_f(tr, *e, 1) +
                                      pos_f(tr, *e, 2) * pos_f(tr, *e, 2));
            CHECK(d <= 0.05f * 1.0001f);
            CHECK(d > 0.03f);
        }
    }
    {  // 下限 2.0·s_x·L：压缩判定，最终段长 ≈ 2L
        auto final_len = [&](bool with) {
            Setup s = mk3();
            if (with) s.add_ext(F_MK3, pk({2u, fb(1.0f), fb(2.0f)}));
            r3::Inst I(s.config());
            warm(I.p, s.m, 3);
            Frame f = mkf(s.m, 1);
            Output o(total_nodes(s.m), total_terminals(s.m));
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
            const MiyuraVec3 a = o.pos[0], b = o.pos[1];
            return std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
        };
        CHECK(std::fabs(final_len(false) - 0.1f) < 1e-4f);
        CHECK(std::fabs(final_len(true) - 0.2f) < 1e-4f);
    }
    {  // 单链链 2：前驱限幅取 L_max = 3·L；强外力下最终骨长 ≈ 0.3，不挂 K3 时 ≈ 0.1
        auto final_len = [&](bool with) {
            Setup s = mk3();
            if (with) s.add_ext(F_MK3, pk({1u, fb(3.0f), fb(1.0f)}));
            r3::Inst I(s.config());
            warm(I.p, s.m, 3);
            Frame f = mkf(s.m, 1);
            f.forces[2] = {MiyuraVec3{1.0f, 0.0f, 0.0f}};
            f.finalize();
            Output o(total_nodes(s.m), total_terminals(s.m));
            CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
            const MiyuraVec3 a = o.pos[4], b = o.pos[5];  // 链 2 的扁平下标 4、5
            return std::sqrt((b.x - a.x) * (b.x - a.x) + (b.y - a.y) * (b.y - a.y) + (b.z - a.z) * (b.z - a.z));
        };
        CHECK(std::fabs(final_len(false) - 0.1f) < 1e-4f);
        CHECK(final_len(true) > 0.25f);
        CHECK(final_len(true) < 0.3001f);
    }
}
// V1：速度清零
TEST(r33_v1_modifies_velocity) {
    Setup s = mk3();
    s.add_ext(F_MV1, pk({fb(0.0f)}));
    r3::Inst I(s.config());
    warm(I.p, s.m, 3);
    for (int i = 0; i < 4; ++i) step_o(I.p, s.m);
    miyura::StateView S = miyura::make_state_view(I.p->layout, I.p->state);
    for (uint32_t c = 0; c < 3; ++c) {
        const uint32_t j = I.p->model.chains[c].flat + 1;
        CHECK(S.v[j].x == 0.0f && S.v[j].y == 0.0f && S.v[j].z == 0.0f);
    }
    Setup s0 = mk3();
    r3::Inst J(s0.config());
    warm(J.p, s0.m, 3);
    for (int i = 0; i < 4; ++i) step_o(J.p, s0.m);
    miyura::StateView S0 = miyura::make_state_view(J.p->layout, J.p->state);
    bool nonzero = false;
    for (uint32_t c = 0; c < 3; ++c) {
        const miyura::V3 v = S0.v[J.p->model.chains[c].flat + 1];
        nonzero = nonzero || v.x != 0.0f || v.y != 0.0f || v.z != 0.0f;
    }
    CHECK(nonzero);
}
// P2/P3 位置记录 + 平移、C-内联、D-内联：位置夹具 oracle（P2 前后位置差恰为平移量）
TEST(r33_position_mutators_with_position_oracle) {
    const float dx = 0.01f, dy = -0.02f, dz = 0.03f;
    struct Case {
        const char* name;
        uint32_t mut;
        r3::Params p;
        uint32_t rec_before, rec_after;  // 记录点
        bool all_group_chains;           // 各分阶段链都平移（C/D 内联），否则只链 0（P2 平移夹具）
    };
    for (int k = 0; k < 3; ++k) {
        Setup s = mk3();
        uint32_t before = PT_P2, after = PT_P3;
        bool all_g = true;
        if (k == 0) {  // P2：平移链 0 节点 1；记录 P2（平移前，POS_A 编号在先）与 P3
            s.add_ext(F_POS_A, pk({static_cast<uint32_t>(PT_P2)}));
            s.add_ext(F_POS_B, pk({static_cast<uint32_t>(PT_P3)}));
            s.add_ext(F_MMOVE, pk({static_cast<uint32_t>(PT_P2), 0u, 1u, fb(dx), fb(dy), fb(dz)}));
            all_g = false;
        } else if (k == 1) {  // C-内联：P2 记录，P3 记录
            s.add_ext(F_POS_A, pk({static_cast<uint32_t>(PT_P2)}));
            s.add_ext(F_POS_B, pk({static_cast<uint32_t>(PT_P3)}));
            s.add_ext(F_MC, pk({fb(dx), fb(dy), fb(dz)}));
        } else {  // D-内联
            s.add_ext(F_POS_A, pk({static_cast<uint32_t>(PT_P2)}));
            s.add_ext(F_POS_B, pk({static_cast<uint32_t>(PT_P3)}));
            s.add_ext(F_MD, pk({fb(dx), fb(dy), fb(dz)}));
        }
        r3::Inst I(s.config());
        warm(I.p, s.m, 3);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        for (uint32_t c = 0; c < 2; ++c) {
            const ExtTraceEvent* eb = find_ev(tr, before, c, F_POS_A);
            const ExtTraceEvent* ea = find_ev(tr, after, c, F_POS_B);
            CHECK(eb && ea);
            if (!(eb && ea)) continue;
            const bool moved = all_g || c == 0;
            CHECK_BITS(pos_f(tr, *ea, 0), moved ? pos_f(tr, *eb, 0) + dx : pos_f(tr, *eb, 0));
            CHECK_BITS(pos_f(tr, *ea, 1), moved ? pos_f(tr, *eb, 1) + dy : pos_f(tr, *eb, 1));
            CHECK_BITS(pos_f(tr, *ea, 2), moved ? pos_f(tr, *eb, 2) + dz : pos_f(tr, *eb, 2));
        }
        (void)after;
    }
}

// ================================================================：全 12 点空夹具与记录夹具 60 帧场景逐位一致
namespace {
struct World {
    Setup base, hot;
    explicit World(const std::vector<std::pair<uint32_t, Params>>& exts) {
        r3::build_base_model(base.m);
        hot = base;
        r3::tweak_hot(hot.m);
        for (auto& e : exts) {
            base.add_ext(e.first, e.second);
            hot.add_ext(e.first, e.second);
        }
    }
};
struct ScenarioResult {
    std::vector<r3::Bytes> outs;
    std::vector<int> st;
};
void run_scenario(MiyuraInstance* inst, World& w, ScenarioResult* res) {
    const Model& m = w.base.m;
    r3::Bytes saved;
    auto rec = [&](const r3::Bytes& b, MiyuraStatus s) {
        res->outs.push_back(b);
        res->st.push_back(static_cast<int>(s));
    };
    {
        Frame f = r3::mkframe(m, 0);
        MiyuraWarmupInput wi = warm_of(f);
        CHECK_EQ(miyura_warmup(inst, &wi, 2, nullptr), MIYURA_OK);
    }
    for (int i = 1; i <= 60; ++i) {
        const uint64_t idx = completed(inst) + 1;
        Frame f = r3::mkframe(m, idx, 1.0f);
        MiyuraStatus st = MIYURA_OK;
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        if (i % 11 == 0) f.ctl[static_cast<size_t>(i % 3)].reset_mode = 1;  // 外部重置
        if (i % 13 == 0) f.in.pause = 1;                                      // 暂停
        if (i % 7 == 0 && i % 13 != 0) f.in.dt = 0.0f;                        // 零步长
        if (i == 15) CHECK_EQ(miyura_set_deferred_warmup(inst, 2), MIYURA_OK);  // 延迟预热
        if (i == 20) saved = r3::save(inst);
        if (i == 25) {  // 立即预热
            Frame wf = r3::mkframe(m, 0);
            MiyuraWarmupInput wi = warm_of(wf);
            CHECK_EQ(miyura_warmup(inst, &wi, 1, nullptr), MIYURA_OK);
            rec(r3::read_out(inst, m), MIYURA_OK);
        }
        if (i == 30 || i == 31 || i == 46) {  // 策略 2 多子步
            const float delta = (i == 30) ? 2.5f / 64.0f : (i == 31 ? 5.0f / 64.0f : 0.0f);
            Frame af = r3::mkframe(m, 0);
            MiyuraTimeAdvanceInput a = r3::adv_of(af);
            if (i == 46) a.pause = 1;
            uint32_t subs = 0;
            st = miyura_advance_time(inst, i == 46 ? 3.0f / 64.0f : delta, &a, &o.out, &subs);
            rec(o.bytes(), st);
            res->st.push_back(static_cast<int>(subs));
            continue;
        }
        if (i == 35) CHECK_EQ(miyura_update_params(inst, w.hot.config(), nullptr), MIYURA_OK);  // 热更新
        if (i == 40) {                                                                          // 存档恢复
            CHECK_EQ(r3::load(inst, saved), MIYURA_OK);
            rec(r3::read_out(inst, m), MIYURA_OK);
            continue;
        }
        st = miyura_step(inst, &f.in, &o.out);
        rec(o.bytes(), st);
    }
}
}  // namespace

TEST(r33_c2a2_c10a9_all_points_empty_fixture_neutral_60_frames) {
    World w0({});
    World wA({{F_ALL, r3::blk4()}});
    World wB({{F_RA, r3::blk4()}, {F_RW, r3::blk4()}, {F_RL, r3::blk4()}});
    ScenarioResult r0, rA, rB, rB2;
    r3::Inst I0(w0.base.config());
    run_scenario(I0.p, w0, &r0);
    r3::Inst IA(wA.base.config());
    run_scenario(IA.p, wA, &rA);
    r3::Inst IB(wB.base.config());
    Tr tr;
    tr.attach(IB.p);
    run_scenario(IB.p, wB, &rB);
    CHECK(tr.n() > 100u);  // 记录夹具确实被调用
    r3::Inst IB2(wB.base.config());  // 接收端置空：输出不变
    run_scenario(IB2.p, wB, &rB2);
    CHECK_EQ(r0.outs.size(), rA.outs.size());
    CHECK(r0.outs == rA.outs);
    CHECK(r0.st == rA.st);
    CHECK(r0.outs == rB.outs);
    CHECK(r0.st == rB.st);
    CHECK(rB.outs == rB2.outs);
    CHECK(base_eq(I0.p, IA.p));
    CHECK(base_eq(I0.p, IB.p));
    CHECK(base_eq(IB.p, IB2.p));
    for (int c = -1; c < 3; ++c) {
        CHECK_EQ(stat_of(I0.p, c, &MiyuraFrameStats::hinge_clamps), stat_of(IA.p, c, &MiyuraFrameStats::hinge_clamps));
        CHECK_EQ(stat_of(I0.p, c, &MiyuraFrameStats::speed_cap_hits), stat_of(IB.p, c, &MiyuraFrameStats::speed_cap_hits));
    }
    // 场景确实走过各路径：延迟预热轮与立即预热轮的记录事件含预热标志；P4 在预热轮不出现
    bool has_warm = false;
    for (uint32_t i = 0; i < tr.n(); ++i) {
        has_warm = has_warm || (tr.ev[i].flags & 1u);
        if (tr.ev[i].flags & 1u) CHECK(tr.ev[i].point != PT_P4);
    }
    CHECK(has_warm);
}

// ================================================================ 类别 S / H 私有状态夹具
TEST(r33_c10a7_class_s_clean_and_class_h_history) {
    Setup s = mk3();
    s.add_ext(F_S, r3::blk4());
    s.add_ext(F_H, pk({0u}));
    r3::Inst I(s.config());
    warm(I.p, s.m, 2);
    auto ext_state = [&](uint32_t id) {
        for (uint32_t i = 0; i < I.p->ext.count; ++i)
            if (I.p->ext.slots[i].d->id == id) return std::vector<uint8_t>(I.p->state + I.p->ext.slots[i].state_offset,
                                                                              I.p->state + I.p->ext.slots[i].state_offset +
                                                                                  I.p->ext.slots[i].state_bytes);
        return std::vector<uint8_t>();
    };
    auto f0 = [&](const std::vector<uint8_t>& b, int k) {
        float f;
        std::memcpy(&f, b.data() + 4 * k, 4);
        return f;
    };
    CHECK_EQ(f0(ext_state(F_H), 0), 1.0f);
    Tr tr;
    tr.attach(I.p);
    for (int i = 1; i <= 4; ++i) {
        step_o(I.p, s.m);
        // 任意两次步进之间类别 S 处于清洁态（全零）
        for (uint8_t b : ext_state(F_S)) CHECK_EQ(static_cast<int>(b), 0);
    }
    // 步内确被弄脏：P4 复位前第一次读到 1.0f，其后（已清洁）读到 0
    uint32_t dirty_first = 0, seen = 0;
    for (uint32_t i = 0; i < tr.n(); ++i)
        if (tr.ev[i].ext_id == F_S) {
            if (seen++ == 0) dirty_first = tr.ev[i].aux;
        }
    CHECK_EQ(dirty_first, fb(1.0f));
    // 类别 H：往返、compare_state 敏感
    CHECK_EQ(f0(ext_state(F_H), 0), 1.0f + 4.0f * 3.0f);  // 每步 P4 按链调用 3 次
    r3::Inst J(s.config());
    CHECK(!r3::state_eq(I.p, J.p));  // 历史不同 → 不等
    r3::Bytes snap = r3::save(I.p);
    CHECK_EQ(r3::load(J.p, snap), MIYURA_OK);
    CHECK(r3::state_eq(I.p, J.p));
    // 含 NaN 的步进整步回滚：基础区、类别 H、类别 S 逐位恢复，completed_steps 不变
    Setup sn = mk3();
    sn.add_ext(F_S, r3::blk4());
    sn.add_ext(F_H, pk({1u}));  // poison：P4 写 NaN
    r3::Inst K(sn.config());
    warm(K.p, sn.m, 2);
    const std::vector<uint8_t> before(K.p->state, K.p->state + K.p->state_bytes);
    MiyuraStatus st = MIYURA_OK;
    step_o(K.p, sn.m, FrOpt{}, &st);
    CHECK_EQ(st, MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(std::memcmp(before.data(), K.p->state, K.p->state_bytes) == 0);
    CHECK_EQ(completed(K.p), 0u);
}

// ================================================================ 排列无关与表序稳定
TEST(r33_c10a10_permutation_independence_and_table_order) {
    auto run = [&](const std::vector<uint32_t>& ids, std::string* trace, r3::Fingerprint* fp, bool with_id) {
        Setup s = mk3();
        for (uint32_t id : ids) s.add_ext(id, r3::blk4());
        r3::Inst I(s.config());
        warm(I.p, s.m, 0);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        *trace = seq(tr, with_id);
        *fp = r3::fingerprint(I.p, s.m);
    };
    std::string ta, tb, tc, td;
    r3::Fingerprint fa, fb_, fc, fd;
    run({F_RA, F_RB}, &ta, &fa, true);
    run({F_RB, F_RA}, &tb, &fb_, true);
    CHECK(ta == tb);
    CHECK(r3::fp_equal(fa, fb_));
    // 中间插第三夹具：原有两夹具的相对序不变（以 RW 之外的事件序列为准，且整实例夹具不影响其余）
    std::string filtered;
    {
        Setup s = mk3();
        for (uint32_t id : {F_RA, F_RW, F_RB}) s.add_ext(id, r3::blk4());
        r3::Inst I(s.config());
        warm(I.p, s.m, 0);
        Tr tr;
        tr.attach(I.p);
        step_o(I.p, s.m);
        filtered = seq(tr, true, 0, F_RW);
    }
    CHECK(filtered == ta);
    // 已表定项（RL，静态表序 1）排在未表定项之前，即便其编号更大；A 类整体先后
    run({F_RA, F_RL}, &tc, &fc, true);
    run({F_RL, F_RA}, &td, &fd, true);
    CHECK(tc == td);
    CHECK(tc.find("K2:0@24 K2:0@21 K2:1@24 K2:1@21") != std::string::npos);
    CHECK(tc.find("P2:0@24 P2:1@24 P2:0@21 P2:1@21") != std::string::npos);
}

// ================================================================ 注册表与优先级表规范哈希
namespace {
// 官方注册表（含预留，按编号升序）：UTF-8 无 BOM、LF 换行、\t 分列，只含数据行；单元格取原文去除反引号后的文本。
const char* kRegistryRows[10] = {
    "1\tX1\t逐节点刚度/阻尼/重力倍乘\t{1}\t草稿已起草\t1\t{1}\tK1（按链，S2-17a）\tN",
    "2\tX2\t相邻链横向连携\t{1}\t草稿已起草\t1\t{1}\tP2（整实例一次）\tN",
    "3\tX3\t位移包络与单侧背挡\t{1}\t预留，草稿已起草（第二批）\t1\t{1}\tP2（按链）\tN",
    "4\tX4\t扩展碰撞体与表面摩擦\t{1}\t预留，草稿已起草（第二批）\t1\t{1}\tC-内联、D-内联、V1（按链，S2-17f）\tS",
    "5\tX5\t参考系解算、惯性分离与瞬移保护\t{1}\t预留，草稿已起草（第二批）\t1\t{1}\tK2（按链，S2-17b）\tH",
    "6\tX6\t广义重力与静止保型\t{1}\t预留，草稿已起草（第三批）\t1\t{1}\tF1（按链，S2-17c）\tN",
    "7\tX7\t平滑椭圆锥限位\t{1}\t预留，草稿已起草（第三批）\t1\t{1}\tH1（按链，S2-17e）\tN",
    "8\tX8\t轴向弹性伸缩\t{1}\t预留，草稿已起草（第三批）\t1\t{1}\tK3（按链，S2-17d）\tN",
    "9\tX9\t链间轻量互撞\t{1}\t预留，草稿已起草（第三批）\t1\t{1}\tP3（整实例一次）\tN",
    "10\tX10\t外部节点抓取与目标牵引\t{1}\t预留，草稿已起草（第三批）\t1\t{1}\tP2（按链）\tN",
};
// 静态优先级表（按固定节序行序）：每行取 扩展点（类别）、序号、扩展（粒度）三列（位置列为说明文字不入哈希）；
// 同一节的续行首列为空。
const char* kPriorityRows[13] = {
    "K2（B）\t1\tX5（按链）",
    "P1（A）\t—\t空",
    "K1（B）\t1\tX1（按链）",
    "F1（B）\t1\tX6（按链）",
    "K3（B）\t1\tX8（按链）",
    "P2（A）\t1\tX10（按链）",
    "\t2\tX2（整实例一次）",
    "\t3\tX3（按链）",
    "C-内联、D-内联（C）\t1\tX4（按链）",
    "P3（A）\t1\tX9（整实例一次）",
    "H1（B）\t1\tX7（按链）",
    "V1（B）\t1\tX4（按链）",
    "P4（A）\t—\t空",
};
std::string hex_sha(const std::string& s) {
    uint8_t h[32];
    miyura::sha256(reinterpret_cast<const uint8_t*>(s.data()), s.size(), h);
    static const char* d = "0123456789abcdef";
    std::string r;
    for (int i = 0; i < 32; ++i) {
        r += d[h[i] >> 4];
        r += d[h[i] & 15];
    }
    return r;
}
}  // namespace
TEST(r33_c10a12_registry_and_priority_table_canonical_hash) {
    std::string a, b;
    for (const char* r : kRegistryRows) a += std::string(r) + "\n";
    for (const char* r : kPriorityRows) b += std::string(r) + "\n";
    CHECK(a.size() == 1053u);
    CHECK(b.size() == 351u);
    CHECK(hex_sha(a) == "9e5732bc650f9cdec04114f50d897431ffe5ddd64cbb2415439fb48fb831b374");
    CHECK(hex_sha(b) == "1ff3ec61ba7461cc2a423672d29488dcaa1eebc136207d0049e6f0e10b65c84b");
    CHECK(a.compare(0, 3, "\xEF\xBB\xBF") != 0);  // 无 BOM
    CHECK(a.find('\r') == std::string::npos && b.find('\r') == std::string::npos);
}

// ================================================================ (5)(6)：⑨(i1)/(i2) 全序、定位与 skip 短路
namespace {
struct Sink {
    MiyuraErrorDetail d;
    Sink() { d = r3::sentinel_detail(); }
    void reset() { d = r3::sentinel_detail(); }
    bool untouched() const { return r3::detail_untouched(d); }
};
}  // namespace
TEST(r33_c7a31_5_6_frame_block_order_enabled_content_and_skip) {
    Setup s = mk3();
    s.add_ext(F_FRAME, r3::blk4());
    s.add_ext(F_FRAME_FAIL, r3::blk4());
    r3::Inst I(s.config());
    warm(I.p, s.m, 0);
    Sink sink;
    I.p->test_frame_error_sink = &sink.d;
    auto attempt = [&](FB& fbk, MiyuraStatus* st_out, FrOpt o = FrOpt{}) {
        sink.reset();
        Frame f = mkf(s.m, completed(I.p) + 1, o);
        fbk.attach(f);
        Output out(total_nodes(s.m), total_terminals(s.m));
        *st_out = miyura_step(I.p, &f.in, &out.out);
    };
    MiyuraStatus st;
    // (i1) 步 1：乱序与重复，item_index = 首个满足 id[k] <= id[k-1] 的 k
    {
        FB b;
        b.push(F_FRAME_FAIL, {0u});
        b.push(F_FRAME, {fb(0.0f)});
        attempt(b, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.stage, 9u);
        CHECK_EQ(sink.d.substage, 9u);
        CHECK_EQ(sink.d.field_code, 0x080Au);
        CHECK_EQ(sink.d.item_index, 1);
        CHECK_EQ(sink.d.element_index, -1);
        CHECK_EQ(sink.d.chain_index, -1);
        CHECK_EQ(sink.d.node_index, -1);
        CHECK_EQ(sink.d.status, MIYURA_ERR_INVALID_ARGUMENT);
        FB d;
        d.push(F_FRAME, {fb(0.0f)});
        d.push(F_FRAME, {fb(0.0f)});
        attempt(d, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.field_code, 0x080Au);
        CHECK_EQ(sink.d.item_index, 1);
    }
    // (i1) 步 2：全数升序但含未启用扩展，item_index 为首个未启用块下标
    {
        FB b;
        b.push(F_RA, {0u});  // 0x80000021 未启用（升序在 0x27 之前）
        b.push(F_FRAME, {fb(0.0f)});
        attempt(b, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.field_code, 0x080Bu);
        CHECK_EQ(sink.d.item_index, 0);
        CHECK_EQ(sink.d.substage, 9u);
        FB c;
        c.push(F_FRAME, {fb(0.0f)});
        c.push(0x80000099u, {0u});
        attempt(c, &st);
        CHECK_EQ(sink.d.field_code, 0x080Bu);
        CHECK_EQ(sink.d.item_index, 1);
        // 同时含未启用扩展与后续乱序：步 1 先于步 2，必先报 0x080A
        FB e;
        e.push(0x80000099u, {0u});
        e.push(F_FRAME, {fb(0.0f)});
        attempt(e, &st);
        CHECK_EQ(sink.d.field_code, 0x080Au);
        CHECK_EQ(sink.d.item_index, 1);
    }
    // (i2) 块内容：私有扩展统一 0x0A01，item_index = k，element/chain/node 取扩展给出的定位
    {
        FB b;
        b.push(F_FRAME, {fb(0.0f)});
        b.push(F_FRAME_FAIL, {1u});
        attempt(b, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(sink.d.field_code, 0x0A01u);
        CHECK_EQ(sink.d.stage, 9u);
        CHECK_EQ(sink.d.substage, 9u);
        CHECK_EQ(sink.d.item_index, 1);
        CHECK_EQ(sink.d.element_index, 3);
        CHECK_EQ(sink.d.chain_index, 1);
        CHECK_EQ(sink.d.node_index, 2);
        // (i1) 两步均先于 (i2)：块 0 内容有误但块 1 未启用 → 先报 0x080B
        FB c;
        c.push(F_FRAME_FAIL, {1u});
        c.push(0x80000099u, {0u});
        attempt(c, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.field_code, 0x080Bu);
        CHECK_EQ(sink.d.item_index, 1);
        // 数据长度不为 8（struct_size 自洽）：夹具以 local 0x0002 INVALID_STRUCT_SIZE 拒收
        FB d;
        d.push(F_FRAME_FAIL, {0u, 0u});
        attempt(d, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK_EQ(sink.d.field_code, 0x0A01u);
        CHECK_EQ(sink.d.item_index, 0);
    }
    // 接收端置空：返回码相同，行为不变
    {
        I.p->test_frame_error_sink = nullptr;
        FB b;
        b.push(F_FRAME_FAIL, {1u});
        attempt(b, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_DOMAIN);
        CHECK(sink.untouched());
        I.p->test_frame_error_sink = &sink.d;
    }
    // 成功与其他阶段的失败不触碰接收端
    {
        FB b;
        b.push(F_FRAME, {fb(0.0f)});
        b.push(F_FRAME_FAIL, {0u});
        attempt(b, &st);
        CHECK_EQ(st, MIYURA_OK);
        CHECK(sink.untouched());
        FB e;
        sink.reset();
        Frame f = mkf(s.m, 999);  // 帧序号错：⑨(a)
        Output out(total_nodes(s.m), total_terminals(s.m));
        CHECK_EQ(miyura_step(I.p, &f.in, &out.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(sink.untouched());
    }
    // (6) skip == 1：乱序/坏内容于 ⑧ 短路返回 OK，不触碰接收端
    {
        FB b;
        b.push(F_FRAME_FAIL, {1u});
        b.push(F_FRAME, {fb(0.0f)});
        attempt(b, &st, FrOpt{1.0f, 0, 0, 1});
        CHECK_EQ(st, MIYURA_OK);
        CHECK(sink.untouched());
    }
    // 不接受每帧块的扩展（validate_frame 为空）收到块：以 ext_field_code(id, 0x0001) 拒收
    {
        Setup s2 = mk3();
        s2.add_ext(F_ALL, r3::blk4());
        r3::Inst J(s2.config());
        warm(J.p, s2.m, 0);
        J.p->test_frame_error_sink = &sink.d;
        sink.reset();
        FB b;
        b.push(F_ALL, {0u});
        Frame f = mkf(s2.m, 1);
        b.attach(f);
        Output out(total_nodes(s2.m), total_terminals(s2.m));
        CHECK_EQ(miyura_step(J.p, &f.in, &out.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.field_code, 0x0A01u);
        CHECK_EQ(sink.d.item_index, 0);
        // 扩展全关实例收到块：未启用
        Setup s3 = mk3();
        r3::Inst K(s3.config());
        warm(K.p, s3.m, 0);
        K.p->test_frame_error_sink = &sink.d;
        sink.reset();
        Frame f3 = mkf(s3.m, 1);
        b.attach(f3);
        CHECK_EQ(miyura_step(K.p, &f3.in, &out.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK_EQ(sink.d.field_code, 0x080Bu);
    }
}

// 批量与时间推进入口同样产出定位
TEST(r33_c7a31_batch_and_advance_report_frame_errors) {
    Setup s = mk3();
    s.add_ext(F_FRAME, r3::blk4());
    r3::Inst I(s.config()), J(s.config());
    warm(I.p, s.m, 0);
    warm(J.p, s.m, 0);
    Sink sink;
    I.p->test_frame_error_sink = &sink.d;
    J.p->test_frame_error_sink = &sink.d;
    FB bad;
    bad.push(0x80000099u, {0u});
    Frame f0 = mkf(s.m, 1), f1 = mkf(s.m, 1);
    bad.attach(f1);
    MiyuraInstance* insts[2] = {I.p, J.p};
    MiyuraFrameInput ins[2] = {f0.in, f1.in};
    Output o0(total_nodes(s.m), total_terminals(s.m)), o1(total_nodes(s.m), total_terminals(s.m));
    MiyuraFrameOutput outs[2] = {o0.out, o1.out};
    uint32_t first = 77;
    CHECK_EQ(miyura_step_batch(insts, ins, outs, 2, &first), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(first, 1u);
    CHECK_EQ(sink.d.field_code, 0x080Bu);
    CHECK_EQ(sink.d.item_index, 0);
    CHECK_EQ(completed(I.p), 0u);  // 整批不提交
    sink.reset();
    Frame f2 = mkf(s.m, 1);
    MiyuraTimeAdvanceInput a = r3::adv_of(f2);
    a.struct_size = sizeof a;
    FB bad2;
    bad2.push(F_FRAME, {fb(0.0f)});
    bad2.push(F_FRAME, {fb(0.0f)});
    bad2.build();
    a.extension_frame_count = static_cast<uint32_t>(bad2.blk.size());
    a.extension_frames = bad2.blk.data();
    uint32_t subs = 5;
    CHECK_EQ(miyura_advance_time(I.p, 1.0f / 64.0f, &a, &o0.out, &subs), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(sink.d.field_code, 0x080Au);
    CHECK_EQ(sink.d.item_index, 1);
}

// ================================================================ (7)(8) 预热抑制、无块等价、策略 2 每子步重载
TEST(r33_c7a31_7_8_deferred_warmup_suppression_and_no_block_equivalence) {
    // (8) 已启用扩展无块 ≡ 扩展全关
    {
        Setup sa = mk3(), sb = mk3();
        sa.add_ext(F_FRAME, r3::blk4());
        r3::Inst A(sa.config()), B(sb.config());
        warm(A.p, sa.m, 3);
        warm(B.p, sb.m, 3);
        for (int i = 0; i < 10; ++i) CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
        CHECK(base_eq(A.p, B.p));
    }
    // (7) 延迟预热 3 轮抑制 extension_frames 与 reset_mode，与立即预热 3 轮后同帧步进逐位一致
    for (int via = 0; via < 2; ++via) {  // 0 = miyura_step，1 = miyura_advance_time
        Setup sa = mk3(), sb = mk3();
        sa.add_ext(F_FRAME, r3::blk4());
        sb.add_ext(F_FRAME, r3::blk4());
        r3::Inst A(sa.config()), B(sb.config());
        warm(A.p, sa.m, 1);
        warm(B.p, sb.m, 1);
        for (int i = 0; i < 2; ++i) CHECK(step_o(A.p, sa.m) == step_o(B.p, sb.m));
        Tr tr;
        tr.attach(A.p);
        CHECK_EQ(miyura_set_deferred_warmup(A.p, 3), MIYURA_OK);
        warm(B.p, sb.m, 3);  // 立即预热 3 轮
        FB blk;
        blk.push(F_FRAME, {fb(0.05f)});
        r3::Bytes oa, ob;
        if (via == 0) {
            FrOpt o{1.0f, 0, 1u, 0};  // 链 0 外部重置：预热轮抑制，正式步进消费
            Frame fa = mkf(sa.m, completed(A.p) + 1, o), fbm = mkf(sb.m, completed(B.p) + 1, o);
            blk.attach(fa);
            Output xa(total_nodes(sa.m), total_terminals(sa.m)), xb(total_nodes(sb.m), total_terminals(sb.m));
            CHECK_EQ(miyura_step(A.p, &fa.in, &xa.out), MIYURA_OK);
            blk.attach(fbm);
            CHECK_EQ(miyura_step(B.p, &fbm.in, &xb.out), MIYURA_OK);
            oa = xa.bytes();
            ob = xb.bytes();
        } else {
            Frame fa = mkf(sa.m, 0), fbm = mkf(sb.m, 0);
            MiyuraTimeAdvanceInput aa = r3::adv_of(fa), ab = r3::adv_of(fbm);
            aa.struct_size = ab.struct_size = sizeof aa;
            blk.build();
            aa.extension_frame_count = ab.extension_frame_count = 1;
            aa.extension_frames = ab.extension_frames = blk.blk.data();
            Output xa(total_nodes(sa.m), total_terminals(sa.m)), xb(total_nodes(sb.m), total_terminals(sb.m));
            uint32_t na = 0, nb = 0;
            CHECK_EQ(miyura_advance_time(A.p, 3.0f / 64.0f, &aa, &xa.out, &na), MIYURA_OK);
            CHECK_EQ(miyura_advance_time(B.p, 3.0f / 64.0f, &ab, &xb.out, &nb), MIYURA_OK);
            CHECK_EQ(na, nb);
            oa = xa.bytes();
            ob = xb.bytes();
            // 策略 2 多子步：每子步原样重载本次通道——正式子步的 P4 记录均带块，预热轮均不带
            CHECK(na >= 2u);
            uint32_t p4_blocked = 0, p4_warm = 0;
            for (uint32_t i = 0; i < tr.n(); ++i) {
                if (tr.ev[i].point != PT_P4) continue;
                if (tr.ev[i].flags & 1u) ++p4_warm;
                else if (tr.ev[i].flags & 2u) ++p4_blocked;
            }
            CHECK_EQ(p4_warm, 0u);
            CHECK_EQ(p4_blocked, na * 3u);
        }
        CHECK(oa == ob);
        CHECK(base_eq(A.p, B.p));
        CHECK_EQ(completed(A.p), completed(B.p));
        // 预热轮的每个事件均不带块；正式步进的 P2 事件带块
        uint32_t warm_with_block = 0, formal_p2_block = 0;
        for (uint32_t i = 0; i < tr.n(); ++i) {
            if ((tr.ev[i].flags & 1u) && (tr.ev[i].flags & 2u)) ++warm_with_block;
            if (!(tr.ev[i].flags & 1u) && tr.ev[i].point == PT_P2 && (tr.ev[i].flags & 2u)) ++formal_p2_block;
        }
        CHECK_EQ(warm_with_block, 0u);
        CHECK(formal_p2_block >= 2u);
        CHECK_EQ(count_point(tr, PT_P2, NONE - 1, true), 6u);  // 3 轮 × 2 个分阶段链：预热轮扩展点照常触发
        CHECK_EQ(count_point(tr, PT_P4, NONE - 1, true), 0u);
    }
    // 块确实生效：同一步进有块与无块输出不同
    {
        Setup sa = mk3(), sb = mk3();
        sa.add_ext(F_FRAME, r3::blk4());
        sb.add_ext(F_FRAME, r3::blk4());
        r3::Inst A(sa.config()), B(sb.config());
        warm(A.p, sa.m, 2);
        warm(B.p, sb.m, 2);
        FB blk;
        blk.push(F_FRAME, {fb(0.05f)});
        Frame fa = mkf(sa.m, 1);
        blk.attach(fa);
        Output xa(total_nodes(sa.m), total_terminals(sa.m));
        CHECK_EQ(miyura_step(A.p, &fa.in, &xa.out), MIYURA_OK);
        CHECK(xa.bytes() != step_o(B.p, sb.m));
    }
}

TFW_MAIN()
