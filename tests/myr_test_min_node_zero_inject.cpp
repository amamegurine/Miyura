// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// C1 碰撞体起始节点 min_node、C2 零速度注入（MiyuraChainDescEx，struct_size 176）。全部经公开 C ABI。
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <vector>

#include "r4_alloc.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

using Bytes = std::vector<uint8_t>;

// 以 MiyuraChainDescEx 布局重建模型（新字段按参数给出）；对象建好后不可移动
struct Ex {
    std::vector<MiyuraChainDescEx> chains;
    std::vector<std::vector<uint8_t>> pmn, smn;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
    Ex(const Model& m, uint32_t flags, const std::vector<uint8_t>& prim_min, uint32_t size = sizeof(MiyuraChainDescEx)) {
        const size_t n = m.chains.size();
        chains.resize(n);
        pmn.assign(n, prim_min);
        smn.assign(n, std::vector<uint8_t>());
        for (size_t c = 0; c < n; ++c) {
            std::memset(&chains[c], 0, sizeof chains[c]);
            chains[c].base = m.chains[c];
            chains[c].base.struct_size = size;
            chains[c].primary_collider_min_node = prim_min.empty() ? nullptr : pmn[c].data();
            chains[c].flags = flags;
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains.data());
        cfg = m.cfg;
        cfg.model = &desc;
    }
};

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(const MiyuraInstanceConfig* c) { CHECK_EQ(miyura_create(c, &p), MIYURA_OK); }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

MiyuraStaticCollider ssphere(float r, MiyuraVec3 a) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = 1;
    c.bone_id_b = MIYURA_BONE_ID_NONE;
    c.radius = r;
    c.point_a = a;
    return c;
}
MiyuraBoneTransform bone(float x, float y, float z) {
    MiyuraBoneTransform b{};
    b.bone_id = 1;
    b.transform = mat_translate(x, y, z);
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
Bytes save(const MiyuraInstance* p) {
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(p, &n), MIYURA_OK);
    Bytes b(n);
    CHECK_EQ(miyura_save_state(p, b.data(), n), MIYURA_OK);
    return b;
}

void warm_far(MiyuraInstance* p, const Model& m, uint32_t rounds) {
    Frame f = make_frame(m, 1, 1.0f);
    if (!m.prim[0].empty()) f.bones.assign(1, bone(1000.0f, 0, 0));
    f.finalize();
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(p, &w, rounds, nullptr), MIYURA_OK);
}

MiyuraFrameStats stats(const MiyuraInstance* p) {
    MiyuraFrameStats s{};
    s.struct_size = sizeof s;
    CHECK_EQ(miyura_read_frame_stats(p, 0, &s), MIYURA_OK);
    return s;
}

// 一步（碰撞骨骼在 (bx, by, bz)）后的帧统计与输出字节
struct One {
    MiyuraFrameStats s;
    Bytes out;
};
One one_step(const MiyuraInstanceConfig* cfg, const Model& m, float bx, float by, float bz) {
    Inst I(cfg);
    warm_far(I.p, m, 2);
    Frame f = make_frame(m, 1, 1.0f);
    if (!m.prim[0].empty()) f.bones.assign(1, bone(bx, by, bz));
    f.finalize();
    Output o(total_nodes(m), total_terminals(m));
    CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
    return One{stats(I.p), o.bytes()};
}

// ---------------------------------------------------------------- C1 点碰撞
Model point_model() {
    Model m = hanging_chain(5, 0.1f);  // 节点 k 在 (0, -0.1k, 0)
    m.prim[0].push_back(ssphere(0.01f, {0.005f, -0.3f, 0.0f}));  // 只够得着节点 3
    m.finalize();
    return m;
}

}  // namespace

TEST(q0449_c1_point_min_node_masks_nodes_below) {
    Model m = point_model();
    One legacy = one_step(&m.cfg, m, 0, 0, 0);  // 152 字节旧布局
    CHECK(legacy.s.point_hits_primary >= 1u);
    for (uint8_t mn = 0; mn <= 3; ++mn) {
        Ex e(m, 0, {mn});
        One r = one_step(&e.cfg, m, 0, 0, 0);
        CHECK(r.s.point_hits_primary >= 1u);  // 节点 3 >= min_node
        if (mn == 0) CHECK(r.out == legacy.out);  // 默认 0 与旧行为逐位一致
    }
    Ex e4(m, 0, {4});
    One r4 = one_step(&e4.cfg, m, 0, 0, 0);
    CHECK_EQ(r4.s.point_hits_primary, 0u);
    Model none = hanging_chain(5, 0.1f);  // 无碰撞体：屏蔽后输出应与之一致
    One ref = one_step(&none.cfg, none, 0, 0, 0);
    CHECK(r4.out == ref.out);
    CHECK(legacy.out != ref.out);
}

TEST(q0449_c1_segment_min_node_masks_segments_below) {
    Model m = hanging_chain(5, 0.1f);
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.prim[0].push_back(ssphere(0.01f, {0.005f, -0.25f, 0.0f}));  // 骨段 s=2（节点 2 到 3）中点，距两端点 0.05 > 0.03
    m.finalize();
    One legacy = one_step(&m.cfg, m, 0, 0, 0);
    CHECK(legacy.s.segment_hits_primary >= 1u);
    CHECK_EQ(legacy.s.point_hits_primary, 0u);
    for (uint8_t mn = 0; mn <= 2; ++mn) {
        Ex e(m, 0, {mn});
        One r = one_step(&e.cfg, m, 0, 0, 0);
        CHECK(r.s.segment_hits_primary >= 1u);
        if (mn == 0) CHECK(r.out == legacy.out);
    }
    Ex e3(m, 0, {3});
    One r3 = one_step(&e3.cfg, m, 0, 0, 0);
    CHECK_EQ(r3.s.segment_hits_primary, 0u);
}

TEST(q0449_validation_and_struct_size_compat) {
    Model m = point_model();
    uint8_t d_old[32], d_ex0[32], d_ex1[32], d_fl[32];
    CHECK_EQ(miyura_compute_model_digest(&m.desc, 1, d_old), MIYURA_OK);
    Ex e0(m, 0, {0});
    CHECK_EQ(miyura_compute_model_digest(&e0.desc, 1, d_ex0), MIYURA_OK);
    CHECK(std::memcmp(d_old, d_ex0, 32) == 0);  // 全默认：摘要与旧布局相同
    Ex e1(m, 0, {1});
    CHECK_EQ(miyura_compute_model_digest(&e1.desc, 1, d_ex1), MIYURA_OK);
    CHECK(std::memcmp(d_old, d_ex1, 32) != 0);
    Ex ef(m, MIYURA_CHAIN_FLAG_ZERO_INJECT, {});
    CHECK_EQ(miyura_compute_model_digest(&ef.desc, 1, d_fl), MIYURA_OK);
    CHECK(std::memcmp(d_old, d_fl, 32) != 0);

    MiyuraInstance* p = nullptr;
    // 非法值
    Ex bad1(m, 0, {5});  // min_node >= node_count
    CHECK_EQ(miyura_validate_config(&bad1.cfg, nullptr), MIYURA_ERR_INVALID_DOMAIN);
    Ex bad2(m, 128u, {});  // 位 6 已登记  // 未知标志位（位 0..3 为 C2/C3/C4/C5，位 4、5 为 HINGE_YIELD / SEG_CAPSULE_DIMLESS）
    CHECK_EQ(miyura_validate_config(&bad2.cfg, nullptr), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    Ex bad3(m, 0, {});
    bad3.chains[0].reserved2 = 1;
    CHECK_EQ(miyura_validate_config(&bad3.cfg, nullptr), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    // 合法：176 与 152（旧）；(152,176) 内尾部全零合法、非零拒收；> 176 尾部非零拒收
    Ex ok(m, 0, {2});
    CHECK_EQ(miyura_validate_config(&ok.cfg, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_validate_config(&m.cfg, nullptr), MIYURA_OK);
    {
        Ex mid(m, 0, {}, 160);
        CHECK_EQ(miyura_validate_config(&mid.cfg, nullptr), MIYURA_OK);
        mid.chains[0].reserved2 = 0;
        mid.chains[0].flags = 1;  // 偏移 168 > 160：struct_size 之外，不读取
        CHECK_EQ(miyura_validate_config(&mid.cfg, nullptr), MIYURA_OK);
    }
    (void)p;
}

// ---------------------------------------------------------------- C2
namespace {

// 36 节、节长 0.036、铰链 ±0.2 rad，初始沿 +X 水平伸出，重力下垂（头发外拱后被夹紧的情形）
Model long_chain() {
    Model m = hanging_chain(36, 0.036f);
    m.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    m.chains[0].gravity = 0.004f;
    m.chains[0].stiffness = 0.0f;
    for (auto& n : m.nodes[0]) {
        n.hinge_min[0] = n.hinge_min[1] = -0.2f;
        n.hinge_max[0] = n.hinge_max[1] = 0.2f;
    }
    m.finalize();
    return m;
}

struct Run {
    float vmax = 0.0f;  // 帧间最大节点位移（米 / 帧）
    float vmax_after = 0.0f;
    Bytes last_state;
    Bytes outs;
};

float disp(const std::vector<MiyuraVec3>& a, const std::vector<MiyuraVec3>& b) {
    float mx = 0.0f;
    for (size_t i = 1; i < a.size(); ++i) {  // 跳过根
        const float dx = a[i].x - b[i].x, dy = a[i].y - b[i].y, dz = a[i].z - b[i].z;
        const float d = std::sqrt(dx * dx + dy * dy + dz * dz);
        if (d > mx) mx = d;
    }
    return mx;
}

Run run_frames(const MiyuraInstanceConfig* cfg, const Model& m, int frames, bool move_bone) {
    Inst I(cfg);
    warm_far(I.p, m, 2);
    Run r;
    Output o(total_nodes(m), total_terminals(m));
    std::vector<MiyuraVec3> prev;
    for (int i = 1; i <= frames; ++i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        if (!m.prim[0].empty()) f.bones.assign(1, bone(move_bone && i >= 3 ? 0.0f : 1000.0f, 0, 0));
        f.finalize();
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        if (!prev.empty()) {
            const float d = disp(o.pos, prev);
            if (d > r.vmax) r.vmax = d;
            if (i > 6 && d > r.vmax_after) r.vmax_after = d;
        }
        prev = o.pos;
        const Bytes b = o.bytes();
        r.outs.insert(r.outs.end(), b.begin(), b.end());
    }
    r.last_state = save(I.p);
    return r;
}

}  // namespace

TEST(q0449_c2_long_chain_hinge_no_blowup) {
    Model m = long_chain();
    Run off = run_frames(&m.cfg, m, 120, false);
    Ex e(m, MIYURA_CHAIN_FLAG_ZERO_INJECT, {});
    Run on = run_frames(&e.cfg, m, 120, false);
    std::printf("  [c2 long chain] vmax off=%.4f on=%.4f m/frame (%.2f / %.2f m/s @60Hz)\n", off.vmax, on.vmax,
                off.vmax * 60.0f, on.vmax * 60.0f);
    CHECK(off.vmax * 60.0f > 3.0f);  // 复现炸开
    CHECK(on.vmax * 60.0f < 1.5f);
    // 开关关闭（旧布局与 176 布局标志 0）逐位一致
    Ex e0(m, 0, {});
    Run off2 = run_frames(&e0.cfg, m, 120, false);
    CHECK(off.outs == off2.outs);
    CHECK(off.last_state == off2.last_state);
}

TEST(q0449_c2_first_frame_deep_burial_no_velocity) {
    Model m = hanging_chain(4, 0.1f);
    m.prim[0].push_back(ssphere(0.15f, {0.0f, -0.2f, 0.0f}));  // 帧 3 起覆盖节点 1..3（深埋）
    m.finalize();
    Run off = run_frames(&m.cfg, m, 20, true);
    Ex e(m, MIYURA_CHAIN_FLAG_ZERO_INJECT, {});
    Run on = run_frames(&e.cfg, m, 20, true);
    std::printf("  [c2 burial] vmax_after off=%.4f on=%.4f m/frame\n", off.vmax_after, on.vmax_after);
    CHECK(on.vmax_after * 60.0f < 1.5f);
}

TEST(q0449_c2_online_batch_segmented_bitwise_and_zero_alloc) {
    Model m = long_chain();
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.prim[0].push_back(ssphere(0.1f, {0.3f, -0.1f, 0.0f}));
    m.finalize();
    Ex e(m, MIYURA_CHAIN_FLAG_ZERO_INJECT, {1});
    const int N = 80, cut = 33;
    auto frame = [&](int i) {
        Frame f = make_frame(m, static_cast<uint64_t>(i), 1.0f);
        f.bones.assign(1, bone(i >= 2 ? 0.0f : 1000.0f, 0, 0));
        if (i == 50) f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE;
        f.finalize();
        return f;
    };
    // 在线
    Inst A(&e.cfg);
    warm_far(A.p, m, 2);
    Output o(total_nodes(m), total_terminals(m));
    Bytes on, mid;
    for (int i = 1; i <= N; ++i) {
        Frame f = frame(i);
        CHECK_EQ(miyura_step(A.p, &f.in, &o.out), MIYURA_OK);
        const Bytes b = o.bytes();
        on.insert(on.end(), b.begin(), b.end());
        if (i == cut) mid = save(A.p);
    }
    const Bytes sA = save(A.p);
    // 离线批量入口
    Inst B(&e.cfg);
    warm_far(B.p, m, 2);
    Bytes off;
    for (int i = 1; i <= N; ++i) {
        Frame f = frame(i);
        MiyuraInstance* arr[1] = {B.p};
        uint32_t idx = 0;
        CHECK_EQ(miyura_step_batch(arr, &f.in, &o.out, 1, &idx), MIYURA_OK);
        const Bytes b = o.bytes();
        off.insert(off.end(), b.begin(), b.end());
    }
    CHECK(off == on);
    CHECK(save(B.p) == sA);
    // 分段：另一新实例载入第 cut 帧存档后续跑
    Inst C(&e.cfg);
    CHECK_EQ(miyura_load_state(C.p, mid.data(), static_cast<uint32_t>(mid.size())), MIYURA_OK);
    Bytes seg;
    for (int i = cut + 1; i <= N; ++i) {
        Frame f = frame(i);
        CHECK_EQ(miyura_step(C.p, &f.in, &o.out), MIYURA_OK);
        const Bytes b = o.bytes();
        seg.insert(seg.end(), b.begin(), b.end());
    }
    const size_t per = on.size() / static_cast<size_t>(N);
    CHECK(Bytes(on.begin() + static_cast<long>(per * cut), on.end()) == seg);
    CHECK(save(C.p) == sA);
    // 零分配
    std::vector<Frame> frames;
    for (int i = 1; i <= 20; ++i) frames.push_back(frame(N + i));
    size_t allocs;
    {
        AllocScope sc;
        for (auto& f : frames) CHECK_EQ(miyura_step(A.p, &f.in, &o.out), MIYURA_OK);
        allocs = sc.count();
    }
    CHECK_EQ(allocs, size_t(0));
}

// ---------------------------------------------------------------- C3
namespace {

std::vector<uint32_t> x1_kv_block(const std::vector<float>& kv) {
    std::vector<uint32_t> w;
    w.push_back(static_cast<uint32_t>(16 + 4 * kv.size()));
    w.push_back(static_cast<uint32_t>(kv.size()));
    w.push_back(0u);
    w.push_back(0u);
    for (float f : kv) w.push_back(tfw::fbits(f));
    return w;
}

MiyuraMat4x4 mat_rot_x(double a) {
    const float c = static_cast<float>(std::cos(a));
    const float s = static_cast<float>(std::sin(a));
    MiyuraMat4x4 m = mat_identity();
    m.m[5] = c;  m.m[6] = -s;
    m.m[9] = s;  m.m[10] = c;
    return m;
}

MiyuraMat4x4 mat_rot_y(double a) {
    const float c = static_cast<float>(std::cos(a));
    const float s = static_cast<float>(std::sin(a));
    MiyuraMat4x4 m = mat_identity();
    m.m[0] = c;  m.m[2] = s;
    m.m[8] = -s; m.m[10] = c;
    return m;
}

bool all_finite(const Output& o) {
    for (const auto& p : o.pos) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return false;
    }
    for (const auto& m : o.mu) {
        for (float v : m.m)
            if (!std::isfinite(v)) return false;
    }
    return true;
}

// 25 节 40°~81° 大弯角螺旋链（零重力、K=0.60、r_air=0.90）
Model spiral_chain_25() {
    constexpr uint32_t N = 25;
    constexpr float L = 0.05f;
    Model m = hanging_chain(N, L);
    m.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    m.chains[0].gravity = 0.0f;
    m.chains[0].stiffness = 0.60f;
    m.chains[0].air_resistance = 0.90f;
    m.chains[0].wetness = 0.0f;
    for (uint32_t i = 0; i + 1 < N; ++i) {
        const double deg = 40.0 + (41.0 * static_cast<double>(i)) / static_cast<double>(N - 2);
        const double rad = deg * 3.14159265358979323846 / 180.0;
        const double phi = 0.35 * static_cast<double>(i);  // 3D 螺旋扭转
        const double s = std::sin(rad);
        auto& nd = m.nodes[0][i];
        nd.rest_length = L;
        nd.rest_local_target = {
            static_cast<float>(L * std::cos(rad)),
            static_cast<float>(L * s * std::cos(phi)),
            static_cast<float>(L * s * std::sin(phi)),
        };
        nd.hinge_min[0] = nd.hinge_min[1] = -3.14f;
        nd.hinge_max[0] = nd.hinge_max[1] = 3.14f;
    }
    m.finalize();
    return m;
}

}  // namespace

TEST(w5_c3_validation_digest_hot_update_and_compat) {
    Model m = point_model();
    m.chains[0].stiffness = 0.30f;
    m.finalize();

    uint8_t d0[32], d_zi[32], d_ps[32], d_both[32];
    CHECK_EQ(miyura_compute_model_digest(&m.desc, 1, d0), MIYURA_OK);
    Ex e_zi(m, MIYURA_CHAIN_FLAG_ZERO_INJECT, {});
    Ex e_ps(m, MIYURA_CHAIN_FLAG_PASSIVE_STIFF, {});
    Ex e_both(m, MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF, {});
    CHECK_EQ(miyura_validate_config(&e_ps.cfg, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_validate_config(&e_both.cfg, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&e_zi.desc, 1, d_zi), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&e_ps.desc, 1, d_ps), MIYURA_OK);
    CHECK_EQ(miyura_compute_model_digest(&e_both.desc, 1, d_both), MIYURA_OK);
    CHECK(std::memcmp(d0, d_ps, 32) != 0);
    CHECK(std::memcmp(d_zi, d_ps, 32) != 0);
    CHECK(std::memcmp(d_ps, d_both, 32) != 0);

    // flags == 0 行为与旧结构体逐位一致
    Ex e0(m, 0, {});
    Run leg = run_frames(&m.cfg, m, 30, false);
    Run ex0 = run_frames(&e0.cfg, m, 30, false);
    CHECK(leg.outs == ex0.outs);
    CHECK(leg.last_state == ex0.last_state);

    // miyura_update_params 热切换 PASSIVE_STIFF 零分配无错，且 dt == 0 帧不读未初始化 keff
    Inst I(&e0.cfg);
    warm_far(I.p, m, 2);
    Output o(total_nodes(m), total_terminals(m));
    Frame f0 = make_frame(m, 1, 0.0f);
    if (!m.prim[0].empty()) f0.bones.assign(1, bone(1000.0f, 0, 0));
    f0.finalize();
    Frame f1 = make_frame(m, 2, 1.0f);
    if (!m.prim[0].empty()) f1.bones.assign(1, bone(1000.0f, 0, 0));
    f1.finalize();
    Frame f2 = make_frame(m, 3, 1.0f);
    if (!m.prim[0].empty()) f2.bones.assign(1, bone(1000.0f, 0, 0));
    f2.finalize();
    size_t allocs = 0;
    {
        AllocScope sc;
        CHECK_EQ(miyura_update_params(I.p, &e_both.cfg, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_step(I.p, &f0.in, &o.out), MIYURA_OK);  // dt == 0 重置/静止帧
        CHECK_EQ(miyura_step(I.p, &f1.in, &o.out), MIYURA_OK);
        CHECK_EQ(miyura_update_params(I.p, &e0.cfg, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_step(I.p, &f2.in, &o.out), MIYURA_OK);
        allocs = sc.count();
    }
    CHECK_EQ(allocs, size_t(0));
    CHECK(all_finite(o));
}

TEST(w5_c3_spiral_zero_gravity_no_self_excite) {
    Model m = spiral_chain_25();
    Ex e(m, MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF, {});
    Inst I(&e.cfg);
    Output o(total_nodes(m), total_terminals(m));

    // 获取零重力静止平衡位置（按静止递推）
    Frame f_rest = make_frame(m, 1, 0.0f);
    f_rest.finalize();
    CHECK_EQ(miyura_step(I.p, &f_rest.in, &o.out), MIYURA_OK);
    // 经 500 帧静止自由松弛确保 rest_pos 为精确静止位
    for (int t = 2; t <= 200; ++t) {
        Frame ft = make_frame(m, static_cast<uint64_t>(t), 1.0f);
        ft.finalize();
        CHECK_EQ(miyura_step(I.p, &ft.in, &o.out), MIYURA_OK);
    }
    const std::vector<MiyuraVec3> rest_pos = o.pos;

    // 施加 1 mm 扰动并跑 500 帧
    Inst I2(&e.cfg);
    std::vector<MiyuraResetPose> pert(m.chains[0].node_count - 1);
    for (size_t i = 0; i < pert.size(); ++i) {
        pert[i].local_position = {rest_pos[i + 1].x, rest_pos[i + 1].y + 0.001f, rest_pos[i + 1].z};
        pert[i].local_velocity = {0.0f, 0.0f, 0.0f};
    }
    std::vector<MiyuraVec3> prev;
    float end_v_mps = 0.0f;
    for (int t = 1; t <= 500; ++t) {
        Frame ft = make_frame(m, static_cast<uint64_t>(t), 1.0f);
        if (t == 1) {
            ft.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
            ft.poses[0] = pert;
        }
        ft.finalize();
        CHECK_EQ(miyura_step(I2.p, &ft.in, &o.out), MIYURA_OK);
        CHECK(all_finite(o));
        if (t == 500) end_v_mps = disp(o.pos, prev) * 60.0f;
        prev = o.pos;
    }
    const float final_disp_cm = disp(o.pos, rest_pos) * 100.0f;
    std::printf("  [w5 c3 spiral 25] final_disp=%.6f cm, end_v=%.6e m/s\n", final_disp_cm, end_v_mps);
    CHECK(final_disp_cm < 0.001f);
    CHECK(end_v_mps < 1e-4f);
}

TEST(w5_c3_continuity_along_x1_kv_to_zero) {
    Model m = hanging_chain(8, 0.05f);
    m.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    m.chains[0].gravity = 0.004f;
    m.chains[0].stiffness = 0.05f;  // 固定 k_stiff > 0，不跨阶跃
    m.chains[0].air_resistance = 0.85f;
    for (size_t i = 0; i < m.nodes[0].size(); ++i) {
        m.nodes[0][i].rest_local_target = {0.045f, -0.0217945f, 0.0f};
        m.nodes[0][i].hinge_min[0] = m.nodes[0][i].hinge_min[1] = -3.14f;
        m.nodes[0][i].hinge_max[0] = m.nodes[0][i].hinge_max[1] = 3.14f;
    }
    m.finalize();

    // 构造相同的非退化初始姿态（沿 +X 水平伸出），测试单帧从完全相同初态出发沿 X1 Kv -> 0 的连续退化
    std::vector<MiyuraResetPose> init_poses(m.chains[0].node_count - 1);
    for (size_t i = 0; i < init_poses.size(); ++i) {
        init_poses[i].local_position = {0.05f * static_cast<float>(i + 1), 0.0f, 0.0f};
        init_poses[i].local_velocity = {0.0f, 0.0f, 0.0f};
    }

    auto run_one = [&](uint32_t flags, float kv_val) {
        Ex ex(m, flags, {});
        std::vector<uint32_t> blk = x1_kv_block(std::vector<float>(m.chains[0].node_count - 1, kv_val));
        MiyuraExtensionSelection sel{};
        sel.struct_size = sizeof sel;
        sel.extension_id = 1u;  // X1
        sel.version = 1u;
        sel.params_bytes = static_cast<uint32_t>(blk.size() * sizeof(uint32_t));
        sel.params = blk.data();
        ex.cfg.extension_count = 1u;
        ex.cfg.extensions = &sel;
        Inst I(&ex.cfg);
        Frame f = make_frame(m, 1, 1.0f);
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        f.poses[0] = init_poses;
        f.finalize();
        Output o(total_nodes(m), total_terminals(m));
        CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
        return o.pos;
    };

    const auto ref_old0 = run_one(0u, 0.0f);
    const float kvs[4] = {1e-2f, 1e-4f, 1e-6f, 0.0f};
    float diffs[4] = {};
    for (int i = 0; i < 4; ++i) {
        const auto pos = run_one(MIYURA_CHAIN_FLAG_PASSIVE_STIFF, kvs[i]);
        diffs[i] = disp(pos, ref_old0);
    }
    std::printf("  [w5 c3 x1 continuity] diff vs OLD(Kv=0): 1e-2=%.6e, 1e-4=%.6e, 1e-6=%.6e, 0=%.6e m\n",
                diffs[0], diffs[1], diffs[2], diffs[3]);
    CHECK(diffs[0] > diffs[1]);
    CHECK(diffs[1] > diffs[2]);
    CHECK(diffs[2] < 1e-7f);
    CHECK(diffs[3] <= 1e-7f);
    // C3(Kv=0) 与自身严格确定
    const auto ref_c30 = run_one(MIYURA_CHAIN_FLAG_PASSIVE_STIFF, 0.0f);
    CHECK_EQ(disp(ref_c30, run_one(MIYURA_CHAIN_FLAG_PASSIVE_STIFF, 0.0f)), 0.0f);
}

TEST(w5_c3_3d_parent_rotation_and_singularities) {
    // (a) 3D 父旋转：pitch +90°, -90°, 180° 倒立
    const MiyuraMat4x4 rots[4] = {
        mat_rot_x(1.5707963267948966),
        mat_rot_x(-1.5707963267948966),
        mat_rot_x(3.1415926535897932),
        mat_rot_y(1.5707963267948966),
    };
    Model m = spiral_chain_25();
    m.chains[0].gravity = 0.004f;
    m.finalize();
    Ex ex(m, MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF, {});
    for (int r = 0; r < 4; ++r) {
        Inst I(&ex.cfg);
        // 在对应 3D 父旋转下预热 60 轮使 25 节链从全零初态充分展开至该旋转下的平衡态
        {
            Frame fw = make_frame(m, 1, 1.0f);
            fw.parents[0] = rots[r];
            fw.finalize();
            MiyuraWarmupInput w = warm_of(fw);
            CHECK_EQ(miyura_warmup(I.p, &w, 60, nullptr), MIYURA_OK);
        }
        Output o(total_nodes(m), total_terminals(m));
        std::vector<MiyuraVec3> prev;
        float vmax = 0.0f, end_v = 0.0f;
        for (int t = 1; t <= 60; ++t) {
            Frame ft = make_frame(m, static_cast<uint64_t>(t), 1.0f);
            ft.parents[0] = rots[r];
            ft.finalize();
            CHECK_EQ(miyura_step(I.p, &ft.in, &o.out), MIYURA_OK);
            CHECK(all_finite(o));
            if (t > 1) {
                float d = disp(o.pos, prev);
                if (d > vmax) vmax = d;
                if (t == 60) end_v = d * 60.0f;
            }
            prev = o.pos;
        }
        std::printf("  [w5 c3 3d rot %d] vmax=%.4f m/s, end_v=%.4f m/s\n", r, vmax * 60.0f, end_v);
        CHECK(vmax * 60.0f < 10.0f);
        CHECK(end_v < 0.5f);
    }

    // (b) 奇异点：180° 折返骨节 + 零长骨节
    Model ms = hanging_chain(6, 0.05f);
    ms.chains[0].base_root_rotation = {0.0f, 0.0f, 0.0f};
    ms.chains[0].gravity = 0.002f;
    ms.chains[0].stiffness = 0.50f;
    ms.chains[0].air_resistance = 0.90f;
    ms.nodes[0][1].rest_local_target = {-0.05f, 0.0f, 0.0f};  // 180° 折返
    ms.nodes[0][2].rest_length = 0.0f;                         // 零长骨节
    ms.nodes[0][2].rest_local_target = {0.0f, 0.0f, 0.0f};
    ms.nodes[0][3].rest_local_target = {-0.049998f, 0.000436f, 0.0f};  // 179.5°
    for (auto& nd : ms.nodes[0]) {
        nd.hinge_min[0] = nd.hinge_min[1] = -3.14f;
        nd.hinge_max[0] = nd.hinge_max[1] = 3.14f;
    }
    ms.finalize();
    Ex exs(ms, MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF, {});
    Inst Is(&exs.cfg);
    Output os(total_nodes(ms), total_terminals(ms));
    std::vector<MiyuraVec3> prevs;
    float end_v = 0.0f;
    for (int t = 1; t <= 120; ++t) {
        Frame ft = make_frame(ms, static_cast<uint64_t>(t), 1.0f);
        ft.finalize();
        CHECK_EQ(miyura_step(Is.p, &ft.in, &os.out), MIYURA_OK);
        CHECK(all_finite(os));
        if (t == 120) end_v = disp(os.pos, prevs) * 60.0f;
        prevs = os.pos;
    }
    std::printf("  [w5 c3 singularities] 180deg+zero-len end_v=%.6f m/s\n", end_v);
    CHECK(end_v < 0.1f);
}

// ---------------------------------------------------------------- C4（P3 后静态二次保护）与 C5（闭合壳体单向外推 + 活体弦面阻挡）
namespace {

struct X9Rec {
    uint32_t group, coll, first, flags;
    float scale;
};

Bytes build_x9_params(uint32_t iters, float stiff, const std::vector<X9Rec>& recs) {
    const uint32_t C = static_cast<uint32_t>(recs.size());
    const uint32_t ss = 16u + 20u * C;
    Bytes b(ss, 0);
    auto wr_u = [&](size_t o, uint32_t v) { std::memcpy(&b[o], &v, 4); };
    auto wr_f = [&](size_t o, float v) { std::memcpy(&b[o], &v, 4); };
    wr_u(0, ss);
    wr_u(4, C);
    wr_u(8, iters);
    wr_f(12, stiff);
    for (uint32_t c = 0; c < C; ++c) {
        const size_t o = 16u + 20u * static_cast<size_t>(c);
        wr_u(o + 0, recs[c].group);
        wr_u(o + 4, recs[c].coll);
        wr_u(o + 8, recs[c].first);
        wr_u(o + 12, recs[c].flags);
        wr_f(o + 16, recs[c].scale);
    }
    return b;
}

// 按链独立标志组装 MiyuraChainDescEx + 可选 X9 扩展
struct ExX9 {
    std::vector<MiyuraChainDescEx> chains;
    MiyuraModelDesc desc{};
    Bytes x9_bytes;
    MiyuraExtensionSelection ext{};
    MiyuraInstanceConfig cfg{};
    ExX9(const Model& m, const std::vector<uint32_t>& per_chain_flags, const Bytes& x9) : x9_bytes(x9) {
        const size_t n = m.chains.size();
        chains.resize(n);
        for (size_t c = 0; c < n; ++c) {
            std::memset(&chains[c], 0, sizeof chains[c]);
            chains[c].base = m.chains[c];
            chains[c].base.struct_size = sizeof(MiyuraChainDescEx);
            chains[c].flags = c < per_chain_flags.size() ? per_chain_flags[c] : 0u;
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(chains.data());
        ext.struct_size = sizeof ext;
        ext.extension_id = 9u;
        ext.version = 1u;
        ext.params_bytes = static_cast<uint32_t>(x9_bytes.size());
        ext.params = x9_bytes.data();
        cfg = m.cfg;
        cfg.model = &desc;
        cfg.extension_count = x9_bytes.empty() ? 0u : 1u;
        cfg.extensions = x9_bytes.empty() ? nullptr : &ext;
    }
};

// 添加一条竖直垂挂的群组链，根在 (rx, ry, rz)，共 N 节点、节长 L，向 (dx, -1, dz) 单位方向延伸
void add_group_chain(Model& m, uint32_t N, float L, float r, float w, float rx, float ry, float rz, float dx = 0.0f,
                     float dz = 0.0f) {
    const uint32_t c = static_cast<uint32_t>(m.chains.size());
    MiyuraChainDesc ch{};
    ch.struct_size = sizeof ch;
    ch.has_external_parent = 1;
    ch.collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    ch.compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
    ch.first_pass_priority = 1;
    ch.node_count = N;
    ch.target_chain_index = -1;
    ch.root_radius = r;
    ch.local_root_offset = {rx, ry, rz};
    ch.base_root_rotation = {0.0f, 0.0f, -1.5707963f};  // +X 朝 -Y
    ch.gravity = 0.0f;
    ch.stiffness = 0.0f;
    ch.air_resistance = 0.05f;
    m.chains.push_back(ch);
    m.nodes.emplace_back(N - 1);
    m.prim.emplace_back();
    m.sec.emplace_back();
    m.comps.emplace_back(N - 1);
    const float inv = 1.0f / std::sqrt(dx * dx + 1.0f + dz * dz);
    for (uint32_t i = 0; i + 1 < N; ++i) {
        MiyuraNodeDesc& nd = m.nodes[c][i];
        nd.struct_size = sizeof nd;
        nd.rest_length = L;
        nd.collision_radius = r;
        nd.weight = w;
        nd.rest_local_target = {L, 0.0f, 0.0f};
        nd.hinge_min[0] = nd.hinge_min[1] = -3.14f;
        nd.hinge_max[0] = nd.hinge_max[1] = 3.14f;
        nd.rotation_axis_order = MIYURA_AXIS_ORDER_ZY;
    }
    // 将基旋转对齐到 (dx, -1, dz)：当 dx == 0 && dz == 0 时已精确沿 -Y；外倾时用节点静止局部目标偏斜
    if (dx != 0.0f || dz != 0.0f) {
        // 用 base_root_rotation = 0，直接靠 reset_poses 或 local_root_offset 放置；此处简化把倾角转入 rest_local_target（仅用于对照）
        (void)inv;
    }
}

MiyuraMat4x4 mul_mat4(const MiyuraMat4x4& A, const MiyuraMat4x4& B) {
    MiyuraMat4x4 R{};
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) {
            float s = 0.0f;
            for (int k = 0; k < 4; ++k) s += A.m[r * 4 + k] * B.m[k * 4 + c];
            R.m[r * 4 + c] = s;
        }
    return R;
}

MiyuraMat4x4 rot_y(float a) {
    MiyuraMat4x4 M = mat_identity();
    const float c = std::cos(a), s = std::sin(a);
    M.m[0] = c;  M.m[2] = s;
    M.m[8] = -s; M.m[10] = c;
    return M;
}

MiyuraMat4x4 rot_x(float a) {
    MiyuraMat4x4 M = mat_identity();
    const float c = std::cos(a), s = std::sin(a);
    M.m[5] = c;  M.m[6] = -s;
    M.m[9] = s;  M.m[10] = c;
    return M;
}

}  // namespace

TEST(q0450_c4_post_p3_static_blocks_x9_inward_push) {
    // 链 0（发链，3 节点，r = 0.02）在 x = 0 竖直下垂（y = 0.4, 0.2, 0.0）；
    // 静态骨盆球在 (-0.08, 0.0, 0.0)，r = 0.06（表面在 x = -0.02，与发链刚好相切不重叠）；
    // 链 1（重推斥链，w = 100，r = 0.06）位于 x = +0.05，X9 在 P3 把链 0 沿 -X 推入骨盆球内约 3 cm。
    Model m;
    add_group_chain(m, 3, 0.20f, 0.02f, 1.0f, 0.0f, 0.40f, 0.0f);
    add_group_chain(m, 3, 0.20f, 0.06f, 100.0f, 0.05f, 0.40f, 0.0f);
    m.prim[0].push_back(ssphere(0.06f, {-0.08f, 0.0f, 0.0f}));
    m.finalize();

    const Bytes x9 = build_x9_params(3u, 1.0f, {{1u, 2u, 1u, 1u, 1.0f}, {2u, 1u, 1u, 1u, 1.0f}});
    ExX9 off_cfg(m, {0u, 0u}, x9);
    ExX9 on_cfg(m, {MIYURA_CHAIN_FLAG_POST_P3_STATIC, 0u}, x9);

    auto run_n = [&](const MiyuraInstanceConfig* cfg, int steps, Bytes* snap_at_3 = nullptr) {
        Inst I(cfg);
        Output o(total_nodes(m), total_terminals(m));
        Frame fw = make_frame(m, 0, 1.0f);
        fw.bones.assign(1, bone(1000.0f, 0.0f, 0.0f));
        fw.finalize();
        MiyuraWarmupInput w = warm_of(fw);
        CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);  // rounds=0：安放精确静止姿态，不调 P3
        Frame f0 = make_frame(m, 1, 1.0f);
        f0.bones.assign(1, bone(0.0f, 0.0f, 0.0f));
        f0.finalize();
        for (int t = 1; t <= steps; ++t) {
            f0.in.frame_index = static_cast<uint64_t>(t);
            size_t allocs = 0;
            {
                AllocScope guard;
                CHECK_EQ(miyura_step(I.p, &f0.in, &o.out), MIYURA_OK);
                allocs = guard.count();
            }
            CHECK_EQ(allocs, size_t(0));
            if (snap_at_3 && t == 3) *snap_at_3 = save(I.p);
        }
        return o;
    };

    const Output o_off = run_n(&off_cfg.cfg, 1);
    Bytes snap3;
    const Output o_on = run_n(&on_cfg.cfg, 1);
    // 同步测试多步存档分段一致性与零分配
    const Output o_on6 = run_n(&on_cfg.cfg, 6, &snap3);
    auto dist_pelvis = [](MiyuraVec3 p) {
        const float dx = p.x + 0.08f, dy = p.y, dz = p.z;
        return std::sqrt(dx * dx + dy * dy + dz * dz);
    };
    const float d_off = dist_pelvis(o_off.pos[2]);
    const float d_on = dist_pelvis(o_on.pos[2]);
    std::printf("  [q0450 c4] pelvis_dist off=%.4f on=%.4f (min_clear=0.0800)\n", d_off, d_on);
    // 关 C4 时 X9 把节点 2 推入静态球内部；开 C4 后被静态二次保护挡在球面附近（仅阶段 E 压缩写回微调 ~2.8 mm）
    CHECK(d_off < 0.060f);
    CHECK(d_on >= 0.075f);

    // 存档恢复 + 分段烘焙逐位一致，以及 miyura_update_params 零分配热切 POST_P3_STATIC
    {
        Inst I2(&on_cfg.cfg);
        CHECK_EQ(miyura_load_state(I2.p, snap3.data(), static_cast<uint32_t>(snap3.size())), MIYURA_OK);
        Output o2(total_nodes(m), total_terminals(m));
        Frame f = make_frame(m, 4, 1.0f);
        f.bones.assign(1, bone(0.0f, 0.0f, 0.0f));
        f.finalize();
        for (int t = 4; t <= 6; ++t) {
            f.in.frame_index = static_cast<uint64_t>(t);
            CHECK_EQ(miyura_step(I2.p, &f.in, &o2.out), MIYURA_OK);
        }
        CHECK(o_on6.bytes() == o2.bytes());

        // 热切 POST_P3_STATIC 零分配且合法
        size_t hot_allocs = 0;
        {
            AllocScope hot_guard;
            CHECK_EQ(miyura_update_params(I2.p, &off_cfg.cfg, nullptr), MIYURA_OK);
            CHECK_EQ(miyura_update_params(I2.p, &on_cfg.cfg, nullptr), MIYURA_OK);
            hot_allocs = hot_guard.count();
        }
        CHECK_EQ(hot_allocs, size_t(0));
    }
}

TEST(q0450_c5_shell_outward_blocks_reverse_push_and_seals_sparse_ring) {
    // 8 片稀疏裙环：半径 R_ring = 0.18 m（相邻链间距 ~13.8 cm >> 2*0.012 m），竖直 4 节点（y = 0.45 -> 0.00，节长 0.15）
    auto make_scene = [&](float hair_x, float hair_z, float skirt_rscale) {
        Model m;
        constexpr float kPi = 3.14159265358979323846f;
        for (int k = 0; k < 8; ++k) {
            const float a = 2.0f * kPi * static_cast<float>(k) / 8.0f;
            add_group_chain(m, 4, 0.16f, 0.012f, 1.0f, 0.18f * std::cos(a), 0.48f, 0.18f * std::sin(a));
        }
        // 链 8：长发 4 节点，r = 0.015，节点严格落在裙带内部（y = 0.45 -> 0.03，避开 u == u_bot 零容差边界）
        add_group_chain(m, 4, 0.14f, 0.015f, 1.0f, hair_x, 0.45f, hair_z);
        m.finalize();
        std::vector<X9Rec> recs(9);
        for (int k = 0; k < 8; ++k) recs[k] = {2u, 1u, 1u, 1u, skirt_rscale};
        recs[8] = {1u, 2u, 1u, 1u, 1.0f};
        return std::make_pair(std::move(m), build_x9_params(3u, 1.0f, recs));
    };

    auto run_scene = [&](Model& m, const Bytes& x9, bool enable_shell, const MiyuraMat4x4& world_rot, int steps,
                         Bytes* snap_mid = nullptr) {
        m.finalize();
        std::vector<uint32_t> fl(9, 0u);
        if (enable_shell)
            for (int k = 0; k < 8; ++k) fl[k] = MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD;
        ExX9 ex(m, fl, x9);
        Inst I(&ex.cfg);
        Output o(total_nodes(m), total_terminals(m));
        Frame f = make_frame(m, 1, 1.0f);
        for (auto& pm : f.parents) pm = world_rot;
        f.finalize();
        MiyuraWarmupInput w = warm_of(f);
        CHECK_EQ(miyura_warmup(I.p, &w, 0, nullptr), MIYURA_OK);  // rounds=0：精确静止姿态，不调 P3
        for (int t = 1; t <= steps; ++t) {
            f.in.frame_index = static_cast<uint64_t>(t);
            size_t allocs = 0;
            {
                AllocScope guard;
                CHECK_EQ(miyura_step(I.p, &f.in, &o.out), MIYURA_OK);
                allocs = guard.count();
            }
            CHECK_EQ(allocs, size_t(0));
            if (snap_mid && t == steps / 2) *snap_mid = save(I.p);
        }
        return o;
    };

    // (a) 防反推（C5-A + C5-C）：发链已越过 Skirt_0 内侧（x = 0.160 < 0.180，仍在 Skirt_0 半径内）
    {
        auto [m, x9] = make_scene(0.160f, 0.0f, 2.0f);
        const Output o_off = run_scene(m, x9, false, mat_identity(), 4);
        const Output o_on = run_scene(m, x9, true, mat_identity(), 4);
        const float hx_off = o_off.pos[8 * 4 + 2].x;
        const float hx_on = o_on.pos[8 * 4 + 2].x;
        const float sk0_on = o_on.pos[0 * 4 + 2].x;
        std::printf("  [q0450 c5a] hair_inside_skirt0: x_off=%.4f (inward!), x_on=%.4f (outward!), sk0_on=%.4f\n", hx_off, hx_on, sk0_on);
        CHECK(hx_off < 0.155f);   // 旧版 X9 反向往内推！
        CHECK(hx_on > 0.200f);    // 新版 C5 严格单向推出裙外！
        CHECK(sk0_on >= 0.175f);  // 裙链不向内塌陷
    }

    // (b) 稀疏弦面封缝（C5-C）：发链落在 Skirt_0 (0°) 与 Skirt_1 (45°) 缝隙中段（22.5°，r = 0.140 < 弦距 0.1663），radius_scale = 1.0
    {
        constexpr float a = 0.3926990817f;  // 22.5 deg
        auto [m, x9] = make_scene(0.140f * std::cos(a), 0.140f * std::sin(a), 1.0f);
        const Output o_off = run_scene(m, x9, false, mat_identity(), 4);
        Bytes snap;
        const Output o_on = run_scene(m, x9, true, mat_identity(), 6, &snap);
        auto r_xz = [](MiyuraVec3 p) { return std::sqrt(p.x * p.x + p.z * p.z); };
        const float r_off = r_xz(o_off.pos[8 * 4 + 2]);
        const float r_on = r_xz(o_on.pos[8 * 4 + 2]);
        const float chord_clear = 0.18f * std::cos(a) + 0.015f + 0.012f;  // ≈ 0.1933 m
        std::printf("  [q0450 c5c] sparse_gap: r_off=%.4f (leaked!), r_on=%.4f (chord_clear=%.4f)\n", r_off, r_on, chord_clear);
        CHECK(r_off < 0.145f);                // 旧版直接漏过 13.8 cm 缝隙
        CHECK(r_on >= chord_clear - 0.002f);  // C5-C 弦面将其严格推出到弦面外侧间隙之上

        // (c) 3D 任意旋转不变性：整组刚性旋转后发链到环轴径向距离（剔除轴向分量）保持一致
        const MiyuraMat4x4 R3 = mul_mat4(rot_y(0.73f), rot_x(0.51f));
        const Output o_rot = run_scene(m, x9, true, R3, 6);
        auto ring_radial = [](const Output& out) {
            float top[3] = {0, 0, 0}, bot[3] = {0, 0, 0};
            for (int k = 0; k < 8; ++k) {
                top[0] += out.pos[k * 4 + 0].x; top[1] += out.pos[k * 4 + 0].y; top[2] += out.pos[k * 4 + 0].z;
                bot[0] += out.pos[k * 4 + 3].x; bot[1] += out.pos[k * 4 + 3].y; bot[2] += out.pos[k * 4 + 3].z;
            }
            for (int j = 0; j < 3; ++j) { top[j] /= 8.0f; bot[j] /= 8.0f; }
            float ax[3] = {bot[0] - top[0], bot[1] - top[1], bot[2] - top[2]};
            const float al = std::sqrt(ax[0] * ax[0] + ax[1] * ax[1] + ax[2] * ax[2]);
            for (int j = 0; j < 3; ++j) ax[j] /= al;
            const MiyuraVec3 p = out.pos[8 * 4 + 2];
            const float d[3] = {p.x - top[0], p.y - top[1], p.z - top[2]};
            const float u = d[0] * ax[0] + d[1] * ax[1] + d[2] * ax[2];
            const float px = d[0] - u * ax[0], py = d[1] - u * ax[1], pz = d[2] - u * ax[2];
            return std::sqrt(px * px + py * py + pz * pz);
        };
        const float r_rot = ring_radial(o_rot);
        const float r_ref = ring_radial(o_on);
        std::printf("  [q0450 c5c rot] r_ref=%.6f r_rot=%.6f diff=%.6f\n", r_ref, r_rot, std::fabs(r_rot - r_ref));
        CHECK(std::fabs(r_rot - r_ref) < 1e-3f);

        // (d) 存档恢复 + 分段烘焙逐位一致，以及关开关（flags=0）与不传 flags 逐位一致
        std::vector<uint32_t> fl_on(9, 0u);
        for (int k = 0; k < 8; ++k) fl_on[k] = MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD;
        ExX9 ex_on(m, fl_on, x9);
        Inst I2(&ex_on.cfg);
        CHECK_EQ(miyura_load_state(I2.p, snap.data(), static_cast<uint32_t>(snap.size())), MIYURA_OK);
        Output o2(total_nodes(m), total_terminals(m));
        Frame f = make_frame(m, 4, 1.0f);
        f.finalize();
        for (int t = 4; t <= 6; ++t) {
            f.in.frame_index = static_cast<uint64_t>(t);
            CHECK_EQ(miyura_step(I2.p, &f.in, &o2.out), MIYURA_OK);
        }
        CHECK(o_on.bytes() == o2.bytes());

        // flags = 0 逐位等价于基础 MiyuraChainDesc（struct_size = 152）
        m.finalize();
        MiyuraExtensionSelection ext{};
        ext.struct_size = sizeof ext;
        ext.extension_id = 9u;
        ext.version = 1u;
        ext.params_bytes = static_cast<uint32_t>(x9.size());
        ext.params = x9.data();
        MiyuraInstanceConfig base_cfg = m.cfg;
        base_cfg.extension_count = 1u;
        base_cfg.extensions = &ext;
        Inst Ib(&base_cfg);
        Output ob(total_nodes(m), total_terminals(m));
        Frame fb = make_frame(m, 1, 1.0f);
        fb.finalize();
        MiyuraWarmupInput wb = warm_of(fb);
        CHECK_EQ(miyura_warmup(Ib.p, &wb, 0, nullptr), MIYURA_OK);
        for (int t = 1; t <= 4; ++t) {
            fb.in.frame_index = static_cast<uint64_t>(t);
            CHECK_EQ(miyura_step(Ib.p, &fb.in, &ob.out), MIYURA_OK);
        }
        CHECK(o_off.bytes() == ob.bytes());
    }
}

TFW_MAIN()
