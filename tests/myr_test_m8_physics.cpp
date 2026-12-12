// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M8：各册尚未自动化的物理 / 调度 / 宿主集成类一致性检查。
// 依据（只读，期望全部由规格条款推出，不由实现反推）：
//   S2：（后半）、（后半）
//   S3：
//   S5：（步进 / 预热 / advance_time / 批量均拦截，非规格化保留）
//   S9：（Phase 0 部分）、
//   S1：群组相关部分
// 能经公开 C ABI 观察的一律经 ABI；速度、碰撞计数等状态块内部字段经 inst->layout 偏移读取（负载布局属实现私有，
// 见 tests/test_m6_state.cpp 的同类写法）；邻接重力平均只能经阶段 B 内核观察，直接调用 stage_b_motion。
// 备注（D1 之后）：创建后状态块 pending_advance 激活、M_prev 为单位阵、动态节点摩擦为 1.0f，各序列首帧用
//   reset_mode == 2 安放姿态；速度 / 摩擦相关断言仍保持在第 2 帧之后才做。
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <set>
#include <vector>

#include <xmmintrin.h>

#include "core/myr_frame.h"
#include "core/myr_instance.h"
#include "core/myr_stages.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

using Bytes = std::vector<uint8_t>;
const uint32_t NONE = MIYURA_BONE_ID_NONE;

// ---------------------------------------------------------------- 与规格逐式对应的参考算子（测试自带，不调用核心）
struct R3 {
    float x, y, z;
};
R3 rsub(R3 a, R3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
R3 radd(R3 a, R3 b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
R3 rmul(float s, R3 v) { return {s * v.x, s * v.y, s * v.z}; }
float rlen2(R3 v) { return ((v.x * v.x) + (v.y * v.y)) + (v.z * v.z); }

R3 rlimit(R3 p, R3 c, float R) {
    R3 d = rsub(p, c);
    float q = rlen2(d);
    if (q <= R * R) return p;
    float s = R / std::sqrt(q);
    return radd(c, rmul(s, d));
}
// 命中与否经 *hit 返回
R3 rground(R3 p, R3 prev, float y_thr, float L, bool* hit) {
    *hit = false;
    if (!(y_thr > p.y)) return p;
    *hit = true;
    p.y = y_thr;
    R3 d = rsub(p, prev);
    float q = rlen2(d);
    float Ld = std::sqrt(q);
    if (q > 1e-6f && Ld >= 1e-30f) {
        float inv = 1.0f / Ld;
        R3 dh = rmul(inv, d);
        p = radd(prev, rmul(L, dh));
    }
    return p;
}
// 球体点碰撞：命中返回 true 并给出 dp
bool rsphere(R3 p, R3 A, float R, R3* dp) {
    R3 d = rsub(p, A);
    float q = rlen2(d);
    if (q > 1e-6f && q < R * R) {
        float s = (R / std::sqrt(q)) - 1.0f;
        *dp = rmul(s, d);
        return true;
    }
    return false;
}
float dist(R3 a, R3 b) {
    double dx = static_cast<double>(a.x) - b.x, dy = static_cast<double>(a.y) - b.y, dz = static_cast<double>(a.z) - b.z;
    return static_cast<float>(std::sqrt(dx * dx + dy * dy + dz * dz));
}
R3 to_r3(const MiyuraVec3& v) { return {v.x, v.y, v.z}; }

// ---------------------------------------------------------------- 模型 / 输入工具
struct Snap {
    std::vector<MiyuraVec3> pos;
    std::vector<MiyuraMat4x4> mu, ms, mtu, mts;
    Bytes bytes;
};

MiyuraStaticCollider sphere(uint32_t bone, float r) {
    MiyuraStaticCollider c{};
    c.type = MIYURA_COLLIDER_SPHERE;
    c.bone_id_a = bone;
    c.bone_id_b = NONE;
    c.radius = r;
    return c;
}

std::vector<MiyuraResetPose> poses_dir(uint32_t N, float L, float dx, float dy) {
    std::vector<MiyuraResetPose> p;
    for (uint32_t k = 1; k < N; ++k)
        p.push_back(MiyuraResetPose{{dx * L * static_cast<float>(k), dy * L * static_cast<float>(k), 0.0f}, {0, 0, 0}});
    return p;
}

std::vector<MiyuraMat4x4> par_row(uint32_t k, float dx = 1.0f, float y = 1.0f) {
    std::vector<MiyuraMat4x4> v;
    for (uint32_t i = 0; i < k; ++i) v.push_back(mat_translate(dx * static_cast<float>(i), y, 0.0f));
    return v;
}

using Edit = std::function<void(Frame&, uint64_t)>;

struct Sim {
    Model m;
    MiyuraInstance* inst = nullptr;
    uint64_t n = 0;
    std::vector<MiyuraMat4x4> parents0;
    std::vector<std::vector<MiyuraResetPose>> poses0;

    Sim(const Model& model, std::vector<MiyuraMat4x4> par, std::vector<std::vector<MiyuraResetPose>> poses)
        : m(model), parents0(std::move(par)), poses0(std::move(poses)) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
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

    // 第 1 帧对 poses0 非空的链自动带姿态列表重置；碰撞骨骼默认放在远处
    Snap step(const Edit& edit, float dt = 1.0f, MiyuraStatus* status = nullptr) {
        Frame f = make_frame(m, n + 1, dt);
        for (size_t k = 0; k < f.parents.size() && k < parents0.size(); ++k) f.parents[k] = parents0[k];
        std::set<uint32_t> ids;
        for (auto* v : {&m.prim, &m.sec})
            for (auto& cv : *v)
                for (auto& c : cv) {
                    if (c.bone_id_a != NONE) ids.insert(c.bone_id_a);
                    if (c.bone_id_b != NONE) ids.insert(c.bone_id_b);
                }
        for (uint32_t id : ids) f.bones.push_back(MiyuraBoneTransform{id, mat_translate(100.0f, 100.0f, 100.0f)});
        if (n == 0)
            for (size_t c = 0; c < m.chains.size(); ++c)
                if (c < poses0.size() && !poses0[c].empty()) {
                    f.ctl[c].reset_mode = MIYURA_RESET_POSE_LIST;
                    f.poses[c] = poses0[c];
                }
        if (edit) edit(f, n + 1);
        f.finalize();
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
        if (status) *status = st;
        else CHECK_EQ(st, MIYURA_OK);
        if (st == MIYURA_OK) ++n;
        Snap s;
        s.pos = o.pos;
        s.mu = o.mu;
        s.ms = o.ms;
        s.mtu = o.tu;
        s.mts = o.ts;
        s.bytes = o.bytes();
        return s;
    }
    Bytes sentinel() const {
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xAB);
        return o.bytes();
    }
    Bytes read_out() const {
        Output o(total_nodes(m), total_terminals(m));
        o.fill(0xCD);
        CHECK_EQ(miyura_read_output(inst, &o.out), MIYURA_OK);
        return o.bytes();
    }
    Bytes save() const {
        uint32_t nb = 0;
        CHECK_EQ(miyura_query_state_size(inst, &nb), MIYURA_OK);
        Bytes b(nb, 0xEE);
        CHECK_EQ(miyura_save_state(inst, b.data(), nb), MIYURA_OK);
        return b;
    }
    uint64_t completed() const {
        uint64_t v;
        std::memcpy(&v, inst->state + inst->layout.completed_steps, 8);
        return v;
    }
    float getf(uint32_t off, uint32_t k) const {
        float f;
        std::memcpy(&f, inst->state + off + 4 * k, 4);
        return f;
    }
    // 扁平节点下标 idx 的速度 / 碰撞计数
    R3 vel(uint32_t idx) const { return {getf(inst->layout.v, 3 * idx), getf(inst->layout.v, 3 * idx + 1), getf(inst->layout.v, 3 * idx + 2)}; }
    float hits(uint32_t idx) const { return getf(inst->layout.hit_count, idx); }
};

bool same_bytes(const Bytes& a, const Bytes& b) {
    long w;
    return tfw::bytes_equal(a, b, &w);
}
bool bits_zero3(R3 v) { return tfw::fbits(v.x) == 0u && tfw::fbits(v.y) == 0u && tfw::fbits(v.z) == 0u; }

}  // namespace

// ============================================================================================ 步进原子性
// 令分阶段管线中链 2 在计算期产生非有限值的合法输入：(a) 巨大但有限的节点外力；(b) 半径 3e38 的静态球体
// （合成半径平方上溢，阶段 C / D 推斥量溢出）。：整步作废，状态块逐位不变，completed_steps 不变，
// 输出缓冲不被写；随后同一帧号的合法帧仍可成功。
namespace {
void c2_3_case(bool huge_sphere) {
    Model m;
    for (int c = 0; c < 3; ++c) m.add_chain(4, 0.1f);
    for (auto& ch : m.chains) ch.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[2].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2;  // 链 2 启用阶段 D
    if (huge_sphere) m.prim[2].push_back(sphere(7, 3.0e38f));
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses(3, poses_dir(4, 0.1f, 0.0f, -1.0f));
    Sim s(m, par_row(3, 0.3f), poses);
    CHECK(s.inst->model.group_mode_enabled);
    CHECK(s.inst->model.chains[2].in_group == 1);
    auto quiet = [&](Frame& f, uint64_t) {
        if (huge_sphere)
            for (auto& c : f.ctl) c.skip_static_collision = 1;  // 前两帧屏蔽巨球，保证序列可正常推进
    };
    s.step(quiet);
    Snap good = s.step(quiet);
    CHECK_EQ(s.completed(), 2u);
    const Bytes before = s.save();
    const Bytes out_before = s.read_out();
    CHECK(same_bytes(out_before, good.bytes));

    MiyuraStatus st = MIYURA_OK;
    Snap bad = s.step(
        [&](Frame& f, uint64_t) {
            if (huge_sphere) Sim::set_bone(f, 7, mat_translate(0.61f, -0.15f, 0.0f));  // 链 2 节点附近
            else f.forces[2].assign(3, MiyuraVec3{3.0e38f, 3.0e38f, 3.0e38f});
        },
        1.0f, &st);
    CHECK_EQ(st, MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK(same_bytes(bad.bytes, s.sentinel()));  // out 未写
    CHECK(same_bytes(s.save(), before));         // 状态块逐位不变
    CHECK_EQ(s.completed(), 2u);                 // completed_steps 未变
    CHECK(same_bytes(s.read_out(), out_before));
    // 同一帧号的合法帧成功
    st = MIYURA_ERR_INTERNAL;
    s.step(quiet, 1.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK_EQ(s.completed(), 3u);
}
}  // namespace

TEST(c2_3_atomic_rollback_external_force) { c2_3_case(false); }
TEST(c2_3_atomic_rollback_huge_static_radius) { c2_3_case(true); }

// ============================================================================================ 暂停与零步长朝向参考
// 链 0 节点 1 启用五点朝向参考（D 指向链 1 终端）。先把受控节点含缩放矩阵清零，再分别以 pause = 1、dt = +0.0f、
// dt = -0.0f 步进一帧：积分与碰撞被跳过（位置与无缩放矩阵逐位不变），但阶段 F.2 仍写出非零含缩放矩阵，
// 其值等于同一最终无缩放矩阵下的正确结果（即上一常规帧的 F.2 结果）。
namespace {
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
MiyuraNodeRef nref(uint32_t c, uint32_t n, uint8_t term = 0) {
    MiyuraNodeRef r{};
    r.chain_index = c;
    r.node_index = n;
    r.is_terminal = term;
    return r;
}
}  // namespace

TEST(c2_6_pause_and_zero_dt_orient_reference) {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.1f);
    for (auto& ch : m.chains) {
        ch.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        ch.wind_coeff = 1.0f;
    }
    m.chains[1].has_terminal_bone = 1;
    m.chains[1].terminal_length = 0.1f;
    enable_orient(m.nodes[0][0], nref(0, 1), nref(0, 0), nref(1, 0, 1), nref(1, 1), nref(1, 2), mat_identity());
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {poses_dir(4, 0.1f, 0.0f, -1.0f), poses_dir(3, 0.1f, 0.0f, -1.0f)};
    Sim s(m, {mat_translate(0.0f, 0.0f, 0.0f), mat_translate(0.3f, 0.0f, 0.0f)}, poses);
    auto windy = [](Frame& f, uint64_t) { f.in.role_wind = MiyuraVec3{0.3f, 0.0f, 0.1f}; };
    s.step(windy);
    Snap ref = s.step(windy);
    const uint32_t ctl_idx = 1;  // 链 0 节点 1 的扁平下标
    // 对照：常规帧写出的受控矩阵非零且底行为 (0,0,0,1)
    CHECK(ref.ms[ctl_idx].m[3] != 0.0f || ref.ms[ctl_idx].m[7] != 0.0f);
    CHECK_BITS(ref.ms[ctl_idx].m[15], 1.0f);

    struct Case {
        const char* name;
        float dt;
        uint8_t pause;
    };
    const Case cases[] = {{"pause", 1.0f, 1}, {"dt=+0", 0.0f, 0}, {"dt=-0", -0.0f, 0}};
    for (const Case& c : cases) {
        std::memset(s.inst->state + s.inst->layout.mat_s + sizeof(MiyuraMat4x4) * ctl_idx, 0, sizeof(MiyuraMat4x4));
        MiyuraStatus st = MIYURA_ERR_INTERNAL;
        Snap a = s.step([&](Frame& f, uint64_t) { f.in.role_wind = MiyuraVec3{0.3f, 0.0f, 0.1f}; f.in.pause = c.pause; },
                        c.dt, &st);
        if (st != MIYURA_OK) std::printf("  case %s status %d\n", c.name, st);
        CHECK_EQ(st, MIYURA_OK);
        // 跳过积分与碰撞：节点位置、无缩放矩阵逐位不变
        for (size_t k = 0; k < ref.pos.size(); ++k) {
            CHECK_BITS(a.pos[k].x, ref.pos[k].x);
            CHECK_BITS(a.pos[k].y, ref.pos[k].y);
            CHECK_BITS(a.pos[k].z, ref.pos[k].z);
            CHECK(std::memcmp(a.mu[k].m, ref.mu[k].m, sizeof(MiyuraMat4x4)) == 0);
        }
        // F.2 无条件执行：被清零的受控节点含缩放矩阵重新写出，且等于同一无缩放输入下的结果
        CHECK(std::memcmp(a.ms[ctl_idx].m, ref.ms[ctl_idx].m, sizeof(MiyuraMat4x4)) == 0);
        CHECK(a.ms[ctl_idx].m[3] != 0.0f || a.ms[ctl_idx].m[7] != 0.0f || a.ms[ctl_idx].m[0] != 0.0f);
        // 未启用朝向参考的节点含缩放矩阵未被 F.2 改写（仍与常规帧一致）
        for (size_t k = 0; k < ref.ms.size(); ++k)
            if (k != ctl_idx) CHECK(std::memcmp(a.ms[k].m, ref.ms[k].m, sizeof(MiyuraMat4x4)) == 0);
    }
}

// ============================================================================================ 碰撞开关跨阶段一致
// 链 0（分阶段、模式 2 线段碰撞）。球体放在节点 1-2 骨段旁：点碰撞不命中，只有阶段 D 线段碰撞能推动它。
// skip_static_collision = 1 时阶段 C 与阶段 D 一致跳过静态碰撞（结果与静态体远离时逐位相同）；动态附加碰撞不受影响；
// enable_secondary_env = 0 时二级环境层被跳过而角色主层照常。
namespace {
struct C27 {
    bool prim_near = false, sec_near = false, dyn = false;
    uint8_t skip = 0, sec_en = 1;
};
Bytes c2_7_run(const C27& k, MiyuraStatus* st_out = nullptr) {
    Model m;
    m.add_chain(3, 0.1f);
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.prim[0].push_back(sphere(7, 0.05f));
    m.sec[0].push_back(sphere(8, 0.05f));
    m.finalize();
    Sim s(m, par_row(1, 1.0f, 0.0f), {poses_dir(3, 0.1f, 0.0f, -1.0f)});
    s.step(nullptr);
    MiyuraStatus st = MIYURA_ERR_INTERNAL;
    Snap a = s.step(
        [&](Frame& f, uint64_t) {
            if (k.prim_near) Sim::set_bone(f, 7, mat_translate(0.062f, -0.15f, 0.0f));
            if (k.sec_near) Sim::set_bone(f, 8, mat_translate(0.062f, -0.15f, 0.0f));
            f.ctl[0].skip_static_collision = k.skip;
            f.ctl[0].enable_secondary_env = k.sec_en;
            if (k.dyn) {
                MiyuraDynamicCollider d{};
                d.type = MIYURA_COLLIDER_SPHERE;
                d.radius = 0.05f;
                d.friction = 1.0f;
                d.point_a = MiyuraVec3{0.03f, -0.2f, 0.0f};
                f.dyn.push_back(d);
                f.ctl[0].dynamic_collider_offset = 0;
                f.ctl[0].dynamic_collider_count = 1;
            }
        },
        1.0f, &st);
    if (st_out) *st_out = st;
    else CHECK_EQ(st, MIYURA_OK);
    return a.bytes;
}
}  // namespace

TEST(c2_7_collision_switches_consistent_across_stages) {
    const Bytes base = c2_7_run({});
    // 对照：静态角色主碰撞体确实能推动链（否则下面的“等于 base”没有意义）
    C27 p0;
    p0.prim_near = true;
    const Bytes r_p0 = c2_7_run(p0);
    CHECK(!same_bytes(r_p0, base));
    // skip_static_collision = 1：阶段 C（点）、阶段 D（线段）一致跳过，等价于碰撞体不存在
    C27 p1 = p0;
    p1.skip = 1;
    CHECK(same_bytes(c2_7_run(p1), base));
    // 二级环境层：enable = 1 时生效，enable = 0 时一致跳过
    C27 s1;
    s1.sec_near = true;
    CHECK(!same_bytes(c2_7_run(s1), base));
    C27 s0 = s1;
    s0.sec_en = 0;
    CHECK(same_bytes(c2_7_run(s0), base));
    // enable_secondary_env = 0 不影响角色主层：主层近、二级层近且关闭 == 仅主层近
    C27 ps = p0;
    ps.sec_near = true;
    ps.sec_en = 0;
    CHECK(same_bytes(c2_7_run(ps), r_p0));
    // 动态附加点碰撞不受 skip_static_collision 影响（阶段 C 先求值动态列表），且静态体被整体屏蔽
    C27 d1;
    d1.dyn = true;
    d1.skip = 1;
    const Bytes r_d1 = c2_7_run(d1);
    CHECK(!same_bytes(r_d1, base));
    C27 d1p = d1;
    d1p.prim_near = true;
    CHECK(same_bytes(c2_7_run(d1p), r_d1));
}

// ============================================================================================ 后半 / 后半
// 单链、分阶段（collision_mode 触发群组标志）、地面 y = 0。第 1 帧以 reset 列表放置节点 1 于 (0.2, -0.05, 0)，dt = +0.0f。
// 阶段 B先投影一次，阶段 E 保底再投影一次：映射非幂等，第一次投影后 y 仍低于阈值，
// 第二次再次改变位置。期望值由规格在测试里逐式算出。
namespace {
struct TwoHit {
    R3 once, twice;     // 期望：投影一次 / 两次后的节点 1 位置
    R3 pos;             // 实际输出
    R3 vel;             // 提交后状态块速度
    float hit;          // 提交后状态块碰撞计数
    MiyuraStatus st;
};
TwoHit two_hit_case() {
    Model m;
    m.add_chain(2, 0.1f);
    m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[0].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.finalize();
    Sim s(m, {mat_identity()}, {{MiyuraResetPose{{0.2f, -0.05f, 0.0f}, {0, 0, 0}}}});
    TwoHit r{};
    Snap a = s.step(
        [](Frame& f, uint64_t) { f.ctl[0].ground_rect = MiyuraGroundRect{-1.0f, -1.0f, 2.0f, 2.0f, 0.0f, 0.0f}; }, 0.0f, &r.st);
    const float L = 0.1f;
    const float y_thr = (0.0f + 0.02f) + 0.02f;  // y_in + r_0 + r_1
    const R3 p0{0, 0, 0};
    R3 p = rlimit(R3{0.2f, -0.05f, 0.0f}, p0, 1.0f * L);
    bool h1, h2;
    r.once = rground(p, p0, y_thr, L, &h1);
    r.twice = rground(r.once, p0, y_thr, L, &h2);
    CHECK(h1 && h2);
    r.pos = to_r3(a.pos[1]);
    r.vel = s.vel(1);
    r.hit = s.hits(1);
    return r;
}
}  // namespace

TEST(c2_9_zero_dt_two_ground_hits_leave_zero_count_and_velocity) {
    TwoHit r = two_hit_case();
    CHECK_EQ(r.st, MIYURA_OK);
    // 提交后碰撞计数为 +0.0f（F.1 归零，两次命中累加不外泄），速度为 (+0,+0,+0)（显式置零）
    CHECK_BITS(r.hit, 0.0f);
    CHECK(bits_zero3(r.vel));
}

TEST(c2_11_ground_projection_not_idempotent_second_pass_moves_node) {
    TwoHit r = two_hit_case();
    CHECK_EQ(r.st, MIYURA_OK);
    // 两种期望足够分开，才能区分“只投影一次”与“投影两次”
    CHECK(dist(r.once, r.twice) > 5e-4f);
    CHECK(r.once.y < 0.04f && r.twice.y < 0.04f);  // 两次投影后 y 仍低于阈值：映射非幂等的前提
    CHECK(dist(r.pos, r.twice) < 2e-5f);
    CHECK(dist(r.pos, r.once) > 5e-4f);
}

// ============================================================================================
// (a) 分阶段链在 pause = 0, reset, dt = +0.0f 帧：阶段 E 照常执行入口刷新、目标球推斥与保底地面投影，输出速度为 +0。
//     链 0 节点 1 作目标球；链 1（target = 0）节点 1 落入其球内且低于地面阈值。期望位置按规格逐式推出，
//     并与“少做一步”的三种错误结果区分开。
TEST(c2_10_zero_dt_stage_e_target_push_and_ground_projection) {
    Model m;
    m.add_chain(2, 0.1f);
    m.add_chain(2, 0.1f);
    m.chains[0].compute_mode = m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[1].target_chain_index = 0;
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {{MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}}},
                                                       {MiyuraResetPose{{0.08f, 0.0f, 0.0f}, {0, 0, 0}}}};
    Sim s(m, {mat_translate(0.09f, 0.15f, 0.0f), mat_identity()}, poses);
    CHECK(s.inst->model.group_mode_enabled);
    MiyuraStatus st = MIYURA_ERR_INTERNAL;
    Snap a = s.step([](Frame& f, uint64_t) { f.ctl[1].ground_rect = MiyuraGroundRect{-1.0f, -1.0f, 2.0f, 2.0f, 0.0f, 0.0f}; },
                    0.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    const R3 T = to_r3(a.pos[1]);  // 目标节点最终位置（链 0 节点 1，扁平下标 1）
    const float L = 0.1f, y_thr = (0.0f + 0.02f) + 0.02f, R = 0.02f + 0.02f;
    const R3 p0{0, 0, 0};
    bool h;
    R3 pB = rlimit(R3{0.08f, 0.0f, 0.0f}, p0, L);
    pB = rground(pB, p0, y_thr, L, &h);  // 阶段 B投影
    CHECK(h);
    R3 dp{0, 0, 0};
    R3 pE = pB;
    CHECK(rsphere(pB, T, R, &dp));  // 构造保证节点落入目标球
    pE = radd(pB, dp);              // 目标球推斥
    CHECK(pE.y < y_thr);            // 推斥后低于地面阈值，须靠阶段 E 保底投影抬起
    const R3 want = rground(pE, p0, y_thr, L, &h);
    CHECK(h);
    const R3 got = to_r3(a.pos[3]);  // 链 1 节点 1
    CHECK(dist(got, want) < 3e-5f);
    CHECK(dist(want, pB) > 1e-3f);  // 少了目标球推斥
    CHECK(dist(want, pE) > 1e-3f);  // 少了阶段 E 保底投影
    CHECK(bits_zero3(s.vel(3)));    // 输出速度 (+0, +0, +0)
    CHECK_BITS(s.hits(3), 0.0f);
}

// (b) dt = 1.0f 常规帧：节点仅在阶段 B 被地面投影命中，阶段 C 再被静态球点碰撞推开 Δ（推后仍在地面阈值之上，阶段 E 不再命中）。
//     输出速度 = Δ 经（k = min(μ_node = 1, f_col = 0.5)）与规格（v_max = 0.2f）处理后的结果：
//     小 Δ 不触发限速，大 Δ 触发限速。
namespace {
void c2_10_b_case(float r_c, bool expect_clamp) {
    Model m;
    m.add_chain(2, 0.1f);
    m.add_chain(2, 0.1f);
    for (auto& ch : m.chains) {
        ch.compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
    }
    m.chains[1].target_chain_index = 0;  // 触发群组总标志
    for (auto& nd : m.nodes[1]) nd.hinge_min[0] = nd.hinge_min[1] = -3.2f, nd.hinge_max[0] = nd.hinge_max[1] = 3.2f;
    m.prim[1].push_back(sphere(7, r_c));
    m.finalize();
    std::vector<std::vector<MiyuraResetPose>> poses = {{MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}}},
                                                       {MiyuraResetPose{{0.1f, 0.0f, 0.0f}, {0, 0, 0}}}};
    Sim s(m, {mat_translate(2.0f, 2.0f, 0.0f), mat_identity()}, poses);
    s.step(nullptr);  // 第 1 帧：地面在远处，节点恰在静止骨长上（不触发压缩写回，速度为 0）；F.1 把动态节点摩擦置 1.0f
    const float L = 0.1f, y_thr = (0.0f + 0.02f) + 0.02f;
    const R3 p0{0, 0, 0};
    bool h;
    const R3 pB = rground(R3{0.1f, 0.0f, 0.0f}, p0, y_thr, L, &h);
    CHECK(h);
    const R3 C{pB.x, pB.y - 0.015f, 0.0f};  // 球心在节点正下方，推力向上
    R3 dp{0, 0, 0};
    CHECK(rsphere(pB, C, 0.02f + r_c, &dp));
    const R3 pC = radd(pB, dp);
    CHECK(pC.y >= y_thr);  // 阶段 E 不再命中地面
    // 期望速度（p_prev 为阶段 B 投影写入的 pB；dt = 1 时逆步长 1.0f）
    R3 v = rmul(1.0f / 1.0f, rsub(pC, pB));
    const float f_col = (1.0f - 0.0f) * 0.5f;  // (1 - r_wet) * mu_chain
    const float k = std::min(1.0f, f_col);
    v = rmul(k, v);
    const float vmax = 0.2f;
    const bool clamp = rlen2(v) > vmax * vmax;
    CHECK_EQ(clamp, expect_clamp);
    if (clamp) v = rmul(vmax / std::sqrt(rlen2(v)), v);

    MiyuraStatus st = MIYURA_ERR_INTERNAL;
    Snap a = s.step(
        [&](Frame& f, uint64_t) {
            f.ctl[1].ground_rect = MiyuraGroundRect{-1.0f, -1.0f, 2.0f, 2.0f, 0.0f, 0.0f};
            Sim::set_bone(f, 7, mat_translate(C.x, C.y, C.z));
        },
        1.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    if (dist(to_r3(a.pos[3]), pC) >= 3e-5f)
        std::printf("  pos got %g %g %g want %g %g %g pB %g %g %g\n", a.pos[3].x, a.pos[3].y, a.pos[3].z, pC.x, pC.y, pC.z,
                    pB.x, pB.y, pB.z);
    CHECK(dist(to_r3(a.pos[3]), pC) < 3e-5f);
    const R3 got = s.vel(3);
    CHECK(dist(got, v) < 3e-6f);
    // 对照：忽略阶段 B 投影写入的 p_prev 会得到完全不同的速度
    CHECK(dist(got, rmul(0.5f, rsub(pC, R3{0.1f, 0.0f, 0.0f}))) > 1e-3f);
}
}  // namespace

TEST(c2_10_dt1_velocity_after_stage_b_projection_then_stage_c_push) {
    c2_10_b_case(0.02f, false);  // Δ 小：v = 0.5 Δ，不限速
    c2_10_b_case(0.5f, true);    // Δ ≈ 0.495：0.5 Δ > 0.2，限速到 0.2f
}

// ============================================================================================ 刚度两遍与邻接重力平均
// 4 节点弯折链（水平 - 竖直 - 水平），k_stiff > 0、g > 0、v_0 ≡ 0。直接对阶段 B 内核求值：
// 阶段 B 之后 v_i = a_i（初速为零）。中间节点取上下邻接两项重力的算术平均，末节点只取前驱；k_stiff 取小值使刚度回复
// 增量 Δa 远小于 0.5 g（容差内），重力项仍可分辨。同时断言刚度遍不提前改写位置：p_i == p_i,old + v_i，p_prev == p_i,old。
namespace {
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
    miyura::Ctx ctx(float dt) {
        miyura::KernelOpts o;
        o.dt = dt;
        return miyura::Ctx{inst, inst->model, miyura::make_state_view(inst->layout, inst->state), fv, o, dt};
    }
};
R3 ref_grav(R3 p, R3 q, float g, float w) {
    if (g == 0.0f) return R3{0.0f, 0.0f, 0.0f};
    R3 d = rsub(p, q);
    float L = std::sqrt(rlen2(d));
    if (L <= g) {
        d.y = g;
        L = std::sqrt(rlen2(d));
    }
    float u = 1.0f / L;
    R3 n{u * d.x, u * d.y, u * d.z};
    float gw = g * w;
    float yg = n.y * gw;
    return R3{-(n.x * yg), (-gw) - ((n.y * n.y) * gw), -(n.z * yg)};
}
}  // namespace

TEST(c3_2_stiffness_pass_neighbor_average_gravity) {
    Harness h;
    h.m = hanging_chain(4, 1.0f);  // 静止骨长 1.0：本帧移动不触发长度限幅
    h.m.chains[0].gravity = 0.05f;
    h.m.chains[0].stiffness = 1e-4f;
    h.m.chains[0].air_resistance = 0.0f;
    for (auto& nd : h.m.nodes[0]) nd.rest_local_target = MiyuraVec3{0.1f, 0.0f, 0.0f};
    h.f = make_frame(h.m, 1, 1.0f);
    CHECK(h.build());
    if (!h.inst) return;
    miyura::Ctx x = h.ctx(1.0f);
    const R3 P[4] = {{0, 0, 0}, {0.1f, 0, 0}, {0.1f, -0.1f, 0}, {0.2f, -0.1f, 0}};
    for (uint32_t i = 0; i < 4; ++i) x.S.p[i] = miyura::V3{P[i].x, P[i].y, P[i].z};
    const miyura::M4 Mp = miyura::m4_identity();
    miyura::stage_b_motion(x, 0, Mp, 1.0f, false);
    const float g = 0.05f, w = 1.0f;
    for (uint32_t i = 1; i < 4; ++i) {
        R3 pred = ref_grav(P[i], P[i - 1], g, w);
        R3 want = pred;
        if (i + 1 < 4) want = rmul(0.5f, radd(pred, ref_grav(P[i], P[i + 1], g, w)));
        R3 v{x.S.v[i].x, x.S.v[i].y, x.S.v[i].z};
        CHECK(dist(v, want) < 5e-4f);
        if (i + 1 < 4) CHECK(dist(want, pred) > 5e-3f);  // 平均与“仅取前驱”可分辨
        // 刚度遍不提前改写位置：p = p_old + v，p_prev = p_old
        CHECK_BITS(x.S.p_prev[i].x, P[i].x);
        CHECK_BITS(x.S.p_prev[i].y, P[i].y);
        CHECK_BITS(x.S.p_prev[i].z, P[i].z);
        CHECK_BITS(x.S.p[i].x, P[i].x + x.S.v[i].x);
        CHECK_BITS(x.S.p[i].y, P[i].y + x.S.v[i].y);
        CHECK_BITS(x.S.p[i].z, P[i].z + x.S.v[i].z);
    }
}

// 经 ABI 的退路检查：k_stiff 由 0 改为正值，第一帧节点相对静止目标的夹角变小（位置朝静止目标变化）。
TEST(c3_2_stiffness_moves_first_frame_toward_rest_target) {
    auto run = [](float k) {
        Model m = hanging_chain(2, 0.1f);
        m.chains[0].stiffness = k;
        m.nodes[0][0].rest_local_target = MiyuraVec3{0.1f, 0.0f, 0.0f};  // 静止目标：沿骨轴（默认悬垂向 -Y）
        m.finalize();
        Sim s(m, {mat_identity()}, {{MiyuraResetPose{{0.05f, -0.08f, 0.0f}, {0, 0, 0}}}});
        Snap a = s.step(nullptr);
        return to_r3(a.pos[1]);
    };
    const R3 pn = run(0.0f), ps = run(0.2f);
    // 静止目标 T ≈ (0, -0.1, 0)；以根 (0,0,0) 为原点比较 p 与 T 的夹角余弦
    auto cosang = [](R3 p) { return (-p.y) / std::sqrt(rlen2(p)); };
    CHECK(cosang(ps) > cosang(pn));
    CHECK(ps.x < pn.x);  // 朝静止目标（x = 0）一侧移动
}

// ============================================================================================ 关节头对齐与双轴铰链
// 单链 N = 2 的受控用例（reset 列表、dt = +0.0f：无积分、无碰撞，位置即放置值经约束后的结果）。
// 断言：M_0 平移列 == p_0；触发写回（夹紧 / 压缩）的节点 M_k 平移列逐位 == p_k；严格 < 压缩判定（恰等长度不写回，
// p_k 保持放置值逐位不变，M_k 只近似）；终端矩阵 == M_{N-1} 沿局部 +X 右平移 s_x L_term（按规格逐元素算出后逐位比较）。
namespace {
struct J1 {
    Snap a;
    R3 p0, p1;
};
J1 joint_run(uint8_t axis, R3 place) {
    Model m = hanging_chain(2, 0.125f);
    m.nodes[0][0].rotation_axis_order = axis;
    m.nodes[0][0].hinge_min[0] = m.nodes[0][0].hinge_min[1] = -0.1f;
    m.nodes[0][0].hinge_max[0] = m.nodes[0][0].hinge_max[1] = 0.1f;
    m.finalize();
    Sim s(m, {mat_translate(0.0f, 0.0f, 0.0f)}, {{MiyuraResetPose{{place.x, place.y, place.z}, {0, 0, 0}}}});
    J1 r;
    r.a = s.step(nullptr, 0.0f);
    r.p0 = to_r3(r.a.pos[0]);
    r.p1 = to_r3(r.a.pos[1]);
    return r;
}
bool trans_bits_equal(const MiyuraMat4x4& M, R3 p) {
    return tfw::fbits(M.m[3]) == tfw::fbits(p.x) && tfw::fbits(M.m[7]) == tfw::fbits(p.y) &&
           tfw::fbits(M.m[11]) == tfw::fbits(p.z);
}
}  // namespace

TEST(c3_4_joint_head_alignment_both_axis_orders) {
    for (uint8_t axis = 0; axis <= 1; ++axis) {
        // ---- 压缩（0.0625 < 0.125）：写回，p_1 被拉到静止骨长，M_1 平移列逐位等于 p_1
        {
            J1 r = joint_run(axis, R3{0.0f, -0.0625f, 0.0f});
            CHECK(trans_bits_equal(r.a.mu[0], r.p0));
            CHECK(trans_bits_equal(r.a.mu[1], r.p1));
            CHECK(std::fabs(dist(r.p0, r.p1) - 0.125f) < 1e-6f);
            CHECK(std::memcmp(r.a.ms[1].m, r.a.mu[1].m, sizeof(MiyuraMat4x4)) == 0);  // 单位缩放
        }
        // ---- 严格 <：段长恰等于静止骨长且角度在限位内，不写回；p_1 保持放置值逐位不变
        {
            J1 r = joint_run(axis, R3{0.0f, -0.125f, 0.0f});
            CHECK(trans_bits_equal(r.a.mu[0], r.p0));
            CHECK_BITS(r.p1.x, 0.0f);
            CHECK_BITS(r.p1.y, -0.125f);
            CHECK_BITS(r.p1.z, 0.0f);
            // 未触发：M_1 平移列只要求近似
            CHECK(std::fabs(r.a.mu[1].m[3] - r.p1.x) < 1e-6f);
            CHECK(std::fabs(r.a.mu[1].m[7] - r.p1.y) < 1e-6f);
            CHECK(std::fabs(r.a.mu[1].m[11] - r.p1.z) < 1e-6f);
        }
        // ---- 夹紧（局部 Y 向 45°，限位 ±0.1 rad）：写回，p_1 落在限位方向，M_1 平移列逐位等于 p_1
        {
            const float c = 0.125f * 0.70710678f;
            J1 r = joint_run(axis, R3{c, -c, 0.0f});
            CHECK(trans_bits_equal(r.a.mu[0], r.p0));
            CHECK(trans_bits_equal(r.a.mu[1], r.p1));
            const float len = 0.125f;
            CHECK(std::fabs(r.p1.x - len * std::sin(0.1f)) < 5e-4f);
            CHECK(std::fabs(r.p1.y + len * std::cos(0.1f)) < 5e-4f);
            CHECK(std::fabs(r.p1.z) < 1e-6f);
        }
        // ---- 夹紧（局部 Z 向 45°）
        {
            const float c = 0.125f * 0.70710678f;
            J1 r = joint_run(axis, R3{0.0f, -c, c});
            CHECK(trans_bits_equal(r.a.mu[1], r.p1));
            const float len = 0.125f;
            CHECK(std::fabs(r.p1.x) < 1e-6f);
            CHECK(std::fabs(r.p1.y + len * std::cos(0.1f)) < 5e-4f);
            CHECK(std::fabs(r.p1.z - len * std::sin(0.1f)) < 5e-4f);
        }
    }
}

TEST(c3_4_terminal_matrix_is_last_node_translated_along_local_x) {
    for (uint8_t axis = 0; axis <= 1; ++axis) {
        Model m = hanging_chain(4, 0.1f);
        m.chains[0].has_terminal_bone = 1;
        m.chains[0].terminal_length = 0.05f;
        for (auto& nd : m.nodes[0]) nd.rotation_axis_order = axis;
        m.finalize();
        Sim s(m, {mat_translate(0.3f, 1.0f, -0.2f)}, {poses_dir(4, 0.1f, 0.6f, -0.8f)});
        s.step(nullptr);
        Snap a = s.step([](Frame& f, uint64_t) { f.in.role_wind = MiyuraVec3{0.2f, 0.0f, 0.1f}; });
        const MiyuraMat4x4& Mn = a.mu[3];
        MiyuraMat4x4 want = Mn;
        const float d = 1.0f * 0.05f;  // s_x * L_term
        for (int r = 0; r < 3; ++r) want.m[4 * r + 3] = Mn.m[4 * r + 3] + (Mn.m[4 * r] * d);
        CHECK(std::memcmp(a.mtu[0].m, want.m, sizeof want.m) == 0);
        CHECK(std::memcmp(a.mts[0].m, a.mtu[0].m, sizeof want.m) == 0);  // 单位缩放：含缩放终端矩阵与无缩放相同
        // M_0 平移列 == p_0；其余节点：触发写回时逐位相等，否则只近似（此处统一核对“近似”下界）
        CHECK(trans_bits_equal(a.mu[0], to_r3(a.pos[0])));
        CHECK(trans_bits_equal(a.ms[0], to_r3(a.pos[0])));
        for (uint32_t k = 1; k < 4; ++k) {
            const R3 p = to_r3(a.pos[k]);
            if (!trans_bits_equal(a.mu[k], p)) {
                CHECK(std::fabs(a.mu[k].m[3] - p.x) < 1e-5f);
                CHECK(std::fabs(a.mu[k].m[7] - p.y) < 1e-5f);
                CHECK(std::fabs(a.mu[k].m[11] - p.z) < 1e-5f);
            }
            CHECK(std::memcmp(a.ms[k].m, a.mu[k].m, sizeof(MiyuraMat4x4)) == 0);
        }
    }
}

// ============================================================================================ 零有效步长速度与限速分母
TEST(c3_5_zero_effective_dt_writes_positive_zero_velocity) {
    Model m = hanging_chain(2, 0.3f);
    m.chains[0].gravity = 0.0f;
    m.chains[0].stiffness = 0.0f;
    Sim s(m, {mat_identity()}, {{MiyuraResetPose{{0.0f, -0.3f, 0.0f}, {0, 0, 0}}}});
    s.step(nullptr);
    auto push = [](Frame& f, uint64_t) { f.forces[0].assign(1, MiyuraVec3{5.0f, 0.0f, 0.0f}); };
    s.step(push);
    CHECK(rlen2(s.vel(1)) > 1e-4f);  // 对照：常规帧速度非零
    // pause = 1, reset = 1, dt = 1.0f
    MiyuraStatus st = MIYURA_ERR_INTERNAL;
    s.step([](Frame& f, uint64_t) { f.in.pause = 1; f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; }, 1.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(bits_zero3(s.vel(1)));
    s.step(push);
    CHECK(rlen2(s.vel(1)) > 1e-4f);
    // pause = 0, reset = 1, dt = +0.0f
    s.step([](Frame& f, uint64_t) { f.ctl[0].reset_mode = MIYURA_RESET_SAVED_POSE; }, 0.0f, &st);
    CHECK_EQ(st, MIYURA_OK);
    CHECK(bits_zero3(s.vel(1)));
}

TEST(c3_5_speed_limit_denominator) {
    auto run = [](float dt) {
        Model m = hanging_chain(2, 0.3f);
        m.chains[0].gravity = 0.0f;
        m.chains[0].stiffness = 0.0f;
        Sim s(m, {mat_identity()}, {{MiyuraResetPose{{0.0f, -0.3f, 0.0f}, {0, 0, 0}}}});
        s.step(nullptr, dt);
        s.step([](Frame& f, uint64_t) { f.forces[0].assign(1, MiyuraVec3{5.0f, 0.0f, 0.0f}); }, dt);
        R3 v = s.vel(1);
        return std::sqrt(static_cast<double>(v.x) * v.x + static_cast<double>(v.y) * v.y + static_cast<double>(v.z) * v.z);
    };
    const double v_half = run(0.5f), v_one = run(1.0f);
    const double want_half = 0.2f / (2.0f - 0.5f);  // 0.2f / 1.5f
    CHECK(std::fabs(v_half - want_half) < 2e-6);
    CHECK(std::fabs(v_one - 0.2f) < 2e-6);
    CHECK(std::fabs(v_half - 0.2f / 2.0f) > 1e-3);  // 区分错误的分母 2.0f
}

// ============================================================================================ 零重力重合节点
TEST(c5_9_zero_gravity_coincident_nodes) {
    // 阶段 B 内核：相邻节点重合、g = 0.0f，重力项为零向量 -> 无任何合力，速度保持 +0，位置不动
    for (float k_stiff : {0.0f, 0.02f}) {
        Harness h;
        h.m = hanging_chain(4, 0.1f);
        h.m.chains[0].gravity = 0.0f;
        h.m.chains[0].stiffness = k_stiff;
        h.m.chains[0].air_resistance = 0.0f;
        h.f = make_frame(h.m, 1, 1.0f);
        CHECK(h.build());
        if (!h.inst) return;
        miyura::Ctx x = h.ctx(1.0f);
        const R3 P[4] = {{0, 0, 0}, {0.1f, 0, 0}, {0.1f, 0, 0}, {0.1f, 0, 0}};  // 节点 1、2、3 重合
        for (uint32_t i = 0; i < 4; ++i) x.S.p[i] = miyura::V3{P[i].x, P[i].y, P[i].z};
        // 刚度遍的静止目标与位置无关：本检查只关心重力项，故刚度为正时放宽到“有限且 v 等于 Δa”之外的断言
        miyura::stage_b_motion(x, 0, miyura::m4_identity(), 1.0f, false);
        for (uint32_t i = 1; i < 4; ++i) {
            CHECK(std::isfinite(x.S.v[i].x) && std::isfinite(x.S.v[i].y) && std::isfinite(x.S.v[i].z));
            CHECK(std::isfinite(x.S.p[i].x) && std::isfinite(x.S.p[i].y) && std::isfinite(x.S.p[i].z));
            if (k_stiff == 0.0f) {
                CHECK(bits_zero3(R3{x.S.v[i].x, x.S.v[i].y, x.S.v[i].z}));
                CHECK_BITS(x.S.p[i].x, P[i].x);
                CHECK_BITS(x.S.p[i].y, P[i].y);
                CHECK_BITS(x.S.p[i].z, P[i].z);
            }
        }
    }
    // 经 ABI：重合节点、g = 0 的链连续步进成功、输出与状态有限，且两次运行逐位相同
    auto run = []() {
        Model m = hanging_chain(4, 0.1f);
        m.chains[0].gravity = 0.0f;
        Sim s(m, {mat_identity()},
              {{MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}}, MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}},
                MiyuraResetPose{{0.0f, -0.1f, 0.0f}, {0, 0, 0}}}});
        Bytes all;
        for (int i = 0; i < 4; ++i) {
            Snap a = s.step(nullptr);
            for (auto& p : a.pos) {
                CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
            }
            all.insert(all.end(), a.bytes.begin(), a.bytes.end());
        }
        Bytes st = s.save();
        all.insert(all.end(), st.begin(), st.end());
        return all;
    };
    long where = 0;
    CHECK(tfw::run_twice_identical(run, &where));
}

// ============================================================================================ 浮点环境拦截与非规格化保留
namespace {
MiyuraWarmupInput warmup_of(const Frame& f) {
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
MiyuraTimeAdvanceInput advance_of(const Frame& f) {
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
Bytes save_of(const MiyuraInstance* inst) {
    uint32_t nb = 0;
    CHECK_EQ(miyura_query_state_size(inst, &nb), MIYURA_OK);
    Bytes b(nb, 0xEE);
    CHECK_EQ(miyura_save_state(inst, b.data(), nb), MIYURA_OK);
    return b;
}
struct BadEnv {
    const char* name;
    unsigned int (*make)(unsigned int saved);
};
const BadEnv kBadEnvs[] = {
    {"FTZ", [](unsigned int s) { return s | (1u << 15); }},
    {"DAZ", [](unsigned int s) { return s | (1u << 6); }},
    {"RC=down", [](unsigned int s) { return (s & ~(3u << 13)) | (1u << 13); }},
    {"RC=up", [](unsigned int s) { return (s & ~(3u << 13)) | (2u << 13); }},
    {"RC=toward-zero", [](unsigned int s) { return (s & ~(3u << 13)) | (3u << 13); }},
};
}  // namespace

TEST(c5_10_fp_env_rejected_by_step_warmup_advance_and_batch) {
    Model m = hanging_chain(5, 0.1f);
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    if (!inst) return;
    Frame f = make_frame(m, 1, 1.0f);
    f.finalize();
    MiyuraWarmupInput w = warmup_of(f);
    MiyuraTimeAdvanceInput adv = advance_of(f);
    // 先在正常环境推进一次，让状态块非平凡
    {
        Output o(5, 0);
        CHECK_EQ(miyura_warmup(inst, &w, 2, &o.out), MIYURA_OK);
        uint32_t subs = 0;
        CHECK_EQ(miyura_advance_time(inst, 1.5f / 64.0f, &adv, &o.out, &subs), MIYURA_OK);
    }
    const Bytes before = save_of(inst);
    const unsigned int saved = _mm_getcsr();
    for (const BadEnv& e : kBadEnvs) {
        const unsigned int mode = e.make(saved);
        Output o(5, 0);
        o.fill(0xAB);
        const Bytes sentinel = o.bytes();
        uint32_t subs = 77;
        MiyuraInstance* one[1] = {inst};
        uint32_t first_err = 123;
        _mm_setcsr(mode);
        MiyuraStatus s_step = miyura_step(inst, &f.in, &o.out);
        MiyuraStatus s_warm = miyura_warmup(inst, &w, 3, &o.out);
        MiyuraStatus s_adv = miyura_advance_time(inst, 1.0f / 64.0f, &adv, &o.out, &subs);
        MiyuraStatus s_batch = miyura_step_batch(one, &f.in, &o.out, 1, &first_err);
        _mm_setcsr(saved);
        if (s_step != MIYURA_ERR_INCOMPATIBLE_FP_ENV || s_warm != MIYURA_ERR_INCOMPATIBLE_FP_ENV ||
            s_adv != MIYURA_ERR_INCOMPATIBLE_FP_ENV || s_batch != MIYURA_ERR_INCOMPATIBLE_FP_ENV)
            std::printf("  env %s: step %d warmup %d advance %d batch %d\n", e.name, s_step, s_warm, s_adv, s_batch);
        CHECK_EQ(s_step, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_warm, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_adv, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK_EQ(s_batch, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
        CHECK(same_bytes(o.bytes(), sentinel));  // 输出缓冲未写
        CHECK(same_bytes(save_of(inst), before));  // 状态块不变
    }
    // 恢复正常环境后同一输入成功（对照）
    Output o(5, 0);
    uint64_t done;
    std::memcpy(&done, inst->state + inst->layout.completed_steps, 8);
    Frame f2 = make_frame(m, done + 1, 1.0f);
    f2.finalize();
    CHECK_EQ(miyura_step(inst, &f2.in, &o.out), MIYURA_OK);
    miyura_destroy(inst);
}

TEST(c5_10_denormals_preserved_in_reference_mode) {
    // 局部根偏移与父平移均为非规格化数：根位置 p_0 = 1*t + ... + tx 必须保留非规格化（FTZ 会得到 0）
    const float t_local = 3.0e-39f, tx = 1.0e-40f;
    CHECK(std::fpclassify(t_local) == FP_SUBNORMAL && std::fpclassify(tx) == FP_SUBNORMAL);
    auto run = [&](R3* p0_out) {
        Model m = hanging_chain(4, 0.1f);
        m.chains[0].local_root_offset = MiyuraVec3{t_local, 0.0f, 0.0f};
        m.finalize();
        Sim s(m, {mat_translate(tx, 0.0f, 0.0f)}, {poses_dir(4, 0.1f, 0.0f, -1.0f)});
        Bytes all;
        for (int i = 0; i < 3; ++i) {
            Snap a = s.step(nullptr);
            if (i == 2 && p0_out) *p0_out = to_r3(a.pos[0]);
            all.insert(all.end(), a.bytes.begin(), a.bytes.end());
        }
        return all;
    };
    R3 p0{};
    long where = 0;
    CHECK(tfw::run_twice_identical([&] { return run(nullptr); }, &where));
    run(&p0);
    const float want = (((1.0f * t_local) + (0.0f * 0.0f)) + (0.0f * 0.0f)) + (1.0f * tx);  // w = 1
    CHECK(want != 0.0f && std::fpclassify(want) == FP_SUBNORMAL);
    CHECK_BITS(p0.x, want);
}

// ============================================================================================ Phase 0：左手宿主双侧共轭
namespace {
struct Mat3d {
    double a[3][3];
};
Mat3d mul3(const Mat3d& A, const Mat3d& B) {
    Mat3d C{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            double s = 0;
            for (int k = 0; k < 3; ++k) s += A.a[i][k] * B.a[k][j];
            C.a[i][j] = s;
        }
    return C;
}
Mat3d transpose3(const Mat3d& A) {
    Mat3d T{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) T.a[i][j] = A.a[j][i];
    return T;
}
Mat3d rot_xyz(double ax, double ay, double az) {
    Mat3d X{{{1, 0, 0}, {0, std::cos(ax), -std::sin(ax)}, {0, std::sin(ax), std::cos(ax)}}};
    Mat3d Y{{{std::cos(ay), 0, std::sin(ay)}, {0, 1, 0}, {-std::sin(ay), 0, std::cos(ay)}}};
    Mat3d Z{{{std::cos(az), -std::sin(az), 0}, {std::sin(az), std::cos(az), 0}, {0, 0, 1}}};
    return mul3(Z, mul3(Y, X));
}
MiyuraMat4x4 to_mat(const Mat3d& R, const double t[3]) {
    MiyuraMat4x4 M{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) M.m[4 * i + j] = static_cast<float>(R.a[i][j]);
        M.m[4 * i + 3] = static_cast<float>(t[i]);
    }
    M.m[15] = 1.0f;
    return M;
}
// 用一帧步进（外部父变换或碰撞骨骼变换取 M）检验
MiyuraStatus step_with(const MiyuraMat4x4& M, bool as_bone) {
    Model m = hanging_chain(3, 0.1f);
    if (as_bone) m.prim[0].push_back(sphere(7, 0.03f));
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    if (!inst) return MIYURA_ERR_INTERNAL;
    Frame f = make_frame(m, 1, 1.0f);
    if (as_bone) f.bones.push_back(MiyuraBoneTransform{7, M});
    else f.parents[0] = M;
    f.finalize();
    Output o(3, 0);
    MiyuraStatus st = miyura_step(inst, &f.in, &o.out);
    miyura_destroy(inst);
    return st;
}
}  // namespace

TEST(c9_1_left_handed_host_two_sided_conjugation_accepted_one_sided_rejected) {
    // S 为含一次反射的轴映射（det = -1，S^-1 = S^T）
    const Mat3d refl[3] = {{{{1, 0, 0}, {0, 1, 0}, {0, 0, -1}}},
                           {{{1, 0, 0}, {0, 0, 1}, {0, 1, 0}}},
                           {{{-1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}};
    for (const Mat3d& S : refl) {
        const Mat3d St = transpose3(S);
        for (int i = 0; i < 6; ++i) {
            const Mat3d R = rot_xyz(0.3 + 0.7 * i, -0.5 + 0.45 * i, 1.1 - 0.35 * i);  // 宿主侧真旋转（det = +1）
            const double t[3] = {0.4 + i, -0.2, 0.9};
            const double ts[3] = {S.a[0][0] * t[0] + S.a[0][1] * t[1] + S.a[0][2] * t[2],
                                  S.a[1][0] * t[0] + S.a[1][1] * t[1] + S.a[1][2] * t[2],
                                  S.a[2][0] * t[0] + S.a[2][1] * t[1] + S.a[2][2] * t[2]};
            const MiyuraMat4x4 good = to_mat(mul3(S, mul3(R, St)), ts);  // 双侧共轭：S R S^-1
            const MiyuraMat4x4 left = to_mat(mul3(S, R), ts);            // 单侧左乘反射
            const MiyuraMat4x4 right = to_mat(mul3(R, S), ts);           // 单侧右乘反射
            // 行列式（的显式写法）：双侧共轭为正，单侧为负
            auto det = [](const MiyuraMat4x4& M) {
                const float* m = M.m;
                return ((m[0] * ((m[5] * m[10]) - (m[6] * m[9]))) - (m[1] * ((m[4] * m[10]) - (m[6] * m[8])))) +
                       (m[2] * ((m[4] * m[9]) - (m[5] * m[8])));
            };
            CHECK(det(good) > 0.0f);
            CHECK(det(left) < 0.0f && det(right) < 0.0f);
            for (bool as_bone : {false, true}) {
                CHECK_EQ(step_with(good, as_bone), MIYURA_OK);
                CHECK_EQ(step_with(left, as_bone), MIYURA_ERR_INVALID_DOMAIN);
                CHECK_EQ(step_with(right, as_bone), MIYURA_ERR_INVALID_DOMAIN);
            }
        }
    }
}

// ============================================================================================ 浮点环境守卫恢复
namespace {
// S9 第 4 节参考范式（x64）
struct MiyuraFpEnvGuardX64 {
    unsigned int saved_mxcsr;
    MiyuraFpEnvGuardX64() noexcept : saved_mxcsr(_mm_getcsr()) {
        const unsigned int mask = (1u << 15) | (1u << 6) | (3u << 13);
        _mm_setcsr(saved_mxcsr & ~mask);
    }
    ~MiyuraFpEnvGuardX64() noexcept { _mm_setcsr(saved_mxcsr); }
};
}  // namespace

TEST(c9_2_fp_env_guard_restores_control_word_bitwise) {
    Model m = hanging_chain(5, 0.1f);
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&m.cfg, &inst), MIYURA_OK);
    if (!inst) return;
    Frame f = make_frame(m, 1, 1.0f);
    f.finalize();
    MiyuraWarmupInput w = warmup_of(f);
    MiyuraTimeAdvanceInput adv = advance_of(f);
    Output o(5, 0);

    const unsigned int original = _mm_getcsr();
    const unsigned int dirty = original | (1u << 15) | (1u << 6);  // FTZ + DAZ（RC 保持）
    _mm_setcsr(dirty);
    const unsigned int dirty_read = _mm_getcsr();
    CHECK((dirty_read & ((1u << 15) | (1u << 6))) == ((1u << 15) | (1u << 6)));
    // 无守卫：被拒绝（对照）
    CHECK_EQ(miyura_step(inst, &f.in, &o.out), MIYURA_ERR_INCOMPATIBLE_FP_ENV);
    MiyuraStatus st_warm, st_adv;
    uint32_t subs = 0;
    unsigned int after_guard;
    {
        MiyuraFpEnvGuardX64 guard;
        st_warm = miyura_warmup(inst, &w, 2, &o.out);
        st_adv = miyura_advance_time(inst, 1.5f / 64.0f, &adv, &o.out, &subs);
    }
    after_guard = _mm_getcsr();
    CHECK_EQ(st_warm, MIYURA_OK);
    CHECK_EQ(st_adv, MIYURA_OK);
    CHECK_EQ(after_guard, dirty_read);  // 守卫析构后控制字逐位复原（含 FTZ / DAZ 位与全部其余位）
    // 守卫内的 miyura_step：先把实例交给 MANUAL_ONLY 模型，避免策略限制干扰
    Model m2 = hanging_chain(5, 0.1f);
    m2.finalize();
    MiyuraInstance* inst2 = nullptr;
    _mm_setcsr(original);
    CHECK_EQ(miyura_create(&m2.cfg, &inst2), MIYURA_OK);
    if (inst2) {
        Frame f2 = make_frame(m2, 1, 1.0f);
        f2.finalize();
        _mm_setcsr(dirty);
        const unsigned int dirty2 = _mm_getcsr();
        MiyuraStatus st_step;
        {
            MiyuraFpEnvGuardX64 guard;
            st_step = miyura_step(inst2, &f2.in, &o.out);
        }
        const unsigned int restored = _mm_getcsr();
        CHECK_EQ(st_step, MIYURA_OK);
        CHECK_EQ(restored, dirty2);
        miyura_destroy(inst2);
    }
    _mm_setcsr(original);
    miyura_destroy(inst);
}

// ============================================================================================ 零回读与错误兜底
TEST(c9_3_read_output_after_failed_step_returns_last_good_frame) {
    Model m = hanging_chain(5, 0.1f);
    Sim s(m, {mat_identity()}, {poses_dir(5, 0.1f, 0.0f, -1.0f)});
    // 尚无任何合法帧：错误之后读回确定性初态（全零位置、单位矩阵），不出现未初始化字节
    {
        MiyuraStatus st = MIYURA_OK;
        s.step([](Frame& f, uint64_t) { f.in.dt = -1.0f; }, -1.0f, &st);
        CHECK_EQ(st, MIYURA_ERR_INVALID_DOMAIN);
        const Bytes init = s.read_out();
        Output expect(5, 0);
        for (auto& p : expect.pos) p = MiyuraVec3{0.0f, 0.0f, 0.0f};
        for (auto& M : expect.mu) M = mat_identity();
        for (auto& M : expect.ms) M = mat_identity();
        CHECK(same_bytes(init, expect.bytes()));
        CHECK(same_bytes(s.read_out(), init));  // 稳定
    }
    s.step(nullptr);
    Snap good = s.step(nullptr);
    CHECK(same_bytes(s.read_out(), good.bytes));
    const Bytes before = s.save();
    // 三类失败：帧号错误、负步长、计算期非有限
    struct Bad {
        const char* what;
        Edit edit;
        float dt;
    };
    const Bad bads[] = {
        {"frame_index", [](Frame& f, uint64_t) { f.in.frame_index += 5; }, 1.0f},
        {"negative dt", nullptr, -0.5f},
        {"non-finite", [](Frame& f, uint64_t) { f.forces[0].assign(4, MiyuraVec3{3.0e38f, 3.0e38f, 3.0e38f}); }, 1.0f},
    };
    for (const Bad& b : bads) {
        MiyuraStatus st = MIYURA_OK;
        Snap r = s.step(b.edit, b.dt, &st);
        if (st == MIYURA_OK) std::printf("  %s unexpectedly succeeded\n", b.what);
        CHECK(st != MIYURA_OK);
        CHECK(same_bytes(r.bytes, s.sentinel()));  // 失败调用不写 out
        CHECK(same_bytes(s.save(), before));
        const Bytes rb = s.read_out();
        CHECK(same_bytes(rb, good.bytes));  // 兜底读取得到上一合法帧
    }
    // 读回的矩阵全部有限（无未初始化数据）
    for (auto& M : good.mu)
        for (float v : M.m) CHECK(std::isfinite(v));
}

// ============================================================================================ 群组相关部分
namespace {
MiyuraStatus create_status(Model& m) {
    m.finalize();
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(0x1);
    MiyuraStatus st = miyura_create(&m.cfg, &inst);
    if (st != MIYURA_OK) CHECK(inst == nullptr);
    else miyura_destroy(inst);
    return st;
}
Model two_chains() {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(4, 0.1f);
    m.chains[0].compute_mode = m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    return m;
}
}  // namespace

TEST(c1_6_companion_references) {
    const MiyuraStatus REF = MIYURA_ERR_INVALID_TOPOLOGY_REF;
    {  // 对照：合法同伴；同一源节点多个不同同伴；两链互相声明
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
        CHECK_EQ(create_status(m), MIYURA_OK);
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 1});
        CHECK_EQ(create_status(m), MIYURA_OK);
        m.comps[1][1].push_back(MiyuraCompanionRef{0, 2});
        CHECK_EQ(create_status(m), MIYURA_OK);
    }
    {  // 同伴指向根节点 0
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 0});
        CHECK_EQ(create_status(m), REF);
    }
    {  // 同伴指向本链
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{0, 1});
        CHECK_EQ(create_status(m), REF);
        Model m2 = two_chains();
        m2.comps[0][1].push_back(MiyuraCompanionRef{0, 3});
        CHECK_EQ(create_status(m2), REF);
    }
    {  // 同一源节点的同伴列表重复
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
        CHECK_EQ(create_status(m), REF);
        Model m2 = two_chains();
        m2.comps[0][1].push_back(MiyuraCompanionRef{1, 1});
        m2.comps[0][1].push_back(MiyuraCompanionRef{1, 3});
        m2.comps[0][1].push_back(MiyuraCompanionRef{1, 1});
        CHECK_EQ(create_status(m2), REF);
    }
    {  // 越界：节点号 == N_target、链号越界
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 4});
        CHECK_EQ(create_status(m), REF);
        Model m2 = two_chains();
        m2.comps[0][1].push_back(MiyuraCompanionRef{2, 1});
        CHECK_EQ(create_status(m2), REF);
    }
}

TEST(c1_6_parent_cycles_and_upstream_order) {
    const MiyuraStatus REF = MIYURA_ERR_INVALID_TOPOLOGY_REF;
    {  // 对照：链 1 依附链 0（上游编号更小）
        Model m = two_chains();
        m.chains[1].has_external_parent = 0;
        m.chains[1].parent_ref = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
        CHECK_EQ(create_status(m), MIYURA_OK);
    }
    {  // 父子成环：0 -> 1 且 1 -> 0
        Model m = two_chains();
        m.chains[0].has_external_parent = 0;
        m.chains[0].parent_ref = MiyuraNodeRef{1, 3, 0, {0, 0, 0}};
        m.chains[1].has_external_parent = 0;
        m.chains[1].parent_ref = MiyuraNodeRef{0, 3, 0, {0, 0, 0}};
        CHECK_EQ(create_status(m), REF);
    }
    {  // 上游编号大于本链（无环但违反 upstream < self）
        Model m = two_chains();
        m.chains[0].has_external_parent = 0;
        m.chains[0].parent_ref = MiyuraNodeRef{1, 3, 0, {0, 0, 0}};
        CHECK_EQ(create_status(m), REF);
    }
    {  // 三链环 0 -> 2 -> 1 -> 0
        Model m = two_chains();
        m.add_chain(4, 0.1f);
        m.chains[2].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
        m.chains[0].has_external_parent = 0;
        m.chains[0].parent_ref = MiyuraNodeRef{2, 1, 0, {0, 0, 0}};
        m.chains[1].has_external_parent = 0;
        m.chains[1].parent_ref = MiyuraNodeRef{0, 1, 0, {0, 0, 0}};
        m.chains[2].has_external_parent = 0;
        m.chains[2].parent_ref = MiyuraNodeRef{1, 1, 0, {0, 0, 0}};
        CHECK_EQ(create_status(m), REF);
    }
}

TEST(c1_6_single_chain_mode_isolation) {
    const MiyuraStatus REF = MIYURA_ERR_INVALID_TOPOLOGY_REF;
    {  // compute_mode == 1 的链被同伴引用
        Model m = two_chains();
        m.comps[1][1].push_back(MiyuraCompanionRef{0, 2});
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
        CHECK_EQ(create_status(m), REF);
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_AUTO;  // 对照：改回非单链即合法
        CHECK_EQ(create_status(m), MIYURA_OK);
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_GROUP_PREFERRED;
        CHECK_EQ(create_status(m), MIYURA_OK);
    }
    {  // compute_mode == 1 的链自己携带同伴引用
        Model m = two_chains();
        m.comps[0][1].push_back(MiyuraCompanionRef{1, 2});
        m.chains[0].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
        CHECK_EQ(create_status(m), REF);
    }
    {  // compute_mode == 1 的链携带目标链 / 线段碰撞
        Model m = two_chains();
        m.chains[1].target_chain_index = 0;
        m.chains[1].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
        CHECK_EQ(create_status(m), REF);
        Model m2 = two_chains();
        m2.chains[1].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
        m2.chains[1].compute_mode = MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY;
        CHECK_EQ(create_status(m2), REF);
    }
}

TFW_MAIN()
