// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// miyura_rig 蒙皮网格拟合身体碰撞体测试，全部使用合成数据：
//   1. 圆柱 / 球状点云：胶囊半径与端点在容差内；来源标记 MESH_FIT；结果条目与信息；
//   2. 顶点顺序确定性：打乱顶点（含权重平局）后条目与原语逐位一致；主骨骼数组与 CSR 权重等价；
//   3. 排除规则：物理链骨及其子孙、短骨 / 末端标志骨、顶点不足、低权重、无骨顶点；选项开关；
//   4. 按骨去重（手填 / 世界定向 / 胶囊 bone_b）、重复调用幂等、碰撞体列表被替换后结果作废；
//   5. 参数错误、状态错误与失败原子性；
//   6. 头发链挂在头下、头部是球状网格：拟合后头发不穿入头部（120 帧），且与“手工把同样胶囊作手填碰撞体”的会话逐位一致，
//      并证明没有碰撞体时头发会穿入（对照），帧循环零分配。
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "r4_alloc.h"
#include "rig_synth.h"
#include "rigmodel.h"
#include "session.h"
#include "context.h"
#include "miyura_rig/miyura_rig.h"
#include "tfw.h"

using namespace miyura_rig;
using rs::new_err;

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Mesh {
    std::vector<double> pos;
    std::vector<uint32_t> bone;
    void add(double x, double y, double z, uint32_t b) {
        pos.push_back(x);
        pos.push_back(y);
        pos.push_back(z);
        bone.push_back(b);
    }
    size_t size() const { return bone.size(); }
};

// 竖直圆柱面（轴 = (cx, *, cz)），rings 圈、每圈 per 点
void add_cylinder(Mesh& m, uint32_t b, double cx, double cz, double y0, double y1, double R, int rings, int per) {
    for (int k = 0; k < rings; ++k) {
        const double y = rings > 1 ? y0 + (y1 - y0) * static_cast<double>(k) / static_cast<double>(rings - 1) : y0;
        for (int j = 0; j < per; ++j) {
            const double a = 2.0 * kPi * static_cast<double>(j) / static_cast<double>(per);
            m.add(cx + R * std::cos(a), y, cz + R * std::sin(a), b);
        }
    }
}

// 斐波那契球面
void add_sphere(Mesh& m, uint32_t b, const double c[3], double R, int n) {
    const double ga = kPi * (3.0 - std::sqrt(5.0));
    for (int i = 0; i < n; ++i) {
        const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / static_cast<double>(n);
        const double rr = std::sqrt(1.0 - y * y), a = ga * static_cast<double>(i);
        m.add(c[0] + R * rr * std::cos(a), c[1] + R * y, c[2] + R * rr * std::sin(a), b);
    }
}

// 线性同余洗牌（跨平台确定）
void shuffle_idx(std::vector<size_t>& v, uint64_t seed) {
    uint64_t s = seed;
    for (size_t i = v.size(); i > 1; --i) {
        s = s * 6364136223846793005ull + 1442695040888963407ull;
        std::swap(v[i - 1], v[static_cast<size_t>((s >> 33) % i)]);
    }
}

struct FitIO {
    MiyuraRigMeshFitInput in{};
    std::vector<uint32_t> off, wb;
    std::vector<float> w;
};

// 主骨骼数组输入
MiyuraRigMeshFitInput prim_input(const Mesh& m) {
    MiyuraRigMeshFitInput in{};
    in.struct_size = sizeof in;
    in.vertex_count = static_cast<uint32_t>(m.size());
    in.positions = m.pos.data();
    in.primary_bone = m.bone.data();
    return in;
}

MiyuraRigMeshFitOptions defopt() {
    MiyuraRigMeshFitOptions o{};
    o.struct_size = sizeof o;
    CHECK(miyura_rig_mesh_fit_options_default(&o) == MIYURA_RIG_OK);
    return o;
}

std::vector<MiyuraRigMeshFitEntry> entries_of(MiyuraRigContext* c) {
    size_t n = 0;
    miyura_rig_get_mesh_fit_entries(c, nullptr, 0, &n);
    std::vector<MiyuraRigMeshFitEntry> v(n);
    if (n) CHECK(miyura_rig_get_mesh_fit_entries(c, v.data(), n, &n) == MIYURA_RIG_OK);
    return v;
}

MiyuraRigMeshFitInfo info_of(MiyuraRigContext* c) {
    MiyuraRigMeshFitInfo i{};
    i.struct_size = sizeof i;
    CHECK(miyura_rig_get_mesh_fit_info(c, &i) == MIYURA_RIG_OK);
    return i;
}

const MiyuraRigMeshFitEntry* find_entry(const std::vector<MiyuraRigMeshFitEntry>& v, uint32_t bone) {
    for (const auto& e : v)
        if (e.bone == bone) return &e;
    return nullptr;
}

// 骨局部点 -> 世界（合成骨架的静止矩阵为 double 行主序）
void to_world(const rs::Synth& syn, uint32_t bone, const float p[3], double out[3]) {
    const double* m = &syn.mats[static_cast<size_t>(bone) * 16];
    for (int r = 0; r < 3; ++r)
        out[r] = m[4 * r + 0] * static_cast<double>(p[0]) + m[4 * r + 1] * static_cast<double>(p[1]) +
                 m[4 * r + 2] * static_cast<double>(p[2]) + m[4 * r + 3];
}

double seg_dist(const double p[3], const double A[3], const double B[3]) {
    const double u[3] = {B[0] - A[0], B[1] - A[1], B[2] - A[2]};
    const double d[3] = {p[0] - A[0], p[1] - A[1], p[2] - A[2]};
    const double uu = u[0] * u[0] + u[1] * u[1] + u[2] * u[2];
    const double du = d[0] * u[0] + d[1] * u[1] + d[2] * u[2];
    double t = uu <= 1e-24 ? 0.0 : du / uu;
    t = std::min(1.0, std::max(0.0, t));
    const double r[3] = {d[0] - t * u[0], d[1] - t * u[1], d[2] - t * u[2]};
    return std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
}

// 人形骨架：hips 0 / spine 1 / head 2 / hair_a_1..3 / hand / finger / eye(IS_END) / twig
struct Body {
    rs::Synth syn;
    int hips = 0, spine = 0, head = 0, hair_root = -1, hair_mid = -1, hair_tip = -1, hand = 0, finger = 0, eye = 0;

    Body() {
        hips = syn.add("hips", -1, 0.0, 0.9, 0.0, 0.0, 1.1, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        spine = syn.add("spine", hips, 0.0, 1.1, 0.0, 0.0, 1.4, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", spine, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const double dn[3] = {0.0, -1.0, 0.0};
        double h[3] = {0.13, 1.56, 0.0};
        hair_root = syn.add_dir("hair_a_1", head, h, dn, 0.08);
        h[1] -= 0.08;
        hair_mid = syn.add_dir("hair_a_2", hair_root, h, dn, 0.08);
        h[1] -= 0.08;
        hair_tip = syn.add_dir("hair_a_3", hair_mid, h, dn, 0.08);
        hand = syn.add("hand_R", spine, -0.2, 1.3, 0.0, -0.2, 1.1, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        finger = syn.add("finger_R", hand, -0.2, 1.1, 0.0, -0.2, 1.07, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);  // 长 0.03
        eye = syn.add("eye_L", head, 0.03, 1.55, 0.09, 0.03, 1.55, 0.2, MIYURA_RIG_BONE_IS_END);           // 长 0.11 但末端标志
    }
};

struct Setup {
    rs::Ctx ctx;
    Body body;
    explicit Setup(bool with_chains = true) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        ctx.skeleton(body.syn);
        if (with_chains) {
            ctx.candidates({static_cast<uint32_t>(body.hair_root)});
            ctx.discover_group();
        }
    }
};

Mesh body_mesh(const Body& b) {
    Mesh m;
    add_cylinder(m, static_cast<uint32_t>(b.hips), 0.0, 0.0, 0.88, 1.12, 0.12, 12, 16);          // 轴 = 骨，延伸出头尾
    add_cylinder(m, static_cast<uint32_t>(b.spine), 0.0, 0.0, 1.08, 1.42, 0.10, 12, 16);
    const double hc[3] = {0.0, 1.52, 0.0};
    add_sphere(m, static_cast<uint32_t>(b.head), hc, 0.10, 400);
    add_cylinder(m, static_cast<uint32_t>(b.hair_root), 0.13, 0.0, 1.5, 1.58, 0.01, 4, 8);        // 头发蒙皮（应被排除）
    add_cylinder(m, static_cast<uint32_t>(b.hair_tip), 0.13, 0.0, 1.3, 1.4, 0.01, 4, 8);
    add_cylinder(m, static_cast<uint32_t>(b.finger), -0.2, 0.0, 1.06, 1.11, 0.01, 4, 8);         // 短骨
    add_cylinder(m, static_cast<uint32_t>(b.eye), 0.03, 0.14, 1.55, 1.55, 0.01, 1, 20);          // 末端标志骨
    add_cylinder(m, static_cast<uint32_t>(b.hand), -0.2, 0.0, 1.1, 1.3, 0.04, 2, 4);              // 8 个顶点 < 12
    return m;
}

bool same_entries(const std::vector<MiyuraRigMeshFitEntry>& a, const std::vector<MiyuraRigMeshFitEntry>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof a[0]) == 0);
}

bool same_prims(const std::vector<Prim>& a, const std::vector<Prim>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i) {
        const Prim &p = a[i], &q = b[i];
        if (p.shape != q.shape || p.bone_a != q.bone_a || p.bone_b != q.bone_b || p.group != q.group || p.mask != q.mask ||
            p.source != q.source || tfw::fbits(p.radius) != tfw::fbits(q.radius))
            return false;
        for (int k = 0; k < 3; ++k)
            if (tfw::fbits(p.a[k]) != tfw::fbits(q.a[k]) || tfw::fbits(p.b[k]) != tfw::fbits(q.b[k])) return false;
    }
    return true;
}

}  // namespace

// ------------------------------------------------------------------ 1. 圆柱与球
TEST(cylinder_and_sphere_fit) {
    Setup s;
    const Body& B = s.body;
    Mesh m;
    add_cylinder(m, static_cast<uint32_t>(B.spine), 0.0, 0.0, 1.08, 1.42, 0.10, 12, 16);
    const double hc[3] = {0.0, 1.52, 0.0};
    add_sphere(m, static_cast<uint32_t>(B.head), hc, 0.10, 600);
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);

    const MiyuraRigMeshFitInfo inf = info_of(s.ctx.c);
    CHECK(inf.valid == 1 && inf.vertex_count == m.size() && inf.used_vertex_count == m.size());
    CHECK(inf.fitted_count == 2 && inf.capsule_count + inf.sphere_count == 2);
    const auto ents = entries_of(s.ctx.c);
    CHECK(ents.size() == 2);
    CHECK(ents[0].bone == static_cast<uint32_t>(B.spine) && ents[1].bone == static_cast<uint32_t>(B.head));  // 骨下标升序

    // 圆柱：半径 0.10；世界端点 (0, 1.08 + ...)：u 范围 = y [1.08, 1.42]，端点 = y 1.18 / 1.32 ... 即 [lo + r, hi - r]
    const MiyuraRigMeshFitEntry& c = ents[0];
    CHECK(c.status == MIYURA_RIG_MESHFIT_ST_FITTED && c.shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(std::fabs(c.radius - 0.10f) < 1e-4f);
    double a[3], b[3];
    to_world(B.syn, c.bone, c.point_a, a);
    to_world(B.syn, c.bone, c.point_b, b);
    CHECK(std::fabs(a[1] - 1.18) < 1e-3 && std::fabs(b[1] - 1.32) < 1e-3);
    CHECK(std::fabs(a[0]) < 1e-4 && std::fabs(a[2]) < 1e-4 && std::fabs(b[0]) < 1e-4 && std::fabs(b[2]) < 1e-4);

    // 球：球面点云在轴向的 0.75 分位横向距离约 0.968 R；中心线贴近球心
    const MiyuraRigMeshFitEntry& h = ents[1];
    CHECK(h.status == MIYURA_RIG_MESHFIT_ST_FITTED);
    CHECK(h.radius > 0.095f && h.radius < 0.101f);
    to_world(B.syn, h.bone, h.point_a, a);
    if (h.shape == MIYURA_RIG_SHAPE_CAPSULE) to_world(B.syn, h.bone, h.point_b, b);
    else std::memcpy(b, a, sizeof a);
    CHECK(seg_dist(hc, a, b) < 0.005);
    CHECK(std::fabs(0.5 * (a[1] + b[1]) - 1.52) < 0.01);

    // 来源标记 MESH_FIT
    CHECK(s.ctx.c->model.prims.size() == 2);
    uint32_t src = 99;
    CHECK(miyura_rig_get_collider_source(s.ctx.c, 0, &src) == MIYURA_RIG_OK && src == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT);
    CHECK(miyura_rig_get_collider_source(s.ctx.c, 1, &src) == MIYURA_RIG_OK && src == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT);
    CHECK(miyura_rig_get_collider_source(s.ctx.c, 2, &src) == MIYURA_RIG_ERR_INVALID_ARGUMENT);

    // 横向居中：圆柱偏离骨轴 0.05 时胶囊轴跟着偏
    Mesh m2;
    add_cylinder(m2, static_cast<uint32_t>(B.spine), 0.05, -0.03, 1.08, 1.42, 0.10, 12, 16);
    const MiyuraRigMeshFitInput in2 = prim_input(m2);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    const auto e2 = entries_of(s.ctx.c);
    CHECK(e2.size() == 1 && std::fabs(e2[0].radius - 0.10f) < 1e-4f);
    to_world(B.syn, e2[0].bone, e2[0].point_a, a);
    CHECK(std::fabs(a[0] - 0.05) < 1e-3 && std::fabs(a[2] + 0.03) < 1e-3);

    // 半径分位数与余量
    MiyuraRigMeshFitOptions o = defopt();
    o.radius_quantile = 1.0f;
    o.radius_margin = 0.01f;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in2, &o, &e) == MIYURA_RIG_OK);
    CHECK(std::fabs(entries_of(s.ctx.c)[0].radius - 0.11f) < 1e-4f);
    // 低于下限 -> min_radius
    Mesh thin;
    add_cylinder(thin, static_cast<uint32_t>(B.spine), 0.0, 0.0, 1.1, 1.4, 0.001, 8, 8);
    const MiyuraRigMeshFitInput in3 = prim_input(thin);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in3, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(std::fabs(entries_of(s.ctx.c)[0].radius - 0.004f) < 1e-7f);
}

TEST(short_extent_becomes_sphere) {
    Setup s;
    Mesh m;
    const double c[3] = {0.0, 1.25, 0.0};
    add_sphere(m, static_cast<uint32_t>(s.body.spine), c, 0.05, 200);  // 轴向范围 0.1 <= 2r
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    MiyuraRigMeshFitOptions o = defopt();
    o.radius_quantile = 1.0f;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(s.ctx.c);
    CHECK(en.size() == 1 && en[0].shape == MIYURA_RIG_SHAPE_SPHERE && std::fabs(en[0].radius - 0.05f) < 2e-3f);
    CHECK(s.ctx.c->model.prims.size() == 1 && s.ctx.c->model.prims[0].shape == MIYURA_RIG_SHAPE_SPHERE &&
          s.ctx.c->model.prims[0].bone_b == kNoBone);
    double p[3];
    to_world(s.body.syn, en[0].bone, en[0].point_a, p);
    CHECK(std::fabs(p[1] - 1.25) < 2e-3);
}

// ------------------------------------------------------------------ 1b. 骨尾不可信的骨架
TEST(unreliable_tails_use_child_heads) {
    // 10 根竖直相连的骨，骨尾却都朝 +x（FBX 导入常见）：拟合轴应取“头 -> 子骨头”，半径约等于圆柱半径
    rs::Ctx ctx;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    rs::Synth syn;
    int p = -1;
    for (int k = 0; k < 10; ++k) {
        const std::string nm = "seg" + std::to_string(k);
        const double y = 0.2 * k;
        p = syn.add(nm.c_str(), p, 0, y, 0, 0.1, y, 0, k == 0 ? MIYURA_RIG_BONE_HAS_ANIMATION : 0u);
    }
    ctx.skeleton(syn);
    CHECK(ctx.c->model.skel.tails_repaired == 1);
    // 修正后：骨 4 的尾 = 骨 5 的头；末端骨沿父骨方向延伸原骨长
    const Bone& b4 = ctx.c->model.skel.bones[4];
    CHECK(std::fabs(b4.tail[0]) < 1e-6f && std::fabs(b4.tail[1] - 1.0f) < 1e-6f && std::fabs(b4.length - 0.2) < 1e-6);
    const Bone& b9 = ctx.c->model.skel.bones[9];
    CHECK(std::fabs(b9.tail[0]) < 1e-6f && std::fabs(b9.tail[1] - 2.0f) < 1e-5f);  // 末端骨沿父段方向延伸父段长（0.2）
    ctx.candidates({});
    ctx.discover_group();
    Mesh m;
    add_cylinder(m, 4u, 0.0, 0.0, 0.8, 1.0, 0.05, 12, 16);
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(ctx.c);
    CHECK(en.size() == 1 && en[0].status == MIYURA_RIG_MESHFIT_ST_FITTED && std::fabs(en[0].radius - 0.05f) < 0.01f);
    // 骨尾可信的骨架不改动
    rs::Ctx c2;
    c2.conv_identity();
    rs::Synth s2;
    int q = -1;
    for (int k = 0; k < 10; ++k) q = s2.add(("ok" + std::to_string(k)).c_str(), q, 0, 0.2 * k, 0, 0, 0.2 * k + 0.15, 0);
    c2.skeleton(s2);
    CHECK(c2.c->model.skel.tails_repaired == 0 && std::fabs(c2.c->model.skel.bones[3].tail[1] - 0.75f) < 1e-6f);
}

// ------------------------------------------------------------------ 2. 顶点顺序确定性与输入等价
TEST(order_independent_bitwise) {
    Setup s1, s2, s3;
    const Body& B = s1.body;
    Mesh m = body_mesh(B);
    // CSR：每顶点主骨 0.6 + 父骨 0.4；每 7 个顶点一个 0.5/0.5 平局（主骨 vs 父骨，应取下标小者）
    auto build_csr = [&](const std::vector<size_t>& order, FitIO& io) {
        io.off.assign(1, 0);
        for (size_t k : order) {
            const uint32_t b = m.bone[k];
            const int32_t par = s1.body.syn.bones[b].parent;
            const bool tie = (k % 7) == 0;
            io.wb.push_back(b);
            io.w.push_back(tie ? 0.5f : 0.6f);
            if (par >= 0) {
                io.wb.push_back(static_cast<uint32_t>(par));
                io.w.push_back(tie ? 0.5f : 0.4f);
            }
            io.off.push_back(static_cast<uint32_t>(io.wb.size()));
        }
    };
    auto run = [&](Setup& s, const std::vector<size_t>& order, bool csr) {
        Mesh mm;
        for (size_t k : order) mm.add(m.pos[3 * k], m.pos[3 * k + 1], m.pos[3 * k + 2], m.bone[k]);
        FitIO io;
        MiyuraRigError e = new_err();
        if (csr) {
            build_csr(order, io);
            io.in.struct_size = sizeof io.in;
            io.in.vertex_count = static_cast<uint32_t>(mm.size());
            io.in.positions = mm.pos.data();
            io.in.weight_offsets = io.off.data();
            io.in.weight_bones = io.wb.data();
            io.in.weights = io.w.data();
            CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &io.in, nullptr, &e) == MIYURA_RIG_OK);
        } else {
            const MiyuraRigMeshFitInput in = prim_input(mm);
            CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
        }
    };
    std::vector<size_t> id(m.size());
    for (size_t i = 0; i < id.size(); ++i) id[i] = i;
    std::vector<size_t> sh = id, sh2 = id;
    shuffle_idx(sh, 12345);
    shuffle_idx(sh2, 987);

    run(s1, id, false);
    run(s2, sh, false);
    run(s3, sh2, false);
    CHECK(!entries_of(s1.ctx.c).empty());
    CHECK(same_entries(entries_of(s1.ctx.c), entries_of(s2.ctx.c)));
    CHECK(same_entries(entries_of(s1.ctx.c), entries_of(s3.ctx.c)));
    CHECK(same_prims(s1.ctx.c->model.prims, s2.ctx.c->model.prims));
    CHECK(same_prims(s1.ctx.c->model.prims, s3.ctx.c->model.prims));

    // CSR（含平局）：原序与打乱序逐位一致
    Setup c1, c2;
    run(c1, id, true);
    run(c2, sh, true);
    CHECK(!c1.ctx.c->model.prims.empty());
    CHECK(same_entries(entries_of(c1.ctx.c), entries_of(c2.ctx.c)));
    CHECK(same_prims(c1.ctx.c->model.prims, c2.ctx.c->model.prims));

    // 平局取下标小者：k%7==0 的顶点主骨若是子骨，归到父骨（下标更小）；用 spine 顶点（k%7==0）验证 hips 多收了顶点
    const auto ent_prim = entries_of(s1.ctx.c);
    const auto ent_csr = entries_of(c1.ctx.c);
    const MiyuraRigMeshFitEntry* hp = find_entry(ent_prim, static_cast<uint32_t>(B.hips));
    const MiyuraRigMeshFitEntry* hc = find_entry(ent_csr, static_cast<uint32_t>(B.hips));
    CHECK(hp && hc && hc->vertex_count > hp->vertex_count);
}

// ------------------------------------------------------------------ 3. 排除规则
TEST(exclusion_rules) {
    Setup s;
    const Body& B = s.body;
    const Mesh m = body_mesh(B);
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(s.ctx.c);
    const MiyuraRigMeshFitInfo inf = info_of(s.ctx.c);

    auto st_of = [&](int bone) -> int { const auto* p = find_entry(en, static_cast<uint32_t>(bone)); return p ? static_cast<int>(p->status) : -1; };
    CHECK(st_of(B.hips) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_FITTED));
    CHECK(st_of(B.spine) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_FITTED));
    CHECK(st_of(B.head) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_FITTED));
    CHECK(st_of(B.finger) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_SKIPPED_SHORT));
    CHECK(st_of(B.eye) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_SKIPPED_SHORT));
    CHECK(st_of(B.hand) == static_cast<int>(MIYURA_RIG_MESHFIT_ST_SKIPPED_FEW));
    // 头发骨及其子孙无条目（顶点被丢弃）
    CHECK(st_of(B.hair_root) == -1 && st_of(B.hair_tip) == -1);
    CHECK(inf.dropped_excluded == 4u * 8u + 4u * 8u);
    CHECK(inf.fitted_count == 3 && inf.skipped_short == 2 && inf.skipped_few == 1 && inf.skipped_existing == 0);
    CHECK(s.ctx.c->model.prims.size() == 3);

    // 选项：包含物理骨 / 保留短骨 / 提高顶点门槛
    MiyuraRigMeshFitOptions o = defopt();
    o.flags = MIYURA_RIG_MESHFIT_INCLUDE_PHYSICS_BONES | MIYURA_RIG_MESHFIT_KEEP_SHORT_BONES;
    o.min_vertices = 5;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_OK);
    const auto en2 = entries_of(s.ctx.c);
    const MiyuraRigMeshFitInfo i2 = info_of(s.ctx.c);
    CHECK(i2.dropped_excluded == 0);
    for (int b : {B.hair_root, B.hair_tip, B.finger, B.eye, B.hand}) {
        const auto* p = find_entry(en2, static_cast<uint32_t>(b));
        CHECK(p && p->status == MIYURA_RIG_MESHFIT_ST_FITTED);
    }
    CHECK(s.ctx.c->model.prims.size() == 8);  // 旧的 3 个已被替换

    // 没有候选骨与链时同样规则不排除（无链骨 = 没有物理骨可排）：另起一个只有链作种子的上下文，hair_mid 属于链
    {
        Setup t;
        Mesh mm;
        add_cylinder(mm, static_cast<uint32_t>(t.body.hair_mid), 0.13, 0.0, 1.4, 1.5, 0.01, 4, 8);
        const MiyuraRigMeshFitInput in4 = prim_input(mm);
        CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &in4, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(info_of(t.ctx.c).dropped_excluded == 32 && t.ctx.c->model.prims.empty());
    }

    // 被跳过的链不入排除集：把头发链排除（SKIP_USER）后，它的骨按身体骨拟合
    {
        Setup t;
        CHECK(miyura_rig_set_chain_preset(t.ctx.c, 0, -1) == MIYURA_RIG_OK);
        CHECK(miyura_rig_group_chains(t.ctx.c) == MIYURA_RIG_OK);
        const Mesh mm = body_mesh(t.body);
        const MiyuraRigMeshFitInput in5 = prim_input(mm);
        CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &in5, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(info_of(t.ctx.c).dropped_excluded == 0);
        const auto en5 = entries_of(t.ctx.c);
        const auto* p = find_entry(en5, static_cast<uint32_t>(t.body.hair_root));
        CHECK(p && p->status == MIYURA_RIG_MESHFIT_ST_FITTED);
    }

    // 低权重与无骨顶点
    {
        Setup t;
        Mesh mm = body_mesh(t.body);
        mm.bone[0] = MIYURA_RIG_BONE_NONE;  // 无骨
        FitIO io;
        io.off.assign(1, 0);
        for (size_t k = 0; k < mm.size(); ++k) {
            io.wb.push_back(mm.bone[k]);
            io.w.push_back(k % 2 == 0 ? 0.2f : 1.0f);  // 偶数顶点权重 < 0.35
            io.off.push_back(static_cast<uint32_t>(io.wb.size()));
        }
        io.in.struct_size = sizeof io.in;
        io.in.vertex_count = static_cast<uint32_t>(mm.size());
        io.in.positions = mm.pos.data();
        io.in.weight_offsets = io.off.data();
        io.in.weight_bones = io.wb.data();
        io.in.weights = io.w.data();
        CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &io.in, nullptr, &e) == MIYURA_RIG_OK);
        const MiyuraRigMeshFitInfo ii = info_of(t.ctx.c);
        CHECK(ii.dropped_no_bone == 1);
        CHECK(ii.dropped_low_weight == (mm.size() + 1) / 2 - 1u);  // 偶数下标共 (n+1)/2 个，其中下标 0 先成为无骨顶点
        CHECK(ii.used_vertex_count + ii.dropped_no_bone + ii.dropped_low_weight + ii.dropped_excluded == mm.size());
    }
}

// ------------------------------------------------------------------ 4. 按骨去重与幂等
TEST(dedupe_by_bone_and_idempotent) {
    Setup s;
    const Body& B = s.body;
    // 手填：spine 单骨胶囊；hips-head 之间的跨骨胶囊 hips 作 bone_a、head 作 bone_b
    MiyuraRigColliderPrim cp[2]{};
    cp[0].shape = MIYURA_RIG_SHAPE_CAPSULE;
    cp[0].bone_a = cp[0].bone_b = static_cast<uint32_t>(B.spine);
    cp[0].group = MIYURA_RIG_GROUP_UNSPECIFIED;
    cp[0].radius = 0.05;
    cp[0].point_a[0] = 0.0;
    cp[0].point_b[0] = 0.2;
    cp[1] = cp[0];
    cp[1].bone_a = static_cast<uint32_t>(B.hips);
    cp[1].bone_b = static_cast<uint32_t>(B.head);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_collider_prims(s.ctx.c, cp, 2, &e) == MIYURA_RIG_OK);

    const Mesh m = body_mesh(B);
    const MiyuraRigMeshFitInput in = prim_input(m);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    auto en = entries_of(s.ctx.c);
    CHECK(find_entry(en, static_cast<uint32_t>(B.spine))->status == MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING);
    CHECK(find_entry(en, static_cast<uint32_t>(B.hips))->status == MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING);
    CHECK(find_entry(en, static_cast<uint32_t>(B.head))->status == MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING);
    CHECK(info_of(s.ctx.c).skipped_existing == 3 && info_of(s.ctx.c).fitted_count == 0);
    CHECK(s.ctx.c->model.prims.size() == 2);

    // 世界定向碰撞体追加后再拟合：该骨同样跳过
    Setup t;
    MiyuraRigWorldColliderPrim w{};
    w.bone_a = static_cast<uint32_t>(t.body.head);
    w.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    w.shape_hint = MIYURA_RIG_WORLD_COLLIDER_SPHERE;
    w.dimensions[0] = w.dimensions[1] = w.dimensions[2] = 0.2;
    const double I[16] = {1, 0, 0, 0, 0, 1, 0, 1.52, 0, 0, 1, 0, 0, 0, 0, 1};
    std::memcpy(w.world_matrix, I, sizeof I);
    CHECK(miyura_rig_add_world_collider_prims(t.ctx.c, &w, 1, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    en = entries_of(t.ctx.c);
    CHECK(find_entry(en, static_cast<uint32_t>(t.body.head))->status == MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING);
    CHECK(find_entry(en, static_cast<uint32_t>(t.body.spine))->status == MIYURA_RIG_MESHFIT_ST_FITTED);
    CHECK(t.ctx.c->model.prims.size() == 3);  // 世界球 + spine + hips
    uint32_t src = 0;
    CHECK(miyura_rig_get_collider_source(t.ctx.c, 0, &src) == MIYURA_RIG_OK && src == MIYURA_RIG_COLLIDER_SOURCE_USER);
    CHECK(miyura_rig_get_collider_source(t.ctx.c, 1, &src) == MIYURA_RIG_OK && src == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT);

    // 幂等：重复调用不累加，结果逐位一致
    const std::vector<Prim> before = t.ctx.c->model.prims;
    const auto en_before = entries_of(t.ctx.c);
    CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_prims(before, t.ctx.c->model.prims) && same_entries(en_before, entries_of(t.ctx.c)));

    // 之后选择 / 预检 / 构建被作废；拟合成功后再替换碰撞体列表，结果作废
    CHECK(!t.ctx.c->model.sel_valid && !t.ctx.c->model.built_valid);
    CHECK(miyura_rig_set_collider_prims(t.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
    CHECK(info_of(t.ctx.c).valid == 0 && entries_of(t.ctx.c).empty() && t.ctx.c->model.prims.empty());

    // 零顶点：成功，清掉旧的 MESH_FIT 原语
    CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(t.ctx.c->model.prims.size() == 3);
    MiyuraRigMeshFitInput none{};
    none.struct_size = sizeof none;
    CHECK(miyura_rig_fit_mesh_colliders(t.ctx.c, &none, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(t.ctx.c->model.prims.empty() && info_of(t.ctx.c).valid == 1 && info_of(t.ctx.c).fitted_count == 0);
}

// ------------------------------------------------------------------ 5. 参数、状态与原子性
TEST(argument_and_state_errors) {
    MiyuraRigError e = new_err();
    Setup nochain(false);  // 载入骨架但未发现链
    const Mesh m = body_mesh(nochain.body);
    const MiyuraRigMeshFitInput in = prim_input(m);
    CHECK(miyura_rig_fit_mesh_colliders(nochain.ctx.c, &in, nullptr, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    CHECK(miyura_rig_fit_mesh_colliders(nullptr, &in, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);

    Setup s;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    MiyuraRigMeshFitInput bad = in;
    bad.struct_size = 8;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &bad, nullptr, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    bad = in;
    bad.positions = nullptr;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &bad, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    bad = in;
    bad.primary_bone = nullptr;  // 也没有 CSR
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &bad, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);

    // 先成功一次，再让后续失败，确认原有结果保持不变
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    const std::vector<Prim> keep = s.ctx.c->model.prims;
    const auto keep_en = entries_of(s.ctx.c);
    CHECK(!keep.empty());

    auto expect_bad = [&](MiyuraRigMeshFitOptions o) {
        CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
        CHECK(same_prims(keep, s.ctx.c->model.prims) && same_entries(keep_en, entries_of(s.ctx.c)));
    };
    MiyuraRigMeshFitOptions o = defopt();
    o.flags = 8;  // 1.5 起 4 = TAPERED_LIMBS 合法
    expect_bad(o);
    o = defopt();
    o.min_vertices = 0;
    expect_bad(o);
    o = defopt();
    o.radius_quantile = 0.0f;
    expect_bad(o);
    o = defopt();
    o.radius_quantile = 1.5f;
    expect_bad(o);
    o = defopt();
    o.end_quantile = 0.3f;
    expect_bad(o);
    o = defopt();
    o.min_weight = -0.1f;
    expect_bad(o);
    o = defopt();
    o.min_bone_length = NAN;
    expect_bad(o);
    o = defopt();
    o.radius_margin = -1.0f;
    expect_bad(o);
    o = defopt();
    o.group = 16;
    expect_bad(o);
    o = defopt();
    o.reserved0 = 1;
    expect_bad(o);
    o = defopt();
    o.struct_size = 4;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);

    // CSR 偏移非单调
    std::vector<uint32_t> off = {0, 2, 1, 3}, wb = {0, 1, 2};
    std::vector<float> w = {1.0f, 1.0f, 1.0f};
    const double pos[9] = {0, 1, 0, 0, 1, 0, 0, 1, 0};
    MiyuraRigMeshFitInput csr{};
    csr.struct_size = sizeof csr;
    csr.vertex_count = 3;
    csr.positions = pos;
    csr.weight_offsets = off.data();
    csr.weight_bones = wb.data();
    csr.weights = w.data();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &csr, nullptr, &e) == MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK(same_prims(keep, s.ctx.c->model.prims));

    // 非有限位置：顶点被丢弃而不是报错
    Mesh nan_mesh = m;
    nan_mesh.pos[0] = NAN;
    nan_mesh.pos[4] = INFINITY;
    const MiyuraRigMeshFitInput in_nan = prim_input(nan_mesh);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in_nan, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(info_of(s.ctx.c).dropped_no_bone == 2);
    for (const Prim& p : s.ctx.c->model.prims) CHECK(std::isfinite(p.radius) && std::isfinite(p.a[0]) && std::isfinite(p.b[2]));

    // 默认选项函数
    MiyuraRigMeshFitOptions d{};
    CHECK(miyura_rig_mesh_fit_options_default(nullptr) == MIYURA_RIG_ERR_NULL_POINTER);
    CHECK(miyura_rig_mesh_fit_options_default(&d) == MIYURA_RIG_OK);
    CHECK(d.struct_size == sizeof d && d.min_vertices == 12 && d.radius_quantile == 0.75f && d.group == MIYURA_RIG_GROUP_UNSPECIFIED);
}

// ------------------------------------------------------------------ 6. 头发不穿入头部
namespace {

struct HairScene {
    rs::Ctx ctx;
    rs::Synth syn;
    int head = 0;
    std::vector<int> roots;
    HairScene() {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const int hips = syn.add("hips", -1, 0.0, 0.9, 0.0, 0.0, 1.1, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("spine", hips, 0.0, 1.1, 0.0, 0.0, 1.4, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("head", spine, 0.0, 1.4, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        for (int c = 0; c < 4; ++c) {
            const double a = kPi * 0.5 * static_cast<double>(c);
            const double dn[3] = {0.0, -1.0, 0.0};
            double h[3] = {0.13 * std::cos(a), 1.58, 0.13 * std::sin(a)};
            int p = head;
            for (int k = 0; k < 3; ++k) {
                const std::string nm = "hair_" + std::to_string(c) + "_" + std::to_string(k + 1);
                p = syn.add_dir(nm.c_str(), p, h, dn, 0.08);
                if (k == 0) roots.push_back(p);
                h[1] -= 0.08;
            }
        }
        ctx.skeleton(syn);
        // 本场景测碰撞而非铰链：长发预设恢复宽铰链（±90°），使对照组的头发能弯进头部（后默认收窄为 ±0.2）
        {
            MiyuraRigCounts pc{};
            pc.struct_size = sizeof pc;
            CHECK(miyura_rig_query_counts(ctx.c, &pc) == MIYURA_RIG_OK);
            MiyuraRigError e = new_err();
            for (uint32_t i = 0; i < pc.preset_count; ++i) {
                const float lo = -1.5708f, hi = 1.5708f;
                for (const char* nm : {"hinge_min[0]", "hinge_min[1]"})
                    CHECK(miyura_rig_set_preset_param(ctx.c, i, nm, std::strlen(nm), &lo, 1, &e) == MIYURA_RIG_OK);
                for (const char* nm : {"hinge_max[0]", "hinge_max[1]"})
                    CHECK(miyura_rig_set_preset_param(ctx.c, i, nm, std::strlen(nm), &hi, 1, &e) == MIYURA_RIG_OK);
            }
        }
        std::vector<uint32_t> cand;
        for (int r : roots) cand.push_back(static_cast<uint32_t>(r));
        ctx.candidates(cand);
        ctx.discover_group();
    }
    Mesh head_mesh() const {
        Mesh m;
        const double hc[3] = {0.0, 1.52, 0.0};
        add_sphere(m, static_cast<uint32_t>(head), hc, 0.10, 500);
        return m;
    }
    void finish() {
        MiyuraRigError e = new_err();
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        MiyuraRigBuildOptions bo{};
        bo.struct_size = sizeof bo;
        bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
        CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    }
};

struct HairRun {
    std::vector<float> q;                 // 全部输出旋转
    std::vector<float> nodes;             // 全部帧的节点位置
    double min_clear = 1e9;               // 节点（k >= 1）到头部中心线的距离 - 拟合半径 的最小值
    double min_center = 1e9;              // 节点到真实球心的最小距离
    size_t allocs = 0;
};

// 头部沿 x 来回快速平移 + 强风把 +x 侧的头发往头里吹；120 帧
HairRun run_hair(HairScene& hs, const float cap_a[3], const float cap_b[3], double r, float wind = -0.1f, double amp = 0.05) {
    HairRun out;
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    cfg.time_policy = MIYURA_RIG_TIME_POLICY_MANUAL_ONLY;
    MiyuraRigSession* sess = nullptr;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_create(hs.ctx.c, &cfg, &sess, &e) == MIYURA_RIG_OK && sess);
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(sess, &si) == MIYURA_RIG_OK);
    std::vector<float> q(static_cast<size_t>(si.output_bone_count) * 4);
    const uint32_t N = 120;
    const double hc[3] = {0.0, 1.52, 0.0};
    std::vector<std::vector<double>> mats(N);
    for (uint32_t f = 0; f < N; ++f) {
        mats[f] = hs.syn.mats;
        const double sway = amp * std::sin(0.25 * static_cast<double>(f));
        for (size_t b = 0; b < hs.syn.bones.size(); ++b) mats[f][b * 16 + 3] += sway;  // 整个骨架平移，头发被带动
    }
    for (uint32_t f = 0; f < N; ++f) {
        MiyuraRigFrameInfo fi{};
        fi.struct_size = sizeof fi;
        fi.frame_index = f;
        fi.dt_seconds = 1.0f / 60.0f;
        fi.time_scale = 1.0f;
        fi.global_wind[0] = wind * static_cast<float>(std::min(1.0, static_cast<double>(f) / 40.0));  // 往 -x 吹：+x 侧头发被吹进头里
        fi.blend_weight = 1.0f;
        {
            AllocScope scope;
            CHECK(miyura_rig_session_step_online(sess, mats[f].data(), nullptr, &fi, q.data(), nullptr, nullptr, &e) == MIYURA_RIG_OK);
            out.allocs += scope.count();
        }
        out.q.insert(out.q.end(), q.begin(), q.end());
        // 当帧碰撞胶囊端点（头骨矩阵 * 局部点）与节点距离
        double A[3] = {0, 0, 0}, Bp[3] = {0, 0, 0};
        const float* hm = &sess->core_bone_mats[static_cast<size_t>(hs.head) * 16];
        for (int rr = 0; rr < 3; ++rr) {
            A[rr] = static_cast<double>(hm[4 * rr]) * cap_a[0] + static_cast<double>(hm[4 * rr + 1]) * cap_a[1] +
                    static_cast<double>(hm[4 * rr + 2]) * cap_a[2] + static_cast<double>(hm[4 * rr + 3]);
            Bp[rr] = static_cast<double>(hm[4 * rr]) * cap_b[0] + static_cast<double>(hm[4 * rr + 1]) * cap_b[1] +
                     static_cast<double>(hm[4 * rr + 2]) * cap_b[2] + static_cast<double>(hm[4 * rr + 3]);
        }
        const double sway = amp * std::sin(0.25 * static_cast<double>(f));
        for (uint32_t mi = 0; mi < sess->layouts.size(); ++mi) {
            const auto& L = sess->layouts[mi];
            for (uint32_t k = 1; k < L.node_count; ++k) {
                const MiyuraVec3& p = sess->core_out_pos[L.first_flat_node + k];
                out.nodes.push_back(p.x);
                out.nodes.push_back(p.y);
                out.nodes.push_back(p.z);
                const double pp[3] = {p.x, p.y, p.z};
                out.min_clear = std::min(out.min_clear, seg_dist(pp, A, Bp) - r);
                const double dc[3] = {pp[0] - (hc[0] + sway), pp[1] - hc[1], pp[2] - hc[2]};
                out.min_center = std::min(out.min_center, std::sqrt(dc[0] * dc[0] + dc[1] * dc[1] + dc[2] * dc[2]));
            }
        }
    }
    miyura_rig_session_destroy(sess);
    return out;
}

}  // namespace

TEST(fitted_collider_shrinks_to_clear_rest_nodes) {
    // 头部网格比头皮大（含头发底座）：拟合球把头发第 1 节点包在里面。
    // 按链局部消解：禁止改写全局 Prim::radius（保持 == fit_radius），通过先退 collision_margin、
    // 再缩节点半径至 kFloor、最后写入该链 SelEntry::radius_override（>= 0.65 * fit_radius）使预检归 0，且重复选择幂等。
    HairScene s;
    Mesh m;
    const double hc[3] = {0.0, 1.52, 0.0};
    add_sphere(m, static_cast<uint32_t>(s.head), hc, 0.14, 500);
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    MiyuraRigMeshFitOptions o = defopt();
    o.radius_quantile = 1.0f;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(s.ctx.c);
    CHECK(en.size() == 1 && en[0].status == MIYURA_RIG_MESHFIT_ST_FITTED);
    const float r0 = en[0].radius;
    s.finish();
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(s.ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.preflight_overlap_count == 0);
    // 全局共享 Prim::radius 与拟合条目均保持原始 fit_radius 不变
    CHECK(s.ctx.c->model.prims[0].radius == r0);
    CHECK(entries_of(s.ctx.c)[0].radius == r0);
    // 构建后模型里该链实际半径为局部缩容结果（位于 [0.65 * r0, r0)）
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(s.ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count > 0);
    const float r1 = md->chains[0].primary_colliders[0].radius;
    CHECK(r1 < r0 - 0.005f && r1 >= 0.65f * r0 - 1e-6f);
    // 重跑 select_colliders + preflight + build_model 逐位幂等
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(s.ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(s.ctx.c, 0, &e) == MIYURA_RIG_OK);
    CHECK(s.ctx.c->model.prims[0].radius == r0);
    CHECK(s.ctx.c->model.sel[0].entries[0].radius_override == r1);
}

TEST(hair_does_not_enter_fitted_head) {
    // 对照：没有任何碰撞体时头发会穿入头部（证明场景有意义）
    HairScene control;
    {
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_collider_prims(control.ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
        control.finish();
    }
    // 拟合
    HairScene fit;
    const Mesh m = fit.head_mesh();
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(fit.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(fit.ctx.c);
    CHECK(en.size() == 1 && en[0].status == MIYURA_RIG_MESHFIT_ST_FITTED && en[0].bone == static_cast<uint32_t>(fit.head));
    fit.finish();
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(fit.ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.collider_count == 1 && mc.preflight_overlap_count == 0 && mc.built_chain_count == 4);

    const double r = static_cast<double>(en[0].radius);
    const HairRun rc = run_hair(control, en[0].point_a, en[0].point_b, r);
    const HairRun rf = run_hair(fit, en[0].point_a, en[0].point_b, r);
    std::printf("    hair: control min_clear=%.4f min_center=%.4f | fit min_clear=%.4f min_center=%.4f | r=%.4f\n", rc.min_clear,
                rc.min_center, rf.min_clear, rf.min_center, r);
    CHECK(rc.min_clear < -0.015);                // 对照穿入明显（C3+max_hw=0.22 下实测约 -0.0188 m）
    CHECK(rf.min_clear >= -0.005);               // 拟合后节点中心不低于 半径 - 容差
    CHECK(rf.min_center >= r - 0.02);            // 到真实球心的距离不小于拟合半径减容差
    CHECK(rf.allocs == 0);                       // 帧循环零分配（MANUAL_ONLY）

    // 与手工把同样胶囊作为手填碰撞体逐位一致
    HairScene manual;
    MiyuraRigColliderPrim cp{};
    cp.shape = en[0].shape;
    cp.bone_a = cp.bone_b = en[0].bone;
    cp.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    cp.source = MIYURA_RIG_COLLIDER_SOURCE_USER;
    cp.radius = static_cast<double>(en[0].radius);
    for (int k = 0; k < 3; ++k) {
        cp.point_a[k] = static_cast<double>(en[0].point_a[k]);
        cp.point_b[k] = static_cast<double>(en[0].point_b[k]);
    }
    CHECK(miyura_rig_set_collider_prims(manual.ctx.c, &cp, 1, &e) == MIYURA_RIG_OK);
    manual.finish();
    const HairRun rm = run_hair(manual, en[0].point_a, en[0].point_b, r);
    CHECK(rm.q.size() == rf.q.size() && std::memcmp(rm.q.data(), rf.q.data(), rm.q.size() * sizeof(float)) == 0);
    CHECK(rm.nodes.size() == rf.nodes.size() && std::memcmp(rm.nodes.data(), rf.nodes.data(), rm.nodes.size() * sizeof(float)) == 0);
}

// ------------------------------------------------------------------ [T3] 白名单、蒙皮复用、次级链节点半径
namespace {
// 手工构造骨分类：身体主骨 / 次要骨（并入宿主）/ 次级（头发）
void set_whitelist(Setup& s) {
    const Body& B = s.body;
    BoneClassification& bc = s.ctx.c->model.bone_class;
    const size_t nb = s.ctx.c->model.skel.bones.size();
    bc.valid = true;
    bc.cls.assign(nb, BONE_CLASS_NONPHYSICAL);
    bc.body_host.assign(nb, -1);
    for (int b : {B.hips, B.spine, B.head, B.hand}) bc.cls[static_cast<size_t>(b)] = BONE_CLASS_BODY_MAJOR;
    bc.cls[static_cast<size_t>(B.finger)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(B.finger)] = B.hand;
    bc.cls[static_cast<size_t>(B.eye)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(B.eye)] = B.head;
    for (int b : {B.hair_root, B.hair_mid, B.hair_tip}) bc.cls[static_cast<size_t>(b)] = BONE_CLASS_SECONDARY;
}
}  // namespace

TEST(whitelist_merges_minor_bones_into_host) {
    Setup s;
    const Body& B = s.body;
    set_whitelist(s);
    const Mesh m = body_mesh(B);
    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    MiyuraRigMeshFitOptions o = defopt();
    o.flags = MIYURA_RIG_MESHFIT_INCLUDE_PHYSICS_BONES;  // 白名单模式下排除集不再起作用：头发仍被丢弃
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(s.ctx.c);
    const MiyuraRigMeshFitInfo inf = info_of(s.ctx.c);
    auto st_of = [&](int bone) -> int { const auto* p = find_entry(en, static_cast<uint32_t>(bone)); return p ? static_cast<int>(p->status) : -1; };
    CHECK(st_of(B.hair_root) == -1 && st_of(B.hair_tip) == -1);  // 次级骨顶点丢弃
    CHECK(inf.dropped_excluded == 4u * 8u + 4u * 8u);
    CHECK(st_of(B.finger) == -1 && st_of(B.eye) == -1);          // 次要骨无自己的条目
    const auto* hand = find_entry(en, static_cast<uint32_t>(B.hand));
    CHECK(hand && hand->vertex_count == 8u + 32u && hand->status == MIYURA_RIG_MESHFIT_ST_FITTED);  // 手指顶点并入手
    const auto* head = find_entry(en, static_cast<uint32_t>(B.head));
    CHECK(head && head->vertex_count == 400u + 20u);                                                  // 眼并入头
    CHECK(inf.fitted_count == 4 && s.ctx.c->model.prims.size() == 4);
    // 宿主无效（-1）的次要骨顶点丢弃
    s.ctx.c->model.bone_class.body_host[static_cast<size_t>(B.eye)] = -1;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, &o, &e) == MIYURA_RIG_OK);
    CHECK(find_entry(entries_of(s.ctx.c), static_cast<uint32_t>(B.head))->vertex_count == 400u);
    // 分类无效时回退排除集行为
    s.ctx.c->model.bone_class.valid = false;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(info_of(s.ctx.c).dropped_excluded == 4u * 8u + 4u * 8u && info_of(s.ctx.c).fitted_count == 3);
}

TEST(fit_with_null_input_reuses_stored_skin) {
    MiyuraRigError e = new_err();
    Setup ref;
    const Mesh m = body_mesh(ref.body);
    const MiyuraRigMeshFitInput in = prim_input(m);
    // 对照组同样先 set_skin（使分类生效），再显式传入同一输入
    CHECK(miyura_rig_set_skin(ref.ctx.c, &in, &e) == MIYURA_RIG_OK);
    ref.ctx.candidates({static_cast<uint32_t>(ref.body.hair_root)});
    ref.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(ref.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);

    Setup s(false);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);  // 无蒙皮
    CHECK(miyura_rig_set_skin(s.ctx.c, &in, &e) == MIYURA_RIG_OK);
    s.ctx.candidates({static_cast<uint32_t>(s.body.hair_root)});  // set_skin 使链作废：重新发现
    s.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(ref.ctx.c), entries_of(s.ctx.c)));
    CHECK(same_prims(ref.ctx.c->model.prims, s.ctx.c->model.prims));
    CHECK(miyura_rig_set_skin(s.ctx.c, nullptr, &e) == MIYURA_RIG_OK);
    s.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_ERR_NULL_POINTER);
}

TEST(fbx_chain_node_radius_from_skin_section) {
    Setup s;
    const Body& B = s.body;
    CHECK(s.ctx.chain_count() == 1);
    // 固定为非长发预设，本测试继续覆盖 [T3] 默认路径 q50 / [8, 22] mm（long_hair 的 H1 q75 / 28 mm 见 q0507_h1_*）
    CHECK(miyura_rig_set_chain_preset(s.ctx.c, 0, s.ctx.c->presets.find("short_hair")) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(s.ctx.c) == MIYURA_RIG_OK);
    const ChainTopo& c0 = s.ctx.c->model.chains[0];
    CHECK(c0.skip_reason == 0 && c0.node_radius.empty());
    CHECK(c0.bones.size() == 1 && c0.bones[0] == static_cast<uint32_t>(B.hair_root) && c0.node_count == 2);
    auto fit_r = [&](double R) {
        Mesh m;
        add_cylinder(m, static_cast<uint32_t>(B.spine), 0.0, 0.0, 1.08, 1.42, 0.10, 12, 16);
        add_cylinder(m, static_cast<uint32_t>(B.hair_root), 0.13, 0.0, 1.49, 1.56, R, 4, 8);  // 截面半径 R
        const MiyuraRigMeshFitInput in = prim_input(m);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
        const ChainTopo& c = s.ctx.c->model.chains[0];
        CHECK(c.node_radius.size() == 2 && c.node_radius[0] == c.node_radius[1]);  // 尾端节点取末骨的值
        return c.node_radius.empty() ? -1.0f : c.node_radius[0];
    };
    CHECK(std::fabs(fit_r(0.012) - 0.012f) < 1e-4f);  // 中位数 = 截面半径
    CHECK(std::fabs(fit_r(0.050) - 0.022f) < 1e-7f);  // 上限 2.2 cm
    CHECK(std::fabs(fit_r(0.002) - 0.008f) < 1e-7f);  // 下限 0.8 cm
    MiyuraRigError e = new_err();
    // 构建后节点碰撞半径取该值
    s.ctx.c->model.chains[0].node_radius.assign(2, 0.0125f);
    s.ctx.c->model.chains[0].node_radius_raw = s.ctx.c->model.chains[0].node_radius;
    s.ctx.c->model.chains[0].node_radius_raw = s.ctx.c->model.chains[0].node_radius;
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(s.ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(s.ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(s.ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(s.ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count == 1);
    const float margin = s.ctx.c->presets.presets[static_cast<size_t>(s.ctx.c->model.chains[0].preset_index)].collision_margin;
    if (md && md->chain_count == 1) CHECK(std::fabs(md->chains[0].nodes[0].collision_radius - (0.0125f + margin)) < 1e-6f);
}

// 人形白名单中因多子骨均值而短于 min_bone_length 的身体主骨（如 FBX Hips），若顶点数与点云跨度达标则按体型向上轴回退拟合
TEST(short_body_major_hips_falls_back_to_vertex_cloud) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    // 构造人形骨架：Hips 骨长仅 0.024 m（< 0.05 m 默认 min_bone_length），带完整腿/脊柱/头使其被分类为人形 BODY_MAJOR
    const int hips = syn.add("Hips", -1, 0.0, 0.90, 0.0, 0.0, 0.924, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int spine = syn.add("Spine", hips, 0.0, 0.96, 0.0, 0.0, 1.25, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("Head", spine, 0.0, 1.45, 0.0, 0.0, 1.65, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int thigh_l = syn.add("Thigh_L", hips, 0.09, 0.88, 0.0, 0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int calf_l = syn.add("Calf_L", thigh_l, 0.09, 0.48, 0.0, 0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int foot_l = syn.add("Foot_L", calf_l, 0.09, 0.08, 0.0, 0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int thigh_r = syn.add("Thigh_R", hips, -0.09, 0.88, 0.0, -0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int calf_r = syn.add("Calf_R", thigh_r, -0.09, 0.48, 0.0, -0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int foot_r = syn.add("Foot_R", calf_r, -0.09, 0.08, 0.0, -0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int arm_l = syn.add("UpperArm_L", spine, 0.16, 1.35, 0.0, 0.42, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hand_l = syn.add("Hand_L", arm_l, 0.42, 1.35, 0.0, 0.62, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int arm_r = syn.add("UpperArm_R", spine, -0.16, 1.35, 0.0, -0.42, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hand_r = syn.add("Hand_R", arm_r, -0.42, 1.35, 0.0, -0.62, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int finger_r = syn.add("Finger_R", hand_r, -0.62, 1.35, 0.0, -0.65, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const double dn[3] = {0.0, -1.0, 0.0};
    double hh[3] = {0.0, 1.56, -0.11};
    int hp = head;
    for (int k = 0; k < 4; ++k) {
        hp = syn.add_dir(("BackHair_" + std::to_string(k)).c_str(), hp, hh, dn, 0.08);
        hh[1] -= 0.08;
    }
    ctx.skeleton(syn);

    Mesh m;
    add_cylinder(m, static_cast<uint32_t>(hips), 0.0, 0.0, 0.78, 0.98, 0.11, 10, 16);
    add_cylinder(m, static_cast<uint32_t>(spine), 0.0, 0.0, 0.98, 1.40, 0.10, 10, 16);
    const double hc[3] = {0.0, 1.55, 0.0};
    add_sphere(m, static_cast<uint32_t>(head), hc, 0.10, 200);
    add_cylinder(m, static_cast<uint32_t>(thigh_l), 0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(calf_l), 0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(foot_l), 0.09, 0.05, 0.00, 0.08, 0.04, 4, 8);
    add_cylinder(m, static_cast<uint32_t>(thigh_r), -0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(calf_r), -0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(foot_r), -0.09, 0.05, 0.00, 0.08, 0.04, 4, 8);
    add_cylinder(m, static_cast<uint32_t>(arm_l), 0.29, 0.0, 1.31, 1.39, 0.04, 6, 12);
    add_cylinder(m, static_cast<uint32_t>(hand_l), 0.52, 0.0, 1.32, 1.38, 0.035, 6, 12);
    add_cylinder(m, static_cast<uint32_t>(arm_r), -0.29, 0.0, 1.31, 1.39, 0.04, 6, 12);
    add_cylinder(m, static_cast<uint32_t>(hand_r), -0.52, 0.0, 1.32, 1.38, 0.035, 6, 12);
    add_cylinder(m, static_cast<uint32_t>(finger_r), -0.635, 0.0, 1.34, 1.36, 0.01, 4, 8);

    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(ctx.c, &in, &e) == MIYURA_RIG_OK);
    ctx.accept_suggestions();
    ctx.discover_group();
    CHECK(ctx.c->model.bone_class.valid && ctx.c->model.bone_class.cls[static_cast<size_t>(hips)] == BONE_CLASS_BODY_MAJOR);
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto ents = entries_of(ctx.c);
    const MiyuraRigMeshFitEntry* he = find_entry(ents, static_cast<uint32_t>(hips));
    CHECK(he != nullptr && he->status == MIYURA_RIG_MESHFIT_ST_FITTED);
    CHECK(he != nullptr && he->radius >= 0.09f && he->radius <= 0.12f);
}

// ------------------------------------------------------------------ mesh_ids：B2g 网格级过滤 + 留存比例守卫
namespace {

struct IdMesh {
    Mesh m;
    std::vector<uint32_t> id;
    void add_mesh(const Mesh& x, uint32_t mid) {
        m.pos.insert(m.pos.end(), x.pos.begin(), x.pos.end());
        m.bone.insert(m.bone.end(), x.bone.begin(), x.bone.end());
        id.insert(id.end(), x.size(), mid);
    }
};

struct FitOut {
    std::vector<MiyuraRigMeshFitEntry> en;
    MiyuraRigMeshFitInfo info{};
    std::vector<Prim> prims;
};

// ids = nullptr：不传；ssize：struct_size（48 = 旧调用方）
FitOut run_fit(Setup& s, const IdMesh& im, const std::vector<uint32_t>* ids, uint32_t ssize = sizeof(MiyuraRigMeshFitInput)) {
    MiyuraRigMeshFitInput in = prim_input(im.m);
    in.mesh_ids = ids ? ids->data() : nullptr;
    in.struct_size = ssize;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    FitOut o;
    o.en = entries_of(s.ctx.c);
    o.info = info_of(s.ctx.c);
    o.prims = s.ctx.c->model.prims;
    return o;
}

// 头骨：干净头球（mesh 0，n_clean_head 点）；头发网格（mesh 1）= head 蒙皮的外扩点 nh 个 + hair_root 蒙皮点 nr 个
IdMesh head_hair_mesh(const Body& B, int nh_hair_on_head, int nr, int n_clean_head = 400) {
    IdMesh im;
    Mesh a;
    add_cylinder(a, static_cast<uint32_t>(B.hips), 0.0, 0.0, 0.88, 1.12, 0.12, 12, 16);
    add_cylinder(a, static_cast<uint32_t>(B.spine), 0.0, 0.0, 1.08, 1.42, 0.10, 12, 16);
    const double hc[3] = {0.0, 1.52, 0.0};
    add_sphere(a, static_cast<uint32_t>(B.head), hc, 0.10, n_clean_head);
    im.add_mesh(a, 0);
    Mesh h;
    add_sphere(h, static_cast<uint32_t>(B.head), hc, 0.20, nh_hair_on_head);  // 头发体积蒙皮到头骨
    add_cylinder(h, static_cast<uint32_t>(B.hair_root), 0.13, 0.0, 1.45, 1.58, 0.01, nr / 8, 8);
    im.add_mesh(h, 1);
    return im;
}

const MiyuraRigMeshFitEntry* head_entry(Setup& s, const FitOut& o) { return find_entry(o.en, static_cast<uint32_t>(s.body.head)); }

}  // namespace

TEST(mesh_ids_b2_filter_cleans_head_fit) {
    Setup s;
    set_whitelist(s);
    const IdMesh im = head_hair_mesh(s.body, 300, 120);
    const FitOut base = run_fit(s, im, nullptr);
    const auto* hb = head_entry(s, base);
    CHECK(hb && hb->vertex_count == 700u && hb->radius > 0.15f);  // 被头发体积污染：q75 落在外扩点上
    const FitOut f = run_fit(s, im, &im.id);
    const auto* hf = head_entry(s, f);
    CHECK(hf && hf->vertex_count == 400u);
    CHECK(hf && hf->radius > 0.095f && hf->radius < 0.105f);
    CHECK(f.info.dropped_excluded == base.info.dropped_excluded + 300u);
    CHECK(f.info.used_vertex_count + 300u == base.info.used_vertex_count);
    // 其他骨不受影响（髋 / 脊）
    for (int b : {s.body.hips, s.body.spine}) {
        const auto *x = find_entry(base.en, static_cast<uint32_t>(b)), *y = find_entry(f.en, static_cast<uint32_t>(b));
        CHECK(x && y && std::memcmp(x, y, sizeof *x) == 0);
    }
    // 全部同一网格编号：头发占比 120 / 820 < 1/4，不剔除，与不传一致
    const std::vector<uint32_t> same(im.id.size(), 7u);
    const FitOut one = run_fit(s, im, &same);
    CHECK(same_entries(one.en, base.en) && same_prims(one.prims, base.prims));
    // 边界：恰好 25%（sec * 4 == tot）即剔除；多一个点则不剔除
    const IdMesh eq = head_hair_mesh(s.body, 360, 120);  // mesh 1：120 / 480 = 0.25
    CHECK(head_entry(s, run_fit(s, eq, &eq.id))->vertex_count == 400u);
    const IdMesh lt = head_hair_mesh(s.body, 361, 120);  // 120 / 481 < 0.25
    CHECK(head_entry(s, run_fit(s, lt, &lt.id))->vertex_count == 761u);
}

TEST(mesh_ids_legacy_struct_size_and_null_are_bitwise_unchanged) {
    Setup s;
    set_whitelist(s);
    const IdMesh im = head_hair_mesh(s.body, 300, 120);
    static_assert(sizeof(MiyuraRigMeshFitInput) == 56 && offsetof(MiyuraRigMeshFitInput, mesh_ids) == 48, "abi");
    const FitOut base = run_fit(s, im, nullptr);
    const FitOut old48 = run_fit(s, im, &im.id, 48);  // 旧调用方：即使 mesh_ids 位置有值也不得读取
    CHECK(same_entries(old48.en, base.en) && same_prims(old48.prims, base.prims));
    CHECK(std::memcmp(&old48.info, &base.info, sizeof base.info) == 0);
    const FitOut neww = run_fit(s, im, &im.id);
    CHECK(!same_entries(neww.en, base.en));
    // 真实的 48 字节结构体（紧凑副本，后面没有 mesh_ids 内存）
    struct Legacy {
        uint32_t struct_size, vertex_count;
        const void* positions;
        const uint32_t *primary_bone, *weight_offsets, *weight_bones;
        const float* weights;
    } lg{48, static_cast<uint32_t>(im.m.size()), im.m.pos.data(), im.m.bone.data(), nullptr, nullptr, nullptr};
    static_assert(sizeof(Legacy) == 48, "legacy");
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, reinterpret_cast<const MiyuraRigMeshFitInput*>(&lg), nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(s.ctx.c), base.en));
    CHECK(miyura_rig_set_skin(s.ctx.c, reinterpret_cast<const MiyuraRigMeshFitInput*>(&lg), &e) == MIYURA_RIG_OK);
    CHECK(s.ctx.c->model.skin.mesh_id.empty());
    lg.struct_size = 47;
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, reinterpret_cast<const MiyuraRigMeshFitInput*>(&lg), nullptr, &e) ==
          MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    // 分类无效时不过滤（set_skin 使链作废：重新发现并重设分类）
    s.ctx.candidates({static_cast<uint32_t>(s.body.hair_root)});
    s.ctx.discover_group();
    set_whitelist(s);
    s.ctx.c->model.bone_class.valid = false;
    const FitOut inv_a = run_fit(s, im, nullptr), inv_b = run_fit(s, im, &im.id);
    CHECK(same_entries(inv_a.en, inv_b.en) && same_prims(inv_a.prims, inv_b.prims));
}

TEST(mesh_ids_retention_guards) {
    Setup s;
    set_whitelist(s);
    // 守卫 1：滤后 < min_vertices（12）整骨恢复。头骨在 mesh 0 只有 8 个点，mesh 1 污染 300 点
    {
        const IdMesh im = head_hair_mesh(s.body, 300, 120, 8);
        const FitOut base = run_fit(s, im, nullptr);
        const FitOut f = run_fit(s, im, &im.id);
        CHECK(head_entry(s, base) && head_entry(s, base)->vertex_count == 308u);
        CHECK(head_entry(s, f) && head_entry(s, f)->vertex_count == 308u);  // before >= 12 且 after = 8 < 12：恢复
        CHECK(same_entries(f.en, base.en) && same_prims(f.prims, base.prims));
    }
    // 守卫 2：留存 < 1/16 整骨恢复；恰好 1/16 不恢复
    {
        const IdMesh im = head_hair_mesh(s.body, 300, 120, 20);  // after 20, before 320：20 * 16 = 320，不 < 320
        CHECK(head_entry(s, run_fit(s, im, &im.id))->vertex_count == 20u);
        const IdMesh im2 = head_hair_mesh(s.body, 301, 120, 20);  // before 321：320 < 321 -> 恢复
        CHECK(head_entry(s, run_fit(s, im2, &im2.id))->vertex_count == 321u);
    }
    // before < min_vertices 的骨不受守卫保护：全部被剔除后没有条目
    {
        Setup s2;
        set_whitelist(s2);
        IdMesh im;
        Mesh h;
        const double hc[3] = {0.0, 1.52, 0.0};
        add_sphere(h, static_cast<uint32_t>(s2.body.head), hc, 0.2, 10);
        add_cylinder(h, static_cast<uint32_t>(s2.body.hair_root), 0.13, 0.0, 1.45, 1.58, 0.01, 4, 8);
        im.add_mesh(h, 3);
        const FitOut f = run_fit(s2, im, &im.id);
        CHECK(head_entry(s2, f) == nullptr);
    }
}

TEST(mesh_ids_vertex_order_independent_bitwise) {
    Setup s;
    set_whitelist(s);
    const IdMesh im = head_hair_mesh(s.body, 300, 120);
    const FitOut ref = run_fit(s, im, &im.id);
    for (uint64_t seed : {1ull, 2ull, 3ull}) {
        std::vector<size_t> perm(im.m.size());
        for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle_idx(perm, seed);
        IdMesh sh;
        for (size_t i : perm) {
            sh.m.add(im.m.pos[3 * i], im.m.pos[3 * i + 1], im.m.pos[3 * i + 2], im.m.bone[i]);
            sh.id.push_back(im.id[i]);
        }
        const FitOut o = run_fit(s, sh, &sh.id);
        CHECK(same_entries(o.en, ref.en) && same_prims(o.prims, ref.prims));
        CHECK(o.info.dropped_excluded == ref.info.dropped_excluded && o.info.used_vertex_count == ref.info.used_vertex_count);
    }
    // set_skin + 空输入拟合：mesh_ids 被深拷贝并生效
    MiyuraRigError e = new_err();
    MiyuraRigMeshFitInput in = prim_input(im.m);
    in.mesh_ids = im.id.data();
    CHECK(miyura_rig_set_skin(s.ctx.c, &in, &e) == MIYURA_RIG_OK);
    CHECK(s.ctx.c->model.skin.mesh_id == im.id);
    s.ctx.candidates({static_cast<uint32_t>(s.body.hair_root)});
    s.ctx.discover_group();
    set_whitelist(s);
    CHECK(miyura_rig_fit_mesh_colliders(s.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    const FitOut st{entries_of(s.ctx.c), info_of(s.ctx.c), {}};
    CHECK(head_entry(s, st) && head_entry(s, st)->vertex_count == 400u);
}

// ------------------------------------------------------------------ 
namespace {

// 构造通用人形骨架（可选：FBX +Z 垂直臂骨尾、LowerLeg 短尾 + 6 死骨、对称 Bust、扁宽 UpperChest、额外未模拟饰件）
struct R23Rig {
    rs::Ctx ctx;
    rs::Synth syn;
    int hips = -1, spine = -1, uchest = -1, neck = -1, head = -1;
    int sh_l = -1, uarm_l = -1, larm_l = -1, hand_l = -1, finger_l = -1;
    int sh_r = -1, uarm_r = -1, larm_r = -1, hand_r = -1, finger_r = -1;
    int uleg_l = -1, lleg_l = -1, foot_l = -1;
    int uleg_r = -1, lleg_r = -1, foot_r = -1;
    int bust_l = -1, bust_r = -1, hair_root = -1, skirt_root = -1, badge_root = -1;
    int sleeve_l0 = -1, sleeve_l1 = -1;
    Mesh m;

    void add_cyl_x(uint32_t bone, double x0, double x1, double yc, double zc, double r, int slices, int ring) {
        for (int s = 0; s < slices; ++s) {
            const double x = x0 + (x1 - x0) * static_cast<double>(s) / static_cast<double>(slices - 1);
            for (int k = 0; k < ring; ++k) {
                const double a = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(ring);
                m.add(x, yc + r * std::cos(a), zc + r * std::sin(a), bone);
            }
        }
    }

    void add_elliptic_box(uint32_t bone, double cx, double cy, double cz, double hx, double hy, double hz) {
        for (int ix = -4; ix <= 4; ++ix)
            for (int iy = -2; iy <= 2; ++iy)
                for (int iz = -2; iz <= 2; ++iz) {
                    const double ux = ix / 4.0, uy = iy / 2.0, uz = iz / 2.0;
                    if (std::fabs(ux) < 0.99 && std::fabs(uy) < 0.99 && std::fabs(uz) < 0.99) continue;
                    m.add(cx + hx * ux, cy + hy * uy, cz + hz * uz, bone);
                }
    }

    explicit R23Rig(bool fbx_bad_tails, bool flat_uchest, bool add_bust_and_extras, bool add_sleeve = false) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        hips = syn.add("Hips", -1, 0.0, 0.90, 0.0, 0.0, 0.92, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        spine = syn.add("Spine", hips, 0.0, 0.96, 0.0, 0.0, 1.18, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        uchest = syn.add("UpperChest", spine, 0.0, 1.18, 0.0, 0.0, 1.36, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        neck = syn.add("Neck", uchest, 0.0, 1.38, 0.0, 0.0, 1.46, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        head = syn.add("Head", neck, 0.0, 1.46, 0.0, 0.0, 1.66, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        // 双腿（fbx_bad_tails 时故意把 LowerLeg 骨尾拉短偏斜并下挂 6 个 0 顶点死骨）
        uleg_l = syn.add("UpperLeg_L", hips, +0.09, 0.88, 0.0, +0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        lleg_l = syn.add("LowerLeg_L", uleg_l, +0.09, 0.48, 0.0, +0.09, fbx_bad_tails ? 0.47 : 0.08, fbx_bad_tails ? 0.02 : 0.0,
                         MIYURA_RIG_BONE_HAS_ANIMATION);
        foot_l = syn.add("Foot_L", lleg_l, +0.09, 0.08, 0.0, +0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
        if (fbx_bad_tails) {
            for (int d = 0; d < 6; ++d)
                syn.add(("DeadAux_" + std::to_string(d)).c_str(), lleg_l, +0.09, 0.46, 0.02 * (d + 1), +0.09, 0.44, 0.02 * (d + 1),
                        MIYURA_RIG_BONE_HAS_ANIMATION);
        }
        uleg_r = syn.add("UpperLeg_R", hips, -0.09, 0.88, 0.0, -0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        lleg_r = syn.add("LowerLeg_R", uleg_r, -0.09, 0.48, 0.0, -0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        foot_r = syn.add("Foot_R", lleg_r, -0.09, 0.08, 0.0, -0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
        // 双臂（fbx_bad_tails 时故意把尾端全部设为 +Z 垂直 0.08 m，模拟 FBX 垂直骨尾）
        auto add_arm_b = [&](const char* nm, int par, double hx, double hy, double tx_ok) {
            return syn.add(nm, par, hx, hy, 0.0, fbx_bad_tails ? hx : tx_ok, hy, fbx_bad_tails ? 0.08 : 0.0,
                           MIYURA_RIG_BONE_HAS_ANIMATION);
        };
        sh_l = add_arm_b("Shoulder_L", uchest, +0.04, 1.35, +0.16);
        uarm_l = add_arm_b("UpperArm_L", sh_l, +0.16, 1.35, +0.40);
        larm_l = add_arm_b("LowerArm_L", uarm_l, +0.40, 1.35, +0.64);
        hand_l = add_arm_b("Hand_L", larm_l, +0.64, 1.35, +0.76);
        finger_l = syn.add("Finger_L", hand_l, +0.76, 1.35, 0.0, +0.82, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        sh_r = add_arm_b("Shoulder_R", uchest, -0.04, 1.35, -0.16);
        uarm_r = add_arm_b("UpperArm_R", sh_r, -0.16, 1.35, -0.40);
        larm_r = add_arm_b("LowerArm_R", uarm_r, -0.40, 1.35, -0.64);
        hand_r = add_arm_b("Hand_R", larm_r, -0.64, 1.35, -0.76);
        finger_r = syn.add("Finger_R", hand_r, -0.76, 1.35, 0.0, -0.82, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);

        // 面部辅助骨使 classify 得到 has_forward (+Z 为前)
        const int eye_l = syn.add("Eye_L", head, +0.03, 1.56, +0.08, +0.03, 1.56, +0.10, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int eye_r = syn.add("Eye_R", head, -0.03, 1.56, +0.08, -0.03, 1.56, +0.10, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int mouth = syn.add("Mouth", head, 0.0, 1.51, +0.08, 0.0, 1.50, +0.10, MIYURA_RIG_BONE_HAS_ANIMATION);

        // 后发链
        {
            const double dn[3] = {0.0, -1.0, 0.0};
            double hh[3] = {0.0, 1.56, -0.11};
            int hp = head;
            for (int k = 0; k < 4; ++k) {
                hp = syn.add_dir(("BackHair_" + std::to_string(k)).c_str(), hp, hh, dn, 0.08);
                if (k == 0) hair_root = hp;
                hh[1] -= 0.08;
            }
        }
        if (add_bust_and_extras) {
            bust_l = syn.add("SecChest_L", uchest, +0.065, 1.24, +0.075, +0.065, 1.24, +0.13);
            bust_r = syn.add("SecChest_R", uchest, -0.065, 1.24, +0.075, -0.065, 1.24, +0.13);
            // 额外垂落裙摆（3 骨垂落，即使未模拟也不得被 误拟合）
            int sp = hips;
            for (int k = 0; k < 3; ++k) {
                sp = syn.add(("SkirtAux_" + std::to_string(k)).c_str(), sp, +0.12, 0.88 - 0.10 * k, +0.08, +0.12,
                             0.78 - 0.10 * k, +0.08);
                if (k == 0) skirt_root = sp;
            }
            // 单侧胸饰（无左右镜像，不得被 误拟合）
            badge_root = syn.add("Badge_R", uchest, -0.09, 1.30, +0.08, -0.09, 1.27, +0.08);
        }
        if (add_sleeve) {
            sleeve_l0 = syn.add("Sleeve_L_0", uarm_l, +0.26, 1.31, 0.0, +0.26, 1.22, 0.0);
            sleeve_l1 = syn.add("Sleeve_L_1", sleeve_l0, +0.26, 1.22, 0.0, +0.26, 1.13, 0.0);
        }

        // 蒙皮网格
        add_cylinder(m, static_cast<uint32_t>(hips), 0.0, 0.0, 0.80, 0.96, 0.10, 8, 16);
        add_cylinder(m, static_cast<uint32_t>(spine), 0.0, 0.0, 0.96, 1.20, 0.08, 10, 16);
        if (flat_uchest) {
            add_elliptic_box(static_cast<uint32_t>(uchest), 0.0, 1.27, 0.0, 0.138, 0.077, 0.0805);  // 276 x 154 x 161 mm
        } else {
            add_cylinder(m, static_cast<uint32_t>(uchest), 0.0, 0.0, 1.18, 1.38, 0.09, 8, 16);
        }
        add_cylinder(m, static_cast<uint32_t>(neck), 0.0, 0.0, 1.38, 1.46, 0.04, 4, 12);
        const double hc[3] = {0.0, 1.56, 0.0};
        add_sphere(m, static_cast<uint32_t>(head), hc, 0.10, 220);
        const double el[3] = {+0.03, 1.56, +0.08}, er[3] = {-0.03, 1.56, +0.08}, mc[3] = {0.0, 1.51, +0.08};
        add_sphere(m, static_cast<uint32_t>(eye_l), el, 0.01, 14);
        add_sphere(m, static_cast<uint32_t>(eye_r), er, 0.01, 14);
        add_sphere(m, static_cast<uint32_t>(mouth), mc, 0.01, 14);
        add_cylinder(m, static_cast<uint32_t>(uleg_l), +0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
        add_cylinder(m, static_cast<uint32_t>(lleg_l), +0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
        add_cylinder(m, static_cast<uint32_t>(foot_l), +0.09, 0.05, 0.00, 0.08, 0.04, 4, 8);
        add_cylinder(m, static_cast<uint32_t>(uleg_r), -0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
        add_cylinder(m, static_cast<uint32_t>(lleg_r), -0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
        add_cylinder(m, static_cast<uint32_t>(foot_r), -0.09, 0.05, 0.00, 0.08, 0.04, 4, 8);
        add_cyl_x(static_cast<uint32_t>(sh_l), +0.04, +0.16, 1.35, 0.0, 0.042, 6, 12);
        add_cyl_x(static_cast<uint32_t>(uarm_l), +0.16, +0.40, 1.35, 0.0, 0.040, 8, 12);
        add_cyl_x(static_cast<uint32_t>(larm_l), +0.40, +0.64, 1.35, 0.0, 0.036, 8, 12);
        add_cyl_x(static_cast<uint32_t>(hand_l), +0.64, +0.76, 1.35, 0.0, 0.030, 6, 12);
        add_cyl_x(static_cast<uint32_t>(finger_l), +0.76, +0.82, 1.35, 0.0, 0.012, 4, 8);
        add_cyl_x(static_cast<uint32_t>(sh_r), -0.16, -0.04, 1.35, 0.0, 0.042, 6, 12);
        add_cyl_x(static_cast<uint32_t>(uarm_r), -0.40, -0.16, 1.35, 0.0, 0.040, 8, 12);
        add_cyl_x(static_cast<uint32_t>(larm_r), -0.64, -0.40, 1.35, 0.0, 0.036, 8, 12);
        add_cyl_x(static_cast<uint32_t>(hand_r), -0.76, -0.64, 1.35, 0.0, 0.030, 6, 12);
        add_cyl_x(static_cast<uint32_t>(finger_r), -0.82, -0.76, 1.35, 0.0, 0.012, 4, 8);
        add_cylinder(m, static_cast<uint32_t>(hair_root), 0.0, -0.11, 1.24, 1.56, 0.015, 6, 8);
        if (add_bust_and_extras) {
            const double blc[3] = {+0.065, 1.24, +0.105}, brc[3] = {-0.065, 1.24, +0.105};
            add_sphere(m, static_cast<uint32_t>(bust_l), blc, 0.055, 60);
            add_sphere(m, static_cast<uint32_t>(bust_r), brc, 0.055, 60);
            add_cylinder(m, static_cast<uint32_t>(skirt_root), +0.12, +0.08, 0.58, 0.88, 0.02, 6, 8);
            const double bgc[3] = {-0.09, 1.28, +0.09};
            add_sphere(m, static_cast<uint32_t>(badge_root), bgc, 0.018, 24);
        }
        if (add_sleeve) {
            add_cylinder(m, static_cast<uint32_t>(sleeve_l0), +0.26, 0.0, 1.22, 1.31, 0.06, 6, 10);
            add_cylinder(m, static_cast<uint32_t>(sleeve_l1), +0.26, 0.0, 1.13, 1.22, 0.06, 6, 10);
        }
        ctx.skeleton(syn);
    }
};

}  // namespace

TEST(r2_topology_axis_fbx_arm_and_dead_child_lowerleg) {
    R23Rig rig(true, false, false);
    const MiyuraRigMeshFitInput in = prim_input(rig.m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    rig.ctx.accept_suggestions();
    rig.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto en = entries_of(rig.ctx.c);
    const std::vector<Prim> pr0 = rig.ctx.c->model.prims;
    // FBX +Z 垂直骨尾水平臂（Shoulder / UpperArm / LowerArm / Hand）全部恢复为沿肢胶囊，无巨球退化
    for (int b : {rig.sh_l, rig.uarm_l, rig.larm_l, rig.hand_l}) {
        const auto* fe = find_entry(en, static_cast<uint32_t>(b));
        CHECK(fe && fe->status == MIYURA_RIG_MESHFIT_ST_FITTED);
        CHECK(fe && fe->shape == MIYURA_RIG_SHAPE_CAPSULE);
        CHECK(fe && fe->radius < 0.055f);
    }
    // 下挂 6 个死骨且骨尾短偏的 LowerLeg_L 正常恢复为胶囊
    const auto* ll = find_entry(en, static_cast<uint32_t>(rig.lleg_l));
    CHECK(ll && ll->status == MIYURA_RIG_MESHFIT_ST_FITTED && ll->shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(ll && ll->radius > 0.035f && ll->radius < 0.055f);

    // 乱序顶点逐位一致
    std::vector<size_t> perm(rig.m.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 20261204ull);
    Mesh sh;
    for (size_t i : perm) sh.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en));
    CHECK(same_prims(rig.ctx.c->model.prims, pr0));
}

TEST(r3a_unsimulated_bust_fitted_and_disabled_chains_safe) {
    R23Rig rig(false, false, true);
    const MiyuraRigMeshFitInput in = prim_input(rig.m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    // 手动排除 Bust、长发、裙摆、单侧胸饰（均不参与活跃模拟）
    rig.ctx.candidates({static_cast<uint32_t>(rig.hair_root)});
    rig.ctx.discover_group();
    // 把唯一链（hair）也按用户排除 -> 全部次级骨都处于未模拟状态
    CHECK(miyura_rig_set_chain_preset(rig.ctx.c, 0, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(rig.ctx.c) == MIYURA_RIG_OK);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto en = entries_of(rig.ctx.c);
    const std::vector<Prim> pr0 = rig.ctx.c->model.prims;
    const auto* bl = find_entry(en, static_cast<uint32_t>(rig.bust_l));
    const auto* br = find_entry(en, static_cast<uint32_t>(rig.bust_r));
    CHECK(bl && bl->status == MIYURA_RIG_MESHFIT_ST_FITTED && bl->shape == MIYURA_RIG_SHAPE_SPHERE);
    CHECK(br && br->status == MIYURA_RIG_MESHFIT_ST_FITTED && br->shape == MIYURA_RIG_SHAPE_SPHERE);
    CHECK(bl && bl->radius > 0.045f && bl->radius < 0.065f);
    // 被禁用的长发、垂落裙摆、单侧胸饰：0 误拟合
    CHECK(find_entry(en, static_cast<uint32_t>(rig.hair_root)) == nullptr);
    CHECK(find_entry(en, static_cast<uint32_t>(rig.skirt_root)) == nullptr);
    CHECK(find_entry(en, static_cast<uint32_t>(rig.badge_root)) == nullptr);
    // 乱序顶点逐位一致
    std::vector<size_t> perm(rig.m.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 99123ull);
    Mesh sh;
    for (size_t i : perm) sh.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en));
    CHECK(same_prims(rig.ctx.c->model.prims, pr0));

    // 对照：Bust 参与活跃模拟链时，不再被身体拟合
    rig.ctx.candidates({static_cast<uint32_t>(rig.bust_l), static_cast<uint32_t>(rig.bust_r)});
    rig.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    const auto en_active = entries_of(rig.ctx.c);
    CHECK(find_entry(en_active, static_cast<uint32_t>(rig.bust_l)) == nullptr);
    CHECK(find_entry(en_active, static_cast<uint32_t>(rig.bust_r)) == nullptr);
}

TEST(r3b_wide_flat_torso_fits_lateral_capsule_and_cylinder_stays_vertical) {
    R23Rig rig(false, true, false);
    const MiyuraRigMeshFitInput in = prim_input(rig.m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    rig.ctx.accept_suggestions();
    rig.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto en = entries_of(rig.ctx.c);
    const std::vector<Prim> pr0 = rig.ctx.c->model.prims;
    const auto* uc = find_entry(en, static_cast<uint32_t>(rig.uchest));
    const auto* sp = find_entry(en, static_cast<uint32_t>(rig.spine));
    CHECK(uc && uc->status == MIYURA_RIG_MESHFIT_ST_FITTED && uc->shape == MIYURA_RIG_SHAPE_CAPSULE);
    // UpperChest 扁宽（276 x 154 x 161 mm）：横向胶囊，半径贴近窄轴（< 0.10 m），端点沿世界 X 轴拉开
    if (uc) {
        const float* M = rig.ctx.c->model.skel.bones[static_cast<size_t>(rig.uchest)].rest;
        auto to_w = [&](const float p[3], double o[3]) {
            for (int r = 0; r < 3; ++r)
                o[r] = static_cast<double>(M[4 * r]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                       static_cast<double>(M[4 * r + 2]) * p[2] + M[4 * r + 3];
        };
        double a[3], b[3];
        to_w(uc->point_a, a);
        to_w(uc->point_b, b);
        const double dx = std::fabs(b[0] - a[0]), dy = std::fabs(b[1] - a[1]), dz = std::fabs(b[2] - a[2]);
        CHECK(dx > 0.04 && dx > dy * 3.0 && dx > dz * 3.0);
        CHECK(uc->radius < 0.105f);
    }
    // 圆柱 Spine 保持纵向胶囊
    CHECK(sp && sp->status == MIYURA_RIG_MESHFIT_ST_FITTED && sp->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (sp) {
        const float* M = rig.ctx.c->model.skel.bones[static_cast<size_t>(rig.spine)].rest;
        auto to_w = [&](const float p[3], double o[3]) {
            for (int r = 0; r < 3; ++r)
                o[r] = static_cast<double>(M[4 * r]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                       static_cast<double>(M[4 * r + 2]) * p[2] + M[4 * r + 3];
        };
        double a[3], b[3];
        to_w(sp->point_a, a);
        to_w(sp->point_b, b);
        CHECK(std::fabs(b[1] - a[1]) > std::fabs(b[0] - a[0]) * 3.0);
    }

    // 乱序顶点逐位一致
    std::vector<size_t> perm(rig.m.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 77777ull);
    Mesh sh;
    for (size_t i : perm) sh.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en));
    CHECK(same_prims(rig.ctx.c->model.prims, pr0));
}

TEST(r5b_pmx_hybrid_mesh_fit_uses_local_classify_and_excludes_active_sim) {
    R23Rig rig(true, true, false, true);
    const MiyuraRigMeshFitInput in = prim_input(rig.m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    // 构造 PMX 动态刚体：2 节短袖（挂在 UpperArm_L 下）+ 1 节头静刚体（占位）
    std::vector<MiyuraRigPhysicsBody> bodies(3);
    std::memset(bodies.data(), 0, bodies.size() * sizeof(MiyuraRigPhysicsBody));
    for (auto& bd : bodies) bd.world_matrix[0] = bd.world_matrix[5] = bd.world_matrix[10] = bd.world_matrix[15] = 1.0;
    bodies[0].bone = static_cast<uint32_t>(rig.uarm_l);
    bodies[0].kind = MIYURA_RIG_PBODY_STATIC;
    bodies[0].shape = MIYURA_RIG_SHAPE_SPHERE;
    bodies[0].size[0] = 0.04;
    bodies[1].bone = static_cast<uint32_t>(rig.sleeve_l0);
    bodies[1].kind = MIYURA_RIG_PBODY_DYNAMIC;
    bodies[1].shape = MIYURA_RIG_SHAPE_SPHERE;
    bodies[1].size[0] = 0.02;
    bodies[2].bone = static_cast<uint32_t>(rig.sleeve_l1);
    bodies[2].kind = MIYURA_RIG_PBODY_DYNAMIC;
    bodies[2].shape = MIYURA_RIG_SHAPE_SPHERE;
    bodies[2].size[0] = 0.02;
    const MiyuraRigPhysicsJoint joints[2] = {{0u, 1u}, {1u, 2u}};
    CHECK(miyura_rig_set_physics_rig(rig.ctx.c, bodies.data(), 3, joints, 2, 0, &e) == MIYURA_RIG_OK);
    rig.ctx.discover_group();
    CHECK(!rig.ctx.c->model.bone_class.valid);  // PMX 模式不写 st.bone_class
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(!rig.ctx.c->model.bone_class.valid);  // 混合拟合不污染 st.bone_class
    const auto en = entries_of(rig.ctx.c);
    // UpperChest 享用 横向胶囊，LowerArm_L 享用 沿肢胶囊
    const auto* uc = find_entry(en, static_cast<uint32_t>(rig.uchest));
    const auto* la = find_entry(en, static_cast<uint32_t>(rig.larm_l));
    CHECK(uc && uc->status == MIYURA_RIG_MESHFIT_ST_FITTED && uc->shape == MIYURA_RIG_SHAPE_CAPSULE && uc->radius < 0.105f);
    CHECK(la && la->status == MIYURA_RIG_MESHFIT_ST_FITTED && la->shape == MIYURA_RIG_SHAPE_CAPSULE && la->radius < 0.055f);
    // 活跃 PMX 短袖骨被 active_sim 排除，既不自己生成碰撞体，也不并入 UpperArm_L
    CHECK(find_entry(en, static_cast<uint32_t>(rig.sleeve_l0)) == nullptr);
    CHECK(find_entry(en, static_cast<uint32_t>(rig.sleeve_l1)) == nullptr);
}

// ------------------------------------------------------------------ PMX 混合拟合掩码沿用
namespace {

struct Q504Body {
    int bone;
    uint32_t kind, group, mask;
};

// R23Rig（带左袖 2 节链）+ PMX 刚体：bodies 里的动态刚体按出现顺序串成袖链，anchor 为与袖根相连的静态刚体下标
struct Q504Fix {
    R23Rig rig{true, true, false, true};
    MiyuraRigError e = new_err();

    void setup(const std::vector<Q504Body>& spec, uint32_t anchor, uint32_t phys_flags) {
        const MiyuraRigMeshFitInput in = prim_input(rig.m);
        CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
        std::vector<MiyuraRigPhysicsBody> bodies(spec.size());
        std::memset(bodies.data(), 0, bodies.size() * sizeof(MiyuraRigPhysicsBody));
        std::vector<MiyuraRigPhysicsJoint> joints;
        uint32_t prev = anchor;
        for (size_t i = 0; i < spec.size(); ++i) {
            MiyuraRigPhysicsBody& bd = bodies[i];
            bd.world_matrix[0] = bd.world_matrix[5] = bd.world_matrix[10] = bd.world_matrix[15] = 1.0;
            bd.bone = static_cast<uint32_t>(spec[i].bone);
            bd.kind = spec[i].kind;
            bd.shape = MIYURA_RIG_SHAPE_SPHERE;
            bd.size[0] = spec[i].kind == MIYURA_RIG_PBODY_STATIC ? 0.04 : 0.02;
            bd.group = spec[i].group;
            bd.ignore_mask = spec[i].mask;
            if (spec[i].kind != MIYURA_RIG_PBODY_STATIC) {
                joints.push_back({prev, static_cast<uint32_t>(i)});
                prev = static_cast<uint32_t>(i);
            }
        }
        CHECK(miyura_rig_set_physics_rig(rig.ctx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(),
                                         static_cast<uint32_t>(joints.size()), phys_flags, &e) ==
              MIYURA_RIG_OK);
        rig.ctx.discover_group();
    }
    void fit(uint32_t opt_group, uint32_t opt_mask = 0u) {
        MiyuraRigMeshFitOptions o = defopt();
        o.group = opt_group;
        o.ignore_mask = opt_mask;
        CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, &o, &e) == MIYURA_RIG_OK);
    }
    void select(uint32_t flags) {
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        so.flags = flags;
        CHECK(miyura_rig_select_colliders(rig.ctx.c, &so, &e) == MIYURA_RIG_OK);
    }
    const ModelState& M() const { return rig.ctx.c->model; }
    // bone_a 为 bone 的网格拟合原语（下标）；无则 -1
    int prim_of(int bone) const {
        for (size_t i = 0; i < M().prims.size(); ++i)
            if (M().prims[i].source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT && M().prims[i].bone_a == static_cast<uint32_t>(bone))
                return static_cast<int>(i);
        return -1;
    }
    int sleeve_chain() const {
        for (size_t ci = 0; ci < M().chains.size(); ++ci) {
            const auto& bs = M().chains[ci].bones;
            if (std::find(bs.begin(), bs.end(), static_cast<uint32_t>(rig.sleeve_l0)) != bs.end()) return static_cast<int>(ci);
        }
        return -1;
    }
    // 袖链对 bone 的网格拟合原语的选择条目
    const SelEntry* sel_of(int bone) const {
        const int ci = sleeve_chain(), pi = prim_of(bone);
        if (ci < 0 || pi < 0 || static_cast<size_t>(ci) >= M().sel.size()) return nullptr;
        for (const SelEntry& se : M().sel[static_cast<size_t>(ci)].entries)
            if (se.collider == static_cast<uint32_t>(pi)) return &se;
        return nullptr;
    }
    uint32_t status_of(int bone) const {
        const SelEntry* se = sel_of(bone);
        return se ? se->status : 0xDEADu;
    }
};

bool q504_prim_is(const Q504Fix& f, int bone, uint32_t group, uint32_t mask, bool inherited) {
    const int i = f.prim_of(bone);
    if (i < 0) return false;
    const Prim& p = f.M().prims[static_cast<size_t>(i)];
    return p.group == group && p.mask == mask && p.pmx_filter_inherited == inherited;
}

bool q504_same_sel(const std::vector<ChainSel>& a, const std::vector<ChainSel>& b) {
    if (a.size() != b.size()) return false;
    for (size_t ci = 0; ci < a.size(); ++ci) {
        if (a[ci].entries.size() != b[ci].entries.size() || a[ci].kept != b[ci].kept ||
            a[ci].empty_after_filter != b[ci].empty_after_filter)
            return false;
        for (int k = 0; k < 7; ++k)
            if (a[ci].dropped[k] != b[ci].dropped[k]) return false;
        for (size_t i = 0; i < a[ci].entries.size(); ++i) {
            const SelEntry &x = a[ci].entries[i], &y = b[ci].entries[i];
            if (x.collider != y.collider || x.status != y.status || x.min_node != y.min_node ||
                tfw::fbits(x.distance) != tfw::fbits(y.distance) || tfw::fbits(x.radius_override) != tfw::fbits(y.radius_override))
                return false;
        }
    }
    return true;
}

constexpr uint32_t kQ504St = MIYURA_RIG_PBODY_STATIC, kQ504Dy = MIYURA_RIG_PBODY_DYNAMIC;
constexpr uint32_t kQ504Skip = MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS;
constexpr uint32_t kQ504U = MIYURA_RIG_GROUP_UNSPECIFIED;

}  // namespace

// 基础沿用、父骨上溯与锚点祖先豁免
TEST(q0504a_1_inherit_parent_walk_and_anchor_lineage_exemption) {
    Q504Fix f;
    const uint32_t mA = (1u << 3) | (1u << 5);
    f.setup({{f.rig.uarm_l, kQ504St, 3u, mA},
             {f.rig.sh_l, kQ504St, 3u, mA},
             {f.rig.sleeve_l0, kQ504Dy, 3u, 1u << 3},
             {f.rig.sleeve_l1, kQ504Dy, 3u, 1u << 3}},
            0u, kQ504Skip);
    f.fit(kQ504U);
    // 自身挂静态刚体：直接沿用；LowerArm_L / Hand_L 无静态刚体：沿父链上溯到 UpperArm_L
    CHECK(q504_prim_is(f, f.rig.uarm_l, 3u, mA, true));
    CHECK(q504_prim_is(f, f.rig.sh_l, 3u, mA, true));
    CHECK(q504_prim_is(f, f.rig.larm_l, 3u, mA, true));
    CHECK(q504_prim_is(f, f.rig.hand_l, 3u, mA, true));
    // 祖先链无静态刚体：保持未指定（UpperChest、整条右臂）
    CHECK(q504_prim_is(f, f.rig.uchest, kQ504U, 0u, false));
    CHECK(q504_prim_is(f, f.rig.larm_r, kQ504U, 0u, false));
    const int ci = f.sleeve_chain();
    CHECK(ci >= 0);
    if (ci < 0) return;
    const ChainTopo& c = f.M().chains[static_cast<size_t>(ci)];
    CHECK(c.anchor_bone == f.rig.uarm_l);
    CHECK(c.filter_group == 3u && ((c.filter_mask >> 3) & 1u));
    f.select(0u);
    // 锚点 UpperArm_L 及其祖先 Shoulder_L 免除剔除；非祖先 LowerArm_L / Hand_L 按沿用掩码剔除；未指定组的 UpperChest 保留
    CHECK(f.status_of(f.rig.uarm_l) == MIYURA_RIG_SEL_KEPT);
    CHECK(f.status_of(f.rig.sh_l) == MIYURA_RIG_SEL_KEPT);
    CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_DROP_MASK);
    CHECK(f.status_of(f.rig.hand_l) == MIYURA_RIG_SEL_DROP_MASK);
    CHECK(f.status_of(f.rig.uchest) == MIYURA_RIG_SEL_KEPT);
}

// 同骨多静态刚体取下标最小者；(mask & 0xFFFF) == 0xFFFF 的纯关节占位刚体跳过
TEST(q0504a_2_static_tiebreak_and_placeholder_skip) {
    Q504Fix f;
    const uint32_t mA = (1u << 2) | (1u << 9);
    f.setup({{f.rig.uarm_l, kQ504St, 1u, 0xFFFFu},   // ① 同骨首条为占位
             {f.rig.uarm_l, kQ504St, 3u, mA},        //    次条为真实刚体
             {f.rig.larm_l, kQ504St, 4u, 0xFFFFu},   // ② 子骨仅挂占位
             {f.rig.hand_l, kQ504St, 5u, 1u << 6},   // ③ 同骨两条真实刚体：取下标小者
             {f.rig.hand_l, kQ504St, 6u, 1u << 7},
             {f.rig.sleeve_l0, kQ504Dy, 2u, 0u},
             {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}},
            1u, kQ504Skip);
    f.fit(kQ504U);
    CHECK(q504_prim_is(f, f.rig.uarm_l, 3u, mA, true));      // ① 跳过占位，沿用次条
    CHECK(q504_prim_is(f, f.rig.larm_l, 3u, mA, true));      // ② 跳过占位，沿父骨真实刚体
    CHECK(q504_prim_is(f, f.rig.hand_l, 5u, 1u << 6, true));  // ③ 下标最小者
    CHECK(q504_prim_is(f, f.rig.sh_l, kQ504U, 0u, false));   // 上溯方向只朝祖先：Shoulder_L 不受子骨刚体影响
}

// 双向模式下沿用 mask 参与剔除（祖先链豁免）；IGNORE_MASKS 全部保留且不按混合链节点掩码跳过
TEST(q0504a_3_bidirectional_and_ignore_masks) {
    // 链（组 2）不屏蔽组 3；UpperArm_L 静态刚体（组 3）屏蔽组 2
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 1u << 2}, {f.rig.sleeve_l0, kQ504Dy, 2u, 0u}, {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}}, 0u,
                kQ504Skip);
        f.fit(kQ504U);
        CHECK(q504_prim_is(f, f.rig.larm_l, 3u, 1u << 2, true));
        f.select(0u);  // 单向：只看链掩码 -> 全部保留
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_KEPT);
        CHECK(f.status_of(f.rig.hand_l) == MIYURA_RIG_SEL_KEPT);
        CHECK(f.status_of(f.rig.uarm_l) == MIYURA_RIG_SEL_KEPT);
        f.select(MIYURA_RIG_SELECT_BIDIRECTIONAL);  // 双向：原语 mask 参与，非祖先剔除、祖先豁免
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_DROP_MASK);
        CHECK(f.status_of(f.rig.hand_l) == MIYURA_RIG_SEL_DROP_MASK);
        CHECK(f.status_of(f.rig.uarm_l) == MIYURA_RIG_SEL_KEPT);
        f.select(MIYURA_RIG_SELECT_BIDIRECTIONAL | MIYURA_RIG_SELECT_IGNORE_MASKS);
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_KEPT);
        CHECK(f.status_of(f.rig.hand_l) == MIYURA_RIG_SEL_KEPT);
        CHECK(f.status_of(f.rig.uarm_l) == MIYURA_RIG_SEL_KEPT);
    }
    // IGNORE_MASKS 下混合链（袖根节点屏蔽组 3、次节点放行）不按 node_filter_mask 跳过：min_node 与不屏蔽时的几何结果一致
    uint32_t ref_la = 0xDEADu, ref_ha = 0xDEADu;
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 0u}, {f.rig.sleeve_l0, kQ504Dy, 2u, 1u << 5}, {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}}, 0u,
                kQ504Skip);
        f.fit(kQ504U);
        f.select(0u);
        const SelEntry *la = f.sel_of(f.rig.larm_l), *ha = f.sel_of(f.rig.hand_l);
        CHECK(la && la->status == MIYURA_RIG_SEL_KEPT && ha && ha->status == MIYURA_RIG_SEL_KEPT);
        if (la) ref_la = la->min_node;
        if (ha) ref_ha = ha->min_node;
    }
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 0u}, {f.rig.sleeve_l0, kQ504Dy, 2u, 1u << 3}, {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}}, 0u,
                kQ504Skip);
        f.fit(kQ504U);
        const int ci = f.sleeve_chain();
        CHECK(ci >= 0 && !f.M().chains[static_cast<size_t>(ci)].node_filter_mask.empty());
        f.select(0u);  // 对照：生效，根节点被跳过
        const SelEntry* la0 = f.sel_of(f.rig.larm_l);
        CHECK(la0 && la0->status == MIYURA_RIG_SEL_KEPT && la0->min_node >= 1u);
        f.select(MIYURA_RIG_SELECT_IGNORE_MASKS);
        const SelEntry *la = f.sel_of(f.rig.larm_l), *ha = f.sel_of(f.rig.hand_l);
        CHECK(la && la->status == MIYURA_RIG_SEL_KEPT && la->min_node == ref_la);
        CHECK(ha && ha->status == MIYURA_RIG_SEL_KEPT && ha->min_node == ref_ha);
    }
}

// 混合掩码链：非祖先沿用原语按 node_filter_mask 抬高 min_node；全节点屏蔽时祖先沿用原语交由几何预检
TEST(q0504a_4_w3_mixed_chain_node_filter_mask) {
    // 参照：混合链（另一组位不同）但两节点都放行组 3 -> 全部由几何决定
    uint32_t ref_ua = 0xDEADu, ref_la = 0xDEADu;
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 0u}, {f.rig.sleeve_l0, kQ504Dy, 2u, 1u << 5}, {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}}, 0u,
                kQ504Skip);
        f.fit(kQ504U);
        f.select(0u);
        const SelEntry *ua = f.sel_of(f.rig.uarm_l), *la = f.sel_of(f.rig.larm_l);
        CHECK(ua && ua->status == MIYURA_RIG_SEL_KEPT && la && la->status == MIYURA_RIG_SEL_KEPT);
        if (ua) ref_ua = ua->min_node;
        if (la) ref_la = la->min_node;
    }
    // 根节点屏蔽组 3、次节点放行：非祖先 LowerArm_L 的 min_node 被抬到 >= 1；祖先 UpperArm_L 不受节点掩码影响
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 0u}, {f.rig.sleeve_l0, kQ504Dy, 2u, 1u << 3}, {f.rig.sleeve_l1, kQ504Dy, 2u, 0u}}, 0u,
                kQ504Skip);
        f.fit(kQ504U);
        const int ci = f.sleeve_chain();
        CHECK(ci >= 0 && ((f.M().chains[static_cast<size_t>(ci)].filter_mask >> 3) & 1u) == 0u);
        f.select(0u);
        const SelEntry *ua = f.sel_of(f.rig.uarm_l), *la = f.sel_of(f.rig.larm_l);
        CHECK(la && la->status == MIYURA_RIG_SEL_KEPT && la->min_node >= 1u && la->min_node >= ref_la);
        CHECK(ua && ua->status == MIYURA_RIG_SEL_KEPT && ua->min_node == ref_ua);
    }
    // 全节点屏蔽组 3 的混合链：非祖先剔除；祖先 UpperArm_L 保留，min_node 与参照一致，不被误标 DROP_PREFLIGHT
    {
        Q504Fix f;
        f.setup({{f.rig.uarm_l, kQ504St, 3u, 0u},
                 {f.rig.sleeve_l0, kQ504Dy, 2u, (1u << 3) | (1u << 5)},
                 {f.rig.sleeve_l1, kQ504Dy, 2u, 1u << 3}},
                0u, kQ504Skip);
        f.fit(kQ504U);
        const int ci = f.sleeve_chain();
        CHECK(ci >= 0 && ((f.M().chains[static_cast<size_t>(ci)].filter_mask >> 3) & 1u) == 1u);
        f.select(0u);
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_DROP_MASK);
        const SelEntry* ua = f.sel_of(f.rig.uarm_l);
        CHECK(ua && ua->status == MIYURA_RIG_SEL_KEPT && ua->min_node == ref_ua);
    }
}

// 非 PMX、SKIP_STATIC == 0、显式 opt.group 不沿用；fit / select 重复调用逐位幂等
TEST(q0504a_5_non_pmx_no_skip_explicit_group_and_idempotence) {
    // ① 无 hostin_phys（FBX / VRM 路径）：拟合原语保持选项给的组与掩码，无沿用标记
    {
        R23Rig rig(true, true, false, true);
        const MiyuraRigMeshFitInput in = prim_input(rig.m);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
        rig.ctx.accept_suggestions();
        rig.ctx.discover_group();
        CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
        size_t n = 0;
        for (const Prim& p : rig.ctx.c->model.prims) {
            if (p.source != MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT) continue;
            ++n;
            CHECK(p.group == kQ504U && p.mask == 0u && !p.pmx_filter_inherited);
        }
        CHECK(n > 0);
    }
    const uint32_t mA = (1u << 3) | (1u << 5);
    const auto spec = [](const Q504Fix& f, uint32_t m) {
        return std::vector<Q504Body>{{f.rig.uarm_l, kQ504St, 3u, m},
                                     {f.rig.sleeve_l0, kQ504Dy, 3u, 1u << 3},
                                     {f.rig.sleeve_l1, kQ504Dy, 3u, 1u << 3}};
    };
    // ② PMX 但未跳过静态刚体：不沿用
    {
        Q504Fix f;
        f.setup(spec(f, mA), 0u, 0u);
        f.fit(kQ504U);
        for (const Prim& p : f.M().prims)
            if (p.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT) CHECK(p.group == kQ504U && p.mask == 0u && !p.pmx_filter_inherited);
        f.select(0u);
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_KEPT);
    }
    // ③ 跳过静态刚体但调用方显式给组：以调用方为准，不带沿用标记，也不享受锚点祖先豁免
    {
        Q504Fix f;
        f.setup(spec(f, mA), 0u, kQ504Skip);
        f.fit(3u, 1u << 7);
        for (const Prim& p : f.M().prims)
            if (p.source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT) CHECK(p.group == 3u && p.mask == (1u << 7) && !p.pmx_filter_inherited);
        f.select(0u);
        CHECK(f.status_of(f.rig.uarm_l) == MIYURA_RIG_SEL_DROP_MASK);
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_DROP_MASK);
        f.fit(7u);
        f.select(0u);
        CHECK(f.status_of(f.rig.larm_l) == MIYURA_RIG_SEL_KEPT);
    }
    // ④ 幂等：重复 fit / select 结果逐位一致（含沿用标记）
    {
        Q504Fix f;
        f.setup(spec(f, mA), 0u, kQ504Skip);
        f.fit(kQ504U);
        const std::vector<Prim> p1 = f.M().prims;
        f.select(MIYURA_RIG_SELECT_BIDIRECTIONAL);
        const std::vector<ChainSel> s1 = f.M().sel;
        f.fit(kQ504U);
        CHECK(same_prims(f.M().prims, p1));
        bool same_flag = f.M().prims.size() == p1.size();
        for (size_t i = 0; same_flag && i < p1.size(); ++i) same_flag = f.M().prims[i].pmx_filter_inherited == p1[i].pmx_filter_inherited;
        CHECK(same_flag);
        f.select(MIYURA_RIG_SELECT_BIDIRECTIONAL);
        CHECK(q504_same_sel(f.M().sel, s1));
        f.select(MIYURA_RIG_SELECT_BIDIRECTIONAL);
        CHECK(q504_same_sel(f.M().sel, s1));
    }
}

// 叶骨 BODY_MINOR 均值轴加固：排除活跃模拟骨、限制仅手/脚远端叶骨、校验宿主与父段夹角；乱序顶点逐位一致
TEST(r8b_leaf_axis_excludes_active_sim_and_non_distal_leaves) {
    R23Rig rig(true, false, false);
    // 1) 在 Hand_L 下追加一条“活跃模拟”的短袖口（偏 +Z/-X），在 Hand_R 下仅留一条活跃模拟的侧向子骨
    const int cuff_l0 = rig.syn.add("Cuff_L_0", rig.hand_l, +0.66, 1.35, +0.18, +0.66, 1.25, +0.18);
    const int cuff_l1 = rig.syn.add("Cuff_L_1", cuff_l0, +0.66, 1.25, +0.18, +0.66, 1.15, +0.18);
    const int cuff_r0 = rig.syn.add("Cuff_R_0", rig.hand_r, -0.66, 1.35, +0.18, -0.66, 1.25, +0.18);
    const int cuff_r1 = rig.syn.add("Cuff_R_1", cuff_r0, -0.66, 1.25, +0.18, -0.66, 1.15, +0.18);
    // 2) 在 UpperLeg_R 下追加侧前方短裙骨（将在测试中把 UpperLeg_R 模拟成无 BODY_MAJOR 子骨的叶骨，保持左腿完整测 Foot_L）
    const int leg_sk0 = rig.syn.add("SkirtLeg_0", rig.uleg_r, -0.20, 0.86, +0.18, -0.22, 0.72, +0.20);
    const int leg_sk1 = rig.syn.add("SkirtLeg_1", leg_sk0, -0.22, 0.72, +0.20, -0.24, 0.58, +0.22);
    // 3) 在 Foot_L 下追加正向脚趾（+Z，垂直小腿 cos_p > -0.25）与逆向指回小腿的辅助骨（+Y，cos_p < -0.25）
    const int toe_l = rig.syn.add("Toe_L", rig.foot_l, +0.09, 0.04, +0.16, +0.09, 0.04, +0.20, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int heel_back = rig.syn.add("HeelBack_L", rig.foot_l, +0.09, 0.28, -0.02, +0.09, 0.34, -0.02, MIYURA_RIG_BONE_HAS_ANIMATION);
    add_cylinder(rig.m, static_cast<uint32_t>(cuff_l0), +0.66, +0.18, 1.25, 1.35, 0.02, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(cuff_l1), +0.66, +0.18, 1.15, 1.25, 0.02, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(cuff_r0), -0.66, +0.18, 1.25, 1.35, 0.02, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(cuff_r1), -0.66, +0.18, 1.15, 1.25, 0.02, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(leg_sk0), -0.20, +0.18, 0.72, 0.86, 0.02, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(leg_sk1), -0.22, +0.20, 0.58, 0.72, 0.02, 4, 8);
    // Foot_L 改用沿 +Z 延伸的扁长脚掌点云，以便区分沿 +Z 脚趾方向与被 heel_back 拉偏的 +Y 方向
    for (int s = 0; s < 8; ++s) {
        const double z = 0.0 + 0.18 * static_cast<double>(s) / 7.0;
        for (int k = 0; k < 12; ++k) {
            const double a = 2.0 * kPi * static_cast<double>(k) / 12.0;
            rig.m.add(+0.09 + 0.032 * std::cos(a), 0.04 + 0.028 * std::sin(a), z, static_cast<uint32_t>(rig.foot_l));
        }
    }
    add_cylinder(rig.m, static_cast<uint32_t>(toe_l), +0.09, +0.17, 0.02, 0.06, 0.015, 4, 8);
    add_cylinder(rig.m, static_cast<uint32_t>(heel_back), +0.09, +0.02, 0.03, 0.07, 0.015, 2, 4);
    rig.ctx.skeleton(rig.syn);

    const MiyuraRigMeshFitInput in = prim_input(rig.m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    // 手动将 cuff_l0 / cuff_r0 / leg_sk0 / hair_root 纳入活跃模拟链
    rig.ctx.candidates({static_cast<uint32_t>(rig.hair_root), static_cast<uint32_t>(cuff_l0),
                        static_cast<uint32_t>(cuff_l1), static_cast<uint32_t>(cuff_r0),
                        static_cast<uint32_t>(cuff_r1), static_cast<uint32_t>(leg_sk0),
                        static_cast<uint32_t>(leg_sk1)});
    rig.ctx.discover_group();
    // 强制构造最坏分类组合：将 UpperLeg_R 的子骨 LowerLeg_R 降为 SECONDARY 令 UpperLeg_R 成叶骨（m_ch.empty），
    // 且将活跃模拟子骨 leg_sk0 / cuff_l0 / cuff_r0 与逆向 heel_back 均标为 BODY_MINOR 挂在对应宿主上；
    // Hand_R 去掉正常手指（标 NONPHYSICAL），检验其无有效子骨时回落前臂父段方向 p_dir。
    BoneClassification& bc = rig.ctx.c->model.bone_class;
    CHECK(bc.valid && rig.ctx.c->model.frame.human);
    bc.cls[static_cast<size_t>(rig.lleg_r)] = BONE_CLASS_SECONDARY;
    bc.cls[static_cast<size_t>(leg_sk0)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(leg_sk0)] = rig.uleg_r;
    bc.cls[static_cast<size_t>(cuff_l0)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(cuff_l0)] = rig.hand_l;
    bc.cls[static_cast<size_t>(cuff_r0)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(cuff_r0)] = rig.hand_r;
    bc.cls[static_cast<size_t>(rig.finger_r)] = BONE_CLASS_NONPHYSICAL;
    bc.cls[static_cast<size_t>(toe_l)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(toe_l)] = rig.foot_l;
    bc.cls[static_cast<size_t>(heel_back)] = BONE_CLASS_BODY_MINOR;
    bc.body_host[static_cast<size_t>(heel_back)] = rig.foot_l;

    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    const auto en = entries_of(rig.ctx.c);
    const std::vector<Prim> pr0 = rig.ctx.c->model.prims;

    auto world_axis = [&](int b, const MiyuraRigMeshFitEntry* fe, double d[3]) {
        const float* M = rig.ctx.c->model.skel.bones[static_cast<size_t>(b)].rest;
        auto to_w = [&](const float p[3], double o[3]) {
            for (int r = 0; r < 3; ++r)
                o[r] = static_cast<double>(M[4 * r]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                       static_cast<double>(M[4 * r + 2]) * p[2] + M[4 * r + 3];
        };
        double a[3], b2[3];
        to_w(fe->point_a, a);
        to_w(fe->point_b, b2);
        for (int k = 0; k < 3; ++k) d[k] = std::fabs(b2[k] - a[k]);
    };

    // UpperLeg_R 即使成叶骨且带 BODY_MINOR 侧裙子骨，仍保持竖直胶囊、半径不暴涨
    const auto* ur = find_entry(en, static_cast<uint32_t>(rig.uleg_r));
    CHECK(ur && ur->status == MIYURA_RIG_MESHFIT_ST_FITTED && ur->shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(ur && ur->radius > 0.050f && ur->radius < 0.070f);
    if (ur) {
        double d[3];
        world_axis(rig.uleg_r, ur, d);
        CHECK(d[1] > 0.20 && d[1] > d[0] * 5.0 && d[1] > d[2] * 5.0);
    }

    // Hand_L（正常手指 + 活跃侧向袖口）与 Hand_R（仅活跃侧向袖口 -> 回退父段方向）均精确沿 X 轴成胶囊
    for (int hb : {rig.hand_l, rig.hand_r}) {
        const auto* he = find_entry(en, static_cast<uint32_t>(hb));
        CHECK(he && he->status == MIYURA_RIG_MESHFIT_ST_FITTED && he->shape == MIYURA_RIG_SHAPE_CAPSULE);
        CHECK(he && he->radius < 0.045f);
        if (he) {
            double d[3];
            world_axis(hb, he, d);
            CHECK(d[0] > 0.04 && d[0] > d[1] * 3.0 && d[0] > d[2] * 3.0);
        }
    }

    // Foot_L 拒绝逆向 heel_back、仅采正向 toe_l，沿 +Z 拟合紧凑胶囊
    const auto* fl = find_entry(en, static_cast<uint32_t>(rig.foot_l));
    CHECK(fl && fl->status == MIYURA_RIG_MESHFIT_ST_FITTED && fl->shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(fl && fl->radius < 0.045f);
    if (fl) {
        double d[3];
        world_axis(rig.foot_l, fl, d);
        CHECK(d[2] > 0.06 && d[2] > d[0] * 2.0 && d[2] > d[1] * 2.0);
    }

    // 乱序顶点逐位一致
    std::vector<size_t> perm(rig.m.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 202612051ull);
    Mesh sh;
    for (size_t i : perm) sh.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en));
    CHECK(same_prims(rig.ctx.c->model.prims, pr0));
}

// 仅 2 眼骨（fr.has_forward == false）下，放行顶层 BODY_MINOR 2 节前胸对（绝不因 Bust2 拆 4 球、
// 不改 classify 归类、不进候选链），同时拒绝背部 Scapula / 侧向 Armpit，低权重前胸辅助骨双侧对称回滚并回宿主；
// 活跃模拟 Bust 不被拟合；乱序顶点逐位一致；另验证无眼骨时脚趾前向回退（优先级 3）。
TEST(r9a_body_minor_bust_pair_local_forward_and_rollback) {
    struct CsrMesh {
        std::vector<double> pos;
        std::vector<uint32_t> off{0}, wb;
        std::vector<float> w;
        void add1(double x, double y, double z, uint32_t b) {
            pos.push_back(x);
            pos.push_back(y);
            pos.push_back(z);
            wb.push_back(b);
            w.push_back(1.0f);
            off.push_back(static_cast<uint32_t>(wb.size()));
        }
        void add2(double x, double y, double z, uint32_t b0, float w0, uint32_t b1, float w1) {
            pos.push_back(x);
            pos.push_back(y);
            pos.push_back(z);
            wb.push_back(b0);
            w.push_back(w0);
            wb.push_back(b1);
            w.push_back(w1);
            off.push_back(static_cast<uint32_t>(wb.size()));
        }
        size_t size() const { return pos.size() / 3; }
        MiyuraRigMeshFitInput input() const {
            MiyuraRigMeshFitInput in{};
            in.struct_size = sizeof in;
            in.vertex_count = static_cast<uint32_t>(size());
            in.positions = pos.data();
            in.weight_offsets = off.data();
            in.weight_bones = wb.data();
            in.weights = w.data();
            return in;
        }
    };

    auto run_scenario = [&](bool two_eyes_mode) {
        rs::Ctx ctx;
        rs::Synth syn;
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));

        const int hips = syn.add("Hips", -1, 0.0, 0.90, 0.0, 0.0, 0.92, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int spine = syn.add("Spine", hips, 0.0, 0.96, 0.0, 0.0, 1.18, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int uchest = syn.add("UpperChest", spine, 0.0, 1.18, 0.0, 0.0, 1.36, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int neck = syn.add("Neck", uchest, 0.0, 1.38, 0.0, 0.0, 1.46, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int head = syn.add("Head", neck, 0.0, 1.46, 0.0, 0.0, 1.66, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int uleg_l = syn.add("UpperLeg_L", hips, +0.09, 0.88, 0.0, +0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int lleg_l = syn.add("LowerLeg_L", uleg_l, +0.09, 0.48, 0.0, +0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int foot_l = syn.add("Foot_L", lleg_l, +0.09, 0.08, 0.0, +0.09, 0.02, +0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int toe_l = syn.add("Toe_L", foot_l, +0.09, 0.02, +0.12, +0.09, 0.02, +0.18, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int uleg_r = syn.add("UpperLeg_R", hips, -0.09, 0.88, 0.0, -0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int lleg_r = syn.add("LowerLeg_R", uleg_r, -0.09, 0.48, 0.0, -0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int foot_r = syn.add("Foot_R", lleg_r, -0.09, 0.08, 0.0, -0.09, 0.02, +0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int toe_r = syn.add("Toe_R", foot_r, -0.09, 0.02, +0.12, -0.09, 0.02, +0.18, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int uarm_l = syn.add("UpperArm_L", uchest, +0.16, 1.35, 0.0, +0.42, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hand_l = syn.add("Hand_L", uarm_l, +0.42, 1.35, 0.0, +0.62, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int uarm_r = syn.add("UpperArm_R", uchest, -0.16, 1.35, 0.0, -0.42, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
        const int hand_r = syn.add("Hand_R", uarm_r, -0.42, 1.35, 0.0, -0.62, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);

        int eye_l = -1, eye_r = -1;
        if (two_eyes_mode) {
            // 仅 2 根眼骨（无嘴骨）：classify_skeleton 要求 face_minor >= 3，故 fr.has_forward 严格为 false
            eye_l = syn.add("FaceEye_L", head, +0.03, 1.56, +0.08, +0.03, 1.56, +0.10, MIYURA_RIG_BONE_HAS_ANIMATION);
            eye_r = syn.add("FaceEye_R", head, -0.03, 1.56, +0.08, -0.03, 1.56, +0.10, MIYURA_RIG_BONE_HAS_ANIMATION);
        }

        // 2 节前胸骨（VRoid 风格）：混权 UpperChest 0.48 + Bust1 0.52 -> classify 归 BODY_MINOR
        const int bust1_l = syn.add("ChestNode_L1", uchest, +0.065, 1.24, +0.075, +0.065, 1.24, +0.115);
        const int bust2_l = syn.add("ChestNode_L2", bust1_l, +0.065, 1.24, +0.115, +0.065, 1.24, +0.140);
        const int bust1_r = syn.add("ChestNode_R1", uchest, -0.065, 1.24, +0.075, -0.065, 1.24, +0.115);
        const int bust2_r = syn.add("ChestNode_R2", bust1_r, -0.065, 1.24, +0.115, -0.065, 1.24, +0.140);
        // 对称背部肩胛骨（fwd < 0）
        const int scap_l = syn.add("BackBlade_L", uchest, +0.070, 1.28, -0.070, +0.070, 1.28, -0.095);
        const int scap_r = syn.add("BackBlade_R", uchest, -0.070, 1.28, -0.070, -0.070, 1.28, -0.095);
        // 对称侧向腋下骨（fwd = 0 <= 0.01 H）
        const int pit_l = syn.add("SidePit_L", uchest, +0.110, 1.30, 0.0, +0.125, 1.28, 0.0);
        const int pit_r = syn.add("SidePit_R", uchest, -0.110, 1.30, 0.0, -0.125, 1.28, 0.0);
        // 低权重前胸辅助骨对（一侧 14 主顶点、另一侧仅 6 主顶点 < min_vertices=12 -> 触发双侧对称回滚）
        const int pec_l = syn.add("RibAux_L", uchest, +0.055, 1.15, +0.060, +0.055, 1.15, +0.080);
        const int pec_r = syn.add("RibAux_R", uchest, -0.055, 1.15, +0.060, -0.055, 1.15, +0.080);

        // 后发链
        const double dn[3] = {0.0, -1.0, 0.0};
        double hh[3] = {0.0, 1.56, -0.11};
        int hp = head, hair_root = -1;
        for (int k = 0; k < 4; ++k) {
            hp = syn.add_dir(("BackHair_" + std::to_string(k)).c_str(), hp, hh, dn, 0.08);
            if (k == 0) hair_root = hp;
            hh[1] -= 0.08;
        }
        ctx.skeleton(syn);

        CsrMesh cm;
        auto add_cyl = [&](int bone, double cx, double cz, double y0, double y1, double r, int slices, int ring) {
            for (int s = 0; s < slices; ++s) {
                const double y = y0 + (y1 - y0) * static_cast<double>(s) / static_cast<double>(slices - 1);
                for (int k = 0; k < ring; ++k) {
                    const double a = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(ring);
                    cm.add1(cx + r * std::cos(a), y, cz + r * std::sin(a), static_cast<uint32_t>(bone));
                }
            }
        };
        auto add_sph_mix = [&](int bone, int host, float wb0, float wh, const double c[3], double r, int n) {
            const double ga = kPi * (3.0 - std::sqrt(5.0));
            for (int i = 0; i < n; ++i) {
                const double y = 1.0 - 2.0 * (static_cast<double>(i) + 0.5) / static_cast<double>(n);
                const double rr = std::sqrt(std::max(0.0, 1.0 - y * y));
                const double a = ga * static_cast<double>(i);
                const double px = c[0] + r * rr * std::cos(a), py = c[1] + r * y, pz = c[2] + r * rr * std::sin(a);
                if (host >= 0) cm.add2(px, py, pz, static_cast<uint32_t>(bone), wb0, static_cast<uint32_t>(host), wh);
                else cm.add1(px, py, pz, static_cast<uint32_t>(bone));
            }
        };
        add_cyl(hips, 0.0, 0.0, 0.80, 0.96, 0.10, 8, 16);
        add_cyl(spine, 0.0, 0.0, 0.96, 1.18, 0.08, 8, 16);
        const uint32_t uchest_own = 8u * 16u;
        add_cyl(uchest, 0.0, 0.0, 1.18, 1.38, 0.09, 8, 16);
        add_cyl(neck, 0.0, 0.0, 1.38, 1.46, 0.04, 4, 12);
        const double hc[3] = {0.0, 1.56, 0.0};
        add_sph_mix(head, -1, 1.0f, 0.0f, hc, 0.10, 200);
        if (two_eyes_mode) {
            const double el[3] = {+0.03, 1.56, +0.08}, er[3] = {-0.03, 1.56, +0.08};
            add_sph_mix(eye_l, head, 0.4f, 0.6f, el, 0.01, 14);
            add_sph_mix(eye_r, head, 0.4f, 0.6f, er, 0.01, 14);
        }
        add_cyl(uleg_l, +0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
        add_cyl(lleg_l, +0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
        add_cyl(foot_l, +0.09, +0.05, 0.00, 0.08, 0.04, 4, 8);
        add_cyl(toe_l, +0.09, +0.15, 0.00, 0.04, 0.02, 4, 8);
        add_cyl(uleg_r, -0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
        add_cyl(lleg_r, -0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
        add_cyl(foot_r, -0.09, +0.05, 0.00, 0.08, 0.04, 4, 8);
        add_cyl(toe_r, -0.09, +0.15, 0.00, 0.04, 0.02, 4, 8);
        for (int s = 0; s < 8; ++s) {
            const double x = 0.16 + 0.26 * s / 7.0;
            for (int k = 0; k < 12; ++k) {
                const double a = 2.0 * kPi * k / 12.0;
                cm.add1(x, 1.35 + 0.04 * std::cos(a), 0.04 * std::sin(a), static_cast<uint32_t>(uarm_l));
                cm.add1(-x, 1.35 + 0.04 * std::cos(a), 0.04 * std::sin(a), static_cast<uint32_t>(uarm_r));
            }
        }
        for (int s = 0; s < 6; ++s) {
            const double x = 0.42 + 0.20 * s / 5.0;
            for (int k = 0; k < 12; ++k) {
                const double a = 2.0 * kPi * k / 12.0;
                cm.add1(x, 1.35 + 0.03 * std::cos(a), 0.03 * std::sin(a), static_cast<uint32_t>(hand_l));
                cm.add1(-x, 1.35 + 0.03 * std::cos(a), 0.03 * std::sin(a), static_cast<uint32_t>(hand_r));
            }
        }
        add_cyl(hair_root, 0.0, -0.11, 1.24, 1.56, 0.015, 6, 8);

        // Bust1/Bust2 混权（0.52 主骨 / 0.48 UpperChest）：bodyfrac = 0.48 >= 0.45，质心偏移 < 0.06 H -> BODY_MINOR
        const double bl1[3] = {+0.065, 1.24, +0.095}, br1[3] = {-0.065, 1.24, +0.095};
        const double bl2[3] = {+0.065, 1.24, +0.125}, br2[3] = {-0.065, 1.24, +0.125};
        add_sph_mix(bust1_l, uchest, 0.52f, 0.48f, bl1, 0.045, 45);
        add_sph_mix(bust2_l, uchest, 0.52f, 0.48f, bl2, 0.030, 15);
        add_sph_mix(bust1_r, uchest, 0.52f, 0.48f, br1, 0.045, 45);
        add_sph_mix(bust2_r, uchest, 0.52f, 0.48f, br2, 0.030, 15);

        // 背部肩胛（各 20 顶点）、侧向腋窝（各 20 顶点）、低权重前胸辅助骨（左 14、右 6 顶点）
        const double sl[3] = {+0.070, 1.28, -0.075}, sr[3] = {-0.070, 1.28, -0.075};
        const double pl[3] = {+0.110, 1.30, 0.0}, pr[3] = {-0.110, 1.30, 0.0};
        const double rl[3] = {+0.055, 1.15, +0.065}, rr[3] = {-0.055, 1.15, +0.065};
        add_sph_mix(scap_l, uchest, 0.52f, 0.48f, sl, 0.020, 20);
        add_sph_mix(scap_r, uchest, 0.52f, 0.48f, sr, 0.020, 20);
        add_sph_mix(pit_l, uchest, 0.52f, 0.48f, pl, 0.020, 20);
        add_sph_mix(pit_r, uchest, 0.52f, 0.48f, pr, 0.020, 20);
        add_sph_mix(pec_l, uchest, 0.52f, 0.48f, rl, 0.015, 14);
        add_sph_mix(pec_r, uchest, 0.52f, 0.48f, rr, 0.015, 6);

        const MiyuraRigMeshFitInput in = cm.input();
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_skin(ctx.c, &in, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_suggest_candidates(ctx.c) == MIYURA_RIG_OK);
        const BoneClassification& bc = ctx.c->model.bone_class;
        const BodyFrame& fr = ctx.c->model.frame;
        CHECK(bc.valid && fr.human);
        CHECK(!fr.has_forward);  // 2 眼骨或 0 眼骨下 classify 的 fr.has_forward 严格保持 false
        for (int b : {bust1_l, bust2_l, bust1_r, bust2_r, scap_l, scap_r, pit_l, pit_r, pec_l, pec_r}) {
            CHECK(bc.cls[static_cast<size_t>(b)] == BONE_CLASS_BODY_MINOR);
            MiyuraRigSuggestion sg{};
            sg.struct_size = sizeof sg;
            CHECK(miyura_rig_get_suggestion(ctx.c, static_cast<uint32_t>(b), &sg) == MIYURA_RIG_OK && !sg.suggested);
        }

        ctx.accept_suggestions();
        ctx.discover_group();
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

        const auto en = entries_of(ctx.c);
        const std::vector<Prim> pr0 = ctx.c->model.prims;
        // 精准产出 2 个前胸球（bust1_l/r 各吃 60 顶点），绝不因 bust2 拆出 4 个球
        const auto* bl = find_entry(en, static_cast<uint32_t>(bust1_l));
        const auto* br = find_entry(en, static_cast<uint32_t>(bust1_r));
        CHECK(bl && bl->status == MIYURA_RIG_MESHFIT_ST_FITTED && bl->shape == MIYURA_RIG_SHAPE_SPHERE && bl->vertex_count == 60u);
        CHECK(br && br->status == MIYURA_RIG_MESHFIT_ST_FITTED && br->shape == MIYURA_RIG_SHAPE_SPHERE && br->vertex_count == 60u);
        CHECK(find_entry(en, static_cast<uint32_t>(bust2_l)) == nullptr);
        CHECK(find_entry(en, static_cast<uint32_t>(bust2_r)) == nullptr);
        // 背部肩胛 / 侧向腋窝 / 低权重前胸辅助骨：0 误拆且不产生 SKIPPED_FEW
        for (int b : {scap_l, scap_r, pit_l, pit_r, pec_l, pec_r}) CHECK(find_entry(en, static_cast<uint32_t>(b)) == nullptr);
        // UpperChest 收到自身 + 背部 40 + 腋窝 40 + 回滚的前胸辅助骨 20 = uchest_own + 100，不含 Bust 120 顶点
        const auto* uc = find_entry(en, static_cast<uint32_t>(uchest));
        CHECK(uc && uc->vertex_count == uchest_own + 40u + 40u + 20u);

        // 乱序 CSR 顶点逐位一致
        std::vector<size_t> perm(cm.size());
        for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle_idx(perm, two_eyes_mode ? 202612052ull : 202612053ull);
        CsrMesh sh;
        for (size_t idx : perm) {
            sh.pos.push_back(cm.pos[3 * idx]);
            sh.pos.push_back(cm.pos[3 * idx + 1]);
            sh.pos.push_back(cm.pos[3 * idx + 2]);
            for (uint32_t k = cm.off[idx]; k < cm.off[idx + 1]; ++k) {
                sh.wb.push_back(cm.wb[k]);
                sh.w.push_back(cm.w[k]);
            }
            sh.off.push_back(static_cast<uint32_t>(sh.wb.size()));
        }
        const MiyuraRigMeshFitInput in2 = sh.input();
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(same_entries(entries_of(ctx.c), en));
        CHECK(same_prims(ctx.c->model.prims, pr0));

        // 对照：手动将 Bust1 纳入活跃模拟链后，不再被身体拟合
        ctx.candidates({static_cast<uint32_t>(bust1_l), static_cast<uint32_t>(bust2_l),
                        static_cast<uint32_t>(bust1_r), static_cast<uint32_t>(bust2_r)});
        ctx.discover_group();
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
        const auto en_act = entries_of(ctx.c);
        CHECK(find_entry(en_act, static_cast<uint32_t>(bust1_l)) == nullptr);
        CHECK(find_entry(en_act, static_cast<uint32_t>(bust1_r)) == nullptr);
    };

    run_scenario(true);   // 2 眼骨局部前向推演（优先级 2）
    run_scenario(false);  // 无眼骨脚趾局部前向推演（优先级 3）
}

// 扁宽躯干横向胶囊：5-95% 抗前襟/领口离群点（2-98% X/Z ≈ 1.336 仍稳定横向），
// 圆柱 Spine 与近球退化 Hips（L_lat <= 0.10 * lat.r）不误切；乱序顶点逐位一致。
TEST(r9b_wide_flat_torso_outlier_resilience_and_degenerate_guard) {
    R23Rig rig(false, false, false);
    // 重建 UpperChest 与 Hips 点云：
    // 1) UpperChest：主体为扁宽椭柱（X=289 mm, Y=160 mm, Z=192 mm，5-95% X/Z ≈ 1.50 > 1.25），
    //    并在前后追加 3% 的前襟/领口尾端离群点把 2-98% Z 跨度拉宽至 216.6 mm（使 2-98% X/Z ≈ 1.336 < 旧阈值 1.35）。
    // 2) Hips：近球微扁块（X=214 mm, Y=166 mm, Z=166 mm -> X/Z=1.29 > 1.25, X/Y=1.29 > 1.20，但横截面半径 ~0.105 m 致 L_lat <= 0.10 * lat.r），
    //    验证退化/收益双守卫拒绝准退化微胶囊。
    Mesh m2;
    for (size_t i = 0; i < rig.m.size(); ++i) {
        if (rig.m.bone[i] == static_cast<uint32_t>(rig.uchest) || rig.m.bone[i] == static_cast<uint32_t>(rig.hips))
            continue;
        m2.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
    }
    // UpperChest 主体 200 顶点 + 6 个前襟离群顶点（3% 尾端，恰好影响 2-98% 而被 5-95% 滤除）
    for (int ix = -4; ix <= 4; ++ix)
        for (int iy = -2; iy <= 2; ++iy)
            for (int iz = -2; iz <= 2; ++iz) {
                const double ux = ix / 4.0, uy = iy / 2.0, uz = iz / 2.0;
                if (std::fabs(ux) < 0.99 && std::fabs(uy) < 0.99 && std::fabs(uz) < 0.99) continue;
                m2.add(0.1445 * ux, 1.27 + 0.080 * uy, 0.096 * uz, static_cast<uint32_t>(rig.uchest));
            }
    for (int k = 0; k < 6; ++k) {
        const double sg = (k % 2 == 0) ? 1.0 : -1.0;
        m2.add(0.01 * (k - 2.5), 1.24, sg * 0.1083, static_cast<uint32_t>(rig.uchest));
    }
    // Hips：微扁近球盒（208 x 160 x 160 mm -> span_x/span_z = span_x/span_y = 1.30 > 1.25；
    // 横向 75% 半径 lat.r = 0.100 m -> L_lat = 0.008 m <= 0.10 * lat.r = 0.010 m，精准命中 退化守卫）
    const double xs5[5] = {-0.104, -0.052, 0.0, +0.052, +0.104};
    for (int ix = 0; ix < 5; ++ix) {
        for (int sy : {-1, 1})
            for (int sz : {-1, 1}) {
                m2.add(xs5[ix], 0.88 + sy * 0.080, sz * 0.060, static_cast<uint32_t>(rig.hips));  // r_yz = 0.100
                m2.add(xs5[ix], 0.88 + sy * 0.060, sz * 0.080, static_cast<uint32_t>(rig.hips));  // r_yz = 0.100
            }
        m2.add(xs5[ix], 0.88 + 0.080, +0.080, static_cast<uint32_t>(rig.hips));  // r_yz = 0.1131（仅 10/50 占 20%，不抬高 q75）
        m2.add(xs5[ix], 0.88 - 0.080, -0.080, static_cast<uint32_t>(rig.hips));
    }

    const MiyuraRigMeshFitInput in = prim_input(m2);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    rig.ctx.accept_suggestions();
    rig.ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto en = entries_of(rig.ctx.c);
    const std::vector<Prim> pr0 = rig.ctx.c->model.prims;

    auto world_axis = [&](int b, const MiyuraRigMeshFitEntry* fe, double d[3]) {
        const float* M = rig.ctx.c->model.skel.bones[static_cast<size_t>(b)].rest;
        auto to_w = [&](const float p[3], double o[3]) {
            for (int r = 0; r < 3; ++r)
                o[r] = static_cast<double>(M[4 * r]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                       static_cast<double>(M[4 * r + 2]) * p[2] + M[4 * r + 3];
        };
        double a[3], b2[3];
        to_w(fe->point_a, a);
        to_w(fe->point_b, b2);
        for (int k = 0; k < 3; ++k) d[k] = std::fabs(b2[k] - a[k]);
    };

    // UpperChest 即使 2-98% 被前襟离群点拉低至 1.336，仍稳定产出横向 CAPSULE
    const auto* uc = find_entry(en, static_cast<uint32_t>(rig.uchest));
    CHECK(uc && uc->status == MIYURA_RIG_MESHFIT_ST_FITTED && uc->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (uc) {
        double d[3];
        world_axis(rig.uchest, uc, d);
        CHECK(d[0] > 0.04 && d[0] > d[1] * 3.0 && d[0] > d[2] * 3.0);
    }
    // 圆柱 Spine 保持纵向 CAPSULE
    const auto* sp = find_entry(en, static_cast<uint32_t>(rig.spine));
    CHECK(sp && sp->status == MIYURA_RIG_MESHFIT_ST_FITTED && sp->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (sp) {
        double d[3];
        world_axis(rig.spine, sp, d);
        CHECK(d[1] > d[0] * 3.0);
    }
    // 微扁近球 Hips 命中退化守卫（L_lat <= 0.10 * lat.r），绝不切为横向微胶囊
    const auto* hp = find_entry(en, static_cast<uint32_t>(rig.hips));
    CHECK(hp && hp->status == MIYURA_RIG_MESHFIT_ST_FITTED);
    if (hp && hp->shape == MIYURA_RIG_SHAPE_CAPSULE) {
        double d[3];
        world_axis(rig.hips, hp, d);
        CHECK(d[0] < 1e-4);
    }

    // 乱序顶点逐位一致
    std::vector<size_t> perm(m2.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 202612054ull);
    Mesh sh;
    for (size_t i : perm) sh.add(m2.pos[3 * i], m2.pos[3 * i + 1], m2.pos[3 * i + 2], m2.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en));
    CHECK(same_prims(rig.ctx.c->model.prims, pr0));
}

// 串行 1 对 1 肢体关节端点桥接与对称性：VRoid 尺寸肩-上臂消凹腰、躯干枢纽不探伸、
// 左右严格镜像对称、未蒙皮大空洞骨不误桥接、乱序顶点逐位一致。
TEST(r11_serial_limb_joint_bridging_symmetry_and_void_guard) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));

    const int hips = syn.add("Hips", -1, 0.0, 0.90, 0.0, 0.0, 0.92, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int spine = syn.add("Spine", hips, 0.0, 0.96, 0.0, 0.0, 1.18, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int uchest = syn.add("UpperChest", spine, 0.0, 1.18, 0.0, 0.0, 1.36, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int neck = syn.add("Neck", uchest, 0.0, 1.38, 0.0, 0.0, 1.46, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int head = syn.add("Head", neck, 0.0, 1.46, 0.0, 0.0, 1.66, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);

    // VRoid 尺寸肩-上臂-前臂-手：Shoulder 长 L_c = 82 mm (x: 0.040 -> 0.122)，UpperArm 长 240 mm (0.122 -> 0.362)
    const int sh_l = syn.add("Shoulder_L", uchest, +0.040, 1.35, 0.0, +0.122, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int uarm_l = syn.add("UpperArm_L", sh_l, +0.122, 1.35, 0.0, +0.362, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int larm_l = syn.add("LowerArm_L", uarm_l, +0.362, 1.35, 0.0, +0.602, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hand_l = syn.add("Hand_L", larm_l, +0.602, 1.35, 0.0, +0.722, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int sh_r = syn.add("Shoulder_R", uchest, -0.040, 1.35, 0.0, -0.122, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int uarm_r = syn.add("UpperArm_R", sh_r, -0.122, 1.35, 0.0, -0.362, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int larm_r = syn.add("LowerArm_R", uarm_r, -0.362, 1.35, 0.0, -0.602, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int hand_r = syn.add("Hand_R", larm_r, -0.602, 1.35, 0.0, -0.722, 1.35, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);

    // 双腿：UpperLeg 近端连多子枢纽 Hips（不得向 Hips 探伸），远端连 LowerLeg（正常桥接膝盖）
    const int uleg_l = syn.add("UpperLeg_L", hips, +0.09, 0.88, 0.0, +0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int lleg_l = syn.add("LowerLeg_L", uleg_l, +0.09, 0.48, 0.0, +0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int foot_l = syn.add("Foot_L", lleg_l, +0.09, 0.08, 0.0, +0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int uleg_r = syn.add("UpperLeg_R", hips, -0.09, 0.88, 0.0, -0.09, 0.48, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int lleg_r = syn.add("LowerLeg_R", uleg_r, -0.09, 0.48, 0.0, -0.09, 0.08, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    const int foot_r = syn.add("Foot_R", lleg_r, -0.09, 0.08, 0.0, -0.09, 0.0, 0.12, MIYURA_RIG_BONE_HAS_ANIMATION);

    ctx.skeleton(syn);

    Mesh m;
    auto add_cyl_x = [&](int bone, double x0, double x1, double yc, double zc, double r, int slices, int ring) {
        for (int s = 0; s < slices; ++s) {
            const double x = x0 + (x1 - x0) * static_cast<double>(s) / static_cast<double>(slices - 1);
            for (int k = 0; k < ring; ++k) {
                const double a = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(ring);
                m.add(x, yc + r * std::cos(a), zc + r * std::sin(a), static_cast<uint32_t>(bone));
            }
        }
    };
    add_cylinder(m, static_cast<uint32_t>(hips), 0.0, 0.0, 0.80, 0.96, 0.10, 8, 16);
    add_cylinder(m, static_cast<uint32_t>(spine), 0.0, 0.0, 0.96, 1.18, 0.08, 8, 16);
    add_cylinder(m, static_cast<uint32_t>(uchest), 0.0, 0.0, 1.18, 1.38, 0.09, 8, 16);
    add_cylinder(m, static_cast<uint32_t>(neck), 0.0, 0.0, 1.38, 1.46, 0.04, 4, 12);
    const double hc[3] = {0.0, 1.56, 0.0};
    add_sphere(m, static_cast<uint32_t>(head), hc, 0.10, 200);
    // Shoulder：u ∈ [-0.010, +0.082]，r = 0.0437 m -> 未桥接时 a_u = +0.0337, b_u = +0.0383（仅 4.6 mm 短囊）
    add_cyl_x(sh_l, +0.030, +0.122, 1.35, 0.0, 0.0437, 8, 16);
    add_cyl_x(sh_r, -0.122, -0.030, 1.35, 0.0, 0.0437, 8, 16);
    // UpperArm：u ∈ [+0.036, +0.240]，r = 0.0518 m -> 未桥接时 a_u = +0.0878（距肩峰近 9 cm 凹腰）
    add_cyl_x(uarm_l, +0.158, +0.362, 1.35, 0.0, 0.0518, 10, 16);
    add_cyl_x(uarm_r, -0.362, -0.158, 1.35, 0.0, 0.0518, 10, 16);
    // LowerArm：对称普通前臂
    add_cyl_x(larm_l, +0.362, +0.602, 1.35, 0.0, 0.036, 8, 12);
    add_cyl_x(larm_r, -0.602, -0.362, 1.35, 0.0, 0.036, 8, 12);
    add_cyl_x(hand_l, +0.602, +0.722, 1.35, 0.0, 0.030, 6, 12);
    add_cyl_x(hand_r, -0.722, -0.602, 1.35, 0.0, 0.030, 6, 12);
    // UpperLeg_L：起点在 y = 0.85（u_lo = +0.03），近端连 Hips 枢纽不探伸（a_u 仍维持 u_lo + r = 0.09 m，y = 0.79）
    // LowerLeg_L：远端仅蒙皮到 y = 0.25（距 Foot_L y=0.08 有 0.17 m >> 1.5 * 0.045 = 0.0675 m 未蒙皮大空洞）-> 守卫拦截不误桥接
    add_cylinder(m, static_cast<uint32_t>(uleg_l), +0.09, 0.0, 0.48, 0.85, 0.060, 10, 16);
    add_cylinder(m, static_cast<uint32_t>(lleg_l), +0.09, 0.0, 0.25, 0.48, 0.045, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(foot_l), +0.09, +0.05, 0.00, 0.08, 0.040, 4, 8);
    add_cylinder(m, static_cast<uint32_t>(uleg_r), -0.09, 0.0, 0.48, 0.85, 0.060, 10, 16);
    add_cylinder(m, static_cast<uint32_t>(lleg_r), -0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
    add_cylinder(m, static_cast<uint32_t>(foot_r), -0.09, +0.05, 0.00, 0.08, 0.040, 4, 8);

    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(ctx.c, &in, &e) == MIYURA_RIG_OK);
    ctx.accept_suggestions();
    ctx.discover_group();
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);

    const auto en = entries_of(ctx.c);
    const std::vector<Prim> pr0 = ctx.c->model.prims;

    auto to_world = [&](int b, const float p[3], double o[3]) {
        const float* M = ctx.c->model.skel.bones[static_cast<size_t>(b)].rest;
        for (int r = 0; r < 3; ++r)
            o[r] = static_cast<double>(M[4 * r]) * p[0] + static_cast<double>(M[4 * r + 1]) * p[1] +
                   static_cast<double>(M[4 * r + 2]) * p[2] + M[4 * r + 3];
    };

    // 1) Shoulder_L：由短囊（前 4.6 mm）桥接延伸至 L_c - 0.25 r，轴长 > 25 mm，且近端不向 UpperChest 探伸
    const auto* e_shl = find_entry(en, static_cast<uint32_t>(sh_l));
    const auto* e_ual = find_entry(en, static_cast<uint32_t>(uarm_l));
    CHECK(e_shl && e_shl->status == MIYURA_RIG_MESHFIT_ST_FITTED && e_shl->shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(e_ual && e_ual->status == MIYURA_RIG_MESHFIT_ST_FITTED && e_ual->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (e_shl && e_ual) {
        double sa[3], sb[3], ua[3], ub[3];
        to_world(sh_l, e_shl->point_a, sa);
        to_world(sh_l, e_shl->point_b, sb);
        to_world(uarm_l, e_ual->point_a, ua);
        to_world(uarm_l, e_ual->point_b, ub);
        const double sh_len = sb[0] - sa[0];
        CHECK(sh_len > 0.025);  // 轴长 > 25 mm（上半身 +6 mm 后 r = 49.7 mm：未桥接退化为球，桥接后 0.092 - 1.25 r ≈ 29.9 mm）
        CHECK(std::fabs(sa[0] - (0.030 + e_shl->radius)) < 2e-3);        // Shoulder 近端（连 UpperChest 枢纽）不探伸
        CHECK(std::fabs(sb[0] - (0.122 - 0.25 * e_shl->radius)) < 2e-3); // Shoulder 远端精确桥接至 L_c - 0.25 r
        // 2) UpperArm_L 近端回调至 0.25 r ≈ 13 mm（肩峰 x = 0.122 处两球重叠覆盖，关节面有效包络 r_waist >= 0.95 r）
        CHECK(std::fabs(ua[0] - (0.122 + 0.25 * e_ual->radius)) < 2e-3);
        const double d_sh = 0.122 - sb[0], d_ua = ua[0] - 0.122;
        const double r_waist_sh = std::sqrt(std::max(0.0, static_cast<double>(e_shl->radius) * e_shl->radius - d_sh * d_sh));
        const double r_waist_ua = std::sqrt(std::max(0.0, static_cast<double>(e_ual->radius) * e_ual->radius - d_ua * d_ua));
        CHECK(r_waist_sh >= 0.95 * e_shl->radius);
        CHECK(r_waist_ua >= 0.95 * e_ual->radius);
        CHECK((ua[0] - sb[0]) < (e_shl->radius + e_ual->radius) * 0.4);  // 两端球心紧密重叠
    }

    // 3) UpperLeg_L 近端连 Hips 枢纽不探伸（y_a = 0.85 - r = 0.79，未拉向 y = 0.88 - 0.25 r = 0.865）
    const auto* e_ull = find_entry(en, static_cast<uint32_t>(uleg_l));
    CHECK(e_ull && e_ull->status == MIYURA_RIG_MESHFIT_ST_FITTED && e_ull->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (e_ull) {
        double la[3], lb[3];
        to_world(uleg_l, e_ull->point_a, la);
        to_world(uleg_l, e_ull->point_b, lb);
        CHECK(std::fabs(la[1] - (0.85 - e_ull->radius)) < 2e-3);         // 近端不向 Hips 探伸
        CHECK(std::fabs(lb[1] - (0.48 + 0.25 * e_ull->radius)) < 2e-3);  // 远端膝盖桥接至 L_c - 0.25 r
    }

    // 4) 未蒙皮大空洞骨 LowerLeg_L（y ∈ [0.25, 0.48]，距脚踝 y=0.08 差 17 cm >> 1.5 r）远端不被误桥接
    const auto* e_lll = find_entry(en, static_cast<uint32_t>(lleg_l));
    CHECK(e_lll && e_lll->status == MIYURA_RIG_MESHFIT_ST_FITTED && e_lll->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (e_lll) {
        double a[3], b2[3];
        to_world(lleg_l, e_lll->point_a, a);
        to_world(lleg_l, e_lll->point_b, b2);
        CHECK(std::fabs(b2[1] - (0.25 + e_lll->radius)) < 2e-3);  // 守卫拦截：停在 u_hi - r，绝不拉向 y = 0.08
    }

    // 5) L / R 严格镜像对称（Shoulder / UpperArm / LowerArm）
    const std::pair<int, int> pairs[3] = {{sh_l, sh_r}, {uarm_l, uarm_r}, {larm_l, larm_r}};
    for (const auto& pr : pairs) {
        const auto* el = find_entry(en, static_cast<uint32_t>(pr.first));
        const auto* er = find_entry(en, static_cast<uint32_t>(pr.second));
        CHECK(el && er && el->shape == er->shape);
        CHECK(el && er && std::fabs(el->radius - er->radius) < 1e-6f);
        if (el && er) {
            double la[3], lb[3], ra[3], rb[3];
            to_world(pr.first, el->point_a, la);
            to_world(pr.first, el->point_b, lb);
            to_world(pr.second, er->point_a, ra);
            to_world(pr.second, er->point_b, rb);
            CHECK(std::fabs(la[0] + ra[0]) < 1e-5 && std::fabs(la[1] - ra[1]) < 1e-5 && std::fabs(la[2] - ra[2]) < 1e-5);
            CHECK(std::fabs(lb[0] + rb[0]) < 1e-5 && std::fabs(lb[1] - rb[1]) < 1e-5 && std::fabs(lb[2] - rb[2]) < 1e-5);
        }
    }

    // 6) 乱序顶点逐位一致
    std::vector<size_t> perm(m.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 202612055ull);
    Mesh sh;
    for (size_t i : perm) sh.add(m.pos[3 * i], m.pos[3 * i + 1], m.pos[3 * i + 2], m.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(ctx.c), en));
    CHECK(same_prims(ctx.c->model.prims, pr0));
}

// radius_margin = +8 mm 精确均匀外扩（胸球仍受 0.085 H 封顶、横向胶囊与 关节桥接无退化、乱序逐位一致）
TEST(r12_radius_margin_expands_caps_bust_and_keeps_r3b_r11_valid) {
    R23Rig rig(false, true, true);
    // 将左胸球放大到 0.135 m（> 0.085 * 1.66 - 0.008 ≈ 0.133 m），验证 +8 mm 后仍精确受 0.085 H 封顶
    Mesh m = rig.m;
    const double big_c[3] = {+0.065, 1.24, +0.105};
    const double big_r_c[3] = {-0.065, 1.24, +0.105};
    Mesh m_cap;
    for (size_t i = 0; i < m.size(); ++i) {
        if (m.bone[i] == static_cast<uint32_t>(rig.bust_l) || m.bone[i] == static_cast<uint32_t>(rig.bust_r)) continue;
        m_cap.add(m.pos[3 * i], m.pos[3 * i + 1], m.pos[3 * i + 2], m.bone[i]);
    }
    add_sphere(m_cap, static_cast<uint32_t>(rig.bust_l), big_c, 0.138, 80);
    add_sphere(m_cap, static_cast<uint32_t>(rig.bust_r), big_r_c, 0.138, 80);

    const MiyuraRigMeshFitInput in = prim_input(m_cap);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_skin(rig.ctx.c, &in, &e) == MIYURA_RIG_OK);
    rig.ctx.candidates({static_cast<uint32_t>(rig.hair_root)});
    rig.ctx.discover_group();
    CHECK(miyura_rig_set_chain_preset(rig.ctx.c, 0, -1) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(rig.ctx.c) == MIYURA_RIG_OK);

    // 基线：默认 radius_margin = 0.0f
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(rig.ctx.c->model.meshfit.last_opts.radius_margin == 0.0f);
    CHECK(rig.ctx.c->model.meshfit.last_opts.radius_quantile == 0.75f);
    const auto en0 = entries_of(rig.ctx.c);

    // 外扩：radius_margin = 0.008f (+8 mm)
    MiyuraRigMeshFitOptions mo = defopt();
    mo.radius_margin = 0.008f;
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, nullptr, &mo, &e) == MIYURA_RIG_OK);
    CHECK(rig.ctx.c->model.meshfit.last_opts.radius_margin == 0.008f);
    const auto en8 = entries_of(rig.ctx.c);
    const std::vector<Prim> pr8 = rig.ctx.c->model.prims;

    // 常规身体骨半径精确递增 +8 mm
    for (int b : {rig.spine, rig.head, rig.uarm_l, rig.larm_l, rig.uleg_l, rig.lleg_l}) {
        const auto* a = find_entry(en0, static_cast<uint32_t>(b));
        const auto* c = find_entry(en8, static_cast<uint32_t>(b));
        CHECK(a && c && a->status == MIYURA_RIG_MESHFIT_ST_FITTED && c->status == MIYURA_RIG_MESHFIT_ST_FITTED);
        if (a && c) CHECK(std::fabs((c->radius - a->radius) - 0.008f) < 1e-5f);
    }
    // UpperChest 仍保持横向 CAPSULE 且半径精确 +8 mm
    const auto* uc0 = find_entry(en0, static_cast<uint32_t>(rig.uchest));
    const auto* uc8 = find_entry(en8, static_cast<uint32_t>(rig.uchest));
    CHECK(uc0 && uc8 && uc8->shape == MIYURA_RIG_SHAPE_CAPSULE);
    if (uc0 && uc8) CHECK(std::fabs((uc8->radius - uc0->radius) - 0.008f) < 1e-5f);
    // Shoulder_L / UpperArm_L 仍为 CAPSULE 无退化
    const auto* sh8 = find_entry(en8, static_cast<uint32_t>(rig.sh_l));
    const auto* ua8 = find_entry(en8, static_cast<uint32_t>(rig.uarm_l));
    CHECK(sh8 && sh8->shape == MIYURA_RIG_SHAPE_CAPSULE);
    CHECK(ua8 && ua8->shape == MIYURA_RIG_SHAPE_CAPSULE);
    // 胸球仍严格受 0.085 * H 封顶
    const double cap = 0.085 * rig.ctx.c->model.frame.H;
    const auto* bl8 = find_entry(en8, static_cast<uint32_t>(rig.bust_l));
    CHECK(bl8 && bl8->status == MIYURA_RIG_MESHFIT_ST_FITTED && bl8->shape == MIYURA_RIG_SHAPE_SPHERE);
    if (bl8) CHECK(bl8->radius <= static_cast<float>(cap) + 1e-6f);

    // 乱序顶点逐位一致
    std::vector<size_t> perm(m_cap.size());
    for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
    shuffle_idx(perm, 202612056ull);
    Mesh sh;
    for (size_t i : perm) sh.add(m_cap.pos[3 * i], m_cap.pos[3 * i + 1], m_cap.pos[3 * i + 2], m_cap.bone[i]);
    const MiyuraRigMeshFitInput in2 = prim_input(sh);
    CHECK(miyura_rig_fit_mesh_colliders(rig.ctx.c, &in2, &mo, &e) == MIYURA_RIG_OK);
    CHECK(same_entries(entries_of(rig.ctx.c), en8));
    CHECK(same_prims(rig.ctx.c->model.prims, pr8));
}

// ------------------------------------------------------------------ 头发穿袖：D2 人形上半身内建基础裕量 + H1 长发 / 马尾 q75 / 28 mm
namespace {

// 人形骨架与蒙皮（全部坐标与半径乘 s）。layout：0 = FBX 式（Hips -> Spine / UpperLeg）；1 = PMX 式（Waist -> UpperBody / LowerBody -> Leg）；
// 2 = 分离腿根（UpperLeg 独立挂根，不经骨盆）；3 = 无腿（非人形对照）。with_bust：上胸挂一对未模拟紧凑胸骨
struct Q507Rig {
    rs::Ctx ctx;
    rs::Synth syn;
    Mesh m;
    int pelvis = -1, lower = -1, spine = -1, uchest = -1, neck = -1, head = -1, hair_root = -1;
    int sh[2] = {-1, -1}, uarm[2] = {-1, -1}, larm[2] = {-1, -1}, hand[2] = {-1, -1};
    int uleg[2] = {-1, -1}, lleg[2] = {-1, -1}, foot[2] = {-1, -1}, bust[2] = {-1, -1};

    Q507Rig(int layout, double s, bool with_bust = false) {
        ctx.conv_identity();
        ctx.load_rules_file();
        ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const uint32_t A = MIYURA_RIG_BONE_HAS_ANIMATION;
        auto add = [&](const std::string& nm, int par, double hx, double hy, double hz, double tx, double ty, double tz, uint32_t f) {
            return syn.add(nm.c_str(), par, s * hx, s * hy, s * hz, s * tx, s * ty, s * tz, f);
        };
        if (layout == 1) {
            pelvis = add("Waist", -1, 0.0, 0.90, 0.0, 0.0, 0.96, 0.0, A);
            spine = add("UpperBody", pelvis, 0.0, 0.96, 0.0, 0.0, 1.18, 0.0, A);
            uchest = add("UpperBody2", spine, 0.0, 1.18, 0.0, 0.0, 1.36, 0.0, A);
            lower = add("LowerBody", pelvis, 0.0, 0.90, 0.0, 0.0, 0.82, 0.0, A);
        } else {
            pelvis = add("Hips", -1, 0.0, 0.90, 0.0, 0.0, 0.92, 0.0, A);
            spine = add("Spine", pelvis, 0.0, 0.96, 0.0, 0.0, 1.18, 0.0, A);
            uchest = add("UpperChest", spine, 0.0, 1.18, 0.0, 0.0, 1.36, 0.0, A);
        }
        neck = add("Neck", uchest, 0.0, 1.38, 0.0, 0.0, 1.46, 0.0, A);
        head = add("Head", neck, 0.0, 1.46, 0.0, 0.0, 1.66, 0.0, A);
        const char* sd[2] = {"_L", "_R"};
        for (int i = 0; i < 2; ++i) {
            const double g = i == 0 ? 1.0 : -1.0;
            if (layout != 3) {
                const int lp = layout == 1 ? lower : (layout == 2 ? -1 : pelvis);
                uleg[i] = add(std::string("UpperLeg") + sd[i], lp, g * 0.09, 0.88, 0.0, g * 0.09, 0.48, 0.0, A);
                lleg[i] = add(std::string("LowerLeg") + sd[i], uleg[i], g * 0.09, 0.48, 0.0, g * 0.09, 0.08, 0.0, A);
                foot[i] = add(std::string("Foot") + sd[i], lleg[i], g * 0.09, 0.08, 0.0, g * 0.09, 0.0, 0.12, A);
            }
            sh[i] = add(std::string("Shoulder") + sd[i], uchest, g * 0.04, 1.35, 0.0, g * 0.16, 1.35, 0.0, A);
            uarm[i] = add(std::string("UpperArm") + sd[i], sh[i], g * 0.16, 1.35, 0.0, g * 0.40, 1.35, 0.0, A);
            larm[i] = add(std::string("LowerArm") + sd[i], uarm[i], g * 0.40, 1.35, 0.0, g * 0.64, 1.35, 0.0, A);
            hand[i] = add(std::string("Hand") + sd[i], larm[i], g * 0.64, 1.35, 0.0, g * 0.76, 1.35, 0.0, A);
        }
        const int eye_l = add("Eye_L", head, +0.03, 1.56, +0.08, +0.03, 1.56, +0.10, A);
        const int eye_r = add("Eye_R", head, -0.03, 1.56, +0.08, -0.03, 1.56, +0.10, A);
        const int mouth = add("Mouth", head, 0.0, 1.51, +0.08, 0.0, 1.50, +0.10, A);
        {
            int hp = head;
            for (int k = 0; k < 4; ++k) {
                const double y = 1.56 - 0.08 * k;
                hp = add("BackHair_" + std::to_string(k), hp, 0.0, y, -0.11, 0.0, y - 0.08, -0.11, 0);
                if (k == 0) hair_root = hp;
            }
        }
        if (with_bust) {
            bust[0] = add("SecChest_L", uchest, +0.065, 1.24, +0.075, +0.065, 1.24, +0.13, 0);
            bust[1] = add("SecChest_R", uchest, -0.065, 1.24, +0.075, -0.065, 1.24, +0.13, 0);
        }
        auto cyl_y = [&](int b, double cx, double cz, double y0, double y1, double r, int rings, int per) {
            add_cylinder(m, static_cast<uint32_t>(b), s * cx, s * cz, s * y0, s * y1, s * r, rings, per);
        };
        auto cyl_x = [&](int b, double x0, double x1, double r, int slices, int ring) {
            for (int q = 0; q < slices; ++q) {
                const double x = x0 + (x1 - x0) * static_cast<double>(q) / static_cast<double>(slices - 1);
                for (int k = 0; k < ring; ++k) {
                    const double a = 2.0 * kPi * static_cast<double>(k) / static_cast<double>(ring);
                    m.add(s * x, s * (1.35 + r * std::cos(a)), s * (r * std::sin(a)), static_cast<uint32_t>(b));
                }
            }
        };
        auto sph = [&](int b, double cx, double cy, double cz, double r, int n) {
            const double c[3] = {s * cx, s * cy, s * cz};
            add_sphere(m, static_cast<uint32_t>(b), c, s * r, n);
        };
        if (layout == 1) {
            cyl_y(pelvis, 0.0, 0.0, 0.90, 0.98, 0.10, 6, 16);
            cyl_y(lower, 0.0, 0.0, 0.80, 0.90, 0.10, 6, 16);
        } else {
            cyl_y(pelvis, 0.0, 0.0, 0.80, 0.96, 0.10, 8, 16);
        }
        cyl_y(spine, 0.0, 0.0, 0.96, 1.20, 0.08, 10, 16);
        cyl_y(uchest, 0.0, 0.0, 1.18, 1.38, 0.09, 8, 16);
        cyl_y(neck, 0.0, 0.0, 1.38, 1.46, 0.04, 4, 12);
        sph(head, 0.0, 1.56, 0.0, 0.10, 220);
        sph(eye_l, +0.03, 1.56, +0.08, 0.01, 14);
        sph(eye_r, -0.03, 1.56, +0.08, 0.01, 14);
        sph(mouth, 0.0, 1.51, +0.08, 0.01, 14);
        for (int i = 0; i < 2; ++i) {
            const double g = i == 0 ? 1.0 : -1.0;
            if (layout != 3) {
                cyl_y(uleg[i], g * 0.09, 0.0, 0.48, 0.88, 0.06, 8, 12);
                cyl_y(lleg[i], g * 0.09, 0.0, 0.08, 0.48, 0.045, 8, 12);
                cyl_y(foot[i], g * 0.09, 0.05, 0.00, 0.08, 0.04, 4, 8);
            }
            cyl_x(sh[i], g * 0.04, g * 0.16, 0.042, 6, 12);
            cyl_x(uarm[i], g * 0.16, g * 0.40, 0.040, 8, 12);
            cyl_x(larm[i], g * 0.40, g * 0.64, 0.036, 8, 12);
            cyl_x(hand[i], g * 0.64, g * 0.76, 0.030, 6, 12);
        }
        cyl_y(hair_root, 0.0, -0.11, 1.24, 1.56, 0.015, 6, 8);
        if (with_bust) {
            sph(bust[0], +0.065, 1.24, +0.105, 0.055, 60);
            sph(bust[1], -0.065, 1.24, +0.105, 0.055, 60);
        }
        ctx.skeleton(syn);
        // 蒙皮 + 骨分类 + 后发链
        const MiyuraRigMeshFitInput in = prim_input(m);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_set_skin(ctx.c, &in, &e) == MIYURA_RIG_OK);
        ctx.candidates({static_cast<uint32_t>(hair_root)});
        ctx.discover_group();
    }
};

struct Q507Fit {
    std::vector<MiyuraRigMeshFitEntry> en;
    std::vector<Prim> prims;
};

Q507Fit q507_fit(Q507Rig& r, const MiyuraRigMeshFitInput* in, const MiyuraRigMeshFitOptions* o) {
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(r.ctx.c, in, o, &e) == MIYURA_RIG_OK);
    return Q507Fit{entries_of(r.ctx.c), r.ctx.c->model.prims};
}

// 已拟合（FITTED）骨的半径；缺失返回 -1
double q507_r(const Q507Fit& f, int bone) {
    const MiyuraRigMeshFitEntry* x = find_entry(f.en, static_cast<uint32_t>(bone));
    return (x && x->status == MIYURA_RIG_MESHFIT_ST_FITTED) ? static_cast<double>(x->radius) : -1.0;
}

}  // namespace

// D2：上半身（躯干脊柱 / 颈 / 头 / 肩臂手 / 胸球）精准 +min(6 mm, 0.005 H)，下半身（骨盆 / 下半身 / 腿 / 脚）与非人形逐位不变
TEST(q0507_upper_body_base_margin_topology_and_lower_untouched) {
    struct Case {
        int layout;
        double s;
    };
    for (const Case cs : {Case{0, 1.0}, Case{1, 1.0}, Case{2, 1.0}, Case{0, 0.5}}) {
        Q507Rig rig(cs.layout, cs.s);
        ModelState& st = rig.ctx.c->model;
        const size_t nb = st.skel.bones.size();
        CHECK(st.bone_class.valid && st.frame.valid && st.frame.human);
        if (!(st.frame.valid && st.frame.human)) continue;
        // in_leg 与 classify_skeleton 腿部识别同源：腿根及子树 = 1；骨盆 / 下半身 / 躯干 / 头 / 臂 = 0
        CHECK(st.frame.in_leg.size() == nb && st.frame.zone.size() == nb);
        if (st.frame.in_leg.size() != nb) continue;
        for (int i = 0; i < 2; ++i)
            for (int b : {rig.uleg[i], rig.lleg[i], rig.foot[i]}) CHECK(st.frame.in_leg[static_cast<size_t>(b)] == 1u);
        for (int b : {rig.pelvis, rig.lower, rig.spine, rig.uchest, rig.neck, rig.head, rig.sh[0], rig.uarm[1], rig.hand[0]})
            if (b >= 0) CHECK(st.frame.in_leg[static_cast<size_t>(b)] == 0u);

        const double mexp = std::min(0.006, 0.005 * st.frame.H);
        if (cs.s == 1.0) CHECK(mexp == 0.006);                  // 正常人形 H >= 1.2 m：精确 6 mm
        else CHECK(st.frame.H < 1.0 && mexp < 0.006 - 1e-3);     // 玩偶 H ≈ 0.83 m：按 0.005 H 平滑收窄

        MiyuraRigMeshFitOptions o8 = defopt();
        o8.radius_margin = 0.008f;
        const Q507Fit d = q507_fit(rig, nullptr, nullptr);  // 默认选项
        CHECK(st.meshfit.last_opts.radius_margin == 0.0f);
        const Q507Fit d8 = q507_fit(rig, nullptr, &o8);
        CHECK(st.meshfit.last_opts.radius_margin == 0.008f);
        // 参照：同一分类与轴向、仅关闭人形标记（D2 / 门禁失效，只移端点不改半径）= 无基础裕量的拟合半径
        st.frame.human = false;
        const Q507Fit ref = q507_fit(rig, nullptr, nullptr);
        const Q507Fit ref8 = q507_fit(rig, nullptr, &o8);
        st.frame.human = true;

        std::vector<int> upper = {rig.spine, rig.uchest, rig.neck, rig.head};
        std::vector<int> lower_b = {rig.pelvis};
        if (rig.lower >= 0) lower_b.push_back(rig.lower);
        for (int i = 0; i < 2; ++i) {
            for (int b : {rig.sh[i], rig.uarm[i], rig.larm[i], rig.hand[i]}) upper.push_back(b);
            for (int b : {rig.uleg[i], rig.lleg[i], rig.foot[i]}) lower_b.push_back(b);
        }
        for (int b : upper) {
            const double rd = q507_r(d, b), rr = q507_r(ref, b), r8 = q507_r(d8, b), rr8 = q507_r(ref8, b);
            if (cs.s < 1.0 && b == rig.neck) {  // 玩偶颈骨长 40 mm < min_bone_length：两次都 SKIPPED_SHORT（与 D2 无关）
                CHECK(rd < 0.0 && rr < 0.0);
                continue;
            }
            CHECK(rd > 0.0 && rr > 0.0 && r8 > 0.0 && rr8 > 0.0);
            CHECK(std::fabs((rd - rr) - mexp) < 2e-6);              // 默认：上半身 +6 mm（玩偶 +0.005 H）
            CHECK(std::fabs((r8 - rr) - (mexp + 0.008)) < 2e-6);    // radius_margin +8 mm 严格可加：+14 mm
            CHECK(std::fabs((rr8 - rr) - 0.008) < 2e-6);
        }
        for (int b : lower_b) {
            const double rd = q507_r(d, b), rr = q507_r(ref, b);
            CHECK(rd > 0.0 && tfw::fbits(static_cast<float>(rd)) == tfw::fbits(static_cast<float>(rr)));  // 下半身 +0 mm 逐位
            CHECK(tfw::fbits(static_cast<float>(q507_r(d8, b))) == tfw::fbits(static_cast<float>(q507_r(ref8, b))));
            CHECK(std::fabs((q507_r(d8, b) - rr) - 0.008) < 2e-6);  // 下半身只有 +8 mm
        }
        // 圆柱蒙皮的绝对值核对（坐标乘 s）：下半身 = 原截面半径，上半身 = 截面半径 + mexp
        CHECK(std::fabs(q507_r(d, rig.uleg[0]) - cs.s * 0.06) < 1e-6 && std::fabs(q507_r(d, rig.lleg[1]) - cs.s * 0.045) < 1e-6);
        CHECK(std::fabs(q507_r(d, rig.spine) - (cs.s * 0.08 + mexp)) < 1e-6);
        CHECK(std::fabs(q507_r(d, rig.uarm[0]) - (cs.s * 0.040 + mexp)) < 1e-6);
        // 左右镜像对称
        const std::pair<int, int> pairs[7] = {{rig.sh[0], rig.sh[1]},     {rig.uarm[0], rig.uarm[1]}, {rig.larm[0], rig.larm[1]},
                                              {rig.hand[0], rig.hand[1]}, {rig.uleg[0], rig.uleg[1]}, {rig.lleg[0], rig.lleg[1]},
                                              {rig.foot[0], rig.foot[1]}};
        for (const auto& pr : pairs) CHECK(std::fabs(q507_r(d, pr.first) - q507_r(d, pr.second)) < 1e-6);
        // 顶点乱序逐位一致
        std::vector<size_t> perm(rig.m.size());
        for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle_idx(perm, 20261206ull + static_cast<uint64_t>(cs.layout));
        Mesh shm;
        for (size_t i : perm) shm.add(rig.m.pos[3 * i], rig.m.pos[3 * i + 1], rig.m.pos[3 * i + 2], rig.m.bone[i]);
        const MiyuraRigMeshFitInput in2 = prim_input(shm);
        const Q507Fit dsh = q507_fit(rig, &in2, nullptr);
        CHECK(same_entries(dsh.en, d.en) && same_prims(dsh.prims, d.prims));
    }

    // 分离腿根兜底：无骨盆分叉点时，骨盆（不高于最高腿根 + 0.03 H）不加，脊柱以上照加
    {
        Q507Rig rig(2, 1.0);
        ModelState& st = rig.ctx.c->model;
        CHECK(st.frame.human && st.skel.bones[static_cast<size_t>(rig.uleg[0])].parent < 0);
        const Q507Fit d = q507_fit(rig, nullptr, nullptr);
        st.frame.human = false;
        const Q507Fit ref = q507_fit(rig, nullptr, nullptr);
        st.frame.human = true;
        CHECK(tfw::fbits(static_cast<float>(q507_r(d, rig.pelvis))) == tfw::fbits(static_cast<float>(q507_r(ref, rig.pelvis))));
        CHECK(std::fabs((q507_r(d, rig.spine) - q507_r(ref, rig.spine)) - 0.006) < 2e-6);
    }

    // 胸球同样叠加（胸球 0.055 m 蒙皮），+8 mm 选项严格可加，且仍受 0.085 H 封顶
    {
        Q507Rig rig(0, 1.0, true);
        const Q507Fit d = q507_fit(rig, nullptr, nullptr);
        MiyuraRigMeshFitOptions o8 = defopt();
        o8.radius_margin = 0.008f;
        const Q507Fit d8 = q507_fit(rig, nullptr, &o8);
        for (int i = 0; i < 2; ++i) {
            const MiyuraRigMeshFitEntry* be = find_entry(d.en, static_cast<uint32_t>(rig.bust[i]));
            CHECK(be && be->status == MIYURA_RIG_MESHFIT_ST_FITTED && be->shape == MIYURA_RIG_SHAPE_SPHERE);
            CHECK(std::fabs(q507_r(d, rig.bust[i]) - (0.055 + 0.006)) < 5e-4);
            CHECK(std::fabs((q507_r(d8, rig.bust[i]) - q507_r(d, rig.bust[i])) - 0.008) < 2e-6);
            CHECK(q507_r(d8, rig.bust[i]) <= 0.085 * rig.ctx.c->model.frame.H + 1e-6);
        }
        CHECK(std::fabs(q507_r(d, rig.bust[0]) - q507_r(d, rig.bust[1])) < 1e-6);
    }

    // 非人形（无腿）：不识别人形，in_leg 为空，半径无基础裕量
    {
        Q507Rig rig(3, 1.0);
        const ModelState& st = rig.ctx.c->model;
        CHECK(!st.frame.human && st.frame.in_leg.empty());
        const Q507Fit d = q507_fit(rig, nullptr, nullptr);
        MiyuraRigMeshFitOptions o8 = defopt();
        o8.radius_margin = 0.008f;
        const Q507Fit d8 = q507_fit(rig, nullptr, &o8);
        for (int b : {rig.spine, rig.uarm[0], rig.larm[1]}) {
            CHECK(q507_r(d, b) > 0.0);
            CHECK(std::fabs((q507_r(d8, b) - q507_r(d, b)) - 0.008) < 2e-6);
        }
        CHECK(std::fabs(q507_r(d, rig.spine) - 0.08) < 1e-6);
        CHECK(std::fabs(q507_r(d, rig.uarm[0]) - 0.040) < 1e-6);
    }
    CHECK(defopt().radius_margin == 0.0f);  // 默认选项语义不变：调用方额外裕量默认 0
}

namespace {

// 绕竖直轴 (x, z) 在高度 y 放一圈截面点：每个 (半径, 个数) 依次排开（点到轴的距离即该半径，与角度无关）
void q507_section(Mesh& m, uint32_t b, double x, double z, double y, std::initializer_list<std::pair<double, int>> prof) {
    int total = 0;
    for (const auto& pr : prof) total += pr.second;
    int i = 0;
    for (const auto& pr : prof)
        for (int k = 0; k < pr.second; ++k, ++i) {
            const double a = 2.0 * kPi * static_cast<double>(i) / static_cast<double>(total);
            m.add(x + pr.first * std::cos(a), y, z + pr.first * std::sin(a), b);
        }
}

// 偏态截面（各 16 点）：A（q50 = 15 mm < q75 = 24 mm）；B（q50 = 30 mm、q75 = 34 mm：22 / 28 mm 上限都会截断）
void q507_prof_a(Mesh& m, uint32_t b, double x, double z, double y) { q507_section(m, b, x, z, y, {{0.010, 6}, {0.015, 4}, {0.024, 6}}); }
void q507_prof_b(Mesh& m, uint32_t b, double x, double z, double y) { q507_section(m, b, x, z, y, {{0.026, 6}, {0.030, 4}, {0.034, 6}}); }

int q507_chain_of_root(const ModelState& st, int root) {
    for (size_t i = 0; i < st.chains.size(); ++i)
        if (!st.chains[i].bones.empty() && st.chains[i].bones.front() == static_cast<uint32_t>(root)) return static_cast<int>(i);
    return -1;
}

}  // namespace

// H1：预设 long_hair / ponytail 的链取最近秩 q75 并截到 [8, 28] mm（构建后 + collision_margin 达 36 / 38 mm）；
// short_hair / skirt / ribbon / accessory / 未分组 / 非同名预设链保持 q50 与 [8, 22] mm；无蒙皮骨沿用前骨、链首回退、顶点乱序逐位一致
TEST(q0507_h1_chain_radii_q75_cap28_by_preset_and_non_hair_unchanged) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const int base = syn.add("Base", -1, 0.0, 1.0, 0.0, 0.0, 1.2, 0.0, MIYURA_RIG_BONE_HAS_ANIMATION);
    constexpr int kChains = 7;
    const char* pnames[kChains] = {"long_hair", "ponytail", "short_hair", "skirt", "ribbon", "accessory", "short_hair"};
    int roots[kChains];
    std::vector<uint32_t> cand;
    Mesh m;
    for (int c = 0; c < kChains; ++c) {
        const double x = -0.3 + 0.1 * c;
        int p = base;
        for (int k = 0; k < 4; ++k) {
            const double y = 0.96 - 0.08 * k;
            p = syn.add(("Q" + std::to_string(c) + "_" + std::to_string(k)).c_str(), p, x, y, 0.0, x, y - 0.08, 0.0);
            if (k == 0) roots[c] = p;
            cand.push_back(static_cast<uint32_t>(p));
            // 骨 0 / 2 无蒙皮；骨 1 = 截面 A；骨 3（末骨）= 截面 B
            if (k == 1) q507_prof_a(m, static_cast<uint32_t>(p), x, 0.0, y - 0.04);
            if (k == 3) q507_prof_b(m, static_cast<uint32_t>(p), x, 0.0, y - 0.04);
        }
    }
    ctx.skeleton(syn);
    ctx.candidates(cand);
    ctx.discover_group();
    ModelState& st = ctx.c->model;
    const PresetSet& ps = ctx.c->presets;
    CHECK(st.chains.size() == static_cast<size_t>(kChains));
    int ci[kChains];
    for (int c = 0; c < kChains; ++c) {
        ci[c] = q507_chain_of_root(st, roots[c]);
        CHECK(ci[c] >= 0 && ps.find(pnames[c]) >= 0);
        if (ci[c] < 0) return;
        CHECK(miyura_rig_set_chain_preset(ctx.c, static_cast<uint32_t>(ci[c]), ps.find(pnames[c])) == MIYURA_RIG_OK);
    }
    CHECK(miyura_rig_group_chains(ctx.c) == MIYURA_RIG_OK);
    for (int c = 0; c < kChains; ++c) {
        const ChainTopo& ch = st.chains[static_cast<size_t>(ci[c])];
        CHECK(ch.skip_reason == MIYURA_RIG_SKIP_NONE && ch.preset_index == ps.find(pnames[c]) && ch.node_count == 5u);
    }

    const MiyuraRigMeshFitInput in = prim_input(m);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(st.prims.empty());  // 链骨蒙皮不拟合身体碰撞体
    auto expect_nodes = [&](int c, double ra, double rb) {
        const ChainTopo& ch = st.chains[static_cast<size_t>(ci[c])];
        CHECK(ch.node_radius.size() == 5u && ch.node_radius_raw == ch.node_radius);
        CHECK(!ch.node_radius_margin_expanded && !ch.node_radius_derived);
        if (ch.node_radius.size() != 5u) return;
        // 节点 0（链首骨无蒙皮 -> 取首个有值骨）、1（骨 1）、2（骨 2 无蒙皮 -> 沿用骨 1）= 截面 A；节点 3（末骨）、4（尾端）= 截面 B
        for (size_t k = 0; k < 3; ++k) CHECK(std::fabs(static_cast<double>(ch.node_radius[k]) - ra) < 1e-6);
        for (size_t k = 3; k < 5; ++k) CHECK(std::fabs(static_cast<double>(ch.node_radius[k]) - rb) < 1e-6);
    };
    expect_nodes(0, 0.024, 0.028);                                    // long_hair：q75，B 截到 28 mm
    expect_nodes(1, 0.024, 0.028);                                    // ponytail
    for (int c = 2; c < kChains; ++c) expect_nodes(c, 0.015, 0.022);  // 非长发：q50，B 截到 22 mm
    // H1 链同时记录 q50 核心截面 node_radius_core（同一套前后回退）；非 H1 链为空
    auto expect_core = [&](int c, bool h1) {
        const ChainTopo& ch = st.chains[static_cast<size_t>(ci[c])];
        if (!h1) {
            CHECK(ch.node_radius_core.empty());
            return;
        }
        CHECK(ch.node_radius_core.size() == 5u);
        if (ch.node_radius_core.size() != 5u) return;
        for (size_t k = 0; k < 3; ++k) CHECK(std::fabs(static_cast<double>(ch.node_radius_core[k]) - 0.015) < 1e-6);
        for (size_t k = 3; k < 5; ++k) CHECK(std::fabs(static_cast<double>(ch.node_radius_core[k]) - 0.022) < 1e-6);
    };
    for (int c = 0; c < kChains; ++c) expect_core(c, c < 2);

    // 构建：节点碰撞半径 = H1 半径 + 预设 collision_margin（long_hair 36 mm、ponytail 38 mm）
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    CHECK(miyura_rig_build_model(ctx.c, &bo, &e) == MIYURA_RIG_OK);
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(ctx.c, &md) == MIYURA_RIG_OK && md && md->chain_count == static_cast<uint32_t>(kChains));
    if (md && md->chain_count == static_cast<uint32_t>(kChains)) {
        auto max_cr = [&](int c) {  // nodes[] 只含非根节点 1..N-1，共 node_count - 1 个
            double mx = 0.0;
            for (uint32_t k = 0; k + 1u < md->chains[ci[c]].node_count; ++k)
                mx = std::max(mx, static_cast<double>(md->chains[ci[c]].nodes[k].collision_radius));
            return mx;
        };
        for (int c = 0; c < kChains; ++c) {  // 无碰撞体：不消解，最大节点碰撞半径 = 截面 B 截断值 + collision_margin
            const double mg = static_cast<double>(ps.presets[static_cast<size_t>(ps.find(pnames[c]))].collision_margin);
            CHECK(std::fabs(max_cr(c) - ((c < 2 ? 0.028 : 0.022) + mg)) < 2e-6);
        }
        CHECK(std::fabs(max_cr(0) - 0.036) < 2e-6 && std::fabs(max_cr(1) - 0.038) < 2e-6);
    }

    // 顶点乱序：各链 node_radius 逐位一致
    std::vector<std::vector<float>> ref_nr(kChains);
    for (int c = 0; c < kChains; ++c) ref_nr[static_cast<size_t>(c)] = st.chains[static_cast<size_t>(ci[c])].node_radius_raw;
    for (uint64_t seed : {11ull, 12ull}) {
        std::vector<size_t> perm(m.size());
        for (size_t i = 0; i < perm.size(); ++i) perm[i] = i;
        shuffle_idx(perm, seed);
        Mesh shm;
        for (size_t i : perm) shm.add(m.pos[3 * i], m.pos[3 * i + 1], m.pos[3 * i + 2], m.bone[i]);
        const MiyuraRigMeshFitInput in2 = prim_input(shm);
        CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
        for (int c = 0; c < kChains; ++c) {
            const std::vector<float>& nr = st.chains[static_cast<size_t>(ci[c])].node_radius;
            CHECK(nr.size() == ref_nr[static_cast<size_t>(c)].size() &&
                  std::memcmp(nr.data(), ref_nr[static_cast<size_t>(c)].data(), nr.size() * sizeof(float)) == 0);
        }
    }

    // 未分组状态（preset_index < 0；公开 ABI 下这类链会被 SKIP，这里直接置内部字段）与非同名预设：一律走 q50 / 22 mm
    st.chains[static_cast<size_t>(ci[6])].preset_index = -1;
    st.chains[static_cast<size_t>(ci[5])].preset_index = ps.find("stiff_accessory");
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    expect_nodes(6, 0.015, 0.022);
    expect_nodes(5, 0.015, 0.022);
    expect_nodes(0, 0.024, 0.028);
    expect_core(6, false);
    expect_core(5, false);
    expect_core(0, true);
    // 由 H1 预设改回非 H1 预设后重拟合：旧 core 被清空，不残留
    st.chains[static_cast<size_t>(ci[0])].preset_index = ps.find("short_hair");
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    expect_nodes(0, 0.015, 0.022);
    expect_core(0, false);
}

// H1 长发链同时面对 MESH_FIT 躯干与非 MESH_FIT 球（模拟 VRM 原生躯干球）：select_colliders 消解后，埋入非 MESH_FIT 球的尾端节点
// 缩回 kFloor = 4 mm，贴近 MESH_FIT 躯干的节点经 消解后对 MESH_FIT 预检归零；重复选择逐位幂等
TEST(q0507_h1_colliders_resolution_non_mf_tail_and_idempotent) {
    rs::Ctx ctx;
    rs::Synth syn;
    ctx.conv_identity();
    ctx.load_rules_file();
    ctx.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
    const uint32_t A = MIYURA_RIG_BONE_HAS_ANIMATION;
    const int torso = syn.add("Torso", -1, 0.0, 0.90, 0.0, 0.0, 1.40, 0.0, A);
    const int neck = syn.add("Neck", torso, 0.0, 1.40, 0.0, 0.0, 1.60, 0.0, A);
    // 非 MESH_FIT 球宿主骨：骨头在链尾端节点下方 30 mm（尾端埋入 50 mm 球内；与球心重合 <= 1 mm 属 overlap_depth 退化约定，不取）
    const int tailbone = syn.add("Tailbone", torso, 0.0, 0.95, -0.13, 0.0, 0.90, -0.13, A);
    std::vector<uint32_t> cand;
    Mesh m;
    add_cylinder(m, static_cast<uint32_t>(torso), 0.0, 0.0, 0.95, 1.35, 0.10, 12, 16);  // MESH_FIT 躯干：r = 0.10，y ∈ [1.05, 1.25]
    {
        int p = neck;
        for (int k = 0; k < 4; ++k) {
            const double y = 1.30 - 0.08 * k;  // 节点 y = 1.30 / 1.22 / 1.14 / 1.06 / 0.98（尾端），z = -0.13：距躯干表面 30 mm
            p = syn.add(("BackHair_" + std::to_string(k)).c_str(), p, 0.0, y, -0.13, 0.0, y - 0.08, -0.13);
            cand.push_back(static_cast<uint32_t>(p));
            q507_prof_b(m, static_cast<uint32_t>(p), 0.0, -0.13, y - 0.04);  // 每骨 q75 = 34 mm -> H1 截到 28 mm
        }
    }
    ctx.skeleton(syn);
    ctx.candidates(cand);
    ctx.discover_group();
    ModelState& st = ctx.c->model;
    const PresetSet& ps = ctx.c->presets;
    CHECK(st.chains.size() == 1u);
    if (st.chains.size() != 1u) return;
    CHECK(miyura_rig_set_chain_preset(ctx.c, 0, ps.find("long_hair")) == MIYURA_RIG_OK);
    CHECK(miyura_rig_group_chains(ctx.c) == MIYURA_RIG_OK);
    CHECK(st.chains[0].preset_index == ps.find("long_hair") && st.chains[0].node_count == 5u);

    // 非 MESH_FIT 球（来源 VRM）：球心 = Tailbone 骨头（尾端节点下方 30 mm），r = 50 mm
    MiyuraRigColliderPrim vp{};
    vp.shape = MIYURA_RIG_SHAPE_SPHERE;
    vp.bone_a = vp.bone_b = static_cast<uint32_t>(tailbone);
    vp.group = MIYURA_RIG_GROUP_UNSPECIFIED;
    vp.source = MIYURA_RIG_COLLIDER_SOURCE_VRM;
    vp.radius = 0.05;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_collider_prims(ctx.c, &vp, 1, &e) == MIYURA_RIG_OK);
    const MiyuraRigMeshFitInput in = prim_input(m);
    CHECK(miyura_rig_fit_mesh_colliders(ctx.c, &in, nullptr, &e) == MIYURA_RIG_OK);
    CHECK(st.prims.size() == 2u);
    if (st.prims.size() != 2u) return;
    CHECK(st.prims[0].source == MIYURA_RIG_COLLIDER_SOURCE_VRM && st.prims[1].source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT);
    CHECK(st.prims[1].bone_a == static_cast<uint32_t>(torso) && std::fabs(st.prims[1].radius - 0.10f) < 1e-5f);
    const ChainTopo& c = st.chains[0];
    CHECK(c.node_radius_raw.size() == 5u);
    for (float r : c.node_radius_raw) CHECK(std::fabs(r - 0.028f) < 1e-6f);  // H1：q75 截到 28 mm
    CHECK(c.node_radius_core.size() == 5u);
    for (float r : c.node_radius_core) CHECK(std::fabs(r - 0.022f) < 1e-6f);  // q50 = 30 mm 截到 22 mm
    const std::vector<float> raw0 = c.node_radius_raw, core0 = c.node_radius_core;

    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
    CHECK(st.sel.size() == 1u && st.sel[0].entries.size() == 2u);
    if (st.sel.size() != 1u || st.sel[0].entries.size() != 2u) return;
    CHECK(st.sel[0].entries[0].status == MIYURA_RIG_SEL_KEPT && st.sel[0].entries[1].status == MIYURA_RIG_SEL_KEPT);
    CHECK(c.node_radius.size() == 5u && c.node_radius_raw == raw0);  // 原值不被消解改写
    if (c.node_radius.size() == 5u) {
        CHECK(c.node_radius[4] == 0.004f);  // 埋入非 MESH_FIT 球的尾端节点：!is_mf 二分到 kFloor
        // 贴近 MESH_FIT 躯干（表面间隙 30 mm）的节点：先退 collision_margin（36 -> < 30 mm），不压到 4 mm
        for (size_t k = 1; k <= 3; ++k) CHECK(c.node_radius[k] > 0.014f && c.node_radius[k] < 0.030f);
    }
    // 预检：MESH_FIT 躯干零重叠；只剩埋入非 MESH_FIT 球的尾端节点（宿主原生球一字节不动）
    for (const PreEntry& pe : st.pre) CHECK(pe.collider == 0u && pe.node == 4u);
    CHECK(st.prims[0].radius == 0.05f && st.prims[1].radius == st.prims[1].fit_radius);

    // 重复选择 + 预检逐位幂等
    const std::vector<float> nr1 = c.node_radius;
    const std::vector<SelEntry> se1 = st.sel[0].entries;
    const size_t npre = st.pre.size();
    for (int rep = 0; rep < 2; ++rep) {
        CHECK(miyura_rig_select_colliders(ctx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(ctx.c, 0, &e) == MIYURA_RIG_OK);
        CHECK(c.node_radius.size() == nr1.size() && std::memcmp(c.node_radius.data(), nr1.data(), nr1.size() * sizeof(float)) == 0);
        CHECK(c.node_radius_raw == raw0 && c.node_radius_core == core0 && st.pre.size() == npre);  // select 不改 core
        CHECK(st.sel[0].entries.size() == se1.size());
        for (size_t i = 0; i < se1.size() && i < st.sel[0].entries.size(); ++i) {
            const SelEntry &a = se1[i], &b = st.sel[0].entries[i];
            CHECK(a.collider == b.collider && a.status == b.status && a.min_node == b.min_node &&
                  tfw::fbits(a.radius_override) == tfw::fbits(b.radius_override) && tfw::fbits(a.distance) == tfw::fbits(b.distance));
        }
    }

    // 阶段 ② r_floor 锚定 q50 核心截面：H1 链 q75 = 28 mm、q50 = 16 mm，静姿距 MESH_FIT 躯干表面 14 mm。
    // 锚定 q75 时 r_floor = 0.65 * 28 = 18.2 mm > 14 mm，会迫使 Stage ③ 削薄躯干；锚定 q50 后 r_floor = 10.4 mm，节点回退到约 13 mm，躯干零缩容。
    {
        rs::Ctx c2;
        rs::Synth s2;
        c2.conv_identity();
        c2.load_rules_file();
        c2.load_presets(rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
        const int t2 = s2.add("Torso", -1, 0.0, 0.90, 0.0, 0.0, 1.40, 0.0, A);
        const int n2 = s2.add("Neck", t2, 0.0, 1.40, 0.0, 0.0, 1.60, 0.0, A);
        std::vector<uint32_t> cand2;
        Mesh m2;
        add_cylinder(m2, static_cast<uint32_t>(t2), 0.0, 0.0, 0.95, 1.35, 0.10, 12, 16);  // MESH_FIT 躯干 r = 0.10，y ∈ [1.05, 1.25]
        int p = n2;
        for (int k = 0; k < 4; ++k) {
            const double y = 1.30 - 0.08 * k;  // z = -0.114：节点 1–3 距躯干表面 14 mm
            p = s2.add(("BackHair_" + std::to_string(k)).c_str(), p, 0.0, y, -0.114, 0.0, y - 0.08, -0.114);
            cand2.push_back(static_cast<uint32_t>(p));
            q507_section(m2, static_cast<uint32_t>(p), 0.0, -0.114, y - 0.04, {{0.010, 6}, {0.016, 4}, {0.030, 6}});  // q50 16 / q75 30 -> 28
        }
        c2.skeleton(s2);
        c2.candidates(cand2);
        c2.discover_group();
        ModelState& st2 = c2.c->model;
        CHECK(st2.chains.size() == 1u);
        if (st2.chains.size() != 1u) return;
        CHECK(miyura_rig_set_chain_preset(c2.c, 0, c2.c->presets.find("long_hair")) == MIYURA_RIG_OK);
        CHECK(miyura_rig_group_chains(c2.c) == MIYURA_RIG_OK);
        const MiyuraRigMeshFitInput in2 = prim_input(m2);
        CHECK(miyura_rig_fit_mesh_colliders(c2.c, &in2, nullptr, &e) == MIYURA_RIG_OK);
        CHECK(st2.prims.size() == 1u && st2.prims[0].source == MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT);
        const ChainTopo& h = st2.chains[0];
        CHECK(h.node_radius_raw.size() == 5u && h.node_radius_core.size() == 5u);
        if (h.node_radius_raw.size() != 5u || h.node_radius_core.size() != 5u || st2.prims.size() != 1u) return;
        for (size_t k = 0; k < 5; ++k)
            CHECK(std::fabs(h.node_radius_raw[k] - 0.028f) < 1e-6f && std::fabs(h.node_radius_core[k] - 0.016f) < 1e-6f);
        const std::vector<float> core2 = h.node_radius_core;

        CHECK(miyura_rig_select_colliders(c2.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(c2.c, 0, &e) == MIYURA_RIG_OK);
        CHECK(st2.sel.size() == 1u && st2.sel[0].entries.size() == 1u);
        if (st2.sel.size() != 1u || st2.sel[0].entries.size() != 1u) return;
        CHECK(st2.sel[0].entries[0].status == MIYURA_RIG_SEL_KEPT);
        CHECK(st2.sel[0].entries[0].radius_override < 0.0f);  // MESH_FIT 躯干零缩容
        CHECK(h.node_radius.size() == 5u);
        if (h.node_radius.size() == 5u)
            for (size_t k = 1; k <= 3; ++k)  // 回退到约 13 mm（间隙 14 mm - kClear），低于旧下限 0.65 * 28 = 18.2 mm
                CHECK(h.node_radius[k] > 0.0125f && h.node_radius[k] < 0.0135f);
        CHECK(st2.pre.empty());  // 对 MESH_FIT 原语预检为 0
        CHECK(st2.prims[0].radius == st2.prims[0].fit_radius);
        const std::vector<float> nr2 = h.node_radius;
        const SelEntry se2 = st2.sel[0].entries[0];
        for (int rep = 0; rep < 2; ++rep) {  // 重复选择逐位幂等
            CHECK(miyura_rig_select_colliders(c2.c, &so, &e) == MIYURA_RIG_OK);
            CHECK(miyura_rig_run_preflight(c2.c, 0, &e) == MIYURA_RIG_OK);
            CHECK(h.node_radius.size() == nr2.size() && std::memcmp(h.node_radius.data(), nr2.data(), nr2.size() * sizeof(float)) == 0);
            CHECK(h.node_radius_core == core2 && st2.pre.empty());
            CHECK(st2.sel[0].entries[0].status == se2.status && st2.sel[0].entries[0].min_node == se2.min_node &&
                  tfw::fbits(st2.sel[0].entries[0].radius_override) == tfw::fbits(se2.radius_override));
        }
        // 对照：core 为空时回到 base（q75）锚定的原逻辑，r_floor = 18.2 mm 迫使 Stage ③ 削薄躯干
        st2.chains[0].node_radius_core.clear();
        CHECK(miyura_rig_select_colliders(c2.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(st2.sel[0].entries[0].radius_override >= 0.0f && st2.sel[0].entries[0].radius_override < st2.prims[0].fit_radius);
        if (h.node_radius.size() == 5u) CHECK(h.node_radius[2] > 0.0180f);
    }
}

TFW_MAIN()
