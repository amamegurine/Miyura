// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 骨架对象缩放（miyura_rig_set_armature_world）的 rig 合成单测，只用 C ABI + 与现有同类测试相同的内部头（context.h，
// 仅用于读取 X4 扩展块与体型分类状态）。全部数据为合成。验收项：
//   验收项 1（s = 0.01 全入口等价性）：
//     arm_scale_equiv_generic_blender / _ue5   第三节入口表：load_skeleton、set_skin + 分类、fit_mesh_colliders（含 mesh_fit_chain_radii）、
//                                              set_collider_prims、set_x4_prims（绑骨 + 世界绑定 + 混合端点）、add_world_collider_prims
//                                              （ref_bone_world 全零走 arm_rest 分支）、会话输出 out_local_quats / out_local_pos（w = 1 / 0.5）
//     arm_scale_equiv_world_up                 第四节 world_up 优先级：派生 / NO_WORLD_UP / 显式覆盖
//     arm_scale_equiv_pmx_blender / _ue5       坑点 2：set_physics_rig 带 / 不带 ref_bone_world（arm_rest 分支）与世界碰撞体
//     arm_scale_fk_error_free_swing            第五节第 2 条：无碰撞自由摆动 max_fk_head_error < 1e-4 m（两组）
//     arm_scale_default_path_equals_identity   坑点 4：s = 1 且不调 set_armature_world 与 set_armature_world(identity) 逐位相同
//   验收项 2（异常拦截与原子性）：
//     arm_scale_modeling_rejections            第三节 3 / 第四节：417 / 402 / 401 / 415 / WRONG_STATE、失败不改状态、NULL 清除、失效规则
//     arm_scale_host_flag_and_input_space      坑点 3：NO_ORTHONORMALIZE + s != 1 -> 400；WORLD 输入 + s != 1 -> 501
//     arm_scale_frame_mismatch_online          第二节：帧级 506 / 417、object_kind = FRAME、frame_index、输出不写、会话不变（逐位）
//     arm_scale_frame_mismatch_bake            bake_offline 第 k 帧失败：0..k-1 已写、k 及之后保持哨兵
//     arm_scale_update_params_topology         热更新 s 变化 -> 504；s 不变成功
//     arm_scale_zero_alloc                     s = 0.01 的 step_online 与失败路径零堆分配
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>
#include <string>
#include <vector>

#if defined(_WIN32)
#  include <malloc.h>
#endif

#include "context.h"
#include "rig_synth.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

// ------------------------------------------------------------------ 全局堆分配计数器（线程局部；与 test_rig_session.cpp 相同做法）
namespace {
thread_local bool g_track_allocs = false;
thread_local size_t g_alloc_count = 0;

void* raw_alloc(size_t sz, size_t align) {
    if (g_track_allocs) ++g_alloc_count;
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
        g_alloc_count = 0;
        g_track_allocs = true;
    }
    ~AllocScope() { g_track_allocs = false; }
    size_t count() const { return g_alloc_count; }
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

using rs::new_err;
using namespace miyura_rig;

namespace {

constexpr double kPi = 3.14159265358979323846;
const uint32_t NONE = MIYURA_RIG_BONE_NONE;

// ------------------------------------------------------------------ 小型向量 / 矩阵工具（double）
struct V3 {
    double v[3];
};
V3 mk(double x, double y, double z) { return V3{{x, y, z}}; }
V3 operator+(const V3& a, const V3& b) { return mk(a.v[0] + b.v[0], a.v[1] + b.v[1], a.v[2] + b.v[2]); }
V3 operator-(const V3& a, const V3& b) { return mk(a.v[0] - b.v[0], a.v[1] - b.v[1], a.v[2] - b.v[2]); }
V3 operator*(const V3& a, double k) { return mk(a.v[0] * k, a.v[1] * k, a.v[2] * k); }
double dot(const V3& a, const V3& b) { return a.v[0] * b.v[0] + a.v[1] * b.v[1] + a.v[2] * b.v[2]; }
V3 cross(const V3& a, const V3& b) {
    return mk(a.v[1] * b.v[2] - a.v[2] * b.v[1], a.v[2] * b.v[0] - a.v[0] * b.v[2], a.v[0] * b.v[1] - a.v[1] * b.v[0]);
}
V3 unit(const V3& a) { return a * (1.0 / std::sqrt(dot(a, a))); }

struct M3 {
    double m[3][3];
};
M3 ident3() { return M3{{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}}; }
M3 mul3(const M3& a, const M3& b) {
    M3 o{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) o.m[r][c] = a.m[r][0] * b.m[0][c] + a.m[r][1] * b.m[1][c] + a.m[r][2] * b.m[2][c];
    return o;
}
M3 tr3(const M3& a) {
    M3 o{};
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) o.m[r][c] = a.m[c][r];
    return o;
}
V3 app3(const M3& a, const V3& v) {
    return mk(a.m[0][0] * v.v[0] + a.m[0][1] * v.v[1] + a.m[0][2] * v.v[2], a.m[1][0] * v.v[0] + a.m[1][1] * v.v[1] + a.m[1][2] * v.v[2],
              a.m[2][0] * v.v[0] + a.m[2][1] * v.v[1] + a.m[2][2] * v.v[2]);
}
M3 scale3(const M3& a, double k) {
    M3 o = a;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) o.m[r][c] *= k;
    return o;
}
// 罗德里格斯旋转：绕单位轴 u 转 th
M3 axis_angle(const V3& u, double th) {
    const double c = std::cos(th), s = std::sin(th), t = 1.0 - c;
    const double x = u.v[0], y = u.v[1], z = u.v[2];
    return M3{{{t * x * x + c, t * x * y - s * z, t * x * z + s * y},
               {t * x * y + s * z, t * y * y + c, t * y * z - s * x},
               {t * x * z - s * y, t * y * z + s * x, t * z * z + c}}};
}
// 绕 X 轴转 +90 度：y -> +z（Blender / UE 常见的“FBX 导入骨架物体”旋转，使骨架局部 +Y 成为世界向上）
const M3 kRx90 = M3{{{1, 0, 0}, {0, 0, -1}, {0, 1, 0}}};

// 行主序 4x4
void m4_make(const M3& R, const V3& t, double o[16]) {
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) o[4 * r + c] = R.m[r][c];
        o[4 * r + 3] = t.v[r];
    }
    o[12] = o[13] = o[14] = 0.0;
    o[15] = 1.0;
}
void m4_mul(const double a[16], const double b[16], double o[16]) {
    double t[16];
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) t[4 * r + c] = a[4 * r] * b[c] + a[4 * r + 1] * b[4 + c] + a[4 * r + 2] * b[8 + c] + a[4 * r + 3] * b[12 + c];
    std::memcpy(o, t, sizeof t);
}

// 宿主输入缓冲：按宿主约定的元素类型 / 矩阵顺序存放
struct Buf {
    bool f64 = false, colmajor = true;
    std::vector<float> f;
    std::vector<double> d;
    Buf() = default;
    explicit Buf(const MiyuraRigHostConvention& hc)
        : f64(hc.element_type == MIYURA_RIG_ELEMENT_FLOAT64), colmajor(hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR) {}
    void push(double x) {
        if (f64) d.push_back(x);
        else f.push_back(static_cast<float>(x));
    }
    void mat(const double m[16]) {  // m 为行主序
        double t[16];
        for (int r = 0; r < 4; ++r)
            for (int c = 0; c < 4; ++c) t[colmajor ? 4 * c + r : 4 * r + c] = m[4 * r + c];
        for (double x : t) push(x);
    }
    void vec(const V3& p) {
        for (double x : p.v) push(x);
    }
    const void* ptr() const { return f64 ? static_cast<const void*>(d.data()) : static_cast<const void*>(f.data()); }
    void set_elem(size_t i, double x) {
        if (f64) d[i] = x;
        else f[i] = static_cast<float>(x);
    }
};

// ------------------------------------------------------------------ 一组“同一物理形体”：宿主约定 + 骨架对象缩放 s
// 世界（宿主）空间：骨架物体 arm_world = T(t) * Rx(90) * Scale(s)；骨架局部坐标 = Rx(-90) * (模型相对世界位移) / s。
// 模型（权威空间，Y 向上，米）在两组里世界位置完全一样，只有骨架局部数值差 1/s。
struct Grp {
    uint32_t preset = MIYURA_RIG_HOST_PRESET_BLENDER;
    uint32_t host_flags = 0;
    V3 origin = mk(0, 0, 0);
    double s = 1.0;
    bool rot = true;         // arm_world 含 Rx(90)
    bool call_arm = true;    // 建模期调 set_armature_world
    uint32_t arm_flags = 0;  // MIYURA_RIG_ARMATURE_WORLD_*
    V3 t_m = mk(0.3, -0.2, 1.1);  // 骨架物体平移（宿主轴、米）
    MiyuraRigHostConvention hc{};
    M3 S{};
    double U = 1.0;
    int axis_comp = 1;  // 宿主骨骼局部的骨段轴分量下标

    void init() {
        hc.struct_size = sizeof hc;
        CHECK(miyura_rig_get_host_preset(preset, &hc) == MIYURA_RIG_OK);
        hc.flags |= host_flags;
        for (int k = 0; k < 3; ++k) hc.reference_origin[k] = origin.v[k];
        for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) S.m[r][c] = hc.axis_map[3 * r + c];
        U = hc.unit_scale;
        axis_comp = static_cast<int>(hc.bone_axis / 2u);
    }
    M3 Rarm() const { return rot ? kRx90 : ident3(); }
    // 宿主长度单位：米 -> 宿主数值
    double host_len(double meters) const { return meters / U; }
    // ref_s > 0（对照组 C 专用）：C 组的骨架局部数值 = “S 组（缩放 ref_s）已按宿主元素类型舍入的数值” * 宿主实际存下的缩放值。
    // 这样两组在权威空间里的输入只差双精度舍入（单次舍入到 float 后几乎总是逐位相同），float32 宿主数据的量化噪声
    // 不会在接触不连续处被放大成假失败；被测的仍然是库对 s 的换算。
    double ref_s = 0.0;
    double quant(double x) const { return hc.element_type == MIYURA_RIG_ELEMENT_FLOAT64 ? x : static_cast<double>(static_cast<float>(x)); }
    double sref() const { return ref_s > 0.0 ? ref_s : s; }
    double s_real() const { return quant(sref()); }
    Grp s_equiv() const {
        Grp x = *this;
        x.s = ref_s;
        x.ref_s = 0.0;
        return x;
    }
    // 骨架局部长度：米 -> 骨架局部数值
    double loc_len(double meters) const {
        const double x = meters / (U * sref());
        return ref_s > 0.0 ? quant(x) * s_real() : x;
    }
    V3 wrel(const V3& m) const { return app3(tr3(S), m) * (1.0 / U); }                 // 相对骨架物体原点的宿主世界偏移
    V3 local(const V3& m) const {                                                       // 骨架局部坐标
        V3 v = app3(tr3(Rarm()), wrel(m)) * (1.0 / sref());
        if (ref_s > 0.0)
            for (double& c : v.v) c = quant(c) * s_real();
        return v;
    }
    V3 local_dir(const V3& dm) const { return app3(tr3(Rarm()), app3(tr3(S), dm)); }
    V3 world(const V3& m) const { return origin + (t_m + app3(tr3(S), m)) * (1.0 / U); }  // 宿主世界坐标（与 s 无关）
    V3 arm_t(int f) const {
        const V3 extra = mk(0.002 * f, 0.0, 0.004 * std::sin(0.3 * f));
        return origin + (t_m + extra) * (1.0 / U);
    }
    void arm_mat(int f, double o[16]) const { m4_make(scale3(Rarm(), s), arm_t(f), o); }
    // 骨架局部静止矩阵（行主序）：骨段轴沿宿主约定的 bone_axis；与 s 无关的旋转 + 局部头位置
    M3 frame_of(const V3& dir_local) const {
        const V3 d = unit(dir_local);
        const V3 aux = std::fabs(d.v[2]) > 0.9 ? mk(1, 0, 0) : mk(0, 0, 1);
        const V3 e1 = unit(cross(aux, d));
        const V3 e2 = cross(d, e1);
        M3 R{};
        const V3 cols[3] = {d, e1, e2};
        for (int c = 0; c < 3; ++c)
            for (int r = 0; r < 3; ++r) R.m[r][(axis_comp + c) % 3] = cols[c].v[r];
        return R;
    }
    // 动画：在骨架局部空间里绕“局部向上轴”转 + 平移（平移按世界宿主米换算到局部）
    void anim_G(int f, double o[16]) const {
        const V3 up = app3(tr3(Rarm()), mk(0, 0, 1));
        const M3 R = axis_angle(up, 0.12 * std::sin(0.12 * f));
        const V3 tw = mk(0.015 * std::sin(0.2 * f), 0.01 * (std::cos(0.15 * f) - 1.0), 0.008 * std::sin(0.1 * f));
        m4_make(R, app3(tr3(Rarm()), tw) * (1.0 / (U * s)), o);
    }
};

Grp make_grp(uint32_t preset, double s, bool rot = true) {
    Grp g;
    g.preset = preset;
    g.s = s;
    g.rot = rot;
    g.init();
    return g;
}

// ------------------------------------------------------------------ 合成模型（权威空间、米、Y 向上）
struct MBone {
    std::string name;
    int parent;
    uint32_t flags;
    V3 h, t;
};

struct Model {
    std::vector<MBone> bones;
    std::vector<V3> sp;  // 蒙皮顶点（权威米）
    std::vector<uint32_t> sb;
    int hips = -1, spine = -1, spine2 = -1, head = -1, root = -1;

    int add(const std::string& name, int parent, V3 h, V3 t, double r = 0.0, int n = 0, uint32_t flags = 0) {
        bones.push_back({name, parent, flags | (n > 0 ? MIYURA_RIG_BONE_IS_DEFORM : 0u), h, t});
        const int b = static_cast<int>(bones.size()) - 1;
        for (int i = 0; i < n; ++i) {
            const double u = (i + 0.5) / n, a = 2.4 * i;
            sp.push_back(mk(h.v[0] + u * (t.v[0] - h.v[0]) + r * std::cos(a), h.v[1] + u * (t.v[1] - h.v[1]),
                            h.v[2] + u * (t.v[2] - h.v[2]) + r * std::sin(a)));
            sb.push_back(static_cast<uint32_t>(b));
        }
        return b;
    }
    // 沿方向 d 接 k 根骨（每根长 len）
    int strand(const std::string& base, int parent, V3 h, V3 d, double len, int k, double r, int n) {
        int p = parent;
        const V3 dn = unit(d);
        for (int i = 0; i < k; ++i) {
            const V3 t = h + dn * len;
            p = add(base + "_" + std::to_string(i + 1), p, h, t, r, n);
            h = t;
        }
        return p;
    }
};

// Mixamo 风格人形 + 披风 3 + 马尾 1 + 裙 8（均为已被现有通用骨架测试验证过的几何）
Model make_humanoid() {
    Model m;
    m.hips = m.add("Hips", -1, mk(0, 0.95, 0), mk(0, 1.1, 0), 0.09, 60);
    m.spine = m.add("Spine", m.hips, mk(0, 1.1, 0), mk(0, 1.2, 0), 0.09, 60);
    const int sp1 = m.add("Spine1", m.spine, mk(0, 1.2, 0), mk(0, 1.3, 0), 0.1, 60);
    m.spine2 = m.add("Spine2", sp1, mk(0, 1.3, 0), mk(0, 1.46, 0), 0.1, 60);
    const int neck = m.add("Neck", m.spine2, mk(0, 1.46, 0), mk(0, 1.56, 0), 0.04, 40);
    m.head = m.add("Head", neck, mk(0, 1.56, 0), mk(0, 1.72, 0), 0.09, 80);
    for (int si = 0; si < 2; ++si) {
        const double sg = si == 0 ? 1.0 : -1.0;
        const std::string pre = si == 0 ? "Left" : "Right", S = si == 0 ? "L" : "R";
        const int th = m.add(pre + "UpLeg", m.hips, mk(sg * 0.09, 0.92, 0), mk(sg * 0.09, 0.5, 0), 0.07, 60);
        const int sh = m.add(pre + "Leg", th, mk(sg * 0.09, 0.5, 0), mk(sg * 0.09, 0.08, 0), 0.05, 60);
        const int ft = m.add(pre + "Foot", sh, mk(sg * 0.09, 0.08, 0), mk(sg * 0.09, 0.03, 0.15), 0.04, 40);
        m.add(pre + "ToeBase", ft, mk(sg * 0.09, 0.03, 0.15), mk(sg * 0.09, 0.02, 0.25), 0.03, 15);
        const int cl = m.add(pre + "Shoulder", m.spine2, mk(sg * 0.03, 1.42, 0), mk(sg * 0.17, 1.42, 0), 0.04, 40);
        const int ua = m.add(pre + "Arm", cl, mk(sg * 0.17, 1.42, 0), mk(sg * 0.45, 1.42, 0), 0.05, 60);
        const int fa = m.add(pre + "ForeArm", ua, mk(sg * 0.45, 1.42, 0), mk(sg * 0.72, 1.42, 0), 0.04, 60);
        const int hd = m.add(pre + "Hand", fa, mk(sg * 0.72, 1.42, 0), mk(sg * 0.82, 1.42, 0), 0.04, 40);
        for (int f = 0; f < 5; ++f)
            m.strand("finger" + std::to_string(f) + S, hd, mk(sg * 0.82, 1.42, (f - 2) * 0.02), mk(sg, 0, 0), 0.024, 3, 0.008, 6);
    }
    for (int k = 0; k < 3; ++k)
        m.strand("Flap" + std::to_string(k), m.spine2, mk((k - 1) * 0.1, 1.40, -0.12), mk(0.07 + 0.05 * k, -1, 0.05 * k - 0.06), 0.22, 5, 0.02, 12);
    m.strand("Tuft", m.head, mk(0, 1.68, -0.09), mk(0, -0.6, -0.8), 0.1, 4, 0.02, 12);
    for (int k = 0; k < 8; ++k) {
        const double a = 2.0 * kPi * k / 8.0, cx = 0.2 * std::cos(a), cz = 0.2 * std::sin(a);
        const int s1 = m.add("skirt_" + std::to_string(k) + "_1", m.hips, mk(cx, 0.9, cz), mk(cx * 1.2, 0.65, cz * 1.2), 0.01, 10);
        m.add("skirt_" + std::to_string(k) + "_2", s1, mk(cx * 1.2, 0.65, cz * 1.2), mk(cx * 1.4, 0.45, cz * 1.4), 0.01, 10);
    }
    return m;
}

// PMX 风格：root / hips / head、2 条头发 x 3、2 条裙 x 3（名字无关，按刚体关节成链）
struct PmxModel {
    Model m;
    int hips = 0, head = 0, root = 0;
    int hair[2][3] = {}, skirt[2][3] = {};
};
PmxModel make_pmx_model() {
    PmxModel p;
    Model& m = p.m;
    p.root = m.add("root", -1, mk(0, 0, 0), mk(0, 1, 0), 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    p.hips = m.add("hips", p.root, mk(0, 0.875, 0), mk(0, 1.0, 0), 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    p.head = m.add("head", p.root, mk(0, 1.5, 0), mk(0, 1.7, 0), 0, 0, MIYURA_RIG_BONE_HAS_ANIMATION);
    for (int s = 0; s < 2; ++s) {
        const double a = kPi * s, hx = 0.06 * std::cos(a), hz = 0.06 * std::sin(a);
        int par = p.head;
        for (int k = 0; k < 3; ++k) {
            const double y = 1.62 - 0.08 * k;
            par = m.add("hair_" + std::to_string(s) + "_" + std::to_string(k), par, mk(hx, y, hz), mk(hx, y - 0.08, hz));
            p.hair[s][k] = par;
        }
    }
    for (int i = 0; i < 2; ++i) {
        const double a = kPi * i;
        const V3 d = mk(0.25 * std::cos(a), -1.0, 0.25 * std::sin(a));
        V3 h = mk(0.15 * std::cos(a), 1.0, 0.15 * std::sin(a));
        int par = p.hips;
        for (int k = 0; k < 3; ++k) {
            const V3 t = h + unit(d) * 0.1;
            par = m.add("skirt_" + std::to_string(i) + "_" + std::to_string(k + 1), par, h, t);
            p.skirt[i][k] = par;
            h = t;
        }
    }
    return p;
}

// ------------------------------------------------------------------ 构建：宿主约定 -> [骨架物体] -> 骨架 / 蒙皮 -> 链 -> 碰撞体 -> 模型
struct Opts {
    bool colliders = true;        // 手填碰撞体 + 蒙皮拟合 + 世界碰撞体 + X4
    bool nocoll_presets = false;  // 全部预设 collision_mode = 0
    bool x9_off = false;
    unsigned x4mask = 15u;
    unsigned feat = 15u;          // 调试：1 手填 2 蒙皮拟合 4 世界碰撞体 8 X4
    int up_mode = 0;              // 0 不显式；1 显式正确向上轴；2 显式错误向上轴
};

struct Built {
    rs::Ctx ctx;
    Grp g;
    const Model* m = nullptr;
    bool ok = false;
};

MiyuraRigStatus set_arm(rs::Ctx& cx, const Grp& g, int f, uint32_t flags, MiyuraRigError* e) {
    double A[16];
    g.arm_mat(f, A);
    Buf b(g.hc);
    b.mat(A);
    return miyura_rig_set_armature_world(cx.c, b.ptr(), flags, e);
}

MiyuraRigStatus load_skel(rs::Ctx& cx, const Grp& g, const Model& m, MiyuraRigError* e) {
    std::vector<MiyuraRigBoneEntry> ent;
    Buf mats(g.hc), heads(g.hc), tails(g.hc);
    for (const MBone& b : m.bones) {
        MiyuraRigBoneEntry be{};
        be.name = b.name.data();
        be.name_len = b.name.size();
        be.parent = b.parent;
        be.flags = b.flags;
        ent.push_back(be);
        const M3 R = g.frame_of(g.local_dir(b.t - b.h));
        double rest[16];
        m4_make(R, g.local(b.h), rest);
        mats.mat(rest);
        heads.vec(g.local(b.h));
        tails.vec(g.local(b.t));
    }
    MiyuraRigSkeletonDesc d{};
    d.struct_size = sizeof d;
    d.bone_count = static_cast<uint32_t>(ent.size());
    d.bones = ent.data();
    d.rest_matrices = mats.ptr();
    d.head_positions = heads.ptr();
    d.tail_positions = tails.ptr();
    return miyura_rig_load_skeleton(cx.c, &d, e);
}

MiyuraRigStatus set_skin_call(rs::Ctx& cx, const Grp& g, const Model& m, MiyuraRigError* e) {
    Buf pos(g.hc);
    for (const V3& p : m.sp) pos.vec(g.local(p));
    MiyuraRigMeshFitInput in{};
    in.struct_size = sizeof in;
    in.vertex_count = static_cast<uint32_t>(m.sp.size());
    in.positions = pos.ptr();
    in.primary_bone = m.sb.data();
    return miyura_rig_set_skin(cx.c, &in, e);
}

std::string nocoll_presets_json() {
    std::string s = "{\"schema_version\":1,\"presets\":[";
    const char* names[] = {"skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "default"};
    for (int i = 0; i < 7; ++i) {
        if (i) s += ",";
        s += rs::preset_obj(names[i], 0, 0.004, 1.2);
    }
    return s + "]}";
}

void load_rules_presets(rs::Ctx& cx, bool nocoll) {
    cx.load_rules_file();
    cx.load_presets(nocoll ? nocoll_presets_json() : rs::read_file(std::string(MIYURA_RIG_PRESET_DIR) + "/default_presets.json"));
}

void build_model_call(rs::Ctx& cx) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    bo.flags = MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_build_model(cx.c, &bo, &e);
    if (st != MIYURA_RIG_OK) std::fprintf(stderr, "    build_model status %d code %u: %s\n", st, e.code, e.message);
    CHECK(st == MIYURA_RIG_OK);
}

void step_conv(Built& b) {
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_host_convention(b.ctx.c, &b.g.hc, &e) == MIYURA_RIG_OK);
}
void step_arm(Built& b) {
    if (!b.g.call_arm) return;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = set_arm(b.ctx, b.g, 0, b.g.arm_flags, &e);
    if (st != MIYURA_RIG_OK) std::fprintf(stderr, "    set_armature_world status %d code %u\n", st, e.code);
    CHECK(st == MIYURA_RIG_OK);
}

// 从骨架载入开始的通用场景（人形 + 次级链 + 碰撞体 + X4）
void step_rest(Built& b, const Model& m, const Opts& o) {
    rs::Ctx& cx = b.ctx;
    const Grp& g = b.g;
    b.m = &m;
    b.ok = false;
    MiyuraRigError e = new_err();
    load_rules_presets(cx, o.nocoll_presets);
    if (o.up_mode != 0) {
        const V3 up = o.up_mode == 1 ? app3(tr3(g.Rarm()), mk(0, 0, 1)) : mk(0, 0, 1);  // 骨架局部空间里的“世界向上”
        const float upf[3] = {static_cast<float>(up.v[0]), static_cast<float>(up.v[1]), static_cast<float>(up.v[2])};
        CHECK(miyura_rig_set_world_up(cx.c, upf, &e) == MIYURA_RIG_OK);
    }
    CHECK(load_skel(cx, g, m, &e) == MIYURA_RIG_OK);
    CHECK(set_skin_call(cx, g, m, &e) == MIYURA_RIG_OK);
    if (o.x9_off) {
        const float zero = 0.0f;
        CHECK(miyura_rig_set_extension_param(cx.c, 9, "repulsion_stiffness", 19, &zero, 1, &e) == MIYURA_RIG_OK);
    }
    cx.accept_suggestions();
    cx.discover_group();
    if (o.colliders) {
        const int ax = g.axis_comp;
        auto on_axis = [&](double meters) {
            V3 v = mk(0, 0, 0);
            v.v[ax] = g.loc_len(meters);
            return v;
        };
        // 手填碰撞体（骨局部）：头球、髋 - 脊柱胶囊
        MiyuraRigColliderPrim col[2]{};
        col[0].shape = MIYURA_RIG_SHAPE_SPHERE;
        col[0].bone_a = static_cast<uint32_t>(m.head);
        col[0].bone_b = NONE;
        col[0].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        col[0].radius = g.loc_len(0.11);
        for (int k = 0; k < 3; ++k) col[0].point_a[k] = on_axis(0.08).v[k];
        col[1].shape = MIYURA_RIG_SHAPE_CAPSULE;
        col[1].bone_a = static_cast<uint32_t>(m.hips);
        col[1].bone_b = static_cast<uint32_t>(m.spine);
        col[1].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        col[1].radius = g.loc_len(0.13);
        for (int k = 0; k < 3; ++k) col[1].point_b[k] = on_axis(0.05).v[k];
        CHECK(miyura_rig_set_collider_prims(cx.c, col, (o.feat & 1u) ? 2u : 0u, &e) == MIYURA_RIG_OK);
        // 蒙皮拟合（含次级链蒙皮截面半径）
        if (o.feat & 2u) CHECK(miyura_rig_fit_mesh_colliders(cx.c, nullptr, nullptr, &e) == MIYURA_RIG_OK);
        // 世界碰撞体：ref_bone_world 全零（走 arm_rest 分支）；骨静止姿态下的世界矩阵 = 骨世界刚体矩阵 * 局部偏移
        MiyuraRigWorldColliderPrim wc[2];
        std::memset(wc, 0, sizeof wc);
        for (int i = 0; i < 2; ++i) {
            wc[i].bone_a = static_cast<uint32_t>(i == 0 ? m.spine2 : m.hips);
            wc[i].group = MIYURA_RIG_GROUP_UNSPECIFIED;
            wc[i].shape_hint = i == 0 ? MIYURA_RIG_WORLD_COLLIDER_SPHERE : MIYURA_RIG_WORLD_COLLIDER_BOX;
            wc[i].fallback_radius = g.host_len(0.05);
            const V3 dims = i == 0 ? mk(0.2, 0.2, 0.2) : mk(0.34, 0.12, 0.2);
            for (int k = 0; k < 3; ++k) wc[i].dimensions[k] = g.host_len(dims.v[k]);
            const V3 pos_m = i == 0 ? mk(0.12, 1.3, 0.05) : mk(-0.1, 1.0, 0.1);
            const M3 Rw = axis_angle(mk(0, 0, 1), 0.3 + 0.2 * i);  // 世界（宿主 Z 向上）里绕竖直轴转
            double W[16];
            m4_make(Rw, g.world(pos_m), W);
            for (int r = 0; r < 4; ++r)
                for (int c = 0; c < 4; ++c) wc[i].world_matrix[g.hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR ? 4 * c + r : 4 * r + c] = W[4 * r + c];
        }
        CHECK(miyura_rig_add_world_collider_prims(cx.c, wc, (o.feat & 4u) ? 2u : 0u, &e) == MIYURA_RIG_OK);
        // X4：绑骨锥形胶囊 + 世界内球 + 世界平面 + 绑骨 / 世界混合端点
        MiyuraRigX4Prim x4[4];
        std::memset(x4, 0, sizeof x4);
        for (auto& p : x4) p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        x4[0].kind = MIYURA_RIG_X4_TAPERED_CAPSULE;
        x4[0].bone_a = static_cast<uint32_t>(m.spine);
        x4[0].bone_b = static_cast<uint32_t>(m.head);
        x4[0].radius_a = g.loc_len(0.10);
        x4[0].radius_b = g.loc_len(0.07);
        for (int k = 0; k < 3; ++k) x4[0].point_b[k] = on_axis(0.06).v[k];
        x4[0].flags = MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT;
        x4[1].kind = MIYURA_RIG_X4_INNER_SPHERE;
        x4[1].bone_a = NONE;
        x4[1].bone_b = NONE;
        x4[1].radius_a = g.host_len(0.08);
        for (int k = 0; k < 3; ++k) x4[1].point_a[k] = g.world(mk(0.0, 0.8, 0.15)).v[k];
        x4[2].kind = MIYURA_RIG_X4_BOUND_PLANE;
        x4[2].bone_a = NONE;
        x4[2].bone_b = NONE;
        x4[2].radius_a = 0.0;
        for (int k = 0; k < 3; ++k) x4[2].point_a[k] = g.world(mk(0.0, 0.02, 0.0)).v[k];
        x4[2].point_b[2] = 1.0;  // 宿主世界向上
        x4[3].kind = MIYURA_RIG_X4_TAPERED_CAPSULE;  // 混合：A 端绑骨，B 端世界
        x4[3].bone_a = static_cast<uint32_t>(m.hips);
        x4[3].bone_b = NONE;
        x4[3].radius_a = g.loc_len(0.09);
        x4[3].radius_b = g.host_len(0.06);
        for (int k = 0; k < 3; ++k) x4[3].point_b[k] = g.world(mk(0.1, 0.6, 0.1)).v[k];
        {
            MiyuraRigX4Prim sel[4];
            uint32_t ns = 0;
            for (uint32_t i = 0; i < 4; ++i)
                if ((o.feat & 8u) && (o.x4mask & (1u << i))) sel[ns++] = x4[i];
            CHECK(miyura_rig_set_x4_prims(cx.c, sel, ns, &e) == MIYURA_RIG_OK);
        }
        if (o.feat & 8u) CHECK(miyura_rig_set_extension_enabled(cx.c, 4, 1, &e) == MIYURA_RIG_OK);
        MiyuraRigSelectOptions so{};
        so.struct_size = sizeof so;
        CHECK(miyura_rig_select_colliders(cx.c, &so, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_run_preflight(cx.c, 0, &e) == MIYURA_RIG_OK);
    }
    build_model_call(cx);
    b.ok = true;
}

std::unique_ptr<Built> build_generic(const Model& m, const Grp& g, const Opts& o = Opts()) {
    std::unique_ptr<Built> b(new Built());
    b->g = g;
    step_conv(*b);
    step_arm(*b);
    step_rest(*b, m, o);
    return b;
}

// ------------------------------------------------------------------ 模型对比
double vf(const MiyuraVec3& v, int k) { return k == 0 ? static_cast<double>(v.x) : k == 1 ? static_cast<double>(v.y) : static_cast<double>(v.z); }
bool near_eq(double a, double b, double tol) { return std::fabs(a - b) <= tol * (1.0 + std::fabs(a)); }

struct Diff {
    double worst = 0.0;
    void note(double a, double b) { worst = std::max(worst, std::fabs(a - b) / (1.0 + std::fabs(a))); }
};

#define CHECK_NEAR(a, b, tol, d)       \
    do {                               \
        (d).note((a), (b));            \
        CHECK(near_eq((a), (b), (tol))); \
    } while (0)

const MiyuraModelDesc* model_of(Built& b) {
    const MiyuraModelDesc* md = nullptr;
    CHECK(miyura_rig_get_model(b.ctx.c, &md) == MIYURA_RIG_OK);
    return md;
}

bool words_close(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, double tol) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i + 4 <= a.size(); i += 4) {
        uint32_t ua, ub;
        std::memcpy(&ua, &a[i], 4);
        std::memcpy(&ub, &b[i], 4);
        if (ua == ub) continue;
        float fa, fb;
        std::memcpy(&fa, &ua, 4);
        std::memcpy(&fb, &ub, 4);
        if (!(std::isnormal(fa) && std::isnormal(fb))) return false;  // 整数字段不得不同
        if (!near_eq(fa, fb, tol)) return false;
    }
    return true;
}

// 比较两个已构建模型；tol = 0 要求逐位相同。tag 仅用于输出。
void compare_models(Built& A, Built& B, double tol, const char* tag) {
    Diff d;
    MiyuraRigModelCounts ma{}, mb{};
    ma.struct_size = mb.struct_size = sizeof ma;
    CHECK(miyura_rig_query_model_counts(A.ctx.c, &ma) == MIYURA_RIG_OK);
    CHECK(miyura_rig_query_model_counts(B.ctx.c, &mb) == MIYURA_RIG_OK);
    CHECK(ma.bone_count == mb.bone_count && ma.candidate_count == mb.candidate_count && ma.collider_count == mb.collider_count);
    CHECK(ma.chain_count == mb.chain_count && ma.built_chain_count == mb.built_chain_count && ma.skipped_chain_count == mb.skipped_chain_count);
    CHECK(ma.total_nodes == mb.total_nodes && ma.total_terminals == mb.total_terminals && ma.external_parent_count == mb.external_parent_count);
    CHECK(ma.collision_bone_count == mb.collision_bone_count && ma.output_bone_count == mb.output_bone_count);
    CHECK(ma.preflight_overlap_count == mb.preflight_overlap_count && ma.hinge_violation_count == mb.hinge_violation_count);
    CHECK(ma.stage_flags == mb.stage_flags && ma.x9_skipped_pair_limit == mb.x9_skipped_pair_limit);
    // 体型分类（内部状态，与现有通用骨架测试同做法）
    CHECK(A.ctx.c->model.bone_class.valid == B.ctx.c->model.bone_class.valid);
    CHECK(A.ctx.c->model.bone_class.cls == B.ctx.c->model.bone_class.cls);
    CHECK(A.ctx.c->model.frame.human == B.ctx.c->model.frame.human);
    // 链：根骨 / 预设 / 节点数 / 骨列表
    for (uint32_t i = 0; i < ma.chain_count && i < mb.chain_count; ++i) {
        const MiyuraRigChainInfo ca = A.ctx.info(i), cb = B.ctx.info(i);
        CHECK(ca.root_bone == cb.root_bone && ca.anchor_bone == cb.anchor_bone && ca.parent_chain == cb.parent_chain);
        CHECK(ca.parent_node == cb.parent_node && ca.parent_bone == cb.parent_bone && ca.skip_reason == cb.skip_reason);
        CHECK(ca.group_source == cb.group_source && ca.rule_index == cb.rule_index && ca.preset_index == cb.preset_index);
        CHECK(ca.node_count == cb.node_count && ca.model_chain == cb.model_chain && ca.flags == cb.flags && ca.side == cb.side);
        CHECK(A.ctx.bones_of(i) == B.ctx.bones_of(i));
    }
    // 蒙皮拟合条目（骨局部、米）
    MiyuraRigMeshFitInfo fa{}, fb{};
    fa.struct_size = fb.struct_size = sizeof fa;
    CHECK(miyura_rig_get_mesh_fit_info(A.ctx.c, &fa) == MIYURA_RIG_OK && miyura_rig_get_mesh_fit_info(B.ctx.c, &fb) == MIYURA_RIG_OK);
    CHECK(fa.valid == fb.valid && fa.vertex_count == fb.vertex_count && fa.used_vertex_count == fb.used_vertex_count);
    CHECK(fa.fitted_count == fb.fitted_count && fa.sphere_count == fb.sphere_count && fa.capsule_count == fb.capsule_count);
    CHECK(fa.skipped_existing == fb.skipped_existing && fa.skipped_short == fb.skipped_short && fa.skipped_few == fb.skipped_few);
    size_t na = 0, nb2 = 0;
    miyura_rig_get_mesh_fit_entries(A.ctx.c, nullptr, 0, &na);
    miyura_rig_get_mesh_fit_entries(B.ctx.c, nullptr, 0, &nb2);
    CHECK(na == nb2);
    if (na == nb2 && na > 0) {
        std::vector<MiyuraRigMeshFitEntry> ea(na), eb(na);
        CHECK(miyura_rig_get_mesh_fit_entries(A.ctx.c, ea.data(), na, &na) == MIYURA_RIG_OK);
        CHECK(miyura_rig_get_mesh_fit_entries(B.ctx.c, eb.data(), na, &nb2) == MIYURA_RIG_OK);
        for (size_t i = 0; i < na; ++i) {
            CHECK(ea[i].bone == eb[i].bone && ea[i].status == eb[i].status && ea[i].vertex_count == eb[i].vertex_count && ea[i].shape == eb[i].shape);
            CHECK_NEAR(ea[i].radius, eb[i].radius, tol, d);
            for (int k = 0; k < 3; ++k) {
                CHECK_NEAR(ea[i].point_a[k], eb[i].point_a[k], tol, d);
                CHECK_NEAR(ea[i].point_b[k], eb[i].point_b[k], tol, d);
            }
        }
    }
    // 核心模型：节点静止位置 / 段长 / 半径、静态碰撞体
    const MiyuraModelDesc* da = model_of(A);
    const MiyuraModelDesc* db = model_of(B);
    CHECK(da && db && da->chain_count == db->chain_count);
    if (da && db && da->chain_count == db->chain_count) {
        for (uint32_t c = 0; c < da->chain_count; ++c) {
            const MiyuraChainDesc& x = da->chains[c];
            const MiyuraChainDesc& y = db->chains[c];
            CHECK(x.node_count == y.node_count && x.collision_mode == y.collision_mode && x.has_external_parent == y.has_external_parent);
            CHECK(x.has_terminal_bone == y.has_terminal_bone && x.primary_collider_count == y.primary_collider_count);
            CHECK(x.secondary_env_collider_count == y.secondary_env_collider_count && x.parent_ref.chain_index == y.parent_ref.chain_index && x.parent_ref.node_index == y.parent_ref.node_index);
            CHECK_NEAR(x.root_radius, y.root_radius, tol, d);
            CHECK_NEAR(x.terminal_length, y.terminal_length, tol, d);
            for (int k = 0; k < 3; ++k) {
                CHECK_NEAR(vf(x.local_root_offset, k), vf(y.local_root_offset, k), tol, d);
                CHECK_NEAR(vf(x.base_root_rotation, k), vf(y.base_root_rotation, k), tol, d);
            }
            for (uint32_t i = 0; i + 1 < x.node_count && i + 1 < y.node_count; ++i) {
                const MiyuraNodeDesc& nx = x.nodes[i];
                const MiyuraNodeDesc& ny = y.nodes[i];
                CHECK_NEAR(nx.rest_length, ny.rest_length, tol, d);
                CHECK_NEAR(nx.collision_radius, ny.collision_radius, tol, d);
                for (int k = 0; k < 3; ++k) CHECK_NEAR(vf(nx.rest_local_target, k), vf(ny.rest_local_target, k), tol, d);
                for (int k = 0; k < 2; ++k) {
                    CHECK_NEAR(nx.hinge_min[k], ny.hinge_min[k], tol, d);
                    CHECK_NEAR(nx.hinge_max[k], ny.hinge_max[k], tol, d);
                }
            }
            for (uint32_t i = 0; i < x.primary_collider_count && i < y.primary_collider_count; ++i) {
                const MiyuraStaticCollider& cx = x.primary_colliders[i];
                const MiyuraStaticCollider& cy = y.primary_colliders[i];
                CHECK(cx.type == cy.type && cx.bone_id_a == cy.bone_id_a && cx.bone_id_b == cy.bone_id_b);
                CHECK_NEAR(cx.radius, cy.radius, tol, d);
                for (int k = 0; k < 3; ++k) {
                    CHECK_NEAR(vf(cx.point_a, k), vf(cy.point_a, k), tol, d);
                    CHECK_NEAR(vf(cx.point_b, k), vf(cy.point_b, k), tol, d);
                }
            }
        }
    }
    // 输出槽位与静止姿态表
    size_t sa = 0, sb2 = 0;
    miyura_rig_get_output_slots(A.ctx.c, nullptr, 0, &sa);
    miyura_rig_get_output_slots(B.ctx.c, nullptr, 0, &sb2);
    CHECK(sa == sb2);
    if (sa == sb2 && sa > 0) {
        std::vector<MiyuraRigOutputSlot> oa(sa), ob(sa);
        CHECK(miyura_rig_get_output_slots(A.ctx.c, oa.data(), sa, &sa) == MIYURA_RIG_OK);
        CHECK(miyura_rig_get_output_slots(B.ctx.c, ob.data(), sa, &sb2) == MIYURA_RIG_OK);
        for (size_t i = 0; i < sa; ++i) {
            CHECK(oa[i].bone == ob[i].bone && oa[i].model_chain == ob[i].model_chain && oa[i].node == ob[i].node);
            for (int k = 0; k < 16; ++k) CHECK_NEAR(oa[i].node_to_bone[k], ob[i].node_to_bone[k], std::max(tol, tol * 4), d);
        }
    }
    size_t ra = 0, rb = 0;
    miyura_rig_get_rest_poses(A.ctx.c, nullptr, 0, &ra);
    miyura_rig_get_rest_poses(B.ctx.c, nullptr, 0, &rb);
    CHECK(ra == rb);
    if (ra == rb && ra > 0) {
        std::vector<float> pa(ra), pb(ra);
        CHECK(miyura_rig_get_rest_poses(A.ctx.c, pa.data(), ra, &ra) == MIYURA_RIG_OK);
        CHECK(miyura_rig_get_rest_poses(B.ctx.c, pb.data(), ra, &rb) == MIYURA_RIG_OK);
        for (size_t i = 0; i < ra; ++i) CHECK_NEAR(pa[i], pb[i], tol, d);
    }
    // 扩展块（X4 / X9 …）：启用集合相同；整数字段相同、浮点字段近似
    const BuiltModel& ba = *A.ctx.c->model.built;
    const BuiltModel& bb = *B.ctx.c->model.built;
    CHECK(ba.ext_blocks.size() == bb.ext_blocks.size());
    for (size_t i = 0; i < ba.ext_blocks.size() && i < bb.ext_blocks.size(); ++i) {
        CHECK(ba.ext_blocks[i].id == bb.ext_blocks[i].id);
        if (tol == 0.0) CHECK(ba.ext_blocks[i].bytes == bb.ext_blocks[i].bytes);
        else CHECK(words_close(ba.ext_blocks[i].bytes, bb.ext_blocks[i].bytes, std::max(tol, 1e-5)));
    }
    for (uint32_t c = 0; c < ma.chain_count; ++c) {
        size_t xa = 0, xb = 0;
        const MiyuraRigStatus s1 = miyura_rig_get_x4_selection(A.ctx.c, c, nullptr, 0, &xa);
        const MiyuraRigStatus s2 = miyura_rig_get_x4_selection(B.ctx.c, c, nullptr, 0, &xb);
        CHECK(s1 == s2 && xa == xb);
    }
    std::printf("  [armscale] %s: chains=%u built=%u nodes=%u colliders=%u meshfit=%u x4blocks=%zu  worst rel diff = %.3g\n", tag, ma.chain_count,
                ma.built_chain_count, ma.total_nodes, ma.collider_count, fa.fitted_count, ba.ext_blocks.size(), d.worst);
}

// ------------------------------------------------------------------ 会话与帧序列
struct Seq {
    std::vector<Buf> mats, arms;
    std::vector<MiyuraRigFrameInfo> fi;
    size_t n() const { return fi.size(); }
};

Seq make_seq(const Model& m, const Grp& g, int n, float w, int64_t f0 = 0) {
    Seq q;
    const Grp gq = g.ref_s > 0.0 ? g.s_equiv() : g;  // 对照组：先按 S 组公式生成，再按 g.ref_s 规则派生
    std::vector<std::array<double, 16>> rest(m.bones.size());
    for (size_t b = 0; b < m.bones.size(); ++b) {
        const M3 R = gq.frame_of(gq.local_dir(m.bones[b].t - m.bones[b].h));
        m4_make(R, gq.local(m.bones[b].h), rest[b].data());
    }
    for (int f = 0; f < n; ++f) {
        double G[16];
        gq.anim_G(f, G);
        Buf mats(g.hc), arm(g.hc);
        for (size_t b = 0; b < m.bones.size(); ++b) {
            double o[16];
            m4_mul(G, rest[b].data(), o);
            if (g.ref_s > 0.0)
                for (int idx : {3, 7, 11}) o[idx] = g.quant(o[idx]) * g.s_real();
            mats.mat(o);
        }
        double A[16];
        g.arm_mat(f, A);
        arm.mat(A);
        q.mats.push_back(std::move(mats));
        q.arms.push_back(std::move(arm));
        MiyuraRigFrameInfo fi{};
        fi.struct_size = sizeof fi;
        fi.frame_index = f0 + f;
        fi.dt_seconds = 1.0f / 60.0f;
        fi.time_scale = 1.0f;
        fi.global_wind[0] = 0.2f;
        fi.global_wind[1] = 0.0f;
        fi.global_wind[2] = -0.1f;
        fi.blend_weight = w;
        q.fi.push_back(fi);
    }
    return q;
}

MiyuraRigSession* new_sess(Built& b, uint32_t policy = MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP,
                           uint32_t space = MIYURA_RIG_INPUT_SPACE_ARMATURE, MiyuraRigError* err = nullptr) {
    MiyuraRigSessionConfig cfg{};
    cfg.struct_size = sizeof cfg;
    CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
    cfg.time_policy = policy;
    cfg.input_space = space;
    MiyuraRigSession* s = nullptr;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus st = miyura_rig_session_create(b.ctx.c, &cfg, &s, err ? err : &e);
    if (!err) CHECK(st == MIYURA_RIG_OK && s != nullptr);
    return s;
}

uint32_t out_count(const MiyuraRigSession* s) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK(miyura_rig_session_query_info(s, &si) == MIYURA_RIG_OK);
    return si.output_bone_count;
}

struct Run {
    std::vector<float> q, p;
    float fk = 0.0f;
    uint32_t nout = 0;
};

Run run_online(MiyuraRigSession* s, const Seq& q) {
    Run r;
    r.nout = out_count(s);
    std::vector<float> fq(r.nout * 4), fp(r.nout * 3);
    for (size_t i = 0; i < q.n(); ++i) {
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        MiyuraRigError e = new_err();
        const MiyuraRigStatus rc = miyura_rig_session_step_online(s, q.mats[i].ptr(), q.arms[i].ptr(), &q.fi[i], fq.data(), fp.data(), &st, &e);
        if (rc != MIYURA_RIG_OK) std::fprintf(stderr, "    step_online frame %zu status %d code %u\n", i, rc, e.code);
        CHECK(rc == MIYURA_RIG_OK);
        r.q.insert(r.q.end(), fq.begin(), fq.end());
        r.p.insert(r.p.end(), fp.begin(), fp.end());
        r.fk = std::max(r.fk, st.max_fk_head_error);
    }
    return r;
}

Run run_bake(MiyuraRigSession* s, const Seq& q) {
    Run r;
    r.nout = out_count(s);
    const size_t n = q.n();
    // 连续展平输入
    Buf allm, alla;
    allm.f64 = alla.f64 = q.mats[0].f64;
    for (size_t i = 0; i < n; ++i) {
        allm.f.insert(allm.f.end(), q.mats[i].f.begin(), q.mats[i].f.end());
        allm.d.insert(allm.d.end(), q.mats[i].d.begin(), q.mats[i].d.end());
        alla.f.insert(alla.f.end(), q.arms[i].f.begin(), q.arms[i].f.end());
        alla.d.insert(alla.d.end(), q.arms[i].d.begin(), q.arms[i].d.end());
    }
    r.q.assign(n * r.nout * 4, 0.0f);
    r.p.assign(n * r.nout * 3, 0.0f);
    MiyuraRigFrameStats st{};
    st.struct_size = sizeof st;
    MiyuraRigError e = new_err();
    const MiyuraRigStatus rc = miyura_rig_session_bake_offline(s, allm.ptr(), alla.ptr(), q.fi.data(), static_cast<uint32_t>(n), r.q.data(),
                                                               r.p.data(), &st, &e);
    if (rc != MIYURA_RIG_OK) std::fprintf(stderr, "    bake_offline status %d code %u\n", rc, e.code);
    CHECK(rc == MIYURA_RIG_OK);
    r.fk = st.max_fk_head_error;
    return r;
}

// C 组（s = 1）与 S 组（缩放 s）的输出对比：旋转逐四元数（容符号）、位置 p_S * s == p_C
void compare_runs(const Run& C, const Run& S, double s, double tq, double tp, const char* tag) {
    CHECK(C.nout == S.nout && C.q.size() == S.q.size() && C.p.size() == S.p.size());
    if (C.q.size() != S.q.size() || C.p.size() != S.p.size()) return;
    double dq = 0.0, dp = 0.0;
    for (size_t i = 0; i + 4 <= C.q.size(); i += 4) {
        double d = 0.0;
        for (int k = 0; k < 4; ++k) d += static_cast<double>(C.q[i + k]) * S.q[i + k];
        const double sg = d < 0.0 ? -1.0 : 1.0;
        for (int k = 0; k < 4; ++k) dq = std::max(dq, std::fabs(C.q[i + k] - sg * S.q[i + k]));
    }
    for (size_t i = 0; i < C.p.size(); ++i) dp = std::max(dp, std::fabs(static_cast<double>(C.p[i]) - static_cast<double>(S.p[i]) * s) / std::max(1.0, std::fabs(static_cast<double>(C.p[i]))));
    // 首个超过 1e-4 的帧（诊断：接触不连续处会把 float32 输入量化噪声放大）
    long long first_bad = -1;
    {
        const size_t fq = 4 * std::max(1u, C.nout);
        for (size_t i = 0; i + 4 <= C.q.size() && first_bad < 0; i += 4) {
            double d = 0.0;
            for (int k = 0; k < 4; ++k) d += static_cast<double>(C.q[i + k]) * S.q[i + k];
            const double sg = d < 0.0 ? -1.0 : 1.0;
            for (int k = 0; k < 4; ++k)
                if (std::fabs(C.q[i + k] - sg * S.q[i + k]) > 1e-4) first_bad = static_cast<long long>(i / fq);
        }
    }
    std::printf("  [armscale] %s: out frames=%zu nout=%u  max dquat = %.3g  max rel dpos = %.3g  (tol %.1g / %.1g)  first frame over 1e-4: %lld\n", tag,
                C.q.size() / (4 * std::max(1u, C.nout)), C.nout, dq, dp, tq, tp, first_bad);
    CHECK(dq <= tq);
    CHECK(dp <= tp);
}

bool bits_equal(const std::vector<float>& a, const std::vector<float>& b) {
    return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(float)) == 0);
}

// ------------------------------------------------------------------ 公共：整套等价性（模型 + 会话）
// s：S 组缩放；tm / ts：模型 / 会话输出的容差（0 = 逐位）；sessions = false 时只比模型。
void equiv_generic(uint32_t preset, const V3& origin, const char* name, double s, const Opts& o, double tm, double ts, bool sessions,
                   bool expect_full = true) {
    const Model m = make_humanoid();
    Grp gc = make_grp(preset, 1.0), gs = make_grp(preset, s);
    gc.origin = gs.origin = origin;
    gc.ref_s = s;
    gc.init();
    gs.init();
    std::unique_ptr<Built> C = build_generic(m, gc, o), S = build_generic(m, gs, o);
    CHECK(C->ok && S->ok);
    if (!C->ok || !S->ok) return;
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(C->ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.built_chain_count >= 8u);  // 裙 8 + 披风 3 + 马尾：分类 / 链发现不是空操作
    CHECK(C->ctx.c->model.bone_class.valid && C->ctx.c->model.frame.human);
    CHECK(S->ctx.c->model.bone_class.valid && S->ctx.c->model.frame.human);
    if (expect_full) {
        CHECK(mc.collider_count >= 8u);  // 手填 2 + 蒙皮拟合若干 + 世界 2
        const BuiltModel& bm = *C->ctx.c->model.built;
        bool has_x4 = false;
        for (const auto& b : bm.ext_blocks) has_x4 = has_x4 || b.id == 4;
        CHECK(has_x4);
    }
    char tag[96];
    std::snprintf(tag, sizeof tag, "%s s=%g model", name, s);
    compare_models(*C, *S, tm, tag);
    if (!sessions) return;

    for (float w : {1.0f, 0.5f}) {
        const Seq qc = make_seq(m, gc, 40, w), qs = make_seq(m, gs, 40, w);
        MiyuraRigSession* sc = new_sess(*C);
        MiyuraRigSession* ss = new_sess(*S);
        const Run rc = run_online(sc, qc), rs_ = run_online(ss, qs);
        std::snprintf(tag, sizeof tag, "%s s=%g online w=%.1f", name, s, static_cast<double>(w));
        compare_runs(rc, rs_, s, ts, ts, tag);
        // 离线烘焙（新会话）与在线逐位一致
        MiyuraRigSession* sc2 = new_sess(*C);
        MiyuraRigSession* ss2 = new_sess(*S);
        const Run bc = run_bake(sc2, qc), bs = run_bake(ss2, qs);
        CHECK(bits_equal(rc.q, bc.q) && bits_equal(rc.p, bc.p));
        CHECK(bits_equal(rs_.q, bs.q) && bits_equal(rs_.p, bs.p));
        std::snprintf(tag, sizeof tag, "%s s=%g bake w=%.1f", name, s, static_cast<double>(w));
        compare_runs(bc, bs, s, ts, ts, tag);
        miyura_rig_session_destroy(sc);
        miyura_rig_session_destroy(ss);
        miyura_rig_session_destroy(sc2);
        miyura_rig_session_destroy(ss2);
    }
}

}  // namespace

// ====================================================================== 验收项 1
// Blender（float32 宿主数据）：s = 0.01 的完整场景（含接触）模型逐项等价；float32 输入的量化噪声（~1e-7）在接触不连续处
// （近切触 / 近平行线段对）会被放大，所以会话输出的 s = 0.01 对照在“无碰撞体”的平滑场景里做（容差 1e-4），
// 含接触的会话对照用二的幂缩放 s = 2^-7（C / S 两组输入在 float32 下精确相等 -> 逐位一致）。
TEST(arm_scale_equiv_generic_blender) {
    const uint32_t P = MIYURA_RIG_HOST_PRESET_BLENDER;
    Opts full;
    equiv_generic(P, mk(0, 0, 0), "blender full", 0.01, full, 1e-5, 0.0, false);
    Opts smooth;
    smooth.colliders = false;
    equiv_generic(P, mk(0, 0, 0), "blender smooth", 0.01, smooth, 1e-5, 1e-4, true, false);
    equiv_generic(P, mk(0, 0, 0), "blender full", 0.0078125, full, 0.0, 0.0, true);
}

TEST(arm_scale_equiv_generic_ue5) {
    // UE5：float64、厘米、左手；非零参考原点只作用于世界输入（骨架局部输入不减原点）。double 宿主数据下 C / S 在权威空间里 float 逐位相同。
    Opts full;
    equiv_generic(MIYURA_RIG_HOST_PRESET_UE5, mk(1234.5, -678.25, 90.0), "ue5 full", 0.01, full, 1e-5, 1e-4, true);
}

TEST(arm_scale_equiv_world_up) {
    const Model m = make_humanoid();
    for (uint32_t preset : {MIYURA_RIG_HOST_PRESET_BLENDER, MIYURA_RIG_HOST_PRESET_UE5}) {
        Opts o;
        o.colliders = false;
        Grp gc = make_grp(preset, 1.0);
        gc.ref_s = 0.01;
        const Grp gs = make_grp(preset, 0.01);
        std::unique_ptr<Built> C = build_generic(m, gc, o), S = build_generic(m, gs, o);
        // 派生（默认）：与 s = 1 对照组一致
        compare_models(*C, *S, 1e-5, "world_up derived");
        CHECK(S->ctx.c->model.frame.human);

        // 显式 set_world_up（正确向上轴）覆盖 / 等同于派生值
        Opts oe = o;
        oe.up_mode = 1;
        std::unique_ptr<Built> Se = build_generic(m, gs, oe);
        compare_models(*S, *Se, 1e-5, "world_up explicit == derived");

        // NO_WORLD_UP + 显式正确向上轴：同样等价
        Grp gn = gs;
        gn.arm_flags = MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP;
        std::unique_ptr<Built> Sn = build_generic(m, gn, oe);
        compare_models(*S, *Sn, 1e-5, "world_up NO_WORLD_UP + explicit");

        // NO_WORLD_UP 且不显式设置：90 度旋转下体型向上轴错误（局部 +Y 才是向上）：分类 / 体型框架必须与派生结果可观测地不同
        std::unique_ptr<Built> Sx = build_generic(m, gn, o);
        const bool differs = Sx->ctx.c->model.bone_class.cls != S->ctx.c->model.bone_class.cls ||
                             Sx->ctx.c->model.frame.human != S->ctx.c->model.frame.human ||
                             Sx->ctx.c->model.bone_class.valid != S->ctx.c->model.bone_class.valid;
        std::printf("  [armscale] NO_WORLD_UP w/o explicit up: classification differs from derived = %d (human=%d)\n", differs ? 1 : 0,
                    Sx->ctx.c->model.frame.human ? 1 : 0);
        CHECK(differs);

        // 显式错误向上轴覆盖派生值（显式优先）：结果与“NO_WORLD_UP + 未设置”的错误结果一样，而不是派生值
        Opts ow = o;
        ow.up_mode = 2;
        std::unique_ptr<Built> Sw = build_generic(m, gs, ow);  // 派生开启，但显式错误轴
        CHECK(Sw->ctx.c->model.bone_class.cls != S->ctx.c->model.bone_class.cls || Sw->ctx.c->model.frame.human != S->ctx.c->model.frame.human);
    }
}

// ---- PMX 场景
namespace {

enum class RefMode { Zero, Rest, Posed };

void posed_G(const Grp& g, double G[16]) {
    const V3 pivot = g.world(mk(0, 1.0, 0));
    const M3 R = axis_angle(mk(0, 0, 1), 0.4);
    const V3 t = pivot - app3(R, pivot) + mk(0.1, -0.05, 0.02) * (1.0 / g.U);
    m4_make(R, t, G);
}

// 骨 b 的世界刚体矩阵（静止，建模期 arm_world）* 局部偏移 [Lrot | c_m]；ref 取同一骨的世界矩阵（或全零）
void body_world(const Grp& g, const MBone& b, const M3& Lrot, const V3& c_m, RefMode rm, double world[16], double ref[16]) {
    double Wb[16], L[16], Wp[16];
    m4_make(mul3(g.Rarm(), g.frame_of(g.local_dir(b.t - b.h))), g.world(b.h), Wb);
    m4_make(Lrot, c_m * (1.0 / g.U), L);
    if (rm == RefMode::Posed) {
        double G[16];
        posed_G(g, G);
        m4_mul(G, Wb, Wp);
    } else {
        std::memcpy(Wp, Wb, sizeof Wp);
    }
    m4_mul(Wp, L, world);
    if (rm == RefMode::Zero) std::memset(ref, 0, 16 * sizeof(double));
    else std::memcpy(ref, Wp, 16 * sizeof(double));
}

void pack_conv(const Grp& g, const double m[16], double out[16]) {
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c) out[g.hc.matrix_order == MIYURA_RIG_MATRIX_COLUMN_MAJOR ? 4 * c + r : 4 * r + c] = m[4 * r + c];
}

MiyuraRigPhysicsBody pmx_body(const Grp& g, const MBone& bone, uint32_t bone_idx, uint32_t kind, uint32_t shape, uint32_t group, uint32_t mask,
                              double s0, double s1, const M3& Lrot, const V3& c_m, RefMode rm) {
    MiyuraRigPhysicsBody b;
    std::memset(&b, 0, sizeof b);
    b.bone = bone_idx;
    b.kind = kind;
    b.shape = shape;
    b.group = group;
    b.ignore_mask = mask;
    b.size[0] = g.host_len(s0);
    b.size[1] = g.host_len(s1);
    double W[16], R[16];
    body_world(g, bone, Lrot, c_m, rm, W, R);
    pack_conv(g, W, b.world_matrix);
    pack_conv(g, R, b.ref_bone_world);
    return b;
}

std::unique_ptr<Built> build_pmx(const PmxModel& pm, const Grp& g, RefMode rm) {
    std::unique_ptr<Built> b(new Built());
    b->g = g;
    b->m = &pm.m;
    step_conv(*b);
    step_arm(*b);
    rs::Ctx& cx = b->ctx;
    MiyuraRigError e = new_err();
    load_rules_presets(cx, false);
    CHECK(load_skel(cx, g, pm.m, &e) == MIYURA_RIG_OK);
    const std::vector<MBone>& bn = pm.m.bones;
    const M3 I = ident3();
    std::vector<MiyuraRigPhysicsBody> bodies;
    std::vector<MiyuraRigPhysicsJoint> joints;
    // 头部静态球（偏移沿骨段）、髋部静态胶囊
    bodies.push_back(pmx_body(g, bn[static_cast<size_t>(pm.head)], static_cast<uint32_t>(pm.head), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_SPHERE, 1, 0,
                              0.125, 0, I, mk(0.0, 0.1, 0.0) * 1.0, rm));
    bodies.push_back(pmx_body(g, bn[static_cast<size_t>(pm.hips)], static_cast<uint32_t>(pm.hips), MIYURA_RIG_PBODY_STATIC, MIYURA_RIG_SHAPE_CAPSULE, 2, 0,
                              0.125, 0.125, I, mk(0.0, -0.0625, 0.0), rm));
    // 动态刚体：局部偏移取 0（刚体中心在骨头位置）；用沿骨段方向的偏移让局部几何非平凡
    uint32_t hb[2][3], sk[2][3];
    for (int s = 0; s < 2; ++s)
        for (int k = 0; k < 3; ++k) {
            const size_t bi = static_cast<size_t>(pm.hair[s][k]);
            hb[s][k] = static_cast<uint32_t>(bodies.size());
            bodies.push_back(pmx_body(g, bn[bi], static_cast<uint32_t>(bi), MIYURA_RIG_PBODY_DYNAMIC, MIYURA_RIG_SHAPE_CAPSULE, 4, 1u << 1, 0.015 + 0.001 * k,
                                      0.05, I, mk(0.0, 0.04, 0.0), rm));
        }
    for (int s = 0; s < 2; ++s)
        for (int k = 0; k < 3; ++k) {
            const size_t bi = static_cast<size_t>(pm.skirt[s][k]);
            sk[s][k] = static_cast<uint32_t>(bodies.size());
            bodies.push_back(pmx_body(g, bn[bi], static_cast<uint32_t>(bi), k == 2 ? MIYURA_RIG_PBODY_DYNAMIC_ALIGNED : MIYURA_RIG_PBODY_DYNAMIC,
                                      MIYURA_RIG_SHAPE_SPHERE, 3, 1u << 1, 0.025, 0, I, mk(0.0, 0.05, 0.0), rm));
        }
    for (int s = 0; s < 2; ++s) {
        joints.push_back({0u, hb[s][0]});
        for (int k = 0; k < 2; ++k) joints.push_back({hb[s][k], hb[s][k + 1]});
        joints.push_back({1u, sk[s][0]});
        for (int k = 0; k < 2; ++k) joints.push_back({sk[s][k], sk[s][k + 1]});
    }
    CHECK(miyura_rig_set_physics_rig(cx.c, bodies.data(), static_cast<uint32_t>(bodies.size()), joints.data(), static_cast<uint32_t>(joints.size()), 0, &e) ==
          MIYURA_RIG_OK);
    // 世界碰撞体（同一参考模式）
    MiyuraRigWorldColliderPrim wc[2];
    std::memset(wc, 0, sizeof wc);
    for (int i = 0; i < 2; ++i) {
        const size_t bi = static_cast<size_t>(i == 0 ? pm.root : pm.hips);
        wc[i].bone_a = static_cast<uint32_t>(bi);
        wc[i].group = MIYURA_RIG_GROUP_UNSPECIFIED;
        wc[i].shape_hint = i == 0 ? MIYURA_RIG_WORLD_COLLIDER_SPHERE : MIYURA_RIG_WORLD_COLLIDER_BOX;
        wc[i].fallback_radius = g.host_len(0.05);
        const V3 dims = i == 0 ? mk(0.24, 0.24, 0.24) : mk(0.3, 0.1, 0.2);
        for (int k = 0; k < 3; ++k) wc[i].dimensions[k] = g.host_len(dims.v[k]);
        double W[16], R[16];
        body_world(g, bn[bi], axis_angle(mk(0, 0, 1), 0.25 * (i + 1)), mk(0.05, 0.1 + 0.1 * i, -0.04), rm, W, R);
        pack_conv(g, W, wc[i].world_matrix);
        pack_conv(g, R, wc[i].ref_bone_world);
    }
    CHECK(miyura_rig_add_world_collider_prims(cx.c, wc, 2, &e) == MIYURA_RIG_OK);
    cx.discover_group();
    MiyuraRigSelectOptions so{};
    so.struct_size = sizeof so;
    CHECK(miyura_rig_select_colliders(cx.c, &so, &e) == MIYURA_RIG_OK);
    CHECK(miyura_rig_run_preflight(cx.c, 0, &e) == MIYURA_RIG_OK);
    build_model_call(cx);
    b->ok = true;
    return b;
}

void equiv_pmx(uint32_t preset, const V3& origin, const char* name) {
    const PmxModel pm = make_pmx_model();
    Grp gc = make_grp(preset, 1.0), gs = make_grp(preset, 0.01);
    gc.origin = gs.origin = origin;
    gc.ref_s = 0.01;
    gc.init();
    gs.init();
    std::unique_ptr<Built> C0 = build_pmx(pm, gc, RefMode::Zero), S0 = build_pmx(pm, gs, RefMode::Zero);
    CHECK(C0->ok && S0->ok);
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK(miyura_rig_query_model_counts(S0->ctx.c, &mc) == MIYURA_RIG_OK);
    CHECK(mc.built_chain_count == 4u && mc.collider_count >= 4u);  // 2 发 + 2 裙；静态 2 + 世界 2（含拆分）
    char tag[96];
    // 带 / 不带 ref_bone_world：不带时走 arm_rest 分支（按 arm_world 旋转 + 平移还原参考骨世界矩阵）
    std::snprintf(tag, sizeof tag, "%s pmx ref=zero C vs S", name);
    compare_models(*C0, *S0, 1e-5, tag);
    for (RefMode rm : {RefMode::Rest, RefMode::Posed}) {
        std::unique_ptr<Built> Cr = build_pmx(pm, gc, rm), Sr = build_pmx(pm, gs, rm);
        const char* rn = rm == RefMode::Rest ? "rest" : "posed";
        std::snprintf(tag, sizeof tag, "%s pmx ref=%s C vs S", name, rn);
        compare_models(*Cr, *Sr, 1e-5, tag);
        // 带 ref（世界矩阵已含骨姿态）与不带 ref（由 arm_world 还原）得到同一份骨局部几何
        std::snprintf(tag, sizeof tag, "%s pmx S zero vs ref=%s", name, rn);
        compare_models(*S0, *Sr, 1e-5, tag);
        std::snprintf(tag, sizeof tag, "%s pmx C zero vs ref=%s", name, rn);
        compare_models(*C0, *Cr, 1e-5, tag);
    }
    // 会话：C / S 一致
    const Seq qc = make_seq(pm.m, gc, 30, 1.0f), qs = make_seq(pm.m, gs, 30, 1.0f);
    MiyuraRigSession* sc = new_sess(*C0);
    MiyuraRigSession* ss = new_sess(*S0);
    const Run rc = run_online(sc, qc), rs_ = run_online(ss, qs);
    std::snprintf(tag, sizeof tag, "%s pmx session", name);
    compare_runs(rc, rs_, 0.01, 1e-4, 1e-4, tag);
    miyura_rig_session_destroy(sc);
    miyura_rig_session_destroy(ss);
}

}  // namespace

TEST(arm_scale_equiv_pmx_blender) { equiv_pmx(MIYURA_RIG_HOST_PRESET_BLENDER, mk(0, 0, 0), "blender"); }
TEST(arm_scale_equiv_pmx_ue5) { equiv_pmx(MIYURA_RIG_HOST_PRESET_UE5, mk(-500.0, 250.0, 40.0), "ue5"); }

// 无碰撞、无拉伸、纯旋转驱动、blend_weight = 1 的自由摆动：FK 重建误差 < 1e-4 m（两组都要）
TEST(arm_scale_fk_error_free_swing) {
    const Model m = make_humanoid();
    for (uint32_t preset : {MIYURA_RIG_HOST_PRESET_BLENDER, MIYURA_RIG_HOST_PRESET_UE5}) {
        Opts o;
        o.colliders = false;
        o.nocoll_presets = true;
        o.x9_off = true;
        Run runs[2];
        double ss[2] = {1.0, 0.01};
        for (int k = 0; k < 2; ++k) {
            Grp g = make_grp(preset, ss[k]);
            if (k == 0) g.ref_s = 0.01;
            std::unique_ptr<Built> b = build_generic(m, g, o);
            CHECK(b->ok);
            MiyuraRigSession* s = new_sess(*b);
            runs[k] = run_online(s, make_seq(m, g, 60, 1.0f));
            miyura_rig_session_destroy(s);
            std::printf("  [armscale] free swing preset=%u s=%g: max_fk_head_error = %.3g m\n", preset, ss[k], static_cast<double>(runs[k].fk));
            CHECK(runs[k].fk < 1e-4f);
        }
        compare_runs(runs[0], runs[1], 0.01, 1e-4, 1e-4, "free swing C vs S");
    }
}

// s = 1：不调 set_armature_world（默认路径）与调 set_armature_world(identity) 在 reference_origin = 0 时逐位相同
TEST(arm_scale_default_path_equals_identity) {
    const Model m = make_humanoid();
    for (uint32_t preset : {MIYURA_RIG_HOST_PRESET_BLENDER, MIYURA_RIG_HOST_PRESET_UE5}) {
        Grp g0 = make_grp(preset, 1.0, false), g1 = g0;
        g0.call_arm = false;
        g0.t_m = g1.t_m = mk(0, 0, 0);
        g0.init();
        g1.init();
        std::unique_ptr<Built> A = build_generic(m, g0), B = build_generic(m, g1);
        CHECK(A->ok && B->ok);
        compare_models(*A, *B, 0.0, "default path vs identity arm_world (bitwise)");
        const Seq q = make_seq(m, g0, 30, 1.0f);
        MiyuraRigSession* sa = new_sess(*A);
        MiyuraRigSession* sb = new_sess(*B);
        const Run ra = run_online(sa, q), rb = run_online(sb, q);
        CHECK(bits_equal(ra.q, rb.q) && bits_equal(ra.p, rb.p));
        std::printf("  [armscale] default vs identity: sessions bitwise equal = %d\n", (bits_equal(ra.q, rb.q) && bits_equal(ra.p, rb.p)) ? 1 : 0);
        miyura_rig_session_destroy(sa);
        miyura_rig_session_destroy(sb);
    }
}

// ====================================================================== 验收项 2
namespace {

// 构造“带自定义列缩放 / 剪切”的 arm_world：列 c0 = (sx,0,0)，c1 = sy * (cosk, sqrt(1 - cosk^2), 0)，c2 = (0,0,sz)，左乘 Rx(90)
void arm_var(const Grp& g, int f, double sx, double sy, double sz, double cosk, double o[16]) {
    M3 L{};
    L.m[0][0] = sx;
    L.m[0][1] = sy * cosk;
    L.m[1][1] = sy * std::sqrt(1.0 - cosk * cosk);
    L.m[2][2] = sz;
    m4_make(mul3(g.Rarm(), L), g.arm_t(f), o);
}

MiyuraRigStatus try_arm_var(rs::Ctx& cx, const Grp& g, double sx, double sy, double sz, double cosk, uint32_t flags, MiyuraRigError* e) {
    double A[16];
    arm_var(g, 0, sx, sy, sz, cosk, A);
    Buf b(g.hc);
    b.mat(A);
    return miyura_rig_set_armature_world(cx.c, b.ptr(), flags, e);
}

const MiyuraRigStatus kInv = MIYURA_RIG_ERR_INVALID_ARGUMENT;

}  // namespace

TEST(arm_scale_modeling_rejections) {
    const Model m = make_humanoid();
    Opts o;
    o.colliders = false;
    const Grp gs = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.01);
    const double s = 0.01;
    MiyuraRigError e = new_err();

    // 未设宿主约定 -> WRONG_STATE
    {
        rs::Ctx cx;
        CHECK(set_arm(cx, gs, 0, 0, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    }

    // 参考：s = 0.01 的完整构建
    std::unique_ptr<Built> ref = build_generic(m, gs, o);
    CHECK(ref->ok);

    struct Case {
        const char* what;
        double sx, sy, sz, cosk;
        uint32_t code;
    };
    const Case cases[] = {
        {"non-uniform (1,1,1.01)", s, s, s * 1.01, 0.0, MIYURA_RIG_CODE_NON_UNIFORM_SCALE},
        {"non-uniform (1,1,2)", s, s, s * 2.0, 0.0, MIYURA_RIG_CODE_NON_UNIFORM_SCALE},
        {"shear cos 0.05", s, s, s, 0.05, MIYURA_RIG_CODE_NON_UNIFORM_SCALE},
        {"mirror (-1,1,1)", -s, s, s, 0.0, MIYURA_RIG_CODE_NON_RIGID},
        {"mirror (1,1,-1) * 0.01", s, s, -s, 0.0, MIYURA_RIG_CODE_NON_RIGID},
        {"zero column", s, s, 0.0, 0.0, MIYURA_RIG_CODE_NON_RIGID},
    };
    for (const Case& c : cases) {
        // 失败前先让 ctx 处于“s = 0.01 已设置并载入骨架”的状态，失败后一切不变
        std::unique_ptr<Built> b(new Built());
        b->g = gs;
        step_conv(*b);
        step_arm(*b);
        CHECK(load_skel(b->ctx, gs, m, &e) == MIYURA_RIG_OK);
        b->ctx.load_rules_file();
        e = new_err();
        const MiyuraRigStatus st = try_arm_var(b->ctx, gs, c.sx, c.sy, c.sz, c.cosk, 0, &e);
        if (st != kInv || e.code != c.code) std::fprintf(stderr, "    case '%s': status %d code %u (want %u)\n", c.what, st, e.code, c.code);
        CHECK(st == kInv);
        CHECK(e.code == c.code);
        // 失败不改状态：骨架仍有效（suggest 不报 WRONG_STATE），s = 0.01 仍生效，其后整条流水线与参考逐项一致
        CHECK(miyura_rig_suggest_candidates(b->ctx.c) == MIYURA_RIG_OK);
        step_rest(*b, m, o);
        CHECK(b->ok);
        compare_models(*b, *ref, 0.0, c.what);
    }

    // 底行 / NaN / 未知 flags
    {
        std::unique_ptr<Built> b(new Built());
        b->g = gs;
        step_conv(*b);
        double A[16];
        gs.arm_mat(0, A);
        Buf good(gs.hc);
        good.mat(A);
        Buf bad = good;
        bad.set_elem(3, 0.5);  // 列主序下标 3 = 第 4 行第 1 列
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, bad.ptr(), 0, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_MATRIX);
        bad = good;
        bad.set_elem(5, std::nan(""));
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, bad.ptr(), 0, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_MATRIX);
        bad = good;
        bad.set_elem(15, std::nan(""));
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, bad.ptr(), 0, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_MATRIX);
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, good.ptr(), 2u, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, good.ptr(), 0x80000000u, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
        // 空指针 ctx
        CHECK(miyura_rig_set_armature_world(nullptr, good.ptr(), 0, &e) == MIYURA_RIG_ERR_NULL_POINTER);
    }

    // 成功调用使已载入骨架作废；之后须重新 load_skeleton
    {
        std::unique_ptr<Built> b(new Built());
        b->g = gs;
        step_conv(*b);
        step_arm(*b);
        b->ctx.load_rules_file();
        CHECK(load_skel(b->ctx, gs, m, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_suggest_candidates(b->ctx.c) == MIYURA_RIG_OK);
        b->ctx.accept_suggestions();
        CHECK(miyura_rig_discover_chains(b->ctx.c, &e) == MIYURA_RIG_OK);
        step_arm(*b);  // 再次成功调用
        e = new_err();
        CHECK(miyura_rig_discover_chains(b->ctx.c, &e) == MIYURA_RIG_ERR_WRONG_STATE);
        CHECK(miyura_rig_suggest_candidates(b->ctx.c) == MIYURA_RIG_ERR_WRONG_STATE);
        step_rest(*b, m, o);  // 重新载入骨架后恢复
        CHECK(b->ok);
        compare_models(*b, *ref, 0.0, "re-set arm then reload == reference");
    }

    // arm_world = NULL：清除回 s = 1（不改变其他：载入 s = 1 的数据得到与默认路径相同的结果）
    {
        const Grp g1 = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0, false);
        Grp g1d = g1;
        g1d.call_arm = false;
        std::unique_ptr<Built> plain = build_generic(m, g1d, o);
        std::unique_ptr<Built> b(new Built());
        b->g = g1d;
        step_conv(*b);
        CHECK(set_arm(b->ctx, gs, 0, 0, &e) == MIYURA_RIG_OK);
        e = new_err();
        CHECK(miyura_rig_set_armature_world(b->ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
        step_rest(*b, m, o);
        CHECK(b->ok);
        compare_models(*b, *plain, 0.0, "arm_world = NULL clears to s = 1 (bitwise vs default path)");
        // 清除也使已载入骨架作废
        CHECK(miyura_rig_set_armature_world(b->ctx.c, nullptr, 0, &e) == MIYURA_RIG_OK);
        CHECK(miyura_rig_discover_chains(b->ctx.c, &e) == MIYURA_RIG_ERR_WRONG_STATE);
    }

    // 重新 set_host_convention 清除 s
    {
        const Grp g1 = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0, false);
        Grp g1d = g1;
        g1d.call_arm = false;
        std::unique_ptr<Built> plain = build_generic(m, g1d, o);
        std::unique_ptr<Built> b(new Built());
        b->g = g1d;
        step_conv(*b);
        CHECK(set_arm(b->ctx, gs, 0, 0, &e) == MIYURA_RIG_OK);
        step_conv(*b);  // 重设约定
        step_rest(*b, m, o);
        CHECK(b->ok);
        compare_models(*b, *plain, 0.0, "set_host_convention clears s (bitwise vs default path)");
    }
}

// UE5 预置（float64、列主序、左手、厘米）下的同一组建模期拦截
TEST(arm_scale_modeling_rejections_ue5) {
    const Grp g = make_grp(MIYURA_RIG_HOST_PRESET_UE5, 0.01);
    const double s = 0.01;
    struct Case {
        double sx, sy, sz, cosk;
        uint32_t code;
    };
    const Case cases[] = {
        {s, s, s * 1.01, 0.0, MIYURA_RIG_CODE_NON_UNIFORM_SCALE}, {s, s, s * 2.0, 0.0, MIYURA_RIG_CODE_NON_UNIFORM_SCALE},
        {s, s, s, 0.05, MIYURA_RIG_CODE_NON_UNIFORM_SCALE},       {-s, s, s, 0.0, MIYURA_RIG_CODE_NON_RIGID},
        {s, s, -s, 0.0, MIYURA_RIG_CODE_NON_RIGID},               {s, s, 0.0, 0.0, MIYURA_RIG_CODE_NON_RIGID},
    };
    rs::Ctx cx;
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_set_host_convention(cx.c, &g.hc, &e) == MIYURA_RIG_OK);
    for (const Case& c : cases) {
        e = new_err();
        CHECK(try_arm_var(cx, g, c.sx, c.sy, c.sz, c.cosk, 0, &e) == kInv);
        CHECK(e.code == c.code);
    }
    double A[16];
    g.arm_mat(0, A);
    Buf good(g.hc);
    good.mat(A);
    Buf bad = good;
    bad.set_elem(3, 0.5);
    e = new_err();
    CHECK(miyura_rig_set_armature_world(cx.c, bad.ptr(), 0, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_MATRIX);
    bad = good;
    bad.set_elem(0, std::nan(""));
    e = new_err();
    CHECK(miyura_rig_set_armature_world(cx.c, bad.ptr(), 0, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_MATRIX);
    e = new_err();
    CHECK(miyura_rig_set_armature_world(cx.c, good.ptr(), 2u, &e) == kInv && e.code == MIYURA_RIG_CODE_BAD_FLAGS);
    CHECK(miyura_rig_set_armature_world(cx.c, good.ptr(), 0, &e) == MIYURA_RIG_OK);
}

TEST(arm_scale_host_flag_and_input_space) {
    const Model m = make_humanoid();
    Opts o;
    o.colliders = false;
    MiyuraRigError e = new_err();

    // NO_ORTHONORMALIZE + s = 0.01 -> set_armature_world 报 400
    {
        Grp g = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.01);
        g.host_flags = MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE;
        g.init();
        rs::Ctx cx;
        CHECK(miyura_rig_set_host_convention(cx.c, &g.hc, &e) == MIYURA_RIG_OK);
        e = new_err();
        CHECK(set_arm(cx, g, 0, 0, &e) == kInv);
        CHECK(e.code == MIYURA_RIG_CODE_BAD_HOST_CONVENTION);
    }
    // NO_ORTHONORMALIZE + s = 1 正常（含建模、会话步进）
    {
        Grp g = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0);
        g.host_flags = MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE;
        g.init();
        std::unique_ptr<Built> b = build_generic(m, g, o);
        CHECK(b->ok);
        MiyuraRigSession* s = new_sess(*b);
        const Run r = run_online(s, make_seq(m, g, 10, 1.0f));
        CHECK(r.q.size() == 10u * r.nout * 4u);
        miyura_rig_session_destroy(s);
        // NO_ORTHONORMALIZE 的帧仍做 3x3 校验：缩放帧 -> 506；非均匀 -> 417
        s = new_sess(*b);
        const Seq q = make_seq(m, g, 3, 1.0f);
        double A[16];
        arm_var(g, 0, 0.01, 0.01, 0.01, 0.0, A);
        Buf bad(g.hc);
        bad.mat(A);
        std::vector<float> fq(r.nout * 4);
        e = new_err();
        CHECK(miyura_rig_session_step_online(s, q.mats[0].ptr(), bad.ptr(), &q.fi[0], fq.data(), nullptr, nullptr, &e) == kInv);
        CHECK(e.code == MIYURA_RIG_CODE_SCALE_MISMATCH);
        arm_var(g, 0, 1.0, 1.0, 1.5, 0.0, A);
        Buf bad2(g.hc);
        bad2.mat(A);
        e = new_err();
        CHECK(miyura_rig_session_step_online(s, q.mats[0].ptr(), bad2.ptr(), &q.fi[0], fq.data(), nullptr, nullptr, &e) == kInv);
        CHECK(e.code == MIYURA_RIG_CODE_NON_UNIFORM_SCALE);
        miyura_rig_session_destroy(s);
    }
    // INPUT_SPACE_WORLD + s = 0.01 -> session_create 报 501；ARMATURE 正常；s = 1 的 WORLD 正常
    {
        const Grp g = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.01);
        std::unique_ptr<Built> b = build_generic(m, g, o);
        CHECK(b->ok);
        MiyuraRigError ce = new_err();
        MiyuraRigSession* s = new_sess(*b, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_INPUT_SPACE_WORLD, &ce);
        CHECK(s == nullptr);
        ce = new_err();
        MiyuraRigSessionConfig cfg{};
        cfg.struct_size = sizeof cfg;
        CHECK(miyura_rig_session_config_default(&cfg) == MIYURA_RIG_OK);
        cfg.input_space = MIYURA_RIG_INPUT_SPACE_WORLD;
        MiyuraRigSession* sw = nullptr;
        CHECK(miyura_rig_session_create(b->ctx.c, &cfg, &sw, &ce) == kInv);
        CHECK(ce.code == MIYURA_RIG_CODE_BAD_SESSION_CONFIG && sw == nullptr);
        s = new_sess(*b);
        CHECK(s != nullptr);
        miyura_rig_session_destroy(s);
        const Grp g1 = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0);
        std::unique_ptr<Built> b1 = build_generic(m, g1, o);
        s = new_sess(*b1, MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP, MIYURA_RIG_INPUT_SPACE_WORLD);
        CHECK(s != nullptr);
        miyura_rig_session_destroy(s);
    }
}

namespace {

struct Fixture {
    Model m;
    Grp g;
    std::unique_ptr<Built> b;
    Fixture() {
        m = make_humanoid();
        g = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.01);
        Opts o;
        o.colliders = false;
        b = build_generic(m, g, o);
    }
};

Buf arm_buf(const Grp& g, int f, double sx, double sy, double sz, double cosk) {
    double A[16];
    arm_var(g, f, sx, sy, sz, cosk, A);
    Buf b(g.hc);
    b.mat(A);
    return b;
}

}  // namespace

// 帧级：声明 s = 0.01 的会话，坏帧 -> 506 / 417，原子（输出不写、会话不变、逐位）
TEST(arm_scale_frame_mismatch_online) {
    Fixture fx;
    CHECK(fx.b->ok);
    const int N = 14, BAD = 6;
    const Seq seq = make_seq(fx.m, fx.g, N, 1.0f);

    // 参考会话：从未见过坏帧
    MiyuraRigSession* ref = new_sess(*fx.b);
    const Run rr = run_online(ref, seq);
    const uint32_t nout = rr.nout;

    struct Bad {
        const char* what;
        double sx, sy, sz, cosk;
        uint32_t code;
        bool accepted;
    };
    const double s = 0.01;
    const Bad bads[] = {
        {"scale 0.0102 (2%)", 0.0102, 0.0102, 0.0102, 0.0, MIYURA_RIG_CODE_SCALE_MISMATCH, false},
        {"scale 0.0098 (-2%)", 0.0098, 0.0098, 0.0098, 0.0, MIYURA_RIG_CODE_SCALE_MISMATCH, false},
        {"scale 1 (declared 0.01)", 1.0, 1.0, 1.0, 0.0, MIYURA_RIG_CODE_SCALE_MISMATCH, false},
        {"rel diff 5e-4 accepted", s * (1.0 + 5e-4), s * (1.0 + 5e-4), s * (1.0 + 5e-4), 0.0, 0u, true},
        {"non-uniform (1,1,1.01)", s, s, s * 1.01, 0.0, MIYURA_RIG_CODE_NON_UNIFORM_SCALE, false},
        {"shear 0.05", s, s, s, 0.05, MIYURA_RIG_CODE_NON_UNIFORM_SCALE, false},
        {"mirror", -s, s, s, 0.0, MIYURA_RIG_CODE_NON_RIGID, false},
    };
    for (const Bad& bd : bads) {
        MiyuraRigSession* sx = new_sess(*fx.b);
        std::vector<float> q(nout * 4), p(nout * 3), got_q, got_p;
        // 先送 0..BAD-1 帧
        for (int i = 0; i < BAD; ++i) {
            CHECK(miyura_rig_session_step_online(sx, seq.mats[static_cast<size_t>(i)].ptr(), seq.arms[static_cast<size_t>(i)].ptr(), &seq.fi[static_cast<size_t>(i)],
                                                 q.data(), p.data(), nullptr, nullptr) == MIYURA_RIG_OK);
            got_q.insert(got_q.end(), q.begin(), q.end());
            got_p.insert(got_p.end(), p.begin(), p.end());
        }
        // 坏帧：输出缓冲预填哨兵
        const Buf badarm = arm_buf(fx.g, BAD, bd.sx, bd.sy, bd.sz, bd.cosk);
        std::fill(q.begin(), q.end(), 777.0f);
        std::fill(p.begin(), p.end(), 888.0f);
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        st.max_fk_head_error = 555.0f;
        MiyuraRigError e = new_err();
        const MiyuraRigStatus rc = miyura_rig_session_step_online(sx, seq.mats[BAD].ptr(), badarm.ptr(), &seq.fi[BAD], q.data(), p.data(), &st, &e);
        if (bd.accepted) {
            CHECK(rc == MIYURA_RIG_OK);
            // 5e-4 帧被接受：输出写入；会话已前进，不再与参考做逐位比较，只确认继续运行
            for (int i = BAD + 1; i < N; ++i)
                CHECK(miyura_rig_session_step_online(sx, seq.mats[static_cast<size_t>(i)].ptr(), seq.arms[static_cast<size_t>(i)].ptr(),
                                                     &seq.fi[static_cast<size_t>(i)], q.data(), p.data(), nullptr, nullptr) == MIYURA_RIG_OK);
            miyura_rig_session_destroy(sx);
            continue;
        }
        if (rc != kInv || e.code != bd.code) std::fprintf(stderr, "    bad frame '%s': status %d code %u (want %u)\n", bd.what, rc, e.code, bd.code);
        CHECK(rc == kInv);
        CHECK(e.code == bd.code);
        CHECK(e.object_kind == MIYURA_RIG_OBJECT_FRAME);
        CHECK(e.frame_index == BAD);
        for (float x : q) CHECK(x == 777.0f);
        for (float x : p) CHECK(x == 888.0f);
        CHECK(st.max_fk_head_error == 555.0f);
        // 会话不变：之后继续送正确帧，结果与参考会话逐位相同
        for (int i = BAD; i < N; ++i) {
            CHECK(miyura_rig_session_step_online(sx, seq.mats[static_cast<size_t>(i)].ptr(), seq.arms[static_cast<size_t>(i)].ptr(), &seq.fi[static_cast<size_t>(i)],
                                                 q.data(), p.data(), nullptr, nullptr) == MIYURA_RIG_OK);
            got_q.insert(got_q.end(), q.begin(), q.end());
            got_p.insert(got_p.end(), p.begin(), p.end());
        }
        CHECK(bits_equal(got_q, rr.q));
        CHECK(bits_equal(got_p, rr.p));
        miyura_rig_session_destroy(sx);
    }
    miyura_rig_session_destroy(ref);

    // 未声明 s（默认 1）而帧 arm_world 带 0.01 -> 506（同样 FRAME / frame_index）
    {
        const Grp g1 = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0);
        Opts o;
        o.colliders = false;
        std::unique_ptr<Built> b1 = build_generic(fx.m, g1, o);
        MiyuraRigSession* s1 = new_sess(*b1);
        const Seq q1 = make_seq(fx.m, g1, 4, 1.0f);
        std::vector<float> q(rr.nout * 4);
        CHECK(miyura_rig_session_step_online(s1, q1.mats[0].ptr(), q1.arms[0].ptr(), &q1.fi[0], q.data(), nullptr, nullptr, nullptr) == MIYURA_RIG_OK);
        const Buf bad = arm_buf(g1, 1, 0.01, 0.01, 0.01, 0.0);
        MiyuraRigError e = new_err();
        CHECK(miyura_rig_session_step_online(s1, q1.mats[1].ptr(), bad.ptr(), &q1.fi[1], q.data(), nullptr, nullptr, &e) == kInv);
        CHECK(e.code == MIYURA_RIG_CODE_SCALE_MISMATCH && e.object_kind == MIYURA_RIG_OBJECT_FRAME && e.frame_index == 1);
        miyura_rig_session_destroy(s1);
        // 同一未声明场景：不做 set_armature_world 的默认路径同样 506
        Grp gd = g1;
        gd.call_arm = false;
        std::unique_ptr<Built> bd = build_generic(fx.m, gd, o);
        s1 = new_sess(*bd);
        e = new_err();
        CHECK(miyura_rig_session_step_online(s1, q1.mats[0].ptr(), bad.ptr(), &q1.fi[0], q.data(), nullptr, nullptr, &e) == kInv);
        CHECK(e.code == MIYURA_RIG_CODE_SCALE_MISMATCH && e.frame_index == 0);
        miyura_rig_session_destroy(s1);
    }
}

TEST(arm_scale_frame_mismatch_bake) {
    Fixture fx;
    CHECK(fx.b->ok);
    const size_t N = 10, K = 6;
    const Seq seq = make_seq(fx.m, fx.g, static_cast<int>(N), 1.0f, 100);  // 帧号从 100 起，验证 err.frame_index 是帧号而不是下标
    MiyuraRigSession* ref = new_sess(*fx.b);
    const Run rr = run_bake(ref, seq);
    miyura_rig_session_destroy(ref);

    for (int variant = 0; variant < 3; ++variant) {
        Seq bad = seq;
        double A[16];
        if (variant == 0) arm_var(fx.g, static_cast<int>(K), 0.0102, 0.0102, 0.0102, 0.0, A);        // 缩放变化
        else if (variant == 1) arm_var(fx.g, static_cast<int>(K), 0.01, 0.01, 0.0105, 0.0, A);        // 非均匀
        else arm_var(fx.g, static_cast<int>(K), 0.01, 0.01, 0.01, 0.06, A);                           // 剪切
        Buf nb(fx.g.hc);
        nb.mat(A);
        bad.arms[K] = nb;
        Buf allm, alla;
        allm.f64 = alla.f64 = bad.mats[0].f64;
        for (size_t i = 0; i < N; ++i) {
            allm.f.insert(allm.f.end(), bad.mats[i].f.begin(), bad.mats[i].f.end());
            alla.f.insert(alla.f.end(), bad.arms[i].f.begin(), bad.arms[i].f.end());
        }
        MiyuraRigSession* s = new_sess(*fx.b);
        const uint32_t nout = out_count(s);
        std::vector<float> q(N * nout * 4, 777.0f), p(N * nout * 3, 888.0f);
        MiyuraRigError e = new_err();
        MiyuraRigFrameStats st{};
        st.struct_size = sizeof st;
        const MiyuraRigStatus rc = miyura_rig_session_bake_offline(s, allm.ptr(), alla.ptr(), bad.fi.data(), static_cast<uint32_t>(N), q.data(), p.data(), &st, &e);
        CHECK(rc == kInv);
        CHECK(e.code == (variant == 0 ? MIYURA_RIG_CODE_SCALE_MISMATCH : MIYURA_RIG_CODE_NON_UNIFORM_SCALE));
        CHECK(e.object_kind == MIYURA_RIG_OBJECT_FRAME);
        CHECK(e.frame_index == static_cast<int64_t>(100 + K));
        // 0..K-1 帧已写且与参考一致；K 及之后保持哨兵
        CHECK(std::memcmp(q.data(), rr.q.data(), K * nout * 4 * sizeof(float)) == 0);
        CHECK(std::memcmp(p.data(), rr.p.data(), K * nout * 3 * sizeof(float)) == 0);
        for (size_t i = K * nout * 4; i < q.size(); ++i) CHECK(q[i] == 777.0f);
        for (size_t i = K * nout * 3; i < p.size(); ++i) CHECK(p[i] == 888.0f);
        // 会话停在第 K-1 帧：从第 K 帧起送正确帧，与参考的后半段逐位一致
        std::vector<float> tail_q(q.begin(), q.begin() + static_cast<std::ptrdiff_t>(K * nout * 4)), tq(nout * 4), tp(nout * 3);
        for (size_t i = K; i < N; ++i) {
            CHECK(miyura_rig_session_step_online(s, seq.mats[i].ptr(), seq.arms[i].ptr(), &seq.fi[i], tq.data(), tp.data(), nullptr, nullptr) == MIYURA_RIG_OK);
            tail_q.insert(tail_q.end(), tq.begin(), tq.end());
        }
        CHECK(bits_equal(tail_q, rr.q));
        miyura_rig_session_destroy(s);
    }
}

TEST(arm_scale_update_params_topology) {
    const Model m = make_humanoid();
    Opts o;
    o.colliders = false;
    const Grp gs = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.01);
    std::unique_ptr<Built> b = build_generic(m, gs, o);
    CHECK(b->ok);
    MiyuraRigSession* s = new_sess(*b);
    MiyuraRigError e = new_err();
    CHECK(miyura_rig_session_update_params(s, b->ctx.c, &e) == MIYURA_RIG_OK);

    // s 不变：重建同一 s 的模型后热更新成功
    step_arm(*b);
    step_rest(*b, m, o);
    CHECK(b->ok);
    e = new_err();
    CHECK(miyura_rig_session_update_params(s, b->ctx.c, &e) == MIYURA_RIG_OK);

    // s 变（0.01 -> 0.02，骨架局部数据同步按新 s 换算，物理形体不变）：拓扑校验报 504
    b->g = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 0.02);
    step_arm(*b);
    step_rest(*b, m, o);
    CHECK(b->ok);
    e = new_err();
    CHECK(miyura_rig_session_update_params(s, b->ctx.c, &e) == kInv);
    CHECK(e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    // 失败后会话仍可继续用旧 s 的帧
    const Seq q = make_seq(m, gs, 3, 1.0f);
    std::vector<float> fq(out_count(s) * 4);
    CHECK(miyura_rig_session_step_online(s, q.mats[0].ptr(), q.arms[0].ptr(), &q.fi[0], fq.data(), nullptr, nullptr, nullptr) == MIYURA_RIG_OK);
    miyura_rig_session_destroy(s);

    // 反向：会话 s = 1，上下文改成 0.01 -> 504
    const Grp g1 = make_grp(MIYURA_RIG_HOST_PRESET_BLENDER, 1.0);
    std::unique_ptr<Built> b1 = build_generic(m, g1, o);
    MiyuraRigSession* s1 = new_sess(*b1);
    b1->g = gs;
    step_arm(*b1);
    step_rest(*b1, m, o);
    e = new_err();
    CHECK(miyura_rig_session_update_params(s1, b1->ctx.c, &e) == kInv && e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH);
    miyura_rig_session_destroy(s1);
}

// 零堆分配：s = 0.01 的 step_online（MANUAL_ONLY）与失败路径（506 / 417 / 402 / 504）
TEST(arm_scale_zero_alloc) {
    Fixture fx;
    CHECK(fx.b->ok);
    const int N = 12;
    const Seq seq = make_seq(fx.m, fx.g, N, 1.0f);
    MiyuraRigSession* s = new_sess(*fx.b, MIYURA_RIG_TIME_POLICY_MANUAL_ONLY);
    const uint32_t nout = out_count(s);
    std::vector<float> q(nout * 4), p(nout * 3);
    MiyuraRigFrameStats st{};
    st.struct_size = sizeof st;
    MiyuraRigError e = new_err();
    const Buf b506 = arm_buf(fx.g, 3, 0.0102, 0.0102, 0.0102, 0.0);
    const Buf b417 = arm_buf(fx.g, 3, 0.01, 0.01, 0.0105, 0.0);
    const Buf b417s = arm_buf(fx.g, 3, 0.01, 0.01, 0.01, 0.05);
    const Buf b402 = arm_buf(fx.g, 3, -0.01, 0.01, 0.01, 0.0);
    MiyuraRigStatus rc[5] = {};
    uint32_t codes[5] = {};
    MiyuraRigStatus good = MIYURA_RIG_OK;
    size_t allocs = 0;
    {
        AllocScope sc;
        for (int i = 0; i < 3; ++i) {
            if (miyura_rig_session_step_online(s, seq.mats[static_cast<size_t>(i)].ptr(), seq.arms[static_cast<size_t>(i)].ptr(), &seq.fi[static_cast<size_t>(i)], q.data(),
                                               p.data(), &st, &e) != MIYURA_RIG_OK)
                good = MIYURA_RIG_ERR_INTERNAL;
        }
        rc[0] = miyura_rig_session_step_online(s, seq.mats[3].ptr(), b506.ptr(), &seq.fi[3], q.data(), p.data(), &st, &e);
        codes[0] = e.code;
        rc[1] = miyura_rig_session_step_online(s, seq.mats[3].ptr(), b417.ptr(), &seq.fi[3], q.data(), p.data(), &st, &e);
        codes[1] = e.code;
        rc[2] = miyura_rig_session_step_online(s, seq.mats[3].ptr(), b417s.ptr(), &seq.fi[3], q.data(), p.data(), &st, &e);
        codes[2] = e.code;
        rc[3] = miyura_rig_session_step_online(s, seq.mats[3].ptr(), b402.ptr(), &seq.fi[3], q.data(), p.data(), &st, &e);
        codes[3] = e.code;
        for (int i = 3; i < N; ++i) {
            if (miyura_rig_session_step_online(s, seq.mats[static_cast<size_t>(i)].ptr(), seq.arms[static_cast<size_t>(i)].ptr(), &seq.fi[static_cast<size_t>(i)], q.data(),
                                               p.data(), &st, &e) != MIYURA_RIG_OK)
                good = MIYURA_RIG_ERR_INTERNAL;
        }
        allocs = sc.count();
    }
    CHECK(good == MIYURA_RIG_OK);
    CHECK(rc[0] == kInv && codes[0] == MIYURA_RIG_CODE_SCALE_MISMATCH);
    CHECK(rc[1] == kInv && codes[1] == MIYURA_RIG_CODE_NON_UNIFORM_SCALE);
    CHECK(rc[2] == kInv && codes[2] == MIYURA_RIG_CODE_NON_UNIFORM_SCALE);
    CHECK(rc[3] == kInv && codes[3] == MIYURA_RIG_CODE_NON_RIGID);
    std::printf("  [armscale] zero alloc: heap allocations in good + failing step_online = %zu\n", allocs);
    CHECK(allocs == 0u);

    // bake_offline 失败路径与 update_params 失败路径同样零分配
    {
        Buf allm, alla;
        allm.f64 = alla.f64 = seq.mats[0].f64;
        const size_t NB = 4;
        std::vector<MiyuraRigFrameInfo> fi;
        // 接在 N 之后的 4 个连续帧，其中第 2 帧缩放变化
        const Seq nxt = make_seq(fx.m, fx.g, static_cast<int>(N + NB), 1.0f);
        for (size_t i = 0; i < NB; ++i) {
            const size_t k = static_cast<size_t>(N) + i;
            allm.f.insert(allm.f.end(), nxt.mats[k].f.begin(), nxt.mats[k].f.end());
            const Buf& a = i == 2 ? b506 : nxt.arms[k];
            alla.f.insert(alla.f.end(), a.f.begin(), a.f.end());
            fi.push_back(nxt.fi[k]);
        }
        std::vector<float> bq(NB * nout * 4), bp(NB * nout * 3);
        MiyuraRigStatus brc = MIYURA_RIG_OK;
        uint32_t bcode = 0;
        int64_t bframe = -1;
        size_t ballocs = 0;
        {
            AllocScope sc;
            brc = miyura_rig_session_bake_offline(s, allm.ptr(), alla.ptr(), fi.data(), static_cast<uint32_t>(NB), bq.data(), bp.data(), &st, &e);
            bcode = e.code;
            bframe = e.frame_index;
            ballocs = sc.count();
        }
        CHECK(brc == kInv && bcode == MIYURA_RIG_CODE_SCALE_MISMATCH && bframe == static_cast<int64_t>(N) + 2);
        CHECK(ballocs == 0u);
    }
    miyura_rig_session_destroy(s);
}

TFW_MAIN()
