// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X7（H1 椭圆锥）与 X8（K3 轴向弹性）测试共用工具。头文件内联，不单独成为测试程序。
// 参考值（oracle）按规格公式在测试侧独立编码（四则运算 + 核心的正确舍入 sqrt/sin/cos/atan2，不用 libm 超越函数）。
#pragma once

#include <cstdint>
#include <cstring>
#include <cstdlib>
#include <functional>
#include <new>
#include <memory>
#include <string>
#include <vector>

#include "core/myr_instance.h"
#include "core/myr_stages.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "myr_r3_common.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "test_util.h"
#include "tfw.h"

namespace x78 {

using namespace tu;
using r3::Bytes;
using r3::Inst;
using r3::Params;
using r3::Setup;

inline uint32_t fb(float f) { return tfw::fbits(f); }

// ---------------------------------------------------------------- 参数块构造
struct Cone {
    float c0 = 0.0f, c1 = 0.0f, a0 = -1.0f, a1 = -1.0f, beta = 0.0f;
};
struct Elas {
    float rmax = 1.0f, rmin = 1.0f, k = 0.0f;
};
// X7：struct_size 缺省为 12 + 20 * n
inline Params x7_params(const std::vector<Cone>& v, int64_t struct_size = -1, int64_t count = -1, uint32_t reserved = 0) {
    Params p;
    p.w.push_back(struct_size >= 0 ? static_cast<uint32_t>(struct_size) : static_cast<uint32_t>(12 + 20 * v.size()));
    p.w.push_back(count >= 0 ? static_cast<uint32_t>(count) : static_cast<uint32_t>(v.size()));
    p.w.push_back(reserved);
    for (const Cone& c : v) {
        p.w.push_back(fb(c.c0));
        p.w.push_back(fb(c.c1));
        p.w.push_back(fb(c.a0));
        p.w.push_back(fb(c.a1));
        p.w.push_back(fb(c.beta));
    }
    return p;
}
inline Params x8_params(const std::vector<Elas>& v, int64_t struct_size = -1, int64_t count = -1, uint32_t reserved = 0) {
    Params p;
    p.w.push_back(struct_size >= 0 ? static_cast<uint32_t>(struct_size) : static_cast<uint32_t>(12 + 12 * v.size()));
    p.w.push_back(count >= 0 ? static_cast<uint32_t>(count) : static_cast<uint32_t>(v.size()));
    p.w.push_back(reserved);
    for (const Elas& e : v) {
        p.w.push_back(fb(e.rmax));
        p.w.push_back(fb(e.rmin));
        p.w.push_back(fb(e.k));
    }
    return p;
}

inline uint32_t nonroot_total(const Model& m) {
    uint32_t t = 0;
    for (const auto& c : m.chains) t += c.node_count - 1;
    return t;
}

// ---------------------------------------------------------------- 错误定位
struct Det {
    MiyuraStatus st;
    MiyuraErrorDetail d;
};
inline Det validate(const MiyuraInstanceConfig* cfg) {
    Det r;
    r.d = r3::sentinel_detail();
    r.st = miyura_validate_config(cfg, &r.d);
    return r;
}
inline bool detail_is(const MiyuraErrorDetail& d, MiyuraStatus st, uint32_t stage, uint32_t sub, uint32_t field,
                      int32_t chain, int32_t node, int32_t item, int32_t elem) {
    return d.status == st && d.stage == stage && d.substage == sub && d.field_code == field && d.chain_index == chain &&
           d.node_index == node && d.item_index == item && d.element_index == elem;
}

// ---------------------------------------------------------------- 测试侧 oracle：X7
struct X7Oracle {
    Cone k;
};
// 逐字按（测试侧独立编码）。*ext 恒被赋值（aim_segment 调用约定）
inline void x7_mid(void* ctx, miyura::V3, float* th0, float* th1, bool* ext) {
    const Cone& k = static_cast<X7Oracle*>(ctx)->k;
    *ext = false;
    if (k.a0 == -1.0f) return;
    float d0 = *th0 - k.c0, d1 = *th1 - k.c1;
    float u0 = d0 / k.a0, u1 = d1 / k.a1;
    float q = (u0 * u0) + (u1 * u1);
    float r0 = 1.0f - k.beta;
    float q0 = r0 * r0;
    if (!(q > q0)) return;
    float r = miyura::sqrt_f32(q);
    if (!(r > r0)) return;
    float s;
    if (k.beta == 0.0f) {
        s = 1.0f / r;
    } else {
        float e = r - r0;
        float den = k.beta + e;
        float r_out = r0 + ((k.beta * e) / den);
        if (r_out > 1.0f) r_out = 1.0f;
        s = r_out / r;
    }
    if (!(s < 1.0f)) return;
    float n0 = k.c0 + (d0 * s), n1 = k.c1 + (d1 * s);
    if (n0 != *th0 || n1 != *th1) {
        *th0 = n0;
        *th1 = n1;
        *ext = true;
    }
}

// 单个非根节点的 oracle（根基矩阵由零欧拉角构造，M_parent = I）。p_pre 为进入前的节点位置
struct JointResult {
    miyura::V3 p;        // 之后的节点位置
    miyura::M4 Mseg;
    bool box = false, ext = false, compressed = false;
    float th0 = 0, th1 = 0;  // 进入之前的 (θ0, θ1)（经 H1 后）
};
inline JointResult joint_oracle(miyura::V3 p_pre, uint8_t axis, const float hmin[2], const float hmax[2], float Ldes,
                                const Cone* cone) {
    using namespace miyura;
    JointResult r;
    const M4 Mcur = build_root_basis(m4_identity(), V3{0.0f, 0.0f, 0.0f}, V3{0.0f, 0.0f, 0.0f});
    const V3 p0 = transform_point(m4_identity(), V3{0.0f, 0.0f, 0.0f});
    const V3 v = inverse_point(Mcur, p_pre);
    X7Oracle oc;
    if (cone) oc.k = *cone;
    AimMid mid{x7_mid, &oc};
    bool ext = false, box = false;
    r.Mseg = aim_segment(Mcur, v, axis, true, hmin, hmax, &box, cone ? &mid : nullptr, &ext);
    const float q = len2(sub(p_pre, p0));
    const float qdes = Ldes * Ldes;
    const bool comp = q < qdes;
    const float Lout = comp ? Ldes : sqrt_f32(q);
    const M4 Mn = translate_x(r.Mseg, Lout);
    r.p = (box || ext || comp) ? translation(Mn) : p_pre;
    r.box = box;
    r.ext = ext;
    r.compressed = comp;
    return r;
}

// 由角度 (θ0, θ1) 生成位于单位球面上的方向（测试侧输入数据，用核心 sin/cos）
inline miyura::V3 dir_from_angles(uint8_t axis, float th0, float th1) {
    float c0 = miyura::cos_f32(th0), s0 = miyura::sin_f32(th0), c1 = miyura::cos_f32(th1), s1 = miyura::sin_f32(th1);
    if (axis == 0) return miyura::V3{c0 * c1, c0 * s1, -s0};
    return miyura::V3{c0 * c1, s1, -(s0 * c1)};
}

// 单链 N = 2 的模型：零重力/零刚度/零阻尼，根基零欧拉角（链沿 +X），轴序可选
inline Model line_model(uint32_t chains, float L, uint8_t axis = 0) {
    Model m;
    for (uint32_t c = 0; c < chains; ++c) {
        m.add_chain(2, L);
        m.chains[c].base_root_rotation = {0.0f, 0.0f, 0.0f};
        m.chains[c].gravity = 0.0f;
        m.chains[c].stiffness = 0.0f;
        m.chains[c].air_resistance = 0.0f;
        m.chains[c].wetness = 0.0f;
        m.chains[c].chain_friction = 0.0f;
        m.nodes[c][0].rotation_axis_order = axis;
        m.nodes[c][0].rest_local_target = {L, 0.0f, 0.0f};
    }
    m.finalize();
    return m;
}
inline void make_group(Model& m, uint32_t c) {
    m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
    m.chains[c].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
    m.finalize();
}

inline uint64_t completed(const MiyuraInstance* inst) {
    return *miyura::make_state_view(inst->layout, inst->state).completed_steps;
}
inline miyura::V3 node_p(const MiyuraInstance* inst, uint32_t flat) {
    return miyura::make_state_view(inst->layout, inst->state).p[flat];
}

// 一帧：dt、每链重置模式与重置姿态列表（pose[c] 为空则无列表）
struct FrameSpec {
    float dt = 1.0f;
    uint8_t pause = 0;
    std::vector<uint8_t> reset;                       // 每链 reset_mode（缺省 0）
    std::vector<std::vector<MiyuraResetPose>> pose;   // 每链
    std::vector<std::vector<MiyuraVec3>> force;       // 每链：节点 1.. 的外力
};
inline Frame build_frame(const Model& m, uint64_t idx, const FrameSpec& s) {
    Frame f = make_frame(m, idx, s.dt);
    f.in.pause = s.pause;
    for (size_t c = 0; c < m.chains.size(); ++c) {
        if (c < s.reset.size()) f.ctl[c].reset_mode = s.reset[c];
        if (c < s.pose.size()) f.poses[c] = s.pose[c];
        if (c < s.force.size()) f.forces[c] = s.force[c];
    }
    f.finalize();
    return f;
}
inline MiyuraStatus step_spec(MiyuraInstance* inst, const Model& m, const FrameSpec& s, Output* out) {
    Frame f = build_frame(m, completed(inst) + 1, s);
    return miyura_step(inst, &f.in, &out->out);
}
inline MiyuraResetPose rpose(miyura::V3 p) {
    MiyuraResetPose r{};
    r.local_position = MiyuraVec3{p.x, p.y, p.z};
    return r;
}

inline Bytes base_area(const MiyuraInstance* inst) {
    // 基础区，排除创建期内嵌的两项摘要（含扩展摘要；比对范围）
    const miyura::StateLayout& L = inst->layout;
    Bytes r(inst->state, inst->state + L.model_digest);
    r.insert(r.end(), inst->state + L.chain_flags, inst->state + L.float_end);
    return r;
}


// ---------------------------------------------------------------- 中性/未触及等价序列
// base[k]：各实例的创建配置（同一模型，扩展选择不同）；hot[k]：同一模型的热参数改动版（tweak_hot），用于热更新。
// 序列含：延迟预热、立即预热、重置（存档姿态 / 姿态列表）、暂停、零步长、非单位步长、策略 2 多子步、
// 存档恢复、两次无重置热更新。每步对全部实例逐位比较输出、状态码；末尾比较基础区与帧统计。
inline MiyuraWarmupInput warm_input(const Frame& f) {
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

inline void equiv_sequence(const std::vector<Setup*>& base, const std::vector<Setup*>& hot, int events = 120,
                           bool pose_resets = true) {
    const Model& M = base[0]->m;
    std::vector<std::unique_ptr<Inst>> in;
    for (Setup* s : base) in.emplace_back(new Inst(s->config()));
    for (auto& i : in)
        if (!i->p) return;
    const size_t n = in.size();
    std::vector<Bytes> snap;
    auto fail = [&](const char* what, int e, size_t k) {
        tfw::report_fail(__FILE__, __LINE__, std::string(what) + " event " + std::to_string(e) + " inst " + std::to_string(k));
    };
    for (int e = 1; e <= events; ++e) {
        tfw::checks()++;
        if (e == 1)
            for (auto& i : in) miyura_set_deferred_warmup(i->p, 3);
        if (e == 50 || e == 90) {
            for (size_t k = 0; k < n; ++k) {
                Setup* s = (e == 50) ? hot[k] : base[k];
                MiyuraStatus st = miyura_update_params(in[k]->p, s->config(), nullptr);
                if (st != MIYURA_OK) fail("update_params", e, k);
            }
        }
        if (e == 70)
            for (auto& i : in) snap.push_back(r3::save(i->p));
        if (e == 74)
            for (size_t k = 0; k < n; ++k)
                if (r3::load(in[k]->p, snap[k]) != MIYURA_OK) fail("load", e, k);
        FrameSpec fs;
        fs.dt = 1.0f;
        if (e % 7 == 0) fs.dt = 0.5f;
        if (e % 19 == 0) fs.dt = 2.0f;
        fs.reset.assign(M.chains.size(), 0);
        if (e % 13 == 0) fs.pause = 1;
        if (e % 11 == 0) {
            fs.dt = 0.0f;
            fs.reset[0] = 1;
        }
        if (pose_resets && e % 17 == 0) {
            fs.dt = 0.0f;
            fs.pause = 0;
            fs.pose.resize(M.chains.size());
            for (size_t c = 0; c < M.chains.size(); ++c) {
                fs.reset[c] = 2;
                for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                    fs.pose[c].push_back(rpose(miyura::V3{0.05f * static_cast<float>(i), -0.02f * static_cast<float>(i), 0.01f}));
            }
        }
        fs.force.resize(M.chains.size());
        for (size_t c = 0; c < M.chains.size(); ++c)
            for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                fs.force[c].push_back(MiyuraVec3{0.004f * static_cast<float>((e + static_cast<int>(i)) % 5), -0.003f * static_cast<float>(e % 3), 0.002f * static_cast<float>(c)});
        std::vector<Bytes> outs(n);
        std::vector<MiyuraStatus> sts(n);
        const uint64_t idx = completed(in[0]->p) + 1;
        Frame f = build_frame(M, idx, fs);
        for (uint32_t id : {7u, 8u, 9u, 10u}) f.bones.push_back(MiyuraBoneTransform{id, mat_translate(0.05f, -0.1f, 0.0f)});
        f.finalize();
        for (size_t k = 0; k < n; ++k) {
            Output o(total_nodes(M), total_terminals(M));
            o.fill(0xAB);
            if (e == 30) {
                MiyuraWarmupInput w = warm_input(f);
                sts[k] = miyura_warmup(in[k]->p, &w, 4, &o.out);
            } else if (e % 5 == 0 && e != 0) {
                MiyuraTimeAdvanceInput a = r3::adv_of(f);
                uint32_t subs = 0;
                sts[k] = miyura_advance_time(in[k]->p, 0.04f, &a, &o.out, &subs);
            } else {
                sts[k] = miyura_step(in[k]->p, &f.in, &o.out);
            }
            outs[k] = o.bytes();
        }
        for (size_t k = 1; k < n; ++k) {
            if (sts[k] != sts[0]) fail("status", e, k);
            if (outs[k] != outs[0]) fail("output", e, k);
        }
    }
    const Bytes b0 = base_area(in[0]->p);
    for (size_t k = 1; k < n; ++k) {
        tfw::checks()++;
        if (base_area(in[k]->p) != b0) fail("base area", events, k);
        if (r3::read_out(in[k]->p, M) != r3::read_out(in[0]->p, M)) fail("read_output", events, k);
        for (int32_t c = -1; c < static_cast<int32_t>(M.chains.size()); ++c) {
            MiyuraFrameStats a{}, b{};
            a.struct_size = b.struct_size = sizeof a;
            miyura_read_frame_stats(in[0]->p, c, &a);
            miyura_read_frame_stats(in[k]->p, c, &b);
            tfw::checks()++;
            if (std::memcmp(&a, &b, sizeof a) != 0) fail("frame stats", events, k);
        }
    }
}


// ---------------------------------------------------------------- 零堆分配计数：全局 operator new/delete 替换（每个测试程序只含一份）
inline thread_local bool g_track = false;
inline thread_local size_t g_count = 0;
struct AllocScope {
    AllocScope() {
        g_count = 0;
        g_track = true;
    }
    ~AllocScope() { g_track = false; }
    size_t count() const { return g_count; }
};
inline void* raw_alloc(size_t sz, size_t align) {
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
inline void raw_free(void* p) noexcept {
    if (!p) return;
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

}  // namespace x78

#define X78_ALLOC_OVERRIDES()                                                                                       void* operator new(std::size_t sz) {                                                                                if (void* p = x78::raw_alloc(sz, 16)) return p;                                                                 throw std::bad_alloc();                                                                                     }                                                                                                               void* operator new[](std::size_t sz) {                                                                              if (void* p = x78::raw_alloc(sz, 16)) return p;                                                                 throw std::bad_alloc();                                                                                     }                                                                                                               void* operator new(std::size_t sz, std::align_val_t al) {                                                           if (void* p = x78::raw_alloc(sz, static_cast<size_t>(al))) return p;                                            throw std::bad_alloc();                                                                                     }                                                                                                               void* operator new[](std::size_t sz, std::align_val_t al) {                                                         if (void* p = x78::raw_alloc(sz, static_cast<size_t>(al))) return p;                                            throw std::bad_alloc();                                                                                     }                                                                                                               void operator delete(void* p) noexcept { x78::raw_free(p); }                                                    void operator delete[](void* p) noexcept { x78::raw_free(p); }                                                  void operator delete(void* p, std::size_t) noexcept { x78::raw_free(p); }                                       void operator delete[](void* p, std::size_t) noexcept { x78::raw_free(p); }                                     void operator delete(void* p, std::align_val_t) noexcept { x78::raw_free(p); }                                  void operator delete[](void* p, std::align_val_t) noexcept { x78::raw_free(p); }                                void operator delete(void* p, std::size_t, std::align_val_t) noexcept { x78::raw_free(p); }                     void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { x78::raw_free(p); }
