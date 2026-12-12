// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X10（P2 外部抓取）与 X3（P2 位移包络/背挡）测试共用工具。头文件内联，不单独成为测试程序。
// 复用 x78_common.h 的模型/帧/错误定位/中性序列/零堆分配计数；本文件补：参数块与每帧块构造、位置记录缓冲、单分阶段链模型。
#pragma once

#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <vector>

#include "core/myr_ext.h"
#include "myr_x78_common.h"

namespace x103 {

using namespace x78;
using miyura::V3;

constexpr uint32_t F_RA = 0x80000021u;     // 全 12 点调用序列记录夹具（未列表，排在 X10/X2/X3 之后）
constexpr uint32_t F_POS_A = 0x80000025u;  // 位置记录夹具（参数块 {8, point}）
constexpr uint32_t F_POS_B = 0x80000026u;
constexpr uint32_t PT_P2 = miyura::ext::PT_P2;
constexpr uint32_t PT_P3 = miyura::ext::PT_P3;

inline float ffb(uint32_t u) { return tfw::ffrom(u); }
inline Params rec_params(uint32_t point) {
    Params p;
    p.w = {8u, point};
    return p;
}

// ---------------------------------------------------------------- X10 参数块与每帧块
inline Params x10_params(uint32_t max_targets, float gws = 1.0f, float mpd = -1.0f, uint32_t reserved = 0, int64_t ss = -1) {
    Params p;
    p.w = {ss >= 0 ? static_cast<uint32_t>(ss) : 20u, max_targets, fb(gws), fb(mpd), reserved};
    return p;
}
struct Tg {
    uint32_t chain = 0, node = 1;
    float x = 0, y = 0, z = 0;
    float w = 1.0f;
    float cap = -1.0f;
    uint32_t flags = 0;
};
inline std::vector<uint32_t> x10_words(const std::vector<Tg>& t, int64_t ss = -1, int64_t K = -1, uint32_t reserved = 0) {
    std::vector<uint32_t> w;
    w.push_back(ss >= 0 ? static_cast<uint32_t>(ss) : static_cast<uint32_t>(12 + 32 * t.size()));
    w.push_back(K >= 0 ? static_cast<uint32_t>(K) : static_cast<uint32_t>(t.size()));
    w.push_back(reserved);
    for (const Tg& g : t) {
        w.push_back(g.chain);
        w.push_back(g.node);
        w.push_back(fb(g.x));
        w.push_back(fb(g.y));
        w.push_back(fb(g.z));
        w.push_back(fb(g.w));
        w.push_back(fb(g.cap));
        w.push_back(g.flags);
    }
    return w;
}

// 每帧扩展块集合：块数据在此持有；attach 后 Frame 内指针指向本对象，本对象须存活到步进结束
struct Blocks {
    std::vector<std::vector<uint32_t>> data;
    std::vector<uint32_t> ids, bytes;
    std::vector<MiyuraExtensionFrameBlock> blk;
    Blocks() = default;
    Blocks(const Blocks&) = delete;
    Blocks& operator=(const Blocks&) = delete;
    void add(uint32_t id, std::vector<uint32_t> words, uint32_t data_bytes = 0) {
        ids.push_back(id);
        bytes.push_back(data_bytes != 0 ? data_bytes : static_cast<uint32_t>(4 * words.size()));
        data.push_back(std::move(words));
    }
    void build() {
        blk.clear();
        for (size_t i = 0; i < data.size(); ++i) {
            MiyuraExtensionFrameBlock b{};
            b.struct_size = sizeof b;
            b.extension_id = ids[i];
            b.data_bytes = bytes[i];
            b.data = data[i].data();
            blk.push_back(b);
        }
    }
    void attach(Frame& f) {
        build();
        f.in.extension_frame_count = static_cast<uint32_t>(blk.size());
        f.in.extension_frames = blk.empty() ? nullptr : blk.data();
    }
    void attach(MiyuraTimeAdvanceInput& a) {
        build();
        a.extension_frame_count = static_cast<uint32_t>(blk.size());
        a.extension_frames = blk.empty() ? nullptr : blk.data();
    }
};

// ---------------------------------------------------------------- 位置/调用记录
struct Trace {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Trace() : ev(8192), pool(1u << 16) {
        t.events = ev.data();
        t.event_capacity = static_cast<uint32_t>(ev.size());
        t.pool = pool.data();
        t.pool_capacity = static_cast<uint32_t>(pool.size());
    }
    Trace(const Trace&) = delete;
    Trace& operator=(const Trace&) = delete;
    void attach(MiyuraInstance* i) { i->test_ext_trace = &t; }
    void clear() {
        t.event_count = 0;
        t.pool_count = 0;
        t.overflow = 0;
    }
    // 第一条匹配事件携带的位置
    bool pos(uint32_t pt, uint32_t chain, uint32_t id, std::vector<float>* out) const {
        for (uint32_t i = 0; i < t.event_count; ++i) {
            const miyura::ext::ExtTraceEvent& e = ev[i];
            if (e.point != pt || e.chain != chain || e.ext_id != id) continue;
            out->assign(pool.begin() + e.pos_first, pool.begin() + e.pos_first + e.pos_count);
            return true;
        }
        return false;
    }
};
inline V3 v3at(const std::vector<float>& f, uint32_t k) { return V3{f[3 * k], f[3 * k + 1], f[3 * k + 2]}; }
inline bool same_v3(V3 a, V3 b) { return fb(a.x) == fb(b.x) && fb(a.y) == fb(b.y) && fb(a.z) == fb(b.z); }
inline bool near3(V3 a, V3 b, float tol) {
    auto n = [&](float u, float v) { return (u > v ? u - v : v - u) <= tol; };
    return n(a.x, b.x) && n(a.y, b.y) && n(a.z, b.z);
}

// ---------------------------------------------------------------- 模型与帧
// 每链一个节点数与 compute_mode（2 = 分阶段群组偏好；1 = 单链顺序），零重力/刚度/阻尼，沿 +X 排布，无碰撞体
inline Model grab_model(const std::vector<uint32_t>& N, const std::vector<uint8_t>& mode, float L) {
    Model m;
    for (size_t c = 0; c < N.size(); ++c) {
        m.add_chain(N[c], L);
        MiyuraChainDesc& ch = m.chains[c];
        ch.base_root_rotation = {0.0f, 0.0f, 0.0f};
        ch.gravity = 0.0f;
        ch.stiffness = 0.0f;
        ch.air_resistance = 0.0f;
        ch.wetness = 0.0f;
        ch.chain_friction = 0.0f;
        ch.compute_mode = mode[c];
        for (auto& n : m.nodes[c]) n.rest_local_target = {L, 0.0f, 0.0f};
    }
    m.finalize();
    return m;
}

using Tweak = std::function<void(Frame&)>;
inline Frame frame_of(const Model& m, uint64_t idx, const FrameSpec& s, const std::vector<MiyuraBoneTransform>& bones,
                      const Tweak& tw = nullptr) {
    Frame f = build_frame(m, idx, s);
    for (const auto& b : bones) f.bones.push_back(b);
    if (tw) tw(f);
    f.finalize();
    return f;
}
inline MiyuraStatus step_blk(MiyuraInstance* inst, const Model& m, const FrameSpec& s, Blocks* b, Output* out,
                             const std::vector<MiyuraBoneTransform>& bones = {}, const Tweak& tw = nullptr) {
    Frame f = frame_of(m, completed(inst) + 1, s, bones, tw);
    if (b) b->attach(f);
    return miyura_step(inst, &f.in, &out->out);
}
// 以零步长、姿态列表重置放行帧把每链非根节点置于给定位置（链内局部/世界同，父为单位阵、零欧拉角）
inline void prime_poses(MiyuraInstance* inst, const Model& m, const std::vector<std::vector<V3>>& poses,
                        const std::vector<MiyuraBoneTransform>& bones = {}, const Tweak& tw = nullptr) {
    Output o(total_nodes(m), 0);
    FrameSpec fs;
    fs.dt = 0.0f;
    fs.reset.assign(m.chains.size(), 2);
    for (size_t c = 0; c < m.chains.size(); ++c) {
        std::vector<MiyuraResetPose> pv;
        for (const V3& p : poses[c]) pv.push_back(rpose(p));
        fs.pose.push_back(pv);
    }
    CHECK_EQ(step_blk(inst, m, fs, nullptr, &o, bones, tw), MIYURA_OK);
}
inline std::vector<float> state_pos(const MiyuraInstance* inst, const Model& m) {
    std::vector<float> r;
    const miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
    uint32_t tot = total_nodes(m);
    for (uint32_t i = 0; i < tot; ++i) {
        r.push_back(S.p[i].x);
        r.push_back(S.p[i].y);
        r.push_back(S.p[i].z);
    }
    return r;
}
inline Bytes state_pv(const MiyuraInstance* inst, const Model& m) {
    const miyura::StateView S = miyura::make_state_view(inst->layout, inst->state);
    const uint32_t tot = total_nodes(m);
    Bytes r;
    for (const miyura::V3* a : {S.p, S.p_prev, S.v}) {
        const uint8_t* b = reinterpret_cast<const uint8_t*>(a);
        r.insert(r.end(), b, b + sizeof(miyura::V3) * tot);
    }
    return r;
}

// ---------------------------------------------------------------- 带每帧块的中性/未触及等价序列（仿 x78::equiv_sequence）
// blockfn(k, e, &words)：返回 true 则给第 k 个实例的第 e 个事件附带 ext_id 的每帧块
using BlockFn = std::function<bool(size_t, int, std::vector<uint32_t>*)>;
inline void equiv_sequence_blk(const std::vector<Setup*>& base, const std::vector<Setup*>& hot, uint32_t ext_id, const BlockFn& blockfn,
                               int events = 120) {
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
                if (miyura_update_params(in[k]->p, s->config(), nullptr) != MIYURA_OK) fail("update_params", e, k);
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
        if (e % 17 == 0) {
            fs.dt = 0.0f;
            fs.pause = 0;
            fs.pose.resize(M.chains.size());
            for (size_t c = 0; c < M.chains.size(); ++c) {
                fs.reset[c] = 2;
                for (uint32_t i = 1; i < M.chains[c].node_count; ++i)
                    fs.pose[c].push_back(rpose(V3{0.05f * static_cast<float>(i), -0.02f * static_cast<float>(i), 0.01f}));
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
            Blocks b;
            std::vector<uint32_t> words;
            const bool has = blockfn && blockfn(k, e, &words);
            if (has) b.add(ext_id, words);
            if (e == 30) {
                MiyuraWarmupInput w = warm_input(f);
                sts[k] = miyura_warmup(in[k]->p, &w, 4, &o.out);
            } else if (e % 5 == 0) {
                MiyuraTimeAdvanceInput a = r3::adv_of(f);
                if (has) b.attach(a);
                uint32_t subs = 0;
                sts[k] = miyura_advance_time(in[k]->p, 0.04f, &a, &o.out, &subs);
            } else {
                Frame fk = frame_of(M, idx, fs, {MiyuraBoneTransform{7u, mat_translate(0.05f, -0.1f, 0.0f)},
                                                 MiyuraBoneTransform{8u, mat_translate(0.05f, -0.1f, 0.0f)},
                                                 MiyuraBoneTransform{9u, mat_translate(0.05f, -0.1f, 0.0f)},
                                                 MiyuraBoneTransform{10u, mat_translate(0.05f, -0.1f, 0.0f)}});
                if (has) b.attach(fk);
                sts[k] = miyura_step(in[k]->p, &fk.in, &o.out);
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

}  // namespace x103
