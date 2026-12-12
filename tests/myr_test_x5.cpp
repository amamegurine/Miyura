// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X5 参考系解算、惯性分离与瞬移保护（K2，状态类别 H）。补充。
// 参考值（oracle）按在测试侧独立编码（仅借用核心 vecmath 的单次 binary32 算子与 cos_f32），逐帧与核心比对。
// 位置观测点：K2 位置记录夹具 0x80000026（表序在 X5 之后，记录 X5 改写后的位置）。
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "r4_alloc.h"
#include "myr_r4_common.h"

using namespace r4;
using r3::Inst;
using miyura::M4;
using miyura::V3;

namespace {

constexpr uint32_t NONE = MIYURA_BONE_ID_NONE;
constexpr uint32_t FX_REC = 0x80000021u;  // 全 12 点调用序列记录夹具
constexpr uint32_t FX_POS = 0x80000026u;  // 位置记录夹具：参数块 {8, point}

// ---------------------------------------------------------------- 参数块
struct X5C {
    float tr = -1.0f, rr = -1.0f, cap = -1.0f, w = 0.0f, tt = 0.0f, tq = 0.0f;
    uint32_t ref = NONE, pol = 0, ff = 0;
};
Params x5_block(const std::vector<X5C>& v, int64_t ss = -1, int64_t cc = -1, uint32_t r0 = 0, uint32_t r1 = 0) {
    Params p;
    p.w.push_back(ss >= 0 ? static_cast<uint32_t>(ss) : static_cast<uint32_t>(16 + 36 * v.size()));
    p.w.push_back(cc >= 0 ? static_cast<uint32_t>(cc) : static_cast<uint32_t>(v.size()));
    p.w.push_back(r0);
    p.w.push_back(r1);
    for (const X5C& c : v) {
        p.w.push_back(fb(c.tr));
        p.w.push_back(fb(c.rr));
        p.w.push_back(fb(c.cap));
        p.w.push_back(fb(c.w));
        p.w.push_back(fb(c.tt));
        p.w.push_back(fb(c.tq));
        p.w.push_back(c.ref);
        p.w.push_back(c.pol);
        p.w.push_back(c.ff);
    }
    return p;
}
Params pos_rec_k2() {
    Params p;
    p.w = {8u, static_cast<uint32_t>(miyura::ext::PT_K2)};
    return p;
}
bool is_neutral(const X5C& c) {
    return c.tr == -1.0f && c.rr == -1.0f && c.cap == -1.0f && fb(c.w) == 0u && c.ref == NONE && c.pol == 0u;
}

// ---------------------------------------------------------------- 状态读取
struct X5St {
    uint32_t has = 0;
    M4 R{};
    uint32_t fade = 0;
};
X5St x5_st(const MiyuraInstance* inst, uint32_t c) {
    X5St s;
    for (uint32_t k = 0; k < inst->ext.count; ++k) {
        const miyura::ext::ExtSlot& sl = inst->ext.slots[k];
        if (sl.d->id != 5u) continue;
        const uint8_t* b = inst->state + sl.state_offset + 72u * c;
        std::memcpy(&s.has, b, 4);
        std::memcpy(s.R.m, b + 4, 64);
        std::memcpy(&s.fade, b + 68, 4);
    }
    return s;
}
bool st_zero(const MiyuraInstance* inst, uint32_t M) {
    for (uint32_t c = 0; c < M; ++c) {
        const X5St s = x5_st(inst, c);
        if (s.has != 0 || s.fade != 0) return false;
        for (float f : s.R.m)
            if (fb(f) != 0u) return false;
    }
    return true;
}
bool m4_bits_eq(const M4& a, const M4& b) { return std::memcmp(a.m, b.m, sizeof a.m) == 0; }
bool v3_bits_eq(V3 a, V3 b) { return fb(a.x) == fb(b.x) && fb(a.y) == fb(b.y) && fb(a.z) == fb(b.z); }
bool v3_near(V3 a, V3 b, float tol) {
    auto d = [](float x, float y) { return (x > y ? x - y : y - x); };
    return d(a.x, b.x) <= tol && d(a.y, b.y) <= tol && d(a.z, b.z) <= tol;
}
M4 to_m4(const MiyuraMat4x4& s) {
    M4 r;
    std::memcpy(r.m, s.m, sizeof r.m);
    return r;
}
Bytes base_bytes(const MiyuraInstance* inst) {
    const miyura::StateLayout& L = inst->layout;
    Bytes r(inst->state, inst->state + L.model_digest);
    r.insert(r.end(), inst->state + L.chain_flags, inst->state + L.float_end);
    return r;
}

// ---------------------------------------------------------------- 位置记录
struct Trace {
    std::vector<miyura::ext::ExtTraceEvent> ev;
    std::vector<float> pool;
    miyura::ext::ExtTrace t{};
    Trace() : ev(16384), pool(65536) {
        t.events = ev.data();
        t.event_capacity = 16384;
        t.pool = pool.data();
        t.pool_capacity = 65536;
    }
    void clear() { t.event_count = t.pool_count = t.overflow = 0; }
    bool last_pos(uint32_t c, std::vector<V3>* out) const {
        bool found = false;
        for (uint32_t q = 0; q < t.event_count; ++q) {
            const auto& e = ev[q];
            if (e.ext_id != FX_POS || e.point != miyura::ext::PT_K2 || e.chain != c || (e.flags & 1u)) continue;
            out->clear();
            out->push_back(V3{0.0f, 0.0f, 0.0f});  // 下标 0 为根（夹具只记录非根节点）
            for (uint32_t k = 0; k + 2 < e.pos_count; k += 3)
                out->push_back(V3{pool[e.pos_first + k], pool[e.pos_first + k + 1], pool[e.pos_first + k + 2]});
            found = true;
        }
        return found;
    }
    uint32_t count(uint32_t point, uint32_t chain, uint32_t ext_id, bool warm_too) const {
        uint32_t n = 0;
        for (uint32_t q = 0; q < t.event_count; ++q) {
            const auto& e = ev[q];
            if (e.point == point && e.chain == chain && e.ext_id == ext_id && (warm_too || !(e.flags & 1u))) ++n;
        }
        return n;
    }
};

// ---------------------------------------------------------------- 帧
struct FS {
    float dt = 1.0f;
    uint8_t pause = 0;
    std::vector<MiyuraMat4x4> parents;
    std::vector<std::pair<uint32_t, MiyuraMat4x4>> bones;
    std::vector<uint8_t> reset;
    std::vector<float> mco;
};
Frame mkf(const Model& m, uint64_t idx, const FS& s) {
    Frame f = make_frame(m, idx, s.dt);
    f.in.pause = s.pause;
    for (size_t k = 0; k < s.parents.size() && k < f.parents.size(); ++k) f.parents[k] = s.parents[k];
    for (const auto& b : s.bones) f.bones.push_back(MiyuraBoneTransform{b.first, b.second});
    for (size_t c = 0; c < s.reset.size() && c < f.ctl.size(); ++c) f.ctl[c].reset_mode = s.reset[c];
    for (size_t c = 0; c < s.mco.size() && c < f.ctl.size(); ++c) f.ctl[c].move_cancel_override = s.mco[c];
    f.finalize();
    return f;
}
void warm_fs(MiyuraInstance* inst, const Model& m, const FS& s, uint32_t rounds) {
    Frame f = mkf(m, 0, s);
    MiyuraWarmupInput w = warm_of(f);
    CHECK_EQ(miyura_warmup(inst, &w, rounds, nullptr), MIYURA_OK);
}
MiyuraStatus step_fs(MiyuraInstance* inst, const Model& m, const FS& s, Output* out) {
    Frame f = mkf(m, completed(inst) + 1, s);
    return miyura_step(inst, &f.in, &out->out);
}
MiyuraMat4x4 rz(double a, float x, float y, float z) { return tu::mat_rot_z(a, x, y, z); }
MiyuraMat4x4 tl(float x, float y, float z) { return tu::mat_translate(x, y, z); }

// 悬垂链模型：chains 条 3 节点链，各自外部父（单链顺序管线或分阶段群组）
Model hang(uint32_t chains, bool group) {
    Model m;
    for (uint32_t c = 0; c < chains; ++c) m.add_chain(3, 0.1f);
    if (group)
        for (uint32_t c = 0; c < chains; ++c) {
            m.chains[c].compute_mode = MIYURA_COMPUTE_MODE_AUTO;
            m.chains[c].collision_mode = MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1;
        }
    m.finalize();
    return m;
}

// ---------------------------------------------------------------- oracle（测试侧独立编码）
struct OrSt {
    uint32_t has = 0;
    M4 R{};
    uint32_t fade = 0;
};
float row_dot3(const float* a, const float* b, int r) { return ((a[4 * r] * b[4 * r]) + (a[4 * r + 1] * b[4 * r + 1])) + (a[4 * r + 2] * b[4 * r + 2]); }
float rel_trace(const M4& prev, const M4& cur) { return (row_dot3(prev.m, cur.m, 0) + row_dot3(prev.m, cur.m, 1)) + row_dot3(prev.m, cur.m, 2); }
V3 tdiff(const M4& cur, const M4& prev) { return V3{cur.m[3] - prev.m[3], cur.m[7] - prev.m[7], cur.m[11] - prev.m[11]}; }

// 返回 true 表示策略 1 触发了重置（位置由核心重置，oracle 不给出）
bool oracle_k2(const X5C& c, OrSt& st, std::vector<V3>& p, const M4& Mprev, const M4& Mh, const M4& refcur, float alpha, float dt,
               bool warm, bool reset_done) {
    using namespace miyura;
    const bool hasref = c.ref != NONE;
    bool trig = false, t3 = false;
    if (reset_done) {
        st.fade = 0;
    } else {
        const float at0 = (c.tr >= 0.0f) ? c.tr : alpha;
        const float ar0 = (c.rr >= 0.0f) ? c.rr : alpha;
        const V3 TP = tdiff(Mh, Mprev);
        const bool rm = hasref && st.has == 1u;
        const V3 TR = rm ? tdiff(refcur, st.R) : V3{0.0f, 0.0f, 0.0f};
        bool jump = false;
        if (c.pol != 0u && !warm) {
            bool dtc = false, drc = false;
            if (c.tt > 0.0f) {
                const float t2 = c.tt * c.tt;
                dtc = (len2(TP) > t2) || (rm && len2(TR) > t2);
            }
            if (c.tq > 0.0f) {
                const float th = 1.0f + (2.0f * cos_f32(c.tq));
                drc = (rel_trace(Mprev, Mh) < th) || (rm && rel_trace(st.R, refcur) < th);
            }
            jump = dtc || drc;
        }
        float at = at0, ar = ar0, we = 0.0f;
        bool shift = true;
        if (jump && c.pol == 1u) {
            trig = true;
            st.fade = 0;
            shift = false;
        } else if (jump) {
            at = ar = 1.0f;
            if (c.pol == 3u) {
                st.fade = c.ff - 1u;
                t3 = true;
            }
        } else {
            if (st.fade > 0u) {
                const float f = static_cast<float>(st.fade) / static_cast<float>(c.ff);
                at = at0 + ((1.0f - at0) * f);
                ar = ar0 + ((1.0f - ar0) * f);
            }
            we = (st.has == 1u) ? c.w : 0.0f;
        }
        if (shift) {
            for (size_t i = 1; i < p.size(); ++i) {
                const V3 pi = p[i];
                const V3 SP = sub(transform_point(Mh, inverse_point(Mprev, pi)), pi);
                const V3 OP = sub(SP, TP);
                V3 sh;
                const V3 part1 = add(mul(at, TP), mul(ar, OP));
                if (we > 0.0f) {
                    const V3 SR = sub(transform_point(refcur, inverse_point(st.R, pi)), pi);
                    const V3 OR = sub(SR, TR);
                    const V3 part2 = mul(we, add(mul(1.0f - at, TR), mul(1.0f - ar, OR)));
                    sh = add(part1, part2);
                } else {
                    sh = part1;
                }
                if (c.cap >= 0.0f) {
                    const V3 dres = sub(SP, sh);
                    sh = sub(SP, limit(dres, V3{0.0f, 0.0f, 0.0f}, c.cap));
                }
                p[i] = add(pi, sh);
            }
        }
    }
    if (hasref) {
        st.R = refcur;
        st.has = 1u;
    }
    if (!t3 && st.fade > 0u && dt > 0.0f) st.fade -= 1u;
    return trig;
}

float alpha_of(float mc, float ov) {
    if (ov == 1.0f) return 1.0f;
    if (mc < 0.0f) return ov;
    return mc;
}

// 单步探针：创建实例、挂位置记录夹具，逐帧读取前态、执行、读取 K2 后位置与状态，并与 oracle 逐位比对
struct Probe {
    Model m;
    std::vector<X5C> cfg;
    std::unique_ptr<Inst> I;
    Trace tr;
    uint32_t M = 0;
    bool oracle_on = true;

    struct Info {
        MiyuraStatus status = MIYURA_OK;
        std::vector<std::vector<V3>> pre, k2, exp;
        std::vector<X5St> st0, st1;
        std::vector<char> trig;
    };

    Probe(Setup& s, const std::vector<X5C>& cf, const FS& f0, uint32_t rounds = 0) : m(s.m), cfg(cf) {
        m.finalize();
        s.add_ext(5, x5_block(cf));
        s.add_ext(FX_POS, pos_rec_k2());
        I.reset(new Inst(s.config()));
        if (!I->p) return;
        M = static_cast<uint32_t>(m.chains.size());
        I->p->test_ext_trace = &tr.t;
        warm_fs(I->p, m, f0, rounds);
    }
    MiyuraInstance* p() { return I->p; }

    Info step(const FS& fs, Output* outp = nullptr) {
        Info r;
        MiyuraInstance* in = I->p;
        const miyura::StateView S = miyura::make_state_view(in->layout, in->state);
        r.pre.resize(M);
        r.k2.resize(M);
        r.exp.resize(M);
        r.st0.resize(M);
        r.st1.resize(M);
        r.trig.assign(M, 0);
        std::vector<M4> mprev(M);
        for (uint32_t c = 0; c < M; ++c) {
            const miyura::ChainParam& ch = in->model.chains[c];
            for (uint32_t i = 0; i < ch.N; ++i) r.pre[c].push_back(S.p[ch.flat + i]);
            mprev[c] = S.m_prev[c];
            r.st0[c] = x5_st(in, c);
        }
        tr.clear();
        Output o(total_nodes(m), total_terminals(m));
        Output* op = outp ? outp : &o;
        r.status = step_fs(in, m, fs, op);
        if (r.status != MIYURA_OK) return r;
        for (uint32_t c = 0; c < M; ++c) {
            r.st1[c] = x5_st(in, c);
            tr.last_pos(c, &r.k2[c]);
        }
        if (!oracle_on) return r;
        for (uint32_t c = 0; c < M; ++c) {
            if (c >= cfg.size()) continue;
            const X5C& cc = cfg[c];
            if (is_neutral(cc)) {
                CHECK_EQ(r.st1[c].has, 0u);
                CHECK_EQ(r.st1[c].fade, 0u);
                continue;
            }
            const M4 Mh = (c < fs.parents.size()) ? to_m4(fs.parents[c]) : miyura::m4_identity();
            M4 rc{};
            if (cc.ref != NONE)
                for (const auto& b : fs.bones)
                    if (b.first == cc.ref) rc = to_m4(b.second);
            OrSt os;
            os.has = r.st0[c].has;
            os.R = r.st0[c].R;
            os.fade = r.st0[c].fade;
            r.exp[c] = r.pre[c];
            const float ov = (c < fs.mco.size()) ? fs.mco[c] : 0.0f;
            const float alpha = alpha_of(m.chains[c].move_cancel, ov);
            const float dte = fs.pause ? 0.0f : fs.dt;
            const bool rd = (c < fs.reset.size()) && fs.reset[c] != 0;
            r.trig[c] = oracle_k2(cc, os, r.exp[c], mprev[c], Mh, rc, alpha, dte, false, rd) ? 1 : 0;
            CHECK_EQ(r.st1[c].has, os.has);
            CHECK_EQ(r.st1[c].fade, os.fade);
            CHECK(m4_bits_eq(r.st1[c].R, os.R));
            if (!r.trig[c] && !rd) {
                CHECK_EQ(r.k2[c].size(), r.exp[c].size());
                for (size_t i = 1; i < r.k2[c].size() && i < r.exp[c].size(); ++i) CHECK(v3_bits_eq(r.k2[c][i], r.exp[c][i]));
            }
        }
        return r;
    }
};

V3 diff(V3 a, V3 b) { return V3{a.x - b.x, a.y - b.y, a.z - b.z}; }

// 固定参考骨编号（不属于模型碰撞体）
constexpr uint32_t kRefBone = 100;
FS fs_of(std::vector<MiyuraMat4x4> parents, const MiyuraMat4x4* bone = nullptr) {
    FS f;
    f.parents = std::move(parents);
    if (bone) f.bones.push_back({kRefBone, *bone});
    return f;
}

}  // namespace

// ================================================================ 标识、注册与快照条目
TEST(x5_01_identity_registration_and_sgex_entry) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    bool found = false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == 5u && v.supported_extensions[i].version == 1u) found = true;
    CHECK(found);
    const miyura::ext::ExtDescriptor* d = miyura::ext::find(5);
    CHECK(d != nullptr);
    if (!d) return;
    CHECK_EQ(d->id, 5u);
    CHECK_EQ(d->version, 1u);
    CHECK_EQ(d->intro_minor, 1u);
    CHECK_EQ(d->profile_mask, 3u);  // 档案 {1, 2}
    CHECK(d->state_class == miyura::ext::StateClass::H);
    CHECK_EQ(d->point_mask, 1u << miyura::ext::PT_K2);
    CHECK_EQ(d->whole_instance_mask, 0u);
    CHECK_EQ(d->table_order[miyura::ext::PT_K2], 1u);
    Setup s;
    s.m = hang(3, false);
    s.add_ext(5, x5_block({X5C(), X5C(), X5C()}));
    Inst I(s.config());
    if (!I.p) return;
    Bytes snap = r3::save(I.p);
    const size_t sgex = 128 + I.p->layout.float_end;
    CHECK(std::memcmp(snap.data() + sgex, "SGEX", 4) == 0);
    CHECK_EQ(r3::rd32(snap, sgex + 8), 5u);
    CHECK_EQ(r3::rd32(snap, sgex + 12), 1u);
    CHECK_EQ(r3::rd32(snap, sgex + 16), 72u * 3u);
    CHECK(st_zero(I.p, 3));  // 创建初态全零
}

// ================================================================ 平移/旋转分离（可手算）与 oracle
TEST(c_x5_2_translation_rotation_split) {
    for (int group = 0; group < 2; ++group) {
        {  // 父平移 (1,0,0)：tr = 1、rr = 0 → 每节点移动 (1,0,0)；tr = 0、rr = 1 → 约 0
            for (int variant = 0; variant < 2; ++variant) {
                Setup s;
                s.m = hang(1, group != 0);
                X5C c;
                c.tr = variant == 0 ? 1.0f : 0.0f;
                c.rr = variant == 0 ? 0.0f : 1.0f;
                const FS f0 = fs_of({tl(0, 0, 0)});
                Probe P(s, {c}, f0);
                auto r = P.step(fs_of({tl(1, 0, 0)}));
                CHECK_EQ(r.status, MIYURA_OK);
                for (size_t i = 1; i < r.k2[0].size(); ++i) {
                    const V3 mv = diff(r.k2[0][i], r.pre[0][i]);
                    CHECK(v3_near(mv, variant == 0 ? V3{1.0f, 0.0f, 0.0f} : V3{0.0f, 0.0f, 0.0f}, 1e-5f));
                }
            }
        }
        {  // 仅绕 M_prev 原点旋转 θ：T^P = 0，rr = 1 时等于完整刚体搬移
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 1.0f;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            const MiyuraMat4x4 rot = rz(0.7, 0.0f, 0.0f, 0.0f);
            auto r = P.step(fs_of({rot}));
            CHECK_EQ(r.status, MIYURA_OK);
            const M4 R = to_m4(rot);
            for (size_t i = 1; i < r.k2[0].size(); ++i)
                CHECK(v3_near(r.k2[0][i], miyura::transform_point(R, r.pre[0][i]), 1e-5f));
        }
        {  // 一般运动与 oracle 逐位一致（两条链，不同比例；含 alpha 继承、move_cancel_override 哨兵）
            Setup s;
            s.m = hang(2, group != 0);
            s.m.chains[0].move_cancel = 0.35f;
            s.m.chains[1].move_cancel = -1.0f;
            X5C a, b;
            a.tr = 0.3f;
            a.rr = -1.0f;
            b.tr = -1.0f;
            b.rr = 0.8f;
            b.cap = 0.02f;
            Probe P(s, {a, b}, fs_of({tl(0, 0, 0), tl(0, 0, 0)}));
            for (int i = 1; i <= 24; ++i) {
                const double th = 0.05 * i;
                FS f = fs_of({rz(th, 0.1f * static_cast<float>(i), 0.02f * static_cast<float>(i % 4), 0.0f),
                              rz(-0.6 * th, -0.05f * static_cast<float>(i), 0.01f, 0.03f)});
                f.mco = {0.0f, (i % 3 == 0) ? 1.0f : (i % 3 == 1 ? 0.4f : 0.0f)};
                auto r = P.step(f);
                CHECK_EQ(r.status, MIYURA_OK);
            }
        }
    }
}

// ================================================================ 惯性速度上限
TEST(c_x5_3_inertia_cap) {
    for (int group = 0; group < 2; ++group) {
        for (int variant = 0; variant < 3; ++variant) {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.cap = variant == 0 ? 0.5f : (variant == 1 ? -1.0f : 0.0f);
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            auto r = P.step(fs_of({tl(3, 0, 0)}));
            CHECK_EQ(r.status, MIYURA_OK);
            for (size_t i = 1; i < r.k2[0].size(); ++i) {
                const V3 mv = diff(r.k2[0][i], r.pre[0][i]);
                const V3 want = variant == 0 ? V3{2.5f, 0.0f, 0.0f} : (variant == 1 ? V3{0.0f, 0.0f, 0.0f} : V3{3.0f, 0.0f, 0.0f});
                CHECK(v3_near(mv, want, 1e-5f));
            }
        }
        // 一般运动与 oracle 逐位比对（含限幅与比例继承）
        Setup s;
        s.m = hang(2, group != 0);
        s.m.chains[0].move_cancel = 0.2f;
        X5C a, b;
        a.cap = 0.01f;
        b.tr = 0.1f;
        b.rr = 0.0f;
        b.cap = 0.0f;
        Probe P(s, {a, b}, fs_of({tl(0, 0, 0), tl(0, 0, 0)}));
        for (int i = 1; i <= 20; ++i) {
            const double th = 0.04 * i;
            auto r = P.step(fs_of({rz(th, 0.2f * static_cast<float>(i), 0.0f, 0.0f), rz(-th, 0.0f, 0.15f * static_cast<float>(i), 0.1f)}));
            CHECK_EQ(r.status, MIYURA_OK);
        }
    }
}

// ================================================================ 参考骨、混合权重与首帧门控
TEST(c_x5_4_reference_bone_blend_and_first_frame_gate) {
    for (int group = 0; group < 2; ++group) {
        {  // 首帧（has_prev_ref == 0）：含 ε_ortho 级微扰的参考骨与极小旋转阈值，不触发虚假突变，参考骨项零贡献
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.w = 1.0f;
            c.ref = kRefBone;
            c.pol = 3;
            c.ff = 4;
            c.tq = 1.0e-5f;
            MiyuraMat4x4 eps = tl(0.3f, 0, 0);
            eps.m[0] = 1.0f - 4.0e-5f;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}, &eps));
            CHECK_EQ(x5_st(P.p(), 0).has, 0u);
            auto r = P.step(fs_of({tl(0, 0, 0)}, &eps));
            CHECK_EQ(r.status, MIYURA_OK);
            CHECK_EQ(r.st1[0].has, 1u);
            CHECK_EQ(r.st1[0].fade, 0u);  // 无虚假突变（参考骨不参与首帧判定）
            for (size_t i = 1; i < r.k2[0].size(); ++i) CHECK(v3_near(r.k2[0][i], r.pre[0][i], 1e-7f));  // 零位移
        }
        // 次帧起：参考骨平移 (2,0,0)、父运动为零、两比例 0：w = 0（无参考骨）得 0，w = 1 得 (2,0,0)，w = 0.5 得 (1,0,0)
        for (int variant = 0; variant < 3; ++variant) {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            if (variant > 0) {
                c.ref = kRefBone;
                c.w = variant == 1 ? 1.0f : 0.5f;
            }
            const MiyuraMat4x4 b0 = tl(0, 0, 0), b1 = tl(2, 0, 0);
            const MiyuraMat4x4* q0 = variant > 0 ? &b0 : nullptr;
            const MiyuraMat4x4* q1 = variant > 0 ? &b1 : nullptr;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}, q0));
            auto r0 = P.step(fs_of({tl(0, 0, 0)}, q0));  // 首帧锚定
            CHECK_EQ(r0.status, MIYURA_OK);
            auto r1 = P.step(fs_of({tl(0, 0, 0)}, q1));
            CHECK_EQ(r1.status, MIYURA_OK);
            const V3 want = variant == 0 ? V3{0.0f, 0.0f, 0.0f} : (variant == 1 ? V3{2.0f, 0.0f, 0.0f} : V3{1.0f, 0.0f, 0.0f});
            for (size_t i = 1; i < r1.k2[0].size(); ++i) CHECK(v3_near(diff(r1.k2[0][i], r1.pre[0][i]), want, 1e-5f));
        }
        {  // 父与参考骨同矩阵时 w = 1：残余为零（shift = S^P）
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.w = 1.0f;
            c.ref = kRefBone;
            const MiyuraMat4x4 id = tl(0, 0, 0);
            Probe P(s, {c}, fs_of({id}, &id));
            P.step(fs_of({id}, &id));
            const MiyuraMat4x4 mv = rz(0.4, 0.5f, 0.2f, 0.0f);
            auto r = P.step(fs_of({mv}, &mv));
            CHECK_EQ(r.status, MIYURA_OK);
            const M4 Mp = to_m4(id), Mh = to_m4(mv);
            for (size_t i = 1; i < r.k2[0].size(); ++i) {
                const V3 full = miyura::transform_point(Mh, miyura::inverse_point(Mp, r.pre[0][i]));
                CHECK(v3_near(r.k2[0][i], full, 1e-5f));
            }
        }
        {  // 帧输入缺参考骨 → INVALID_ARGUMENT（并集）；状态不变
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.w = 0.5f;
            c.ref = kRefBone;
            const MiyuraMat4x4 b0 = tl(0, 0, 0);
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}, &b0));
            P.oracle_on = false;
            auto r = P.step(fs_of({tl(0, 0, 0)}, nullptr));
            CHECK_EQ(r.status, MIYURA_ERR_INVALID_ARGUMENT);
            CHECK_EQ(completed(P.p()), 0u);
        }
        {  // 一般旋转与 oracle 逐位比对（两条链、不同参考骨与权重；含重复参考骨）
            Setup s;
            s.m = hang(2, group != 0);
            s.m.chains[0].move_cancel = 0.25f;
            X5C a, b;
            a.tr = 0.2f;
            a.w = 0.6f;
            a.ref = kRefBone;
            a.cap = 0.03f;
            b.rr = 0.1f;
            b.w = 0.35f;
            b.ref = kRefBone;
            FS f0;
            f0.parents = {tl(0, 0, 0), tl(0, 0, 0)};
            f0.bones = {{kRefBone, tl(0, 0, 0)}};
            Probe P(s, {a, b}, f0);
            for (int i = 1; i <= 24; ++i) {
                FS f;
                const double th = 0.03 * i;
                f.parents = {rz(th, 0.05f * static_cast<float>(i), 0.0f, 0.0f), rz(-0.5 * th, 0.0f, 0.04f * static_cast<float>(i), 0.0f)};
                f.bones = {{kRefBone, rz(0.08 * i, 0.1f * static_cast<float>(i % 5), 0.03f * static_cast<float>(i), 0.0f)}};
                auto r = P.step(f);
                CHECK_EQ(r.status, MIYURA_OK);
            }
        }
    }
}

// ================================================================ 突变检测、三种策略、重触发与零步长
TEST(c_x5_5_jump_detect_policy1_reset) {
    for (int group = 0; group < 2; ++group) {
        for (int pause = 0; pause < 2; ++pause) {
            Setup a, b;
            a.m = b.m = hang(2, group != 0);
            X5C c0;  // 链 0：中性
            X5C c1;
            c1.pol = 1;
            c1.tt = 1.0f;
            a.add_ext(5, x5_block({c0, c1}));
            const FS f0 = fs_of({tl(0, 0, 0), tl(0, 0, 0)});
            Inst A(a.config()), B(b.config());
            if (!A.p || !B.p) return;
            warm_fs(A.p, a.m, f0, 0);
            warm_fs(B.p, b.m, f0, 0);
            FS fa = fs_of({tl(0, 0, 0), tl(5, 0, 0)});
            fa.pause = static_cast<uint8_t>(pause);
            FS fb_ = fa;
            fb_.reset = {0, 1};  // 对照：链 1 外部 reset_mode == 1
            const Bytes pre0 = base_bytes(A.p);
            std::vector<V3> chain0_before;
            {
                const miyura::StateView S = miyura::make_state_view(A.p->layout, A.p->state);
                for (uint32_t i = 0; i < 3; ++i) chain0_before.push_back(S.p[A.p->model.chains[0].flat + i]);
            }
            Output oa(total_nodes(a.m), 0), ob(total_nodes(b.m), 0);
            oa.fill(0xAB);
            ob.fill(0xAB);
            CHECK_EQ(step_fs(A.p, a.m, fa, &oa), MIYURA_OK);
            CHECK_EQ(step_fs(B.p, b.m, fb_, &ob), MIYURA_OK);
            CHECK(oa.bytes() == ob.bytes());
            CHECK(base_bytes(A.p) == base_bytes(B.p));
            CHECK_EQ(x5_st(A.p, 1).fade, 0u);
            const miyura::StateView SA = miyura::make_state_view(A.p->layout, A.p->state);
            const miyura::ChainParam& ch1 = A.p->model.chains[1];
            if (pause) {  // 暂停帧：仅链 1 被晋升（节点矩阵按重置姿态重建、速度为 +0），链 0 保持不动
                for (uint32_t i = 1; i < ch1.N; ++i) {
                    CHECK_EQ(fb(SA.v[ch1.flat + i].x), 0u);
                    CHECK_EQ(fb(SA.v[ch1.flat + i].y), 0u);
                    CHECK_EQ(fb(SA.v[ch1.flat + i].z), 0u);
                }
                for (uint32_t i = 0; i < 3; ++i) CHECK(v3_bits_eq(SA.p[A.p->model.chains[0].flat + i], chain0_before[i]));
            }
            (void)pre0;
        }
    }
    // 策略 1 且 oracle 全程一致（含后续帧）
    Setup s;
    s.m = hang(1, false);
    X5C c;
    c.tr = 0.3f;
    c.pol = 1;
    c.tq = 0.5f;
    Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
    for (int i = 1; i <= 8; ++i) {
        auto r = P.step(fs_of({rz(i == 4 ? 1.5 : 0.01 * i, 0.02f * static_cast<float>(i), 0.0f, 0.0f)}));
        CHECK_EQ(r.status, MIYURA_OK);
        CHECK_EQ(r.st1[0].fade, 0u);
        if (i == 4) CHECK(r.trig[0] == 1);
    }
}

TEST(c_x5_5_policy2_full_follow_then_resume) {
    for (int group = 0; group < 2; ++group) {
        Setup s;
        s.m = hang(1, group != 0);
        X5C c;
        c.tr = 0.0f;
        c.rr = 0.0f;
        c.pol = 2;
        c.tt = 1.0f;
        Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
        auto r1 = P.step(fs_of({tl(0.1f, 0, 0)}));  // 无突变：比例 0 → 不跟随
        for (size_t i = 1; i < r1.k2[0].size(); ++i) CHECK(v3_near(diff(r1.k2[0][i], r1.pre[0][i]), V3{0, 0, 0}, 1e-5f));
        auto r2 = P.step(fs_of({rz(0.3, 5.1f, 0, 0)}));  // 突变：整帧完全跟随，等于完整刚体搬移
        const M4 Mp = to_m4(tl(0.1f, 0, 0)), Mh = to_m4(rz(0.3, 5.1f, 0, 0));
        for (size_t i = 1; i < r2.k2[0].size(); ++i)
            CHECK(v3_near(r2.k2[0][i], miyura::transform_point(Mh, miyura::inverse_point(Mp, r2.pre[0][i])), 2e-5f));
        CHECK_EQ(r2.st1[0].fade, 0u);
        auto r3 = P.step(fs_of({rz(0.3, 5.15f, 0, 0)}));  // 次帧恢复原比例
        for (size_t i = 1; i < r3.k2[0].size(); ++i) CHECK(v3_near(diff(r3.k2[0][i], r3.pre[0][i]), V3{0, 0, 0}, 1e-5f));
    }
}

TEST(c_x5_5_policy3_fade_sequences) {
    for (int group = 0; group < 2; ++group) {
        // (a) fade_frames = 4：frame1 突变，frames 2..5 匀速 0.1：f = 4/4, 3/4, 2/4, 1/4, 恢复；快照 3,2,1,0,0
        {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.pol = 3;
            c.tt = 1.0f;
            c.ff = 4;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            const uint32_t want_fade[5] = {3, 2, 1, 0, 0};
            const float want_f[5] = {1.0f, 0.75f, 0.5f, 0.25f, 0.0f};
            for (int k = 1; k <= 5; ++k) {
                const float x = 5.0f + 0.1f * static_cast<float>(k - 1);
                auto r = P.step(fs_of({tl(x, 0, 0)}));
                CHECK_EQ(r.status, MIYURA_OK);
                CHECK_EQ(r.st1[0].fade, want_fade[k - 1]);
                const float expect_x = (k == 1) ? 5.0f : 0.1f * want_f[k - 1];
                for (size_t i = 1; i < r.k2[0].size(); ++i)
                    CHECK(v3_near(diff(r.k2[0][i], r.pre[0][i]), V3{expect_x, 0, 0}, 2e-5f));
                // 快照往返
                Bytes snap = r3::save(P.p());
                CHECK_EQ(r3::load(P.p(), snap), MIYURA_OK);
                CHECK_EQ(x5_st(P.p(), 0).fade, want_fade[k - 1]);
            }
        }
        // (b) 第 2 帧结束（fade == 2 前，即 3→2 之后）插入无突变 pause 帧：冻结；(c-重触发) 再触发回到 3
        {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.pol = 3;
            c.tt = 1.0f;
            c.ff = 4;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            P.step(fs_of({tl(5, 0, 0)}));
            auto r2 = P.step(fs_of({tl(5.1f, 0, 0)}));
            CHECK_EQ(r2.st1[0].fade, 2u);
            FS ps = fs_of({tl(5.1f, 0, 0)});
            ps.pause = 1;
            auto rp = P.step(ps);
            CHECK_EQ(rp.status, MIYURA_OK);
            CHECK_EQ(rp.st1[0].fade, 2u);  // 冻结
            auto r3 = P.step(fs_of({tl(5.2f, 0, 0)}));
            for (size_t i = 1; i < r3.k2[0].size(); ++i) CHECK(v3_near(diff(r3.k2[0][i], r3.pre[0][i]), V3{0.05f, 0, 0}, 2e-5f));  // f = 2/4
            CHECK_EQ(r3.st1[0].fade, 1u);
            auto r4 = P.step(fs_of({tl(12.0f, 0, 0)}));  // 重触发
            CHECK_EQ(r4.st1[0].fade, 3u);
        }
        // (c) pause 帧中直接触发：满额跟随，帧末快照为 3；恢复 dt = 1 的下一帧 f = 3/4
        {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.rr = 0.0f;
            c.pol = 3;
            c.tt = 1.0f;
            c.ff = 4;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            FS ps = fs_of({tl(5, 0, 0)});
            ps.pause = 1;
            auto r1 = P.step(ps);
            CHECK_EQ(r1.st1[0].fade, 3u);
            for (size_t i = 1; i < r1.k2[0].size(); ++i) CHECK(v3_near(diff(r1.k2[0][i], r1.pre[0][i]), V3{5.0f, 0, 0}, 2e-5f));
            FS z = fs_of({tl(5, 0, 0)});
            z.dt = 0.0f;  // 零步长非暂停帧：同样冻结
            auto rz0 = P.step(z);
            CHECK_EQ(rz0.st1[0].fade, 3u);
            auto r2 = P.step(fs_of({tl(5.1f, 0, 0)}));
            for (size_t i = 1; i < r2.k2[0].size(); ++i) CHECK(v3_near(diff(r2.k2[0][i], r2.pre[0][i]), V3{0.075f, 0, 0}, 2e-5f));
            CHECK_EQ(r2.st1[0].fade, 2u);
        }
        // (d) fade_frames = 1：触发帧末快照为 0
        {
            Setup s;
            s.m = hang(1, group != 0);
            X5C c;
            c.tr = 0.0f;
            c.pol = 3;
            c.tt = 1.0f;
            c.ff = 1;
            Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
            auto r = P.step(fs_of({tl(5, 0, 0)}));
            CHECK_EQ(r.st1[0].fade, 0u);
            for (size_t i = 1; i < r.k2[0].size(); ++i) CHECK(v3_near(diff(r.k2[0][i], r.pre[0][i]), V3{5.0f, 0, 0}, 2e-5f));
            FS ps = fs_of({tl(9, 0, 0)});
            ps.pause = 1;
            CHECK_EQ(P.step(ps).st1[0].fade, 0u);
        }
    }
}

TEST(c_x5_5_rotation_jump_and_single_threshold_gating) {
    const double half_pi = 1.5707963267948966;
    // 旋转突变：θ = π/2、阈值 0.5 → 触发（策略 2：完整刚体搬移）
    {
        Setup s;
        s.m = hang(1, false);
        X5C c;
        c.tr = 0.0f;
        c.rr = 0.0f;
        c.pol = 2;
        c.tq = 0.5f;
        Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
        const MiyuraMat4x4 R = rz(half_pi, 0, 0, 0);
        auto r = P.step(fs_of({R}));
        for (size_t i = 1; i < r.k2[0].size(); ++i)
            CHECK(v3_near(r.k2[0][i], miyura::transform_point(to_m4(R), r.pre[0][i]), 2e-5f));
    }
    // 单项阈值为 +0.0f 时该项不检测：平移阈值 0（旋转阈值正）遇纯平移 5 m 不触发；旋转阈值 0（平移阈值正）遇纯旋转不触发
    for (int variant = 0; variant < 3; ++variant) {
        Setup s;
        s.m = hang(1, false);
        X5C c;
        c.tr = 0.0f;
        c.rr = 0.0f;
        c.pol = variant == 2 ? 0 : 2;
        c.tt = variant == 0 ? 0.0f : (variant == 1 ? 1.0f : 0.0f);
        c.tq = variant == 0 ? 0.5f : 0.0f;
        Probe P(s, {c}, fs_of({tl(0, 0, 0)}));
        auto r = P.step(fs_of({variant == 1 ? rz(half_pi, 0, 0, 0) : tl(5, 0, 0)}));
        CHECK_EQ(r.status, MIYURA_OK);
        for (size_t i = 1; i < r.k2[0].size(); ++i) CHECK(v3_near(diff(r.k2[0][i], r.pre[0][i]), V3{0, 0, 0}, 1e-5f));
    }
}

// ================================================================ 与外部重置及时间适配层瞬移衔接
namespace {
Model ta_model(float dist_thr) {
    Model m = hang(1, false);
    m.cfg.time_adapter.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    m.cfg.time_adapter.ref_frame_rate_hz = 64.0f;
    m.cfg.time_adapter.fixed_step_ref_frames = 1.0f;
    m.cfg.time_adapter.max_substeps = 4;
    m.cfg.time_adapter.teleport_distance_threshold = dist_thr;
    m.finalize();
    return m;
}
X5C c6() {
    X5C c;
    c.tr = 0.0f;
    c.rr = 0.0f;
    c.w = 1.0f;
    c.ref = kRefBone;
    c.pol = 3;
    c.tt = 1.0f;
    c.ff = 4;
    return c;
}
// 把实例带到 fade_remaining == 2 且 has_prev_ref == 1
void reach_fade2(MiyuraInstance* in, const Model& m, bool with_x5) {
    const MiyuraMat4x4 b0 = tl(0, 0, 0);
    Output o(total_nodes(m), 0);
    CHECK_EQ(step_fs(in, m, fs_of({tl(0, 0, 0)}, &b0), &o), MIYURA_OK);
    CHECK_EQ(step_fs(in, m, fs_of({tl(3, 0, 0)}, &b0), &o), MIYURA_OK);
    CHECK_EQ(step_fs(in, m, fs_of({tl(3.1f, 0, 0)}, &b0), &o), MIYURA_OK);
    if (with_x5) {
        CHECK_EQ(x5_st(in, 0).fade, 2u);
        CHECK_EQ(x5_st(in, 0).has, 1u);
    }
}
}  // namespace

TEST(c_x5_6_time_adapter_teleport_and_external_reset) {
    const MiyuraMat4x4 b0 = tl(0, 0, 0), bj = tl(10, 0, 0);
    for (int path = 0; path < 2; ++path) {  // 0：advance_time 全实例瞬移；1：常规步进 reset_mode = 1
        Setup a;
        a.m = ta_model(5.0f);
        a.add_ext(5, x5_block({c6()}));
        a.add_ext(FX_POS, pos_rec_k2());
        Inst A(a.config());
        if (!A.p) return;
        Trace tr;
        A.p->test_ext_trace = &tr.t;
        warm_fs(A.p, a.m, fs_of({tl(0, 0, 0)}, &b0), 0);
        reach_fade2(A.p, a.m, true);
        // 重置前的内置恢复姿态
        std::vector<V3> rst;
        {
            const miyura::StateView S0 = miyura::make_state_view(A.p->layout, A.p->state);
            for (uint32_t i = 0; i < A.p->model.chains[0].N; ++i) rst.push_back(S0.p_rst[A.p->model.chains[0].flat + i]);
        }
        const MiyuraMat4x4 pj = tl(13.1f, 0, 0);
        FS fj = fs_of({pj}, &bj);  // 父与参考骨同步跳变 10 米
        Output oa(total_nodes(a.m), 0);
        oa.fill(0xAB);
        tr.clear();
        if (path == 0) {
            Frame fa = mkf(a.m, 0, fj);
            MiyuraTimeAdvanceInput ia = r3::adv_of(fa);
            uint32_t na = 0;
            CHECK_EQ(miyura_advance_time(A.p, 3.0f / 64.0f, &ia, &oa.out, &na), MIYURA_OK);
        } else {
            fj.reset = {1};
            CHECK_EQ(step_fs(A.p, a.m, fj, &oa), MIYURA_OK);
        }
        // K2 处（X5 跳过之后）节点精确停于重置姿态 M_parent · p_rst；fade 清零，参考骨历史重锚
        std::vector<V3> k2;
        bool got = false;
        for (uint32_t q = 0; q < tr.t.event_count && !got; ++q) {
            const auto& e = tr.ev[q];
            if (e.ext_id != FX_POS || e.point != miyura::ext::PT_K2 || e.chain != 0 || (e.flags & 1u)) continue;
            k2.push_back(V3{0, 0, 0});
            for (uint32_t k = 0; k + 2 < e.pos_count; k += 3)
                k2.push_back(V3{tr.pool[e.pos_first + k], tr.pool[e.pos_first + k + 1], tr.pool[e.pos_first + k + 2]});
            got = true;
        }
        CHECK(got);
        CHECK_EQ(k2.size(), rst.size());
        for (size_t i = 1; i < k2.size() && i < rst.size(); ++i)
            CHECK(v3_bits_eq(k2[i], miyura::transform_point(to_m4(pj), rst[i])));
        const X5St st = x5_st(A.p, 0);
        CHECK_EQ(st.fade, 0u);
        CHECK_EQ(st.has, 1u);
        CHECK(m4_bits_eq(st.R, to_m4(bj)));
    }
    // (c) 时间适配层阈值为 0：由 X5 按链独立检测
    {
        Setup a;
        a.m = ta_model(0.0f);
        a.add_ext(5, x5_block({c6()}));
        Inst A(a.config());
        if (!A.p) return;
        warm_fs(A.p, a.m, fs_of({tl(0, 0, 0)}, &b0), 0);
        Output o(total_nodes(a.m), 0);
        CHECK_EQ(step_fs(A.p, a.m, fs_of({tl(0, 0, 0)}, &b0), &o), MIYURA_OK);
        Frame f = mkf(a.m, 0, fs_of({tl(10, 0, 0)}, &bj));
        MiyuraTimeAdvanceInput ia = r3::adv_of(f);
        uint32_t n = 0;
        CHECK_EQ(miyura_advance_time(A.p, 1.0f / 64.0f, &ia, &o.out, &n), MIYURA_OK);
        CHECK(n >= 1u);
        CHECK_EQ(x5_st(A.p, 0).fade, 3u);  // 检测到突变，策略 3，单步 dt > 0 → fade_frames - 1
    }
}

// ================================================================ 不重复实现
TEST(c_x5_7_alpha_inheritance_matches_core_loop) {
    struct Cs {
        float mc, ov;
    };
    for (const Cs cs : {Cs{0.5f, 0.0f}, Cs{-1.0f, 0.4f}, Cs{0.2f, 1.0f}, Cs{0.0f, 0.0f}, Cs{1.0f, 0.0f}}) {
        for (int group = 0; group < 2; ++group) {
            Setup a, b;
            a.m = b.m = hang(1, group != 0);
            a.m.chains[0].move_cancel = b.m.chains[0].move_cancel = cs.mc;
            X5C c;  // 比例/上限继承、w = 0，仅 jump_policy != 0；阈值很大不触发
            c.pol = 3;
            c.tt = 100.0f;
            c.ff = 3;
            a.add_ext(5, x5_block({c}));
            Inst A(a.config()), B(b.config());
            if (!A.p || !B.p) return;
            warm_fs(A.p, a.m, fs_of({tl(0, 0, 0)}), 0);
            warm_fs(B.p, b.m, fs_of({tl(0, 0, 0)}), 0);
            for (int i = 1; i <= 5; ++i) {
                FS f = fs_of({rz(0.02 * i, 0.05f * static_cast<float>(i), 0.01f * static_cast<float>(i), 0.0f)});
                f.mco = {cs.ov};
                Output oa(total_nodes(a.m), 0), ob(total_nodes(b.m), 0);
                CHECK_EQ(step_fs(A.p, a.m, f, &oa), MIYURA_OK);
                CHECK_EQ(step_fs(B.p, b.m, f, &ob), MIYURA_OK);
                for (size_t k = 0; k < oa.pos.size(); ++k) CHECK(v3_near(V3{oa.pos[k].x, oa.pos[k].y, oa.pos[k].z}, V3{ob.pos[k].x, ob.pos[k].y, ob.pos[k].z}, 1e-5f));
            }
            CHECK_EQ(x5_st(A.p, 0).fade, 0u);
        }
    }
}

// ================================================================ 场景
namespace {

MiyuraMat4x4 sc_parent(int k, int i) {
    const float fi = static_cast<float>(i);
    float tx = 0.03f * fi + 0.5f * static_cast<float>(k);
    const float ty = 0.01f * static_cast<float>(i % 5);
    if (k == 0 && i >= 45) tx += 3.0f;   // 第 45 帧：链 0 的父单帧跳 3 米（低于时间适配层阈值 5 米）
    if (k == 1 && i >= 90) tx += 8.0f;   // 第 90 帧：父 1 跳 8 米（advance_time 瞬移）
    return rz(0.01 * (k + 1) * i, tx, ty, 0.0f);
}
MiyuraMat4x4 sc_bone(uint32_t id, int i) {
    float tx = 0.05f + 0.002f * static_cast<float>(i);
    double a = 0.02 * i * static_cast<double>(id % 3 + 1) / 2.0;
    if (id == 7 && i >= 60) tx += 4.0f;  // 参考骨 7：第 60 帧平移突变 4 米
    if (id == 9 && i >= 80) a += 1.5;    // 参考骨 9：第 80 帧旋转突变 1.5 rad
    return rz(a, tx, -0.1f, 0.0f);
}
FS sc_fs(int i) {
    FS f;
    f.parents = {sc_parent(0, i), sc_parent(1, i)};
    for (uint32_t id : {7u, 8u, 9u, 10u}) f.bones.push_back({id, sc_bone(id, i)});
    return f;
}
std::vector<X5C> cfg_active(int variant) {
    X5C a, b, c;
    a.tr = 0.2f;
    a.rr = 0.5f;
    a.cap = 0.05f;
    a.w = 0.6f;
    a.tt = 1.0f;
    a.tq = 0.5f;
    a.ref = 7;
    a.pol = 3;
    a.ff = 4;
    b.rr = 0.3f;
    b.tt = 1.0f;
    b.pol = 2;
    c.tr = 0.4f;
    c.cap = 0.08f;
    c.w = 0.3f;
    c.tq = 0.5f;
    c.ref = 9;
    c.pol = 1;
    if (variant == 1) {  // 热字段改动
        a.tr = 0.3f;
        a.rr = 0.4f;
        a.cap = 0.04f;
        a.w = 0.5f;
        a.tt = 1.2f;
        a.tq = 0.6f;
        b.tr = 0.25f;
        b.cap = 0.1f;
        b.tt = 0.9f;
        c.w = 0.4f;
        c.tr = -1.0f;
    }
    return {a, b, c};
}
std::vector<X5C> cfg_neutral(int variant) {
    X5C n;
    if (variant == 1) {
        n.tt = 2.0f;
        n.tq = 0.5f;
    }
    return {n, n, n};
}
Setup scn_setup(const std::vector<X5C>* x5, bool hot, bool tweak) {
    Setup s;
    r3::build_base_model(s.m);
    s.m.chains[0].move_cancel = 0.5f;
    s.m.chains[1].move_cancel = 0.2f;
    s.m.chains[2].move_cancel = -1.0f;
    s.m.finalize();
    if (tweak) r3::tweak_hot(s.m);
    (void)hot;
    if (x5) s.add_ext(5, x5_block(*x5));
    return s;
}

struct SRec {
    std::vector<Bytes> out, base, ext;
    SRec() : out(121), base(121), ext(121) {}
};
Bytes ext_bytes(const MiyuraInstance* inst, uint32_t M) {
    Bytes r;
    for (uint32_t c = 0; c < M; ++c) {
        const X5St s = x5_st(inst, c);
        const uint8_t* p = reinterpret_cast<const uint8_t*>(&s.has);
        r.insert(r.end(), p, p + 4);
        const uint8_t* q = reinterpret_cast<const uint8_t*>(s.R.m);
        r.insert(r.end(), q, q + 64);
        p = reinterpret_cast<const uint8_t*>(&s.fade);
        r.insert(r.end(), p, p + 4);
    }
    return r;
}
bool has_x5(const MiyuraInstance* inst) {
    for (uint32_t k = 0; k < inst->ext.count; ++k)
        if (inst->ext.slots[k].d->id == 5u) return true;
    return false;
}

MiyuraStatus sc_frame(MiyuraInstance* inst, Setup& S, Setup* hot, int i, bool batch, Bytes* out) {
    const Model& m = S.m;
    FS fs = sc_fs(i);
    if (i == 15) CHECK_EQ(miyura_set_deferred_warmup(inst, 2), MIYURA_OK);
    if (i == 25) warm_fs(inst, m, fs, 1);
    if (i == 100) warm_fs(inst, m, fs, 3);
    if (hot && i == 35) CHECK_EQ(miyura_update_params(inst, hot->config(), nullptr), MIYURA_OK);
    fs.dt = 1.0f;
    fs.reset.assign(3, 0);
    if (i % 13 == 0) fs.pause = 1;
    if (i % 7 == 0 && !fs.pause) fs.dt = 0.0f;
    if (i % 19 == 0) fs.dt = 0.5f;
    if (i % 11 == 0) fs.reset[static_cast<size_t>(i % 3)] = 1;
    float delta = -1.0f;
    if (i == 30) delta = 2.5f / 64.0f;
    if (i == 31) delta = 5.0f / 64.0f;
    if (i == 70) delta = 9.5f / 64.0f;
    if (i == 90) delta = 3.0f / 64.0f;
    Output o(total_nodes(m), total_terminals(m));
    o.fill(0xAB);
    MiyuraStatus st;
    if (delta >= 0.0f) {
        Frame f = mkf(m, 0, fs);
        MiyuraTimeAdvanceInput a = r3::adv_of(f);
        uint32_t n = 0;
        st = miyura_advance_time(inst, delta, &a, &o.out, &n);
    } else {
        Frame f = mkf(m, completed(inst) + 1, fs);
        if (batch) {
            MiyuraInstance* arr[1] = {inst};
            uint32_t bad = 0;
            st = miyura_step_batch(arr, &f.in, &o.out, 1, &bad);
        } else {
            st = miyura_step(inst, &f.in, &o.out);
        }
    }
    *out = o.bytes();
    return st;
}
void sc_run(MiyuraInstance* inst, Setup& S, Setup* hot, int from, int to, bool batch, SRec* rec) {
    for (int i = from; i <= to; ++i) {
        const MiyuraStatus st = sc_frame(inst, S, hot, i, batch, &rec->out[static_cast<size_t>(i)]);
        CHECK_EQ(static_cast<int>(st), static_cast<int>(MIYURA_OK));
        rec->base[static_cast<size_t>(i)] = base_bytes(inst);
        rec->ext[static_cast<size_t>(i)] = has_x5(inst) ? ext_bytes(inst, 3) : Bytes();
    }
}
int first_diff(const SRec& a, const SRec& b, int lo, int hi, bool ext) {
    for (int i = lo; i <= hi; ++i) {
        const size_t k = static_cast<size_t>(i);
        if (a.out[k] != b.out[k] || a.base[k] != b.base[k]) return i;
        if (ext && a.ext[k] != b.ext[k]) return i;
    }
    return 0;
}
void sc_prelude(MiyuraInstance* inst, const Model& m) { warm_fs(inst, m, sc_fs(0), 2); }
SRec sc_full(Setup& S, Setup* hot, bool batch = false) {
    SRec r;
    Inst I(S.config());
    CHECK(I.p != nullptr);
    if (!I.p) return r;
    sc_prelude(I.p, S.m);
    sc_run(I.p, S, hot, 1, 120, batch, &r);
    return r;
}
}  // namespace

// ================================================================ 中性等价
TEST(c_x5_1_neutral_equivalence_120_frames) {
    Setup none = scn_setup(nullptr, false, false), none_h = scn_setup(nullptr, true, true);
    SRec ref = sc_full(none, &none_h);
    for (int variant = 0; variant < 2; ++variant) {
        const std::vector<X5C> base = cfg_neutral(variant), hotc = cfg_neutral(1 - variant);
        Setup n = scn_setup(&base, false, false), nh = scn_setup(&hotc, true, true);
        SRec r = sc_full(n, &nh);
        CHECK_EQ(first_diff(ref, r, 1, 120, false), 0);
        for (int i = 1; i <= 120; ++i) {
            // 扩展区状态全程全零
            const Bytes& e = r.ext[static_cast<size_t>(i)];
            bool zero = e.size() == 216u;
            for (uint8_t b : e) zero = zero && b == 0u;
            CHECK(zero);
        }
    }
    // 编码为全 0 比例哨兵（-1.0f）之外的 +0.0f 并非中性：确有扩展作用（对照）
    std::vector<X5C> act = cfg_neutral(0);
    act[0].tr = 0.0f;
    Setup a = scn_setup(&act, false, false), ah = scn_setup(&act, true, true);
    SRec ra = sc_full(a, &ah);
    CHECK(first_diff(ref, ra, 1, 120, false) != 0);
}

// ================================================================ 跨帧状态、预热与快照；四种回放逐位一致
TEST(c_x5_8_four_replays_bitwise_equal_with_reference_and_fade_in_flight) {
    const std::vector<X5C> cfg = cfg_active(0);
    Setup S = scn_setup(&cfg, false, false);
    SRec on;
    Bytes snap46;
    {
        Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        sc_prelude(I.p, S.m);
        sc_run(I.p, S, nullptr, 1, 46, false, &on);
        snap46 = r3::save(I.p);
        const X5St s0 = x5_st(I.p, 0);
        CHECK_EQ(s0.has, 1u);
        CHECK_EQ(s0.fade, 2u);  // 衰减在途（第 45 帧突变，策略 3，fade_frames = 4）
        sc_run(I.p, S, nullptr, 47, 100, false, &on);
        // 回溯：载入第 46 帧存档，重跑 47..100
        const Bytes snap100 = r3::save(I.p);
        CHECK_EQ(r3::load(I.p, snap46), MIYURA_OK);
        CHECK(r3::save(I.p) == snap46);
        SRec rb;
        sc_run(I.p, S, nullptr, 47, 100, false, &rb);
        CHECK_EQ(first_diff(on, rb, 47, 100, true), 0);
        CHECK(r3::save(I.p) == snap100);
    }
    // 整段离线（批量入口）
    {
        SRec off;
        Inst I(S.config());
        CHECK(I.p != nullptr);
        if (!I.p) return;
        sc_prelude(I.p, S.m);
        sc_run(I.p, S, nullptr, 1, 100, true, &off);
        CHECK_EQ(first_diff(on, off, 1, 100, true), 0);
    }
    // 分段离线：A 跑 1..46 存档，新实例 B 载入后跑 47..100
    {
        SRec rb;
        Inst B(S.config());
        CHECK(B.p != nullptr);
        if (!B.p) return;
        CHECK_EQ(r3::load(B.p, snap46), MIYURA_OK);
        CHECK(r3::save(B.p) == snap46);
        sc_run(B.p, S, nullptr, 47, 100, true, &rb);
        CHECK_EQ(first_diff(on, rb, 47, 100, true), 0);
    }
    // 参考骨与衰减确有作用：关闭扩展后输出不同；重复运行逐位一致
    Setup none = scn_setup(nullptr, false, false);
    SRec nn = sc_full(none, nullptr);
    Setup S2 = scn_setup(&cfg, false, false);
    SRec a = sc_full(S2, nullptr), b = sc_full(S, nullptr);
    CHECK_EQ(first_diff(a, b, 1, 120, true), 0);
    CHECK(first_diff(a, nn, 1, 120, false) != 0);
    // 120 帧内各链状态确有被触及（有参考骨链 has_prev_ref == 1）
    CHECK(a.ext[120].size() == 216u);
    uint32_t has0 = 0, has2 = 0, has1 = 0;
    std::memcpy(&has0, a.ext[120].data(), 4);
    std::memcpy(&has1, a.ext[120].data() + 72, 4);
    std::memcpy(&has2, a.ext[120].data() + 144, 4);
    CHECK_EQ(has0, 1u);
    CHECK_EQ(has1, 0u);
    CHECK_EQ(has2, 1u);
}

TEST(c_x5_8_warmup_states_and_suppressed_jump_detection) {
    // 链 0：参考骨 + 策略 3 + 极小旋转阈值；链 1：无参考骨非中性
    Setup mk;
    mk.m = hang(2, false);
    X5C c0, c1;
    c0.tr = 0.3f;
    c0.w = 0.5f;
    c0.ref = kRefBone;
    c0.pol = 3;
    c0.tq = 1.0e-5f;
    c0.ff = 4;
    c1.tr = 0.5f;
    const Params prm = x5_block({c0, c1});
    auto make = [&]() {
        Setup s;
        s.m = mk.m;
        s.add_ext(5, prm);
        return s;
    };
    MiyuraMat4x4 eps = tl(0.2f, 0, 0);  // 满足规格ε_ortho 的合法刚体微扰：行范数略小于 1，使 tr < tr_thr（不抑制即误触发）
    eps.m[0] = 1.0f - 4.0e-5f;
    const MiyuraMat4x4 pe = eps;
    const FS fw = fs_of({pe, tl(0, 0, 0)}, &eps);
    Setup s0 = make(), s1 = make(), s2 = make();
    Inst D(s0.config()), Q(s1.config()), R(s2.config());
    if (!D.p || !Q.p || !R.p) return;
    CHECK(st_zero(D.p, 2));
    // miyura_warmup(..., 0)：全零
    warm_fs(R.p, s2.m, fw, 0);
    CHECK(st_zero(R.p, 2));
    // 延迟预热 3 轮 + 步进 vs 立即预热 3 轮 + 同帧步进：逐位一致；预热期间抑制突变（fade == 0）；has_prev_ref == 1
    CHECK_EQ(miyura_set_deferred_warmup(D.p, 3), MIYURA_OK);
    warm_fs(Q.p, s1.m, fw, 3);
    CHECK_EQ(x5_st(Q.p, 0).has, 1u);
    CHECK_EQ(x5_st(Q.p, 0).fade, 0u);
    CHECK_EQ(x5_st(Q.p, 1).has, 0u);
    Output od(total_nodes(s0.m), 0), oq(total_nodes(s1.m), 0);
    CHECK_EQ(step_fs(D.p, s0.m, fw, &od), MIYURA_OK);
    CHECK_EQ(step_fs(Q.p, s1.m, fw, &oq), MIYURA_OK);
    CHECK(od.bytes() == oq.bytes());
    CHECK(r3::state_eq(D.p, Q.p));
    CHECK(base_bytes(D.p) == base_bytes(Q.p));
    CHECK(ext_bytes(D.p, 2) == ext_bytes(Q.p, 2));
    // 非预热步进下同一微扰矩阵确会触发旋转突变（对照，证明预热的抑制是必要的）
    CHECK_EQ(x5_st(Q.p, 0).fade, 3u);
    // 运行若干帧使状态非零后，warmup(0) 彻底丢弃旧历史
    CHECK(!st_zero(Q.p, 2));
    warm_fs(Q.p, s1.m, fw, 0);
    CHECK(st_zero(Q.p, 2));
    // 立即预热 3 轮结束后无论此前状态如何，fade == 0、has == 1
    warm_fs(Q.p, s1.m, fw, 3);
    CHECK_EQ(x5_st(Q.p, 0).fade, 0u);
    CHECK_EQ(x5_st(Q.p, 0).has, 1u);
}

TEST(c_x5_8_snapshot_invariant_rejections) {
    Setup s;
    s.m = hang(2, false);
    X5C c0, c1;
    c0.tr = 0.3f;
    c0.w = 0.5f;
    c0.ref = kRefBone;
    c0.pol = 3;
    c0.tt = 1.0f;
    c0.ff = 4;
    c1.tr = 0.5f;
    s.add_ext(5, x5_block({c0, c1}));
    Inst I(s.config());
    if (!I.p) return;
    const MiyuraMat4x4 b0 = tl(0.1f, 0, 0);
    warm_fs(I.p, s.m, fs_of({tl(0, 0, 0), tl(0, 0, 0)}, &b0), 0);
    Output o(total_nodes(s.m), 0);
    CHECK_EQ(step_fs(I.p, s.m, fs_of({tl(0, 0, 0), tl(0, 0, 0)}, &b0), &o), MIYURA_OK);
    CHECK_EQ(step_fs(I.p, s.m, fs_of({tl(2, 0, 0), tl(0, 0, 0)}, &b0), &o), MIYURA_OK);  // 突变：fade = 3
    CHECK_EQ(x5_st(I.p, 0).fade, 3u);
    const Bytes good = r3::save(I.p);
    const size_t st0 = 128 + I.p->layout.float_end + 8 + 12;  // X5 私有状态起点（唯一扩展）
    CHECK_EQ(r3::rd32(good, st0 - 4), 144u);
    struct Case {
        const char* name;
        std::function<void(Bytes&)> f;
    };
    auto put = [](Bytes& b, size_t off, uint32_t v) { r3::wr32(b, off, v); };
    const std::vector<Case> cases = {
        {"has_prev_ref = 2", [&](Bytes& b) { put(b, st0, 2u); }},
        {"no-ref chain has_prev_ref = 1", [&](Bytes& b) { put(b, st0 + 72, 1u); }},
        {"has_prev_ref = 0 with nonzero matrix", [&](Bytes& b) { put(b, st0, 0u); }},
        {"has_prev_ref = 1 non-orthogonal", [&](Bytes& b) { put(b, st0 + 4, fb(2.0f)); }},
        {"has_prev_ref = 1 nan", [&](Bytes& b) { put(b, st0 + 8, 0x7FC00000u); }},
        {"fade == fade_frames", [&](Bytes& b) { put(b, st0 + 68, 4u); }},
        {"fade > fade_frames", [&](Bytes& b) { put(b, st0 + 68, 5u); }},
        {"jump_policy != 3 with fade != 0", [&](Bytes& b) { put(b, st0 + 72 + 68, 1u); }},
    };
    for (const Case& cs : cases) {
        Bytes bad = good;
        cs.f(bad);
        r3::fix_checksum(bad);
        const Bytes before = r3::save(I.p);
        ++tfw::checks();
        if (r3::load(I.p, bad) != MIYURA_ERR_INVALID_STATE_BLOB) tfw::report_fail(__FILE__, __LINE__, std::string("accepted: ") + cs.name);
        CHECK(r3::save(I.p) == before);  // 目标实例保持不变
    }
    // fade_frames - 1 与零状态合法
    {
        Bytes ok = good;
        r3::wr32(ok, st0 + 68, 3u);
        r3::fix_checksum(ok);
        CHECK_EQ(r3::load(I.p, ok), MIYURA_OK);
    }
    CHECK_EQ(r3::load(I.p, good), MIYURA_OK);
}

// ================================================================ 校验与定位
namespace {
X5C ok_chain() {
    X5C c;
    c.tr = 0.5f;
    return c;
}
Det vcheck(Params p, uint32_t M = 2, int model_kind = 0) {
    Setup s;
    s.m = hang(M, false);
    (void)model_kind;
    s.add_ext(5, std::move(p));
    return validate(s.config());
}
bool expect_loc(const char* name, const Det& d, MiyuraStatus st, uint32_t local, int32_t elem, int32_t chain) {
    ++tfw::checks();
    const bool ok = loc_is(d, st, 5, local, elem, chain, -1);
    if (!ok)
        tfw::report_fail(__FILE__, __LINE__,
                         std::string(name) + ": st=" + std::to_string(d.st) + " field=" + tfw::hex32(d.d.field_code) +
                             " elem=" + std::to_string(d.d.element_index) + " chain=" + std::to_string(d.d.chain_index) +
                             " node=" + std::to_string(d.d.node_index));
    return ok;
}
Params with(std::function<void(std::vector<X5C>&)> f, uint32_t M = 2) {
    std::vector<X5C> v(M, ok_chain());
    f(v);
    return x5_block(v);
}
}  // namespace

TEST(c_x5_9_validation_table_and_locations) {
    CHECK_EQ(vcheck(with([](auto&) {})).st, MIYURA_OK);
    {  // 边界合法
        Params p = with([](auto& v) {
            v[0].tq = tfw::ffrom(0x40490FDBu);
            v[0].tr = 1.0f;
            v[0].rr = 1.0f;
            v[0].cap = 1.0e6f;
            v[1].tt = 1.0e6f;
            v[1].pol = 3;
            v[1].ff = 600;
            v[1].w = 1.0f;
            v[1].ref = 7;
        });
        CHECK_EQ(vcheck(p).st, MIYURA_OK);
    }
    // L1
    expect_loc("bytes 8", vcheck(Params{{8u, 0u}}), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    expect_loc("ss mismatch", vcheck(x5_block({ok_chain(), ok_chain()}, -1, 1)), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    {
        Params q;  // struct_size == params_bytes == 16 且 chain_count = 0x80000000：64 位公式不回绕
        q.w = {16u, 0x80000000u, 0u, 0u};
        expect_loc("64-bit", vcheck(q), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
        Params q2;
        q2.w = {16u, 1u, 0u, 0u};
        expect_loc("count vs size", vcheck(q2), MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001, -1, -1);
    }
    // L2
    expect_loc("reserved0", vcheck(x5_block({ok_chain(), ok_chain()}, -1, -1, 1u, 0u)), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1, -1);
    expect_loc("reserved1", vcheck(x5_block({ok_chain(), ok_chain()}, -1, -1, 0u, 1u)), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1, -1);
    expect_loc("policy 4", vcheck(with([](auto& v) { v[1].pol = 4; })), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 1, 1);
    expect_loc("policy 4 beyond M", vcheck(with([](auto& v) { v[2].pol = 4; }, 3)), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 2, -1);
    expect_loc("reserved before policy", vcheck(x5_block({ok_chain(), [] { X5C c; c.pol = 9; return c; }()}, -1, -1, 5u, 0u)),
               MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020, -1, -1);
    // L3
    expect_loc("count != M (1)", vcheck(x5_block({ok_chain()})), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1, -1);
    expect_loc("count != M (3)", vcheck(x5_block({ok_chain(), ok_chain(), ok_chain()})), MIYURA_ERR_INVALID_ARGUMENT, 0x0003, -1, -1);
    expect_loc("w > 0, ref NONE", vcheck(with([](auto& v) { v[1].w = 0.5f; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 1, 1);
    expect_loc("ref set, w == 0", vcheck(with([](auto& v) { v[0].ref = 7; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 0, 0);
    expect_loc("policy != 0, thresholds 0", vcheck(with([](auto& v) { v[0].pol = 1; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0024, 0, 0);
    expect_loc("policy 3 ff 0", vcheck(with([](auto& v) { v[1].pol = 3; v[1].tt = 1.0f; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 1, 1);
    expect_loc("policy 3 ff 601", vcheck(with([](auto& v) { v[0].pol = 3; v[0].tt = 1.0f; v[0].ff = 601; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 0, 0);
    expect_loc("policy 1 ff 2", vcheck(with([](auto& v) { v[0].pol = 1; v[0].tt = 1.0f; v[0].ff = 2; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 0, 0);
    expect_loc("policy 0 ff 1", vcheck(with([](auto& v) { v[1].ff = 1; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 1, 1);
    {  // NaN 不触发 L3 0x0022，留交 L6 的 0x0043
        Params p = with([](auto& v) { v[0].w = tfw::ffrom(0x7FC00000u); v[0].ref = NONE; });
        expect_loc("nan w, ref NONE", vcheck(p), MIYURA_ERR_INVALID_DOMAIN, 0x0043, 0, 0);
    }
    // L3 链内最早成员偏移：0x0022 先于 0x0024 先于 0x0023
    expect_loc("0022 before 0024", vcheck(with([](auto& v) { v[0].w = 0.5f; v[0].pol = 1; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0022, 0, 0);
    expect_loc("0024 before 0023", vcheck(with([](auto& v) { v[0].pol = 3; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0024, 0, 0);
    // L6 逐码
    struct L6 {
        const char* name;
        std::function<void(X5C&)> f;
        uint32_t code;
    };
    const std::vector<L6> l6 = {
        {"tr -0.5", [](X5C& c) { c.tr = -0.5f; }, 0x0040},
        {"tr -0", [](X5C& c) { c.tr = -0.0f; }, 0x0040},
        {"tr 1+ulp", [](X5C& c) { c.tr = tfw::ffrom(0x3F800001u); }, 0x0040},
        {"tr nan", [](X5C& c) { c.tr = tfw::ffrom(0x7FC00000u); }, 0x0040},
        {"rr -0", [](X5C& c) { c.rr = -0.0f; }, 0x0041},
        {"rr 1+ulp", [](X5C& c) { c.rr = tfw::ffrom(0x3F800001u); }, 0x0041},
        {"cap -2", [](X5C& c) { c.cap = -2.0f; }, 0x0042},
        {"cap -0", [](X5C& c) { c.cap = -0.0f; }, 0x0042},
        {"cap 0x49742401", [](X5C& c) { c.cap = tfw::ffrom(0x49742401u); }, 0x0042},
        {"w -0", [](X5C& c) { c.w = -0.0f; }, 0x0043},
        {"w 1+ulp", [](X5C& c) { c.w = tfw::ffrom(0x3F800001u); c.ref = 7; }, 0x0043},
        {"tt -0", [](X5C& c) { c.tt = -0.0f; }, 0x0044},
        {"tt 0x49742401", [](X5C& c) { c.tt = tfw::ffrom(0x49742401u); }, 0x0044},
        {"tq -0", [](X5C& c) { c.tq = -0.0f; }, 0x0045},
        {"tq 0x40490FDC", [](X5C& c) { c.tq = tfw::ffrom(0x40490FDCu); }, 0x0045},
        {"tq inf", [](X5C& c) { c.tq = tfw::ffrom(0x7F800000u); }, 0x0045},
    };
    for (const L6& l : l6) expect_loc(l.name, vcheck(with([&](auto& v) { l.f(v[1]); })), MIYURA_ERR_INVALID_DOMAIN, l.code, 1, 1);
    // 多错误取首个：链 0 的 L6 与链 1 的 L3 → L3 先（层序）；同层链 0 先于链 1；同链按成员偏移
    expect_loc("layer order", vcheck(with([](auto& v) { v[0].tq = -0.0f; v[1].ff = 1; })), MIYURA_ERR_INVALID_ARGUMENT, 0x0023, 1, 1);
    expect_loc("chain order", vcheck(with([](auto& v) { v[1].tr = -0.5f; v[0].tq = -0.0f; })), MIYURA_ERR_INVALID_DOMAIN, 0x0045, 0, 0);
    expect_loc("offset order", vcheck(with([](auto& v) { v[0].tq = -0.0f; v[0].tt = -0.0f; v[0].cap = -2.0f; })), MIYURA_ERR_INVALID_DOMAIN, 0x0042, 0, 0);
    expect_loc("L2 before L3", vcheck(with([](auto& v) { v[1].pol = 5; v[0].w = 0.5f; })), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021, 1, 1);
}

TEST(c_x5_9_collision_bone_union_limit_4096) {
    // 66 条链，前 4096 个不同骨骼由模型静态碰撞体贡献（每链至多 63 个）
    auto build = [](uint32_t ref0, uint32_t ref1, Setup* s) {
        s->m = Model();
        for (uint32_t c = 0; c < 66; ++c) s->m.add_chain(2, 0.1f);
        uint32_t id = 1;
        for (uint32_t c = 0; c < 66 && id <= 4096; ++c)
            for (uint32_t k = 0; k < 63 && id <= 4096; ++k, ++id) {
                MiyuraStaticCollider sc{};
                sc.type = MIYURA_COLLIDER_SPHERE;
                sc.bone_id_a = id;
                sc.bone_id_b = NONE;
                sc.radius = 0.05f;
                s->m.prim[c].push_back(sc);
            }
        s->m.finalize();
        std::vector<X5C> v(66, ok_chain());
        v[0].w = 0.5f;
        v[0].ref = ref0;
        v[65].w = 0.5f;
        v[65].ref = ref1;
        s->add_ext(5, x5_block(v));
    };
    {
        Setup s;
        build(1, 4096, &s);  // 全部已在并集内
        CHECK_EQ(validate(s.config()).st, MIYURA_OK);
    }
    {
        Setup s;
        build(1, 5000, &s);  // 并入一个新骨骼：4097
        expect_loc("4097", validate(s.config()), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004, -1, -1);
    }
    {
        Setup s;
        build(5000, 5000, &s);  // 重复新骨骼只计一次，仍为 4097
        expect_loc("4097 dup", validate(s.config()), MIYURA_ERR_LIMIT_EXCEEDED, 0x0004, -1, -1);
    }
}

// ================================================================ 确定性、热更新、联合启用、K2 调用次数
TEST(c_x5_10_hot_update_and_topology_rejection) {
    const std::vector<X5C> c0 = cfg_active(0), c1 = cfg_active(1);
    Setup S = scn_setup(&c0, false, false), H = scn_setup(&c1, true, false);
    Inst I(S.config());
    if (!I.p) return;
    sc_prelude(I.p, S.m);
    SRec r;
    sc_run(I.p, S, nullptr, 1, 20, false, &r);
    const Bytes snap = r3::save(I.p);
    CHECK_EQ(miyura_update_params(I.p, H.config(), nullptr), MIYURA_OK);
    CHECK_EQ(r3::load(I.p, snap), MIYURA_OK);  // 热更新后既有快照仍可加载
    auto reject = [&](std::function<void(std::vector<X5C>&)> f, uint32_t sub, uint32_t field) {
        std::vector<X5C> v = cfg_active(1);
        f(v);
        Setup U = scn_setup(&v, true, false);
        MiyuraErrorDetail d = r3::sentinel_detail();
        const Bytes before = r3::save(I.p);
        const MiyuraStatus st = miyura_update_params(I.p, U.config(), &d);
        CHECK(st != MIYURA_OK);
        CHECK_EQ(d.status, st);
        CHECK_EQ(d.stage, 9u);
        CHECK_EQ(d.substage, sub);
        CHECK_EQ(d.field_code, field);
        CHECK_EQ(d.item_index, 0);
        CHECK(r3::save(I.p) == before);
    };
    // 热字段使 jump_policy != 0 的两阈值同为 +0.0f：⑨(h) L3 0x0024
    reject([](auto& v) { v[1].tt = 0.0f; v[1].tq = 0.0f; }, 8u, (5u << 16) | 0x0024u);
    reject([](auto& v) { v[0].tq = -0.0f; }, 8u, (5u << 16) | 0x0045u);
    // 拓扑字段：⑨(j)
    reject([](auto& v) { v[1].pol = 1; }, 10u, (5u << 16) | 0x7FFFu);
    reject([](auto& v) { v[0].ref = 8; }, 10u, (5u << 16) | 0x7FFFu);
    reject([](auto& v) { v[0].ff = 5; }, 10u, (5u << 16) | 0x7FFFu);
    // 热字段成功后，输出与重新创建 + 载入同一快照的实例一致
    {
        Inst J(H.config());
        if (!J.p) return;
        CHECK_EQ(r3::load(J.p, snap), MIYURA_OK);
        SRec ra, rb;
        sc_run(I.p, H, nullptr, 21, 40, false, &ra);
        sc_run(J.p, H, nullptr, 21, 40, false, &rb);
        CHECK_EQ(first_diff(ra, rb, 21, 40, true), 0);
    }
}

TEST(c_x5_10_k2_called_once_per_chain_per_frame) {
    for (int group = 0; group < 2; ++group) {
        Setup s;
        s.m = hang(2, group != 0);
        X5C c;
        c.tr = 0.5f;
        s.add_ext(5, x5_block({c, c}));
        s.add_ext(FX_REC, r3::blk4());
        Inst I(s.config());
        if (!I.p) return;
        Trace tr;
        I.p->test_ext_trace = &tr.t;
        warm_fs(I.p, s.m, fs_of({tl(0, 0, 0), tl(0, 0, 0)}), 0);
        for (int i = 1; i <= 6; ++i) {
            tr.clear();
            FS f = fs_of({tl(0.1f * static_cast<float>(i), 0, 0), tl(0, 0.1f * static_cast<float>(i), 0)});
            if (i == 3) f.pause = 1;
            if (i == 4) f.dt = 0.0f;
            Output o(total_nodes(s.m), 0);
            CHECK_EQ(step_fs(I.p, s.m, f, &o), MIYURA_OK);
            for (uint32_t ch = 0; ch < 2; ++ch) CHECK_EQ(tr.count(miyura::ext::PT_K2, ch, FX_REC, false), 1u);
        }
        // 预热：初始姿态不调用，每收敛轮每链一次
        tr.clear();
        warm_fs(I.p, s.m, fs_of({tl(0, 0, 0), tl(0, 0, 0)}), 0);
        CHECK_EQ(tr.count(miyura::ext::PT_K2, 0, FX_REC, true), 0u);
        warm_fs(I.p, s.m, fs_of({tl(0, 0, 0), tl(0, 0, 0)}), 3);
        for (uint32_t ch = 0; ch < 2; ++ch) CHECK_EQ(tr.count(miyura::ext::PT_K2, ch, FX_REC, true), 3u);
    }
}

TEST(c_x5_10_joint_with_x1_x6_creation_order_independent) {
    const std::vector<X5C> cfg = cfg_active(0);
    auto make = [&](bool rev) {
        Setup s = scn_setup(nullptr, false, false);
        std::vector<std::pair<uint32_t, Params>> ex;
        ex.push_back({1u, x1_block(fill_n(kT, 1.2f), fill_n(kT, 0.9f), fill_n(kT, 1.1f))});
        std::vector<X6Chain> ch(kM);
        for (auto& c : ch) {
            c.dir[0] = 0.6f;
            c.dir[1] = -0.8f;
            c.dir[2] = 0.0f;
            c.mag = 1.3f;
        }
        ex.push_back({6u, x6_block(ch, {})});
        ex.push_back({5u, x5_block(cfg)});
        if (rev) std::reverse(ex.begin(), ex.end());
        for (auto& e : ex) s.add_ext(e.first, e.second);
        return s;
    };
    Setup f = make(false), r = make(true), solo = scn_setup(&cfg, false, false);
    SRec a = sc_full(f, nullptr), b = sc_full(r, nullptr), c = sc_full(solo, nullptr);
    CHECK_EQ(first_diff(a, b, 1, 120, true), 0);
    CHECK(first_diff(a, c, 1, 120, false) != 0);  // X1 / X6 确有作用
    Inst X(f.config()), Y(r.config());
    if (!X.p || !Y.p) return;
    sc_prelude(X.p, f.m);
    sc_prelude(Y.p, r.m);
    SRec ra, rb;
    sc_run(X.p, f, nullptr, 1, 40, false, &ra);
    sc_run(Y.p, r, nullptr, 1, 40, false, &rb);
    CHECK(r3::save(X.p) == r3::save(Y.p));  // 基础区与扩展区逐字节相同
}

// ================================================================ 零堆分配
TEST(x5_zero_heap_allocation) {
    const std::vector<X5C> c0 = cfg_active(0), c1 = cfg_active(1);
    Setup S = scn_setup(&c0, false, false), H = scn_setup(&c1, true, false);
    Setup topo_bad = scn_setup(&c1, true, false);
    {
        std::vector<X5C> v = c1;
        v[0].pol = 2;
        topo_bad = scn_setup(&v, true, false);
    }
    Inst I(S.config());
    if (!I.p) return;
    const Model& m = S.m;
    const MiyuraInstanceConfig* hc = H.config();
    const MiyuraInstanceConfig* tc = topo_bad.config();
    std::vector<Frame> frames;
    for (int i = 1; i <= 24; ++i) frames.push_back(mkf(m, static_cast<uint64_t>(i), sc_fs(i + 40)));
    Frame wf = mkf(m, 0, sc_fs(3));
    MiyuraWarmupInput wi = warm_of(wf);
    Frame af = mkf(m, 0, sc_fs(5));
    MiyuraTimeAdvanceInput ai = r3::adv_of(af);
    Output o(total_nodes(m), total_terminals(m));
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(I.p, &n), MIYURA_OK);
    Bytes buf(n), garbage(n, 0x5A);
    MiyuraErrorDetail det = r3::sentinel_detail();
    uint32_t subs = 0, bad_idx = 0;
    {
        AllocScope sc;
        CHECK_EQ(miyura_warmup(I.p, &wi, 2, nullptr), MIYURA_OK);
        CHECK_EQ(miyura_set_deferred_warmup(I.p, 1), MIYURA_OK);
        for (size_t i = 0; i < 8; ++i) {
            frames[i].in.frame_index = completed(I.p) + 1;
            CHECK_EQ(miyura_step(I.p, &frames[i].in, &o.out), MIYURA_OK);
        }
        CHECK_EQ(miyura_advance_time(I.p, 2.5f / 64.0f, &ai, &o.out, &subs), MIYURA_OK);
        CHECK_EQ(miyura_update_params(I.p, hc, nullptr), MIYURA_OK);
        for (size_t i = 8; i < 12; ++i) {
            frames[i].in.frame_index = completed(I.p) + 1;
            MiyuraInstance* arr[1] = {I.p};
            CHECK_EQ(miyura_step_batch(arr, &frames[i].in, &o.out, 1, &bad_idx), MIYURA_OK);
        }
        CHECK_EQ(miyura_save_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK(miyura_update_params(I.p, tc, &det) != MIYURA_OK);
        CHECK(miyura_load_state(I.p, garbage.data(), n) != MIYURA_OK);
        CHECK_EQ(miyura_load_state(I.p, buf.data(), n), MIYURA_OK);
        CHECK_EQ(miyura_read_output(I.p, &o.out), MIYURA_OK);
        CHECK_EQ(sc.count(), 0u);
    }
}

// ---------------------------------------------------------------- D5：非有限数扫描只覆盖布局声明为 float 的私有状态字段
// X5 每链 72 B 记录：has_prev_ref(u32)、M_ref_prev(16 float，偏移 4..67)、fade_remaining(u32，偏移 68)。
// 整数字段的位模式恰为浮点 NaN / Inf（0x7f800001、0x7fffffff）不触发；M_ref_prev 区域或基础区的非有限浮点仍然触发。
TEST(r7_d5_nonfinite_scan_only_float_fields_of_ext_state) {
    Setup s;
    s.m = hang(3, false);
    s.add_ext(5, x5_block({X5C(), X5C(), X5C()}));
    Inst I(s.config());
    if (!I.p) return;
    const miyura::ext::ExtSlot* sl = nullptr;
    for (uint32_t k = 0; k < I.p->ext.count; ++k)
        if (I.p->ext.slots[k].d->id == 5u) sl = &I.p->ext.slots[k];
    CHECK(sl != nullptr);
    if (!sl) return;
    CHECK(miyura::state_all_finite(I.p, I.p->state));
    uint8_t* base = I.p->state + sl->state_offset;
    const uint32_t nan_bits = 0x7f800001u, inf_bits = 0x7f800000u;
    for (uint32_t c = 0; c < 3; ++c) {
        std::memcpy(base + 72u * c + 0u, &nan_bits, 4);   // has_prev_ref（整数）
        std::memcpy(base + 72u * c + 68u, &inf_bits, 4);  // fade_remaining（整数）
    }
    CHECK(miyura::state_all_finite(I.p, I.p->state));  // 整数字段不扫描
    std::memcpy(base + 72u * 1u + 4u, &nan_bits, 4);   // 链 1 的 M_ref_prev[0]（float）
    CHECK(!miyura::state_all_finite(I.p, I.p->state));
    std::memset(base, 0, sl->state_bytes);
    std::memcpy(base + 72u * 2u + 4u + 63u - 3u, &inf_bits, 4);  // 链 2 的 M_ref_prev[15]（记录内最后一个 float）
    CHECK(!miyura::state_all_finite(I.p, I.p->state));
    std::memset(base, 0, sl->state_bytes);
    CHECK(miyura::state_all_finite(I.p, I.p->state));
    // 基础区浮点段的非有限值仍被拦截
    const miyura::StateView sv = miyura::make_state_view(I.p->layout, I.p->state);
    std::memcpy(&sv.p[1].x, &nan_bits, 4);
    CHECK(!miyura::state_all_finite(I.p, I.p->state));
}

TFW_MAIN()
