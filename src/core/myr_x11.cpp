// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X11 C4 联合点投影与侧别历史（规格修订第二节第 3 项、
// ）。挂接 P3（静态表序 1，按链）、J1、Z1（均按链）；状态类别 H，含类别 S 子区。
// 状态布局：按参数块记录顺序逐链排布，每链依次为
//   H 区节点块 i = 1..N-1（每块 96 字节）：x_hist[3] f32、hist_valid f32、4 个侧别槽（每槽 20 字节：ref_code u32、fresh u32、n[3] f32）；
//   H 区几何块（主列表 k = 0..P-1，再二级环境 k = 0..S-1，每块 52 字节）：kind u32、g[12] f32；
//   S 区节点块 i = 1..N-1（每块 12 字节）：p3_in[3] f32。
// “逐链排布、先 H 区后 S 区”按“每链内部先 H 后 S”实现。
#include <cstring>

#include "core/myr_collision.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_x11.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_constants.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {

// ---------------------------------------------------------------- 联合最小推出求解器（供单元测试直接调用）
// 输入起点 x0 与 m 条半空间约束 dot(x, n_k) >= b_k（1 <= m <= 4，n_k 为单位向量）。有解返回 true 并写出 δ。
bool s3c8_solve(V3 x0, const V3* n, const float* b, uint32_t m, V3* delta_out) {
    float g[4];
    for (uint32_t k = 0; k < m; ++k) g[k] = b[k] - dot(x0, n[k]);
    bool found = false;
    float best = 0.0f;
    V3 best_d{};
    auto consider = [&](V3 d) {
        for (uint32_t k = 0; k < m; ++k)
            if (!((dot(d, n[k]) - g[k]) >= -1e-6f)) return;  // 第 3 项
        const float q = len2(d);
        if (!found || q < best) {  // 第 4 项：严格小于才更新
            found = true;
            best = q;
            best_d = d;
        }
    };
    // 第 1 项：单元素 → 二元素 → 三元素，同规模按序号字典序
    for (uint32_t a = 0; a < m; ++a) consider(mul(g[a], n[a]));
    for (uint32_t a = 0; a < m; ++a)
        for (uint32_t bb = a + 1; bb < m; ++bb) {
            const float c = dot(n[a], n[bb]);
            const float det = 1.0f - (c * c);
            if (det <= 1e-6f) continue;
            const float al = (g[a] - (c * g[bb])) / det;
            const float be = (g[bb] - (c * g[a])) / det;
            consider(add(mul(al, n[a]), mul(be, n[bb])));
        }
    auto cross = [](V3 u, V3 v) {  // 分量式
        return V3{(u.y * v.z) - (u.z * v.y), (u.z * v.x) - (u.x * v.z), (u.x * v.y) - (u.y * v.x)};
    };
    for (uint32_t a = 0; a < m; ++a)
        for (uint32_t bb = a + 1; bb < m; ++bb)
            for (uint32_t cc = bb + 1; cc < m; ++cc) {
                const V3 ubc = cross(n[bb], n[cc]);
                const V3 uca = cross(n[cc], n[a]);
                const V3 uab = cross(n[a], n[bb]);
                const float det = dot(n[a], ubc);
                if (coll_fabs(det) <= 1e-6f) continue;
                const float s = 1.0f / det;
                consider(mul(s, add(add(mul(g[a], ubc), mul(g[bb], uca)), mul(g[cc], uab))));
            }
    if (found) *delta_out = best_d;
    return found;
}

namespace {

constexpr uint32_t kId = 11u;
constexpr uint32_t kHdr = 16u;
constexpr uint32_t kRec = 8u;
constexpr uint32_t kNodeH = 96u, kGeom = 52u, kNodeS = 12u, kSlot = 20u, kSlots = 4u;
constexpr uint32_t kFlagSkipSeg = 1u;

inline uint32_t rdu(const uint8_t* b, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, b + off, 4);
    return v;
}
inline float rdf(const uint8_t* b, uint32_t off) {
    float v;
    std::memcpy(&v, b + off, 4);
    return v;
}
inline void wru(uint8_t* b, uint32_t off, uint32_t v) { std::memcpy(b + off, &v, 4); }
inline void wrf(uint8_t* b, uint32_t off, float v) { std::memcpy(b + off, &v, 4); }
inline V3 rdv(const uint8_t* b, uint32_t off) { return V3{rdf(b, off), rdf(b, off + 4), rdf(b, off + 8)}; }
inline void wrv(uint8_t* b, uint32_t off, V3 v) {
    wrf(b, off, v.x);
    wrf(b, off + 4, v.y);
    wrf(b, off + 8, v.z);
}

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = -1;
    return st;
}

// 链描述中的规模
inline uint32_t desc_chain_bytes(const MiyuraChainDesc* ch) {
    const uint32_t n1 = ch->node_count >= 1u ? ch->node_count - 1u : 0u;
    return (kNodeH + kNodeS) * n1 + kGeom * (ch->primary_collider_count + ch->secondary_env_collider_count);
}
inline uint32_t model_chain_bytes(const ChainParam& ch) { return (kNodeH + kNodeS) * (ch.N - 1u) + kGeom * (ch.prim_count + ch.sec_count); }

// ---------------------------------------------------------------- 校验
MiyuraStatus x11_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* md = cfg->model;
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t ss = rdu(p, 0), M = rdu(p, 4);
    const uint64_t want = 16ull + 8ull * static_cast<uint64_t>(M);
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    // 枚举与保留位层：块内偏移升序
    if (rdu(p, 8) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0002u);
    if (rdu(p, 12) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0003u);
    for (uint32_t k = 0; k < M; ++k)
        if ((rdu(p, kHdr + kRec * k + 4) & ~kFlagSkipSeg) != 0u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0011u, static_cast<int32_t>(k));
    // 组合层：chain 严格升序（0x0012）、分阶段群组管线（0x0014，仅对引用有效的记录求值）；
    // 再到引用层 chain >= chain_count（0x0013）。层序按规格。
    const bool gm = group_mode_of(md);
    for (uint32_t k = 0; k < M; ++k) {
        const uint32_t c = rdu(p, kHdr + kRec * k);
        if (k > 0 && !(c > rdu(p, kHdr + kRec * (k - 1))))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0012u, static_cast<int32_t>(k));
        if (c < md->chain_count && !chain_in_group(gm, chain_at(md, c)->compute_mode))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0014u, static_cast<int32_t>(k), static_cast<int32_t>(c));
    }
    for (uint32_t k = 0; k < M; ++k)
        if (rdu(p, kHdr + kRec * k) >= md->chain_count)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0013u, static_cast<int32_t>(k));
    return MIYURA_OK;
}

uint64_t x11_state_bytes(const MiyuraInstanceConfig* cfg, const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr) return 0u;
    const uint32_t M = rdu(p, 4);
    uint64_t sum = 0;
    for (uint32_t k = 0; k < M && kHdr + kRec * (k + 1u) <= bytes; ++k) {
        const uint32_t c = rdu(p, kHdr + kRec * k);
        if (c < cfg->model->chain_count) sum += desc_chain_bytes(chain_at(cfg->model, c));
    }
    return sum;
}

// 拓扑投影：struct_size、chain_count，随后每条记录的 chain（flags 为热字段，不入）
uint32_t x11_topo_bytes(const uint8_t* p, uint32_t bytes) { return 8u + 4u * (bytes >= 8u ? rdu(p, 4) : 0u); }
void x11_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    const uint32_t M = bytes >= 8u ? rdu(p, 4) : 0u;
    std::memset(out, 0, 8u + 4u * M);
    if (bytes >= 8u) std::memcpy(out, p, 8);
    for (uint32_t k = 0; k < M && kHdr + kRec * (k + 1u) <= bytes; ++k) std::memcpy(out + 8u + 4u * k, p + kHdr + kRec * k, 4);
}

// ---------------------------------------------------------------- 状态寻址
struct ChainBlk {
    bool listed = false;
    uint32_t flags = 0;
    uint8_t* h_node = nullptr;  // 节点 i 的 H 块：h_node + 96·(i-1)
    uint8_t* h_geom = nullptr;  // 几何块 k：h_geom + 52·k（主列表在前）
    uint8_t* s_node = nullptr;  // 节点 i 的 S 块：s_node + 12·(i-1)
};
ChainBlk find_chain(const Model& m, const uint8_t* params, uint8_t* st, uint32_t chain) {
    ChainBlk b;
    if (st == nullptr) return b;
    const uint32_t M = rdu(params, 4);
    uint32_t off = 0;
    for (uint32_t k = 0; k < M; ++k) {
        const uint32_t c = rdu(params, kHdr + kRec * k);
        const ChainParam& ch = m.chains[c];
        if (c == chain) {
            b.listed = true;
            b.flags = rdu(params, kHdr + kRec * k + 4);
            b.h_node = st + off;
            b.h_geom = b.h_node + kNodeH * (ch.N - 1u);
            b.s_node = b.h_geom + kGeom * (ch.prim_count + ch.sec_count);
            return b;
        }
        off += model_chain_bytes(ch);
    }
    return b;
}
inline uint8_t* slot_at(const ChainBlk& b, uint32_t i, uint32_t s) { return b.h_node + kNodeH * (i - 1u) + 16u + kSlot * s; }

// ---------------------------------------------------------------- 几何（24 float 缓存条目布局，collision.h inside_entry 同约定）
struct Geo {
    uint32_t type;  // 0 = 无效
    float e[CACHE_FLOATS];
};
// 当前缓存条目（j 为 Model::colliders 下标）
Geo cur_geo(const StateView& S, uint32_t j) {
    Geo g;
    g.type = S.cache_type[j];
    std::memcpy(g.e, S.cache + static_cast<size_t>(j) * CACHE_FLOATS, sizeof g.e);
    return g;
}
// 几何块（上一提交几何）：位置数据取块，包围盒局部边界取当前参数
Geo blk_geo(const uint8_t* gb, const ColliderParam& cp) {
    Geo g;
    std::memset(&g, 0, sizeof g);
    g.type = rdu(gb, 0);
    if (g.type == 5u) {
        for (int i = 0; i < 12; ++i) g.e[i] = rdf(gb, 4u + 4u * static_cast<uint32_t>(i));
        g.e[15] = 1.0f;
        g.e[16] = cp.a.x;
        g.e[17] = cp.a.y;
        g.e[18] = cp.a.z;
        g.e[19] = cp.b.x;
        g.e[20] = cp.b.y;
        g.e[21] = cp.b.z;
    } else {
        for (int i = 0; i < 6; ++i) g.e[i] = rdf(gb, 4u + 4u * static_cast<uint32_t>(i));
    }
    return g;
}
void write_blk(uint8_t* gb, const Geo* g) {
    std::memset(gb, 0, kGeom);
    if (g == nullptr || g->type == 0u) return;
    wru(gb, 0, g->type);
    if (g->type == 5u) {
        for (uint32_t i = 0; i < 12; ++i) wrf(gb, 4u + 4u * i, g->e[i]);
    } else if (g->type == 1u) {
        for (uint32_t i = 0; i < 3; ++i) wrf(gb, 4u + 4u * i, g->e[i]);
    } else {
        for (uint32_t i = 0; i < 6; ++i) wrf(gb, 4u + 4u * i, g->e[i]);
    }
}
inline M4 m4_of(const Geo& g) {
    M4 M;
    for (int i = 0; i < 16; ++i) M.m[i] = g.e[i];
    return M;
}
inline V3 gA(const Geo& g) { return V3{g.e[0], g.e[1], g.e[2]}; }
inline V3 gB(const Geo& g) { return V3{g.e[3], g.e[4], g.e[5]}; }
inline bool unit_of(V3 v, float thr, V3* out) {
    const float q = len2(v);
    if (!(q > thr)) return false;
    *out = mul(1.0f / sqrt_f32(q), v);
    return true;
}

// side(x, g)
bool side(V3 x, const Geo& g, V3* n) {
    switch (g.type) {
        case 1: return unit_of(sub(x, gA(g)), k::EPS_GEOM, n);
        case 2: {
            const V3 A = gA(g), B = gB(g);
            const V3 d = sub(x, A), u = sub(B, A);
            const float qu = len2(u), t = dot(d, u);
            V3 v;
            if (t < 0.0f || qu <= k::EPS_GEOM) v = d;
            else if (t > qu) v = sub(x, B);
            else v = sub(d, mul(t / qu, u));
            return unit_of(v, k::EPS_GEOM, n);
        }
        case 4: {
            const V3 A = gA(g), B = gB(g);
            const float L = sqrt_f32(len2(sub(B, A)));
            if (L <= k::EPS_GEOM) return unit_of(sub(x, A), k::EPS_GEOM, n);
            const V3 v1 = sub(x, A), v2 = sub(x, B);
            const float q1 = len2(v1), q2 = len2(v2);
            if (q1 <= k::EPS_GEOM || q2 <= k::EPS_GEOM) return false;
            const float d1 = sqrt_f32(q1), d2 = sqrt_f32(q2);
            const V3 gg = add(mul(1.0f / d1, v1), mul(1.0f / d2, v2));
            const float qg = len2(gg);
            if (qg <= k::EPS_GEOM) return false;
            *n = mul(1.0f / sqrt_f32(qg), gg);
            return true;
        }
        case 3: *n = gB(g); return true;
        case 5: {
            const M4 MA = m4_of(g);
            const V3 q = inverse_point(MA, x);
            const float qk[3] = {q.x, q.y, q.z};
            const float Ak[3] = {g.e[16], g.e[17], g.e[18]};
            const float Bk[3] = {g.e[19], g.e[20], g.e[21]};
            float e[3], m[3];
            for (int i = 0; i < 3; ++i) {
                if (qk[i] < Ak[i]) { e[i] = qk[i] - Ak[i]; m[i] = Ak[i] - qk[i]; }
                else if (qk[i] > Bk[i]) { e[i] = qk[i] - Bk[i]; m[i] = qk[i] - Bk[i]; }
                else { e[i] = 0.0f; m[i] = 0.0f; }
            }
            V3 loc{};
            bool have = false;
            if (m[0] > 0.0f || m[1] > 0.0f || m[2] > 0.0f) have = unit_of(V3{e[0], e[1], e[2]}, k::EPS_GEOM, &loc);
            if (!have) {  // 最浅面序 -X, +X, -Y, +Y, -Z, +Z（严格小于才替换）
                float dd[6] = {qk[0] - Ak[0], Bk[0] - qk[0], qk[1] - Ak[1], Bk[1] - qk[1], qk[2] - Ak[2], Bk[2] - qk[2]};
                int f = 0;
                for (int j = 1; j <= 5; ++j)
                    if (dd[j] < dd[f]) f = j;
                float o[3] = {0.0f, 0.0f, 0.0f};
                o[f >> 1] = (f & 1) ? 1.0f : -1.0f;
                loc = V3{o[0], o[1], o[2]};
            }
            *n = transform_dir(MA, loc);
            return true;
        }
        default: return false;
    }
}

// transport(n, g_old → g_new)
bool transport(V3 n, const Geo& go, const Geo& gn, V3* out) {
    if (go.type == 0u || gn.type == 0u || go.type != gn.type) return false;
    switch (gn.type) {
        case 1: *out = n; return true;
        case 3: *out = gB(gn); return true;
        case 5: *out = transform_dir(m4_of(gn), inverse_vector(m4_of(go), n)); return true;
        default: {  // 2、4
            V3 eo, en;
            // 轴退化（B == A）时无单位轴可用：按无效处理
            if (!unit_of(sub(gB(go), gA(go)), 0.0f, &eo) || !unit_of(sub(gB(gn), gA(gn)), 0.0f, &en)) return false;
            const float np = dot(n, eo);
            const V3 t = sub(n, mul(np, eo));
            const V3 t2 = sub(t, mul(dot(t, en), en));
            const V3 n2 = add(mul(np, en), t2);
            return unit_of(n2, 1e-6f, out);
        }
    }
}

// support(c, n, R)
float support(const Geo& c, V3 n, float R) {
    switch (c.type) {
        case 1: return dot(gA(c), n) + R;
        case 2: {
            const float dA = dot(gA(c), n), dB = dot(gB(c), n);
            return ((dA >= dB) ? dA : dB) + R;
        }
        case 4: {
            const V3 A = gA(c), B = gB(c), b = sub(B, A);
            const float L = sqrt_f32(len2(b));
            if (L <= k::EPS_GEOM) return dot(A, n) + R;
            const V3 e = mul(1.0f / L, b);
            const V3 O = mul(add(A, B), 0.5f);
            const float cc = 0.5f * L;
            const float a2 = (R * R) + (cc * cc);
            const float np = dot(n, e);
            const V3 nperp = sub(n, mul(np, e));
            return dot(O, n) + sqrt_f32((a2 * (np * np)) + ((R * R) * len2(nperp)));
        }
        case 3: return dot(gA(c), gB(c)) + R;
        case 5: {
            const M4 MA = m4_of(c);
            const V3 tA{MA.m[3], MA.m[7], MA.m[11]};
            const V3 nl = inverse_vector(MA, n);
            const V3 a{c.e[16], c.e[17], c.e[18]}, b{c.e[19], c.e[20], c.e[21]};
            const V3 cl = mul(add(a, b), 0.5f);
            const float w0 = (b.x - a.x) * 0.5f, w1 = (b.y - a.y) * 0.5f, w2 = (b.z - a.z) * 0.5f;
            return ((dot(tA, n) + dot(cl, nl)) +
                    (((w0 * coll_fabs(nl.x)) + (w1 * coll_fabs(nl.y))) + (w2 * coll_fabs(nl.z)))) + R;
        }
        default: return 0.0f;
    }
}

// 链 c 的引用遍历（第 1 项次序）：二级环境层（启用时）下标升序，再主列表下标升序
struct Ref {
    uint32_t j;      // Model::colliders 下标
    uint32_t code;   // 1 + (layer << 8) + index
    uint32_t geom;   // 几何块序号（主列表在前）
};
uint32_t refs_of(const Model& m, uint32_t c, bool sec_on, Ref* out) {
    const ChainParam& ch = m.chains[c];
    uint32_t n = 0;
    if (sec_on)
        for (uint32_t k = 0; k < ch.sec_count; ++k) out[n++] = Ref{ch.sec_first + k, 1u + (1u << 8) + k, ch.prim_count + k};
    for (uint32_t k = 0; k < ch.prim_count; ++k) out[n++] = Ref{ch.prim_first + k, 1u + k, k};
    return n;
}
// ref_code 解码为（模型碰撞体下标、几何块序号）；非法返回 false
bool decode(const ChainParam& ch, uint32_t code, uint32_t* j, uint32_t* geom, uint32_t* layer) {
    if (code == 0u) return false;
    const uint32_t v = code - 1u, ly = v >> 8, ix = v & 0xFFu;
    if (ly == 0u && ix < ch.prim_count) { *j = ch.prim_first + ix; *geom = ix; *layer = 0; return true; }
    if (ly == 1u && ix < ch.sec_count) { *j = ch.sec_first + ix; *geom = ch.prim_count + ix; *layer = 1; return true; }
    return false;
}

// ---------------------------------------------------------------- P3 记录
void p3_record(HookCtx& ctx) {
    const MiyuraInstance* inst = ctx.inst;
    const Model& m = inst->model;
    const uint32_t c = ctx.chain;
    const PhaseView* v = static_cast<const PhaseView*>(ctx.point_data);
    StateView S = make_state_view(inst->layout, ctx.state);
    const ChainBlk b = find_chain(m, ctx.params, ctx.ext_state, c);
    if (!b.listed) return;
    const ChainParam& ch = m.chains[c];
    const MiyuraChainFrameControl& cc = phase_frame(*v).chain(c);
    if (!(ch.in_group && ch.post_p3_static == 1 && !chain_reset_done(S, c) && cc.skip_static_collision == 0 &&
          v->dt_eff > 0.0f))
        return;
    for (uint32_t i = 1; i < ch.N; ++i) wrv(b.s_node, kNodeS * (i - 1u), S.p[ch.flat + i]);
}

// ---------------------------------------------------------------- J1 联合点投影
void j1_hook(HookCtx& ctx) {
    J1View* jv = static_cast<J1View*>(ctx.point_data);
    const Model& m = ctx.inst->model;
    const uint32_t c = ctx.chain;
    const ChainBlk b = find_chain(m, ctx.params, ctx.ext_state, c);
    if (!b.listed) return;
    jv->handled = true;
    jv->skip_segments = (b.flags & kFlagSkipSeg) != 0u;
    StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const ChainParam& ch = m.chains[c];
    const bool sec_on = jv->control->enable_secondary_env == 1;
    constexpr uint32_t kMaxRef = 2u * MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN;
    Ref refs[kMaxRef];
    const uint32_t nref = refs_of(m, c, sec_on, refs);
    for (uint32_t i = 1; i < ch.N; ++i) {
        const uint32_t ix = ch.flat + i;
        const float ri = m.node(c, i).r;
        const V3 x0 = S.p[ix];
        const uint8_t* hn = b.h_node + kNodeH * (i - 1u);
        const bool hist_ok = rdf(hn, 12) == 1.0f;
        const V3 xh = rdv(hn, 0);
        // 第 1–2 项：外侧集合 O 与纳入的碰撞体约束
        uint32_t outside[kMaxRef], inc_code[kMaxRef];
        V3 inc_n[kMaxRef];
        float inc_b[kMaxRef];
        uint32_t nout = 0, ninc = 0;
        for (uint32_t r = 0; r < nref; ++r) {
            const Ref& rf = refs[r];
            const ColliderParam& cp = m.colliders[rf.j];
            if (point_gate_skip(cp, i)) continue;  // +
            const Geo cur = cur_geo(S, rf.j);
            const float R = ri + cp.r;
            if (!inside_entry(cur.type, cur.e, x0, R)) {
                outside[nout++] = r;
                continue;
            }
            const Geo prev = blk_geo(b.h_geom + kGeom * rf.geom, cp);
            V3 nj{};
            bool ok = false;
            if (hist_ok && prev.type != 0u && prev.type == cur.type && !inside_entry(prev.type, prev.e, xh, R)) {
                V3 s0;  // (a)
                ok = side(xh, prev, &s0) && transport(s0, prev, cur, &nj);
            } else {
                for (uint32_t s = 0; s < kSlots; ++s) {  // (b)
                    const uint8_t* sl = slot_at(b, i, s);
                    if (rdu(sl, 0) != rf.code) continue;
                    ok = transport(rdv(sl, 8), prev, cur, &nj);
                    break;
                }
            }
            if (!ok) continue;  // (c)：不施加约束
            if (cur.type == 3u) nj = gB(cur);  // 平面方向一律取自身法向
            inc_code[ninc] = rf.code;
            inc_n[ninc] = nj;
            inc_b[ninc] = support(cur, nj, R);
            ++ninc;
        }
        if (ninc != 0u) {
            // 第 4 项：P3 位移保护约束排在碰撞体约束之后
            V3 n[4];
            float bnd[4];
            uint32_t ncon = 0;
            for (uint32_t q = 0; q < ninc; ++q, ++ncon)
                if (ncon < 4u) {
                    n[ncon] = inc_n[q];
                    bnd[ncon] = inc_b[q];
                }
            const V3 d3 = sub(x0, rdv(b.s_node, kNodeS * (i - 1u)));
            const float q3 = len2(d3);
            if (q3 > k::EPS_GEOM) {
                const V3 dh = mul(1.0f / sqrt_f32(q3), d3);
                if (ncon < 4u) {
                    n[ncon] = dh;
                    bnd[ncon] = dot(x0, dh);
                }
                ++ncon;
            }
            // 第 5 项：超容量、无解或制造新穿插为失败
            bool success = false;
            V3 delta{};
            if (ncon <= 4u && s3c8_solve(x0, n, bnd, ncon, &delta)) {
                const V3 xp = add(x0, delta);
                success = true;
                for (uint32_t o = 0; o < nout && success; ++o) {
                    const Ref& rf = refs[outside[o]];
                    const Geo cur = cur_geo(S, rf.j);
                    if (inside_entry(cur.type, cur.e, xp, ri + m.colliders[rf.j].r)) success = false;
                }
                if (success) {  // 第 6 项成功分支
                    S.p[ix] = xp;
                    S.hit_count[ix] = S.hit_count[ix] + static_cast<float>(ninc);
                    if (jv->first_zero) S.p_prev[ix] = add(S.p_prev[ix], delta);
                }
            }
            if (!success) {  // 第 6 项失败分支：写侧别槽（已指向它的槽，否则第一个空槽，否则不写）
                for (uint32_t q = 0; q < ninc; ++q) {
                    uint8_t* tgt = nullptr;
                    for (uint32_t s = 0; s < kSlots && !tgt; ++s)
                        if (rdu(slot_at(b, i, s), 0) == inc_code[q]) tgt = slot_at(b, i, s);
                    for (uint32_t s = 0; s < kSlots && !tgt; ++s)
                        if (rdu(slot_at(b, i, s), 0) == 0u) tgt = slot_at(b, i, s);
                    if (!tgt) continue;
                    wru(tgt, 0, inc_code[q]);
                    wru(tgt, 4, 1u);
                    wrv(tgt, 8, inc_n[q]);
                }
            }
        }
        wrv(b.s_node, kNodeS * (i - 1u), V3{0.0f, 0.0f, 0.0f});  // 第 7 项
    }
}

// ---------------------------------------------------------------- Z1 提交（含外部重置 / 瞬移的 H 区清零）
void z1_hook(HookCtx& ctx) {
    const Z1View* zv = static_cast<const Z1View*>(ctx.point_data);
    const Model& m = ctx.inst->model;
    const uint32_t c = ctx.chain;
    const ChainBlk b = find_chain(m, ctx.params, ctx.ext_state, c);
    if (!b.listed) return;
    StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const ChainParam& ch = m.chains[c];
    const uint32_t P = ch.prim_count, Q = ch.sec_count;
    // 本链本帧在阶段 A 执行了重置 → H 区全部清零（重置帧不调用 J1、P3 记录，提前到此处清零与规格观测等价）
    if (chain_reset_done(S, c)) std::memset(b.h_node, 0, kNodeH * (ch.N - 1u) + kGeom * (P + Q));
    const bool sec_on = zv->control->enable_secondary_env == 1;
    const bool skip = zv->control->skip_static_collision != 0;
    auto current = [&](uint32_t layer, uint32_t j, Geo* g) {
        if (layer == 1u && !sec_on) return false;  // 二级环境层本步未刷新：无当前几何
        *g = cur_geo(S, j);
        return g->type != 0u;
    };
    for (uint32_t i = 1; i < ch.N; ++i) {
        const float ri = m.node(c, i).r;
        // 第 1 项：fresh == 0 的非空槽搬移到本步几何，无效则清空；随后全部 fresh = 0
        for (uint32_t s = 0; s < kSlots; ++s) {
            uint8_t* sl = slot_at(b, i, s);
            const uint32_t code = rdu(sl, 0);
            if (code == 0u || rdu(sl, 4) != 0u) continue;
            uint32_t j = 0, g = 0, ly = 0;
            Geo cur{};
            V3 nn{};
            const bool ok = decode(ch, code, &j, &g, &ly) && current(ly, j, &cur) &&
                            transport(rdv(sl, 8), blk_geo(b.h_geom + kGeom * g, m.colliders[j]), cur, &nn);
            if (!ok) std::memset(sl, 0, kSlot);
            else wrv(sl, 8, nn);
        }
        for (uint32_t s = 0; s < kSlots; ++s) {
            uint8_t* sl = slot_at(b, i, s);
            if (rdu(sl, 0) != 0u) wru(sl, 4, 0u);
        }
        // 第 2 项：节点已不在该碰撞体内部的槽清空（R 取槽所指引用）
        for (uint32_t s = 0; s < kSlots; ++s) {
            uint8_t* sl = slot_at(b, i, s);
            const uint32_t code = rdu(sl, 0);
            if (code == 0u) continue;
            uint32_t j = 0, g = 0, ly = 0;
            Geo cur{};
            if (!decode(ch, code, &j, &g, &ly) || !current(ly, j, &cur) ||
                !inside_entry(cur.type, cur.e, S.p[ch.flat + i], ri + m.colliders[j].r))
                std::memset(sl, 0, kSlot);
        }
    }
    // 第 3 项：几何块写入本步当前缓存
    for (uint32_t kk = 0; kk < P + Q; ++kk) {
        const uint32_t layer = kk < P ? 0u : 1u;
        const uint32_t j = kk < P ? ch.prim_first + kk : ch.sec_first + (kk - P);
        Geo cur{};
        const bool ok = !skip && current(layer, j, &cur);
        write_blk(b.h_geom + kGeom * kk, ok ? &cur : nullptr);
    }
    // 第 4、5 项
    for (uint32_t i = 1; i < ch.N; ++i) {
        uint8_t* hn = b.h_node + kNodeH * (i - 1u);
        wrv(hn, 0, S.p[ch.flat + i]);
        wrf(hn, 12, skip ? 0.0f : 1.0f);
        wrv(b.s_node, kNodeS * (i - 1u), V3{0.0f, 0.0f, 0.0f});
    }
}

void x11_hook(Point pt, HookCtx& ctx) {
    switch (pt) {
        case PT_P3: p3_record(ctx); break;
        case PT_J1: j1_hook(ctx); break;
        case PT_Z1: z1_hook(ctx); break;
        default: break;
    }
}

// ---------------------------------------------------------------- 预热清零、load_state 核验、非有限扫描
void x11_on_initial_pose(const MiyuraInstance*, const uint8_t*, uint32_t, uint8_t* st, uint32_t bytes) {
    if (st) std::memset(st, 0, bytes);  // 全部列出链的 H 区清零；S 区本为清洁态
}

// 逐链逐块遍历：fn(chain, kind, ptr)；kind 0 = H 节点块、1 = 几何块、2 = S 节点块
template <class F>
bool walk(const Model& m, const uint8_t* params, const uint8_t* st, uint32_t bytes, F fn) {
    const uint32_t M = rdu(params, 4);
    uint32_t off = 0;
    for (uint32_t kk = 0; kk < M; ++kk) {
        const ChainParam& ch = m.chains[rdu(params, kHdr + kRec * kk)];
        if (off + model_chain_bytes(ch) > bytes) return false;
        for (uint32_t i = 1; i < ch.N; ++i, off += kNodeH)
            if (!fn(ch, 0, st + off)) return false;
        for (uint32_t g = 0; g < ch.prim_count + ch.sec_count; ++g, off += kGeom)
            if (!fn(ch, 1, st + off)) return false;
        for (uint32_t i = 1; i < ch.N; ++i, off += kNodeS)
            if (!fn(ch, 2, st + off)) return false;
    }
    return true;
}

bool words_finite(const uint8_t* p, uint32_t n) {
    for (uint32_t o = 0; o < n; o += 4)
        if ((rdu(p, o) & 0x7f800000u) == 0x7f800000u) return false;
    return true;
}

// 只扫布局声明为 float 的字段
bool x11_state_finite(const MiyuraInstance* inst, const uint8_t* params, uint32_t, const uint8_t* st, uint32_t bytes) {
    return walk(inst->model, params, st, bytes, [](const ChainParam&, int kind, const uint8_t* q) {
        if (kind == 0) {
            if (!words_finite(q, 16)) return false;
            for (uint32_t s = 0; s < kSlots; ++s)
                if (!words_finite(q + 16u + kSlot * s + 8u, 12)) return false;
            return true;
        }
        if (kind == 1) return words_finite(q + 4, 48);
        return words_finite(q, kNodeS);
    });
}

bool x11_check_loaded(const MiyuraInstance* inst, const uint8_t* params, uint32_t, const uint8_t* st, uint32_t bytes) {
    return walk(inst->model, params, st, bytes, [](const ChainParam& ch, int kind, const uint8_t* q) {
        if (kind == 0) {
            const uint32_t hv = rdu(q, 12);
            if (hv != 0u && hv != 0x3f800000u) return false;  // hist_valid ∈ {0.0f, 1.0f}
            for (uint32_t s = 0; s < kSlots; ++s) {
                const uint8_t* sl = q + 16u + kSlot * s;
                const uint32_t code = rdu(sl, 0);
                if (rdu(sl, 4) != 0u) return false;  // fresh == 0
                uint32_t j = 0, g = 0, ly = 0;
                if (code != 0u && !decode(ch, code, &j, &g, &ly)) return false;
            }
            return true;
        }
        if (kind == 1) return rdu(q, 0) <= 5u;
        for (uint32_t o = 0; o < kNodeS; ++o)
            if (q[o] != 0u) return false;  // S 区清洁态
        return true;
    });
}

const ExtDescriptor kX11 = [] {
    ExtDescriptor d{};
    d.id = kId;
    d.version = 1;
    d.intro_minor = W7D_INTRO_MINOR;
    d.profile_mask = 3u;  // 档案 {1, 2}
    d.state_class = StateClass::H;
    d.point_mask = (1u << PT_P3) | (1u << PT_J1) | (1u << PT_Z1);
    d.whole_instance_mask = 0;
    d.table_order[PT_P3] = 1;
    d.table_order[PT_J1] = 1;
    d.table_order[PT_Z1] = 1;
    d.validate_params = x11_validate;
    d.state_bytes = x11_state_bytes;
    d.topology_bytes = x11_topo_bytes;
    d.write_topology = x11_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = x11_check_loaded;
    d.hook = x11_hook;
    d.collision_bones = nullptr;
    d.on_initial_pose = x11_on_initial_pose;
    d.state_finite = x11_state_finite;
    return d;
}();

}  // namespace

const ExtDescriptor* x11_descriptor() { return &kX11; }

}  // namespace ext
}  // namespace miyura
