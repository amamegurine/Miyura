// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 求值顺序逐字按；不使用 FMA。
#include <cstring>

#include "core/myr_collision.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_instance.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;
constexpr uint32_t kRec = 28u;
constexpr uint32_t kFlagStatic = 1u, kFlagGround = 2u;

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
inline V3 rd3(const float* d) { return V3{d[0], d[1], d[2]}; }

// 校验全序
MiyuraStatus x12_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* m = cfg->model;
    auto f = [&](MiyuraStatus st, uint32_t code, int32_t e, int32_t c) {
        err->status = st;
        err->local_code = code;
        err->element_index = e;
        err->chain_index = c;
        err->node_index = -1;
        return st;
    };
    if (bytes < kHdr) return f(MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1);
    const uint32_t ss = rdu(p, 0), M = rdu(p, 4);
    if (ss != bytes || static_cast<uint64_t>(ss) != 16ull + 28ull * static_cast<uint64_t>(M))
        return f(MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1);
    if (rdu(p, 8) != 0u) return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0002u, -1, -1);
    if (rdu(p, 12) != 0u) return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0003u, -1, -1);
    auto rec = [&](uint32_t k) { return p + kHdr + kRec * k; };
    auto cloc = [&](uint32_t c) { return c < m->chain_count ? static_cast<int32_t>(c) : -1; };
    for (uint32_t k = 0; k < M; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k);
        if ((rdu(r, 8) & ~(kFlagStatic | kFlagGround)) != 0u)
            return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0011u, ki, cloc(rdu(r, 0)));
        if (rdu(r, 4) > 2u) return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0012u, ki, cloc(rdu(r, 0)));
    }
    for (uint32_t k = 0; k < M; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k);
        const uint32_t c = rdu(r, 0);
        if (k >= 1u && !(c > rdu(rec(k - 1u), 0))) return f(MIYURA_ERR_INVALID_ARGUMENT, 0x0013u, ki, cloc(c));
        if (c < m->chain_count && rdu(r, 4) == 1u && chain_at(m, c)->has_terminal_bone == 0)
            return f(MIYURA_ERR_INVALID_ARGUMENT, 0x0014u, ki, cloc(c));
    }
    for (uint32_t k = 0; k < M; ++k)
        if (rdu(rec(k), 0) >= m->chain_count)
            return f(MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0015u, static_cast<int32_t>(k), -1);
    auto nonneg_le = [](const uint8_t* r, uint32_t off, float hi) {
        const uint32_t b = rdu(r, off);
        return (b >> 31) == 0u && rdf(r, off) <= hi;  // NaN 比较为假；+Inf > hi
    };
    for (uint32_t k = 0; k < M; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k), ci = static_cast<int32_t>(rdu(r, 0));
        if (!nonneg_le(r, 12, 10.0f)) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0040u, ki, ci);
        if (!nonneg_le(r, 16, 10.0f)) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0041u, ki, ci);
        const float mp = rdf(r, 20);
        if (!(mp > 0.0f && mp <= 1.0f)) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0042u, ki, ci);
        if (!nonneg_le(r, 24, 1.0f)) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0043u, ki, ci);
    }
    return MIYURA_OK;
}

uint64_t x12_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
// 拓扑投影 = 固定头 16 字节 + 各记录 chain（4 字节）
uint32_t x12_topo_bytes(const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr) return kHdr;
    const uint32_t M = rdu(p, 4);
    return (static_cast<uint64_t>(kHdr) + static_cast<uint64_t>(kRec) * M <= bytes) ? kHdr + 4u * M : kHdr;
}
void x12_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    const uint32_t n = x12_topo_bytes(p, bytes);
    std::memset(out, 0, n);
    if (bytes < kHdr) return;
    std::memcpy(out, p, kHdr);
    for (uint32_t k = 0; kHdr + 4u * k < n; ++k) std::memcpy(out + kHdr + 4u * k, p + kHdr + kRec * k, 4);
}

// 本链记录（chain 严格升序，二分查找）；无则 nullptr
const uint8_t* rec_of(const uint8_t* P, uint32_t c) {
    const uint32_t M = rdu(P, 4);
    uint32_t lo = 0, hi = M;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (rdu(P + kHdr + kRec * mid, 0) < c) lo = mid + 1;
        else hi = mid;
    }
    return (lo < M && rdu(P + kHdr + kRec * lo, 0) == c) ? P + kHdr + kRec * lo : nullptr;
}

struct Proxy {
    bool ok;
    float ell;  // ℓ
    float Lc;
    V3 dh;      // d̂
    V3 x0;
};

Proxy proxy_of(const Model& m, const StateView& S, uint32_t c, const uint8_t* r, float sx) {
    Proxy px{};
    const ChainParam& ch = m.chains[c];
    const uint32_t mode = rdu(r, 4);
    if (mode == 0u || ch.N < 2u) return px;
    px.ell = (mode == 1u) ? (sx * ch.L_term) : (sx * rdf(r, 12));
    if (!(px.ell > k::EPS_GEOM)) return px;
    const V3 a = S.p[ch.flat + ch.N - 2u], b = S.p[ch.flat + ch.N - 1u];
    const V3 d = sub(b, a);
    const float q = len2(d);
    if (!(q > k::EPS_GEOM)) return px;
    px.Lc = sqrt_f32(q);
    px.dh = mul(1.0f / px.Lc, d);
    px.x0 = add(b, mul(px.ell, px.dh));
    px.ok = true;
    return px;
}

// 杠杆折算并写回末节点
void apply_push(const Model& m, const StateView& S, uint32_t c, const uint8_t* r, float sx, const Proxy& px, V3 D,
                bool first_zero) {
    const ChainParam& ch = m.chains[c];
    const float dpar = dot(D, px.dh);
    const V3 dperp = sub(D, mul(dpar, px.dh));
    const float alpha = px.Lc / (px.Lc + px.ell);
    V3 dn = add(mul(alpha, dperp), mul(rdf(r, 24) * dpar, px.dh));
    const float lim = rdf(r, 20) * (sx * m.node(c, ch.N - 1u).L);
    const float q = len2(dn);
    if (q > (lim * lim)) dn = mul(lim / sqrt_f32(q), dn);
    const uint32_t ix = ch.flat + ch.N - 1u;
    S.p[ix] = add(S.p[ix], dn);
    if (first_zero) S.p_prev[ix] = add(S.p_prev[ix], dn);
    S.hit_count[ix] = S.hit_count[ix] + 1.0f;
}

// 静态接触（二级环境层在启用时先、主列表后；门限节点 g = N-1）
void q1_hook(HookCtx& ctx) {
    const Q1View* v = static_cast<const Q1View*>(ctx.point_data);
    const uint8_t* r = rec_of(ctx.params, v->chain);
    if (r == nullptr || (rdu(r, 8) & kFlagStatic) == 0u) return;
    if (v->control->skip_static_collision != 0) return;
    const Model& m = ctx.inst->model;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const Proxy px = proxy_of(m, S, v->chain, r, v->scale_x);
    if (!px.ok) return;
    const ChainParam& ch = m.chains[v->chain];
    const uint32_t g = ch.N - 1u;
    const float rx = rdf(r, 16);
    V3 x = px.x0;
    uint32_t hits = 0;
    for (int pass = 0; pass < 2; ++pass) {
        const int layer = (pass == 0) ? 1 : 0;
        if (layer == 1 && v->control->enable_secondary_env != 1) continue;
        const uint32_t first = (layer == 0) ? ch.prim_first : ch.sec_first;
        const uint32_t count = S.cache_valid[v->chain * 2u + (layer == 0 ? 0u : 1u)];
        for (uint32_t n = 0; n < count; ++n) {
            const uint32_t j = first + n;
            if (point_gate_skip(m.colliders[j], g)) continue;
            const float* e = S.cache + static_cast<size_t>(j) * CACHE_FLOATS;
            const uint32_t type = S.cache_type[j];
            V3 dp{};
            bool hit = false;
            if (type == 5) {
                M4 MA;
                std::memcpy(MA.m, e, sizeof MA.m);
                hit = point_obb(x, MA, rd3(e + 16), rd3(e + 19), rx + e[22], &dp);
            } else {
                const float R = rx + e[6];
                const V3 A = rd3(e), B = rd3(e + 3);
                switch (type) {
                    case 1: hit = point_sphere(x, A, R, &dp); break;
                    case 2: hit = point_capsule(x, A, B, R, &dp); break;
                    case 3: hit = point_plane(x, A, B, R, &dp); break;
                    case 4: hit = point_ellipsoid(x, A, B, R, &dp); break;
                    default: break;
                }
            }
            if (hit) {
                x = add(x, dp);
                ++hits;
            }
        }
    }
    if (hits == 0u) return;
    apply_push(m, S, v->chain, r, v->scale_x, px, sub(x, px.x0), v->first_zero);
}

// 地面
void q2_hook(HookCtx& ctx) {
    Q2View* v = static_cast<Q2View*>(ctx.point_data);
    const uint8_t* r = rec_of(ctx.params, v->chain);
    if (r == nullptr || (rdu(r, 8) & kFlagGround) == 0u) return;
    const Model& m = ctx.inst->model;
    const ChainParam& ch = m.chains[v->chain];
    const uint32_t mode = rdu(r, 4);
    if (mode == 0u || ch.N < 2u) return;
    const float ell = (mode == 1u) ? (v->scale_x * ch.L_term) : (v->scale_x * rdf(r, 12));
    if (!(ell > k::EPS_GEOM)) return;
    const float rx = rdf(r, 16);
    v->proxy_len = ell;  // 第 1 项
    v->proxy_radius = rx;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const Proxy px = proxy_of(m, S, v->chain, r, v->scale_x);
    if (!px.ok) return;
    const float yx = v->y_base + rx;
    if (!(px.x0.y < yx)) return;
    apply_push(m, S, v->chain, r, v->scale_x, px, V3{0.0f, yx - px.x0.y, 0.0f}, v->first_zero);
}

void x12_hook(Point pt, HookCtx& ctx) {
    if (rdu(ctx.params, 4) == 0u) return;  // 中性
    if (pt == PT_Q1) q1_hook(ctx);
    else if (pt == PT_Q2) q2_hook(ctx);
}

ExtDescriptor make_x12() {
    ExtDescriptor d{};
    d.id = 12;
    d.version = 1;
    d.intro_minor = 3;
    d.profile_mask = 3u;
    d.state_class = StateClass::N;
    d.point_mask = (1u << PT_Q1) | (1u << PT_Q2);
    d.whole_instance_mask = 0;
    d.table_order[PT_Q1] = 1;
    d.table_order[PT_Q2] = 1;
    d.validate_params = x12_validate;
    d.state_bytes = x12_state_bytes;
    d.topology_bytes = x12_topo_bytes;
    d.write_topology = x12_write_topo;
    d.hook = x12_hook;
    return d;
}

}  // namespace

const ExtDescriptor* x12_descriptor() {
    static const ExtDescriptor d = make_x12();
    return &d;
}

}  // namespace ext
}  // namespace miyura
