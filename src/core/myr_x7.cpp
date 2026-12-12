// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 求值顺序逐字按；不使用 FMA、不使用 libm 超越函数（仅 sqrt_f32）。
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_instance.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 12u;
constexpr uint32_t kRec = 20u;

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

uint32_t total_nonroot(const MiyuraModelDesc* m) {
    uint32_t t = 0;
    for (uint32_t c = 0; c < m->chain_count; ++c) t += chain_at(m, c)->node_count - 1u;
    return t;
}
// 全局序号 j -> (链, 节点)
void locate(const MiyuraModelDesc* m, uint32_t j, ExtErr* err) {
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        uint32_t n = chain_at(m, c)->node_count - 1u;
        if (j < n) {
            err->chain_index = static_cast<int32_t>(c);
            err->node_index = static_cast<int32_t>(j + 1u);
            return;
        }
        j -= n;
    }
}

MiyuraStatus fail(ExtErr* err, MiyuraStatus st, uint32_t code, const MiyuraModelDesc* m, int32_t j) {
    err->status = st;
    err->local_code = code;
    err->element_index = j;
    err->chain_index = -1;
    err->node_index = -1;
    if (j >= 0 && m) locate(m, static_cast<uint32_t>(j), err);
    return st;
}

inline bool in_pi(float x) { return x >= -k::PI && x <= k::PI; }  // NaN/Inf 为假

MiyuraStatus x7_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* m = cfg->model;
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, nullptr, -1);
    const uint32_t ss = rdu(p, 0), C = rdu(p, 4), rsv = rdu(p, 8);
    if (static_cast<uint64_t>(ss) != 12ull + 20ull * static_cast<uint64_t>(C) || ss != bytes)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, nullptr, -1);
    if (rsv != 0) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, nullptr, -1);
    const uint32_t T = total_nonroot(m);
    if (C != 0 && C != T) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u, nullptr, -1);
    for (uint32_t j = 0; j < C; ++j) {
        const uint8_t* r = p + kHdr + kRec * j;
        if ((rdf(r, 8) == -1.0f) != (rdf(r, 12) == -1.0f))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, m, static_cast<int32_t>(j));
    }
    for (uint32_t j = 0; j < C; ++j) {
        const uint8_t* r = p + kHdr + kRec * j;
        const int32_t ji = static_cast<int32_t>(j);
        if (!in_pi(rdf(r, 0))) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, m, ji);
        if (!in_pi(rdf(r, 4))) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, m, ji);
        const bool en = rdf(r, 8) != -1.0f;
        if (en) {
            const float a0 = rdf(r, 8), a1 = rdf(r, 12);
            if (!(a0 >= k::EPS_GEOM && a0 <= k::PI)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0042u, m, ji);
            if (!(a1 >= k::EPS_GEOM && a1 <= k::PI)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0043u, m, ji);
        }
        const uint32_t mb = rdu(r, 16);
        if ((mb >> 31) != 0u || !(rdf(r, 16) <= k::bits(0x3F7D70A4u)))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0044u, m, ji);
    }
    return MIYURA_OK;
}

uint64_t x7_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
uint32_t x7_topo_bytes(const uint8_t*, uint32_t) { return 12u; }
void x7_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    std::memset(out, 0, 12);
    if (bytes >= 12) std::memcpy(out, p, 12);
}

// 第 2 至 6 项（版本 1 与版本 2 共用；a0、a1 由调用方按版本选取）
void x7_apply(H1View* v, float c0, float c1, float a0p, float a0n, float a1p, float a1n, float beta) {
    const float th0 = v->theta[0], th1 = v->theta[1];
    const float d0 = th0 - c0;
    const float d1 = th1 - c1;
    const float a0 = (d0 >= 0.0f) ? a0p : a0n;  // Δ_k >= 0（含 -0.0f）取 pos
    const float a1 = (d1 >= 0.0f) ? a1p : a1n;
    const float u0 = d0 / a0;
    const float u1 = d1 / a1;
    const float q = (u0 * u0) + (u1 * u1);
    const float r0 = 1.0f - beta;
    const float q0 = r0 * r0;
    if (!(q > q0)) return;
    const float rr = sqrt_f32(q);
    if (!(rr > r0)) return;
    float s;
    if (beta == 0.0f) {
        s = 1.0f / rr;
    } else {
        const float e = rr - r0;
        const float den = beta + e;
        float rout = r0 + ((beta * e) / den);
        if (rout > 1.0f) rout = 1.0f;
        s = rout / rr;
    }
    if (!(s < 1.0f)) return;
    const float n0 = c0 + (d0 * s);
    const float n1 = c1 + (d1 * s);
    if (n0 != th0 || n1 != th1) {
        v->theta[0] = n0;
        v->theta[1] = n1;
        v->is_clamped_ext = true;
    }
}

void x7_hook(Point, HookCtx& ctx) {
    H1View* v = static_cast<H1View*>(ctx.point_data);
    const uint8_t* P = ctx.params;
    if (rdu(P, 4) == 0u) return;
    const Model& m = ctx.inst->model;
    const uint32_t j = m.chains[v->chain].node_first + v->node - 1u;
    const uint8_t* r = P + kHdr + kRec * j;
    const float c0 = rdf(r, 0), c1 = rdf(r, 4), a0 = rdf(r, 8), a1 = rdf(r, 12), beta = rdf(r, 16);
    if (a0 == -1.0f) return;
    x7_apply(v, c0, c1, a0, a0, a1, a1, beta);
}

// ======================================================================== X7 第 2 版
constexpr uint32_t kHdr2 = 16u;
constexpr uint32_t kRec2 = 28u;

MiyuraStatus x7v2_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* m = cfg->model;
    auto f = [&](MiyuraStatus st, uint32_t code, int32_t e, int32_t c, int32_t n) {
        err->status = st;
        err->local_code = code;
        err->element_index = e;
        err->chain_index = c;
        err->node_index = n;
        return st;
    };
    if (bytes < kHdr2) return f(MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1, -1);
    const uint32_t ss = rdu(p, 0), C = rdu(p, 4);
    if (ss != bytes || static_cast<uint64_t>(ss) < 16ull + 4ull * static_cast<uint64_t>(C))
        return f(MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, -1, -1, -1);
    if (rdu(p, 8) != 0u) return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, -1, -1, -1);
    if (rdu(p, 12) != 0u) return f(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, -1, -1, -1);
    for (uint32_t k = 1; k < C; ++k)
        if (!(rdu(p, kHdr2 + 4u * k) > rdu(p, kHdr2 + 4u * (k - 1u))))
            return f(MIYURA_ERR_INVALID_ARGUMENT, 0x0010u, static_cast<int32_t>(k), -1, -1);
    uint64_t TX = 0;
    for (uint32_t k = 0; k < C; ++k) {
        const uint32_t c = rdu(p, kHdr2 + 4u * k);
        if (c >= m->chain_count) return f(MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0011u, static_cast<int32_t>(k), -1, -1);
        TX += chain_at(m, c)->node_count - 1u;
    }
    if (static_cast<uint64_t>(ss) != 16ull + 4ull * C + 28ull * TX)
        return f(MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0002u, -1, -1, -1);
    const uint32_t ro = kHdr2 + 4u * C;
    // 第 6 层：四半轴“等于 -1.0f”的个数既非 0 也非 4
    for (int pass = 0; pass < 2; ++pass) {
        uint32_t j = 0;
        for (uint32_t k = 0; k < C; ++k) {
            const uint32_t c = rdu(p, kHdr2 + 4u * k);
            const uint32_t n = chain_at(m, c)->node_count;
            for (uint32_t i = 1; i < n; ++i, ++j) {
                const uint8_t* r = p + ro + kRec2 * j;
                const int32_t ji = static_cast<int32_t>(j), ci = static_cast<int32_t>(c), ni = static_cast<int32_t>(i);
                uint32_t neg = 0;
                for (uint32_t a = 0; a < 4; ++a) neg += (rdf(r, 8u + 4u * a) == -1.0f) ? 1u : 0u;
                if (pass == 0) {
                    if (neg != 0u && neg != 4u) return f(MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, ji, ci, ni);
                    continue;
                }
                if (!in_pi(rdf(r, 0))) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0040u, ji, ci, ni);
                if (!in_pi(rdf(r, 4))) return f(MIYURA_ERR_INVALID_DOMAIN, 0x0041u, ji, ci, ni);
                if (neg == 0u)
                    for (uint32_t a = 0; a < 4; ++a) {
                        const float s = rdf(r, 8u + 4u * a);
                        if (!(s >= k::EPS_GEOM && s <= k::PI))
                            return f(MIYURA_ERR_INVALID_DOMAIN, 0x0042u + a, ji, ci, ni);
                    }
                const uint32_t mb = rdu(r, 24);
                if ((mb >> 31) != 0u || !(rdf(r, 24) <= k::bits(0x3F7D70A4u)))
                    return f(MIYURA_ERR_INVALID_DOMAIN, 0x0046u, ji, ci, ni);
            }
        }
    }
    return MIYURA_OK;
}

uint32_t x7v2_topo_bytes(const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr2) return kHdr2;
    const uint64_t C = rdu(p, 4);
    const uint64_t want = 16ull + 4ull * C;
    return static_cast<uint32_t>(want <= bytes ? want : kHdr2);
}
void x7v2_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    const uint32_t n = x7v2_topo_bytes(p, bytes);
    std::memset(out, 0, n);
    if (bytes >= n) std::memcpy(out, p, n);
}

void x7v2_hook(Point, HookCtx& ctx) {
    H1View* v = static_cast<H1View*>(ctx.point_data);
    const uint8_t* P = ctx.params;
    const uint32_t C = rdu(P, 4);
    if (C == 0u) return;
    const Model& m = ctx.inst->model;
    uint32_t j = 0;
    bool found = false;
    for (uint32_t k = 0; k < C; ++k) {  // 未列入的链不做任何事
        const uint32_t c = rdu(P, kHdr2 + 4u * k);
        if (c == v->chain) {
            found = true;
            break;
        }
        if (c > v->chain) break;
        j += m.chains[c].N - 1u;
    }
    if (!found) return;
    const uint8_t* r = P + kHdr2 + 4u * C + kRec2 * (j + v->node - 1u);
    const float a0n = rdf(r, 8);
    if (a0n == -1.0f) return;
    x7_apply(v, rdf(r, 0), rdf(r, 4), rdf(r, 12), a0n, rdf(r, 20), rdf(r, 16), rdf(r, 24));
}

ExtDescriptor make_x7() {
    ExtDescriptor d{};
    d.id = 7;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 3u;  // 档案 {1, 2}
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_H1;
    d.whole_instance_mask = 0;
    d.table_order[PT_H1] = 1;
    d.validate_params = x7_validate;
    d.state_bytes = x7_state_bytes;
    d.topology_bytes = x7_topo_bytes;
    d.write_topology = x7_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = nullptr;
    d.hook = x7_hook;
    return d;
}

ExtDescriptor make_x7v2() {
    ExtDescriptor d = make_x7();
    d.version = 2;
    d.intro_minor = 3;
    d.validate_params = x7v2_validate;
    d.topology_bytes = x7v2_topo_bytes;
    d.write_topology = x7v2_write_topo;
    d.hook = x7v2_hook;
    return d;
}

}  // namespace

const ExtDescriptor* x7_descriptor() {
    static const ExtDescriptor d = make_x7();
    return &d;
}
const ExtDescriptor* x7_v2_descriptor() {
    static const ExtDescriptor d = make_x7v2();
    return &d;
}

}  // namespace ext
}  // namespace miyura
