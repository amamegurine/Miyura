// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {
namespace {

inline uint32_t rd_u(const uint8_t* b, uint32_t off) {
    uint32_t u;
    std::memcpy(&u, b + off, 4);
    return u;
}
inline float rd_f(const uint8_t* b, uint32_t off) {
    float f;
    std::memcpy(&f, b + off, 4);
    return f;
}
inline uint32_t bits(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}
inline bool nonfinite(float f) { return (bits(f) & 0x7f800000u) == 0x7f800000u; }
inline bool signbit_set(float f) { return (bits(f) & 0x80000000u) != 0u; }

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1, int32_t nd = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = nd;
    return st;
}

MiyuraStatus x6_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    if (bytes < 16u) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t M = cfg->model->chain_count;
    const uint32_t cc = rd_u(p, 4), A = rd_u(p, 8);
    const uint64_t want = 16ULL + 16ULL * cc + 20ULL * A;
    if (static_cast<uint64_t>(rd_u(p, 0)) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    if (rd_u(p, 12) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    uint64_t T = 0;
    for (uint32_t c = 0; c < M; ++c) T += chain_at(cfg->model, c)->node_count - 1u;
    if (cc != M) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u);
    if (A != 0u && static_cast<uint64_t>(A) != T) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0004u);
    for (uint32_t c = 0; c < M; ++c) {
        const uint32_t o = 16u + 16u * c;
        const V3 g{rd_f(p, o), rd_f(p, o + 4), rd_f(p, o + 8)};
        bool bad = nonfinite(g.x) || nonfinite(g.y) || nonfinite(g.z);
        if (!bad) {
            float d = len2(g) - 1.0f;
            if (!(d == d)) bad = true;
            else {
                if (d < 0.0f) d = -d;
                if (d > 1.0e-4f) bad = true;
            }
        }
        if (bad) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, static_cast<int32_t>(c), static_cast<int32_t>(c));
        const float m = rd_f(p, o + 12);
        if (nonfinite(m) || signbit_set(m) || m > 1000.0f)
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, static_cast<int32_t>(c), static_cast<int32_t>(c));
    }
    const uint32_t ab = 16u + 16u * M;
    uint32_t j = 0;
    for (uint32_t c = 0; c < M; ++c) {
        const uint32_t cnt = chain_at(cfg->model, c)->node_count - 1u;
        for (uint32_t i = 1; i <= cnt && j < A; ++i, ++j) {
            const uint32_t o = ab + 20u * j;
            auto L = [&](uint32_t code) {
                return fail(err, MIYURA_ERR_INVALID_DOMAIN, code, static_cast<int32_t>(j), static_cast<int32_t>(c),
                            static_cast<int32_t>(i));
            };
            if (nonfinite(rd_f(p, o)) || nonfinite(rd_f(p, o + 4)) || nonfinite(rd_f(p, o + 8))) return L(0x0042u);
            const float r = rd_f(p, o + 12);
            if (r != -1.0f && (nonfinite(r) || signbit_set(r) || r < k::EPS_GEOM || r > 1.0e6f)) return L(0x0043u);
            const float mf = rd_f(p, o + 16);
            if (nonfinite(mf) || signbit_set(mf) || mf > 1.0f) return L(0x0044u);
        }
    }
    return MIYURA_OK;
}

uint64_t x6_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
uint32_t x6_topo_bytes(const uint8_t*, uint32_t) { return 16u; }
void x6_write_topo(const uint8_t* p, uint32_t, uint8_t* out) { std::memcpy(out, p, 16); }

// 单侧广义重力算子 f_grav^X(p, q; G, w)
V3 f_grav_x(V3 p, V3 q, V3 gh, float G, float w) {
    if (!(G >= k::TAU_MIN)) return v3_zero();
    V3 d = sub(p, q);
    float L = sqrt_f32(len2(d));
    const V3 u = neg(gh);
    if (L <= G) {
        const float c = dot(d, u);
        const float delta = G - c;
        d = V3{d.x + (u.x * delta), d.y + (u.y * delta), d.z + (u.z * delta)};
        L = sqrt_f32(len2(d));
    }
    if (!(L >= k::TAU_MIN)) return v3_zero();
    const float sinv = 1.0f / L;
    const V3 n{sinv * d.x, sinv * d.y, sinv * d.z};
    const float s = dot(gh, n);
    const float gw = G * w;
    const float kk = s * gw;
    return V3{(gh.x * gw) + (n.x * kk), (gh.y * gw) + (n.y * kk), (gh.z * gw) + (n.z * kk)};
}

void x6_hook(Point, HookCtx& ctx) {
    F1View* v = static_cast<F1View*>(ctx.point_data);
    const uint8_t* P = ctx.params;
    const MiyuraInstance* inst = ctx.inst;
    const Model& mdl = inst->model;
    const uint32_t c = ctx.chain;
    const ChainParam& ch = mdl.chains[c];
    const uint32_t M = mdl.M;
    const uint32_t A = rd_u(P, 8);
    const uint32_t co = 16u + 16u * c;
    const uint32_t ab = 16u + 16u * M;
    const uint32_t N = v->node_count;
    const uint32_t base = ch.node_first;

    // 链级中性早退
    const bool dir_neutral = bits(rd_f(P, co)) == 0x00000000u && bits(rd_f(P, co + 4)) == 0xBF800000u &&
                             bits(rd_f(P, co + 8)) == 0x00000000u;
    const bool mag_neutral = bits(rd_f(P, co + 12)) == 0x3F800000u;
    bool any_att = false;
    if (A != 0u)
        for (uint32_t i = 1; i < N; ++i)
            if (bits(rd_f(P, ab + 20u * (base + i - 1u) + 12)) != 0xBF800000u) any_att = true;
    if (dir_neutral && mag_neutral && !any_att) return;

    const V3 gh{rd_f(P, co), rd_f(P, co + 4), rd_f(P, co + 8)};
    const float m = rd_f(P, co + 12);
    const StateView S = make_state_view(inst->layout, ctx.state);
    const V3* pos = &S.p[ch.flat];
    M4 Mroot{};
    if (any_att) Mroot = build_root_basis(*v->m_parent, hadamard(ch.t_local, v->scale), ch.a_base);

    for (uint32_t i = 1; i < N; ++i) {
        const float w = mdl.node(c, i).w;
        float a = 1.0f;
        if (A != 0u) {
            const uint32_t o = ab + 20u * (base + i - 1u);
            const float rho = rd_f(P, o + 12);
            if (rho != -1.0f) {
                const V3 e{rd_f(P, o), rd_f(P, o + 4), rd_f(P, o + 8)};
                const float fmin = rd_f(P, o + 16);
                const V3 ci = transform_point(Mroot, e);
                const V3 r{pos[i].x - ci.x, pos[i].y - ci.y, pos[i].z - ci.z};
                const float delta = sqrt_f32(len2(r));
                const float t = clamp(delta / rho, 0.0f, 1.0f);
                a = fmin + ((1.0f - fmin) * t);
            }
        }
        const float Gp = (v->G[i] * m) * a;
        V3 fi = f_grav_x(pos[i], pos[i - 1], gh, Gp, w);
        if (i + 1 < N) fi = mul(add(fi, f_grav_x(pos[i], pos[i + 1], gh, Gp, w)), 0.5f);
        v->f[i] = fi;
    }
}

const ExtDescriptor kX6 = [] {
    ExtDescriptor d{};
    d.id = 6;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_F1;
    d.whole_instance_mask = 0;
    d.table_order[PT_F1] = 1;
    d.validate_params = x6_validate;
    d.state_bytes = x6_state_bytes;
    d.topology_bytes = x6_topo_bytes;
    d.write_topology = x6_write_topo;
    d.hook = x6_hook;
    return d;
}();

}  // namespace

const ExtDescriptor* x6_descriptor() { return &kX6; }

}  // namespace ext
}  // namespace miyura
