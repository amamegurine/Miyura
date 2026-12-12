// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;
constexpr uint32_t kPlaneBytes = 32u;
constexpr uint32_t kMaxPlanes = 256u;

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
inline float abs_f(float f) {
    const uint32_t u = bits(f) & 0x7fffffffu;
    float r;
    std::memcpy(&r, &u, 4);
    return r;
}

// 全局非根节点序 j → (链, 节点)
void locate(const MiyuraModelDesc* m, uint32_t j, ExtErr* err) {
    for (uint32_t c = 0; c < m->chain_count; ++c) {
        const uint32_t n = chain_at(m, c)->node_count - 1u;
        if (j < n) {
            err->chain_index = static_cast<int32_t>(c);
            err->node_index = static_cast<int32_t>(j + 1u);
            return;
        }
        j -= n;
    }
}
MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1, int32_t nd = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = nd;
    return st;
}

// ⑨(h)
MiyuraStatus x3_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* md = cfg->model;
    const uint32_t M = md->chain_count;
    // L1
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t ss = rd_u(p, 0), E = rd_u(p, 4), P = rd_u(p, 8);
    const uint64_t want = 16ULL + 16ULL * static_cast<uint64_t>(E) + 32ULL * static_cast<uint64_t>(P);
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t po = kHdr + 16u * E;  // planes[] 起点
    auto plane = [&](uint32_t k) { return p + po + kPlaneBytes * k; };
    auto chain_or_neg = [&](uint32_t k) {
        const uint32_t c = rd_u(plane(k), 0);
        return c < M ? static_cast<int32_t>(c) : -1;
    };
    // L2
    if (rd_u(p, 12) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    for (uint32_t k = 0; k < P; ++k)
        if ((rd_u(plane(k), 12) & ~1u) != 0u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, static_cast<int32_t>(k), chain_or_neg(k), -1);
    // L3
    uint64_t T = 0;
    for (uint32_t c = 0; c < M; ++c) T += chain_at(md, c)->node_count - 1u;
    if (E != 0u && static_cast<uint64_t>(E) != T) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u);
    for (uint32_t k = 1; k < P; ++k) {
        const uint32_t ca = rd_u(plane(k - 1), 0), fa = rd_u(plane(k - 1), 4);
        const uint32_t cb = rd_u(plane(k), 0), fb = rd_u(plane(k), 4);
        const bool less = (cb < ca) || (cb == ca && fb < fa);
        if (less) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, static_cast<int32_t>(k), chain_or_neg(k), -1);
    }
    // L4
    const bool gm = group_mode_of(md);
    if (E > 0u) {
        for (uint32_t c = 0; c < M; ++c)
            if (!chain_in_group(gm, chain_at(md, c)->compute_mode))
                return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0033u, -1, static_cast<int32_t>(c), -1);
    }
    for (uint32_t k = 0; k < P; ++k) {
        const uint8_t* r = plane(k);
        const uint32_t c = rd_u(r, 0), fd = rd_u(r, 4), dc = rd_u(r, 8);
        const int32_t ki = static_cast<int32_t>(k);
        if (c >= M) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030u, ki, -1, -1);
        if (!chain_in_group(gm, chain_at(md, c)->compute_mode))
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031u, ki, static_cast<int32_t>(c), -1);
        const uint64_t Nc = chain_at(md, c)->node_count;
        if (fd == 0u || dc == 0u || static_cast<uint64_t>(fd) + static_cast<uint64_t>(dc) - 1ULL > Nc - 1ULL)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032u, ki, static_cast<int32_t>(c), -1);
    }
    // L5
    if (P > kMaxPlanes) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    // L6
    for (uint32_t j = 0; j < E; ++j)
        for (uint32_t a = 0; a < 3; ++a)
            if (nonfinite(rd_f(p, kHdr + 12u * j + 4u * a))) {
                fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, static_cast<int32_t>(j));
                locate(md, j, err);
                return MIYURA_ERR_INVALID_DOMAIN;
            }
    for (uint32_t j = 0; j < E; ++j) {
        const float R = rd_f(p, kHdr + 12u * E + 4u * j);
        if (nonfinite(R) || signbit_set(R) || R > 1.0e6f) {
            fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, static_cast<int32_t>(j));
            locate(md, j, err);
            return MIYURA_ERR_INVALID_DOMAIN;
        }
    }
    for (uint32_t k = 0; k < P; ++k) {
        const uint8_t* r = plane(k);
        const int32_t ki = static_cast<int32_t>(k), ci = static_cast<int32_t>(rd_u(r, 0));
        const V3 n{rd_f(r, 16), rd_f(r, 20), rd_f(r, 24)};
        if (nonfinite(n.x) || nonfinite(n.y) || nonfinite(n.z) || abs_f(len2(n) - 1.0f) > 1.0e-4f)
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0042u, ki, ci, -1);
        if (nonfinite(rd_f(r, 28))) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0043u, ki, ci, -1);
    }
    return MIYURA_OK;
}

uint64_t x3_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }

// 拓扑投影 = 16 字节头 + 每条平面的 (chain, first_depth, depth_count, flags)
uint32_t x3_topo_bytes(const uint8_t* p, uint32_t bytes) { return bytes >= kHdr ? 16u + 16u * rd_u(p, 8) : 16u; }
void x3_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    if (bytes < kHdr) {
        std::memset(out, 0, 16);
        return;
    }
    const uint32_t E = rd_u(p, 4), P = rd_u(p, 8);
    std::memcpy(out, p, 16);
    for (uint32_t k = 0; k < P; ++k) std::memcpy(out + 16u + 16u * k, p + kHdr + 16u * E + kPlaneBytes * k, 16);
}

void x3_hook(Point, HookCtx& ctx) {
    const PhaseView* v = static_cast<const PhaseView*>(ctx.point_data);
    if (!(v->dt_eff > 0.0f)) return;  // Δt_eff > 0.0f
    const uint8_t* P = ctx.params;
    const uint32_t E = rd_u(P, 4), NP = rd_u(P, 8);
    if (E == 0u && NP == 0u) return;  // 中性参数
    const uint32_t c = ctx.chain;
    const Model& m = ctx.inst->model;
    const ChainParam& ch = m.chains[c];
    if (ch.in_group == 0) return;
    const uint32_t po = kHdr + 16u * E;
    // 归属本链的平面记录（按键升序排列，故为连续段）
    uint32_t pf = NP, pl = 0;
    for (uint32_t k = 0; k < NP; ++k) {
        if (rd_u(P + po + kPlaneBytes * k, 0) != c) continue;
        if (pf == NP) pf = k;
        pl = k + 1u;
    }
    if (E == 0u && pf == NP) return;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    if (chain_reset_done(S, c)) return;  // 本帧已重置

    const V3 sc = chain_scale(*v, c);
    const M4 Mroot = build_root_basis(v->parent(c), hadamard(ch.t_local, sc), ch.a_base);
    V3* pos = &S.p[ch.flat];
    bool touched[MIYURA_MAX_NODES_PER_CHAIN];
    for (uint32_t i = 0; i < ch.N; ++i) touched[i] = false;
    bool any = false;

    if (E != 0u) {
        const uint32_t base = ch.node_first;
        for (uint32_t i = 1; i < ch.N; ++i) {
            const uint32_t j = base + i - 1u;
            const V3 e{rd_f(P, kHdr + 12u * j), rd_f(P, kHdr + 12u * j + 4u), rd_f(P, kHdr + 12u * j + 8u)};
            const float R = rd_f(P, kHdr + 12u * E + 4u * j);
            const V3 ci = transform_point(Mroot, e);
            const V3 d = sub(pos[i], ci);
            const float q = len2(d);
            if (q > (R * R)) {
                const float s = R / sqrt_f32(q);
                pos[i] = add(ci, mul(s, d));
                touched[i] = true;
                any = true;
            }
        }
    }
    for (uint32_t k = pf; k < pl; ++k) {
        const uint8_t* r = P + po + kPlaneBytes * k;
        if (rd_u(r, 0) != c) continue;
        const uint32_t fd = rd_u(r, 4), dc = rd_u(r, 8);
        const bool use_r = (rd_u(r, 12) & 1u) != 0u;
        const V3 n{rd_f(r, 16), rd_f(r, 20), rd_f(r, 24)};
        const float off = rd_f(r, 28);
        for (uint32_t t = 0; t < dc; ++t) {
            const uint32_t i = fd + t;
            if (i == 0u || i >= ch.N) break;
            const V3 q = inverse_point(Mroot, pos[i]);
            float s = dot(n, q) - off;
            if (use_r) s = s - m.node(c, i).r;
            if (s < 0.0f) {
                const V3 q2{q.x - (n.x * s), q.y - (n.y * s), q.z - (n.z * s)};
                pos[i] = transform_point(Mroot, q2);
                touched[i] = true;
                any = true;
            }
        }
    }
    if (!any) return;  // 零写入
    const float sx = chain_scale_x(*v, c);
    for (uint32_t i = 1; i < ch.N; ++i)
        if (touched[i]) repair_forward_node(m, S, c, i, sx);
}

// 最差节点（最大值，同值取节点下标最小者）
struct DBest {
    bool any = false;
    float val = 0.0f;
    uint32_t node = 0;
    void put(float v, uint32_t i) {
        if (!any || v > val || (v == val && i < node)) {
            any = true;
            val = v;
            node = i;
        }
    }
    bool out(float* mx, uint32_t* nd) const {
        if (!any) return false;
        *mx = val;
        *nd = node;
        return true;
    }
};

// 族 6：以本步起始的根基矩阵求包络 max(0, sqrt(q) − R) 与背挡 max(0, −s)，二者取大（只读）
bool x3_diag(const DiagView& v, float* mx, uint32_t* nd) {
    if (v.root_basis == nullptr) return false;
    const uint8_t* P = v.params;
    const uint32_t E = rd_u(P, 4), NP = rd_u(P, 8);
    const uint32_t c = v.chain;
    const Model& m = v.inst->model;
    const ChainParam& ch = m.chains[c];
    const uint32_t po = kHdr + 16u * E;
    const M4& Mroot = *v.root_basis;
    const StateView S = make_state_view(v.inst->layout, v.state);
    DBest b;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const V3 pi = S.p[ch.flat + i];
        bool app = false;
        float val = 0.0f;
        if (E != 0u) {
            const uint32_t j = ch.node_first + i - 1u;
            const V3 e{rd_f(P, kHdr + 12u * j), rd_f(P, kHdr + 12u * j + 4u), rd_f(P, kHdr + 12u * j + 8u)};
            const float R = rd_f(P, kHdr + 12u * E + 4u * j);
            const float d = sqrt_f32(len2(sub(pi, transform_point(Mroot, e)))) - R;
            app = true;
            if (d > val) val = d;
        }
        for (uint32_t k = 0; k < NP; ++k) {
            const uint8_t* r = P + po + kPlaneBytes * k;
            if (rd_u(r, 0) != c) continue;
            const uint32_t fd = rd_u(r, 4), dc = rd_u(r, 8);
            if (i < fd || i - fd >= dc) continue;
            const V3 n{rd_f(r, 16), rd_f(r, 20), rd_f(r, 24)};
            const V3 q = inverse_point(Mroot, pi);
            float s = dot(n, q) - rd_f(r, 28);
            if ((rd_u(r, 12) & 1u) != 0u) s = s - m.node(c, i).r;
            app = true;
            if (-s > val) val = -s;
        }
        if (app) b.put(val, i);
    }
    return b.out(mx, nd);
}

const ExtDescriptor kX3 = [] {
    ExtDescriptor d{};
    d.id = 3;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_P2;
    d.whole_instance_mask = 0;
    d.table_order[PT_P2] = 3;
    d.validate_params = x3_validate;
    d.state_bytes = x3_state_bytes;
    d.topology_bytes = x3_topo_bytes;
    d.write_topology = x3_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = nullptr;
    d.hook = x3_hook;
    d.diag_family = 6;
    d.diag_residual = x3_diag;
    return d;
}();

}  // namespace

const ExtDescriptor* x3_descriptor() { return &kX3; }

}  // namespace ext
}  // namespace miyura
