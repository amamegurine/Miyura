// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 确定性 Gauss–Seidel：外层迭代 → 连接下标升序 → 配对序号升序，就地更新；随后仅触及节点骨长修复。
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;
constexpr uint32_t kRec = 32u;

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

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = -1;
    return st;
}

// L6：非有限、符号位为 1 或超过上界者拒收（含 -0.0f）
inline bool nonneg_le(uint32_t bits, float f, float hi) {
    if ((bits & 0x80000000u) != 0u) return false;
    if ((bits & 0x7f800000u) == 0x7f800000u) return false;
    return f <= hi;
}

// ⑨(h1) 全序：L1 → L2 → L3 → L4 → L5 → L6（遇首个违反即返回）
MiyuraStatus x2_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    // L1
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t ss = rd_u(p, 0), iters = rd_u(p, 4), L = rd_u(p, 8), P = rd_u(p, 12);
    const uint64_t want = 16ULL + 32ULL * static_cast<uint64_t>(L) + 4ULL * static_cast<uint64_t>(P);
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    // L2
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t* r = p + kHdr + kRec * l;
        if (rd_u(r, 24) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, static_cast<int32_t>(l));
        if (rd_u(r, 28) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, static_cast<int32_t>(l));
    }
    // L3
    {
        uint64_t sum = 0;
        for (uint32_t l = 0; l < L; ++l) sum += static_cast<uint64_t>(rd_u(p + kHdr + kRec * l, 12));
        if (sum != static_cast<uint64_t>(P)) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u);
    }
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t* r = p + kHdr + kRec * l;
        const int32_t li = static_cast<int32_t>(l);
        const uint32_t a = rd_u(r, 0), b = rd_u(r, 4), fd = rd_u(r, 8), pc = rd_u(r, 12);
        if (pc == 0u) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0022u, li);
        if (fd == 0u) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0023u, li);
        if (a > b) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0024u, li);
        if (l >= 1u) {
            const uint8_t* q = p + kHdr + kRec * (l - 1u);
            const uint32_t pa = rd_u(q, 0), pb = rd_u(q, 4), pf = rd_u(q, 8), pp = rd_u(q, 12);
            const bool asc = (a > pa) || (a == pa && (b > pb || (b == pb && fd > pf)));
            if (!asc) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0025u, li);
            if (a == pa && b == pb &&
                static_cast<uint64_t>(fd) <= static_cast<uint64_t>(pf) + static_cast<uint64_t>(pp) - 1ULL)
                return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0026u, li);
        }
    }
    // L4
    if (L != 0u) {
        const MiyuraModelDesc* m = cfg->model;
        const uint32_t M = m->chain_count;
        const bool gm = group_mode_of(m);
        for (uint32_t l = 0; l < L; ++l) {
            const uint8_t* r = p + kHdr + kRec * l;
            const int32_t li = static_cast<int32_t>(l);
            const uint32_t a = rd_u(r, 0), b = rd_u(r, 4), fd = rd_u(r, 8), pc = rd_u(r, 12);
            if (a >= M) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030u, li, -1);
            if (b >= M) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031u, li, -1);
            if (a == b) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0032u, li, static_cast<int32_t>(a));
            const MiyuraChainDesc* ca = chain_at(m, a);
            const MiyuraChainDesc* cb = chain_at(m, b);
            if (!chain_in_group(gm, ca->compute_mode))
                return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0033u, li, static_cast<int32_t>(a));
            if (!chain_in_group(gm, cb->compute_mode))
                return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0034u, li, static_cast<int32_t>(b));
            const uint64_t end = static_cast<uint64_t>(fd) + static_cast<uint64_t>(pc) - 1ULL;
            const uint64_t la = static_cast<uint64_t>(ca->node_count) - 1ULL;
            const uint64_t lb = static_cast<uint64_t>(cb->node_count) - 1ULL;
            if (end > (la < lb ? la : lb))
                return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0035u, li, static_cast<int32_t>(end > la ? a : b));
        }
    }
    // L5
    if (L > 4096u) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    if (P > 1048576u) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0005u);
    // L6
    if (iters < 1u || iters > 16u) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0002u);
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t* r = p + kHdr + kRec * l;
        const int32_t li = static_cast<int32_t>(l);
        if (!nonneg_le(rd_u(r, 16), rd_f(r, 16), 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, li);
        const uint32_t rb = rd_u(r, 20);
        const float rho = rd_f(r, 20);
        if (!((rb & 0x7f800000u) != 0x7f800000u && rho >= 1.0f && rho <= 1000.0f))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, li);
    }
    const uint32_t rest0 = kHdr + kRec * L;
    for (uint32_t j = 0; j < P; ++j)
        if (!nonneg_le(rd_u(p, rest0 + 4u * j), rd_f(p, rest0 + 4u * j), 1.0e6f))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0050u, static_cast<int32_t>(j));
    return MIYURA_OK;
}

uint64_t x2_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }

// 12 + 24·L 字节扩展拓扑投影
uint32_t x2_topo_bytes(const uint8_t* p, uint32_t bytes) {
    uint32_t L = 0;
    if (bytes >= kHdr) L = rd_u(p, 8);
    return 12u + 24u * L;
}
void x2_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    if (bytes < kHdr) {
        std::memset(out, 0, 12);
        return;
    }
    const uint32_t L = rd_u(p, 8);
    std::memcpy(out, p, 4);        // struct_size
    std::memcpy(out + 4, p + 8, 4);  // link_count
    std::memcpy(out + 8, p + 12, 4); // total_pair_count
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t* r = p + kHdr + kRec * l;
        uint8_t* o = out + 12u + 24u * l;
        std::memcpy(o, r, 4);        // chain_a
        std::memcpy(o + 4, r + 4, 4);   // chain_b
        std::memcpy(o + 8, r + 8, 4);   // first_depth
        std::memcpy(o + 12, r + 12, 4); // pair_count
        std::memcpy(o + 16, r + 24, 4); // kind
        std::memcpy(o + 20, r + 28, 4); // reserved
    }
}

// 单对投影；返回是否实际生效
inline bool project_pair(V3& P, V3& Q, float d0, float stiff, float rho) {
    const V3 d{Q.x - P.x, Q.y - P.y, Q.z - P.z};
    const float q = len2(d);
    if (!(q > k::EPS_GEOM)) return false;
    const float L = sqrt_f32(q);
    const float e = L - d0;
    if (!(e > 0.0f)) return false;
    const float c_cap = rho * d0;
    float w = e * stiff;
    if ((L - w) > c_cap) w = L - c_cap;
    if (!(w > 0.0f)) return false;
    const float h = w * 0.5f;
    const float tau = h / L;
    const V3 c{tau * d.x, tau * d.y, tau * d.z};
    P = V3{P.x + c.x, P.y + c.y, P.z + c.z};
    Q = V3{Q.x - c.x, Q.y - c.y, Q.z - c.z};
    return true;
}

void x2_hook(Point, HookCtx& ctx) {
    const PhaseView* v = static_cast<const PhaseView*>(ctx.point_data);
    const uint8_t* P = ctx.params;
    const uint32_t L = rd_u(P, 8);
    if (L == 0u) return;
    if (!(v->dt_eff > 0.0f)) return;
    const uint32_t iters = rd_u(P, 4);
    const Model& m = ctx.inst->model;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const uint32_t rest0 = kHdr + kRec * L;

    TouchedBits touched;
    touched.clear_all(m.total_nodes);
    bool any = false;
    for (uint32_t t = 0; t < iters; ++t) {
        uint32_t o = 0;  // rest_distance 中本连接的起始下标
        for (uint32_t l = 0; l < L; ++l) {
            const uint8_t* r = P + kHdr + kRec * l;
            const uint32_t a = rd_u(r, 0), b = rd_u(r, 4), fd = rd_u(r, 8), pc = rd_u(r, 12);
            const uint32_t o_l = o;
            o += pc;
            // 常规步进中链 a 或链 b 本帧已重置则整条跳过；预热轮不应用
            if (!ctx.warmup_round && (chain_reset_done(S, a) || chain_reset_done(S, b))) continue;
            const float stiff = rd_f(r, 16), rho = rd_f(r, 20);
            const uint32_t fa = m.chains[a].flat, fb = m.chains[b].flat;
            for (uint32_t mm = 0; mm < pc; ++mm) {
                const uint32_t i = fd + mm;
                const float d0 = rd_f(P, rest0 + 4u * (o_l + mm));
                if (project_pair(S.p[fa + i], S.p[fb + i], d0, stiff, rho)) {
                    touched.set(fa + i);
                    touched.set(fb + i);
                    any = true;
                }
            }
        }
    }
    if (!any) return;  // 无作用帧不改写任何字节
    for (uint32_t c = 0; c < m.M; ++c) {
        if (!touched.any_in_chain(m.chains[c])) continue;
        repair_touched_chain(m, S, c, chain_scale_x(*v, c), touched);
    }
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

// 族 7：每条涉及本链的连接对 max(0, L − ρ·d0)（的 L、ρ、d0）；连接两端的链各记一次（只读）
bool x2_diag(const DiagView& v, float* mx, uint32_t* nd) {
    const uint8_t* P = v.params;
    const uint32_t L = rd_u(P, 8);
    if (L == 0u) return false;
    const Model& m = v.inst->model;
    const StateView S = make_state_view(v.inst->layout, v.state);
    const uint32_t rest0 = kHdr + kRec * L;
    const uint32_t c = v.chain;
    DBest b;
    uint32_t o = 0;
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t* r = P + kHdr + kRec * l;
        const uint32_t a = rd_u(r, 0), bb = rd_u(r, 4), fd = rd_u(r, 8), pc = rd_u(r, 12);
        const uint32_t o_l = o;
        o += pc;
        if (a != c && bb != c) continue;
        const float rho = rd_f(r, 20);
        const uint32_t fa = m.chains[a].flat, fb = m.chains[bb].flat;
        for (uint32_t mm = 0; mm < pc; ++mm) {
            const uint32_t i = fd + mm;
            const float d0 = rd_f(P, rest0 + 4u * (o_l + mm));
            const float Ld = sqrt_f32(len2(sub(S.p[fb + i], S.p[fa + i])));
            const float e = Ld - (rho * d0);
            b.put(e > 0.0f ? e : 0.0f, i);
        }
    }
    return b.out(mx, nd);
}

const ExtDescriptor kX2 = [] {
    ExtDescriptor d{};
    d.id = 2;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_P2;
    d.whole_instance_mask = 1u << PT_P2;
    d.table_order[PT_P2] = 2;
    d.validate_params = x2_validate;
    d.state_bytes = x2_state_bytes;
    d.topology_bytes = x2_topo_bytes;
    d.write_topology = x2_write_topo;
    d.hook = x2_hook;
    d.diag_family = 7;
    d.diag_residual = x2_diag;
    return d;
}();

}  // namespace

const ExtDescriptor* x2_descriptor() { return &kX2; }

}  // namespace ext
}  // namespace miyura
