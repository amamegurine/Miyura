// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 阶段 B 写 L_max 并执行自根向梢轴向回弹；阶段 E 当场按当前参数重算 L_min（无旁路）。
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
constexpr uint32_t kRec = 12u;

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

MiyuraStatus x8_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    const MiyuraModelDesc* m = cfg->model;
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, nullptr, -1);
    const uint32_t ss = rdu(p, 0), E = rdu(p, 4), rsv = rdu(p, 8);
    if (static_cast<uint64_t>(ss) != 12ull + 12ull * static_cast<uint64_t>(E) || ss != bytes)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u, nullptr, -1);
    if (rsv != 0) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u, nullptr, -1);
    const uint32_t T = total_nonroot(m);
    if (E != 0 && E != T) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0003u, nullptr, -1);
    for (uint32_t j = 0; j < E; ++j) {
        const uint8_t* r = p + kHdr + kRec * j;
        const int32_t ji = static_cast<int32_t>(j);
        const float mx = rdf(r, 0);
        if (!(mx >= 1.0f && mx <= 1000.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, m, ji);
        if ((rdu(r, 4) >> 31) != 0u || !(rdf(r, 4) <= 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, m, ji);
        if ((rdu(r, 8) >> 31) != 0u || !(rdf(r, 8) <= 1.0f)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0042u, m, ji);
    }
    return MIYURA_OK;
}

uint64_t x8_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
uint32_t x8_topo_bytes(const uint8_t*, uint32_t) { return 12u; }
void x8_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    std::memset(out, 0, 12);
    if (bytes >= 12) std::memcpy(out, p, 12);
}

constexpr uint32_t kOne = 0x3F800000u;

void x8_hook(Point, HookCtx& ctx) {
    K3View* v = static_cast<K3View*>(ctx.point_data);
    const uint8_t* P = ctx.params;
    if (rdu(P, 4) == 0u) return;  // elasticity_count == 0：沿用 v1 原式
    const Model& m = ctx.inst->model;
    const uint32_t first = m.chains[ctx.chain].node_first;
    if (v->phase == K3_PHASE_E_LMIN) {
        for (uint32_t i = 1; i < v->node_count; ++i) {
            const uint8_t* r = P + kHdr + kRec * (first + i - 1u);
            if (rdu(r, 4) == kOne) continue;  // 原式 s_x·L_i
            v->L_min[i] = (v->scale_x * m.nodes[first + i - 1u].L) * rdf(r, 4);
        }
        return;
    }
    // K3_PHASE_B
    for (uint32_t i = 1; i < v->node_count; ++i) {
        const uint8_t* r = P + kHdr + kRec * (first + i - 1u);
        const uint32_t bmax = rdu(r, 0), bmin = rdu(r, 4), bk = rdu(r, 8);
        if (bmax == kOne && bmin == kOne && bk == 0u) continue;  // 步骤 1：L_max 保持原式 s_x·L_i
        const float Lrest = v->scale_x * m.nodes[first + i - 1u].L;
        const float rmax = rdf(r, 0), kk = rdf(r, 8);
        if (rmax == 1.0f) v->L_max[i] = Lrest;
        else v->L_max[i] = Lrest * rmax;
        if (kk > 0.0f) {
            const V3 pp = v->p[i - 1];
            const V3 d{v->p[i].x - pp.x, v->p[i].y - pp.y, v->p[i].z - pp.z};
            const float q = len2(d);
            if (!(q > k::EPS_GEOM)) continue;
            const float L = sqrt_f32(q);
            const float e = Lrest - L;
            if (e == 0.0f) continue;
            float Lnew = L + (e * kk);
            if (!(Lnew >= 0.0f)) Lnew = 0.0f;
            const float s = Lnew / L;
            v->p[i] = V3{pp.x + (s * d.x), pp.y + (s * d.y), pp.z + (s * d.z)};
        }
    }
}

ExtDescriptor make_x8() {
    ExtDescriptor d{};
    d.id = 8;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_K3;
    d.whole_instance_mask = 0;
    d.table_order[PT_K3] = 1;
    d.validate_params = x8_validate;
    d.state_bytes = x8_state_bytes;
    d.topology_bytes = x8_topo_bytes;
    d.write_topology = x8_write_topo;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = nullptr;
    d.hook = x8_hook;
    return d;
}

}  // namespace

const ExtDescriptor* x8_descriptor() {
    static const ExtDescriptor d = make_x8();
    return &d;
}

}  // namespace ext
}  // namespace miyura
