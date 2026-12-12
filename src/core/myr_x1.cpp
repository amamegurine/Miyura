// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_instance.h"
#include "core/myr_ext_registry.h"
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

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1, int32_t nd = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = nd;
    return st;
}

// 有限、符号位 0、不大于 1000.0f
inline bool domain_ok(float f) {
    const uint32_t u = rd_u(reinterpret_cast<const uint8_t*>(&f), 0);
    if ((u & 0x80000000u) != 0u) return false;
    if ((u & 0x7f800000u) == 0x7f800000u) return false;
    return f <= 1000.0f;
}

MiyuraStatus x1_validate(const MiyuraInstanceConfig* cfg, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    if (bytes < 16u) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t n[3] = {rd_u(p, 4), rd_u(p, 8), rd_u(p, 12)};
    const uint64_t want = 16ULL + 4ULL * (static_cast<uint64_t>(n[0]) + static_cast<uint64_t>(n[1]) + static_cast<uint64_t>(n[2]));
    if (static_cast<uint64_t>(rd_u(p, 0)) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    uint64_t T = 0;
    for (uint32_t c = 0; c < cfg->model->chain_count; ++c) T += chain_at(cfg->model, c)->node_count - 1u;
    for (uint32_t k = 0; k < 3; ++k)
        if (n[k] != 0u && static_cast<uint64_t>(n[k]) != T) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0002u + k);
    uint32_t off = 16;
    for (uint32_t k = 0; k < 3; ++k) {
        for (uint32_t j = 0; j < n[k]; ++j) {
            if (!domain_ok(rd_f(p, off + 4u * j))) {
                // 由 j 反推链号与节点号
                uint32_t rem = j, c = 0;
                while (true) {
                    const uint32_t cnt = chain_at(cfg->model, c)->node_count - 1u;
                    if (rem < cnt) break;
                    rem -= cnt;
                    ++c;
                }
                return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0010u + k, static_cast<int32_t>(j), static_cast<int32_t>(c),
                            static_cast<int32_t>(rem + 1u));
            }
        }
        off += 4u * n[k];
    }
    return MIYURA_OK;
}

uint64_t x1_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }
uint32_t x1_topo_bytes(const uint8_t*, uint32_t) { return 16u; }
void x1_write_topo(const uint8_t* p, uint32_t, uint8_t* out) { std::memcpy(out, p, 16); }

// K1 内按序求值；缺省数组保留初值
void x1_hook(Point, HookCtx& ctx) {
    K1View* v = static_cast<K1View*>(ctx.point_data);
    const uint8_t* p = ctx.params;
    const uint32_t nk = rd_u(p, 4), nd = rd_u(p, 8), ng = rd_u(p, 12);
    const uint32_t ok = 16u, od = 16u + 4u * nk, og = od + 4u * nd;
    const uint32_t base = ctx.inst->model.chains[ctx.chain].node_first;  // 全局非根节点序起点
    for (uint32_t i = 1; i < v->node_count; ++i) {
        const uint32_t j = base + i - 1u;
        if (ng) v->G[i] = v->G[i] * rd_f(p, og + 4u * j);
        if (nd) v->F[i] = clamp(v->F[i] * rd_f(p, od + 4u * j), 0.0f, 1.0f);
        if (nk) v->K[i] = v->K[i] * rd_f(p, ok + 4u * j);
    }
}

const ExtDescriptor kX1 = [] {
    ExtDescriptor d{};
    d.id = 1;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_K1;
    d.whole_instance_mask = 0;
    d.table_order[PT_K1] = 1;
    d.validate_params = x1_validate;
    d.state_bytes = x1_state_bytes;
    d.topology_bytes = x1_topo_bytes;
    d.write_topology = x1_write_topo;
    d.hook = x1_hook;
    return d;
}();

}  // namespace

const ExtDescriptor* x1_descriptor() { return &kX1; }

}  // namespace ext
}  // namespace miyura
