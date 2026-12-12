// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 每帧数据块经通道传入（HookCtx::frame_block）；⑨(i2) 由 x10_validate_frame 校验。
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kParamBytes = 20u;
constexpr uint32_t kFrameHdr = 12u;
constexpr uint32_t kRecBytes = 32u;
constexpr uint32_t kMaxTargets = 4096u;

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

// ⑨(h) 参数块校验（全部块级，元素/链/节点定位均为 -1）
MiyuraStatus x10_validate(const MiyuraInstanceConfig*, ValidateCtx*, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    if (bytes != kParamBytes || rd_u(p, 0) != kParamBytes) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    if (rd_u(p, 16) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    if (rd_u(p, 4) > kMaxTargets) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    const float gws = rd_f(p, 8);
    if (nonfinite(gws) || signbit_set(gws) || gws > 1.0f) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u);
    const float mpd = rd_f(p, 12);
    if (bits(mpd) != 0xBF800000u && (nonfinite(mpd) || signbit_set(mpd) || mpd > 1.0e6f))
        return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u);
    return MIYURA_OK;
}

uint64_t x10_state_bytes(const MiyuraInstanceConfig*, const uint8_t*, uint32_t) { return 0u; }

// 拓扑投影 = struct_size(0)、max_targets_per_frame(4)、reserved(16)，固定 12 字节
uint32_t x10_topo_bytes(const uint8_t*, uint32_t) { return 12u; }
void x10_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    std::memset(out, 0, 12);
    if (bytes >= kParamBytes) {
        std::memcpy(out, p, 8);
        std::memcpy(out + 8, p + 16, 4);
    }
}

// ⑨(i2) 每帧块校验（全序 L1 → L2 → L3 → L4 → L5 → L6，同层按记录下标与记录内偏移升序）
MiyuraStatus x10_validate_frame(const MiyuraInstance* inst, const uint8_t* params, uint32_t, const uint8_t* d,
                                uint32_t bytes, ExtErr* err) {
    const Model& m = inst->model;
    const uint32_t M = m.M;
    if (bytes < kFrameHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0101u);
    const uint32_t ss = rd_u(d, 0), K = rd_u(d, 4);
    if (static_cast<uint64_t>(ss) != 12ull + 32ull * static_cast<uint64_t>(K) || static_cast<uint64_t>(bytes) != static_cast<uint64_t>(ss))
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0101u);
    if (rd_u(d, 8) != 0u) return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0120u);
    auto rec = [&](uint32_t k) { return d + kFrameHdr + kRecBytes * k; };
    // L4 之前的记录级定位（L2 0x0121、L3 0x0122）
    auto pre_fail = [&](MiyuraStatus st, uint32_t code, uint32_t k) {
        const uint8_t* r = rec(k);
        const uint32_t c = rd_u(r, 0), n = rd_u(r, 4);
        int32_t ci = -1, ni = -1;
        if (c < M) {
            ci = static_cast<int32_t>(c);
            if (n >= 1u && n < m.chains[c].N) ni = static_cast<int32_t>(n);
        }
        return fail(err, st, code, static_cast<int32_t>(k), ci, ni);
    };
    for (uint32_t k = 0; k < K; ++k)
        if ((rd_u(rec(k), 28) & ~1u) != 0u) return pre_fail(MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0121u, k);
    for (uint32_t k = 1; k < K; ++k) {
        const uint8_t* a = rec(k - 1);
        const uint8_t* b = rec(k);
        const uint32_t ca = rd_u(a, 0), cb = rd_u(b, 0), na = rd_u(a, 4), nb = rd_u(b, 4);
        const bool strictly_greater = (cb > ca) || (cb == ca && nb > na);
        if (!strictly_greater) return pre_fail(MIYURA_ERR_INVALID_ARGUMENT, 0x0122u, k);
    }
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const uint32_t c = rd_u(r, 0), n = rd_u(r, 4);
        const int32_t ki = static_cast<int32_t>(k);
        if (c >= M) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0130u, ki, -1, -1);
        if (m.chains[c].in_group == 0)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0131u, ki, static_cast<int32_t>(c), -1);
        if (n == 0u || n >= m.chains[c].N)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0132u, ki, static_cast<int32_t>(c), -1);
    }
    if (K > rd_u(params, 4)) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0104u);
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k), ci = static_cast<int32_t>(rd_u(r, 0)), ni = static_cast<int32_t>(rd_u(r, 4));
        for (uint32_t o = 8; o <= 16; o += 4)
            if (nonfinite(rd_f(r, o))) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0140u, ki, ci, ni);
        const float w = rd_f(r, 20);
        if (nonfinite(w) || signbit_set(w) || w > 1.0f) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0141u, ki, ci, ni);
        const float mp = rd_f(r, 24);
        if (bits(mp) != 0xBF800000u && (nonfinite(mp) || signbit_set(mp) || mp > 1.0e6f))
            return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0142u, ki, ci, ni);
    }
    return MIYURA_OK;
}

void x10_hook(Point, HookCtx& ctx) {
    const MiyuraExtensionFrameBlock* blk = ctx.frame_block;
    if (blk == nullptr) return;  // 无块（含预热轮抑制）
    const uint8_t* d = static_cast<const uint8_t*>(blk->data);
    const uint32_t K = rd_u(d, 4);
    if (K == 0u) return;
    const uint8_t* P = ctx.params;
    if (bits(rd_f(P, 8)) == 0x00000000u) return;  // global_weight_scale == +0.0f
    const PhaseView* v = static_cast<const PhaseView*>(ctx.point_data);
    if (!(v->dt_eff > 0.0f)) return;
    const uint32_t c = ctx.chain;
    const Model& m = ctx.inst->model;
    const ChainParam& ch = m.chains[c];
    if (ch.in_group == 0) return;
    // 本链无记录则跳过（仅整数扫描，无浮点）
    uint32_t first = K, last = 0;
    for (uint32_t k = 0; k < K; ++k) {
        if (rd_u(d + kFrameHdr + kRecBytes * k, 0) != c) continue;
        if (first == K) first = k;
        last = k + 1u;
    }
    if (first == K) return;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    if (chain_reset_done(S, c)) return;

    const float gws = rd_f(P, 8);
    const float p_cap = rd_f(P, 12);
    bool touched[MIYURA_MAX_NODES_PER_CHAIN];
    bool suppress[MIYURA_MAX_NODES_PER_CHAIN];
    for (uint32_t i = 0; i < ch.N; ++i) {
        touched[i] = false;
        suppress[i] = false;
    }
    bool any = false;
    for (uint32_t k = first; k < last; ++k) {
        const uint8_t* r = d + kFrameHdr + kRecBytes * k;
        if (rd_u(r, 0) != c) continue;
        const uint32_t i = rd_u(r, 4);
        if (i == 0u || i >= ch.N) continue;
        const float weight = rd_f(r, 20);
        const float w_eff = weight * gws;
        if (!(w_eff > 0.0f)) continue;
        const float rec_cap = rd_f(r, 24);
        bool has_cap = false;
        float R_cap = 0.0f;
        if (rec_cap >= 0.0f) {
            has_cap = true;
            R_cap = rec_cap;
        } else if (p_cap >= 0.0f) {
            has_cap = true;
            R_cap = p_cap;
        }
        if (has_cap && R_cap == 0.0f) continue;
        V3& pi = S.p[ch.flat + i];
        const float dx = rd_f(r, 8) - pi.x;
        const float dy = rd_f(r, 12) - pi.y;
        const float dz = rd_f(r, 16) - pi.z;
        V3 dp{w_eff * dx, w_eff * dy, w_eff * dz};
        if (has_cap) dp = limit(dp, V3{0.0f, 0.0f, 0.0f}, R_cap);
        pi = V3{pi.x + dp.x, pi.y + dp.y, pi.z + dp.z};
        touched[i] = true;
        suppress[i] = (rd_u(r, 28) & 1u) != 0u;
        any = true;
    }
    if (!any) return;  // 零写入
    const float sx = chain_scale_x(*v, c);
    for (uint32_t i = 1; i < ch.N; ++i) {
        if (!touched[i]) continue;
        repair_forward_node(m, S, c, i, sx);
        if (suppress[i]) S.p_prev[ch.flat + i] = S.p[ch.flat + i];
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

// 族 8：本内部步实际生效（w_eff > 0 且未被早退）的每条目标记录 sqrt(len2(T − p_i))（只读）
bool x10_diag(const DiagView& v, float* mx, uint32_t* nd) {
    const MiyuraExtensionFrameBlock* blk = v.frame_block;
    if (blk == nullptr) return false;
    const uint8_t* d = static_cast<const uint8_t*>(blk->data);
    const uint32_t K = rd_u(d, 4);
    if (K == 0u) return false;
    const float gws = rd_f(v.params, 8);
    if (bits(gws) == 0x00000000u || !(v.dt_eff > 0.0f) || v.reset_done) return false;
    const uint32_t c = v.chain;
    const ChainParam& ch = v.inst->model.chains[c];
    if (ch.in_group == 0) return false;
    const StateView S = make_state_view(v.inst->layout, v.state);
    DBest b;
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = d + kFrameHdr + kRecBytes * k;
        if (rd_u(r, 0) != c) continue;
        const uint32_t i = rd_u(r, 4);
        if (i == 0u || i >= ch.N) continue;
        if (!((rd_f(r, 20) * gws) > 0.0f)) continue;
        const V3 T{rd_f(r, 8), rd_f(r, 12), rd_f(r, 16)};
        b.put(sqrt_f32(len2(sub(T, S.p[ch.flat + i]))), i);
    }
    return b.out(mx, nd);
}

const ExtDescriptor kX10 = [] {
    ExtDescriptor d{};
    d.id = 10;
    d.version = 1;
    d.intro_minor = 1;
    d.profile_mask = 1u;
    d.state_class = StateClass::N;
    d.point_mask = 1u << PT_P2;
    d.whole_instance_mask = 0;
    d.table_order[PT_P2] = 1;
    d.validate_params = x10_validate;
    d.state_bytes = x10_state_bytes;
    d.topology_bytes = x10_topo_bytes;
    d.write_topology = x10_write_topo;
    d.validate_frame = x10_validate_frame;
    d.init_state = nullptr;
    d.check_loaded_state = nullptr;
    d.hook = x10_hook;
    d.diag_family = 8;
    d.diag_residual = x10_diag;
    return d;
}();

}  // namespace

const ExtDescriptor* x10_descriptor() { return &kX10; }

}  // namespace ext
}  // namespace miyura
