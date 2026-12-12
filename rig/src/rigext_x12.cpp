// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "rigext.h"
#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16, kRec = 28;
enum : uint32_t { F_MODE = 0, F_STATIC, F_GROUND, F_EXT, F_RX, F_PUSH, F_AXIAL, F_AUTO, F_COUNT };

const ExtFieldDesc kFields[F_COUNT] = {
    {"mode", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 2.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, false, "X12：0 关闭；1 TERMINAL_BONE（延伸 = 终端骨长，需终端骨）；2 EXTRAPOLATE（延伸 = ext_length）"},
    {"static", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, false, "X12：1 = 代理点测本链静态碰撞体（flags 位 0）"},
    {"ground", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, false, "X12：1 = 代理点测地面并计入 HINGE_YIELD / GROUND_FINAL_CLAMP 判据（flags 位 1）"},
    {"ext_length", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 10.0f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, false, "X12：mode = 2 的延伸长度（米，未缩放），[+0, 10]"},
    {"proxy_radius", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 10.0f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, false, "X12：代理点半径（米），[+0, 10]"},
    {"max_push_ratio", ExtFieldKind::ChainValue, 1, false, true, true, 1e-6f, 1.0f, false, {0.25f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, false, "X12：单次折算到末节点的位移上限 / 末段静长，(0, 1]；默认 0.25（同 ROOT_EXIT）"},
    {"axial_feedback", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1.0f, true, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, false, "X12：沿末段方向分量的回传系数，[+0, 1]"},
    {"auto_ext_length", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 7, false, "X12：1 = mode 2 的延伸长度取蒙皮推导值（需 fit_mesh_colliders 提供蒙皮；无推导值时本链关闭）"},
};

bool configured(const ExtBuildCtx& c, uint32_t mi) {
    const ExtChainInfo& ci = c.chains[mi];
    if (!ci.preset) return false;
    if (ci.preset->ext[kExtX12.id - 1].present) return true;
    return !ci.auto_fields[kExtX12.id - 1].empty();
}

float fv(const ExtBuildCtx& c, uint32_t mi, uint32_t f) {
    const ExtFieldValue* v = c.chain_field(mi, kExtX12, f);
    return v ? v->v[0] : kFields[f].neutral[0];
}

struct Rec {
    uint32_t mode, flags;
    float ext, rx, push, axial;
};

Rec effective(const ExtBuildCtx& c, uint32_t mi) {
    Rec r{};
    r.mode = static_cast<uint32_t>(fv(c, mi, F_MODE));
    r.flags = (fv(c, mi, F_STATIC) != 0.0f ? 1u : 0u) | (fv(c, mi, F_GROUND) != 0.0f ? 2u : 0u);
    r.ext = fv(c, mi, F_EXT);
    r.rx = fv(c, mi, F_RX);
    r.push = fv(c, mi, F_PUSH);
    r.axial = fv(c, mi, F_AXIAL);
    if (r.mode == 2u && fv(c, mi, F_AUTO) != 0.0f) {
        const uint32_t sc = c.chains[mi].src_chain;
        const float he = (c.st && sc < c.st->chains.size()) ? c.st->chains[sc].hem_ext : -1.0f;
        if (he > 0.0f)
            r.ext = he;
        else
            r.mode = 0u;  // 无蒙皮推导值：中性
    }
    return r;
}

bool x12_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        if (!configured(c, mi)) continue;
        const Rec r = effective(c, mi);
        if (r.mode != 0u && r.flags != 0u) return true;
    }
    return false;
}

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
void put_f32(uint8_t* p, float f) {
    uint32_t b;
    std::memcpy(&b, &f, 4);
    put_u32(p, b);
}
uint32_t get_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

bool x12_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    std::vector<uint32_t> ch;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (configured(c, mi)) ch.push_back(mi);
    out.assign(kHeader + kRec * ch.size(), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], static_cast<uint32_t>(ch.size()));
    for (size_t k = 0; k < ch.size(); ++k) {
        const Rec r = effective(c, ch[k]);
        uint8_t* p = &out[kHeader + kRec * k];
        put_u32(p, ch[k]);
        put_u32(p + 4, r.mode);
        put_u32(p + 8, r.flags);
        put_f32(p + 12, r.ext);
        put_f32(p + 16, r.rx);
        put_f32(p + 20, r.push);
        put_f32(p + 24, r.axial);
    }
    return true;
}

// 拓扑投影：16 字节头 + 各记录 chain；热字段：各记录其余 24 字节
bool x12_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader || std::memcmp(dst, src, kHeader) != 0) return false;
    const uint32_t M = get_u32(dst + 4);
    if (get_u32(dst) != dst_bytes || static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * M != dst_bytes) return false;
    for (uint32_t k = 0; k < M; ++k)
        if (std::memcmp(dst + kHeader + kRec * k, src + kHeader + kRec * k, 4) != 0) return false;
    if (commit)
        for (uint32_t k = 0; k < M; ++k) std::memcpy(dst + kHeader + kRec * k + 4, src + kHeader + kRec * k + 4, kRec - 4);
    return true;
}

int32_t x12_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0011: return F_STATIC;
        case 0x0012:
        case 0x0014: return F_MODE;
        case 0x0040: return F_EXT;
        case 0x0041: return F_RX;
        case 0x0042: return F_PUSH;
        case 0x0043: return F_AXIAL;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX12 = {12, 1, "x12", "hem extension collision proxy", true, kFields, F_COUNT, false,
                         x12_non_neutral, x12_assemble, x12_hot_rewrite, nullptr, x12_field_of_local};

}  // namespace miyura_rig
