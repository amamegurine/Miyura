// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size = 16 + 8M, chain_count M, reserved0 = 0, reserved1 = 0 }
// 后接 M 条 8 字节记录 { chain（拓扑，严格升序）, flags（热；位 0 SKIP_C4_SEGMENTS）}。
// 预设字段（逐链）：enabled（0 / 1，拓扑：决定链是否列入记录；0 与 1 互切须重建会话）、skip_c4_segments（0 / 1，热）。
// 列入的链须属于分阶段群组管线（0x0014，核心以推导判定；本库链恒为 compute_mode = AUTO，
// 有静态碰撞体且 collision_mode != 0 的链通常落在群组管线）；不满足时核心拒收，错误定位到 enabled。
// 实际生效还要求链标志 POST_P3_STATIC（C4，自动 X9 注入）。
#include <cstring>

#include "rigext.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16, kRec = 8;
enum : uint32_t { F_EN = 0, F_SKIP };

const ExtFieldDesc kFields[2] = {
    {"enabled", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, false,
     "X11：1 = 本链的 C4 点投影交给 X11 联合求解（需群组管线与 POST_P3_STATIC）；0 与 1 互切须重建会话"},
    {"skip_c4_segments", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, false, "X11：1 = 列入链跳过 C4 的自身静态骨段投影（SKIP_C4_SEGMENTS）"},
};

bool listed(const ExtBuildCtx& c, uint32_t mi) {
    const ExtFieldValue* v = c.chain_field(mi, kExtX11, F_EN);
    return v && v->v[0] != 0.0f;
}

bool x11_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (listed(c, mi)) return true;
    return false;
}

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
uint32_t get_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

bool x11_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    std::vector<uint32_t> ch;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (listed(c, mi)) ch.push_back(mi);
    out.assign(kHeader + kRec * ch.size(), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], static_cast<uint32_t>(ch.size()));
    for (size_t k = 0; k < ch.size(); ++k) {
        const ExtFieldValue* s = c.chain_field(ch[k], kExtX11, F_SKIP);
        put_u32(&out[kHeader + kRec * k], ch[k]);
        put_u32(&out[kHeader + kRec * k + 4], s && s->v[0] != 0.0f ? 1u : 0u);
    }
    return true;
}

// 拓扑投影：16 字节头 + 各记录 chain；热字段：各记录 flags
bool x11_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader || std::memcmp(dst, src, kHeader) != 0) return false;
    const uint32_t M = get_u32(dst + 4);
    if (get_u32(dst) != dst_bytes || static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * M != dst_bytes) return false;
    for (uint32_t k = 0; k < M; ++k)
        if (std::memcmp(dst + kHeader + kRec * k, src + kHeader + kRec * k, 4) != 0) return false;
    if (commit)
        for (uint32_t k = 0; k < M; ++k) std::memcpy(dst + kHeader + kRec * k + 4, src + kHeader + kRec * k + 4, 4);
    return true;
}

int32_t x11_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0011: return F_SKIP;
        case 0x0012:
        case 0x0013:
        case 0x0014: return F_EN;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX11 = {11, 1, "x11", "joint projection (C4 joint solve)", true, kFields, 2, false,
                         x11_non_neutral, x11_assemble, x11_hot_rewrite, nullptr, x11_field_of_local};

}  // namespace miyura_rig
