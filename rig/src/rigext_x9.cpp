// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, chain_count C, iteration_count, repulsion_stiffness }，
// 后接每链 20 字节记录 { group_mask, collide_mask, first_depth, flags（拓扑）, radius_scale（热） }。启用后 C = 模型链数 M。
// 实例级字段：iteration_count、repulsion_stiffness（miyura_rig_set_extension_param）；逐链字段写在预设 extensions.x9 下。
// 掩码只用低 24 位。
// 非中性：repulsion_stiffness != +0 且存在满足双向掩码匹配的链对 (a < b)（不含排重与管线归属，
// 这两项只会使互撞无命中，不影响输出）。
#include <cstring>

#include "rigext.h"
#include "rigmodel.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16;
constexpr uint32_t kRec = 20;

enum : uint32_t { F_ITER = 0, F_STIFF = 1, F_GROUP = 2, F_COLL = 3, F_FIRST = 4, F_SEG = 5, F_SCALE = 6 };

const ExtFieldDesc kFields[7] = {
    {"iteration_count", ExtFieldKind::Instance, 1, true, true, true, 1.0f, 8.0f, false, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X9：互撞 Gauss-Seidel 迭代轮数，整数 [1, 8]；实例级"},
    {"repulsion_stiffness", ExtFieldKind::Instance, 1, false, true, true, 0.0f, 1.0f, true, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X9：推开刚度 [+0, 1]；+0 = 关闭（中性）；实例级"},
    {"group_mask", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 16777215.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, false, "X9：本链所属分组位掩码（低 24 位，拓扑字段）；0 = 不属任何分组"},
    {"collide_mask", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 16777215.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, false, "X9：本链欲互撞的目标分组位掩码（低 24 位，拓扑字段）；0 = 不互撞"},
    {"first_depth", ExtFieldKind::ChainValue, 1, true, true, true, 1.0f, 512.0f, false, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, false, "X9：参与互撞的起始非根节点编号（>= 1，拓扑字段）"},
    {"segment_collision", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, false, "X9：1 = 启用骨段-骨段互撞（flags 位 0，拓扑字段）；两链都为 1 才生效"},
    {"radius_scale", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 100.0f, true, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, true, "X9：本链互撞有效半径倍乘 [+0, 100]；热字段"},
};

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
void put_f32(uint8_t* p, float v) {
    uint32_t b;
    std::memcpy(&b, &v, 4);
    put_u32(p, b);
}
uint32_t get_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t chain_u(const ExtBuildCtx& c, uint32_t mi, uint32_t f, uint32_t dflt) {
    if ((f == F_GROUP || f == F_COLL || f == F_SEG) && mi < c.chains.size()) {
        const uint32_t sc = c.chains[mi].src_chain;
        if (sc < c.st->chains.size() && !c.st->chains[sc].collision_enabled) return 0u;  // 屏蔽预设显式 X9
    }
    const ExtFieldValue* v = c.chain_field(mi, kExtX9, f);
    return v ? static_cast<uint32_t>(v->v[0]) : dflt;
}

bool x9_non_neutral(const ExtBuildCtx& c) {
    float k[4];
    c.instance_field(kExtX9, F_STIFF, k);
    if (k[0] == 0.0f) return false;
    const uint32_t M = static_cast<uint32_t>(c.chains.size());
    for (uint32_t a = 0; a + 1 < M; ++a)
        for (uint32_t b = a + 1; b < M; ++b) {
            const uint32_t ga = chain_u(c, a, F_GROUP, 0), ca = chain_u(c, a, F_COLL, 0);
            const uint32_t gb = chain_u(c, b, F_GROUP, 0), cb = chain_u(c, b, F_COLL, 0);
            if ((ga & cb) != 0 && (gb & ca) != 0) return true;
        }
    return false;
}

bool x9_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    const uint32_t M = static_cast<uint32_t>(c.chains.size());
    out.assign(kHeader + kRec * static_cast<size_t>(M), 0);
    float it[4], k[4];
    c.instance_field(kExtX9, F_ITER, it);
    c.instance_field(kExtX9, F_STIFF, k);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], M);
    put_u32(&out[8], static_cast<uint32_t>(it[0]));
    put_f32(&out[12], k[0]);
    for (uint32_t mi = 0; mi < M; ++mi) {
        uint8_t* r = &out[kHeader + kRec * static_cast<size_t>(mi)];
        put_u32(r + 0, chain_u(c, mi, F_GROUP, 0));
        put_u32(r + 4, chain_u(c, mi, F_COLL, 0));
        put_u32(r + 8, chain_u(c, mi, F_FIRST, 1));
        put_u32(r + 12, chain_u(c, mi, F_SEG, 0) & 1u);
        const ExtFieldValue* s = c.chain_field(mi, kExtX9, F_SCALE);
        put_f32(r + 16, s ? s->v[0] : 1.0f);
    }
    return true;
}

// 拓扑投影 = struct_size、chain_count、每链 (group_mask, collide_mask, first_depth, flags)；热 = 迭代数、刚度、radius_scale
bool x9_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, 8) != 0 || get_u32(dst) != dst_bytes) return false;
    const uint32_t C = get_u32(dst + 4);
    if (static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * C != dst_bytes) return false;
    for (uint32_t i = 0; i < C; ++i)
        if (std::memcmp(dst + kHeader + kRec * i, src + kHeader + kRec * i, 16) != 0) return false;
    if (commit) {
        std::memcpy(dst + 8, src + 8, 8);
        for (uint32_t i = 0; i < C; ++i) std::memcpy(dst + kHeader + kRec * i + 16, src + kHeader + kRec * i + 16, 4);
    }
    return true;
}

int32_t x9_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0002: return F_ITER;
        case 0x0004: return F_STIFF;
        case 0x0020: return F_SEG;
        case 0x0030: return F_GROUP;
        case 0x0031: return F_COLL;
        case 0x0032: return F_FIRST;
        case 0x0033: return F_SEG;
        case 0x0040: return F_SCALE;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX9 = {9, 1, "x9", "inter-chain light collision", true, kFields, 7, false,
                        x9_non_neutral, x9_assemble, x9_hot_rewrite, nullptr, x9_field_of_local};

}  // namespace miyura_rig
