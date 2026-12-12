// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：12 字节头 { struct_size, elasticity_count(E), reserved } 后接 E 条 12 字节节点弹性记录
// { max_stretch_ratio, min_compress_ratio, rebound_stiffness }，按全局非根节点序。
// 约定（本库选择）：启用后 elasticity_count 一律取 T（拓扑只由模型拓扑决定，使三个量可热更新）；全中性记录与缺省行为逐位相同。
#include <cstring>

#include "rigext.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 12;
constexpr uint32_t kRec = 12;

const ExtFieldDesc kFields[3] = {
    {"max_stretch_ratio", ExtFieldKind::NodeCurve, 1, false, true, true, 1.0f, 1000.0f, false, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X8：最大伸长比例（逐节点），[1, 1000]；1 = 中性（骨长锁死）"},
    {"min_compress_ratio", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1.0f, true, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X8：最小压缩比例（逐节点），[+0, 1]；1 = 中性"},
    {"rebound_stiffness", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1.0f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X8：轴向回弹刚度（逐节点），[+0, 1]；0 = 中性（无回弹）"},
};

bool x8_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        for (uint32_t f = 0; f < 3; ++f) {
            const ExtFieldValue* v = c.chain_field(mi, kExtX8, f);
            if (v && !curve_all_equal(v->curve, kFields[f].neutral[0])) return true;
        }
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

bool x8_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const uint32_t T = c.total_nonroot;
    out.assign(kHeader + kRec * static_cast<size_t>(T), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], T);
    put_u32(&out[8], 0);
    std::vector<float> buf;
    uint32_t j0 = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const uint32_t N = c.chains[mi].node_count;
        for (uint32_t f = 0; f < 3; ++f) {
            buf.assign(N, 0.0f);
            if (!c.sample_node_field(mi, kExtX8, f, buf.data(), err)) {
                err.chain_index = static_cast<int32_t>(c.chains[mi].src_chain);
                return false;
            }
            for (uint32_t i = 1; i < N; ++i) {
                uint32_t b;
                std::memcpy(&b, &buf[i], 4);
                put_u32(&out[kHeader + kRec * static_cast<size_t>(j0 + i - 1) + 4u * f], b);
            }
        }
        j0 += N - 1;
    }
    return true;
}

bool x8_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0) return false;
    if (get_u32(dst) != dst_bytes) return false;
    if (commit) std::memcpy(dst + kHeader, src + kHeader, dst_bytes - kHeader);
    return true;
}

int32_t x8_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0040: return 0;
        case 0x0041: return 1;
        case 0x0042: return 2;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX8 = {8, 1, "x8", "axial elasticity", true, kFields, 3, false,
                        x8_non_neutral, x8_assemble, x8_hot_rewrite, nullptr, x8_field_of_local};

}  // namespace miyura_rig
