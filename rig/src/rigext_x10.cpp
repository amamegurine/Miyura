// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 创建期参数块（20 字节）：{ struct_size = 20, max_targets_per_frame, global_weight_scale, max_pull_distance, reserved = 0 }。
// 三个字段都是实例级（miyura_rig_set_extension_param）：max_targets_per_frame 为拓扑，另两个为热字段。
// 启用 = max_targets_per_frame > 0（或显式启用）。把 global_weight_scale == +0 也列为中性，但本库不以它判定启用：
// 否则无法经 update_params 把权重从 0 淡入（启用集合属拓扑）。
// 每帧块由会话按宿主给的抓取目标组装（session / abi_x510.cpp）。
#include <cstring>

#include "hostin_x510.h"
#include "rigext.h"
#include "miyura/miyura.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kBytes = 20;

const ExtFieldDesc kFields[3] = {
    {"max_targets_per_frame", ExtFieldKind::Instance, 1, true, true, true, 0.0f, 4096.0f, true, {0.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, false, "X10（拓扑）：单帧最多目标数 0..4096；> 0 即启用 X10，并决定会话预分配的目标上限"},
    {"global_weight_scale", ExtFieldKind::Instance, 1, false, true, true, 0.0f, 1.0f, true, {1.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X10：全局牵引权重倍乘 [0,1]；1 = 不缩放"},
    {"max_pull_distance", ExtFieldKind::Instance, 1, false, true, true, -1.0f, 1.0e6f, true, {-1.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X10：默认单步最大牵引位移（米，权威空间）；-1 = 无上限"},
};

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
void put_f(uint8_t* p, float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    put_u32(p, u);
}

bool x10_non_neutral(const ExtBuildCtx& c) {
    float v[4];
    c.instance_field(kExtX10, 0, v);
    return v[0] > 0.0f;
}

bool x10_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    out.assign(kBytes, 0);
    float v[4];
    put_u32(&out[0], kBytes);
    c.instance_field(kExtX10, 0, v);
    put_u32(&out[4], static_cast<uint32_t>(v[0]));
    c.instance_field(kExtX10, 1, v);
    put_f(&out[8], v[0]);
    c.instance_field(kExtX10, 2, v);
    put_f(&out[12], v[0]);
    return true;
}

// 拓扑投影 = 偏移 0、4、16（12 字节）；热字段 = 偏移 8、12
bool x10_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != kBytes || src_bytes != kBytes) return false;
    if (std::memcmp(dst, src, 8) != 0 || std::memcmp(dst + 16, src + 16, 4) != 0) return false;
    if (commit) std::memcpy(dst + 8, src + 8, 8);
    return true;
}

int32_t x10_field_of_local(uint32_t l) {
    switch (l) {
        case 0x0004: return 0;
        case 0x0040: return 1;
        case 0x0041: return 2;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX10 = {10, 1, "x10", "external node grab and target pull", true, kFields, 3, false,
                         x10_non_neutral, x10_assemble, x10_hot_rewrite, nullptr, x10_field_of_local};

}  // namespace miyura_rig
