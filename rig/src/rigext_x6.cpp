// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, chain_count(M), attenuation_count(A), reserved }，
// 后接 M 条链记录（direction[3]、magnitude_scale，各 16 字节）与 A 条节点衰减记录（rest_center[3]、radius、min_factor，各 20 字节）。
// 约定（本库选择，规格允许 A 取 0 或 T）：启用后 attenuation_count 一律取 T（拓扑字段只由模型拓扑决定），
// 使 radius / rest_center / min_factor 可经 update_params 热更新；radius = -1.0f 的节点即禁用静止保型（对全 -1 的链早退）。
// 预设字段：direction（逐链向量）、magnitude_scale（逐链标量）、radius / min_factor / rest_center_x|y|z（逐节点曲线）。
// 未给 rest_center 的分量时取静止姿态下节点在链根局部空间的位置；未给 min_factor 取 1.0（无衰减）。
#include <cmath>
#include <cstring>

#include "math/myr_vecmath.h"
#include "rigext.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16;
enum : uint32_t { F_DIR = 0, F_MAG, F_RCX, F_RCY, F_RCZ, F_RADIUS, F_MINF };

const ExtFieldDesc kFields[7] = {
    {"direction", ExtFieldKind::ChainValue, 3, false, true, true, -1.0f, 1.0f, false, {0.0f, -1.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true,
     "X6：世界空间单位重力方向（逐链，三分量；模长平方须在 1 +- 1e-4 内，不做隐式归一化）；中性 (+0, -1, +0)"},
    {"magnitude_scale", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1000.0f, true, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X6：重力幅值倍数（逐链），[+0, 1000]；1 = 中性"},
    {"rest_center_x", ExtFieldKind::NodeCurve, 1, false, false, false, 0.0f, 0.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, false, "X6：静止参考点 x 分量（米，链根局部空间，逐节点）；未给时取静止姿态下的节点位置"},
    {"rest_center_y", ExtFieldKind::NodeCurve, 1, false, false, false, 0.0f, 0.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, false, "X6：静止参考点 y 分量（米，链根局部空间，逐节点）；未给时取静止姿态下的节点位置"},
    {"rest_center_z", ExtFieldKind::NodeCurve, 1, false, false, false, 0.0f, 0.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, false, "X6：静止参考点 z 分量（米，链根局部空间，逐节点）；未给时取静止姿态下的节点位置"},
    {"radius", ExtFieldKind::NodeCurve, 1, false, false, true, 0.0f, 1.0e6f, true, {-1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, true, "X6：静止保型衰减半径（米，逐节点）；-1 = 禁用（中性）；启用时 [1e-6, 1e6]，下界由核心校验"},
    {"min_factor", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1.0f, true, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, true, "X6：节点恰在静止参考点时的最小重力比例（逐节点），[+0, 1]；未给取 1（无衰减）"},
};

uint32_t bits_of(float f) {
    uint32_t b;
    std::memcpy(&b, &f, 4);
    return b;
}

bool x6_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        if (const ExtFieldValue* v = c.chain_field(mi, kExtX6, F_DIR))
            if (bits_of(v->v[0]) != 0x00000000u || bits_of(v->v[1]) != 0xBF800000u || bits_of(v->v[2]) != 0x00000000u) return true;
        if (const ExtFieldValue* v = c.chain_field(mi, kExtX6, F_MAG))
            if (bits_of(v->v[0]) != 0x3F800000u) return true;
        if (const ExtFieldValue* v = c.chain_field(mi, kExtX6, F_RADIUS))
            if (!curve_all_equal(v->curve, -1.0f)) return true;
    }
    return false;
}

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}
void put_f32(uint8_t* p, float f) { put_u32(p, bits_of(f)); }

uint32_t get_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

bool x6_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const uint32_t M = static_cast<uint32_t>(c.chains.size());
    const uint32_t T = c.total_nonroot;
    const size_t ab = kHeader + 16u * static_cast<size_t>(M);
    out.assign(ab + 20u * static_cast<size_t>(T), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], M);
    put_u32(&out[8], T);
    put_u32(&out[12], 0);
    for (uint32_t mi = 0; mi < M; ++mi) {
        float d[3] = {kFields[F_DIR].neutral[0], kFields[F_DIR].neutral[1], kFields[F_DIR].neutral[2]};
        if (const ExtFieldValue* v = c.chain_field(mi, kExtX6, F_DIR))
            for (int k = 0; k < 3; ++k) d[k] = v->v[k];
        float m = kFields[F_MAG].neutral[0];
        if (const ExtFieldValue* v = c.chain_field(mi, kExtX6, F_MAG)) m = v->v[0];
        uint8_t* r = &out[kHeader + 16u * static_cast<size_t>(mi)];
        for (int k = 0; k < 3; ++k) put_f32(r + 4 * k, d[k]);
        put_f32(r + 12, m);
    }
    std::vector<float> rc[3], radius, minf;
    uint32_t j = 0;
    for (uint32_t mi = 0; mi < M; ++mi) {
        const ExtChainInfo& ci = c.chains[mi];
        const uint32_t N = ci.node_count;
        radius.assign(N, -1.0f);
        minf.assign(N, 1.0f);
        if (!c.sample_node_field(mi, kExtX6, F_RADIUS, radius.data(), err) ||
            !c.sample_node_field(mi, kExtX6, F_MINF, minf.data(), err)) {
            err.chain_index = static_cast<int32_t>(ci.src_chain);
            return false;
        }
        // rest_center：给出的分量按曲线采样，其余取静止姿态下节点在链根局部空间的位置（链根基矩阵的逆）
        bool given[3];
        bool any_missing = false;
        for (uint32_t k = 0; k < 3; ++k) {
            rc[k].assign(N, 0.0f);
            given[k] = c.chain_field(mi, kExtX6, F_RCX + k) != nullptr;
            if (given[k]) {
                if (!c.sample_node_field(mi, kExtX6, F_RCX + k, rc[k].data(), err)) {
                    err.chain_index = static_cast<int32_t>(ci.src_chain);
                    return false;
                }
            } else {
                any_missing = true;
            }
        }
        if (any_missing && ci.rest && ci.rest_pos.size() == N) {
            miyura::M4 mp;
            std::memcpy(mp.m, ci.parent_rest.m, sizeof mp.m);
            const miyura::M4 root = miyura::build_root_basis(
                mp, miyura::V3{ci.rest->t_local[0], ci.rest->t_local[1], ci.rest->t_local[2]},
                miyura::V3{ci.rest->base_rot[0], ci.rest->base_rot[1], ci.rest->base_rot[2]});
            Mat rm;
            std::memcpy(rm.m, root.m, sizeof rm.m);
            for (uint32_t i = 1; i < N; ++i) {
                const Vec3f e = inv_point(rm, ci.rest_pos[i]);
                for (uint32_t k = 0; k < 3; ++k)
                    if (!given[k]) rc[k][i] = e[k];
            }
        }
        for (uint32_t i = 1; i < N; ++i, ++j) {
            uint8_t* r = &out[ab + 20u * static_cast<size_t>(j)];
            put_f32(r, rc[0][i]);
            put_f32(r + 4, rc[1][i]);
            put_f32(r + 8, rc[2][i]);
            put_f32(r + 12, radius[i]);
            put_f32(r + 16, minf[i]);
        }
    }
    return true;
}

// 拓扑投影 = 16 字节头；热字段 = 其后的链记录与节点衰减记录
bool x6_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0) return false;
    if (get_u32(dst) != dst_bytes) return false;
    if (commit) std::memcpy(dst + kHeader, src + kHeader, dst_bytes - kHeader);
    return true;
}

int32_t x6_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0040: return F_DIR;
        case 0x0041: return F_MAG;
        case 0x0042: return F_RCX;
        case 0x0043: return F_RADIUS;
        case 0x0044: return F_MINF;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX6 = {6, 1, "x6", "generalized gravity and rest-shape hold", true, kFields, 7, false,
                        x6_non_neutral, x6_assemble, x6_hot_rewrite, nullptr, x6_field_of_local};

}  // namespace miyura_rig
