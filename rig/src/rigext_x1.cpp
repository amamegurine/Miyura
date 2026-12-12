// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, n_k, n_d, n_g } 后接三个 float 数组（全局非根节点序，长 T）。
// 约定（本库选择，规格允许）：启用后三个数组一律以完整长度 T 提供（计数不取 0）。原因：计数是拓扑字段，
// 取 0 与取 T 互相切换需要重建会话；全长数组使“全 1.0”可以在不重建会话的情况下经 update_params 热更新为任意倍数。
// 全 1.0 与缺省行为逐位相同。
#include <cmath>
#include <cstring>

#include "math/myr_sfmath.h"
#include "rigext.h"
#include "rigmodel.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16;

const ExtFieldDesc kFields[3] = {
    {"stiffness_scale", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1000.0f, true, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X1：逐节点刚度倍乘，[+0, 1000]；1 = 中性；链静态 stiffness 为 0 时无作用"},
    {"damping_scale", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1000.0f, true, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X1：逐节点阻尼倍乘，[+0, 1000]；1 = 中性；作用于 (1 - air_resistance) 并钳到 [0,1]"},
    {"gravity_scale", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1000.0f, true, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X1：逐节点重力倍乘，[+0, 1000]；1 = 中性；链静态 gravity 为 0 时无作用"},
};

float smoothstep_f32(float e0, float e1, float x) {
    if (x <= e0) return 0.0f;
    if (x >= e1) return 1.0f;
    const float t = (x - e0) / (e1 - e0);
    return (t * t) * (3.0f - (2.0f * t));
}

// 确定性逐节点刚度曲线：k_i = k_root*(1-u)^5 + k_mid + k_curl*smoothstep(curl_lo, curl_hi, theta_i^0)
// 整数 5 次方（零 sqrt_f32 / 超越函数）；k_curl 仅作用于末梢 i >= (N > 7 ? N - 6 : 1) 且折角 [0.26, 0.79] rad；
// 倍乘相对 k_mid（k_mid == 0 时相对链静态 stiffness），使默认 chain.stiffness == k_mid 时 K_i 精确等于 k_i。
bool use_stiffness_profile(const ExtBuildCtx& c, uint32_t mi) {
    const ExtChainInfo& ci = c.chains[mi];
    return ci.preset && ci.preset->stiffness_profile.present && ci.rest && !c.chain_field(mi, kExtX1, 0);
}

void eval_stiffness_profile(const ExtBuildCtx& c, uint32_t mi, float* out) {
    const ExtChainInfo& ci = c.chains[mi];
    const uint32_t N = ci.node_count;
    const StiffnessProfile& sp = ci.preset->stiffness_profile;
    // 子链承接父链挂接深度，使分叉点处的刚度曲线连续衔接，避免双马尾中段 u 归零跳变
    uint32_t base_depth = 0;
    if (c.st && ci.src_chain < c.st->chains.size()) {
        int32_t cur = static_cast<int32_t>(ci.src_chain);
        for (int hop = 0; hop < 16 && cur >= 0 && static_cast<size_t>(cur) < c.st->chains.size(); ++hop) {
            const ChainTopo& tc = c.st->chains[static_cast<size_t>(cur)];
            if (tc.parent_chain < 0 || tc.parent_node < 0) break;
            base_depth += static_cast<uint32_t>(tc.parent_node);
            cur = tc.parent_chain;
        }
    }
    const uint32_t n_seg = N > 1 ? N - 1 : 1;
    const uint32_t eff_seg = base_depth + n_seg;
    const float denom = static_cast<float>(eff_seg > 1 ? eff_seg - 1 : 1);
    const float base = sp.k_mid > 0.0f ? sp.k_mid : ci.preset->chain.stiffness;
    const uint32_t distal_start = base_depth > 0 ? 1u : (N > 7u ? N - 6u : 1u);
    // 按链均骨长下调（只降不升）：r = L_ref / L_mean，s_L = max(0.10, r*r)；k_root / k_mid 乘 s_L，k_curl 乘 sqrt(s_L)。
    // binary32，骨段静止长度从左到右顺序累加；ref_seg_length == 0 或 L_mean <= L_ref 时 s_L = r = 1，与旧行为逐位一致。
    float s_len = 1.0f, c_len = 1.0f;  // c_len = sqrt(s_L)（含钳位）
    bool len_scaled = false;
    if (sp.ref_seg_length > 0.0f && !ci.seg.empty()) {
        float sum = 0.0f;
        for (size_t j = 0; j < ci.seg.size(); ++j) sum = sum + ci.seg[j];
        const float l_mean = sum / static_cast<float>(ci.seg.size());
        if (l_mean > sp.ref_seg_length) {
            const float r_len = sp.ref_seg_length / l_mean;
            s_len = r_len * r_len;
            if (s_len < 0.10f) s_len = 0.10f;
            c_len = miyura::sqrt_f32(s_len);
            len_scaled = true;
        }
    }
    out[0] = 1.0f;
    for (uint32_t i = 1; i < N; ++i) {
        const float u = static_cast<float>(base_depth + (i - 1)) / denom;
        float om = 1.0f - u;
        if (om < 0.0f) om = 0.0f;
        if (om > 1.0f) om = 1.0f;
        const float t2 = om * om;
        const float p5 = (t2 * t2) * om;
        const float bend = rest_bend_angle(ci.rest->r_rest[i]);
        const bool in_curl = (i >= distal_start) && (bend >= 0.26f) && (bend <= 0.79f);
        const float sm = in_curl ? smoothstep_f32(sp.curl_lo, sp.curl_hi, bend) : 0.0f;
        float ki;
        if (len_scaled) {
            const float kb = (sp.k_root * p5) + sp.k_mid;
            const float kc = (c_len * sp.k_curl) * sm;
            ki = (s_len * kb) + kc;
        } else {
            ki = ((sp.k_root * p5) + sp.k_mid) + (sp.k_curl * sm);
        }
        float sc = base > 0.0f ? (ki / base) : 1.0f;
        if (!(sc > 0.0f)) sc = 0.0f;  // 保证 +0.0f（拒收 -0.0f）
        if (sc > 1000.0f) sc = 1000.0f;
        out[i] = sc;
    }
}

bool x1_non_neutral(const ExtBuildCtx& c) {
    if (!c.x1_override.empty()) return true;  // C3 稳定域钳位需要 X1
    std::vector<float> buf;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        for (uint32_t f = 0; f < 3; ++f) {
            const ExtFieldValue* v = c.chain_field(mi, kExtX1, f);
            if (v && !curve_all_equal(v->curve, 1.0f)) return true;
        }
        if (use_stiffness_profile(c, mi)) {
            const uint32_t N = c.chains[mi].node_count;
            buf.assign(N, 1.0f);
            eval_stiffness_profile(c, mi, buf.data());
            for (uint32_t i = 1; i < N; ++i)
                if (buf[i] != 1.0f) return true;
        }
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

bool x1_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const uint32_t T = c.total_nonroot;
    out.assign(kHeader + 12u * static_cast<size_t>(T), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], T);
    put_u32(&out[8], T);
    put_u32(&out[12], T);
    std::vector<float> buf;
    for (uint32_t f = 0; f < 3; ++f) {
        uint32_t j = 0;
        for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
            const uint32_t N = c.chains[mi].node_count;
            buf.assign(N, 1.0f);
            if (f == 0 && use_stiffness_profile(c, mi)) {
                eval_stiffness_profile(c, mi, buf.data());
            } else if (!c.sample_node_field(mi, kExtX1, f, buf.data(), err)) {
                err.chain_index = static_cast<int32_t>(c.chains[mi].src_chain);
                return false;
            }
            for (const ExtBuildCtx::X1Override& o : c.x1_override)  // C3 稳定域钳位覆盖（只刚度 / 阻尼两个数组）
                if (o.model_chain == mi && o.node >= 1 && o.node < N && f < 2) buf[o.node] = f == 0 ? o.scale_k : o.scale_d;
            for (uint32_t i = 1; i < N; ++i, ++j) {
                uint32_t bits;
                std::memcpy(&bits, &buf[i], 4);
                put_u32(&out[kHeader + 4u * (static_cast<size_t>(f) * T + j)], bits);
            }
        }
    }
    return true;
}

// 拓扑投影 = 16 字节头；热字段 = 其后的三个数组
bool x1_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0) return false;
    if (get_u32(dst) != dst_bytes) return false;
    if (commit) std::memcpy(dst + kHeader, src + kHeader, dst_bytes - kHeader);
    return true;
}

int32_t x1_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0010: return 0;
        case 0x0011: return 1;
        case 0x0012: return 2;
        default: return -1;
    }
}

}  // namespace

bool x1_chain_scales(const ExtBuildCtx& c, uint32_t mi, float* out_k, float* out_d, Error& err) {
    const uint32_t N = c.chains[mi].node_count;
    std::vector<float> buf(N, 1.0f);
    if (use_stiffness_profile(c, mi)) eval_stiffness_profile(c, mi, buf.data());
    else if (!c.sample_node_field(mi, kExtX1, 0, buf.data(), err)) return false;
    for (uint32_t i = 0; i < N; ++i) out_k[i] = buf[i];
    if (!c.sample_node_field(mi, kExtX1, 1, buf.data(), err)) return false;
    for (uint32_t i = 0; i < N; ++i) out_d[i] = buf[i];
    return true;
}

const ExtDesc kExtX1 = {1, 1, "x1", "per-node stiffness / damping / gravity scale", true, kFields, 3, true,
                               x1_non_neutral, x1_assemble, x1_hot_rewrite, nullptr, x1_field_of_local};

}  // namespace miyura_rig
