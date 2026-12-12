// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：12 字节头 { struct_size, cone_count(C), reserved } 后接 C 条 20 字节节点锥记录
// { center_0, center_1, semi_axis_0, semi_axis_1, soft_margin }，按全局非根节点序。
// 约定（本库选择）：启用后 cone_count 一律取 T（拓扑只由模型拓扑决定，使半轴可热更新）；semi_axis = -1 即禁用该节点。
// 预设字段全部为逐节点曲线；未给 semi_axis 取 -1（禁用），未给 center / soft_margin 取 0。
// 只给一个半轴会被核心以 0x0022 拒收（两半轴必须同禁用或同启用），错误定位到 semi_axis_1。
// 预设的 center_k 是相对静止铰链角的偏移：写出 center_k = rest.theta_k + offset_k（截到 [-pi, pi]），
// 与盒形铰链的 静止居中同口径；资产模式直接读烘焙块，不经本函数，不会二次叠加。
// 第 2 版：16 字节头 { struct_size, chain_count C, 0, 0 } + C 个链下标 + 逐列入链、逐非根节点
// 28 字节记录 { c0, c1, a0_neg, a0_pos, a1_neg, a1_pos, soft_margin }。预设新增逐节点曲线 semi_axis_0_neg / semi_axis_1_neg
// （-1 = 同正侧，中性）。本库写第 2 版的条件：任一链给了负侧半轴，或任一链开了 X4 geom_keep（只与同链 X7 v2 互斥）；
// 否则仍写第 1 版（与 P3 逐字节相同）。第 2 版列入预设（或自动值）里出现 extensions.x7 的链（拓扑只随“是否配置”变）。
// 径向换算（x7_auto_radial）：带 hinge_radial 的链（链根标架 axis 0 = 切向、axis 1 = 径向，+ = 向外）在预设未显式配置 X7、
// 本链未开 X4 geom_keep 时自动生成第 2 版记录：a0_neg = a0_pos = tangent、a1_neg = inward、a1_pos = outward、soft_margin = 0.15、
// 中心 = 静止角（偏移 0，静姿零偏压）。
#include <algorithm>
#include <cstring>

#include "rigext.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 12;
constexpr uint32_t kRec = 20;
constexpr float kPi = 3.14159274f;  // 0x40490FDB
constexpr uint32_t kHeader2 = 16;
constexpr uint32_t kRec2 = 28;
enum : uint32_t { F_C0 = 0, F_C1, F_A0, F_A1, F_BETA, F_A0N, F_A1N, F_COUNT };

const ExtFieldDesc kFields[F_COUNT] = {
    {"center_0", ExtFieldKind::NodeCurve, 1, false, true, true, -kPi, kPi, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X7：theta0 轴（绕 Y）中心角（弧度，逐节点），[-pi, pi]"},
    {"center_1", ExtFieldKind::NodeCurve, 1, false, true, true, -kPi, kPi, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X7：theta1 轴（绕 Z）中心角（弧度，逐节点），[-pi, pi]"},
    {"semi_axis_0", ExtFieldKind::NodeCurve, 1, false, false, true, 0.0f, kPi, true, {-1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X7：theta0 半轴角（弧度，逐节点）；-1 = 禁用（中性）；启用时 [1e-6, pi]，下界由核心校验"},
    {"semi_axis_1", ExtFieldKind::NodeCurve, 1, false, false, true, 0.0f, kPi, true, {-1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, true, "X7：theta1 半轴角（弧度，逐节点）；-1 = 禁用（中性）；须与 semi_axis_0 同启用 / 同禁用"},
    {"soft_margin", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 0.99f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, true, "X7：边界软缓冲比例（逐节点），[+0, 0.99]；0 = 纯硬边界"},
    {"semi_axis_0_neg", ExtFieldKind::NodeCurve, 1, false, false, true, 0.0f, kPi, true, {-1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, false, "X7 第 2 版：theta0 负侧半轴角（弧度，逐节点）；-1 = 同 semi_axis_0（中性）"},
    {"semi_axis_1_neg", ExtFieldKind::NodeCurve, 1, false, false, true, 0.0f, kPi, true, {-1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, false, "X7 第 2 版：theta1 负侧（径向链为向内）半轴角（弧度，逐节点）；-1 = 同 semi_axis_1（中性）"},
};

bool configured(const ExtBuildCtx& c, uint32_t mi) {
    const ExtChainInfo& ci = c.chains[mi];
    if (!ci.preset) return false;
    return ci.preset->ext[kExtX7.id - 1].present || !ci.auto_fields[kExtX7.id - 1].empty();
}

bool x7_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        for (uint32_t f : {F_A0, F_A1, F_A0N, F_A1N}) {
            const ExtFieldValue* v = c.chain_field(mi, kExtX7, f);
            if (v && !curve_all_equal(v->curve, -1.0f)) return true;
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

float clamp_pi(double v) { return static_cast<float>(std::min(static_cast<double>(kPi), std::max(-static_cast<double>(kPi), v))); }

// 逐链取 7 条曲线（中心已做 静止居中）；out[f] 长 N
bool chain_curves(const ExtBuildCtx& c, uint32_t mi, std::vector<float> (&cv)[F_COUNT], Error& err) {
    const uint32_t N = c.chains[mi].node_count;
    for (uint32_t f = 0; f < F_COUNT; ++f) {
        cv[f].assign(N, 0.0f);
        if (!c.sample_node_field(mi, kExtX7, f, cv[f].data(), err)) {
            err.chain_index = static_cast<int32_t>(c.chains[mi].src_chain);
            return false;
        }
        const ChainRest* rest = c.chains[mi].rest;
        if ((f == F_C0 || f == F_C1) && rest) {
            const std::vector<float>& th = f == F_C0 ? rest->theta0 : rest->theta1;
            for (uint32_t i = 1; i < N && i < th.size(); ++i)
                cv[f][i] = clamp_pi(static_cast<double>(th[i]) + static_cast<double>(cv[f][i]));
        }
    }
    return true;
}

bool any_neg_axis(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        for (uint32_t f : {F_A0N, F_A1N}) {
            const ExtFieldValue* v = c.chain_field(mi, kExtX7, f);
            if (v && !curve_all_equal(v->curve, -1.0f)) return true;
        }
    return false;
}

bool x7_assemble_v2(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    std::vector<uint32_t> ch;
    uint64_t TX = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (configured(c, mi)) {
            ch.push_back(mi);
            TX += c.chains[mi].node_count - 1u;
        }
    out.assign(kHeader2 + 4u * ch.size() + kRec2 * static_cast<size_t>(TX), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], static_cast<uint32_t>(ch.size()));
    for (size_t k = 0; k < ch.size(); ++k) put_u32(&out[kHeader2 + 4u * k], ch[k]);
    size_t at = kHeader2 + 4u * ch.size();
    std::vector<float> cv[F_COUNT];
    for (uint32_t mi : ch) {
        if (!chain_curves(c, mi, cv, err)) return false;
        for (uint32_t i = 1; i < c.chains[mi].node_count; ++i, at += kRec2) {
            const float a0p = cv[F_A0][i], a1p = cv[F_A1][i];
            const float a0n = cv[F_A0N][i] == -1.0f ? a0p : cv[F_A0N][i];
            const float a1n = cv[F_A1N][i] == -1.0f ? a1p : cv[F_A1N][i];
            put_f32(&out[at + 0], cv[F_C0][i]);
            put_f32(&out[at + 4], cv[F_C1][i]);
            put_f32(&out[at + 8], a0n);
            put_f32(&out[at + 12], a0p);
            put_f32(&out[at + 16], a1n);
            put_f32(&out[at + 20], a1p);
            put_f32(&out[at + 24], cv[F_BETA][i]);
        }
    }
    return true;
}

bool x7_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    if (x7_writes_v2(c)) return x7_assemble_v2(c, out, err);
    const uint32_t T = c.total_nonroot;
    out.assign(kHeader + kRec * static_cast<size_t>(T), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], T);
    put_u32(&out[8], 0);
    std::vector<float> buf;
    uint32_t j0 = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const uint32_t N = c.chains[mi].node_count;
        for (uint32_t f = 0; f < 5; ++f) {
            buf.assign(N, 0.0f);
            if (!c.sample_node_field(mi, kExtX7, f, buf.data(), err)) {
                err.chain_index = static_cast<int32_t>(c.chains[mi].src_chain);
                return false;
            }
            const ChainRest* rest = c.chains[mi].rest;
            if ((f == F_C0 || f == F_C1) && rest) {  // 静止居中：偏移叠加到静止角上
                const std::vector<float>& th = f == F_C0 ? rest->theta0 : rest->theta1;
                for (uint32_t i = 1; i < N && i < th.size(); ++i)
                    buf[i] = clamp_pi(static_cast<double>(th[i]) + static_cast<double>(buf[i]));
            }
            for (uint32_t i = 1; i < N; ++i)
                put_f32(&out[kHeader + kRec * static_cast<size_t>(j0 + i - 1) + 4u * f], buf[i]);
        }
        j0 += N - 1;
    }
    return true;
}

// 第 1 版：12 字节头 + T 条 20 字节记录；第 2 版：struct_size > 12 + 20 C（T_X >= C 时恒成立）
bool is_v2(const uint8_t* b, size_t n) {
    return n >= kHeader2 && static_cast<uint64_t>(n) != static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * get_u32(b + 4);
}

bool x7_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (get_u32(dst) != dst_bytes) return false;
    // 拓扑投影：第 1 版为 12 字节头；第 2 版为 16 字节头 + chains[]
    size_t topo = kHeader;
    if (is_v2(dst, dst_bytes)) {
        const uint64_t C = get_u32(dst + 4);
        if (kHeader2 + 4u * C > dst_bytes) return false;
        topo = static_cast<size_t>(kHeader2 + 4u * C);
    }
    if (is_v2(src, src_bytes) != is_v2(dst, dst_bytes)) return false;
    if (std::memcmp(dst, src, topo) != 0) return false;
    if (commit) std::memcpy(dst + topo, src + topo, dst_bytes - topo);
    return true;
}

uint32_t x7_block_version(const uint8_t* b, size_t n) { return is_v2(b, n) ? 2u : 1u; }

int32_t x7_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0040: return F_C0;
        case 0x0041: return F_C1;
        case 0x0042: return F_A0;
        case 0x0043: return F_A1;
        case 0x0044: return F_BETA;
        case 0x0045: return F_A1;    // 第 2 版 a1_pos
        case 0x0046: return F_BETA;  // 第 2 版 soft_margin
        case 0x0022: return F_A1;
        default: return -1;
    }
}

}  // namespace

uint32_t x7_auto_radial(ExtBuildCtx& ec) {
    uint32_t n = 0;
    for (uint32_t mi = 0; mi < ec.chains.size(); ++mi) {
        ExtChainInfo& ci = ec.chains[mi];
        if (!ci.has_radial || !ci.preset || ci.preset->ext[kExtX7.id - 1].present || !ci.preset->hinge_radial.present) continue;
        if (x4_chain_geom_keep(ec, mi)) continue;  // 同链 GEOM_KEEP 与 X7 v2 互斥，不自动生成
        const double in = ci.preset->hinge_radial.inward, out = ci.preset->hinge_radial.outward, tan = ci.preset->hinge_radial.tangent;
        auto okv = [](double v) { return v >= 1e-6 && v <= static_cast<double>(kPi); };
        if (!okv(in) || !okv(out) || !okv(tan)) continue;
        std::vector<ExtFieldValue>& f = ci.auto_fields[kExtX7.id - 1];
        f.assign(F_COUNT, ExtFieldValue());
        auto put = [&](uint32_t fi, double v) {
            f[fi].present = true;
            f[fi].curve.is_constant = true;
            f[fi].curve.value = static_cast<float>(v);
        };
        put(F_C0, 0.0);
        put(F_C1, 0.0);
        put(F_A0, tan);
        put(F_A0N, tan);
        put(F_A1, out);
        put(F_A1N, in);
        put(F_BETA, 0.15);
        ++n;
    }
    return n;
}

bool x7_writes_v2(const ExtBuildCtx& c) { return any_neg_axis(c) || x4_any_geom_keep(c); }

bool x7_chain_listed(const ExtBuildCtx& c, uint32_t mi) {
    if (mi >= c.chains.size() || !configured(c, mi)) return false;
    const bool on = (c.inst && c.inst->enable[kExtX7.id - 1]) || x7_non_neutral(c);
    return on && x7_writes_v2(c);
}

const ExtDesc kExtX7 = {7, 1, "x7", "smooth elliptic cone angle limit", true, kFields, F_COUNT, false,
                        x7_non_neutral, x7_assemble, x7_hot_rewrite, nullptr, x7_field_of_local,
                        2, x7_block_version};

}  // namespace miyura_rig
