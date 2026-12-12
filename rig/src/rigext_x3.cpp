// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, envelope_count E, plane_count P, reserved }，
// 后接 float envelope_center[E][3]（热）、float envelope_radius[E]（热）、平面记录 × P（每条 32 字节：
// chain / first_depth / depth_count / flags 为拓扑，normal[3] / offset 为热）。
// 本库的预设字段：
//   envelope_radius          逐节点曲线（米，[+0, 1e6]，中性 1e6）。任一条链的生效预设给出 envelope_radius 或
//                            envelope_center_offset 时，E = T（全实例非根节点数），未给出的链 / 节点取中性半径 1e6；否则 E = 0。
//   envelope_center_offset   逐链三分量（米，链根局部空间），加到“静止姿态下节点在链根局部空间的位置”上，得到 envelope_center。
//                            默认 (0,0,0) = 以静止姿态位置为中心。
//   plane_normal / plane_offset / plane_first_depth / plane_depth_count / plane_use_node_radius
//                            逐链字段，每条链至多一个背挡平面（规格允许每链多个，第一版限制）。plane_depth_count >= 1 时该链有一条平面
//                            记录；first_depth 缺省 1，normal 缺省 (0,0,1)，offset 缺省 0，use_node_radius 缺省 0。
// 链根基矩阵的静止值按规格求出：build_root_basis(M_parent 静止值, t_local ⊙ (1,1,1), base_rot)，包络中心 e 为
// inverse_point(M_root, 节点静止世界位置)。与核心使用同一组 vecmath 算子，逐位一致。
#include <algorithm>
#include <cstring>

#include "hostconv.h"
#include "hostin_x24.h"
#include "math/myr_vecmath.h"
#include "rigext.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16;
constexpr uint32_t kPlaneBytes = 32;
constexpr float kRadiusNeutral = 1.0e6f;

enum : uint32_t {
    F_RADIUS = 0, F_OFFSET = 1, F_NORMAL = 2, F_POFF = 3, F_FIRST = 4, F_COUNT = 5, F_USER = 6,
    F_AUTO_ENV = 7, F_AUTO_BACK = 8, F_SLACK = 9
};
constexpr float kAutoEnvMin = 0.15f;      // 自动包络半径下限（米）
constexpr float kDefaultSlack = 0.025f;   // 自动背挡默认松弛（米）

const ExtFieldDesc kFields[10] = {
    {"envelope_radius", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1.0e6f, true,
     {kRadiusNeutral, kRadiusNeutral, kRadiusNeutral, kRadiusNeutral}, MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true,
     "X3：逐节点位移包络半径（米），[+0, 1e6]；1e6 = 实际无限制（中性）；给出本字段或 envelope_center_offset 即对全实例启用包络"},
    {"envelope_center_offset", ExtFieldKind::ChainValue, 3, false, false, false, 0.0f, 0.0f, false,
     {0.0f, 0.0f, 0.0f, 0.0f}, MIYURA_RIG_PARAM_TIER_ADVANCED, 1, false,
     "X3：逐链包络中心偏移（米，链根局部空间），加在静止姿态节点位置上；默认 0 = 以静止位置为中心"},
    {"plane_normal", ExtFieldKind::ChainValue, 3, false, true, true, -1.0f, 1.0f, false, {0.0f, 0.0f, 1.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X3：逐链背挡平面单位法向（链根局部空间）；plane_depth_count >= 1 时有效"},
    {"plane_offset", ExtFieldKind::ChainValue, 1, false, false, false, 0.0f, 0.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, true, "X3：逐链背挡平面标量偏移（米）；允许半空间 dot(n, q) - offset >= 0"},
    {"plane_first_depth", ExtFieldKind::ChainValue, 1, true, true, true, 1.0f, 512.0f, false, {1.0f, 1.0f, 1.0f, 1.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, false, "X3：背挡平面起始非根节点深度（>= 1，拓扑字段，热更新不可改）"},
    {"plane_depth_count", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 512.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, false, "X3：背挡平面连续作用节点数；0 = 该链不设平面（拓扑字段，热更新不可改）"},
    {"plane_use_node_radius", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, false, "X3：1 = 背挡判定计入节点静态碰撞半径裕量（拓扑字段，热更新不可改）"},
    // 自动推导（手填字段优先：本链给出 envelope_radius 时不用 auto_envelope_ratio，给出 plane_depth_count 时不用自动背挡）
    {"auto_envelope_ratio", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 100.0f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 7, false,
     "X3 自动包络：> 0 时节点 i 的包络半径 = max(0.15, ratio * s_i)（s_i 为静止弧长，米）；0 = 关（默认）；裙摆建议 1.0。"
     "本链有自动 X4 内含形状时不生效"},
    {"auto_radial_backstop", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 8, false,
     "X3 自动径向背挡：1 = 径向铰链链（hinge_radial）自动设背挡平面 normal (0,1,0)、全部非根节点、计入节点半径，"
     "offset = min_i(e_i.y - r_i) - backstop_slack（静姿不触发）；0 = 关（默认）。地面（核心阶段 E / K2）严格优先于背挡；"
     "倒地场景宜保持松弛或关闭（拓扑字段，热更新不可改）"},
    {"backstop_slack", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1.0f, true, {kDefaultSlack, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 9, false, "X3 自动背挡松弛（米），[+0, 1]；默认 0.025"},
};

// 本链有自动 X4 内含形状时不再自动生成 X3 包络（不对同一链重复自动包络）
bool has_auto_containment(const ExtBuildCtx& c, uint32_t mi) {
    const HostInX24* h = hostin_x24_get(*c.st);
    const uint32_t sc = c.chains[mi].src_chain;
    if (!h || sc >= c.st->chains.size() || c.st->chains[sc].bones.empty()) return false;
    const uint32_t root = c.st->chains[sc].bones.front();
    for (const X4PrimIn& p : h->prims)
        if (p.origin == kX4OriginContainment && p.owner_root == root) return true;
    return false;
}

// 本链自动包络系数（0 = 不自动）：手填 envelope_radius 优先
float auto_env_ratio(const ExtBuildCtx& c, uint32_t mi) {
    if (c.chain_field(mi, kExtX3, F_RADIUS)) return 0.0f;
    const ExtFieldValue* a = c.chain_field(mi, kExtX3, F_AUTO_ENV);
    if (!a || !(a->v[0] > 0.0f)) return 0.0f;
    return has_auto_containment(c, mi) ? 0.0f : a->v[0];
}

// 本链自动背挡：手填平面优先；仅径向铰链链
bool auto_backstop(const ExtBuildCtx& c, uint32_t mi) {
    const ExtFieldValue* dc = c.chain_field(mi, kExtX3, F_COUNT);
    if (dc && dc->v[0] >= 1.0f) return false;
    const ExtFieldValue* a = c.chain_field(mi, kExtX3, F_AUTO_BACK);
    return a && a->v[0] >= 1.0f && c.chains[mi].has_radial && c.chains[mi].node_count >= 2;
}

void put_u32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v);
    p[1] = static_cast<uint8_t>(v >> 8);
    p[2] = static_cast<uint8_t>(v >> 16);
    p[3] = static_cast<uint8_t>(v >> 24);
}

void put_f32(uint8_t* p, float v) {
    uint32_t bits;
    std::memcpy(&bits, &v, 4);
    put_u32(p, bits);
}

uint32_t get_u32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) | (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

// 链 mi 是否有背挡平面（plane_depth_count >= 1）；返回字段值指针（nullptr = 无平面）
bool plane_of(const ExtBuildCtx& c, uint32_t mi, uint32_t& first, uint32_t& count, uint32_t& flags) {
    const ExtFieldValue* dc = c.chain_field(mi, kExtX3, F_COUNT);
    if (!dc || !(dc->v[0] >= 1.0f)) {
        if (!auto_backstop(c, mi)) return false;
        first = 1u;
        count = c.chains[mi].node_count - 1u;
        flags = 1u;
        return true;
    }
    count = static_cast<uint32_t>(dc->v[0]);
    const ExtFieldValue* fd = c.chain_field(mi, kExtX3, F_FIRST);
    first = fd ? static_cast<uint32_t>(fd->v[0]) : 1u;
    const ExtFieldValue* ur = c.chain_field(mi, kExtX3, F_USER);
    flags = (ur && ur->v[0] >= 1.0f) ? 1u : 0u;
    return true;
}

bool envelope_requested(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (c.chain_field(mi, kExtX3, F_RADIUS) || c.chain_field(mi, kExtX3, F_OFFSET) || auto_env_ratio(c, mi) > 0.0f)
            return true;
    return false;
}

// 链根基矩阵的静止值（缩放 1）
miyura::M4 root_rest(const ExtChainInfo& ci) {
    miyura::M4 Mp;
    for (int i = 0; i < 16; ++i) Mp.m[i] = ci.parent_rest.m[i];
    const miyura::V3 ts{ci.rest->t_local[0] * 1.0f, ci.rest->t_local[1] * 1.0f, ci.rest->t_local[2] * 1.0f};
    const miyura::V3 phi{ci.rest->base_rot[0], ci.rest->base_rot[1], ci.rest->base_rot[2]};
    return miyura::build_root_basis(Mp, ts, phi);
}

bool x3_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const ExtFieldValue* r = c.chain_field(mi, kExtX3, F_RADIUS);
        if (r && !curve_all_equal(r->curve, kRadiusNeutral)) return true;
        if (auto_env_ratio(c, mi) > 0.0f) return true;
        uint32_t f, n, fl;
        if (plane_of(c, mi, f, n, fl)) return true;
    }
    return false;
}

bool x3_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const uint32_t T = c.total_nonroot;
    const uint32_t E = envelope_requested(c) ? T : 0u;
    uint32_t P = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        uint32_t f, n, fl;
        if (plane_of(c, mi, f, n, fl)) ++P;
    }
    const size_t total = kHeader + 16u * static_cast<size_t>(E) + 32u * static_cast<size_t>(P);
    out.assign(total, 0);
    put_u32(&out[0], static_cast<uint32_t>(total));
    put_u32(&out[4], E);
    put_u32(&out[8], P);
    put_u32(&out[12], 0);

    const size_t rad_off = kHeader + 12u * static_cast<size_t>(E);
    const size_t pl_off = kHeader + 16u * static_cast<size_t>(E);
    std::vector<float> rad;
    uint32_t j = 0, k = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const ExtChainInfo& ci = c.chains[mi];
        const uint32_t N = ci.node_count;
        if (E > 0) {
            rad.assign(N, kRadiusNeutral);
            if (!c.sample_node_field(mi, kExtX3, F_RADIUS, rad.data(), err)) {
                err.chain_index = static_cast<int32_t>(ci.src_chain);
                return false;
            }
            const float ratio = auto_env_ratio(c, mi);
            if (ratio > 0.0f) {  // 按静止弧长派生
                double s_i = 0.0;
                for (uint32_t i = 1; i < N; ++i) {
                    s_i += static_cast<double>(ci.seg[i - 1]);
                    rad[i] = std::max(kAutoEnvMin, to_f32(static_cast<double>(ratio) * s_i));
                }
            }
            const miyura::M4 Mroot = root_rest(ci);
            const ExtFieldValue* off = c.chain_field(mi, kExtX3, F_OFFSET);
            for (uint32_t i = 1; i < N; ++i, ++j) {
                const miyura::V3 w{ci.rest_pos[i][0], ci.rest_pos[i][1], ci.rest_pos[i][2]};
                miyura::V3 e = miyura::inverse_point(Mroot, w);
                if (off) {
                    e.x = e.x + off->v[0];
                    e.y = e.y + off->v[1];
                    e.z = e.z + off->v[2];
                }
                put_f32(&out[kHeader + 12u * static_cast<size_t>(j)], e.x);
                put_f32(&out[kHeader + 12u * static_cast<size_t>(j) + 4], e.y);
                put_f32(&out[kHeader + 12u * static_cast<size_t>(j) + 8], e.z);
                put_f32(&out[rad_off + 4u * static_cast<size_t>(j)], rad[i]);
            }
        }
        uint32_t first, count, flags;
        if (plane_of(c, mi, first, count, flags)) {
            uint8_t* r = &out[pl_off + kPlaneBytes * static_cast<size_t>(k++)];
            put_u32(r + 0, mi);
            put_u32(r + 4, first);
            put_u32(r + 8, count);
            put_u32(r + 12, flags);
            if (auto_backstop(c, mi)) {
                // 自动径向背挡：链根局部 +Y = 径向外法线；offset 取节点静止径向坐标减半径的最小值再让出松弛
                const miyura::M4 Mroot = root_rest(ci);
                const ExtFieldValue* sl = c.chain_field(mi, kExtX3, F_SLACK);
                const double slack = sl ? static_cast<double>(sl->v[0]) : static_cast<double>(kDefaultSlack);
                double lo = 1e300;
                for (uint32_t i = 1; i < N; ++i) {
                    const miyura::V3 w{ci.rest_pos[i][0], ci.rest_pos[i][1], ci.rest_pos[i][2]};
                    const miyura::V3 e = miyura::inverse_point(Mroot, w);
                    const double ri = i < ci.node_radius.size() ? static_cast<double>(ci.node_radius[i]) : 0.0;
                    lo = std::min(lo, static_cast<double>(e.y) - ri);
                }
                put_f32(r + 16, 0.0f);
                put_f32(r + 20, 1.0f);
                put_f32(r + 24, 0.0f);
                put_f32(r + 28, to_f32(lo - slack));
            } else {
                const ExtFieldValue* nv = c.chain_field(mi, kExtX3, F_NORMAL);
                const ExtFieldValue* ov = c.chain_field(mi, kExtX3, F_POFF);
                put_f32(r + 16, nv ? nv->v[0] : kFields[F_NORMAL].neutral[0]);
                put_f32(r + 20, nv ? nv->v[1] : kFields[F_NORMAL].neutral[1]);
                put_f32(r + 24, nv ? nv->v[2] : kFields[F_NORMAL].neutral[2]);
                put_f32(r + 28, ov ? ov->v[0] : 0.0f);
            }
        }
    }
    return true;
}

// 拓扑投影= 16 字节头 + 每条平面的 (chain, first_depth, depth_count, flags)；热字段 = 中心、半径、平面的 normal / offset
bool x3_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0 || get_u32(dst) != dst_bytes) return false;
    const uint32_t E = get_u32(dst + 4), P = get_u32(dst + 8);
    const uint64_t want = static_cast<uint64_t>(kHeader) + 16ull * E + static_cast<uint64_t>(kPlaneBytes) * P;
    if (want != dst_bytes) return false;
    const uint32_t po = kHeader + 16u * E;
    for (uint32_t k = 0; k < P; ++k)
        if (std::memcmp(dst + po + kPlaneBytes * k, src + po + kPlaneBytes * k, 16) != 0) return false;
    if (commit) {
        std::memcpy(dst + kHeader, src + kHeader, 16u * E);
        for (uint32_t k = 0; k < P; ++k)
            std::memcpy(dst + po + kPlaneBytes * k + 16, src + po + kPlaneBytes * k + 16, 16);
    }
    return true;
}

int32_t x3_field_of_local(uint32_t local) {
    switch (local) {
        case 0x0021: return F_USER;
        case 0x0030:
        case 0x0031:
        case 0x0032: return F_COUNT;
        case 0x0033: return F_RADIUS;  // E > 0 要求全部链属于分阶段群组
        case 0x0040: return F_OFFSET;
        case 0x0041: return F_RADIUS;
        case 0x0042: return F_NORMAL;
        case 0x0043: return F_POFF;
        default: return -1;
    }
}

}  // namespace

const ExtDesc kExtX3 = {3, 1, "x3", "displacement envelope and one-sided backstop", true, kFields, 10, false,
                        x3_non_neutral, x3_assemble, x3_hot_rewrite, nullptr, x3_field_of_local};

}  // namespace miyura_rig
