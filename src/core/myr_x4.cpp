// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 四种扩展图元（锥形胶囊、内含球体、内含胶囊、绑定平面）的点碰撞与线段碰撞、帧内接触记录（
// 每非根节点 5 个 float，清洁态全零）与 V1 切向摩擦衰减。
// 版本 2（绑定平面保持记录、H2 几何保持、V1 速度历史）与版本 3（逐节点椭圆截面支撑）。
// 三个版本共用本文件，按描述符版本号实例化（模板参数 V）；版本 1 的布局与行为不变。
#include <cstring>

#include "core/myr_collision.h"
#include "core/myr_ext_points.h"
#include "core/myr_ext_registry.h"
#include "core/myr_ext_util.h"
#include "core/myr_x4.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "core/myr_stages.h"
#include "math/myr_constants.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"

namespace miyura {
namespace ext {
namespace {

constexpr uint32_t kHdr = 16u;
constexpr uint32_t kRec = 60u;
constexpr uint32_t kMaxK = 4096u;

inline uint32_t rdu(const uint8_t* b, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, b + off, 4);
    return v;
}
inline float rdf(const uint8_t* b, uint32_t off) {
    float v;
    std::memcpy(&v, b + off, 4);
    return v;
}
inline V3 rdv(const uint8_t* b, uint32_t off) { return V3{rdf(b, off), rdf(b, off + 4), rdf(b, off + 8)}; }

// 记录内偏移
constexpr uint32_t O_CHAIN = 0, O_KIND = 4, O_BONE_A = 8, O_BONE_B = 12, O_PA = 16, O_PB = 28, O_RA = 40, O_RB = 44, O_FRIC = 48,
                   O_TFRIC = 52, O_FLAGS = 56;

MiyuraStatus fail(ExtErr* e, MiyuraStatus st, uint32_t code, int32_t el = -1, int32_t ch = -1) {
    e->status = st;
    e->local_code = code;
    e->element_index = el;
    e->chain_index = ch;
    e->node_index = -1;
    return st;
}

inline bool not_finite(uint32_t bits) { return (bits & 0x7f800000u) == 0x7f800000u; }
inline bool v3_not_finite(const uint8_t* r, uint32_t off) {
    return not_finite(rdu(r, off)) || not_finite(rdu(r, off + 4)) || not_finite(rdu(r, off + 8));
}
// 半径域（L6）：非有限、符号位为 1 或 > 1.0e6f
inline bool bad_radius(const uint8_t* r, uint32_t off) {
    const uint32_t b = rdu(r, off);
    return not_finite(b) || (b >> 31) != 0u || !(rdf(r, off) <= 1.0e6f);
}

// 版本相关的计数：版本 2 起 reserved0 改作 keep_count，版本 3 起 reserved1 改作 section_count
inline uint32_t keep_count(const uint8_t* p, uint32_t V) { return V >= 2u ? rdu(p, 8) : 0u; }
inline uint32_t section_count(const uint8_t* p, uint32_t V) { return V >= 3u ? rdu(p, 12) : 0u; }
inline uint32_t keep_off(const uint8_t* p) { return kHdr + kRec * rdu(p, 4); }
inline uint32_t sec_off(const uint8_t* p, uint32_t V) { return keep_off(p) + 12u * keep_count(p, V); }
constexpr uint32_t kKeepGeom = 1u, kKeepVel = 2u;
// 第 4 版新增保持位
constexpr uint32_t kKeepPostHinge = 4u, kKeepBodyGuard = 8u, kKeepFinalVel = 16u;
inline uint32_t keep_known(uint32_t V) { return V >= 4u ? 0x1Fu : (kKeepGeom | kKeepVel); }

MiyuraStatus x4_validate_v2(const MiyuraInstanceConfig* cfg, const uint8_t* p, uint32_t V, ExtErr* err);
MiyuraStatus x4_validate_v3(const MiyuraInstanceConfig* cfg, const uint8_t* p, ExtErr* err);

// ---------------------------------------------------------------- 校验（L1 → L2 → L3 → L4 → L5 → L6；版本 2 起接，版本 3 起接）
MiyuraStatus x4_validate_v(const MiyuraInstanceConfig* cfg, ValidateCtx* vctx, const uint8_t* p, uint32_t bytes,
                           ExtErr* err, uint32_t V) {
    const MiyuraModelDesc* md = cfg->model;
    const uint32_t M = md->chain_count;
    // L1（64 位无符号算术防回绕）
    if (bytes < kHdr) return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    const uint32_t ss = rdu(p, 0), K = rdu(p, 4);
    const uint64_t want = 16ull + 60ull * static_cast<uint64_t>(K) + 12ull * static_cast<uint64_t>(keep_count(p, V)) +
                          16ull * static_cast<uint64_t>(section_count(p, V));
    if (static_cast<uint64_t>(ss) != want || static_cast<uint64_t>(bytes) != want)
        return fail(err, MIYURA_ERR_INVALID_STRUCT_SIZE, 0x0001u);
    // L2：版本 1 两个保留字段；版本 2 只剩 reserved1（末段、TW7-A14）；版本 3 无
    if ((V == 1u && rdu(p, 8) != 0u) || (V <= 2u && rdu(p, 12) != 0u))
        return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0020u);
    auto rec = [&](uint32_t k) { return p + kHdr + kRec * k; };
    auto chain_loc = [&](const uint8_t* r) {
        const uint32_t c = rdu(r, O_CHAIN);
        return c < M ? static_cast<int32_t>(c) : -1;
    };
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const uint32_t kind = rdu(r, O_KIND);
        if (kind < 1u || kind > 4u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0021u, static_cast<int32_t>(k), chain_loc(r));
        if ((rdu(r, O_FLAGS) & ~3u) != 0u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0022u, static_cast<int32_t>(k), chain_loc(r));
    }
    // L3
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k);
        const uint32_t kind = rdu(r, O_KIND);
        if (k >= 1u && rdu(r, O_CHAIN) < rdu(rec(k - 1u), O_CHAIN))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0026u, ki, chain_loc(r));
        if ((kind == 2u || kind == 4u) && rdu(r, O_BONE_B) != MIYURA_BONE_ID_NONE)
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0023u, ki, chain_loc(r));
        if (kind == 2u && (rdu(r, O_PB) != 0u || rdu(r, O_PB + 4) != 0u || rdu(r, O_PB + 8) != 0u))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0024u, ki, chain_loc(r));
        if (kind != 1u && rdu(r, O_RB) != 0u) return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0025u, ki, chain_loc(r));
    }
    // L4
    const bool gm = group_mode_of(md);
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k);
        const uint32_t c = rdu(r, O_CHAIN);
        if (c >= M) return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0030u, ki, -1);
        if ((rdu(r, O_FLAGS) & 1u) != 0u && !chain_in_group(gm, chain_at(md, c)->compute_mode))
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0031u, ki, static_cast<int32_t>(c));
    }
    // L5
    if (K > kMaxK) return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0004u);
    if (vctx != nullptr && vctx->bones != nullptr) {
        for (uint32_t k = 0; k < K; ++k) {
            const uint8_t* r = rec(k);
            if (!vctx->bones->add(rdu(r, O_BONE_A)) || !vctx->bones->add(rdu(r, O_BONE_B)))
                return fail(err, MIYURA_ERR_LIMIT_EXCEEDED, 0x0005u);
        }
    }
    // L6
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = rec(k);
        const int32_t ki = static_cast<int32_t>(k);
        const int32_t ci = static_cast<int32_t>(rdu(r, O_CHAIN));
        const uint32_t kind = rdu(r, O_KIND);
        if (v3_not_finite(r, O_PA)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0040u, ki, ci);
        if (kind != 2u) {
            if (v3_not_finite(r, O_PB)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, ki, ci);
            if (kind == 4u) {
                const float dn = len2(rdv(r, O_PB)) - 1.0f;
                if (coll_fabs(dn) > 1.0e-4f) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0041u, ki, ci);
            }
        }
        if (bad_radius(r, O_RA)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0042u, ki, ci);
        if (kind == 1u && bad_radius(r, O_RB)) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0045u, ki, ci);
        {
            const uint32_t b = rdu(r, O_FRIC);
            if (not_finite(b) || (b >> 31) != 0u) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0043u, ki, ci);
        }
        {
            const uint32_t b = rdu(r, O_TFRIC);
            if (not_finite(b) || (b >> 31) != 0u || !(rdf(r, O_TFRIC) <= 1.0f))
                return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0044u, ki, ci);
        }
    }
    if (V >= 2u) {
        const MiyuraStatus st = x4_validate_v2(cfg, p, V, err);
        if (st != MIYURA_OK) return st;
    }
    if (V >= 3u) return x4_validate_v3(cfg, p, err);
    return MIYURA_OK;
}

// 五层依次检查，每层按记录下标升序，遇到首个违反即返回
MiyuraStatus x4_validate_v2(const MiyuraInstanceConfig* cfg, const uint8_t* p, uint32_t V, ExtErr* err) {
    const MiyuraModelDesc* md = cfg->model;
    const uint32_t K = rdu(p, 4), Mk = keep_count(p, V), ko = keep_off(p);
    auto kr = [&](uint32_t m) { return p + ko + 12u * m; };
    auto cloc = [&](uint32_t c) { return c < md->chain_count ? static_cast<int32_t>(c) : -1; };
    for (uint32_t m = 0; m < Mk; ++m)
        if ((rdu(kr(m), 8) & ~keep_known(V)) != 0u)
            return fail(err, MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM, 0x0060u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
    for (uint32_t m = 1; m < Mk; ++m)
        if (!(rdu(kr(m), 0) > rdu(kr(m - 1u), 0)))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0061u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
    for (uint32_t m = 0; m < Mk; ++m)
        if (rdu(kr(m), 4) >= K)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0062u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
    for (uint32_t m = 0; m < Mk; ++m) {
        const uint8_t* r = p + kHdr + kRec * rdu(kr(m), 4);
        if (rdu(r, O_KIND) != 4u || rdu(r, O_CHAIN) != rdu(kr(m), 0))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0063u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
    }
    // 位 2–4 须与 GEOM_KEEP 同开
    if (V >= 4u)
        for (uint32_t m = 0; m < Mk; ++m) {
            const uint32_t fl = rdu(kr(m), 8);
            if ((fl & (kKeepPostHinge | kKeepBodyGuard | kKeepFinalVel)) != 0u && (fl & kKeepGeom) == 0u)
                return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0065u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
        }
    // 第 5 层（修订）：X7 第 1 版 cone_count != 0 → 全部链互斥；X7 第 2 版 → 仅列入其链表的链互斥
    bool x7_all = false;
    const uint8_t* x7v2 = nullptr;
    uint32_t x7v2_bytes = 0;
    for (uint32_t e = 0; e < cfg->extension_count; ++e) {
        const MiyuraExtensionSelection* sel = reinterpret_cast<const MiyuraExtensionSelection*>(
            reinterpret_cast<const uint8_t*>(cfg->extensions) + static_cast<size_t>(e) * cfg->extensions[0].struct_size);
        if (sel->extension_id != 7u || sel->params_bytes < 8u) continue;
        const uint8_t* xp = static_cast<const uint8_t*>(sel->params);
        if (sel->version == 2u) {
            x7v2 = xp;
            x7v2_bytes = sel->params_bytes;
        } else if (rdu(xp, 4) != 0u) {
            x7_all = true;
        }
    }
    auto x7_lists = [&](uint32_t c) {
        if (x7_all) return true;
        if (x7v2 == nullptr) return false;
        const uint32_t C = rdu(x7v2, 4);
        for (uint32_t k = 0; k < C && 16u + 4u * (k + 1u) <= x7v2_bytes; ++k)
            if (rdu(x7v2, 16u + 4u * k) == c) return true;
        return false;
    };
    for (uint32_t m = 0; m < Mk; ++m)
        if ((rdu(kr(m), 8) & kKeepGeom) != 0u && x7_lists(rdu(kr(m), 0)))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0064u, static_cast<int32_t>(m), cloc(rdu(kr(m), 0)));
    return MIYURA_OK;
}

// (chain, node) 严格升序 → 引用（chain 越界、node 不在 1 .. N_chain - 1）→ 半轴定义域（逐记录 a_x 先于 a_z）
MiyuraStatus x4_validate_v3(const MiyuraInstanceConfig* cfg, const uint8_t* p, ExtErr* err) {
    const MiyuraModelDesc* md = cfg->model;
    const uint32_t Ss = section_count(p, 3u), so = sec_off(p, 3u);
    auto sr = [&](uint32_t m) { return p + so + 16u * m; };
    auto cloc = [&](uint32_t c) { return c < md->chain_count ? static_cast<int32_t>(c) : -1; };
    for (uint32_t m = 1; m < Ss; ++m) {
        const uint32_t c0 = rdu(sr(m - 1u), 0), n0 = rdu(sr(m - 1u), 4), c1 = rdu(sr(m), 0), n1 = rdu(sr(m), 4);
        if (!(c1 > c0 || (c1 == c0 && n1 > n0)))
            return fail(err, MIYURA_ERR_INVALID_ARGUMENT, 0x0070u, static_cast<int32_t>(m), cloc(c1));
    }
    for (uint32_t m = 0; m < Ss; ++m) {
        const uint32_t c = rdu(sr(m), 0), n = rdu(sr(m), 4);
        if (c >= md->chain_count || n < 1u || n >= chain_at(md, c)->node_count)
            return fail(err, MIYURA_ERR_INVALID_TOPOLOGY_REF, 0x0071u, static_cast<int32_t>(m), cloc(c));
    }
    for (uint32_t m = 0; m < Ss; ++m) {
        const int32_t ci = static_cast<int32_t>(rdu(sr(m), 0));
        const uint32_t ax = rdu(sr(m), 8), az = rdu(sr(m), 12);
        if (not_finite(ax) || (ax >> 31) != 0u) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0072u, static_cast<int32_t>(m), ci);
        if (not_finite(az) || (az >> 31) != 0u) return fail(err, MIYURA_ERR_INVALID_DOMAIN, 0x0073u, static_cast<int32_t>(m), ci);
    }
    return MIYURA_OK;
}

template <uint32_t V>
MiyuraStatus x4_validate(const MiyuraInstanceConfig* cfg, ValidateCtx* vctx, const uint8_t* p, uint32_t bytes, ExtErr* err) {
    return x4_validate_v(cfg, vctx, p, bytes, err, V);
}

// state_bytes = 20·T；版本 2、3 为 28·T
inline uint64_t total_nonroot_of(const MiyuraModelDesc* m) {
    uint64_t t = 0;
    for (uint32_t c = 0; c < m->chain_count; ++c) t += static_cast<uint64_t>(chain_at(m, c)->node_count) - 1u;
    return t;
}
template <uint32_t V>
uint64_t x4_state_bytes(const MiyuraInstanceConfig* cfg, const uint8_t*, uint32_t) {
    return (V >= 2u ? 28ull : 20ull) * total_nonroot_of(cfg->model);
}
// 帧内工作区 p^E0（全实例非根节点，按全局非根节点序；不入状态块）
uint32_t x4_scratch_bytes(const MiyuraInstanceConfig* cfg, const uint8_t*, uint32_t) {
    return static_cast<uint32_t>(12ull * total_nonroot_of(cfg->model));
}
// 第 4 版在 p^E0 之后追加逐节点 h2_forced 标记（uint32_t）
uint32_t x4_scratch_bytes_v4(const MiyuraInstanceConfig* cfg, const uint8_t*, uint32_t) {
    return static_cast<uint32_t>(16ull * total_nonroot_of(cfg->model));
}

// 拓扑投影：struct_size、collider_count、reserved0、reserved1（16 B），随后每条记录的 chain、kind、bone_id_a、bone_id_b、flags（20 B）
uint32_t topo_count(const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr) return 0u;
    const uint32_t K = rdu(p, 4);
    const uint32_t avail = (bytes - kHdr) / kRec;
    return K < avail ? K : avail;
}
// 版本 2 追加每条保持记录的 chain、collider（各 4 字节，改动条款）；版本 3 再追加每条截面记录的 chain、node
template <uint32_t V>
uint32_t extra_topo(const uint8_t* p, uint32_t bytes) {
    if (bytes < kHdr) return 0u;
    return 8u * (keep_count(p, V) + section_count(p, V));
}
template <uint32_t V>
uint32_t x4_topo_bytes(const uint8_t* p, uint32_t bytes) { return 16u + 20u * topo_count(p, bytes) + extra_topo<V>(p, bytes); }
template <uint32_t V>
void x4_write_topo(const uint8_t* p, uint32_t bytes, uint8_t* out) {
    const uint32_t K = topo_count(p, bytes);
    std::memset(out, 0, 16u + 20u * K + extra_topo<V>(p, bytes));
    if (V >= 2u && bytes >= kHdr) {
        uint8_t* o = out + 16u + 20u * K;
        const uint32_t Mk = keep_count(p, V), Ss = section_count(p, V);
        for (uint32_t m = 0; m < Mk && keep_off(p) + 12u * (m + 1u) <= bytes; ++m, o += 8)
            std::memcpy(o, p + keep_off(p) + 12u * m, 8);
        for (uint32_t m = 0; m < Ss && sec_off(p, V) + 16u * (m + 1u) <= bytes; ++m, o += 8)
            std::memcpy(o, p + sec_off(p, V) + 16u * m, 8);
    }
    std::memcpy(out, p, bytes < kHdr ? bytes : kHdr);
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = p + kHdr + kRec * k;
        uint8_t* o = out + 16u + 20u * k;
        std::memcpy(o + 0, r + O_CHAIN, 4);
        std::memcpy(o + 4, r + O_KIND, 4);
        std::memcpy(o + 8, r + O_BONE_A, 4);
        std::memcpy(o + 12, r + O_BONE_B, 4);
        std::memcpy(o + 16, r + O_FLAGS, 4);
    }
}

// 快照加载时类别 S 清洁性核验（全部字节为零）
bool x4_check_loaded(const MiyuraInstance*, const uint8_t*, uint32_t, const uint8_t* st, uint32_t bytes) {
    for (uint32_t i = 0; i < bytes; ++i)
        if (st[i] != 0u) return false;
    return true;
}

// 按与 L5 相同次序 emit 非 NONE 的骨骼
void x4_collision_bones(const uint8_t* p, uint32_t bytes, void* sink, void (*emit)(void*, uint32_t)) {
    const uint32_t K = topo_count(p, bytes);
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t* r = p + kHdr + kRec * k;
        const uint32_t a = rdu(r, O_BONE_A), b = rdu(r, O_BONE_B);
        if (a != MIYURA_BONE_ID_NONE) emit(sink, a);
        if (b != MIYURA_BONE_ID_NONE) emit(sink, b);
    }
}

// ---------------------------------------------------------------- 求值
// 世界化几何：端点 A、B（kind 1/3），平面时 A 为参考点、n 为世界法向
struct Geo {
    V3 A, B, n;
};
Geo world_geo(const MiyuraInstance* inst, const uint8_t* r, uint32_t kind) {
    Geo g{};
    const uint32_t ba = rdu(r, O_BONE_A), bb = rdu(r, O_BONE_B);
    const V3 pa = rdv(r, O_PA), pb = rdv(r, O_PB);
    if (ba == MIYURA_BONE_ID_NONE) {
        g.A = pa;
        if (kind == 4u) g.n = pb;
    } else {
        const M4 Ma = bone_matrix(inst, ba);
        g.A = transform_point(Ma, pa);
        if (kind == 4u) g.n = transform_dir(Ma, pb);
    }
    if (kind == 1u || kind == 3u) g.B = (bb == MIYURA_BONE_ID_NONE) ? pb : transform_point(bone_matrix(inst, bb), pb);
    return g;
}

// 最近轴点与轴向比例 λ（/ 06.3）。qu <= ε 时 λ = 0.0f、C = A
inline void axis_nearest(V3 p, V3 A, V3 B, V3* C, float* lam) {
    const V3 u = sub(B, A);
    const float qu = len2(u);
    const V3 d = sub(p, A);
    if (qu <= k::EPS_GEOM) {
        *lam = 0.0f;
        *C = A;
        return;
    }
    const float t = dot(d, u);
    float l;
    if (!(t >= 0.0f)) l = 0.0f;
    else if (!(t <= qu)) l = 1.0f;
    else l = t / qu;
    *lam = l;
    *C = add(A, mul(l, u));
}

// 单点（测试点 p、半径 rp）对一条扩展碰撞体。命中返回 true 并写出 Δp
// plane_R：非空时取代绑定平面的 R = r_p + radius_a
bool point_eval(const uint8_t* r, uint32_t kind, const Geo& g, V3 p, float rp, V3* dp, const float* plane_R = nullptr) {
    const float ra = rdf(r, O_RA);
    switch (kind) {
        case 1: {  // 锥形胶囊
            V3 C;
            float lam;
            axis_nearest(p, g.A, g.B, &C, &lam);
            float rc;
            if (len2(sub(g.B, g.A)) <= k::EPS_GEOM) rc = ra;
            else rc = ra + ((rdf(r, O_RB) - ra) * lam);
            const float R = rp + rc;
            const V3 w = sub(p, C);
            const float q = len2(w);
            if (q > k::EPS_GEOM && q < (R * R)) {
                const float s = (R / sqrt_f32(q)) - 1.0f;
                *dp = mul(s, w);
                return true;
            }
            return false;
        }
        case 2:
        case 3: {  // 内含球体 / 内含胶囊
            V3 C = g.A;
            if (kind == 3u) {
                float lam;
                axis_nearest(p, g.A, g.B, &C, &lam);
            }
            float Rin = ra - rp;
            if (!(Rin >= 0.0f)) Rin = 0.0f;
            const V3 d = sub(p, C);
            const float q = len2(d);
            if (q > (Rin * Rin) && q > k::EPS_GEOM) {
                const float s = (Rin / sqrt_f32(q)) - 1.0f;
                *dp = mul(s, d);
                return true;
            }
            return false;
        }
        default: {  // 绑定平面
            const float R = plane_R ? *plane_R : (rp + ra);
            const float h = (dot(p, g.n) - dot(g.A, g.n)) - R;
            if (h < 0.0f) {
                *dp = neg(mul(g.n, h));
                return true;
            }
            return false;
        }
    }
}

// 锥形胶囊线段碰撞（对齐全部退化分支，补出 λ）
struct SegProj {
    V3 Y;
    float p;
    float q;
};
inline SegProj seg_proj(V3 P, V3 X0, V3 dir_hat, float len) {
    const V3 w = sub(P, X0);
    const float p = clamp(dot(w, dir_hat), 0.0f, len);
    const V3 Y = add(X0, mul(p, dir_hat));
    const float q = len2(sub(P, Y));
    return SegProj{Y, p, q};
}

// 档案 2 下近平行判据只判 |Δ| > ε_U（不再用 q_c）；档案 1 不变
bool seg_cone(const uint8_t* r, const Geo& g, V3 S0, V3 S1, float rseg, float* t_out, V3* dp, bool p2) {
    const float ra = rdf(r, O_RA), rb = rdf(r, O_RB);
    const V3 A = g.A, B = g.B;
    const V3 a = sub(S1, S0);
    const float qa = len2(a);
    const V3 b = sub(B, A);
    const float qb = len2(b);
    if (qb <= k::EPS_GEOM) {  // 碰撞体轴退化：降级为球体 (A, r_a)，
        float t;
        V3 Q;
        if (qa <= k::EPS_GEOM) {
            t = 1.0f;
            Q = S1;
        } else {
            const V3 w = sub(A, S0);
            t = clamp(dot(w, a) / qa, 0.0f, 1.0f);
            Q = add(S0, mul(t, a));
        }
        *t_out = t;
        return point_sphere(Q, A, rseg + ra, dp);
    }
    if (qa <= k::EPS_GEOM) {  // 骨段退化：t = 1.0f，以 S1 作测试点
        *t_out = 1.0f;
        return point_eval(r, 1u, g, S1, rseg, dp);
    }
    const float La = sqrt_f32(qa);
    const V3 ah = mul(1.0f / La, a);
    const float Lb = sqrt_f32(qb);
    const V3 bh = mul(1.0f / Lb, b);
    const V3 c = V3{(a.y * b.z) - (a.z * b.y), (a.z * b.x) - (a.x * b.z), (a.x * b.y) - (a.y * b.x)};
    const float qc = len2(c);
    const float d = dot(ah, bh);
    const float Delta = 1.0f - (d * d);
    V3 Q, C;
    float t, lam;
    if ((p2 || qc > k::EPS_GEOM) && coll_fabs(Delta) > k::EPS_GEOM) {
        const V3 r0 = sub(S0, A);
        const float ea = dot(r0, ah);
        const float eb = dot(r0, bh);
        const float s_unc = ((d * eb) - ea) / Delta;
        const float u_unc = (eb - (d * ea)) / Delta;
        float s, u, u_tmp;
        if (!(s_unc >= 0.0f)) {
            s = 0.0f;
            u_tmp = eb;
        } else if (!(s_unc <= La)) {
            s = La;
            u_tmp = eb + (d * La);
        } else {
            s = s_unc;
            u_tmp = u_unc;
        }
        if (!(u_tmp >= 0.0f)) {
            u = 0.0f;
            s = clamp(-ea, 0.0f, La);
        } else if (!(u_tmp <= Lb)) {
            u = Lb;
            s = clamp((d * Lb) - ea, 0.0f, La);
        } else {
            u = u_tmp;
        }
        t = clamp(s / La, 0.0f, 1.0f);
        Q = add(S0, mul(s, ah));
        C = add(A, mul(u, bh));
        lam = clamp(u / Lb, 0.0f, 1.0f);
    } else {
        // 近平行四端点回退：候选 0..3，严格小于才替换；候选 2、3 的 λ 取 0.0f、1.0f
        const SegProj p0 = seg_proj(S0, A, bh, Lb);
        const SegProj p1 = seg_proj(S1, A, bh, Lb);
        const SegProj p2 = seg_proj(A, S0, ah, La);
        const SegProj p3 = seg_proj(B, S0, ah, La);
        const V3 Qk[4] = {S0, S1, p2.Y, p3.Y};
        const V3 Ck[4] = {p0.Y, p1.Y, A, B};
        const float qk[4] = {p0.q, p1.q, p2.q, p3.q};
        const float tk[4] = {0.0f, 1.0f, clamp(p2.p / La, 0.0f, 1.0f), clamp(p3.p / La, 0.0f, 1.0f)};
        const float lk[4] = {clamp(p0.p / Lb, 0.0f, 1.0f), clamp(p1.p / Lb, 0.0f, 1.0f), 0.0f, 1.0f};
        int m = 0;
        for (int j = 1; j <= 3; ++j)
            if (qk[j] < qk[m]) m = j;
        Q = Qk[m];
        C = Ck[m];
        t = tk[m];
        lam = lk[m];
    }
    *t_out = t;
    const float rc = ra + ((rb - ra) * lam);
    return point_sphere(Q, C, rseg + rc, dp);
}

// ---------------------------------------------------------------- 接触记录（版本 2 起每节点 7 个 float）
template <uint32_t V>
constexpr uint32_t kCR = V >= 2u ? 28u : 20u;
template <uint32_t V>
inline float* rec_ptr(HookCtx& ctx, uint32_t g) { return reinterpret_cast<float*>(ctx.ext_state + kCR<V> * g); }

template <uint32_t V>
inline void contact_set(HookCtx& ctx, uint32_t g, V3 n, float mu_t) {
    float f[5] = {1.0f, n.x, n.y, n.z, mu_t};
    std::memcpy(ctx.ext_state + kCR<V> * g, f, 20);
}
// 其余形状：c = Δp，q_c > ε 时才写
template <uint32_t V>
inline void contact_from_dp(HookCtx& ctx, uint32_t g, V3 c, float mu_t) {
    const float qc = len2(c);
    if (qc > k::EPS_GEOM) {
        const float s = 1.0f / sqrt_f32(qc);
        contact_set<V>(ctx, g, mul(s, c), mu_t);
    }
}
// 命中后的接触记录写入（kind == 4 绕过 q_c 门限，直接写 n_w）
template <uint32_t V>
inline void contact_hit(HookCtx& ctx, uint32_t g, uint32_t kind, const Geo& geo, V3 dp, float mu_t) {
    if (kind == 4u) contact_set<V>(ctx, g, geo.n, mu_t);
    else contact_from_dp<V>(ctx, g, dp, mu_t);
}
// 命中本链保持记录所指平面时写 keep_hit、keep_support
template <uint32_t V>
inline void keep_set(HookCtx& ctx, uint32_t g, float R) {
    const float f[2] = {1.0f, R};
    std::memcpy(ctx.ext_state + kCR<V> * g + 20u, f, 8);
}

// 本链保持记录（chain 严格升序）：返回记录指针，无则 nullptr
template <uint32_t V>
const uint8_t* keep_of(const uint8_t* P, uint32_t c) {
    if (V < 2u) return nullptr;
    const uint32_t Mk = keep_count(P, V), ko = keep_off(P);
    uint32_t lo = 0, hi = Mk;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (rdu(P + ko + 12u * mid, 0) < c) lo = mid + 1;
        else hi = mid;
    }
    return (lo < Mk && rdu(P + ko + 12u * lo, 0) == c) ? P + ko + 12u * lo : nullptr;
}
// 截面记录（(chain, node) 严格升序）：无则 nullptr
template <uint32_t V>
const uint8_t* section_of(const uint8_t* P, uint32_t c, uint32_t node) {
    if (V < 3u) return nullptr;
    const uint32_t Ss = section_count(P, V), so = sec_off(P, V);
    uint32_t lo = 0, hi = Ss;
    auto less = [&](uint32_t m) {
        const uint32_t cc = rdu(P + so + 16u * m, 0), nn = rdu(P + so + 16u * m, 4);
        return cc < c || (cc == c && nn < node);
    };
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (less(mid)) lo = mid + 1;
        else hi = mid;
    }
    if (lo < Ss && rdu(P + so + 16u * lo, 0) == c && rdu(P + so + 16u * lo, 4) == node) return P + so + 16u * lo;
    return nullptr;
}
// 绑定平面的合成支撑。sec 为空时为 R = r_p + radius_a
inline float plane_support_m(const M4& Mu, const uint8_t* sec, float rp, float ra, V3 n_w) {
    const V3 X{Mu.m[0], Mu.m[4], Mu.m[8]}, Z{Mu.m[2], Mu.m[6], Mu.m[10]};
    const float nx = dot(n_w, X), nz = dot(n_w, Z);
    const float ax = rdf(sec, 8), az = rdf(sec, 12);
    const float sx = ax * nx, sz = az * nz;
    const float s_sec = sqrt_f32((sx * sx) + (sz * sz));
    return ra + ((rp >= s_sec) ? rp : s_sec);
}
inline float plane_support(const MiyuraInstance* inst, const uint8_t* state, uint32_t c, uint32_t node, const uint8_t* sec,
                           float rp, float ra, V3 n_w) {
    if (sec == nullptr) return rp + ra;
    const StateView S = make_state_view(inst->layout, const_cast<uint8_t*>(state));
    const M4& Mu = S.mat_u[inst->model.chains[c].flat + node];  // 节点 i 最近一次阶段 E 写出的无缩放矩阵
    return plane_support_m(Mu, sec, rp, ra, n_w);
}

// colliders[] 按 chain 非降序：定位链 c 的首条记录下标
uint32_t first_of_chain(const uint8_t* P, uint32_t K, uint32_t c) {
    uint32_t lo = 0, hi = K;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (rdu(P + kHdr + kRec * mid, O_CHAIN) < c) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

// ---------------------------------------------------------------- C-内联
template <uint32_t V>
void c_inline(HookCtx& ctx, uint32_t K) {
    CInlineView* v = static_cast<CInlineView*>(ctx.point_data);
    if (v == nullptr || !(v->dt_eff > 0.0f)) return;
    const MiyuraChainFrameControl* cc = v->control;
    if (cc->skip_static_collision != 0) return;  // 视同静态碰撞体
    const Model& m = ctx.inst->model;
    const uint32_t gidx = m.chains[v->chain].node_first + v->node - 1u;
    const uint8_t* P = ctx.params;
    for (uint32_t k = first_of_chain(P, K, v->chain); k < K; ++k) {
        const uint8_t* r = P + kHdr + kRec * k;
        if (rdu(r, O_CHAIN) != v->chain) break;
        const uint32_t flags = rdu(r, O_FLAGS);
        if ((flags & 2u) != 0u && cc->enable_secondary_env != 1) continue;
        const uint32_t kind = rdu(r, O_KIND);
        const Geo g = world_geo(ctx.inst, r, kind);
        V3 dp{};
        float Rp = 0.0f;
        const float* Rpp = nullptr;
        if (V >= 3u && kind == 4u) {
            const uint8_t* sec = section_of<V>(P, v->chain, v->node);
            if (sec) {
                Rp = plane_support(ctx.inst, ctx.state, v->chain, v->node, sec, v->radius, rdf(r, O_RA), g.n);
                Rpp = &Rp;
            }
        }
        if (!point_eval(r, kind, g, *v->p, v->radius, &dp, Rpp)) continue;
        *v->p = add(*v->p, dp);
        *v->hit_count = *v->hit_count + 1.0f;
        {
            const float mu_c = rdf(r, O_FRIC);
            if (mu_c < *v->friction) *v->friction = mu_c;  // 末段比较式
        }
        contact_hit<V>(ctx, gidx, kind, g, dp, rdf(r, O_TFRIC));
        if (V >= 2u && kind == 4u) {
            const uint8_t* kp = keep_of<V>(P, v->chain);
            if (kp && rdu(kp, 4) == k) keep_set<V>(ctx, gidx, Rpp ? Rp : (v->radius + rdf(r, O_RA)));
        }
    }
}

// ---------------------------------------------------------------- D-内联
template <uint32_t V>
void d_inline(HookCtx& ctx, uint32_t K) {
    DInlineView* v = static_cast<DInlineView*>(ctx.point_data);
    if (v == nullptr || !(v->dt_eff > 0.0f)) return;
    if (v->seg_chain != v->chain) return;  // 仅自身骨段
    const MiyuraChainFrameControl* cc = v->control;
    if (cc->skip_static_collision != 0) return;
    const Model& m = ctx.inst->model;
    const uint32_t g_far = m.chains[v->chain].node_first + v->seg_node - 1u;
    const uint32_t g_near = g_far - 1u;  // lock_start 为假时 seg_node >= 2
    const uint8_t* P = ctx.params;
    for (uint32_t k = first_of_chain(P, K, v->chain); k < K; ++k) {
        const uint8_t* r = P + kHdr + kRec * k;
        if (rdu(r, O_CHAIN) != v->chain) break;
        const uint32_t flags = rdu(r, O_FLAGS);
        if ((flags & 1u) == 0u) continue;
        if ((flags & 2u) != 0u && cc->enable_secondary_env != 1) continue;
        const uint32_t kind = rdu(r, O_KIND);
        const float fr = rdf(r, O_FRIC), tf = rdf(r, O_TFRIC);
        const Geo g = world_geo(ctx.inst, r, kind);
        if (kind == 1u) {
            float t = 0.0f;
            V3 dp{};
            if (!seg_cone(r, g, *v->S0, *v->S1, v->radius, &t, &dp,
                          ctx.inst->profile_version == MIYURA_PROFILE_VERSION_2))
                continue;
            if (v->lock_start) {
                *v->S1 = add(*v->S1, dp);
            } else {
                *v->S0 = add(*v->S0, mul((1.0f - t), dp));
                *v->S1 = add(*v->S1, mul(t, dp));
            }
            *v->hit_far = *v->hit_far + 1.0f;
            if (fr < *v->mu_far) *v->mu_far = fr;
            contact_hit<V>(ctx, g_far, kind, g, dp, tf);
            if (!v->lock_start) {
                *v->hit_near = *v->hit_near + 1.0f;
                if (fr < *v->mu_near) *v->mu_near = fr;
                contact_hit<V>(ctx, g_near, kind, g, dp, tf);
            }
        } else {
            V3 dp{};
            // 绑定平面按端点所属节点的截面求支撑；命中保持平面写 keep 记录
            const bool keep_plane = V >= 2u && kind == 4u && [&] {
                const uint8_t* kp = keep_of<V>(P, v->chain);
                return kp != nullptr && rdu(kp, 4) == k;
            }();
            auto plane_R = [&](uint32_t node, float* out) -> const float* {
                if (!(V >= 3u && kind == 4u)) return nullptr;
                const uint8_t* sec = section_of<V>(P, v->chain, node);
                if (!sec) return nullptr;
                *out = plane_support(ctx.inst, ctx.state, v->chain, node, sec, v->radius, rdf(r, O_RA), g.n);
                return out;
            };
            float Rf = 0.0f, Rn = 0.0f;
            const float* Rfp = plane_R(v->seg_node, &Rf);
            if (point_eval(r, kind, g, *v->S1, v->radius, &dp, Rfp)) {  // 先 S1
                *v->S1 = add(*v->S1, dp);
                *v->hit_far = *v->hit_far + 1.0f;
                if (fr < *v->mu_far) *v->mu_far = fr;
                contact_hit<V>(ctx, g_far, kind, g, dp, tf);
                if (keep_plane) keep_set<V>(ctx, g_far, Rfp ? Rf : (v->radius + rdf(r, O_RA)));
            }
            const float* Rnp = v->lock_start ? nullptr : plane_R(v->seg_node - 1u, &Rn);
            if (!v->lock_start && point_eval(r, kind, g, *v->S0, v->radius, &dp, Rnp)) {
                *v->S0 = add(*v->S0, dp);
                *v->hit_near = *v->hit_near + 1.0f;
                if (fr < *v->mu_near) *v->mu_near = fr;
                contact_hit<V>(ctx, g_near, kind, g, dp, tf);
                if (keep_plane) keep_set<V>(ctx, g_near, Rnp ? Rn : (v->radius + rdf(r, O_RA)));
            }
        }
    }
}

// ---------------------------------------------------------------- 版本 2：绑定平面的世界参考点与法向（本子步骨骼矩阵）
template <uint32_t V>
const uint8_t* keep_plane_rec(const uint8_t* P, const uint8_t* kp) {
    return P + kHdr + kRec * rdu(kp, 4);
}

// ---------------------------------------------------------------- 几何保持的方向改选（复核未改：G2 例外第 1、2 种）
// 输入：axis、第 3 步结果 (θ0,c, θ1,c)、静态盒形区间、局部平面法向 n_l、门限 τ。返回 true 时 theta_out 为改选后的角度。
bool geom_keep_select(uint8_t axis, const float th_c[2], const float bmin[2], const float bmax[2], V3 nl, float tau,
                      float theta_out[2], const H2View* guard = nullptr) {
    auto u_of = [axis](float t0, float t1) {
        const float c0 = cos_f32(t0), s0 = sin_f32(t0), c1 = cos_f32(t1), s1 = sin_f32(t1);
        if (axis == 0) return V3{c0 * c1, c0 * s1, -s0};
        return V3{c0 * c1, s1, (-s0) * c1};
    };
    auto eta = [&](float t0, float t1) { return dot(u_of(t0, t1), nl); };
    // 第 3 步：触发判定
    if (eta(th_c[0], th_c[1]) >= tau) return false;
    // 第 4 步：角盒内搜索
    const float kElev = 1.57079637f, kAzim = 3.14159274f;
    float lo_k[2], hi_k[2];
    bool single[2];
    for (int kk = 0; kk < 2; ++kk) {
        const bool elev = (axis == 0) ? (kk == 0) : (kk == 1);
        const float l = elev ? -kElev : -kAzim, u = elev ? kElev : kAzim;
        lo_k[kk] = (bmin[kk] > l) ? bmin[kk] : l;
        hi_k[kk] = (bmax[kk] < u) ? bmax[kk] : u;
        single[kk] = !(lo_k[kk] <= hi_k[kk]);
        if (single[kk]) lo_k[kk] = hi_k[kk] = th_c[kk];
    }
    auto best = [&](float phi, int kk, auto f) {
        if (phi >= lo_k[kk] && phi <= hi_k[kk]) return phi;
        const float flo = f(lo_k[kk]), fhi = f(hi_k[kk]);
        return (fhi > flo) ? hi_k[kk] : lo_k[kk];
    };
    float ts[2];
    if (axis == 0) {
        auto f1 = [&](float t) { return (nl.x * cos_f32(t)) + (nl.y * sin_f32(t)); };
        ts[1] = best(atan2_f32(nl.y, nl.x), 1, f1);
        const float gs = f1(ts[1]);
        auto f0 = [&](float t) { return (gs * cos_f32(t)) - (nl.z * sin_f32(t)); };
        ts[0] = best(atan2_f32(-nl.z, gs), 0, f0);
    } else {
        auto f0 = [&](float t) { return (nl.x * cos_f32(t)) - (nl.z * sin_f32(t)); };
        ts[0] = best(atan2_f32(-nl.z, nl.x), 0, f0);
        const float hs = f0(ts[0]);
        auto f1 = [&](float t) { return (hs * cos_f32(t)) + (nl.y * sin_f32(t)); };
        ts[1] = best(atan2_f32(nl.y, hs), 1, f1);
    }
    if (eta(ts[0], ts[1]) >= tau) {
        float lo = 0.0f, hi = 1.0f;
        auto at = [&](float m, int kk) { return th_c[kk] + (m * (ts[kk] - th_c[kk])); };
        // BODY_GUARD 且 θ* 不穿身体时，二分谓词加上 ¬bpen
        const bool g = guard != nullptr && guard->body_pen != nullptr && !guard->body_pen(guard->core, ts[0], ts[1]);
        for (int it = 0; it < 24; ++it) {
            const float m = (lo + hi) * 0.5f;
            const float a0 = at(m, 0), a1 = at(m, 1);
            if (eta(a0, a1) >= tau && (!g || !guard->body_pen(guard->core, a0, a1))) hi = m;
            else lo = m;
        }
        if (hi == 1.0f) {  // θ^hi 在 hi == 1.0f 时即 θ*
            theta_out[0] = ts[0];
            theta_out[1] = ts[1];
        } else {
            theta_out[0] = at(hi, 0);
            theta_out[1] = at(hi, 1);
        }
        return true;
    }
    V3 dir;
    if (tau <= 1.0f) {  // 第 5 步：放宽角盒
        V3 u0 = u_of(th_c[0], th_c[1]);
        V3 w = sub(u0, mul(dot(u0, nl), nl));
        if (len2(w) <= 1e-6f) {
            u0 = V3{0.0f, 1.0f, 0.0f};
            w = sub(u0, mul(dot(u0, nl), nl));
            if (len2(w) <= 1e-6f) {
                u0 = V3{0.0f, 0.0f, 1.0f};
                w = sub(u0, mul(dot(u0, nl), nl));
            }
        }
        const V3 wh = mul(1.0f / sqrt_f32(len2(w)), w);
        dir = add(mul(tau, nl), mul(sqrt_f32(1.0f - (tau * tau)), wh));
    } else {  // 第 6 步：平面不可达，取平面法向
        dir = nl;
    }
    aim_decompose(dir, axis, &theta_out[0], &theta_out[1]);
    return true;
}

// ---------------------------------------------------------------- H2（几何保持；第 (1) 步记录 p^E0）
template <uint32_t V>
void h2_hook(HookCtx& ctx) {
    H2View* hv = static_cast<H2View*>(ctx.point_data);
    const uint8_t* kp = keep_of<V>(ctx.params, hv->chain);
    if (kp == nullptr) return;
    const uint32_t flags = rdu(kp, 8);
    if (flags == 0u) return;
    const Model& m = ctx.inst->model;
    const ChainParam& ch = m.chains[hv->chain];
    if ((flags & kKeepVel) != 0u && hv->node == 1u && ctx.scratch != nullptr) {
        for (uint32_t i = 1; i < ch.N; ++i)
            std::memcpy(ctx.scratch + 12u * (ch.node_first + i - 1u), &hv->p[i], 12);
    }
    const uint32_t gidx = ch.node_first + hv->node - 1u;
    uint32_t* fv = (V >= 4u && ctx.scratch != nullptr)
                       ? reinterpret_cast<uint32_t*>(ctx.scratch + 12ull * m.total_nonroot) + gidx
                       : nullptr;
    if (fv) *fv = 0u;  // 本节点本步的 h2_forced 标记
    if ((flags & kKeepGeom) == 0u) return;
    const float* rp = rec_ptr<V>(ctx, gidx);
    const uint8_t* r = keep_plane_rec<V>(ctx.params, kp);
    const Geo g = world_geo(ctx.inst, r, 4u);
    float s;
    if (rp[5] == 1.0f) {  // keep_hit_i
        s = rp[6];
    } else if (V >= 4u && (flags & kKeepPostHinge) != 0u) {  // 不依赖接触记录，R_i 按
        const float r_p = m.node(hv->chain, hv->node).r;
        const uint8_t* sec = section_of<V>(ctx.params, hv->chain, hv->node);
        s = sec ? plane_support(ctx.inst, ctx.state, hv->chain, hv->node, sec, r_p, rdf(r, O_RA), g.n)
                : (r_p + rdf(r, O_RA));
    } else {
        return;
    }
    const V3 P{hv->m_cur->m[3], hv->m_cur->m[7], hv->m_cur->m[11]};
    const V3 nl = inverse_vector(*hv->m_cur, g.n);
    const float tau = ((dot(g.A, g.n) + s) - dot(P, g.n)) / hv->L_out;
    float th[2];
    const H2View* guard = (V >= 4u && (flags & kKeepBodyGuard) != 0u) ? hv : nullptr;
    if (!geom_keep_select(hv->axis, hv->theta, hv->box_min, hv->box_max, nl, tau, th, guard)) return;
    hv->theta[0] = th[0];
    hv->theta[1] = th[1];
    hv->forced = true;
    if (fv) *fv = 1u;
}

// 第 (2) 步：V1 中、之前，按法向位移门限清掉法向速度分量
template <uint32_t V>
void vel_history(HookCtx& ctx, V1View& v, const float* rp, uint32_t g) {
    if (!(v.dt_eff > 0.0f) || !(rp[5] == 1.0f) || ctx.scratch == nullptr) return;
    const uint8_t* kp = keep_of<V>(ctx.params, v.chain);
    if (kp == nullptr || (rdu(kp, 8) & kKeepVel) == 0u) return;
    const Model& m = ctx.inst->model;
    const StateView S = make_state_view(ctx.inst->layout, ctx.state);
    const Geo gp = world_geo(ctx.inst, keep_plane_rec<V>(ctx.params, kp), 4u);
    V3 pe0;
    std::memcpy(&pe0, ctx.scratch + 12u * g, 12);
    const float delta = dot(sub(S.p[m.chains[v.chain].flat + v.node], pe0), gp.n);
    float T = 0.01f * (v.scale_x * m.node(v.chain, v.node).L);
    if (T < 1e-4f) T = 1e-4f;
    if (coll_fabs(delta) > T) {
        const float vn = dot(*v.v, gp.n);
        *v.v = V3{v.v->x - (vn * gp.n.x), v.v->y - (vn * gp.n.y), v.v->z - (vn * gp.n.z)};
    }
}

// ---------------------------------------------------------------- V1
template <uint32_t V>
void v1_hook(HookCtx& ctx) {
    V1View* v = static_cast<V1View*>(ctx.point_data);
    if (v == nullptr) return;
    const Model& m = ctx.inst->model;
    const uint32_t g = m.chains[v->chain].node_first + v->node - 1u;
    float* rp = rec_ptr<V>(ctx, g);
    if (V >= 2u) vel_history<V>(ctx, *v, rp, g);  // 之前
    if (V >= 4u && v->dt_eff > 0.0f && ctx.scratch != nullptr) {  // FINAL_VEL_CLAMP
        const uint8_t* kp = keep_of<V>(ctx.params, v->chain);
        const uint32_t* fv = reinterpret_cast<const uint32_t*>(ctx.scratch + 12ull * m.total_nonroot) + g;
        if (kp != nullptr && (rdu(kp, 8) & kKeepFinalVel) != 0u && *fv != 0u) {
            const Geo gp = world_geo(ctx.inst, keep_plane_rec<V>(ctx.params, kp), 4u);
            const float vn = dot(*v->v, gp.n);
            if (vn < 0.0f) *v->v = V3{v->v->x - (vn * gp.n.x), v->v->y - (vn * gp.n.y), v->v->z - (vn * gp.n.z)};
        }
    }
    float f[5];
    std::memcpy(f, rp, 20);
    if (!(f[0] > 0.0f)) return;  // has_contact == 0.0f：零运算、零写入
    const float mu_t = f[4];
    if (mu_t > 0.0f) {
        const V3 n{f[1], f[2], f[3]};
        const V3 vi = *v->v;
        const float vn = dot(vi, n);
        const V3 vnv{vn * n.x, vn * n.y, vn * n.z};
        const V3 vt = sub(vi, vnv);
        *v->v = add(vnv, mul(vt, 1.0f - mu_t));
    }
    const float z[7] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
    std::memcpy(rp, z, kCR<V>);  // 版本 2 起 7 个 float 一并复位
}

template <uint32_t V>
void x4_hook(Point pt, HookCtx& ctx) {
    const uint32_t K = rdu(ctx.params, 4);
    if (K == 0u) return;  // 中性参数：零运算
    switch (pt) {
        case PT_C_INLINE: c_inline<V>(ctx, K); break;
        case PT_D_INLINE: d_inline<V>(ctx, K); break;
        case PT_V1: v1_hook<V>(ctx); break;
        case PT_H2:
            if (V >= 2u) h2_hook<V>(ctx);
            break;
        default: break;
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

// 族 5：本链有 X4 碰撞体记录时，对每个非根节点以点方程（含其门限与截面支撑）求位移模长（只读）
template <uint32_t V>
bool x4_diag(const DiagView& v, float* mx, uint32_t* nd) {
    if (!(v.dt_eff > 0.0f) || v.control->skip_static_collision != 0) return false;
    const uint8_t* P = v.params;
    const uint32_t K = rdu(P, 4);
    const uint32_t c = v.chain;
    const Model& m = v.inst->model;
    const ChainParam& ch = m.chains[c];
    const StateView S = make_state_view(v.inst->layout, v.state);
    const uint32_t k0 = first_of_chain(P, K, c);
    DBest b;
    for (uint32_t i = 1; i < ch.N; ++i) {
        const V3 p = S.p[ch.flat + i];
        const float rp = m.node(c, i).r;
        bool app = false;
        float val = 0.0f;
        for (uint32_t k = k0; k < K; ++k) {
            const uint8_t* r = P + kHdr + kRec * k;
            if (rdu(r, O_CHAIN) != c) break;
            if ((rdu(r, O_FLAGS) & 2u) != 0u && v.control->enable_secondary_env != 1) continue;
            const uint32_t kind = rdu(r, O_KIND);
            const Geo g = world_geo(v.inst, r, kind);
            float Rp = 0.0f;
            const float* Rpp = nullptr;
            if (V >= 3u && kind == 4u) {
                const uint8_t* sec = section_of<V>(P, c, i);
                if (sec) {
                    // 族 5：截面标架取本子步冻结值
                    Rp = plane_support_m(v.sec_frame[i], sec, rp, rdf(r, O_RA), g.n);
                    Rpp = &Rp;
                }
            }
            app = true;
            V3 dp{};
            if (point_eval(r, kind, g, p, rp, &dp, Rpp)) {
                const float dd = sqrt_f32(len2(dp));
                if (dd > val) val = dd;
            }
        }
        if (app) b.put(val, i);
    }
    return b.out(mx, nd);
}

template <uint32_t V>
ExtDescriptor make_x4() {
    ExtDescriptor d{};
    d.id = 4;
    d.version = V;
    d.intro_minor = V == 1u ? 1u : W7D_INTRO_MINOR;
    d.profile_mask = 3u;  // 适用档案 {1, 2}
    d.state_class = StateClass::S;
    d.point_mask = (1u << PT_C_INLINE) | (1u << PT_D_INLINE) | (1u << PT_V1) | (V >= 2u ? (1u << PT_H2) : 0u);
    d.whole_instance_mask = 0;
    d.table_order[PT_C_INLINE] = 1;
    d.table_order[PT_D_INLINE] = 1;
    d.table_order[PT_V1] = 1;
    if (V >= 2u) d.table_order[PT_H2] = 1;
    d.validate_params = x4_validate<V>;
    d.state_bytes = x4_state_bytes<V>;
    d.topology_bytes = x4_topo_bytes<V>;
    d.write_topology = x4_write_topo<V>;
    d.validate_frame = nullptr;
    d.init_state = nullptr;
    d.check_loaded_state = x4_check_loaded;
    d.hook = x4_hook<V>;
    d.collision_bones = x4_collision_bones;
    d.on_initial_pose = nullptr;
    d.scratch_bytes = V >= 4u ? x4_scratch_bytes_v4 : (V >= 2u ? x4_scratch_bytes : nullptr);
    if (V >= 4u) d.intro_minor = 3;
    d.diag_family = 5;
    d.diag_residual = x4_diag<V>;
    return d;
}
const ExtDescriptor kX4 = make_x4<1>();
const ExtDescriptor kX4v2 = make_x4<2>();
const ExtDescriptor kX4v3 = make_x4<3>();
const ExtDescriptor kX4v4 = make_x4<4>();

}  // namespace

const ExtDescriptor* x4_descriptor() { return &kX4; }

bool x4_geom_keep_select(uint8_t axis, const float th_c[2], const float bmin[2], const float bmax[2], V3 nl, float tau,
                         float theta_out[2]) {
    return geom_keep_select(axis, th_c, bmin, bmax, nl, tau, theta_out);
}

// 同编号后续版本（X4 版本 2 于、版本 3 于引入）
const ExtDescriptor* extra_version(uint32_t extension_id, uint32_t version) {
    if (extension_id == 4u && version == 2u) return &kX4v2;
    if (extension_id == 4u && version == 3u) return &kX4v3;
    if (extension_id == 4u && version == 4u) return &kX4v4;
    if (extension_id == 7u && version == 2u) return x7_v2_descriptor();
    return nullptr;
}

}  // namespace ext
}  // namespace miyura
