// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, collider_count, 0, 0 } + collider_count 条 60 字节记录
//   { chain, kind, bone_id_a, bone_id_b, point_a[3], point_b[3], radius_a, radius_b, friction, tangential_friction, flags }。
// 原语来自宿主（miyura_rig_set_x4_prims，存于 hostin_x24.h），按与普通原语相同的链组 / 掩码 / 所附骨规则为每链选择
// （不做每链 63 个的截断：X4 没有该限制），记录按模型链号非降序、同链按宿主原语下标。
// friction / tangential_friction 由链的预设 extensions.x4 给出（中性值 1.0 与 0.0）。核心骨骼 id 经 ctx.bone_id。
// 版本 2：预设 extensions.x4.geom_keep / vel_history（整数 0 / 1，中性 0）打开本链的保持。
//   保持开且本链恰选中 1 个绑定平面（kind 4）时发一条 12 字节保持记录 { chain, collider, flags }（flags 位 0 GEOM_KEEP、
//   位 1 VEL_HISTORY）；选中多于 1 个平面报 CODE_X4_KEEP_AMBIGUOUS_PLANE；选中 0 个不发记录。保持记录数 > 0 才写版本 2，
//   否则仍写版本 1（状态块布局、摘要与快照包头不变）。
// 版本 3 / 4：逐节点曲线 section_ax / section_az（[+0, 1e6]，中性 0）
//   给出节点椭圆截面——任一节点两者之一非零即写该节点的 16 字节截面记录 { chain, node, a_x, a_z }（(chain, node) 升序，写在保持
//   记录之后，固定头 reserved1 = section_count）；构建位 AUTO_X4_SECTION 开且预设未写截面时，对有保持记录的链取蒙皮推导值
//   （ChainTopo::section_ax / az，钳位 [0, 3 r_i]）。保持位 post_hinge_geom / body_guard / final_vel_clamp（0 / 1）写记录 flags
//   位 2..4，须与 geom_keep 同开（否则 CODE_OUT_OF_RANGE，对应核心 0x0065）。版本按实际特性取最小：位 2..4 -> 4；有截面 -> 3；
//   有保持 -> 2；否则 1。GEOM_KEEP 与列入 X7 第 2 版链表的同一链冲突，报 CODE_X4_KEEP_X7_CONFLICT；本库在有 geom_keep
//   时总写 X7 第 2 版，故不同链共存。
#include <cstring>

#include "hostin_x24.h"
#include "rigext.h"
#include "rigmodel.h"
#include "miyura/miyura.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16, kRec = 60, kKeepRec = 12, kSecRec = 16;
constexpr uint32_t kKeepGeom = 1u, kKeepVel = 2u, kKeepPost = 4u, kKeepBody = 8u, kKeepFinalVel = 16u;
constexpr uint32_t F_GEOM = 2, F_VEL = 3, F_POST = 4, F_BODY = 5, F_FVEL = 6, F_SAX = 7, F_SAZ = 8, F_COUNT = 9;

const ExtFieldDesc kFields[F_COUNT] = {
    {"friction", ExtFieldKind::ChainValue, 1, false, true, false, 0.0f, 0.0f, true, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X4：扩展碰撞体法向摩擦系数（同动态碰撞体 mu），>= +0；节点 mu 取与其的较小值"},
    {"tangential_friction", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1.0f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X4：表面切向摩擦衰减，[+0, 1]；0 = 无切向衰减"},
    {"geom_keep", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, false,
     "X4 第 2 版：1 = 本链绑定平面几何保持（阶段 E 平面优先于盒形铰链）；需恰好选中 1 个绑定平面；与 X7 互斥；0 与 1 互切须重建会话"},
    {"vel_history", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, false,
     "X4 第 2 版：1 = 被绑定平面推出时清掉法向速度；需恰好选中 1 个绑定平面；0 与 1 互切须重建会话"},
    {"post_hinge_geom", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, false, "X4 第 4 版：1 = 铰链夹紧后无条件做平面几何保持；须与 geom_keep 同开"},
    {"body_guard", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 5, false, "X4 第 4 版：1 = 几何保持可兼得时避开身体静态体（平面优先）；须与 geom_keep 同开"},
    {"final_vel_clamp", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 1.0f, false, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, false, "X4 第 4 版：1 = 几何保持写回后清掉朝平面内的法向速度；须与 geom_keep 同开"},
    {"section_ax", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1e6f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 7, false, "X4 第 3 版：节点椭圆截面沿节点 X 轴的半轴（米，逐节点），[+0, 1e6]；0 = 无截面"},
    {"section_az", ExtFieldKind::NodeCurve, 1, false, true, true, 0.0f, 1e6f, true, {0.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 8, false, "X4 第 3 版：节点椭圆截面沿节点 Z 轴的半轴（米，逐节点），[+0, 1e6]；0 = 无截面"},
};

uint32_t keep_flags_of(const ExtBuildCtx& c, uint32_t mi) {
    auto on = [&](uint32_t f) {
        const ExtFieldValue* v = c.chain_field(mi, kExtX4, f);
        return v && v->v[0] != 0.0f;
    };
    return (on(F_GEOM) ? kKeepGeom : 0u) | (on(F_VEL) ? kKeepVel : 0u) | (on(F_POST) ? kKeepPost : 0u) |
           (on(F_BODY) ? kKeepBody : 0u) | (on(F_FVEL) ? kKeepFinalVel : 0u);
}

Error chain_error(const ExtBuildCtx& c, uint32_t mi, uint32_t code, const char* field) {
    Error err;
    err.code = code;
    err.object_kind = OBJ_CHAIN;
    const uint32_t sc = c.chains[mi].src_chain;
    err.chain_index = static_cast<int32_t>(sc);
    err.object_index = err.chain_index;
    err.field_name = field;
    if (!c.st->chains[sc].bones.empty()) {
        err.bone_index = static_cast<int32_t>(c.st->chains[sc].bones[0]);
        err.bone_name = c.st->skel.bones[c.st->chains[sc].bones[0]].name;
    }
    return err;
}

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

bool x4_non_neutral(const ExtBuildCtx& c) {
    const HostInX24* h = hostin_x24_get(*c.st);
    if (!h || h->prims.empty()) return false;
    std::vector<uint32_t> sel;
    for (const ExtChainInfo& ci : c.chains) {
        x4_select_for_chain(*c.st, ci.src_chain, sel);
        if (!sel.empty()) return true;
    }
    return false;
}

void x4_contributed(const ExtBuildCtx& c, std::vector<uint32_t>& out) {
    const HostInX24* h = hostin_x24_get(*c.st);
    if (!h) return;
    std::vector<uint32_t> sel;
    for (const ExtChainInfo& ci : c.chains) {
        x4_select_for_chain(*c.st, ci.src_chain, sel);
        for (uint32_t pi : sel) {
            const X4PrimIn& p = h->prims[pi];
            if (p.bone_a != kNoBone) out.push_back(p.bone_a);
            if (p.bone_b != kNoBone) out.push_back(p.bone_b);
        }
    }
}

bool x4_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const HostInX24* h = hostin_x24_get(*c.st);
    bool group_mode = false;
    for (const ExtChainInfo& ci : c.chains)
        if (ci.src_chain < c.st->chains.size() && c.st->chains[ci.src_chain].collision_enabled && ci.preset &&
            ci.preset->chain.collision_mode != 0)
            group_mode = true;
    std::vector<std::vector<uint32_t>> sel(c.chains.size());
    size_t K = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        if (h) x4_select_for_chain(*c.st, c.chains[mi].src_chain, sel[mi]);
        K += sel[mi].size();
    }
    if (K > 4096) {
        err = Error();
        err.code = CODE_LIMIT_EXCEEDED;
        err.object_kind = OBJ_MODEL;
        return false;
    }
    // 保持记录：本链保持开时，在本链选中的原语里找绑定平面（记录下标 = 链前缀 + 链内位置）
    struct Keep {
        uint32_t chain, collider, flags;
    };
    std::vector<Keep> keeps;
    const bool x7_on = (c.inst && c.inst->enable[kExtX7.id - 1]) || (kExtX7.non_neutral && kExtX7.non_neutral(c));
    (void)x7_on;
    {
        size_t base = 0;
        for (uint32_t mi = 0; mi < c.chains.size(); base += sel[mi].size(), ++mi) {
            if (c.chains[mi].src_chain < c.st->chains.size() && !c.st->chains[c.chains[mi].src_chain].collision_enabled) continue;
            const uint32_t kf = keep_flags_of(c, mi);
            if (!kf) continue;
            uint32_t found = 0, at = 0;
            for (size_t j = 0; j < sel[mi].size(); ++j)
                if (h->prims[sel[mi][j]].kind == MIYURA_RIG_X4_BOUND_PLANE) {
                    ++found;
                    at = static_cast<uint32_t>(base + j);
                }
            if (found > 1) {
                err = chain_error(c, mi, CODE_X4_KEEP_AMBIGUOUS_PLANE, (kf & kKeepGeom) ? "geom_keep" : "vel_history");
                return false;
            }
            if ((kf & (kKeepPost | kKeepBody | kKeepFinalVel)) && !(kf & kKeepGeom)) {  // 核心 0x0065
                err = chain_error(c, mi, CODE_OUT_OF_RANGE,
                                  (kf & kKeepPost) ? "post_hinge_geom" : ((kf & kKeepBody) ? "body_guard" : "final_vel_clamp"));
                return false;
            }
            if (found == 0) continue;  // 未选中绑定平面：不发保持记录（无警告通道）
            if ((kf & kKeepGeom) && x7_on && x7_chain_listed(c, mi)) {  // 只与同链 X7 第 2 版互斥
                err = chain_error(c, mi, CODE_X4_KEEP_X7_CONFLICT, "geom_keep");
                return false;
            }
            keeps.push_back({mi, at, kf});
        }
    }
    // 截面记录：预设曲线优先；AUTO_X4_SECTION 时对有保持记录的链取蒙皮推导值（钳位 [0, 3 r_i]）
    struct Sec {
        uint32_t chain, node;
        float ax, az;
    };
    std::vector<Sec> secs;
    {
        std::vector<bool> keep_chain(c.chains.size(), false);
        for (const Keep& kp : keeps) keep_chain[kp.chain] = true;
        std::vector<float> bx, bz;
        for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
            const uint32_t sc = c.chains[mi].src_chain;
            if (sc < c.st->chains.size() && !c.st->chains[sc].collision_enabled) continue;
            const uint32_t N = c.chains[mi].node_count;
            bx.assign(N, 0.0f);
            bz.assign(N, 0.0f);
            const bool given = c.chain_field(mi, kExtX4, F_SAX) || c.chain_field(mi, kExtX4, F_SAZ);
            if (given) {
                if (!c.sample_node_field(mi, kExtX4, F_SAX, bx.data(), err) ||
                    !c.sample_node_field(mi, kExtX4, F_SAZ, bz.data(), err)) {
                    err.chain_index = static_cast<int32_t>(sc);
                    return false;
                }
            } else if ((c.build_flags & MIYURA_RIG_BUILD_AUTO_X4_SECTION) && keep_chain[mi] && sc < c.st->chains.size()) {
                const ChainTopo& ct = c.st->chains[sc];
                const std::vector<float>& rr = c.chains[mi].node_radius;
                for (uint32_t i = 1; i < N; ++i) {
                    const float cap = 3.0f * (i < rr.size() ? rr[i] : 0.0f);
                    const float ax = i < ct.section_ax.size() ? ct.section_ax[i] : -1.0f;
                    const float az = i < ct.section_az.size() ? ct.section_az[i] : -1.0f;
                    bx[i] = ax > 0.0f ? (ax < cap ? ax : cap) : 0.0f;
                    bz[i] = az > 0.0f ? (az < cap ? az : cap) : 0.0f;
                }
            }
            for (uint32_t i = 1; i < N; ++i)
                if (bx[i] != 0.0f || bz[i] != 0.0f) secs.push_back({mi, i, bx[i] + 0.0f, bz[i] + 0.0f});
        }
    }
    out.assign(kHeader + static_cast<size_t>(kRec) * K + static_cast<size_t>(kKeepRec) * keeps.size() +
                   static_cast<size_t>(kSecRec) * secs.size(),
               0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], static_cast<uint32_t>(K));
    put_u32(&out[8], static_cast<uint32_t>(keeps.size()));  // 版本 2 的 keep_count（版本 1 时为 0 = reserved0）
    put_u32(&out[12], static_cast<uint32_t>(secs.size()));  // 版本 3 的 section_count（版本 1、2 时为 0 = reserved1）
    for (size_t q = 0; q < secs.size(); ++q) {
        uint8_t* r = &out[kHeader + static_cast<size_t>(kRec) * K + kKeepRec * keeps.size() + kSecRec * q];
        put_u32(r, secs[q].chain);
        put_u32(r + 4, secs[q].node);
        put_f32(r + 8, secs[q].ax);
        put_f32(r + 12, secs[q].az);
    }
    for (size_t q = 0; q < keeps.size(); ++q) {
        uint8_t* r = &out[kHeader + static_cast<size_t>(kRec) * K + kKeepRec * q];
        put_u32(r, keeps[q].chain);
        put_u32(r + 4, keeps[q].collider);
        put_u32(r + 8, keeps[q].flags);
    }
    size_t k = 0;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const ExtFieldValue* fv = c.chain_field(mi, kExtX4, 0);
        const ExtFieldValue* tv = c.chain_field(mi, kExtX4, 1);
        const float fr = fv ? fv->v[0] : kFields[0].neutral[0];
        const float tf = tv ? tv->v[0] : kFields[1].neutral[0];
        for (uint32_t pi : sel[mi]) {
            const X4PrimIn& p = h->prims[pi];
            if ((p.flags & MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT) && !group_mode) {  // L4：链须属于群组管线
                err = Error();
                err.code = CODE_UNSUPPORTED;
                err.object_kind = OBJ_COLLIDER;
                err.object_index = static_cast<int32_t>(pi);
                err.element_index = static_cast<int32_t>(k);
                err.field_name = "flags";
                const uint32_t sc = c.chains[mi].src_chain;
                err.chain_index = static_cast<int32_t>(sc);
                if (!c.st->chains[sc].bones.empty()) {
                    err.bone_index = static_cast<int32_t>(c.st->chains[sc].bones[0]);
                    err.bone_name = c.st->skel.bones[c.st->chains[sc].bones[0]].name;
                }
                return false;
            }
            uint8_t* r = &out[kHeader + static_cast<size_t>(kRec) * k++];
            put_u32(r + 0, mi);
            put_u32(r + 4, p.kind);
            put_u32(r + 8, p.bone_a == kNoBone ? MIYURA_BONE_ID_NONE : c.bone_id(p.bone_a));
            put_u32(r + 12, p.bone_b == kNoBone ? MIYURA_BONE_ID_NONE : c.bone_id(p.bone_b));
            for (int j = 0; j < 3; ++j) {
                put_f32(r + 16 + 4 * j, p.a[j]);
                put_f32(r + 28 + 4 * j, p.b[j]);
            }
            put_f32(r + 40, p.radius_a);
            put_f32(r + 44, p.radius_b);
            put_f32(r + 48, fr);
            put_f32(r + 52, tf);
            put_u32(r + 56, p.flags);
        }
    }
    return true;
}

// 拓扑投影：16 字节头（含 keep_count）+ 各记录的 chain、kind、bone_id_a、bone_id_b、flags + 保持记录的 chain、collider。
// 热字段：point_a .. tangential_friction，以及保持记录的 flags（非零取值间互切）。版本由会话另行比较。
bool x4_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0 || get_u32(dst) != dst_bytes) return false;
    const uint32_t K = get_u32(dst + 4), M = get_u32(dst + 8), S = get_u32(dst + 12);
    const uint64_t ko = static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * K;
    const uint64_t so = ko + static_cast<uint64_t>(kKeepRec) * M;
    if (so + static_cast<uint64_t>(kSecRec) * S != dst_bytes) return false;
    for (uint32_t q = 0; q < S; ++q)  // [K6] 截面记录的 chain、node 为拓扑
        if (std::memcmp(dst + so + kSecRec * q, src + so + kSecRec * q, 8) != 0) return false;
    for (uint32_t k = 0; k < K; ++k) {
        const uint8_t *d = dst + kHeader + static_cast<size_t>(kRec) * k, *s = src + kHeader + static_cast<size_t>(kRec) * k;
        if (std::memcmp(d, s, 16) != 0 || std::memcmp(d + 56, s + 56, 4) != 0) return false;
    }
    for (uint32_t q = 0; q < M; ++q)
        if (std::memcmp(dst + ko + kKeepRec * q, src + ko + kKeepRec * q, 8) != 0) return false;
    if (commit) {
        for (uint32_t k = 0; k < K; ++k)
            std::memcpy(dst + kHeader + static_cast<size_t>(kRec) * k + 16, src + kHeader + static_cast<size_t>(kRec) * k + 16, 40);
        for (uint32_t q = 0; q < M; ++q) std::memcpy(dst + ko + kKeepRec * q + 8, src + ko + kKeepRec * q + 8, 4);
        for (uint32_t q = 0; q < S; ++q) std::memcpy(dst + so + kSecRec * q + 8, src + so + kSecRec * q + 8, 8);
    }
    return true;
}

// 位 2..4 -> 4；有截面 -> 3；有保持 -> 2；否则 1
uint32_t x4_block_version(const uint8_t* bytes, size_t n) {
    if (n < kHeader) return 1u;
    const uint32_t K = get_u32(bytes + 4), M = get_u32(bytes + 8), S = get_u32(bytes + 12);
    const uint64_t ko = static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * K;
    if (ko + static_cast<uint64_t>(kKeepRec) * M + static_cast<uint64_t>(kSecRec) * S <= n)
        for (uint32_t q = 0; q < M; ++q)
            if (get_u32(bytes + ko + kKeepRec * q + 8) & (kKeepPost | kKeepBody | kKeepFinalVel)) return 4u;
    if (S > 0) return 3u;
    return M > 0 ? 2u : 1u;
}

int32_t x4_field_of_local(uint32_t local) {
    if (local == 0x0043u) return 0;
    if (local == 0x0044u) return 1;
    if (local == 0x0060u || local == 0x0064u) return 2;  // 保持记录 flags 未登记位 / GEOM_KEEP 与 X7 冲突
    if (local == 0x0065u) return F_POST;                 // [K6] 位 2..4 无 GEOM_KEEP
    if (local == 0x0072u) return F_SAX;
    if (local == 0x0073u) return F_SAZ;
    return -1;
}

}  // namespace

void x4_select_for_chain(const ModelState& st, uint32_t src_chain, std::vector<uint32_t>& out) {
    out.clear();
    const HostInX24* h = hostin_x24_get(st);
    if (!h || src_chain >= st.chains.size()) return;
    const ChainTopo& c = st.chains[src_chain];
    if (!c.collision_enabled) return;  // 单链关闭碰撞：跳过全部 X4 原语（含绑定地面平面与保持记录）
    const uint32_t f = st.sel_valid ? st.sel_flags : 0u;
    const bool chain_filtered = c.filter_group != MIYURA_RIG_GROUP_UNSPECIFIED;
    auto own = [&](uint32_t b) {
        for (uint32_t x : c.bones)
            if (x == b) return true;
        return false;
    };
    for (uint32_t i = 0; i < h->prims.size(); ++i) {
        const X4PrimIn& p = h->prims[i];
        if (p.origin == kX4OriginContainment) {  // 内含形状只属于生成它的链
            if (!c.bones.empty() && c.bones.front() == p.owner_root) out.push_back(i);
            continue;
        }
        if (!(f & MIYURA_RIG_SELECT_IGNORE_MASKS)) {
            if (chain_filtered && p.group <= 15 && ((c.filter_mask >> p.group) & 1u)) continue;
            if ((f & MIYURA_RIG_SELECT_BIDIRECTIONAL) && chain_filtered && c.filter_group <= 15 && p.group <= 15 &&
                ((p.mask >> c.filter_group) & 1u))
                continue;
        }
        if (!(f & MIYURA_RIG_SELECT_KEEP_OWN_BONES) &&
            ((p.bone_a != kNoBone && own(p.bone_a)) || (p.bone_b != kNoBone && own(p.bone_b))))
            continue;
        if ((f & MIYURA_RIG_SELECT_EXCLUDE_ANCHOR) && c.anchor_bone >= 0) {
            const uint32_t a = static_cast<uint32_t>(c.anchor_bone);
            if (p.bone_a == a || (p.bone_b != kNoBone && p.bone_b == a)) continue;
        }
        out.push_back(i);
    }
}

const ExtDesc kExtX4 = {4, 1, "x4", "extended colliders and surface friction", true, kFields, F_COUNT, false,
                        x4_non_neutral, x4_assemble, x4_hot_rewrite, x4_contributed, x4_field_of_local,
                        4, x4_block_version};

bool x4_chain_geom_keep(const ExtBuildCtx& c, uint32_t mi) { return mi < c.chains.size() && (keep_flags_of(c, mi) & kKeepGeom) != 0; }

bool x4_any_geom_keep(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi)
        if (keep_flags_of(c, mi) & kKeepGeom) return true;
    return false;
}

}  // namespace miyura_rig
