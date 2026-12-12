// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, chain_count, 0, 0 } 后接 chain_count 条 36 字节链记录：
//   0 translation_ratio  4 rotation_ratio  8 inertia_cap  12 blend_weight  16 jump_translation_threshold
//   20 jump_rotation_threshold_rad（以上热）  24 reference_bone_id  28 jump_policy  32 fade_frames（以上拓扑）。
// 链记录按模型链序（= 核心链序）。预设字段逐链给出；参考骨由宿主按链发现序指定（hostin_x510.h），经 ctx.bone_id 换成核心骨骼 id。
// 中性：translation_ratio == -1、rotation_ratio == -1、inertia_cap == -1、blend_weight == +0、无参考骨、jump_policy == 0；
// 全部链中性且未显式启用时不启用。
#include <cmath>
#include <cstring>

#include "hostin_x510.h"
#include "rigext.h"
#include "rigmodel.h"
#include "miyura/miyura.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16, kRec = 36;
enum Field : uint32_t { F_TR, F_ROT, F_CAP, F_BW, F_JT, F_JR, F_POLICY, F_FADE, F_COUNT };

const ExtFieldDesc kFields[F_COUNT] = {
    {"translation_ratio", ExtFieldKind::ChainValue, 1, false, true, true, -1.0f, 1.0f, true, {-1.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X5：平移跟随比例 [0,1]；-1 = 继承 move_cancel 的有效系数；(-1,0) 被核心拒收"},
    {"rotation_ratio", ExtFieldKind::ChainValue, 1, false, true, true, -1.0f, 1.0f, true, {-1.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 1, true, "X5：旋转跟随比例 [0,1]；-1 = 继承有效系数；(-1,0) 被核心拒收"},
    {"inertia_cap", ExtFieldKind::ChainValue, 1, false, true, true, -1.0f, 1.0e6f, true, {-1.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 2, true, "X5：惯性速度上限（米/帧，限制残余位移长度）；-1 = 不限制"},
    {"blend_weight", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1.0f, true, {0.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 3, true, "X5：参考骨混合权重 [0,1]；> 0 当且仅当宿主给该链指定了参考骨"},
    {"jump_translation_threshold", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 1.0e6f, true, {0.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 4, true, "X5：平移突变阈值（米）；0 = 不检测平移"},
    {"jump_rotation_threshold_rad", ExtFieldKind::ChainValue, 1, false, true, true, 0.0f, 3.14159274f, true,
     {0.0f, 0, 0, 0}, MIYURA_RIG_PARAM_TIER_ADVANCED, 5, true, "X5：旋转突变阈值（弧度）；0 = 不检测旋转"},
    {"jump_policy", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 3.0f, true, {0.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 6, false, "X5（拓扑）：0 无保护；1 重置；2 整帧完全跟随；3 多帧线性衰减；非 0 时两阈值不得同为 0"},
    {"fade_frames", ExtFieldKind::ChainValue, 1, true, true, true, 0.0f, 600.0f, true, {0.0f, 0, 0, 0},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 7, false, "X5（拓扑）：衰减帧数；jump_policy == 3 时 1..600，否则 0"},
};

float field_f(const ExtBuildCtx& c, uint32_t mi, uint32_t f) {
    const ExtFieldValue* v = c.chain_field(mi, kExtX5, f);
    return v ? v->v[0] : kFields[f].neutral[0];
}

uint32_t bits_of(float f) {
    uint32_t u;
    std::memcpy(&u, &f, 4);
    return u;
}

// 宿主指定优先；宿主未指定（-1）且预设 blend_weight > 0 时取人形自动参考骨。blend_weight 缺省 0，
// 默认基线不触发自动推导（逐字节不变）。
int32_t ref_of(const ExtBuildCtx& c, uint32_t mi) {
    const int32_t h = hostin510_ref_bone(*c.st, c.chains[mi].src_chain);
    if (h >= 0) return h;
    if (!(field_f(c, mi, F_BW) > 0.0f)) return -1;
    return x5_auto_ref_bone(*c.st, c.chains[mi].src_chain);
}

bool x5_non_neutral(const ExtBuildCtx& c) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        if (field_f(c, mi, F_TR) != -1.0f || field_f(c, mi, F_ROT) != -1.0f || field_f(c, mi, F_CAP) != -1.0f) return true;
        if (bits_of(field_f(c, mi, F_BW)) != 0u || ref_of(c, mi) >= 0 || field_f(c, mi, F_POLICY) != 0.0f) return true;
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

bool x5_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error&) {
    const uint32_t M = static_cast<uint32_t>(c.chains.size());
    out.assign(kHeader + static_cast<size_t>(kRec) * M, 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], M);
    for (uint32_t mi = 0; mi < M; ++mi) {
        uint8_t* r = &out[kHeader + static_cast<size_t>(kRec) * mi];
        for (uint32_t f = 0; f < 6; ++f) put_u32(r + 4 * f, bits_of(field_f(c, mi, f)));
        uint32_t ref = MIYURA_BONE_ID_NONE;
        const int32_t rb = ref_of(c, mi);
        if (rb >= 0) {
            const uint32_t id = c.bone_id(static_cast<uint32_t>(rb));
            if (id != 0xFFFFFFFFu) ref = id;
        }
        put_u32(r + 24, ref);
        put_u32(r + 28, static_cast<uint32_t>(field_f(c, mi, F_POLICY)));
        put_u32(r + 32, static_cast<uint32_t>(field_f(c, mi, F_FADE)));
    }
    return true;
}

// 拓扑投影 = 头 16 字节 + 每链偏移 24..35；热字段 = 每链偏移 0..23
bool x5_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (std::memcmp(dst, src, kHeader) != 0 || get_u32(dst) != dst_bytes) return false;
    const uint32_t M = get_u32(dst + 4);
    if (static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kRec) * M != dst_bytes) return false;
    for (uint32_t i = 0; i < M; ++i)
        if (std::memcmp(dst + kHeader + kRec * i + 24, src + kHeader + kRec * i + 24, 12) != 0) return false;
    if (commit)
        for (uint32_t i = 0; i < M; ++i) std::memcpy(dst + kHeader + kRec * i, src + kHeader + kRec * i, 24);
    return true;
}

void x5_contributed(const ExtBuildCtx& c, std::vector<uint32_t>& out) {
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const int32_t rb = ref_of(c, mi);
        if (rb >= 0) out.push_back(static_cast<uint32_t>(rb));
    }
}

int32_t x5_field_of_local(uint32_t l) {
    switch (l) {
        case 0x0040: return F_TR;
        case 0x0041: return F_ROT;
        case 0x0042: return F_CAP;
        case 0x0043: return F_BW;
        case 0x0044: return F_JT;
        case 0x0045: return F_JR;
        case 0x0021: return F_POLICY;
        case 0x0022: return F_BW;
        case 0x0023: return F_FADE;
        case 0x0024: return F_POLICY;
        default: return -1;
    }
}

}  // namespace

int32_t x5_auto_ref_bone(const ModelState& st, uint32_t src_chain) {
    if (!st.bone_class.valid || !st.frame.human || !st.chains_valid || src_chain >= st.chains.size()) return -1;
    const Skeleton& sk = st.skel;
    const size_t B = sk.bones.size();
    const std::vector<uint8_t>& zone = st.frame.zone;
    const std::vector<uint8_t>& leg = st.frame.in_leg;
    const std::vector<uint8_t>& cls = st.bone_class.cls;
    if (zone.size() != B || leg.size() != B || cls.size() != B) return -1;
    const ChainTopo& ct = st.chains[src_chain];
    int32_t a = ct.anchor_bone;
    if (a < 0 && !ct.bones.empty()) a = sk.bones[ct.bones[0]].parent;
    while (a >= 0 && cls[static_cast<size_t>(a)] != BONE_CLASS_BODY_MAJOR) a = sk.bones[static_cast<size_t>(a)].parent;
    if (a < 0) return -1;
    auto major_parent = [&](int32_t b) {
        b = sk.bones[static_cast<size_t>(b)].parent;
        while (b >= 0 && cls[static_cast<size_t>(b)] != BONE_CLASS_BODY_MAJOR) b = sk.bones[static_cast<size_t>(b)].parent;
        return b;
    };
    const uint8_t z = zone[static_cast<size_t>(a)];
    if (z == 1) {  // 头区：最上层头区主骨
        for (int32_t p = major_parent(a); p >= 0 && zone[static_cast<size_t>(p)] == 1; p = major_parent(p)) a = p;
        return a;
    }
    if (z == 2) {  // 臂区：向上第一根躯干区主骨
        int32_t p = major_parent(a);
        while (p >= 0 && zone[static_cast<size_t>(p)] != 3) p = major_parent(p);
        return p;
    }
    if (z != 3) return -1;
    // 骨盆 = 全部腿根（in_leg 且父骨不在腿区）的最近公共祖先
    int32_t pelvis = -1;
    std::vector<uint8_t> anc;
    for (size_t b = 0; b < B; ++b) {
        if (!leg[b]) continue;
        const int32_t pa = sk.bones[b].parent;
        if (pa >= 0 && leg[static_cast<size_t>(pa)]) continue;
        if (pa < 0) return -1;
        if (pelvis < 0) {
            pelvis = pa;
            continue;
        }
        anc.assign(B, 0);
        for (int32_t q = pelvis; q >= 0; q = sk.bones[static_cast<size_t>(q)].parent) anc[static_cast<size_t>(q)] = 1;
        int32_t q = pa;
        while (q >= 0 && !anc[static_cast<size_t>(q)]) q = sk.bones[static_cast<size_t>(q)].parent;
        if (q < 0) return -1;
        pelvis = q;
    }
    if (pelvis >= 0 && cls[static_cast<size_t>(pelvis)] != BONE_CLASS_BODY_MAJOR) {
        const int32_t mp = major_parent(pelvis);
        pelvis = mp;
    }
    // 挂在骨盆本身（裙 / 腰）或腿区（大腿裙片）→ 骨盆；脊柱挂在骨盆下的骨架（VRM 等）里胸部饰物仍取挂接主骨
    if (pelvis >= 0 && (a == pelvis || leg[static_cast<size_t>(a)])) return pelvis;
    return a;
}

const ExtDesc kExtX5 = {5, 1, "x5", "reference frame, inertia split and teleport guard", true, kFields, F_COUNT, false,
                        x5_non_neutral, x5_assemble, x5_hot_rewrite, x5_contributed, x5_field_of_local};

}  // namespace miyura_rig
