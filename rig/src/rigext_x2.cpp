// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 参数块（小端、无填充）：16 字节头 { struct_size, iteration_count, link_count, total_pair_count }，
// 后接 link_count 条 32 字节连接记录，再接 total_pair_count 个 float 的 rest_distance。
// 连接配对来自宿主（miyura_rig_set_x2_links，存于 hostin_x24.h），rest_distance 由本库在静止姿态逐对测量：
//   d = Q - P（逐分量）；q = ((dx*dx) + (dy*dy)) + (dz*dz)；rest_distance = sqrt(q)（binary32，IEEE 正确舍入，无 FMA）。
// 链号换算：宿主按发现序，块里按模型链序（跳过的链不在模型里 -> 报错）。发现序到模型链序保持单调，故升序不变。
#include <algorithm>
#include <cmath>
#include <tuple>
#include <utility>
#include <cstring>

#include "hostin_x24.h"
#include "rigext.h"
#include "miyura/miyura_field_codes.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

namespace {

constexpr uint32_t kHeader = 16, kLinkBytes = 32;

const ExtFieldDesc kFields[1] = {
    {"iteration_count", ExtFieldKind::Instance, 1, true, true, true, 1.0f, 16.0f, false, {1.0f, 0.0f, 0.0f, 0.0f},
     MIYURA_RIG_PARAM_TIER_ADVANCED, 0, true, "X2：Gauss-Seidel 迭代次数（实例级），[1, 16]；连接的 stiffness / max_stretch_ratio 由宿主声明"},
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

bool x2_non_neutral(const ExtBuildCtx& c) {
    const HostInX24* h = hostin_x24_get(*c.st);
    return h && !h->links.empty();
}

bool link_fail(const ExtBuildCtx& c, Error& err, uint32_t code, uint32_t src_chain, uint32_t link, const char* what) {
    err = Error();
    err.code = code;
    err.object_kind = OBJ_CHAIN;
    err.element_index = static_cast<int32_t>(link);
    err.field_name = what;
    err.path = "/host_input/x2_links/" + std::to_string(link);
    if (src_chain < c.st->chains.size() && !c.st->chains[src_chain].bones.empty()) {
        const uint32_t b = c.st->chains[src_chain].bones[0];
        err.chain_index = static_cast<int32_t>(src_chain);
        err.object_index = err.chain_index;
        err.bone_index = static_cast<int32_t>(b);
        err.bone_name = c.st->skel.bones[b].name;
    }
    return false;
}

bool x2_assemble(const ExtBuildCtx& c, std::vector<uint8_t>& out, Error& err) {
    const HostInX24* h = hostin_x24_get(*c.st);
    const size_t L = h ? h->links.size() : 0;
    const size_t S = c.st->chains.size();
    std::vector<int32_t> model_of_src(S, -1);
    bool group_mode = false;
    for (uint32_t mi = 0; mi < c.chains.size(); ++mi) {
        const uint32_t sc = c.chains[mi].src_chain;
        if (sc < S) model_of_src[sc] = static_cast<int32_t>(mi);
        if (sc < S && c.st->chains[sc].collision_enabled && c.chains[mi].preset && c.chains[mi].preset->chain.collision_mode != 0)
            group_mode = true;
    }
    uint64_t total = 0;
    for (size_t l = 0; l < L; ++l) total += h->links[l].pair_count;
    float it[4];
    c.instance_field(kExtX2, 0, it);
    out.assign(kHeader + static_cast<size_t>(kLinkBytes) * L + 4u * static_cast<size_t>(total), 0);
    put_u32(&out[0], static_cast<uint32_t>(out.size()));
    put_u32(&out[4], static_cast<uint32_t>(it[0]));
    put_u32(&out[8], static_cast<uint32_t>(L));
    put_u32(&out[12], static_cast<uint32_t>(total));
    size_t ro = kHeader + static_cast<size_t>(kLinkBytes) * L;
    // 跨链目标可使模型链序与发现序不同：按模型链号归一化 (a < b) 并按 (a, b, first_depth) 重新升序；
    // 链序未重排时与宿主声明顺序相同（声明已按发现序归一化升序），逐位不变
    std::vector<size_t> order(L);
    for (size_t l = 0; l < L; ++l) order[l] = l;
    auto key = [&](size_t l) {
        const X2LinkIn& k = h->links[l];
        const int32_t a = k.chain_a < S ? model_of_src[k.chain_a] : -1, b = k.chain_b < S ? model_of_src[k.chain_b] : -1;
        return std::make_tuple(std::min(a, b), std::max(a, b), k.first_depth);
    };
    std::stable_sort(order.begin(), order.end(), [&](size_t x, size_t y) { return key(x) < key(y); });
    for (size_t l = 0; l < L; ++l) {
        const X2LinkIn& k = h->links[order[l]];
        const uint32_t li = static_cast<uint32_t>(order[l]);
        const uint32_t sa = k.chain_a, sb = k.chain_b;
        if (sa >= S) return link_fail(c, err, CODE_BAD_INDEX, sa, li, "chain_a");
        if (sb >= S) return link_fail(c, err, CODE_BAD_INDEX, sb, li, "chain_b");
        if (model_of_src[sa] < 0) return link_fail(c, err, CODE_BAD_INDEX, sa, li, "chain_a");  // 被跳过的链不在模型里
        if (model_of_src[sb] < 0) return link_fail(c, err, CODE_BAD_INDEX, sb, li, "chain_b");
        if (!group_mode) return link_fail(c, err, CODE_UNSUPPORTED, sa, li, "chain_a");  // 不属分阶段群组管线
        uint32_t ma = static_cast<uint32_t>(model_of_src[sa]), mb = static_cast<uint32_t>(model_of_src[sb]);
        if (ma > mb) std::swap(ma, mb);  // 静止距离对称，交换端点不改数值
        const ExtChainInfo &A = c.chains[ma], &B = c.chains[mb];
        const uint64_t last = static_cast<uint64_t>(k.first_depth) + k.pair_count - 1ull;
        if (last > static_cast<uint64_t>((A.node_count < B.node_count ? A.node_count : B.node_count) - 1u)) {
            const bool over_a = last > A.node_count - 1u;
            return link_fail(c, err, CODE_BAD_INDEX, over_a ? sa : sb, li, "pair_count");
        }
        uint8_t* r = &out[kHeader + static_cast<size_t>(kLinkBytes) * l];
        put_u32(r + 0, ma);
        put_u32(r + 4, mb);
        put_u32(r + 8, k.first_depth);
        put_u32(r + 12, k.pair_count);
        put_f32(r + 16, k.stiffness);
        put_f32(r + 20, k.max_stretch_ratio);
        // kind、reserved 保持 0
        for (uint32_t m = 0; m < k.pair_count; ++m, ro += 4) {
            const Vec3f &P = A.rest_pos[k.first_depth + m], &Q = B.rest_pos[k.first_depth + m];
            const float dx = Q[0] - P[0], dy = Q[1] - P[1], dz = Q[2] - P[2];
            const float xx = dx * dx, yy = dy * dy, zz = dz * dz;
            const float q = (xx + yy) + zz;
            const float d0 = std::sqrt(q);
            if (!std::isfinite(d0) || d0 > 1.0e6f) return link_fail(c, err, CODE_OUT_OF_RANGE, sa, li, "rest_distance");
            put_f32(&out[ro], d0);
        }
    }
    return true;
}

// 拓扑投影：struct_size、link_count、total_pair_count、各连接的 chain_a / chain_b / first_depth / pair_count / kind / reserved。
// 热字段：iteration_count、各连接 stiffness / max_stretch_ratio、全部 rest_distance。
bool x2_hot_rewrite(uint8_t* dst, uint32_t dst_bytes, const uint8_t* src, uint32_t src_bytes, bool commit) {
    if (dst_bytes != src_bytes || dst_bytes < kHeader) return false;
    if (get_u32(dst) != dst_bytes || get_u32(src) != src_bytes) return false;
    if (std::memcmp(dst + 8, src + 8, 8) != 0) return false;  // link_count、total_pair_count
    const uint32_t L = get_u32(dst + 8);
    if (static_cast<uint64_t>(kHeader) + static_cast<uint64_t>(kLinkBytes) * L > dst_bytes) return false;
    for (uint32_t l = 0; l < L; ++l) {
        const uint8_t *d = dst + kHeader + kLinkBytes * static_cast<size_t>(l), *s = src + kHeader + kLinkBytes * static_cast<size_t>(l);
        if (std::memcmp(d, s, 16) != 0 || std::memcmp(d + 24, s + 24, 8) != 0) return false;
    }
    if (commit) {
        std::memcpy(dst + 4, src + 4, 4);
        for (uint32_t l = 0; l < L; ++l)
            std::memcpy(dst + kHeader + kLinkBytes * static_cast<size_t>(l) + 16, src + kHeader + kLinkBytes * static_cast<size_t>(l) + 16, 8);
        const size_t ro = kHeader + static_cast<size_t>(kLinkBytes) * L;
        std::memcpy(dst + ro, src + ro, dst_bytes - ro);
    }
    return true;
}

int32_t x2_field_of_local(uint32_t local) { return local == 0x0002u ? 0 : -1; }

}  // namespace

const ExtDesc kExtX2 = {2, 1, "x2", "adjacent-chain lateral link", true, kFields, 1, false,
                        x2_non_neutral, x2_assemble, x2_hot_rewrite, nullptr, x2_field_of_local};

}  // namespace miyura_rig
