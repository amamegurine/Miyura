// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 阶段间扩展（P2/P3：X10、X2、X3、X9）共用辅助（地基）。只读取与写回调用方已暴露的数据，不引入新状态。
//  1. 触及标记 TouchedBits：按扁平节点下标（ChainParam::flat + i）的位集，扩展在栈上构造，不入状态块。
//  2. 仅触及节点的前向骨长修复（步 1）：p_i ← limit(p_i, p_{i-1}, s_x·L_i)，
//     与规格无 K3 分支逐字同式（s.x * np.L），不读 K3 的 L_max；
//     p_{i-1} 读当前最新值（前驱若亦被触及则为其刚修复后的值）。
//  3. s_x 与“本帧已重置”读取：与核心 Ctx::scale(c).x、S.flag(c, CF_RESET_DONE) 同源。
#pragma once

#include <cstdint>
#include <cstring>

#include "core/myr_ext_points.h"
#include "core/myr_frame.h"
#include "core/myr_instance.h"
#include "core/myr_model.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {

inline const FrameView& phase_frame(const PhaseView& v) { return *static_cast<const FrameView*>(v.frame); }
// 链 c 本帧缩放 s（MiyuraChainFrameControl::scale，与 Ctx::scale(c) 同值）
inline V3 chain_scale(const PhaseView& v, uint32_t c) {
    const MiyuraVec3& s = phase_frame(v).chain(c).scale;
    return V3{s.x, s.y, s.z};
}
inline float chain_scale_x(const PhaseView& v, uint32_t c) { return phase_frame(v).chain(c).scale.x; }
// 链 c 本帧阶段 A 是否已执行重置（“本帧已重置”标志；含 reset_mode ∈ {1,2} 与时间适配层瞬移提升的重置）
inline bool chain_reset_done(const StateView& S, uint32_t c) { return S.flag(c, CF_RESET_DONE) != 0; }

struct TouchedBits {
    static constexpr uint32_t kBits = MIYURA_MAX_CHAINS * MIYURA_MAX_NODES_PER_CHAIN;
    uint32_t w[kBits / 32u];

    void set(uint32_t j) { w[j >> 5] |= (1u << (j & 31u)); }
    bool test(uint32_t j) const { return (w[j >> 5] & (1u << (j & 31u))) != 0; }
    // 清零链 c 的全部节点位（含根位）
    void clear_chain(const ChainParam& ch) {
        for (uint32_t i = 0; i < ch.N; ++i) w[(ch.flat + i) >> 5] &= ~(1u << ((ch.flat + i) & 31u));
    }
    // 清零扁平下标 [0, total_nodes) 的全部位
    void clear_all(uint32_t total_nodes) {
        const uint32_t words = (total_nodes + 31u) >> 5;
        for (uint32_t k = 0; k < words; ++k) w[k] = 0u;
    }
    bool any_in_chain(const ChainParam& ch) const {
        for (uint32_t i = 1; i < ch.N; ++i)
            if (test(ch.flat + i)) return true;
        return false;
    }
};

// 单节点前向骨长修复：p_i ← limit(p_i, p_{i-1}, s_x·L_i)，i ≥ 1
inline void repair_forward_node(const Model& m, const StateView& S, uint32_t c, uint32_t i, float sx) {
    const uint32_t b = m.chains[c].flat;
    S.p[b + i] = limit(S.p[b + i], S.p[b + i - 1], sx * m.node(c, i).L);
}

// 链 c 的仅触及节点前向骨长修复：i = 1 .. N-1 升序，仅对触及节点执行；未触及节点不读写任何字节。返回是否有触及节点。
inline bool repair_touched_chain(const Model& m, const StateView& S, uint32_t c, float sx, const TouchedBits& t) {
    const ChainParam& ch = m.chains[c];
    bool any = false;
    for (uint32_t i = 1; i < ch.N; ++i) {
        if (!t.test(ch.flat + i)) continue;
        repair_forward_node(m, S, c, i, sx);
        any = true;
    }
    return any;
}

// ---- 碰撞骨骼查询（X4 骨骼绑定碰撞体、X5 参考骨）----
// Model::bones 为模型与扩展骨骼的升序去重并集；本帧 collision_bones[] 经 ⑨ 按槽位填入 inst->bone_slots。
// 返回 id 的槽位；不在并集内返回 -1（经校验的扩展参数不会出现）。
inline int32_t bone_slot(const Model& m, uint32_t id) {
    uint32_t lo = 0, hi = m.n_bones;
    while (lo < hi) {
        const uint32_t mid = lo + ((hi - lo) >> 1);
        if (m.bones[mid] < id) lo = mid + 1;
        else hi = mid;
    }
    return (lo < m.n_bones && m.bones[lo] == id) ? static_cast<int32_t>(lo) : -1;
}
// 本帧骨骼 id 的世界变换（与 collision.cpp 对模型骨骼的读取同源：to_m4(bone_slots[slot]->transform)）
inline M4 bone_matrix(const MiyuraInstance* inst, uint32_t id) {
    M4 r;
    std::memcpy(r.m, inst->bone_slots[bone_slot(inst->model, id)]->transform.m, sizeof r.m);  // 同 to_m4
    return r;
}

}  // namespace ext
}  // namespace miyura
