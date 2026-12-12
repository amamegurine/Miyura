// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// X5 每链参考骨与 X10 每帧抓取目标的宿主输入（内部）。ModelState::hostin_x510 持有 HostIn510（不透明存储）。
#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "rigmodel.h"
#include "miyura_rig/miyura_rig.h"

struct MiyuraRigSession;

namespace miyura_rig {

struct HostIn510 {
    std::vector<int32_t> ref_bone;  // 按链发现序；-1 = 无
};

inline const HostIn510* hostin510_get(const ModelState& st) { return static_cast<const HostIn510*>(st.hostin_x510.get()); }
inline HostIn510& hostin510_mut(ModelState& st) {
    if (!st.hostin_x510) st.hostin_x510 = std::make_shared<HostIn510>();
    return *static_cast<HostIn510*>(st.hostin_x510.get());
}
// 发现序链 src 的参考骨（骨架骨骼下标），无则 -1
inline int32_t hostin510_ref_bone(const ModelState& st, uint32_t src_chain) {
    const HostIn510* h = hostin510_get(st);
    if (!h || src_chain >= h->ref_bone.size()) return -1;
    return h->ref_bone[src_chain];
}

// 发现序链 src 的人形自动参考骨（骨架骨骼下标），无则 -1。只看分类与体型分区，不看骨名：
// 锚点向上第一根身体主骨落在头区 → 头区最上层主骨（头）；臂区 → 向上第一根躯干区主骨（上胸）；
// 挂在骨盆（双腿根的最近公共祖先）本身或腿区 → 骨盆；其余躯干区 → 该主骨本身。未识别人形、无锚点或分区未知 → -1。
int32_t x5_auto_ref_bone(const ModelState& st, uint32_t src_chain);

// X10：校验（同全序）并把目标换算、编成每帧块写入会话的待用块 sess->x10_block（零堆分配）。
// n == 0：清除待用块。失败时待用块不变。
MiyuraRigStatus x10_compose_grab(MiyuraRigSession* sess, const MiyuraRigGrabTarget* t, uint32_t n,
                                 MiyuraRigError* err) noexcept;

}  // namespace miyura_rig
