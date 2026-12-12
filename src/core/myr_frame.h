// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧载荷的统一视图与帧内容校验（第 ①②④ 阶段的载荷部分与第 ⑨ 阶段）。
// miyura_step / miyura_warmup / miyura_advance_time 三种输入共用同一套载荷字段。
#pragma once

#include <cstdint>

#include "core/myr_instance.h"
#include "miyura/miyura.h"

namespace miyura {

enum class FrameKind { Step, Warmup, Advance };

struct FrameView {
    FrameKind kind;
    uint8_t pause;
    uint8_t skip;
    uint64_t frame_index;   // 仅 Step
    float dt;               // Step：帧步长；Advance：delta_seconds（均为负零规范化之前的原值）
    uint8_t force_teleport; // 仅 Advance：force_teleport_reset
    MiyuraVec3 role_wind;
    uint32_t external_parent_count;
    uint32_t chain_count;
    uint32_t collision_bone_count;
    uint32_t dynamic_collider_count;
    const MiyuraMat4x4* external_parent_transforms;
    const MiyuraChainFrameControl* chains;
    const MiyuraBoneTransform* collision_bones;
    const MiyuraDynamicCollider* dynamic_colliders;
    bool reserved_zero;             // 输入结构体自身的 reserved* 字段是否全零
    // v1.1 每帧扩展输入通道：仅在 struct_size >= 96（Step）/ >= 88（Advance）时搬运，否则为 0/0/NULL
    uint32_t extension_frame_count;
    uint32_t reserved2;
    const MiyuraExtensionFrameBlock* extension_frames;

    // 第 k 个每帧扩展块（步长取第 0 块 struct_size）
    const MiyuraExtensionFrameBlock& ext_block(uint32_t k) const {
        const uint8_t* b = reinterpret_cast<const uint8_t*>(extension_frames);
        return *reinterpret_cast<const MiyuraExtensionFrameBlock*>(b + static_cast<size_t>(k) * extension_frames[0].struct_size);
    }

    const MiyuraChainFrameControl& chain(uint32_t c) const {
        const uint8_t* b = reinterpret_cast<const uint8_t*>(chains);
        return *reinterpret_cast<const MiyuraChainFrameControl*>(b + static_cast<size_t>(c) * chains[0].struct_size);
    }
};

FrameView view_of(const MiyuraFrameInput* in);
FrameView view_of(const MiyuraWarmupInput* in);
FrameView view_of(const MiyuraTimeAdvanceInput* in);

// 带每帧扩展通道的输入结构体的大小规则：接受 v10（旧大小，通道缺省）或 >= v11 且超出 v11 的尾部全零；
// 拒收 < v10 以及 v10 < size < v11。
inline bool channel_struct_size_ok(const void* in, uint32_t size, uint32_t v10, uint32_t v11) {
    if (size == v10) return true;
    if (size < v11) return false;
    return tail_zero(in, v11);
}

// ① 载荷内部的空指针（计数 > 0 的数组指针）；② chains[] 的大小、步长与尾部
MiyuraStatus frame_null(const FrameView& f);
MiyuraStatus frame_size(const FrameView& f);

// ①④：帧输出结构体（按实例实际总数判定数组空指针）
MiyuraStatus output_null(const MiyuraInstance* inst, const MiyuraFrameOutput* out);
MiyuraStatus output_size(const MiyuraFrameOutput* out);
MiyuraStatus output_capacity(const MiyuraInstance* inst, const MiyuraFrameOutput* out);

// ⑨ 帧内容校验：(a)(b)(c)(d)(f)(g)。check_frame_index 仅 miyura_step 为真。
// 通过时把碰撞骨骼按槽位登记到 inst->bone_slots。
MiyuraStatus frame_content(MiyuraInstance* inst, const FrameView& f, uint64_t completed_steps,
                           int32_t deferred_warmup, bool check_frame_index);

// ⑨(i)：每帧扩展块 (i1) 块序与启用态、(i2) 块内容；通过后按槽位填入 inst->frame_blocks_by_slot。
MiyuraStatus frame_ext_content(MiyuraInstance* inst, const FrameView& f);

// 把状态块的当前输出写入 out（扁平排布；只写前 total 项）
void write_output(const MiyuraInstance* inst, const uint8_t* state, MiyuraFrameOutput* out);

}  // namespace miyura
