// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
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
    uint64_t frame_index;
    float dt;
    uint8_t force_teleport;
    MiyuraVec3 role_wind;
    uint32_t external_parent_count;
    uint32_t chain_count;
    uint32_t collision_bone_count;
    uint32_t dynamic_collider_count;
    const MiyuraMat4x4* external_parent_transforms;
    const MiyuraChainFrameControl* chains;
    const MiyuraBoneTransform* collision_bones;
    const MiyuraDynamicCollider* dynamic_colliders;
    bool reserved_zero;
    uint32_t extension_frame_count;
    uint32_t reserved2;
    const MiyuraExtensionFrameBlock* extension_frames;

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

inline bool channel_struct_size_ok(const void* in, uint32_t size, uint32_t v10, uint32_t v11) {
    if (size == v10) return true;
    if (size < v11) return false;
    return tail_zero(in, v11);
}

MiyuraStatus frame_null(const FrameView& f);
MiyuraStatus frame_size(const FrameView& f);

MiyuraStatus output_null(const MiyuraInstance* inst, const MiyuraFrameOutput* out);
MiyuraStatus output_size(const MiyuraFrameOutput* out);
MiyuraStatus output_capacity(const MiyuraInstance* inst, const MiyuraFrameOutput* out);

MiyuraStatus frame_content(MiyuraInstance* inst, const FrameView& f, uint64_t completed_steps,
                           int32_t deferred_warmup, bool check_frame_index);

MiyuraStatus frame_ext_content(MiyuraInstance* inst, const FrameView& f);

void write_output(const MiyuraInstance* inst, const uint8_t* state, MiyuraFrameOutput* out);

}
