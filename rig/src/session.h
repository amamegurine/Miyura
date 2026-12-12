// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 帧级会话（MiyuraRigSession）内部声明。无全局可变状态；帧循环与热更新路径严格零堆分配。
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

#include "context.h"
#include "hostconv.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"
#include "wind.h"

namespace miyura_rig {

struct HistoryMeta {
    int64_t frame_index = 0;
    float dt_eff = 0.0f;  // 传给核心的步长（策略 1 为 dt_ref；策略 2/3 为 scaled_dt 秒）
    MiyuraVec3 role_wind{};
    uint8_t force_teleport = 0;
    uint8_t reset_mode = 0;
    uint8_t enable_turbulence = 0;
    uint8_t x10_present = 0;  // 该帧是否带 X10 每帧块（块字节存在 history_x10 对应槽）
    uint8_t wind_sec = 0;     // 风按“格/秒”采样（WIND_PER_SECOND）
    uint8_t valid = 0;
    uint8_t pause = 0;        // 核心 pause / skip
    uint8_t skip = 0;
    float mc_override = 0.0f; // 帧级移动抵消覆盖（逐链覆盖不入历史）
};

struct SnapshotSlot {
    int64_t frame_index = 0;
    uint64_t completed_steps = 0;
    bool valid = false;
};

struct ChainTopoFingerprint {
    uint8_t has_external_parent = 0;
    uint8_t has_terminal_bone = 0;
    uint8_t reserved[2] = {};
    MiyuraNodeRef parent_ref{};
    uint32_t node_count = 0;
    int32_t target_chain_index = -1;
    uint32_t primary_collider_count = 0;
    uint32_t secondary_env_collider_count = 0;
    uint32_t prim_offset = 0;
    uint32_t sec_offset = 0;
};

struct ColliderFingerprint {
    uint32_t type = 0;
    uint32_t bone_id_a = 0;
    uint32_t bone_id_b = 0;
};

struct NodeTopoFingerprint {
    uint32_t companion_offset = 0;
    uint32_t companion_count = 0;
    uint8_t orient_enabled = 0;
    MiyuraNodeRef orient_targets[5]{};
};

}  // namespace miyura_rig

struct MiyuraRigSession {
    MiyuraRigSessionConfig cfg{};
    miyura_rig::HostConvention conv{};
    // 建模期声明的骨架均匀缩放（未设 = 1）；out_unit = 输出局部位置的换算系数（ARMATURE：unit_scale * s；WORLD：unit_scale）
    double armature_scale = 1.0;
    double out_unit = 1.0;
    bool from_asset = false;  // 由资产模式上下文创建：不支持 update_params

    // 模型与骨架只读元数据（创建时自 ctx 复制，不再依赖 ctx 生命周期）
    uint32_t chain_count = 0;
    uint32_t total_node_count = 0;
    uint32_t total_terminal_count = 0;
    uint32_t skeleton_bone_count = 0;
    uint32_t output_bone_count = 0;
    uint32_t external_parent_count = 0;
    uint32_t collision_bone_count = 0;
    uint32_t state_bytes = 0;

    std::vector<int32_t> bone_parents;
    std::vector<std::string> bone_names;
    std::vector<MiyuraRigChainLayout> layouts;
    std::vector<int32_t> external_parents;
    std::vector<uint32_t> collision_bones;
    std::vector<MiyuraRigOutputSlot> output_slots;
    std::vector<uint32_t> output_bones;
    std::vector<int32_t> bone_to_slot;
    std::vector<uint32_t> slot_topo_order;
    std::vector<int32_t> slot_parent_slot;

    // REL_OWN_REST 常量预计算：R_rest_rel = R_Bp^T * R_Bb，R_rest_rel_inv = R_rest_rel^T，t_rest_rel = inv_point(Bp, Bb)
    std::vector<std::array<double, 9>> slot_rest_rel_rot;
    std::vector<std::array<double, 9>> slot_rest_rel_rot_inv;
    std::vector<std::array<double, 3>> slot_rest_rel_pos;

    std::vector<uint8_t> chain_has_wind;
    std::vector<miyura_rig::WindParams> chain_wind_params;

    // 拓扑指纹（供 update_params 零堆分配检查拓扑不变性）
    std::vector<miyura_rig::ChainTopoFingerprint> topo_chains;
    std::vector<miyura_rig::ColliderFingerprint> topo_colliders;
    std::vector<miyura_rig::NodeTopoFingerprint> topo_nodes;
    std::vector<MiyuraCompanionRef> topo_companions;

    // 扩展：创建时固化的启用集合与参数块缓冲（热更新只重写热字段，全部预分配）
    std::vector<uint32_t> ext_ids;                      // 升序
    std::vector<uint32_t> ext_versions;
    std::vector<std::vector<uint8_t>> ext_blocks;       // 当前生效的参数块（与核心一致）
    std::vector<std::vector<uint8_t>> ext_stage;        // update_params 的暂存块（成功后拷回 ext_blocks）
    std::vector<MiyuraExtensionSelection> ext_sel;      // 指向 ext_blocks（创建核心实例用）
    std::vector<MiyuraExtensionSelection> ext_sel_stage;  // 指向 ext_stage（热更新用）
    MiyuraInstanceConfig icfg{};                        // 创建核心实例时的配置（热更新时换上新模型指针）

    // 核心实例与预分配工作缓冲（帧循环中只读写既有空间，绝不扩容）
    MiyuraInstance* inst = nullptr;
    std::vector<uint8_t> initial_state_blob;
    std::vector<uint8_t> rollback_blob;

    std::vector<float> core_bone_mats;  // [skeleton_bone_count * 16]
    std::vector<MiyuraMat4x4> core_ext_parents;
    std::vector<MiyuraBoneTransform> core_coll_bones;
    std::vector<MiyuraChainFrameControl> core_chain_ctls;
    // 1.5 G1 会话级水平地面（D1(A)）：开启时每链 ground_rect.y = ground_y - chain_root_r[c]，
    // 使节点阈值为 ground_y + r_i。ground_y 为权威空间高度（已含裕量）；ground_in 为宿主原值（get_ground 读回）。
    bool ground_on = false;
    double ground_y = 0.0;
    MiyuraRigGround ground_in{};
    std::vector<float> chain_root_r;
    // 会话级帧输入（均不入快照缓存历史，同地面）：
    //   C7 逐链移动抵消覆盖（-1 = 未设，取帧级值）；C4 动态碰撞体（核心布局，权威空间，容量预留 64，超出才扩容）；
    //   C5 逐节点外力（按核心扁平节点序，根节点位置不用）；one_shot 为真时下一次成功步进后清除；
    //   C9 warmed_pending：未步进过时做过 warmup，首帧不再发 reset_mode = 2
    std::vector<float> chain_mc_override;
    std::vector<MiyuraDynamicCollider> dyn;
    uint32_t dyn_count = 0;
    bool dyn_one_shot = false;
    std::vector<MiyuraVec3> node_forces;
    bool forces_on = false;
    bool forces_one_shot = false;
    bool warmed_pending = false;
    bool has_orient = false;  // 有朝向参考节点：输出按核心含缩放矩阵（mat_s，只写它）投影
    std::vector<MiyuraResetPose> core_rest_poses;
    std::vector<uint32_t> chain_rest_offsets;
    std::vector<uint32_t> chain_rest_counts;
    std::vector<MiyuraVec3> core_chain_winds;

    std::vector<MiyuraVec3> core_out_pos;
    std::vector<MiyuraMat4x4> core_out_mu;
    std::vector<MiyuraMat4x4> core_out_ms;
    std::vector<MiyuraMat4x4> core_out_tu;
    std::vector<MiyuraMat4x4> core_out_ts;

    // 输出投影与 FK 诊断工作缓冲（每槽 16 个 double）
    std::vector<std::array<double, 16>> phys_slot_mats;
    std::vector<std::array<double, 16>> fk_slot_mats;

    // 运行时帧号状态
    bool has_last_frame = false;
    int64_t last_frame_index = 0;
    uint64_t core_completed_steps = 0;
    uint64_t rollback_completed_steps = 0;

    // 快照缓存与紧凑历史环形缓冲（SNAPSHOT_CACHE 时预分配）
    bool has_snap_anchor = false;
    int64_t snap_anchor_frame = 0;
    int64_t hist_min_frame = 0;
    uint32_t hist_head = 0;
    uint32_t hist_count = 0;
    std::vector<miyura_rig::SnapshotSlot> snapshots;
    std::vector<uint8_t> snapshot_pool;
    std::vector<miyura_rig::HistoryMeta> history_meta;
    std::vector<MiyuraMat4x4> history_ext;
    std::vector<MiyuraMat4x4> history_coll;

    // X10 每帧抓取目标（r5d）：创建时预分配；x10_stride = 12 + 32 * max_targets_per_frame（0 = X10 未启用，全部缓冲为空）
    uint32_t x10_max_targets = 0;
    uint32_t x10_stride = 0;
    std::vector<uint8_t> x10_in_group;    // 每模型链：是否属于分阶段群组参与链集合 G
    std::vector<uint32_t> x10_order;      // 排序工作区（max_targets_per_frame 项，原始下标）
    std::vector<uint8_t> x10_block;       // 待用每帧块（x10_stride 字节）
    bool x10_pending = false;             // x10_block 是否有待用块（成功步进一帧后消费）
    std::vector<uint8_t> history_x10;     // SNAPSHOT_CACHE：history_capacity * x10_stride

    ~MiyuraRigSession();
};
