// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "miyura/miyura.h"

/* C11 static assertions for the Core ABI 2.0 structures */
_Static_assert(sizeof(MiyuraVersionInfo) == 32, "MiyuraVersionInfo size");
_Static_assert(sizeof(MiyuraTimeConfig) == 32, "MiyuraTimeConfig size");
_Static_assert(sizeof(MiyuraGroundPlane) == 48, "MiyuraGroundPlane size");
_Static_assert(sizeof(MiyuraColliderDesc) == 96, "MiyuraColliderDesc size");
_Static_assert(sizeof(MiyuraColliderOverride) == 32, "MiyuraColliderOverride size");
_Static_assert(sizeof(MiyuraChainNodeDesc) == 64, "MiyuraChainNodeDesc size");
_Static_assert(sizeof(MiyuraChainDesc) == 144, "MiyuraChainDesc size");
_Static_assert(sizeof(MiyuraWindFieldDesc) == 64, "MiyuraWindFieldDesc size");
_Static_assert(sizeof(MiyuraModelDesc) == 96, "MiyuraModelDesc size");
_Static_assert(sizeof(MiyuraPinTarget) == 32, "MiyuraPinTarget size");
_Static_assert(sizeof(MiyuraFrameInput) == 112, "MiyuraFrameInput size");
_Static_assert(sizeof(MiyuraFrameOutput) == 64, "MiyuraFrameOutput size");
_Static_assert(sizeof(MiyuraFrameStats) == 192, "MiyuraFrameStats size");
_Static_assert(sizeof(MiyuraSheetDesc) == 168, "MiyuraSheetDesc size");
_Static_assert(sizeof(MiyuraSheetDebugParticle) == 32, "MiyuraSheetDebugParticle size");
_Static_assert(sizeof(MiyuraSheetDebugEdge) == 16, "MiyuraSheetDebugEdge size");
_Static_assert(_Alignof(MiyuraSheetDesc) == 8, "MiyuraSheetDesc align");
_Static_assert(_Alignof(MiyuraSheetDebugParticle) == 4, "MiyuraSheetDebugParticle align");
_Static_assert(_Alignof(MiyuraSheetDebugEdge) == 4, "MiyuraSheetDebugEdge align");

_Static_assert(offsetof(MiyuraVersionInfo, build_id) == 24, "VersionInfo.build_id");
_Static_assert(offsetof(MiyuraChainDesc, nodes) == 88, "ChainDesc.nodes");
_Static_assert(offsetof(MiyuraChainDesc, collider_overrides) == 96, "ChainDesc.collider_overrides");
_Static_assert(offsetof(MiyuraChainDesc, node_exclude_global_mask) == 104, "ChainDesc.node_exclude_global_mask");
_Static_assert(offsetof(MiyuraModelDesc, chains) == 56, "ModelDesc.chains");
_Static_assert(offsetof(MiyuraModelDesc, sheets) == 64, "ModelDesc.sheets");
_Static_assert(offsetof(MiyuraModelDesc, ground_plane) == 88, "ModelDesc.ground_plane");
_Static_assert(offsetof(MiyuraFrameInput, sim_time_seconds) == 16, "FrameInput.sim_time_seconds");
_Static_assert(offsetof(MiyuraFrameInput, root_transforms_4x4) == 40, "FrameInput.root_transforms_4x4");
_Static_assert(offsetof(MiyuraFrameInput, frame_index) == 96, "FrameInput.frame_index");
_Static_assert(sizeof(MiyuraCreateInfo) == 64, "CreateInfo size");
_Static_assert(offsetof(MiyuraCreateInfo, reserved0) == 52, "CreateInfo.reserved0");
_Static_assert(offsetof(MiyuraCreateInfo, ext_params) == 56, "CreateInfo.ext_params");
_Static_assert(sizeof(MiyuraExtensionParams) == 24, "ExtensionParams size");
_Static_assert(offsetof(MiyuraExtensionParams, params) == 16, "ExtensionParams.params");
_Static_assert(sizeof(MiyuraExtensionParamSet) == 16, "ExtensionParamSet size");
_Static_assert(offsetof(MiyuraExtensionParamSet, items) == 8, "ExtensionParamSet.items");
_Static_assert(offsetof(MiyuraFrameInput, ext) == 104, "FrameInput.ext");
_Static_assert(sizeof(MiyuraExtensionFrameBlock) == 24, "ExtensionFrameBlock size");
_Static_assert(offsetof(MiyuraExtensionFrameBlock, data) == 16, "ExtensionFrameBlock.data");
_Static_assert(sizeof(MiyuraFrameExtInput) == 16, "FrameExtInput size");
_Static_assert(offsetof(MiyuraFrameExtInput, blocks) == 8, "FrameExtInput.blocks");
_Static_assert(sizeof(MiyuraInstanceLayout) == 88, "InstanceLayout size");
_Static_assert(offsetof(MiyuraInstanceLayout, base_state_bytes) == 48, "InstanceLayout.base_state_bytes");
_Static_assert(offsetof(MiyuraInstanceLayout, rollback_reserved_bytes) == 72, "InstanceLayout.rollback_reserved_bytes");
_Static_assert(offsetof(MiyuraFrameOutput, out_chain_transforms_4x4) == 24, "FrameOutput.out_chain_transforms_4x4");
_Static_assert(offsetof(MiyuraFrameStats, total_steps_completed) == 16, "FrameStats.total_steps_completed");
_Static_assert(offsetof(MiyuraFrameStats, dt_input_seconds) == 128, "FrameStats.dt_input_seconds");
_Static_assert(offsetof(MiyuraSheetDesc, struct_size) == 0, "SheetDesc.struct_size");
_Static_assert(offsetof(MiyuraSheetDesc, col_count) == 20, "SheetDesc.col_count");
_Static_assert(offsetof(MiyuraSheetDesc, area_density) == 48, "SheetDesc.area_density");
_Static_assert(offsetof(MiyuraSheetDesc, root_linear_inertia_scale) == 88, "SheetDesc.root_linear_inertia_scale");
_Static_assert(offsetof(MiyuraSheetDesc, root_angular_inertia_scale) == 92, "SheetDesc.root_angular_inertia_scale");
_Static_assert(offsetof(MiyuraSheetDesc, rest_positions_xyz) == 120, "SheetDesc.rest_positions_xyz");
_Static_assert(offsetof(MiyuraSheetDesc, pin_weights) == 144, "SheetDesc.pin_weights");
_Static_assert(offsetof(MiyuraSheetDesc, column_attach) == 152, "SheetDesc.column_attach");
_Static_assert(offsetof(MiyuraSheetDesc, air_follow) == 160, "SheetDesc.air_follow");
_Static_assert(offsetof(MiyuraSheetDesc, reserved0) == 164, "SheetDesc.reserved0");
_Static_assert(offsetof(MiyuraChainDesc, air_follow) == 132, "ChainDesc.air_follow");
_Static_assert(offsetof(MiyuraChainDesc, stiffness_length) == 136, "ChainDesc.stiffness_length");
_Static_assert(offsetof(MiyuraChainDesc, air_damping) == 140, "ChainDesc.air_damping");
_Static_assert(sizeof(MiyuraSheetColumnAttach) == 80, "SheetColumnAttach size");
_Static_assert(offsetof(MiyuraSheetDebugParticle, pos) == 12, "SheetDebugParticle.pos");
_Static_assert(offsetof(MiyuraSheetDebugParticle, inv_mass) == 24, "SheetDebugParticle.inv_mass");
_Static_assert(offsetof(MiyuraSheetDebugEdge, edge_kind) == 12, "SheetDebugEdge.edge_kind");

static void fill_min_model(MiyuraModelDesc* md, MiyuraChainDesc* ch, MiyuraChainNodeDesc nodes[2]) {
    memset(md, 0, sizeof(*md));
    memset(ch, 0, sizeof(*ch));
    memset(nodes, 0, sizeof(MiyuraChainNodeDesc) * 2);

    nodes[0].struct_size = (uint32_t)sizeof(MiyuraChainNodeDesc);
    nodes[0].flags = MIYURA_NODE_FLAG_PINNED;
    nodes[0].mass = 1.0f;
    nodes[1].struct_size = (uint32_t)sizeof(MiyuraChainNodeDesc);
    nodes[1].rest_local_pos[1] = -0.1f;
    nodes[1].bone_length = 0.1f;
    nodes[1].mass = 1.0f;
    nodes[1].stiffness_mul = 1.0f;
    nodes[1].damping_mul = 1.0f;
    nodes[1].gravity_mul = 1.0f;

    ch->struct_size = (uint32_t)sizeof(MiyuraChainDesc);
    ch->solver_profile = MIYURA_CHAIN_PROFILE_DIRECT_SPRING;
    ch->flags = MIYURA_CHAIN_FLAG_GRAVITY;
    ch->node_count = 2u;
    ch->root_transform_slot = 0;
    ch->ref_frame_slot = -1;
    ch->gravity_scale = 1.0f;
    ch->root_linear_inertia_scale = 1.0f;
    ch->root_angular_inertia_scale = 1.0f;
    ch->nodes = nodes;

    md->struct_size = (uint32_t)sizeof(MiyuraModelDesc);
    md->abi_major = MIYURA_ABI_MAJOR;
    md->abi_minor = MIYURA_ABI_MINOR;
    md->chain_count = 1u;
    md->root_transform_slot_count = 1u;
    md->gravity_mps2[1] = -9.81f;
    md->chains = ch;
}

int main(void) {
    MiyuraVersionInfo info;
    memset(&info, 0, sizeof info);
    info.struct_size = (uint32_t)sizeof info;
    if (miyura_query_version(&info) != MIYURA_OK) return 1;
    if (info.abi_major != 2u || info.abi_minor != 1u) return 2;
    if ((info.feature_flags & MIYURA_FEATURE_SHEET_SOLVER) == 0u) return 12;
    if (info.build_id == NULL || info.build_id[0] == '\0') return 3;
    if (miyura_query_version(NULL) != MIYURA_ERR_INVALID_ARG) return 4;
    if (miyura_destroy(NULL) != MIYURA_OK) return 5;

    MiyuraModelDesc md;
    MiyuraChainDesc ch;
    MiyuraChainNodeDesc nodes[2];
    fill_min_model(&md, &ch, nodes);

    /* Reject v1 model with MIYURA_ERR_UNSUPPORTED_VERSION */
    MiyuraInstance* inst = NULL;
    md.abi_major = 1u;
    if (miyura_create(&md, &inst) != MIYURA_ERR_UNSUPPORTED_VERSION) return 6;
    if (inst != NULL) return 7;

    /* Create valid ABI 2.0 instance */
    md.abi_major = 2u;
    if (miyura_create(&md, &inst) != MIYURA_OK || inst == NULL) return 8;

    /* Reject v1 snapshot version (MIYURAST + version=1) */
    uint8_t v1_snap[96];
    memset(v1_snap, 0, sizeof v1_snap);
    {
        uint64_t magic = MIYURA_SNAPSHOT_MAGIC_U64;
        uint32_t ver1 = 1u;
        uint32_t maj1 = 1u;
        memcpy(v1_snap + 0, &magic, 8);
        memcpy(v1_snap + 8, &ver1, 4);
        memcpy(v1_snap + 12, &maj1, 4);
    }
    if (miyura_snapshot_load(inst, v1_snap, sizeof v1_snap) != MIYURA_ERR_UNSUPPORTED_VERSION) {
        miyura_destroy(inst);
        return 9;
    }

    /* Reject legacy v1 magic snapshot (V1_REJECT negative test) */
    uint8_t legacy_snap[96];
    memset(legacy_snap, 0, sizeof legacy_snap);
    {
        uint64_t legacy_magic = 0x545349474F594F53ULL; /* LEGACY_V1_MAGIC */
        uint32_t ver1 = 1u;
        memcpy(legacy_snap + 0, &legacy_magic, 8);
        memcpy(legacy_snap + 8, &ver1, 4);
    }
    if (miyura_snapshot_load(inst, legacy_snap, sizeof legacy_snap) != MIYURA_ERR_UNSUPPORTED_VERSION) {
        miyura_destroy(inst);
        return 10;
    }

    /* The sheet debug mesh returns MIYURA_ERR_INVALID_ARG when sheet_count == 0 */
    if (miyura_read_sheet_debug_mesh(inst, 0u, NULL, 0u, NULL, NULL, 0u, NULL) != MIYURA_ERR_INVALID_ARG) {
        miyura_destroy(inst);
        return 11;
    }

    miyura_destroy(inst);
    printf("C11 Core ABI 2.0 ok: %s\n", info.build_id);
    return 0;
}
