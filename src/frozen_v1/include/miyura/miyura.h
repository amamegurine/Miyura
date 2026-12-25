// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
#ifndef MIYURA_MIYURA_H
#define MIYURA_MIYURA_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(MIYURA_BUILD_SHARED)
#    define MIYURA_API __declspec(dllexport)
#  elif defined(MIYURA_USE_SHARED)
#    define MIYURA_API __declspec(dllimport)
#  else
#    define MIYURA_API
#  endif
#else
#  if defined(MIYURA_BUILD_SHARED)
#    define MIYURA_API __attribute__((visibility("default")))
#  else
#    define MIYURA_API
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MIYURA_ABI_MAJOR 1u
#define MIYURA_ABI_MINOR 3u
#define MIYURA_PROFILE_VERSION_1 1u
#define MIYURA_PROFILE_VERSION_2 2u

typedef int32_t MiyuraStatus;

#define MIYURA_OK                           ((MiyuraStatus)0)
#define MIYURA_ERR_NULL_POINTER             ((MiyuraStatus)1)
#define MIYURA_ERR_INVALID_STRUCT_SIZE      ((MiyuraStatus)2)
#define MIYURA_ERR_UNSUPPORTED_VERSION      ((MiyuraStatus)3)
#define MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM     ((MiyuraStatus)4)
#define MIYURA_ERR_INVALID_ARGUMENT         ((MiyuraStatus)5)
#define MIYURA_ERR_INVALID_DOMAIN           ((MiyuraStatus)6)
#define MIYURA_ERR_DEGENERATE_TOPOLOGY      ((MiyuraStatus)7)
#define MIYURA_ERR_INVALID_TOPOLOGY_REF     ((MiyuraStatus)8)
#define MIYURA_ERR_LIMIT_EXCEEDED           ((MiyuraStatus)9)
#define MIYURA_ERR_BUFFER_TOO_SMALL         ((MiyuraStatus)10)
#define MIYURA_ERR_INVALID_STATE_BLOB       ((MiyuraStatus)11)
#define MIYURA_ERR_INSTANCE_IN_USE          ((MiyuraStatus)12)
#define MIYURA_ERR_DUPLICATE_HANDLE         ((MiyuraStatus)13)
#define MIYURA_ERR_INCOMPATIBLE_FP_ENV      ((MiyuraStatus)14)
#define MIYURA_ERR_NON_FINITE_COMPUTATION   ((MiyuraStatus)15)
#define MIYURA_ERR_INTERNAL                 ((MiyuraStatus)16)

#define MIYURA_COMPUTE_MODE_AUTO               0u
#define MIYURA_COMPUTE_MODE_SINGLE_CHAIN_ONLY  1u
#define MIYURA_COMPUTE_MODE_GROUP_PREFERRED    2u

#define MIYURA_COLLISION_MODE_POINT_ONLY          0u
#define MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE2  1u
#define MIYURA_COLLISION_MODE_SEGMENT_FROM_NODE1  2u

#define MIYURA_AXIS_ORDER_ZY  0u
#define MIYURA_AXIS_ORDER_YZ  1u

#define MIYURA_RESET_NONE        0u
#define MIYURA_RESET_SAVED_POSE  1u
#define MIYURA_RESET_POSE_LIST   2u

#define MIYURA_COLLIDER_SPHERE     1u
#define MIYURA_COLLIDER_CAPSULE    2u
#define MIYURA_COLLIDER_PLANE      3u
#define MIYURA_COLLIDER_ELLIPSOID  4u
#define MIYURA_COLLIDER_BOX        5u

#define MIYURA_TIME_POLICY_UNSPECIFIED           0u
#define MIYURA_TIME_POLICY_MANUAL_ONLY           1u
#define MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP  2u
#define MIYURA_TIME_POLICY_VARIABLE_DIRECT       3u
#define MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY 4u

#define MIYURA_RUN_MODE_REFERENCE  0u
#define MIYURA_RUN_MODE_FAST       1u

#define MIYURA_MAX_CHAINS                        256u
#define MIYURA_MAX_NODES_PER_CHAIN               512u
#define MIYURA_MIN_NODES_PER_CHAIN               2u
#define MIYURA_MAX_STATIC_COLLIDERS_PER_CHAIN    63u
#define MIYURA_MAX_DYNAMIC_COLLIDERS_PER_FRAME   4096u
#define MIYURA_MAX_COMPANIONS_PER_NODE           16u
#define MIYURA_MAX_COMPANIONS_PER_INSTANCE       4096u
#define MIYURA_MAX_COLLISION_BONES               4096u
#define MIYURA_MAX_WARMUP_ROUNDS                 10000u
#define MIYURA_MAX_SUBSTEPS                      64u
#define MIYURA_BONE_ID_NONE                      0xFFFFFFFFu

#define MIYURA_MAX_EXTENSIONS                    64u
#define MIYURA_MAX_EXTENSION_PARAM_BYTES         16777216u
#define MIYURA_MAX_EXTENSION_FRAME_BYTES         16777216u
#define MIYURA_MAX_EXTENSION_STATE_BYTES         67108864u
#define MIYURA_MAX_EXTENSION_FRAMES              64u
#define MIYURA_INDEX_NONE                        0xFFFFFFFFu

#define MIYURA_EXTENSION_ID_CORE_MAX             0x00007FFFu
#define MIYURA_EXTENSION_ID_PRIVATE_MIN          0x80000000u
#define MIYURA_EXTENSION_ID_PRIVATE_MAX          0xFFFFFFFEu

#define MIYURA_STATS_SOURCE_CREATE      0u
#define MIYURA_STATS_SOURCE_STEP        1u
#define MIYURA_STATS_SOURCE_ADVANCE     2u
#define MIYURA_STATS_SOURCE_WARMUP      3u
#define MIYURA_STATS_SOURCE_LOAD_STATE  4u

#define MIYURA_TIME_DROP_STEP_CLAMP  0x00000001u
#define MIYURA_TIME_DROP_BACKLOG     0x00000002u

#define MIYURA_PIPELINE_SINGLE_CHAIN  0u
#define MIYURA_PIPELINE_GROUP         1u

typedef struct MiyuraInstance MiyuraInstance;

typedef struct MiyuraVec3 {
    float x;
    float y;
    float z;
} MiyuraVec3;

typedef struct MiyuraMat4x4 {
    float m[16];
} MiyuraMat4x4;

typedef struct MiyuraBoneTransform {
    uint32_t     bone_id;
    MiyuraMat4x4 transform;
} MiyuraBoneTransform;

typedef struct MiyuraGroundRect {
    float x_min;
    float z_min;
    float dx;
    float dz;
    float y_in;
    float y_out;
} MiyuraGroundRect;

typedef struct MiyuraCompanionRef {
    uint32_t chain_index;
    uint32_t node_index;
} MiyuraCompanionRef;

typedef struct MiyuraNodeRef {
    uint32_t chain_index;
    uint32_t node_index;
    uint8_t  is_terminal;
    uint8_t  reserved[3];
} MiyuraNodeRef;

typedef struct MiyuraOrientRefDesc {
    uint8_t       enabled;
    uint8_t       reserved[3];
    MiyuraNodeRef target_n;
    MiyuraNodeRef target_u;
    MiyuraNodeRef target_d;
    MiyuraNodeRef target_l;
    MiyuraNodeRef target_r;
    MiyuraMat4x4  local_correction;
} MiyuraOrientRefDesc;

typedef struct MiyuraResetPose {
    MiyuraVec3 local_position;
    MiyuraVec3 local_velocity;
} MiyuraResetPose;

typedef struct MiyuraExtensionVersion {
    uint32_t extension_id;
    uint32_t version;
} MiyuraExtensionVersion;

typedef struct MiyuraStaticCollider {
    uint32_t   type;
    uint32_t   bone_id_a;
    uint32_t   bone_id_b;
    float      radius;
    MiyuraVec3 point_a;
    MiyuraVec3 point_b;
} MiyuraStaticCollider;

typedef struct MiyuraDynamicCollider {
    uint32_t   type;
    float      radius;
    float      friction;
    MiyuraVec3 point_a;
    MiyuraVec3 point_b;
} MiyuraDynamicCollider;

typedef struct MiyuraVersionInfo {
    uint32_t                      struct_size;
    uint16_t                      abi_major;
    uint16_t                      abi_minor;
    uint32_t                      supported_profile_count;
    uint32_t                      supported_extension_count;
    const uint32_t*               supported_profiles;
    const MiyuraExtensionVersion* supported_extensions;
    const char*                   build_id;
} MiyuraVersionInfo;

typedef struct MiyuraInstanceLayout {
    uint32_t struct_size;
    uint32_t chain_count;
    uint32_t external_parent_count;
    uint32_t collision_bone_count;
    uint32_t total_node_count;
    uint32_t total_terminal_count;
    uint32_t state_bytes;
    uint32_t reserved;
} MiyuraInstanceLayout;

typedef struct MiyuraTimeAdapterConfig {
    uint32_t struct_size;
    uint32_t policy;
    float    ref_frame_rate_hz;
    float    fixed_step_ref_frames;
    uint32_t max_substeps;
    float    max_variable_step_ref_frames;
    float    teleport_distance_threshold;
    float    teleport_angle_threshold_rad;
} MiyuraTimeAdapterConfig;

typedef struct MiyuraExtensionSelection {
    uint32_t    struct_size;
    uint32_t    extension_id;
    uint32_t    version;
    uint32_t    params_bytes;
    const void* params;
} MiyuraExtensionSelection;

typedef struct MiyuraNodeDesc {
    uint32_t                  struct_size;
    float                     rest_length;
    float                     collision_radius;
    float                     weight;
    float                     inertia_cancel;
    MiyuraVec3                rest_local_target;
    float                     directional_force_mag;
    float                     directional_force_scale;
    float                     hinge_min[2];
    float                     hinge_max[2];
    uint8_t                   rotation_axis_order;
    uint8_t                   reserved[3];
    uint32_t                  companion_count;
    const MiyuraCompanionRef* companions;
    MiyuraOrientRefDesc       orient_ref;
} MiyuraNodeDesc;

typedef struct MiyuraChainDesc {
    uint32_t                    struct_size;
    uint8_t                     has_external_parent;
    uint8_t                     collision_mode;
    uint8_t                     compute_mode;
    uint8_t                     first_pass_priority;
    uint8_t                     stage_a_refresh_matrices;
    uint8_t                     has_terminal_bone;
    uint8_t                     reserved0[2];
    MiyuraNodeRef               parent_ref;
    uint32_t                    node_count;
    int32_t                     target_chain_index;
    float                       root_radius;
    float                       terminal_length;
    MiyuraVec3                  local_root_offset;
    MiyuraVec3                  base_root_rotation;
    MiyuraVec3                  init_root_rotation;
    MiyuraVec3                  directional_force_dir_local;
    float                       gravity;
    float                       stiffness;
    float                       wind_coeff;
    float                       chain_friction;
    float                       air_resistance;
    float                       wetness;
    float                       move_cancel;
    uint32_t                    primary_collider_count;
    uint32_t                    secondary_env_collider_count;
    uint32_t                    reserved1;
    const MiyuraNodeDesc*       nodes;
    const MiyuraStaticCollider* primary_colliders;
    const MiyuraStaticCollider* secondary_env_colliders;
} MiyuraChainDesc;

typedef struct MiyuraChainDescEx {
    MiyuraChainDesc base;
    const uint8_t*  primary_collider_min_node;
    const uint8_t*  secondary_env_collider_min_node;
    uint32_t        flags;
    uint32_t        reserved2;
    const uint8_t*  primary_collider_ref_flags;
    const uint8_t*  secondary_env_collider_ref_flags;
    uint32_t        retention_k;
    uint32_t        reserved3;
    const uint64_t* primary_collider_node_exclude_mask;
    const uint64_t* secondary_env_collider_node_exclude_mask;
} MiyuraChainDescEx;

#define MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT 0x01u
#define MIYURA_COLLIDER_REF_FLAGS_KNOWN    0x01u

#define MIYURA_CHAIN_FLAG_ZERO_INJECT      0x00000001u
#define MIYURA_CHAIN_FLAG_PASSIVE_STIFF    0x00000002u
#define MIYURA_CHAIN_FLAG_POST_P3_STATIC   0x00000004u
#define MIYURA_CHAIN_FLAG_X9_SHELL_OUTWARD 0x00000008u
#define MIYURA_CHAIN_FLAG_HINGE_YIELD      0x00000010u
#define MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS 0x00000020u
#define MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP 0x00000040u
#define MIYURA_CHAIN_FLAGS_KNOWN           0x0000007Fu

typedef struct MiyuraModelDesc {
    uint32_t               struct_size;
    uint32_t               chain_count;
    const MiyuraChainDesc* chains;
} MiyuraModelDesc;

typedef struct MiyuraInstanceConfig {
    uint32_t                        struct_size;
    uint32_t                        profile_version;
    uint32_t                        run_mode;
    uint32_t                        extension_count;
    const MiyuraModelDesc*          model;
    const MiyuraExtensionSelection* extensions;
    MiyuraTimeAdapterConfig         time_adapter;
    uint32_t                        diag_flags;
    uint32_t                        diag_reserved;
} MiyuraInstanceConfig;

#define MIYURA_DIAG_RESIDUALS 0x00000001u
#define MIYURA_DIAG_FLAGS_KNOWN 0x00000001u

typedef struct MiyuraChainFrameControl {
    uint32_t               struct_size;
    MiyuraVec3             scale;
    MiyuraVec3             wind_override;
    uint8_t                has_wind_override;
    uint8_t                reset_mode;
    uint8_t                enable_secondary_env;
    uint8_t                skip_static_collision;
    float                  move_cancel_override;
    MiyuraGroundRect       ground_rect;
    uint32_t               dynamic_collider_offset;
    uint32_t               dynamic_collider_count;
    uint32_t               reset_pose_count;
    const MiyuraResetPose* reset_poses;
    const MiyuraVec3*      node_external_forces;
} MiyuraChainFrameControl;

typedef struct MiyuraExtensionFrameBlock {
    uint32_t    struct_size;
    uint32_t    extension_id;
    uint32_t    data_bytes;
    uint32_t    reserved;
    const void* data;
} MiyuraExtensionFrameBlock;

typedef struct MiyuraFrameInput {
    uint32_t                       struct_size;
    uint8_t                        pause;
    uint8_t                        skip;
    uint8_t                        reserved[2];
    uint64_t                       frame_index;
    float                          dt;
    MiyuraVec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    const MiyuraMat4x4*            external_parent_transforms;
    const MiyuraChainFrameControl* chains;
    const MiyuraBoneTransform*     collision_bones;
    const MiyuraDynamicCollider*   dynamic_colliders;
    uint32_t                         extension_frame_count;
    uint32_t                         reserved2;
    const MiyuraExtensionFrameBlock* extension_frames;
} MiyuraFrameInput;

typedef struct MiyuraWarmupInput {
    uint32_t                       struct_size;
    MiyuraVec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    const MiyuraMat4x4*            external_parent_transforms;
    const MiyuraChainFrameControl* chains;
    const MiyuraBoneTransform*     collision_bones;
    const MiyuraDynamicCollider*   dynamic_colliders;
} MiyuraWarmupInput;

typedef struct MiyuraTimeAdvanceInput {
    uint32_t                       struct_size;
    uint8_t                        pause;
    uint8_t                        skip;
    uint8_t                        force_teleport_reset;
    uint8_t                        reserved0;
    MiyuraVec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    uint32_t                       reserved1;
    const MiyuraMat4x4*            external_parent_transforms;
    const MiyuraChainFrameControl* chains;
    const MiyuraBoneTransform*     collision_bones;
    const MiyuraDynamicCollider*   dynamic_colliders;
    uint32_t                         extension_frame_count;
    uint32_t                         reserved2;
    const MiyuraExtensionFrameBlock* extension_frames;
} MiyuraTimeAdvanceInput;

typedef struct MiyuraFrameOutput {
    uint32_t      struct_size;
    uint32_t      node_capacity;
    uint32_t      terminal_capacity;
    uint32_t      reserved;
    MiyuraVec3*   node_positions;
    MiyuraMat4x4* node_matrices_unscaled;
    MiyuraMat4x4* node_matrices_scaled;
    MiyuraMat4x4* terminal_matrices_unscaled;
    MiyuraMat4x4* terminal_matrices_scaled;
} MiyuraFrameOutput;

typedef struct MiyuraErrorDetail {
    uint32_t     struct_size;
    MiyuraStatus status;
    int32_t      chain_index;
    int32_t      node_index;
    int32_t      item_index;
    uint32_t     field_code;
    uint32_t     stage;
    uint32_t     substage;
    int32_t      element_index;
} MiyuraErrorDetail;

typedef struct MiyuraChainInfo {
    uint32_t struct_size;
    uint32_t chain_index;
    uint32_t first_node_index;
    uint32_t node_count;
    uint32_t terminal_index;
    uint32_t external_parent_index;
    int32_t  parent_chain_index;
    int32_t  parent_node_index;
    int32_t  target_chain_index;
    uint32_t primary_collider_count;
    uint32_t secondary_env_collider_count;
    uint32_t companion_total;
    uint32_t orient_ref_count;
    uint8_t  parent_is_terminal;
    uint8_t  has_external_parent;
    uint8_t  has_terminal_bone;
    uint8_t  collision_mode;
    uint8_t  compute_mode;
    uint8_t  pipeline;
    uint8_t  first_pass_priority;
    uint8_t  stage_a_refresh_matrices;
} MiyuraChainInfo;

typedef struct MiyuraFrameStats {
    uint32_t struct_size;
    int32_t  chain_index;
    uint32_t source;
    uint32_t internal_steps;
    uint64_t completed_steps_at_record;
    uint32_t saturation_mask;
    uint32_t reserved0;
    uint32_t point_hits_dynamic;
    uint32_t point_hits_primary;
    uint32_t point_hits_secondary;
    uint32_t segment_hits_primary;
    uint32_t segment_hits_secondary;
    uint32_t target_repel_nodes;
    uint32_t ground_projection_hits;
    uint32_t hinge_clamps;
    uint32_t speed_cap_hits;
    uint32_t reserved1;
    uint32_t residual_mask;
    uint32_t conflict_count;
    float    max_residual[12];
    uint32_t viol_count[12];
    uint8_t  worst_writer[12];
    uint32_t reserved2;
    float    time_dropped_ref_frames;
    uint32_t time_drop_mask;
    float    time_dropped_total_ref_frames;
    uint32_t reserved3;
} MiyuraFrameStats;

typedef struct MiyuraDigestSet {
    uint32_t struct_size;
    uint8_t  model_digest[32];
    uint8_t  config_ext_digest[32];
    uint8_t  topology_digest[32];
    uint8_t  config_topology_digest[32];
    uint8_t  params_digest[32];
} MiyuraDigestSet;

MIYURA_API MiyuraStatus miyura_query_version(MiyuraVersionInfo* out_info);

MIYURA_API MiyuraStatus miyura_query_instance_layout(const MiyuraInstance* instance,
                                                     MiyuraInstanceLayout* out_layout);
MIYURA_API MiyuraStatus miyura_compute_model_digest(const MiyuraModelDesc* model,
                                                    uint32_t profile_version,
                                                    uint8_t out_digest[32]);

MIYURA_API MiyuraStatus miyura_create(const MiyuraInstanceConfig* config,
                                      MiyuraInstance** out_instance);
MIYURA_API MiyuraStatus miyura_destroy(MiyuraInstance* instance);

MIYURA_API MiyuraStatus miyura_warmup(MiyuraInstance* instance,
                                      const MiyuraWarmupInput* input,
                                      uint32_t rounds,
                                      MiyuraFrameOutput* out_optional);
MIYURA_API MiyuraStatus miyura_set_deferred_warmup(MiyuraInstance* instance, int32_t rounds);
MIYURA_API MiyuraStatus miyura_get_deferred_warmup(const MiyuraInstance* instance,
                                                   int32_t* out_rounds);

MIYURA_API MiyuraStatus miyura_step(MiyuraInstance* instance,
                                    const MiyuraFrameInput* input,
                                    MiyuraFrameOutput* out);
MIYURA_API MiyuraStatus miyura_step_batch(MiyuraInstance* const* instances,
                                          const MiyuraFrameInput* inputs,
                                          MiyuraFrameOutput* outputs,
                                          uint32_t count,
                                          uint32_t* out_first_error_index);

MIYURA_API MiyuraStatus miyura_read_output(const MiyuraInstance* instance,
                                           MiyuraFrameOutput* out);

MIYURA_API MiyuraStatus miyura_query_state_size(const MiyuraInstance* instance,
                                                uint32_t* out_bytes);
MIYURA_API MiyuraStatus miyura_save_state(const MiyuraInstance* instance,
                                          void* out_buffer,
                                          uint32_t buffer_bytes);
MIYURA_API MiyuraStatus miyura_load_state(MiyuraInstance* instance,
                                          const void* buffer,
                                          uint32_t buffer_bytes);
MIYURA_API MiyuraStatus miyura_compare_state(const MiyuraInstance* a,
                                             const MiyuraInstance* b,
                                             uint8_t* out_equal);

MIYURA_API MiyuraStatus miyura_advance_time(MiyuraInstance* instance,
                                            float delta_seconds,
                                            const MiyuraTimeAdvanceInput* input,
                                            MiyuraFrameOutput* out,
                                            uint32_t* out_substeps_executed);

MIYURA_API MiyuraStatus miyura_validate_config(const MiyuraInstanceConfig* config,
                                               MiyuraErrorDetail* out);

MIYURA_API MiyuraStatus miyura_query_chain_info(const MiyuraInstance* instance,
                                                uint32_t chain_index,
                                                MiyuraChainInfo* out);

MIYURA_API MiyuraStatus miyura_read_frame_stats(const MiyuraInstance* instance,
                                                int32_t chain_index,
                                                MiyuraFrameStats* out);

MIYURA_API MiyuraStatus miyura_update_params(MiyuraInstance* instance,
                                             const MiyuraInstanceConfig* new_config,
                                             MiyuraErrorDetail* out_detail);

MIYURA_API MiyuraStatus miyura_query_digests(const MiyuraInstance* instance,
                                             MiyuraDigestSet* out);

#ifdef __cplusplus
}
#endif

#if defined(__cplusplus)
#  define MIYURA_STATIC_ASSERT(c, m) static_assert((c), m)
#  define MIYURA_ALIGNOF(t) alignof(t)
#else
#  define MIYURA_STATIC_ASSERT(c, m) _Static_assert((c), m)
#  define MIYURA_ALIGNOF(t) _Alignof(t)
#endif

MIYURA_STATIC_ASSERT(sizeof(float) == 4, "sizeof(float) must be 4");

#define MIYURA_CHECK_SIZE(t, s, a) \
    MIYURA_STATIC_ASSERT(sizeof(t) == (s), #t " size"); \
    MIYURA_STATIC_ASSERT(MIYURA_ALIGNOF(t) == (a), #t " align")
#define MIYURA_CHECK_OFF(t, f, o) \
    MIYURA_STATIC_ASSERT(offsetof(t, f) == (o), #t "." #f " offset")

MIYURA_CHECK_SIZE(MiyuraVec3, 12, 4);
MIYURA_CHECK_OFF(MiyuraVec3, x, 0);
MIYURA_CHECK_OFF(MiyuraVec3, y, 4);
MIYURA_CHECK_OFF(MiyuraVec3, z, 8);

MIYURA_CHECK_SIZE(MiyuraMat4x4, 64, 4);
MIYURA_CHECK_OFF(MiyuraMat4x4, m, 0);

MIYURA_CHECK_SIZE(MiyuraBoneTransform, 68, 4);
MIYURA_CHECK_OFF(MiyuraBoneTransform, bone_id, 0);
MIYURA_CHECK_OFF(MiyuraBoneTransform, transform, 4);

MIYURA_CHECK_SIZE(MiyuraGroundRect, 24, 4);
MIYURA_CHECK_OFF(MiyuraGroundRect, x_min, 0);
MIYURA_CHECK_OFF(MiyuraGroundRect, z_min, 4);
MIYURA_CHECK_OFF(MiyuraGroundRect, dx, 8);
MIYURA_CHECK_OFF(MiyuraGroundRect, dz, 12);
MIYURA_CHECK_OFF(MiyuraGroundRect, y_in, 16);
MIYURA_CHECK_OFF(MiyuraGroundRect, y_out, 20);

MIYURA_CHECK_SIZE(MiyuraCompanionRef, 8, 4);
MIYURA_CHECK_OFF(MiyuraCompanionRef, chain_index, 0);
MIYURA_CHECK_OFF(MiyuraCompanionRef, node_index, 4);

MIYURA_CHECK_SIZE(MiyuraNodeRef, 12, 4);
MIYURA_CHECK_OFF(MiyuraNodeRef, chain_index, 0);
MIYURA_CHECK_OFF(MiyuraNodeRef, node_index, 4);
MIYURA_CHECK_OFF(MiyuraNodeRef, is_terminal, 8);
MIYURA_CHECK_OFF(MiyuraNodeRef, reserved, 9);

MIYURA_CHECK_SIZE(MiyuraOrientRefDesc, 128, 4);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, enabled, 0);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, reserved, 1);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, target_n, 4);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, target_u, 16);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, target_d, 28);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, target_l, 40);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, target_r, 52);
MIYURA_CHECK_OFF(MiyuraOrientRefDesc, local_correction, 64);

MIYURA_CHECK_SIZE(MiyuraResetPose, 24, 4);
MIYURA_CHECK_OFF(MiyuraResetPose, local_position, 0);
MIYURA_CHECK_OFF(MiyuraResetPose, local_velocity, 12);

MIYURA_CHECK_SIZE(MiyuraExtensionVersion, 8, 4);
MIYURA_CHECK_OFF(MiyuraExtensionVersion, extension_id, 0);
MIYURA_CHECK_OFF(MiyuraExtensionVersion, version, 4);

MIYURA_CHECK_SIZE(MiyuraStaticCollider, 40, 4);
MIYURA_CHECK_OFF(MiyuraStaticCollider, type, 0);
MIYURA_CHECK_OFF(MiyuraStaticCollider, bone_id_a, 4);
MIYURA_CHECK_OFF(MiyuraStaticCollider, bone_id_b, 8);
MIYURA_CHECK_OFF(MiyuraStaticCollider, radius, 12);
MIYURA_CHECK_OFF(MiyuraStaticCollider, point_a, 16);
MIYURA_CHECK_OFF(MiyuraStaticCollider, point_b, 28);

MIYURA_CHECK_SIZE(MiyuraDynamicCollider, 36, 4);
MIYURA_CHECK_OFF(MiyuraDynamicCollider, type, 0);
MIYURA_CHECK_OFF(MiyuraDynamicCollider, radius, 4);
MIYURA_CHECK_OFF(MiyuraDynamicCollider, friction, 8);
MIYURA_CHECK_OFF(MiyuraDynamicCollider, point_a, 12);
MIYURA_CHECK_OFF(MiyuraDynamicCollider, point_b, 24);

MIYURA_CHECK_SIZE(MiyuraInstanceLayout, 32, 4);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, chain_count, 4);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, external_parent_count, 8);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, collision_bone_count, 12);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, total_node_count, 16);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, total_terminal_count, 20);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, state_bytes, 24);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, reserved, 28);

MIYURA_CHECK_SIZE(MiyuraTimeAdapterConfig, 32, 4);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, policy, 4);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, ref_frame_rate_hz, 8);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, fixed_step_ref_frames, 12);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, max_substeps, 16);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, max_variable_step_ref_frames, 20);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, teleport_distance_threshold, 24);
MIYURA_CHECK_OFF(MiyuraTimeAdapterConfig, teleport_angle_threshold_rad, 28);

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFu
MIYURA_CHECK_SIZE(MiyuraVersionInfo, 40, 8);
MIYURA_CHECK_OFF(MiyuraVersionInfo, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraVersionInfo, abi_major, 4);
MIYURA_CHECK_OFF(MiyuraVersionInfo, abi_minor, 6);
MIYURA_CHECK_OFF(MiyuraVersionInfo, supported_profile_count, 8);
MIYURA_CHECK_OFF(MiyuraVersionInfo, supported_extension_count, 12);
MIYURA_CHECK_OFF(MiyuraVersionInfo, supported_profiles, 16);
MIYURA_CHECK_OFF(MiyuraVersionInfo, supported_extensions, 24);
MIYURA_CHECK_OFF(MiyuraVersionInfo, build_id, 32);

MIYURA_CHECK_SIZE(MiyuraExtensionSelection, 24, 8);
MIYURA_CHECK_OFF(MiyuraExtensionSelection, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraExtensionSelection, extension_id, 4);
MIYURA_CHECK_OFF(MiyuraExtensionSelection, version, 8);
MIYURA_CHECK_OFF(MiyuraExtensionSelection, params_bytes, 12);
MIYURA_CHECK_OFF(MiyuraExtensionSelection, params, 16);

MIYURA_CHECK_SIZE(MiyuraNodeDesc, 200, 8);
MIYURA_CHECK_OFF(MiyuraNodeDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraNodeDesc, rest_length, 4);
MIYURA_CHECK_OFF(MiyuraNodeDesc, collision_radius, 8);
MIYURA_CHECK_OFF(MiyuraNodeDesc, weight, 12);
MIYURA_CHECK_OFF(MiyuraNodeDesc, inertia_cancel, 16);
MIYURA_CHECK_OFF(MiyuraNodeDesc, rest_local_target, 20);
MIYURA_CHECK_OFF(MiyuraNodeDesc, directional_force_mag, 32);
MIYURA_CHECK_OFF(MiyuraNodeDesc, directional_force_scale, 36);
MIYURA_CHECK_OFF(MiyuraNodeDesc, hinge_min, 40);
MIYURA_CHECK_OFF(MiyuraNodeDesc, hinge_max, 48);
MIYURA_CHECK_OFF(MiyuraNodeDesc, rotation_axis_order, 56);
MIYURA_CHECK_OFF(MiyuraNodeDesc, reserved, 57);
MIYURA_CHECK_OFF(MiyuraNodeDesc, companion_count, 60);
MIYURA_CHECK_OFF(MiyuraNodeDesc, companions, 64);
MIYURA_CHECK_OFF(MiyuraNodeDesc, orient_ref, 72);

MIYURA_CHECK_SIZE(MiyuraChainDesc, 152, 8);
MIYURA_CHECK_OFF(MiyuraChainDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraChainDesc, has_external_parent, 4);
MIYURA_CHECK_OFF(MiyuraChainDesc, collision_mode, 5);
MIYURA_CHECK_OFF(MiyuraChainDesc, compute_mode, 6);
MIYURA_CHECK_OFF(MiyuraChainDesc, first_pass_priority, 7);
MIYURA_CHECK_OFF(MiyuraChainDesc, stage_a_refresh_matrices, 8);
MIYURA_CHECK_OFF(MiyuraChainDesc, has_terminal_bone, 9);
MIYURA_CHECK_OFF(MiyuraChainDesc, reserved0, 10);
MIYURA_CHECK_OFF(MiyuraChainDesc, parent_ref, 12);
MIYURA_CHECK_OFF(MiyuraChainDesc, node_count, 24);
MIYURA_CHECK_OFF(MiyuraChainDesc, target_chain_index, 28);
MIYURA_CHECK_OFF(MiyuraChainDesc, root_radius, 32);
MIYURA_CHECK_OFF(MiyuraChainDesc, terminal_length, 36);
MIYURA_CHECK_OFF(MiyuraChainDesc, local_root_offset, 40);
MIYURA_CHECK_OFF(MiyuraChainDesc, base_root_rotation, 52);
MIYURA_CHECK_OFF(MiyuraChainDesc, init_root_rotation, 64);
MIYURA_CHECK_OFF(MiyuraChainDesc, directional_force_dir_local, 76);
MIYURA_CHECK_OFF(MiyuraChainDesc, gravity, 88);
MIYURA_CHECK_OFF(MiyuraChainDesc, stiffness, 92);
MIYURA_CHECK_OFF(MiyuraChainDesc, wind_coeff, 96);
MIYURA_CHECK_OFF(MiyuraChainDesc, chain_friction, 100);
MIYURA_CHECK_OFF(MiyuraChainDesc, air_resistance, 104);
MIYURA_CHECK_OFF(MiyuraChainDesc, wetness, 108);
MIYURA_CHECK_OFF(MiyuraChainDesc, move_cancel, 112);
MIYURA_CHECK_OFF(MiyuraChainDesc, primary_collider_count, 116);
MIYURA_CHECK_OFF(MiyuraChainDesc, secondary_env_collider_count, 120);
MIYURA_CHECK_OFF(MiyuraChainDesc, reserved1, 124);
MIYURA_CHECK_OFF(MiyuraChainDesc, nodes, 128);
MIYURA_CHECK_OFF(MiyuraChainDesc, primary_colliders, 136);
MIYURA_CHECK_OFF(MiyuraChainDesc, secondary_env_colliders, 144);

MIYURA_CHECK_SIZE(MiyuraChainDescEx, 216, 8);
MIYURA_CHECK_OFF(MiyuraChainDescEx, base, 0);
MIYURA_CHECK_OFF(MiyuraChainDescEx, primary_collider_min_node, 152);
MIYURA_CHECK_OFF(MiyuraChainDescEx, secondary_env_collider_min_node, 160);
MIYURA_CHECK_OFF(MiyuraChainDescEx, flags, 168);
MIYURA_CHECK_OFF(MiyuraChainDescEx, reserved2, 172);
MIYURA_CHECK_OFF(MiyuraChainDescEx, primary_collider_ref_flags, 176);
MIYURA_CHECK_OFF(MiyuraChainDescEx, secondary_env_collider_ref_flags, 184);
MIYURA_CHECK_OFF(MiyuraChainDescEx, retention_k, 192);
MIYURA_CHECK_OFF(MiyuraChainDescEx, reserved3, 196);
MIYURA_CHECK_OFF(MiyuraChainDescEx, primary_collider_node_exclude_mask, 200);
MIYURA_CHECK_OFF(MiyuraChainDescEx, secondary_env_collider_node_exclude_mask, 208);

MIYURA_CHECK_SIZE(MiyuraModelDesc, 16, 8);
MIYURA_CHECK_OFF(MiyuraModelDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraModelDesc, chain_count, 4);
MIYURA_CHECK_OFF(MiyuraModelDesc, chains, 8);

MIYURA_CHECK_SIZE(MiyuraInstanceConfig, 72, 8);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, profile_version, 4);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, run_mode, 8);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, extension_count, 12);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, model, 16);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, extensions, 24);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, time_adapter, 32);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, diag_flags, 64);
MIYURA_CHECK_OFF(MiyuraInstanceConfig, diag_reserved, 68);

MIYURA_CHECK_SIZE(MiyuraChainFrameControl, 88, 8);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, scale, 4);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, wind_override, 16);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, has_wind_override, 28);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, reset_mode, 29);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, enable_secondary_env, 30);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, skip_static_collision, 31);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, move_cancel_override, 32);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, ground_rect, 36);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, dynamic_collider_offset, 60);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, dynamic_collider_count, 64);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, reset_pose_count, 68);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, reset_poses, 72);
MIYURA_CHECK_OFF(MiyuraChainFrameControl, node_external_forces, 80);

MIYURA_CHECK_SIZE(MiyuraExtensionFrameBlock, 24, 8);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, extension_id, 4);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, data_bytes, 8);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, reserved, 12);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, data, 16);

MIYURA_CHECK_SIZE(MiyuraFrameInput, 96, 8);
MIYURA_CHECK_OFF(MiyuraFrameInput, extension_frame_count, 80);
MIYURA_CHECK_OFF(MiyuraFrameInput, reserved2, 84);
MIYURA_CHECK_OFF(MiyuraFrameInput, extension_frames, 88);
MIYURA_CHECK_OFF(MiyuraFrameInput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameInput, pause, 4);
MIYURA_CHECK_OFF(MiyuraFrameInput, skip, 5);
MIYURA_CHECK_OFF(MiyuraFrameInput, reserved, 6);
MIYURA_CHECK_OFF(MiyuraFrameInput, frame_index, 8);
MIYURA_CHECK_OFF(MiyuraFrameInput, dt, 16);
MIYURA_CHECK_OFF(MiyuraFrameInput, role_wind, 20);
MIYURA_CHECK_OFF(MiyuraFrameInput, external_parent_count, 32);
MIYURA_CHECK_OFF(MiyuraFrameInput, chain_count, 36);
MIYURA_CHECK_OFF(MiyuraFrameInput, collision_bone_count, 40);
MIYURA_CHECK_OFF(MiyuraFrameInput, dynamic_collider_count, 44);
MIYURA_CHECK_OFF(MiyuraFrameInput, external_parent_transforms, 48);
MIYURA_CHECK_OFF(MiyuraFrameInput, chains, 56);
MIYURA_CHECK_OFF(MiyuraFrameInput, collision_bones, 64);
MIYURA_CHECK_OFF(MiyuraFrameInput, dynamic_colliders, 72);

MIYURA_CHECK_SIZE(MiyuraWarmupInput, 64, 8);
MIYURA_CHECK_OFF(MiyuraWarmupInput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraWarmupInput, role_wind, 4);
MIYURA_CHECK_OFF(MiyuraWarmupInput, external_parent_count, 16);
MIYURA_CHECK_OFF(MiyuraWarmupInput, chain_count, 20);
MIYURA_CHECK_OFF(MiyuraWarmupInput, collision_bone_count, 24);
MIYURA_CHECK_OFF(MiyuraWarmupInput, dynamic_collider_count, 28);
MIYURA_CHECK_OFF(MiyuraWarmupInput, external_parent_transforms, 32);
MIYURA_CHECK_OFF(MiyuraWarmupInput, chains, 40);
MIYURA_CHECK_OFF(MiyuraWarmupInput, collision_bones, 48);
MIYURA_CHECK_OFF(MiyuraWarmupInput, dynamic_colliders, 56);

MIYURA_CHECK_SIZE(MiyuraTimeAdvanceInput, 88, 8);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, extension_frame_count, 72);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, reserved2, 76);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, extension_frames, 80);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, pause, 4);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, skip, 5);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, force_teleport_reset, 6);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, reserved0, 7);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, role_wind, 8);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, external_parent_count, 20);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, chain_count, 24);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, collision_bone_count, 28);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, dynamic_collider_count, 32);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, reserved1, 36);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, external_parent_transforms, 40);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, chains, 48);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, collision_bones, 56);
MIYURA_CHECK_OFF(MiyuraTimeAdvanceInput, dynamic_colliders, 64);

MIYURA_CHECK_SIZE(MiyuraFrameOutput, 56, 8);
MIYURA_CHECK_OFF(MiyuraFrameOutput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameOutput, node_capacity, 4);
MIYURA_CHECK_OFF(MiyuraFrameOutput, terminal_capacity, 8);
MIYURA_CHECK_OFF(MiyuraFrameOutput, reserved, 12);
MIYURA_CHECK_OFF(MiyuraFrameOutput, node_positions, 16);
MIYURA_CHECK_OFF(MiyuraFrameOutput, node_matrices_unscaled, 24);
MIYURA_CHECK_OFF(MiyuraFrameOutput, node_matrices_scaled, 32);
MIYURA_CHECK_OFF(MiyuraFrameOutput, terminal_matrices_unscaled, 40);
MIYURA_CHECK_OFF(MiyuraFrameOutput, terminal_matrices_scaled, 48);
#endif

MIYURA_CHECK_SIZE(MiyuraErrorDetail, 36, 4);
MIYURA_CHECK_OFF(MiyuraErrorDetail, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraErrorDetail, status, 4);
MIYURA_CHECK_OFF(MiyuraErrorDetail, chain_index, 8);
MIYURA_CHECK_OFF(MiyuraErrorDetail, node_index, 12);
MIYURA_CHECK_OFF(MiyuraErrorDetail, item_index, 16);
MIYURA_CHECK_OFF(MiyuraErrorDetail, field_code, 20);
MIYURA_CHECK_OFF(MiyuraErrorDetail, stage, 24);
MIYURA_CHECK_OFF(MiyuraErrorDetail, substage, 28);
MIYURA_CHECK_OFF(MiyuraErrorDetail, element_index, 32);

MIYURA_CHECK_SIZE(MiyuraChainInfo, 60, 4);
MIYURA_CHECK_OFF(MiyuraChainInfo, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraChainInfo, chain_index, 4);
MIYURA_CHECK_OFF(MiyuraChainInfo, first_node_index, 8);
MIYURA_CHECK_OFF(MiyuraChainInfo, node_count, 12);
MIYURA_CHECK_OFF(MiyuraChainInfo, terminal_index, 16);
MIYURA_CHECK_OFF(MiyuraChainInfo, external_parent_index, 20);
MIYURA_CHECK_OFF(MiyuraChainInfo, parent_chain_index, 24);
MIYURA_CHECK_OFF(MiyuraChainInfo, parent_node_index, 28);
MIYURA_CHECK_OFF(MiyuraChainInfo, target_chain_index, 32);
MIYURA_CHECK_OFF(MiyuraChainInfo, primary_collider_count, 36);
MIYURA_CHECK_OFF(MiyuraChainInfo, secondary_env_collider_count, 40);
MIYURA_CHECK_OFF(MiyuraChainInfo, companion_total, 44);
MIYURA_CHECK_OFF(MiyuraChainInfo, orient_ref_count, 48);
MIYURA_CHECK_OFF(MiyuraChainInfo, parent_is_terminal, 52);
MIYURA_CHECK_OFF(MiyuraChainInfo, has_external_parent, 53);
MIYURA_CHECK_OFF(MiyuraChainInfo, has_terminal_bone, 54);
MIYURA_CHECK_OFF(MiyuraChainInfo, collision_mode, 55);
MIYURA_CHECK_OFF(MiyuraChainInfo, compute_mode, 56);
MIYURA_CHECK_OFF(MiyuraChainInfo, pipeline, 57);
MIYURA_CHECK_OFF(MiyuraChainInfo, first_pass_priority, 58);
MIYURA_CHECK_OFF(MiyuraChainInfo, stage_a_refresh_matrices, 59);

MIYURA_CHECK_SIZE(MiyuraFrameStats, 208, 8);
MIYURA_CHECK_OFF(MiyuraFrameStats, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameStats, chain_index, 4);
MIYURA_CHECK_OFF(MiyuraFrameStats, source, 8);
MIYURA_CHECK_OFF(MiyuraFrameStats, internal_steps, 12);
MIYURA_CHECK_OFF(MiyuraFrameStats, completed_steps_at_record, 16);
MIYURA_CHECK_OFF(MiyuraFrameStats, saturation_mask, 24);
MIYURA_CHECK_OFF(MiyuraFrameStats, reserved0, 28);
MIYURA_CHECK_OFF(MiyuraFrameStats, point_hits_dynamic, 32);
MIYURA_CHECK_OFF(MiyuraFrameStats, point_hits_primary, 36);
MIYURA_CHECK_OFF(MiyuraFrameStats, point_hits_secondary, 40);
MIYURA_CHECK_OFF(MiyuraFrameStats, segment_hits_primary, 44);
MIYURA_CHECK_OFF(MiyuraFrameStats, segment_hits_secondary, 48);
MIYURA_CHECK_OFF(MiyuraFrameStats, target_repel_nodes, 52);
MIYURA_CHECK_OFF(MiyuraFrameStats, ground_projection_hits, 56);
MIYURA_CHECK_OFF(MiyuraFrameStats, hinge_clamps, 60);
MIYURA_CHECK_OFF(MiyuraFrameStats, speed_cap_hits, 64);
MIYURA_CHECK_OFF(MiyuraFrameStats, reserved1, 68);
MIYURA_CHECK_OFF(MiyuraFrameStats, residual_mask, 72);
MIYURA_CHECK_OFF(MiyuraFrameStats, conflict_count, 76);
MIYURA_CHECK_OFF(MiyuraFrameStats, max_residual, 80);
MIYURA_CHECK_OFF(MiyuraFrameStats, viol_count, 128);
MIYURA_CHECK_OFF(MiyuraFrameStats, worst_writer, 176);
MIYURA_CHECK_OFF(MiyuraFrameStats, reserved2, 188);
MIYURA_CHECK_OFF(MiyuraFrameStats, time_dropped_ref_frames, 192);
MIYURA_CHECK_OFF(MiyuraFrameStats, time_drop_mask, 196);
MIYURA_CHECK_OFF(MiyuraFrameStats, time_dropped_total_ref_frames, 200);
MIYURA_CHECK_OFF(MiyuraFrameStats, reserved3, 204);

MIYURA_CHECK_SIZE(MiyuraDigestSet, 164, 4);
MIYURA_CHECK_OFF(MiyuraDigestSet, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraDigestSet, model_digest, 4);
MIYURA_CHECK_OFF(MiyuraDigestSet, config_ext_digest, 36);
MIYURA_CHECK_OFF(MiyuraDigestSet, topology_digest, 68);
MIYURA_CHECK_OFF(MiyuraDigestSet, config_topology_digest, 100);
MIYURA_CHECK_OFF(MiyuraDigestSet, params_digest, 132);

#undef MIYURA_CHECK_SIZE
#undef MIYURA_CHECK_OFF

#endif
