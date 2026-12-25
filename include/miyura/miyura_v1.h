// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
/* Core ABI 1.3 as the v1 family of the 2.1 library: the frozen 0.1.1 backend behind
 * behaviour profiles 1 and 2. Every function and structure is the ABI 1.3 one, byte for byte, renamed
 * miyura_v1_* / MiyuraV1* / MIYURA_V1_*; statuses are 1.x values. Handles come from miyura_v1_create or
 * from miyura_create_ex with profile 1 or 2 (the same handle kind); a profile-3 handle passed here gets
 * MIYURA_V1_ERR_INVALID_ARGUMENT. Generated from the 0.1.1 header. */
#ifndef MIYURA_V1_MIYURA_H
#define MIYURA_V1_MIYURA_H

#include <stddef.h>
#include <stdint.h>

/* ---- 导出宏 ---- */
#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(MIYURA_BUILD_SHARED)
#    define MIYURA_V1_API __declspec(dllexport)
#  elif defined(MIYURA_USE_SHARED)
#    define MIYURA_V1_API __declspec(dllimport)
#  else
#    define MIYURA_V1_API
#  endif
#else
#  if defined(MIYURA_BUILD_SHARED)
#    define MIYURA_V1_API __attribute__((visibility("default")))
#  else
#    define MIYURA_V1_API
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ======================================================================
 * 版本
 * ==================================================================== */
#define MIYURA_V1_ABI_MAJOR 1u
#define MIYURA_V1_ABI_MINOR 3u /* ABI 1.3 */
#define MIYURA_V1_PROFILE_VERSION_1 1u
#define MIYURA_V1_PROFILE_VERSION_2 2u /* 行为档案 2 */

/* ======================================================================
 * 错误码（ABI v1 冻结 17 项）
 * ==================================================================== */
typedef int32_t MiyuraV1Status;

#define MIYURA_V1_OK                           ((MiyuraV1Status)0)
#define MIYURA_V1_ERR_NULL_POINTER             ((MiyuraV1Status)1)
#define MIYURA_V1_ERR_INVALID_STRUCT_SIZE      ((MiyuraV1Status)2)
#define MIYURA_V1_ERR_UNSUPPORTED_VERSION      ((MiyuraV1Status)3)
#define MIYURA_V1_ERR_UNKNOWN_FLAG_OR_ENUM     ((MiyuraV1Status)4)
#define MIYURA_V1_ERR_INVALID_ARGUMENT         ((MiyuraV1Status)5)
#define MIYURA_V1_ERR_INVALID_DOMAIN           ((MiyuraV1Status)6)
#define MIYURA_V1_ERR_DEGENERATE_TOPOLOGY      ((MiyuraV1Status)7)
#define MIYURA_V1_ERR_INVALID_TOPOLOGY_REF     ((MiyuraV1Status)8)
#define MIYURA_V1_ERR_LIMIT_EXCEEDED           ((MiyuraV1Status)9)
#define MIYURA_V1_ERR_BUFFER_TOO_SMALL         ((MiyuraV1Status)10)
#define MIYURA_V1_ERR_INVALID_STATE_BLOB       ((MiyuraV1Status)11)
#define MIYURA_V1_ERR_INSTANCE_IN_USE          ((MiyuraV1Status)12)
#define MIYURA_V1_ERR_DUPLICATE_HANDLE         ((MiyuraV1Status)13)
#define MIYURA_V1_ERR_INCOMPATIBLE_FP_ENV      ((MiyuraV1Status)14)
#define MIYURA_V1_ERR_NON_FINITE_COMPUTATION   ((MiyuraV1Status)15)
#define MIYURA_V1_ERR_INTERNAL                 ((MiyuraV1Status)16)

/* ======================================================================
 * 枚举
 * 枚举以定长整数字段跨边界传递；下列宏给出合法取值。
 * ==================================================================== */

/* MiyuraV1ComputeMode（MiyuraV1ChainDesc.compute_mode） */
#define MIYURA_V1_COMPUTE_MODE_AUTO               0u
#define MIYURA_V1_COMPUTE_MODE_SINGLE_CHAIN_ONLY  1u
#define MIYURA_V1_COMPUTE_MODE_GROUP_PREFERRED    2u

/* MiyuraV1CollisionMode（MiyuraV1ChainDesc.collision_mode） */
#define MIYURA_V1_COLLISION_MODE_POINT_ONLY          0u
#define MIYURA_V1_COLLISION_MODE_SEGMENT_FROM_NODE2  1u
#define MIYURA_V1_COLLISION_MODE_SEGMENT_FROM_NODE1  2u

/* MiyuraV1RotationAxisOrder（MiyuraV1NodeDesc.rotation_axis_order） */
#define MIYURA_V1_AXIS_ORDER_ZY  0u
#define MIYURA_V1_AXIS_ORDER_YZ  1u

/* MiyuraV1ResetMode（MiyuraV1ChainFrameControl.reset_mode） */
#define MIYURA_V1_RESET_NONE        0u
#define MIYURA_V1_RESET_SAVED_POSE  1u
#define MIYURA_V1_RESET_POSE_LIST   2u

/* 碰撞体类型（规格只给数值 1..5，宏名为本实现的便利命名） */
#define MIYURA_V1_COLLIDER_SPHERE     1u
#define MIYURA_V1_COLLIDER_CAPSULE    2u
#define MIYURA_V1_COLLIDER_PLANE      3u
#define MIYURA_V1_COLLIDER_ELLIPSOID  4u
#define MIYURA_V1_COLLIDER_BOX        5u

/* MiyuraV1TimePolicy（MiyuraV1TimeAdapterConfig.policy） */
#define MIYURA_V1_TIME_POLICY_UNSPECIFIED           0u
#define MIYURA_V1_TIME_POLICY_MANUAL_ONLY           1u
#define MIYURA_V1_TIME_POLICY_FIXED_SUBSTEP_INTERP  2u
#define MIYURA_V1_TIME_POLICY_VARIABLE_DIRECT       3u
#define MIYURA_V1_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY 4u /* α == 0 时输出上一子步快照，显示延迟恒为一个子步 */

/* MiyuraV1RunMode（MiyuraV1InstanceConfig.run_mode） */
#define MIYURA_V1_RUN_MODE_REFERENCE  0u
#define MIYURA_V1_RUN_MODE_FAST       1u

/* ======================================================================
 * 协议容量上限常量（与规格同步）
 * ==================================================================== */
#define MIYURA_V1_MAX_CHAINS                        256u
#define MIYURA_V1_MAX_NODES_PER_CHAIN               512u
#define MIYURA_V1_MIN_NODES_PER_CHAIN               2u
#define MIYURA_V1_MAX_STATIC_COLLIDERS_PER_CHAIN    63u
#define MIYURA_V1_MAX_DYNAMIC_COLLIDERS_PER_FRAME   4096u
#define MIYURA_V1_MAX_COMPANIONS_PER_NODE           16u
#define MIYURA_V1_MAX_COMPANIONS_PER_INSTANCE       4096u
#define MIYURA_V1_MAX_COLLISION_BONES               4096u
#define MIYURA_V1_MAX_WARMUP_ROUNDS                 10000u
#define MIYURA_V1_MAX_SUBSTEPS                      64u
#define MIYURA_V1_BONE_ID_NONE                      0xFFFFFFFFu

/* v1.1 扩展容量上限与诊断常量 */
#define MIYURA_V1_MAX_EXTENSIONS                    64u
#define MIYURA_V1_MAX_EXTENSION_PARAM_BYTES         16777216u
#define MIYURA_V1_MAX_EXTENSION_FRAME_BYTES         16777216u
#define MIYURA_V1_MAX_EXTENSION_STATE_BYTES         67108864u
#define MIYURA_V1_MAX_EXTENSION_FRAMES              64u
#define MIYURA_V1_INDEX_NONE                        0xFFFFFFFFu

/* 扩展编号空间 */
#define MIYURA_V1_EXTENSION_ID_CORE_MAX             0x00007FFFu
#define MIYURA_V1_EXTENSION_ID_PRIVATE_MIN          0x80000000u
#define MIYURA_V1_EXTENSION_ID_PRIVATE_MAX          0xFFFFFFFEu

/* MiyuraV1FrameStats.source */
#define MIYURA_V1_STATS_SOURCE_CREATE      0u
#define MIYURA_V1_STATS_SOURCE_STEP        1u
#define MIYURA_V1_STATS_SOURCE_ADVANCE     2u
#define MIYURA_V1_STATS_SOURCE_WARMUP      3u
#define MIYURA_V1_STATS_SOURCE_LOAD_STATE  4u

/* MiyuraV1FrameStats.time_drop_mask */
#define MIYURA_V1_TIME_DROP_STEP_CLAMP  0x00000001u /* 策略 3 步长钳制 */
#define MIYURA_V1_TIME_DROP_BACKLOG     0x00000002u /* 策略 2 / 4 积压钳制或子步上限余量 */

/* MiyuraV1ChainInfo.pipeline */
#define MIYURA_V1_PIPELINE_SINGLE_CHAIN  0u
#define MIYURA_V1_PIPELINE_GROUP         1u

/* ======================================================================
 * 不透明句柄（S7 术语）
 * ==================================================================== */
typedef struct MiyuraInstance MiyuraInstance;

/* ======================================================================
 * 基础值类型（定长，不含 struct_size）
 * ==================================================================== */

typedef struct MiyuraV1Vec3 {
    float x;
    float y;
    float z;
} MiyuraV1Vec3;

/* 行主序 4x4；平移位于 m[3], m[7], m[11] */
typedef struct MiyuraV1Mat4x4 {
    float m[16];
} MiyuraV1Mat4x4;

typedef struct MiyuraV1BoneTransform {
    uint32_t     bone_id;
    MiyuraV1Mat4x4 transform;
} MiyuraV1BoneTransform;

typedef struct MiyuraV1GroundRect {
    float x_min;
    float z_min;
    float dx;
    float dz;
    float y_in;
    float y_out;
} MiyuraV1GroundRect;

typedef struct MiyuraV1CompanionRef {
    uint32_t chain_index;
    uint32_t node_index;
} MiyuraV1CompanionRef;

typedef struct MiyuraV1NodeRef {
    uint32_t chain_index;
    uint32_t node_index;
    uint8_t  is_terminal;
    uint8_t  reserved[3];
} MiyuraV1NodeRef;

typedef struct MiyuraV1OrientRefDesc {
    uint8_t       enabled;
    uint8_t       reserved[3];
    MiyuraV1NodeRef target_n;
    MiyuraV1NodeRef target_u;
    MiyuraV1NodeRef target_d;
    MiyuraV1NodeRef target_l;
    MiyuraV1NodeRef target_r;
    MiyuraV1Mat4x4  local_correction;
} MiyuraV1OrientRefDesc;

typedef struct MiyuraV1ResetPose {
    MiyuraV1Vec3 local_position;
    MiyuraV1Vec3 local_velocity;
} MiyuraV1ResetPose;

typedef struct MiyuraV1ExtensionVersion {
    uint32_t extension_id;
    uint32_t version;
} MiyuraV1ExtensionVersion;

/* 类型 3 的 point_b 存法向，类型 5 的 point_a/point_b 存最小/最大角点，见规格 */
typedef struct MiyuraV1StaticCollider {
    uint32_t   type;
    uint32_t   bone_id_a;
    uint32_t   bone_id_b;
    float      radius;
    MiyuraV1Vec3 point_a;
    MiyuraV1Vec3 point_b;
} MiyuraV1StaticCollider;

typedef struct MiyuraV1DynamicCollider {
    uint32_t   type;
    float      radius;
    float      friction;
    MiyuraV1Vec3 point_a;
    MiyuraV1Vec3 point_b;
} MiyuraV1DynamicCollider;

/* ======================================================================
 * 版本化结构体（偏移 0 处均为 uint32_t struct_size）
 * ==================================================================== */

/* 仅由核心写出 */
typedef struct MiyuraV1VersionInfo {
    uint32_t                      struct_size;
    uint16_t                      abi_major;
    uint16_t                      abi_minor;
    uint32_t                      supported_profile_count;
    uint32_t                      supported_extension_count;
    const uint32_t*               supported_profiles;
    const MiyuraV1ExtensionVersion* supported_extensions;
    const char*                   build_id;
} MiyuraV1VersionInfo;

/* 仅由核心写出 */
typedef struct MiyuraV1InstanceLayout {
    uint32_t struct_size;
    uint32_t chain_count;
    uint32_t external_parent_count;
    uint32_t collision_bone_count;
    uint32_t total_node_count;
    uint32_t total_terminal_count;
    uint32_t state_bytes;
    uint32_t reserved;
} MiyuraV1InstanceLayout;

/* 内嵌于 MiyuraV1InstanceConfig，struct_size 必须精确为 32 */
typedef struct MiyuraV1TimeAdapterConfig {
    uint32_t struct_size;
    uint32_t policy;
    float    ref_frame_rate_hz;
    float    fixed_step_ref_frames;
    uint32_t max_substeps;
    float    max_variable_step_ref_frames;
    float    teleport_distance_threshold;
    float    teleport_angle_threshold_rad;
} MiyuraV1TimeAdapterConfig;

typedef struct MiyuraV1ExtensionSelection {
    uint32_t    struct_size;
    uint32_t    extension_id;
    uint32_t    version;
    uint32_t    params_bytes;
    const void* params;
} MiyuraV1ExtensionSelection;

/* 非根节点 i = 1..N-1 */
typedef struct MiyuraV1NodeDesc {
    uint32_t                  struct_size;
    float                     rest_length;
    float                     collision_radius;
    float                     weight;
    float                     inertia_cancel;
    MiyuraV1Vec3                rest_local_target;
    float                     directional_force_mag;
    float                     directional_force_scale;
    float                     hinge_min[2];
    float                     hinge_max[2];
    uint8_t                   rotation_axis_order;
    uint8_t                   reserved[3];
    uint32_t                  companion_count;
    const MiyuraV1CompanionRef* companions;
    MiyuraV1OrientRefDesc       orient_ref;
} MiyuraV1NodeDesc;

typedef struct MiyuraV1ChainDesc {
    uint32_t                    struct_size;
    uint8_t                     has_external_parent;
    uint8_t                     collision_mode;
    uint8_t                     compute_mode;
    uint8_t                     first_pass_priority;
    uint8_t                     stage_a_refresh_matrices;
    uint8_t                     has_terminal_bone;
    uint8_t                     reserved0[2];
    MiyuraV1NodeRef               parent_ref;
    uint32_t                    node_count;
    int32_t                     target_chain_index;
    float                       root_radius;
    float                       terminal_length;
    MiyuraV1Vec3                  local_root_offset;
    MiyuraV1Vec3                  base_root_rotation;
    MiyuraV1Vec3                  init_root_rotation;
    MiyuraV1Vec3                  directional_force_dir_local;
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
    const MiyuraV1NodeDesc*       nodes;
    const MiyuraV1StaticCollider* primary_colliders;
    const MiyuraV1StaticCollider* secondary_env_colliders;
} MiyuraV1ChainDesc;

/* MiyuraChainDesc 的尾部扩展（C1 碰撞体起始节点 + C2 零速度注入开关）。
 * 与 MiyuraV1ChainDesc 并存而不改其 152 字节：调用方若要使用新字段，须把链数组元素按本结构体（176 字节）布局，
 * 且数组中每个元素的 struct_size 均取 176（公共步长）；struct_size 为 152 的旧调用方不受影响，新字段按零缺省。
 * 核心只在 struct_size >= 176 时读取新字段；struct_size 在 (152, 176) 内时，152 之后的字节仍须全零。 */
typedef struct MiyuraV1ChainDescEx {
    MiyuraV1ChainDesc base;                                 /* offset 0，struct_size 取 176 */
    const uint8_t*  primary_collider_min_node;            /* 152：长度 base.primary_collider_count；空 = 全 0 */
    const uint8_t*  secondary_env_collider_min_node;      /* 160：长度 base.secondary_env_collider_count；空 = 全 0 */
    uint32_t        flags;                                /* 168：MIYURA_V1_CHAIN_FLAG_* 位集；0 = 旧行为 */
    uint32_t        reserved2;                            /* 172：必须为 0 */
    /* 增补二：第二段尾部（struct_size >= 200 时读取；176 <= struct_size < 200 时 176 之后须全零） */
    const uint8_t*  primary_collider_ref_flags;           /* 176：长度 base.primary_collider_count；空 = 全 0 */
    const uint8_t*  secondary_env_collider_ref_flags;     /* 184：长度 base.secondary_env_collider_count；空 = 全 0 */
    uint32_t        retention_k;                          /* 192：行为档案 2 的保留率 k/256；档案 1 须为 0 */
    uint32_t        reserved3;                            /* 196：必须为 0 */
    /* 增补三：第四段（struct_size >= 216 时读取；200 < struct_size < 216 时 200 之后须全零） */
    const uint64_t* primary_collider_node_exclude_mask;       /* 200：长度 base.primary_collider_count；空 = 全 0 */
    const uint64_t* secondary_env_collider_node_exclude_mask; /* 208：长度 base.secondary_env_collider_count；空 = 全 0 */
} MiyuraV1ChainDescEx;

/* 逐引用标志 ref_flags：位 0 ROOT_EXIT，其余位须为 0 */
#define MIYURA_V1_COLLIDER_REF_FLAG_ROOT_EXIT 0x01u
#define MIYURA_V1_COLLIDER_REF_FLAGS_KNOWN    0x01u

/* MiyuraV1ChainDescEx.flags：
 *  - 位 0：零速度注入（铰链夹紧 / 压缩写回及首步碰撞推出不产生速度），默认关闭
 *  - 位 1（C3）：被动刚度递推与柔度加权反向限幅（消除大弯角自激；紧铰链建议与 ZERO_INJECT 同开），默认关闭
 *  - 位 2：P3 之后、阶段 E 之前用既有静态碰撞缓存补做本链点 + 线段静态投影，默认关闭
 *  - 位 3：闭合壳体标记（X9 对非壳链仅允许外向推出，且 >= 4 链同组壳体启用活体弦面外向阻挡），默认关闭
 *  - 位 4：铰链让步——阶段 E 铰链夹紧会把节点送进本链静态碰撞体或地面时，只让出必要角度，默认关闭
 *  - 位 5：段对胶囊只按无量纲判据转近平行回退，非平行分支内极近时沿公法线推出，默认关闭
 *  - 位 6：地面最后写者——阶段 E 角度定稿后若段末穿入水平地面阈值，按矩阵推进同式抬升，默认关闭 */
#define MIYURA_V1_CHAIN_FLAG_ZERO_INJECT      0x00000001u
#define MIYURA_V1_CHAIN_FLAG_PASSIVE_STIFF    0x00000002u
#define MIYURA_V1_CHAIN_FLAG_POST_P3_STATIC   0x00000004u
#define MIYURA_V1_CHAIN_FLAG_X9_SHELL_OUTWARD 0x00000008u
#define MIYURA_V1_CHAIN_FLAG_HINGE_YIELD      0x00000010u
#define MIYURA_V1_CHAIN_FLAG_SEG_CAPSULE_DIMLESS 0x00000020u
#define MIYURA_V1_CHAIN_FLAG_GROUND_FINAL_CLAMP 0x00000040u
#define MIYURA_V1_CHAIN_FLAGS_KNOWN           0x0000007Fu

typedef struct MiyuraV1ModelDesc {
    uint32_t               struct_size;
    uint32_t               chain_count;
    const MiyuraV1ChainDesc* chains;
} MiyuraV1ModelDesc;

typedef struct MiyuraV1InstanceConfig {
    uint32_t                        struct_size;
    uint32_t                        profile_version;
    uint32_t                        run_mode;
    uint32_t                        extension_count;
    const MiyuraV1ModelDesc*          model;
    const MiyuraV1ExtensionSelection* extensions;
    MiyuraV1TimeAdapterConfig         time_adapter;
    uint32_t                        diag_flags;     /* 64：MIYURA_V1_DIAG_*；热参数，不入摘要 / 快照 / 资产 */
    uint32_t                        diag_reserved;  /* 68：须为 0 */
} MiyuraV1InstanceConfig;

/* MiyuraV1InstanceConfig.diag_flags。struct_size 只接受 64（两字段视为 0）或 >= 72。 */
#define MIYURA_V1_DIAG_RESIDUALS 0x00000001u /* 位 0：提交后残差记录 */
#define MIYURA_V1_DIAG_FLAGS_KNOWN 0x00000001u

typedef struct MiyuraV1ChainFrameControl {
    uint32_t               struct_size;
    MiyuraV1Vec3             scale;
    MiyuraV1Vec3             wind_override;
    uint8_t                has_wind_override;
    uint8_t                reset_mode;
    uint8_t                enable_secondary_env;
    uint8_t                skip_static_collision;
    float                  move_cancel_override;
    MiyuraV1GroundRect       ground_rect;
    uint32_t               dynamic_collider_offset;
    uint32_t               dynamic_collider_count;
    uint32_t               reset_pose_count;
    const MiyuraV1ResetPose* reset_poses;
    const MiyuraV1Vec3*      node_external_forces;
} MiyuraV1ChainFrameControl;

/* 每帧扩展数据块（v1.1）。data 指向扁平块，偏移 0 的 uint32_t 必须等于 data_bytes */
typedef struct MiyuraV1ExtensionFrameBlock {
    uint32_t    struct_size;
    uint32_t    extension_id;
    uint32_t    data_bytes;
    uint32_t    reserved;
    const void* data;
} MiyuraV1ExtensionFrameBlock;

/* v1.1 尾部追加每帧扩展通道；旧 struct_size == 80 按零缺省 */
typedef struct MiyuraV1FrameInput {
    uint32_t                       struct_size;
    uint8_t                        pause;
    uint8_t                        skip;
    uint8_t                        reserved[2];
    uint64_t                       frame_index;
    float                          dt;
    MiyuraV1Vec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    const MiyuraV1Mat4x4*            external_parent_transforms;
    const MiyuraV1ChainFrameControl* chains;
    const MiyuraV1BoneTransform*     collision_bones;
    const MiyuraV1DynamicCollider*   dynamic_colliders;
    /* v1.1 */
    uint32_t                         extension_frame_count;
    uint32_t                         reserved2;
    const MiyuraV1ExtensionFrameBlock* extension_frames;
} MiyuraV1FrameInput;

typedef struct MiyuraV1WarmupInput {
    uint32_t                       struct_size;
    MiyuraV1Vec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    const MiyuraV1Mat4x4*            external_parent_transforms;
    const MiyuraV1ChainFrameControl* chains;
    const MiyuraV1BoneTransform*     collision_bones;
    const MiyuraV1DynamicCollider*   dynamic_colliders;
} MiyuraV1WarmupInput;

/* v1.1 尾部追加每帧扩展通道；旧 struct_size == 72 按零缺省 */
typedef struct MiyuraV1TimeAdvanceInput {
    uint32_t                       struct_size;
    uint8_t                        pause;
    uint8_t                        skip;
    uint8_t                        force_teleport_reset;
    uint8_t                        reserved0;
    MiyuraV1Vec3                     role_wind;
    uint32_t                       external_parent_count;
    uint32_t                       chain_count;
    uint32_t                       collision_bone_count;
    uint32_t                       dynamic_collider_count;
    uint32_t                       reserved1;
    const MiyuraV1Mat4x4*            external_parent_transforms;
    const MiyuraV1ChainFrameControl* chains;
    const MiyuraV1BoneTransform*     collision_bones;
    const MiyuraV1DynamicCollider*   dynamic_colliders;
    /* v1.1 */
    uint32_t                         extension_frame_count;
    uint32_t                         reserved2;
    const MiyuraV1ExtensionFrameBlock* extension_frames;
} MiyuraV1TimeAdvanceInput;

/* 扁平排布见规格 */
typedef struct MiyuraV1FrameOutput {
    uint32_t      struct_size;
    uint32_t      node_capacity;
    uint32_t      terminal_capacity;
    uint32_t      reserved;
    MiyuraV1Vec3*   node_positions;
    MiyuraV1Mat4x4* node_matrices_unscaled;
    MiyuraV1Mat4x4* node_matrices_scaled;
    MiyuraV1Mat4x4* terminal_matrices_unscaled;
    MiyuraV1Mat4x4* terminal_matrices_scaled;
} MiyuraV1FrameOutput;

/* ======================================================================
 * v1.1 增补写出结构体（仅由核心写出，
 * struct_size 之外与已知大小之后的尾部原样保留）
 * ==================================================================== */

/* 首个错误定位 */
typedef struct MiyuraV1ErrorDetail {
    uint32_t     struct_size;
    MiyuraV1Status status;
    int32_t      chain_index;
    int32_t      node_index;     /* 链内节点编号 1..N-1；不适用 -1 */
    int32_t      item_index;
    uint32_t     field_code;     /* 见 miyura_v1_field_codes.h */
    uint32_t     stage;          /* 阶段号 1..10；成功 0 */
    uint32_t     substage;       /* 仅 stage == 9：(a)..(j) 依次 1..10 */
    int32_t      element_index;
} MiyuraV1ErrorDetail;

/* 链静态信息 */
typedef struct MiyuraV1ChainInfo {
    uint32_t struct_size;
    uint32_t chain_index;
    uint32_t first_node_index;
    uint32_t node_count;
    uint32_t terminal_index;          /* 无终端为 MIYURA_V1_INDEX_NONE */
    uint32_t external_parent_index;   /* 无外部父为 MIYURA_V1_INDEX_NONE */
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
} MiyuraV1ChainInfo;

/* 最近一次记录的帧统计（非持久，不入状态块） */
typedef struct MiyuraV1FrameStats {
    uint32_t struct_size;
    int32_t  chain_index;             /* -1 为汇总 */
    uint32_t source;                  /* MIYURA_V1_STATS_SOURCE_* */
    uint32_t internal_steps;
    uint64_t completed_steps_at_record;
    uint32_t saturation_mask;         /* 位 k 对应编号 k（0..8）；位 9 + f 为 viol_count[f]，位 21 为 conflict_count；位 22 为累计丢弃量 */
    uint32_t reserved0;
    uint32_t point_hits_dynamic;      /* 0 */
    uint32_t point_hits_primary;      /* 1 */
    uint32_t point_hits_secondary;    /* 2 */
    uint32_t segment_hits_primary;    /* 3 */
    uint32_t segment_hits_secondary;  /* 4 */
    uint32_t target_repel_nodes;      /* 5 */
    uint32_t ground_projection_hits;  /* 6 */
    uint32_t hinge_clamps;            /* 7 */
    uint32_t speed_cap_hits;          /* 8 */
    uint32_t reserved1;
    /* ---- 提交后残差诊断（struct_size >= 192 时写出；DIAG_RESIDUALS == 0 时全 0）---- */
    uint32_t residual_mask;           /* 72：位 f 表示族 f 在本记录内至少参与一次（有效族 0..8） */
    uint32_t conflict_count;          /* 76：饱和位 21 */
    float    max_residual[12];        /* 80：槽 9..11 保留恒 0 */
    uint32_t viol_count[12];          /* 128：饱和位 9 + f */
    uint8_t  worst_writer[12];        /* 176：最差节点的最后改写者码 */
    uint32_t reserved2;               /* 188：恒 0 */
    /* ---- 丢时间记录（struct_size >= 208 时写出；实例级量，不受 diag_flags 控制）---- */
    float    time_dropped_ref_frames;       /* 192：本次调用按规格丢弃的参考帧数 */
    uint32_t time_drop_mask;                /* 196：MIYURA_V1_TIME_DROP_* */
    float    time_dropped_total_ref_frames; /* 200：实例累计丢弃量（饱和位 22） */
    uint32_t reserved3;                     /* 204：恒 0 */
} MiyuraV1FrameStats;

/* 五项摘要 */
typedef struct MiyuraV1DigestSet {
    uint32_t struct_size;
    uint8_t  model_digest[32];
    uint8_t  config_ext_digest[32];
    uint8_t  topology_digest[32];
    uint8_t  config_topology_digest[32];
    uint8_t  params_digest[32];
} MiyuraV1DigestSet;

/* ======================================================================
 * 公开入口（S7 共 16 项）
 * ==================================================================== */

MIYURA_V1_API MiyuraV1Status miyura_v1_query_version(MiyuraV1VersionInfo* out_info);

MIYURA_V1_API MiyuraV1Status miyura_v1_query_instance_layout(const MiyuraInstance* instance,
                                                     MiyuraV1InstanceLayout* out_layout);
MIYURA_V1_API MiyuraV1Status miyura_v1_compute_model_digest(const MiyuraV1ModelDesc* model,
                                                    uint32_t profile_version,
                                                    uint8_t out_digest[32]);

MIYURA_V1_API MiyuraV1Status miyura_v1_create(const MiyuraV1InstanceConfig* config,
                                      MiyuraInstance** out_instance);
MIYURA_V1_API MiyuraV1Status miyura_v1_destroy(MiyuraInstance* instance);

MIYURA_V1_API MiyuraV1Status miyura_v1_warmup(MiyuraInstance* instance,
                                      const MiyuraV1WarmupInput* input,
                                      uint32_t rounds,
                                      MiyuraV1FrameOutput* out_optional);
MIYURA_V1_API MiyuraV1Status miyura_v1_set_deferred_warmup(MiyuraInstance* instance, int32_t rounds);
MIYURA_V1_API MiyuraV1Status miyura_v1_get_deferred_warmup(const MiyuraInstance* instance,
                                                   int32_t* out_rounds);

MIYURA_V1_API MiyuraV1Status miyura_v1_step(MiyuraInstance* instance,
                                    const MiyuraV1FrameInput* input,
                                    MiyuraV1FrameOutput* out);
MIYURA_V1_API MiyuraV1Status miyura_v1_step_batch(MiyuraInstance* const* instances,
                                          const MiyuraV1FrameInput* inputs,
                                          MiyuraV1FrameOutput* outputs,
                                          uint32_t count,
                                          uint32_t* out_first_error_index);

MIYURA_V1_API MiyuraV1Status miyura_v1_read_output(const MiyuraInstance* instance,
                                           MiyuraV1FrameOutput* out);

MIYURA_V1_API MiyuraV1Status miyura_v1_query_state_size(const MiyuraInstance* instance,
                                                uint32_t* out_bytes);
MIYURA_V1_API MiyuraV1Status miyura_v1_save_state(const MiyuraInstance* instance,
                                          void* out_buffer,
                                          uint32_t buffer_bytes);
MIYURA_V1_API MiyuraV1Status miyura_v1_load_state(MiyuraInstance* instance,
                                          const void* buffer,
                                          uint32_t buffer_bytes);
MIYURA_V1_API MiyuraV1Status miyura_v1_compare_state(const MiyuraInstance* a,
                                             const MiyuraInstance* b,
                                             uint8_t* out_equal);

MIYURA_V1_API MiyuraV1Status miyura_v1_advance_time(MiyuraInstance* instance,
                                            float delta_seconds,
                                            const MiyuraV1TimeAdvanceInput* input,
                                            MiyuraV1FrameOutput* out,
                                            uint32_t* out_substeps_executed);

/* ======================================================================
 * v1.1 新增入口（共 5 项；16 → 21）
 * ==================================================================== */

/* 与 miyura_v1_create 同序校验，不分配；out 可空 */
MIYURA_V1_API MiyuraV1Status miyura_v1_validate_config(const MiyuraV1InstanceConfig* config,
                                               MiyuraV1ErrorDetail* out);

MIYURA_V1_API MiyuraV1Status miyura_v1_query_chain_info(const MiyuraInstance* instance,
                                                uint32_t chain_index,
                                                MiyuraV1ChainInfo* out);

/* chain_index == -1 为汇总 */
MIYURA_V1_API MiyuraV1Status miyura_v1_read_frame_stats(const MiyuraInstance* instance,
                                                int32_t chain_index,
                                                MiyuraV1FrameStats* out);

/* 无重置参数热更新；out_detail 可空 */
MIYURA_V1_API MiyuraV1Status miyura_v1_update_params(MiyuraInstance* instance,
                                             const MiyuraV1InstanceConfig* new_config,
                                             MiyuraV1ErrorDetail* out_detail);

MIYURA_V1_API MiyuraV1Status miyura_v1_query_digests(const MiyuraInstance* instance,
                                             MiyuraV1DigestSet* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

/* ======================================================================
 * 布局静态断言：大小、对齐、每个字段的偏移
 * 以 64 位指针为基准；32 位目标不做布局断言。
 * ==================================================================== */
#if defined(__cplusplus)
#  define MIYURA_V1_STATIC_ASSERT(c, m) static_assert((c), m)
#  define MIYURA_V1_ALIGNOF(t) alignof(t)
#else
#  define MIYURA_V1_STATIC_ASSERT(c, m) _Static_assert((c), m)
#  define MIYURA_V1_ALIGNOF(t) _Alignof(t)
#endif

MIYURA_V1_STATIC_ASSERT(sizeof(float) == 4, "sizeof(float) must be 4");

#define MIYURA_V1_CHECK_SIZE(t, s, a) \
    MIYURA_V1_STATIC_ASSERT(sizeof(t) == (s), #t " size"); \
    MIYURA_V1_STATIC_ASSERT(MIYURA_V1_ALIGNOF(t) == (a), #t " align")
#define MIYURA_V1_CHECK_OFF(t, f, o) \
    MIYURA_V1_STATIC_ASSERT(offsetof(t, f) == (o), #t "." #f " offset")

/* A.1（与指针宽度无关） */
MIYURA_V1_CHECK_SIZE(MiyuraV1Vec3, 12, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1Vec3, x, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1Vec3, y, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1Vec3, z, 8);

MIYURA_V1_CHECK_SIZE(MiyuraV1Mat4x4, 64, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1Mat4x4, m, 0);

MIYURA_V1_CHECK_SIZE(MiyuraV1BoneTransform, 68, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1BoneTransform, bone_id, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1BoneTransform, transform, 4);

MIYURA_V1_CHECK_SIZE(MiyuraV1GroundRect, 24, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, x_min, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, z_min, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, dx, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, dz, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, y_in, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1GroundRect, y_out, 20);

MIYURA_V1_CHECK_SIZE(MiyuraV1CompanionRef, 8, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1CompanionRef, chain_index, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1CompanionRef, node_index, 4);

MIYURA_V1_CHECK_SIZE(MiyuraV1NodeRef, 12, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeRef, chain_index, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeRef, node_index, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeRef, is_terminal, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeRef, reserved, 9);

MIYURA_V1_CHECK_SIZE(MiyuraV1OrientRefDesc, 128, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, enabled, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, reserved, 1);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, target_n, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, target_u, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, target_d, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, target_l, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, target_r, 52);
MIYURA_V1_CHECK_OFF(MiyuraV1OrientRefDesc, local_correction, 64);

MIYURA_V1_CHECK_SIZE(MiyuraV1ResetPose, 24, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ResetPose, local_position, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ResetPose, local_velocity, 12);

MIYURA_V1_CHECK_SIZE(MiyuraV1ExtensionVersion, 8, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionVersion, extension_id, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionVersion, version, 4);

MIYURA_V1_CHECK_SIZE(MiyuraV1StaticCollider, 40, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, type, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, bone_id_a, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, bone_id_b, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, radius, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, point_a, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1StaticCollider, point_b, 28);

MIYURA_V1_CHECK_SIZE(MiyuraV1DynamicCollider, 36, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1DynamicCollider, type, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1DynamicCollider, radius, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1DynamicCollider, friction, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1DynamicCollider, point_a, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1DynamicCollider, point_b, 24);

/* A.2 中不含指针的两项 */
MIYURA_V1_CHECK_SIZE(MiyuraV1InstanceLayout, 32, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, chain_count, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, external_parent_count, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, collision_bone_count, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, total_node_count, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, total_terminal_count, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, state_bytes, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceLayout, reserved, 28);

MIYURA_V1_CHECK_SIZE(MiyuraV1TimeAdapterConfig, 32, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, policy, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, ref_frame_rate_hz, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, fixed_step_ref_frames, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, max_substeps, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, max_variable_step_ref_frames, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, teleport_distance_threshold, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdapterConfig, teleport_angle_threshold_rad, 28);

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFu
MIYURA_V1_CHECK_SIZE(MiyuraV1VersionInfo, 40, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, abi_major, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, abi_minor, 6);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, supported_profile_count, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, supported_extension_count, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, supported_profiles, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, supported_extensions, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1VersionInfo, build_id, 32);

MIYURA_V1_CHECK_SIZE(MiyuraV1ExtensionSelection, 24, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionSelection, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionSelection, extension_id, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionSelection, version, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionSelection, params_bytes, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionSelection, params, 16);

MIYURA_V1_CHECK_SIZE(MiyuraV1NodeDesc, 200, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, rest_length, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, collision_radius, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, weight, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, inertia_cancel, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, rest_local_target, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, directional_force_mag, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, directional_force_scale, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, hinge_min, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, hinge_max, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, rotation_axis_order, 56);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, reserved, 57);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, companion_count, 60);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, companions, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1NodeDesc, orient_ref, 72);

MIYURA_V1_CHECK_SIZE(MiyuraV1ChainDesc, 152, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, has_external_parent, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, collision_mode, 5);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, compute_mode, 6);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, first_pass_priority, 7);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, stage_a_refresh_matrices, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, has_terminal_bone, 9);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, reserved0, 10);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, parent_ref, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, node_count, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, target_chain_index, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, root_radius, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, terminal_length, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, local_root_offset, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, base_root_rotation, 52);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, init_root_rotation, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, directional_force_dir_local, 76);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, gravity, 88);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, stiffness, 92);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, wind_coeff, 96);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, chain_friction, 100);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, air_resistance, 104);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, wetness, 108);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, move_cancel, 112);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, primary_collider_count, 116);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, secondary_env_collider_count, 120);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, reserved1, 124);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, nodes, 128);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, primary_colliders, 136);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDesc, secondary_env_colliders, 144);

MIYURA_V1_CHECK_SIZE(MiyuraV1ChainDescEx, 216, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, base, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, primary_collider_min_node, 152);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, secondary_env_collider_min_node, 160);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, flags, 168);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, reserved2, 172);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, primary_collider_ref_flags, 176);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, secondary_env_collider_ref_flags, 184);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, retention_k, 192);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, reserved3, 196);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, primary_collider_node_exclude_mask, 200);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainDescEx, secondary_env_collider_node_exclude_mask, 208);

MIYURA_V1_CHECK_SIZE(MiyuraV1ModelDesc, 16, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ModelDesc, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ModelDesc, chain_count, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ModelDesc, chains, 8);

MIYURA_V1_CHECK_SIZE(MiyuraV1InstanceConfig, 72, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, profile_version, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, run_mode, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, extension_count, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, model, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, extensions, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, time_adapter, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, diag_flags, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1InstanceConfig, diag_reserved, 68);

MIYURA_V1_CHECK_SIZE(MiyuraV1ChainFrameControl, 88, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, scale, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, wind_override, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, has_wind_override, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, reset_mode, 29);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, enable_secondary_env, 30);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, skip_static_collision, 31);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, move_cancel_override, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, ground_rect, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, dynamic_collider_offset, 60);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, dynamic_collider_count, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, reset_pose_count, 68);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, reset_poses, 72);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainFrameControl, node_external_forces, 80);

MIYURA_V1_CHECK_SIZE(MiyuraV1ExtensionFrameBlock, 24, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionFrameBlock, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionFrameBlock, extension_id, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionFrameBlock, data_bytes, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionFrameBlock, reserved, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1ExtensionFrameBlock, data, 16);

MIYURA_V1_CHECK_SIZE(MiyuraV1FrameInput, 96, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, extension_frame_count, 80);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, reserved2, 84);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, extension_frames, 88);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, pause, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, skip, 5);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, reserved, 6);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, frame_index, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, dt, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, role_wind, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, external_parent_count, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, chain_count, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, collision_bone_count, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, dynamic_collider_count, 44);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, external_parent_transforms, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, chains, 56);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, collision_bones, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameInput, dynamic_colliders, 72);

MIYURA_V1_CHECK_SIZE(MiyuraV1WarmupInput, 64, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, role_wind, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, external_parent_count, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, chain_count, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, collision_bone_count, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, dynamic_collider_count, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, external_parent_transforms, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, chains, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, collision_bones, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1WarmupInput, dynamic_colliders, 56);

MIYURA_V1_CHECK_SIZE(MiyuraV1TimeAdvanceInput, 88, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, extension_frame_count, 72);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, reserved2, 76);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, extension_frames, 80);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, pause, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, skip, 5);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, force_teleport_reset, 6);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, reserved0, 7);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, role_wind, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, external_parent_count, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, chain_count, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, collision_bone_count, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, dynamic_collider_count, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, reserved1, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, external_parent_transforms, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, chains, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, collision_bones, 56);
MIYURA_V1_CHECK_OFF(MiyuraV1TimeAdvanceInput, dynamic_colliders, 64);

MIYURA_V1_CHECK_SIZE(MiyuraV1FrameOutput, 56, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, node_capacity, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, terminal_capacity, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, reserved, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, node_positions, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, node_matrices_unscaled, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, node_matrices_scaled, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, terminal_matrices_unscaled, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameOutput, terminal_matrices_scaled, 48);
#endif /* 64 位指针 */

/* v1.1 增补（不含指针，与指针宽度无关） */
MIYURA_V1_CHECK_SIZE(MiyuraV1ErrorDetail, 36, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, status, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, chain_index, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, node_index, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, item_index, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, field_code, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, stage, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, substage, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1ErrorDetail, element_index, 32);

MIYURA_V1_CHECK_SIZE(MiyuraV1ChainInfo, 60, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, chain_index, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, first_node_index, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, node_count, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, terminal_index, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, external_parent_index, 20);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, parent_chain_index, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, parent_node_index, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, target_chain_index, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, primary_collider_count, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, secondary_env_collider_count, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, companion_total, 44);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, orient_ref_count, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, parent_is_terminal, 52);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, has_external_parent, 53);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, has_terminal_bone, 54);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, collision_mode, 55);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, compute_mode, 56);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, pipeline, 57);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, first_pass_priority, 58);
MIYURA_V1_CHECK_OFF(MiyuraV1ChainInfo, stage_a_refresh_matrices, 59);

MIYURA_V1_CHECK_SIZE(MiyuraV1FrameStats, 208, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, chain_index, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, source, 8);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, internal_steps, 12);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, completed_steps_at_record, 16);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, saturation_mask, 24);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, reserved0, 28);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, point_hits_dynamic, 32);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, point_hits_primary, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, point_hits_secondary, 40);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, segment_hits_primary, 44);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, segment_hits_secondary, 48);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, target_repel_nodes, 52);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, ground_projection_hits, 56);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, hinge_clamps, 60);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, speed_cap_hits, 64);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, reserved1, 68);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, residual_mask, 72);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, conflict_count, 76);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, max_residual, 80);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, viol_count, 128);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, worst_writer, 176);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, reserved2, 188);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, time_dropped_ref_frames, 192);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, time_drop_mask, 196);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, time_dropped_total_ref_frames, 200);
MIYURA_V1_CHECK_OFF(MiyuraV1FrameStats, reserved3, 204);

MIYURA_V1_CHECK_SIZE(MiyuraV1DigestSet, 164, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, struct_size, 0);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, model_digest, 4);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, config_ext_digest, 36);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, topology_digest, 68);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, config_topology_digest, 100);
MIYURA_V1_CHECK_OFF(MiyuraV1DigestSet, params_digest, 132);

#undef MIYURA_V1_CHECK_SIZE
#undef MIYURA_V1_CHECK_OFF

#endif /* MIYURA_V1_MIYURA_H */
