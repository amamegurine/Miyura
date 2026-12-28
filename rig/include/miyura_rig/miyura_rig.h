// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
#ifndef MIYURA_RIG_MIYURA_RIG_H
#define MIYURA_RIG_MIYURA_RIG_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(MIYURA_RIG_BUILD_SHARED)
#    define MIYURA_RIG_API __declspec(dllexport)
#  elif defined(MIYURA_RIG_USE_SHARED)
#    define MIYURA_RIG_API __declspec(dllimport)
#  else
#    define MIYURA_RIG_API
#  endif
#else
#  if defined(MIYURA_RIG_BUILD_SHARED)
#    define MIYURA_RIG_API __attribute__((visibility("default")))
#  else
#    define MIYURA_RIG_API
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ======================================================================
 * Rig ABI 2.1 -- pure C11, Windows x64 exact layouts, no implicit holes.
 * 2.1 is append-only: the 19 structures, all function signatures, statuses 0-6, 8-14 and 17
 * and the detailed codes of 2.0 are frozen; 7, 15 and 16 stay unused.
 * Schema v2: assets carry "schema": "miyura.asset/2"; presets and rules
 * carry "schema_version": 2. Any v1 document is rejected with
 * MIYURA_RIG_ERR_UNSUPPORTED_VERSION.
 * ==================================================================== */
#define MIYURA_RIG_ABI_MAJOR   2u
#define MIYURA_RIG_ABI_MINOR   1u
#define MIYURA_RIG_PATCH       3u

#define MIYURA_RIG_SCHEMA_ASSET_V2    "miyura.asset/2"
#define MIYURA_RIG_SCHEMA_VERSION     2u
#define MIYURA_RIG_SCHEMA_V1_MESSAGE  "Schema v1 is not supported in Miyura v0.1.3; expected schema v2"

/* ---------------------------------------------------------------- status */
typedef int32_t MiyuraRigStatus;

#define MIYURA_RIG_OK                       ((MiyuraRigStatus)0)
#define MIYURA_RIG_ERR_NULL_POINTER         ((MiyuraRigStatus)1)
#define MIYURA_RIG_ERR_INVALID_STRUCT_SIZE  ((MiyuraRigStatus)2)
#define MIYURA_RIG_ERR_INVALID_ARGUMENT     ((MiyuraRigStatus)3)
#define MIYURA_RIG_ERR_JSON_SYNTAX          ((MiyuraRigStatus)4)
#define MIYURA_RIG_ERR_SCHEMA               ((MiyuraRigStatus)5)
#define MIYURA_RIG_ERR_UNSUPPORTED_VERSION  ((MiyuraRigStatus)6)
#define MIYURA_RIG_ERR_BUFFER_TOO_SMALL     ((MiyuraRigStatus)8)
#define MIYURA_RIG_ERR_NOT_FOUND            ((MiyuraRigStatus)9)
#define MIYURA_RIG_ERR_LIMIT_EXCEEDED       ((MiyuraRigStatus)10)
#define MIYURA_RIG_ERR_OUT_OF_MEMORY        ((MiyuraRigStatus)11)
#define MIYURA_RIG_ERR_INTERNAL             ((MiyuraRigStatus)12)
#define MIYURA_RIG_ERR_WRONG_STATE          ((MiyuraRigStatus)13)
#define MIYURA_RIG_ERR_CORE_REJECTED        ((MiyuraRigStatus)14)
#define MIYURA_RIG_ERR_NO_CHAINS            ((MiyuraRigStatus)17)
/* 2.1: core statuses 9, 10, 11, 12 and 14 surface as these; core 13 and 15 stay CORE_REJECTED. */
#define MIYURA_RIG_ERR_UNSUPPORTED_PROFILE      ((MiyuraRigStatus)18)
#define MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION    ((MiyuraRigStatus)19)
#define MIYURA_RIG_ERR_INCOMPATIBLE_FP_ENV      ((MiyuraRigStatus)20)
#define MIYURA_RIG_ERR_NON_FINITE_COMPUTATION   ((MiyuraRigStatus)21)
#define MIYURA_RIG_ERR_SNAPSHOT_MISMATCH        ((MiyuraRigStatus)22)
/* a valid request this version does not carry out (MIYURA_RIG_CODE_UNSUPPORTED). */
#define MIYURA_RIG_ERR_UNSUPPORTED              ((MiyuraRigStatus)23)

/* ---------------------------------------------------------------- detailed codes (MiyuraRigError.code) */
#define MIYURA_RIG_CODE_NONE                       0u
#define MIYURA_RIG_CODE_JSON_EMPTY_DOCUMENT        100u
#define MIYURA_RIG_CODE_JSON_UNEXPECTED_END        101u
#define MIYURA_RIG_CODE_JSON_UNEXPECTED_CHARACTER  102u
#define MIYURA_RIG_CODE_JSON_TRAILING_COMMA        103u
#define MIYURA_RIG_CODE_JSON_COMMENT               104u
#define MIYURA_RIG_CODE_JSON_DUPLICATE_KEY         105u
#define MIYURA_RIG_CODE_JSON_INVALID_UTF8          106u
#define MIYURA_RIG_CODE_JSON_TOO_DEEP              107u
#define MIYURA_RIG_CODE_JSON_BAD_NUMBER            108u
#define MIYURA_RIG_CODE_JSON_NUMBER_OUT_OF_RANGE   109u
#define MIYURA_RIG_CODE_JSON_BAD_ESCAPE            110u
#define MIYURA_RIG_CODE_JSON_BAD_SURROGATE         111u
#define MIYURA_RIG_CODE_JSON_CONTROL_CHARACTER     112u
#define MIYURA_RIG_CODE_JSON_TRAILING_GARBAGE      113u
#define MIYURA_RIG_CODE_JSON_DOCUMENT_TOO_LARGE    114u
#define MIYURA_RIG_CODE_TYPE_MISMATCH              200u
#define MIYURA_RIG_CODE_MISSING_REQUIRED           201u
#define MIYURA_RIG_CODE_UNKNOWN_FIELD              202u
#define MIYURA_RIG_CODE_OUT_OF_RANGE               203u
#define MIYURA_RIG_CODE_BAD_ENUM                   204u
#define MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION 205u
#define MIYURA_RIG_CODE_DUPLICATE_NAME             206u
#define MIYURA_RIG_CODE_BAD_PATTERN                207u
#define MIYURA_RIG_CODE_BAD_CURVE                  208u
#define MIYURA_RIG_CODE_EMPTY_VALUE                210u
#define MIYURA_RIG_CODE_LIMIT_EXCEEDED             211u
#define MIYURA_RIG_CODE_NOT_FOUND                  304u
#define MIYURA_RIG_CODE_BAD_INDEX                  305u
#define MIYURA_RIG_CODE_BAD_HOST_CONVENTION        400u
#define MIYURA_RIG_CODE_BAD_MATRIX                 401u
#define MIYURA_RIG_CODE_NON_RIGID                  402u
#define MIYURA_RIG_CODE_BAD_SKELETON               403u
#define MIYURA_RIG_CODE_BAD_BONE_INDEX             404u
#define MIYURA_RIG_CODE_BAD_COLLIDER               405u
#define MIYURA_RIG_CODE_WRONG_STATE                406u
#define MIYURA_RIG_CODE_CHAIN_TOO_SHORT            407u
#define MIYURA_RIG_CODE_CHAIN_TOO_LONG             408u
#define MIYURA_RIG_CODE_TOO_MANY_CHAINS            409u
#define MIYURA_RIG_CODE_NO_PRESET                  410u
#define MIYURA_RIG_CODE_ZERO_LENGTH_SEGMENT        411u
#define MIYURA_RIG_CODE_CORE_REJECTED              412u
#define MIYURA_RIG_CODE_NON_FINITE_INPUT           413u
#define MIYURA_RIG_CODE_BAD_FLAGS                  415u
#define MIYURA_RIG_CODE_NO_CHAINS                  416u
#define MIYURA_RIG_CODE_NON_UNIFORM_SCALE          417u
#define MIYURA_RIG_CODE_ASSET_NO_BINDING           420u  /* no editor.miyura_rig, or a newer format */
#define MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND       421u
#define MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS       422u  /* two bones share the name, or the normalised name */
#define MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH    423u
#define MIYURA_RIG_CODE_ASSET_REST_MISMATCH        424u  /* host rest geometry differs by rest_fail_m or more */
#define MIYURA_RIG_CODE_ASSET_DIGEST_MISMATCH      425u  /* a recomputed T / C / P digest differs from metadata */
#define MIYURA_RIG_CODE_ASSET_RULE_VERSION         426u  /* compact form of other automatic rules that cannot be rebuilt here */
#define MIYURA_RIG_CODE_BAD_SESSION_CONFIG         501u
#define MIYURA_RIG_CODE_BAD_STEP_OPTIONS           502u
#define MIYURA_RIG_CODE_CORE_RUNTIME_ERROR         505u
/* 2.1 */
#define MIYURA_RIG_CODE_PROFILE_SELECTION          506u
#define MIYURA_RIG_CODE_EXTENSION_SELECTION        507u
#define MIYURA_RIG_CODE_FP_ENV                     508u
#define MIYURA_RIG_CODE_NON_FINITE_COMPUTATION     509u
#define MIYURA_RIG_CODE_SNAPSHOT_MISMATCH          510u
#define MIYURA_RIG_CODE_UNSUPPORTED                511u

/* ---------------------------------------------------------------- enumerations and flags */

/* MiyuraRigError.object_kind */
#define MIYURA_RIG_OBJECT_NONE          0u
#define MIYURA_RIG_OBJECT_DOCUMENT      1u
#define MIYURA_RIG_OBJECT_RULE          2u
#define MIYURA_RIG_OBJECT_PRESET        3u
#define MIYURA_RIG_OBJECT_BONE          5u
#define MIYURA_RIG_OBJECT_CHAIN         6u
#define MIYURA_RIG_OBJECT_COLLIDER      8u
#define MIYURA_RIG_OBJECT_MODEL         9u
#define MIYURA_RIG_OBJECT_CONVENTION    10u
#define MIYURA_RIG_OBJECT_SESSION       11u
#define MIYURA_RIG_OBJECT_FRAME         12u

/* Orthogonal preset axes: solver kind x fabric tier. */
#define MIYURA_RIG_SOLVER_CHAIN_HAIR_SNAPPY         0u
#define MIYURA_RIG_SOLVER_CHAIN_SOFT_RIBBON         1u
#define MIYURA_RIG_SOLVER_CHAIN_SEMI_RIGID_PENDANT  2u
#define MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING         3u
#define MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET          4u
#define MIYURA_RIG_SOLVER_COUNT                     5u

#define MIYURA_RIG_FABRIC_SILK_CHIFFON   0u
#define MIYURA_RIG_FABRIC_COTTON_LINEN   1u
#define MIYURA_RIG_FABRIC_DENIM_WOOL     2u
#define MIYURA_RIG_FABRIC_LEATHER_ARMOR  3u
#define MIYURA_RIG_FABRIC_COUNT          4u
#define MIYURA_RIG_FABRIC_NONE           0xFFFFFFFFu

/* Pure-topology collision zones (collider layer bits). */
#define MIYURA_RIG_ZONE_LAYER_HEAD          (1u << 0)
#define MIYURA_RIG_ZONE_LAYER_TORSO_LEG     (1u << 1)
#define MIYURA_RIG_ZONE_LAYER_UPPER_ARM     (1u << 2)
#define MIYURA_RIG_ZONE_LAYER_FOREARM_HAND  (1u << 3)
#define MIYURA_RIG_ZONE_LAYER_ALL           0x0000000Fu

/* Host conventions. */
#define MIYURA_RIG_MATRIX_ROW_MAJOR     0u
#define MIYURA_RIG_MATRIX_COLUMN_MAJOR  1u
#define MIYURA_RIG_ELEMENT_FLOAT32      0u
#define MIYURA_RIG_ELEMENT_FLOAT64      1u
#define MIYURA_RIG_QUAT_WXYZ            0u
#define MIYURA_RIG_QUAT_XYZW            1u
#define MIYURA_RIG_AXIS_PLUS_X   0u
#define MIYURA_RIG_AXIS_MINUS_X  1u
#define MIYURA_RIG_AXIS_PLUS_Y   2u
#define MIYURA_RIG_AXIS_MINUS_Y  3u
#define MIYURA_RIG_AXIS_PLUS_Z   4u
#define MIYURA_RIG_AXIS_MINUS_Z  5u
#define MIYURA_RIG_OUTPUT_REL_PARENT_POSE  0u
#define MIYURA_RIG_OUTPUT_REL_OWN_REST     1u
#define MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE  1u

/* MiyuraRigBoneEntry.flags */
#define MIYURA_RIG_BONE_HAS_ANIMATION    1u
#define MIYURA_RIG_BONE_HAS_CONSTRAINT   2u
#define MIYURA_RIG_BONE_IS_DEFORM        4u
#define MIYURA_RIG_BONE_IS_END           8u
#define MIYURA_RIG_BONE_NONE             0xFFFFFFFFu

/* miyura_rig_discover_chains flags */
#define MIYURA_RIG_DISCOVER_STRIP_NAMES  1u  /* pure topology: bone-name rules are ignored */
#define MIYURA_RIG_DISCOVER_FLAGS_KNOWN  1u

/* MiyuraRigChainInfo.skip_reason */
#define MIYURA_RIG_SKIP_NONE          0u
#define MIYURA_RIG_SKIP_TOO_SHORT     1u
#define MIYURA_RIG_SKIP_TOO_LONG      2u
#define MIYURA_RIG_SKIP_ZERO_SEGMENT  3u
#define MIYURA_RIG_SKIP_NO_PRESET     4u
#define MIYURA_RIG_SKIP_USER          5u
/* The chain asked for a cloth preset but its column does not fit the lattice of its group, or its closed ring flares at rest (hem
 * radius above 1.25 x waist radius, no user-assigned preset) without being one cloth (MIYURA_RIG_RETREAT_FLARE); it falls
 * back to a plain ribbon chain and is still simulated (so it does not count as skipped in
 * MiyuraRigModelCounts::skipped_chain_count). */
#define MIYURA_RIG_SKIP_SHEET_MISMATCH 6u
/* No bone of the chain nor any descendant carries a skin vertex (weight > 0.05); only with a skin given. A preset assigned
 * with miyura_rig_set_chain_preset revives the chain. */
#define MIYURA_RIG_SKIP_NO_SKIN       7u

/* MiyuraRigChainInfo.flags */
#define MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED        1u
#define MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED  2u
#define MIYURA_RIG_CHAIN_FLAG_IN_SHEET            4u
#define MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED        8u  /* PMX mode: nodes' bodies disagree on group / mask; the root's is used */

/* MiyuraRigSessionConfig.input_space */
#define MIYURA_RIG_INPUT_SPACE_WORLD     0u
#define MIYURA_RIG_INPUT_SPACE_ARMATURE  1u

/* MiyuraRigStepOptions.flags */
#define MIYURA_RIG_STEP_FLAG_RESET_STATE              (1u << 0)
#define MIYURA_RIG_STEP_FLAG_OVERRIDE_LINEAR_INERTIA  (1u << 1)
#define MIYURA_RIG_STEP_FLAG_RESET_TO_POSE            (1u << 2)
#define MIYURA_RIG_STEP_FLAG_PAUSE                    (1u << 3)
#define MIYURA_RIG_STEP_FLAG_DIAG_RESIDUALS           (1u << 4)  /* core MIYURA_FRAME_FLAG_DIAG_RESIDUALS: residuals in
                                                                  * read_core_stats (chain body = core_chain_index) */
#define MIYURA_RIG_STEP_FLAGS_KNOWN                   0x0000001Fu

/* MiyuraRigStepOptions.wind_flags (same bits as the core wind field) */
#define MIYURA_RIG_WIND_FLAG_ENABLED        (1u << 0)
#define MIYURA_RIG_WIND_FLAG_GUST           (1u << 1)
#define MIYURA_RIG_WIND_FLAG_SPATIAL_PHASE  (1u << 2)
#define MIYURA_RIG_WIND_FLAGS_KNOWN         0x00000007u

/* MiyuraRigGround.flags */
#define MIYURA_RIG_GROUND_FLAG_ENABLED           (1u << 0)
#define MIYURA_RIG_GROUND_FLAG_TANGENT_FRICTION  (1u << 1)
#define MIYURA_RIG_GROUND_FLAGS_KNOWN            0x00000003u

/* Diagnostics: MiyuraRigDiagCollider.source_kind / flags */
#define MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT   0u
#define MIYURA_RIG_COLLIDER_SOURCE_BONE_FIT   1u
#define MIYURA_RIG_COLLIDER_SOURCE_HOST       2u  /* host primitive on a bone (miyura_rig_add_collider) */
#define MIYURA_RIG_COLLIDER_SOURCE_PMX        3u  /* PMX static rigid body */
#define MIYURA_RIG_COLLIDER_SOURCE_VRM        4u  /* VRM spring-bone collider (mapped by the host) */
#define MIYURA_RIG_COLLIDER_SOURCE_WORLD      5u  /* static world primitive, no bone */
#define MIYURA_RIG_COLLIDER_SOURCE_ASSET      6u  /* explicit collider read from a rig asset */
#define MIYURA_RIG_DIAG_COLLIDER_FLAG_SWEPT_CCD     (1u << 0)
#define MIYURA_RIG_DIAG_COLLIDER_FLAG_NEAR_BARRIER  (1u << 1)
#define MIYURA_RIG_DIAG_COLLIDER_FLAG_DYNAMIC       (1u << 2)
#define MIYURA_RIG_DIAG_COLLIDER_FLAG_OVERRIDDEN    (1u << 3)  /* radius or margin set by a collider override */

/* Collider overrides (MiyuraRigColliderOverride.flags); flags == 0 removes the override (auto-fit again). */
#define MIYURA_RIG_COLLIDER_OVERRIDE_DISABLE      (1u << 0)  /* the collider is left out of the model */
#define MIYURA_RIG_COLLIDER_OVERRIDE_RADIUS       (1u << 1)  /* radius replaces the fitted radius */
#define MIYURA_RIG_COLLIDER_OVERRIDE_MARGIN       (1u << 2)  /* margin replaces the zone inflation margin */
#define MIYURA_RIG_COLLIDER_OVERRIDE_FLAGS_KNOWN  0x00000007u

/* Diagnostics: MiyuraRigDiagPushout.body_kind (matches core MIYURA_BODY_KIND_*) and flags */
#define MIYURA_RIG_PUSHOUT_FLAG_ROOT_PINNED_SKIPPED     (1u << 0)
#define MIYURA_RIG_PUSHOUT_FLAG_PUSHED                  (1u << 1)
#define MIYURA_RIG_PUSHOUT_FLAG_CAP_CLAMPED             (1u << 2)
#define MIYURA_RIG_PUSHOUT_FLAG_TIGHTENED               (1u << 3)
#define MIYURA_RIG_PUSHOUT_FLAG_DISABLED_FULLY_BURIED   (1u << 4)
#define MIYURA_RIG_PUSHOUT_FLAG_PARTIAL_NODE_EXCLUDED   (1u << 5)

/* Diagnostics: MiyuraRigDiagColliderAdjust.filter_status */
#define MIYURA_RIG_FILTER_ACTIVE          0u
#define MIYURA_RIG_FILTER_LAYER_MASKED    1u  /* body layer mask does not include the zone */
#define MIYURA_RIG_FILTER_MIN_NODE_GATED  2u
#define MIYURA_RIG_FILTER_TIGHTENED       3u
#define MIYURA_RIG_FILTER_NODES_EXCLUDED  4u
#define MIYURA_RIG_FILTER_DISABLED        5u

/* Build options */
#define MIYURA_RIG_BUILD_FLAG_DISABLE_PUSHOUT   (1u << 0)
#define MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS    (1u << 1)
/* collider source mode. Native = HOST / PMX / VRM / WORLD primitives; fit = skin / bone fit (or the asset's
 * explicit list). Neither bit: mixed, natives first, and a bone that carries a native primitive is not fitted
 * (SKIPPED_EXISTING). Both bits -> INVALID_ARGUMENT. */
#define MIYURA_RIG_BUILD_FLAG_COLLIDERS_FIT_ONLY     (1u << 2)
#define MIYURA_RIG_BUILD_FLAG_COLLIDERS_NATIVE_ONLY  (1u << 3)
#define MIYURA_RIG_BUILD_FLAGS_KNOWN            0x0000000Fu

/* Hard limits */
#define MIYURA_RIG_MAX_NAME_BYTES  255u

/* ---------------------------------------------------------------- handles */
typedef struct MiyuraRigContext MiyuraRigContext;
typedef struct MiyuraRigSession MiyuraRigSession;

/* Core types referenced by the debug-mesh query and the 2.1 session entry points (see miyura/miyura.h). */
struct MiyuraSheetDebugParticle;
struct MiyuraSheetDebugEdge;
struct MiyuraExtensionSelect;
struct MiyuraInstanceIdentity;
struct MiyuraDigestSet;

/* ---------------------------------------------------------------- structures */

/* 1. MiyuraRigVersionInfo (32 B, align 8) */
typedef struct MiyuraRigVersionInfo {
    uint32_t    struct_size;
    uint32_t    abi_major;
    uint32_t    abi_minor;
    uint32_t    patch;
    uint32_t    core_abi_major;
    uint32_t    core_abi_minor;
    const char* build_id;
} MiyuraRigVersionInfo;

/* 2. MiyuraRigError (256 B, align 8) */
typedef struct MiyuraRigError {
    uint32_t struct_size;
    uint32_t code;
    uint32_t object_kind;
    int32_t  object_index;
    int32_t  chain_index;
    int32_t  node_index;
    int32_t  bone_index;
    int32_t  core_status;
    int64_t  frame_index;
    char     message[160];
    char     path[56];
} MiyuraRigError;

/* 3. MiyuraRigHostConvention (136 B, align 8)
 * Authoritative vector = axis_map * host vector; positions: p = unit_scale * S * (p_host - reference_origin). */
typedef struct MiyuraRigHostConvention {
    uint32_t struct_size;
    uint32_t matrix_order;
    uint32_t element_type;
    uint32_t quat_order;
    uint32_t bone_axis;
    uint32_t output_rotation_ref;
    uint32_t flags;
    uint32_t reserved0;
    double   axis_map[9];
    double   unit_scale;
    double   reference_origin[3];
} MiyuraRigHostConvention;

/* 4. MiyuraRigBoneEntry (24 B, align 8) */
typedef struct MiyuraRigBoneEntry {
    const char* name;
    size_t      name_len;
    int32_t     parent;
    uint32_t    flags;
} MiyuraRigBoneEntry;

/* 5. MiyuraRigSkeletonDesc (40 B, align 8) */
typedef struct MiyuraRigSkeletonDesc {
    uint32_t                  struct_size;
    uint32_t                  bone_count;
    const MiyuraRigBoneEntry* bones;
    const void*               rest_matrices;
    const void*               head_positions;
    const void*               tail_positions;
} MiyuraRigSkeletonDesc;

/* 6. MiyuraRigSkinDesc (40 B, align 8): optional skinning data used for zone classification and collider fitting.
 * positions: [vertex_count x 3] host elements. Weights are CSR: weight_offsets[vertex_count + 1], weight_bones[], weights[]. */
typedef struct MiyuraRigSkinDesc {
    uint32_t        struct_size;
    uint32_t        vertex_count;
    const void*     positions;
    const uint32_t* weight_offsets;
    const uint32_t* weight_bones;
    const float*    weights;
} MiyuraRigSkinDesc;

/* 7. MiyuraRigChainInfo (64 B, align 4) */
typedef struct MiyuraRigChainInfo {
    uint32_t struct_size;
    uint32_t root_bone;
    uint32_t bone_count;
    uint32_t node_count;
    int32_t  anchor_bone;
    int32_t  parent_chain;
    int32_t  preset_index;
    uint32_t solver_kind;
    uint32_t skip_reason;
    uint32_t flags;
    uint32_t collision_layer_mask;
    int32_t  sheet_index;
    int32_t  sheet_column;
    uint32_t reserved0[3];
} MiyuraRigChainInfo;

/* 8. MiyuraRigPresetInfo (64 B, align 4) */
typedef struct MiyuraRigPresetInfo {
    uint32_t struct_size;
    uint32_t solver_kind;
    uint32_t fabric_tier;
    uint32_t reserved0;
    float    stiffness_rate;
    float    damping_rate;
    float    mass_kg;
    float    collision_margin_m;
    float    area_density;
    float    warp_compliance;
    float    weft_compliance;
    float    shear_compliance;
    float    bend_compliance;
    float    aero_drag;
    float    aero_lift;
    float    sheet_damping_rate;
} MiyuraRigPresetInfo;

/* 9. MiyuraRigBuildOptions (16 B, align 4) */
typedef struct MiyuraRigBuildOptions {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t reserved0[2];
} MiyuraRigBuildOptions;

/* 10. MiyuraRigModelCounts (64 B, align 4) */
typedef struct MiyuraRigModelCounts {
    uint32_t struct_size;
    uint32_t chain_count;
    uint32_t sheet_count;
    uint32_t collider_count;
    uint32_t root_slot_count;
    uint32_t collider_slot_count;
    uint32_t total_chain_nodes;
    uint32_t total_sheet_nodes;
    uint32_t output_bone_count;
    uint32_t skipped_chain_count;
    uint32_t diag_collider_count;
    uint32_t diag_pushout_count;
    uint32_t diag_adjust_count;
    uint32_t reserved0[3];
} MiyuraRigModelCounts;

/* 11. MiyuraRigOutputBone (16 B, align 4): order of the rows written by step_online. */
typedef struct MiyuraRigOutputBone {
    uint32_t bone;
    uint32_t body_kind;   /* core MIYURA_BODY_KIND_CHAIN = 0, MIYURA_BODY_KIND_SHEET = 1 */
    uint32_t body_index;
    uint32_t node_index;  /* chain node index, or sheet row * col_count + col */
} MiyuraRigOutputBone;

/* MiyuraRigSessionConfig.flags. DROP_LATE_TIME: a frame that cannot be caught up within max_substeps drops the rest of its
 * time instead of owing it to the next frames, so a slow stretch is not replayed fast afterwards. For hosts that run in real
 * time; a bake must leave it off, or its time would run short. The dropped time shows in the core statistics. */
#define MIYURA_RIG_SESSION_FLAG_DROP_LATE_TIME  (1u << 0)
#define MIYURA_RIG_SESSION_FLAGS_KNOWN          0x00000001u

/* 12. MiyuraRigSessionConfig (48 B, align 4) */
typedef struct MiyuraRigSessionConfig {
    uint32_t struct_size;
    uint32_t flags;                      /* MIYURA_RIG_SESSION_FLAG_* */
    uint32_t time_policy;                /* core MIYURA_TIME_POLICY_* */
    uint32_t max_substeps;               /* [1, 64] */
    uint32_t input_space;                /* MIYURA_RIG_INPUT_SPACE_* */
    uint32_t initial_warmup_steps;       /* silent warm-up steps at create / reset */
    float    fixed_dt_seconds;           /* > 0 */
    float    max_dt_clamp;               /* > 0, seconds */
    float    time_scale;                 /* [0, 4] */
    float    root_linear_inertia_scale;  /* [0, 1]: 1 keeps full translational inertia, 0 follows the root rigidly */
    float    root_angular_inertia_scale; /* [0, 1] */
    uint32_t reserved0;
} MiyuraRigSessionConfig;

/* 13. MiyuraRigStepOptions (88 B, align 8) */
typedef struct MiyuraRigStepOptions {
    uint32_t struct_size;
    uint32_t flags;                          /* MIYURA_RIG_STEP_FLAG_* */
    float    dt_seconds;                     /* >= 0 */
    float    override_linear_inertia_scale;  /* used with STEP_FLAG_OVERRIDE_LINEAR_INERTIA, [0, 1] */
    double   sim_time_seconds;
    uint64_t frame_index;
    uint32_t warmup_steps_override;          /* with RESET_STATE: > 0 replaces the session warm-up count */
    uint32_t reserved0;
    float    wind_velocity_mps[3];           /* host axes (axis_map applied, unit_scale not applied) */
    float    gust_amplitude_mps;
    float    gust_freq_hz;
    float    turbulence_amplitude_mps;
    float    turbulence_freq_hz;
    float    spatial_wave_number;
    float    phase_offset_rad;
    uint32_t wind_seed;
    uint32_t wind_flags;                     /* MIYURA_RIG_WIND_FLAG_* */
    uint32_t reserved1;
} MiyuraRigStepOptions;

/* 14. MiyuraRigGround (80 B, align 8): session-level ground plane in host world space. */
typedef struct MiyuraRigGround {
    uint32_t struct_size;
    uint32_t flags;
    double   point[3];
    double   normal[3];
    double   margin;
    float    restitution;
    float    static_friction;
    float    dynamic_friction;
    float    stiffness_scale;
} MiyuraRigGround;

/* 15. MiyuraRigSessionInfo (64 B, align 4) */
typedef struct MiyuraRigSessionInfo {
    uint32_t struct_size;
    uint32_t chain_count;
    uint32_t sheet_count;
    uint32_t total_chain_nodes;
    uint32_t total_sheet_nodes;
    uint32_t skeleton_bone_count;
    uint32_t output_bone_count;
    uint32_t root_slot_count;
    uint32_t collider_slot_count;
    uint32_t collider_count;
    uint32_t state_bytes;
    uint32_t input_space;
    uint32_t quat_order;
    uint32_t reserved0[3];
} MiyuraRigSessionInfo;

/* 16. MiyuraRigDiagCollider (64 B, align 4): one effective body collider. Geometry is in host space and host length units. */
typedef struct MiyuraRigDiagCollider {
    uint32_t struct_size;
    uint32_t collider_index;
    int32_t  bone_a;
    int32_t  bone_b;
    uint32_t zone_layer_mask;
    uint32_t source_kind;
    float    point_a[3];
    float    point_b[3];
    float    fit_radius;
    float    effective_radius;
    float    inflation_margin;
    uint32_t flags;
} MiyuraRigDiagCollider;

/* 17. MiyuraRigDiagPushout (48 B, align 4): one row per simulated node. pushout_delta is in host space and host units. */
typedef struct MiyuraRigDiagPushout {
    uint32_t struct_size;
    uint32_t body_kind;
    uint32_t body_index;
    uint32_t node_index;
    int32_t  bone_index;
    uint32_t flags;
    float    pushout_delta[3];
    float    raw_penetration_m;
    float    cap_limit_m;
    int32_t  primary_collider_index;
} MiyuraRigDiagPushout;

/* 18. MiyuraRigDiagColliderAdjust (48 B, align 8): per (body, collider) filter / tighten / exclusion table. For a sheet the
 * push-out decides column by column: node_exclude_mask holds the rows excluded in any column, tightened_radius the smallest
 * radius of any column; the push-out rows name the nodes. */
typedef struct MiyuraRigDiagColliderAdjust {
    uint32_t struct_size;
    uint32_t body_kind;
    uint32_t body_index;
    uint32_t collider_index;
    uint32_t zone_layer_mask;
    uint32_t body_layer_mask;
    uint32_t filter_status;
    uint32_t min_node_index;
    float    fit_radius;
    float    tightened_radius;
    uint64_t node_exclude_mask;
} MiyuraRigDiagColliderAdjust;

/* 19. MiyuraRigColliderOverride (32 B, align 4): host adjustment of one collider, matched on every later build_model by
 * (bone_a, bone_b, zone_layer_mask) as MiyuraRigDiagCollider reports them. radius and margin are in host units.
 * Overrides live in the context until removed (flags 0) or cleared; disabled colliders are not listed by
 * get_diag_colliders, so the host keeps its own list to offer re-enabling them. */
typedef struct MiyuraRigColliderOverride {
    uint32_t struct_size;
    int32_t  bone_a;
    int32_t  bone_b;
    uint32_t zone_layer_mask;
    uint32_t flags;
    float    radius;
    float    margin;
    uint32_t reserved0;
} MiyuraRigColliderOverride;

/* 20. MiyuraRigSessionIdentity (32 B, align 8), 2.1: the core identity a session is created with.
 * profile_version must be 3 in this version (else MIYURA_RIG_ERR_UNSUPPORTED_PROFILE); run_mode is a core
 * MIYURA_RUN_MODE_*; extensions: extension_count core selections (ascending ids), NULL when the count is 0. */
typedef struct MiyuraRigSessionIdentity {
    uint32_t                            struct_size;
    uint32_t                            profile_version;
    uint32_t                            run_mode;
    uint32_t                            extension_count;
    const struct MiyuraExtensionSelect* extensions;
    uint64_t                            reserved0;
} MiyuraRigSessionIdentity;

/* ---------------------------------------------------------------- 2.1 extension path */
/* Preset categories ("category" in presets v2; without it the solver kind decides, rule v1). */
#define MIYURA_RIG_CATEGORY_HAIR       0u
#define MIYURA_RIG_CATEGORY_SKIRT      1u
#define MIYURA_RIG_CATEGORY_CAPE       2u
#define MIYURA_RIG_CATEGORY_RIBBON     3u
#define MIYURA_RIG_CATEGORY_CLOTH      4u
#define MIYURA_RIG_CATEGORY_ACCESSORY  5u
#define MIYURA_RIG_CATEGORY_BREAST     6u
#define MIYURA_RIG_CATEGORY_COUNT      7u

/* Model-level extension mode. INHERIT: an extension whose default_mode is ON (X2, X5) is enabled and the automatic
 * rule v1 configures the chains its presets leave alone; a default-OFF one (X9, X12) is enabled only when a preset
 * field or instance input makes its block non-neutral, and is not filled in. ON: enabled, the rule runs. OFF: never
 * enabled. Preset fields always win over the rule. Assets load with every extension OFF.
 * Rule v1 (initial constants, calibrated later): X5 jump policy 3 with thresholds 8 m/s x (height / 1.6 m) and
 * 4 pi rad/s times the nominal frame interval (rotation at least 1e-3 rad), fade 0.25 s, no reference blend; X9 one
 * group bit per skirt candidate group, four hair quadrants about the head and the ribbons, hair / ribbons <-> skirt and
 * skirt groups with each other, pairs farther than 3 cm (clearance) at rest dropped per group, skirt-skirt segment
 * tests, shells on closed skirt groups of 4 columns or more, degraded above 4096 candidate chain pairs; X12 skirt and
 * cape chains get a proxy point 0.5 x the last segment (5 - 50 mm) with the last node's radius, static colliders on,
 * ground when the chain has ground contact. */
#define MIYURA_RIG_EXT_MODE_INHERIT  0u
#define MIYURA_RIG_EXT_MODE_OFF      1u
#define MIYURA_RIG_EXT_MODE_ON       2u

/* 21. MiyuraRigExtensionInfo (48 B, align 4): one core extension the rig configures. field_count counts the preset
 * fields and the instance-level fields; key is the preset "extensions" key, NUL-terminated. */
typedef struct MiyuraRigExtensionInfo {
    uint32_t struct_size;
    uint32_t extension_id;
    uint32_t version;
    uint32_t implemented;     /* 1: the linked core offers this id and version */
    uint32_t field_count;
    uint32_t reserved0;
    char     key[8];
    uint32_t rule_version;    /* automatic configuration rule version; 0 = none */
    uint32_t default_mode;    /* MIYURA_RIG_EXT_MODE_OFF / ON for new projects */
    uint32_t stats_bytes;     /* per-object statistics record; 0 = none */
    uint32_t reserved1;
} MiyuraRigExtensionInfo;

/* MiyuraRigChainBuildInfo.retreat_reason: why a chain whose requested preset is a cloth solver was not built as a
 * sheet column (it then runs as a plain chain with a ribbon preset of the same fabric, or is not built). */
#define MIYURA_RIG_RETREAT_NONE            0u
#define MIYURA_RIG_RETREAT_ROW_MISMATCH    1u  /* bone count or preset differs from the rest of its candidate group */
#define MIYURA_RIG_RETREAT_TOO_FEW_COLUMNS 2u  /* group below 3 columns (ring) / 2 (open), or fewer than 2 rows */
#define MIYURA_RIG_RETREAT_FLARE           3u  /* flared closed ring that is not one cloth: columns on
    different anchors, under 6 columns, more than 2 neighbouring pairs not joined by skin below the waistband, no skin
    (a compact asset keeps the answer, so it needs none), or a v2 asset */
#define MIYURA_RIG_RETREAT_LIMB_CUT_SINGLE 4u  /* a single column left between two cuts */
#define MIYURA_RIG_RETREAT_SHEET_LIMIT     5u  /* core sheet limit reached */
#define MIYURA_RIG_RETREAT_SHEETS_DISABLED 6u  /* MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS */
#define MIYURA_RIG_RETREAT_USER            7u  /* reserved for a user decision; not reported yet */

/* MiyuraRigChainBuildInfo.group_flags (candidate group before any retreat) */
#define MIYURA_RIG_GROUP_FLAG_CLOSED     (1u << 0)  /* the group is a closed ring */
#define MIYURA_RIG_GROUP_FLAG_CUT_AFTER  (1u << 1)  /* cut between this column and the next (ring: wraps): different limbs,
    or an opening of a flared ring */
#define MIYURA_RIG_GROUP_FLAG_SLIT_AFTER (1u << 2)  /* design slit after this column */

/* 22. MiyuraRigChainBuildInfo (64 B, align 4): what the last build made of one discovered chain. group_id numbers
 * the candidate groups of cloth chains (columns clustered by root height) before ring ordering, limb cuts and every
 * retreat, so a chain that fell back to a plain chain still reports its group, its column in ring / lateral order and
 * the reason. collider_sources: bit (1 << MIYURA_RIG_COLLIDER_SOURCE_*) of the colliders the built body can touch
 * (layer masks intersect). */
typedef struct MiyuraRigChainBuildInfo {
    uint32_t struct_size;
    uint32_t chain;               /* rig discovery index */
    int32_t  core_chain_index;    /* chain in the core model; -1 = not built or merged into a sheet */
    int32_t  requested_preset;    /* user or automatic choice; -1 = none */
    int32_t  effective_preset;    /* preset the body was built with; -1 = not built */
    uint32_t requested_solver;    /* MIYURA_RIG_SOLVER_* of the requested preset (0 when none) */
    uint32_t effective_solver;    /* solver of the built body (a ring piece runs as an open sheet) */
    uint32_t retreat_reason;      /* MIYURA_RIG_RETREAT_* */
    int32_t  group_id;            /* candidate group; -1 = none (not a cloth chain, or alone at its height) */
    int32_t  group_column;        /* column in the ordered group; -1 = not in the group's columns */
    uint32_t group_flags;         /* MIYURA_RIG_GROUP_FLAG_* */
    uint32_t extension_mask;      /* bit (id - 1): the chain's record is non-neutral in that enabled extension */
    int32_t  x5_reference_bone;
    uint32_t collider_sources;    /* see above */
    uint32_t effective_layer_mask;
    int32_t  sheet_index;         /* sheet the chain was merged into, -1 = none */
} MiyuraRigChainBuildInfo;

/* 25. MiyuraRigColliderDesc (240 B, align 8): one native collision primitive. Lengths in host units.
 * The primitive frame `local` is relative to the bone's rest matrix (WORLD: a world matrix), in the host convention's
 * matrix order, rigid (unit scale). p0 / p1 / radii are in the primitive frame:
 *   SPHERE: p0 centre, radii[0] r.  CAPSULE: p0, p1 axis ends, radii[0] r.  TAPERED_CAPSULE: radii[0] at p0, radii[1]
 *   at p1.  OBB: p0 centre, radii = half extents along the frame axes (p1 ignored).  HALF_SPACE_PLANE: p0 a point on
 *   the plane, p1 its outward normal (radii ignored).
 * kind is a core MIYURA_COLLIDER_*; ELLIPSOID -> MIYURA_RIG_ERR_UNSUPPORTED. bone: rig bone index; MIYURA_RIG_BONE_NONE
 * only with source_kind WORLD (static). source_kind: HOST, PMX, VRM or WORLD. layer_mask 0 = the rig's automatic
 * zone of the bone (WORLD: every zone). flags must be 0. surface_friction and barrier_stiffness in [0, 1];
 * barrier_width and one_sided_margin >= 0 (a barrier width > 0 turns the core near barrier on). */
typedef struct MiyuraRigColliderDesc {
    uint32_t struct_size;
    uint32_t kind;
    uint32_t bone;
    uint32_t source_kind;
    uint32_t layer_mask;
    uint32_t flags;
    double   local[16];
    double   p0[3];
    double   p1[3];
    double   radii[3];
    float    surface_friction;
    float    barrier_width;
    float    barrier_stiffness;
    float    one_sided_margin;
} MiyuraRigColliderDesc;

/* PMX rigid-body topology (structures as in rig 0.1.1). Public PMX semantics: kind 0 = static (follows
 * its bone, a collider), 1 = dynamic, 2 = dynamic aligned to the bone (treated as dynamic); group 0..15; ignore_mask
 * bit k set = no collision with group k. size in host units: sphere size[0] = r; box = half extents along the body's
 * local x, y, z; capsule size[0] = r, size[1] = distance between the cap centres, axis along local Y. */
#define MIYURA_RIG_PBODY_STATIC           0u
#define MIYURA_RIG_PBODY_DYNAMIC          1u
#define MIYURA_RIG_PBODY_DYNAMIC_ALIGNED  2u
#define MIYURA_RIG_SHAPE_SPHERE   0u
#define MIYURA_RIG_SHAPE_CAPSULE  1u
#define MIYURA_RIG_SHAPE_BOX      2u
/* PMX collision group g occupies collider layer bit (MIYURA_RIG_PMX_LAYER_SHIFT + g); bits 0..3 stay the four zones. */
#define MIYURA_RIG_PMX_LAYER_SHIFT  4u

/* 26. MiyuraRigPhysicsBody (304 B, align 8) */
typedef struct MiyuraRigPhysicsBody {
    uint32_t bone;                /* MIYURA_RIG_BONE_NONE = no bone (ignored) */
    uint32_t kind;                /* MIYURA_RIG_PBODY_* */
    uint32_t shape;               /* MIYURA_RIG_SHAPE_* */
    uint32_t group;               /* 0..15 */
    uint32_t ignore_mask;         /* 16 bits */
    uint32_t flags;               /* must be 0 */
    double   size[3];
    double   world_matrix[16];    /* body world transform, same space and matrix order as the skeleton's rest matrices;
                                   * scale is ignored (size gives the extent) */
    double   ref_bone_world[16];  /* all zero: world_matrix is at the bone's rest pose; otherwise the bone's world matrix
                                   * when world_matrix was sampled (the body is placed relative to it) */
} MiyuraRigPhysicsBody;

/* 27. MiyuraRigPhysicsJoint (8 B): the two bodies a joint connects (indices into the body array). */
typedef struct MiyuraRigPhysicsJoint {
    uint32_t body_a;
    uint32_t body_b;
} MiyuraRigPhysicsJoint;

#define MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE     1u  /* node radii from the preset curve, not the bodies */
#define MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS  2u  /* keep static bodies for anchors, add no PMX colliders */
#define MIYURA_RIG_PHYS_FLAGS_KNOWN                 0x00000003u

/* 28. MiyuraRigPhysicsRigInfo (40 B, align 4) */
typedef struct MiyuraRigPhysicsRigInfo {
    uint32_t struct_size;
    uint32_t active;                  /* 1 = PMX mode */
    uint32_t body_count;
    uint32_t joint_count;
    uint32_t dynamic_body_count;      /* kind 1 / 2 with a bone */
    uint32_t static_prim_count;       /* PMX colliders made from static bodies */
    uint32_t ignored_body_count;      /* bodies without a bone */
    uint32_t mixed_filter_chain_count;/* discovered chains with MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED */
    uint32_t flags;
    uint32_t reserved0;
} MiyuraRigPhysicsRigInfo;

/* MiyuraRigChainFilter.flags */
#define MIYURA_RIG_CHAIN_FILTER_LAYER_MASK    (1u << 0)  /* layer_mask replaces the automatic four-zone mask */
#define MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE  (1u << 1)  /* node_exclude_mask: bit i = node i ignores static colliders */

/* 24. MiyuraRigChainFilter (24 B, align 8): per-chain static collision filter, kept by root bone name. */
typedef struct MiyuraRigChainFilter {
    uint32_t struct_size;
    uint32_t flags;               /* MIYURA_RIG_CHAIN_FILTER_* */
    uint32_t layer_mask;
    uint32_t reserved0;           /* must be 0 */
    uint64_t node_exclude_mask;
} MiyuraRigChainFilter;

/* 23. MiyuraRigSessionBuildOptions (16 B, align 4) */
typedef struct MiyuraRigSessionBuildOptions {
    uint32_t struct_size;
    uint32_t run_mode;            /* core MIYURA_RUN_MODE_* */
    uint32_t flags;               /* must be 0 */
    uint32_t reserved0;
} MiyuraRigSessionBuildOptions;

/* ---------------------------------------------------------------- functions: lifecycle and documents */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_version(MiyuraRigVersionInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_create(MiyuraRigContext** out_ctx);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_destroy(MiyuraRigContext* ctx);

/* Rules / presets require "schema_version": 2; v1 -> MIYURA_RIG_ERR_UNSUPPORTED_VERSION.
 * load_presets on a context that was built keeps its chains (requested presets matched by name) and rebuilds the
 * model with the same options, ready for miyura_rig_session_update_params; the new presets stay loaded when that
 * rebuild fails (the error is returned, the model is unbuilt). If a preset in use is gone, or the context was not
 * built, the chains are dropped and discover_chains must run again. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_rules(MiyuraRigContext* ctx, const char* json, size_t json_len,
                                                     MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_presets(MiyuraRigContext* ctx, const char* json, size_t json_len,
                                                       MiyuraRigError* err);
/* Asset ("schema": "miyura.asset/2"): host convention, skeleton, explicit colliders and declared chain roots.
 * v1 assets -> MIYURA_RIG_ERR_UNSUPPORTED_VERSION. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_asset(MiyuraRigContext* ctx, const char* json, size_t json_len,
                                                     MiyuraRigError* err);

/* Asset v3 ("schema": "miyura.asset/3"): the envelope. The full form carries the core profile-3 model
 * (1:1 with MiyuraModelDesc), metadata (created / rig ABI, extension blocks as lowercase hex, the three core digests
 * T / C / P) and editor.miyura_rig (format 2): the binding of slots and output bones to skeleton bones by name, the
 * output rows' rest frames and the bones' rest geometry. The compact form (the default) has no model, an empty
 * bone_table and extension params "": editor.miyura_rig (format 2) holds the rebuild recipe, i.e. the context as the
 * build starts from it: the bones the build touches with their ancestors (authority space), the body classification,
 * the discovered chains with what the skin decided (cut end bones, skin cross-section radii), the colliders before
 * host overrides, native primitives, overrides, filters, X2 declarations, reference bones, PMX joint links, extension
 * modes / rule versions / instance fields, and every preset in order (built-in unchanged ones by name and digest,
 * others embedded). Both forms of one context give the same digests and trajectories. Digests are computed on the built model with run_mode REFERENCE, no time config, no warm-up steps and session
 * inertia scale 1. Floats are binary32: shortest round-trip decimals, or C99 hex strings with HEX_F32. */
#define MIYURA_RIG_SCHEMA_ASSET_V3    "miyura.asset/3"
typedef struct MiyuraRigAssetExportOptions {
    uint32_t struct_size;
    uint32_t flags;        /* MIYURA_RIG_ASSET_EXPORT_*; unknown bits -> CODE_BAD_FLAGS */
} MiyuraRigAssetExportOptions;
#define MIYURA_RIG_ASSET_EXPORT_HEX_F32     1u  /* float_encoding "hex_f32" (default "decimal_shortest") */
#define MIYURA_RIG_ASSET_EXPORT_NO_SOURCES  2u  /* full form without its edit state (editor.miyura_rig.recipe: rules, presets,
                                                    declarations); only with FULL (else BAD_FLAGS) */
#define MIYURA_RIG_ASSET_EXPORT_FULL        4u  /* full form (model + binding) */
#define MIYURA_RIG_ASSET_EXPORT_FLAGS_KNOWN 0x00000007u
/* From the built model (pipeline build or asset mode). Two-step: buf NULL or buf_size < *out_len + 1 ->
 * BUFFER_TOO_SMALL with *out_len set; otherwise the text and a terminating NUL, OK. opt NULL: compact form.
 * Not built -> WRONG_STATE; the compact form also needs a pipeline build (asset mode -> WRONG_STATE). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_export_asset(const MiyuraRigContext* ctx, const MiyuraRigAssetExportOptions* opt,
                                                       char* buf, size_t buf_size, size_t* out_len, MiyuraRigError* err);

typedef struct MiyuraRigAssetImportOptions {
    uint32_t struct_size;
    uint32_t flags;        /* MIYURA_RIG_ASSET_IMPORT_* */
    float    rest_warn_m;  /* rest geometry deviation counted as a warning (authority metres), default 1e-5 */
    float    rest_fail_m;  /* refused from here on (CODE_ASSET_REST_MISMATCH), default 1e-3 */
} MiyuraRigAssetImportOptions;
#define MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH 1u  /* accept deviations >= rest_fail_m (counted as warnings) */
#define MIYURA_RIG_ASSET_IMPORT_FLAGS_KNOWN         0x00000001u
MIYURA_RIG_API MiyuraRigStatus miyura_rig_asset_import_options_default(MiyuraRigAssetImportOptions* out);

/* Version dispatch on "schema" (opt NULL: defaults):
 *  - miyura.asset/2: as miyura_rig_load_asset (host convention + presets; the asset's skeleton replaces the
 *    context's; every extension OFF); the asset info then flags DEPENDS_ON_PRESETS.
 *  - miyura.asset/3, full form: needs the host convention and the host skeleton. Bones are bound by name (UTF-8,
 *    byte-wise; a name the host lacks is matched by the normalised name instead, see MiyuraRigAssetInfo.reserved[2];
 *    421 not found, 422 ambiguous), output rows must follow the host hierarchy (423), the host rest
 *    geometry is compared with the asset's (424 at rest_fail_m), the digests are recomputed (425 names the first
 *    that differs). Then the context is in asset mode: the built model is the asset's, sessions are created from it
 *    (session_create_from_build takes its extension blocks); a session from asset mode refuses update_params
 *    (WRONG_STATE); any modelling call (rules, presets, skeleton, discovery, overrides, build) leaves asset mode.
 *    Exporting the full form again from asset mode gives the same text, byte for byte.
 *  - miyura.asset/3 compact form: needs the host convention. With a host skeleton the recipe's bones are bound by
 *    name, as in the full form (421 / 422; parents must match, 423; rest geometry, 424); without one the recipe's
 *    bones become the
 *    skeleton. Built-in presets and naming rules come from this library (a different digest -> 425 at the preset),
 *    embedded ones from the asset. Newer automatic rule versions than this library's are refused (426). The
 *    recipe is rebuilt and the digests and extension set compared (425; 426 at the rule version when the asset's
 *    rules are older: such an asset loads when it rebuilds to the same model). The context is then an ordinary built
 *    pipeline context (presets, chains, colliders restored; LIBRARY_CHANGED when a loaded library preset of the same
 *    name differed): sessions, hot updates and further edits work; the restored colliders stay until a new skin or
 *    skeleton. miyura.asset/1: UNSUPPORTED_VERSION (inspect_asset reports it). Other or missing schema: UNSUPPORTED_VERSION with the path "/schema".
 * Unknown keys are refused except under editor (other namespaces), user_data and metadata.import_provenance. On
 * failure the context is unchanged; err gives the code, the JSON pointer, chain / node and bone where known. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_asset_ex(MiyuraRigContext* ctx, const char* data, size_t len,
                                                        const MiyuraRigAssetImportOptions* opt, MiyuraRigError* err);

typedef struct MiyuraRigAssetInfo {
    uint32_t struct_size;
    uint32_t mode;                  /* 0 = pipeline, 1 = asset mode */
    uint32_t profile_version;       /* recorded by the last asset loaded (3), 0 when none */
    uint32_t created_abi_major;     /* core ABI the asset records */
    uint32_t created_abi_minor;
    uint32_t chain_count;           /* core chains + sheets of the asset model */
    uint32_t collision_bone_count;  /* bone table entries */
    uint32_t output_bone_count;
    uint32_t extension_count;
    uint32_t rest_warn_count;       /* rest deviations in [warn, fail) (and accepted ones past fail) */
    float    rest_max_dev_m;
    uint32_t flags;                 /* MIYURA_RIG_ASSET_INFO_* */
    uint32_t reserved[4];           /* [0] schema version of the last asset (2 or 3), [1] form (0 compact, 1 full),
                                       [2] v3: asset bones the host has under another spelling (bound by normalised name) */
} MiyuraRigAssetInfo;
#define MIYURA_RIG_ASSET_INFO_BINDING            1u    /* editor.miyura_rig binding read */
#define MIYURA_RIG_ASSET_INFO_SOURCES            2u    /* rule / preset texts present */
#define MIYURA_RIG_ASSET_INFO_EDIT_STATE         4u    /* edit state read: the compact recipe, or the full form's recipe */
#define MIYURA_RIG_ASSET_INFO_DROPPED_FREE_DATA  8u    /* user_data / import_provenance / other editor namespaces
                                                          were read but are not kept for a re-export */
#define MIYURA_RIG_ASSET_INFO_DEPENDS_ON_PRESETS 16u   /* no preset records (v2): the current preset library applies */
#define MIYURA_RIG_ASSET_INFO_LIBRARY_CHANGED    32u   /* a library preset differs from the asset's copy */
#define MIYURA_RIG_ASSET_INFO_MIGRATED           64u   /* metadata.migration_history is not empty */
/* No asset loaded since the skeleton: every field 0 but struct_size. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_asset_info(const MiyuraRigContext* ctx, MiyuraRigAssetInfo* out);

/* Capability report of an asset text without a context, JSON "miyura.inspect/1": schema, form,
 * profile, created / rig ABI, extensions (supported or not), counts, whether load_asset_ex accepts it and why not.
 * Works on miyura.asset/1, /2 and /3; a document that is not JSON still returns OK with "loadable": false. Two-step
 * like export_asset. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_inspect_asset(const char* data, size_t len, char* buf, size_t buf_size,
                                                        size_t* out_len);

/* migration of 0.1.1 documents to profile 3, always user-triggered; the input is never changed. Each writes
 * the migrated text and a report (miyura.migration/1 JSON: per object and field "converted", "approximate",
 * "not_preserved", "merged_into_base" or "not_found", with notes). Two-step: when either buffer is NULL or too small,
 * BUFFER_TOO_SMALL with *out_len and *report_len set and nothing written. When the migration itself fails, the error is
 * returned and the report is still written if report fits (*out_len = 0).
 *   migrate_presets: presets schema_version 1 -> 2. Built-in presets of the same name are the base; v1 per-step values
 *     are converted to SI rates at the 60 Hz step of 0.1.1; the result loads with load_presets.
 *   migrate_rules: naming rules schema_version 1 -> 2.
 *   migrate_asset: miyura.asset/1 -> compact miyura.asset/3 rebuilt on the context's host convention and skeleton (the
 *     context is not changed; WRONG_STATE without them). Needs the editor.miyura_rig binding (else ASSET_NO_BINDING,
 *     every chain reported). X2 links, X5 records and reference bones, X9 and X12 records are carried over; the other
 *     extensions are reported as merged into the base or not preserved. metadata.migration_history gains an entry.
 *     flags must be 0. The original trajectory is not promised. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_asset(const MiyuraRigContext* ctx, const char* data, size_t len, uint32_t flags,
                                                        char* out_asset, size_t asset_cap, size_t* out_len, char* out_report,
                                                        size_t report_cap, size_t* report_len, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_presets(const char* data, size_t len, char* out, size_t cap, size_t* out_len,
                                                          char* report, size_t report_cap, size_t* report_len, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_migrate_rules(const char* data, size_t len, char* out, size_t cap, size_t* out_len,
                                                        char* report, size_t report_cap, size_t* report_len, MiyuraRigError* err);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_count(const MiyuraRigContext* ctx, uint32_t* out_count);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_find_preset(const MiyuraRigContext* ctx, const char* name, int32_t* out_index);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_info(const MiyuraRigContext* ctx, uint32_t index,
                                                          MiyuraRigPresetInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_name(const MiyuraRigContext* ctx, uint32_t index, char* buf,
                                                          size_t cap, size_t* needed);

/* ---------------------------------------------------------------- functions: modelling */
/* Order: set_host_convention -> load_skeleton -> [set_world_up] [set_skin] -> discover_chains -> [overrides] -> build_model.
 * Re-calling an earlier stage invalidates everything after it. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_host_convention(MiyuraRigContext* ctx, const MiyuraRigHostConvention* conv,
                                                              MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_skeleton(MiyuraRigContext* ctx, const MiyuraRigSkeletonDesc* skel,
                                                        MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_world_up(MiyuraRigContext* ctx, const double up_host[3], MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_skin(MiyuraRigContext* ctx, const MiyuraRigSkinDesc* skin, MiyuraRigError* err);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_discover_chains(MiyuraRigContext* ctx, uint32_t flags, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_count(const MiyuraRigContext* ctx, uint32_t* out_count);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_info(const MiyuraRigContext* ctx, uint32_t chain, MiyuraRigChainInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_bones(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out,
                                                          size_t cap, size_t* needed);
/* preset_index = -1 excludes the chain. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_preset(MiyuraRigContext* ctx, uint32_t chain, int32_t preset_index);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_collision_enabled(MiyuraRigContext* ctx, uint32_t chain, uint32_t enabled);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_collider_override(MiyuraRigContext* ctx, const MiyuraRigColliderOverride* ov);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_collider_overrides(MiyuraRigContext* ctx);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_collider_overrides(const MiyuraRigContext* ctx, MiyuraRigColliderOverride* out,
                                                                 uint32_t cap, uint32_t* out_count);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_add_chain_root(MiyuraRigContext* ctx, uint32_t bone);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_remove_chain_root(MiyuraRigContext* ctx, uint32_t bone);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_build_model(MiyuraRigContext* ctx, const MiyuraRigBuildOptions* opts,
                                                      MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_model_counts(const MiyuraRigContext* ctx, MiyuraRigModelCounts* out);

/* ---------------------------------------------------------------- functions: read-only diagnostics (never called on the step path)
 * out == NULL queries the needed count; otherwise up to cap rows are written and *out_count receives the number written
 * (MIYURA_RIG_ERR_BUFFER_TOO_SMALL when cap < needed, *out_count still reports the needed count). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_colliders(const MiyuraRigContext* ctx, MiyuraRigDiagCollider* out,
                                                             uint32_t cap, uint32_t* out_count);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_pushouts(const MiyuraRigContext* ctx, MiyuraRigDiagPushout* out,
                                                            uint32_t cap, uint32_t* out_count);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_diag_collider_adjusts(const MiyuraRigContext* ctx,
                                                                    MiyuraRigDiagColliderAdjust* out, uint32_t cap,
                                                                    uint32_t* out_count);
/* Level-1 virtual subdivision debug mesh of a cloth sheet; positions are converted back to the host frame / host units. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_cloth_debug_mesh(const MiyuraRigSession* sess, uint32_t sheet_index,
                                                                       struct MiyuraSheetDebugParticle* out_p, uint32_t cap_p,
                                                                       uint32_t* n_p, struct MiyuraSheetDebugEdge* out_e,
                                                                       uint32_t cap_e, uint32_t* n_e);

/* ---------------------------------------------------------------- functions: session */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_config_default(MiyuraRigSessionConfig* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_step_options_default(MiyuraRigStepOptions* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create(const MiyuraRigContext* ctx, const MiyuraRigSessionConfig* cfg,
                                                         MiyuraRigSession** out_sess, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_destroy(MiyuraRigSession* sess);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_info(const MiyuraRigSession* sess, MiyuraRigSessionInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_output_bones(const MiyuraRigSession* sess, MiyuraRigOutputBone* out,
                                                                   size_t cap, size_t* needed);

/* Session ground (host world space). g == NULL or flags == 0 disables the ground. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_ground(MiyuraRigSession* sess, const MiyuraRigGround* g,
                                                             MiyuraRigError* err);

/* One online frame. in_matrices: [skeleton_bone_count x 16] in host format (world space, or armature space with arm_world).
 * out_local_quats: [output_bone_count x 4] (host quat order); out_local_pos: optional [output_bone_count x 3].
 * opts == NULL uses defaults (dt = 1/60 s). On failure nothing is written. No heap allocation. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_step_online(MiyuraRigSession* sess, const void* in_matrices,
                                                              const void* arm_world, const MiyuraRigStepOptions* opts,
                                                              float* out_local_quats, float* out_local_pos,
                                                              MiyuraRigError* err);
/* Offline batch: runs exactly the online step n_frames times (bit-identical to calling step_online per frame).
 * opts_all: [n_frames] elements (or NULL). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_bake_offline(MiyuraRigSession* sess, const void* in_matrices_all,
                                                               const void* arm_world_all,
                                                               const MiyuraRigStepOptions* opts_all, uint32_t n_frames,
                                                               float* out_local_quats_all, float* out_local_pos_all,
                                                               MiyuraRigError* err);

/* Core statistics pass-through: out must be a core MiyuraFrameStats (192 B) and out_size must equal sizeof it. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_read_core_stats(const MiyuraRigSession* sess, uint32_t body_kind,
                                                                  int32_t body_index, void* out, uint32_t out_size,
                                                                  MiyuraRigError* err);
/* Core snapshot pass-through, no extra header: MIYURAST v2 for a profile-3 REFERENCE session without extensions,
 * v3 otherwise (core). Where a chain or sheet hangs on a simulated bone, the core's bytes are followed by where
 * those bones were last shown; loading takes a snapshot with or without that part. Loading a v1 or foreign snapshot ->
 * MIYURA_RIG_ERR_UNSUPPORTED_VERSION; a complete snapshot of another identity, topology or config ->
 * MIYURA_RIG_ERR_SNAPSHOT_MISMATCH. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_size(const MiyuraRigSession* sess, size_t* out_bytes);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_save(const MiyuraRigSession* sess, void* buf, size_t cap,
                                                                size_t* out_written);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_snapshot_load(MiyuraRigSession* sess, const void* buf, size_t size);

/* ---------------------------------------------------------------- functions: 2.1 */
/* a session with an explicit core identity. miyura_rig_session_create equals this with profile 3, REFERENCE,
 * no extensions. A core refusal comes back with the core status in err->core_status. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create_ex(const MiyuraRigContext* ctx, const MiyuraRigSessionConfig* cfg,
                                                            const MiyuraRigSessionIdentity* identity,
                                                            MiyuraRigSession** out_sess, MiyuraRigError* err);
/* the core instance's identity and digests, unchanged. out->struct_size must be preset. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_identity(const MiyuraRigSession* sess,
                                                                 struct MiyuraInstanceIdentity* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_digests(const MiyuraRigSession* sess, struct MiyuraDigestSet* out);

/* ---------------------------------------------------------------- functions: 2.1 extension path
 * Every setter below that changes the context invalidates the built model (build_model again). Unknown extension id
 * -> MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION; unknown field -> NOT_FOUND; value out of range -> INVALID_ARGUMENT. */
MIYURA_RIG_API uint32_t miyura_rig_extension_count(void);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_info(uint32_t index, MiyuraRigExtensionInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_mode(MiyuraRigContext* ctx, uint32_t extension_id, uint32_t mode,
                                                             MiyuraRigError* err);
/* requested: the mode set on the context; effective: 1 when the last successful build enabled the extension. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_mode(const MiyuraRigContext* ctx, uint32_t extension_id,
                                                             uint32_t* out_requested, uint32_t* out_effective);
/* Instance-level fields (X2 / X9 iteration counts, X9 repulsion stiffness). values: count floats, integer fields
 * take integral values; count must equal the field's component count (1). Unset fields read as their default. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_param(MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, const float* values,
                                                              uint32_t count, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_param(const MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, float* out,
                                                              uint32_t cap, uint32_t* out_count);
/* Enabled extension ids of the built model / of a session (ascending). out == NULL or cap too small ->
 * BUFFER_TOO_SMALL with *needed set. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model_extensions(const MiyuraRigContext* ctx, uint32_t* out, size_t cap,
                                                               size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_extensions(const MiyuraRigSession* sess, uint32_t* out, size_t cap,
                                                                 size_t* needed);
/* Preset category (MIYURA_RIG_CATEGORY_*), explicit or derived from the solver kind. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_category(const MiyuraRigContext* ctx, uint32_t index,
                                                              uint32_t* out_category);
/* Build result of one discovered chain (requested vs effective preset, core chain, extension records). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_build_info(const MiyuraRigContext* ctx, uint32_t chain,
                                                               MiyuraRigChainBuildInfo* out);
/* Build-time frame interval for frame-based extension fields (X5 thresholds and fade frames). Default 1/30 s,
 * range (0, 1]; changing it invalidates the built model. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_nominal_frame_dt(MiyuraRigContext* ctx, float dt_seconds, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_nominal_frame_dt(const MiyuraRigContext* ctx, float* out_dt_seconds);
/* A profile-3 session whose extension selection and parameter blocks come from the last build. opts NULL: REFERENCE.
 * Without enabled extensions the session is bit-identical to miyura_rig_session_create. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create_from_build(const MiyuraRigContext* ctx,
                                                                    const MiyuraRigSessionConfig* cfg,
                                                                    const MiyuraRigSessionBuildOptions* opts,
                                                                    MiyuraRigSession** out_sess, MiyuraRigError* err);
/* Hot update from the context's current build (after load_presets rebuilt it): copies the new descriptors and
 * parameter blocks into the session's own buffers, re-applies the session config (inertia scales, time policy,
 * warm-up) and calls the core miyura_update_params. Context not built, or a topology / config field or the enabled
 * extension set changed -> WRONG_STATE (re-create the session). A session from miyura_rig_session_create (no
 * extensions selected) ignores the build's extension blocks and stays without extensions. On failure the session is
 * unchanged. No heap allocation. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_update_params(MiyuraRigSession* sess, const MiyuraRigContext* ctx,
                                                                MiyuraRigError* err);
/* Per-chain static collision filter. Kept by the chain's root bone name: it survives discover_chains and is
 * re-attached by name; load_skeleton and set_host_convention clear it. filter NULL = back to automatic. Not the PMX
 * collision group of 0.1.1. Sheets: the collision switch and the layer mask act on the whole sheet. When the chains are
 * merged at build time, a column with collision off turns the sheet off, and the layer mask is the bitwise AND of the
 * columns that set one. Reading a built sheet column returns the sheet's effective values. NODE_EXCLUDE on a chain
 * whose requested preset is a cloth solver -> MIYURA_RIG_ERR_UNSUPPORTED. Unknown flags or reserved0 != 0 ->
 * INVALID_ARGUMENT. Setting a filter invalidates the built model. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_filter_ex(MiyuraRigContext* ctx, uint32_t chain,
                                                              const MiyuraRigChainFilter* filter);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_filter_ex(const MiyuraRigContext* ctx, uint32_t chain,
                                                              MiyuraRigChainFilter* out);
/* Native collision primitives. Kept in the context with an id (> 0) until removed; load_skeleton and
 * set_host_convention drop them. Every change invalidates the built model; the build_model source-mode bits choose
 * between them and the fitted colliders. Needs a loaded skeleton (WRONG_STATE). clear_colliders drops one source
 * (HOST, PMX, VRM or WORLD). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_add_collider(MiyuraRigContext* ctx, const MiyuraRigColliderDesc* desc,
                                                       uint32_t* out_id, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_remove_collider(MiyuraRigContext* ctx, uint32_t id, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_colliders(MiyuraRigContext* ctx, uint32_t source_kind, MiyuraRigError* err);
/* PMX mode. Needs a loaded skeleton; all or nothing. Effects:
 *  - the PMX colliders are replaced: each static body with a bone and a non-zero size becomes a native primitive
 *    (source PMX; sphere / capsule exact, box -> OBB), on layer bit MIYURA_RIG_PMX_LAYER_SHIFT + group, unless
 *    SKIP_STATIC_COLLIDERS;
 *  - discover_chains then links a bone to its parent only when a joint connects dynamic bodies on both (manual
 *    added roots are ignored); a chain whose root body has a joint to a static body is anchored at that body's bone
 *    (lowest body index); its collision mask lets through the groups its root body does not ignore (FILTER_MIXED when
 *    the nodes disagree); node radii come from the bodies (sphere r, capsule r, box smallest half extent; the tail
 *    node uses the last bone's body; zero falls back to the preset) unless NO_RADIUS_OVERRIDE. Several dynamic bodies
 *    on one bone: the lowest index represents it.
 * Chains are invalidated. load_skeleton and set_host_convention leave PMX mode. clear_physics_rig leaves it too and
 * keeps the colliders. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_physics_rig(MiyuraRigContext* ctx, const MiyuraRigPhysicsBody* bodies,
                                                          uint32_t body_count, const MiyuraRigPhysicsJoint* joints,
                                                          uint32_t joint_count, uint32_t flags, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_physics_rig(MiyuraRigContext* ctx);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_physics_rig_info(const MiyuraRigContext* ctx, MiyuraRigPhysicsRigInfo* out);

/* X2 links (MiyuraRigX2Link and the four 0.1.1 functions keep their 0.1.1 layout and signatures).
 * Declarations: set replaces them all (count 0 clears); chains are discovery indices (a > b is swapped), first_depth
 * >= 1 is a node below the root, pair_count >= 1 consecutive same-depth pairs, stiffness in [+0, 1], max_stretch_ratio
 * in [1, 1000]. Kept by the chains' root bone names (they survive rediscovery); stored sorted by (a, b, first_depth).
 * Needs discovered chains; invalidates the built model. A declaration whose chains are not built as core chains (or
 * merged into a sheet), that starts beyond the shorter chain or overlaps an earlier link of the same pair does not
 * apply (build report WARNINGS); one running past the shorter chain is shortened.
 * At build time, with X2 ON, or INHERIT (default ON): the PMX lateral joints (PMX mode) and the automatic rule v1
 * (flared skirt rings that retreated to chains: neighbouring columns, not across a slit or a limb cut, depths with a
 * rest distance of 1 mm or more) add links on chains no declaration touches; a group with joints gets no geometric
 * links. Automatic links take stiffness / max_stretch_ratio from the effective preset's extensions.x2. */
typedef struct MiyuraRigX2Link {
    uint32_t chain_a;
    uint32_t chain_b;
    uint32_t first_depth;
    uint32_t pair_count;
    float    stiffness;
    float    max_stretch_ratio;
} MiyuraRigX2Link;

#define MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP         1u  /* add last -> first for groups of 3 chains or more */
#define MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE 2u  /* count nodes without the tail node */
typedef struct MiyuraRigX2SuggestOptions {
    uint32_t struct_size;
    uint32_t flags;
    float    stiffness;          /* written into every suggestion */
    float    max_stretch_ratio;
} MiyuraRigX2SuggestOptions;

#define MIYURA_RIG_X2_SOURCE_DECLARED 0u
#define MIYURA_RIG_X2_SOURCE_AUTO     1u  /* automatic rule v1 */
#define MIYURA_RIG_X2_SOURCE_JOINT    2u  /* PMX lateral joint */
/* A link in effect after the build (32 B): chains are discovery indices, chain_a on the lower core chain. */
typedef struct MiyuraRigX2EffectiveLink {
    MiyuraRigX2Link link;
    uint32_t source;             /* MIYURA_RIG_X2_SOURCE_* */
    uint32_t reserved0;
} MiyuraRigX2EffectiveLink;

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_x2_links(MiyuraRigContext* ctx, const MiyuraRigX2Link* links, uint32_t count,
                                                        MiyuraRigError* err);
/* Declarations whose chains exist in the current discovery, sorted. Two-step (out NULL: needed only). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_links(const MiyuraRigContext* ctx, MiyuraRigX2Link* out, size_t cap,
                                                        size_t* needed);
/* Sibling chains on the same anchor bone and naming rule, in ring order about their roots in the authority XZ plane
 * (from +X towards +Z, ties by chain index), joined end to end; pair_count runs to the shorter chain. Returns only.
 * opts NULL: no flags, stiffness 1, max_stretch_ratio 1.1. Needs discovered chains. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_x2_links(const MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                                            MiyuraRigX2Link* out, size_t cap, size_t* needed);
/* Built and X2 enabled: rest distances in metres of every link in effect, concatenated in link order. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_rest_distances(const MiyuraRigContext* ctx, float* out, size_t cap,
                                                                 size_t* needed);
/* Built: the links in effect (core order). X2 not enabled: needed = 0. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_effective_links(const MiyuraRigContext* ctx, MiyuraRigX2EffectiveLink* out,
                                                                  size_t cap, size_t* needed);
/* PMX lateral joints -> X2 declarations (replacing them) and the instance iteration_count ([1, 16]). opts: stiffness
 * and max_stretch_ratio of every link (flags ignored); NULL = 1 and 1.1. Needs set_physics_rig (else WRONG_STATE) and
 * discovered chains. No lateral joint: the declarations are cleared. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_physics_rig_auto_x2(MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                                              uint32_t iteration_count, MiyuraRigError* err);

/* Build report: one JSON document, format "miyura.report/1". sections: MIYURA_RIG_REPORT_* bits, 0 = all.
 * Two-step: *out_len gets the length without the terminating NUL; buf must hold out_len + 1 bytes (else
 * BUFFER_TOO_SMALL, nothing written). Needs discovered chains (else WRONG_STATE); before a successful build only
 * PREFLIGHT is written ("built": false). Chains are discovery indices, lengths in metres (authority space).
 * EXTENSIONS keeps these fields through 0.x (only added to): enabled[] {id, version, rule_version, mode};
 * x2_links[] {chain_a, chain_b, first_depth, pair_count, stiffness, max_stretch_ratio, rest[], source};
 * x5_chains[] {chain, policy, thr_t, thr_r, fade_frames, blend_weight, reference_bone, source};
 * x9_chains[] {chain, group_mask, collide_mask, segments, shell, source}, x9_pairs_estimate, x9_degraded[];
 * x12_proxies[] {chain, mode, ext_length, radius, flags, source}. source: "preset" / "rule" (X2: "declared" / "auto" /
 * "joint"). The other sections may change with the format. WARNINGS lists initial interpenetration, bodies with no
 * collider left after the masks, merged sheet filters, declarations whose chain root is gone, X2 declarations that
 * did not apply and X9 degradation; none of these is an error. */
#define MIYURA_RIG_REPORT_PREFLIGHT  (1u << 0)
#define MIYURA_RIG_REPORT_FIT        (1u << 1)
#define MIYURA_RIG_REPORT_SOURCES    (1u << 2)
#define MIYURA_RIG_REPORT_SELECTION  (1u << 3)
#define MIYURA_RIG_REPORT_WARNINGS   (1u << 4)
#define MIYURA_RIG_REPORT_EXTENSIONS (1u << 5)
#define MIYURA_RIG_REPORT_ALL        0x0000003Fu
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_build_report(const MiyuraRigContext* ctx, uint32_t sections, char* buf,
                                                           size_t cap, size_t* out_len);

/* X5 reference bones (same signatures as 0.1.1). One skeleton bone per discovered chain (-1 = none), count = the chain
 * count; bones NULL with count 0 clears them. Kept by the chain's root bone name like the chain filters; changing
 * them invalidates the built model. At build time a chain uses its own bone, else (when its preset's x5.blend_weight
 * is above 0) the suggested one; the bone joins the root slot table and its slot becomes the X5 reference. The core
 * requires blend_weight > 0 exactly when a reference is set (a refusal points at the preset's blend_weight).
 * get: per discovered chain, -1 where none is set. Two-step (needed = chain count). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_reference_bones(MiyuraRigContext* ctx, const int32_t* bones,
                                                                    uint32_t count, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                    size_t cap, size_t* needed);
/* Suggested reference bones from the body classification (no names): anchored in the head zone -> the head; in an arm
 * zone -> the torso core bone the arm hangs from; on the pelvis or a leg -> the pelvis; elsewhere on the torso -> the
 * nearest core bone at or above the anchor. A skeleton not recognized as humanoid gives -1 everywhere. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                        size_t cap, size_t* needed);

/* Immediate warm-up (core miyura_warmup): steps simulation from the given pose (same in_matrices / arm_world as
 * step_online) without output or frame advance. steps <= MIYURA_MAX_WARMUP_STEPS (else LIMIT_EXCEEDED); no heap
 * allocation; on failure the session is unchanged. */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_warmup(MiyuraRigSession* sess, const void* in_matrices,
                                                        const void* arm_world, uint32_t steps, MiyuraRigError* err);

/* Extension statistics of the last successful step / warm-up (core miyura_read_extension_stats; layouts as the core
 * records). object: a discovered chain, -1 = the instance. X2 has instance values only; X5 and X12 per chain (-1 sums);
 * X9 both. Extension not enabled in the session: UNSUPPORTED_EXTENSION; a chain merged into a sheet or not built:
 * NOT_FOUND; size != 16: INVALID_STRUCT_SIZE. */
typedef struct MiyuraRigX2Stats {
    uint32_t active_links;
    uint32_t pulled_pairs;
    float    max_correction_m;
    uint32_t flags;           /* bit 0: a counter saturated */
} MiyuraRigX2Stats;
typedef struct MiyuraRigX5Stats {
    uint32_t fired_policy;
    uint32_t fade_remaining;
    uint32_t jump_count;      /* since the session was created */
    uint32_t flags;
} MiyuraRigX5Stats;
typedef struct MiyuraRigX9Stats {
    uint32_t candidate_pairs;
    uint32_t hit_pairs;
    float    max_push_m;
    uint32_t flags;
} MiyuraRigX9Stats;
typedef struct MiyuraRigX12Stats {
    uint32_t static_hits;
    uint32_t ground_hits;
    float    max_lift_m;
    uint32_t flags;
} MiyuraRigX12Stats;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_read_extension_stats(const MiyuraRigSession* sess, uint32_t id,
                                                                       int32_t object, void* out, uint32_t size);

/* diagnostics: core node positions of a discovered chain after the last step, in the host frame of the step input
 * (host units), out_xyz[3 * node]. The last node is the tail node. NOT_FOUND when the chain was not built as a core chain
 * (skipped, or a column of a sheet). cap counts nodes; *out_count receives the node count (out_xyz == NULL: size query;
 * BUFFER_TOO_SMALL when cap < node count). */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_chain_nodes(const MiyuraRigSession* sess, uint32_t chain_index,
                                                                  float* out_xyz, uint32_t cap, uint32_t* out_count);

#ifdef __cplusplus
} /* extern "C" */
#endif

/* ======================================================================
 * Static layout assertions (Windows x64)
 * ==================================================================== */
#if defined(__cplusplus)
#  define MIYURA_RIG_STATIC_ASSERT(c, m) static_assert((c), m)
#  define MIYURA_RIG_ALIGNOF(t) alignof(t)
#else
#  define MIYURA_RIG_STATIC_ASSERT(c, m) _Static_assert((c), m)
#  define MIYURA_RIG_ALIGNOF(t) _Alignof(t)
#endif

#define MIYURA_RIG_CHECK_SIZE(t, s, a) \
    MIYURA_RIG_STATIC_ASSERT(sizeof(t) == (s), #t " size"); \
    MIYURA_RIG_STATIC_ASSERT(MIYURA_RIG_ALIGNOF(t) == (a), #t " align")
#define MIYURA_RIG_CHECK_OFF(t, f, o) \
    MIYURA_RIG_STATIC_ASSERT(offsetof(t, f) == (o), #t "." #f " offset")

MIYURA_RIG_CHECK_SIZE(MiyuraRigChainInfo, 64, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainInfo, anchor_bone, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainInfo, sheet_index, 44);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainInfo, reserved0, 52);

MIYURA_RIG_CHECK_SIZE(MiyuraRigPresetInfo, 64, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigPresetInfo, stiffness_rate, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigPresetInfo, sheet_damping_rate, 60);

MIYURA_RIG_CHECK_SIZE(MiyuraRigBuildOptions, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigModelCounts, 64, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigModelCounts, diag_adjust_count, 48);
MIYURA_RIG_CHECK_SIZE(MiyuraRigOutputBone, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSessionConfig, 48, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionConfig, fixed_dt_seconds, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionConfig, max_dt_clamp, 28);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionConfig, root_linear_inertia_scale, 36);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionConfig, root_angular_inertia_scale, 40);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionConfig, initial_warmup_steps, 20);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSessionInfo, 64, 4);

MIYURA_RIG_CHECK_SIZE(MiyuraRigDiagCollider, 64, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, struct_size, 0);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, collider_index, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, bone_a, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, bone_b, 12);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, zone_layer_mask, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, source_kind, 20);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, point_a, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, point_b, 36);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, fit_radius, 48);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, effective_radius, 52);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, inflation_margin, 56);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagCollider, flags, 60);

MIYURA_RIG_CHECK_SIZE(MiyuraRigDiagPushout, 48, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, struct_size, 0);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, body_kind, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, body_index, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, node_index, 12);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, bone_index, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, flags, 20);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, pushout_delta, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, raw_penetration_m, 36);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, cap_limit_m, 40);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagPushout, primary_collider_index, 44);

MIYURA_RIG_CHECK_SIZE(MiyuraRigDiagColliderAdjust, 48, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, struct_size, 0);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, body_kind, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, body_index, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, collider_index, 12);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, zone_layer_mask, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, body_layer_mask, 20);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, filter_status, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, min_node_index, 28);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, fit_radius, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, tightened_radius, 36);
MIYURA_RIG_CHECK_OFF(MiyuraRigDiagColliderAdjust, node_exclude_mask, 40);
MIYURA_RIG_CHECK_SIZE(MiyuraRigColliderOverride, 32, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderOverride, zone_layer_mask, 12);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderOverride, radius, 20);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderOverride, reserved0, 28);
MIYURA_RIG_CHECK_SIZE(MiyuraRigExtensionInfo, 48, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigExtensionInfo, key, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigExtensionInfo, rule_version, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigExtensionInfo, reserved1, 44);
MIYURA_RIG_CHECK_SIZE(MiyuraRigChainBuildInfo, 64, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainBuildInfo, effective_solver, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainBuildInfo, extension_mask, 44);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainBuildInfo, sheet_index, 60);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSessionBuildOptions, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigChainFilter, 24, 8);
MIYURA_RIG_CHECK_SIZE(MiyuraRigColliderDesc, 240, 8);
MIYURA_RIG_CHECK_SIZE(MiyuraRigPhysicsBody, 304, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigPhysicsBody, size, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigPhysicsBody, world_matrix, 48);
MIYURA_RIG_CHECK_OFF(MiyuraRigPhysicsBody, ref_bone_world, 176);
MIYURA_RIG_CHECK_SIZE(MiyuraRigPhysicsJoint, 8, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigPhysicsRigInfo, 40, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX2Link, 24, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX2SuggestOptions, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX2EffectiveLink, 32, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX2Stats, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigAssetExportOptions, 8, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigAssetImportOptions, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigAssetInfo, 64, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX5Stats, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX9Stats, 16, 4);
MIYURA_RIG_CHECK_SIZE(MiyuraRigX12Stats, 16, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderDesc, local, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderDesc, p0, 152);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderDesc, radii, 200);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderDesc, surface_friction, 224);
MIYURA_RIG_CHECK_OFF(MiyuraRigColliderDesc, one_sided_margin, 236);
MIYURA_RIG_CHECK_OFF(MiyuraRigChainFilter, node_exclude_mask, 16);

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFu
MIYURA_RIG_CHECK_SIZE(MiyuraRigVersionInfo, 32, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigVersionInfo, core_abi_minor, 20);
MIYURA_RIG_CHECK_OFF(MiyuraRigVersionInfo, build_id, 24);
MIYURA_RIG_CHECK_SIZE(MiyuraRigError, 256, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigError, core_status, 28);
MIYURA_RIG_CHECK_OFF(MiyuraRigError, frame_index, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigError, message, 40);
MIYURA_RIG_CHECK_OFF(MiyuraRigError, path, 200);
MIYURA_RIG_CHECK_SIZE(MiyuraRigHostConvention, 136, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigHostConvention, axis_map, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigHostConvention, unit_scale, 104);
MIYURA_RIG_CHECK_OFF(MiyuraRigHostConvention, reference_origin, 112);
MIYURA_RIG_CHECK_SIZE(MiyuraRigBoneEntry, 24, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigBoneEntry, name_len, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigBoneEntry, parent, 16);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSkeletonDesc, 40, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSkeletonDesc, bones, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSkeletonDesc, tail_positions, 32);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSkinDesc, 40, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSkinDesc, positions, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSkinDesc, weights, 32);
MIYURA_RIG_CHECK_SIZE(MiyuraRigStepOptions, 88, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, sim_time_seconds, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, frame_index, 24);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, warmup_steps_override, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, wind_velocity_mps, 40);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, wind_seed, 76);
MIYURA_RIG_CHECK_OFF(MiyuraRigStepOptions, reserved1, 84);
MIYURA_RIG_CHECK_SIZE(MiyuraRigGround, 80, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigGround, point, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigGround, normal, 32);
MIYURA_RIG_CHECK_OFF(MiyuraRigGround, margin, 56);
MIYURA_RIG_CHECK_OFF(MiyuraRigGround, restitution, 64);
MIYURA_RIG_CHECK_OFF(MiyuraRigGround, stiffness_scale, 76);
MIYURA_RIG_CHECK_SIZE(MiyuraRigSessionIdentity, 32, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionIdentity, profile_version, 4);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionIdentity, run_mode, 8);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionIdentity, extension_count, 12);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionIdentity, extensions, 16);
MIYURA_RIG_CHECK_OFF(MiyuraRigSessionIdentity, reserved0, 24);
#endif

#undef MIYURA_RIG_CHECK_SIZE
#undef MIYURA_RIG_CHECK_OFF
#undef MIYURA_RIG_STATIC_ASSERT
#undef MIYURA_RIG_ALIGNOF

#endif /* MIYURA_RIG_MIYURA_RIG_H */
