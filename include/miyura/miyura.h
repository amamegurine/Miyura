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

/* ======================================================================
 * Core ABI version and snapshot constants
 * 2.1 is append-only over 2.0: every 2.0 symbol keeps its name, signature and meaning.
 * ==================================================================== */
#define MIYURA_ABI_MAJOR          2u
#define MIYURA_ABI_MINOR          1u
#define MIYURA_VERSION_PATCH      3u
#define MIYURA_SNAPSHOT_MAGIC_U64 0x545341525559494DULL /* "MIYURAST" little-endian */
/* MIYURAST v2: written by v2-compatible instances only; its header minor field is always 0. */
#define MIYURA_SNAPSHOT_VERSION   2u
#define MIYURA_SNAPSHOT_VERSION_V3 3u

#define MIYURA_FEATURE_CHAIN_SOLVER    (1u << 0)
#define MIYURA_FEATURE_SWEPT_CCD       (1u << 1)
#define MIYURA_FEATURE_UNIFIED_GROUND  (1u << 2)
#define MIYURA_FEATURE_SHEET_SOLVER    (1u << 3)
/* 2.1. Check abi_minor >= 1 and read miyura_query_capabilities before resolving any 2.1 symbol. */
#define MIYURA_FEATURE_PROFILE_SELECTION (1u << 4) /* miyura_create_ex */
#define MIYURA_FEATURE_SNAPSHOT_V3     (1u << 5)
#define MIYURA_FEATURE_FP_ENV_GUARD    (1u << 6)
#define MIYURA_FEATURE_STATE_COMPARE   (1u << 7)
/* (0.x, not frozen): extension parameter blocks (MiyuraCreateInfo.ext_params) */
#define MIYURA_FEATURE_EXTENSION_PARAMS (1u << 8)
#define MIYURA_FEATURE_FRAME_EXT       (1u << 9)  /* MiyuraFrameInput.ext */
#define MIYURA_FEATURE_UPDATE_PARAMS   (1u << 10) /* miyura_update_params */
#define MIYURA_FEATURE_INSTANCE_LAYOUT (1u << 11) /* miyura_query_instance_layout */
#define MIYURA_FEATURE_EXTENSION_STATS (1u << 12) /* miyura_read_extension_stats */

/* ======================================================================
 * Status codes
 * ==================================================================== */
typedef int32_t MiyuraStatus;

#define MIYURA_OK                       ((MiyuraStatus)0)
#define MIYURA_ERR_INVALID_ARG          ((MiyuraStatus)1)
#define MIYURA_ERR_STRUCT_SIZE          ((MiyuraStatus)2)
#define MIYURA_ERR_UNSUPPORTED_VERSION  ((MiyuraStatus)3)
#define MIYURA_ERR_VALIDATION_FAILED    ((MiyuraStatus)4)
#define MIYURA_ERR_OUT_OF_MEMORY        ((MiyuraStatus)5)
#define MIYURA_ERR_BUFFER_TOO_SMALL     ((MiyuraStatus)6)
#define MIYURA_ERR_CORRUPT_SNAPSHOT     ((MiyuraStatus)7)
#define MIYURA_ERR_NON_FINITE_INPUT     ((MiyuraStatus)8)
/* 2.1, append-only; 16 and above reserved. On a v2-compatible instance the 2.0 functions can return
 * only 11 and 12 besides the nine 2.0 values; on other profile-3 instances also 14; on a frozen-backend
 * handle they return 13. */
#define MIYURA_ERR_UNSUPPORTED_PROFILE        ((MiyuraStatus)9)
#define MIYURA_ERR_UNSUPPORTED_EXTENSION      ((MiyuraStatus)10)
#define MIYURA_ERR_INCOMPATIBLE_FP_ENV        ((MiyuraStatus)11)
#define MIYURA_ERR_NON_FINITE_COMPUTATION     ((MiyuraStatus)12)
#define MIYURA_ERR_WRONG_PROFILE_FAMILY       ((MiyuraStatus)13)
#define MIYURA_ERR_SNAPSHOT_MISMATCH          ((MiyuraStatus)14)
#define MIYURA_ERR_LEGACY_BACKEND_REJECTED    ((MiyuraStatus)15)

/* ======================================================================
 * Capacity limits
 * ==================================================================== */
#define MIYURA_MAX_CHAINS             256u
#define MIYURA_MIN_NODES_PER_CHAIN    2u
#define MIYURA_MAX_NODES_PER_CHAIN    64u
#define MIYURA_MAX_SHEETS             64u
#define MIYURA_MAX_COLLIDERS          1024u
#define MIYURA_MAX_SUBSTEPS           64u
#define MIYURA_MAX_WARMUP_STEPS       10000u

/* ======================================================================
 * Enumerations and bitflags
 * ==================================================================== */

/* MiyuraTimeConfig.policy */
#define MIYURA_TIME_POLICY_FIXED_60            0u
#define MIYURA_TIME_POLICY_SUBSTEP_FIXED       1u
#define MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED 2u

/* MiyuraTimeConfig.flags */
#define MIYURA_TIME_FLAG_CATCHUP_CLAMP         (1u << 0)
#define MIYURA_TIME_FLAGS_KNOWN                0x00000001u

/* MiyuraGroundPlane.flags */
#define MIYURA_GROUND_FLAG_ENABLED             (1u << 0)
#define MIYURA_GROUND_FLAG_TANGENT_FRICTION    (1u << 1)
#define MIYURA_GROUND_FLAGS_KNOWN              0x00000003u

/* MiyuraColliderDesc.kind */
#define MIYURA_COLLIDER_SPHERE                 0u
#define MIYURA_COLLIDER_CAPSULE                1u
#define MIYURA_COLLIDER_TAPERED_CAPSULE        2u
#define MIYURA_COLLIDER_ELLIPSOID              3u
#define MIYURA_COLLIDER_OBB                    4u
#define MIYURA_COLLIDER_HALF_SPACE_PLANE       5u

/* MiyuraColliderDesc.flags */
#define MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM     (1u << 0)
#define MIYURA_COLL_FLAG_SWEPT_CCD             (1u << 1)
#define MIYURA_COLL_FLAG_NEAR_BARRIER          (1u << 2)
#define MIYURA_COLL_FLAG_ONE_SIDED_GUARD       (1u << 3)
/* A capsule of a leg (thigh, shin, foot): it belongs inside the tube of a skirt. When a kick has taken the leg out over the top
 * of a closed ring with MIYURA_SHEET_FLAG_MOVING_BODY, the leg lets go of the cloth until it is back in the tube; without the
 * mark it goes on pushing the cloth to the wrong side. */
#define MIYURA_COLL_FLAG_LEG                   (1u << 4)
#define MIYURA_COLL_FLAGS_KNOWN                0x0000001Fu

/* MiyuraColliderOverride.flags */
#define MIYURA_COLL_OVR_TIGHTEN_RADIUS         (1u << 0)
#define MIYURA_COLL_OVR_EXCLUDE_NODES          (1u << 1)
#define MIYURA_COLL_OVR_DISABLE_COLLIDER       (1u << 2)
#define MIYURA_COLL_OVR_MIN_NODE_GATE          (1u << 3)
/* Sheets only: the override is for one real column (MiyuraColliderOverride.column) and stands there in place of the sheet's
 * own override of that collider, so that one buried node does not switch a whole ring off. The column overrides of a sheet
 * are listed by ascending collider, then column. A subdivided particle between two real columns or rows is excluded when
 * either neighbour is, and takes the smaller radius scale. */
#define MIYURA_COLL_OVR_COLUMN                 (1u << 4)
#define MIYURA_COLL_OVR_FLAGS_KNOWN            0x0000001Fu

/* MiyuraChainNodeDesc.flags */
#define MIYURA_NODE_FLAG_PINNED                (1u << 0)
#define MIYURA_NODE_FLAG_ALLOW_PIN_BLEND       (1u << 1)
#define MIYURA_NODE_FLAG_HAS_LOCAL_CONE        (1u << 2)
#define MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED   (1u << 3)
/* The node keeps guard_radius instead of radius, plus the thickness of the sheet, from the sheets that guard its chain: a strip
 * drawn close to a skirt stays at the distance it is drawn at, and its radius still keeps it off the body and the ground. */
#define MIYURA_NODE_FLAG_GUARD_RADIUS          (1u << 4)
#define MIYURA_NODE_FLAGS_KNOWN                0x0000001Fu

/* MiyuraChainDesc.solver_profile */
#define MIYURA_CHAIN_PROFILE_DIRECT_SPRING     0u
#define MIYURA_CHAIN_PROFILE_AERO_STRIP        1u
#define MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM 2u

/* MiyuraChainDesc.flags */
#define MIYURA_CHAIN_FLAG_GRAVITY              (1u << 0)
#define MIYURA_CHAIN_FLAG_WIND                 (1u << 1)
#define MIYURA_CHAIN_FLAG_GROUND               (1u << 2)
#define MIYURA_CHAIN_FLAG_ANGLE_LIMIT          (1u << 3)
#define MIYURA_CHAIN_FLAG_ROOT_EXIT            (1u << 4)
#define MIYURA_CHAIN_FLAG_SIDE_HISTORY         (1u << 5)
#define MIYURA_CHAIN_FLAG_AERO_DRAG            (1u << 6)
#define MIYURA_CHAIN_FLAG_SPEED_CAP            (1u << 7)
#define MIYURA_CHAIN_FLAG_WETNESS              (1u << 8)
#define MIYURA_CHAIN_FLAG_SHEET_GUARD          (1u << 9)
/* Internal damping acts on the velocity relative to the root frame's rigid motion (after the root inertia scaling),
 * so a chain carried by the body is not dragged back while its swing relative to the body still decays at
 * damping_rate. Unset: absolute damping exp(-damping_rate h) on the world velocity. Additive within ABI 2.0. */
#define MIYURA_CHAIN_FLAG_RELATIVE_DAMPING     (1u << 10)
/* Steadier chains. The advance no longer moves a node towards its child (the tip-to-root length limit at the end of
 * stage B is skipped), and the angle limit no longer pushes a contacting node back into its collider. The root-to-tip
 * limit and the exact segment length of stage E still apply. Unset: both as before. Not meant for chains without
 * stiffness. Does not affect v2 snapshot compatibility. */
#define MIYURA_CHAIN_FLAG_NO_CHILD_PULL        (1u << 11)
/* Contact friction and the removal of the approach velocity act on the velocity relative to the touched surface (the
 * collider's rigid motion, rotation included, or the sheet triangle of a guard contact) instead of the world velocity, so
 * a chain lying on a moving body is not left behind. Off: the velocity relative to the world, as before. */
#define MIYURA_CHAIN_FLAG_RELATIVE_CONTACT     (1u << 12)
/* The restoring rate of a node, stiffness_rate * stiffness_mul, acts at most at 1 / h, where one substep of length h
 * brings the node all the way back; a faster rate overshoots and never settles (the sheet rest shape has the same cap). */
#define MIYURA_CHAIN_FLAG_STIFFNESS_CAP        (1u << 13)
/* angle_limit_softness is a cushion in front of the cone limit and no longer a push back: a node inside the last `softness`
 * share of its cone slows down the further out it goes, moves back freely, and never passes the cone. Off: every substep
 * pulls a node that is more than (1 - softness) of the cone away towards that angle. */
#define MIYURA_CHAIN_FLAG_CONE_CUSHION         (1u << 14)
/* The sheet guard acts only on nodes in front of the sheet (either face of an open one). Off: a node beside the side of an
 * open sheet, or below the hem of any sheet, is pulled onto the rim when it is within 5 cm of the sheet's box. */
#define MIYURA_CHAIN_FLAG_GUARD_FACING         (1u << 15)
/* The chain moves with the body it hangs on. Air drag (AERO_STRIP and INERTIAL_PENDULUM with MIYURA_CHAIN_FLAG_AERO_DRAG)
 * acts on the velocity against the air: the node's velocity with the motion the root inertia scaling already gave it, less
 * the share air_follow of the body's own motion. So a running body meets the same head wind whatever its inertia scales,
 * and air_follow says how much of the air comes along.
 * The strand is also solved as a whole: each substep is one implicit step of all its nodes, so a bend pushes back on the
 * node above, weight is carried up the strand and a swing passes through. Gravity acts as it is (gravity_scale,
 * gravity_mul), for every solver_profile and without the chord projection of DIRECT_SPRING; MIYURA_CHAIN_FLAG_AERO_DRAG
 * acts on DIRECT_SPRING chains too. After a contact the strand is solved again with the pushed nodes held, and lifting a
 * node out of a collider gives it no speed. The guard of an open sheet tells a node's side from where both were when the
 * substep began, so a sheet cannot sweep past it. angle_limit_softness no longer pulls back (the cone stays a hard limit;
 * MIYURA_CHAIN_FLAG_CONE_CUSHION as before).
 * MIYURA_CHAIN_FLAG_STIFFNESS_CAP and MIYURA_CHAIN_FLAG_NO_CHILD_PULL have no effect, and damping is relative to the root
 * frame with or without MIYURA_CHAIN_FLAG_RELATIVE_DAMPING. A pinned node inside the strand is rigid to its parent; pin
 * blend targets act after the solve, so the nodes above feel such a pull only from the next substep on.
 * For a preset: stiffness_rate is the rate of a segment stiffness_length long (a strand with longer segments is softer
 * than before, one with shorter segments stiffer), the node mass does not enter the motion except through forces, and
 * damping_rate damps bending while air_damping damps the swing.
 * Off: all as before, and air_follow, stiffness_length and air_damping must be 0.
 * The switch only serves the migration: before 1.0 this becomes the one behaviour and the flag goes. */
#define MIYURA_CHAIN_FLAG_MOVING_BODY          (1u << 16)
#define MIYURA_CHAIN_FLAGS_KNOWN               0x0001FFFFu

/* MiyuraSheetDesc.topology_kind */
#define MIYURA_SHEET_TOPO_CLOSED_RING          0u
#define MIYURA_SHEET_TOPO_OPEN_GRID            1u

/* MiyuraSheetDesc.binding_mode */
#define MIYURA_SHEET_BIND_BONE_LATTICE         0u
#define MIYURA_SHEET_BIND_SURFACE_MESH         1u

/* MiyuraSheetDesc.flags */
#define MIYURA_SHEET_FLAG_GRAVITY              (1u << 0)
#define MIYURA_SHEET_FLAG_WIND                 (1u << 1)
#define MIYURA_SHEET_FLAG_GROUND               (1u << 2)
#define MIYURA_SHEET_FLAG_AERO                 (1u << 3)
#define MIYURA_SHEET_FLAG_EDGE_ANTI_CURL       (1u << 4)
#define MIYURA_SHEET_FLAG_SWEPT_CCD            (1u << 5)
#define MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT    (1u << 6)
#define MIYURA_SHEET_FLAG_AUTO_WARP_SUBDIV     (1u << 7)
/* Rest-shape restoring (added within ABI 2.0, off when unset): every particle below the top row is pulled towards
 * its row-above neighbour plus the rest offset rotated by the sheet root, with omega^2 = 1 / (bend_compliance *
 * area_density * 1 m^2) and critical damping of the relative velocity; never towards the surface it touched. */
#define MIYURA_SHEET_FLAG_REST_SHAPE           (1u << 8)
/* The sheet form of MIYURA_CHAIN_FLAG_RELATIVE_CONTACT. */
#define MIYURA_SHEET_FLAG_RELATIVE_CONTACT     (1u << 9)
/* The sheet moves with the body it hangs on. The rest shape is solved for the end of the substep, row by row from the top
 * (each row follows where the row above it ends up), so it is stable for any fabric and any step, does not push a sheet
 * ahead of a moving body, and no longer looks at the contacts of the substep before. Damping acts on the velocity against
 * the attachment (each column's own slot), not against the world, so a moving body does not drag the sheet behind it.
 * Air drag (MIYURA_SHEET_FLAG_AERO) sees the sheet's whole motion, anchored corners included, less the share air_follow of
 * the body's.
 * Cloth that only pulls: weft, shear and bend edges resist stretch and give way to compression. What keeps the shape is
 * MIYURA_SHEET_FLAG_REST_SHAPE alone: without it a flared ring falls together, and MIYURA_SHEET_FLAG_EDGE_ANTI_CURL (stiffer
 * skip-one edges) hardly acts. A warp edge (one down a column) whose node flagged MIYURA_SHEET_NODE_FLAG_PINNED lies inside a
 * capsule is not collided as an edge; its free node still is.
 * Weft edges (one across, between neighbouring columns) collide with spheres and capsules as warp edges do, from row 1 on;
 * nothing collides inside a quad of the grid.
 * After the iterations and their collisions each warp edge is cut back to 1.02 of its rest length, from row 0 down, so
 * warp_compliance no longer stretches a sheet beyond 2 %. The cut adds no speed; the speed that would lengthen an edge at that
 * limit further is taken out by pulls along the column that both its ends feel, so what hangs keeps its weight. What the cut
 * moved is collided once more and cut again, so it has the last word: where a column is too short to go around a limb a node ends inside it. Not cut:
 * an edge down to a flagged node or to a node with a pin target of any weight, which then takes all the stretch. Ground contact
 * may lengthen an edge again.
 * Off: all as before, and air_follow must be 0.
 * The switch only serves the migration: before 1.0 this becomes the one behaviour and the flag goes. */
#define MIYURA_SHEET_FLAG_MOVING_BODY          (1u << 10)
#define MIYURA_SHEET_FLAGS_KNOWN               0x000007FFu

/* MiyuraSheetDesc.node_flags entries */
#define MIYURA_SHEET_NODE_FLAG_PINNED          (1u << 0)
#define MIYURA_SHEET_NODE_FLAGS_KNOWN          0x00000001u

/* MiyuraSheetDesc limits */
#define MIYURA_SHEET_MAX_XPBD_ITERATIONS       16u

/* MiyuraSheetDebugParticle.flags */
#define MIYURA_SHEET_DBG_PARTICLE_IS_VIRTUAL       (1u << 0)
#define MIYURA_SHEET_DBG_PARTICLE_IS_PINNED        (1u << 1)
#define MIYURA_SHEET_DBG_PARTICLE_COLLIDER_CONTACT (1u << 2)
#define MIYURA_SHEET_DBG_PARTICLE_GROUND_CONTACT   (1u << 3)

/* MiyuraSheetDebugEdge.edge_kind */
#define MIYURA_SHEET_DBG_EDGE_WARP             0u
#define MIYURA_SHEET_DBG_EDGE_WEFT             1u
#define MIYURA_SHEET_DBG_EDGE_SHEAR            2u
#define MIYURA_SHEET_DBG_EDGE_BEND             3u

/* MiyuraSheetDebugEdge.flags */
#define MIYURA_SHEET_DBG_EDGE_FLAG_BOUNDARY    (1u << 0)

/* MiyuraWindFieldDesc.flags */
#define MIYURA_WIND_FLAG_ENABLED               (1u << 0)
#define MIYURA_WIND_FLAG_GUST                  (1u << 1)
#define MIYURA_WIND_FLAG_SPATIAL_PHASE         (1u << 2)
#define MIYURA_WIND_FLAGS_KNOWN                0x00000007u

/* Body kinds */
#define MIYURA_BODY_KIND_CHAIN                 0u
#define MIYURA_BODY_KIND_SHEET                 1u
#define MIYURA_BODY_KIND_ALL                   0xFFFFFFFFu

/* MiyuraFrameInput.flags */
#define MIYURA_FRAME_FLAG_RESET_STATE             (1u << 0)
#define MIYURA_FRAME_FLAG_RESET_TO_POSE           (1u << 1)
#define MIYURA_FRAME_FLAG_PAUSE                   (1u << 2)
#define MIYURA_FRAME_FLAG_SKIP_SOLVE              (1u << 3)
#define MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA (1u << 4)
#define MIYURA_FRAME_FLAG_DIAG_RESIDUALS          (1u << 5)
#define MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE     (1u << 6)
#define MIYURA_FRAME_FLAGS_KNOWN                  0x0000007Fu

/* MiyuraFrameStats.saturation_mask bits */
#define MIYURA_SAT_DT_CLAMPED                  (1u << 0)
#define MIYURA_SAT_MAX_SUBSTEPS                (1u << 1)
#define MIYURA_SAT_SPEED_CAP                   (1u << 2)
#define MIYURA_SAT_ANGLE_LIMIT                 (1u << 3)
#define MIYURA_SAT_GROUND_HIT                  (1u << 4)
#define MIYURA_SAT_COLLIDER_HIT                (1u << 5)
#define MIYURA_SAT_CONFLICT                    (1u << 6)

/* MiyuraFrameStats.hit_counts indices */
#define MIYURA_HIT_COLLIDER_POINT              0u
#define MIYURA_HIT_COLLIDER_SWEPT              1u
#define MIYURA_HIT_BARRIER                     2u
#define MIYURA_HIT_GROUND                      3u
#define MIYURA_HIT_ANGLE_LIMIT                 4u
#define MIYURA_HIT_SPEED_CAP                   5u
#define MIYURA_HIT_ROOT_EXIT                   6u
#define MIYURA_HIT_SHEET_GUARD                 7u

/* ======================================================================
 * Opaque handles and forward declarations
 * ==================================================================== */
typedef struct MiyuraInstance            MiyuraInstance;
typedef struct MiyuraSheetDesc           MiyuraSheetDesc;
typedef struct MiyuraSheetColumnAttach   MiyuraSheetColumnAttach;
typedef struct MiyuraSheetDebugParticle  MiyuraSheetDebugParticle;
typedef struct MiyuraSheetDebugEdge      MiyuraSheetDebugEdge;

/* ======================================================================
 * Core ABI 2.0 structures (Windows x64 exact layouts, zero implicit holes)
 * ==================================================================== */

/* 1. MiyuraVersionInfo (32 B, align 8) */
typedef struct MiyuraVersionInfo {
    uint32_t    struct_size;
    uint32_t    abi_major;
    uint32_t    abi_minor;
    uint32_t    patch;
    uint32_t    feature_flags;
    uint32_t    reserved0;
    const char* build_id;
} MiyuraVersionInfo;

/* 2. MiyuraTimeConfig (32 B, align 4) */
typedef struct MiyuraTimeConfig {
    uint32_t struct_size;
    uint32_t policy;
    uint32_t max_substeps;
    uint32_t flags;
    float    fixed_dt_seconds;
    float    max_dt_clamp;
    float    time_scale;
    uint32_t reserved0;
} MiyuraTimeConfig;

/* 3. MiyuraGroundPlane (48 B, align 4) */
typedef struct MiyuraGroundPlane {
    uint32_t struct_size;
    uint32_t flags;
    float    normal[3];
    float    offset;
    float    margin;
    float    restitution;
    float    static_friction;
    float    dynamic_friction;
    float    stiffness_scale;
    uint32_t reserved0;
} MiyuraGroundPlane;

/* 4. MiyuraColliderDesc (96 B, align 4) */
typedef struct MiyuraColliderDesc {
    uint32_t struct_size;
    uint32_t kind;
    uint32_t flags;
    uint32_t layer_mask;
    int32_t  transform_slot;
    uint32_t reserved0;
    float    p0[3];
    float    p1[3];
    float    radii[3];
    float    barrier_width;
    float    barrier_stiffness;
    float    surface_friction;
    float    one_sided_margin;
    float    outward_hint[3];
    uint32_t reserved1[2];
} MiyuraColliderDesc;

/* 5. MiyuraColliderOverride (32 B, align 8) */
typedef struct MiyuraColliderOverride {
    uint32_t struct_size;
    uint32_t collider_index;
    uint32_t flags;
    float    radius_scale;
    uint64_t node_exclude_mask;  /* chain nodes, or sheet rows */
    uint32_t min_node_index;
    uint32_t column;             /* with MIYURA_COLL_OVR_COLUMN, else 0 */
} MiyuraColliderOverride;

/* 6. MiyuraChainNodeDesc (68 B, align 4) */
typedef struct MiyuraChainNodeDesc {
    uint32_t struct_size;
    uint32_t flags;
    float    rest_local_pos[3];
    float    bone_length;
    float    mass;
    float    radius;
    float    stiffness_mul;
    float    damping_mul;
    float    gravity_mul;
    float    cone_limit_pos_x;
    float    cone_limit_neg_x;
    float    cone_limit_pos_z;
    float    cone_limit_neg_z;
    float    max_angular_speed;
    float    guard_radius;       /* with MIYURA_NODE_FLAG_GUARD_RADIUS, else 0 */
} MiyuraChainNodeDesc;

/* 7. MiyuraChainDesc (144 B, align 8) */
typedef struct MiyuraChainDesc {
    uint32_t                      struct_size;
    uint32_t                      solver_profile;
    uint32_t                      flags;
    uint32_t                      node_count;
    int32_t                       root_transform_slot;
    int32_t                       ref_frame_slot;
    uint32_t                      collision_layer_mask;
    uint32_t                      sheet_guard_mask;
    float                         stiffness_rate;
    float                         damping_rate;
    float                         gravity_scale;
    float                         root_linear_inertia_scale;
    float                         root_angular_inertia_scale;
    float                         wetness;
    float                         aero_drag;
    float                         aero_lift;
    float                         wind_response;
    float                         max_speed_mps;
    float                         root_exit_margin;
    float                         angle_limit_softness;
    float                         pin_blend_weight;
    uint32_t                      collider_override_count;
    const MiyuraChainNodeDesc*    nodes;
    const MiyuraColliderOverride* collider_overrides;
    uint64_t                      node_exclude_global_mask;
    float                         side_history_normal[3];
    float                         side_history_threshold;
    float                         ref_frame_inertia_blend;
    float                         air_follow;  /* MIYURA_CHAIN_FLAG_MOVING_BODY: see MiyuraSheetDesc.air_follow */
    /* MIYURA_CHAIN_FLAG_MOVING_BODY only, both 0 without it. stiffness_length (m): the segment length for which
     * stiffness_rate is the angular rate; > 0 when stiffness_rate > 0. The strand is one material: bending stiffness over
     * mass per length = stiffness_rate^2 * stiffness_length^4, whatever the spacing of its nodes. air_damping (1/s, >= 0):
     * decay of the motion relative to the root frame that air takes out of a swing; damping_rate then acts on bending only. */
    float                         stiffness_length;
    float                         air_damping;
} MiyuraChainDesc;

/* 8. MiyuraWindFieldDesc (64 B, align 4) */
typedef struct MiyuraWindFieldDesc {
    uint32_t struct_size;
    uint32_t flags;
    float    base_velocity_mps[3];
    float    gust_amplitude_mps;
    float    gust_freq_hz;
    float    spatial_wave_number;
    float    turbulence_amplitude_mps;
    float    turbulence_freq_hz;
    float    phase_offset_rad;
    uint32_t seed;
    uint32_t reserved0[4];
} MiyuraWindFieldDesc;

/* 9. MiyuraModelDesc (96 B, align 8) */
typedef struct MiyuraModelDesc {
    uint32_t                  struct_size;
    uint32_t                  abi_major;
    uint32_t                  abi_minor;
    uint32_t                  flags;
    uint32_t                  chain_count;
    uint32_t                  sheet_count;
    uint32_t                  collider_count;
    uint32_t                  root_transform_slot_count;
    uint32_t                  collider_transform_slot_count;
    uint32_t                  warmup_steps_default;
    float                     gravity_mps2[3];
    uint32_t                  reserved0;
    const MiyuraChainDesc*    chains;
    const MiyuraSheetDesc*    sheets;
    const MiyuraColliderDesc* colliders;
    const MiyuraTimeConfig*   time_config;
    const MiyuraGroundPlane*  ground_plane;
} MiyuraModelDesc;

/* 10. MiyuraPinTarget (32 B, align 4) */
typedef struct MiyuraPinTarget {
    uint32_t struct_size;
    uint32_t body_kind;
    uint32_t body_index;
    uint32_t node_index;
    float    target_pos[3];
    float    weight;
} MiyuraPinTarget;

/* MiyuraExtensionFrameBlock (24 B, align 8), this frame's block for one selected extension that takes frame
 * blocks. data points to a flat block (32-bit little-endian members, no pointers) whose first uint32_t equals
 * data_bytes (4 .. 16 MiB, a multiple of 4). Read during the call only; visible to the hooks of a regular step frame
 * only (never in warmup steps), and never kept past the call. */
typedef struct MiyuraExtensionFrameBlock {
    uint32_t    struct_size;
    uint32_t    id;
    uint32_t    data_bytes;
    uint32_t    reserved0;
    const void* data;
} MiyuraExtensionFrameBlock;

/* MiyuraFrameExtInput (16 B, align 8), blocks in strictly ascending id order, each id one of the instance's
 * selection. A bad container or block fails the call before anything changes: STRUCT_SIZE (a struct_size, or a
 * block's first word / size), INVALID_ARG (a missing array or data pointer), VALIDATION_FAILED (anything else), or
 * the status of the extension's own content check. */
typedef struct MiyuraFrameExtInput {
    uint32_t                         struct_size;
    uint32_t                         block_count;
    const MiyuraExtensionFrameBlock* blocks;
} MiyuraFrameExtInput;

/* 11. MiyuraFrameInput (112 B, align 8) */
typedef struct MiyuraFrameInput {
    uint32_t                   struct_size;
    uint32_t                   flags;
    float                      dt_seconds;
    float                      override_linear_inertia_scale;
    double                     sim_time_seconds;
    uint32_t                   root_transform_count;
    uint32_t                   collider_transform_count;
    uint32_t                   pin_target_count;
    uint32_t                   warmup_steps_override;
    const float*               root_transforms_4x4;
    const float*               collider_transforms_4x4;
    const MiyuraPinTarget*     pin_targets;
    const MiyuraWindFieldDesc* wind;
    const MiyuraGroundPlane*   ground_override;
    const float*               chain_pin_weights_override;
    const float*               sheet_pin_weights_override;
    uint64_t                   frame_index;
    const MiyuraFrameExtInput* ext;  /* (was reserved0[2]): per-frame extension blocks, NULL for none */
} MiyuraFrameInput;

/* 12. MiyuraFrameOutput (64 B, align 8) */
typedef struct MiyuraFrameOutput {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t chain_node_capacity;
    uint32_t sheet_bone_capacity;
    uint32_t sheet_surface_vertex_capacity;
    uint32_t reserved0;
    float*   out_chain_transforms_4x4;
    float*   out_sheet_bone_transforms_4x4;
    float*   out_sheet_surface_positions_xyz;
    float*   out_sheet_surface_normals_xyz;
    uint64_t reserved1;
} MiyuraFrameOutput;

/* 13. MiyuraFrameStats (192 B, align 8) */
typedef struct MiyuraFrameStats {
    uint32_t struct_size;
    int32_t  body_index;
    uint32_t body_kind;
    uint32_t substeps_executed;
    uint64_t total_steps_completed;
    uint32_t saturation_mask;
    uint32_t hit_counts[8];
    uint32_t residual_mask;
    float    max_residual[8];
    uint32_t viol_count[8];
    float    dt_input_seconds;
    float    dt_clamped_seconds;
    float    dt_dropped_seconds;
    float    dt_dropped_total_seconds;
    uint32_t active_chain_nodes;
    uint32_t active_sheet_particles;
    uint32_t active_colliders;
    uint32_t conflict_count;
    uint64_t reserved0[4];
} MiyuraFrameStats;

/* 14a. MiyuraSheetColumnAttach (80 B, align 4): kinematic attach of one real column (Core S3).
 * transform_slot: root transform slot the column follows, or -1 for the sheet's root_transform_slot.
 * root_in_slot_rest: the sheet root's rest frame expressed in that slot's rest frame (row-major, rigid,
 * translation in m[3], m[7], m[11]): inverse(slot_rest) * root_rest.
 * Default: the column follows the slot's translation only, M_root * rest_local_pos + (slot origin - where the sheet
 * root carries it), and keeps the sheet root's orientation (rest-shape directions too).
 * MIYURA_SHEET_ATTACH_FLAG_ROTATION: the column follows the slot fully, slot_world * root_in_slot_rest * rest_local_pos.
 * Virtual columns blend their two real neighbours. */
#define MIYURA_SHEET_ATTACH_FLAG_ROTATION      (1u << 0)
#define MIYURA_SHEET_ATTACH_FLAGS_KNOWN        0x00000001u
struct MiyuraSheetColumnAttach {
    uint32_t struct_size;
    int32_t  transform_slot;
    uint32_t flags;
    uint32_t reserved0;
    float    root_in_slot_rest[16];
};

/* 14. MiyuraSheetDesc (168 B, align 8)
 * Row-major indexing for rest_positions_xyz (C * R * 3), node_flags (C * R),
 * pin_weights (C * R), and out_sheet_bone_transforms_4x4 (C * R * 16):
 * index = row * col_count + col.
 * column_attach: optional (NULL = every column follows root_transform_slot, the 2.0 behaviour), col_count entries.
 * It occupies the former reserved0[2] (zero = NULL), so the layout before air_follow is unchanged.
 * air_follow (MIYURA_SHEET_FLAG_MOVING_BODY), in [0, 1]: the share of the air around the body that moves with it. 0 = still
 * air, the body runs into it (a flag in the open); 1 = all of it comes along, no head wind from the body's own motion.
 * Ambient wind acts on top in either case. struct_size covers air_follow and reserved0 (0), appended at the end. */
struct MiyuraSheetDesc {
    uint32_t                      struct_size;
    uint32_t                      topology_kind;
    uint32_t                      binding_mode;
    uint32_t                      subdiv_level;
    uint32_t                      flags;
    uint32_t                      col_count;
    uint32_t                      row_count;
    uint32_t                      xpbd_iterations;
    int32_t                       root_transform_slot;
    int32_t                       ref_frame_slot;
    uint32_t                      collision_layer_mask;
    uint32_t                      collider_override_count;
    float                         area_density;
    float                         warp_compliance;
    float                         weft_compliance;
    float                         shear_compliance;
    float                         bend_compliance;
    float                         edge_bend_boost;
    float                         damping_rate;
    float                         aero_drag;
    float                         aero_lift;
    float                         gravity_scale;
    float                         root_linear_inertia_scale;
    float                         root_angular_inertia_scale;
    float                         thickness;
    float                         surface_friction;
    float                         wind_response;
    float                         pin_blend_weight;
    float                         max_speed_mps;
    float                         ref_frame_inertia_blend;
    const float*                  rest_positions_xyz;
    const uint32_t*               node_flags;
    const MiyuraColliderOverride* collider_overrides;
    const float*                  pin_weights;
    const MiyuraSheetColumnAttach* column_attach;
    float                         air_follow;
    uint32_t                      reserved0;
};

/* 15. MiyuraSheetDebugParticle (32 B, align 4) */
struct MiyuraSheetDebugParticle {
    uint32_t struct_size;
    uint32_t flags;
    uint16_t grid_col;
    uint16_t grid_row;
    float    pos[3];
    float    inv_mass;
    uint32_t reserved0;
};

/* 16. MiyuraSheetDebugEdge (16 B, align 4) */
struct MiyuraSheetDebugEdge {
    uint32_t struct_size;
    uint32_t particle_a;
    uint32_t particle_b;
    uint16_t edge_kind;
    uint16_t flags;
};

/* ======================================================================
 * Core ABI 2.1 additions. Every 2.1 structure carries struct_size, which the caller fills in
 * before the call for input and output structures alike; only the exact size is accepted, otherwise
 * MIYURA_ERR_STRUCT_SIZE right after the pointer's NULL check. Exception: MiyuraErrorInfo.
 * ==================================================================== */

/* Behaviour profiles and run modes. Profiles 1 and 2 are the frozen 0.1.1 backends (handles of
 * the frozen-backend family, driven through miyura/miyura_v1.h); profile 3 is the native 2.x solver.
 * FAST runs the same strict numeric path as REFERENCE in this version: outputs are bit-identical, only the
 * identity differs (config digest, snapshot format v3, cross-mode snapshots refused). */
#define MIYURA_PROFILE_VERSION_1             1u
#define MIYURA_PROFILE_VERSION_2             2u
#define MIYURA_PROFILE_VERSION_3             3u
#define MIYURA_RUN_MODE_REFERENCE            0u
#define MIYURA_RUN_MODE_FAST                 1u

/* MiyuraCapabilities.flags */
#define MIYURA_CAPS_FLAG_PUBLIC_BUILD        (1u << 0)
/* MiyuraExtensionInfo.flags */
#define MIYURA_EXT_INFO_TEST_FIXTURE         (1u << 0) /* test builds only */
#define MIYURA_EXT_INFO_BARRIER              (1u << 1) /* hooks a cross-chain barrier: selects the phase order */
#define MIYURA_EXT_INFO_FRAME_BLOCKS         (1u << 2) /* accepts per-frame blocks */
#define MIYURA_EXT_INFO_HOT_PARAMS           (1u << 3) /* parameter block has hot (P-class) fields */
#define MIYURA_EXT_INFO_PARAMS_REQUIRED      (1u << 4) /* no default parameter block */
/* MiyuraProfileInfo.run_mode_mask */
#define MIYURA_RUN_MODE_MASK_REFERENCE       (1u << 0)
#define MIYURA_RUN_MODE_MASK_FAST            (1u << 1)
/* MiyuraProfileInfo.backend_kind */
#define MIYURA_BACKEND_NATIVE                0u
#define MIYURA_BACKEND_FROZEN                1u
/* MiyuraExtensionInfo.state_class (also the v3 extension entry class) */
#define MIYURA_EXT_STATE_NONE                0u /* N */
#define MIYURA_EXT_STATE_SCRATCH             1u /* S: in-frame scratch, clean at call boundaries */
#define MIYURA_EXT_STATE_HISTORY             2u /* H: cross-frame history */

/* MiyuraInstanceIdentity.snapshot_format */
#define MIYURA_SNAPSHOT_FORMAT_V1            1u /* frozen backend, ABI 1.x */
#define MIYURA_SNAPSHOT_FORMAT_V2            2u
#define MIYURA_SNAPSHOT_FORMAT_V3            3u
/* MiyuraInstanceIdentity.flags */
#define MIYURA_IDENTITY_FLAG_V2_COMPATIBLE   (1u << 0)
#define MIYURA_IDENTITY_FLAG_FROZEN_BACKEND  (1u << 1)

/* MiyuraDigestSet.flags */
#define MIYURA_DIGEST_FLAG_MODEL_V2_VALID    (1u << 0)

/* MiyuraErrorInfo.stage */
#define MIYURA_STAGE_ARGUMENT                0u
#define MIYURA_STAGE_STRUCT_SIZE             1u
#define MIYURA_STAGE_VERSION                 2u
#define MIYURA_STAGE_IDENTITY                3u
#define MIYURA_STAGE_EXTENSION               4u
#define MIYURA_STAGE_FP_ENV                  5u
#define MIYURA_STAGE_MODEL                   6u
#define MIYURA_STAGE_TIME                    7u
#define MIYURA_STAGE_GROUND                  8u
#define MIYURA_STAGE_COLLIDER                9u
#define MIYURA_STAGE_CHAIN                   10u
#define MIYURA_STAGE_CHAIN_NODE              11u
#define MIYURA_STAGE_OVERRIDE                12u
#define MIYURA_STAGE_SHEET                   13u
#define MIYURA_STAGE_FRAME_INPUT             14u
#define MIYURA_STAGE_SNAPSHOT                15u
#define MIYURA_STAGE_COMPUTE                 16u
#define MIYURA_STAGE_LEGACY_BACKEND          17u
#define MIYURA_ERROR_NO_FIELD                0xFFFFFFFFu

/* MiyuraStateCompare.reason */
#define MIYURA_COMPARE_SAME                  0u
#define MIYURA_COMPARE_IDENTITY              1u
#define MIYURA_COMPARE_TOPOLOGY              2u
#define MIYURA_COMPARE_CONFIG                3u
#define MIYURA_COMPARE_BASE_STATE            4u
#define MIYURA_COMPARE_EXTENSION_STATE       5u

/* MiyuraSnapshotLoadReport.flags */
#define MIYURA_LOAD_REPORT_PARAMS_DIFFER     (1u << 0)

/* Extension id ranges: 1..0x0FFF regular, 0x1000..0x7FFF core-reserved, 0x8000..0x7FFFFFFF banned,
 * 0x80000000..0xFFFFFFFE private (not in public builds); 0 and 0xFFFFFFFF invalid. */

/* MiyuraExtensionSelect (8 B, align 4) */
typedef struct MiyuraExtensionSelect {
    uint32_t id;
    uint32_t version;
} MiyuraExtensionSelect;

/* MiyuraExtensionParams (24 B, align 8): the parameter block of one selected extension. params points to a flat
 * block (32-bit little-endian members, no pointers) whose first uint32_t equals params_bytes (4 .. 16 MiB). */
typedef struct MiyuraExtensionParams {
    uint32_t    struct_size;
    uint32_t    id;
    uint32_t    params_bytes;
    uint32_t    reserved0;
    const void* params;
} MiyuraExtensionParams;

/* MiyuraExtensionParamSet (16 B, align 8): items in strictly ascending id order, each id one of the selection.
 * Selected extensions without an item use their default block (an extension without a default must be given one). */
typedef struct MiyuraExtensionParamSet {
    uint32_t                     struct_size;
    uint32_t                     count;
    const MiyuraExtensionParams* items;
} MiyuraExtensionParamSet;

/* MiyuraCreateInfo (64 B, align 8).
 * Profile 3: model required; legacy_config NULL and legacy_config_size 0; ext_params optional (NULL: every selected
 * extension uses its default parameter block).
 * Profiles 1 and 2: legacy_config points to the frozen ABI 1.3 instance configuration (MiyuraV1InstanceConfig in
 * miyura/miyura_v1.h) and legacy_config_size equals its size; model NULL, no extensions, ext_params NULL. */
typedef struct MiyuraCreateInfo {
    uint32_t                     struct_size;
    uint32_t                     profile_version;
    uint32_t                     run_mode;
    uint32_t                     extension_count;
    const MiyuraExtensionSelect* extensions;
    const MiyuraModelDesc*       model;
    const void*                  legacy_config;
    uint64_t                     legacy_config_size;
    uint32_t                     flags;
    uint32_t                     reserved0;
    const MiyuraExtensionParamSet* ext_params;
} MiyuraCreateInfo;

/* MiyuraErrorInfo (48 B, align 8). Optional detail of a failed 2.1 call: written only when the call fails
 * and err->struct_size == 48 (any other size: the call runs normally and err is left untouched). */
typedef struct MiyuraErrorInfo {
    uint32_t struct_size;
    int32_t  status;
    uint32_t stage;
    uint32_t field_offset;  /* byte offset of the offending field inside its structure, or MIYURA_ERROR_NO_FIELD */
    int32_t  object_index;  /* chain, sheet, collider or extension index, or -1 */
    int32_t  sub_index;     /* node, override or column-attach index, or -1 */
    int32_t  legacy_status; /* 1.x status, valid with MIYURA_ERR_LEGACY_BACKEND_REJECTED */
    uint32_t flags;
    uint64_t reserved0[2];
} MiyuraErrorInfo;

/* MiyuraProfileInfo (16 B, align 4) */
typedef struct MiyuraProfileInfo {
    uint32_t profile_version;
    uint32_t run_mode_mask;
    uint32_t backend_kind;
    uint32_t flags;
} MiyuraProfileInfo;

/* MiyuraExtensionInfo (24 B, align 4) */
typedef struct MiyuraExtensionInfo {
    uint32_t id;
    uint32_t version;
    uint32_t profile_mask; /* bit p: applies to profile p */
    uint32_t state_class;
    uint32_t flags;
    uint32_t reserved0;
} MiyuraExtensionInfo;

/* MiyuraCapabilities (48 B, align 8). The arrays are library-owned, read-only and valid until the
 * library is unloaded; NULL when the matching count is 0. */
typedef struct MiyuraCapabilities {
    uint32_t                   struct_size;
    uint32_t                   abi_major;
    uint32_t                   abi_minor;
    uint32_t                   flags;
    uint32_t                   profile_count;
    uint32_t                   extension_count;
    const MiyuraProfileInfo*   profiles;
    const MiyuraExtensionInfo* extensions;
    uint64_t                   reserved0;
} MiyuraCapabilities;

/* MiyuraInstanceIdentity (32 B, align 4) */
typedef struct MiyuraInstanceIdentity {
    uint32_t struct_size;
    uint32_t profile_version;
    uint32_t run_mode;
    uint32_t snapshot_format;
    uint32_t state_layout_version;
    uint32_t extension_count; /* 2.x extension selections only; 0 for frozen-backend handles */
    uint32_t flags;
    uint32_t reserved0;
} MiyuraInstanceIdentity;

/* MiyuraDigestSet (144 B, align 4), SHA-256 digests of the built model. */
typedef struct MiyuraDigestSet {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t reserved0[2];
    uint8_t  model_v2[32];
    uint8_t  topology[32];
    uint8_t  config[32];
    uint8_t  params[32];
} MiyuraDigestSet;

/* MiyuraStateCompare (32 B, align 8) */
typedef struct MiyuraStateCompare {
    uint32_t struct_size;
    uint32_t equal;
    uint32_t reason;
    uint32_t region;
    uint32_t element_index;
    uint32_t reserved0;
    uint64_t byte_offset;
} MiyuraStateCompare;

/* MiyuraSnapshotLoadReport (16 B, align 4) */
typedef struct MiyuraSnapshotLoadReport {
    uint32_t struct_size;
    uint32_t format;
    uint32_t flags;
    uint32_t reserved0;
} MiyuraSnapshotLoadReport;

/* ======================================================================
 * Core ABI 2.0 exported C11 functions
 * ==================================================================== */

MIYURA_API MiyuraStatus miyura_query_version(MiyuraVersionInfo* out);

MIYURA_API MiyuraStatus miyura_create(const MiyuraModelDesc* desc,
                                      MiyuraInstance** out_inst);

MIYURA_API MiyuraStatus miyura_destroy(MiyuraInstance* inst);

MIYURA_API MiyuraStatus miyura_reset(MiyuraInstance* inst,
                                     const MiyuraFrameInput* pose_input,
                                     uint32_t warmup_steps);

MIYURA_API MiyuraStatus miyura_warmup(MiyuraInstance* inst,
                                      const MiyuraFrameInput* pose_input,
                                      uint32_t steps);

MIYURA_API MiyuraStatus miyura_step(MiyuraInstance* inst,
                                    const MiyuraFrameInput* input,
                                    MiyuraFrameOutput* output);

MIYURA_API MiyuraStatus miyura_read_stats(const MiyuraInstance* inst,
                                          uint32_t body_kind,
                                          int32_t body_index,
                                          MiyuraFrameStats* out);

MIYURA_API MiyuraStatus miyura_snapshot_size(const MiyuraInstance* inst,
                                             size_t* out_bytes);

MIYURA_API MiyuraStatus miyura_snapshot_save(const MiyuraInstance* inst,
                                             void* buf,
                                             size_t cap,
                                             size_t* out_written);

MIYURA_API MiyuraStatus miyura_snapshot_load(MiyuraInstance* inst,
                                             const void* buf,
                                             size_t size);

MIYURA_API MiyuraStatus miyura_read_sheet_debug_mesh(
    const MiyuraInstance* inst,
    uint32_t sheet_index,
    MiyuraSheetDebugParticle* out_particles, uint32_t particle_cap, uint32_t* out_particle_count,
    MiyuraSheetDebugEdge* out_edges, uint32_t edge_cap, uint32_t* out_edge_count);

/* ======================================================================
 * Core ABI 2.1 exported C11 functions
 * ==================================================================== */

/* creates an instance of the requested profile and run mode. Check order: NULL arguments (*out_inst is set
 * to NULL first whenever out_inst is non-NULL) -> struct_size -> flags / reserved -> profile -> run mode ->
 * per-profile fields, extension selection, model size and version -> FP environment ->
 * model validation in the 2.0 order (profile 3) or frozen identity match and backend creation (profiles 1, 2).
 * Profile 3 with REFERENCE and no extensions is exactly miyura_create. err may be NULL. */
MIYURA_API MiyuraStatus miyura_create_ex(const MiyuraCreateInfo* info,
                                         MiyuraInstance** out_inst,
                                         MiyuraErrorInfo* err);

/* no side effects, callable concurrently from any thread. */
MIYURA_API MiyuraStatus miyura_query_capabilities(MiyuraCapabilities* out);

/* identity of any handle (both families). */
MIYURA_API MiyuraStatus miyura_query_identity(const MiyuraInstance* inst, MiyuraInstanceIdentity* out);

/* the 2.x extension selection in creation order (0 entries for frozen-backend handles).
 * Unlike the other calls, a failure with MIYURA_ERR_BUFFER_TOO_SMALL (cap below the selection count) still
 * writes *out_count, and nothing else. out may be NULL when cap is 0. */
MIYURA_API MiyuraStatus miyura_query_extensions(const MiyuraInstance* inst,
                                                MiyuraExtensionSelect* out,
                                                uint32_t cap,
                                                uint32_t* out_count);

/* the four digests of a profile-3 instance (model_v2, topology, config, params). A frozen-backend
 * handle gets MIYURA_ERR_WRONG_PROFILE_FAMILY: its digests are read through the v1 family. */
MIYURA_API MiyuraStatus miyura_query_digests(const MiyuraInstance* inst, MiyuraDigestSet* out);

/* miyura_snapshot_load with a report and error detail. Same decisions as miyura_snapshot_load (for a
 * v2-compatible instance, the v3 checks otherwise), with two checks after the NULL check: a frozen-backend handle gives
 * MIYURA_ERR_WRONG_PROFILE_FAMILY, then a non-NULL report whose struct_size is not 16 gives MIYURA_ERR_STRUCT_SIZE.
 * On success a non-NULL report gets format (2 or 3) and flags (MIYURA_LOAD_REPORT_PARAMS_DIFFER). On failure err
 * (may be NULL) gets stage 0 (NULL pointer), 3 (handle family), 1 (report size) or 15 (snapshot) and field_offset,
 * the snapshot offset of the field that failed or of the extension entry. Not subject to the FP-environment check. */
MIYURA_API MiyuraStatus miyura_snapshot_load_ex(MiyuraInstance* inst, const void* buf, size_t size,
                                                MiyuraSnapshotLoadReport* report, MiyuraErrorInfo* err);

/* bitwise comparison of two profile-3 instances, in this order: identity (profile, run mode, extension
 * selection), topology digest, config digest, base state (fields in address order, padding skipped), then the
 * H-class state of each extension in selection order. Hot parameters are not compared. a == b is allowed. Not subject
 * to the FP-environment check. Either handle from the frozen backend: MIYURA_ERR_WRONG_PROFILE_FAMILY. */
MIYURA_API MiyuraStatus miyura_compare_state(const MiyuraInstance* a, const MiyuraInstance* b,
                                             MiyuraStateCompare* out);

/* hot update (profile 3 only). Order: NULL inst or desc (INVALID_ARG), frozen handle
 * (WRONG_PROFILE_FAMILY), desc size and version, the structure of params (as in create_ex), the FP environment, the
 * full create checks of desc, the content of each listed parameter block. Then every T and C item of desc and
 * of the listed blocks must equal the instance's, else VALIDATION_FAILED (stage 6..13 for the model, 4 for an
 * extension). On success all P-class values are replaced at once and the derived quantities recomputed as at
 * creation; state, stats, H-class extension state and identity are kept; the change applies from the next reset /
 * warmup / step; model_v2 and params digests refresh (later v2 snapshot headers carry the new model_v2). params NULL,
 * or an extension it does not list, keeps that extension's current block. On failure nothing changes. No heap
 * allocation. err may be NULL; only the status and the rough stage are guaranteed. */
MIYURA_API MiyuraStatus miyura_update_params(MiyuraInstance* inst, const MiyuraModelDesc* desc,
                                             const MiyuraExtensionParamSet* params, MiyuraErrorInfo* err);

/* MiyuraInstanceLayout (88 B, align 8), what an instance holds and needs. The counts are the output
 * capacities a step needs (chain matrices, sheet bone matrices, surface vertices). */
#define MIYURA_LAYOUT_FLAG_PHASE_ORDER (1u << 0) /* a selected extension hooks a barrier point */
typedef struct MiyuraInstanceLayout {
    uint32_t struct_size;
    uint32_t flags;
    uint32_t chain_count;
    uint32_t chain_node_total;
    uint32_t sheet_count;
    uint32_t sheet_bone_total;
    uint32_t sheet_particle_total;
    uint32_t sheet_surface_vertex_total;
    uint32_t root_slot_count;
    uint32_t collider_slot_count;
    uint32_t collider_count;
    uint32_t extension_count;
    uint64_t base_state_bytes;
    uint64_t extension_area_bytes;   /* v3 snapshot extension area; 0 for a v2-compatible instance */
    uint64_t snapshot_bytes;         /* = miyura_snapshot_size */
    uint64_t rollback_reserved_bytes; /* >= base_state_bytes + H-class extension state, fixed for the instance */
    uint64_t reserved0;
} MiyuraInstanceLayout;

/* NULL inst or out: INVALID_ARG; frozen handle: WRONG_PROFILE_FAMILY; out->struct_size != 88: STRUCT_SIZE (out not
 * written on failure). A pure query: no FP-environment check. */
MIYURA_API MiyuraStatus miyura_query_instance_layout(const MiyuraInstance* inst, MiyuraInstanceLayout* out);

/* Extension statistics (0.x, not frozen). Counts of the last successful reset / warmup / step: cleared when a call
 * begins (session totals excepted), summed over its substeps and iterations, never from warmup substeps; a failed call
 * leaves the previous call's values. Reading them never changes the simulation. flags bit 0: a counter saturated (it
 * stays at 0xFFFFFFFF). Records are 16 bytes; float maxima are in metres. */
#define MIYURA_EXT_STATS_SATURATED  (1u << 0)
typedef struct MiyuraX2Stats {   /* instance only */
    uint32_t active_links;       /* node pairs with stiffness > 0 and a free end */
    uint32_t pulled_pairs;       /* pair projections that moved nodes */
    float    max_correction_m;   /* largest single projection */
    uint32_t flags;
} MiyuraX2Stats;
typedef struct MiyuraX5Stats {   /* per chain; the instance (-1) gives the maxima of the first two, the sum of jumps */
    uint32_t fired_policy;       /* policy that fired this call, 0 = none */
    uint32_t fade_remaining;     /* after this call */
    uint32_t jump_count;         /* since creation (a session total) */
    uint32_t flags;
} MiyuraX5Stats;
typedef struct MiyuraX9Stats {   /* instance and per chain */
    uint32_t candidate_pairs;    /* chain pairs whose masks pair (per chain: its partners) */
    uint32_t hit_pairs;          /* node, segment and chord contacts that acted */
    float    max_push_m;         /* largest separation push */
    uint32_t flags;
} MiyuraX9Stats;
typedef struct MiyuraX12Stats {  /* per chain; the instance (-1) gives sums and the maximum */
    uint32_t static_hits;
    uint32_t ground_hits;
    float    max_lift_m;         /* largest move of the last node */
    uint32_t flags;
} MiyuraX12Stats;
/* object: chain index, -1 = the instance. NULL inst or out, object < -1 or past the chains, or a chain of an
 * extension with instance statistics only (X2): INVALID_ARG; size != 16: STRUCT_SIZE; extension not selected:
 * UNSUPPORTED_EXTENSION; frozen handle: WRONG_PROFILE_FAMILY. */
MIYURA_API MiyuraStatus miyura_read_extension_stats(const MiyuraInstance* inst, uint32_t extension_id, int32_t object,
                                                    void* out, uint32_t size);

/* the digests create_ex would give, without creating an instance: the create_ex checks in the same order
 * (including the FP-environment check); profile 1 or 2 in info gives MIYURA_ERR_WRONG_PROFILE_FAMILY. err may be
 * NULL. */
MIYURA_API MiyuraStatus miyura_compute_digests(const MiyuraCreateInfo* info,
                                               MiyuraDigestSet* out,
                                               MiyuraErrorInfo* err);

#ifdef __cplusplus
} /* extern "C" */
#endif

/* ======================================================================
 * C11 / C++17 static layout assertions (Windows x64)
 * ==================================================================== */
#if defined(__cplusplus)
#  define MIYURA_STATIC_ASSERT(c, m) static_assert((c), m)
#  define MIYURA_ALIGNOF(t) alignof(t)
#else
#  define MIYURA_STATIC_ASSERT(c, m) _Static_assert((c), m)
#  define MIYURA_ALIGNOF(t) _Alignof(t)
#endif

MIYURA_STATIC_ASSERT(sizeof(float) == 4, "sizeof(float) must be 4");
MIYURA_STATIC_ASSERT(sizeof(double) == 8, "sizeof(double) must be 8");

#define MIYURA_CHECK_SIZE(t, s, a) \
    MIYURA_STATIC_ASSERT(sizeof(t) == (s), #t " size"); \
    MIYURA_STATIC_ASSERT(MIYURA_ALIGNOF(t) == (a), #t " align")
#define MIYURA_CHECK_OFF(t, f, o) \
    MIYURA_STATIC_ASSERT(offsetof(t, f) == (o), #t "." #f " offset")

MIYURA_CHECK_SIZE(MiyuraTimeConfig, 32, 4);
MIYURA_CHECK_OFF(MiyuraTimeConfig, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraTimeConfig, fixed_dt_seconds, 16);
MIYURA_CHECK_OFF(MiyuraTimeConfig, max_dt_clamp, 20);
MIYURA_CHECK_OFF(MiyuraTimeConfig, time_scale, 24);
MIYURA_CHECK_OFF(MiyuraTimeConfig, reserved0, 28);

MIYURA_CHECK_SIZE(MiyuraGroundPlane, 48, 4);
MIYURA_CHECK_OFF(MiyuraGroundPlane, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraGroundPlane, normal, 8);
MIYURA_CHECK_OFF(MiyuraGroundPlane, offset, 20);
MIYURA_CHECK_OFF(MiyuraGroundPlane, restitution, 28);
MIYURA_CHECK_OFF(MiyuraGroundPlane, stiffness_scale, 40);
MIYURA_CHECK_OFF(MiyuraGroundPlane, reserved0, 44);

MIYURA_CHECK_SIZE(MiyuraColliderDesc, 96, 4);
MIYURA_CHECK_OFF(MiyuraColliderDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraColliderDesc, transform_slot, 16);
MIYURA_CHECK_OFF(MiyuraColliderDesc, p0, 24);
MIYURA_CHECK_OFF(MiyuraColliderDesc, p1, 36);
MIYURA_CHECK_OFF(MiyuraColliderDesc, radii, 48);
MIYURA_CHECK_OFF(MiyuraColliderDesc, barrier_width, 60);
MIYURA_CHECK_OFF(MiyuraColliderDesc, outward_hint, 76);
MIYURA_CHECK_OFF(MiyuraColliderDesc, reserved1, 88);

MIYURA_CHECK_SIZE(MiyuraColliderOverride, 32, 8);
MIYURA_CHECK_OFF(MiyuraColliderOverride, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraColliderOverride, node_exclude_mask, 16);
MIYURA_CHECK_OFF(MiyuraColliderOverride, min_node_index, 24);
MIYURA_CHECK_OFF(MiyuraColliderOverride, column, 28);

MIYURA_CHECK_SIZE(MiyuraChainNodeDesc, 68, 4);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, rest_local_pos, 8);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, bone_length, 20);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, mass, 24);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, cone_limit_pos_x, 44);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, max_angular_speed, 60);
MIYURA_CHECK_OFF(MiyuraChainNodeDesc, guard_radius, 64);

MIYURA_CHECK_SIZE(MiyuraWindFieldDesc, 64, 4);
MIYURA_CHECK_OFF(MiyuraWindFieldDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraWindFieldDesc, base_velocity_mps, 8);
MIYURA_CHECK_OFF(MiyuraWindFieldDesc, gust_freq_hz, 24);
MIYURA_CHECK_OFF(MiyuraWindFieldDesc, seed, 44);
MIYURA_CHECK_OFF(MiyuraWindFieldDesc, reserved0, 48);

MIYURA_CHECK_SIZE(MiyuraPinTarget, 32, 4);
MIYURA_CHECK_OFF(MiyuraPinTarget, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraPinTarget, target_pos, 16);
MIYURA_CHECK_OFF(MiyuraPinTarget, weight, 28);

MIYURA_CHECK_SIZE(MiyuraSheetDebugParticle, 32, 4);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, flags, 4);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, grid_col, 8);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, grid_row, 10);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, pos, 12);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, inv_mass, 24);
MIYURA_CHECK_OFF(MiyuraSheetDebugParticle, reserved0, 28);

MIYURA_CHECK_SIZE(MiyuraSheetDebugEdge, 16, 4);
MIYURA_CHECK_OFF(MiyuraSheetDebugEdge, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraSheetDebugEdge, particle_a, 4);
MIYURA_CHECK_OFF(MiyuraSheetDebugEdge, particle_b, 8);
MIYURA_CHECK_OFF(MiyuraSheetDebugEdge, edge_kind, 12);
MIYURA_CHECK_OFF(MiyuraSheetDebugEdge, flags, 14);

#if UINTPTR_MAX == 0xFFFFFFFFFFFFFFFFu
MIYURA_CHECK_SIZE(MiyuraVersionInfo, 32, 8);
MIYURA_CHECK_OFF(MiyuraVersionInfo, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraVersionInfo, abi_major, 4);
MIYURA_CHECK_OFF(MiyuraVersionInfo, abi_minor, 8);
MIYURA_CHECK_OFF(MiyuraVersionInfo, patch, 12);
MIYURA_CHECK_OFF(MiyuraVersionInfo, feature_flags, 16);
MIYURA_CHECK_OFF(MiyuraVersionInfo, reserved0, 20);
MIYURA_CHECK_OFF(MiyuraVersionInfo, build_id, 24);

MIYURA_CHECK_SIZE(MiyuraChainDesc, 144, 8);
MIYURA_CHECK_OFF(MiyuraChainDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraChainDesc, root_linear_inertia_scale, 44);
MIYURA_CHECK_OFF(MiyuraChainDesc, root_angular_inertia_scale, 48);
MIYURA_CHECK_OFF(MiyuraChainDesc, nodes, 88);
MIYURA_CHECK_OFF(MiyuraChainDesc, collider_overrides, 96);
MIYURA_CHECK_OFF(MiyuraChainDesc, node_exclude_global_mask, 104);
MIYURA_CHECK_OFF(MiyuraChainDesc, side_history_normal, 112);
MIYURA_CHECK_OFF(MiyuraChainDesc, ref_frame_inertia_blend, 128);
MIYURA_CHECK_OFF(MiyuraChainDesc, air_follow, 132);
MIYURA_CHECK_OFF(MiyuraChainDesc, stiffness_length, 136);
MIYURA_CHECK_OFF(MiyuraChainDesc, air_damping, 140);

MIYURA_CHECK_SIZE(MiyuraModelDesc, 96, 8);
MIYURA_CHECK_OFF(MiyuraModelDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraModelDesc, abi_major, 4);
MIYURA_CHECK_OFF(MiyuraModelDesc, warmup_steps_default, 36);
MIYURA_CHECK_OFF(MiyuraModelDesc, gravity_mps2, 40);
MIYURA_CHECK_OFF(MiyuraModelDesc, chains, 56);
MIYURA_CHECK_OFF(MiyuraModelDesc, sheets, 64);
MIYURA_CHECK_OFF(MiyuraModelDesc, colliders, 72);
MIYURA_CHECK_OFF(MiyuraModelDesc, time_config, 80);
MIYURA_CHECK_OFF(MiyuraModelDesc, ground_plane, 88);

MIYURA_CHECK_SIZE(MiyuraFrameInput, 112, 8);
MIYURA_CHECK_OFF(MiyuraFrameInput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameInput, sim_time_seconds, 16);
MIYURA_CHECK_OFF(MiyuraFrameInput, root_transforms_4x4, 40);
MIYURA_CHECK_OFF(MiyuraFrameInput, collider_transforms_4x4, 48);
MIYURA_CHECK_OFF(MiyuraFrameInput, pin_targets, 56);
MIYURA_CHECK_OFF(MiyuraFrameInput, wind, 64);
MIYURA_CHECK_OFF(MiyuraFrameInput, ground_override, 72);
MIYURA_CHECK_OFF(MiyuraFrameInput, chain_pin_weights_override, 80);
MIYURA_CHECK_OFF(MiyuraFrameInput, sheet_pin_weights_override, 88);
MIYURA_CHECK_OFF(MiyuraFrameInput, frame_index, 96);
MIYURA_CHECK_OFF(MiyuraFrameInput, ext, 104);
MIYURA_CHECK_SIZE(MiyuraExtensionFrameBlock, 24, 8);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, id, 4);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, data_bytes, 8);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, reserved0, 12);
MIYURA_CHECK_OFF(MiyuraExtensionFrameBlock, data, 16);
MIYURA_CHECK_SIZE(MiyuraInstanceLayout, 88, 8);
MIYURA_CHECK_SIZE(MiyuraX2Stats, 16, 4);
MIYURA_CHECK_SIZE(MiyuraX5Stats, 16, 4);
MIYURA_CHECK_SIZE(MiyuraX9Stats, 16, 4);
MIYURA_CHECK_SIZE(MiyuraX12Stats, 16, 4);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, extension_count, 44);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, base_state_bytes, 48);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, rollback_reserved_bytes, 72);
MIYURA_CHECK_OFF(MiyuraInstanceLayout, reserved0, 80);
MIYURA_CHECK_SIZE(MiyuraFrameExtInput, 16, 8);
MIYURA_CHECK_OFF(MiyuraFrameExtInput, block_count, 4);
MIYURA_CHECK_OFF(MiyuraFrameExtInput, blocks, 8);

MIYURA_CHECK_SIZE(MiyuraFrameOutput, 64, 8);
MIYURA_CHECK_OFF(MiyuraFrameOutput, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameOutput, out_chain_transforms_4x4, 24);
MIYURA_CHECK_OFF(MiyuraFrameOutput, out_sheet_bone_transforms_4x4, 32);
MIYURA_CHECK_OFF(MiyuraFrameOutput, out_sheet_surface_positions_xyz, 40);
MIYURA_CHECK_OFF(MiyuraFrameOutput, out_sheet_surface_normals_xyz, 48);
MIYURA_CHECK_OFF(MiyuraFrameOutput, reserved1, 56);

MIYURA_CHECK_SIZE(MiyuraFrameStats, 192, 8);
MIYURA_CHECK_OFF(MiyuraFrameStats, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraFrameStats, total_steps_completed, 16);
MIYURA_CHECK_OFF(MiyuraFrameStats, saturation_mask, 24);
MIYURA_CHECK_OFF(MiyuraFrameStats, hit_counts, 28);
MIYURA_CHECK_OFF(MiyuraFrameStats, residual_mask, 60);
MIYURA_CHECK_OFF(MiyuraFrameStats, max_residual, 64);
MIYURA_CHECK_OFF(MiyuraFrameStats, viol_count, 96);
MIYURA_CHECK_OFF(MiyuraFrameStats, dt_input_seconds, 128);
MIYURA_CHECK_OFF(MiyuraFrameStats, active_chain_nodes, 144);
MIYURA_CHECK_OFF(MiyuraFrameStats, conflict_count, 156);
MIYURA_CHECK_OFF(MiyuraFrameStats, reserved0, 160);

MIYURA_CHECK_SIZE(MiyuraSheetDesc, 168, 8);
MIYURA_CHECK_SIZE(MiyuraSheetColumnAttach, 80, 4);
MIYURA_CHECK_OFF(MiyuraSheetDesc, struct_size, 0);
MIYURA_CHECK_OFF(MiyuraSheetDesc, topology_kind, 4);
MIYURA_CHECK_OFF(MiyuraSheetDesc, binding_mode, 8);
MIYURA_CHECK_OFF(MiyuraSheetDesc, subdiv_level, 12);
MIYURA_CHECK_OFF(MiyuraSheetDesc, flags, 16);
MIYURA_CHECK_OFF(MiyuraSheetDesc, col_count, 20);
MIYURA_CHECK_OFF(MiyuraSheetDesc, row_count, 24);
MIYURA_CHECK_OFF(MiyuraSheetDesc, xpbd_iterations, 28);
MIYURA_CHECK_OFF(MiyuraSheetDesc, root_transform_slot, 32);
MIYURA_CHECK_OFF(MiyuraSheetDesc, area_density, 48);
MIYURA_CHECK_OFF(MiyuraSheetDesc, warp_compliance, 52);
MIYURA_CHECK_OFF(MiyuraSheetDesc, edge_bend_boost, 68);
MIYURA_CHECK_OFF(MiyuraSheetDesc, root_linear_inertia_scale, 88);
MIYURA_CHECK_OFF(MiyuraSheetDesc, root_angular_inertia_scale, 92);
MIYURA_CHECK_OFF(MiyuraSheetDesc, thickness, 96);
MIYURA_CHECK_OFF(MiyuraSheetDesc, rest_positions_xyz, 120);
MIYURA_CHECK_OFF(MiyuraSheetDesc, node_flags, 128);
MIYURA_CHECK_OFF(MiyuraSheetDesc, collider_overrides, 136);
MIYURA_CHECK_OFF(MiyuraSheetDesc, pin_weights, 144);
MIYURA_CHECK_OFF(MiyuraSheetDesc, column_attach, 152);
MIYURA_CHECK_OFF(MiyuraSheetDesc, air_follow, 160);
MIYURA_CHECK_OFF(MiyuraSheetDesc, reserved0, 164);
MIYURA_CHECK_OFF(MiyuraSheetColumnAttach, root_in_slot_rest, 16);

/* 2.1 structures */
MIYURA_CHECK_SIZE(MiyuraCreateInfo, 64, 8);
MIYURA_CHECK_OFF(MiyuraCreateInfo, profile_version, 4);
MIYURA_CHECK_OFF(MiyuraCreateInfo, run_mode, 8);
MIYURA_CHECK_OFF(MiyuraCreateInfo, extension_count, 12);
MIYURA_CHECK_OFF(MiyuraCreateInfo, extensions, 16);
MIYURA_CHECK_OFF(MiyuraCreateInfo, model, 24);
MIYURA_CHECK_OFF(MiyuraCreateInfo, legacy_config, 32);
MIYURA_CHECK_OFF(MiyuraCreateInfo, legacy_config_size, 40);
MIYURA_CHECK_OFF(MiyuraCreateInfo, flags, 48);
MIYURA_CHECK_OFF(MiyuraCreateInfo, reserved0, 52);
MIYURA_CHECK_OFF(MiyuraCreateInfo, ext_params, 56);
MIYURA_CHECK_SIZE(MiyuraExtensionParams, 24, 8);
MIYURA_CHECK_OFF(MiyuraExtensionParams, id, 4);
MIYURA_CHECK_OFF(MiyuraExtensionParams, params_bytes, 8);
MIYURA_CHECK_OFF(MiyuraExtensionParams, reserved0, 12);
MIYURA_CHECK_OFF(MiyuraExtensionParams, params, 16);
MIYURA_CHECK_SIZE(MiyuraExtensionParamSet, 16, 8);
MIYURA_CHECK_OFF(MiyuraExtensionParamSet, count, 4);
MIYURA_CHECK_OFF(MiyuraExtensionParamSet, items, 8);
MIYURA_CHECK_SIZE(MiyuraCapabilities, 48, 8);
MIYURA_CHECK_OFF(MiyuraCapabilities, profile_count, 16);
MIYURA_CHECK_OFF(MiyuraCapabilities, extension_count, 20);
MIYURA_CHECK_OFF(MiyuraCapabilities, profiles, 24);
MIYURA_CHECK_OFF(MiyuraCapabilities, extensions, 32);
MIYURA_CHECK_OFF(MiyuraCapabilities, reserved0, 40);
#endif

MIYURA_CHECK_SIZE(MiyuraExtensionSelect, 8, 4);
MIYURA_CHECK_OFF(MiyuraExtensionSelect, version, 4);
MIYURA_CHECK_SIZE(MiyuraErrorInfo, 48, 8);
MIYURA_CHECK_OFF(MiyuraErrorInfo, status, 4);
MIYURA_CHECK_OFF(MiyuraErrorInfo, stage, 8);
MIYURA_CHECK_OFF(MiyuraErrorInfo, field_offset, 12);
MIYURA_CHECK_OFF(MiyuraErrorInfo, object_index, 16);
MIYURA_CHECK_OFF(MiyuraErrorInfo, sub_index, 20);
MIYURA_CHECK_OFF(MiyuraErrorInfo, legacy_status, 24);
MIYURA_CHECK_OFF(MiyuraErrorInfo, flags, 28);
MIYURA_CHECK_OFF(MiyuraErrorInfo, reserved0, 32);
MIYURA_CHECK_SIZE(MiyuraProfileInfo, 16, 4);
MIYURA_CHECK_OFF(MiyuraProfileInfo, run_mode_mask, 4);
MIYURA_CHECK_OFF(MiyuraProfileInfo, backend_kind, 8);
MIYURA_CHECK_OFF(MiyuraProfileInfo, flags, 12);
MIYURA_CHECK_SIZE(MiyuraExtensionInfo, 24, 4);
MIYURA_CHECK_OFF(MiyuraExtensionInfo, profile_mask, 8);
MIYURA_CHECK_OFF(MiyuraExtensionInfo, state_class, 12);
MIYURA_CHECK_OFF(MiyuraExtensionInfo, flags, 16);
MIYURA_CHECK_OFF(MiyuraExtensionInfo, reserved0, 20);
MIYURA_CHECK_SIZE(MiyuraInstanceIdentity, 32, 4);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, profile_version, 4);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, run_mode, 8);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, snapshot_format, 12);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, state_layout_version, 16);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, extension_count, 20);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, flags, 24);
MIYURA_CHECK_OFF(MiyuraInstanceIdentity, reserved0, 28);
MIYURA_CHECK_SIZE(MiyuraDigestSet, 144, 4);
MIYURA_CHECK_OFF(MiyuraDigestSet, flags, 4);
MIYURA_CHECK_OFF(MiyuraDigestSet, reserved0, 8);
MIYURA_CHECK_OFF(MiyuraDigestSet, model_v2, 16);
MIYURA_CHECK_OFF(MiyuraDigestSet, topology, 48);
MIYURA_CHECK_OFF(MiyuraDigestSet, config, 80);
MIYURA_CHECK_OFF(MiyuraDigestSet, params, 112);
MIYURA_CHECK_SIZE(MiyuraStateCompare, 32, 8);
MIYURA_CHECK_OFF(MiyuraStateCompare, equal, 4);
MIYURA_CHECK_OFF(MiyuraStateCompare, reason, 8);
MIYURA_CHECK_OFF(MiyuraStateCompare, region, 12);
MIYURA_CHECK_OFF(MiyuraStateCompare, element_index, 16);
MIYURA_CHECK_OFF(MiyuraStateCompare, reserved0, 20);
MIYURA_CHECK_OFF(MiyuraStateCompare, byte_offset, 24);
MIYURA_CHECK_SIZE(MiyuraSnapshotLoadReport, 16, 4);
MIYURA_CHECK_OFF(MiyuraSnapshotLoadReport, format, 4);
MIYURA_CHECK_OFF(MiyuraSnapshotLoadReport, flags, 8);
MIYURA_CHECK_OFF(MiyuraSnapshotLoadReport, reserved0, 12);

#undef MIYURA_CHECK_SIZE
#undef MIYURA_CHECK_OFF
#undef MIYURA_STATIC_ASSERT
#undef MIYURA_ALIGNOF

#endif /* MIYURA_MIYURA_H */
