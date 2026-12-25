// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
#ifndef MIYURA_MIYURA_FIELD_CODES_H
#define MIYURA_MIYURA_FIELD_CODES_H

#include <stdint.h>

/* Core ABI 2.0 validation & residual diagnostic codes (pure mathematical/geometric categories) */
#define MIYURA_DIAG_NONE                  0x0000u

/* Model & global configuration */
#define MIYURA_DIAG_MODEL_STRUCT_SIZE     0x0101u
#define MIYURA_DIAG_MODEL_ABI_VERSION     0x0102u
#define MIYURA_DIAG_MODEL_FLAGS           0x0103u
#define MIYURA_DIAG_MODEL_COUNTS          0x0104u
#define MIYURA_DIAG_MODEL_GRAVITY         0x0105u
#define MIYURA_DIAG_MODEL_RESERVED        0x0106u

/* Time configuration */
#define MIYURA_DIAG_TIME_STRUCT_SIZE      0x0201u
#define MIYURA_DIAG_TIME_POLICY           0x0202u
#define MIYURA_DIAG_TIME_SUBSTEPS         0x0203u
#define MIYURA_DIAG_TIME_FIXED_DT         0x0204u
#define MIYURA_DIAG_TIME_MAX_DT_CLAMP     0x0205u
#define MIYURA_DIAG_TIME_SCALE            0x0206u
#define MIYURA_DIAG_TIME_FLAGS            0x0207u

/* Ground plane */
#define MIYURA_DIAG_GROUND_STRUCT_SIZE    0x0301u
#define MIYURA_DIAG_GROUND_NORMAL         0x0302u
#define MIYURA_DIAG_GROUND_MARGIN         0x0303u
#define MIYURA_DIAG_GROUND_RESTITUTION    0x0304u
#define MIYURA_DIAG_GROUND_FRICTION       0x0305u
#define MIYURA_DIAG_GROUND_STIFFNESS      0x0306u
#define MIYURA_DIAG_GROUND_FLAGS          0x0307u

/* Collider */
#define MIYURA_DIAG_COLL_STRUCT_SIZE      0x0401u
#define MIYURA_DIAG_COLL_KIND             0x0402u
#define MIYURA_DIAG_COLL_FLAGS            0x0403u
#define MIYURA_DIAG_COLL_SLOT             0x0404u
#define MIYURA_DIAG_COLL_GEOMETRY         0x0405u
#define MIYURA_DIAG_COLL_BARRIER          0x0406u
#define MIYURA_DIAG_COLL_FRICTION         0x0407u

/* Chain & node */
#define MIYURA_DIAG_CHAIN_STRUCT_SIZE     0x0501u
#define MIYURA_DIAG_CHAIN_PROFILE         0x0502u
#define MIYURA_DIAG_CHAIN_FLAGS           0x0503u
#define MIYURA_DIAG_CHAIN_NODES           0x0504u
#define MIYURA_DIAG_CHAIN_SLOTS           0x0505u
#define MIYURA_DIAG_CHAIN_PARAMS          0x0506u
#define MIYURA_DIAG_CHAIN_INERTIA         0x0507u
#define MIYURA_DIAG_CHAIN_OVERRIDE        0x0508u
#define MIYURA_DIAG_NODE_STRUCT_SIZE      0x0511u
#define MIYURA_DIAG_NODE_GEOMETRY         0x0512u
#define MIYURA_DIAG_NODE_MASS             0x0513u
#define MIYURA_DIAG_NODE_CONE             0x0514u

/* Sheet */
#define MIYURA_DIAG_SHEET_STRUCT_SIZE     0x0601u
#define MIYURA_DIAG_SHEET_TOPOLOGY        0x0602u
#define MIYURA_DIAG_SHEET_PARAMS          0x0603u

/* Residual diagnostic channels (MiyuraFrameStats.max_residual[0..7]) */
#define MIYURA_RESID_SEGMENT_LENGTH       0u
#define MIYURA_RESID_COLLIDER_PEN         1u
#define MIYURA_RESID_GROUND_PEN           2u
#define MIYURA_RESID_CONE_ANGLE           3u
#define MIYURA_RESID_SHEET_WARP           4u
#define MIYURA_RESID_SHEET_WEFT           5u
#define MIYURA_RESID_SHEET_GUARD          6u
#define MIYURA_RESID_PIN_TARGET           7u

#endif /* MIYURA_MIYURA_FIELD_CODES_H */
