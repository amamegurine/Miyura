// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <string>
#include <vector>

#include "topo/rigmodel.h"

struct MiyuraRigContext {
    miyura_rig::Context c;
};

struct MiyuraRigSession {
    miyura_rig::BuiltModel model;
    miyura_rig::HostConvention conv;
    uint32_t bone_count = 0;
    MiyuraRigSessionConfig cfg{};
    MiyuraTimeConfig tc{};
    MiyuraModelDesc desc{};
    MiyuraInstance* inst = nullptr;

    std::vector<float> root_m, coll_m, out_chain, out_sheet;
    // Root matrices the core's current node frames belong to. A frame without a substep leaves the nodes where they were, so
    // the output stays relative to these and the bones follow their parent; not known after a snapshot load (posed false).
    std::vector<float> pose_root_m;
    bool posed = false;
    bool started = false;  // the core has placed its bodies (its first call does, reset flag or not)
    std::vector<miyura_rig::M4> world;  // per output row (authority, simulated bone world)

    // Chains and sheets that hang on a simulated bone (session_nest.cpp). All sized at creation; nested false: unused.
    bool nested = false;
    bool nest_has_E = false;                         // false before the first step
    double nest_moved = 0.0;                         // m, the largest change of nest_E in the last step
    bool nest_posed = false;                         // nest_pose belongs to the core's current node frames
    std::vector<int32_t> nest_parent;                // per bone: skeleton parent
    std::vector<int32_t> nest_anc;                   // per bone: output row of the bone or of its nearest such ancestor, -1
    std::vector<int32_t> nest_bone_in;               // per bone: index into nest_in / 16, -1
    std::vector<uint32_t> nest_bone;                 // input bones converted besides the slots
    std::vector<float> nest_in;                      // their matrices (16 each, as root_m)
    std::vector<uint32_t> nest_order;                // output rows, parents first
    std::vector<uint8_t> nest_slot;                  // per root slot: carried with the simulated ancestor
    std::vector<uint8_t> nest_row;                   // per output row: written against the parent as displayed
    std::vector<miyura_rig::M4> nest_E;              // per root slot: inv(in(A)) shown(A) of the last step
    std::vector<miyura_rig::M4> nest_shown;          // per output row: bone world as the host displays it
    std::vector<miyura_rig::M4> nest_pose;           // per nest_row row: displayed parent of the last take_pose
    std::vector<uint32_t> row_src;      // per output row: float offset (x16) into out_chain / out_sheet
    std::vector<uint32_t> chain_first, sheet_first;
    MiyuraWindFieldDesc wind{};
    MiyuraGroundPlane ground{};
    bool has_ground = false;
    MiyuraFrameInput fin{};
    MiyuraFrameOutput fout{};
    std::vector<MiyuraRigOutputBone> out_info;
    uint32_t state_bytes = 0;

    // Hot update: a second model of the same shape, allocated at creation, receives the new
    // descriptors; on success it is swapped with model. model.ext is the session's enabled set with its blocks.
    miyura_rig::BuiltModel staging;
    bool updatable = false;  // false: an explicit identity with extensions (blocks not from a build)
    bool build_ext = false;  // created from the build's extension selection (create_from_build); otherwise a hot
                             // update ignores the build's extension blocks (the session never selected them)
};
