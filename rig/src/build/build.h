// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <vector>

#include "text/json.h"
#include "topo/context.h"

namespace miyura_rig {

bool build_model(const ModelInputs& in, std::vector<ChainTopo>& chains, BuiltModel& out, Error& err);

// slot = slot * off (row-major float 4x4, rigid); used for collider slots with an offset, no allocation.
inline void apply_slot_offset(float* m, const float* off) {
    float r[12];
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 4; ++j)
            r[4 * i + j] = ((m[4 * i] * off[j]) + (m[4 * i + 1] * off[4 + j])) + ((m[4 * i + 2] * off[8 + j]) + (m[4 * i + 3] * off[12 + j]));
    for (int k = 0; k < 12; ++k) m[k] = r[k];
}

// Fill pointers of a MiyuraModelDesc from a built model (model must outlive the desc).
void rebind_model(BuiltModel& m);  // re-point the core descriptors at the model-owned arrays
void fill_model_desc(const BuiltModel& m, uint32_t warmup_default, const MiyuraTimeConfig* tc, MiyuraModelDesc& out);

// Extension blocks of a built model (ext_blocks.cpp): assembles the enabled blocks into m.ext after the descriptors
// exist and validates them with the core; a refusal comes back with the preset field path.
bool assemble_extensions(const ModelInputs& in, const std::vector<ChainTopo>& chains, BuiltModel& m, Error& err);
// Core selection and parameter items of m.ext (arrays of at least m.ext.size; items point into m).
void ext_param_items(const BuiltModel& m, MiyuraExtensionSelect* sel, MiyuraExtensionParams* items);

// Context-level build (context_build.cpp): colliders and host overrides, then build_model; on failure the built
// model is dropped.
bool context_build(Context& c, uint32_t flags, Error& err);
// Replaces the preset set. A context built before keeps its chains (requested presets remapped by name) and is
// rebuilt with the same options (rebuilt = true; a failed rebuild leaves it unbuilt). Otherwise, or when a preset in
// use is gone, chains are dropped and discovery must run again.
bool context_replace_presets(Context& c, PresetSet&& ps, bool& rebuilt, Error& err);

// Native primitives (native_prims.cpp). prim_from_desc checks one host descriptor and converts it to
// authority space (id left 0). merge_collider_sources applies the build source mode: natives first, then the fitted /
// asset colliders except on bones a native covers (their bones go to `skipped`), unless FIT_ONLY / NATIVE_ONLY.
bool prim_from_desc(const HostConvention& cv, const Skeleton& sk, const MiyuraRigColliderDesc& d, NativePrim& out, Error& err);
uint32_t host_frame_to_authority(const HostConvention& c, const double m16[16], bool world, bool any_scale, M4& out);
// PMX bodies (pmx_rig.cpp): checks and converts set_physics_rig input (all or nothing) and makes the PMX
// primitives of the static bodies (ids left 0).
bool phys_from_host(const HostConvention& cv, const Skeleton& sk, const MiyuraRigPhysicsBody* bodies, uint32_t body_count,
                    const MiyuraRigPhysicsJoint* joints, uint32_t joint_count, uint32_t flags, PhysRig& out,
                    std::vector<NativePrim>& prims, Error& err);
Collider collider_from_prim(const NativePrim& p, const Skeleton& sk, const BodyFrame& fr);
void merge_collider_sources(const std::vector<NativePrim>& prims, const std::vector<Collider>& fitted, const Skeleton& sk,
                            const BodyFrame& fr, uint32_t flags, std::vector<Collider>& out, std::vector<uint32_t>& skipped);

bool load_asset_document(const json::Value& doc, Context& c, Error& err);
bool asset_prepare_chains(Context& c, Error& err);

}  // namespace miyura_rig
