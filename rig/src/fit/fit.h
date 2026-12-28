// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <vector>

#include "topo/rigmodel.h"

namespace miyura_rig {

// Per bone: 1 = a body bone of a leg: the feet and what they hang from, up to the pelvis.
std::vector<uint8_t> leg_bones(const Skeleton& sk, const BodyFrame& fr);

// Fits one capsule per body core bone. Radius = P85 of skin vertex distance to the bone axis (weights > 0.25), clamped to
// [0.015, 0.18] * H_rig; without skin the radius comes from the bone length relative to H_rig. Bones of `chains` keep
// their skin to themselves; a v2 asset keeps the fit it was written with (none of the shadow bone, pelvis, foot or
// leg bound rules).
void fit_colliders(const Skeleton& sk, const SkinData& skin, const BodyFrame& fr, const std::vector<ChainTopo>& chains,
                   bool v2_asset, std::vector<Collider>& out);

// Active push-out guardrails. Modifies rest positions of chain / sheet bodies and fills overrides + diagnostics.
// per_column: what a sheet node needs (a narrower collider, its exclusion) goes to its own column; false: to the whole sheet.
void run_pushout(const std::vector<Collider>& colliders, BuiltModel& m, bool per_column);

}  // namespace miyura_rig
