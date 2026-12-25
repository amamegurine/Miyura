// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <vector>

#include "build/build.h"
#include "topo/rigmodel.h"

namespace miyura_rig {

inline M4 bone_rest(const Skeleton& sk, uint32_t bone) { return m4_from_f(sk.bones[bone].rest); }

inline float node_t(uint32_t i, uint32_t n) { return n > 1 ? static_cast<float>(i) / static_cast<float>(n - 1u) : 0.0f; }

struct SheetGroup {
    std::vector<uint32_t> chains;
    bool ring = false;
    bool ring_piece = false;  // an open piece cut from a ring (no straight virtual columns across the limb it wraps)
    int32_t preset = -1;
};

// Zone mask and forearm gate for one chain body (mask_zones.cpp).
void body_mask(const Preset& p, const ChainTopo& c, const BodyFrame& fr, const std::vector<V3>& pos,
               const std::vector<Collider>& cols, uint32_t& mask, uint32_t& gate);
void add_gate_overrides(const std::vector<Collider>& cols, uint32_t mask, uint32_t gate, BuiltBody& b);
void add_exclude_overrides(const std::vector<Collider>& cols, uint32_t mask, uint64_t nodes, BuiltBody& b);

// Single linkage on root height. Fills groups (columns ordered) and in_sheet; cloth chains that joined no sheet go
// back to a plain chain preset in eff (sheet_group.cpp).
void group_sheet_chains(const ModelInputs& in, double H, const std::vector<uint32_t>& cloth_chains,
                        std::vector<ChainTopo>& chains, std::vector<int32_t>& eff, std::vector<SheetGroup>& groups,
                        std::vector<uint8_t>& in_sheet);

// Raw word of chain field f of registry entry e: the preset's value, else the field default (ext_blocks.cpp).
uint32_t chain_word(const Preset& p, uint32_t e, uint32_t f);
// X2 links in effect (x2_effective.cpp): declarations (when use_decl), then with autofill the PMX lateral joints and
// the automatic rule v1 on effective skirt groups; core order, overlaps dropped, rest distances measured.
void effective_x2_links(const ModelInputs& in, const std::vector<ChainTopo>& chains, bool use_decl, bool autofill,
                        BuiltModel& m);

// Automatic configuration rule v1 (ext_auto.cpp), for chains whose preset does not write the extension.
// X5: the 9-word record (thresholds from the nominal frame interval and the body height).
void x5_auto_record(const ModelInputs& in, uint32_t* rec);
// X9: group / collide masks and flags per core chain (has = the rule configured it), the candidate chain pair
// estimate and what was given up to stay under the limit.
constexpr uint32_t kX9DegradeSegments = 1u;   // skirt-skirt segment tests off
constexpr uint32_t kX9DegradeGroups = 2u;     // hair / ribbon <-> skirt group pairs dropped, farthest first
constexpr uint32_t kX9DegradeOverLimit = 4u;  // still above the limit
struct X9Auto {
    std::vector<uint32_t> group, collide, flags;
    std::vector<uint8_t> has;
    uint64_t estimate = 0;
    uint32_t degraded = 0, merged = 0;  // merged: skirt groups folded into a neighbour's bit (more than 32 bits)
};
void x9_auto(const ModelInputs& in, const std::vector<ChainTopo>& chains, const BuiltModel& m, X9Auto& out);
// X12: the 7-word record of core chain c when the rule applies (skirt / cape without preset x12).
bool x12_auto_record(const ModelInputs& in, const std::vector<ChainTopo>& chains, const BuiltModel& m, uint32_t c,
                     uint32_t* rec);

// The preset's X5 blend_weight, 0 when not written (ext_blocks.cpp).
float preset_x5_blend(const Preset& p);

// Share of its gravity a chain keeps so that it holds its rest shape, 0..1 (core_desc.cpp).
double gravity_share(const Preset& p, const BuiltBody& b, const V3& down);

// Cloth that falls back to chains (retreat.cpp): the strip preset it runs on, and that preset with the settings of the cloth
// preset that differ from the built-in one laid over it. carried / ignored: the names of those settings.
struct RetreatFields {
    std::vector<const char*> carried, ignored;
};
int32_t strip_preset_for(const PresetSet& ps, const Preset& cloth);
RetreatFields retreat_preset(const Preset& cloth, const Preset& strip, Preset& out);

// The preset a body was built with.
inline const Preset& body_preset(const PresetSet& ps, const BuiltModel& m, const BuiltBody& b) {
    return b.own_preset >= 0 ? m.own_presets[static_cast<size_t>(b.own_preset)] : ps.presets[static_cast<size_t>(b.preset_index)];
}

// Air drag of chains (strip_area.cpp): the neighbouring columns of chain ci in its cloth, and the factor that turns a drag or
// lift coefficient into the core chain's value, from the cloth area per node.
struct StripNeighbours {
    int32_t left = -1, right = -1;
};
StripNeighbours strip_neighbours(const std::vector<ChainTopo>& chains, uint32_t ci);
double strip_aero_scale(const Skeleton& sk, const std::vector<ChainTopo>& chains, uint32_t ci, const Preset& p,
                        const std::vector<double>& half_width);

// Core descriptors of one body (core_desc.cpp).
void make_chain_desc(const Preset& p, const BuiltBody& b, MiyuraChainDesc& d, std::vector<MiyuraChainNodeDesc>& nodes,
                     const Skeleton& sk, uint32_t root_bone);
// Iterations of a sheet of `rows` node rows under the current assembly rules (core_desc.cpp).
uint32_t sheet_iterations(const Preset& p, uint32_t rows);
// air_follow of a body with MIYURA_*_FLAG_MOVING_BODY: the preset's value, else the rule of its kind (core_desc.cpp).
float chain_air_follow(const Preset& p);
float sheet_air_follow(const Preset& p);
void make_sheet_desc(const Preset& p, const BuiltBody& b, MiyuraSheetDesc& d, std::vector<float>& rest,
                     std::vector<uint32_t>& flags, const Skeleton& sk, uint32_t root_bone, bool ring);

// Core sheet guard for hair / ribbon / accessory chains against the sheets they clear at rest; returns the number of guarded
// chain x sheet pairs (sheet_guard.cpp). closed_only: rings alone, and a node beside the rim counts as touching (v2 assets).
uint32_t assign_sheet_guards(const PresetSet& ps, const std::vector<ChainTopo>& chains, BuiltModel& m, bool closed_only);

}  // namespace miyura_rig
