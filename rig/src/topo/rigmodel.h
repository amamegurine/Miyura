// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "common/errors.h"
#include "common/hostconv.h"
#include "schema/preset.h"
#include "common/rmath.h"
#include "schema/rules.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

constexpr double kMinSegmentLength = 1e-4;  // metres
constexpr size_t kMaxBones = 200000;
constexpr uint32_t kNoBone = 0xFFFFFFFFu;

// ------------------------------------------------------------ skeleton
struct Bone {
    std::string name;
    int32_t parent = -1;
    uint32_t flags = 0;
    float rest[16] = {};  // authority space, row-major
    float head[3] = {};
    float tail[3] = {};
    double length = 0.0;
    uint8_t tail_unknown = 0;
};

struct Skeleton {
    std::vector<Bone> bones;
    std::vector<std::vector<uint32_t>> children;  // ascending
    std::vector<uint32_t> topo;                   // parents first
    uint32_t axis_mismatch = 0, head_mismatch = 0, zero_length = 0;
    uint32_t tails_repaired = 0;
    int32_t first_axis_mismatch = -1, first_head_mismatch = -1;
};

bool build_skeleton(const HostConvention& conv, const MiyuraRigSkeletonDesc& in, Skeleton& out, Error& err);
// A skeleton from bones already in authority space (compact assets): lengths, children and the parent-first
// order are derived as build_skeleton derives them; no tail repair (the stored tails are the repaired ones).
bool skeleton_from_bones(std::vector<Bone>&& bones, Skeleton& out, Error& err);

// ------------------------------------------------------------ skin
struct SkinData {
    bool valid = false;
    uint32_t vertex_count = 0;
    std::vector<float> pos;  // authority space, 3 per vertex
    std::vector<uint32_t> offsets, bones;
    std::vector<float> weights;
};

bool build_skin(const HostConvention& conv, const Skeleton& sk, const MiyuraRigSkinDesc& in, SkinData& out, Error& err);

// ------------------------------------------------------------ zones (pure topology)
struct BodyFrame {
    bool valid = false;  // a body height was found
    bool human = false;  // hips + two legs + spine were identified
    V3 up = v3(0.0, 1.0, 0.0);
    V3 lat = v3(1.0, 0.0, 0.0);
    double ymin = 0.0, H = 0.0;       // bind box along up (metres)
    std::vector<uint8_t> zone;        // per bone: 0 or a single MIYURA_RIG_ZONE_LAYER_* bit
    std::vector<uint8_t> core;        // per bone: 1 = body core bone (carries a collider)
    std::vector<uint8_t> structural;  // per bone: 1 = structural body bone (no collider, not a chain; children may anchor)
    std::vector<uint8_t> excluded;    // per bone: 1 = never a chain candidate and subtree excluded (fingers, toes, helpers)
    // per bone: 1 = hangs beside a hip joint like a leg copy but follows no leg, so it is not excluded; a v2 collider
    // fit still walks it up as it did
    std::vector<uint8_t> hung;
    std::vector<uint32_t> own_verts;  // per bone: skin vertices with weight > 0.05
    bool skin_known = false;          // own_verts came from a skin; false = no skin given (skin contribution unknown)
    int32_t hips = -1, head = -1;
};

// Names are not consulted. skin may be invalid; then the bone cloud gives the height.
// v2_asset: pick the pelvis as the v2 assets were written with.
bool classify_body(const Skeleton& sk, const SkinData& skin, const V3& up, BodyFrame& out, bool v2_asset = false);

// ------------------------------------------------------------ chains
struct ChainTopo {
    std::vector<uint32_t> bones;  // root first
    int32_t anchor_bone = -1;     // skeleton parent of bones[0]
    // First bone cut off the chain end as weightless: its head is the tail node; -1 = last bone's tail.
    int32_t tail_bone = -1;
    uint32_t trimmed_bones = 0;   // weightless end bones cut off (report SELECTION)
    uint32_t anchor_zone = 0;
    uint32_t skip_reason = 0;
    uint32_t flags = 0;
    bool tail_node = true;
    uint32_t node_count = 0;
    int32_t preset_index = -1;
    int32_t rule_index = -1;
    bool collision_enabled = true;
    bool user_preset = false;
    double total_length = 0.0;
    int32_t sheet_index = -1, sheet_column = -1;
    // Last build (the requested preset above stays as chosen; the effective one is what the body was built with).
    int32_t effective_preset = -1;
    int32_t core_chain_index = -1;  // chain body index in the core model, -1 = not built or in a sheet
    // Candidate sheet group before any retreat: kept even when the chain falls back to a chain.
    int32_t group_id = -1, group_column = -1;
    uint32_t group_flags = 0;     // MIYURA_RIG_GROUP_FLAG_*
    uint32_t retreat_reason = 0;  // MIYURA_RIG_RETREAT_*
    uint32_t build_warn = 0;      // kWarn* below (report WARNINGS section)
    // PMX mode, set at discovery: allowed PMX groups (layer bits from MIYURA_RIG_PMX_LAYER_SHIFT) and node
    // radii from the bodies (authority units, 0 = preset curve; empty = preset everywhere).
    uint32_t pmx_allow = 0xFFFFu;
    std::vector<double> node_radius_override;
    // Skin cross-section radius per node (0 = none) as the last build measured it: the collision radius of a hair
    // strand, the half width of a strip with air drag. A compact asset restores it with skin_radius_fixed, and the build then
    // uses it instead of the skin.
    std::vector<double> skin_radius;
    bool skin_radius_fixed = false;
    // Column of a flared ring: the root bone of the next column when the skin joins the two (sheet_group.cpp), -1 when it
    // does not, or the chain is no such column. A compact asset restores it with joined_fixed, and the build then does not
    // ask the skin.
    int32_t joined_bone = -1;
    bool joined_fixed = false;

    // Rows of the column this chain gives a sheet: its bones, plus the tail node where weightless end bones were cut off
    // (the first one cut marked that row), so the cut never costs a sheet a row.
    uint32_t cloth_rows() const { return static_cast<uint32_t>(bones.size()) + (tail_bone >= 0 && tail_node ? 1u : 0u); }
};

// PMX rigid-body topology as given to set_physics_rig, converted to authority space.
struct PhysBody {
    int32_t bone = -1;
    uint32_t kind = 0, shape = 0, group = 0, ignore = 0;
    double size[3] = {0.0, 0.0, 0.0};  // authority units
    M4 rel;                            // body frame -> bone rest frame
};
struct PhysRig {
    bool active = false;
    uint32_t flags = 0;
    std::vector<PhysBody> bodies;
    std::vector<uint32_t> joint_a, joint_b;
    uint32_t dynamic_count = 0, static_prims = 0, ignored = 0;
};
// Per-bone view of a PhysRig for discovery: rep = lowest dynamic body on the bone (-1 none); linked = a joint connects
// dynamic bodies on the bone and on its parent; anchor = static anchor bone of a chain rooted here (-1 = parent).
struct PmxTopo {
    std::vector<int32_t> rep, anchor;
    std::vector<uint8_t> linked;
};
void make_pmx_topo(const PhysRig& pr, const Skeleton& sk, PmxTopo& t);
// Chain properties from the bodies: group mask of the root body, FILTER_MIXED, node radii.
void apply_pmx_chain_props(const PhysRig& pr, const PmxTopo& t, std::vector<ChainTopo>& chains);

// ChainTopo::build_warn
constexpr uint32_t kWarnFilterMerged = 1u;    // sheet columns set different filters; the merged one was used
constexpr uint32_t kWarnExcludeIgnored = 2u;  // node exclusion on a sheet column is not applied

// Per-chain static collision filter, kept by root bone name.
struct ChainFilter {
    std::string root;
    uint32_t flags = 0, layer_mask = 0;
    uint64_t exclude = 0;
};
// X2 link between two chains: same-depth node pairs first_depth .. first_depth + pair_count - 1.
struct X2Link {
    uint32_t a = 0, b = 0;  // discovered chains, a < b
    uint32_t first = 1, n = 1;
    float k = 1.0f, rho = 1.1f;  // stiffness, max_stretch_ratio
};
// A declared link kept by the chains' root bone names (survives rediscovery like the chain filters).
struct X2Decl {
    std::string root_a, root_b;
    uint32_t first = 1, n = 1;
    float k = 1.0f, rho = 1.1f;
};
// Suggestion (0.1.1 rule): sibling chains on the same anchor bone and rule, in ring order about their roots, joined
// end to end; close_loop adds last -> first for groups of 3 or more; last_bone counts nodes without the tail node.
void suggest_x2_links(const Skeleton& sk, const std::vector<ChainTopo>& chains, bool close_loop, bool last_bone, float k,
                      float rho, std::vector<X2Link>& out);
// PMX lateral joints (bodies on same-depth nodes of two chains) -> links of consecutive depths.
void joint_x2_links(const PhysRig& pr, const Skeleton& sk, const std::vector<ChainTopo>& chains, float k, float rho,
                    std::vector<X2Link>& out);
// Sorts by (a, b, first).
void sort_x2_links(std::vector<X2Link>& v);

// X5 reference bone of a chain, kept by the chain's root bone name.
struct RefBone {
    std::string root;
    int32_t bone = -1;
};
inline int32_t find_ref_bone(const std::vector<RefBone>& v, const std::string& root) {
    for (const RefBone& r : v)
        if (r.root == root) return r.bone;
    return -1;
}
// Suggested X5 reference bone per chain (-1 none) from the body classification; all -1 when not humanoid.
void suggest_reference_bones(const Skeleton& sk, const BodyFrame& fr, const std::vector<ChainTopo>& chains,
                             std::vector<int32_t>& out);

inline const ChainFilter* find_chain_filter(const std::vector<ChainFilter>& v, const std::string& root) {
    for (const ChainFilter& f : v)
        if (f.root == root) return &f;
    return nullptr;
}

struct Overrides {
    std::vector<uint32_t> add_roots, remove_roots;
    struct Pre { uint32_t root; int32_t preset; };
    std::vector<Pre> preset;                  // by chain root bone
    std::vector<uint32_t> collision_disabled;  // by chain root bone
    bool only_declared = false;                // skip automatic discovery: chains start exactly at add_roots (assets)
};

// Discovery from topology; rules only supply optional name hints when strip_names is false.
// pmx: PMX mode (chains follow jointed dynamic bodies, manual added roots ignored); nullptr = normal discovery.
void discover_chains(const Skeleton& sk, const BodyFrame& fr, const RuleSet* rules, bool strip_names, const PresetSet& presets,
                     const Overrides& ov, std::vector<ChainTopo>& chains, const PmxTopo* pmx = nullptr);

// Node positions (authority, rest) of a chain: bone heads plus the optional tail node.
void chain_node_positions(const Skeleton& sk, const ChainTopo& c, std::vector<V3>& out);

// Preset choice from geometry (anchor zone, length, symmetry); name hints already stored in rule_index win.
void assign_presets(const Skeleton& sk, const BodyFrame& fr, const RuleSet* rules, bool strip_names, const PresetSet& presets,
                    const Overrides& ov, std::vector<ChainTopo>& chains);

// ------------------------------------------------------------ colliders
struct Collider {
    int32_t bone_a = -1, bone_b = -1;
    V3 a, b;               // rest capsule end points (authority)
    double fit_radius = 0.0, margin = 0.0, effective = 0.0;
    uint32_t zone = 0;     // layer bits the bodies are filtered by: a single zone bit when fitted, any bits on a primitive
    uint32_t part = 0;     // body zone of the limb it stands for when zone does not say (a PMX body), 0 = zone
    uint32_t source = MIYURA_RIG_COLLIDER_SOURCE_SKIN_FIT;
    uint32_t core_flags = 0;
    bool overridden = false;  // radius / margin set by a host override
    int32_t slot = -1;     // collider transform slot
    // Native primitives. kind kAutoKind: fitted sphere / capsule chosen by length (a, b, effective).
    uint32_t kind = kAutoKind;
    uint32_t prim_id = 0;  // native primitive id, 0 = fitted / asset
    M4 frame;              // primitive frame at rest -> authority world (identity for fitted colliders)
    V3 p0, p1, radii;      // primitive-frame geometry, authority units (OBB: radii = half extents; plane: p1 = normal)
    float friction = 0.2f, barrier_w = 0.0f, barrier_k = 0.0f, one_sided = 0.0f;
    static constexpr uint32_t kAutoKind = 0xFFFFFFFFu;
};

// Native primitive as the host gave it, converted to authority space (kept in the context).
struct NativePrim {
    uint32_t id = 0, kind = 0, source = 0, layer_mask = 0;
    int32_t bone = -1;     // -1 = world (static)
    bool leg = false;      // on a leg bone (context_build; kept by a compact asset)
    M4 local;              // primitive frame -> bone rest frame (world: -> authority world)
    V3 p0, p1, radii;
    float friction = 0.2f, barrier_w = 0.0f, barrier_k = 0.0f, one_sided = 0.0f;
};

// Push-out depth of a node (radius r_node) against one collider whose radius is scaled by `scale`; positive = inside.
// normal points out of the collider. Fitted / sphere / capsule colliders keep the original segment arithmetic.
double collider_depth(const Collider& c, const V3& p, double scale, double r_node, V3& normal);
// The body zone a collider stands for: the sweep of the arms, the forearm gate and the rest clearance of the head go by it.
inline uint32_t collider_part(const Collider& c) { return c.part != 0u ? c.part : c.zone; }
// Whether a radius tightening can reduce the collider (sphere / capsule kinds with a radius).
inline bool collider_tightenable(const Collider& c) {
    return c.effective > 0.0 && (c.kind == Collider::kAutoKind || c.kind == MIYURA_COLLIDER_SPHERE ||
                                 c.kind == MIYURA_COLLIDER_CAPSULE || c.kind == MIYURA_COLLIDER_TAPERED_CAPSULE);
}

// ------------------------------------------------------------ build products
struct PushoutRow {
    uint32_t body_kind = 0, body_index = 0, node_index = 0;
    int32_t bone_index = -1;
    uint32_t flags = 0;
    V3 delta;
    double raw_pen = 0.0, cap = 0.0;
    int32_t primary = -1;
};

struct AdjustRow {
    uint32_t body_kind = 0, body_index = 0, collider = 0, zone = 0, body_mask = 0, status = 0, min_node = 0;
    double fit_radius = 0.0, tightened = 0.0;
    uint64_t exclude = 0;
};

struct BuiltBody {                      // one Core chain or one Core sheet
    uint32_t kind = MIYURA_BODY_KIND_CHAIN;
    uint32_t solver_kind = 0;
    int32_t preset_index = -1;          // in the preset set
    int32_t own_preset = -1;            // cloth simulated as chains: index into BuiltModel::own_presets, used instead
    uint32_t rows = 0, cols = 1;        // chain: rows = node_count
    std::vector<uint32_t> src_chains;   // columns (chains) or the single source chain
    int32_t root_slot = -1;
    uint32_t layer_mask = 0;
    bool ring_piece = false;            // sheet: open piece cut from a closed ring
    std::vector<V3> rest;               // authority space, row-major (row * cols + col), after push-out
    std::vector<double> seg_len;        // bone length to the previous row, per node (row * cols + col); 0 for row 0
    std::vector<double> node_radius;    // collision radius per node (including the preset margin)
    std::vector<int32_t> bone_of;       // skeleton bone per node, -1 for the tail node
    std::vector<MiyuraColliderOverride> overrides;
    bool ornament = false;              // a short ribbon, accessory or breast: keeps its authored shape at rest
    double gravity_share = 1.0;         // ornament: times the preset's gravity_scale, so that the rest shape holds
    double aero_scale = 1.0;            // chain: core drag factor of a coefficient of 1 (0.5 rho * area per node; 1 = v2 asset)
    bool rest_clear = false;            // hair: a rest penetration of the fitted head collider tightens it first
};

struct OutRow {                         // one output bone
    uint32_t bone = 0, body_kind = 0, body_index = 0, node_index = 0;  // node_index: chain node / sheet row*cols+col
    int32_t parent_row = -1;            // output row of the parent bone, -1 = anchor (input matrix)
    int32_t anchor_slot = -1;           // root slot of the bone's parent when parent_row < 0
    double n2b[16] = {};                // core node frame at rest -> bone world at rest (row-major, rigid)
    double rest_local[16] = {};         // bone rest matrix relative to its parent at rest
};

struct BuiltModel {
    std::vector<BuiltBody> bodies;
    std::vector<Preset> own_presets;     // strip presets with settings of a cloth preset (retreat.cpp)
    std::vector<MiyuraColliderDesc> core_colliders;
    std::vector<Collider> colliders;
    std::vector<uint32_t> root_slot_bone;      // slot -> bone
    std::vector<uint32_t> collider_slot_bone;  // slot -> bone (MIYURA_RIG_BONE_NONE: static, the offset alone)
    // Per-slot offset (row-major, authority), applied after the bone matrix: slot = bone * offset. Empty when no slot
    // has one; then collider_slot_has_off is empty too and the slots are the bone matrices exactly.
    std::vector<float> collider_slot_off;
    std::vector<uint8_t> collider_slot_has_off;
    std::vector<uint32_t> fit_skipped_bones;   // fitted colliders dropped because a native primitive covers the bone
    std::vector<OutRow> out_rows;
    std::vector<PushoutRow> pushouts;
    std::vector<AdjustRow> adjusts;
    uint32_t chain_count = 0, sheet_count = 0, total_chain_nodes = 0, total_sheet_nodes = 0, skipped = 0;
    uint32_t build_flags = 0;
    V3 gravity_dir = v3(0.0, -1.0, 0.0);
    // Core descriptors (owned vectors stay alive with the model; pointers are rebuilt by make_core_model).
    std::vector<MiyuraChainDesc> core_chains;
    std::vector<std::vector<MiyuraChainNodeDesc>> core_nodes;
    std::vector<MiyuraSheetDesc> core_sheets;
    std::vector<std::vector<float>> sheet_rest;
    std::vector<std::vector<uint32_t>> sheet_node_flags;
    std::vector<std::vector<MiyuraSheetColumnAttach>> sheet_col_attach;  // empty = every column follows the sheet root
    std::vector<std::vector<float>> sheet_pin;
    uint32_t chain_body_first = 0;             // bodies[0..chain_count) are chains, then sheets
    // Enabled extensions, ascending id: flat little-endian parameter blocks as the core reads them.
    struct ExtBlock {
        uint32_t id = 0, version = 0, reg = 0;  // reg: registry index
        std::vector<uint32_t> words;
    };
    std::vector<ExtBlock> ext;
    std::vector<uint32_t> chain_ext_mask;      // per core chain: bit (id - 1) when its record is non-neutral
    std::vector<int32_t> x5_ref_slot;          // per core chain: root slot of its X5 reference bone, -1 none
    // X2 links in effect, in the core block order, with their rest distances (concatenated per link).
    struct X2Eff {
        X2Link link;           // discovered chains
        uint32_t core_a = 0, core_b = 0;
        uint32_t source = 0;   // MIYURA_RIG_X2_SOURCE_*
    };
    std::vector<X2Eff> x2_links;
    std::vector<float> x2_rest;
    std::vector<X2Link> x2_joint_links;  // PMX lateral joints as links, before declarations (compact assets)
    std::vector<Collider> input_colliders;  // the collider list the build started from (fitted / asset + overrides + native)
    uint32_t x2_decl_dropped = 0;  // declarations that did not apply (chain not built, out of range, overlap)
    uint64_t x9_pairs_estimate = 0;  // X9 rule: candidate chain pairs after any degradation
    uint32_t x9_degraded = 0, x9_merged = 0;
    std::vector<uint8_t> x9_auto, x12_auto;  // per core chain: the automatic rule wrote its record
    float nominal_frame_dt = 1.0f / 30.0f;
    // Asset model: the core gravity exactly as the asset records it (fill_model_desc takes it over gravity_dir).
    bool has_gravity_f = false;
    float gravity_f[3] = {0.0f, 0.0f, 0.0f};
};

// Context-level extension settings: mode per registry index and the instance-level fields set.
struct ExtSettings {
    uint32_t mode[kRigExtCount] = {};                      // MIYURA_RIG_EXT_MODE_*, INHERIT by default
    uint32_t inst_set[kRigExtCount] = {};                  // bit f: instance field f was set
    uint32_t inst_val[kRigExtCount][kMaxExtFields] = {};   // raw words
};

struct ModelInputs {
    const HostConvention* conv = nullptr;
    const Skeleton* sk = nullptr;
    const SkinData* skin = nullptr;
    const BodyFrame* fr = nullptr;
    const PresetSet* presets = nullptr;
    const std::vector<Collider>* colliders = nullptr;
    V3 up = v3(0.0, 1.0, 0.0);
    uint32_t flags = 0;
    const ExtSettings* ext = nullptr;  // nullptr: every extension off
    float nominal_frame_dt = 1.0f / 30.0f;
    const std::vector<ChainFilter>* filters = nullptr;  // nullptr: none
    const std::vector<RefBone>* ref_bones = nullptr;    // nullptr: none set
    const std::vector<X2Decl>* x2_decl = nullptr;       // nullptr: none
    const PhysRig* phys = nullptr;                      // PMX mode when active
    bool pmx_layers = false;  // PMX mode: bodies' automatic masks also carry the allowed PMX group bits
    bool v2_asset = false;          // a v2 asset keeps the assembly rules it was written with
    const std::vector<X2Link>* joint_links = nullptr;   // compact asset: the joint links in place of phys
};

// Context ---------------------------------------------------------------------------------
struct AssetChain {
    std::string root_name, preset;
    bool collision = true;
};
struct AssetCollider {
    std::string bone;
    V3 a, b;  // world rest points in authority metres
    double radius = 0.0;
    uint32_t zone = MIYURA_RIG_ZONE_LAYER_TORSO_LEG;
};

// Full-form asset in use: the bone table as the asset gives it (names, ids in order, host bones) and the rest
// geometry it records, so a re-export writes the same text; and the information get_asset_info reports.
struct AssetBone {
    std::string name;
    uint32_t host = 0;
    float rest[16] = {};
    float tail[3] = {};
};
struct AssetMigration {
    std::string from_schema, tool, date, report_digest;
    uint32_t from_profile = 0;
};
struct AssetState {
    std::vector<AssetBone> bones;
    uint32_t float_encoding = 0;  // 0 decimal_shortest, 1 hex_f32
    uint32_t created_abi[2] = {0, 0};
    uint32_t rig_abi[3] = {0, 0, 0};
    std::vector<AssetMigration> migrations;
    std::string edit_recipe;      // full form: editor.miyura_rig.recipe as read (the edit state), written back on re-export
    MiyuraRigAssetInfo info{};    // last asset loaded (struct_size 0: none)
};

struct Context {
    RuleSet rules;
    bool has_rules = false;
    PresetSet presets;
    bool has_presets = false;

    bool has_conv = false;
    HostConvention conv;
    bool has_skel = false;
    Skeleton skel;
    bool has_up = false;
    V3 up = v3(0.0, 1.0, 0.0);
    SkinData skin;
    bool classified = false;
    BodyFrame frame;

    bool has_chains = false;
    uint32_t discover_flags = 0;
    std::vector<ChainTopo> chains;
    Overrides ov;

    std::vector<AssetChain> asset_chains;
    std::vector<AssetCollider> asset_colliders;
    bool has_asset = false;
    bool asset_mode = false;  // the built model is a full v3 asset's (meaningful while built)
    AssetState asset;
    // Restored from a compact asset: the fitted colliders are kept (no skin to refit them; cleared with a new
    // skin or skeleton), and the PMX joint links stand in for the rigid bodies (cleared with the chains).
    bool fixed_colliders = false;
    bool fixed_joints = false;
    bool fixed_pmx_layers = false;
    std::vector<X2Link> fixed_joint_links;

    std::vector<Collider> colliders;
    struct ColliderOverride {
        int32_t bone_a = -1, bone_b = -1;
        uint32_t zone = 0, flags = 0;
        double radius = 0.0, margin = 0.0;  // authority units
    };
    std::vector<ColliderOverride> collider_ov;  // host overrides, applied on every build_model
    bool built = false;
    bool built_since_discovery = false;  // a build succeeded on these chains: load_presets rebuilds in place
    uint32_t build_flags = 0;
    BuiltModel model;

    ExtSettings ext;
    float nominal_frame_dt = 1.0f / 30.0f;
    std::vector<ChainFilter> chain_filters;
    std::vector<RefBone> ref_bones;   // reference bones
    std::vector<X2Decl> x2_decl;      // declared X2 links
    std::vector<NativePrim> prims;
    uint32_t next_prim_id = 1;
    PhysRig phys;
};

}  // namespace miyura_rig
