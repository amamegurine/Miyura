// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>
#include <vector>

#include "common/myr_error.h"
#include "common/myr_model.h"
#include "common/myr_runtime_opts.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

struct StateView;
struct ExtRuntime;

// The 13 hook points of one frame, in execution order.
enum ExtHook : uint32_t {
    kHookFJ = 0u,  // frame: after the pause / skip decision and the substep split, before the first substep
    kHookSB,       // substep start: interpolation endpoints set, before the sheets
    kHookHA,       // per sheet, stage A: inertia factors set, before the carry
    kHookSM,       // after every sheet, before the first chain
    kHookCA,       // per chain, stage A: node 0 anchored, inertia factors set, before the carry
    kHookCP,       // per chain: after stage B (advance and length limits), before collision
    kHookBX1,      // barrier: every chain past CP, none collided yet (phase order only)
    kHookCC,       // per chain: after collision (sheet guard included), before stage E
    kHookBX2,      // barrier: every chain past CC, none constrained yet (phase order only)
    kHookCK,       // per chain: after the stage E constraint loop, before the velocity writeback
    kHookCV,       // per free node: after warmup damping, before the speed cap
    kHookSE,       // substep end
    kHookFC,       // frame: after the history commit, before the stats
    kHookCount
};
constexpr uint32_t hook_bit(ExtHook h) { return 1u << static_cast<uint32_t>(h); }
// Hooks reached once per instance (an extension may ask to be called once per chain there instead).
constexpr uint32_t kInstanceHooks = hook_bit(kHookFJ) | hook_bit(kHookSB) | hook_bit(kHookSM) | hook_bit(kHookBX1) |
                                    hook_bit(kHookBX2) | hook_bit(kHookSE) | hook_bit(kHookFC);
constexpr uint32_t kNoObject = 0xFFFFFFFFu;

// A plane a node was put on by a contact, for the strand solve: at most one per collider, and four per node like the contact
// set of the collision.
constexpr uint32_t kRodPlanes = 4u;
constexpr uint32_t kRodFromSheet = 0xFFFFFFFFu;  // RodPlane::from: a guarding sheet; else the index of the collider
constexpr uint32_t kRodFromExt = 0xFFFFFFFEu;    // or a hit an extension appended
struct RodPlane {
    V3 n;
    float off;  // dot(normal, the position the contact asked for)
    V3 vel;     // the surface's velocity there
    uint32_t from;
};

// What stage B of a chain with MIYURA_CHAIN_FLAG_MOVING_BODY keeps for the solve after its contacts (myr_chain_rod.cpp).
// Written for such chains only, and only read for them.
struct RodKeep {
    V3 before[MIYURA_MAX_NODES_PER_CHAIN];  // the last committed pose
    V3 start[MIYURA_MAX_NODES_PER_CHAIN];   // after stage A
    V3 y[MIYURA_MAX_NODES_PER_CHAIN];       // where the node would fly freely
    V3 acc[MIYURA_MAX_NODES_PER_CHAIN];
    V3 solved[MIYURA_MAX_NODES_PER_CHAIN];  // the first solve's result
    float stiffness_wet, damping_wet;       // wetness factors of the restoring rate and of the damping
    // What one collision look (collide_chain) found: the planes each node was put on, one per collider. A guarding sheet's
    // plane replaces them all: a node pinched between a collider and the sheet stays in front of the sheet.
    V3 came[MIYURA_MAX_NODES_PER_CHAIN];       // the position the look started from
    V3 seen_at[MIYURA_MAX_NODES_PER_CHAIN];    // and the one it left
    V3 seen_norm[MIYURA_MAX_NODES_PER_CHAIN];  // ChainContacts::norm as it left it: a later hit is an extension's
    uint8_t planes[MIYURA_MAX_NODES_PER_CHAIN];
    RodPlane plane[MIYURA_MAX_NODES_PER_CHAIN][kRodPlanes];
};
// Puts p among the `count` planes at `list`: in place of the one of the same surface, else behind the others, in place of the
// last one when there is no room. True when the surface is a new one.
inline bool rod_merge_plane(RodPlane* list, uint8_t& count, const RodPlane& p) {
    if (p.from == kRodFromSheet) {
        const bool first = count == 0u || list[0].from != kRodFromSheet;
        list[0] = p;
        count = 1u;
        return first;
    }
    if (count > 0u && list[0].from == kRodFromSheet) return false;
    for (uint32_t k = 0; k < count; ++k) {
        if (list[k].from == p.from) {
            list[k] = p;
            return false;
        }
    }
    if (count < kRodPlanes) ++count;
    list[count - 1u] = p;
    return true;
}

// Per-node contact records of one chain substep. Filled by collision; CC / CK / BX2 may append hits.
struct ChainContacts {
    uint8_t hit[MIYURA_MAX_NODES_PER_CHAIN];
    float fric[MIYURA_MAX_NODES_PER_CHAIN];
    V3 norm[MIYURA_MAX_NODES_PER_CHAIN];
    // MIYURA_CHAIN_FLAG_RELATIVE_CONTACT only: the velocity of the touched surface at the contact, and the shift stage A gave
    // the node (it follows the root by the inertia scales without that motion entering the node's velocity).
    V3 vel[MIYURA_MAX_NODES_PER_CHAIN];
    V3 carry[MIYURA_MAX_NODES_PER_CHAIN];
    RodKeep rod;
};
// An extra collision hit on node i, merged by the rule of the base contacts (friction takes the maximum, the normal
// and the surface velocity are the latest ones). Not counted in the 2.0 stats.
inline void ext_add_hit(ChainContacts& c, uint32_t i, V3 n, float mu, V3 vel = V3{0.0f, 0.0f, 0.0f}) {
    c.hit[i] = 1u;
    if (mu > c.fric[i]) c.fric[i] = mu;
    c.norm[i] = n;
    c.vel[i] = vel;
}
// Node i of chain c may be written by an extension: not the anchor, not pinned.
inline bool ext_node_free(const Model& m, uint32_t c, uint32_t i) {
    return i >= 1u && (m.node(c, i).flags & MIYURA_NODE_FLAG_PINNED) == 0u;
}

struct ExtSlot;

// Extension statistics (C-1, miyura_read_extension_stats): one 16-byte record per slot for the instance and one
// per chain, in the layout of the public Miyura*Stats records (four 32-bit words, the last the flags; bit 0 = a
// counter saturated; word 2 is a float maximum except for X5). Cleared when a reset / warmup / step begins except the
// words in ExtDesc::stats_keep, rolled back with the state on failure, never touched by warmup substeps, never read
// by the solver.
struct ExtStats {
    uint32_t w[3] = {0u, 0u, 0u};
    uint32_t flags = 0u;
};
constexpr uint32_t kStatsSaturated = 1u;
constexpr uint32_t kStatsInstance = 1u, kStatsChain = 2u;  // ExtDesc::stats_scope
inline void stats_add(ExtStats& s, uint32_t& counter, uint32_t n) {
    if (counter > 0xFFFFFFFFu - n) {
        counter = 0xFFFFFFFFu;
        s.flags |= kStatsSaturated;
    } else {
        counter += n;
    }
}
inline void stats_inc(ExtStats& s, uint32_t word, uint32_t n = 1u) { stats_add(s, s.w[word], n); }
// Word 2 as a float maximum (non-negative values only, so the bit order is the value order).
inline void stats_fmax(ExtStats& s, float v) {
    uint32_t b;
    std::memcpy(&b, &v, 4u);
    if (v > 0.0f && b > s.w[2]) s.w[2] = b;
}

// What a hook sees. Pointers that do not apply to the hook are null.
struct ExtCall {
    ExtHook hook = kHookFJ;
    const Model* m = nullptr;
    const StateView* S = nullptr;
    ExtRuntime* rt = nullptr;
    const ExtSlot* slot = nullptr;
    uint32_t object = kNoObject;  // chain (CA CP CC CK CV, per-chain calls) or sheet (HA) index
    uint32_t node = kNoObject;    // CV
    uint32_t substep = 0u, substeps = 0u;
    float h = 0.0f;
    bool warmup = false;
    bool warmup_first_half = false;
    bool first_sb = false;        // SB: the first SB of this call
    float* alpha_lin = nullptr;   // CA, HA
    float* alpha_ang = nullptr;
    bool* take_carry = nullptr;
    bool* own_carry = nullptr;  // CA: set when the carry is no longer described by alpha_lin / alpha_ang
    ChainContacts* contacts = nullptr;  // CC, CK: this chain's; BX2: indexed by chain
    V3* v = nullptr;                    // CV
    float v_cap = 0.0f;                 // CV
    const GroundParam* ground = nullptr;  // substep-level hooks: this call's effective ground
    const SurfaceMotion* surface = nullptr;  // substep-level hooks: collider motion of the substep
    float* proxy_len = nullptr;           // CK: a hem proxy for the stage E ground of this chain
    float* proxy_radius = nullptr;
};

// One registry entry. Parameter and frame blocks are flat: 32-bit little-endian members, the first one
// the block size in bytes.
constexpr uint32_t kExtFrameBlocks = 1u << 0;
constexpr uint32_t kExtTestFixture = 1u << 1;
struct ExtDesc {
    uint32_t id = 0u, version = 0u;
    uint32_t profile_mask = 0u;  // bit p: profile p
    uint32_t state_class = MIYURA_EXT_STATE_NONE;
    uint32_t flags = 0u;         // kExt*
    uint32_t hooks = 0u;         // hook_bit set
    uint32_t per_chain = 0u;     // instance hooks called once per chain
    const uint32_t* default_params = nullptr;  // nullptr: a block must be given
    // Field class of each 32-bit word of the block (T, C or P): word_class_of for a block with
    // inline arrays (called only on a block that passed check_params), else the string.
    const char* word_class = nullptr;
    uint32_t stats_scope = 0u;  // kStatsInstance / kStatsChain: what miyura_read_extension_stats serves
    uint32_t stats_keep = 0u;   // bit w: word w of every record survives the start of a call (session totals)
    char (*word_class_of)(const uint8_t* blk, uint32_t bytes, uint32_t w) = nullptr;
    MiyuraStatus (*check_params)(const Model& m, const uint8_t* blk, uint32_t bytes, ErrDetail* e) = nullptr;
    MiyuraStatus (*check_block)(const Model& m, const uint8_t* blk, uint32_t bytes, ErrDetail* e) = nullptr;
    uint32_t (*state_bytes)(const Model& m, const uint8_t* params) = nullptr;  // S / H: multiple of 4
    // H: initial content, written at creation and on every pose reset (first-frame reset, RESET_STATE, reset, warmup
    // of an uninitialized instance). Null: all zero bytes.
    void (*state_init)(const Model& m, const uint8_t* params, uint8_t* st, uint32_t bytes) = nullptr;
    // H: snapshot content check against the instance's parameter block (T fields match the snapshot's); returns the
    // offset of the first bad field or kNoObject.
    uint32_t (*state_check)(const uint8_t* params, const uint8_t* st, uint32_t bytes) = nullptr;
    // H: the float fields are finite (the check). Null: no float fields.
    bool (*state_finite)(const uint8_t* st, uint32_t bytes) = nullptr;
    void (*hook)(const ExtCall& c) = nullptr;
    uint32_t default_bytes() const { return default_params ? default_params[0] : 0u; }
};

// One selected extension of an instance.
struct ExtSlot {
    const ExtDesc* d = nullptr;
    uint32_t params_off = 0u, params_bytes = 0u;  // into ExtRuntime::params
    uint32_t state_off = 0u, state_bytes = 0u;    // into ExtRuntime::hist (H) or ::scratch (S)
    uint32_t stats_off = 0u;                      // into ExtRuntime::stats: instance record, then one per chain
    const uint8_t* block = nullptr;               // this call's frame block (regular frame only), else null
    uint32_t block_bytes = 0u;
};

// Per-instance extension runtime, allocated at creation (the hot paths never allocate).
struct ExtRuntime {
    std::vector<ExtSlot> slots;                  // selection order (ascending id)
    std::vector<uint32_t> params;                // effective parameter blocks, 4-byte aligned
    std::vector<uint16_t> order[kHookCount];     // slot indices per hook, in priority-table order
    std::vector<uint32_t> hist, hist_rollback;   // H-class state and its rollback copy
    std::vector<uint32_t> scratch;               // S-class state, all zero at every call boundary
    std::vector<ExtStats> stats, stats_rollback; // per slot with stats: 1 + chain_count records
    bool barrier = false;                        // phase order (some selected extension hooks BX1 or BX2)
    uint32_t sb_seen = 0u;                       // SB calls in the current call
    std::vector<ChainContacts> contacts;         // per chain, phase order only
    // FJ "truncate interpolation": per root slot and per collider, this frame only. trunc_any is false
    // outside the frame that set it.
    std::vector<uint8_t> trunc_root;
    std::vector<uint8_t> trunc_coll;
    bool trunc_any = false;
    // the FJ action record: per chain then per sheet, the re-home flag and the net rigid transform.
    // Valid from the FJ of a regular frame until the next reset / warmup / step begins (act_valid, read after the call
    // by white-box tests); hooks see it only within that call. Sized when FJ is selected.
    std::vector<uint8_t> act_rehome;
    std::vector<M4> act_carry;
    // Per chain then per sheet: an object with its MOVING_BODY flag whose body was cut at this frame's FJ. It was put
    // where the body is then, and does not travel during the frame (ObjectWorld).
    std::vector<uint8_t> act_held;
    std::vector<M4> act_col_carry;  // per real column of the column-attach sheets (Model::sheet_col_attach order)
    bool act_valid = false;

    bool any() const { return !slots.empty(); }
    bool on(ExtHook h) const { return !order[h].empty(); }
    uint8_t* param_ptr(const ExtSlot& s) { return reinterpret_cast<uint8_t*>(params.data()) + s.params_off; }
    const uint8_t* param_ptr(const ExtSlot& s) const {
        return reinterpret_cast<const uint8_t*>(params.data()) + s.params_off;
    }
    // The statistics record of chain c (kNoObject: the instance) of slot s; null for warmup calls and for slots
    // without statistics.
    ExtStats* stats_of(const ExtSlot& s, uint32_t c, bool warmup) {
        if (warmup || s.d->stats_scope == 0u) return nullptr;
        return &stats[s.stats_off + (c == kNoObject ? 0u : 1u + c)];
    }
    uint8_t* state_ptr(const ExtSlot& s) {
        uint32_t* base = s.d->state_class == MIYURA_EXT_STATE_HISTORY ? hist.data() : scratch.data();
        return reinterpret_cast<uint8_t*>(base) + s.state_off;
    }
};

// An ExtCall for a substep-level hook, filled from the solver options (warmup flags, substep, h).
inline ExtCall ext_call(ExtHook hook, const Model& m, const StateView& S, const StepRuntimeOpts& o, float h) {
    ExtCall c;
    c.hook = hook;
    c.m = &m;
    c.S = &S;
    c.substep = o.substep;
    c.substeps = o.substeps;
    c.h = h;
    c.warmup = o.is_warmup;
    c.warmup_first_half = o.warmup_extra_damp;
    c.ground = &o.ground;
    c.surface = &o.surface;
    return c;
}
// The hook test of every hook site: false (and nothing else evaluated) when the instance selects no extension.
inline bool ext_on(const StepRuntimeOpts& o, ExtHook h) { return o.ext != nullptr && o.ext->on(h); }

// Calls every extension on c.hook in table order (c.slot is set per call). Instance hooks honour the per-chain
// granularity. Callers check rt->on(hook) first, so an empty hook costs a test and nothing else.
void ext_dispatch(ExtRuntime* rt, ExtCall& c);

}  // namespace miyura
