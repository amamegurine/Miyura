// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

#include "api/abi_util.h"
#include "session/session.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

bool core_offers(uint32_t id, uint32_t version) {
    MiyuraCapabilities cap{};
    cap.struct_size = sizeof cap;
    if (miyura_query_capabilities(&cap) != MIYURA_OK || !cap.extensions) return false;
    for (uint32_t i = 0; i < cap.extension_count; ++i)
        if (cap.extensions[i].id == id && cap.extensions[i].version == version &&
            (cap.extensions[i].profile_mask & (1u << MIYURA_PROFILE_VERSION_3)) != 0u)
            return true;
    return false;
}

template <typename T>
MiyuraRigStatus copy_ids(const std::vector<T>& ext, uint32_t* out, size_t cap, size_t* needed) {
    if (!needed) return MIYURA_RIG_ERR_NULL_POINTER;
    *needed = ext.size();
    if (ext.empty()) return MIYURA_RIG_OK;
    if (!out || cap < ext.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < ext.size(); ++i) out[i] = ext[i].id;
    return MIYURA_RIG_OK;
}

}  // namespace

extern "C" {

MIYURA_RIG_API uint32_t miyura_rig_extension_count(void) { return kRigExtCount; }

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_info(uint32_t index, MiyuraRigExtensionInfo* out) {
    if (!out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigExtensionInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (index >= kRigExtCount) return MIYURA_RIG_ERR_NOT_FOUND;
    const ExtDef& d = ext_def(index);
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigExtensionInfo);
    out->extension_id = d.id;
    out->version = d.version;
    out->implemented = core_offers(d.id, d.version) ? 1u : 0u;
    out->field_count = d.chain_field_count + d.inst_field_count;
    copy_cstr(out->key, sizeof(out->key), d.key);
    out->rule_version = d.rule_version;
    out->default_mode = d.default_mode;
    out->stats_bytes = d.stats_bytes;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_mode(MiyuraRigContext* ctx, uint32_t extension_id, uint32_t mode,
                                                             MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    const int32_t e = ext_index_of_id(extension_id);
    if (e < 0) return report_code(err, CODE_EXTENSION_SELECTION);
    if (mode > MIYURA_RIG_EXT_MODE_ON) {
        fill_code(err, CODE_BAD_ENUM);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    ctx->c.ext.mode[e] = mode;
    ctx->c.built = false;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_mode(const MiyuraRigContext* ctx, uint32_t extension_id,
                                                             uint32_t* out_requested, uint32_t* out_effective) {
    if (!ctx || !out_requested || !out_effective) return MIYURA_RIG_ERR_NULL_POINTER;
    const int32_t e = ext_index_of_id(extension_id);
    if (e < 0) return MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION;
    *out_requested = ctx->c.ext.mode[e];
    *out_effective = 0u;
    if (ctx->c.built)
        for (const BuiltModel::ExtBlock& b : ctx->c.model.ext)
            if (b.id == extension_id) *out_effective = 1u;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_param(MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, const float* values,
                                                              uint32_t count, MiyuraRigError* err) {
    if (!ctx || !name || !values) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    const int32_t e = ext_index_of_id(extension_id);
    if (e < 0) return report_code(err, CODE_EXTENSION_SELECTION);
    const ExtDef& d = ext_def(static_cast<uint32_t>(e));
    const int32_t f = ext_field_index(d.inst_fields, d.inst_field_count, std::string(name, name_len));
    if (f < 0) return report_code(err, CODE_NOT_FOUND);
    const ExtField& fd = d.inst_fields[f];
    if (count != 1u || !ext_value_ok(fd, values[0])) {
        fill_code(err, CODE_OUT_OF_RANGE);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    ctx->c.ext.inst_set[e] |= 1u << f;
    ctx->c.ext.inst_val[e][f] = ext_encode(fd, values[0]);
    ctx->c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_param(const MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, float* out,
                                                              uint32_t cap, uint32_t* out_count) {
    if (!ctx || !name || !out_count) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const int32_t e = ext_index_of_id(extension_id);
    if (e < 0) return MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION;
    const ExtDef& d = ext_def(static_cast<uint32_t>(e));
    const int32_t f = ext_field_index(d.inst_fields, d.inst_field_count, std::string(name, name_len));
    if (f < 0) return MIYURA_RIG_ERR_NOT_FOUND;
    *out_count = 1u;
    if (!out || cap < 1u) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    const ExtField& fd = d.inst_fields[f];
    out[0] = (ctx->c.ext.inst_set[e] & (1u << f)) ? ext_decode(fd, ctx->c.ext.inst_val[e][f]) : fd.def;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model_extensions(const MiyuraRigContext* ctx, uint32_t* out, size_t cap,
                                                               size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!ctx->c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    return copy_ids(ctx->c.model.ext, out, cap, needed);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_extensions(const MiyuraRigSession* sess, uint32_t* out, size_t cap,
                                                                 size_t* needed) {
    if (!sess || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    return copy_ids(sess->model.ext, out, cap, needed);
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_category(const MiyuraRigContext* ctx, uint32_t index,
                                                              uint32_t* out_category) {
    if (!ctx || !out_category) return MIYURA_RIG_ERR_NULL_POINTER;
    if (index >= ctx->c.presets.presets.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    *out_category = ctx->c.presets.presets[index].category;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_build_info(const MiyuraRigContext* ctx, uint32_t chain,
                                                               MiyuraRigChainBuildInfo* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigChainBuildInfo)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const ChainTopo& t = c.chains[chain];
    const std::vector<Preset>& ps = c.presets.presets;
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigChainBuildInfo);
    out->chain = chain;
    out->core_chain_index = -1;
    out->requested_preset = t.preset_index;
    out->effective_preset = -1;
    if (t.preset_index >= 0 && static_cast<size_t>(t.preset_index) < ps.size())
        out->requested_solver = ps[static_cast<size_t>(t.preset_index)].solver_kind;
    out->group_id = -1;
    out->group_column = -1;
    out->x5_reference_bone = -1;
    out->sheet_index = -1;
    if (!c.built) return MIYURA_RIG_OK;
    const BuiltModel& m = c.model;
    out->retreat_reason = t.retreat_reason;
    out->group_id = t.group_id;
    out->group_column = t.group_column;
    out->group_flags = t.group_flags;
    out->effective_preset = t.effective_preset;
    out->core_chain_index = t.core_chain_index;
    out->sheet_index = t.sheet_index;
    const BuiltBody* b = nullptr;
    if (t.core_chain_index >= 0 && static_cast<uint32_t>(t.core_chain_index) < m.chain_count) {
        b = &m.bodies[static_cast<size_t>(t.core_chain_index)];
        if (static_cast<size_t>(t.core_chain_index) < m.chain_ext_mask.size())
            out->extension_mask = m.chain_ext_mask[static_cast<size_t>(t.core_chain_index)];
        // the X5 reference in effect: the chain's own bone or the suggestion its preset blends in
        if (static_cast<size_t>(t.core_chain_index) < m.x5_ref_slot.size()) {
            const int32_t slot = m.x5_ref_slot[static_cast<size_t>(t.core_chain_index)];
            if (slot >= 0 && static_cast<size_t>(slot) < m.root_slot_bone.size())
                out->x5_reference_bone = static_cast<int32_t>(m.root_slot_bone[static_cast<size_t>(slot)]);
        }
    } else if (t.sheet_index >= 0 && static_cast<uint32_t>(t.sheet_index) < m.sheet_count) {
        b = &m.bodies[m.chain_count + static_cast<size_t>(t.sheet_index)];
    }
    if (b) {
        out->effective_solver = b->solver_kind;
        out->effective_layer_mask = b->layer_mask;
        for (const Collider& k : m.colliders)
            if ((k.zone & b->layer_mask) != 0u && k.source < 32u) out->collider_sources |= 1u << k.source;
    }
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_filter_ex(MiyuraRigContext* ctx, uint32_t chain,
                                                              const MiyuraRigChainFilter* filter) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    Context& c = ctx->c;
    if (filter && filter->struct_size != sizeof(MiyuraRigChainFilter)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const ChainTopo& t = c.chains[chain];
    if (filter) {
        const uint32_t known = MIYURA_RIG_CHAIN_FILTER_LAYER_MASK | MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE;
        if ((filter->flags & ~known) != 0u || filter->reserved0 != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        if (filter->flags & MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE) {
            // sheet columns: node exclusion goes through collider overrides by node, not through this filter
            const std::vector<Preset>& ps = c.presets.presets;
            const bool cloth = t.preset_index >= 0 && static_cast<size_t>(t.preset_index) < ps.size() &&
                               (ps[static_cast<size_t>(t.preset_index)].solver_kind == MIYURA_RIG_SOLVER_CLOTH_CLOSED_RING ||
                                ps[static_cast<size_t>(t.preset_index)].solver_kind == MIYURA_RIG_SOLVER_CLOTH_OPEN_SHEET);
            if (cloth || t.sheet_index >= 0) return MIYURA_RIG_ERR_UNSUPPORTED;
        }
    }
    const std::string& root = c.skel.bones[t.bones[0]].name;
    std::vector<ChainFilter>& v = c.chain_filters;
    for (size_t i = v.size(); i-- > 0;)
        if (v[i].root == root) v.erase(v.begin() + static_cast<std::ptrdiff_t>(i));
    if (filter && filter->flags != 0u) {
        ChainFilter f;
        f.root = root;
        f.flags = filter->flags;
        f.layer_mask = (filter->flags & MIYURA_RIG_CHAIN_FILTER_LAYER_MASK) ? filter->layer_mask : 0u;
        f.exclude = (filter->flags & MIYURA_RIG_CHAIN_FILTER_NODE_EXCLUDE) ? filter->node_exclude_mask : 0ULL;
        v.push_back(std::move(f));
    }
    c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_filter_ex(const MiyuraRigContext* ctx, uint32_t chain,
                                                              MiyuraRigChainFilter* out) {
    if (!ctx || !out) return MIYURA_RIG_ERR_NULL_POINTER;
    if (out->struct_size != sizeof(MiyuraRigChainFilter)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    const Context& c = ctx->c;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    if (chain >= c.chains.size()) return MIYURA_RIG_ERR_NOT_FOUND;
    const ChainTopo& t = c.chains[chain];
    std::memset(out, 0, sizeof(*out));
    out->struct_size = sizeof(MiyuraRigChainFilter);
    if (c.built && t.sheet_index >= 0 && static_cast<uint32_t>(t.sheet_index) < c.model.sheet_count) {
        // a built sheet column reads back the sheet's effective values
        const BuiltModel& m = c.model;
        const BuiltBody& b = m.bodies[m.chain_count + static_cast<size_t>(t.sheet_index)];
        bool any = false;
        for (uint32_t ci : b.src_chains)
            if (const ChainFilter* f = find_chain_filter(c.chain_filters, c.skel.bones[c.chains[ci].bones[0]].name))
                any = any || (f->flags & MIYURA_RIG_CHAIN_FILTER_LAYER_MASK) != 0u;
        if (any) {
            out->flags = MIYURA_RIG_CHAIN_FILTER_LAYER_MASK;
            out->layer_mask = b.layer_mask;
        }
        return MIYURA_RIG_OK;
    }
    if (const ChainFilter* f = find_chain_filter(c.chain_filters, c.skel.bones[t.bones[0]].name)) {
        out->flags = f->flags;
        out->layer_mask = f->layer_mask;
        out->node_exclude_mask = f->exclude;
    }
    return MIYURA_RIG_OK;
}

extern "C++" {  // this file's API sits in an extern "C" block
namespace {

bool x2_values_ok(float k, float rho) {
    return std::isfinite(k) && !std::signbit(k) && k <= 1.0f && std::isfinite(rho) && rho >= 1.0f && rho <= 1000.0f;
}
bool x2_opts(const MiyuraRigX2SuggestOptions* o, float& k, float& rho, uint32_t& flags) {
    k = ext_def(0u).chain_fields[0].def;  // registry index 0 = X2: the same defaults as the automatic links
    rho = ext_def(0u).chain_fields[1].def;
    flags = 0u;
    if (!o) return true;
    if (o->struct_size != sizeof(MiyuraRigX2SuggestOptions)) return false;
    k = o->stiffness;
    rho = o->max_stretch_ratio;
    flags = o->flags;
    return x2_values_ok(k, rho);
}
const std::string& root_name(const Context& c, uint32_t chain) { return c.skel.bones[c.chains[chain].bones[0]].name; }
// Declarations from links in discovery indices (already checked).
void store_decl(Context& c, std::vector<X2Link> v) {
    sort_x2_links(v);
    std::vector<X2Decl> d;
    for (const X2Link& l : v) {
        X2Decl x;
        x.root_a = root_name(c, l.a);
        x.root_b = root_name(c, l.b);
        x.first = l.first;
        x.n = l.n;
        x.k = l.k;
        x.rho = l.rho;
        d.push_back(std::move(x));
    }
    c.x2_decl.swap(d);
    c.built = false;
}
template <class T>
MiyuraRigStatus two_step(const std::vector<T>& v, T* out, size_t cap, size_t* needed) {
    *needed = v.size();
    if (v.empty()) return MIYURA_RIG_OK;
    if (!out || cap < v.size()) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t i = 0; i < v.size(); ++i) out[i] = v[i];
    return MIYURA_RIG_OK;
}
MiyuraRigX2Link to_abi(const X2Link& l) {
    MiyuraRigX2Link o{};
    o.chain_a = l.a;
    o.chain_b = l.b;
    o.first_depth = l.first;
    o.pair_count = l.n;
    o.stiffness = l.k;
    o.max_stretch_ratio = l.rho;
    return o;
}

}  // namespace
}  // extern "C++"

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_x2_links(MiyuraRigContext* ctx, const MiyuraRigX2Link* links, uint32_t count,
                                                        MiyuraRigError* err) {
    if (!ctx || (!links && count)) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!c.has_chains) return report_code(err, CODE_WRONG_STATE);
    if (count > 4096u) return report_code(err, CODE_LIMIT_EXCEEDED);
    std::vector<X2Link> v;
    for (uint32_t i = 0; i < count; ++i) {
        const MiyuraRigX2Link& l = links[i];
        uint32_t code = CODE_NONE;
        if (l.chain_a >= c.chains.size() || l.chain_b >= c.chains.size() || l.chain_a == l.chain_b) code = CODE_BAD_INDEX;
        else if (l.first_depth < 1u || l.pair_count < 1u) code = CODE_OUT_OF_RANGE;
        else if (!x2_values_ok(l.stiffness, l.max_stretch_ratio)) code = CODE_OUT_OF_RANGE;
        if (code != CODE_NONE) {
            fill_code(err, code);
            if (err) err->object_index = static_cast<int32_t>(i);
            return MIYURA_RIG_ERR_INVALID_ARGUMENT;
        }
        X2Link x;
        x.a = std::min(l.chain_a, l.chain_b);
        x.b = std::max(l.chain_a, l.chain_b);
        x.first = l.first_depth;
        x.n = l.pair_count;
        x.k = l.stiffness;
        x.rho = l.max_stretch_ratio;
        v.push_back(x);
    }
    store_decl(c, std::move(v));
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_links(const MiyuraRigContext* ctx, MiyuraRigX2Link* out, size_t cap,
                                                        size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    std::vector<MiyuraRigX2Link> v;
    if (c.has_chains) {
        auto find = [&](const std::string& root) -> int32_t {
            for (size_t k = 0; k < c.chains.size(); ++k)
                if (root_name(c, static_cast<uint32_t>(k)) == root) return static_cast<int32_t>(k);
            return -1;
        };
        std::vector<X2Link> r;
        for (const X2Decl& d : c.x2_decl) {
            const int32_t a = find(d.root_a), b = find(d.root_b);
            if (a < 0 || b < 0 || a == b) continue;
            X2Link l;
            l.a = static_cast<uint32_t>(std::min(a, b));
            l.b = static_cast<uint32_t>(std::max(a, b));
            l.first = d.first;
            l.n = d.n;
            l.k = d.k;
            l.rho = d.rho;
            r.push_back(l);
        }
        sort_x2_links(r);
        for (const X2Link& l : r) v.push_back(to_abi(l));
    }
    return two_step(v, out, cap, needed);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_x2_links(const MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                                            MiyuraRigX2Link* out, size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    float k, rho;
    uint32_t flags;
    if (!x2_opts(opts, k, rho, flags)) return opts && opts->struct_size != sizeof(MiyuraRigX2SuggestOptions)
                                                   ? MIYURA_RIG_ERR_INVALID_STRUCT_SIZE
                                                   : MIYURA_RIG_ERR_INVALID_ARGUMENT;
    if ((flags & ~3u) != 0u) return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    if (!c.has_chains) return MIYURA_RIG_ERR_WRONG_STATE;
    std::vector<X2Link> r;
    suggest_x2_links(c.skel, c.chains, (flags & MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP) != 0u,
                     (flags & MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE) != 0u, k, rho, r);
    std::vector<MiyuraRigX2Link> v;
    for (const X2Link& l : r) v.push_back(to_abi(l));
    return two_step(v, out, cap, needed);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_rest_distances(const MiyuraRigContext* ctx, float* out, size_t cap,
                                                                 size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    if (!c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    bool on = false;
    for (const BuiltModel::ExtBlock& b : c.model.ext) on = on || b.id == 2u;
    if (!on) {
        *needed = 0;
        return MIYURA_RIG_OK;
    }
    return two_step(c.model.x2_rest, out, cap, needed);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_effective_links(const MiyuraRigContext* ctx, MiyuraRigX2EffectiveLink* out,
                                                                  size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    if (!c.built) return MIYURA_RIG_ERR_WRONG_STATE;
    bool on = false;
    for (const BuiltModel::ExtBlock& b : c.model.ext) on = on || b.id == 2u;
    std::vector<MiyuraRigX2EffectiveLink> v;
    if (on)
        for (const BuiltModel::X2Eff& x : c.model.x2_links) {
            MiyuraRigX2EffectiveLink e{};
            e.link = to_abi(x.link);
            e.source = x.source;
            v.push_back(e);
        }
    return two_step(v, out, cap, needed);
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_physics_rig_auto_x2(MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                                              uint32_t iteration_count, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    float k, rho;
    uint32_t flags;
    if (opts && opts->struct_size != sizeof(MiyuraRigX2SuggestOptions)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    if (!x2_opts(opts, k, rho, flags) || iteration_count < 1u || iteration_count > 16u) {
        fill_code(err, CODE_OUT_OF_RANGE);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    if (!c.phys.active || !c.has_chains) return report_code(err, CODE_WRONG_STATE);
    std::vector<X2Link> v;
    joint_x2_links(c.phys, c.skel, c.chains, k, rho, v);
    store_decl(c, std::move(v));
    const ExtField& it = ext_def(0).inst_fields[0];  // X2 iteration_count
    c.ext.inst_set[0] |= 1u;
    c.ext.inst_val[0][0] = ext_encode(it, static_cast<float>(iteration_count));
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_reference_bones(MiyuraRigContext* ctx, const int32_t* bones,
                                                                    uint32_t count, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    RIG_TRY
    clear_error(err);
    Context& c = ctx->c;
    if (!bones) {
        if (count != 0u) return MIYURA_RIG_ERR_NULL_POINTER;
        c.ref_bones.clear();
        c.built = false;
        return MIYURA_RIG_OK;
    }
    if (!c.has_chains) return report_code(err, CODE_WRONG_STATE);
    if (count != c.chains.size()) return report_code(err, CODE_BAD_INDEX);
    const size_t nb = c.skel.bones.size();
    for (uint32_t k = 0; k < count; ++k)
        if (bones[k] < -1 || (bones[k] >= 0 && static_cast<size_t>(bones[k]) >= nb)) {
            const MiyuraRigStatus st = report_code(err, CODE_BAD_BONE_INDEX);
            if (err) err->chain_index = static_cast<int32_t>(k);
            return st;
        }
    std::vector<RefBone> v;
    for (uint32_t k = 0; k < count; ++k) {
        if (bones[k] < 0) continue;
        RefBone r;
        r.root = c.skel.bones[c.chains[k].bones[0]].name;
        r.bone = bones[k];
        v.push_back(std::move(r));
    }
    c.ref_bones.swap(v);
    c.built = false;
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                    size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    const size_t n = c.has_chains ? c.chains.size() : 0u;
    *needed = n;
    if (n == 0u) return MIYURA_RIG_OK;
    if (!out || cap < n) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    for (size_t k = 0; k < n; ++k) out[k] = find_ref_bone(c.ref_bones, c.skel.bones[c.chains[k].bones[0]].name);
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                        size_t cap, size_t* needed) {
    if (!ctx || !needed) return MIYURA_RIG_ERR_NULL_POINTER;
    RIG_TRY
    const Context& c = ctx->c;
    const size_t n = c.has_chains ? c.chains.size() : 0u;
    *needed = n;
    if (n == 0u) return MIYURA_RIG_OK;
    if (!out || cap < n) return MIYURA_RIG_ERR_BUFFER_TOO_SMALL;
    std::vector<int32_t> v;
    suggest_reference_bones(c.skel, c.frame, c.chains, v);
    for (size_t k = 0; k < n; ++k) out[k] = v[k];
    return MIYURA_RIG_OK;
    RIG_CATCH
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_nominal_frame_dt(MiyuraRigContext* ctx, float dt_seconds, MiyuraRigError* err) {
    if (!ctx) return MIYURA_RIG_ERR_NULL_POINTER;
    if (!err_ok(err)) return MIYURA_RIG_ERR_INVALID_STRUCT_SIZE;
    clear_error(err);
    if (!std::isfinite(dt_seconds) || !(dt_seconds > 0.0f) || dt_seconds > 1.0f) {
        fill_code(err, CODE_OUT_OF_RANGE);
        return MIYURA_RIG_ERR_INVALID_ARGUMENT;
    }
    ctx->c.nominal_frame_dt = dt_seconds;
    ctx->c.built = false;
    return MIYURA_RIG_OK;
}

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_nominal_frame_dt(const MiyuraRigContext* ctx, float* out_dt_seconds) {
    if (!ctx || !out_dt_seconds) return MIYURA_RIG_ERR_NULL_POINTER;
    *out_dt_seconds = ctx->c.nominal_frame_dt;
    return MIYURA_RIG_OK;
}

}  // extern "C"
