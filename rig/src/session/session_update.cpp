// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <utility>

#include "build/build.h"
#include "session/session.h"

namespace miyura_rig {

namespace {

template <typename T>
bool same_sizes(const std::vector<std::vector<T>>& a, const std::vector<std::vector<T>>& b) {
    if (a.size() != b.size()) return false;
    for (size_t i = 0; i < a.size(); ++i)
        if (a[i].size() != b[i].size()) return false;
    return true;
}

template <typename T>
void copy_into(const std::vector<T>& src, std::vector<T>& dst) {  // equal sizes: no allocation
    std::copy(src.begin(), src.end(), dst.begin());
}

template <typename T>
void copy_into(const std::vector<std::vector<T>>& src, std::vector<std::vector<T>>& dst) {
    for (size_t i = 0; i < src.size(); ++i) std::copy(src[i].begin(), src[i].end(), dst[i].begin());
}

// Everything the core or the output mapping depends on structurally. Values are compared by the core (T / C items).
bool same_shape(const BuiltModel& a, const BuiltModel& b, bool with_ext) {
    if (a.chain_count != b.chain_count || a.sheet_count != b.sheet_count || a.bodies.size() != b.bodies.size() ||
        a.core_chains.size() != b.core_chains.size() || a.core_sheets.size() != b.core_sheets.size() ||
        a.core_colliders.size() != b.core_colliders.size() || a.root_slot_bone != b.root_slot_bone ||
        a.collider_slot_bone != b.collider_slot_bone || a.collider_slot_has_off != b.collider_slot_has_off ||
        a.collider_slot_off.size() != b.collider_slot_off.size() || a.out_rows.size() != b.out_rows.size() ||
        !same_sizes(a.core_nodes, b.core_nodes) || !same_sizes(a.sheet_rest, b.sheet_rest) ||
        !same_sizes(a.sheet_node_flags, b.sheet_node_flags) || !same_sizes(a.sheet_col_attach, b.sheet_col_attach) ||
        (with_ext && a.ext.size() != b.ext.size()))
        return false;
    for (size_t i = 0; i < a.bodies.size(); ++i)
        if (a.bodies[i].overrides.size() != b.bodies[i].overrides.size()) return false;
    for (size_t i = 0; i < a.out_rows.size(); ++i)
        if (a.out_rows[i].bone != b.out_rows[i].bone) return false;
    for (size_t i = 0; with_ext && i < a.ext.size(); ++i)
        if (a.ext[i].id != b.ext[i].id || a.ext[i].version != b.ext[i].version ||
            a.ext[i].words.size() != b.ext[i].words.size())
            return false;
    return true;
}

}  // namespace

bool session_update_params(MiyuraRigSession& s, const Context& c, Error& err) {
    if (!c.built || c.asset_mode || !s.updatable) return session_fail(err, CODE_WRONG_STATE, OBJ_MODEL);
    const BuiltModel& src = c.model;
    BuiltModel& dst = s.staging;
    const bool with_ext = s.build_ext;  // a session without the build's selection keeps running without extensions
    if (!same_shape(src, s.model, with_ext) || !same_shape(src, dst, with_ext))
        return session_fail(err, CODE_WRONG_STATE, OBJ_MODEL);

    copy_into(src.core_chains, dst.core_chains);
    copy_into(src.core_nodes, dst.core_nodes);
    copy_into(src.core_sheets, dst.core_sheets);
    copy_into(src.sheet_rest, dst.sheet_rest);
    copy_into(src.sheet_node_flags, dst.sheet_node_flags);
    copy_into(src.sheet_col_attach, dst.sheet_col_attach);
    copy_into(src.core_colliders, dst.core_colliders);
    copy_into(src.collider_slot_off, dst.collider_slot_off);
    copy_into(src.out_rows, dst.out_rows);
    for (size_t i = 0; i < src.bodies.size(); ++i) copy_into(src.bodies[i].overrides, dst.bodies[i].overrides);
    for (size_t i = 0; with_ext && i < src.ext.size(); ++i) copy_into(src.ext[i].words, dst.ext[i].words);
    if (with_ext && !src.chain_ext_mask.empty() && src.chain_ext_mask.size() == dst.chain_ext_mask.size())
        copy_into(src.chain_ext_mask, dst.chain_ext_mask);
    rebind_model(dst);
    // Session config again, as at creation, so the C-class values match.
    for (MiyuraChainDesc& d : dst.core_chains) {
        d.root_linear_inertia_scale *= s.cfg.root_linear_inertia_scale;
        d.root_angular_inertia_scale *= s.cfg.root_angular_inertia_scale;
    }
    for (MiyuraSheetDesc& d : dst.core_sheets) {
        d.root_linear_inertia_scale *= s.cfg.root_linear_inertia_scale;
        d.root_angular_inertia_scale *= s.cfg.root_angular_inertia_scale;
    }
    MiyuraModelDesc desc;
    fill_model_desc(dst, s.cfg.initial_warmup_steps, &s.tc, desc);
    MiyuraExtensionSelect sel[kRigExtCount];
    MiyuraExtensionParams items[kRigExtCount];
    ext_param_items(dst, sel, items);
    MiyuraExtensionParamSet set{};
    set.struct_size = sizeof set;
    set.count = static_cast<uint32_t>(dst.ext.size());
    set.items = items;
    const MiyuraStatus st = miyura_update_params(s.inst, &desc, set.count ? &set : nullptr, nullptr);
    if (st != MIYURA_OK) {
        // VALIDATION_FAILED after the rig's own build checks means a T / C item differs: re-create the session.
        session_fail(err, st == MIYURA_ERR_VALIDATION_FAILED ? CODE_WRONG_STATE : core_detail_code(st, CODE_CORE_REJECTED),
                     OBJ_MODEL);
        err.core_status = static_cast<int32_t>(st);
        return false;
    }
    std::swap(s.model, s.staging);
    fill_model_desc(s.model, s.cfg.initial_warmup_steps, &s.tc, s.desc);
    nest_activate(s);
    return true;
}

}  // namespace miyura_rig
