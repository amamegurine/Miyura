// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <utility>
#include <vector>

#include "common/myr_fpenv.h"
#include "common/myr_model.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_registry.h"
#include "runtime/myr_model_build.h"
#include "runtime/myr_update.h"
#include "state/myr_instance.h"
#include "state/myr_state_io.h"
#include "topo/myr_sheet_topo.h"

namespace miyura {

namespace {

struct UpdateWork {
    Model staging;                    // the instance's model structure, rebuilt in place
    SheetVirtualGrid grid;            // sized for the largest sheet
    std::vector<uint32_t> params;     // next extension parameter blocks (layout of ExtRuntime::params)
    std::vector<ExtBlockRef> blocks;  // one per selected extension
    std::vector<uint32_t> tc;         // the T / C words of the field stream, to locate a refused difference
};

void free_work(void* p) { delete static_cast<UpdateWork*>(p); }

// The listed blocks into w.params, after their content check (HU-02 step 7).
MiyuraStatus stage_ext_params(const MiyuraInstance* inst, const MiyuraExtensionParamSet* set, UpdateWork& w,
                              ErrDetail* e) {
    const ExtRuntime& rt = inst->ext;
    if (!rt.params.empty()) std::memcpy(w.params.data(), rt.params.data(), rt.params.size() * sizeof(uint32_t));
    if (!set) return MIYURA_OK;
    for (uint32_t k = 0; k < set->count; ++k) {
        const MiyuraExtensionParams& it = set->items[k];
        uint32_t i = 0u;
        while (rt.slots[i].d->id != it.id) ++i;  // check_param_set: every id is in the selection
        const ExtSlot& s = rt.slots[i];
        const MiyuraStatus st = check_ext_block_content(w.staging, s.d, static_cast<const uint8_t*>(it.params),
                                                        it.params_bytes, i, e);
        if (st != MIYURA_OK) return st;
    }
    return MIYURA_OK;
}

// HU-03 for the extensions: a listed block must have the current size and the same T and C words.
MiyuraStatus compare_ext_tc(const MiyuraInstance* inst, const MiyuraExtensionParamSet* set, UpdateWork& w,
                            ErrDetail* e) {
    if (!set) return MIYURA_OK;
    const ExtRuntime& rt = inst->ext;
    for (uint32_t i = 0; i < rt.slots.size(); ++i) {
        const ExtSlot& s = rt.slots[i];
        const MiyuraExtensionParams* it = nullptr;
        for (uint32_t k = 0; k < set->count; ++k)
            if (set->items[k].id == s.d->id) it = &set->items[k];
        if (!it) continue;
        if (it->params_bytes != s.params_bytes) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, 0u, static_cast<int32_t>(i));
        }
        const uint8_t* cur = rt.param_ptr(s);
        const uint8_t* nxt = static_cast<const uint8_t*>(it->params);
        for (uint32_t wd = 0; wd * 4u < s.params_bytes; ++wd) {
            const char c = ext_word_class(s.d->word_class, s.d->word_class_of, cur, s.params_bytes, wd);
            if (c == 'P') continue;
            if (std::memcmp(cur + 4u * wd, nxt + 4u * wd, 4u) != 0) {
                return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, 4u * wd, static_cast<int32_t>(i));
            }
        }
        std::memcpy(reinterpret_cast<uint8_t*>(w.params.data()) + s.params_off, nxt, s.params_bytes);
    }
    return MIYURA_OK;
}

// The effective blocks of the selection with the parameter words in `words` (the instance's, or the staged ones).
void blocks_over(const MiyuraInstance* inst, const uint32_t* words, ExtBlockRef* out) {
    const ExtRuntime& rt = inst->ext;
    for (size_t i = 0; i < rt.slots.size(); ++i) {
        const ExtSlot& s = rt.slots[i];
        out[i].id = s.d->id;
        out[i].version = s.d->version;
        out[i].params = reinterpret_cast<const uint8_t*>(words) + s.params_off;
        out[i].bytes = s.params_bytes;
        out[i].word_class = s.d->word_class;
        out[i].word_class_of = s.d->word_class_of;
    }
}

MiyuraStatus update_impl(MiyuraInstance* inst, const MiyuraModelDesc* desc, const MiyuraExtensionParamSet* params,
                         ErrDetail* e) {
    if (!inst || !desc) return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT);                     // 1
    if (is_frozen_handle(inst)) return efail(e, MIYURA_ERR_WRONG_PROFILE_FAMILY, MIYURA_STAGE_IDENTITY);  // 2
    MiyuraStatus st = validate_model_head(desc, e);                                                        // 3
    if (st != MIYURA_OK) return st;
    const uint32_t n_ext = static_cast<uint32_t>(inst->extensions.size());
    if (params) {                                                                                          // 4
        st = check_param_set(params, n_ext ? inst->extensions.data() : nullptr, n_ext, e);
        if (st != MIYURA_OK) return st;
    }
    if (!fp_env_ok()) return efail(e, MIYURA_ERR_INCOMPATIBLE_FP_ENV, MIYURA_STAGE_FP_ENV);               // 5
    st = validate_model_body(desc, e);                                                                     // 6
    if (st != MIYURA_OK) return st;
    // Counts that size the model first: a different structure is a T difference, and the staging copy only has
    // room for the instance's own structure.
    st = check_same_structure(inst->model, desc, e);
    if (st != MIYURA_OK) return st;
    UpdateWork& w = *static_cast<UpdateWork*>(inst->update_work);
    st = build_model_into(desc, w.staging, &w.grid, e);
    if (st != MIYURA_OK) return st;
    st = stage_ext_params(inst, params, w, e);                                                             // 7
    if (st != MIYURA_OK) return st;
    // 8: the model's T and C items (digests over the staged model and the current extension blocks), then the
    // extensions' T and C words
    DigestSet d;
    ExtBlockRef* blocks = n_ext ? w.blocks.data() : nullptr;
    if (n_ext) blocks_over(inst, inst->ext.params.data(), blocks);
    compute_digest_set(w.staging, inst->profile_version, inst->run_mode, inst->extensions.data(), n_ext, blocks, &d);
    if (std::memcmp(d.topology, inst->digests.topology, 32u) != 0 || std::memcmp(d.config, inst->digests.config, 32u) != 0) {
        // the first differing T / C item of the field stream, in descriptor terms
        TcWhere at{MIYURA_STAGE_MODEL, MIYURA_ERROR_NO_FIELD, -1, -1};
        uint32_t* buf = w.tc.empty() ? nullptr : w.tc.data();
        tc_record(inst->model, buf, w.tc.size());
        tc_first_diff(w.staging, buf, w.tc.size(), &at);
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, at.stage, at.field_offset, at.object_index, at.sub_index);
    }
    st = compare_ext_tc(inst, params, w, e);
    if (st != MIYURA_OK) return st;
    // 9: commit
    std::swap(inst->model, w.staging);
    ExtRuntime& rt = inst->ext;
    if (!rt.params.empty()) std::memcpy(rt.params.data(), w.params.data(), rt.params.size() * sizeof(uint32_t));
    if (n_ext) blocks_over(inst, rt.params.data(), blocks);
    compute_digest_set(inst->model, inst->profile_version, inst->run_mode, inst->extensions.data(), n_ext, blocks,
                       &inst->digests);
    return MIYURA_OK;
}

}  // namespace

void update_work_create(MiyuraInstance* inst) {
    UpdateWork* w = new UpdateWork;
    w->staging = inst->model;
    size_t rows = 0u, parts = 0u;
    for (const SheetParam& s : inst->model.sheets) {
        if (s.row_count > rows) rows = s.row_count;
        if (s.particle_count > parts) parts = s.particle_count;
    }
    w->grid.row_center.reserve(rows);
    w->grid.lp.reserve(parts);
    w->grid.area_acc.reserve(parts);
    w->params = inst->ext.params;
    w->tc.resize(tc_item_count(inst->model));
    w->blocks.resize(inst->extensions.size());
    inst->update_work = w;
    inst->update_work_free = free_work;
}

}  // namespace miyura

extern "C" {

MIYURA_API MiyuraStatus miyura_update_params(MiyuraInstance* inst, const MiyuraModelDesc* desc,
                                             const MiyuraExtensionParamSet* params, MiyuraErrorInfo* err) {
    miyura::ErrDetail d;
    const MiyuraStatus st = miyura::update_impl(inst, desc, params, &d);
    miyura::write_error_info(err, st, d);
    return st;
}

MIYURA_API MiyuraStatus miyura_query_instance_layout(const MiyuraInstance* inst, MiyuraInstanceLayout* out) {
    if (!inst || !out) return MIYURA_ERR_INVALID_ARG;
    if (miyura::is_frozen_handle(inst)) return MIYURA_ERR_WRONG_PROFILE_FAMILY;
    if (out->struct_size != sizeof(MiyuraInstanceLayout)) return MIYURA_ERR_STRUCT_SIZE;
    const miyura::Model& m = inst->model;
    MiyuraInstanceLayout L{};
    L.struct_size = sizeof L;
    L.flags = inst->ext.barrier ? MIYURA_LAYOUT_FLAG_PHASE_ORDER : 0u;
    L.chain_count = m.chain_count;
    L.chain_node_total = m.total_chain_nodes;
    L.sheet_count = m.sheet_count;
    L.sheet_bone_total = m.total_sheet_bones;
    L.sheet_particle_total = m.total_sheet_particles;
    L.sheet_surface_vertex_total = m.total_surface_mesh_particles;
    L.root_slot_count = m.root_slot_count;
    L.collider_slot_count = m.collider_slot_count;
    L.collider_count = m.collider_count;
    L.extension_count = static_cast<uint32_t>(inst->extensions.size());
    L.base_state_bytes = inst->layout.persistent_bytes;
    L.extension_area_bytes = miyura::snapshot_ext_area_bytes(inst);
    size_t snap = 0u;
    miyura::query_snapshot_size(inst, &snap);
    L.snapshot_bytes = snap;
    L.rollback_reserved_bytes = inst->rollback_bytes + inst->ext.hist_rollback.size() * sizeof(uint32_t);
    *out = L;
    return MIYURA_OK;
}

}  // extern "C"
