// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_ext_registry.h"

#include <algorithm>
#include <cstring>

#include "state/myr_instance.h"

namespace miyura {

namespace {

constexpr uint32_t kMaxBlockBytes = 16u * 1024u * 1024u;    // step 3
constexpr uint64_t kMaxStateBytes = 64ull * 1024u * 1024u;  // step 6

#if defined(MIYURA_ENABLE_TEST_FIXTURES)
constexpr bool kPublicBuild = false;
#else
constexpr bool kPublicBuild = true;
#endif

inline uint32_t rd32(const void* p) {
    uint32_t v;
    std::memcpy(&v, p, 4u);
    return v;
}

}  // namespace

// The built-in extensions (X2, X5, X12, X9 version 2), then in test builds the fixtures (ids 0xFFF0xxxx, all
// above the built-in ones, so the whole list stays ascending).
uint32_t ext_registry_count() {
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    return ext_builtin_count() + ext_fixture_count();
#else
    return ext_builtin_count();
#endif
}

const ExtDesc* ext_registry_entry(uint32_t i) {
    const uint32_t nb = ext_builtin_count();
    if (i < nb) return ext_builtin_entry(i);
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
    return ext_fixture_entry(i - nb);
#else
    return nullptr;
#endif
}

const ExtDesc* ext_find(uint32_t id, uint32_t version) {
    const uint32_t n = ext_registry_count();
    for (uint32_t i = 0; i < n; ++i) {
        const ExtDesc* d = ext_registry_entry(i);
        if (d->id == id && d->version == version) return d;
    }
    return nullptr;
}

const MiyuraExtensionInfo* ext_info_table(uint32_t* count) {
    // Built once (thread-safe static initialisation); the registry is fixed for the life of the library.
    static const std::vector<MiyuraExtensionInfo> table = [] {
        std::vector<MiyuraExtensionInfo> t;
        const uint32_t n = ext_registry_count();
        for (uint32_t i = 0; i < n; ++i) {
            const ExtDesc* d = ext_registry_entry(i);
            MiyuraExtensionInfo x{};
            x.id = d->id;
            x.version = d->version;
            x.profile_mask = d->profile_mask;
            x.state_class = d->state_class;
            x.flags = 0u;
            if (d->flags & kExtTestFixture) x.flags |= MIYURA_EXT_INFO_TEST_FIXTURE;
            if (d->hooks & (hook_bit(kHookBX1) | hook_bit(kHookBX2))) x.flags |= MIYURA_EXT_INFO_BARRIER;
            if (d->flags & kExtFrameBlocks) x.flags |= MIYURA_EXT_INFO_FRAME_BLOCKS;
            if (d->word_class_of) {
                x.flags |= MIYURA_EXT_INFO_HOT_PARAMS;  // every variable-size block so far has P words
            } else if (d->word_class && d->default_params) {
                for (uint32_t w = 0; w < d->default_bytes() / 4u; ++w)
                    if (ext_word_class(d->word_class, nullptr, nullptr, 0u, w) == 'P') x.flags |= MIYURA_EXT_INFO_HOT_PARAMS;
            } else if (d->word_class && std::strchr(d->word_class, 'P')) {
                x.flags |= MIYURA_EXT_INFO_HOT_PARAMS;
            }
            if (!d->default_params) x.flags |= MIYURA_EXT_INFO_PARAMS_REQUIRED;
            x.reserved0 = 0u;
            t.push_back(x);
        }
        return t;
    }();
    *count = static_cast<uint32_t>(table.size());
    return table.empty() ? nullptr : table.data();
}

MiyuraStatus check_extension_selection(const MiyuraExtensionSelect* sel, uint32_t count, ErrDetail* e) {
    if (count > 0u && !sel) {
        return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_EXTENSION, MYR_OFF(MiyuraCreateInfo, extensions));
    }
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t id = sel[i].id;
        bool bad = (id == 0u || id == 0xFFFFFFFFu);
        bad = bad || (id >= 0x1000u && id <= 0x7FFFFFFFu);
        bad = bad || (kPublicBuild && id >= 0x80000000u);
        bad = bad || (i > 0u && id <= sel[i - 1u].id);
        const ExtDesc* d = bad ? nullptr : ext_find(id, sel[i].version);
        bad = bad || d == nullptr;
        bad = bad || (d->profile_mask & (1u << MIYURA_PROFILE_VERSION_3)) == 0u;
        if (bad) {
            return efail(e, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, MIYURA_ERROR_NO_FIELD,
                         static_cast<int32_t>(i));
        }
    }
    return MIYURA_OK;
}

MiyuraStatus check_param_set(const MiyuraExtensionParamSet* set, const MiyuraExtensionSelect* sel, uint32_t count,
                             ErrDetail* e) {
    using PS = MiyuraExtensionParamSet;
    using PI = MiyuraExtensionParams;
    if (set->struct_size != sizeof(PS)) {
        return efail(e, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, MYR_OFF(PS, struct_size));
    }
    if (set->count > 0u && !set->items) {
        return efail(e, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_EXTENSION, MYR_OFF(PS, items));
    }
    if (set->count == 0u && set->items) {
        return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, MYR_OFF(PS, items));
    }
    for (uint32_t k = 0; k < set->count; ++k) {
        const PI& it = set->items[k];
        const int32_t ki = static_cast<int32_t>(k);
        auto fail = [&](MiyuraStatus st, uint32_t off) { return efail(e, st, MIYURA_STAGE_EXTENSION, off, ki); };
        if (it.struct_size != sizeof(PI)) return fail(MIYURA_ERR_STRUCT_SIZE, MYR_OFF(PI, struct_size));
        if (it.reserved0 != 0u) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(PI, reserved0));
        if (!it.params) return fail(MIYURA_ERR_INVALID_ARG, MYR_OFF(PI, params));
        if (it.params_bytes < 4u || rd32(it.params) != it.params_bytes) {
            return fail(MIYURA_ERR_STRUCT_SIZE, MYR_OFF(PI, params_bytes));
        }
        if (it.params_bytes > kMaxBlockBytes || (it.params_bytes & 3u) != 0u) {
            return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(PI, params_bytes));
        }
        if (k > 0u && it.id <= set->items[k - 1u].id) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(PI, id));
        bool selected = false;
        for (uint32_t i = 0; i < count && !selected; ++i) selected = sel[i].id == it.id;
        if (!selected) return fail(MIYURA_ERR_VALIDATION_FAILED, MYR_OFF(PI, id));
    }
    return MIYURA_OK;
}

MiyuraStatus check_ext_block_content(const Model& m, const ExtDesc* d, const uint8_t* blk, uint32_t bytes,
                                     uint32_t sel_index, ErrDetail* e) {
    ErrDetail local;
    MiyuraStatus st = MIYURA_OK;
    if (d->check_params) {
        st = d->check_params(m, blk, bytes, &local);
    } else if (!d->default_params || bytes != d->default_bytes()) {  // no rules: only the default's size is valid
        st = efail(&local, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_EXTENSION, 0u);
    }
    if (st != MIYURA_OK) {
        return efail(e, st, MIYURA_STAGE_EXTENSION, local.field_offset, static_cast<int32_t>(sel_index),
                     local.sub_index);
    }
    return MIYURA_OK;
}

MiyuraStatus resolve_ext_params(const Model& m, const MiyuraExtensionSelect* sel, uint32_t count,
                                const MiyuraExtensionParamSet* set, ExtBlockRef* out, ErrDetail* e) {
    for (uint32_t i = 0; i < count; ++i) {
        const ExtDesc* d = ext_find(sel[i].id, sel[i].version);
        ExtBlockRef& r = out[i];
        r.id = d->id;
        r.version = d->version;
        r.word_class = d->word_class;
        r.word_class_of = d->word_class_of;
        r.params = reinterpret_cast<const uint8_t*>(d->default_params);
        r.bytes = d->default_bytes();
        if (set) {
            for (uint32_t k = 0; k < set->count; ++k) {
                if (set->items[k].id != d->id) continue;
                r.params = static_cast<const uint8_t*>(set->items[k].params);
                r.bytes = set->items[k].params_bytes;
            }
        }
        if (!r.params) {  // "must be given" and not given
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, MIYURA_ERROR_NO_FIELD,
                         static_cast<int32_t>(i));
        }
        const MiyuraStatus st = check_ext_block_content(m, d, r.params, r.bytes, i, e);
        if (st != MIYURA_OK) return st;
    }
    for (uint32_t i = 0; i < count; ++i) {
        const ExtDesc* d = ext_find(sel[i].id, sel[i].version);
        if (d->state_class == MIYURA_EXT_STATE_NONE || !d->state_bytes) continue;
        if (static_cast<uint64_t>(d->state_bytes(m, out[i].params)) > kMaxStateBytes) {
            return efail(e, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, MIYURA_ERROR_NO_FIELD,
                         static_cast<int32_t>(i));
        }
    }
    return MIYURA_OK;
}

void ext_runtime_init(MiyuraInstance* inst, const ExtBlockRef* blocks, uint32_t count) {
    ExtRuntime& rt = inst->ext;
    const Model& m = inst->model;
    rt.slots.resize(count);
    size_t pwords = 0u, hwords = 0u, swords = 0u, nstats = 0u;
    for (uint32_t i = 0; i < count; ++i) {
        ExtSlot& s = rt.slots[i];
        s.d = ext_find(blocks[i].id, blocks[i].version);
        s.params_off = static_cast<uint32_t>(pwords * 4u);
        s.params_bytes = blocks[i].bytes;
        pwords += (blocks[i].bytes + 3u) / 4u;
        s.state_bytes = (s.d->state_class != MIYURA_EXT_STATE_NONE && s.d->state_bytes)
                            ? s.d->state_bytes(m, blocks[i].params)
                            : 0u;
        size_t& words = s.d->state_class == MIYURA_EXT_STATE_HISTORY ? hwords : swords;
        s.state_off = static_cast<uint32_t>(words * 4u);
        words += ((s.state_bytes + 7u) & ~7u) / 4u;
        s.stats_off = static_cast<uint32_t>(nstats);
        if (s.d->stats_scope != 0u) nstats += 1u + m.chain_count;
    }
    rt.stats.assign(nstats, ExtStats{});
    rt.stats_rollback.assign(nstats, ExtStats{});
    rt.params.assign(pwords, 0u);
    rt.hist.assign(hwords, 0u);
    rt.hist_rollback.assign(hwords, 0u);
    rt.scratch.assign(swords, 0u);
    for (uint32_t i = 0; i < count; ++i) {
        ExtSlot& s = rt.slots[i];
        std::memcpy(rt.param_ptr(s), blocks[i].params, blocks[i].bytes);
        if (s.d->state_class == MIYURA_EXT_STATE_HISTORY && s.d->state_init) {
            s.d->state_init(m, rt.param_ptr(s), rt.state_ptr(s), s.state_bytes);
        }
    }
    // per hook, the table rows first (in table order), then the other hooked extensions by ascending id
    for (uint32_t h = 0; h < kHookCount; ++h) {
        std::vector<uint16_t>& ord = rt.order[h];
        ord.clear();
        auto rows = [&](const uint32_t* table, uint32_t tn) {
            for (uint32_t t = 0; t < tn; ++t) {
                for (uint32_t i = 0; i < count; ++i) {
                    if (rt.slots[i].d->id == table[t] && (rt.slots[i].d->hooks & (1u << h)))
                        ord.push_back(static_cast<uint16_t>(i));
                }
            }
        };
        uint32_t tn = 0u;
        const uint32_t* table = ext_builtin_table(static_cast<ExtHook>(h), &tn);
        rows(table, tn);
#if defined(MIYURA_ENABLE_TEST_FIXTURES)
        table = ext_fixture_table(static_cast<ExtHook>(h), &tn);
        rows(table, tn);
#endif
        for (uint32_t i = 0; i < count; ++i) {
            if ((rt.slots[i].d->hooks & (1u << h)) == 0u) continue;
            if (std::find(ord.begin(), ord.end(), static_cast<uint16_t>(i)) == ord.end())
                ord.push_back(static_cast<uint16_t>(i));
        }
    }
    rt.barrier = rt.on(kHookBX1) || rt.on(kHookBX2);  // locked with the selection
    if (rt.barrier) rt.contacts.resize(m.chain_count);
    if (rt.on(kHookFJ)) {
        rt.trunc_root.assign(m.root_slot_count, 0u);
        rt.trunc_coll.assign(m.collider_count, 0u);
        rt.act_rehome.assign(static_cast<size_t>(m.chain_count) + m.sheet_count, 0u);
        rt.act_held.assign(static_cast<size_t>(m.chain_count) + m.sheet_count, 0u);
        rt.act_carry.assign(static_cast<size_t>(m.chain_count) + m.sheet_count, m4_identity());
        rt.act_col_carry.assign(m.sheet_col_attach.size(), m4_identity());
    }
}

// (simplified): container, then each block in order; the first failure is the result.
MiyuraStatus check_frame_ext(const MiyuraInstance* inst, const MiyuraFrameExtInput* x) {
    if (!x) return MIYURA_OK;
    if (x->struct_size != sizeof(MiyuraFrameExtInput)) return MIYURA_ERR_STRUCT_SIZE;
    if (x->block_count == 0u) return x->blocks ? MIYURA_ERR_VALIDATION_FAILED : MIYURA_OK;
    if (!x->blocks) return MIYURA_ERR_INVALID_ARG;
    const ExtRuntime& rt = inst->ext;
    uint32_t prev = 0u;
    for (uint32_t i = 0; i < x->block_count; ++i) {
        const MiyuraExtensionFrameBlock& b = x->blocks[i];
        if (b.struct_size != sizeof(MiyuraExtensionFrameBlock)) return MIYURA_ERR_STRUCT_SIZE;
        if (b.reserved0 != 0u) return MIYURA_ERR_VALIDATION_FAILED;
        if (!b.data) return MIYURA_ERR_INVALID_ARG;
        uint32_t w0 = 0u;
        if (b.data_bytes >= 4u) std::memcpy(&w0, b.data, 4u);
        if (b.data_bytes < 4u || w0 != b.data_bytes) return MIYURA_ERR_STRUCT_SIZE;
        if (b.data_bytes > kMaxBlockBytes || (b.data_bytes & 3u) != 0u) return MIYURA_ERR_VALIDATION_FAILED;
        if (i > 0u && b.id <= prev) return MIYURA_ERR_VALIDATION_FAILED;
        prev = b.id;
        const ExtSlot* s = nullptr;
        for (const ExtSlot& t : rt.slots)
            if (t.d->id == b.id) s = &t;
        if (!s || (s->d->flags & kExtFrameBlocks) == 0u || !s->d->check_block) return MIYURA_ERR_VALIDATION_FAILED;
        const MiyuraStatus st = s->d->check_block(inst->model, static_cast<const uint8_t*>(b.data), b.data_bytes, nullptr);
        if (st != MIYURA_OK) return st;
    }
    return MIYURA_OK;
}

void ext_blocks_bind(ExtRuntime& rt, const MiyuraFrameExtInput* x) {
    if (!x) return;
    for (uint32_t i = 0; i < x->block_count; ++i) {
        const MiyuraExtensionFrameBlock& b = x->blocks[i];
        for (ExtSlot& t : rt.slots) {
            if (t.d->id != b.id) continue;
            t.block = static_cast<const uint8_t*>(b.data);
            t.block_bytes = b.data_bytes;
        }
    }
}

void ext_blocks_clear(ExtRuntime& rt) {
    for (ExtSlot& t : rt.slots) {
        t.block = nullptr;
        t.block_bytes = 0u;
    }
}

void ext_runtime_blocks(const MiyuraInstance* inst, ExtBlockRef* out) {
    const ExtRuntime& rt = inst->ext;
    for (size_t i = 0; i < rt.slots.size(); ++i) {
        const ExtSlot& s = rt.slots[i];
        out[i].id = s.d->id;
        out[i].version = s.d->version;
        out[i].params = rt.param_ptr(s);
        out[i].bytes = s.params_bytes;
        out[i].word_class = s.d->word_class;
        out[i].word_class_of = s.d->word_class_of;
    }
}

}  // namespace miyura
