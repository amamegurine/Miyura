// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>

#include "miyura/miyura.h"
#include "state/myr_base_state.h"
#include "state/myr_instance.h"

namespace {

bool same_identity(const MiyuraInstance* a, const MiyuraInstance* b) {
    if (a->profile_version != b->profile_version || a->run_mode != b->run_mode) return false;
    if (a->extensions.size() != b->extensions.size()) return false;
    for (size_t i = 0; i < a->extensions.size(); ++i) {
        if (a->extensions[i].id != b->extensions[i].id ||
            a->extensions[i].version != b->extensions[i].version)
            return false;
    }
    return true;
}

void put(MiyuraStateCompare* out, uint32_t reason, uint32_t region, uint32_t element, uint64_t byte_offset) {
    out->equal = reason == MIYURA_COMPARE_SAME ? 1u : 0u;
    out->reason = reason;
    out->region = region;
    out->element_index = element;
    out->reserved0 = 0u;
    out->byte_offset = byte_offset;
}

}  // namespace

MIYURA_API MiyuraStatus miyura_compare_state(const MiyuraInstance* a, const MiyuraInstance* b,
                                             MiyuraStateCompare* out) {
    if (!a || !b || !out) return MIYURA_ERR_INVALID_ARG;
    if (miyura::is_frozen_handle(a) || miyura::is_frozen_handle(b)) return MIYURA_ERR_WRONG_PROFILE_FAMILY;
    if (out->struct_size != sizeof(MiyuraStateCompare)) return MIYURA_ERR_STRUCT_SIZE;

    if (!same_identity(a, b)) {
        put(out, MIYURA_COMPARE_IDENTITY, 0u, 0u, 0u);
        return MIYURA_OK;
    }
    if (std::memcmp(a->digests.topology, b->digests.topology, 32u) != 0) {
        put(out, MIYURA_COMPARE_TOPOLOGY, 0u, 0u, 0u);
        return MIYURA_OK;
    }
    if (std::memcmp(a->digests.config, b->digests.config, 32u) != 0) {
        put(out, MIYURA_COMPARE_CONFIG, 0u, 0u, 0u);
        return MIYURA_OK;
    }

    // Same topology: same base-state layout. Fields in address order, so the first differing field holds the first
    // differing byte; padding between fields is never read.
    miyura::BaseField f[miyura::kBaseFieldMax];
    const uint32_t nf = miyura::base_state_fields(a->model, a->layout, f);
    for (uint32_t i = 0; i < nf; ++i) {
        const size_t len = f[i].elem_bytes * f[i].count;
        const uint8_t* pa = a->block + f[i].offset;
        const uint8_t* pb = b->block + f[i].offset;
        if (len == 0u || std::memcmp(pa, pb, len) == 0) continue;
        size_t k = 0u;
        while (pa[k] == pb[k]) ++k;
        const uint32_t element = f[i].region == 1u ? 0u : static_cast<uint32_t>(k / f[i].elem_bytes);
        put(out, MIYURA_COMPARE_BASE_STATE, f[i].region, element, static_cast<uint64_t>(f[i].offset + k));
        return MIYURA_OK;
    }

    // Extension H-class state, in selection order: region = extension id, element = selection index, byte offset
    // inside that extension's state. S-class state is all zero between calls and is not compared.
    const miyura::ExtRuntime& ra = a->ext;
    const miyura::ExtRuntime& rb = b->ext;
    for (size_t i = 0; i < ra.slots.size(); ++i) {
        const miyura::ExtSlot& s = ra.slots[i];
        if (s.d->state_class != MIYURA_EXT_STATE_HISTORY || s.state_bytes == 0u) continue;
        const uint8_t* pa = reinterpret_cast<const uint8_t*>(ra.hist.data()) + s.state_off;
        const uint8_t* pb = reinterpret_cast<const uint8_t*>(rb.hist.data()) + rb.slots[i].state_off;
        const uint32_t nb = rb.slots[i].state_bytes;
        const uint32_t n = s.state_bytes < nb ? s.state_bytes : nb;
        if (nb == s.state_bytes && std::memcmp(pa, pb, n) == 0) continue;
        size_t k = 0u;
        while (k < n && pa[k] == pb[k]) ++k;
        put(out, MIYURA_COMPARE_EXTENSION_STATE, s.d->id, static_cast<uint32_t>(i), static_cast<uint64_t>(k));
        return MIYURA_OK;
    }
    put(out, MIYURA_COMPARE_SAME, 0u, 0u, 0u);
    return MIYURA_OK;
}
