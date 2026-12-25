// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "state/myr_ext.h"

namespace miyura {

void ext_dispatch(ExtRuntime* rt, ExtCall& c) {
    c.rt = rt;
    const bool inst_hook = (kInstanceHooks & hook_bit(c.hook)) != 0u;
    for (const uint16_t si : rt->order[c.hook]) {
        const ExtSlot& s = rt->slots[si];
        c.slot = &s;
        if (inst_hook && (s.d->per_chain & hook_bit(c.hook)) != 0u) {
            // one extension completes all its per-chain calls before the next one starts
            for (uint32_t ch = 0; ch < c.m->chain_count; ++ch) {
                c.object = ch;
                s.d->hook(c);
            }
            c.object = kNoObject;
        } else {
            s.d->hook(c);
        }
    }
    c.slot = nullptr;
}

}  // namespace miyura
