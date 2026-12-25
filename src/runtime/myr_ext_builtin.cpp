// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_ext_builtin.h"

#include "runtime/myr_ext_registry.h"

namespace miyura {

namespace {

struct Builtins {
    ExtDesc e[4];
    uint32_t n = 0u;
    Builtins() {
        e[n++] = x2_desc();
        e[n++] = x5_desc();
        e[n++] = x9_desc();
        e[n++] = x12_desc();
    }
};
const Builtins& builtins() {
    static const Builtins b;
    return b;
}

// Per hook, in execution order. BX1: X2 (v1 P2 order X10 -> X2 -> X3; X10 and X3 are not in profile 3). FJ, HA, CA,
// FC: X5 (v1 K2 first place). CC, CK: X12 (v1, first place). BX2: X9 (v1 P3 first place).
struct Table {
    uint32_t row[kHookCount][4] = {};
    uint32_t n[kHookCount] = {};
    Table() {
        auto add = [&](ExtHook h, uint32_t id) { row[h][n[h]++] = id; };
        add(kHookBX1, kExtX2);
        add(kHookFJ, kExtX5);
        add(kHookHA, kExtX5);
        add(kHookCA, kExtX5);
        add(kHookFC, kExtX5);
        add(kHookCC, kExtX12);
        add(kHookCK, kExtX12);
        add(kHookBX2, kExtX9);
    }
};
const Table& table() {
    static const Table t;
    return t;
}

}  // namespace

uint32_t ext_builtin_count() { return builtins().n; }
const ExtDesc* ext_builtin_entry(uint32_t i) { return i < builtins().n ? &builtins().e[i] : nullptr; }
const uint32_t* ext_builtin_table(ExtHook h, uint32_t* n) {
    *n = table().n[h];
    return table().row[h];
}

}  // namespace miyura
