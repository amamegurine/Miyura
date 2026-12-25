// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <cstring>

#include "core/myr_instance.h"

namespace miyura {

struct Ctx;

enum WriterCode : uint8_t {
    WR_NONE = 0,
    WR_B = 1,
    WR_X10 = 2,
    WR_X2 = 3,
    WR_X3 = 4,
    WR_DYN = 5,
    WR_X4C = 6,
    WR_STATIC_PT = 7,
    WR_X4D = 8,
    WR_SEG = 9,
    WR_P3 = 10,
    WR_C4 = 11,
    WR_TARGET = 12,
    WR_GROUND = 13,
    WR_HINGE = 14,
    WR_H2 = 15,
    WR_YIELD = 16,
    WR_SC_LIMIT = 17,
    WR_A = 18,
    WR_OTHER = 19,
    WR_GROUND_FINAL = 20,
};

inline void dmark_node(MiyuraInstance* inst, const StateView& S, uint32_t j, uint8_t code) {
    DiagTrack& t = inst->dtrack;
    if (!t.on) return;
    if (std::memcmp(&S.p[j], &t.snap[j], sizeof(V3)) != 0) {
        t.writer[j] = code;
        t.snap[j] = S.p[j];
    }
}
void dmark_chain(MiyuraInstance* inst, const StateView& S, uint32_t c, uint8_t code);
void dmark_all(MiyuraInstance* inst, const StateView& S, uint8_t code);
uint8_t diag_phase_code(uint32_t point, uint32_t ext_id);

void diag_step_begin(Ctx& x);
void diag_step_end(Ctx& x);

}
