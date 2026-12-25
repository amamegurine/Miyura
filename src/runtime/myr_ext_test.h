// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#if defined(MIYURA_ENABLE_TEST_FIXTURES)

namespace miyura {
namespace xtest {

constexpr uint32_t kE0 = 0xFFF00001u;  // E-FJ; E-<hook> = kE0 + hook (order), up to E-FC = 0xFFF0000D
constexpr uint32_t kRec = 0xFFF00010u;
constexpr uint32_t kMoveA = 0xFFF00011u;
constexpr uint32_t kMoveB = 0xFFF00012u;
constexpr uint32_t kMoveC = 0xFFF00013u;
constexpr uint32_t kMoveD = 0xFFF00014u;
constexpr uint32_t kHist = 0xFFF00020u;
constexpr uint32_t kScr = 0xFFF00021u;
constexpr uint32_t kBadp = 0xFFF00030u;
constexpr uint32_t kBlk = 0xFFF00031u;
constexpr uint32_t kVCA = 0xFFF00040u;
constexpr uint32_t kVCV = 0xFFF00041u;
constexpr uint32_t kVHitC = 0xFFF00042u;
constexpr uint32_t kVHitB = 0xFFF00043u;
constexpr uint32_t kVFJ = 0xFFF00044u;
constexpr uint32_t kVNaN = 0xFFF00045u;
constexpr uint32_t kFProf = 0xFFF000F0u;

// What REC records at each call; the MOVE-* fixtures record their calls to the same sink (id tells them apart).
struct RecEntry {
    uint32_t id, hook, object, node, substep;
    uint8_t warmup, first_half;
};
using RecSink = void (*)(void* user, const RecEntry& e);
using ScrSink = void (*)(void* user, bool clean_at_first_sb);
// Thread-local sinks of REC and SCR (null: the fixture writes nothing).
void set_rec_sink(RecSink f, void* user);
void set_scr_sink(ScrSink f, void* user);

}  // namespace xtest
}  // namespace miyura

#endif
