// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include <atomic>
#include <cstdint>

namespace miyura_rig {

constexpr uint32_t kSheetNoLimbCut = 1u;       // a candidate group stays one sheet across limbs
constexpr uint32_t kSheetNoColumnAttach = 2u;  // every column follows the sheet root

inline std::atomic<uint32_t> g_sheet_experiment{0u};

inline bool sheet_experiment(uint32_t bit) { return (g_sheet_experiment.load(std::memory_order_relaxed) & bit) != 0; }

}  // namespace miyura_rig
