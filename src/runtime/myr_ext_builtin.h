// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "state/myr_ext.h"

namespace miyura {

constexpr uint32_t kExtX2 = 0x00000002u;
constexpr uint32_t kExtX5 = 0x00000005u;
constexpr uint32_t kExtX9 = 0x00000009u;
constexpr uint32_t kExtX12 = 0x0000000Cu;

ExtDesc x2_desc();
ExtDesc x5_desc();
ExtDesc x12_desc();
ExtDesc x9_desc();

}  // namespace miyura
