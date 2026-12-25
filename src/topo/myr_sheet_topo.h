// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>
#include <vector>

#include "common/myr_model.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {

// Level-1 virtual grid of one sheet: rest particles plus the ring data needed by the mesh tables.
struct SheetVirtualGrid {
    bool is_closed = false;
    bool auto_warp = false;
    uint32_t Cv = 0u;
    uint32_t Rv = 0u;
    V3 ring_axis{};
    std::vector<V3> row_center;
    std::vector<SheetParticleParam> lp;
    std::vector<float> area_acc;  // lumped area per particle (mesh build)
};

// Whether level-1 subdivision also splits the warp rows (AUTO_WARP_SUBDIV and a real row spacing over 0.10 m). The
// virtual grid size depends on it, so a hot update must not flip it.
bool sheet_auto_warp(const MiyuraSheetDesc& src);

// Set the subdivision strides / particle range of dst and fill the virtual grid rest positions.
void subdivide_sheet(const MiyuraSheetDesc& src, Model& m, SheetParam& dst, SheetVirtualGrid& g);

// Build all static sheet topology of the model (at creation, and again on a hot update). scratch: a grid whose
// vectors are reused (no allocation once they are large enough); null for a local one.
void build_sheet_topology(const MiyuraModelDesc* desc, Model& m, SheetVirtualGrid* scratch = nullptr);

}  // namespace miyura
