// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_ext.h"
#include "math/myr_vecmath.h"
#include "miyura/miyura.h"

namespace miyura {
namespace ext {

struct K2View {
    uint32_t node_count;
    float alpha;
    float dt_eff;
    const M4* m_parent;
    const M4* m_hist;
    const M4* m_prev;
    const uint8_t* reset_done;
    V3* p;
    bool override_move_cancel_loop;
    void (*trigger_fn)(void* core, K2View* v);
    void* core;
    void trigger_chain_reset() { trigger_fn(core, this); }
};

struct K1View {
    uint32_t node_count;
    float dt_eff;
    float* G;
    float* F;
    float* K;
};

struct F1View {
    uint32_t node_count;
    float dt_eff;
    const float* G;
    const M4* m_parent;
    V3 scale;
    V3* f;
};

constexpr uint32_t K3_PHASE_B = 0;
constexpr uint32_t K3_PHASE_E_LMIN = 1;
struct K3View {
    uint32_t phase;
    uint32_t node_count;
    float dt_eff;
    float scale_x;
    V3* p;
    float* L_max;
    float* L_min;
};

struct H1View {
    uint32_t chain;
    uint32_t node;
    uint8_t axis;
    V3 v;
    float box_min[2];
    float box_max[2];
    float theta[2];
    bool is_clamped_ext;
};

struct V1View {
    uint32_t chain;
    uint32_t node;
    float dt_eff;
    float hit_count;
    V3* v;
    float scale_x;
};

struct H2View {
    uint32_t chain;
    uint32_t node;
    uint8_t axis;
    float box_min[2];
    float box_max[2];
    float theta[2];
    const M4* m_cur;
    float L_out;
    float dt_eff;
    const V3* p;
    uint32_t node_count;
    bool forced;
    bool (*body_pen)(const void* core, float t0, float t1);
    const void* core;
};

struct CInlineView {
    uint32_t chain;
    uint32_t node;
    float dt_eff;
    float radius;
    V3* p;
    float* hit_count;
    float* friction;
    const MiyuraChainFrameControl* control;
};

struct DInlineView {
    uint32_t chain;
    uint32_t seg_chain;
    uint32_t seg_node;
    float dt_eff;
    float radius;
    bool lock_start;
    V3* S0;
    V3* S1;
    float* hit_near;
    float* hit_far;
    float* mu_near;
    float* mu_far;
    const MiyuraChainFrameControl* control;
};

struct J1View {
    uint32_t chain;
    float dt_eff;
    bool first_zero;
    const MiyuraChainFrameControl* control;
    bool handled;
    bool skip_segments;
};

struct Z1View {
    uint32_t chain;
    float dt_eff;
    const MiyuraChainFrameControl* control;
};

struct PhaseView {
    Point point;
    bool group_only;
    float dt_eff;
    const void* frame;
    M4 (*parent_fn)(const void* core, uint32_t chain);
    const void* core;
    M4 parent(uint32_t c) const { return parent_fn(core, c); }
};

struct Q1View {
    uint32_t chain;
    float dt_eff;
    bool first_zero;
    const MiyuraChainFrameControl* control;
    float scale_x;
};

struct Q2View {
    uint32_t chain;
    float dt_eff;
    float y_base;
    bool first_zero;
    const MiyuraChainFrameControl* control;
    float proxy_len;
    float proxy_radius;
    float scale_x;
};

}
}
