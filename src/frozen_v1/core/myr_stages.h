// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cstdint>

#include "core/myr_frame.h"
#include "core/myr_ext_points.h"
#include "core/myr_instance.h"
#include "core/myr_stats.h"
#include "math/myr_vecmath.h"

namespace miyura {

struct KernelOpts {
    float dt = 0.0f;
    uint8_t pause = 0;
    bool warmup = false;
    bool single_chain_warm_dt = false;
    bool increment_steps = true;
    const uint8_t* reset_override = nullptr;
    bool suppress_reset_poses = false;
    bool suppress_move_cancel_override = false;
    ChainStats* stats = nullptr;
};

struct Ctx {
    MiyuraInstance* inst;
    const Model& m;
    StateView S;
    const FrameView& f;
    KernelOpts o;
    float dt_eff;

    const MiyuraChainFrameControl& cc(uint32_t c) const { return f.chain(c); }
    uint8_t reset_mode(uint32_t c) const { return o.reset_override ? o.reset_override[c] : cc(c).reset_mode; }
    float chain_dt(uint32_t c) const { return o.single_chain_warm_dt ? S.warm_dt[c] : dt_eff; }
    V3 scale(uint32_t c) const { return V3{cc(c).scale.x, cc(c).scale.y, cc(c).scale.z}; }
    uint32_t idx(uint32_t c, uint32_t i) const { return m.chains[c].flat + i; }
    bool first_zero(uint32_t c) const {
        return m.chains[c].zero_inject != 0 && (*S.completed_steps == 0 || S.flag(c, CF_RESET_REQ) != 0);
    }
    void count(uint32_t chain, StatId id, uint32_t n) const { stat_add(o.stats, chain, id, n); }
};

M4 parent_matrix(const Ctx& x, uint32_t c);
M4 hist_matrix(const Ctx& x, uint32_t c);

void stage_a(Ctx& x, uint32_t c, const M4& Mp);

void stage_b_motion(Ctx& x, uint32_t c, const M4& Mp, float dt, bool group_branch, float* lmax_out = nullptr,
                    bool* k3_out = nullptr);
void stage_b_profile2(Ctx& x, uint32_t c, const M4& Mp, float h, V3* acc, float* invD, const float* Kv, float* keff);

void run_c_inline(Ctx& x, uint32_t c, uint32_t i, float dt);

void refresh_collision_cache(Ctx& x, uint32_t c);
void point_collide_cache(Ctx& x, uint32_t cache_chain, int layer, uint32_t pc, uint32_t pi, float radius,
                         uint32_t owner_node = MIYURA_INDEX_NONE);
void point_collide_dynamic(Ctx& x, uint32_t c, uint32_t i);

void segment_collide_chain(Ctx& x, uint32_t c);
void segment_collide_self_static(Ctx& x, uint32_t c);
bool hinge_pen_static(const Ctx& x, uint32_t c, uint32_t i, V3 P, V3 X);
bool seg_entry_eval(uint32_t type, const float* e, V3 S0, V3 S1, float r_seg, bool p2, bool dimless, V3 H, float* t_out,
                    V3* dp);
bool seg_capsule_eval(V3 S0, V3 S1, V3 A, V3 B, float R, bool p2, bool dimless, V3 H, float* t_out, V3* dp);

float ground_base(const Ctx& x, uint32_t c);
void ground_project(Ctx& x, uint32_t c, uint32_t i, float y_base);

struct StageEAux {
    float proxy_len = 0.0f;
    float proxy_r = 0.0f;
    bool any_gforced = false;
    uint8_t gforced[MIYURA_MAX_NODES_PER_CHAIN];
};
void joint_writeback(Ctx& x, uint32_t c, const M4& Mp, bool stage_a_refresh, float dt, StageEAux* aux = nullptr);
void velocity_writeback(Ctx& x, uint32_t c, const M4& Mp, float dt, const StageEAux* aux = nullptr);

void cleanup_f1(Ctx& x, uint32_t c);
void orient_refs_f2(Ctx& x);

void run_warmup(MiyuraInstance* inst, uint8_t* state, const FrameView& f, uint32_t rounds);

MiyuraStatus time_adapter_run(MiyuraInstance* inst, const FrameView& f, MiyuraFrameOutput* out,
                              uint32_t* out_substeps);

void run_single_chain(Ctx& x, uint32_t c);
void run_group_pipeline(Ctx& x);

void step_kernel(MiyuraInstance* inst, uint8_t* state, const FrameView& f, const KernelOpts& o);

struct AimMid {
    void (*fn)(void* ctx, V3 v, float* th0, float* th1, bool* ext_flag);
    void* ctx;
};
M4 aim_segment(const M4& M, V3 v, uint8_t axis, bool clamp, const float hmin[2], const float hmax[2],
               bool* is_clamped, const AimMid* mid = nullptr, bool* is_clamped_ext = nullptr);
void aim_decompose(V3 v, uint8_t axis, float* th0, float* th1);
void aim_angles(V3 v, uint8_t axis, bool clamp_on, const float hmin[2], const float hmax[2], bool* is_clamped,
                const AimMid* mid, bool* is_clamped_ext, float* t0, float* t1);
M4 aim_build(const M4& M, uint8_t axis, float t0, float t1);

inline bool has_ext(const MiyuraInstance* inst, ext::Point pt) { return inst->ext.dispatch_count[pt] != 0; }
inline bool has_ext(const Ctx& x, ext::Point pt) { return has_ext(x.inst, pt); }
inline void call_ext(Ctx& x, ext::Point pt, uint32_t chain, void* view, const uint32_t* mark_ix = nullptr,
                     uint32_t mark_n = 0) {
    ext::dispatch(x.inst, pt, x.S.base, chain, x.inst->frame_blocks_by_slot, x.o.warmup, view, mark_ix, mark_n);
}
inline M4 phase_parent_fn(const void* core, uint32_t c) { return parent_matrix(*static_cast<const Ctx*>(core), c); }
inline void call_phase(Ctx& x, ext::Point pt, bool group_only, float dt_eff) {
    ext::PhaseView v{pt, group_only, dt_eff, &x.f, &phase_parent_fn, &x};
    ext::dispatch_phase(x.inst, pt, x.S.base, group_only, x.o.warmup, &v);
}

}
