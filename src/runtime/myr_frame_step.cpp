// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "runtime/myr_frame.h"

#include <algorithm>
#include <cstring>

#include "chain/myr_chain.h"
#include "cloth/myr_cloth.h"
#include "collision/myr_collision.h"
#include "common/myr_geom_util.h"
#include "common/myr_runtime_opts.h"
#include "runtime/myr_atomic.h"
#include "runtime/myr_ext_registry.h"
#include "runtime/myr_ext_run.h"
#include "state/myr_ext.h"
#include "state/myr_stats.h"

namespace miyura {

namespace {

// The extension runtime of an instance, or null when it selects none (then no hook site does anything but a test).
ExtRuntime* ext_of(MiyuraInstance* inst) { return inst->ext.any() ? &inst->ext : nullptr; }

// Start of every reset / warmup / step call that passed validation. The FJ action record stays readable after the
// call until the next one begins (myr_ext.h; a white-box test reads it after the call).
void ext_call_begin(ExtRuntime* rt, uint32_t chain_count) {
    if (!rt) return;
    rt->sb_seen = 0u;
    rt->trunc_any = false;
    rt->act_valid = false;
    for (const ExtSlot& s : rt->slots) {  // this call's statistics start from zero, session totals stay
        if (s.d->stats_scope == 0u) continue;
        const uint32_t keep = s.d->stats_keep;
        for (uint32_t k = 0; k <= chain_count; ++k) {
            ExtStats& r = rt->stats[s.stats_off + k];
            for (uint32_t w = 0; w < 3u; ++w)
                if ((keep & (1u << w)) == 0u) r.w[w] = 0u;
            if ((keep & 8u) == 0u) r.flags = 0u;
        }
    }
}

// SB, SM, SE: instance hooks of one substep.
void substep_hook(ExtHook hk, const Model& m, const StateView& S, const StepRuntimeOpts& o, float h) {
    ExtCall x = ext_call(hk, m, S, o, h);
    if (hk == kHookSB) {
        x.first_sb = o.ext->sb_seen == 0u;
        o.ext->sb_seen += 1u;
    }
    ext_dispatch(o.ext, x);
}

// FJ, FC: frame hooks of a regular frame.
void frame_hook(ExtHook hk, const Model& m, const StateView& S, ExtRuntime* rt, uint32_t n_sub, float h) {
    ExtCall x;
    x.hook = hk;
    x.m = &m;
    x.S = &S;
    x.substeps = n_sub;
    x.h = h;
    ext_dispatch(rt, x);
}

// One substep of both solvers with the SB / SM / SE hooks; HA and the chain hooks are reached inside.
void run_substep(const Model& m, const StateView& S, float h, const StepRuntimeOpts& o) {
    ExtRuntime* rt = o.ext;
    if (rt != nullptr && rt->on(kHookSB)) substep_hook(kHookSB, m, S, o, h);
    if (m.sheet_count > 0u) {
        step_sheets_substep(m, S, h, o);
    }
    if (rt != nullptr && rt->on(kHookSM)) substep_hook(kHookSM, m, S, o, h);
    step_chains_substep(m, S, h, o);
    if (rt != nullptr && rt->on(kHookSE)) substep_hook(kHookSE, m, S, o, h);
}

void execute_silent_warmup(const Model& m, const StateView& S, const MiyuraFrameInput* pose_input, uint32_t steps,
                           ExtRuntime* rt) {
    if (steps == 0u) return;
    // Freeze roots & colliders at current pose for warmup settling
    for (uint32_t r = 0; r < m.root_slot_count; ++r) {
        S.root_sub0[r] = S.root_target[r];
        S.root_sub1[r] = S.root_target[r];
        S.prev_root[r] = S.root_target[r];
        S.has_prev_root[r] = 1u;
    }
    commit_collider_history(m, S);
    prepare_substep_colliders(m, S, 1.0f, 1.0f);

    StepRuntimeOpts wopts{};
    wopts.is_warmup = true;
    wopts.sim_time_seconds = pose_input->sim_time_seconds;
    wopts.wind = nullptr;
    wopts.ground = effective_ground(m, pose_input);
    wopts.ext = rt;
    wopts.substeps = steps;
    const float h = m.time.fixed_dt_seconds;
    wopts.surface.inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
    const uint32_t half = steps / 2u;
    for (uint32_t s = 0; s < steps; ++s) {
        wopts.warmup_extra_damp = (s < half);
        wopts.substep = s;
        run_substep(m, S, h, wopts);
    }
}

void write_outputs(const Model& m, const StateView& S,
                   const MiyuraFrameInput* input, MiyuraFrameOutput* output, const float* normals) {
    if (!output) return;
    if (output->out_chain_transforms_4x4 && m.total_chain_nodes > 0u) {
        std::memcpy(output->out_chain_transforms_4x4, S.mat_out,
                    static_cast<size_t>(m.total_chain_nodes) * sizeof(M4));
    }
    if (m.sheet_count > 0u) {
        write_sheet_outputs(m, S, input, output, normals);
    }
}

// the one full non-finite check, then either the rollback or the output write. Every successful
// return of reset / warmup / step goes through here (output == nullptr for reset and warmup).
MiyuraStatus commit_or_rollback(MiyuraInstance* inst, const StateView& S, const MiyuraFrameInput* input,
                                MiyuraFrameOutput* output) {
    const Model& m = inst->model;
    const bool nw = sheet_surface_normals_wanted(m, input, output);
    float* nrm = normals_scratch(inst);
    if (nw) compute_sheet_surface_normals(m, S, nrm);
    ext_blocks_clear(inst->ext);  // frame blocks are never kept past the call
    if (!candidate_finite(inst, S, nrm, nw)) {
        rollback_restore(inst);
        ext_scratch_clear(inst);
        return MIYURA_ERR_NON_FINITE_COMPUTATION;
    }
    write_outputs(m, S, input, output, nw ? nrm : nullptr);
    ext_scratch_clear(inst);  // S-class state never outlives a call
    return MIYURA_OK;
}

}  // namespace

MiyuraStatus run_reset(MiyuraInstance* inst, const MiyuraFrameInput* pose_input, uint32_t warmup_steps) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    if (warmup_steps > MIYURA_MAX_WARMUP_STEPS) return MIYURA_ERR_VALIDATION_FAILED;
    const Model& m = inst->model;
    MiyuraStatus st = validate_frame_input(m, pose_input);
    if (st != MIYURA_OK) return st;
    st = check_frame_ext(inst, pose_input->ext);  // checked, never visible: warmup steps see no block
    if (st != MIYURA_OK) return st;
    rollback_save(inst);  // nothing below may leave a trace on failure
    ExtRuntime* rt = ext_of(inst);
    ext_call_begin(rt, m.chain_count);

    StateView S = make_state_view(inst->layout, inst->block);
    populate_inputs(m, S, pose_input);
    reset_frame_stats(m, S);

    const bool reset_to_pose = (pose_input->flags & MIYURA_FRAME_FLAG_RESET_TO_POSE) != 0u;
    if (m.sheet_count > 0u) {
        reset_sheets_to_pose(m, S, reset_to_pose);
    }
    reset_chains_to_pose(m, S, reset_to_pose);
    for (uint32_t r = 0; r < m.root_slot_count; ++r) {
        S.prev_root[r] = S.root_target[r];
        S.has_prev_root[r] = 1u;
    }
    commit_collider_history(m, S);
    S.hdr->accumulator_sec = 0.0f;
    S.hdr->initialized = 1u;
    ext_hist_reset(inst);

    if (warmup_steps > 0u) {
        execute_silent_warmup(m, S, pose_input, warmup_steps, rt);
    }
    finalize_frame_stats(m, S, 0u, 0.0f, 0.0f, 0.0f, false);
    return commit_or_rollback(inst, S, pose_input, nullptr);
}

MiyuraStatus run_warmup(MiyuraInstance* inst, const MiyuraFrameInput* pose_input, uint32_t steps) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    if (steps > MIYURA_MAX_WARMUP_STEPS) return MIYURA_ERR_VALIDATION_FAILED;
    const Model& m = inst->model;
    MiyuraStatus st = validate_frame_input(m, pose_input);
    if (st != MIYURA_OK) return st;
    st = check_frame_ext(inst, pose_input->ext);  // checked, never visible: warmup steps see no block
    if (st != MIYURA_OK) return st;
    rollback_save(inst);  // nothing below may leave a trace on failure
    ExtRuntime* rt = ext_of(inst);
    ext_call_begin(rt, m.chain_count);

    StateView S = make_state_view(inst->layout, inst->block);
    populate_inputs(m, S, pose_input);
    reset_frame_stats(m, S);

    if (S.hdr->initialized == 0u) {
        const bool reset_to_pose = (pose_input->flags & MIYURA_FRAME_FLAG_RESET_TO_POSE) != 0u;
        if (m.sheet_count > 0u) {
            reset_sheets_to_pose(m, S, reset_to_pose);
        }
        reset_chains_to_pose(m, S, reset_to_pose);
        for (uint32_t r = 0; r < m.root_slot_count; ++r) {
            S.prev_root[r] = S.root_target[r];
            S.has_prev_root[r] = 1u;
        }
        commit_collider_history(m, S);
        S.hdr->initialized = 1u;
        ext_hist_reset(inst);
    }
    execute_silent_warmup(m, S, pose_input, steps, rt);
    finalize_frame_stats(m, S, 0u, 0.0f, 0.0f, 0.0f, false);
    return commit_or_rollback(inst, S, pose_input, nullptr);
}

MiyuraStatus run_step(MiyuraInstance* inst, const MiyuraFrameInput* input, MiyuraFrameOutput* output) {
    if (!inst) return MIYURA_ERR_INVALID_ARG;
    const Model& m = inst->model;
    MiyuraStatus st = validate_frame_input(m, input);
    if (st != MIYURA_OK) return st;
    st = validate_frame_output(m, output);
    if (st != MIYURA_OK) return st;
    st = check_frame_ext(inst, input->ext);
    if (st != MIYURA_OK) return st;
    rollback_save(inst);  // nothing below may leave a trace on failure
    ExtRuntime* rt = ext_of(inst);
    ext_call_begin(rt, m.chain_count);

    StateView S = make_state_view(inst->layout, inst->block);
    populate_inputs(m, S, input);
    reset_frame_stats(m, S);

    const bool do_reset = ((input->flags & MIYURA_FRAME_FLAG_RESET_STATE) != 0u) || (S.hdr->initialized == 0u);
    const bool reset_to_pose = (input->flags & MIYURA_FRAME_FLAG_RESET_TO_POSE) != 0u;

    if (do_reset) {
        if (m.sheet_count > 0u) {
            reset_sheets_to_pose(m, S, reset_to_pose);
        }
        reset_chains_to_pose(m, S, reset_to_pose);
        for (uint32_t r = 0; r < m.root_slot_count; ++r) {
            S.prev_root[r] = S.root_target[r];
            S.has_prev_root[r] = 1u;
        }
        // CRITICAL: refresh previous collider endpoints on reset to prevent scene-wide CCD sweep
        commit_collider_history(m, S);
        S.hdr->accumulator_sec = 0.0f;
        S.hdr->initialized = 1u;
        ext_hist_reset(inst);

        const uint32_t wsteps = (input->warmup_steps_override > 0u)
                                    ? input->warmup_steps_override
                                    : m.warmup_steps_default;
        if (wsteps > 0u) {
            execute_silent_warmup(m, S, input, wsteps, rt);
            reset_frame_stats(m, S);
        }
    }

    const bool paused = (input->flags & MIYURA_FRAME_FLAG_PAUSE) != 0u;
    const bool skip_solve = (input->flags & MIYURA_FRAME_FLAG_SKIP_SOLVE) != 0u;
    const float dt_in = input->dt_seconds;

    if (paused || skip_solve || do_reset) {
        // On explicit RESET_STATE frame, output the cleanly reset (and warmed-up) pose directly
        if (do_reset && (input->flags & MIYURA_FRAME_FLAG_RESET_STATE) != 0u) {
            finalize_frame_stats(m, S, 0u, dt_in, 0.0f, 0.0f, false);
            return commit_or_rollback(inst, S, input, output);
        }
        if (paused || skip_solve) {
            finalize_frame_stats(m, S, 0u, dt_in, 0.0f, 0.0f, false);
            return commit_or_rollback(inst, S, input, output);
        }
    }

    // A regular frame from here on: its blocks are visible to every hook until the call returns
    if (rt != nullptr) ext_blocks_bind(*rt, input->ext);

    // ---- Stage 0: dt clamping and substep decomposition ----
    const float dt_clamped = (dt_in > m.time.max_dt_clamp) ? m.time.max_dt_clamp : dt_in;
    const float dt_dropped = dt_in - dt_clamped;
    if (dt_dropped > 0.0f) {
        S.hdr->dt_dropped_total_sec = S.hdr->dt_dropped_total_sec + dt_dropped;
    }
    const float dt_eff = dt_clamped * m.time.time_scale;

    uint32_t n_sub = 0u;
    float h = m.time.fixed_dt_seconds;
    bool hit_max_sub = false;

    if (dt_eff > 0.0f) {
        if (m.time.policy == MIYURA_TIME_POLICY_FIXED_60 || m.time.policy == MIYURA_TIME_POLICY_SUBSTEP_FIXED) {
            const float dt_fix = m.time.fixed_dt_seconds;
            float acc = S.hdr->accumulator_sec + dt_eff;
            // Small tolerance (1e-5 * dt_fix) ensures exact dt_in == 1/60s always executes 1 step cleanly
            const float eps_fix = dt_fix * 1.0e-5f;
            // TODO: a frame shorter than dt_fix can get no substep (at 90 frames a second and 1/60 s every third). Its output is the
            // last pose again, with nothing interpolated: the rig then turns the bodies rigidly with their roots for that frame, and
            // they lag again in the next. Interpolating the last two poses would cost up to one dt_fix of delay.
            while ((acc + eps_fix) >= dt_fix && n_sub < m.time.max_substeps) {
                acc = acc - dt_fix;
                if (acc < 0.0f) acc = 0.0f;
                ++n_sub;
            }
            if (acc >= dt_fix) {
                hit_max_sub = true;
                if (m.time.flags & MIYURA_TIME_FLAG_CATCHUP_CLAMP) {
                    const float extra_drop = acc;
                    S.hdr->dt_dropped_total_sec = S.hdr->dt_dropped_total_sec + extra_drop;
                    acc = 0.0f;
                }
            }
            S.hdr->accumulator_sec = acc;
            h = dt_fix;
        } else {
            // MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED
            const float ratio = dt_eff / m.time.fixed_dt_seconds;
            uint32_t raw_n = 1u;
            if (ratio >= static_cast<float>(m.time.max_substeps)) {
                raw_n = m.time.max_substeps;
                if (ratio > static_cast<float>(m.time.max_substeps) + 1.0e-5f) {
                    hit_max_sub = true;
                }
            } else {
                raw_n = static_cast<uint32_t>(ratio);
                if (static_cast<float>(raw_n) + 1.0e-5f < ratio) ++raw_n;
                if (raw_n < 1u) raw_n = 1u;
            }
            n_sub = raw_n;
            h = dt_eff / static_cast<float>(n_sub);
        }
    }

    // a regular frame (a frame reset only because the instance was uninitialized is one) reaches FJ. FJ runs
    // after the substep split, so it sees this frame's substep count (a frame with none commits no root history).
    if (rt != nullptr && rt->on(kHookFJ)) {
        ext_actions_begin(*rt);
        frame_hook(kHookFJ, m, S, rt, n_sub, h);
    }

    StepRuntimeOpts ropts{};
    ropts.override_linear_inertia = (input->flags & MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA) != 0u;
    ropts.override_linear_inertia_scale = input->override_linear_inertia_scale;
    ropts.diag_residuals = (input->flags & MIYURA_FRAME_FLAG_DIAG_RESIDUALS) != 0u;
    ropts.is_warmup = false;
    ropts.warmup_extra_damp = false;
    ropts.wind = input->wind;
    ropts.ground = effective_ground(m, input);
    ropts.ext = rt;
    ropts.substeps = n_sub;
    const bool trunc = rt != nullptr && rt->trunc_any;
    const uint8_t* trunc_coll = (trunc && !rt->trunc_coll.empty()) ? rt->trunc_coll.data() : nullptr;
    ropts.surface.moving = true;
    ropts.surface.inv_h = (h > k::TAU_MIN) ? (1.0f / h) : 0.0f;
    ropts.surface.trunc = trunc_coll;

    for (uint32_t s = 0u; s < n_sub; ++s) {
        const float t0 = static_cast<float>(s) / static_cast<float>(n_sub);
        const float t1 = static_cast<float>(s + 1u) / static_cast<float>(n_sub);
        for (uint32_t r = 0; r < m.root_slot_count; ++r) {
            // truncate: the interpolation starts from this frame's transform instead of the committed one
            const M4& from = (trunc && rt->trunc_root[r] != 0u) ? S.root_target[r] : S.prev_root[r];
            S.root_sub0[r] = lerp_m4_ortho(from, S.root_target[r], t0);
            S.root_sub1[r] = lerp_m4_ortho(from, S.root_target[r], t1);
        }
        prepare_substep_colliders(m, S, t0, t1, trunc_coll);
        ropts.sim_time_seconds = input->sim_time_seconds + (static_cast<double>(s + 1u) * static_cast<double>(h));
        ropts.substep = s;
        ropts.surface.t0 = t0;
        // Deterministic dual-solver order: Stage 2 Cloth Sheet Solver -> Stage 3 Chain Solver
        run_substep(m, S, h, ropts);
        S.hdr->total_steps_completed += 1u;
    }
    if (rt != nullptr) rt->trunc_any = false;

    if (n_sub > 0u) {
        for (uint32_t r = 0; r < m.root_slot_count; ++r) {
            S.prev_root[r] = S.root_target[r];
            S.has_prev_root[r] = 1u;
        }
        commit_collider_history(m, S);
    }
    if (rt != nullptr && rt->on(kHookFC)) frame_hook(kHookFC, m, S, rt, n_sub, h);

    finalize_frame_stats(m, S, n_sub, dt_in, dt_clamped, dt_dropped, hit_max_sub);
    return commit_or_rollback(inst, S, input, output);
}

}  // namespace miyura
