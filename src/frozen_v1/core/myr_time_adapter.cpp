// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <cstring>

#include "core/myr_stages.h"
#include "core/myr_stats.h"
#include "math/myr_sfmath.h"
#include "math/myr_vecmath.h"

namespace miyura {

namespace {

inline float norm_zero(float v) {
    return (v == 0.0f) ? 0.0f : v;
}

void write_snapshot(const Model& m, const StateView& S) {
    std::memcpy(S.snap_pos, S.p, sizeof(V3) * m.total_nodes);
    std::memcpy(S.snap_mu, S.mat_u, sizeof(M4) * m.total_nodes);
    std::memcpy(S.snap_ms, S.mat_s, sizeof(M4) * m.total_nodes);
    if (m.total_terminals > 0) {
        std::memcpy(S.snap_tu, S.term_u, sizeof(M4) * m.total_terminals);
        std::memcpy(S.snap_ts, S.term_s, sizeof(M4) * m.total_terminals);
    }
    *S.has_interp = 1;
}

void write_snapshot_output(const Model& m, const StateView& S, MiyuraFrameOutput* out) {
    std::memcpy(out->node_positions, S.snap_pos, sizeof(V3) * m.total_nodes);
    std::memcpy(out->node_matrices_unscaled, S.snap_mu, sizeof(M4) * m.total_nodes);
    std::memcpy(out->node_matrices_scaled, S.snap_ms, sizeof(M4) * m.total_nodes);
    if (m.total_terminals > 0) {
        std::memcpy(out->terminal_matrices_unscaled, S.snap_tu, sizeof(M4) * m.total_terminals);
        std::memcpy(out->terminal_matrices_scaled, S.snap_ts, sizeof(M4) * m.total_terminals);
    }
}

void update_prev_ext(const Model& m, const StateView& S, const FrameView& f) {
    if (m.M_ext > 0) std::memcpy(S.prev_ext, f.external_parent_transforms, sizeof(M4) * m.M_ext);
    *S.has_prev_ext = 1;
}

bool detect_teleport(const MiyuraInstance* inst, const Model& m, const StateView& S, const FrameView& f) {
    bool is_teleport = (f.force_teleport == 1);
    const MiyuraTimeAdapterConfig& ta = inst->ta;
    if (!is_teleport && *S.has_prev_ext == 1 &&
        (ta.teleport_distance_threshold > 0.0f || ta.teleport_angle_threshold_rad > 0.0f)) {
        const float d_thr = ta.teleport_distance_threshold;
        const float th_thr = ta.teleport_angle_threshold_rad;
        float tr_thr = 0.0f;
        if (th_thr > 0.0f) {
            float c2 = 2.0f * cos_f32(th_thr);
            tr_thr = 1.0f + c2;
        }
        for (uint32_t k = 0; k < m.M_ext && !is_teleport; ++k) {
            const float* a = f.external_parent_transforms[k].m;
            const float* b = S.prev_ext[k].m;
            if (d_thr > 0.0f) {
                float dx = a[3] - b[3], dy = a[7] - b[7], dz = a[11] - b[11];
                float xx = dx * dx, yy = dy * dy, zz = dz * dz;
                float q = xx + yy;
                q = q + zz;
                float dd = d_thr * d_thr;
                if (q > dd) is_teleport = true;
            }
            if (th_thr > 0.0f) {
                float r0 = (b[0] * a[0]) + (b[1] * a[1]);
                r0 = r0 + (b[2] * a[2]);
                float r1 = (b[4] * a[4]) + (b[5] * a[5]);
                r1 = r1 + (b[6] * a[6]);
                float r2 = (b[8] * a[8]) + (b[9] * a[9]);
                r2 = r2 + (b[10] * a[10]);
                float tr = r0 + r1;
                tr = tr + r2;
                if (tr < tr_thr) is_teleport = true;
            }
        }
    }
    return is_teleport;
}

inline float lerp1(float ab, float a, float pv, float cv) {
    float t0 = ab * pv;
    float t1 = a * cv;
    return t0 + t1;
}

bool interp_pass(const Model& m, const StateView& S, float alpha, MiyuraFrameOutput* out, bool write) {
    const float ab = 1.0f - alpha;
    bool ok = true;
    for (uint32_t i = 0; i < m.total_nodes; ++i) {
        float r[3] = {lerp1(ab, alpha, S.snap_pos[i].x, S.p[i].x), lerp1(ab, alpha, S.snap_pos[i].y, S.p[i].y),
                      lerp1(ab, alpha, S.snap_pos[i].z, S.p[i].z)};
        for (float v : r) ok = ok && std::isfinite(v);
        if (write) {
            out->node_positions[i].x = r[0];
            out->node_positions[i].y = r[1];
            out->node_positions[i].z = r[2];
        }
    }
    auto mats = [&](const M4* prev, const M4* cur, uint32_t count, MiyuraMat4x4* dst) {
        for (uint32_t i = 0; i < count; ++i) {
            float r[16];
            for (int j = 0; j < 12; ++j) {
                r[j] = lerp1(ab, alpha, prev[i].m[j], cur[i].m[j]);
                ok = ok && std::isfinite(r[j]);
            }
            r[12] = 0.0f; r[13] = 0.0f; r[14] = 0.0f; r[15] = 1.0f;
            if (write) std::memcpy(dst[i].m, r, sizeof r);
        }
    };
    mats(S.snap_mu, S.mat_u, m.total_nodes, write ? out->node_matrices_unscaled : nullptr);
    mats(S.snap_ms, S.mat_s, m.total_nodes, write ? out->node_matrices_scaled : nullptr);
    if (m.total_terminals > 0) {
        mats(S.snap_tu, S.term_u, m.total_terminals, write ? out->terminal_matrices_unscaled : nullptr);
        mats(S.snap_ts, S.term_s, m.total_terminals, write ? out->terminal_matrices_scaled : nullptr);
    }
    return ok;
}

}

MiyuraStatus time_adapter_run(MiyuraInstance* inst, const FrameView& f, MiyuraFrameOutput* out,
                              uint32_t* out_substeps) {
    const Model& m = inst->model;
    uint8_t* cand = inst->candidate;
    std::memcpy(cand, inst->state, inst->state_bytes);
    stats_begin(inst, MIYURA_STATS_SOURCE_ADVANCE);
    const StateView S = make_state_view(inst->layout, cand);
    const MiyuraTimeAdapterConfig& ta = inst->ta;
    const float delta = norm_zero(f.dt);

    if (*S.deferred_warmup > 0) {
        run_warmup(inst, cand, f, static_cast<uint32_t>(*S.deferred_warmup));
        *S.deferred_warmup = 0;
    }

    bool any_reset = false;
    for (uint32_t c = 0; c < m.M; ++c)
        if (f.chain(c).reset_mode != 0) any_reset = true;

    uint32_t substeps = 0;
    bool direct_copy = true;
    bool snapshot_out = false;
    float alpha = 0.0f;

    const bool is_teleport = detect_teleport(inst, m, S, f);
    uint8_t ovr[MIYURA_MAX_CHAINS] = {};

    KernelOpts o;
    o.increment_steps = true;
    o.stats = inst->stats_candidate.chains;

    if (is_teleport) {
        *S.accumulator = 0.0f;
        for (uint32_t c = 0; c < m.M; ++c) {
            uint8_t rm = f.chain(c).reset_mode;
            ovr[c] = (rm == 0) ? 1 : rm;
        }
        o.dt = 0.0f;
        o.pause = f.pause;
        o.reset_override = ovr;
        step_kernel(inst, cand, f, o);
        write_snapshot(m, S);
        update_prev_ext(m, S, f);
        substeps = 1;
    } else if (f.pause == 1) {
        if (any_reset) *S.accumulator = 0.0f;
        o.dt = 0.0f;
        o.pause = 1;
        step_kernel(inst, cand, f, o);
        if (any_reset) write_snapshot(m, S);
        update_prev_ext(m, S, f);
        substeps = 1;
    } else if (ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP ||
               ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY) {
        const float h = ta.fixed_step_ref_frames;
        const float cap = static_cast<float>(ta.max_substeps) * h;
        const float delta_ref = delta * ta.ref_frame_rate_hz;
        const float acc_raw = *S.accumulator + delta_ref;
        if (!std::isfinite(delta_ref) || !std::isfinite(acc_raw)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
        const float acc_work = (acc_raw > cap) ? cap : acc_raw;
        const float e1 = (acc_raw > cap) ? (acc_raw - cap) : 0.0f;
        float e2 = 0.0f;
        const float qn = acc_work / h;
        uint32_t n;
        if (!(qn < 4294967040.0f)) n = ta.max_substeps;
        else n = static_cast<uint32_t>(qn);
        if (n > ta.max_substeps) n = ta.max_substeps;
        float nh = static_cast<float>(n) * h;
        float acc_next = acc_work - nh;
        if (acc_next < 0.0f) acc_next = 0.0f;
        if (acc_next >= h && n < ta.max_substeps) {
            n = n + 1;
            float t = acc_next - h;
            acc_next = (t > 0.0f) ? t : 0.0f;
        } else if (acc_next >= h && n == ta.max_substeps) {
            e2 = acc_next;
            acc_next = 0.0f;
        }
        if (e1 > 0.0f || e2 > 0.0f) stats_time_drop(inst, e1 + e2, MIYURA_TIME_DROP_BACKLOG);

        if (n == 0 && any_reset) {
            o.dt = 0.0f;
            o.pause = 0;
            step_kernel(inst, cand, f, o);
            *S.accumulator = 0.0f;
            write_snapshot(m, S);
            update_prev_ext(m, S, f);
            substeps = 1;
        } else {
            for (uint32_t k = 0; k < n; ++k) {
                if (k == n - 1) write_snapshot(m, S);
                o.dt = h;
                o.pause = 0;
                if (k == 0) {
                    o.reset_override = nullptr;
                    o.suppress_reset_poses = false;
                } else {
                    std::memset(ovr, 0, sizeof ovr);
                    o.reset_override = ovr;
                    o.suppress_reset_poses = true;
                }
                step_kernel(inst, cand, f, o);
            }
            *S.accumulator = acc_next;
            update_prev_ext(m, S, f);
            substeps = n;
            alpha = clamp(acc_next / h, 0.0f, 1.0f);
            if (!(*S.has_interp == 0 || alpha == 0.0f || any_reset)) direct_copy = false;
            else if (ta.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY && *S.has_interp == 1 &&
                     !any_reset && alpha == 0.0f)
                snapshot_out = true;
        }
    } else {
        const float delta_raw = delta * ta.ref_frame_rate_hz;
        if (!std::isfinite(delta_raw)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
        float step = (delta_raw > ta.max_variable_step_ref_frames) ? ta.max_variable_step_ref_frames : delta_raw;
        if (delta_raw > ta.max_variable_step_ref_frames)
            stats_time_drop(inst, delta_raw - ta.max_variable_step_ref_frames, MIYURA_TIME_DROP_STEP_CLAMP);
        step = norm_zero(step);
        o.dt = step;
        o.pause = 0;
        step_kernel(inst, cand, f, o);
        update_prev_ext(m, S, f);
        substeps = 1;
    }

    if (!state_all_finite(inst, cand)) return MIYURA_ERR_NON_FINITE_COMPUTATION;
    if (!direct_copy && !interp_pass(m, S, alpha, nullptr, false)) return MIYURA_ERR_NON_FINITE_COMPUTATION;

    std::memcpy(inst->state, cand, inst->state_bytes);
    stats_commit(inst, substeps, *S.completed_steps);
    if (snapshot_out) {
        write_snapshot_output(m, make_state_view(inst->layout, inst->state), out);
    } else if (direct_copy) {
        write_output(inst, inst->state, out);
    } else {
        interp_pass(m, S, alpha, out, true);
    }
    if (out_substeps) *out_substeps = substeps;
    return MIYURA_OK;
}

}
