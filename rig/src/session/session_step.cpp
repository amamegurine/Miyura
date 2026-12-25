// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cstdint>

#include "build/build.h"
#include "session/session.h"

namespace miyura_rig {

namespace {

M4 m4_from_d(const double a[16]) {
    M4 r;
    for (int i = 0; i < 16; ++i) r.m[i] = a[i];
    return r;
}

// Host-frame rotation: R_host = S^T R_auth S, where S maps host axes to authority axes (signed permutation).
Quat host_quat(const HostConvention& c, const M4& r) {
    M4 h;
    for (int j = 0; j < 3; ++j)
        for (int k = 0; k < 3; ++k) {
            const double v = r.m[4 * j + k];
            h.m[4 * c.perm[j] + c.perm[k]] = (c.sign[j] * c.sign[k] > 0) ? v : -v;
        }
    return quat_from_m4(h);
}

void host_vec(const HostConvention& c, const V3& v, double inv_unit, float out[3]) {
    const double a[3] = {v.x, v.y, v.z};
    double h[3] = {0.0, 0.0, 0.0};
    for (int j = 0; j < 3; ++j) h[c.perm[j]] = (c.sign[j] > 0 ? a[j] : -a[j]) * inv_unit;
    out[0] = to_f32(h[0]);
    out[1] = to_f32(h[1]);
    out[2] = to_f32(h[2]);
}

bool check_options(const MiyuraRigStepOptions& o) {
    if (o.struct_size != sizeof(MiyuraRigStepOptions)) return false;
    if ((o.flags & ~MIYURA_RIG_STEP_FLAGS_KNOWN) != 0u) return false;
    if (o.reserved0 != 0u || o.reserved1 != 0u) return false;
    if (!finite_f(o.dt_seconds) || o.dt_seconds < 0.0f) return false;
    if (!unit_float(o.override_linear_inertia_scale)) return false;
    if (!finite_d(o.sim_time_seconds)) return false;
    if ((o.wind_flags & ~MIYURA_RIG_WIND_FLAGS_KNOWN) != 0u) return false;
    if (o.warmup_steps_override > MIYURA_MAX_WARMUP_STEPS) return false;
    const float w[] = {o.wind_velocity_mps[0], o.wind_velocity_mps[1], o.wind_velocity_mps[2], o.gust_amplitude_mps,
                       o.gust_freq_hz,         o.turbulence_amplitude_mps, o.turbulence_freq_hz, o.spatial_wave_number,
                       o.phase_offset_rad};
    for (float v : w)
        if (!finite_f(v)) return false;
    return true;
}

// Root and collider slot matrices of one input pose into s.root_m / s.coll_m (scratch, rewritten every call).
// carry: false on a reset frame (the slots are the input then).
uint32_t convert_inputs(MiyuraRigSession& s, const void* in, const void* arm, bool carry, int32_t& bad_bone) {
    const HostConvention& cv = s.conv;
    const BuiltModel& m = s.model;
    const size_t esz = cv.element_type == MIYURA_RIG_ELEMENT_FLOAT64 ? 8u : 4u;
    const uint8_t* base = static_cast<const uint8_t*>(in);
    bad_bone = -1;
    double A[4][4] = {};
    double ta[3] = {};
    double arm_scale = 1.0;
    const bool armature = s.cfg.input_space == MIYURA_RIG_INPUT_SPACE_ARMATURE;
    if (armature) {
        if (!arm) return CODE_BAD_MATRIX;
        const uint32_t code = validate_arm_world_d(cv, arm, A, ta, arm_scale);
        if (code != CODE_NONE) return code;
    }
    auto convert_slot = [&](uint32_t bone, float* dst) -> uint32_t {
        const void* p = base + static_cast<size_t>(bone) * 16u * esz;
        return armature ? convert_armature_matrix_fast(cv, A, ta, p, dst) : convert_matrix_fast(cv, p, dst);
    };
    for (size_t k = 0; k < m.root_slot_bone.size(); ++k) {
        const uint32_t code = convert_slot(m.root_slot_bone[k], &s.root_m[k * 16u]);
        if (code != CODE_NONE) {
            bad_bone = static_cast<int32_t>(m.root_slot_bone[k]);
            return code;
        }
    }
    for (size_t k = 0; k < m.collider_slot_bone.size(); ++k) {
        float* dst = &s.coll_m[k * 16u];
        if (m.collider_slot_bone[k] == MIYURA_RIG_BONE_NONE) {  // static world slot
            for (int e = 0; e < 16; ++e) dst[e] = m.collider_slot_off[k * 16u + static_cast<size_t>(e)];
            continue;
        }
        const uint32_t code = convert_slot(m.collider_slot_bone[k], dst);
        if (code != CODE_NONE) {
            bad_bone = static_cast<int32_t>(m.collider_slot_bone[k]);
            return code;
        }
        if (!m.collider_slot_has_off.empty() && m.collider_slot_has_off[k]) apply_slot_offset(dst, &m.collider_slot_off[k * 16u]);
    }
    if (s.nested) {
        for (size_t k = 0; k < s.nest_bone.size(); ++k) {
            const uint32_t code = convert_slot(s.nest_bone[k], &s.nest_in[k * 16u]);
            if (code != CODE_NONE) {
                bad_bone = static_cast<int32_t>(s.nest_bone[k]);
                return code;
            }
        }
        if (carry && s.nest_has_E) nest_carry(s);
    }
    return CODE_NONE;
}

// The core's node frames now belong to the roots of this call.
void take_pose(MiyuraRigSession& s) {
    std::copy(s.root_m.begin(), s.root_m.end(), s.pose_root_m.begin());
    s.posed = s.started = true;
    s.nest_posed = false;  // write_rows sets it once the displayed parents of this pose are recorded
}

// Core node frames -> host-frame local bone transforms. take: the frames belong to the roots of this call. out_q NULL:
// only what the session keeps (world, and where a nested session's bones are shown).
void write_rows(MiyuraRigSession& s, bool take, float* out_q, float* out_p) {
    const HostConvention& cv = s.conv;
    const BuiltModel& m = s.model;
    const std::vector<float>& parents = s.posed ? s.pose_root_m : s.root_m;
    const bool own_rest = cv.output_rotation_ref == MIYURA_RIG_OUTPUT_REL_OWN_REST;
    const bool xyzw = cv.quat_order == MIYURA_RIG_QUAT_XYZW;
    const double inv_unit = 1.0 / cv.unit_scale;
    // A first row under a simulated bone is written against its parent as the host displays it in this frame, so that the
    // solver's world rotation is what shows: the parent is that output row itself, or a plain bone below it, whose input
    // locals nest_displayed_parent composes onto the row. Without a substep the parent of the last pose stays, as
    // pose_root_m does, and the bone follows it.
    for (size_t k = 0; k < m.out_rows.size(); ++k) {
        const size_t i = s.nested ? s.nest_order[k] : k;  // a displayed parent needs the rows above it
        const OutRow& o = m.out_rows[i];
        const float* f = o.body_kind == MIYURA_BODY_KIND_CHAIN ? &s.out_chain[static_cast<size_t>(s.row_src[i]) * 16u]
                                                               : &s.out_sheet[static_cast<size_t>(s.row_src[i]) * 16u];
        const M4 F = m4_from_f(f);
        const M4 n2b = m4_from_d(o.n2b);
        const M4 W = m4_mul(F, n2b);
        s.world[i] = W;
        M4 P;
        if (o.parent_row >= 0) P = s.world[static_cast<size_t>(o.parent_row)];
        else if (o.anchor_slot >= 0) P = m4_from_f(&parents[static_cast<size_t>(o.anchor_slot) * 16u]);
        M4 shown_parent;
        if (s.nested) {
            shown_parent = nest_displayed_parent(s, o.bone);
            if (s.nest_row[i]) {
                if (take) s.nest_pose[i] = shown_parent;
                P = take || (s.posed && s.nest_posed) ? s.nest_pose[i] : shown_parent;
            }
        }
        M4 L = m4_mul(m4_rigid_inv(P), W);
        if (s.nested) {
            const M4 h = nest_show(s, i, shown_parent, L);
            if (s.nest_row[i]) L = h;  // the root sits on the shown parent: the lag of the solver's root is not a location
        }
        if (!out_q) continue;
        V3 t = m4_pos(L);
        if (own_rest) {
            const M4 R0 = m4_from_d(o.rest_local);
            const M4 R0i = m4_rigid_inv(R0);
            // rotation relative to the own rest frame; translation expressed in the rest frame
            M4 rel = m4_mul(R0i, L);
            const V3 d = t - m4_pos(R0);
            const V3 tr = m4_dir(R0i, d);
            L = rel;
            t = tr;
        }
        Quat q = host_quat(cv, L);
        if (q.w < 0.0) {
            q.w = -q.w; q.x = -q.x; q.y = -q.y; q.z = -q.z;
        }
        float* qo = out_q + i * 4u;
        if (xyzw) {
            qo[0] = to_f32(q.x); qo[1] = to_f32(q.y); qo[2] = to_f32(q.z); qo[3] = to_f32(q.w);
        } else {
            qo[0] = to_f32(q.w); qo[1] = to_f32(q.x); qo[2] = to_f32(q.y); qo[3] = to_f32(q.z);
        }
        if (out_p) host_vec(cv, t, inv_unit, out_p + i * 3u);
    }
    if (s.nested) {
        if (take) s.nest_posed = true;
        s.nest_moved = nest_commit(s);
    }
}

// After a warm-up of a nested session. It holds the roots where they are, so a chain on a simulated bone has settled below
// the input pose and would jump on the next frame. Again with its root where its parent hangs now, until that place stays:
// one round a level of nesting.
MiyuraStatus settle_nested(MiyuraRigSession& s, const void* in, const void* arm, uint32_t steps) {
    MiyuraFrameInput& fi = s.fin;
    const uint32_t flags = fi.flags;
    MiyuraStatus st = MIYURA_OK;
    for (int round = 0;; ++round) {
        fi.flags = MIYURA_FRAME_FLAG_SKIP_SOLVE;
        st = miyura_step(s.inst, &fi, &s.fout);
        if (st != MIYURA_OK) break;
        take_pose(s);
        write_rows(s, true, nullptr, nullptr);
        if (s.nest_moved <= 3.0e-3 || round == 6) break;
        int32_t bone = -1;
        convert_inputs(s, in, arm, true, bone);  // checked by the caller
        fi.flags = 0u;
        st = miyura_warmup(s.inst, &fi, steps);
        if (st != MIYURA_OK) break;
    }
    fi.flags = flags;
    return st;
}

}  // namespace

bool session_warmup(MiyuraRigSession& s, const void* in, const void* arm, uint32_t steps, Error& err) {
    if (!in) return session_fail(err, CODE_BAD_MATRIX, OBJ_FRAME);
    if (steps > MIYURA_MAX_WARMUP_STEPS) return session_fail(err, CODE_LIMIT_EXCEEDED, OBJ_FRAME);
    int32_t bone = -1;
    const uint32_t code = convert_inputs(s, in, arm, true, bone);
    if (code != CODE_NONE) {
        session_fail(err, code, OBJ_FRAME);
        err.bone_index = bone;
        return false;
    }
    // the pose of the next frame: default time, no wind, the session ground
    MiyuraRigStepOptions def;
    default_step_options(def);
    MiyuraFrameInput& fi = s.fin;
    fi.flags = 0u;
    fi.dt_seconds = def.dt_seconds;
    fi.override_linear_inertia_scale = def.override_linear_inertia_scale;
    fi.sim_time_seconds = def.sim_time_seconds;
    fi.frame_index = def.frame_index;
    fi.warmup_steps_override = 0u;
    fi.ground_override = s.has_ground ? &s.ground : nullptr;
    fi.wind = nullptr;
    MiyuraStatus st = miyura_warmup(s.inst, &fi, steps);
    if (st == MIYURA_OK && s.nested && steps > 0u) st = settle_nested(s, in, arm, steps);
    if (st != MIYURA_OK) {
        session_fail(err, core_detail_code(st, CODE_CORE_RUNTIME_ERROR), OBJ_FRAME);
        err.core_status = static_cast<int32_t>(st);
        return false;
    }
    take_pose(s);
    return true;
}

bool session_step(MiyuraRigSession& s, const void* in, const void* arm, const MiyuraRigStepOptions* opts, float* out_q,
                  float* out_p, Error& err) {
    MiyuraRigStepOptions def;
    if (!opts) {
        default_step_options(def);
        opts = &def;
    }
    const int64_t frame = static_cast<int64_t>(opts->frame_index);
    auto bad = [&](uint32_t code, int32_t bone = -1) {
        session_fail(err, code, OBJ_FRAME);
        err.frame_index = frame;
        err.bone_index = bone;
        return false;
    };
    if (!in || !out_q) return bad(CODE_BAD_STEP_OPTIONS);
    if (!check_options(*opts)) return bad(CODE_BAD_STEP_OPTIONS);
    const HostConvention& cv = s.conv;
    {
        int32_t bone = -1;
        const uint32_t code = convert_inputs(s, in, arm, (opts->flags & MIYURA_RIG_STEP_FLAG_RESET_STATE) == 0u, bone);
        if (code != CODE_NONE) return bad(code, bone);
    }

    MiyuraFrameInput& fi = s.fin;
    fi.flags = 0u;
    if (opts->flags & MIYURA_RIG_STEP_FLAG_DIAG_RESIDUALS) fi.flags |= MIYURA_FRAME_FLAG_DIAG_RESIDUALS;
    if (opts->flags & MIYURA_RIG_STEP_FLAG_RESET_STATE) fi.flags |= MIYURA_FRAME_FLAG_RESET_STATE;
    if (opts->flags & MIYURA_RIG_STEP_FLAG_RESET_TO_POSE) fi.flags |= MIYURA_FRAME_FLAG_RESET_TO_POSE;
    if (opts->flags & MIYURA_RIG_STEP_FLAG_PAUSE) fi.flags |= MIYURA_FRAME_FLAG_PAUSE;
    if (opts->flags & MIYURA_RIG_STEP_FLAG_OVERRIDE_LINEAR_INERTIA) fi.flags |= MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA;
    fi.dt_seconds = opts->dt_seconds;
    fi.override_linear_inertia_scale = opts->override_linear_inertia_scale;
    fi.sim_time_seconds = opts->sim_time_seconds;
    fi.frame_index = opts->frame_index;
    fi.warmup_steps_override = opts->warmup_steps_override;
    fi.ground_override = s.has_ground ? &s.ground : nullptr;
    if (opts->wind_flags & MIYURA_RIG_WIND_FLAG_ENABLED) {
        MiyuraWindFieldDesc& w = s.wind;
        w = MiyuraWindFieldDesc{};
        w.struct_size = sizeof(MiyuraWindFieldDesc);
        w.flags = opts->wind_flags;
        const double wh[3] = {static_cast<double>(opts->wind_velocity_mps[0]), static_cast<double>(opts->wind_velocity_mps[1]),
                              static_cast<double>(opts->wind_velocity_mps[2])};
        double wa[3];
        convert_dir_d(cv, wh, wa);
        w.base_velocity_mps[0] = to_f32(wa[0]);
        w.base_velocity_mps[1] = to_f32(wa[1]);
        w.base_velocity_mps[2] = to_f32(wa[2]);
        w.gust_amplitude_mps = opts->gust_amplitude_mps;
        w.gust_freq_hz = opts->gust_freq_hz;
        w.spatial_wave_number = opts->spatial_wave_number;
        w.turbulence_amplitude_mps = opts->turbulence_amplitude_mps;
        w.turbulence_freq_hz = opts->turbulence_freq_hz;
        w.phase_offset_rad = opts->phase_offset_rad;
        w.seed = opts->wind_seed;
        fi.wind = &w;
    } else {
        fi.wind = nullptr;
    }

    const MiyuraStatus st = miyura_step(s.inst, &fi, &s.fout);
    if (st != MIYURA_OK) {
        bad(core_detail_code(st, CODE_CORE_RUNTIME_ERROR));  // the core rolled back, nothing is written
        err.core_status = static_cast<int32_t>(st);
        return false;
    }

    if (s.nested && (fi.flags & MIYURA_FRAME_FLAG_RESET_STATE) != 0u) {  // the roots of this call were the input pose's
        std::fill(s.nest_E.begin(), s.nest_E.end(), M4());
        s.nest_has_E = false;
    }

    MiyuraFrameStats stats{};
    stats.struct_size = sizeof stats;
    const bool stepped = miyura_read_stats(s.inst, MIYURA_BODY_KIND_ALL, -1, &stats) != MIYURA_OK || stats.substeps_executed > 0u;
    const bool fresh = !s.started || (fi.flags & MIYURA_FRAME_FLAG_RESET_STATE);
    const bool take = stepped || fresh;
    if (take) take_pose(s);
    const uint32_t warmed = opts->warmup_steps_override > 0u ? opts->warmup_steps_override : s.cfg.initial_warmup_steps;
    if (s.nested && fresh && warmed > 0u) {
        const MiyuraStatus ws = settle_nested(s, in, arm, warmed);
        if (ws != MIYURA_OK) {
            bad(core_detail_code(ws, CODE_CORE_RUNTIME_ERROR));
            err.core_status = static_cast<int32_t>(ws);
            return false;
        }
    }
    write_rows(s, take, out_q, out_p);
    return true;
}

bool session_bake(MiyuraRigSession& s, const void* in_all, const void* arm_all, const MiyuraRigStepOptions* opts_all,
                  uint32_t n_frames, float* out_q, float* out_p, Error& err) {
    const size_t esz = s.conv.element_type == MIYURA_RIG_ELEMENT_FLOAT64 ? 8u : 4u;
    const size_t stride = static_cast<size_t>(s.bone_count) * 16u * esz;
    const size_t n_out = s.model.out_rows.size();
    for (uint32_t i = 0; i < n_frames; ++i) {
        const void* in = static_cast<const uint8_t*>(in_all) + stride * i;
        const void* arm = arm_all ? static_cast<const uint8_t*>(arm_all) + 16u * esz * i : nullptr;
        const MiyuraRigStepOptions* o = opts_all ? &opts_all[i] : nullptr;
        if (!session_step(s, in, arm, o, out_q + n_out * 4u * i, out_p ? out_p + n_out * 3u * i : nullptr, err)) {
            if (err.frame_index < 0) err.frame_index = static_cast<int64_t>(i);
            return false;
        }
    }
    return true;
}

MiyuraStatus session_debug_mesh(const MiyuraRigSession& s, uint32_t sheet, MiyuraSheetDebugParticle* p, uint32_t cap_p,
                                uint32_t* n_p, MiyuraSheetDebugEdge* e, uint32_t cap_e, uint32_t* n_e) {
    const MiyuraStatus st = miyura_read_sheet_debug_mesh(s.inst, sheet, p, cap_p, n_p, e, cap_e, n_e);
    if (st != MIYURA_OK || !p || !n_p) return st;
    const HostConvention& c = s.conv;
    const uint32_t n = *n_p < cap_p ? *n_p : cap_p;
    const double inv_unit = 1.0 / c.unit_scale;
    for (uint32_t i = 0; i < n; ++i) {
        float* q = p[i].pos;
        const double a[3] = {static_cast<double>(q[0]), static_cast<double>(q[1]), static_cast<double>(q[2])};
        double h[3] = {0.0, 0.0, 0.0};
        for (int j = 0; j < 3; ++j) h[c.perm[j]] = c.origin[c.perm[j]] + (c.sign[j] > 0 ? a[j] : -a[j]) * inv_unit;
        q[0] = to_f32(h[0]);
        q[1] = to_f32(h[1]);
        q[2] = to_f32(h[2]);
    }
    return st;
}

}  // namespace miyura_rig
