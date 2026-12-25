// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstring>
#include <new>

#include "build/build.h"
#include "session/session.h"

namespace miyura_rig {

void default_session_config(MiyuraRigSessionConfig& c) {
    std::memset(&c, 0, sizeof(c));
    c.struct_size = sizeof(MiyuraRigSessionConfig);
    c.time_policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    c.max_substeps = 4u;
    c.input_space = MIYURA_RIG_INPUT_SPACE_WORLD;
    c.initial_warmup_steps = 0u;
    c.fixed_dt_seconds = 1.0f / 60.0f;
    c.max_dt_clamp = 0.1f;
    c.time_scale = 1.0f;
    c.root_linear_inertia_scale = 1.0f;
    c.root_angular_inertia_scale = 1.0f;
}

void default_step_options(MiyuraRigStepOptions& o) {
    std::memset(&o, 0, sizeof(o));
    o.struct_size = sizeof(MiyuraRigStepOptions);
    o.dt_seconds = 1.0f / 60.0f;
    o.override_linear_inertia_scale = 1.0f;
}

void session_free(MiyuraRigSession* s) {
    if (!s) return;
    if (s->inst) miyura_destroy(s->inst);
    delete s;
}

bool session_make(const Context& c, const MiyuraRigSessionConfig& cfg, const MiyuraRigSessionIdentity* identity,
                  MiyuraRigSession*& out, Error& err, const SessionFromBuild* from_build) {
    out = nullptr;
    if (!c.built) return session_fail(err, CODE_WRONG_STATE, OBJ_MODEL);
    if (cfg.struct_size != sizeof(MiyuraRigSessionConfig) || (cfg.flags & ~MIYURA_RIG_SESSION_FLAGS_KNOWN) != 0u || cfg.reserved0 != 0u ||
        cfg.time_policy > MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED || cfg.max_substeps < 1u || cfg.max_substeps > 64u ||
        cfg.input_space > MIYURA_RIG_INPUT_SPACE_ARMATURE || cfg.initial_warmup_steps > MIYURA_MAX_WARMUP_STEPS ||
        !finite_f(cfg.fixed_dt_seconds) || !(cfg.fixed_dt_seconds > 0.0f) || !finite_f(cfg.max_dt_clamp) ||
        !(cfg.max_dt_clamp > 0.0f) || !finite_f(cfg.time_scale) || cfg.time_scale < 0.0f || cfg.time_scale > 4.0f ||
        !unit_float(cfg.root_linear_inertia_scale) || !unit_float(cfg.root_angular_inertia_scale))
        return session_fail(err, CODE_BAD_SESSION_CONFIG);

    MiyuraRigSession* s = new (std::nothrow) MiyuraRigSession();
    if (!s) return session_fail(err, CODE_LIMIT_EXCEEDED);
    s->model = c.model;
    if (!from_build) s->model.ext.clear();  // the 2.0 / explicit-identity paths do not take the build's blocks
    // a session from an asset model has no preset source for new parameters (asset mode)
    s->updatable = !c.asset_mode && (from_build != nullptr || !identity || identity->extension_count == 0u);
    s->build_ext = from_build != nullptr;
    s->conv = c.conv;
    s->bone_count = static_cast<uint32_t>(c.skel.bones.size());
    s->cfg = cfg;
    rebind_model(s->model);
    // Per-group preset scale (built into the model) times the session-wide scale; both in [0, 1].
    for (MiyuraChainDesc& d : s->model.core_chains) {
        d.root_linear_inertia_scale *= cfg.root_linear_inertia_scale;
        d.root_angular_inertia_scale *= cfg.root_angular_inertia_scale;
    }
    for (MiyuraSheetDesc& d : s->model.core_sheets) {
        d.root_linear_inertia_scale *= cfg.root_linear_inertia_scale;
        d.root_angular_inertia_scale *= cfg.root_angular_inertia_scale;
    }
    s->tc = MiyuraTimeConfig{};
    s->tc.struct_size = sizeof(MiyuraTimeConfig);
    s->tc.policy = cfg.time_policy;
    s->tc.max_substeps = cfg.max_substeps;
    s->tc.fixed_dt_seconds = cfg.fixed_dt_seconds;
    s->tc.max_dt_clamp = cfg.max_dt_clamp;
    s->tc.time_scale = cfg.time_scale;
    s->tc.flags = (cfg.flags & MIYURA_RIG_SESSION_FLAG_DROP_LATE_TIME) ? MIYURA_TIME_FLAG_CATCHUP_CLAMP : 0u;
    fill_model_desc(s->model, cfg.initial_warmup_steps, &s->tc, s->desc);
    MiyuraStatus st;
    if (from_build && !(s->model.ext.empty() && from_build->run_mode == MIYURA_RUN_MODE_REFERENCE)) {
        MiyuraExtensionSelect sel[kRigExtCount];
        MiyuraExtensionParams items[kRigExtCount];
        ext_param_items(s->model, sel, items);
        MiyuraExtensionParamSet set{};
        set.struct_size = sizeof set;
        set.count = static_cast<uint32_t>(s->model.ext.size());
        set.items = items;
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = from_build->run_mode;
        ci.extension_count = set.count;
        ci.extensions = set.count ? sel : nullptr;
        ci.model = &s->desc;
        ci.ext_params = set.count ? &set : nullptr;
        st = miyura_create_ex(&ci, &s->inst, nullptr);
    } else if (!identity) {
        st = miyura_create(&s->desc, &s->inst);
    } else {
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = identity->profile_version;
        ci.run_mode = identity->run_mode;
        ci.extension_count = identity->extension_count;
        ci.extensions = identity->extensions;
        ci.model = &s->desc;
        st = miyura_create_ex(&ci, &s->inst, nullptr);
    }
    if (st != MIYURA_OK || !s->inst) {
        session_fail(err, core_detail_code(st, CODE_CORE_REJECTED), OBJ_SESSION);
        err.core_status = static_cast<int32_t>(st);
        delete s;
        return false;
    }
    const BuiltModel& m = s->model;
    s->root_m.assign(m.root_slot_bone.size() * 16u, 0.0f);
    s->pose_root_m = s->root_m;
    s->coll_m.assign(m.collider_slot_bone.size() * 16u, 0.0f);
    s->out_chain.assign(static_cast<size_t>(m.total_chain_nodes) * 16u, 0.0f);
    s->out_sheet.assign(static_cast<size_t>(m.total_sheet_nodes) * 16u, 0.0f);
    s->world.assign(m.out_rows.size(), M4());
    s->chain_first.assign(m.chain_count, 0u);
    s->sheet_first.assign(m.sheet_count, 0u);
    uint32_t acc = 0;
    for (uint32_t i = 0; i < m.chain_count; ++i) {
        s->chain_first[i] = acc;
        acc += m.bodies[i].rows;
    }
    acc = 0;
    for (uint32_t i = 0; i < m.sheet_count; ++i) {
        s->sheet_first[i] = acc;
        acc += m.bodies[m.chain_count + i].rows * m.bodies[m.chain_count + i].cols;
    }
    s->row_src.assign(m.out_rows.size(), 0u);
    s->out_info.assign(m.out_rows.size(), MiyuraRigOutputBone{});
    for (size_t i = 0; i < m.out_rows.size(); ++i) {
        const OutRow& r = m.out_rows[i];
        s->row_src[i] = (r.body_kind == MIYURA_BODY_KIND_CHAIN ? s->chain_first[r.body_index] : s->sheet_first[r.body_index]) + r.node_index;
        s->out_info[i].bone = r.bone;
        s->out_info[i].body_kind = r.body_kind;
        s->out_info[i].body_index = r.body_index;
        s->out_info[i].node_index = r.node_index;
    }
    nest_create(*s, c.skel);
    size_t bytes = 0;
    if (miyura_snapshot_size(s->inst, &bytes) == MIYURA_OK) s->state_bytes = static_cast<uint32_t>(bytes);
    s->staging = s->model;  // same shape, so a hot update only copies into it
    rebind_model(s->staging);

    s->fin = MiyuraFrameInput{};
    s->fin.struct_size = sizeof(MiyuraFrameInput);
    s->fin.root_transform_count = static_cast<uint32_t>(m.root_slot_bone.size());
    s->fin.collider_transform_count = static_cast<uint32_t>(m.collider_slot_bone.size());
    s->fin.root_transforms_4x4 = s->root_m.empty() ? nullptr : s->root_m.data();
    s->fin.collider_transforms_4x4 = s->coll_m.empty() ? nullptr : s->coll_m.data();
    s->fout = MiyuraFrameOutput{};
    s->fout.struct_size = sizeof(MiyuraFrameOutput);
    s->fout.chain_node_capacity = m.total_chain_nodes;
    s->fout.sheet_bone_capacity = m.total_sheet_nodes;
    s->fout.out_chain_transforms_4x4 = s->out_chain.empty() ? nullptr : s->out_chain.data();
    s->fout.out_sheet_bone_transforms_4x4 = s->out_sheet.empty() ? nullptr : s->out_sheet.data();
    out = s;
    return true;
}

bool session_set_ground(MiyuraRigSession& s, const MiyuraRigGround* g, Error& err) {
    if (!g || g->flags == 0u) {
        s.has_ground = false;
        return true;
    }
    if (g->struct_size != sizeof(MiyuraRigGround) || (g->flags & ~MIYURA_RIG_GROUND_FLAGS_KNOWN) != 0u)
        return session_fail(err, CODE_BAD_STEP_OPTIONS);
    for (int k = 0; k < 3; ++k)
        if (!finite_d(g->point[k]) || !finite_d(g->normal[k])) return session_fail(err, CODE_NON_FINITE_INPUT);
    if (!finite_d(g->margin) || g->margin < 0.0 || !unit_float(g->restitution) || !unit_float(g->static_friction) ||
        !unit_float(g->dynamic_friction) || !finite_f(g->stiffness_scale) || !(g->stiffness_scale > 0.0f) ||
        g->stiffness_scale > 1.0f)
        return session_fail(err, CODE_BAD_STEP_OPTIONS);
    double n_host[3] = {g->normal[0], g->normal[1], g->normal[2]};
    double n_auth[3], p_auth[3];
    convert_dir_d(s.conv, n_host, n_auth);
    double p_host[3] = {g->point[0], g->point[1], g->point[2]};
    convert_point_d(s.conv, p_host, p_auth);
    const V3 n = norm3(v3(n_auth[0], n_auth[1], n_auth[2]), v3(0.0, 0.0, 0.0));
    if (!(len3(n) > 0.5)) return session_fail(err, CODE_BAD_STEP_OPTIONS);
    s.ground = MiyuraGroundPlane{};
    s.ground.struct_size = sizeof(MiyuraGroundPlane);
    s.ground.flags = MIYURA_GROUND_FLAG_ENABLED | ((g->flags & MIYURA_RIG_GROUND_FLAG_TANGENT_FRICTION) ? MIYURA_GROUND_FLAG_TANGENT_FRICTION : 0u);
    s.ground.normal[0] = to_f32(n.x);
    s.ground.normal[1] = to_f32(n.y);
    s.ground.normal[2] = to_f32(n.z);
    s.ground.offset = to_f32(dot3(n, v3(p_auth[0], p_auth[1], p_auth[2])));
    s.ground.margin = to_f32(g->margin * s.conv.unit_scale);
    s.ground.restitution = g->restitution;
    s.ground.static_friction = g->static_friction;
    s.ground.dynamic_friction = g->dynamic_friction;
    s.ground.stiffness_scale = g->stiffness_scale;
    s.has_ground = true;
    return true;
}

}  // namespace miyura_rig
