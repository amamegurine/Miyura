// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once
#include "topo/context.h"

namespace miyura_rig {

// Shared by the lifecycle and step translation units.
inline bool session_fail(Error& e, uint32_t code, uint32_t kind = OBJ_SESSION) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    return false;
}

inline bool unit_float(float v) { return finite_f(v) && v >= 0.0f && v <= 1.0f; }

void default_session_config(MiyuraRigSessionConfig& out);
void default_step_options(MiyuraRigStepOptions& out);

// Deep-copies the built model of the context, patches the session configuration into the Core descriptors and creates the instance.
// identity == nullptr: the 2.0 path (miyura_create: profile 3, REFERENCE, no extensions); otherwise miyura_create_ex
// with that identity (the caller has checked struct_size and profile_version).
// from_build: profile 3 with run_mode, the extension selection and parameter blocks of the context's build (identity
// must be nullptr); without enabled extensions in REFERENCE mode it is exactly the 2.0 path.
struct SessionFromBuild {
    uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE;
};
bool session_make(const Context& c, const MiyuraRigSessionConfig& cfg, const MiyuraRigSessionIdentity* identity,
                  MiyuraRigSession*& out, Error& err, const SessionFromBuild* from_build = nullptr);
// Hot update from the context's build (session_update.cpp). No heap allocation; on failure the session is unchanged.
bool session_update_params(MiyuraRigSession& s, const Context& c, Error& err);
void session_free(MiyuraRigSession* s);

// A root slot on or below another body's simulated bone (session_nest.cpp).
void nest_create(MiyuraRigSession& s, const Skeleton& sk);  // topology and storage; allocates
void nest_activate(MiyuraRigSession& s);                    // which slots and rows, from the body flags; no allocation
void nest_carry(MiyuraRigSession& s);                       // moves the converted root_m of the carried slots
M4 nest_displayed_parent(const MiyuraRigSession& s, uint32_t bone);
M4 nest_show(MiyuraRigSession& s, size_t row, const M4& parent, const M4& local);  // the local transform as displayed
double nest_commit(MiyuraRigSession& s);                    // after all rows are shown: E for the next step; how far it moved
size_t nest_bytes(const MiyuraRigSession& s);  // what a snapshot holds after the core's bytes
void nest_save(const MiyuraRigSession& s, uint8_t* dst);
bool nest_split(const uint8_t* buf, size_t size, size_t& bytes);  // how many of a snapshot's last bytes are ours; false: damaged
void nest_load(MiyuraRigSession& s, const uint8_t* src, size_t bytes);

bool session_set_ground(MiyuraRigSession& s, const MiyuraRigGround* g, Error& err);

// One frame. No heap allocation. Nothing is written to out_* on failure.
bool session_step(MiyuraRigSession& s, const void* in_matrices, const void* arm_world, const MiyuraRigStepOptions* opts,
                  float* out_quats, float* out_pos, Error& err);

// Core warm-up from one pose (miyura_warmup). No heap allocation; on failure the core state is unchanged.
bool session_warmup(MiyuraRigSession& s, const void* in_matrices, const void* arm_world, uint32_t steps, Error& err);

bool session_bake(MiyuraRigSession& s, const void* in_all, const void* arm_all, const MiyuraRigStepOptions* opts_all,
                  uint32_t n_frames, float* out_quats_all, float* out_pos_all, Error& err);

// Level-1 subdivision debug mesh converted back to the host frame.
MiyuraStatus session_debug_mesh(const MiyuraRigSession& s, uint32_t sheet, MiyuraSheetDebugParticle* p, uint32_t cap_p,
                                uint32_t* n_p, MiyuraSheetDebugEdge* e, uint32_t cap_e, uint32_t* n_e);

}  // namespace miyura_rig
