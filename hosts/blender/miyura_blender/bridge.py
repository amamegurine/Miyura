# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""ctypes binding of the Miyura Rig ABI 2.x (miyura.dll). Every structure is checked against the header layout at import.
Capability probe: the add-on is written for Rig ABI 2.1.2 on core ABI 2.1+; an older 2.x library keeps the 2.0 functions and the
newer features report the version they need instead of failing."""
import ctypes as ct
import hashlib
import os
import shutil
import time

ABI_MAJOR = 2
NEED = (2, 1, 2)  # rig ABI major, minor, patch this add-on is written for
NEED_CORE_MAJOR, NEED_CORE_MINOR = 2, 1
OK = 0
by = ct.byref
U, I, F, D, Q, Z, P, S = ct.c_uint32, ct.c_int32, ct.c_float, ct.c_double, ct.c_int64, ct.c_size_t, ct.c_void_p, ct.c_char_p

# Status codes used by the host (MIYURA_RIG_ERR_*).
ERR_BUFFER_TOO_SMALL, ERR_UNSUPPORTED_VERSION = 8, 6


def _s(name, *fields):
    return type(name, (ct.Structure,), {"_fields_": [(n, t) for n, t in fields]})


VersionInfo = _s("VersionInfo", ("struct_size", U), ("abi_major", U), ("abi_minor", U), ("patch", U), ("core_abi_major", U),
                 ("core_abi_minor", U), ("build_id", S))
RigErr = _s("RigErr", ("struct_size", U), ("code", U), ("object_kind", U), ("object_index", I), ("chain_index", I), ("node_index", I),
            ("bone_index", I), ("core_status", I), ("frame_index", Q), ("message", ct.c_char * 160), ("path", ct.c_char * 56))
HostConvention = _s("HostConvention", ("struct_size", U), ("matrix_order", U), ("element_type", U), ("quat_order", U), ("bone_axis", U),
                    ("output_rotation_ref", U), ("flags", U), ("reserved0", U), ("axis_map", D * 9), ("unit_scale", D),
                    ("reference_origin", D * 3))
BoneEntry = _s("BoneEntry", ("name", S), ("name_len", Z), ("parent", I), ("flags", U))
SkeletonDesc = _s("SkeletonDesc", ("struct_size", U), ("bone_count", U), ("bones", P), ("rest_matrices", P), ("head_positions", P),
                  ("tail_positions", P))
SkinDesc = _s("SkinDesc", ("struct_size", U), ("vertex_count", U), ("positions", P), ("weight_offsets", P), ("weight_bones", P),
              ("weights", P))
ChainInfo = _s("ChainInfo", ("struct_size", U), ("root_bone", U), ("bone_count", U), ("node_count", U), ("anchor_bone", I),
               ("parent_chain", I), ("preset_index", I), ("solver_kind", U), ("skip_reason", U), ("flags", U),
               ("collision_layer_mask", U), ("sheet_index", I), ("sheet_column", I), ("reserved0", U * 3))
PresetInfo = _s("PresetInfo", ("struct_size", U), ("solver_kind", U), ("fabric_tier", U), ("reserved0", U), ("stiffness_rate", F),
                ("damping_rate", F), ("mass_kg", F), ("collision_margin_m", F), ("area_density", F), ("warp_compliance", F),
                ("weft_compliance", F), ("shear_compliance", F), ("bend_compliance", F), ("aero_drag", F), ("aero_lift", F),
                ("sheet_damping_rate", F))
ColliderOverride = _s("ColliderOverride", ("struct_size", U), ("bone_a", I), ("bone_b", I), ("zone_layer_mask", U), ("flags", U),
                      ("radius", F), ("margin", F), ("reserved0", U))
BuildOptions = _s("BuildOptions", ("struct_size", U), ("flags", U), ("reserved0", U * 2))
ModelCounts = _s("ModelCounts", ("struct_size", U), ("chain_count", U), ("sheet_count", U), ("collider_count", U),
                 ("root_slot_count", U), ("collider_slot_count", U), ("total_chain_nodes", U), ("total_sheet_nodes", U),
                 ("output_bone_count", U), ("skipped_chain_count", U), ("diag_collider_count", U), ("diag_pushout_count", U),
                 ("diag_adjust_count", U), ("reserved0", U * 3))
OutputBone = _s("OutputBone", ("bone", U), ("body_kind", U), ("body_index", U), ("node_index", U))
SessionConfig = _s("SessionConfig", ("struct_size", U), ("flags", U), ("time_policy", U), ("max_substeps", U), ("input_space", U),
                   ("initial_warmup_steps", U), ("fixed_dt_seconds", F), ("max_dt_clamp", F), ("time_scale", F),
                   ("root_linear_inertia_scale", F), ("root_angular_inertia_scale", F), ("reserved0", U))
StepOptions = _s("StepOptions", ("struct_size", U), ("flags", U), ("dt_seconds", F), ("override_linear_inertia_scale", F),
                 ("sim_time_seconds", D), ("frame_index", ct.c_uint64), ("warmup_steps_override", U), ("reserved0", U),
                 ("wind_velocity_mps", F * 3), ("gust_amplitude_mps", F), ("gust_freq_hz", F), ("turbulence_amplitude_mps", F),
                 ("turbulence_freq_hz", F), ("spatial_wave_number", F), ("phase_offset_rad", F), ("wind_seed", U),
                 ("wind_flags", U), ("reserved1", U))
Ground = _s("Ground", ("struct_size", U), ("flags", U), ("point", D * 3), ("normal", D * 3), ("margin", D), ("restitution", F),
            ("static_friction", F), ("dynamic_friction", F), ("stiffness_scale", F))
SessionInfo = _s("SessionInfo", ("struct_size", U), ("chain_count", U), ("sheet_count", U), ("total_chain_nodes", U),
                 ("total_sheet_nodes", U), ("skeleton_bone_count", U), ("output_bone_count", U), ("root_slot_count", U),
                 ("collider_slot_count", U), ("collider_count", U), ("state_bytes", U), ("input_space", U), ("quat_order", U),
                 ("reserved0", U * 3))
DiagCollider = _s("DiagCollider", ("struct_size", U), ("collider_index", U), ("bone_a", I), ("bone_b", I), ("zone_layer_mask", U),
                  ("source_kind", U), ("point_a", F * 3), ("point_b", F * 3), ("fit_radius", F), ("effective_radius", F),
                  ("inflation_margin", F), ("flags", U))
DiagPushout = _s("DiagPushout", ("struct_size", U), ("body_kind", U), ("body_index", U), ("node_index", U), ("bone_index", I),
                 ("flags", U), ("pushout_delta", F * 3), ("raw_penetration_m", F), ("cap_limit_m", F), ("primary_collider_index", I))
DiagAdjust = _s("DiagAdjust", ("struct_size", U), ("body_kind", U), ("body_index", U), ("collider_index", U), ("zone_layer_mask", U),
                ("body_layer_mask", U), ("filter_status", U), ("min_node_index", U), ("fit_radius", F), ("tightened_radius", F),
                ("node_exclude_mask", ct.c_uint64))
DebugParticle = _s("DebugParticle", ("struct_size", U), ("flags", U), ("grid_col", ct.c_uint16), ("grid_row", ct.c_uint16),
                   ("pos", F * 3), ("inv_mass", F), ("reserved0", U))
DebugEdge = _s("DebugEdge", ("struct_size", U), ("particle_a", U), ("particle_b", U), ("edge_kind", ct.c_uint16),
               ("flags", ct.c_uint16))
SessionIdentity = _s("SessionIdentity", ("struct_size", U), ("profile_version", U), ("run_mode", U), ("extension_count", U),
                     ("extensions", P), ("reserved0", ct.c_uint64))  # Rig ABI 2.1
# Core structures reached through the rig 2.1 entries: SessionIdentity.extensions and the two query outputs.
ExtensionSelect = _s("ExtensionSelect", ("id", U), ("version", U))
InstanceIdentity = _s("InstanceIdentity", ("struct_size", U), ("profile_version", U), ("run_mode", U), ("snapshot_format", U),
                      ("state_layout_version", U), ("extension_count", U), ("flags", U), ("reserved0", U))
DigestSet = _s("DigestSet", ("struct_size", U), ("flags", U), ("reserved0", U * 2), ("model_v2", ct.c_uint8 * 32),
               ("topology", ct.c_uint8 * 32), ("config", ct.c_uint8 * 32), ("params", ct.c_uint8 * 32))
ExtensionInfo = _s("ExtensionInfo", ("struct_size", U), ("extension_id", U), ("version", U), ("implemented", U), ("field_count", U),
                   ("reserved0", U), ("key", ct.c_char * 8), ("rule_version", U), ("default_mode", U), ("stats_bytes", U),
                   ("reserved1", U))
SessionBuildOptions = _s("SessionBuildOptions", ("struct_size", U), ("run_mode", U), ("flags", U), ("reserved0", U))
AssetExportOptions = _s("AssetExportOptions", ("struct_size", U), ("flags", U))
AssetImportOptions = _s("AssetImportOptions", ("struct_size", U), ("flags", U), ("rest_warn_m", F), ("rest_fail_m", F))
AssetInfo = _s("AssetInfo", ("struct_size", U), ("mode", U), ("profile_version", U), ("created_abi_major", U), ("created_abi_minor", U),
               ("chain_count", U), ("collision_bone_count", U), ("output_bone_count", U), ("extension_count", U),
               ("rest_warn_count", U), ("rest_max_dev_m", F), ("flags", U), ("reserved", U * 4))
ColliderDesc = _s("ColliderDesc", ("struct_size", U), ("kind", U), ("bone", U), ("source_kind", U), ("layer_mask", U), ("flags", U),
                  ("local", D * 16), ("p0", D * 3), ("p1", D * 3), ("radii", D * 3), ("surface_friction", F), ("barrier_width", F),
                  ("barrier_stiffness", F), ("one_sided_margin", F))
ChainFilter = _s("ChainFilter", ("struct_size", U), ("flags", U), ("layer_mask", U), ("reserved0", U), ("node_exclude_mask", ct.c_uint64))
X2Link = _s("X2Link", ("chain_a", U), ("chain_b", U), ("first_depth", U), ("pair_count", U), ("stiffness", F), ("max_stretch_ratio", F))
X2EffectiveLink = _s("X2EffectiveLink", ("link", X2Link), ("source", U), ("reserved0", U))
X2SuggestOptions = _s("X2SuggestOptions", ("struct_size", U), ("flags", U), ("stiffness", F), ("max_stretch_ratio", F))
ChainBuildInfo = _s("ChainBuildInfo", ("struct_size", U), ("chain", U), ("core_chain_index", I), ("requested_preset", I),
                    ("effective_preset", I), ("requested_solver", U), ("effective_solver", U), ("retreat_reason", U), ("group_id", I),
                    ("group_column", I), ("group_flags", U), ("extension_mask", U), ("x5_reference_bone", I), ("collider_sources", U),
                    ("effective_layer_mask", U), ("sheet_index", I))
PhysicsBody = _s("PhysicsBody", ("bone", U), ("kind", U), ("shape", U), ("group", U), ("ignore_mask", U), ("flags", U), ("size", D * 3),
                 ("world_matrix", D * 16), ("ref_bone_world", D * 16))
PhysicsJoint = _s("PhysicsJoint", ("body_a", U), ("body_b", U))
FrameStats = _s("FrameStats", ("struct_size", U), ("body_index", I), ("body_kind", U), ("substeps_executed", U),
                ("total_steps_completed", ct.c_uint64), ("saturation_mask", U), ("hit_counts", U * 8), ("residual_mask", U),
                ("max_residual", F * 8), ("viol_count", U * 8), ("dt_input_seconds", F), ("dt_clamped_seconds", F),
                ("dt_dropped_seconds", F), ("dt_dropped_total_seconds", F), ("active_chain_nodes", U), ("active_sheet_particles", U),
                ("active_colliders", U), ("conflict_count", U), ("reserved0", ct.c_uint64 * 4))
ExtStats = _s("ExtStats", ("words", U * 4))  # X2 / X5 / X9 / X12 statistics record (16 B), read per extension
STATS_BYTES = 192  # core MiyuraFrameStats

# Runtime layout assertions: one line per structure, matching the _Static_assert of miyura_rig.h / miyura.h.
assert ct.sizeof(VersionInfo) == 32 and ct.sizeof(RigErr) == 256 and ct.sizeof(HostConvention) == 136
assert ct.sizeof(BoneEntry) == 24 and ct.sizeof(SkeletonDesc) == 40 and ct.sizeof(SkinDesc) == 40
assert ct.sizeof(ChainInfo) == 64 and ct.sizeof(PresetInfo) == 64 and ct.sizeof(BuildOptions) == 16
assert ct.sizeof(ColliderOverride) == 32
assert ct.sizeof(ModelCounts) == 64 and ct.sizeof(OutputBone) == 16 and ct.sizeof(SessionConfig) == 48
assert ct.sizeof(StepOptions) == 88 and ct.sizeof(Ground) == 80 and ct.sizeof(SessionInfo) == 64
assert ct.sizeof(DiagCollider) == 64 and ct.sizeof(DiagPushout) == 48 and ct.sizeof(DiagAdjust) == 48
assert ct.alignment(DiagAdjust) == 8 and ct.sizeof(DebugParticle) == 32 and ct.sizeof(DebugEdge) == 16
assert ct.sizeof(SessionIdentity) == 32 and ct.alignment(SessionIdentity) == 8
assert ct.sizeof(ExtensionSelect) == 8 and ct.sizeof(InstanceIdentity) == 32 and ct.sizeof(DigestSet) == 144
assert ct.sizeof(ExtensionInfo) == 48 and ct.sizeof(SessionBuildOptions) == 16 and ct.sizeof(AssetExportOptions) == 8
assert ct.sizeof(AssetImportOptions) == 16 and ct.sizeof(AssetInfo) == 64
assert ct.sizeof(ColliderDesc) == 240 and ct.alignment(ColliderDesc) == 8 and ct.sizeof(ChainFilter) == 24 and ct.sizeof(X2Link) == 24
assert ct.sizeof(X2EffectiveLink) == 32 and ct.sizeof(X2SuggestOptions) == 16 and ct.sizeof(ChainBuildInfo) == 64
assert ct.sizeof(PhysicsBody) == 304 and ct.sizeof(PhysicsJoint) == 8 and ct.sizeof(FrameStats) == STATS_BYTES and ct.sizeof(ExtStats) == 16


def new(cls):
    """A zeroed structure with struct_size set (every sized ABI structure starts with it)."""
    o = cls()
    if "struct_size" in dict(cls._fields_):
        o.struct_size = ct.sizeof(cls)
    return o


class RigError(RuntimeError):
    def __init__(self, status, err=None, where=""):
        self.status, self.code = status, (err.code if err is not None else 0)
        msg = err.message.decode("utf-8", "replace") if err is not None and err.message else ""
        self.detail = msg or f"status {status}"
        super().__init__(f"{where}: {self.detail}" if where else self.detail)


class AbiMismatch(RuntimeError):
    """The loaded library does not speak Rig ABI 2.x; the message tells the user what to install."""


# name -> (argument types, takes a trailing MiyuraRigError*)
_API = {
    "query_version": ([P], 0), "create": ([P], 0), "destroy": ([P], 0),
    "load_rules": ([P, S, Z], 1), "load_presets": ([P, S, Z], 1), "load_asset": ([P, S, Z], 1),
    "get_preset_count": ([P, P], 0), "find_preset": ([P, S, P], 0), "get_preset_info": ([P, U, P], 0),
    "get_preset_name": ([P, U, P, Z, P], 0),
    "set_host_convention": ([P, P], 1), "load_skeleton": ([P, P], 1), "set_world_up": ([P, P], 1), "set_skin": ([P, P], 1),
    "discover_chains": ([P, U], 1), "get_chain_count": ([P, P], 0), "get_chain_info": ([P, U, P], 0),
    "get_chain_bones": ([P, U, P, Z, P], 0), "set_chain_preset": ([P, U, I], 0), "set_chain_collision_enabled": ([P, U, U], 0),
    "manual_add_chain_root": ([P, U], 0), "manual_remove_chain_root": ([P, U], 0),
    "set_collider_override": ([P, P], 0), "clear_collider_overrides": ([P], 0), "get_collider_overrides": ([P, P, U, P], 0),
    "build_model": ([P, P], 1), "query_model_counts": ([P, P], 0),
    "get_diag_colliders": ([P, P, U, P], 0), "get_diag_pushouts": ([P, P, U, P], 0), "get_diag_collider_adjusts": ([P, P, U, P], 0),
    "session_get_cloth_debug_mesh": ([P, U, P, U, P, P, U, P], 0),
    "session_config_default": ([P], 0), "step_options_default": ([P], 0), "session_create": ([P, P, P], 1),
    "session_destroy": ([P], 0), "session_query_info": ([P, P], 0), "session_get_output_bones": ([P, P, Z, P], 0),
    "session_set_ground": ([P, P], 1), "session_step_online": ([P, P, P, P, P, P], 1),
    "session_bake_offline": ([P, P, P, P, U, P, P], 1), "session_read_core_stats": ([P, U, I, P, U], 1),
    "session_snapshot_size": ([P, P], 0), "session_snapshot_save": ([P, P, Z, P], 0), "session_snapshot_load": ([P, P, Z], 0),
    # Rig ABI 2.1; sessions come from session_create_from_build when the library has it
    "session_create_ex": ([P, P, P, P], 1), "session_query_identity": ([P, P], 0), "session_query_digests": ([P, P], 0),
    # Rig ABI 2.1 extension path; extension_count returns a count, not a status
    "extension_count": ([], 0), "get_extension_info": ([U, P], 0), "set_extension_mode": ([P, U, U], 1),
    "get_extension_mode": ([P, U, P, P], 0), "set_extension_param": ([P, U, S, Z, P, U], 1),
    "get_extension_param": ([P, U, S, Z, P, U, P], 0), "get_model_extensions": ([P, P, Z, P], 0),
    "session_get_extensions": ([P, P, Z, P], 0), "get_preset_category": ([P, U, P], 0),
    "get_chain_build_info": ([P, U, P], 0), "set_nominal_frame_dt": ([P, F], 1),
    "get_nominal_frame_dt": ([P, P], 0), "session_create_from_build": ([P, P, P, P], 1),
    "session_update_params": ([P, P], 1),
    # chain filters
    "set_chain_filter_ex": ([P, U, P], 0), "get_chain_filter_ex": ([P, U, P], 0),
    "add_collider": ([P, P, P], 1), "remove_collider": ([P, U], 1), "clear_colliders": ([P, U], 1),
    "set_physics_rig": ([P, P, U, P, U, U], 1), "clear_physics_rig": ([P], 0), "get_physics_rig_info": ([P, P], 0),
    # reference bones, immediate warm-up, extension statistics (16-byte records)
    "set_chain_reference_bones": ([P, P, U], 1), "get_chain_reference_bones": ([P, P, Z, P], 0),
    "suggest_chain_reference_bones": ([P, P, Z, P], 0), "session_warmup": ([P, P, P, U], 1),
    "session_read_extension_stats": ([P, U, I, P, U], 0), "session_get_chain_nodes": ([P, U, P, U, P], 0),
    # links (24-byte MiyuraRigX2Link, 32-byte effective link)
    "set_x2_links": ([P, P, U], 1), "get_x2_links": ([P, P, Z, P], 0), "suggest_x2_links": ([P, P, P, Z, P], 0),
    "get_x2_rest_distances": ([P, P, Z, P], 0), "get_x2_effective_links": ([P, P, Z, P], 0),
    "physics_rig_auto_x2": ([P, P, U], 1),
    # build report (miyura.report/1 JSON, two-step)
    "get_build_report": ([P, U, P, Z, P], 0),
    # asset v3: export (two-step text), import options, version dispatch, asset information, capability report
    "export_asset": ([P, P, P, Z, P], 1), "asset_import_options_default": ([P], 0),
    "load_asset_ex": ([P, S, Z, P], 1), "get_asset_info": ([P, P], 0), "inspect_asset": ([S, Z, P, Z, P], 0),
    # migration of 0.1.1 documents (text + report, two-step)
    "migrate_asset": ([P, S, Z, U, P, Z, P, P, Z, P], 1), "migrate_presets": ([S, Z, P, Z, P, P, Z, P], 1),
    "migrate_rules": ([S, Z, P, Z, P, P, Z, P], 1),
}
_RAW = {"extension_count"}  # plain return values, no status check
# Rig ABI 2.0 functions = the first 44 entries of _API (through the snapshot pass-through): usable on any 2.x library.
# Everything else needs NEED and the symbol.
_V20 = set(list(_API)[:44])


# the library computes only in the IEEE 754 default environment (round to nearest, FTZ and DAZ off) and refuses
# otherwise (INCOMPATIBLE_FP_ENV). Blender 5.3 runs its Python thread with FTZ / DAZ on, so every call sets the default for
# its duration and hands Blender's control word back (MSVC CRT _controlfp_s; no guard where the CRT is missing).
_FP_BITS = 0x03000000 | 0x00000300  # _MCW_DN | _MCW_RC


def _crt_controlfp():
    if os.name != "nt":
        return None
    try:
        f = ct.CDLL("ucrtbase")._controlfp_s
    except (OSError, AttributeError):
        return None
    f.restype, f.argtypes = ct.c_int, [ct.POINTER(ct.c_uint), ct.c_uint, ct.c_uint]
    return f


_CONTROLFP = _crt_controlfp()


class Lib:
    """Thin wrapper: lib.<name>(args...) calls miyura_rig_<name>, appends the error record, raises RigError on failure."""

    def __init__(self, cdll, path):
        self.cdll, self.path = cdll, path
        self.version, self.core_version, self.limit = (ABI_MAJOR, 0, 0), (1, 0), ""

    def has(self, name):
        """The library offers this function: a 2.0 function, or a newer one on a library that meets NEED."""
        return name in _API and hasattr(self.cdll, "miyura_rig_" + name) and (name in _V20 or not self.limit)

    def need(self, name):
        if not self.has(name):
            raise AbiMismatch(self.limit or f"miyura.dll {self.version_text()} has no miyura_rig_{name}. "
                              "Install the add-on package that matches v0.1.2.")

    def version_text(self):
        return "Rig ABI {}.{}.{} (core ABI {}.{})".format(*self.version, *self.core_version)

    def __getattr__(self, name):
        if name.startswith("_") or name not in _API:
            raise AttributeError(name)
        f = getattr(self.cdll, "miyura_rig_" + name)
        f.restype, f.argtypes = (U if name in _RAW else I), _API[name][0] + ([P] if _API[name][1] else [])
        if name in _RAW:
            self.__dict__[name] = f
            return f
        with_err = _API[name][1]

        def call(*a, ok=(OK,)):
            err = new(RigErr)
            cw, saved = ct.c_uint(0), None
            if _CONTROLFP is not None:
                _CONTROLFP(by(cw), 0, 0)
                if cw.value & _FP_BITS:
                    saved = cw.value & _FP_BITS
                    _CONTROLFP(by(cw), 0, _FP_BITS)
            try:
                st = f(*a, by(err)) if with_err else f(*a)
            finally:
                if saved is not None:
                    _CONTROLFP(by(cw), saved, _FP_BITS)
            if st not in ok:
                raise RigError(st, err if with_err else None, name)
            return st
        self.__dict__[name] = call
        return call

    def rows(self, name, T, *a):
        """Two-call row query used by the diagnostics: count, then the rows (struct_size is set by the library)."""
        n = U(0)
        getattr(self, name)(*a, None, 0, by(n))
        out = (T * n.value)()
        if n.value:
            getattr(self, name)(*a, out, n.value, by(n))
        return list(out)

    def text(self, name, *a):
        n = Z(0)
        getattr(self, name)(*a, None, 0, by(n), ok=(OK, ERR_BUFFER_TOO_SMALL))
        buf = ct.create_string_buffer(n.value + 1)
        getattr(self, name)(*a, buf, len(buf), by(n))
        return buf.value.decode("utf-8")

    def u32s(self, name, *a):
        n = Z(0)
        getattr(self, name)(*a, None, 0, by(n), ok=(OK, ERR_BUFFER_TOO_SMALL))
        out = (U * n.value)()
        if n.value:
            getattr(self, name)(*a, out, n.value, by(n))
        return list(out)

    def count(self, name, *a):
        n = U(0)
        getattr(self, name)(*a, by(n))
        return n.value

    def struct(self, name, cls, *a):
        o = new(cls)
        getattr(self, name)(*a, by(o))
        return o


_LIBS = {}
_HERE = os.path.dirname(os.path.abspath(__file__))


def default_dll_path():
    for e in ("MIYURA_RIG_DLL", "MIYURA_DLL"):
        if os.environ.get(e):
            return os.environ[e]
    inside = os.path.join(_HERE, "lib", "miyura.dll")
    return inside if os.path.exists(inside) else os.path.abspath(os.path.join(_HERE, "..", "..", "..", "build", "msvc", "Release", "miyura.dll"))


def presets_dir():
    inside = os.path.join(_HERE, "presets")
    return inside if os.path.exists(os.path.join(inside, "naming_rules.json")) else os.path.abspath(os.path.join(_HERE, "..", "..", "..", "rig", "presets"))


def read_bytes(path):
    with open(path, "rb") as f:
        return f.read()


def _cache_dir(src):
    for d in [os.environ.get(k) for k in ("TEMP", "TMP", "LOCALAPPDATA")] + [os.path.dirname(src)]:
        if d and os.path.isdir(d):
            try:
                c = os.path.join(d, "miyura_rig_cache")
                os.makedirs(c, exist_ok=True)
                open(os.path.join(c, ".w"), "w").close()
                return c
            except OSError:
                pass
    raise OSError("no writable cache directory for miyura.dll")


def load_lib(dll=""):
    """Load (a private copy of) the library, check ABI 2.x and return the Lib wrapper. The copy lets Blender keep running while the
    original is rebuilt."""
    src = os.path.abspath(dll or default_dll_path())
    if src in _LIBS:
        return _LIBS[src]
    if not os.path.isfile(src):
        raise AbiMismatch(f"miyura.dll not found: {src}")
    cache = _cache_dir(src)
    dst = os.path.join(cache, f"miyura_{hashlib.sha256(read_bytes(src)).hexdigest()[:16]}.dll")
    if not os.path.exists(dst):
        for f in os.listdir(cache):
            p = os.path.join(cache, f)
            if f.startswith("miyura_") and p != dst:
                try:
                    if time.time() - os.stat(p).st_mtime > 3600:
                        os.remove(p)
                except OSError:
                    pass
        tmp = f"{dst}.{os.getpid()}"
        shutil.copyfile(src, tmp)
        try:
            os.replace(tmp, dst)
        except PermissionError:  # another process put the same file (the name is its hash) there first and has it loaded
            os.remove(tmp)
            if not os.path.exists(dst):
                raise
    cdll = ct.CDLL(dst)
    try:
        v = new(VersionInfo)
        f = cdll.miyura_rig_query_version
        f.restype, f.argtypes = I, [P]
        status = f(by(v))
    except AttributeError:
        raise AbiMismatch("This miyura.dll is not a Miyura Rig ABI 2.x library (no miyura_rig_query_version). "
                          "Install the add-on package that matches v0.1.2.") from None
    if status != OK or v.abi_major != ABI_MAJOR:
        raise AbiMismatch(f"miyura.dll speaks Rig ABI {v.abi_major}.{v.abi_minor}, this add-on needs {ABI_MAJOR}.x. "
                          "Install the matching add-on package.")
    lib = _LIBS[src] = Lib(cdll, src)
    lib.version, lib.core_version = (v.abi_major, v.abi_minor, v.patch), (v.core_abi_major, v.core_abi_minor)
    if lib.version[1:] < NEED[1:] or v.core_abi_major != NEED_CORE_MAJOR or v.core_abi_minor < NEED_CORE_MINOR:
        lib.limit = (f"miyura.dll is {lib.version_text()}; this feature needs Rig ABI {NEED[0]}.{NEED[1]}.{NEED[2]} on core ABI "
                     f"{NEED_CORE_MAJOR}.{NEED_CORE_MINOR} or later. Install the add-on package that matches v0.1.2.")
    return lib


def extensions(lib):
    """Extensions the library lists (id, key, version, implemented, rule version, default mode); empty on an older library."""
    if not lib.has("get_extension_info"):
        return []
    out = []
    for i in range(lib.extension_count()):
        e = lib.struct("get_extension_info", ExtensionInfo, i)
        out.append({"id": e.extension_id, "key": e.key.decode("ascii", "replace"), "version": e.version,
                    "implemented": bool(e.implemented), "rule_version": e.rule_version, "default_mode": e.default_mode})
    return out
