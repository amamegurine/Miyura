# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scene -> rig: skeleton / skin sampling, model building and session creation. All simulation math lives in the library."""
import json

import bpy
import numpy as np

from . import bridge as b, decl, vrm

F32 = np.float32
VRM_WARN = []  # warnings of the last VRM spring-root import
DECL_WARN = []  # declarations of the last build whose bone / chain / object was not found
FABRICS = ("silk_chiffon", "cotton_linen", "denim_wool", "leather_armor")
DISCOVER_STRIP_NAMES = 1
_SUBSURF_LIKE = {"SUBSURF", "MULTIRES", "SOLIDIFY", "SHRINKWRAP", "DISPLACE", "CLOTH", "SOFT_BODY"}
_STRUCT_CON = {"IK", "COPY_ROTATION", "COPY_LOCATION", "COPY_SCALE", "LIMIT_ROTATION", "LIMIT_LOCATION", "SPLINE_IK",
               "COPY_TRANSFORMS", "TRANSFORM", "DAMPED_TRACK", "TRACK_TO", "LOCKED_TRACK", "STRETCH_TO", "ARMATURE", "CHILD_OF"}
_AXIS_ZUP_TO_YUP = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0)


def names_of(text):
    return [t.strip() for t in str(text or "").replace("\n", ",").split(",") if t.strip()]


def bone_names(text, known=()):
    """A list of bone names. A PMX bone may be called " hair_1": the space is part of its name. Text typed as "a, b" still means
    b when known has no " b"."""
    raw = [t for t in str(text or "").replace("\n", ",").split(",") if t.strip()]
    return [t.strip() if known and t not in known else t for t in raw]

def cut_frames(p):
    out = set()
    for t in names_of(getattr(p, "cut_frames", "")):
        try:
            out.add(int(float(t)))
        except ValueError:
            pass
    return out

def host_convention(scale_length=1.0):
    hc = b.new(b.HostConvention)
    hc.matrix_order, hc.element_type, hc.quat_order, hc.bone_axis, hc.output_rotation_ref = 1, 0, 0, 2, 1
    for i, v in enumerate(_AXIS_ZUP_TO_YUP):
        hc.axis_map[i] = v
    hc.unit_scale = float(scale_length)
    return hc

def world_matrix(obj):
    return np.asarray(obj.matrix_world, dtype=np.float64).reshape(4, 4)

def arm_scale(arm):
    s = float(np.linalg.norm(world_matrix(arm)[:3, 0]))
    return s if s > 1e-9 else 1.0

def located_bones(act):
    """Names of the bones whose position curves a bake wrote: all of its bones with bake_loc, else those of the cloth sheets."""
    return (set(act.get("miyura", ())) if act.get("miyura_loc") else set()) | set(act.get("miyura_sheet", ()))

def to_world(buf, a_world, out=None):
    return np.matmul(buf, a_world.T.astype(buf.dtype), out=out)

def sample_pose(arm, buf, a_world, out):
    arm.pose.bones.foreach_get("matrix", buf.reshape(-1))
    to_world(buf, a_world, out)

def fcurves(arm):
    ad = getattr(arm, "animation_data", None)
    ac = ad.action if ad else None
    if ac is None:
        return []
    handle = getattr(getattr(ad, "action_slot", None), "handle", None)
    bags = [c.fcurves for ly in getattr(ac, "layers", ()) for st in getattr(ly, "strips", ()) for c in getattr(st, "channelbags", ())
            if handle is None or getattr(c, "slot_handle", handle) == handle]
    return [f for bag in bags for f in bag] or list(getattr(ac, "fcurves", ()))

class rest_pose:
    def __init__(self, arm):
        self.arm, self.old = arm, getattr(arm.data, "pose_position", None)

    def _set(self, mode):
        self.arm.data.pose_position = mode
        if getattr(bpy.context, "view_layer", None) is not None:
            bpy.context.view_layer.update()

    def __enter__(self):
        if self.old == "POSE":
            self._set("REST")

    def __exit__(self, *exc):
        if self.old == "POSE":
            self._set(self.old)

class unbaked:
    """Zero readback: while the input is sampled, the bones an earlier bake wrote follow the original animation again
    (their baked curves muted, their local rotation / location at rest, the constraints that bake muted active), so a
    re-bake reads the same input as the first one even when a chain is anchored on another chain's bone."""
    def __init__(self, arm):
        ad = getattr(arm, "animation_data", None)
        act = ad.action if ad else None
        self.arm, self.names = arm, set(act.get("miyura", ())) if act is not None else set()
        self.loc_names, self.mc = located_bones(act) if act is not None else set(), list(act.get("miyura_mc", ())) if act is not None else []
        self.saved = []

    def __enter__(self):
        if not self.names:
            return self
        pbs = self.arm.pose.bones
        for f in fcurves(self.arm):
            if not f.data_path.startswith('pose.bones["'):
                continue
            name, prop = f.data_path.split('"')[1], f.data_path.rsplit(".", 1)[-1]
            if (prop == "rotation_quaternion" and name in self.names) or (prop == "location" and name in self.loc_names):
                self.saved.append(("fc", f, f.mute))
                f.mute = True
        for n in self.names:
            pb = pbs.get(n)
            if pb is None:
                continue
            self.saved.append(("q", pb, tuple(pb.rotation_quaternion)))
            pb.rotation_quaternion = (1.0, 0.0, 0.0, 0.0)
            if n in self.loc_names:
                self.saved.append(("l", pb, tuple(pb.location)))
                pb.location = (0.0, 0.0, 0.0)
        for item in self.mc:
            bone, _, j = item.partition("\t")
            pb = pbs.get(bone)
            if pb is not None and int(j) < len(pb.constraints):
                self.saved.append(("c", pb.constraints[int(j)], pb.constraints[int(j)].mute))
                pb.constraints[int(j)].mute = False
        return self

    def __exit__(self, *exc):
        for kind, obj, v in reversed(self.saved):
            if kind == "fc" or kind == "c":
                obj.mute = v
            elif kind == "q":
                obj.rotation_quaternion = v
            else:
                obj.location = v
        self.saved = []


class disabled_mesh_modifiers:
    def __init__(self, scene):
        self.mods = [m for o in scene.objects if o.type != "ARMATURE" for m in getattr(o, "modifiers", ()) if m.type in _SUBSURF_LIKE and m.show_viewport]

    def __enter__(self):
        for m in self.mods:
            m.show_viewport = False

    def __exit__(self, *exc):
        for m in self.mods:
            m.show_viewport = True

def presets_text(p):
    raw = (getattr(p, "presets_json", "") or "").strip()
    doc = json.loads(raw) if raw else json.loads(b.read_bytes(b.presets_dir() + "/default_presets.json"))
    tier = getattr(p, "fabric", "")
    if tier in FABRICS and not raw:
        for pr in doc.get("presets", ()):
            if str(pr.get("solver_kind", "")).startswith("cloth_sheet."):
                pr["fabric_tier"] = tier
    return json.dumps(doc).encode("utf-8")


class Skeleton:
    def __init__(self, arm):
        bones, pbones, aw = arm.data.bones, arm.pose.bones, world_matrix(arm)
        n = len(bones)
        self.names = [x.name for x in bones]
        self.index = {s: i for i, s in enumerate(self.names)}
        self.parent = [self.index[x.parent.name] if x.parent else -1 for x in bones]
        rest, hd, tl = np.empty((n, 4, 4), F32), np.empty((n, 3), F32), np.empty((n, 3), F32)
        bones.foreach_get("matrix_local", rest.reshape(-1))
        bones.foreach_get("head_local", hd.reshape(-1))
        bones.foreach_get("tail_local", tl.reshape(-1))
        self.rest = to_world(rest, aw)
        self.head, self.tail = (hd @ aw[:3, :3].T + aw[:3, 3]).astype(F32), (tl @ aw[:3, :3].T + aw[:3, 3]).astype(F32)
        ad = getattr(arm, "animation_data", None)
        baked = set(ad.action.get("miyura", ())) if ad and ad.action is not None else set()
        ac = {f.data_path.split('"')[1] for f in fcurves(arm) if f.data_path.startswith('pose.bones["')} - baked
        # A PMX bone that follows another one (the "additional transform" of mmd_tools) is driven like an animated bone, whatever
        # its name says: an arm-to-chest helper is no breast. A dynamic rigid body on it means that the author simulates it.
        rb = [getattr(o, "mmd_rigid", None) for o in bpy.data.objects if getattr(o, "mmd_type", "") == "RIGID_BODY"]
        dyn = {x.bone for x in rb if x is not None and str(x.type) != "0"}
        cons = [[cn for cn in getattr(q, "constraints", ()) if not getattr(cn, "mute", False)
                 and not getattr(cn, "name", "").startswith("mmd_tools_rigid")] for q in pbones]
        ac |= {q.name for q, cs in zip(pbones, cons) if q.name not in dyn and any(getattr(cn, "name", "").startswith("mmd_additional") for cn in cs)}
        # TODO: any curve counts as animation, so a VMD that keys a skirt or hair bone at rest only keeps its chain out of
        # the discovery (mesh mode); test for motion away from the rest pose instead, as the Unreal host does.
        flags = [(s in ac) | 2 * any(getattr(cn, "type", "") in _STRUCT_CON for cn in cs)
                 | 4 * bool(getattr(x, "use_deform", 0)) | 8 * bool(getattr(getattr(q, "mmd_bone", None), "is_tip", False))
                 for s, x, q, cs in zip(self.names, bones, pbones, cons)]
        self.entries = (b.BoneEntry * n)(*[(s.encode(), len(s.encode()), par, f) for s, par, f in zip(self.names, self.parent, flags)])

    def unmark_skinned_ends(self, skin):
        """Drop the end mark of leaf bones that carry skin. mmd_tools marks every bone without a display target; where the author
        left out the weightless end bone that is the last bone of the strand itself, and the mark took it out: the left twintail
        of a model hung a bone shorter than the right one, and strands of two bones stayed rigid. Marks further up stay: they
        are the roots of accessories, and of hair, that sit still on the head."""
        carries = np.zeros(len(self.names), bool)
        carries[skin[2][skin[3] > 0]] = True
        carries[[q for q in self.parent if q >= 0]] = False
        for i in np.flatnonzero(carries):
            self.entries[int(i)].flags &= ~8

    def desc(self):
        d = b.new(b.SkeletonDesc)
        d.bone_count, d.bones = len(self.names), b.ct.addressof(self.entries)
        d.rest_matrices, d.head_positions, d.tail_positions = self.rest.ctypes.data, self.head.ctypes.data, self.tail.ctypes.data
        return d

def skin_arrays(arm, index):
    pos, cnt, bone, wt = [], [], [], []
    for o in bpy.data.objects:
        if o.type != "MESH" or getattr(o, "hide_viewport", False):
            continue
        skinned = any(m.type == "ARMATURE" and getattr(m, "object", None) == arm for m in o.modifiers)
        if not skinned and not (o.parent == arm and o.parent_type == "BONE" and o.parent_bone in index):
            continue
        vs, m = o.data.vertices, world_matrix(o)
        n = len(vs)
        co = np.empty(n * 3, F32)
        vs.foreach_get("co", co)
        pos.append((co.reshape(-1, 3) @ m[:3, :3].T + m[:3, 3]).astype(F32))
        if skinned:
            gs = [v.groups for v in vs]
            gmap = np.asarray([index.get(g.name, -1) for g in o.vertex_groups], np.int64)
            k = np.fromiter(map(len, gs), np.int64, n)
            gi = np.fromiter((x.group for g in gs for x in g), np.int64, int(k.sum()))
            w = np.fromiter((x.weight for g in gs for x in g), F32, int(k.sum()))
            bi, vid = gmap[gi], np.repeat(np.arange(n), k)
            keep = bi >= 0
            cnt.append(np.bincount(vid[keep], minlength=n))
            bone.append(bi[keep])
            wt.append(w[keep])
        else:
            cnt.append(np.ones(n, np.int64))
            bone.append(np.full(n, index[o.parent_bone], np.int64))
            wt.append(np.ones(n, F32))
    if not pos:
        return None
    c = np.concatenate(cnt)
    off = np.zeros(len(c) + 1, np.uint32)
    np.cumsum(c, out=off[1:])
    return np.concatenate(pos), off, np.concatenate(bone).astype(np.uint32), np.concatenate(wt).astype(F32)

class Model:
    def __init__(self, lib, ctx, sk, perm=None):
        self.lib, self.ctx, self.sk, self.perm = lib, ctx, sk, perm
        self.counts = lib.struct("query_model_counts", b.ModelCounts, ctx)
        # a full-form asset runs its stored model (asset mode): there are no discovered chains to list
        n = 0 if lib.has("get_asset_info") and lib.struct("get_asset_info", b.AssetInfo, ctx).mode else lib.count("get_chain_count", ctx)
        self.chains = [lib.struct("get_chain_info", b.ChainInfo, ctx, i) for i in range(n)]

    def close(self):
        if self.ctx:
            self.lib.destroy(self.ctx)
            self.ctx = None


def _roots_left_out(lib, ctx, sk, roots):
    """The names of `roots` that no discovered chain runs through or hangs from. A chain the discovery finds has its weightless
    end bones cut off; a manual root keeps every bone as given, so the spring roots of a VRM file only go in as manual roots
    where the discovery has nothing."""
    have = set()
    for i in range(lib.count("get_chain_count", ctx)):
        have.update(lib.u32s("get_chain_bones", ctx, i))
        have.add(lib.struct("get_chain_info", b.ChainInfo, ctx, i).anchor_bone)
    return [nm for nm in roots if sk.index[nm] not in have]


def _apply_overrides(lib, ctx, sk, p):
    off = set(bone_names(getattr(p, "no_collision", ""), sk.index))
    ov_raw = (getattr(p, "preset_overrides", "") or "").strip()
    ov = json.loads(ov_raw) if ov_raw else {}
    pmap = {lib.text("get_preset_name", ctx, k): k for k in range(lib.count("get_preset_count", ctx))} if ov else {}
    for i in range(lib.count("get_chain_count", ctx)):
        ci = lib.struct("get_chain_info", b.ChainInfo, ctx, i)
        nm = sk.names[ci.root_bone]
        if nm in off:
            lib.set_chain_collision_enabled(ctx, i, 0)
        # not on a chain the rig rejected or the user removed (5): a preset assignment would revive a removed chain
        if nm in ov and ov[nm] in pmap and ci.skip_reason not in (1, 2, 3, 5):
            lib.set_chain_preset(ctx, i, pmap[ov[nm]])
    apply_collider_overrides(lib, ctx, sk, p)


COLLIDER_DISABLE, COLLIDER_RADIUS, COLLIDER_MARGIN = 1, 2, 4


def collider_overrides(p):
    """Persisted per-collider overrides: [{"a": bone, "b": bone, "zone": mask, "off": bool, "r": radius|None, "m": margin|None}]."""
    raw = (getattr(p, "collider_overrides", "") or "").strip()
    return json.loads(raw) if raw else []


def overridable(zone):
    """The rig takes overrides for colliders in one of the four body zones only (fitted colliders); native ones (PMX rigid
    bodies, VRM, objects) carry their own layers and are edited at their source."""
    z = int(zone)
    return 0 < z <= 0xF and (z & (z - 1)) == 0


def apply_collider_overrides(lib, ctx, sk, p):
    for o in collider_overrides(p):
        if o.get("a") not in sk.index or (o.get("b") and o["b"] not in sk.index) or not overridable(o.get("zone", 0)):
            continue  # bones renamed or removed, or a collider the rig cannot override: kept stored, ignored here
        d = b.new(b.ColliderOverride)  # "b" == "" is a sphere / single-bone collider (bone_b -1)
        d.bone_a, d.bone_b, d.zone_layer_mask = sk.index[o["a"]], sk.index[o["b"]] if o.get("b") else -1, int(o["zone"])
        d.flags = (COLLIDER_DISABLE if o.get("off") else 0) | (COLLIDER_RADIUS if o.get("r") is not None else 0) | \
                  (COLLIDER_MARGIN if o.get("m") is not None else 0)
        d.radius, d.margin = float(o.get("r") or 0.0), float(o.get("m") or 0.0)
        lib.set_collider_override(ctx, b.by(d))


def scene_frame_dt():
    """1 / scene frame rate: the build-time frame interval of the frame-based extension fields (X5 thresholds and fades)."""
    r = getattr(getattr(bpy.context, "scene", None), "render", None) if bpy.context else None
    fps = float(getattr(r, "fps", 0) or 0) / float(getattr(r, "fps_base", 1.0) or 1.0)
    return min(1.0, 1.0 / fps) if fps > 0 else None


def build_pipeline(lib, arm, p, rules=None, presets=None):
    ctx = b.P()
    lib.create(b.by(ctx))
    try:
        dt = float(getattr(p, "nominal_dt", 0.0) or 0.0) or scene_frame_dt()
        if dt is not None and lib.has("set_nominal_frame_dt"):
            lib.set_nominal_frame_dt(ctx, min(1.0, dt))
        rules = rules or b.read_bytes(b.presets_dir() + "/naming_rules.json")
        presets = presets or presets_text(p)
        lib.load_rules(ctx, rules, len(rules))
        lib.load_presets(ctx, presets, len(presets))
        lib.set_host_convention(ctx, b.by(host_convention(bpy.context.scene.unit_settings.scale_length if bpy.context else 1.0)))
        with rest_pose(arm):
            sk = Skeleton(arm)
            skin = skin_arrays(arm, sk.index) if getattr(p, "mesh_fit", True) else None
            if skin is not None:
                sk.unmark_skinned_ends(skin)
            lib.load_skeleton(ctx, b.by(sk.desc()))
            lib.set_world_up(ctx, (b.D * 3)(*[float(v) for v in getattr(p, "world_up", (0.0, 0.0, 1.0))]))
            # native colliders and PMX rigid bodies are read at the rest pose
            colliders, missing = decl.scene_colliders(p, arm, sk, bpy.data.objects) if lib.has("add_collider") else ([], [])
            physics = decl.pmx_bodies(bpy.data.objects, sk) if getattr(p, "use_pmx", False) and lib.has("set_physics_rig") else None
        DECL_WARN[:] = [f"物体 {n}" for n in missing]
        if getattr(p, "use_pmx", False) and physics is None:
            DECL_WARN.append("PMX 模式：场景里没有 mmd_tools 刚体")
        if skin is not None:
            d = b.new(b.SkinDesc)
            d.vertex_count, d.positions, d.weight_offsets, d.weight_bones, d.weights = len(skin[0]), *(a.ctypes.data for a in skin)
            lib.set_skin(ctx, b.by(d))
        for nm in bone_names(getattr(p, "add_roots", ""), sk.index):
            if nm in sk.index:
                lib.manual_add_chain_root(ctx, sk.index[nm])
        roots, skipped = [], set(bone_names(getattr(p, "skip_roots", ""), sk.index))
        if getattr(p, "use_vrm", False) and str(getattr(p, "vrm_path", "")).strip():
            raw = b.read_bytes(bpy.path.abspath(p.vrm_path))
            roots, model_warn, _ = vrm.spring_roots(raw, sk.names)
            if getattr(p, "vrm_colliders", False) and lib.has("add_collider"):
                vc, vw = decl.vrm_colliders(raw, sk)
                colliders += vc
                model_warn = model_warn + vw
            VRM_WARN[:] = model_warn
        for nm in skipped:
            if nm in sk.index:
                lib.manual_remove_chain_root(ctx, sk.index[nm])
        decl.apply_context(lib, ctx, p, colliders, physics, skin is not None)
        flags = DISCOVER_STRIP_NAMES if getattr(p, "strip_names", False) else 0
        lib.discover_chains(ctx, flags)
        roots = _roots_left_out(lib, ctx, sk, [nm for nm in roots if nm not in skipped]) if roots else []
        for nm in roots:
            lib.manual_add_chain_root(ctx, sk.index[nm])
        if roots:
            lib.discover_chains(ctx, flags)
        _apply_overrides(lib, ctx, sk, p)
        DECL_WARN.extend(decl.apply_chains(lib, ctx, sk, p))
        bo = b.new(b.BuildOptions)
        bo.flags = (1 if getattr(p, "disable_pushout", False) else 0) | (2 if getattr(p, "disable_sheets", False) else 0) | decl.build_flags(p)
        lib.build_model(ctx, b.by(bo))
        return Model(lib, ctx, sk)
    except Exception:
        lib.destroy(ctx)
        raise

def make_model(lib, arm, p):
    if getattr(p, "asset_on", False) and str(getattr(p, "asset_path", "")).strip():
        from . import assets
        return assets.load(lib, arm, p)
    return build_pipeline(lib, arm, p)

def session_config(p):
    c = b.new(b.SessionConfig)
    c.time_policy, c.max_substeps, c.input_space = int(getattr(p, "time_policy", "1")), max(1, min(64, int(getattr(p, "substeps", 4)))), 0
    c.initial_warmup_steps, c.fixed_dt_seconds = max(0, int(getattr(p, "warmup_steps", 0))), 1.0 / 60.0
    c.max_dt_clamp, c.time_scale = max(1e-4, float(getattr(p, "max_dt_clamp", 0.1))), float(getattr(p, "time_scale", 1.0))
    c.root_linear_inertia_scale, c.root_angular_inertia_scale = float(getattr(p, "lin_inertia", 1.0)), float(getattr(p, "ang_inertia", 1.0))
    return c

def set_ground(lib, sess, p):
    g = b.new(b.Ground)
    if getattr(p, "ground_plane", False):
        fr = float(getattr(p, "ground_fric", 0.6))
        g.flags, g.normal[2], g.point[2] = 3, 1.0, float(getattr(p, "ground_z", 0.0))
        g.margin, g.restitution, g.static_friction, g.dynamic_friction, g.stiffness_scale = (
            float(getattr(p, "ground_margin", 0.012)), float(getattr(p, "ground_rest", 0.0)), fr, 0.7 * fr, 1.0)
    lib.session_set_ground(sess, b.by(g))

STEP_RESET, STEP_OVERRIDE_INERTIA, STEP_PAUSE, STEP_DIAG_RESIDUALS = 1, 2, 8, 16
EXT_STATS_IDS = (2, 5, 9, 12)


def step_options(p, frame, dt, reset=False, live=False):
    """live: the realtime preview (the pause switch applies there only)."""
    o = b.new(b.StepOptions)
    o.dt_seconds, o.override_linear_inertia_scale, o.flags = float(dt), 1.0, STEP_RESET if reset else 0
    if getattr(p, "move_cancel_on", False):
        o.flags |= STEP_OVERRIDE_INERTIA
        o.override_linear_inertia_scale = max(0.0, min(1.0, float(getattr(p, "move_cancel", 0.0))))
    if live and getattr(p, "pause_sim", False):
        o.flags |= STEP_PAUSE
    if getattr(p, "collect_stats", False):
        o.flags |= STEP_DIAG_RESIDUALS
    o.frame_index, o.sim_time_seconds = max(0, int(frame)), float(frame) * float(dt)
    if getattr(p, "wind_on", False):
        o.wind_flags = 1 | 2 * bool(getattr(p, "wind_gust", 0.0) > 0)
        o.wind_velocity_mps[:] = [float(v) for v in p.wind]
        o.gust_amplitude_mps, o.gust_freq_hz = float(p.wind_gust), float(getattr(p, "wind_gust_freq", 0.6))
    return o

BODY_KIND_SHEET = 1  # MIYURA_BODY_KIND_SHEET

def positioned(sess, p):
    """Output rows whose solved position is written: all of them with bake_loc, else those of cloth sheets. A sheet's bones
    leave their rest distances, so rotations alone do not show the cloth as it was solved."""
    return np.arange(sess.no) if getattr(p, "bake_loc", False) else np.flatnonzero(sess.sheet)

def pose_locations(arm, sess, at, loc):
    """The solved positions of output rows `at` (loc: (..., rows, 3), world lengths, bone axes) as PoseBone.location values."""
    out = loc[..., at, :] / np.float32(arm_scale(arm))
    bones = arm.data.bones
    for k, i in enumerate(at):
        bone = bones[int(sess.rows[i])]
        # without "local location" Blender reads the value in the parent's axes, not in the bone's own
        if sess.sheet[i] and not getattr(bone, "use_local_location", True):
            rest = np.asarray(bone.matrix_local, F32)[:3, :3]
            if bone.parent is not None:
                rest = np.asarray(bone.parent.matrix_local, F32)[:3, :3].T @ rest
            out[..., k, :] = out[..., k, :] @ rest.T
    return out

def connected_sheet_bones(arm, sess):
    """Sheet bones Blender holds to their parent's tail: it ignores their location, so they show the rotation only."""
    bones = arm.data.bones
    return sum(bool(getattr(bones[int(i)], "use_connect", False)) for i in sess.rows[sess.sheet])

class Session:
    def __init__(self, lib, model, p):
        self.lib, self.model, self.p, self.sess = lib, model, p, b.P()
        if lib.has("session_create_from_build"):  # the build's extension selection and blocks (bit-identical without them)
            lib.session_create_from_build(model.ctx, b.by(session_config(p)), None, b.by(self.sess))
        else:
            lib.session_create(model.ctx, b.by(session_config(p)), b.by(self.sess))
        try:
            set_ground(lib, self.sess, p)
            self.info = lib.struct("session_query_info", b.SessionInfo, self.sess)
            n = b.Z(0)
            lib.session_get_output_bones(self.sess, None, 0, b.by(n), ok=(0, b.ERR_BUFFER_TOO_SMALL))
            self.out = (b.OutputBone * n.value)()
            lib.session_get_output_bones(self.sess, self.out, n.value, b.by(n))
        except Exception:
            lib.session_destroy(self.sess)
            raise
        self.perm = None if model.perm is None else np.asarray(model.perm, np.int64)
        rows = np.asarray([o.bone for o in self.out], np.int64)
        self.rows = rows if self.perm is None else self.perm[rows]
        self.sheet = np.asarray([o.body_kind == BODY_KIND_SHEET for o in self.out], bool)  # output rows of cloth sheets
        self.nb, self.no = len(model.sk.names), len(self.out)
        self.pose, self.world = np.empty((self.nb, 4, 4), F32), np.empty((self.nb, 4, 4), F32)
        self.quat, self.loc = np.empty((self.no, 4), F32), np.empty((self.no, 3), F32)

    def step(self, opts, world=None):
        w = self.world if world is None else world
        if self.perm is not None:
            w = np.ascontiguousarray(w[self.perm])
        self.lib.session_step_online(self.sess, w.ctypes.data, None, b.by(opts), self.quat.ctypes.data, self.loc.ctypes.data)
        return self.quat, self.loc

    def warmup(self, steps, world=None):
        """Immediate warm-up from a pose (default: the last sampled one); no output, no frame advance."""
        w = self.world if world is None else world
        if self.perm is not None:
            w = np.ascontiguousarray(w[self.perm])
        self.lib.session_warmup(self.sess, w.ctypes.data, None, int(steps))

    def stats(self):
        """Statistics of the last step: core frame stats plus the extension records ({id: 4 words}) the session has."""
        if not self.lib.has("session_read_extension_stats"):
            return None
        fs = b.new(b.FrameStats)
        self.lib.session_read_core_stats(self.sess, 0, -1, b.by(fs), b.ct.sizeof(fs))
        ext = {}
        for i in EXT_STATS_IDS:
            rec = b.ExtStats()
            if self.lib.session_read_extension_stats(self.sess, i, -1, b.by(rec), 16, ok=(b.OK, 9, 19)) == b.OK:
                ext[i] = list(rec.words)
        return {"steps": int(fs.total_steps_completed), "saturation": int(fs.saturation_mask), "conflicts": int(fs.conflict_count),
                "colliders": int(fs.active_colliders), "residual": max(float(v) for v in fs.max_residual),
                "dropped": float(fs.dt_dropped_total_seconds), "ext": ext}

    def save_state(self):
        n = b.Z(0)
        self.lib.session_snapshot_size(self.sess, b.by(n))
        buf = (b.ct.c_uint8 * n.value)()
        w = b.Z(0)
        self.lib.session_snapshot_save(self.sess, buf, n.value, b.by(w))
        return bytes(buf[: w.value])

    def load_state(self, data):
        buf = (b.ct.c_uint8 * len(data)).from_buffer_copy(data)
        self.lib.session_snapshot_load(self.sess, buf, len(data))

    def close(self):
        if self.sess:
            self.lib.session_destroy(self.sess)
            self.sess = None


def stats_text(st):
    """One line of statistics (A2): saturation, conflicts, residual, dropped time, extensions."""
    if not st:
        return ""
    e = st["ext"]
    parts = [f"步 {st['steps']}", f"饱和 0x{st['saturation']:x}", f"冲突 {st['conflicts']}", f"残差 {st['residual']:.2e}",
             f"碰撞体 {st['colliders']}"]
    if st["dropped"] > 0:
        parts.append(f"丢弃 {st['dropped']:.3f}s")
    if 2 in e:
        parts.append(f"X2 {e[2][0]} 连 / {e[2][1]} 拉")
    if 5 in e:
        parts.append(f"X5 跳变 {e[5][2]}")
    if 9 in e:
        parts.append(f"X9 命中 {e[9][1]}")
    if 12 in e:
        parts.append(f"X12 命中 {e[12][0] + e[12][1]}")
    return " · ".join(parts)

def read_error(e):
    return f"[{getattr(e, 'code', 0)}] {getattr(e, 'detail', e)}"
