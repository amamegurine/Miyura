# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Scene declarations of the build inputs: extension modes and fields, the frame interval, native colliders (scene objects,
PMX rigid bodies, VRM spring colliders), per-chain filters, X5 reference bones and X2 links. Everything is stored on the scene
by bone / chain-root name, so it survives re-analysis; a name the armature lacks is reported, never an error."""
import json

import numpy as np

from . import bridge as b, vrm

EXT_MODE = {"auto": 0, "off": 1, "on": 2}  # MIYURA_RIG_EXT_MODE_INHERIT / OFF / ON
KIND = {"sphere": 0, "capsule": 1, "tapered": 2, "box": 4, "plane": 5}  # core MIYURA_COLLIDER_*
SRC_HOST, SRC_PMX, SRC_VRM, SRC_WORLD = 2, 3, 4, 5
BONE_NONE = 0xFFFFFFFF
BUILD_FIT_ONLY, BUILD_NATIVE_ONLY = 4, 8
PHYS_SKIP_STATIC = 2  # MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS
FILTER_LAYERS, FILTER_NODES = 1, 2
ZONES = (1, 2, 4, 8)  # head, torso / legs, upper arms, forearms / hands
PMX_SHAPE = {"SPHERE": 0, "CAPSULE": 1, "BOX": 2}


def jload(p, name, default):
    raw = (getattr(p, name, "") or "").strip()
    if not raw:
        return default
    try:
        v = json.loads(raw)
    except ValueError:
        return default
    return v if isinstance(v, type(default)) else default


def jstore(p, name, value):
    setattr(p, name, json.dumps(value, ensure_ascii=False, sort_keys=True) if value else "")


def build_flags(p):
    return {"fit": BUILD_FIT_ONLY, "native": BUILD_NATIVE_ONLY}.get(getattr(p, "collider_source", "auto"), 0)


def customized(p):
    """The extension area differs from the automatic configuration."""
    return any(m != "auto" for m in jload(p, "ext_modes", {}).values()) or any(
        jload(p, k, d) for k, d in (("ext_fields", {}), ("x2_links", []), ("ref_bones", {}))) or float(getattr(p, "nominal_dt", 0.0)) > 0.0


def reset_extensions(p):
    for k in ("ext_modes", "ext_fields", "x2_links", "ref_bones"):
        setattr(p, k, "")
    p.nominal_dt = 0.0


# ---------------------------------------------------------------- native colliders from scene objects
def _unscaled(m):
    m = np.array(m, np.float64)
    for k in range(3):
        n = np.linalg.norm(m[:3, k])
        if n > 1e-12:
            m[:3, k] /= n
    return m


def object_collider(obj):
    """(kind, p0, p1, radii) of a scene object in its own unscaled frame, or None. Empty SPHERE -> sphere, CUBE -> box,
    SINGLE_ARROW -> plane (normal +Z); a mesh -> its bounding box, or a capsule along the long axis when it is elongated."""
    sc = np.abs(np.asarray(getattr(obj, "scale", (1.0, 1.0, 1.0)), np.float64))
    if obj.type == "EMPTY":
        size = float(getattr(obj, "empty_display_size", 1.0))
        kind = getattr(obj, "empty_display_type", "SPHERE")
        if kind == "CUBE":
            return "box", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), tuple(size * sc)
        if kind == "SINGLE_ARROW":
            return "plane", (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, 0.0)
        r = size * float(sc.max())
        return "sphere", (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (r, 0.0, 0.0)
    if obj.type == "MESH":
        bb = np.asarray([tuple(c) for c in obj.bound_box], np.float64) * sc
        lo, hi = bb.min(0), bb.max(0)
        c, half = 0.5 * (lo + hi), 0.5 * (hi - lo)
        ax = int(np.argmax(half))
        others = [half[k] for k in range(3) if k != ax]
        if half[ax] >= 1.5 * max(others):
            r = float(np.mean(others))
            d = np.zeros(3)
            d[ax] = max(half[ax] - r, 0.0)
            return "capsule", tuple(c - d), tuple(c + d), (r, 0.0, 0.0)
        return "box", tuple(c), tuple(c), tuple(half)
    return None


def scene_colliders(p, arm, sk, objects):
    """ColliderDesc of every object named in native_objects (call at the rest pose). Returns (descs, missing names)."""
    out, missing = [], []
    for name in [t.strip() for t in (getattr(p, "native_objects", "") or "").split(",") if t.strip()]:
        obj = objects.get(name)
        geo = object_collider(obj) if obj is not None else None
        if geo is None:
            missing.append(name)
            continue
        kind, p0, p1, radii = geo
        m = _unscaled(np.asarray(obj.matrix_world, np.float64))
        bone = BONE_NONE
        if obj.parent == arm and getattr(obj, "parent_type", "") == "BONE" and obj.parent_bone in sk.index:
            bone = sk.index[obj.parent_bone]
            m = np.linalg.inv(np.asarray(sk.rest[bone], np.float64).T) @ m
        d = b.new(b.ColliderDesc)
        d.kind, d.bone, d.source_kind = KIND[kind], bone, SRC_WORLD if bone == BONE_NONE else SRC_HOST
        d.local[:] = m.T.reshape(-1).tolist()  # host convention: column-major
        d.p0[:], d.p1[:], d.radii[:] = [float(v) for v in p0], [float(v) for v in p1], [float(v) for v in radii]
        out.append(d)
    return out, missing


# ---------------------------------------------------------------- PMX rigid bodies (mmd_tools objects) and VRM colliders
def pmx_bodies(objects, sk):
    """PhysicsBody / PhysicsJoint arrays from the mmd_tools rigid bodies and joints of the scene (rest pose), or None."""
    rig = [o for o in objects if getattr(o, "mmd_type", "") == "RIGID_BODY" and getattr(o, "mmd_rigid", None) is not None]
    if not rig:
        return None
    idx = {o.name: i for i, o in enumerate(rig)}
    bodies = (b.PhysicsBody * len(rig))()
    for i, o in enumerate(rig):
        r, bd = o.mmd_rigid, bodies[i]
        bd.bone = sk.index.get(getattr(r, "bone", ""), BONE_NONE)
        bd.kind, bd.shape = int(r.type), PMX_SHAPE.get(r.shape, 0)
        bd.group = int(r.collision_group_number)
        bd.ignore_mask = sum(1 << k for k in range(16) if r.collision_group_mask[k])
        bd.size[:] = [float(v) for v in r.size]
        bd.world_matrix[:] = np.asarray(o.matrix_world, np.float64).T.reshape(-1).tolist()
    joints = []
    for j in objects:
        rc = getattr(j, "rigid_body_constraint", None) if getattr(j, "mmd_type", "") == "JOINT" else None
        if rc is not None and rc.object1 is not None and rc.object2 is not None and rc.object1.name in idx and rc.object2.name in idx:
            joints.append((idx[rc.object1.name], idx[rc.object2.name]))
    jarr = (b.PhysicsJoint * max(1, len(joints)))(*joints)
    return bodies, len(rig), jarr, len(joints)


def vrm_colliders(raw, sk):
    """ColliderDesc (source VRM) of the spring colliders, placed on the armature by matching glTF nodes to bone heads.
    Returns (descs, warnings)."""
    cols, worlds, parent, names = vrm.colliders(raw)
    if not cols:
        return [], []
    pairs = [(worlds[i][:3, 3], sk.head[sk.index[n]]) for i, n in enumerate(names) if n in sk.index]
    if len(pairs) < 4:
        return [], ["VRM 碰撞体：与骨架同名的节点不足 4 个，无法对齐，已跳过"]
    m, off, res = vrm.fit_axes([a for a, _ in pairs], [h for _, h in pairs])
    height = float(np.ptp(np.asarray([h for _, h in pairs]), axis=0).max()) or 1.0
    if res > 0.01 * height:
        return [], [f"VRM 碰撞体：节点与骨骼对不齐（平均偏差 {res:.4f}），已跳过"]
    out, warn = [], []
    scale = float(np.abs(np.linalg.det(m))) ** (1.0 / 3.0)
    for node, kind, c, t, r in cols:
        n = node
        while n >= 0 and names[n] not in sk.index:
            n = parent[n]
        if n < 0:
            warn.append(f"VRM 碰撞体：节点 {names[node]} 不在骨架里，已跳过")
            continue
        bone = sk.index[names[n]]
        inv = np.linalg.inv(np.asarray(sk.rest[bone], np.float64).T)
        d = b.new(b.ColliderDesc)
        d.kind, d.bone, d.source_kind = KIND[kind], bone, SRC_VRM
        d.local[:] = np.eye(4).reshape(-1).tolist()
        d.p0[:] = (inv @ np.append(m @ c + off, 1.0))[:3].tolist()
        d.p1[:] = (inv @ np.append(m @ t + off, 1.0))[:3].tolist()
        d.radii[0] = float(r) * scale
        out.append(d)
    return out, warn


# ---------------------------------------------------------------- application to a context
def apply_context(lib, ctx, p, colliders, physics, fitted=True):
    """Before discovery: frame interval, extension modes and fields, native colliders, PMX mode. fitted: the body colliders can be
    fitted to a skin."""
    if lib.has("set_extension_mode"):
        exts = {e["key"]: e["id"] for e in b.extensions(lib)}
        for key, mode in jload(p, "ext_modes", {}).items():
            if key in exts and mode in ("on", "off"):
                lib.set_extension_mode(ctx, exts[key], EXT_MODE[mode])
        for name, v in jload(p, "ext_fields", {}).items():
            key, _, field = name.partition(".")
            if key in exts and field:
                f = field.encode()
                lib.set_extension_param(ctx, exts[key], f, len(f), (b.F * 1)(float(v)), 1)
    for d in colliders:
        lib.add_collider(ctx, b.by(d), b.by(b.U(0)))
    if physics is not None:
        bodies, nb, joints, nj = physics
        # The static bodies of a PMX are shaped for its own solver: they overlap the skirt at rest, and the skirt keeps swinging
        # against them. By default they only anchor the chains, and the colliders are fitted to the skin.
        anchors_only = fitted and getattr(p, "collider_source", "auto") == "auto"
        lib.set_physics_rig(ctx, bodies, nb, joints, nj, PHYS_SKIP_STATIC if anchors_only else 0)


def chain_index(lib, ctx, sk):
    """Root bone name -> discovered chain index."""
    out = {}
    for i in range(lib.count("get_chain_count", ctx)):
        ci = lib.struct("get_chain_info", b.ChainInfo, ctx, i)
        out.setdefault(sk.names[ci.root_bone], i)
    return out


def apply_chains(lib, ctx, sk, p):
    """After discovery: chain filters, reference bones, X2 links. Returns the names that were not found."""
    if not lib.has("set_chain_filter_ex"):
        return []
    chains, missing = chain_index(lib, ctx, sk), []
    for root, f in jload(p, "chain_filters", {}).items():
        if root not in chains or not isinstance(f, dict):
            missing.append(f"过滤 {root}")
            continue
        cf = b.new(b.ChainFilter)
        if f.get("z") is not None:
            cf.flags |= FILTER_LAYERS
            cf.layer_mask = int(f["z"])
        nodes = [int(n) for n in f.get("n", []) if 0 <= int(n) < 64]
        if nodes:
            cf.flags |= FILTER_NODES
            cf.node_exclude_mask = sum(1 << n for n in set(nodes))
        lib.set_chain_filter_ex(ctx, chains[root], b.by(cf))
    refs = jload(p, "ref_bones", {})
    if refs:
        n = lib.count("get_chain_count", ctx)
        arr = (b.I * max(1, n))(*([-1] * max(1, n)))
        for root, bone in refs.items():
            if root not in chains or bone not in sk.index:
                missing.append(f"参考骨 {root} → {bone}")
                continue
            arr[chains[root]] = sk.index[bone]
        lib.set_chain_reference_bones(ctx, arr, n)
    links = []
    for l in jload(p, "x2_links", []):
        a, c = chains.get(l.get("a")), chains.get(l.get("b"))
        if a is None or c is None:
            missing.append(f"X2 {l.get('a')} ↔ {l.get('b')}")
            continue
        links.append((a, c, int(l.get("d", 1)), int(l.get("n", 1)), float(l.get("k", 1.0)), float(l.get("s", 1.1))))
    if links or jload(p, "x2_links", []):
        lib.set_x2_links(ctx, (b.X2Link * max(1, len(links)))(*links), len(links))
    return missing
