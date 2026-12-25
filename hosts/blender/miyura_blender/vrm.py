# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""VRM 1.0 / 0.x spring bones: reads the public GLB container, names the bones where simulated chains start and lists the
spring colliders (handed to the rig as VRM-source primitives). No bpy needed."""
import itertools
import json
import struct

import numpy as np

# TODO: only the roots are taken: spring stiffness / drag / gravity are not, and an explicit root keeps its weightless end
# bone, so VRM hair is longer and swings less than with 0.1.1.


def _fail(msg):
    raise ValueError(msg)


def parse(raw):
    """GLB 2.0 -> (json, version); version 1 = VRMC_springBone (preferred), 0 = VRM.secondaryAnimation."""
    if len(raw) < 20:
        _fail("VRM 文件过短")
    magic, ver, total = struct.unpack_from("<4sII", raw)
    clen, ctype = struct.unpack_from("<II", raw, 12)
    if magic != b"glTF" or ver != 2 or not 20 <= total <= len(raw):
        _fail("不是 glTF 2.0 二进制（GLB）文件")
    if ctype != 0x4E4F534A or 20 + clen > total:
        _fail("GLB 首块不是 JSON")
    js = json.loads(raw[20:20 + clen].decode("utf-8"), parse_constant=lambda s: _fail(f"JSON 含非法数值 {s}"))
    nodes = js.get("nodes") if isinstance(js, dict) else None
    if not isinstance(nodes, list) or not nodes or not all(isinstance(x, dict) for x in nodes):
        _fail("VRM 文件没有合法的节点表")
    ext = js.get("extensions") or {}
    if "VRMC_springBone" in ext:
        return js, 1
    if isinstance((ext.get("VRM") or {}).get("secondaryAnimation"), dict):
        return js, 0
    _fail("VRM 文件不含 VRMC_springBone 或 VRM.secondaryAnimation 扩展")


def _is_node(i, n):
    return type(i) is int and 0 <= i < n


def spring_roots(raw, bone_names):
    """Names of the armature bones where a VRM spring chain starts, plus warnings for entries that do not map onto the armature."""
    js, ver = parse(raw)
    nodes, ext, warn = js["nodes"], js["extensions"], []
    known = set(bone_names)
    node_bone = [x.get("name") if x.get("name") in known else None for x in nodes]
    roots = []

    def add(node, label):
        b = node_bone[node] if _is_node(node, len(nodes)) else None
        if b is None:
            warn.append(f"弹簧「{label}」的起始节点未匹配到骨骼，已跳过")
        elif b not in roots:
            roots.append(b)

    if ver:
        for s in ext["VRMC_springBone"].get("springs", []):
            joints = [j.get("node") for j in s.get("joints", [])]
            if len(joints) >= 2:
                add(joints[0], s.get("name", ""))
            else:
                warn.append(f"弹簧「{s.get('name', '')}」关节少于 2 个，已跳过")
    else:
        for g in ext["VRM"]["secondaryAnimation"].get("boneGroups", []):
            for r in g.get("bones", []):
                add(r, g.get("comment", ""))
    if not roots and not warn:
        _fail("VRM 文件里没有弹簧骨")
    return roots, warn, ver


def _node_worlds(nodes):
    """World matrix (4x4, glTF space) of every node, from its matrix or TRS and its parents."""
    n = len(nodes)
    parent = [-1] * n
    for i, x in enumerate(nodes):
        for c in x.get("children", []) or []:
            if _is_node(c, n):
                parent[c] = i
    local = []
    for x in nodes:
        if isinstance(x.get("matrix"), list) and len(x["matrix"]) == 16:
            local.append(np.asarray(x["matrix"], np.float64).reshape(4, 4).T)  # glTF matrices are column-major
            continue
        t = np.asarray(x.get("translation", [0, 0, 0]), np.float64)
        qx, qy, qz, qw = (float(v) for v in x.get("rotation", [0, 0, 0, 1]))
        sc = np.asarray(x.get("scale", [1, 1, 1]), np.float64)
        r = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                      [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                      [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
        m = np.eye(4)
        m[:3, :3], m[:3, 3] = r * sc, t
        local.append(m)
    world = [None] * n

    def get(i, depth=0):
        if world[i] is None:
            world[i] = local[i] if parent[i] < 0 or depth > n else get(parent[i], depth + 1) @ local[i]
        return world[i]
    return [get(i) for i in range(n)], parent


def colliders(raw):
    """Spring colliders in glTF world space: [(node index, kind "sphere" / "capsule", centre, tail, radius)], the node world
    matrices and parents. VRM 0.x stores offsets in Unity local axes ((x, y, -z) in the same node's glTF axes, X is never flipped), VRM 1.0 in the
    node's local glTF axes."""
    js, ver = parse(raw)
    nodes = js["nodes"]
    worlds, parent = _node_worlds(nodes)
    out = []

    def at(node, off):
        return (worlds[node] @ np.append(np.asarray(off, np.float64), 1.0))[:3]

    if ver:
        for c in js["extensions"]["VRMC_springBone"].get("colliders", []) or []:
            node, shape = c.get("node"), c.get("shape") or {}
            if not _is_node(node, len(nodes)):
                continue
            if "sphere" in shape:
                sh = shape["sphere"]
                p0 = at(node, sh.get("offset", [0, 0, 0]))
                out.append((node, "sphere", p0, p0, float(sh.get("radius", 0.0))))
            elif "capsule" in shape:
                sh = shape["capsule"]
                out.append((node, "capsule", at(node, sh.get("offset", [0, 0, 0])), at(node, sh.get("tail", [0, 0, 0])),
                            float(sh.get("radius", 0.0))))
    else:
        for g in js["extensions"]["VRM"]["secondaryAnimation"].get("colliderGroups", []) or []:
            node = g.get("node")
            if not _is_node(node, len(nodes)):
                continue
            for c in g.get("colliders", []) or []:
                o = c.get("offset") or {}
                p0 = at(node, [float(o.get("x", 0.0)), float(o.get("y", 0.0)), -float(o.get("z", 0.0))])  # Z only
                out.append((node, "sphere", p0, p0, float(c.get("radius", 0.0))))
    return out, worlds, parent, [x.get("name") for x in nodes]


def fit_axes(gl_points, host_points):
    """Signed axis permutation, uniform scale and offset taking glTF world points onto the host's, from matched bone heads.
    Returns (matrix 3x3 incl. scale, offset 3, mean residual)."""
    a, h = np.asarray(gl_points, np.float64), np.asarray(host_points, np.float64)
    ca, ch = a.mean(0), h.mean(0)
    sa, sh = np.sqrt(((a - ca) ** 2).sum(1).mean()), np.sqrt(((h - ch) ** 2).sum(1).mean())
    scale = sh / sa if sa > 1e-12 else 1.0
    best = None
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product((1.0, -1.0), repeat=3):
            m = np.zeros((3, 3))
            for r in range(3):
                m[r, perm[r]] = signs[r] * scale
            res = np.linalg.norm((a - ca) @ m.T + ch - h, axis=1).mean()
            if best is None or res < best[2]:
                best = (m, ch - ca @ m.T, res)
    return best
