#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""VRM 1.0 / 0.x spring-bone takeover in the Blender host (miyura_blender/vrm.py + sampling.py).

All inputs are synthetic GLB / JSON vectors written from the public glTF 2.0 / VRMC_springBone 1.0 /
VRM 0.x secondaryAnimation specs; no .vrm file or data extracted from one is used. Runs with the mocked
bpy of test_blender_host.py and the real rig DLL (argv[1]).
"""
import ctypes as ct
import json
import math
import os
import struct
import sys
import tempfile
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_blender_host as H  # noqa: E402  (installs the bpy mock, handles the DLL argument)
import test_blender_meshfit as MF  # noqa: E402

B, S, UI, PV = H.bridge, H.sampling, H.ui, H.preview
from miyura_blender import vrm as V  # noqa: E402

H.BPF.path = types.SimpleNamespace(abspath=lambda p: p)
NONE = 0xFFFFFFFF
Q1 = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)   # glTF Y-up -> Blender Z-up
Q2 = np.array([[-1, 0, 0], [0, 0, 1], [0, 1, 0]], float)   # VRM 0.x imported with a 180 degree turn
Q3 = np.eye(3)
TMP = tempfile.TemporaryDirectory(prefix="miyura_vrm_")


# ---------------------------------------------------------------- synthetic glTF / VRM writers
def glb(js, raw_json=None):
    b = raw_json if raw_json is not None else json.dumps(js).encode()
    b += b" " * ((-len(b)) % 4)
    return struct.pack("<4sII", b"glTF", 2, 20 + len(b)) + struct.pack("<II", len(b), 0x4E4F534A) + b


def _rot(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def _trs(d):
    m = np.eye(4)
    m[:3, :3] = _rot(d.get("rotation", (0, 0, 0, 1))) @ np.diag(d.get("scale", (1, 1, 1)))
    m[:3, 3] = d.get("translation", (0, 0, 0))
    return m


def spec_nodes(spec):
    """spec: [(name, parent, translation | trs-dict)] -> (glTF nodes, name -> index, name -> world 4x4)."""
    ix = {s[0]: i for i, s in enumerate(spec)}
    nodes, W = [], {}
    for nm, par, t in spec:
        d = dict(t) if isinstance(t, dict) else {"translation": list(t)}
        nodes.append(dict(name=nm, **{k: list(v) for k, v in d.items()}))
        W[nm] = (W[par] if par else np.eye(4)) @ _trs(d)
    for nm, par, _ in spec:
        if par:
            nodes[ix[par]].setdefault("children", []).append(ix[nm])
    return nodes, ix, W


def chain(names, parent, start, step):
    return [(n, parent if k == 0 else names[k - 1], start if k == 0 else step) for k, n in enumerate(names)]


def body(f=1):
    """f = +1: VRM 1.0 (left +X, front +Z); f = -1: VRM 0.x (left -X, front -Z)."""
    return [("Root", None, (0, 0, 0)), ("Hips", "Root", (0, 0.9, 0)), ("Spine", "Hips", (0, 0.12, 0)),
            ("Chest", "Spine", (0, 0.15, 0)), ("Neck", "Chest", (0, 0.18, 0)), ("Head", "Neck", (0, 0.08, 0)),
            ("HeadTop", "Head", (0, 0.25, 0)), ("L_UpperArm", "Chest", (0.15 * f, 0.12, 0)),
            ("L_LowerArm", "L_UpperArm", (0.25 * f, 0, 0)), ("R_UpperArm", "Chest", (-0.15 * f, 0.12, 0)),
            ("R_LowerArm", "R_UpperArm", (-0.25 * f, 0, 0)), ("L_UpperLeg", "Hips", (0.08 * f, -0.05, 0)),
            ("L_LowerLeg", "L_UpperLeg", (0, -0.4, 0))]


BODY = {s[0] for s in body()}


def vrm1(spec, springs, colliders=(), groups=(), head="Head"):
    nodes, ix, _ = spec_nodes(spec)
    nd = lambda n: ix[n] if isinstance(n, str) else n
    sb = {"specVersion": "1.0",
          "colliders": [{"node": nd(n), "shape": sh} for n, sh in colliders],
          "colliderGroups": [{"name": f"g{k}", "colliders": list(g)} for k, g in enumerate(groups)],
          "springs": [{"name": nm, "joints": [{"node": nd(j), "stiffness": 1.0, "dragForce": 0.4, "gravityPower": 0.0,
                                                "gravityDir": [0, -1, 0], "hitRadius": 0.02} for j in js],
                       "colliderGroups": list(cg)} for nm, js, cg in springs]}
    ext = {"VRMC_springBone": sb}
    if head:
        ext["VRMC_vrm"] = {"specVersion": "1.0", "humanoid": {"humanBones": {"head": {"node": ix[head]}}}}
    return {"asset": {"version": "2.0"}, "nodes": nodes, "extensionsUsed": list(ext), "extensions": ext}


def vrm0(spec, bone_groups, collider_groups=()):
    nodes, ix, _ = spec_nodes(spec)
    nd = lambda n: ix[n] if isinstance(n, str) else n
    sa = {"boneGroups": [dict(comment=c, stiffiness=0.5, gravityPower=0.1, gravityDir={"x": 0.1, "y": -1.0, "z": 0.3},
                              dragForce=0.4, hitRadius=0.02, center=-1, bones=[nd(b) for b in bs], colliderGroups=list(cg))
                         for c, bs, cg in bone_groups],
          "colliderGroups": [{"node": nd(n), "colliders": [{"offset": dict(zip("xyz", o)), "radius": r} for o, r in cs]}
                             for n, cs in collider_groups]}
    ext = {"VRM": {"exporterVersion": "synthetic", "secondaryAnimation": sa,
                   "humanoid": {"humanBones": [{"bone": "head", "node": ix["Head"]}]}}}
    return {"asset": {"version": "2.0"}, "nodes": nodes, "extensions": ext}


def write(js, name):
    p = os.path.join(TMP.name, name)
    with open(p, "wb") as f:
        f.write(glb(js))
    return p


# ---------------------------------------------------------------- synthetic Blender armature from the same spec
def _ry90():
    return np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)


def make_arm(spec, Q=Q1, s=1.0, t=(0, 0, 0), drop=(), roll=(), anim=BODY, extra=()):
    """Blender armature = s * Q * glTF world + t; dropped nodes are folded into the parent's tail."""
    H.BPF.data.objects.clear()
    H.BPF.data.actions.clear()
    for k in ("add", "rem", "nocol"):
        S.OV[k].clear()
    for k in ("grp", "pre"):
        S.OV[k].clear()
    _, _, W = spec_nodes(spec)
    T = lambda nm: s * (Q @ W[nm][:3, 3]) + np.asarray(t, float)
    kids = {}
    for nm, par, _ in spec:
        kids.setdefault(par, []).append(nm)
    bones, pbs, mats = H._MockBoneCollection(), [], []
    byname = {}
    for nm, par, _ in list(spec) + list(extra):
        if nm in drop:
            continue
        p = par
        while p in drop:
            p = next(x[1] for x in spec if x[0] == p)
        h = T(nm) if nm in W else np.asarray(extra_head(extra, nm, byname), float)
        ch = [c for c in kids.get(nm, ()) if np.linalg.norm(T(c) - h) > 1e-4]
        if ch:
            tl = T(ch[0])
        elif p:
            d = h - np.asarray(byname[p].head_local, float)
            tl = h + 0.05 * s * d / (np.linalg.norm(d) or 1)
        else:
            tl = h + 0.1 * s * (Q @ np.array([0, 1.0, 0]))
        m = H._bone_col_matrix(h, tl).astype(float)
        if nm in roll:
            M = m.T.copy()
            M[:3, :3] = M[:3, :3] @ _ry90()
            m = M.T
        b = H._MockBone(nm, byname.get(p), h, tl, m)
        byname[nm] = b
        bones.append(b)
        pbs.append(H._MockPoseBone(nm))
        mats.append(m.astype(np.float32))
    n = len(bones)
    act = H.BPF.data.actions.new("BaseAnim")
    for b in bones:
        if b.name in anim:
            act.fcurves.new(f'pose.bones["{b.name}"].location', index=0)
    rest = np.stack(mats).astype(np.float32)
    pose = rest.copy()
    q = np.zeros((n, 4), np.float32)
    q[:, 0] = 1
    arm = H._MockObject("VrmArm", "ARMATURE")
    arm.data = type("D", (), {"bones": bones})()
    arm.pose = type("P", (), {"bones": H._MockPoseBoneCollection(pbs, pose, q)})()
    arm.animation_data_create().action = act
    arm._rest, arm._pose = rest, pose
    H.BPF.data.objects.append(arm)
    sc = H._MockScene(objects=[arm])
    sc.miyura = H.BPF.types.Scene.miyura.make_default()
    sc.miyura.presets_json = ""
    sc.miyura.synced = ""
    ctx = type("Ctx", (), {"scene": sc, "object": arm, "selected_pose_bones": []})()
    return ctx, sc, arm


def extra_head(extra, nm, byname):
    return next(x[2] for x in extra if x[0] == nm)


def arrays(arm):
    bs = arm.data.bones
    nm = [b.name for b in bs]
    ix = {s: i for i, s in enumerate(nm)}
    par = [ix[b.parent.name] if b.parent else -1 for b in bs]
    hd = np.stack([b.head_local for b in bs]).astype(float)
    rm = np.stack([b.matrix_local for b in bs]).astype(float).ravel()
    return nm, par, hd, rm, ix


def prim_world(arm, pr, k):
    """Prim point k (7 = point_a, 8 = point_b) back to armature space via the bone's matrix_local."""
    M = arm.data.bones[pr[1]].matrix_local.astype(float).T
    return (M @ np.array([*pr[k], 1.0]))[:3]


def spy(lib, names):
    calls = {n: [] for n in names}
    for n in names:
        orig = getattr(lib, n)

        def wrap(*a, _o=orig, _n=n):
            if _n == "load_skeleton":
                d = a[1]._obj
                calls[_n].append([(e.n.decode(), e.f) for e in (B.BoneEntry * d.n).from_address(d.b)])
            elif _n == "set_candidates":
                v = list(a[1]) if a[1] is not None else []
                calls[_n].append([tuple(v[i:i + 4]) for i in range(0, len(v), 4)])
            elif _n == "set_collider_prims":
                calls[_n].append([(p.sh, p.a, p.b, p.g, p.im, p.s, p.r) for p in (a[1]._obj if a[1] is not None else ())])
            elif _n == "select_colliders":
                calls[_n].append(list(a[1]))
            else:
                calls[_n].append(a)
            return _o(*a)

        setattr(lib, n, wrap)
    return calls


def chains(l, c, nms):
    out = {}
    pn = {v: k for k, v in S._pt(l, c).items()}
    for k, f in enumerate(S._chains(l, c)[1]):
        raw = bytes(f)
        bn = B.qbuf(l.get_chain_bones, B._T["u"], c, k)
        out[nms[f.root]] = dict(k=k, info=f, bones=[nms[i] for i in bn], nodes=f.nodes,
                                tail=f.nodes > len(bn), pchain=int.from_bytes(raw[16:20], "little", signed=True),
                                rule=B.qbuf(l.get_rule_text, B._T["c"], c, f.rule, 1, 0) if f.rule >= 0 else "",
                                preset=pn.get(f.preset, ""), skip=f.skip, flags=f.flags)
    return out


def build(sc, arm, path=None):
    if path is not None:
        sc.miyura.vrm_path = path
    l = B.load_lib(sc.miyura.dll_path)
    return l, S.build_pipeline(l, arm, sc.miyura)


def bake(l, c, arm, nf=24):
    g = B.ns(B.SessionCfg)
    l.session_config_default(B.by(g))
    g.insp = 1
    s = B._T["p"]()
    l.session_create(c, B.by(g), B.by(s))
    try:
        si = B.ns(B.SessionInfo)
        l.session_query_info(s, B.by(si))
        m = np.empty((nf, si.nb * 16), np.float32)
        for i in range(nf):
            fr = arm._rest.copy()
            fr[:, 3, 0] += np.float32(0.04 * math.sin(0.35 * i))
            fr[:, 3, 1] += np.float32(0.03 * math.cos(0.5 * i))
            m[i] = fr.ravel()
        w = np.tile(np.eye(4, dtype=np.float32).ravel(), (nf, 1))
        fi = np.zeros(nf, B.FRAME_INFO_DTYPE)
        fi["struct_size"], fi["f"], fi["i"], fi["dt"], fi["ts"], fi["bw"] = 40, 4, np.arange(nf), 1 / 60, 1.0, 1.0
        oq = np.empty((nf, si.no * 4), np.float32)
        st = B.ns(B.FrameStats)
        l.session_bake_offline(s, m.ctypes.data, w.ctypes.data, fi.ctypes.data, nf, oq.ctypes.data, None, B.by(st))
        return oq
    finally:
        l.session_destroy(s)


def hair_spec(f=1, n_short=4, n_long=6):
    sp = body(f)
    sp += chain([f"Hair_A{i}" for i in range(1, n_short)] + ["Hair_A_end"], "Head", (0.05, 0.05, -0.08 * f), (0, -0.04, 0))
    sp += chain([f"Hair_B{i}" for i in range(1, n_long)] + ["Hair_B_end"], "Head", (-0.05, 0.05, -0.08 * f), (0, -0.08, 0))
    sp += chain(["Skirt_F1", "Skirt_F2", "Skirt_F3", "Skirt_F_end"], "Hips", (0, -0.02, 0.12 * f), (0, -0.1, 0.02 * f))
    return sp


class TestVRM(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        H.miyura_blender.register()

    @classmethod
    def tearDownClass(cls):
        H.miyura_blender.unregister()

    # ------------------------------------------------------------
    def test_q505_1_glb_json_parse_and_validation(self):
        sp = hair_spec()
        js = vrm1(sp, [("A", ["Hair_A1", "Hair_A2", "Hair_A3", "Hair_A_end"], [])])
        got, ver, pa, od = V.parse(glb(js))
        self.assertEqual(ver, 1)
        self.assertEqual(len(pa), len(sp))
        self.assertEqual(sorted(od), list(range(len(sp))))
        good = glb(js)
        bad = {
            "magic": b"glTX" + good[4:],
            "version": good[:4] + struct.pack("<I", 1) + good[8:],
            "chunk": good[:16] + struct.pack("<I", 0x004E4942) + good[20:],
            "truncated": good[:len(good) // 2],
            "short": good[:12],
            "length": good[:8] + struct.pack("<I", len(good) + 4) + good[12:],
            "nan": glb(None, json.dumps(js).replace('"stiffness": 1.0', '"stiffness": NaN', 1).encode()),
            "inf": glb(None, json.dumps(js).replace('"dragForce": 0.4', '"dragForce": -Infinity', 1).encode()),
            "no_nodes": glb({"extensions": js["extensions"]}),
            "no_ext": glb({"nodes": js["nodes"]}),
        }
        cyc = json.loads(json.dumps(js))
        cyc["nodes"][2].setdefault("children", []).append(1)   # Spine -> Hips: second parent / cycle
        bad["cycle"] = glb(cyc)
        cyc2 = {"nodes": [{"name": "a", "children": [1]}, {"name": "b", "children": [0]}], "extensions": js["extensions"]}
        bad["cycle2"] = glb(cyc2)
        for k, raw in bad.items():
            with self.assertRaises(ValueError, msg=k):
                V.parse(raw)
        with self.assertRaisesRegex(ValueError, "VRMC_springBone"):
            V.parse(bad["no_ext"])

    # ------------------------------------------------------------
    def test_q505_2_vrm1_chains_end_joint_modes_and_rejections(self):
        sp = hair_spec()
        A = ["Hair_A1", "Hair_A2", "Hair_A3", "Hair_A_end"]
        Bn = ["Hair_B1", "Hair_B2", "Hair_B3", "Hair_B4", "Hair_B5", "Hair_B_end"]
        path = write(vrm1(sp, [("A", A, []), ("B", Bn, [])]), "t2.vrm")
        # (1) _end present as its own bone -> IS_END, node_count == len(joints), no tail node
        ctx, sc, arm = make_arm(sp)
        l = B.load_lib(sc.miyura.dll_path)
        cl = spy(l, ["load_skeleton", "set_candidates", "suggest_candidates"])
        sc.miyura.vrm_path = path
        c, nms, mc, cs, nc = S.build_pipeline(l, arm, sc.miyura)
        try:
            self.assertEqual(S.DETECT, 2)
            self.assertEqual(cl["suggest_candidates"], [])   # no heuristic candidates
            flags = dict(cl["load_skeleton"][0])
            for nm in ("Hair_A_end", "Hair_B_end"):
                self.assertTrue(flags[nm] & 8, nm)
            self.assertFalse(flags["Hair_A3"] & 8)
            self.assertEqual({nms[x[0]] for x in cl["set_candidates"][0]}, set(A + Bn))
            ch = chains(l, c, nms)
            self.assertEqual(set(ch), {"Hair_A1", "Hair_B1"})
            self.assertEqual((ch["Hair_A1"]["nodes"], ch["Hair_A1"]["tail"]), (4, False))
            self.assertEqual(ch["Hair_A1"]["bones"], A)
            self.assertEqual((ch["Hair_B1"]["nodes"], ch["Hair_B1"]["tail"]), (6, False))
        finally:
            l.destroy(c)
        # (2) _end folded into the parent's tail by the importer -> tail node carries the last joint
        ctx, sc, arm = make_arm(sp, drop={"Hair_A_end", "Hair_B_end"})
        l = B.load_lib(sc.miyura.dll_path)
        cl = spy(l, ["load_skeleton"])
        sc.miyura.vrm_path = path
        c, nms, *_ = S.build_pipeline(l, arm, sc.miyura)
        try:
            self.assertFalse(any(f & 8 for _, f in cl["load_skeleton"][0]))
            ch = chains(l, c, nms)
            self.assertEqual((ch["Hair_A1"]["nodes"], ch["Hair_A1"]["tail"]), (4, True))
            self.assertEqual(ch["Hair_A1"]["bones"], A[:-1])
            self.assertEqual((ch["Hair_B1"]["nodes"], ch["Hair_B1"]["tail"]), (6, True))
            np.testing.assert_allclose(arm.data.bones["Hair_A3"].tail_local, make_arm(sp)[2].data.bones["Hair_A_end"].head_local, atol=1e-6)
        finally:
            l.destroy(c)
        # (3) rejected springs: non-contiguous, < 2 joints, missing non-last joint, cross-spring overlap, end -> root
        sp3 = sp + chain(["Hair_C1", "Hair_C2", "Hair_C3"], "Head", (0.0, 0.06, -0.1), (0, -0.05, 0)) \
            + chain(["Hair_D1", "Hair_D2"], "Hair_A_end", (0, -0.03, 0), (0, -0.04, 0))
        js = vrm1(sp3, [("A", A, []), ("gap", ["Hair_B1", "Hair_B3", "Hair_B4"], []), ("one", ["Hair_B1"], []),
                        ("miss", ["Hair_C1", "Hair_C2", "Hair_C3"], []), ("dup", ["Hair_A2", "Hair_A3"], []),
                        ("oob", [999, 1000], []), ("tail2root", ["Hair_D1", "Hair_D2"], []), ("B", Bn, [])])
        ctx, sc, arm = make_arm(sp3, drop={"Hair_C2"})
        nm, par, hd, rm, ix = arrays(arm)
        R = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual({nm[b] for b, *_ in R["cand"]}, set(A + Bn))
        for w in ("gap", "one", "miss", "dup", "oob", "tail2root"):
            self.assertTrue(any(f"「{w}」" in x for x in R["warn"]), (w, R["warn"]))
        self.assertEqual(R["springs"], 8)
        self.assertEqual(len(R["raw"]), 2)
        # (4) the file has springs but none matches this armature -> explicit error, not NO_CHAINS
        other = body() + chain(["Tail1", "Tail2", "Tail3"], "Hips", (0, 0, -0.1), (0, -0.1, -0.05))
        ctx, sc, arm = make_arm(other)
        sc.miyura.vrm_path = path
        with self.assertRaisesRegex(ValueError, "无一匹配"):
            build(sc, arm)
        op = UI.MIYURA_OT_act()
        op.act = "analyze"
        self.assertEqual(op.execute(ctx), {"CANCELLED"})
        self.assertEqual(op.reports[-1][0], {"ERROR"})
        self.assertIn("无一匹配", op.reports[-1][1])
        # a file that declares no springs at all hands an empty candidate list to the rig (static model)
        nm, par, hd, rm, ix = arrays(arm)
        R0 = V.load(glb(vrm1(other, [])), nm, par, hd, rm)
        self.assertEqual((R0["cand"], R0["springs"]), ([], 0))

    # ------------------------------------------------------------
    def test_q505_3_vrm1_sphere_capsule_retarget_to_bone_local(self):
        sp = hair_spec()
        # collider node with a non-unit rotation and uniform scale; its children re-centred so the body stays put
        sp = [(n, p, {"translation": [0, 0.15, 0], "rotation": [0.2, 0.3, 0.1, 0.927], "scale": [1.5, 1.5, 1.5]}) if n == "Chest" else (n, p, t)
              for n, p, t in sp]
        cols = [("Head", {"sphere": {"offset": [0.01, 0.05, -0.02], "radius": 0.09}}),
                ("Chest", {"capsule": {"offset": [0.02, 0.0, 0.03], "tail": [-0.04, 0.08, 0.01], "radius": 0.07}}),
                ("L_UpperArm", {"capsule": {"offset": [0.0, 0.0, 0.0], "tail": [0.0, 0.0, 0.0000001], "radius": 0.04}}),
                ("L_LowerArm", {"plane": {"offset": [0, 0, 0], "normal": [0, 1, 0]}}),
                ("R_UpperArm", {"sphere": {"offset": [0, 0, 0], "radius": 0.0}}),
                ("R_LowerArm", {"sphere": {"offset": [0, 0, 0], "radius": -1}})]
        js = vrm1(sp, [("A", ["Hair_A1", "Hair_A2", "Hair_A3", "Hair_A_end"], [0])], cols, [[0, 1, 2, 3, 4, 5]])
        _, _, W = spec_nodes(sp)
        rotz = np.array([[math.cos(0.5), -math.sin(0.5), 0], [math.sin(0.5), math.cos(0.5), 0], [0, 0, 1]])
        for Q, s, t, roll in ((Q1, 1.0, (0, 0, 0), ()), (Q1, 1.0, (0.3, -0.2, 0.05), {"Head", "Chest", "L_UpperArm"}),
                              (Q3, 1.0, (0, 0, 0), {"Head"}), (Q2, 1.0, (0, 0, 0), ()), (Q1, 100.0, (0, 0, 0), ()),
                              (rotz @ Q1, 1.0, (0.1, 0, 0), {"Chest"})):
            ctx, sc, arm = make_arm(sp, Q=Q, s=s, t=t, roll=roll)
            nm, par, hd, rm, ix = arrays(arm)
            R = V.load(glb(js), nm, par, hd, rm)
            np.testing.assert_allclose(R["Q"], Q, atol=1e-6)
            self.assertAlmostEqual(R["s"], s, delta=1e-6 * s)
            pr = R["prims"]
            self.assertEqual([(p[0], nm[p[1]], p[3], p[4], p[5]) for p in pr],
                             [(1, "Head", 0, 0, 2), (2, "Chest", 0, 0, 2), (1, "L_UpperArm", 0, 0, 2)])
            exp = lambda node, off: s * (Q @ (W[node] @ np.array([*off, 1.0]))[:3]) + np.asarray(t)
            np.testing.assert_allclose(prim_world(arm, pr[0], 7), exp("Head", [0.01, 0.05, -0.02]), atol=1e-5)
            np.testing.assert_allclose(prim_world(arm, pr[1], 7), exp("Chest", [0.02, 0.0, 0.03]), atol=1e-5)
            np.testing.assert_allclose(prim_world(arm, pr[1], 8), exp("Chest", [-0.04, 0.08, 0.01]), atol=1e-5)
            np.testing.assert_allclose(prim_world(arm, pr[2], 7), exp("L_UpperArm", [0, 0, 0]), atol=1e-5)
            sn = lambda node: np.linalg.norm(W[node][:3, :3], axis=0).mean()   # Head inherits the Chest scale 1.5
            self.assertAlmostEqual(pr[0][6], 0.09 * sn("Head") * s, delta=1e-7 * s)
            self.assertAlmostEqual(pr[1][6], 0.07 * 1.5 * s, delta=1e-6 * s)
            self.assertAlmostEqual(sn("Head"), 1.5, places=9)
            self.assertEqual(sum("形状不受支持" in w for w in R["warn"]), 1)
            self.assertEqual(sum("半径非正" in w for w in R["warn"]), 2)

    # ------------------------------------------------------------
    def test_q505_4_vrm0_full_features(self):
        sp = body(-1)
        sp += chain(["L_Bust1", "L_Bust2"], "Chest", (0.06 * -1, 0.02, -0.06), (0, 0, -0.05))
        sp += chain(["R_Bust1", "R_Bust2"], "Chest", (-0.06 * -1, 0.02, -0.06), (0, 0, -0.05))
        sp += chain(["HairRoot", "Hair1", "Hair2", "Hair3", "Hair4"], "Head", (0, 0.1, 0.06), (0, -0.07, 0.01))
        sp += chain(["Br1", "Br2"], "Hair1", (0.04, -0.02, 0), (0.0, -0.06, 0))
        unity = [(-0.05, 0.01, 0.02), (0.0, 0.05, -0.03)]
        bgs = [("Bust", ["L_Bust1", "R_Bust1"], [1]), ("Hair", ["HairRoot"], [0, 1]), ("Nested", ["Hair1"], [0]),
               ("Oob", [999], [])]
        cgs = [("L_UpperArm", [(unity[0], 0.04)]), ("Head", [(unity[1], 0.08)])]
        js = vrm0(sp, bgs, cgs)
        _, _, W = spec_nodes(sp)
        for Q in (Q1, Q2):
            ctx, sc, arm = make_arm(sp, Q=Q)
            nm, par, hd, rm, ix = arrays(arm)
            R = V.load(glb(js), nm, par, hd, rm)
            self.assertEqual(R["ver"], 0)
            np.testing.assert_allclose(R["Q"], Q, atol=1e-9)
            self.assertEqual(R["end"], set())                       # leaves keep their geometric tail
            self.assertEqual(len(R["raw"]), 3)
            self.assertEqual(R["raw"][0]["stiffness"], 0.5)          # 'stiffiness' spelling of the 0.x schema
            self.assertEqual(R["raw"][0]["gravityDir"], (0.1, -1.0, -0.3))   # only Z negated
            self.assertTrue(any("Nested" in w for w in R["warn"]) and any("999" in w for w in R["warn"]))
            pr = R["prims"]
            self.assertEqual([nm[p[1]] for p in pr], ["L_UpperArm", "Head"])
            for p, node, (x, y, z) in zip(pr, ("L_UpperArm", "Head"), unity):
                want = Q @ (W[node] @ np.array([x, y, -z, 1.0]))[:3]   # Unity local -> glTF local is (x, y, -z)
                np.testing.assert_allclose(prim_world(arm, p, 7), want, atol=1e-5)
                wrong = Q @ (W[node] @ np.array([-x, y, z, 1.0]))[:3]
                if abs(x) > 1e-9:
                    self.assertGreater(np.linalg.norm(prim_world(arm, p, 7) - wrong), 1e-3)
            # left arm collider lands on the left (glTF -X for 0.x) side of the arm bone's head
            la = prim_world(arm, pr[0], 7) - arm.data.bones["L_UpperArm"].head_local
            np.testing.assert_allclose(la, Q @ np.array([-0.05, 0.01, -0.02]), atol=1e-5)
            # classes: arm collider only for Hair (spring 1); head collider for Bust (spring 0) and Hair
            self.assertEqual([p[3] for p in pr], [0, 1])
            cd = {nm[b]: (g, m) for b, g, m in R["cand"]}
            self.assertEqual(cd["L_Bust1"], (15, 0b01))
            self.assertEqual(cd["HairRoot"], (15, 0b00))
            for k in ("Hair1", "Hair2", "Hair3", "Hair4", "Br1", "Br2"):
                self.assertEqual(cd[k], cd["HairRoot"])          # the forked subtree inherits the group's mask
            self.assertEqual(R["sname"][nm.index("Br2")], "Hair")
        # through the pipeline: trunk + branch sub-chain with the same filter, no IS_END, tails untouched
        ctx, sc, arm = make_arm(sp, Q=Q2)
        tails = {b.name: b.tail_local.copy() for b in arm.data.bones}
        l = B.load_lib(sc.miyura.dll_path)
        cl = spy(l, ["load_skeleton", "select_colliders"])
        sc.miyura.vrm_path = write(js, "t4.vrm")
        c, nms, mc, cs, nc = S.build_pipeline(l, arm, sc.miyura)
        try:
            self.assertFalse(any(f & 8 for _, f in cl["load_skeleton"][0]))
            self.assertEqual(cl["select_colliders"][0][1] & 8, 0)
            ch = chains(l, c, nms)
            self.assertEqual(set(ch), {"L_Bust1", "R_Bust1", "HairRoot", "Br1"})
            self.assertEqual(ch["HairRoot"]["bones"], ["HairRoot", "Hair1", "Hair2", "Hair3", "Hair4"])
            self.assertTrue(ch["HairRoot"]["tail"])
            self.assertEqual(ch["Br1"]["pchain"], ch["HairRoot"]["k"])
            for b in arm.data.bones:
                np.testing.assert_array_equal(b.tail_local, tails[b.name])
        finally:
            l.destroy(c)
        # both extensions in one file: 1.0 wins
        both = vrm1(sp, [("H", ["HairRoot", "Hair1", "Hair2", "Hair3"], [])])
        both["extensions"]["VRM"] = js["extensions"]["VRM"]
        self.assertEqual(V.parse(glb(both))[1], 1)
        nm, par, hd, rm, ix = arrays(make_arm(sp, Q=Q1)[2])
        R = V.load(glb(both), nm, par, hd, rm)
        self.assertEqual((R["ver"], {nm[b] for b, *_ in R["cand"]}), (1, {"HairRoot", "Hair1", "Hair2", "Hair3"}))

    # ------------------------------------------------------------
    def test_q505_5_whitelist_to_mask_classes(self):
        def model(ns, shared=False):
            sp = body()
            sprs = []
            for i in range(ns):
                sp += chain([f"Strand{i}_1", f"Strand{i}_2", f"Strand{i}_3"], "Head", (0.02 * i - 0.2, 0.05, -0.1), (0, -0.05, 0))
                sprs.append((f"S{i}", [f"Strand{i}_1", f"Strand{i}_2", f"Strand{i}_3"], [i]))
            cols = [("Head", {"sphere": {"offset": [0, 0.01 * i, 0], "radius": 0.05}}) for i in range(ns)]
            groups = [[i] for i in range(ns)]
            if shared:   # collider 0 also listed in group 1 and a duplicate group 2 used by spring 0; a dead collider
                cols.append(("Chest", {"sphere": {"offset": [0, 0, 0], "radius": 0.1}}))
                groups[1] = [1, 0]
                groups.append([0])           # group ns: duplicate listing of collider 0
                groups.append([ns])          # group ns + 1: the dead collider, referenced by no spring
                sprs[0] = (sprs[0][0], sprs[0][1], [0, ns, 77])
            return sp, vrm1(sp, sprs, cols, groups)

        sp, js = model(3, shared=True)
        nm, par, hd, rm, ix = arrays(make_arm(sp)[2])
        R = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual(len(R["prims"]), 3)                       # shared collider once, dead collider dropped
        self.assertEqual(R["K"], 3)                                # {0,1}, {1}, {2}
        self.assertEqual([p[3] for p in R["prims"]], [0, 1, 2])
        cd = {nm[b]: (g, m) for b, g, m in R["cand"]}
        self.assertEqual(cd["Strand0_1"], (15, 0b110))
        self.assertEqual(cd["Strand1_2"], (15, 0b100))
        self.assertEqual(cd["Strand2_3"], (15, 0b011))
        self.assertTrue(any("77" in w for w in R["warn"]))
        # exactly 16 classes: full mask width, chain group 0, no downgrade
        sp, js = model(16)
        nm, par, hd, rm, ix = arrays(make_arm(sp)[2])
        R = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual(R["K"], 16)
        self.assertEqual(sorted(p[3] for p in R["prims"]), list(range(16)))
        self.assertTrue(all(g == 0 and m == 0xFFFF & ~(1 << int(nm[b][6:].split("_")[0])) for b, g, m in R["cand"]))
        self.assertFalse(any("降级" in w for w in R["warn"]))
        ctx, sc, arm = make_arm(sp)
        l, (c, nms, mc, cs, nc) = build(sc, arm, write(js, "t5_16.vrm"))
        try:
            self.assertEqual(len(cs), 16)
            for k in range(16):
                si = B.ns(B.SelInfo)
                l.get_selection_info(c, k, B.by(si))
                self.assertEqual((si.ec, si.kept, si.dm), (16, 1, 15))   # each strand keeps exactly its own collider
        finally:
            l.destroy(c)
        # 17 classes: deterministic downgrade to UNSPECIFIED / 0 with a warning
        sp, js = model(17)
        nm, par, hd, rm, ix = arrays(make_arm(sp)[2])
        R = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual(R["K"], 17)
        self.assertTrue(all(p[3] == -1 and p[4] == 0 for p in R["prims"]))
        self.assertTrue(all(g == -1 and m == 0 for _, g, m in R["cand"]))
        self.assertTrue(any("17" in w and "降级" in w for w in R["warn"]))
        R2 = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual(R["prims"], R2["prims"])
        # no colliders at all
        sp, js = model(2)
        js["extensions"]["VRMC_springBone"]["colliders"] = []
        nm, par, hd, rm, ix = arrays(make_arm(sp)[2])
        R = V.load(glb(js), nm, par, hd, rm)
        self.assertEqual((R["K"], R["prims"]), (0, []))
        self.assertTrue(all(g == -1 and m == 0 for _, g, m in R["cand"]))

    # ------------------------------------------------------------
    def _e_scene(self):
        sp = hair_spec()
        cols = [("L_UpperArm", {"capsule": {"offset": [0, 0, 0], "tail": [0.2, 0, 0], "radius": 0.05}}),
                ("Head", {"sphere": {"offset": [0, 0.08, 0], "radius": 0.11}})]
        js = vrm1(sp, [("HairA", ["Hair_A1", "Hair_A2", "Hair_A3", "Hair_A_end"], [0, 1]),
                       ("Skirt", ["Skirt_F1", "Skirt_F2", "Skirt_F3", "Skirt_F_end"], [1])], cols, [[0], [1]])
        ctx, sc, arm = make_arm(sp)
        hips = arm.data.bones["Hips"].head_local
        ua, la = arm.data.bones["L_UpperArm"].head_local, arm.data.bones["L_LowerArm"].head_local
        vg = ["Hips", "L_UpperArm"]
        pts = MF._cyl(hips[0], hips[1], hips[2] - 0.05, hips[2] + 0.1, 0.12) + \
            [tuple(ua + (la - ua) * k / 9 + 0.04 * np.array([0, math.cos(a), math.sin(a)])) for k in range(10) for a in np.linspace(0, 6.2, 12)]
        grp = [[(0, 1.0)]] * 120 + [[(1, 1.0)]] * 120
        mesh = MF._mesh_obj("Body", arm, pts, grp, vg)
        H.BPF.data.objects.append(mesh)
        sc.objects.append(mesh)
        sc.miyura.vrm_path = write(js, "t6.vrm")
        return ctx, sc, arm

    def test_q505_6_collider_sources_e3_e1_e2_zero(self):
        ctx, sc, arm = self._e_scene()
        p = sc.miyura
        # Default: VRM colliders first, mesh fit only fills the uncovered body bones
        l = B.load_lib(p.dll_path)
        cl = spy(l, ["set_collider_prims", "fit_mesh_colliders", "select_colliders"])
        c, nms, mc, cs, nc = S.build_pipeline(l, arm, p)
        try:
            vp = cl["set_collider_prims"][-1]
            self.assertEqual([(x[0], nms[x[1]], x[3], x[5]) for x in vp], [(2, "L_UpperArm", 0, 2), (1, "Head", 1, 2)])
            self.assertEqual(len(cl["fit_mesh_colliders"]), 1)
            info = B.ns(B.MeshFitInfo)
            l.get_mesh_fit_info(c, B.by(info))
            self.assertGreaterEqual(info.se, 1)            # L_UpperArm: SKIPPED_EXISTING
            self.assertGreaterEqual(info.fit, 1)           # Hips: fitted
            self.assertEqual(nc, 2 + info.fit)
            src = ct.c_uint32()
            got = []
            for i in range(nc):
                l.get_collider_source(c, i, B.by(src))
                got.append(src.value)
            self.assertEqual(got.count(2), 2)
            self.assertEqual(got.count(3), info.fit)
            self.assertEqual(cl["select_colliders"][-1][1] & 8, 0)
            ch = chains(l, c, nms)
            pm = {k: v["preset"] for k, v in ch.items()}   # §5.2: preset map must not depend on collider source
            self.assertIn(pm["Hair_A1"], ("short_hair", "long_hair"))
            sel = {}
            for r in ("Hair_A1", "Skirt_F1"):
                si = B.ns(B.SelInfo)
                l.get_selection_info(c, ch[r]["k"], B.by(si))
                sel[r] = si.dm
            self.assertEqual(sel, {"Hair_A1": 0, "Skirt_F1": 1})   # the arm capsule is not on the skirt's whitelist
        finally:
            l.destroy(c)
        # mesh fit off -> VRM colliders only
        p.mesh_fit = False
        l, (c, nms, mc, cs, nc) = build(sc, arm)
        try:
            self.assertEqual((nc, S.MF), (2, 0))
            self.assertEqual({k: v["preset"] for k, v in chains(l, c, nms).items()}, pm)
        finally:
            l.destroy(c)
        # VRM colliders skipped, mesh fit on
        p.mesh_fit, p.vrm_skip_colliders = True, True
        cl = spy(l, ["set_collider_prims"])
        c, nms, mc, cs, nc = S.build_pipeline(l, arm, p)
        try:
            self.assertEqual(cl["set_collider_prims"][-1], [])
            self.assertGreaterEqual(S.MF, 2)
            self.assertEqual(nc, S.MF)
            self.assertEqual({k: v["preset"] for k, v in chains(l, c, nms).items()}, pm)
        finally:
            l.destroy(c)
        # clear_col: zero colliders, the PMX switch stays untouched
        p.vrm_skip_colliders = False
        op = UI.MIYURA_OT_act()
        op.act = "analyze"
        self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
        self.assertEqual(p.s_col, 2 + S.MF)
        lay = H._draw_all(ctx)
        props = [x[0] for x in lay.props]
        self.assertIn("vrm_skip_colliders", props)
        self.assertNotIn("pmx_skip_static", props)
        self.assertTrue(any("VRM 弹簧骨" in t for t in lay.labels))
        self.assertTrue(any("VRM 碰撞体" in t for t in lay.labels))
        op.act = "clear_col"
        self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
        self.assertTrue(p.vrm_skip_colliders)
        self.assertFalse(p.mesh_fit)
        self.assertFalse(p.pmx_skip_static)
        self.assertEqual(p.s_col, 0)
        # preview preset switch keeps the one-way selection (no BIDIRECTIONAL bit)
        p.vrm_skip_colliders, p.mesh_fit = False, True
        PV.start_preview(ctx, p)
        try:
            l = PV._S["l"]
            cl = spy(l, ["select_colliders"])
            PV.apply_preset_switch(["Hair_A1"], "accessory", p)
            self.assertEqual(len(cl["select_colliders"]), 1)
            self.assertEqual(cl["select_colliders"][0][1] & 8, 0)
        finally:
            PV.stop_preview()

    # ------------------------------------------------------------
    def test_q505_7_g1_preset_levels_and_overrides(self):
        sp = body()
        sp += chain(["Hair_Front1", "Hair_Front2", "Hair_Front3", "Hair_Front_end"], "Head", (0, 0.1, 0.1), (0, -0.03, 0.005))
        sp += chain(["Hair_Side1", "Hair_Side2", "Hair_Side3", "Hair_Side4", "Hair_Side_end"], "Head", (0.08, 0.05, 0), (0, -0.08, 0))
        sp += chain(["Bone_001", "Bone_002", "Bone_003", "Bone_004"], "Hips", (0, -0.02, 0.12), (0, -0.1, 0.02))
        sp += chain(["Bone_010", "Bone_011", "Bone_012"], "Chest", (0.05, 0.02, 0.08), (0, 0, 0.04))
        sp += chain(["Bone_020", "Bone_021", "Bone_022", "Bone_023", "Bone_024", "Bone_025"], "Head", (-0.06, 0.04, -0.08), (0, -0.08, 0))
        sp += chain(["Bone_030", "Bone_031", "Bone_032", "Bone_033"], "Head", (0.03, 0.12, 0.08), (0, -0.03, 0.005))
        sp += chain(["Bone_040", "Bone_041", "Bone_042", "Bone_043", "Bone_044", "Bone_045"], "Head", (0.0, 0.04, -0.1), (0, -0.08, -0.005))
        sp += chain(["Bone_050", "Bone_051", "Bone_052", "Bone_053", "Bone_054"], "Chest", (0.0, 0.15, -0.1), (0, -0.07, -0.02))
        sp += chain(["Extra1", "Extra2", "Extra3"], "Head", (-0.1, 0.0, 0.0), (0, -0.06, 0))
        spr = [("", ["Hair_Front1", "Hair_Front2", "Hair_Front3", "Hair_Front_end"]),
               ("Ponytail", ["Hair_Side1", "Hair_Side2", "Hair_Side3", "Hair_Side4", "Hair_Side_end"]),
               ("Skirt_Front", ["Bone_001", "Bone_002", "Bone_003", "Bone_004"]),
               ("Bust_L", ["Bone_010", "Bone_011", "Bone_012"]),
               ("hair", ["Bone_020", "Bone_021", "Bone_022", "Bone_023", "Bone_024", "Bone_025"]),
               ("hair", ["Bone_030", "Bone_031", "Bone_032", "Bone_033"]),
               ("", ["Bone_040", "Bone_041", "Bone_042", "Bone_043", "Bone_044", "Bone_045"]),
               ("", ["Bone_050", "Bone_051", "Bone_052", "Bone_053", "Bone_054"])]
        path = write(vrm1(sp, [(n, j, []) for n, j in spr]), "t7.vrm")
        anim = BODY | {"Extra1", "Extra2", "Extra3"}
        ctx, sc, arm = make_arm(sp, anim=anim)
        l, (c, nms, mc, cs, nc) = build(sc, arm, path)
        try:
            ch = chains(l, c, nms)
            self.assertEqual(len(ch), 8)
            g = {k: (v["rule"], v["preset"]) for k, v in ch.items()}
            self.assertEqual(g["Hair_Front1"][0], "hair")                          # 1: root hit, generic hair kept
            self.assertIn(g["Hair_Front1"][1], ("short_hair", "long_hair", "ponytail"))
            self.assertEqual(g["Hair_Side1"], ("ponytail", "ponytail"))            # 1: generic root upgraded by spring name
            self.assertEqual(g["Bone_001"], ("skirt", "skirt"))                    # 2: spring name
            self.assertEqual(g["Bone_010"], ("breast", "breast"))
            self.assertEqual(g["Bone_020"], ("hair", "long_hair"))                 # 2: hair by length vs 0.10 * H
            self.assertEqual(g["Bone_030"], ("hair", "short_hair"))
            self.assertIn(g["Bone_040"][1], ("short_hair", "long_hair"))           # 3: nameless under head -> hair
            self.assertNotEqual(g["Bone_050"][1], "breast")                        # 3: nameless under chest stays off breast
            self.assertNotIn("Extra1", ch)
        finally:
            l.destroy(c)
        # 4: user overrides win over the VRM preset decisions
        S.OV["pre"]["Bone_001"] = "accessory"
        S.OV["grp"]["Bone_010"] = "skirt"
        S.OV["rem"].add("Hair_Front1")
        S.OV["add"].add("Extra1")
        S.OV["nocol"].add("Bone_020")
        l, (c, nms, mc, cs, nc) = build(sc, arm)
        try:
            ch = chains(l, c, nms)
            self.assertNotIn("Hair_Front1", ch)
            self.assertIn("Extra1", ch)
            self.assertEqual(ch["Bone_001"]["preset"], "accessory")
            self.assertEqual(ch["Bone_010"]["rule"], "skirt")
            self.assertTrue(ch["Bone_020"]["flags"] & 8)
            self.assertEqual(ch["Hair_Side1"]["rule"], "ponytail")
        finally:
            l.destroy(c)

    # ------------------------------------------------------------
    def _asset_roundtrip(self, sp, js, name, Q=Q1, drop=()):
        ctx, sc, arm = make_arm(sp, Q=Q, drop=drop)
        l, (c, nms, mc, cs, nc) = build(sc, arm, write(js, name))
        try:
            ch = chains(l, c, nms)
            ex = getattr(l, "miyura_rig_export_asset")
            ex.restype, ex.argtypes = ct.c_int, [ct.c_void_p, ct.c_void_p, ct.c_char_p, ct.c_size_t, ct.c_void_p, ct.c_void_p]
            n = ct.c_size_t()
            self.assertIn(ex(c, None, None, 0, ct.byref(n), None), (0, 8))
            buf = ct.create_string_buffer(n.value + 1)
            self.assertEqual(ex(c, None, buf, n.value + 1, ct.byref(n), None), 0)
            txt = buf.raw[:n.value]
            ref = bake(l, c, arm)
        finally:
            l.destroy(c)
        # new context: skeleton only, no .vrm read (the loader would raise if called), then load the asset
        real = V.load
        V.load = lambda *a: (_ for _ in ()).throw(AssertionError("vrm read in asset mode"))
        try:
            c2 = B._T["p"]()
            l.create(B.by(c2))
            try:
                hc = (B._T["u"] * 34)(136)
                l.get_host_preset(0, hc)
                l.set_host_convention(c2, hc)
                aw = np.eye(4, dtype=np.float32).ravel()
                l.set_armature_world(c2, aw.ctypes.data, 0)
                bs = arm.data.bones
                nb = len(bs)
                rm, hd, tl = (np.empty(nb * k, np.float32) for k in (16, 3, 3))
                for k, v in (("matrix", rm), ("head", hd), ("tail", tl)):
                    bs.foreach_get(k + "_local", v)
                ix = {b.name: i for i, b in enumerate(bs)}
                be = (B.BoneEntry * nb)(*((b.name.encode(), len(b.name.encode()), ix[b.parent.name] if b.parent else -1,
                                           int(b.name in BODY) | 4) for b in bs))
                l.load_skeleton(c2, B.by(B.SkelDesc(40, nb, B.ct.addressof(be), *(q.ctypes.data for q in (rm, hd, tl)))))
                ld = getattr(l, "miyura_rig_load_asset")
                ld.restype, ld.argtypes = ct.c_int, [ct.c_void_p, ct.c_char_p, ct.c_size_t, ct.c_void_p, ct.c_void_p]
                err = B.ns(B.RigErr)
                st = ld(c2, txt, len(txt), None, B.by(err))
                self.assertEqual(st, 0, err.msg)
                got = bake(l, c2, arm)
            finally:
                l.destroy(c2)
        finally:
            V.load = real
        self.assertEqual(ref.tobytes(), got.tobytes())
        return ch, json.loads(txt)

    def test_q505_8_asset_independence_and_non_vrm_bitwise(self):
        sp = hair_spec()
        A = ["Hair_A1", "Hair_A2", "Hair_A3", "Hair_A_end"]
        Bn = ["Hair_B1", "Hair_B2", "Hair_B3", "Hair_B4", "Hair_B5", "Hair_B_end"]
        cols = [("Head", {"sphere": {"offset": [0, 0.08, 0], "radius": 0.11}})]
        js1 = vrm1(sp, [("A", A, [0]), ("B", Bn, [0])], cols, [[0]])
        ch, doc = self._asset_roundtrip(sp, js1, "t8_1.vrm")
        self.assertFalse(ch["Hair_A1"]["tail"])
        ed = doc["editor"]["miyura_rig"]["chains"]
        self.assertTrue(all(e["tail"] is False for e in ed), ed)
        sp0 = body(-1) + chain(["HairRoot", "Hair1", "Hair2", "Hair3"], "Head", (0, 0.1, 0.06), (0, -0.07, 0.01))
        js0 = vrm0(sp0, [("Hair", ["HairRoot"], [0])], [("Head", [((0, 0.05, -0.03), 0.08)])])
        ch, doc = self._asset_roundtrip(sp0, js0, "t8_0.vrm", Q=Q2)
        self.assertTrue(ch["HairRoot"]["tail"])
        self.assertTrue(all(e["tail"] is True for e in doc["editor"]["miyura_rig"]["chains"]))
        # no path / VRM switched off: the legacy FBX path, the loader is never touched
        path = write(js1, "t8_off.vrm")
        real = V.load
        V.load = lambda *a: (_ for _ in ()).throw(AssertionError("vrm read with VRM off"))
        try:
            outs = []
            for vp, on in (("", True), (path, False), ("   ", True)):
                ctx, sc, arm = make_arm(sp)
                sc.miyura.vrm_path, sc.miyura.use_vrm = vp, on
                l = B.load_lib(sc.miyura.dll_path)
                cl = spy(l, ["set_candidates", "suggest_candidates"])
                c, nms, mc, cs, nc = S.build_pipeline(l, arm, sc.miyura)
                try:
                    self.assertEqual(S.DETECT, 0)
                    self.assertEqual(len(cl["suggest_candidates"]), 1)
                    self.assertTrue(all(x[1:] == (NONE, 0, 0) for x in cl["set_candidates"][0]))
                    outs.append((len(cs), nc, bake(l, c, arm).tobytes()))
                finally:
                    l.destroy(c)
            self.assertEqual(outs[0], outs[1])
            self.assertEqual(outs[0], outs[2])
            # PMX scene with a VRM path set: PMX detection wins, VRM ignored
            import test_blender_pmx as P
            t = P.TestPMXMode()
            res = []
            for vp in ("", path):
                ctx, sc, arm, *_ = t._scene()
                sc.miyura.vrm_path = vp
                l = B.load_lib(sc.miyura.dll_path)
                sc.frame_set(1)
                c, nms, mc, cs, nc = S.build_pipeline(l, arm, sc.miyura)
                try:
                    self.assertEqual(S.DETECT, 1)
                    res.append((len(cs), nc, [nms[x.root] for x in cs]))
                finally:
                    l.destroy(c)
            self.assertEqual(res[0], res[1])
        finally:
            V.load = real

    def test_static_budget(self):
        pkg = H.PKG_DIR
        total = sum(os.path.getsize(os.path.join(pkg, f)) for f in os.listdir(pkg) if f.endswith(".py") and f != "ui.py")
        self.assertLess(total, 57344, total)
        with open(os.path.join(pkg, "vrm.py"), "rb") as f:
            raw = f.read()
        self.assertLess(len(raw.splitlines()), 300)
        self.assertNotIn(b"\r\n", raw)
        self.assertNotIn(b"import bpy", raw)


if __name__ == "__main__":
    unittest.main(verbosity=2)
