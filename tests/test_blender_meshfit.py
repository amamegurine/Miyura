#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Mesh-fit mode of the Blender host, with the mocked bpy of test_blender_host.py.

A model without rigid bodies (FBX etc.): the skinned meshes under the armature are read as whole blocks
(foreach_get for the rest positions, one flat CSR weight array) and handed to the rig, which fits body colliders.
Checks the block read path, that the mode is on without rigid bodies and off with PMX rigid bodies (static-only
or dynamic), off when the (optional) mesh_fit property is False, and the python glue size budget.
"""
import ctypes as ct
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_blender_host as H  # noqa: E402  (installs the bpy mock, handles the DLL argument)
import test_blender_pmx as P  # noqa: E402

NONE = 0xFFFFFFFF


class _Vert:
    def __init__(self, groups):
        self.groups = [types.SimpleNamespace(group=g, weight=w) for g, w in groups]


class _Verts(list):
    def __init__(self, co, groups):
        super().__init__(_Vert(g) for g in groups)
        self.co = np.asarray(co, np.float32).reshape(-1, 3)
        self.foreach_calls = []

    def foreach_get(self, attr, buf):
        assert attr == "co", attr
        self.foreach_calls.append(attr)
        buf[:] = self.co.ravel()


def _cyl(cx, cy, z0, z1, r, rings=10, per=12):
    pts = []
    for k in range(rings):
        z = z0 + (z1 - z0) * k / (rings - 1)
        for j in range(per):
            a = 2 * np.pi * j / per
            pts.append((cx + r * np.cos(a), cy + r * np.sin(a), z))
    return pts


def _sphere(c, r, n=300):
    ga = np.pi * (3 - np.sqrt(5))
    out = []
    for i in range(n):
        y = 1 - 2 * (i + 0.5) / n
        rr = np.sqrt(1 - y * y)
        out.append((c[0] + r * rr * np.cos(ga * i), c[1] + r * rr * np.sin(ga * i), c[2] + r * y))
    return out


def _mesh_obj(name, arm, pts, groups, vgroups, loc=(0.0, 0.0, 0.0)):
    o = H._MockObject(name, "MESH")
    mod = H._MockModifier("Armature", "ARMATURE")
    mod.object = arm
    o.modifiers = [mod]
    o.data = types.SimpleNamespace(vertices=_Verts(pts, groups))
    o.vertex_groups = [types.SimpleNamespace(name=n) for n in vgroups]
    o.matrix_world[:3, 3] = loc
    return o


class TestMeshFitMode(unittest.TestCase):
    def _spy(self, lib, names):
        calls = {n: [] for n in names}
        for n in names:
            orig = getattr(lib, n)

            def wrap(*a, _o=orig, _n=n):
                calls[_n].append(a)
                if _n == "set_skin":  # copy the arrays now: they die with the Python frame
                    x = a[1]._obj
                    nv = x.n
                    nw = ct.c_uint32.from_address(x.wo + 4 * nv).value
                    calls[_n][-1] = (nv, np.ctypeslib.as_array((ct.c_float * (3 * nv)).from_address(x.pos)).copy(),
                                     np.ctypeslib.as_array((ct.c_uint32 * (nv + 1)).from_address(x.wo)).copy(),
                                     np.ctypeslib.as_array((ct.c_uint32 * nw).from_address(x.wb)).copy(),
                                     np.ctypeslib.as_array((ct.c_float * nw).from_address(x.w)).copy(),
                                     np.ctypeslib.as_array((ct.c_uint32 * nv).from_address(x.mi)).copy(), x.struct_size)
                return _o(*a)

            setattr(lib, n, wrap)
        return calls

    def _scene(self, keep_rigid=False):
        ctx, sc, arm, _, _, _, _ = H._build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
        objs = H.BPF.data.objects
        if not keep_rigid:  # the host test scene carries two static PMX rigid bodies on the head: drop them
            for o in [o for o in objs if getattr(o, "mmd_rigid", None)]:
                objs.remove(o)
                sc.objects.remove(o)
        names = [b.name for b in arm.data.bones]
        vg = ["head", "root", "hair_0_0_L", "Unrelated"]  # vertex-group index -> name
        head = _sphere((0.0, 0.0, 1.0), 0.12)
        torso = _cyl(0.0, 0.0, 0.05, 0.45, 0.10)
        # head mesh in its own object (translated by 0.5 in z so object matrices matter), torso + hair strand in another
        m1 = _mesh_obj("HeadMesh", arm, [(x, y, z - 0.5) for x, y, z in head], [[(0, 1.0)]] * len(head), vg, loc=(0.0, 0.0, 0.5))
        strand = _cyl(0.25, 0.0, 1.0, 1.4, 0.01, 4, 8)
        grp = [[(1, 0.7), (0, 0.3)]] * len(torso) + [[(2, 1.0)]] * len(strand) + [[(3, 1.0)]] * 3
        m2 = _mesh_obj("BodyMesh", arm, torso + strand + [(9.0, 9.0, 9.0)] * 3, grp, vg)
        stray = _mesh_obj("Unbound", arm, [(0, 0, 0)] * 5, [[(0, 1.0)]] * 5, vg)
        stray.modifiers = []  # not skinned to the armature: ignored
        for o in (m1, m2, stray):
            objs.append(o)
            sc.objects.append(o)
        return ctx, sc, arm, names, m1, m2, head, torso, strand

    def test_block_read_and_fit_enabled_without_rigid_bodies(self):
        H.miyura_blender.register()
        try:
            ctx, sc, arm, names, m1, m2, head, torso, strand = self._scene()
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin", "fit_mesh_colliders", "set_physics_rig", "set_collider_prims"])
            sc.frame_set(1)
            c, nms, mc, chains, ncol = H.sampling.build_pipeline(lib, arm, sc.miyura)
            try:
                # the skin goes in once, before chain discovery; the fit then reuses it (NULL input, rig default options)
                self.assertEqual(len(calls["set_skin"]), 1)
                self.assertEqual(len(calls["fit_mesh_colliders"]), 1)
                self.assertEqual(calls["fit_mesh_colliders"][0][1:], (None, None))
                self.assertEqual(calls["set_physics_rig"], [])
                nv, pos, off, wb, w, mi, ssz = calls["set_skin"][0]
                n1, n2 = len(head), len(torso) + len(strand) + 3
                self.assertEqual(nv, n1 + n2)
                # struct_size 56 with a per-vertex mesh number, consecutive per mesh object
                self.assertEqual(ssz, 56)
                self.assertEqual(mi.tolist(), [0] * n1 + [1] * n2)
                # one foreach_get per mesh, positions in armature space (object matrix applied), float32
                self.assertEqual(m1.data.vertices.foreach_calls, ["co"])
                self.assertEqual(m2.data.vertices.foreach_calls, ["co"])
                self.assertEqual(pos.dtype, np.float32)
                np.testing.assert_allclose(pos[:3 * n1].reshape(-1, 3), np.asarray(head), atol=1e-6)
                np.testing.assert_allclose(pos[3 * n1:3 * (n1 + len(torso))].reshape(-1, 3), np.asarray(torso), atol=1e-6)
                # CSR weights: offsets monotone, bones mapped by name (unrelated group -> NONE), flat weights
                self.assertEqual(off[0], 0)
                self.assertTrue((np.diff(off.astype(np.int64)) >= 0).all())
                self.assertEqual(int(off[-1]), len(wb))
                self.assertEqual(len(wb), n1 + 2 * len(torso) + len(strand) + 3)
                hi, ri, hr = names.index("head"), names.index("root"), names.index("hair_0_0_L")
                self.assertEqual(set(wb[:n1].tolist()), {hi})
                tw = wb[int(off[n1]):int(off[n1 + 1])].tolist()
                self.assertEqual(tw, [ri, hi])
                self.assertAlmostEqual(float(w[int(off[n1])]), 0.7, places=6)
                self.assertEqual(set(wb[int(off[n1 + len(torso)]):int(off[n1 + len(torso) + len(strand)])].tolist()), {hr})
                self.assertEqual(set(wb[int(off[n1 + len(torso) + len(strand)]):].tolist()), {NONE})
                # the rig fitted body colliders (head sphere, torso on root); hair strand weights were excluded
                self.assertGreaterEqual(H.sampling.MF, 2)
                self.assertEqual(ncol, H.sampling.MF)
                info = H.bridge.ns(H.bridge.MeshFitInfo)
                lib.get_mesh_fit_info(c, H.bridge.by(info))
                self.assertEqual((info.ok, info.vc, info.fit), (1, nv, H.sampling.MF))
                src = ct.c_uint32(0)
                for i in range(ncol):
                    lib.get_collider_source(c, i, H.bridge.by(src))
                    self.assertEqual(src.value, 3)  # MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT
                self.assertEqual(len(calls["set_collider_prims"]), 1)  # the regular (empty) collider list went in first
            finally:
                lib.destroy(c)
        finally:
            H.miyura_blender.unregister()

    def test_not_enabled_with_pmx_rigid_bodies_or_when_switched_off(self):
        H.miyura_blender.register()
        try:
            # static-only PMX rigid bodies (legacy path) -> off
            ctx, sc, arm, *_ = self._scene(keep_rigid=True)
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin", "fit_mesh_colliders"])
            sc.frame_set(1)
            c, *_r = H.sampling.build_pipeline(lib, arm, sc.miyura)
            lib.destroy(c)
            self.assertEqual(calls["fit_mesh_colliders"] + calls["set_skin"], [])
            self.assertEqual(H.sampling.MF, 0)

            # dynamic PMX rigid bodies (PMX mode) -> off
            pmx = P.TestPMXMode()
            ctx, sc, arm, *_ = pmx._scene()
            for o in [self._skinned(arm)]:
                H.BPF.data.objects.append(o)
                sc.objects.append(o)
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin", "fit_mesh_colliders", "set_physics_rig"])
            sc.frame_set(1)
            c, *_r = H.sampling.build_pipeline(lib, arm, sc.miyura)
            lib.destroy(c)
            self.assertEqual(len(calls["set_physics_rig"]), 1)
            self.assertEqual(calls["fit_mesh_colliders"] + calls["set_skin"], [])
            self.assertEqual(H.sampling.MF, 0)

            # no rigid bodies, but the optional switch is off -> off
            ctx, sc, arm, *_ = self._scene()
            sc.miyura.mesh_fit = False
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin", "fit_mesh_colliders"])
            sc.frame_set(1)
            c, nms, mc, chains, ncol = H.sampling.build_pipeline(lib, arm, sc.miyura)
            lib.destroy(c)
            self.assertEqual(calls["fit_mesh_colliders"] + calls["set_skin"], [])
            self.assertEqual((H.sampling.MF, ncol), (0, 0))

            # no skinned meshes at all -> nothing to hand over
            ctx, sc, arm, *_ = H._build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
            for o in [o for o in H.BPF.data.objects if getattr(o, "mmd_rigid", None)]:
                H.BPF.data.objects.remove(o)
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin", "fit_mesh_colliders"])
            sc.frame_set(1)
            c, *_r = H.sampling.build_pipeline(lib, arm, sc.miyura)
            lib.destroy(c)
            self.assertEqual(calls["fit_mesh_colliders"] + calls["set_skin"], [])
        finally:
            H.miyura_blender.unregister()

    def test_rigid_bone_parented_meshes_are_handed_over(self):
        """Meshes parented to a bone of this armature (no Armature modifier) go in as weight-1.0 blocks on that bone."""
        H.miyura_blender.register()
        try:
            ctx, sc, arm, names, m1, m2, head, torso, strand = self._scene()
            hi = names.index("head")

            def rigid(name, bone="head", ptype="BONE", parent=arm, hide=False, disp="TEXTURED", mods=(), loc=(0.0, 0.0, 0.3)):
                o = H._MockObject(name, "MESH")
                o.parent, o.parent_type, o.parent_bone = parent, ptype, bone
                o.hide_viewport, o.display_type = hide, disp
                o.modifiers = list(mods)
                pts = _sphere((0.0, 0.0, 0.7), 0.05, 40)  # local coordinates; the object matrix lifts it by `loc`
                o.data = types.SimpleNamespace(vertices=_Verts(pts, [[] for _ in pts]))
                o.vertex_groups = []
                o.matrix_world[:3, 3] = loc
                return o, pts

            good, gp = rigid("RigidFace")
            other = H._MockObject("OtherArm", "ARMATURE")
            foreign = H._MockModifier("Armature", "ARMATURE")
            foreign.object = other
            good2, gp2 = rigid("RigidFace2", mods=[foreign])  # armature modifier bound to another armature: still rigid
            skipped = [rigid("Hidden", hide=True)[0], rigid("Wire", disp="WIRE")[0], rigid("Bounds", disp="BOUNDS")[0],
                       rigid("NoBone", bone="nope")[0], rigid("ObjParent", ptype="OBJECT")[0], rigid("Other", parent=other)[0]]
            own = H._MockModifier("Armature", "ARMATURE")
            own.object = arm
            skinned_too, _ = rigid("SkinnedAndParented", mods=[own])  # bound to this armature: read as a skinned mesh, not rigid
            skinned_too.vertex_groups = [types.SimpleNamespace(name="head")]
            skinned_too.data.vertices = _Verts(gp, [[(0, 1.0)]] * len(gp))
            for o in [good, good2, *skipped, skinned_too]:
                H.BPF.data.objects.append(o)
                sc.objects.append(o)
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_skin"])
            sc.frame_set(1)
            c, *_r = H.sampling.build_pipeline(lib, arm, sc.miyura)
            lib.destroy(c)
            nv, pos, off, wb, w, mi, ssz = calls["set_skin"][0]
            n1, n2, ng = len(head), len(torso) + len(strand) + 3, len(gp)
            self.assertEqual(nv, n1 + n2 + 3 * ng)  # skinned: HeadMesh, BodyMesh, SkinnedAndParented; rigid: two
            self.assertEqual(sorted(set(mi.tolist())), [0, 1, 2, 3, 4])
            self.assertEqual(ssz, 56)
            objs = [o for o in H.BPF.data.objects if o.type == "MESH"]
            order = [o.name for o in objs if o in (m1, m2, good, good2, skinned_too)]
            counts = {"HeadMesh": n1, "BodyMesh": n2, "RigidFace": ng, "RigidFace2": ng, "SkinnedAndParented": ng}
            self.assertEqual(mi.tolist(), [k for k, nm in enumerate(order) for _ in range(counts[nm])])
            base = sum(counts[nm] for nm in order[:order.index("RigidFace")])
            sl = slice(base, base + ng)
            exp = np.asarray(gp, np.float32) + np.asarray([0, 0, 0.3], np.float32)  # object world -> armature local (identity armature)
            np.testing.assert_allclose(pos.reshape(-1, 3)[sl], exp, atol=1e-6)
            for k in range(base, base + ng):  # exactly one weight 1.0 on the parent bone
                self.assertEqual((int(off[k + 1] - off[k]), int(wb[off[k]]), float(w[off[k]])), (1, hi, 1.0))
        finally:
            H.miyura_blender.unregister()

    @staticmethod
    def _skinned(arm):
        pts = _sphere((0.0, 0.0, 1.0), 0.12)
        return _mesh_obj("PMXHeadMesh", arm, pts, [[(0, 1.0)]] * len(pts), ["head"])

    def test_r12_mesh_fit_margin_mm_passthrough_scale_invariant_and_clamp(self):
        """mesh_fit_margin_mm: 0.0 -> (None, None); 8.0 -> 0.008 m (no divide by armature_scale); 50.0 -> 0.030 m clamp; UI panel toggle."""
        H.miyura_blender.register()
        try:
            self.assertEqual(ct.sizeof(H.bridge.MeshFitOpts), 48)
            ctx, sc, arm, names, m1, m2, head, torso, strand = self._scene()
            lib = H.bridge.load_lib(sc.miyura.dll_path)

            # UI property definition and conditional visibility in MIYURA_PT_col
            pdef = sc.miyura._prop_defs["mesh_fit_margin_mm"]
            self.assertEqual(pdef.kw.get("default"), 0.0)
            self.assertEqual((pdef.kw.get("min"), pdef.kw.get("max")), (0.0, 30.0))
            self.assertEqual((pdef.kw.get("soft_min"), pdef.kw.get("soft_max")), (0.0, 20.0))
            self.assertEqual((pdef.kw.get("step"), pdef.kw.get("precision")), (50, 1))
            lay_on = H._MockUILayout()
            H.miyura_blender.ui.MIYURA_PT_col(lay_on).draw(ctx)
            prop_names_on = [n for n, _ in lay_on.props]
            self.assertIn("mesh_fit_margin_mm", prop_names_on)
            self.assertEqual(prop_names_on.index("mesh_fit_margin_mm"), prop_names_on.index("mesh_fit") + 1)
            sc.miyura.mesh_fit = False
            lay_off = H._MockUILayout()
            H.miyura_blender.ui.MIYURA_PT_col(lay_off).draw(ctx)
            self.assertNotIn("mesh_fit_margin_mm", [n for n, _ in lay_off.props])
            sc.miyura.mesh_fit = True

            # Spy fit_mesh_colliders to capture options struct values before stack frame exits
            captured = []
            orig_fit = lib.fit_mesh_colliders

            def spy_fit(c, pin, popts):
                if popts is None:
                    captured.append((pin, None))
                else:
                    mo = popts._obj
                    captured.append((pin, (mo.struct_size, float(mo.rq), float(mo.rm))))
                return orig_fit(c, pin, popts)

            lib.fit_mesh_colliders = spy_fit
            try:
                sc.frame_set(1)
                # 1) default 0.0 mm -> (None, None) fast path
                sc.miyura.mesh_fit_margin_mm = 0.0
                c0, *_ = H.sampling.build_pipeline(lib, arm, sc.miyura)
                lib.destroy(c0)
                self.assertEqual(captured[-1], (None, None))

                # 2) negative value clamped to 0.0 -> (None, None)
                sc.miyura.mesh_fit_margin_mm = -5.0
                cn, *_ = H.sampling.build_pipeline(lib, arm, sc.miyura)
                lib.destroy(cn)
                self.assertEqual(captured[-1], (None, None))

                # 3) 8.0 mm -> MeshFitOpts(rq=0.75, rm=0.008)
                sc.miyura.mesh_fit_margin_mm = 8.0
                c8, *_ = H.sampling.build_pipeline(lib, arm, sc.miyura)
                lib.destroy(c8)
                self.assertIsNone(captured[-1][0])
                ssz, rq, rm = captured[-1][1]
                self.assertEqual(ssz, 48)
                self.assertAlmostEqual(rq, 0.75, places=6)
                self.assertAlmostEqual(rm, 0.008, places=6)

                # 4) 50.0 mm -> clamped to 30.0 mm (0.030 m)
                sc.miyura.mesh_fit_margin_mm = 50.0
                c50, *_ = H.sampling.build_pipeline(lib, arm, sc.miyura)
                lib.destroy(c50)
                self.assertAlmostEqual(captured[-1][1][2], 0.030, places=6)

                # 5) armature_scale = 0.01 (Unity-chan style): 8.0 mm MUST stay 0.008 m (never divided by 0.01 -> 0.8 m!)
                arm.matrix_world[:3, :3] *= 0.01
                for o in (m1, m2):
                    o.matrix_world[:3, :3] *= 0.01
                    o.matrix_world[:3, 3] *= 0.01
                sc.miyura.mesh_fit_margin_mm = 8.0
                cs, *_ = H.sampling.build_pipeline(lib, arm, sc.miyura)
                lib.destroy(cs)
                self.assertAlmostEqual(captured[-1][1][2], 0.008, places=6)
            finally:
                lib.fit_mesh_colliders = orig_fit
        finally:
            H.miyura_blender.unregister()

    def test_python_glue_size_budget(self):
        pkg = H.PKG_DIR
        total = sum(os.path.getsize(os.path.join(pkg, f)) for f in os.listdir(pkg) if f.endswith(".py") and f != "ui.py")
        ui_sz = os.path.getsize(os.path.join(pkg, "ui.py"))
        self.assertLess(total, 57344, total)
        self.assertLess(ui_sz, 40960, ui_sz)
        with open(os.path.join(pkg, "sampling.py"), encoding="utf-8") as f:
            src = f.read()
        self.assertIn("foreach_get", src)
        self.assertNotIn("keyframe_insert", src)


if __name__ == "__main__":
    unittest.main(verbosity=2)
