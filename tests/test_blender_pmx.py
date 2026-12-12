#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""PMX mode of the Blender host, with the mocked bpy of test_blender_host.py.

Mocks mmd_tools-style rigid-body / joint objects (property names found by runtime RNA introspection:
Object.mmd_type, Object.mmd_rigid.{bone,type,shape,size,collision_group_number,collision_group_mask},
Object.rigid_body_constraint.{object1,object2}) and checks what miyura_blender.sampling hands to the rig.
"""
import os
import sys
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_blender_host as H  # noqa: E402  (installs the bpy mock, handles the DLL argument)


def _rigid(name, bone, typ, shape, group, mask_bits, half, loc, arm=None):
    o = H._MockObject(name, "MESH")
    o.mmd_type = "RIGID_BODY"
    o.mmd_rigid = types.SimpleNamespace(
        bone=bone, type=typ, shape=shape, size=tuple(half), collision_group_number=group,
        collision_group_mask=[bool((mask_bits >> i) & 1) for i in range(16)])
    o.bound_box = [(sx * half[0], sy * half[1], sz * half[2]) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
    o.matrix_world[:3, 3] = loc
    if arm is not None:
        o.parent, o.parent_type = arm, "BONE"
    return o


def _joint(name, a, b, mmd_type="JOINT"):
    o = H._MockObject(name, "EMPTY")
    o.mmd_type = mmd_type
    o.rigid_body_constraint = types.SimpleNamespace(object1=a, object2=b)
    return o


class TestPMXMode(unittest.TestCase):
    def _spy(self, lib, names):
        calls = {n: [] for n in names}
        for n in names:
            orig = getattr(lib, n)

            def wrap(*a, _o=orig, _n=n):
                calls[_n].append(a)
                return _o(*a)

            setattr(lib, n, wrap)
        return calls

    def _scene(self, with_dynamic=True):
        ctx, sc, arm, _, _, pose_mats, _ = H._build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
        objs = H.BPF.data.objects
        names = [b.name for b in arm.data.bones]
        head_idx = names.index("head")
        rb = [
            _rigid("PMX_head", "head", "0", "SPHERE", 1, 0, (0.2, 0.2, 0.2), (0.0, 0.0, 1.2), arm),
            _rigid("PMX_box", "root", "0", "BOX", 2, 0x8001, (0.1, 0.2, 0.3), (0.0, 0.0, 0.25)),
            _rigid("PMX_cap", "root", "0", "CAPSULE", 3, 0, (0.1, 0.1, 0.3), (0.3, 0.0, 0.25)),
        ]
        hair = {}
        if with_dynamic:
            for c in range(2):
                for j in range(4):
                    o = _rigid(f"PMX_hair_{c}_{j}", f"hair_{c}_{j}_L", "1", "CAPSULE", 4, 1 << 1,
                               (0.02, 0.02, 0.05), (0.25 + 0.06 * c, 0.0, 1.35 - 0.12 * j))
                    hair[c, j] = o
                    rb.append(o)
        stray = _rigid("PMX_stray", "not_in_this_armature", "1", "SPHERE", 0, 0, (0.1, 0.1, 0.1), (5.0, 0.0, 0.0))
        rb.append(stray)
        jt = []
        if with_dynamic:
            for c in range(2):
                jt.append(_joint(f"J_head_{c}", rb[0], hair[c, 0]))
                for j in range(3):
                    jt.append(_joint(f"J_{c}_{j}", hair[c, j], hair[c, j + 1]))
            jt.append(_joint("NC", rb[0], hair[0, 0], "NON_COLLISION_CONSTRAINT"))  # not a joint: ignored
            jt.append(_joint("J_stray", stray, hair[0, 0]))                           # other model: ignored
        for o in rb + jt:
            objs.append(o)
            ctx.scene.objects.append(o)
        return ctx, sc, arm, pose_mats, head_idx, rb, hair

    def test_pmx_mode_hands_rigid_bodies_and_joints_to_rig(self):
        H.miyura_blender.register()
        try:
            ctx, sc, arm, pose_mats, head_idx, rb, hair = self._scene()
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_physics_rig", "physics_rig_auto_x2", "set_collider_prims",
                                    "add_world_collider_prims", "set_candidates", "auto_x2_for_preset"])
            sc.frame_set(1)
            c, nms, mc, chains, ncol = H.sampling.build_pipeline(lib, arm, sc.miyura)
            try:
                self.assertEqual(len(calls["set_physics_rig"]), 1)
                self.assertEqual(len(calls["physics_rig_auto_x2"]), 1)
                for n in ("set_collider_prims", "add_world_collider_prims", "set_candidates", "auto_x2_for_preset"):
                    self.assertEqual(calls[n], [], n)  # PMX path never replaces the rig's own colliders / candidates
                a = calls["set_physics_rig"][0]
                bodies = list(a[1]._obj)
                joints = [(j.a, j.b) for j in a[3]._obj]
                self.assertEqual(a[2], 3 + 8)
                self.assertEqual(len(bodies), 11)
                self.assertEqual((a[4], a[5]), (len(joints), 0))
                # static sphere on head: follows the bone -> ref_bone_world = pose matrix (column-major flatten)
                s = bodies[0]
                self.assertEqual((s.bone, s.kind, s.shape, s.group, s.im), (names_idx(arm, "head"), 0, 1, 1, 0))
                self.assertAlmostEqual(s.sz[0], 0.2, places=6)
                self.assertEqual(list(s.wm[12:15]), [0.0, 0.0, float(np.float32(1.2))])
                self.assertEqual(list(s.rb), [float(v) for v in pose_mats[head_idx].ravel()])
                # box: half extents from bound box x object scale; mask bits 0 and 15; no follow -> zero ref
                bx = bodies[1]
                self.assertEqual((bx.kind, bx.shape, bx.group, bx.im), (0, 5, 2, 0x8001))
                for got, want in zip(bx.sz, (0.1, 0.2, 0.3)):
                    self.assertAlmostEqual(got, want, places=6)
                self.assertEqual(list(bx.rb), [0.0] * 16)
                # capsule: radius, cylinder length; Blender local Z -> rig local Y (matrix columns permuted, det +1)
                cp = bodies[2]
                self.assertEqual((cp.kind, cp.shape, cp.group), (0, 2, 3))
                self.assertAlmostEqual(cp.sz[0], 0.1, places=6)
                self.assertAlmostEqual(cp.sz[1], 0.4, places=6)
                self.assertEqual(list(cp.wm[4:8]), [0.0, 0.0, 1.0, 0.0])
                self.assertEqual(list(cp.wm[8:12]), [0.0, -1.0, 0.0, 0.0])
                # dynamic hair: kind, PMX group and ignore mask
                for d in bodies[3:11]:
                    self.assertEqual((d.kind, d.shape, d.group, d.im), (1, 2, 4, 2))
                    self.assertAlmostEqual(d.sz[0], 0.02, places=6)
                # joints: head<->root of each strand, strand links; the stray model's joint and the
                # NON_COLLISION_CONSTRAINT helper are not passed
                exp = []
                for ci in range(2):
                    exp.append((0, 3 + 4 * ci))
                    exp += [(3 + 4 * ci + j, 3 + 4 * ci + j + 1) for j in range(3)]
                self.assertEqual(joints, exp)
                # the rig built chains purely from the topology
                self.assertEqual(len(chains), 2)
                self.assertEqual([nms[i.root] for i in chains], ["hair_0_0_L", "hair_1_0_L"])
                self.assertEqual(ncol, 3)
                self.assertEqual(mc.ov, 0)
            finally:
                lib.destroy(c)
        finally:
            H.miyura_blender.unregister()

    def test_static_only_rigid_bodies_keep_the_legacy_path(self):
        H.miyura_blender.register()
        try:
            ctx, sc, arm, pose_mats, head_idx, rb, hair = self._scene(with_dynamic=False)
            lib = H.bridge.load_lib(sc.miyura.dll_path)
            calls = self._spy(lib, ["set_physics_rig", "set_collider_prims"])
            sc.frame_set(1)
            c = H.sampling.build_pipeline(lib, arm, sc.miyura)[0]
            try:
                self.assertEqual(calls["set_physics_rig"], [])
                self.assertEqual(len(calls["set_collider_prims"]), 1)
            finally:
                lib.destroy(c)
        finally:
            H.miyura_blender.unregister()

    def test_python_glue_size_budget(self):
        pkg = os.path.join(H.PKG_DIR)
        total = sum(os.path.getsize(os.path.join(pkg, f)) for f in os.listdir(pkg) if f.endswith(".py") and f != "ui.py")
        self.assertLess(total, 57344, total)


def names_idx(arm, name):
    return [b.name for b in arm.data.bones].index(name)


if __name__ == "__main__":
    unittest.main(verbosity=2)
