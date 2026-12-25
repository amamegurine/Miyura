# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Skin sampling and mesh-fitted body colliders (no rigid bodies needed): argv[1] = miyura.dll."""
import types
import unittest

import numpy as np

import test_blender_host as H
from test_blender_host import DLL, bridge, sampling, bpy, new_rig, Obj, Verts


class TestSkinArrays(unittest.TestCase):
    def test_csr_layout_world_space_and_group_filter(self):
        r = new_rig(world=np.diag([2.0, 2.0, 2.0, 1.0]))
        sk = sampling.Skeleton(r.arm)
        pos, off, bone, wt = sampling.skin_arrays(r.arm, sk.index)
        n = len(r.mesh.data.vertices)
        self.assertEqual((len(pos), len(off)), (n, n + 1))
        self.assertEqual(off.dtype, np.uint32)
        self.assertEqual(int(off[-1]), len(bone))
        self.assertTrue(np.allclose(pos, r.mesh.data.vertices.co * 2.0, atol=1e-5), "vertices must be sampled in world space")
        self.assertTrue(np.allclose(wt, 1.0))
        r.mesh.vertex_groups[3].name = "not_a_bone"  # weights of groups that map to no bone are dropped
        pos2, off2, bone2, _ = sampling.skin_arrays(r.arm, sk.index)
        self.assertLess(len(bone2), len(bone))
        self.assertEqual(len(off2), n + 1)

    def test_bone_parented_mesh_is_rigid_to_that_bone(self):
        r = new_rig(skin=False)
        m = Obj("Helmet", "MESH")
        m.data = types.SimpleNamespace(vertices=Verts(np.random.default_rng(1).normal(size=(30, 3)), [[]] * 30))
        m.parent, m.parent_type, m.parent_bone = r.arm, "BONE", "head"
        H.bpy.data.objects.append(m)
        sk = sampling.Skeleton(r.arm)
        pos, off, bone, wt = sampling.skin_arrays(r.arm, sk.index)
        self.assertEqual(set(bone.tolist()), {sk.index["head"]})
        self.assertEqual(len(pos), 30)

    def test_hidden_and_foreign_meshes_are_ignored(self):
        r = new_rig()
        r.mesh.hide_viewport = True
        self.assertIsNone(sampling.skin_arrays(r.arm, sampling.Skeleton(r.arm).index))
        r.mesh.hide_viewport = False
        r.mesh.modifiers[0].object = Obj("OtherArm", "ARMATURE")
        self.assertIsNone(sampling.skin_arrays(r.arm, sampling.Skeleton(r.arm).index))


class TestFittedColliders(unittest.TestCase):
    def _colliders(self, **kw):
        r = new_rig(**kw)
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            return lib.rows("get_diag_colliders", bridge.DiagCollider, model.ctx)
        finally:
            model.close()

    def test_skin_gives_skin_fitted_zones_and_no_skin_falls_back_to_the_bones(self):
        cols = self._colliders()
        self.assertEqual({c.zone_layer_mask for c in cols}, {1, 2, 4, 8})
        self.assertEqual({c.source_kind for c in cols}, {0}, "SKIN_FIT")
        bare = self._colliders(skin=False)
        self.assertEqual({c.source_kind for c in bare}, {1}, "BONE_FIT")
        self.assertEqual({c.zone_layer_mask for c in bare}, {1, 2, 4, 8})

    def test_switch_turns_the_fit_off(self):
        r = new_rig()
        r.p.mesh_fit = False
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            cols = lib.rows("get_diag_colliders", bridge.DiagCollider, model.ctx)
            self.assertEqual({c.source_kind for c in cols}, {1}, "mesh fit off: the skin must not be used")
        finally:
            model.close()

    def test_fitted_radii_follow_the_mesh(self):
        for scale in (1.0, 2.0):
            r = new_rig(world=np.diag([scale, scale, scale, 1.0]))
            lib = bridge.load_lib(DLL)
            model = sampling.build_pipeline(lib, r.arm, r.p)
            try:
                head = next(c for c in lib.rows("get_diag_colliders", bridge.DiagCollider, model.ctx) if c.zone_layer_mask == 1)
                self.assertAlmostEqual(head.fit_radius / scale, 0.09, delta=0.03)
            finally:
                model.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
