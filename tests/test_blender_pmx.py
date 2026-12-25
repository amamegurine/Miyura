# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""PMX-style scene (mmd_tools helpers, Japanese bone names, constraints on animated bones): argv[1] = miyura.dll."""
import types
import unittest

import numpy as np

import test_blender_host as H
from test_blender_host import DLL, bridge, sampling, preview, bake, bpy, new_rig

JP = {"hips": "センター", "head": "頭", "spine": "上半身", "neck": "首"}


def jp(name):
    return JP.get(name) or "髪" + name.replace("_", "")  # no ASCII hints at all


class TestPmxScene(unittest.TestCase):
    def test_japanese_names_need_no_name_rules(self):
        r = new_rig(rename=jp)
        r.p.strip_names = True
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            self.assertGreaterEqual(model.counts.chain_count, 4)
            self.assertEqual(model.counts.sheet_count, 1, "the skirt ring must be recognised from topology alone")
        finally:
            model.close()

    def test_preview_hides_and_restores_mmd_helpers_and_constraints(self):
        r = new_rig(rename=jp, mmd=True, constraints=(35, 36), sway=0.2)
        for o in r.sc.objects:
            if getattr(o, "mmd_type", ""):
                self.assertFalse(o.hide_viewport)
        preview.start_preview(r.cb, r.p)
        try:
            self.assertTrue(all(o.hide_viewport for o in r.sc.objects if getattr(o, "mmd_type", "")))
            self.assertTrue(all(c.mute for i in (35, 36) for c in r.pbs[i].constraints))
            for f in range(1, 6):
                r.sc.frame_set(f)
                preview._step_frame(r.sc)
        finally:
            preview.stop_preview()
        self.assertFalse(any(o.hide_viewport for o in r.sc.objects if getattr(o, "mmd_type", "")))
        self.assertFalse(any(c.mute for i in (35, 36) for c in r.pbs[i].constraints))

    def test_bake_mutes_and_clear_unmutes_constraints_of_baked_bones(self):
        r = new_rig(rename=jp, constraints=(35,), sway=0.1)
        bake.run_bake(r.cb, r.p)
        self.assertTrue(r.pbs[35].constraints[0].mute)
        act = r.arm.animation_data.action
        self.assertTrue(any(s.startswith(r.pbs[35].name + "\t") for s in act["miyura_mc"]))

    def test_bones_driven_by_another_bone_are_not_simulated(self):
        """mmd_tools turns the additional transform of a PMX bone into a TRANSFORM constraint. Such a bone follows another one, so
        its name does not make it physics; with a dynamic rigid body the author simulates it after all."""
        def roots(r):
            lib = bridge.load_lib(DLL)
            m = sampling.build_pipeline(lib, r.arm, r.p)
            try:
                return {m.sk.names[c.root_bone] for c in m.chains if c.skip_reason == 0}
            finally:
                m.close()
        r = new_rig()
        self.assertIn("twintail_R_00", roots(r))
        pb = r.pbs[r.names.index("twintail_R_00")]
        pb.constraints.append(types.SimpleNamespace(name="mmd_additional_rotation", type="TRANSFORM", mute=False))
        self.assertNotIn("twintail_R_00", roots(r))
        o = H.Obj("rb", "MESH")
        o.mmd_type, o.mmd_rigid = "RIGID_BODY", types.SimpleNamespace(bone="twintail_R_00", type=1)
        bpy.data.objects.append(o)
        self.assertIn("twintail_R_00", roots(r))
        o.mmd_rigid.type = 0  # a static body only follows the bone
        self.assertNotIn("twintail_R_00", roots(r))

    def test_mmd_scale_armature_still_gives_finite_output(self):
        r = new_rig(rename=jp, sway=0.2, world=np.diag([0.08, 0.08, 0.08, 1.0]))  # mmd_tools imports PMX at 0.08
        r.sc.unit_settings.scale_length = 1.0
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            for f in range(8):
                r.sc.frame_set(f)
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                q, loc = sess.step(sampling.step_options(r.p, f, 1 / 24, f == 0), sess.world)
                self.assertTrue(np.isfinite(q).all() and np.isfinite(loc).all())
        finally:
            sess.close()
            model.close()


if __name__ == "__main__":
    unittest.main(verbosity=2)
