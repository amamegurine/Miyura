# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""VRM 0.x / 1.0 spring-bone roots (public GLB container only): argv[1] = miyura.dll."""
import json
import struct
import unittest

import test_blender_host as H
from test_blender_host import DLL, bridge, sampling, new_rig
from miyura_blender import vrm


def glb(js):
    body = json.dumps(js).encode("utf-8")
    body += b" " * (-len(body) % 4)
    return struct.pack("<4sII", b"glTF", 2, 20 + len(body)) + struct.pack("<II", len(body), 0x4E4F534A) + body


def nodes(names):
    return [{"name": n} for n in names]


def vrm1(roots_joints):
    return glb({"nodes": nodes(NAMES), "extensions": {"VRMC_springBone": {"springs": [
        {"name": f"s{k}", "joints": [{"node": j} for j in js]} for k, js in enumerate(roots_joints)]}}})


def vrm0(roots):
    return glb({"nodes": nodes(NAMES), "extensions": {"VRM": {"secondaryAnimation": {"boneGroups": [{"comment": "g", "bones": roots}]}}}})


NAMES = ["hips", "head", "twintail_R_00", "twintail_R_01", "ribbon_L_00", "ghost_bone"]


class TestSpringRoots(unittest.TestCase):
    def test_vrm1_roots_are_the_first_joint_of_each_spring(self):
        roots, warn, ver = vrm.spring_roots(vrm1([[2, 3], [4, 4 + 0]]), NAMES)
        self.assertEqual((roots, warn, ver), (["twintail_R_00", "ribbon_L_00"], [], 1))

    def test_vrm0_roots(self):
        roots, warn, ver = vrm.spring_roots(vrm0([2, 4]), NAMES)
        self.assertEqual((roots, ver), (["twintail_R_00", "ribbon_L_00"], 0))

    def test_unmatched_nodes_warn_but_do_not_fail(self):
        roots, warn, _ = vrm.spring_roots(vrm0([2, 5, 99]), ["twintail_R_00"])
        self.assertEqual(roots, ["twintail_R_00"])
        self.assertEqual(len(warn), 2)

    def test_broken_files_raise_a_readable_error(self):
        good = vrm0([2])
        for bad in (b"", b"x" * 40, good[:30], good.replace(b"glTF", b"GLTF"),
                    glb({"nodes": []}), glb({"nodes": nodes(NAMES)}), glb({"nodes": nodes(NAMES), "extensions": {"VRM": {"secondaryAnimation": {}}}})):
            with self.assertRaises(ValueError):
                vrm.spring_roots(bad, NAMES)
        with self.assertRaises(ValueError):
            vrm.parse(good.replace(b'"hips"', b'NaN'))  # non-finite constants are refused
        nan = glb({"nodes": [{"name": "a", "translation": [0, 0, 0]}], "extensions": {"VRM": {"secondaryAnimation": {"x": 1}}}})
        self.assertEqual(vrm.parse(nan)[1], 0)


class TestVrmInPipeline(unittest.TestCase):
    def test_roots_from_the_file_become_chains(self):
        import os
        import tempfile
        r = new_rig(skin=False)
        lib = bridge.load_lib(DLL)

        def roots(use):
            model = sampling.build_pipeline(lib, r.arm, r.p)
            try:
                return {r.names[c.root_bone] for c in model.chains}
            finally:
                model.close()
        before = roots(False)
        self.assertNotIn("finger0_a_L", before, "a two-bone finger is not a hair chain by itself")
        raw = glb({"nodes": nodes(r.names), "extensions": {"VRMC_springBone": {"springs": [{"name": "finger", "joints": [
            {"node": r.names.index("finger0_a_L")}, {"node": r.names.index("finger0_b_L")}]}]}}})
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "m.vrm")
            with open(path, "wb") as f:
                f.write(raw)
            r.p.use_vrm, r.p.vrm_path = True, path
            after = roots(True)
        self.assertEqual(after - before, {"finger0_a_L"})
        self.assertEqual(sampling.VRM_WARN, [])

    def test_spring_root_of_a_found_chain_leaves_the_chain_as_found(self):
        """A root the discovery already covers must not turn into a manual root, which would keep the weightless end bone
        the discovery cuts off; a root it does not cover still comes in, and a skipped root stays out."""
        import os
        import tempfile
        r = new_rig()
        tail = [r.names[i] for i in r.subtree("twintail_R_00")]
        last, before_last = r.bone(tail[-1]), r.bone(tail[-2])
        moved = 0
        for v in r.mesh.data.vertices:
            for g in v.groups:
                if g.group == last:
                    g.group, moved = before_last, moved + 1
        self.assertGreater(moved, 0)
        lib = bridge.load_lib(DLL)

        def chains():
            model = sampling.build_pipeline(lib, r.arm, r.p)
            try:
                return {r.names[c.root_bone]: (lib.u32s("get_chain_bones", model.ctx, i), c.skip_reason, c.flags)
                        for i, c in enumerate(model.chains)}
            finally:
                model.close()
        plain = chains()
        self.assertEqual(len(plain["twintail_R_00"][0]), len(tail) - 1)
        spring = [{"name": n, "joints": [{"node": r.names.index(x)} for x in (n, r.names[r.names.index(n) + 1])]}
                  for n in ("twintail_R_00", "finger0_a_L")]
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "m.vrm")
            with open(path, "wb") as f:
                f.write(glb({"nodes": nodes(r.names), "extensions": {"VRMC_springBone": {"springs": spring}}}))
            r.p.use_vrm, r.p.vrm_path = True, path
            taken = chains()
            self.assertEqual(set(taken) - set(plain), {"finger0_a_L"})
            self.assertEqual({k: v for k, v in taken.items() if k in plain}, plain)
            r.p.skip_roots = "finger0_a_L"
            self.assertEqual(chains(), plain)
            r.p.skip_roots = ""
            r.p.add_roots = "twintail_R_00"  # the user's own manual root keeps every bone
            self.assertEqual(len(chains()["twintail_R_00"][0]), len(tail))


if __name__ == "__main__":
    unittest.main(verbosity=2)
