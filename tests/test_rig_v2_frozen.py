# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""v2 assets stay frozen: examples/*.miyura (miyura.asset/2) read with extensions off give bit-identical output.

The preset and rule files are the copies frozen in tests/data/v2_e753b41/ (a v2 asset has no preset digest, so it follows
whatever library is loaded). Each example is read with load_asset and with load_asset_ex into a context carrying the
asset's own host convention, built, and stepped 60 frames in a 2.0 session (no extensions) on a swaying pose made from the
asset's bone heads; the SHA-1 of every output quaternion must match the recorded value.

The values were recorded before the v3 asset work and checked equal after it. Builds older than the assembly fix in which a
rest node pushed out of a collider turns its bone give other values.

usage: python test_rig_v2_frozen.py <miyura.dll>
"""
import ctypes as ct
import hashlib
import importlib.util
import json
import os
import sys
import unittest

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
DATA = os.path.join(ROOT, "tests", "data", "v2_e753b41")  # preset and rule files as they were before the extension work
FROZEN = {
    "cloth_and_hair.miyura": "ce95709257700fc29d13bb251fbd5c222dcb0a2c",
    "minimal.miyura": "2be0069e14e65cd56fd332872489e9ae8565b8c8",
}
ENUM = {"matrix_order": {"row_major": 0, "column_major": 1}, "element_type": {"float32": 0, "float64": 1},
        "quat_order": {"wxyz": 0, "xyzw": 1}, "output_rotation_ref": {"parent_pose": 0, "own_rest": 1},
        "bone_axis": {"+x": 0, "-x": 1, "+y": 2, "-y": 3, "+z": 4, "-z": 5}}
DLL = sys.argv.pop(1) if len(sys.argv) > 1 and sys.argv[1].lower().endswith(".dll") else os.path.join(ROOT, "build", "msvc", "Release", "miyura.dll")
_spec = importlib.util.spec_from_file_location("miyura_bridge", os.path.join(ROOT, "hosts", "blender", "miyura_blender", "bridge.py"))
b = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(b)
P = ct.c_void_p


def fn(d, name, args):
    f = getattr(d, "miyura_rig_" + name)
    f.restype, f.argtypes = ct.c_int32, args
    return f


def output_hash(path, use_ex):
    d = ct.CDLL(DLL)
    create, destroy = fn(d, "create", [P]), fn(d, "destroy", [P])
    lp, lr = fn(d, "load_presets", [P, ct.c_char_p, ct.c_size_t, P]), fn(d, "load_rules", [P, ct.c_char_p, ct.c_size_t, P])
    shc = fn(d, "set_host_convention", [P, P, P])
    la = fn(d, "load_asset_ex", [P, ct.c_char_p, ct.c_size_t, P, P]) if use_ex else fn(d, "load_asset", [P, ct.c_char_p, ct.c_size_t, P])
    bm, scr, sd = fn(d, "build_model", [P, P, P]), fn(d, "session_create", [P, P, P, P]), fn(d, "session_destroy", [P])
    qi, sod = fn(d, "session_query_info", [P, P]), fn(d, "step_options_default", [P])
    step = fn(d, "session_step_online", [P, P, P, P, P, P, P])
    text = open(path, "rb").read()
    doc = json.loads(text)
    hcj = doc["host_convention"]
    hc = b.new(b.HostConvention)
    for k in ("matrix_order", "element_type", "quat_order", "output_rotation_ref", "bone_axis"):
        setattr(hc, k, ENUM[k][hcj[k]])
    for i, v in enumerate(hcj.get("axis_map", [1, 0, 0, 0, 1, 0, 0, 0, 1])):
        hc.axis_map[i] = float(v)
    hc.unit_scale = float(hcj.get("unit_scale", 1.0))
    err = b.new(b.RigErr)
    ctx = P()
    assert create(ct.byref(ctx)) == 0
    try:
        for f, name in ((lr, "naming_rules.json"), (lp, "default_presets.json")):
            raw = open(os.path.join(DATA, name), "rb").read()
            assert f(ctx, raw, len(raw), ct.byref(err)) == 0, (name, err.code)
        assert shc(ctx, ct.byref(hc), ct.byref(err)) == 0
        st = la(ctx, text, len(text), None, ct.byref(err)) if use_ex else la(ctx, text, len(text), ct.byref(err))
        assert st == 0, (path, st, err.code)
        bo = b.new(b.BuildOptions)
        assert bm(ctx, ct.byref(bo), ct.byref(err)) == 0, err.code
        sess = P()
        assert scr(ctx, None, ct.byref(sess), ct.byref(err)) == 0, err.code
        try:
            info = b.new(b.SessionInfo)
            qi(sess, ct.byref(info))
            bones = doc["bones"]
            col, dt = hc.matrix_order == 1, (np.float64 if hc.element_type == 1 else np.float32)
            q = np.empty(4 * info.output_bone_count, np.float32)
            h = hashlib.sha1()
            for fr in range(60):
                m = np.zeros((len(bones), 4, 4), np.float64)
                for i, bn in enumerate(bones):
                    m[i] = np.eye(4)
                    m[i, :3, 3] = bn["head"]
                    m[i, 0, 3] += 0.25 * np.sin(0.3 * fr) / hc.unit_scale
                    m[i, 1, 3] += 0.01 * fr / hc.unit_scale
                buf = np.ascontiguousarray((m.transpose(0, 2, 1) if col else m).astype(dt))
                o = b.new(b.StepOptions)
                sod(ct.byref(o))
                o.flags, o.frame_index, o.dt_seconds = (1 if fr == 0 else 0), fr, 1.0 / 30.0
                assert step(sess, buf.ctypes.data, None, ct.byref(o), q.ctypes.data, None, ct.byref(err)) == 0, (fr, err.code)
                h.update(q.tobytes())
            return h.hexdigest()
        finally:
            sd(sess)
    finally:
        destroy(ctx)


class TestV2Frozen(unittest.TestCase):
    def test_examples_bit_identical_through_both_loaders(self):
        ex = os.path.join(ROOT, "examples")
        seen = set()
        for name in sorted(os.listdir(ex)):
            path = os.path.join(ex, name)
            if not name.endswith(".miyura") or json.loads(open(path, "rb").read()).get("schema") != "miyura.asset/2":
                continue
            seen.add(name)
            self.assertIn(name, FROZEN, f"{name}: new v2 example without a frozen value")
            for use_ex in (False, True):
                self.assertEqual(output_hash(path, use_ex), FROZEN[name], f"{name} ({'load_asset_ex' if use_ex else 'load_asset'})")
        self.assertEqual(seen, set(FROZEN))


if __name__ == "__main__":
    unittest.main()
