# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""v0.1.2 Blender host tests: Rig ABI 2.0 bindings, workflow controls, Debug Overlay, `.miyura` v3 through the rig, odd-input regressions.
argv[1] = miyura.dll. Uses the mocked bpy of test_blender_host.py and the real library."""
import json
import math
import os
import re
import sys
import tempfile
import types
import unittest

import numpy as np

import test_blender_host as H
import test_blender_host
import test_blender_vrm
from test_blender_host import DLL, ROOT, bridge, sampling, bake, assets, diag, preview, ui, D, bpy, new_rig

DIAG_CALLS = {"get_diag_colliders", "get_diag_pushouts", "get_diag_collider_adjusts", "session_get_cloth_debug_mesh"}
with open(os.path.join(ROOT, "schemas", "miyura.asset.v2.schema.json"), encoding="utf-8") as _f:
    SCHEMA = json.load(_f)
with open(os.path.join(ROOT, "schemas", "miyura.asset.v3.schema.json"), encoding="utf-8") as _f:
    SCHEMA3 = json.load(_f)


class CallLog:
    """Records every library call made through bridge.Lib (the wrapper generates them in __getattr__)."""

    def __enter__(self):
        self.names, self.orig = [], bridge.Lib.__getattr__
        names, orig = self.names, self.orig
        for lib in bridge._LIBS.values():  # wrappers are cached per name: drop them so the first use of each is logged
            for k in [k for k in lib.__dict__ if k in bridge._API]:
                del lib.__dict__[k]
        bridge.Lib.__getattr__ = lambda lib, n: (names.append(n), orig(lib, n))[1]
        return self

    def __exit__(self, *exc):
        bridge.Lib.__getattr__ = self.orig


def angles(q):
    return 2 * np.arccos(np.minimum(1.0, np.abs(q[..., 0])))


def read_mesh(lib, sess, sheet=0):
    n_p, n_e = bridge.U(0), bridge.U(0)
    lib.session_get_cloth_debug_mesh(sess.sess, sheet, None, 0, bridge.by(n_p), None, 0, bridge.by(n_e))
    ps, es = (bridge.DebugParticle * n_p.value)(), (bridge.DebugEdge * n_e.value)()
    lib.session_get_cloth_debug_mesh(sess.sess, sheet, ps, n_p.value, bridge.by(n_p), es, n_e.value, bridge.by(n_e))
    return list(ps), list(es)


def seg_dist(p0, p1, q0, q1):
    d1, d2, r = p1 - p0, q1 - q0, p0 - q0
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-12 and e < 1e-12:
        return float(np.linalg.norm(r))
    if a < 1e-12:
        s, t = 0.0, np.clip(f / e, 0, 1)
    else:
        c = d1 @ r
        if e < 1e-12:
            s, t = np.clip(-c / a, 0, 1), 0.0
        else:
            bb = d1 @ d2
            den = a * e - bb * bb
            s = np.clip((bb * f - c * e) / den, 0, 1) if den > 1e-12 else 0.0
            t = (bb * s + f) / e
            if t < 0:
                t, s = 0.0, np.clip(-c / a, 0, 1)
            elif t > 1:
                t, s = 1.0, np.clip((bb - c) / a, 0, 1)
    return float(np.linalg.norm((p0 + s * d1) - (q0 + t * d2)))


def simulate(r, frames, pose, zones=(), want_mesh=True):
    """Run the synthetic rig through `pose(frame)` and collect finite-ness, sheet excursion and the warp-edge clearance of the free
    rows against the fitted capsules of `zones` (rows 1+ only: the pinned top row is attached to the body by design)."""
    lib = bridge.load_lib(DLL)
    r.sc.on_frame_set = pose
    model = sampling.build_pipeline(lib, r.arm, r.p)
    sess = sampling.Session(lib, model, r.p)
    cols = lib.rows("get_diag_colliders", bridge.DiagCollider, model.ctx)
    rest = np.stack(r.rest).astype(np.float64)
    res = {"clear": 9.0, "away": 0.0, "finite": True, "angles": 0.0, "clear_first": None, "clear_last": None, "stretch": 0.0}
    first = None
    try:
        for f in range(frames):
            r.sc.frame_set(f)
            sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
            q, loc = sess.step(sampling.step_options(r.p, f, 1 / 24, f == 0), sess.world)
            res["finite"] &= bool(np.isfinite(q).all() and np.isfinite(loc).all())
            res["angles"] = max(res["angles"], float(angles(q).max()))
            if not want_mesh:
                continue
            ps, es = read_mesh(lib, sess)
            pos = np.array([list(p.pos) for p in ps], np.float64)
            res["finite"] &= bool(np.isfinite(pos).all())
            first = pos.copy() if first is None else first
            res["away"] = max(res["away"], float(np.abs(pos - first).max()))
            a, b = (np.array([getattr(e, k) for e in es if e.edge_kind == 0]) for k in ("particle_a", "particle_b"))
            res["stretch"] = max(res["stretch"], float((np.linalg.norm(pos[a] - pos[b], axis=1) / np.linalg.norm(first[a] - first[b], axis=1)).max()))
            w, worst = sess.world.astype(np.float64), 9.0
            for c in cols:
                if zones and c.zone_layer_mask not in zones:
                    continue
                t = w[c.bone_a].T @ np.linalg.inv(rest[c.bone_a].T)
                a, b = (t @ np.append(c.point_a, 1))[:3], (t @ np.append(c.point_b, 1))[:3]
                for e in es:
                    if e.edge_kind == 0 and ps[e.particle_a].grid_row > 0 and ps[e.particle_b].grid_row > 0:
                        worst = min(worst, seg_dist(pos[e.particle_a], pos[e.particle_b], a, b) - c.fit_radius)
            res["clear"] = min(res["clear"], worst)
            res["clear_first"] = worst if res["clear_first"] is None else res["clear_first"]
            res["clear_last"] = worst
    finally:
        sess.close()
        model.close()
    return res


class TestAbiBindings(unittest.TestCase):
    def test_every_library_function_is_bound(self):
        with open(os.path.join(ROOT, "rig", "include", "miyura_rig", "miyura_rig.h"), encoding="utf-8") as f:
            exported = set(re.findall(r"\bmiyura_rig_(\w+)\s*\(", f.read()))
        self.assertGreaterEqual(len(exported), 40)
        self.assertEqual(exported - set(bridge._API), set(), "functions in the header that the add-on does not bind")
        self.assertEqual(set(bridge._API) - exported, set(), "bound functions that no longer exist")

    def test_structure_sizes_match_the_header(self):
        sizes = {"VersionInfo": 32, "RigErr": 256, "HostConvention": 136, "BoneEntry": 24, "SkeletonDesc": 40, "SkinDesc": 40, "ChainInfo": 64,
                 "PresetInfo": 64, "BuildOptions": 16, "ModelCounts": 64, "OutputBone": 16, "SessionConfig": 48, "StepOptions": 88,
                 "Ground": 80, "SessionInfo": 64, "DiagCollider": 64, "DiagPushout": 48, "DiagAdjust": 48, "DebugParticle": 32, "DebugEdge": 16,
                 "SessionIdentity": 32, "ExtensionSelect": 8, "InstanceIdentity": 32, "DigestSet": 144}
        for name, n in sizes.items():
            self.assertEqual(bridge.ct.sizeof(getattr(bridge, name)), n, name)
        self.assertEqual(bridge.STATS_BYTES, 192)
        self.assertEqual(bridge.ct.alignment(bridge.DiagAdjust), 8)

    def test_version_and_core_stats_through_the_wrapper(self):
        lib = bridge.load_lib(DLL)
        self.assertEqual(lib.version[0], 2)
        r = new_rig(sway=0.1)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            for f in range(3):
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                sess.step(sampling.step_options(r.p, f, 1 / 24, f == 0), sess.world)
            raw = (bridge.ct.c_uint8 * bridge.STATS_BYTES)()
            lib.session_read_core_stats(sess.sess, 0, -1, bridge.by(raw), bridge.STATS_BYTES)
            st = D.parse_stats(bytes(raw))
            self.assertEqual(st["struct_size"], 192)
            self.assertGreater(st["total_steps"], 0)
        finally:
            sess.close()
            model.close()

    def test_old_stats_layout_is_refused_by_the_dump_tool(self):
        self.assertEqual(D.STATS_BYTES, 192)
        with self.assertRaises(ValueError):
            D.parse_stats(bytes(208))


class TestWorkflowControls(unittest.TestCase):
    def test_properties_reach_the_session_config(self):
        r = new_rig()
        r.p.time_policy, r.p.substeps, r.p.max_dt_clamp, r.p.warmup_steps = "2", 3, 0.05, 12
        r.p.lin_inertia, r.p.ang_inertia, r.p.time_scale = 0.25, 0.5, 2.0
        c = sampling.session_config(r.p)
        self.assertEqual((c.time_policy, c.max_substeps, c.initial_warmup_steps), (2, 3, 12))
        self.assertAlmostEqual(c.max_dt_clamp, 0.05, 6)
        self.assertAlmostEqual(c.root_linear_inertia_scale, 0.25, 6)
        self.assertAlmostEqual(c.root_angular_inertia_scale, 0.5, 6)
        self.assertAlmostEqual(c.time_scale, 2.0, 6)

    def test_cut_frames_become_reset_state_flags(self):
        r = new_rig()
        r.p.cut_frames = "12, 18\n30"
        self.assertEqual(sampling.cut_frames(r.p), {12, 18, 30})
        opts = bake.frame_options(r.p, list(range(1, 41)), 1 / 24)
        reset = [o.frame_index for o in opts if o.flags & 1]
        self.assertEqual(reset, [1, 12, 18, 30])

    def test_max_dt_clamp_is_reported_by_core_stats(self):
        r = new_rig()
        r.p.time_policy, r.p.max_dt_clamp = "2", 0.05
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
            sess.step(sampling.step_options(r.p, 0, 0.5, True), sess.world)
            sess.step(sampling.step_options(r.p, 1, 0.5, False), sess.world)
            raw = (bridge.ct.c_uint8 * bridge.STATS_BYTES)()
            lib.session_read_core_stats(sess.sess, 0, -1, bridge.by(raw), bridge.STATS_BYTES)
            st = D.parse_stats(bytes(raw))
            self.assertAlmostEqual(st["dt_input"], 0.5, 5)
            self.assertAlmostEqual(st["dt_clamped"], 0.05, 5)
            self.assertGreater(st["dt_dropped"], 0.4)
        finally:
            sess.close()
            model.close()

    def test_root_inertia_scale_changes_the_response(self):
        outs = []
        for lin in (1.0, 0.0):
            r = new_rig(sway=0.3, skin=False)
            r.p.mesh_fit, r.p.lin_inertia = False, lin
            outs.append(simulate(r, 16, r._pose, want_mesh=False)["angles"])
        self.assertGreater(abs(outs[0] - outs[1]), 1e-3, "root_linear_inertia_scale had no effect on the output")

    def test_warmup_steps_settle_the_first_frame(self):
        firsts = []
        for warm in (0, 30):
            r = new_rig()
            r.p.warmup_steps = warm
            r.p.disable_pushout = True  # without warm-up the first frame is then exactly the rest pose
            lib = bridge.load_lib(DLL)
            model = sampling.build_pipeline(lib, r.arm, r.p)
            sess = sampling.Session(lib, model, r.p)
            try:
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                q, _ = sess.step(sampling.step_options(r.p, 0, 1 / 24, True), sess.world)
                firsts.append(float(angles(q).max()))
            finally:
                sess.close()
                model.close()
        self.assertEqual(firsts[0], 0.0)
        self.assertGreater(firsts[1], 0.0, "warm-up did not run before the first frame")

    def test_cut_frame_leaves_no_trailing(self):
        res = {}
        for case, cut, x5 in (("off", "", "off"), ("auto", "", "auto"), ("13", "13", "auto")):
            r = new_rig(sway=0.0)
            r.p.cut_frames = cut
            r.p.ext_modes = "" if x5 == "auto" else json.dumps({"x5": x5})

            def pose(f, r=r):
                r.mats[:] = np.stack(r.rest)
                if f >= 13:  # teleport: the body jumps 3 m between frames 12 and 13
                    r.mats[:, 3, 0] += np.float32(3.0)
            r.sc.on_frame_set = pose
            bake.run_bake(r.cb, r.p)
            act = r.arm.animation_data.action
            fcs = {(f.data_path, f.array_index): f for f in bake.fcurve_bag(r.arm, act)}
            sim = [n for n in act["miyura"]]
            at = lambda i: np.array([[fcs[(f'pose.bones["{n}"].rotation_quaternion', k)].keyframe_points.co[2 * i + 1]
                                      for k in range(4)] for n in sim])
            # the reset pose is frame 0 (a pushed rest node turns its bone): a cut frame must match it
            q0, q13 = at(0), at(12)
            res[case] = float((2 * np.arccos(np.minimum(1.0, np.abs(np.sum(q0 * q13, axis=1))))).max())
        self.assertGreater(res["off"], 0.05, "without a cut or jump protection the teleport must disturb the chains")
        self.assertLess(res["auto"], 0.05, "jump protection must take the chains along without a declared cut")
        self.assertLess(res["13"], 1e-3, "a cut frame must restart from the reset pose")


class TestDebugOverlay(unittest.TestCase):
    def test_switch_off_makes_zero_diagnostic_calls(self):
        r = new_rig(sway=0.2)
        with CallLog() as log:
            preview.start_preview(r.cb, r.p)
            for f in range(1, 6):
                r.sc.frame_set(f)
                preview._step_frame(r.sc)
            preview.stop_preview()
            bake.run_bake(r.cb, r.p)
        self.assertGreater(len(log.names), 10)
        self.assertEqual(DIAG_CALLS & set(log.names), set())

    def test_draw_handler_is_inert_while_the_switch_is_off(self):
        r = new_rig()
        bpy.context.object = r.arm
        diag.enable_overlay(r.cb, r.p)
        try:
            self.assertFalse(r.p.show_debug)
            painted = []
            old = diag._paint
            diag._paint = painted.append
            with CallLog() as log:
                diag._draw()
            diag._paint = old
            self.assertEqual(log.names, [])
            self.assertEqual(painted, [])
        finally:
            diag.disable_overlay()

    def test_switch_on_draws_four_zone_colours_and_the_cloth_mesh(self):
        r = new_rig(sway=0.1)
        bpy.context.object = r.arm
        H.SpaceView3D.handlers.clear()
        r.p.show_debug = True  # goes through the property update, like the panel checkbox
        try:
            self.assertTrue(diag.overlay_active())
            self.assertEqual(len(H.SpaceView3D.handlers), 1)
            painted = []
            old = diag._paint
            diag._paint = painted.extend
            diag._draw()
            diag._paint = old
            colours = {c for _, c, v in painted if v}
            self.assertTrue({diag.BLUE, diag.GREEN, diag.YELLOW, diag.ORANGE} <= colours, "the four zone colours must all be drawn")
            self.assertIn(diag.GREY, colours, "level-1 cloth edges")
            self.assertTrue(any(k == "points" and c == diag.RED for k, c, _ in painted), "virtual particles are drawn in red")
        finally:
            r.p.show_debug = False
        self.assertFalse(diag.overlay_active())
        self.assertEqual(H.SpaceView3D.handlers, [])

    def test_capsule_wireframe_and_report(self):
        pts = diag.capsule_lines((0, 0, 0), (0, 0, 1), 0.1)
        self.assertGreater(len(pts), 40)
        self.assertEqual(len(pts) % 2, 0)
        self.assertEqual(len(diag.capsule_lines((0, 0, 0), (0, 0, 0), 0.1)), 3 * 2 * diag.RING)
        r = new_rig()
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            rep = diag.report(lib, model)
            self.assertEqual(rep["colliders"], 18)
            self.assertEqual(rep["chains"], 4)
            self.assertEqual(rep["sheets"], 1)
            self.assertEqual({v for k, v in diag.ZONE_COLOR.items()}, {diag.BLUE, diag.GREEN, diag.YELLOW, diag.ORANGE})
        finally:
            model.close()

    def test_geometry_export_matches_the_compact_format(self):
        r = new_rig(sway=0.15)
        with tempfile.TemporaryDirectory() as d:
            geo, csv_path = os.path.join(d, "geom.json"), os.path.join(d, "stats.csv")
            args = types.SimpleNamespace(armature=None, dll=DLL, frames="1,6", out=csv_path, dump_geom=geo, linear_inertia=0.5,
                                         angular_inertia=1.0, warmup=2, max_dt=0.1)
            self.assertEqual(D.blender_mode(args), 0)
            with open(geo, encoding="utf-8") as f:
                doc = D.validate_dump(f.read())
            with open(csv_path, encoding="utf-8") as f:
                rows = f.read().strip().splitlines()
        self.assertEqual(len(doc["colliders"]), 18)
        self.assertEqual({c["zone"] for c in doc["colliders"]}, {1, 2, 4, 8})
        self.assertEqual({s["frame"] for s in doc["sheets"]}, {1, 6})
        self.assertEqual(len(rows), 1 + (r.sc.frame_end - r.sc.frame_start + 1))
        self.assertEqual(r.p.lin_inertia, 0.5)


class TestAssetV3(unittest.TestCase):
    """`.miyura` goes through the rig (export_asset / inspect_asset / load_asset_ex); the add-on writes no asset text itself."""

    @staticmethod
    def _run(r, frames=14):
        lib = bridge.load_lib(DLL)
        model = sampling.make_model(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            seq = []
            for f in range(frames):
                r.sc.frame_set(f)
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                q, loc = sess.step(sampling.step_options(r.p, f, 1 / 24, f == 0), sess.world)
                seq.append((tuple(int(x) for x in sess.rows), q.tobytes(), loc.tobytes()))
            return seq, model.counts.chain_count
        finally:
            sess.close()
            model.close()

    def test_forms_match_schema_and_contract(self):
        r = new_rig(helpers=6)
        lib = bridge.load_lib(DLL)
        with tempfile.TemporaryDirectory() as d:
            raw = {}
            for tag, full, hx in (("compact", False, False), ("full", True, False), ("hex", False, True)):
                path = os.path.join(d, tag + ".miyura")
                n = assets.export(r.cb, r.p, path, full, hx)
                with open(path, "rb") as f:
                    raw[tag] = f.read()
                self.assertEqual(n, len(raw[tag]))
        for tag, data in raw.items():
            self.assertNotIn(b"\r", data)
            doc = json.loads(data)
            self.assertFalse(D.schema_errors(doc, SCHEMA3), tag)
            self.assertEqual(doc["schema"], "miyura.asset/3")
            self.assertEqual("model" in doc, tag == "full")
            rep = assets.inspect(lib, data)
            self.assertTrue(rep["loadable"], rep)
            self.assertEqual(rep["form"], "full" if tag == "full" else "compact")
        recipe = json.loads(raw["compact"])["editor"]["miyura_rig"]
        self.assertFalse([b["name"] for b in recipe["bones"] if b["name"].startswith("helper_")], "unused helper bones in the recipe")
        self.assertLess(len(raw["compact"]), len(raw["full"]))
        self.assertIn(b'"hex_f32"', raw["hex"])
        self.assertAlmostEqual(recipe["nominal_frame_dt"], 1 / 24, places=7)  # the scene frame rate (24 fps in the mock)

    def test_column_overrides_match_the_schema(self):
        """A skirt so narrow that some columns start inside the thighs: only those columns carry collider overrides."""
        r = new_rig(skirt_r=0.12)
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "snug.miyura")
            assets.export(r.cb, r.p, path, True, False)
            with open(path, "rb") as f:
                data = f.read()
        doc = json.loads(data)
        sheets = doc["model"]["sheets"]
        cols = {o["column"] for s in sheets for o in s["collider_overrides"] if "column" in o}
        self.assertTrue(cols, "no per-column override: the case does not test anything")
        self.assertFalse(D.schema_errors(doc, SCHEMA3))
        self.assertTrue(assets.inspect(bridge.load_lib(DLL), data)["loadable"])
        # a column belongs to sheets only, and it is a count
        o = next(o for s in sheets for o in s["collider_overrides"] if "column" in o)
        doc["model"]["chains"][0]["collider_overrides"] = [dict(o)]
        self.assertTrue(any("unexpected key column" in e for e in D.schema_errors(doc, SCHEMA3)))
        doc["model"]["chains"][0]["collider_overrides"] = []
        o["column"] = -1
        self.assertTrue(D.schema_errors(doc, SCHEMA3))

    def test_round_trip_is_bit_identical_in_both_forms(self):
        r = new_rig(helpers=6, sway=0.2)
        ref, n_chains = self._run(r)
        self.assertGreater(n_chains, 0)
        with tempfile.TemporaryDirectory() as d:
            for full in (False, True):
                path = os.path.join(d, f"a{int(full)}.miyura")
                assets.export(r.cb, r.p, path, full)
                r.p.asset_on, r.p.asset_path = True, path
                got, _ = self._run(r)
                r.p.asset_on = False
                self.assertEqual(got, ref, "full" if full else "compact")

    def test_asset_bones_must_exist_in_the_armature(self):
        r = new_rig()
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "a.miyura")
            assets.export(r.cb, r.p, path)
            bpy_names = [b.name for b in r.arm.data.bones]
            r.arm.data.bones[bpy_names.index("head")].name = "renamed_head"
            r.p.asset_on, r.p.asset_path = True, path
            lib = bridge.load_lib(DLL)
            with self.assertRaises(bridge.RigError) as cm:
                sampling.make_model(lib, r.arm, r.p)
            self.assertEqual(cm.exception.code, 421)
            self.assertIn("找不到", ui.explain(cm.exception))

    def test_v1_and_foreign_documents_are_refused_with_the_reason(self):
        r = new_rig()
        lib = bridge.load_lib(DLL)
        with tempfile.TemporaryDirectory() as d:
            for name, text in (("v1.miyura", '{"schema":"miyura.asset/1"}'), ("x.miyura", '{"schema":"other"}')):
                path = os.path.join(d, name)
                with open(path, "w", encoding="utf-8") as f:
                    f.write(text)
                r.p.asset_on, r.p.asset_path = True, path
                with self.assertRaises(ValueError) as cm:
                    sampling.make_model(lib, r.arm, r.p)
                self.assertIn("0.1.1" if name == "v1.miyura" else "unknown schema", str(cm.exception))

    def test_capability_probe(self):
        lib = bridge.load_lib(DLL)
        self.assertEqual(lib.limit, "")
        self.assertGreaterEqual(lib.version, bridge.NEED)
        self.assertTrue(lib.has("export_asset") and lib.has("session_create_from_build"))
        self.assertFalse(lib.has("no_such_function"))
        self.assertIn("session_snapshot_load", bridge._V20)  # the 2.0 block ends at the snapshot pass-through
        self.assertNotIn("session_create_ex", bridge._V20)
        ext = bridge.extensions(lib)
        self.assertEqual([e["key"] for e in ext], ["x2", "x5", "x9", "x12"])
        # an older 2.x library keeps the 2.0 functions and names the version the newer ones need
        old = bridge.Lib(lib.cdll, lib.path)
        old.version, old.core_version, old.limit = (2, 0, 2), (1, 0), "needs 2.1.2"
        self.assertTrue(old.has("build_model"))
        self.assertFalse(old.has("export_asset"))
        with self.assertRaises(bridge.AbiMismatch) as cm:
            old.need("export_asset")
        self.assertIn("2.1.2", str(cm.exception))
        self.assertEqual(bridge.extensions(old), [])

    def test_analysis_shows_identity_and_digests(self):
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.analyze")()
        self.assertEqual(op.execute(ctx), {"FINISHED"})
        self.assertRegex(r.p.summary_ident, r"档案 3 · REFERENCE · 扩展 \S+ · 摘要 T [0-9a-f]{8} C [0-9a-f]{8} P [0-9a-f]{8}")


class TestR53Panel(unittest.TestCase):
    """Extension area and declarations by name through the panel operators."""

    @staticmethod
    def _op(idname):
        return next(o for o in ui.OPERATORS if o.bl_idname == idname)()

    def _run(self, r, idname):
        bpy.context.object = r.arm
        return self._op(idname).execute(types.SimpleNamespace(object=r.arm, scene=r.sc))

    @staticmethod
    def _model(r):
        lib = bridge.load_lib(DLL)
        return lib, sampling.build_pipeline(lib, r.arm, r.p)

    def test_extension_modes_fields_and_back_to_automatic(self):
        r = new_rig()
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("扩展 x2+x5", r.p.summary_ident)
        self.assertEqual(r.p.ext_keys, "x2,x5,x9,x12")
        for k in ("ext_x2", "ext_x5"):
            setattr(r.p, k, "off")
            ui._ext_mode_changed(k[4:])(r.p, bpy.context)
        r.p.x2_iters = 4
        ui._ext_field_changed("x2_iters")(r.p, bpy.context)
        self.assertEqual(json.loads(r.p.ext_modes), {"x2": "off", "x5": "off"})
        self.assertEqual(json.loads(r.p.ext_fields), {"x2.iteration_count": 4})
        self.assertTrue(sampling.decl.customized(r.p))
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("扩展 无", r.p.summary_ident)
        self.assertIn("扩展 x2：请求 关 · 生效 否", r.p.details_text)
        lib, m = self._model(r)
        try:
            out, n = (bridge.F * 1)(), bridge.U(0)
            lib.get_extension_param(m.ctx, 2, b"iteration_count", 15, out, 1, bridge.by(n))
            self.assertEqual(out[0], 4.0)
        finally:
            m.close()
        self.assertEqual(self._run(r, "miyura.ext_auto"), {"FINISHED"})
        self.assertFalse(sampling.decl.customized(r.p))
        self.assertEqual((r.p.ext_x2, r.p.x2_iters), ("auto", 0))

    def test_world_up_and_frame_interval_travel_with_the_asset(self):
        r = new_rig()
        r.p.world_up, r.p.nominal_dt = (0.0, 0.0, 1.0), 0.02
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "a.miyura")
            assets.export(r.cb, r.p, path)
            with open(path, encoding="utf-8") as f:
                rec = json.load(f)["editor"]["miyura_rig"]
        self.assertAlmostEqual(rec["nominal_frame_dt"], 0.02, places=6)
        self.assertEqual([round(v, 6) for v in rec["world_up"]], [0.0, 1.0, 0.0])  # Blender +Z in the rig's Y-up frame

    def test_native_objects_pmx_and_vrm_colliders(self):
        r = new_rig()
        head = r.names.index("head")
        ball = test_blender_host.Obj("Ball", "EMPTY")
        ball.empty_display_type, ball.empty_display_size, ball.scale = "SPHERE", 0.09, (1.0, 1.0, 1.0)
        ball.matrix_world = np.eye(4)
        ball.matrix_world[:3, 3] = r.head[head]
        ball.parent, ball.parent_type, ball.parent_bone = r.arm, "BONE", "head"
        floor = test_blender_host.Obj("Floor", "EMPTY")
        floor.empty_display_type, floor.empty_display_size, floor.scale = "SINGLE_ARROW", 1.0, (1.0, 1.0, 1.0)
        bpy.data.objects.extend([ball, floor])
        bpy.context.selected_objects = [ball, floor]
        self.assertEqual(self._run(r, "miyura.add_native_objects"), {"FINISHED"})
        self.assertEqual(r.p.native_objects, "Ball,Floor")
        r.p.native_objects += ",Missing"
        lib, m = self._model(r)
        try:
            cols = lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx)
            kinds = sorted(int(c.source_kind) for c in cols if c.source_kind >= 2)
            self.assertEqual(kinds, [2, 5])
            host = next(c for c in cols if c.source_kind == 2)
            self.assertLess(np.abs(np.asarray(host.point_a) - np.asarray(r.head[head])).max(), 1e-5)
            self.assertAlmostEqual(host.effective_radius, 0.09, places=5)
            self.assertIn("物体 Missing", sampling.DECL_WARN)
        finally:
            m.close()
        self.assertEqual(self._run(r, "miyura.clear_native_objects"), {"FINISHED"})
        # source mode: only fitted colliders
        r.p.native_objects, r.p.collider_source = "Ball", "fit"
        lib, m = self._model(r)
        try:
            self.assertFalse([c for c in lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx) if c.source_kind >= 2])
        finally:
            m.close()
        r.p.native_objects, r.p.collider_source = "", "auto"
        # VRM colliders: glTF nodes (Y-up) matched to the armature by bone heads; a sphere 5 cm above the head
        nodes = [{"name": n, "translation": [h[0], h[2], -h[1]]} for n, h in zip(r.names, r.head)]
        raw = test_blender_vrm.glb({"nodes": nodes, "extensions": {"VRMC_springBone": {
            "springs": [{"name": "t", "joints": [{"node": r.names.index("twintail_R_00")}, {"node": r.names.index("twintail_R_01")}]}],
            "colliders": [{"node": head, "shape": {"sphere": {"offset": [0.0, 0.05, 0.0], "radius": 0.07}}}]}}})
        with tempfile.TemporaryDirectory() as d:
            vp = os.path.join(d, "a.vrm")
            with open(vp, "wb") as f:
                f.write(raw)
            r.p.use_vrm, r.p.vrm_path, r.p.vrm_colliders = True, vp, True
            lib, m = self._model(r)
            try:
                v = [c for c in lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx) if c.source_kind == 4]
                self.assertEqual(len(v), 1)
                want = np.asarray(r.head[head]) + np.array([0.0, 0.0, 0.05])
                self.assertLess(np.abs(np.asarray(v[0].point_a) - want).max(), 1e-4)
                self.assertAlmostEqual(v[0].effective_radius, 0.07, places=4)
            finally:
                m.close()
            r.p.use_vrm = False

    def test_export_in_asset_mode_writes_the_loaded_asset(self):
        # with an asset in use, export writes that asset (re-export of the full form is byte for byte), not a new analysis
        r = new_rig()
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        with tempfile.TemporaryDirectory() as d:
            ex = self._op("miyura.export_asset")
            ex.filepath, ex.full, ex.hex_f32 = os.path.join(d, "a.miyura"), True, False
            self.assertEqual(ex.execute(ctx), {"FINISHED"})
            with open(ex.filepath, "rb") as f:
                first = f.read()
            r.p.asset_on, r.p.asset_path = True, ex.filepath
            r.p.skip_roots = "twintail_L_00"  # an analysis now would differ; the asset does not
            ex2 = self._op("miyura.export_asset")
            ex2.filepath, ex2.full, ex2.hex_f32 = os.path.join(d, "b.miyura"), True, False
            self.assertEqual(ex2.execute(ctx), {"FINISHED"})
            with open(ex2.filepath, "rb") as f:
                self.assertEqual(f.read(), first)
            r.p.asset_on, r.p.skip_roots = False, ""

    def test_rebake_drops_the_curves_of_a_removed_chain(self):
        # a chain taken out between two bakes must not leave its baked curves behind as "original animation"
        r = new_rig()
        bake.run_bake(r.cb, r.p)
        act = r.arm.animation_data.action
        left = [n for n in act["miyura"] if n.startswith("twintail_L")]
        self.assertTrue(left)
        r.p.skip_roots = "twintail_L_00"
        bake.run_bake(r.cb, r.p)
        self.assertFalse(set(left) & set(act["miyura"]))
        paths = {f.data_path for f in bake.fcurve_bag(r.arm, act)}
        self.assertFalse([p for p in paths if any(f'pose.bones["{n}"]' in p for n in left)])
        self.assertTrue([p for p in paths if 'pose.bones["twintail_R_00"]' in p])

    def test_a_removed_group_stays_removed_with_a_preset_override(self):
        # a group with its own preset override, then switched off, kept baking (the override revived it)
        r = new_rig()
        r.p.preset_overrides = json.dumps({"twintail_L_00": "short_hair"})
        r.p.skip_roots = "twintail_L_00"
        bake.run_bake(r.cb, r.p)
        names = set(r.arm.animation_data.action["miyura"])
        self.assertFalse([n for n in names if n.startswith("twintail_L")])
        self.assertTrue([n for n in names if n.startswith("twintail_R")])

    def test_vrm0_collider_offsets_negate_z_only(self):
        # VRM 0.x colliderGroups offsets are Unity-local: (x, y, -z) in the node's glTF axes, X never flipped
        r = new_rig()
        head = r.names.index("head")
        nodes = [{"name": n, "translation": [h[0], h[2], -h[1]]} for n, h in zip(r.names, r.head)]
        raw = test_blender_vrm.glb({"nodes": nodes, "extensions": {"VRM": {"secondaryAnimation": {
            "boneGroups": [{"comment": "t", "bones": [r.names.index("twintail_R_00")], "colliderGroups": [0]}],
            "colliderGroups": [{"node": head, "colliders": [{"offset": {"x": 0.03, "y": 0.05, "z": -0.02}, "radius": 0.07}]}]}}}})
        with tempfile.TemporaryDirectory() as d:
            vp = os.path.join(d, "a.vrm")
            with open(vp, "wb") as f:
                f.write(raw)
            r.p.use_vrm, r.p.vrm_path, r.p.vrm_colliders = True, vp, True
            lib, m = self._model(r)
            try:
                v = [c for c in lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx) if c.source_kind == 4]
                self.assertEqual(len(v), 1)
                # glTF (0.03, 0.05, 0.02) -> Blender (x, -z, y) = (0.03, -0.02, 0.05) from the head
                want = np.asarray(r.head[head]) + np.array([0.03, -0.02, 0.05])
                self.assertLess(np.abs(np.asarray(v[0].point_a) - want).max(), 1e-4)
            finally:
                m.close()
            r.p.use_vrm = False

    def test_pmx_mode_takes_mmd_tools_bodies(self):
        r = new_rig()

        def body(name, bone, kind, shape, size, at, group=0):
            o = test_blender_host.Obj(name, "MESH")
            o.mmd_type = "RIGID_BODY"
            o.mmd_rigid = types.SimpleNamespace(bone=bone, type=kind, shape=shape, collision_group_number=group,
                                                collision_group_mask=[False] * 16, size=size)
            o.matrix_world = np.eye(4)
            o.matrix_world[:3, 3] = at
            return o
        head = r.names.index("head")
        bodies = [body("rb_head", "head", 0, "SPHERE", (0.08, 0.0, 0.0), r.head[head])]
        chain = [n for n in r.names if n.startswith("twintail_R_")]
        for k, n in enumerate(chain):
            bodies.append(body(f"rb_{n}", n, 1, "SPHERE", (0.01, 0.0, 0.0), r.head[r.names.index(n)], 1))
        joints = []
        for a, c in zip(bodies[0:1] + bodies[1:-1], bodies[1:]):
            j = test_blender_host.Obj(f"j_{c.name}", "EMPTY")
            j.mmd_type, j.rigid_body_constraint = "JOINT", types.SimpleNamespace(object1=a, object2=c)
            joints.append(j)
        bpy.data.objects.extend(bodies + joints)
        r.p.use_pmx = True

        def sources():
            lib, m = self._model(r)
            try:
                roots = {m.sk.names[ci.root_bone] for ci in m.chains}
                self.assertTrue(any(x.startswith("twintail_R_") for x in roots))
                self.assertFalse(sampling.DECL_WARN)
                return {c.source_kind for c in lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx)}
            finally:
                m.close()
        # by default the static bodies only anchor the chains and the colliders are fitted to the skin
        self.assertEqual(r.p.collider_source, "auto")
        # Blender saves an enum by number: the three older choices keep theirs, so a saved scene does not switch source
        items = ui.Z["props"]["collider_source"][4]["items"]
        self.assertEqual({i[0]: i[3] for i in items}, {"auto": 3, "mixed": 0, "fit": 1, "native": 2})
        self.assertNotIn(3, sources())
        for mode in ("mixed", "native"):
            r.p.collider_source = mode
            self.assertIn(3, sources(), "the static head body becomes a PMX collider")
        # without a fit there is nothing else to collide with: the static bodies are used after all
        r.p.collider_source, r.p.mesh_fit = "auto", False
        self.assertIn(3, sources())
        r.p.use_pmx, r.p.mesh_fit = False, True

    def test_group_filter_reference_bone_and_x2_declarations(self):
        r = new_rig()
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        g = next(g for g in r.p.groups if not g.is_sheet and "twintail_R_00" in g.roots)
        g.use_zones, g.z_torso, g.z_uarm, g.z_fhand = True, False, False, False
        g.excl_nodes = "1"
        ui._group_decl(g, types.SimpleNamespace(scene=r.sc))
        f = json.loads(r.p.chain_filters)
        self.assertEqual(f["twintail_R_00"], {"z": 1, "n": [1]})
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("链 twintail_R_00：", r.p.details_text)
        line = next(t for t in r.p.details_text.split("\n") if t.startswith("链 twintail_R_00："))
        self.assertIn("分区 头 ", line)
        # a reference bone needs a preset with x5.blend_weight > 0: refused with the reason, the previous list stays
        before = r.p.ref_bones
        res = self._run(r, "miyura.suggest_refs")
        self.assertEqual(res, {"CANCELLED"})
        self.assertEqual(r.p.ref_bones, before)
        doc = json.loads(sampling.presets_text(r.p))
        for pr in doc["presets"]:
            pr.setdefault("extensions", {}).setdefault("x5", {})["blend_weight"] = 0.5
        r.p.presets_json = json.dumps(doc)
        self.assertEqual(self._run(r, "miyura.suggest_refs"), {"FINISHED"})
        self.assertTrue(json.loads(r.p.ref_bones))
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        g = next(g for g in r.p.groups if "twintail_R_00" in g.roots)
        self.assertIn("参考骨 ", g.status)
        # X2: link two selected chains, read back as declared, clear
        for pb in r.arm.pose.bones:
            pb.bone = types.SimpleNamespace(select=pb.name in ("twintail_R_02", "twintail_L_02"))
        self.assertEqual(self._run(r, "miyura.link_selected_x2"), {"FINISHED"})
        self.assertEqual(len(json.loads(r.p.x2_links)), 1)
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertRegex(r.p.details_text, r"X2 twintail_[RL]_00 ↔ twintail_[RL]_00 .*（声明）")
        self.assertEqual(self._run(r, "miyura.clear_x2"), {"FINISHED"})
        self.assertEqual(r.p.x2_links, "")

    def test_collider_switches_details_and_export(self):
        r = new_rig()
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("18 个碰撞体", r.p.summary_text)
        self.assertEqual(self._run(r, "miyura.disable_zone_0"), {"FINISHED"})
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertNotIn("18 个碰撞体", r.p.summary_text)
        self.assertIn("覆盖 ", r.p.details_text)
        self.assertEqual(self._run(r, "miyura.disable_all_colliders"), {"FINISHED"})
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("0 个碰撞体", r.p.summary_text)
        self.assertEqual(self._run(r, "miyura.restore_all_colliders"), {"FINISHED"})
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        self.assertIn("18 个碰撞体", r.p.summary_text)
        with tempfile.TemporaryDirectory() as d:
            r.p.diag_file = os.path.join(d, "diag.txt")
            self.assertEqual(self._run(r, "miyura.export_diag"), {"FINISHED"})
            with open(r.p.diag_file, encoding="utf-8") as f:
                txt = f.read()
            with open(os.path.join(d, "diag.report.json"), encoding="utf-8") as f:
                rep = json.load(f)
        self.assertIn("识别：命名规则", txt)
        self.assertEqual(rep["format"], "miyura.report/1")

    def test_every_new_section_draws(self):
        r = new_rig()
        self.assertEqual(self._run(r, "miyura.analyze"), {"FINISHED"})
        r.p.pro_mode = r.p.show_ext = r.p.show_native = r.p.show_details = r.p.show_colliders = r.p.show_flow = True
        r.p.use_vrm = r.p.move_cancel_on = True
        bpy.context.object = r.arm
        lay = H.Layout()
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc, object=r.arm))
        for prop in ("ext_x2", "ext_x12", "x2_iters", "nominal_dt", "collider_source", "use_pmx", "vrm_colliders", "native_objects",
                     "world_up", "diag_file", "pause_sim", "warmup_now_steps", "move_cancel", "collect_stats"):
            self.assertIn(prop, lay.root.props)
        for op in ("miyura.suggest_x2", "miyura.link_selected_x2", "miyura.suggest_refs", "miyura.ext_auto", "miyura.add_native_objects",
                   "miyura.details", "miyura.export_diag", "miyura.warmup_now", "miyura.save_state", "miyura.restore_state",
                   "miyura.disable_all_colliders", "miyura.disable_zone_0", "miyura.ref_active_bone"):
            self.assertIn(op, lay.root.ops)
        r.p.use_vrm = r.p.move_cancel_on = False

    def test_preview_controls_state_and_statistics(self):
        r = new_rig(sway=0.2)
        bpy.context.object = r.arm
        r.p.collect_stats = True
        self.assertEqual(self._run(r, "miyura.preview"), {"FINISHED"})
        try:
            for f in range(1, 6):
                r.sc.frame_set(f)
                preview._step_frame(r.sc)
            st = preview.last_stats()
            self.assertTrue(st and st["steps"] > 0 and st["residual"] > 0)
            self.assertIn("残差", sampling.stats_text(st))
            self.assertEqual(self._run(r, "miyura.save_state"), {"FINISHED"})
            pose_saved = r.quats.copy()  # the preview writes its rotations into the pose bones: restore those too
            r.sc.frame_set(6)
            preview._step_frame(r.sc)
            q6 = r.quats.copy()
            self.assertEqual(self._run(r, "miyura.restore_state"), {"FINISHED"})
            r.quats[:] = pose_saved
            r.sc.frame_set(6)  # restore_state put the saved frame (5) back: frame 6 continues without a reset
            preview._step_frame(r.sc)
            self.assertTrue(np.array_equal(r.quats, q6), "restored state replays frame 6")
            # pause holds the physics state: two paused frames give the same rows
            r.p.pause_sim = True
            r.sc.frame_set(7)
            preview._step_frame(r.sc)
            q7 = r.quats.copy()
            r.sc.frame_set(8)
            preview._step_frame(r.sc)
            self.assertTrue(np.array_equal(r.quats, q7))
            r.p.pause_sim = False
            self.assertEqual(self._run(r, "miyura.warmup_now"), {"FINISHED"})
            self.assertEqual(preview._S.get("warmups"), 1)
        finally:
            preview.stop_preview()
        self.assertEqual(self._run(r, "miyura.warmup_now"), {"CANCELLED"})
        res = bake.run_bake(r.cb, r.p)
        self.assertTrue(res["stats"] and res["stats"]["steps"] > 0)
        r.p.collect_stats = False


class TestLegacy011(unittest.TestCase):
    """0.1.1 scene data is detected on load, shown, and migrated only on request; the originals stay on the scene."""

    def test_detect_then_migrate_presets_settings_and_report_the_asset(self):
        r = new_rig()
        data = os.path.join(ROOT, "tests", "data", "v011")
        with open(os.path.join(data, "default_presets_v1.json"), encoding="utf-8") as f:
            v1 = f.read()
        r.p.presets_json = v1
        adv = {"ext": {"x5": 0, "x3": 1}, "ref": {"twintail_R_00": "head"}, "x2": [["twintail_R_00", "twintail_L_00", 1, 3, 0.8, 1.2], [0, 1, 1, 1, 1, 1.1]],
               "flt": {"ribbon_R_00": [1, 2]}, "grab": [["hand_L", "x", 1, 0, 0]], "up": [0, 0, 1]}

        class Text:
            def __init__(self, name, body):
                self.name, self.body = name, body

            def as_string(self):
                return self.body

        class Texts(dict):
            def get(self, k, d=None):
                return next((t for t in self.values() if t.name == k), d)
        bpy.data.texts = Texts(a=Text("miyura_adv", json.dumps(adv)))
        r.p.asset_on, r.p.asset_path = False, os.path.join(data, "minimal.miyura")
        bpy.data.scenes = [r.sc]
        try:
            ui._after_load()
            self.assertEqual(r.p.legacy_found, "v1 预设, 0.1.1 高级设置文本, v1 资产")
            bpy.context.object = r.arm
            op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.migrate_legacy")()
            self.assertEqual(op.execute(types.SimpleNamespace(object=r.arm, scene=r.sc)), {"FINISHED"})
            self.assertEqual(json.loads(r.p.presets_json)["schema_version"], 2)
            self.assertEqual(r.p["legacy_presets_json"], v1)
            self.assertEqual(json.loads(r.p.ext_modes or "{}"), {})
            self.assertEqual(json.loads(r.p.chain_filters), {"ribbon_R_00": {"z": 0xF | ((~2 & 0xFFFF) << 4)}})
            self.assertEqual(json.loads(r.p.ref_bones), {"twintail_R_00": "head"})
            self.assertEqual(len(json.loads(r.p.x2_links)), 1)
            d = r.p.details_text
            for t in ("迁移 long_hair stiffness：近似", "迁移 flt ribbon_R_00：近似", "迁移 grab：无法保义", "迁移 ext：无法保义",
                      "迁移 x2：无法保义：0.1.1 按链序号给出", "迁移 资产：失败"):
                self.assertIn(t, d)
            self.assertEqual(bpy.data.texts.get("miyura_adv_0.1.1").name, "miyura_adv_0.1.1")
            self.assertEqual(r.p.legacy_found, "v1 资产")  # the asset has no binding: it stays, the panel keeps saying so
            r.p.asset_path = ""
            r.p.x2_links = ""  # the declared X2 link needs the default presets' skirt group to apply; not this test's subject
            r.p.chain_filters = ""  # the default rules have no ribbon chain on this rig
            r.p.ref_bones = ""  # the migrated presets keep x5.blend_weight 0, so a reference bone is refused by design
            self.assertEqual(next(o for o in ui.OPERATORS if o.bl_idname == "miyura.analyze")().execute(
                types.SimpleNamespace(object=r.arm, scene=r.sc)), {"FINISHED"})
        finally:
            del bpy.data.texts
            del bpy.data.scenes


class TestOddInputs(unittest.TestCase):
    def test_odd_bone_names_survive_the_whole_pipeline(self):
        odd = lambda n: f'髪 "{n}"\\ x.001 ' + "é" * 3  # noqa: E731  (quotes, backslash, spaces, non-ASCII)
        r = new_rig(rename=odd, sway=0.2)
        res = simulate(r, 10, r._pose, want_mesh=False)
        self.assertTrue(res["finite"])
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "odd.miyura")
            assets.export(r.cb, r.p, path)
            with open(path, "rb") as f:
                doc = json.loads(f.read().decode("utf-8"))
            self.assertFalse(D.schema_errors(doc, SCHEMA3))
            self.assertTrue(any('"' in b["name"] and "\\" in b["name"] for b in doc["editor"]["miyura_rig"]["bones"]))
            r.p.asset_on, r.p.asset_path = True, path
            lib = bridge.load_lib(DLL)
            model = sampling.make_model(lib, r.arm, r.p)
            model.close()

    def test_topology_mode_ignores_names(self):
        seen = {}  # deterministic and collision free: the order of first appearance numbers the new names

        def anon(n):
            return "x%03d" % seen.setdefault(n, len(seen)) + n[-1:]

        r = new_rig(rename=anon)
        r.p.strip_names = True
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            self.assertGreater(model.counts.chain_count, 0)
        finally:
            model.close()

    def test_a_pmx_tip_mark_on_a_skinned_last_bone_does_not_take_it_out_of_its_strand(self):
        """mmd_tools marks a bone without a display target as a tip. Where the author left out the weightless end bone, that is
        the last skinned bone: one of two equal strands was a bone shorter than the other, a strand of two bones did not swing."""
        def driven(tips, bare=()):
            r = new_rig()
            off = {r.bone(n) for n in bare}
            v = r.mesh.data.vertices
            keep = [i for i, x in enumerate(v) if x.groups[0].group not in off]
            r.mesh.data = types.SimpleNamespace(vertices=H.Verts(v.co[keep], [v[i].groups for i in keep]))
            for n in tips:
                r.pbs[r.bone(n)].mmd_bone = types.SimpleNamespace(is_tip=True)
            lib = bridge.load_lib(DLL)
            m = sampling.make_model(lib, r.arm, r.p)
            sess = sampling.Session(lib, m, r.p)
            out = {r.names[int(i)] for i in sess.rows if r.names[int(i)].startswith("twintail_")}
            sess.close()
            m.close()
            return out
        every = driven(())
        last = max(n for n in every if n.startswith("twintail_L"))
        self.assertEqual(driven((last,)), every)
        # a tip without skin stays the end of its strand, and so does one inside a strand: the root bone of a hair accessory
        self.assertEqual(driven((last,), bare=(last,)), every - {last})
        first = min(n for n in every if n.startswith("twintail_L"))
        self.assertNotIn(first, driven((first,)))

    def test_no_skin_no_chains_and_unmapped_groups_do_not_crash(self):
        lib = bridge.load_lib(DLL)
        r = new_rig(skin=False)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        model.close()
        r = new_rig()
        r.mesh.vertex_groups[0].name = "not_a_bone"  # a group without a bone must be ignored, not fatal
        model = sampling.build_pipeline(lib, r.arm, r.p)
        model.close()

    def test_arm_swept_puffy_skirt_does_not_penetrate(self):
        r = new_rig(skirt_r=0.28)
        n = 40

        def pose(f):
            a = math.sin(f / (n - 1) * math.pi) * 1.45
            m, m2 = r.swing("upper_arm_L", (0, 1, 0), a), r.swing("upper_arm_R", (0, 1, 0), -a)
            for i in r.subtree("upper_arm_R"):
                m[i] = m2[i]
            r.mats[:] = m
        res = simulate(r, n, pose, zones=(4, 8))
        self.assertTrue(res["finite"])
        self.assertGreater(res["clear"], -0.002, f"warp edges entered the arm capsules by {-res['clear'] * 1000:.1f} mm")

    def test_high_leg_lift_does_not_blow_up(self):
        r = new_rig()
        n = 40
        pose = lambda f: r.mats.__setitem__(slice(None), r.swing("upper_leg_L", (1, 0, 0), -math.sin(f / (n - 1) * math.pi) * 1.5))  # noqa: E731
        res = simulate(r, n, pose)
        self.assertTrue(res["finite"])
        self.assertLess(res["away"], 0.6, "the skirt flew away from the body")
        # The columns are too short to go over a level thigh. They used to stretch to 2.7 times their length instead.
        self.assertLess(res["stretch"], 1.03)
        self.assertGreater(res["clear"], 0.010)  # 12 mm

    def test_a_squat_does_not_pull_the_skirt_into_the_thighs(self):
        """Both thighs a little above the level: the columns are too short to go around, and the length limit, which has the last
        word, pulled them 12 mm inside. On a limb it now leaves an edge up to 12 % longer."""
        ease = lambda x: min(max(x, 0.0), 1.0) ** 2 * (3.0 - 2.0 * min(max(x, 0.0), 1.0))  # noqa: E731
        for side in (1, -1):
            r = new_rig()

            def pose(f, r=r, side=side):
                a = -side * math.radians(95) * ease((f - 5) / 12)
                both, other = r.swing("upper_leg_L", (1, 0, 0), a), r.swing("upper_leg_R", (1, 0, 0), a)
                for i in r.subtree("upper_leg_R"):
                    both[i] = other[i]
                r.mats[:] = both
            res = simulate(r, 50, pose)
            self.assertTrue(res["finite"])
            self.assertLess(res["away"], 0.6)
            self.assertLess(res["stretch"], 1.121)
            self.assertGreater(res["clear"], -0.008)  # -7.3 mm, on the other side 11.5

    def test_a_kick_over_the_waistband_does_not_leave_the_skirt_between_the_legs(self):
        """The leg goes out over the front of the skirt. On its way down it used to push the skirt before it, and in 23 of 30 kicks
        the skirt stayed on the wrong side of the leg: 2 to 9 mm of clearance at the end instead of the 13.6 it hangs with."""
        ease = lambda x: min(max(x, 0.0), 1.0) ** 2 * (3.0 - 2.0 * min(max(x, 0.0), 1.0))  # noqa: E731
        for top, up, down in ((100, 6, 7), (130, 6, 7), (140, 8, 12)):
            r = new_rig()
            lift = lambda f: math.radians(top) * ease((f - 7) / up) * (1.0 - ease((f - 19) / down))  # noqa: E731
            pose = lambda f: r.mats.__setitem__(slice(None), r.swing("upper_leg_L", (1, 0, 0), -lift(f)))  # noqa: E731
            res = simulate(r, 60, pose)
            self.assertTrue(res["finite"])
            self.assertLess(res["away"], 0.6)
            self.assertGreater(res["clear_last"], 0.0125, f"{top} degrees")

    def test_initial_snug_skirt_is_pushed_out_gently(self):
        r = new_rig(skirt_r=0.12)  # skirt roots start inside the hip capsule
        res = simulate(r, 24, lambda f: None)
        self.assertTrue(res["finite"])
        self.assertLess(res["away"], 0.15, "initial push-out must not fling the cloth away")
        # frame 0 already ends pushed out; the ring then settles and stays there. The columns that start buried are not collided, and
        # since the weft no longer pushes them out they hang 5.3 mm deeper than at frame 0 (1 mm while it did); the same after 150 frames.
        self.assertGreaterEqual(res["clear_last"], res["clear_first"] - 6.0e-3, "penetration must not grow")
        self.assertGreater(res["clear_last"], -0.032)  # 30.5 mm deep with 8 mm of thickness

    def test_ground_holds_every_cloth_particle_up(self):
        r = new_rig()
        r.p.ground_plane, r.p.ground_z = True, 0.70  # 14 cm above the free hem
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            for f in range(60):
                r.sc.frame_set(f)
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                sess.step(sampling.step_options(r.p, f, 1 / 60, f == 0), sess.world)
                if f >= 30:
                    low = min(p.pos[2] for p in read_mesh(lib, sess)[0] if p.grid_row > 0) - r.p.ground_z
                    # the ground margin plus the cloth thickness of the skirt preset
                    self.assertGreater(low, r.p.ground_margin + 0.008 - 1e-4, f"frame {f}")
        finally:
            sess.close()
            model.close()


class TestInteractivePanelAndSplitPelvis(unittest.TestCase):
    def test_a_bone_name_may_start_with_a_space(self):
        """Some PMX models name bones " hair_1"; switching their group off did nothing."""
        r = new_rig(rename=lambda n: " " + n if n.startswith("twintail_R_") else n)
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        root = " twintail_R_00"

        def skip_reason():
            lib = bridge.load_lib(DLL)
            m = sampling.build_pipeline(lib, r.arm, r.p)
            try:
                return next(c for c in m.chains if m.sk.names[c.root_bone] == root).skip_reason
            finally:
                m.close()
        self.assertEqual(ui.OPERATORS[0]().execute(ctx), {"FINISHED"})
        g = next(g for g in r.p.groups if root in sampling.bone_names(g.roots))
        self.assertEqual(skip_reason(), 0)
        g.enabled = False
        self.assertIn(root, sampling.bone_names(r.p.skip_roots))
        self.assertEqual(skip_reason(), 5, "removed by the user")
        self.assertEqual(ui.OPERATORS[0]().execute(ctx), {"FINISHED"})
        g = next(g for g in r.p.groups if root in sampling.bone_names(g.roots))
        self.assertFalse(g.enabled)
        g.enabled = True
        self.assertEqual(skip_reason(), 0)
        # typed lists may still have a space after the comma
        r.p.skip_roots = "twintail_L_00, " + root.strip() + ", " + root
        self.assertEqual(sampling.bone_names(r.p.skip_roots, {"twintail_L_00": 0, root: 1}), ["twintail_L_00", root, root.strip()])

    def test_analyze_populates_persistent_summary_and_interactive_groups(self):
        r = new_rig()
        bpy.context.object = r.arm
        op = ui.OPERATORS[0]()
        self.assertEqual(op.execute(types.SimpleNamespace(object=r.arm, scene=r.sc)), {"FINISHED"})
        self.assertIn("18 个碰撞体", r.p.summary_text)
        self.assertIn("头 1", r.p.summary_zones)
        # rig warnings (A4) are counted in the summary and listed in the details table
        n_warn = sum(1 for t in r.p.details_text.split("\n") if t.startswith("告警"))
        self.assertEqual(r.p.summary_warn, ui.Z["msg"]["warn_count"].format(n=n_warn) if n_warn else "")
        self.assertTrue(r.p.summary_diag)
        self.assertIn("识别：命名规则", r.p.summary_detect)
        self.assertGreaterEqual(len(r.p.groups), 3)
        self.assertTrue(any(g.is_sheet and "布片闭环" in g.info and "全四区" in g.info for g in r.p.groups))
        # Toggling enabled / collision updates skip_roots / no_collision
        g0 = next(g for g in r.p.groups if not g.is_sheet)
        g0.enabled = False
        self.assertTrue(set(sampling.names_of(g0.roots)) <= set(sampling.names_of(r.p.skip_roots)))
        g0.enabled = True
        self.assertEqual(sampling.names_of(r.p.skip_roots), [])
        g0.collision = False
        self.assertTrue(set(sampling.names_of(g0.roots)) <= set(sampling.names_of(r.p.no_collision)))
        g0.collision = True
        self.assertEqual(sampling.names_of(r.p.no_collision), [])
        # Highlight switch registers/unregisters draw handler with zero library diagnostic calls
        H.SpaceView3D.handlers.clear()
        with CallLog() as log:
            r.p.highlight_group = True
            self.assertEqual(len(H.SpaceView3D.handlers), 1)
            r.p.highlight_group = False
            self.assertEqual(H.SpaceView3D.handlers, [])
        self.assertEqual(DIAG_CALLS & set(log.names), set())

    def test_preset_editor_and_group_override_round_trip(self):
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        self.assertEqual(ui.OPERATORS[0]().execute(ctx), {"FINISHED"})
        r.p.edit_preset = "skirt"
        r.p.fabric, r.p.ed_iters, r.p.ed_anti_curl = "denim_wool", 6, True
        apply_op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.apply_preset_edit")()
        self.assertEqual(apply_op.execute(ctx), {"FINISHED"})
        doc = json.loads(r.p.presets_json)
        sk = next(pr for pr in doc["presets"] if pr["name"] == "skirt")
        self.assertEqual((sk["fabric_tier"], sk["sheet"]["xpbd_iterations"], sk["sheet"]["edge_anti_curl"]), ("denim_wool", 6, True))
        # Build flag disable_sheets turns the cloth sheet into plain chains
        r.p.disable_sheets = True
        lib = bridge.load_lib(DLL)
        m = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            self.assertEqual(m.counts.sheet_count, 0)
            self.assertGreaterEqual(m.counts.chain_count, 16)
        finally:
            m.close()
        r.p.disable_sheets = False
        # Live edit: chain sliders write straight into the working preset document (no apply / re-analysis);
        # the damping-ratio slider drives lambda = 2 zeta omega.
        r.p.edit_preset = "long_hair"
        r.p.ed_stiff, r.p.ed_zeta = 10.0, 0.9
        r.p.ed_smul_root, r.p.ed_cone, r.p.ed_lin = 1.5, 0.6, 0.5
        lh = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "long_hair")
        self.assertAlmostEqual(lh["chain"]["damping_rate"], 18.0, places=3)
        self.assertEqual(lh["nodes"]["stiffness_mul"]["keys"][0], [0, 1.5])
        self.assertEqual(lh["nodes"]["damping_mul"], lh["nodes"]["stiffness_mul"])
        self.assertAlmostEqual(lh["nodes"]["cone_limit_rad"], 0.6, places=4)
        self.assertAlmostEqual(lh["chain"]["root_linear_inertia_scale"], 0.5, places=4)
        m = sampling.build_pipeline(lib, r.arm, r.p)  # the edited document still passes the strict Schema v2 loader
        m.close()
        # Assign ribbon preset to a non-sheet chain group
        r.p.group_index = next(i for i, g in enumerate(r.p.groups) if not g.is_sheet)
        r.p.edit_preset = "ribbon"
        assign_op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.assign_group_preset")()
        self.assertEqual(assign_op.execute(ctx), {"FINISHED"})
        self.assertIn("ribbon", r.p.preset_overrides)
        reset_op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.reset_presets")()
        self.assertEqual(reset_op.execute(ctx), {"FINISHED"})
        self.assertEqual((r.p.presets_json, r.p.preset_overrides), ("", ""))

    def test_simple_mode_sliders_share_the_preset_document(self):
        # D5b: period 0.18-1.2 s log -> omega = 2 pi / T; zeta 0.5-1.0 -> lambda = 2 zeta omega;
        # floaty = gravity 1.0 -> 0.4 linked with root linear inertia 0.5 -> 1.0; swing cap 0.5 / 0.7 / 1.0 rad, softness 0.6
        r = new_rig()
        bpy.context.object = r.arm
        self.assertFalse(r.p.pro_mode)
        r.p.edit_preset = "long_hair"
        r.p.s_soft, r.p.s_settle, r.p.s_float, r.p.s_swing = 0.0, 1.0, 1.0, "large"
        ch = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "long_hair")
        w = 2.0 * math.pi / 0.18
        self.assertAlmostEqual(ch["chain"]["stiffness_rate"], w, places=3)
        self.assertAlmostEqual(ch["chain"]["damping_rate"], 2.0 * w, places=2)
        self.assertAlmostEqual(ch["chain"]["gravity_scale"], 0.4, places=4)
        self.assertAlmostEqual(ch["chain"]["root_linear_inertia_scale"], 1.0, places=4)
        self.assertAlmostEqual(ch["nodes"]["cone_limit_rad"], 1.0, places=4)
        self.assertAlmostEqual(ch["chain"]["angle_limit_softness"], 0.6, places=4)
        self.assertEqual(r.p.simple_custom, "")
        r.p.s_soft = 1.0  # T = 1.2 s at the soft end, log midpoint at sqrt(0.18 * 1.2)
        self.assertAlmostEqual(r.p.ed_stiff, 2.0 * math.pi / 1.2, places=3)
        r.p.s_soft = 0.5
        self.assertAlmostEqual(r.p.ed_stiff, 2.0 * math.pi / math.sqrt(0.18 * 1.2), places=3)
        # Pro mode edits the same document; a field off the simple-mode manifold marks its slider customised
        r.p.pro_mode = True
        r.p.ed_grav = 0.7
        self.assertIn("s_float", sampling.names_of(r.p.simple_custom))
        r.p.ed_cone = 0.85
        self.assertIn("s_swing", sampling.names_of(r.p.simple_custom))
        r.p.pro_mode = False
        lay = H.Layout()
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        self.assertIn("已自定义", lay.root.labels)
        # Moving the simple slider takes the field back onto the manifold
        r.p.s_float = 0.0
        self.assertNotIn("s_float", sampling.names_of(r.p.simple_custom))
        self.assertAlmostEqual(r.p.ed_lin, 0.5, places=4)
        lib = bridge.load_lib(DLL)
        m = sampling.build_pipeline(lib, r.arm, r.p)  # still a strict Schema v2 document
        m.close()

    def test_group_override_and_preset_file_round_trip(self):
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        op = lambda idn: next(o for o in ui.OPERATORS if o.bl_idname == idn)()  # noqa: E731
        self.assertEqual(op("miyura.analyze").execute(ctx), {"FINISHED"})
        gi = next(i for i, g in enumerate(r.p.groups) if not g.is_sheet)
        r.p.group_index = gi
        base, roots = r.p.groups[gi].preset, sampling.names_of(r.p.groups[gi].roots)
        self.assertEqual(op("miyura.override_group").execute(ctx), {"FINISHED"})
        clone = f"{base}@{roots[0]}"
        self.assertEqual(r.p.edit_preset, clone)
        self.assertEqual(r.p.groups[r.p.group_index].preset, clone)
        self.assertTrue(all(json.loads(r.p.preset_overrides)[x] == clone for x in roots))
        lay = H.Layout()
        ui.MIYURA_UL_groups().draw_item(None, lay, r.p, r.p.groups[r.p.group_index], 0, None, "")
        self.assertIn("已覆盖", lay.root.labels)
        # Editing the clone leaves the shared preset alone
        before = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == base)
        r.p.pro_mode = True
        r.p.ed_grav = 0.55
        doc = json.loads(r.p.presets_json)
        self.assertAlmostEqual(next(pr for pr in doc["presets"] if pr["name"] == clone)["chain"]["gravity_scale"], 0.55, places=4)
        self.assertEqual(next(pr for pr in doc["presets"] if pr["name"] == base), before)
        lay = H.Layout()
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        self.assertIn("miyura.restore_group", lay.root.ops)
        self.assertTrue(any(t.startswith("周期 ") for t in lay.root.labels))
        self.assertNotIn("presets_json", lay.root.props)
        # Export -> import round trip through the strict Schema v2 loader
        with tempfile.TemporaryDirectory() as d:
            ex = op("miyura.export_presets")
            ex.filepath = os.path.join(d, "p.json")
            self.assertEqual(ex.execute(ctx), {"FINISHED"})
            saved, ov = r.p.presets_json, r.p.preset_overrides
            r.p.presets_json = ""
            im = op("miyura.import_presets")
            im.filepath = ex.filepath
            self.assertEqual(im.execute(ctx), {"FINISHED"})
            self.assertEqual(json.loads(r.p.presets_json), json.loads(saved))
            self.assertEqual(r.p.preset_overrides, ov)
            bad = json.loads(saved)
            bad["presets"][0]["chain"]["stifness_rate"] = 1.0  # unknown field: rejected, document untouched
            with open(os.path.join(d, "bad.json"), "w", encoding="utf-8") as f:
                json.dump(bad, f)
            im = op("miyura.import_presets")
            im.filepath = os.path.join(d, "bad.json")
            self.assertEqual(im.execute(ctx), {"CANCELLED"})
            self.assertEqual(r.p.presets_json, saved)
        # Restore: the group follows the shared preset again and the clone is gone
        self.assertEqual(op("miyura.restore_group").execute(ctx), {"FINISHED"})
        self.assertEqual(r.p.edit_preset, base)
        self.assertNotIn(clone, r.p.presets_json)
        self.assertEqual(r.p.preset_overrides, "")
        self.assertTrue(any(g.preset == base for g in r.p.groups))

    def test_curve_keys_asymmetric_cone_and_sheet_compliance(self):
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        r.p.pro_mode = True
        r.p.edit_preset = "long_hair"
        r.p.ed_curve_n = 4
        r.p.ed_smul_root, r.p.ed_smul_mid, r.p.ed_smul_tip = 2.5, [1.8, 1.3, 1.0], 1.0
        r.p.ed_cone_asym = True
        r.p.ed_cone4 = [0.9, 0.5, 0.7, 0.6]
        nd = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "long_hair")["nodes"]
        self.assertEqual(nd["stiffness_mul"]["keys"], [[0, 2.5], [0.3333, 1.8], [0.6667, 1.3], [1, 1.0]])
        self.assertEqual(nd["damping_mul"], nd["stiffness_mul"])
        self.assertEqual(nd["cone_limit_rad"], [0.9, 0.5, 0.7, 0.6])
        r.p.edit_preset = "skirt"  # reload round trip
        r.p.edit_preset = "long_hair"
        self.assertEqual((r.p.ed_curve_n, r.p.ed_cone_asym), (4, True))
        self.assertAlmostEqual(r.p.ed_smul_mid[1], 1.3, places=4)
        # Sheet compliances: tier values are not written; an edited one is, and survives a tier change while the rest follow
        r.p.edit_preset = "skirt"
        tier = ui.tier_compliance(r.p, r.p.fabric)
        self.assertEqual([r.p.ed_warp, r.p.ed_weft, r.p.ed_shear, r.p.ed_bend], list(tier))
        r.p.ed_iters = 5
        sh = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "skirt")["sheet"]
        self.assertFalse(any(k.endswith("_compliance") for k in sh))
        r.p.ed_bend = 0.004
        r.p.fabric = "denim_wool"
        sh = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "skirt")["sheet"]
        self.assertEqual([k for k in sh if k.endswith("_compliance")], ["bend_compliance"])
        self.assertAlmostEqual(r.p.ed_warp, ui.tier_compliance(r.p, "denim_wool")[0], places=9)
        lib = bridge.load_lib(DLL)
        self.assertEqual(ui.validate_presets(lib, r.p.presets_json), 11)  # the edited document passes the strict loader
        op = next(o for o in ui.OPERATORS if o.bl_idname == "miyura.load_tier_compliance")()
        self.assertEqual(op.execute(ctx), {"FINISHED"})
        sh = next(pr for pr in json.loads(r.p.presets_json)["presets"] if pr["name"] == "skirt")["sheet"]
        self.assertFalse(any(k.endswith("_compliance") for k in sh))
        lay = H.Layout()
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        self.assertIn("ed_bend", lay.root.props)
        self.assertIn("miyura.load_tier_compliance", lay.root.ops)

    def test_collider_overrides_persist_round_trip_and_restore(self):
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        op = lambda idn: next(o for o in ui.OPERATORS if o.bl_idname == idn)()  # noqa: E731
        self.assertEqual(op("miyura.analyze").execute(ctx), {"FINISHED"})
        n0 = len(r.p.colliders)
        self.assertEqual(n0, 18)
        a, d = r.p.colliders[0], r.p.colliders[5]
        key_a, key_d = (a.bone_a, a.bone_b, a.zone), (d.bone_a, d.bone_b, d.zone)
        a.use_r = True
        a.r = 0.0777
        d.enabled = False
        ov = sampling.collider_overrides(r.p)
        self.assertEqual(len(ov), 2)
        # Re-analysis: the override list is applied by the rig, the disabled collider stays listed for re-enabling
        self.assertEqual(op("miyura.analyze").execute(ctx), {"FINISHED"})
        self.assertIn("17 个碰撞体", r.p.summary_text)
        self.assertEqual(len(r.p.colliders), 18)
        rows = {(c.bone_a, c.bone_b, c.zone): c for c in r.p.colliders}
        self.assertTrue(rows[key_a].use_r)
        self.assertAlmostEqual(rows[key_a].fit, 0.0777, places=5)
        self.assertFalse(rows[key_d].enabled)
        lib = bridge.load_lib(DLL)
        m = sampling.build_pipeline(lib, r.arm, r.p)
        try:
            diag = lib.rows("get_diag_colliders", bridge.DiagCollider, m.ctx)
            nm = lambda c: (m.sk.names[c.bone_a], m.sk.names[c.bone_b] if c.bone_b >= 0 else "", c.zone_layer_mask)  # noqa: E731
            hit = [c for c in diag if nm(c) == key_a]
            self.assertEqual(len(hit), 1)
            self.assertAlmostEqual(hit[0].effective_radius, 0.0777 + hit[0].inflation_margin, places=5)
            self.assertTrue(hit[0].flags & 8)
            self.assertFalse(any(nm(c) == key_d for c in diag))
        finally:
            m.close()
        # .miyura export carries the effective colliders: the asset model matches the overridden one
        with tempfile.TemporaryDirectory() as tmp:
            ex = op("miyura.export_asset")
            ex.filepath, ex.full, ex.hex_f32 = os.path.join(tmp, "a.miyura"), False, False
            self.assertEqual(ex.execute(ctx), {"FINISHED"})
            r.p.asset_on, r.p.asset_path = True, ex.filepath
            m2 = sampling.make_model(lib, r.arm, r.p)
            r.p.asset_on = False
            try:
                diag2 = lib.rows("get_diag_colliders", bridge.DiagCollider, m2.ctx)
                self.assertEqual(len(diag2), 17)
                hit2 = [c for c in diag2 if (m2.sk.names[c.bone_a], m2.sk.names[c.bone_b] if c.bone_b >= 0 else "", c.zone_layer_mask) == key_a]
                self.assertEqual(len(hit2), 1)
                self.assertEqual(hit2[0].effective_radius, hit[0].effective_radius)
            finally:
                m2.close()
        lay = H.Layout()
        r.p.pro_mode = True
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        self.assertIn("colliders", lay.root.props)
        self.assertIn("miyura.restore_collider", lay.root.ops)
        # Restore one, then all
        r.p.collider_index = next(i for i, c in enumerate(r.p.colliders) if (c.bone_a, c.bone_b, c.zone) == key_d)
        self.assertEqual(op("miyura.restore_collider").execute(ctx), {"FINISHED"})
        self.assertEqual(len(sampling.collider_overrides(r.p)), 1)
        self.assertIn("18 个碰撞体", r.p.summary_text)
        self.assertEqual(op("miyura.restore_all_colliders").execute(ctx), {"FINISHED"})
        self.assertEqual(r.p.collider_overrides, "")
        self.assertFalse(any(c.use_r or c.use_m or not c.enabled for c in r.p.colliders))

    def test_native_collider_layers_stay_out_of_the_override_table(self):
        # PMX rigid bodies report layer bits outside the four body zones; the rig refuses overrides for them (status 3
        # without an error record), which used to stop every later analysis. They are neither listed nor applied.
        self.assertTrue(all(sampling.overridable(1 << k) for k in range(4)))
        self.assertFalse(any(sampling.overridable(z) for z in (0, 3, 0x10, 0x30, 0x1F)))
        r = new_rig()
        bpy.context.object = r.arm
        ctx = types.SimpleNamespace(object=r.arm, scene=r.sc)
        op = lambda idn: next(o for o in ui.OPERATORS if o.bl_idname == idn)()  # noqa: E731
        self.assertEqual(op("miyura.analyze").execute(ctx), {"FINISHED"})
        a = r.p.colliders[0]
        stale = [{"a": a.bone_a, "b": a.bone_b, "zone": 0x30, "off": False, "r": 0.05, "m": None},
                 {"a": a.bone_a, "b": a.bone_b, "zone": 3, "off": True, "r": None, "m": None}]
        r.p.collider_overrides = json.dumps(stale)
        self.assertEqual(op("miyura.analyze").execute(ctx), {"FINISHED"})
        self.assertIn("18 个碰撞体", r.p.summary_text)
        self.assertEqual(len(r.p.colliders), 18)
        self.assertTrue(all(sampling.overridable(c.zone) for c in r.p.colliders))

    def test_blender_zup_to_core_yup_axis_map_is_exact(self):
        hc = sampling.host_convention(1.0)
        self.assertEqual([hc.axis_map[i] for i in range(9)], [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, -1.0, 0.0])

    def test_default_small_hair_mass_stays_smooth_at_rest(self):
        # Regression: default_presets.json mass_kg=0.01..0.02 must not explode at rest (stiffness_rate is 1/s)
        r = new_rig(sway=0.0)
        res = simulate(r, 24, lambda f: None, want_mesh=False)
        self.assertTrue(res["finite"])
        self.assertLess(res["angles"], 0.6, f"hair/ribbon exploded at rest: max angle {math.degrees(res['angles']):.1f} deg")


if __name__ == "__main__":
    unittest.main(verbosity=2)
