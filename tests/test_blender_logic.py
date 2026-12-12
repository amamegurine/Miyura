#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Blender logic layer tests (host features without the panel layout).

With the mocked bpy of test_blender_host.py and the real rig DLL:
- ground plane adds GROUND_FINAL_CLAMP (4096) next to HINGE_YIELD (1024);
- sampling.EX advanced options: extra build / select bits, chain filter, world up,
  teleport thresholds and deferred warmup;
- assets.export / asset mode: bake from the exported .miyura equals the direct analysis bit for bit;
- diag.report / diag.extensions read the rig's counts instead of host-side guesses.
"""
import json
import os
import sys
import tempfile
import types
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_blender_host as H  # noqa: E402  (installs the bpy mock, handles the DLL argument)

from miyura_blender import assets, diag  # noqa: E402

H.BPF.path = types.SimpleNamespace(abspath=lambda p: p)
b, sp = H.bridge, H.sampling


class _Spy:
    """Records calls to selected lib functions while forwarding them."""

    def __init__(self, lib, names):
        self.lib, self.log, self.saved = lib, [], {n: getattr(lib, n) for n in names}
        for n, f in self.saved.items():
            setattr(lib, n, (lambda *a, _f=f, _n=n: (self.log.append((_n, a)), _f(*a))[1]))

    def calls(self, name):
        return [a for n, a in self.log if n == name]

    def restore(self):
        for n, f in self.saved.items():
            setattr(self.lib, n, f)


class TestBlender011(unittest.TestCase):
    def setUp(self):
        H.miyura_blender.register()
        sp.EX.clear()
        self.lib = b.load_lib(os.environ.get("MIYURA_RIG_DLL", ""))

    def tearDown(self):
        sp.EX.clear()
        H.miyura_blender.unregister()

    def _build(self, spy_names=()):
        spy = _Spy(self.lib, spy_names)
        try:
            c = sp.build_pipeline(self.lib, self.arm, self.p)[0]
            self.lib.destroy(c)
        finally:
            spy.restore()
        return spy

    def _scene(self, **kw):
        self.ctx, self.sc, self.arm, *_ = H._build_scene(**kw)
        self.p = self.sc.miyura
        self.sc.frame_set(1)

    def test_ground_final_clamp_and_extra_bits(self):
        self._scene(n_chains=2, nodes_per_chain=4, total_bones=16)
        flags = lambda: [list(a[1])[1] for a in self._build(("build_model",)).calls("build_model")]
        self.assertEqual([f & 5120 for f in flags()], [0])
        self.p.ground_plane = True
        self.assertEqual([f & 5120 for f in flags()], [5120])
        self.p.ground_plane = False
        sp.EX.update(bf=2 | 16384, sf=4)
        spy = self._build(("build_model", "select_colliders"))
        self.assertEqual(list(spy.calls("build_model")[0][1])[1] & (2 | 16384), 2 | 16384)
        self.assertEqual(list(spy.calls("select_colliders")[0][1])[1] & 4, 4)

    def test_chain_filter_and_world_up(self):
        self._scene(n_chains=3, nodes_per_chain=3, total_bones=16)
        c, nms, mc, ch, _ = sp.build_pipeline(self.lib, self.arm, self.p)
        self.lib.destroy(c)
        root = nms[ch[1].root]
        sp.EX.update(flt={root: (3, 0x10)}, up=(0.0, 0.0, 1.0))
        spy = self._build(("set_chain_filter", "set_world_up"))
        self.assertEqual([a[1:] for a in spy.calls("set_chain_filter")], [(1, 3, 0x10)])
        self.assertEqual([list(a[1]) for a in spy.calls("set_world_up")], [[0.0, 0.0, 1.0]])
        sp.EX.clear()
        spy = self._build(("set_chain_filter", "set_world_up"))
        self.assertEqual(spy.log, [])

    def test_teleport_thresholds_and_deferred_warmup(self):
        self._scene(n_chains=2, nodes_per_chain=3, total_bones=12)
        self.p.time_policy = "2"
        seen = {}
        real_create = self.lib.session_create
        real_wu = self.lib.session_set_deferred_warmup

        def create(c, g, s):
            cfg = g._obj
            seen["tp"] = (cfg.td, cfg.ta)
            return real_create(c, g, s)

        self.lib.session_create = create
        self.lib.session_set_deferred_warmup = lambda s, n: (seen.__setitem__("wu", n), real_wu(s, n))[1]
        try:
            sp.EX.update(tp=(0.5, 1.0), wu=30)
            l, c, s, *_ = sp.open_session(self.sc, self.arm, self.p, False)
            l.session_destroy(s)
            l.destroy(c)
            self.assertAlmostEqual(seen["tp"][0], 0.5, places=6)
            self.assertAlmostEqual(seen["tp"][1], 1.0, places=6)
            self.assertEqual(seen["wu"], 30)
        finally:
            self.lib.session_create, self.lib.session_set_deferred_warmup = real_create, real_wu

    def _bake(self):
        res = H.bake.run_bake(self.ctx, self.p)
        act = self.arm.animation_data.action
        baked = {f'pose.bones["{n}"].rotation_quaternion' for n in act["miyura"]}
        out = {(fc.data_path, fc.array_index): np.array(fc.keyframe_points.co, copy=True)
               for fc in act.fcurves if fc.data_path in baked}
        return res, out

    def test_asset_export_and_asset_mode_bake_bit_identical(self):
        self._scene(n_chains=3, nodes_per_chain=4, total_bones=20)
        self.sc.frame_start, self.sc.frame_end = 1, 40
        r0, k0 = self._bake()
        with tempfile.TemporaryDirectory(prefix="miyura_asset_") as tmp:
            path = os.path.join(tmp, "a.miyura")
            n = assets.export(self.ctx, self.p, path)
            with open(path, "rb") as f:
                txt = f.read()
            self.assertEqual(len(txt), n)
            self.assertTrue(txt.lstrip().startswith(b"{"))
            sp.EX["asset"] = path
            # asset mode does not analyse: discovery is never called
            spy = _Spy(self.lib, ("discover_chains",))
            try:
                r1, k1 = self._bake()
            finally:
                spy.restore()
            self.assertEqual(spy.calls("discover_chains"), [])
            l = self.lib
            c, *_ = assets.load(l, self.arm, self.p)
            try:
                info = assets.info(l, c)
            finally:
                l.destroy(c)
        self.assertEqual(info["mode"], 1)
        self.assertEqual(info["ch"], r0["n_chains"])
        self.assertEqual((r1["n_bones"], r1["n_frames"]), (r0["n_bones"], r0["n_frames"]))
        self.assertEqual(len(k0), 4 * r0["n_bones"])
        self.assertTrue(any(np.ptp(v.reshape(-1, 2)[:, 1]) > 1e-4 for v in k0.values()))
        self.assertEqual(sorted(k1), sorted(k0))
        for k in k0:
            np.testing.assert_array_equal(k1[k], k0[k], err_msg=str(k))

    def test_diag_report_and_extensions(self):
        self._scene(n_chains=2, nodes_per_chain=4, total_bones=16)
        r = diag.run(self.ctx, self.p)
        for k in ("hinge_violations", "preflight_entries", "c3_screen", "mesh_fit_entries", "selection_entries",
                  "pmx", "chains", "built", "colliders", "ext"):
            self.assertIn(k, r)
        self.assertEqual(r["built"], 2)
        self.assertGreater(r["selection_entries"], 0)
        self.assertEqual(r["pmx"]["act"], 0)
        keys = [e[0] for e in r["ext"]]
        self.assertEqual(keys, [f"x{i}" for i in range(1, len(keys) + 1)])
        self.assertGreaterEqual(len(keys), 12)


class _Text:
    def __init__(self, name):
        self.name, self.s = name, ""

    def as_string(self):
        return self.s

    def clear(self):
        self.s = ""

    def write(self, t):
        self.s += t


class _Texts(dict):
    def new(self, name):
        self[name] = t = _Text(name)
        return t


def _op(ctx, act, idx=-1):
    op = H.ui.MIYURA_OT_act()
    op.act, op.idx = act, idx
    return op.execute(ctx), op.reports


class TestBlenderPanel011(TestBlender011):
    """dual-host alignment: panel entries for the logic-layer options and the F23+ rig entry points."""

    def setUp(self):
        super().setUp()
        H.BPF.data.texts = _Texts()

    def tearDown(self):
        del H.BPF.data.texts
        super().tearDown()

    def _set(self, **kw):
        for k, v in kw.items():
            object.__setattr__(self.p, k, v)  # the mock validates plain enums only; ENUM_FLAG values are sets

    def test_panel_defaults_add_nothing(self):
        self._scene(n_chains=2, nodes_per_chain=3, total_bones=12)
        self.assertEqual(sp._ex(self.p), {})
        for k in ("asset_on", "mesh_fit_tapered", "skirt_g10", "up_on", "pause", "diag_res", "exp_hex", "exp_nosrc"):
            self.assertIs(getattr(self.p, k), False, k)
        self.assertEqual((self.p.warmup, self.p.prof, self.p.mc_ov), (0, 0, -1.0))
        self.assertEqual((set(self.p.bf_x), set(self.p.sf_x), set(self.p.cff_x)), (set(), set(), set()))

    def test_panel_properties_map_to_ex(self):
        self._scene(n_chains=2, nodes_per_chain=3, total_bones=12)
        self._set(up_on=True, up_vec=(0.0, 0.0, 1.0), warmup=7, prof=2, diag_res=True, pause=True,
                  bf_x={"2", "16384"}, sf_x={"4", "8"}, cff_x={"1"}, mc_ov=0.25, nforce=(0.0, 0.0, -0.001))
        e = sp._ex(self.p)
        self.assertEqual(e, {"up": (0.0, 0.0, 1.0), "wu": 7, "pv": 2, "dr": 1, "pz": 1, "bf": 16386, "sf": 12, "cf": 1,
                             "mco": 0.25, "nf": (0.0, 0.0, -0.001)})
        sp.EX["wu"] = 3  # scripts (sampling.EX) override the panel
        self.assertEqual(sp._ex(self.p)["wu"], 3)

    def test_session_inputs_reach_rig(self):
        self._scene(n_chains=2, nodes_per_chain=4, total_bones=16)
        self._set(warmup=5, cff_x={"1", "2"}, mc_ov=0.5, nforce=(0.0, 0.0, -0.0005), diag_res=True)
        spy = _Spy(self.lib, ("session_set_deferred_warmup", "session_set_chain_frame_flags",
                              "session_set_chain_move_cancel_override", "session_set_node_forces"))
        try:
            l, c, s, *_ = sp.open_session(self.sc, self.arm, self.p, False)
            u = b._T["u"]()
            l.session_get_deferred_warmup(s, b.by(u))
            self.assertEqual(u.value, 5)
            l.session_get_chain_frame_flags(s, 0, b.by(u))
            self.assertEqual(u.value, 3)
            lines = diag.details(l, c, self.p, [x.name for x in self.arm.data.bones], s)
            l.session_destroy(s)
            l.destroy(c)
        finally:
            spy.restore()
        self.assertEqual([a[1:] for a in spy.calls("session_set_chain_frame_flags")], [(-1, 3)])
        self.assertEqual([a[1:] for a in spy.calls("session_set_chain_move_cancel_override")], [(-1, 0.5)])
        self.assertEqual(len(spy.calls("session_set_node_forces")), 1)
        self.assertTrue(any(x.startswith("[session] ground=") for x in lines), lines)
        self.assertTrue(any(x.startswith("[core] steps=") for x in lines), lines)
        r, _ = self._bake()
        self.assertEqual(r["n_chains"], 2)

    def test_advanced_text_reaches_rig(self):
        self._scene(n_chains=3, nodes_per_chain=4, total_bones=20)
        c, nms, mc, ch, _ = sp.build_pipeline(self.lib, self.arm, self.p)
        self.lib.destroy(c)
        r0, r1, r2 = (nms[x.root] for x in ch[:3])
        t = H.BPF.data.texts.new("adv")
        t.write(json.dumps({"flt": {r0: [2, 0]}, "target": {r1: r0}, "ref": {r0: -1},  # an explicit bone needs x5.blend_weight > 0 (else core 412)
                            
                            "comp": {r2: {"1": [[r1, 1]]}}, "contain": {r2: [0, 0.01]},
                            "x2": [[r0, r1, 1, 2, 0.5, 1.2]], "ext": {"x2": 1}}))
        self.p.adv_txt = "adv"
        names = ("set_chain_filter", "set_chain_target", "set_chain_reference_bones", "set_chain_companions",
                 "auto_x4_containment", "set_x2_links", "set_extension_enabled")
        spy = self._build(names)
        for n in names:
            self.assertEqual(len(spy.calls(n)), 1, n)
        self.assertEqual(spy.calls("set_chain_target")[0][1:], (1, 0))
        l = self.lib
        c, nms, *_ = sp.build_pipeline(l, self.arm, self.p)
        try:
            lines = diag.details(l, c, self.p, nms)
        finally:
            l.destroy(c)
        self.assertTrue(any(x.startswith("[chain1]") and "target=0->" in x for x in lines), lines)
        self.assertTrue(any(x.startswith("[comp] ") for x in lines), lines)
        self.assertTrue(any(x.startswith("[x2] [(0, 1, 1, 2") for x in lines), lines)
        r, _ = self._bake()
        self.assertEqual(r["n_chains"], 3)

    def test_grab_and_dynamic_colliders_bake(self):
        self._scene(n_chains=2, nodes_per_chain=4, total_bones=16)
        self.sc.frame_start, self.sc.frame_end = 1, 12
        c, nms, mc, ch, _ = sp.build_pipeline(self.lib, self.arm, self.p)
        self.lib.destroy(c)
        tip = nms[ch[0].root + 3]
        tgt = H._MockObject("GrabTarget", "EMPTY")
        tgt.matrix_world[:3, 3] = [0.6, 0.0, 1.0]
        ball = H._MockObject("Ball", "EMPTY")
        ball.matrix_world[:3, 3] = [0.3, 0.0, 1.1]
        H.BPF.data.objects.extend([tgt, ball])
        r0, k0 = self._bake()
        object.__setattr__(self.p, "x10_max_targets_per_frame", 4.0)
        sp.EX.update(grab=[[tip, "GrabTarget", 1.0, -1.0, 0]])
        spy = _Spy(self.lib, ("session_bake_offline_grab",))
        try:
            r1, k1 = self._bake()
        finally:
            spy.restore()
        self.assertEqual(len(spy.calls("session_bake_offline_grab")), 1)
        self.assertTrue(any(not np.array_equal(k0[k], k1[k]) for k in k0))
        sp.EX.update(dyn=[["Ball", 1, 0.08, 0.0]])
        spy = _Spy(self.lib, ("session_set_dynamic_colliders", "session_set_grab_targets"))
        try:
            r2, k2 = self._bake()
        finally:
            spy.restore()
        self.assertEqual(len(spy.calls("session_set_dynamic_colliders")), 12 + 1)  # open_session + every frame
        self.assertEqual(len(spy.calls("session_set_grab_targets")), 12)
        self.assertEqual(r2["n_frames"], 12)

    def test_panel_asset_ops_round_trip(self):
        self._scene(n_chains=3, nodes_per_chain=4, total_bones=20)
        self.sc.frame_start, self.sc.frame_end = 1, 30
        r0, k0 = self._bake()
        with tempfile.TemporaryDirectory(prefix="miyura_panel_") as tmp:
            self.p.exp_path = self.p.asset_path = os.path.join(tmp, "p.miyura")
            self.assertEqual(_op(self.ctx, "exp_asset")[0], {"FINISHED"})
            st, rep = _op(self.ctx, "asset_on")
            self.assertEqual(st, {"FINISHED"}, rep)
            self.assertTrue(self.p.asset_on)
            self.assertIn("链 3", self.p.asset_info)
            r1, k1 = self._bake()
            self.assertEqual(_op(self.ctx, "asset_off")[0], {"FINISHED"})
        self.assertFalse(self.p.asset_on)
        for k in k0:
            np.testing.assert_array_equal(k1[k], k0[k], err_msg=str(k))
        self.p.asset_path = ""
        st, rep = _op(self.ctx, "asset_on")
        self.assertEqual(st, {"CANCELLED"})
        self.assertFalse(self.p.asset_on)

    def test_panel_draws_every_new_entry(self):
        self._scene(n_chains=2, nodes_per_chain=3, total_bones=12)
        for k in ("show_dbg", "show_diag", "show_x4"):
            setattr(self.p, k, True)
        self.p.report = "x"
        lay = H._draw_all(self.ctx)
        props = {n for n, _ in lay.props}
        for k in ("asset_path", "asset_rest", "exp_path", "exp_hex", "exp_nosrc", "skirt_g10", "up_on", "up_vec", "warmup",
                  "prof", "bf_x", "sf_x", "cff_x", "mc_ov", "nforce", "pause", "diag_res", "adv_txt", "mesh_fit_tapered"):
            self.assertIn(k, props, k)
        acts = {op.act for _, _, op in lay.ops}
        for a in ("asset_on", "exp_asset", "x4_add", "diag", "warm", "x2_sug", "ref_sug", "adv_new"):
            self.assertIn(a, acts, a)
        for k, v in H.ui.Z["props"].items():
            self.assertTrue(H.ui.MiyuraProps.__annotations__[k].kw.get("description") or k in (
                "dll_path", "template", "col_bones", "col_radius", "auto_exclude", "time_policy", "substeps",
                "max_var_step", "time_scale", "disc_policy", "auto_reanchor", "blend_weight", "wind", "wind_turb",
                "bake_loc", "bake_grid", "mute_cons", "show_adv", "target_rule", "chain_idx", "report", "presets_json",
                "synced", "show_ext", "show_chains", "show_manual", "show_col", "hl_grp", "fast_preview", "s_built",
                "s_skip", "s_ov", "s_hv", "s_col", "s_rb", "s_empty_col", "arc_length", "skirt_x2", "hinge_yield",
                "seg_dimless", "force_skirt_x9", "ground_z", "ground_margin", "mesh_fit", "mesh_fit_margin_mm"), k)
        # asset mode locks ① ② ③ behind a banner
        self.p.asset_on = True
        lay = H._draw_all(self.ctx)
        self.assertEqual(sum(1 for t in lay.labels if t.startswith("当前为 .miyura 资产模式")), 3)

    def test_suggestions_and_x4_and_warmup_ops(self):
        self._scene(n_chains=3, nodes_per_chain=4, total_bones=20)
        st, rep = _op(self.ctx, "ref_sug")
        self.assertEqual(st, {"FINISHED"}, rep)
        st, rep = _op(self.ctx, "x2_sug")
        self.assertEqual(st, {"FINISHED"}, rep)
        d = json.loads(H.BPF.data.texts[self.p.adv_txt].as_string())
        self.assertIn("ref", d)
        self.assertIn("x2", d)
        st, rep = _op(self.ctx, "warm")
        self.assertEqual(st, {"CANCELLED"})  # needs a running preview
        st, rep = _op(self.ctx, "diag")
        self.assertEqual(st, {"FINISHED"}, rep)
        self.assertTrue(self.p.diag_txt.startswith("chains=3"))
        st, rep = _op(self.ctx, "x4_add")
        self.assertEqual(st, {"CANCELLED"})  # no pose bones selected


if __name__ == "__main__":
    unittest.main(verbosity=2)
