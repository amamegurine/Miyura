# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Real-Blender smoke test of the packaged extension (opt-in: needs MIYURA_BLENDER_EXE).

Launcher:   python tools/blender_smoke.py <blender.exe> [extension.zip | dist dir]
Inside Blender (started by the launcher) the zip is installed as an extension into a throw-away BLENDER_USER_RESOURCES directory
(the user's Blender configuration is untouched), a synthetic character is built, and analyse / preview / bake / clear / compact
.miyura export + asset-driven bake / Debug Overlay switch are exercised with the real bpy API (layered actions included),
then save and reopen, an action switch, disable / enable and a script reload, each followed by a bit-identical bake, and
a saved scene with 0.1.1 data (v1 presets, the advanced text block) detected on load and migrated.
"""
import array
import glob
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

try:
    import bpy
except ImportError:
    bpy = None

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NF = 24


def find_zip(arg):
    if arg and arg.endswith(".zip"):
        return arg
    hits = sorted(glob.glob(os.path.join(arg or os.path.join(ROOT, "build", "dist"), "miyura_blender-*-windows-x64.zip")))
    if not hits:
        raise SystemExit("no miyura_blender-*.zip found: run tools/package_blender.py first")
    return hits[-1]


def launch(exe, zp):
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    res = tempfile.mkdtemp(prefix="smoke_user_", dir=os.path.join(ROOT, "build"))
    os.makedirs(os.path.join(res, "extensions", "user_default"))  # Blender only mkdirs the lock below it
    env = {k: v for k, v in os.environ.items() if k not in ("MIYURA_DLL", "MIYURA_RIG_DLL")}
    env["BLENDER_USER_RESOURCES"] = res
    cmd = [exe, "--background", "--factory-startup", "--python-exit-code", "1", "--python", os.path.abspath(__file__), "--", os.path.abspath(zp)]
    print(" ".join(cmd))
    try:
        return subprocess.run(cmd, env=env).returncode
    finally:
        shutil.rmtree(res, ignore_errors=True)


def make_character(n=NF):
    """The synthetic humanoid of miyura_diag_dump.py as a real armature + skinned mesh (Blender is Z-up, the synthetic one Y-up)."""
    sys.path.insert(0, os.path.join(ROOT, "tools"))
    import miyura_diag_dump as D
    s = D.make_synthetic()
    up = lambda p: (p[0], -p[2], p[1])  # noqa: E731
    arm = bpy.data.armatures.new("SmokeArm")
    ob = bpy.data.objects.new("SmokeRig", arm)
    bpy.context.scene.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="EDIT")
    eb = []
    for i, name in enumerate(s.names):
        b = arm.edit_bones.new(name)
        b.head, b.tail = up(s.head[i]), up(s.tail[i])
        b.parent = eb[s.parent[i]] if s.parent[i] >= 0 else None
        eb.append(b)
    bpy.ops.object.mode_set(mode="OBJECT")
    me = bpy.data.meshes.new("SmokeBody")
    me.from_pydata([up(p) for p, _ in s.skin], [], [])
    body = bpy.data.objects.new("SmokeBody", me)
    bpy.context.scene.collection.objects.link(body)
    groups = [body.vertex_groups.new(name=nm) for nm in s.names]
    for v, (_, bone) in enumerate(s.skin):
        groups[bone].add([v], 1.0, "REPLACE")
    body.modifiers.new("Armature", "ARMATURE").object = ob
    sc = bpy.context.scene
    sc.frame_start, sc.frame_end = 1, n
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="POSE")
    hips = ob.pose.bones["hips"]
    for f in range(1, n + 1):
        hips.location = (0.3 * math.sin(0.4 * f), 0.0, 0.0)
        hips.keyframe_insert("location", frame=f)
    bpy.ops.object.mode_set(mode="OBJECT")
    sc.frame_set(1)
    bpy.context.view_layer.update()
    return ob, s


def curves(ob, names=None):
    from_ = sys.modules[next(m for m in sys.modules if m.endswith(".miyura_blender.bake"))]
    bag = from_.fcurve_bag(ob, ob.animation_data.action)
    return {(f.data_path, f.array_index): [p.co[1] for p in f.keyframe_points] for f in bag if "rotation_quaternion" in f.data_path}


def smoke(zp):
    bpy.ops.extensions.package_install_files(filepath=zp, repo="user_default", enable_on_install=True)
    mod = next(m for m in sys.modules if m.endswith(".miyura_blender"))
    pkg = os.path.dirname(sys.modules[mod].__file__)
    br, pv, dg = (sys.modules[f"{mod}.{n}"] for n in ("bridge", "preview", "diag"))
    sc = bpy.context.scene
    assert hasattr(sc, "miyura"), "extension not registered"
    assert os.path.normcase(br.default_dll_path()).startswith(os.path.normcase(pkg)), br.default_dll_path()
    print(f"[ok] installed as {mod}; ABI {br.load_lib().version}")
    ob, synth = make_character()
    for o in bpy.context.selected_objects:
        o.select_set(False)
    ob.select_set(True)
    bpy.context.view_layer.objects.active = ob
    p = sc.miyura
    assert bpy.ops.miyura.analyze() == {"FINISHED"}
    for tier in ("silk_chiffon", "cotton_linen", "denim_wool", "leather_armor"):
        p.fabric = tier
    p.fabric, p.warmup_steps, p.cut_frames = "cotton_linen", 2, "12"
    # Two-tier panel: simple sliders and pro fields write one preset document; an off-manifold pro edit marks "customised"
    assert not p.pro_mode
    p.edit_preset = "long_hair"
    p.s_soft, p.s_settle, p.s_float, p.s_swing = 0.0, 1.0, 1.0, "large"
    lh = next(x for x in json.loads(p.presets_json)["presets"] if x["name"] == "long_hair")
    assert abs(lh["chain"]["stiffness_rate"] - 2 * math.pi / 0.18) < 1e-3 and abs(lh["chain"]["gravity_scale"] - 0.4) < 1e-4, lh["chain"]
    p.pro_mode, p.ed_grav = True, 0.7
    assert "s_float" in p.simple_custom, p.simple_custom
    p.pro_mode, p.presets_json, p.edit_preset = False, "", "skirt"
    print("[ok] simple / pro panel share one preset document")
    p.group_index = next(i for i, g in enumerate(p.groups) if not g.is_sheet)
    base = p.groups[p.group_index].preset
    assert bpy.ops.miyura.override_group() == {"FINISHED"}
    clone = p.edit_preset
    assert clone.startswith(base + "@") and p.groups[p.group_index].preset == clone, (clone, base)
    p.ed_grav = 0.55
    assert bpy.ops.miyura.restore_group() == {"FINISHED"} and p.edit_preset == base and clone not in p.presets_json
    p.presets_json, p.preset_overrides, p.edit_preset = "", "", "skirt"
    assert bpy.ops.miyura.analyze() == {"FINISHED"}
    print(f"[ok] per-group override {clone} and restore")
    c0 = p.colliders[0]
    c0.use_r, c0.r = True, 0.0777
    p.colliders[3].enabled = False
    assert bpy.ops.miyura.analyze() == {"FINISHED"} and len(p.colliders) == 18 and "17" in p.summary_text, p.summary_text
    assert bpy.ops.miyura.restore_all_colliders() == {"FINISHED"} and p.collider_overrides == "" and "18" in p.summary_text
    print("[ok] collider override table persists across analysis and restores")

    assert bpy.ops.miyura.bake() == {"FINISHED"}
    first = curves(ob)
    assert first and all(len(v) == NF for v in first.values()), "bake keys missing"
    assert all(math.isfinite(x) for v in first.values() for x in v)
    assert max(abs(x - 1) for (path, i), v in first.items() if i == 0 for x in v) > 1e-3, "no secondary motion was baked"
    print(f"[ok] bake wrote {len(first)} rotation curves")
    assert bpy.ops.miyura.bake() == {"FINISHED"}
    assert curves(ob) == first, "bake is not deterministic"
    assert bpy.ops.miyura.clear_bake() == {"FINISHED"}
    assert not curves(ob), "clear_bake left curves behind"

    assert bpy.ops.miyura.preview() == {"FINISHED"} and pv.is_active()
    for f in (1, 2, 3, 10):
        sc.frame_set(f)
    assert pv.last_error() == "", pv.last_error()
    p.collect_stats = True
    sc.frame_set(11)
    assert pv.last_stats() and pv.last_stats()["steps"] > 0, pv.last_stats()
    def pose_now():
        buf = array.array("f", [0.0]) * (4 * len(ob.pose.bones))
        ob.pose.bones.foreach_get("rotation_quaternion", buf)
        return buf

    def gap(u, v):
        return max(abs(x - y) for x, y in zip(u, v))

    # restore goes back to the saved frame too, so the next frame continues instead of resetting. Checked before
    # the warm-up, while the chains still move, and past the cut frame 12. Not bit-identical: the core snapshot leaves out
    # the cloth contact cache (T1, core part), so the continued pose is only closer than a reset
    sc.frame_set(12)
    sc.frame_set(13)
    assert bpy.ops.miyura.save_state() == {"FINISHED"}
    sc.frame_set(14)
    run1 = pose_now()
    sc.frame_set(15)
    assert bpy.ops.miyura.restore_state() == {"FINISHED"} and pv._S.get("frame") == 13, pv._S.get("frame")
    sc.frame_set(14)
    g_cont = gap(pose_now(), run1)
    assert bpy.ops.miyura.restore_state() == {"FINISHED"}
    pv._S["reset"] = True
    sc.frame_set(14)
    g_reset = gap(pose_now(), run1)
    assert g_cont < g_reset, (g_cont, g_reset)
    assert bpy.ops.miyura.warmup_now() == {"FINISHED"}
    assert bpy.ops.miyura.save_state() == {"FINISHED"} and bpy.ops.miyura.restore_state() == {"FINISHED"}
    p.pause_sim = True
    sc.frame_set(12)
    p.pause_sim, p.collect_stats = False, False
    assert pv.last_error() == "", pv.last_error()
    assert bpy.ops.miyura.preview() == {"FINISHED"} and not pv.is_active()
    print(f"[ok] preview steps, statistics, warm-up, state save / restore (continues: {g_cont:.2e} vs reset {g_reset:.2e}), "
          "pause, and restores")

    # diagnostics table, collider switch, extension area, export
    assert bpy.ops.miyura.details() == {"FINISHED"} and "识别：" in p.details_text
    assert bpy.ops.miyura.disable_all_colliders() == {"FINISHED"} and bpy.ops.miyura.analyze() == {"FINISHED"}
    assert "0 个碰撞体" in p.summary_text, p.summary_text
    assert bpy.ops.miyura.restore_all_colliders() == {"FINISHED"}
    p.ext_x5 = "off"
    assert bpy.ops.miyura.analyze() == {"FINISHED"} and "扩展 x5：请求 关" in p.details_text
    assert bpy.ops.miyura.ext_auto() == {"FINISHED"} and p.ext_x5 == "auto" and p.ext_modes == ""
    with tempfile.TemporaryDirectory() as dd:
        p.diag_file = os.path.join(dd, "diag.txt")
        assert bpy.ops.miyura.export_diag() == {"FINISHED"} and os.path.exists(os.path.join(dd, "diag.report.json"))
        p.diag_file = ""
    print("[ok] diagnostics table, collider switch, extension area, diagnostics export")

    with tempfile.TemporaryDirectory() as d:
        path = os.path.join(d, "smoke.miyura")
        assert bpy.ops.miyura.export_asset(filepath=path) == {"FINISHED"}
        text = open(path, encoding="utf-8").read()
        doc = json.loads(text)
        assert doc["schema"] == "miyura.asset/3" and "model" not in doc and "miyura_rig" in doc["editor"]  # compact form
        assert "\r" not in text
        p.asset_on, p.asset_path = True, path
        assert bpy.ops.miyura.bake() == {"FINISHED"}
        assert len(curves(ob)) == len(first), "asset-driven bake changed the bone set"
        p.asset_on = False
        print(f"[ok] compact .miyura v3 exported ({len(text)} bytes) and baked from")

    p.show_debug = True
    assert dg.overlay_active(), "debug overlay did not start"
    p.show_debug = False
    assert not dg.overlay_active()

    # Host checklist: save and reopen, switch the action, disable / enable, reload scripts (undo needs a window: not here)
    assert bpy.ops.miyura.bake() == {"FINISHED"}
    ref = curves(ob)
    act1 = ob.animation_data.action
    with tempfile.TemporaryDirectory() as d:
        f = os.path.join(d, "smoke.blend")
        assert bpy.ops.wm.save_as_mainfile(filepath=f) == {"FINISHED"}
        assert bpy.ops.wm.open_mainfile(filepath=f) == {"FINISHED"}
        sc, ob = bpy.context.scene, bpy.data.objects["SmokeRig"]
        p = sc.miyura
        bpy.context.view_layer.objects.active = ob
        assert (p.fabric, p.warmup_steps, p.cut_frames) == ("cotton_linen", 2, "12"), (p.fabric, p.warmup_steps, p.cut_frames)
        assert bpy.ops.miyura.bake() == {"FINISHED"} and curves(ob) == ref, "bake after reopening differs"
        print("[ok] save / reopen keeps the settings and bakes bit-identically")
        act1 = ob.animation_data.action
        act2 = act1.copy()
        ob.animation_data.action = act2
        if hasattr(ob.animation_data, "action_slot") and len(act2.slots):
            ob.animation_data.action_slot = act2.slots[0]
        from_ = sys.modules[next(m for m in sys.modules if m.endswith(".miyura_blender.bake"))]
        moved = 0
        for fc in from_.fcurve_bag(ob, act2):
            if fc.data_path.endswith(".location") and fc.data_path.split('"')[1] not in act2.get("miyura", ()):
                for k in fc.keyframe_points:
                    k.co[1] += 0.05
                fc.update()
                moved += 1
        assert moved, "the second action has no location curve to change"
        assert bpy.ops.miyura.bake() == {"FINISHED"}
        other = curves(ob)
        assert other.keys() == ref.keys() and other != ref, "another action baked the same keys"
        ob.animation_data.action = act1
        if hasattr(ob.animation_data, "action_slot") and len(act1.slots):
            ob.animation_data.action_slot = act1.slots[0]
        assert bpy.ops.miyura.bake() == {"FINISHED"} and curves(ob) == ref, "switching back did not restore the bake"
        print("[ok] action switch bakes the new action and switching back restores")
        bpy.ops.preferences.addon_disable(module=mod)
        assert not hasattr(bpy.types.Scene, "miyura")
        bpy.ops.preferences.addon_enable(module=mod)
        sc = bpy.context.scene
        assert hasattr(sc, "miyura") and sc.miyura.cut_frames == "12", "scene settings lost over disable / enable"
        assert bpy.ops.script.reload() == {"FINISHED"}
        p = bpy.context.scene.miyura
        assert p.cut_frames == "12" and bpy.ops.miyura.bake() == {"FINISHED"} and curves(ob) == ref, "bake after reload differs"
        print("[ok] disable / enable and script reload keep the settings and bake bit-identically")
        # 0.1.1 data in a saved scene (v1 presets, the advanced text block): detected on load, migrated on request
        p = bpy.context.scene.miyura
        with open(os.path.join(ROOT, "tests", "data", "v011", "default_presets_v1.json"), encoding="utf-8") as fp:
            p.presets_json = fp.read()
        adv = bpy.data.texts.new("miyura_adv")
        adv.write(json.dumps({"up": [0.0, 0.0, 1.0], "flt": {"twintail_R_00": [1, 0]}}))  # world up, a collision filter
        f2 = os.path.join(d, "legacy.blend")
        assert bpy.ops.wm.save_as_mainfile(filepath=f2) == {"FINISHED"}
        assert bpy.ops.wm.open_mainfile(filepath=f2) == {"FINISHED"}
        p = bpy.context.scene.miyura
        bpy.context.view_layer.objects.active = bpy.data.objects["SmokeRig"]
        assert "v1" in p.legacy_found and "0.1.1" in p.legacy_found, p.legacy_found
        assert bpy.ops.miyura.migrate_legacy() == {"FINISHED"}
        assert json.loads(p.presets_json)["schema_version"] == 2 and not p.legacy_found, p.legacy_found
        assert bpy.ops.miyura.analyze() == {"FINISHED"}
        print("[ok] 0.1.1 presets and advanced text detected on load and migrated")
        bpy.ops.wm.read_homefile(use_empty=True)  # leave the temporary .blend before its directory goes
    bpy.ops.extensions.package_uninstall(repo_index=next(i for i, r in enumerate(bpy.context.preferences.extensions.repos) if r.module == "user_default"),
                                         pkg_id="miyura_blender") if hasattr(bpy.ops.extensions, "package_uninstall") else None
    print("SMOKE OK")


if __name__ == "__main__":
    if bpy is None:
        if len(sys.argv) < 2 or not os.path.isfile(sys.argv[1]):
            raise SystemExit(__doc__)
        sys.exit(launch(sys.argv[1], find_zip(sys.argv[2] if len(sys.argv) > 2 else "")))
    smoke(sys.argv[sys.argv.index("--") + 1])
