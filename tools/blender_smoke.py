#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Real-Blender smoke test of the packaged extension (not part of default ctest).

Launcher:   python tools/blender_smoke.py <blender.exe> [extension.zip|dir]
Inside Blender (started by the launcher): installs the zip as an extension into a
throw-away BLENDER_USER_RESOURCES directory (the owner's Blender config is untouched),
builds a synthetic rig, runs preview / analyze / bake x2 and asserts the results.
"""
import csv
import glob
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import types

try:
    import bpy
except ImportError:
    bpy = None

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
NF, CH, NODES, SKIRT_CH, SKIRT_NODES = 30, 3, 4, 4, 3


def launch(exe, zp):
    os.makedirs(os.path.join(ROOT, "build"), exist_ok=True)
    res = tempfile.mkdtemp(prefix="smoke_user_", dir=os.path.join(ROOT, "build"))
    os.makedirs(os.path.join(res, "extensions", "user_default"))  # Blender only mkdirs the lock below it
    env = dict(os.environ, BLENDER_USER_RESOURCES=res)
    env.pop("MIYURA_DLL", None)
    env.pop("MIYURA_RIG_DLL", None)
    cmd = [exe, "--background", "--factory-startup", "--python-exit-code", "1",
           "--python", os.path.abspath(__file__), "--", os.path.abspath(zp)]
    print(" ".join(cmd))
    try:
        return subprocess.run(cmd, env=env).returncode
    finally:
        shutil.rmtree(res, ignore_errors=True)


_MMD_TYPES = ["NONE", "ROOT", "RIGID_GRP_OBJ", "JOINT_GRP_OBJ", "TEMPORARY_GRP_OBJ", "PLACEHOLDER", "CAMERA", "JOINT",
              "RIGID_BODY", "LIGHT", "TRACK_TARGET", "NON_COLLISION_CONSTRAINT", "SPRING_CONSTRAINT", "SPRING_GOAL"]


def _ensure_mmd_rigid_prop():
    """Test-only stand-in for the mmd_tools property groups (names come from runtime RNA introspection of
    bpy.types.Object: mmd_type, mmd_rigid.{bone,type,shape,size,collision_group_number,collision_group_mask})."""
    if not hasattr(bpy.types.Object, "mmd_rigid"):
        class _SmokeMMDRigid(bpy.types.PropertyGroup):
            bone: bpy.props.StringProperty()
            type: bpy.props.StringProperty()
            shape: bpy.props.StringProperty()
            size: bpy.props.FloatVectorProperty(size=3)
            collision_group_number: bpy.props.IntProperty()
            collision_group_mask: bpy.props.BoolVectorProperty(size=16, subtype="LAYER")

        bpy.utils.register_class(_SmokeMMDRigid)
        bpy.types.Object.mmd_rigid = bpy.props.PointerProperty(type=_SmokeMMDRigid)
    if not hasattr(bpy.types.Object, "mmd_type"):
        bpy.types.Object.mmd_type = bpy.props.EnumProperty(items=[(k, k, "") for k in _MMD_TYPES], default="NONE")


def _add_rigid_box_mesh(name, bone, rtype, shape, loc, dims, size):
    hx, hy, hz = dims[0] * 0.5, dims[1] * 0.5, dims[2] * 0.5
    verts = [
        (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
    ]
    faces = [
        (0, 1, 2, 3), (4, 5, 6, 7),
        (0, 1, 5, 4), (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7),
    ]
    me = bpy.data.meshes.new(name + "_mesh")
    me.from_pydata(verts, [], faces)
    me.update()
    o = bpy.data.objects.new(name, me)
    bpy.context.scene.collection.objects.link(o)
    o.location = loc
    o.dimensions = dims
    o.mmd_rigid.bone = bone
    o.mmd_rigid.type = rtype
    o.mmd_rigid.shape = shape
    o.mmd_rigid.size = size
    return o


def make_rig():
    _ensure_mmd_rigid_prop()
    arm = bpy.data.armatures.new("SmokeArm")
    ob = bpy.data.objects.new("SmokeRig", arm)
    bpy.context.scene.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm.edit_bones
    root = eb.new("root"); root.head, root.tail = (0, 0, 0), (0, 0, 0.5)
    waist = eb.new("waist"); waist.head, waist.tail, waist.parent = (0, 0, 0.5), (0, 0, 1.0), root
    head = eb.new("head"); head.head, head.tail, head.parent = (0, 0, 1.0), (0, 0, 1.3), waist
    for c in range(CH):
        par = head
        for j in range(NODES):
            b = eb.new(f"hair_{c}_{j}_L")
            b.head, b.tail, b.parent = (0.22 + 0.05 * c, 0, 1.2 - 0.1 * j), (0.22 + 0.05 * c, 0, 1.1 - 0.1 * j), par
            par = b
    for k in range(SKIRT_CH):
        ang = 2.0 * math.pi * k / SKIRT_CH
        cx, cy = math.cos(ang), math.sin(ang)
        par = waist
        for j in range(SKIRT_NODES):
            r0, r1 = 0.14 - 0.01 * j, 0.14 - 0.01 * (j + 1)
            z0, z1 = 0.85 - 0.10 * j, 0.85 - 0.10 * (j + 1)
            b = eb.new(f"skirt_{k}_{j}")
            b.head, b.tail, b.parent = (r0 * cx, r0 * cy, z0), (r1 * cx, r1 * cy, z1), par
            par = b
    bpy.ops.object.mode_set(mode="POSE")
    ob.pose.bones["waist"].rotation_mode = "XYZ"
    ob.pose.bones["head"].rotation_mode = "XYZ"
    for f in range(1, NF + 1):
        ob.pose.bones["root"].location = (0.02 * f, 0, 0)
        ob.pose.bones["root"].keyframe_insert("location", frame=f)
        ob.pose.bones["waist"].rotation_euler = (0.4 * math.sin(0.6 * f), 0.35 * math.cos(0.6 * f), 0.8 * math.sin(0.5 * f))
        ob.pose.bones["waist"].keyframe_insert("rotation_euler", frame=f)
        ob.pose.bones["head"].rotation_euler = (0, 0.05 * (f % 7), 0.03 * f)
        ob.pose.bones["head"].keyframe_insert("rotation_euler", frame=f)
    bpy.ops.object.mode_set(mode="OBJECT")
    _add_rigid_box_mesh("SmokeHeadSphere", "head", "0", "SPHERE", (0.0, 0.0, 1.15), (0.16, 0.16, 0.16), (0.08, 0.08, 0.08))
    _add_rigid_box_mesh("SmokeHeadBox", "head", "0", "BOX", (0.0, 0.0, 0.98), (0.14, 0.10, 0.08), (0.14, 0.10, 0.08))
    bpy.context.view_layer.objects.active = ob
    sc = bpy.context.scene
    sc.frame_start, sc.frame_end = 1, NF
    sc.frame_set(1)
    bpy.context.view_layer.update()
    return ob


def sim_curves(ob, prefixes=("hair_", "skirt_")):
    return sorted(
        (fc.data_path, fc.array_index, tuple(v for p in fc.keyframe_points for v in p.co))
        for fc in ob.animation_data.action.fcurves
        if any(p in fc.data_path for p in prefixes)
    )


def smoke(zp):
    import time
    bpy.ops.extensions.package_install_files(filepath=zp, repo="user_default", enable_on_install=True)
    mod = next(m for m in sys.modules if m.endswith(".miyura_blender"))
    br = sys.modules[mod + ".bridge"]
    pv = sys.modules[mod + ".preview"]
    ui = sys.modules[mod + ".ui"]
    pkg = os.path.dirname(sys.modules[mod].__file__)
    sc = bpy.context.scene
    assert hasattr(sc, "miyura"), "extension not registered"
    assert sc.miyura.wind_turb is False, sc.miyura.wind_turb
    assert sc.miyura.auto_exclude is False, sc.miyura.auto_exclude
    assert sc.miyura.skirt_x2 is True, sc.miyura.skirt_x2
    assert os.path.normcase(br.default_dll_path()).startswith(os.path.normcase(pkg)), br.default_dll_path()
    assert os.path.normcase(br.default_presets_dir()).startswith(os.path.normcase(pkg)), br.default_presets_dir()
    ui_zh_path = os.path.join(pkg, "presets", "ui_zh.json")
    assert os.path.isfile(ui_zh_path), f"missing {ui_zh_path}"
    with open(ui_zh_path, encoding="utf-8") as f:
        ui_zh = json.load(f)
    assert ui.MIYURA_PT_main.bl_label == ui_zh["title"], (ui.MIYURA_PT_main.bl_label, ui_zh["title"])
    items = ui._items(sc.miyura)
    assert any(it[0] == "long_hair" and it[1] == "长发" for it in items), items
    assert any(it[1] == "长发" for it in ui._items(None)), "cached preset items missing 中文"
    print(f"[ok] installed as {mod}; dll={br.default_dll_path()}")

    # 未分析时也能编辑当前预设的全部参数（基础 / 高级 / 扩展）
    _icons = {i.identifier for i in bpy.types.UILayout.bl_rna.functions["label"].parameters["icon"].enum_items}
    class _L:
        def __init__(s, rec): s.rec = rec
        def __getattr__(s, k):
            def f(*a, **kw):
                assert kw.get("icon", "NONE") in _icons, f"invalid icon {kw['icon']!r} in {k}()"
                if k == "prop" and len(a) > 1: s.rec.append(a[1])
                return _L(s.rec)
            return f
    def _drawn(pt=None):
        rec = []
        (pt or ui.MIYURA_PT_grp).draw(types.SimpleNamespace(layout=_L(rec)), bpy.context)
        return rec
    _panels = [ui.MIYURA_PT_main, ui.MIYURA_PT_ana, ui.MIYURA_PT_grp, ui.MIYURA_PT_col, ui.MIYURA_PT_sim,
               ui.MIYURA_PT_bake, ui.MIYURA_PT_adv]
    for pt in _panels: _drawn(pt)
    p0 = sc.miyura
    assert not p0.report and len(p0.groups) == 0 and p0.synced != p0.template
    assert _drawn() == ["template"], _drawn()
    assert bpy.ops.miyura.act(act="load") == {"FINISHED"} and p0.synced == p0.template
    p0.show_adv = p0.show_ext = True
    meta = br.get_param_meta(br.default_dll_path())
    want = {br.pid(w[1]) for w in meta if not (w[0].tier == 0 and w[0].f & 16)}
    got = set(_drawn())
    assert want <= got, sorted(want - got)
    wet = br.pid("wetness")
    old_wet = getattr(p0, wet)
    setattr(p0, wet, 0.5)
    assert bpy.ops.miyura.act(act="apply") == {"FINISHED"} and p0.presets_json and not p0.report
    setattr(p0, wet, 0.0)
    assert bpy.ops.miyura.act(act="load") == {"FINISHED"} and abs(getattr(p0, wet) - 0.5) < 1e-6, getattr(p0, wet)
    assert bpy.ops.miyura.act(act="restore") == {"FINISHED"} and not p0.presets_json
    assert abs(getattr(p0, wet) - old_wet) < 1e-6
    p0.show_adv = p0.show_ext = False
    print(f"[ok] no-analysis editing: {len(want)} params drawn, load/apply/restore round-trip")

    ob = make_rig()
    bpy.ops.miyura.act(act="analyze")
    assert f"链 {CH + SKIRT_CH}/" in sc.miyura.report, sc.miyura.report
    m_col = re.search(r"碰撞体\s+(\d+)", sc.miyura.report)
    assert m_col and int(m_col.group(1)) >= 2, sc.miyura.report
    assert len(sc.miyura.chains) == CH + SKIRT_CH, len(sc.miyura.chains)
    presets_found = {c.preset for c in sc.miyura.chains}
    assert {"长发", "裙摆"}.issubset(presets_found), presets_found
    sc.miyura.show_adv = sc.miyura.show_ext = sc.miyura.show_chains = True
    for pt in _panels: _drawn(pt)
    sc.miyura.show_adv = sc.miyura.show_ext = sc.miyura.show_chains = False
    print("[ok] analyze:", sc.miyura.report, "| all panels drawn with valid icons")

    pb = ob.pose.bones
    names = [b.name for b in pb if b.name.startswith(("hair_", "skirt_"))]
    before = [(tuple(pb[n].rotation_quaternion), pb[n].rotation_mode) for n in names]
    bpy.ops.miyura.act(act="preview")
    assert pv.is_active()
    for pt in _panels: _drawn(pt)
    for f in range(1, 16):
        sc.frame_set(f)
    prev_q0 = [tuple(pb[n].rotation_quaternion) for n in names]
    assert any(q != (1.0, 0.0, 0.0, 0.0) for q in prev_q0), "preview did not move the simulated bones"
    bpy.ops.miyura.act(act="preview")
    assert not pv.is_active()
    assert before == [(tuple(pb[n].rotation_quaternion), pb[n].rotation_mode) for n in names], "pose not restored"
    print("[ok] baseline preview on/off, pose restored")

    def _run_bake(tag):
        sc.frame_set(1)
        t = time.perf_counter()
        r = bpy.ops.miyura.act(act="bake")
        dt = (time.perf_counter() - t) * 1e3
        assert r == {"FINISHED"}, r
        cs = sim_curves(ob)
        assert len(cs) == (CH * NODES + SKIRT_CH * SKIRT_NODES) * 4, len(cs)
        for _, _, co in cs:
            assert len(co) == 2 * NF and all(math.isfinite(v) for v in co)
        assert any(len(set(c[2][1::2])) > 1 for c in cs), f"{tag}: baked curves are constant"
        print(f"[ok] bake ({tag}): {dt:.1f} ms, {sum(len(c[2]) // 2 for c in cs)} keyframes")
        return cs

    curves_base = _run_bake("baseline")

    # rig ABI 1.1：策略 4 离线烘焙按策略 2 计算；实时预览可用策略 4；两个调试开关进构建位；诊断读出脚本
    assert sc.miyura.time_policy == "2" and not sc.miyura.hinge_yield and not sc.miyura.seg_dimless
    sc.miyura.time_policy = "4"
    assert _run_bake("policy 4 offline") == curves_base, "policy 4 bake differs from policy 2"
    bpy.ops.miyura.act(act="preview")
    assert pv.is_active()
    for f in range(1, 8):
        sc.frame_set(f)
    assert pv.is_active(), "preview stopped under policy 4"
    bpy.ops.miyura.act(act="preview")
    sc.miyura.time_policy = "2"
    sc.miyura.hinge_yield = sc.miyura.seg_dimless = True
    _run_bake("debug chain flags on")
    sc.miyura.hinge_yield = sc.miyura.seg_dimless = False
    assert _run_bake("debug chain flags off") == curves_base
    import importlib.util
    spec = importlib.util.spec_from_file_location("miyura_diag_dump", os.path.join(ROOT, "tools", "miyura_diag_dump.py"))
    dd = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(dd)
    csv_path = os.path.join(tempfile.mkdtemp(prefix="diag_", dir=os.path.join(ROOT, "build")), "diag.csv")
    n, summ = dd.run(sc, ob, csv_path, per_chain=True)
    assert n == NF, n
    with open(csv_path, encoding="utf-8") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == NF * (1 + CH + SKIRT_CH), len(rows)
    summ_rows = [r for r in rows if r["chain"] == "-1"]
    assert sum(int(r["residual_mask"]) != 0 for r in summ_rows) >= NF - 1, "diag residuals not recorded"
    assert all(int(r["time_drop_mask"]) == 0 for r in summ_rows)
    n2, _ = dd.run(sc, ob, csv_path, hinge_yield=True, dimless=True)
    assert n2 == NF and not sc.miyura.hinge_yield and not sc.miyura.seg_dimless
    assert _run_bake("after diag dump") == curves_base, "diag dump changed scene state"
    print(f"[ok] rig 1.1: policy 4 bake == policy 2, preview under policy 4, debug flags, diag dump {len(rows)} rows,",
          "viol_count", summ["viol_count"])

    # rig ABI 1.5（地面）：地面平面走会话 core 地面 + 铰链让步；烘焙、预览、诊断回放可用，关掉后回到基线
    sc.miyura.ground_plane, sc.miyura.ground_z = True, 0.7
    curves_core = _run_bake("core ground on")
    assert curves_core != curves_base, "core ground did not change the bake"
    bpy.ops.miyura.act(act="preview")
    assert pv.is_active()
    for f in range(1, 8):
        sc.frame_set(f)
    assert pv.is_active(), "preview stopped with core ground"
    bpy.ops.miyura.act(act="preview")
    dd.run(sc, ob, csv_path)
    with open(csv_path, encoding="utf-8") as fh:
        gh = sum(int(r["ground_projection_hits"]) for r in csv.DictReader(fh))
    assert gh > 0, "diag dump did not see the core ground"
    sc.miyura.ground_plane, sc.miyura.ground_z = False, 0.0
    assert _run_bake("core ground off") == curves_base
    print(f"[ok] rig 1.5 core ground: bake / preview / diag dump ({gh} ground hits) / off restores baseline")

    # Blender 逻辑层：.miyura 导出 -> 资产模式烘焙与直接分析逐位一致（地面开 / 关都一致）；诊断计数与扩展列表
    sp, ast_, dg = (importlib.import_module(mod + k) for k in (".sampling", ".assets", ".diag"))
    apath = os.path.join(tempfile.mkdtemp(prefix="asset_", dir=os.path.join(ROOT, "build")), "smoke.miyura")
    for gz in (False, True):
        sc.miyura.ground_plane, sc.miyura.ground_z = gz, (0.7 if gz else 0.0)
        ref = _run_bake(f"direct, ground {gz}")
        assert ast_.export(bpy.context, sc.miyura, apath) > 0
        sp.EX["asset"] = apath
        try:
            assert _run_bake(f"asset mode, ground {gz}") == ref, "asset-mode bake differs from direct analysis"
        finally:
            sp.EX.clear()
    sc.miyura.ground_plane, sc.miyura.ground_z = False, 0.0
    dr = dg.run(bpy.context, sc.miyura)
    assert dr["built"] == CH + SKIRT_CH and len(dr["ext"]) >= 12, dr
    print(f"[ok] 0.1.1 .miyura export -> asset-mode bake bit-identical (ground off / on); diag {dr['built']} chains,",
          f"{dr['selection_entries']} selection entries, {len(dr['ext'])} extensions")

    sc.miyura.skirt_x2 = False
    _run_bake("skirt_x2_off")
    assert sim_curves(ob, ("skirt_",)) != [c for c in curves_base if "skirt_" in c[0]], "skirt_x2=False did not change skirt curves"
    sc.miyura.skirt_x2 = True
    print("[ok] skirt_x2 on vs off verified")

    sc.miyura.template = "long_hair"
    assert sc.miyura.synced == "long_hair", sc.miyura.synced
    assert abs(sc.miyura.gravity - 0.002725) < 1e-6, sc.miyura.gravity
    assert abs(sc.miyura.stiffness - 0.05) < 1e-6, sc.miyura.stiffness
    sc.miyura.gravity = 0.05
    assert bpy.ops.miyura.act(act="apply") == {"FINISHED"}
    assert bool(sc.miyura.presets_json), "presets_json should be populated after apply"
    saved_json = sc.miyura.presets_json
    print("[ok] template long_hair -> gravity=0.05 applied")

    # 这时已有烘焙曲线：预览期间临时静音，停止后恢复生效，姿态应回到“停止时所在帧”的烘焙结果（不是预览前那一帧的姿态）
    sc.frame_set(20)
    baked_at_stop = [(tuple(pb[n].rotation_quaternion), pb[n].rotation_mode) for n in names]
    sc.frame_set(1)
    bpy.ops.miyura.act(act="preview")
    assert pv.is_active()
    for f in range(1, 16):
        sc.frame_set(f)
    prev_q1 = [tuple(pb[n].rotation_quaternion) for n in names]
    assert prev_q1 != prev_q0, "modified gravity did not change preview pose"

    sc.miyura.gravity = 0.0005
    assert bpy.ops.miyura.act(act="apply") == {"FINISHED"}
    assert not pv._S.get("rebuild_needed") and pv._S.get("err", "") == "", pv._S
    for f in range(16, 21):
        sc.frame_set(f)
    assert pv._S.get("err", "") == "", pv._S
    assert [tuple(pb[n].rotation_quaternion) for n in names] != prev_q1

    sc.miyura.gravity = 0.05
    assert bpy.ops.miyura.act(act="apply") == {"FINISHED"}
    assert not pv._S.get("rebuild_needed") and pv._S.get("err", "") == "", pv._S
    assert sc.miyura.presets_json == saved_json
    assert sc.frame_current == 20, sc.frame_current
    bpy.ops.miyura.act(act="preview")
    assert not pv.is_active()
    assert baked_at_stop == [(tuple(pb[n].rotation_quaternion), pb[n].rotation_mode) for n in names],         "pose not back to the baked animation after preview"
    print("[ok] modified preview, live hot update, baked animation back in effect after preview")

    curves_mod1 = _run_bake("modified #1")
    curves_mod2 = _run_bake("modified #2")
    assert curves_mod1 != curves_base, "modified bake matches baseline"
    assert curves_mod1 == curves_mod2, "two modified bakes differ"
    print("[ok] modified bake x2 bit-identical and differs from baseline")

    blend_path = os.path.join(os.environ["BLENDER_USER_RESOURCES"], "smoke.blend")
    bpy.ops.wm.save_as_mainfile(filepath=blend_path)
    bpy.ops.wm.open_mainfile(filepath=blend_path)
    sc = bpy.context.scene
    ob = bpy.data.objects["SmokeRig"]
    bpy.context.view_layer.objects.active = ob
    assert sc.miyura.presets_json == saved_json and bool(sc.miyura.presets_json), "presets_json lost after reopen"
    assert sc.miyura.skirt_x2 is True and sc.miyura.wind_turb is False and sc.miyura.auto_exclude is False
    assert abs(sc.miyura.gravity - 0.05) < 1e-6, sc.miyura.gravity
    curves_reopen = _run_bake("reopened")
    assert curves_reopen == curves_mod1, "reopened bake differs from modified #1"
    print("[ok] .blend save/reopen preserved presets_json and bit-identical bake")

    assert bpy.ops.miyura.act(act="restore") == {"FINISHED"}
    assert sc.miyura.presets_json == "", sc.miyura.presets_json
    assert abs(sc.miyura.gravity - 0.002725) < 1e-6, sc.miyura.gravity
    assert abs(sc.miyura.stiffness - 0.05) < 1e-6, sc.miyura.stiffness
    curves_restored = _run_bake("restored")
    assert curves_restored == curves_base, "restored bake differs from baseline"
    print("[ok] restore built-in presets -> bit-identical to baseline bake")

    # Blender 4.4+：动作只在赋给物体时自动绑定槽位。骨架原本没有动作时，烘焙新建的动作必须绑定槽位，换帧才能播放结果
    ob.animation_data_clear()
    sc.frame_set(1)
    assert bpy.ops.miyura.act(act="bake") == {"FINISHED"}
    ad = ob.animation_data
    assert ad and ad.action and ad.action.get("miyura"), "bake on an armature without action created no action"
    if hasattr(ad, "action_slot"):
        assert ad.action_slot is not None, "baked action has no slot bound (keyframes would not play back)"
    sim = list(ad.action["miyura"])
    qs = []
    for f in (1, NF):
        sc.frame_set(f)
        qs.append([tuple(ob.pose.bones[n].rotation_quaternion) for n in sim])
    assert qs[0] != qs[1], "baked keyframes do not play back"
    print(f"[ok] bake on armature without action: slot={getattr(ad, 'action_slot', None)}, {len(sim)} bones play back")
    smoke_pmx()
    smoke_meshfit(mod)
    smoke_panel011(mod)


PMX_HAIR, PMX_NODES = 3, 3


def _parent_to_bone(o, arm, bn):
    """BONE-parent o to bone bn keeping its world transform (tries the tail-origin convention first)."""
    import mathutils
    pb = arm.pose.bones[bn]
    bpy.context.view_layer.update()
    want = o.matrix_world.copy()
    for tail in (True, False):
        o.parent, o.parent_type, o.parent_bone = arm, "BONE", bn
        base = arm.matrix_world @ pb.matrix
        if tail:
            base = base @ mathutils.Matrix.Translation((0, pb.bone.length, 0))
        o.matrix_parent_inverse = base.inverted()
        bpy.context.view_layer.update()
        if (o.matrix_world.translation - want.translation).length < 1e-4:
            return
    raise AssertionError("could not bone-parent keeping the transform")


def _pmx_scene(hair_mask_bit):
    """Head sphere (static, group 1) + 3 hair strands (dynamic, group 4; mask ignores group 1 when hair_mask_bit),
    joints head<->strand root and along each strand; every bone name is deliberately meaningless."""
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    _ensure_mmd_rigid_prop()
    arm = bpy.data.armatures.new("PMXArm")
    ob = bpy.data.objects.new("PMXRig", arm)
    sc = bpy.context.scene
    sc.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm.edit_bones
    root = eb.new("Bone")
    root.head, root.tail = (0, 0, 0), (0, 0, 0.5)
    head = eb.new("Bone.001")
    head.head, head.tail, head.parent = (0, 0, 1.0), (0, 0, 1.3), root
    names = []
    for s_ in range(PMX_HAIR):
        a = 2.0 * math.pi * s_ / PMX_HAIR
        par = head
        for k in range(PMX_NODES):
            b = eb.new(f"Bone.{10 + s_ * 10 + k}")
            z = 1.12 - 0.08 * k
            b.head = (0.06 * math.cos(a), 0.06 * math.sin(a), z)
            b.tail = (0.06 * math.cos(a), 0.06 * math.sin(a), z - 0.08)
            b.parent = par
            par = b
            names.append(b.name)
    bpy.ops.object.mode_set(mode="POSE")
    ob.pose.bones["Bone.001"].rotation_mode = "XYZ"
    for f in range(1, NF + 1):
        ob.pose.bones["Bone"].location = (0.02 * (f - 1), 0, 0)
        ob.pose.bones["Bone"].keyframe_insert("location", frame=f)
        ob.pose.bones["Bone.001"].rotation_euler = (0.05 * math.sin(0.5 * f), 0, 0.04 * math.sin(0.4 * f))
        ob.pose.bones["Bone.001"].keyframe_insert("rotation_euler", frame=f)
    bpy.ops.object.mode_set(mode="OBJECT")
    sc.frame_start, sc.frame_end = 1, NF
    sc.frame_set(1)
    bpy.context.view_layer.update()
    head_body = _add_rigid_box_mesh("PMX_head", "Bone.001", "0", "SPHERE", (0.0, 0.0, 1.12), (0.30, 0.30, 0.30), (0.15, 0.15, 0.15))
    head_body.mmd_type = "RIGID_BODY"
    head_body.mmd_rigid.collision_group_number = 1
    _parent_to_bone(head_body, ob, "Bone.001")
    pairs = []
    for s_ in range(PMX_HAIR):
        a = 2.0 * math.pi * s_ / PMX_HAIR
        prev = head_body
        for k in range(PMX_NODES):
            o = _add_rigid_box_mesh(f"PMX_hair_{s_}_{k}", names[s_ * PMX_NODES + k], "1", "CAPSULE",
                                    (0.06 * math.cos(a), 0.06 * math.sin(a), 1.08 - 0.08 * k), (0.03, 0.03, 0.11), (0.015, 0.05, 0.0))
            o.mmd_type = "RIGID_BODY"
            o.mmd_rigid.collision_group_number = 4
            o.mmd_rigid.collision_group_mask = [i == 1 and hair_mask_bit for i in range(16)]
            pairs.append((prev, o))
            prev = o
    if sc.rigidbody_world is None:
        bpy.ops.rigidbody.world_add()
    for i, (a_, b_) in enumerate(pairs):
        e = bpy.data.objects.new(f"PMX_J{i}", None)
        sc.collection.objects.link(e)
        bpy.context.view_layer.objects.active = e
        bpy.ops.rigidbody.constraint_add(type="FIXED")
        e.rigid_body_constraint.object1, e.rigid_body_constraint.object2 = a_, b_
        e.mmd_type = "JOINT"
    bpy.context.view_layer.objects.active = ob
    bpy.context.view_layer.update()
    return ob, names


def _hair_heads(ob, names):
    bpy.context.view_layer.update()
    return [tuple(ob.matrix_world @ ob.pose.bones[n].head) for n in names]


def _pmx_first_frames(ob, names, nf=3):
    """Max hair-node displacement (preview on vs pure animation) over the first frames."""
    sc = bpy.context.scene
    assert bpy.ops.miyura.act(act="analyze") == {"FINISHED"}
    base = []
    for f in range(1, nf + 1):
        sc.frame_set(f)
        base.append(_hair_heads(ob, names))
    bpy.ops.miyura.act(act="preview")
    worst = 0.0
    for f in range(1, nf + 1):
        sc.frame_set(f)
        for (x, y, z), (u, v, w) in zip(_hair_heads(ob, names), base[f - 1]):
            worst = max(worst, math.sqrt((x - u) ** 2 + (y - v) ** 2 + (z - w) ** 2))
    bpy.ops.miyura.act(act="preview")
    return worst


def smoke_pmx():
    sc = bpy.context.scene
    head_radius = 0.15
    ob, names = _pmx_scene(True)
    sc.miyura.auto_exclude = False
    worst_masked = _pmx_first_frames(ob, names)
    rep = sc.miyura.report
    assert f"链 {PMX_HAIR}/" in rep, rep  # three chains found from joints alone (bone names mean nothing)
    assert len(sc.miyura.chains) == PMX_HAIR, len(sc.miyura.chains)
    assert worst_masked < 0.3 * head_radius, f"masked PMX preview drifts {worst_masked:.4f}"
    m_ov = re.search(r"重叠\s+(\d+)", rep)
    assert m_ov and int(m_ov.group(1)) == 0, rep  # correct mask: zero initial penetration
    print(f"[ok] PMX analyze: {rep}; first-frames displacement {worst_masked:.5f} m (head radius {head_radius})")

    def _bake():
        sc.frame_set(1)
        assert bpy.ops.miyura.act(act="bake") == {"FINISHED"}
        cs = sim_curves(ob, tuple(f'"{n}"' for n in names))
        assert len(cs) == PMX_HAIR * PMX_NODES * 4, len(cs)
        assert all(math.isfinite(v) for _, _, co in cs for v in co)
        assert any(len(set(c[2][1::2])) > 1 for c in cs)
        return cs

    c1 = _bake()
    c2 = _bake()
    assert c1 == c2, "two PMX bakes differ"
    print("[ok] PMX bake x2 bit-identical")

    # without the mask the strand roots start buried inside the head collider. core: the collider's start node
    # (min_node) skips the buried prefix, so nothing is reported as initial penetration and nothing is blasted out
    # (old behaviour: overlaps reported and the roots pushed out on the first frame)
    ob, names = _pmx_scene(False)
    worst_open = _pmx_first_frames(ob, names)
    print(f"[info] unmasked first-frames displacement {worst_open:.5f} m")
    assert worst_open < 0.3 * head_radius, f"unmasked PMX preview drifts {worst_open:.4f}"
    m_ov = re.search(r"重叠\s+(\d+)", sc.miyura.report)
    assert m_ov and int(m_ov.group(1)) == 0, sc.miyura.report
    print("[ok] PMX buried strand roots skipped via collider start node: no push-out")

    # 刚体用（不生效的）CHILD_OF 约束指向骨、停在静止位置，而骨在当前帧已被动画移开：碰撞体位置必须与分析所在帧无关
    import ctypes as ct
    mod = next(m for m in sys.modules if m.endswith(".miyura_blender"))
    sp, br = sys.modules[mod + ".sampling"], sys.modules[mod + ".bridge"]
    head = bpy.data.objects["PMX_head"]
    bpy.context.view_layer.update()
    w = head.matrix_world.copy()
    head.parent = None
    head.matrix_world = w
    cn = head.constraints.new("CHILD_OF")
    cn.target, cn.subtarget, cn.mute = ob, "Bone.001", True
    class SE(ct.Structure):
        _fields_ = [("collider", ct.c_uint32), ("status", ct.c_uint32), ("distance", ct.c_float), ("r", ct.c_uint32)]
    def dists(frame):
        sc.frame_set(frame)
        l = br.load_lib(sc.miyura.dll_path)
        c, *_ = sp.build_pipeline(l, ob, sc.miyura)
        try:
            f = getattr(l, "miyura_rig_get_selection_entries")
            f.restype, f.argtypes = ct.c_int, [ct.c_void_p, ct.c_uint32, ct.c_void_p, ct.c_size_t, ct.c_void_p]
            out = []
            for k in range(PMX_HAIR):
                n = ct.c_size_t(0); f(c, k, None, 0, ct.byref(n)); a = (SE * n.value)(); f(c, k, a, n.value, ct.byref(n))
                out += [round(e.distance, 6) for e in a]
            return out
        finally:
            l.destroy(c)
    bpy.context.view_layer.update()

    d1, d5 = dists(1), (sc.frame_set(5), dists(5))[1]
    assert (ob.pose.bones["Bone.001"].matrix.translation - ob.data.bones["Bone.001"].matrix_local.translation).length > 0.01
    assert d1 and d1 == d5, (d1, d5)
    assert ob.data.pose_position == "POSE"
    print(f"[ok] PMX colliders independent of analysis frame (inactive CHILD_OF bodies): {d1}")


MF_HAIR, MF_NODES = 3, 3
MF_CENTER = (0.0, 0.0, 1.15)  # head mesh sphere (rest pose, armature space); radius 0.15


def _mf_scene(amp=0.2):
    """No rigid bodies at all (FBX-like): root / torso / head bones, hair strands under the head with NO skin weights,
    a skinned torso cylinder and head sphere (vertex groups + Armature modifier, point clouds only)."""
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    arm = bpy.data.armatures.new("MFArm")
    ob = bpy.data.objects.new("MFRig", arm)
    sc = bpy.context.scene
    sc.collection.objects.link(ob)
    bpy.context.view_layer.objects.active = ob
    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm.edit_bones
    root = eb.new("root"); root.head, root.tail = (0, 0, 0), (0, 0, 0.4)
    torso = eb.new("torso"); torso.head, torso.tail, torso.parent = (0, 0, 0.4), (0, 0, 1.0), root
    head = eb.new("head"); head.head, head.tail, head.parent = (0, 0, 1.0), (0, 0, 1.3), torso
    names = []
    for c in range(MF_HAIR):
        a = 2.0 * math.pi * c / MF_HAIR
        par = head
        for j in range(MF_NODES):
            b = eb.new(f"hair_{c}_{j}_L")
            x, y, z = 0.19 * math.cos(a), 0.19 * math.sin(a), 1.25 - 0.10 * j
            b.head, b.tail, b.parent = (x, y, z), (x, y, z - 0.10), par
            par = b
            names.append(b.name)
    bpy.ops.object.mode_set(mode="POSE")
    for f in range(1, NF + 1):
        ob.pose.bones["root"].location = (amp * math.sin(0.5 * f), 0, 0)
        ob.pose.bones["root"].keyframe_insert("location", frame=f)
        for bn in ("torso", "head"):  # body bones carry the motion (otherwise the rig suggests them as physics candidates)
            ob.pose.bones[bn].rotation_mode = "XYZ"
            ob.pose.bones[bn].rotation_euler = (0.02 * math.sin(0.3 * f), 0, 0.02 * math.cos(0.4 * f))
            ob.pose.bones[bn].keyframe_insert("rotation_euler", frame=f)
    bpy.ops.object.mode_set(mode="OBJECT")

    def skinned(name, pts, group):
        me = bpy.data.meshes.new(name + "_mesh")
        me.from_pydata(pts, [], [])
        me.update()
        o = bpy.data.objects.new(name, me)
        sc.collection.objects.link(o)
        o.vertex_groups.new(name=group).add(list(range(len(pts))), 1.0, "REPLACE")
        m = o.modifiers.new("Armature", "ARMATURE")
        m.object = ob
        return o

    ga = math.pi * (3 - math.sqrt(5))
    sph = [(MF_CENTER[0] + 0.15 * math.sqrt(1 - y * y) * math.cos(ga * i), MF_CENTER[1] + 0.15 * math.sqrt(1 - y * y) * math.sin(ga * i),
            MF_CENTER[2] + 0.15 * y) for i in range(400) for y in [1 - 2 * (i + 0.5) / 400]]
    cyl = [(0.12 * math.cos(2 * math.pi * j / 16), 0.12 * math.sin(2 * math.pi * j / 16), 0.38 + 0.64 * k / 9) for k in range(10) for j in range(16)]
    skinned("MFHead", sph, "head")
    skinned("MFTorso", cyl, "torso")
    sc.frame_start, sc.frame_end = 1, NF
    sc.frame_set(1)
    bpy.context.view_layer.objects.active = ob
    bpy.context.view_layer.update()
    return ob, names


def _mf_min_clear(ob, names, radius, fit_off):
    """Preview 1..NF; min over frames / nodes of (distance to the animated head-mesh centre - fitted radius)."""
    import mathutils
    sc = bpy.context.scene
    assert bpy.ops.miyura.act(act="analyze") == {"FINISHED"}
    bpy.ops.miyura.act(act="preview")
    pb = ob.pose.bones["head"]
    rest = mathutils.Vector(MF_CENTER)
    worst = 1e9
    for f in range(1, NF + 1):
        sc.frame_set(f)
        bpy.context.view_layer.update()
        ctr = ob.matrix_world @ pb.matrix @ pb.bone.matrix_local.inverted() @ rest
        for n in names:
            node = ob.matrix_world @ ob.pose.bones[n].head
            worst = min(worst, (node - ctr).length - radius)
    bpy.ops.miyura.act(act="preview")
    return worst


def smoke_meshfit(mod):
    import ctypes as ct
    sp = sys.modules[mod + ".sampling"]
    br = sys.modules[mod + ".bridge"]
    sc = bpy.context.scene
    ob, names = _mf_scene()
    assert bpy.ops.miyura.act(act="analyze") == {"FINISHED"}
    rep = sc.miyura.report
    m_col = re.search(r"碰撞体\s+(\d+)", rep)
    assert sp.MF > 0 and m_col and int(m_col.group(1)) == sp.MF, (sp.MF, rep)  # every collider comes from the mesh fit
    assert len(sc.miyura.chains) == MF_HAIR, len(sc.miyura.chains)
    print(f"[ok] mesh-fit analyze: {sp.MF} fitted colliders (source MESH_FIT); {rep}")

    # fitted entries straight from the rig (the head sphere's radius)
    lib = br.load_lib(sc.miyura.dll_path)
    c, *_r = sp.build_pipeline(lib, ob, sc.miyura)
    try:
        raw = lib
        fn = raw.miyura_rig_get_mesh_fit_entries
        fn.restype, fn.argtypes = ct.c_int32, [ct.c_void_p, ct.c_void_p, ct.c_size_t, ct.POINTER(ct.c_size_t)]
        n = ct.c_size_t(0)
        fn(c, None, 0, ct.byref(n))
        buf = (ct.c_uint32 * (12 * n.value))()
        assert fn(c, buf, n.value, ct.byref(n)) == 0
        ents = [list(buf[12 * i:12 * i + 12]) for i in range(n.value)]
        bones = [b.name for b in ob.data.bones]
        fitted = {bones[e[0]]: e for e in ents if e[1] == 0}
        assert {"head", "torso"} <= set(fitted), fitted.keys()
        assert not any(bones[e[0]].startswith("hair_") for e in ents), "hair bones have no skin weights"
        radius = struct.unpack("<f", struct.pack("<I", fitted["head"][4]))[0]
        src = ct.c_uint32(0)
        for i in range(sp.MF):
            lib.get_collider_source(c, i, br.by(src))
            assert src.value == 3, src.value
    finally:
        lib.destroy(c)
    assert 0.12 < radius < 0.16, radius
    print(f"[ok] fitted head collider radius {radius:.4f} m (mesh sphere radius 0.15)")

    # 本段测碰撞而非铰链 / 刚度：头发预设恢复宽铰链（±90°，后默认收窄为 ±0.2），并把刚度设为 0
    # （后默认刚度足以让发丝维持静止形状，对照组摆不进头部），使对照组的头发能弯进头部
    p = sc.miyura
    for tpl in ("long_hair", "accessory"):
        p.template = tpl
        p.stiffness = 0.0
        for k in ("hinge_min[0]", "hinge_min[1]"):
            setattr(p, br.pid(k), -1.5708)
        for k in ("hinge_max[0]", "hinge_max[1]"):
            setattr(p, br.pid(k), 1.5708)
        assert bpy.ops.miyura.act(act="apply") == {"FINISHED"}
    # control: same scene and skin (same bone classification), only the mesh-fit call skipped -> no body colliders
    lib = br.load_lib(p.dll_path)
    fit_fn = lib.fit_mesh_colliders
    lib.fit_mesh_colliders = lambda *a: None
    try:
        assert bpy.ops.miyura.act(act="analyze") == {"FINISHED"} and sp.MF == 0
        ctl = _mf_min_clear(ob, names, radius, True)
    finally:
        lib.fit_mesh_colliders = fit_fn
    fit = _mf_min_clear(ob, names, radius, False)
    print(f"[info] hair nodes min (distance to head centre - fitted radius): without fit {ctl:.4f} m, with fit {fit:.4f} m")
    assert ctl < -0.02, ctl  # without body colliders the strands pass through the head mesh
    assert fit >= -0.01, fit  # fitted collider keeps them out (tolerance for the solver soft push-out)

    def _bake():
        sc.frame_set(1)
        assert bpy.ops.miyura.act(act="bake") == {"FINISHED"}
        cs = sim_curves(ob, tuple(f'"{n}"' for n in names))
        assert len(cs) == MF_HAIR * MF_NODES * 4, len(cs)
        assert all(math.isfinite(v) for _, _, co in cs for v in co)
        return cs

    assert sp.MF > 0
    c1 = _bake()
    c2 = _bake()
    assert c1 == c2, "two mesh-fit bakes differ"
    print("[ok] mesh-fit bake x2 bit-identical")


def smoke_panel011(mod):
    """panel alignment: every new control is drawn, defaults are a no-op, panel export -> asset mode -> bake is
    bit-identical to direct analysis, advanced JSON / suggestions / X4 / diag / warmup / grab / dynamic colliders work."""
    sp = sys.modules[mod + ".sampling"]
    pv = sys.modules[mod + ".preview"]
    ui = sys.modules[mod + ".ui"]
    for o in list(bpy.data.objects):
        bpy.data.objects.remove(o)
    sc = bpy.context.scene
    p = sc.miyura
    sp.EX.clear()
    p.ground_plane = False
    ob = make_rig()
    assert not p.asset_on and sp._ex(p) == {}, sp._ex(p)  # defaults: no advanced config at all
    names = [b.name for b in ob.pose.bones if b.name.startswith(("hair_", "skirt_"))]
    rec = []
    _icons = {i.identifier for i in bpy.types.UILayout.bl_rna.functions["label"].parameters["icon"].enum_items}

    class _L:
        def __getattr__(s, k):
            def f(*a, **kw):
                assert kw.get("icon", "NONE") in _icons, f"invalid icon {kw['icon']!r} in {k}()"
                if k == "prop" and len(a) > 1: rec.append(a[1])
                if k == "operator" and "act" in kw: rec.append("op:" + kw["act"])
                return _L()
            return f

    def draw_all():
        rec.clear()
        for pt in ui._CL:
            if isinstance(pt, type) and issubclass(pt, bpy.types.Panel):
                pt.draw(types.SimpleNamespace(layout=_L()), bpy.context)
        return set(rec)

    p.show_x4 = p.show_dbg = p.show_diag = True
    assert bpy.ops.miyura.act(act="analyze") == {"FINISHED"}
    got = draw_all()
    want = {"asset_path", "asset_rest", "exp_path", "exp_hex", "exp_nosrc", "mesh_fit_tapered", "skirt_g10", "up_on",
            "warmup", "prof", "bf_x", "sf_x", "cff_x", "mc_ov", "nforce", "pause", "diag_res", "adv_txt"}
    assert want <= got, sorted(want - got)
    print(f"[ok] 0.1.1 panel: {len(want)} new props drawn, defaults produce no advanced config")

    def bake(tag, ref=None):
        sc.frame_set(1)
        assert bpy.ops.miyura.act(act="bake") == {"FINISHED"}, tag
        cs = sim_curves(ob)
        assert len(cs) == len(names) * 4 and all(math.isfinite(v) for _, _, co in cs for v in co), tag
        if ref is not None:
            assert (cs == ref), f"{tag}: differs from direct analysis"
        return cs

    base = bake("direct")
    p.exp_path = os.path.join(os.environ["BLENDER_USER_RESOURCES"], "panel.miyura")
    assert bpy.ops.miyura.act(act="exp_asset") == {"FINISHED"} and os.path.getsize(p.exp_path) > 0
    p.asset_path = ""
    try:
        bpy.ops.miyura.act(act="asset_on")
        raise AssertionError("asset_on without a path must fail")
    except RuntimeError:
        pass
    assert not p.asset_on
    p.asset_path = p.exp_path
    assert bpy.ops.miyura.act(act="asset_on") == {"FINISHED"} and p.asset_on and p.asset_info, p.asset_info
    draw_all()
    bake("asset mode", base)
    assert bpy.ops.miyura.act(act="asset_off") == {"FINISHED"} and not p.asset_on
    print(f"[ok] panel export -> asset mode bake bit-identical ({os.path.getsize(p.exp_path)} B .miyura)")

    assert bpy.ops.miyura.act(act="adv_new") == {"FINISHED"} and p.adv_txt in bpy.data.texts
    assert bpy.ops.miyura.act(act="x2_sug") == {"FINISHED"}
    assert bpy.ops.miyura.act(act="ref_sug") == {"FINISHED"}
    adv = json.loads(bpy.data.texts[p.adv_txt].as_string())
    assert "x2" in adv and "ref" in adv, adv
    adv.pop("ref")  # explicit reference bones need preset blend_weight > 0 (rig 412)
    tgt = bpy.data.objects.new("SmokeGrab", None)
    sc.collection.objects.link(tgt)
    tgt.location = (0.3, 0.1, 0.7)
    ball = bpy.data.objects.new("SmokeBall", None)
    sc.collection.objects.link(ball)
    for f in (1, NF):
        ball.location = (0.25, -0.2 + 0.4 * (f > 1), 0.9)
        ball.keyframe_insert("location", frame=f)
    def put(d):
        bpy.data.texts[p.adv_txt].clear()
        bpy.data.texts[p.adv_txt].write(json.dumps(d))

    put(adv)
    assert bake("x2") != base
    hair_tip = f"hair_0_{NODES - 1}_L"
    p.x10_max_targets_per_frame = 4.0  # X10 instance parameter (default 0 = off)
    adv.update(grab=[[hair_tip, "SmokeGrab", 1.0, -1.0, 0]])
    put(adv)
    c_grab = bake("x2 + grab")
    assert c_grab != base
    adv.update(dyn=[["SmokeBall", 1, 0.08, 0.0]])
    put(adv)
    c_dyn = bake("x2 + grab + dyn")
    assert c_dyn == bake("x2 + grab + dyn #2"), "dynamic collider bake not repeatable"
    print(f"[ok] advanced JSON: {len(adv['x2'])} suggested X2 links, grab, dynamic collider bakes finite + repeatable")

    assert bpy.ops.miyura.act(act="diag") == {"FINISHED"} and p.diag_txt.count("\n") > 5, p.diag_txt
    draw_all()
    with bpy.context.temp_override(selected_pose_bones=[ob.pose.bones["head"]]):
        assert bpy.ops.miyura.act(act="x4_add") == {"FINISHED"}
    e = bpy.data.objects["SX4_head"]
    assert e.parent == ob and e.parent_bone == "head" and e["miyura_x4"] == 2, dict(e)
    bpy.context.view_layer.objects.active = e
    draw_all()
    bpy.context.view_layer.objects.active = ob
    bake("x4")
    print(f"[ok] diag ({p.diag_txt.count(chr(10)) + 1} lines), X4 shape added on head")

    try:
        bpy.ops.miyura.act(act="warm")
        raise AssertionError("warmup without preview must fail")
    except RuntimeError:
        pass
    p.warmup, p.mc_ov, p.nforce = 2, 1.0, (0.0, 0.0, -0.5)
    bpy.ops.miyura.act(act="preview")
    assert pv.is_active()
    assert bpy.ops.miyura.act(act="warm") == {"FINISHED"}
    for f in range(1, 10):
        sc.frame_set(f)
    q = [tuple(ob.pose.bones[n].rotation_quaternion) for n in names]
    assert all(math.isfinite(v) for t in q for v in t)
    p.pause = 1
    sc.frame_set(10)
    sc.frame_set(11)
    p.pause = 0
    bpy.ops.miyura.act(act="preview")
    assert not pv.is_active()
    p.warmup, p.mc_ov, p.nforce = 0, -1.0, (0.0, 0.0, 0.0)
    p.x10_max_targets_per_frame = 0.0
    p.adv_txt = ""
    bpy.data.objects.remove(e)
    assert sp._ex(p) == {}
    bake("defaults restored", base)
    print("[ok] warmup / move_cancel override / node forces / pause preview; defaults restored -> baseline bake")


if bpy is None:
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    z = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "build", "dist")
    if os.path.isdir(z):  # a directory: take the newest zip in it
        z = max(glob.glob(os.path.join(z, "*.zip")), key=os.path.getmtime)
    sys.exit(launch(sys.argv[1], z))
else:
    smoke(sys.argv[sys.argv.index("--") + 1])
