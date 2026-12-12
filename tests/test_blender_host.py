#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Automated verification and benchmark test for hosts/blender/miyura_blender."""
import ast
import ctypes as ct
import glob
import importlib.util
import json
import os
import re
import shutil
import sys
import tempfile
import unittest
import numpy as np

REPO_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG_DIR = os.path.join(REPO_ROOT, "hosts", "blender", "miyura_blender")
HOSTS_BLENDER_DIR = os.path.join(REPO_ROOT, "hosts", "blender")

if len(sys.argv) > 1 and os.path.isfile(sys.argv[1]):
    os.environ["MIYURA_RIG_DLL"] = os.path.abspath(sys.argv[1])
    sys.argv = [sys.argv[0]]


# ============================================================================
# Realistic Mock Blender Python API (bpy)
# ============================================================================
class _PropDef:
    def __init__(self, kind, **kw):
        self.kind = kind
        self.kw = kw

    def make_default(self):
        if self.kind == "collection":
            return _MockCollection(self.kw["type"])
        if self.kind == "pointer":
            return self.kw["type"]()
        if self.kind == "float_vec":
            return [0.0] * self.kw.get("size", 3)
        if "default" in self.kw:
            return self.kw["default"]
        return {"bool": False, "int": 0, "float": 0.0, "string": "", "enum": ""}[self.kind]


class _MockCollection(list):
    def __init__(self, item_cls):
        super().__init__()
        self._cls = item_cls

    def add(self):
        it = self._cls()
        self.append(it)
        return it


class _MockPropertyGroup:
    def __init__(self):
        object.__setattr__(self, "_ready", False)
        defs = {}
        for cls in reversed(type(self).__mro__):
            for k, p in getattr(cls, "__annotations__", {}).items():
                if isinstance(p, _PropDef):
                    defs[k] = p
                    object.__setattr__(self, k, p.make_default())
        object.__setattr__(self, "_prop_defs", defs)
        object.__setattr__(self, "_ready", True)

    def __setattr__(self, name, value):
        if getattr(self, "_ready", False):
            p = self._prop_defs.get(name)
            if p is not None:
                if p.kind == "enum":
                    items = p.kw.get("items")
                    if callable(items):
                        valid = {it[0] for it in items(self, None)}
                        if value not in valid:
                            raise TypeError(f"enum {name!r}: {value!r} not in {sorted(valid)}")
                    elif isinstance(items, (list, tuple)):
                        valid = {it[0] for it in items}
                        if value not in valid:
                            raise TypeError(f"enum {name!r}: {value!r} not in {sorted(valid)}")
                object.__setattr__(self, name, value)
                upd = p.kw.get("update")
                if callable(upd):
                    upd(self, None)
                return
        object.__setattr__(self, name, value)


class _MockOperator:
    def __init__(self):
        self.reports = []
        for k, p in getattr(type(self), "__annotations__", {}).items():
            if isinstance(p, _PropDef):
                setattr(self, k, p.make_default())

    def report(self, level, msg):
        self.reports.append((level, msg))


class _MockPanel:
    def __init__(self, layout):
        self.layout = layout


class _MockUILayout:
    def __init__(self, root=None):
        self.root = root if root is not None else self
        self.props = []
        self.labels = []
        self.ops = []
        self.enabled = True
        self.alert = False
        self.texts = []
        self.lists = []
        self.icons = []

    def _child(self):
        c = _MockUILayout(self.root)
        return c

    def column(self, **kw):
        return self._child()

    def row(self, **kw):
        return self._child()

    def box(self, **kw):
        return self._child()

    def split(self, **kw):
        return self._child()

    def separator(self, **kw):
        pass

    def prop(self, obj, name, **kw):
        self.root.props.append((name, self.enabled))
        self.root.texts.append((name, kw.get("text")))

    def label(self, text="", **kw):
        self.root.labels.append(text)
        self.root.icons.append(kw.get("icon", "NONE"))

    def operator(self, idname, text="", **kw):
        op = _MockOperator()
        self.root.ops.append((idname, text, op))
        op._kw = kw
        op._enabled = self.enabled
        return op

    def template_list(self, listtype, list_id, data, propname, active_data, active_prop, **kw):
        self.root.lists.append((listtype, propname, active_prop, kw))


class _MockKeyframePoints:
    def __init__(self):
        self.co = np.empty(0, dtype=np.float32)

    def __len__(self):
        return len(self.co) // 2

    def clear(self):
        self.co = np.empty(0, dtype=np.float32)

    def add(self, n):
        old = self.co
        if not len(old):
            self.co = np.empty(2 * n, dtype=np.float32)
        else:
            self.co = np.zeros(len(old) + 2 * n, dtype=np.float32)
            self.co[:len(old)] = old

    def foreach_set(self, attr, buf):
        if attr != "co":
            raise ValueError(attr)
        arr = np.asarray(buf, dtype=np.float32).ravel()
        assert len(arr) == len(self.co), f"size mismatch: {len(arr)} vs {len(self.co)}"
        self.co[:] = arr

    def foreach_get(self, attr, buf):
        if attr != "co":
            raise ValueError(attr)
        buf[:] = self.co


class _MockFCurve:
    def __init__(self, data_path, index=0, action_group=""):
        self.data_path = data_path
        self.array_index = index
        self.group = action_group
        self.keyframe_points = _MockKeyframePoints()
        self.updated = 0

    def update(self):
        self.updated += 1


class _MockFCurves(list):
    def __init__(self):
        super().__init__()
        self._by_key = {}

    def find(self, data_path, index=0):
        return self._by_key.get((data_path, index))

    def new(self, data_path, index=0, action_group=""):
        fc = _MockFCurve(data_path, index=index, action_group=action_group)
        self.append(fc)
        self._by_key[(data_path, index)] = fc
        return fc

    def remove(self, fc):
        super().remove(fc)
        self._by_key.pop((fc.data_path, fc.array_index), None)


class _MockAction(dict):
    def __init__(self, name):
        super().__init__()
        self.name = name
        self.fcurves = _MockFCurves()


class _MockAnimData:
    def __init__(self):
        self.action = None


class _MockBone:
    def __init__(self, name, parent, head, tail, mat_row_major, use_deform=True):
        self.name = name
        self.parent = parent
        self.head_local = np.asarray(head, dtype=np.float32)
        self.tail_local = np.asarray(tail, dtype=np.float32)
        self.matrix_local = np.asarray(mat_row_major, dtype=np.float32).reshape(4, 4)
        self.length = float(np.linalg.norm(self.tail_local - self.head_local))
        self.use_deform = use_deform


class _MockBoneCollection(list):
    def __init__(self, items=()):
        super().__init__(items)
        self._by_name = {b.name: b for b in self}

    def append(self, b):
        super().append(b)
        self._by_name[b.name] = b

    def get(self, key, default=None):
        return self._by_name.get(key, default)

    def __getitem__(self, key):
        if isinstance(key, str):
            return self._by_name[key]
        return super().__getitem__(key)

    def foreach_get(self, attr, buf):
        if attr == "matrix_local":
            arr = np.stack([b.matrix_local for b in self], axis=0).reshape(-1)
        elif attr == "head_local":
            arr = np.stack([b.head_local for b in self], axis=0).reshape(-1)
        elif attr == "tail_local":
            arr = np.stack([b.tail_local for b in self], axis=0).reshape(-1)
        else:
            raise ValueError(attr)
        buf[:] = arr


class _MockConstraint:
    def __init__(self):
        self.mute = False


class _MockPoseBone:
    def __init__(self, name):
        self.name = name
        self.rotation_mode = "XYZ"
        self.constraints = []
        self.mmd_bone = None
        self._mats = None
        self._idx = 0

    @property
    def matrix(self):
        if self._mats is None:
            return np.eye(4, dtype=np.float32)
        return self._mats[self._idx].T


class _MockPoseBoneCollection(list):
    def __init__(self, items, mats_backing, quats_backing):
        super().__init__(items)
        self._mats = mats_backing
        self._quats = quats_backing
        self._by_name = {}
        for idx, pb in enumerate(self):
            pb._mats = mats_backing
            pb._idx = idx
            self._by_name[pb.name] = pb

    def get(self, key, default=None):
        return self._by_name.get(key, default)

    def __getitem__(self, key):
        if isinstance(key, str):
            return self._by_name[key]
        return super().__getitem__(key)

    def foreach_get(self, attr, buf):
        if attr == "matrix":
            buf[:] = self._mats.ravel()
        elif attr == "rotation_quaternion":
            buf[:] = self._quats.ravel()
        else:
            raise ValueError(attr)

    def foreach_set(self, attr, buf):
        if attr == "rotation_quaternion":
            self._quats[:] = np.asarray(buf, dtype=np.float32).reshape(-1, 4)
        else:
            raise ValueError(attr)


class _MockModifier:
    def __init__(self, name, mtype="SUBSURF", show_viewport=True):
        self.name = name
        self.type = mtype
        self.show_viewport = show_viewport


class _MockObject:
    def __init__(self, name, otype="ARMATURE"):
        self.name = name
        self.type = otype
        self.matrix_world = np.eye(4, dtype=np.float32)
        self.modifiers = []
        self.animation_data = None
        self.mmd_rigid = None
        self.dimensions = (0.12, 0.12, 0.12)
        self.data = None
        self.pose = None
        self.parent = None
        self.parent_type = "OBJECT"
        self.parent_bone = ""
        self.constraints = []

    def animation_data_create(self):
        if self.animation_data is None:
            self.animation_data = _MockAnimData()
        return self.animation_data


class _MockRender:
    def __init__(self):
        self.fps = 60
        self.fps_base = 1.0


class _MockScene:
    def __init__(self, objects=()):
        self.objects = list(objects)
        self.render = _MockRender()
        self.frame_start = 1
        self.frame_end = 10
        self.frame_current = 1
        self.on_frame_set = None

    def frame_set(self, f, subframe=0.0):
        self.frame_current = int(f)
        if self.on_frame_set:
            self.on_frame_set(int(f))


def _install_mock_bpy():
    import types
    bpy = types.ModuleType("bpy")
    bpy.props = types.SimpleNamespace(
        BoolProperty=lambda **kw: _PropDef("bool", **kw),
        IntProperty=lambda **kw: _PropDef("int", **kw),
        FloatProperty=lambda **kw: _PropDef("float", **kw),
        StringProperty=lambda **kw: _PropDef("string", **kw),
        EnumProperty=lambda **kw: _PropDef("enum", **kw),
        FloatVectorProperty=lambda **kw: _PropDef("float_vec", **kw),
        CollectionProperty=lambda **kw: _PropDef("collection", **kw),
        PointerProperty=lambda **kw: _PropDef("pointer", **kw),
    )

    class _SceneType:
        pass

    bpy.types = types.SimpleNamespace(
        PropertyGroup=_MockPropertyGroup,
        Operator=_MockOperator,
        Panel=_MockPanel,
        UIList=type("UIList", (), {}),
        Scene=_SceneType,
    )
    bpy.app = types.SimpleNamespace(
        handlers=types.SimpleNamespace(frame_change_post=[])
    )
    registered = []

    def _reg(cls):
        registered.append(cls)

    def _unreg(cls):
        if cls in registered:
            registered.remove(cls)

    bpy.utils = types.SimpleNamespace(
        register_class=_reg,
        unregister_class=_unreg,
        _registered=registered,
    )

    class _Actions(list):
        def new(self, name):
            a = _MockAction(name)
            self.append(a)
            return a

    class _Objects(list):
        def get(self, name, default=None):
            for o in self:
                if o.name == name:
                    return o
            return default

    bpy.data = types.SimpleNamespace(
        objects=_Objects(),
        actions=_Actions(),
    )
    sys.modules["bpy"] = bpy
    return bpy


class _RestrictData:
    def __getattr__(self, name):
        raise AttributeError(f"'{type(self).__name__}' object has no attribute '{name}'")


class _RestrictContext:
    def __getattr__(self, name):
        raise AttributeError(f"'{type(self).__name__}' object has no attribute '{name}'")


BPF = _install_mock_bpy()
if HOSTS_BLENDER_DIR not in sys.path:
    sys.path.insert(0, HOSTS_BLENDER_DIR)

_real_data = BPF.data
BPF.data = _RestrictData()
BPF.context = _RestrictContext()
try:
    import miyura_blender
    from miyura_blender import bridge, sampling, bake, preview, ui
    miyura_blender.register()
    miyura_blender.unregister()
finally:
    BPF.data = _real_data
    if hasattr(BPF, "context"):
        del BPF.context


# ============================================================================
# Synthetic Armature Builder (Blender Z-up, +Y bone axis, row-major foreach_get)
# ============================================================================
def _bone_col_matrix(head, tail):
    """Construct Blender C RNA 4x4 column-major matrix (cols: X, Y=head->tail, Z, Pos)."""
    h = np.asarray(head, dtype=np.float32)
    t = np.asarray(tail, dtype=np.float32)
    d = t - h
    ln = float(np.linalg.norm(d))
    y = d / ln if ln > 1e-6 else np.array([0.0, 1.0, 0.0], dtype=np.float32)
    ref = np.array([1.0, 0.0, 0.0], dtype=np.float32) if abs(float(y[0])) < 0.9 else np.array([0.0, 0.0, 1.0], dtype=np.float32)
    z = np.cross(ref, y)
    z /= np.linalg.norm(z)
    x = np.cross(y, z)
    m = np.eye(4, dtype=np.float32)
    m[0, :3] = x
    m[1, :3] = y
    m[2, :3] = z
    m[3, :3] = h
    return m


def _build_scene(n_chains=4, nodes_per_chain=4, total_bones=32, n_skirt=0, skirt_nodes=3):
    """Build a synthetic Blender scene with armature, chains, collider, and mesh modifier."""
    BPF.data.objects.clear()
    BPF.data.actions.clear()
    sampling.OV["add"].clear()
    sampling.OV["rem"].clear()
    sampling.OV["grp"].clear()
    sampling.OV["pre"].clear()
    sampling.OV["nocol"].clear()

    bones = _MockBoneCollection()
    p_bones = []
    rest_mats = []

    def add_b(name, parent, head, tail):
        mat = _bone_col_matrix(head, tail)
        b = _MockBone(name, parent, head, tail, mat)
        bones.append(b)
        pb = _MockPoseBone(name)
        p_bones.append(pb)
        rest_mats.append(mat)
        return b

    root = add_b("root", None, (0.0, 0.0, 0.0), (0.0, 0.0, 0.5))
    anim_bones = [root]
    if n_skirt > 0:
        waist_b = add_b("waist", root, (0.0, 0.0, 0.5), (0.0, 0.0, 0.9))
        anim_bones.append(waist_b)
        head_b = add_b("head", waist_b, (0.0, 0.0, 0.9), (0.0, 0.0, 1.5))
        for k in range(n_skirt):
            ang = 2.0 * float(np.pi) * k / n_skirt
            cx, cy = 0.15 * float(np.cos(ang)), 0.15 * float(np.sin(ang))
            par = waist_b
            for j in range(skirt_nodes):
                z0 = 0.85 - 0.10 * j
                z1 = 0.85 - 0.10 * (j + 1)
                par = add_b(f"skirt_{k}_{j}", par, (cx, cy, z0), (cx, cy, z1))
    else:
        head_b = add_b("head", root, (0.0, 0.0, 0.5), (0.0, 0.0, 1.5))
    anim_bones.append(head_b)

    for c in range(n_chains):
        par = head_b
        x0 = 0.25 + 0.06 * c
        for j in range(nodes_per_chain):
            z0 = 1.4 - 0.12 * j
            z1 = 1.4 - 0.12 * (j + 1)
            par = add_b(f"hair_{c}_{j}_L", par, (x0, 0.0, z0), (x0, 0.0, z1))

    # Mark root(waist) and head as animated anchor bones, and fill remaining helper bones
    act = BPF.data.actions.new("BaseAnim")
    for b in anim_bones:
        act.fcurves.new(f'pose.bones["{b.name}"].location', index=0)
    while len(bones) < total_bones:
        idx = len(bones)
        b = add_b(f"helper_{idx}", root, (-0.5, 0.0, 0.1 * idx), (-0.5, 0.0, 0.1 * idx + 0.1))
        act.fcurves.new(f'pose.bones["{b.name}"].location', index=0)

    n = len(bones)
    rest_arr = np.stack(rest_mats, axis=0).astype(np.float32)
    pose_mats = rest_arr.copy()
    quats = np.zeros((n, 4), dtype=np.float32)
    quats[:, 0] = 1.0

    arm = _MockObject("TestArm", "ARMATURE")
    arm.data = type("D", (), {"bones": bones})()
    arm.pose = type("P", (), {"bones": _MockPoseBoneCollection(p_bones, pose_mats, quats)})()
    arm.animation_data_create().action = act
    BPF.data.objects.append(arm)

    # Add two PMX kinematic collider rigid bodies on head (sphere + box on the same bone)
    col_obj = _MockObject("HeadCollider", "EMPTY")
    col_obj.mmd_rigid = type(
        "RB", (), {"bone": "head", "type": "0", "shape": "SPHERE", "size": (0.08, 0.08, 0.08)}
    )()
    col_obj.dimensions = (0.16, 0.16, 0.16)
    col_obj.matrix_world[:3, 3] = [0.0, 0.0, 1.0]
    BPF.data.objects.append(col_obj)

    box_obj = _MockObject("HeadBoxCollider", "EMPTY")
    box_obj.mmd_rigid = type(
        "RB", (), {"bone": "head", "type": "0", "shape": "BOX", "size": (0.14, 0.10, 0.08)}
    )()
    box_obj.dimensions = (0.14, 0.10, 0.08)
    box_obj.matrix_world[:3, 3] = [0.0, 0.0, 0.8]
    BPF.data.objects.append(box_obj)

    # Add a Mesh object with SUBSURF modifier
    mesh_obj = _MockObject("HighPolyMesh", "MESH")
    subsurf = _MockModifier("Subsurf", "SUBSURF", show_viewport=True)
    mesh_obj.modifiers.append(subsurf)
    BPF.data.objects.append(mesh_obj)

    sc = _MockScene(objects=[arm, col_obj, box_obj, mesh_obj])
    if hasattr(BPF.types.Scene, "miyura") and isinstance(BPF.types.Scene.miyura, _PropDef):
        sc.miyura = BPF.types.Scene.miyura.make_default()
    else:
        sc.miyura = ui.MiyuraProps()
    sc.miyura.presets_json = ""
    sc.miyura.synced = ""

    def _animate_frame(f):
        pose_mats[:] = rest_arr
        dx = 0.03 * np.float32((f % 20) * 0.05)
        pose_mats[:, 3, 0] += dx

    sc.on_frame_set = _animate_frame
    ctx = type("Ctx", (), {"scene": sc, "object": arm, "selected_pose_bones": []})()
    return ctx, sc, arm, mesh_obj, subsurf, pose_mats, quats


def _draw_all(ctx):
    """Draw the main panel and every sub-panel into one recording layout."""
    lay = _MockUILayout()
    for cls in ui._CL:
        if issubclass(cls, BPF.types.Panel):
            cls(lay).draw(ctx)
    return lay


class TestBlenderHost(unittest.TestCase):
    def test_1_static_size_lines_and_ast(self):
        py_files = sorted(glob.glob(os.path.join(PKG_DIR, "*.py")))
        names = [os.path.basename(f) for f in py_files]
        self.assertEqual(
            names,
            ["__init__.py", "assets.py", "bake.py", "bridge.py", "diag.py", "preview.py", "sampling.py", "ui.py", "vrm.py"],
        )
        total_bytes = 0
        forbidden_math = {
            "quat_mul", "quat_multiply", "quat_normalize", "ortho_matrix",
            "orthonormalize", "euler_to_quat", "quat_to_matrix", "matrix_to_quat",
        }
        for path in py_files:
            with open(path, "rb") as f:
                raw = f.read()
            sz = len(raw)
            lines = raw.splitlines()
            if os.path.basename(path) == "ui.py":
                # Owner ruling: panel layout code (ui.py) is counted separately: <= 40 KB, < 600 lines.
                self.assertLess(sz, 40960, f"ui.py {sz} bytes")
                self.assertLess(len(lines), 600, f"ui.py {len(lines)} lines")
            else:
                total_bytes += sz
                self.assertLess(len(lines), 300, f"{path} exceeds 300 lines ({len(lines)})")
            text = raw.decode("utf-8")
            self.assertNotIn("keyframe_insert", text, f"Forbidden keyframe_insert in {path}")
            tree = ast.parse(text, filename=path)
            for node in ast.walk(tree):
                if isinstance(node, ast.Attribute):
                    self.assertNotEqual(node.attr, "keyframe_insert")
                elif isinstance(node, ast.FunctionDef):
                    self.assertNotIn(node.name.lower(), forbidden_math)

        # ruling: the logic budget is 56 KB (57,344 B), with assets.py / diag.py split out
        print(f"\n[Static Check] 8 logic modules total = {total_bytes} bytes (< 57344 B)")
        self.assertLess(total_bytes, 57344, f"Total bytes {total_bytes} >= 57344")

    def test_2_register_metadata_and_ui_tiers(self):
        real_data = BPF.data
        BPF.data = _RestrictData()
        BPF.context = _RestrictContext()
        try:
            miyura_blender.register()
            miyura_blender.unregister()
        finally:
            BPF.data = real_data
            if hasattr(BPF, "context"):
                del BPF.context
        miyura_blender.register()
        try:
            self.assertTrue(hasattr(BPF.types.Scene, "miyura"))
            meta = bridge.get_param_meta()
            self.assertGreaterEqual(len(meta), 20)
            basic_names, adv_names = [], []
            for m, nm, _, grp_zh, label_zh in meta:
                self.assertTrue(grp_zh and any(ord(c) > 127 for c in grp_zh), f"missing zh group for {nm}: {grp_zh!r}")
                self.assertTrue(label_zh and any(ord(c) > 127 for c in label_zh), f"missing zh label for {nm}: {label_zh!r}")
                self.assertNotEqual(label_zh, nm)
                pid = bridge.pid(nm)
                pdef = ui.MiyuraProps.__annotations__[pid]
                self.assertEqual(pdef.kw.get("name"), label_zh)
                if pdef.kind == "float":
                    self.assertEqual(pdef.kw.get("precision"), 5)
                (basic_names if m.tier == 0 else adv_names).append(pid)
            self.assertIn("presets_json", ui.MiyuraProps.__annotations__)
            self.assertIn("synced", ui.MiyuraProps.__annotations__)
            self.assertGreater(len(basic_names), 0)
            self.assertGreater(len(adv_names), 0)

            with open(os.path.join(PKG_DIR, "presets", "ui_zh.json"), encoding="utf-8") as f:
                ui_zh = json.load(f)
            self.assertEqual(ui.MIYURA_PT_main.bl_label, ui_zh["title"])

            ctx, sc, arm, _, _, _, _ = _build_scene()
            self.assertIsInstance(ui._items(None), list)
            items = ui._items(sc.miyura)
            self.assertEqual([it[0] for it in items[:7]], ["skirt", "long_hair", "short_hair", "ponytail", "accessory", "breast", "ribbon"])
            self.assertEqual([it[1] for it in items[:7]], ["裙摆", "长发", "短发", "马尾", "饰品", "胸部", "丝带布条"])
            self.assertEqual(ui._items(None), items)

            # Panel draw (all sections): before analysis, groups not yet present
            sc.miyura.show_adv = False
            layout0 = _draw_all(ctx)
            op_texts0 = {txt for _, txt, _ in layout0.ops}
            for btn in ("分析骨架", "开始预览", "重置", "烘焙到关键帧", "恢复内置预设"):
                self.assertIn(btn, op_texts0)
            self.assertEqual(layout0.lists, [])

            # Analyse -> groups appear; basic params drawn, advanced hidden while folded
            op = ui.MIYURA_OT_act()
            op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            sc.miyura.show_adv = False
            sc.miyura.show_ext = False
            layout1 = _draw_all(ctx)
            drawn1 = {name for name, _ in layout1.props}
            self.assertEqual(layout1.lists[0][:3], ("MIYURA_UL_groups", "groups", "grp_idx"))
            for bn in basic_names:
                self.assertIn(bn, drawn1)
            for an in adv_names:
                self.assertNotIn(an, drawn1)
            self.assertIn("运动", layout1.labels)
            self.assertNotIn("湍流", layout1.labels)

            # Advanced + extension folds open -> every per-preset/extension param drawn with its rig label
            sc.miyura.show_adv = True
            sc.miyura.show_ext = True
            layout2 = _draw_all(ctx)
            drawn2 = {name for name, _ in layout2.props}
            for an in adv_names:
                self.assertIn(an, drawn2)
            self.assertIn("湍流", layout2.labels)
            self.assertIn("铰链限位", layout2.labels)
            texts2 = dict(layout2.texts)
            for m, nm, _, grp_zh, label_zh in meta:
                shown = texts2[bridge.pid(nm)]
                # long names are drawn as a label line above a full-width field (no truncation)
                self.assertTrue(shown.startswith(label_zh) or (shown == "" and any(t.startswith(label_zh) for t in layout2.labels)), (nm, shown))

            # Invalid enum rejected; valid template triggers update -> synced & apply via Operator
            with self.assertRaises(TypeError):
                sc.miyura.template = "twintails"
            sc.miyura.template = "ponytail"
            self.assertEqual(sc.miyura.synced, "ponytail")
            self.assertAlmostEqual(sc.miyura.stiffness, 0.05, delta=1e-6)
            op = ui.MIYURA_OT_act()
            op.act = "apply"
            res = op.execute(ctx)
            self.assertEqual(res, {"FINISHED"}, f"reports={op.reports}")
            self.assertGreater(len(sc.miyura.chains), 0)
        finally:
            miyura_blender.unregister()

    def test_3_pipeline_chains_and_manual_overrides(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, _ = _build_scene(n_chains=3, nodes_per_chain=4, total_bones=20)
            op = ui.MIYURA_OT_act()
            op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertEqual(len(sc.miyura.chains), 3)
            self.assertIn("链 3/0", sc.miyura.report)
            self.assertEqual(sc.miyura.chains[0].preset, "长发")

            # Rebind chain 0 to rule 'skirt'
            sc.miyura.chain_idx = 0
            sc.miyura.target_rule = "skirt"
            op.act = "rebind"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertEqual(sc.miyura.chains[0].preset, "裙摆")

            # Remove chain 0 and re-add
            op.act = "rem"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertEqual(len(sc.miyura.chains), 2)

            ctx.selected_pose_bones = [arm.pose.bones[2]]
            op.act = "add"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            self.assertEqual(len(sc.miyura.chains), 3)
        finally:
            miyura_blender.unregister()

    def test_4_realtime_preview_and_hot_update(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, quats = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
            sc.miyura.disc_policy = "1"
            init_quats = quats.copy()
            fcurve_count_before = len(arm.animation_data.action.fcurves)

            cnt = preview.start_preview(ctx, sc.miyura)
            self.assertTrue(preview.is_active())
            self.assertEqual(cnt.built, 2)
            self.assertIn(preview._on_frame, BPF.app.handlers.frame_change_post)

            for f in (1, 2, 3, 4):
                sc.frame_set(f)
                for h in list(BPF.app.handlers.frame_change_post):
                    h(sc)

            self.assertIsNotNone(preview.last_stats())
            # Driven bone quaternions updated, no new FCurves created
            self.assertFalse(np.allclose(quats, init_quats))
            self.assertEqual(len(arm.animation_data.action.fcurves), fcurve_count_before)

            # Frame jump triggers cache miss -> auto_reanchor handles cleanly
            sc.frame_set(500)
            for h in list(BPF.app.handlers.frame_change_post):
                h(sc)
            self.assertEqual(preview._S["err"], "")

            # Request explicit reset
            preview.request_reset()
            sc.frame_set(501)
            for h in list(BPF.app.handlers.frame_change_post):
                h(sc)
            self.assertEqual(preview.last_stats().rst, 1)

            # Hot update parameter call: since the library implements real hot update (same ctx = no-op update, OK)
            ok = preview.update_params(sc.miyura)
            self.assertTrue(ok)
            self.assertFalse(preview._S.get("rebuild_needed"))

            # Stop preview -> handler removed and bone rotations/modes restored
            preview.stop_preview()
            self.assertFalse(preview.is_active())
            self.assertNotIn(preview._on_frame, BPF.app.handlers.frame_change_post)
            np.testing.assert_allclose(quats, init_quats, atol=1e-7)
            for pb in arm.pose.bones:
                self.assertEqual(pb.rotation_mode, "XYZ")
        finally:
            miyura_blender.unregister()

    def test_5_modifier_restoration_on_exception(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, mesh_obj, subsurf, _, _ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=12)
            sc.frame_start = 1
            sc.frame_end = 5
            sc.frame_current = 3
            observed_during_sample = []

            def _failing_frame_set(f):
                observed_during_sample.append(subsurf.show_viewport)
                if f == 3:
                    raise RuntimeError("Injected frame_set failure")

            sc.on_frame_set = _failing_frame_set
            with self.assertRaises(RuntimeError):
                bake.run_bake(ctx, sc.miyura)

            # During sampling show_viewport must have been False; after exception it must be True
            self.assertTrue(len(observed_during_sample) >= 3)
            self.assertTrue(all(v is False for v in observed_during_sample[:-1]))
            self.assertTrue(subsurf.show_viewport)
            self.assertEqual(sc.frame_current, 3)
        finally:
            miyura_blender.unregister()

    def test_6_offline_bake_and_300bone_2000frame_benchmark(self):
        miyura_blender.register()
        try:
            # 300-bone scene, 32 chains x 8 bones = 256 chain bones, 2000 frames
            ctx, sc, arm, _, subsurf, pose_mats, _ = _build_scene(
                n_chains=32, nodes_per_chain=8, total_bones=300
            )
            # Compute reference 20-frame output directly from miyura_rig session before bake writes FCurves
            lib, rctx, sess, nb, no, ob, dt, _ = sampling.open_session(sc, arm, sc.miyura, False)
            try:
                nf = 20
                mats = np.empty((nf, nb * 16), dtype=np.float32)
                aws = np.empty((nf, 16), dtype=np.float32)
                oq = np.empty((nf, no * 4), dtype=np.float32)
                fi = np.zeros(nf, dtype=bridge.FRAME_INFO_DTYPE)
                fi["struct_size"] = 40
                fi["f"] = bridge.FFLAG_TS | (bridge.FFLAG_TURB * sc.miyura.wind_turb)
                fi["i"] = np.arange(1, nf + 1, dtype=np.int64)
                fi["dt"] = dt
                fi["ts"] = sc.miyura.time_scale
                fi["bw"] = sc.miyura.blend_weight
                fi["w"] = np.asarray(sc.miyura.wind, dtype=np.float32)
                for i in range(nf):
                    sc.frame_set(1 + i)
                    sampling.sample_pose_frame(arm, mats[i])
                    sampling.read_arm_world(arm, aws[i])
                st = bridge.ns(bridge.FrameStats)
                lib.session_bake_offline(
                    sess, mats.ctypes.data, aws.ctypes.data, fi.ctypes.data,
                    nf, oq.ctypes.data, None, bridge.by(st)
                )
            finally:
                lib.session_destroy(sess)
                lib.destroy(rctx)

            sc.frame_start = 1
            sc.frame_end = 2000
            res = bake.run_bake(ctx, sc.miyura)

            self.assertTrue(subsurf.show_viewport)
            self.assertEqual(res["n_chains"], 32)
            self.assertEqual(res["n_bones"], 256)
            self.assertEqual(res["n_frames"], 2000)
            print(
                f"[Benchmark 300b x 2000f] Blender eval={res['t_blender_ms']:.2f} ms | "
                f"Host glue={res['t_glue_ms']:.2f} ms | miyura_rig={res['t_rig_ms']:.2f} ms | "
                f"max_fk_pos_error={res['max_fk_pos_error']:.6f}"
            )

            act = arm.animation_data.action
            b0_idx = int(ob[0])
            b0_name = arm.pose.bones[b0_idx].name
            for ax in range(4):
                fc = act.fcurves.find(f'pose.bones["{b0_name}"].rotation_quaternion', index=ax)
                self.assertIsNotNone(fc)
                self.assertEqual(len(fc.keyframe_points), 2000)
                co = fc.keyframe_points.co.reshape(2000, 2)
                np.testing.assert_array_equal(co[:nf, 0], np.arange(1, nf + 1, dtype=np.float32))
                np.testing.assert_array_equal(co[:nf, 1], oq[:, ax])
        finally:
            miyura_blender.unregister()

    def test_7_manifest_and_bl_info(self):
        try:
            import tomllib
        except ImportError:
            self.skipTest("tomllib needs Python 3.11+")
        with open(os.path.join(PKG_DIR, "blender_manifest.toml"), "rb") as f:
            m = tomllib.load(f)
        for k in ("schema_version", "id", "version", "name", "tagline", "maintainer", "type",
                  "blender_version_min", "license", "platforms", "permissions"):
            self.assertIn(k, m, k)
        self.assertEqual(m["schema_version"], "1.0.0")
        self.assertEqual(m["type"], "add-on")
        self.assertEqual(m["id"], "miyura_blender")
        self.assertRegex(m["version"], r"^\d+\.\d+\.\d+$")
        self.assertLessEqual(len(m["tagline"]), 64)
        self.assertFalse(m["tagline"].endswith("."))
        self.assertEqual(m["license"], ["SPDX:GPL-3.0-or-later"])
        self.assertEqual(m["platforms"], ["windows-x64"])
        self.assertIsInstance(m["permissions"], dict)
        for why in m["permissions"].values():
            self.assertLessEqual(len(why), 64)
            self.assertFalse(why.endswith("."))
        bi = miyura_blender.bl_info
        for k in ("name", "author", "version", "blender", "location", "description", "category"):
            self.assertIn(k, bi, k)
        self.assertEqual(".".join(map(str, bi["version"])), m["version"])
        self.assertEqual(bi["name"], m["name"])
        # no absolute imports of the package itself: every import must be relative
        for path in glob.glob(os.path.join(PKG_DIR, "*.py")):
            with open(path, encoding="utf-8") as f:
                src = f.read()
            for node in ast.walk(ast.parse(src)):
                if isinstance(node, ast.ImportFrom) and node.level == 0:
                    self.assertNotIn("miyura_blender", node.module or "")

    def test_8_path_resolution_priority(self):
        env_dll = "MIYURA_RIG_DLL"
        saved = os.environ.pop(env_dll, None)
        saved_new = os.environ.pop("MIYURA_DLL", None)
        tmp = tempfile.mkdtemp(prefix="miyura_pkg_")

        def load(pkg):
            spec = importlib.util.spec_from_file_location("_bridge_probe", os.path.join(pkg, "bridge.py"))
            mod = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(mod)
            return mod

        norm = lambda p: os.path.normcase(os.path.abspath(p))
        try:
            pkg = os.path.join(tmp, "miyura_blender")
            os.makedirs(pkg)
            shutil.copy(os.path.join(PKG_DIR, "bridge.py"), pkg)
            # 1. nothing bundled -> falls back to the repository paths (here: relative to tmp, so just the suffix)
            b = load(pkg)
            self.assertTrue(norm(b.default_dll_path()).endswith(os.path.normcase(os.path.join("build", "msvc", "Release", "miyura.dll"))))
            self.assertTrue(norm(b.default_presets_dir()).endswith(os.path.normcase(os.path.join("rig", "presets"))))
            # 2. dev layout: presets/ui_zh.json alone (without naming_rules.json) still falls back to rig/presets
            os.makedirs(os.path.join(pkg, "presets"))
            with open(os.path.join(pkg, "presets", "ui_zh.json"), "wb"):
                pass
            b = load(pkg)
            self.assertTrue(norm(b.default_presets_dir()).endswith(os.path.normcase(os.path.join("rig", "presets"))))
            self.assertNotEqual(norm(b.default_presets_dir()), norm(os.path.join(pkg, "presets")))
            # 3. packaged layout: bundled lib/ + presets/naming_rules.json + presets/ui_zh.json win over fallback
            os.makedirs(os.path.join(pkg, "lib"))
            with open(os.path.join(pkg, "lib", "miyura.dll"), "wb"):
                pass
            with open(os.path.join(pkg, "presets", "naming_rules.json"), "wb"):
                pass
            b = load(pkg)
            self.assertEqual(norm(b.default_dll_path()), norm(os.path.join(pkg, "lib", "miyura.dll")))
            self.assertEqual(norm(b.default_presets_dir()), norm(os.path.join(pkg, "presets")))
            # 4. explicit MIYURA_RIG_DLL / MIYURA_DLL overrides the bundled copy
            os.environ[env_dll] = os.path.join(tmp, "custom.dll")
            self.assertEqual(b.default_dll_path(), os.path.join(tmp, "custom.dll"))
            os.environ["MIYURA_DLL"] = os.path.join(tmp, "custom2.dll")
            self.assertEqual(b.default_dll_path(), os.path.join(tmp, "custom2.dll"))
        finally:
            os.environ.pop(env_dll, None)
            os.environ.pop("MIYURA_DLL", None)
            if saved is not None:
                os.environ[env_dll] = saved
            if saved_new is not None:
                os.environ["MIYURA_DLL"] = saved_new
            shutil.rmtree(tmp, ignore_errors=True)

    def test_9_preset_edit_apply_hot_update_and_restore(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, quats = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
            sc.frame_start = 1
            sc.frame_end = 15

            def _hair_fcurves():
                act = arm.animation_data.action
                return [
                    (fc.data_path, fc.array_index, fc.keyframe_points.co.copy())
                    for fc in sorted(act.fcurves, key=lambda c: (c.data_path, c.array_index))
                    if "hair_" in fc.data_path
                ]

            def _step_frames(f_start, f_end):
                for f in range(f_start, f_end + 1):
                    sc.frame_set(f)
                    for h in list(BPF.app.handlers.frame_change_post):
                        h(sc)

            # 0. Check default UI switches
            self.assertIs(sc.miyura.wind_turb, False)
            self.assertIs(sc.miyura.auto_exclude, False)
            self.assertIs(sc.miyura.skirt_x2, True)

            # 1. Select template "long_hair" -> update callback loads built-in values into panel
            sc.miyura.template = "long_hair"
            self.assertEqual(sc.miyura.synced, "long_hair")
            self.assertAlmostEqual(sc.miyura.gravity, 0.002725, delta=1e-6)
            self.assertAlmostEqual(sc.miyura.stiffness, 0.05, delta=1e-6)

            # 2. Baseline bake (frames 1..15)
            res_base = bake.run_bake(ctx, sc.miyura)
            self.assertEqual(res_base["n_frames"], 15)
            base_curves = _hair_fcurves()
            self.assertEqual(len(base_curves), 2 * 4 * 4)

            # 3. Increase gravity -> apply -> presets_json populated, piecewise collision_radius intact, bake differs
            sc.miyura.gravity = 0.05
            op = ui.MIYURA_OT_act()
            op.act = "apply"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            self.assertTrue(bool(sc.miyura.presets_json))
            exported = json.loads(sc.miyura.presets_json)
            lh = next(pr for pr in exported["presets"] if pr["name"] == "long_hair")
            cr = lh["nodes"]["collision_radius"]
            self.assertIsInstance(cr, dict)
            self.assertAlmostEqual(cr["keys"][0][1], 0.02, delta=1e-6)
            self.assertAlmostEqual(cr["keys"][1][1], 0.015, delta=1e-6)

            bake.run_bake(ctx, sc.miyura)
            mod_curves = _hair_fcurves()
            self.assertFalse(
                all(np.array_equal(a[2], b[2]) for a, b in zip(base_curves, mod_curves)),
                "gravity edit must change baked FCurves",
            )

            # 4. Control preview run (1..15 at gravity=0.05) vs hot-updated preview run (1..10, apply 0.2, 11..15)
            op = ui.MIYURA_OT_act()
            op.act = "preview"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            _step_frames(1, 10)
            ctrl_q10 = quats.copy()
            _step_frames(11, 15)
            ctrl_q15 = quats.copy()
            op = ui.MIYURA_OT_act()
            op.act = "preview"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertFalse(preview.is_active())

            op = ui.MIYURA_OT_act()
            op.act = "preview"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            _step_frames(1, 10)
            np.testing.assert_array_equal(quats, ctrl_q10)

            sc.miyura.gravity = 0.2
            op = ui.MIYURA_OT_act()
            op.act = "apply"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            self.assertFalse(any("WARNING" in lvl or "ERROR" in lvl for lvl, _ in op.reports))
            self.assertEqual(preview._S.get("err", ""), "")
            self.assertFalse(preview._S.get("rebuild_needed"))

            layout_before_topo = _draw_all(ctx)

            _step_frames(11, 15)
            self.assertFalse(np.allclose(quats, ctrl_q15, atol=1e-6), "hot update must change frame-15 quaternions")

            # 5. Topology/extension-set change during active preview -> WARNING + rebuild_needed + draw hint
            sc.miyura.x8_min_compress_ratio = 0.5
            op = ui.MIYURA_OT_act()
            op.act = "apply"
            res_topo = op.execute(ctx)
            self.assertEqual(res_topo, {"FINISHED"}, f"reports={op.reports}")
            self.assertTrue(
                any("WARNING" in lvl for lvl, _ in op.reports),
                f"expected WARNING report on topology change, got {op.reports}",
            )
            self.assertTrue(preview._S.get("rebuild_needed") is True)
            layout_after_topo = _draw_all(ctx)
            extra_labels = [lb for lb in layout_after_topo.labels if lb not in layout_before_topo.labels]
            self.assertTrue(
                any(any(k in lb for k in ("重建", "重启", "预览", "拓扑", "Rebuild")) for lb in extra_labels),
                f"expected rebuild warning in draw labels, extra={extra_labels}, all={layout_after_topo.labels}",
            )

            # 6. Out-of-range param -> CANCELLED with Chinese param name, presets_json preserved
            saved_json = sc.miyura.presets_json
            sc.miyura.gravity = -1.0
            op = ui.MIYURA_OT_act()
            op.act = "apply"
            res_bad = op.execute(ctx)
            self.assertEqual(res_bad, {"CANCELLED"})
            self.assertTrue(
                any("ERROR" in lvl and "重力" in msg for lvl, msg in op.reports),
                f"expected ERROR containing '重力', got {op.reports}",
            )
            self.assertEqual(sc.miyura.presets_json, saved_json)

            # 7. Restore built-in presets while preview is active -> clears presets_json, resets gravity & x1,
            #    hot-updates cleanly back to no-topology-diff state, stop preview, re-bake bit-identical to baseline
            op = ui.MIYURA_OT_act()
            op.act = "restore"
            res_rst = op.execute(ctx)
            self.assertEqual(res_rst, {"FINISHED"}, f"reports={op.reports}")
            self.assertFalse(any("WARNING" in lvl or "ERROR" in lvl for lvl, _ in op.reports), f"reports={op.reports}")
            self.assertEqual(sc.miyura.presets_json, "")
            self.assertAlmostEqual(sc.miyura.gravity, 0.002725, delta=1e-6)
            self.assertAlmostEqual(sc.miyura.x8_min_compress_ratio, 1.0, delta=1e-6)
            self.assertTrue(preview.update_params(sc.miyura))

            op = ui.MIYURA_OT_act()
            op.act = "preview"
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertFalse(preview.is_active())

            bake.run_bake(ctx, sc.miyura)
            restored_curves = _hair_fcurves()
            self.assertEqual(len(restored_curves), len(base_curves))
            for (p0, i0, a0), (p1, i1, a1) in zip(base_curves, restored_curves):
                self.assertEqual((p0, i0), (p1, i1))
                np.testing.assert_array_equal(a0, a1)
        finally:
            miyura_blender.unregister()

    def test_10_world_colliders_and_skirt_x2(self):
        miyura_blender.register()
        try:
            # 1) Multiple static rigid bodies on the same bone ("head": sphere + box) are all retained
            ctx, sc, arm, _, _, _, _ = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
            op = ui.MIYURA_OT_act()
            op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            m_both = re.search(r"碰撞体\s+(\d+)", sc.miyura.report)
            self.assertIsNotNone(m_both, sc.miyura.report)
            n_both = int(m_both.group(1))
            self.assertGreaterEqual(n_both, 2, sc.miyura.report)

            head_sphere = BPF.data.objects.get("HeadCollider")
            head_box = BPF.data.objects.get("HeadBoxCollider")
            self.assertIsNotNone(head_sphere)
            self.assertIsNotNone(head_box)
            BPF.data.objects.remove(head_box)
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            m_sph = re.search(r"碰撞体\s+(\d+)", sc.miyura.report)
            self.assertIsNotNone(m_sph, sc.miyura.report)
            n_sphere = int(m_sph.group(1))
            self.assertEqual(n_sphere, 1)
            self.assertGreater(n_both, n_sphere)

            BPF.data.objects.remove(head_sphere)
            BPF.data.objects.append(head_box)
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            m_box = re.search(r"碰撞体\s+(\d+)", sc.miyura.report)
            self.assertIsNotNone(m_box, sc.miyura.report)
            n_box = int(m_box.group(1))
            self.assertGreaterEqual(n_box, 1)
            self.assertGreater(n_both, n_box)

            # 2) Bone-parented collider (parent=arm, parent_type="BONE"): building at a rotated/translated
            #    non-rest frame yields bit-identical collider geometry & bake output vs rest frame.
            ctx, sc, arm, _, _, pose_mats, _ = _build_scene(n_chains=1, nodes_per_chain=4, total_bones=10)
            for name in ("HeadCollider", "HeadBoxCollider"):
                old_col = BPF.data.objects.get(name)
                if old_col is not None:
                    BPF.data.objects.remove(old_col)
                    if old_col in sc.objects:
                        sc.objects.remove(old_col)
            rest_arr = np.stack([b.matrix_local for b in arm.data.bones], axis=0).astype(np.float32)
            head_idx = next(i for i, b in enumerate(arm.data.bones) if b.name == "head")
            hair_idxs = [i for i, b in enumerate(arm.data.bones) if b.name.startswith("hair_")]

            col_rest = np.eye(4, dtype=np.float32)
            col_rest[:3, 3] = [0.125, 0.0, 1.125]
            follow_box = _MockObject("FollowHeadBox", "EMPTY")
            follow_box.parent = arm
            follow_box.parent_type = "BONE"
            follow_box.parent_bone = "head"
            follow_box.mmd_rigid = type(
                "RB", (), {"bone": "head", "type": "0", "shape": "BOX", "size": (0.10, 0.04, 0.12)}
            )()
            follow_box.dimensions = (0.20, 0.08, 0.24)
            follow_box.matrix_world = col_rest.copy()

            # Exact rigid transform around origin (120-deg axis permutation det=+1 + dyadic translation)
            delta_pose = np.array(
                [
                    [0.0, 0.0, 1.0, 0.5],
                    [1.0, 0.0, 0.0, -0.25],
                    [0.0, 1.0, 0.0, 0.25],
                    [0.0, 0.0, 0.0, 1.0],
                ],
                dtype=np.float32,
            )

            def _posed_frame(f):
                if f == 99:
                    pose_mats[:] = rest_arr
                    for bi in (head_idx, *hair_idxs):
                        pose_mats[bi] = (delta_pose @ rest_arr[bi].T).T
                    follow_box.matrix_world[:] = delta_pose @ col_rest
                else:
                    pose_mats[:] = rest_arr
                    dx = np.float32(0.01 * (f - 1))
                    pose_mats[:, 3, 0] += dx
                    follow_box.matrix_world[:] = col_rest
                    follow_box.matrix_world[0, 3] += dx

            sc.on_frame_set = _posed_frame
            sc.frame_start = 1
            sc.frame_end = 15
            sc.miyura.wind = [-0.1, 0.0, 0.0]

            def _action_curves(prefix):
                act = arm.animation_data.action
                return [
                    (fc.data_path, fc.array_index, fc.keyframe_points.co.copy())
                    for fc in sorted(act.fcurves, key=lambda c: (c.data_path, c.array_index))
                    if prefix in fc.data_path
                ]

            sc.frame_set(1)
            bake.run_bake(ctx, sc.miyura)
            no_col_curves = _action_curves("hair_")

            BPF.data.objects.append(follow_box)
            sc.objects.append(follow_box)
            lib = bridge.load_lib(sc.miyura.dll_path)

            sc.frame_set(1)
            res_rest = sampling.build_pipeline(lib, arm, sc.miyura)
            c_rest, _, mc_rest = res_rest[:3]
            try:
                self.assertGreaterEqual(mc_rest.col, 1)
                self.assertEqual(mc_rest.ov, 0)
            finally:
                lib.destroy(c_rest)
            bake.run_bake(ctx, sc.miyura)
            rest_curves = _action_curves("hair_")
            self.assertFalse(
                all(np.array_equal(a[2], b[2]) for a, b in zip(rest_curves, no_col_curves)),
                "bone-parented collider must repel swinging hair chain",
            )

            sc.frame_set(99)
            res_posed = sampling.build_pipeline(lib, arm, sc.miyura)
            c_posed, _, mc_posed = res_posed[:3]
            try:
                self.assertEqual(mc_posed.col, mc_rest.col)
                self.assertEqual(mc_posed.ov, mc_rest.ov)
            finally:
                lib.destroy(c_posed)
            bake.run_bake(ctx, sc.miyura)
            posed_curves = _action_curves("hair_")
            self.assertEqual(len(posed_curves), len(rest_curves))
            for (p0, i0, a0), (p1, i1, a1) in zip(rest_curves, posed_curves):
                self.assertEqual((p0, i0), (p1, i1))
                np.testing.assert_array_equal(a0, a1)

            # 3) 4 skirt chains around waist + 2 hair chains: skirt_x2=True enables X2 for skirt only
            ctx, sc, arm, _, _, pose_mats, _ = _build_scene(
                n_chains=2, nodes_per_chain=3, total_bones=24, n_skirt=4, skirt_nodes=3
            )
            for name in ("HeadCollider", "HeadBoxCollider"):
                old_col = BPF.data.objects.get(name)
                if old_col is not None:
                    BPF.data.objects.remove(old_col)
                    if old_col in sc.objects:
                        sc.objects.remove(old_col)
            hip_col = _MockObject("HipCollider", "EMPTY")
            hip_col.mmd_rigid = type(
                "RB", (), {"bone": "root", "type": "0", "shape": "SPHERE", "size": (0.10, 0.10, 0.10)}
            )()
            hip_col.dimensions = (0.20, 0.20, 0.20)
            hip_col.matrix_world[:3, 3] = [0.0, 0.0, 0.70]
            BPF.data.objects.append(hip_col)
            sc.objects.append(hip_col)

            rest_skirt = np.stack([b.matrix_local for b in arm.data.bones], axis=0).astype(np.float32)
            move_with_waist = {
                i
                for i, b in enumerate(arm.data.bones)
                if b.name == "waist" or b.name == "head" or b.name.startswith(("skirt_", "hair_"))
            }

            def _waist_frame(f):
                pose_mats[:] = rest_skirt
                dx = np.float32(-0.025 * (f - 1))
                for bi in move_with_waist:
                    pose_mats[bi, 3, 0] += dx

            sc.on_frame_set = _waist_frame
            sc.frame_start = 1
            sc.frame_end = 15

            op = ui.MIYURA_OT_act()
            op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, f"reports={op.reports}")
            self.assertEqual(len(sc.miyura.chains), 6)
            presets = [c.preset for c in sc.miyura.chains]
            self.assertEqual(presets.count("裙摆"), 4)
            self.assertEqual(presets.count("长发"), 2)

            self.assertIs(sc.miyura.skirt_x2, True)
            bake.run_bake(ctx, sc.miyura)
            skirt_x2_on = _action_curves("skirt_")
            self.assertEqual(len(skirt_x2_on), 4 * 3 * 4)

            sc.miyura.skirt_x2 = False
            bake.run_bake(ctx, sc.miyura)
            skirt_x2_off = _action_curves("skirt_")
            self.assertFalse(
                all(np.array_equal(a[2], b[2]) for a, b in zip(skirt_x2_on, skirt_x2_off)),
                "skirt_x2=True must change baked skirt FCurves when skirt stretches",
            )

            # Hair-only scene without skirt chains: skirt_x2=True must not enable X2 (bit-identical)
            ctx_h, sc_h, arm_h, _, _, _, _ = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
            sc_h.frame_start = 1
            sc_h.frame_end = 15
            sc_h.miyura.skirt_x2 = True
            bake.run_bake(ctx_h, sc_h.miyura)
            hair_x2_on = [
                (fc.data_path, fc.array_index, fc.keyframe_points.co.copy())
                for fc in sorted(arm_h.animation_data.action.fcurves, key=lambda c: (c.data_path, c.array_index))
                if "hair_" in fc.data_path
            ]
            sc_h.miyura.skirt_x2 = False
            bake.run_bake(ctx_h, sc_h.miyura)
            hair_x2_off = [
                (fc.data_path, fc.array_index, fc.keyframe_points.co.copy())
                for fc in sorted(arm_h.animation_data.action.fcurves, key=lambda c: (c.data_path, c.array_index))
                if "hair_" in fc.data_path
            ]
            self.assertEqual(len(hair_x2_on), 2 * 4 * 4)
            for (p0, i0, a0), (p1, i1, a1) in zip(hair_x2_on, hair_x2_off):
                self.assertEqual((p0, i0), (p1, i1))
                np.testing.assert_array_equal(a0, a1)
        finally:
            miyura_blender.unregister()

    def test_11_panel_groups_params_and_zh_text(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, _ = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=20, n_skirt=2)
            P = sc.miyura

            def run(act, idx=-1):
                op = ui.MIYURA_OT_act()
                op.act, op.idx = act, idx
                return op, op.execute(ctx)

            # Before analysis: draw must not raise; hint shown, no group list
            lay = _draw_all(ctx)
            self.assertTrue(any("尚未分析" in t for t in lay.labels))
            self.assertEqual(lay.lists, [])

            # Analyse: groups collection, Chinese INFO report, summary line
            op, res = run("analyze")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertTrue(any("INFO" in lvl and "分析完成" in msg for lvl, msg in op.reports), op.reports)
            names = [g.name for g in P.groups]
            self.assertGreaterEqual(len(P.groups), 2)
            self.assertIn("裙摆", names)
            self.assertEqual(sum(g.count for g in P.groups), len(P.chains))
            for g in P.groups:
                self.assertTrue(any(ord(c) > 127 for c in g.name + g.preset), (g.name, g.preset))
            self.assertEqual(P.synced, P.template)
            lay = _draw_all(ctx)
            self.assertTrue(any(f"找到 {len(P.chains)} 条链" in t for t in lay.labels), lay.labels)
            self.assertTrue(any("识别方式" in t for t in lay.labels))
            self.assertTrue(any(t.startswith("正在编辑：") for t in lay.labels))
            self.assertIn(("MIYURA_UL_groups", "groups", "grp_idx"), [x[:3] for x in lay.lists])

            # UIList row renders the enable checkbox + Chinese labels
            rowlay = _MockUILayout()
            ui.MIYURA_UL_groups().draw_item(ctx, rowlay, P, P.groups[0], 0, P, "grp_idx", 0, 0)
            self.assertIn("enabled", [n for n, _ in rowlay.props])
            self.assertIn(P.groups[0].name, rowlay.labels)

            # Selecting the skirt group makes its preset the edited one and reloads the values
            gi = names.index("裙摆")
            P.grp_idx = gi
            self.assertEqual(P.template, "skirt")
            self.assertEqual(P.synced, "skirt")
            self.assertAlmostEqual(P.stiffness, 0.08, delta=1e-6)  # 裙摆默认刚度（T5：0.20 回调到 0.08）

            # No English text anywhere on the panel (all folds open)
            P.show_chains = P.show_adv = P.show_ext = P.show_col = True
            lay = _draw_all(ctx)
            for t in lay.labels + [t for _, t, _ in lay.ops]:
                if t == arm.name:  # the armature object's own name is user data
                    continue
                self.assertTrue(not t.strip() or any(ord(c) > 127 for c in t), f"non-Chinese label {t!r}")
            for name, text in lay.texts:
                if text is not None:
                    self.assertTrue(text == "" or any(ord(c) > 127 for c in text), (name, text))
                else:
                    self.assertTrue(any(ord(c) > 127 for c in ui.MiyuraProps.__annotations__[name].kw["name"]), name)
            gd = ui.MiyuraProps.__annotations__["gravity"].kw
            self.assertIn("soft_max", gd)
            self.assertIn("step", gd)
            self.assertTrue(any(ord(c) > 127 for c in gd["description"]))
            self.assertNotIn("S1-", ui.MiyuraProps.__annotations__["x1_stiffness_scale"].kw["description"])
            self.assertIn("米", ui.MiyuraProps.__annotations__["collision_radius"].kw["description"])

            # Shared preset notice appears when several groups use the same preset
            shared = [g for g in P.groups if sum(x.pid == g.pid for x in P.groups) > 1]
            if shared:
                P.grp_idx = list(P.groups).index(shared[0])
                self.assertTrue(any("同一预设" in t for t in _draw_all(ctx).labels))

            # Edit -> apply writes back through presets_json and reports the Chinese preset name
            P.grp_idx = gi
            P.gravity = 0.004
            op, res = run("apply")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertTrue(any("已把修改应用到预设「裙摆」" in m for _, m in op.reports), op.reports)
            self.assertTrue(P.presets_json)

            # Per-chain exclude button (idx) and group enable toggle drive the overrides
            first = next(i for i, c in enumerate(P.chains) if c.grp == gi)
            root = P.chains[first].root
            n_before = len(P.chains)
            op, res = run("rem", first)
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertEqual(len(P.chains), n_before - 1)
            self.assertIn(root, sampling.OV["rem"])

            run("analyze")
            hg = next(g for g in P.groups if g.key != P.groups[P.grp_idx].key)
            hkey = hg.key
            roots = [c.root for c in P.chains if P.groups[c.grp].key == hkey]
            hg.enabled = False
            for r in roots:
                self.assertIn(r, sampling.OV["rem"])
            op, res = run("analyze")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            kept = [g for g in P.groups if g.key == hkey]
            self.assertEqual(len(kept), 1)
            self.assertFalse(kept[0].enabled)
            P.grp_idx = list(P.groups).index(kept[0])
            self.assertTrue(any("已停用" in t for t in _draw_all(ctx).labels))
            kept[0].enabled = True
            for r in roots:
                self.assertNotIn(r, sampling.OV["rem"])
            run("analyze")

            # Manual ops: selection required (Chinese error); regroup binds selected bones to the group's rule
            ctx.selected_pose_bones = []
            for act in ("add", "rem_sel", "regroup"):
                op, res = run(act)
                self.assertEqual(res, {"CANCELLED"})
                self.assertTrue(any("ERROR" in lvl and "选中骨骼" in m for lvl, m in op.reports), op.reports)
            P.grp_idx = next(i for i, g in enumerate(P.groups) if g.rule == "skirt")
            ctx.selected_pose_bones = [arm.pose.bones[roots[0]]]
            op, res = run("regroup")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertEqual(sampling.OV["grp"][roots[0]], "skirt")
            self.assertTrue(any("改到「" in m for _, m in op.reports))
            ctx.selected_pose_bones = []
            sampling.OV["grp"].clear()
            run("analyze")

            # Preview toggle: highlighted while running, reset enabled only while running; live group preset switch hot-updates
            op, res = run("preview")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertTrue(any("预览已开始" in m for _, m in op.reports))
            hi = next(i for i, g in enumerate(P.groups) if g.rule == "hair")
            P.grp_idx = hi
            P.template = "ponytail"
            lay_sw = _draw_all(ctx)
            self.assertIn("将本组切换为此预设", [t for _, t, _ in lay_sw.ops])
            op, res = run("set_preset")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertFalse(any("WARNING" in lvl or "ERROR" in lvl for lvl, _ in op.reports), op.reports)
            self.assertEqual(P.groups[P.grp_idx].pid, "ponytail")
            self.assertFalse(preview._S.get("rebuild_needed"))
            sampling.OV["pre"].clear()
            lay = _draw_all(ctx)
            self.assertEqual([o for _, _, o in lay.ops if o.act == "preview"][0]._kw.get("depress"), True)
            self.assertIn("停止预览", [t for _, t, _ in lay.ops])
            self.assertTrue([o for _, _, o in lay.ops if o.act == "reset"][0]._enabled)
            op, res = run("preview")
            self.assertTrue(any("预览已停止" in m for _, m in op.reports))
            lay = _draw_all(ctx)
            self.assertFalse([o for _, _, o in lay.ops if o.act == "reset"][0]._enabled)

            # Time-policy sub-options follow the policy
            P.time_policy = "2"
            self.assertIn("substeps", {n for n, _ in _draw_all(ctx).props})
            P.time_policy = "3"
            d3 = {n for n, _ in _draw_all(ctx).props}
            self.assertIn("max_var_step", d3)
            self.assertNotIn("substeps", d3)

            # Bake panel shows the frame range and reports Chinese success
            sc.frame_start, sc.frame_end = 3, 12
            self.assertTrue(any("帧范围：3 – 12（共 10 帧）" in t for t in _draw_all(ctx).labels))
            op, res = run("bake")
            self.assertEqual(res, {"FINISHED"}, op.reports)
            self.assertTrue(any("烘焙完成" in m and "10 帧" in m for _, m in op.reports), op.reports)

            # No armature: draw still works, analyse disabled and refused with a Chinese error
            noarm = type("Ctx", (), {"scene": sc, "object": None, "selected_pose_bones": []})()
            lay = _draw_all(noarm)
            self.assertFalse([o for _, _, o in lay.ops if o.act == "analyze"][0]._enabled)
            op = ui.MIYURA_OT_act()
            op.act = "analyze"
            self.assertEqual(op.execute(noarm), {"CANCELLED"})
            self.assertTrue(any("选中骨架" in m for _, m in op.reports))
        finally:
            miyura_blender.unregister()

    def test_12_preview_depsgraph_refresh_and_mute_restore(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, quats = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
            sim_pb = arm.pose.bones["hair_0_0_L"]
            head_pb = arm.pose.bones["head"]
            c_sim = _MockConstraint(); c_sim.mute = False
            c_sim_pre = _MockConstraint(); c_sim_pre.mute = True
            c_head = _MockConstraint(); c_head.mute = False
            sim_pb.constraints.extend([c_sim, c_sim_pre])
            head_pb.constraints.append(c_head)

            # Attach existing rotation FCurves (VMD/previous bake) on simulated bone + head bone
            act = arm.animation_data.action
            fc_sim = act.fcurves.new('pose.bones["hair_0_0_L"].rotation_quaternion', index=0); fc_sim.mute = False
            fc_sim_pre = act.fcurves.new('pose.bones["hair_0_0_L"].rotation_euler', index=0); fc_sim_pre.mute = True
            fc_head = act.fcurves.new('pose.bones["head"].rotation_quaternion', index=0); fc_head.mute = False
            # Also add Blender 4.4/4.5 slotted action channelbag alongside legacy fcurves
            fc_slot = _MockFCurve('pose.bones["hair_1_0_L"].rotation_quaternion', index=0); fc_slot.mute = False
            fc_other_slot = _MockFCurve('pose.bones["hair_1_0_L"].rotation_euler', index=0); fc_other_slot.mute = False
            act.layers = [type("L", (), {"strips": [type("S", (), {"channelbags": [
                type("CB", (), {"slot_handle": 7, "fcurves": [fc_sim, fc_sim_pre, fc_head, fc_slot]})(),
                type("CB", (), {"slot_handle": 99, "fcurves": [fc_other_slot]})(),
            ]})()]})()]
            arm.animation_data.action_slot = type("SL", (), {"handle": 7})()

            tags, dg_calls, eval_calls = [], [0], [0]
            arm.update_tag = lambda refresh=None: tags.append(set(refresh) if refresh else set())
            arm.evaluated_get = lambda dg: (eval_calls.__setitem__(0, eval_calls[0] + 1), arm)[1]

            class _DG:
                def update(self):
                    dg_calls[0] += 1
                    # Simulate a re-entrant handler trying to re-invoke _on_frame
                    preview._on_frame(sc, self)

            dg = _DG()
            # Force hair_0_0_L & hair_1_0_L into chains (mirrors PMX dynamic rigid-body mode where animated/constrained roots stay included)
            sampling.OV["add"].update({"hair_0_0_L", "hair_1_0_L"})
            cnt = preview.start_preview(ctx, sc.miyura)
            self.assertEqual(cnt.built, 2)
            # Simulated bone constraints & active-slot rotation FCurves muted; head & unrelated slot untouched
            self.assertTrue(c_sim.mute)
            self.assertTrue(c_sim_pre.mute)
            self.assertFalse(c_head.mute)
            self.assertTrue(fc_sim.mute)
            self.assertTrue(fc_sim_pre.mute)
            self.assertTrue(fc_slot.mute)
            self.assertFalse(fc_head.mute)
            self.assertFalse(fc_other_slot.mute)

            # Panel warning when timeline sync_mode is FRAME_DROP during preview
            sc.sync_mode = "FRAME_DROP"
            lay_warn = _draw_all(ctx)
            self.assertTrue(any("播放每一帧" in t for t in lay_warn.labels), lay_warn.labels)
            sc.sync_mode = "NONE"

            for f in (1, 2, 3):
                sc.frame_set(f)
                preview._on_frame(sc, dg)
            self.assertEqual(eval_calls[0], 3)
            self.assertEqual(dg_calls[0], 3)
            self.assertEqual(tags, [{"DATA"}, {"DATA"}, {"DATA"}])

            preview.stop_preview()
            # Exact mute states restored + DATA/TIME refresh tagged
            self.assertFalse(c_sim.mute)
            self.assertTrue(c_sim_pre.mute)
            self.assertFalse(c_head.mute)
            self.assertFalse(fc_sim.mute)
            self.assertTrue(fc_sim_pre.mute)
            self.assertFalse(fc_slot.mute)
            self.assertFalse(fc_head.mute)
            self.assertFalse(fc_other_slot.mute)
            self.assertEqual(tags[-1], {"DATA", "TIME"})
        finally:
            miyura_blender.unregister()

    def test_13_ui_polish_auto_armature_draw_none_and_bake_stops_preview(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, mesh_obj, _, _, _ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
            # Every Panel.draw must strictly return None even before analyze/load (fixes Blender RuntimeError)
            for cls in ui._CL:
                if issubclass(cls, BPF.types.Panel):
                    self.assertIsNone(cls(_MockUILayout()).draw(ctx), cls.__name__)

            # Smart armature resolution: Mesh with ARMATURE modifier & MMD root Empty with child armature
            arm_mod = _MockModifier("Armature", "ARMATURE")
            arm_mod.object = arm
            mesh_obj.modifiers.append(arm_mod)
            mesh_ctx = type("Ctx", (), {"scene": sc, "object": mesh_obj, "selected_pose_bones": []})()
            self.assertIs(ui._arm(mesh_ctx), arm)

            root_empty = _MockObject("MMDRoot", "EMPTY")
            root_empty.children = [arm]
            root_ctx = type("Ctx", (), {"scene": sc, "object": root_empty, "selected_pose_bones": []})()
            self.assertIs(ui._arm(root_ctx), arm)

            # Analyze & start preview directly from selecting the MMD root Empty
            op = ui.MIYURA_OT_act(); op.act = "analyze"
            self.assertEqual(op.execute(root_ctx), {"FINISHED"}, op.reports)
            op = ui.MIYURA_OT_act(); op.act = "preview"
            self.assertEqual(op.execute(root_ctx), {"FINISHED"}, op.reports)
            self.assertTrue(preview.is_active())

            # Top panel shows live status bar; sync_mode warning offers 1-click fix_sync
            sc.sync_mode = "FRAME_DROP"
            lay = _draw_all(root_ctx)
            self.assertTrue(any("实时预览运行中" in t for t in lay.labels), lay.labels)
            self.assertTrue(any("自动关联骨架" in t for t in lay.labels), lay.labels)
            self.assertIn("一键切为播放每一帧", [t for _, t, _ in lay.ops])
            op = ui.MIYURA_OT_act(); op.act = "fix_sync"
            self.assertEqual(op.execute(root_ctx), {"FINISHED"})
            self.assertEqual(sc.sync_mode, "NONE")

            # Starting bake while preview is active automatically stops preview first
            sc.frame_start, sc.frame_end = 1, 5
            op = ui.MIYURA_OT_act(); op.act = "bake"
            self.assertEqual(op.execute(root_ctx), {"FINISHED"}, op.reports)
            self.assertFalse(preview.is_active())

            # Panel.draw returns None across all panels after analysis too (with all folds open)
            sc.miyura.show_adv = sc.miyura.show_ext = sc.miyura.show_chains = sc.miyura.show_manual = sc.miyura.show_col = True
            for cls in ui._CL:
                if issubclass(cls, BPF.types.Panel):
                    self.assertIsNone(cls(_MockUILayout()).draw(root_ctx), cls.__name__)
        finally:
            miyura_blender.unregister()

    def test_14_bake_status_and_clear_bake(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, quats = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
            sc.frame_start, sc.frame_end = 1, 6
            # Attach constraints on a simulated bone (one active, one already muted)
            sim_pb = arm.pose.bones["hair_0_0_L"]
            c_act = _MockConstraint(); c_act.mute = False
            c_pre = _MockConstraint(); c_pre.mute = True
            sim_pb.constraints.extend([c_act, c_pre])
            sampling.OV["add"].add("hair_0_0_L")

            tags = []
            arm.update_tag = lambda refresh=None: tags.append(set(refresh) if refresh else set())

            base_fcs = len(arm.animation_data.action.fcurves)
            sc.miyura.bake_loc = True
            op = ui.MIYURA_OT_act(); op.act = "bake"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertTrue(c_act.mute)
            self.assertTrue(c_pre.mute)
            act = arm.animation_data.action
            self.assertEqual(len(act["miyura"]), 6)
            self.assertEqual(act["miyura_loc"], 1)
            self.assertGreater(len(act.fcurves), base_fcs)

            # Re-baking preserves previously recorded muted constraints
            sc.miyura.bake_loc = False
            op = ui.MIYURA_OT_act(); op.act = "bake"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertEqual(act["miyura_loc"], 1)
            self.assertIn("hair_0_0_L\t0", act["miyura_mc"])
            self.assertNotIn("hair_0_0_L\t1", act["miyura_mc"])

            # UI clearly indicates baked keyframes in top bar, preview panel, and bake panel
            lay = _draw_all(ctx)
            self.assertTrue(any("已存在烘焙关键帧" in t for t in lay.labels), lay.labels)
            self.assertTrue(any("已有烘焙" in t for t in lay.labels), lay.labels)
            self.assertIn("清除烘焙关键帧", [t for _, t, _ in lay.ops])

            # Start preview on top of existing bake -> panel notes baked curves are temporarily muted
            op = ui.MIYURA_OT_act(); op.act = "preview"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertTrue(any("已临时屏蔽" in t for t in _draw_all(ctx).labels))

            # Clear bake: stops preview, removes ONLY Miyura FCurves (body FCurves intact), restores constraint & quat
            quats[arm.pose.bones.index(sim_pb)] = (0.5, 0.5, 0.5, 0.5)
            op = ui.MIYURA_OT_act(); op.act = "clear_bake"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertFalse(preview.is_active())
            self.assertEqual(len(act.fcurves), base_fcs)
            self.assertNotIn("miyura", act)
            self.assertFalse(c_act.mute)
            self.assertTrue(c_pre.mute)
            np.testing.assert_allclose(quats[arm.pose.bones.index(sim_pb)], (1.0, 0.0, 0.0, 0.0), atol=1e-6)
            self.assertIn({"DATA", "TIME"}, tags)
            # Status badge disappears once cleared
            self.assertFalse(any("已存在烘焙关键帧" in t for t in _draw_all(ctx).labels))
        finally:
            miyura_blender.unregister()

    def test_15_group_viewport_highlight_and_select_bones(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, _, _, _, _ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=24, n_skirt=3, skirt_nodes=2)
            P = sc.miyura
            self.assertTrue(P.hl_grp)

            # Give mock bones & pose bones selection flags and world head/tail for _sel_grp & _draw_hl
            for bn in arm.data.bones:
                bn.select = False
                bn.select_head = False
                bn.select_tail = False
            for pb in arm.pose.bones:
                bn = arm.data.bones[pb.name]
                pb.head = np.array(bn.head_local, dtype=np.float32)
                pb.tail = np.array(bn.tail_local, dtype=np.float32)
                pb.select = False

            op = ui.MIYURA_OT_act(); op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertGreaterEqual(len(P.groups), 2)
            self.assertTrue(all(bool(ch.bones.strip()) for ch in P.chains))

            # Panel ② exposes both viewport highlight toggle and 1-click bone selection button
            lay = _draw_all(ctx)
            self.assertIn("hl_grp", {n for n, _ in lay.props})
            self.assertIn("选中本组骨骼", [t for _, t, _ in lay.ops])

            # Select active group's bones and verify exact set selected on both data.bones and pose.bones
            g0 = P.groups[P.grp_idx]
            expected = {nm for bns in ui._grp_bones(P) for nm in bns}
            self.assertGreater(len(expected), 0)
            op = ui.MIYURA_OT_act(); op.act = "sel_grp"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertTrue(any(g0.name in m and f"{len(expected)} 根骨骼" in m for _, m in op.reports), op.reports)
            self.assertEqual({bn.name for bn in arm.data.bones if bn.select}, expected)
            self.assertEqual({pb.name for pb in arm.pose.bones if pb.select}, expected)

            # Switch to another group -> selection updates cleanly to only that group's bones
            P.grp_idx = (P.grp_idx + 1) % len(P.groups)
            expected2 = {nm for bns in ui._grp_bones(P) for nm in bns}
            self.assertNotEqual(expected, expected2)
            op = ui.MIYURA_OT_act(); op.act = "sel_grp"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
            self.assertEqual({bn.name for bn in arm.data.bones if bn.select}, expected2)

            # Exercise _draw_hl with mock gpu + gpu_extras modules to verify LINES & root POINTS draw calls
            import types
            drawn = []
            class _FakeShader:
                def bind(self): pass
                def uniform_float(self, k, v): pass
            class _FakeBatch:
                def __init__(self, kind, data): self.kind, self.data = kind, data
                def draw(self, sh): drawn.append((self.kind, len(self.data["pos"])))
            fake_gpu = types.ModuleType("gpu")
            fake_gpu.state = types.SimpleNamespace(
                blend_set=lambda *a: None, depth_test_set=lambda *a: None,
                viewport_get=lambda: (0, 0, 1280, 720), line_width_set=lambda *a: None, point_size_set=lambda *a: None,
            )
            fake_gpu.shader = types.SimpleNamespace(from_builtin=lambda nm: _FakeShader())
            fake_ge = types.ModuleType("gpu_extras")
            fake_geb = types.ModuleType("gpu_extras.batch")
            fake_geb.batch_for_shader = lambda sh, kind, data: _FakeBatch(kind, data)
            # Mock matrix_world @ vec3 for 4x4 numpy matrix + 3-vector (Blender mathutils semantics)
            class _Mat4:
                def __array__(self, dtype=None): return np.eye(4, dtype=dtype or np.float32)
                def __matmul__(self, v): return v
            arm.matrix_world = _Mat4()
            BPF.context = ctx
            sys.modules["gpu"] = fake_gpu
            sys.modules["gpu_extras"] = fake_ge
            sys.modules["gpu_extras.batch"] = fake_geb
            try:
                ui._draw_hl()
                self.assertEqual(len(drawn), 2)
                self.assertEqual(drawn[0], ("LINES", len(expected2) * 2))
                self.assertEqual(drawn[1], ("POINTS", len(ui._grp_bones(P))))
                # Disabling hl_grp suppresses drawing
                drawn.clear()
                P.hl_grp = False
                ui._draw_hl()
                self.assertEqual(drawn, [])
            finally:
                for k in ("gpu", "gpu_extras", "gpu_extras.batch"):
                    sys.modules.pop(k, None)
                if hasattr(BPF, "context"):
                    del BPF.context
        finally:
            miyura_blender.unregister()

    def test_16_preview_speedups_mmd_hide_fast_preview_and_playback_skip(self):
        miyura_blender.register()
        try:
            ctx, sc, arm, mesh_obj, subsurf, _, quats = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=20)
            # Attach additional mesh modifiers: ARMATURE (must stay on), SOLIDIFY (paused in fast_preview),
            # CLOTH (paused in fast_preview), and pre-disabled DISPLACE (must stay off on restore)
            m_arm = _MockModifier("Armature", "ARMATURE", show_viewport=True)
            m_sol = _MockModifier("mmd_edge_preview", "SOLIDIFY", show_viewport=True)
            m_clo = _MockModifier("Cloth", "CLOTH", show_viewport=True)
            m_dis = _MockModifier("Displace", "DISPLACE", show_viewport=False)
            mesh_obj.modifiers.extend([m_arm, m_sol, m_clo, m_dis])

            # Add MMD physics helper objects matching real mmd_tools scene layout
            def _mk_mmd(name, mtype, eye_hidden, vp_hidden):
                o = _MockObject(name, "EMPTY")
                o.mmd_type = mtype
                o.hide_viewport = vp_hidden
                o.hide_get = lambda h=eye_hidden: h
                BPF.data.objects.append(o)
                sc.objects.append(o)
                return o

            rb_hid = _mk_mmd("rb_hid", "RIGID_BODY", True, False)
            jt_hid = _mk_mmd("jt_hid", "JOINT", True, False)
            grp_hid = _mk_mmd("rigidbodies", "RIGID_GRP_EMPTY", True, False)
            rb_vis = _mk_mmd("rb_vis", "RIGID_BODY", False, False)
            jt_off = _mk_mmd("jt_off", "JOINT", True, True)

            # 1) Default fast_preview=False: hidden MMD helpers disabled, modifiers untouched
            sc.miyura.fast_preview = False
            preview.start_preview(ctx, sc.miyura)
            self.assertEqual(preview._S["nh"], 3)
            self.assertTrue(rb_hid.hide_viewport)
            self.assertTrue(jt_hid.hide_viewport)
            self.assertTrue(grp_hid.hide_viewport)
            self.assertFalse(rb_vis.hide_viewport)
            self.assertTrue(jt_off.hide_viewport)
            self.assertTrue(subsurf.show_viewport)
            self.assertTrue(m_sol.show_viewport)
            self.assertTrue(m_clo.show_viewport)
            self.assertTrue(m_arm.show_viewport)
            self.assertFalse(m_dis.show_viewport)

            # UI reports suspended MMD physics helper count
            lay_live = _draw_all(ctx)
            self.assertTrue(any("3 个隐藏 MMD 物理体" in t for t in lay_live.labels), lay_live.labels)

            preview.stop_preview()
            self.assertFalse(rb_hid.hide_viewport)
            self.assertFalse(jt_hid.hide_viewport)
            self.assertFalse(grp_hid.hide_viewport)
            self.assertFalse(rb_vis.hide_viewport)
            self.assertTrue(jt_off.hide_viewport)

            # 2) fast_preview=True: heavy modifiers paused while ARMATURE stays enabled; restored cleanly
            sc.miyura.fast_preview = True
            preview.start_preview(ctx, sc.miyura)
            self.assertFalse(subsurf.show_viewport)
            self.assertFalse(m_sol.show_viewport)
            self.assertFalse(m_clo.show_viewport)
            self.assertTrue(m_arm.show_viewport)
            self.assertFalse(m_dis.show_viewport)

            # 3) Playback active (is_animation_playing=True): skips nested dg.update & _draw_hl,
            #    while still stepping Miyura, updating pose, recording solve ms, and tagging arm DATA
            tags, dg_calls = [], [0]
            arm.update_tag = lambda refresh=None: tags.append(set(refresh) if refresh else set())
            dg = type("DG", (), {"update": lambda self: dg_calls.__setitem__(0, dg_calls[0] + 1)})()

            import types
            drawn = []
            class _FakeShader:
                def bind(self): pass
                def uniform_float(self, k, v): pass
            class _FakeBatch:
                def __init__(self, kind, data): self.kind, self.data = kind, data
                def draw(self, sh): drawn.append((self.kind, len(self.data["pos"])))
            fake_gpu = types.ModuleType("gpu")
            fake_gpu.state = types.SimpleNamespace(
                blend_set=lambda *a: None, depth_test_set=lambda *a: None,
                viewport_get=lambda: (0, 0, 1280, 720), line_width_set=lambda *a: None, point_size_set=lambda *a: None,
            )
            fake_gpu.shader = types.SimpleNamespace(from_builtin=lambda nm: _FakeShader())
            fake_ge = types.ModuleType("gpu_extras")
            fake_geb = types.ModuleType("gpu_extras.batch")
            fake_geb.batch_for_shader = lambda sh, kind, data: _FakeBatch(kind, data)
            class _Mat4:
                def __array__(self, dtype=None): return np.eye(4, dtype=dtype or np.float32)
                def __matmul__(self, v): return v
            arm.matrix_world = _Mat4()
            for pb in arm.pose.bones:
                bn = arm.data.bones[pb.name]
                pb.head = np.array(bn.head_local, dtype=np.float32)
                pb.tail = np.array(bn.tail_local, dtype=np.float32)
            op = ui.MIYURA_OT_act(); op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)

            scr = types.SimpleNamespace(is_animation_playing=True)
            ctx_play = type("Ctx", (), {"scene": sc, "object": arm, "screen": scr, "selected_pose_bones": []})()
            BPF.context = ctx_play
            sys.modules["gpu"] = fake_gpu
            sys.modules["gpu_extras"] = fake_ge
            sys.modules["gpu_extras.batch"] = fake_geb
            try:
                sc.frame_set(1)
                preview._on_frame(sc, dg)
                sc.frame_set(2)
                preview._on_frame(sc, dg)
                self.assertEqual(dg_calls[0], 0)
                self.assertEqual(tags, [{"DATA"}, {"DATA"}])
                self.assertGreaterEqual(preview._S["ms"], 0.0)
                ui._draw_hl()
                self.assertEqual(drawn, [])

                # Pause playback -> dg.update and _draw_hl both resume
                scr.is_animation_playing = False
                sc.frame_set(3)
                preview._on_frame(sc, dg)
                self.assertEqual(dg_calls[0], 1)
                ui._draw_hl()
                self.assertEqual(len(drawn), 2)
            finally:
                for k in ("gpu", "gpu_extras", "gpu_extras.batch"):
                    sys.modules.pop(k, None)
                if hasattr(BPF, "context"):
                    del BPF.context

            preview.stop_preview()
            self.assertTrue(subsurf.show_viewport)
            self.assertTrue(m_sol.show_viewport)
            self.assertTrue(m_clo.show_viewport)
            self.assertTrue(m_arm.show_viewport)
            self.assertFalse(m_dis.show_viewport)

            # 4) 30 fps MMD scene keeps core 60 Hz ref_frame_rate_hz -> executes 2 substeps/frame,
            #    and force_skirt_x9 toggle defaults True and is drawn in Panel ③
            self.assertTrue(sc.miyura.force_skirt_x9)
            self.assertIn("force_skirt_x9", {n for n, _ in _draw_all(ctx).props})
            sc.render.fps = 30
            sc.miyura.time_policy = "2"
            sc.miyura.substeps = 4
            sc.miyura.fast_preview = False
            preview.start_preview(ctx, sc.miyura)
            sc.frame_set(1)
            preview._on_frame(sc, dg)
            sc.frame_set(2)
            preview._on_frame(sc, dg)
            self.assertEqual(preview.last_stats().sub, 2)
            preview.stop_preview()
            # Toggling force_skirt_x9=False passes MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK cleanly
            sc.miyura.force_skirt_x9 = False
            op = ui.MIYURA_OT_act(); op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
        finally:
            miyura_blender.unregister()

    # ---- armature object scale (rig derives units / world-up from arm_world) ----
    @staticmethod
    def _scaled_scene(s, parent=False):
        """Same physical rig; armature object scale s (rot 90deg about X + translation); local coords = world / s."""
        ctx, sc, arm, _, _, pose_mats, quats = _build_scene(n_chains=3, nodes_per_chain=4, total_bones=16)
        for o in [o for o in BPF.data.objects if o.name.endswith("Collider")]:
            BPF.data.objects.remove(o)
            sc.objects.remove(o)
        for bn in arm.data.bones:
            bn.head_local = bn.head_local / np.float32(s)
            bn.tail_local = bn.tail_local / np.float32(s)
            bn.length /= s
            bn.matrix_local[3, :3] /= np.float32(s)
        pose_mats[:, 3, :3] /= np.float32(s)
        base = pose_mats.copy()

        def anim(f):
            pose_mats[:] = base
            pose_mats[:, 3, 0] += np.float32(0.2 * np.sin(f * 0.4) / s)
            pose_mats[:, 3, 1] += np.float32(0.1 * np.sin(f * 0.23) / s)

        sc.on_frame_set = anim
        rot = np.eye(4)
        rot[:3, :3] = [[1, 0, 0], [0, 0, -1], [0, 1, 0]]
        if parent:
            # Scale lives on a parent Empty (arm.scale == 1); the mock has no hierarchy, so matrix_world is the product.
            pe = _MockObject("ParentEmpty", "EMPTY")
            pe.matrix_world = np.diag([s, s, s, 1.0]).astype(np.float32)
            pe.matrix_world[:3, 3] = (0.3, -0.2, 0.5)
            arm.parent = pe
            arm.matrix_world = (pe.matrix_world.astype(np.float64) @ rot).astype(np.float32)
        else:
            mw = rot.copy()
            mw[:3, :3] *= s
            mw[:3, 3] = (0.3, -0.2, 0.5)
            arm.matrix_world = mw.astype(np.float32)
        sc.frame_start, sc.frame_end = 1, 12
        return ctx, sc, arm

    @staticmethod
    def _bake_curves(ctx, sc, arm):
        sc.miyura.bake_loc = True
        res = bake.run_bake(ctx, sc.miyura)
        act = arm.animation_data.action
        q, loc = [], []
        for nm in act["miyura"]:
            q += [act.fcurves.find(f'pose.bones["{nm}"].rotation_quaternion', index=i).keyframe_points.co.reshape(-1, 2)[:, 1] for i in range(4)]
            loc += [act.fcurves.find(f'pose.bones["{nm}"].location', index=i).keyframe_points.co.reshape(-1, 2)[:, 1] for i in range(3)]
        return res, np.array(q), np.array(loc)

    def test_17_armature_object_scale_equivalence(self):
        miyura_blender.register()
        try:
            out = {}
            for key, s, par in (("ref", 1.0, False), ("s001", 0.01, False), ("par", 0.01, True)):
                ctx, sc, arm = self._scaled_scene(s, parent=par)
                res, q, loc = self._bake_curves(ctx, sc, arm)
                out[key] = (res, q, loc)
                self.assertGreater(res["n_chains"], 0)
            ref = out["ref"]
            for key in ("s001", "par"):
                r = out[key]
                self.assertEqual((r[0]["n_chains"], r[0]["n_bones"]), (ref[0]["n_chains"], ref[0]["n_bones"]), key)
                self.assertEqual(r[0]["counts"].built, ref[0]["counts"].built, key)
                np.testing.assert_allclose(r[1], ref[1], atol=1e-4, err_msg=key)
                # bake_loc: positions come back in armature-local units (x 1/s)
                np.testing.assert_allclose(r[2], ref[2] * 100.0, rtol=1e-3, atol=2e-3, err_msg=key)
            self.assertGreater(float(np.abs(ref[1][1::4]).max()), 1e-3)  # the motion is not a trivial still
            # rigid chains give ~0 position deltas, so this guards against a unit blow-up (wrong 1/s) rather than magnitude
            for r in out.values():
                self.assertLess(float(np.abs(r[2]).max()), 1e-3)
            np.testing.assert_array_equal(out["par"][1], out["s001"][1])
            np.testing.assert_array_equal(out["par"][2], out["s001"][2])
        finally:
            miyura_blender.unregister()

    def test_18_manual_collider_radius_not_scaled(self):
        miyura_blender.register()
        real = bridge.ColliderPrim
        try:
            seen = []

            class _Rec(real):
                def __init__(self, *a):
                    seen.append(a)
                    super().__init__(*a)

            for s in (1.0, 0.01):
                seen.clear()
                ctx, sc, arm = self._scaled_scene(s)
                sc.miyura.col_bones, sc.miyura.col_radius = "head, root:0.1", 0.05
                bridge.ColliderPrim = _Rec
                try:
                    lib = bridge.load_lib(sc.miyura.dll_path)
                    lib.destroy(sampling.build_pipeline(lib, arm, sc.miyura)[0])
                finally:
                    bridge.ColliderPrim = real
                self.assertTrue(seen)
                # radius is world metres: rig scales local primitives by unit_scale * s, so the host passes r / s
                self.assertAlmostEqual(seen[0][6], 0.05 / s, places=4, msg=f"s={s}")
                self.assertAlmostEqual(seen[0][6] * s, 0.05, places=5)
        finally:
            bridge.ColliderPrim = real
            miyura_blender.unregister()

    def test_19_scale_errors_and_messages(self):
        miyura_blender.register()
        try:
            Z = ui.Z
            # (a) non-uniform scale: caught at "analyze" (modelling time) with the Apply Scale hint
            ctx, sc, arm = self._scaled_scene(1.0)
            arm.matrix_world = np.diag([1, 1, 2, 1]).astype(np.float32)
            op = ui.MIYURA_OT_act(); op.act = "analyze"
            self.assertEqual(op.execute(ctx), {"CANCELLED"})
            self.assertEqual(op.reports[-1], ({"ERROR"}, Z["err"]["417"]))
            self.assertIn("Apply Scale", Z["err"]["417"])
            with self.assertRaises(bridge.RigError) as cm:
                sampling.build_pipeline(bridge.load_lib(sc.miyura.dll_path), arm, sc.miyura)
            self.assertEqual(cm.exception.code, 417)

            # (b) scale changes mid-bake -> 506 + message
            ctx, sc, arm = self._scaled_scene(0.01)
            base = arm.matrix_world.copy()
            inner = sc.on_frame_set

            def drift(f):
                inner(f)
                if f == 6:
                    arm.matrix_world = base.copy()
                    arm.matrix_world[:3, :3] *= np.float32(1.02)

            sc.on_frame_set = drift
            op = ui.MIYURA_OT_act(); op.act = "bake"
            self.assertEqual(op.execute(ctx), {"CANCELLED"})
            self.assertEqual(op.reports[-1], ({"ERROR"}, Z["err"]["506"]))
            self.assertIn("重新点击", Z["err"]["506"])

            # (c) scale changes mid-preview -> 506 shown in the simulation panel
            ctx, sc, arm = self._scaled_scene(0.01)
            base = arm.matrix_world.copy()
            preview.start_preview(ctx, sc.miyura)
            for f in (1, 2):
                sc.frame_set(f)
                for h in list(BPF.app.handlers.frame_change_post):
                    h(sc)
            self.assertEqual(preview._S["err"], "")
            arm.matrix_world = base.copy()
            arm.matrix_world[:3, :3] *= np.float32(1.02)
            sc.frame_set(3)
            for h in list(BPF.app.handlers.frame_change_post):
                h(sc)
            self.assertEqual(preview._S["ec"], 506)
            self.assertTrue(preview._S["err"])
            self.assertIn(Z["err"]["506"], _draw_all(ctx).labels)
        finally:
            preview.stop_preview()
            miyura_blender.unregister()

    def test_20_bake_gentle_hint_and_budget(self):
        miyura_blender.register()
        real = ui.bake.run_bake
        try:
            ctx, sc, arm, *_ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=12)
            hint = ui.Z["msg"]["bake_warn"]
            for err, loc, want in ((0.05, False, True), (0.05, True, False), (0.02, False, False), (0.0, False, False)):
                sc.miyura.bake_loc = loc
                ui.bake.run_bake = lambda *a, e=err: {"n_bones": 3, "n_frames": 5, "max_fk_pos_error": e}
                op = ui.MIYURA_OT_act(); op.act = "bake"
                self.assertEqual(op.execute(ctx), {"FINISHED"}, op.reports)
                self.assertEqual(len(op.reports), 1)
                lvl, msg = op.reports[0]
                self.assertEqual(lvl, {"INFO"})
                self.assertTrue(msg.startswith(ui.Z["msg"]["bake"].format(3, 5)), msg)
                self.assertEqual(hint.format(err) in msg, want, (err, loc, msg))
                if want:
                    self.assertIn("同时烘焙位置", msg)
        finally:
            ui.bake.run_bake = real
            miyura_blender.unregister()
        total = sum(os.path.getsize(os.path.join(PKG_DIR, n)) for n in ("__init__.py", "bake.py", "bridge.py", "preview.py", "sampling.py"))
        self.assertLess(total, 57344, total)
        with open(os.path.join(PKG_DIR, "sampling.py"), encoding="utf8") as fh:
            # the rig derives world up from the armature matrix; the host only passes an explicit override
            for ln in fh.read().splitlines():
                if "set_world_up" in ln:
                    self.assertIn('E.get("up")', ln)  # E = sampling._ex(p): panel properties overlaid by sampling.EX


    def test_21_bake_new_action_binds_slot(self):
        """Blender 4.4+：动作只在赋给物体时自动绑定（唯一、未用过的）槽位；旧版 fcurves.new 惰性建槽但不绑定。
        烘焙为无动作的骨架新建动作时，必须先写 F 曲线再赋值，否则 action_slot 为 None、烘焙结果不播放。"""

        class _SlotAnimData:
            def __init__(self):
                self._a, self.action_slot = None, None

            @property
            def action(self):
                return self._a

            @action.setter
            def action(self, a):
                if a is not self._a:
                    self.action_slot = "OBLegacy Slot" if a is not None and len(a.fcurves) else None
                self._a = a

        # mock 语义自检：先赋值、后写曲线 -> 不绑定（即修复前的行为）
        ad0 = _SlotAnimData()
        ad0.action = BPF.data.actions.new("probe")
        ad0.action.fcurves.new('pose.bones["x"].location', index=0)
        self.assertIsNone(ad0.action_slot)

        g = globals()
        old_cls = g["_MockAnimData"]
        miyura_blender.register()
        try:
            g["_MockAnimData"] = _SlotAnimData
            ctx, sc, arm, *_ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=12)
            sc.frame_start, sc.frame_end = 1, 6
            arm.animation_data = None  # 无动作的骨架
            sampling.OV["add"].update({"hair_0_0_L", "hair_1_0_L"})
            res = bake.run_bake(ctx, sc.miyura)
            ad = arm.animation_data
            self.assertIsInstance(ad, _SlotAnimData)
            act = ad.action
            self.assertIsNotNone(act)
            self.assertEqual(ad.action_slot, "OBLegacy Slot")
            self.assertEqual(len(act["miyura"]), res["n_bones"])
            self.assertGreater(res["n_bones"], 0)
            nm = act["miyura"][0]
            fc = act.fcurves.find(f'pose.bones["{nm}"].rotation_quaternion', index=0)
            self.assertIsNotNone(fc)
            self.assertEqual(len(fc.keyframe_points), 6)
            # 再烘焙一次：沿用同一动作与槽位，曲线被覆盖而不是叠加
            bake.run_bake(ctx, sc.miyura)
            self.assertIs(arm.animation_data.action, act)
            self.assertEqual(arm.animation_data.action_slot, "OBLegacy Slot")
            self.assertEqual(len(act.fcurves.find(f'pose.bones["{nm}"].rotation_quaternion', index=0).keyframe_points), 6)
        finally:
            g["_MockAnimData"] = old_cls
            sampling.OV["add"].clear()
            miyura_blender.unregister()


    def test_22_force_skirt_x9_flag_and_ground_plane(self):
        """force_skirt_x9 off -> DISABLE_AUTO_X9 (32) for PMX and non-PMX alike.
        ground plane = session core ground (session_set_ground) + HINGE_YIELD, no X4 plane."""
        miyura_blender.register()
        lib = bridge.load_lib(os.environ.get("MIYURA_RIG_DLL", ""))
        saved = {n: getattr(lib, n) for n in ("build_model", "set_x4_prims", "set_collider_prims")}
        try:
            ctx, sc, arm, *_ = _build_scene(n_chains=2, nodes_per_chain=4, total_bones=16)
            p = sc.miyura
            self.assertFalse(p.ground_plane)
            self.assertEqual(p.ground_z, 0.0)
            self.assertEqual({"ground_plane", "ground_z"} & {n for n, _ in _draw_all(ctx).props}, {"ground_plane"})
            p.ground_plane = True
            self.assertEqual({"ground_plane", "ground_z"} & {n for n, _ in _draw_all(ctx).props}, {"ground_plane", "ground_z"})
            p.ground_plane = False

            log, fail15 = [], [0]

            def spy(name):
                def w(*a, _o=saved[name], _n=name):
                    log.append((_n, a))
                    if _n == "build_model" and fail15[0]:
                        fail15[0] -= 1
                        raise bridge.RigError(15)
                    return _o(*a)
                setattr(lib, name, w)

            for n in saved:
                spy(n)

            def run():
                del log[:]
                sc.frame_set(1)
                c = sampling.build_pipeline(lib, arm, p)[0]
                lib.destroy(c)
                return [a for n, a in log if n == "set_x4_prims"], [list(a[1]) for n, a in log if n == "build_model"]

            # default: auto X9 on (no bit 32), no ground plane, no X4 call
            x4, bm = run()
            self.assertEqual((x4, len(bm)), ([], 1))
            self.assertEqual(bm[0][1] & 32, 0)
            # force_skirt_x9 off -> bit 32 and not the legacy bit 16 (non-PMX scene)
            p.force_skirt_x9 = False
            self.assertEqual([f[1] & 48 for f in run()[1]], [32])
            p.force_skirt_x9 = True

            # PMX path shares _fin: stub lib records the flags
            class _L:
                def __init__(s, fail=0):
                    s.f, s.fail, s.x4 = [], fail, []
                group_chains = select_colliders = run_preflight = lambda s, *a: None

                def build_model(s, c, f):
                    s.f.append(list(f))
                    if s.fail:
                        s.fail -= 1
                        raise bridge.RigError(15)

                def set_x4_prims(s, c, pr, n):
                    s.x4.append((pr._obj.f, n))

            for fs in (True, False):
                for bd in (0, 1):
                    p.force_skirt_x9 = fs
                    st = _L()
                    sampling._fin(st, 0, p, bd)
                    self.assertEqual((st.f[0][1] & 32) != 0, not fs, (fs, bd))
                    self.assertEqual(st.f[0][1] & 16, 0)
            p.force_skirt_x9 = True

            # (地面,(A)): the horizontal ground plane goes to the core ground of the session
            # (rig 1.5 session_set_ground), never to an X4 kind 4 plane; the build gains HINGE_YIELD (1024).
            self.assertEqual(p.ground_margin, 0.012)
            p.ground_plane = True
            self.assertIn("ground_margin", {n for n, _ in _draw_all(ctx).props})
            p.ground_plane, p.ground_z = True, 0.25
            x4, bm = run()
            self.assertEqual((x4, len(bm)), ([], 1))
            self.assertEqual(bm[0][1] & 1024, 1024)
            for bd in (0, 1):
                st = _L()
                sampling._fin(st, 0, p, bd)
                self.assertEqual((st.f[0][1] & 1024, st.x4), (1024, []))
            p.ground_plane = False
            self.assertEqual(run()[1][0][1] & 1024, 0)
            p.hinge_yield = True
            self.assertEqual(run()[1][0][1] & 1024, 1024)
            p.hinge_yield = False
            # status 15 is no longer swallowed (no X4 ground to drop and retry without)
            for gp in (False, True):
                p.ground_plane = gp
                fail15[0] = 1
                with self.assertRaises(bridge.RigError):
                    run()
                fail15[0] = 0
                st = _L(fail=1)
                with self.assertRaises(bridge.RigError):
                    sampling._fin(st, 0, p, 0)
                self.assertEqual(len(st.f), 1)

            # the session gets the ground right after session_create (real DLL, Blender Z-up convention)
            for n, f in saved.items():
                setattr(lib, n, f)
            got = bridge.ns(bridge.Ground)
            p.ground_plane, p.ground_z, p.ground_margin = True, 0.25, 0.02
            sc.frame_set(1)
            l2, c2, s2, *_ = sampling.open_session(sc, arm, p, False)
            try:
                l2.session_get_ground(s2, bridge.by(got))
                self.assertEqual((got.f, list(got.pt), list(got.n), got.m), (1, [0.0, 0.0, 0.25], [0.0, 0.0, 1.0], 0.02))
            finally:
                l2.session_destroy(s2)
                l2.destroy(c2)
            p.ground_plane = False
            l2, c2, s2, *_ = sampling.open_session(sc, arm, p, False)
            try:
                got.f = 9
                l2.session_get_ground(s2, bridge.by(got))
                self.assertEqual((got.f, got.m), (0, 0.0))
            finally:
                l2.session_destroy(s2)
                l2.destroy(c2)
            p.ground_z, p.ground_margin = 0.0, 0.012
        finally:
            for n, f in saved.items():
                setattr(lib, n, f)
            miyura_blender.unregister()

    def test_r5_r7_empty_alert_ignore_masks_skip_static_clear_and_toggles(self):
        miyura_blender.register()
        try:
            # 1. PMX 场景：静态刚体在组 1，动态链在组 0 且 ignore_mask 全 1（屏蔽组 1）-> 触发 empty_after_filter 告警
            ctx, sc, arm, *_ = _build_scene(n_chains=2, nodes_per_chain=3, total_bones=16)
            p = sc.miyura
            # 移除默认非 PMX 刚体，构造完整 PMX 刚体与关节
            BPF.data.objects[:] = [arm]
            sc.objects[:] = [arm]

            def add_rb(name, bone, tp, grp, mask_bits, pos):
                o = _MockObject(name, "EMPTY")
                o.mmd_type = "RIGID_BODY"
                o.mmd_rigid = type(
                    "RB",
                    (),
                    {
                        "bone": bone,
                        "type": str(tp),
                        "shape": "SPHERE",
                        "collision_group_number": grp,
                        "collision_group_mask": [bool((mask_bits >> i) & 1) for i in range(16)],
                    },
                )()
                o.bound_box = [(-0.04, -0.04, -0.04), (0.04, 0.04, 0.04)]
                o.matrix_world[:3, 3] = pos
                BPF.data.objects.append(o)
                sc.objects.append(o)
                return o

            def add_jt(name, o1, o2):
                o = _MockObject(name, "EMPTY")
                o.mmd_type = "JOINT"
                o.rigid_body_constraint = type("JC", (), {"object1": o1, "object2": o2})()
                BPF.data.objects.append(o)
                sc.objects.append(o)

            r_head = add_rb("rb_head", "head", 0, 1, 0, [0.0, 0.0, 1.2])
            for c in range(2):
                prev = r_head
                for j in range(3):
                    rb = add_rb(f"rb_h_{c}_{j}", f"hair_{c}_{j}_L", 1, 0, 0xFFFF, [0.25 + 0.06 * c, 0.0, 1.3 - 0.12 * j])
                    add_jt(f"jt_{c}_{j}", prev, rb)
                    prev = rb

            # 默认 PMX 模式：s_empty_col == 2，告警显示在分析与碰撞面板
            op = ui.MIYURA_OT_act()
            op.act, op.idx = "analyze", -1
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertEqual(p.s_empty_col, 2)
            self.assertEqual(p.s_col, 1)
            lay = _draw_all(ctx)
            self.assertTrue(any("2 条物理链因碰撞组掩码过滤后无任何碰撞体" in t for t in lay.labels))

            # 开启 ignore_masks -> s_empty_col 归零
            p.ignore_masks = True
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertEqual(p.s_empty_col, 0)
            p.ignore_masks = False

            # 一键清空全部碰撞体（clear_col）：PMX 模式下置 pmx_skip_static=True、mesh_fit=False -> s_col == 0
            op.act, op.idx = "clear_col", -1
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertFalse(p.mesh_fit)
            self.assertTrue(p.pmx_skip_static)
            self.assertEqual(p.s_col, 0)
            self.assertEqual(p.s_empty_col, 0)

            # 恢复静态刚体后测试单链 tog_col 与分组 grp_col 开关
            p.pmx_skip_static = False
            p.ignore_masks = True
            op.act, op.idx = "analyze", -1
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertTrue(all(ch.col_on for ch in p.chains))

            # 单链关闭链 0 碰撞
            op.act, op.idx = "tog_col", 0
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertFalse(p.chains[0].col_on)
            self.assertTrue(p.chains[1].col_on)
            self.assertEqual(p.s_empty_col, 0)
            # 再点一次恢复链 0
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertTrue(p.chains[0].col_on)

            # 分组一键关闭本组全部链 -> 再次点击恢复
            op.act, op.idx = "grp_col", -1
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertTrue(all(not ch.col_on for ch in p.chains))
            self.assertEqual(p.s_empty_col, 0)
            self.assertEqual(op.execute(ctx), {"FINISHED"})
            self.assertTrue(all(ch.col_on for ch in p.chains))
        finally:
            miyura_blender.unregister()


if __name__ == "__main__":
    unittest.main(verbosity=2)
