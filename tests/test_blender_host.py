# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Blender add-on host tests against a mocked `bpy` and the real miyura.dll (argv[1] or env MIYURA_RIG_DLL).

Other Blender tests import this module for the mock (`import test_blender_host as H`)."""
import ast
import glob
import math
import os
import sys
import types
import unittest

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PKG_DIR = os.path.join(ROOT, "hosts", "blender", "miyura_blender")
sys.path.insert(0, os.path.join(ROOT, "hosts", "blender"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
DLL = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 and os.path.isfile(sys.argv[1]) else os.environ.get(
    "MIYURA_RIG_DLL", os.path.join(ROOT, "build", "msvc", "Release", "miyura.dll"))
sys.argv = sys.argv[:1]
F32 = np.float32
SIM = 35  # twintail_R_01 of the synthetic humanoid (a simulated bone)


# ---------------------------------------------------------------- property groups, operators, panels
class _Collection(list):
    def __init__(self, cls):
        super().__init__()
        self._cls = cls

    def add(self):
        item = self._cls()
        self.append(item)
        return item

    def remove(self, idx):
        del self[idx]


class PropDef:
    def __init__(self, kind, **kw):
        self.kind, self.kw = kind, kw

    def default(self):
        if self.kind == "coll":
            return _Collection(self.kw["type"])
        d = self.kw.get("default")
        if self.kind == "enum":
            items = self.kw["items"]
            items = items(None, None) if callable(items) else items  # dynamic items: Blender takes an int default
            d = items[d if isinstance(d, int) else 0][0] if d is None or isinstance(d, int) else d
        return d


class PropertyGroup:
    def __init__(self):
        for cls in reversed(type(self).__mro__):
            for k, v in getattr(cls, "__annotations__", {}).items():
                if isinstance(v, PropDef):
                    object.__setattr__(self, k, v.default())

    def __setattr__(self, k, v):
        spec = next((c.__annotations__[k] for c in type(self).__mro__ if k in getattr(c, "__annotations__", {})), None)
        object.__setattr__(self, k, v)
        upd = spec.kw.get("update") if isinstance(spec, PropDef) else None
        if upd:
            upd(self, bpy.context)

    # ID properties (keys a registered property group does not declare, e.g. the 0.1.1 settings of an old file)
    def _ids(self):
        if "_idp" not in self.__dict__:
            object.__setattr__(self, "_idp", {})
        return self.__dict__["_idp"]

    def __getitem__(self, k):
        return self._ids()[k]

    def __setitem__(self, k, v):
        self._ids()[k] = v

    def __contains__(self, k):
        return k in self._ids()

    def get(self, k, default=None):
        return self._ids().get(k, default)


class Operator:
    def __init__(self):
        self.reports = []

    def report(self, kind, msg):
        self.reports.append((kind, msg))


class Panel:
    def __init__(self, layout=None):
        self.layout = layout


class UIList:
    pass


class Layout:
    def __init__(self, root=None):
        self.root = root or self
        self.props, self.labels, self.ops = [], [], []

    def _c(self, **kw):
        return Layout(self.root)

    column = row = box = split = _c

    def separator(self, **kw):
        pass

    def prop(self, obj, name, **kw):
        self.root.props.append(name)

    def label(self, text="", **kw):
        self.root.labels.append(text)

    def operator(self, idname, text="", **kw):
        self.root.ops.append(idname)
        return types.SimpleNamespace()

    def template_list(self, listtype, list_id, dataptr, propname, active_dataptr, active_propname, **kw):
        self.root.props.append(propname)


# ---------------------------------------------------------------- animation data
class KeyPoints:
    def __init__(self):
        self.co, self.interp = np.empty(0, F32), []

    def __len__(self):
        return len(self.co) // 2

    def clear(self):
        self.co, self.interp = np.empty(0, F32), []

    def add(self, n):
        self.co = np.concatenate([self.co, np.zeros(2 * n, F32)])

    def foreach_set(self, attr, buf):
        if attr == "co":
            assert len(buf) == len(self.co), (len(buf), len(self.co))
            self.co[:] = np.asarray(buf, F32)
        elif attr == "interpolation":
            self.interp = list(buf)
        else:
            raise ValueError(attr)


class FCurve:
    def __init__(self, path, index=0, group=""):
        self.data_path, self.array_index, self.group, self.mute = path, index, group, False
        self.keyframe_points, self.updated = KeyPoints(), 0

    def update(self):
        self.updated += 1


class FCurves(list):
    def find(self, path, index=0):
        return next((f for f in self if f.data_path == path and f.array_index == index), None)

    def new(self, path, index=0, action_group=""):
        f = FCurve(path, index, action_group)
        self.append(f)
        return f


class Action(dict):
    def __init__(self, name):
        super().__init__()
        self.name, self.fcurves = name, FCurves()


class _ChannelbagFCurves(FCurves):
    def new(self, path, index=0):  # Blender's ActionChannelbagFCurves.new has no group argument
        return super().new(path, index)


class _Bag:
    def __init__(self):
        self.fcurves = _ChannelbagFCurves()


class _Strip:
    def __init__(self):
        self.bags = {}

    def channelbag(self, slot, ensure=False):
        return self.bags.setdefault(id(slot), _Bag())

    @property
    def channelbags(self):
        return list(self.bags.values())


class _List(list):
    def __init__(self, make):
        super().__init__()
        self.make = make

    def new(self, *a, **kw):
        x = self.make()
        self.append(x)
        return x


class LayeredAction(dict):
    """Blender 4.4+ action: slots -> layers -> strips -> channelbags."""

    def __init__(self, name):
        super().__init__()
        self.name = name
        self.slots = _List(lambda: types.SimpleNamespace(handle=len(self.slots) + 1))
        self.layers = _List(lambda: types.SimpleNamespace(strips=_List(_Strip)))


class AnimData:
    def __init__(self):
        self.action = self.action_slot = None


# ---------------------------------------------------------------- armature, meshes, scene
class Bone:
    def __init__(self, name, parent, head, tail, use_deform=True):
        self.name, self.parent, self.use_deform = name, parent, use_deform
        self.head_local, self.tail_local = np.asarray(head, F32), np.asarray(tail, F32)


class Bones(list):
    def foreach_get(self, attr, buf):
        buf[:] = np.stack([getattr(b, attr) if attr != "matrix_local" else b.mat for b in self]).reshape(-1)


class PoseBone:
    def __init__(self, name):
        self.name, self.rotation_mode, self.constraints = name, "XYZ", []
        self.rotation_quaternion, self.location = (1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0)


class PoseBones(list):
    def __init__(self, items, mats, quats, locs):
        super().__init__(items)
        self.arr = {"matrix": mats, "rotation_quaternion": quats, "location": locs}

    def get(self, name, default=None):
        return next((p for p in self if p.name == name), default)

    def foreach_get(self, attr, buf):
        buf[:] = self.arr[attr].reshape(-1)

    def foreach_set(self, attr, buf):
        self.arr[attr][...] = np.asarray(buf, F32).reshape(self.arr[attr].shape)


class Vertex:
    def __init__(self, groups):
        self.groups = groups


class Verts(list):
    def __init__(self, co, groups):
        super().__init__(Vertex(g) for g in groups)
        self.co = np.asarray(co, F32)

    def foreach_get(self, attr, buf):
        assert attr == "co"
        buf[:] = self.co.reshape(-1)


class Obj:
    def __init__(self, name, kind):
        self.name, self.type = name, kind
        self.matrix_world = np.eye(4)
        self.modifiers, self.animation_data, self.data, self.pose = [], None, None, None
        self.parent, self.parent_type, self.parent_bone = None, "OBJECT", ""
        self.vertex_groups, self.hide_viewport = [], False

    def animation_data_create(self):
        if self.animation_data is None:
            self.animation_data = AnimData()
        return self.animation_data


class Scene:
    def __init__(self):
        self.objects, self.frame_start, self.frame_end, self.frame_current = [], 1, 24, 1
        self.render = types.SimpleNamespace(fps=24, fps_base=1.0)
        self.unit_settings = types.SimpleNamespace(scale_length=1.0)
        self.on_frame_set, self.sets = None, 0

    def frame_set(self, f, subframe=0.0):
        self.frame_current, self.sets = int(f), self.sets + 1
        if self.on_frame_set:
            self.on_frame_set(int(f))


class SpaceView3D:
    handlers = []

    @classmethod
    def draw_handler_add(cls, fn, args, region, kind):
        cls.handlers.append(fn)
        return fn

    @classmethod
    def draw_handler_remove(cls, h, region):
        cls.handlers.remove(h)


def install_mock_bpy():
    bpy = types.ModuleType("bpy")
    mk = lambda kind: (lambda **kw: PropDef(kind, **kw))
    bpy.props = types.SimpleNamespace(BoolProperty=mk("bool"), IntProperty=mk("int"), FloatProperty=mk("float"), StringProperty=mk("str"),
                                      EnumProperty=mk("enum"), FloatVectorProperty=mk("vec"), PointerProperty=mk("ptr"),
                                      CollectionProperty=mk("coll"))
    bpy.types = types.SimpleNamespace(PropertyGroup=PropertyGroup, Operator=Operator, Panel=Panel, UIList=UIList,
                                      Scene=type("Scene", (), {}), SpaceView3D=SpaceView3D)
    bpy.app = types.SimpleNamespace(handlers=types.SimpleNamespace(frame_change_post=[], load_pre=[]))
    bpy.registered = []
    bpy.utils = types.SimpleNamespace(register_class=bpy.registered.append,
                                      unregister_class=lambda c: bpy.registered.remove(c) if c in bpy.registered else None)

    class Objects(list):
        def get(self, name, default=None):
            return next((o for o in self if o.name == name), default)

    class Actions(list):
        def new(self, name):
            a = Action(name)
            self.append(a)
            return a

    bpy.data = types.SimpleNamespace(objects=Objects(), actions=Actions())
    bpy.path = types.SimpleNamespace(abspath=lambda p: p)
    bpy.context = types.SimpleNamespace(scene=None, view_layer=types.SimpleNamespace(update=lambda: None))
    sys.modules["bpy"] = bpy
    return bpy


bpy = install_mock_bpy()
import miyura_blender  # noqa: E402
from miyura_blender import assets, bake, bridge, diag, preview, sampling, ui  # noqa: E402
import miyura_diag_dump as D  # noqa: E402


def _frame(head, tail):
    """Bone matrix like Blender's (columns X, Y = head->tail, Z, position), stored the way foreach_get returns it: column-major."""
    h, t = np.asarray(head, np.float64), np.asarray(tail, np.float64)
    y = (t - h) / np.linalg.norm(t - h)
    ref = np.array([1.0, 0, 0]) if abs(y[0]) < 0.9 else np.array([0, 0, 1.0])
    z = np.cross(ref, y)
    z /= np.linalg.norm(z)
    x = np.cross(y, z)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = x, y, z, h
    return m


def zup(p):
    """The synthetic character is Y-up; Blender is Z-up."""
    return (p[0], -p[2], p[1])


class Rig:
    """A mocked Blender scene holding the synthetic humanoid of tools/miyura_diag_dump.py (Z-up, +Y bones, skinned mesh, animation)."""

    def __init__(self, helpers=0, skin=True, constraints=(), mmd=False, rename=None, world=None, sway=0.0, skirt_r=0.17):
        bpy.data.objects.clear()
        bpy.data.actions.clear()
        bpy.app.handlers.frame_change_post.clear()
        s = D.make_synthetic(skirt_r=skirt_r)
        names = list(s.names)
        parent = list(s.parent)
        head = [zup(h) for h in s.head]
        tail = [zup(t) for t in s.tail]
        for i in range(helpers):  # unrelated helper bones hanging off the root, far from the body
            names.append(f"helper_{i}")
            parent.append(0)
            head.append((0.0, 0.3 + 0.01 * i, 0.9))
            tail.append((0.0, 0.3 + 0.01 * i, 0.95))
        if rename:
            names = [rename(n) for n in names]
        self.names, self.parent, self.head, self.tail = names, parent, head, tail
        bones, self.rest = Bones(), []
        for i, n in enumerate(names):
            b = Bone(n, bones[parent[i]] if parent[i] >= 0 else None, head[i], tail[i])
            b.mat = _frame(head[i], tail[i]).T.astype(F32)  # column-major block
            b.matrix_local = b.mat.T  # as Blender's Bone.matrix_local reads
            bones.append(b)
            self.rest.append(b.mat)
        nb = len(names)
        self.mats = np.stack(self.rest).astype(F32)
        self.quats = np.zeros((nb, 4), F32)
        self.quats[:, 0] = 1
        self.locs = np.zeros((nb, 3), F32)
        pbs = PoseBones([PoseBone(n) for n in names], self.mats, self.quats, self.locs)
        self.pbs = pbs
        for i in constraints:
            pbs[i].constraints.append(types.SimpleNamespace(mute=False))
        self.arm = Obj("Arm", "ARMATURE")
        self.arm.data, self.arm.pose = types.SimpleNamespace(bones=bones), types.SimpleNamespace(bones=pbs)
        if world is not None:
            self.arm.matrix_world = np.asarray(world, np.float64)
        self.act = bpy.data.actions.new("Base")
        for n in names[:3]:
            self.act.fcurves.new(f'pose.bones["{n}"].location', 0)
        self.arm.animation_data_create().action = self.act
        self.mesh = None
        objs = [self.arm]
        if skin:
            co = [zup(p) for p, _ in s.skin]
            self.mesh = Obj("Body", "MESH")
            self.mesh.matrix_world = self.arm.matrix_world.copy()
            self.mesh.vertex_groups = [types.SimpleNamespace(name=n) for n in names]
            self.mesh.data = types.SimpleNamespace(vertices=Verts(co, [[types.SimpleNamespace(group=b, weight=1.0)] for _, b in s.skin]))
            self.mesh.modifiers = [types.SimpleNamespace(type="ARMATURE", object=self.arm, show_viewport=True)]
            objs.append(self.mesh)
        if mmd:
            for k, t in enumerate(("RIGID_BODY", "JOINT")):
                o = Obj(f"mmd_{k}", "EMPTY")
                o.mmd_type, o.hide_viewport = t, False
                objs.append(o)
        bpy.data.objects.extend(objs)
        self.sc = Scene()
        self.sc.objects = objs
        bpy.context.scene = self.sc
        self.sway = sway
        self.sc.on_frame_set = self._pose
        self.sc.miyura = ui.MiyuraProps()
        self.p = self.sc.miyura
        self.p.dll_path = DLL
        self.cb = types.SimpleNamespace(object=self.arm, scene=self.sc)

    def _pose(self, f):
        """Whole body slides along +X (armature space) by sway * sin; the pose matrix block is the transpose, so the offset goes on row 3."""
        self.mats[:] = np.stack(self.rest)
        self.mats[:, 3, 0] += F32(self.sway * math.sin(f * 0.4))

    def bone(self, name):
        return self.names.index(name)

    def subtree(self, name):
        root = self.bone(name)
        out = {root}
        for i in range(len(self.names)):
            if self.parent[i] in out:
                out.add(i)
        return sorted(out)

    def swing(self, root, axis, angle):
        """Pose blocks of the whole rest pose with the subtree of `root` rotated about `axis` through its head (true matrix M' = T R T^-1 M)."""
        ax = np.asarray(axis, np.float64) / np.linalg.norm(axis)
        k = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        rot = np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * (k @ k)
        piv = np.asarray(self.head[self.bone(root)], np.float64)
        t = np.eye(4)
        t[:3, :3], t[:3, 3] = rot, piv - rot @ piv
        out = np.stack(self.rest).astype(np.float64)
        for i in self.subtree(root):
            out[i] = (t @ out[i].T).T  # block = M^T
        return out.astype(F32)


def new_rig(**kw):
    return Rig(**kw)


# ---------------------------------------------------------------- tests
class TestStatic(unittest.TestCase):
    def test_package_budget_and_forbidden_names(self):
        # No per-file limits and no fixed file list; one total budget for the whole
        # add-on source (Python, presets, manifest, notices; the bundled DLL excluded) of 1024 KB.
        files = sorted(f for f in glob.glob(os.path.join(PKG_DIR, "**", "*"), recursive=True)
                       if os.path.isfile(f) and "__pycache__" not in f and not f.endswith((".dll", ".so", ".dylib", ".pyc")))
        total, bad = 0, {"quat_mul", "quat_multiply", "quat_normalize", "ortho_matrix", "orthonormalize", "euler_to_quat", "quat_to_matrix", "matrix_to_quat"}
        for f in files:
            with open(f, "rb") as fh:
                raw = fh.read()
            total += len(raw)
            if not f.endswith(".py"):
                continue
            self.assertNotIn(b"\r\n", raw)
            self.assertNotIn(b"keyframe_insert", raw)
            for node in ast.walk(ast.parse(raw.decode("utf-8"))):
                if isinstance(node, ast.FunctionDef):
                    self.assertNotIn(node.name.lower(), bad)
        print(f"\n[static] add-on source {total} bytes (< 1048576)")
        self.assertLess(total, 1048576)

    def test_dependencies_stay_inside_blender_and_the_stdlib(self):
        # Replaces the fixed file list: every module may import only the standard library, Blender's own modules,
        # numpy (bundled with Blender) and the package itself.
        allowed = {"bpy", "mathutils", "gpu", "gpu_extras", "bmesh", "numpy"}
        stdlib = set(getattr(sys, "stdlib_module_names", ())) or {"ast", "ctypes", "hashlib", "json", "math", "os", "shutil",
                                                                 "struct", "sys", "time", "types", "re", "glob", "zipfile"}
        for f in sorted(glob.glob(os.path.join(PKG_DIR, "*.py"))):
            with open(f, encoding="utf-8") as fh:
                tree = ast.parse(fh.read())
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    mods = [a.name.split(".")[0] for a in node.names]
                elif isinstance(node, ast.ImportFrom):
                    if node.level > 0:
                        continue
                    mods = [(node.module or "").split(".")[0]]
                else:
                    continue
                for mname in mods:
                    self.assertTrue(mname in allowed or mname in stdlib, f"{os.path.basename(f)} imports {mname}")

    def test_version_follows_the_release(self):
        self.assertEqual(miyura_blender.bl_info["version"], (0, 1, 2))
        with open(os.path.join(PKG_DIR, "blender_manifest.toml"), encoding="utf-8") as fh:
            self.assertIn('version = "0.1.2"', fh.read())


class TestRegistration(unittest.TestCase):
    def test_register_unregister_and_property_set(self):
        miyura_blender.register()
        try:
            names = {c.__name__ for c in bpy.registered}
            self.assertTrue({"MiyuraProps", "MIYURA_PT_main", "MIYURA_OT_analyze", "MIYURA_OT_bake", "MIYURA_OT_export_asset"} <= names)
            p = ui.MiyuraProps()
            for k in ("fabric", "warmup_steps", "max_dt_clamp", "lin_inertia", "ang_inertia", "cut_frames", "show_debug", "use_vrm", "asset_on"):
                self.assertTrue(hasattr(p, k), k)
            self.assertEqual(p.fabric, "cotton_linen")
            self.assertFalse(p.show_debug)
            self.assertIn(ui._load_pre if hasattr(ui, "_load_pre") else ui._on_load, bpy.app.handlers.load_pre)
        finally:
            miyura_blender.unregister()
        self.assertEqual(bpy.registered, [])
        self.assertEqual(bpy.app.handlers.load_pre, [])

    def test_four_fabric_tiers(self):
        items = [i[0] for i in ui.Z["props"]["fabric"][4]["items"]]
        self.assertEqual(items, ["silk_chiffon", "cotton_linen", "denim_wool", "leather_armor"])
        self.assertEqual(tuple(items), sampling.FABRICS)

    def test_chinese_labels_everywhere(self):
        for k, spec in ui.Z["props"].items():
            self.assertTrue(any("一" <= c <= "鿿" for c in spec[2]), k)

    def test_panel_draws_every_group(self):
        r = new_rig()
        lay = Layout()
        r.p.use_vrm = r.p.ground_plane = r.p.wind_on = r.p.asset_on = True
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))  # simple mode (default): semantic sliders only
        self.assertIn("fabric", lay.root.props)
        for name in ("warmup_steps", "ed_stiff", "dll_path", "asset_path"):
            self.assertNotIn(name, lay.root.props)
        lay = Layout()
        r.p.pro_mode = True
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        for name in ("fabric", "warmup_steps", "lin_inertia", "cut_frames", "show_debug", "vrm_path", "wind_gust", "asset_path"):
            self.assertIn(name, lay.root.props)
        self.assertIn("miyura.export_asset", lay.root.ops)
        lay = Layout()
        r.p.use_vrm = r.p.wind_on = False
        ui.MIYURA_PT_main(lay).draw(types.SimpleNamespace(scene=r.sc))
        self.assertNotIn("vrm_path", lay.root.props)
        self.assertNotIn("wind", lay.root.props)


class TestPipeline(unittest.TestCase):
    @staticmethod
    def _run(world, frames=8, sway=0.15, fit=True):
        r = new_rig(world=world, sway=sway)
        r.p.mesh_fit = fit
        r.p.disable_pushout = True  # a pushed rest node turns its bone at reset; this test is about frames
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        out = []
        try:
            for f in range(frames):
                r.sc.frame_set(f)
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                q, loc = sess.step(sampling.step_options(r.p, f, 1 / 24, f == 0), sess.world)
                assert np.isfinite(q).all() and np.isfinite(loc).all()
                out.append(2 * np.arccos(np.minimum(1.0, np.abs(q[:, 0]))))  # rotation angle: independent of the bone roll
            skirt = np.array([r.names[i].startswith("skirt_") for i in sess.rows])
            return np.array(out), model.counts.chain_count, skirt
        finally:
            sess.close()
            model.close()

    def test_reset_frame_is_identity_and_world_matrix_is_honoured(self):
        base, chains, skirt = self._run(None, sway=0.0, fit=False)
        self.assertGreater(chains, 0)
        self.assertEqual(float(base[0].max()), 0.0, "the reset frame must output the rest pose")

        def rot(a):
            c, s = math.cos(a), math.sin(a)
            m = np.eye(4)
            m[:2, :2] = [[c, -s], [s, c]]
            m[2, 3] = 0.5
            return m
        moved, _, _ = self._run(rot(1.1), sway=0.0, fit=False)  # yaw + lift: local rotation angles are invariant if the world conversion is exact
        d = np.abs(base - moved).max(axis=0)
        self.assertTrue(skirt.any() and not skirt.all())
        self.assertLess(float(d[~skirt].max()), 1e-4)  # hair
        # The ring is exactly symmetric and gives way where it is compressed, so rounding picks the side a few bones turn to: lifting it
        # by 1 um alone moves one by 3.2e-3 rad, by 0.5 m 1.2e-2. The others stay within 1e-3.
        self.assertLess(float(np.percentile(d[skirt], 90)), 1e-3)
        self.assertLess(float(d.max()), 1.5e-2)

    def test_moving_root_makes_hair_react_and_stay_finite(self):
        r = new_rig(sway=0.25)
        lib = bridge.load_lib(DLL)
        model = sampling.build_pipeline(lib, r.arm, r.p)
        sess = sampling.Session(lib, model, r.p)
        try:
            qs = []
            for f in range(1, 25):
                r.sc.frame_set(f)
                sampling.sample_pose(r.arm, sess.pose, sampling.world_matrix(r.arm), sess.world)
                q, _ = sess.step(sampling.step_options(r.p, f, 1 / 24, f == 1), sess.world)
                qs.append(q.copy())
                self.assertTrue(np.isfinite(q).all())
            self.assertGreater(max(np.abs(x[:, 0] - 1).max() for x in qs), 1e-3, "no secondary motion at all")
        finally:
            sess.close()
            model.close()

    def test_preview_starts_steps_and_restores(self):
        r = new_rig(sway=0.2, constraints=(SIM,), mmd=True)
        before = (r.quats.copy(), [pb.rotation_mode for pb in r.pbs])
        counts = preview.start_preview(r.cb, r.p)
        try:
            self.assertGreater(counts.chain_count, 0)
            self.assertTrue(preview.is_active())
            self.assertTrue(r.pbs[SIM].constraints[0].mute)
            self.assertTrue(all(o.hide_viewport for o in r.sc.objects if getattr(o, "mmd_type", "")))
            for f in (1, 2, 3, 9, 10):
                r.sc.frame_set(f)
                preview._step_frame(r.sc)
                self.assertEqual(preview.last_error(), "")
            self.assertGreater(np.abs(r.quats - before[0]).max(), 1e-4)
        finally:
            preview.stop_preview()
        self.assertFalse(preview.is_active())
        self.assertFalse(r.pbs[SIM].constraints[0].mute)
        self.assertFalse(any(o.hide_viewport for o in r.sc.objects if getattr(o, "mmd_type", "")))
        self.assertTrue(np.array_equal(r.quats, before[0]))
        self.assertEqual([pb.rotation_mode for pb in r.pbs], before[1])
        self.assertEqual(bpy.app.handlers.frame_change_post, [])

    def test_bake_writes_keys_clear_removes_them(self):
        for layered in (False, True):
            r = new_rig(sway=0.2, constraints=(SIM,))
            if layered:
                act = LayeredAction("L")
                bpy.data.actions.append(act)
                r.arm.animation_data.action = act
            res = bake.run_bake(r.cb, r.p)
            act = r.arm.animation_data.action
            bag = bake.fcurve_bag(r.arm, act)
            rot = [f for f in bag if f.data_path.endswith(".rotation_quaternion")]
            self.assertEqual(len(rot), 4 * res["n_bones"])
            self.assertTrue(all(len(f.keyframe_points) == res["n_frames"] for f in rot))
            self.assertEqual(sorted(act["miyura"]), sorted(set(act["miyura"])))
            self.assertTrue(r.pbs[SIM].constraints[0].mute)
            self.assertEqual(r.sc.frame_current, 1)
            op = ui.OPERATORS[4]()
            self.assertEqual(op.execute(types.SimpleNamespace(object=r.arm, scene=r.sc)), {"FINISHED"})
            self.assertEqual([f for f in bake.fcurve_bag(r.arm, act) if f.data_path.endswith(".rotation_quaternion")], [])
            self.assertFalse(r.pbs[SIM].constraints[0].mute)
            self.assertNotIn("miyura", act)

    def _location_bones(self, r):
        """Bones with all three location curves (the base action has single-axis curves of its own)."""
        axes = {}
        for f in bake.fcurve_bag(r.arm, r.arm.animation_data.action):
            if f.data_path.endswith(".location"):
                axes.setdefault(f.data_path.split('"')[1], set()).add(f.array_index)
        return {n for n, a in axes.items() if a == {0, 1, 2}}

    def test_bake_writes_the_positions_of_sheet_bones_only(self):
        r = new_rig(sway=0.2)
        res = bake.run_bake(r.cb, r.p)
        self.assertGreaterEqual(res["n_sheets"], 1)
        act = r.arm.animation_data.action
        cloth = set(act["miyura_sheet"])
        self.assertTrue(cloth and cloth < set(act["miyura"]), "the rig has sheet bones and chain bones")
        self.assertEqual(self._location_bones(r), cloth)
        values = {(f.data_path, f.array_index): f.keyframe_points.co[1::2].copy() for f in bake.fcurve_bag(r.arm, act)
                  if f.data_path.endswith(".location") and f.data_path.split('"')[1] in cloth}
        self.assertGreater(max(np.abs(v).max() for v in values.values()), 1e-4, "the cloth leaves its rest distances")
        # a re-bake reads the animation, not the positions the first one wrote
        with sampling.unbaked(r.arm):
            self.assertTrue(all(f.mute for f in bake.fcurve_bag(r.arm, act)
                                if f.data_path.endswith(".location") and f.data_path.split('"')[1] in cloth))
        bake.run_bake(r.cb, r.p)
        for f in bake.fcurve_bag(r.arm, act):
            if (f.data_path, f.array_index) in values:
                self.assertTrue(np.array_equal(f.keyframe_points.co[1::2], values[f.data_path, f.array_index]))
        # a bone that had a sheet's position and is none now loses the curves
        other = sorted(set(act["miyura"]) - cloth)[0]
        for ax in range(3):
            bake.fcurve_bag(r.arm, act).new(f'pose.bones["{other}"].location', index=ax)
        act["miyura_sheet"] = sorted(cloth | {other})
        bake.run_bake(r.cb, r.p)
        self.assertEqual(self._location_bones(r), cloth)
        op = ui.OPERATORS[4]()
        self.assertEqual(op.execute(types.SimpleNamespace(object=r.arm, scene=r.sc)), {"FINISHED"})
        self.assertEqual(self._location_bones(r), set())
        self.assertNotIn("miyura_sheet", act)

    def test_bake_loc_adds_the_chain_bones(self):
        r = new_rig(sway=0.2)
        r.p.bake_loc = True
        bake.run_bake(r.cb, r.p)
        self.assertEqual(self._location_bones(r), set(r.arm.animation_data.action["miyura"]))

    def test_sheet_positions_follow_blenders_bone_settings(self):
        r = new_rig(sway=0.2)
        res = bake.run_bake(r.cb, r.p)
        self.assertEqual(res["n_connected"], 0)
        act = r.arm.animation_data.action
        name = max(act["miyura_sheet"])  # a lower row: it does move
        curves = lambda: np.stack([bake.fcurve_bag(r.arm, act).find(f'pose.bones["{name}"].location', index=a).keyframe_points.co[1::2]
                                   for a in range(3)], 1).copy()
        own = curves()
        bone = r.arm.data.bones[r.bone(name)]
        bone.use_local_location, bone.use_connect = False, True
        res = bake.run_bake(r.cb, r.p)
        self.assertEqual(res["n_connected"], 1)
        rest = bone.parent.matrix_local[:3, :3].T @ bone.matrix_local[:3, :3]  # own axes -> the parent's
        self.assertLess(float(np.abs(curves() - own @ rest.T).max()), 1e-6)

    def test_preview_writes_the_positions_of_sheet_bones_only(self):
        r = new_rig(sway=0.2)
        preview.start_preview(r.cb, r.p)
        try:
            sess = preview._S["sess"]
            cloth, chains = sess.rows[sess.sheet], sess.rows[~sess.sheet]
            self.assertTrue(len(cloth) and len(chains))
            for f in range(1, 13):
                r.sc.frame_set(f)
                preview._step_frame(r.sc)
            self.assertGreater(float(np.abs(r.locs[cloth]).max()), 1e-4)
            self.assertEqual(float(np.abs(r.locs[chains]).max()), 0.0)
        finally:
            preview.stop_preview()
        self.assertEqual(float(np.abs(r.locs).max()), 0.0)

    def test_bake_is_deterministic(self):
        outs = []
        for _ in range(2):
            r = new_rig(sway=0.2)
            bake.run_bake(r.cb, r.p)
            outs.append(np.concatenate([f.keyframe_points.co for f in bake.fcurve_bag(r.arm, r.arm.animation_data.action)
                                        if f.data_path.endswith(".rotation_quaternion")]))
        self.assertTrue(np.array_equal(outs[0], outs[1]))


class TestErrors(unittest.TestCase):
    def test_abi_mismatch_is_a_clear_error(self):
        r = new_rig()
        r.p.dll_path = os.path.join(ROOT, "build", "does_not_exist.dll")
        op = ui.OPERATORS[0]()
        self.assertEqual(op.execute(types.SimpleNamespace(object=r.arm, scene=r.sc)), {"CANCELLED"})
        self.assertIn("miyura.dll", op.reports[-1][1])

    def test_old_abi_library_is_rejected_not_crashed(self):
        import shutil
        import tempfile
        with tempfile.TemporaryDirectory() as d:
            kernel = os.path.join(os.path.dirname(DLL), "miyura_kernel.dll")
            if not os.path.isfile(kernel):
                self.skipTest("no core-only dll next to the rig dll")
            dst = os.path.join(d, "old.dll")
            shutil.copy(kernel, dst)
            with self.assertRaises(bridge.AbiMismatch) as cm:
                bridge.load_lib(dst)
            self.assertIn("ABI", str(cm.exception))


if __name__ == "__main__":
    unittest.main(verbosity=2)
