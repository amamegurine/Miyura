# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Miyura 骨骼链烘焙（Blender 宿主薄层）。

【已冻结】本脚本只作历史对照，不再维护、不接新功能；正式宿主是 hosts/blender/miyura_blender 插件。

在姿态模式下选中一根或多根骨骼，每根作为一条链的起始骨骼，运行“Miyura: Bake Chains”：
脚本从每根起始骨骼沿第一个子骨骼向下取出整条链，把全部链放进同一个 Miyura 实例一起求解，
逐帧读取各链父骨骼的世界变换交给核心，再把输出的节点矩阵写回链上各骨骼并插入关键帧。

- 起始骨骼的父骨骼若属于另一条被选中的链，该链自动作为子链依附上去；
  否则父骨骼（没有父骨骼时为骨架对象）提供外部父变换。
- 可选“相邻链互斥”：同一父骨骼下的兄弟链按绕父骨骼的方位角排序，每条以前一条为目标链
  （跨链目标球推斥），用来减少裙摆、多束头发之间的穿插。
- 可选多根碰撞骨骼，每根沿自身从头到尾放一个胶囊碰撞体。

本脚本只做坐标转换与调度：
  - Blender 世界空间（右手、Z 向上、米）→ Miyura 权威空间（右手、Y 向上、米）：
    轴映射 S：(x, y, z) → (x, z, −y)，det S = +1；刚体变换做双侧共轭 S·T·S⁻¹。
  - 父变换与碰撞骨骼变换去掉缩放后交给核心。
  - 骨骼局部轴（Blender 骨沿 +Y）与核心节点矩阵（骨段沿 +X）之间的固定偏移，
    由静止姿态下的节点矩阵求出。
"""

bl_info = {
    "name": "Miyura Bake Chains",
    "author": "Miyura",
    "version": (0, 2, 0),
    "blender": (3, 0, 0),
    "location": "View3D > Sidebar > Miyura",
    "category": "Animation",
}

import fnmatch
import math
import os
import sys
import time

import bpy
from mathutils import Matrix, Vector


def _script_dir():
    try:
        p = os.path.dirname(os.path.abspath(__file__))
        if os.path.isfile(os.path.join(p, "miyura_ctypes.py")):
            return p
    except NameError:
        pass
    for t in bpy.data.texts:
        if t.filepath and os.path.basename(t.filepath) == "miyura_bake.py":
            return os.path.dirname(bpy.path.abspath(t.filepath))
    return os.path.join("D:" + os.sep, "MMD", "Miyura", "hosts", "blender")


_HERE = _script_dir()
if _HERE not in sys.path:
    sys.path.insert(0, _HERE)
import miyura_ctypes as sy  # noqa: E402

_DEFAULT_DLL = os.path.normpath(os.path.join(_HERE, "..", "..", "build", "msvc", "Release", "miyura_kernel.dll"))

# Blender → Miyura 轴映射（双侧共轭）
_S = Matrix(((1, 0, 0, 0), (0, 0, 1, 0), (0, -1, 0, 0), (0, 0, 0, 1)))
_S_INV = _S.transposed()


def _rigid(m):
    """去掉缩放，只保留旋转与平移。"""
    loc, rot, _scale = m.decompose()
    return Matrix.Translation(loc) @ rot.to_matrix().to_4x4()


def _to_miyura(m_world):
    return _S @ _rigid(m_world) @ _S_INV


def _from_miyura(m):
    return _S_INV @ m @ _S


def _point_to_miyura(v):
    return (_S @ Vector((v.x, v.y, v.z, 1.0))).to_3d()


def _sy_mat(m):
    return sy.mat_from_rows([[m[r][c] for c in range(4)] for r in range(4)])


def _py_mat(sm):
    return Matrix([[sm.m[4 * r + c] for c in range(4)] for r in range(4)])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return Matrix(((c, -s, 0, 0), (s, c, 0, 0), (0, 0, 1, 0), (0, 0, 0, 1)))


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return Matrix(((c, 0, s, 0), (0, 1, 0, 0), (-s, 0, c, 0), (0, 0, 0, 1)))


def _aim_angles(v):
    """轴序 0 的角度分解（宿主侧用于由静止姿态推导模型参数）。"""
    t1 = math.atan2(v.y, v.x)
    t0 = math.atan2(-v.z, math.hypot(v.x, v.y))
    return t0, t1


def _collect_chain(root_pb, allowed=None):
    """从起始骨骼沿第一个子骨骼（按名字排序）向下取到末端；allowed 非空时只走其中的骨骼。"""
    chain = [root_pb]
    b = root_pb
    while True:
        kids = sorted((c for c in b.children if allowed is None or c.name in allowed), key=lambda c: c.name)
        if not kids:
            return chain
        b = kids[0]
        chain.append(b)


def _depth(pb):
    d = 0
    while pb.parent is not None:
        pb = pb.parent
        d += 1
    return d


def _anchor(pb, animated):
    """链的锚点骨骼：从父骨骼开始向上，跳过动作里没有关键帧的中间骨骼，
    返回第一根有关键帧的骨骼（没有动作或找不到时返回直接父骨骼）。用于分组与相邻链判定。"""
    p = pb.parent
    if p is None or not animated:
        return p
    q = p
    while q is not None:
        if q.name in animated:
            return q
        q = q.parent
    return p


def _azimuth(pb, anchor):
    """起始骨骼绕锚点骨骼轴（Blender 骨沿 +Y）的方位角，用于给相邻链排序。"""
    if anchor is None:
        return 0.0
    v = anchor.bone.matrix_local.inverted() @ pb.bone.head_local
    return math.atan2(v.z, v.x)


def _chain_geometry(q):
    """由父空间中的静止节点位置 q[0..N-1] 推导：基础根旋转、每节点刚度局部目标点，
    以及静止姿态下各节点矩阵（父空间），做法与核心的关节头对齐一致。"""
    t0, t1 = _aim_angles(q[1] - q[0])
    M = Matrix.Translation(q[0]) @ _rot_z(t1) @ _rot_y(t0)
    targets, frames = [], []
    for i in range(1, len(q)):
        L = (q[i] - q[i - 1]).length
        local = (M.inverted() @ q[i].to_4d()).to_3d()
        targets.append((L, (local.x, local.y, local.z)))
        a0, a1 = _aim_angles(local)
        seg = M @ _rot_z(a1) @ _rot_y(a0)
        frames.append(seg)  # 节点 i−1 的矩阵
        M = seg @ Matrix.Translation((L, 0.0, 0.0))
    frames.append(M)  # 末节点
    return (0.0, t0, t1), targets, frames


def _parse_colliders(arm, props):
    """`骨骼名[:半径]` 逗号分隔。每根骨骼沿自身从头到尾放一个胶囊（两端点都绑在该骨骼上）。"""
    cols = []
    text = props.collider_bones.strip()
    if not text:
        return cols
    for item in text.split(","):
        item = item.strip()
        if not item:
            continue
        name, _, r = item.partition(":")
        name = name.strip()
        pb = arm.pose.bones.get(name)
        if pb is None:
            raise RuntimeError("找不到碰撞骨骼 %s" % name)
        radius = float(r) if r.strip() else props.collider_radius
        cols.append((pb, radius))
    if len(cols) > 63:
        raise RuntimeError("碰撞骨骼最多 63 根（S1-21.3）")
    return cols


# ---------------------------------------------------------------- 自动查找链与碰撞骨骼
def _mmd_rigid_bodies(arm):
    """mmd_tools 导入 PMX 时建立的刚体对象：返回 [(骨骼名, 类型字符串, 形状, 尺寸)]；没有则返回空列表。
    类型 '0' 为跟随骨骼（静态），'1' / '2' 为物理运算（动态）。"""
    out = []
    bone_names = set(arm.data.bones.keys())
    for obj in bpy.data.objects:
        if getattr(obj, "mmd_type", "NONE") != "RIGID_BODY":
            continue
        rb = getattr(obj, "mmd_rigid", None)
        if rb is None:
            continue
        name = getattr(rb, "bone", "")
        if not name or name not in bone_names:
            continue
        dims = tuple(obj.dimensions)  # 场景中的实际尺寸（米，含导入缩放）
        out.append((name, str(getattr(rb, "type", "")), str(getattr(rb, "shape", "")), dims))
    return out


def _mmd_physics_bones(arm):
    """物理类刚体（类型 1、2）绑定的骨骼集合；不是 mmd_tools 模型时返回 None。"""
    rigids = _mmd_rigid_bodies(arm)
    if not rigids:
        return None
    return {name for (name, typ, _shape, _size) in rigids if typ in ("1", "2")}


def _animated_bone_names(arm):
    """当前动作里有关键帧的骨骼名（兼容旧式动作与 4.4 起的分层动作）。"""
    names = set()
    ad = arm.animation_data
    act = ad.action if ad else None
    if act is None:
        return names
    curves = []
    try:
        curves = list(act.fcurves)
    except Exception:  # noqa: BLE001
        curves = []
    if not curves:
        try:
            for layer in act.layers:
                for strip in layer.strips:
                    for bag in strip.channelbags:
                        curves.extend(bag.fcurves)
        except Exception:  # noqa: BLE001
            pass
    for fc in curves:
        dp = fc.data_path
        if dp.startswith('pose.bones["'):
            names.add(dp[len('pose.bones["'):].split('"]', 1)[0])
    return names


def _heuristic_physics_bones(arm):
    """没有刚体数据时的启发式：自身及全部子孙都没有关键帧、也没有约束的骨骼。"""
    animated = _animated_bone_names(arm)
    still = {}

    def visit(pb):
        ok = pb.name not in animated and len(pb.constraints) == 0
        for c in pb.children:
            ok = visit(c) and ok
        still[pb.name] = ok
        return ok

    for pb in arm.pose.bones:
        if pb.parent is None:
            visit(pb)
    return {n for n, ok in still.items() if ok}


def _find_roots(arm, physics):
    """链的起始骨骼：父骨骼不在 physics 中的 physics 骨骼；链在分叉处只走第一个子骨骼，
    其余分支各自成为新链的起始骨骼（烘焙时会自动作为子链依附）。"""
    roots = [pb for pb in arm.pose.bones if pb.name in physics and (pb.parent is None or pb.parent.name not in physics)]
    result, queue = [], list(roots)
    while queue:
        r = queue.pop(0)
        result.append(r)
        chain = _collect_chain(r, physics)
        names = {pb.name for pb in chain}
        for pb in chain:
            for c in pb.children:
                if c.name in physics and c.name not in names:
                    queue.append(c)
    return result


def _auto_colliders(arm, physics, roots):
    """静态刚体（类型 0）绑定的骨骼作为碰撞骨骼，半径取刚体尺寸。
    只挂着物理链、没有其它子骨骼的锚点骨骼不算碰撞体（它们紧贴链根）。"""
    root_parents = {r.parent.name for r in roots if r.parent is not None}
    best = {}
    for (name, typ, shape, size) in _mmd_rigid_bodies(arm):
        if typ != "0":
            continue
        pb = arm.pose.bones.get(name)
        if pb is None or name in physics:
            continue
        if name in root_parents and all(c.name in physics for c in pb.children):
            continue
        # 半径取包围盒最短边的一半：球为半径，胶囊为截面半径，盒子为最薄方向的半厚
        positive = [v for v in size if v > 0.0]
        radius = 0.5 * min(positive) if positive else 0.0
        if radius <= 0.0:
            continue
        best[name] = max(best.get(name, 0.0), radius)
    items = sorted(best.items(), key=lambda kv: -kv[1])[:63]
    return ", ".join("%s:%.3f" % (n, r) for n, r in items)


# ---------------------------------------------------------------- 分组参数
_GROUP_PARAMS = ("gravity", "stiffness", "air_resistance", "node_radius", "weight", "wind_coeff")


def _match_group(props, root_pb):
    """匹配分组：从起始骨骼开始逐级向上找祖先，取最近一个能被某组规则匹配上的骨骼所在的组
    （同一层级按分组顺序，第一个命中的组生效）。规则为逗号分隔的通配模式。没有命中返回 None。"""
    pats = [[x.strip() for x in g.match.split(",") if x.strip()] for g in props.groups]
    pb = root_pb
    while pb is not None:
        for g, ps in zip(props.groups, pats):
            if any(fnmatch.fnmatchcase(pb.name, pat) for pat in ps):
                return g
        pb = pb.parent
    return None


def _chain_params(props, group):
    src = group if group is not None else props
    return {k: getattr(src, k) for k in _GROUP_PARAMS}


def _stored_roots(arm, props):
    names = [n.strip() for n in props.start_bones.split(",") if n.strip()]
    roots, missing = [], []
    for n in names:
        pb = arm.pose.bones.get(n)
        (roots if pb is not None else missing).append(pb if pb is not None else n)
    if missing:
        raise RuntimeError("起始骨骼不存在：%s；请重新点 Find Chains" % ", ".join(missing[:5]))
    return roots


# ---------------------------------------------------------------- 关键帧批量写入
def _fcurve(action, arm, path, index, group):
    ensure = getattr(action, "fcurve_ensure_for_datablock", None)  # Blender 4.4 起的分层动作
    if ensure is not None:
        try:
            return ensure(arm, path, index=index, group_name=group)
        except TypeError:
            return ensure(arm, path, index=index)
    fc = action.fcurves.find(path, index=index)
    if fc is None:
        fc = action.fcurves.new(path, index=index, action_group=group)
    return fc


def _write_keys(fc, frames, values, f0, f1):
    """把 [f0, f1] 区间内的旧关键帧换成新数据（区间外的保留），一次性写入。"""
    pts = fc.keyframe_points
    keep = []
    n_old = len(pts)
    if n_old:
        co = [0.0] * (2 * n_old)
        pts.foreach_get("co", co)
        keep = [(co[2 * i], co[2 * i + 1]) for i in range(n_old) if co[2 * i] < f0 - 0.5 or co[2 * i] > f1 + 0.5]
        if hasattr(pts, "clear"):
            pts.clear()
        else:
            while len(pts):
                pts.remove(pts[0], fast=True)
    data = sorted(keep + list(zip(frames, values)))
    pts.add(len(data))
    flat = [0.0] * (2 * len(data))
    for i, (x, y) in enumerate(data):
        flat[2 * i] = x
        flat[2 * i + 1] = y
    pts.foreach_set("co", flat)
    fc.update()


def bake(context, props):
    arm = context.object
    if arm is None or arm.type != 'ARMATURE':
        raise RuntimeError("请先选中骨架")
    if context.mode not in ('POSE', 'OBJECT'):
        raise RuntimeError("请在物体模式或姿态模式下烘焙")
    roots = _stored_roots(arm, props)
    if not roots and context.mode == 'POSE':
        roots = list(context.selected_pose_bones or [])
    if not roots:
        raise RuntimeError("没有起始骨骼：请先点 Find Chains，或选中骨骼后点 Use Selected")
    s = arm.matrix_world.to_scale()
    if max(abs(s.x - 1), abs(s.y - 1), abs(s.z - 1)) > 1e-4:
        raise RuntimeError("骨架对象（含父对象）带缩放 %s；请先处理缩放" % tuple(round(v, 4) for v in s))

    # 取链；同一根骨骼不能出现在两条链里
    allowed = _mmd_physics_bones(arm)  # mmd_tools 模型：链只沿物理骨骼向下走
    if allowed is not None and not any(r.name in allowed for r in roots):
        allowed = None
    roots = [r for r in roots if (_match_group(props, r) is None or _match_group(props, r).include)]
    if not roots:
        raise RuntimeError("选中的链所在分组都关闭了“参与烘焙”")
    chains = [_collect_chain(r, allowed) for r in roots]
    seen = {}
    for ch in chains:
        for pb in ch:
            if pb.name in seen:
                raise RuntimeError("骨骼 %s 同时属于两条链（%s 与 %s）；请只选每条链的第一根骨骼"
                                   % (pb.name, seen[pb.name], ch[0].name))
            seen[pb.name] = ch[0].name
    # 链号：上游在前（父链的起始骨骼层级更浅），同一锚点骨骼下的链按方位角相邻（要求上游链号更小）
    animated = _animated_bone_names(arm)
    anchors = {ch[0].name: _anchor(ch[0], animated) for ch in chains}

    def anchor_name(ch):
        a = anchors[ch[0].name]
        return a.name if a is not None else ""

    chains.sort(key=lambda ch: (_depth(ch[0]), anchor_name(ch), _azimuth(ch[0], anchors[ch[0].name]), ch[0].name))
    if len(chains) > 256:
        raise RuntimeError("一次最多 256 条链（S1-21.1）")
    where = {pb.name: (ci, k) for ci, ch in enumerate(chains) for k, pb in enumerate(ch)}

    lib = sy.load(bpy.path.abspath(props.dll_path))
    print("Miyura:", sy.version_string(lib), "chains:", [ch[0].name for ch in chains])

    scene = context.scene
    f0, f1 = scene.frame_start, scene.frame_end
    scene.frame_set(f0)
    W = arm.matrix_world.copy()
    W_inv = W.inverted()

    descs, rest_local, frames_world = [], [], []
    top, ext_bone, ext_rest = [], {}, {}
    for ci, ch in enumerate(chains):
        P = ch[0].parent
        if P is not None and P.name in where:  # 子链：依附上游链的节点矩阵（骨骼 k 对应节点 k 的矩阵）
            pc, pk = where[P.name]
            parent = (pc, pk)
            parent_rest = frames_world[pc][pk]
            top.append(top[pc])
        else:  # 外部父链
            parent = None
            rest_bl = W @ P.bone.matrix_local if P is not None else W.copy()
            parent_rest = _to_miyura(rest_bl)
            top.append(ci)
            ext_bone[ci] = P
            ext_rest[ci] = rest_bl
        Pinv = parent_rest.inverted()
        world_nodes = [W @ ch[0].bone.head_local] + [W @ pb.bone.tail_local for pb in ch]
        q = [(Pinv @ _point_to_miyura(p).to_4d()).to_3d() for p in world_nodes]
        base_rot, targets, frames = _chain_geometry(q)
        frames_world.append([parent_rest @ F for F in frames])
        cp = _chain_params(props, _match_group(props, ch[0]))
        descs.append(dict(
            nodes=[(L, cp["node_radius"], cp["weight"], tgt) for (L, tgt) in targets],
            parent=parent, target=-1,
            collision_mode=2 if props.segment_collision else 0,
            gravity=cp["gravity"], stiffness=cp["stiffness"], air_resistance=cp["air_resistance"],
            wind_coeff=cp["wind_coeff"], chain_friction=0.5, wetness=0.0, move_cancel=0.0,
            root_radius=cp["node_radius"], local_root_offset=(q[0].x, q[0].y, q[0].z), base_root_rotation=base_rot,
        ))
        rest_local.append([(p.x, p.y, p.z) for p in q[1:]])

    # 相邻链互斥：同一锚点骨骼下、同一层级的链（链号已按方位角相邻），每条以前一条为目标链
    if props.neighbor_repulsion:
        groups = {}
        for ci, ch in enumerate(chains):
            key = (anchor_name(ch), _depth(ch[0]))
            groups.setdefault(key, []).append(ci)
        for g in groups.values():
            for j in range(1, len(g)):
                descs[g[j]]["target"] = g[j - 1]

    cols = _parse_colliders(arm, props)
    colliders = []
    for i, (pb, radius) in enumerate(cols):
        tail_local = (_S @ Vector((0.0, pb.bone.length, 0.0, 0.0))).to_3d()  # 骨骼局部 +Y 换到共轭后的局部空间
        colliders.append(dict(type=2, bone_a=i, bone_b=i, radius=radius, a=(0.0, 0.0, 0.0),
                              b=(tail_local.x, tail_local.y, tail_local.z)))

    fps = scene.render.fps / scene.render.fps_base
    time_policy = None
    if props.time_policy == 'FIXED':
        time_policy = dict(ref_frame_rate_hz=fps * props.substeps, max_substeps=max(8, props.substeps))
    sim = sy.MultiChain(lib, descs, colliders, time_policy)

    ground = props.ground_height if props.use_ground else -1000.0  # Blender 世界 Z 即 Miyura Y
    wind_s = _S @ Vector((props.wind[0], props.wind[1], props.wind[2], 0.0))  # 方向向量只做轴映射
    wind = (wind_s.x, wind_s.y, wind_s.z)

    def ext_world(c):
        P = ext_bone[c]
        return W @ P.matrix if P is not None else W.copy()

    def frame_inputs():
        parents = [_sy_mat(_to_miyura(ext_world(c))) for c in sim.external]
        bones = {i: _sy_mat(_to_miyura(W @ pb.matrix)) for i, (pb, _r) in enumerate(cols)}
        return parents, bones

    offsets = None
    bones_flat = [(ci, k, pb) for ci, ch in enumerate(chains) for k, pb in enumerate(ch)]
    rec_q = {pb.name: [] for (_ci, _k, pb) in bones_flat}  # 每根骨骼逐帧的局部四元数
    rec_t = {pb.name: [] for (_ci, _k, pb) in bones_flat}  # 每根骨骼逐帧的局部位置
    frames = list(range(f0, f1 + 1))
    sample = sorted({frames[min(len(frames) - 1, 10)], frames[len(frames) // 2], frames[-1]})
    expect = {}  # 抽样帧 → {骨骼名: 期望的世界空间骨骼头位置}
    # 烘焙期间网格等对象不参与视图求值（每帧只算骨架），结束后恢复
    hidden = []
    for o in scene.objects:
        if o.type in {'MESH', 'CURVE', 'SURFACE', 'META', 'FONT'} and not o.hide_viewport:
            o.hide_viewport = True
            hidden.append(o)
    wm = context.window_manager
    wm.progress_begin(0, len(frames))
    t_start = time.perf_counter()
    try:
        for fi, f in enumerate(frames):
            scene.frame_set(f)
            parents, bones = frame_inputs()
            first = (fi == 0)
            if first:
                # 静止姿态下的节点矩阵：零步长 + 带列表重置，用于求骨骼轴偏移
                ref = sy.MultiChain(lib, descs, colliders)
                _, rmu = ref.step(parents, 0.0, rest_local, ground, bones, wind)
                rest_mats = [_py_mat(rmu[i]) for i in range(ref.total)]
                ref.close()
                offsets = []
                for ci, ch in enumerate(chains):
                    t = top[ci]
                    rel = _rigid(ext_world(t)) @ _rigid(ext_rest[t]).inverted()
                    offs = []
                    for k, pb in enumerate(ch):
                        bone_ref = _to_miyura(rel @ (W @ pb.bone.matrix_local))
                        offs.append(rest_mats[sim.flat[ci] + k].inverted() @ bone_ref)
                    offsets.append(offs)
            if first and props.warmup_rounds > 0:
                _, mu = sim.warmup(parents, props.warmup_rounds, ground, bones)  # 立即预热
            elif time_policy is not None:
                _, mu, _n = sim.advance(parents, 1.0 / fps, rest_local if first else None, ground, bones, wind)
            else:
                _, mu = sim.step(parents, 0.0 if first else 1.0, rest_local if first else None, ground, bones, wind)

            # 由目标姿态矩阵求局部变换，先记下来，最后批量写关键帧
            posed = {}
            for (ci, k, pb) in bones_flat:
                A = W_inv @ _from_miyura(_py_mat(mu[sim.flat[ci] + k]) @ offsets[ci][k])  # 骨架空间姿态矩阵
                bone = pb.bone
                if pb.parent is None:
                    basis = bone.convert_local_to_pose(A, bone.matrix_local, invert=True)
                else:
                    parent_pose = posed.get(pb.parent.name, pb.parent.matrix)
                    basis = bone.convert_local_to_pose(A, bone.matrix_local, parent_matrix=parent_pose,
                                                       parent_matrix_local=pb.parent.bone.matrix_local, invert=True)
                posed[pb.name] = A
                if f in sample:
                    expect.setdefault(f, {})[pb.name] = (W @ A).to_translation()
                q = basis.to_quaternion()
                qs = rec_q[pb.name]
                if qs and (qs[-1][0] * q.w + qs[-1][1] * q.x + qs[-1][2] * q.y + qs[-1][3] * q.z) < 0.0:
                    q = -q  # 四元数符号连续，避免插值翻转
                qs.append((q.w, q.x, q.y, q.z))
                tr = basis.to_translation()
                rec_t[pb.name].append((tr.x, tr.y, tr.z))
            wm.progress_update(fi)
            if fi % 100 == 0 or fi == len(frames) - 1:
                el = time.perf_counter() - t_start
                eta = el / (fi + 1) * (len(frames) - fi - 1)
                print("Miyura: frame %d/%d  %.1fs elapsed, ~%.0fs left" % (fi + 1, len(frames), el, eta), flush=True)
    finally:
        sim.close()
        for o in hidden:
            o.hide_viewport = False
        wm.progress_end()

    # 被烘骨骼的最终姿态只由烘出的关键帧决定：静音它们身上的约束（付与、mmd_tools 物理辅助约束等）
    muted = []
    if props.mute_baked_constraints:
        for (_ci, _k, pb) in bones_flat:
            for con in pb.constraints:
                if not con.mute:
                    con.mute = True
                    muted.append((pb.name, con.name))
        if muted:
            print("Miyura: muted %d constraints on baked bones:" % len(muted), flush=True)
            for bn, cn in muted:
                print("   %s : %s" % (bn, cn), flush=True)

    # 批量写关键帧
    t_keys = time.perf_counter()
    ad = arm.animation_data or arm.animation_data_create()
    if ad.action is None:
        ad.action = bpy.data.actions.new(arm.name + "_miyura")
    action = ad.action
    fl = [float(f) for f in frames]
    for (_ci, _k, pb) in bones_flat:
        pb.rotation_mode = 'QUATERNION'
        base = 'pose.bones["%s"].' % pb.name.replace('"', '\\"')
        qs, ts = rec_q[pb.name], rec_t[pb.name]
        for i in range(4):
            _write_keys(_fcurve(action, arm, base + "rotation_quaternion", i, pb.name), fl, [q[i] for q in qs], f0, f1)
        for i in range(3):
            _write_keys(_fcurve(action, arm, base + "location", i, pb.name), fl, [t[i] for t in ts], f0, f1)
    print("Miyura: wrote keyframes for %d bones in %.1fs" % (len(bones_flat), time.perf_counter() - t_keys), flush=True)

    # 自检：抽样帧重新求值，比较被烘骨骼头的实际位置与写回时的期望位置
    for f in sample:
        scene.frame_set(f)
        worst, worst_name = 0.0, ""
        for name, pos in expect.get(f, {}).items():
            d = ((W @ arm.pose.bones[name].head) - pos).length
            if d > worst:
                worst, worst_name = d, name
        print("Miyura: verify frame %d: max bone head deviation %.4f m (%s)" % (f, worst, worst_name), flush=True)
    scene.frame_set(f0)
    return len(chains), sum(len(ch) for ch in chains), f1 - f0 + 1, len(muted)


class MiyuraChainGroup(bpy.types.PropertyGroup):
    name: bpy.props.StringProperty(name="Name", default="Group")
    match: bpy.props.StringProperty(
        name="Match", default="",
        description="逗号分隔的通配模式（* ?）；从链的起始骨骼逐级向上，最近一个匹配上的骨骼决定分组，例如 頭、下半身、*髪*")
    include: bpy.props.BoolProperty(name="Bake", default=True, description="关掉则这一组的链不参与烘焙")
    expanded: bpy.props.BoolProperty(name="Expanded", default=True)
    gravity: bpy.props.FloatProperty(name="Gravity", default=0.004, min=0.0, precision=4)
    stiffness: bpy.props.FloatProperty(name="Stiffness", default=0.02, min=0.0, precision=4)
    air_resistance: bpy.props.FloatProperty(name="Air Resistance", default=0.9, min=0.0, max=1.0)
    node_radius: bpy.props.FloatProperty(name="Node Radius", default=0.02, min=0.0, precision=4)
    weight: bpy.props.FloatProperty(name="Weight", default=1.0, min=1e-6)
    wind_coeff: bpy.props.FloatProperty(name="Wind Coeff", default=1.0, min=0.0, precision=3)


class MiyuraBakeProps(bpy.types.PropertyGroup):
    dll_path: bpy.props.StringProperty(name="Core DLL", subtype='FILE_PATH', default=_DEFAULT_DLL)
    gravity: bpy.props.FloatProperty(name="Gravity", default=0.004, min=0.0, precision=4)
    stiffness: bpy.props.FloatProperty(name="Stiffness", default=0.02, min=0.0, precision=4)
    air_resistance: bpy.props.FloatProperty(
        name="Air Resistance", default=0.9, min=0.0, max=1.0,
        description="S3-07：速度阻尼因子为 (1 − wetness)(1 − air_resistance)，数值越大阻尼越小")
    node_radius: bpy.props.FloatProperty(name="Node Radius", default=0.02, min=0.0, precision=4)
    weight: bpy.props.FloatProperty(name="Weight", default=1.0, min=1e-6)
    warmup_rounds: bpy.props.IntProperty(
        name="Warmup Rounds", default=0, min=0, max=10000,
        description="首帧先立即预热若干轮（从初始姿态收敛，屏蔽风）；0 表示直接以静止姿态开始")
    time_policy: bpy.props.EnumProperty(
        name="Time Policy",
        items=[('MANUAL', "Per Frame", "每个场景帧手动步进一次（MANUAL_ONLY）"),
               ('FIXED', "Fixed Substeps", "时间适配层，每帧若干固定子步并输出插值（FIXED_SUBSTEP_INTERP）")],
        default='MANUAL')
    substeps: bpy.props.IntProperty(name="Substeps / Frame", default=2, min=1, max=64)
    wind: bpy.props.FloatVectorProperty(name="Wind (world)", size=3, default=(0.0, 0.0, 0.0), precision=4,
                                        description="Blender 世界空间风向量（每参考帧的加速度量级）")
    wind_coeff: bpy.props.FloatProperty(name="Wind Coeff", default=1.0, min=0.0, precision=3)
    use_ground: bpy.props.BoolProperty(name="Ground", default=False)
    ground_height: bpy.props.FloatProperty(name="Ground Height (Z)", default=0.0,
                                           description="Blender 世界 Z 高度；Miyura 空间中为 Y")
    collider_bones: bpy.props.StringProperty(
        name="Collider Bones", default="",
        description="逗号分隔的骨骼名，可写成 名字:半径；每根骨骼沿自身放一个胶囊碰撞体，留空则不用碰撞")
    collider_radius: bpy.props.FloatProperty(name="Default Radius", default=0.08, min=0.0, precision=3,
                                             description="Collider Bones 里没写半径的骨骼用这个半径")
    segment_collision: bpy.props.BoolProperty(
        name="Segment Collision", default=False,
        description="骨段与碰撞体做线段碰撞（链走分阶段群组管线）")
    groups: bpy.props.CollectionProperty(type=MiyuraChainGroup)
    start_bones: bpy.props.StringProperty(
        name="Start Bones", default="",
        description="要烘焙的各条链的起始骨骼（逗号分隔），由 Find Chains 或 Use Selected 写入")
    mute_baked_constraints: bpy.props.BoolProperty(
        name="Mute Constraints on Baked Bones", default=True,
        description="烘焙时静音被烘骨骼上的约束（付与、mmd_tools 物理辅助约束等），否则播放时约束会改写烘出的姿态")
    neighbor_repulsion: bpy.props.BoolProperty(
        name="Neighbor Repulsion", default=False,
        description="同一父骨骼下的相邻链互相推开（每条以方位角上前一条为目标链，S3-14.1）")


class MIYURA_OT_bake_chains(bpy.types.Operator):
    bl_idname = "miyura.bake_chains"
    bl_label = "Miyura: Bake Chains"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        props = context.scene.miyura_bake
        try:
            n_chains, n_bones, frames, n_muted = bake(context, props)
        except Exception as e:  # noqa: BLE001 — 把错误显示在界面上
            self.report({'ERROR'}, str(e))
            return {'CANCELLED'}
        msg = "Miyura: baked %d chains, %d bones x %d frames" % (n_chains, n_bones, frames)
        if n_muted:
            msg += "; muted %d constraints (see system console)" % n_muted
        self.report({'INFO'}, msg)
        return {'FINISHED'}


def _new_group(props, name, match):
    g = props.groups.add()
    g.name = name
    g.match = match
    for k in _GROUP_PARAMS:  # 初值取默认参数
        setattr(g, k, getattr(props, k))
    return g


class MIYURA_OT_group_add(bpy.types.Operator):
    bl_idname = "miyura.group_add"
    bl_label = "Add Group"
    bl_description = "新增一个参数分组"

    def execute(self, context):
        props = context.scene.miyura_bake
        _new_group(props, "Group %d" % (len(props.groups) + 1), "")
        return {'FINISHED'}


class MIYURA_OT_group_remove(bpy.types.Operator):
    bl_idname = "miyura.group_remove"
    bl_label = "Remove Group"
    bl_description = "删除这个参数分组"
    index: bpy.props.IntProperty()

    def execute(self, context):
        props = context.scene.miyura_bake
        if 0 <= self.index < len(props.groups):
            props.groups.remove(self.index)
        return {'FINISHED'}


class MIYURA_OT_group_clear(bpy.types.Operator):
    bl_idname = "miyura.group_clear"
    bl_label = "Clear Groups"
    bl_description = "删除全部参数分组（之后再点 Find Chains 会重新自动建组）"

    def execute(self, context):
        context.scene.miyura_bake.groups.clear()
        return {'FINISHED'}


class MIYURA_OT_group_move(bpy.types.Operator):
    bl_idname = "miyura.group_move"
    bl_label = "Move Group"
    bl_description = "调整分组顺序（按顺序匹配，第一个命中的组生效）"
    index: bpy.props.IntProperty()
    direction: bpy.props.IntProperty(default=-1)

    def execute(self, context):
        props = context.scene.miyura_bake
        j = self.index + self.direction
        if 0 <= self.index < len(props.groups) and 0 <= j < len(props.groups):
            props.groups.move(self.index, j)
        return {'FINISHED'}


class MIYURA_OT_find_chains(bpy.types.Operator):
    bl_idname = "miyura.find_chains"
    bl_label = "Miyura: Find Chains"
    bl_description = "自动找出要模拟的链并选中它们的第一根骨骼；mmd_tools 模型同时填好碰撞骨骼"
    bl_options = {'REGISTER', 'UNDO'}

    def execute(self, context):
        arm = context.object
        if arm is None or arm.type != 'ARMATURE':
            self.report({'ERROR'}, "请先选中骨架")
            return {'CANCELLED'}
        if context.mode != 'POSE':
            bpy.ops.object.mode_set(mode='POSE')
        physics = _mmd_physics_bones(arm)
        source = "MMD 刚体"
        if not physics:
            physics = _heuristic_physics_bones(arm)
            source = "无关键帧骨骼"
        roots = _find_roots(arm, physics) if physics else []
        if not roots:
            self.report({'WARNING'}, "没有找到可模拟的链")
            return {'CANCELLED'}
        context.scene.miyura_bake.start_bones = ", ".join(r.name for r in roots)
        bpy.ops.pose.select_all(action='DESELECT')
        for pb in roots:
            if hasattr(pb, "select"):
                pb.select = True
            pb.bone.select = True
        arm.data.bones.active = roots[0].bone
        props = context.scene.miyura_bake
        n_cols = 0
        if source == "MMD 刚体" and not props.collider_bones.strip():
            props.collider_bones = _auto_colliders(arm, physics, roots)
            n_cols = len([x for x in props.collider_bones.split(",") if x.strip()])
        n_groups = 0
        if len(props.groups) == 0:
            animated = _animated_bone_names(arm)
            parents = []
            for r in roots:
                a = _anchor(r, animated)
                pn = a.name if a is not None else ""
                if pn and pn not in parents and pn not in physics:
                    parents.append(pn)
            for pn in parents:
                _new_group(props, pn, pn)
            n_groups = len(parents)
        n_bones = sum(len(_collect_chain(r, physics)) for r in roots)
        msg = "Miyura: 按%s找到 %d 条链（%d 根骨骼）" % (source, len(roots), n_bones)
        if n_cols:
            msg += "，碰撞骨骼 %d 根" % n_cols
        if n_groups:
            msg += "，按锚点骨骼建了 %d 个参数分组" % n_groups
        self.report({'INFO'}, msg)
        return {'FINISHED'}


class MIYURA_OT_use_selected(bpy.types.Operator):
    bl_idname = "miyura.use_selected"
    bl_label = "Use Selected"
    bl_description = "把姿态模式下当前选中的骨骼存为各条链的起始骨骼"

    def execute(self, context):
        if context.mode != 'POSE':
            self.report({'ERROR'}, "请在姿态模式下选中起始骨骼")
            return {'CANCELLED'}
        sel = list(context.selected_pose_bones or [])
        if not sel:
            self.report({'ERROR'}, "没有选中骨骼")
            return {'CANCELLED'}
        context.scene.miyura_bake.start_bones = ", ".join(pb.name for pb in sel)
        self.report({'INFO'}, "Miyura: 起始骨骼 %d 根" % len(sel))
        return {'FINISHED'}


class MIYURA_PT_panel(bpy.types.Panel):
    bl_label = "Miyura"
    bl_space_type = 'VIEW_3D'
    bl_region_type = 'UI'
    bl_category = "Miyura"

    def draw(self, context):
        p = context.scene.miyura_bake
        col = self.layout.column()
        col.prop(p, "dll_path")
        col.label(text="Default Chain Parameters")
        col.prop(p, "gravity")
        col.prop(p, "stiffness")
        col.prop(p, "air_resistance")
        col.prop(p, "node_radius")
        col.prop(p, "weight")
        col.separator()
        row = col.row()
        row.label(text="Groups（未命中的链用上面的默认参数）")
        row.operator("miyura.group_add", text="", icon='ADD')
        row.operator("miyura.group_clear", text="", icon='TRASH')
        for i, g in enumerate(p.groups):
            box = col.box()
            head = box.row(align=True)
            head.prop(g, "expanded", text="", icon='TRIA_DOWN' if g.expanded else 'TRIA_RIGHT', emboss=False)
            head.prop(g, "include", text="")
            head.prop(g, "name", text="")
            up = head.operator("miyura.group_move", text="", icon='TRIA_UP')
            up.index, up.direction = i, -1
            dn = head.operator("miyura.group_move", text="", icon='TRIA_DOWN')
            dn.index, dn.direction = i, 1
            rm = head.operator("miyura.group_remove", text="", icon='X')
            rm.index = i
            if g.expanded:
                box.prop(g, "match")
                for k in _GROUP_PARAMS:
                    box.prop(g, k)
        col.separator()
        col.label(text="Collision")
        col.prop(p, "collider_bones")
        col.prop(p, "collider_radius")
        col.prop(p, "segment_collision")
        col.prop(p, "neighbor_repulsion")
        col.prop(p, "mute_baked_constraints")
        row = col.row()
        row.prop(p, "use_ground")
        sub = row.row()
        sub.enabled = p.use_ground
        sub.prop(p, "ground_height", text="")
        col.separator()
        col.label(text="Environment / Time")
        col.prop(p, "wind")
        col.prop(p, "wind_coeff")
        col.prop(p, "warmup_rounds")
        col.prop(p, "time_policy")
        sub = col.row()
        sub.enabled = p.time_policy == 'FIXED'
        sub.prop(p, "substeps")
        col.separator()
        row = col.row(align=True)
        row.operator("miyura.find_chains", icon='VIEWZOOM')
        row.operator("miyura.use_selected", icon='RESTRICT_SELECT_OFF')
        n = len([x for x in p.start_bones.split(",") if x.strip()])
        col.label(text="Chains to bake: %d" % n)
        col.label(text="Frames: %d - %d" % (context.scene.frame_start, context.scene.frame_end))
        col.operator("miyura.bake_chains", icon='PHYSICS')


_CLASSES = (MiyuraChainGroup, MiyuraBakeProps, MIYURA_OT_group_add, MIYURA_OT_group_remove, MIYURA_OT_group_clear,
            MIYURA_OT_group_move, MIYURA_OT_use_selected,
            MIYURA_OT_find_chains, MIYURA_OT_bake_chains, MIYURA_PT_panel)


def register():
    for c in _CLASSES:
        bpy.utils.register_class(c)
    bpy.types.Scene.miyura_bake = bpy.props.PointerProperty(type=MiyuraBakeProps)


def unregister():
    if hasattr(bpy.types.Scene, "miyura_bake"):
        del bpy.types.Scene.miyura_bake
    for c in reversed(_CLASSES):
        try:
            bpy.utils.unregister_class(c)
        except RuntimeError:
            pass


if __name__ == "__main__":
    # 重复运行脚本时先注销旧版本（包括旧的单链操作符）；先删场景属性再注销属性组类
    if hasattr(bpy.types.Scene, "miyura_bake"):
        del bpy.types.Scene.miyura_bake
    for name in ("MIYURA_OT_bake_chain", "MIYURA_OT_find_chains", "MIYURA_OT_bake_chains", "MIYURA_PT_panel",
                 "MIYURA_OT_group_add", "MIYURA_OT_group_remove", "MIYURA_OT_group_clear", "MIYURA_OT_group_move",
                 "MIYURA_OT_use_selected",
                 "MiyuraBakeProps",
                 "MiyuraChainGroup"):
        cls = getattr(bpy.types, name, None)
        if cls is not None:
            try:
                bpy.utils.unregister_class(cls)
            except RuntimeError:
                pass
    register()
