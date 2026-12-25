# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Properties, RIG group list, Schema v2 / Core preset editor, viewport highlight, operators and the sidebar panel."""
import json
import bpy
from bpy import props as P
from . import assets, bake, bridge as b, decl, diag, legacy, preview as pv, sampling as sp, tiers

Z = json.loads(b.read_bytes(b._HERE + "/presets/ui_zh.json"))
_KIND = {"b": P.BoolProperty, "i": P.IntProperty, "f": P.FloatProperty, "s": P.StringProperty, "e": P.EnumProperty}
_BUSY, _HL = False, {}
_ORANGE, _YELLOW, _ZONES = (1.0, 0.45, 0.05, 1.0), (1.0, 0.95, 0.15, 1.0), ("头", "躯干腿", "上臂", "前臂手")

def _preset_doc(p):
    raw = (getattr(p, "presets_json", "") or "").strip()
    return json.loads(raw) if raw else json.loads(b.read_bytes(b.presets_dir() + "/default_presets.json"))

def _preset_entry(doc, name):
    return next((pr for pr in doc.get("presets", ()) if pr.get("name") == name), None)

_ENUM_KEEP = []  # Blender needs the strings of dynamic enum items kept alive

def _preset_items(self, ctx):
    """Built-in presets first (stable indices), then per-group clones '<preset>@<root>' found in the working document."""
    out = [tuple(i) for i in Z["props"]["edit_preset"][4]["items"]]
    known = {i[0] for i in out}
    try:
        doc = _preset_doc(self) if self is not None else {}
    except Exception:
        doc = {}
    out += [(pr["name"], pr.get("label") or pr["name"], Z["status"]["overridden"]) for pr in doc.get("presets", ())
            if "@" in str(pr.get("name", "")) and pr["name"] not in known]
    _ENUM_KEEP[:] = out
    return _ENUM_KEEP

def _zone_text(mask):
    return "免碰撞" if mask == 0 else ("全四区" if (mask & 15) == 15 else "+".join(_ZONES[k] for k in range(4) if (mask >> k) & 1) or "无")

def _redraw(ctx=None):
    for w in getattr(getattr(ctx or bpy.context, "window_manager", None), "windows", ()) or ():
        for a in getattr(getattr(w, "screen", None), "areas", ()) or ():
            if a.type == "VIEW_3D":
                a.tag_redraw()

def _csv_toggle(text, items, present):
    cur = sp.bone_names(text)
    if present:
        cur.extend(nm for nm in items if nm not in cur)
    else:
        drop = set(items)
        cur = [nm for nm in cur if nm not in drop]
    return ",".join(cur)

def _refresh_live(ctx, p):
    arm, sc = find_armature(ctx) or bpy.data.objects.get(getattr(p, "summary_arm", "")), getattr(ctx, "scene", None)
    if arm is None or sc is None:
        return
    cb = _Ctx(ctx, arm)
    for active, fn in ((pv.is_active(), lambda: (pv.start_preview(cb, p), sc.frame_set(sc.frame_current))),
                       (diag.overlay_active(), lambda: diag.enable_overlay(cb, p))):
        if active:
            try:
                fn()
            except Exception:
                pass

def _curve_ends(v):
    k = v.get("keys") if isinstance(v, dict) else None
    return (float(k[0][1]), float(k[-1][1])) if k else ((float(v), float(v)) if isinstance(v, (int, float)) else (1.0, 1.0))

def _curve_at(v, t):
    k = v.get("keys") if isinstance(v, dict) else None
    if not k:
        return float(v) if isinstance(v, (int, float)) else 1.0
    if t <= k[0][0]:
        return float(k[0][1])
    for (t0, v0), (t1, v1) in zip(k, k[1:]):
        if t <= t1:
            return float(v0 + (v1 - v0) * (t - t0) / max(t1 - t0, 1e-9))
    return float(k[-1][1])

_COMP = ("warp", "weft", "shear", "bend")
_TIER_CACHE = {}

def tier_compliance(p, tier):
    """Warp / weft / shear / bend compliance of a fabric tier, as the rig itself reports it (no host-side table)."""
    if tier not in _TIER_CACHE:
        lib = b.load_lib(getattr(p, "dll_path", ""))
        doc = json.dumps({"schema_version": 2, "presets": [{"name": "t", "solver_kind": "cloth_sheet.open_sheet", "fabric_tier": tier}]}).encode()
        ctx = b.P()
        lib.create(b.by(ctx))
        try:
            lib.load_presets(ctx, doc, len(doc))
            pi = lib.struct("get_preset_info", b.PresetInfo, ctx, 0)
            _TIER_CACHE[tier] = tuple(float(getattr(pi, c + "_compliance")) for c in _COMP)
        finally:
            lib.destroy(ctx)
    return _TIER_CACHE[tier]

def _fabric_changed(self, ctx):
    """Compliances the preset does not set follow the newly chosen tier."""
    global _BUSY
    if _BUSY:
        return
    pr = _preset_entry(_preset_doc(self), self.edit_preset)
    if pr is not None and str(pr.get("solver_kind", "")).startswith("cloth_sheet."):
        sh, tv = pr.get("sheet", {}), tier_compliance(self, self.fabric)
        _BUSY = True
        try:
            for c, v in zip(_COMP, tv):
                if c + "_compliance" not in sh:
                    setattr(self, "ed_" + c, v)
        finally:
            _BUSY = False
    _ed_live(self, ctx)

def _ed_live(self, ctx):
    """Any preset slider: write it into the working preset document and push it to the running preview at once."""
    if not _BUSY and _preset_entry(_preset_doc(self), self.edit_preset) is not None:
        _write_preset(self)
        _sync_simple(self)
        _refresh_live(ctx, self)

def _sync_simple(p):
    """Simple-mode sliders follow the preset fields; sliders the fields cannot be reproduced by are marked customised."""
    global _BUSY
    vals, custom = tiers.from_fields(p.ed_stiff, p.ed_zeta, p.ed_grav, p.ed_lin, p.ed_cone, p.ed_soft)
    was, _BUSY = _BUSY, True
    try:
        for k, v in vals.items():
            setattr(p, k, v)
        p.simple_custom = ",".join(sorted(custom))
    finally:
        _BUSY = was

def _simple_changed(name):
    def upd(self, ctx):
        global _BUSY
        if _BUSY:
            return
        _BUSY = True
        try:
            if name == "s_soft":
                self.ed_stiff = round(tiers.omega_of(self.s_soft), 4)
            elif name == "s_settle":
                self.ed_zeta = round(tiers.zeta_of(self.s_settle), 4)
            elif name == "s_float":
                self.ed_grav, self.ed_lin = (round(v, 4) for v in tiers.float_fields(self.s_float))
            else:
                self.ed_cone, self.ed_soft = tiers.SWING[self.s_swing], tiers.SWING_SOFT
            self.ed_damp = round(2.0 * self.ed_zeta * self.ed_stiff, 4)  # lambda = 2 zeta omega
        finally:
            _BUSY = False
        _ed_live(self, ctx)
    return upd

def _zeta_changed(self, ctx):
    global _BUSY
    if not _BUSY:
        _BUSY, self.ed_damp, _BUSY = True, round(2.0 * self.ed_zeta * self.ed_stiff, 4), False  # lambda = 2 zeta omega
        _ed_live(self, ctx)

def _load_preset_fields(p, ctx=None):
    global _BUSY
    pr = None if _BUSY else _preset_entry(_preset_doc(p), getattr(p, "edit_preset", "skirt"))
    if pr is None:
        return
    _BUSY = True
    try:
        kind, tier = str(pr.get("solver_kind", "")), pr.get("fabric_tier", "")
        if tier in sp.FABRICS:
            p.fabric = tier
        blk = pr.get("sheet" if kind.startswith("cloth_sheet.") else "chain", {})
        p.ed_lin, p.ed_ang = float(blk.get("root_linear_inertia_scale", 1.0)), float(blk.get("root_angular_inertia_scale", 1.0))
        if kind.startswith("cloth_sheet."):
            sh = pr.get("sheet", {})
            p.ed_iters, p.ed_thick = int(sh.get("xpbd_iterations", 4)), float(sh.get("thickness_m", 0.004))
            p.ed_fric, p.ed_wind = float(sh.get("surface_friction", 0.2)), float(sh.get("wind_response", 0.5))
            p.ed_margin = float(sh.get("collision_margin_m", 0.002))
            p.ed_auto_warp = bool(sh.get("auto_warp_subdiv", True))
            p.ed_anti_curl = bool(sh.get("edge_anti_curl", kind == "cloth_sheet.open_sheet"))
            for c, v in zip(_COMP, tier_compliance(p, p.fabric)):
                setattr(p, "ed_" + c, float(sh.get(c + "_compliance", v)))
        else:
            ch, nd = pr.get("chain", {}), pr.get("nodes", {})
            p.ed_stiff, p.ed_damp = float(ch.get("stiffness_rate", 13.42)), float(ch.get("damping_rate", 6.32))
            p.ed_grav, p.ed_wind = float(ch.get("gravity_scale", 1.0)), float(ch.get("wind_response", 0.4))
            p.ed_drag, p.ed_wet = float(ch.get("aero_drag", 0.0)), float(ch.get("wetness", 0.0))
            p.ed_margin = float(ch.get("collision_margin_m", 0.003))
            m, r = nd.get("mass_kg", 0.02), nd.get("radius_m", 0.015)
            p.ed_mass = float(m if isinstance(m, (int, float)) else 0.02)
            p.ed_rad = float(r["keys"][0][1] if isinstance(r, dict) and r.get("keys") else (r if isinstance(r, (int, float)) else 0.015))
            sm = nd.get("stiffness_mul", 1.0)
            p.ed_smul_root, p.ed_smul_tip = _curve_ends(sm)
            n = min(max(len(sm["keys"]) if isinstance(sm, dict) and sm.get("keys") else 2, 2), 5)
            p.ed_curve_n = n
            p.ed_smul_mid = [_curve_at(sm, (i + 1) / (n - 1)) if i < n - 2 else 1.0 for i in range(3)]
            p.ed_zeta = p.ed_damp / (2.0 * max(p.ed_stiff, 1e-6))
            c = nd.get("cone_limit_rad", 0.0)
            p.ed_cone, p.ed_soft = float(c if isinstance(c, (int, float)) else max(c)), float(ch.get("angle_limit_softness", 0.0))
            p.ed_cone_asym = isinstance(c, list)
            p.ed_cone4 = [float(x) for x in c] if isinstance(c, list) else [p.ed_cone or tiers.SWING["mid"]] * 4
    finally:
        _BUSY = False
    if not str(pr.get("solver_kind", "")).startswith("cloth_sheet."):
        _sync_simple(p)

def _group_csv(item, ctx, attr, disable_flag):
    if _BUSY or not getattr(ctx, "scene", None):
        return
    p, roots = ctx.scene.miyura, sp.bone_names(item.roots)
    if roots:
        setattr(p, attr, _csv_toggle(getattr(p, attr), roots, disable_flag))
        _refresh_live(ctx, p)

def _group_selected(self, ctx):
    if _BUSY:
        return
    if 0 <= self.group_index < len(self.groups):
        g = self.groups[self.group_index]
        if g.preset in {i[0] for i in _preset_items(self, ctx)} and self.edit_preset != g.preset:
            self.edit_preset = g.preset
    _redraw(ctx)

def _draw_highlight():
    p = getattr(getattr(bpy.context, "scene", None), "miyura", None)
    if p is None or not p.highlight_group or not (0 <= p.group_index < len(p.groups)):
        return
    arm = bpy.data.objects.get(p.summary_arm) or find_armature(bpy.context)
    if arm is None or arm.type != "ARMATURE":
        return
    g = p.groups[p.group_index]
    try:
        bones = json.loads(g.bones) if g.bones else []
    except Exception:
        return
    roots, aw, pbs = set(sp.bone_names(g.roots)), sp.world_matrix(arm), arm.pose.bones
    rot, tr, lines, pts = aw[:3, :3], aw[:3, 3], [], []
    for nm in bones:
        pb = pbs.get(nm)
        if pb is not None:
            h, t = tuple(float(x) for x in (rot @ pb.head + tr)), tuple(float(x) for x in (rot @ pb.tail + tr))
            lines.extend((h, t))
            if nm in roots:
                pts.append(h)
    if not lines:
        return
    import gpu
    from gpu_extras.batch import batch_for_shader
    sh = gpu.shader.from_builtin("UNIFORM_COLOR")
    gpu.state.line_width_set(3.0)
    sh.bind()
    sh.uniform_float("color", _ORANGE)
    batch_for_shader(sh, "LINES", {"pos": lines}).draw(sh)
    if pts:
        gpu.state.point_size_set(8.0)
        sh.uniform_float("color", _YELLOW)
        batch_for_shader(sh, "POINTS", {"pos": pts}).draw(sh)
    gpu.state.line_width_set(1.0)

def _disable_highlight():
    sv3 = getattr(bpy.types, "SpaceView3D", None)
    if _HL.get("handle") is not None and sv3 is not None:
        sv3.draw_handler_remove(_HL["handle"], "WINDOW")
    _HL.clear()

def _hl_changed(self, ctx):
    if self.highlight_group:
        sv3 = getattr(bpy.types, "SpaceView3D", None)
        if "handle" not in _HL and sv3 is not None and hasattr(sv3, "draw_handler_add"):
            _HL["handle"] = sv3.draw_handler_add(_draw_highlight, (), "WINDOW", "POST_VIEW")
    else:
        _disable_highlight()
    _redraw(ctx)

def _debug_changed(self, context):
    if self.show_debug:
        arm = find_armature(context)
        if arm is None:
            self.show_debug = False
            return
        try:
            print(Z["msg"]["debug_on"].format(n=diag.enable_overlay(_Ctx(context, arm), self)))
        except Exception as e:  # noqa: BLE001
            print(Z["msg"]["debug_fail"].format(e=e))
            self.__dict__["show_debug"] = False
    else:
        diag.disable_overlay()

def _ext_mode_changed(key):
    def upd(self, ctx):
        modes = decl.jload(self, "ext_modes", {})
        mode = getattr(self, "ext_" + key)
        if mode == "auto":
            modes.pop(key, None)
        else:
            modes[key] = mode
        decl.jstore(self, "ext_modes", modes)
        _refresh_live(ctx, self)
    return upd

_EXT_FIELDS = {"x2_iters": "x2.iteration_count", "x9_iters": "x9.iteration_count", "x9_repulsion": "x9.repulsion_stiffness"}

def _ext_field_changed(name):
    def upd(self, ctx):
        fields, v = decl.jload(self, "ext_fields", {}), getattr(self, name)
        if v:
            fields[_EXT_FIELDS[name]] = v
        else:
            fields.pop(_EXT_FIELDS[name], None)
        decl.jstore(self, "ext_fields", fields)
        _refresh_live(ctx, self)
    return upd

def _live_changed(self, ctx):
    _refresh_live(ctx, self)

def _make_prop(name, spec):
    kind, default, label = spec[0], spec[1], spec[2]
    extra = dict(spec[4]) if len(spec) > 4 else {}
    kw = {"name": label, "description": spec[3] if len(spec) > 3 else ""}
    for k in ("min", "max", "precision", "step"):
        if kind == "v" and k in extra:
            kw[k] = extra[k]
    if kind == "v":
        upd = _ed_live if name.startswith("ed_") else (_live_changed if name == "world_up" else None)
        return P.FloatVectorProperty(size=len(default), default=tuple(default), **({"update": upd} if upd else {}), **kw)
    if kind == "e":
        kw["items"] = [tuple(i) for i in extra.pop("items")]
        if name == "edit_preset":
            kw["items"], default = _preset_items, 0
    for k in ("min", "max", "subtype", "precision", "step"):
        if k in extra:
            kw[k] = extra[k]
    upd = {"show_debug": _debug_changed, "highlight_group": _hl_changed, "ed_zeta": _zeta_changed,
           "edit_preset": lambda s, c: _load_preset_fields(s, c), "fabric": _fabric_changed}.get(name)
    if upd is None and name.startswith("ext_x"):
        upd = _ext_mode_changed(name[4:])
    if upd is None and name in _EXT_FIELDS:
        upd = _ext_field_changed(name)
    if upd is None and name in ("world_up", "collider_source", "use_pmx", "vrm_colliders", "native_objects", "nominal_dt"):
        upd = _live_changed
    if upd is None and name.startswith("ed_"):
        upd = _ed_live
    if upd is None and name in ("s_soft", "s_settle", "s_float", "s_swing"):
        upd = _simple_changed(name)
    if upd:
        kw["update"] = upd
    return _KIND[kind](default=default, **kw)

def _collider_edited(item, ctx):
    """A collider row changed: store it in the scene's override list (bone names, so it survives re-analysis) and rebuild live."""
    if _BUSY or not getattr(ctx, "scene", None):
        return
    p = ctx.scene.miyura
    rows = [o for o in sp.collider_overrides(p) if (o["a"], o["b"], int(o["zone"])) != (item.bone_a, item.bone_b, item.zone)]
    if not item.enabled or item.use_r or item.use_m:
        rows.append({"a": item.bone_a, "b": item.bone_b, "zone": item.zone, "off": not item.enabled,
                     "r": round(float(item.r), 6) if item.use_r else None, "m": round(float(item.m), 6) if item.use_m else None})
    p.collider_overrides = json.dumps(rows, ensure_ascii=False) if rows else ""
    _refresh_live(ctx, p)

class MiyuraColliderItem(bpy.types.PropertyGroup):
    name: P.StringProperty(default="")
    bone_a: P.StringProperty(default="")
    bone_b: P.StringProperty(default="")
    zone: P.IntProperty(default=1)
    fit: P.FloatProperty(default=0.0)
    margin: P.FloatProperty(default=0.0)
    enabled: P.BoolProperty(name="启用", default=True, update=_collider_edited)
    use_r: P.BoolProperty(name="自定半径", default=False, update=_collider_edited)
    r: P.FloatProperty(name="半径", default=0.05, min=0.001, max=2.0, precision=4, update=_collider_edited)
    use_m: P.BoolProperty(name="自定余量", default=False, update=_collider_edited)
    m: P.FloatProperty(name="余量", default=0.0, min=0.0, max=0.5, precision=4, update=_collider_edited)

def _group_decl(item, ctx):
    """A group's filter / reference bone changed: store it per chain root and rebuild live."""
    if _BUSY or not getattr(ctx, "scene", None):
        return
    p, roots = ctx.scene.miyura, sp.bone_names(item.roots)
    filters, refs = decl.jload(p, "chain_filters", {}), decl.jload(p, "ref_bones", {})
    nodes = sorted({int(t) for t in sp.names_of(item.excl_nodes) if t.isdigit() and int(t) < 64})
    mask = sum(bit for bit, on in zip(decl.ZONES, (item.z_head, item.z_torso, item.z_uarm, item.z_fhand)) if on)
    for r in roots:
        f = {}
        if item.use_zones:
            f["z"] = mask
        if nodes:
            f["n"] = nodes
        if f:
            filters[r] = f
        else:
            filters.pop(r, None)
        if item.ref_bone.strip():
            refs[r] = item.ref_bone
        else:
            refs.pop(r, None)
    decl.jstore(p, "chain_filters", filters)
    decl.jstore(p, "ref_bones", refs)
    _refresh_live(ctx, p)

class MiyuraGroupItem(bpy.types.PropertyGroup):
    name: P.StringProperty(default="")
    title: P.StringProperty(default="")
    preset: P.StringProperty(default="")
    info: P.StringProperty(default="")
    is_sheet: P.BoolProperty(default=False)
    enabled: P.BoolProperty(name="启用", default=True, update=lambda s, c: _group_csv(s, c, "skip_roots", not s.enabled))
    collision: P.BoolProperty(name="参与碰撞", default=True, update=lambda s, c: _group_csv(s, c, "no_collision", not s.collision))
    roots: P.StringProperty(default="")
    bones: P.StringProperty(default="")
    node_count: P.IntProperty(default=0)
    chain_count: P.IntProperty(default=0)
    status: P.StringProperty(default="")
    ref_bone: P.StringProperty(name="参考骨", default="", description="X5 跳变保护跟随的骨（需要预设的 x5.blend_weight 大于 0）", update=_group_decl)
    use_zones: P.BoolProperty(name="自定碰撞分区", default=False, update=_group_decl)
    z_head: P.BoolProperty(name="头", default=True, update=_group_decl)
    z_torso: P.BoolProperty(name="躯干腿", default=True, update=_group_decl)
    z_uarm: P.BoolProperty(name="上臂", default=True, update=_group_decl)
    z_fhand: P.BoolProperty(name="前臂手", default=True, update=_group_decl)
    excl_nodes: P.StringProperty(name="排除节点", default="", description="不参与静态碰撞的节点序号，逗号分隔（0 = 根）；布片不支持", update=_group_decl)

_PROP_ANNS = {k: _make_prop(k, v) for k, v in Z["props"].items()}
_PROP_ANNS.update({
    "groups": P.CollectionProperty(type=MiyuraGroupItem),
    "group_index": P.IntProperty(name="当前分组", default=0, update=_group_selected),
    "summary_arm": P.StringProperty(default=""), "summary_text": P.StringProperty(default=""),
    "summary_zones": P.StringProperty(default=""), "summary_diag": P.StringProperty(default=""),
    "summary_warn": P.StringProperty(default=""), "summary_ident": P.StringProperty(default=""),
    "preset_overrides": P.StringProperty(default=""),
    "simple_custom": P.StringProperty(default=""),
    "colliders": P.CollectionProperty(type=MiyuraColliderItem),
    "collider_index": P.IntProperty(name="当前碰撞体", default=0),
    "collider_overrides": P.StringProperty(default=""),
    # declarations, JSON by bone / chain-root name (decl.py)
    "ext_modes": P.StringProperty(default=""), "ext_fields": P.StringProperty(default=""), "x2_links": P.StringProperty(default=""),
    "ref_bones": P.StringProperty(default=""), "chain_filters": P.StringProperty(default=""),
    "ext_keys": P.StringProperty(default=""), "summary_detect": P.StringProperty(default=""), "details_text": P.StringProperty(default=""),
    "legacy_found": P.StringProperty(default=""),  # 0.1.1 data seen on load; cleared by the migration
})
MiyuraProps = type("MiyuraProps", (bpy.types.PropertyGroup,), {"__annotations__": _PROP_ANNS})

class MIYURA_UL_groups(bpy.types.UIList):
    def draw_item(self, ctx, layout, data, item, icon, active_data, active_propname, index=0):
        sp_row = layout.split(factor=0.76, align=True)
        left = sp_row.row(align=True)
        left.prop(item, "enabled", text="")
        left.label(text=item.title, icon="MOD_CLOTH" if item.is_sheet else "BONE_DATA")
        if "@" in item.preset:
            left.label(text=Z["status"]["overridden"], icon="MODIFIER")
        right = sp_row.row(align=True)
        right.alignment = "RIGHT"
        right.label(text=f"{item.node_count}点")

class MIYURA_UL_colliders(bpy.types.UIList):
    def draw_item(self, ctx, layout, data, item, icon, active_data, active_propname, index=0):
        row = layout.row(align=True)
        row.prop(item, "enabled", text="")
        row.label(text=item.name, icon="MESH_CAPSULE")
        tag = Z["status"]["overridden"] if (item.use_r or item.use_m) else ""
        row.label(text=(f"{tag} " if tag else "") + f"{(item.r if item.use_r else item.fit) + (item.m if item.use_m else item.margin):.3f}")

class _Ctx:
    def __init__(self, ctx, arm):
        self.object, self.scene = arm, ctx.scene

def find_armature(ctx):
    o = getattr(ctx, "object", None)
    if o is None or o.type == "ARMATURE":
        return o
    for m in getattr(o, "modifiers", ()) or ():
        if m.type == "ARMATURE" and getattr(m, "object", None) is not None:
            return m.object
    par = getattr(o, "parent", None)
    return par if par is not None and par.type == "ARMATURE" else None

def explain(e):
    if isinstance(e, b.AbiMismatch):
        return Z["err"]["abi"].format(e=e)
    return Z["err"].get(str(getattr(e, "code", ""))) or sp.read_error(e) if isinstance(e, b.RigError) else str(e)

def _populate_colliders(lib, model, p):
    """Active colliders from the rig diagnostics plus the disabled ones kept in the scene's override list."""
    global _BUSY
    names, ov = model.sk.names, {(o["a"], o["b"], int(o["zone"])): o for o in sp.collider_overrides(p)}
    rows = []
    for c in lib.rows("get_diag_colliders", b.DiagCollider, model.ctx):
        if not sp.overridable(c.zone_layer_mask):
            continue  # native colliders (PMX, VRM, objects) are not in the override table
        rows.append((names[c.bone_a], names[c.bone_b] if c.bone_b >= 0 else "", int(c.zone_layer_mask), float(c.fit_radius),
                     float(c.inflation_margin)))
    seen = {(a, bb, z) for a, bb, z, _, _ in rows}
    rows += [(k[0], k[1], k[2], float(o.get("r") or 0.05), float(o.get("m") or 0.0)) for k, o in ov.items()
             if k not in seen and sp.overridable(k[2])]
    _BUSY = True
    try:
        p.colliders.clear()
        for a, bb, z, fit, mg in rows:
            it, o = p.colliders.add(), ov.get((a, bb, z), {})
            zone = next((_ZONES[k] for k in range(4) if (z >> k) & 1), "?")
            it.name = f"{zone} · {a}" + ("" if bb in ("", a) else f" → {bb}")
            it.bone_a, it.bone_b, it.zone, it.fit, it.margin = a, bb, z, fit, mg
            it.enabled, it.use_r, it.use_m = not o.get("off", False), o.get("r") is not None, o.get("m") is not None
            it.r, it.m = float(o["r"]) if o.get("r") is not None else max(fit, 0.001), float(o["m"]) if o.get("m") is not None else mg
        p.collider_index = min(p.collider_index, max(0, len(p.colliders) - 1))
    finally:
        _BUSY = False

def _populate_groups(lib, model, arm, p):
    global _BUSY
    sk, ctx = model.sk, model.ctx
    labels = {pr["name"]: pr.get("label") or pr["name"] for pr in _preset_doc(p).get("presets", ())}
    skipped_set, nocoll_set, buckets = set(sp.bone_names(p.skip_roots, sk.index)), set(sp.bone_names(p.no_collision, sk.index)), {}
    status = dict(diag.chain_status(lib, model))
    filters, refs = decl.jload(p, "chain_filters", {}), decl.jload(p, "ref_bones", {})
    for i, ci in enumerate(model.chains):
        if ci.skip_reason not in (0, 5, 6):
            continue
        pname = lib.text("get_preset_name", ctx, ci.preset_index) if ci.preset_index >= 0 else "custom"
        is_sheet = ci.sheet_index >= 0
        key = (0, ci.sheet_index, pname) if is_sheet else (1, 0, pname)
        ent = buckets.setdefault(key, {"preset": pname, "is_sheet": is_sheet, "roots": [], "bones": [],
                                       "nodes": 0, "chains": 0, "solver": int(ci.solver_kind), "mask": 0})
        ent["roots"].append(sk.names[ci.root_bone])
        ent["bones"].extend(sk.names[bi] for bi in lib.u32s("get_chain_bones", ctx, i))
        ent["nodes"], ent["chains"], ent["mask"] = ent["nodes"] + int(ci.node_count), ent["chains"] + 1, ent["mask"] | int(ci.collision_layer_mask)
    _BUSY = True
    try:
        p.groups.clear()
        for key in sorted(buckets):
            ent, g = buckets[key], p.groups.add()
            plab, unit = labels.get(ent["preset"], ent["preset"]), ("列" if ent["is_sheet"] else "条")
            g.name = f"{'sheet' if ent['is_sheet'] else 'chain'}:{ent['preset']}:{key[1]}"
            g.title, g.preset, g.is_sheet = f"{plab} ({ent['chains']}{unit})", ent["preset"], ent["is_sheet"]
            g.info = f"{Z['solver'].get(str(ent['solver']), str(ent['solver']))} · {_zone_text(ent['mask'])}"
            g.roots, g.bones = ",".join(ent["roots"]), json.dumps(list(dict.fromkeys(ent["bones"])), ensure_ascii=False)
            g.node_count, g.chain_count = ent["nodes"], ent["chains"]
            first = ent["roots"][0]
            f = filters.get(first) or {}
            g.use_zones = f.get("z") is not None
            z = int(f.get("z") or 15)
            g.z_head, g.z_torso, g.z_uarm, g.z_fhand = (bool(z & bit) for bit in decl.ZONES)
            g.excl_nodes, g.ref_bone = ",".join(str(n) for n in f.get("n", [])), refs.get(first, "")
            g.status = _group_status([status.get(r) for r in ent["roots"]], lib, ctx, sk)
            g.enabled, g.collision = not all(r in skipped_set for r in ent["roots"]), not all(r in nocoll_set for r in ent["roots"])
        p.group_index, p.summary_arm = min(p.group_index, max(0, len(p.groups) - 1)), arm.name
    finally:
        _BUSY = False
    _group_selected(p, bpy.context)
    _load_preset_fields(p)

def _on_chains(p):
    """The edited cloth preset has groups, and every one of them fell back to chains (a skirt of separate flaps, for one)."""
    of = [g.is_sheet for g in p.groups if g.preset == p.edit_preset]
    return bool(of) and not any(of)

def _group_status(infos, lib, ctx, sk):
    """Effective preset, retreat reasons, X5 reference bones and zones of a group's chains ."""
    infos = [x for x in infos if x is not None]
    if not infos:
        return ""
    eff = sorted({lib.text("get_preset_name", ctx, x.effective_preset) for x in infos if x.effective_preset >= 0})
    ret = sorted({diag.RETREAT[x.retreat_reason] for x in infos if 0 < x.retreat_reason < len(diag.RETREAT)})
    refs = sorted({sk.names[x.x5_reference_bone] for x in infos if 0 <= x.x5_reference_bone < len(sk.names)})
    zones = 0
    for x in infos:
        zones |= x.effective_layer_mask
    out = f"生效 {'/'.join(eff) or '—'} · 分区 {_zone_text(zones)}"
    if refs:
        out += f" · 参考骨 {'/'.join(refs)}"
    if ret:
        out += f" · 退链 {'/'.join(ret)}"
    return out

class _Op(bpy.types.Operator):
    bl_options = {"REGISTER", "UNDO"}

    @classmethod
    def poll(cls, ctx):
        return find_armature(ctx) is not None

    def execute(self, ctx):
        arm, p = find_armature(ctx), ctx.scene.miyura
        if arm is None:
            self.report({"ERROR"}, Z["msg"]["no_arm"])
            return {"CANCELLED"}
        try:
            text = self.run(_Ctx(ctx, arm), p)
        except (b.RigError, b.AbiMismatch, ValueError, OSError, AssertionError) as e:
            self.report({"ERROR"}, explain(e))
            return {"CANCELLED"}
        if text:
            self.report({"INFO"}, text)
        return {"FINISHED"}

def _op(idname, label, body):
    return type("MIYURA_OT_" + idname.split(".")[1], (_Op,), {"bl_idname": idname, "bl_label": label, "run": body})

def _asset_warn(lib, model):
    """What the rig noticed while loading a `.miyura`: presets that differ from the library, rest pose deviations."""
    ai = assets.info(lib, model)
    if ai is None or ai.reserved[0] == 0:
        return ""
    out = []
    if ai.flags & 32:  # LIBRARY_CHANGED
        out.append(Z["msg"]["asset_lib_changed"])
    if ai.rest_warn_count:
        out.append(Z["msg"]["asset_rest_warn"].format(n=ai.rest_warn_count, mm=ai.rest_max_dev_m * 1000.0))
    return "；".join(out)

def _ident_text(lib, model, p):
    """Profile, run mode, extension set and digests of the session the model would run (empty on an older library)."""
    sess = sp.Session(lib, model, p)
    try:
        d = diag.identity(lib, sess)
    finally:
        sess.close()
    if d is None:
        return ""
    return Z["msg"]["ident"].format(ext="+".join(d["extensions"]) or Z["msg"]["ident_none"], **{k: d[k] for k in ("profile", "mode", "topology", "config", "params")})

def _analyze(self, cb, p):
    lib = b.load_lib(p.dll_path)
    model = sp.make_model(lib, cb.object, p)
    try:
        c, rep = model.counts, diag.report(lib, model)
        cols = lib.rows("get_diag_colliders", b.DiagCollider, model.ctx)
        zh = [sum(1 for x in cols if (x.zone_layer_mask >> k) & 1) for k in range(4)]
        p.summary_text = Z["msg"]["sum_main"].format(chain_count=c.chain_count, sheet_count=c.sheet_count, collider_count=c.collider_count)
        p.summary_zones = Z["msg"]["sum_zones"].format(z0=zh[0], z1=zh[1], z2=zh[2], z3=zh[3])
        p.summary_diag = Z["msg"]["diag"].format(**rep)
        p.summary_warn = Z["msg"]["warn_no_col"] if c.collider_count == 0 else _asset_warn(lib, model)
        p.summary_ident = _ident_text(lib, model, p)
        lines, rep = diag.details(lib, model, p)
        p.details_text = "\n".join(lines)
        p.summary_detect = diag.detection_text(p, rep)
        n_warn = len(rep.get("warnings") or []) + len(sp.DECL_WARN)
        if n_warn and not p.summary_warn:
            p.summary_warn = Z["msg"]["warn_count"].format(n=n_warn)
        p.ext_keys = ",".join(e["key"] for e in b.extensions(lib) if e["implemented"])
        _populate_groups(lib, model, cb.object, p)
        _populate_colliders(lib, model, p)
        return Z["msg"]["analyzed"].format(**{k: getattr(c, k) for k in ("chain_count", "sheet_count", "collider_count", "skipped_chain_count")}) + "；" + p.summary_diag
    finally:
        model.close()

def _connected_note(n):
    return Z["msg"]["connected"].format(n=n) if n else ""

def _preview(self, cb, p):
    if pv.is_active():
        pv.stop_preview()
        return Z["msg"]["preview_off"]
    c = pv.start_preview(cb, p)
    cb.scene.frame_set(cb.scene.frame_current)
    return Z["msg"]["preview_on"].format(chain_count=c.chain_count, sheet_count=c.sheet_count) + _connected_note(pv.connected_bones())

def _reset(self, cb, p):
    pv.request_reset()
    return Z["msg"]["reset"]

def _bake(self, cb, p):
    pv.stop_preview()
    res = bake.run_bake(cb, p)
    return Z["msg"]["baked"].format(**res) + _connected_note(res["n_connected"])

def _clear(self, cb, p):
    act = cb.object.animation_data.action if cb.object.animation_data else None
    names = list(act.get("miyura", ())) if act is not None else []
    if not names:
        return Z["msg"]["cleared"].format(n=0)
    wanted, bag = {f'pose.bones["{n}"].rotation_quaternion' for n in names}, bake.fcurve_bag(cb.object, act)
    wanted |= {f'pose.bones["{n}"].location' for n in sp.located_bones(act)}
    for n in act.get("miyura_sheet", ()):  # a sheet bone must not keep the offset of the frame the timeline stands on
        pb = cb.object.pose.bones.get(n)
        if pb is not None:
            pb.location = (0.0, 0.0, 0.0)
    for fc in [f for f in bag if f.data_path in wanted]:
        bag.remove(fc)
    for item in act.get("miyura_mc", ()):
        bone, _, j = item.partition("\t")
        pb = cb.object.pose.bones.get(bone)
        if pb is not None and int(j) < len(pb.constraints):
            pb.constraints[int(j)].mute = False
    for k in ("miyura", "miyura_loc", "miyura_mc", "miyura_sheet"):
        act.pop(k, None)
    return Z["msg"]["cleared"].format(n=len(names))

def _export(self, cb, p):
    return Z["msg"]["exported"].format(bytes=assets.export(cb, p, self.filepath, self.full, self.hex_f32))

def _export_invoke(self, ctx, event):
    self.filepath = "//" + (find_armature(ctx).name if find_armature(ctx) else "model") + ".miyura"
    ctx.window_manager.fileselect_add(self)
    return {"RUNNING_MODAL"}

def _cut(self, cb, p):
    f = cb.scene.frame_current
    p.cut_frames = ",".join(sorted({*(str(x) for x in sp.cut_frames(p)), str(f)}, key=int))
    return Z["msg"]["cut_added"].format(f=f)

def _select_group_bones(self, cb, p):
    if not (0 <= p.group_index < len(p.groups)):
        raise ValueError(Z["msg"]["no_group"])
    arm, wanted = cb.object, set(json.loads(p.groups[p.group_index].bones or "[]"))
    if hasattr(bpy, "ops") and hasattr(bpy.ops, "object") and getattr(arm, "mode", "") != "POSE":
        try:
            bpy.context.view_layer.objects.active = arm
            bpy.ops.object.mode_set(mode="POSE")
        except Exception:
            pass
    n = 0
    for b0 in arm.data.bones:
        sel = b0.name in wanted
        if hasattr(b0, "select"):
            b0.select = sel
        n += int(sel)
    return Z["msg"]["sel_bones"].format(n=n)

def _assign_group_preset(self, cb, p):
    if not (0 <= p.group_index < len(p.groups)):
        raise ValueError(Z["msg"]["no_group"])
    ov = json.loads(p.preset_overrides) if (p.preset_overrides or "").strip() else {}
    for r in sp.bone_names(p.groups[p.group_index].roots):
        ov[r] = p.edit_preset
    p.preset_overrides = json.dumps(ov, ensure_ascii=False)
    _analyze(self, cb, p)
    _refresh_live(cb, p)
    return Z["msg"]["grp_preset"].format(preset=p.edit_preset)

def _edit_sel_roots(self, cb, p, add_mode):
    arm = cb.object
    sel = [b0.name for b0 in arm.data.bones if getattr(b0, "select", False)]
    if not sel and hasattr(bpy.context, "selected_pose_bones"):
        sel = [pb.name for pb in (bpy.context.selected_pose_bones or ())]
    if not sel:
        raise ValueError(Z["msg"]["no_sel_bone"])
    p.add_roots, p.skip_roots = _csv_toggle(p.add_roots, sel, add_mode), _csv_toggle(p.skip_roots, sel, not add_mode)
    _analyze(self, cb, p)
    _refresh_live(cb, p)
    return Z["msg"]["added_roots" if add_mode else "skipped_roots"].format(names=",".join(sel[:5]))

def _current_group(p):
    if not (0 <= p.group_index < len(p.groups)):
        raise ValueError(Z["msg"]["no_group"])
    return p.groups[p.group_index]

def _select_group_of(p, preset):
    i = next((k for k, g in enumerate(p.groups) if g.preset == preset), -1)
    if i >= 0:
        p.group_index = i

def _override_group(self, cb, p):
    """Give the selected group its own copy of its preset ('<preset>@<root>') so it can be tuned apart from the others."""
    g = _current_group(p)
    if "@" in g.preset:
        p.edit_preset = g.preset
        return Z["msg"]["grp_override"].format(preset=g.preset)
    doc, roots = _preset_doc(p), sp.bone_names(g.roots)
    base = _preset_entry(doc, g.preset)
    if base is None or not roots:
        raise ValueError(Z["msg"]["no_group"])
    name = f"{g.preset}@{roots[0]}"
    if _preset_entry(doc, name) is None:
        clone = json.loads(json.dumps(base))
        clone["name"], clone["label"] = name, f"{base.get('label') or g.preset} · {roots[0]}"
        doc["presets"].append(clone)
    p.presets_json = json.dumps(doc, ensure_ascii=False)
    ov = json.loads(p.preset_overrides) if (p.preset_overrides or "").strip() else {}
    ov.update({r: name for r in roots})
    p.preset_overrides = json.dumps(ov, ensure_ascii=False)
    _analyze(self, cb, p)
    _select_group_of(p, name)
    p.edit_preset = name
    _refresh_live(cb, p)
    return Z["msg"]["grp_override"].format(preset=name)

def _restore_group(self, cb, p):
    """Drop the selected group's own preset copy; the group follows its shared preset again."""
    g = _current_group(p)
    name = g.preset
    if "@" not in name:
        return Z["msg"]["grp_restored"].format(preset=name)
    ov = json.loads(p.preset_overrides) if (p.preset_overrides or "").strip() else {}
    ov = {r: v for r, v in ov.items() if v != name}
    p.preset_overrides = json.dumps(ov, ensure_ascii=False) if ov else ""
    doc = _preset_doc(p)
    doc["presets"] = [pr for pr in doc.get("presets", ()) if pr.get("name") != name]
    p.presets_json = json.dumps(doc, ensure_ascii=False)
    base = name.split("@", 1)[0]
    p.edit_preset = base
    _analyze(self, cb, p)
    _select_group_of(p, base)
    _refresh_live(cb, p)
    return Z["msg"]["grp_restored"].format(preset=base)

def validate_presets(lib, text):
    """Strict Schema v2 check by the rig loader itself; raises RigError with the field path on failure."""
    data = text.encode("utf-8") if isinstance(text, str) else text
    ctx = b.P()
    lib.create(b.by(ctx))
    try:
        lib.load_presets(ctx, data, len(data))
        return lib.count("get_preset_count", ctx)
    finally:
        lib.destroy(ctx)

def _import_presets(self, cb, p):
    raw = b.read_bytes(bpy.path.abspath(self.filepath) if hasattr(bpy, "path") else self.filepath)
    doc = json.loads(raw.decode("utf-8"))
    n = validate_presets(b.load_lib(p.dll_path), raw)
    names = {pr.get("name") for pr in doc.get("presets", ())}
    p.presets_json = json.dumps(doc, ensure_ascii=False)
    ov = json.loads(p.preset_overrides) if (p.preset_overrides or "").strip() else {}
    ov = {r: v for r, v in ov.items() if v in names}
    p.preset_overrides = json.dumps(ov, ensure_ascii=False) if ov else ""
    if p.edit_preset not in names:
        p.edit_preset = next(i[0] for i in _preset_items(p, None) if i[0] in names)
    _load_preset_fields(p)
    _refresh_live(cb, p)
    return Z["msg"]["presets_imported"].format(n=n)

def _export_presets(self, cb, p):
    path = bpy.path.abspath(self.filepath) if hasattr(bpy, "path") else self.filepath
    text = json.dumps(_preset_doc(p), ensure_ascii=False, indent=2) + "\n"
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    return Z["msg"]["presets_exported"].format(path=path)

def _file_invoke(default_name):
    def invoke(self, ctx, event):
        if not self.filepath:
            self.filepath = "//" + default_name
        ctx.window_manager.fileselect_add(self)
        return {"RUNNING_MODAL"}
    return invoke

def _restore_collider(self, cb, p):
    if not (0 <= p.collider_index < len(p.colliders)):
        raise ValueError(Z["msg"]["no_collider"])
    it = p.colliders[p.collider_index]
    key = (it.bone_a, it.bone_b, it.zone)  # read before re-analysis rebuilds the collection
    rows = [o for o in sp.collider_overrides(p) if (o["a"], o["b"], int(o["zone"])) != key]
    p.collider_overrides = json.dumps(rows, ensure_ascii=False) if rows else ""
    _analyze(self, cb, p)
    _refresh_live(cb, p)
    return Z["msg"]["collider_restored"]

def _restore_all_colliders(self, cb, p):
    p.collider_overrides = ""
    _analyze(self, cb, p)
    _refresh_live(cb, p)
    return Z["msg"]["colliders_restored"]

def _write_preset(p):
    doc = _preset_doc(p)
    pr = _preset_entry(doc, p.edit_preset)
    if pr is None:
        raise ValueError(p.edit_preset)
    kind = str(pr.get("solver_kind", ""))
    if kind.startswith("cloth_sheet."):
        pr["fabric_tier"] = p.fabric
        sh = pr.setdefault("sheet", {})
        sh.update(xpbd_iterations=int(p.ed_iters), thickness_m=round(float(p.ed_thick), 5), surface_friction=round(float(p.ed_fric), 4),
                  wind_response=round(float(p.ed_wind), 4), collision_margin_m=round(float(p.ed_margin), 5),
                  auto_warp_subdiv=bool(p.ed_auto_warp), edge_anti_curl=bool(p.ed_anti_curl))
        for c, tv in zip(_COMP, tier_compliance(p, p.fabric)):  # only values that differ from the tier are written
            v = float(getattr(p, "ed_" + c))
            if abs(v - tv) > 1e-4 * max(tv, 1e-12):
                sh[c + "_compliance"] = float(f"{v:.6g}")
            else:
                sh.pop(c + "_compliance", None)
    else:
        if kind == "chain.soft_ribbon":
            pr["fabric_tier"] = p.fabric
        pr.setdefault("chain", {}).update(stiffness_rate=round(float(p.ed_stiff), 4), damping_rate=round(float(p.ed_damp), 4),
                                          gravity_scale=round(float(p.ed_grav), 4), wind_response=round(float(p.ed_wind), 4),
                                          aero_drag=round(float(p.ed_drag), 4), wetness=round(float(p.ed_wet), 4),
                                          collision_margin_m=round(float(p.ed_margin), 5))
        pr["chain"]["angle_limit_softness"] = round(float(p.ed_soft), 4)
        nd = pr.setdefault("nodes", {})
        nd.update(mass_kg=round(float(p.ed_mass), 5), radius_m=round(float(p.ed_rad), 5))
        n = min(max(int(p.ed_curve_n), 2), 5)  # evenly spaced keys, root .. tip
        vals = [float(p.ed_smul_root), *(float(x) for x in list(p.ed_smul_mid)[:n - 2]), float(p.ed_smul_tip)]
        sm = {"keys": [[round(i / (n - 1), 4), round(v, 4)] for i, v in enumerate(vals)]}
        sm["keys"][-1][0] = 1
        sm["keys"][0][0] = 0
        nd["stiffness_mul"], nd["damping_mul"] = sm, sm  # same keys keep zeta uniform along the chain
        if p.ed_cone_asym and max(p.ed_cone4) > 0.0:
            nd["cone_limit_rad"] = [round(float(x), 4) for x in p.ed_cone4]  # +X, -X, +Z, -Z
        else:
            nd.update(cone_limit_rad=round(float(p.ed_cone), 4)) if p.ed_cone > 0.0 else nd.pop("cone_limit_rad", None)
    pr[("sheet" if kind.startswith("cloth_sheet.") else "chain")].update(
        root_linear_inertia_scale=round(float(p.ed_lin), 4), root_angular_inertia_scale=round(float(p.ed_ang), 4))
    p.presets_json = json.dumps(doc, ensure_ascii=False)

def _apply_preset_edit(self, cb, p):
    _write_preset(p)
    _refresh_live(cb, p)
    return Z["msg"]["preset_saved"].format(preset=p.edit_preset)

def _load_tier_compliance(self, cb, p):
    global _BUSY
    _BUSY = True
    try:
        for c, v in zip(_COMP, tier_compliance(p, p.fabric)):
            setattr(p, "ed_" + c, v)
    finally:
        _BUSY = False
    _write_preset(p)
    _refresh_live(cb, p)
    return Z["msg"]["tier_loaded"].format(tier=p.fabric)

def _reset_presets(self, cb, p):
    p.presets_json, p.preset_overrides = "", ""
    _load_preset_fields(p)
    _refresh_live(cb, p)
    return Z["msg"]["preset_reset"]

def _need_preview():
    if not pv.is_active():
        raise ValueError(Z["msg"]["need_preview"])

def _warmup_now(self, cb, p):
    _need_preview()
    pv.warmup_now(p.warmup_now_steps)
    return Z["msg"]["warmed"].format(n=p.warmup_now_steps)

def _save_state(self, cb, p):
    _need_preview()
    return Z["msg"]["state_saved"].format(n=pv.save_state())

def _restore_state(self, cb, p):
    _need_preview()
    pv.restore_state()
    return Z["msg"]["state_restored"]

def _play_every_frame(self, cb, p):
    cb.scene.sync_mode = "NONE"
    return Z["msg"]["sync_fixed"]

def _with_model(cb, p, fn):
    lib = b.load_lib(p.dll_path)
    model = sp.build_pipeline(lib, cb.object, p)
    try:
        return fn(lib, model)
    finally:
        model.close()

def _disable_colliders(zone_bit):
    def run(self, cb, p):
        def fit(lib, model):
            rows = list(sp.collider_overrides(p))
            n = 0
            for c in lib.rows("get_diag_colliders", b.DiagCollider, model.ctx):
                if c.source_kind > 1 or not sp.overridable(c.zone_layer_mask) or (zone_bit and not c.zone_layer_mask & zone_bit):
                    continue  # native primitives are removed from their own list; only the fitted ones are switched off
                key = (model.sk.names[c.bone_a], model.sk.names[c.bone_b] if c.bone_b >= 0 else "", int(c.zone_layer_mask))
                rows = [o for o in rows if (o["a"], o["b"], int(o["zone"])) != key]
                rows.append({"a": key[0], "b": key[1], "zone": key[2], "off": True, "r": None, "m": None})
                n += 1
            p.collider_overrides = json.dumps(rows, ensure_ascii=False) if rows else ""
            return n
        n = _with_model(cb, p, fit)
        _refresh_live(bpy.context, p)
        return Z["msg"]["colliders_off"].format(n=n)
    return run

def _suggest_x2(self, cb, p):
    def run(lib, model):
        o = b.new(b.X2SuggestOptions)
        o.flags, o.stiffness, o.max_stretch_ratio = 1, 1.0, 1.1
        n = b.Z(0)
        lib.suggest_x2_links(model.ctx, b.by(o), None, 0, b.by(n), ok=(b.OK, b.ERR_BUFFER_TOO_SMALL))
        out = (b.X2Link * max(1, n.value))()
        if n.value:
            lib.suggest_x2_links(model.ctx, b.by(o), out, n.value, b.by(n))
        roots = [model.sk.names[ci.root_bone] for ci in model.chains]
        return [{"a": roots[l.chain_a], "b": roots[l.chain_b], "d": int(l.first_depth), "n": int(l.pair_count),
                 "k": round(float(l.stiffness), 6), "s": round(float(l.max_stretch_ratio), 6)} for l in list(out)[: n.value]]
    links = _with_model(cb, p, run)
    decl.jstore(p, "x2_links", links)
    _refresh_live(bpy.context, p)
    return Z["msg"]["x2_suggested"].format(n=len(links))

def _link_selected(self, cb, p):
    """X2 link between the two chains the selected pose bones belong to."""
    sel = {pb.name for pb in cb.object.pose.bones if getattr(pb.bone, "select", False)}
    def run(lib, model):
        hit = []
        for i, ci in enumerate(model.chains):
            names = [model.sk.names[k] for k in lib.u32s("get_chain_bones", model.ctx, i)]
            if sel & set(names):
                hit.append((model.sk.names[ci.root_bone], int(ci.node_count)))
        return hit
    hit = _with_model(cb, p, run)
    if len(hit) != 2:
        raise ValueError(Z["msg"]["x2_need_two"])
    links = decl.jload(p, "x2_links", [])
    links.append({"a": hit[0][0], "b": hit[1][0], "d": 1, "n": max(1, min(hit[0][1], hit[1][1]) - 1), "k": 1.0, "s": 1.1})
    decl.jstore(p, "x2_links", links)
    _refresh_live(bpy.context, p)
    return Z["msg"]["x2_linked"].format(a=hit[0][0], b=hit[1][0])

def _clear_x2(self, cb, p):
    p.x2_links = ""
    _refresh_live(bpy.context, p)
    return Z["msg"]["x2_cleared"]

def _suggest_refs(self, cb, p):
    """Fill the reference bones from the rig's suggestion; kept only if the build accepts them (preset blend_weight > 0)."""
    def run(lib, model):
        n = b.Z(0)
        lib.suggest_chain_reference_bones(model.ctx, None, 0, b.by(n), ok=(b.OK, b.ERR_BUFFER_TOO_SMALL))
        arr = (b.I * max(1, n.value))()
        if n.value:
            lib.suggest_chain_reference_bones(model.ctx, arr, n.value, b.by(n))
        return {model.sk.names[model.chains[i].root_bone]: model.sk.names[arr[i]] for i in range(min(n.value, len(model.chains))) if arr[i] >= 0}
    before = p.ref_bones
    refs = _with_model(cb, p, run)
    decl.jstore(p, "ref_bones", refs)
    try:
        _with_model(cb, p, lambda lib, model: None)
    except b.RigError as e:
        p.ref_bones = before
        raise ValueError(Z["msg"]["refs_refused"].format(e=sp.read_error(e)))
    _refresh_live(bpy.context, p)
    return Z["msg"]["refs_suggested"].format(n=len(refs))

def _ref_active(self, cb, p):
    g = _current_group(p)
    act = getattr(getattr(cb.object.data, "bones", None), "active", None)
    if act is None:
        raise ValueError(Z["msg"]["no_sel_bone"])
    g.ref_bone = act.name
    return Z["msg"]["ref_set"].format(bone=act.name)

def _ext_auto(self, cb, p):
    decl.reset_extensions(p)
    global _BUSY
    _BUSY = True
    try:
        for k in ("ext_x2", "ext_x5", "ext_x9", "ext_x12"):
            setattr(p, k, "auto")
        for k in _EXT_FIELDS:
            setattr(p, k, 0)
    finally:
        _BUSY = False
    _refresh_live(bpy.context, p)
    return Z["msg"]["ext_auto"]

def _add_native(self, cb, p):
    names = [o.name for o in bpy.context.selected_objects if o.type in ("EMPTY", "MESH") and o != cb.object]
    if not names:
        raise ValueError(Z["msg"]["no_native"])
    cur = sp.names_of(p.native_objects)
    p.native_objects = ",".join(cur + [n for n in names if n not in cur])
    return Z["msg"]["native_added"].format(n=len(names))

def _clear_native(self, cb, p):
    p.native_objects = ""
    return Z["msg"]["native_cleared"]

def _migrate_legacy(self, cb, p):
    lines = legacy.migrate_scene(cb, p)
    p.details_text = "\n".join(lines)
    p.legacy_found = ", ".join(legacy.detect(p))
    print("Miyura 0.1.1 migration\n" + p.details_text, flush=True)
    return Z["msg"]["legacy_migrated"].format(n=len(lines))

def _details(self, cb, p):
    def run(lib, model):
        lines, _ = diag.details(lib, model, p)
        return lines
    lines = _with_model(cb, p, run)
    p.details_text = "\n".join(lines)
    print("Miyura diagnostics\n" + p.details_text, flush=True)
    return Z["msg"]["details"].format(n=len(lines))

def _export_diag(self, cb, p):
    path = bpy.path.abspath(p.diag_file) if (p.diag_file or "").strip() else ""
    if not path:
        raise ValueError(Z["msg"]["no_diag_file"])
    def run(lib, model):
        lines, rep = diag.details(lib, model, p)
        return lines, rep
    lines, rep = _with_model(cb, p, run)
    p.details_text = "\n".join(lines)
    base = path[:-4] if path.lower().endswith(".txt") else path
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(p.details_text + "\n")
    with open(base + ".report.json", "w", encoding="utf-8", newline="\n") as f:
        json.dump(rep, f, ensure_ascii=False, indent=1)
    return Z["msg"]["diag_exported"].format(path=path)

Export = _op("miyura.export_asset", Z["btn"]["export"], _export)
Export.__annotations__ = {"filepath": P.StringProperty(subtype="FILE_PATH"),
                          "full": P.BoolProperty(name=Z["props_export"]["full"][0], description=Z["props_export"]["full"][1], default=False),
                          "hex_f32": P.BoolProperty(name=Z["props_export"]["hex_f32"][0], description=Z["props_export"]["hex_f32"][1], default=False)}
Export.invoke = _export_invoke
_FILE_ANN = {"filepath": P.StringProperty(subtype="FILE_PATH"), "filter_glob": P.StringProperty(default="*.json", options={"HIDDEN"})}
ImportPresets = _op("miyura.import_presets", Z["btn"]["import_presets"], _import_presets)
ExportPresets = _op("miyura.export_presets", Z["btn"]["export_presets"], _export_presets)
for _c in (ImportPresets, ExportPresets):
    _c.__annotations__ = dict(_FILE_ANN)
    _c.invoke = _file_invoke("miyura_presets.json")
OPERATORS = [
    _op("miyura.analyze", Z["btn"]["analyze"], _analyze), _op("miyura.preview", Z["btn"]["preview"], _preview),
    _op("miyura.reset", Z["btn"]["reset"], _reset), _op("miyura.bake", Z["btn"]["bake"], _bake),
    _op("miyura.clear_bake", Z["btn"]["clear"], _clear), Export, _op("miyura.mark_cut", Z["btn"]["cut"], _cut),
    _op("miyura.select_group_bones", Z["btn"]["sel_grp"], _select_group_bones),
    _op("miyura.assign_group_preset", Z["btn"]["set_grp_preset"], _assign_group_preset),
    _op("miyura.add_selected_root", Z["btn"]["add_sel"], lambda s, cb, p: _edit_sel_roots(s, cb, p, True)),
    _op("miyura.skip_selected_root", Z["btn"]["skip_sel"], lambda s, cb, p: _edit_sel_roots(s, cb, p, False)),
    _op("miyura.apply_preset_edit", Z["btn"]["apply_preset"], _apply_preset_edit),
    _op("miyura.reset_presets", Z["btn"]["reset_preset"], _reset_presets),
    _op("miyura.override_group", Z["btn"]["override_grp"], _override_group),
    _op("miyura.load_tier_compliance", Z["btn"]["load_tier"], _load_tier_compliance),
    _op("miyura.restore_collider", Z["btn"]["restore_col"], _restore_collider),
    _op("miyura.restore_all_colliders", Z["btn"]["restore_all_col"], _restore_all_colliders),
    _op("miyura.restore_group", Z["btn"]["restore_grp"], _restore_group),
    _op("miyura.warmup_now", Z["btn"]["warmup_now"], _warmup_now), _op("miyura.save_state", Z["btn"]["save_state"], _save_state),
    _op("miyura.restore_state", Z["btn"]["restore_state"], _restore_state),
    _op("miyura.play_every_frame", Z["btn"]["play_every_frame"], _play_every_frame),
    _op("miyura.disable_all_colliders", Z["btn"]["disable_all_col"], _disable_colliders(0)),
    *[_op(f"miyura.disable_zone_{k}", Z["btn"]["disable_zone"].format(zone=_ZONES[k]), _disable_colliders(1 << k)) for k in range(4)],
    _op("miyura.suggest_x2", Z["btn"]["suggest_x2"], _suggest_x2), _op("miyura.link_selected_x2", Z["btn"]["link_x2"], _link_selected),
    _op("miyura.clear_x2", Z["btn"]["clear_x2"], _clear_x2), _op("miyura.suggest_refs", Z["btn"]["suggest_refs"], _suggest_refs),
    _op("miyura.ref_active_bone", Z["btn"]["ref_active"], _ref_active), _op("miyura.ext_auto", Z["btn"]["ext_auto"], _ext_auto),
    _op("miyura.add_native_objects", Z["btn"]["add_native"], _add_native), _op("miyura.clear_native_objects", Z["btn"]["clear_native"], _clear_native),
    _op("miyura.details", Z["btn"]["details"], _details), _op("miyura.migrate_legacy", Z["btn"]["migrate_legacy"], _migrate_legacy), _op("miyura.export_diag", Z["btn"]["export_diag"], _export_diag),
    ImportPresets, ExportPresets,
]

def _sec_box(lay, p, prop_name, title=None, force_open=False):
    box, on = lay.box(), bool(getattr(p, prop_name)) or force_open
    box.row(align=True).prop(p, prop_name, text=title or Z["props"][prop_name][2], icon="TRIA_DOWN" if on else "TRIA_RIGHT", emboss=False)
    if not on:
        return None
    col = box.column(align=True)
    col.use_property_split, col.use_property_decorate = True, False
    return col

class MIYURA_PT_main(bpy.types.Panel):
    bl_label, bl_idname = Z["title"], "MIYURA_PT_main"
    bl_space_type, bl_region_type, bl_category = "VIEW_3D", "UI", "Miyura"

    def draw(self, ctx):
        lay, p = self.layout, ctx.scene.miyura
        top = lay.row(align=True)
        top.operator("miyura.analyze", icon="VIEWZOOM")
        top.operator("miyura.preview", text=Z["btn"]["stop"] if pv.is_active() else Z["btn"]["preview"], icon="PAUSE" if pv.is_active() else "PLAY")
        lay.prop(p, "pro_mode", toggle=True, icon="TOOL_SETTINGS")
        self._status(lay, ctx, p)
        if p.legacy_found:
            lbox = lay.box()
            lbox.label(text=Z["status"]["legacy_found"].format(what=p.legacy_found), icon="ERROR")
            lbox.label(text=Z["status"]["legacy_hint"], icon="INFO")
            lbox.operator("miyura.migrate_legacy", icon="FILE_REFRESH")
        sbox = lay.box()
        sbox.label(text=Z["sec"]["summary"], icon="ARMATURE_DATA")
        if p.summary_text:
            for t in (p.summary_text, p.summary_zones, p.summary_diag, p.summary_detect, p.summary_ident):
                if t:
                    sbox.label(text=t)
            if p.summary_warn:
                sbox.label(text=p.summary_warn, icon="ERROR")
        else:
            sbox.label(text=Z["status"]["not_analyzed"], icon="INFO")
        if len(p.groups) > 0:
            self._groups(lay, p)
        if p.pro_mode:
            self._pro(lay, p)
        else:
            self._simple(lay, p)
        ecol = _sec_box(lay, p, "show_env", force_open=(p.ground_plane or p.wind_on))
        if ecol is not None:
            ecol.prop(p, "ground_plane")
            if p.ground_plane:
                for k in ("ground_z", "ground_margin", "ground_fric", "ground_rest") if p.pro_mode else ("ground_z",):
                    ecol.prop(p, k)
            ecol.prop(p, "wind_on")
            if p.wind_on:
                for k in ("wind", "wind_gust", "wind_gust_freq") if p.pro_mode else ("wind",):
                    ecol.prop(p, k)
        bcol = _sec_box(lay, p, "show_bake")
        if bcol is not None:
            if p.pro_mode:
                bcol.prop(p, "bake_loc")
                bcol.prop(p, "mute_cons")
            br = bcol.row(align=True)
            br.operator("miyura.bake", icon="ACTION")
            br.operator("miyura.clear_bake", icon="TRASH")
            if p.pro_mode:
                bcol.prop(p, "asset_on")
                if p.asset_on:
                    bcol.prop(p, "asset_path")
                bcol.operator("miyura.export_asset", icon="EXPORT")
        if p.pro_mode:
            self._native(lay, p)
            self._extensions(lay, p)
        self._details(lay, p)
        if p.pro_mode:
            acol = _sec_box(lay, p, "show_advanced", Z["sec"]["adv_custom" if (p.dll_path or "").strip() else "adv_builtin"])
            if acol is not None:
                acol.label(text=Z["sec"]["cfg_custom" if (p.presets_json or "").strip() else "cfg_builtin"], icon="PRESET")
                fr = acol.row(align=True)
                fr.operator("miyura.import_presets", icon="IMPORT")
                fr.operator("miyura.export_presets", icon="EXPORT")
                for k in ("dll_path", "add_roots", "skip_roots", "no_collision"):
                    acol.prop(p, k)
        for w in sp.VRM_WARN[:3]:
            lay.label(text=w, icon="INFO")

    def _status(self, lay, ctx, p):
        """Status bar (A8): preview, pause, last statistics, baked bones, timeline warning, last failure."""
        if pv.is_active():
            n = pv.counts() or (0, 0)
            row = lay.row(align=True)
            row.label(text=Z["status"]["running_n"].format(ms=pv.last_ms(), c=n[0], s=n[1]), icon="TIME")
            row.prop(p, "pause_sim", text="", icon="PAUSE" if not p.pause_sim else "PLAY")
            if getattr(ctx.scene, "sync_mode", "NONE") != "NONE":
                r = lay.row(align=True)
                r.label(text=Z["status"]["sync_warn"], icon="ERROR")
                r.operator("miyura.play_every_frame", text="", icon="CHECKMARK")
            if p.collect_stats and pv.last_stats():
                lay.label(text=sp.stats_text(pv.last_stats()), icon="INFO")
        arm = find_armature(ctx)
        act = arm.animation_data.action if arm is not None and arm.animation_data else None
        if act is not None and act.get("miyura"):
            lay.label(text=Z["status"]["baked"].format(n=len(act["miyura"])), icon="ACTION")
        if pv.last_error():
            lay.label(text=Z["status"]["error"].format(e=pv.last_error()), icon="ERROR")

    def _native(self, lay, p):
        col = _sec_box(lay, p, "show_native")
        if col is None:
            return
        for k in ("collider_source", "use_pmx", "world_up"):
            col.prop(p, k)
        if p.use_vrm:
            col.prop(p, "vrm_colliders")
        col.prop(p, "native_objects")
        r = col.row(align=True)
        r.operator("miyura.add_native_objects", icon="ADD")
        r.operator("miyura.clear_native_objects", icon="X")

    def _extensions(self, lay, p):
        col = _sec_box(lay, p, "show_ext")
        if col is None:
            return
        keys = sp.names_of(p.ext_keys) or ["x2", "x5", "x9", "x12"]
        for k in keys:
            if hasattr(p, "ext_" + k):
                col.prop(p, "ext_" + k)
        for k in ("x2_iters", "x9_iters", "x9_repulsion", "nominal_dt"):
            col.prop(p, k)
        n_links, n_refs = len(decl.jload(p, "x2_links", [])), len(decl.jload(p, "ref_bones", {}))
        col.label(text=Z["status"]["ext_decl"].format(links=n_links, refs=n_refs), icon="LINKED")
        r = col.row(align=True)
        r.operator("miyura.suggest_x2", icon="AUTO")
        r.operator("miyura.link_selected_x2", icon="ADD")
        r.operator("miyura.clear_x2", icon="X")
        col.operator("miyura.suggest_refs", icon="BONE_DATA")
        if decl.customized(p):
            col.label(text=Z["status"]["customized"], icon="MODIFIER")
        col.operator("miyura.ext_auto", icon="LOOP_BACK")
        shown = [t for t in p.details_text.split("\n") if t.startswith(("扩展", "X2 ", "X5 ", "X9 ", "X12 "))]
        for t in shown[:12]:
            col.label(text=t)
        if len(shown) > 12:
            col.label(text=Z["status"]["more"].format(n=len(shown) - 12))

    def _details(self, lay, p):
        col = _sec_box(lay, p, "show_details")
        if col is None:
            return
        r = col.row(align=True)
        r.operator("miyura.details", icon="VIEWZOOM")
        r.operator("miyura.export_diag", icon="EXPORT")
        col.prop(p, "diag_file")
        lines = [t for t in p.details_text.split("\n") if t] if p.details_text else []
        for t in lines[:30]:
            col.label(text=t, icon="ERROR" if t.startswith(("告警", "未找到")) else "NONE")
        if len(lines) > 30:
            col.label(text=Z["status"]["more"].format(n=len(lines) - 30))

    def _groups(self, lay, p):
        gbox = lay.box()
        gbox.label(text=Z["sec"]["groups"], icon="OUTLINER_OB_ARMATURE")
        gbox.template_list("MIYURA_UL_groups", "", p, "groups", p, "group_index", rows=5)
        if 0 <= p.group_index < len(p.groups):
            g = p.groups[p.group_index]
            if g.info:
                gbox.label(text=g.info, icon="PREFERENCES")
            r1 = gbox.row(align=True)
            r1.prop(g, "collision")
            r1.prop(p, "highlight_group")
            if p.pro_mode:
                gbox.operator("miyura.select_group_bones", icon="RESTRICT_SELECT_OFF")
            r2 = gbox.row(align=True)
            r2.prop(p, "edit_preset", text="")
            r2.operator("miyura.assign_group_preset")
            gbox.operator("miyura.restore_group" if "@" in g.preset else "miyura.override_group",
                          icon="LOOP_BACK" if "@" in g.preset else "DUPLICATE")
        if p.pro_mode and 0 <= p.group_index < len(p.groups):
            g = p.groups[p.group_index]
            if g.status:
                gbox.label(text=g.status, icon="CHECKMARK")
            r = gbox.row(align=True)
            r.prop(g, "ref_bone")
            r.operator("miyura.ref_active_bone", text="", icon="EYEDROPPER")
            gbox.prop(g, "use_zones")
            if g.use_zones:
                zr = gbox.row(align=True)
                for k in ("z_head", "z_torso", "z_uarm", "z_fhand"):
                    zr.prop(g, k, toggle=True)
            if not g.is_sheet:
                gbox.prop(g, "excl_nodes")
        if p.pro_mode:
            r3 = gbox.row(align=True)
            r3.operator("miyura.add_selected_root", icon="ADD")
            r3.operator("miyura.skip_selected_root", icon="REMOVE")

    def _simple(self, lay, p):
        box = lay.box()
        box.label(text=Z["sec"]["simple"], icon="MOD_PHYSICS")
        col = box.column(align=True)
        if p.edit_preset in ("skirt", "cape"):
            col.prop(p, "fabric")
            col.label(text=Z["status"]["cloth_retreat" if _on_chains(p) else "cloth_simple"], icon="INFO")
            return
        custom = set(sp.names_of(p.simple_custom))
        for k in ("s_soft", "s_settle", "s_float", "s_swing"):
            row = col.row(align=True)
            row.prop(p, k)
            if k in custom:
                row.label(text=Z["status"]["customized"], icon="MODIFIER")
        if p.edit_preset in ("ribbon", "cloth_strip"):
            col.prop(p, "fabric")
        col.operator("miyura.reset_presets", icon="LOOP_BACK")

    def _pro(self, lay, p):
        pcol = _sec_box(lay, p, "show_preset_edit")
        if pcol is not None:
            pcol.prop(p, "edit_preset")
            is_cloth = p.edit_preset in ("skirt", "cape")
            if is_cloth or p.edit_preset in ("ribbon", "cloth_strip"):
                pcol.prop(p, "fabric")
            curve = ("ed_curve_n", "ed_smul_root", *(("ed_smul_mid",) if p.ed_curve_n > 2 else ()), "ed_smul_tip")
            cone = ("ed_cone_asym", "ed_cone4" if p.ed_cone_asym else "ed_cone", "ed_soft")
            retreated = is_cloth and _on_chains(p)
            if retreated:
                pcol.label(text=Z["status"]["cloth_retreat"], icon="INFO")
                pcol.label(text=Z["status"]["cloth_retreat_grey"])
            for k in (("ed_iters", "ed_thick", "ed_fric", "ed_wind", "ed_margin", "ed_auto_warp", "ed_anti_curl", "ed_lin", "ed_ang",
                       "ed_warp", "ed_weft", "ed_shear", "ed_bend") if is_cloth else
                      ("ed_stiff", "ed_zeta", "ed_damp", *curve, "ed_grav", *cone, "ed_lin", "ed_ang",
                       "ed_mass", "ed_rad", "ed_margin", "ed_wind", "ed_drag", "ed_wet")):
                row = pcol.row(align=True)
                row.active = not retreated or k in ("ed_thick", "ed_wind", "ed_lin", "ed_ang")  # what a chain can use (retreat.cpp)
                row.prop(p, k)
            if is_cloth:
                pcol.operator("miyura.load_tier_compliance", icon="IMPORT")
            if not is_cloth:
                w = max(p.ed_stiff, 1e-6)
                pcol.label(text=Z["status"]["readout"].format(T=2.0 * 3.141592653589793 / w, w=w, z=p.ed_zeta, l=p.ed_damp), icon="DRIVER")
                pcol.label(text=Z["status"]["readout_ends"].format(wr=w * p.ed_smul_root, wt=w * p.ed_smul_tip))
            pcol.label(text=Z["status"]["live_edit"], icon="INFO")
            pcol.operator("miyura.reset_presets", icon="LOOP_BACK")
        if len(p.colliders) > 0:
            ccol = _sec_box(lay, p, "show_colliders")
            if ccol is not None:
                ccol.template_list("MIYURA_UL_colliders", "", p, "colliders", p, "collider_index", rows=6)
                if 0 <= p.collider_index < len(p.colliders):
                    it = p.colliders[p.collider_index]
                    ccol.label(text=Z["status"]["collider_fit"].format(fit=it.fit, m=it.margin), icon="INFO")
                    ccol.prop(it, "enabled")
                    for flag, val in (("use_r", "r"), ("use_m", "m")):
                        row = ccol.row(align=True)
                        row.prop(it, flag)
                        if getattr(it, flag):
                            row.prop(it, val)
                    ccol.operator("miyura.restore_collider", icon="LOOP_BACK")
                off = sum(1 for c in p.colliders if not c.enabled)
                ccol.label(text=Z["status"]["colliders_state"].format(on=len(p.colliders) - off, off=off), icon="INFO")
                ccol.operator("miyura.disable_all_colliders", icon="HIDE_ON")
                zr = ccol.row(align=True)
                for k in range(4):
                    zr.operator(f"miyura.disable_zone_{k}", text=_ZONES[k])
                ccol.operator("miyura.restore_all_colliders", icon="FILE_REFRESH")
        rcol = _sec_box(lay, p, "show_rig_opts")
        if rcol is not None:
            for k in ("strip_names", "mesh_fit", "disable_pushout", "disable_sheets", "show_debug", "use_vrm"):
                rcol.prop(p, k)
            if p.use_vrm:
                rcol.prop(p, "vrm_path")
        fcol = _sec_box(lay, p, "show_flow")
        if fcol is not None:
            for k in ("time_policy", "substeps", "time_scale", "max_dt_clamp", "lin_inertia", "ang_inertia", "warmup_steps", "cut_frames"):
                fcol.prop(p, k)
            fr = fcol.row(align=True)
            fr.operator("miyura.mark_cut", icon="MARKER_HLT")
            fr.operator("miyura.reset", icon="FILE_REFRESH")
            # A7: warm-up apart from reset, pause, move cancel; A10: snapshot of the preview state; A2: statistics
            wr = fcol.row(align=True)
            wr.prop(p, "warmup_now_steps")
            wr.operator("miyura.warmup_now", icon="FORCE_HARMONIC")
            fcol.prop(p, "pause_sim")
            fcol.prop(p, "move_cancel_on")
            if p.move_cancel_on:
                fcol.prop(p, "move_cancel")
            fcol.prop(p, "collect_stats")
            sr = fcol.row(align=True)
            sr.operator("miyura.save_state", icon="FILE_TICK")
            sr.operator("miyura.restore_state", icon="RECOVER_LAST")

# Blender frees handlers that are not persistent on every file load: without the mark the 0.1.1 detection and the preview
# stop would run for the first file only
_persistent = getattr(getattr(getattr(bpy, "app", None), "handlers", None), "persistent", lambda f: f)


@_persistent
def _on_load(*_):
    pv.stop_preview()
    diag.disable_overlay()
    _disable_highlight()

@_persistent
def _after_load(*_):
    """Detect 0.1.1 data in the opened file and say so in the panel; nothing is converted here."""
    for sc in getattr(bpy.data, "scenes", ()) or ():
        p = getattr(sc, "miyura", None)
        if p is not None:
            try:
                p.legacy_found = ", ".join(legacy.detect(p))
            except Exception:
                p.legacy_found = ""

CLASSES = [MiyuraColliderItem, MiyuraGroupItem, MiyuraProps, MIYURA_UL_groups, MIYURA_UL_colliders, *OPERATORS, MIYURA_PT_main]

def register():
    for c in CLASSES:
        bpy.utils.register_class(c)
    bpy.types.Scene.miyura = P.PointerProperty(type=MiyuraProps)
    if _on_load not in bpy.app.handlers.load_pre:
        bpy.app.handlers.load_pre.append(_on_load)
    post = getattr(bpy.app.handlers, "load_post", None)
    if post is not None and _after_load not in post:
        post.append(_after_load)

def unregister():
    _on_load()
    if _on_load in bpy.app.handlers.load_pre:
        bpy.app.handlers.load_pre.remove(_on_load)
    post = getattr(bpy.app.handlers, "load_post", None)
    if post is not None and _after_load in post:
        post.remove(_after_load)
    del bpy.types.Scene.miyura
    for c in reversed(CLASSES):
        bpy.utils.unregister_class(c)
