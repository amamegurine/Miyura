# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Read-only diagnostics and the Debug Overlay. The overlay asks the library for geometry only while "show debug geometry" is on;
with the switch off the draw handler returns before touching the library."""
import json
import math

import bpy
import numpy as np

from . import bridge as b, preview as pv, sampling as sp

BLUE, GREEN, YELLOW, ORANGE = (0.25, 0.45, 1.0, 1.0), (0.2, 0.85, 0.35, 1.0), (1.0, 0.9, 0.1, 1.0), (1.0, 0.5, 0.05, 1.0)
PURPLE, RED, GREY, CYAN, HOT = (0.7, 0.2, 0.95, 1.0), (1.0, 0.15, 0.1, 1.0), (0.6, 0.6, 0.6, 1.0), (0.1, 0.9, 0.9, 1.0), (1.0, 0.0, 0.5, 1.0)
ZONE_COLOR = {1: BLUE, 2: GREEN, 4: YELLOW, 8: ORANGE}  # HEAD, TORSO_LEG, UPPER_ARM, FOREARM_HAND
_O = {}
RING = 12


def zone_color(mask):
    return next((ZONE_COLOR[1 << k] for k in range(4) if mask >> k & 1), GREY)


def _ring(c, u, v, r):
    pts = [tuple(c[i] + r * (math.cos(2 * math.pi * k / RING) * u[i] + math.sin(2 * math.pi * k / RING) * v[i]) for i in range(3)) for k in range(RING)]
    return [q for k in range(RING) for q in (pts[k], pts[(k + 1) % RING])]


def capsule_lines(a, bb, r):
    """Wireframe of a capsule (a sphere when a == bb) as a flat list of line-segment end points."""
    axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
    out = []
    for c in (a, bb) if tuple(a) != tuple(bb) else (a,):
        out += _ring(c, axes[0], axes[1], r) + _ring(c, axes[1], axes[2], r) + _ring(c, axes[0], axes[2], r)
    d = [bb[i] - a[i] for i in range(3)]
    n = math.sqrt(sum(x * x for x in d))
    if n > 1e-9:
        d = [x / n for x in d]
        u = (1, 0, 0) if abs(d[0]) < 0.9 else (0, 1, 0)
        u = [u[i] - d[i] * sum(u[j] * d[j] for j in range(3)) for i in range(3)]
        un = math.sqrt(sum(x * x for x in u))
        u = [x / un for x in u]
        v = [d[1] * u[2] - d[2] * u[1], d[2] * u[0] - d[0] * u[2], d[0] * u[1] - d[1] * u[0]]
        for s in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            off = [r * (s[0] * u[i] + s[1] * v[i]) for i in range(3)]
            out += [tuple(a[i] + off[i] for i in range(3)), tuple(bb[i] + off[i] for i in range(3))]
    return out


def static_layers(lib, model):
    """Colliders (4-zone colours), tightened colliders and push-out arrows of a built model: [(kind, colour, vertices)]."""
    ctx, sk = model.ctx, model.sk
    layers = []
    cols = lib.rows("get_diag_colliders", b.DiagCollider, ctx)
    for c in cols:
        layers.append(("lines", zone_color(c.zone_layer_mask), capsule_lines(tuple(c.point_a), tuple(c.point_b), c.effective_radius)))
    for a in lib.rows("get_diag_collider_adjusts", b.DiagAdjust, ctx):
        if a.filter_status in (3, 4) and a.tightened_radius < a.fit_radius - 1e-7 and a.collider_index < len(cols):
            c = cols[a.collider_index]
            layers.append(("lines", CYAN, capsule_lines(tuple(c.point_a), tuple(c.point_b), a.tightened_radius)))
    arrows, hot = [], []
    for r in lib.rows("get_diag_pushouts", b.DiagPushout, ctx):
        if not r.flags & 0b10 or r.bone_index < 0:
            continue
        p0 = tuple(float(x) for x in sk.head[r.bone_index])
        seg = (p0, tuple(p0[i] + r.pushout_delta[i] for i in range(3)))
        (hot if r.flags & 0b100100 else arrows).extend(seg)  # CAP_CLAMPED / PARTIAL_NODE_EXCLUDED are highlighted
    layers += [("lines", PURPLE, arrows), ("lines", HOT, hot)]
    return [x for x in layers if x[2]]


def cloth_layers(lib, sess):
    """Level-1 virtual subdivision mesh of every sheet: grey edges, red virtual particles, yellow collider contacts."""
    layers = []
    for s in range(sess.info.sheet_count):
        n_p, n_e = b.U(0), b.U(0)
        lib.session_get_cloth_debug_mesh(sess.sess, s, None, 0, b.by(n_p), None, 0, b.by(n_e))
        ps, es = (b.DebugParticle * n_p.value)(), (b.DebugEdge * n_e.value)()
        lib.session_get_cloth_debug_mesh(sess.sess, s, ps, n_p.value, b.by(n_p), es, n_e.value, b.by(n_e))
        pos = [tuple(q.pos) for q in ps]
        layers.append(("lines", GREY, [pos[e.particle_a] if k == 0 else pos[e.particle_b] for e in es for k in (0, 1)]))
        layers.append(("points", RED, [pos[i] for i, q in enumerate(ps) if q.flags & 1]))
        layers.append(("points", YELLOW, [pos[i] for i, q in enumerate(ps) if q.flags & 4]))
    return [x for x in layers if x[2]]


def _paint(layers):
    import gpu
    from gpu_extras.batch import batch_for_shader
    sh = gpu.shader.from_builtin("UNIFORM_COLOR")
    for kind, col, verts in layers:
        batch = batch_for_shader(sh, "LINES" if kind == "lines" else "POINTS", {"pos": verts})
        sh.bind()
        sh.uniform_float("color", col)
        batch.draw(sh)


def _draw():
    sc = getattr(bpy.context, "scene", None)
    p = getattr(sc, "miyura", None)
    if p is None or not p.show_debug or not _O.get("on"):
        return  # switch off: no library call at all
    layers = list(_O["static"])
    live = pv._S.get("sess") if pv.is_active() else _O["sess"]
    layers += cloth_layers(_O["lib"], live)
    layers += ext_layers(_O["lib"], live, _O["model"], _O.get("report") or {})
    _paint(layers)


def enable_overlay(cb, p):
    """Build a private model + session for the armature and register the draw handler (called when the switch is turned on)."""
    disable_overlay()
    lib = b.load_lib(p.dll_path)
    model = sp.make_model(lib, cb.object, p)
    try:
        sess = sp.Session(lib, model, p)
        sess.step(sp.step_options(p, 0, 1.0 / 24.0, True), _rest_world(sess, cb.object))
    except Exception:
        model.close()
        raise
    _O.update(on=True, lib=lib, model=model, sess=sess, static=static_layers(lib, model), report=report_json(lib, model, 0x20))
    sv3 = getattr(bpy.types, "SpaceView3D", None)
    if sv3 is not None and hasattr(sv3, "draw_handler_add"):
        _O["handle"] = sv3.draw_handler_add(_draw, (), "WINDOW", "POST_VIEW")
    return len(_O["static"])


def _rest_world(sess, arm):
    sp.sample_pose(arm, sess.pose, sp.world_matrix(arm), sess.world)
    return sess.world


def disable_overlay():
    if not _O:
        return
    sv3 = getattr(bpy.types, "SpaceView3D", None)
    if _O.get("handle") is not None and sv3 is not None:
        sv3.draw_handler_remove(_O["handle"], "WINDOW")
    if _O.get("sess"):
        _O["sess"].close()
        _O["model"].close()
    _O.clear()


def overlay_active():
    return bool(_O.get("on"))


RUN_MODES = {0: "REFERENCE", 1: "FAST"}  # core MIYURA_RUN_MODE_*
SOLVER = ("头发", "丝带", "挂件", "闭环布片", "开口布片")
RETREAT = ("—", "行不齐", "列太少", "外扩", "单列切口", "布片上限", "布片关闭", "用户")
SOURCE = ("蒙皮拟合", "骨骼拟合", "宿主", "PMX", "VRM", "世界", "资产")
SOURCE_KEYS = ("skin_fit", "bone_fit", "host", "pmx", "vrm", "world", "asset")
MODE_TEXT = {0: "自动", 1: "关", 2: "开"}


def report_json(lib, model, sections=0x3F):
    if not lib.has("get_build_report"):
        return {}
    try:
        return json.loads(lib.text("get_build_report", model.ctx, sections))
    except (b.RigError, ValueError):
        return {}


def chain_status(lib, model):
    """Build result of every discovered chain (A3): [(root, ChainBuildInfo)]."""
    if not lib.has("get_chain_build_info"):
        return []
    out = []
    for i, ci in enumerate(model.chains):
        out.append((model.sk.names[ci.root_bone], lib.struct("get_chain_build_info", b.ChainBuildInfo, model.ctx, i)))
    return out


def _preset(lib, ctx, i):
    return lib.text("get_preset_name", ctx, i) if i >= 0 else "—"


def detection_text(p, rep):
    """How chains and colliders were found (A11)."""
    mode = "PMX 刚体" if getattr(p, "use_pmx", False) else ("纯拓扑" if getattr(p, "strip_names", False) else "命名规则")
    if getattr(p, "use_vrm", False) and str(getattr(p, "vrm_path", "")).strip():
        mode += " + VRM 弹簧骨"
    counts = (rep.get("sources") or {}).get("counts") or {}
    src = " · ".join(f"{SOURCE[k]} {counts[key]}" for k, key in enumerate(SOURCE_KEYS) if counts.get(key))
    return f"识别：{mode}；碰撞体来源：{src or '无'}"


def details(lib, model, p):
    """Diagnostic table (A1): detection and sources, per-chain status, overrides read back, warnings, extensions, unresolved
    declarations. Returns (lines, report dict)."""
    ctx, sk = model.ctx, model.sk
    rep = report_json(lib, model)
    c = model.counts
    lines = [f"链 {c.chain_count} · 布片 {c.sheet_count} · 碰撞体 {c.collider_count} · 跳过 {c.skipped_chain_count} · 输出骨 {c.output_bone_count}",
             detection_text(p, rep)]
    for root, bi in chain_status(lib, model):
        req, eff = _preset(lib, ctx, bi.requested_preset), _preset(lib, ctx, bi.effective_preset)
        sol = SOLVER[bi.effective_solver] if bi.effective_preset >= 0 and bi.effective_solver < len(SOLVER) else "—"
        src = "+".join(SOURCE[k] for k in range(7) if bi.collider_sources >> k & 1) or "无"
        ref = sk.names[bi.x5_reference_bone] if 0 <= bi.x5_reference_bone < len(sk.names) else "—"
        grp = f" 组 {bi.group_id} 列 {bi.group_column}" if bi.group_id >= 0 else ""
        ret = f" 退链 {RETREAT[bi.retreat_reason]}" if 0 < bi.retreat_reason < len(RETREAT) else ""
        lines.append(f"链 {root}：请求 {req} → 生效 {eff}（{sol}）{ret}{grp} · 来源 {src} · 分区 {_zone_mask(bi.effective_layer_mask)} · 参考骨 {ref}")
    if lib.has("get_collider_overrides"):
        for o in lib.rows("get_collider_overrides", b.ColliderOverride, ctx):
            what = "关闭" if o.flags & 1 else "+".join(t for bit, t in ((2, f"半径 {o.radius:.4f}"), (4, f"余量 {o.margin:.4f}")) if o.flags & bit)
            lines.append(f"覆盖 {sk.names[o.bone_a]}{' → ' + sk.names[o.bone_b] if o.bone_b >= 0 else ''} 分区 {_zone_mask(o.zone_layer_mask)}：{what}")
    seen = {}
    for x in (rep.get("selection") or {}).get("chains") or []:  # changed settings of cloth that runs as chains
        if x.get("retreat_carried") or x.get("retreat_ignored"):
            key = (x["requested_preset"], x["effective_preset"], ", ".join(x["retreat_carried"]), ", ".join(x["retreat_ignored"]))
            seen[key] = seen.get(key, 0) + 1
    for (req, eff, got, lost), n in seen.items():
        lines.append(f"退链预设 {req} → {eff}（{n} 条）：带到链上 {got or '无'} · 链上没有对应 {lost or '无'}")
    for w in rep.get("warnings") or []:
        lines.append("告警 " + json.dumps(w, ensure_ascii=False))
    lines += extension_lines(lib, model, rep)
    lines += [f"未找到 {t}" for t in sp.DECL_WARN]
    return lines, rep


def _zone_mask(mask):
    names = ("头", "躯干腿", "上臂", "前臂手")
    return "+".join(names[k] for k in range(4) if mask >> k & 1) or "无"


def extension_lines(lib, model, rep):
    """Extension area readback: requested / effective mode and what the automatic configuration did."""
    out = []
    if not lib.has("get_extension_mode"):
        return out
    roots = [model.sk.names[ci.root_bone] for ci in model.chains]
    root = lambda i: roots[i] if 0 <= i < len(roots) else str(i)  # noqa: E731
    for e in b.extensions(lib):
        req, eff = b.U(0), b.U(0)
        lib.get_extension_mode(model.ctx, e["id"], b.by(req), b.by(eff))
        out.append(f"扩展 {e['key']}：请求 {MODE_TEXT.get(req.value, req.value)} · 生效 {'是' if eff.value else '否'} · 规则 v{e['rule_version']}")
    ext = rep.get("extensions") or {}
    src = {"declared": "声明", "auto": "自动", "joint": "关节"}
    for l in ext.get("x2_links") or []:
        out.append(f"X2 {root(l.get('chain_a', -1))} ↔ {root(l.get('chain_b', -1))} 深度 {l.get('first_depth')} 对数 {l.get('pair_count')}"
                   f"（{src.get(l.get('source'), l.get('source'))}）")
    for x in ext.get("x5_chains") or []:
        ref = x.get("reference_bone", -1)
        ref = model.sk.names[ref] if isinstance(ref, int) and 0 <= ref < len(model.sk.names) else "—"
        out.append(f"X5 {root(x.get('chain', -1))} 策略 {x.get('policy')} 阈值 {x.get('thr_t')}/{x.get('thr_r')} 渐入 {x.get('fade_frames')} 帧 参考骨 {ref}")
    for x in ext.get("x9_chains") or []:
        out.append(f"X9 {root(x.get('chain', -1))} 组 0x{int(x.get('group_mask', 0)):x} 碰 0x{int(x.get('collide_mask', 0)):x}")
    for x in ext.get("x9_degraded") or []:
        out.append("X9 降级 " + json.dumps(x, ensure_ascii=False))
    for x in ext.get("x12_proxies") or []:
        out.append(f"X12 {root(x.get('chain', -1))} 延长 {x.get('ext_length')} 半径 {x.get('radius')}")
    return out


def ext_layers(lib, sess, model, rep):
    """Overlay of the extensions on a live session: X2 links (yellow), X9 pairs (purple), X12 proxies (red points)."""
    if not lib.has("session_get_chain_nodes"):
        return []
    nodes = {}

    def chain_nodes(i):
        if i not in nodes:
            n = b.U(0)
            try:
                lib.session_get_chain_nodes(sess.sess, i, None, 0, b.by(n), ok=(b.OK, b.ERR_BUFFER_TOO_SMALL))
                buf = (b.F * (3 * n.value))()
                lib.session_get_chain_nodes(sess.sess, i, buf, n.value, b.by(n))
                nodes[i] = [tuple(buf[3 * k:3 * k + 3]) for k in range(n.value)]
            except b.RigError:
                nodes[i] = []
        return nodes[i]
    ext = rep.get("extensions") or {}
    x2 = []
    for l in ext.get("x2_links") or []:
        a, c = chain_nodes(int(l.get("chain_a", -1))), chain_nodes(int(l.get("chain_b", -1)))
        for d in range(int(l.get("first_depth", 1)), int(l.get("first_depth", 1)) + int(l.get("pair_count", 0))):
            if d < len(a) and d < len(c):
                x2 += [a[d], c[d]]
    x9, chains = [], ext.get("x9_chains") or []
    for i, u in enumerate(chains):
        for v in chains[i + 1:]:
            if int(u.get("group_mask", 0)) & int(v.get("collide_mask", 0)) or int(v.get("group_mask", 0)) & int(u.get("collide_mask", 0)):
                a, c = chain_nodes(int(u.get("chain", -1))), chain_nodes(int(v.get("chain", -1)))
                if a and c:
                    x9 += [a[len(a) // 2], c[len(c) // 2]]
    x12 = []
    for x in ext.get("x12_proxies") or []:
        a = chain_nodes(int(x.get("chain", -1)))
        if len(a) >= 2:
            p1, p0 = np.asarray(a[-1]), np.asarray(a[-2])
            d = p1 - p0
            n = float(np.linalg.norm(d))
            if n > 1e-9:
                x12.append(tuple(p1 + d / n * float(x.get("ext_length", 0.0))))
    return [x for x in (("lines", YELLOW, x2), ("lines", PURPLE, x9), ("points", RED, x12)) if x[2]]


def identity(lib, sess):
    """Profile, run mode, enabled extensions and the T / C / P digests of a session (None on a library without them)."""
    if not (lib.has("session_query_identity") and lib.has("session_query_digests") and lib.has("session_get_extensions")):
        return None
    ii, dg = b.new(b.InstanceIdentity), b.new(b.DigestSet)
    lib.session_query_identity(sess.sess, b.by(ii))
    lib.session_query_digests(sess.sess, b.by(dg))
    keys = {e["id"]: e["key"] for e in b.extensions(lib)}
    ext = [keys.get(i, str(i)) for i in lib.u32s("session_get_extensions", sess.sess)]
    hx = lambda a: bytes(a).hex()[:8]  # noqa: E731  (short form for the panel; the report carries the full digests)
    return {"profile": ii.profile_version, "mode": RUN_MODES.get(ii.run_mode, str(ii.run_mode)), "extensions": ext,
            "topology": hx(dg.topology), "config": hx(dg.config), "params": hx(dg.params)}


def report(lib, model):
    """Counts and push-out / filter summary of a built model (what the panel prints after "analyse")."""
    c = model.counts
    pushes = lib.rows("get_diag_pushouts", b.DiagPushout, model.ctx)
    adj = lib.rows("get_diag_collider_adjusts", b.DiagAdjust, model.ctx)
    return {"chains": c.chain_count, "sheets": c.sheet_count, "colliders": c.collider_count, "skipped": c.skipped_chain_count,
            "pushed": sum(1 for r in pushes if r.flags & 2), "clamped": sum(1 for r in pushes if r.flags & 4),
            "tightened": sum(1 for a in adj if a.filter_status == 3), "excluded": sum(1 for a in adj if a.filter_status == 4),
            "buried": sum(1 for r in pushes if r.flags & 16)}
