# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Miyura diagnostics for Rig ABI 2.0 / Core ABI 2.0 (v0.1.2).

Modes
  --self-test                     No Blender needed: checks the ctypes layouts, the stats parser and a full geometry dump of a
                                  synthetic character through the real miyura.dll; exit code 0 on success.
  --dump-geom out.json            Writes the read-only diagnostic geometry (4-zone colliders, push-out rows, collider adjust table,
                                  level-1 cloth debug meshes) of the scene or, with --synthetic, of the synthetic character.
                                  One record per line, at most 6 decimals. [--frames 1,24] picks the cloth-mesh frames (scene frame numbers; step indices with --synthetic).
  --out diag.csv                  Per-frame core statistics of the scene (inside Blender; needs the enabled Miyura add-on).
Session options: --linear-inertia F --angular-inertia F --warmup N --max-dt S
Usage inside Blender:  blender --background scene.blend --python tools/miyura_diag_dump.py -- --dump-geom geom.json
"""
import argparse
import csv
import ctypes as ct
import json
import math
import os
import re
import struct
import sys
import types

STATS_BYTES = 192  # core MiyuraFrameStats
ABI_MAJOR = 2
SCHEMA = "miyura.diag/2"
HIT_NAMES = ["collider_point", "collider_swept", "barrier", "ground", "angle_limit", "speed_cap", "root_exit", "sheet_guard"]
U, I, F, D, Q, Z, P, S = ct.c_uint32, ct.c_int32, ct.c_float, ct.c_double, ct.c_int64, ct.c_size_t, ct.c_void_p, ct.c_char_p
by = ct.byref


def _struct(name, *fields):
    return type(name, (ct.Structure,), {"_fields_": list(fields)})


DiagCollider = _struct("DiagCollider", ("struct_size", U), ("collider_index", U), ("bone_a", I), ("bone_b", I), ("zone_layer_mask", U),
                       ("source_kind", U), ("point_a", F * 3), ("point_b", F * 3), ("fit_radius", F), ("effective_radius", F),
                       ("inflation_margin", F), ("flags", U))
DiagPushout = _struct("DiagPushout", ("struct_size", U), ("body_kind", U), ("body_index", U), ("node_index", U), ("bone_index", I),
                      ("flags", U), ("pushout_delta", F * 3), ("raw_penetration_m", F), ("cap_limit_m", F), ("primary_collider_index", I))
DiagAdjust = _struct("DiagAdjust", ("struct_size", U), ("body_kind", U), ("body_index", U), ("collider_index", U), ("zone_layer_mask", U),
                     ("body_layer_mask", U), ("filter_status", U), ("min_node_index", U), ("fit_radius", F), ("tightened_radius", F),
                     ("node_exclude_mask", ct.c_uint64))
DebugParticle = _struct("DebugParticle", ("struct_size", U), ("flags", U), ("grid_col", ct.c_uint16), ("grid_row", ct.c_uint16),
                        ("pos", F * 3), ("inv_mass", F), ("reserved0", U))
DebugEdge = _struct("DebugEdge", ("struct_size", U), ("particle_a", U), ("particle_b", U), ("edge_kind", ct.c_uint16), ("flags", ct.c_uint16))
ChainInfo = _struct("ChainInfo", ("struct_size", U), ("root_bone", U), ("bone_count", U), ("node_count", U), ("anchor_bone", I),
                    ("parent_chain", I), ("preset_index", I), ("solver_kind", U), ("skip_reason", U), ("flags", U),
                    ("collision_layer_mask", U), ("sheet_index", I), ("sheet_column", I), ("reserved0", U * 3))
LAYOUTS = {ChainInfo: 64, DiagCollider: 64, DiagPushout: 48, DiagAdjust: 48, DebugParticle: 32, DebugEdge: 16}


def check_layouts():
    for cls, size in LAYOUTS.items():
        assert ct.sizeof(cls) == size, f"{cls.__name__}: {ct.sizeof(cls)} != {size}"
    assert ct.alignment(DiagAdjust) == 8


def parse_stats(raw):
    """Core ABI 2.0 MiyuraFrameStats (192 bytes)."""
    if len(raw) != STATS_BYTES:
        raise ValueError(f"MiyuraFrameStats must be {STATS_BYTES} bytes, got {len(raw)}")
    size, body, kind, substeps, total, sat = struct.unpack_from("<IiIIQI", raw, 0)
    hits = struct.unpack_from("<8I", raw, 28)
    res_mask = struct.unpack_from("<I", raw, 60)[0]
    max_res = struct.unpack_from("<8f", raw, 64)
    viol = struct.unpack_from("<8I", raw, 96)
    dt_in, dt_clamped, dt_dropped, dt_dropped_total = struct.unpack_from("<4f", raw, 128)
    nodes, particles, colliders, conflicts = struct.unpack_from("<4I", raw, 144)
    return dict(struct_size=size, body_index=body, body_kind=kind, substeps=substeps, total_steps=total, saturation_mask=sat, hits=hits,
                residual_mask=res_mask, max_residual=max_res, viol_count=viol, dt_input=dt_in, dt_clamped=dt_clamped, dt_dropped=dt_dropped,
                dt_dropped_total=dt_dropped_total, active_chain_nodes=nodes, active_sheet_particles=particles, active_colliders=colliders,
                conflict_count=conflicts)


# ---------------------------------------------------------------- compact JSON
def num(x):
    x = float(x)
    if not math.isfinite(x):
        raise ValueError("non-finite number in the dump")
    s = f"{x:.6f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def vec(v):
    return "[" + ",".join(num(x) for x in v) + "]"


def rec(**kw):
    return "{" + ",".join(f'"{k}":{vec(v) if isinstance(v, (list, tuple)) else (json.dumps(v) if isinstance(v, str) else num(v))}' for k, v in kw.items()) + "}"


def block(rows, indent):
    pad = " " * indent
    return "[]" if not rows else "[\n" + ",\n".join(pad + "  " + r for r in rows) + "\n" + pad + "]"


def dumps(doc):
    sheets = []
    for s in doc["sheets"]:
        sheets.append('{\n      "sheet":' + str(s["sheet"]) + ',"frame":' + str(s["frame"]) + ',\n      "particles": ' + block(s["particles"], 6)
                      + ',\n      "edges": ' + block(s["edges"], 6) + "\n    }")
    parts = [f'  "schema": "{SCHEMA}"', f'  "frames": {vec(doc["frames"])}', f'  "colliders": {block(doc["colliders"], 2)}',
             f'  "pushouts": {block(doc["pushouts"], 2)}', f'  "collider_adjusts": {block(doc["collider_adjusts"], 2)}',
             f'  "sheets": {block(sheets, 2)}']
    return "{\n" + ",\n".join(parts) + "\n}\n"


# ---------------------------------------------------------------- geometry collection (works with any `lib` offering rows / debug_mesh)
def collect(lib, ctx, sess, frames_meshes):
    """frames_meshes: [(frame, [(sheet, particles, edges)])] already read from the session."""
    doc = {"frames": [f for f, _ in frames_meshes]}
    doc["colliders"] = [rec(index=c.collider_index, bone_a=c.bone_a, bone_b=c.bone_b, zone=c.zone_layer_mask, source=c.source_kind,
                            a=list(c.point_a), b=list(c.point_b), fit_radius=c.fit_radius, radius=c.effective_radius,
                            margin=c.inflation_margin, flags=c.flags) for c in lib.rows("get_diag_colliders", DiagCollider, ctx)]
    doc["pushouts"] = [rec(body_kind=r.body_kind, body=r.body_index, node=r.node_index, bone=r.bone_index, flags=r.flags,
                           delta=list(r.pushout_delta), raw_penetration=r.raw_penetration_m, cap=r.cap_limit_m,
                           collider=r.primary_collider_index) for r in lib.rows("get_diag_pushouts", DiagPushout, ctx)]
    doc["collider_adjusts"] = [rec(body_kind=a.body_kind, body=a.body_index, collider=a.collider_index, zone=a.zone_layer_mask,
                                   body_mask=a.body_layer_mask, status=a.filter_status, min_node=a.min_node_index, fit_radius=a.fit_radius,
                                   tightened_radius=a.tightened_radius, exclude_mask=a.node_exclude_mask)
                               for a in lib.rows("get_diag_collider_adjusts", DiagAdjust, ctx)]
    doc["sheets"] = []
    for frame, meshes in frames_meshes:
        for sheet, ps, es in meshes:
            doc["sheets"].append({"sheet": sheet, "frame": frame,
                                  "particles": [rec(col=q.grid_col, row=q.grid_row, pos=list(q.pos), flags=q.flags) for q in ps],
                                  "edges": [rec(a=e.particle_a, b=e.particle_b, kind=e.edge_kind, flags=e.flags) for e in es]})
    return doc


def validate_dump(text):
    """Offline schema check of a --dump-geom file: well-formed JSON, fixed key order, one record per line, short numbers."""
    doc = json.loads(text)
    keys = ["schema", "frames", "colliders", "pushouts", "collider_adjusts", "sheets"]
    assert list(doc) == keys, f"top-level keys {list(doc)}"
    assert doc["schema"] == SCHEMA and isinstance(doc["frames"], list)
    need = {"colliders": {"index", "bone_a", "bone_b", "zone", "source", "a", "b", "fit_radius", "radius", "margin", "flags"},
            "pushouts": {"body_kind", "body", "node", "bone", "flags", "delta", "raw_penetration", "cap", "collider"},
            "collider_adjusts": {"body_kind", "body", "collider", "zone", "body_mask", "status", "min_node", "fit_radius", "tightened_radius", "exclude_mask"}}
    for k, fields in need.items():
        for r in doc[k]:
            assert set(r) == fields, f"{k}: fields {set(r) ^ fields}"
    for s in doc["sheets"]:
        assert set(s) == {"sheet", "frame", "particles", "edges"}
        assert all(set(p) == {"col", "row", "pos", "flags"} for p in s["particles"])
        assert all(set(e) == {"a", "b", "kind", "flags"} for e in s["edges"])
    n_records = len(doc["colliders"]) + len(doc["pushouts"]) + len(doc["collider_adjusts"]) + sum(len(s["particles"]) + len(s["edges"]) for s in doc["sheets"])
    lines = [ln for ln in text.splitlines() if ln.lstrip().startswith("{") and ln.rstrip(",").rstrip().endswith("}") and '"sheet"' not in ln]
    assert len(lines) >= n_records, f"records are not one per line ({len(lines)} lines for {n_records} records)"
    import re
    assert not re.search(r"\d\.\d{7,}", text), "numbers carry more than 6 decimals"
    assert "\r" not in text and text.endswith("}\n") and not text.startswith("﻿")
    return doc


# ---------------------------------------------------------------- raw library access
def default_dll():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    for c in [os.environ.get("MIYURA_RIG_DLL"), os.environ.get("MIYURA_DLL"), os.path.join(root, "build", "msvc", "Release", "miyura.dll"),
              os.path.join(root, "build", "clang", "miyura.dll")]:
        if c and os.path.isfile(c):
            return os.path.abspath(c)
    raise FileNotFoundError("miyura.dll not found: pass --dll or build the project first")


class RigError(RuntimeError):
    pass


class RawLib:
    """Minimal ctypes access to the Rig DLL; every call raises RigError on a non-zero status."""

    def __init__(self, path):
        self.dll = ct.CDLL(path)
        ver = (ct.c_uint32 * 8)()
        ver[0] = 32
        f = self.dll.miyura_rig_query_version
        f.restype, f.argtypes = I, [P]
        if f(by(ver)) != 0 or ver[1] != ABI_MAJOR:
            raise RigError(f"miyura.dll speaks Rig ABI {ver[1]}.{ver[2]}, this tool needs {ABI_MAJOR}.x")
        self.version = tuple(ver[1:4])

    def call(self, name, *args, with_err=False, ok=(0,)):
        f = getattr(self.dll, "miyura_rig_" + name)
        f.restype, f.argtypes = I, [P] * len(args) if not with_err else [P] * (len(args) + 1)
        err = (ct.c_uint8 * 256)()
        ct.cast(err, ct.POINTER(ct.c_uint32))[0] = 256
        st = f(*args, by(err)) if with_err else f(*args)
        if st not in ok:
            raise RigError(f"{name}: status {st}: {bytes(err[40:200]).split(bytes(1))[0].decode('utf-8', 'replace')}")
        return st

    def rows(self, name, cls, ctx):
        n = U(0)
        self.call(name, ctx, None, 0, by(n))
        out = (cls * n.value)()
        if n.value:
            self.call(name, ctx, out, n.value, by(n))
        return list(out)

    def text(self, name, *a):
        n = Z(0)
        self.call(name, *a, None, 0, by(n), ok=(0, 8))
        buf = ct.create_string_buffer(n.value + 1)
        self.call(name, *a, buf, len(buf), by(n))
        return buf.value.decode("utf-8")

    def u32s(self, name, *a):
        n = Z(0)
        self.call(name, *a, None, 0, by(n), ok=(0, 8))
        out = (U * n.value)()
        if n.value:
            self.call(name, *a, out, n.value, by(n))
        return list(out)

    def debug_mesh(self, sess, sheet):
        n_p, n_e = U(0), U(0)
        self.call("session_get_cloth_debug_mesh", sess, sheet, None, 0, by(n_p), None, 0, by(n_e))
        ps, es = (DebugParticle * n_p.value)(), (DebugEdge * n_e.value)()
        self.call("session_get_cloth_debug_mesh", sess, sheet, ps, n_p.value, by(n_p), es, n_e.value, by(n_e))
        return list(ps), list(es)


# ---------------------------------------------------------------- synthetic character (same layout as the rig tests)
class Synth:
    def __init__(self):
        self.names, self.parent, self.head, self.tail, self.skin = [], [], [], [], []  # skin: (pos, bone)

    def add(self, name, parent, h, t):
        self.names.append(name), self.parent.append(parent), self.head.append(tuple(h)), self.tail.append(tuple(t))
        return len(self.names) - 1

    def ring(self, bone, r, rings=3, per=12):
        h, t = self.head[bone], self.tail[bone]
        for a in range(rings):
            u = (a + 0.5) / rings
            for k in range(per):
                ang = 2 * math.pi * k / per
                self.skin.append(((h[0] + u * (t[0] - h[0]) + r * math.cos(ang), h[1] + u * (t[1] - h[1]), h[2] + u * (t[2] - h[2]) + r * math.sin(ang)), bone))

    def chain(self, prefix, parent, root, n, length, direction=(0, -1, 0), weightless=False):
        # each bone carries a thin ring of 4 skin vertices (the strand's own mesh); weightless chains carry none
        h, par = list(root), parent
        for i in range(n):
            t = [h[k] + direction[k] * length for k in range(3)]
            par = self.add(f"{prefix}_{i:02d}", par, h, t)
            if not weightless:
                self.ring(par, 0.005, 1, 4)
            h = t
        return par


def make_synthetic(helpers=0, skirt_r=0.17):
    s = Synth()
    hips = s.add("hips", -1, (0, .95, 0), (0, 1.05, 0))
    spine = s.add("spine", hips, (0, 1.05, 0), (0, 1.2, 0))
    chest = s.add("chest", spine, (0, 1.2, 0), (0, 1.35, 0))
    upper = s.add("upper_chest", chest, (0, 1.35, 0), (0, 1.5, 0))
    neck = s.add("neck", upper, (0, 1.5, 0), (0, 1.58, 0))
    head = s.add("head", neck, (0, 1.58, 0), (0, 1.76, 0))
    for b_, r in zip((hips, spine, chest, upper, neck, head), (.13, .12, .14, .14, .05, .09)):
        s.ring(b_, r)
    for sgn in (-1, 1):
        side, x = ("R", "L")[sgn > 0], 0.09 * sgn
        ul = s.add(f"upper_leg_{side}", hips, (x, .92, 0), (x, .5, 0))
        ll = s.add(f"lower_leg_{side}", ul, (x, .5, 0), (x, .1, 0))
        ft = s.add(f"foot_{side}", ll, (x, .1, 0), (x, .03, .12))
        s.add(f"toes_{side}", ft, (x, .03, .12), (x, .02, .18))
        for b_, r in ((ul, .07), (ll, .05), (ft, .04)):
            s.ring(b_, r)
        sh = s.add(f"shoulder_{side}", upper, (.05 * sgn, 1.44, 0), (.15 * sgn, 1.44, 0))
        ua = s.add(f"upper_arm_{side}", sh, (.15 * sgn, 1.44, 0), (.4 * sgn, 1.44, 0))
        la = s.add(f"lower_arm_{side}", ua, (.4 * sgn, 1.44, 0), (.65 * sgn, 1.44, 0))
        hd = s.add(f"hand_{side}", la, (.65 * sgn, 1.44, 0), (.73 * sgn, 1.44, 0))
        for f in range(3):
            z, fx = .02 * (f - 1), .73 * sgn
            f0 = s.add(f"finger{f}_a_{side}", hd, (fx, 1.44, z), (fx + .03 * sgn, 1.44, z))
            s.add(f"finger{f}_b_{side}", f0, (fx + .03 * sgn, 1.44, z), (fx + .06 * sgn, 1.44, z))
        for b_, r in ((ua, .04), (la, .035), (hd, .03)):
            s.ring(b_, r)
    for sgn, nm in ((-1, "twintail_R"), (1, "twintail_L")):
        s.chain(nm, head, (.12 * sgn, 1.68, -.02), 9, .05)
    for sgn, nm in ((-1, "ribbon_R"), (1, "ribbon_L")):
        s.chain(nm, chest, (.09 * sgn, 1.32, .13), 5, .05)
    for c in range(12):
        a = 2 * math.pi * c / 12
        s.chain(f"skirt_{c}", hips, (skirt_r * math.cos(a), .92, skirt_r * math.sin(a)), 5, .09)
    for k in range(helpers):  # unrelated helper bones: no skin, no chain, no collider
        s.add(f"helper_{k}", hips, (0.0, 0.3 + .01 * k, 0.5), (0.0, 0.31 + .01 * k, 0.5))
    return s


def load_synthetic_skeleton(lib, ctx, s):
    """Host convention (Y-up, column-major float32) and the synthetic skeleton. Returns (rest, buffers to keep alive)."""
    n = len(s.names)
    hc = (ct.c_uint8 * 136)()
    struct.pack_into("<8I9ddddd", hc, 0, 136, 0, 0, 0, 2, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0, 1, 1.0, 0, 0, 0)
    lib.call("set_host_convention", ctx, by(hc), with_err=True)
    rest = (F * (n * 16))()
    for i in range(n):
        h = s.head[i]
        for k, v in enumerate((1, 0, 0, h[0], 0, 1, 0, h[1], 0, 0, 1, h[2], 0, 0, 0, 1)):
            rest[i * 16 + k] = v
    head, tail = (F * (n * 3))(*[c for h in s.head for c in h]), (F * (n * 3))(*[c for t in s.tail for c in t])
    entries = (ct.c_uint8 * (24 * n))()
    keep = [nm.encode() for nm in s.names]
    ptrs = [ct.create_string_buffer(k) for k in keep]
    for i in range(n):
        struct.pack_into("<QQiI", entries, 24 * i, ct.addressof(ptrs[i]), len(keep[i]), s.parent[i], 0)
    sd = (ct.c_uint8 * 40)()
    struct.pack_into("<IIQQQQ", sd, 0, 40, n, ct.addressof(entries), ct.addressof(rest), ct.addressof(head), ct.addressof(tail))
    lib.call("load_skeleton", ctx, by(sd), with_err=True)
    return rest, (head, tail, entries, ptrs)


def build_synthetic(lib, root_dir, helpers=0):
    """Context + session for the synthetic character. Returns (ctx, sess, skeleton, rest world matrices column-major flat)."""
    s = make_synthetic(helpers)
    ctx = P()
    lib.call("create", by(ctx))
    for kind, fn in (("naming_rules.json", "load_rules"), ("default_presets.json", "load_presets")):
        with open(os.path.join(root_dir, "rig", "presets", kind), "rb") as f:
            data = f.read()
        lib.call(fn, ctx, data, len(data), with_err=True)
    rest, sk_keep = load_synthetic_skeleton(lib, ctx, s)
    nv = len(s.skin)
    pos, off = (F * (nv * 3))(*[c for p_, _ in s.skin for c in p_]), (U * (nv + 1))(*range(nv + 1))
    bones, wts = (U * nv)(*[b_ for _, b_ in s.skin]), (F * nv)(*[1.0] * nv)
    sk = (ct.c_uint8 * 40)()
    struct.pack_into("<IIQQQQ", sk, 0, 40, nv, ct.addressof(pos), ct.addressof(off), ct.addressof(bones), ct.addressof(wts))
    lib.call("set_skin", ctx, by(sk), with_err=True)
    lib.call("discover_chains", ctx, 0, with_err=True)
    bo = (U * 4)(16, 0, 0, 0)
    lib.call("build_model", ctx, by(bo), with_err=True)
    return ctx, s, rest, (pos, off, bones, wts, sk_keep)


def make_session(lib, ctx, lin=1.0, ang=1.0, warmup=0, max_dt=0.1):
    cfg = (ct.c_uint8 * 48)()
    struct.pack_into("<6I5fI", cfg, 0, 48, 0, 1, 4, 0, int(warmup), 1.0 / 60.0, float(max_dt), 1.0, float(lin), float(ang), 0)
    sess = P()
    lib.call("session_create", ctx, by(cfg), by(sess), with_err=True)
    return sess


def step_options(frame, reset):
    o = (ct.c_uint8 * 88)()
    struct.pack_into("<IIff", o, 0, 88, 1 if reset else 0, 1.0 / 24.0, 1.0)
    struct.pack_into("<dQ", o, 16, frame / 24.0, frame)
    return o


def run_geometry(lib, ctx, sess, n_bones, rest_world, frames, pose_fn=None, step_hook=None):
    """Steps the session through max(frames)+1 frames and reads the cloth mesh at the requested ones."""
    info = (U * 16)()
    info[0] = 64
    lib.call("session_query_info", sess, by(info))
    n_sheets, n_out = info[2], info[6]
    q, p = (F * (n_out * 4))(), (F * (n_out * 3))()
    got = []
    for f in range(max(frames) + 1):
        world = pose_fn(f) if pose_fn else rest_world
        lib.call("session_step_online", sess, world, None, by(step_options(f, f == 0)), q, p, with_err=True)
        if step_hook:
            step_hook(f)
        if f in frames:
            got.append((f, [(s, *lib.debug_mesh(sess, s)) for s in range(n_sheets)]))
    return got


def core_stats(lib, sess, kind=0, body=-1):
    raw = (ct.c_uint8 * STATS_BYTES)()
    lib.call("session_read_core_stats", sess, kind, body, by(raw), STATS_BYTES, with_err=True)
    return parse_stats(bytes(raw))


def dump_synthetic(dll, root_dir, frames, lin=1.0, ang=1.0, warmup=0, max_dt=0.1):
    lib = RawLib(dll)
    ctx, s, rest, keep = build_synthetic(lib, root_dir)
    sess = make_session(lib, ctx, lin, ang, warmup, max_dt)
    try:
        got = run_geometry(lib, ctx, sess, len(s.names), rest, frames)
        doc = collect(lib, ctx, sess, got)
        return dumps(doc), core_stats(lib, sess)
    finally:
        lib.call("session_destroy", sess)
        lib.call("destroy", ctx)
        del keep


# ---------------------------------------------------------------- .miyura: schema subset validator, v2 example checks, v3 round trip
def schema_errors(doc, sch, path="$"):
    """Validator for the JSON-schema subset used by schemas/miyura.asset.v2.schema.json (no third-party package needed)."""
    err = []
    types_ = {"object": dict, "array": list, "string": str, "boolean": bool, "null": type(None)}
    t = sch.get("type")
    if t is not None:
        def is_t(x, name):
            if name == "number":
                return isinstance(x, (int, float)) and not isinstance(x, bool)
            if name == "integer":
                return isinstance(x, int) and not isinstance(x, bool)
            return isinstance(x, types_[name])
        if not any(is_t(doc, n) for n in ([t] if isinstance(t, str) else t)):
            return [f"{path}: type {type(doc).__name__} not in {t}"]
    if "const" in sch and doc != sch["const"]:
        err.append(f"{path}: not {sch['const']!r}")
    if "enum" in sch and doc not in sch["enum"]:
        err.append(f"{path}: {doc!r} not in enum")
    if isinstance(doc, (int, float)) and not isinstance(doc, bool):
        if "minimum" in sch and doc < sch["minimum"]:
            err.append(f"{path}: below minimum")
        if "exclusiveMinimum" in sch and doc <= sch["exclusiveMinimum"]:
            err.append(f"{path}: not above exclusiveMinimum")
    if isinstance(doc, str):
        if len(doc) < sch.get("minLength", 0) or len(doc) > sch.get("maxLength", 1 << 30):
            err.append(f"{path}: string length")
    if isinstance(doc, list):
        if len(doc) < sch.get("minItems", 0) or len(doc) > sch.get("maxItems", 1 << 30):
            err.append(f"{path}: item count {len(doc)}")
        if "items" in sch:
            for i, x in enumerate(doc):
                err += schema_errors(x, sch["items"], f"{path}[{i}]")
    if isinstance(doc, dict):
        err += [f"{path}: missing {k}" for k in sch.get("required", []) if k not in doc]
        props = sch.get("properties", {})
        for k, v in doc.items():
            if k in props:
                err += schema_errors(v, props[k], f"{path}.{k}")
            elif sch.get("additionalProperties") is False:
                err.append(f"{path}: unexpected key {k}")
    return err


ASSET_KEYS = ["schema", "name", "host_convention", "world_up", "chains", "colliders", "bones"]


def check_asset_text(text, schema):
    """The compact `.miyura` v2 contract: schema valid, fixed key order, one record per line, short numbers, equivalent defaults omitted."""
    assert "\r" not in text and not text.startswith("\ufeff") and text.endswith("}\n") and not text.endswith("\n\n"), "line ends / BOM / final newline"
    doc = json.loads(text)
    errs = schema_errors(doc, schema)
    assert not errs, errs[:5]
    assert list(doc) == ASSET_KEYS, f"key order {list(doc)}"
    assert not re.search(r"\d\.\d{7,}", text), "17-digit float noise"
    assert not re.search(r"(?<![\d.])-0(\.0+)?(?![\d.])", text), "negative zero"
    lines = text.split("\n")
    for key in ("chains", "colliders", "bones"):
        rows = doc[key]
        if not rows:
            assert f'  "{key}": []' in lines
            continue
        at = lines.index(f'  "{key}": [')
        body = lines[at + 1:at + 1 + len(rows)]
        assert lines[at + 1 + len(rows)] in ("  ]", "  ],"), f"{key}: records are not one per line"
        for ln, rec_ in zip(body, rows):
            assert json.loads(ln.rstrip(",")) == rec_, f"{key}: line is not exactly one record"
    for b_ in doc["bones"]:
        assert "tail" not in b_ or max(abs(x - y) for x, y in zip(b_["tail"], b_["head"])) > 1e-6, "tail == head must be omitted"
        assert b_.get("parent") is not None or "parent" not in b_, "root bones carry no parent"
    assert all(c.get("collision", False) is False for c in doc["chains"] if "collision" in c), "collision:true must be omitted"
    assert all("b" not in c or c["b"] != c["a"] for c in doc["colliders"]) and all("zone" in c for c in doc["colliders"])
    return doc


def lib_count(lib, name, ctx):
    n = U(0)
    lib.call(name, ctx, by(n))
    return n.value


def _struct_info(self, ctx, i):
    o = ChainInfo()
    o.struct_size = ct.sizeof(ChainInfo)
    self.call("get_chain_info", ctx, i, by(o))
    return o


RawLib.struct_info = _struct_info


def load_and_step(lib, root, text, frames=10):
    """load_asset -> build_model -> session -> step; returns {bone name: [quaternions per frame]} and the number of output bones."""
    import numpy as np
    doc = json.loads(text)
    names = [b_["name"] for b_ in doc["bones"]]
    ctx = P()
    lib.call("create", by(ctx))
    for kind, fn in (("naming_rules.json", "load_rules"), ("default_presets.json", "load_presets")):
        with open(os.path.join(root, "rig", "presets", kind), "rb") as f:
            data = f.read()
        lib.call(fn, ctx, data, len(data), with_err=True)
    data = text.encode("utf-8")
    lib.call("load_asset", ctx, data, len(data), with_err=True)
    lib.call("build_model", ctx, by((ct.c_uint8 * 16)(16)), with_err=True)
    sess = make_session(lib, ctx)
    try:
        info = (U * 16)()
        info[0] = 64
        lib.call("session_query_info", sess, by(info))
        n_out = info[6]
        outs = (ct.c_uint8 * (16 * n_out))()
        cnt = Z(0)
        lib.call("session_get_output_bones", sess, by(outs), n_out, by(cnt))
        rows = [struct.unpack_from("<I", outs, 16 * k)[0] for k in range(n_out)]
        q, p = (F * (n_out * 4))(), (F * (n_out * 3))()
        w = np.zeros((len(names), 4, 4), np.float32)
        heads = [b_["head"] for b_ in doc["bones"]]
        res = {names[r]: [] for r in rows}
        for f in range(frames):
            w[:] = np.eye(4)
            for i, h in enumerate(heads):
                w[i][3, :3] = h
            w[:, 3, 0] += np.float32(0.1 * math.sin(f * 0.5))
            lib.call("session_step_online", sess, w.ctypes.data, None, by(step_options(f, f == 0)), q, p, with_err=True)
            for k, r in enumerate(rows):
                res[names[r]].append(tuple(q[4 * k:4 * k + 4]))
        return res, n_out
    finally:
        lib.call("session_destroy", sess)
        lib.call("destroy", ctx)


ASSET_FULL, ASSET_HEX_F32 = 4, 1  # MIYURA_RIG_ASSET_EXPORT_*


def export_asset(lib, ctx, flags=0):
    """miyura_rig_export_asset (two-step) -> text."""
    opt = (U * 2)(8, flags)
    n = Z(0)
    lib.call("export_asset", ctx, by(opt), None, 0, by(n), with_err=True, ok=(0, 8))
    buf = ct.create_string_buffer(n.value + 1)
    lib.call("export_asset", ctx, by(opt), buf, len(buf), by(n), with_err=True)
    return buf.value.decode("utf-8")


def step_quats(lib, ctx, rest, frames=10):
    """Session from a built context, stepped through a sway of the rest pose; returns the output quaternions of every frame."""
    import numpy as np
    sess = make_session(lib, ctx)
    try:
        info = (U * 16)()
        info[0] = 64
        lib.call("session_query_info", sess, by(info))
        n_bones, n_out = info[5], info[6]
        q, p = (F * (n_out * 4))(), (F * (n_out * 3))()
        base = np.frombuffer(rest, np.float32).reshape(n_bones, 4, 4)
        out = []
        for f in range(frames):
            w = base.copy()
            w[:, 0, 3] += np.float32(0.1 * math.sin(f * 0.5))  # row-major rest block: translation in column 3
            w = np.ascontiguousarray(w)
            lib.call("session_step_online", sess, w.ctypes.data, None, by(step_options(f, f == 0)), q, p, with_err=True)
            out.append(bytes(q))
        return out, n_out
    finally:
        lib.call("session_destroy", sess)


def asset_roundtrip(dll, root):
    """Export the synthetic character (with unrelated helper bones) through the rig in both forms, check them against the v3
    schema, load each into a context holding the same skeleton and step it: the output must equal the original bit for bit."""
    with open(os.path.join(root, "schemas", "miyura.asset.v3.schema.json"), encoding="utf-8") as f:
        schema = json.load(f)
    lib = RawLib(dll)
    ctx, synth, rest, keep = build_synthetic(lib, root, helpers=6)
    try:
        ref, n_ref = step_quats(lib, ctx, rest)
        texts = {"compact": export_asset(lib, ctx), "full": export_asset(lib, ctx, ASSET_FULL),
                 "compact_hex": export_asset(lib, ctx, ASSET_HEX_F32)}
    finally:
        lib.call("destroy", ctx)
    for tag, text in texts.items():
        doc = json.loads(text)
        errs = schema_errors(doc, schema)
        assert not errs, f"{tag}: {errs[:5]}"
        assert "\r" not in text and doc["schema"] == "miyura.asset/3", tag
        assert ("model" in doc) == (tag == "full"), f"{tag}: form"
        if tag != "full":
            names = [b_["name"] for b_ in doc["editor"]["miyura_rig"]["bones"]]
            assert not any(n.startswith("helper_") for n in names), "unrelated helper bones in the recipe"
        c2 = P()
        lib.call("create", by(c2))
        try:
            _, keep2 = load_synthetic_skeleton(lib, c2, synth)
            data = text.encode("utf-8")
            lib.call("load_asset_ex", c2, data, len(data), None, with_err=True)
            got, n_got = step_quats(lib, c2, rest)
        finally:
            lib.call("destroy", c2)
            del keep2
        assert n_got == n_ref > 0 and got == ref, f"{tag}: reloaded asset does not reproduce the original output"
    del keep
    return len(texts["compact"]), len(texts["full"])


def self_test(dll=None):
    check_layouts()
    raw = bytearray(STATS_BYTES)
    struct.pack_into("<IiIIQI", raw, 0, STATS_BYTES, 3, 1, 2, 77, 5)
    struct.pack_into("<8I", raw, 28, *range(1, 9))
    struct.pack_into("<I", raw, 60, 0b101)
    struct.pack_into("<8f", raw, 64, *[0.5] * 8)
    struct.pack_into("<4I", raw, 144, 9, 8, 7, 6)
    st = parse_stats(bytes(raw))
    assert st["total_steps"] == 77 and st["hits"][7] == 8 and st["active_colliders"] == 7 and st["conflict_count"] == 6
    try:
        parse_stats(bytes(208))
    except ValueError:
        pass
    else:
        raise AssertionError("a 208-byte (ABI 1.x) stats block must be rejected")
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    dll = dll or default_dll()
    text, stats = dump_synthetic(dll, root, [0, 6], lin=0.5, warmup=2)
    doc = validate_dump(text)
    assert len(doc["colliders"]) == 18, f"expected 18 colliders, got {len(doc['colliders'])}"
    assert {c["zone"] for c in doc["colliders"]} == {1, 2, 4, 8}
    assert len(doc["sheets"]) == 2 and all(len(s["particles"]) == 120 for s in doc["sheets"])
    assert any(p["flags"] & 1 for p in doc["sheets"][0]["particles"]), "no virtual particles in the level-1 mesh"
    assert stats["struct_size"] == STATS_BYTES and stats["total_steps"] > 0
    sizes = asset_roundtrip(dll, root)
    t2, _ = dump_synthetic(dll, root, [0, 6], lin=0.5, warmup=2)
    assert t2 == text, "geometry dump is not deterministic"
    print(f"self-test ok: {len(doc['colliders'])} colliders, {len(doc['pushouts'])} push-out rows, {len(doc['collider_adjusts'])} adjust rows, "
          f"{len(doc['sheets'])} sheet frames, {len(text)} bytes; .miyura v3 round trip compact {sizes[0]} / full {sizes[1]} bytes")
    return 0


# ---------------------------------------------------------------- Blender mode
def blender_mode(args):
    import bpy  # noqa: F401  (only available inside Blender)
    import importlib
    mod = next((m for n, m in sys.modules.items() if n.endswith("miyura_blender") and hasattr(m, "register")), None)
    if mod is None:
        mod = importlib.import_module("miyura_blender")
    base = mod.__name__
    sp, b, bake = (importlib.import_module(f"{base}.{x}") for x in ("sampling", "bridge", "bake"))
    sc = bpy.context.scene
    arm = bpy.data.objects.get(args.armature) if args.armature else next(o for o in sc.objects if o.type == "ARMATURE")
    p = sc.miyura
    p.lin_inertia, p.ang_inertia, p.warmup_steps, p.max_dt_clamp = args.linear_inertia, args.angular_inertia, args.warmup, args.max_dt
    lib = b.load_lib(args.dll or p.dll_path)
    model = sp.make_model(lib, arm, p)
    sess = sp.Session(lib, model, p)
    frames = [int(x) for x in args.frames.split(",")]
    f0 = int(sc.frame_start)
    try:
        class Adapter:
            def rows(self, name, cls, ctx):
                return lib.rows(name, getattr(b, cls.__name__), ctx)

            def debug_mesh(self, sess_, sheet):
                n_p, n_e = b.U(0), b.U(0)
                lib.session_get_cloth_debug_mesh(sess_.sess, sheet, None, 0, b.by(n_p), None, 0, b.by(n_e))
                ps, es = (b.DebugParticle * n_p.value)(), (b.DebugEdge * n_e.value)()
                lib.session_get_cloth_debug_mesh(sess_.sess, sheet, ps, n_p.value, b.by(n_p), es, n_e.value, b.by(n_e))
                return list(ps), list(es)
        ad, got, rows_csv = Adapter(), [], []
        dt = 1.0 / max(1.0, sc.render.fps / (sc.render.fps_base or 1.0))
        cuts = sp.cut_frames(p)
        for i, f in enumerate(range(f0, int(sc.frame_end) + 1)):
            sc.frame_set(f)
            sp.sample_pose(arm, sess.pose, sp.world_matrix(arm), sess.world)
            sess.step(sp.step_options(p, f, dt, i == 0 or f in cuts), sess.world)
            if args.out:
                raw = (ct.c_uint8 * STATS_BYTES)()
                lib.session_read_core_stats(sess.sess, 0, -1, b.by(raw), STATS_BYTES)
                rows_csv.append((f, parse_stats(bytes(raw))))
            if f in frames:
                got.append((f, [(s, *ad.debug_mesh(sess, s)) for s in range(sess.info.sheet_count)]))
        if args.dump_geom:
            with open(args.dump_geom, "w", encoding="utf-8", newline="\n") as fh:
                fh.write(dumps(collect(ad, model.ctx, sess, got)))
        if args.out:
            with open(args.out, "w", newline="") as fh:
                w = csv.writer(fh)
                w.writerow(["frame", "substeps", "saturation_mask", *[f"hit_{n}" for n in HIT_NAMES], "residual_mask", "max_residual", "viol_total",
                            "dt_dropped", "active_nodes", "active_particles", "active_colliders", "conflicts"])
                for f, s_ in rows_csv:
                    w.writerow([f, s_["substeps"], s_["saturation_mask"], *s_["hits"], s_["residual_mask"], max(s_["max_residual"]), sum(s_["viol_count"]),
                                s_["dt_dropped"], s_["active_chain_nodes"], s_["active_sheet_particles"], s_["active_colliders"], s_["conflict_count"]])
    finally:
        sess.close()
        model.close()
    return 0


def main(argv):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--dump-geom", metavar="OUT.json")
    ap.add_argument("--out", metavar="OUT.csv")
    ap.add_argument("--synthetic", action="store_true", help="dump the built-in synthetic character instead of a Blender scene")
    ap.add_argument("--frames", default="0")
    ap.add_argument("--armature")
    ap.add_argument("--dll")
    ap.add_argument("--linear-inertia", type=float, default=1.0)
    ap.add_argument("--angular-inertia", type=float, default=1.0)
    ap.add_argument("--warmup", type=int, default=0)
    ap.add_argument("--max-dt", type=float, default=0.1)
    args = ap.parse_args(argv)
    if args.self_test:
        return self_test(args.dll)
    if args.dump_geom and args.synthetic:
        root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        text, _ = dump_synthetic(args.dll or default_dll(), root, [int(x) for x in args.frames.split(",")], args.linear_inertia,
                                 args.angular_inertia, args.warmup, args.max_dt)
        with open(args.dump_geom, "w", encoding="utf-8", newline="\n") as fh:
            fh.write(text)
        return 0
    if args.dump_geom or args.out:
        return blender_mode(args)
    ap.error("choose --self-test, --dump-geom or --out")


if __name__ == "__main__":
    sys.exit(main(sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else sys.argv[1:]))
