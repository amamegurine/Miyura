# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""0.1.1 scene data: detection on load and user-triggered migration. Nothing is converted silently: the
panel shows what was found, the migration writes a report, and the original texts are kept on the scene for going back."""
import json
import os

import bpy

from . import bridge as b, decl, sampling as sp

STATUS = {"converted": "已转换", "approximate": "近似", "not_preserved": "无法保义", "merged_into_base": "已并入基础", "not_found": "未找到"}
PMX_LAYER_SHIFT = 4  # MIYURA_RIG_PMX_LAYER_SHIFT
ADV_KEYS = ("x2", "ref", "grab", "ext", "flt", "tp", "up", "target", "comp", "orient", "contain", "nmask")


def _json(text):
    try:
        return json.loads(text)
    except (TypeError, ValueError):
        return None


def adv_text(p):
    """The 0.1.1 advanced-settings text block (scene property adv_txt, default name miyura_adv) and its JSON, or (None, None)."""
    texts = getattr(bpy.data, "texts", None)
    name = p.get("adv_txt") if hasattr(p, "get") else None
    for n in (name, "miyura_adv"):
        t = texts.get(n) if texts is not None and n else None
        if t is not None:
            v = _json(t.as_string())
            if isinstance(v, dict) and any(k in v for k in ADV_KEYS):
                return t, v
    return None, None


def detect(p):
    """What 0.1.1 data the scene holds: a list of short descriptions (empty when nothing)."""
    out = []
    doc = _json((p.presets_json or "").strip()) if (p.presets_json or "").strip() else None
    if isinstance(doc, dict) and doc.get("schema_version") == 1:
        out.append("v1 预设")
    if adv_text(p)[0] is not None:
        out.append("0.1.1 高级设置文本")
    path = bpy.path.abspath(p.asset_path) if (getattr(p, "asset_path", "") or "").strip() else ""
    if path and os.path.isfile(path):
        try:
            with open(path, "rb") as f:
                head = f.read(4096)
        except OSError:
            head = b""
        if b'"miyura.asset/1"' in head:
            out.append("v1 资产")
    return out


def report_lines(rep_json):
    rep = _json(rep_json) or {}
    lines = []
    for it in rep.get("items", []):
        note = f"：{it['note']}" if it.get("note") else ""
        lines.append(f"迁移 {it.get('object')} {it.get('field')}：{STATUS.get(it.get('status'), it.get('status'))}{note}")
    lines += [f"说明 {n}" for n in rep.get("notes", [])]
    return lines


def _two_step(lib, name, *head, ctx=None):
    """(text, report, error) of a migrate_* call; text is None on failure (the report is still read when it fits)."""
    fn = getattr(lib, name)
    n, m = b.Z(0), b.Z(0)
    args = ((ctx,) if ctx is not None else ()) + head
    try:
        fn(*args, None, 0, b.by(n), None, 0, b.by(m), ok=(b.OK, b.ERR_BUFFER_TOO_SMALL))
    except b.RigError as e:
        rb = b.ct.create_string_buffer(m.value + 1)
        n2, m2 = b.Z(0), b.Z(0)
        try:
            fn(*args, None, 0, b.by(n2), rb, len(rb), b.by(m2), ok=(b.OK, b.ERR_BUFFER_TOO_SMALL))
        except b.RigError:
            pass
        return None, rb.value.decode("utf-8"), e
    tb, rb = b.ct.create_string_buffer(n.value + 1), b.ct.create_string_buffer(m.value + 1)
    fn(*args, tb, len(tb), b.by(n), rb, len(rb), b.by(m))
    return tb.value.decode("utf-8"), rb.value.decode("utf-8"), None


def migrate_presets(lib, text):
    d = text.encode("utf-8")
    return _two_step(lib, "migrate_presets", d, len(d))


def migrate_asset(lib, arm, raw):
    """A v1 asset onto this armature's rest skeleton: (text, report, error)."""
    ctx = b.P()
    lib.create(b.by(ctx))
    try:
        lib.set_host_convention(ctx, b.by(sp.host_convention(bpy.context.scene.unit_settings.scale_length if bpy.context else 1.0)))
        with sp.rest_pose(arm):
            sk = sp.Skeleton(arm)
            lib.load_skeleton(ctx, b.by(sk.desc()))
        return _two_step(lib, "migrate_asset", raw, len(raw), 0, ctx=ctx)
    finally:
        lib.destroy(ctx)


def migrate_adv(p, adv, names):
    """0.1.1 advanced settings -> the declarations on the scene. Returns report lines."""
    lines = []
    if adv.get("ext"):
        # the 0.1.1 extension switches are not carried over (0.1.2 ids, defaults and automatic detection differ)
        lines.append("迁移 ext：无法保义：0.1.1 的扩展开关与 0.1.2 的扩展集不同，请在“扩展”区按需重设")
    if adv.get("up") is not None:
        p.world_up = tuple(float(v) for v in adv["up"])
        lines.append("迁移 up：近似：0.1.1 按骨架局部空间给出，0.1.2 按世界坐标解释")
    refs = decl.jload(p, "ref_bones", {})
    for root, bone in (adv.get("ref") or {}).items():
        r = root if isinstance(root, str) else (names[int(root)] if 0 <= int(root) < len(names) else None)
        bn = bone if isinstance(bone, str) else (names[int(bone)] if 0 <= int(bone) < len(names) else None)
        if r and bn:
            refs[r] = bn
            lines.append(f"迁移 ref {r}：已转换：参考骨 {bn}")
        else:
            lines.append(f"迁移 ref {root}：未找到：链或骨不在骨架里")
    decl.jstore(p, "ref_bones", refs)
    links = decl.jload(p, "x2_links", [])
    for row in adv.get("x2") or []:
        try:
            a, z, fd, pc, st, ms = row
        except (TypeError, ValueError):
            lines.append("迁移 x2：无法保义：条目格式不对")
            continue
        if not (isinstance(a, str) and isinstance(z, str)):
            lines.append("迁移 x2：无法保义：0.1.1 按链序号给出，0.1.2 需要链根骨名")
            continue
        links.append({"a": a, "b": z, "d": int(fd), "n": int(pc), "k": float(st), "s": float(ms)})
        lines.append(f"迁移 x2 {a} ↔ {z}：已转换")
    decl.jstore(p, "x2_links", links)
    filters = decl.jload(p, "chain_filters", {})
    for root, v in (adv.get("flt") or {}).items():
        r = root if isinstance(root, str) else (names[int(root)] if 0 <= int(root) < len(names) else None)
        try:
            ignore = int(v[1]) & 0xFFFF
        except (TypeError, ValueError, IndexError):
            r = None
        if not r:
            lines.append(f"迁移 flt {root}：无法保义：链根不在骨架里或条目格式不对")
            continue
        # PMX group g sits on collider layer bit PMX_LAYER_SHIFT + g; the four zones stay on
        f = dict(filters.get(r) or {})
        f["z"] = 0xF | ((~ignore & 0xFFFF) << PMX_LAYER_SHIFT)
        filters[r] = f
        lines.append(f"迁移 flt {r}：近似：不碰撞掩码 0x{ignore:04x} → 层掩码（PMX 组 g 在层位 4+g，四个分区保持开）；链自身的组号 0.1.2 不用")
    decl.jstore(p, "chain_filters", filters)
    for k in ("grab", "tp", "target", "comp", "orient", "contain", "nmask"):
        if adv.get(k):
            lines.append(f"迁移 {k}：无法保义：0.1.2 没有对应功能")
    return lines


def migrate_scene(cb, p):
    """Migrate everything detect found. The originals stay on the scene (legacy_*). Returns the report lines."""
    lib = b.load_lib(p.dll_path)
    lines = []
    raw = (p.presets_json or "").strip()
    doc = _json(raw) if raw else None
    if isinstance(doc, dict) and doc.get("schema_version") == 1:
        lib.need("migrate_presets")
        text, rep, err = migrate_presets(lib, raw)
        lines += report_lines(rep)
        if text is None:
            raise ValueError(f"v1 预设迁移失败：{sp.read_error(err)}")
        p["legacy_presets_json"] = p.presets_json  # the original, byte for byte
        p.presets_json = text
        names = {x["name"] for x in json.loads(text)["presets"]}
        for root, pr in (decl.jload(p, "preset_overrides", {}) or {}).items():
            if pr not in names:
                lines.append(f"迁移 预设覆盖 {root}：未找到：预设 {pr} 不在迁移后的预设里")
    t, adv = adv_text(p)
    if t is not None:
        p["legacy_adv_txt"] = t.as_string()
        lines += migrate_adv(p, adv, [x.name for x in cb.object.data.bones])
        t.name = t.name + "_0.1.1"  # kept, but no longer read as current settings
    path = bpy.path.abspath(p.asset_path) if (getattr(p, "asset_path", "") or "").strip() else ""
    if path and os.path.isfile(path):
        raw_a = b.read_bytes(path)
        if b'"miyura.asset/1"' in raw_a[:4096]:
            lib.need("migrate_asset")
            text, rep, err = migrate_asset(lib, cb.object, raw_a)
            lines += report_lines(rep)
            if text is None:
                lines.append(f"迁移 资产：失败：{sp.read_error(err)}；可在新骨架上重新分析，再套用迁移后的预设")
            else:
                out = os.path.splitext(path)[0] + "_v3.miyura"
                with open(out, "wb") as f:
                    f.write(text.encode("utf-8"))
                p["legacy_asset_path"] = p.asset_path
                p.asset_path = out
                lines.append(f"迁移 资产：已写出 {out}（原文件未改动）")
    return lines
