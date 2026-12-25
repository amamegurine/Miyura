# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""`.miyura` export and import. The rig writes and reads the document (miyura.asset/3, and /2 for reading); the add-on only
passes the armature, the panel settings and the file bytes."""
import json

import bpy

from . import bridge as b, sampling as sp

EXPORT_HEX_F32, EXPORT_FULL = 1, 4  # MIYURA_RIG_ASSET_EXPORT_*


def inspect(lib, data):
    """Capability report of a document (miyura.inspect/1) as a dict; needs no context."""
    lib.need("inspect_asset")
    return json.loads(lib.text("inspect_asset", data, len(data)))


def export_text(lib, model, full=False, hex_f32=False):
    """Asset text of a built model: compact form by default (rebuilt on load), full form on request."""
    lib.need("export_asset")
    o = b.new(b.AssetExportOptions)
    o.flags = (EXPORT_FULL if full else 0) | (EXPORT_HEX_F32 if hex_f32 else 0)
    return lib.text("export_asset", model.ctx, b.by(o)).encode("utf-8")


def export(cb, p, path, full=False, hex_f32=False):
    """The model the scene runs (sp.make_model): in asset mode the loaded asset, not a fresh analysis of the armature."""
    arm, lib = cb.object, b.load_lib(p.dll_path)
    model = sp.make_model(lib, arm, p)
    try:
        data = export_text(lib, model, full, hex_f32)
    finally:
        model.close()
    with open(bpy.path.abspath(path), "wb") as f:
        f.write(data)
    return len(data)


def _load_v2(lib, arm, p, data):
    """v2: the document's skeleton replaces the context's; its bones are matched to the armature by name."""
    sk = sp.Skeleton(arm)
    names = [x["name"] for x in json.loads(data)["bones"]]
    miss = [n for n in names if n not in sk.index]
    if miss:
        raise ValueError(f"asset bones not found in the armature: {', '.join(miss[:5])}")
    perm = [sk.index[n] for n in names]
    ctx = b.P()
    lib.create(b.by(ctx))
    try:
        rules, presets = b.read_bytes(b.presets_dir() + "/naming_rules.json"), sp.presets_text(p)
        lib.load_rules(ctx, rules, len(rules))
        lib.load_presets(ctx, presets, len(presets))
        if lib.has("load_asset_ex"):
            lib.load_asset_ex(ctx, data, len(data), None)
        else:
            lib.load_asset(ctx, data, len(data))
        lib.build_model(ctx, b.by(b.new(b.BuildOptions)))
        return sp.Model(lib, ctx, sk, perm)
    except Exception:
        lib.destroy(ctx)
        raise


def _load_v3(lib, arm, p, data):
    """v3: bound to the armature by bone name (rest geometry checked by the rig); the compact form is rebuilt from its recipe,
    the full form runs as stored (asset mode). Output rows are armature bone indices."""
    ctx = b.P()
    lib.create(b.by(ctx))
    try:
        rules, presets = b.read_bytes(b.presets_dir() + "/naming_rules.json"), sp.presets_text(p)
        lib.load_rules(ctx, rules, len(rules))
        lib.load_presets(ctx, presets, len(presets))  # the library is compared with the asset's presets (LIBRARY_CHANGED)
        lib.set_host_convention(ctx, b.by(sp.host_convention(bpy.context.scene.unit_settings.scale_length if bpy.context else 1.0)))
        with sp.rest_pose(arm):
            sk = sp.Skeleton(arm)
            lib.load_skeleton(ctx, b.by(sk.desc()))
        lib.load_asset_ex(ctx, data, len(data), None)
        return sp.Model(lib, ctx, sk)
    except Exception:
        lib.destroy(ctx)
        raise


def load(lib, arm, p):
    """Build a model from the `.miyura` named in the panel."""
    data = b.read_bytes(bpy.path.abspath(p.asset_path))
    ver = inspect(lib, data) if lib.has("inspect_asset") else {"schema_version": 2, "loadable": True}
    v = ver.get("schema_version")
    if v == 2:
        return _load_v2(lib, arm, p, data)
    if v == 3 and ver.get("loadable"):
        lib.need("load_asset_ex")
        return _load_v3(lib, arm, p, data)
    # TODO: offer the v1 migration (migrate_asset) here; until then the report says why.
    why = "; ".join(ver.get("reasons") or ()) or "unsupported document"
    raise ValueError(f"cannot load {ver.get('schema') or 'this file'}: {why}")


def info(lib, model):
    """Asset information of a model loaded from a document (all zero for a pipeline build)."""
    if not lib.has("get_asset_info"):
        return None
    return lib.struct("get_asset_info", b.AssetInfo, model.ctx)
