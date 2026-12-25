# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Offline bake: sample the pose of every frame, let the library step them in one batch, write rotation keys, and location
keys for cloth sheet bones (with bake_loc for every bone)."""
import time

import bpy
import numpy as np

from . import bridge as b, sampling as sp

pc = time.perf_counter


def fcurve_bag(arm, act):
    """F-curve collection to write into: the bound slot's channelbag on Blender 4.4+ layered actions, else the legacy list."""
    ad = arm.animation_data_create()
    ad.action = act
    if hasattr(act, "slots"):
        slot = getattr(ad, "action_slot", None) or (act.slots[0] if len(act.slots) else act.slots.new("OBJECT", arm.name))
        ad.action_slot = slot
        layer = act.layers[0] if len(act.layers) else act.layers.new("Layer")
        strip = layer.strips[0] if len(layer.strips) else layer.strips.new(type="KEYFRAME")
        return strip.channelbag(slot, ensure=True).fcurves
    return act.fcurves


def frame_options(p, frames, dt):
    """One StepOptions per frame: dt, frame index, RESET_STATE on the first frame and on every cut frame."""
    cuts, opts = sp.cut_frames(p), (b.StepOptions * len(frames))()
    for i, f in enumerate(frames):
        o = sp.step_options(p, f, dt, reset=(i == 0 or int(f) in cuts))
        b.ct.memmove(b.by(opts[i]), b.by(o), b.ct.sizeof(b.StepOptions))
    return opts


# TODO: the glue of a 2000-frame bake stays under 50 ms only up to about 35 output bones. Writing the keys
# costs about 1.3 ms per bone (four curves of 2000 keys through keyframe_points.add / foreach_set / update): 18 bones
# about 20 ms, 187 bones 250 ms, 1214 bones 1.8 s.
def write_keys(arm, rows, frames, quat, at, loc, sheet, p):
    """at: the output rows that get location keys, loc their values (frames, len(at), 3); sheet: which rows are cloth."""
    nf, ad = len(frames), arm.animation_data_create()
    act = ad.action if ad.action is not None else bpy.data.actions.new(arm.name + "_miyura")
    fcs, pbs, layered = fcurve_bag(arm, act), arm.pose.bones, hasattr(act, "slots")
    muted = set(act.get("miyura_mc", ()))
    # bones the previous bake wrote and this one does not (a chain removed since): their curves would stay in the action and
    # be read back as the original animation; take them out and give their constraints back
    names = [pbs[int(i)].name for i in rows]
    gone = set(act.get("miyura", ())) - set(names)
    # bones that had a sheet's position curves and get none now (removed, or a chain this time): back to their rest distance
    unplaced = set(act.get("miyura_sheet", ())) - {names[int(k)] for k in at}
    wanted = {f'pose.bones["{n}"].rotation_quaternion' for n in gone}
    wanted |= {f'pose.bones["{n}"].location' for n in (gone & sp.located_bones(act)) | unplaced}
    for fc in [f for f in fcs if f.data_path in wanted]:
        fcs.remove(fc)
    for n in unplaced:
        pb = pbs.get(n)
        if pb is not None:
            pb.location = (0.0, 0.0, 0.0)
    if gone:
        for item in [m for m in muted if m.partition("\t")[0] in gone]:
            bone, _, j = item.partition("\t")
            pb = pbs.get(bone)
            if pb is not None and int(j) < len(pb.constraints):
                pb.constraints[int(j)].mute = False
            muted.discard(item)
    co = np.empty(2 * nf, np.float32)
    co[0::2] = frames
    column = {int(k): j for j, k in enumerate(at)}
    for k, bi in enumerate(rows):
        chans = [("rotation_quaternion", quat[:, k], 4)] + ([("location", loc[:, column[k]], 3)] if k in column else [])
        pb = pbs[int(bi)]
        pb.rotation_mode = "QUATERNION"
        if p.mute_cons:
            for j, cn in enumerate(pb.constraints):
                if not cn.mute:
                    cn.mute = True
                    muted.add(f"{pb.name}\t{j}")
        for prop, data, width in chans:
            path = f'pose.bones["{pb.name}"].{prop}'
            for ax in range(width):
                fc = fcs.find(path, index=ax) or (fcs.new(path, index=ax) if layered else fcs.new(path, index=ax, action_group=pb.name))
                fc.keyframe_points.clear()
                co[1::2] = data[:, ax]
                fc.keyframe_points.add(nf)
                fc.keyframe_points.foreach_set("co", co)
                fc.keyframe_points.foreach_set("interpolation", [1] * nf)
                fc.update()
    act["miyura"] = names
    act["miyura_loc"] = int(bool(p.bake_loc or act.get("miyura_loc", 0)))
    cloth = [n for n, s in zip(names, sheet) if s]
    if cloth:
        act["miyura_sheet"] = cloth
    else:
        act.pop("miyura_sheet", None)
    act["miyura_mc"] = sorted(muted)
    return act


def run_bake(cb, p):
    arm, sc = cb.object, cb.scene
    f0, f1 = int(sc.frame_start), int(sc.frame_end)
    assert f1 >= f0, "frame_end < frame_start"
    frames = list(range(f0, f1 + 1))
    nf, dt, cur = len(frames), 1.0 / max(1.0, sc.render.fps / (sc.render.fps_base or 1.0)), int(sc.frame_current)
    lib = b.load_lib(p.dll_path)
    t0 = pc()
    model = sp.make_model(lib, arm, p)
    try:
        sess = sp.Session(lib, model, p)
        try:
            worlds = np.empty((nf, sess.nb, 4, 4), np.float32)
            t1 = pc()
            with sp.disabled_mesh_modifiers(sc), sp.unbaked(arm):
                try:
                    for i, f in enumerate(frames):
                        sc.frame_set(f)
                        sp.sample_pose(arm, sess.pose, sp.world_matrix(arm), worlds[i])
                finally:
                    sc.frame_set(cur)
            t2 = pc()
            quat, loc = np.empty((nf, sess.no, 4), np.float32), np.empty((nf, sess.no, 3), np.float32)
            wl = worlds if sess.perm is None else np.ascontiguousarray(worlds[:, sess.perm])
            lib.session_bake_offline(sess.sess, wl.ctypes.data, None, frame_options(p, frames, dt), nf, quat.ctypes.data, loc.ctypes.data)
            stats = sess.stats() if getattr(p, "collect_stats", False) else None  # the last baked frame (A2)
            at = sp.positioned(sess, p)
            positions = sp.pose_locations(arm, sess, at, loc)
            t3 = pc()
            write_keys(arm, sess.rows, frames, quat, at, positions, sess.sheet, p)
            t4 = pc()
            n = model.counts
            print(f"Miyura [{n.chain_count}ch+{n.sheet_count}sheet, {sess.no}bx{nf}f] eval={1e3*(t2-t1):.1f}ms rig={1e3*(t3-t2):.1f}ms "
                  f"write={1e3*(t4-t3):.1f}ms setup={1e3*(t1-t0):.1f}ms", flush=True)
            if stats:
                print("Miyura stats (last frame): " + sp.stats_text(stats), flush=True)
            return {"n_chains": n.chain_count, "n_sheets": n.sheet_count, "n_bones": sess.no, "n_frames": nf,
                    "n_connected": sp.connected_sheet_bones(arm, sess),
                    "t_blender_ms": 1e3 * (t2 - t1), "t_rig_ms": 1e3 * (t3 - t2), "t_write_ms": 1e3 * (t4 - t3), "stats": stats}
        finally:
            sess.close()
    finally:
        model.close()
