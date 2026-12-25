# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: GPL-3.0-or-later
"""Realtime viewport preview: a frame_change_post handler steps the session once per frame and writes pose bone rotations,
and the positions of cloth sheet bones."""
import time

import bpy
import numpy as np

from . import bridge as b, sampling as sp

_S = {}
RQ, LC = "rotation_quaternion", "location"
_MMD_TYPES = ("RIGID_BODY", "JOINT", "RIGID_GRP_EMPTY", "JOINT_GRP_EMPTY", "NON_COLLISION_CONSTRAINT", "SPRING_CONSTRAINT", "SPRING_GOAL")


def is_active():
    return bool(_S.get("on"))


def last_ms():
    return _S.get("ms", 0.0)


def last_error():
    return _S.get("err", "")


def connected_bones():
    """Sheet bones of the running preview whose position Blender ignores (connected to their parent)."""
    return _S.get("connected", 0)


def request_reset():
    if _S:
        _S["reset"] = True


def last_stats():
    return _S.get("stats")


def counts():
    """(chains, sheets) of the running preview, or None."""
    m = _S.get("model")
    return (m.counts.chain_count, m.counts.sheet_count) if m is not None else None


def warmup_now(steps):
    """Immediate warm-up of the running preview from the current pose (A7); the next frame continues from the settled state."""
    s = _S
    if not s.get("sess"):
        raise ValueError("预览未开启")
    arm = bpy.data.objects.get(s["arm"])
    sess = s["sess"]
    sp.sample_pose(arm, sess.pose, sp.world_matrix(arm), sess.world)
    sess.warmup(steps)
    s["warmups"] = s.get("warmups", 0) + 1


def save_state():
    s = _S
    if not s.get("sess"):
        raise ValueError("预览未开启")
    s["saved"], s["saved_frame"] = s["sess"].save_state(), s.get("frame")  # the frame the state belongs to
    return len(s["saved"])


def restore_state():
    s = _S
    if not s.get("sess") or not s.get("saved"):
        raise ValueError("没有已保存的预览状态")
    s["sess"].load_state(s["saved"])
    # continuity is judged against the saved frame: playing on from the next frame continues without a reset
    s["frame"] = s.get("saved_frame")


def _remember(rs, obj, key, value):
    rs.append((obj, key, getattr(obj, key, False)))
    setattr(obj, key, value)


def _step_frame(scene, depsgraph=None):
    s, p = _S, getattr(scene, "miyura", None)
    if not s.get("on") or s.get("busy") or p is None:
        return
    arm = bpy.data.objects.get(s["arm"])
    if arm is None:
        stop_preview()
        return
    s["busy"] = True
    try:
        sess, frame = s["sess"], int(scene.frame_current)
        ev = arm.evaluated_get(depsgraph) if depsgraph is not None and hasattr(arm, "evaluated_get") else arm
        # TODO: zero readback. A chain anchored on another chain's bone reads that bone as baked or as written by
        # the previous preview frame; the bake samples through sampling.unbaked, the preview does not yet.
        sp.sample_pose(ev, sess.pose, sp.world_matrix(ev), sess.world)
        last = s.get("frame")
        reset = s.pop("reset", False) or last is None or frame != last + 1 or frame in sp.cut_frames(p)
        s["frame"] = frame
        t0 = time.perf_counter()
        try:
            quat, loc = sess.step(sp.step_options(p, frame, s["dt"], reset, live=True), sess.world)
        except b.RigError as e:
            s["err"] = sp.read_error(e)
            return
        s["ms"], s["err"] = (time.perf_counter() - t0) * 1e3, ""
        if getattr(p, "collect_stats", False):
            s["stats"] = sess.stats()
        pb = arm.pose.bones
        full = np.empty((sess.nb, 4), np.float32)
        pb.foreach_get(RQ, full.reshape(-1))
        full[sess.rows] = quat
        pb.foreach_set(RQ, full.reshape(-1))
        at = sp.positioned(sess, p)
        if at.size:
            fl = np.empty((sess.nb, 3), np.float32)
            pb.foreach_get(LC, fl.reshape(-1))
            fl[sess.rows[at]] = sp.pose_locations(ev, sess, at, loc)
            pb.foreach_set(LC, fl.reshape(-1))
        arm.update_tag(refresh={"DATA"}) if hasattr(arm, "update_tag") else None
    finally:
        s["busy"] = False


def start_preview(cb, p):
    """Open a session for the armature and start stepping on every frame change. Returns the model counts."""
    stop_preview()
    arm, sc = cb.object, cb.scene
    lib = b.load_lib(p.dll_path)
    model = sp.make_model(lib, arm, p)
    try:
        sess = sp.Session(lib, model, p)
    except Exception:
        model.close()
        raise
    pbs, restore = arm.pose.bones, []
    rows = [int(r) for r in sess.rows]
    modes = [(i, pbs[i].rotation_mode) for i in rows]
    q0, l0 = np.empty((sess.nb, 4), np.float32), np.empty((sess.nb, 3), np.float32)
    pbs.foreach_get(RQ, q0.reshape(-1))
    pbs.foreach_get(LC, l0.reshape(-1))
    for i in rows:
        pbs[i].rotation_mode = "QUATERNION"
        if getattr(p, "mute_cons", True):
            for cn in pbs[i].constraints:
                _remember(restore, cn, "mute", True)
    driven = {f'pose.bones["{pbs[i].name}"].{k}' for i in rows for k in ("rotation_quaternion", "rotation_euler", "rotation_axis_angle", "location")}
    for fc in sp.fcurves(arm):
        if fc.data_path in driven:
            _remember(restore, fc, "mute", True)
    for o in sc.objects:
        if getattr(o, "mmd_type", "") in _MMD_TYPES and not getattr(o, "hide_viewport", True):
            _remember(restore, o, "hide_viewport", True)
    _S.update(on=1, arm=arm.name, lib=lib, model=model, sess=sess, restore=restore, modes=modes, q0=q0, l0=l0, ms=0.0, err="",
              dt=1.0 / max(1.0, sc.render.fps / (sc.render.fps_base or 1.0)), frame=None, connected=sp.connected_sheet_bones(arm, sess))
    if _step_frame not in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.append(_step_frame)
    return model.counts


def stop_preview():
    s = _S
    if not s:
        return
    if _step_frame in bpy.app.handlers.frame_change_post:
        bpy.app.handlers.frame_change_post.remove(_step_frame)
    for obj, key, old in reversed(s.get("restore", ())):
        try:
            setattr(obj, key, old)
        except Exception:
            pass
    arm = bpy.data.objects.get(s.get("arm", ""))
    if arm is not None and "sess" in s:
        pbs = arm.pose.bones
        pbs.foreach_set(RQ, s["q0"].reshape(-1))
        pbs.foreach_set(LC, s["l0"].reshape(-1))
        for i, mode in s["modes"]:
            pbs[i].rotation_mode = mode
        if hasattr(arm, "update_tag"):
            arm.update_tag(refresh={"DATA", "TIME"})
    if "sess" in s:
        s["sess"].close()
        s["model"].close()
    s.clear()
