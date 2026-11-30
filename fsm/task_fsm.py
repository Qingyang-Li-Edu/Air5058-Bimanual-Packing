"""Task state machine: Steps 1-6 plus fault handling. Vision/encoder/F-T only (no ground truth).

States   STEP1 -> STEP2 (pinch, hang, scan) -> STEP3 (tilt-in) -> SETTLE -> STEP4 (pad) -> STEP5 (flaps) -> STEP6 (push)
         -> DONE, with RECOVERY (grip fault) and ABORT (`TaskAbort`).
Monitors (`monitor`, called every tick by `fsm.context.drive`):
  * drop monitor, armed only while both jaws are expected to clamp the item (`ctx.hold_armed`, set by `edge_pinch`,
    cleared right before the planned release in `tilt_in`): a jaw that opens while the grasp is commanded closed throws
    `GripFault` into the running skill  -> RECOVERY
  * camera monitor, armed in Step 1 (`ctx.camera_needed`): no overhead frame for CAM_TIMEOUT seconds pauses the arms
    (WAIT_SENSOR) until frames resume; after PAUSE_LIMIT seconds the task aborts. Corrupted frames (jitter, ID misread)
    are handled by the estimator (Kalman gate, SKU vote), not here.
RECOVERY (grip fault)  open both jaws, wait for the driver to answer a close command, retreat, park the arms, look:
    item on the table   -> re-enter STEP1 (retry cap)
    item lying in the well between the cartons -> ABORT (not recoverable by this cell: no pinchable edge on the floor)
    otherwise (in a carton)  -> SETTLE (flatness check, topple push, press-settle) and on with Step 4
"""
import mink
import numpy as np

from control.motion import MotionFailed, movel, wait
from fsm import skills
from perception.estimator import SKU_TO_SIZE

SIDES = skills.SIDES
CAM_TIMEOUT = 1.0          # s without an overhead frame -> WAIT_SENSOR
PAUSE_LIMIT = 20.0         # s of WAIT_SENSOR -> ABORT
GRIP_OPEN_FACTOR = 1.35    # jaw gap / item thickness above which a commanded-closed jaw counts as released
GRIP_EMPTY_FACTOR = 0.45   # ... and below which it closed on nothing
MAX_REGRASP = 3            # re-entries of STEP1 after a drop onto the table


class TaskAbort(MotionFailed):
    """The task cannot continue (cell stop); the reason is in the message and in the event log."""


def monitor(ctx):
    """Per-tick supervision. Returns None, ("pause", reason) or an exception to throw into the running skill."""
    est = ctx.est
    if ctx.hold_armed:
        th = 2 * est.item.half[2]
        gaps = {s: est.gripper_gap(ctx.pkt.grip[s]) for s in SIDES}
        if any(g > GRIP_OPEN_FACTOR * th or g < GRIP_EMPTY_FACTOR * th for g in gaps.values()):
            return skills.GripFault("jaw left the item: " + ", ".join(f"{s} {g * 1000:.0f} mm" for s, g in gaps.items()))
    if getattr(ctx, "camera_needed", False) and ctx.t - ctx.last_frame_t > CAM_TIMEOUT:
        if getattr(ctx, "pause_since", None) is None:
            ctx.pause_since = ctx.t
        elif ctx.t - ctx.pause_since > PAUSE_LIMIT:
            return TaskAbort(f"camera down for more than {PAUSE_LIMIT:.0f} s")
        return ("pause", "WAIT_SENSOR: camera dropout")
    ctx.pause_since = None
    return None


def run_task(ctx, img_fn, marks, recovery=True):
    """Generator for the whole task. `marks` collects times / decisions (and `stop_after` stops early for development)."""
    cfg, est = ctx.cfg, ctx.est
    probe = marks.get("probe")
    marks.setdefault("recoveries", [])
    state, carton, x_item, folded, regrasps, pinch_retries = "STEP1", None, None, None, 0, 0
    est.watch_cartons = False       # carton pose observed at the start (arms away); frozen while the arms occlude the view
    ctx.camera_needed = False
    while state != "DONE":
        ctx.state = state
        try:
            if state == "STEP1":
                ctx.camera_needed = True
                yield from skills.slide_to_edge(ctx)
                ctx.camera_needed = False
                marks["step1"] = ctx.t
                if probe:
                    marks["after1"] = probe()
                state = "STEP2"
            elif state == "STEP2":
                yield from skills.edge_pinch(ctx)
                if probe:
                    marks["afterpinch"] = probe()
                est.attach(ctx.ac)
                yield from skills.pivot_pick(ctx)
                marks["step2"] = ctx.t
                if probe:
                    marks["after2"] = probe()
                sku = yield from skills.scan_sku(ctx)
                if sku is None:
                    raise TaskAbort("SKU unresolved (votes disagree with the footprint or the camera is unusable)")
                marks["sku"] = sku
                carton = {v["size"]: k for k, v in cfg["cartons"].items() if isinstance(v, dict) and "size" in v}[SKU_TO_SIZE[sku]]
                marks["carton"] = carton
                state = "STEP3"
            elif state == "STEP3":
                x_item = yield from skills.tilt_in(ctx, carton)
                state = "SETTLE"
            elif state == "SETTLE":
                if x_item is None:
                    x_item = skills.bottom_edge_x(ctx, carton)
                yield from skills.topple_if_needed(ctx, carton, img_fn, x_item)
                yield from skills.settle_item(ctx, carton)
                est.detach()
                est.watch_cartons = True
                marks["step3"] = ctx.t
                state = "STEP4"
            elif state == "STEP4":
                yield from skills.place_pad(ctx, carton, img_fn)
                marks["step4"] = ctx.t
                if marks.get("stop_after", 6) <= 4:     # development: stop here (snapshots for dev_from_snapshot)
                    return
                state = "STEP5"
            elif state == "STEP5":
                folded = yield from skills.fold_flaps(ctx, carton, img_fn)
                marks["step5"] = ctx.t
                state = "STEP6"
            elif state == "STEP6":
                marks["sealed_by_controller"] = yield from skills.hold_and_push(ctx, carton, img_fn, folded)
                marks["step6"] = ctx.t
                state = "DONE"
        except skills.GripFault as fault:
            if not recovery:
                raise
            ctx.camera_needed = False
            regrasps += state in ("STEP2", "STEP3")      # counted only for drops that restart from the table
            state = yield from _recover_grip_fault(ctx, img_fn, marks, fault, state, carton, regrasps)
        except skills.GripLost as e:                     # the pinch closed on nothing: look again and retry once
            if not recovery or pinch_retries >= 1 or state != "STEP2":
                raise
            pinch_retries += 1
            ctx.log("pinch failed -> retry from Step 1", why=str(e))
            marks["recoveries"].append((round(ctx.t, 1), "pinch_failed", "retry"))
            ctx.hold_armed = False
            est.reset_item()
            state = "STEP1"
    ctx.state = "DONE"
    return


def _recover_grip_fault(ctx, img_fn, marks, fault, state_at_fault, carton, regrasps):
    """RECOVERY for a grip fault. Returns the next state or raises TaskAbort."""
    est = ctx.est
    ctx.state = "RECOVERY"
    ctx.step_name = "RECOVERY_GRIP"
    ctx.hold_armed = False
    ctx.ac.ik.set_target_carton(None)
    ctx.ac.ik.grip_table = False
    ctx.log("grip fault detected", state=state_at_fault, detail=str(fault))
    th = 2 * est.item.half[2]
    # 1. open the jaws and wait for the gripper driver to answer a close command again (the fault clears by itself)
    for s in SIDES:
        ctx.ac.grip(s, 0)
    t0, alive = ctx.t, False
    while ctx.t - t0 < 12.0 and not alive:
        yield from wait(ctx, 1.0)
        for s in SIDES:
            ctx.ac.grip(s, 255)
        yield from wait(ctx, 0.8)
        gaps = {s: est.gripper_gap(ctx.pkt.grip[s]) for s in SIDES}
        alive = all(g < 0.9 * th for g in gaps.values())
        for s in SIDES:
            ctx.ac.grip(s, 0)
    ctx.log("gripper driver " + ("answers again" if alive else "still silent"), after_s=round(ctx.t - t0, 1))
    if not alive:
        marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "driver_dead"))
        raise TaskAbort("gripper driver does not recover")
    yield from wait(ctx, 0.5)
    # 2. retreat up, park the arms out of the camera's view, look for the item
    cur = {s: ctx.ac.tcp(s) for s in SIDES}
    up = {s: mink.SE3.from_rotation_and_translation(T.rotation(), T.translation() + np.array([0, 0, 0.12]))
          for s, T in cur.items()}
    yield from movel(ctx, up, T=2.0)
    yield from skills.ready(ctx, 3.5)
    est.reset_item()
    est.watch_cartons = True
    yield from wait(ctx, 2.5)
    img = img_fn()
    on_table = est.initialised and float(est.item.pos[0]) > ctx.edge_x - 0.005
    if on_table:
        if regrasps > MAX_REGRASP:
            marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "retry_cap"))
            raise TaskAbort(f"item dropped on the table more than {MAX_REGRASP} times")
        ctx.log("item found on the table -> re-enter Step 1", pos=np.round(est.item.pos[:2], 3).tolist(), attempt=regrasps)
        marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "table_restart"))
        est.watch_cartons = False
        return "STEP1"
    if img is not None and est.item_in_well(img):
        marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "item_in_well"))
        raise TaskAbort("item lost in the well between the cartons (no pinchable edge on the conveyor floor)")
    if carton is not None:
        ctx.log("item not on the table and not in the well -> assume it is in the carton: flatness check")
        marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "carton_settle"))
        return "SETTLE"
    marks["recoveries"].append((round(ctx.t, 1), "grip_fault", "item_not_found"))
    raise TaskAbort("item not found after the grip fault")
