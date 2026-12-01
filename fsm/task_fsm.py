"""v1.0 packing task and sensor-driven exception recovery."""
import mink
import numpy as np

from control.arm_ctrl import TrackInfeasible
from control.motion import MotionFailed, movel, wait
from fsm import skills
from fsm.context import CAM_TIMEOUT, PAUSE_LIMIT

CARTON = {"PLATE": "A", "VASE": "B"}
MAX_REGRASP = 2
GRIP_LIMITS = (0.50, 1.55)
BRACE_LOST_N = 0.35
BRACE_IMPACT_N = 20.0
TRACK_ERR = 0.030
DISTURBANCE_S = 0.20
IMPULSE_SETTLE_S = 0.36
VISION_FRESH_S = 0.5
RECOVERY_TABLE_LIMIT = 0.16
RECOVERY_TABLE_SPEED = 0.015
RECOVERY_TOUCH_N = 1.5
RESET_TIMEOUT = 3.0
PLATE_RETURN_SPEED = 0.045
PLATE_RELEASE_GAP = 0.010
PLATE_RELEASE_RETREAT = 0.040


class TaskAbort(MotionFailed):
    """Unrecoverable packing task failure."""


def _hold_problem(ctx):
    if not ctx.hold_armed:
        return None
    item = ctx.cfg["items"][ctx.kind]
    pinching = skills.SIDES if ctx.kind == "PLATE" else ("left",)
    nominal = item["size"][2] if ctx.kind == "PLATE" else 2 * item["neck_r"]
    for side in pinching:
        gap = ctx.ac.gap(side)
        if not GRIP_LIMITS[0] * nominal < gap < GRIP_LIMITS[1] * nominal:
            return f"{side} jaw gap {1000 * gap:.1f} mm"
    if ctx.brace_armed:
        contact = -ctx.ac.env_force("right")[1]
        if contact < BRACE_LOST_N or contact > BRACE_IMPACT_N:
            return f"right brace force {contact:.2f} N"
    return None


def supervision(recovery=True):
    issue_since = None
    stop_since = None

    def monitor(ctx):
        nonlocal issue_since, stop_since
        side = ctx.pkt.station.get("protective_stop")
        if side is not None:
            if not recovery:
                return TaskAbort(f"protective stop on {side}")
            if stop_since is None:
                stop_since = ctx.t
                if ctx.hold_armed:
                    ctx.verify_seat = True
                ctx.log("protective recovery started", side=side)
            if ctx.t - stop_since > RESET_TIMEOUT:
                return TaskAbort("protective stop reset timed out")
            ctx.ac.sync()
            if ctx.pkt.station["protective_reset_ready"]:
                ctx.ac.station["protective_reset"] = True
            return ("pause", "PROTECTIVE_STOP")
        if stop_since is not None:
            ctx.ac.station.pop("protective_reset", None)
            ctx.ac.sync()
            stop_since, issue_since = None, None
            ctx.log("protective stop reset")
            issue = _hold_problem(ctx)
            if ctx.hold_armed and ctx.kind == "PLATE" and ctx.plate_lift is not None and ctx.state == "STEP2":
                return skills.GripLost(issue or "plate suspended during protective stop")
            if issue is not None:
                return skills.GripLost(issue)
        issue = _hold_problem(ctx)
        if ctx.hold_armed and issue is None:
            for side, target in ctx.ac.last_target.items():
                if ctx.t - ctx.ac.last_target_t[side] <= ctx.dt * 2:
                    error = np.linalg.norm(ctx.ac.tcp(side).translation() - target.translation())
                    if error > TRACK_ERR:
                        issue = f"{side} tracking error {1000 * error:.1f} mm"
                        break
        if issue is None:
            issue_since = None
        elif issue_since is None:
            issue_since = ctx.t
        elif ctx.t - issue_since >= DISTURBANCE_S:
            issue_since = None
            return skills.GripLost(issue)
        return None

    return monitor


def _recover(ctx, carton, error):
    interrupted = ctx.state
    ctx.state = ctx.step_name = "RECOVERY"
    ctx.log("recovery started", reason=str(error))
    ctx.ac.sync()
    ctx.hold_armed = ctx.brace_armed = False
    yield from wait(ctx, IMPULSE_SETTLE_S)
    if ctx.held and _grasp_retained(ctx):
        predicted = (ctx.ac.tcp("left") @ ctx.held["left"]).translation()
        line = ctx.cfg["line"]
        width, length, height = ctx.cfg["cartons"][carton]["inner"]
        near_seat = (abs(predicted[0] - line["x"]) < width / 2
                     and abs(predicted[1] - line["nest_y"]) < length / 2
                     and predicted[2] < line["z"] + height)
        on_table_side = predicted[0] > ctx.cfg["table"]["edge_x"]
        supported_vase = (ctx.kind == "VASE" and 0.03 <= predicted[2] < RECOVERY_TABLE_LIMIT
                          and predicted[0] - ctx.cfg["items"]["VASE"]["belly_r"] > ctx.cfg["table"]["edge_x"]
                          and abs(predicted[1]) + ctx.cfg["items"]["VASE"]["belly_r"] < ctx.cfg["infeed"]["y_half"])
        if ctx.kind == "PLATE" and ctx.plate_lift is not None and interrupted == "STEP2":
            if ctx.pkt.station.get("carton_advancing"):
                yield from skills.wait_status(ctx, "carton_at_station")
            y_box = line["nest_y"] if ctx.pkt.station["carton_at_station"] else line["pre_y"]
            ctx.ac.set_carton(carton, "open", y=y_box)
            above = ctx.plate_lift
            yield from movel(ctx, above, vmax=PLATE_RETURN_SPEED, flip_ok=False)
            yield from _return_carton_for_regrasp(ctx, carton)
            # Keep both sides synchronized as the plate settles on the table.
            flat = {side: mink.SE3.from_rotation_and_translation(T.rotation(), T.translation()
                                                                - [0, 0, skills.PLATE_LIFT_Z])
                    for side, T in above.items()}
            yield from movel(ctx, flat, vmax=RECOVERY_TABLE_SPEED, flip_ok=False)
            ctx.ac.sync()
            for side in skills.SIDES:
                ctx.ac.grip_open(side, ctx.cfg["items"]["PLATE"]["size"][2] + PLATE_RELEASE_GAP)
            yield from wait(ctx, 0.5)
            away = mink.SE3.from_translation(np.array([-PLATE_RELEASE_RETREAT, 0, 0]))
            yield from movel(ctx, {s: away @ ctx.ac.tcp(s) for s in skills.SIDES}, vmax=PLATE_RETURN_SPEED, flip_ok=False)
            ctx.log("plate returned to table", carton_at_station=ctx.pkt.station["carton_at_station"])
        elif supported_vase:
            ctx.ac.payload["left"] = -float(ctx.ac.env_force_raw("left")[2])
            targets = {side: ctx.ac.tcp(side) for side in skills.SIDES}
            yield from skills.touch_down(ctx, targets, v=RECOVERY_TABLE_SPEED, f_stop=RECOVERY_TOUCH_N,
                                         max_drop=predicted[2])
        elif not near_seat and not (on_table_side and predicted[2] < 0.03):
            if ctx.kind == "VASE" or interrupted == "STEP3":
                ctx.hold_armed = True
                ctx.log("grasp retained after settling", resume="STEP3")
                return "STEP3"
            raise TaskAbort("retained plate suspended outside a safe release pose")
    for side in skills.SIDES:
        ctx.ac.grip_open(side)
        ctx.ac.payload[side] = 0.0
    ctx.held.clear()
    ctx.plate_lift = None
    yield from skills.home(ctx)
    ctx.est.resync()
    zone, upright = yield from _inspect(ctx, carton, "recovery inspection")
    if zone == "table" and upright:
        t = ctx.t
        yield from ctx.wait_sensor(lambda: ctx.est.initialised and ctx.est.last_fix_t >= t, "recovery relocalization")
    ctx.log("recovery location", zone=zone, upright=upright)
    if zone == "carton" and upright and ctx.pkt.station["carton_at_station"]:
        return "STEP4"
    if zone == "table" and upright:
        if ctx.kind == "PLATE":
            yield from _return_carton_for_regrasp(ctx, carton)
        return "STEP2"
    raise TaskAbort(f"recovery: {ctx.kind} {zone}, usable pose={upright}")


def _return_carton_for_regrasp(ctx, carton):
    if ctx.pkt.station["carton_advancing"]:
        yield from skills.wait_status(ctx, "carton_at_station")
    if ctx.pkt.station["carton_at_station"]:
        ctx.ac.station.pop("carton_advance", None)
        yield from skills.request(ctx, carton_return="go")
        yield from skills.wait_status(ctx, "carton_at_prestation")
        ctx.ac.station.pop("carton_return", None)
        ctx.ac.set_carton(carton, "open", y=ctx.cfg["line"]["pre_y"])
        ctx.log("carton returned for regrasp")


def _inspect(ctx, carton, phase):
    ctx.ac.station["inspect"] = True
    try:
        yield
        yield from ctx.wait_sensor(lambda: ctx.pkt.depth is not None, phase)
        return ctx.est.inspect(ctx.pkt.overhead, ctx.pkt.depth, carton)
    finally:
        ctx.ac.station["inspect"] = False


def _grasp_retained(ctx):
    ctx.hold_armed = True
    retained = _hold_problem(ctx) is None
    ctx.hold_armed = False
    return retained


def run_task(ctx, recovery=True):
    """Run all six operations on a single carton after stopping and classifying the infeed."""
    ctx.vision_timeout = PAUSE_LIMIT if recovery else CAM_TIMEOUT
    try:
        yield from _pack(ctx, recovery)
    except MotionFailed as error:
        ctx.ac.sync()
        ctx.state = "ABORT"
        ctx.log("task aborted", reason=str(error))
        raise TaskAbort(str(error)) from error


def _pack(ctx, recovery):
    ctx.state = ctx.step_name = "CLASSIFY"
    yield from skills.wait_status(ctx, "infeed_stopped", timeout=10.0)
    yield from wait(ctx, 0.3)
    ctx.est.start_classification()
    yield from ctx.wait_sensor(lambda: ctx.est.kind is not None and ctx.est.initialised
                              and ctx.t - ctx.est.last_fix_t <= VISION_FRESH_S, "product classification", "classification")
    ctx.kind = ctx.est.lock_kind()
    carton = CARTON[ctx.kind]
    ctx.log("kind locked", kind=ctx.kind, carton=carton)

    ctx.state = "STEP1"
    yield from skills.request(ctx, feed_carton=carton)
    yield from skills.wait_status(ctx, "carton_at_prestation")
    yield from skills.place_bottom_cushion(ctx, carton)

    attempt, resume = 0, "STEP2"
    while True:
        try:
            if resume == "STEP2":
                ctx.state = "STEP2"
                if ctx.kind == "PLATE":
                    yield from skills.slide_to_edge(ctx)
                    yield from skills.pinch_plate(ctx)
                    yield from skills.hang_plate(ctx)
                else:
                    yield from skills.grasp_vase(ctx)
            ctx.state = "STEP3"
            if ctx.kind == "PLATE":
                yield from skills.insert_plate(ctx)
            else:
                yield from skills.request(ctx, carton_advance="go")
                yield from skills.insert_vase(ctx)
            if attempt or ctx.verify_seat:
                yield from skills.home(ctx)
                zone, upright = yield from _inspect(ctx, carton, "recovery seat verification")
                if zone != "carton" or not upright:
                    raise TaskAbort(f"recovery seat not verified: {zone}, usable pose={upright}")
            if attempt:
                ctx.log("recovery succeeded", attempt=attempt, stage=ctx.state)
            break
        except (skills.GripLost, TrackInfeasible) as error:
            if not recovery or attempt >= MAX_REGRASP:
                raise
            attempt += 1
            resume = yield from _recover(ctx, carton, error)
            if resume == "STEP4":
                ctx.log("recovery succeeded", attempt=attempt, stage=resume)
                break

    ctx.state = "STEP4"
    yield from skills.place_top_cushion(ctx, carton)
    ctx.state = "STEP5"
    if not (yield from skills.fold_flaps(ctx, carton)):
        raise TaskAbort("Step 5 major flaps did not reach the handoff position")
    ctx.state = "STEP6"
    yield from skills.step6_press_follow(ctx, carton)
    ctx.state = ctx.step_name = "DONE"
    ctx.log("task complete")
