"""Skills of the packing cell (PLAN.md section 4). Each skill is a generator that yields once per 20 ms control tick;
motions raise MotionFailed instead of forcing. Skills read only the SensorPacket (through ctx) and the PLC status."""
import mink
import numpy as np

from control.admittance import Admittance
from control.ik import pose, raised, with_translation
from control.motion import MotionFailed, move_to, movej, movel, wait
from control.trajectory import Segment, duration_for, minjerk
from sim.scene_builder import HOME_Q, carton_dims, web_pose

DOWN = (0, 0, -1)
X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
SAFE_Z = 0.16      # TCP height at which a held insert/item travels over the flaps held open at the packing line
FORCE = {"PLATE": 1.5, "VASE": 1.5, "CUSHION": 1.5}   # gripper tendon force limits (N), measured at development
SIDE_OF_ROLE = {"bottom": "right", "top": "left"}      # bins: bottoms at -y (right arm), tops at +y (left arm)
STATION_TIMEOUT = 30.0  # s, PLC status wait
VISION_FRESH_S = 0.5    # s, oldest vision fix a vision-gated motion may use


class StationTimeout(MotionFailed):
    pass


def home(ctx, sides=("left", "right"), T=3.0):
    """The named arms back to the ready posture, safely: hands that are low (inside the packing area) first rise
    straight up (collision-limited Cartesian move) to 0.30 m, then the arms go to ready in joint space one after the
    other (the order whose first path is clear), every path checked before it is run."""
    low = {sd: ctx.ac.tcp(sd) for sd in sides if ctx.ac.tcp(sd).translation()[2] < 0.25}
    if low:
        up = {sd: with_translation(T0, np.array([*T0.translation()[:2], 0.30]))
              for sd, T0 in low.items()}
        yield from movel(ctx, up, vmax=0.12, flip_ok=False)
    ready = np.array(HOME_Q)
    orders = [list(sides)] + ([list(sides)[::-1]] if len(sides) > 1 else [])
    order = next((o for o in orders if ctx.ac.path_clear({o[0]: ready})), None)
    if order is None:
        raise MotionFailed(f"the way home of the {sides[0]} arm is not collision free")
    for sd in order:
        if not ctx.ac.path_clear({sd: ready}):
            raise MotionFailed(f"the way home of the {sd} arm is not collision free")
        yield from movej(ctx, {sd: ready}, T)


def wait_status(ctx, key, timeout=STATION_TIMEOUT):
    t0 = ctx.t
    while not ctx.pkt.station.get(key):
        if ctx.t - t0 > timeout:
            raise StationTimeout(f"PLC status {key} not reached within {timeout} s")
        yield


def request(ctx, **kw):
    ctx.ac.station.update(kw)
    yield


def call_carton(ctx):
    """Release the carton waiting at the pre-station towards the packing station (no-op if none is waiting)."""
    if ctx.pkt.station.get("carton_at_prestation"):
        yield from request(ctx, carton_advance="go")


def vision_fresh(ctx):
    """The estimator has a fix no older than VISION_FRESH_S."""
    return ctx.est.initialised and ctx.t - ctx.est.last_fix_t <= VISION_FRESH_S


def gap_ok(gap, nominal, tol):
    """Jaw gap within tol = (low, high) times the nominal item thickness (a gripper closed on nothing reads ~0)."""
    return tol[0] * nominal < gap < tol[1] * nominal


def measure_payload(ctx, side):
    """Weight the gripper carries, from its wrist F/T, fed forward to the arm controller."""
    ctx.ac.payload[side] = -float(ctx.ac.env_force_raw(side)[2])
    return ctx.ac.payload[side]


def insert_floor_z(cfg, carton):
    """Height of the bottom insert's underside: the carton floor."""
    return cfg["line"]["z"] + carton_dims(cfg, carton)["t"]


def locate_open_carton(ctx, carton):
    """Let a carton transfer finish, then plan around the open carton at the stop where it stands.
    Returns True when it stands at the packing station (else it waits at the pre-station)."""
    if ctx.pkt.station.get("carton_advancing"):
        yield from wait_status(ctx, "carton_at_station")
    at_station = ctx.pkt.station.get("carton_at_station")
    line = ctx.cfg["line"]
    ctx.ac.set_carton(carton, "open", y=line["nest_y"] if at_station else line["pre_y"])
    return at_station


def let_go(ctx, sides, gap):
    """Release an item standing on its seat: open to `gap`, rise 0.12 m, open fully."""
    ctx.hold_armed = False
    ctx.ac.sync(*sides)
    for s in sides:
        ctx.ac.grip_open(s, gap)
    yield from wait(ctx, 1.0)
    for s in sides:
        ctx.ac.payload[s] = 0.0
    yield from movel(ctx, {s: raised(ctx.ac.tcp(s), 0.12) for s in sides}, vmax=0.08, flip_ok=False)
    for s in sides:
        ctx.ac.grip_open(s)
    ctx.held.clear()


# ------------------------------------------------------------------------------------------------ cushions
PLATE_TOP_PREGRASP_GAP = 0.054
PLATE_TOP_GRASP_SPEED = 0.03
PLATE_TOP_RELEASE_CLEARANCE = 0.010
PLATE_TOP_RETRY_GAP = 0.038
PLATE_TOP_RETRY_OFFSET = 0.004
VASE_TOP_WALL_MARGIN = 0.001
VASE_TOP_RELEASE_TOL = 0.002
VASE_TOP_LIP_MARGIN = 0.003
VASE_TOP_SLOW_ZONE = 0.030
VASE_TOP_DESCENT_SPEED = 0.010
VASE_TOP_TOUCH_N = 2.5
VASE_TOP_DOWN_LEAD = 0.0007


def cushion_T(x, y, z_bottom, yaw_deg):
    """World pose of an insert's frame (origin on its bottom face, x along the insert's x)."""
    return mink.SE3.from_rotation_and_translation(mink.SO3.from_z_radians(np.radians(yaw_deg)),
                                                  np.array([x, y, z_bottom]))


def web_grasp(cfg, carton, role):
    """TCP pose of the grasp on the finger web of an insert lying in its bin."""
    p, closing = web_pose(cfg, carton, role)
    return pose([p[0], p[1], p[2] - cfg["cushions"]["web"]["depth"] / 2], DOWN, closing)


def pick_cushion(ctx, carton, role):
    """Pick the carton's insert of `role` from its bin with the arm on that side of the cell. Returns (through
    ctx.held) the insert's pose in the TCP frame: the placement target follows from it exactly, whichever way the
    symmetric gripper happened to take hold."""
    cfg, side = ctx.cfg, SIDE_OF_ROLE[role]
    T = web_grasp(cfg, carton, role)
    plate_top = carton == "A" and role == "top"
    above = pose(T.translation() + [0, 0, 0.12], DOWN, T.rotation().as_matrix()[:, 1])
    yield from move_to(ctx, {side: above})
    if plate_top:
        ctx.ac.grip_open(side, PLATE_TOP_PREGRASP_GAP)
        yield from wait(ctx, 0.8)
    yield from movel(ctx, {side: T}, vmax=PLATE_TOP_GRASP_SPEED if plate_top else 0.1)
    ctx.ac.grip_to(side, 2 * cfg["cushions"]["web"]["half"], FORCE["CUSHION"])
    yield from wait(ctx, 1.0)
    if plate_top and ctx.ac.gap(side) < PLATE_TOP_RETRY_GAP:
        ctx.ac.sync(side)
        ctx.ac.grip_open(side, PLATE_TOP_PREGRASP_GAP)
        yield from wait(ctx, 0.8)
        current = ctx.ac.tcp(side)
        up = with_translation(current, np.array([*current.translation()[:2], above.translation()[2]]))
        yield from movel(ctx, {side: up}, vmax=PLATE_TOP_GRASP_SPEED, flip_ok=False)
        retry = with_translation(T, T.translation() + [0, PLATE_TOP_RETRY_OFFSET, 0])
        yield from movel(ctx, {side: retry}, vmax=PLATE_TOP_GRASP_SPEED)
        ctx.ac.grip_to(side, 2 * cfg["cushions"]["web"]["half"], FORCE["CUSHION"])
        yield from wait(ctx, 1.0)
        if ctx.ac.gap(side) < PLATE_TOP_RETRY_GAP:
            raise GripLost(f"{side} gripper did not grasp the top cushion web")
    bx, by, byaw = cfg["cushions"]["bins"][carton][role]
    ctx.held[side] = ctx.ac.tcp(side).inverse() @ cushion_T(bx, by, 0.005, byaw)       # insert in the TCP frame
    ctx.ac.payload[side] = 0.0
    yield from movel(ctx, {side: above}, vmax=0.15, flip_ok=False)


def _lower_vase_top(ctx, side, target):
    p = target.translation()
    start = with_translation(target, p + [0, 0, VASE_TOP_SLOW_ZONE])
    yield from movel(ctx, {side: start}, vmax=0.08, flip_ok=False)
    baseline = ctx.ac.env_force(side)[2]
    tick_depth = VASE_TOP_DESCENT_SPEED * ctx.dt
    for k in range(1, int(np.ceil(VASE_TOP_SLOW_ZONE / tick_depth)) + 1):
        load = ctx.ac.env_force(side)[2] - baseline
        if load > VASE_TOP_TOUCH_N:
            ctx.ac.sync(side)
            yield from movel(ctx, {side: start}, vmax=VASE_TOP_DESCENT_SPEED, flip_ok=False)
            raise MotionFailed(f"B top cushion hit an obstruction ({load:.1f} N)")
        point = p + [0, 0, max(0.0, VASE_TOP_SLOW_ZONE - k * tick_depth)]
        ctx.ac.track({side: with_translation(target, point)},
                     max_down_lead=VASE_TOP_DOWN_LEAD)
        yield
    load = ctx.ac.env_force(side)[2] - baseline
    if load > VASE_TOP_TOUCH_N or ctx.ac.tcp(side).translation()[2] - p[2] > VASE_TOP_RELEASE_TOL:
        ctx.ac.sync(side)
        yield from movel(ctx, {side: start}, vmax=VASE_TOP_DESCENT_SPEED, flip_ok=False)
        raise MotionFailed(f"B top cushion did not reach its release pose ({load:.1f} N)")


def place_cushion(ctx, carton, role, y, z_bottom, press=0.0, xy=None):
    """Carry the held insert over the carton standing at line position y, put it down, bottom face at z_bottom, aligned
    with the carton, and let go. press > 0: press it down with that force (admittance) before letting go."""
    cfg, side = ctx.cfg, SIDE_OF_ROLE[role]
    x, y = (cfg["line"]["x"], y) if xy is None else xy
    T = cushion_T(x, y, z_bottom, 0.0) @ ctx.held[side].inverse()
    p = T.translation()
    over = with_translation(T, np.array([p[0], p[1], SAFE_Z]))
    yield from move_to(ctx, {side: over}, flip_ok=False)
    if carton == "B" and role == "top":
        yield from _lower_vase_top(ctx, side, T)
    else:
        yield from movel(ctx, {side: T}, vmax=0.08, flip_ok=False)
    if press > 0:
        adm = Admittance(D=1500.0, xmax=0.01, enabled=ctx.admittance)
        for _ in range(int(2.0 / ctx.dt)):
            x = adm.step(ctx.ac.env_force(side)[2], press, ctx.dt)
            ctx.ac.track({side: with_translation(T, p - [0, 0, x])})
            yield
    ctx.ac.sync(side)
    ctx.ac.grip_open(side, 2 * cfg["cushions"]["web"]["half"] + 0.015)
    yield from wait(ctx, 0.8)
    yield from movel(ctx, {side: over}, vmax=0.15, flip_ok=False)
    ctx.ac.grip_open(side)
    del ctx.held[side]


def place_bottom_cushion(ctx, carton):
    """Step 1: the right arm lays the carton's bottom insert into the empty carton waiting at the pre-station."""
    cfg = ctx.cfg
    ctx.step_name = "STEP1_BOTTOM_CUSHION"
    ctx.ac.set_carton(carton, "open", y=cfg["line"]["pre_y"])
    yield from pick_cushion(ctx, carton, "bottom")
    yield from place_cushion(ctx, carton, "bottom", cfg["line"]["pre_y"], insert_floor_z(cfg, carton) + 0.02, press=0.0)
    yield from home(ctx, ("right",))


# ------------------------------------------------------------------------------------------------ PLATE: slide + pinch
PLATE_PRESS_Y = 0.07      # fingertip press points either side of the plate centre line (keeps the wrists apart)
PINCH_Y = 0.085           # measured edge pinch points, kept inside the 0.22 m plate width at yaw limits
PINCH_PSI = np.radians(20.0)   # the two grippers' approach directions are turned about z, fanned in (search_plate_branch: the
                               # only way the wrists stay apart through the 90 deg pitch on one arm branch)
F_PRESS = 5.0             # N per fingertip during the top-press drag
SLIDE_HOVER_Z = 0.05
SLIDE_PRESS_INSET = 0.028
SLIDE_TOUCH_N = 1.5
SLIDE_DESCENT_SPEED = 0.003
SLIDE_FAST_DESCENT_SPEED = 0.008
SLIDE_SLOW_ZONE_Z = 0.039
SLIDE_ADM_STIFFNESS = 250.0
SLIDE_ADM_DEPTH = 0.0045
SLIDE_MAX_SPEED = 0.019
SLIDE_MIN_SPEED = 0.012
SLIDE_PRESS_MAX_X = 0.459
SLIDE_REGRIP_OFFSET = 0.044
SLIDE_JOINT_LEAD = 0.025  # rad, maintain contact against the stopped belt
SLIDE_EDGE_JOINT_LEAD = 0.018  # rad, limit servo windup once the plate overhangs the bench
SLIDE_SUPPORT_MARGIN = 0.010
SLIDE_PINCH_CLEARANCE = 0.008
SLIDE_EDGE_TOL = 0.006
SLIDE_REGRASP_MARGIN = 0.006
SLIDE_YAW_MARGIN_DEG = 0.5
PINCH_EDGE_INSET = 0.010
PLATE_PINCH_RELEASE_GAP = 0.010
PLATE_PINCH_RETREAT_SPEED = 0.03
PLATE_LIFT_Z = 0.15
OVERHANG = 0.055          # plate edge overhang past the bench edge after the slide
SLIP_GAIN = 0.35          # plate displacement / fingertip displacement while dragging
SLIP_GAIN_BENCH = 0.16    # the plate moves less per fingertip displacement on the fixed bench
SIDES = ("left", "right")
SLIDE_SOFT_LANDING_SPEED = 0.002
SLIDE_PRELOAD_S = 0.28
SLIDE_LOAD_RAMP_S = 0.6
SLIDE_DOWN_LEAD = 0.0015
SLIDE_EDGE_DOWN_LEAD = 0.00025
SLIDE_LEAD_BLEND = 0.030
SLIDE_TIMEOUT_PER_ROUND = 25.0


def _slide_edge_error(cfg, x, yaw):
    hx, hy = (v / 2 for v in cfg["items"]["PLATE"]["size"][:2])
    edge = cfg["table"]["edge_x"]
    c, s = np.cos(yaw), abs(np.sin(yaw))
    corner_x = x - hx * c - hy * s
    pinch_x = x - (hx - PINCH_EDGE_INSET) * c + PINCH_Y * s
    error = max(corner_x - (edge - OVERHANG), pinch_x - (edge - SLIDE_PINCH_CLEARANCE) + SLIDE_EDGE_TOL)
    return error, pinch_x


def slide_to_edge(ctx, max_rounds=5, regrasp=False):
    """Step 2a: both closed fingertips press the plate top (admittance, F_PRESS each) and drag it towards the robot until
    its near edge overhangs the bench edge by OVERHANG, differential drag corrects the yaw and a common lateral drag
    centres it on the cell axis. While the hands are over the belt vision is frozen: the plate pose is carried by dead
    reckoning from the fingertips' measured motion. Afterwards both hands leave the view, the camera measures the plate
    again and the slide is repeated if the result is outside tolerance (also if a fingertip slipped off)."""
    ctx.step_name = "STEP2_SLIDE_TO_EDGE"
    cfg, est = ctx.cfg, ctx.est
    for s in SIDES:
        ctx.ac.grip_to(s, 0.0, FORCE["PLATE"])
    edge = cfg["table"]["edge_x"]
    half_plate = cfg["items"]["PLATE"]["size"][0] / 2
    bench_x = cfg["infeed"]["x"][0] + half_plate
    yaw_limit = np.radians(cfg["infeed"]["yaw_deg"] + SLIDE_YAW_MARGIN_DEG)
    extra_overhang = SLIDE_REGRASP_MARGIN if regrasp else 0.0
    for rnd in range(max_rounds + 1):
        yield from wait(ctx, 1.0)                           # vision is live again (hands are at home / away)
        yield from ctx.wait_sensor(lambda: vision_fresh(ctx), "slide resurvey", "resurvey")
        x, y, yaw = est.pose
        e_over, _ = _slide_edge_error(cfg, x, yaw)
        e_over += extra_overhang
        ctx.log("slide round", n=rnd, x=round(float(x), 3), y=round(float(y), 3), yaw_deg=round(float(np.degrees(yaw)), 1), e_over=round(float(e_over), 3))
        if e_over < SLIDE_EDGE_TOL and abs(yaw) <= yaw_limit and abs(y) < 0.008:
            ctx.log("plate at the edge", edge_error=round(float(e_over), 3),
                    yaw_deg=round(float(np.degrees(yaw)), 1), y=round(float(y), 3))
            return
        if rnd == max_rounds:
            break
        offset = -SLIDE_PRESS_INSET if rnd == 0 else SLIDE_REGRIP_OFFSET
        press_x = min(x + offset, SLIDE_PRESS_MAX_X)
        pts = {s: np.array([press_x, y + sg * PLATE_PRESS_Y]) for s, sg in (("left", 1), ("right", -1))}
        yield from move_to(ctx, {s: pose([*pts[s], 0.10], DOWN, X) for s in SIDES}, T=3.0,
                           sequential_fallback=True)
        yield from movel(ctx, {s: pose([*pts[s], SLIDE_HOVER_Z], DOWN, X) for s in SIDES}, vmax=0.06)
        adm = {s: Admittance(D=600.0, K=SLIDE_ADM_STIFFNESS, xmax=SLIDE_ADM_DEPTH, tau=0.03,
                             enabled=ctx.admittance) for s in SIDES}
        z, xy = {s: SLIDE_HOVER_Z for s in SIDES}, {s: pts[s].copy() for s in SIDES}
        state, lost, z_contact = "descend", {s: 0.0 for s in SIDES}, {}
        contact_time = None
        deadline = ctx.t + SLIDE_TIMEOUT_PER_ROUND
        prev = {s: ctx.ac.tcp(s).translation()[:2].copy() for s in SIDES}
        while True:
            if ctx.t > deadline:
                ctx.log("slide round timed out", round=rnd)
                break
            x, y, yaw = est.pose
            e_over, pinch_x = _slide_edge_error(cfg, x, yaw)
            e_over += extra_overhang
            fz = {s: ctx.ac.env_force(s)[2] for s in SIDES}
            blend = minjerk((pinch_x - edge + SLIDE_SUPPORT_MARGIN) / SLIDE_LEAD_BLEND)
            joint_lead = SLIDE_EDGE_JOINT_LEAD + (SLIDE_JOINT_LEAD - SLIDE_EDGE_JOINT_LEAD) * blend
            if state == "descend":
                for s in SIDES:
                    if s in z_contact:
                        continue
                    if fz[s] > SLIDE_TOUCH_N:
                        ctx.ac.sync(s)
                        z[s] = z_contact[s] = float(ctx.ac.tcp(s).translation()[2])
                    else:
                        speed = SLIDE_FAST_DESCENT_SPEED if z[s] > SLIDE_SLOW_ZONE_Z else SLIDE_DESCENT_SPEED
                        z[s] -= speed * ctx.dt
                if len(z_contact) == len(SIDES):
                    state = "preload"
                    contact_time = ctx.t
            else:
                elapsed = ctx.t - contact_time
                load = SLIDE_TOUCH_N + (F_PRESS - SLIDE_TOUCH_N) * minjerk(elapsed / SLIDE_LOAD_RAMP_S)
                for s in SIDES:
                    old = adm[s].x
                    adm[s].step(fz[s], load, ctx.dt)
                    if fz[s] < SLIDE_TOUCH_N:
                        adm[s].x = min(adm[s].x, old + SLIDE_SOFT_LANDING_SPEED * ctx.dt)
                    z[s] = z_contact[s] - adm[s].x
                    lost[s] = lost[s] + ctx.dt if fz[s] < 1.0 else 0.0
                if elapsed >= SLIDE_PRELOAD_S:
                    state = "drag"
                if max(lost.values()) > 0.8:
                    ctx.log("fingertip slipped off the plate", round=rnd)
                    break
            if state == "drag":
                if min(p[0] for p in xy.values()) <= edge + SLIDE_SUPPORT_MARGIN:
                    break
                v = float(np.clip(1.5 * e_over, SLIDE_MIN_SPEED, SLIDE_MAX_SPEED)) if e_over > 0.003 else 0.0
                dlim = min(v, 0.010) if v > 0 else 0.005
                dv = float(np.clip(-0.15 * yaw, -dlim / 2, dlim / 2))
                vy = float(np.clip(-1.0 * y, -0.010, 0.010))
                xy["left"][0] -= (v + dv) * ctx.dt
                xy["right"][0] -= (v - dv) * ctx.dt
                for s in SIDES:
                    xy[s][1] += vy * ctx.dt
                if e_over < 0.003 and abs(yaw) <= yaw_limit and abs(y) < 0.005:
                    break
            # Reduce normal servo lead once the plate's near edge overhangs.
            down_lead = np.interp(x, [edge + half_plate - SLIDE_LEAD_BLEND, edge + half_plate],
                                  [SLIDE_EDGE_DOWN_LEAD, SLIDE_DOWN_LEAD])
            ctx.ac.track({s: pose([*xy[s], z[s]], DOWN, X) for s in SIDES},
                         max_lead=joint_lead, max_down_lead=down_lead)
            yield
            now = {s: ctx.ac.tcp(s).translation()[:2].copy() for s in SIDES}
            if state == "drag":                              # dead reckoning from the fingertips' own motion
                d = {s: now[s] - prev[s] for s in SIDES}
                slip_x = SLIP_GAIN_BENCH if x <= bench_x else SLIP_GAIN
                est.push((slip_x * (d["left"][0] + d["right"][0]) / 2, SLIP_GAIN * (d["left"][1] + d["right"][1]) / 2),
                         -SLIP_GAIN * (d["left"][0] - d["right"][0]) / (2 * PLATE_PRESS_Y))
            prev = now
        ctx.ac.sync(*SIDES)
        yield from movel(ctx, {s: pose([*ctx.ac.tcp(s).translation()[:2], 0.13], DOWN, X) for s in SIDES}, T=1.0)
        yield from home(ctx, SIDES)
    for s in SIDES:
        ctx.ac.grip_open(s)
    raise MotionFailed("slide-to-edge: plate not at the edge after the allowed rounds")


def _rot_z(yaw):
    """Rotation about z as an explicit matrix (kept: mink's quaternion route differs in the last bit)."""
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


class GripLost(MotionFailed):
    """A gripper closed on nothing, or the item slipped out."""


def check_grip(ctx, item, tol=(0.6, 1.25)):
    """After closing: both jaw gaps must match the item's thickness (a gripper that closed on nothing reads ~0)."""
    for s in SIDES:
        g = ctx.ac.gap(s)
        if not gap_ok(g, item, tol):
            raise GripLost(f"{s} gripper gap {g * 1e3:.1f} mm, expected about {item * 1e3:.0f} mm")


def pinch_plate(ctx):
    """Step 2b: horizontal two-hand pinch of the overhanging near edge, then lift. Poses come from the measured plate
    pose (hands are out of view, so the vision estimate is live)."""
    ctx.step_name = "STEP2_PINCH"
    cfg, est = ctx.cfg, ctx.est
    P = cfg["items"]["PLATE"]["size"]
    yield from locate_open_carton(ctx, "A")
    for s in SIDES:
        ctx.ac.grip_open(s)
    yield from wait(ctx, 0.8)
    x, y, yaw = est.pose
    R = _rot_z(yaw)
    ex = R @ np.array(X, float)

    def pinch_at(back):
        out = {}
        for s, sg in (("left", 1), ("right", -1)):
            p = np.array([x, y, 0.0]) + R @ np.array([-P[0] / 2 + PINCH_EDGE_INSET, sg * PINCH_Y, 0.0])
            p[2] = P[2] / 2
            e = _rot_z(-sg * PINCH_PSI) @ ex                       # approach direction of this hand
            out[s] = pose(p - e * back, e, Z)
        return out

    approach = pinch_at(0.07)
    seeds = [{sd: np.array(q) for sd, q in cfg["taught"]["plate_pinch"].items()}]
    yield from move_to(ctx, approach, seeds=seeds, order=SIDES)
    yield from movel(ctx, pinch_at(0.0), vmax=0.06)
    for s in SIDES:
        ctx.ac.grip_to(s, P[2], FORCE["PLATE"])
    yield from wait(ctx, 1.0)
    try:
        check_grip(ctx, P[2])
    except GripLost:
        ctx.ac.sync(*SIDES)
        for side in SIDES:
            ctx.ac.grip_open(side, P[2] + PLATE_PINCH_RELEASE_GAP)
        yield from wait(ctx, 0.5)
        yield from movel(ctx, approach, vmax=PLATE_PINCH_RETREAT_SPEED)
        raise
    ctx.hold_armed = True
    T_plate = mink.SE3.from_rotation_and_translation(mink.SO3.from_z_radians(yaw), np.array([x, y, P[2] / 2]))
    ctx.held = {s: ctx.ac.tcp(s).inverse() @ T_plate for s in SIDES}        # plate frame in each TCP frame
    ctx.log("pinched", gap_mm={s: round(ctx.ac.gap(s) * 1e3, 1) for s in SIDES})
    yield from movel(ctx, {s: raised(T, PLATE_LIFT_Z) for s, T in pinch_at(0.0).items()}, vmax=0.08, flip_ok=False)
    yield from wait(ctx, 0.6)
    for s in SIDES:
        measure_payload(ctx, s)
    ctx.log("lifted", payload_N={s: round(ctx.ac.payload[s], 1) for s in SIDES})


def hang_plate(ctx):
    """Step 2c: both hands pitch their wrists 90 deg about the pinch line while
    rising (one continuous Cartesian path, SLERP + straight line, shared time base: the plate is rigid between the two
    hands, so no joint-space switching while holding): it ends up hanging vertically below the grippers. Then the carton
    is called to the station."""
    ctx.step_name = "STEP2_HANG"
    lift = {s: ctx.ac.tcp(s) for s in SIDES}
    ctx.plate_lift = lift
    Ry = mink.SO3.from_y_radians(np.radians(90.0))
    hang = {s: mink.SE3.from_rotation_and_translation(Ry @ T.rotation(), T.translation() + [-0.01, 0, 0.15])
            for s, T in lift.items()}
    yield from movel(ctx, hang, vmax=0.06, flip_ok=False)
    yield from wait(ctx, 0.5)
    # the carton is called only once the hands hang clear above the line: called earlier, a protective stop during the
    # rise leaves a gripper low in its path and the carton runs into it
    yield from call_carton(ctx)
    yield from wait_status(ctx, "carton_at_station")
    ctx.log("plate hanging", tcp_z=round(float(ctx.ac.tcp("left").translation()[2]), 3))


def touch_down(ctx, targets, v=0.02, f_stop=4.0, max_drop=0.06, load_sides=None):
    """Lower both hands straight down from `targets` ({side: SE3}) at v until the wrist F/Ts see the load come off
    (plate/vase touching the seat) with f_stop total, or max_drop is used up. Returns the drop actually made."""
    load_sides = targets if load_sides is None else load_sides
    drop = 0.0
    while drop < max_drop:
        drop += v * ctx.dt
        f = sum(ctx.ac.env_force(s)[2] for s in load_sides)
        if f > f_stop:
            break
        ctx.ac.track({s: raised(T, -drop) for s, T in targets.items()})
        yield
    ctx.log("touch-down", drop=round(drop, 3), force=round(f, 1))
    return drop


def insert_plate(ctx):
    """Step 3 (PLATE): carry the hanging plate over the carton at the station and lower it into the bottom insert's slot.
    Touch-down is detected on the wrist F/T; the hands then open a little and go up."""
    ctx.step_name = "STEP3_INSERT_PLATE"
    cfg = ctx.cfg
    L, P = cfg["line"], cfg["items"]["PLATE"]["size"]
    ctx.ac.set_carton("A", "open", y=L["nest_y"])
    Ry = mink.SO3.from_y_radians(np.radians(90.0))
    slot_bottom = insert_floor_z(cfg, "A") + 0.005             # slot floor of the bottom insert
    def target(z_center):
        T_plate = mink.SE3.from_rotation_and_translation(Ry, np.array([L["x"], L["nest_y"], z_center]))
        return {s: T_plate @ ctx.held[s].inverse() for s in SIDES}
    z_seat = slot_bottom + P[0] / 2
    over = target(z_seat + 0.17)
    yield from movel(ctx, over, vmax=0.10, flip_ok=False)
    yield from movel(ctx, target(z_seat + 0.02), vmax=0.05, flip_ok=False)
    yield from touch_down(ctx, target(z_seat + 0.02), v=0.015, f_stop=3.0, max_drop=0.05)
    yield from let_go(ctx, SIDES, P[2] + 0.014)
    yield from home(ctx)


# ------------------------------------------------------------------------------------------------ VASE: grasp + insert
BRACE_F = 2.0             # N, the bracing hand's fingertips against the vase belly
NECK_Z = 0.132            # TCP height of the neck pinch above the vase foot
BRACE_D = 800.0           # N s/m, admittance damping of the brace approach
BRACE_T = 6.0             # s, time allowed to establish the brace force
BRACE_Z = 0.08            # TCP height of the bracing fingertips on the belly
BRACE_CLOSE = X           # closing axis of the bracing hand
BRACE_TRAVEL = 0.03
BRACE_CARRY_TRAVEL = 0.008
BRACE_CARRY_K = 250.0
BRACE_CARRY_D = 150.0
BRACE_CARRY_FORCE = 0.8
BRACE_CARRY_SPEED = 0.10
BRACE_LOST_N = 0.35
BRACE_UNLOAD_DWELL = 0.60
BRACE_CONTACT_DWELL = 0.20
BRACE_RECONTACT_SPEED = 0.001
BRACE_RECONTACT_TRAVEL = 0.002
BRACE_RECONTACT_TIMEOUT = 2.0
VASE_LIFT = 0.10
OVER_CARTON = 0.015      # foot clearance above the major flap tips
VASE_SEAT_CLEARANCE = 0.02
VASE_SEAT_TRAVEL = 0.05
VASE_SEAT_SPEED = 0.012
VASE_SEAT_TOUCH_N = 2.0


def vase_carton_heights(cfg):
    d = carton_dims(cfg, "B")
    rim = cfg["line"]["z"] + d["ztop"]
    tips = rim + d["t"] + d["fd"] * np.sin(np.radians(cfg["cartons"]["crease"]["rest0_deg"]))
    seat = insert_floor_z(cfg, "B") + 0.02
    return rim, tips, seat


def grasp_vase(ctx):
    """Step 2 (VASE): the left hand pinches the neck from above, the right hand puts its closed fingertips against the
    belly from the -y side (the eccentric centre of mass would swing a vase held by the neck alone; the brace gives the
    counter-moment). Both lift together; the bracing hand keeps a light force on the belly while rising."""
    ctx.step_name = "STEP2_GRASP_VASE"
    cfg, est = ctx.cfg, ctx.est
    v = cfg["items"]["VASE"]
    V, brace = 2 * v["neck_r"], v["belly_r"] + 0.013
    yield from locate_open_carton(ctx, "B")
    ctx.ac.grip_open("left")
    ctx.ac.grip_to("right", 0.0, FORCE["VASE"])
    yield from wait(ctx, 0.8)
    vx, vy, _ = est.pose
    seeds = [{sd: np.array(q) for sd, q in cfg["taught"]["vase_grasp"].items()}]
    yield from move_to(ctx, {"left": pose([vx, vy, NECK_Z + 0.12], DOWN, X),
                             "right": pose([vx, vy - brace - 0.07, BRACE_Z], Y, BRACE_CLOSE)}, seeds=seeds)
    yield from movel(ctx, {"left": pose([vx, vy, NECK_Z], DOWN, X), "right": pose([vx, vy - brace - 0.004, BRACE_Z], Y, BRACE_CLOSE)},
                     vmax=0.05, flip_ok=False)
    ctx.ac.grip_to("left", V, FORCE["VASE"])
    yield from wait(ctx, 1.0)
    if not gap_ok(ctx.ac.gap("left"), V, (0.6, 1.3)):
        raise GripLost(f"neck gripper gap {ctx.ac.gap('left') * 1e3:.1f} mm, expected about {V * 1e3:.0f} mm")
    adm = Admittance(D=BRACE_D, xmax=BRACE_TRAVEL, enabled=ctx.admittance)
    base = ctx.ac.tcp("right")
    f = 0.0
    for _ in range(int(BRACE_T / ctx.dt)):
        f = -ctx.ac.env_force("right")[1]
        x = adm.step(f, BRACE_F, ctx.dt)
        ctx.ac.track({"right": base @ mink.SE3.from_translation(np.array([0, 0, x]))})
        yield
        if f > 0.8 * BRACE_F:
            break
    if f < 0.5 * BRACE_F:
        raise GripLost(f"brace not established: {f:.2f} N on the belly after {BRACE_T:.0f} s")
    ctx.held = {"left": ctx.ac.tcp("left").inverse() @ mink.SE3.from_translation(np.array([vx, vy, 0.0])),
                "rel_right": ctx.ac.tcp("left").inverse() @ ctx.ac.tcp("right")}
    ctx.hold_armed = True
    ctx.brace_armed = True
    left0, T = ctx.ac.tcp("left"), 2.5
    ctx.vase_pick = left0
    n = int(T / ctx.dt)
    for k in range(1, n + int(0.6 / ctx.dt) + 1):
        dz = VASE_LIFT * minjerk(k / n)
        up = mink.SE3.from_translation(np.array([0, 0, dz]))
        x = adm.step(-ctx.ac.env_force("right")[1], BRACE_F, ctx.dt)
        ctx.ac.track({"left": up @ left0, "right": up @ base @ mink.SE3.from_translation(np.array([0, 0, x]))})
        yield
    ctx.log("vase lifted", payload_N=round(measure_payload(ctx, "left"), 1),
            brace_N=round(float(-ctx.ac.env_force("right")[1]), 1))


def withdraw_vase_brace(ctx):
    line = ctx.cfg["line"]
    away = pose([line["x"], line["nest_y"] - 0.16, 0.20], Y, BRACE_CLOSE)
    ctx.brace_armed = False
    ctx.log("vase brace withdrawing")
    yield from movel(ctx, {"right": away}, vmax=0.10, flip_ok=False)


def _carry_vase(ctx, goal):
    left = ctx.ac.tcp("left")
    rel = ctx.held["rel_right"]
    adm = Admittance(D=BRACE_CARRY_D, K=BRACE_CARRY_K, xmax=BRACE_CARRY_TRAVEL, enabled=ctx.admittance)
    low_time = good_time = 0.0
    search_start = None
    offset = float((ctx.ac.tcp("right").translation() - (left @ rel).translation())[1])
    adm.reset(offset)
    right = ctx.ac.tcp("right")
    duration = max(duration_for(left, goal, vmax=BRACE_CARRY_SPEED),
                   duration_for(right, goal @ rel, vmax=BRACE_CARRY_SPEED))
    end = max(1, int(duration / ctx.dt))
    settle = end + int(0.2 / ctx.dt)
    segment = Segment(left, goal, duration)
    tick = 0
    wait_started = ctx.t
    while tick < settle or search_start is not None or not ctx.pkt.station["carton_at_station"]:
        force = -ctx.ac.env_force("right")[1]
        correction = adm.step(force, BRACE_CARRY_FORCE, ctx.dt)
        loaded = adm.f is not None and adm.f >= BRACE_LOST_N
        low_time = 0.0 if force >= BRACE_LOST_N else low_time + ctx.dt
        if search_start is None and low_time >= BRACE_UNLOAD_DWELL:
            search_start = ctx.t, offset
            ctx.log("vase brace recontact started", force_N=round(float(force), 2))
        if tick < settle:
            # Sample the original trajectory clock until a sustained unloading needs a stop.
            advance = tick + int(search_start is None)
        else:
            advance = tick
        if search_start is None:
            offset = correction
        else:
            start_t, start_offset = search_start
            good_time = good_time + ctx.dt if loaded else 0.0
            if good_time >= BRACE_CONTACT_DWELL:
                adm.x = offset
                search_start = None
                good_time = 0.0
                ctx.log("vase brace contact restored", offset_mm=round(offset * 1000, 2))
            elif ctx.t - start_t >= BRACE_RECONTACT_TIMEOUT:
                raise GripLost("right brace could not re-establish contact")
            elif not loaded:
                limit = min(BRACE_CARRY_TRAVEL, start_offset + BRACE_RECONTACT_TRAVEL)
                offset = min(limit, offset + ctx.dt * BRACE_RECONTACT_SPEED)
        tick = advance
        left = segment.at(tick * ctx.dt if tick <= end else duration)
        shift = mink.SE3.from_translation(np.array([0, offset, 0]))
        ctx.ac.track({"left": left, "right": shift @ left @ rel})
        if ctx.t - wait_started > STATION_TIMEOUT:
            raise StationTimeout(f"PLC status carton_at_station not reached within {STATION_TIMEOUT} s")
        yield


def insert_vase(ctx):
    """Step 3 (VASE): carry it braced to a stop over the carton at the station (foot above the open flaps), retract the
    brace there (a pure vertical descent needs no side support, and the brace hand never enters between the flaps),
    lower the foot into the bottom insert's recess until the neck hand's F/T feels the load come off, let go."""
    ctx.step_name = "STEP3_INSERT_VASE"
    cfg = ctx.cfg
    L = cfg["line"]
    yield from call_carton(ctx)
    ctx.ac.set_carton("B", "open", y=L["nest_y"])
    rim, tips, z_seat = vase_carton_heights(cfg)

    def left_at(z_foot):
        return pose([L["x"], L["nest_y"], z_foot + NECK_Z], DOWN, X)

    yield from _carry_vase(ctx, left_at(tips + OVER_CARTON))
    yield from withdraw_vase_brace(ctx)
    yield from wait(ctx, 0.5)
    measure_payload(ctx, "left")
    approach = left_at(z_seat + VASE_SEAT_CLEARANCE)
    yield from movel(ctx, {"left": approach}, vmax=0.03, flip_ok=False)
    yield from touch_down(ctx, {"left": approach}, v=VASE_SEAT_SPEED,
                          f_stop=VASE_SEAT_TOUCH_N, max_drop=VASE_SEAT_TRAVEL)
    yield from release_vase(ctx)


def release_vase(ctx):
    """Release the neck inside the carton with just enough opening to clear the lip."""
    yield from let_go(ctx, ("left",), 2 * ctx.cfg["items"]["VASE"]["neck_r"] + 0.012)
    ctx.ac.grip_open("right")


def place_top_cushion(ctx, carton):
    """Step 4: the left arm lays the top insert over the product standing in the carton at the station (PLATE: the
    inverted U slot takes the plate's upper edge). The insert is let go 5 mm above its seat."""
    cfg = ctx.cfg
    L, P = cfg["line"], cfg["items"]["PLATE"]["size"]
    ctx.step_name = "STEP4_TOP_CUSHION"
    ctx.ac.set_carton(carton, "open", y=L["nest_y"])
    yield from home(ctx, ("right",))                       # the other hand must not hover over the carton
    yield from pick_cushion(ctx, carton, "top")
    xy = None
    if carton == "A":
        z_bottom = insert_floor_z(cfg, carton) + 0.005 + P[0] - (cfg["cushions"]["thickness"] - 0.005)
    else:
        image, depth = yield from ctx.inspect_frame("B top cushion lip alignment")
        lip = ctx.est.vase_lip(image, depth) if depth is not None else None
        if lip is None:
            raise MotionFailed("VASE lip geometry unavailable for top cushion")
        centre = np.array([L["x"], L["nest_y"]])
        travel = cfg["cushions"]["wall_clearance"] - VASE_TOP_WALL_MARGIN
        xy = centre + np.clip(lip - centre, -travel, travel)
        residual = float(np.max(abs(lip - xy)))
        ctx.log("B top cushion alignment", lip_xy=lip.round(4).tolist(), target_xy=xy.round(4).tolist(),
                residual_mm=round(residual * 1000, 2))
        if residual + VASE_TOP_LIP_MARGIN >= cfg["cushions"]["vase_lip_clearance"]:
            raise MotionFailed(f"VASE lip outside the top cushion clearance ({residual * 1000:.1f} mm)")
        z_bottom = insert_floor_z(cfg, carton) + 0.01 + cfg["items"]["VASE"]["belly_z"][0] + 0.086
    clearance = 0.005 + (PLATE_TOP_RELEASE_CLEARANCE if carton == "A" else 0.0)
    yield from place_cushion(ctx, carton, "top", L["nest_y"], z_bottom + clearance, xy=xy)
    yield from home(ctx, ("left",))


# ------------------------------------------------------------------------------------------------ Step 5: flaps
TIP = 0.018               # closed fingertips reach this far beyond the TCP along the approach axis
FOLD_MARGIN = 1.25        # fold force over the board's crease memory at the end of the sweep
FLAP_CLEAR = 0.015        # m, fingertip stand-off before it reaches the flap
FLAP_TILT_TRANSITION = 0.5  # fraction of the sweep used to settle into the fold posture


class Flap:
    """Geometry of one flap of the carton at the station: hinge point H, outward horizontal direction u, hinge axis,
    flap depth fd. Angle a: 0 = lying closed towards the seam, 90 = vertical, grows opening outward."""

    def __init__(self, cfg, carton, kind, sign):
        L, d = cfg["line"], carton_dims(cfg, carton)
        z0 = L["z"]
        if kind == "minor":                       # on the +-y ends, hinge axis x
            self.H = np.array([L["x"], L["nest_y"] + sign * (d["iy"] / 2 + d["t"]), z0 + d["ztop"]])
            self.u, self.axis = np.array([0.0, sign, 0.0]), np.array([1.0, 0.0, 0.0])
        else:                                     # on the +-x walls, hinge axis y
            self.H = np.array([L["x"] + sign * (d["ix"] / 2 + d["t"]), L["nest_y"], z0 + d["ztop"] + d["t"] + 0.0005])
            self.u, self.axis = np.array([sign, 0.0, 0.0]), np.array([0.0, 1.0, 0.0])
        self.fd = d["fd"]

    def direction(self, a):                       # from the hinge along the flap
        return -np.cos(a) * self.u + np.sin(a) * np.array([0.0, 0.0, 1.0])

    def normal(self, a):                          # outer face normal
        return np.sin(a) * self.u + np.cos(a) * np.array([0.0, 0.0, 1.0])

    def tcp(self, a, offset, along=0.0, tilt=0.0, r=None):
        """TCP pose pushing the outer face at angle a: contact point at radius r along the flap (default 0.8 of its
        depth), `along` shifted along the hinge, normal offset `offset` (m, + outwards); approach = -normal turned by
        `tilt` about the hinge axis (taught per carton: it decides which arm configuration reaches the whole sweep)."""
        r = 0.8 * self.fd if r is None else r
        n, k = self.normal(a), self.axis
        appr = -n * np.cos(tilt) + np.cross(k, -n) * np.sin(tilt)
        p = self.H + r * self.direction(a) + along * k + (offset + TIP) * n
        return pose(p, appr, k)


FLAP_END_ANGLE = np.radians(-2.0)


def fold_force(cfg, fl):
    """Normal fingertip force (N) on flap `fl` while sweeping, from the board spec: the crease memory torque at the
    end of the sweep (stiffness x fold angle + crease friction) over the contact radius, with FOLD_MARGIN. A fixed
    4 N left the flap at 15-20 deg, short of the crease's yield angle, and it sprang back open."""
    cr = cfg["cartons"]["crease"]
    torque = cr["k"] * (np.radians(cr["rest0_deg"]) - FLAP_END_ANGLE) + cr["friction"]
    return FOLD_MARGIN * torque / (0.8 * fl.fd)


CREASE_SET_S = 1.5        # s: press-and-hold at the end of a fold, so the fingertip force builds up and sets the crease
CREASE_SET_D = 300.0      # N s/m: admittance damping of that hold (the sweep's 1500 lets the push grow only ~2 mm/s)


def sweep(ctx, jobs, tilt, entry_tilts, a0, T=6.0, a1=FLAP_END_ANGLE, set_crease=False):
    """Fold flaps with fingertips on their outer faces: jobs = {side: (Flap, along)}. Both hands share one time base;
    the normal offset of every fingertip is regulated by the admittance law to fold_force, so each hand follows its flap
    wherever the crease lets it lie. With set_crease the sweep ends with a press-and-hold at the end angle
    (CREASE_SET_S): a minor flap must stay down on its own until the majors close over it, while the majors are handed
    straight to the press-and-follow of Step 6."""
    adm = {s: Admittance(D=1500.0, xmax=0.03, tau=0.05, enabled=ctx.admittance) for s in jobs}
    push = {s: fold_force(ctx.cfg, fl) for s, (fl, _) in jobs.items()}
    retreat_limit = -0.010
    n, n_set = int(T / ctx.dt), int(CREASE_SET_S / ctx.dt) if set_crease else 0
    contact = {s: False for s in jobs}
    last = {}
    for k in range(1, n + n_set + 1):
        sp = min(k / n, 1.0)
        if k == n + 1:
            for a_ in adm.values():
                a_.D = CREASE_SET_D
        a = a0 + (a1 - a0) * minjerk(sp)
        settle = minjerk(sp / FLAP_TILT_TRANSITION)
        tg = {}
        for sd, (fl, along) in jobs.items():
            f = float(ctx.ac.env_force(sd) @ fl.normal(a))
            contact[sd] = contact[sd] or f > 1.0
            x = adm[sd].step(f, push[sd] if contact[sd] else 0.5, ctx.dt)
            if x < retreat_limit:
                x = retreat_limit
                adm[sd].x = x
            tool_tilt = entry_tilts[sd] + (tilt - entry_tilts[sd]) * settle
            tg[sd] = fl.tcp(a, FLAP_CLEAR - x, along, tool_tilt)
            last[sd] = dict(f=f, x=x, target=tg[sd])
        ctx.ac.track(tg)
        yield
    return dict(contact=contact, last=last, angle=a1)


def seam_hand_y(cfg, carton):
    """|y| of each hand on the major seam (left hand +y, right hand -y), Step 5 end = Step 6 press: the hands sit
    toward the flap ends so the two wrists stay apart over the narrow carton."""
    return cfg["fold"][carton]["majors"]["along"] * carton_dims(cfg, carton)["iy"]


def fold_flaps(ctx, carton):
    """Step 5: the flaps rest open at the erector's pre-break angle; nothing but the hands moves them. The two minor
    flaps are folded one hand at a time (left hand: +y end, then right hand: -y end) while the other arm waits at the
    ready posture: folded together the two wrists meet over the narrow carton. A folded minor yields its crease and
    stays low until the majors close over it. Then both hands come in for the two majors (assignment per carton, see
    config `fold`) and end on the seam at +-seam_hand_y, ready for the press-and-follow of Step 6."""
    ctx.step_name = "STEP5_FLAPS"
    cfg = ctx.cfg
    fc = cfg["fold"][carton]
    a0 = np.radians(cfg["cartons"]["crease"]["rest0_deg"])   # resting angle of the open (pre-broken) flaps
    for sd in SIDES:                                      # closed fingertips are the folding tool
        ctx.ac.grip_to(sd, 0.0, FORCE["CUSHION"])
    far_left = fc["majors"]["assign"] == "LF"
    minors = {"left": (Flap(cfg, carton, "minor", +1), 0.0), "right": (Flap(cfg, carton, "minor", -1), 0.0)}
    stages = [("minors", {sd: minors[sd]}) for sd in SIDES] + [
        ("majors", {"left": (Flap(cfg, carton, "major", +1 if far_left else -1), seam_hand_y(cfg, carton)),
                    "right": (Flap(cfg, carton, "major", -1 if far_left else +1), -seam_hand_y(cfg, carton))})]
    yield from home(ctx)
    for name, jobs in stages:
        tilt = np.radians(fc[name]["tilt"])
        entry_tilts = {sd: np.radians(fc[name].get(f"tilt_entry_{sd}", fc[name]["tilt"])) for sd in jobs}
        seed = [{sd: np.array(fc[name][sd]) for sd in jobs}]
        stand_off = FLAP_CLEAR + (0.01 if name == "minors" else 0.018)
        pre = {sd: fl.tcp(a0, stand_off, along, entry_tilts[sd]) for sd, (fl, along) in jobs.items()}
        order = tuple(sd for sd in fc[name].get("order", SIDES) if sd in jobs)
        # the planner sees the standing flaps as obstacles on the way in (a swinging arm must not knock them over); the
        # sweep itself touches them, so their keep-outs are off there
        ctx.ac.set_carton(carton, "open" if name == "minors" else "majors_standing", y=cfg["line"]["nest_y"])
        yield from wait(ctx, 0.5)
        # the sweep keeps the entry's tool orientation, so the 180 deg-turned grasp variant is not allowed here (with it
        # the wrist spun half a turn at the start of the sweep and swept a flap open)
        yield from move_to(ctx, pre, seeds=seed, order=order, flip_ok=False)
        ctx.ac.set_carton(carton, "majors_folded", y=cfg["line"]["nest_y"])
        sweep_diag = yield from sweep(ctx, jobs, tilt, entry_tilts, a0, set_crease=name == "minors")
        if name == "majors":
            seam = {}
            for sd in jobs:
                last = sweep_diag["last"][sd]
                err = float(np.linalg.norm(ctx.ac.tcp(sd).translation() - last["target"].translation()))
                seam[sd] = dict(err_mm=round(err * 1e3, 1), adm_x_mm=round(last["x"] * 1e3, 1),
                                 force_N=round(last["f"], 1))
            seam_ok = all(v["err_mm"] <= 8.0 and v["adm_x_mm"] > -9.9 and v["force_N"] < 12.0 for v in seam.values())
            ctx.log("major seam ready", seam=seam, seam_ok=seam_ok)
        else:                                             # clear the carton: rise, ready posture
            ctx.log("minor folded", side=next(iter(jobs)))
            yield from home(ctx, sides=tuple(jobs))
            yield from wait(ctx, 1.0)
    return seam_ok


RAIL_LIFT = 0.12
FRONT_RAIL_LIFT = 0.15      # the downstream (first-released) hand rises above the other wrist's corridor, both cartons
RAIL_LIFT_SPEED = 0.15
RAIL_TCP_TOL = 0.002
RAIL_FOLLOW_TIMEOUT = 7.0
RAIL_PRESS_N = 12.0


def step6_press_follow(ctx, carton):
    """Hand off the seam to the rails while both tools remain upstream of the lead-in."""
    ctx.step_name = "STEP6_PRESS_FOLLOW"
    cfg, line = ctx.cfg, ctx.cfg["line"]
    dims = carton_dims(cfg, carton)
    spread = seam_hand_y(cfg, carton)
    y_start = line["nest_y"]
    z_press = line["z"] + dims["closed_top"] + 0.021
    start = {sd: ctx.ac.tcp(sd) for sd in SIDES}
    y_offset = {"left": spread, "right": -spread}
    handoff_y = line["rail_hand_y"]
    force = {sd: Admittance(D=250.0, xmax=0.012, enabled=ctx.admittance) for sd in SIDES}
    advance = Admittance(D=150.0, xmax=0.05, enabled=ctx.admittance)
    push_lead = 0.06 if carton == "A" else 0.12

    def pressing(sd, y, load):
        fz = ctx.ac.env_force(sd)[2]
        dz = force[sd].step(fz, load, ctx.dt)
        p = np.array([start[sd].translation()[0], min(y + y_offset[sd], handoff_y[sd]), z_press - dz])
        return with_translation(start[sd], p)

    ctx.ac.set_carton(carton, "majors_folded", y=y_start)
    for k in range(int(2.0 / ctx.dt)):
        progress = min(1.0, k * ctx.dt / 1.2)
        targets = {}
        for sd in SIDES:
            target = pressing(sd, y_start, RAIL_PRESS_N)
            p = (1 - progress) * start[sd].translation() + progress * target.translation()
            targets[sd] = with_translation(start[sd], p)
        ctx.ac.track(targets)
        yield

    ctx.ac.station.update(gate="down", nest_roller="on")
    t0 = ctx.t
    lifted = {sd: None for sd in SIDES}
    lift_height = {"left": FRONT_RAIL_LIFT, "right": RAIL_LIFT}
    first_released, y_released, y_formation = None, y_start, y_start
    safe = {"left": pose([0.05, 0.30, 0.40], DOWN, X),
            "right": pose([0.05, -0.30, 0.40], DOWN, X)}
    while any(lifted[sd] is None or ctx.t - lifted[sd][1] < lift_height[sd] / RAIL_LIFT_SPEED for sd in SIDES):
        elapsed = ctx.t - t0
        if elapsed > RAIL_FOLLOW_TIMEOUT and any(lifted[sd] is None for sd in SIDES):
            raise StationTimeout("press-follow did not reach the TCP handoff")
        active = tuple(sd for sd in SIDES if lifted[sd] is None)
        fy = sum(ctx.ac.env_force(sd)[1] for sd in active) / len(active) if active else 0.0
        dy = advance.step(-fy, 0.0, ctx.dt)
        lead = push_lead * minjerk(elapsed / 2.0)   # ramped in: a step in the follow target jolts the item
        y = y_start + elapsed * line["speed"] + dy + lead
        if any(lifted[sd] is None for sd in SIDES):
            y_formation = y
        targets = {}
        for sd in SIDES:
            if lifted[sd] is None:
                tcp_y = float(ctx.ac.tcp(sd).translation()[1])
                if tcp_y >= handoff_y[sd] - RAIL_TCP_TOL or ctx.pkt.station["front_under_rails"]:
                    ctx.ac.sync(sd)
                    lifted[sd] = (ctx.ac.tcp(sd).translation().copy(), ctx.t)
                    if first_released is None:
                        first_released, y_released = sd, y
                    ctx.log(f"{sd} seam released", tcp_y=round(tcp_y, 3), follow_y=round(y, 3))
                else:
                    targets[sd] = pressing(sd, y, RAIL_PRESS_N)
            if lifted[sd] is not None:
                p0, t_lift = lifted[sd]
                p = p0 + [0, 0, min(lift_height[sd], (ctx.t - t_lift) * RAIL_LIFT_SPEED)]
                if sd == first_released:
                    # the first hand keeps the pressing formation: it rises and moves downstream with the follow
                    # command while the other hand still presses, so the other wrist (which rides ahead of its hand)
                    # never closes the gap; it stops once the other hand is released too
                    p[1] += y_formation - y_released
                targets[sd] = with_translation(start[sd], p)
        ctx.ac.set_carton(carton, "majors_folded", y=y)
        ctx.ac.track(targets)
        yield
    ctx.ac.sync(*SIDES)
    ctx.ac.set_carton(None)
    yield from movel(ctx, safe, T=2.0, flip_ok=False)
    yield from home(ctx)
    yield from wait_status(ctx, "front_under_rails", timeout=RAIL_FOLLOW_TIMEOUT)
    yield from wait_status(ctx, "sealed", timeout=15.0)
    yield from wait_status(ctx, "carton_at_exit", timeout=10.0)
    ctx.log("step6 complete", sealed=True, carton_at_exit=True)
