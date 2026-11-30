"""Skills for Steps 1-6. Generators driven with `yield from`; they use only ctx (SensorPacket-derived)."""
import mink
import numpy as np

from control.ik import SIDES, pose
from control.motion import MotionFailed, follow_path, move_to, movej, movel, wait
from control.trajectory import minjerk

Z = np.array([0.0, 0.0, 1.0])
X = np.array([1.0, 0.0, 0.0])
OVERHANG = 0.04          # target overhang of the near long edge past the table edge (m)
PRESS_Y = 0.09           # press / pinch lateral offsets from the item centre line (wrist spacing >= 0.18)
PINCH_Y = 0.09
F_PRESS = 15.0           # N per finger during the top-press drag
LIFT_H = 0.20            # lift before re-orienting (item hangs 2*hx below the grippers)
CENTER_Y = 0.0           # Step 1 also drags the item laterally onto the cell centre line (canonical pick pose)
STALE_TRUST_S = 3.0       # s: ... unless the marker has been hidden this long (then the prediction is all there is)
FRESH_S = 0.3             # s: oldest accepted measurement still trusted for terminating a move
CENTER_TOL = 0.006


def rot_z(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def _full_from(ctx, qarms):
    full = ctx.ac.q_full.copy()
    for s_, q in qarms.items():
        for a, v in zip(ctx.ac.qadr[s_], q):
            full[a] = v
    return full


def ready(ctx, T=2.0):
    from sim.scene_builder import HOME_Q
    yield from movej(ctx, {s: HOME_Q for s in SIDES}, T)


# ------------------------------------------------------------------ Step 1
def slide_to_edge(ctx, max_repress=3):
    """Bimanual top-press drag: the near long edge is dragged to overhang the table edge by ~4 cm, the yaw is
    corrected by differential drag and the item is centred on the cell axis (y) by a common lateral drag.
    If a fingertip loses contact (slips off the item), both lift and re-press on the current estimate."""
    ctx.step_name = "STEP1_SLIDE_TO_EDGE"
    est = ctx.est
    for s in SIDES:
        ctx.ac.grip(s, 255)                     # closed fingertips as pressing tools
    hx, hy = est.item.half[0], est.item.half[1]
    D = 2500.0                                  # N s/m admittance: ~18 kN/m contact stiffness
    t_start = ctx.t
    for attempt in range(max_repress + 1):
        it = est.item
        pts = {s: it.pos + np.array([0.0, sg * PRESS_Y, 0]) for s, sg in (("left", 1), ("right", -1))}   # world-y spacing keeps the wrists apart
        above = {s: pose([pts[s][0], pts[s][1], 0.13], -Z, X) for s in SIDES}
        yield from move_to(ctx, above, T=3.0)
        zc = {s: 0.13 for s in SIDES}
        xy = {s: pts[s][:2].copy() for s in SIDES}
        state = "descend"
        t_lost = {s: 0.0 for s in SIDES}
        slipped = False
        while True:
            if ctx.t - t_start > 45.0:
                raise MotionFailed("slide-to-edge did not converge")
            it = est.item
            near_x = it.pos[0] - (hx * np.cos(it.yaw) + hy * abs(np.sin(it.yaw)))
            e_over = near_x - (ctx.edge_x - OVERHANG)
            yaw_err = it.yaw
            e_y = float(it.pos[1] - CENTER_Y)
            for s in SIDES:
                fz = ctx.ac.env_force(s)[2]
                zc[s] = zc[s] - 0.0008 if state == "descend" else zc[s] - (F_PRESS - fz) * ctx.dt / D * FORCE_CONTROL
            if state == "descend" and all(ctx.ac.env_force(s)[2] > 4.0 for s in SIDES):
                state = "drag"
                ctx.log("press contact", z=[round(v, 3) for v in zc.values()], attempt=attempt)
            if state == "drag":
                for s in SIDES:                                         # contact monitor (wrist F/T)
                    t_lost[s] = t_lost[s] + ctx.dt if ctx.ac.env_force(s)[2] < 2.0 else 0.0
                if max(t_lost.values()) > 0.4:
                    slipped = True
                    break
                # The filter coasts through camera dropouts, so only a recent frame may end the slide; a marker hidden by the
                # fingers for STALE_TRUST_S is accepted as predicted (otherwise the slide could never finish).
                stale = est.seconds_since_meas(ctx.t)
                fresh = stale < FRESH_S or stale > STALE_TRUST_S
                v = float(np.clip(1.5 * e_over, 0.015, 0.035)) if e_over > 0.003 else 0.0      # hold x once at the edge
                dlim = min(v, 0.012) if v > 0 else 0.006
                dv = float(np.clip(-0.3 * yaw_err, -dlim, dlim))       # differential drag corrects yaw
                vy = float(np.clip(-1.0 * e_y, -0.012, 0.012))          # common lateral drag centres the item
                xy["left"][0] -= (v + dv) * ctx.dt
                xy["right"][0] -= (v - dv) * ctx.dt
                for s in SIDES:
                    xy[s][1] += vy * ctx.dt
                est.nudge(-v * ctx.dt, vy * ctx.dt)                     # item follows the fingers (dead reckoning between frames)
                at_edge = fresh and e_over < 0.005 and abs(yaw_err) < np.radians(3.0) and abs(e_y) < CENTER_TOL
                if at_edge or (fresh and e_over < -0.012):
                    break
            ctx.ac.track({s: pose([xy[s][0], xy[s][1], zc[s]], -Z, X) for s in SIDES})
            yield
        up = {s: pose([xy[s][0], xy[s][1], 0.13], -Z, X) for s in SIDES}
        if not slipped:
            break
        ctx.log("finger slipped off the item -> re-press", attempt=attempt + 1,
                lost={s: round(v, 2) for s, v in t_lost.items()})
        yield from movel(ctx, up, T=1.0)
    else:
        raise MotionFailed("slide-to-edge: contact lost too often")
    ctx.log("slide done", overhang=round(float(ctx.edge_x - near_x), 3), yaw_deg=round(float(np.degrees(it.yaw)), 1),
            y=round(float(it.pos[1]), 3))
    for s in SIDES:
        ctx.ac.grip(s, 0)
    yield from movel(ctx, up, T=1.0)


# ------------------------------------------------------------------ Step 2
def pinch_poses(ctx, it, back=0.0):
    """TCP poses for the horizontal edge pinch at y=+-PINCH_Y along the near long edge."""
    hx = it.half[0]
    R = rot_z(it.yaw)
    ex = R @ X
    out = {}
    for s, sg in (("left", 1), ("right", -1)):
        p = it.pos + R @ np.array([-hx + 0.015, sg * PINCH_Y, 0.0])
        p[2] = it.half[2]
        out[s] = pose(p - ex * back, ex, Z)
    return out


def hang_pose_fn(T0):
    """pose_fn(a), a in [0,1]: first lift straight up by LIFT_H, then pitch the tool 90 deg about the TCP
    (approach +x -> -z) so the item hangs vertically below the pinch."""
    def fn(a):
        la = min(a / 0.4, 1.0)
        ra = max((a - 0.4) / 0.6, 0.0)
        Rm = mink.SO3.from_y_radians(np.radians(90.0) * minjerk(ra))
        out = {}
        for s in T0:
            p = T0[s].translation() + np.array([0, 0, LIFT_H * minjerk(la)])
            out[s] = mink.SE3.from_rotation_and_translation(Rm @ T0[s].rotation(), p)
        return out
    return fn


def _via_for(ctx, qpin, pin):
    """Joint solution of the via pose (above/behind the pinch) on the same IK branch as qpin."""
    for dx, dz in ((0.08, 0.30), (0.08, 0.22), (0.08, 0.14), (0.06, 0.10), (0.04, 0.08), (0.03, 0.06)):
        def via_fn(a, dx=dx, dz=dz):
            return {s: mink.SE3.from_rotation_and_translation(
                T.rotation(), T.translation() + np.array([-dx, 0, dz]) * minjerk(a)) for s, T in pin.items()}
        qv = ctx.ac.follow(qpin, via_fn, n=60)
        if qv is not None:
            return qv
    return None


def tilt_grid(ctx):
    """Candidate (release angle deg, bottom-edge x offset, extra lowering) for the tilt-in, largest angle first:
    a larger release angle gives more margin over the slab's tipping angle atan(hz/hx) (~20 deg for S)."""
    phis = [40.0, 35.0, 30.0, 25.0]
    return [(p_, xe, ze) for ze in (0.0, 0.03, 0.05) for xe in (0.0, 0.01, 0.02) for p_ in phis]


def _tilt_reachable(ctx, q_hang, hang_T, carton):
    """Can the held item be carried into `carton` from this hang configuration? (offline rollout, small grid)"""
    ctx.ac.ik.set_target_carton(carton)
    best = None
    try:
        for phi, xe, ze in tilt_grid(ctx):
            err, mg = ctx.ac.rollout(q_hang, tilt_path(ctx, carton, hang_T, phi, xe, ze), n=140)
            if err < 0.02 and mg > 12:
                return True
            if best is None or err < best[0]:
                best = (round(float(err) * 1000, 1), round(float(mg), 1), phi, xe, ze)
    finally:
        ctx.ac.ik.set_target_carton(None)
    ctx.log("tilt unreachable from hang", best_err_mm_margin_params=best)
    return False


def plan_pick(ctx):
    """Choose the IK branch whose lift + re-orientation is trackable, whose joint-space approach from the ready
    pose stays clear of the cartons, AND from which the item can later be carried into its carton (the carton
    follows from the footprint class). Returns (qpin, qvia)."""
    it = ctx.est.item
    pin = pinch_poses(ctx, it)
    cands = ctx.ac.candidates(pin, n_random=60, iters=300)
    fn = hang_pose_fn(pin)
    carton = {v["size"]: k for k, v in ctx.cfg["cartons"].items() if isinstance(v, dict) and "size" in v}.get(it.size)
    hang_T = fn(1.0)
    ctx.log('plan_pick tilt inputs', T0L=hang_T['left'].translation().round(3).tolist(), item_y=round(float(it.pos[1]), 3), carton_est=np.round(ctx.est.carton_pose(carton), 3).tolist() if carton else None, item_half=np.round(it.half, 3).tolist(), size=it.size)
    scored = []
    ctx.ac.ik.set_target_carton("AB")              # same keep-outs as the executed lift/hang
    for q in cands:
        fin = {}
        err, mg = ctx.ac.rollout(q, fn, n=80, _final=fin)
        scored.append((err * 100 + max(0.0, 25 - mg) * 0.1, q, fin))
    ctx.ac.ik.set_target_carton(None)
    scored.sort(key=lambda t: t[0])
    ctx.log("pick plan", candidates=len(cands), best_score=round(float(scored[0][0]), 3) if scored else None)
    for sc, q, fin in scored:
        if sc > 5:
            break
        ctx.planned_hang_q = fin
        if carton is not None and not _tilt_reachable(ctx, fin, hang_T, carton):
            ctx.log("branch rejected: carton not reachable from this hang", score=round(float(sc), 3))
            continue
        qv = _via_for(ctx, q, pin)
        if qv is None:
            continue
        clr = ctx.ac.path_clearance(qv)
        ctx.log("approach clearance", clearance_mm=round(float(clr) * 1000, 1), score=round(float(sc), 3))
        if clr > 0.010:
            return q, qv
    raise MotionFailed("no trackable and collision-free pick branch")


def edge_pinch(ctx):
    ctx.step_name = "STEP2_EDGE_PINCH"
    est = ctx.est
    for s in SIDES:
        ctx.ac.grip(s, 0)
    ctx.mark('s2_start')
    yield from ready(ctx, 2.0)
    ctx.mark('s2_ready')
    qpin, qvia = plan_pick(ctx)
    yield from movej(ctx, qvia, 3.5)
    ctx.mark('s2_via')
    ctx.ac.ik.set_target_carton("links")          # pinch approach: arm links stay out of both cartons; the gripper may pass over the keep-out top
    yield from movel(ctx, pinch_poses(ctx, est.item, back=0.03), T=4.0, vmax=0.12)
    ctx.mark('s2_prepinch')
    tg = pinch_poses(ctx, est.item, back=0.03)
    ctx.log("pre-pinch err (m,deg)", **{s: tuple(round(float(v), 3) for v in ctx.ac.ik.err_sym(s, tg[s])) for s in SIDES})
    yield from movel(ctx, pinch_poses(ctx, est.item, back=0.0), T=1.5)
    ctx.mark('s2_atpinch')
    tg = pinch_poses(ctx, est.item, back=0.0)
    ctx.log("at-pinch err (m,deg)", **{s: tuple(round(float(v), 3) for v in ctx.ac.ik.err_sym(s, tg[s])) for s in SIDES}, tcp={s: ctx.ac.tcp(s).translation().round(3).tolist() for s in SIDES}, tgt={s: tg[s].translation().round(3).tolist() for s in SIDES})
    for s in SIDES:
        ctx.ac.grip(s, 255)
    yield from wait(ctx, 1.2)
    ctx.mark('s2_closed')
    ctx.ac.ik.set_target_carton("AB")             # lift/hang moves near the cartons: keep every arm geom out of them
    gaps = {s: est.gripper_gap(ctx.pkt.grip[s]) for s in SIDES}
    ctx.log("pinched", gap_mm={s: round(float(g) * 1000, 1) for s, g in gaps.items()})
    check_grip(ctx, "pinch")
    ctx.hold_armed = True                         # from here to the planned release a jaw that opens is a fault
    return gaps


class GripLost(MotionFailed):
    """A gripper closed on nothing (or lost the item)."""


class GripFault(MotionFailed):
    """A jaw opened while the controller commands the grasp closed (gripper supply brown-out / driver fault); thrown
    into the running skill by the drop monitor."""


def bottom_edge_x(ctx, carton):
    """x of the item's bottom edge when it stands against the carton's robot-side wall (the tilt-in geometry)."""
    g = carton_geom(ctx.cfg, carton)
    return float(ctx.est.carton_pose(carton)[0] - g["ix"] / 2 + ctx.est.sizes[g["size"]][2] + 0.015)


def grip_ok(ctx):
    """Both jaws must stop on the item: closed gap within [60%, 120%] of the item thickness (empty jaw ~2.5 mm)."""
    th = 2 * ctx.est.item.half[2]
    return {s: 0.6 * th < ctx.est.gripper_gap(ctx.pkt.grip[s]) < 1.2 * th for s in SIDES}


def check_grip(ctx, where):
    ok = grip_ok(ctx)
    if not all(ok.values()):
        ctx.log("grip check failed", where=where, ok=ok)
        raise GripLost(f"grip check failed at {where}: {ok}")


def pivot_pick(ctx, T_lift=4.0, T_rot=7.0):
    """Lift the pinched item, then pitch the tool to vertical: item hangs below the grippers."""
    ctx.step_name = "STEP2_PICK_AND_HANG"
    T0 = {s: ctx.ac.tcp(s) for s in SIDES}
    fn = hang_pose_fn(T0)
    yield from follow_path(ctx, fn, T=T_lift + T_rot, max_time=3 * (T_lift + T_rot))
    ctx.ac.ik.set_target_carton(None)
    yield from wait(ctx, 0.5)
    ctx.log("item hanging", gap_mm={s: round(float(ctx.est.gripper_gap(ctx.pkt.grip[s])) * 1000, 1) for s in SIDES})
    check_grip(ctx, "hang")


# ------------------------------------------------------------------ SKU scan + Step 3
def carton_geom(cfg, name):
    cc = cfg["cartons"][name]
    hx, hy, hz = cfg["items"][cc["size"]]["half"]
    cl = cfg["cartons"]["clearance"]
    t = 0.004
    return dict(center=np.array(cc["center"]), ix=2 * hx + cl, iy=2 * hy + cl, depth=2 * hz + 0.042,
                floor=cfg["conveyor"]["z"] + cc.get("riser", 0.0) + 0.002 + t, side=1 if cc["center"][1] > 0 else -1, size=cc["size"])


def scan_sku(ctx, timeout=6.0):
    """Hold the item hanging in front of the presentation scanner and vote on the SKU id."""
    ctx.step_name = "STEP2_SKU_SCAN"
    est = ctx.est
    t0 = ctx.t
    while ctx.t - t0 < timeout:
        sku, resolved = est.sku_decision()
        if resolved:
            ctx.log("SKU resolved", sku=sku, votes=list(est.votes))
            return sku
        yield
    sku, resolved = est.sku_decision()
    ctx.log("SKU unresolved", sku=sku, votes=list(est.votes), mismatch=est.mismatch)
    return None


def _rot_about(T, pivot, theta):
    """Rotate pose T about the world-y axis through `pivot` by theta (right-handed about +y)."""
    Rm = mink.SO3.from_y_radians(theta)
    return mink.SE3.from_rotation_and_translation(Rm @ T.rotation(), pivot + Rm.as_matrix() @ (T.translation() - pivot))


def tilt_path(ctx, carton, T0, phi_release_deg=30.0, x_extra=0.0, z_extra=0.0):
    """pose_fn(a) for carry -> lower -> tilt, plus the key geometry. a in [0,1]: [0,.4] carry, [.4,.6] lower, [.6,1] tilt."""
    g = carton_geom(ctx.cfg, carton)
    hx = ctx.est.item.half[0]
    L = ctx.est.hold_length() or (2 * hx - 0.015)     # pinch point -> bottom edge (measured at attach; nominal when planning)
    hz = ctx.est.item.half[2]
    ymid = float(ctx.est.item.pos[1])                 # item centre from the (attached) estimate
    cest = ctx.est.carton_pose(carton)                # carton centre from vision (median of recent detections)
    # tilt AWAY from the robot (plan): bottom edge near the robot-side wall, top edge swings to +x
    xB = cest[0] - g["ix"] / 2 + hz + 0.015 + x_extra   # bottom edge close to the near wall: the item needs ~its length to lie flat
    zB = g["floor"] + 0.02 + z_extra
    dy = cest[1] - ymid
    phi = np.radians(phi_release_deg)

    def vertical(zB_):
        out = {}
        for s in SIDES:
            p = T0[s].translation()
            out[s] = mink.SE3.from_rotation_and_translation(T0[s].rotation(), np.array([xB, p[1] + dy, zB_ + L]))
        return out
    flap_top = g["floor"] + g["depth"] + 0.99 * g["ix"] / 2           # open major flaps, outline top
    Tc = vertical(max(zB + 0.14, flap_top + 0.05))                   # bottom edge clears the flap tips
    Th = {s: mink.SE3.from_rotation_and_translation(T0[s].rotation(), np.array(
        [Tc[s].translation()[0], Tc[s].translation()[1], max(T0[s].translation()[2], Tc[s].translation()[2])])) for s in SIDES}
    Tv = vertical(zB)
    B = np.array([xB, 0.0, zB])

    def fn(a):
        if a <= 0.25:                          # carry horizontally at hang height (item stays above the carton rim)
            f = minjerk(a / 0.25)
            return {s: mink.SE3.from_rotation_and_translation(T0[s].rotation(), (1 - f) * T0[s].translation() + f * Th[s].translation())
                    for s in SIDES}
        if a <= 0.4:                           # descend to just above the flap tips
            f = minjerk((a - 0.25) / 0.15)
            return {s: mink.SE3.from_rotation_and_translation(T0[s].rotation(), (1 - f) * Th[s].translation() + f * Tc[s].translation())
                    for s in SIDES}
        if a <= 0.6:
            f = minjerk((a - 0.4) / 0.2)
            return {s: mink.SE3.from_rotation_and_translation(Tc[s].rotation(), (1 - f) * Tc[s].translation() + f * Tv[s].translation())
                    for s in SIDES}
        t_end = 0.9 if z_extra > 0 else 1.0
        th = phi * minjerk(min((a - 0.6) / (t_end - 0.6), 1.0))      # tilt over [0.6, t_end] ...
        out = {s: _rot_about(Tv[s], B, th) for s in SIDES}
        if a > 0.9 and z_extra > 0:                           # ... then lower so the bottom edge touches the floor
            dz = -(z_extra - 0.004) * minjerk((a - 0.9) / 0.1)
            out = {s: mink.SE3.from_rotation_and_translation(T.rotation(), T.translation() + np.array([0, 0, dz])) for s, T in out.items()}
        return out
    return fn


def plan_tilt(ctx, carton):
    """Roll out the carry/lower/tilt path offline for a few parameter choices; return the first trackable one.
    Raises MotionFailed if none is (the item is then still safely held, nothing has touched the carton)."""
    T0 = {s: ctx.ac.tcp(s) for s in SIDES}
    q0 = {s: ctx.pkt.q[s].copy() for s in SIDES}
    if hasattr(ctx, 'planned_hang_q'):
        ctx.log('hang q planned vs actual', planned={s: np.round(ctx.planned_hang_q[s], 2).tolist() for s in SIDES}, actual={s: np.round(q0[s], 2).tolist() for s in SIDES})
    ctx.log('plan_tilt inputs', T0L=T0['left'].translation().round(3).tolist(), item_y=round(float(ctx.est.item.pos[1]), 3), carton_est=np.round(ctx.est.carton_pose(carton), 3).tolist(), item_half=np.round(ctx.est.item.half, 3).tolist(), size=ctx.est.item.size)
    ctx.ac.ik.set_target_carton(carton)
    best = None
    grid = tilt_grid(ctx)
    for phi, xe, ze in grid:
        err, mg = ctx.ac.rollout(q0, tilt_path(ctx, carton, T0, phi, xe, ze), n=140)
        ctx.log('tilt try', phi=round(float(phi), 1), xe=xe, ze=ze, err_mm=round(float(err) * 1000, 1), mg=round(float(mg), 1))
        if best is None or err < best[0]:
            best = (err, phi, xe, ze, mg)
        if err < 0.02 and mg > 12:
            ctx.log("tilt plan", phi=phi, x_extra=xe, z_extra=ze, err_mm=round(float(err) * 1000, 1))
            return phi, xe, ze
    ctx.log("tilt plan failed", best_err_mm=round(float(best[0]) * 1000, 1), params=best[1:4])
    ctx.ac.ik.set_target_carton(None)
    raise MotionFailed("tilt-in path not trackable")


def touch_down(ctx, v=0.015, df=3.0, max_drop=0.06):
    """Guarded descent of both grippers (shared z offset) until the wrist F/T sensors see the item's bottom edge
    land on the carton floor (summed upward reaction rises by > df N), so the release happens with the edge on the floor."""
    T0 = {s: ctx.ac.tcp(s) for s in SIDES}
    f0 = sum(ctx.ac.env_force(s)[2] for s in SIDES)
    dz = 0.0
    while dz < max_drop:
        if sum(ctx.ac.env_force(s)[2] for s in SIDES) - f0 > df:
            ctx.log("touch-down", dz_mm=round(dz * 1000, 1))
            return True
        dz += v * ctx.dt
        ctx.ac.track({s: mink.SE3.from_rotation_and_translation(T.rotation(), T.translation() - np.array([0, 0, dz]))
                      for s, T in T0.items()})
        yield
    ctx.log("touch-down not detected", dz_mm=round(dz * 1000, 1))
    return False


def follow_through(ctx, phi_deg, extra_deg=30.0, T=3.0):
    """After opening, keep the open fingers moving along the tilt arc about the item's bottom edge: the trailing
    finger pushes the slab's upper face past its tipping angle so it lies down instead of rocking back upright."""
    L = ctx.est.hold_length() or (2 * ctx.est.item.half[0] - 0.015)
    phi = np.radians(phi_deg)
    T0 = {s: ctx.ac.tcp(s) for s in SIDES}
    ax = np.array([np.sin(phi), 0.0, np.cos(phi)])
    Bp = {s: T.translation() - L * ax for s, T in T0.items()}

    def fn(a):
        th = phi + np.radians(extra_deg) * minjerk(a)
        return {s: mink.SE3.from_rotation_and_translation(T0[s].rotation(), Bp[s] + L * np.array([np.sin(th), 0.0, np.cos(th)]))
                for s in SIDES}
    yield from follow_path(ctx, fn, T=T, max_time=2 * T)
    ctx.log("follow-through done")


def tilt_in(ctx, carton, phi_release_deg=None, x_extra=None, z_extra=0.0):
    """Step 3: carry the hanging item over the carton, lower its bottom edge next to the robot-side wall, tilt it
    away from the robot to phi (from vertical), touch down (F/T), open and follow through so it falls flat.
    Returns the bottom-edge x used by the topple check."""
    ctx.step_name = "STEP3_TILT_IN"
    if phi_release_deg is None:
        phi_release_deg, x_extra, z_extra = plan_tilt(ctx, carton)
    ctx.ac.ik.set_target_carton(carton)
    T0 = {s: ctx.ac.tcp(s) for s in SIDES}
    fn = tilt_path(ctx, carton, T0, phi_release_deg, x_extra or 0.0, z_extra)
    yield from follow_path(ctx, fn, T=18.0, settle_at=(0.4, 0.6), max_time=90.0)
    ctx.log("tilted", phi_deg=phi_release_deg)
    yield from touch_down(ctx)
    ctx.hold_armed = False
    for s in SIDES:
        ctx.ac.grip(s, 0)                                                  # planned release
    yield from wait(ctx, 1.0)
    ctx.log("released")
    yield from follow_through(ctx, phi_release_deg)
    # retreat up
    cur = {s: ctx.ac.tcp(s) for s in SIDES}
    up = {s: mink.SE3.from_rotation_and_translation(T.rotation(), T.translation() + np.array([0, 0, 0.12])) for s, T in cur.items()}
    yield from movel(ctx, up, T=2.0)
    ctx.ac.ik.set_target_carton(None)
    return float(fn(0.6)['left'].translation()[0])      # bottom-edge x (where the item stands if it does not fall)


# ------------------------------------------------------------------ Step 4: void-fill pad
def park_far_arm(ctx, far):
    from sim.scene_builder import HOME_Q
    yield from movej(ctx, {far: HOME_Q}, 2.5)


def place_pad(ctx, carton, img_fn):
    """Near arm picks the void-fill pad from its dispenser and places it on the item in the carton."""
    ctx.step_name = "STEP4_PAD"
    g = carton_geom(ctx.cfg, carton)
    near = "left" if g["side"] > 0 else "right"
    far = "right" if near == "left" else "left"
    yield from park_far_arm(ctx, far)
    pad = None
    for _ in range(40):
        img = img_fn()
        pad = ctx.est.detect_pad(img, g["side"]) if img is not None else None
        if pad is not None:
            break
        yield
    if pad is None:
        raise MotionFailed("pad not detected")
    px, py, pyaw = pad
    ctx.log("pad detected", x=round(float(px), 3), y=round(float(py), 3), yaw_deg=round(float(np.degrees(pyaw)), 1))
    ctx.ac.grip(near, 0)
    clos = rot_z(pyaw) @ np.array([0.0, 1.0, 0.0])
    # above the pad, then straight down
    above = pose([px, py, 0.16], -Z, clos)
    yield from move_to(ctx, {near: above}, T=4.0)
    yield from movel(ctx, {near: pose([px, py, 0.022], -Z, clos)}, T=2.5, vmax=0.1)
    ctx.ac.grip(near, 255)
    yield from wait(ctx, 1.0)
    gap = ctx.est.gripper_gap(ctx.pkt.grip[near])
    ctx.log("pad gripped", gap_mm=round(float(gap) * 1000, 1))
    yield from movel(ctx, {near: pose([px, py, 0.16], -Z, clos)}, T=2.0)
    # over the carton centre (item centre), lower until the pad rests on the item
    item_top = g["floor"] + 2 * ctx.est.sizes[g["size"]][2]
    cest = ctx.est.carton_pose(carton)
    cx, cy = float(cest[0]), float(cest[1])
    ctx.ac.ik.set_target_carton(carton)
    yield from movel(ctx, {near: pose([cx, cy, 0.10], -Z, X)}, T=4.0, vmax=0.15)
    yield from movel(ctx, {near: pose([cx, cy, item_top + 0.032], -Z, X)}, T=3.0, vmax=0.08)
    ctx.ac.grip(near, 0)
    yield from wait(ctx, 1.0)
    yield from movel(ctx, {near: pose([cx, cy, item_top + 0.20], -Z, X)}, T=2.5)
    ctx.ac.ik.set_target_carton(None)
    ctx.log("pad placed")


# ------------------------------------------------------------------ Step 5: RSC flap closing
FLAP_R = 0.75            # fingertip contact radius along the flap, as a fraction of the flap depth
FORCE_CONTROL = True      # False = ablation: press and flap sweep run open loop (no F/T regulation)
FLAP_F = 4.0             # N, normal force held against the flap's outer face while sweeping
FLAP_D = 1500.0          # N s/m, admittance damping of the normal offset
FLAP_C0 = 0.012          # m, nominal normal offset of the TCP from the hinge plane (board 4 mm + fingertip)
APPROACH_MARGIN = 0.035  # m, minors: clearance beyond the flap tip's outer face when coming down outside it (the
                         # majors are modelled well and the far one lies under the table edge: 4 mm there)
MAJOR_A0 = 104.0         # deg, sweep start for the majors (they stand at ~95 deg once the holders let go)
SEAM_R = 1.035           # holder's final contact radius (hinge sits 4 mm outside the inner wall): on the seam


class Flap:
    """One carton flap in the world frame (from the estimated carton pose). Angle alpha: 0 = folded flat pointing
    to the carton centre, 90 = vertical, > 90 = leaning outward."""

    def __init__(self, cxyz_yaw, g, kind, sg):
        cx, cy, cyaw = cxyz_yaw
        R = rot_z(cyaw)
        c = np.array([cx, cy, 0.0])
        hz = g["floor"] + g["depth"]
        if kind == "minor":
            self.hinge = c + R @ np.array([0.0, sg * (g["iy"] / 2 + 0.004), 0.0])
            self.inward = R @ np.array([0.0, -sg, 0.0])
            self.axis = R @ X                      # hinge direction
        else:
            self.hinge = c + R @ np.array([sg * (g["ix"] / 2 + 0.004), 0.0, 0.0045])
            self.inward = R @ np.array([-sg, 0.0, 0.0])
            self.axis = R @ np.array([0.0, 1.0, 0.0])
        self.hinge[2] += hz
        self.depth = g["ix"] / 2
        self.kind, self.sg = kind, sg
        # tool lean (deg, + = body over the carton) while the flap stands: minors start far outward (up to the hinge
        # limit) and need the lean; a near-vertical major would be straddled by a leaning gripper, so keep it upright
        self.beta_up = 20.0 if kind == "minor" else 10.0
        self.beta_end = -15.0            # lean when nearly folded: outward, keeps the two wrists apart over the seam
        if kind == "major" and sg > 0:
            # the far major lies right under the table's 4 cm slab edge while it stands: lean the tool body over the
            # carton there (the gripper base is ~16 cm above the fingertip, 24 deg moves it 7 cm away from the edge);
            # upright when folded (a constant 24 deg lean is not trackable once the flap is below ~50 deg)
            self.beta_up, self.beta_end = 24.0, 0.0

    def direction(self, a_deg):
        a = np.radians(a_deg)
        return self.inward * np.cos(a) + Z * np.sin(a)

    def normal(self, a_deg):
        """Outer-face normal (points outward when vertical, up when folded)."""
        a = np.radians(a_deg)
        return -self.inward * np.sin(a) + Z * np.cos(a)

    def tcp(self, a_deg, offset, along=0.0, r=FLAP_R):
        """Closed-fingertip pose on the outer face at angle a_deg. The tool lean is beta_up while the flap stands
        (90..110 deg), goes to upright for a flap leaning far outward (so the finger does not straddle its tip), and
        to 15 deg outward when the flap is nearly folded (keeps the two wrists apart over the seam)."""
        p = self.hinge + self.axis * along + r * self.depth * self.direction(a_deg) + offset * self.normal(a_deg)
        lean = self.beta_end + (self.beta_up - self.beta_end) * float(np.clip(a_deg / 90.0, 0.0, 1.0))
        if a_deg > 110.0:
            lean = self.beta_up * float(np.clip(1.0 - (a_deg - 110.0) / 22.0, 0.0, 1.0))
        beta = np.radians(lean)
        approach = -Z * np.cos(beta) - self.inward * np.sin(beta)
        return pose(p, approach, self.axis)


FLIP = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))


def _flip_needed(T_cur, T_tgt):
    """The 2F-85 is symmetric about its approach axis: True if the 180-deg variant of T_tgt is closer to T_cur."""
    ang = lambda T: np.linalg.norm((T_cur.inverse() @ T).rotation().log())  # noqa: E731
    return ang(T_tgt @ FLIP) < ang(T_tgt)


def _sweep_flaps(ctx, flaps, a0, a1=-3.0, T=8.0, along=None, lift=True, gap=0.02, r_end=None, margin=0.004):
    """Sweep the closed fingertips of the assigned arms along their flaps' outer faces from a0 to a1 (deg), with a
    shared time base. The normal offset is admittance-regulated to FLAP_F, so the finger stays on the board whatever
    angle the flap is actually at (minors lie anywhere in 90..126 deg after loading)."""
    along = along or {arm: 0.0 for arm in flaps}
    r_end = {arm: (r_end or {}).get(arm, FLAP_R) for arm in flaps}

    def radius(arm, a_deg):          # slide out along the board to r_end while the flap goes from 30 deg to flat
        return FLAP_R + (r_end[arm] - FLAP_R) * float(np.clip((30.0 - a_deg) / 30.0, 0.0, 1.0))
    for arm in flaps:
        ctx.ac.grip(arm, 255)
    off = {arm: FLAP_C0 + gap for arm in flaps}            # start just clear of the board
    start = {arm: f.tcp(a0, off[arm], along[arm]) for arm, f in flaps.items()}
    # approach: inside the carton just above the flap tip -> across the tip -> down the outer side to the start,
    # so the gripper never crosses the board (the far major also sits right below the table edge)

    def at(arm, p):
        return mink.SE3.from_rotation_and_translation(start[arm].rotation(), p)
    tip = {arm: f.hinge + f.axis * along[arm] + (f.depth + 0.004) * f.direction(a0) for arm, f in flaps.items()}
    over_in = {arm: at(arm, tip[arm] + np.array([0, 0, 0.025]) - 0.03 * f.normal(a0)) for arm, f in flaps.items()}
    # outside the tip with a clearance margin: the flap is 1-2 cm further out than the model says (hinge offset, board
    # thickness, and a loaded minor lies at 126 deg while the sweep starts at 132)
    over_out = {arm: at(arm, tip[arm] + np.array([0, 0, 0.03]) + (off[arm] + margin) * f.normal(a0))
                for arm, f in flaps.items()}
    q_in = ctx.ac.plan_q(over_in)
    if q_in is None:
        raise MotionFailed(f"no reachable approach for the {[f.kind for f in flaps.values()]} sweep")
    yield from movej(ctx, q_in, 4.0)
    yield from movel(ctx, over_out, T=2.0, vmax=0.05)
    yield from movel(ctx, start, T=2.0, vmax=0.05)
    flip = {arm: _flip_needed(ctx.ac.tcp(arm), start[arm]) for arm in flaps}      # keep the variant reached
    prog, t_used, f_max, t_jam = 0.0, 0.0, 0.0, 0.0
    while prog < 1.0 and t_used < 3 * T:
        a_deg = a0 + (a1 - a0) * minjerk(prog)
        tg, fmag = {}, 0.0
        for arm, f in flaps.items():
            fn = float(ctx.ac.env_force(arm) @ f.normal(a_deg))          # push of the board on the finger (+n)
            off[arm] = float(np.clip(off[arm] + (fn - FLAP_F) * ctx.dt / FLAP_D * FORCE_CONTROL, FLAP_C0 - 0.012, FLAP_C0 + 0.03))
            tg[arm] = f.tcp(a_deg, off[arm], along[arm], radius(arm, a_deg))
            if flip[arm]:
                tg[arm] = tg[arm] @ FLIP
            fmag = max(fmag, float(np.linalg.norm(ctx.ac.env_force(arm))))
        f_max = max(f_max, fmag)
        t_jam = t_jam + ctx.dt if fmag > 60.0 else 0.0
        if t_jam > 0.5:
            raise MotionFailed(f"flap sweep jammed ({fmag:.0f} N) at alpha {a_deg:.0f} deg")
        err = max(float(ctx.ac.ik.err_sym(arm, tg[arm])[0]) for arm in tg)
        rate = float(np.clip((0.03 - err) / 0.02, 0.0, 1.0)) * (0.0 if fmag > 35.0 else 1.0)   # wait if lagging / jammed
        prog += rate * ctx.dt / T
        t_used += ctx.dt
        ctx.ac.track(tg)
        yield
    ctx.log("flap sweep", arms=list(flaps), done=round(prog, 2), f_max=round(f_max, 1),
            offset_mm={a: round(v * 1000, 1) for a, v in off.items()})
    if prog < 0.98:
        raise MotionFailed(f"flap sweep stalled at {prog:.2f}")
    if not lift:
        return
    cur = {arm: ctx.ac.tcp(arm) for arm in flaps}
    up = {arm: mink.SE3.from_rotation_and_translation(T_.rotation(), T_.translation() + np.array([0, 0, 0.08]))
          for arm, T_ in cur.items()}
    yield from movel(ctx, up, T=1.5)


ALONG_OPTIONS = ((0.06, -0.06), (0.09, -0.09), (0.10, -0.04), (0.04, -0.10))   # (left, right) offsets on the hinge


def _major_assignment(ctx, cpose, g, r_end):
    """Which arm folds which major, and where along the hinge each presses: the combination whose whole sweep
    (including the holder's slide to the seam) rolls out with the smallest tracking error."""
    best = None
    for near_arm in SIDES:
        far_arm = "right" if near_arm == "left" else "left"
        fl = {near_arm: Flap(cpose, g, "major", -1), far_arm: Flap(cpose, g, "major", +1)}
        for aL, aR in ALONG_OPTIONS:
            along = {"left": aL, "right": aR}
            st = {arm: f.tcp(MAJOR_A0, FLAP_C0, along[arm]) for arm, f in fl.items()}
            qs = ctx.ac.plan_q(st)
            if qs is None:
                single = {arm: ctx.ac.plan_q({arm: T_}) is not None for arm, T_ in st.items()}
                ctx.log("major assignment: no joint start", near=near_arm, along=(aL, aR), single_arm_ok=single)
                continue
            flip = {arm: _flip_needed(ctx.ac.fk(arm, qs), st[arm]) for arm in fl}

            def path(a, fl=fl, flip=flip, along=along):
                ang = MAJOR_A0 - MAJOR_A0 * a
                rr = {arm: FLAP_R + (r_end.get(arm, FLAP_R) - FLAP_R) * float(np.clip((30.0 - ang) / 30.0, 0.0, 1.0))
                      for arm in fl}
                out = {arm: f.tcp(ang, FLAP_C0, along[arm], rr[arm]) for arm, f in fl.items()}
                return {arm: (T_ @ FLIP if flip[arm] else T_) for arm, T_ in out.items()}
            err, mg = ctx.ac.rollout(qs, path, n=60)
            ctx.log("major assignment try", near=near_arm, along=(aL, aR), err_mm=round(float(err) * 1000, 1),
                    margin=round(float(mg), 1))
            if best is None or err < best[0]:
                best = (err, fl, along)
            if err < 0.004:
                break
    if best is None or best[0] > 0.012:
        raise MotionFailed("no feasible major-flap assignment")
    return best[1], best[2]


def fold_flaps(ctx, carton, img_fn):
    """Step 5 (RSC order): retract the station's flap holders, fold both minors with mirrored sweeps, then both
    majors; each sweep pushes the flap past vertical and presses it flat in one arc. Returns the folded-major angles
    seen by the overhead camera (deg)."""
    ctx.step_name = "STEP5_FLAPS"
    g = carton_geom(ctx.cfg, carton)
    from sim.scene_builder import HOME_Q
    yield from movej(ctx, {s_: HOME_Q for s_ in SIDES}, 3.0)         # arms out of the camera's view of the carton
    ctx.est.reobserve_cartons()
    yield from wait(ctx, 2.0)
    ctx.est.watch_cartons = False
    cpose = ctx.est.carton_pose(carton)
    ctx.log("carton estimate", xy=np.round(cpose[:2], 3).tolist(), yaw_deg=round(float(np.degrees(cpose[2])), 1))
    ctx.ac.station[f"holders{carton}"] = "retracted"                # majors stand up on their crease memory
    yield from wait(ctx, 1.5)
    ctx.ac.ik.grip_table = True                                     # the far major is right below the table edge
    ctx.ac.ik.set_target_carton(carton)
    try:
        # (a) minors: left arm -> +y end, right arm -> -y end
        yield from _sweep_flaps(ctx, {"left": Flap(cpose, g, "minor", +1), "right": Flap(cpose, g, "minor", -1)},
                                a0=132.0, margin=APPROACH_MARGIN)
        ctx.ac.set_carton_state(carton, minors_folded=True)
        ctx.log("minor flaps folded")
        # (b) majors: the two arms work at different points along the hinge so their wrists stay apart
        holder = "left" if g["side"] > 0 else "right"           # the arm on the carton's outbound side (Step 6)
        r_end = {holder: SEAM_R}                                 # holder ends on the seam: presses both flap tips
        fl, along = _major_assignment(ctx, cpose, g, r_end)
        yield from _sweep_flaps(ctx, fl, a0=MAJOR_A0, a1=0.0, along=along, lift=False, gap=0.008, r_end=r_end)
        ctx.ac.set_carton_state(carton, minors_folded=True, majors_folded=True)
        ctx.log("major flaps folded, holder on the seam", holder=holder)
    finally:
        ctx.ac.ik.grip_table = False
        ctx.ac.ik.set_target_carton(None)
    return dict(cpose=cpose, majors=fl, along=along, holder=holder)   # both arms keep pressing for Step 6


# ------------------------------------------------------------------ Step 6: hold-and-push to the case sealer
PUSHER_ORI_COST = 0.05   # IK orientation weight of the pushing arm during the push (default IK_ORI_COST)
IK_ORI_COST = 0.5        # default orientation weight of a TCP task (control/ik.py)
F_HOLD = 12.0            # N, downward force on the seam while pushing (majors spring back up otherwise; 35 N was tried: no gain)
HOLD_D = 2000.0          # N*s/m, admittance damping of the holder force loop (1200 oscillated 2-50 N: stick-slip)
SEAL_TOL = 0.04          # m, carton centre within this of the sealer lane centre
CLOSED_DEG = 12.0        # deg, a major counts as closed below this tilt


def hold_and_push(ctx, carton, img_fn, folded):
    """Step 6: the arm on the outbound side slides its fingertip to the middle of the seam (holding both majors),
    the other arm lets go, the station drops the stop gate, the free arm pushes the carton's inbound end wall, and
    both arms follow one min-jerk displacement to the sealer lane (holder force-regulated, pusher position-
    controlled). The sealer tapes the carton; then the holder lets go and the camera checks the majors."""
    ctx.step_name = "STEP6_HOLD_PUSH"
    g = carton_geom(ctx.cfg, carton)
    cx, cy, cyaw = folded["cpose"]
    side = g["side"]                                         # outbound direction along y (+1 for B, -1 for A)
    holder = folded["holder"]
    pusher = "right" if holder == "left" else "left"
    lane_y = side * ctx.cfg["conveyor"]["lane_y"]
    travel = lane_y - cy
    rim = g["floor"] + g["depth"] + 0.0045 + 0.004            # top face of the closed majors
    ctx.ac.ik.set_target_carton(carton)
    ctx.ac.ik.grip_table = True
    try:
        # (1) the holder already presses both flap tips on the seam (end of Step 5); the pusher lets go and moves to the inbound end wall; the station drops the gate
        cur = ctx.ac.tcp(pusher)
        yield from movel(ctx, {pusher: mink.SE3.from_rotation_and_translation(
            cur.rotation(), cur.translation() + np.array([0, 0, 0.08]))}, T=1.5)
        ctx.ac.station[f"gate{carton}"] = "down"
        wall_y = cy - side * (g["iy"] / 2 + 0.004 + 0.016)    # finger side just outside the end wall
        push0 = pose([cx, wall_y, rim - 0.035], -Z, np.array([1.0, 0.0, 0.0]))
        above = pose([cx, wall_y - side * 0.02, rim + 0.06], -Z, np.array([1.0, 0.0, 0.0]))
        yield from move_to(ctx, {pusher: above}, T=3.0)
        yield from movel(ctx, {pusher: push0}, T=2.0, vmax=0.05)
        # the pusher's job is position (a slightly tilted finger pushes a wall as well as an upright one): weight its
        # orientation low so the arm-arm distance limit costs tilt, not off-centre pushing that would yaw the carton
        ctx.ac.ik.tasks[pusher].set_orientation_cost(PUSHER_ORI_COST)
        # (2) synchronized push: one shared min-jerk displacement; the holder keeps F_HOLD on the seam
        T0 = {holder: ctx.ac.tcp(holder), pusher: ctx.ac.tcp(pusher)}
        zoff = {"z": 0.0}
        n = int(12.0 / ctx.dt)
        f_trace = []
        for k in range(1, n + 1):
            d = travel * minjerk(k / n)
            fz = ctx.ac.env_force(holder)[2]
            zoff["z"] = float(np.clip(zoff["z"] - (F_HOLD - fz) * ctx.dt / HOLD_D, -0.015, 0.006))
            tg = {s: mink.SE3.from_rotation_and_translation(T0[s].rotation(), T0[s].translation() + np.array([0, d, 0]))
                  for s in (holder, pusher)}
            tg[holder] = mink.SE3.from_rotation_and_translation(tg[holder].rotation(),
                                                                tg[holder].translation() + np.array([0, 0, zoff["z"]]))
            ctx.ac.track(tg)
            f_trace.append(fz)
            if k % 50 == 0:
                ctx.log("push", d=round(float(d), 3), fz=round(float(fz), 1), zoff_mm=round(zoff["z"] * 1000, 1),
                        err_mm={s: round(float(ctx.ac.ik.err_sym(s, tg[s])[0]) * 1000, 1) for s in tg},
                        holder=ctx.ac.tcp(holder).translation().round(3).tolist())
            yield
        ctx.log("push done", travel=round(float(travel), 3), hold_force_mean=round(float(np.mean(f_trace)), 1),
                hold_force_min=round(float(np.min(f_trace[n // 10:])), 1))
        ctx.ac.station[f"seal{carton}"] = "tape"             # sealer runs the tape over the seam
        yield from wait(ctx, 1.0)
        for s in (holder, pusher):
            cur = ctx.ac.tcp(s)
            yield from movel(ctx, {s: mink.SE3.from_rotation_and_translation(
                cur.rotation(), cur.translation() + np.array([0, 0, 0.10]))}, T=1.5)
    finally:
        ctx.ac.ik.tasks[pusher].set_orientation_cost(IK_ORI_COST)
        ctx.ac.ik.grip_table = False
        ctx.ac.ik.set_target_carton(None)
    from sim.scene_builder import HOME_Q
    yield from movej(ctx, {s_: HOME_Q for s_ in SIDES}, 3.0)
    yield from wait(ctx, 1.0)
    marks = ctx.est.flap_markers(img_fn()) or {}
    ids = (40, 41) if carton == "A" else (42, 43)
    seen = {m: v for m, v in marks.items() if m in ids}
    y_est = float(np.mean([v[1][1] for v in seen.values()])) if seen else float("nan")
    in_lane = bool(abs(y_est - lane_y) < SEAL_TOL)
    # closed: both major markers visible, flat (best IPPE solution), and each about half a flap depth from the seam
    half = g["ix"] / 4
    at_place = len(seen) == 2 and abs(abs(seen[ids[0]][1][0] - seen[ids[1]][1][0]) - 2 * half) < 0.03
    closed = at_place and all(v[0] < CLOSED_DEG for v in seen.values())
    ctx.log("sealed carton check", tilt_deg={m: round(v[0], 1) for m, v in seen.items()},
            y=round(y_est, 3), in_lane=in_lane, closed=closed)
    return closed and in_lane


def settle_item(ctx, carton, f_stop=8.0):
    """After release: both closed grippers press the item top at two x positions (push-settle), force-stopped."""
    ctx.step_name = "STEP3_SETTLE"
    g = carton_geom(ctx.cfg, carton)
    cest = ctx.est.carton_pose(carton)
    item_top = g["floor"] + 2 * ctx.est.sizes[g["size"]][2]
    ctx.ac.ik.set_target_carton(carton)
    for s in SIDES:
        ctx.ac.grip(s, 255)
    for dx in (+0.045, -0.045):
        x = float(cest[0] + dx)
        ys = {"left": float(cest[1] + 0.09), "right": float(cest[1] - 0.09)}
        hi = {s: pose([x, ys[s], item_top + 0.20], -Z, X) for s in SIDES}
        yield from movel(ctx, hi, T=4.0, vmax=0.15)
        z = {s: item_top + 0.20 for s in SIDES}
        zmin = item_top + 0.017 - 0.012
        for _ in range(int(8.0 / ctx.dt)):
            done = True
            for s in SIDES:
                f = ctx.ac.env_force(s)[2]
                if f < f_stop and z[s] > zmin:
                    z[s] -= 0.03 * ctx.dt
                    done = False
            ctx.ac.track({s: pose([x, ys[s], z[s]], -Z, X) for s in SIDES})
            yield
            if done:
                break
        yield from wait(ctx, 0.7)
        yield from movel(ctx, hi, T=2.0)
    ctx.ac.ik.set_target_carton(None)
    ctx.log("item settled")


def topple_if_needed(ctx, carton, img_fn, x_item, tries=1):
    """If the item is not seen lying flat (vision), push its top edge toward +x with a closed fingertip so it
    topples flat (the standing item is a thin slab on its edge; S items have a small tipping margin)."""
    g = carton_geom(ctx.cfg, carton)
    near = "left" if g["side"] > 0 else "right"
    cest = ctx.est.carton_pose(carton)
    hx = ctx.est.sizes[g["size"]][0]
    from sim.scene_builder import HOME_Q
    for k in range(tries):
        # clear the arms out of the camera's view of the carton before judging the item
        yield from movej(ctx, {s_: HOME_Q for s_ in SIDES}, 3.0)
        yield from wait(ctx, 1.0)
        img = img_fn()
        if img is not None and ctx.est.item_flat_in_carton(img, carton):
            ctx.log("item seen flat", tries=k)
            return True
        ctx.step_name = "STEP3_TOPPLE"
        ctx.log("item not flat -> topple push", attempt=k + 1)
        ctx.ac.ik.set_target_carton(carton)
        ctx.ac.grip(near, 255)
        z_push = g["floor"] + 2 * hx - 0.03 + 0.017
        y = float(cest[1])
        x0 = float(x_item) - 0.075
        cur = ctx.ac.tcp(near).translation()
        hi = pose([x0, y, g["floor"] + 2 * hx + 0.12], -Z, X)
        yield from movel(ctx, {near: pose([cur[0], cur[1], max(cur[2], g["floor"] + 2 * hx + 0.15)], -Z, X)}, T=1.5)
        yield from movel(ctx, {near: hi}, T=3.0, vmax=0.12)
        yield from movel(ctx, {near: pose([x0, y, z_push], -Z, X)}, T=2.5, vmax=0.08)
        yield from movel(ctx, {near: pose([x0 + 0.13, y, z_push], -Z, X)}, T=4.0, vmax=0.05)
        yield from movel(ctx, {near: pose([x0 + 0.13, y, g["floor"] + 2 * hx + 0.15], -Z, X)}, T=2.0)
        ctx.ac.ik.set_target_carton(None)
    yield from movej(ctx, {s_: HOME_Q for s_ in SIDES}, 3.0)
    yield from wait(ctx, 1.0)
    img = img_fn()
    flat = bool(img is not None and ctx.est.item_flat_in_carton(img, carton))
    ctx.log("after topple", flat=flat)
    return flat
