"""Generator-based motion primitives. Each primitive yields once per control tick;
the caller (FSM / skills) drives them with `yield from`. They read the latest packet through ctx."""
import mink
import numpy as np

from control.trajectory import Segment, duration_for, minjerk


class MotionFailed(Exception):
    pass


def movej(ctx, qgoal, T=2.0):
    """Joint-space min-jerk move of the sides in qgoal."""
    q0 = {s: ctx.ac.pkt.q[s].copy() for s in qgoal}
    n = max(1, int(T / ctx.dt))
    for k in range(1, n + 1):
        a = minjerk(k / n)
        for s in qgoal:
            ctx.ac.q_cmd[s] = q0[s] + (np.asarray(qgoal[s]) - q0[s]) * a
        yield
    for _ in range(int(0.3 / ctx.dt)):      # settle
        yield
    ctx.last_movej_err = {s: np.abs(np.asarray(qgoal[s]) - ctx.ac.pkt.q[s]).max() for s in qgoal}


def move_to(ctx, targets, T=None, seeds=None, via_home=True, flip_ok=True, order=None, sequential_fallback=False):
    """Static IK to Cartesian targets {side: SE3} (collision limits on), then a joint-space move. A straight joint-space
    line that comes within 3 mm of a collision geometry is routed through the ready posture (the arms' safe waypoint),
    if both legs are clear; otherwise the move is refused."""
    q = ctx.ac.solve(targets, seeds, flip_ok=flip_ok)
    if q is None:
        if sequential_fallback and len(targets) > 1:
            for side in order or targets:
                yield from move_to(ctx, {side: targets[side]}, T, seeds, via_home, flip_ok)
            return
        raise MotionFailed(f"IK failed for {list(targets)}")
    if order:                                   # one arm after the other: two arms swinging between very different
        for side in order:                      # postures at once can pass through each other
            if ctx.ac.path_clear({side: q[side]}):
                yield from movej(ctx, {side: q[side]}, T or 3.0)
                continue
            # direct joint path blocked: lift the hand straight up, swing to the target raised by 0.25 m (clear of every
            # flap) in joint space, then a Cartesian (collision-limited differential IK) descent onto the target. The
            # whole route is planned and checked before anything moves.
            from sim.scene_builder import HOME_Q
            now = ctx.ac.tcp(side)
            up = mink.SE3.from_rotation_and_translation(now.rotation(), now.translation() + [0, 0, 0.12])
            q_up = ctx.ac.solve({side: up}, [{side: ctx.pkt.q[side]}], flip_ok=False)
            q_hi = None
            for dz in (0.25, 0.15, 0.35, 0.45):        # first raised pose from which a clear route exists
                T_hi = mink.SE3.from_rotation_and_translation(targets[side].rotation(), targets[side].translation() + [0, 0, dz])
                cand = ctx.ac.solve({side: T_hi}, [{side: q[side]}, {side: np.array(HOME_Q)}], flip_ok=False)
                if (cand is not None and q_up is not None and ctx.ac.path_clear({side: q_up[side]})
                        and ctx.ac.path_clear({side: cand[side]}, {side: q_up[side]})):
                    q_hi = cand
                    break
            if q_hi is None:
                raise MotionFailed(f"joint-space path of the {side} arm is not collision free (also not from above)")
            yield from movel(ctx, {side: up}, vmax=0.10, flip_ok=False)
            yield from movej(ctx, {side: q_hi[side]}, T or 3.0)
            yield from movel(ctx, {side: targets[side]}, vmax=0.10, flip_ok=False)
        return
    if ctx.ac.clearance(q) < 0.003:
        from sim.scene_builder import HOME_Q
        qh = {s: np.array(HOME_Q) for s in q}
        if not via_home or ctx.ac.clearance(qh) < 0.003 or ctx.ac.clearance(q, qh) < 0.003:
            raise MotionFailed(f"joint-space path to {list(targets)} is not collision free")
        yield from movej(ctx, qh, 2.5)
    if T is None:
        T = max(duration_for(ctx.ac.tcp(s), targets[s], vmax=0.5, wmax=1.2, tmin=1.0) for s in targets)
    yield from movej(ctx, q, T)


def nearest_variant(cur, target):
    """The 2F-85 is symmetric about its approach axis: pick the orientation variant nearest the current one."""
    flip = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))
    f = target @ flip
    def ang(T):
        return np.linalg.norm((cur.inverse() @ T).rotation().log())
    return f if ang(f) < ang(target) else target


def movel(ctx, targets, T=None, vmax=0.2, per_tick=None, flip_ok=True):
    """Cartesian straight-line (SLERP) move with differential IK; bimanual sides share one time base.
    per_tick(t) -> optional dict of extra offsets added to targets (e.g. admittance)."""
    if flip_ok:
        targets = {s: nearest_variant(ctx.ac.tcp(s), targets[s]) for s in targets}
    if T is None:
        T = max(duration_for(ctx.ac.tcp(s), targets[s], vmax=vmax) for s in targets)
    segs = {s: Segment(ctx.ac.tcp(s), targets[s], T) for s in targets}
    n = max(1, int(T / ctx.dt))
    for k in range(1, n + 1):
        t = k * ctx.dt
        tg = {s: segs[s].at(t) for s in segs}
        if per_tick:
            tg = per_tick(t, tg)
        ctx.ac.track(tg)
        yield
    for _ in range(int(0.2 / ctx.dt)):
        ctx.ac.track({s: (per_tick(T, {s: segs[s].at(T) for s in segs})[s] if per_tick else segs[s].at(T)) for s in segs})
        yield


def wait(ctx, T):
    for _ in range(int(T / ctx.dt)):
        yield


def follow_path(ctx, fn, T, err_ok=0.004, err_stop=0.02, max_time=None, on_tick=None, settle_at=(), settle_err=0.005):
    """Shared-time bimanual path following with error-based time scaling: progress slows to a stop when either
    arm lags its reference by more than err_stop (keeps the two grippers consistent on a held object)."""
    s_ = 0.0
    t_used = 0.0
    max_time = max_time or 3.0 * T
    pending = sorted(settle_at)
    t_wait = 0.0
    while s_ < 1.0 and t_used < max_time:
        ref = fn(s_)
        err = max(float(ctx.ac.ik.err_sym(sd, ref[sd])[0]) for sd in ref)
        scale = float(np.clip((err_stop - err) / (err_stop - err_ok), 0.0, 1.0))
        if pending and s_ >= pending[0]:          # pause at a waypoint until both arms have converged
            t_wait += ctx.dt
            if err < settle_err or t_wait > 3.0:          # converged, or give up after 3 s
                pending.pop(0)
                t_wait = 0.0
            scale = 0.0
        elif pending:
            scale = min(scale, 1.0)
        nxt = min(1.0, s_ + scale * ctx.dt / T)
        if pending and nxt > pending[0]:
            nxt = pending[0]
        s_ = nxt
        ctx.ac.track(fn(s_))
        t_used += ctx.dt
        if on_tick:
            on_tick(s_, err)
        yield
    for _ in range(int(0.3 / ctx.dt)):
        ctx.ac.track(fn(1.0))
        yield
