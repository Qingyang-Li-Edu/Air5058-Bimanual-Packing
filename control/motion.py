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


def move_to(ctx, targets, T=None):
    """Plan IK to Cartesian targets {side: SE3}, then joint-space move."""
    q = ctx.ac.plan_q(targets)
    if q is None:
        raise MotionFailed(f"IK failed for {list(targets)}")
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


def movel(ctx, targets, T=None, vmax=0.2, per_tick=None):
    """Cartesian straight-line (SLERP) move with differential IK; bimanual sides share one time base.
    per_tick(t) -> optional dict of extra offsets added to targets (e.g. admittance)."""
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
