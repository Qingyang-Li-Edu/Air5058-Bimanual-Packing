"""Generator-based motion primitives. Each primitive yields once per control tick;
the caller (FSM / skills) drives them with `yield from`. They read the latest packet through ctx."""
import mink
import numpy as np

from control.ik import raised
from control.trajectory import Segment, duration_for, minjerk
from sim.scene_builder import HOME_Q


class MotionFailed(Exception):
    pass


def movej(ctx, qgoal, T=2.0):
    """Joint-space min-jerk move of the sides in qgoal: {side: q6}, or {side: [q6, ...]} for a piecewise-linear path
    through checked waypoints on one min-jerk time base."""
    pts = {s: [ctx.ac.pkt.q[s].copy()] + [np.asarray(q) for q in (g if np.ndim(g) == 2 else [g])]
           for s, g in qgoal.items()}
    n = max(1, int(T / ctx.dt))
    for k in range(1, n + 1):
        for s, p in pts.items():
            u = minjerk(k / n) * (len(p) - 1)
            i = min(int(u), len(p) - 2)
            ctx.ac.q_cmd[s] = p[i] + (p[i + 1] - p[i]) * (u - i)
        yield
    yield from wait(ctx, 0.3)               # settle


DESCENT_STEPS = 10


def _vertical_path(ctx, side, q_goal, target, dz):
    """Joint waypoints straight up from the solved target posture q_goal to `target` raised by dz (bottom to top):
    each solved under the collision limits from the one below it, with a clear joint line between neighbours, so the
    way down ends exactly in q_goal. None if any step is not clear."""
    path = [q_goal]
    for k in range(1, DESCENT_STEPS + 1):
        sol = ctx.ac.solve({side: raised(target, dz * k / DESCENT_STEPS)}, [{side: path[-1]}], flip_ok=False)
        if sol is None or not ctx.ac.path_clear({side: sol[side]}, {side: path[-1]}):
            return None
        path.append(sol[side])
    return path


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
            # flap) in joint space, then descend vertically onto the target along joint waypoints. The whole route is
            # planned and checked before anything moves.
            now = ctx.ac.tcp(side)
            up = raised(now, 0.12)
            q_up = ctx.ac.solve({side: up}, [{side: ctx.pkt.q[side]}], flip_ok=False)
            route = None
            if q_up is not None and ctx.ac.path_clear({side: q_up[side]}):
                for dz in (0.25, 0.15, 0.35, 0.45):    # first raised pose from which a clear route exists
                    path = _vertical_path(ctx, side, q[side], targets[side], dz)
                    if path is not None and ctx.ac.path_clear({side: path[-1]}, {side: q_up[side]}):
                        route = path, dz
                        break
            if route is None:
                raise MotionFailed(f"joint-space path of the {side} arm is not collision free (also not from above)")
            path, dz = route
            yield from movel(ctx, {side: up}, vmax=0.10, flip_ok=False)
            yield from movej(ctx, {side: path[-1]}, T or 3.0)
            yield from movej(ctx, {side: path[-2::-1]}, max(1.0, dz / 0.10))
        return
    if ctx.ac.clearance(q) < 0.003:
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
        tg = {s: seg.at(T) for s, seg in segs.items()}
        ctx.ac.track(per_tick(T, tg) if per_tick else tg)
        yield


def wait(ctx, T):
    for _ in range(int(T / ctx.dt)):
        yield

