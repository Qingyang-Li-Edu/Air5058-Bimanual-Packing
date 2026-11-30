"""Dual-arm Cartesian tracking: SensorPacket in, joint position commands out.

Uses only the robot-only kinematic model (same builder, no objects) + encoders.
"""
import mink
import numpy as np

from control.ik import SIDES, DualArmIK
from control.motion import MotionFailed
from sim.scene_builder import HOME_Q, build, load_cfg

GRIP_CLOSED = 255.0
HOLD_MAX_S = 1.0          # continuous infeasible tracking longer than this -> abort the motion


class TrackInfeasible(MotionFailed):
    """Tracking target cannot be reached without violating a collision limit."""


class ArmCtrl:
    def __init__(self, cfg=None, dt=0.02, collisions=True):
        self.cfg = cfg or load_cfg()
        self.dt = dt
        self.model = build(self.cfg, robot_only=True).compile()
        self.ik = DualArmIK(self.model, dt=dt, collisions=collisions)
        self.q_full = np.zeros(self.model.nq)
        self.qadr = self.ik.qadr
        self.q_cmd = {s: np.array(HOME_Q) for s in SIDES}
        self.last_target_t = {}
        self.last_target = {}                      # latest Cartesian target given to track() per side
        self.grip_cmd = {s: 0.0 for s in SIDES}
        self.station = {}             # pack-station requests forwarded with the command (holders, gate)

    # ---- state ----
    def update(self, pkt):
        if not hasattr(self, 'pkt'):
            for s in SIDES:
                self.q_cmd[s] = pkt.q[s].copy()
        for s in SIDES:
            for a, v in zip(self.qadr[s], pkt.q[s]):
                self.q_full[a] = v
        self.ik.set_q(self.q_full)
        self.pkt = pkt

    def tcp(self, side):
        return self.ik.tcp_pose(side)

    def set_carton_state(self, name, minors_folded=False, majors_folded=False):
        """Update the planner's static keep-out boxes of carton `name` to the carton's current state. They are built
        for the open carton (majors held at the station angle, minors standing); once flaps are folded the volume above
        the rim is free again and must not block the arm links. Called by the skills after each folding phase."""
        cfg, m = self.cfg, self.model
        cc = cfg["cartons"][name]
        hx, hy, hz = cfg["items"][cc["size"]]["half"]
        cl = cfg["cartons"]["clearance"]
        z0 = cfg["conveyor"]["z"] + cc.get("riser", 0.0)
        rim = z0 + 0.006 + 2 * hz + 0.042
        flat_top = rim + 0.014                                   # folded flaps: board + hinge offset + margin
        if majors_folded:
            gid = m.geom(f"keepout{name}").id
            m.geom_size[gid] = [hx + cl / 2 + 0.02, hy + cl / 2 + 0.02, (flat_top - z0) / 2]
            m.geom_pos[gid] = [cc["center"][0], cc["center"][1], (flat_top + z0) / 2]
        if minors_folded:
            for sy in (-1, 1):
                gid = m.geom(f"keepout{name}_m{sy}").id
                m.geom_size[gid] = [hx + cl / 2 + 0.02, 0.02, (flat_top - rim) / 2]
                m.geom_pos[gid] = [cc["center"][0], cc["center"][1] + sy * (hy + cl / 2), (flat_top + rim) / 2]

    def fk(self, side, q_arms):
        """TCP pose of `side` for arm joints q_arms {side: q6} (other joints at their current values)."""
        full = self.q_full.copy()
        for s, q in q_arms.items():
            for a, v in zip(self.qadr[s], q):
                full[a] = v
        self.ik.set_q(full)
        T = self.ik.tcp_pose(side)
        self.ik.set_q(self.q_full)
        return T

    def ft_world(self, side):
        """wrist F/T force rotated to the world frame (N)."""
        R = self.ik.cfg.get_transform_frame_to_world(f"{side}/ft", "site").rotation().as_matrix()
        return R @ self.pkt.ft[side][:3]

    def tare(self):
        """Record the free-space (gripper weight) force in the world frame."""
        self.f_tare = {s: self.ft_world(s) for s in SIDES}

    def env_force(self, side):
        """Force exerted by the environment on the gripper, world frame (N)."""
        return -(self.ft_world(side) - self.f_tare[side])

    def ft_tcp(self, side):
        return self.tcp(side).rotation().as_matrix().T @ self.ft_world(side)

    # ---- command ----
    def track(self, targets, max_dq=0.06):
        """targets: {side: SE3}. Sets q_cmd for those sides (other arms hold their last command)."""
        for s, T in targets.items():
            self.ik.tasks[s].set_target(T)
            self.last_target[s] = T                  # for the error log (robot-target error)
            self.last_target_t[s] = self.pkt.t
        tasks = [self.ik.tasks[s] for s in targets]
        self.ik.posture.set_target(self.q_full)
        # sides not in targets: hold by posture on their joints (posture task covers all)
        try:
            v = mink.solve_ik(self.ik.cfg, tasks + [self.ik.posture], self.dt, "daqp",
                              limits=self.ik.limits, damping=1e-3)
        except mink.exceptions.NoSolutionFound:      # infeasible under the collision limits: hold, never drop them
            self.n_hold = getattr(self, "n_hold", 0) + 1
            self.n_hold_run = getattr(self, "n_hold_run", 0) + 1
            if self.n_hold_run * self.dt > HOLD_MAX_S:
                self.n_hold_run = 0
                raise TrackInfeasible(f"IK infeasible under collision limits for {HOLD_MAX_S}s") from None
            return self.cmd()
        self.n_hold_run = 0
        for s in targets:
            dq = np.clip(np.array([v[self.model.joint(j).dofadr[0]] for j in self.ik.jnames[s]]) * self.dt,
                         -max_dq, max_dq)
            # integrate the *command* (integral action), keep it within a band around the encoders
            self.q_cmd[s] = np.clip(self.q_cmd[s] + dq, self.pkt.q[s] - 0.3, self.pkt.q[s] + 0.3)
        return self.cmd()

    def grip(self, side, value):
        self.grip_cmd[side] = float(value)

    def cmd(self):
        return dict(q={s: self.q_cmd[s].copy() for s in SIDES}, grip=dict(self.grip_cmd), station=dict(self.station))

    # ---- static joint-space planning (MoveJ targets) ----
    def plan_q(self, targets, iters=500, seeds=None, max_dist=3.5):
        """Static IK for {side: SE3} from several seeds / gripper-flip variants (the 2F-85 is symmetric
        about its approach axis). Returns the solution closest (joint space) to the current state."""
        q_cur = self.q_full.copy()
        q_home = q_cur.copy()
        for s in SIDES:
            for a, v in zip(self.qadr[s], HOME_Q):
                q_home[a] = v
        flip = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))
        best, bd = None, 1e9
        sides = list(targets)
        variants = [tuple(0 for _ in sides)] + [tuple(int(i == j) for j in range(len(sides))) for i in range(len(sides))]
        if len(sides) > 1:
            variants.append(tuple(1 for _ in sides))
        for seed in (seeds or [q_cur, q_home]):
            for var in variants:
                tg = {s_: (targets[s_] @ flip if f else targets[s_]) for s_, f in zip(sides, var)}
                self.ik.set_q(seed)
                ok, errs = self.ik.solve(tg, iters=iters, q_start=seed, posture_q=seed)
                if not ok:
                    continue
                sol = {s_: self.ik.arm_q(s_) for s_ in targets}
                dist = max(np.abs(sol[s_] - self.pkt.q[s_]).max() for s_ in targets)
                if dist < bd:
                    best, bd = sol, dist
                if bd < max_dist * 0.5:
                    break
            if best is not None and bd < max_dist:
                break
        if best is None and seeds is None:         # random restarts (e.g. unusual wrist branch needed)
            rng = np.random.default_rng(1)
            for c in self.candidates(targets, n_random=24, iters=300, rng=rng):
                dist = max(np.abs(c[s_] - self.pkt.q[s_]).max() for s_ in targets)
                if dist < bd:
                    best, bd = c, dist
        self.ik.set_q(q_cur)
        return best

    def candidates(self, targets, n_random=10, iters=400, rng=None):
        """All distinct IK solutions {side: q6} for `targets` (seeds: current, ready, random; both gripper flips)."""
        rng = rng or np.random.default_rng(0)
        q_cur = self.q_full.copy()
        q_home = q_cur.copy()
        for s in SIDES:
            for a, v in zip(self.qadr[s], HOME_Q):
                q_home[a] = v
        seeds = [q_cur, q_home]
        for _ in range(n_random):
            sd = q_cur.copy()
            for s in SIDES:
                for a, (lo, hi) in zip(self.qadr[s], [(-1.5, 1.0), (-2.8, -0.8), (0.5, 3.0), (-3.6, -0.5),
                                                      (-2.5, -0.7), (-5.0, 0.0)]):
                    sd[a] = rng.uniform(lo, hi)
            seeds.append(sd)
        flip = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))
        sides = list(targets)
        variants = [tuple(0 for _ in sides)] + [tuple(int(i == j) for j in range(len(sides))) for i in range(len(sides))]
        if len(sides) > 1:
            variants.append(tuple(1 for _ in sides))
        out = []
        for seed in seeds:
            for var in variants:
                tg = {s_: (targets[s_] @ flip if f else targets[s_]) for s_, f in zip(sides, var)}
                self.ik.set_q(seed)
                ok, _ = self.ik.solve(tg, iters=iters, q_start=seed, posture_q=seed)
                if not ok:
                    continue
                sol = {s_: self.ik.arm_q(s_) for s_ in sides}
                if all(max(np.abs(sol[s_] - o[s_]).max() for s_ in sides) > 0.3 for o in out):
                    out.append(sol)
        self.ik.set_q(q_cur)
        return out

    def follow(self, q_arms, pose_fn, n=60):
        """Like rollout but returns the final arm joints {side: q6} (or None if tracking failed)."""
        out = {}
        err, _ = self.rollout(q_arms, pose_fn, n=n, _final=out)
        return out if err < 0.02 else None

    def rollout(self, q_arms, pose_fn, n=60, _final=None, _trace=None):
        """Offline IK continuation through pose_fn(a) for a in [0,1] starting from arm joints q_arms.
        Returns (max position error m, min joint margin deg)."""
        q_cur = self.q_full.copy()
        full = q_cur.copy()
        for s in q_arms:
            for a, v in zip(self.qadr[s], q_arms[s]):
                full[a] = v
        self.ik.set_q(full)
        worst, mg = 0.0, 1e9
        sides = list(q_arms)
        for k in range(1, n + 1):
            tg = pose_fn(k / n)
            for s in sides:
                self.ik.tasks[s].set_target(tg[s])
            self.ik.posture.set_target(full)
            try:
                v = mink.solve_ik(self.ik.cfg, [self.ik.tasks[s] for s in sides] + [self.ik.posture], 0.05, "daqp",
                                  limits=self.ik.limits, damping=1e-3)
            except mink.exceptions.NoSolutionFound:
                worst = 1.0
                break
            self.ik.cfg.integrate_inplace(v, 0.05)
            e_now = max(self.ik.err(s, tg[s])[0] for s in sides)
            worst = max(worst, e_now)
            mg = min(mg, self.ik.margin_deg())
            if _trace is not None:
                _trace.append((k / n, float(e_now), self.ik.cfg.q.copy()))
        if _final is not None:
            for s in sides:
                _final[s] = self.ik.arm_q(s)
        self.ik.set_q(q_cur)
        return worst, mg

    def path_clearance(self, q_to, q_from=None, n=40):
        """Minimum distance (m) between any arm geom and the carton keep-out boxes along the joint-space line
        from q_from (default: current joints) to q_to."""
        import mujoco as mj
        m = self.model
        d = mj.MjData(m)
        q_from = q_from or {s: self.pkt.q[s].copy() for s in SIDES}
        from control.ik import _geoms_of, _subtree
        if not hasattr(self, "_all_arm_geoms"):
            self._all_arm_geoms = [g for s in SIDES for g in _geoms_of(m, _subtree(m, m.body(f"{s}/base").id))]
            self._keepouts = [m.geom("keepoutA").id, m.geom("keepoutB").id]
        ft = np.zeros(6)
        best = 1e9
        for k in range(n + 1):
            a = k / n
            full = self.q_full.copy()
            for s in SIDES:
                qa = np.asarray(q_from[s]) * (1 - a) + np.asarray(q_to[s]) * a
                for ad, v in zip(self.qadr[s], qa):
                    full[ad] = v
            d.qpos[:] = full
            mj.mj_kinematics(m, d)
            for gi in self._all_arm_geoms:
                for gk in self._keepouts:
                    best = min(best, mj.mj_geomDistance(m, d, gi, gk, 0.2, ft))
        return best
