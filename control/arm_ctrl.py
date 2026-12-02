"""Dual-arm Cartesian tracking and the wrist/gripper interface: SensorPacket in, joint + gripper commands out.

Uses only the robot-only kinematic model (arms + static cell, no products) built by the scene builder, plus the
encoders. Force sensing: the wrist F/T reads the support force of everything beyond the flange, so the controller
removes the gripper's own weight (known mass and centre, rotated into the flange frame by the current kinematics) and
a payload weight it estimated while holding the item still; what remains is the environment's push on the tool.
"""
import mink
import numpy as np

from control.ik import SIDES, DualArmIK, driver_for_gap, gap_from_driver
from control.motion import MotionFailed
from sim.scene_builder import HOME_Q, build, load_cfg

G = 9.81
HOLD_MAX_S = 1.0          # continuous infeasible tracking longer than this -> abort the motion
LEAD_MAX = 0.3            # rad: how far the joint command may run ahead of the encoders. A narrow band (0.05) made the arm lag
                          # every moving target (the servo needs ~0.2 s * joint speed of lead): sweep tracking errors of 100 mm
CMD_CLEARANCE = 0.002     # m: a joint command may not bring the arms (or an arm and itself) closer than this. The collision
                          # limit holds at the measured joints, but the command runs ahead of them (LEAD_MAX), and with a
                          # resisting flap the integrated lead drove both wrists into each other (504 N, VASE majors)
OVERCLOSE = 0.006         # m: commanded gap is this much below the item, the force limit sets the squeeze


class TrackInfeasible(MotionFailed):
    """Tracking target cannot be reached without violating a collision limit."""


class ArmCtrl:
    def __init__(self, cfg=None, dt=0.02, collisions=True):
        self.cfg = cfg or load_cfg()
        self.dt = dt
        self.model = build(self.cfg, robot_only=True).compile()
        self._keepout0 = {g: self.model.geom_pos[g].copy() for g in range(self.model.ngeom)
                          if self.model.geom(g).name.startswith("keepout")}
        self.ik = DualArmIK(self.model, dt=dt, collisions=collisions)
        self.qadr = self.ik.qadr
        self.q_full = np.zeros(self.model.nq)
        self.q_cmd = {s: np.array(HOME_Q) for s in SIDES}
        self.last_target, self.last_target_t = {}, {}
        self.grip_cmd = {s: 0.0 for s in SIDES}
        self.grip_force = {}
        self.station = {}             # pack-station requests forwarded with the command
        self.payload = {s: 0.0 for s in SIDES}      # N, weight of a held item carried by this gripper
        self.tool_m = self.ik.tool_mass()
        self.n_hold_run = 0
        self.pkt = None

    # ---- state ----
    def update(self, pkt):
        if self.pkt is None:
            for s in SIDES:
                self.q_cmd[s] = pkt.q[s].copy()
        for s in SIDES:
            for a, v in zip(self.qadr[s], pkt.q[s]):
                self.q_full[a] = v
        self.ik.set_q(self.q_full)
        for s in SIDES:                                 # collision geometry follows the measured gripper opening
            self.ik.set_grip(s, pkt.grip[s])
        self.pkt = pkt

    def tcp(self, side):
        return self.ik.tcp_pose(side)

    def gap(self, side):
        return gap_from_driver(self.pkt.grip[side])

    def set_carton(self, name, state="open", y=None):
        """Planner keep-out of carton `name` ('A' | 'B' | None) standing at line position y (default: the station)."""
        dy = 0.0 if y is None else y - self.cfg["line"]["nest_y"]
        for g, p in self._keepout0.items():
            self.model.geom_pos[g] = p + [0.0, dy, 0.0]
        self.ik.set_carton(name, state, gripper_inside=state == "majors_folded")

    # ---- forces ----
    def ft_world(self, side):
        R = self.ik.cfg.get_transform_frame_to_world(f"{side}/ft", "site").rotation().as_matrix()
        return R @ self.pkt.ft[side][:3]

    def env_force(self, side):
        """Force of the environment on the gripper, world frame (N), with the gripper's own weight and the
        estimated payload removed (so pressing down reads positive z)."""
        return self.env_force_raw(side) + np.array([0.0, 0.0, self.payload[side]])

    def env_force_raw(self, side):
        """Same without the payload deduction (used to estimate the payload)."""
        return np.array([0.0, 0.0, self.tool_m * G]) - self.ft_world(side)

    # ---- gripper ----
    def grip_to(self, side, gap, force=None):
        """Close towards pad gap `gap` (m); `force` (tendon force limit) bounds the squeeze."""
        self.grip_cmd[side] = float(255.0 * driver_for_gap(max(gap - OVERCLOSE, 0.0)) / 0.8)
        if force is not None:
            self.grip_force[side] = float(force)

    def sync(self, *sides):
        """Drop the wound-up part of the joint command: command = encoders (call before letting go of a contact)."""
        for s in sides or SIDES:
            self.q_cmd[s] = self.pkt.q[s].copy()

    def grip_open(self, side, gap=None):
        """Open fully, or to pad gap `gap`."""
        self.grip_cmd[side] = 0.0 if gap is None else float(255.0 * driver_for_gap(gap) / 0.8)

    # ---- command ----
    def track(self, targets, max_dq=0.06, max_lead=LEAD_MAX, max_down_lead=None):
        """Track Cartesian targets with an optional world-vertical command lead limit in metres."""
        for s, T in targets.items():
            self.ik.tasks[s].set_target(T)
            self.last_target[s] = T
            self.last_target_t[s] = self.pkt.t
        tasks = [self.ik.tasks[s] for s in targets]
        self.ik.posture.set_target(self.q_full)
        try:
            v = mink.solve_ik(self.ik.cfg, tasks + [self.ik.posture], self.dt, "daqp",
                              limits=self.ik.limits, damping=1e-3)
        except mink.exceptions.NoSolutionFound:      # infeasible under the collision limits: hold, never drop them
            self.n_hold_run += 1
            if self.n_hold_run * self.dt > HOLD_MAX_S:
                self.n_hold_run = 0
                raise TrackInfeasible(f"IK infeasible under collision limits for {HOLD_MAX_S}s") from None
            return self.cmd()
        self.n_hold_run = 0
        prev = {s: self.q_cmd[s].copy() for s in targets}
        for s in targets:
            dq = np.clip(np.array([v[self.model.joint(j).dofadr[0]] for j in self.ik.jnames[s]]) * self.dt,
                         -max_dq, max_dq)
            # integrate the *command* (integral action), keep it within a band around the encoders (see LEAD_MAX); a
            # blocked arm winds the command up, so contact skills call `sync` before they let go
            q = self.pkt.q[s]
            self.q_cmd[s] = np.clip(self.q_cmd[s] + dq, q - max_lead, q + max_lead)
            if max_down_lead is not None:
                frame = f"{s}/tcp"
                jac = self.ik.cfg.get_frame_jacobian(frame, "site")
                dofs = [self.model.joint(j).dofadr[0] for j in self.ik.jnames[s]]
                world_z = self.tcp(s).rotation().as_matrix()[2]
                down = -world_z @ jac[:3, dofs]
                delta = self.q_cmd[s] - q
                vertical = down * delta
                excess = vertical.sum() - max_down_lead
                if excess > 0.0:
                    pushing_down = vertical > 0.0
                    delta[pushing_down] *= 1.0 - excess / vertical[pushing_down].sum()
                    self.q_cmd[s] = q + delta
        if self.ik.collisions:
            self._guard_command(prev)
        return self.cmd()

    def _guard_command(self, prev):
        """Never wind a joint command further into a collision: if the new commands bring the robot geometry closer
        than CMD_CLEARANCE (and closer than the previous commands), hold the arm whose step does it (trying one arm,
        then both), so the other arm keeps working."""
        def clearance(hold):
            q = self.q_full.copy()
            for s in SIDES:
                q[self.qadr[s]] = prev[s] if s in hold else self.q_cmd[s]
            return self.ik.robot_clearance(q)
        c_new = clearance(())
        c_old = clearance(tuple(prev))
        if c_new >= CMD_CLEARANCE or c_new >= c_old:
            return
        for hold in [(s,) for s in prev] + [tuple(prev)]:
            if len(hold) == len(prev) or clearance(hold) >= min(CMD_CLEARANCE, c_old):
                for s in hold:
                    self.q_cmd[s] = prev[s]
                return

    def cmd(self):
        c = dict(q={s: self.q_cmd[s].copy() for s in SIDES}, grip=dict(self.grip_cmd), station=dict(self.station))
        if self.grip_force:
            c["grip_force"] = dict(self.grip_force)
        return c

    # ---- static planning ----
    def solve(self, targets, seeds=None, iters=600, flip_ok=True):
        """Collision-limited static IK for {side: SE3}. `seeds` are full joint vectors or {side: q6} dicts to start
        from (default: the current joints); the 2F-85 is symmetric about its approach axis, so the grasp turned by
        180 deg is tried as well. Returns {side: q6} nearest to the current joints, or None."""
        q_cur = self.q_full.copy()
        flip = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))
        best, bd = None, np.inf
        q_home = q_cur.copy()
        for s in SIDES:
            q_home[self.qadr[s]] = HOME_Q
        for seed in (seeds or [q_cur, q_home]):
            q0 = q_cur.copy()
            if isinstance(seed, dict):
                for s, q in seed.items():
                    q0[self.qadr[s]] = q
            else:
                q0 = np.asarray(seed, float)
            for f in ((False, True) if flip_ok else (False,)):
                tg = {s: (T @ flip if f else T) for s, T in targets.items()}
                ok, _ = self.ik.solve(tg, iters=iters, q_start=q0, posture_q=q0)
                if not ok:
                    continue
                sol = {s: self.ik.arm_q(s) for s in targets}
                dist = max(np.abs(sol[s] - self.pkt.q[s]).max() for s in targets)
                if dist < bd:
                    best, bd = sol, dist
        self.ik.set_q(q_cur)
        return best

    def _owner(self, geom):
        n = self.model.body(self.model.geom_bodyid[geom]).name
        return n.split("/")[0] if "/" in n else None

    def clearance(self, q_to, q_from=None, n=30):
        """Smallest distance (m) between a geometry of a MOVING arm (a side in q_to) and anything it must keep clear
        of, along the joint-space line q_from (default: current) -> q_to. Pairs that do not involve a moving arm cannot
        change along the path, so a resting arm sitting at an obstacle's safety skin does not count."""
        q_from = {**{s: self.pkt.q[s].copy() for s in SIDES}, **(q_from or {})}
        moving = set(q_to)
        best = np.inf
        for t in np.linspace(0, 1, n):
            full = self.q_full.copy()
            for s in SIDES:
                full[self.qadr[s]] = (1 - t) * np.asarray(q_from[s]) + t * np.asarray(q_to.get(s, q_from[s]))
            best = min(best, self.ik.min_distance(full, moving=moving, owner=self._owner))
        return best

    def path_clear(self, q_to, q_from=None, margin=0.003, n=30):
        """The joint-space line keeps `margin` between the moving arms and every collision geometry (hard floor)."""
        return self.clearance(q_to, q_from, n=n) >= margin
