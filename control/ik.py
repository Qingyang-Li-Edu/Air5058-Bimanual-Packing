"""Dual-arm differential IK with mink on a robot-only model (no object bodies)."""
import mink
import numpy as np

ARM_JOINTS = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
              "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
SIDES = ("left", "right")


def pose(pos, approach, closing):
    """SE3 for a TCP: z = approach, y = finger-closing axis (gripper convention)."""
    z = np.asarray(approach, float); z /= np.linalg.norm(z)
    y = np.asarray(closing, float); y = y - z * (y @ z); y /= np.linalg.norm(y)
    x = np.cross(y, z)
    return mink.SE3.from_rotation_and_translation(mink.SO3.from_matrix(np.column_stack([x, y, z])),
                                                  np.asarray(pos, float))


def _geoms_of(model, body_ids):
    return [g for g in range(model.ngeom)
            if model.geom_bodyid[g] in body_ids and model.geom_contype[g] > 0]


def _subtree(model, root):
    ids = {root}
    for b in range(model.nbody):
        p = b
        while p != 0:
            if p == root:
                ids.add(b); break
            p = model.body_parentid[p]
    return ids


class DualArmIK:
    def __init__(self, model, dt=0.02, collisions=True):
        self.model = model
        self.dt = dt
        # sensible joint windows (a cell would configure these in the controller; avoids flipped postures)
        win = {"shoulder_pan_joint": (-3.0, 3.0), "shoulder_lift_joint": (-3.3, -0.1), "elbow_joint": (0.1, 3.1),
               "wrist_1_joint": (-5.6, 1.0), "wrist_2_joint": (-3.0, -0.2), "wrist_3_joint": (-6.2, 1.0)}
        for sd in SIDES:
            for j, (lo, hi) in win.items():
                model.jnt_range[model.joint(f"{sd}/{j}").id] = [lo, hi]
        self.cfg = mink.Configuration(model)
        self.jnames = {s: [f"{s}/{j}" for j in ARM_JOINTS] for s in SIDES}
        self.qadr = {s: [model.joint(j).qposadr[0] for j in self.jnames[s]] for s in SIDES}
        self.tasks = {s: mink.FrameTask(f"{s}/tcp", "site", position_cost=1.0, orientation_cost=0.5,
                                        lm_damping=1e-3) for s in SIDES}
        self.posture = mink.PostureTask(model, cost=1e-3)
        # freeze gripper dofs (4-bar linkage is not kinematically solved here)
        vmax = {}
        for j in range(model.njnt):
            n = model.joint(j).name
            if "/g_" in n:
                vmax[n] = 0.0
            else:
                vmax[n] = np.pi
        self.limits = [mink.ConfigurationLimit(model), mink.VelocityLimit(model, vmax)]
        self.collisions = collisions
        self.base_limits = list(self.limits)
        if collisions:
            arm = {s: _subtree(model, model.body(f"{s}/base").id) for s in SIDES}
            grip = {s: _subtree(model, model.body(f"{s}/g_base_mount").id) for s in SIDES}
            self._links = {s: arm[s] - grip[s] for s in SIDES}
            self._gl = {s: _geoms_of(model, arm[s]) for s in SIDES}
            self.set_target_carton(None)

    def set_target_carton(self, target):
        """Keep-out volumes: the non-target carton blocks the whole arm; the target carton only blocks the links
        (the gripper and item must enter it). 'AB': both block the whole arm; 'links': both block the links only."""
        if not self.collisions:
            return
        m = self.model
        table = [m.geom("table").id]
        pairs = [(self._gl["left"], self._gl["right"]),
                 (_geoms_of(m, self._links["left"]), table), (_geoms_of(m, self._links["right"]), table)]
        if target and getattr(self, 'grip_table', False):   # gripper bodies must also stay off the table edge while working inside the well
            grips = {s_: set(self._gl[s_]) - set(_geoms_of(m, self._links[s_])) for s_ in SIDES}
            pairs += [(sorted(grips[s_]), table) for s_ in SIDES]
        for nm in (("A", "B") if target else ()):  # target 'AB': both cartons block the whole arm
            gid = [m.geom(g).id for g in (f"keepout{nm}", f"keepout{nm}_m-1", f"keepout{nm}_m1")]
            if target == "links" or (nm == target and target != "AB"):   # 'links': both cartons block the links only
                pairs += [(_geoms_of(m, self._links[s]), gid) for s in SIDES]
            else:
                pairs += [(self._gl[s], gid) for s in SIDES]
        self.limits = self.base_limits + [mink.CollisionAvoidanceLimit(
            m, geom_pairs=pairs, minimum_distance_from_collisions=0.004, collision_detection_distance=0.08)]

    def set_q(self, q_full):
        self.cfg.update(q_full)

    def tcp_pose(self, side):
        return self.cfg.get_transform_frame_to_world(f"{side}/tcp", "site")

    def solve(self, targets, iters=300, tol=(3e-3, 1.5), q_start=None, posture_q=None):
        """targets: {side: SE3}. Returns converged flag, per-side (pos err m, ori err deg)."""
        if q_start is not None:
            self.cfg.update(q_start)
        self.posture.set_target(self.cfg.q if posture_q is None else posture_q)
        for s, T in targets.items():
            self.tasks[s].set_target(T)
        tasks = [self.tasks[s] for s in targets] + [self.posture]
        for _ in range(iters):
            try:
                v = mink.solve_ik(self.cfg, tasks, self.dt, "daqp", limits=self.limits, damping=1e-4)
            except mink.exceptions.NoSolutionFound:
                break
            self.cfg.integrate_inplace(v, self.dt)
            if all(self.err(s, T)[0] < tol[0] and self.err(s, T)[1] < tol[1] for s, T in targets.items()):
                break
        errs = {s: self.err(s, T) for s, T in targets.items()}
        ok = all(e[0] < tol[0] * 3 and e[1] < tol[1] * 3 for e in errs.values())
        return ok, errs

    def err(self, side, T):
        cur = self.tcp_pose(side)
        d = cur.inverse() @ T
        return np.linalg.norm(d.translation()), np.degrees(np.linalg.norm(d.rotation().log()))

    def err_sym(self, side, T):
        """pose error modulo the gripper's 180deg symmetry about its approach axis"""
        flip = mink.SE3.from_rotation(mink.SO3.from_z_radians(np.pi))
        a, b = self.err(side, T), self.err(side, T @ flip)
        return a if a[1] <= b[1] else b

    def arm_q(self, side):
        return np.array([self.cfg.q[a] for a in self.qadr[side]])

    def margin_deg(self):
        """min distance to joint limits among all arm joints (deg)"""
        m = 1e9
        for s in SIDES:
            for j in self.jnames[s]:
                jid = self.model.joint(j).id
                lo, hi = self.model.jnt_range[jid]
                q = self.cfg.q[self.model.jnt_qposadr[jid]]
                m = min(m, q - lo, hi - q)
        return np.degrees(m)
