"""Dual-arm differential IK with mink on a robot-only model (no object bodies)."""
import mink
import mujoco
import numpy as np

from sim.scene_builder import holder_positions, load_cfg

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


def driver_for_gap(gap):
    """2F-85 driver joint angle at which the pads are `gap` (m) apart (inverse of the linkage's measured map)."""
    return float(np.clip((0.0467 - (gap + 0.008) / 2) / 0.053, 0.0, 0.8))


def _gripper_table(model, n=12):
    """Gripper linkage joint angles vs. driver angle, from closing the robot-only model's left gripper on nothing."""
    d = mujoco.MjData(model)
    jl = [j for j in range(model.njnt) if model.joint(j).name.startswith("left/g_")]
    act = model.actuator("left/g_fingers_actuator").id
    drv, rows = [], []
    for u in np.linspace(0, 255, n):
        d.ctrl[act] = u
        for _ in range(400):
            mujoco.mj_step(model, d)
        drv.append(d.joint("left/g_right_driver_joint").qpos[0])
        rows.append([d.qpos[model.jnt_qposadr[j]] for j in jl])
    order = np.argsort(drv)
    return np.asarray(drv)[order], np.asarray(rows)[order]


class DualArmIK:
    def __init__(self, model, dt=0.02, collisions=True, station_cfg=None):
        self.model = model
        self.station_cfg = station_cfg or load_cfg()
        self.dt = dt
        # sensible joint windows (a cell would configure these in the controller; avoids flipped postures)
        win = {"shoulder_pan_joint": (-3.0, 3.0), "shoulder_lift_joint": (-3.3, -0.1), "elbow_joint": (0.1, 3.1),
               "wrist_1_joint": (-5.6, 2.2), "wrist_2_joint": (-3.0, 3.0), "wrist_3_joint": (-6.2, 6.2)}
        for sd in SIDES:
            for j, (lo, hi) in win.items():
                model.jnt_range[model.joint(f"{sd}/{j}").id] = [lo, hi]
        self.cfg = mink.Configuration(model)
        self._kin = mujoco.MjData(model)             # scratch state for clearance / tool-model queries
        self._grip_table = _gripper_table(model)
        self.jnames = {s: [f"{s}/{j}" for j in ARM_JOINTS] for s in SIDES}
        self.qadr = {s: [model.joint(j).qposadr[0] for j in self.jnames[s]] for s in SIDES}
        gj = {s: [j for j in range(model.njnt) if model.joint(j).name.startswith(f"{s}/g_")] for s in SIDES}
        self._grip_adr = {s: [model.jnt_qposadr[j] for j in gj[s]] for s in SIDES}
        self._grip_rng = {s: [model.jnt_range[j] if model.jnt_limited[j] else (-np.inf, np.inf) for j in gj[s]]
                          for s in SIDES}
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
            self._links = {s: _geoms_of(model, arm[s] - grip[s]) for s in SIDES}
            self._grip = {s: _geoms_of(model, grip[s]) for s in SIDES}
            static = [g for g in range(model.ngeom) if model.geom_bodyid[g] == 0 and model.geom_contype[g] > 0
                      and model.geom(g).name not in ("floor",) and not model.geom(g).name.startswith("keepout")]
            touch = ("table", "bin_", "belt_infeed")          # surfaces the fingers work on or right next to
            # an arm's proximal links against its own gripper (wrist links are adjacent to the gripper and excluded): a
            # folded-back posture can press the gripper base into the upper arm (measured -1.6 mm, 377 N, VASE majors)
            self._self_links = {s: [g for g in self._links[s] if model.body(model.geom_bodyid[g]).name.split("/")[-1]
                                    in ("shoulder_link", "upper_arm_link", "forearm_link")] for s in SIDES}
            self._static_links = {s: [g for g in static if model.geom(g).name != f"ped_{s}"] for s in SIDES}
            self._static_grip = [g for g in static if not model.geom(g).name.startswith(touch)]
            self.set_carton(None)

    def set_carton(self, carton, state="open", gripper_inside=False, y=None):
        """Collision limits: arm-arm, arm links vs the static cell, grippers vs the static cell except the surfaces
        they work on, and the keep-out volumes of carton `carton` ('A' | 'B' | None) standing at the packing station
        in `state` ('open' | 'flaps_standing' | 'majors_standing' | 'majors_folded'). The walls keep every arm geom out; the open flaps
        keep the links out, and the gripper too unless gripper_inside (folding: the fingers push the flaps)."""
        if not self.collisions:
            return
        m = self.model
        line = self.station_cfg["line"]
        holder_y = (line["nest_y"] if y is None else y) if carton and state == "open" else line["nest_y"]
        for name, pos in holder_positions(self.station_cfg, carton or "B", holder_y,
                                          retracted=not carton or state != "open").items():
            m.geom_pos[m.geom(name).id] = pos
        pairs = [(self._links["left"] + self._grip["left"], self._links["right"] + self._grip["right"])]
        for s in SIDES:
            pairs += [(self._links[s], self._static_links[s]), (self._grip[s], self._static_grip),
                      (self._self_links[s], self._grip[s])]
        if carton:
            names = [f"keepout{carton}_w{a}{k}" for a in "xy" for k in (-1, 1)]
            if state == "open":                              # flaps held open outward by the holders
                names += [f"keepout{carton}_maj{k}" for k in (-1, 1)] + [f"keepout{carton}_min{k}" for k in (-1, 1)]
            elif state == "flaps_standing":                  # holders retracted: all four flaps vertical
                names += [f"keepout{carton}_maj90{k}" for k in (-1, 1)] + [f"keepout{carton}_min90{k}" for k in (-1, 1)]
            elif state == "majors_standing":                 # minors folded flat, majors still vertical
                names += [f"keepout{carton}_maj90{k}" for k in (-1, 1)]
            walls, flaps = [m.geom(n).id for n in names[:4]], [m.geom(n).id for n in names[4:]]
            for s in SIDES:
                pairs.append((self._links[s] + self._grip[s], walls))
                if flaps:
                    pairs.append((self._links[s] if gripper_inside else self._links[s] + self._grip[s], flaps))
        self.pairs = pairs
        self.limits = self.base_limits + [mink.CollisionAvoidanceLimit(
            m, geom_pairs=pairs, minimum_distance_from_collisions=0.004, collision_detection_distance=0.08)]

    def set_grip(self, side, driver):
        """Put the gripper linkage of `side` at the measured driver angle (0 open .. 0.8 closed), so collision limits
        see the fingers as they are (an open 2F-85 is 85 mm wide, one closed on a 40 mm web much narrower)."""
        drv, rows = self._grip_table
        q = self.cfg.q.copy()
        for k, (a, (lo, hi)) in enumerate(zip(self._grip_adr[side], self._grip_rng[side])):
            q[a] = np.clip(np.interp(driver, drv, rows[:, k]), lo + 1e-4, hi - 1e-4)
        self.cfg.update(q)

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

    # ---- kinematic queries on the robot-only model ----
    def _pose_kin(self, q):
        self._kin.qpos[:] = q
        mujoco.mj_kinematics(self.model, self._kin)

    def min_distance(self, q=None, moving=None, owner=None, pairs=None):
        """Smallest distance (m) over the collision-limit pairs at joint vector q (default: the current one). With
        `moving` (arm sides) and `owner` (geom -> side) only pairs with a geom of a moving arm are counted."""
        self._pose_kin(self.cfg.q if q is None else q)
        ft, best = np.zeros(6), np.inf
        for ga, gb in (pairs or self.pairs):
            for a in ga:
                oa = owner(a) if owner else None
                for b in gb:
                    if moving is not None and oa not in moving and owner(b) not in moving:
                        continue
                    best = min(best, mujoco.mj_geomDistance(self.model, self._kin, a, b, 0.05, ft))
        return best

    def tool_model(self, side="left"):
        """Mass (kg) and centre of mass (flange frame) of the gripper."""
        m, d = self.model, self._kin
        self._pose_kin(self.cfg.q)
        ids = [b for b in range(m.nbody) if m.body(b).name.startswith(f"{side}/g_")]
        mass = sum(m.body_mass[b] for b in ids)
        mujoco.mj_comPos(m, d)
        com = sum(m.body_mass[b] * d.xipos[b] for b in ids) / mass
        ft = m.site(f"{side}/ft").id
        return mass, d.site_xmat[ft].reshape(3, 3).T @ (com - d.site_xpos[ft])
