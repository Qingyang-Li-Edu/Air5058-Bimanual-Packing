"""World = MuJoCo model + data + environment-side models (faults, sealer). Produces SensorPacket.

This module owns model/data. perception/, control/, fsm/ only ever see `SensorPacket`.
"""
from dataclasses import dataclass

import mujoco
import numpy as np

from sim.scene_builder import HOME_Q, build, load_cfg
from sim.uncertainty import FaultModel, apply_jitter, sample_episode

ARM_J = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint",
         "wrist_2_joint", "wrist_3_joint"]
SIDES = ("left", "right")
MAJOR_MEMORY_DEG = 92.0       # board memory pulls a released major back toward the blank's plane (vertical)
MAJOR_MEMORY_K = 0.15         # N m / rad: stands the flap up from the holder angle (rest within ~11 deg of 92: crease friction / K); a folded major springs back up
MAJOR_CREASE_FRICTION = 0.03  # N m, crease friction


@dataclass
class SensorPacket:
    t: float
    q: dict                 # side -> (6,) joint encoders
    dq: dict
    grip: dict              # side -> gripper driver joint angle (0 open .. 0.8 closed)
    ft: dict                # side -> (6,) wrist F/T [Fx Fy Fz Tx Ty Tz] in the sensor frame
    overhead: object = None   # RGB frame or None (new frame only at camera rate / dropped)
    scanner: object = None


class World:
    def __init__(self, cfg=None, seed=0, f1=True, f2=True, episode=None, cam_hz=10.0, render=True):
        self.cfg = cfg or load_cfg()
        self.rng = np.random.default_rng(seed)
        self.ep = episode or sample_episode(self.cfg, self.rng)
        ep = self.ep
        sku = self.cfg["items"][ep["size"]]["sku"]
        top, bot = (sku, 1) if ep["sku_up"] else (1, sku)
        spec = build(self.cfg, item=dict(size=ep["size"], pos=ep["pos"], yaw=ep["yaw"], top_id=top,
                                         bottom_id=bot, ballast_mass=ep["ballast_mass"]))
        self.model = spec.compile()
        self.data = mujoco.MjData(self.model)
        self.faults = FaultModel(np.random.default_rng(seed + 1000), f1, f2, **cfg.get("faults", {}))
        self.dt = self.model.opt.timestep
        m = self.model
        self.aid = {}
        for s in SIDES:
            self.aid[s] = [m.actuator(f"{s}/{j[:-6]}").id for j in ARM_J]
            self.aid[s + "_g"] = m.actuator(f"{s}/g_fingers_actuator").id
        self._reset_state()
        self.cam_hz = cam_hz
        self._next_cam = 0.0
        self.renderer = mujoco.Renderer(m, self.cfg["camera"]["height"], self.cfg["camera"]["width"]) if render else None
        self.cmd = dict(q={s: np.array(HOME_Q) for s in SIDES}, grip={s: 0.0 for s in SIDES})
        self.f1_gain0 = {s: (m.actuator_gainprm[self.aid[s + "_g"], 0], m.actuator_forcerange[self.aid[s + "_g"]].copy())
                         for s in SIDES}
        self.impulse_until = 0.0
        self.station = {}             # executed station requests, e.g. {'holdersA': 'retracted'}
        self._packed_since = None     # sim time since which the item has rested inside a carton
        self.fault_support_only = True   # F1 hold window: only while the item is above a support (False: failure-case run)
        self.sealed = False
        self.item_gid = m.geom("item_box").id
        self.pad_gids = {s: [m.geom(f"{s}/g_{p}_pad{k}").id for p in ("left", "right") for k in (1, 2)] for s in SIDES}

    # ------------------------------------------------------------------
    def _reset_state(self):
        m, d = self.model, self.data
        for s in SIDES:
            for j, q in zip(ARM_J, HOME_Q):
                d.joint(f"{s}/{j}").qpos = q
            d.ctrl[self.aid[s]] = HOME_Q
            d.ctrl[self.aid[s + "_g"]] = 0
        for c in "AB":
            for sx in (-1, 1):
                d.joint(f"carton{c}_majorj{sx}").qpos = np.deg2rad(self.cfg["cartons"].get("major_open_deg", 86.0))
            for sy in (-1, 1):
                d.joint(f"carton{c}_minorj{sy}").qpos = np.deg2rad(90)
        hy = self.cfg["items"][self.ep["size"]]["half"][1]
        d.joint("ballast_slide").qpos = self.ep["ballast_frac"] * hy
        mujoco.mj_forward(m, d)
        for _ in range(250):          # let everything settle (flaps, item, gravity)
            mujoco.mj_step(m, d)
        d.time = 0.0

    # ------------------------------------------------------------------
    def holding_truth(self):
        """Environment-side: both grippers are pinching the item (pad contact on both AND jaws closed on the item's
        thickness; the closed fingertips of the Step-1 top-press are not a hold). Used only to schedule F1."""
        d = self.data
        if not self._over_support(self.fault_support_only):
            return False
        th = 2 * self.cfg["items"][self.ep["size"]]["half"][2]
        for s in SIDES:
            gap = 2 * (0.0467 - 0.053 * float(d.joint(f"{s}/g_right_driver_joint").qpos[0])) - 0.008
            if not (0.6 * th < gap < 1.25 * th):
                return False
        touched = {s: False for s in SIDES}
        for i in range(d.ncon):
            c = d.contact[i]
            g = (c.geom1, c.geom2)
            if self.item_gid in g:
                other = g[0] if g[1] == self.item_gid else g[1]
                for s in SIDES:
                    if other in self.pad_gids[s]:
                        touched[s] = True
        return touched["left"] and touched["right"]

    def _over_support(self, required=True):
        """Item centre above the table top or inside a carton footprint (a dropped item then lands on a support). While
        it hangs over the lowered conveyor well the hold does not count towards the F1 onset: a drop there is not
        recoverable by this cell (see the failure-case experiment, `fault_support_only=False`)."""
        if not required:
            return True
        d, cfg = self.data, self.cfg
        p = d.body("item").xpos
        if p[0] > cfg["table"]["edge_x"] + 0.02 and p[2] < 0.10:      # low over the table: a drop lands flat on it
            return True
        for c in "AB":
            cp = d.body(f"carton{c}").xpos
            hx, hy, _ = cfg["items"][cfg["cartons"][c]["size"]]["half"]
            if abs(p[0] - cp[0]) < hx + 0.03 and abs(p[1] - cp[1]) < hy + 0.03 and p[2] < cp[2] + 0.30:
                return True
        return False

    def _apply_f1(self, ev):
        m, d = self.model, self.data
        sides = SIDES if self.faults.f1_side == "both" else (self.faults.f1_side,)
        for s in sides:
            a = self.aid[s + "_g"]
            if ev == "start":
                m.actuator_forcerange[a] = [-0.3, 0.3]           # driver current limit collapse
                m.actuator_gainprm[a, 0] = self.f1_gain0[s][0] * 0.05
            elif ev == "end":
                m.actuator_forcerange[a] = self.f1_gain0[s][1]
                m.actuator_gainprm[a, 0] = self.f1_gain0[s][0]
        if ev == "start":
            self.impulse_until = d.time + 0.06

    # ------------------------------------------------------------------
    def step(self, cmd=None, n=10):
        """Apply command, advance n physics steps, return SensorPacket."""
        m, d = self.model, self.data
        if cmd is not None:
            self.cmd = cmd
        for s in SIDES:
            d.ctrl[self.aid[s]] = self.cmd["q"][s]
            d.ctrl[self.aid[s + "_g"]] = self.cmd["grip"][s]
        for req in (self.cmd.get("station") or {}).items():
            self._station(*req)
        for _ in range(n):
            if d.time < self.impulse_until:
                d.xfrc_applied[m.body("item").id] = [0, 0, -25.0, 0, 0, 0]
            else:
                d.xfrc_applied[m.body("item").id] = 0
            mujoco.mj_step(m, d)
        ev = self.faults.f1_update(d.time, n * self.dt, self.holding_truth())
        if ev:
            self._apply_f1(ev)
        self.faults.armed_cam = not self._item_packed()        # camera faults matter while the item is being tracked
        return self.sensors()

    def _item_packed(self):
        """Environment-side: the item has rested inside a carton (below its rim, within its footprint) for 2 s.
        The camera fault model is armed until then (Steps 1-3 of the task)."""
        d, cfg = self.data, self.cfg
        p = d.body("item").xpos
        inside = False
        for c in "AB":
            cc = cfg["cartons"][c]
            cp = d.body(f"carton{c}").xpos
            hx, hy, hz = cfg["items"][cc["size"]]["half"]
            if abs(p[0] - cp[0]) < hx + 0.04 and abs(p[1] - cp[1]) < hy + 0.04 and cp[2] < p[2] < cp[2] + 2 * hz + 0.05:
                inside = True
        if not inside:
            self._packed_since = None
        elif self._packed_since is None:
            self._packed_since = d.time
        return self._packed_since is not None and d.time - self._packed_since > 2.0

    # ------------------------------------------------------------------
    def _station(self, key, value):
        """Pack-station actuators (requested by the cell controller, executed by the environment):
        holders<C>='retracted': the flap holders let go of carton C's majors, which spring back toward vertical on the
        board's memory (a folded major therefore has to be held down until the sealer tapes it);
        gate<C>='down': the pop-up stop gate at the outbound end of carton C's nest drops below the conveyor;
        seal<C>='tape': the case sealer tapes the seam, which only works if the carton is in the sealer lane and
        both majors are closed (otherwise the request is recorded as 'missed')."""
        if self.station.get(key) == value:
            return
        m = self.model
        c = key[-1]
        if key.startswith("holders") and value == "retracted":
            for sx in (-1, 1):
                j = m.joint(f"carton{c}_majorj{sx}")
                m.qpos_spring[j.qposadr[0]] = np.deg2rad(MAJOR_MEMORY_DEG)
                m.jnt_stiffness[j.id] = MAJOR_MEMORY_K
                m.dof_frictionloss[j.dofadr[0]] = MAJOR_CREASE_FRICTION
        elif key.startswith("gate") and value == "down":
            b = m.body(f"gate{c}").mocapid[0]
            self.data.mocap_pos[b, 2] -= self.cfg["cartons"]["nest"]["height"] + 0.01
        elif key.startswith("seal") and value == "tape":
            d = self.data
            y = d.body(f"carton{c}").xpos[1]
            ang = [abs(np.degrees(d.joint(f"carton{c}_majorj{sx}").qpos[0])) for sx in (-1, 1)]
            if abs(abs(y) - self.cfg["conveyor"]["lane_y"]) < 0.05 and max(ang) < 10.0:
                for sx in (-1, 1):                   # tape over the seam: the majors are held shut
                    j = m.joint(f"carton{c}_majorj{sx}")
                    m.qpos_spring[j.qposadr[0]] = 0.0
                    m.jnt_stiffness[j.id] = 20.0
                    m.dof_damping[j.dofadr[0]] = 0.5
                self.sealed = True
            else:
                value = "missed"
                self.faults.log(d.time, "sealer_missed", y=float(y), major_deg=[round(a, 1) for a in ang])
        else:
            raise ValueError(f"unknown station request {key}={value}")
        self.station[key] = value

    # ------------------------------------------------------------------
    def sensors(self):
        d = self.data
        q, dq, g, ft = {}, {}, {}, {}
        for s in SIDES:
            q[s] = np.array([d.joint(f"{s}/{j}").qpos[0] for j in ARM_J])
            dq[s] = np.array([d.joint(f"{s}/{j}").qvel[0] for j in ARM_J])
            g[s] = float(d.joint(f"{s}/g_right_driver_joint").qpos[0])
            ft[s] = np.concatenate([d.sensor(f"{s}/force").data, d.sensor(f"{s}/torque").data]).copy()
        pkt = SensorPacket(d.time, q, dq, g, ft)
        if self.renderer is not None and d.time >= self._next_cam:
            self._next_cam = d.time + 1.0 / self.cam_hz
            fault = self.faults.step_cam(d.time)
            if fault is None or fault[0] != "drop":
                pkt.overhead, pkt.scanner = self._render(fault)
        return pkt

    def _render(self, fault):
        m, d = self.model, self.data
        swapped = None
        if fault and fault[0] == "misread":        # SKU marker is read as the other class
            sku = self.cfg["items"][self.ep["size"]]["sku"]
            other = 41 - sku + 20 if False else (21 if sku == 20 else 20)
            for gn in ("mk_top", "mk_bot"):
                gid = m.geom(gn).id
                if m.geom_matid[gid] == m.material(f"mat_m{sku}").id:
                    swapped = (gid, m.geom_matid[gid])
                    m.geom_matid[gid] = m.material(f"mat_m{other}").id
        out = []
        for cam in ("overhead", "scanner"):
            self.renderer.update_scene(d, camera=cam)
            img = self.renderer.render().copy()
            if fault and fault[0] == "jitter":
                img = apply_jitter(img, fault[1])
            out.append(img)
        if swapped:
            m.geom_matid[swapped[0]] = swapped[1]
        return out

    # ---- checkpointing (used by development scripts) ----
    def get_state(self):
        st = np.zeros(mujoco.mj_stateSize(self.model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(self.model, self.data, st, mujoco.mjtState.mjSTATE_INTEGRATION)
        return dict(state=st, cmd=dict(q={s: v.copy() for s, v in self.cmd["q"].items()}, grip=dict(self.cmd["grip"])))

    def set_state(self, snap):
        mujoco.mj_setState(self.model, self.data, snap["state"], mujoco.mjtState.mjSTATE_INTEGRATION)
        self.cmd = snap["cmd"]
        mujoco.mj_forward(self.model, self.data)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
