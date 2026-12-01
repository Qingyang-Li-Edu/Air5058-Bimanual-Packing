"""World = MuJoCo model + data + the environment-side models: belts, packing-station mechanisms, crease memory of the
carton board, case sealer, faults, and the contact-force monitor used for the item_intact score.

This module owns model/data. perception/, control/, fsm/ only ever see `SensorPacket` and send a command dict
(joint targets, gripper targets and station requests, like the signals a cell controller sends to a PLC).
"""
import copy
from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

from sim.scene_builder import HOME_Q, build, carton_dims, load_cfg, product_rest_z
from sim.uncertainty import FaultModel, apply_fault_image, sample_episode

ARM_J = ["shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint", "wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
SIDES = ("left", "right")
BELT_K = 10.0            # N s/m per contact: viscous regularisation of the belt's Coulomb traction
HOLDER_K, HOLDER_D = 2.0, 0.05      # vacuum-cup flap holder (N m/rad, N m s/rad)
TAPE_K, TAPE_D = 5.0, 0.1           # taped flaps
CREASE_EPS = 0.05                    # rad/s, smoothing of the crease friction sign


@dataclass
class SensorPacket:
    t: float
    q: dict                 # side -> (6,) joint encoders
    dq: dict
    grip: dict              # side -> gripper driver joint angle (0 open .. 0.8 closed)
    ft: dict                # side -> (6,) wrist F/T [Fx Fy Fz Tx Ty Tz] in the sensor frame (tool weight included)
    overhead: object = None   # RGB frame, only when a new frame arrives (camera rate) and is not dropped
    station: dict = None      # PLC status bits the cell reports: infeed stopped, carton at station, sealed ...


class World:
    def __init__(self, cfg=None, seed=0, f1=True, f2=True, episode=None, cam_hz=10.0, render=True):
        self.cfg = cfg = cfg or load_cfg()
        self.rng = np.random.default_rng(seed)
        self.ep = ep = episode or sample_episode(cfg, self.rng)
        self.kind = ep["kind"]
        pos = [*ep["spawn"], product_rest_z(cfg, self.kind)]
        self.model = m = build(cfg, product=dict(kind=self.kind, pos=pos, yaw_deg=ep["yaw_deg"], mass=ep["mass"],
                                                 com=ep["com"])).compile()
        self.data = mujoco.MjData(m)
        self.dt = m.opt.timestep
        fc = cfg["faults"]
        self.faults = FaultModel(np.random.default_rng(seed + 1000), f1, f2, fc["f1"], fc["f2"])
        self.aid = {}
        for s in SIDES:
            self.aid[s] = [m.actuator(f"{s}/{j[:-6]}").id for j in ARM_J]
            self.aid[s + "_g"] = m.actuator(f"{s}/g_fingers_actuator").id
        self.forearm_bid = {s: m.body(f"{s}/forearm_link").id for s in SIDES}
        self.item_bid = m.body("item").id
        self.item_gids = {g for g in range(m.ngeom) if m.geom_bodyid[g] == self.item_bid}
        self.pad_gids = {s: {m.geom(f"{s}/g_{p}_pad{k}").id for p in ("left", "right") for k in (1, 2)} for s in SIDES}
        self.pad_side = {g: (s, "L" if "g_left" in m.geom(g).name else "R") for s in SIDES for g in self.pad_gids[s]}
        self.belt_gid = {nm: m.geom(f"belt_{nm}").id for nm in ("infeed", "feed", "nest", "out")}
        self.flaps = {}                 # joint name -> dict(dof, qadr, rest, rest_after, kind, carton)
        cr = cfg["cartons"]["crease"]
        for c in "AB":
            for nm, rest_after in ep["crease_rest_deg"].items():
                if nm.startswith(f"carton{c}_"):
                    j = m.joint(nm)
                    self.flaps[nm] = dict(dof=j.dofadr[0], qadr=j.qposadr[0], carton=c, major="major" in nm,
                                          rest=np.radians(cr["rest0_deg"]), rest_after=np.radians(rest_after))
        n_win = max(1, int(round(cfg["crack"]["window"] / self.dt)))
        self._fwin = deque(maxlen=n_win)
        self.item_force = 0.0           # smoothed contact force on the item, max over the last control tick
        self.item_force_peak = 0.0
        self.item_force_peak_t = None
        self._tick_force = 0.0
        # cell state (PLC)
        self.belts = {"infeed": True, "feed": False, "nest": False, "out": True}
        self.active = None              # carton on the line
        self.carton_state = None        # None | feeding | pre | advancing | station
        self.holders = False
        self.gate_up = True
        self.taped = False
        self.sealer_done = False
        self.station = {}
        self._reset_state()
        self.cam_hz = cam_hz
        self._next_cam = 0.0
        C = cfg["camera"]
        self.renderer = mujoco.Renderer(m, C["height"], C["width"]) if render else None
        self.cmd = dict(q={s: np.array(HOME_Q) for s in SIDES}, grip={s: 0.0 for s in SIDES})

    # ------------------------------------------------------------------ reset
    def _reset_state(self):
        m, d = self.model, self.data
        for s in SIDES:
            for j, q in zip(ARM_J, HOME_Q):
                d.joint(f"{s}/{j}").qpos = q
            d.ctrl[self.aid[s]] = HOME_Q
            d.ctrl[self.aid[s + "_g"]] = 0
        for f in self.flaps.values():
            d.qpos[f["qadr"]] = f["rest"]
        mujoco.mj_forward(m, d)
        for _ in range(250):            # settle (flaps, cushions, item on the running belt)
            self._substep()
        d.time = 0.0

    # ------------------------------------------------------------------ environment forces
    def _substep(self):
        m, d = self.model, self.data
        d.qfrc_applied[:] = 0
        d.xfrc_applied[:] = 0
        f1 = self.faults.f1_wrench()
        if f1 is not None:               # F1: the operator's hand/crate on the forearm link
            d.xfrc_applied[self.forearm_bid[self.faults.f1_side], :3] = f1
        self._crease_torques()
        self._belt_traction()
        mujoco.mj_step(m, d)
        self._monitor_item_force()

    def _crease_torques(self):
        """Crease memory of the board: a flap is pulled toward its rest angle (90 deg: coplanar with its wall) with
        crease friction. Folding a flap below yield_deg yields the crease and its rest angle drops for good to the
        flap's rest_after (25-35 deg majors, 15-20 deg minors), so a folded flap springs back part way. Holders hold
        the flaps of the carton on the line open; taping holds the majors shut."""
        d, cr = self.data, self.cfg["cartons"]["crease"]
        hold = {True: np.radians(self.cfg["cartons"]["holder_deg"]), False: np.radians(self.cfg["cartons"]["minor_holder_deg"])}
        for f in self.flaps.values():
            th, om = d.qpos[f["qadr"]], d.qvel[f["dof"]]
            if th < np.radians(cr["yield_deg"]) and f["rest"] > f["rest_after"]:
                f["rest"] = f["rest_after"]
            if f["major"] and f["carton"] == self.active and self.taped:
                tau = -TAPE_K * th - TAPE_D * om
            elif f["carton"] == self.active and self.holders:
                tau = -HOLDER_K * (th - hold[f["major"]]) - HOLDER_D * om
            else:
                tau = -cr["k"] * (th - f["rest"]) - cr["friction"] * np.tanh(om / CREASE_EPS)
            d.qfrc_applied[f["dof"]] += tau

    def _belt_velocity(self, name):
        if not self.belts[name]:
            return np.zeros(3)
        if name == "infeed":
            return np.array([-self.cfg["infeed"]["speed"], 0.0, 0.0])
        return np.array([0.0, self.cfg["line"]["speed"], 0.0])

    def _belt_traction(self):
        """Belt surfaces have frictionless contacts; the belt's traction is applied here per contact point as
        Coulomb friction relative to the moving belt, F = -clip(k * v_slip, mu N). A stopped belt brakes like a
        static surface, a running one carries the load, and the traction grows with the normal load (a hand pressing a
        carton down makes it grip the rollers harder)."""
        m, d = self.model, self.data
        gid2belt = {g: nm for nm, g in self.belt_gid.items()}
        f6, vel = np.zeros(6), np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            belt = gid2belt.get(c.geom1) or gid2belt.get(c.geom2)
            if belt is None:
                continue
            other = c.geom2 if c.geom1 == self.belt_gid[belt] else c.geom1
            b = m.geom_bodyid[other]
            if b == 0:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            N = f6[0]
            if N <= 0:
                continue
            mujoco.mj_objectVelocity(m, d, mujoco.mjtObj.mjOBJ_BODY, b, vel, 0)
            vp = vel[3:] + np.cross(vel[:3], c.pos - d.xpos[b])
            n = c.frame[:3]
            slip = vp - self._belt_velocity(belt)
            slip -= n * (slip @ n)
            F = -BELT_K * slip
            mu = self.cfg["infeed"]["mu"] if belt == "infeed" else self.cfg["line"]["mu"]
            fmax = mu * N
            nf = np.linalg.norm(F)
            if nf > fmax:
                F *= fmax / nf
            mujoco.mj_applyFT(m, d, F, np.zeros(3), c.pos, b, d.qfrc_applied)

    def _monitor_item_force(self):
        """Total normal force on the item from everything except the silicone finger pads (their squeeze is bounded by
        the gripper force limit), smoothed over crack.window. Used only for scoring (item_intact)."""
        m, d = self.model, self.data
        f6, tot = np.zeros(6), 0.0
        pads = self.pad_side
        for i in range(d.ncon):
            c = d.contact[i]
            if c.geom1 in self.item_gids:
                other = c.geom2
            elif c.geom2 in self.item_gids:
                other = c.geom1
            else:
                continue
            if other in pads:
                continue
            mujoco.mj_contactForce(m, d, i, f6)
            tot += max(f6[0], 0.0)
        self._fwin.append(tot)
        f = sum(self._fwin) / len(self._fwin)
        self._tick_force = max(self._tick_force, f)
        if f > self.item_force_peak:
            self.item_force_peak, self.item_force_peak_t = f, d.time

    # ------------------------------------------------------------------ cell logic (PLC)
    def _item_lead_x(self):
        d, it = self.data, self.cfg["items"][self.kind]
        p, R = d.xpos[self.item_bid], d.xmat[self.item_bid].reshape(3, 3)
        if self.kind == "VASE":
            return p[0] - it["belly_r"]
        hx, hy, _ = np.asarray(it["size"]) / 2
        return p[0] - abs(R[0, 0]) * hx - abs(R[0, 1]) * hy

    def _carton_free(self, c):
        return self.model.joint(self.model.body(f"carton{c}").jntadr[0])

    def _place_carton(self, c, x, y):
        d = self.data
        j = self._carton_free(c)
        d.qpos[j.qposadr[0]:j.qposadr[0] + 7] = [x, y, self.cfg["line"]["z"], 1, 0, 0, 0]
        d.qvel[j.dofadr[0]:j.dofadr[0] + 6] = 0
        for f in self.flaps.values():
            if f["carton"] == c:
                d.qpos[f["qadr"]] = f["rest"]
                d.qvel[f["dof"]] = 0
        mujoco.mj_forward(self.model, d)

    def _set_station_geometry(self, c):
        """Width-adjust the side guides and place the pre-station stop and the station gate for carton type c."""
        d, L = self.data, self.cfg["line"]
        G, dim = L["guide"], carton_dims(self.cfg, c)
        for sx in (-1, 1):
            b = self.model.body(f"guide{sx}").mocapid[0]
            d.mocap_pos[b, 0] = L["x"] + sx * (dim["ix"] / 2 + dim["t"] + G["gap"] + G["t"] / 2)
        for nm, y in (("gate", L["nest_y"]), ("pre_gate", L["pre_y"])):
            b = self.model.body(nm).mocapid[0]
            d.mocap_pos[b, 1] = y + dim["iy"] / 2 + dim["t"] + G["gap"] + G["t"] / 2
            d.mocap_pos[b, 2] = L["z"] + G["height"] / 2

    def _lower(self, name):
        L = self.cfg["line"]
        self.data.mocap_pos[self.model.body(name).mocapid[0], 2] = L["z"] - L["guide"]["height"]

    def _station(self, key, value):
        """Station requests from the cell controller: feed_carton=A|B (erector puts the carton on the line, it runs to
        the pre-station stop), carton_advance=go (pre-station stop lowers, the carton runs to the station gate),
        holders=retracted, gate=down, nest_roller=on|off. Everything else (infeed photo-eye stop, carton arrival,
        holders on delivery, outbound rollers, sealer) runs on its own."""
        if self.station.get(key) == value:
            return
        d, L = self.data, self.cfg["line"]
        if key == "feed_carton":
            if self.active is not None:
                raise ValueError("a carton is already on the line")
            self.active = value
            self._set_station_geometry(value)
            self._place_carton(value, L["x"], L["feed_y"])
            self.belts["feed"] = True
            self.holders = True
            self.carton_state = "feeding"
        elif key == "carton_advance":
            if self.carton_state != "pre":
                raise ValueError(f"no carton waiting at the pre-station (state {self.carton_state})")
            self._lower("pre_gate")
            self.belts["feed"] = self.belts["nest"] = True
            self.carton_state = "advancing"
        elif key == "holders" and value == "retracted":
            self.holders = False
        elif key == "gate" and value == "down":
            self._lower("gate")
            self.gate_up = False
        elif key == "nest_roller":
            self.belts["nest"] = value == "on"
        else:
            raise ValueError(f"unknown station request {key}={value}")
        self.station[key] = value
        self.faults.log(d.time, f"station_{key}", value=value)

    def _cell_logic(self):
        d, L = self.data, self.cfg["line"]
        if self.belts["infeed"] and self._item_lead_x() <= self.cfg["infeed"]["eye_x"]:
            self.belts["infeed"] = False
            self.faults.log(d.time, "infeed_stopped")
        if self.active is None:
            return
        c = self.active
        y = d.body(f"carton{c}").xpos[1]
        dim = carton_dims(self.cfg, c)
        front = y + dim["iy"] / 2 + dim["t"]
        stop = {"feeding": ("pre_gate", "carton_at_prestation", "pre"),
                "advancing": ("gate", "carton_at_station", "station")}.get(self.carton_state)
        if stop:
            face = d.mocap_pos[self.model.body(stop[0]).mocapid[0], 1] - L["guide"]["t"] / 2
            if front >= face - 0.003:
                self.belts["feed"] = self.belts["nest"] = False
                self.carton_state = stop[2]
                self.faults.log(d.time, stop[1], carton=c)
        if not self.sealer_done and y >= L["sealer_y"]:
            self.sealer_done = True
            ang = {nm: np.degrees(d.qpos[f["qadr"]]) for nm, f in self.flaps.items() if f["carton"] == c}
            if max(ang.values()) < 10.0:
                self.taped = True
                self.faults.log(d.time, "sealed", carton=c)
            else:
                self.faults.log(d.time, "sealer_missed", carton=c, flaps_deg={k: round(v, 1) for k, v in ang.items()})

    def status(self):
        """PLC status the cell reports to the controller (no object poses)."""
        front = None
        if self.active:
            dim = carton_dims(self.cfg, self.active)
            front = self.data.body(f"carton{self.active}").xpos[1] + dim["iy"] / 2 + dim["t"]
        line = self.cfg["line"]
        return dict(front_under_rails=front is not None and front >= line["rail_y"][0] + line["rail_handoff_depth"],
                    carton_at_exit=front is not None and front >= line["exit_y"],
                    infeed_stopped=not self.belts["infeed"], carton=self.active,
                    carton_at_prestation=self.carton_state == "pre", carton_at_station=self.carton_state == "station",
                    holders=self.holders, gate_up=self.gate_up, sealed=self.taped)

    # ------------------------------------------------------------------ faults
    def pad_forces(self):
        """Environment truth (calibration only): normal force of each gripper's pads on the item, {side: N}."""
        m, d = self.model, self.data
        out, f6 = {s: 0.0 for s in SIDES}, np.zeros(6)
        for i in range(d.ncon):
            c = d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.item_gids and b in self.pad_side:
                    mujoco.mj_contactForce(m, d, i, f6)
                    out[self.pad_side[b][0]] += max(f6[0], 0.0)
        return out

    def pinching(self):
        """Environment truth: grippers whose two finger pads both touch the item."""
        d = self.data
        touch = {s: set() for s in SIDES}
        for i in range(d.ncon):
            c = d.contact[i]
            for a, b in ((c.geom1, c.geom2), (c.geom2, c.geom1)):
                if a in self.item_gids and b in self.pad_side:
                    s, finger = self.pad_side[b]
                    touch[s].add(finger)
        return [s for s in SIDES if len(touch[s]) == 2]

    def _item_in_carton(self):
        if self.active is None:
            return False
        d, dim = self.data, carton_dims(self.cfg, self.active)
        p, cp = d.xpos[self.item_bid], d.body(f"carton{self.active}").xpos
        return abs(p[0] - cp[0]) < dim["ix"] / 2 and abs(p[1] - cp[1]) < dim["iy"] / 2 and p[2] < cp[2] + dim["ztop"]

    # ------------------------------------------------------------------ step
    def step(self, cmd=None, n=10):
        """Apply a command, advance n physics steps, return a SensorPacket."""
        d = self.data
        if cmd is not None:
            self.cmd = cmd
        for s in SIDES:
            d.ctrl[self.aid[s]] = self.cmd["q"][s]
            d.ctrl[self.aid[s + "_g"]] = self.cmd["grip"][s]
            f = (self.cmd.get("grip_force") or {}).get(s)
            if f is not None:                # driver current limit of the gripper (tendon force range)
                self.model.actuator_forcerange[self.aid[s + "_g"]] = [-f, f]
        for req in (self.cmd.get("station") or {}).items():
            self._station(*req)
        self._tick_force = 0.0
        for _ in range(n):
            self._substep()
        self.item_force = self._tick_force
        self._cell_logic()
        self.faults.f1_update(d.time, n * self.dt, self.pinching())
        self.faults.armed_cam = not self._item_in_carton()
        return self.sensors()

    def sensors(self):
        d = self.data
        q, dq, g, ft = {}, {}, {}, {}
        for s in SIDES:
            q[s] = np.array([d.joint(f"{s}/{j}").qpos[0] for j in ARM_J])
            dq[s] = np.array([d.joint(f"{s}/{j}").qvel[0] for j in ARM_J])
            g[s] = float(d.joint(f"{s}/g_right_driver_joint").qpos[0])
            ft[s] = np.concatenate([d.sensor(f"{s}/force").data, d.sensor(f"{s}/torque").data]).copy()
        pkt = SensorPacket(d.time, q, dq, g, ft, station=self.status())
        C = self.cfg["camera"]
        if self.renderer is not None and d.time >= self._next_cam:
            self._next_cam = d.time + 1.0 / self.cam_hz
            fault = self.faults.step_cam(d.time, C["height"] * C["width"])
            if fault is None or fault[0] != "drop":
                self.renderer.update_scene(d, camera="overhead")
                img = self.renderer.render().copy()
                pkt.overhead = apply_fault_image(img, *fault) if fault else img
        return pkt

    def commissioning_frame(self):
        """Overhead image of the empty cell (item lifted out of view), as taken when the cell is commissioned."""
        j = self.model.joint("item_free")
        a = j.qposadr[0]
        saved = self.data.qpos[a:a + 3].copy()
        self.data.qpos[a:a + 3] = [5.0, 5.0, 5.0]
        mujoco.mj_forward(self.model, self.data)
        self.renderer.update_scene(self.data, camera="overhead")
        img = self.renderer.render().copy()
        self.data.qpos[a:a + 3] = saved
        mujoco.mj_forward(self.model, self.data)
        return img

    # ---- checkpointing (development scripts): MuJoCo state plus the environment's own state ----
    _PY_STATE = ("belts", "active", "carton_state", "holders", "gate_up", "taped", "sealer_done", "station", "flaps",
                 "faults", "item_force", "item_force_peak", "item_force_peak_t", "_fwin", "_next_cam", "_tick_force")

    def get_state(self):
        st = np.zeros(mujoco.mj_stateSize(self.model, mujoco.mjtState.mjSTATE_INTEGRATION))
        mujoco.mj_getState(self.model, self.data, st, mujoco.mjtState.mjSTATE_INTEGRATION)
        return dict(state=st, cmd=copy.deepcopy(self.cmd), py=copy.deepcopy({k: getattr(self, k) for k in self._PY_STATE}),
                    forcerange=self.model.actuator_forcerange.copy(), rng=copy.deepcopy(self.rng))

    def set_state(self, snap):
        mujoco.mj_setState(self.model, self.data, snap["state"], mujoco.mjtState.mjSTATE_INTEGRATION)
        self.cmd = copy.deepcopy(snap["cmd"])
        for k, v in copy.deepcopy(snap["py"]).items():
            setattr(self, k, v)
        self.model.actuator_forcerange[:] = snap["forcerange"]
        mujoco.mj_forward(self.model, self.data)

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
