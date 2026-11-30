"""Item estimator: ArUco pose + constant-velocity Kalman filter (Mahalanobis gating), footprint size from
the overhead image, K-frame majority vote on the SKU id. Uses only SensorPacket + the robot's own FK."""
from collections import deque
from types import SimpleNamespace

import cv2
import numpy as np

from perception import aruco_pose as ap
from perception.camera import overhead_cam, scanner_cam

FIDUCIAL = 1
SKU_TO_SIZE = {20: "S", 21: "M"}


def wrap(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


# Calibrated offset of the carton x estimate (m): over 6 ground-truth comparisons (2 cartons x 3 worlds, arms parked,
# open flaps) the outline-based x was low by 1.5-6.5 mm (mean 4 mm): hull edge half-pixels (~2.2 mm/px at the carton
# height) and the flap tip's thickness. The seam of a closed carton is only pressed reliably to about +-8 mm.
CARTON_X_BIAS = 0.004

REGAIN_N = 4          # consecutive mutually consistent rejected measurements that restart the track
REGAIN_WINDOW_S = 1.5
REGAIN_SPREAD = 0.012  # m, max spread of those measurements

class ItemEstimator:
    def __init__(self, cfg, use_filter=True, use_gate=True, use_vote=True, k_vote=5):
        self.cfg = cfg
        self.cam_o, self.cam_s = overhead_cam(cfg), scanner_cam(cfg)
        self.use_filter, self.use_gate, self.use_vote = use_filter, use_gate, use_vote
        self.sizes = {k: np.array(v["half"]) for k, v in cfg["items"].items()}
        self.item = SimpleNamespace(pos=np.array([0.45, 0.0, 0.03]), yaw=0.0, half=self.sizes["M"], size=None, R=np.eye(3))
        # Kalman state [x, y, yaw, vx, vy, wz]
        self.x = np.zeros(6); self.P = np.diag([1, 1, 1, 0.1, 0.1, 0.1]) * 1.0
        self.initialised = False
        self._gated = []
        self.t_last = None
        self.R_meas = np.diag([0.004**2, 0.004**2, np.radians(1.5)**2])
        self.gate = 11.3                     # chi2(3 dof, 99%)
        self.votes = deque(maxlen=k_vote)    # SKU ids read in the last K frames
        self.sku = None
        self.size_foot = None
        self.rejected = 0
        self.frames_seen = 0
        self.last_meas_t = -1.0
        self.attached = False
        self._attach = None
        self.mismatch = False
        self.new_overhead = False
        self.stats = dict(gated=0, accepted=0)
        self.carton_obs = {"A": deque(maxlen=7), "B": deque(maxlen=7)}
        self.watch_cartons = True
        self.carton_gate = 0.04

    # ------------------------------------------------------------------ main update
    def update(self, pkt, ac):
        t = pkt.t
        dt = 0.0 if self.t_last is None else t - self.t_last
        self.t_last = t
        self.new_overhead = pkt.overhead is not None
        if self.attached:
            self._update_attached(ac)
            if pkt.scanner is not None:
                self._read_scanner(pkt.scanner)
            return
        if self.initialised and dt > 0:
            self._predict(dt)
        if pkt.overhead is not None:
            self._overhead(pkt.overhead, t)
            if self.watch_cartons:
                self._observe_cartons(pkt.overhead)
        if pkt.scanner is not None:
            self._read_scanner(pkt.scanner)
        self._publish()

    # ------------------------------------------------------------------ filter
    def _predict(self, dt):
        F = np.eye(6); F[0, 3] = F[1, 4] = F[2, 5] = dt
        Q = np.diag([1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4]) * max(dt, 1e-3) * 10
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q
        if not self.use_filter:
            self.x[3:] = 0

    def _overhead(self, img, t):
        dets = ap.detect(img)
        self.frames_seen += 1
        meas = None
        for mid in (FIDUCIAL, 20, 21):
            if mid in dets:
                pose = ap.marker_pose(dets[mid], self.cam_o)
                if pose is not None:
                    R, tt = pose
                    yaw = np.arctan2(R[1, 0], R[0, 0])
                    meas = np.array([tt[0], tt[1], yaw])
                    if not np.all(np.isfinite(meas)):       # degenerate pose solve (marker half hidden): a NaN would pass
                        self.stats["nonfinite"] = self.stats.get("nonfinite", 0) + 1   # the gate (NaN > g is False)
                        meas = None
                        continue
                    if mid in SKU_TO_SIZE:
                        self.votes.append(mid)
                    break
        if self.size_foot is None or (not self.attached and meas is not None and self.frames_seen < 3):
            self._footprint(img)
        if meas is None:
            return
        if not self.initialised or not self.use_filter:
            if not self.initialised or not self.use_filter:
                self.x[:3] = meas
                self.x[3:] = 0
                self.P = np.diag([0.005**2, 0.005**2, 0.03**2, 0.05, 0.05, 0.05])
                self.initialised = True
                self.last_meas_t = t
                self.stats["accepted"] += 1
                return
        H = np.zeros((3, 6)); H[0, 0] = H[1, 1] = H[2, 2] = 1
        y = meas - self.x[:3]
        y[2] = wrap(y[2])
        S = H @ self.P @ H.T + self.R_meas
        d2 = float(y @ np.linalg.solve(S, y))
        if self.use_gate and d2 > self.gate:
            self.stats["gated"] += 1
            self._regain(t, meas)
            return
        self._gated.clear()
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P
        self.stats["accepted"] += 1
        self.last_meas_t = t

    def nudge(self, dx, dy):
        """Control input of the process model: the item is being dragged by the fingers, so it moves with them. Used by
        the slide skill between camera frames and while the marker is hidden; measurements correct any slip."""
        if self.initialised and not self.attached:
            self.x[0] += dx
            self.x[1] += dy

    def _regain(self, t, meas):
        """Gate lock-out recovery. A run of rejected measurements that agree with each other means the filter, not the
        camera, is wrong (it coasted away from an item that stopped): restart the track from them. Isolated bad frames
        (jitter, misread) disagree with each other and stay rejected."""
        self._gated.append((t, meas.copy()))
        self._gated = [g for g in self._gated if t - g[0] < REGAIN_WINDOW_S][-REGAIN_N:]
        if len(self._gated) < REGAIN_N:
            return False
        arr = np.array([g[1] for g in self._gated])
        if np.ptp(arr[:, :2], axis=0).max() > REGAIN_SPREAD or np.ptp(np.unwrap(arr[:, 2])) > np.radians(6.0):
            return False
        self.x[:3] = arr.mean(axis=0)
        self.x[3:] = 0
        self.P = np.diag([0.005**2, 0.005**2, 0.03**2, 0.05, 0.05, 0.05])
        self.last_meas_t = t
        self._gated = []
        self.stats["regained"] = self.stats.get("regained", 0) + 1
        return True

    def _footprint(self, img):
        """Item outline from the overhead image (cardboard-colour blob on the table) -> size class."""
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, (8, 70, 60), (24, 200, 255))
        # ROI: table region on the infeed side (cartons sit in the well, off the table)
        ex = self.cfg["table"]["edge_x"]
        pts = self.cam_o.project(np.array([[ex + 0.02, -0.35, 0.05], [ex + 0.40, 0.35, 0.05]]))
        x0, y0 = np.floor(np.minimum(pts[0], pts[1])).astype(int)
        x1, y1 = np.ceil(np.maximum(pts[0], pts[1])).astype(int)
        roi = np.zeros_like(mask); roi[max(y0, 0):y1, max(x0, 0):x1] = 255
        mask = cv2.bitwise_and(mask, roi)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return
        c = max(cnts, key=cv2.contourArea)
        if cv2.contourArea(c) < 2000:
            return
        hull_px = cv2.contourArea(cv2.convexHull(c))
        depth = self.cam_o.t_wc[2] - 0.06
        area_m2 = hull_px * (depth / self.cam_o.K[0, 0]) ** 2
        areas = {k: 4 * h[0] * h[1] for k, h in self.sizes.items()}
        self.size_foot = min(areas, key=lambda k: abs(areas[k] - area_m2))
        self.foot_area = area_m2

    # ------------------------------------------------------------------ SKU from the scanner
    def _read_scanner(self, img):
        dets = ap.detect(img)
        for mid in (20, 21):
            if mid in dets:
                self.votes.append(mid)

    def sku_decision(self):
        """Returns (sku_id or None, resolved). Resolved = majority of recent reads AND consistent with footprint."""
        if not self.votes:
            return None, False
        if self.use_vote:
            vals, counts = np.unique(list(self.votes), return_counts=True)
            sku = int(vals[np.argmax(counts)])
            ok = counts.max() >= 3
        else:
            sku, ok = self.votes[-1], True            # ablation: trust the most recent single frame
        consistent = (self.size_foot is None) or (SKU_TO_SIZE[sku] == self.size_foot)
        self.mismatch = ok and not consistent
        return sku, bool(ok and consistent)

    def clear_votes(self):
        self.votes.clear()

    # ------------------------------------------------------------------ attached (held) mode
    def attach(self, ac):
        """Item is held: pose follows the grippers (kinematics), markers are occluded by the fingers."""
        T = {s: ac.tcp(s) for s in ("left", "right")}
        mid = 0.5 * (T["left"].translation() + T["right"].translation())
        # store item centre relative to the mean TCP, in the mean gripper frame
        Rm = T["left"].rotation().as_matrix()
        self._attach = dict(R0=Rm, off=Rm.T @ (self.item.pos - mid), yaw_off=self.item.yaw)
        self.attached = True

    def hold_length(self):
        """Pinch point (mean TCP) -> far (bottom) edge of the held item, from the attach offset; None if not held."""
        if not self.attached:
            return None
        return float(self.item.half[0] + np.linalg.norm(self._attach["off"]))

    def reset_item(self, keep_size=True):
        """Forget the item track (after the item was dropped): re-acquire the pose from the next frames. The size class
        belongs to the same physical item, so it is kept (a dropped item may lie tilted and look smaller from above)."""
        self.attached = False
        self.initialised = False
        self._gated = []
        if not keep_size or self.size_foot is None:
            self.size_foot = None
            self.frames_seen = 0
        else:
            self.frames_seen = 3         # no footprint re-estimate from the first frames
        self.votes.clear()
        self.last_meas_t = -1.0

    def item_in_well(self, img):
        """Cardboard-coloured blob between the two cartons on the lowered conveyor (a dropped item lying there). The
        region excludes the cartons' own walls and flaps (|y| < 8.5 cm, below the table edge)."""
        z = self.cfg["conveyor"]["z"] + 0.03
        pts = self.cam_o.project(np.array([[0.03, -0.085, z], [0.27, 0.085, z]]))
        x0, y0 = np.floor(np.minimum(pts[0], pts[1])).astype(int)
        x1, y1 = np.ceil(np.maximum(pts[0], pts[1])).astype(int)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, (5, 95, 30), (20, 230, 255))
        roi = mask[max(y0, 0):y1, max(x0, 0):x1]
        return bool(roi.size and (roi > 0).sum() > 500)

    def detach(self):
        self.attached = False
        self.initialised = False        # re-acquire from vision

    def _update_attached(self, ac):
        T = {s: ac.tcp(s) for s in ("left", "right")}
        mid = 0.5 * (T["left"].translation() + T["right"].translation())
        Rm = T["left"].rotation().as_matrix()
        self.item.pos = mid + Rm @ self._attach["off"]
        self.item.R = Rm @ self._attach["R0"].T

    def _publish(self):
        self.item.pos = np.array([self.x[0], self.x[1], self.sizes[self.size_foot or "M"][2]])
        self.item.yaw = float(self.x[2])
        if self.size_foot:
            self.item.half = self.sizes[self.size_foot]
            self.item.size = self.size_foot

    # ------------------------------------------------------------------ void-fill pad (colour blob)
    def detect_pad(self, img, side):
        """Green blob near the dispenser on `side` (+1 left / -1 right) -> (x, y, yaw) in the world, or None."""
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, (45, 120, 40), (85, 255, 255))
        px, py = self.cfg["pad_dispenser"]
        uv = self.cam_o.project(np.array([[px - 0.12, side * py - 0.12, 0.03], [px + 0.12, side * py + 0.12, 0.03]]))
        x0, y0 = np.floor(np.minimum(uv[0], uv[1])).astype(int); x1, y1 = np.ceil(np.maximum(uv[0], uv[1])).astype(int)
        roi = np.zeros_like(mask); roi[max(y0, 0):y1, max(x0, 0):x1] = 255
        mask = cv2.bitwise_and(mask, roi)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts or max(cv2.contourArea(c) for c in cnts) < 300:
            return None
        c = max(cnts, key=cv2.contourArea)
        (u, v), (w_, h_), ang = cv2.minAreaRect(c)
        # back-project the centroid onto the pad top plane z=0.03
        d = np.array([(u - self.cam_o.K[0, 2]) / self.cam_o.K[0, 0], (v - self.cam_o.K[1, 2]) / self.cam_o.K[1, 1], 1.0])
        ray = self.cam_o.R_wc @ d
        t = (0.03 - self.cam_o.t_wc[2]) / ray[2]
        pw = self.cam_o.t_wc + t * ray
        # long axis of the rect -> yaw (pad is 0.12 x 0.07: long side along x when yaw = 0)
        long_ang = ang if w_ >= h_ else ang + 90.0
        yaw = np.radians(((-long_ang + 90) % 180) - 90)      # image y is down -> world yaw sign flip
        return np.array([pw[0], pw[1], yaw])

    def detect_carton(self, img, name):
        """Carton footprint from the overhead image (cardboard-colour hull in the carton ROI) -> (x, y, yaw)."""
        cc = self.cfg["cartons"][name]
        ix = 2 * self.sizes[cc["size"]][0] + self.cfg["cartons"]["clearance"]
        iy = 2 * self.sizes[cc["size"]][1] + self.cfg["cartons"]["clearance"]
        hz_ = self.sizes[cc["size"]][2]
        rim = self.cfg["conveyor"]["z"] + cc.get("riser", 0.0) + 0.006 + 2 * hz_ + 0.042
        a_maj = np.deg2rad(min(self.cfg["cartons"].get("major_open_deg", 86.0), 126.0))
        z_maj = rim + ix / 2 * np.sin(a_maj)        # x-extent of the outline: open major tips
        z_min = rim + 0.10                          # y-extent: visible top of the minor flaps (as originally calibrated)
        zr = z_min
        cx, cy = cc["center"]
        uv = self.cam_o.project(np.array([[cx - ix / 2 - 0.08, cy - iy / 2 - 0.08, zr], [cx + ix / 2 + 0.08, cy + iy / 2 + 0.08, zr]]))
        x0, y0 = np.floor(np.minimum(uv[0], uv[1])).astype(int); x1, y1 = np.ceil(np.maximum(uv[0], uv[1])).astype(int)
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, (5, 95, 30), (20, 230, 255))
        roi = np.zeros_like(mask); roi[max(y0, 0):y1, max(x0, 0):x1] = 255
        mask = cv2.bitwise_and(mask, roi)
        # the creases between the carton body and its open flaps are thin dark lines that can split the flap from
        # the body: close them so the outline is one blob
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not cnts:
            return None
        c = cv2.convexHull(max(cnts, key=cv2.contourArea))   # largest cardboard blob = the carton (ignore the item on the infeed)
        (u, v), (w_, h_), ang = cv2.minAreaRect(c)
        d = np.array([(u - self.cam_o.K[0, 2]) / self.cam_o.K[0, 0], (v - self.cam_o.K[1, 2]) / self.cam_o.K[1, 1], 1.0])
        ray = self.cam_o.R_wc @ d
        py_ = self.cam_o.t_wc + ((z_min - self.cam_o.t_wc[2]) / ray[2]) * ray
        # x: the far major's tip tucks under the table edge (occluded), so use the visible robot-side tip + geometry
        hp = c.reshape(-1, 2).astype(float)
        rays = (self.cam_o.R_wc @ np.stack([(hp[:, 0] - self.cam_o.K[0, 2]) / self.cam_o.K[0, 0],
                                             (hp[:, 1] - self.cam_o.K[1, 2]) / self.cam_o.K[1, 1], np.ones(len(hp))])).T
        s_ = (z_maj - self.cam_o.t_wc[2]) / rays[:, 2]
        xs = self.cam_o.t_wc[0] + s_ * rays[:, 0]
        ys = self.cam_o.t_wc[1] + s_ * rays[:, 1]
        # only the central band of the outline: there the near edge is the major's tip. The ends belong to the minor
        # flaps, which lean outward by up to 36 deg after loading and sit at other heights than the plane used here.
        band = np.abs(ys - py_[1]) < 0.35 * iy
        x_near_tip = float(np.min(xs[band])) if band.any() else float(np.min(xs))
        pw = np.array([x_near_tip + ix / 2 + 0.004 + ix / 2 * max(0.0, -np.cos(a_maj)) + CARTON_X_BIAS, py_[1]])
        # orientation of the long (y) axis of the carton: normalise the rect angle to [-45, 45] about the y axis
        a_ = ang if w_ <= h_ else ang - 90.0
        yaw = np.radians(((a_ + 45) % 90) - 45)
        return np.array([pw[0], pw[1], -yaw])

    def _observe_cartons(self, img):
        for nm in ("A", "B"):
            r = self.detect_carton(img, nm)
            nom = np.array(self.cfg["cartons"][nm]["center"])
            if r is not None and np.linalg.norm(r[:2] - nom) < self.carton_gate:   # reject occluded / spurious hulls
                self.carton_obs[nm].append(r)

    def reobserve_cartons(self, gate=0.20):
        """Forget old carton observations and collect fresh ones (call with the arms out of the camera view)."""
        for q in self.carton_obs.values():
            q.clear()
        self.carton_gate = gate
        self.watch_cartons = True

    def carton_pose(self, name):
        """Median of recent carton detections (x, y, yaw); falls back to the nominal layout if none yet."""
        obs = self.carton_obs[name]
        if len(obs) >= 3:
            return np.median(np.array(obs), axis=0)
        return np.array([*self.cfg["cartons"][name]["center"], 0.0])

    def item_flat_in_carton(self, img, name):
        """Vision check: an item marker (id 1/20/21) is visible from above inside the carton and faces up.
        (A standing/leaning item shows its markers sideways, so they are not seen or have a tilted normal.)"""
        dets = ap.detect(img)
        c = self.carton_pose(name)
        cc = self.cfg["cartons"][name]
        hx, hy, _ = self.sizes[cc["size"]]
        cl = self.cfg["cartons"]["clearance"]
        for mid in (FIDUCIAL, 20, 21):
            if mid in dets:
                pose = ap.marker_pose(dets[mid], self.cam_o)
                if pose is None:
                    continue
                R, t = pose
                inside = abs(t[0] - c[0]) < hx + cl and abs(t[1] - c[1]) < hy + cl
                if inside and abs(R[2, 2]) > 0.85:
                    return True
        return False

    def flap_markers(self, img):
        """Major-flap markers 40-43 seen from above -> {id: (tilt deg, world xy)}. A flap marker is only visible when
        the flap lies roughly flat (it faces down-outward when the flap is open); of the two IPPE solutions of the
        ~35 px marker the flatter one is reported (the orientation of such a small marker is ambiguous)."""
        out = {}
        dets = ap.detect(img)
        for mid in (40, 41, 42, 43):
            if mid in dets:
                sols = ap.marker_tilts(dets[mid], self.cam_o, black=ap.FLAP_BLACK)
                if sols:
                    tilt, t = min(sols, key=lambda s: s[0])
                    out[mid] = (tilt, np.asarray(t[:2], float))
        return out

    def pad_in_box(self, img, center, half_xy):
        """True if a green blob lies inside the (world) box around `center` (carton footprint check)."""
        hsv = cv2.cvtColor(img, cv2.COLOR_RGB2HSV)
        mask = cv2.inRange(hsv, (45, 120, 40), (85, 255, 255))
        ys, xs = np.nonzero(mask)
        if len(xs) < 200:
            return False
        c = np.array([xs.mean(), ys.mean()])
        d = np.array([(c[0] - self.cam_o.K[0, 2]) / self.cam_o.K[0, 0], (c[1] - self.cam_o.K[1, 2]) / self.cam_o.K[1, 1], 1.0])
        ray = self.cam_o.R_wc @ d
        pw = self.cam_o.t_wc + ((center[2] - self.cam_o.t_wc[2]) / ray[2]) * ray
        return bool(abs(pw[0] - center[0]) < half_xy[0] and abs(pw[1] - center[1]) < half_xy[1])

    # ------------------------------------------------------------------ misc
    @property
    def cov_xy(self):
        return float(np.sqrt(self.P[0, 0] + self.P[1, 1]))

    def seconds_since_meas(self, t):
        return t - self.last_meas_t

    @staticmethod
    def gripper_gap(g):
        """Pad inner gap (m) from the driver joint encoder (0 open .. 0.8 closed)."""
        return 2 * (0.0467 - 0.053 * g) - 0.008
