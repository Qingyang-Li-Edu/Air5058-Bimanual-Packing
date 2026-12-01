"""Product estimator for the infeed belt (PLAN_v1.md section 6). Sees only SensorPacket images and the camera model.

Pipeline per camera frame:
  1. foreground = difference to the commissioning image of the empty belt, inside the infeed region of interest
  2. integrity check: a GigE packet that never arrived leaves an exact-zero run of pixels (a lens-black pixel does not
     exist on a lit belt); those pixels are "unknown" and take the mask of the previous valid frame
  3. blob = the connected component that fits the track (or the largest one before the first fix)
  4. shape: fill ratio of the minimum-area rectangle (rectangle ~1.0, circle pi/4) decides PLATE vs VASE; K-frame vote
  5. pose: PLATE minAreaRect centre + long-axis yaw; VASE circle of the belly silhouette = the vase axis, which is
     also the neck centre; pixel -> world by intersecting the ray with the plane of the feature
  6. constant-velocity Kalman filter [x y yaw vx vy wz] with Mahalanobis gating and gate lock-out recovery

`robust=False` switches off the integrity check, the gate and the filter (the nofilter ablation): the raw
measurement of the largest blob is used as the estimate.
"""
from collections import deque

import cv2
import numpy as np

from perception.camera import overhead_cam

K_VOTE = 5
MIN_RUN = 200               # px of consecutive exact-zero pixels that mark a lost packet
FILL_PLATE = 0.90           # minAreaRect fill ratio above which a blob is a rectangle
AREA_RANGE = (350, 9000)    # px, plausible product blob area at the infeed
REGAIN_N, REGAIN_WINDOW_S, REGAIN_SPREAD = 4, 1.5, 0.012
LIP_TOP_BAND = 0.006
LIP_MIN_PIXELS = 35


def wrap_pi(a):
    return (a + np.pi) % (2 * np.pi) - np.pi


def zero_runs(img, min_run=MIN_RUN):
    """Boolean mask of pixels belonging to raster-order runs of >= min_run exact-zero pixels (lost GigE packets)."""
    z = ~img.reshape(-1, img.shape[-1]).any(axis=1)
    out = np.zeros_like(z)
    if not z.any():
        return out.reshape(img.shape[:2])
    d = np.diff(np.concatenate([[0], z.astype(np.int8), [0]]))
    for a, b in zip(np.nonzero(d == 1)[0], np.nonzero(d == -1)[0]):
        if b - a >= min_run:
            out[a:b] = True
    return out.reshape(img.shape[:2])


class ProductEstimator:
    def __init__(self, cfg, background, robust=True, thresh=35):
        self.cfg = cfg
        self.cam = overhead_cam(cfg)
        self.bg = background.astype(np.int16)
        self.robust, self.thresh = robust, thresh
        inf, it = cfg["infeed"], cfg["items"]
        self.z_plane = {"PLATE": it["PLATE"]["size"][2], "VASE": 0.5 * sum(it["VASE"]["belly_z"])}
        corners = np.array([[x, y, 0.0] for x in inf["x"] for y in (-inf["y_half"], inf["y_half"])])
        uv = self.cam.project(corners)
        pad = 25
        self.roi = (int(max(0, uv[:, 1].min() - pad)), int(min(self.cam.h, uv[:, 1].max() + pad)),
                    int(max(0, uv[:, 0].min() - pad)), int(min(self.cam.w, uv[:, 0].max() + pad)))
        # Kalman state [x, y, yaw, vx, vy, wz]
        self.x = np.zeros(6)
        self.P = np.diag([1.0, 1.0, 1.0, 0.1, 0.1, 0.1])
        self.R = np.diag([0.004 ** 2, 0.004 ** 2, np.radians(2.0) ** 2])
        self.gate = 11.3                    # chi2, 3 dof, 99 %
        self.q_acc = np.array([1.0, 1.0, 1.0])      # process noise (acceleration), m/s^2 and rad/s^2: a product hitting the
                                                    # photo-eye stop loses its 0.1 m/s within a few frames
        self.initialised = False
        self.frozen = False
        self.t_last = None
        self.last_fix_t = -1e9
        self._rejected = deque(maxlen=REGAIN_N)
        self._prev_mask = None
        self.votes = deque(maxlen=K_VOTE)
        self.history = deque(maxlen=2 * K_VOTE)
        self.kind = None                    # vote result: "PLATE" | "VASE" | None (not decided / contradictory)
        self.kind_locked = False
        self.stats = dict(frames=0, no_blob=0, gated=0, accepted=0, damaged=0, regained=0)

    # ------------------------------------------------------------------ geometry
    def pixel_to_world(self, u, v, z):
        """World point at height z on the ray through pixel (u, v)."""
        ray = self.cam.R_wc @ np.linalg.inv(self.cam.K) @ np.array([u, v, 1.0])
        return self.cam.t_wc + ray * ((z - self.cam.t_wc[2]) / ray[2])

    # ------------------------------------------------------------------ vision
    def _mask(self, img):
        r0, r1, c0, c1 = self.roi
        d = img[r0:r1, c0:c1].astype(np.int16) - self.bg[r0:r1, c0:c1]
        diff = d.mean(axis=2) > self.thresh        # brighter than the empty cell (cast shadows and lost packets are darker)
        full = np.zeros(img.shape[:2], bool)
        full[r0:r1, c0:c1] = diff
        if self.robust:
            unknown = zero_runs(img)
            if unknown.any():
                self.stats["damaged"] += 1
                full[unknown] = self._prev_mask[unknown] if self._prev_mask is not None else False
            self._prev_mask = full.copy()
        m = cv2.morphologyEx(full.astype(np.uint8), cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
        return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))

    def _blob(self, mask):
        n, lab, st, cen = cv2.connectedComponentsWithStats(mask)
        cand = [k for k in range(1, n) if (AREA_RANGE[0] <= st[k, cv2.CC_STAT_AREA] <= AREA_RANGE[1]
                                         if self.robust else st[k, cv2.CC_STAT_AREA] > 30)]
        if not cand:
            return None
        if self.initialised and self.robust:             # the blob that fits the track best
            pred = self.cam.project(np.array([[self.x[0], self.x[1], 0.02]]))[0]
            k = min(cand, key=lambda k: np.hypot(*(cen[k] - pred)))
        else:
            k = max(cand, key=lambda k: st[k, cv2.CC_STAT_AREA])
        return (lab == k).astype(np.uint8)

    @staticmethod
    def _shape(blob):
        cnts, _ = cv2.findContours(blob, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(cnts, key=cv2.contourArea)
        (cx, cy), (w, h), ang = cv2.minAreaRect(c)
        return c, (cx, cy), (w, h), ang, cv2.contourArea(c) / max(w * h, 1.0)

    def measure(self, img):
        """Single-frame measurement: (kind_guess, [x, y, yaw]) or None. yaw is nan for the vase (axisymmetric)."""
        blob = self._blob(self._mask(img))
        if blob is None:
            return None
        c, (cx, cy), (w, h), ang, fill = self._shape(blob)
        guess = "PLATE" if fill >= FILL_PLATE else "VASE"
        if guess == "PLATE":
            p = self.pixel_to_world(cx, cy, self.z_plane["PLATE"])
            pts = cv2.boxPoints(((cx, cy), (w, h), ang))
            e = pts[1] - pts[0] if np.linalg.norm(pts[1] - pts[0]) >= np.linalg.norm(pts[2] - pts[1]) else pts[2] - pts[1]
            dx, dy = e[0], -e[1]                            # image (u right, v down) -> world (x, y up)
            yaw = float(np.arctan2(-dx, dy))
            yaw = yaw - np.pi if yaw > np.pi / 2 else yaw + np.pi if yaw <= -np.pi / 2 else yaw
            return guess, np.array([p[0], p[1], yaw])
        (ux, uy), _ = cv2.minEnclosingCircle(c)
        p = self.pixel_to_world(ux, uy, self.z_plane["VASE"])
        return guess, np.array([p[0], p[1], np.nan])

    # ------------------------------------------------------------------ filter
    def _predict(self, dt):
        F = np.eye(6)
        F[0, 3] = F[1, 4] = F[2, 5] = dt
        Q = np.zeros((6, 6))
        for i, q in enumerate(self.q_acc):
            Q[i, i] = q ** 2 * dt ** 4 / 4
            Q[i, i + 3] = Q[i + 3, i] = q ** 2 * dt ** 3 / 2
            Q[i + 3, i + 3] = q ** 2 * dt ** 2
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + Q

    def _correct(self, z, has_yaw):
        H = np.zeros((3, 6))
        H[0, 0] = H[1, 1] = H[2, 2] = 1.0
        R = self.R.copy()
        if not has_yaw:
            z = np.array([z[0], z[1], self.x[2]])
            R[2, 2] = 1e6
        y = z - H @ self.x
        y[2] = wrap_pi(y[2])
        S = H @ self.P @ H.T + R
        m2 = float(y @ np.linalg.solve(S, y))
        return H, R, y, S, m2

    def push(self, dxy, dyaw=0.0):
        """Known displacement of the item (e.g. the commanded drag of the fingertips): shifts the filter state."""
        if self.initialised:
            self.x[:3] += np.array([dxy[0], dxy[1], dyaw])

    def resync(self):
        """Forget the track: the next measurement starts it again (after the hands left the view)."""
        self.initialised = False
        self._rejected.clear()
        self._prev_mask = None

    def start_classification(self):
        self.resync()
        self.votes.clear()
        self.history.clear()
        self.kind = None
        self.kind_locked = False

    def lock_kind(self):
        if self.kind is None:
            raise ValueError("cannot lock an undecided product kind")
        self.kind_locked = True
        return self.kind

    def _ceramic_points(self, img, depth, kind):
        r, g, b = img.astype(np.int16).transpose(2, 0, 1)
        if kind == "PLATE":
            mask = (np.minimum(np.minimum(r, g), b) > 168) & (abs(r - b) < 18) & (abs(r - g) < 16)
        else:
            mask = (g - r > 20) & (b - r > 12) & (g >= b)
        v, u = np.where(mask)
        z_cam = depth[v, u]
        xy = (np.column_stack((u, v)) - self.cam.K[:2, 2]) * z_cam[:, None] / self.cam.K[[0, 1], [0, 1]]
        return self.cam.t_wc + np.column_stack((xy[:, 0], -xy[:, 1], -z_cam))

    def vase_lip(self, img, depth):
        """Find the centre of the observed top rim in the packing station."""
        xyz = self._ceramic_points(img, depth, "VASE")
        line = self.cfg["line"]
        width, length, height = self.cfg["cartons"]["B"]["inner"]
        x, y, z = xyz.T
        in_box = ((abs(x - line["x"]) < width / 2) & (abs(y - line["nest_y"]) < length / 2)
                  & (z > line["z"] + self.cfg["items"]["VASE"]["height"]) & (z < line["z"] + height))
        points = xyz[in_box]
        if len(points) < LIP_MIN_PIXELS:
            return None
        rim = points[points[:, 2] >= np.percentile(points[:, 2], 90) - LIP_TOP_BAND, :2]
        if len(rim) < LIP_MIN_PIXELS:
            return None
        lo, hi = np.percentile(rim, (2, 98), axis=0)
        diameter = 2 * self.cfg["items"]["VASE"]["lip_r"]
        if np.any((hi - lo < 0.8 * diameter) | (hi - lo > 1.15 * diameter)):
            return None
        return (lo + hi) / 2

    def inspect(self, img, depth, carton):
        """Locate ceramic by colour and back-project its visible surface from overhead range."""
        xyz = self._ceramic_points(img, depth, self.kind)
        line = self.cfg["line"]
        edge = self.cfg["table"]["edge_x"]
        ix, iy, height = self.cfg["cartons"][carton]["inner"]
        x, y, z = xyz.T
        inside = ((abs(x - line["x"]) < ix / 2) & (abs(y - line["nest_y"]) < iy / 2)
                  & (z > line["z"] + 0.02) & (z < line["z"] + height))
        tray = (x > line["tray_x"][0]) & (x < edge) & (abs(y) < 0.23) & (z < -0.035)
        bench = (x >= edge - 0.055) & (x < self.cfg["infeed"]["x"][1]) & (abs(y) < 0.17) & (z > 0.005)
        for label, region in (("table", bench), ("carton", inside), ("tray", tray)):
            if np.count_nonzero(region) < 35:
                continue
            pts = xyz[region]
            z90 = np.percentile(pts[:, 2], 90)
            if label == "table":
                upright = z90 > 0.12 if self.kind == "VASE" else z90 < 0.035
            elif self.kind == "VASE":
                upright = z90 > line["z"] + self.cfg["items"]["VASE"]["height"]
            else:
                span = np.ptp(pts, axis=0)
                upright = span[0] < 0.034 and span[1] > 0.12 and z90 > line["z"] + 0.12
            return label, bool(upright)
        return "missing", False

    def update(self, pkt):
        """Call every control tick with the SensorPacket; processes the overhead image when a new one arrived.
        While `frozen` (hands over the belt hide and mimic the product) images are ignored and the state is only
        carried forward by `push` (dead reckoning from the hands' own motion)."""
        t = pkt.t
        if self.frozen:                                   # carried by `push` only: no coasting on a stale velocity
            self.x[3:] = 0.0
            self.t_last = t
            return
        if self.initialised and self.t_last is not None and t > self.t_last:
            self._predict(t - self.t_last)
        self.t_last = t
        if pkt.overhead is None:
            return
        self.stats["frames"] += 1
        m = self.measure(pkt.overhead)
        if m is None:
            self.stats["no_blob"] += 1
            return
        guess, z = m
        if not self.kind_locked:
            self.votes.append(guess)
            self.history.append(guess)
            self._decide_kind()
        elif self.robust and guess != self.kind:
            return
        has_yaw = not np.isnan(z[2])
        if not self.robust:                              # raw measurement is the estimate
            self.x[:3] = z if has_yaw else np.array([z[0], z[1], self.x[2]])
            self.initialised, self.last_fix_t = True, t
            self.stats["accepted"] += 1
            return
        if not self.initialised:
            self.x = np.array([z[0], z[1], z[2] if has_yaw else 0.0, 0, 0, 0])
            self.P = np.diag([0.004 ** 2, 0.004 ** 2, np.radians(2) ** 2, 0.2 ** 2, 0.2 ** 2, 0.1 ** 2])
            self.initialised, self.last_fix_t = True, t
            self.stats["accepted"] += 1
            return
        H, R, y, S, m2 = self._correct(z, has_yaw)
        if m2 > self.gate:
            self.stats["gated"] += 1
            self._rejected.append((t, z[:2].copy()))
            if self._lockout_regain(t):
                self.x[:2] = np.mean([p for _, p in self._rejected], axis=0)
                self.x[3:5] = 0
                self.P = np.diag([0.004 ** 2, 0.004 ** 2, np.radians(2) ** 2, 0.2 ** 2, 0.2 ** 2, 0.1 ** 2])
                self._rejected.clear()
                self.stats["regained"] += 1
                self.last_fix_t = t
            return
        K = self.P @ H.T @ np.linalg.inv(S)
        self.x = self.x + K @ y
        self.P = (np.eye(6) - K @ H) @ self.P
        self._rejected.clear()
        self.last_fix_t = t
        self.stats["accepted"] += 1

    def _lockout_regain(self, t):
        """A run of mutually consistent rejected measurements means the track, not the frames, is wrong."""
        if len(self._rejected) < REGAIN_N:
            return False
        ts = [a for a, _ in self._rejected]
        ps = np.array([p for _, p in self._rejected])
        return t - ts[0] <= REGAIN_WINDOW_S and np.ptp(ps, axis=0).max() < REGAIN_SPREAD

    def _decide_kind(self):
        """Majority of the last K single-frame decisions; None if no kind has a strict majority of the last 2K frames
        (contradictory evidence, the FSM then stops instead of choosing a carton)."""
        if not self.robust and self.votes:
            self.kind = self.votes[-1]
            return
        if len(self.votes) < K_VOTE:
            self.kind = None
            return
        for k in ("PLATE", "VASE"):
            if sum(v == k for v in self.votes) >= (K_VOTE + 1) // 2:
                self.kind = k
                return
        self.kind = None

    # ------------------------------------------------------------------ outputs
    @property
    def pose(self):
        """Filtered (x, y, yaw) of the product; yaw is meaningless for the vase."""
        return self.x[:3].copy()

    @property
    def cov_xy(self):
        return self.P[:2, :2].copy()

    def contradictory(self):
        """True when the last 2K frames disagree about the kind (neither kind has 2/3 of the votes)."""
        if len(self.history) < 2 * K_VOTE:
            return False
        n = sum(h == "PLATE" for h in self.history)
        return 1 / 3 < n / len(self.history) < 2 / 3
