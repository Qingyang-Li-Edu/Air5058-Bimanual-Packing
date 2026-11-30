"""Seeded uncertainty models. Every event is logged (time + params) for the HUD / eval.

R1  item pose in the infeed region (x, y uniform, yaw U(+-20deg)), rejection-sampled so the item lies fully on the table
R2  size class S/M, ballast mass, ballast offset, SKU face up/down (50/50)
F1  gripper supply brown-out: both grippers lose holding force for 3-4.5 s (common-mode driver fault), onset uniform
    over the part of the hold in which the item is above a support (Step 2 lift over the table, Step 3 over
    the carton; 13-22 s measured, so every run gets its fault). A single gripper losing force is harmless here: the other
    pinch carries the 1.2 kg item alone (measured, see PROGRESS D33).
F2  camera fault, two-state Gilbert-Elliott chain per frame; BAD = drop | corner jitter | ID misread
"""
import cv2
import numpy as np


def sample_episode(cfg, rng):
    inf = cfg["infeed"]
    size = rng.choice(["S", "M"])
    hx, hy, hz = cfg["items"][size]["half"]
    for _ in range(1000):
        x = rng.uniform(*inf["x"]); y = rng.uniform(*inf["y"])
        yaw = np.radians(rng.uniform(-inf["yaw_deg"], inf["yaw_deg"]))
        c, s = np.cos(yaw), np.sin(yaw)
        ex = abs(c) * hx + abs(s) * hy
        ok = x - ex >= cfg["table"]["edge_x"] + 0.003
        if ok:
            break
    return dict(
        size=str(size), pos=[float(x), float(y), float(hz)], yaw=float(yaw),
        sku_up=bool(rng.random() < 0.5),
        ballast_mass=float(rng.uniform(0.6, 1.0)),
        ballast_frac=float(rng.uniform(-0.3, 0.3)),     # initial offset / half-length
    )


class FaultModel:
    """F1 + F2 state. `step_cam` is called per rendered frame, `f1_update` per control step."""

    def __init__(self, rng, enable_f1=True, enable_f2=True, hold_window=(0.5, 12.0),
                 p_gb=0.12, p_bg=0.45):
        self.rng = rng
        self.enable_f1, self.enable_f2 = enable_f1, enable_f2
        self.events = []        # (t, name, params)
        # F1
        self.f1_delay = rng.uniform(*hold_window)
        self.f1_side = "both"          # common-mode fault; "left" / "right" (single gripper) only for experiments
        self.f1_dur = float(rng.uniform(3.0, 4.5))
        self.f1_state = "armed"        # armed -> active -> done
        self.f1_t0 = None
        self.f1_repeat = 0             # failure-case experiment: re-arm F1 this many more times after it ends (supply keeps failing)
        self.hold_time = 0.0
        # F2
        self.p_gb, self.p_bg = p_gb, p_bg
        self.bad = False
        self.armed_cam = False
        self.mode = None
        self.persistent_bad = False    # for the failure-case experiment
        self.blackouts = []            # [(t0, t1)] camera completely down (cable / driver outage), for the WAIT_SENSOR test
        self._blackout_on = False

    def log(self, t, name, **kw):
        self.events.append((float(t), name, kw))

    # ---- F1 ----
    def f1_update(self, t, dt, holding):
        """holding: world-side truth that both grippers carry the item. Returns state."""
        if not self.enable_f1:
            return None
        if self.f1_state == "armed":
            if holding:
                self.hold_time += dt
                if self.hold_time >= self.f1_delay:
                    self.f1_state, self.f1_t0 = "active", t
                    self.log(t, "F1_grip_loss", side=self.f1_side, duration=self.f1_dur)
                    return "start"
        elif self.f1_state == "active" and t - self.f1_t0 > self.f1_dur:
            self.f1_state = "done"
            self.log(t, "F1_end")
            if self.f1_repeat > 0:                  # the supply browns out again soon after the next grasp
                self.f1_repeat -= 1
                self.f1_state, self.hold_time = "armed", 0.0
                self.f1_delay, self.f1_dur = float(self.rng.uniform(2.5, 3.5)), float(self.rng.uniform(3.0, 4.5))
            return "end"
        return None

    # ---- F2 ----
    def step_cam(self, t, rng=None):
        """Advance the Gilbert-Elliott chain for one frame. Returns None or (mode, params)."""
        out = self.enable_f2 and any(a <= t < b for a, b in self.blackouts)
        if out != self._blackout_on:
            self._blackout_on = out
            self.log(t, "F2_blackout_start" if out else "F2_blackout_end")
        if out:
            return "drop", {}
        if not (self.enable_f2 and self.armed_cam):
            if self.bad:
                self.bad = False
            return None
        if self.persistent_bad:
            self.bad = True
        elif self.bad:
            self.bad = self.rng.random() > self.p_bg
        else:
            self.bad = self.rng.random() < self.p_gb
        if not self.bad:
            return None
        self.mode = str(self.rng.choice(["drop", "jitter", "misread"]))
        params = {}
        if self.mode == "jitter":
            params = dict(shift=self.rng.normal(0, 6.0, 2).tolist(), rot=float(self.rng.normal(0, 1.5)))
        self.log(t, "F2_" + self.mode, **params)
        return self.mode, params


def apply_jitter(img, params):
    h, w = img.shape[:2]
    M = cv2.getRotationMatrix2D((w / 2, h / 2), params["rot"], 1.0)
    M[:, 2] += params["shift"]
    return cv2.warpAffine(img, M, (w, h), borderValue=(128, 128, 128))
