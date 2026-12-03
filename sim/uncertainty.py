"""Seeded uncertainty models (PLAN.md section 5). Every event is logged (time + params) for the HUD and eval.

R1  where the infeed belt delivers the item: lateral offset U(+-infeed.spawn_y), yaw U(+-infeed.yaw_deg); the photo-eye
    stop adds the belt's run-out
R2  product kind PLATE / VASE (decides carton and strategy), mass, fixed eccentric centre of mass, the crease rest
    angles the carton flaps take after being folded (board variation)
A fault model that is switched on fires in every episode; when, where and how hard is drawn per episode.
F1  collaborative-station collision: an operator refilling the EPE bins bumps one forearm (random arm, random
    horizontal direction, 40-80 N for 0.1-0.3 s). Onset: mostly in the pinch phase (accumulated two-pad pinch time),
    otherwise anywhere in the run. Slipping, dropping and hitting the carton are consequences of the dynamics.
F2  GigE Vision transport faults, Gilbert-Elliott chain per frame; BAD = whole frame lost | lost packets (black runs of
    pixels inside the frame); a seeded link outage during an acquisition, plus scripted blackouts
"""
import numpy as np

KINDS = ("PLATE", "VASE")


def sample_episode(cfg, rng):
    kind = str(rng.choice(KINDS))
    inf, it, cr = cfg["infeed"], cfg["items"][kind], cfg["cartons"]["crease"]
    r, a = rng.uniform(0, it["com_offset"]), rng.uniform(0, 2 * np.pi)
    rest = {}
    for c in "AB":
        for sx in (-1, 1):
            rest[f"carton{c}_majorj{sx}"] = float(rng.uniform(*cr["major_rest_deg"]))
        for sy in (-1, 1):
            rest[f"carton{c}_minorj{sy}"] = float(rng.uniform(*cr["minor_rest_deg"]))
    return dict(
        kind=kind,
        spawn=[float(inf["spawn_x"]), float(rng.uniform(-inf["spawn_y"], inf["spawn_y"]))],
        yaw_deg=float(rng.uniform(-inf["yaw_deg"], inf["yaw_deg"])),
        mass=float(rng.uniform(*it["mass"])),
        com=[float(r * np.cos(a)), float(r * np.sin(a))],
        crease_rest_deg=rest,
    )


class FaultModel:
    """F1 + F2 state. `step_cam` is called per rendered frame, `f1_update` per control step."""

    def __init__(self, rng, enable_f1, enable_f2, f1, f2, link_rng=None, link_windows=("classification",)):
        """link_windows: the camera acquisitions this episode's product goes through (only a PLATE is resurveyed while
        it is slid to the edge); the link outage is scheduled in one of them, so it happens in every faulty episode."""
        self.rng = rng
        self.enable_f1, self.enable_f2 = enable_f1, enable_f2
        self.events = []        # (t, name, params)
        # F1: everything is drawn at construction, so a seed fixes the fault whatever the controller does
        self.f1_side = str(rng.choice(["left", "right"]))
        phi = rng.uniform(0, 2 * np.pi)
        self.f1_force = float(rng.uniform(*f1["force"])) * np.array([np.cos(phi), np.sin(phi), 0.0])
        self.f1_dur = float(rng.uniform(*f1["duration"]))
        self.f1_by_hold = bool(rng.random() < f1["p_hold"])
        self.f1_at = float(rng.uniform(*(f1["hold_window"] if self.f1_by_hold else f1["abs_window"])))
        self.f1_state = "armed"        # armed -> active -> done
        self.f1_t0 = None
        self.hold_time = 0.0
        # F2
        self.f2 = f2
        self.bad = False
        self.armed_cam = False
        self.persistent_bad = False    # failure-case experiment
        self.blackouts = []            # [(t0, t1)] camera completely down
        self._blackout_on = False
        self.link_until = None
        self.link_window = None
        if self.enable_f2 and link_rng is not None:
            self.link_window = str(link_rng.choice(list(link_windows)))
            self.link_duration = float(link_rng.uniform(*f2["link_outage_duration"]))

    def acquire(self, t, window):
        if window and window == self.link_window and self.link_until is None:
            self.link_until = t + self.link_duration
            self.log(t, "F2_link_lost", window=window, duration=self.link_duration)

    def link_down(self, t):
        return self.enable_f2 and (any(a <= t < b for a, b in self.blackouts)
                                   or (self.link_until is not None and t < self.link_until))

    @property
    def blackout_active(self):
        """Camera link fully down (F2 blackout); read by the display layer only."""
        return self._blackout_on

    def log(self, t, name, **kw):
        self.events.append((float(t), name, kw))

    # ---- F1 ----
    def f1_update(self, t, dt, pinching):
        """pinching: grippers whose two pads both touch the item (environment truth). Returns 'start' | 'end' | None."""
        if not self.enable_f1:
            return None
        if self.f1_state == "armed":
            if self.f1_by_hold:
                self.hold_time += dt * bool(pinching)
                due = self.hold_time >= self.f1_at
            else:
                due = t >= self.f1_at
            if due:
                self.f1_state, self.f1_t0 = "active", t
                self.log(t, "F1_collision", side=self.f1_side, force=self.f1_force.round(1).tolist(),
                         duration=self.f1_dur, pinching=list(pinching))
                return "start"
        elif self.f1_state == "active" and t - self.f1_t0 >= self.f1_dur:
            self.f1_state = "done"
            self.log(t, "F1_end")
            return "end"
        return None

    def f1_wrench(self):
        """External force (N) on the forearm of f1_side right now."""
        return self.f1_force if self.f1_state == "active" else None

    # ---- F2 ----
    def step_cam(self, t, n_pixels):
        """Advance the Gilbert-Elliott chain for one frame. Returns None or (mode, params)."""
        out = self.link_down(t)
        if out != self._blackout_on:
            self._blackout_on = out
            self.log(t, "F2_blackout_start" if out else "F2_blackout_end")
        if out:
            return "drop", {}
        if not (self.enable_f2 and self.armed_cam):
            self.bad = False
            return None
        f2 = self.f2
        if self.persistent_bad:
            self.bad = True
        elif self.bad:
            self.bad = self.rng.random() > f2["p_bg"]
        else:
            self.bad = self.rng.random() < f2["p_gb"]
        if not self.bad:
            return None
        if self.rng.random() < f2["p_drop"]:
            self.log(t, "F2_drop")
            return "drop", {}
        n = int(self.rng.integers(f2["n_lost"][0], f2["n_lost"][1] + 1))
        params = dict(starts=self.rng.integers(0, n_pixels, n).tolist(), packet_px=int(f2["packet_px"]))
        self.log(t, "F2_loss", n_packets=n)
        return "loss", params


def apply_fault_image(img, mode, params):
    """Image-side part of an F2 frame fault: lost packets leave black runs (raster order) in the frame."""
    if mode != "loss":
        return img
    h, w = img.shape[:2]
    flat = img.reshape(h * w, -1).copy()
    for s0 in params["starts"]:
        flat[s0:s0 + params["packet_px"]] = 0
    return flat.reshape(img.shape)
