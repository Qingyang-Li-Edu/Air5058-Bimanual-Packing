"""Run recorder: HUD video + per-tick log (.npz) for the report. Display / scoring only, never feeds the controller.

HUD (top-left of every video frame)
  Current Step          controller step name and task-FSM state
  Uncertainty Triggered NO / YES + the active fault (F1 impact, F2 loss / drop / blackout, recovery in
                        progress); a fault label stays on for HOLD_S after the event
Logged per sample (every `every` control ticks): TCP positions, robot-target pose error per arm (TCP vs the Cartesian
target the skill is tracking: position and orientation), item estimate
vs item ground truth (error), held flag, wrist force norms, jaw gaps, fault flags, state id.
The maximum of the 10 ms moving-average item contact force within each control tick is saved separately
at every tick, along with the latched item-intact score and fracture thresholds.
"""
import json
import os

import cv2
import imageio
import mujoco
import numpy as np

from eval import ground_truth as gt

HOLD_S = 1.5
FPS = 12.5                  # one frame per 4 control ticks (80 ms): video plays in real time
SIDES = ("left", "right")


def _jsonable(kw):
    """Scalars as they are, anything else as its string (event payloads and the episode record)."""
    return {k: (v if isinstance(v, (int, float, str)) else str(v)) for k, v in kw.items()}


class RunRecorder:
    def __init__(self, world, ctx, out_dir, every=5, video=True, size=(480, 640)):
        self.w, self.ctx, self.every, self.out = world, ctx, every, out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.rows, self.state_names = [], []
        self.force_rows = []
        _, score = gt.item_intact(world)
        self.g_crack, self.F_crack = score["g_crack"], score["F_crack"]
        self.rend = mujoco.Renderer(world.model, *size)
        self.video = imageio.get_writer(f"{out_dir}/run.mp4", fps=FPS, macro_block_size=1) if video else None
        self.next_frame_t, self.k = 0.0, 0
        self.last_state, self.last_fault_t, self.last_fault = None, -1e9, ""
        self.n_ev = 0
        self.keyframes = []          # (t, label, image)

    # -- HUD -------------------------------------------------------------------------------------------------------
    def uncertainty_text(self):
        w, c = self.w, self.ctx
        ev = w.faults.events
        for t, name, _ in ev[self.n_ev:]:
            if name in ("F1_collision", "F2_loss", "F2_drop", "F2_blackout_start"):
                self.last_fault_t, self.last_fault = t, name.replace("_", " ")
        self.n_ev = len(ev)
        now = w.data.time
        if w.faults.f1_state == "active":
            return True, "F1 forearm collision"
        if w.faults.blackout_active:
            return True, "F2 camera blackout"
        if c.paused == "PROTECTIVE_STOP":
            return True, "protective stop"
        if c.state == "RECOVERY":
            return True, "recovering after a grasp interruption"
        if c.state == "WAIT_SENSOR":
            return True, "waiting for vision"
        if now - self.last_fault_t < HOLD_S:
            return True, self.last_fault
        return False, ""

    def hud(self, img):
        c = self.ctx
        on, why = self.uncertainty_text()
        lines = [(f"Current Step: {c.step_name}  [{c.state}]", (255, 255, 255)),
                 (f"Uncertainty Triggered: {'YES - ' + why if on else 'NO'}", (255, 80, 80) if on else (120, 255, 120)),
                 (f"t = {c.t:5.1f} s   item {c.kind or 'classifying'}", (200, 200, 200)),
                 (f"Contact force: {self.w.item_force:.1f} / {self.F_crack:.1f} N   item_intact: "
                  f"{self.w.item_force_peak < self.F_crack}", (200, 200, 200))]
        img = np.ascontiguousarray(img)
        cv2.rectangle(img, (0, 0), (img.shape[1], 18 + 22 * len(lines)), (0, 0, 0), -1)
        for i, (txt, col) in enumerate(lines):
            cv2.putText(img, txt, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
        return img

    # -- per tick --------------------------------------------------------------------------------------------------
    def on_tick(self, c):
        w = self.w
        self.k += 1
        if not self.force_rows or self.force_rows[-1][0] != c.t:
            intact, _ = gt.item_intact(w)
            self.force_rows.append((c.t, w.item_force, intact))
        status = (c.state, c.step_name, c.paused, w.faults.f1_state, w.faults.blackout_active)
        changed = status != self.last_state
        due = self.video is not None and w.data.time >= self.next_frame_t
        if changed or due:
            self.rend.update_scene(w.data, camera="view")
            frame = self.hud(self.rend.render().copy())
            if due:
                self.next_frame_t += 1.0 / FPS        # fixed frame clock: video time = simulation time
                self.video.append_data(frame)
            if changed:
                self.last_state = status
                self.keyframes.append((c.t, f"{c.state} / {c.step_name}", frame))
        if self.k % self.every:
            return
        ac, est = c.ac, c.est
        if c.state not in self.state_names:
            self.state_names.append(c.state)
        held = c.hold_armed or (c.state in ("RECOVERY", "ABORT") and bool(c.held))
        row = dict(t=c.t, state=self.state_names.index(c.state), held=held)
        for s in SIDES:
            row[f"tcp_{s}"] = ac.tcp(s).translation().copy()
            e = ac.ik.err_sym(s, ac.last_target[s]) if c.t - ac.last_target_t.get(s, -1e9) < 0.1 else (np.nan, np.nan)   # TCP vs the target being tracked now
            row[f"err_{s}"], row[f"rot_{s}"] = float(e[0]), float(e[1])
            row[f"force_{s}"] = float(np.linalg.norm(ac.env_force(s)))
            row[f"gap_{s}"] = float(ac.gap(s))
        p_gt, _ = gt.item_pose(w)
        row["item_gt"] = p_gt.copy()
        visible = (not held and est is not None and est.initialised and not est.frozen
                   and c.state in ("CLASSIFY", "STEP1", "STEP2", "WAIT_SENSOR"))
        row["item_est"] = np.r_[est.pose[:2], np.nan] if visible else np.full(3, np.nan)
        row["item_err"] = float(np.linalg.norm(row["item_est"][:2] - p_gt[:2])) if visible else np.nan
        row["f1"] = float(w.faults.f1_state == "active")
        row["f2_bad"] = float(w.faults.bad or w.faults.blackout_active)
        self.rows.append(row)

    # -- output ----------------------------------------------------------------------------------------------------
    def finish(self):
        self.k = self.every - 1
        self.next_frame_t = -np.inf               # force a final frame
        self.on_tick(self.ctx)

    def close(self):
        if self.video is not None:
            self.video.close()
        self.rend.close()

    def save(self, name="run"):
        os.makedirs(self.out, exist_ok=True)
        data = {k: np.array([r[k] for r in self.rows]) for k in self.rows[0]} if self.rows else {}
        force_t, item_force_N, item_intact = np.asarray(self.force_rows).reshape(-1, 3).T
        np.savez_compressed(f"{self.out}/{name}.npz", state_names=np.array(self.state_names),
                            force_t=force_t, item_force_N=item_force_N, item_intact=item_intact.astype(bool),
                            F_crack=self.F_crack, g_crack=self.g_crack, force_window_s=self.w.cfg["crack"]["window"],
                            **data)
        ev = dict(events=[(round(t, 2), n, _jsonable(kw)) for t, n, kw in self.ctx.events],
                  faults=[(round(t, 2), n, _jsonable(kw)) for t, n, kw in self.w.faults.events],
                  episode=_jsonable(self.w.ep))
        with open(f"{self.out}/{name}_events.json", "w") as f:
            json.dump(ev, f, indent=1)
        for i, (_, _, frame) in enumerate(self.keyframes):
            cv2.imwrite(f"{self.out}/keyframe_{i:02d}.png", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
        return f"{self.out}/{name}.npz"
