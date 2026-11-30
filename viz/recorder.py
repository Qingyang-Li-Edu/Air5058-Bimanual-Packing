"""Run recorder: HUD video + per-tick log (.npz) for the report. Display / scoring only, never feeds the controller.

HUD (top-left of every video frame)
  Current Step          controller step name and task-FSM state
  Uncertainty Triggered NO / YES + the active fault (F1 grip loss, F2 jitter / drop / misread / blackout, recovery in
                        progress); a fault label stays on for HOLD_S after the event
Logged per sample (every `every` control ticks): TCP positions, robot-target pose error per arm (TCP vs the Cartesian
target the skill is tracking: position and orientation), item estimate
vs item ground truth (error), wrist force norms, jaw gaps, fault flags, state id.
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


class RunRecorder:
    def __init__(self, world, ctx, out_dir, every=5, video=True, size=(480, 640)):
        self.w, self.ctx, self.every, self.out = world, ctx, every, out_dir
        self.rows, self.state_names, self.frames_at_change = [], [], []
        self.rend = mujoco.Renderer(world.model, *size) if video else None
        self.frames, self.next_frame_t, self.k = [], 0.0, 0
        self.last_state, self.last_fault_t, self.last_fault = None, -1e9, ""
        self.n_ev = 0
        self.keyframes = []          # (t, label, image)

    # -- HUD -------------------------------------------------------------------------------------------------------
    def uncertainty_text(self):
        w, c = self.w, self.ctx
        ev = w.faults.events
        for t, name, _ in ev[self.n_ev:]:
            if name in ("F1_grip_loss", "F2_jitter", "F2_drop", "F2_misread", "F2_blackout_start"):
                self.last_fault_t, self.last_fault = t, name.replace("F1_grip_loss", "F1 grip loss").replace("F2_", "F2 ")
        self.n_ev = len(ev)
        now = w.data.time
        if w.faults.f1_state == "active":
            return True, "F1 grip loss (active)"
        if w.faults._blackout_on:
            return True, "F2 camera blackout"
        if c.state in ("RECOVERY",) or c.step_name == "RECOVERY_GRIP":
            return True, "recovering from grip fault"
        if now - self.last_fault_t < HOLD_S:
            return True, self.last_fault
        return False, ""

    def hud(self, img):
        c = self.ctx
        on, why = self.uncertainty_text()
        lines = [(f"Current Step: {c.step_name}  [{c.state}]", (255, 255, 255)),
                 (f"Uncertainty Triggered: {'YES - ' + why if on else 'NO'}", (255, 80, 80) if on else (120, 255, 120)),
                 (f"t = {c.t:5.1f} s   item {self.w.ep['size']}  SKU {'up' if self.w.ep['sku_up'] else 'down'}", (200, 200, 200))]
        img = np.ascontiguousarray(img)
        cv2.rectangle(img, (0, 0), (img.shape[1], 18 + 22 * len(lines)), (0, 0, 0), -1)
        for i, (txt, col) in enumerate(lines):
            cv2.putText(img, txt, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1, cv2.LINE_AA)
        return img

    # -- per tick --------------------------------------------------------------------------------------------------
    def on_tick(self, c):
        w = self.w
        self.k += 1
        if self.rend is not None and w.data.time >= self.next_frame_t:
            self.next_frame_t = w.data.time + 1.0 / FPS
            self.rend.update_scene(w.data, camera="view")
            self.frames.append(self.hud(self.rend.render().copy()))
            if c.step_name != self.last_state:                   # keyframe at every controller step change
                self.last_state = c.step_name
                self.keyframes.append((c.t, f"{c.state} / {c.step_name}", self.frames[-1].copy()))
        if self.k % self.every:
            return
        ac, est = c.ac, c.est
        if c.state not in self.state_names:
            self.state_names.append(c.state)
        row = dict(t=c.t, state=self.state_names.index(c.state))
        for s in SIDES:
            row[f"tcp_{s}"] = ac.tcp(s).translation().copy()
            e = ac.ik.err_sym(s, ac.last_target[s]) if c.t - ac.last_target_t.get(s, -1e9) < 0.1 else (np.nan, np.nan)   # TCP vs the target being tracked now
            row[f"err_{s}"], row[f"rot_{s}"] = float(e[0]), float(e[1])
            row[f"force_{s}"] = float(np.linalg.norm(ac.env_force(s)))
            row[f"gap_{s}"] = float(est.gripper_gap(c.pkt.grip[s])) if est is not None else np.nan
        p_gt, _ = gt.item_pose(w)
        row["item_gt"] = p_gt.copy()
        row["item_est"] = est.item.pos.copy() if (est is not None and est.initialised) else np.full(3, np.nan)
        row["item_err"] = float(np.linalg.norm(row["item_est"][:2] - p_gt[:2])) if est is not None and est.initialised else np.nan
        row["f1"] = float(w.faults.f1_state == "active")
        row["f2_bad"] = float(w.faults.bad or w.faults._blackout_on)
        self.rows.append(row)

    # -- output ----------------------------------------------------------------------------------------------------
    def save(self, name="run"):
        os.makedirs(self.out, exist_ok=True)
        data = {k: np.array([r[k] for r in self.rows]) for k in self.rows[0]} if self.rows else {}
        np.savez_compressed(f"{self.out}/{name}.npz", state_names=np.array(self.state_names), **data)
        ev = dict(events=[(round(t, 2), n, {k: (v if isinstance(v, (int, float, str)) else str(v)) for k, v in kw.items()})
                          for t, n, kw in self.ctx.events],
                  faults=[(round(t, 2), n, {k: (v if isinstance(v, (int, float, str)) else str(v)) for k, v in kw.items()})
                          for t, n, kw in self.w.faults.events], episode={k: (v if isinstance(v, (int, float, str, bool)) else str(v)) for k, v in self.w.ep.items()})
        json.dump(ev, open(f"{self.out}/{name}_events.json", "w"), indent=1)
        if self.frames:
            imageio.mimwrite(f"{self.out}/{name}.mp4", self.frames, fps=FPS, macro_block_size=1)
        return f"{self.out}/{name}.npz"
