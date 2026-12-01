"""Development tools shared by the dev scripts: live 3D viewer, live.png, video that survives a crash, and snapshots
of the whole run (world + controller + estimator) for resuming a later step without replaying the earlier ones.

    mjpython -m experiments.dev_run 1 step1 slide --viewer          # watch the arms live (macOS needs mjpython)
    python -m experiments.dev_run 1 step1 slide --save-snap after_slide
    python -m experiments.dev_run 1 pinch hang --from-snap after_slide --video
"""
import copy
import os
import pickle

import cv2
import imageio
import mujoco
import numpy as np

OUT = "out/v1"
FPS = 12.5


class Monitor:
    """on_tick hook for fsm.context.drive: viewer sync, HUD frames for the video, live.png every few seconds."""

    def __init__(self, world, ctx, name, viewer=False, video=False, live_every=3.0):
        self.w, self.ctx, self.name, self.video = world, ctx, name, video
        self.frames, self.next_frame, self.next_live, self.live_every = [], 0.0, 0.0, live_every
        self.rend = mujoco.Renderer(world.model, 480, 640)
        self.viewer = None
        if viewer:
            from mujoco import viewer as mjviewer
            self.viewer = mjviewer.launch_passive(world.model, world.data)
        os.makedirs(OUT, exist_ok=True)

    def hud(self, img):
        c = self.ctx
        g = self.w.item_force / (self.w.ep["mass"] * 9.81)
        lines = [f"{self.name}  t={c.t:6.1f}s  step: {c.step_name}",
                 f"item {self.w.kind}  force {g:4.1f} g (crack {self.w.cfg['crack']['g_crack']})  "
                 f"F1 {self.w.faults.f1_state}"]
        img = np.ascontiguousarray(img)
        cv2.rectangle(img, (0, 0), (img.shape[1], 44), (0, 0, 0), -1)
        for i, t in enumerate(lines):
            cv2.putText(img, t, (6, 18 + 18 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        return img

    def on_tick(self, ctx):
        if self.viewer is not None:
            self.viewer.sync()
        t = self.w.data.time
        if t >= self.next_frame or t >= self.next_live:
            self.rend.update_scene(self.w.data, camera="view")
            frame = self.hud(self.rend.render().copy())
            if self.video and t >= self.next_frame:
                self.frames.append(frame)
                self.next_frame = t + 1.0 / FPS
            if t >= self.next_live:
                cv2.imwrite(f"{OUT}/live.png", cv2.cvtColor(frame, cv2.COLOR_RGB2BGR))
                self.next_live = t + self.live_every

    def save(self):
        if self.video and self.frames:
            path = f"{OUT}/{self.name}.mp4"
            imageio.mimwrite(path, self.frames, fps=FPS, macro_block_size=1)
            print(f"video saved: {path} ({len(self.frames)} frames)", flush=True)

    def close(self):
        if self.viewer is not None:
            self.viewer.close()


def save_snapshot(name, world, ctx):
    est = ctx.est
    snap = dict(world=world.get_state(), q_cmd=copy.deepcopy(ctx.ac.q_cmd), grip_cmd=dict(ctx.ac.grip_cmd),
                grip_force=dict(ctx.ac.grip_force), station=dict(ctx.ac.station), payload=dict(ctx.ac.payload),
                held=copy.deepcopy(ctx.held), hold_armed=ctx.hold_armed,
                brace_armed=ctx.brace_armed, vase_pick=ctx.vase_pick,
                est={k: copy.deepcopy(v) for k, v in vars(est).items() if k not in ("cam", "bg", "cfg")} if est else None)
    os.makedirs(OUT, exist_ok=True)
    with open(f"{OUT}/snap_{name}.pkl", "wb") as f:
        pickle.dump(snap, f)
    print(f"snapshot saved: {OUT}/snap_{name}.pkl (t={world.data.time:.1f} s)", flush=True)


def load_snapshot(name, world, ctx):
    with open(f"{OUT}/snap_{name}.pkl", "rb") as f:
        snap = pickle.load(f)
    world.set_state(snap["world"])
    ctx.update(world.step(None, n=1))
    ctx.ac.q_cmd = snap["q_cmd"]
    ctx.ac.grip_cmd, ctx.ac.grip_force = snap["grip_cmd"], snap["grip_force"]
    ctx.ac.station, ctx.ac.payload = snap["station"], snap["payload"]
    ctx.held, ctx.hold_armed = snap["held"], snap["hold_armed"]
    ctx.brace_armed, ctx.vase_pick = snap.get("brace_armed", False), snap.get("vase_pick")
    if snap["est"]:
        vars(ctx.est).update(snap["est"])
    print(f"snapshot loaded: {name} (t={world.data.time:.1f} s)", flush=True)
