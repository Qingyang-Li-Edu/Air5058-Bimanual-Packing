"""Editing footage: re-simulate frozen episodes and render synchronised multi-camera tracks.

    python report/render_footage.py                      # all episodes below, 3 workers
    python report/render_footage.py --only A_full_703_VASE_F1F2 --max-sim 20   # quick preview, no verification

Display only. The episode runs through experiments.run_batch.run_one (the same code path as the frozen batches); this
module only swaps in a recorder subclass that, after every control tick, renders extra cameras from MjData and draws
overlays. The percept track is the overhead frame the perception stack actually received (taken from the packet that
World.sensors returns, unchanged). Ground truth (eval/) feeds the force chart only.

Verification: the re-run result must equal the frozen result.json field for field (outcome, peaks, every event time).
If it does not, the episode folder is renamed *_MISMATCH and must not be used.

Output per episode, out/v1.5/footage/<name>/:
    {wide,front,cell}_{clean,annot}.mp4   1920x1080, 25 fps     percept_{clean,annot}.mp4   640x480, 25 fps
    events.srt (Chinese subtitles), events.csv, steps.csv, verify.json, run/ (standard recorder logs and plots)
Frame k of every track shows simulation time k/25 s (one frame every 2 control ticks, no drift), so the HUD clock,
the subtitle times and the editor timeline agree.
"""
import argparse
import contextlib
import csv
import io
import json
import shutil
from concurrent.futures import ProcessPoolExecutor, as_completed
from multiprocessing import get_context
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
OUT = ROOT / "out/v1.5/footage"
FONT = "/System/Library/Fonts/STHeiti Medium.ttc"
FPS = 25
W, H = 1920, 1080
F1_SHOW_S = 1.5            # the F1 arrow stays on screen at least this long (the push itself lasts 0.1-0.3 s)
EVENT_SHOW_S = 6.0

# name: (seed, mode, f1/f2 eligible, frozen result.json or None, Chinese title). Filled from the frozen v1.5 test batch;
# None renders without comparison (preview only).
EPISODES = {
    "clean_848_PLATE": (848, "full", False, "out/v1.5/final_faultfree_810_849/full.json", "盘子 848 · 无故障"),
    "clean_812_VASE": (812, "full", False, "out/v1.5/final_faultfree_810_849/full.json", "花瓶 812 · 无故障"),
    "faults_803_VASE": (803, "full", True, "out/v1.5/final_faults_800_809/full.json", "花瓶 803 · F1 + F2"),
    "faults_801_PLATE": (801, "full", True, "out/v1.5/final_faults_800_809/full.json", "盘子 801 · F1 + F2"),
    "norec_801_PLATE": (801, "no-recovery", True, "out/v1.5/final_faults_800_809/no-recovery.json", "盘子 801 · 关闭恢复"),
    "noadm_801_PLATE": (801, "noadm", True, "out/v1.5/final_faults_800_809/noadm.json", "盘子 801 · 关闭导纳"),
    "fail_815_VASE": (815, "full", False, "out/v1.5/final_faultfree_810_849/full.json", "花瓶 815 · 失败案例"),
}

# Free cameras (lookat, azimuth, elevation, distance): display only, the model is not edited
CAMERAS = {"wide": "view",
           "front": ([0.30, 0.0, -0.02], 180.0, -35.0, 1.75),
           "cell": ([0.14, 0.0, -0.02], 150.0, -50.0, 1.15)}

STEPS = {
    "INIT": "初始化", "CLASSIFY": "识别品类", "STEP1_BOTTOM_CUSHION": "Step 1 · 放底部缓冲垫",
    "STEP2_SLIDE_TO_EDGE": "Step 2 · 把盘子推到桌边", "STEP2_PINCH": "Step 2 · 桌边夹取盘子",
    "STEP2_HANG": "Step 2 · 提起盘子", "STEP2_GRASP_VASE": "Step 2 · 抓取花瓶（另一只手侧抵）",
    "STEP3_INSERT_PLATE": "Step 3 · 盘子放入纸箱", "STEP3_INSERT_VASE": "Step 3 · 花瓶放入纸箱",
    "STEP4_TOP_CUSHION": "Step 4 · 放顶部缓冲垫", "STEP5_FLAPS": "Step 5 · 折叠盖板",
    "STEP6_PRESS_FOLLOW": "Step 6 · 压住盖板随线出站", "RECOVERY": "故障恢复", "DONE": "完成",
}
SIDE = {"left": "左", "right": "右"}
FAULT_EV, OK_EV = "fault", "ok"


def describe(name, kw):
    """(Chinese text, colour class) for an event, or None to leave it out of banners and subtitles."""
    side = SIDE.get(kw.get("side"), kw.get("side", ""))
    table = {
        "F1_collision": (lambda: f"F1 碰撞：{side}臂前臂受推 {np.linalg.norm(kw['force']):.0f} N，"
                                 f"持续 {kw['duration']:.2f} s", FAULT_EV),
        "F1_protective_stop": (lambda: f"{side}臂保护停机（关节锁定）", FAULT_EV),
        "station_protective_reset": (lambda: "工位 PLC 复位保护停机", OK_EV),
        "F2_link_lost": (lambda: f"F2 相机链路中断（{kw['duration']:.1f} s）", FAULT_EV),
        "F2_blackout_start": (lambda: "F2 相机无画面", FAULT_EV),
        "F2_blackout_end": (lambda: "相机链路恢复", OK_EV),
        "carton_at_station": (lambda: "纸箱到达装箱工位", None),
        "sealed": (lambda: "纸箱封合", OK_EV),
        "PAUSE": (lambda: "暂停：保护停机" if kw.get("reason") == "PROTECTIVE_STOP" else f"暂停：{kw.get('reason')}",
                  FAULT_EV),
        "RESUME": (lambda: "恢复运行", OK_EV),
        "WAIT_SENSOR": (lambda: "等待视觉画面", FAULT_EV),
        "sensor ready": (lambda: "视觉恢复，取得有效定位", OK_EV),
        "kind locked": (lambda: f"品类锁定：{'花瓶' if kw['kind'] == 'VASE' else '盘子'} → 纸箱 {kw['carton']}", None),
        "slide round": (lambda: f"推边第 {int(kw['n']) + 1} 轮", None),
        "plate at the edge": (lambda: f"盘子到达桌边（误差 {1000 * float(kw['edge_error']):.0f} mm）", None),
        "pinched": (lambda: "双指夹紧", None),
        "lifted": (lambda: "提起", None),
        "plate hanging": (lambda: "盘子悬空", None),
        "vase lifted": (lambda: f"花瓶提起（侧抵力 {kw['brace_N']} N）", None),
        "vase brace withdrawing": (lambda: "侧抵手撤离", None),
        "vase brace recontact started": (lambda: "侧抵手重新贴近", None),
        "vase brace contact restored": (lambda: "侧抵接触恢复", OK_EV),
        "touch-down": (lambda: f"触底放下（接触力 {kw['force']} N）", None),
        "protective recovery started": (lambda: f"{side}臂受撞，开始保护恢复", FAULT_EV),
        "protective stop reset": (lambda: "保护停机已复位", OK_EV),
        "recovery started": (lambda: "开始恢复：物品放回安全位置", FAULT_EV),
        "vase returning above flaps": (lambda: "花瓶回撤，越过盖板", None),
        "vase returned to table": (lambda: "花瓶放回桌面", None),
        "plate returned to table": (lambda: "盘子放回桌面", None),
        "fingertip slipped off the plate": (lambda: "指尖从盘子滑脱", FAULT_EV),
        "station_carton_return": (lambda: "纸箱退回预备位，给重抓腾出桌边空间", None),
        "carton returned for regrasp": (lambda: "纸箱已退回预备位", None),
        "station_carton_advance": (lambda: "纸箱送入装箱工位", None),
        "recovery location": (lambda: "视觉重新定位物品", None),
        "product regrasped": (lambda: f"重新抓取成功（第 {kw['attempt']} 次）", OK_EV),
        "recovery succeeded": (lambda: "恢复成功，继续装箱", OK_EV),
        "B top cushion alignment": (lambda: f"视觉复核瓶口，顶垫对准（偏差 {kw['residual_mm']} mm）", None),
        "minor folded": (lambda: f"{'左' if kw['side'] == 'left' else '右'}手短盖折好", None),
        "majors folded": (lambda: "长盖折好", None),
        "major seam ready": (lambda: "长盖合缝就位", None),
        "left seam released": (lambda: "左手交给压条", None),
        "right seam released": (lambda: "右手交给压条", None),
        "step6 complete": (lambda: "封箱出站", OK_EV),
        "task complete": (lambda: "任务完成", OK_EV),
        "task aborted": (lambda: f"任务中止：{kw.get('reason', kw.get('error', ''))}", FAULT_EV),
    }
    if name not in table:
        return None
    text, cls = table[name]
    try:
        return text(), cls
    except (KeyError, TypeError, ValueError):
        return name, cls


_FONTS = {}


def font(size):
    if size not in _FONTS:
        _FONTS[size] = ImageFont.truetype(FONT, size)
    return _FONTS[size]


def writer(path):
    return imageio.get_writer(path, fps=FPS, codec="libx264", quality=None, pixelformat="yuv420p",
                              macro_block_size=1, ffmpeg_params=["-crf", "19", "-preset", "veryfast",
                                                                 "-movflags", "+faststart"])


def make_recorder(meta, out_dir):
    from viz.recorder import RunRecorder

    class FootageRecorder(RunRecorder):
        def __init__(self, world, ctx, run_dir, video=True):
            super().__init__(world, ctx, run_dir, video=False)
            m = world.model
            m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
            self.fr = mujoco.Renderer(m, H, W)
            self.cams = {}
            for name, spec in CAMERAS.items():
                if isinstance(spec, str):
                    self.cams[name] = spec
                else:
                    cam = mujoco.MjvCamera()
                    cam.lookat[:], cam.azimuth, cam.elevation, cam.distance = spec
                    self.cams[name] = cam
            self.out_dir = out_dir
            self.writers = {f"{n}_{v}": writer(out_dir / f"{n}_{v}.mp4")
                            for n in CAMERAS for v in ("clean", "annot")}
            self.writers |= {f"percept_{v}": writer(out_dir / f"percept_{v}.mp4") for v in ("clean", "annot")}
            self.frame_k = 0
            self.percept = np.zeros((world.cfg["camera"]["height"], world.cfg["camera"]["width"], 3), np.uint8)
            self.percept_note, self.percept_note_t = "", -1e9
            self.n_fault_seen = 0
            self.g_hist, self.g_peak = [], 0.0
            self.weight = world.ep["mass"] * 9.81
            self.g_crack = world.cfg["crack"]["g_crack"]
            self.step_rows = []
            orig = world.sensors

            def sensors():                   # pass-through: record the frame perception receives, return it unchanged
                pkt = orig()
                if pkt.overhead is not None:
                    self.percept = pkt.overhead
                return pkt
            world.sensors = sensors

        # ---- per tick -------------------------------------------------------------------------------------------
        def on_tick(self, c):
            super().on_tick(c)
            w = self.w
            t = w.data.time
            g = w.item_force / self.weight
            self.g_peak = max(self.g_peak, g)
            self.g_hist.append((t, g))
            for ft, name, _ in w.faults.events[self.n_fault_seen:]:
                if name == "F2_drop":
                    self.percept_note, self.percept_note_t = "丢帧（整帧丢失）", ft
                elif name == "F2_loss":
                    self.percept_note, self.percept_note_t = "丢包（画面出现黑条）", ft
            self.n_fault_seen = len(w.faults.events)
            if not self.step_rows or self.step_rows[-1][1] != (c.step_name, c.state):
                self.step_rows.append((t, (c.step_name, c.state)))
            while t >= self.frame_k / FPS - 1e-9:
                self.write_frame(c)
                self.frame_k += 1

        def f1_arrow(self):
            """(start, end) of the F1 arrow in world coordinates while it should be shown, else None."""
            f = self.w.faults
            if f.f1_t0 is None or self.w.data.time - f.f1_t0 > max(F1_SHOW_S, f.f1_dur):
                return None
            d = self.w.data
            p = 0.5 * (d.xpos[self.w.forearm_bid[f.f1_side]] + d.body(f"{f.f1_side}/wrist_1_link").xpos)
            u = f.f1_force / np.linalg.norm(f.f1_force)
            return p - 0.35 * u, p - 0.06 * u

        def render(self, cam, arrow):
            self.fr.update_scene(self.w.data, camera=cam)
            clean = self.fr.render().copy()
            if arrow is None:
                return clean, clean
            scn = self.fr.scene
            if scn.ngeom < scn.maxgeom:
                geom = scn.geoms[scn.ngeom]
                mujoco.mjv_initGeom(geom, mujoco.mjtGeom.mjGEOM_ARROW, np.zeros(3), np.zeros(3), np.zeros(9),
                                    np.array([1.0, 0.1, 0.1, 1.0], np.float32))
                mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, 0.035, arrow[0], arrow[1])
                scn.ngeom += 1
            return clean, self.fr.render().copy()

        def write_frame(self, c):
            arrow = self.f1_arrow()
            overlay = self.overlay(c, arrow is not None)
            for name, cam in self.cams.items():
                clean, annot = self.render(cam, arrow)
                self.writers[f"{name}_clean"].append_data(clean)
                annot = self.compose(annot, overlay)
                if arrow is not None:
                    annot = self.draw_force(annot, arrow)
                self.writers[f"{name}_annot"].append_data(annot)
            self.writers["percept_clean"].append_data(self.percept_frame(raw=True))
            self.writers["percept_annot"].append_data(self.percept_frame(raw=False))

        # ---- overlays -------------------------------------------------------------------------------------------
        def link_down(self):
            return self.w.faults.blackout_active

        def percept_frame(self, raw):
            img = np.zeros_like(self.percept) if self.link_down() else self.percept
            if raw:
                return img
            im = Image.fromarray(img)
            d = ImageDraw.Draw(im)
            t = self.w.data.time
            d.rectangle((0, 0, im.width, 34), fill=(0, 0, 0))
            d.text((10, 5), f"感知相机实际收到的画面   t = {t:6.1f} s", font=font(20), fill=(230, 230, 230))
            if self.link_down():
                d.text((im.width // 2 - 150, im.height // 2 - 30), "F2 LINK LOST", font=font(44), fill=(255, 80, 80))
                d.text((im.width // 2 - 110, im.height // 2 + 24), "相机链路中断", font=font(30), fill=(255, 80, 80))
            elif t - self.percept_note_t < 0.5:
                d.rectangle((0, im.height - 40, im.width, im.height), fill=(120, 20, 20))
                d.text((10, im.height - 36), f"F2 {self.percept_note}", font=font(24), fill=(255, 220, 220))
            return np.asarray(im)

        def overlay(self, c, f1_on):
            """RGBA layer (H, W, 4) shared by the annotated camera tracks."""
            t = self.w.data.time
            im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
            d = ImageDraw.Draw(im)
            # status panel
            d.rounded_rectangle((24, 24, 980, 196), 14, fill=(10, 12, 16, 200))
            step = STEPS.get(c.step_name, c.step_name)
            if c.state == "WAIT_SENSOR":
                step += " · 等待视觉"
            d.text((44, 34), step, font=font(46), fill=(255, 205, 80))
            d.text((44, 98), f"{c.step_name}  [{c.state}]", font=font(22), fill=(150, 156, 168))
            d.text((44, 134), f"t = {t:6.1f} s    {meta['title']}", font=font(28), fill=(235, 235, 235))
            # alarm frame
            alarm = None
            if f1_on or c.paused == "PROTECTIVE_STOP":
                alarm = ((235, 50, 50), "保护停机" if c.paused == "PROTECTIVE_STOP" else "F1 碰撞")
            elif self.link_down() or c.state == "WAIT_SENSOR":
                alarm = ((245, 170, 30), "F2 相机中断" if self.link_down() else "等待视觉")
            elif c.state == "RECOVERY":
                alarm = ((80, 170, 255), "故障恢复中")
            if alarm:
                d.rectangle((0, 0, W - 1, H - 1), outline=alarm[0] + (255,), width=12)
                tw = d.textlength(alarm[1], font=font(40))
                d.rounded_rectangle((W // 2 - tw / 2 - 24, 30, W // 2 + tw / 2 + 24, 96), 12, fill=alarm[0] + (230,))
                d.text((W // 2 - tw / 2, 38), alarm[1], font=font(40), fill=(255, 255, 255))
            # recent events
            recent = [(et, describe(n, kw)) for et, n, kw in self.all_events() if 0 <= t - et < EVENT_SHOW_S]
            recent = [(et, dsc) for et, dsc in recent if dsc is not None][-4:]
            y = H - 60 - 52 * len(recent)
            for i, (et, (text, cls)) in enumerate(recent):
                col = {FAULT_EV: (255, 110, 110), OK_EV: (120, 230, 140)}.get(cls, (235, 235, 235))
                newest = i == len(recent) - 1
                f = font(34 if newest else 28)
                line = f"{et:6.1f} s  {text}"
                d.rounded_rectangle((24, y - 6, 48 + d.textlength(line, font=f), y + 44), 10, fill=(10, 12, 16, 190))
                d.text((36, y), line, font=f, fill=col)
                y += 52
            # percept picture-in-picture
            pip = Image.fromarray(self.percept_frame(raw=False)).resize((448, 336), Image.Resampling.BILINEAR)
            px, py = W - 448 - 24, 24
            d.rectangle((px - 4, py - 4, px + 452, py + 340), fill=(10, 12, 16, 255))
            im.paste(pip, (px, py))
            # item load chart
            self.draw_chart(d, W - 600 - 24, H - 260 - 24, 600, 260, t)
            return np.asarray(im)

        def all_events(self):
            ev = [(t, n, kw) for t, n, kw in self.w.faults.events if n not in ("F2_drop", "F2_loss")]
            return sorted(ev + list(self.ctx.events), key=lambda e: e[0])

        def draw_chart(self, d, x0, y0, cw, ch, t):
            d.rounded_rectangle((x0, y0, x0 + cw, y0 + ch), 12, fill=(10, 12, 16, 200))
            d.text((x0 + 16, y0 + 10), f"物品受力（单位：自重 g）  当前 {self.g_hist[-1][1]:.1f} g   峰值 {self.g_peak:.2f} g",
                   font=font(20), fill=(235, 235, 235))
            gx0, gy0, gx1, gy1 = x0 + 50, y0 + 44, x0 + cw - 16, y0 + ch - 30
            gmax, span = 9.0, 30.0

            def yv(g):
                return gy1 - (gy1 - gy0) * min(g, gmax) / gmax

            for g, col, lab in ((self.g_crack, (255, 80, 80), "7.0 g 破损线"), (5.5, (150, 150, 150), "5.5 g 余量")):
                yy = yv(g)
                for xx in range(gx0, gx1, 14):
                    d.line((xx, yy, min(xx + 7, gx1), yy), fill=col + (255,), width=2)
                d.text((gx1 - 130, yy - 24), lab, font=font(16), fill=col + (255,))
            for g in (0, 3, 6, 9):
                d.text((x0 + 14, yv(g) - 9), f"{g}", font=font(16), fill=(150, 156, 168))
            pts = [(gx1 - (gx1 - gx0) * (t - tt) / span, yv(g)) for tt, g in self.g_hist[-int(span / 0.02):]]
            if len(pts) > 1:
                d.line(pts, fill=(120, 200, 255, 255), width=3)
            d.text((gx0, gy1 + 6), f"-{span:.0f} s", font=font(16), fill=(150, 156, 168))
            d.text((gx1 - 30, gy1 + 6), "现在", font=font(16), fill=(150, 156, 168))

        def project(self, x):
            """Pixel (u, v) of world point x in the camera of the last update_scene (MuJoCo OpenGL frustum)."""
            cam = self.fr.scene.camera[0]
            fwd, up = np.asarray(cam.forward), np.asarray(cam.up)
            v = np.asarray(x) - np.asarray(cam.pos)
            z = v @ fwd
            xr, yu = v @ np.cross(fwd, up) * cam.frustum_near / z, v @ up * cam.frustum_near / z
            half_w = (cam.frustum_top - cam.frustum_bottom) / 2 * W / H      # frustum_width is only set by mjr_render
            u = (xr + half_w) / (2 * half_w) * W
            vv = (cam.frustum_top - yu) / (cam.frustum_top - cam.frustum_bottom) * H
            return u, vv

        def draw_force(self, frame, arrow):
            """F1 push drawn on top of the image (the 3D arrow is often hidden behind the other arm): a thick red
            arrow from 0.45 m out to the forearm, with the push magnitude."""
            f = self.w.faults
            u = f.f1_force / np.linalg.norm(f.f1_force)
            tip = arrow[1] + 0.06 * u
            (x0, y0), (x1, y1) = self.project(tip - 0.45 * u), self.project(tip)
            if not (60 < x1 < W - 60 and 60 < y1 < H - 60):   # forearm out of this camera's view
                return frame
            L = np.hypot(x1 - x0, y1 - y0)
            if L < 40:                                   # push nearly along the line of sight: keep a visible length
                x0, y0 = x1 - 120, y1 - 60
                L = np.hypot(x1 - x0, y1 - y0)
            ex, ey = (x1 - x0) / L, (y1 - y0) / L
            head = [(x1, y1), (x1 - 46 * ex + 24 * ey, y1 - 46 * ey - 24 * ex), (x1 - 46 * ex - 24 * ey, y1 - 46 * ey + 24 * ex)]
            im = Image.fromarray(frame)
            d = ImageDraw.Draw(im)
            red = (255, 40, 40)
            d.line((x0, y0, x1 - 40 * ex, y1 - 40 * ey), fill=(255, 255, 255), width=20)
            d.line((x0, y0, x1 - 40 * ex, y1 - 40 * ey), fill=red, width=12)
            d.polygon(head, fill=red, outline=(255, 255, 255), width=3)
            label = f"外力 {np.linalg.norm(f.f1_force):.0f} N"
            tw = d.textlength(label, font=font(34))
            lx, ly = x0 - tw / 2 - 12 * ex, y0 - 60 - 12 * ey
            d.rounded_rectangle((lx - 12, ly - 6, lx + tw + 12, ly + 46), 10, fill=(200, 30, 30))
            d.text((lx, ly), label, font=font(34), fill=(255, 255, 255))
            return np.asarray(im)

        @staticmethod
        def compose(frame, overlay):
            a = overlay[..., 3:4].astype(np.float32) / 255.0
            return (frame * (1 - a) + overlay[..., :3] * a).astype(np.uint8)

        # ---- end ------------------------------------------------------------------------------------------------
        def finish(self):
            super().finish()
            for _ in range(2 * FPS):              # 2 s hold on the final state
                self.write_frame(self.ctx)

        def close(self):
            super().close()
            for wr in self.writers.values():
                wr.close()
            self.fr.close()
            self.write_timeline()

        def write_timeline(self):
            end = self.w.data.time
            rows = []
            for t, n, kw in self.all_events():
                dsc = describe(n, kw)
                rows.append((t, n, dsc[0] if dsc else "", json.dumps(kw, ensure_ascii=False, default=str)))
            with open(self.out_dir / "events.csv", "w", newline="", encoding="utf-8-sig") as f:
                wr = csv.writer(f)
                wr.writerow(["sim_t_s", "event", "中文说明", "params"])
                wr.writerows((f"{t:.2f}", n, z, p) for t, n, z, p in rows)
            with open(self.out_dir / "steps.csv", "w", newline="", encoding="utf-8-sig") as f:
                wr = csv.writer(f)
                wr.writerow(["start_s", "end_s", "step_name", "state", "中文"])
                for i, (t, (step, state)) in enumerate(self.step_rows):
                    t1 = self.step_rows[i + 1][0] if i + 1 < len(self.step_rows) else end
                    wr.writerow([f"{t:.2f}", f"{t1:.2f}", step, state, STEPS.get(step, step)])
            cues = {}
            for t, _, z, _ in rows:
                if z:
                    cues.setdefault(round(t, 2), []).append(z)
            times = sorted(cues)
            with open(self.out_dir / "events.srt", "w", encoding="utf-8") as f:
                for i, t in enumerate(times):
                    t1 = min(t + 3.0, times[i + 1]) if i + 1 < len(times) else t + 3.0
                    t1 = max(t1, t + 0.8)
                    f.write(f"{i + 1}\n{srt_time(t)} --> {srt_time(t1)}\n{' / '.join(cues[t])}\n\n")

    return FootageRecorder


def srt_time(t):
    ms = int(round(t * 1000))
    return f"{ms // 3600000:02d}:{ms // 60000 % 60:02d}:{ms // 1000 % 60:02d},{ms % 1000:03d}"


def render_episode(name, max_sim):
    import viz.recorder
    from experiments.run_batch import run_one

    seed, mode, faults, ref, title = EPISODES[name]
    out_dir = OUT / name
    shutil.rmtree(out_dir, ignore_errors=True)
    shutil.rmtree(OUT / f"{name}_MISMATCH", ignore_errors=True)
    out_dir.mkdir(parents=True)
    viz.recorder.RunRecorder = make_recorder(dict(title=title), out_dir)
    with contextlib.redirect_stdout(io.StringIO()):
        r = run_one(seed, f1=faults, f2=faults, recovery=mode != "no-recovery",
                    ablate=None if mode in ("full", "no-recovery") else mode, out=out_dir / "run", video=False,
                    max_sim=max_sim if max_sim else 600.0)
    got = json.loads(json.dumps(r, default=float))
    if max_sim or ref is None:
        verdict = dict(verified=None, note="not compared (preview or no frozen reference)")
    else:
        want = json.loads((ROOT / ref).read_text())
        want = next(r for r in want if r["seed"] == seed) if isinstance(want, list) else want   # batch file: row of this seed
        # the post-freeze refactor (027679b) only dropped the redundant "majors folded" log line; nothing else may differ
        want["events"] = [e for e in want["events"] if e[1] != "majors folded"]
        diff = sorted(k for k in set(want) | set(got) if want.get(k) != got.get(k))
        verdict = dict(verified=not diff, differing_fields=diff, reference=str(ref))
    verdict.update(seed=seed, mode=mode, f1_f2=faults, success=got["success"], state=got["state"],
                   error=got["error"], sim_s=got["sim_s"], peak_g=got["score"].get("force", {}).get("peak_g"),
                   f1=got["f1"], f2=got["f2"])
    (out_dir / "verify.json").write_text(json.dumps(verdict, indent=2, ensure_ascii=False))
    if verdict["verified"] is False:
        out_dir.rename(OUT / f"{name}_MISMATCH")
    return name, verdict


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--only", nargs="*", choices=list(EPISODES), default=list(EPISODES))
    ap.add_argument("--workers", type=int, default=3)
    ap.add_argument("--max-sim", type=float, default=0.0, help="preview: stop after this many sim seconds")
    args = ap.parse_args()
    OUT.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(args.workers, mp_context=get_context("spawn")) as pool:
        jobs = [pool.submit(render_episode, n, args.max_sim) for n in args.only]
        for job in as_completed(jobs):
            name, v = job.result()
            print(name, json.dumps(v, ensure_ascii=False, default=str), flush=True)


if __name__ == "__main__":
    main()
