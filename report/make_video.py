"""Assemble the v1.5 demo video from the frozen final-batch HUD recordings (out/v1.5/final_*/<mode>/seed_*/run.mp4).

    python report/make_video.py            # -> report/AIR5058_demo_video.mp4

Display only: cards, captions and clip timing are read from each episode's run_events.json / result.json; nothing here
feeds the controller. The HUD recordings play in real time (12.5 fps, one frame per 80 ms of simulation time).
"""
import json
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
FAULTS = ROOT / "out/v1.5/final_faults_800_809"
CLEAN = ROOT / "out/v1.5/final_faultfree_810_849"
OUT = ROOT / "report/AIR5058_demo_video.mp4"

W, H, PANEL = 1280, 720, 320
VID_W = W - PANEL                      # 960 x 720 = 640x480 scaled by 1.5
FONT = "/System/Library/Fonts/STHeiti Medium.ttc"
BG, FG, ACC, DIM, RED, GRN = (18, 20, 26), (235, 235, 235), (255, 196, 64), (150, 155, 165), (255, 110, 110), \
    (120, 230, 140)
OUT_FPS = 25
SRC_FPS = 12.5


def font(size):
    return ImageFont.truetype(FONT, size)


def wrap(draw, text, fnt, width):
    lines, cur = [], ""
    for ch in text:
        if draw.textlength(cur + ch, font=fnt) > width:
            lines.append(cur)
            cur = ch
        else:
            cur += ch
    return lines + [cur]


def hold(im, seconds):
    return [np.asarray(im)] * int(seconds * OUT_FPS)


def card(lines, seconds):
    """lines: list of (text, size, colour), centred vertically and horizontally."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    y = (H - sum(s + 14 for _, s, _ in lines)) // 2
    for text, size, colour in lines:
        d.text(((W - d.textlength(text, font=font(size))) / 2, y), text, font=font(size), fill=colour)
        y += size + 14
    return hold(im, seconds)


def table_card(title, rows, seconds, note=()):
    """rows: (name, result, remark, colour of the result)."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.text((60, 36), title, font=font(34), fill=ACC)
    y = 110
    for i, (name, result, remark, colour) in enumerate(rows):
        d.text((60, y), name, font=font(24), fill=ACC if i == 0 else FG)
        d.text((560, y), result, font=font(24), fill=ACC if i == 0 else colour)
        d.text((800, y), remark, font=font(20), fill=DIM)
        y += 54
    for k, line in enumerate(note):
        d.text((60, y + 20 + 34 * k), line, font=font(22), fill=DIM)
    return hold(im, seconds)


def caption_panel(title, bullets, badge, live):
    panel = Image.new("RGB", (PANEL, H), BG)
    d = ImageDraw.Draw(panel)
    y = 28
    for line in wrap(d, title, font(26), PANEL - 40):
        d.text((20, y), line, font=font(26), fill=ACC)
        y += 36
    y += 10
    for bullet in bullets:
        for k, line in enumerate(wrap(d, bullet, font(20), PANEL - 52)):
            d.text((20, y), ("• " if k == 0 else "  ") + line, font=font(20), fill=FG)
            y += 28
        y += 8
    d.rounded_rectangle((20, H - 70, 20 + 14 * len(badge) + 28, H - 28), 8, fill=(50, 54, 66))
    d.text((34, H - 64), badge, font=font(24), fill=GRN if live else ACC)
    return np.asarray(panel)


def clip(path, t0, t1, speed, title, bullets):
    """Simulation time t0..t1 s of a HUD recording at `speed`x, with a caption panel on the right."""
    badge = "实时" if speed == 1 else f"{speed:g}× 倍速"
    pan = caption_panel(title, bullets, badge, speed == 1)
    reader = imageio.get_reader(path)
    i0, i1 = int(t0 * SRC_FPS), int(t1 * SRC_FPS)
    # source 12.5 fps -> output 25 fps: real time repeats every frame twice, 2x shows each once, 4x every 2nd frame
    reps = 2 / speed
    frames, acc = [], 0.0
    for i, fr in enumerate(reader):
        if i >= i1:
            break
        if i < i0:
            continue
        acc += reps
        if acc >= 1:
            big = np.concatenate([np.asarray(Image.fromarray(fr).resize((VID_W, H), Image.BILINEAR)), pan], axis=1)
            while acc >= 1:
                frames.append(big)
                acc -= 1
    reader.close()
    return frames


def episode(root, mode, seed):
    d = root / mode / f"seed_{seed}"
    ev = json.loads((d / "run_events.json").read_text())
    ev = ev if isinstance(ev, list) else ev["events"]
    return d / "run.mp4", ev, json.loads((d / "result.json").read_text())


def first(ev, name, after=0.0):
    return next(t for t, n, _ in ev if n == name and t >= after)


def main():
    seq = card([("双臂易碎品装箱工位 v1.5", 60, FG),
                ("盘子 / 花瓶：识别 → 放底垫 → 抓取 → 入箱 → 放顶垫 → 折盖 → 压盖出站", 26, ACC), ("", 16, FG),
                ("2 × UR5e + Robotiq 2F-85 · MuJoCo 4.0.1 · Python 3.13", 24, DIM),
                ("基于模型：状态机 + 碰撞约束微分 IK + 导纳力控 + RGB-D 感知", 24, DIM), ("", 16, FG),
                ("AIR 5058 期末项目", 26, FG)], 5)
    seq += card([("任务：6 个运动步骤，其中 5 步双臂协同", 36, ACC), ("", 10, FG),
                 ("1  放底部缓冲垫（右臂，预工位）", 25, FG),
                 ("2  盘子：双手推到桌沿后夹边竖起；花瓶：一手抓颈、一手侧抵", 25, FG),
                 ("3  竖直放入纸箱，F/T 触底确认", 25, FG),
                 ("4  放顶部缓冲垫，按 RGB-D 测得的瓶口位置对位", 25, FG),
                 ("5  折盖：开箱机预折到 110°，盖板只由两只手移动", 25, FG),
                 ("6  两手压住接缝随线前进，交给压条与封箱机", 25, FG), ("", 10, FG),
                 ("随机初始：物品位姿 / 偏心质心 / 品类", 23, GRN),
                 ("运行故障：F1 前臂撞击 40–80 N → 保护停机；F2 相机丢包 + 1.5–3.5 s 断线", 23, RED)], 9)

    path, ev, res = episode(FAULTS, "full", 803)
    f1 = res["f1"][0]["t"]
    seq += clip(path, 0, 12, 2, "演示 1：花瓶，F1 + F2 全开", [
        "种子 803（最终带故障组）", "开局相机链路中断：WAIT_SENSOR，双臂暂停", "画面恢复并重新估计后才识别品类"])
    seq += clip(path, 12, f1 - 2, 6, "Step 1–2", ["右臂放底垫", "左手抓颈，右手侧抵瓶腹"])
    seq += clip(path, f1 - 2, f1 + 12, 1, "F1：右前臂受撞", [
        f"{np.linalg.norm(res['f1'][0]['force']):.0f} N 撞击 → 保护停机", "PLC 复位后同步设定点",
        "花瓶仍在手中：放回桌面、重新定位"])
    rg = first(ev, "product regrasped")
    seq += clip(path, f1 + 12, rg + 3, 4, "恢复：重抓", ["视觉复核花瓶直立在桌面", "重新侧抵、抓颈"])
    seq += clip(path, rg + 3, res["sim_s"], 6, "Step 3–6", [
        "竖直放入底垫凹槽", "顶垫按瓶口位置对位", "两手依次折短盖，再同折大盖", "压盖随线出站、封箱"])

    path, ev, res = episode(FAULTS, "full", 801)
    f1 = res["f1"][0]["t"]
    w = first(ev, "WAIT_SENSOR")
    seq += clip(path, 0, w - 1, 8, "演示 2：盘子，F1 + F2 全开", ["种子 801", "双手按压盘面，分轮推到桌沿"])
    seq += clip(path, w - 1, w + 6, 1, "F2：复测时相机断线", ["推边复测中链路中断", "等待新画面，旧估计不再使用"])
    seq += clip(path, w + 6, f1 - 1, 8, "继续推边", ["每轮推完由相机复核盘子位置"])
    seq += clip(path, f1 - 1, f1 + 5, 1, "F1：推边时受撞", ["保护停机 → PLC 复位", "盘子仍在桌面，原地继续推边"])
    seq += clip(path, f1 + 5, res["sim_s"], 8, "Step 2–6", ["竖起盘子后才叫纸箱进站", "竖直插入 U 形槽", "折盖、压盖出站"])

    seq += table_card("最终结果（冻结 freeze-v1.5 后一次性运行）", [
        ("配置（800–809，F1+F2 每回合触发）", "通过", "说明", FG),
        ("完整系统", "9/10", "唯一失败：804 推边峰值 7.06 g", GRN),
        ("关闭恢复", "0/10", "相机断线 1 s 即中止", RED),
        ("关闭滤波", "8/10", "801 受撞时 7.49 g；804 恢复复核失败", ACC),
        ("关闭导纳", "0/10", "推边手指滑脱 / 侧抵建立不了", RED),
        ("无故障留出 810–849", "38/40", "811 接缝力超限；815 花瓶未立稳", GRN)], 10,
        note=["10 次的 95% 区间很宽（9/10 下限约 60%），结论以消融的配对差距为主。"])

    path, ev, res = episode(FAULTS, "no-recovery", 801)
    seq += clip(path, res["sim_s"] - 4, res["sim_s"], 1, "消融：关闭恢复", ["同一种子 801", "相机断线超过 1 s → 直接中止"])
    path, ev, res = episode(FAULTS, "noadm", 801)
    slip = first(ev, "fingertip slipped off the plate")
    seq += clip(path, slip - 6, slip + 4, 1, "消融：关闭导纳", [
        "指尖法向不再随接触力调整", "推边时手指从盘面滑脱", "多轮仍推不到桌沿 → 中止"])

    seq += card([("失败案例", 52, RED), ("", 14, FG),
                 ("① 804：F1 后重新推边，接触峰值 7.06 g，超过 7.0 g 破损门限", 24, FG),
                 ("② 811：大盖接缝反力 13.1 N > 12 N，安全中止", 24, FG),
                 ("③ 815：花瓶放入后未立稳，RGB-D 找不到瓶口，安全中止", 24, FG)], 6)
    clip815 = ROOT / "out/v1.5/failure_video_815/run.mp4"
    if clip815.exists():
        seq += clip(clip815, 55, 93.4, 2, "失败案例 ③：VASE 815", [
            "侧抵在下放途中多次失去接触", "触底后花瓶倾斜", "顶垫前的瓶口检测失败 → TaskAbort",
            "物品完好，但未装箱"])

    seq += card([("总结", 48, ACC), ("", 12, FG),
                 ("带故障 10 次：9/10 · 无故障 40 次：38/40", 30, GRN),
                 ("关闭恢复、关闭导纳均为 0/10 · 关闭滤波 8/10，差距不显著", 24, FG), ("", 10, FG),
                 ("开发集 0–99 带故障：96/100；冻结后不再调参", 22, DIM),
                 ("局限：推边与受撞冲击接近 7 g 门限；样本量小；纸箱为刚体铰链模型", 22, DIM)], 7)

    writer = imageio.get_writer(OUT, fps=OUT_FPS, codec="libx264", quality=7, ffmpeg_params=["-pix_fmt", "yuv420p"])
    for fr in seq:
        writer.append_data(fr)
    writer.close()
    print("frames", len(seq), "duration s", round(len(seq) / OUT_FPS, 1))


if __name__ == "__main__":
    main()
