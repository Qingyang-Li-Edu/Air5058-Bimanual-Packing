"""Assemble the demo video from the multi-camera footage of frozen episodes (report/render_footage.py).

    PYTHONPATH=. python report/render_footage.py      # first: re-simulate and verify the episodes (out/v1.5/footage)
    python report/make_video.py                       # -> report/AIR5058_demo_video.mp4

Display only. Story: normal packing (PLATE, VASE) -> how the cell works -> why faults -> F2 and F1 with recovery ->
ablations -> results -> failure case. Footage frame k shows simulation time k/25 s, so clip times are simulation
times; cards and captions take their numbers from each episode's run_events.json / result.json.
"""
import json
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parent.parent
FOOTAGE = ROOT / "out/v1.5/footage"
OUT = ROOT / "report/AIR5058_demo_video.mp4"
SYSTEM_FIG = ROOT / "report/figs/fig_system.png"

W, H, PANEL = 1920, 900, 320
VID_W = W - PANEL                      # 1600 x 900: the 1920 x 1080 footage scaled by 5/6
FONT = "/System/Library/Fonts/STHeiti Medium.ttc"
BG, FG, ACC, DIM, RED, GRN = (18, 20, 26), (235, 235, 235), (255, 196, 64), (150, 155, 165), (255, 110, 110), \
    (120, 230, 140)
FPS = 25                               # footage and output
CAMERA = "wide_annot"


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
    return [np.asarray(im)] * int(seconds * FPS)


def card(lines, seconds):
    """lines: list of (text, size, colour), centred."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    y = (H - sum(s + 18 for _, s, _ in lines)) // 2
    for text, size, colour in lines:
        d.text(((W - d.textlength(text, font=font(size))) / 2, y), text, font=font(size), fill=colour)
        y += size + 18
    return hold(im, seconds)


def image_card(title, path, seconds, note=""):
    im = Image.new("RGB", (W, H), (255, 255, 255))
    d = ImageDraw.Draw(im)
    d.text((60, 40), title, font=font(44), fill=(30, 30, 30))
    fig = Image.open(path).convert("RGB")
    scale = min((W - 120) / fig.width, (H - 220) / fig.height)
    fig = fig.resize((int(fig.width * scale), int(fig.height * scale)), Image.LANCZOS)
    im.paste(fig, ((W - fig.width) // 2, 120))
    if note:
        d.text((60, H - 70), note, font=font(28), fill=(90, 90, 90))
    return hold(im, seconds)


def table_card(title, rows, seconds, note=()):
    """rows: (name, result, remark, colour of the result); first row is the header."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.text((80, 50), title, font=font(44), fill=ACC)
    y = 150
    for i, (name, result, remark, colour) in enumerate(rows):
        d.text((80, y), name, font=font(30), fill=ACC if i == 0 else FG)
        d.text((820, y), result, font=font(30), fill=ACC if i == 0 else colour)
        d.text((1080, y), remark, font=font(26), fill=DIM)
        y += 70
    for k, line in enumerate(note):
        d.text((80, y + 30 + 44 * k), line, font=font(28), fill=DIM)
    return hold(im, seconds)


def caption_panel(title, bullets, badge, live):
    panel = Image.new("RGB", (PANEL, H), BG)
    d = ImageDraw.Draw(panel)
    y = 36
    for line in wrap(d, title, font(30), PANEL - 40):
        d.text((20, y), line, font=font(30), fill=ACC)
        y += 42
    y += 14
    for bullet in bullets:
        for k, line in enumerate(wrap(d, bullet, font(23), PANEL - 52)):
            d.text((20, y), ("• " if k == 0 else "  ") + line, font=font(23), fill=FG)
            y += 33
        y += 10
    d.rounded_rectangle((20, H - 84, 20 + 16 * len(badge) + 34, H - 34), 10, fill=(50, 54, 66))
    d.text((36, H - 77), badge, font=font(28), fill=GRN if live else ACC)
    return np.asarray(panel)


def clip(name, t0, t1, speed, title, bullets):
    """Simulation time t0..t1 s of an episode's footage at `speed`x, with a caption panel on the right."""
    badge = "实时" if speed == 1 else f"{speed:g}× 倍速"
    pan = caption_panel(title, bullets, badge, speed == 1)
    reader = imageio.get_reader(FOOTAGE / name / f"{CAMERA}.mp4")
    i0, i1 = int(t0 * FPS), int(t1 * FPS)
    frames, acc = [], 0.0
    for i, fr in enumerate(reader):
        if i >= i1:
            break
        if i < i0:
            continue
        acc += 1.0 / speed
        if acc >= 1:
            big = np.concatenate([np.asarray(Image.fromarray(fr).resize((VID_W, H), Image.BILINEAR)), pan], axis=1)
            while acc >= 1:
                frames.append(big)
                acc -= 1
    reader.close()
    return frames


def episode(name):
    run = FOOTAGE / name / "run"
    ev = json.loads((run / "run_events.json").read_text())["events"]
    verify = json.loads((FOOTAGE / name / "verify.json").read_text())
    if verify["verified"] is not True:
        raise SystemExit(f"{name}: footage not verified against the frozen result ({verify})")
    return ev, json.loads((run / "result.json").read_text())


def first(ev, name, after=0.0):
    return next(t for t, n, _ in ev if n == name and t >= after)


def main():
    seq = card([("双臂易碎品装箱工位 v1.5", 64, FG),
                ("盘子 / 花瓶：识别 → 放底垫 → 抓取 → 入箱 → 放顶垫 → 折盖 → 压盖出站", 30, ACC), ("", 16, FG),
                ("2 × UR5e + Robotiq 2F-85 · MuJoCo · 状态机 + 碰撞约束 IK + 导纳力控 + RGB-D 感知", 28, DIM),
                ("所有画面均为冻结代码（freeze-v1.5）重放，结果与最终批次逐项一致", 28, DIM), ("", 16, FG),
                ("AIR 5058 期末项目", 30, FG)], 5)

    # ---- 1. normal packing -----------------------------------------------------------------------------------
    seq += card([("一、正常装箱", 56, ACC), ("", 10, FG),
                 ("无故障留出组的两个回合：盘子装 A 箱，花瓶装 B 箱", 30, FG),
                 ("物品位置、偏航、质心、品类每回合随机，每一步都由传感器决定", 28, DIM)], 4)
    ev, res = episode("clean_848_PLATE")
    hang = first(ev, "plate hanging")
    seq += clip("clean_848_PLATE", 0, hang, 10, "盘子 848 · Step 0–2", [
        "相机识别品类 → 叫 A 箱", "右臂放底部缓冲垫", "两手按住盘面推到桌沿", "夹住伸出的边，竖起"])
    seq += clip("clean_848_PLATE", hang, res["sim_s"] + 2, 14, "盘子 848 · Step 3–6", [
        "竖直插入底垫 U 形槽，触底后松手", "放顶垫", "两手先后折短盖，再同折大盖", "压住接缝随线出站、封箱"])
    ev, res = episode("clean_812_VASE")
    seq += clip("clean_812_VASE", 0, res["sim_s"] + 2, 12, "花瓶 812 · 完整流程", [
        "左手抓颈，右手侧抵瓶腹（偏心质心）", "箱口上方撤侧抵，竖直放入凹槽", "深度图测瓶口 → 顶垫对孔",
        "折盖、压盖出站"])

    # ---- 2. how it works -------------------------------------------------------------------------------------
    seq += image_card("二、系统如何工作", SYSTEM_FIG, 8,
                      "控制器只接收相机、编码器、腕部力传感器和 PLC 信号；仿真真值只用于评分和绘图。")

    # ---- 3. faults -------------------------------------------------------------------------------------------
    seq += card([("三、运行中的故障", 56, ACC), ("", 10, FG),
                 ("F1 前臂撞击：操作员补料时碰到机械臂，40–80 N → 保护停机", 30, RED),
                 ("F2 相机故障：GigE 丢包、丢帧，外加一次 1.5–3.5 s 链路中断", 30, RED), ("", 10, FG),
                 ("不处理：复位后物品可能已偏位；用坏帧定位会撞到物品", 28, DIM),
                 ("画面右上角是感知相机实际收到的图像；F1 时红色箭头标出外力", 28, DIM)], 7)
    ev, res = episode("faults_803_VASE")
    f1 = res["f1"][0]["t"]
    ready = first(ev, "sensor ready")
    seq += clip("faults_803_VASE", 0.5, ready + 2, 1, "F2：识别时相机断线", [
        "右上角：感知相机画面中断", "WAIT_SENSOR：双臂暂停", "画面恢复、重新估计后才锁定品类"])
    seq += clip("faults_803_VASE", ready + 2, f1 - 3, 10, "花瓶 803 · Step 1–3", ["放底垫、抓颈侧抵、提起"])
    seq += clip("faults_803_VASE", f1 - 3, f1 + 6, 1, "F1：右前臂受撞", [
        f"{np.linalg.norm(res['f1'][0]['force']):.0f} N 撞击 → 保护停机", "PLC 复位后同步设定点",
        "花瓶仍在手中，但不能确认是否偏位"])
    rg = first(ev, "product regrasped")
    seq += clip("faults_803_VASE", f1 + 6, rg + 3, 5, "恢复：放回、复核、重抓", [
        "竖直抬起越过盖板，放回原支撑点", "相机重新定位", "重新侧抵、抓颈"])
    seq += clip("faults_803_VASE", rg + 3, res["sim_s"] + 2, 14, "恢复后完成 Step 3–6", [
        "入箱后视觉复核座位", "顶垫、折盖、压盖出站"])

    ev, res = episode("faults_801_PLATE")
    f1 = res["f1"][0]["t"]
    w = first(ev, "WAIT_SENSOR")
    seq += clip("faults_801_PLATE", w - 1, w + 5, 1, "盘子 801 · F2：推边复测时断线", [
        "推完一轮，手离开视野后复测", "相机链路中断 → 暂停", "旧估计不再使用"])
    seq += clip("faults_801_PLATE", f1 - 1, f1 + 5, 1, "盘子 801 · F1：推边时受撞", [
        "保护停机 → PLC 复位", "盘子仍在桌面，原地继续推边"])
    seq += clip("faults_801_PLATE", f1 + 5, res["sim_s"] + 2, 16, "继续完成装箱", ["竖起后才叫纸箱进站", "插入、折盖、出站"])

    # ---- 4. ablations and results ----------------------------------------------------------------------------
    seq += card([("四、消融：同一组带故障种子 800–809，每次去掉一项能力", 40, ACC), ("", 10, FG),
                 ("关闭恢复：保护停机或断线超过 1 s 即中止", 30, FG),
                 ("关闭滤波：感知直接用单帧测量", 30, FG),
                 ("关闭导纳：只做位置控制，指尖不随接触力调整", 30, FG)], 6)
    ev, res = episode("norec_801_PLATE")
    seq += clip("norec_801_PLATE", res["sim_s"] - 5, res["sim_s"] + 1, 1, "关闭恢复", [
        "同一种子 801", "相机断线超过 1 s → 直接中止"])
    ev, res = episode("noadm_801_PLATE")
    slip = first(ev, "fingertip slipped off the plate")
    seq += clip("noadm_801_PLATE", slip - 8, slip + 3, 2, "关闭导纳", [
        "指尖法向不随接触力调整", "推边时手指从盘面滑脱", "多轮仍推不到桌沿 → 中止"])

    seq += table_card("最终结果（冻结后一次性运行）", [
        ("配置", "通过", "说明", FG),
        ("带故障 800–809 · 完整系统", "9/10", "唯一失败：804 推边峰值 7.06 g", GRN),
        ("带故障 800–809 · 关闭恢复", "0/10", "相机断线 1 s 即中止", RED),
        ("带故障 800–809 · 关闭滤波", "8/10", "与完整系统差 1 例，不显著", ACC),
        ("带故障 800–809 · 关闭导纳", "0/10", "推边手指滑脱 / 侧抵建立不了", RED),
        ("无故障 810–849 · 完整系统", "38/40", "811 接缝力超限；815 花瓶未立稳", GRN)], 10,
        note=["两组均无两臂相撞。10 次的 95% 区间很宽（9/10 下限约 60%），结论以消融的配对差距为主。"])

    # ---- 5. failure case --------------------------------------------------------------------------------------
    ev, res = episode("fail_815_VASE")
    seq += card([("五、失败案例", 56, RED), ("", 14, FG),
                 ("① 804：F1 后重新推边，接触峰值 7.06 g，超过 7.0 g 破损门限", 30, FG),
                 ("② 811：大盖接缝反力 13.1 N > 12 N，安全中止", 30, FG),
                 ("③ 815：花瓶放入后未立稳，RGB-D 找不到瓶口，安全中止", 30, FG)], 6)
    seq += clip("fail_815_VASE", 55, res["sim_s"] + 2, 2, "失败案例 ③：花瓶 815", [
        "侧抵在下放途中多次失去接触", "触底后花瓶倾斜", "顶垫前的瓶口检测失败 → 安全中止", "物品完好，但未装箱"])

    seq += card([("总结", 56, ACC), ("", 12, FG),
                 ("带故障 10 次：9/10 · 无故障 40 次：38/40", 36, GRN),
                 ("关闭恢复、关闭导纳均为 0/10 · 关闭滤波 8/10，差距不显著", 30, FG), ("", 10, FG),
                 ("开发集 0–99 带故障：96/100；冻结后不再调参", 28, DIM),
                 ("局限：推边与受撞冲击接近 7 g 门限；样本量小；纸箱为刚体铰链模型", 28, DIM)], 7)

    writer = imageio.get_writer(OUT, fps=FPS, codec="libx264", quality=None, macro_block_size=1,
                                ffmpeg_params=["-pix_fmt", "yuv420p", "-crf", "24", "-preset", "medium",
                                               "-movflags", "+faststart"])
    for fr in seq:
        writer.append_data(fr)
    writer.close()
    print("frames", len(seq), "duration s", round(len(seq) / FPS, 1))


if __name__ == "__main__":
    main()
