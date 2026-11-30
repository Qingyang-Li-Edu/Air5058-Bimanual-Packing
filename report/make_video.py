"""Assemble the demo video from the recorded HUD runs (out/*/run.mp4) with title / result cards and captions.

    python report/make_video.py            # -> out/final_video.mp4

Display only; nothing here feeds the controller.
"""
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, PANEL = 1280, 720, 320
VID_W = W - PANEL                      # 960 x 720 = 640x480 scaled by 1.5
FONT = "/System/Library/Fonts/STHeiti Medium.ttc"
BG, FG, ACC, DIM, RED, GRN = (18, 20, 26), (235, 235, 235), (255, 196, 64), (150, 155, 165), (255, 110, 110), (120, 230, 140)
OUT_FPS = 25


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
    """lines: list of (text, size, colour), centred. Returns the frames of one static card."""
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    y = (H - sum(s + 14 for _, s, _ in lines)) // 2
    for text, size, colour in lines:
        d.text(((W - d.textlength(text, font=font(size))) / 2, y), text, font=font(size), fill=colour)
        y += size + 14
    return hold(im, seconds)


def abort_card(reason, note):
    return card([("TaskAbort", 40, RED), (reason, 30, FG), (note, 24, DIM)], 3)


def table_card(title, rows, seconds, note=()):
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.text((60, 36), title, font=font(34), fill=ACC)
    y = 110
    for i, (name, result, remark) in enumerate(rows):
        colour = ACC if i == 0 else FG
        if result.startswith(("10/10", "39")):
            colour_result = GRN
        elif result.startswith(("0/", "5/", "7/", "8/")):
            colour_result = RED
        else:
            colour_result = colour
        d.text((60, y), name, font=font(24), fill=colour)
        d.text((700, y), result, font=font(24), fill=colour_result)
        d.text((860, y), remark, font=font(20), fill=DIM)
        y += 52 if i == 0 else 56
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


def clip(path, v0, v1, speed, title, bullets, tag=None):
    """Frames of path[v0:v1] seconds at `speed`x, 640x480 scaled into the left area, caption in the right panel."""
    pan = caption_panel(title, bullets, tag or (f"{speed:g}× 倍速" if speed != 1 else "实时"), speed == 1)
    reader = imageio.get_reader(path)
    src_fps = reader.get_meta_data()["fps"]
    i0, i1 = int(v0 * src_fps), int(v1 * src_fps)
    step = max(1, round(speed))
    frames = []
    for i, fr in enumerate(reader):
        if i >= i1:
            break
        if i >= i0 and (i - i0) % step == 0:
            big = np.asarray(Image.fromarray(fr).resize((VID_W, H), Image.BILINEAR))
            out = np.concatenate([big, pan], axis=1)
            frames += [out, out]                       # 12.5 fps source -> 25 fps output
    reader.close()
    return frames


def main():
    seq = card([("双臂包装工位", 64, FG), ("平板商品装箱:滑到桌沿 → 悬挂夹取并扫码 → 倾斜入箱", 28, ACC),
                ("→ 填充垫 → 折箱盖 → 推送封箱", 28, ACC), ("", 20, FG),
                ("2 × UR5e + Robotiq 2F-85 · MuJoCo 4.0.1 · Python 3.13", 24, DIM),
                ("基于模型的方法:状态机 + 微分逆运动学 + 导纳力控", 24, DIM), ("", 20, FG),
                ("AIR 5058 期末项目", 26, FG)], 5)
    seq += card([("任务:6 个运动步骤,5 步双臂协同", 38, ACC), ("", 12, FG),
                 ("1  顶面按压拖动,把商品滑到桌沿(非抓取)", 26, FG),
                 ("2  边缘夹取 + 悬挂抬起 + 扫码(决定用哪个纸箱)", 26, FG),
                 ("3  悬挂搬运 + 倾斜入箱,F/T 触底确认", 26, FG),
                 ("4  放填充垫(单臂)", 26, FG),
                 ("5  折箱盖:小盖对扫,大盖各折一片,一手保持压力", 26, FG),
                 ("6  压住接缝 + 同步推送到封箱机", 26, FG), ("", 12, FG),
                 ("随机初始:商品位置/偏航 · 尺寸/配重/SKU 朝向", 24, GRN),
                 ("运行期故障:F1 夹爪失效 3–4.5 s · F2 相机丢帧/抖动/误读/黑屏", 24, RED)], 9)

    seq += clip("out/demo_clean_300/run.mp4", 0, 200, 4, "演示 1:无故障", [
        "种子 300,商品 S/M 随机,位置随机",
        "步骤 1–6 全自动,约 3 分半仿真时间",
        "画面左上 HUD:Current Step 和 Uncertainty Triggered"])

    demo = "out/demo_402/run.mp4"
    seq += clip(demo, 0, 38, 4, "演示 2:F1 + F2 全开", [
        "种子 402,相机持续丢帧/抖动/误读(HUD 红字)",
        "滤波 + 门控 + 投票把坏帧挡在状态估计之外"])
    seq += clip(demo, 38, 62, 1, "F1 夹爪失效", [
        "两个夹爪同时断供 3.6 s,商品在倾斜入箱时掉落",
        "监视器检测到夹爪间隙异常 → RECOVERY",
        "张爪 → 等驱动应答 → 上抬 → 回待命位 → 观察"], tag="实时")
    seq += clip(demo, 62, 84, 2, "恢复:纸箱内整平", [
        "判断商品在纸箱内 → SETTLE",
        "视觉检查是否平躺,必要时推倒,两点按压整平"])
    seq += clip(demo, 84, 200, 5, "继续完成步骤 4–6", [
        "放填充垫 → 折箱盖 → 推送封箱",
        "封箱成功,总时长 208.1 s"])

    seq += table_card("定量结果(种子 400–409,同一份最终代码)", [
        ("配置", "成功", "说明"),
        ("完整系统,R1+R2+F1+F2", "10/10", "8 次纸箱内恢复,2 次桌面重抓"),
        ("关闭故障恢复", "8/10", "F1 掉在桌面后夹空"),
        ("关闭力控制(导纳)", "0/10", "9 次折盖卡死"),
        ("强 F2,有滤波/门控/投票", "10/10", ""),
        ("强 F2,无滤波/门控/投票", "7/10", "SKU 无法确定 ×2,未封箱 ×1"),
        ("F2 持续损坏", "5/10", "按设计安全停机"),
        ("无故障 40 次(种子 300–339)", "39/40", "唯一失败:大盖弹起偶发")],
        10, note=["样本只有 10 次:10/10 的 95% 区间下限约 72%;消融差距统计上偏弱。"])

    seq += card([("失败案例", 52, RED), ("", 14, FG), ("故意制造极端故障,看任务如何失败、为什么失败", 26, FG),
                 ("① 商品掉进井里    ② 相机长时间掉线    ③ F1 超过重试上限", 24, DIM)], 4)
    seq += clip("out/fail_well/run.mp4", 0, 41, 1.5, "失败案例 1:商品掉井", [
        "F1 在商品悬在桌沿外、井上方时触发(强制 --f1-anywhere)",
        "井底没有可夹的边 → 本工位无法恢复",
        "46 s 观察确认后 TaskAbort"], tag="1.5× 倍速")
    seq += abort_card("item lost in the well between the cartons", "(井底没有可夹的边,本工位无法恢复 · 46.1 s)")
    seq += clip("out/fail_blackout/run.mp4", 0, 21, 1, "失败案例 2:相机黑屏 56 s", [
        "步骤 1 期间相机整段掉线",
        "1 s 无帧 → WAIT_SENSOR 暂停双臂",
        "20 s 仍无帧 → TaskAbort(短黑屏 3 s 则恢复继续)"])
    seq += abort_card("camera down for more than 20 s", "(25.0 s;3 s 短黑屏的对照:7.0 s 恢复并封箱成功)")
    seq += clip("out/fail_retry_cap/run.mp4", 0, 126, 3, "失败案例 3:重试上限", [
        "F1 每次抓取都再触发",
        "桌沿连续掉落 4 次,前 3 次回步骤 1 重抓",
        "第 4 次超过 MAX_REGRASP=3 → TaskAbort",
        "真实中应报警,检修夹爪供电"])
    seq += abort_card("item dropped on the table more than 3 times", "(144.3 s · 4 次掉落,3 次重抓)")

    seq += card([("总结", 48, ACC), ("", 12, FG),
                 ("连续 10 次试验(随机 + 故障全开):10/10", 30, GRN),
                 ("无故障 40 次:39/40", 30, GRN), ("", 10, FG),
                 ("恢复逻辑 +20 个百分点 · 力控制决定性 · 滤波在强 F2 下有收益", 24, FG), ("", 10, FG),
                 ("已知局限:Step 6 大盖弹起约 2.5% 偶发;样本量小;仅测 macOS + Linux 容器", 22, DIM), ("", 10, FG),
                 ("代码 / 日志 / 报告:见项目 README 与 report/", 22, DIM)], 8)

    writer = imageio.get_writer("out/final_video.mp4", fps=OUT_FPS, codec="libx264", quality=7,
                                ffmpeg_params=["-pix_fmt", "yuv420p"])
    for fr in seq:
        writer.append_data(fr)
    writer.close()
    print("frames", len(seq), "duration s", round(len(seq) / OUT_FPS, 1))


if __name__ == "__main__":
    main()
