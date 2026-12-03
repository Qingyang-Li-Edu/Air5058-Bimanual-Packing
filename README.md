# AIR 5058 双臂易碎品装箱单元

两台 UR5e（各配 Robotiq 2F-85 夹爪）在 MuJoCo 中把**釉面盘子**或**陶瓷花瓶**装入带缓冲垫的纸箱，折好顶盖后交给封箱机。运行中会随机遇到**前臂撞击（F1）**和**相机丢包、断线（F2）**，控制器只靠相机、编码器、腕部力传感器和 PLC 信号完成任务并从故障中恢复。

## 演示视频

| 花瓶：前臂受撞后放回、重新定位、重抓 | 盘子：双手推到桌沿、夹边、竖起 |
|---|---|
| [![VASE 803 F1 恢复](media/vase803_f1_recovery_preview.gif)](media/vase803_f1_recovery.mp4) | [![PLATE 801 推边夹取](media/plate801_slide_pinch_preview.gif)](media/plate801_slide_pinch.mp4) |
| 种子 803，仿真 50–98 s，8 倍速 | 种子 801，仿真 105–146 s，6 倍速 |
| **花瓶：两手折盖、压住接缝随线出站** | **消融·关闭导纳：推边时手指从盘面滑脱** |
| [![VASE 803 折盖压盖](media/vase803_fold_press_preview.gif)](media/vase803_fold_press.mp4) | [![PLATE 801 关闭导纳](media/plate801_noadm_slip_preview.gif)](media/plate801_noadm_slip.mp4) |
| 种子 803，仿真 160–243 s，12 倍速 | 种子 801 `--ablate noadm`，仿真 44–56 s，2 倍速 |

**[完整演示视频（176 s，带中文解说）](report/AIR5058_demo_video.mp4)** · **[最终报告 PDF](report/AIR5058_final_report.pdf)**

所有片段都剪自冻结后的最终带故障批次录像，画面左上角的 HUD 显示当前步骤和正在触发的故障。

## 结果

代码冻结在标签 `freeze-v1.5` 后，种子 800–849 只运行一次，之后不再修改代码或参数。

| 组别 | 盘子 | 花瓶 | 合计 |
|---|---|---|---|
| 带故障 800–809（每回合 F1 + F2）· 完整系统 | 6/7 | 3/3 | **9/10** |
| 同上 · 关闭恢复 `--no-recovery` | 0/7 | 0/3 | 0/10 |
| 同上 · 关闭滤波 `--ablate nofilter` | 5/7 | 3/3 | 8/10 |
| 同上 · 关闭导纳 `--ablate noadm` | 0/7 | 0/3 | 0/10 |
| 无故障留出 810–849 · 完整系统 | 22/23 | 16/17 | **38/40** |

- 带故障组发生了 10 次保护停机和 6 次物理重抓，17 次恢复尝试全部成功；两组都没有出现两臂相撞。
- 3 个失败回合：804 恢复后重新推边，冲击 7.06 g，略超 7.0 g 破损门限；811 大盖接缝力超限，安全中止；815 花瓶未立稳，安全中止。分析见[报告第 8 节](report/report.md#8-失败案例)。
- 关闭滤波只少 1 例，在 10 个种子上不显著。

## 任务流程

| 步骤 | 内容 | 执行臂 |
|---|---|---|
| 0 | 入料带停止，相机识别品类：盘子装 A 箱，花瓶装 B 箱 | — |
| 1 | 空箱停在预工位，放底部缓冲垫 | 右臂 |
| 2 | 盘子：两手按住推到桌沿，夹住伸出的边竖起；花瓶：一手抓颈，一手侧抵瓶腹 | 双臂 |
| 3 | 竖直放入底垫插槽，力传感器检测到触底后松手 | 双臂 |
| 4 | 放顶部缓冲垫；花瓶按深度图测得的瓶口位置对孔 | 左臂 |
| 5 | 两手先后各折一片短盖，再同时折两片大盖 | 双臂 |
| 6 | 两手压住接缝随线前进，交给压条和封箱机 | 双臂 |

**成功判据**：箱型正确，两片缓冲垫和物品都就位，物品完整（10 ms 平滑接触力折算的冲击小于 7.0 g），纸箱封合并到达出口。

## 系统如何工作

```mermaid
flowchart LR
    subgraph ENV["仿真环境 sim/"]
        W["MuJoCo 世界<br/>传送带 · PLC · 纸箱折痕"]
        F["故障注入<br/>F1 撞击 · F2 丢包/断线"]
    end
    subgraph CTRL["控制器（不读真值）"]
        P["感知 perception/<br/>位姿 · 品类 · 深度复核"]
        S["状态机与技能 fsm/<br/>六个步骤 · 监测 · 恢复"]
        C["运动与力控制 control/<br/>碰撞约束 IK · 导纳"]
    end
    W -- "RGB-D · 编码器 · 腕部 F/T · PLC 状态" --> P
    W -- "编码器 · F/T · PLC 状态" --> S
    P --> S --> C
    C -- "关节与夹爪目标 · 工位请求" --> W
    F --> W
    W -. "仿真真值（仅评分与绘图）" .-> E["eval/ · viz/"]
```

- **感知**：俯视相机识别物品位姿和品类，滤掉丢包坏帧；断线超过 1 s 时双臂暂停，取得新画面才继续。
- **规划与控制**：IK 带两臂之间的碰撞约束，每拍还检查指令间隙；推边、侧抵、折盖、压盖都用导纳控制，接触力大时指尖自动退让。
- **恢复**：保护停机后等 PLC 复位，再按被打断的步骤决定原地继续、放回重抓、视觉复核或安全中止。

各模块的详细说明：[sim/](sim/README.md) · [perception/](perception/README.md) · [control/](control/README.md) · [fsm/](fsm/README.md)

## 快速运行

需要 Python 3.13，在 macOS arm64 上测试。

```bash
conda create -n air5058 python=3.13 pip -y && conda activate air5058
python -m pip install -r requirements.txt

# 一个带 F1 + F2 的完整回合（约 2.5 分钟，输出到 out/v1.5/demo）
python main.py --seed 0 --f1 --f2 --out out/v1.5/demo

# 同一回合关闭恢复 / 关闭导纳 / 关闭滤波
python main.py --seed 0 --f1 --f2 --no-recovery --out out/v1.5/demo_norec
python main.py --seed 0 --f1 --f2 --ablate noadm --out out/v1.5/demo_noadm
python main.py --seed 0 --f1 --f2 --ablate nofilter --out out/v1.5/demo_nofilter

# 只跑仿真不录像（更快）
python main.py --seed 0 --f1 --f2 --no-video

# 检查与测试
ruff check . && python -m pytest tests -q
```

无显示器的 Linux 需要安装 `libosmesa6 libegl1 libgl1`，并设置 `MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa`。

**复现最终结果**（6 进程，80 个回合约 40 分钟）：

```bash
python experiments/run_batch.py --start 800 --n 10 --compare --video --workers 6 --out out/v1.5/final_faults_800_809
python experiments/run_batch.py --start 810 --n 40 --no-f1 --no-f2 --workers 6 --out out/v1.5/final_faultfree_810_849
```

**重新生成报告和视频**：`python report/build_pdf.py`（优先用本机 Chrome 渲染）、`python report/make_video.py`（需要上面带 `--video` 的批次）。

## 运行输出

每个回合在 `--out` 目录下写出：

| 文件 | 内容 |
|---|---|
| `run.mp4` | 带 HUD 的实时录像（12.5 fps，视频时间 = 仿真时间） |
| `result.json` | 是否成功、终止状态与原因、仿真时长、评分明细、峰值冲击、故障与恢复计数 |
| `run_events.json` | 控制器事件、故障事件和本回合的随机参数 |
| `run.npz` | 逐拍数据：末端位置、跟踪误差、物品估计误差、腕部力、夹爪开度、物品接触力 |
| `fig_errors.png` · `fig_traj3d.png` · `fig_keyframes.png` | 误差曲线、末端 3D 轨迹、关键帧拼图 |

批量运行另外写出每种配置的 `<mode>.json` 和汇总 `summary.json`；用 `--compare` 时还会画配对消融图。

## 代码目录

```text
Final Project/
├── main.py              # 单回合入口：python main.py --seed N [--f1 --f2 --no-recovery --ablate ...]
├── config.yaml          # 工位几何、物品、纸箱、相机、故障参数
├── sim/                 # 仿真环境：场景、PLC、故障模型（环境侧）
├── perception/          # 感知：位姿、品类、深度复核（控制器侧）
├── control/             # IK、导纳、轨迹、运动原语（控制器侧）
├── fsm/                 # 六个步骤的技能、任务状态机、故障恢复（控制器侧）
├── eval/                # 唯一读取仿真真值的模块：成功判据与评分
├── viz/                 # HUD 录像与绘图（只用于显示）
├── experiments/         # 批量试验 run_batch.py，破损与故障标定脚本
├── tests/               # pytest 测试
├── report/              # 报告 report.md / PDF、演示视频与生成脚本、报告插图
├── media/               # README 中的演示片段（GIF 预览 + MP4）
├── assets/              # UR5e 与 Robotiq 2F-85 模型及许可证
└── out/                 # 运行输出（不提交；仅保留两组最终 summary.json 和标定日志）
```

`perception/`、`control/`、`fsm/` 只接收传感器数据包，不导入 `eval/`，也不读 MuJoCo 数据，由 `tests/test_isolation.py` 检查。

## 局限

- 纸箱是刚体板加铰链折痕模型，折痕参数是合理估计，没有对实物标定。
- 推边和受撞时的冲击已接近 7.0 g 门限，是目前最主要的失败来源。
- F1 的保护停机与复位是简化模型。
- 带故障组只有 10 个种子，置信区间很宽（9/10 的 95% 下限约 60%），所以消融的配对差距比绝对成功率更有说服力。

## 更多文档

| 文档 | 内容 |
|---|---|
| [报告](report/report.md)（[PDF](report/AIR5058_final_report.pdf)） | 完整方法、随机性设计、置信区间、消融分析、失败案例、开发中的主要修复 |
| [PROGRESS.md](PROGRESS.md) | 逐轮开发记录与实测数据 |
| [PLAN.md](PLAN.md) | 设计计划与验证项 |
| [requirements.md](requirements.md) | 课程要求 |

v0.5 旧版本存档在远程分支 `archive/v0.5`。
