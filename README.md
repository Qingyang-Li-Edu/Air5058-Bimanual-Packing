# AIR 5058 双臂易碎品装箱单元

两台 UR5e（各配 Robotiq 2F-85 夹爪）在 MuJoCo 中把**釉面盘子**或**陶瓷花瓶**装入带缓冲垫的纸箱，折好顶盖后交给封箱机。控制器只靠相机、编码器、腕部力传感器和 PLC 信号工作，并且能在运行中途遇到撞击或相机故障后恢复。

**[最终报告 PDF](report/AIR5058_final_report.pdf)** · **[完整演示视频（带中文解说）](report/AIR5058_demo_video.mp4)**

## 1. 正常装箱

| 盘子 → A 箱 | 花瓶 → B 箱 |
|---|---|
| [![PLATE 848 完整装箱](media/plate848_clean_preview.gif)](media/plate848_clean.mp4) | [![VASE 812 完整装箱](media/vase812_clean_preview.gif)](media/vase812_clean.mp4) |
| 种子 848，仿真 285 s，20 倍速 | 种子 812，仿真 186 s，20 倍速 |

两段都来自无故障留出组，用冻结代码重放录制，结果和批次记录逐字段一致。画面说明：

- 左上：当前步骤和仿真时间；左下：最近发生的事件。
- 右上：感知相机实际收到的画面（控制器看到的就是这张图）。
- 右下：物品受力曲线（单位为物品自重 g），红色虚线是 7.0 g 破损线。

## 2. 任务流程

物品的停位、盘子的偏航角、物品质心和品类每回合随机，所以每一步都要靠传感器决定怎么做。

| 步骤 | 内容 | 执行臂 |
|---|---|---|
| 0 | 入料带停止，相机识别品类：盘子装 A 箱，花瓶装 B 箱 | — |
| 1 | 空箱停在预工位，放底部缓冲垫 | 右臂 |
| 2 | 盘子：两手按住推到桌沿，夹住伸出的边竖起；花瓶：一手抓颈，一手侧抵瓶腹 | 双臂 |
| 3 | 竖直放入底垫插槽，力传感器检测到触底后松手，相机复核座位 | 双臂 |
| 4 | 放顶部缓冲垫；花瓶按深度图测得的瓶口位置对孔 | 左臂 |
| 5 | 两手先后各折一片短盖，再同时折两片大盖 | 双臂 |
| 6 | 两手压住接缝随线前进，交给压条和封箱机 | 双臂 |

**成功判据**：箱型正确，两片缓冲垫和物品都就位，物品完整（冲击小于 7.0 g），纸箱封合并到达出口。

## 3. 系统如何工作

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
    W -- "RGB-D 图像" --> P
    W -- "编码器 · 腕部 F/T · PLC 状态" --> S
    P --> S --> C
    C -- "关节与夹爪目标 · 工位请求" --> W
    F --> W
    W -. "仿真真值（仅评分与绘图）" .-> E["eval/ · viz/"]
```

- **感知**：俯视 RGB-D 相机估计物品位姿和品类；第 3、4 步用深度图复核座位和瓶口位置。
- **状态机与技能**：按第 2 节的六步执行，每 20 ms 一个控制周期，持续监测夹爪开口、跟踪误差和接触力。
- **运动与力控制**：IK 带两臂之间的碰撞约束，每拍还检查指令间隙，防止两臂相撞；推边、侧抵、折盖、压盖都用导纳控制，接触力大时指尖自动退让。
- **隔离**：控制器不导入 `eval/`，也不读 MuJoCo 数据，由 `tests/test_isolation.py` 检查。

各模块的详细说明：[sim/](sim/README.md) · [perception/](perception/README.md) · [control/](control/README.md) · [fsm/](fsm/README.md)

## 4. 运行故障与恢复

### 4.1 为什么要加故障

真实工位上，即使开始时一切都估准了，运行中途仍会出事。本项目模拟两类故障：

| 故障 | 模拟的真实情况 | 不处理会怎样 |
|---|---|---|
| **F1 前臂撞击** | 协作工位上操作员补料时碰到机械臂：持物阶段一侧前臂受 40–80 N 撞击，触发保护停机 | 停在原地；复位后不检查，物品可能已偏位或脱手 |
| **F2 相机故障** | 工业 GigE 相机丢包、丢帧，外加一次 1.5–3.5 s 的链路中断 | 用坏帧或旧画面定位出错；断线时继续动作会撞到物品 |

### 4.2 控制器如何应对

- **F1**：等 PLC 允许复位后同步设定点，再按被打断的步骤处理：物品还在手里就原地继续或放回桌面重抓，已在箱内就用相机复核，无法确认安全时中止。
- **F2**：丢弃坏帧并滤波；断线超过 1 s 时双臂暂停，拿到新画面、重新估计后才继续。

| F1：前臂受撞（红色箭头为外力）→ 保护停机 → 放回、重抓 | F2：识别时相机断线（右上角画面中断）→ 暂停等待 |
|---|---|
| [![VASE 803 F1](media/vase803_f1_preview.gif)](media/vase803_f1.mp4) | [![VASE 803 F2](media/vase803_f2_preview.gif)](media/vase803_f2.mp4) |
| 种子 803，受撞段实时，恢复段 8 倍速 | 种子 803，实时 |

### 4.3 实验设计

- **带故障组 800–809**：每个回合都触发 F1 和 F2，时刻、手臂、力度和断线窗口按种子随机。同一组种子再跑三种消融，每次只去掉一项能力：

  | 消融 | 去掉什么 |
  |---|---|
  | 关闭恢复 `--no-recovery` | 保护停机或相机断线超过 1 s 就直接中止 |
  | 关闭滤波 `--ablate nofilter` | 感知直接用单帧测量，不做坏帧检测和滤波 |
  | 关闭导纳 `--ablate noadm` | 只做位置控制，指尖不随接触力调整 |

- **无故障留出组 810–849**：不触发 F1、F2，检验正常装箱的可靠性。
- 代码在标签 `freeze-v1.5` 冻结后，这 50 个种子只运行一次，之后不再修改代码或参数。开发只用种子 0–99。

| 关闭恢复：相机断线超过 1 s 直接中止 | 关闭导纳：推边时手指从盘面滑脱 |
|---|---|
| [![PLATE 801 关闭恢复](media/plate801_norec_preview.gif)](media/plate801_norec.mp4) | [![PLATE 801 关闭导纳](media/plate801_noadm_preview.gif)](media/plate801_noadm.mp4) |
| 种子 801 `--no-recovery`，实时 | 种子 801 `--ablate noadm`，2 倍速 |

### 4.4 结果

| 组别 · 配置 | 盘子 | 花瓶 | 合计 |
|---|---|---|---|
| 带故障 800–809 · 完整系统 | 6/7 | 3/3 | **9/10** |
| 带故障 800–809 · 关闭恢复 | 0/7 | 0/3 | 0/10 |
| 带故障 800–809 · 关闭滤波 | 5/7 | 3/3 | 8/10 |
| 带故障 800–809 · 关闭导纳 | 0/7 | 0/3 | 0/10 |
| 无故障 810–849 · 完整系统 | 22/23 | 16/17 | **38/40** |

- **恢复是必需的**：关闭恢复后 10 例全部在第一次相机断线时中止。完整系统发生了 10 次保护停机和 6 次物理重抓，17 次恢复尝试全部成功。
- **导纳是必需的**：关闭后盘子推不到桌沿，花瓶的侧抵手建立不了接触。
- **滤波的作用在这组种子上不显著**：只少 1 例。停带标定中，原始帧定位误差最大 74.2 mm，滤波后为 7.7 mm。
- 两组都没有出现两臂相撞。
- **3 个失败回合**：804 恢复后重新推边，冲击 7.06 g，略超门限；811 大盖接缝力 13.1 N 超限，安全中止；815 花瓶未立稳，安全中止。分析见[报告第 8 节](report/report.md#8-失败案例)。

## 5. 快速运行

需要 Python 3.13，在 macOS arm64 上测试。

```bash
conda create -n air5058 python=3.13 pip -y && conda activate air5058
python -m pip install -r requirements.txt

# 正常装箱（无故障，约 2 分钟，输出到 out/v1.5/demo）
python main.py --seed 812 --out out/v1.5/demo

# 带 F1 + F2 的回合
python main.py --seed 803 --f1 --f2 --out out/v1.5/demo_faults

# 同一回合的三种消融
python main.py --seed 803 --f1 --f2 --no-recovery --out out/v1.5/demo_norec
python main.py --seed 803 --f1 --f2 --ablate nofilter --out out/v1.5/demo_nofilter
python main.py --seed 803 --f1 --f2 --ablate noadm --out out/v1.5/demo_noadm

# 只跑仿真不录像（更快）
python main.py --seed 803 --f1 --f2 --no-video

# 检查与测试
ruff check . && python -m pytest tests -q
```

无显示器的 Linux 需要安装 `libosmesa6 libegl1 libgl1`，并设置 `MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa`。

**复现第 4 节的结果**（6 进程，80 个回合约 40 分钟）：

```bash
python experiments/run_batch.py --start 800 --n 10 --compare --video --workers 6 --out out/v1.5/final_faults_800_809
python experiments/run_batch.py --start 810 --n 40 --no-f1 --no-f2 --workers 6 --out out/v1.5/final_faultfree_810_849
```

**重新生成演示素材和报告**（需要上面两组批次的结果作为对照）：

```bash
PYTHONPATH=. python report/render_footage.py   # 重放 7 个回合，渲染广角/正面/近景三机位 + 感知相机画面，并逐字段核对结果
python report/make_video.py                    # 用上面的素材剪辑完整演示视频
python report/build_pdf.py                     # 生成报告 PDF（优先用本机 Chrome 渲染）
```

## 6. 运行输出

`main.py` 每个回合在 `--out` 目录下写出：

| 文件 | 内容 |
|---|---|
| `run.mp4` | 带 HUD 的实时录像（12.5 fps，视频时间 = 仿真时间） |
| `result.json` | 是否成功、终止状态与原因、仿真时长、评分明细、峰值冲击、故障与恢复计数 |
| `run_events.json` | 控制器事件、故障事件和本回合的随机参数 |
| `run.npz` | 逐拍数据：末端位置、跟踪误差、物品估计误差、腕部力、夹爪开度、物品接触力 |
| `fig_errors.png` · `fig_traj3d.png` · `fig_keyframes.png` | 误差曲线、末端 3D 轨迹、关键帧拼图 |

批量运行另外写出每种配置的 `<mode>.json` 和汇总 `summary.json`。`render_footage.py` 在 `out/v1.5/footage/<回合>/` 下写出三个机位和感知相机的干净轨、标注轨（1920×1080，25 fps），以及中文字幕 `events.srt` 和核对结果 `verify.json`。

## 7. 代码目录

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
├── report/              # 报告、插图、多机位素材渲染 render_footage.py、视频剪辑 make_video.py
├── media/               # README 中的演示片段（GIF 预览 + MP4）
├── assets/              # UR5e 与 Robotiq 2F-85 模型及许可证
└── out/                 # 运行输出（不提交；仅保留两组最终 summary.json 和标定日志）
```

## 8. 局限

- 纸箱是刚体板加铰链折痕模型，折痕参数是合理估计，没有对实物标定。
- 推边和受撞时的冲击已接近 7.0 g 门限，是目前最主要的失败来源。
- F1 的保护停机与复位是简化模型。
- 带故障组只有 10 个种子，置信区间很宽（9/10 的 95% 下限约 60%），所以消融的配对差距比绝对成功率更有说服力。

## 9. 更多文档

| 文档 | 内容 |
|---|---|
| [报告](report/report.md)（[PDF](report/AIR5058_final_report.pdf)） | 完整方法、随机性设计、置信区间、消融分析、失败案例、开发中的主要修复 |
| [PROGRESS.md](PROGRESS.md) | 逐轮开发记录与实测数据 |
| [PLAN.md](PLAN.md) | 设计计划与验证项 |
| [requirements.md](requirements.md) | 课程要求 |

v0.5 旧版本存档在远程分支 `archive/v0.5`。
