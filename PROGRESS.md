# PROGRESS（进度记录）

规则：
- 每完成一部分就在「工作日志」追加一段（日期、改了什么、为什么、实测结果与种子范围）。
- 设计改动写进「决策记录」，并同步修改 PLAN.md 对应章节；PLAN.md 只描述**当前实现**。
- 成功率只引用 `experiments/run_batch.py` 的结果；每次批量运行会自动追加到文末「自动实验记录」，带源码哈希 `code xxxxxxxx`。
- 项目目录下 `.claude/hooks/progress_guard.sh`（Stop hook）：代码/配置比本文件新时，Claude 结束前会被要求先更新本文件。

## 当前状态（2026-11-28）

| 部分 | 状态 | 依据 |
|---|---|---|
| 环境 / 依赖 / Menagerie 资产 | ✅ | D1 |
| 场景（布局、纸箱工位导轨+挡停、flap holder、扫描相机） | ✅ | D3, D11, D19 |
| 感知（ArUco+PnP、KF+门控、SKU 投票+footprint、纸箱位姿、平躺检查） | ✅ | |
| 控制（mink IK + 碰撞约束、离线 rollout 门控、共享时间基、导纳） | ✅ | D10, D13, D17, D18, D20 |
| Step 1 滑到桌沿（含 y 居中、打滑重压） | ✅ | D22 |
| Step 2 边缘捏取 → 抬起 → 悬挂 → 扫 SKU | ✅ | D12, D4 |
| Step 3 倾斜入箱（远离机器人倾倒、触底、follow-through、topple、按压整平） | ✅（S 余量仍偏小，见未解决问题 1） | D15, D21 |
| Step 4 放 void-fill pad | ✅（随 Step 3） | D7 |
| **Steps 1–4 成功率**（F1/F2 关） | seeds 100–139：80% → **40/40**（D22+D23；该组参与了诊断）；留出集 200–239：**40/40**（整理后代码 cbeb73a8）→ Stage 1 目标（≥90%）达成 | 见文末自动记录 |
| Step 5 折盖（minor 对扫 + major 两臂各折一片，holder 收在接缝上） | ✅ 调参集 22/24→（修 208/220 后单例通过） | D24–D30 |
| Step 6 扶住+同步推送+封箱 | ✅ 同上 | D25, D26 |
| **Steps 1–6 全流程成功率**（F1/F2 关） | 诊断集 seeds 200–223：22/24=92%；**留出集 seeds 300–339：37/40=92.5%**（S 27/27，M 10/13） | 自动实验记录 |
| F1/F2 接入主循环 + 恢复 FSM | 🔧 代码已写（D31–D36），场景验证中 | D31–D36 |
| HUD / 日志 / 10 次试验 / 消融 / 图 / main.py | ❌ | |
| tests | ✅ test_isolation、test_scene | |

## 决策记录（当前有效；被替代的注明）

- D1 环境：conda env `air5058`(py3.13)；git 需 `-c http.proxy=http://127.0.0.1:7890`；Menagerie 两个模型已 vendor 到 assets/。
- D2 机械臂安装：UR5e 底座绕 z 旋转 180°（pan=0 朝 +x）。夹爪 TCP：z=接近方向，y=闭合轴，开口≈85 mm。
- D3 物体尺寸（被 D11 更新）：S 0.15×0.23×0.055、M 0.18×0.28×0.06（双臂夹持间距需 ≥0.18，否则腕部互撞）。
- D4 SKU 读取：俯视相机看不到悬挂物体的底面 → 固定 presentation scanner（臂间，朝 +x）在悬挂姿态读底面（真实 induction 扫描隧道做法）。
- D5 ~~Tilt-in 改为朝机器人方向倾倒、不翻面~~ —— **已被 D15 替代**：现在仍按原计划**远离机器人**倾倒，物体翻面（抓取 90° + 倾倒 90°）。
- D6 Major flap：不再用"钩住远侧 major 拉回"（远侧 ~0.9 m 够不到）。现在 major 由工位 flap holder 撑开到 125°（D19），Step 5 计划两段式（推过竖直 → 从上往下压）。
- D7 双臂角色按纸箱侧镜像：纸箱同侧的臂取同侧 pad 料仓、在接缝按压；另一臂停靠/推送。
- D8 Step 6 推动方式：竖直夹爪（approach −z）用指侧推纸箱近侧壁（计划中）。
- D9 R1 采样：在 infeed 区采样后对纸箱 footprint 做拒绝采样。
- D10 IK 碰撞约束：臂间、臂连杆–桌面；位姿可达判据 2 mm / 1°。
- D11 布局：纸箱放在机器人侧凹槽里的低位传送带上（z=−0.40），臂底座 (−0.22, ±0.25, −0.20)，桌沿 x=0.30。纸箱 A (0.15, −0.28) 垫高 5 cm，B (0.12, 0.28)。
- D12 Step 2：不绕远端边枢转（桌沿低位水平夹取附近 IK 分支差，弧线跟踪发散）。改为：边缘捏取 → 竖直抬起 20 cm → 手腕俯仰 90° 悬挂。
- D13 IK 关节窗口（防止翻转姿态）；2F-85 对称，规划时尝试 180° 翻转变体。
- D14 R1 yaw 范围 ±12°（infeed 侧导板限制来料偏转）。
- D15 Step 3：远离机器人倾倒；入箱点贴近近侧箱壁；纸箱间隙 6 cm（总）。
- D16 释放角上限 ~40°：再大夹爪本体会伸出远侧箱壁 / 撞桌沿。
- D17 双臂共享时间基 + 误差限速（`control/motion.follow_path`）。
- D18 IK 规划：`candidates()`（随机种子 × 夹爪翻转）+ `rollout()`（离线连续跟踪）挑可跟踪分支；Step 2 还检查"从该悬挂分支能否到达目标纸箱"和接近路径与纸箱的间距。
- D19 工位（Stage 1）：每个纸箱加低矮导轨（4.5 cm 高、6 mm 间隙）+ 出料端可降挡停（mocap）；major 由 flap holder 撑开 125°。
- D20 控制安全：QP 无解时绝不丢掉碰撞约束，原地保持，连续 >1 s 抛 `TrackInfeasible`。夹紧后/悬挂后检查两爪间隙，否则 `GripLost`。
- D21 Step 3 放置：F/T 触底（合力上升 >3 N）后张爪 → follow-through 30° → 视觉检查平躺 → 不平躺则 topple 推 → 两点按压整平。
- D22（2026-11-28）Step 1 增加 **y 方向居中**（共同横向拖动，目标 y=0，容差 6 mm）和**打滑重压**（任一指尖 F/T 失去接触 >0.4 s → 抬起、按当前估计重新下压，最多 3 次）。理由：失败种子 126/135 的根因是来料 y 偏到 infeed 边缘（±0.05），后续夹取/悬挂/入箱分支都变差；居中后 Step 2 起点固定。真实产线在拣取前也做居中/定位。
- D23（2026-11-28）纸箱底板加内衬 geom（μ 0.45，纸板对纸板）；低摩擦 μ 0.25 只用于纸箱底面与传送带。理由：原来物体与箱底也是 0.25，topple 推的时候物体只滑不倒。

- D24（2026-11-29）Step 5 重做（`Flap` 模型 + `_sweep_flaps`）：工位先收回 flap holder（major 站在板材记忆角 ~92–103°）；minor 从 132° 起、major 从 104° 起，指尖沿外表面扫到 0°，法向偏移由 ≈4 N 导纳调节（flap 实际角度不用精确已知）；工具倾角随 flap 角度变化（远侧 major 在桌沿下方，起始向箱内倾 24° 再回直）；从 flap 尖内侧上方绕过尖端再下到外侧（夹爪不穿过板）；major 的"近/远臂"分配和沿铰链的位置由离线 rollout 选。holder（出料侧的臂）最后停在接缝上继续压住（原 PLAN 的"钩住拉回"已弃）。
- D25（2026-11-29）Step 6（`hold_and_push`）：holder 以 12 N 导纳压接缝，pusher 推入料端壁，两臂共用一条 min-jerk 位移；pusher 的 IK 姿态权重降到 0.05（位置优先，避免跨臂限制导致推偏→纸箱偏航卡导轨）。封箱线 lane_y 0.58 → **0.37**（9 cm 转运）：对侧臂跨臂够不到更远（0.46 以上 pusher 跟踪误差 17–40 mm，arm-arm 距离限制：左前臂贴右上臂 4 mm）。
- D26（2026-11-29）工位执行器（`sim/world._station`，由控制器随指令请求、环境执行）：`holders<C>=retracted`（major 记忆弹簧 K=0.15、摩擦 0.03）、`gate<C>=down`、`seal<C>=tape`（仅当纸箱在封箱线 ±5 cm 且两 major <10° 才成功，并记 `sealer_missed` 事件）。对应真实产线的 flap holder / 可降挡停 / 封箱机，都是环境动作。
- D27（2026-11-29）纸箱位姿估计修正：外轮廓 mask 先闭运算（折痕细黑线会把 flap 与箱体分成两块，最大轮廓漏掉近侧 major，x 偏 7 cm）；近侧尖端只在中央带取最小（排除外倾 minor 的尖端）；x 加标定偏置 `CARTON_X_BIAS=4 mm`（6 组真值对比 x 偏低 1.5–6.5 mm）。
- D28（2026-11-29）规划器的纸箱 keep-out 盒随纸箱状态更新（`ArmCtrl.set_carton_state`）：折完后上方空间释放。
- D29（2026-11-29）封箱后相机检查：major 标记（最佳 IPPE 解）可见、倾角 <12°、位置在封箱线 ±4 cm。已知局限：35 px 的小标记倾角估计只有约 ±10° 分辨率（flat 的标记常读到 4–8°，偶尔更大）。

- D30（2026-11-29）Step 5 **minor** 下探安全余量 `APPROACH_MARGIN=3.5 cm`（major 保持 4 mm：加到 major 上会让 M 的 208/220 在 major 起扫处撞 750 N，已回退）：真实 flap 尖比模型靠外 1–2 cm（铰链偏置、板厚、载入后 minor 躺在 126° 而扫掠从 132° 起），原来贴着尖端下探会夹到 flap，把纸箱撬起/撞到 +y 8–9 cm 并卡死。

- D31（2026-11-29）F1/F2 接入：①发现 `FaultModel.armed_cam` 从未被设置，F2 此前从未真正生效——现在由环境按真值设置（物体在箱内静置 2 s 之前为 armed）；②F1 触发窗口 0.5–9 s → 0.5–32 s（夹持阶段约 40 s，原窗口只覆盖抬起/旋转的前半段）；③`run_batch`/`dev_run` 增加 `--f1 --f2`，批量结果记录故障事件。

- D32（2026-11-29）F1 触发条件：`holding_truth` 现在要求**两爪都夹在物体上**（垫块接触 且 钳口间隙在 0.6–1.25× 物体厚度内）。此前 Step 1 顶压拖拽时闭合指尖也算"夹持"，F1 会在没有抓取的时候触发（seed 301，t=9.4 s），规划释放之后也会触发（seed 305，t=54.5 s），这两种情形都不是夹持丢失。

- D33（2026-11-29）**F1 改为"夹爪供电跌落"（两爪同时失去夹持力 3–4.5 s，共模故障）**：强制 F1 在夹持后 2/8/14/22/30/36 s 触发（单爪，seed 303）的六个运行里物体**一次都没掉**——另一爪独自托住 1.2 kg 的物体，故障结束后坏爪自行重夹，任务照常成功（此前我误把 Step 3 的计划下放当成了滑落）。所以单爪松脱不满足"不处理就会失败"。两个夹爪共用 24 V 电源/IO 控制器，供电跌落同时影响两爪是真实的共模故障；`FaultModel.f1_side` 默认 "both"，单爪（left/right）只作实验用。

- D34（2026-11-29）任务状态机 `fsm/task_fsm.py`（`run_task` + `monitor`，`pipeline.py` 只是别名）：状态 STEP1…STEP6、RECOVERY、ABORT（`TaskAbort`）。监视器每个控制 tick 由 `drive(monitor=…)` 调用：①掉落监视器只在夹持期武装（`edge_pinch` 夹紧自检通过后置位，`tilt_in` 计划释放前清除，所以计划内释放不会触发）：命令闭合时钳口间隙 > 1.35× 或 < 0.45× 物体厚度 → 把 `GripFault` 抛进正在运行的技能；②相机监视器（Step 1）：>1 s 无帧 → 暂停（WAIT_SENSOR，臂原地不动，生成器不前进），暂停 >20 s → ABORT。抖动/ID 误读由估计器（KF 门控 + SKU 投票）处理，不由监视器处理。
- D35（2026-11-29）F1 恢复（`_recover_grip_fault`）：张开两爪 → 周期性发闭合命令直到驱动恢复响应 → 上抬 12 cm → 回 HOME 离开相机视野 → 看：物体在桌上 → 重入 STEP1（上限 3 次）；物体躺在两纸箱之间的井里（cardboard 色块检测）→ ABORT（传送带地面上的平放物体没有可捏的边，本工位无法回收；PLAN 已把它列为失败案例）；否则视为在纸箱里 → SETTLE（平躺检查、推倒、压平）→ 继续 Step 4。
- D36（2026-11-29）F1 触发窗口限定为"物体在支撑面上方"的夹持时段（桌面上方的 Step 2 抬起 + 纸箱上方的 Step 3 放置，约 15 s）：环境按真值判断（`World._over_support`），`fault_support_only=False` 用于失败案例实验（井上方也触发）。理由：强制时刻扫描（seed 303）——抬起阶段（t=2 s）掉在桌上原位；悬挂阶段（t=8、14 s）掉进井里；放置阶段（t=22、30 s）掉在纸箱里。井里的掉落不可恢复，单独作为失败案例报告，不混入主实验。
- D43(2026-11-29)Step 6 holder 力环增益降低:`HOLD_D` 1200→2000(3000 与 2000 回归结果相同:干净 38/40、F1+F2 10/10,取响应更快的 2000)。依据:329 复盘显示下压力极限环振荡(2–53 N),低力段 major 弹起。回归:F1+F2 400–409 10/10(原 9/10),干净 300–339 38/40(持平,329 修复、332 新失败)。暂保留(不退化,F1+F2 更好),major 弹起仍是约 2.5% 的已知偶发,未根除。

## 未解决问题

1. **S 物体 Step 3 余量小**：S 的倾覆角 atan(hz/hx)≈20°，而可跟踪的释放角常只有 25°（30° 以上被 left wrist_2 碰桌、以及下放阶段 left wrist_1 与 right upper_arm 互碰限制，见 `experiments/probe_tilt.py`）。抬高垫块 / 纸箱 A 往中线移可降低跟踪误差（riser 0.07 + A.y −0.25：12 mm），尚未采用。
2. Steps 5–6 在 3 个快照种子（200、201、204）上跑通，批量统计（seeds 200–223）见文末自动记录；失败模式待分类。
3. holder 的接缝保持对 x 位置敏感（闭合指垫宽 22 mm ≈ ±8 mm 容差，估计误差 ±4 mm）；尝试过「旋转 90° 张开两指分压两片」，旋转时 holder 漂移 4.5 cm 导致两片 major 弹开，已回退。
4. 一次 Linux/Windows 无头运行、报告和视频本身尚未做。

## 工作日志

### 2026-11-28 Stage 1 剩余失败排查
- 旧批量日志 `out/batch40_stage1_fresh.txt`（12:21）早于 `fsm/skills.py`、`perception/estimator.py` 的最后修改（14:08），所以单跑 103/106/123/136 都成功而批量失败——不是不确定性，是代码版本不同。为此加了自动记录（源码哈希）。
- 当前代码重新基线（seeds 100–139，居中修复前）：Steps 1–4 **32/40 (80%)**，失败全是 S：108、116、119、120、135 释放后站立（rel z≈0.079，flat=False）；102、117 pad 未放好；126 规划失败（无可跟踪分支）。原始数据 `out/batch_100_40_baseline_before_centering.json`。
- 120/135 诊断：(a) 来料 y 偏移大导致夹持/倾倒分支差；(b) S 释放角 25° 只比倾覆角大 5°，松爪后物体回弹站立；(c) topple 推时物体在箱底滑动不倒（箱底 μ 0.25）。
- 修复：D22（居中 + 打滑重压）、D23（箱底内衬）。单例验证：120、135 由失败变成功；126 由规划失败变为 Step 1 打滑 → 重压 1 次后完成。批量结果见文末自动记录。

### 2026-11-29 F1 共模故障下的物体落点 + 任务状态机（code f3578fa9）
- 两爪同时断电的强制时刻扫描（seed 303，另有 301）：t=2 s（抬起 4 cm）物体回落桌面原位（z 0.027 平放）；t=8、14 s（悬挂于井上方）掉到传送带地面（x≈0.06–0.13，y≈−0.02，z≈−0.29…−0.37；平放或侧立）；t=22、30 s（放入纸箱途中）落在纸箱里（倾斜或平躺）；301 t=14 s 掉在两纸箱之间侧立。
- 实现 D34–D36：`fsm/task_fsm.py`（状态机+监视器+恢复）、`fsm/context.drive(monitor=…)`（暂停/抛异常）、`skills.GripFault/bottom_edge_x`、`estimator.reset_item/item_in_well`、`World._over_support`；`dev_run`/`run_batch` 增加 `--no-recovery`、`--f1-anywhere`（dev）。
- 正在跑四个恢复场景（桌面/纸箱/井/301 桌面），结果见下条。

### 2026-11-29 F1 强度测量与改为共模故障（code 865f689c）
- 单爪 F1 强制时刻扫描（seed 303，t=2/8/14/22/30/36 s）：全部"物体未掉、最终装进箱"。结论见 D33；`dev_run --f1-at T --f1-side S` 用于此类扫描。
- 改为两爪同时断电后，用同一个 seed（303，另有 301 t=14）扫 t=2/8/14/22/30 s，正在运行；要看的是：物体掉在哪里（桌面/井里/纸箱里）、钳口恢复后能否重夹，用来决定恢复状态机的分支（掉在桌上→重入 Step 1；在箱里→推压整平；掉进井里→中止）。

### 2026-11-29 F1/F2 量化"不处理会怎样"（开发运行，无恢复；code 9c323d65）
- 工具：`dev_run SEED --f1/--f2 --hold-trace`（每 0.5 s 打印钳口间隙、F/T、物体真值）、`--f1-at T --f1-side S`（强制 F1 在夹持后第 T 秒触发）、`--max-sim`。
- F2（seeds 301、302，F2 开）：现有估计器（KF+门控+多数票+footprint）已能扛住（数十次 misread/丢帧/抖动后 step3 仍成功）。"不处理"的基线要靠消融（关滤波/门控/投票）来量。
- F1（seeds 301、302、303、305，无恢复）：故障发生时钳口**完全张开**（85 mm，~1 s 内），3–4.5 s 后驱动恢复，钳口自动重新闭合。悬挂时一爪张开，物体绕剩余夹点摆动并**从夹点滑下约 20 cm**（303：z 0.157→−0.06），重新闭合时夹在物体的新位置。结果取决于运气：303 最终仍装进箱；302 在 hang 之后触发，被现有 `check_grip` 抛 `GripLost` 终止（没有处理器）。结论：F1 需要"检测 → 冻结 → 等驱动恢复 → 验证重夹 → 用扫描相机重新测量物体位姿 → 重规划"，而不能只重试。
- 修复了触发条件（D32）；F1 窗口加长到整个夹持期（0.5–32 s），F2 的 armed 由环境真值设置（D31）。强制时刻的六个运行（t=2、8、14、22、30、36 s）正在分析，之后确定恢复状态机的分支。

### 2026-11-29 留出集 + 开始 F1/F2（code 见自动记录）
- 留出集 seeds 300–339（最终代码，F1/F2 关）：**37/40 (92.5%)**；S 27/27，M 10/13。失败：304、329（M，推送后 major 弹开，在封箱线内但未闭合→封箱机 missed）、338（M，Step 3 前 IK 失败）。原始 `out/batch40_steps16_holdout300.txt`。基础任务达到 ≥90% 目标。
- 开始 F1/F2：见 D31。先量化"不处理会怎样"（开发运行 `dev_run SEED --f1/--f2 --hold-trace`），再设计检测与恢复。

### 2026-11-29 Steps 1–6 首次批量 + S 物体 minor 折叠修复（code 33b02869）
- 首次批量（seeds 200–223，Steps 1–6，F1/F2 关；原始 `out/batch24_steps16_200_run1_before_approach_margin.txt`）：**全流程成功 12/24**；M（纸箱 B）9/10（217 失败：major 没压住），S（纸箱 A）3/14；Steps 1–4 22/24（207、214 为 S）。注意：此结果是 D30 修复**之前**的版本，只作失败定位，不是成绩。
- S 失败几乎全是 minor 折叠阶段 `flap sweep jammed`，纸箱被推到 y≈−0.18（正常 −0.28）。根因：夹爪下探时擦到 flap 尖（模型偏差 1–2 cm）。诊断工具：`dev_from_snapshot` 增加 `--jam`（卡死时的接触+flap 真值）、`--shove`、`--rock T0 T1`；`dev_run` 增加 `--until 4`（存当前代码的 Step 4 快照；旧快照不能用：D27 改了纸箱估计，进入 Step 5 时的世界不同）。
- 修复 D30 后，新快照 seeds 200、201、202 单例全部通过（sealed、flap 全闭、纸箱在封箱线内、相机检查一致）。
- 重跑同样 24 个种子（margin 同时加在 minor 和 major 上）：**全流程 22/24 (92%)**，S 14/14、M 8/10；失败 208、220（M）是 major 起扫处撞 750 N——margin 对 major 的副作用。改为只加在 minor 后，单例 208、220 均通过（sealed、flap 全闭）。这两个种子参与了诊断。
- 最终版本的留出集（seeds 300–339，全流程）正在跑，结果见「自动实验记录」。

### 2026-11-29 Stage 2：Step 5 + Step 6 跑通（单例）
- 开发方式：`experiments/dev_run.py SEED --save` 存 Step 4 后的世界，`experiments/dev_from_snapshot.py SEED flaps push [--contacts --jam --shots]` 只跑 Steps 5–6（带 GT 的 flap 角度/纸箱位移/偏航/接触诊断，控制器看不到）。
- 单例结果（seeds 200 S、201 S、204 M）：三个都 sealed=True、两 major 与 minor 均 ≈0°、纸箱落在封箱线 ±3 cm、控制器的相机检查与世界一致。
- 过程中的根因（均已修复，见 D24–D28）：(a) 纸箱 x 估计偏 7 cm（mask 被折痕切开）→ 远侧 major 起始位姿被误判为不可达；(b) 远侧 major 在桌沿 4 cm 厚板下方，夹爪底座撞桌沿 → 工具向箱内倾 24°；(c) 封箱线 0.58 太远，对侧臂跨臂推送时左前臂撞右上臂，pusher 落后 25–48 mm，推偏 → 纸箱偏航 3° 卡 6 mm 导轨 → major 弹开；(d) holder 闭合指垫只能覆盖 ±8 mm，加 F_HOLD 到 12 N。
- 回退/否决：major 记忆弹簧 K 0.15→0.08 会让释放后的 major 停在最高 ~113°（摩擦/K），104° 起扫会撞；holder 旋转 90° 张开跨接缝（见未解决问题 3）。
- 流水线已接入 Steps 5–6（`fsm/pipeline.py`），`run_batch` 现在按 Steps 1–6 评分（`eval/ground_truth.carton_sealed`：封好+在线内+全部 flap 闭合+物体和 pad 仍在箱内）。

### 2026-11-28 记录机制 + 文档 + 代码整理（code cbeb73a8）
- 记录机制：`experiments/record.py`（源码哈希 `code_version()`，`append_progress()`）；`run_batch.py` 结束时自动把成功率、按尺寸统计、失败种子分类追加到文末「自动实验记录」（`--no-record` 可关闭）。项目 Stop hook `.claude/hooks/progress_guard.sh`：代码/配置比 PROGRESS.md 新时要求先记录（有防循环）。
- 文档：PLAN.md 改写为"当前实现"（rev 5）；PROGRESS.md 重排为 当前状态 / 决策记录 / 未解决问题 / 工作日志，旧日志原文保留在「历史日志」。修正：D5（朝机器人倾倒）早已被 D15 替代，代码实际是远离机器人倾倒、物体翻面。
- 代码整理（不改行为）：加 `pyproject.toml`（ruff + pytest 配置），`ruff check .` 0 问题；删除未用的 import/变量、`ArmCtrl.hold` 等死代码、`fold_flaps` 里的 `if False` 表达式；修正 `tilt_in`/`tilt_grid` 过时的 docstring；`fsm/pipeline.py` 去掉一行多语句；`experiments/dev_s2a.py` → `experiments/dev_run.py`（argparse，启动序列与 run_batch 一致）；过时的 spike/开发脚本移入 `experiments/archive/`；根目录的 wheel 移到 `vendor/wheels/`；README 重写。`pytest` 3/3 通过。
- `run_batch` 现在在开始时取源码哈希（批量跑的过程中改代码不会再标错版本）。正在跑的 seeds 100–139 居中修复批量是**整理前**启动的，它自动写入的哈希会是整理后的，需要手工更正。
- 验证：整理后的代码在留出集 seeds 200–239 上 40/40（M 22/22，S 18/18），说明整理没有改变行为，D22/D23 的效果也不是对诊断种子的过拟合。
- 2026-11-29 major 弹起调查(回归已出):在 329(干净、M)上用 `dev_run --until 4 --save` + `dev_from_snapshot flaps push --contacts/--rock` 复盘 Step 6。carton 与推手同步移动(无落后拖拽),但 holder 的下压力在 2 N 和 33–53 N 之间来回振荡(平均 12 N):导纳环 `Δz=(F_HOLD−fz)·dt/1200` 增益太高,与指垫-翼的接触刚度形成极限环(stick-slip),力落到 2 N 的那段时间 major 记忆弹簧把翼顶起(最终 95–98°)。改动:`fsm/skills.py` 新增 `HOLD_D=3000`(原硬编码 1200),只放慢 holder 力环。快照复盘 329:sealed True,majors −0.1°。回归(代码 8983ecd4):F1+F2 400–409 **10/10**(406 恢复);干净 300–339 **38/40**(329 恢复,但 332(S) 新出现 major 弹回 95.6/93.8°;338 IK 失败不变)。净效果:干净持平,换了一个失败 seed,说明低增益只是移动了弹起概率而没有消除——holder 力在翼上的保持还有别的因素(指垫-翼接触刚度、翼记忆弹簧)。
- 2026-11-30 **失败案例:F1 超过重试上限**(`out/fail_retry_cap`,seed 404)。F1 原本只触发一次;新增实验开关 `FaultModel.f1_repeat`(`main.py` / `dev_run.py` 的 `--f1-repeat N`):F1 结束后重新布防,下一次抓取 2.5–3.5 s 后再次断供。命令 `python main.py --seed 404 --f1 --f1-at 2 --f1-repeat 6 --out out/fail_retry_cap`。结果:Step 2 的抓取连续 4 次在桌沿掉落(25.7、60.9、96.0、131.2 s);前 3 次恢复为 table_restart(重新进入 Step 1),第 4 次超过 `MAX_REGRASP=3`,`TaskAbort: item dropped on the table more than 3 times`(sim 144.3 s,记录 `retry_cap`)。图和视频在该目录(HUD 显示 Current Step / Uncertainty Triggered)。副作用:seeds 403/405/406 用同样参数会在恢复的"夹爪驱动应答"探测期间被再次断供,终止于 `gripper driver does not recover`(另一条已有的中止路径,同样是合理的失败案例)。ruff 通过,pytest 3/3。无批量回归需要(只加了默认关闭的实验开关)。
- 2026-11-30 **完成**(结果见下):holder 力环阻尼试中间值 `HOLD_D=2000`(`fsm/skills.py`),与 D43 的 3000 对比(3000:干净 300–339 38/40、F1+F2 400–409 10/10,结果备份在 `out/batch_*_hold3000.json`)。干净 300–339 与 F1+F2 400–409 两个批量正在后台跑(run_batch 会自动在文末记录结果和代码版本标签);跑完后再决定保留 2000 还是 3000,并更新 D43 与 PLAN.md Step 6 一行里的阻尼数值。结果(代码 49200bed):干净 300–339 38/40(失败 332(S) major 弹回、338 IK 失败),F1+F2 400–409 10/10——与 3000 完全相同,说明 2000–3000 区间内增益不是主因;332 在 3000/2000 都失败,而 1200 时通过,在更早的 68d794b0 上也失败,属于边界 seed 的偶发。决定:保留 2000(与 3000 等效,响应更快),D43 改为 2000。
- 2026-11-30 **338 的 "IK failed" 根因 = 估计器 NaN**(不是 IK 问题)。`dev_run 338 --hold-trace` 显示 Step 1 拖动中 t≈9.9 s 估计位置变成 NaN,控制量随之 NaN(MuJoCo 报 "Nan, Inf or huge value in CTRL"),之后手指滑脱并最终 IK 失败。原因:手指压住标记时 `marker_pose` 偶尔给出非有限位姿,NaN 观测的 Mahalanobis 距离是 NaN,而 `NaN > gate` 为 False,于是绕过门控被并入状态,此后永远是 NaN(潜在的老 bug,不是 D40–D42 引入的)。修复:`ItemEstimator._overhead` 在入口丢弃非有限观测并计数(`stats['nonfinite']`)。338 单独复测通过(封箱成功,majors −0.1°)。回归(代码 32873241):干净 300–339 **39/40(98%)**,Step 3/4 均 40/40,唯一失败 332(S,major 弹回);F1+F2 400–409 **10/10**。338 修好,没有新增失败。
- 2026-11-30 **返工回路尝试:走不通,已撤回**。想法:封箱检查 `closed=False` 时在封箱线位置重新折 major 并再封一次。用 `dev_run` 强制「封箱机漏贴一次」让 major 弹开后,实现了 REWORK 状态(`fold_flaps(minors=False)` + `hold_and_push`,并把 carton 外轮廓模型改成 major 95°、minor 已平躺)。结果:(1) 轮廓模型不改时,封箱线上的纸箱位姿 x 偏 3.5 cm、y 偏 2 cm;改过后 x −1.1 cm、y −1.4 cm。(2) **即使给真值位姿,封箱线上两臂折 major 的 rollout 误差仍有 19–27 mm(可行上限 12 mm)**——Step 5 的扫掠几何只适用于纸箱原位,封箱线位置做不了。结论:返工需要为封箱线重新设计折叠几何(单臂、不同接近方向),代价大于收益,已撤回全部返工代码(task_fsm / skills / estimator / dev_run),保留 NaN 修复。
- 2026-11-30 **改为抬高 holder 预压**(已回退):332 在 run_batch 条件下稳定复现失败(封箱时一片 major 98.6°、另一片 0.4° → `sealer_missed`;dev_run 条件下却通过,说明对数值细节敏感)。用 `run_one` 单 seed 试 `F_HOLD`:18 N 失败(96.1/97.4°)、25 N 失败(96.0/93.0°)、**35 N 通过**(−0.1/−0.1°)。`fsm/skills.py` 的 `F_HOLD` 12→35。回归(干净 300–339、F1+F2 400–409)在后台跑,结果由 run_batch 记在文末,完成后补到本条。单 seed 可能是混沌巧合,以批量为准;**回归(代码 14a52599):干净 300–339 38/40(332 修复,但 317(S)、329(M) 新失败),F1+F2 400–409 10/10。没有净收益——失败只是换了 seed,说明 major 弹起是对数值细节敏感的边界现象,不是预压不够。已回退 `F_HOLD` 到 12 N(此前 39/40),332 记为已知偶发。**

## 历史日志（原文保留，2026-11-27 ~ 11-28；其中的成功率是当时代码版本的结果）

#### S0 结果（2026-11-27）
IK 可达性（脚本 experiments/s0_spike.py）：press、pinch+pivot(0–90°)、悬挂、scan、tilt-in(50°)、pad、minor、major 均 OK；push 位姿改为竖直夹爪。物理验证（drag/pivot/tilt-in 落箱/flap）留到各 Step 实现时逐项做。

#### Step 1 结果（2026-11-27）
experiments/run_steps12.py：双臂顶压拖拽(F≈15N/指，差速纠偏 yaw)可把 M 物体拖到悬伸 3.7cm、yaw<1.5°。（用 oracle 位姿；感知接入后替换）
关键标定：指垫摩擦 μ=1.0；物体-桌面 μ=0.3(去掉 item priority，否则物体摩擦盖掉指垫)；接触刚度≈18kN/m，力控用 D=2500 N·s/m 的导纳。
#### Step 2 结果（oracle 位姿，seed 0–11：12/12）
pinch(水平，两爪间隙≈55mm) → 竖直抬起20cm → 腕部俯仰90°悬挂；跟踪误差<1.5mm。关键修复：(1) 夹爪 180° 对称，规划/直线运动需选最近的方向变体；(2) 用 candidates()+rollout() 在多个 IK 分支中选"整条抬起/旋转路径可跟踪"的；(3) via 点沿所选分支从 pinch 位姿反向 IK 连续得到，再笛卡尔直线进入；(4) 臂带宽 ±0.3rad，旋转 7s，避免伺服滞后；(5) 压点用世界 y 间距±0.09，避免腕部互撞。
- D14 R1 的 yaw 范围改为 ±12°（infeed 侧导板限制来料偏转；±25° 双指差速纠偏来不及，且夹取 IK 分支不稳）。

#### Step 3 结果（视觉闭环，seed 0–10：9/10 落箱成功）
SKU(5帧多数票+footprint一致性) → 选纸箱 → 悬挂搬运到纸箱上方 → 底边下放到近侧壁 → 向远离机器人方向倾 30° → 松爪，物体翻倒后平躺入箱。
关键调整：
- D15 纸箱间隙 0.03→0.06（总），major flap 休止角 86°（向内倾 4°），入箱点离近侧壁 hz+3.5cm；传送带 z=-0.32（flap 顶低于夹爪捏取高度）。
- D16 release 角 50°→30°：50° 时夹爪本体会撞桌沿(夹爪在 +x 侧上扬)。
- D17 双臂共享时间基 + 误差限速（control/motion.follow_path）：任一臂 TCP 误差>2cm 则暂停推进，路径点 0.4/0.6 处等待收敛(≤3s)。避免两爪内力使物体在夹持中滑动。
- D18 IK 规划器：candidates()(随机种子×夹爪翻转变体) + rollout()(离线连续跟踪)挑选可跟踪的关节分支；非目标纸箱作为 keep-out 体积加入 IK 碰撞约束。
- 已知：sim 时间偏长（Step3 约 60–85s，settle 等待多），之后优化。seed5 失败原因待查。

#### 阶段性状态（诚实记录）
**已完成并验证**：场景/传感器包/故障模型(F1,F2,R1,R2 代码)、IK 规划(candidates+rollout)、Step1 滑向桌沿、Step2 边缘捏取+抬起+悬挂、视觉(ArUco+KF+门控+多数票+footprint)、SKU 选箱、Step3 倾倒入箱(~9/10)、Step4 void-fill pad(seed0)。
**未完成**：
- Step 5：已写 fold_flaps（minor 对称扫掠 + major 外侧扫掠，用视觉估计纸箱位姿，估计误差<1cm），但 Step 3 期间 minor flap 常被夹爪/物体顶到向外翻(≈126°，关节上限)，扫掠无法折回；尝试把 flap 上限限制到 100° 会让 Step 3 变差。需要：让纸箱以"minor 已向外折平"的方式出场并设计从外翻状态折回的动作，或缩小夹爪/物体与 flap 的干涉。
- Step 6 同步推送、封箱机(weld)、major 闭合 marker 检查：未实现。
- FSM(RECOVERY/WAIT_SENSOR/ABORT)、F1/F2 恢复逻辑、HUD(set_texts/putText)、日志 .npz、experiments/run_trials.py、消融与图、main.py、environment.yml：未实现。
- 当前各 Step 以 generator 技能形式存在(fsm/skills.py)，开发驱动脚本在 experiments/run_steps13.py、dev_steps46.py（使用 world.get_state 快照）。
**下一步建议顺序**：(1) 解决 minor flap 外翻→完成 Step 5；(2) Step 6 + sealer；(3) 写 task_fsm.py 串联 + 故障恢复；(4) HUD/日志；(5) run_trials + 消融；(6) 稳定性调参到 ≥9/10。

### 独立评审(2026-11-27)及整改计划
评审结论:Steps 1–4 目前是"演示级"，无可信成功率。已核实的事实:
- R1 seed 1 (S→A) 在当前布局下实测失败: 物体入箱但未平躺(rel z=0.079, flat=False)，Step 3 耗时 128s(成功种子 60–85s)。"Step 3 约 9/10"是旧布局数据，作废。
- R2 `tilt_path`(skills.py) 和 `place_pad` 用配置里的名义纸箱中心(g["center"])，`ymid` 取两 TCP 中点；`detect_carton` 仅在 Step 5 使用 → 开环。
- R3 F2 从未接入闭环；无掉落监测；无 FSM/批量跑器；余量(最大 ballast/yaw)未测。
整改顺序: (1) 诊断 seed1 → (2) Step 3/4 闭环(估计纸箱位姿+物体位姿) → (3) pipeline 跑器 + ≥20 种子统计 → (4) 针对失败分类修复 → (5) 再统计。每步结果记在下面。
#### 整改 (2) seed1 诊断结果
seed1(S→A) 失败原因: 离线 rollout 显示 Step 3 的规划路径本身对纸箱 A 不可完整跟踪(最大误差 3.1cm，wrist_2_link 与桌面间距压到 5mm)；实际执行中 TCP 比目标高 2.6cm 后被"误差限速"卡死(近乎停滞)，物体悬在箱内未落底，释放后斜靠。
→ 结论: 这是"规划未被门控"的缺陷——执行前没有用 rollout 检验。整改: tilt 前对参数网格(phi/入箱 x 偏移)做 rollout 门控，选误差<1cm 的; 并改用视觉估计的纸箱位姿与物体位姿(闭环)。
#### 整改 (3) 首个可信基线 (experiments/run_batch.py, seeds 0–19, 视觉闭环, F1/F2 关闭)
Step 3 落箱成功 11/20 (55%)，Step 4 pad 11/20(均随 Step 3)，20/20 流程跑完无异常、SKU→纸箱选择 20/20 正确。
失败种子: 2,5,6,7,11,13,14,15,17 (9 个)。说明之前"9/10"确为旧布局下的小样本乐观值。Step 3 耗时 33→67–150 s。
本轮已改: tilt 前 rollout 门控(plan_tilt)、纸箱位姿改视觉中位数(carton_pose)、物体 y 用估计、pad 位置用估计纸箱中心。
下一步: 给 batch 加失败细节(物体最终位姿/纸箱位移)，按失败类型分类后针对修复。
#### 整改 (4) 失败分类与已做修复 (seeds 2,5,6,7,11,13,14,15,17)
分类: A) 物体入箱但斜靠(未平躺) 2,7,11,14; B) 纸箱被大幅撞走(0.12–0.35m) 5,6,13,17; C) 边缘性(15)。
根因与修复:
- 6/其他: plan_tilt 网格全部不可跟踪(误差 20–36mm)却仍执行 → 现在 plan_tilt 不可跟踪时抛 MotionFailed(不动纸箱)，并扩展参数网格(z_extra)。
- 13: 搬运阶段物体底边斜向下穿过 flap 尖(−0.09m)把纸箱横向拖走 14cm → tilt_path 改为: 先在悬挂高度水平搬运到纸箱上方，再下降到 flap 尖上方 5cm，再下放入箱。seed6 因此转为成功。
- 仍待: 斜靠(类别A)与 5,17 的大位移; 下一步加"释放后按压整平"(settle_item)并查 5、17 的位移发生时刻。
#### 整改 (5) 重新统计 (seeds 0–19, 视觉闭环, F1/F2 关闭)
改动: tilt 路径门控+水平搬运后下降、release 后 settle_item(双爪闭合按压整平)、纸箱/物体视觉估计闭环、评分判据改用"纸箱坐标系内的物体朝向"算范围(此前用世界系，对纸箱有 yaw 的情形偏严；这是判据修正，需在报告中说明)。
结果: Step 3 落箱 16/20 (80%)，Step 4 pad 16/20，流程 20/20 跑完无异常，耗时 103–183 s 仿真时间。
失败: 2、8 (M，设置后仍斜靠，未平躺)；5、17 (纸箱被撞飞 0.4–0.7m)。
#### 整改 (6) 纸箱撞飞根因 + 新统计
- 根因: 5、17 等种子的纸箱在 Step 2 的 pre-pinch 之前就被推走——可达的唯一 IK 分支(wrist1≈−4, 肘 2.5, 折叠)使 left/wrist_2_link 垂到纸箱 flap 高度(−0.09m)，擦碰 flap 把纸箱推走 4–16cm。之后 Step 3 用名义/不准的纸箱位置继续 → 撞飞。
- 修复: (a) 传送带降到 z=−0.40(flap 尖 −0.17m)；(b) Step 2 规划加"关节空间路径与纸箱 keep-out 间距"检查(path_clearance)，选无碰撞分支；(c) Step 2 跟踪阶段启用两纸箱 keep-out('AB')；(d) tilt-in 前 rollout 门控，不可跟踪就 MotionFailed 而不去撞纸箱。
- 结果(seeds 0–19): M 物体 15/15 全部落箱+放 pad 成功；S 物体 0/5：门控正确拒绝(tilt-in path not trackable)，纸箱未被碰。总计 15/20。
- S 失败原因: S 较短(L=0.135)，在深坑(−0.40)里 TCP 更低、更靠近底座，路径不可跟踪。下一步: 给 S 纸箱 A 一个垫高(riser)。
#### 整改 (7) 本轮最终统计 (Steps 1–4, 视觉闭环, F1/F2 关闭; experiments/run_batch.py)
配置: 传送带 z=−0.40; 纸箱 A 垫高 4cm(riser); tilt 门控阈值 18mm; Step 2 分支需通过路径间距检查。
- 调参用种子 0–19: Step3 16/20、Step4 16/20 (M 物体 15/16 左右; 失败: 0(M 斜靠)、6(S 斜靠)、9、14(S 路径不可跟踪→门控拒绝，纸箱未被碰))。
- **留出种子 20–39: 10/20**，失败全部是 S 物体(→纸箱 A): 2 个被门控拒绝，其余 8 个释放后斜靠(rel z≈0.079, flat=False)；M 物体在留出集上无失败。
结论: M→B 通路基本可靠(调参集 15/15 与留出集均无失败，M 失败仅 seed 0 一例)；S→A 通路仍是主要缺陷(≈25–40%)，且调参集成绩对留出集有过拟合(80%→50%)。
已确认的修正点(来自评审): Step 3/4 闭环(估计纸箱位姿/物体 y)、tilt 前门控、Step 2 分支路径间距检查、判据改纸箱系 —— 这些让 20/20 流程无异常崩溃，失败变为"可解释的物理失败或安全拒绝"。
**仍未做/待办**: S→A 斜靠问题(release 后按压整平对 S 无效，需看 A 的几何：垫高后箱深/flap/间隙)；F1/F2 恢复与监测；FSM；HUD；日志；Step 5/6；实验与图。
#### 整改 (8) S→A 攻克 + 新 40 种子统计 (seeds 0–39, riser A=0.10, tilt 网格含 x_extra≤0.04)
根因(S 斜靠): S 的倾覆角小(atan(hz/hx)≈20°)，释放时物体若悬空 3–5cm 掉落后弹回竖直，站在棱边上；且深坑里 S 的 TCP 过低、路径不可跟踪。
改动: ①纸箱 A 垫高(riser)到 0.10m，使 S 可达；②tilt 末段增加"下放到底边触地再释放"(z_extra)；③释放后机械臂先移出相机视野，用 marker 朝向判断是否平躺(item_flat_in_carton)，不平躺则推顶边(topple)；④plan_pick 加入"从该悬挂分支能否到达目标纸箱"的离线检查(_tilt_reachable)，纸箱位姿只在开局臂不挡视野时观测并冻结(此前被遮挡帧带偏 3.8cm，曾导致规划失败)；⑤tilt 参数网格共用且阈值一致。
结果 (40 种子): Step3 31/40，Step4 29/40 (72.5%)；**S 13/15 (87%)，M 16/25 (64%)**。
⚠ M 相对之前(留出集无失败)明显退化: 失败多为物体入箱但在箱上方/箱外(rel z 0.14–0.19, flat=True)或纸箱被推走 0.2–0.4m(seeds 16,19,20,22,25,26,39)。怀疑是 x_extra 增大到 0.04 使物体靠近远壁/翻到壁外，以及 topple 推送过大。待后续修复。
#### Step 5 进展记录 (flap 折叠) —— 未完成
已查明:
1. minor flap 被打向外翻 ≈126°(关节上限)发生在 Step 3 释放物体时和 settle_item 期间(物体落入/按压碰到)，不是搬运阶段。把 minor 初始放到 126° 反而让物体落到向外的 flap 上滑出(Step 3 失败)，已回退到 90° 初始。
2. 纸箱在 Step 3–4 后会被推走 5–10cm(seed0: y +0.095, yaw 13°)；因此 Step 5 必须在机械臂移出视野后重新观测纸箱位姿。已实现 reobserve_cartons(gate 0.20)，纸箱位姿估计误差≈1cm、yaw≈0.5°(对照真值 (0.075,0.375,13.0°) vs 估计 (0.079,0.379,10.9°))。
3. 第一版扫掠失败的根因: (a) a0 从 88° 开始，无法处理外翻的 flap → 改为 minor 从 132° 开始; (b) 指尖从上方直接下降会压在外翻 flap 的上表面(把纸箱压翘/拖走) → 改为先到 flap 尖外侧(d=flap 长+7cm)，再沿 flap 外表面滑入; (c) 纸箱估计误差 1.8cm 超过指尖与 flap 间距(5mm) → 改为接近阶段按 F/T 接触(1.5N)定位，再用法向力导纳(3N)沿弧线推; (d) 原 flap 铰链只有 0.02Nm 摩擦、且弹簧把 flap 拉回 90° → 改为 dead-fold: 摩擦 0.12Nm、刚度 0(折到哪停在哪)。
当前状态: 双臂镜像扫掠可以把两个 minor 从 126° 推到约 88–90°(竖直)，但没能继续折到 <12°，且推送过程中纸箱会被带走(最后一次试验纸箱被推出传送带)。尚未解决: (1) 折过竖直后继续下压的接触策略; (2) 推 flap 时纸箱的定位约束(真实产线有侧导板/夹持；可加固定侧挡板或用另一臂压住纸箱)。
注意: M→B 在 40 种子统计中为 64%(退化)，Step 5 的验证样本因此偏少；建议先恢复 M 通路再继续 Step 5。

#### M 通路回归排查 (夹取禁入区修复) —— 结果: 未恢复, S 反而变差
1. 根因(已证实): 纸箱 A 垫高 10 cm 后, `edge_pinch` 里的 "AB" 禁入区挡住右臂, 右爪停在目标前约 2 cm, 夹空(夹爪间隙 2.5 mm)。此前所有种子(包括 S 成功的)实际都只有左爪夹持; M 物体重(含配重约 1 kg), 单爪搬运中滑落。证据: 接触列表里只有 left/ 的 pad; 关禁入区后 at-pinch 误差 0.000 m, 间隙 55 mm。
2. 修复: `edge_pinch` 的接近/夹紧阶段 `set_target_carton(None)`, 夹紧后再设 "AB" 进入抬起/悬挂。新增 "at-pinch err" 日志; dev_s2a.py 加 `--trace`。
3. 40 种子批量(out/batch40_nokeep.txt): Step3 20/40, Step4 19/40。S: Step3 4/15, Step4 3/15 (此前 13/15); M: Step3 16/25, Step4 16/25 (与此前持平)。种子 8 单例由失败变成功, 但 M 整体没改善, 失败种子换成 2,3,4,7,10,13,29,31,33 等。
4. 解读: 之前对 S 的整套调参(垫高、tilt 参数、topple)是在"只有左爪夹持"的状态下做的, 双爪夹持改变了悬挂姿态/受力, S 路径需要重新验证; M 的剩余失败(如 29、31: 物体在纸箱外 y≈+0.15)是另一类原因, 尚未诊断。
5. 状态: 修复本身物理上正确(两爪都夹住是设计本意), 暂保留; 但总成功率 19/40 低于修复前的 29/40, 需要接着查 S 的新失败原因, 或确认哪些步骤依赖了单爪夹持。夹取后尚无"两爪都夹到"的检查(F1 恢复要用)。

#### Stage 1 (按 ENGINEERING_SOLUTION.md 的结构修复) —— 2026-11-28
改动:
1. 工位: 每个纸箱加低矮导轨(高 4.5 cm, 间隙 6 mm) + 出料端可降挡停(mocap 体 gateA/gateB, Step 6 用); config `cartons.nest`。major 由 flap holder 撑开 `major_open_deg: 125`(铰链上限 126°)。
2. 控制: 删除 `ArmCtrl.track()` 在 QP 无解时丢掉碰撞约束重解的 fallback; 现在原地保持, 连续 >1 s 抛 `TrackInfeasible(MotionFailed)`。
3. 碰撞一致: 新增 keep-out 模式 'links'(两个纸箱只挡连杆), 用于夹取接近/夹紧; 抬起/悬挂用 'AB'; `plan_pick` 的悬挂 rollout 也在 'AB' 下做(与执行一致)。keep-out 按 flap 实际角度建模(主体+张开 major 外倾), minor 单独两块(`keepout{A,B}_m±1`)。
4. 夹持自检: `check_grip` 在夹紧后、悬挂后检查两爪间隙 ∈ [0.6, 1.2]×物体厚度, 否则抛 `GripLost`(F1 恢复入口)。
5. Step 3: `touch_down`(F/T 合力上升 >3 N 判定底边触底, 最多下探 6 cm) 后才张爪; 张爪后 `follow_through` 让张开的手指沿倾斜弧线再转 30°, 把物体推过倾覆角。底边位置改为贴近近侧箱壁(hz+0.015), x_extra 网格缩为 0–0.02, 倾角候选 40/35/30/25°。
6. 布局: 纸箱 A 中心 (0.15, −0.28), 垫高 0.05(原 (0.12,−0.28), 0.10)。

偏离评审方案之处(有依据):
- 50–60° 大倾角放不下: 纸箱只比物体宽 6 cm, 顶边捏持时夹爪本体在 60° 会伸出远侧箱壁约 8 cm。改为 ~30° + 触底 + follow-through。
- minor 上限没有收到 100°(以前试过会让 Step 3 变差), 保持 126°。
- `attach` 未改: 位置本来就用两 TCP 中点; M "挂在 +y 侧壁"(seed 29 等)在新布局下直接成功, 根因应是之前单爪夹持/flap 内倾。
- 排查中查到的真实根因: (a) 垫高 0.10 时右臂 wrist_2/wrist_1 扫到 A 的 flap(所以只能 'links' + 降垫高); (b) S 的倾斜规划失败是**两臂互碰**(左前臂与右上臂距离 4 mm), 不是纸箱禁入区 → 把 A 往 +x 移 3 cm。

结果(视觉闭环, F1/F2 关):
| 种子 | Step3 | Step4 | S | M | qp_hold>0 |
|---|---|---|---|---|---|
| 0–39(调参用) | 36/40 | 36/40 (90%) | 13/15 | 23/25 | 0 |
| 100–139(新种子) | 33/40 | 33/40 (82.5%) | 18/22 | 15/18 | 1 |
纸箱位移全部 <1 cm(导轨有效); 此前 0.2–0.6 m。

剩余失败分类(8 个 + 调参集 4 个):
- 规划失败, 两臂互碰(1, 9, 126, 135): 结果对时序敏感(同一种子 dev 脚本能过, 批量不过)。
- M 斜靠远侧壁(22, 31, 136, 106: rel x≈+0.09, z≈0.094): 底边/follow-through 让 M 推得过远或底边离近壁太远, 待查。
- S 未躺平(120, 123)。
- 103: `TrackInfeasible`(新机制按预期中止, 没有撞箱)。
结论: 新种子 82.5%, 未达 Stage 1 的 ≥90% 目标。

## 自动实验记录
（由 experiments/record.py 自动追加；code 为源码哈希）

### 2026-11-28 23:03 run_batch seeds 100..139 (code: 整理前版本，D22+D23；自动标签 cbeb73a8 有误，已手工更正)
- Steps 1-4: step3 40/40, step4 40/40 (100%); M 18/18, S 22/22
- failures: none
- raw: out/batch_100_40_centering.json（这组种子参与了本轮失败诊断，不能算留出集）

### 2026-11-28 23:15 run_batch seeds 200..239 (code cbeb73a8)
- Steps 1-4: step3 40/40, step4 40/40 (100%); M 22/22, S 18/18
- failures: none
- raw: out/batch_200_40.json

### 2026-11-29 01:21 run_batch seeds 200..223 (code 768a5429)
- Steps 1-6 (F1/F2 off): sealed+correct carton 12/24 (50%); step3 22/24, step4 22/24; M 9/10, S 3/14
- failures: 200(S: MotionFailed: flap sweep jammed (179 N) at alpha 31 deg), 201(S: MotionFailed: flap sweep jammed (232 N) at alpha 29 deg), 202(S: MotionFailed: flap sweep jammed (157 N) at alpha 84 deg), 207(S: MotionFailed: flap sweep jammed (311 N) at alpha 132 deg), 210(S: MotionFailed: flap sweep jammed (65 N) at alpha 32 deg), 211(S: MotionFailed: flap sweep jammed (226 N) at alpha 132 deg), 212(S: MotionFailed: flap sweep jammed (112 N) at alpha 29 deg), 214(S: MotionFailed: flap sweep jammed (248 N) at alpha 132 deg), 217(M: not sealed: closed), 221(S: MotionFailed: flap sweep stalled at 0.81), 222(S: MotionFailed: flap sweep jammed (230 N) at alpha 30 deg), 223(S: MotionFailed: flap sweep jammed (175 N) at alpha 28 deg)
- raw: out/batch_200_24.json

### 2026-11-29 02:18 run_batch seeds 200..223 (code 33b02869)
- Steps 1-6 (F1/F2 off): sealed+correct carton 22/24 (92%); step3 24/24, step4 24/24; M 8/10, S 14/14
- failures: 208(M: MotionFailed: flap sweep jammed (750 N) at alpha 104 deg), 220(M: MotionFailed: flap sweep jammed (750 N) at alpha 104 deg)
- raw: out/batch_200_24.json

### 2026-11-29 03:59 run_batch seeds 300..339 (code f0b80abd)
- Steps 1-6 (F1/F2 off): sealed+correct carton 37/40 (92%); step3 39/40, step4 39/40; M 10/13, S 27/27
- failures: 304(M: not sealed: closed), 329(M: not sealed: closed), 338(M: MotionFailed: IK failed for ['left', 'right'])
- raw: out/batch_300_40.json

### F1 恢复场景验证(task_fsm,Sonnet 5.5 会话)
- 修复:`fsm/pipeline.py` 漏了 `pick_and_pack` 别名,第一轮四个场景因 ImportError 没跑起来,已补上并重跑。
- 桌面掉落(掉在传送带上游桌面):seed 303 `--f1-at 2` 和 seed 301 `--f1-at 1` → 夹爪驱动恢复约 9 s → "item found on the table -> re-enter Step 1" → 完整跑完 Steps 1–6,`sealed carton check closed=True`,物体在纸箱内。
- 纸箱内掉落(Step 3 倾倒途中):seed 303 `--f1-at 11/13/15/18` 均检测到 `jaw left the item`(STEP3)→ 驱动恢复 3.6 s → "assume it is in the carton: flatness check" → SETTLE → item settled → pad placed,`step3 True`(4/4)。这几个只跑到 Step 4(`--until 4`),Steps 5–6 的恢复后封箱未测。
- 井上方掉落:seed 303 `--f1-at 9` 和 `--f1-anywhere --f1-at 8` → `TaskAbort: item lost in the well`,按设计作为失败案例。注意 `--f1-at 9` 落在 Step 2 悬挂阶段,与井场景同类,不能当纸箱场景。
- 未做:F2 WAIT_SENSOR 验证、故障开启的 10 次批量、消融。

### 2026-11-29 12:58 run_batch seeds 400..409 F1 F2 (code e44e4de5)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 0/10 (0%); step3 0/10, step4 0/10; M 0/5, S 0/5
- failures: 400(M: MotionFailed: no trackable and collision-free pick branch), 401(S: MotionFailed: no trackable and collision-free pick branch), 402(M: TaskAbort: item lost in the well between the cartons (no pinchable edge on the conveyor floor)), 403(M: TaskAbort: item not found after the grip fault), 404(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 405(S: MotionFailed: no trackable and collision-free pick branch), 406(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 407(S: TaskAbort: item not found after the grip fault), 408(S: TaskAbort: item not found after the grip fault), 409(S: TaskAbort: item lost in the well between the cartons (no pinchable edge on the conveyor floor))
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 13:21 run_batch seeds 400..409 F1 F2 (code 359393ed)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 7/10 (70%); step3 7/10, step4 7/10; M 3/5, S 4/5
- failures: 401(S: MotionFailed: no trackable and collision-free pick branch), 404(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 406(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable))
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 13:30 run_batch seeds 400..409 F1 F2 (code 92e322f0)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 9/10 (90%); step3 9/10, step4 9/10; M 5/5, S 4/5
- failures: 401(S: MotionFailed: no trackable and collision-free pick branch)
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 13:36 run_batch seeds 400..409 F1 F2 no-recovery (code 92e322f0)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 6/10 (60%); step3 6/10, step4 6/10; M 3/5, S 3/5
- failures: 401(S: GripLost: grip check failed at pinch: {'left': np.False_, 'right': np.False_}), 404(M: GripLost: grip check failed at hang: {'left': np.False_, 'right': np.False_}), 406(M: GripLost: grip check failed at hang: {'left': np.False_, 'right': np.False_}), 409(S: MotionFailed: flap sweep jammed (77 N) at alpha 42 deg)
- raw: out/batch_400_10_f1_f2_norec.json

### 2026-11-29 13:41 run_batch seeds 400..409 F2 ablate=nofilter (code 92e322f0)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 9/10 (90%); step3 9/10, step4 9/10; M 4/5, S 5/5
- failures: 400(M: MotionFailed: no trackable and collision-free pick branch)
- raw: out/batch_400_10_f2_nofilter.json

### 2026-11-29 13:47 run_batch seeds 400..409 ablate=noadm (code 92e322f0)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_noadm.json

### 2026-11-29 13:51 run_batch seeds 400..409 F2 F2-persistent (code 92e322f0)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 3/10 (30%); step3 3/10, step4 3/10; M 1/5, S 2/5
- failures: 400(M: GripLost: grip check failed at pinch: {'left': np.True_, 'right': np.False_}), 403(M: MotionFailed: IK failed for ['left', 'right']), 404(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 405(S: MotionFailed: slide-to-edge: contact lost too often), 406(M: TaskAbort: item lost in the well between the cartons (no pinchable edge on the conveyor floor)), 408(S: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 409(S: MotionFailed: IK failed for ['left', 'right'])
- raw: out/batch_400_10_f2_persist.json

### 2026-11-29 13:58 run_batch seeds 400..409 ablate=noadm (code d6ee2d0f)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 0/10 (0%); step3 10/10, step4 10/10; M 0/5, S 0/5
- failures: 400(M: MotionFailed: flap sweep jammed (79 N) at alpha 0 deg), 401(S: MotionFailed: flap sweep jammed (69 N) at alpha 0 deg), 402(M: MotionFailed: flap sweep jammed (72 N) at alpha 0 deg), 403(M: not sealed: closed), 404(M: MotionFailed: flap sweep jammed (72 N) at alpha 0 deg), 405(S: MotionFailed: flap sweep jammed (73 N) at alpha 0 deg), 406(M: MotionFailed: flap sweep jammed (76 N) at alpha 0 deg), 407(S: MotionFailed: flap sweep jammed (78 N) at alpha 0 deg), 408(S: MotionFailed: flap sweep jammed (71 N) at alpha 0 deg), 409(S: MotionFailed: flap sweep jammed (73 N) at alpha 0 deg)
- raw: out/batch_400_10_noadm.json

### 2026-11-29 14:03 run_batch seeds 400..409 F2 F2-strong (code d6ee2d0f)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 8/10 (80%); step3 8/10, step4 8/10; M 4/5, S 4/5
- failures: 400(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 409(S: MotionFailed: IK failed for ['left', 'right'])
- raw: out/batch_400_10_f2_strong.json

### 2026-11-29 14:08 run_batch seeds 400..409 F2 ablate=nofilter F2-strong (code d6ee2d0f)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 7/10 (70%); step3 8/10, step4 8/10; M 3/5, S 4/5
- failures: 400(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 404(M: not sealed: closed), 409(S: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable))
- raw: out/batch_400_10_f2_nofilter_strong.json

### 故障批量实验汇总(seeds 400–409,同一组 seed 配对;Sonnet 5.5 会话)
- **D37 F1 窗口收紧**:`_over_support` 对桌面要求物体中心 z<0.10 m(低位),否则边缘悬挂(z≈0.23)时松手会掉进井里或竖立在桌边(第一次 F1+F2 批量 0/10 的原因,F1 单独 2/10)。窗口上限 12 s(实测累计保持时间 13–22 s,保证每次触发)。
- **D38 `reset_item` 保留尺寸类别**:同一物体重抓时不重新估 footprint(歪着掉在桌上投影变小,S/M 误判 → SKU unresolved,seeds 404/406)。
- **D39 消融开关**:`run_batch --ablate nofilter|noadm`、`--f2-persistent`、`--f2-strong`;`skills.FORCE_CONTROL=False` 让下压和 flap 扫掠开环(旧的 `control.admittance.Admittance` 实际无人调用,第一版 noadm 消融无效,已作废)。

| 配置 | 成功(封箱+正确纸箱) | 主要失败原因 |
|---|---|---|
| 主实验 F1+F2,有恢复 | **9/10** | 401:重抓时 IK 无可行取件分支(F2 单独也会出现) |
| F1 单独(收紧窗口) | 9/10 | 404 掉进井,按设计中止 |
| F2 单独 | 9/10 | 401 同上 |
| F1+F2,无恢复 | 6/10 | 桌面阶段掉落 → GripLost(401/404/406),409 flap 卡死;掉进纸箱的 F1 不致命,开环流程照常完成 |
| F2 单独,无滤波/门控/投票 | 9/10 | 与有滤波同水平 → 默认强度的 F2 区分不出滤波的作用 |
| F2 强(p_gb .35, p_bg .30),有滤波 | 8/10 | 400 SKU 未解析;409 IK |
| F2 强,无滤波/门控/投票 | 7/10 | 400/409 SKU 未解析,404 未封箱;差距只有 1 次 |
| 无力控制(下压、flap 开环) | **0/10** | 9 次 flap 扫掠卡死(70–79 N),1 次未封箱 |
| F2 持续损坏(persistent_bad) | 3/10 | 无法读 SKU / IK / 丢接触;作为失败案例 |

诚实结论:恢复逻辑 +30 个百分点(6→9);力控制是决定性的(10→0);滤波/投票在默认强度 F2 下无可测收益,强 F2 下仅 +1/10,样本太小,报告里不宜夸大。F1 掉进纸箱时开环流程仍可完成,所以"无恢复"不会塌到 0。
- 未做:F2 的 WAIT_SENSOR 暂停监视器没有被 Gilbert–Elliott 链触发过(坏帧连续 <1 s),需单独的长时间掉帧场景;失败案例 F1 超过重试上限;HUD / 日志 / 图 / main.py / environment.yml。

### F2 暂停监视器验证(WAIT_SENSOR)
- 新增 `FaultModel.blackouts`(相机整段掉线,记录 `F2_blackout_start/end`)和 `dev_run --f2 --blackout T0 T1`。Gilbert–Elliott 链的坏帧都 <1 s,到不了暂停阈值,所以单独做了长时间掉线场景。
- seed 402,Step 1 期间黑屏 4–7 s:t=4.94 `PAUSE WAIT_SENSOR`(1 s 超时)→ t=7.04 `RESUME` → 滑到边、捏取、`step3 True`。对照无故障 run 同样 `step3 True`,Step 1 延后约 2 s。
- 黑屏 4–60 s:t=4.94 PAUSE,25 s 左右 `TaskAbort: camera down for more than 20 s`,`step3 False`(按设计中止,作为失败案例)。
- 监视器仅在 Step 1 开启(`camera_needed`);后续步骤靠夹爪里程计与 FK 追踪,不依赖相机。

### HUD / 日志 / 图 / main.py(Sonnet 5.5 会话)
- 新增 `viz/recorder.py`(HUD 视频 `run.mp4` + `run.npz` + `run_events.json`)、`viz/plots.py`(`fig_traj3d.png` 3D 末端轨迹含故障点、`fig_errors.png` 机器人-目标位姿误差/物体估计误差/受力、`fig_keyframes.png` 每个步骤切换的关键帧)、`main.py`、`environment.yml`。
- HUD:左上 `Current Step: <步骤> [FSM 状态]`、`Uncertainty Triggered: NO / YES - F1 grip loss / F2 jitter|drop|misread|blackout / recovering from grip fault`(故障标签事件后保持 1.5 s)、时间、物体 S/M 与 SKU 朝向。视频 12.5 fps(每 4 个控制 tick 一帧,实时速度)。
- 机器人-目标误差 = TCP 与技能正在跟踪的笛卡尔目标之差(`ArmCtrl.last_target`,0.1 s 内刷新过才记录,关节空间运动记为空)。稳定跟踪段 <1–2 mm / <1°,接触推压段(flap 扫掠、推送)几 mm。第一版用"指令关节 vs 实测关节"的 FK 差,实际是指令超前量(100+ mm),已作废。
- 物体估计误差(估计 vs 真值)只供参考:物体被夹持/落入纸箱后估计按设计冻结,误差会漂到几十 mm,不代表感知精度。
- 已录制:`out/demo_402`(F1+F2,有恢复,seed 402,207.7 s,封箱成功,F1 在 49.6 s 掉入纸箱 → carton_settle 恢复)、`out/ablate_norec`(同 seed 无恢复:仍成功,F1 落在纸箱里不致命)、失败案例 `out/fail_well`(seed 303,F1 在井上方 33.2 s → `TaskAbort item lost in the well`)、`out/fail_blackout`(相机 4–60 s 掉线 → 25 s `TaskAbort camera down for more than 20 s`)。
- 未做:F1 超过重试上限的失败案例;一次 Linux/Windows 无头运行;报告/视频本身。

### 2026-11-29 15:27 run_batch seeds 400..409 F1 F2 (code ac6ec5c8)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 7/10 (70%); step3 7/10, step4 7/10; M 3/5, S 4/5
- failures: 400(M: MotionFailed: slide-to-edge did not converge), 404(M: TaskAbort: item not found after the grip fault), 407(S: MotionFailed: slide-to-edge did not converge)
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 15:39 run_batch seeds 300..319 (code ac6ec5c8)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 17/20 (85%); step3 18/20, step4 18/20; M 6/8, S 11/12
- failures: 302(M: MotionFailed: slide-to-edge did not converge), 304(M: not sealed: closed), 316(S: MotionFailed: slide-to-edge did not converge)
- raw: out/batch_300_20.json

### 2026-11-29 15:46 run_batch seeds 400..409 F1 F2 (code ebca2e3b)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 9/10 (90%); step3 9/10, step4 9/10; M 5/5, S 4/5
- failures: 401(S: MotionFailed: no trackable and collision-free pick branch)
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 15:58 run_batch seeds 300..319 (code ebca2e3b)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 19/20 (95%); step3 20/20, step4 20/20; M 7/8, S 12/12
- failures: 304(M: not sealed: closed)
- raw: out/batch_300_20.json

### 2026-11-29 16:06 run_batch seeds 400..409 F1 F2 (code f672b07c)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 9/10 (90%); step3 9/10, step4 9/10; M 4/5, S 5/5
- failures: 402(M: MotionFailed: slide-to-edge did not converge)
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 16:18 run_batch seeds 300..319 (code f672b07c)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 17/20 (85%); step3 19/20, step4 19/20; M 6/8, S 11/12
- failures: 304(M: not sealed: closed), 309(M: not sealed: closed), 317(S: MotionFailed: slide-to-edge did not converge)
- raw: out/batch_300_20.json

### 2026-11-29 16:34 run_batch seeds 400..409 F1 F2 (code 68d794b0)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 16:57 run_batch seeds 300..339 (code 68d794b0)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 34/40 (85%); step3 40/40, step4 40/40; M 12/13, S 22/27
- failures: 301(S: not sealed: closed), 309(M: not sealed: closed), 312(S: MotionFailed: flap sweep jammed (110 N) at alpha 104 deg), 317(S: not sealed: closed), 327(S: not sealed: closed), 332(S: not sealed: closed)
- raw: out/batch_300_40.json

### 2026-11-29 17:14 run_batch seeds 400..409 F1 F2 (code 1d71f88e)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 9/10 (90%); step3 10/10, step4 10/10; M 4/5, S 5/5
- failures: 406(M: not sealed: closed)
- raw: out/batch_400_10_f1_f2.json

### 2026-11-29 17:35 run_batch seeds 300..339 (code 1d71f88e)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 38/40 (95%); step3 39/40, step4 39/40; M 11/13, S 27/27
- failures: 329(M: not sealed: closed), 338(M: MotionFailed: IK failed for ['left', 'right'])
- raw: out/batch_300_40.json

### seed 401 修复(F2 下"滑到边"提前结束 → 夹爪下没有悬空边,捏取落空)
- **根因**:相机丢帧 + 标记被手指遮挡期间,卡尔曼滤波按恒速外推,估计比真实物体多走 4–22 cm(401:真值 x=0.378,估计 0.334 就判定"超出桌沿 4.4 cm"并结束滑动,实际只超出 3 mm;F1+F2 下外推 3 秒跑出 22 cm 并触发 gate 锁死)。
- **D40 滑动终止要新观测**:`slide_to_edge` 只有在最近 0.3 s 内有被接受的测量(`FRESH_S`)才允许判定"到边";标记被遮挡超过 3 s(`STALE_TRUST_S`)才接受预测值,否则会死锁(第一版直接停拖,干净 seeds 302/316/317 滑动不收敛)。
- **D41 控制输入进过程模型**:`ItemEstimator.nudge(dx, dy)`——拖动时物体跟着手指走,每个 tick 按手指指令位移推进估计,观测纠正打滑;替代"靠速度状态外推穿过遮挡"。
- **D42 gate 锁死恢复**:`_regain`——连续 4 帧(1.5 s 内)被拒绝但彼此一致(空间离散 <12 mm、偏航 <6°)说明是滤波错了而不是观测错了,用这些观测重新初始化;孤立坏帧(抖动/误读)彼此不一致,仍被拒绝。
- **试过并放弃**:速度状态指数衰减(τ=0.4 s)。能压住外推,但干净 300–339 掉到 34/40(Step 6 的 major 弹回 93–97°);A/B 关掉衰减后 6 个失败 seed 里 5 个恢复,所以删除。机制没查清(可能改变了 Step 4/5 时 attach/detach 之后的估计),留作已知未解。
- **结果**:seed 401(F1+F2、F2 单独)通过;F1+F2 400–409 **9/10**(406 major 弹起,已知偶发);干净 300–339 **38/40**(95%,基线 37/40;失败 329 major 弹起、338 IK 失败,Step 3/4 为 39/40)。

### 2026-11-29 23:47 手工汇总 run_batch(--no-record)seeds 300..339 与 400..409 (code 8983ecd4)
- 干净 300–339:38/40(失败 332(S) not sealed: majors 95.6/93.8°;338(M) IK failed)
- F1+F2 400–409:10/10
- raw: out/batch_300_40.json, out/batch_400_10_f1_f2.json

### 2026-11-30 00:22 run_batch seeds 300..339 (code 49200bed)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 38/40 (95%); step3 39/40, step4 39/40; M 12/13, S 26/27
- failures: 332(S: not sealed: closed), 338(M: MotionFailed: IK failed for ['left', 'right'])
- raw: out/batch_300_40.json

### 2026-11-30 00:29 run_batch seeds 400..409 F1 F2 (code 49200bed)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f1_f2.json

### 2026-11-30 01:06 run_batch seeds 300..339 (code 32873241)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 39/40 (98%); step3 40/40, step4 40/40; M 13/13, S 26/27
- failures: 332(S: not sealed: closed)
- raw: out/batch_300_40.json

### 2026-11-30 01:12 run_batch seeds 400..409 F1 F2 (code 32873241)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f1_f2.json

### 2026-11-30 02:34 run_batch seeds 300..339 (code 14a52599)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 38/40 (95%); step3 40/40, step4 40/40; M 12/13, S 26/27
- failures: 317(S: not sealed: closed), 329(M: not sealed: closed)
- raw: out/batch_300_40.json

### 2026-11-30 02:40 run_batch seeds 400..409 F1 F2 (code 14a52599)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f1_f2.json

### 2026-11-30 12:18 run_batch seeds 300..339 (code 7b87d732)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 39/40 (98%); step3 40/40, step4 40/40; M 13/13, S 26/27
- failures: 332(S: not sealed: closed)
- raw: out/batch_300_40.json

### 2026-11-30 12:34 run_batch seeds 400..409 F1 F2 (code 7b87d732)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f1_f2.json

- 2026-11-30 **最终代码重录演示与失败案例**(code 7b87d732,F_HOLD=12 N,HOLD_D=2000)。全部用 `python main.py ... --out out/<名>`,每个目录含 run.mp4(HUD)、run.npz、run_events.json、fig_traj3d/errors/keyframes.png、result.json:
  - `out/demo_402`(`--seed 402 --f1 --f2`):封箱成功,208.1 s;F1 在 50.0 s 掉入纸箱 → 64.5 s carton_settle 恢复;F2 事件 101 次。
  - `out/ablate_norec`(同 seed 加 `--no-recovery`):仍成功,214.4 s(F1 落在纸箱里不致命)。
  - `out/demo_clean_300`(`--seed 300`,无故障):封箱成功,209.6 s。
  - 失败案例 `out/fail_well`(`--seed 303 --f1 --f1-anywhere`):F1 在井上方 33.3 s → 46.1 s `TaskAbort item lost in the well`。
  - 失败案例 `out/fail_blackout`(`--seed 402 --f2 --blackout 4 60`):25.0 s `TaskAbort camera down for more than 20 s`。
  - 失败案例 `out/fail_retry_cap` 在重试上限实验时已用修复后的代码录制,保持不变。
  - 重录结果与旧录制一致(时间差 <1 s)。剩下:无头运行验证、报告/视频。

- 2026-11-30 **Linux 无头验证**(code 7b87d732)。环境:Docker 容器 `python:3.13-slim`(Debian,aarch64),`apt install libosmesa6 libegl1 libgl1 libglib2.0-0`,`python -m venv` + `pip install -r requirements.txt`(从零装依赖),`MUJOCO_GL=osmesa PYOPENGL_PLATFORM=osmesa`,无显示器、无 GPU。源码拷贝不含 `out/`。结果:pytest 3/3;`python main.py --seed 402 --f1 --f2` 跑完,封箱成功,sim 208.6 s,F1 在 50.5 s 掉落 → 65.1 s carton_settle 恢复,F2 事件 101 次;run.mp4 / run.npz / 三张图全部生成(`out/linux_headless_402/`,脚本 `run_in_container.sh`)。与 macOS(208.1 s,F1 50.0 s,恢复 64.5 s)结果一致,时间差 ~0.5 s(不同平台的浮点差异),故事线相同。未测:Windows(没有环境)、x86_64 Linux(容器是 aarch64)。

### 2026-11-30 15:34 run_batch seeds 400..409 F1 F2 no-recovery (code 7b87d732)
- Steps 1-6 (F1 on, F2 on): sealed+correct carton 8/10 (80%); step3 8/10, step4 8/10; M 3/5, S 5/5
- failures: 404(M: GripLost: grip check failed at hang: {'left': np.False_, 'right': np.False_}), 406(M: GripLost: grip check failed at hang: {'left': np.False_, 'right': np.False_})
- raw: out/batch_400_10_f1_f2_norec.json

### 2026-11-30 15:40 run_batch seeds 400..409 ablate=noadm (code 7b87d732)
- Steps 1-6 (F1 off, F2 off): sealed+correct carton 0/10 (0%); step3 8/10, step4 8/10; M 0/5, S 0/5
- failures: 400(M: MotionFailed: flap sweep jammed (77 N) at alpha 0 deg), 401(S: MotionFailed: flap sweep jammed (131 N) at alpha 132 deg), 402(M: MotionFailed: flap sweep jammed (77 N) at alpha 0 deg), 403(M: MotionFailed: flap sweep jammed (104 N) at alpha 53 deg), 404(M: MotionFailed: flap sweep jammed (125 N) at alpha 56 deg), 405(S: MotionFailed: flap sweep jammed (73 N) at alpha 0 deg), 406(M: MotionFailed: flap sweep jammed (75 N) at alpha 0 deg), 407(S: MotionFailed: flap sweep jammed (78 N) at alpha 0 deg), 408(S: MotionFailed: flap sweep jammed (73 N) at alpha 0 deg), 409(S: MotionFailed: flap sweep jammed (71 N) at alpha 0 deg)
- raw: out/batch_400_10_noadm.json

### 2026-11-30 15:46 run_batch seeds 400..409 F2 F2-strong (code 7b87d732)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f2_strong.json

### 2026-11-30 15:51 run_batch seeds 400..409 F2 ablate=nofilter F2-strong (code 7b87d732)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 7/10 (70%); step3 8/10, step4 8/10; M 5/5, S 2/5
- failures: 401(S: not sealed: closed), 408(S: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 409(S: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable))
- raw: out/batch_400_10_f2_nofilter_strong.json

### 2026-11-30 15:56 run_batch seeds 400..409 F2 F2-persistent (code 7b87d732)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 5/10 (50%); step3 5/10, step4 5/10; M 2/5, S 3/5
- failures: 400(M: MotionFailed: no trackable and collision-free pick branch), 404(M: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable)), 406(M: TaskAbort: item not found after the grip fault), 407(S: MotionFailed: no trackable and collision-free pick branch), 408(S: TaskAbort: SKU unresolved (votes disagree with the footprint or the camera is unusable))
- raw: out/batch_400_10_f2_persist.json

### 2026-11-30 16:03 run_batch seeds 400..409 F2 ablate=nofilter (code 7b87d732)
- Steps 1-6 (F1 off, F2 on): sealed+correct carton 10/10 (100%); step3 10/10, step4 10/10; M 5/5, S 5/5
- failures: none
- raw: out/batch_400_10_f2_nofilter.json

- 2026-11-30 **最终代码上重跑消融**(code 7b87d732,seeds 400–409):F1+F2 无恢复 8/10(404、406 GripLost);无力控制 0/10;强 F2 有滤波 10/10、无滤波 7/10(401 未封、408/409 SKU 未解析);默认 F2 无滤波 10/10;F2 持续损坏 5/10。恢复收益 +20 点(旧代码是 +30)。**报告初稿** `report/report.md`(图在 `report/figs/`),数字全部来自上述自动记录。尚未:导出 PDF/Word、视频。
- 2026-11-30 报告导出 PDF:`report/AIR5058_final_report.pdf`(11 页,由 report/report.md → HTML → Chrome 无头打印,中文字体 PingFang;图在 report/figs/;中间文件 report/report.html 可重建)。

- 2026-11-30 **演示视频**:`report/AIR5058_demo_video.mp4`(同 `out/final_video.mp4`,约 4 分钟,1280×720,无旁白,中文字幕面板)。由 `python report/make_video.py` 用已录好的 HUD 视频(out/demo_clean_300、demo_402、fail_well、fail_blackout、fail_retry_cap)拼接:标题卡、任务卡、无故障演示(4×)、F1+F2 演示(F1 触发与恢复段实时)、定量结果表、3 个失败案例(各带 TaskAbort 说明卡)、总结卡。仅展示用,不进控制回路。

## 2026-11-30 — report/make_video.py 重构 + 上传 GitHub v0.5
- 改动:`report/make_video.py` 按 KISS/DRY 重构(抽出 `hold`/`abort_card`/`caption_panel`,去掉重复与冗余参数)。仅显示层,不影响仿真/控制/感知/状态机,无设计决策变化,PLAN.md 无需改。
- 验证:重构前后收集 5995 帧做 md5,哈希一致(2c8ae036…),时长 239.8 s;ruff 通过。
- 无新的批量实验;沿用的成功率仍是代码版本 7b87d732 上的结果(种子 400–409:10/10;种子 300–339:39/40),未重测。
- 发布:本地 git 初始化,提交并打 tag `v0.5`,推送到 https://github.com/Qingyang-Li-Edu/Air5058-Bimanual-Packing(364 个文件;`.gitignore` 排除缓存、`.claude/`、`out/final_video.mp4`)。推送需临时指定代理 `http.proxy=http://127.0.0.1:7890`(/etc/gitconfig 的 15732 端口未运行)。

## 2026-11-30 — v1 计划 §5 改写 F1/F2 + 清理 v0.5 过时文件(文档/清理,无代码与实验变化)
- PLAN_v1.md §5:F1 改为"协作工位外力碰撞"(前臂短时外力 40–80 N、0.1–0.3 s,时刻/方向/臂随机;打滑掉落由动力学自然产生;检测=关节跟踪误差/力矩残差→保护性停止→检查夹持→继续/放回重夹/重滑/中止)。理由:2F-85 自锁、断电不松爪,v0.5 的"断电 3–4.5 s 自愈 + 物体 −25 N 虚拟外力"无现实来源;UR5e 为协作机器人,ISO/TS 15066 PFL 规定碰撞后保护性停止。F2 改为 GigE 传输故障(Gilbert–Elliott 成串整帧丢失/部分丢包缺失块/读码失败 + blackout),删除整图 warpAffine 抖动(龙门架相机不会每帧平移数厘米)。强度待 Phase 1 实测标定。
- 删除(均保留在 git tag v0.5):PLAN.md(旧设计,README 改指 PLAN_v1.md)、ENGINEERING_SOLUTION.md、REVIEW_BRIEF.md、MUJOCO_LOG.TXT、experiments/archive/、out/ 顶层调试图片/pkl/批量 txt/json 与 PROGRESS 备份。保留 out/ 中 report 引用的运行目录、out/v1/ 和 report/。
- 未动:代码文件(fsm/pipeline.py 等仍被 run_batch/dev_run 引用,按 PLAN_v1 §1 由重构会话删除)。无批量实验。

## 2026-11-30 — v1.0 重构 Phase 1（分支 `refactor/v2-fragile-cell`，设计见 PLAN_v1.md）
- 改动：`config.yaml`、`sim/scene_builder.py`、`sim/world.py`、`sim/uncertainty.py`、`eval/ground_truth.py`、`tests/test_scene.py` 重写；`control/ik.py` 碰撞对与关节窗口按新工位改写，新增夹爪连杆查表 `set_grip`（控制器已知夹爪编码器，碰撞检查按真实开口）；新增 `experiments/probe_v2_reach.py`、`experiments/calibrate_crack.py`。`perception/`、`fsm/`、`control/arm_ctrl.py`、`viz/` 仍是 v0.5 代码，Phase 2/3 重写，此分支上 `main.py` 暂不能运行。
- 场景：T 型流线；来料带（逐接触点库仑牵引模型，停止时等同静摩擦）+ 光电停位；按需供箱 → 工位挡停 → 撑盖吸盘 → 压盖导轨 → 封箱机 → 线尾挡块；纸箱折痕半塑性模型（`qfrc_applied`，屈服后回弹角 25–35°）；PLATE/VASE 组合刚体 + 固定偏心质心；4 块带指孔抓取筋的 EPE 内衬。
- 实测（脚本）：PLATE/VASE 来料停在 x≈0.47/0.44；A、B 纸箱供箱 7 s 到位；折盖后经导轨大盖保持 2–3°，封箱机两种箱都贴胶成功。
- 设计修正（由探针/实测得出）：
  - 纸箱 A 内尺寸 0.12 → 0.15 m，B 0.16×0.16 → 0.16×0.22 m：2F-85 闭合后沿闭合轴约 110 mm、另一向 76 mm，抓取筋要放在夹爪外形不碰箱壁、也不碰产品槽/凹槽的位置。
  - 压盖导轨入口从 y=0.18 移到 0.22（导入段原本伸到工位上方，挡住 A 箱竖着的前小盖）。
  - Step 6 两臂不能并排各压一片大盖（指距 6–8 cm，夹爪互撞）→ 改为两臂都压接缝：左臂压前 1/4、右臂压后 1/4，左臂先撤，右臂压到纸箱前端进入导轨 3 cm 后撤。
  - 箱内松爪只张开到“厚度+12 mm”，不全开（全开 148 mm 宽，会碰箱壁）。
- F_crack 标定（`out/v1/calibrate_crack.txt`）：判据改为重量归一化峰值（10 ms 滑窗接触力 / mg < 7.0）。EPE 轻放 2.3–2.7、EPE 1 cm 4.7–5.4、硬面 3 cm 9.1。EPE 参数再调软几乎不降峰值（底部泡沫薄，会触底），未继续调。
- 可达性（`out/v1/probe_v2_reach.txt`）：VASE 全链（捏颈+侧抵、抬起、越过盖尖、侧抵手先撤、入凹槽、松爪）、PLATE 竖插入槽、两块顶垫、Step 6 两种箱全部可行（间隙 ≥ 12 mm，关节余量 ≥ 36°，无奇异）。
- **未解决**：
  1. **PLATE 夹边时纸箱若已在工位则不可行**：水平夹爪本体在桌面高度正好落在工位纸箱的位置（与远侧箱壁重叠约 5 cm），2×34 组初值与 180° 翻转都无解。纸箱停在上游 y=-0.40 时夹取与抬起可行。需要定工位顺序（见 PLAN_v1 §9 待定）。
  2. 底垫深放：差约 2 cm 到底（腕部碰到竖着的盖板）；Phase 3 用“离底 2 cm 释放”或加大撑盖角解决。
  3. PLATE 90° 俯仰竖起：从可行的夹取分支出发时两腕相距不足，需要 Phase 3 规划器选分支。
- 测试：`pytest tests` 7/7；`ruff` 对改动文件通过。

## 2026-11-30 — v1.0 Phase 1 续：预工位、新 F1/F2、撑盖角度（未完成，门禁 1 尚未全绿）
- 无 `run_batch` 批量实验（新分支上 `main.py`/`run_batch` 尚不能运行，没有 code 版本标签、没有种子区间成功率）。以下均为脚本/探针/单元测试结果。
- 设计决策变化（已写入 PLAN_v1.md §2/§4/§6/§7/§8 与 §9 的 V4、V5）：
  - V4 预工位：空箱先停 y=−0.55，右臂在此放底托，PLATE 抬起离桌后 `carton_advance` 送到中央工位；底托料仓放右侧、顶垫料仓放左侧（左臂放顶垫）。原因：PLATE 水平夹边时夹爪本体与工位纸箱重叠，工位上无解。
  - V5 撑盖角度：大盖 150°、小盖 140°（`holder_deg`、`minor_holder_deg`），所有撑开的盖在撑盖机构保持下随箱走。扫描（右臂放底垫的两条链）：100/110°、120/110° 仍 BAD；140/120° 起可行但碰撞余量贴着 4 mm，150/140° 余量最大。keepout 改为按真实撑盖方向的薄板；盖板铰链范围 2.2→2.7 rad。
- 新 F1/F2（按 PLAN_v1 §5，由另一会话改写）：`sim/uncertainty.py`、`sim/world.py` 实现 F1 前臂外力（随机臂/水平方向，40–80 N，0.1–0.3 s，80% 在夹持累计时间窗口内触发、其余在运行期随机）与 F2 GigE（整帧丢失 40%，其余帧内丢包黑块，包 2800 像素，每帧 2–8 包）；删除断电、物体外力、整图抖动、错读 ID。读码“读不出”在 v1 没有对象（物品无定位码），未实现；衰减支架微振未做。
- 世界逻辑：新增 `carton_advance`、`pre_gate`；撑盖吸盘随纸箱移动；状态位 `carton_at_prestation`。`tests/test_scene.py` 增加供箱→预工位→工位→封箱、F1 外力、F2 帧故障测试：`pytest tests` 11/11，`ruff` 通过。
- 探针 `out/v1/probe_v2_reach.txt`（改撑盖角度前的一次）：6 个姿态不可行——PLATE 抬起后俯仰 60°/90°（两腕 wrist_1~wrist_2 间隙 4 mm，镜像初值和更大分支数没有改善）、右臂放底垫两条链的就位姿态（改 150°/140° 后单独扫描为 OK，但整探针尚未重跑）。其余链（VASE 全链、PLATE 竖插入槽、顶垫、Step 6）可行。
- 进行中的实验（未出结果）：`experiments/calibrate_faults.py f2`（缺失块对朴素前景估计的位置拉偏）和 `f1`（20–120 N 外力对持物的后果）；PLATE 俯仰 gy=0.098 与大分支搜索。F1 力幅值与 F2 块强度在这些结果出来前仍是配置里的初值，不算标定完成。
- 待办：整探针重跑到 0 个不可行；PLATE 俯仰不行则在抬起后用带碰撞检查的关节空间分支切换；标定 F1/F2；然后进 Phase 2。

## 2026-11-30 — v1.0 Phase 1 续 2：PLATE 俯仰分支切换、IK 关节窗口、F1/F2 标定（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签和种子区间成功率；以下为探针/标定脚本结果。
- `control/ik.py`：`wrist_1_joint` 窗口上限 1.0 → 2.2 rad（真机限位 ±360°，57° 是 v0.5 为避翻转加的人为窗口；放宽后右臂不再被迫走肘部 178° 的折叠分支）。
- `experiments/probe_v2_reach.py`：链式规划改为束搜索；评分加入“靠近关节限位（<15°）”；PLATE 抬起姿态允许一次带碰撞检查的 MoveJ 分支切换（`movej_clear`），夹点间距 ±0.09 → ±0.098 m。结果（单独跑 PLATE 链）：pinch、lift [MoveJ 切换，路径最小间隙 22 mm]、俯仰 30/60/90° 全 OK，俯仰 90° 关节余量 15°（偏小，Phase 3 规划器要选更宽松的分支）。此前失败原因是评分不看余量，选到右臂肘部 178° 贴限位的分支，不是夹点间距。
- 设计决策变化：PLATE 取件链“抬起→俯仰”中间要有一次关节空间换分支（原假设为一条连续笛卡尔链）；PLAN_v1 §4 Step 2 的描述待在 Phase 3 写技能时补一句。
- F2 标定（`out/v1/calibrate_f2.json`，朴素“差分前景”估计，仅受损非丢帧）：偏差 >10 mm 的比例，PLATE 最大连通块 51%、VASE 最大连通块 15%；VASE “全前景像素”一行（中位数 35 mm）含传送带黑块误计，不可信。结论：包大小 2800 像素、每帧 2–8 包先不改，待 Phase 2 真实估计器出来后按“无门控是否偏夹”重标。
- F1 标定（`experiments/calibrate_faults.py f1`，`out/v1/calibrate_f1.txt`）：第一版（夹爪命令 255，即全力）40–120 N 外力只使 TCP 偏移 1–9 mm，板和瓶都没有打滑/掉落——外力幅值 40–80 N 本身没有“不处理就失败”的后果；后果取决于易碎品夹持力有多小。已改为按夹爪命令 30/60/120/255 重测（运行中，未出结果）。VASE 行“峰值 g 约 51”在 20 N 时就有，不是外力造成，疑为侧抵手指尖非指垫部分碰瓶，Phase 3 处理。F1 幅值因此仍是初值 40–80 N，未标定完成。
- 进行中：整探针重跑（`out/v1/probe_v2_reach.txt`）；门禁 1 的“0 个不可行”尚未确认。

## 2026-11-30 — v1.0 Phase 1 续 3：整探针 0 不可行；F1 第二版标定（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签和种子区间成功率。
- 整探针重跑（`out/v1/probe_v2_reach.txt`，代码：撑盖 150°/140°、wrist_1 窗口 2.2、PLATE 抬起处 MoveJ 切换、夹点 ±0.098）：**0 个姿态不可行**。门禁 1 的可达性一项通过；“纸箱经导轨到封箱机时大盖 <10°”已由 `tests/test_scene.py::test_carton_flow_and_sealing` 覆盖（大盖 2–3°）。
- F1 第二版（`out/v1/calibrate_f1.txt`，夹爪命令 30/60/120/255 × 外力 40/80/120 N × 4 方向 × 2 臂，持物为脚本关节空间夹取）：夹爪命令 30/60/120 时 PLATE 在基线就夹不住，只有 255 能夹住；VASE 命令 120/255 能夹住。夹住时 40–120 N 外力的 TCP 偏移 0.8–10 mm，打滑/倾斜/掉落比例全为 0。结论：在当前硬位置控制的 UR 模型上，PFL 量级的外力不会自然造成事故，F1 幅值 40–80 N 未达到“不处理就失败”。
- `experiments/calibrate_faults.py` 增加命令行参数（外力列表、夹爪命令列表）；正在后台加测 160/240/320/480 N（`out/v1/calibrate_f1_high.txt`，未出结果）。
- 未决（需用户拍板，见对话）：F1 后果的产生方式——更大外力（超出 PFL 量级）、碰撞触发保护性停止的急停惯性载荷（需要 Phase 3 的运动控制才能测）、或对易碎品的夹持力上限提要求。在此之前 F1 幅值仍是初值，未标定完成。

## 2026-11-30 — F1 高外力加测结果（`out/v1/calibrate_f1_high.txt`，同上脚本，未改代码）
- 夹住时外力 160–480 N、0.2 s：PLATE（命令 255）TCP 偏移 3–10 mm，打滑/倾斜/掉落 0。VASE（命令 120）：160/240 N 无打滑；320 N 12% 打滑、480 N 38% 打滑且 TCP 偏移约 100 mm；掉落始终 0。VASE 命令 255 同为 0–12%。
- 结论：只有远超协作机器人接触力限值（ISO/TS 15066 量级约 140–280 N）的 320–480 N 才开始出现打滑，仍无掉落。F1“外力碰撞”本身不会让持物失败；F1 后果需要换产生方式（待用户决定，见对话）。幅值配置仍是初值 40–80 N。

## 2026-11-30 — v1.0 Phase 1 回归修复 + Phase 2 感知（进行中，F2 重标定与探针复跑未出结果）
- 无 `run_batch` 批量实验，没有 code 版本标签；以下为单元测试和脚本结果。
- 回归修复（`config.yaml`）：`minor_holder_deg` 140° 后前小盖外撇到 y≈0.19，撞上 `y=0.16` 起的导轨入口，纸箱卡在 y≈-0.03（`test_carton_flow_and_sealing[1,2]` 超时）。`rail_y` 起点 0.22 → 0.27（斜坡入口从 y=0.21 起）。结果：`pytest tests` 11/11。整探针复跑（Step 6 的跟随点依赖导轨起点）进行中，输出 `out/v1/probe_v2_reach.txt`，未确认 0 不可行。
- Phase 2：重写 `perception/estimator.py`（`ProductEstimator`）：背景差分（调试时拍的空皮带图，`World.commissioning_frame()`）→ GigE 完整性检查（连续纯黑像素 ≥200 视为丢包，沿用上一帧前景）→ 与轨迹最吻合的连通块 → 最小外接矩形填充率（≥0.90 为 PLATE，否则 VASE）+ 5 帧多数票 → PLATE 矩形中心+长轴偏航、VASE 瓶腹外接圆（即瓶轴/瓶颈中心），射线与特征高度平面求交 → 6 维卡尔曼 + 马氏门控（chi2 11.3）+ 门控锁死重启。`robust=False` 为 `nofilter` 消融（无完整性检查、无门控、无滤波，直接用最大色块原始测量）。删除 `perception/aruco_pose.py`、`sim/markers.py`、`assets/markers/`、`camera.py` 里的扫码相机。
- 设计决策变化：（1）v1 不再有扫码相机和 SKU；形态靠轮廓填充率判，PLAN_v1 §5 的“读码读不出”无对象，未实现。（2）估计器需要调试时的空皮带背景图（`commissioning_frame`），写入 PLAN_v1 §6 待补一句。
- 测试 `tests/test_perception.py`（9 个，一次通过）：种子 0–5 形态判对、位置误差 <4 mm（PLATE 偏航 <3°）；零像素段检测；种子 2、3 每帧 6 个丢包下，稳健估计最大误差 <8 mm，`nofilter` 最大误差 >15 mm。仅为停稳皮带上的静止物体；运动中（滑边、被指尖遮挡）的估计留给 Phase 3。
- `experiments/calibrate_faults.py f2` 改为在真实估计器上跑：16 个种子 × 40 s，真实故障链，稳健 vs raw 逐帧误差分布（输出 `out/v1/calibrate_f2.txt`，运行中）。F2 缺失块参数（2800 像素/包、每帧 2–8 包、p_drop 0.4）在其结果出来前仍是初值。

## 2026-11-30 — Phase 2 估计器过程噪声修正；探针 0 不可行；F2 重标定（最终表待补）
- 无 `run_batch` 批量实验，没有 code 版本标签；以下为探针、单元测试、标定脚本结果。
- 探针（`out/v1/probe_v2_reach.txt`，`rail_y` 0.27、撑盖 150°/140°、wrist_1 窗口 2.2、PLATE 抬起处 MoveJ 切换）：**0 个姿态不可行**；`pytest tests` **20/20**（修复前 9 过 2 败，回归已修），`ruff` 通过。
- `perception/estimator.py` 改动：过程噪声 q_acc 0.05 → 1.0 m/s²（含 yaw），初始速度标准差 0.05 → 0.2 m/s。原因：首次 F2 标定（16 种子 × 40 s）里稳健估计器在前 2 s 有 1% 帧误差 >10 mm（最大 47–51 mm）：物品撞光电停位在几帧内失去 0.1 m/s，滤波器仍按匀速预测，把正确测量当离群值拒绝，直到门控锁死重启。修正后 8 个种子（0–7）逐帧检查：无一帧 >8 mm，门控 0 次误触发。
- 首次 F2 标定（修正前，`out/v1/calibrate_f2.txt` 已被覆盖重跑）里 nofilter（raw）：PLATE 7.7%、VASE 9.6% 帧误差 >20 mm，最大 186/310 mm；形态投票 42 帧错判/未决，稳健 0 帧。据此缺失块参数（2800 像素/包、每帧 2–8 包、p_drop 0.4）暂不改。修正后的 16 种子重跑已在后台运行，数字出来后补记。
- PLAN_v1 §6 的感知段已按实现重写（背景图、完整性检查、填充率分类、KF 过程噪声原因、nofilter 定义）；Phase 2 门禁 2 的“F2 下误差小于可抓取余量”以重跑结果为准。
- F2 重标定最终表（修正后，种子 0–15 × 40 s，`out/v1/calibrate_f2.txt`，真实故障链：5326 帧送达、689 帧受损、482 帧整帧丢失）：稳健估计器误差 >5 mm 的帧 0.1%、>10 mm 为 0，最大 7.0 mm（PLATE）/6.8 mm（VASE），中位数 2.4/2.8 mm，形态投票 0 帧错判；nofilter 7.7%（PLATE）/9.6%（VASE）帧 >20 mm，最大 186/310 mm，42 帧形态错判或未决。VASE 颈部单侧余量约 20 mm，稳健最大误差 6.8 mm 在余量内。Phase 2 门禁 2 通过（`pytest tests` 20/20，ruff 通过）。缺失块参数维持初值（2800 像素/包、2–8 包、p_drop 0.4）。局限：仅为停稳皮带上的静止物体；运动中、被指尖遮挡的估计留给 Phase 3。

## 2026-11-30 — Phase 3 进行中（用户要求暂停，保留进度；未提交，均在工作区）
- 无 `run_batch` 批量实验，没有 code 版本标签；以下为 `experiments/dev_run.py` 单技能跑通的结果（种子 0、1），pytest 在本轮改动后**未重跑**。
- 已落地：`control/admittance.py`（唯一导纳律，带低通）、`control/arm_ctrl.py` 重写（姿态相关的夹爪重力扣除、载荷估计、`grip_to(gap, force)`、`solve(flip_ok)`、`clearance`、keepout 随纸箱位置平移）、`control/ik.py` 增加 `min_distance`/`tool_model`（`.data` 访问留在 ik.py 以过隔离测试）、`control/motion.py`（`move_to` 路径间隙检查，不通过则经 HOME 绕行；`flip_ok`）、`fsm/context.py`（手进入来料视野时估计器 `frozen`，离开后 `resync`）、`sim/world.py`（`cmd["grip_force"]` 设夹爪力限幅，`pad_forces`）、`perception/estimator.py`（`frozen`/`resync`，冻结时不外推速度）。
- 夹持力标定（`experiments/calibrate_grip.py`）：`actuator_forcerange` 1.0→每爪垫力约 20 N，每增 1.0 约 +18 N（PLATE）；0.5 夹不住 PLATE（0 N），VASE 0.5 仍夹得住（16 N）。技能暂用 1.5，待与 F1 联合标定。
- 技能（`fsm/skills.py`）：Step 1 底垫（右臂、预工位）在 A、B 两种箱上跑通（插入件相对纸箱偏差 ≤7 mm）；关键修正：插入件按“夹持时在 TCP 系中的位姿”反推放置位姿且禁止夹爪翻转（否则插入件转 180°，B 箱曾被撞退 12 cm）；插入件做成纸箱内尺寸 −14 mm；携带高度 `SAFE_Z=0.16` 越过撑开的盖。PLATE 滑边（顶压拖动，视觉冻结+指尖运动航位推算，`SLIP_GAIN=0.75`，之后双臂回 HOME 让相机重新测量）、边缘捏取+抬起（载荷估计 4.4+3.8 N ≈ 重量 7.9 N）跑通。
- 设计变化：A 箱内尺寸 0.15×0.26 → 0.15×0.30（插槽 y 方向留 ±15 mm、x 方向 ±7 mm，插入件 y 误差实测 7 mm 超过原余量）；`rail_y[0]` 0.27→0.29；A 箱抓取筋 wx −0.027→−0.032；新增 taught 点 `plate_pinch`/`plate_hang`（`experiments/teach_plate.py`）写入 config.yaml。PLAN_v1 尚未同步这几条。
- 已知问题/待办：（1）滑边的压力有 stick-slip 振荡，物品接触力峰值 6–8 g（`g_crack`=7），已把压力降到 8 N、下降变慢，仍偶有超；（2）滑边需 2 轮（~45 s）；（3）最后一次运行 `step1` 后接 `slide` 时滑边在 4 轮后失败（单独跑 `slide` 可成功），未查清，可能与步骤 1 后右臂/估计器状态有关；（4）`hang_plate`、`insert_plate`、`touch_down` 已写但**从未运行**；（5）未写：VASE 取件/入箱、顶垫、折盖、压盖随动、FSM/恢复、HUD/视频、辅助视觉检查（箱内物品在位、合盖、F1 掉落后找物）、VASE 侧抵手碰瓶 peak g≈52 的修复、F1 夹持力限幅联合标定；（6）旧 `viz/`、`main.py`、`experiments/run_batch.py`、`fsm/task_fsm.py`、`fsm/pipeline.py` 仍是 v0.5 代码，尚不能运行。

## 2026-11-30 — Phase 3 续：滑边视觉偏差修复、VASE 技能草稿（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签；以下为 `experiments/dev_run.py` 单技能结果（种子 1，PLATE）和单元测试。恢复工作前 `pytest tests` 20/20。
- 滑边接在步骤 1 之后失败的根因：视觉估计在板悬出桌沿时偏低约 1 cm（GT x=0.405 / 估计 0.393），每轮都早停。原因是前景用“与空皮带的差异”，板悬出桌沿的阴影落在地面上被当成前景。`perception/estimator.py`：前景改为“比空皮带亮 >35（通道均值）”（阴影和丢包黑块比背景暗，不算前景）。结果：估计偏差 ~5 mm，滑边 3 轮收敛（t≈83 s，悬出约 3.5 cm，目标 4.5 cm，`OVERHANG` 0.04→0.045）。
- 副作用：丢包黑块不再变成前景，`nofilter` 的偏差变弱：`tests/test_perception.py::test_damaged_frames_do_not_pull_the_estimate[3]` 失败（nofilter 最大误差未超 15 mm），其余感知测试通过。F2 在新判据下的 16 种子重标定已在后台跑（`out/v1/calibrate_f2.txt`），出结果后再决定调包大小还是调断言，不为通过测试而放宽。`calibrate_f2` 旧表（7.7/9.6% >20 mm）对应旧前景判据，已作废。
- `sim/scene_builder.py`：瓶底凹槽半径 base_r+0.002 → +0.008（8 mm 下放间隙）。
- `fsm/skills.py` 新增（未运行）：`grasp_vase`（左手捏颈、右手指尖侧抵瓶腹、BRACE_F=2 N 导纳、一起抬 0.10 m、估计载荷）、`insert_vase`（越过盖尖、侧抵手先撤、左手单独下放、F/T 触底、松爪）；`touch_down`、`hang_plate`、`insert_plate` 仍未运行。
- `experiments/teach_plate.py` 增加 `vase_grasp` 示教点（运行中）；`dev_run.py` 增加 `vgrasp`、`vinsert`、`pinch`、`hang`、`insert`、`slide` 子命令。
- 完整 PLATE 链（step1→slide→pinch→hang→insert）因滑边 4 轮失败而没跑到后面，修复后尚未重跑。

## 2026-12-01 — F2 丢包参数调整、vase_grasp 示教点（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签。
- F2 重标定（新前景判据“比空皮带亮”，旧参数 2800 像素/包、2–8 包，种子 0–15 × 40 s，5326 帧送达、689 帧受损、482 帧丢失）：稳健估计器 >5 mm 的帧 0.1%、最大 7.0/7.1 mm（PLATE/VASE）；nofilter 偏弱：PLATE >10 mm 2.5%、最大 74.7 mm，VASE >10 mm 0.2%、最大 16.8 mm，形态投票 raw 与 robust 均 0 帧错判。VASE 颈部单侧余量约 20 mm，nofilter 的最大误差 16.8 mm 达不到偏夹，所以旧参数下 `--ablate nofilter` 不会让 VASE 失败。
- 配置改动：`faults.f2.packet_px` 2800 → 8000（单色相机 8 kB 巨型包 = 8000 像素 ≈ 12.5 行，比 RGB 假设更贴近真实），`n_lost` [2,8] → [1,4]。用 `calibrate_faults f2 16` 重测（运行中，`out/v1/calibrate_f2.txt` 暂为运行中的输出），要求 nofilter 的 VASE 受损帧出现 >20 mm 偏差、稳健仍 <8 mm 后才定稿；`tests/test_perception.py::test_damaged_frames…[3]` 的断言也等该结果再定（不为通过而放宽）。
- `config.yaml` 增加 `taught.vase_grasp`（`experiments/teach_plate.py` 输出：左手捏颈从上、右手指尖侧抵瓶腹），供 `grasp_vase` 作 IK 种子。
- 正在后台跑的 PLATE 整链（`dev_run 1 step1 slide pinch hang insert`）结果未出；`hang_plate`/`insert_plate`/`touch_down` 首次运行。

## 2026-12-01 — 调试工具、滑边调参、悬挂改连续轨迹（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签；以下为 `experiments/dev_run.py` 单技能结果（种子 1，PLATE）。
- 工作方式调整（用户要求）：长任务用会自动通知的后台机制，不用 `&` 挂后台后沉默；脚本用 `python -u` 并定期输出进度行；任务结束立即汇报。
- 新增调试工具：`experiments/devtools.py` + `dev_run.py` 参数 `--viewer`（`mujoco.viewer.launch_passive`，macOS 需 `mjpython`，本机未验证）、`--video`（`try/finally`，崩溃也保存已跑片段 mp4）、每 3 s 覆盖 `out/v1/live.png`（带 HUD）、`--save-snap`/`--from-snap`。`sim/world.py` 的 `get_state/set_state` 扩展为同时保存环境 Python 侧状态（皮带、纸箱状态、盖板折痕、故障状态、力监视窗口、夹爪力限幅），已存快照 `out/v1/snap_after_step1.pkl`、`snap_after_slide.pkl`。
- 滑边调参（从 `after_step1` 快照实测）：悬停 `HOVER_Z`=0.05，近板下降 5 mm/s，`F_PRESS` 7 N、导纳 `D`=1500、`tau`=0.03，拖动 20–35 mm/s，`SLIP_GAIN` 0.75→0.60。结果：接触力峰值 5.5 g（原 8.3 g，阈值 7），滑边约 34 s（原 84 s，2 轮）。目标 <5 g、~20 s 未达到。`F_PRESS` 降到 4.5 N 时指尖打滑严重（板位移仅为手指位移的 37%），收敛更慢，所以不取。
- 设计变化：`hang_plate` 不再在夹住板之后做关节空间 MoveJ 换分支（两手抓刚性板时 TCP 在笛卡尔空间走不同弧线会扭板），改为一条连续笛卡尔轨迹（直线 + SLERP，共用时间基）；`set_carton("A", …)` 不再在悬挂前打开。因此需要一条从捏取到悬挂的同分支链。`fsm/skills.py` 增加 `PINCH_PSI`（两手接近方向绕 z 向内/外转的偏航角，默认 0）。
- `experiments/search_plate_branch.py`（新）：对 ψ ∈ {0, ±10, ±20, 30}° 用束搜索（无 MoveJ）查 pinch→lift→俯仰 30/60/90° 是否有单一分支；结果未出（运行中）。在它出结果之前悬挂一步还不能成功；整条 PLATE 链仍未跑通到入槽。
- 2026-12-01 更正：`experiments/search_plate_branch.py` 的第一次结果（六个 ψ 输出完全相同：pinch、lift BAD，俯仰 30/60/90° OK）**无效**：脚本直接用旋转矩阵作 TCP 姿态，没经 `control.ik.pose()`（接近轴 = TCP z 轴的约定），ψ 实际没有被用到。已改为 `pose(p, R@x̂, R@ẑ)` 并确认姿态正确，重跑中（未出结果）。在它出结果之前不据此改 `PINCH_PSI`。
- 2026-12-01 `search_plate_branch` 修正后的结果（`pose()` 约定已改，ψ 生效；carton 无，gy=0.098，束宽 8）：ψ=0°：俯仰 60°/90° 不可行；**ψ=10°、20°：pinch→lift→俯仰 30/60/90° 五步全可行（单一分支、无 MoveJ），最小关节余量 18.2°/19.7°**；ψ=30°：夹取点不可行；ψ=−10°/−20°（向外张开）：俯仰起不可行。原因：两手向内收拢后腕部在俯仰中不再互相顶住。设计决策：PLATE 夹取两手接近方向向内各转 ψ=20°（取余量最大者），悬挂用连续笛卡尔轨迹，不再用 MoveJ 换分支；`taught.plate_hang` 不再使用，待删；`taught.plate_pinch` 需按 ψ=20° 重新示教。
- `experiments/teach_plate.py` 改写：`plate_pinch` 为“沿 pinch→lift→hang 链 warm-start 全部收敛、无碰撞、余量 ≥15°”的第一个候选的夹取关节配置（ψ=20°）；`vase_grasp` 同前。运行中（未出结果）；config.yaml 的 `plate_pinch` 在它出结果前仍是旧 ψ=0 的数值，`PINCH_PSI` 仍为 0，PLAN_v1 §4/§9 尚未同步。
- 2026-12-01 示教结果落地：`teach_plate` 输出 ψ=20° 的 `plate_pinch`（左 [-0.6878,-1.2218,2.4831,-1.2613,1.2321,-4.7124]，右 [-0.2494,-1.2218,2.4831,-1.2613,0.9723,-4.7124]，沿 pinch→lift→hang 链 warm-start 全部收敛、无碰撞、余量 ≥15°）；`config.yaml` 更新 `taught.plate_pinch`，删除不再使用的 `plate_hang`；`fsm/skills.py` 的 `PINCH_PSI` = 20°。尚未在仿真里验证：`dev_run 1 pinch hang insert --from-snap after_slide`（带视频，输出 `out/v1/dev_1.mp4` 和 `snap_after_insert.pkl`）正在后台运行，结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 PLATE 夹取→抬起→悬挂→入槽跑通（`dev_run 1 pinch hang insert --from-snap after_slide`，种子 1，单次运行，未做批量；视频 `out/v1/dev_1.mp4`，快照 `snap_after_insert.pkl`）：夹爪间隙 18.7 mm、载荷估计 4.4+3.8 N（板重 7.9 N）；悬挂一条连续笛卡尔轨迹（ψ=20° 的同一分支，无 MoveJ），TCP z=0.309；入槽触底力 3.3 N、下压 6 mm，GT：板直立在槽里（`item_seated` True），相对纸箱 x 1 mm、y −12 mm（槽 y 方向余量 ±15 mm），接触力峰值 5.5 g（阈值 7）。注意：从快照恢复后估计器形态票显示 VASE（快照里的投票状态混进了手臂遮挡帧）；正式流程要在手臂动作前判定形态并锁定（状态机里做）。
- `fsm/skills.py` 新增 `place_top_cushion`（左臂取顶垫放到箱内物品上；PLATE 的倒 U 槽套住板上沿，松手高度比座面高 5 mm），`dev_run` 增加 `step4` 子命令；首次运行中（`dev_run 1 step4 --from-snap after_insert`），结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 Step 4（PLATE，种子 1，`dev_run 1 step4 --from-snap after_insert`，单次运行）：左臂放顶垫成功，GT：顶垫在箱内（`inside=True`），相对纸箱 x 8 mm、y 0、z 0.145（座面预期 0.149，落在板上沿上）；快照 `snap_after_step4.pkl`。
- Step 5 折盖第一版（`fsm/skills.py`：`Flap`、`sweep`、`fold_flaps`；`dev_run` 增加 `step5`）：撑盖机构缩回后盖板回到 90°；先两只小盖（左手 +y 端、右手 −y 端），再两只大盖（左手远侧、右手近侧，指尖停在接缝 ±iy/4）；指尖始终垂直于盖板外表面（接近方向 = −外法线），沿绕铰链的圆弧从 90° 扫到 0°，法向偏移用 4 N 导纳（`Admittance` K=0）跟随；`TIP`=0.018 m（闭合指尖超出 TCP 的长度，滑边实测接触在 TCP 以下 18 mm）。首次运行中（`dev_run 1 step5 --from-snap after_step4`），结果未出；折盖是 v0.5 里最费时的一步，IK 可行性和回弹角（大盖 25–35°、小盖 15–20°）待验证。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 Step 5 首次运行失败：`dev_run 1 step5 --from-snap after_step4` 在 `fold_flaps` 的小盖预备姿态 `move_to` 处 IK 无解（左右手）。新增 `experiments/probe_fold.py`（单臂可达性：A/B 箱各盖、左右臂、倾斜 0/±20°、角度 90/60/30/0°）：结果（`probe_fold` 输出，单次、无随机种子）：大盖（±x）、−y 小盖全部可达；**+y 小盖在 90°（竖直）不可达**：倾斜 0° 时 A 箱左/右手差 57/49 mm、B 箱 20/27 mm，倾斜 +20° B 箱可达、A 箱仍差 39 mm；60° 以下都可达。即失败点是“+y 小盖从竖直起折”的单个姿态。
- `experiments/probe_v2_reach.py`：`run_chain` 增加 `return_q0`（返回最优分支的起点关节配置，供示教）。新增 `experiments/teach_fold.py`：对 A/B 箱、小盖/大盖（两种左右分工）、倾斜 {0,10,20,−10,−20,30}° 搜“90→0° 整条弧线、双手同分支”的可行链，打印起点关节配置作为示教种子；运行中，结果未出。`fold_flaps` 尚未据此修改，折盖仍未在仿真里跑通。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖整弧线搜索（`experiments/teach_fold.py`，单次、无随机种子，90→75→60→45→30→15→0°，双手同分支，束宽 6）：A 箱小盖：倾斜 0/10/−10/−20° 失败（前 2–3 个角度 BAD），**+30° 全 OK（余量 22.4°）**；A 大盖 LF（左手远侧/右手近侧）与 LN 倾斜 0° 全 OK（余量 18.4°）；B 箱小盖：+20° 全 OK（余量 11.9°）；B 大盖：LF 在 0°、±10° 第 6 个角度 BAD，−20° 才通（余量 10.2°），LN 倾斜 0° 全 OK（余量 22.1°）。取 A：小盖 30°、大盖 LF/0°；B：小盖 20°、大盖 LN/0°。
- 设计变化：折盖的手爪倾斜角（绕铰链轴）与左右手分工按纸箱型号示教，写入 `config.yaml: fold`（含各阶段第一个扫掠姿态的 IK 种子）；`fsm/skills.py`：`Flap.tcp` 增加 `tilt`，`sweep(ctx, jobs, tilt)`，`fold_flaps` 读 `cfg["fold"]`。折盖在仿真里的结果未出（`dev_run 1 step5 --from-snap after_step4` 运行中）；无 `run_batch`，没有 code 版本标签；PLAN_v1 §4 Step 5 的描述待同步。
- 2026-12-01 折盖 IK 失败的根因：左手折 +y 小盖时手爪本体拖在 +y 侧，`left/wrist_2_link` 与封箱机横梁（y=0.5、高 0.13–0.19）间隙压到 4 mm 碰撞限，目标越往外（`extra` 0 / 0.01 / 0.03 m）误差越大（6.1 / 10.5 / 18.7 mm）。另一个不一致：`fold_flaps` 运行时没有闭合夹爪（离线示教按闭合 TCP=指尖），已改为开始时 `grip_to(0)` 并等 2 s；预备点外移 +0.03→+0.01。设计变化：`config.yaml` 封箱机 `sealer_y` 0.50→0.65，压盖导轨 `rail_y` [0.29, 0.55]→[0.29, 0.72]（`exit_y` 0.85 不变）；`pytest tests/test_scene.py` 9/9。折盖在仿真里的结果（`dev_run 1 step5 --from-snap after_step4`）运行中，未出。离线探针 `probe_fold`/`teach_fold` 对 +y 小盖的“可达”结论在封箱机 y=0.5 时已包含这个碰撞，但单手/整弧线搜索里腕部离横梁的间隙没有单独检查；PLAN_v1 §2（封箱机 y=0.5）待同步。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第二次运行（封箱机移到 y=0.65 之后）：IK 已解，但 `move_to` 拒绝关节空间路径（“not collision free”）：路径上 `left/g_right_follower ~ rail1_lead` 间隙 2.0 mm（t=0.82；cur→sol 与 home→sol 均如此，cur→home 间隙 50 mm）。原因：折 +y 小盖时左手手爪（x 方向 ±38 mm）落在导轨入口斜坡（x=L.x±0.035，y≥0.23，高 0.04–0.08）上。`config.yaml` `rail_y[0]` 0.29→0.36（斜坡从 y=0.30 起），`pytest tests/test_scene.py` 9/9。代价：Step 6 压盖随动要多走一段，`probe_v2_reach` 的 Step 6 姿态（`y_c1`、`y_lift` 随 `rail_y[0]` 变）待折盖通了之后重跑校验；PLAN_v1 §2 的导轨/封箱机位置待同步。折盖仿真（`dev_run 1 step5 --from-snap after_step4`）重跑中，结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第三次运行（导轨起点 `rail_y[0]`=0.36 后，`dev_run 1 step5 --from-snap after_step4`，单次）：**小盖阶段折完**（日志 `STEP5_FLAPS: minors folded`，t=138.7 s，约 11 s），失败在**大盖阶段**的预备姿态 `move_to`（“joint-space path … not collision free”）。此前我误判为小盖阶段（只看了日志最后 8 行）；小盖预备姿态的离线检查：直线关节路径间隙 10.7 mm（>3 mm），经 HOME 两段 50/26.5 mm，是通的。小盖最终角度尚未核对（目标回弹 15–20°）。`dev_run.py`：任何技能抛异常时自动保存快照 `out/v1/snap_crash.pkl`，便于从失败时刻排查；已重跑一次以拿到大盖阶段失败前的状态，结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖大盖阶段预备姿态失败的诊断（从 `snap_crash.pkl` 离线查，单次）：小盖阶段后盖板角度：小盖 −0.2°/−0.1°（压平在指尖下，未松手回弹），大盖 90.1°/90.1°。大盖目标：左手 (0.262, 0.075, 0.083)、右手 (0.018, −0.075, 0.083)。两臂同时做关节空间直线插值：`left/g_base ~ right/g_right_coupler` 穿透 34.5 mm（t=0.13），经 HOME 也穿透（`left/forearm ~ right/g_left_coupler` −15.7 mm），预备姿态抬高 0.1/0.2 m 无帮助（−36/−56 mm）。顺序执行：先左后右两段间隙 10.9/6.4 mm（可行），先右后左 −41.1 mm（不可行）。
- 设计变化：`control/motion.py` `move_to` 增加 `order`（一只臂走完再走另一只，每段单独做 3 mm 间隙检查）；`fold_flaps` 两个阶段都用 `order=("left","right")`。仿真结果（`dev_run 1 step5 --from-snap after_step4`）运行中，未出。教训：同时摆动的两臂在姿态差很大时会互穿，Step 6 随动也要检查。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第四次运行（`order=("left","right")` 之后，`dev_run 1 step5 --from-snap after_step4`，单次）：两个阶段都跑完（t=142.2 s 小盖、154.8 s 大盖），但结果一半：近侧大盖 25.1°（右手，落在回弹区间 25–35° 边缘）、**远侧大盖 90.1°（左手没折下去）**、小盖 2.6°。逐秒调试（`dbg10`）：左手转场（t≈143–145 s，关节空间插值）扫过远侧大盖把它推到 156°、把 +y 小盖顶回 18°；右手转场经过 y=+0.09 带动近侧大盖到 101°；随后扫大盖时远侧大盖已弹回 90°，左手指尖（TCP z 0.076–0.095，盖顶 0.094）从盖上沿越过去，没有接合。原因：大盖阶段规划器把盖板当不存在（`majors_folded` 只保留箱壁），转场路径不躲盖。
- 修复（未验证）：`sim/scene_builder.py` 增加竖直 90° 的盖板碰撞体 `keepout*_maj90*`、`keepout*_min90*`；`control/ik.py` `set_carton` 增加状态 `flaps_standing`（四片竖直）、`majors_standing`（仅大盖竖直）；`fsm/skills.py` `fold_flaps` 转场时用这两个状态（不通过则 `move_to` 拒绝），扫盖前切回 `majors_folded`。重跑中，结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第五次运行（加了站立盖板碰撞体 `maj90/min90` 后，同命令，单次）：结果与第四次**逐位相同**（t=142.24/154.84 s，大盖 25.1°/90.1°，小盖 2.6°），说明碰撞体没约束到撞盖的部件。根因：`control/arm_ctrl.py` `set_carton` 里 `gripper_inside = state != "open"`，使所有非 open 状态下盖板碰撞体只对连杆生效、不含夹爪，而扫到远侧大盖的是夹爪。修复（未验证）：`gripper_inside = (state == "majors_folded")`，即只有折盖扫掠本身允许夹爪碰盖板，转场的 `flaps_standing`/`majors_standing` 把夹爪也算进去。重跑中，结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第六/七次（夹爪算进盖板碰撞体后，单次）：第六次小盖阶段右手关节空间路径被拒（t=132.9 s，`snap_crash.pkl`）；加“从上方进场”（目标抬高 0.15 m）后第七次仍被拒。离线（`dbg11`）：右手停在箱上方 (0.14, −0.098, 0.127)，要去 (0.14, −0.197, 0.079)；直线关节路径 `right/g_right_coupler ~ keepoutA_maj901`（远侧站立大盖）−25.9 mm（t=0.31），目标抬高 0.15 m 后仍 `g_right_pad1 ~ maj901` −9.1 mm。结论：起点在盖板区域内，必须先垂直抬离盖板高度。`control/motion.py` `move_to(order)` 的进场改为三步：沿 z 直线抬 0.12 m（笛卡尔差分 IK，姿态不变）→ 关节空间摆到目标抬高 0.25 m 处（间隙检查）→ 笛卡尔垂直落到目标。重跑中，结果未出；若仍不通，需回头改 `fold` 示教（倾斜角/左右分工）。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 折盖第八次（三步进场：抬 0.12 m → 目标抬高 0.25 m 的关节移动 → 笛卡尔落下；单次）：**小盖阶段折完**（t=149.5 s），大盖阶段左手被拒（t=152.0 s，`snap_crash.pkl`）。离线（`dbg12`）：左手在箱上方 (0.14, 0.093, 0.161)，目标 (0.262, 0.075, 0.083)；到抬高点的路径最差间隙 −1.5 mm 出在**静止的右手**（`right/g_right_coupler ~ keepoutA_maj901`，右手停在小盖位置，已与大盖碰撞体 4 mm 安全外皮重叠 1.5 mm，实际间隙约 2.5 mm），而检查要求整路径 ≥3 mm，于是拒绝左手的移动。修复（未验证）：`ArmCtrl.path_clear`（间隙 ≥3 mm，或不低于起点间隙 −2 mm），`move_to(order)` 改用它。重跑中，结果未出。无 `run_batch`，没有 code 版本标签。折盖链路上的要点（待写进 PLAN §4/§6）：转场要把站立盖板当障碍且夹爪也算进去；手在盖板区域内要先垂直抬起；两臂姿态差大要一只一只走；封箱机/导轨位置要避开折盖时手爪拖在后面的区域。
- 2026-12-01 折盖第九次（`path_clear` 之后，单次）：小盖阶段折完（t=149.5 s）；大盖阶段**左手移动通过**（t=152→162 s，到远侧大盖预备点），**右手被拒**（t=162.5 s，`snap_crash.pkl`）。离线（`dbg13`）：左手停在 (0.262, 0.075, 0.083)，前臂横在箱子上方；右手从 (0.14, −0.093, 0.161) 到近侧预备点 (0.018, −0.075, 0.083)，直线关节路径 `left/forearm_link ~ right/g_right_follower` −32.8 mm（t=0.26），目标抬高 0.25 m 后仍 `left/forearm ~ right/g_right_pad1` −28.7 mm（t=0.18）；路径起点两手间隙 32.6 mm，被右手的移动挤没。修复（未验证）：大盖阶段改为先右后左——`config.yaml` `fold.A.majors.order: [right, left]`，`fold_flaps` 读 `fc[name].get("order", ("left","right"))`。重跑中，结果未出。若仍不通，下一步改成“一只手完整折完一片大盖并撤回，再让另一只折另一片”。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 删除撑盖机构的可见物体（用户指出场景里大盖外侧的两根杆+橙色吸盘“不应该出现”）：`sim/scene_builder.py` 删除 `holder{±1}` mocap 体；`sim/world.py` 删除 `_holder_carriage`（随纸箱移动的吸盘）。`pytest tests/test_scene.py` 9/9。注意：盖板仍被环境里的虚拟保持力矩撑在外翻 150°（大盖）/140°（小盖），现在没有任何可见机构对应它。待用户选择：(1) 把外翻角当作出机后的初始记忆角（降到 110–120° 更自然，需重新验证底垫放置的可达性，之前 ≤120° 因右腕碰近侧大盖而失败）；(2) 保持 150° 加固定在线体上的导向板（需纳入碰撞和规划）。未选定前保持现状。
- 2026-12-01 折盖第十次（大盖阶段改先右后左，单次）：仍在 t=152.0 s 被拒（右手；`snap_crash.pkl`）。离线（`dbg13`）：此时左手仍在小盖位置 (0.139, 0.093, 0.041)，右手在箱上方 (0.14, −0.093, 0.161)；直线路径 `left/wrist_2_link ~ right/g_right_spring_link` −53.6 mm，抬高后 `left/wrist_1_link ~ right/g_base` −63.3 mm，起点间隙已是 −1.7 mm。先右后左对 A 箱大盖不成立。无 `run_batch`，没有 code 版本标签。

## 2026-12-01 — 用户拍板：折盖改为“回 HOME、从上方进入”；撑盖机构待办（未完成实验）
- 无 `run_batch` 批量实验，没有 code 版本标签。
- 用户决策：（1）撑盖机构采用方案 A（固定在线体 `line_frame` 侧边、带底座立柱的可缩回导向条/撑臂），**待 PLATE 与 VASE 主流程全部跑通之后再做**，届时统一纳入碰撞校验；现阶段保持物理层 150°/140° 不变，不降到 110–120°，不在外观上花时间。（2）Step 5 停止在箱口低位试 `order` 的顺序；**禁止**改成“单手折完一片大盖就撤回再折另一片”（大盖折痕记忆会回弹到 25–35°，Step 6 无法直接接缝压盖随动）；统一为“安全撤离清空箱口 → 回 `HOME_Q` → 从上方依次进入”。（3）两个底层 bug：`move_to(order)` 从上方进场要用 `HOME_Q` 作为种子并在不可逆运动前规划/检查完；`path_clear` 的 `min(margin, d0−0.002)` 漏洞。（4）执行规范：不用 `| tail` 憋输出（用 `| tee out/v1/<任务>.log`），等运行完在当前回合核对再汇报，汇报末尾只列“实测数值/改了哪些文件/下一步跑什么”。
- 代码改动：`control/ik.py` `min_distance` 增加 `moving/owner/pairs`（只统计含运动臂几何的碰撞对）；`control/arm_ctrl.py` `clearance` 只统计运动臂（静止臂贴着安全外皮的不再计入）、`path_clear` 恢复硬底线 3 mm，不再相对起点放宽；`control/motion.py` `move_to(order)`：抬起点 `q_up`、抬高点 `q_hi`（种子含 `[q[side], HOME_Q]`）及路径检查全部在任何运动前完成，再依次 `movel` 抬起 → `movej` → `movel` 落下；`fsm/skills.py`：`home()` 改为安全版（低位先沿 z 抬到 0.30 m、检查回 HOME 路径、再 `movej`），`fold_flaps`：每个阶段 `home()` → 等待 → `move_to` 进入 → `sweep`，小盖后再 `home()` 并等 1.5 s，`ctx.hook("minors released")`（开发钩子，`dev_run` 打印四片盖的实测角度，不进控制回路）；`fsm/context.py` 增加 `hook`；`experiments/dev_run.py` 增加 step5 的角度打印；`experiments/teach_plate.py` 清理未使用变量。
- 副作用：删除撑盖机构的两个 mocap 体后 MuJoCo 状态向量长度变了，所有旧快照（`after_step1/slide/insert/step4`）作废（`state size should equal mj_stateSize`），已重跑 `dev_run 1 step1 slide pinch hang insert step4 --save-snap after_step4`（日志 `out/v1/plate_to_step4_seed1.log`，运行中，结果未出）。`pytest tests` 19/20（`test_perception.py::test_damaged_frames…[3]`：nofilter 偏差未超 15 mm，待 F2 参数决定后处理）。
- 待办（用户的验证门）：重跑 `probe_v2_reach`（`rail_y[0]` 0.36、`sealer_y` 0.65 后 Step 6 全链可达性）；新 `fold_flaps` 跑通 seed 1 到 Step 5 结束并核查小盖回弹 2.6°（松手停留时间还是正常阻尼）与双臂接缝就位；VASE 基线首跑（seed 0：`step1 → vgrasp → vinsert → step4 → step5`）；`pytest tests` 无回归。
- 2026-12-01 PLATE 夹取回归（`dev_run 1 step1 slide pinch hang insert step4`，种子 1，单次，日志 `out/v1/plate_to_step4_seed1.log`）：夹取失败 `GripLost: left gripper gap 27.0 mm, expected about 18 mm`。逐帧（`dbg14`，从 `after_slide` 快照）：滑边结束时板偏航 **−3.5°**（旧容差 4°/2.5° 放行）、GT 板 (0.382, −0.001)；夹取时左手 TCP (0.32, 0.104, 0.005)，右手 (0.311, −0.093, 0.009)，右手间隙 18.7 mm 夹住，左手 27.1 mm 未夹住。原因：ψ=±20° 的扇入接近方向叠加板偏航，左手接近方向 −23.5°（右手 +16.5°），左夹点在板末端（y=0.103，板半长 0.11），斜着的手指把夹持压到板边外，板被夹得倾斜。此前成功的运行板偏航为 0°。结论：夹取对板偏航敏感，非随机失败。修改（`fsm/skills.py`）：滑边偏航容差 4°→2°（进入检查）、2.5°→1.5°（拖动结束）。整链重跑中，结果未出。待做：状态机里夹取失败要有恢复（张开→回 HOME→重测→必要时重新滑边再夹，≤3 次）。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 更正与修改：（1）上一条把夹取失败归因为“接近方向左右不对称”**不对**——夹取姿态在板坐标系里算，相对板始终 ±20° 对称，与板偏航无关。更可能的原因（推断，未直接观察到碰撞）：板偏航 −3.5° 时左端悬出仅约 3.1 cm（右端 4.2 cm），左手下指在 −23.5° 斜角下的最外角够到桌沿（x=0.34），TCP 下不去（z 0.005 而非 0.009）、夹不拢（间隙 27 mm）。证据只有左手 TCP 偏低。（2）滑边偏航容差收到 2°/1.5° 后整链在滑边处失败（4 轮仍不收敛，`MotionFailed: plate not at the edge after the allowed rounds`，日志同上），说明现有偏航闭环达不到该精度。（3）`fsm/skills.py`：`OVERHANG` 0.045→0.055（板深 0.16，重心仍在桌内 2.5 cm）；偏航容差放回 3°（进入检查）/2°（拖动结束）。整链（`dev_run 1 step1 slide pinch hang insert step4 --save-snap after_step4`）重跑中，结果未出；夹取通过则印证悬出不足，否则要直接查下指碰到了什么。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 滑边在 `OVERHANG`=0.055、偏航容差 3°/2° 下整链仍失败（`slide-to-edge: plate not at the edge after the allowed rounds`，4 轮不收敛，日志 `out/v1/plate_to_step4_seed1.log`），根本没走到夹取，所以“悬出不足导致夹取失败”的推断暂时没有验证。`fsm/skills.py` `slide_to_edge` 每轮开始增加一行日志 `slide round`（估计的 x、y、偏航、距目标剩余 `e_over`），重跑 `dev_run 1 step1 slide`（日志 `out/v1/slide_seed1.log`）看 4 轮里哪个量没收敛。滑边此前只在个别运行里成功过，没有多种子统计；弄清后要用几个种子各跑一遍滑边再往下。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 滑边逐轮日志（`dev_run 1 step1 slide`，种子 1，`out/v1/slide_seed1.log`，`OVERHANG`=0.055、偏航容差 3°）：轮 0：x 0.473、偏航 −4.1°、剩余 0.100 m；轮 1（含一次“指尖滑脱”重压）：0.392、−5.6°、0.017；轮 2：0.376、−5.4°、0.001；轮 3：0.376、−5.0°、0.002，4 轮用完仍不满足偏航 3° 而失败。悬出第 2 轮已到位，偏航卡在 −5° 附近；每轮航位推算都认为偏航已纠到 0（所以提前结束），视觉只测到变化 0.2–0.4°，即差动拖动实际只转了航位推算的约 7%（顶压指尖在 ±0.07 m、差动速度限 5–10 mm/s，板与桌面摩擦力矩大，指尖打滑多于带板转）。处理：不再追偏航——夹取姿态本来按测得的板偏航计算，几度偏航无碍，悬出 5.5 cm 时偏航 −5° 左端仍约 4.5 cm。`fsm/skills.py`：新增 `YAW_TOL_DEG` = 6.0（带注释），进入检查用它；拖动结束的偏航判据（2°）保留。整链（步骤 1→滑边→夹取→悬挂→入槽→步骤 4）重跑中，结果未出；若夹取在偏航 −5° 下仍失败，则改夹取几何（夹点往板中间收），不再调滑边。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 PLATE 整链（步骤 1→滑边→夹取→悬挂→入槽→步骤 4，种子 1，单次，`out/v1/plate_to_step4_seed1.log`，`OVERHANG`=0.055、偏航容差 6°）：滑边 3 轮（t=81 s，偏航 −5.4°、y 0.000）；夹取通过（间隙 左 21.7 / 右 18.7 mm，之前偏航 −3.5°、悬出 4.5 cm 时左 27.0 mm 失败，所以加大悬出有效）；抬起载荷 4.5+3.7 N（板重 7.9 N）；悬挂 TCP z 0.309；入槽触底力 3.4 N、下压 16 mm、`item_seated` True（`upright`）；接触力峰值 7.0 g（恰在阈值 7.0）。**步骤 4 之后失败**：快照（`snap_after_step4.pkl`，`scratchpad/shot.py`）板法线倾斜约 31°（`R[0,2]`=0.86）、板中心 (0.169, −0.028, −0.08)，顶垫倾斜约 52°，纸箱被推到 y=−0.028；`report_cushion` 的 `inside=True` 不代表成功（我之前汇报时没区分）。推断：板在槽里有约 5° 偏航，两端在 x 方向偏出约 ±10 mm，超过槽宽 ±7 mm 余量，顶垫倒 U 槽套不上去、压在板边上把板带倒；偏航 0° 的运行（早先）这一步正常。修改（`sim/scene_builder.py`）：PLATE 槽宽 plate[2]+0.014 → +0.024（±12 mm）。整链重跑中，结果未出；判定要用 `item_seated`（直立）而不是只看顶垫是否在箱内。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 步骤 4 第二次（槽宽 ±12 mm 后，种子 1，单次，`out/v1/plate_to_step4_seed1.log`）：前段与上次相同（夹取间隙 21.7/18.7 mm、悬挂、入槽触底 3.0 N `item_seated` True、接触力峰值 7.0 g），步骤 4 之后**仍失败**：快照板法线倾斜约 23°（`R[0,2]`=0.92）、板中心 (0.18, −0.034, −0.076)，顶垫翻成侧立（约 90°）、纸箱被推到 y=−0.023；`report_cushion` 的 `inside=True` 是假阳性。推断：顶垫倒 U 槽 ±12 mm 容不下偏航 −5° 的板上沿（两端偏出约 ±10 mm）加顶垫位置误差 ±5 mm。修改（`sim/scene_builder.py`）：顶垫槽宽 plate[2]+0.044（±22 mm），底垫保持 +0.024（±12 mm）。`experiments/dev_run.py`：入槽后增加输出“板在纸箱坐标系中的偏航角”，以确认板放入后的实际偏航。整链只跑到入槽并保存 `after_insert` 快照（`out/v1/plate_to_insert_seed1.log`，运行中），之后单独迭代步骤 4。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 步骤 4 根因（种子 1，单次，`scratchpad/tilt.py` 逐秒记录 + `out/v1/step4_sheet.png` 接触表，从 `after_insert` 快照）：入槽后板在纸箱坐标系偏航 −0.5°（`dev_run` 新增输出），所以此前“板在槽里 5° 偏航、顶垫套不上”的推断**错误**；槽宽 ±12→±22 mm 的修改同样基于错误推断。顶垫在手里全程是平的（法线 (0, 0, 1)，t=121–127 s），“抓取筋被捏弯”也排除。真实原因：下降时 TCP x 从规划的 0.108 漂到 0.154（偏 4.6 cm），顶垫跟着偏到 x=0.18–0.195，压在板上沿上倾斜（t=129.7 法线 (−0.53, 0.22, 0.82)），把板带倒。漂移来自规划器自己：夹爪沿 x 宽约 ±38 mm，TCP 0.108 时占 x∈[0.070, 0.146]，近侧箱壁碰撞体内边界 0.073，差 3 mm 违反 4 mm 安全距离，带碰撞限制的差分 IK 把手一路推向 +x。几何问题：A 箱内宽 0.15 对“夹着偏离中心的抓取筋”太紧。修改：`config.yaml` A 的抓取筋 wx −0.032→−0.026（TCP 0.114，夹爪占 [0.076, 0.152]）；`sim/scene_builder.py` 顶垫槽宽改回与底垫相同（±12 mm）。单独在 `after_insert` 快照上重跑步骤 4（`out/v1/step4_seed1.log`），结果未出。另：入槽接触力峰值 7.0 g 来自滑边阶段（不是入槽），仍在阈值上。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 步骤 4 根因修正（种子 1，单次，从 `after_insert` 快照；逐秒轨迹 `scratchpad/tilt.py`/`tilt2.py`/`tilt3.py`）：抓取筋移到 wx=−0.026 后顶垫落位正确（t=130.7 s：位置 (0.14, −0.008, 0.002)、法线 (−0.02, −0.01, 1.0)，TCP (0.116, 0, 0.019)），但松手后左手 TCP 在 0.5 s 内从 z=0.018 掉到 −0.127（指令目标一直是 (0.114, −0.002, 0.014)），顶垫被带翻成侧立。两个原因：（1）**积分饱和**：`ArmCtrl.track` 的关节指令允许领先编码器 0.3 rad（约 15 cm 的 TCP），被阻挡时指令一路积分，阻挡消失（松爪）时手臂弹向该指令；（2）**右手没回 HOME**：入槽后右手只抬了 0.12 m 停在箱上方 (0.141, −0.098, 0.116)，`tilt3` 逐帧最近碰撞对是 `left/g_left_coupler ~ right/g_left_pad1`（5.5 mm），规划器的臂间碰撞限制把左手往 +x 推开 3–4.6 cm，顶垫偏位斜压在板上沿，因而被阻挡并产生（1）的积分饱和。此前的“槽宽 ±22 mm”“偏航 5°”“夹持太软”“抓取筋被捏弯”推断都不是根因（抓取筋往中心移 6 mm 有帮助，保留）。修改：`control/arm_ctrl.py` 新增 `LEAD_MAX`=0.05 rad，指令领先量限制由 0.3 降为 0.05；`fsm/skills.py`：`insert_plate` 末尾 `home(ctx)`，`place_top_cushion` 开头 `home(ctx, ("right",))`（防御性）。重跑中（`dev_run 1 step4 --from-snap after_insert`，`out/v1/step4_seed1.log`），结果未出。积分饱和对所有接触动作都有影响（滑边、折盖、压盖随动），0.05 rad 对力控动作的影响待回归。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 `home()` 双臂顺序回 HOME：步骤 4 在旧 `after_insert` 快照上再次失败（`MotionFailed: the way home of the right arm is not collision free`，crash 快照 t=117.5 s：左手 (0.138, 0.098, 0.117) 仍悬在箱上方、右手已抬到 z=0.30）——旧快照是新增 `insert_plate` 末尾 `home()` 之前生成的，两只手 y=±0.098 同时悬在箱上方，第一只手回 HOME 的路径擦过另一只手。`fsm/skills.py` `home()` 改为：低位的手先一起沿 z 抬到 0.30 m，然后挑“第一段关节路径通得过”的次序，一只手一只手回 HOME，每段先 `path_clear` 再执行（都不通才抛错）。用 `after_insert` 快照单独验证（`scratchpad/homeonly.py`，单次）：两手分别回到 (0.08, 0.25, 0.439)、(0.08, −0.248, 0.438)；并把该“已回 HOME”的状态写回 `snap_after_insert.pkl`（模拟新版 `insert_plate` 末尾的状态）。步骤 4 在其上重跑中（`out/v1/step4_seed1.log`），结果未出。无 `run_batch`，没有 code 版本标签。
- 2026-12-01 步骤 4 成功 + 折盖完整跑通但结果只对一小部分（种子 1，单次，日志 `out/v1/step4_seed1.log`、`out/v1/fold_seed1.log`）：步骤 4（右手先回 HOME、`LEAD_MAX`=0.05、抓取筋 wx=−0.026）：顶垫相对纸箱 x −6 mm、y −5 mm、z 0.142，板仍直立（法线 (≈1, 0, −0.02)，中心 (0.147, −0.001, −0.074)）。折盖（回 HOME→进小盖→折→抬起回 HOME→进大盖，无异常、无路径被拒）：小盖松手并回 HOME 后（t=192.7）：+y 小盖（左手）**18.4°**（落在 15–20° 回弹区间内，回答“2.6° 的疑问”：2.6° 是手还压在盖上时量的，松手后正常回弹），−y 小盖（右手）90.0° 没折；大盖结束后（t=212.4）：近侧大盖 167.6°（被碰翻）、远侧大盖 89.8°（没折）、−y 小盖 90.0°。逐点调试（`scratchpad/dbg16.py`，从 `after_step4` 快照）：小盖扫掠（t=174.5–180.9）右手跟踪误差涨到 35.6/87/101/95 mm、左手 29–43 mm，扫掠一结束（t=180.9）误差回到 0.4–0.7 mm——手臂在扫的过程中追不上目标。原因（我自己引入的回归）：为解决顶垫弹下去把 `LEAD_MAX` 从 0.3 降到 0.05 rad，位置伺服需要约“关节速度 × 0.2 s”的指令领先才能跟上运动目标，0.05 的上限使其跟不上弧线扫掠。修改：`control/arm_ctrl.py` `LEAD_MAX` 改回 0.3（注释写明原因），新增 `ArmCtrl.sync()`（关节指令=编码器，消除积分饱和），`fsm/skills.py` 在放垫/入槽/入瓶的松手前调用 `ctx.ac.sync()`。步骤 4 的真正原因是右手没回 HOME 与积分饱和（用 `sync` 处理），不是 `LEAD_MAX`。重跑同段小盖扫掠逐点数据中，结果未出。无 `run_batch`，没有 code 版本标签。

## 2026-12-01 — gates rerun (no code change): fold PLATE seed 1, VASE seed 0 baseline, probe_v2_reach, pytest
- PLATE seed 1 step5 (from after_step4, LEAD_MAX 0.3): minors rebound 16.3/18.4 deg; end state majors 13.9/12.4, minors 1.4/1.4 (hand seam poses not yet checked). Log out/v1/fold_seed1.log.
- probe_v2_reach (rail_y[0]=0.36, sealer_y=0.65): 0 infeasible; tightest dmin 4.0-8.3 mm (wrist vs keepout at bottom-cushion place, pad at seam release).
- VASE seed 0 step1->vgrasp->vinsert->step4->step5 runs through: minors rebound 18.8/18.2, majors end 27.4/24.0; seated rel (0,-6mm,13mm) upright. BUT item peak g 14.7 (> g_crack 7.0) at vase lift -> brace contact still to fix. Log out/v1/vase_seed0.log.
- pytest: 19 pass, 1 known fail (perception [3] nofilter error 13.2 < 15 mm; F2 decision pending). Seeds: PLATE 1, VASE 0. run_batch tag: none.

## 2026-12-01 — VASE 抓取峰值与撑靠修复；B 大盖未折到位的根因（大盖本身未解决）
- 无 `run_batch`，没有 code 版本标签。种子：VASE 0、PLATE 1，单次。日志均在 `out/v1/`。
- **`grasp_vase` 峰值 14.7 g（已修）**：抬起前合拢瞬间，左手 2F-85 的 `spring_link`（TCP 上方 35 mm）压到瓶口唇沿 `item_g3`（r 26 mm），两侧 14/23 N 接触，稳态仍各约 7 N。`NECK_Z` 扫描（`vgrasp_neckz_sweep.log`）：0.105/0.112/0.118/0.125/0.132/0.138 → 峰值 37.7/34.0/31.6/14.6/1.3/1.3 g。`fsm/skills.py` `NECK_Z` 0.125 → 0.132。
- **`brace_N=0.0`（已修）**：三层原因。（1）右手闭合轴 Z、TCP z=0.06 时连杆探到 TCP 下方约 6 cm，压在 `table_r` 和 `cushion_bottomA`（A 的垫块，放在 bin 里）上，`env_force` 约 200 N；`ik.py` 的夹爪对静态件排除了 `table/bin_/belt_infeed`，所以规划器没拦。（2）导纳 D=2000、3 s，指尖起始离瓶腹约 3 mm，循环结束时刚碰到；（3）上抬用 `movel` 从实测位姿起步，预紧力随即消失。修改：`BRACE_Z`=0.08、`BRACE_CLOSE`=X（连杆水平展开）、`BRACE_D`=800、`BRACE_T`=6 s，建立不了（<0.5×BRACE_F）则抛 `GripLost`；上抬改为共用时间基的循环，右手继续做力调节；`insert_vase` 的撤撑靠姿态用同一闭合轴。扫描见 `vgrasp_brace_sweep.log`。
- **结果（`out/v1/vase_seed0_v3.log`）**：lift 峰值 1.3 g（原 14.7）、`brace_N` 2.0（原 0.0）、两只手指垫都夹到、入槽 `seated` 直立、峰值 1.4 g；step4 顶垫 inside。step5 仍是 minors 18.8/18.2、majors 27.4/24.0（未跨 `yield_deg`=15°）。PLATE seed 1 step5（`plate_step5_after_revert.log`）13.9/12.4 不变；`pytest` 19/20，仅感知用例 [3] 失败（未改）。
- **B 大盖 27.4°/24.0° 的根因（实测，`vase_step5_sweep_trace*.log`、`selfcol` 脚本）**：（1）majors 阶段开始前左臂 `upper_arm_link` 与本臂夹爪 −1.6 mm（穿插），sweep 第一帧左手跟踪误差 50 mm，接触 377 N；`ik.py` 碰撞对里没有“本臂连杆 vs 本臂夹爪”。腕力传感器读到假接触力，导纳后撤到 −30 mm 并在 6 s 内回不来（恢复速率 (4−f)/1500 ≈ 1–3 mm/s），手悬在盖板上方，大盖只被带到折痕休息角。（2）补上自碰撞对后（`teach_fold` 重新示教，`teach_fold_selfcol.log`：B majors LN tilt −20，A 的 majors 姿态不变），左臂误差降到 <1 mm，但大盖在 a≈60–66° 压到已回弹到约 18° 的小盖，major–minor 接触 48–81 N、指垫 43–55 N，导纳再次后撤到 −25 mm，终态 25.4°/23.9°。
- **自碰撞对没有保留**：该改动使 PLATE 大盖变差（majors 90.9/32.6，右臂 sweep 起点跟踪误差 180 mm，`right/shoulder_link`–`wrist_1_link` 300 N；`plate_step5_sweep_trace` 日志 `plate_step5_sweep_trace.log`）。已还原 `control/ik.py`、`control/motion.py`、`config.yaml`，完整补丁存在 `out/v1/wip_selfcol_bmajors.patch`（含 `move_to` 抬高量尝试、majors 进场间隙 0.015、B majors 新种子与 `order: [right, left]`）。注意：`config.yaml` 在中途被工作区外的操作改过（A/B 小盖种子也变了），已一并还原到提交版本。
- 待办：（1）折盖导纳的防积分饱和与“假接触”滤除（只用法向力、大力时不要后撤到 −30 mm，或限制后撤量）；（2）major 压 minor 时的 48–81 N 接触是折痕/接触模型问题还是顺序问题，需单独评估（PLATE 同样出现 81 N）；（3）自碰撞对需配合 A 大盖 `movel` 下降段重新教，再做 PLATE 回归。


## 2026-12-01 — 自碰撞约束后示教与双物品回归
- `experiments/teach_fold.py` 完成。可行示教为 A minors tilt 20、A majors LF tilt 0、B minors tilt 10、B majors LF tilt -20、B majors LN tilt -20。A majors LN 无全链可行姿态。IK 种子与顺序已写入 `config.yaml`，A majors 顺序为 `[left, right]`，B majors 顺序为 `[right, left]`。
- `probe_v2_reach.py` 使用自碰撞约束与新 fold 参数复跑，`0 pose(s) not feasible`。日志：`out/v1/probe_reach_selfcol.log`。
- VASE seed 0 完整链 `step1 -> vgrasp -> vinsert -> step4 -> step5` 通过。`brace_N=1.7 N`，lift peak `1.3 g`，入槽 peak `1.5 g`，双臂指垫接触，`seated=True` 且 upright，Step 5 minors 回弹 `18.8/18.2 deg`，majors 最终 `25.4/23.9 deg`。日志：`out/v1/vase_seed0_selfcol.log`。
- PLATE seed 1 完整链通过。滑边与抬升阶段 peak `6.4 g`，双臂夹持，入槽 `seated=True` 且 carton yaw `0.0 deg`，Step 5 minors 回弹 `16.3/18.4 deg`，majors 最终 `13.4/12.5 deg`。日志：`out/v1/plate_seed1_selfcol.log`。Step 5 单独复测日志：`out/v1/plate_step5_selfcol_standoff33.log`。
- 为使 A majors 在自碰撞约束下两臂均能进场，`fsm/skills.py` A 箱大盖预备法向间隙设为 `FLAP_CLEAR+0.018`，B 箱保持原示教间隙。未使用自碰撞补丁运行的早期 VASE 日志已废弃。
- `pytest tests -q`：19 passed，1 known failure，`tests/test_perception.py::test_damaged_frames_do_not_pull_the_estimate[3]`，raw 最大误差 `13.209 mm` 未超过原断言 `15 mm`。未放宽断言。日志：`out/v1/pytest_selfcol.log`。
- 待办：继续推进 Step 6 压盖随动与整链集成，并核查接缝就位和封箱状态。

## 2026-12-01 — Step 5 导纳修复、接缝观测与 Step 6 全链回归
- Step 5 majors 末态新增接缝观测。VASE seed 0 的对照日志确认旧问题为 major-minor 接触峰值 `133.7 N`，双腕法向峰值 `60.1/55.2 N`，导纳最低 `-26.1/-27.3 mm`，扫掠结束未恢复，最终大盖 `25.3/23.9 deg`。日志：`out/v1/vase_step5_baseline_diag.log`。
- `fsm/skills.py` 将扫掠退避限幅设为 `-10 mm`，降低恢复阻尼，并在 majors 结束记录 TCP 接缝误差、导纳偏移、法向力和 `seam_ok`。VASE seed 0 Step 5 为大盖 `13.0/10.1 deg`、接缝误差 `0.0/0.0 mm`、导纳 `-7.0/-5.9 mm`、法向力 `0.9/0.9 N`、`seam_ok=True`。PLATE seed 1 为大盖 `11.7/11.1 deg`、接缝误差 `0.1/0.1 mm`、导纳 `-4.8/-5.9 mm`、`seam_ok=True`。日志：`out/v1/vase_seed0_step6.log`、`out/v1/plate_seed1_step6.log`。
- 实现 `step6_press_follow`。双臂保留前向压盖偏置，按纸箱尺寸差异化撤离，导轨进入后先高位安全撤离再回 HOME。`sim/world.py` 增加前缘进入导轨和到达出口的 PLC 状态，`dev_run.py` 增加 Step 6 命令和封箱完成判定。
- VASE seed 0 Step 1→6 通过。完整链峰值 `6.2 g`，`sealed=True`，纸箱前缘 `0.880 m`，四片盖最终 `0.0/0.0/0.4/0.4 deg`，`complete=True`。PLATE seed 1 Step 1→6 通过。完整链峰值 `6.4 g`，`sealed=True`，纸箱前缘 `0.880 m`，四片盖最终 `0.0/0.0/0.4/0.4 deg`，`complete=True`。日志：`out/v1/vase_seed0_step6.log`、`out/v1/plate_seed1_step6.log`。
- `pytest tests -q`：19 passed，1 known failure，`test_perception.py::test_damaged_frames_do_not_pull_the_estimate[3]`，raw 最大误差 `13.209 mm`，未修改断言。日志：`out/v1/pytest_step6.log`。
- 待办：继续做 Step 6 多种子统计和压盖随动鲁棒性验证，随后接入状态机的恢复路径。

## 2026-12-01：F2 测试同步与无故障十种子安全基线
- `tests/test_perception.py` 改为读取 `w.cfg["faults"]["f2"]` 的 `packet_px=8000`、`n_lost=[1,4]`。两个原始断言保持不变。`pytest tests -q` 实测 `20 passed`，日志：`out/v1/pytest_baseline.log`。
- Step 6 峰值诊断。VASE seed 0 峰值 `6.232 g` 发生于 `t=163.480 s`，Step 6 开始后 `2.168 s`，主要接触为 `item_g3 ~ cartonB_minorg-1` 和 `item_g0 ~ cushion_bottomB_g7`。导轨后续夹爪接触峰值为 `rail1 ~ right/g_right_pad1` 的 `261.7 N`，线端接触峰值 `1.77 N`，发生时间分离。PLATE seed 1 滑边峰值 `6.373 g` 发生于 `t=74.876 s`，主要对为 `table ~ item_g0` 和 `belt_infeed ~ item_g0`。完整诊断日志：`out/v1/baseline_force_diagnosis.log`。
- 对 B 箱 Step 6 试验了 2 s 前向偏置平滑，VASE seed 0 Step 6 峰值降至 `2.882 g`，导轨仍有夹爪接触。该试改未作为安全完成修改保留，当前代码恢复原线体几何和既有压盖参数。试验日志：`out/v1/baseline_force_ramp.log`。
- 无故障十种子基线使用 PLATE `{1,6,9,11,14}` 与 VASE `{0,2,3,4,5}`，F1/F2 关闭。VASE `sealed=5/5`、`exit=5/5`，Step 6 峰值范围 `2.62–2.88 g`，大盖范围 `9.82–13.01°`，但均存在导轨接触。PLATE `sealed=2/5`、`exit=2/5`，滑边峰值范围 `1.00–9.74 g`，Step 5 大盖范围 `11.12–12.15°`。PLATE seed 6 在滑边 IK 失败，seed 14 滑边跟踪 IK 不可行，seed 11 滑边峰值 `9.74 g`，封箱的两例仍有导轨接触。完整日志：`out/v1/baseline_multiseed_final.log`。
- 安全完成率为 PLATE `0/5`、VASE `0/5`。安全门要求物品完好、Step 5 接缝就位且大盖低于 15°、封箱与出口完成、无臂部导轨接触。状态机与故障模型集成暂缓，下一步先处理导轨接触、VASE B 箱进入卡滞和 PLATE 多种子滑边裕度。

### 恢复原线体后的十种子最终逐例表

| 品类/种子 | 整链峰值 g | 滑边 g | Step 6 g | Step 5 大盖角度 | 封箱/出口 | 结果 | 失败项 |
|---|---:|---:|---:|---|---|---|---|
| VASE/0 | 2.88 | — | 2.88 | 12.96/10.12° | 是/是 | 未过安全门 | 8 对导轨接触 |
| VASE/2 | 2.78 | — | 2.78 | 13.01/9.95° | 是/是 | 未过安全门 | 8 对导轨接触 |
| VASE/3 | 2.78 | — | 2.78 | 12.63/10.01° | 是/是 | 未过安全门 | 6 对导轨接触 |
| VASE/4 | 2.68 | — | 2.68 | 12.65/10.07° | 是/是 | 未过安全门 | 5 对导轨接触 |
| VASE/5 | 2.62 | — | 2.62 | 12.79/10.17° | 是/是 | 未过安全门 | 6 对导轨接触 |
| PLATE/1 | 6.37 | 6.37 | 2.21 | 11.75/11.12° | 是/是 | 未过安全门 | 14 对导轨接触 |
| PLATE/6 | 1.00 | 1.00 | — | — | 否/否 | 失败 | 滑边 IK 无解 |
| PLATE/9 | 8.16 | 8.16 | 1.44 | 12.15/11.34° | 是/是 | 未过安全门 | 9 对导轨接触 |
| PLATE/11 | 9.74 | 9.74 | — | — | 否/否 | 失败 | 滑边 4 轮未收敛 |
| PLATE/14 | 7.79 | 7.79 | — | — | 否/否 | 失败 | 滑边 IK 运行中不可行 |

- 最终统计为 VASE 封箱与出口 `5/5`，PLATE `2/5`。安全完成率仍为 `0/10`。完整日志为 `out/v1/baseline_multiseed_final.log`，诊断日志为 `out/v1/baseline_force_diagnosis.log`。

## 2026-12-01：联合试改十种子基线
- 固定从种子 0 起按顺序选取各品类前 5 个。PLATE 为 1、6、9、11、14，VASE 为 0、2、3、4、5。F1/F2 关闭，仅 R1/R2。安全完成要求物品完好且就位、Step 5 大盖低于 15° 且接缝就位、封箱且前缘到出口、无机械臂与导轨或封箱机接触。
- 原 VASE seed 0 的峰值为 `6.232 g`，仿真 `163.480 s`，滚筒启动后 `0.166 s`，箱中心 `y=0.0504 m`。10 ms 窗口内主要接触为 `item_g3 ~ cartonB_minorg-1`（9.486 N）和 `item_g0 ~ cushion_bottomB_g7`（8.602 N）。此时处于前向偏置 120 mm 阶跃后的起步随动。后续腕部与导轨发生接触。线端接触峰值约 1.77 N、在 `173.130 s`，与物品峰值时刻分离。
- B 箱将 120 mm 前向偏置改为 2 s 最小加加速度过渡。保留 12 N 下压参考和原线体的对照试验中，VASE seed 0 降至 `2.882 g`，仍发生夹爪与导轨接触。缩小前向偏置、改导轨衔接及提前撤离的联合试验因卡滞撤回。
- 原 PLATE seed 1 的峰值为 `6.373 g`，仿真 `74.876 s`，在第二轮滑边拖动。`table ~ item_g0` 为 28.336 N，`belt_infeed ~ item_g0` 为 23.967 N。最高拖速降至 30 mm/s 反升至 `7.008 g`，独立限位下降与 6 N 下压的试验达到 `7.06 g`。均恢复原参数。未改变 `g_crack=7.0`。
- Step 5 `seam_ok` 排除贴近负限幅的偏移，阈值从 `>-10.1 mm` 改为 `>-9.9 mm`。F2 测试读取 `faults.f2` 的包长 8000 和每帧 1–4 包，两个误差断言保持原值。`pytest tests -q` 实测 `20 passed`，见 `out/v1/pytest_baseline.log`。
- PLATE 与 VASE 各 0/5 封箱、0/5 到出口。下表属于联合试改。恢复原线体、保留 B 箱平滑的复测见上表。

| 种子 | 整链峰值 g | 滑边 g | Step 6 g | Step 5 大盖 ° | 封箱/出口 | 手臂接触对数 | 状态 |
|---|---:|---:|---:|---|---|---:|---|
| VASE 0 | 4.31 | — | 4.31 | 13.00/10.05 | 否/否 | 4 | StationTimeout: carton front did not reach the hold-down rails |
| PLATE 1 | 7.06 | 7.06 | 1.29 | 12.24/11.07 | 否/否 | 0 | StationTimeout: carton front did not reach the hold-down rails |
| VASE 2 | 2.51 | — | 2.51 | 12.80/9.92 | 否/否 | 0 | StationTimeout: PLC status sealed not reached within 15.0 s |
| VASE 3 | 2.73 | — | 2.73 | 12.69/9.92 | 否/否 | 10 | StationTimeout: carton front did not reach the hold-down rails |
| VASE 4 | 3.53 | — | 3.53 | 12.85/10.19 | 否/否 | 4 | StationTimeout: carton front did not reach the hold-down rails |
| VASE 5 | 2.55 | — | 2.55 | 12.79/9.82 | 否/否 | 0 | StationTimeout: PLC status sealed not reached within 15.0 s |
| PLATE 6 | 1.00 | 1.00 | — | — | 否/否 | 0 | MotionFailed: IK failed for ['left', 'right'] |
| PLATE 9 | 6.25 | 6.25 | 1.48 | 12.26/11.56 | 否/否 | 0 | StationTimeout: carton front did not reach the hold-down rails |
| PLATE 11 | 11.15 | 11.15 | 1.23 | 12.23/11.42 | 否/否 | 0 | StationTimeout: carton front did not reach the hold-down rails |
| PLATE 14 | 5.90 | 5.90 | — | — | 否/否 | 0 | MotionFailed: slide-to-edge: plate not at the edge after the allowed rounds |

| 品类 | 阶段 | 样本数 | 各样本峰值 g（升序） | 最大 g |
|---|---|---:|---|---:|
| PLATE | step1 | 5 | 1.00, 1.00, 1.00, 1.00, 1.00 | 1.00 |
| PLATE | slide | 5 | 1.00, 5.90, 6.25, 7.06, 11.15 | 11.15 |
| PLATE | pinch | 3 | 1.31, 1.36, 1.39 | 1.39 |
| PLATE | hang | 3 | 0.00, 0.00, 0.00 | 0.00 |
| PLATE | insert | 3 | 1.06, 1.09, 1.09 | 1.09 |
| PLATE | step4 | 3 | 1.13, 1.13, 1.24 | 1.24 |
| PLATE | step5 | 3 | 2.49, 2.71, 2.93 | 2.93 |
| PLATE | step6 | 3 | 1.23, 1.29, 1.48 | 1.48 |
| VASE | step1 | 5 | 1.00, 1.00, 1.00, 1.00, 1.00 | 1.00 |
| VASE | vgrasp | 5 | 1.29, 1.34, 1.49, 1.58, 2.03 | 2.03 |
| VASE | vinsert | 5 | 1.25, 1.26, 1.31, 1.43, 1.46 | 1.46 |
| VASE | step4 | 5 | 1.17, 1.18, 1.19, 1.38, 1.60 | 1.60 |
| VASE | step5 | 5 | 1.87, 2.11, 2.29, 2.46, 2.58 | 2.58 |
| VASE | step6 | 5 | 2.51, 2.55, 2.73, 3.53, 4.31 | 4.31 |

- 联合试改日志为 `out/v1/baseline_multiseed.log`，副本为 `out/v1/baseline_multiseed_trial.log`。原线体复测的逐例数据来自 `out/v1/baseline_multiseed_final.log`。峰值按 10 ms 力窗计，以 2 ms 物理步采集。
- 在接入状态机和故障模型前，优先解决 Step 6 导轨接触和卡滞，复现 PLATE 超阈种子的滑边接触与 IK 路径。通过原十种子安全门后再合并控制改动。

## 2026-12-01：Step 6 导轨交接 Checkpoint
- 以真实 TCP y 或导轨接管光电状态触发垂直抬离，跟随目标限制在 0.24 m，保留 B 箱 2 s 平滑。导轨接管光电位于水平段入口后 50 mm。
- PLATE 1 曾在箱中心 y=0.212 m 卡住，接触法线近似 −y。斜坡与水平段改用同一凸形导轨，消除中间垂直端面。
- `out/v1/step6_handoff_boundary.log` 中，VASE 0 和 PLATE 1 分别在 y=0.238/0.239 m 和 0.238/0.189 m 抬臂，均封箱且到出口，臂部碰撞 0 对。Step 6 峰值分别 3.26/1.61 g，PLATE 整链峰值仍为 6.37 g。

## 2026-12-01：柔顺滑边与导轨交接十种子验收
- Step 6 Checkpoint 为 `174eb1a`，最终控制基线为 `15993e6`。左右 TCP 随动上限为 240/225 mm，按编码器正运动学计算的 TCP y 或导轨接管光电状态触发垂直抬离。导轨在水平段内 50 mm 接管，顶部净空为 5 mm。B 箱保留 2 s 平滑偏置，前小盖左臂进场倾角由 20° 过渡到 10°。回归统计整链臂部与导轨、封箱机和线端的接触对。
- 后缘水平推挤在后缘 x=0.591 m、偏航 +12°、盘心 y=+30 mm 的必测边界上，20°–45° 与三个高度组合的 12 组进场 IK 全部失败。采用策略二，双侧独立触停 1.5 N、正刚度 250 N/m、最大下探 4.5 mm、压紧参考 5 N，见 `out/v1/plate_edge_push_probe.log`。联合 IK 失败时按序求解单臂，夹取按相机估计的偏航规划。
- 上一轮通过 9/10，PLATE 6 的顶垫未就位。A 箱顶垫预抓取间隙设为 54 mm，下降速度 30 mm/s，释放高度额外增加 10 mm。盘面估计偏航绝对值达到 8° 时，抓取 TCP 沿世界 +y 偏置 4 mm。两种对准条件分别在 PLATE 6 和 14 的快照中验证，见 `out/v1/plate6_top_pocket_probe.log`、`out/v1/plate14_top_pocket_probe.log`。两例整链均通过，见 `out/v1/plate_top_yaw_boundary.log`。
- F1/F2 关闭。10/10 物品完好且就位，顶底垫入箱，Step 5 大盖均低于 15° 且 `seam_ok=True`，封箱和出口均完成。箱前缘末态为 0.880 m，出口处盖板最大角度 0.393°。臂部接触均为 0 对。完整日志为 `out/v1/baseline_multiseed_v2.log`。
- PLATE 滑边峰值为 4.82–6.93 g，最大值为 seed 1 的 6.93 g，距 7.0 g 门槛约 0.07 g。5 例中 1 例低于 5.5 g。Step 6 峰值为 PLATE 1.63–3.12 g、VASE 2.44–3.81 g。接缝 TCP 误差为 0.0–0.2 mm，法向导纳偏移为 -6.9–-4.7 mm。
- `pytest tests -q` 实测 20 passed，原测试断言与验收门槛保持原值。日志为 `out/v1/pytest_baseline_v2.log`。

| 品类 种子 | 整链 g | 滑边 g | Step 4 g | Step 6 g | Step 5 大盖 ° | 接缝 TCP 左/右误差 mm | 臂部接触对 |
|---|---:|---:|---:|---:|---|---|---:|
| PLATE 1 | 6.93 | 6.93 | 1.36 | 1.95 | 12.14/11.17 | 0.1/0.1 | 0 |
| PLATE 6 | 4.82 | 4.82 | 1.37 | 3.12 | 12.06/11.28 | 0.2/0.1 | 0 |
| PLATE 9 | 5.93 | 5.93 | 1.36 | 2.67 | 12.43/11.44 | 0.1/0.1 | 0 |
| PLATE 11 | 6.78 | 6.78 | 1.46 | 1.63 | 11.70/11.33 | 0.2/0.1 | 0 |
| PLATE 14 | 5.84 | 5.84 | 1.37 | 2.75 | 11.85/11.05 | 0.1/0.1 | 0 |
| VASE 0 | 3.81 | — | 1.30 | 3.81 | 12.86/10.10 | 0.0/0.0 | 0 |
| VASE 2 | 3.69 | — | 1.38 | 3.69 | 12.94/9.95 | 0.0/0.0 | 0 |
| VASE 3 | 3.69 | — | 1.18 | 3.69 | 12.71/9.94 | 0.0/0.0 | 0 |
| VASE 4 | 2.44 | — | 1.16 | 2.44 | 12.82/10.05 | 0.0/0.0 | 0 |
| VASE 5 | 2.49 | — | 1.17 | 2.49 | 12.86/9.91 | 0.0/0.0 | 0 |

| 品类 | 阶段 | 峰值分布 g（升序） |
|---|---|---|
| PLATE | step1 | 1.00, 1.00, 1.00, 1.00, 1.00 |
| PLATE | slide | 4.82, 5.84, 5.93, 6.78, 6.93 |
| PLATE | pinch | 1.25, 1.31, 1.38, 1.56, 4.32 |
| PLATE | hang | 0.00, 0.00, 0.00, 0.00, 0.00 |
| PLATE | insert | 1.07, 1.09, 1.09, 1.09, 1.10 |
| PLATE | step4 | 1.36, 1.36, 1.37, 1.37, 1.46 |
| PLATE | step5 | 2.59, 2.60, 2.72, 2.76, 2.94 |
| PLATE | step6 | 1.63, 1.95, 2.67, 2.75, 3.12 |
| VASE | step1 | 1.00, 1.00, 1.00, 1.00, 1.00 |
| VASE | vgrasp | 1.27, 1.35, 1.35, 1.46, 1.63 |
| VASE | vinsert | 1.23, 1.25, 1.31, 1.43, 1.50 |
| VASE | step4 | 1.16, 1.17, 1.18, 1.30, 1.38 |
| VASE | step5 | 2.10, 2.12, 2.29, 2.34, 2.41 |
| VASE | step6 | 2.44, 2.49, 3.69, 3.69, 3.81 |

- 下一轮先复测 PLATE 1 和 11 的滑边降载，再用同一十种子基线验证裕度。之后接入全流程状态机和 F1/F2 故障模型。

## 2026-12-01：PLATE 滑边安全裕度诊断
- 原安全基线为 `40edfcb`。PLATE 1 在 t=95.576 s、第 3 轮 drag 达 6.927 g，盘心 x=0.39569 m，倾角 0.011°，最近控制采样左/右指 fz 为 25.17/2.28 N。10 ms 窗内皮带、桌面分别对盘体施加 37.19/19.66 N。
- PLATE 11 在 t=49.444 s、第 1 轮 drag 达 6.781 g，盘心 x=0.46993 m，倾角 0.007°。最近控制采样左/右为 10.22/−0.07 N，下一控制采样右指达 21.74 N。10 ms 窗内主要接触为皮带对盘体 45.41 N，发生在右侧短暂失载后。逐 2 ms 日志为 `out/v1/plate_slide_diagnosis_1.log` 和 `out/v1/plate_slide_diagnosis_11.log`。
- 方案 0：4 N 力目标，0.6 s 渐升，最低进给比例 1，关节超前连续区间 0.018–0.025 rad。边界实测 1=5.265 g、11=6.005 g。
- 方案 1：4.5 N 力目标，0.6 s 渐升，最低进给比例 0.8，关节超前连续区间 0.017–0.023 rad。边界实测 1=5.738 g、11=5.981 g。
- 方案 2：4 N 力目标，1 s 渐升，最低进给比例 0.6，关节超前连续区间 0.017–0.023 rad。边界实测 1=5.039 g、11=6.510 g。
- 试验在实验进程内替换控制参数，未写入正式技能。未达到原五例均低于 5.5 g 的验收条件，盲测种子尚未使用，暂缓物理撑盖及故障模型集成。下轮优先验证法向指令超前和失载后的再接触速度。

- 再接触候选采用按载荷降低通用关节超前、限制导纳下降速度的策略。可复测的降载组合在 PLATE 1/11 达 3.925/4.650 g，但两例未在四轮内完成移位；日志 `out/v1/plate_slide_recontact_profiles.log`。
- 单独限制指令在 TCP 世界向下方向的超前量，保留原位置伺服的水平推进能力。四组候选边界结果见 `out/v1/plate_slide_normal_lead.log`。方案 1 1=5.596 g、方案 2 11=4.694 g（MotionFailed: slide-to-edge: plate not at the edge after the allowed rounds）、方案 0 11=4.097 g（MotionFailed: slide-to-edge: plate not at the edge after the allowed rounds）、方案 0 1=4.437 g、方案 2 1=4.674 g、方案 1 11=5.920 g、方案 3 1=5.596 g、方案 3 11=4.694 g（MotionFailed: slide-to-edge: plate not at the edge after the allowed rounds）。
- 目前尚未取得原五例均完成夹取且滑边低于 5.5 g 的可提交控制方案。后续继续验证失载后的接触保持和四轮移位裕度。盲测留到控制方案冻结后。

## 2026-12-01：PLATE 滑边候选复核结论
- 追加候选日志为 `out/v1/plate_slide_recontact_profiles.log`、`out/v1/plate_slide_normal_lead.log`、`out/v1/plate_slide_regrip_margin.log` 和 `out/v1/plate_slide_margin_formal_v2.log`。候选 5 在局部 PLATE 试验中将滑边峰值降至约 4.05–5.28 g。整链日志 `out/v1/baseline_original10_margin.log` 中，PLATE 6 顶垫未就位，PLATE 9 通过。
- 正式控制改动已撤回，当前代码仍为已提交的 10/10 基线。保留 PLATE 1/11 的 2 ms 峰值诊断日志，盲测种子尚未运行，物理撑盖和状态机/故障模型集成继续暂缓。
- 回归 `pytest tests -q` 实测 20 passed，日志为 `out/v1/pytest_slide_margin_revert.log`。

## 2026-12-01：PLATE 再接触降载、顶垫解耦与预工位避碰

- PLATE 1 旧峰值为 6.927 g，发生在第三轮拖动的 95.576 s，盘心 x=395.7 mm，左/右腕读数为 25.17/2.28 N，10 ms 窗内盘对皮带/桌面法向力为 37.19/19.66 N。PLATE 11 旧峰值为 6.781 g，发生在首轮拖动的 49.444 s，右腕在再接触之前约 80 ms 内接近零载，盘对皮带法向力为 45.41 N。见 `out/v1/plate_slide_diagnosis_1.log`、`out/v1/plate_slide_diagnosis_11.log`。
- 滑边每侧独立触停后原地预紧 0.28 s，法向参考在 0.6 s 内渐升至 5 N。低于 1.5 N 的一侧独立限制向下导纳增量至 2 mm/s，正常触载时恢复原调节。最多执行五轮，每轮接触段限时 25 s。最大拖速 19 mm/s，法向伺服指令超前量按估计盘心位置从 1.5 mm 连续减至 0.25 mm。全程固定小超前量或失载限速 1.5 mm/s 的候选使 PLATE 6 无法在五轮内到位。
- A 箱顶垫固定从料盒标称位姿抓取，按夹爪编码器间隙判断是否沿世界 +y 偏移 4 mm 重抓。旧 PLATE 6 顶垫在夹爪闭合前已被指垫和泡沫边缘接触推离标称位姿约 5 mm，夹距约 34 mm。旧候选的 PLATE 9 已通过，整链结果已更正。见 `out/v1/plate6_cushion_motion_trace.log`。
- 首轮盲测从 seed 20 起按品类各取五例，F1/F2 关闭，通过 8/10。PLATE 24 在第三轮拖动 101.496 s 达 7.362 g，盘心 x=363.6 mm，左腕触载从 0.71 N 升至 24.70 N，盘对桌面/皮带为 25.90/18.10 N。PLATE 21 的夹取进场路径在 119.450 s 碰到预工位纸箱前小盖，入箱开始前箱心 x 已偏至 233.8 mm。140.702 s 盘缘首次触及 `cartonA_wx1`，入箱峰值达 239.508 g。提高入箱净空至 0.20–0.25 m 未解决偏箱。夹取阶段保留预工位开盖纸箱的碰撞约束，单例整链恢复，入箱峰值为 1.056 g、接触对为 0。见 `out/v1/baseline_blind10.log`、`out/v1/plate24_slide_diagnosis.log`、`out/v1/plate21_carton_motion.log`、`out/v1/plate21_insert_first_contact.log`、`out/v1/plate21_prestation_keepout.log`。
- 原十种子和首轮盲测组复测均为 10/10，以整链完好和就位、顶底垫入箱、大盖低于 15°、`seam_ok=True`、封箱、出口和零臂部接触对验收。全链峰值均低于 5.5 g。PLATE 1/11 分别降至 4.044/5.005 g，PLATE 24 降至 5.449 g。PLATE 6/9 的 A 箱顶垫均入箱，Step 4 峰值分别为 1.338/1.359 g。最终单测 20 passed，见 `out/v1/pytest_slide_margin_final.log`。

| 组别 | 品类 | 种子 | 滑边峰值 g | 整链峰值 g | Step 5 大盖角度 ° |
|---|---|---:|---:|---:|---|
| 原组 | PLATE | 1 | 4.044 | 4.044 | 11.68 / 11.96 |
| 原组 | PLATE | 6 | 4.585 | 4.585 | 11.70 / 11.29 |
| 原组 | PLATE | 9 | 4.539 | 4.539 | 11.99 / 11.40 |
| 原组 | PLATE | 11 | 5.005 | 5.005 | 11.98 / 11.61 |
| 原组 | PLATE | 14 | 4.164 | 4.164 | 11.69 / 11.10 |
| 原组 | VASE | 0 | — | 3.808 | 12.86 / 10.10 |
| 原组 | VASE | 2 | — | 3.685 | 12.94 / 9.95 |
| 原组 | VASE | 3 | — | 3.689 | 12.71 / 9.94 |
| 原组 | VASE | 4 | — | 2.436 | 12.82 / 10.05 |
| 原组 | VASE | 5 | — | 2.492 | 12.86 / 9.91 |
| 复测 | PLATE | 21 | 5.290 | 5.290 | 12.00 / 11.64 |
| 复测 | PLATE | 23 | 5.164 | 5.164 | 11.27 / 10.88 |
| 复测 | PLATE | 24 | 5.449 | 5.449 | 11.59 / 11.05 |
| 复测 | PLATE | 27 | 4.108 | 4.108 | 9.64 / 8.43 |
| 复测 | PLATE | 30 | 4.765 | 4.765 | 11.85 / 11.25 |
| 复测 | VASE | 20 | — | 3.706 | 13.09 / 10.08 |
| 复测 | VASE | 22 | — | 2.379 | 12.99 / 9.89 |
| 复测 | VASE | 25 | — | 2.635 | 12.92 / 9.93 |
| 复测 | VASE | 26 | — | 4.534 | 12.73 / 9.88 |
| 复测 | VASE | 28 | — | 4.938 | 12.94 / 10.02 |

- 整链日志为 `out/v1/baseline_original10_final.log` 和 `out/v1/baseline_blind10_recheck.log`。首次盲测的原始日志保留为 `out/v1/baseline_blind10.log`。
- 参数冻结后独立抽检 seed 31–40，F1/F2 关闭，10/10 通过原安全门。按种子顺序，PLATE 34–38 滑边及整链峰值为 5.958、4.792、4.683、5.445、4.417 g。VASE 31/32/33/39/40 整链峰值为 3.274、3.683、4.392、4.048、3.804 g。PLATE 34 在 77.832 s 出现峰值，10 ms 窗内盘对桌面/皮带为 27.17/11.03 N，仍距 7.0 g 安全门 1.042 g，高于 5.5 g 裕度目标。见 `out/v1/baseline_blind10_frozen.log`。
- 阶段二从固定线体上的可缩回物理撑盖机构开始，将撑臂与底座纳入碰撞校验并复跑无故障基线，再接入感知锁定、v1.0 状态机和 F1/F2 恢复。

## 2026-12-01：阶段二物理撑盖、v1.0 状态机与课程实验

- 基线为 `eb2be68`。移除施加在盖板铰链上的虚拟撑盖力矩。送料机将纸箱以大盖 150°、小盖 140° 送入一组装在线体滑移托架上的四个接触导条。固定支座和导条均进入运动规划碰撞模型。收回时小盖导条先横移到输送带与底座之间，随后随托架下降，滑轴实测到位后 PLC 才确认。窄化侧向箱体定位间隙至 1.5 mm，纵向挡停间隙仍为 6 mm。
- 长导条曾使 PLATE 夹取和抬升共 2 个探针位姿不可行。短导条方案的可达性探针实测 0 个不可行位姿。PLATE 11 曾在 7 s 内完成最后一只手的交接，但剩余垂直抬离触发了交接超时。修正为只计尚未交接的手，边界复测 PLATE 11 和 VASE 0 均通过。见 `out/v1/probe_physical_holders.log`、`out/v1/physical_holders_handoff.log`。
- 状态机在光电停稳后重新定型、锁定类别，之后只更新位姿。在需要新视觉测量时允许 `WAIT_SENSOR`，超过 20 s 触发 `PAUSE_LIMIT`。持物阶段用夹爪编码器、腕力和跟踪误差识别失稳，消饱和后检查是否仍夹持。失夹时回 HOME 并用相机重新定位。RGB-D 独立检查识别两种物品的桌面、箱内、凹槽三种位置，见 `out/v1/recovery_rgbd_probe.log`。该检查为布置姿态的离线测试。
- 评分纳入 `carton_at_exit`。单次演示和批测共用 v1.0 任务入口。输出逐例 JSON、HUD 视频、三维 TCP 轨迹、误差曲线、关键帧截图及消融图。单测为 20 passed，见 `out/v1/pytest_stage2.log`。
- 短时相机中断 0–5 s 的 VASE 0 演示在 5.50 s 恢复视觉，181.002 s 封箱到出口，峰值 3.07 g。相同故障关闭恢复时于 3.062 s 中止。持续中断于 22.062 s 触发分类 `PAUSE_LIMIT`，附 HUD 视频和图表。见 `out/v1/demo_recovery/`、`out/v1/demo_recovery_disabled/`、`out/v1/failure_f2/`。
- 最终无故障原十种子为 10/10，臂部与撑盖机构、导轨、封箱机及线端接触均为零。Step 5 大盖为 9.357–12.181°，十例接缝均就位，整组最高峰值为 5.005 g，与基线相同。逐例有波动，最大增量为 VASE 4 的 2.007 g，峰值在 Step 6 右手抬离前 60 ms，主要载荷来自底垫。严格逐例峰值无退化的目标仍有偏差。见 `out/v1/baseline_physical_holders10_final.log`。
- 带故障连续试验采用 seed 0–9，含 3 个 PLATE、7 个 VASE，四种模式使用相同种子。完整组峰值为 2.68–6.50 g，最高为 PLATE 6，距 7.0 g 安全门 0.50 g。最终恢复路径新增后，关闭导纳组重新验证，结果与首轮一致。见 `out/v1/stage2_final/`、`out/v1/stage2_final.log`、`out/v1/stage2_noadm_recheck.log`。

| 模式 | 成功 | F1 触发试验 | F2 触发试验 | 恢复成功 / 尝试 |
|---|---:|---:|---:|---:|
| 完整 | 10/10 | 10 | 10 | — / 0 |
| 关闭恢复 | 10/10 | 10 | 10 | — / 0 |
| 关闭滤波 | 10/10 | 10 | 10 | — / 0 |
| 关闭导纳 | 0/10 | 6 | 10 | 0 / 14 |

- 完整组十例未触发恢复，因此该组的恢复成功率无分母。关闭导纳时七例 VASE 未建立侧抵，三例 PLATE 滑边未收敛。
- 在独立的 VASE 0 故障演示中，300 N 前臂碰撞触发侧抵恢复，59.38 s 重定位为直立桌面物品，110.06 s 确认重新入箱，212.662 s 封箱到出口，峰值 2.93 g；恢复成功 1/1。450 N 案例在 44.346 s 达 16.73 g，回 HOME 后识别到花瓶倒在桌面，于 59.482 s 中止并保留未封箱状态。见 `out/v1/f1_recovery_table_300N/` 和 `out/v1/f1_recovery_table_450N/`。
- 最终单测 20 passed，见 `out/v1/pytest_stage2_release.log`。后续定位 VASE 4 无故障线体交接峰值与 PLATE 6 故障峰值，再以配对故障时序扩充恢复与滤波评估。

## 2026-12-01：40–80 N 保护停机与 GigE 短时断链

- VASE 4 无故障 Step 6 峰值从 2.436 g 升至 4.443 g。166.122 s 右指垫与 `cartonB_majorg-1` 接触约 130.65 N，166.134 s 达到 10 ms 窗峰值，纸箱 y=0.259 m，瓶底经三块底垫传递 16.643、8.083、1.429 N。166.142 s 才记录另一片大盖与导轨的接触，166.194 s 右手抬离。峰值窗口无撑盖机构接触。证据指向交接前的指垫与大盖载荷，撑盖改动对初态的间接影响尚未隔离。
- 旧带故障 PLATE 6 的 6.504 g 出现在 125.382 s 滑边阶段，桌面/入料带对盘子的 10 ms 法向窗平均力为 30.958/26.060 N。F1 在 148.622 s 才触发。新配对完整组 PLATE 6 峰值 4.16 g。两例追踪见 `out/v1/fault_baseline_contact_diagnosis.log`。
- 保持协作碰撞强度 40–80 N。MuJoCo 模型锁存双臂当时的位置指令，受撞臂位置刚度降为 60%，阻尼保留。满足外力结束、至少 0.4 s、双臂关节速度低于 0.12 rad/s 后接受 PLC 复位。监督器暂停任务、同步关节指令并对受中断的持物流程做入箱确认。离线 PLC 探针用约 51.9 N 验证 0.200 s 停机、0.360 s 外力结束、0.600 s 复位。见 `out/v1/protective_plc_probe.log`。
- F2 以独立种子采样选定分类或滑边复测窗口，一次链路中断为 1.5–3.5 s。配对组四例实际进入中断窗口。此前稳态停带的标定中，PLATE 时序最大误差原始帧 74.2 mm、滤波后 7.7 mm，两者中位数均为 2.16 mm。原始帧超 10 mm 比例为 4.2%，滤波组为 0%。见 `out/v1/calibrate_f2.txt`。历史极端故障记录继续独立保存。

| 模式 | 成功 | F1 停机/复位 | 恢复成功/尝试 | WAIT_SENSOR/恢复 |
|---|---:|---:|---:|---:|
| 完整 | 9/10 | 10/10 | 10/10 | 4/4 |
| 关闭恢复 | 0/10 | 6/0 | 0/0 | 0/0 |
| 关闭滤波 | 7/10 | 10/10 | 11/11 | 4/4 |
| 关闭导纳 | 0/10 | 6/6 | 6/20 | 4/4 |

- 关闭恢复组四例在分类断链时达到 1 s 超时，六例因保护停机中止。恢复次数含复位与重新抓取事件。完整组十次复位后九例通过整链，VASE 2 在复位后入箱姿态不合格，3.24 g，折盖前中止。完整组最高 5.67 g。批测结果见 `out/v1/stage2_final/`、`out/v1/stage2_protective_final.log`。
- 无故障原十种子 10/10，最终单测 20 passed。见 `out/v1/baseline_protective_faultfree.log` 与 `out/v1/pytest_protective_final_code.log`。
- PLATE 1 定时前臂碰撞实测约 47.5 N，134.002 s 触发于悬挂阶段。纸箱已进站，复位后先退箱，再将盘放回桌面。148.10 s 退箱到位，180.84 s 视觉确认桌面姿态，192.66 s 重新夹持，203.86 s 重新悬挂，235.24 s 入箱复核通过，353.642 s 封箱到出口。整链峰值 3.96 g。批测的 PLATE 样本均未进入回桌重抓分支，该分支在定时工况单独验证。见 `out/v1/plate_return_before_setdown.log`。
- 同一工况以 2 ms 物理步重放。从碰撞到重新入箱复核，机械臂与箱体、撑盖机构、侧导板、压盖导轨、封箱机的接触为零，整链评分再次通过。见 `out/v1/plate_regrasp_contact_check.log`。

## 2026-12-01 · VASE 保护停机回撤与盲测采集冻结

- VASE 持物期复位后退出原插入动作。侧抵阶段监测腕力和双臂相对 TCP 误差，基于移动参考计算误差。侧抵仍在用时先沿世界 z 轴抬过大盖，再按抓取时建立的双臂相对姿态水平回桌，左腕确认落台后放手。撤侧抵后仅在安装位的几何包络内垂直轻放，使用常规入箱的窄开口退爪和 RGB-D 复核。包络外先垂直回撤再中止。重抓共用两次上限。B 箱在进站中或已到站时按 PLC 同步 keepout，只有等待于预工位时发进站请求。
- VASE 2 默认 F1/F2 在 49.942 s 由右臂承受 69.88 N 碰撞，50.362 s 复位，68.822 s 落台，91.542 s 完成重新抓取，230.102 s 封箱出站。峰值 3.20 g，复位与物理重抓各一次。独立定时工况在 61.002 s 施加 45 N，命中撤侧抵后下插阶段。70.602 s 垂直落放，随后视觉复核并直接进入 Step 4，185.982 s 出站，峰值 4.89 g。见 `out/v1/vase_recovery_verified/` 和 `out/v1/vase_unbraced_release_check.log`。
- 原十个无故障开发种子通过 Step 1–6 安全门，峰值 2.17–5.00 g，大盖 9.223–12.212°，接缝全部就位，无臂与线体工装接触。全功能 F1/F2 开发集 seed 0–9 通过 9/10，保护停机复位 10 次、物理重抓 6 次、视觉等待及恢复各 4 次。VASE 7 反复失去侧抵，在两次重抓后中止，峰值 2.05 g。提高搬运侧抵参考的诊断候选使保护停机落在撤侧抵阶段，随后入箱姿态复核失败。保留通过无故障开发集的 0.8 N 搬运参考。见 `out/v1/baseline_vase_recovery_dev10.log`、`out/v1/stage2_recovery_dev10/summary.json`、`out/v1/vase_carry_preload_dev_7.log`。
- VASE 4 在 `76e8cd3` 连续回放重现 166.134 s、4.443 g 的峰值，主要经大盖与缓冲垫传入。相同新版环境中 native 快照重放为 3.314 g，替换旧版盖板状态后为 3.541 g，再同时替换旧箱体位姿后为 2.712 g。替换内装状态的组合出现交接超时。快照对照表明交接对初态及重放敏感，尚无法单独归因于撑盖机构，保持 Step 6 控制参数。当前开发配置连续链为 3.793 g。见 `out/v1/vase4_handoff_initial_state.log`、`out/v1/vase4_handoff_continuous_control.log`。
- 冻结采集字段为 `held`、`force_t`、`item_force_N`、`item_intact`、`F_crack`、`g_crack`、`force_window_s`。每个控制周期保存其中最高的 10 ms 平滑接触力，取值口径与评分一致。估计误差遮罩剔除持物阶段。VASE 2 抽查 11,505 个载荷样本，峰值为 18.865 N，门限为 41.256 N，持物样本无定位误差值。F2 持续黑屏样本于 22.082 s 受控中止，HUD 视频和关键帧已落盘。批测为每个种子保留原始 NPZ、事件、曲线和关键帧。Ruff 通过，pytest 为 21 passed，新增的测试覆盖右臂停机触发及先抬升再回桌的顺序。见 `out/v1/pytest_vase_recovery_final.log`、`out/v1/f2_hud_schema_dev/`。

## 2026-12-01 · 80 回合冻结盲测

- 四组配对故障实验及无故障留出组均使用 `4387a067bfab208ecd87381daec9481401d6b750`。80 例逐次核对 JSON、NPZ、图表与关键帧。带故障的 40 例同时生成 HUD 视频。采集校验见 `out/v1/blind_artifact_validation.log`。

| 种子 | 模式 | 整链通过 | 保护停机复位 | 物理重抓 | 视觉恢复 / 等待 |
|---|---|---:|---:|---:|---:|
| 500–509 | 完整 | 6/10 | 10 | 8 | 5/5 |
| 500–509 | 关闭恢复 | 0/10 | 0 | 0 | 0/0 |
| 500–509 | 关闭滤波 | 6/10 | 10 | 8 | 5/5 |
| 500–509 | 关闭导纳 | 0/10 | 9 | 0 | 5/5 |
| 510–549 | 无故障留出 | 38/40 | 0 | 0 | 0/0 |

- 完整组与关闭滤波组的逐例通过结果一致。完整组 VASE 500、509 在两次物理重抓后仍失去侧抵，分别以 2.04 g、2.02 g 中止。VASE 506 在 F1 碰撞窗口内达 8.62 g，VASE 508 在恢复进入 Step 4 后达 17.71 g，两例均因 `item_intact=False` 判失败。关闭导纳组 VASE 508 未建立侧抵，峰值 9.37 g。
- 无故障组 40 例物品均完整。PLATE 522 五轮滑边未到位，PLATE 537 顶垫抓取失败。PLATE 最高为 seed 528 的 6.64 g，VASE 最高为 4.34 g。
- 批测原始日志与汇总位于 `out/v1/blind_faults_500_509.log`、`out/v1/blind_faultfree_510_549.log` 及对应目录下的 `summary.json`。报告可使用关闭导纳的 VASE 508、完整组的 VASE 506 或 508，以及独立的持续黑屏样本分析失败模式。

## 2026-12-02 · 侧抵、顶垫与入料修复

- VASE 搬运继承实际侧抵位移。低力持续 0.6 s 时暂停进给，以 1 mm/s、最多 2 mm 和 2 s 补接触，确认稳定后恢复原导纳中心与路径。夹距、相对位姿、冲击及 PLC 停机仍独立监测。B 顶垫在左手离开箱口后取得 RGB-D 瓶口位置，按箱壁余量对齐孔位，最后 30 mm 限速 10 mm/s、向下指令超前量 0.7 mm；接触阻力超过 2.5 N 则退回。
- 入料半宽改为 160 mm。PLATE 522 的停带偏航由 −68.8° 恢复至约 −9°。夹取失败时限开并沿进爪方向撤回，重抓前增加 6 mm 悬出裕量。A 顶垫抓取失败时限制开度并垂直退出。A 箱前手抬升采用 150 mm，原交接 y 边界继续使用。
- 重点复测五例均完成封箱出站且物品完整。VASE 500、508、509 峰值分别为 2.89、3.11、3.30 g；PLATE 522、537 分别为 4.96、4.64 g。三例 VASE 使用 F1/F2，两个 PLATE 工况关闭 F1/F2。见 `out/v1/refinement_freeze_focus/`（VASE）和 `out/v1/refinement_rail150_522.log`、`out/v1/refinement_rail150_537.log`。
- 原无故障组 10/10，已核验各例接缝、折盖、出站和臂部对线体工装零接触。PLATE 滑边峰值 4.02–5.66 g。带故障开发组基于 180 mm 候选为 9/10，VASE 7 因 B 顶垫未达释放位而退回中止。150 mm 候选下单独复测带故障 PLATE 6 通过，5.38 g；同起点补放记录右腕与左爪底座、连杆接触。此处零工装接触统计只覆盖导轨、封箱机、线端和撑盖机构。可达性探针 0 个不可行位姿。Ruff 通过，pytest 28 passed。见 `out/v1/refinement_freeze_baseline.log`（VASE）、`out/v1/refinement_rail150_plates.log`、`out/v1/refinement_reach160.log`、`out/v1/refinement_rail150_pytest.log`。
- 500–509 与 510–549 保留为历史评估，诊断用样本转入开发验证。新盲测采用 600–609 四组配对（7 PLATE、3 VASE）和 610–649 无故障留出（20 PLATE、20 VASE）。VASE 506 的原始 F1 冲击超阈记录保留为失败案例。

## 2026-12-02 · 前一版本（7d54f20）盲测结果

- 前一版本盲测使用提交 `7d54f20e62c5797b8e679d2cb3daf1ab6afc815d`。故障组 600–609 的品类为 7 PLATE、3 VASE。完整模式 10/10，关闭恢复 0/10，关闭滤波 8/10，关闭导纳 0/10。完整模式保护停机复位 10 次、物理重抓 5 次、视觉等待及恢复 8 次，最高峰值 6.77 g。逐例产物在 `out/v1/blind_faults_600_609/`。
- 无故障留出 610–649 分层为 20 PLATE、20 VASE，整链通过 37/40。PLATE 624 物品完整性失败，峰值 8.61 g。VASE 635 与 641 在 Step 6 手爪交接超时，峰值分别为 3.17 g 与 2.67 g，物品保持直立完整。无故障批测产物在 `out/v1/blind_faultfree_610_649/`。
- 600–649 盲测中没有调整阈值或跳过失败记录。PLATE 624、VASE 635、VASE 641 作为历史留出失败案例。F1 物理冲击案例 VASE 506 仍保留在历史盲测记录中。

## 2026-12-02 · 冻结后诊断与开发补跑

- 600–649 结果因撑盖收回时盖板自合问题（见下节）降级为前一版本的历史诊断样本，最终盲测改用 700–749。该次冻结和开跑缺少事前确认。以后每次提交和批量实验开跑前须回报最近三次提交、种子号段和冻结哈希，收到明确确认后才能执行。冻结、启用新种子号段和合入也须事前确认。
- 冻结 NPZ 离线复核覆盖 20 个 PLATE 的滑边峰值，中位数 5.409 g，范围 4.295–8.607 g，7 例达到 6.0 g。PLATE 603 在 104.082–104.522 s 的保护停机窗口内于 104.222 s 达 6.77 g。VASE 635 和 641 均在左手松开后 5.520 s 交接超时，右手 TCP 世界 y 终值分别比 223 mm 触发线少 10.51 和 14.57 mm。历史 VASE 506 的 F1 物理冲击案例维持原归属。见 `out/v1/diagnostic_plate_slide_610_649_and_603.log` 和 `out/v1/diagnostic_vase_step6_635_641.log`。
- 150 mm 前手抬升版本冻结前的带故障开发回归仅覆盖 PLATE 6。该例补放重放记录右腕对左爪底座和左爪连杆共两对臂间接触。无故障开发回归的零接触只统计导轨、封箱机、线端和撑盖机构。方法学和分类失败分析已记录在 `report/report.md` 的 v1.0 部分。

## 2026-12-02 · 撑盖收回真实性问题

- 审查方在 `7d54f20` 上复现 B 箱盖板自合。双臂保持 HOME，收到 `holders=retracted` 后，大盖约在 0.14–0.38 s 从 150° 回摆至约 85°，最快约 330°/s。导条直接撤离后折痕回弹失去约束。
- 修复前对照在 `7d54f20e62c5797b8e679d2cb3daf1ab6afc815d` 的 150 mm 版本上补跑开发种子 0–9，完整模式且 F1/F2 全开。通过 9/10，PLATE 3/3、VASE 6/7，最高 5.64 g（PLATE 9）。VASE 7 在 B 顶垫放置阶段达到 2.5 N 阻力并中止，整链峰值 2.09 g。10 次保护停机复位、5 次物理重抓、4 次视觉等待后恢复。见 `out/v1/diagnostic_dev_f1f2_0_9_7d54f20.log` 及同名目录下的 `summary.json` 和 `full.json`。
- 撑盖修复基于文档提交 `8d23164`，代码尚未冻结。四根导条在 1.05 s 内沿各自铰链圆弧扶正盖板至约 92°，然后抬过盖尖，沿原方向横移并下降到原停放位。增加抬升是因为直接横移会推开已扶正的盖板。PLC 在两段计时结束且导条到位后上报 `holders_clear`。
- HOME 探针逐 20 ms 打印角度和导条接触力，按 2 ms 物理步检查接触与速度。A/B 箱峰值分别为 79.306/80.036°/s，扶正段四片盖板均持续接触，最后接触角分别为 91.95–93.38° 和 91.79–93.27°。两箱均在 1.650 s 上报 `holders_clear`，臂部与盖板或导条接触 0 对。见 `out/v1/holder_retraction_A.log`、`out/v1/holder_retraction_B.log`。
- 无故障 VASE 0 的 Step 5 录像包含撑盖收回前、扶正中、撤离完成和大盖接缝四帧。该例接缝通过、封箱并到达出口，整链峰值 3.11 g。见 `out/v1/holder_retraction_video/step5.mp4` 和 `out/v1/holder_retraction_video.log`。Ruff 通过，pytest 28 passed。
- 经确认完成开发种子 0–9 的两组完整回归。F1/F2 全关与全开均为 7/10，VASE 7/7、PLATE 0/3，物品完整均为 10/10，最高峰值分别为 5.38 g 与 5.52 g。两组的 PLATE 1、6、9 均在发出收回指令前进站超时，箱中心 y 停在约 −0.354 m。修复前带故障对照中这三例均通过，新出现的进站失败尚未隔离到具体接触对。VASE 7 在新带故障组通过，峰值 3.40 g。两组汇总见 `out/v1/holder_retraction_dev_faultfree/summary.json` 和 `out/v1/holder_retraction_dev_faults/summary.json`，逐例与故障时序见各自的 `full.json`。本轮停在第 4 步，补丁待冻结。

## 2026-12-02 · 导条运输锁与 A 箱进站回归

- PLATE 1 无故障逐 20 ms 对照。128.042 s 发出进站指令时，原撑盖补丁的四根导条高度关节已经偏移 1.517、1.521、0.643、0.643 mm，冻结版导条相对共用升降架固定。首个接触对集合差异在 128.082 s，箱底与底垫 `cushion_bottomA_g0` 在新版仍有约 0.004 N 接触。130.462 s，箱底同时接触进料皮带与工位滚筒，法向力分别为 7.776、3.711 N，冻结版同拍为 5.335、2.725 N。原补丁的箱体停在 y = −0.354 m，托架随后停在同处。
- 扶正指令前以 MuJoCo 关节等式锁定四个相对高度关节，采用共用升降架保持运输高度。接到收回指令后释放锁定，以原扶正、撤离轨迹运动。两段轨迹共用 `smoothstep`。修复后进站指令发出时四轴残余偏移为 1.38–1.93 µm，PLATE 1 在 6.900 s 到站，与 `7d54f20` 一致。A/B 箱 HOME 探针最高 79.984/79.571°/s，四片盖板在扶正段每个物理步均与导条接触，最后接触角为 91.83–93.46°，两箱均于 1.650 s 清空。轨迹及探针见 `out/v1/holder_station_trace/`。Ruff 通过，pytest 28 passed。
- 开发种子 0–9 逐例同工况对照。无故障由 10/10 降至 9/10，带故障维持 9/10。PLATE 1、6、9 两组均恢复进站并通过整链。修复后两组物品完整均为 10/10，峰值上限分别为 5.38 g 与 5.41 g。无故障 VASE 3 接缝通过、左手在 169.142 s 松开，174.662 s 右手交接超时，冻结对照通过。带故障 VASE 7 两版本均在 Step 4 顶垫放置中止。见 `out/v1/holder_station_trace/` 下 `control_7d54f20_faultfree/`、`latch_dev_faultfree/`、`latch_dev_faults/` 各自的 `summary.json` 与 `full.json`。工作树停在验证后的未提交状态。

## 2026-12-02 · Step 6 交接时提前退出先松手的一侧

- 撑盖与运输锁独立提交 `270bed32940869c890f8988c88fed01850727c9a`。VASE 3 无故障连续链按 20 ms 对照。该提交在 169.142 s 松左手。170.362 s，B 箱大盖与入轨斜面法向力 37.34 N，左爪底座与右腕碰撞几何的间隙为 −1.755 mm。随后最近障碍仍以左爪底座与右腕为主。174.662 s 超时时右手 TCP y 为 207.85 mm，目标 225 mm，箱中心 y 为 240.99 mm。右指垫仍接触大盖，距最近导轨约 38.29 mm。法向导纳在停滞期间曾离开 −12 mm 限位。见 `out/v1/step6_handoff/trace_constraints.log` 与 `trace_7d54f20.log`。
- 首次试验在剩余手停滞后卸载，VASE 3 仍超时。正式补丁让先松手的一侧按原竖直抬升后立即继续朝原安全位退出，为另一侧释放手腕通道，保留原交接线与超时。完整 VASE 3 在 170.302 s 到达右手交接线并松手，179.902 s 封箱出站，整链峰值 3.30 g。见 `out/v1/step6_handoff/trace_clear_first.log`。
- 开发组 0–9 无故障从 9/10 升至 10/10，整链最高峰 5.38 g。带故障维持 9/10，九例进入 Step 6 并全部通过，VASE 7 仍在 Step 4 中止，整链最高峰 5.41 g。指定 30 例 VASE 无故障 Step 6 从 28/30 升至 30/30，VASE 59 恢复封箱，VASE 93 恢复交接。阶段内最高峰值从 4.344 g 升至 5.192 g，修复后最高为 VASE 66。逐例对比与四组汇总见 `out/v1/step6_handoff/comparison.md` 及同目录的 `fixed_dev_faultfree/`、`fixed_dev_faults/`、`holders_vase30_measured/`、`fixed_vase30/`。Ruff 通过，pytest 28 passed。
- 在 Step 6 独立提交 `ba3e4acd9340ee92adf57dd1703283c6fa9048bc` 上完成 50–99 号段指定的 20 个 PLATE 无故障开发回归。A 箱 20/20 均在收到进站指令后 6.900 s 到站，20/20 完成 Step 6。整链评分通过 19/20。PLATE 79 滑边在 101.996 s 达 7.255 g，超过 7.0 g 门限，物品完整性评分失败，该例仍封箱出站。PLATE 54 滑边 6.909 g，距门限 0.091 g。见 `out/v1/plate_pre_freeze/results/summary.json`、`full.json` 和 `out/v1/plate_pre_freeze/run.log`。

## 2026-12-02 · v1.0 最终盲测冻结

- 冻结提交为 `386c08e3f9304c194072630097f76106a7dff78d`，标签 `freeze-v1.0`。冻结前 `git status --porcelain` 的跟踪文件为空，未跟踪内容仅为 `out/`、`AGENTS.md` 和 `CLAUDE.md`。700–709 与 710–749 的运行日志和 summary 均写入该冻结哈希。
- 700–709 配对故障组按品类为 PLATE 6、VASE 4。完整模式 PLATE 6/6、VASE 4/4，合计 10/10。关闭恢复 0/10，关闭滤波 PLATE 6/6、VASE 4/4，关闭导纳 PLATE 1/6、VASE 0/4。带故障产物有 40 个 HUD 视频。见 `out/v1/final_faults_700_709/summary.json` 和 `run.log`。
- 710–749 无故障留出按品类为 PLATE 22、VASE 18。完整模式 PLATE 20/22、VASE 17/18，合计 37/40。失败为 PLATE 710 滑边 7.42 g、PLATE 747 滑边 7.55 g，以及 VASE 728 顶垫释放位姿外偏 8.5 mm，峰值 2.12 g。见 `out/v1/final_faultfree_710_749/summary.json` 和 `run.log`。本轮不再重跑、不改代码、不改报告结论。

## 2026-12-02 · v1.0 交付核查

- 报告仅采用 `freeze-v1.0` 对应的 `386c08e3f9304c194072630097f76106a7dff78d` 最终盲测作为主结果。完整带故障组 10/10，无故障留出 37/40。报告按品类列 Wilson 95% 区间，单列开发阶段 F2 标定，保留历史 VASE 506 冲击案例。留出 PLATE 滑边接触力从冻结 NPZ 复算，9/22 达到 6 g，seed 740 为 6.98 g。
- 交付 PDF 共 3 页，MP4 共 45.00 s。MP4 复用冻结 HUD 录像，包含 VASE 703 导条扶正、F1 停机复位与重抓、PLATE 701 的 F2 等待及重连、关闭导纳的 VASE 703 侧抵失败。构建日志见 `out/v1/rebuild_report_pdf.log` 与 `out/v1/rebuild_demo_video.log`。
- macOS arm64 全新 conda Python 3.13.18 环境安装通过，Ruff 通过，pytest 28 passed。带故障开发 seed 0 完成封箱出站，整链峰值 4.14 g，耗时 131.72 s。复现命令及耗时见 `README.md`。日志为 `out/v1/repro_setup_timed.log`、`out/v1/repro_final_checks.log` 与 `out/v1/repro_demo.log`。交付变更留在工作树待审。

## 2026-12-02 · v1.1：去掉撑盖导条、故障按回合随机触发（未提交）

- 方法学：700–709 已在 `freeze-v1.0` 上曝光，本节的 v1.1 结果均属诊断，不是盲测。用户确认复用已跑过的种子，不新开种子段。
- 盖板：删除四根撑盖导条及其升降架、运输锁、收回时序和规划器避让体。开箱机把顶盖预折到 110°，`cartons.crease.rest0_deg: 110`。盖板从上线到 Step 5 只靠折痕记忆保持该角度，只有机械臂会动它。试过 130°：+y 端短边盖板的外侧被下游压条引导段（y=0.30）挡住，两只手都只能侧手刮，VASE 703 因此震裂（31.5 N）。所以退回 110°，Step 5 进入姿态沿用第一轮在 110° 下的示教值。
- 工位新增后挡块 `back_stop`：纸箱到达闸门时升起，`carton_return` 时降下。去掉导条后，手推盖板会把纸箱后推 11 cm（PLATE 707，y 从 0.006 降到 −0.113）。大盖进入间距统一为 FLAP_CLEAR + 18 mm，不再给 B 箱单设 0。原 0 间距下，B 箱左手入位时会把大盖从 110° 撞开到 158°。
- 故障：F1、F2 各自按 `p_episode: 0.5` 逐回合抽签，链路中断仅在 F2 抽中时排程。抽签多消耗一个主 RNG 数，因此 F1 的时刻与 v1.0 不同。
- 700–709 首轮 8/10。PLATE 702：F1 在推边时撞击，物品力 41 N，复位后继续推边再到 42.5 N，峰值 7.2 g，超出 7.0 g 门限。这是 Step 2 的既有行为，本轮未改。VASE 704：未抽中故障，Step 3 侧抵反复失去接触，进入恢复后被"抬升未越过盖尖"判定中止。
- 由此修了两处，均为 VASE 通用逻辑。(1) 恢复抬升的指令值等于检查阈值。110° 下盖尖 + 15 mm 首次超过 VASE_LIFT，跟踪略差即被判失败，现改为检查至少越过盖尖半个余量（7.5 mm）。(2) 花瓶先在箱口正上方（盖尖 + 15 mm）停稳，撤掉侧抵手，再由颈部手单独竖直下放。110° 下需要带侧抵下降 7.4 cm，v1.0 为 3.9 cm，下降越长侧抵越容易松脱。v1.1 首轮 4 个 VASE 中 3 个出现重贴，v1.0 的 22 个 VASE 回合中只有 2 个。无侧抵下放段的恢复包络上限同步改为盖尖 + 15 mm。
- 修复后重跑全部 4 个 VASE 种子，侧抵重贴 0 次。703、704、709 成功，706 在 Step 5 中止：B 箱左侧大盖被手指推到 81° 后脱手弹回，右手卡在 175.8 N。PLATE 种子不经过上述 VASE 代码，结果沿用首轮。当前 700–709 为 8/10，失败为 702（F1 推边超限）和 706（B 箱左大盖脱手）。
- PLATE 707 视频经用户目视确认，见 `out/v1.1/footage/v11_full_707_PLATE/`。首轮批次见 `out/v1.1/batch_700_709/`，单例复跑见 `out/v1.1/check_70x.log`。Ruff 通过，pytest 28 passed。
- 706 复查后改正上一条的归因。B 箱大盖由右臂按绕行路线进入：先抬高，再用不经检查的笛卡尔直线下降到进入位。下降途中左腕 2 撞上右上臂，约 400 N，规划器事后看到 −11 mm 穿透。大盖脱手是这次撞击的后果，不是原因。
- 修复分三步。(1) 绕行下降改为按关节路点走。`control/motion.py` 的 `_vertical_path` 从进入位逐层往上解出 10 个路点，每层都从下一层出发求解，相邻路点之间做碰撞检查，最后反向执行。整条路线在臂动之前就规划并检查完。(2) B 箱大盖改为与 A 相同的分工：左手远侧、右手近侧（LF）。原 LN 下，左手的近侧进入两种先后顺序都没有无碰撞路线。(3) 自碰撞检查补上腕 1/2/3 及爪对肩、上臂这两组非相邻连杆，`control/ik.py`。原来只查前三节对爪，前臂与腕 1 相邻，仍只对爪检查。
- 第 (3) 条的来由：改完 (1)(2) 后，VASE 4/4 通过，但 PLATE 705/707/708 在大盖处失败。708 的接触记录显示，右臂下降时腕 1 撞肩 347 N、腕 2 撞上臂 366 N，原检查看不到这两组。查出 A、B 两箱右手大盖的示教种子本身就是自穿透的（A −2 mm，B −27 mm）。在 0° 工具倾角下，右手要够到近侧大盖就必须把腕部折回压在上臂上。扫描倾角后选右手进入倾角 +25°（`tilt_entry_right: 25`，A、B 同值）。进入位自碰撞间隙 A 9 mm、B 41 mm，整段折盖扫描中最小间隙 A 4 mm（等于 IK 碰撞限的下界）、B 33 mm。种子按新倾角在碰撞限下重解。
- 700–709 重跑 9/10：PLATE 6 中 5 例成功，VASE 4/4。唯一失败为 702 的 F1 推边超限，7.2 g，与首轮相同，属 Step 2 既有行为。成功例中最高峰值为 PLATE 708 的 6.31 g（发生在 81.6 s，Step 2 滑边）。VASE 最高 4.26 g。见 `out/v1.1/batch5_700_709/summary.json`、`full.json`。中间两轮（直接关节下降 1/10、自上而下路点 6/10）已被覆盖，不作为结果。Ruff 通过，pytest 28 passed。

## 2026-12-02 · v1.5：合并 v1.0 框架与 v1.1 盖板处理（未提交）

- 决定（用户）：v1.0 的实验在撑盖导条下取得，导条收回时盖板无人触碰却自己运动，不符合真实工位，因此 v1.0 结果全部弃用。v1.1 是在 700–709 上的诊断修复，不单独发布。两者合并为 v1.5：沿用 v1.0 的工位、感知、状态机、F1/F2 故障与恢复、导纳控制，以及 v1.1 的 110° 预折盖、后挡块、F1/F2 按回合抽签、绕行路点规划、自碰撞检查和右手 +25° 进入倾角。
- 整理：版本标签与默认输出目录改为 v1.5（`out/v1.5/`）。`PLAN.md` 的工位、Step 5、F1/F2、keepout、种子纪律和设计决策 V5/V6 按 v1.5 改写。`out/v1/`、`out/v1.1/` 移到本地 `out/archive/v1.0`、`out/archive/v1.1`，不入库。`freeze-v1.0` 标签保留，代码可随时取回。`config.yaml` 示教点注释不再指向已删除的 `experiments/teach_plate.py`。
- 标定沿用：`out/v1.5/calibrate_*` 复制自 v1.0 标定。F2 只涉及感知，F1 外力作用在持物阶段，与盖板机构无关（推断，未重测）。
- 种子纪律：0–99 为开发种子，可调参。500–549、600–649、700–749 已曝光，只做诊断。冻结 `freeze-v1.5` 后用 800–809 做带故障主实验与配对消融，810–849 做无故障留出，跑完不再调参。
- 下一步：v1.1 的修复只在 700–709 上调过，先在开发种子 0–99 上做带故障回归，检查是否过拟合。
- 故障分组（用户选定做法 B）：去掉每回合 50% 抽签（`p_episode`）。无故障组用 `--no-f1 --no-f2`，一次故障都没有。带故障组每回合 F1、F2 都发生，时刻、手臂、力的大小和方向、断线窗口和时长仍按种子随机。原抽签下约一半回合不遇故障，配对消融的差距会被冲淡。断线窗口按品类在该品类实际经过的相机采集中选：PLATE 为识别或滑边复测，VASE 只有识别。原先 VASE 抽到滑边复测时断线永远不会发生。Ruff 通过，pytest 28 passed。
- 开发回归 0–99（带故障组设定）已启动，输出 `out/v1.5/dev_0_99/`。

## 2026-12-02 · v1.5 开发回归第 1–3 轮与 Step 5 双臂间距修复（未提交）

- 第 1 轮 `out/v1.5/dev_0_99/`（带故障组，后挡块固定在到站位）：88/100，PLATE 35/39、VASE 53/61。主要失败为 `front_under_rails` 超时 3 例、封箱超时 2 例。复查发现推盖时纸箱在工位内仍可后滑约 12 mm。当时还没有臂间碰撞监测，这一轮的接触数据缺失。
- 后挡块改为到站时按箱体实际后沿定位：`back - lateral_gap - t/2` 处升起，工位几何更新只允许它下降（`sim/world.py`）。同时新增仅供评分的机器人碰撞监测 `_monitor_robot_contact`：统计两臂之间（指垫对指垫除外）和同臂近端（基座、肩、上臂）对远端连杆的接触，峰值力写入评分 `robot_contact`。控制器不读取该值。
- 第 2 轮 `out/v1.5/dev2_0_99/`：75/100，96 例出现 >5 N 臂间接触，约 500 N 量级，集中在大盖折叠段。离线配对扫描显示，两手按 ±iy/4 同时折大盖时，在窄箱上两臂没有无碰撞的同时可行解。
- 修复：(1) 大盖手位改为沿箱长 `along` 比例（A 0.30、B 0.40，`fsm/skills.py: seam_hand_y`），Step 6 压盖跟随也用同一位置。(2) 右手进入倾角 45°，示教种子在碰撞限下重解。(3) `control/arm_ctrl.py` 新增指令守卫：新指令使两臂或自碰撞间隙低于 2 mm 且比上一拍更小时，冻结能恢复间隙的一只臂，否则两只都冻结。间隙由 `control/ik.py: robot_clearance` 按机器人运动学计算，不读仿真真值。
- 第 3 轮 `out/v1.5/dev3_0_99/`：72/100，>5 N 臂间接触降至 1 例。新瓶颈为 Step 6 `press-follow did not reach the TCP handoff` 19 例：守卫冻结两臂时先松手一侧无法退出。
- 第 4 轮前的修复，均为两种箱型、两只手共用的逻辑：(1) 守卫按单臂冻结，Step 6 先松手的一侧在抬升时随产线速度向下游漂移，让出另一只手腕的通道。(2) 短盖改为一只手折完回 HOME 后再折另一只，避免两臂在窄箱上方会合时被守卫卡住。(3) Step 5 进入不允许翻转腕部 IK 解（`flip_ok=False`），避免翻腕时扫到盖板。(4) 折盖推力由折痕模型推导：`1.25 ×（k·(rest0−终止角) + 摩擦）/ (0.8·盖深)`，A 6.32 N、B 5.92 N，替代固定 4 N。原 4 N 只能把短盖推到 17°，低于 15° 屈服角所需的形变，松手后回弹。(5) 短盖折到位后保压 1.5 s，导纳阻尼升至 300，使折痕屈服定型。大盖不保压：保压会让接缝检查时的反力升到 37.8 N。
- 12 个种子（0、1、10、15、21、26、31、47、52、88、93、99）冒烟测试 12/12 通过，臂间接触 0 N。Ruff 通过，pytest 28 passed。第 4 轮全量回归输出 `out/v1.5/dev4_0_99/`，代码哈希见同名 `.codehash`。

## 2026-12-02 · v1.5 开发回归第 4 轮与 Step 6 交接僵持（未提交）

- 第 4 轮 `out/v1.5/dev4_0_99/`：90/100，PLATE 36/39、VASE 54/61。机器人碰撞监测 >5 N 的回合为 0。成功回合最高峰值 6.78 g。
- 5 例为 B 箱 Step 6 交接超时（VASE 18、43、44、71、72）。守卫逐拍记录（VASE 18、72）：左手在 y=0.24 松开并抬升后，右手随纸箱前进，右腕 2 在右手前方约 0.1 m，迎面接近左腕 3。两只臂的下一步指令都会缩小间隙，守卫同时冻结两臂。实测间隙停在 0.3 mm，直到 7 s 超时。B 箱的 `push_lead` 为 0.12 m（A 为 0.06 m），右手追近得更快，所以只在 B 箱出现。
- 先试过把先松手一侧的抬升统一提高到 0.15 m：5 例中救回 3 例，但 VASE 44 出现 134 N 的右腕 2 对左爪连接座碰撞，18、72 仍超时。该方案不采用。
- 采用的修复（两种箱型通用）：先松手的一只手保持压盖时的队形，一边抬升，一边按跟随指令同步向下游移动，两手的 y 间距始终等于压盖时已知无碰撞的间距。另一只手松开时冻结该偏移。删除原"抬升后转向安全位"的分支与 `RAIL_CLEAR_SPEED`。抬升统一为 0.15 m（`FRONT_RAIL_LIFT`），去掉按箱型的分支。下游段最高约到 y=0.42，在压条引导段上方，离封箱机 0.65 m 很远（推断，按几何计算）。
- 验证：VASE 18、43、44、71、72 与 0、10，以及 PLATE 1，共 8/8 通过，臂间接触均为 0 N。
- 其余 5 例失败均在 F1 保护停机后的恢复路径上，并且从第 1 轮起每轮都失败（84 在第 1 轮通过）：VASE 28 恢复时放回箱中但不直立；PLATE 63 恢复后 30 s 未等到纸箱到站；PLATE 68 恢复后座位核验失败；PLATE 56 整链通过，但峰值 7.9 g 超过门限；VASE 84 恢复后顶垫对位残差 5.6 mm，下放受阻 2.7 N。这些发生在 Step 5 之前，与本轮盖板改动无关（推断）。
- 第 5 轮全量回归 `out/v1.5/dev5_0_99/` 已启动。

## 2026-12-02 · 遗留失败排查：PLATE 63、VASE 84（未提交）

- 用户选定：先查 63、84，28、56、68 作为失败案例保留，不再修。
- PLATE 63（恢复后 30 s 等不到纸箱到站）。逐 0.5 s 工位记录：`hang_plate` 在竖起动作一开始就叫纸箱进站。F1 在 130.36 s 打断竖起，此时右手仍在低处。纸箱从 130.8 s 起前进，133.5 s 停在 y=−0.259，前端短盖顶在右爪连接座上（2.3 N），输送带一直开着，之后 30 s 箱体只移动了不到 0.1 mm。恢复流程在 `locate_open_carton` 中等待到站，最终超时。这是流程顺序问题，不是物理极限。
- 修复（`fsm/skills.py: hang_plate`）：改为两手把盘子竖起、悬垂到线上方之后再叫纸箱。若 F1 在竖起过程中发生，纸箱仍停在预工位，恢复走现有的"放回桌面重抓"分支。代价是每个 PLATE 回合多出约竖起时长的等待（推断，约 3–4 s）。验证：PLATE 63、1 与 VASE 5、8，共 4/4 通过，臂间接触 0 N。VASE 在 Step 3 开始时叫纸箱，当时花瓶已抬离桌面；至今未出现同类失败，本轮不改。
- VASE 84（顶垫下放受阻 2.7 N）：保留为失败案例，不修。F1 恢复后，花瓶重新放入底垫时偏心。顶垫对位时瓶口偏 11.6 mm，目标被箱内余量限制在 6 mm，残差 5.6 mm，下放时受阻。第 1 轮到对位为止的记录与第 4 轮完全相同；第 1 轮之所以通过，峰值也更高（4.01 g 对 2.25 g），推断是因为当时纸箱在工位内还能滑动、被动让位。加后挡块后纸箱不再滑动，受阻即中止，属于正确的保护行为。
- 第 5 轮回归（`dev5`）在 63 修复前启动，跑到 35/100 时停止，存于 `out/archive/dev5_0_99_partial_prefix63`，不作为结果。第 6 轮 `out/v1.5/dev6_0_99/` 包含 Step 6 队形与 63 两处修复。

## 2026-12-03 · v1.5 开发回归第 6 轮与 A 箱 Step 6 起步冲击（未提交）

- 第 6 轮 `out/v1.5/dev6_0_99/`（含 Step 6 队形与 63 修复）：95/100，PLATE 36/39、VASE 59/61。100 回合 F1、F2、断线全部触发，保护停机与复位各 100 次，恢复 160/162。臂间接触 >5 N 为 0。PLATE 63 恢复通过。
- 失败：VASE 28、PLATE 56、PLATE 68、VASE 84 为既定失败案例，原因与第 4 轮相同。新增 PLATE 38：整链通过，但 364.79 s 物品峰值 8.08 g（63.5 N），超过 7.0 g 门限。第 4 轮该种子此阶段为 2.99 g。
- 逐例对比 PLATE 在"大盖折完"之后的物品峰值：第 6 轮几乎所有 PLATE 峰值都出现在折完后 2.1–2.4 s，正是挡停降下、滚筒启动的时刻。A 箱的跟随提前量 `push_lead`（0.06 m）在起步时一步加到目标上，B 箱则用 2 s 的 minjerk 平滑加入。同一阶跃对盘子的冲击随前序状态有较大波动（38：2.99 → 8.08 g），第 4、6 轮之间只是恢复路径的时序略有不同（推断）。
- 修复：A 箱也按 2 s minjerk 平滑加入提前量，删除按箱型的分支。验证：PLATE 38、36、49、94、81、1 共 6/6 通过，38 整链峰值 4.32 g（与第 4 轮相同，来自 Step 2）。
- 第 7 轮全量回归 `out/v1.5/dev7_0_99/` 已启动，作为冻结前的确认。

## 2026-12-03 · v1.5 开发回归第 7 轮与冻结

- 第 7 轮 `out/v1.5/dev7_0_99/`（含 A 箱提前量平滑）：96/100，PLATE 37/39、VASE 59/61。F1、F2、断线 100/100 触发，保护停机与复位各 100 次，恢复 160/162。臂间接触 >5 N 为 0。成功回合最高峰值 6.78 g。失败仅为既定失败案例 VASE 28、PLATE 56、PLATE 68、VASE 84。Ruff 通过，pytest 28 passed。
- 用户授权自行完成剩余步骤。按计划冻结为 `freeze-v1.5`，之后不再调参。最终实验：800–809 带故障组（完整、关闭恢复、关闭滤波、关闭导纳四种模式），810–849 无故障留出。

## 2026-12-03 · v1.5 最终实验（freeze-v1.5，3670a29）

- 冻结后一次性运行，未改代码或参数。两组目录内 `codehash.txt` 记录冻结哈希，工作树无已跟踪改动。
- 800–809 带故障组（每回合 F1+F2，含断线）：完整系统 9/10（PLATE 6/7、VASE 3/3，Wilson 59.6%–98.2%）；关闭恢复 0/10（10 例均在第一次断线超过 1 s 时中止）；关闭滤波 8/10（801 受撞时 7.49 g，804 恢复后座位复核失败）；关闭导纳 0/10（7 个 PLATE 推边手指滑脱，3 个 VASE 侧抵建立不了）。完整系统保护停机与复位各 10 次，恢复 17/17，重抓 6 次，视觉等待 10/10。唯一失败 PLATE 804：F1 后重新推边，峰值 7.06 g。见 `out/v1.5/final_faults_800_809/summary.json`、`fig_ablation.png`、`run.log`。
- 810–849 无故障留出：38/40（PLATE 22/23、VASE 16/17，Wilson 83.5%–98.6%）。PLATE 811 右手接缝力 13.1 N > 12 N 安全中止；VASE 815 下放后未立稳，瓶口检测失败中止。两例物品完好。最高 6.62 g。见 `out/v1.5/final_faultfree_810_849/summary.json`、`run.log`。
- 两组臂间接触 >5 N 均为 0。
- VASE 815 用冻结代码带录像重跑，结果与批次记录一致（93.382 s 中止、4.17 g），录像用于演示视频的失败案例段。
- 交付：`report/report.md` 按 v1.5 重写；`report/build_pdf.py` 优先用本机 Chrome 无头渲染（中文换行正确），无 Chrome 时退回 xhtml2pdf；新写 `report/make_video.py`，从最终批次 HUD 录像剪辑 176 s 演示视频 `report/AIR5058_demo_video.mp4`。
- 全新环境复现（2026-12-03，macOS arm64，conda Python 3.13.18）：建环境 9 s，安装依赖 11 s（本机 pip 缓存命中），Ruff 通过，pytest 28 passed（47 s），seed 0 带 F1+F2 演示 146 s 完成封箱出站（VASE，仿真 229 s，峰值 2.02 g）。日志 `out/v1.5/repro_*.log`、`repro_timing.log`。

### 2026-12-03 合并回主仓库
- 把 `claude/vase-grasp-peak-step5-angle-d00087` 快进合并到 `refactor/v2-fragile-cell`（到 `cefca7a`，标签 `freeze-v1.5` 指向 `3670a29`）。只是检出代码，没有改代码，也没有新跑实验；结果仍以上面 800–849 的记录为准。未推送。

### 2026-12-03 冻结后重构 A+B（行为不变，已回放验证）
- A 清理：删除失效的 `report/render_footage.py`（`EPISODES` 为空）及 README 引用；`calibrate_faults f1` 依赖的已删模块 `probe_v2_reach` 改为新的小模块 `experiments/ik_start.py`（从 021b0f7 原样恢复 `start_candidates` 等，`margin_deg` 改为模块函数），PLATE/VASE 持物世界冒烟通过；删未用的 `CLEAN`、`CAPSULE`、`_shade(names)`；`recorder` 抽 `_jsonable()`，改读 `FaultModel.blackout_active` 公开属性。
- B 提取共用函数（不改任何数值）：`with_translation`（control/ik.py，11 处）、`gap_ok`（三处开口检查，各自容差不变）、`measure_payload`、`call_carton`、`vision_fresh` + `VISION_FRESH_S`、`STATION_TIMEOUT`、`insert_floor_z`；删多余日志 "majors folded" 和 `sides` 别名。
- 未做 D9（`_rot_z` 换 mink）：mink 的旋转矩阵与手写版差 1e-16，会破坏逐位复现，保留手写版。
- 验证：ruff 通过，pytest 28 passed。回放 11 个冻结回合（800–809 full 801/803/804/806，801 的三种消融，810–849 full 810/811/812/815）逐字段对比冻结 `result` 行：成功与否、仿真时长、评分、故障、恢复计数全部一致；仅 8 个跑到 Step 5 的回合 `events` 少了被删的 "majors folded" 一条日志（seed 812 逐条核对：去掉该条后完全相同）；3 个在 Step 5 前结束的回合（801 no-recovery、801 noadm、815）完全相同。没有代码读取这条日志。冻结结果（800–809 full 9/10，810–849 38/40）对重构后代码仍成立。不涉及新种子，不调参。

### 2026-12-03 main 切换与中文 README
- 远程旧 main（v0.5，`719c456`）另存为分支 `archive/v0.5`；`refactor/v2-fragile-cell` 快进为新的 main。
- README 按报告结构改写为中文（任务、随机性与故障、感知规划控制、方法、结果、消融、失败案例、局限、复现、代码结构）。只改文档，代码与结果不变。

### 2026-12-03 展示优化（不重新实验）
- 参考同类项目的 README 组织方式，把 README 改成精简版：开头 2×2 演示片段（GIF 预览链接 MP4）→ 结果表 → 任务流程 → mermaid 系统图 → 快速运行 → 运行输出 → 目录树 → 局限 → 文档索引。
- 新增 `media/`：4 段片段全部剪自冻结后的带故障批次录像（VASE 803 F1 恢复、PLATE 801 推边夹取、VASE 803 折盖压盖、PLATE 801 noadm 滑脱），GIF + MP4 共约 2.3 MB。
- 新增 `sim/ perception/ control/ fsm/` 各自的 README（职责、对外接口、恢复逻辑）。
- 只改文档和展示材料；代码、结果和报告不变。
- 报告第 3 节加入同一张系统数据流图：`report/figs/fig_system.svg`（源文件，手写 SVG）和用 Chrome 渲染的 `fig_system.png`（报告引用）；PDF 已重建，仍为 7 页。

### 2026-12-03 恢复多机位素材渲染（进行中）
- 重构 A 误删了 `report/render_footage.py`（当时回合列表为空，被误判为死代码），现从 `ebec86e^` 恢复。改动：读 `FaultModel.blackout_active`；回合列表填入 7 个冻结回合（无故障 848/812、带故障 803/801、801 关闭恢复、801 关闭导纳、无故障失败 815）；核对改为读批次 `<mode>.json` 中该种子的行，并忽略重构删去的 "majors folded" 日志；F1 外力改为投影到各机位画面上的 2D 箭头并标注力的大小（原 3D 箭头几乎正对镜头且被另一臂遮挡，1080p 下仅约 60 像素可见）。
- `report/make_video.py` 改为从多机位广角标注轨剪辑，顺序：正常装箱 → 系统原理 → F1/F2 与恢复 → 消融 → 结果 → 失败案例；未核对通过的素材直接报错。
- README 按"正常演示 → 流程 → 原理 → 故障与实验 → 结果"重排。
- 结果：7 个回合全部渲染完成，`verify.json` 均为 verified=true、无差异字段（848 成功 284.8 s，812 成功 185.6 s，801 成功 288.4 s，803 成功 242.7 s，801 no-recovery 42.6 s 中止，801 noadm 149.2 s 中止，815 93.4 s 中止）。4 个进程约 45 分钟。
- README 片段改为从广角标注轨剪辑（`media/` 6 段，GIF 640 px，共约 8 MB）；完整演示视频重剪为 186 s（1920×900）。代码与冻结结果不变。
