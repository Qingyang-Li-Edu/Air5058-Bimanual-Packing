# fsm/：任务状态机、技能与恢复（控制器侧）

| 文件 | 内容 |
|---|---|
| `context.py` | `Ctx`：最新 `SensorPacket`、`ArmCtrl`、估计器和事件日志；`wait_sensor` 在相机断线时进入 WAIT_SENSOR 暂停；`drive` 是仿真与控制器之间的主循环 |
| `skills.py` | 六个步骤的技能：`place_bottom_cushion`（Step 1）、`slide_to_edge` / `pinch_plate` / `hang_plate` 或 `grasp_vase`（Step 2）、`insert_plate` / `insert_vase`（Step 3）、`place_top_cushion`（Step 4）、`fold_flaps`（Step 5）、`step6_press_follow`（Step 6） |
| `task_fsm.py` | `run_task`：CLASSIFY → STEP1 … STEP6 → DONE；`supervision` 每拍监测保护停机、夹爪开口、跟踪误差和侧抵力；`_recover` 按被打断的步骤选择恢复路径 |

**恢复逻辑**（`--no-recovery` 时全部关闭，遇到保护停机或相机断线超过 1 s 直接中止）：

| 被打断时的状态 | 处理 |
|---|---|
| 保护停机（F1） | 暂停，等 PLC 允许复位后同步设定点，再检查握持 |
| 物品仍在手中 | 原地继续，或放回桌面后视觉重新定位、重抓（最多 2 次） |
| PLATE 竖起途中 | 纸箱退回预工位，盘子放回桌面重新推边 |
| 物品已在箱内 | 深度图复核座位，通过则从 Step 4 继续 |
| 无法确认安全 | `TaskAbort`，不冒险继续 |

所有技能都只读取 `ctx.pkt`（传感器）和 PLC 状态，不读取 `eval/` 或 MuJoCo 数据。
