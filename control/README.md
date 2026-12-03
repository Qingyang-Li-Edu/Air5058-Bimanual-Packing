# control/：运动与力控制（控制器侧）

把技能给出的笛卡尔目标变成关节命令；只用机器人自身的运动学模型、编码器和腕部 F/T。

| 文件 | 内容 |
|---|---|
| `ik.py` | `DualArmIK`：基于 mink 的双臂微分 IK，带两臂之间和同臂非相邻连杆的碰撞约束；位姿工具 `pose`、`raised`、`with_translation` |
| `arm_ctrl.py` | `ArmCtrl`：每拍的笛卡尔跟踪 `track`、静态求解 `solve`、关节路径碰撞检查 `path_clear`、夹爪 `grip_to/grip_open`；腕部 F/T 去掉夹爪自重和已估计的负载后得到 `env_force`；每拍检查指令间隙，低于 2 mm 且仍在缩小时冻结该臂 |
| `admittance.py` | 全工位唯一的导纳律 `D·ẋ + K·x = f_ref − f_meas`，推边、侧抵、压垫、折盖、压盖都用它 |
| `trajectory.py` | 最小加加速度（min-jerk）时间律与 SLERP 段，双臂共用同一时间基 |
| `motion.py` | 生成器式运动原语：`movej`（关节空间）、`movel`（笛卡尔直线）、`move_to`（静态 IK + 关节移动，直接路径不通时先竖直抬手再从上方下降）、`wait`；失败时抛 `MotionFailed`，不强行执行 |

每个原语每 20 ms 控制周期 `yield` 一次，由 `fsm/` 中的技能用 `yield from` 串起来。消融 `--ablate noadm` 让 `Admittance` 输出恒为 0，即只做位置控制。
