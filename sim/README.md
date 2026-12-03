# sim/：仿真环境（环境侧，不属于控制器）

负责 MuJoCo 模型与数据、传送带和工位机构、纸箱折痕、封箱机、故障注入，以及评分用的接触力监测。控制器看不到这里的任何内部状态。

| 文件 | 内容 |
|---|---|
| `scene_builder.py` | 用 MjSpec 搭建工位：两台 UR5e + 2F-85、入料带、纸箱线、缓冲垫料仓。`build(cfg, robot_only=True)` 给控制器生成只含机器人和静态工位的运动学模型 |
| `world.py` | `World`：仿真主循环、模拟 PLC（入料停止、纸箱进站/退回、挡停、封箱）、F1 保护停机与复位 |
| `uncertainty.py` | `sample_episode` 按种子抽取随机初始（R1、R2）；`FaultModel` 产生 F1 前臂撞击和 F2 相机丢包、断线 |

**对控制器的接口**（只有这两样）：

- 输出 `SensorPacket`：关节编码器 `q/dq`、夹爪开度 `grip`、腕部 F/T `ft`、俯视 RGB `overhead`（丢帧时为空）、按需的深度图 `depth`、PLC 状态位 `station`。
- 输入命令字典：关节目标 `q`、夹爪目标 `grip`（可选 `grip_force`）、工位请求 `station`（如 `feed_carton`、`carton_advance`、`gate`）。

```python
from sim.world import World
w = World(seed=801, f1=True, f2=True)
pkt = w.step(None, n=1)          # SensorPacket
```
