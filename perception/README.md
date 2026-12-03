# perception/：感知（控制器侧）

只读取 `SensorPacket` 里的相机图像和标定好的相机模型，不读仿真真值。

| 文件 | 内容 |
|---|---|
| `camera.py` | 由配置生成的相机模型（内参、外参），像素与世界坐标互转 |
| `estimator.py` | `ProductEstimator`：入料带上物品的位姿与品类估计，以及箱内复核 |

**处理流程**（每帧）：

1. 与空带标定图做差得到前景，只看入料区域。
2. 完整性检查：GigE 丢包会留下整段全零像素，这些像素标为"未知"，沿用上一帧有效掩膜。
3. 取与当前跟踪一致的连通块，按最小外接矩形的填充率区分 PLATE（≈1）和 VASE（≈π/4），多帧投票锁定品类。
4. 位姿进卡尔曼滤波，离群测量被门控丢弃。双手挡住视野时冻结视觉，改用指尖运动做航位推算（`push`），手离开后 `resync` 重新测量。

**对外接口**：`update(pkt)`、`pose`（x, y, yaw）、`initialised`、`last_fix_t`、`start_classification()` / `lock_kind()`；深度复核用 `inspect(img, depth, carton)`（物品在桌上还是箱内、是否直立）和 `vase_lip(img, depth)`（瓶口位置）。

消融 `--ablate nofilter` 对应 `ProductEstimator(..., robust=False)`：去掉完整性检查、门控和滤波，直接用单帧测量。
