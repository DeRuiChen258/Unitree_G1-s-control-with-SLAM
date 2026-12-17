# 交错三柱中路蛇形穿行与视觉参照物引导验证（`pillar_slalom_v185`）

针对早期 `pillar_v159` 存在从外侧绕过柱阵的问题，本轮将 Task 02 升级为**交错三圆柱中路蛇形通道 + 蓝色地面视觉参照物引导**：

1. **交错中路防外绕布局（`simulation/mission_assets.py`）**：
   - 3 根 64 边形真实圆柱（`Pillar0 / Pillar1 / Pillar2`）沿 X 轴每隔 `2.0 m` 交替错位分布：`Pillar0` 封堵中线（`y ∈ [0.06, 0.12] m`），`Pillar1` 与 `Pillar2` 分别位于左右两侧（`±[0.66, 0.74] m`）；
   - 两侧布设实体通道围墙 `BarrierLaneLeft / BarrierLaneRight`（`y = ±1.55 m`），柱体与围墙间净缝仅 `~0.63 m`（小于机身宽度），从几何上杜绝外侧绕行；
   - 在 3 处中路缺口地面铺设无碰撞蓝色视觉参照物 `VisualGuide0 / VisualGuide1 / VisualGuide2`（`CollisionEnabled=False`，`color=(0.03, 0.12, 0.92)`）。
2. **纯视觉蓝色参照物检测与滞回顺序引导（`vision.py`、`hiking_policy.py`、`fusion.py`、`route_bearing.py`）**：
   - 在线复用原生 C++ `detect_color_object(..., channel=2)` 在渲染 RGB-D 画面中检测蓝色地面参照物 3D 位置，全程零特权读取；
   - 采用滞回窗口（进入：`dist > 0.95 m` 且 `forward·Δ > 0.45 m`；释放：`dist < 0.80 m` 或 `forward·Δ < 0.25 m`）逐个切换 `VisualGuide0 → VisualGuide1 → VisualGuide2 → VisualGoalMarker`；
   - 参照物引导期间抑制 `FAST` 冲刺、将地图导航观测栅格有效时长放宽至 `1.5 s` 防止转弯误触发 `HOLD`，并将引导段偏航平滑限幅至 `±0.32 rad/s`（斜率 `0.85 rad/s²`），终点采用 `0.72 m` 制动裕度无碰停稳。

## 实测通过结果（`pillar_slalom_v185_603`）

| 种子 | 柱体与参照物布局 (x, y) m | 机器人中路穿行轨迹 (x, y) m | 通过柱数 | 目标距离 m | 最大倾角 rad | 违规接触步 | 最大穿透 mm | 时长 s | 评估结果 | 留痕 |
|---|---|---|---:|---:|---:|---:|---:|---:|---|---|
| **603** | `Pillar0 (1.78, +0.06)`<br>`Pillar1 (3.78, -0.74)`<br>`Pillar2 (5.78, +0.72)`<br>`Guide0 (1.93, -0.65)`<br>`Guide1 (3.93, +0.30)`<br>`Guide2 (5.98, -0.12)`<br>`Goal (8.08, +0.06)` | `(-0.03, -0.04)` → `(1.56, -0.61)`（**Pillar0 右侧**）→ `(3.32, +0.29)`（**Pillar1 左侧**）→ `(5.80, -0.28)`（**Pillar2 右侧**）→ `(8.15, -0.56)`（稳停） | **3/3** | **0.630** | **0.138** | **0** | **1.869** | **24.18** | **15/15 任务全通过**<br>**15/15 物理控制全通过** | [全身视频](../runs/pillar_slalom_v185_603/body.mp4) · [第一视角](../runs/pillar_slalom_v185_603/ego.mp4) · [任务评估](../runs/pillar_slalom_v185_603/pillar_navigation_evaluation.json) · [控制评估](../runs/pillar_slalom_v185_603/development_goal_evaluation_v1.json) |

- 终点前 `0.25 s` 实测速度：`0.012 m/s`（门槛 `< 0.08 m/s`）；
- MPC 激活占比：`99.88%`，全程 `0` 关节越界、`0` 柱体/围墙/标牌接触、`0` 扫掠违规。
