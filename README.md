# Unitree G1 Visual Autonomous Control System (SLAM + CUDA + MPC/WBC + Dexterous Manipulation)

面向 **Unitree G1（29-DoF 全身 + Inspire FTP 五指灵巧手）** 的纯视觉自主移动与操作仿真闭环工程。系统基于 **Isaac Lab 3（Newton / MJWarp）** 与 **MuJoCo** 物理引擎，构建了从第一视角 RGB-D / IMU / 关节编码器 / 足底接触到 **ORB-SLAM3 定位、CUDA 实时地形建图、视觉-动作融合、质心滚动优化（MPC）、浮动基座约束全身控制（WBC）、C17 唯一安全门禁** 的完整控制链，并在在线控制与独立物理真值评估之间实施严格的特权隔离。

> **开发范围声明**：当前全部闭环验证均在物理仿真中完成，未连接真机或开启 DDS 控制输出；各项任务如实记录通过项与剩余边界，不以局部通过替代全任务完整验收。

---

## 1. 成果演示（GIF 实录）

> 为兼顾 GitHub 页面加载速度，下方 GIF 对长时任务做了 1.5x–2.8x 倍速压缩；每项均保留原始连续 MP4（`body.mp4` / `ego.mp4` / `dual_view.mp4`）与独立评估 JSON 留痕。

| 任务场景 | 演示效果（GIF） | 核心实测指标与留痕 |
| :--- | :---: | :--- |
| **高速无障碍大步行走**<br>（Free Motion >1 m/s） | ![Free Motion Fast Walk](docs/gifs/free_motion_fast_walk.gif) | 5/5 未知起点（601–605）实测速度 **1.042–1.076 m/s**，平均交替步长 **0.493–0.517 m**，18/18 项检查通过<br>[报告](results/reports/free_v145.md) · [视频](results/runs/free_v145b/seed_603/body.mp4) |
| **Task 01**<br>ORB-SLAM3 建图与短程目标接近 | ![Task 01 SLAM Approach](docs/gifs/task01_slam_approach.gif) | 4/5 通过（601/603/604/605），ORB 在线相机 RMSE **3.27–3.89 mm**，融合基座 RMSE **2.45–5.23 mm**，0 违规接触/越界<br>[报告](results/reports/mapping_v143.md) · [视频](results/runs/mapping_v143_601/body.mp4) |
| **Task 02**<br>交错三柱中路蛇形穿行与参照物引导 | ![Task 02 Pillar Avoidance](docs/gifs/task02_pillar_avoidance.gif) | `pillar_slalom_v185_603` 达成 **15/15 任务 + 15/15 物理控制全项通过**：蓝色地面参照物引导 **S 型中路连穿三柱**（右绕 `Pillar0` → 左绕 `Pillar1` → 右绕 `Pillar2`），0 碰撞、0 越界、最大倾角 `0.138 rad`、目标距离 `0.630 m`<br>[报告](results/reports/pillar_slalom_v185.md) · [视频](results/runs/pillar_slalom_v185_603/body.mp4) |
| **Task 03**<br>15 cm 十级楼梯上下行与收步 | ![Task 03 Stairs Ascent and Descent](docs/gifs/task03_stairs_ascent_descent.gif) | 39.205 s 走完上行 10 级、下行 9 踏面与末级地面，双足落地连续承重 **2.405 s**（V90 固定楼梯基线）<br>[报告](results/reports/v90_landing.md) · [视频](results/runs/descent_progressive_v141/body.mp4) |
| **Task 04**<br>复杂地形（变间距柱阵通过） | ![Task 04 Spaced Pillars Terrain](docs/gifs/task04_spaced_pillars_terrain.gif) | `spaced_pillars` 15/15 全项通过（`g = 0.576 m`，最大倾角 `0.162 rad`）；`narrow` 实现零碰墙穿出至 `g = 0.528 m`<br>[报告](results/reports/terrain_v171.md) · [视频](results/runs/terrain_spaced_pillars_v154_702/body.mp4) |
| **Task 05**<br>Inspire FTP 五指双手抓杯离台 | ![Task 05 Inspire FTP Cup Pickup](docs/gifs/task05_ftp_two_hand_cup_pickup.gif) | `ftp_m26` 达成 **`TASK_COMPLETE`**（44.41 s）：五指包壁 3.73 s、双侧托举净空共同保持 **1.521 s**、峰值离台 **122.4 mm**、0 碰桌、0 入杯腔<br>[报告](results/reports/ftp_missions.md) · [双视角视频](results/runs/ftp_m26/dual_view.mp4) |
| **Task 07 / 信号异常恢复**<br>头部 RGB 中断与零延迟重定位 | ![RGB Loss Recovery](docs/gifs/task07_rgb_loss_recovery.gif) | 16.00–16.64 s 注入 8/8 帧全零 RGB，中断期安全停步，ORB 原地图 0 重定位延迟 **0.0 s**；Task 01 全项通过，Task 07 零碰三柱到达终点<br>[Task01 报告](results/reports/rgb_loss_v144.md) · [Task07 报告](results/reports/task07_rgb_loss_v166.md) |

---

## 2. 系统架构与特权隔离

系统采用 **C++17 / CUDA / C17 核心 + Python 仿真编排** 的混合架构，严格分离“在线感知控制通道”与“离线真值评估通道”：在线控制器仅能读取渲染 RGB-D、IMU、关节编码器、足底接触力和语义指令，无法访问场景布局 JSON、物体真值坐标或物理引擎内部状态。

```mermaid
flowchart TD
    Sim["Isaac Lab 3 (Newton / MJWarp) 或 MuJoCo 物理仿真"]
    Sim -->|第一视角 RGB-D / IMU / 编码器 / 足底与指掌载荷| Obs["观测白名单与时效校验 (observations.py)"]
    Obs --> SLAM["独立进程 ORB-SLAM3 RGB-D 跟踪 (slam_process.py)"]
    Obs --> GPU["C++/CUDA 深度反投影、体素归约与 2.5D 高程图 (perception.cu / perception.cpp)"]
    SLAM --> Est["本体 + 视觉融合状态估计 (StateEstimator)"]
    GPU --> Map["观测地形图与三相机自由空间 (NavigationMap / DepthFreeSpace)"]
    Est --> Nav["A* 路径规划、探索前沿与走廊守卫 (navigation.cpp / route_bearing.py)"]
    Map --> Nav
    Nav --> Sel["视觉-动作模式选择器 (VisualMotionSelector)"]
    Sel --> Fusion["VisualActionFusion 统一融合层 (fusion.py)"]
    FastRef["FastReferenceEngine (只读 ONNX)"] --> Fusion
    HikeRef["HikingReferenceEngine (只读深度 ONNX)"] --> Fusion
    Gait["ContactGait / FtpPick (显式接触步态与双手抓杯)"] --> Fusion
    Fusion --> MPC["12 步质心滚动优化 MPC (centroidal.cpp / active_set.cpp)"]
    MPC --> WBC["浮动基座约束 WBC QP (control.cpp / control_fast.cpp)"]
    WBC --> Gate["C17 唯一执行器安全门禁 (runtime/command_gate.c)"]
    Gate -->|29-DoF 物理力矩 + 灵巧手位置| Sim
    Sim -.->|单向离线旁路| Eval["独立物理/接触/扫掠/视频完整度评估 (evaluation/)"]
```

---

## 3. 核心算法详解

### 3.1 视觉定位与 CUDA 实时地形建图
- **独立进程 ORB-SLAM3 跟踪（`python/visual_runtime/slam_process.py`、`src/vo.cpp`）**：
  - 将 ORB-SLAM3 隔离为独立工作进程，避免 SLAM 耗时阻塞 200 Hz 主控制环；实时导出在线相机轨迹 `OnlineCameraTrajectory.txt` 与跟踪状态索引 `online_pose_index.jsonl`。
  - 当头部 RGB 发生突发黑帧/丢失（如 `16.00–16.64 s` 连续 8 帧特征数为 0）时，控制器自动切换至 `HOLD` 减速停步；RGB 恢复后 ORB 在同一地图（`map_id = 0`）实现 `0.0 s` 帧级重定位并继续任务。
- **CUDA 点云与 2.5D 地形统计管线（`cuda/perception.cu`、`src/perception.cpp`、`src/free_space.cpp`）**：
  - 支持显式 stride 的 `float32` 光轴/径向深度图反投影、SE(3) 坐标变换、GPU 有界 ROI 稠密体素归约以及 4 cm 分辨率 2.5D 高程栅格统计（`min / max / mean / roughness / count` 与四邻域坡度）。
  - 在 `640×480` 输入下，CUDA 端到端中位耗时 **0.894 ms**（对比 CPU 实现 **23.92 ms**，约 **26.8x** 加速，详见 [performance_report.md](results/reports/performance_report.md)）。
  - 结合 `DepthFreeSpace`（`src/free_space.cpp`）与 `terrain_edges.cpp`，严格区分“已知可通行面”与“未观测未知区”，未知栅格绝不视为空闲。

### 3.2 观测地图导航、走廊门控与防撞策略
- **自身 CAD 几何投影与 A* 规划（`src/navigation.cpp`、`python/visual_runtime/hiking_policy.py`、`route_bearing.py`）**：
  - 通过在线读取当前与参考姿态下全部自身刚体 OBB（`self_geometry_boxes()`），实时计算横向半宽 `body_half_width`，并设置主规划膨胀半径 `width + 0.07 m` 及受限空间回退半径 `max(0.27, width - 0.02)`，兼顾绕柱防擦碰与起点/窄巷防锁死。
  - 当语义目标可见时记录静态目标记忆（`goal_memory_max_age = 15 s`），防止绕柱遮挡或终点减速期间丢失目标位置；若全局目标暂不可达则自动回退到朝向目标方向的观测前沿（`frontier`）。
- **蓝色地面视觉参照物引导与交错中路蛇形穿柱（`simulation/mission_assets.py`、`vision.py`、`hiking_policy.py`、`fusion.py`）**：
  - Task 02 采用左右交错的 3 根 64 边形真实圆柱与两侧通道围墙（`BarrierLaneLeft/Right`，杜绝外侧绕行），并在每处中路缺口铺设无碰撞蓝色视觉参照物（`VisualGuide0/1/2`）。
  - 在线通过原生 C++ `detect_color_object(..., channel=2)` 从渲染 RGB-D 实时定位蓝色参照物，结合滞回切换门限（进入 `dist > 0.95 m` 且前向投影 `> 0.45 m`；释放 `dist < 0.80 m` 或前向投影 `< 0.25 m`）逐个引导机器人沿 S 型轨迹从三柱正中穿行，随后平滑衔接绿色终点标牌。
  - 参照物引导段自动禁用 `FAST` 冲刺、将地图导航已观测地表有效时长放宽至 `1.5 s` 防止转弯误触发急停 `HOLD`，并将偏航命令平滑钳位至 `±0.32 rad/s`（斜率 `0.85 rad/s²`）。
- **双层走廊安全门控与终点制动（`fusion.py`、`route_bearing.py`）**：
  - **高速平坦走廊（`flat_corridor`）**：在 `0.3–2.6 m` 制动前瞻窗口内要求全机身宽度覆盖的每个栅格有效、新鲜且平坦，并且 A* 路径处于 `0.10 rad` 直行锥内，方允许进入 `FAST` 高速行走。
  - **地形通行走廊（`support_corridor`）**：沿预测停机距离动态前瞻 `0.5–1.1 m`，检查粗糙度（`<= 0.24 m`）与相邻高差（`<= 0.23 m`）。
  - **平滑转向与提前制动**：对 `yaw_command` 实施速率与幅值平滑限幅，消除 A* 切边引起的剧烈抖动；`stop_for_marker` 按接近速度动态预留滑行制动距离（基准 `0.72 m`，上限 `1.47 m`），保证在 `<= 0.80 m` 处无碰平稳停稳。

### 3.3 单一所有权视觉-动作融合（`VisualActionFusion`）
- 实现于 `python/visual_runtime/fusion.py`、`references.py` 与 `src/behavior.cpp`：
  - `FastReferenceEngine`（平地高速 29-DoF 策略，支持 `>1.05 m/s`）与 `HikingReferenceEngine`（8 帧深度历史编码器 + 本体历史策略）均封装为**纯只读参考引擎**，不拥有估计器或执行器权限。
  - 在统一模型关节序下通过 **凸 PD 力矩混合**（`blend_references`）实现策略无跳变过渡：
    $$k_p = \alpha k_{p,\text{fast}} + (1-\alpha) k_{p,\text{hike}}, \quad k_d = \alpha k_{d,\text{fast}} + (1-\alpha) k_{d,\text{hike}}, \quad q_{\text{ref}} = \frac{\alpha k_{p,\text{fast}} q_{\text{fast}} + (1-\alpha) k_{p,\text{hike}} q_{\text{hike}}}{k_p}$$
  - `VisualMotionSelector`（`src/behavior.cpp`）根据视觉时效、走廊状态、实测速度、躯干倾角和双足承重自动调度 `OBSERVE / FAST / BLEND_HIKING / BRAKE_FAST / HIKING / HOLD / OBSERVE_TERRAIN`；在未进入 `FAST` 的 `HOLD` 状态下平滑完成 $\alpha \to 0$，避免双策略半混合拉扯。
  - 所有关节参考经 `JointReferenceGovernor`（`src/reference.cpp`）限速与限位保护后，统一进入下游 MPC/WBC。

### 3.4 质心滚动优化（MPC）、浮动基座 WBC 与接触步态
- **12 步质心动力学 MPC（`src/centroidal.cpp`、`src/active_set.cpp`）**：
  - 预测时域 $N = 12$、步长 $\Delta t = 0.06\text{ s}$（0.72 s 前瞻），以真实估测质心位置、速度与单位质量角动量为状态，以各足端接触力（或有限 CAD 足底 4 角点材料压力）为优化变量。
  - 施加摩擦锥约束、单/双足接触计划及最小支撑法向力约束；输出首步最优质心加速度与期望接触力/角动量变化率参考。
- **浮动基座约束全身控制 WBC（`src/control.cpp`、`src/control_fast.cpp`、`src/kinematics.cpp`、`src/support.cpp`）**：
  - 基于真实自身 CAD 刚体模型（`assets/generated/g1_cad_dynamics.xml` / `g1_ftp_frames_m5.xml`）实时计算质量矩阵 $M(q)$、非线性偏置 $h(q,\dot{q})$ 及各接触/末端雅可比 $J$。
  - 在每一 5 ms 控制周期求解严格约束二次规划（Active-Set QP），同时满足：
    - 浮动基座牛顿-欧拉动力学等式约束；
    - 接触点摩擦锥与零滑移运动学约束；
    - 29 个关节真实物理位置限位、速度预瞄阻尼护栏（`joint_preview_horizon`）、执行器力矩硬边界与自身刚体间自碰撞分离约束。
- **显式接触步态机（`src/gait.cpp`、`terrain_task.py`）**：
  - `ContactGait` 基于实测足底载荷（`>5 N` / 体重比例）与自身支持多边形（`support_polygon`）驱动 `READY -> SHIFT -> LIFT -> ADVANCE -> LAND -> LOAD_SUPPORT -> SETTLE`，摆动脚在水平推进前先垂直抬升 `+7.5 cm` 净空，确保不依赖预设时间表的盲目落脚。

### 3.5 C17 唯一执行器安全门禁（`CommandGate`）
- 实现于 `runtime/command_gate.c` 与 `include/visual/abi.h`：
  - 唯一力矩/指令出口，采用稳定 C17 ABI，强制检查版本、控制权 `owner`、`epoch`、严格递增序号 `sequence`、单调时间戳有效期（TTL `2.5 * dt`）与 29 关节执行器物理限位；任一违例立即锁停（latch fault）并拒绝后续指令，直至显式重新 `arm`。

### 3.6 Inspire FTP 五指双手协同抓杯（Task 05）
- 实现于 `python/visual_runtime/ftp_pick.py`、`inspire_wrap.py`、`cup.py`、`cup_support.py`、`simulation/inspire_hands.py` 与 `simulation/ftp_frames.py`：
  - **53 自由度整机建模**：装配原 G1 CAD 与 Inspire FTP 五指双手（41 驱动 + 12 联动关节），按平行轴定理将双手指子树等效质量与惯量汇总至 29-DoF 控制模型（`34.7577 kg`），无需修改原 MPC/WBC 求解器源码。
  - **视觉杯口定位与无入腔预抓**：由 RGB-D 在线估计 100 mm 圆柱开口杯圆心与外径，通过 [inspire_wrap.py](python/visual_runtime/inspire_wrap.py) 生成 6 主动 + 6 联动包壁预抓角；`ALIGN` 分解为“杯外下降 + 水平切入”，实现 0 步入杯腔重合（`bore_overlap_steps = 0`）。
  - **腰髋力矩分担与纯竖直抬升**：针对 G1 腰俯仰电机 `25 Nm` 物理上限，采用双髋俯仰（`88 Nm`）与下蹲分担前倾角，避免腰部力矩饱和；右手包壁抓稳后严格纯竖直离台，离台后再回撤并回正躯干。
  - **自编码器 FK 腕姿积分微调与双侧触觉验证**：引入有界腕部姿态误差积分 `rot_trim` 抑制 0.2 kg 非建模杯重引起的腕滚转下垂；实时汇总 `left_base_link + left_palm_force_sensor` 竖向接触力，在确认右手五指持续包壁 + 左掌水平托底承重 + 离台净空达标后转入 `TASK_COMPLETE`。

---

## 4. 任务验证矩阵与诚实边界

| 任务 / 能力 | 最新代表轮次 | 通过率 / 状态 | 核心实测指标 | 详细报告 |
| :--- | :--- | :--- | :--- | :--- |
| **无障碍大步行走** | `free_v145` / `free_v145b` | **5/5 PASS** | 实速 `1.042–1.076 m/s`，交替步长 `0.493–0.517 m`，18/18 项全通过 | [free_v145.md](results/reports/free_v145.md) |
| **Task 01**（建图与接近） | `mapping_v143_601..605` | **4/5 PASS** | 相机 RMSE `3.27–3.89 mm`，基座 RMSE `2.45–5.23 mm`；`602` 因未知走廊保守 `HOLD` 超时 | [mapping_v143.md](results/reports/mapping_v143.md) |
| **Task 02**（交错三柱中路蛇形穿行） | `pillar_slalom_v185_603`<br>（旧外绕对照：`pillar_v159`） | **15/15 全项 PASS**<br>（中路 S 型穿柱 + 参照物引导） | `603` 蓝色参照物引导连穿 3/3 柱（右-左-右中路 S 弯），0 违规接触、0 越界、最大倾角 `0.138 rad`、目标距离 `0.630 m`、终速 `0.012 m/s`（24.18 s） | [pillar_slalom_v185.md](results/reports/pillar_slalom_v185.md) · [pillar_v159.md](results/reports/pillar_v159.md) |
| **Task 03**（15 cm 十级楼梯） | `descent_progressive_v140/v141` | **PASS**（V90 固定楼梯基线） | 39.205 s 完整上下行，双足地面连续承重 `2.405 s` | [v90_landing.md](results/reports/v90_landing.md) |
| **Task 04**（七类复杂地形） | `terrain_spaced_pillars_v154_702`<br>`terrain_*_v171_702` | **1/7 完全 PASS**<br>（`narrow` 穿出、`slope` 登顶） | `spaced_pillars` 15/15 通过；`narrow` 零碰墙穿出至 `g = 0.528 m`；`slope` 登顶至 `1.94 m`；其余离散硬台阶受限未通过 | [terrain_v171.md](results/reports/terrain_v171.md) |
| **Task 05**（五指双手抓杯） | `ftp_m26`（种子 702） | **PASS（`TASK_COMPLETE`）** | 双手共同托举离台 `1.521 s`，峰值净空 `122.4 mm`，左掌 `6.99 N`，0 碰桌/0 入腔 | [ftp_missions.md](results/reports/ftp_missions.md) |
| **Task 07 / RGB 中断恢复** | `rgb_loss_v144_702` (Task 01)<br>`task07_rgb_loss_v162/v166` | **Task 01 PASS**<br>Task 07 已验恢复与过三柱 | 8/8 帧置零，`same_map = true`，恢复延迟 `0.0 s`；`task07_v166_601` 零碰三柱到 `g = 0.301 m`（轻碰标牌未判终） | [rgb_loss_v144.md](results/reports/rgb_loss_v144.md) · [task07_rgb_loss_v166.md](results/reports/task07_rgb_loss_v166.md) |
| **Task 06**（全场景综合） | `results/scenes/combined_v155` | 场景已构建，待联合验证 | 依赖复杂地形与多任务衔接闭环 | [TASK.md](TASK.md) |

---

## 5. 目录结构

```text
Visual/
├── CMakeLists.txt              # C++17 / CUDA / C17 / pybind11 构建配置
├── include/visual/             # C17 ABI (abi.h) 与原生控制/导航/感知头文件
├── runtime/command_gate.c      # C17 唯一执行器安全门禁实现
├── src/                        # 质心 MPC、浮动基座 WBC、Active-Set QP、ContactGait、A*、VO
├── cuda/perception.cu          # CUDA 点云反投影、体素归约与 2.5D 高程栅格算子
├── bindings/                   # pybind11 原生接口绑定
├── python/visual_runtime/      # VisualActionFusion、ORB-SLAM3 进程包装、FtpPick、观测白名单
├── simulation/                 # Isaac Lab / MuJoCo 场景构建与 Inspire FTP 整机装配
├── evaluation/                 # 独立物理/碰撞/扫掠/RGB 中断注入评估器
├── scripts/                    # 闭环仿真入口、批测脚本、离线评估与审计工具
├── configs/                    # 控制/策略校验配置、验收门槛、静态审查白名单
├── assets/generated/           # 自身 CAD 动力学模型（XML / USDA / USDC）
├── tests/                      # 单元与回归测试套件
├── docs/                       # 架构设计文档与 README 演示 GIF (docs/gifs/)
├── results/
│   ├── runs/                   # 精选通过与里程碑轮次的视频 (*.mp4)、过程帧与评估 JSON
│   ├── figures/                # 轨迹、建图误差与过程对比图
│   ├── reports/                # 各任务独立 Markdown / JSON 实验报告
│   └── audit/                  # 环境清单与权限审计结果
├── ARCHITECTURE.md             # 详细数据与控制契约
├── TASK.md                     # 完整迭代执行日志
└── requirements_traceability.md# 需求追踪矩阵
```

---

## 6. 环境、构建与复现指南

### 6.1 构建 C++ / CUDA 原生核心
环境基于 Conda `unitree_rt`（Python 3.12 + CMake + Ninja + GCC/G++ + CUDA + OpenCV + pybind11）与 Isaac Lab 3（Newton/MJWarp）：

```bash
source scripts/env.sh
bash scripts/build.sh
```

### 6.2 运行单元测试回归
```bash
source scripts/env.sh
python -m pytest \
  tests/test_navigation_route.py tests/test_fusion.py tests/test_evidence.py \
  tests/test_performance.py tests/test_terrain_task.py tests/test_terrain_profiles.py \
  tests/test_pick.py tests/test_pick_alignment.py tests/test_pick_reference.py -q
```
（最新回归状态：`42 passed in 2.86s`。）

### 6.3 复现核心闭环仿真任务
> 所有脚本要求 `--output` 为新目录，默认拒绝覆盖既有证据；建议附加 `--no-json-mirror` 以避免生成重复的大体积 `.json` 镜像。

```bash
source scripts/env.sh

# 1. 无障碍大步行走（>1 m/s）
"$VISUAL_LAB_PYTHON" scripts/run_free_motion_suite.py --fusion --output results/runs/replay_free_motion

# 2. Task 02 交错三柱中路蛇形穿行（蓝色视觉参照物引导）
"$VISUAL_LAB_PYTHON" -u scripts/run_closed_loop.py \
  --output results/runs/replay_pillar_slalom_603 --seconds 50 --seed 603 \
  --mission task02 --vision --walk --record --physics-dt .0025 --control-dt .005 \
  --swept-audit --randomize-start --fusion --map-route --compact-contacts --no-json-mirror \
  --fast-speed 1.1 --hiking-speed .25
"$VISUAL_LAB_PYTHON" scripts/evaluate_pillar_navigation.py results/runs/replay_pillar_slalom_603

# 3. Task 03 十级楼梯上下行与收步（V90 固定楼梯对照）
"$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py \
  --source-course --fixed-v90-tail --seed 702 --seconds 80 --output results/runs/replay_v90_stairs

# 4. Task 05 Inspire FTP 五指双手抓杯
bash scripts/run_ftp_mission.sh replay_ftp_cup 702

# 5. Task 01 / Task 07 头部 RGB 中断与零延迟恢复
"$VISUAL_LAB_PYTHON" -u scripts/run_closed_loop.py \
  --output results/runs/replay_rgb_loss --seconds 60 --seed 702 --mission task01 \
  --vision --walk --record --physics-dt .0025 --control-dt .005 --swept-audit --randomize-start \
  --fusion --observe-terrain --observation-task-space --cautious-terrain --no-json-mirror \
  --fast-speed 1.1 --hiking-speed .25 --interrupt-head-rgb
"$VISUAL_LAB_PYTHON" scripts/evaluate_interruption.py results/runs/replay_rgb_loss
```

---

## 7. 参考与致谢
- [Isaac Lab](https://github.com/isaac-sim/IsaacLab)（Newton / MJWarp 仿真后端）
- [ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3)（视觉 RGB-D SLAM）
- [hiking-in-the-wild-sim2sim](https://github.com/jie0110/hiking-in-the-wild-sim2sim)（深度地形策略对照）
