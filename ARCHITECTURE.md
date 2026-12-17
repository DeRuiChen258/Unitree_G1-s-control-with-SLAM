# 架构和数据/控制契约

任务书给定方案作为已授权设计执行。主 workflow physical-ai/U；感知共用同一白名单。

```mermaid
flowchart TD
 Sensor[Isaac Lab 第一视角 RGB-D/IMU/关节/足底接触] --> Native[C++ ORB/VO 和估计]
 Native --> Map[C++/CUDA 点云和未知区域地图]
 Map --> Plan[C++ 行为/路径/足点]
 Plan --> MPC[MPC 滚动优化]
 MPC --> WBC[浮动基座 WBC]
 Action[经审查的 Action/RL 参考] --> WBC
 WBC --> Gate[唯一执行器/限位/时效/watchdog]
 Gate --> Physics[Isaac Lab 物理积分]
 Physics --> Sensor
 Physics --> Eval[独立真值与物理评估器/录像]
```

评估通道不得回流在线控制。场景种子只给独立场景生成/评估，禁止进入在线 schema。合法 reset 与在线执行隔离。相机 optical：x右/y下/z前；T_parent_child 将 child 点转换到 parent。odom 连续、map 可回环修正。SI 单位，控制时效使用仿真单调时间，墙钟性能另计。

原生层 C17 ABI/C++17 核心，CUDA 显式 backend，CPU fallback 如实记录。Python 承担 Isaac Lab 适配和编排。数据契约显式定义版本、序号、时间、有效期、来源、dtype/shape/stride 和有效标记。控制不能等待视觉或录像。现有 MuJoCo 适配需重验才能进入 Isaac Lab。

当前依赖图是目标契约，不代表闭环已经实现。实际能力见 TASK.md 和需求矩阵。

## 2026-12-04 实际集成状态（优先于早期表格）

真实闭环已经运行：Lab3/Newton/MJWarp传感器 → ORB-SLAM3/本体估计 → 观测地图/语义导航 → 策略参考与原生质心MPC → 原生浮动WBC → C17门禁 → 唯一力矩writer。独立真值/碰撞/扫掠/视频评估只记录，不反馈控制。没有进入真机或DDS。

FastReferenceEngine/HikingReferenceEngine只持有校验过的ONNX、历史和只读输出，不能接收simulator或写命令。VisualActionFusion只构造一次公共估计器和门禁，每个控制周期一次_observe。命名模型顺序下混合kp/kd及kp加权关节参考；最终参考Governor和实际QP约束保留。模式选择由观测时效、全身体宽度走廊、估计实速、双支撑、深度ready、方向和语义目标距离决定，无task/seed/layout接口。切换只清预测缓存，不重置物理或估计/策略历史。

全身体走廊当前是观测高程栅格的保守矩形检查：每个相交格有效且新鲜，宽度来自当前及参考CAD OBB投影+.03m，未知不算空闲；它仍不是完整3D占据/悬空障碍包络。制动开发走廊已由1.6m扩大至2.6m，实际停止保证仍待验证。

原生WBC包含实际自身CAD惯量/质量矩阵/bias、浮动动力学、接触、摩擦、关节/速度/力矩/自碰分离和可选preview。制动开发版按实测承重降低对应腿的策略drive任务权重，保持摆动腿权重；这是代价函数分配，物理硬边界不变。捕获点摆脚只接受自身估计和有效map.foothold，承重支持由原生接触任务承担。该制动/捕获参考尚未通过物理验证，相关失败保留。

证据：v31单个融合平地开发回归1.074070m/s、交替步长.515840m及joint/contact/swept/raw/archive/video PASS。72相关tests、50原生ASan/UBSan PASS（最新承重任务权重接口）。v32–v37障碍制动失败，v38正在回归；完整切换、抓取、全部七任务未知验收仍未完成。配置200Hz控制也不是墙钟硬实时，实际延迟见每次performance报告。

下表是早期实现记录，未实现表述仅描述当时状态；当前功能及证据以TASK.md和最新报告为准。

## 早期已实现边界

| 模块 | 实际路径 | 输入/输出与验证范围 |
|---|---|---|
| 物理/传感器诊断 | scripts/smoke_isaaclab.py | 已有Isaac Lab G1任务、默认关节位置目标；真实RGB-D/IMU；独立诊断进程可读取资产但不生成自主控制。Newton/MJWarp物理，Newton Warp渲染 |
| 原生几何 | src/perception.cpp、cuda/perception.cu | float32深度HxW，行stride显式，列连续；光轴/径向深度可选；SE(3)变换；无效中心像素不被补造 |
| 体素 | CPU无界坐标索引，GPU显式有界ROI | CPU输出按xyz体素键排序的质心；GPU按(x*ny+y)*nz+z输出稠密质心/计数，无点格为NaN；ROI外点丢弃。数值浮点归约容差，非位级确定 |
| 地表统计 | 原生CPU/CUDA流水线 | min/max/mean/roughness/count与四邻域坡度；未知不可通行。未实现自由空间、遮挡、多层地形或全身包络，不能直接部署导航 |
| 原生VO | src/vo.cpp | uint8 RGB、float32光轴米深度、单调时间、内参；ORB/Hamming比例筛选、PnP/RANSAC；T_odom_camera。丢失后显式reset，初始化只定义坐标规范，非测量成功 |
| Python binding | bindings/module.cpp | pybind11显式dtype/shape/stride校验；返回数组拥有自己的内存。CPU/GPU间及返回值有复制，不宣称零拷贝 |
| 命令门禁 | runtime/command_gate.c、include/visual/abi.h | C17稳定ABI；调用方管理生命周期，单控制线程，显式版本/owner/epoch/sequence/TTL/关节限位；错误锁停，需显式重新arm。当前仅单测，未连接执行器 |
| 观测边界 | python/visual_runtime/observations.py | 严格白名单、29关节、快照ownership、时间龄/顺序检查；拒绝额外字段。当前未接全任务闭环 |
| 独立评估 | scripts/audit_assets.py、audit_videos.py | USD schema和真实文件解码；没有向在线算法回传真值。物理审计尚缺逐physics-step穿透/接触语义监测 |

相机挂在torso_link，位置(0.12,0,0.30)m，world轴向约定的单位旋转；Isaac Lab 3.0四元数为XYZW。320×240相机内参已在NPZ导出，光轴深度米、背景0为无效值。此为烟测标定，不是最终任务相机的全部外参/运动一致性验收。

物理dt由已有配置决定，烟测env.step_dt=0.02s；每个env.step含多个physics step。IMU代码请求update_period=0，但当前日志每20ms取样，不能据此宣称IMU/控制达到500Hz。相机配置15Hz，录像50fps包含重复相机帧；视频的2秒是仿真时间。未测完整闭环deadline与Real-Time Factor。

设备端缓冲区在GpuPipeline/GpuVoxels构造时预分配并复用。当前Pybind返回路径会分配主机输出并同步专属stream；它是可测的处理接口，尚未接入高频无阻塞调度。对象只用于单线程、构造时所选CUDA设备；不支持并发调用同一context或跨设备使用。

## 有界真实深度空间证据（2026-12-04）

新增原生三相机DepthFreeSpace及有界主动躯干观察，输入/无效值/径向far/历史时效与剩余3D规划限制见[深度空间契约](docs/depth_free_space_contract.md)。v46实际观察动作和v2原始深度重放通过单开发诊断，完整下楼与七任务未验收。普通相机0仍未知，Newton零未命中仅在固定上游源码hash的显式仿真契约中启用。


## 质心预测与任务WBC交接（2026-12-04，v83开发验证）

CentroidalMpc的state_reference属于期望轨迹，不能改变当前物理力臂。第一步使用实际估计COM，后续使用锚定当前状态的相对参考进行线性化；绝对位置误差仍进入原QP代价。默认空参考路径保留。point/material第一步力矩守恒回归先在旧binary失败，再于修复后通过。

谨慎步态把同一MPC首段接触合力、CAD材料点力矩及缓存的力参考原点转换为当前COM处的角动量变化率/质量，作为原生任务WBC的新可选目标。该目标只作用于原有物理接触力变量，不添加自由力矩或虚拟接触；浮动动力学、摩擦、关节/扭矩、自碰撞约束仍是硬约束。com_task_weight默认30，centroidal_moment_weight默认0，保持旧API数值路径；v83开发配置COM权重1000（平方系数1e6）与moment系数1e6，协调两者优先级。旧rank-only尝试仍作为显式可选数值诊断接口，当前actor不启用。

记录mpc_angular_momentum_rate_reference、实际应用moment权重、task_com_weight、WBC接触力推导的模型加速度/动量率、完整足端位置/速度/加速度/旋转和躯干旋转参考。模型实现量与独立物理真值分开计分。失败MPC输入可独立精确重放；WBC重放必须同时复现实际执行器上限交集，不能仅用CAD ctrlrange。

v80第三SETTLE失败、v81全局moment优先失败和v82几何rank门控失败均保留完整原始数据；v83软件146tests/86ASan/默认24solves兼容与静态审查通过，实际物理仍在运行，不能据接口或单测称任务通过。完整七任务/最终同源五seed仍未验收。
