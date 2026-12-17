# 既有模块审查与复用边界

## 2026-12-04 融合更新（优先于下方早期记录）

实际已接入Action/Unitree_rl的FastWalk权重、MPC的Hiking actor/encoder与用户指定hiking-in-the-wild-sim2sim固定提交的历史/相机约定。新纯参考引擎不持有simulator/estimator/gate；Fusion共用状态估计、观测地图、实际质心MPC、约束WBC及唯一力矩输出。v31单开发平地实速1.074070m/s，0.516m交替步长，physics/raw/archive/video通过；障碍制动与过渡仍在修复，未宣称全七任务完成。

再次审查既有MPC的cb_pickup/footstep.py捕获点落脚律，以及WBC的dynamic_terrain.py和hard_locomotion.py。只采纳可由自身估计状态与真实观测地图实现的落脚反馈；WBC中的sections/stop_x/已知路径/直接MuJoCo状态和surface真值查询均未接入在线链路。文件哈希与排除边界见results/reports/fusion_reuse_audit_v1.json。

下方保留最初审计，未实现条目是当时状态；当前证据以TASK.md及最新报告为准。

路径与文件哈希见 results/audit/environment_full_inventory.json。清单枚举源码、配置、文档、模型与权重；源代码人工审查聚焦以下实际接口，未声称逐行审核全部第三方源码。外部模块本轮没有修改。

| 模块 | 实际能力与依据 | 本次使用和缺口 |
|---|---|---|
| Action/G1_run | README、deploy/g1_deploy/config/g1_amp.yaml、ONNX播放入口。29关节、50Hz策略、200Hz物理、历史4帧观测、384维声明 | MuJoCo策略不能直接当Isaac Lab已适配；映射需按关节名称核对。未启动其真机端 |
| Action/Unitree_rl | TASK.md、run_experiment.sh、scripts/evaluate_policy.py；本机隔离环境Isaac Lab 3.0、Newton/MJWarp。29dof velocity配置与actor/critic分组 | 只复用真实G1资产和已有任务做传感器/物理诊断。未把actor或训练结果当本次自主任务证据，未训练 |
| MPC/Low_Level_balance | README明确Python MuJoCo主逻辑、C++最小接口；高层VLA为shadow，拾取历史失败 | 目录名不证明已有可复用的原生滚动MPC。大量已有未提交修改全部保留。历史动画与视频未复制计分 |
| WBC/Whole_body_control | inverse_dynamics.py的变量为广义加速度与接触力，浮动基座动力学、接触加速度、力矩范围、OSQP、摩擦棱锥；部分配置有预测位置限制 | 确有动力学QP，但robot.py/inverse_dynamics.py读取MuJoCo状态，alternating_stairs.py调surface.sample查询地形。不能直接接在线视觉链。求解失败沿用last_solution的逻辑也需增加命令时效 |
| SLAM_ORB | 任务书Workspace路径不存在，WorkSpace路径存在。README说明实际成功路径为DCH-SLAM CUDA分支，包含异步语义，不是纯ORB-SLAM3性能基线 | 未改动或重编译其共享快照。这里独立实现可编译OpenCV ORB/PnP VO阶段基线，不能称完整SLAM。复用本地TUM真实RGB-D输入做离线检查，绝不读取groundtruth.txt |

## 关键阻塞与待实现项

Isaac Sim/Omniverse Kit未安装；默认相机后端报真实缺失错误，见logs/camera_smoke.log。Newton Warp渲染器与Newton/MJWarp真实物理能够完成传感器烟测，但不能声称已通过Isaac Sim RTX/PhysX路径。NVML查询失败，CUDA计算和本轮原生kernel可运行；两项状态分开记录。

尚未实现在线多传感器状态融合、完整SLAM回环/重定位、语义检测、保守占据/自由空间推理、自主任务规划与足点、MPC到WBC再到单一执行器的闭环，也未实现物理抓取任务。已有WBC必须改造成只接收估计状态和已知自身模型的后端，现有地形真值查询必须移除。不能把这些缺口归咎于NVML，也不能靠已有RL策略绕开MPC/WBC门禁。

目前高程统计只聚合观测表面、粗糙度和四邻域坡度，未观测格为NaN/不可通行；它不是完整占据地图或经过全身碰撞验证的导航地图。CUDA体素采用显式有界ROI，超出ROI的点被丢弃；计数和ROI必须随结果解释。
