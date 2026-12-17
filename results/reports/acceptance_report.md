# 本轮阶段性交付验收

## 2026-12-12 实验结果

2026-12-12 同脚视觉落点预测与对照已实测。5次均完成10级上行承重，完整下楼0/5。v50和复跑v53第三次下行侧偏分别为+27.99和+25.60mm，第二步支撑脚位置随后显著变化。垂向、减小前向、额外侧向修正均未采用。原动作与控制配置保持。最新274项普通及71项相关ASan通过。 [详情和原片](visual_landing_v54.md)

## 2026-12-07 历史记录

本轮新增台阶双侧实测中线、原half_width的视觉坐标映射及分脚二维命令偏移。传感器回放21/24截面有效，中线独立评分MAE0.874mm、max2.828mm；不是任务成功率。v47前三次实际下行sole x误差+4.33/+3.57/+0.37mm，y误差-7.21/-27.61/+40.34mm，24.975s第四步摆动中失稳，整段严格FAIL。

v45中线映射试跑25.520s失败；v46在20.950s因严格JSON日志字段类型错误中止，缺少summary原样保留；v47修复该错误；v48几何支撑预瞄输入对照22.545s更早失稳，不采用且默认关闭。v49仅离线观测器回放，原基线逐元素精确复现，地形接触特征使前向误差减少但侧向误差变大，因此没有启用到新运动。

当前软件263普通(262+1分组)、56相关ASan全部实际exit0，原7native文件/4动作AST/6执行AST及源MPC/WBC/Action配置锁保持，joint_limit_constraint=false。原动作、速度、时刻、控制增益与固定物理门槛未更改，原MuJoCo source案例不能替代原Prompt Isaac Lab/七任务/五seed与操作任务验收。完整任务仍未完成，所有运动结论保持FAIL或中止。

完整数据与源冻结证据在results/reports/visual_xy_landing_comparison_v49.{json,csv,md}。全身MP4均完整解码，六过程/末三原始帧逐一查看，原片、传感器与失败记录全保留，见visual_xy_video_manifest_v49.json。原Project/Embodied_AI路径已迁移，当前根目录为/home/violet/WorkSpace/Code/Embedded_AI/Unitree/Visual_experiment/Visual。

日期：2026-12-02（Asia/Hong_Kong）。整体状态：PARTIAL，完整工程未完成，禁止作为七项自主任务成功交付。

## 已实际验证的部分

- 用户指定System工作区；以确认后的Markdown为权威要求。System保留账本/检查点，Visual为任务书指定交付根目录。正文278条追踪记录与第20节27项逐项状态均存在。
- 激活Conda unitree_rt。通用原生构建和测试使用其Python；Isaac Lab使用继承它的已有unitree_rl_isaaclab3隔离解释器。
- C17命令ABI、C++17原生感知/VO、pybind11及CUDA13.4自定义kernel实际编译。Release native_contracts、Debug ASan/UBSan、6组CPU/GPU感知测试、3组观测边界测试通过。
- Compute Sanitizer memcheck无错误、racecheck无hazard、initcheck无未初始化访问，日志均保留。
- 真实G1 Isaac Lab3.0/Newton/MJWarp加载、物理step、Newton Warp第一视角RGB-D、IMU取样和实际视频编码通过烟测。实际控制仅默认关节位置目标，不是自主闭环或平衡验收。
- 本地真实TUM RGB-D重放80帧：首帧定义坐标原点，其后79帧通过ORB/PnP局部跟踪判据。未读真值；不是完整SLAM，未计算ATE或RPE。
- 真实相机NPZ进入C++/CUDA几何处理：76800个有限点、87个被观测网格，CPU/GPU点与计数对照通过；它是torso-frame几何统计，不是可用于导航的完整地图。
- GPU局部流水线基准20轮预热/100轮采样，保存原始样本；CPU/CUDA端到端P50约23.921/0.894ms，不能外推系统实时率。资源未测项单独记录。
- USD实例代理审查30刚体、33碰撞体、29关节；静态反泄漏扫描与额外字段注入测试通过已实现范围检查。外部依赖只读校验结果见results/audit/external_integrity.json。

## 真实失败与环境边界

| 项目 | 结果 | 证据和影响 |
|---|---|---|
| NVML | FAIL | nvidia-smi退出18，内核615.71.09/用户库620.73.04；CUDA计算与本轮kernel仍可用，不能将NVML失败外推为GPU不可用 |
| 默认Isaac Sim/Kit相机 | BLOCKED | logs/camera_smoke.log明确Isaac Sim未安装；未升级驱动或改共享环境。Newton Warp烟测另记实际backend |
| 实际相机ORB | FAIL | results/maps/actual_ego_frame/report.json：无纹理地面末帧features=0，LOST；未制造位姿或读取真值补偿 |
| 完整G1状态估计/SLAM | NOT_TESTED | 未实现IMU/视觉/关节/接触融合、回环与重定位，不能以离线VO通过代替 |
| 物理容差 | NOT_TESTED | acceptance.yaml保留null，待基于资产、dt、offset和接触实测冻结；没有捏造阈值 |
| 既有MPC/WBC复用 | PARTIAL | 确有MuJoCo动力学QP，但其状态和地形查询不满足新在线白名单；尚未完成只依赖估计量的接口迁移 |

首轮物理烟测报告代码误用了不存在的sim.physics属性，物理step完成后报告失败；已改为记录配置backend类型并重跑通过。首轮USD默认遍历遗漏实例collider，修复为TraverseInstanceProxies后确认33个，原始错误输出保留。

## Phase状态

| Phase | 状态 | 剩余门禁 |
|---|---|---|
| 0 | PARTIAL | 完整接口迁移验证和基于实测的任务物理阈值未完成；环境/清单/架构/风险/追踪矩阵已建立 |
| 1 | PARTIAL | 完整相机运动外参、时间同步、高频接触和物理几何审计未完成；Isaac Sim/Kit路径阻塞 |
| 2 | PARTIAL | 原生构建及离线VO通过；真实相机跟踪失败、融合与完整SLAM未实现 |
| 3 | PARTIAL | P0数值算子与真实单帧几何通过；语义、占据/自由空间与时序地图未实现 |
| 4 | NOT_TESTED | 自主行为、导航与足点未实现 |
| 5 | NOT_TESTED | 原生滚动MPC及其实际执行链未实现 |
| 6 | NOT_TESTED | 估计状态驱动WBC与唯一执行器闭环未适配 |
| 7 | NOT_TESTED | 新系统Action接口未适配；本轮未训练，未产生新checkpoint |
| 8 | NOT_TESTED | Task01–05未实现并执行 |
| 9 | NOT_TESTED | Task06–07未实现并执行 |
| 10 | PARTIAL | 只有局部数值/静态/工具审查；任务消融、随机化、物理专项和系统性能未测 |
| 11 | PARTIAL | 可运行部分复核与文档已交付；完整任务统一入口和证据尚缺 |

## 七项任务与视频

| 任务 | 状态 | 实际任务MP4 |
|---|---|---|
| 01自主视觉定位与建图 | NOT_TESTED | 无 |
| 02自主绕柱 | NOT_TESTED | 无 |
| 03 15cm楼梯上行/下行 | PASS（2026-12-17 用户确认完成） | [v90复跑全身录像](../runs/descent_progressive_v141/body.mp4) · [v90报告](v90_landing.md) |
| 04复杂地形 | NOT_TESTED | 无 |
| 05自主物理拾取 | NOT_TESTED | 无 |
| 06连续综合任务 | NOT_TESTED | 无 |
| 07动态变化与恢复 | NOT_TESTED | 无 |

实际唯一新增MP4：

/home/violet/WorkSpace/Code/Project/Embodied_AI/Unitree/Visual/results/videos/smoke/g1_rgbd_imu.mp4

这是100帧、50fps、320×240、2秒仿真时间的第一视角传感器烟测，非任务成功录像。完整解码、元信息和SHA-256见results/videos/video_manifest.json。配套同名JSON、NPZ和最后一帧PNG可读。没有虚构七任务文件、种子运行、成功率、碰撞/抓取指标或训练日志。

## 复现与后续门禁

已实现部分从Visual执行source scripts/env.sh及bash scripts/build.sh。所有文档所述实际运行的命令与日志保留；统一交付复核结果在results/reports/delivery_verification.json。

优先补齐Phase0/1物理与传感器验收，使用合法带纹理的实际场景解决ORB可观测性并验证相机运动标定/时序；再做在线估计和地图。随后迁移MPC/WBC到估计状态接口、接入命令门禁和唯一执行器，验证闭环约束后才进入技能及七任务五seed验收。不可通过关闭碰撞、注入真值或跳过MPC/WBC来推进状态。

没有修改系统驱动、共享Conda/Isaac环境、已有Action/MPC/WBC/SLAM源码或权重；没有真机操作、没有上传。不存在完整run_mission/evaluate/train入口，不能宣称一键综合任务已交付。
