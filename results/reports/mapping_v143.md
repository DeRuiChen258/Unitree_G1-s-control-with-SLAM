# Task 01 位置估计与短程接近

Isaac Lab 3，Newton/MJWarp，五个随机起点。固定 60 秒上限，物理 400 Hz、控制 200 Hz。每次运行结束后核对 352 项源码和二进制文件，五次均无变化。原始彩色视频按 25 Hz 写入，重复编码的 SHA-256 与原片逐字节匹配。每个全身视频均完整解码并检查六个过程帧和末三帧。

相机位置取 ORB 在线轨迹，同一张地图内对齐真实头部相机中心，刚体拟合且不缩放。融合基座仅在首个共同时间戳对齐一次。两种误差分列。相机和基座真值仅供离线评估。

|种子|跟踪帧|关键帧|相机 RMSE (mm)|基座 RMSE (mm)|净位移 (m)|步数|目标距离 (m)|接近与停稳|证据|
|---|---:|---:|---:|---:|---:|---:|---:|---|---|
|601|358/358|17|3.32|2.45|0.636|5|0.671|通过|[全身](../runs/mapping_v143_601/body.mp4) · [第一视角](../runs/mapping_v143_601/ego.mp4) · [过程](../figures/mapping_v143_601/process_frames.png) · [轨迹与地图](../figures/mapping/mapping_v143_601/mapping.png) · [指标](../figures/mapping/mapping_v143_601/metrics.json) · [物理](../runs/mapping_v143_601/development_goal_evaluation_v1.json)|
|602|750/750|7|1.98|3.35|0.135|1|1.085|超时|[全身](../runs/mapping_v143_602/body.mp4) · [第一视角](../runs/mapping_v143_602/ego.mp4) · [过程](../figures/mapping_v143_602/process_frames.png) · [轨迹与地图](../figures/mapping/mapping_v143_602/mapping.png) · [指标](../figures/mapping/mapping_v143_602/metrics.json) · [物理](../runs/mapping_v143_602/development_goal_evaluation_v1.json)|
|603|360/360|21|3.56|2.60|0.532|4|0.684|通过|[全身](../runs/mapping_v143_603/body.mp4) · [第一视角](../runs/mapping_v143_603/ego.mp4) · [过程](../figures/mapping_v143_603/process_frames.png) · [轨迹与地图](../figures/mapping/mapping_v143_603/mapping.png) · [指标](../figures/mapping/mapping_v143_603/metrics.json) · [物理](../runs/mapping_v143_603/development_goal_evaluation_v1.json)|
|604|290/290|17|3.89|5.23|0.494|4|0.660|通过|[全身](../runs/mapping_v143_604/body.mp4) · [第一视角](../runs/mapping_v143_604/ego.mp4) · [过程](../figures/mapping_v143_604/process_frames.png) · [轨迹与地图](../figures/mapping/mapping_v143_604/mapping.png) · [指标](../figures/mapping/mapping_v143_604/metrics.json) · [物理](../runs/mapping_v143_604/development_goal_evaluation_v1.json)|
|605|326/326|17|3.27|2.95|0.474|4|0.667|通过|[全身](../runs/mapping_v143_605/body.mp4) · [第一视角](../runs/mapping_v143_605/ego.mp4) · [过程](../figures/mapping_v143_605/process_frames.png) · [轨迹与地图](../figures/mapping/mapping_v143_605/mapping.png) · [指标](../figures/mapping/mapping_v143_605/metrics.json) · [物理](../runs/mapping_v143_605/development_goal_evaluation_v1.json)|

五次中四次满足接近和停稳等 15 项开发检查。602 在第 1 步后两次观察，最后支撑走廊仍含未知区域，保持 HOLD 至超时。五次均未发生关节越界、非允许接触或穿透超限。未观测到自然跟踪丢失。短程运行不验证回环，也不计为全部任务验收。

源码快照 SHA-256 为 dd1c5e2dd18e25ebcf01b3cd5ea3b55205a116e24e0cf56ba0617220d7080f3c。
