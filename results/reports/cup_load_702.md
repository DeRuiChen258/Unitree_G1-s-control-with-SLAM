# 圆柱杯抓取与失力复测

Isaac Lab，Task05，随机起点种子 702。复用原步态和 MPC、WBC 参数。采样间隔 2.5 ms，控制周期 5 ms。同种子异步视觉的时序存在波动，单轮差异不能归因于一种改动。

版本 | 双手连续受力 (s) | 双侧受力后最高离台 (mm) | 关节检查 | 完成抬升保持 | 结束原因
---|---:|---:|---|---|---
[V185](../runs/pick_v185_702/dual_view.mp4) | 0.1450 | 1.76 | 通过 | 否 | Mission task05 did not complete within 39.0 simulated seconds
[V186](../runs/pick_v186_702/dual_view.mp4) | 0.1800 | 13.90 | 通过 | 否 | Mission task05 did not complete within 40.0 simulated seconds
[V187](../runs/pick_v187_702/dual_view.mp4) | 0.8500 | 25.67 | 未通过 | 否 | MPC failed: primal infeasible
[V188](../runs/pick_v188_702/dual_view.mp4) | 1.2525 | 24.54 | 未通过 | 否 | Mission task05 did not complete within 42.0 simulated seconds

V185 按时间增加夹持。V186 用机器人自身动力学、编码器和上周期力矩指令估算双侧负载并调整夹持参考。V187 加入双掌高度差补偿和独立持杯观测。V188 在夹持建立期结束后，任一侧估计受力持续低于 1 N 达 160 ms 时撤手。视觉观测只记录，不向任务控制器注入成功标志。物体抬升由独立评估器检查，开发标准为离台 50 mm 且双手支撑持续至少 1 秒。

V185 阶段起点（秒）{'OPEN': 31.16, 'ALIGN': 33.085, 'CLOSE': 33.855, 'REACH_LIMIT': 35.01, 'LIFT': 35.21, 'HOLD': 37.79}

V186 阶段起点（秒）{'OPEN': 30.86, 'ALIGN': 32.785, 'CLOSE': 33.555, 'REACH_LIMIT': 34.71, 'LIFT': 34.91, 'HOLD': 37.49, 'LOST_ALIGNMENT': 38.76, 'RETRACT': 38.765}

V186 共 18 个 0.2 秒窗口，左右手内向力均值的平均绝对误差分别为 0.117 N、0.141 N。

V187 阶段起点（秒）{'OPEN': 31.12, 'ALIGN': 33.045, 'CLOSE': 33.815, 'REACH_LIMIT': 34.97, 'LIFT': 35.17, 'LIFT_POSE': 37.75}

V187 杯心与双手同时满足抬升观测的最长时段为 0.000 秒。

{'timestamp': 20.8425, 'violations': [{'quantity': 'position_rad', 'joint': 'right_ankle_pitch_joint', 'excess': 0.0010009407997131348}]}

V187 共 20 个 0.2 秒窗口，左右手内向力均值的平均绝对误差分别为 0.165 N、0.116 N。

V188 阶段起点（秒）{'OPEN': 31.225, 'ALIGN': 33.15, 'CLOSE': 33.92, 'REACH_LIMIT': 35.075, 'LIFT': 35.28, 'LOST_LOAD': 37.765, 'RETRACT': 37.77, 'GRASP_FAILED': 40.765}

V188 杯心与双手同时满足抬升观测的最长时段为 0.000 秒。

{'timestamp': 20.892500000000002, 'violations': [{'quantity': 'position_rad', 'joint': 'right_ankle_pitch_joint', 'excess': 0.0011390447616577148}]}

V188 共 12 个 0.2 秒窗口，左右手内向力均值的平均绝对误差分别为 0.160 N、0.179 N。
