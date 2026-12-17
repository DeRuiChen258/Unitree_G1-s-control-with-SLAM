# 随机绕柱验证 pillar_v153

|种子|通过柱数|目标距离 m|最大倾角 rad|违规接触步|最大穿透 mm|任务和控制检查|留痕|
|---|---:|---:|---:|---:|---:|---|---|
|601|3|0.721|0.137|0|1.178|通过|[全身](../runs/pillar_v153_601/body.mp4) · [过程图](../figures/pillar_v153_601/process_frames.png) · [末帧](../figures/pillar_v153_601/terminal.png) · [任务](../runs/pillar_v153_601/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v153_601/development_goal_evaluation_v1.json)|
|602|0|4.254|0.307|0|1.022|未通过|[全身](../runs/pillar_v153_602/body.mp4) · [过程图](../figures/pillar_v153_602/process_frames.png) · [末帧](../figures/pillar_v153_602/terminal.png) · [任务](../runs/pillar_v153_602/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v153_602/development_goal_evaluation_v1.json)|
|603|3|0.432|0.762|0|2.822|未通过|[全身](../runs/pillar_v153_603/body.mp4) · [过程图](../figures/pillar_v153_603/process_frames.png) · [末帧](../figures/pillar_v153_603/terminal.png) · [任务](../runs/pillar_v153_603/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v153_603/development_goal_evaluation_v1.json)|
|604|2|1.978|0.124|0|1.095|未通过|[全身](../runs/pillar_v153_604/body.mp4) · [过程图](../figures/pillar_v153_604/process_frames.png) · [末帧](../figures/pillar_v153_604/terminal.png) · [任务](../runs/pillar_v153_604/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v153_604/development_goal_evaluation_v1.json)|
|605|3|0.100|0.156|318|1.306|未通过|[全身](../runs/pillar_v153_605/body.mp4) · [过程图](../figures/pillar_v153_605/process_frames.png) · [末帧](../figures/pillar_v153_605/terminal.png) · [任务](../runs/pillar_v153_605/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v153_605/development_goal_evaluation_v1.json)|

通过种子为 [601]，共 1/5。原片存在前景柱体短时遮挡。每次运行核对启动快照和原始传感器，独立核验三柱、接近、停稳、接触、关节限位和扫掠，同时检查 MPC 活跃比例及 WBC 约束。仅限仿真开发验证。

快照 SHA-256 为 6920a845b0f31a989d481169ec1d4c7ac3ec1fe8a7347c53712b63d1cdab9b9f。
