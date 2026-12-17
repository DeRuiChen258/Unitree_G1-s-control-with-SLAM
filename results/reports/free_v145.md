# 无障碍大步行走 v145

Isaac Lab 3 仿真，沿用 v63 的关节止挡对照配置。预先指定 2 至 5 秒测量窗口，沿初始水平朝向投影真实基座位移。按压力接触和足端位置统计交替步长和同足步幅。每次仿真 7 秒。

首批进程在 603 初始化时以 143 退出。保留中断目录，603–605 另行复跑。两批配置、源码和二进制哈希逐项核对。每批单独不足五个起点，原始汇总保留。

|种子|实速 m/s|平均交替步长 m|同足步幅 m|最大穿透 mm|检查|证据|
|---|---:|---:|---:|---:|---|---|
|601|1.0748|0.5089|1.0196|1.062|18/18|[全身](../runs/free_v145/seed_601/body.mp4) · [第一视角](../runs/free_v145/seed_601/ego.mp4) · [过程图](../figures/free_v145/seed_601/process_frames.png) · [测量](../runs/free_v145/seed_601/free_motion_metrics.json)|
|602|1.0518|0.5046|1.0069|1.076|18/18|[全身](../runs/free_v145/seed_602/body.mp4) · [第一视角](../runs/free_v145/seed_602/ego.mp4) · [过程图](../figures/free_v145/seed_602/process_frames.png) · [测量](../runs/free_v145/seed_602/free_motion_metrics.json)|
|603|1.0756|0.5175|1.0315|1.045|18/18|[全身](../runs/free_v145b/seed_603/body.mp4) · [第一视角](../runs/free_v145b/seed_603/ego.mp4) · [过程图](../figures/free_v145b/seed_603/process_frames.png) · [测量](../runs/free_v145b/seed_603/free_motion_metrics.json)|
|604|1.0417|0.4961|0.9888|0.905|18/18|[全身](../runs/free_v145b/seed_604/body.mp4) · [第一视角](../runs/free_v145b/seed_604/ego.mp4) · [过程图](../figures/free_v145b/seed_604/process_frames.png) · [测量](../runs/free_v145b/seed_604/free_motion_metrics.json)|
|605|1.0456|0.4929|0.9881|1.126|18/18|[全身](../runs/free_v145b/seed_605/body.mp4) · [第一视角](../runs/free_v145b/seed_605/ego.mp4) · [过程图](../figures/free_v145b/seed_605/process_frames.png) · [测量](../runs/free_v145b/seed_605/free_motion_metrics.json)|

仅验证无障碍直行。原始汇总见[第一批](../runs/free_v145/summary.json)和[第二批](../runs/free_v145b/summary.json)。

复现时在 Visual 目录执行以下命令，输出目录必须为新目录。

```bash
source scripts/env.sh
"$VISUAL_LAB_PYTHON" scripts/run_free_motion_suite.py --fusion --output results/runs/free_motion_replay
```
