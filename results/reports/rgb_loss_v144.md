# Task 01 头部彩色信号中断与恢复

独立测试器在 16.00 至 16.64 秒之间将送入前端的 8 帧 RGB 置零，保留深度、本体和原始摄像机输出。原始第一视角录像仍有画面。每帧原始与送达哈希见[注入记录](../runs/rgb_loss_v144_702/head_rgb_interruption.jsonl)。

8 帧均无特征，跟踪失效。控制器在 16.01 秒报告丢失，当前步仍在抬脚和前移，期间没有完成新步。ORB 工作进程在原地图 0 上报告一次重定位，首个恢复帧时间为 16.64 秒，控制器在 16.66 秒收到有效结果。随后走完 2 步，28.6375 秒结束，离目标 0.685 米，末段速度 0.014 m/s。接近和物理检查 15 项通过。测试仅覆盖单路彩色信号中断，未验证全传感器失效、回环或全部 Task 07。

350 个有效在线相机位置刚体拟合误差 RMSE 3.46 mm。基座仅首帧对齐，融合位置 RMSE 2.41 mm。ORB 优化轨迹在失跟区间重复导出了 8 行 16.00 秒预测位姿，未计为有效定位。原始文件保留供检查。

[跟踪日志](../runs/rgb_loss_v144_702/vision/slam/worker.log) · [中断审计](../runs/rgb_loss_v144_702/interruption_evaluation.json) · [地图和定位误差](../figures/mapping/rgb_loss_v144_702/mapping.png) · [指标](../figures/mapping/rgb_loss_v144_702/metrics.json) · [全身录像](../runs/rgb_loss_v144_702/body.mp4) · [过程图](../figures/rgb_loss_v144_702/process_frames.png) · [末三帧](../figures/rgb_loss_v144_702/terminal.png)

从 Visual 目录复现，使用新输出目录。

```bash
source scripts/env.sh
run=results/runs/rgb_loss_replay
"$VISUAL_LAB_PYTHON" scripts/run_closed_loop.py --output "$run" --seconds 60 --seed 702 --mission task01 --vision --walk --record --physics-dt .0025 --control-dt .005 --swept-audit --randomize-start --fusion --observe-terrain --observation-task-space --cautious-terrain --fast-speed 1.1 --hiking-speed .25 --interrupt-head-rgb
"$VISUAL_LAB_PYTHON" scripts/evaluate_fusion_development.py "$run"
"$VISUAL_LAB_PYTHON" scripts/evaluate_interruption.py "$run"
"$VISUAL_LAB_PYTHON" scripts/evaluate_mapping.py "$run" --output results/figures/mapping/rgb_loss_replay
```
