# Task 07 三柱障碍与头部 RGB 中断恢复验证

在 `python/visual_runtime/fusion.py` 中修复了未进入 `FAST` 时 `HOLD` 状态冻结融合权重 `alpha`（导致 `fast_engine` 与 `hiking_engine` 半混合拉扯跌倒）的缺陷后，对 `task07` 执行了头部 RGB 信号中断（16.00–16.64 s，共 8 帧置零）闭环测试：

|实验|种子|配置|中断注入与恢复|三柱与终点表现|证据|
|---|---|---|---|---|---|
|task07_rgb_loss_v162_702|702|`--fusion --map-route --interrupt-head-rgb`|8/8 帧置零，中断期间进入 `HOLD`，`same_map=true`，恢复延迟 `0.0 s`，ORB RMSE `12.8 mm`|0 跌倒（`max_tilt=0.101`）、0 违规接触、0 关节越界；过 `Pillar0` 后在 `Pillar1` 前 `HOLD` 滞留|[全身](../runs/task07_rgb_loss_v162_702/body.mp4) · [中断审计](../runs/task07_rgb_loss_v162_702/interruption_evaluation.json) · [轨迹图](../figures/mapping/task07_rgb_loss_v162_702/mapping.png)|
|task07_rgb_loss_v166_601|601|`--fusion --hiking-speed .22 --interrupt-head-rgb`（无 `--map-route`）|8/8 帧置零，`same_map=true`，恢复延迟 `0.0 s`，`tracking_returned=true`|0 柱体碰撞穿过全部 3 根柱子并到达终点（`g=0.301 m`，`v=0.001 m/s`，`max_tilt=0.136`，0 关节越界）；因未启用 `--map-route` 的 `stop_for_marker` 在终点轻碰标牌未判 `controller_complete`|[全身](../runs/task07_rgb_loss_v166_601/body.mp4) · [中断审计](../runs/task07_rgb_loss_v166_601/interruption_evaluation.json) · [轨迹图](../figures/mapping/task07_rgb_loss_v166_601/mapping.png)|

说明：Task 01 单路 RGB 中断全项通过基线仍保留在 `results/runs/rgb_loss_v144_702`（见 `rgb_loss_v144.md`）。本轮 `task07` 失败轮次的大体积原始传感器流已清理，保留视频、定位图和全部审计 JSON。
