# 平地导航视觉中断和五秒记忆清空验证

[全身原片](../runs/memory_flat_v174_702/body.mp4) · [过程图](../figures/memory_flat_v174_702/process_frames.png) · [中断记录](../runs/memory_flat_v174_702/interruption_evaluation.json) · [双路历史来源](../runs/memory_flat_v174_702/memory_reset_check.json) · [物理与控制](../runs/memory_flat_v174_702/development_goal_evaluation_v1.json)

Task01 种子 702，独立测试器于 16.00 至 16.64 秒中断送至前端的头部 RGB。深度与原始录像保持不变。连续 8 帧特征为零且跟踪无效，头部和俯视两路历史同时清空。控制器在 16.01 秒报告失跟，失跟时原有动作仍在执行，未完成新步。第 209 帧恢复跟踪，控制器在 16.665 秒接收有效定位。后续两路实际用到的最早历史帧均为第 217 帧，未复用失跟之前的画面。

恢复后又完成两步，停止时距离目标 0.6842 米，最后 0.25 秒实速 0.01582 m/s，MPC 活跃比例 99.90%。独立开发检查通过。单次同图恢复不能证明回环或完整 Task07，未覆盖外力与动态障碍。
