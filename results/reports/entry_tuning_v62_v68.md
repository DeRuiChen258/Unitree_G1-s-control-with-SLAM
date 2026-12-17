# 下楼前两级落点标定实验 v62–v68

范围：MuJoCo 原案例，seed 702；视觉地形/落点配置变化，原动作函数、1.6 秒事件周期、控制参数保持。所有物理真值只在仿真结束后用于落脚评分。

| 版本 | 第一级右脚 (前后, 横向) mm | 第二级左脚 (前后, 横向) mm | max XY | 结束状态 | 源冻结 |
|---|---:|---:|---:|---|---|
| v62 | -0.456, +2.980 | +0.567, -6.790 | 6.814 mm | 24.095s：Original case estimated tilt stop | 是 |
| v63 | -0.456, +2.980 | -5.881, -5.216 | 7.861 mm | 25.640s：Original case estimated tilt stop | 是 |
| v64 | -0.456, +2.980 | -14.363, +10.825 | 17.986 mm | 25.625s：Original case estimated tilt stop | 是 |
| v65 | -0.456, +2.980 | +0.567, -6.790 | 6.814 mm | 24.095s：Original case estimated tilt stop | 是 |
| v66 | +3.591, -11.584 | +3.692, +7.295 | 12.127 mm | 23.995s：Original case estimated tilt stop | 是 |
| v67 | +1.882, -10.478 | -31.844, +10.322 | 33.475 mm | 24.095s：Original case estimated tilt stop | 是 |
| v68 | +5.948, -8.388 | -8.277, +7.612 | 11.246 mm | 25.680s：Original case QP failed; its cached torque is not executed | 是 |

## 结论

这组实验中最稳定且误差最小的是 v62；v65 以同一配置复跑，两个落点误差逐项相同。第一级为前后 −0.456mm、横向 +2.980mm；第二级为前后 +0.567mm、横向 −6.790mm。最大二维误差 6.814mm。落点接近踏面中心，但未达到零误差。默认配置保持 v62。

v66–v68仅改变第一级右脚横向视觉参考，实测误差对亚毫米目标变化出现明显跳变；三组都未同时改善两级，因此不升为默认参数。所有实验MP4、传感器记录、配置、源快照和失败状态均保留。

后续目标几何审计通过：第三级以后按原动作函数重复，检查到 300mm 前向步距、左右 ±85mm 脚道、实测级差和 1.6s 周期；这证明计划目标符合原重复规则，不代表物理落完全部楼梯。v62/v65只实际承重到第三级前的两级；完整下楼和严格物理验收仍失败。

严格物理条件中，右踝位置越界从准备步 1.575s 已出现；全部配置保持原门槛，未启用 joint_limit_constraint。

## 留痕

- 配置/落点/物理摘要：`entry_tuning_v62_v68.json`。
- 两级落点图：`../figures/wbc_stairs/entry_tuning_v62_v68.png`。
- 默认 v62 / 精确复跑 v65 报告：`entry_default_validation.json`。
- v65 MP4：`../runs/entry_pair_repeat_v65/body.mp4`；过程图和末帧在 `../figures/wbc_stairs/entry_pair_repeat_v65_frames/`。
- v66–v68 MP4 与过程图/末帧：`../runs/entry_pair_refine_v66/`–`v68/`，及 `../figures/wbc_stairs/entry_pair_refine_v66_frames/`–`v68_frames/`。
