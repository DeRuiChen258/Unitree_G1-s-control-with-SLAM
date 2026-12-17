# Task 04 七类复杂地形进展（v171 对比 v154）

统一使用种子 702。`spaced_pillars` 沿用已通过的 `terrain_spaced_pillars_v154_702` 基线；其余 6 类在 `v171` 中区分策略：`narrow` 启用 `--map-route --hiking-speed .22`，其余 5 类可跨越地形关闭 `--map-route` 避免 A* 把地形块当障碍物绕至侧边失稳。

|地形|版本|终点 x / 出口 x (m)|距目标 (m)|最大倾角 rad|承重证据|结果与主要失败项|证据|
|---|---|---:|---:|---:|---|---|---|
|spaced_pillars|v154|5.091 / 4.365|0.576|0.162|绕柱通过|**通过（15/15）**|[本体](../runs/terrain_spaced_pillars_v154_702/body.mp4) · [审核](../runs/terrain_spaced_pillars_v154_702/terrain_profile_evaluation_v2.json)|
|narrow|v171|3.327 / 2.905|0.528|0.631|墙间零碰穿出（`through=True`）|未完全通过（终点减速段 WBC 退出；0 违规接触、0 关节越界；`v166` 已达 14/15 仅轻碰标牌）|[本体](../runs/terrain_narrow_v171_702/body.mp4) · [审核](../runs/terrain_narrow_v171_702/terrain_profile_evaluation_v2.json)|
|slope|v171|1.939 / 3.119|2.030|0.696|`slope_0: 872`, `slope_1: 9`|未通过（已成功登顶上坡并接触下坡，优于 `v154` 的 `1.554 m`；下坡段关节越界）|[本体](../runs/terrain_slope_v171_702/body.mp4) · [审核](../runs/terrain_slope_v171_702/terrain_profile_evaluation_v2.json)|
|rubble|v171|0.857 / 2.193|2.218|0.209|`stone_0_2: 186`, `stone_1_2: 34`|未通过（触达第 2 排石块后 WBC 投影不可行）|[本体](../runs/terrain_rubble_v171_702/body.mp4) · [审核](../runs/terrain_rubble_v171_702/terrain_profile_evaluation_v2.json)|
|uneven|v171|0.874 / 2.308|2.284|0.440|`patch_0: 268`|未通过（首段台面后侧踢/WBC 不可行）|[本体](../runs/terrain_uneven_v171_702/body.mp4) · [审核](../runs/terrain_uneven_v171_702/terrain_profile_evaluation_v2.json)|
|random_steps|v171|0.744 / 3.010|3.121|0.547|`step_0: 89`|未通过（首阶后关节越界；`v170` 曾推进至 `2.74 m` 但绕开了中间阶梯）|[本体](../runs/terrain_random_steps_v171_702/body.mp4) · [审核](../runs/terrain_random_steps_v171_702/terrain_profile_evaluation_v2.json)|
|low_obstacles|v171|0.632 / 2.149|2.878|0.104|`low_0: 83`|未通过（首栏前关节越界）|[本体](../runs/terrain_low_obstacles_v171_702/body.mp4) · [审核](../runs/terrain_low_obstacles_v171_702/terrain_profile_evaluation_v2.json)|

当前结论：在不修改冻结步态/MPC/WBC 求解器的前提下，平地柱阵与狭道已接近或达到全项通过（`spaced_pillars` 通过，`narrow` 已实现零碰墙穿出并进入目标范围），坡面已可完整登顶进入下坡；而 7–10 cm 离散竖直台阶/碎石/低障碍在 Hiking RL 策略的硬接触 WBC 投影下仍容易在首两排触发关节限位或 QP 不可行，后续需专门针对不平地面步态落脚参考或接触容差策略攻关。失败轮次的大体积原始传感器流已清理。
