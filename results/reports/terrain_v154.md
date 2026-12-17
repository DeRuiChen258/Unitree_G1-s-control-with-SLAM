# Task04 七类地形首次闭环仿真

[预先定义的条件](terrain_v154_protocol.md) · [轨迹和承重点](../figures/terrain_v154_paths.png)

每类仅使用种子 702。路径复审使用 v2，要求越过出口并按分段核验接触。旧版通过标记仅反映局部接触或进入狭道。

|地形|终点 x / 出口 x (m)|距目标 (m)|分段与物理|证据|
|---|---:|---:|---|---|
|low_obstacles|0.991 / 2.149|2.599|失败|[本体](../runs/terrain_low_obstacles_v154_702/body.mp4) · [过程](../figures/terrain_low_obstacles_v154_702/process_frames.png) · [审核](../runs/terrain_low_obstacles_v154_702/terrain_profile_evaluation_v2.json)|
|narrow|2.608 / 2.905|1.158|失败|[本体](../runs/terrain_narrow_v154_702/body.mp4) · [过程](../figures/terrain_narrow_v154_702/process_frames.png) · [审核](../runs/terrain_narrow_v154_702/terrain_profile_evaluation_v2.json)|
|random_steps|0.614 / 3.010|3.352|失败|[本体](../runs/terrain_random_steps_v154_702/body.mp4) · [过程](../figures/terrain_random_steps_v154_702/process_frames.png) · [审核](../runs/terrain_random_steps_v154_702/terrain_profile_evaluation_v2.json)|
|rubble|1.011 / 2.193|2.062|失败|[本体](../runs/terrain_rubble_v154_702/body.mp4) · [过程](../figures/terrain_rubble_v154_702/process_frames.png) · [审核](../runs/terrain_rubble_v154_702/terrain_profile_evaluation_v2.json)|
|slope|1.554 / 3.119|2.419|失败|[本体](../runs/terrain_slope_v154_702/body.mp4) · [过程](../figures/terrain_slope_v154_702/process_frames.png) · [审核](../runs/terrain_slope_v154_702/terrain_profile_evaluation_v2.json)|
|spaced_pillars|5.091 / 4.365|0.576|通过|[本体](../runs/terrain_spaced_pillars_v154_702/body.mp4) · [过程](../figures/terrain_spaced_pillars_v154_702/process_frames.png) · [审核](../runs/terrain_spaced_pillars_v154_702/terrain_profile_evaluation_v2.json)|
|uneven|1.029 / 2.308|2.129|失败|[本体](../runs/terrain_uneven_v154_702/body.mp4) · [过程](../figures/terrain_uneven_v154_702/process_frames.png) · [审核](../runs/terrain_uneven_v154_702/terrain_profile_evaluation_v2.json)|

通过 1/7。变间距柱阵从柱体同一侧绕行，录像中柱体有短时遮挡。狭道距出口仍有 0.297 m 时失稳，坡面只接触上坡段，碎石、随机台阶、起伏地面、低障碍均仅检测到首排或首段接触。接触点包括瞬时冲击，单点不能证明稳定支撑。

七组启动快照 SHA-256 为 7229ad53f02a174017fbc56a6a959d630a241895f15bddab80d8ee43a0a384a0。

## v155 关闭额外关节参考的对照

仿真种子和场景物体逐项一致。两版之间只改动场景生成、离线评价与测试文件，控制源码一致。对照开启 `--disable-terrain-reference`，保留原控制参数和限值。两组 WBC 投影均不可行且出现关节越界。单次对照无法分离运行波动，也不能据此认定附加修正是唯一原因。

|地形|v154 终点 x (m)|v155 终点 x (m)|v155 证据|
|---|---:|---:|---|
|坡面|1.554|1.584|[录像](../runs/terrain_slope_v155_702/body.mp4) · [评分](../runs/terrain_slope_v155_702/terrain_profile_evaluation_v2.json)|
|碎石|1.011|0.739|[录像](../runs/terrain_rubble_v155_702/body.mp4) · [评分](../runs/terrain_rubble_v155_702/terrain_profile_evaluation_v2.json)|
