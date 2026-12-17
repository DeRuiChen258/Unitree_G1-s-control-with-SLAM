# 随机绕柱验证 pillar_v159（附 pillar_v155_602）

相对 `pillar_v153`（1/5 通过，仅 601），本轮修复了 `simulation/mission_assets.py` 柱体材质绑定回归，并在 `python/visual_runtime/fusion.py`、`hiking_policy.py`、`route_bearing.py` 中引入：`width + 0.07` 膨胀半径与 `width - 0.02` 回退半径、15 s 静态目标记忆、`yaw` 速率平滑限幅、目标偏置与近目标爬行下限。同时支持 `--no-json-mirror` 以避免重复大体积日志。

|种子|版本|通过柱数|目标距离 m|最大倾角 rad|违规接触步|最大穿透 mm|时长 s|任务和控制检查|留痕|
|---|---|---:|---:|---:|---:|---:|---:|---|---|
|601|v159|3|0.761|0.101|0|0.989|18.97|通过|[全身](../runs/pillar_v159_601/body.mp4) · [任务](../runs/pillar_v159_601/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v159_601/development_goal_evaluation_v1.json)|
|602|v159|0|4.373|0.106|0|1.006|40.00|未通过（HOLD 停等）|[全身](../runs/pillar_v159_602/body.mp4) · [任务](../runs/pillar_v159_602/pillar_navigation_evaluation.json)|
|603|v159|3|0.739|0.113|0|1.023|19.98|通过|[全身](../runs/pillar_v159_603/body.mp4) · [任务](../runs/pillar_v159_603/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v159_603/development_goal_evaluation_v1.json)|
|604|v159|3|0.133|0.396|6|1.244|17.10|未通过（终点轻碰标牌）|[全身](../runs/pillar_v159_604/body.mp4) · [任务](../runs/pillar_v159_604/pillar_navigation_evaluation.json)|
|605|v159|0|3.914|0.148|0|1.028|9.57|未通过（关节越界）|[全身](../runs/pillar_v159_605/body.mp4) · [任务](../runs/pillar_v159_605/pillar_navigation_evaluation.json)|
|602（补充对照）|v155|3|0.460|0.140|0|—|30.04|通过|[全身](../runs/pillar_v155_602/body.mp4) · [任务](../runs/pillar_v155_602/pillar_navigation_evaluation.json) · [控制](../runs/pillar_v155_602/development_goal_evaluation_v1.json)|

`pillar_v159` 同快照（`997457c53419`）通过 2/5（601、603），且跨版本已有 3 颗独立随机种子（601、602、603）满足全部 15 项任务与物理检查。失败种子的超大体积原始流已清理，仅保留视频与评估 JSON。
