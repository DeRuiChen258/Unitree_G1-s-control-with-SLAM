# V90 固定楼梯落地记录

[双视角录像](../figures/wbc_stairs/descent_progressive_v140_frames/ground.mp4) · [下楼过程图](../figures/wbc_stairs/descent_progressive_v140_frames/ground.jpg) · [全身原片](../runs/descent_progressive_v140/body.mp4) · [头部原片](../runs/descent_progressive_v140/ego.mp4)

仅限原工程 MuJoCo 固定楼梯 seed 702。第 8 级相对 V90 的 x 增加 10 mm，第 9 级 x 减少 20 mm、y 增加 15 mm，32.635 秒入队两脚地面参考。见[固定配置](../../configs/v90_fixed_distances.json)。原动作及 MPC/WBC 参数保持不变。

|仿真时间 s|接触记录|
|---:|---|
|35.155|下楼末段左脚对地载荷首次超过 20 N|
|36.765|右脚对地载荷首次超过 20 N|
|36.800–39.205|双脚对地载荷各持续超过 20 N，共 482 个采样点|
|39.205|左脚 165.38 N，右脚 179.07 N，机身倾角 0.036 rad|

双视角片由原始相机画面拼接，保留 981 帧全身画面。头部以 12.5 Hz 采样，每张图保留至下一次采样，两路分别显示时间。载荷取自全身画面对应的 5 ms 物理步，统计地面 geom 0 与左右足底 geom 66–69、81–84 的有效支撑力。楼梯接触不计入地面载荷。

[两次同种子记录](v90_fixed_ground_contacts.json)的物理日志哈希相同。完成上行十级、下行九级和落地，但[严格物理检查](descent_progressive_v140_independent_evidence.json)未通过，存在关节越界、最大穿透 20.632 mm 和 233 个违规接触采样点。固定距离结果不能外推到随机楼梯或实机。
复核命令 `python scripts/check_v90_landing.py results/runs/descent_progressive_v140 results/runs/descent_progressive_v141`。
