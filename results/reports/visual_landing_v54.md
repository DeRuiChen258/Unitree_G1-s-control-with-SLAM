# G1 下楼落点修正实验

2026-12-12，原 WBC 楼梯场景，MuJoCo 3.12，seed 702，unitree_rt。五次新试验均上行 10 级承重，均未完成下楼。严格物理验收 0/5。下表另列历史 v47 作参照。所有试验都保留原运动函数、1.4 s 上行及 1.6 s 下行周期、控制配置和停止条件。控制链沿用原 MPC 调度和 WBC 原案例预瞄，没有接入视觉位姿反馈。单场景重复不能代替 Isaac Lab 五种子验收。

## 真实落点

每格为前后 / 侧向误差，单位 mm。前为正，左为正。前后基准取踏面中点，左右基准取原脚道 ±85 mm。原动作结束后 0 至 150 ms 内取实际脚底中心中位数，必须在该踏面上合规支撑力 ≥20 N 且足底朝上分量 ≥0.99。空缺不能按零误差计。

| 试验 | 第一步右脚 | 第二步左脚 | 第三步右脚 | 停止时刻 s | 最大穿透 mm | 结果 |
|---|---:|---:|---:|---:|---:|---|
| v47 历史二维补偿 | +4.33 / −7.21 | +3.57 / −27.61 | +0.37 / +40.34 | 24.975 | 23.399 | 倾斜停止 |
| v50 同脚预测 | −3.15 / −11.95 | −6.39 / −2.01 | −15.67 / +27.99 | 25.085 | 15.438 | 倾斜停止 |
| v51 下行高度偏移 | +16.33 / +4.13 | +6.92 / −22.11 | 无合格窗口 | 23.950 | 15.461 | QP 求解失败 |
| v52 未补偿记录重标定 | −4.23 / −14.51 | −53.80 / −4.46 | 无合格窗口 | 24.120 | 23.015 | 倾斜停止 |
| v53 同脚预测复跑 | +4.33 / −7.21 | −7.25 / −20.71 | +11.19 / +25.60 | 24.850 | 19.581 | 倾斜停止 |
| v54 额外过渡修正 | +4.33 / −7.21 | +3.57 / −27.61 | 无合格窗口 | 25.080 | 23.400 | 倾斜停止 |

第四步均无合格落地。五次运行均有越界、穿透超过 4 mm 以及禁止接触记录。第一次右踝越界在准备步，早于下行修正。所有失败都保留，未启用 joint_limit_constraint。每次退出后独立检查启动文件哈希，均匹配。软件测试与独立物理结果分开记录。

## 初始落点和支撑期位移

v50 与 v53 的运行参数文件逐字节相同。异步视觉下落点仍有差异。两次第三步侧偏均小于历史 v47，前后误差均增大，不能据此宣布稳定改善。第二步左脚初始承重中心到第三步摆动结束时（23.940 s）水平位移分别为 79.93、128.05 mm。经过各自 125 和 140 ms 的最大平足合格采样间隔，不能将两点之间的运动解释为全程贴地滑动。仅修正摆腿前的初始目标，尚未解决之后的支撑位置变化。未证明唯一原因。

![落点对比](../figures/wbc_stairs/landing_trials_v54.png)

![支撑位移](../figures/wbc_stairs/stance_shift_v54.png)

v51 和 v52 在 22.925 s、22.890 s 后未再取得该窗口的合格左脚样本，因此不在位移图中。原始逐步评分和逐帧轨迹见 [JSON](landing_stance_v54.json)。

## 试验与复现

- v50 和 v53 按同一只脚上一轮平足承重时的视觉中线，叠加当时命令减实测脚底的偏差，再减去当前中线，得到当前命令偏移。仅使用紧邻的同脚记录。当前图像仍须通过侧边与目标脚底覆盖检查。缺失预测时使用原校准，不写活动脚目标、历史动作、姿态估计或时钟。旧样本回放见 [两例中线预测](same_foot_replay_v50.json)。
- v51 从 v50 的 RGB-D 阶沿与同帧自身足底位置插值。原定落地时刻的高度残差中位数为 21.625 mm。负向补偿后第三步首次承重提前 105 ms，随即求解失败，不采用。
- v52 用无补偿记录的实测中位数替换前向初值，第二步明显偏后，不采用。
- v54 只对同一只脚从首次下行转入连续下行启用额外偏移。v50 和 v53 的相机及自身足底测得 −27.83 和 −26.98 mm，等权中位数为 −27.40 mm。实际第三步合计侧向偏移 −70.59 mm，未形成合格平足承重，不采用。各对照均须显式选择，未提升为默认配置。

在工程根目录复现 v50/v53，输出必须使用新路径。

```bash
source scripts/env.sh
export PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl
out="results/runs/same_foot_retest_$(date +%s)"
"$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --seed 702 --seconds 80 \
  --landing-calibration configs/stair_xy_landing_offset_v46.json --dynamic-landing-compensation \
  --lateral-terrain-alignment --same-foot-alignment --output "$out"
```

三个对照依次替换校准文件为 stair_xyz_touchdown_v51.json、stair_raw_xy_v52.json、stair_lane_transfer_v54.json。最新普通检查 254+19+1 项和相关 ASan 71 项进程均退出 0。v50 的 ASan 另有两个仅 CUDA 项跳过，普通 CUDA 构建已实际执行。原配置和源码见 [锁定检查](../audit/original_sources_unchanged_v54.json)。[静态访问审查](../audit/privilege_xy_landing_v54.json)包含已按文件哈希核准的私有机器人模型访问。

## 原始全身录像

全部 MP4 已逐帧解码，查看六个过程帧及最后三帧。摔倒时存在肢体遮挡。真实失败末段保留。各次时间、哈希和独立物理检查见 [记录清单](landing_trials_v54.json)。

- v47，625 帧　[全身 MP4](../runs/dynamic_xy_landing_source_course_seed702_v47/body.mp4)　[过程图](../figures/wbc_stairs/dynamic_xy_landing_source_course_seed702_v47_frames/process_frames.png)　[末帧](../figures/wbc_stairs/dynamic_xy_landing_source_course_seed702_v47_frames/terminal_frames.png)　[独立评分](dynamic_xy_landing_source_course_seed702_v47_independent_evidence.json)
- v50，628 帧　[全身 MP4](../runs/same_foot_lane_source_course_seed702_v50/body.mp4)　[过程图](../figures/wbc_stairs/same_foot_lane_source_course_seed702_v50_frames/process_frames.png)　[末帧](../figures/wbc_stairs/same_foot_lane_source_course_seed702_v50_frames/terminal_frames.png)　[独立评分](same_foot_lane_source_course_seed702_v50_independent_evidence.json)
- v51，599 帧　[全身 MP4](../runs/xyz_touchdown_source_course_seed702_v51/body.mp4)　[过程图](../figures/wbc_stairs/xyz_touchdown_source_course_seed702_v51_frames/process_frames.png)　[末帧](../figures/wbc_stairs/xyz_touchdown_source_course_seed702_v51_frames/terminal_frames.png)　[独立评分](xyz_touchdown_source_course_seed702_v51_independent_evidence.json)
- v52，603 帧　[全身 MP4](../runs/raw_xy_recalibration_source_course_seed702_v52/body.mp4)　[过程图](../figures/wbc_stairs/raw_xy_recalibration_source_course_seed702_v52_frames/process_frames.png)　[末帧](../figures/wbc_stairs/raw_xy_recalibration_source_course_seed702_v52_frames/terminal_frames.png)　[独立评分](raw_xy_recalibration_source_course_seed702_v52_independent_evidence.json)
- v53，622 帧　[全身 MP4](../runs/same_foot_repeat_source_course_seed702_v53/body.mp4)　[过程图](../figures/wbc_stairs/same_foot_repeat_source_course_seed702_v53_frames/process_frames.png)　[末帧](../figures/wbc_stairs/same_foot_repeat_source_course_seed702_v53_frames/terminal_frames.png)　[独立评分](same_foot_repeat_source_course_seed702_v53_independent_evidence.json)
- v54，627 帧　[全身 MP4](../runs/crest_transfer_source_course_seed702_v54/body.mp4)　[过程图](../figures/wbc_stairs/crest_transfer_source_course_seed702_v54_frames/process_frames.png)　[末帧](../figures/wbc_stairs/crest_transfer_source_course_seed702_v54_frames/terminal_frames.png)　[独立评分](crest_transfer_source_course_seed702_v54_independent_evidence.json)
