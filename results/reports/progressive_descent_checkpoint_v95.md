# 逐级视觉落点修正：v69–v95 检查点

当前目标仍在执行。25次实际运动，完整下楼0次。v90与v95复跑均取得9级下行平足承重，但33.965秒第九级后倾倒，落到地面的收步未完成。原动作/控制源码锁通过，18项定向回归通过。

|版本|平足下行级数|实际时长s|结束原因|
|---|---:|---:|---|
|v69|2|24.125|Original case estimated tilt stop|
|v70|3|25.680|Original case QP failed; its cached torque is not executed|
|v71|3|25.900|Original case estimated tilt stop|
|v72|4|26.895|Original case estimated tilt stop|
|v73|5|30.815|Original case estimated tilt stop|
|v74|5|30.815|Original case estimated tilt stop|
|v75|4|26.940|Original case estimated tilt stop|
|v76|7|32.065|Original case estimated tilt stop|
|v77|6|30.510|Original case estimated tilt stop|
|v78|6|30.315|Original case estimated tilt stop|
|v79|6|30.295|Original case estimated tilt stop|
|v80|7|33.930|Original case estimated tilt stop|
|v81|7|34.105|Next terrain was not observed before the original case event time|
|v82|7|33.185|Original case estimated tilt stop|
|v83|8|34.105|Next terrain was not observed before the original case event time|
|v84|8|32.955|Original case estimated tilt stop|
|v85|8|34.090|Original case estimated tilt stop|
|v86|8|34.350|Original case estimated tilt stop|
|v87|8|33.805|Original case estimated tilt stop|
|v89|8|33.790|Original case estimated tilt stop|
|v90|9|33.965|Original case estimated tilt stop|
|v92|8|33.830|Original case estimated tilt stop|
|v93|8|33.870|Original case estimated tilt stop|
|v94|8|33.835|Original case estimated tilt stop|
|v95|9|33.965|Original case estimated tilt stop|

v88/v91因离线标定没有合格样本，启动器读取不存在配置失败；未开始物理仿真，部分场景目录与日志保留。

原始全身MP4全部完整解码，六过程与末三帧全部查看，源码冻结报告逐次保存。所有严格物理条件保持原值且未通过；首关节越界从准备步1.575秒出现，未作单一失稳归因。

v90复现：

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --entry-only --seed 702 --seconds 80 --landing-calibration configs/entry_v68.json --descent-refinements configs/descent_progressive_v90.json --observed-exit-plane --output NEW_RUN
```

该配置保留失败对照，不作为完整下楼的成功默认配置。第九级后的姿态保持与地面收步仍需修正。
