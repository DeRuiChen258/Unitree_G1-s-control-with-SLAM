# G1 双手持杯实验

每行对应一次 Isaac Lab 独立运行。净空与载荷共同保持要求杯底高于桌面 90 mm，五指各向内施力超过 0.05 N，左掌提供过半竖向载荷并超过 0.981 N，且整机无碰桌。该时长仅作开发诊断，完整验收还要检查碰撞、关节、视觉和任务结束状态。缺失项以 — 表示。

|实验|结束原因|完成步数|末次闭合腕角误差 °|五指同时施力 s|五指与左掌共同保持 s|碰桌时长 s|手杯最大压入 mm|录像|
|---|---|---:|---:|---:|---:|---:|---:|---|
|ftp_m1|Mission task05 did not complete within 43.0 simulated seconds|5|—|—|—|—|—|[旁观](../runs/ftp_m1/body.mp4)|
|ftp_m2|Expected last dimension of `angles` to match number of sequence axes specified, got 2.|5|—|—|—|—|—|[双视角](../runs/ftp_m2/dual_view.mp4)|
|ftp_m3|MPC failed: primal infeasible|3|—|—|—|—|—|[旁观](../runs/ftp_m3/body.mp4)|
|ftp_m4|Mission task05 did not complete within 43.0 simulated seconds|5|84.25|0.000|0.000|7.773|0.000|[双视角](../runs/ftp_m4/dual_view.mp4)|
|ftp_m5|Mission task05 did not complete within 49.0 simulated seconds|5|79.20|0.000|0.000|16.603|0.000|[双视角](../runs/ftp_m5/dual_view.mp4)|
|ftp_m6|Mission task05 did not complete within 49.0 simulated seconds|5|90.01|0.000|0.000|14.092|0.000|[双视角](../runs/ftp_m6/dual_view.mp4)|
|ftp_m7|MPC failed: primal infeasible|0|—|—|—|—|—|[旁观](../runs/ftp_m7/body.mp4)|
|ftp_m8|Contact gait entered SAFE_STOP|4|—|—|—|—|—|[旁观](../runs/ftp_m8/body.mp4)|
|ftp_m9|Mission task05 did not complete within 49.0 simulated seconds|5|2.64|0.000|0.000|16.105|5.507|[双视角](../runs/ftp_m9/dual_view.mp4) · [受力图](../runs/ftp_m9/contact_timeline.png)|
|ftp_m10|Mission task05 did not complete within 49.0 simulated seconds|5|1.99|0.000|0.000|16.034|0.000|[双视角](../runs/ftp_m10/dual_view.mp4) · [受力图](../runs/ftp_m10/contact_timeline.png)|
|ftp_m11|Mission task05 did not complete within 49.0 simulated seconds|4|—|0.000|0.000|0.000|0.000|[双视角](../runs/ftp_m11/dual_view.mp4)|
|ftp_m12|Mission task05 did not complete within 49.0 simulated seconds|4|—|0.000|0.000|0.000|0.000|[双视角](../runs/ftp_m12/dual_view.mp4)|
|ftp_m13|Mission task05 did not complete within 49.0 simulated seconds|4|—|0.000|0.000|0.000|0.000|[双视角](../runs/ftp_m13/dual_view.mp4)|
|ftp_m14|Mission task05 did not complete within 49.0 simulated seconds|5|14.29|0.001|0.000|15.769|0.040|[双视角](../runs/ftp_m14/dual_view.mp4) · [受力图](../runs/ftp_m14/contact_timeline.png)|
|ftp_m15|MPC failed: primal infeasible|5|—|0.000|0.000|0.478|0.000|[双视角](../runs/ftp_m15/dual_view.mp4) · [受力图](../runs/ftp_m15/contact_timeline.png)|
|ftp_m16|MPC failed: primal infeasible|5|—|0.000|0.000|0.138|0.000|[双视角](../runs/ftp_m16/dual_view.mp4) · [受力图](../runs/ftp_m16/contact_timeline.png)|
|ftp_m17|Mission task05 did not complete within 49.0 simulated seconds|5|14.47|0.000|0.000|14.604|0.038|[双视角](../runs/ftp_m17/dual_view.mp4) · [受力图](../runs/ftp_m17/contact_timeline.png)|
|ftp_m18|接触容量耗尽，接触结果无效。Bilateral pick lost stable localized double support|5|1.44|—|—|—|—|[双视角](../runs/ftp_m18/dual_view.mp4)|
|ftp_m19|Mission task05 did not complete within 49.0 simulated seconds|5|5.60|5.593|0.000|0.000|0.403|[双视角](../runs/ftp_m19/dual_view.mp4) · [受力图](../runs/ftp_m19/contact_timeline.png)|
|ftp_m21|Mission task05 did not complete within 49.0 simulated seconds|5|8.53|0.000|0.000|9.079|0.050|[双视角](../runs/ftp_m21/dual_view.mp4)|
|ftp_m22|Mission task05 did not complete within 49.0 simulated seconds|5|5.75|6.222|0.000|0.000|0.074|[双视角](../runs/ftp_m22/dual_view.mp4)|
|ftp_m23|MPC failed: primal infeasible|5|5.05|3.395|0.000|0.000|0.151|[双视角](../runs/ftp_m23/dual_view.mp4)|
|ftp_m24|Mission task05 did not complete within 49.0 simulated seconds|5|5.86|9.285|0.000|0.000|0.096|[双视角](../runs/ftp_m24/dual_view.mp4)|
|ftp_m25|Mission task05 did not complete within 49.0 simulated seconds|5|4.55|7.262|1.003|0.000|0.241|[双视角](../runs/ftp_m25/dual_view.mp4) · [受力图](../runs/ftp_m25/contact_timeline.png)|
|ftp_m26|任务结束，待核验|5|6.78|3.730|1.521|0.000|0.163|[双视角](../runs/ftp_m26/dual_view.mp4) · [受力图](../runs/ftp_m26/contact_timeline.png)|
|ftp_m27|Mission task05 did not complete within 49.0 simulated seconds|5|4.40|5.394|0.000|0.000|0.127|[双视角](../runs/ftp_m27/dual_view.mp4)|
|ftp_m28|Mission task05 did not complete within 49.0 simulated seconds|5|5.18|9.694|0.000|0.000|0.135|[双视角](../runs/ftp_m28/dual_view.mp4)|
