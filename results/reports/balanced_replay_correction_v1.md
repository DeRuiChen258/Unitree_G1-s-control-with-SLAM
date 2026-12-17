# WBC重放核对（2026-12-04）

balanced_centroidal_replay_v1/v2 最后样本的基线扭矩对照失败，原始数值/失败日志保留，不作为精确重放证据。原因是driver只用了CAD motor_limits，遗漏StandingController与真实执行器上限的交集（ankle/waist实际25Nm而CAD上限50Nm），不是已确认的数值求解器或warm-start问题。

v3仅从evaluation.torque_schema.json读取hardware-only joint_order/effort_limits_Nm，不读GT轨迹，按原controller取交集。五个样本全部基线扭矩对照PASS，最大误差2.1351e-9Nm。真实传感器与完整足/躯干参考来自v82记录；该结果是数值交接诊断，不是物理任务通过。

v81单独高moment权重牺牲COM跟踪；v82几何rank门控仍没有协调两个目标。v83采用明确的com_task_weight接口（默认30不变）在谨慎terrain路径配置1000，moment权重1e6（平方系数与COM1000²同阶），不再启用rank gate。所有动力学/摩擦/扭矩/关节/自碰撞硬约束保持。必须独立实际物理回归，不能用重放通过代替。
