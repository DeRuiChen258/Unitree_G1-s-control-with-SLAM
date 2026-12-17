# 非接触力严格交接与一致预测

v86动作已通过此前卡住的LIFT，但非接触足1.56e-8N的浮点残差被WBC严格schema拒绝。保留该FAIL，不放宽WBC或物理门槛。

仅新预载MPC路径维护raw solver x/forces与realized_contact_variables两份数据。对当前schedule0足归零所有force变量；保持active变量完全相同，重新用原QP所有A/l/u检查同1e-4primal容差，不满足就无效/reset并按原最多一次coldretry。输出力、材料点力矩、CoM/速度/H预测和第一段加速度全部从同一realized变量派生。原求解解、残差和最大roundoff修正保留，不能掩盖耦合状态约束违规。默认empty预载旧路径不改。

先录制plan fixture证明旧binary RED，再独立验证0airforce、active变量保留、raw解映射、力矩/加速度守恒和全量/ASan/默认兼容，最终还需真实物理闭环；软件PASS不作任务成功。
