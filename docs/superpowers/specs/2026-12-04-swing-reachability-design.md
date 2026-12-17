# 摆脚可达性修复与既有参考适配复用

针对v84第二LIFT超时，保留物理/姿态/压力配置，只修复IK与摆脚姿态参考。独立仅自身CAD的bounded least_squares找到pitch+.2rad可达且关节余量.059rad；原native IK反而发散1.19m。采用实际joint bounds内局部QP、单调线搜索和弯膝初始化，const源模型不变，失败保留最佳姿态。种子仅为优化初值，不是执行动作或预设路线。

从原MissionController提取相同pitch/roll候选和1.2rad/s姿态slew为无估计/接触/执行权限的SwingOrientationReference，两个控制分支共享。仅LIFT/ADVANCE选择当前编码器/估计自身CAD可达且margin>.04的最小倾角；LAND回原计划平足。当前actual sole净空、load/touchdown、force mask、MPC/WBC全部硬约束保持。连续完整上下楼与最终未知任务仍待真实验证。

每次扫描目标单独保存，重试分组中心仍按原.2m规则保留。只修日志语义，旧v84第二scan报告原失败保留，不改用事后挑选cell计成功。
