# 正向屈膝分支与内部位置约束

v85已选到真实自身CAD可达的pitch+.2姿态，实际仍停在近直的反向膝角。WBC精确重放扭矩误差8.62e-14Nm；改变force系数或软名义IK姿态不解除局部分支。增大footangular权重又恶化位移，已撤销该增权接口并冻结实验source/binary/driver。

复用既有WBC位置preview/barrier，在谨慎控制中将两膝内部下界设为max(q_hard_min+.04,q_hard_min+.25)。G1约为+.162733rad，其他关节仍.04rad内部reserve。必须在SHIFT前就保持正屈膝，若只在lift后施加会先让脚向下才能越过奇异点。默认knee_position_reserve0保持旧路径；Fast project_policy不改。实际物理关节范围、摩擦/扭矩/自碰撞/接触约束及独立4mm/.001rad/.7rad评分不改。

SwingOrientationReference候选也过滤同一膝角下界；保留原IK几何bounds、姿态1.2rad/s与gait实际sole净空、触地/载荷反馈。若新内部姿态无法完成任务，保留失败并继续修复，不修改评分或把safe-stop当任务完成。
