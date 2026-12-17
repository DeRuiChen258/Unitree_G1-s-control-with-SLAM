# 物理审查：PARTIAL

实际Isaac Lab 3.0 G1 Newton/MJWarp烟测已执行。原始资产离线检查（包含instance proxies）得到30个刚体、33个collision API、29个关节，米单位、Z向上。详见results/audit/g1_asset_instances.json。默认USD遍历最初漏掉实例碰撞体，初次错误输出results/audit/g1_asset.json和logs/asset_audit.log保留；修复脚本后复查成功，不能以初次0碰撞体断言资产无碰撞。

烟测使用默认关节位置目标，未施加隐藏外力、未逐帧修改root/joint state来制造动作、未锁定基座。已有任务的合法reset保持诊断用途；没有任务成功判定。两秒第一视角录像记录实际物理响应，不能作为平衡、导航或楼梯成功证明。

尚未验证visual/collision几何对齐、全部运行时过滤/self-collision、初始穿透、逐物理步未允许接触、穿透深度/持续时间、CCD/tunneling、抓取接触或全身执行器约束。没有编造这些指标。acceptance.yaml中的物理容差保持null以阻止任务PASS。

Isaac Sim/PhysX/RTX路径因未安装Kit而BLOCKED，真实日志logs/camera_smoke.log；已使用的Newton/Warp路径单独记录，不能混称。
