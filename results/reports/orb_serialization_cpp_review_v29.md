# ORB 地图保存内存修复审查

Issue → Critical → 原MapPoint.cc:581 / Map.cc:362,393 → 遍历时EraseObservation会移除当前map迭代器，SetBadFlag回调还会删除外层map-point set元素，EraseObservation最后一个引用也会解引用空begin。GDB按原记录wall pacing重放312真实RGB-D，SIGSEGV发生在MapPoint::PreSave的_Rb_tree_increment（logs/slam_shutdown_rgbd_paced_gdb_v29.log）。

Patch → 仅Visual生成的兼容units：PreSave取观测snapshot，两个map-point遍历各取snapshot，空观测引用置nullptr。原对象删除/序列化规则与跟踪优化方程保持；原ORB目录只读。生成器检查预期原代码片段，版本不匹配则拒绝派生。build/orb_compat/serialization_provenance.json和两份patch记录源/派生SHA。cmake/OrbCompat.cmake仅把这两份原编译unit替换成派生unit。

实际验证：cmake --build build --target visual_slam -j 2 exit0；205项普通检查及native2 PASS；23项控制/采样/几何/证据接口ASan PASS，未声称整份ORB库已ASan。原记录312RGB-D按实际wall pacing在GDB下重放正常退出、轨迹和atlas导出；实际OrbProcess IPC同输入312/312有效、正常close并导出。日志logs/slam_shutdown_rgbd_paced_fixed_gdb_v29.log、logs/slam_shutdown_rgbd_paced_ipc_fixed_v29.log。后者命令：

```bash
source scripts/env.sh
LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libxml2.so.16.1.4 PYTHONDONTWRITEBYTECODE=1 \
  "$VISUAL_LAB_PYTHON" scripts/replay_source_slam.py \
  results/runs/current_plane_high_camera_source_course_seed702_v28 \
  --recorded-wall-timing --ipc \
  --output results/reports/slam_shutdown_rgbd_paced_ipc_fixed_v29
```

重跑必须换新输出目录。两次回放不包含机器人控制或物理积分，不是Task01、回环/重定位、在线任务成功证据。原live v28仍是86/312有效、shutdown -11及运动FAIL，全部失败原件保留。G1动作、控制参数、MPC/WBC源码与配置未改。
