# 深度空闲空间与主动观察契约

原生 `DepthFreeSpace` 保存三相机各最多32个owned快照、最长2s。输入仅为原始光轴深度、实际标定K、估计光学pose、采集时间与序号；不接收场景、碰撞体ID、GT、地形layout或目标路径。逐像素ray/AABB判断空闲/表面相交/遮挡/未知，新definitive证据优先，较老free不能覆盖新occupied。它是有限分辨率相机证据，不是数学连续碰撞保证。

默认 `generic_planar_v1`：0、NaN、inf、负数、超量程均未知。仿真入口显式选择 `newton_planar_zero_miss_v1`，固定无畸变pinhole、clipping_behavior=none、backface_culling=False；启动验证 `configs/newton_depth_contract.json` 中4个审查过的上游源码hash。Newton归一化ray的0表示没有命中far范围内几何。far是径向射线长度，必须除以 `norm(K^-1*[u,v,1])` 后才能与光轴深度比较；不把far当实际表面。任一NaN仍阻止完整box空闲，故障注入必须与已声明miss区别，真机不能继承仿真契约。原始深度不被替换。

v46开发真实观察动作：腰部经同一MPC/WBC/门禁缓慢后仰、停留、回正，gravity feedforward来自自身CAD，actual姿态/关节/物理另行审计。记录光轴从向下.3321rad抬至.0185rad。原generic检查失败报告保留；显式契约离线重放另存v2，固定头部高度box在观察前视野外、观察中free、回正后由真实有界历史保留。该结果仅为一个开发episode的因果观察诊断。

`--observe-terrain` 还启用受限边缘检查：只有unknown格两边均有新鲜≤.5s的实测平面、台阶高度6–18cm、unknown gap≤16cm，且两边17×8.5cm足底patch都valid，才查询该格上方到自身CAD头顶的每3cm体积列。各box都必须有真实相机free证据，否则HOLD并在稳定/平足/双足承重条件允许时主动观察。它不写地图、不制造contact、不代表完整候选步态的3D扫掠规划；独立CAD扫掠审计继续保留。v47在观察前运动失败，不能把该条件的软件测试当下楼通过。

默认观察使用v46已完成物理动作的关节参考与gravity补偿。`--observation-task-space` 是尚未物理通过的显式实验方式，复用同一WBC实例；默认关闭。完整Task01–07及真机验收均未因此完成。
