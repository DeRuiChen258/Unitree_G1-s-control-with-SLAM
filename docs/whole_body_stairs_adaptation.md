# 原动作连续楼梯：当前截至v32（2026-12-06）

用户已明确选择继续保持原配置，仅修视觉。原WBC joint_limit_constraint保持false，原函数、速度、增益和物理门槛均不改。视觉仅提供地形几何；原MPC工程SkillScheduler接任务和本体估计，原WBC AlternatingStairs.step → InverseDynamics.solve → 踝残差 → Robot.apply真实执行，外层唯一命令门写入。原MPC现有技能调度接口不冒充通用滚动QP MPC。

相机确认首级后启动一个epoch/engine/solver，准备步x=.28/.50、y=±.085、首次1.5秒settle、上行1.4秒/原下行条件1.6秒保持。地形追加与当前下一步位置复核均调用原plan/build_preview，沿用首次initialstate；不重启时钟、不新增动作停稳阶段、不跳未知台阶。已起步和完成事件目标不被视觉位置复核改写。

这是明确的MuJoCo原35.112142kg模型/原add_terrain及complex_terrain.yaml/5毫秒源案例对照。原Isaac Lab Task03 .38–.43米随机踏面场景与33.34kg USD保留，源对照不能替代Isaac Lab、七任务或每任务五seed验收。

## 实际状态

| 版本 | 实测进展 | 结论 |
| --- | --- | --- |
| v25 | 24.315秒，十个上行面+第二顶面+前三下行面实际承重 | 倾斜停止，严格FAIL |
| v26 | 17.125秒，前九个上行面实际承重 | 原QP不可行，严格FAIL |
| v27 | 49.445秒，上行和顶部后停住 | 旧边界与新观测不相邻而拒绝下行，随后迟到事件停止；严格FAIL |
| v28 | 24.935秒，十上行面+顶部+前三下行面实际承重 | 最终摔在阶面；q峰超.128270rad、穿透21.478mm、279禁止接触/12自碰，严格FAIL |
| v30 | 29.03秒，十上行面+顶部+前六个下行面实际承重（末个仅.14秒） | 最终失稳；q峰超.183466rad、穿透18.391mm、335禁止接触/18自碰，严格FAIL |
| v31 | 24.435秒，十上行+顶部+前三下行面承重 | 高分辨率未改善运动，严格FAIL；保留为可选诊断 |
| v32 | 24.05秒，十上行+顶部+前两个下行面承重 | 地形完成帧快照正常发布，仍倾斜失稳；严格FAIL |

踏面支持按每实际物理步/每surface取集合去重计时，不累加同一步多个接触点，也不以计划目标或根位置计作踩阶。v25–v28完整raw配对、源码/二进制快照及ego整片校验通过，索引results/videos/source_case_motion_evidence_v25_v28.json。每版body.mp4已完整解码、6个实际过程帧均查看，v27/v28另查看末3帧，包含v28真实摔倒。v30/v31/v32原片和独立逐级报告均保留，六过程帧及末3帧均已实际查看，全身可见且末态明确失败；最新索引results/videos/source_case_motion_evidence_v25_v32.json。

## 视觉与接口修复范围

1. v25每mj_step后mj_forward刷新虚拟IMU/相机/接触，使其与当前编码器同time。12动态样本gyro差由最高.970133rad/s降至1.24e-14；完整mjSTATE_INTEGRATION逐元素不变，未额外积分/写命令或外力。官方说明：https://mujoco.readthedocs.io/en/stable/computation/ 。
2. v26下行上踏面遮挡低面的近缘，不将遮挡区中点当阶沿；按实测高面末端估边且保留完整gap不确定区间。远边未见仍标记unknown。
3. v27顶部新观测不重分已接受的平面段；v28仅在当前map确实证明整个旧/新边界间隔是新鲜、同高、低粗糙度平面时重核相邻关系，未知gap仍拒绝。
4. v28地形相机移至torso_link [.12,0,.30]、pitch1.0，全部投影使用同一描述表。v30在原double support期仅复核原动作下一未起步目标，一事件至多一次；位置修正独立trace，原时刻/函数不变。
5. v31实际尝试640×480地形和1厘米栅格，未改善运动，现仅保留显式--high-resolution-terrain诊断。默认恢复320×240地形/2厘米栅格；头RGB/SLAM一直320×240，其它VisionWorker默认4厘米不变。三真实640×480帧CPU/CUDA投影差最大4.77e-7米，不代表运动通过。
6. v32源案例在两路相机更新完成后发布独立NavigationMap快照；消费者不再与后台共享可变格。深拷贝持GIL，CPU数据自有、队列有界，纯几何回调不修改估计位姿；native复制微测P50 .315ms/P99 1.163ms，不冒充端到端实时性。

211项普通检查、29项接口ASan及qualified privilege通过；原7个native动作文件、4个WBC源函数AST、原MPC/WBC配置/source manifests保持。软件通过不代表上述运动通过。4毫米穿透、.001rad关节容差及.7rad倾角阈值冻结。原已知课程基准自身约1.575秒出现右踝越界，当前源配置按用户选择保持，不能据视觉修复抹去此违规。

## 源ORB地图保存修复

v29用原312RGB-D按实际wall pacing在GDB复现MapPoint::PreSave删除当前观测迭代器导致的SIGSEGV。只在Visual生成MapPoint.cc/Map.cc兼容编译单元，修复观测/外层集合迭代器与空引用；外部ORB源码只读。修复后GDBpaced及实际OrbProcess IPCpaced均正常close、导出atlas/轨迹。它们是离线感知回归，不是在线Task01/回环/重定位验收；原live v28仅86/312有效并失败的证据未改写。见results/reports/orb_serialization_cpp_review_v29.md。

## 已实际启动的复现命令

在Visual根目录执行；重跑必须换不存在的输出目录。

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py \
  --output results/runs/owned_terrain_snapshot_source_course_seed702_v32 \
  --seed 702 --seconds 60 --source-course
```

v32曾在全量测试结果未核完时启动；该轮在停止信号前已自行因倾斜退出。唯一软件失败来自__new__测试fixture漏初始化新字段，后只修fixture，实际runtime源码/二进制与当前一致；修后全量211实际exit0，原失败日志/原片保留。未以测试修正覆盖物理失败。

仅仿真，无DDS或真机。楼梯完整上下行、原七任务、Isaac Lab和真实滚动MPC等仍未完成。

---

# 以下为历史记录，执行链和当前状态以上文为准

# 原案例步态的视觉位置适配（2026-12-06）

最新用户约束：原案例步态函数和参数保持，只调整视觉定位、坐标转换及目标位置。历史控制耦合试验已经撤回；原 source 函数和原生控制源码哈希全部保持，核对见 `results/reports/unchanged_gait_visual_treads_v16.json`。

当前显式入口 `--original-case-execution` 真实执行原 AlternatingStairs.step → 原 InverseDynamics.solve → 原踝残差 → 原 Robot.apply → 外层唯一命令门。原配置与5毫秒周期保持，求解失败返回旧扭矩时外层拒绝执行。旧的“只捕获案例参考再由另一MPC/WBC重算”路径仅供历史复现，不能当作原案例实际执行。原案例预瞄也不能计作原生滚动 MPC 全系统验收。

原离线构造器依赖完整已知课程；在线接口为逐个观测目标。因此原函数输出一致，不代表完整事件序列与原离线课程相同。自身CAD只接受估计位姿、编码器及IMU数值，无仿真状态或课程surface接口；独立真值仅在进程结束后评分。

## 当前视觉位置修正

- 案例坐标系只在开始标定，视觉里程计修正只作刚性变换，不让导航方向转动原步态。原起步x=.28/.50、横向y=±.085保持精确，零搜索半径不会再吸附到4厘米网格中心。
- 新 `observed_treads.py` 只从新鲜RGB-D地图识别踏面前后两个高度边界，按原 `(front + back) / 2` 求中心。年龄<.5秒、粗糙度<.025米；缺失、过期或地图边界不能当阶沿。足底仍经原矩形有效性检查，未知则不启动新步。
- 原构造器 `surface - .004` 高度偏移直接从原AST提取；没有新增步态参数或修改控制增益。
- v16全量186项和ASan5项通过；qualified静态审查26个已审阅自身模型访问、0未审阅命中。软件通过不能替代运动验收。

seed702首阶目标world x=.92788457米，独立真值踏面中心.92972060米，误差**1.836毫米**；观测高度误差**.099毫米**。v15同一阶中心偏差约72毫米。见 `results/reports/original_case_visual_goal_positions_v16.json`。

实际十级运动仍 **FAIL**：seed702运行12.48秒、2个准备步后倾斜停止；最大倾角.728435rad、位置峰超.045611rad、速度超1.426369rad/s、28步禁止接触。4毫米穿透、.001rad关节容差和.7rad倾角门槛不变。开发种子701–705已全部同版完成，十级运动0/5通过；不能计未知留出。五次均在1.6725秒首次关节越界，早于首次上阶目标发出。

全身原片 `results/runs/original_case_observed_tread_centres_ten_stairs_seed702_v16/body.mp4` 已完整解码；六个真实帧已查看，G1头、双手、双腿、脚和台阶可见。过程图在 `results/figures/wbc_stairs/original_case_observed_tread_centres_seed702_v16_frames/process_frames.png`。三路原始传感器、源码归档、第一视角整片时长完整性通过。

## 当前复现入口

在 Visual 根目录 source scripts/env.sh 激活 unitree_rt；使用已有 VISUAL_LAB_PYTHON 仿真解释器，避免混用MuJoCo版本。指定新输出目录以保留全部失败。

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" scripts/run_closed_loop.py \
  --output results/runs/source_case_visual_new_run --seconds 180 --seed 702 \
  --fusion --cautious-terrain --wbc-stair-source --original-case-execution \
  --mission task03 --vision --walk --record --swept-audit \
  --physics-dt .0025 --control-dt .005
```

仅仿真，无DDS或真机动作。自主上下十级及原七项完整任务仍未验收。

---

# 以下是历史试验记录（当前执行方式以上文为准）

下文中的转向插值、额外toe gate及v10–v12控制耦合已撤回，不作为当前工作指令。保留原始内容供失败追溯。

# 十级楼梯与 Whole_body_control 源参考适配

## 当前状态

用户要求将测试楼梯增加到10级。Task03、Task06现均为上10级、下10级；每级15厘米，顶部高于地板1.5米。平台长0.8米，级面深度仍按种子在0.38–0.43米内生成。目标位置随课程长度延伸，物理地板、侧墙、后墙同步扩展。配置只由场景生成/独立评估使用，在线控制器不能读取级数或课程坐标。

`tests/test_stair_scene.py`对Task03和Task06的701–705种子，直接检查已生成USD的物理顶面：上行10个15厘米高度差、下行10个15厘米高度差、顶部1.5米、面间连续、目标在墙内且地板覆盖、碰撞启用及可视几何一致。下行最后一级落到原地板，因此为9个下行实体加一次落地，而不是少一级。

## 来源及边界

用户提供的 `/home/violet/WorkSpace/Code/Project/Embodied_AI/Unitree/WBC/Whole_body_control` 当前正式配置为 `configs/complex_terrain.yaml`。其120个源码、配置和私有依赖文件固定在本工程 `.deps/whole_body_control_reference_v1`；哈希见 `configs/whole_body_control_source.json`。原工程只读。已清理的旧配置不再作为权威。

参考适配只复用原AlternatingStairs的步态位置、速度、加速度、足旋转、正常摆臂和变高度预瞄方程。原仿真constructor、已知课程、surface.sample和原扭矩执行不进入在线控制。每次只从RGB-D已观测地图选择一个自身可达的落脚目标。原stride0.30米来自参考配置；全足底空间检查依据自身CAD的非对称前后长度和现有地图分辨率。实际指令仍由本工程MPC/WBC和唯一命令门生成。

当前与未来支撑明确分开：当前接触由实际负载与编码器派生的CAD点提供；未来落脚仅在预瞄中记录为tentative，未来最小载荷为零，第一阶段几何和接触保持实测。逐阶段材料点进入同一质心QP的力矩与终端捕获区域；并未扩张当前足底或修改物理碰撞。

## 证据与未通过项

| 运行 | 真实结果 | 结论 |
| --- | --- | --- |
| 原WBC参考seed42 v1 | 60.025秒，原课程上10/下10及后续地形完成；关节越界0.135752rad、最大穿透18.079mm、113禁止侧面接触步骤 | 原已知课程基准；严格物理FAIL，不能替代自主视觉验收 |
| Visual旧两级v3 | 35.455秒/4完成步；152个足侧/立面接触步骤，随后MPC失败 | FAIL；不满足新十级范围 |
| Visual十级seed702 v4 | 4.24秒/0完成步，首次落脚后MPC不可行；q/dq/tau通过，穿透0.2566mm，禁止接触0 | FAIL；全身原片完整解码并查看六帧 |
| Visual十级seed702 v5 | 7.535秒/1准备步完成，第二落脚MPC不可行；q/dq/tau通过，穿透0.587897mm、禁止接触0、无扫掠缺口/非法重叠 | FAIL；全身原片完整解码并查看六帧 |
| Visual十级seed702 v6 | 7.995秒/1准备步完成，MPC不可行；补接moment参考未单独解决失稳 | FAIL；8秒全身原片完整解码并查看六帧 |
| Visual十级seed702 v7 | 12.855秒/3步，只有第1级上行合法加载1.99秒；髋roll实际超限0.0023496rad | FAIL；12.88秒全身原片已完整解码和查看 |
| Visual十级seed702 v8 | 11.615秒，首次上阶落地后MPC失败；q/dq/tau通过、穿透0.766701mm、禁止接触0 | FAIL；11.64秒全身原片已完整解码和查看 |

v4原片：`results/runs/whole_body_source_visual_ten_stairs_seed702_v4/body.mp4`；真实过程图：`results/figures/wbc_stairs/visual_ten_stairs_seed702_v4_frames/process_frames.png`。图中头、手、腿、脚和十级上行楼梯可见，保留首次落脚失败，不裁成成功演示。

当前增量：177个普通Python检查、原生2检查、ASan/UBSan源参考7检查均通过；逐阶段材料点静态兼容、力矩重构与动量积分检查通过。真实v4晚期漂移状态依然判不可行，这是保留拒绝条件，不把单测通过说成修复了实际运动。物理穿透4毫米、关节容差0.001rad、倾角0.7rad保持冻结。

十级场景修改已经完成；自主上十级、下十级运动和原任务七项验收仍未完成。

## 观测落脚参考的朝向连续性修复

原AlternatingStairs工作在固定朝向，独立观测目标的适配器却会在每次重规划时更换参考朝向。实际编码器/FK与发出的支撑脚任务对照证明：v5第二步接受goal后的首个tick，承重脚yaw任务跳变0.225985rad；v6为0.140579rad。证据 `results/reports/source_stance_yaw_discontinuity_v6.json`。这不是原源代码的转向能力。

现保持承重脚已测朝向，摆动脚只在原水平quintic移动区间连续转向已观测目标；yaw速度/加速度及旋转乘积交叉项进入同一WBC。原toe-pivot位移在每只脚自己的朝向中表达。旧adapter在连续性回归中RED（0.35rad立刻跳变），修正后source8与全量178检查通过。原直线步态、限位、碰撞、接触事实、原工程均未修改。动态成功与否仍需真实v7记录。

## 躯干方向与落地支撑

v8将source躯干/骨盆朝向固定在已接受步态参考系，恢复了本轮关节限位通过；原每tick追随视觉frontier的错位证据见 `results/reports/source_body_heading_drift_v7.json`，旧integration回归RED，修复后179全量和实际source MPC/WBC路径ASan增量1检查通过。

v8落地期间前脚当前CAD支撑秩为3或5（点/边缘），原source却已开始后脚toe pivot；实际MPC减速与WBC执行有明显偏差。下一增量只在double support期间，依据编码器与自身CAD检查前足底是否已形成原WBC使用的非退化patch；未形成前保留后脚平足参考。原摆动阶段takeoff参数及原实际前足>20N条件保留。不扩张当前接触材料几何，不改变穿透/关节限制，也不读取场景元数据。该增量待真实仿真验证。

### v9试验撤回

v9保留后足平足条件的真实试验仍在11.5秒MPC失败，未改善自主通行；故该额外条件及其只读sole_points绑定已撤回，保留原source toe-pivot公式和条件。原记录/视频/全量180与ASan9通过仅用于该失败试验追溯，不代表当前已验收。

下一检查聚焦MPC与WBC的执行一致性：为source路径提供可选的每足合力等式，合力仍由同一WBC实际接触点力组成，并受原动力学、限矩、限位、摩擦及自碰约束；不可行时拒绝并保存完整QP，不修改原步态方程或物理界限。默认其他控制路径保持原加权参考模式。

### v10 / v11执行一致性

v10每足合力等式真实试验在10.815秒full WBC不可行，q/dq/tau仍通过、tilt.093367；完整QP已由独立HiGHS确认数学不可行。移除多个不同整组可恢复可行性，只说明约束组合冲突，不能唯一归因某一组。全身原片已完整解码并查看六真实帧，失败保留。

v11同时要求MPC的总centroidal moment/mass在同一WBC物理材料点力上实现，默认其他控制路径仍关闭。两构建及180全量、ASan source9/额外source fusion1和静态审查通过；真实十级回归进行，尚无十级运动成功结论。


## v16五开发种子最终位置核对

| seed | 首级目标中心误差（mm） | 首级观测高度误差（mm） | 实际运动时长（s） | 十级运动 |
| --- | ---: | ---: | ---: | --- |
| 701 | 8.878 | 0.071 | 11.400 | FAIL |
| 702 | 1.836 | 0.099 | 12.480 | FAIL |
| 703 | 13.731 | 0.040 | 13.910 | FAIL |
| 704 | 3.392 | 0.243 | 11.290 | FAIL |
| 705 | 9.222 | 0.018 | 10.395 | FAIL |

只评价已接受的首级目标，未证明未看到的其余十级地图精度。所有三路原始流、归档、第一视角整片时长以及全身MP4解码通过；六帧全身取景逐seed查看。详细数据为 `results/reports/original_case_visual_position_five_seeds_v16.json`，视频索引为 `results/reports/original_case_visual_treads_video_manifest_v16.json`。原函数和参数不变，完整任务仍未完成。
