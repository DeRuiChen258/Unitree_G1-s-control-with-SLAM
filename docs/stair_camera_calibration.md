# 楼梯视觉投影与动态位置补偿（软件v54，完整运动未通过）

本轮仅修视觉数据投影与地形位置。原工程的动作函数、事件时间、左右腿间距、速度、WBC/MPC源配置不变，joint_limit_constraint保持false。真值仅由独立离线评分读取，不能进入actor。

## 在线计算

1. 深度按实际K及采集时刻T_odom_optical投影；用相同时刻编码器与自身CAD剔除本体点，保留H×W像素排列与NaN。
2. source楼梯入口显式开启stair_pitch_correction。C++从实际水平踏面局部邻域求法向，至少100个支持点；90%法向角残差≤.01rad、残余pitch≤.08rad才采用。只绕相机光心、光学右轴在水平面的投影修正pitch。相机原点、本体状态估计与控制参考系不变。
3. 校正后的点、相机外参、自由空间观测、地图快照和阶沿使用同一视觉帧。原始RGB-D、原SLAM记录及虚拟IMU/编码器保持。
4. 邻接图像行出现高度跳变时，沿同一高平面向轮廓外推半个像素；不取被遮挡低平面的首像素中点。native RANSAC/PCA输出两实测端点、误差括号、支持像素数与可见低面高度。
5. 左右原lane分别与实测线段求交，只在横向实测跨度内取值。下降前沿/后沿必须有新鲜的实际阶沿。缺边、陈旧边或被遮挡边仍unknown。
6. 原工程中点公式(front+back)/2和原事件调度继续执行；下一步位置复核限原double support、尚未开始事件，一事件一次，活动与历史目标不变。

水平踏面假设限当前source楼梯案例，普通VisionWorker默认关闭此pitch校正；不能据此把一般斜坡拉成水平。

## 实际传感器回放

输入为v30保留的原始RGB-D、K/T、编码器与自身CAD。回放脚本不读场景/物理真值；score_terrain_replay.py随后独立读取closed-run真值评分。按同一时刻、同一lane、同一物理踏面配对，不包含未知边界。

| 方法 | 配对中心数 | 平均绝对误差mm | P95 mm | 最大mm |
| --- | ---: | ---: | ---: | ---: |
| 原栅格边缘，v33配对集 | 937 | 13.416 | 22.238 | 26.879 |
| 原始像素轮廓，v33 | 937 | 1.202 | 2.818 | 14.175 |
| 原栅格边缘，v34配对集 | 954 | 13.106 | 21.825 | 26.879 |
| 像素轮廓+逐帧pitch，v34 | 954 | 2.140 | 4.864 | 8.666 |

v34与v33的覆盖集不同；加pitch后的平均误差略大、最大误差更小，不声称所有指标进一步改善。实测主相机pitch修正中位数-0.073742deg，地形相机-0.016052deg；算法逐帧计算，未硬编码该角度。

数据：results/reports/pixel_edge_sensor_replay_v33.json、pixel_edge_replay_accuracy_v33.json、pitch_edge_sensor_replay_v34.json、pitch_edge_replay_accuracy_v34.json。旧版逐步目标与承重脚实际位置：descent_tread_centres_baseline_v30.json；两者分开评分，不能用视觉中心正确代替实际落脚成功。

## 验证与复现

219普通检查实际exit0；35相关ASan检查实际exit0，其中2 CUDA检查在无CUDA sanitize构建skip、33实际执行；CUDA正常构建帧接口实际执行。native2和qualified privilege通过。原7native动作文件、4步态AST、6执行AST、源MPC/WBC manifests保持，见results/audit/original_sources_unchanged_v34.json。

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" -m unittest discover -s tests
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" scripts/replay_terrain_centres.py results/runs/fresh_next_visual_position_source_course_seed702_v30 --pitch-correction --output NEW_REPLAY.json
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" scripts/score_terrain_replay.py NEW_REPLAY.json --output NEW_ACCURACY.json
PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --seed 702 --seconds 80 --output NEW_RUN
```

v34实际运动记录目录results/runs/pitch_pixel_edges_source_course_seed702_v34，尚待actualexit后独立评分。source MuJoCo案例与原Prompt Isaac Lab/七任务验收不同，总任务未完成。

## 用户授权的落脚位置补偿 v35–v36

用户明确要求“根据结果直接修正落正落脚偏移量”后，新增独立位置标定。calibrate_stair_landing.py只读同帧相机阶沿、编码器/FK、原已观测踏面宽度和原动作事件；不用场景布局/物理根位姿/真值。四次平足承重记录得到统一前向补偿52.593743mm，左右分别50.077/55.478mm；原始数据SHA与测量见configs/stair_landing_offset_v35.json。

source runner用--landing-calibration显式加载。仅下降转移目标应用；横向/高度补偿为0，真实踏面中心保持。每个补偿目标仍执行原CAD footprint和观测支撑检查，缺支撑时递减5mm；原active/past事件不改，下一未开始事件复核使用几何中心，避免重复累加补偿。

v35实测首下行脚centre由偏后45.43mm改善到偏前4.99mm；第二步由偏后64.51mm改善到28.41mm；第三步偏后72.42mm，未改善。25.755s倾斜停止，严格FAIL。raw配对/归档/MP4完整性通过，656/644帧分别是v34/v35 body原片帧数；两版六过程和末三帧已查看、全身可见。

v36将补偿脚参考与真实支撑几何分开：调用原build_preview时减去单独的已应用补偿，原plan/step执行偏移后的脚参考；原函数方程/配置/时钟不变。新增回归证明原preview与无偏移同支撑几何逐元素一致，command events/原时间保持。222全量及39相关ASan实际exit0，native2/qualified privilege/source SHA保持。v36真实运动正在独立验证，不能预先判定每级落正或整段成功。

## v38视觉动态位置补偿

用户新增要求“采用偏移视觉算法动态补偿位置”。当前实现以实际相机阶沿和同帧本体脚位置形成残差，不改地形记录、不写控制位姿。相机输出时间戳与控制器保留的201条本体观测匹配，误差须小于1.25ms；过期500ms以上、非平足、未承重、横向范围外的边线都不更新。

测量仅发生在原动作双支撑、当前下行事件结束后50–200ms窗口。当前远阶沿与同一踏面先前完整观测的宽度给出承重脚中心误差；未知几何不会补进地图。按该事件实际已应用的偏移加测得残差求每次建议值，同事件取中位数、限±80mm，以半个阶沿误差括号作为更新噪声门。同一相机时间戳不重复累计。

更新只增加偏移版本号。原双支撑规划回调允许下一未开始目标在新版本下重新检查；原CAD footprint验证、5mm递减、前后实际阶沿约束保留。活动/历史目标、原step/plan/build_preview/InverseDynamics/Robot.apply源码、事件时刻、步频、增益和joint_limit_constraint=false保持。源函数仍完整处理偏移后的数值位置，v36预览分离试验已撤回。

v37旧录像回放：300相机/编码器帧配对，0未配对，2次有效版本更新，52.594→44.378→80.000mm；这只验证测量与更新逻辑，不预测新轨迹或宣称真实落脚成功。数据results/reports/dynamic_landing_sensor_replay_v38.json。

当前工程迁移至Code/Embedded_AI/Unitree/Visual_experiment/Visual，原依赖位于Unitree/Action_research。只修本工程路径和本地构建；MPC121/WBC120/G1_run5/G1_Turning5受锁文件及7个native动作文件、4步态AST、6执行AST全部保持。旧构建保留build-pre-relocation-v38，当前系统Boost1.90的本地构建替换旧Boost1.85链接；不改上游库/系统设置。原始输入、原片和历史失败记录保持。

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --seed 702 --seconds 80 --landing-calibration configs/stair_landing_offset_v35.json --dynamic-landing-compensation --output NEW_RUN
```

## v39–v41当前动态补偿语义（覆盖上文历史版本）

v39已改为原动作双支撑阶段内检查当前落地脚承重/平足；后脚原推蹬卸载不会使有效视觉测量被误拒。v40在真实观测中心执行原footprint/新鲜度/高度检查，通过后只对命令参考加完整偏移，撤销历史5mm递减。偏移边界为同踏面实测半宽且至多150mm，真实地形与补偿参考分别记录。几何排序使用实测centre，不能用偏移后的命令位置推算下一阶。

v40完整实测25.265s停止，前三下行视觉几何centre误差-1.12/-5.55/-7.99mm，实际平足承重sole误差+5.81/-46.63/-63.22mm；后续无合格平足窗口，整段FAIL。源码/二进制运行期间冻结，632帧body全decode，六过程与末三帧已查看、G1全身可见。独立原生VO在316帧中仅62帧有效，其后LOST；仅离线诊断，不将该轨迹用于在线补偿。

v41保留原相机/编码器标定左右脚各自先验(左50.077mm、右55.478mm)。最新已落地事件的median(该事件实际已应用bias+同帧视觉centre-minus-sole)减去该脚先验，得到共同平移残差；两脚下一未开始目标使用各自先验加该共同残差。这样无需等到同一只脚两步之后才更新；左右脚先验差值仍保留。不作未来位姿预测，不修改控制位姿，未观测地形保持unknown。无分脚标定时继续独立分脚估计，方便保留旧实验模式。该共同误差模型是待实际运动验证的假设，软件回归不能证明物理成功。

原source plan/build_preview/step/InverseDynamics/Robot.apply仍完整原函数，事件时刻、步频、lane、速度、增益和joint_limit_constraint=false均保持；允许修改的仅为用户授权的视觉数值位置补偿。当前原MuJoCo案例不替代原Prompt的Isaac Lab/七任务验收。

## v42–v43实测地形转移的数值偏移

v42用v41同帧相机/编码器的首个合格左/右下行分别重新标定初值(左88.610mm、右47.318mm)。241普通/34相关ASan通过，真实运动25.195s停止，首次右/左实际centre误差-1.66/-5.24mm，但第三次下行没有合格平足窗口，整段仍FAIL。该初值改善前两次，不能直接外推到后续连续下降。

v43将已实际观测的转移区分为crest下降(前一对踏面没有下降)和连续下降(前一对已经下降)，仅选择数值参考偏移，不改变动作或事件。v41相机/编码器测得前者47.318mm，后者左右脚事件等权median99.033mm。配置stair_terrain_context_offset_v43.json保存每次applied bias、当前视觉残差与来源SHA，不存世界台阶位置。在线测量只更新相应类；crest测量不能把连续下降偏移重置。未知边界、原footprint、active/past和原clock保护继续保持。245普通/38相关ASan实际exit0，原源/配置与privilege通过；真实运动正在验证，未预判通过。

## v44当前实测与边界

连续下行共享偏移现在要求相邻已完成左右脚各有一份有效视觉测量：每事件内部median，再两脚等权median。缺脚、隔级、非平足、未承重、陈旧或无实测阶沿时不更新，crest类独立。不是给原控制器增益加系数，没有改变原动作函数/节拍/速度/配置。

247普通/40相关ASan全部实际exit0，源控制锁与qualified privilege PASS。真实运动24.895s在第四下行摆动中倾斜停止；前三实脚centre+5.63/-8.22/-9.55mm，真实视觉几何centre+0.11/-6.36/-6.92mm。原片623帧完整decode，六过程和末三帧已查看，完整G1可见。全部源码/二进制冻结True，但整段严格FAIL，不能把前三次落正当全部台阶通过。

五版实测对照见results/reports/dynamic_landing_comparison_v44.{md,json,csv}；原片/过程图manifest为dynamic_landing_video_manifest_v44.json。独立离线原preview重建在失稳前发现COM参考误差扩大，scope仅诊断，不断言唯一根因，不更改在线估计或控制。当前视觉x落点已显著改善，剩余失稳仍需排查；不能继续用无依据的x偏移改动声称完成。

当前复现命令：

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --seed 702 --seconds 80 --landing-calibration configs/stair_terrain_context_offset_v43.json --dynamic-landing-compensation --output NEW_RUN
```

该配置为开发同场景传感器标定，非未知场景/seed留出验证。原Prompt七任务/五seed/Isaac Lab/真实滚动MPC/物理操作验收仍未完成。

## v45–v46侧向视觉坐标与二维偏移

v44仅补偿x，下降的y仍固定为初始odom中的±85mm。v45补充原始RGB-D列轮廓，匹配同帧/同camera/同高度、具有真实重叠观测区间的双侧边。参考截面x严格位于线段重叠区间，使用其真实中线作为直梯数值lane原点；不补地图、不声明未来侧界已观测。目的脚点继续执行原CAD footprint验证，原half_width偏置与所有动作/控制函数保持。

v44原始图像的独立sensor-only重放24帧中21帧双边有效；另行离线truth评分中线MAE0.874mm、max2.828mm(results/reports/side_midline_accuracy_v45.json)。该质量不是新运动成功率。v45诊断试跑25.520s失稳，638帧原片和过程/末帧保留，sourcefreeze=True。

流程记录：v45首次全量唯一失败是手工__new__测试夹具未设置新增开关；实际入口已设置。误在全量未通过时启动了v45试跑，已明确仅作诊断，不能报验收。夹具已修并实际测试CUDA列扫描；r2断言255 OK但进程exit143，不能当完整通过。失败日志保留，继续追踪退出状态。

v46从v45相机双侧边和同帧编码器/FK获得额外侧向landing residual，按事件median再按脚median，得到左+19.489mm、右-22.584mm命令位置初值。配置stair_xy_landing_offset_v46.json保留来源SHA和样本；物理意图仍为实测中线±85mm，命令偏移另记，不改half_width参数。在线仅原DS平足承重窗口更新该脚下一未开始目标，活动/历史不变，偏移限原half_width，不写控制pose。

v46实际在20.950s因新日志字段numpy bool不被严格JSON接受而中止；它没有完整summary，独立writer_failure报告明确记载，原片与残缺传感器均保留。v47只修日志类型并增加严格JSON回归，260普通(259+1分组)与53相关ASan均实际exit0后重新启动相同二维补偿与原动作。诊断/失败没有删去或改写为通过。

v47实际24.975s在第四下行摆动中失稳；源冻结True。前三x+4.33/+3.57/+0.37mm，y-7.21/-27.61/+40.34mm，不能只报x落正就称位置完整修正。625帧全身原片完整decode，六过程/末三帧已查看。

v48在同一二维标定与场景上进行输入语义对照：临时去除每事件已应用XY命令bias，把实测几何脚支撑送入原build_preview；随后try/finally恢复相同command event对象，原step仍执行偏移后脚参考。原函数源码、参数、时刻与第一帧preview初态不变。该模式仅显式--geometric-support-preview打开，默认关闭，保留v47原行为；263普通/56相关ASan实际exit0后启动。v36曾有静态对照失败并撤回，此处是不同二维数据上的受控试验，不预判成功或唯一根因。

## 当前对照结论与保留的未完成项

v48实际22.545s停止，sourcefreeze=True，564帧body全decode/六过程末三查看完整G1；比v47更早失稳，--geometric-support-preview保持默认关闭，不作为当前采用模式。

v49只做独立离线诊断。旧相机/ownCAD地形支撑查询在6880个触地样本中有37个与gravity-lowest不同；随后重放完整观测器，原gravity-only位置与记录差为0.0m，地形接触特征仅11个tick非零。独立真值评分在24s：x误差98.2→65.0mm，y误差-15.9→-28.0mm，综合效果未改善。没有启用此估计器模式，没有因此启动新运动或改变控制配置。传感器算法与truth评分文件分开保存。

results/reports/visual_xy_landing_comparison_v49.{md,json,csv}明确列出全部x/y落脚误差与没有合格窗口的步次，visual_xy_video_manifest_v49.json覆盖v45/v46中止prefix/v47/v48的真实全身录像与过程图。当前263普通/56相关ASan实际通过只证明软件与接口检查，不代表完整下楼或严格物理验收。

当前二维补偿对照的复现命令（已知会在第四步附近失败，不能作为通过配置）：

```bash
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 MUJOCO_GL=egl "$VISUAL_LAB_PYTHON" scripts/run_original_case_visual.py --source-course --seed 702 --seconds 80 --landing-calibration configs/stair_xy_landing_offset_v46.json --dynamic-landing-compensation --lateral-terrain-alignment --output NEW_RUN
```

## 2026-12-12 同脚预测与对照

2026-12-12 同脚视觉落点预测与对照已实测。5次均完成10级上行承重，完整下楼0/5。v50和复跑v53第三次下行侧偏分别为+27.99和+25.60mm，第二步支撑脚位置随后显著变化。垂向、减小前向、额外侧向修正均未采用。原动作与控制配置保持。最新274项普通及71项相关ASan通过。 见[测量、限制和重跑命令](../results/reports/visual_landing_v54.md)。同脚预测须显式启用 --same-foot-alignment，上一同脚落地的历史样本只作偏差标定，不能取代当前目标支撑检查。
