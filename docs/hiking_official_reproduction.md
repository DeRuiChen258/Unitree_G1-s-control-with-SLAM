# Hiking in the Wild 官方复现记录（2026-12-05）

## 当前验证状态

当前使用作者 InstinctMJ 配套的4专家 MoE `model_57000.pt`。下文公开 MLP 迁移和资产导入是历史阶段，不代表当前策略。基本平地运动另沿用用户已认可的 `Action/G1_run`，五seed实速1.184–1.235m/s，不能替代其他任务验收。

原作者 exporter 输出及发布经验归一化已固定在 `.deps/hiking_moe_onnx`；`configs/instinct_moe_export.json` 记录包括外部 `actor.onnx.data` 的全部5文件哈希。原Torch/CUDA的40帧真实策略输出与ONNX最大绝对误差1.1920929e-6。恢复发布 `params/agent.yaml` 的 `normalizers` 是必要条件：当前factory返回空配置，直接加载会漏掉checkpoint中的归一化。

`OfficialMoePolicy` 已核对5376维输入、原关节顺序、全部三个腰轴反号、原逐关节动作scale/offset、8帧本体历史及37帧深度缓冲。原Torch深度预处理独立对照通过；原运行40帧的传感器历史重建也通过（重用原噪声后的测量，不二次加噪声）。最新169项回归检查通过，见 `logs/test_official_moe_lab3_all_v3.log`。这些结果证明接口数值一致，运动任务仍需独立验证。

| 动态检查 | 结果 |
| --- | --- |
| 原作者原生 MoE 归一化修复后8秒 | 0reset；默认命令下实速0.450m/s；非完整物理验收 |
| 原作者BOX15cm下楼，0.9软参考限制profile，6秒 | 实际下至地面，但关节超限0.102892rad、最大穿透38.54mm，FAIL |
| 原作者BOX15cm上楼，同一限制profile | 5.8秒终止，关节/穿透/跌倒FAIL；修复前未flush partial MP4，缺失如实保留 |
| Lab3/Newton MoE台阶 v1，4秒 | 到台阶后失稳，最大倾角2.733rad、关节超限0.108804rad、穿透7.268mm，FAIL |
| Lab3/Newton MoE台阶 camera_v2，4秒 | 仍失稳/越限，FAIL；世界竖直跟随相机的原片完整解码，跌倒可见，末帧局部被台阶遮挡 |

Lab3入口是 `scripts/run_closed_loop.py --moe-baseline --moe-terrain stairs --vision --record --swept-audit`，明确属于操作员速度迁移benchmark。`--moe-joint-limits` 是额外部署比较profile，不是原始未裁剪策略；raw action、原目标与实际发送目标同时留档。原作者0–2物理步执行器延迟与0–1帧深度延迟在Lab3首次移植中选择零延迟端点；CAD/鞋底碰撞形状、物理后端和六轴IMU姿态估计差异保留，不能声称原资产动力学完全相同。

目前继续原作者未裁剪动作的上楼对照，核查参考限制影响。Task02自主绕柱、Task03完整上下楼及其余七任务要求尚未通过；每任务五seed、真实MPC/WBC综合链、实际抓取搬运、恢复与消融均不由上述benchmark替代。

## 以下为早期复现阶段记录

用户最新要求以 https://project-instinct.github.io/hiking-in-the-wild/ 为准复现重构。由该页面直接定位 InstinctLab、论文与 Data & Model 公开包；部署和学习库通过官方 README 定位。具体 commit、下载来源、归档 SHA256 和每个模型 SHA256 见 `results/reports/hiking_official_source_audit_v1.json`。

当前首先复现**官方发布的 MLP 站立／台阶示例**。公开包 README 明确标注 MLP，而当前主分支及新版论文为 MoE；现有公开示例不能证明新版 MoE 或 2.5m/s 的性能。未修改官方源码、权重或共享环境。

运动链：躯干 IMU／编码器 + 原始第一视角深度 → 发布配置的裁剪／高斯滤波／归一化与历史 → 原深度编码器 ONNX → 原 actor ONNX → 原关节缩放与符号映射 → 原参数关节 PD → 实际 Newton 物理。官方站立 agent 使用零深度输入，运动 agent 使用真实深度。切换与速度是明确记录的操作员测试指令，并非自主导航结果。

`scripts/run_hiking_official.py` 独立启动，不通过旧地图、落脚点 FSM、MPC、WBC、肩部角度覆盖或参考混合。旧系统保留作对照。`tests/test_hiking_official.py` 直接提取并执行官方未改动的 agent.step、观测处理和 CircularBuffer，对照 40 个传感器帧的网络原始输出及最终仿射目标；历史索引单独用已知时间递增输入检查。

公开训练配置使用 50Hz 相机与策略、37 帧深度缓冲、间隔 5、8 帧输入；无延迟端点索引为 `[-36,-31,-26,-21,-16,-11,-6,-1]`，跨度 0.7s。选择发布延迟范围 [0,1] 的确定性 0 帧端点并记录，不沿用第三方 stride3。官方硬件部署的相机异步 60Hz／图像修复属于另一条管线，不混称为这里的训练仿真配置。

明确的后端差异：官方 Isaac Sim5.1／IsaacLab2.3.2 对比本机 IsaacLab3／Newton；现有 G1 资产 pelvis root 对比 TorsoBase root，需要官方命名映射与腰部符号反转；初始化高度依据自身 CAD；Newton IMU 只有六轴，使用静止 reset 先验和本地陀螺积分重建重力方向，未接收外部位姿、视觉定位或真值纠正。官方近裁剪／远平面约定与 Newton 的零 miss 使用经过源码哈希审查的合法传感器适配。原相机 x=0.048798866m，未沿用旧前移修改。原 PD 的刚度、阻尼、armature、力矩与速度参数按关节完整恢复。碰撞几何、传感器安装自遮挡、IMU 积分误差和接触动力学仍必须实际检查。

每轮固定源码后运行；所有在线源码与二进制运行期间冻结。记录 `ego.mp4` 和 `overview.mp4` 连续原片、原始深度／RGB／编码器、每帧 actor 输入／输出、独立逐物理步关节与接触／扫掠报告、源代码归档、配置与日志。失败同样保留。结束生成架构流程图、原始视频关键帧和指标过程图；录像长度、解码、原始传感器与归档一致性独立验证。完整自主任务和当前 MoE 训练均未据此判为完成。

## 原资产恢复（v3）

v1/v2 是现有 pelvis-root CAD 的迁移比较；v2 原 kernel 修复后固定3–7秒实际1.114231m/s，但右踝真实越界最大0.033002rad，整轮失败。v3 起进一步直接使用官方 `g1_29dof_torsobase_popsicle.urdf`，恢复原碰撞形状／TorsoBase 根／原0.9m初始化与原自身关节轴，取消旧第三方 MuJoCo solref 覆盖。策略采用 `official_sim` 坐标，腰部不再二次反号。原官方参考文件只读。配置中的 `current_differences` 是 v3 的生效差异；早期 `differences` 历史审计项描述 v1/v2 迁移版本，不能据此声称已同源复现。总览相机另显式设置实际相机 view pose，不改机器人状态。

## 当前主入口：作者原生 InstinctMJ 与配套 MoE

作者在 https://github.com/project-instinct/InstinctMJ 提供同项目的 mjlab 原生移植，并明确要求使用为该环境训练的权重。已从该 README 给定的专用 parkour 文件夹下载 `model_57000.pt`、完整参数与运动数据；weights_only 审计确认为4专家MoE，迭代57000，3,584,069个参数。使用其uv.lock固定的依赖及mjlab1.6.0，不把旧IsaacLab示例权重跨关节次序复用。

主脚本 `scripts/run_instinctmj_official.py` 直接调用原作者 `play.run_play`，未重写环境／网络／执行器／策略循环，只归一化本地数据路径、固定开发seed并设置录像跟随相机。安装位于项目 `.deps/InstinctMJ/.venv`；外层仍source `scripts/env.sh`激活unitree_rt，不改共享包。详细来源见每轮 `launch_manifest.json`。早期v1–v3自适配分支作为差异／失败证据保留，不再作为当前复现路径。

录像按用户要求以G1全身斜侧跟随视角为主，960×540、距离3.2m、仰角-15°、方位135°、45°FOV；实际抽帧确认头手双脚和地形完整后才通过画面检查。图示 `official_mj_pipeline.png/svg` 对应当前MoE路径。

官方原play使用其训练任务的命令生成及自动reset；这类结果仅计作上游locomotion复现benchmark。所有reset需如实记录，不能算作用户原任务同episode成功；完整自主导航、无特权融合与七任务验收仍需单独完成。

准备环境和短录像命令：

```bash
cd /home/violet/WorkSpace/Code/Project/Embodied_AI/Unitree/Visual
source scripts/env.sh
uv sync --frozen --project .deps/InstinctMJ --python "$VISUAL_LAB_PYTHON"
.deps/InstinctMJ/.venv/bin/python scripts/run_instinctmj_official.py --output results/runs/instinctmj_official_moe_seed702_camera_v1 --steps 100 --seed 702
```

环境运行、录像画面和物理指标尚待实际信号验证，不能用本节命令或图示代替运行通过。
