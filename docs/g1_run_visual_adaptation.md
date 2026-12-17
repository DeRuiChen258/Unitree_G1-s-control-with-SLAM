# G1_run 视觉动作适配（2026-12-05）

按用户要求直接复用 `/home/violet/WorkSpace/Code/Project/Embodied_AI/Unitree/Action/G1_run`。原工程只读，所有适配放在 Visual。此入口是原 G1_run 平地步态接入真实 RGB-D 速度闭环；官方 Hiking 四专家 MoE 仍由作者的 InstinctMJ 原入口运行，二者明确区分。

## 保留的原工程接口

- 原 `g1_run.onnx`、`g1_amp.yaml`、29关节 named 映射、384维观测、4帧零初始化历史、term-major 排布。
- 直接编译未修改的原 `build_obs` 函数体；在线模块不导入上游仿真器，不读取真实根位置或地图真值。
- 原逐关节动作缩放、nominal、Kp/Kd、20ms策略周期、5ms显式PD、先旧target PD再推理的一拍执行延迟、原 gamepad 前向加速度限制2m/s²。
- 不加左右髋角偏置，不加肩部夹紧，不改权重。分腿效果由实际策略产生，左右踝间距由独立物理观察记录。

`tests/test_g1_run_policy.py` 对照未修改的原 `g1_onnx_play.policy_observation`、原ONNX和原PD控制器：40帧历史／输出／命名映射以及前两拍执行时序均通过。配置、源码、模型SHA见 `configs/g1_run_source.json`，原文件归档在 `results/repro/g1_run_user_source_v1.zip`。

## 视觉控制与仿真差异

单一状态估计器融合本体感知与实际RGB-D视觉里程计；真实深度构建局部地图。只有当前估计前方1.6m走廊已观测且平整时，速度目标才向1.2m/s变化；未知／不平／定位过期时降至零。像素与地图不被预知路径替换。策略自身仍使用原本体输入，视觉通过速度指令进入动作链。

执行后端是已有 IsaacLab3/Newton G1 USD 资产，非原CPU MuJoCo plant。合法reset采用原nominal和自身CAD站高，未继承原0.9m下落；IMU为pelvis六轴，利用静止先验和陀螺积分得到姿态，未用世界姿态纠偏。原XML motor力矩范围按关节恢复；速度上限来自已固定的G1厂家参数。Newton资产的惯量、armature、接触求解仍是已有资产值。迁移结果不能称为完全相同物理条件下的改进。

独立判据保持穿透≤4mm、实际关节位置容差1mrad、倾斜≤0.7rad；每5ms评分实际位置／速度／积分器力矩／接触，并作中间状态采样扫掠（非数学连续证明）。没有关节状态覆盖、浮动基座锁定或隐形支撑。

## 已完成的实际测量

开发seed702、8秒无reset：固定3–7秒速度1.194563m/s，交替触地平均步长0.399630m，同脚跨步0.798668m；1秒后左右踝横向间距最小0.052883m、中位数0.169503m、承重双支撑中位数0.116774m，未交叉；最大穿透2.963056mm，实际关节／接触／采样扫掠均通过。只是平地窄验收，不是七任务完成。

主原片 `results/runs/g1_run_visual_flat_seed702_v1/body.mp4` 为实际Newton RGB、本体斜侧跟随视角960×540/25fps/8秒200帧；全文件解码通过，6帧实际查看确认头部、双手和双脚与地面都可见。第一视角 `ego.mp4` 和原始 RGB、两路深度同步保留。过程图 `results/figures/hiking_official/g1_run_visual_v1_frames/process_frames.png`。

此前原版MuJoCo、2m/s指令测得2.192464m/s，但最大11.998mm穿透、13步手髋自碰，完整FAIL原片仍在 `g1_run_original_stance_speed2_v1`。两次命令／后端／reset不同，不作因果性能对比。

同源五seed601–605采用root位置／yaw和±2%原姿态扰动，方案已先固定 `results/repro/g1_run_five_seeds_v1.json`；正在运行并独立评分，不能提前称全部通过。全部结果包括失败均保留。

## 复现入口

```bash
cd /home/violet/WorkSpace/Code/Project/Embodied_AI/Unitree/Visual
source scripts/env.sh
PYTHONDONTWRITEBYTECODE=1 "$VISUAL_LAB_PYTHON" scripts/run_closed_loop.py --output results/runs/NEW_UNIQUE_RUN --seconds 8 --seed 702 --g1-run --vision --walk --free-arena --record --swept-audit --fast-speed 1.2
"$VISUAL_LAB_PYTHON" scripts/evaluate_g1_run_visual.py results/runs/NEW_UNIQUE_RUN
python3 scripts/inspect_motion_video.py results/runs/NEW_UNIQUE_RUN/body.mp4 --output results/figures/NEW_UNIQUE_FRAMES
```

输出路径必须新建，不覆盖失败证据。环境外层为unitree_rt，数值和Newton使用已有Lab3解释器。全身取景仍须查看实际帧，视频解码本身不证明机器人可见。
