"""Bounded real G1 native MPC->WBC->single actuator bridge. No RL/GT controller inputs."""
import argparse
from datetime import datetime,timezone
import json
from pathlib import Path
import subprocess
import sys
import time
import traceback
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))


def main():
    p=argparse.ArgumentParser()
    p.add_argument("--output",type=Path,required=True);p.add_argument("--seconds",type=float,default=4.)
    p.add_argument("--control-dt",type=float,help="Controller period; defaults to the physics timestep")
    p.add_argument("--physics-dt",type=float,default=.005,help="Integrator timestep in seconds; control and sensor cadences remain explicit")
    p.add_argument("--seed",type=int,default=42);p.add_argument("--record",action="store_true")
    p.add_argument("--vision",action="store_true")
    p.add_argument("--walk",action="store_true")
    p.add_argument("--compact-contacts",action="store_true",help="Omit only separated zero-wrench pairs in contact logs")
    p.add_argument("--no-json-mirror",action="store_true",help="Write canonical .jsonl streams without duplicating .json array mirrors")
    p.add_argument("--physics-audit",action="store_true")
    p.add_argument("--swept-audit",action="store_true",help="Independent between-step collision audit; implies physics audit")
    p.add_argument("--fast-baseline",action="store_true",help="Existing actor only; not MPC/WBC acceptance")
    p.add_argument("--g1-run",action="store_true",help="User G1_run 384D policy and original explicit PD, driven by the observed flat corridor")
    p.add_argument("--moe-baseline",action="store_true",help="Original exported Hiking four-expert MoE, named physical joints and original PD; migration benchmark")
    p.add_argument("--moe-speed",type=float,default=.6)
    p.add_argument("--moe-terrain",choices=['flat','stairs'],default='flat')
    p.add_argument("--moe-joint-limits",action="store_true",help="Separate deployment profile using original asset 0.9 soft reference limits")
    p.add_argument("--fast-wbc",action="store_true",help="Policy references plus WBC; MPC integration diagnostic")
    p.add_argument("--hiking-baseline",action="store_true",help="Existing depth actor migration only; not MPC/WBC mission acceptance")
    p.add_argument("--hiking-wbc",action="store_true",help="Depth actor references plus actual centroidal MPC and constrained WBC")
    p.add_argument("--fusion",action="store_true",help="One visual controller selects and blends FastWalk/Hiking references through actual MPC/WBC")
    p.add_argument("--experimental-braking",action="store_true",help="Fusion developer diagnostic: capture-step references and loaded-leg task priorities; unvalidated")
    p.add_argument("--observe-terrain",action="store_true",help="Fusion developer validation: bounded stationary torso observation for unseen terrain")
    p.add_argument("--cautious-terrain",action="store_true",help="Measured-contact native gait and task MPC/WBC for the Hiking branch")
    p.add_argument("--wbc-stair-source",action="store_true",help="User Whole_body_control task/preview references from estimated state and observed footholds, through Visual MPC/WBC")
    p.add_argument("--original-case-execution",action="store_true",help="Execute unchanged source inverse dynamics/ankle residual/apply; vision supplies positions, separate from native MPC/WBC acceptance")
    p.add_argument("--observation-task-space",action="store_true",help="Untested developer alternative observation WBC; requires --observe-terrain")
    p.add_argument("--observation-probe",action="store_true",help="Developer reach-and-observe-goal diagnostic; requires an observed goal and is not full task acceptance")
    p.add_argument("--hiking-speed",type=float,default=.35)
    p.add_argument("--free-arena",action="store_true")
    p.add_argument("--randomize-start",action="store_true",help="Seeded simulator-only reset perturbations; never supplied to controller")
    p.add_argument("--reference-joint-stops",action="store_true",help="Explicit physics comparison: use pinned reference MuJoCo joint-stop response")
    p.add_argument("--disable-terrain-reference",action="store_true",help="Causal diagnostic: omit the observed-terrain joint-reference residual")
    p.add_argument("--disable-mapped-contact",action="store_true",help="Causal diagnostic: use gravity-lowest CAD contact without map selection")
    p.add_argument("--fast-speed",type=float,default=1.2)
    p.add_argument("--mission",choices=[f"task{i:02d}" for i in range(1,8)])
    p.add_argument("--interrupt-head-rgb",action="store_true",
                   help="Simulation test only. Interrupt delivered head RGB from 16.00 to 16.64 s. Preserve raw sensors.")
    p.add_argument("--memory-seconds",type=float,default=5.,help="Visual terrain keyframe history (0 disables, .32 to 10 seconds)")
    p.add_argument("--map-route",action="store_true",help="Prefer a body-width map path over the near-field straight shortcut")
    from simulation.terrain_profiles import PROFILES
    p.add_argument("--terrain-profile",choices=PROFILES,default="uneven")
    p.add_argument("--ftp-elliptic",action="store_true",help="Use the FTP bench elliptic contact model in simulation")
    p.add_argument("--inspire",action="store_true",help="FTP hand development on native task05")
    a=p.parse_args()
    if a.inspire and (a.mission!="task05" or a.physics_dt>.001 or not a.vision):
        p.error("FTP requires task05, vision and <=1ms physics")
    if a.terrain_profile!='uneven' and a.mission!='task04':
        p.error("--terrain-profile variants require Task04")
    if a.memory_seconds!=0 and not .32<=a.memory_seconds<=10:
        p.error("Invalid memory duration")
    if a.map_route and not a.fusion:
        p.error("--map-route requires Fusion")
    if a.interrupt_head_rgb and not (a.mission in ['task01','task07'] and a.record and a.fusion and a.seconds>16.64):
        p.error("Head RGB interruption requires a recorded Task01 or Task07 Fusion episode longer than 16.64 s")
    import math
    if not math.isfinite(a.seconds) or a.seconds<=0:p.error("--seconds must be finite and positive")
    if not math.isfinite(a.physics_dt) or not .001<=a.physics_dt<=.005:p.error("--physics-dt must be within 1–5 ms")
    if any(abs(period/a.physics_dt-round(period/a.physics_dt))>1e-8 for period in [.02,.04,.2]):p.error("dt must divide policy/vision/log periods")
    control_dt=a.control_dt if a.control_dt is not None else a.physics_dt
    if not math.isfinite(control_dt) or not a.physics_dt<=control_dt<=.01:p.error("control dt must be between physics dt and 10ms")
    if abs(control_dt/a.physics_dt-round(control_dt/a.physics_dt))>1e-8 or abs(.02/control_dt-round(.02/control_dt))>1e-8:p.error("control dt must be an integral number of physics steps and divide 20ms")
    if a.walk and not a.vision:p.error("Walking requires real visual observations")
    fast_mode=a.fast_baseline or a.fast_wbc
    hiking_mode=(a.hiking_baseline or a.hiking_wbc or a.fusion or a.moe_baseline) and not a.original_case_execution
    if a.moe_baseline and (a.hiking_baseline or a.hiking_wbc or a.fusion or a.g1_run or a.mission):p.error("MoE operator benchmark requires one command owner and no mission completion claim")
    if a.moe_baseline and (not math.isfinite(a.moe_speed) or not 0<=a.moe_speed<=1.):p.error("MoE speed must be within original parkour range [0,1]")
    policy_mode=fast_mode or hiking_mode or a.g1_run or a.original_case_execution
    if a.g1_run and (fast_mode or hiking_mode or not a.vision or not a.walk):p.error("G1_run requires --vision --walk and its own command owner")
    if a.g1_run and a.mission not in [None,'task01','task02']:p.error("G1_run navigation is currently limited to flat mapping/pillar tasks")
    if a.g1_run and (abs(a.physics_dt-.005)>1e-9 or abs(control_dt-.005)>1e-9):p.error("G1_run preserves its original 5ms explicit PD")
    if a.fusion and (a.fast_baseline or a.fast_wbc or a.hiking_baseline or a.hiking_wbc or not a.walk or not a.vision):p.error("Fusion requires --vision --walk and one command owner")
    if a.experimental_braking and not a.fusion:p.error("Experimental braking requires Fusion")
    if a.observation_task_space and not a.observe_terrain:p.error("Task-space observation requires --observe-terrain")
    if a.cautious_terrain and not a.fusion:p.error("Cautious terrain requires Fusion")
    if a.wbc_stair_source and not (a.fusion and a.cautious_terrain and a.mission=='task03'):p.error("WBC stair source requires --fusion --cautious-terrain --mission task03")
    if a.original_case_execution and (not a.wbc_stair_source or abs(control_dt-.005)>1e-12 or a.observe_terrain or a.observation_probe):p.error("Original case execution requires its source profile/5ms period and preserves its original torso actions")
    if a.observe_terrain and not a.fusion:p.error("Terrain observation pose requires Fusion")
    if a.observation_probe and (not a.observe_terrain or a.mission!='task01'):p.error("Observation probe requires --fusion --observe-terrain --mission task01")
    if a.hiking_baseline and a.hiking_wbc:p.error("Select one Hiking command owner")
    if fast_mode and not a.vision:p.error("Fast motion requires real visual observations")
    if a.fast_baseline and a.fast_wbc:p.error("Select one command owner")
    if hiking_mode and (fast_mode or not a.vision):p.error("Hiking baseline needs vision and its own single command owner")
    if (a.disable_terrain_reference or a.disable_mapped_contact) and not hiking_mode:p.error("Hiking diagnostic flags require Hiking mode")
    if a.mission and (fast_mode or not a.walk):p.error("Mission mode currently requires --vision --walk native control")
    if a.output.exists():p.error("Output must be new; failed runs are preserved")
    a.output.mkdir(parents=True)
    color_fault=None
    if a.interrupt_head_rgb:
        from evaluation.camera_fault import ColorInterruption
        color_fault=ColorInterruption(a.output)
    import numpy as np
    import torch
    import gymnasium as gym
    import isaaclab.sim as sim
    from isaaclab.app import launch_simulation
    from isaaclab.cli import load_external_tasks
    from isaaclab.sensors import CameraCfg,ImuCfg
    from isaaclab_newton.renderers import NewtonWarpRendererCfg
    from isaaclab_tasks.utils import resolve_task_config
    from simulation.world import add_observable_arena
    from visual_runtime.controller import StandingController
    from evaluation.runtime import GroundTruthEvaluator,tensor
    load_external_tasks()
    cfg,_=resolve_task_config("Unitree-G1-29dof-Velocity","rsl_rl_cfg_entry_point",play_mode=True,overrides=[])
    cfg.scene.num_envs=1;cfg.seed=a.seed;cfg.events.push_robot=None
    cfg.sim.dt=a.physics_dt;cfg.decimation=round(.02/a.physics_dt);cfg.sim.render_interval=cfg.decimation
    cfg.scene.contact_forces.update_period=a.physics_dt
    cfg.sim.physics.solver_cfg.nconmax=1536 if a.inspire else 512
    cfg.sim.physics.solver_cfg.njmax=6144 if a.inspire else 2048
    if a.ftp_elliptic:
        if not a.inspire:
            p.error("FTP contact model requires --inspire")
        cfg.sim.physics.solver_cfg.cone="elliptic"
        cfg.sim.physics.solver_cfg.impratio=10.
    cfg.events.add_base_mass=None
    cfg.events.physics_material.params["static_friction_range"]=(.8,.8)
    cfg.events.physics_material.params["dynamic_friction_range"]=(.7,.7)
    if hiking_mode:
        hiking=json.loads((ROOT/"configs/hiking_actor.json").read_text())
    if a.moe_baseline:
        moe=json.loads((ROOT/"configs/instinct_moe_runtime.json").read_text())
        export=json.loads((ROOT/"configs/instinct_moe_export.json").read_text());camera=moe['camera']
        hiking={'sim_joint_names':moe['joint_names'],'nominal_sim':export['action_offset'],
            'sim_to_physical_signs':moe['sim_to_physical_signs'],'kp_sim':moe['kp'],'kd_sim':moe['kd'],
            'camera':{'offset_position':camera['position'],'offset_quaternion_wxyz':camera['quaternion_wxyz'],
                'focal_length':camera['focal_length'],'horizontal_aperture':camera['horizontal_aperture']}}
    if hiking_mode and not a.fusion:
        import re
        names=hiking["sim_joint_names"];physical=np.array(hiking["nominal_sim"])*hiking["sim_to_physical_signs"]
        cfg.scene.robot.init_state.joint_pos=dict(zip(names,map(float,physical)))
        for actuator in cfg.scene.robot.actuators.values():
            selected=[i for i,n in enumerate(names) if any(re.fullmatch(p,n) for p in actuator.joint_names_expr)]
            actuator.stiffness={names[i]:hiking["kp_sim"][i] for i in selected}
            actuator.damping={names[i]:hiking["kd_sim"][i] for i in selected}
            if a.moe_baseline:
                actuator.armature={names[i]:moe['armature'][i] for i in selected}
                actuator.effort_limit_sim={names[i]:moe['effort_limits'][i] for i in selected}
    if a.g1_run:
        import re
        from visual_runtime.g1_run_policy import source_nominal_by_name
        cfg.scene.robot.init_state.joint_pos=source_nominal_by_name()
        source_contract=json.loads((ROOT/"configs/g1_run_source.json").read_text())
        for actuator in cfg.scene.robot.actuators.values():
            selected=[n for n in cfg.scene.robot.init_state.joint_pos if any(re.fullmatch(p,n) for p in actuator.joint_names_expr)]
            actuator.effort_limit_sim={n:source_contract["effort_limits_by_name"][n] for n in selected}
            actuator.velocity_limit_sim={n:source_contract["velocity_limits_by_name"][n] for n in selected}
    if a.wbc_stair_source:
        from visual_runtime.wbc_source_reference import source_posture
        named=list(json.loads((ROOT/'configs/g1_run_source.json').read_text())['effort_limits_by_name'])
        cfg.scene.robot.init_state.joint_pos=dict(zip(named,map(float,source_posture(named))))
    # Legal reset: stationary joints and CAD-derived standing height. No online
    # root/joint writes; avoids inheriting the RL task's +/-1 rad/s reset kicks.
    cfg.events.reset_robot_joints.params["velocity_range"]=(0.,0.)
    if a.g1_run or a.moe_baseline or a.wbc_stair_source:cfg.events.reset_robot_joints.params["position_range"]=(1.,1.)
    cfg.events.reset_base.params["velocity_range"]={name:(0.,0.) for name in ["x","y","z","roll","pitch","yaw"]}
    if a.mission:
        cfg.events.reset_base.params["pose_range"]={"x":(-.05,.05),"y":(-.1,.1),"yaw":(-.08,.08)}
    elif policy_mode and a.free_arena:
        cfg.events.reset_base.params["pose_range"]={name:(0.,0.) for name in ["x","y","yaw"]}
    if a.randomize_start:
        cfg.events.reset_base.params["pose_range"]={"x":(-.05,.05),"y":(-.15,.15),"yaw":(-.08,.08)}
        cfg.events.reset_robot_joints.params["position_range"]=(.98,1.02)
    (a.output/"episode_config.json").write_text(json.dumps({
        "inspire":a.inspire,"ftp_elliptic":a.ftp_elliptic,"seed":a.seed,"seconds":a.seconds,"physics_dt_s":a.physics_dt,"control_dt_s":control_dt,
        "foot_load_source":"Positive gravity-axis component of measured foot normal force; horizontal riser contact is not a vertical support","randomized_reset":any(lo!=hi for lo,hi in cfg.events.reset_base.params["pose_range"].values()),
        "reset_pose_ranges":cfg.events.reset_base.params["pose_range"],
        "reset_joint_position_factor_range":cfg.events.reset_robot_joints.params.get("position_range"),
        "map_route":a.map_route,"memory_seconds":a.memory_seconds,
        "terrain_profile":a.terrain_profile if a.mission=='task04' else None,
        "interrupt_head_rgb":a.interrupt_head_rgb,
        "free_arena":a.free_arena,"joint_stop_model":"pinned_mujoco_default" if a.reference_joint_stops else "newton_imported",
        "ablations":{"disable_terrain_reference":a.disable_terrain_reference,"disable_mapped_contact":a.disable_mapped_contact,"experimental_braking":a.experimental_braking,"observe_terrain":a.observe_terrain,"observation_probe":a.observation_probe,"observation_task_space":a.observation_task_space,"cautious_terrain":a.cautious_terrain},
        "requested_speed_mps":None if a.original_case_execution else a.moe_speed if a.moe_baseline else a.fast_speed if a.fusion else (a.hiking_speed if hiking_mode else a.fast_speed),
        "fusion_hiking_speed_mps":a.hiking_speed if a.fusion and not a.original_case_execution else None,
        "navigation_cruise_limit_mps":min(1.,a.fast_speed) if a.g1_run and a.mission else None,
        "moe_deployment_profile":({"terrain":a.moe_terrain,"joint_reference_limits":a.moe_joint_limits,"original_proprio_noise":True,"noise_seed":a.seed,"actuator_delay":"Zero-lag endpoint of source range0..2 physics ticks; backend difference","input_output_parity":"results/reports/instinctmj_moe_onnx_parity_v1.json"} if a.moe_baseline else None),
        "whole_body_stair_source":a.wbc_stair_source,
        "original_case_execution":a.original_case_execution,
        "whole_body_stair_profile":({'source':'configs/whole_body_control_source.json','reference_scope':'Original swing/angular/posture and preview equations, one observed step at a time','online_inputs':'Estimated body/feet, measured loads and actual observed-map footholds','ignored_source_output':None if a.original_case_execution else 'Original inverse dynamics and ankle torque residual; actuator command belongs only to Visual constrained MPC/WBC','original_inverse_dynamics_and_apply':a.original_case_execution} if a.wbc_stair_source else None),
        "control_owner":"unchanged_source_case_inverse_dynamics_and_apply" if a.original_case_execution else "official_moe_original_pd_lab3_migration" if a.moe_baseline else ("user_g1_turning_walk_original_explicit_pd" if a.mission else "user_g1_run_original_explicit_pd") if a.g1_run else ("visual_action_fusion_single_mpc_wbc" if a.fusion else ("hiking_centroidal_mpc_wbc" if a.hiking_wbc else ("hiking_actor_only_baseline" if a.hiking_baseline else ("centroidal_mpc_wbc" if a.fast_wbc else ("rl_baseline" if a.fast_baseline else "native_mpc_wbc"))))),
        "privilege_boundary":"This simulator-only configuration is never passed to controller or perception"},indent=2))
    if not policy_mode or not (a.g1_run or a.moe_baseline or a.wbc_stair_source):
        spread=.45 if policy_mode else .5
        cfg.scene.robot.init_state.joint_pos["left_shoulder_roll_joint"]=spread
        cfg.scene.robot.init_state.joint_pos["right_shoulder_roll_joint"]=-spread
    import visual_control as native
    import re
    known=native.RigidModel(str(ROOT/"assets/generated/g1_cad_dynamics.xml"))
    nominal=np.zeros(29)
    for i,name in enumerate(known.names):
        for pattern,value in cfg.scene.robot.init_state.joint_pos.items():
            if re.fullmatch(pattern,name):nominal[i]=value
    known.update(np.zeros(3),np.array([1.,0,0,0]),np.zeros(3),np.zeros(3),nominal,np.zeros(29))
    standing_height=-float(known.state().feet[:,2].min())+.004
    cfg.scene.robot.init_state.pos=(0.,0.,standing_height)
    if not (a.fast_baseline or a.hiking_baseline or a.moe_baseline):
        for actuator in cfg.scene.robot.actuators.values():
            actuator.stiffness=0.;actuator.damping=0.
    if a.inspire:
        if fast_mode:
            p.error("FTP bridge uses native MPC/WBC")
        from inspire_lab import configure,configure_links
        hand_map=configure(cfg)
    if a.moe_baseline and a.moe_terrain=='stairs':
        from simulation.mission_assets import author
        from isaaclab.assets import AssetBaseCfg
        mission_usd,_=author('task03',a.seed,a.output/'scene_evaluator_only')
        cfg.scene.terrain=None
        cfg.scene.visual_arena=AssetBaseCfg(prim_path="/World/VisualMission",spawn=sim.UsdFileCfg(usd_path=str(mission_usd.resolve())))
    elif a.mission:
        from simulation.mission_assets import author
        from isaaclab.assets import AssetBaseCfg
        mission_usd,_=author(a.mission,a.seed,a.output/"scene_evaluator_only",a.terrain_profile)
        cfg.scene.terrain=None
        cfg.scene.visual_arena=AssetBaseCfg(prim_path="/World/VisualMission",spawn=sim.UsdFileCfg(usd_path=str(mission_usd.resolve())))
    else:add_observable_arena(cfg.scene,not a.free_arena)
    cfg.scene.ego_imu=ImuCfg(prim_path="{ENV_REGEX_NS}/Robot/pelvis",update_period=0.)
    world_body_camera=a.moe_baseline or a.fusion or a.mission in ("task05","task06")
    if a.record and (a.g1_run or world_body_camera):
        from scipy.spatial.transform import Rotation
        eye=np.array([.68,-2.15,.63]) if a.inspire else np.array([-2.6,-2.6,1.4]);back=eye/np.linalg.norm(eye)
        right=np.cross([0.,0.,1.],back);right/=np.linalg.norm(right);up=np.cross(back,right)
        orientation=Rotation.from_matrix(np.column_stack([right,up,back])).as_quat()
        body_camera_path="/World/evidence_body_camera" if world_body_camera else "{ENV_REGEX_NS}/Robot/pelvis/body_camera"
        body_camera_eye=eye+np.array([0.,0.,standing_height]) if world_body_camera else eye
        if a.inspire:body_camera_eye+=np.array([.58,0,-.10])
        cfg.scene.body_camera=CameraCfg(prim_path=body_camera_path,update_period=.04,
            height=540,width=960,data_types=["rgb"],renderer_cfg=NewtonWarpRendererCfg(depth_clipping_behavior="none",enable_backface_culling=False),
            update_latest_camera_pose=True,spawn=sim.PinholeCameraCfg(focal_length=24.,horizontal_aperture=36.,clipping_range=(.08,30.)),
            offset=CameraCfg.OffsetCfg(pos=tuple(body_camera_eye),rot=tuple(orientation),convention="opengl"))
    cfg.scene.ego_camera=CameraCfg(prim_path="{ENV_REGEX_NS}/Robot/torso_link/ego_camera",update_period=1/15,
        height=240,width=320,data_types=["rgb","distance_to_image_plane"],renderer_cfg=NewtonWarpRendererCfg(depth_clipping_behavior="none",enable_backface_culling=False),
        update_latest_camera_pose=True,
        spawn=sim.PinholeCameraCfg(focal_length=14.,horizontal_aperture=20.955,clipping_range=(.08,15.)),
        offset=CameraCfg.OffsetCfg(pos=(.12,0,.30),rot=(0,float(np.sin(.175)),0,float(np.cos(.175))),convention="world"))
    if a.vision:
        cfg.scene.terrain_camera=CameraCfg(prim_path="{ENV_REGEX_NS}/Robot/pelvis/terrain_camera",update_period=1/15,
            height=240,width=320,data_types=["rgb","distance_to_image_plane"],renderer_cfg=NewtonWarpRendererCfg(depth_clipping_behavior="none",enable_backface_culling=False),
            update_latest_camera_pose=True,
            spawn=sim.PinholeCameraCfg(focal_length=12.,horizontal_aperture=20.955,clipping_range=(.08,6.)),
            offset=CameraCfg.OffsetCfg(pos=(.14,0,.02),rot=(0,float(np.sin(.625)),0,float(np.cos(.625))),convention="world"))
    if hiking_mode:
        hc=hiking["camera"];qw,qx,qy,qz=hc["offset_quaternion_wxyz"]
        cfg.scene.policy_camera=CameraCfg(prim_path="{ENV_REGEX_NS}/Robot/torso_link/policy_depth_camera",update_period=0.,
            height=36,width=64,data_types=["distance_to_image_plane"],renderer_cfg=NewtonWarpRendererCfg(depth_clipping_behavior="none",enable_backface_culling=False),update_latest_camera_pose=True,
            spawn=sim.PinholeCameraCfg(focal_length=hc["focal_length"],horizontal_aperture=hc["horizontal_aperture"],clipping_range=(.08,6.)),
            offset=CameraCfg.OffsetCfg(pos=tuple(hc["offset_position"]),rot=(qx,qy,qz,qw),convention="world"))
    started=datetime.now(timezone.utc).isoformat();trace=[];failed=None;encoder=None;body_encoder=None;vision=None;audit=None;camera_clock=[];terrain_camera_clock=[];camera_audit=None;policy_record=None;proprio_record=None;rgb_record=None;head_depth_record=None;terrain_record=None;performance=None;performance_report=None
    from simulation.provenance import capture
    provenance_hash=capture(ROOT,a.output/"launch_provenance.json",inspire=a.inspire)
    with launch_simulation(cfg,{"visualizer":"none","enable_cameras":True}):
        env=gym.make("Unitree-G1-29dof-Velocity",cfg=cfg)
        try:
            env.reset()
            scene=env.unwrapped.scene;robot=scene["robot"];cam=scene["ego_camera"];imu=scene["ego_imu"]
            body_slice=slice(None)
            body_names=robot.joint_names
            if a.inspire:
                configure_links()
                body_names=hand_map['body_joint_order']
                body_slice=[robot.joint_names.index(k) for k in body_names]
                finger_ids=[robot.joint_names.index(k) for k in hand_map['hand_actuators']]
                hand_target=tensor(robot.data.default_joint_pos).clone()
                bridge_effort=torch.zeros_like(hand_target)
            if a.reference_joint_stops:
                from simulation.joint_stops import apply_mujoco_reference_stops
                apply_mujoco_reference_stops(robot,a.output/"plant_joint_limit_contract.json")
            contacts=scene["contact_forces"]
            foot_ids,_=contacts.find_bodies(["left_ankle_roll_link","right_ankle_roll_link"],preserve_order=True)
            dt=env.unwrapped.sim.get_physics_dt()
            control_stride=round(control_dt/dt)
            policy_stride=round(.02/dt);vision_stride=round(.04/dt);log_stride=round(.2/dt)
            from visual_runtime.sensor_clock import SensorClock
            sensor_clock=SensorClock(dt)
            terrain_clock=SensorClock(dt);terrain_last_frame=-1;terrain_sequence=0
            limit=tensor(robot.data.joint_effort_limits)[0].cpu().numpy()
            if a.moe_baseline:
                from visual_runtime.instinct_moe_controller import OfficialMoeController
                controller=OfficialMoeController(robot.joint_names,limit,control_dt,a.moe_speed,a.seed,a.moe_joint_limits)
            elif a.g1_run:
                from visual_runtime.g1_run_controller import G1RunController
                if a.mission:
                    from visual_runtime.g1_run_navigation import G1RunNavigation
                    controller=G1RunNavigation(robot.joint_names,limit,control_dt,a.fast_speed)
                else:controller=G1RunController(robot.joint_names,limit,control_dt,a.fast_speed)
            elif a.original_case_execution:
                from visual_runtime.original_case_controller import OriginalCaseVisionController
                controller=OriginalCaseVisionController(robot.joint_names,limit,control_dt)
                (a.output/'source_case_execution.json').write_text(json.dumps({'scope':'Unchanged source case execution with sensor-derived own model and observed-map positions; not native MPC/WBC system acceptance',
                    'inverse_dynamics_source':controller.case_executor.solver_class.solve.__code__.co_filename,
                    'apply_source':controller.case_executor.robot.apply.__func__.__code__.co_filename,
                    'configuration':controller.case_executor.robot.configuration,'control_dt_s':control_dt,
                    'world_queries':'No simulator/course/surface handles; owned FK model populated from estimator and encoders only'},indent=2))
            elif a.fusion:
                from visual_runtime.fusion import VisualActionFusion
                controller=VisualActionFusion(robot.joint_names,limit,control_dt,a.fast_speed,a.hiking_speed,a.experimental_braking,a.observe_terrain,a.observation_probe,a.observation_task_space,a.cautious_terrain)
                controller.prefer_map_route=a.map_route
                if a.wbc_stair_source:
                    from visual_runtime.terrain_task import TerrainTaskReference
                    controller.terrain_task=TerrainTaskReference(control_dt,True,controller.model.names)
                controller.disable_terrain_reference=a.disable_terrain_reference
                controller.disable_mapped_contact=a.disable_mapped_contact
            elif hiking_mode:
                from visual_runtime.hiking_policy import HikingBaseline,HikingWbc
                controller=(HikingWbc if a.hiking_wbc else HikingBaseline)(robot.joint_names,limit,control_dt,a.hiking_speed)
                controller.disable_terrain_reference=a.disable_terrain_reference
                if a.disable_mapped_contact:controller.use_mapped_contact_support=False
            elif fast_mode:
                from visual_runtime.fast_policy import FastPolicyBaseline,FastWbcAdapter
                controller=(FastWbcAdapter if a.fast_wbc else FastPolicyBaseline)(robot.joint_names,limit,control_dt,a.fast_speed)
            elif a.mission:
                from visual_runtime.mission import MissionController
                instruction="pick_red" if a.mission in ["task05","task06"] else "reach_green"
                controller=MissionController(body_names,limit[body_slice],control_dt,instruction,
                    ROOT/"assets/generated/g1_ftp_frames.xml" if a.inspire else None)
            else:controller=StandingController(robot.joint_names,limit,control_dt)
            if a.inspire:
                from visual_runtime.ftp_pick import load_table
                controller.ftp_table=load_table()
                # Include rigid phalanges as well as pads. Contacts on either
                # surface load the same digit. Never read object identities.
                groups=[contacts.find_bodies(f"right_{digit}_(?:force_sensor_)?[1-4]")[0]
                        for digit in ("thumb","index","middle","ring","little")]
                palm=contacts.find_bodies("left_(?:base_link|palm_force_sensor)")[0]
                if [len(group) for group in groups]!=[8,5,5,5,5] or len(palm)!=2:
                    raise RuntimeError("Missing FTP tactile sensors")
            from visual_runtime.evidence import RecordStream
            mirror=not a.no_json_mirror
            trace=RecordStream(a.output/"control",mirror_json=mirror)
            proprio_record=RecordStream(a.output/"proprioception",mirror_json=mirror)
            controller.plan_trace=RecordStream(a.output/"planning",mirror_json=mirror)
            evaluator=GroundTruthEvaluator(robot,a.output/"evaluation",mirror_json=mirror)
            if hiking_mode:
                from visual_runtime.evidence import ArrayStream
                policy_camera=scene["policy_camera"];policy_clock=SensorClock(dt);policy_last_frame=-1;policy_sequence=0
                policy_record=ArrayStream(a.output/"policy_depth.bin",(36,64))
                if a.moe_baseline:
                    from simulation.hiking_official_depth import OfficialGroupedDepthSensor
                    moe_depth_sensor=OfficialGroupedDepthSensor(policy_camera,a.output/'official_depth_sensor.json',exclude_parent_body='torso_link')
            if a.physics_audit or a.swept_audit:
                from evaluation.physics import PhysicsAudit
                audit=PhysicsAudit(a.output/"physics_audit",swept=a.swept_audit,compact=a.compact_contacts)
            if a.vision:
                from visual_runtime.vision import VisionWorker
                # NewtonWarp rays sample pixel centres at index+0.5; OpenCV
                # ORB/CUDA interfaces index centres at integer coordinates.
                cv_intrinsic=tensor(cam.data.intrinsic_matrices)[0].cpu().numpy().copy()
                cv_intrinsic[0,2]-=.5;cv_intrinsic[1,2]-=.5
                from simulation.depth_contract import verify_newton_depth_contract
                vision=VisionWorker(cv_intrinsic,a.output/"vision",depth_contract=verify_newton_depth_contract(),memory_seconds=a.memory_seconds)
                terrain_camera=scene["terrain_camera"];last_frame=-1;sequence=0
                controller.navigation_map=vision.map;controller.free_space=vision.free_space;controller.walk_enabled=a.walk
                from evaluation.cameras import CameraAudit
                audited=[("head",cam,"torso_link",np.array([.12,0,.30]),.35),
                         ("terrain",terrain_camera,"pelvis",np.array([.14,0,.02]),1.25)]
                if hiking_mode:audited.append(("policy",policy_camera,"torso_link",np.array(hc["offset_position"]),np.array([qx,qy,qz,qw])))
                camera_audit=CameraAudit(robot,audited,a.output/"camera_audit")
            if a.record:
                if a.vision:
                    from visual_runtime.evidence import ArrayStream
                    rgb_record=ArrayStream(a.output/"head_rgb.bin",(240,320,3),capacity=8,dtype=np.uint8,units="RGB8")
                    head_depth_record=ArrayStream(a.output/"head_depth.bin",(240,320),capacity=8)
                    terrain_record=ArrayStream(a.output/"terrain_depth.bin",(240,320),capacity=8)
                encoder=subprocess.Popen(["ffmpeg","-hide_banner","-loglevel","error","-n","-f","rawvideo",
                    "-pix_fmt","rgb24","-s","320x240","-r","25","-i","pipe:0","-an","-c:v","libx264","-pix_fmt","yuv420p",str(a.output/"ego.mp4")],stdin=subprocess.PIPE)
            if a.record and (a.g1_run or world_body_camera):
                body_encoder=subprocess.Popen(["ffmpeg","-hide_banner","-loglevel","error","-n","-f","rawvideo",
                    "-pix_fmt","rgb24","-s","960x540","-r","25","-i","pipe:0","-an","-c:v","libx264","-pix_fmt","yuv420p",str(a.output/"body.mp4")],stdin=subprocess.PIPE)
            from visual_runtime.performance import PerformanceRecorder
            performance=PerformanceRecorder(a.output/"performance.json",round(a.seconds/dt),dt,control_dt,mirror_json=mirror)
            for step in range(round(a.seconds/dt)):
                step_started=time.perf_counter()
                now=step*dt
                if step%control_stride==0:
                    performance.control_started(step_started)
                    measured_force=tensor(contacts.data.net_normal_forces_w)[0,foot_ids].cpu().numpy().copy()
                    vertical_load=np.maximum(measured_force[:,2],0.)
                    packet={"timestamp":now,
                            "joint_pos":tensor(robot.data.joint_pos)[0].cpu().numpy()[body_slice].copy(),
                            "joint_vel":tensor(robot.data.joint_vel)[0].cpu().numpy()[body_slice].copy(),
                            "imu_acc":tensor(imu.data.lin_acc_b)[0].cpu().numpy().copy(),
                            "imu_gyro":tensor(imu.data.ang_vel_b)[0].cpu().numpy().copy(),
                            "foot_contact":vertical_load>5.,"foot_load":vertical_load}
                    sensor_row={k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in packet.items()}
                    sensor_row["measured_normal_force_world_N"]=measured_force.tolist();proprio_record.append(sensor_row)
                    if vision and controller.initialized:
                        controller.consume_vision(vision.latest(),now)
                    if hiking_mode and step%policy_stride==0:
                        raw_depth=moe_depth_sensor.capture() if a.moe_baseline else np.ascontiguousarray(tensor(policy_camera.data.output["distance_to_image_plane"])[0,:,:,0].cpu().numpy())
                        frame=int(tensor(policy_camera.frame)[0].item())
                        if frame!=policy_last_frame:
                            import warp as wp
                            policy_last_frame=frame;policy_sequence+=1
                            raw_ts=float(wp.to_torch(policy_camera._timestamp_last_update)[0].item());ts=policy_clock.observe(raw_ts,now)
                            controller.consume_depth(raw_depth,ts,policy_sequence);policy_record.append(raw_depth,ts,policy_sequence)
                    performance.record("control_sensor_input",time.perf_counter()-step_started)
                    control_started=time.perf_counter()
                    if a.inspire and controller.pick is not None:
                        forces=tensor(contacts.data.net_normal_forces_w)[0].cpu().numpy()
                        sense=[np.linalg.norm(forces[group].sum(axis=0)) for group in groups]
                        controller.pick.tactile(now,sense+[max(0.,-float(forces[palm,2].sum()))],control_dt)
                    try:command,row=controller.update(packet)
                    finally:performance.record("control_work",time.perf_counter()-control_started,control_dt)
                    if a.inspire and controller.pick is not None:
                        pick=controller.pick
                        hand_target[:,finger_ids]=hand_target.new_tensor(pick.fingers)
                        row.update(wrist_reference=pick.wrist_reference.tolist(),ftp_diameter_m=pick.diameter,ftp_targets=pick.fingers.tolist(),
                                   ftp_digit_load_N=pick.pressure.tolist(),ftp_force_reference_N=pick.force_target)
                elif controller.gate.watchdog(now):raise RuntimeError("Held command exceeded watchdog age")
                if vision and step%vision_stride==0:
                    capture_started=time.perf_counter()
                    rgb=np.ascontiguousarray(tensor(cam.data.output["rgb"])[0].cpu().numpy())
                    depth=np.ascontiguousarray(tensor(cam.data.output["distance_to_image_plane"])[0,:,:,0].cpu().numpy())
                    frame=int(tensor(cam.frame)[0].item())
                    if frame!=last_frame:
                        last_frame=frame;sequence+=1
                        import warp as wp
                        raw_timestamp=float(wp.to_torch(cam._timestamp_last_update)[0].item())
                        # SensorBase accumulates dt in a float32 device clock.
                        # A fresh lazy camera frame is acquired at this physics
                        # scheduler tick, whose double precision time is shared
                        # with IMU/encoders. Preserve both clocks; do not reject
                        # a real frame because float32 addition drifted by 1ms.
                        timestamp=sensor_clock.observe(raw_timestamp,now)
                        if rgb_record:
                            rgb_record.append(rgb,timestamp,sequence);head_depth_record.append(depth,timestamp,sequence)
                        camera_clock.append({"sequence":sequence,"physics_time":now,"sensor_time_raw":raw_timestamp,"offset_s":raw_timestamp-now})
                        if True:
                            if camera_audit:camera_audit.sample(now)
                            base,base_camera,camera=controller.camera_transform("torso_link",np.array([.12,0,.30]),.35)
                            _,_,terrain=controller.camera_transform("pelvis",np.array([.14,0,.02]),1.25)
                            terrain_depth=np.ascontiguousarray(tensor(terrain_camera.data.output["distance_to_image_plane"])[0,:,:,0].cpu().numpy())
                            terrain_frame=int(tensor(terrain_camera.frame)[0].item())
                            if terrain_frame==terrain_last_frame:raise RuntimeError("Terrain camera stale during fresh head-camera acquisition")
                            terrain_last_frame=terrain_frame;terrain_sequence+=1
                            terrain_raw=float(wp.to_torch(terrain_camera._timestamp_last_update)[0].item())
                            terrain_timestamp=terrain_clock.observe(terrain_raw,now)
                            terrain_camera_clock.append({"sequence":terrain_sequence,"physics_time":now,"sensor_time_raw":terrain_raw,"offset_s":terrain_raw-now})
                            if terrain_record:terrain_record.append(terrain_depth,terrain_timestamp,terrain_sequence)
                            terrain_intrinsic=tensor(terrain_camera.data.intrinsic_matrices)[0].cpu().numpy().copy()
                            terrain_intrinsic[0,2]-=.5;terrain_intrinsic[1,2]-=.5
                            job={"timestamp":timestamp,"sequence":sequence,"rgb":rgb,"depth":depth,
                                "T_odom_base":base,"T_base_camera":base_camera,"T_odom_camera":camera,
                                "terrain_depth":terrain_depth,"terrain_intrinsic":terrain_intrinsic,"terrain_timestamp":terrain_timestamp,
                                "T_odom_terrain":terrain,"self_geometry_boxes":controller.model.self_geometry_boxes()}
                            if hiking_mode:
                                from scipy.spatial.transform import Rotation
                                policy_rotation=Rotation.from_quat([qx,qy,qz,qw]).as_matrix()
                                _,_,policy_transform=controller.camera_transform("torso_link",np.array(hc["offset_position"]),policy_rotation)
                                k=tensor(policy_camera.data.intrinsic_matrices)[0].cpu().numpy().copy();k[0,2]-=.5;k[1,2]-=.5
                                job.update({"policy_depth":raw_depth.copy(),"policy_intrinsic":k,"T_odom_policy":policy_transform})
                            if color_fault is not None:
                                color_fault.apply(job)
                            if a.inspire:job["ftp"]=True
                            vision.submit(job)
                    performance.record("vision_capture_submit",time.perf_counter()-capture_started,.08)
                actuator_started=time.perf_counter()
                command_tensor=torch.tensor(command,dtype=torch.float32,device=robot.device).unsqueeze(0)
                if a.fast_baseline or a.hiking_baseline or a.moe_baseline:robot.actuators.target_command.set_position_index(value=command_tensor)
                elif a.inspire:
                    bridge_effort[:,body_slice]=command_tensor
                    robot.actuators.target_command.set_position_index(value=hand_target)
                    robot.actuators.target_command.set_effort_index(value=bridge_effort)
                else:robot.actuators.target_command.set_effort_index(value=command_tensor)
                scene.write_data_to_sim()
                performance.record("actuator_bridge",time.perf_counter()-actuator_started)
                physics_started=time.perf_counter()
                env.unwrapped.sim.step(render=(step%vision_stride==0))
                scene.update(dt)
                performance.record("physics_and_render",time.perf_counter()-physics_started,dt)
                sensor_clock.advance()
                terrain_clock.advance()
                if hiking_mode:policy_clock.advance()
                if step%control_stride==0:trace.append(row)
                audit_started=time.perf_counter()
                evaluator.sample(now+dt)
                if audit:audit.sample(now+dt)
                performance.record("independent_evaluation",time.perf_counter()-audit_started)
                if step%vision_stride==0:
                    video_started=time.perf_counter()
                    rgb=np.ascontiguousarray(tensor(cam.data.output["rgb"])[0].cpu().numpy())
                    if encoder:encoder.stdin.write(rgb.tobytes())
                    if body_encoder:
                        if world_body_camera:
                            # Recording-only truth access. A world-up camera keeps
                            # the body visible during a fall; no pose reaches the actor.
                            recording_position=tensor(robot.data.root_pos_w).clone()
                            recording_eye=recording_position+torch.tensor([[-2.6,-2.6,1.4]],device=robot.device)
                            recording_target=recording_position+torch.tensor([[0.,0.,.25]],device=robot.device)
                            scene["body_camera"].set_world_poses_from_view(recording_eye,recording_target)
                            scene["body_camera"].update(0.,force_recompute=True)
                        body_rgb=np.ascontiguousarray(tensor(scene["body_camera"].data.output["rgb"])[0].cpu().numpy())
                        body_encoder.stdin.write(body_rgb.tobytes())
                    performance.record("video_acquisition_encode",time.perf_counter()-video_started,.04)
                if step%log_stride==0:
                    print("CONTROL",step,now,row["mode"],row["gait_completed_steps"],row["wbc_status"],row["wbc_wall_ms"],row["mpc_status"],row["foot_contact"],flush=True)
                performance.record("physics_loop_total",time.perf_counter()-step_started,dt)
                performance.finish_step(now+dt)
                if getattr(controller,"task_complete",False):break
            if a.mission and not (a.fast_baseline or a.hiking_baseline) and not getattr(controller,"task_complete",False):
                raise TimeoutError(f"Mission {a.mission} did not complete within {a.seconds} simulated seconds")
        except (Exception,KeyboardInterrupt) as error:
            failed={"type":type(error).__name__,"message":str(error),"traceback":traceback.format_exc()}
            print(failed["traceback"],flush=True)
        finally:
            if performance:
                try:performance_report=performance.close()
                except Exception as error:failed=failed or {"type":"PerformanceEvidenceError","message":str(error)}
            if camera_audit:camera_audit.close()
            if audit:
                try:audit.close()
                except Exception as error:failed=failed or {"type":"PhysicsAuditError","message":str(error)}
            if vision:
                try:vision.close()
                except Exception as error:failed=failed or {"type":"VisionError","message":str(error)}
            if encoder:
                encoder.stdin.close();code=encoder.wait(timeout=30)
                if code:failed=failed or {"type":"VideoError","message":str(code)}
            if body_encoder:
                body_encoder.stdin.close();code=body_encoder.wait(timeout=30)
                if code:failed=failed or {"type":"BodyVideoError","message":str(code)}
            if "evaluator" in locals():
                evaluation=evaluator.summary()
            else:evaluation={}
            streams=[trace]
            if proprio_record is not None:streams.append(proprio_record)
            if policy_record:streams.append(policy_record)
            if rgb_record:streams.extend([rgb_record,head_depth_record])
            if terrain_record:streams.append(terrain_record)
            if "evaluator" in locals():streams.append(evaluator.trace)
            if "controller" in locals():streams.append(controller.plan_trace)
            for stream in streams:
                if hasattr(stream,"close"):
                    try:stream.close()
                    except Exception as error:failed=failed or {"type":"EvidenceError","message":str(error)}
            if "controller" in locals() and hasattr(controller,"behavior_transitions"):
                (a.output/"behavior_transitions.json").write_text(json.dumps(controller.behavior_transitions,indent=2))
            if "controller" in locals() and hasattr(controller,"failure"):(a.output/"solver_failure.json").write_text(json.dumps(controller.failure,indent=2))
            if "controller" in locals() and hasattr(controller,"policy_wbc"):
                problem=controller.policy_wbc.last_failed_problem
                if problem is not None:
                    np.savez_compressed(a.output/"failed_wbc_problem.npz",hessian=problem.hessian,gradient=problem.gradient,
                        constraints=problem.constraints,lower=problem.lower,upper=problem.upper,row_groups=problem.row_groups)
            if a.original_case_execution and "controller" in locals():
                case=controller.case_executor
                (a.output/'source_case_qp_status.json').write_text(json.dumps(case.qp,indent=2))
                if case.problem is not None:
                    problem=case.problem
                    np.savez_compressed(a.output/'source_case_last_problem.npz',hessian=problem['P'].toarray(),gradient=problem['q'],
                        constraints=problem['A'].toarray(),lower=problem['l'],upper=problem['u'])
            env.close()
    if isinstance(trace,list):(a.output/"control.json").write_text(json.dumps(trace,indent=2))
    (a.output/"camera_clock.json").write_text(json.dumps(camera_clock,indent=2))
    (a.output/"terrain_camera_clock.json").write_text(json.dumps(terrain_camera_clock,indent=2))
    scope="official_moe_lab3_migration_benchmark" if a.moe_baseline else "user_velocity_policy_visual_navigation" if a.g1_run and a.mission else "user_g1_run_visual_corridor_original_pd" if a.g1_run else "visual_action_fusion_centroidal_mpc_wbc_closed_loop" if a.fusion else ("depth_reference_centroidal_mpc_wbc_closed_loop" if a.hiking_wbc else ("rl_hiking_visual_actor_only_baseline" if a.hiking_baseline else ("rl_reference_wbc_closed_loop" if a.fast_wbc else ("rl_actor_only_baseline" if a.fast_baseline else ("native_visual_walking_closed_loop" if a.walk else "native_mpc_wbc_standing_closed_loop")))))
    if a.wbc_stair_source:scope='whole_body_control_source_tasks_visual_mpc_wbc'
    if a.original_case_execution:scope='unchanged_source_case_visual_position_reference'
    summary={"scope":scope,"started_utc":started,"ended_utc":datetime.now(timezone.utc).isoformat(),
             "seed":a.seed,"run_id":a.output.name,"observation_probe":a.observation_probe,"control_steps":len(trace),"failure":failed,"evaluation":evaluation,
             "vision_frames":len(vision.trace) if vision else 0,"vision_updates":controller.vision_updates if "controller" in locals() else 0,
             "completed_steps":getattr(trace,"maximum_completed_steps",0),
             "mission":a.mission,"controller_declared_complete":getattr(controller,"task_complete",False) if "controller" in locals() else False,
             "launch_provenance_sha256":provenance_hash,"performance":performance_report,"mission_tasks_01_07_pass":False}
    (a.output/"summary.json").write_text(json.dumps(summary,indent=2));print(json.dumps(summary))
    if (a.output/"ego.mp4").exists():
        (a.output/"ego.json").write_text(json.dumps({"task":a.mission or ("free_motion" if fast_mode and a.free_arena else "controller_development"),
            "seed":a.seed,"run_id":a.output.name,"started_utc":started,"ended_utc":summary["ended_utc"],
            "summary":"summary.json","config":"episode_config.json","provenance":"launch_provenance.json",
            "source":"Actual Isaac Lab NewtonWarpRenderer egocentric RGB, never a generated video",
            "failure":failed,"task_acceptance":"PENDING_INDEPENDENT_EVALUATION"},indent=2))
    if failed:raise SystemExit(1)


if __name__=="__main__":main()
