"""Simulate the official public MLP/PD chain with complete evidence, no robot/DDS.

Operator command benchmarks reproduce the released inference chain. Newton and
pelvis-root CAD differences remain explicit; this is not the original PhysX run.
"""
import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import subprocess
import sys
import traceback

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=12.)
    parser.add_argument('--speed',type=float,default=1.1)
    parser.add_argument('--yaw-rate',type=float,default=0.)
    parser.add_argument('--stand-seconds',type=float,default=2.)
    parser.add_argument('--stop-at',type=float,default=None,help='Operator switches back to the official standing agent')
    parser.add_argument('--seed',type=int,default=702)
    parser.add_argument('--terrain',choices=['flat','stairs'],default='flat')
    parser.add_argument('--physics-dt',type=float,default=.0025)
    a = parser.parse_args()
    import numpy as np
    if (not np.isfinite([a.seconds,a.speed,a.yaw_rate,a.stand_seconds,a.physics_dt]).all()
            or a.seconds<=0 or a.stand_seconds<0 or a.physics_dt not in [.0025,.005]
            or (a.stop_at is not None and (not np.isfinite(a.stop_at) or a.stop_at<=a.stand_seconds))):
        parser.error('Invalid finite benchmark schedule/timestep')
    if a.output.exists():
        parser.error('A new output directory is required; previous runs are preserved')
    a.output.mkdir(parents=True)
    import gymnasium as gym
    import torch
    from scipy.spatial.transform import Rotation
    import isaaclab.sim as sim
    from isaaclab.app import launch_simulation
    from isaaclab.cli import load_external_tasks
    from isaaclab.sensors import CameraCfg, ImuCfg
    from isaaclab.actuators import ImplicitActuatorCfg
    from isaaclab_newton.renderers import NewtonWarpRendererCfg
    from isaaclab_tasks.utils import resolve_task_config
    from evaluation.runtime import GroundTruthEvaluator, tensor
    from evaluation.physics import PhysicsAudit
    from simulation.provenance import capture
    from simulation.imu_attitude_adapter import ImuAttitudeAdapter
    from simulation.depth_contract import verify_newton_depth_contract
    from visual_runtime.evidence import RecordStream, ArrayStream
    from visual_runtime.hiking_official import OfficialHikingPolicy
    import visual_control as native

    load_external_tasks()
    cfg,_ = resolve_task_config('Unitree-G1-29dof-Velocity','rsl_rl_cfg_entry_point',play_mode=True,overrides=[])
    release = json.loads((ROOT/'configs/hiking_official_release.json').read_text())
    names = release['sim_joint_names']
    cfg.scene.num_envs=1; cfg.seed=a.seed
    cfg.sim.dt=a.physics_dt; cfg.decimation=round(.02/a.physics_dt); cfg.sim.render_interval=cfg.decimation
    cfg.sim.physics.solver_cfg.nconmax=512; cfg.sim.physics.solver_cfg.njmax=2048
    cfg.scene.contact_forces.update_period=a.physics_dt
    cfg.events.push_robot=None; cfg.events.add_base_mass=None
    cfg.events.physics_material.params['static_friction_range']=(.8,.8)
    cfg.events.physics_material.params['dynamic_friction_range']=(.7,.7)
    # Use the official training URDF, including its TorsoBase axes and collision geometry.
    urdf=ROOT/'.deps/InstinctLab/source/instinctlab/instinctlab/assets/resources/unitree_g1/urdf/g1_29dof_torsobase_popsicle.urdf'
    cfg.scene.robot.spawn=sim.UrdfFileCfg(asset_path=str(urdf),fix_base=False,
        replace_cylinders_with_capsules=True,activate_contact_sensors=True,
        rigid_props=sim.RigidBodyPropertiesCfg(disable_gravity=False,linear_damping=0.,angular_damping=0.,
            max_linear_velocity=1000.,max_angular_velocity=1000.,max_depenetration_velocity=1.),
        articulation_props=sim.ArticulationRootPropertiesCfg(enabled_self_collisions=True,
            solver_position_iteration_count=8,solver_velocity_iteration_count=4),
        joint_drive=sim.UrdfConverterCfg.JointDriveCfg(gains=sim.UrdfConverterCfg.JointDriveCfg.PDGainsCfg(stiffness=0.,damping=0.)))
    cfg.scene.robot.soft_joint_pos_limit_factor=.9
    physical=np.array(release['nominal_sim'])
    cfg.scene.robot.init_state.joint_pos=dict(zip(names, map(float,physical)))
    import re
    for key,actuator in list(cfg.scene.robot.actuators.items()):
        selected=[i for i,n in enumerate(names) if any(re.fullmatch(p,n) for p in actuator.joint_names_expr)]
        actuator=ImplicitActuatorCfg(joint_names_expr=actuator.joint_names_expr,stiffness=0.,damping=0.)
        cfg.scene.robot.actuators[key]=actuator
        for field,key in [('stiffness','kp_sim'),('damping','kd_sim'),('armature','armature_sim'),
                          ('effort_limit_sim','effort_limit_sim'),('velocity_limit_sim','velocity_limit_sim')]:
            setattr(actuator,field,{names[i]:release[key][i] for i in selected})
    cfg.events.reset_robot_joints.params['position_range']=(1.,1.)
    cfg.events.reset_robot_joints.params['velocity_range']=(0.,0.)
    cfg.events.reset_base.params['pose_range']={n:(0.,0.) for n in ['x','y','z','roll','pitch','yaw']}
    cfg.events.reset_base.params['velocity_range']={n:(0.,0.) for n in ['x','y','z','roll','pitch','yaw']}
    cfg.scene.robot.init_state.pos=(0.,0.,.9)  # Exact public release TorsoBase reset height.
    if a.terrain=='stairs':
        from simulation.mission_assets import author
        from isaaclab.assets import AssetBaseCfg
        scene_path,_=author('task03',a.seed,a.output/'scene_evaluator_only')
        cfg.scene.terrain=None
        cfg.scene.visual_arena=AssetBaseCfg(prim_path='/World/VisualMission',spawn=sim.UsdFileCfg(usd_path=str(scene_path.resolve())))
    else:
        from simulation.world import add_observable_arena
        add_observable_arena(cfg.scene,False)
    cfg.scene.official_imu=ImuCfg(prim_path='{ENV_REGEX_NS}/Robot/torso_link',update_period=0.)
    hc=release['camera']; qw,qx,qy,qz=hc['offset_quaternion_wxyz']
    renderer=lambda: NewtonWarpRendererCfg(depth_clipping_behavior='none',enable_backface_culling=False)
    cfg.scene.policy_camera=CameraCfg(prim_path='{ENV_REGEX_NS}/Robot/torso_link/official_depth',update_period=.02,
        width=64,height=36,data_types=['distance_to_image_plane'],renderer_cfg=renderer(),update_latest_camera_pose=True,
        spawn=sim.PinholeCameraCfg(focal_length=hc['focal_length'],horizontal_aperture=hc['horizontal_aperture'],
            vertical_aperture=hc['vertical_aperture'],clipping_range=(.1,100.)),
        offset=CameraCfg.OffsetCfg(pos=tuple(hc['offset_position']),rot=(qx,qy,qz,qw),convention='world'))
    cfg.scene.ego_camera=CameraCfg(prim_path='{ENV_REGEX_NS}/Robot/torso_link/evidence_ego',update_period=.04,
        width=320,height=240,data_types=['rgb','distance_to_image_plane'],renderer_cfg=renderer(),update_latest_camera_pose=True,
        spawn=sim.PinholeCameraCfg(focal_length=14.,horizontal_aperture=20.955,clipping_range=(.08,30.)),
        offset=CameraCfg.OffsetCfg(pos=(.12,0.,.30),rot=(0.,float(np.sin(.175)),0.,float(np.cos(.175))),convention='world'))
    eye=np.array([3.,-6.,2.3]); target=np.array([3.,0.,.8]); x=(target-eye)/np.linalg.norm(target-eye)
    y=np.cross([0.,0.,1.],x); y/=np.linalg.norm(y); z=np.cross(x,y)
    qview=Rotation.from_matrix(np.column_stack([x,y,z])).as_quat()
    cfg.scene.evidence_camera=CameraCfg(prim_path='/World/evidence_camera',update_period=.04,width=800,height=450,
        data_types=['rgb'],renderer_cfg=renderer(),update_latest_camera_pose=True,
        spawn=sim.PinholeCameraCfg(focal_length=12.,horizontal_aperture=24.,clipping_range=(.1,100.)),
        offset=CameraCfg.OffsetCfg(pos=tuple(eye),rot=tuple(qview),convention='world'))
    config={'schema':1,'seed':a.seed,'seconds':a.seconds,'physics_dt_s':a.physics_dt,'control_dt_s':.02,
        'requested_speed_mps':a.speed,'yaw_rate_rps':a.yaw_rate,'stand_seconds':a.stand_seconds,'stop_at':a.stop_at,
        'terrain':a.terrain,'mission':'task03' if a.terrain=='stairs' else None,
        'control_owner':'official_public_release_onnx_affine_joint_target_implicit_PD',
        'benchmark_scope':'Explicit operator-command locomotion reproduction, not autonomous mission acceptance',
        'release':release,'differences':json.loads((ROOT/'results/reports/hiking_official_source_audit_v1.json').read_text())['differences'],
        'depth_contract':'official_grouped_mesh_kernel_min_distance_0.1m_max_distance_1e6m',
        'initial_torso_height_m':cfg.scene.robot.init_state.pos[2],
        'robot_asset':str(urdf.relative_to(ROOT)),'joint_convention':'official_sim',
        'friction_static_dynamic':[.8,.7],'joint_stop_model':'native_imported_from_official_URDF',
        'current_differences':['Lab3/Newton instead of official IsaacSim5.1/Lab2.3.2',
            'Six-axis simulated IMU uses local gyro integration, not the hardware IMU AHRS',
            'Deterministic flat/stair benchmark scene and friction instead of training randomization',
            'Zero-delay endpoint of released camera delay range; explicit operator benchmark commands']}
    (a.output/'episode_config.json').write_text(json.dumps(config,indent=2)+'\n')
    provenance_hash=capture(ROOT,a.output/'launch_provenance.json')
    started=datetime.now(timezone.utc).isoformat(); failed=None; encoders=[]; streams=[]
    evaluator=None; audit=None; steps=0; last_row={}
    with launch_simulation(cfg,{'visualizer':'none','enable_cameras':True}):
        env=gym.make('Unitree-G1-29dof-Velocity',cfg=cfg)
        try:
            env.reset(); scene=env.unwrapped.scene; robot=scene['robot']; imu=scene['official_imu']
            from simulation.hiking_official_depth import OfficialGroupedDepthSensor
            policy_sensor=OfficialGroupedDepthSensor(scene['policy_camera'],a.output/'official_depth_sensor.json')
            scene['evidence_camera'].set_world_poses_from_view(
                torch.as_tensor(eye[None],dtype=torch.float32,device=robot.device),
                torch.as_tensor(target[None],dtype=torch.float32,device=robot.device))
            agents={kind:OfficialHikingPolicy(robot.joint_names,kind,joint_convention='official_sim')
                    for kind in ['stand_onboard','parkour_onboard_preview_stair']}
            attitude=ImuAttitudeAdapter()
            command=physical[[names.index(n) for n in robot.joint_names]].astype(np.float32)
            trace=RecordStream(a.output/'control'); proprio=RecordStream(a.output/'proprioception'); streams += [trace,proprio]
            depth_record=ArrayStream(a.output/'policy_depth.bin',(36,64)); streams.append(depth_record)
            rgb_record=ArrayStream(a.output/'head_rgb.bin',(240,320,3),dtype=np.uint8,units='RGB8'); streams.append(rgb_record)
            head_depth=ArrayStream(a.output/'head_depth.bin',(240,320)); streams.append(head_depth)
            evaluator=GroundTruthEvaluator(robot,a.output/'evaluation'); streams.append(evaluator.trace)
            audit=PhysicsAudit(a.output/'physics_audit',swept=True)
            for name,size in [('ego','320x240'),('overview','800x450')]:
                encoders.append(subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-n','-f','rawvideo',
                    '-pix_fmt','rgb24','-s',size,'-r','25','-i','pipe:0','-an','-c:v','libx264','-pix_fmt','yuv420p',str(a.output/(name+'.mp4'))],stdin=subprocess.PIPE))
            dt=a.physics_dt; policy_stride=round(.02/dt); video_stride=round(.04/dt); sequence=0; video_sequence=0
            for step in range(round(a.seconds/dt)):
                now=step*dt
                gyro=tensor(imu.data.ang_vel_b)[0].cpu().numpy().copy()
                acceleration=tensor(imu.data.lin_acc_b)[0].cpu().numpy().copy()
                gravity=attitude.update(now,gyro,acceleration)
                if step%policy_stride==0:
                    sequence+=1
                    depth=policy_sensor.capture()
                    depth_record.append(depth,now,sequence)
                    active='stand_onboard' if (now<a.stand_seconds or (a.stop_at is not None and now>=a.stop_at)) else 'parkour_onboard_preview_stair'
                    agent=agents[active]; agent.consume_depth(depth,now,sequence)
                    # Per-agent time resets on a real agent transition. Buffers persist, as upstream reset() is pass.
                    if last_row.get('agent')!=active:agent.last_policy_time=-1.
                    q=tensor(robot.data.joint_pos)[0].cpu().numpy().copy(); dq=tensor(robot.data.joint_vel)[0].cpu().numpy().copy()
                    velocity=np.array([a.speed,0.,a.yaw_rate],np.float32) if active!='stand_onboard' else np.zeros(3,np.float32)
                    packet={'timestamp':now,'joint_position':q,'joint_velocity':dq,'torso_gyro':gyro,
                            'projected_gravity':gravity,'velocity_command':velocity,'last_sent_position':command.copy()}
                    proprio.append({k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in packet.items()})
                    command,row=agent.infer(**packet); last_row=row
                    row.update({'joint_position':q.tolist(),'joint_velocity':dq.tolist(),'projected_gravity':gravity.tolist(),
                        'mode':active,'mpc_status':'NOT_USED_OFFICIAL_RELEASE','wbc_status':'NOT_USED_OFFICIAL_RELEASE',
                        'actuator_mode':'position_with_original_implicit_PD','gait_completed_steps':0})
                    trace.append(row)
                robot.actuators.target_command.set_position_index(value=torch.as_tensor(command,dtype=torch.float32,device=robot.device).unsqueeze(0))
                scene.write_data_to_sim(); env.unwrapped.sim.step(render=(step%video_stride==0)); scene.update(dt)
                steps+=1; evaluator.sample(now+dt); audit.sample(now+dt)
                if step%video_stride==0:
                    video_sequence+=1
                    rgb=np.ascontiguousarray(tensor(scene['ego_camera'].data.output['rgb'])[0].cpu().numpy())
                    dep=np.ascontiguousarray(tensor(scene['ego_camera'].data.output['distance_to_image_plane'])[0,:,:,0].cpu().numpy())
                    rgb_record.append(rgb,now+dt,video_sequence); head_depth.append(dep,now+dt,video_sequence)
                    encoders[0].stdin.write(rgb.tobytes())
                    overview=np.ascontiguousarray(tensor(scene['evidence_camera'].data.output['rgb'])[0].cpu().numpy())
                    encoders[1].stdin.write(overview.tobytes())
                if step%round(.5/dt)==0:
                    print('OFFICIAL',round(now,3),last_row.get('agent'),'depth_min_max',float(depth.min()),float(depth.max()),flush=True)
                # Sensor-derived protection only. Independent evaluator never controls the actor.
                if gravity[2]>-np.cos(.7):raise RuntimeError('IMU-derived tilt protection')
        except (Exception,KeyboardInterrupt) as error:
            failed={'type':type(error).__name__,'message':str(error),'traceback':traceback.format_exc()}; print(failed['traceback'],flush=True)
        finally:
            if audit:
                try:audit.close()
                except Exception as error:failed=failed or {'type':'AuditError','message':str(error)}
            for stream in streams:
                try:stream.close()
                except Exception as error:failed=failed or {'type':'EvidenceError','message':str(error)}
            for encoder in encoders:
                encoder.stdin.close()
                if encoder.wait(timeout=30):failed=failed or {'type':'VideoError','message':'ffmpeg failed'}
            evaluation=evaluator.summary() if evaluator else {}
            if 'policy_sensor' in locals():
                # Release custom ray meshes while their CUDA context is still alive.
                import warp as wp
                wp.synchronize(); policy_sensor.meshes.clear()
            env.close()
    summary={'scope':'Official public MLP release direct ONNX/PD reproduction on documented Newton backend adaptation',
        'run_id':a.output.name,'seed':a.seed,'started_utc':started,'ended_utc':datetime.now(timezone.utc).isoformat(),
        'seconds_completed':steps*a.physics_dt,'failure':failed,'evaluation':evaluation,
        'launch_provenance_sha256':provenance_hash,'mission':config['mission'],
        'controller_declared_complete':False,'mission_tasks_01_07_pass':False,'full_official_MoE_reproduction':False}
    (a.output/'summary.json').write_text(json.dumps(summary,indent=2)+'\n'); print(json.dumps(summary),flush=True)
    if failed:raise SystemExit(1)


if __name__=='__main__':main()
