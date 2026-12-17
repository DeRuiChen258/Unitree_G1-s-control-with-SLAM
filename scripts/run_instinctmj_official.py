"""Run the author's original InstinctMJ play workflow with local asset paths and full-body video.

No controller reimplementation: original environment, matching checkpoint, network,
observations, physics and policy loop remain owned by the upstream play script.
This is an upstream locomotion benchmark, not autonomous navigation acceptance.
"""
import argparse
from datetime import datetime,timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import traceback

ROOT=Path(__file__).resolve().parents[1]


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--steps',type=int,default=400)
    parser.add_argument('--seed',type=int,default=702)
    parser.add_argument('--export-onnx',action='store_true')
    parser.add_argument('--capture-policy',action='store_true',help='Record up to 40 actual allowed policy input/output frames for independent inference parity')
    parser.add_argument('--terrain',choices=['original','stairs15','stairs15-boxes'],default='original')
    parser.add_argument('--direction',choices=['up','down'],default='down')
    parser.add_argument('--physics-audit',action='store_true')
    parser.add_argument('--joint-reference-limits',action='store_true',help='Separate deployment comparison: original mjlab action clip using original asset soft joint limits')
    a=parser.parse_args();a.output=a.output.resolve()
    if a.output.exists() or a.steps<=0:parser.error('New output directory and positive steps required')
    a.output.mkdir(parents=True)
    release=ROOT/'.deps/instinctmj_release'
    manifest=json.loads((release/'download_manifest.json').read_text())
    for item in manifest['files']:
        if digest(ROOT/item['path'])!=item['sha256']:raise ValueError('Release hash changed: '+item['path'])
    import instinct_mj.scripts.instinct_rl.play as play
    from mjlab.viewer.viewer_config import ViewerConfig
    import importlib.metadata as metadata
    original_load=play.load_env_cfg
    original_agent_load=play.load_instinct_rl_cfg
    import copy
    import yaml
    published_agent=yaml.safe_load((release/'params/agent.yaml').read_text())
    published_normalizers=published_agent.get('normalizers',{})
    factory_agent=original_agent_load('Instinct-Parkour-Target-Amp-G1-Play-v0')
    normalization_restoration={'factory_default':copy.deepcopy(factory_agent.normalizers),
        'published_checkpoint_parameters':copy.deepcopy(published_normalizers),
        'source_sha256':digest(release/'params/agent.yaml'),
        'reason':'Current task factory omits normalizers present in the published training parameters/checkpoint'}
    def load_agent_cfg(*args,**kwargs):
        cfg=original_agent_load(*args,**kwargs)
        cfg.normalizers=copy.deepcopy(published_normalizers)
        return cfg
    play.load_instinct_rl_cfg=load_agent_cfg
    path_rewrites=[];terrain_changes={}
    def load_env_cfg(*args,**kwargs):
        cfg=original_load(*args,**kwargs)
        cfg.seed=a.seed
        if a.joint_reference_limits:
            import mujoco as mj
            reference=ROOT/'results/runs/instinctmj_stairs15_boxes_down_seed702_v4/physics_audit/model.mjb'
            model=mj.MjModel.from_binary_path(str(reference))
            factor=float(cfg.scene.entities['robot'].articulation.soft_joint_pos_limit_factor)
            clip={}
            for joint in range(model.njnt):
                if int(model.jnt_type[joint])!=int(mj.mjtJoint.mjJNT_HINGE):continue
                name=mj.mj_id2name(model,mj.mjtObj.mjOBJ_JOINT,joint).rsplit('/',1)[-1]
                lo,hi=map(float,model.jnt_range[joint]);middle=.5*(lo+hi);radius=.5*(hi-lo)*factor
                clip[name]=(middle-radius,middle+radius)
            cfg.actions['joint_pos'].clip=clip
            terrain_changes['deployment_joint_reference_limits']={'source':'Original mjlab JointPositionActionCfg.clip',
                'asset_soft_joint_pos_limit_factor':factor,'clip_rad':clip,'reference_model_sha256':digest(reference),
                'raw_checkpoint_and_network_unchanged':True,'scope':'Separate deployment safety profile; not unmodified raw-policy reproduction'}
        if a.terrain in ['stairs15','stairs15-boxes']:
            gen=cfg.scene.terrain.terrain_generator
            stair=copy.deepcopy(gen.sub_terrains['pyramid_stairs'])
            stair.step_height_range=(.15,.15);stair.step_width=.4;stair.proportion=1.
            stair.wall_prob=[0.,0.,0.,0.];stair.perlin_cfg.noise_scale=0.
            if a.terrain=='stairs15-boxes':
                from mjlab.terrains.primitive_terrains import BoxPyramidStairsTerrainCfg
                stair=BoxPyramidStairsTerrainCfg(proportion=1.,step_height_range=(.15,.15),step_width=.4,
                    platform_width=2.5,border_width=1.,flat_patch_sampling=copy.deepcopy(stair.flat_patch_sampling))
            gen.sub_terrains={'pyramid_stairs':stair};gen.num_rows=1;gen.num_cols=1
            gen.curriculum=False;gen.seed=a.seed
            command=cfg.commands['base_velocity']
            command.velocity_ranges={name:value for name,value in command.velocity_ranges.items() if name in gen.sub_terrains}
            command.random_velocity_terrain=[name for name in command.random_velocity_terrain if name in gen.sub_terrains]
            if a.terrain=='stairs15-boxes':
                command.random_velocity_terrain=['pyramid_stairs'];command.rel_standing_envs=0.
                command.ranges.lin_vel_x=(.6,.6);command.ranges.lin_vel_y=(0.,0.);command.ranges.ang_vel_z=(0.,0.)
                command.velocity_ranges['pyramid_stairs']={'lin_vel_x':(.6,.6),'lin_vel_y':(0.,0.),'ang_vel_z':(0.,0.)}
                standing=json.loads((ROOT/'configs/instinctmj_standing_geometry.json').read_text())
                height=standing['nominal_root_height_above_support_m']
                cfg.scene.entities['robot'].init_state.pos=(0.,0.,height)
                cfg.events['reset_base'].params['velocity_range']={name:(0.,0.) for name in ['x','y','z','roll','pitch','yaw']}
                terrain_changes['legal_reset_geometry']=standing
                terrain_changes['operator_command_mps_radps']=[.6,0.,0.]
                if a.direction=='up':
                    count=max(0,int((min(gen.size)-2*stair.border_width-stair.platform_width)/(2*stair.step_width)))
                    peak=(count+1)*.15
                    cfg.scene.entities['robot'].init_state.pos=(-3.7,0.,height-peak)
                    terrain_changes['legal_reset_offset_from_peak_origin_m']=[-3.7,0.,height-peak]
            if set(command.velocity_ranges)!=set(gen.sub_terrains):raise ValueError('Terrain/velocity registry mismatch')
            cfg.scene.terrain.max_init_terrain_level=0
            cfg.auto_reset=False;cfg.episode_length_s=a.steps*.02+.5
            cfg.sim.nconmax=512;cfg.sim.njmax=2048
            terrain_changes.update({'source_subterrain':'pyramid_stairs','step_height_range_m':[.15,.15],
                'step_width_m':.4,'perlin_noise_scale':0.,'wall_prob':[0.,0.,0.,0.],'grid':[1,1],
                'auto_reset':False,'nconmax':512,'njmax':2048,
                'velocity_registry_keys':list(command.velocity_ranges),'random_velocity_terrain':command.random_velocity_terrain,
                'collision_geometry':'mjlab original BoxPyramidStairsTerrainCfg' if a.terrain=='stairs15-boxes' else 'original heightfield',
                'direction':a.direction,'velocity_command_scope':'Operator benchmark' if a.terrain=='stairs15-boxes' else 'Original target generator',
                'capacity_reason':'Compiled single-pyramid reference pose has 226 contacts before the legal environment reset; no contacts are disabled',
                'purpose':'Controlled 15cm stair development using original terrain generator and policy'})
        for sensor in cfg.scene.sensors:
            for motion in getattr(sensor,'motion_buffers',{}).values():
                new=release/'parkour_motion_reference'
                path_rewrites.append({'source':str(motion.path),'local':str(new)})
                motion.path=str(new)
                motion.filtered_motion_selection_filepath=str(new/'parkour_motion_without_run.yaml')
        # Recording-only camera tracks the root and keeps head, hands and both feet in frame.
        cfg.viewer.origin_type=ViewerConfig.OriginType.ASSET_ROOT
        cfg.viewer.entity_name='robot';cfg.viewer.body_name=None
        cfg.viewer.distance=3.2;cfg.viewer.elevation=-15.;cfg.viewer.azimuth=135.;cfg.viewer.fovy=45.
        return cfg
    play.load_env_cfg=load_env_cfg
    original_rollout=play._run_headless_rollout
    observer={'control_steps':0,'reset_events':[],'terminal_events':[]}
    def observed_rollout(env,policy,*,num_steps):
        # The original loop still owns policy inference and env.step. This proxy
        # records returned values only; evaluator state is never fed to policy.
        robot=env._vec_env.unwrapped.scene['robot']
        base_env=env._vec_env.unwrapped
        audit=None;original_step=base_env.sim.step
        if a.physics_audit:
            sys.path.insert(0,str(ROOT))
            from evaluation.instinctmj_audit import InstinctMjAudit
            vendor=json.loads((ROOT/'configs/hiking_official_release.json').read_text())
            audit=InstinctMjAudit(base_env.sim,a.output/'physics_audit',
                dict(zip(vendor['sim_joint_names'],vendor['velocity_limit_sim'])),
                dict(zip(vendor['sim_joint_names'],vendor['effort_limit_sim'])))
            def sample_step():
                original_step();audit.sample()
            base_env.sim.step=sample_step
        observer['joint_names']=list(robot.joint_names)
        joint_action=base_env.action_manager.get_term('joint_pos')
        observer['action_joint_names']=list(joint_action.target_names)
        observer['actor_terms']=list(env._vec_env.unwrapped.observation_manager.active_terms['policy'])
        observer['observation_format']=env._vec_env.get_obs_format()['policy']
        def values(tensor):return tensor.detach().cpu().tolist() if hasattr(tensor,'detach') else tensor
        observer['action_scale']=values(joint_action.scale);observer['action_offset']=values(joint_action.offset)
        captures=[]
        def observed_policy(observations):
            sample=None
            if a.capture_policy and len(captures)<40:sample=observations.detach().cpu().numpy().copy()
            actions=policy(observations)
            if sample is not None:captures.append((sample,actions.detach().cpu().numpy().copy()))
            return actions
        with (a.output/'rollout_observer.jsonl').open('x') as stream:
            class ObservedEnv:
                def __getattr__(self,name):return getattr(env,name)
                def step(self,actions):
                    result=env.step(actions)
                    observer['control_steps']+=1
                    done=values(result[2])
                    if any(done):
                        target='reset_events' if base_env.cfg.auto_reset else 'terminal_events'
                        observer[target].append({'control_step':observer['control_steps'],'done':done})
                    row={'control_step':observer['control_steps'],
                        'elapsed_control_time_s':observer['control_steps']*float(env._vec_env.unwrapped.step_dt),
                        'done_or_reset':done,'action':values(actions),
                        'root_position_world':values(robot.data.root_link_pos_w),
                        'root_quaternion_wxyz':values(robot.data.root_link_quat_w),
                        'root_velocity_world':values(robot.data.root_link_lin_vel_w),
                        'joint_position':values(robot.data.joint_pos),'joint_velocity':values(robot.data.joint_vel)}
                    row['velocity_command']=values(base_env.command_manager.get_command('base_velocity'))
                    row['joint_position_target']=values(joint_action._processed_actions)
                    stream.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n')
                    if any(done) and not base_env.cfg.auto_reset:
                        stream.flush();raise RuntimeError('Original environment terminated; no automatic reset or next step permitted')
                    if observer['control_steps']%50==0:
                        stream.flush();print('RECORDED_CONTROL',observer['control_steps'],'done',done,flush=True)
                    return result
            try:original_rollout(ObservedEnv(),observed_policy,num_steps=num_steps)
            except BaseException:
                # Upstream closes the recorder only after a normal rollout.
                # A terminal/failure must also flush its continuous partial MP4.
                env.close()
                raise
            finally:
                base_env.sim.step=original_step
                if audit:observer['physics_audit']=audit.close()
                if captures:
                    import numpy as np
                    target=a.output/'original_policy_frames.npz'
                    np.savez_compressed(target,observations=np.stack([r[0] for r in captures]),raw_actions=np.stack([r[1] for r in captures]))
                    observer['policy_parity_frames']={'path':target.name,'sha256':digest(target),'count':len(captures),
                        'scope':'Actual policy group only; no critic, geometry, evaluator state or resynthesized observations'}
    play._run_headless_rollout=observed_rollout
    task='Instinct-Parkour-Target-Amp-G1-Play-v0'
    cfg=play.PlayConfig(load_run=str(release),checkpoint_file=str(release/'model_57000.pt'),num_envs=1,
        device='cuda:0',viewer='none',max_steps=a.steps,video=True,video_length=a.steps,
        video_dir=str(a.output/'videos'),video_height=540,video_width=960,
        export_onnx=a.export_onnx,onnx_output_dir=str(a.output/'exported'))
    repos={}
    for name in ['InstinctMJ','mjlab']:
        path=ROOT/'.deps'/name
        repos[name]={'commit':subprocess.check_output(['git','-C',str(path),'rev-parse','HEAD'],text=True).strip(),
            'tracked_worktree_status':subprocess.check_output(['git','-C',str(path),'status','--porcelain','--untracked-files=no'],text=True).strip()}
    report={'scope':__doc__,'task':task,'seed':a.seed,'requested_control_steps':a.steps,
        'source_repositories':repos,'uv_lock_sha256':digest(ROOT/'.deps/InstinctMJ/uv.lock'),
        'release_manifest':manifest,'python':sys.executable,
        'packages':{name:metadata.version(name) for name in ['torch','mjlab','mujoco','mujoco-warp','warp-lang','instinct-rl']},
        'recording_camera':{'kind':'ASSET_ROOT','distance_m':3.2,'elevation_deg':-15.,'azimuth_deg':135.,'fovy_deg':45.,'width':960,'height':540},
        'upstream_play_sha256':digest(play.__file__),
        'local_launcher_sha256':digest(__file__),
        'published_agent_parameter_restoration':normalization_restoration,
        'terrain_profile':a.terrain,'terrain_customization':terrain_changes,'physics_audit_requested':a.physics_audit,
        'full_task_acceptance':False,'started_utc':datetime.now(timezone.utc).isoformat()}
    (a.output/'launch_manifest.json').write_text(json.dumps(report,indent=2)+'\n')
    try:
        play.run_play(task,cfg)
        report['upstream_exit_success']=True
    except BaseException as error:
        report['upstream_exit_success']=False
        report['failure']={'type':type(error).__name__,'message':str(error),'traceback':traceback.format_exc()}
        raise
    finally:
        report['dataset_path_rewrites']=path_rewrites
        report['ended_utc']=datetime.now(timezone.utc).isoformat()
        report['control_step_observer']=observer
        report['observer_scope']='Read-only completed control-step state and reset events. Every-physics-step collision/limit acceptance remains separate.'
        (a.output/'run_result.json').write_text(json.dumps(report,indent=2)+'\n')


if __name__=='__main__':main()
