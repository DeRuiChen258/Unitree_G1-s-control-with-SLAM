"""Read-only reuse of the user's G1_run controller/loop, with physical and full-body evidence.

This compatibility benchmark preserves the original ONNX, observation history,
PD gains, action scaling, robot XML and physics step order. It adds observers
only; no stance offset, hidden support force, automatic reset or new controller.
"""
import argparse
from datetime import datetime,timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT.parent/'Action/G1_run'
sys.path.insert(0,str(ROOT))
sys.dont_write_bytecode=True


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=8.)
    parser.add_argument('--speed',type=float,default=2.)
    a=parser.parse_args();a.output=a.output.resolve()
    import numpy as np
    if a.output.exists() or not np.isfinite([a.seconds,a.speed]).all() or a.seconds<=0:
        parser.error('New output path and finite positive duration required')
    a.output.mkdir(parents=True)
    sys.path.insert(0,str(SOURCE/'scripts'))
    import g1_onnx_play as original
    import mujoco as mj
    from evaluation.joints import JointLimitAudit
    from evaluation.support_contact import SoleSupportClassifier
    args=original.parse_args(['--deploy-dir',str(SOURCE/'deploy/g1_deploy'),'--model','g1_run.onnx',
        '--config','g1_amp.yaml','--cmd-vx',str(a.speed),'--duration',str(a.seconds)])
    module,controller,config_path=original.build_controller(args,SOURCE/'deploy/g1_deploy')
    m,d=controller.model,controller.data
    if controller.ort_session.get_inputs()[0].shape!=[1,384]:raise ValueError('Original G1_run observation ABI changed')
    sources={str(p.relative_to(SOURCE)):sha(p) for p in SOURCE.rglob('*') if p.is_file()
        and p.suffix.lower() in ['.py','.yaml','.onnx','.xml','.stl','.cpp','.hpp']}
    names=list(controller.config.joint_names_mujoco)
    joints=[m.joint(n).id for n in names];qadr=np.array(controller.joint_qpos_addrs);vadr=np.array(controller.joint_qvel_addrs)
    actuators=np.array(controller.actuator_ids)
    effort=np.maximum(abs(m.actuator_ctrlrange[actuators,0]),abs(m.actuator_ctrlrange[actuators,1]))
    if not np.allclose(m.actuator_gear[actuators,0],1.):raise ValueError('Unreviewed motor gear')
    vendor=json.loads((ROOT/'configs/hiking_official_release.json').read_text())
    velocity=np.array([vendor['velocity_limit_sim'][vendor['sim_joint_names'].index(n)] for n in names])
    limits=JointLimitAudit(names,m.jnt_range[joints],velocity,effort,.001)
    sole=SoleSupportClassifier(m)
    feet=[m.body(n).id for n in ['left_ankle_roll_link','right_ankle_roll_link']]
    floor=m.geom('floor').id
    manifest={'scope':__doc__,'source_root':str(SOURCE),'source_sha256':sources,
        'source_config':str(config_path),'source_config_sha256':sha(config_path),
        'policy_sha256':sha(controller.policy_path),'actor_shape':[1,384],'history_frames':4,
        'requested_speed_mps':a.speed,'requested_seconds':a.seconds,'physics_dt_s':controller.sim_dt,
        'policy_dt_s':controller.config.control_dt,'joint_order':names,'joint_position_limits_rad':m.jnt_range[joints].tolist(),
        'joint_velocity_limits_radps':velocity.tolist(),'actuator_torque_limits_Nm':effort.tolist(),
        'position_tolerance_rad':.001,'penetration_limit_m':.004,'fall_tilt_limit_rad':.7,
        'velocity_limit_source':'Named G1 vendor values in official public G1 release',
        'upstream_initialization_physics_steps':1,'upstream_initial_time_s':float(d.time),
        'body_video':'body.mp4','camera_scope':'Observer only; follows original root with source XML camera angles',
        'controller_original':True,'reset_on_fall':False,'external_support_forces':False,
        'vision_fusion_acceptance':False,'full_task_acceptance':False,
        'python':sys.executable,'mujoco_version':mj.__version__,'started_utc':datetime.now(timezone.utc).isoformat()}
    (a.output/'launch_manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    # Recording framebuffer/camera settings do not alter physical model parameters.
    m.vis.global_.offwidth=960;m.vis.global_.offheight=540
    renderer=mj.Renderer(m,height=540,width=960);render_data=mj.MjData(m)
    camera=mj.MjvCamera();camera.distance=3.;camera.elevation=float(m.vis.global_.elevation);camera.azimuth=float(m.vis.global_.azimuth)
    encoder=subprocess.Popen(['ffmpeg','-hide_banner','-loglevel','error','-n','-f','rawvideo','-pix_fmt','rgb24',
        '-s','960x540','-r','25','-i','pipe:0','-an','-c:v','libx264','-pix_fmt','yuv420p',str(a.output/'body.mp4')],stdin=subprocess.PIPE)
    started_time=float(d.time);rows=[];contacts_bad=0;max_pen=0.;max_tilt=0.;frame_times=[]
    original_step=mj.mj_step;original_observation=original.policy_observation
    physics_file=(a.output/'physics.jsonl').open('x');policy_file=(a.output/'policy_inputs.jsonl').open('x')
    def observation(*inputs):
        obs=original_observation(*inputs)
        policy_file.write(json.dumps({'timestamp':float(d.time-started_time),'actor_input':obs[0].tolist(),
            'sha256':hashlib.sha256(obs.tobytes()).hexdigest()},separators=(',',':'))+'\n')
        return obs
    original.policy_observation=observation
    def sample_step(model,data,*extra,**kwargs):
        nonlocal contacts_bad,max_pen,max_tilt
        original_step(model,data,*extra,**kwargs)
        timestamp=float(data.time-started_time)
        limits.sample(timestamp,data.qpos[qadr],data.qvel[vadr],data.qfrc_actuator[vadr])
        if np.any(data.xfrc_applied) or np.any(data.qfrc_applied):raise RuntimeError('Unexpected external support force')
        q=data.qpos[3:7];tilt=float(np.arccos(np.clip(1.-2.*(q[1]**2+q[2]**2),-1.,1.)));max_tilt=max(max_tilt,tilt)
        bad=[];foot_load=np.zeros(2);contact_rows=[]
        for i in range(data.ncon):
            contact=data.contact[i];ga,gb=map(int,contact.geom);force=np.zeros(6);mj.mj_contactForce(model,data,i,force)
            normal=np.array(contact.frame[:3]);world_force=np.array(contact.frame).reshape(3,3).T@force[:3]
            foot=ga if model.geom_bodyid[ga] in feet else gb if model.geom_bodyid[gb] in feet else None
            world=gb if foot==ga else ga
            allowed=False;detail={}
            if foot is not None and world==floor:
                sign=1. if foot==gb else -1.
                up=data.xmat[model.geom_bodyid[foot]].reshape(3,3)[:,2]
                allowed,detail=sole.classify(foot,world,contact.pos,sign*normal,data.geom_xpos,data.geom_xmat,up)
                foot_load[feet.index(model.geom_bodyid[foot])]+=max(0.,sign*world_force[2])
            penetration=max(0.,-float(contact.dist));max_pen=max(max_pen,penetration)
            if not allowed and (penetration>.0005 or np.linalg.norm(world_force)>1.):bad.append(i)
            contact_rows.append({'geoms':[ga,gb],'bodies':[mj.mj_id2name(model,mj.mjtObj.mjOBJ_BODY,int(model.geom_bodyid[g])) for g in [ga,gb]],
                'penetration_m':penetration,'force_world_N':world_force.tolist(),'allowed_sole_support':bool(allowed),'classification':detail})
        contacts_bad+=bool(bad)
        # Kinematic observer copy gives completed-step foot poses without modifying the plant.
        mj.mj_copyData(render_data,model,data);mj.mj_kinematics(model,render_data)
        ankle=render_data.xpos[feet].copy()
        yaw=float(np.arctan2(2*(q[0]*q[3]+q[1]*q[2]),1-2*(q[2]**2+q[3]**2)))
        lateral=np.array([-np.sin(yaw),np.cos(yaw),0.]);width=float((ankle[0]-ankle[1])@lateral)
        row={'timestamp':timestamp,'base_position':data.qpos[:3].tolist(),'base_quaternion_wxyz':q.tolist(),
            'base_velocity':data.qvel[:3].tolist(),'tilt_rad':tilt,'joint_position':data.qpos[qadr].tolist(),
            'joint_velocity':data.qvel[vadr].tolist(),'actual_actuator_torque':data.qfrc_actuator[vadr].tolist(),
            'ankle_position_world':ankle.tolist(),'signed_lateral_ankle_separation_m':width,'foot_load_N':foot_load.tolist(),
            'forbidden_contact':bool(bad),'contacts':contact_rows}
        physics_file.write(json.dumps(row,allow_nan=False,separators=(',',':'))+'\n');rows.append(row)
        if (len(rows)-1)%round(.04/controller.sim_dt)==0:
            camera.lookat[:]=data.qpos[:3]
            renderer.update_scene(render_data,camera=camera);encoder.stdin.write(renderer.render().tobytes());frame_times.append(timestamp)
    mj.mj_step=sample_step
    failure=None;original_metrics=None
    try:
        metrics=original.run_headless(module,controller,args);original_metrics=original.summarise(metrics,args)
    except BaseException as error:
        failure={'type':type(error).__name__,'message':str(error)}
        raise
    finally:
        mj.mj_step=original_step;original.policy_observation=original_observation
        physics_file.close();policy_file.close();encoder.stdin.close();video_code=encoder.wait(timeout=30);renderer.close()
        window=[r for r in rows if 3.-1e-8<=r['timestamp']<=7.+1e-8]
        actual_speed=((window[-1]['base_position'][0]-window[0]['base_position'][0])/(window[-1]['timestamp']-window[0]['timestamp'])) if len(window)>1 else None
        stable=[r for r in rows if r['timestamp']>=1.]
        widths=[r['signed_lateral_ankle_separation_m'] for r in stable]
        stance=[r['signed_lateral_ankle_separation_m'] for r in stable if min(r['foot_load_N'])>5.]
        report={'scope':'G1_run original-loop compatibility / stance / physical observer benchmark; not autonomous vision task acceptance',
            'failure':failure,'original_metrics':original_metrics,'physics_steps':len(rows),'reset_count':0,
            'actual_speed_window_s':[3.,7.],'actual_forward_speed_mps':actual_speed,'joint_limits':limits.summary(),
            'maximum_penetration_m':max_pen,'forbidden_contact_steps':contacts_bad,'maximum_tilt_rad':max_tilt,
            'stance_metric':'Left minus right ankle origin projected onto pelvis yaw lateral axis; positive means left foot stays left',
            'minimum_lateral_ankle_separation_m':min(widths) if widths else None,
            'median_lateral_ankle_separation_m':float(np.median(widths)) if widths else None,
            'median_loaded_double_support_width_m':float(np.median(stance)) if stance else None,
            'video_encoder_exit':video_code,'video_frame_times_s':frame_times,
            'source_files_unchanged':all(sha(SOURCE/p)==v for p,v in sources.items()),
            'swept_collision_proof':False,'full_motion_acceptance':False,'vision_fusion_acceptance':False,
            'ended_utc':datetime.now(timezone.utc).isoformat()}
        (a.output/'result.json').write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report),flush=True)


if __name__=='__main__':main()
