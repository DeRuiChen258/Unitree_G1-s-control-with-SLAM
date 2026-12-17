"""Reuse the user's frozen Whole_body_control StairCourse with read-only audit.

This is a reference benchmark with the upstream known terrain/state interfaces.
It is not the sensor-only Visual controller and cannot pass autonomous missions.
"""
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import sys
import traceback

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT))
sys.dont_write_bytecode=True
os.environ.setdefault('MUJOCO_GL','egl')


def digest(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()


class ReferenceAudit:
    def __init__(self,robot,output):
        import mujoco as mj
        import numpy as np
        from evaluation.joints import JointLimitAudit
        from evaluation.support_contact import SoleSupportClassifier
        self.mj=mj;self.np=np;self.robot=robot;self.output=output
        m=robot.model
        if not np.allclose(m.actuator_gear[:,0],1.):raise ValueError('Unreviewed reference motor gear')
        vendor=json.loads((ROOT/'configs/hiking_official_release.json').read_text())
        velocity=[vendor['velocity_limit_sim'][vendor['sim_joint_names'].index(n)] for n in robot.names]
        effort=np.max(abs(robot.motor_limits),axis=1)
        self.joints=JointLimitAudit(robot.names,robot.joint_limits,velocity,effort,.001)
        self.sole=SoleSupportClassifier(m);self.root_q=int(m.jnt_qposadr[np.flatnonzero(m.jnt_type==mj.mjtJoint.mjJNT_FREE)[0]])
        self.robot_geoms=set(np.flatnonzero(m.body_rootid[m.geom_bodyid]==robot.root))
        self.steps=0;self.max_pen=0.;self.max_tilt=0.;self.bad_steps=0;self.self_steps=0;self.unreviewed_steps=0;self.external_peak=0.
        self.stream=(output/'physics.jsonl').open('x')
        mj.mj_saveModel(m,str(output/'model.mjb'))
        (output/'physics_schema.json').write_text(json.dumps({'joint_names':robot.names,
            'position_limits_rad':robot.joint_limits.tolist(),'vendor_velocity_limits_radps':velocity,
            'effort_limits_Nm':effort.tolist(),'geometry_names':[mj.mj_id2name(m,mj.mjtObj.mjOBJ_GEOM,i) for i in range(m.ngeom)],
            'scope':'Observer only, after every original physics step; no swept-volume proof'},indent=2)+'\n')

    def sample(self):
        np=self.np;mj=self.mj;r=self.robot;m=r.model;d=r.data
        before=tuple(v.tobytes() for v in [d.qpos,d.qvel,d.ctrl,d.xfrc_applied,d.qfrc_applied])
        self.steps+=1;self.joints.sample(d.time,d.qpos[r.qi],d.qvel[r.vi],d.qfrc_actuator[r.vi]+d.qfrc_applied[r.vi])
        quat=d.qpos[self.root_q+3:self.root_q+7]
        tilt=float(np.arccos(np.clip(1.-2*(quat[1]**2+quat[2]**2),-1.,1.)))
        self.max_tilt=max(self.max_tilt,tilt)
        external=max(float(np.max(abs(d.xfrc_applied),initial=0.)),float(np.max(abs(d.qfrc_applied),initial=0.)))
        self.external_peak=max(self.external_peak,external)
        contacts=[];bad=False;self_bad=False;unreviewed_step=False
        for i in range(d.ncon):
            ct=d.contact[i];ga,gb=map(int,ct.geom);force=np.zeros(6);mj.mj_contactForce(m,d,i,force)
            frame=np.asarray(ct.frame).reshape(3,3);world_force=frame.T@force[:3]
            pen=max(0.,-float(ct.dist));self.max_pen=max(self.max_pen,pen)
            loaded=pen>.0005 or np.linalg.norm(world_force)>1.
            ra,rb=ga in self.robot_geoms,gb in self.robot_geoms
            foot=ga if int(m.geom_bodyid[ga]) in r.feet else gb if int(m.geom_bodyid[gb]) in r.feet else None
            allowed=False;detail={};unreviewed=False
            if ra!=rb and foot is not None:
                world=gb if foot==ga else ga;sign=1. if foot==gb else -1.
                foot_up=d.xmat[int(m.geom_bodyid[foot])].reshape(3,3)[:,2]
                allowed,detail=self.sole.classify(foot,world,ct.pos,sign*frame[0],d.geom_xpos,d.geom_xmat,foot_up)
                unreviewed=int(m.geom_type[foot]) not in [int(mj.mjtGeom.mjGEOM_BOX),int(mj.mjtGeom.mjGEOM_SPHERE)]
                if unreviewed:detail={'reason':'Unreviewed mesh/capsule sole feature; prevents physics acceptance'}
            bad|=bool(loaded and not allowed and not unreviewed and (ra or rb));self_bad|=bool(loaded and ra and rb)
            unreviewed_step|=bool(loaded and unreviewed)
            contacts.append({'geoms':[ga,gb],'penetration_m':pen,'force_world_N':world_force.tolist(),
                'allowed_sole_support':bool(allowed),'classification':detail,'unreviewed':bool(unreviewed),'loaded':bool(loaded)})
        self.bad_steps+=bad;self.self_steps+=self_bad;self.unreviewed_steps+=unreviewed_step
        self.stream.write(json.dumps({'timestamp':float(d.time),'root_position_world':d.qpos[self.root_q:self.root_q+3].tolist(),
            'root_quaternion_wxyz':quat.tolist(),'tilt_rad':tilt,'joint_position':d.qpos[r.qi].tolist(),
            'joint_velocity':d.qvel[r.vi].tolist(),'actual_actuator_torque':d.qfrc_actuator[r.vi].tolist(),
            'forbidden_contact':bool(bad),'self_contact':bool(self_bad),'external_force_peak':external,'contacts':contacts},separators=(',',':'),allow_nan=False)+'\n')
        if before!=tuple(v.tobytes() for v in [d.qpos,d.qvel,d.ctrl,d.xfrc_applied,d.qfrc_applied]):
            raise RuntimeError('Reference observer changed physical state or command')
        if self.steps%400==0:
            print('REFERENCE_PHYSICS',round(float(d.time),3),'root',d.qpos[self.root_q:self.root_q+3].round(3).tolist(),
                'max_pen_mm',round(self.max_pen*1000.,3),'forbidden_steps',self.bad_steps,flush=True)

    def close(self):
        self.stream.close()
        return {'physics_steps':self.steps,'joint_limits':self.joints.summary(),'maximum_penetration_m':self.max_pen,
            'max_tilt_rad':self.max_tilt,'forbidden_contact_steps':self.bad_steps,'self_contact_steps':self.self_steps,
            'unreviewed_sole_contact_steps':self.unreviewed_steps,
            'external_force_peak':self.external_peak,'observer_state_command_unchanged':True,'swept_audit':False}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--seed',type=int,default=42)
    p.add_argument('--seconds',type=float,default=100.)
    a=p.parse_args();a.output=a.output.resolve()
    import math
    if a.output.exists() or not math.isfinite(a.seconds) or a.seconds<=0:p.error('New output and positive finite duration required')
    manifest=json.loads((ROOT/'configs/whole_body_control_source.json').read_text());source=ROOT/manifest['snapshot']
    def verified():return all(digest(source/name)==sha for name,sha in manifest['files_sha256'].items())
    if not verified():raise ValueError('Frozen WBC reference changed')
    os.environ['UNITREE_ACTION_ROOT']=str(ROOT.parents[1]/'Action_research'/'Action')
    sys.path.insert(0,str(source/'src'))
    from g1_wbc import experiment as original
    import mujoco as mj
    import yaml
    a.output.mkdir(parents=True)
    thresholds=yaml.safe_load((ROOT/'configs/acceptance.yaml').read_text())['physics_thresholds']
    config=original.read_config(source/'configs/complex_terrain.yaml')
    (a.output/'launch_manifest.json').write_text(json.dumps({'source':manifest,'configuration':config,
        'seed':a.seed,'requested_seconds':a.seconds,'python':sys.executable,'mujoco_version':mj.__version__,
        'launcher_sha256':digest(__file__),'thresholds':thresholds,'started_utc':datetime.now(timezone.utc).isoformat(),
        'scope':'Unmodified original StairCourse/config/terrain/physics. Known-terrain benchmark only; not autonomous RGB-D or Isaac Lab acceptance.'},indent=2)+'\n')
    audits=[];original_robot=original.Robot;original_step=mj.mj_step
    def observed_robot(*args,**kwargs):
        robot=original_robot(*args,**kwargs);audits.append(ReferenceAudit(robot,a.output));return robot
    def observed_step(model,data,*args,**kwargs):
        original_step(model,data,*args,**kwargs)
        for observer in audits:
            if model is observer.robot.model and data is observer.robot.data:observer.sample()
    original.Robot=observed_robot;mj.mj_step=observed_step
    failure=None;metrics=None;physics=None
    try:metrics=original.run('rough_terrain',a.output,config,'course',seed=a.seed,duration=a.seconds,video=True)
    except BaseException as error:
        failure={'type':type(error).__name__,'message':str(error),'traceback':traceback.format_exc()}
        print(failure['traceback'],flush=True)
    finally:
        original.Robot=original_robot;mj.mj_step=original_step
        if audits:physics=audits[0].close()
        result={'scope':__doc__,'failure':failure,'upstream_success':bool(metrics and metrics['success']),
            'source_unchanged':verified(),'physics':physics,'full_visual_mission_acceptance':False,
            'ended_utc':datetime.now(timezone.utc).isoformat()}
        if physics:
            result['narrow_physics_pass']=bool(physics['physics_steps'] and physics['joint_limits']['pass_limits']
                and physics['maximum_penetration_m']<=thresholds['penetration_m']
                and physics['max_tilt_rad']<=thresholds['fall_tilt_rad'] and not physics['forbidden_contact_steps'] and not physics['unreviewed_sole_contact_steps'] and not physics['external_force_peak'])
        (a.output/'independent_reference_evaluation.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result),flush=True)
    if failure:raise SystemExit(1)


if __name__=='__main__':main()
