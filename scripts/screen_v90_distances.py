"""Offline fixed-course distance calibration. No live camera, no acceptance claims.
Only v90 position observations are reused. The simulator integrates commanded
torques and recomputes all proprioception, original preview and WBC at 200 Hz.
"""
import argparse, json, os, sys, time, multiprocessing as mp
from pathlib import Path
import numpy as np
from run_original_case_visual import ROOT, make_world, refresh_sample_state
import mujoco as mj
from visual_runtime.original_case_controller import OriginalCaseVisionController
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import source_posture

class Fixed(OriginalCaseStairSequence):
    def _observed_goal(self,position,side,*args):
        return self.record(self.rows[0][side])
    def record(self,p):
        return self.gait._local(p['own_cad_foot_reference']),p.copy()
    def _new_treads(self,state,model,terrain,now,goals):
        return [self.record(p) for p in self.rows.get(round(now/self.dt),[])
                if p['source_event_index']>=len(goals)]
    def _refine_next_position(self,state,model,terrain,now):
        tick=round(now/self.dt)
        for p in self.rows.get(tick,[]):
            if p['component']=='original_case_visual_position_update':
                self.replace(p['source_event_index'],self.record(p)[0])
        for i,delta in self.changes.get(tick,[]):
            self.replace(i,self.goals[i]+np.array(delta))
    def replace(self,i,goal):
        engine=self.gait.engine
        a,b,s,_=engine.events[i]
        if engine.clock>=a:raise ValueError('late target')
        engine.events[i]=(a,b,s,goal.copy())
        engine.base_goal_y[i]=float(goal[1])
        self.goals[i]=goal
        self._build_preview()

def setup(out):
    global ctrl,task,world,data,qi,vi,feet
    original,world,data,_,_=make_world(out,702,True)
    joints=world.actuator_trnid[:,0];qi=world.jnt_qposadr[joints];vi=world.jnt_dofadr[joints]
    names=[world.joint(int(j)).name for j in joints];feet=[world.body(s+'_ankle_roll_link').id for s in ['left','right']]
    data.qpos[qi]=source_posture(names);data.qpos[2]=.8;mj.mj_forward(world,data)
    data.qpos[2]-=min(data.xpos[b][2]+(data.xmat[b].reshape(3,3)@np.array([.035,0,-.035]))[2] for b in feet)
    mj.mj_forward(world,data)
    ctrl=OriginalCaseVisionController(names,np.max(abs(world.actuator_ctrlrange),axis=1),.005,original,entry_only=True)
    ctrl.plan_trace=[]
    task=ctrl.terrain_task
    task.__class__=Fixed
    task.rows={};task.changes={}
    for p in json.loads((ROOT/'results/runs/descent_progressive_v90/planning.json').read_text()):
        task.rows.setdefault(round(p['timestamp']/.005),[]).append(p)

def step():
    loads=np.zeros(2)
    for i in range(data.ncon):
        contact=data.contact[i];a,b=world.geom_bodyid[contact.geom]
        if (a==0)==(b==0):continue
        foot=b if a==0 else a
        if foot not in feet:continue
        force=np.zeros(6);mj.mj_contactForce(world,data,i,force)
        world_force=contact.frame.reshape(3,3).T@force[:3]*(1. if a==0 else -1.)
        loads[feet.index(foot)]+=max(0.,world_force[2])
    packet={'timestamp':float(data.time),'joint_pos':data.qpos[qi].copy(),'joint_vel':data.qvel[vi].copy(),
        'imu_acc':data.sensor('imu_acc').data.copy(),'imu_gyro':data.sensor('imu_gyro').data.copy(),
        'foot_contact':(loads>5).astype(np.int32),'foot_load':loads}
    # The recorded targets have their own publication ticks, independent of the camera.
    ctrl.navigation_map=True
    ctrl.vision_timestamp=packet['timestamp']
    torque,row=ctrl.update(packet)
    data.ctrl[:]=torque;mj.mj_step(world,data);refresh_sample_state(world,data)
    return row

def branch(item):
    changes,stop=item
    task.changes={int(t):v for t,v in changes.items()}
    states=[];failure=None
    try:
        while data.time<stop and not ctrl.task_complete:
            row=step()
            if round(data.time*200)%40==0:
                q=row['estimate_quaternion_wxyz']
                states.append([round(data.time,3),*np.round(row['estimate_velocity'],4),round(2*(q[1]**2+q[2]**2),5),*np.round(row['foot_load'],1)])
    except RuntimeError as exc:failure=str(exc)
    return dict(changes=changes,end=round(data.time,3),failure=failure,complete=bool(ctrl.task_complete),samples=states)

if __name__=='__main__':
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('spec',type=Path);ap.add_argument('out',type=Path);a=ap.parse_args()
    spec=json.loads(a.spec.read_text())
    a.out.mkdir(parents=True)
    setup(a.out)
    start=spec['start']
    task.changes={int(k):v for k,v in spec.get('prefix',{}).items()}
    with (ROOT/'results/runs/descent_progressive_v90/control.jsonl').open() as f:
        for tick in range(start):
            row=step()
            if tick<spec.get('compare_until',start):
                ref=json.loads(next(f))
                if row['torque']!=ref['torque']:
                    raise ValueError((tick,'diverged from v90',np.max(np.abs(np.subtract(row['torque'],ref['torque'])))))
    print('Prefix',data.time,flush=True)
    with (a.out/'samples.jsonl').open('x') as log:
        with mp.get_context('fork').Pool(spec.get('workers',12),maxtasksperchild=1) as pool:
            for r in pool.imap_unordered(branch,[(c,spec['stop']) for c in spec['candidates']],chunksize=1):
                print(json.dumps(r),file=log,flush=True)
                print(r['end'],r['failure'],r['changes'],flush=True)
