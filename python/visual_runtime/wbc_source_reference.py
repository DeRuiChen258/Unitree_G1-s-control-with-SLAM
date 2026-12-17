"""Original Whole_body_control references with estimated state/observed goals.

The upstream class and preview equations are compiled unchanged. Its constructor
and known-terrain planner are replaced by a single observed-step interface.
Its inverse-dynamics call is captured as task references; only Visual MPC/WBC
writes an actual actuator command. This module accepts no simulator handles.
"""
import ast
import copy
import hashlib
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import numpy as np
from scipy import sparse
from scipy.spatial.transform import Rotation
import yaml

ROOT=Path(__file__).resolve().parents[2]
_loaded=None


def source_components():
    global _loaded
    if _loaded is not None:return _loaded
    manifest=json.loads((ROOT/'configs/whole_body_control_source.json').read_text())
    directory=ROOT/manifest['snapshot']
    for name,sha in manifest['files_sha256'].items():
        if hashlib.sha256((directory/name).read_bytes()).hexdigest()!=sha:raise ValueError('WBC source snapshot changed: '+name)
    sys.path.insert(0,str(directory/'.deps'))
    import osqp
    context={'np':np,'sparse':sparse,'osqp':osqp}
    tree=ast.parse((directory/'src/g1_wbc/control.py').read_text())
    smooth=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='smooth')
    exec(compile(ast.Module(body=[smooth],type_ignores=[]),str(directory/'src/g1_wbc/control.py'),'exec'),context)
    tree=ast.parse((directory/'src/g1_wbc/alternating_stairs.py').read_text())
    original=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='AlternatingStairs')
    constructor=next(n for n in original.body if isinstance(n,ast.FunctionDef) and n.name=='__init__')
    targets=next(n.value for n in constructor.body if isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and t.id=='targets' for t in n.targets))
    initial_targets=ast.literal_eval(targets.left)
    landing=next(n.value for n in ast.walk(constructor) if isinstance(n,ast.Assign)
        and any(isinstance(t,ast.Name) and t.id=='z' for t in n.targets))
    if not isinstance(landing,ast.BinOp) or not isinstance(landing.op,ast.Sub):
        raise ValueError('Original case landing surface offset schema')
    landing_surface_offset=-float(ast.literal_eval(landing.right))
    selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in ['quintic','AlternatingStairs']]
    for node in selected:
        if isinstance(node,ast.ClassDef):node.body=[n for n in node.body if not isinstance(n,ast.FunctionDef) or n.name!='__init__']
    exec(compile(ast.Module(body=selected,type_ignores=[]),str(directory/'src/g1_wbc/alternating_stairs.py'),'exec'),context)
    cfg=yaml.safe_load((directory/'configs/complex_terrain.yaml').read_text())
    cfg={'alternating_stairs':cfg['alternating_stairs'],'terrain':{'stair_tread':cfg['terrain']['stair_tread'],'stair_height':cfg['terrain']['stair_height']},
        'visual_case':{'initial_forward_targets':initial_targets,'landing_surface_offset_m':landing_surface_offset}}
    policy=json.loads((directory/'configs/fast_walk_policy.json').read_text())
    _loaded=(context['AlternatingStairs'],cfg,policy)
    return _loaded


def source_posture(names):
    _,config,policy=source_components();c=config['alternating_stairs']
    nominal=dict(zip(policy['joint_names'],policy['default_joint_pos']))
    for side,sign in [('left',1.),('right',-1.)]:
        nominal.update({side+'_hip_pitch_joint':-.30,side+'_knee_joint':.65,side+'_ankle_pitch_joint':-.35,
            side+'_elbow_joint':c['arm_elbow_rad'],side+'_shoulder_roll_joint':sign*c['arm_roll_rad'],side+'_shoulder_pitch_joint':0.})
    nominal['waist_pitch_joint']=c['torso_pitch_rad']
    return np.array([nominal[n] for n in names],float)


def source_contact_horizon(gait,state,model,contacts,origins,material,horizon=12,dt=.06):
    """Tentative observed-goal landing; stage zero is measured geometry only."""
    contacts=np.asarray(contacts,np.int32);origins=np.asarray(origins,float)
    feet=np.tile(origins.reshape(-1),(horizon,1));schedule=np.tile(contacts,(horizon,1))
    relative=[np.asarray(material[side])-origins[side] for side in range(2)]
    current_height=origins[contacts.astype(bool),2]
    height=[float(current_height.min()),float(current_height.max())] if len(current_height) else [float(origins[:,2].mean())]*2
    ground=np.tile(height,(horizon,1));tentative=np.zeros((horizon,2),bool)
    result={'foot_positions':feet,'contacts':schedule,'ground_plan':ground,'support_vertices':relative,'tentative_contact':tentative}
    if gait.pending is None:return result
    side=gait.pending['side']
    delay=max(.1,gait.pending['end']-gait.engine.clock+.1)
    future=np.arange(horizon)*dt>=delay;future[0]=False
    if not future.any():return result
    # Ask the owned CAD for its bottom along the FOOT's own axis. This gives
    # actual material vertices for the intended flat landing, even in swing.
    R=state.foot_rotation[side]
    local=(model.sole_candidates(side,R[:,2])-state.feet[side])@R
    bottom=local[local[:,2]<=local[:,2].min()+.00075]
    corners=np.array([[x,y] for x in [bottom[:,0].min(),bottom[:,0].max()] for y in [bottom[:,1].min(),bottom[:,1].max()]])
    chosen=bottom[np.argmin(np.linalg.norm(bottom[:,None,:2]-corners[None,:,:],axis=2),axis=0)]
    planned=chosen@gait.frame.T;target=gait.pending['target']
    per_stage=[relative[s].copy() for _ in range(horizon) for s in range(2)]
    for k in np.flatnonzero(future):
        schedule[k,side]=1;tentative[k,side]=True
        feet[k,3*side:3*side+3]=target;per_stage[2*k+side]=planned.copy()
        levels=[target[2]+planned[:,2].min() if s==side else origins[s,2] for s in range(2) if schedule[k,s]]
        ground[k]=[min(levels),max(levels)]
    result['support_vertices']=per_stage
    if not np.array_equal(schedule[0],contacts):raise RuntimeError('Future prediction changed current contact evidence')
    return result


class _TaskCapture:
    def solve(self,state,com,feet,contacts):
        self.com=np.asarray(com).copy();self.feet=[(p.copy(),R.copy()) for p,R in feet]
        self.contacts=np.asarray(contacts,np.int32)
        return np.zeros(29)  # Discarded by the reference robot, never an actuator output.


class SourceStairGait:
    def __init__(self,state,now,names,case_origin=None,case_executor=None):
        self.cls,config,_=source_components();self.cfg=copy.deepcopy(config['alternating_stairs'])
        self.forward_stride=float(config['terrain']['stair_tread'])
        self.source_stair_height=float(config['terrain']['stair_height'])
        self.initial_forward_targets=tuple(config['visual_case']['initial_forward_targets'])
        self.landing_surface_offset=float(config['visual_case']['landing_surface_offset_m'])
        self.names=list(names);self.nominal=source_posture(self.names);self.completed=0;self.pending=None
        self.case_executor=case_executor
        # The original case has one fixed walking frame. Visual/map updates
        # are transformed into it; a frontier direction is not a gait input.
        self.frame=Rotation.from_euler('z',np.arctan2(state.torso[1,0],state.torso[0,0])).as_matrix()
        self.origin=np.zeros(3) if case_origin is None else np.asarray(case_origin,float).copy()
        if self.origin.shape!=(3,) or not np.isfinite(self.origin).all():raise ValueError('Original case frame origin')
        self.loads=np.zeros(2);self.raw=np.zeros(2,np.int32)
        self.mass=state.mass;self.epoch=float(now);self._reset(state)

    def _local(self,p):return (np.asarray(p)-self.origin)@self.frame
    def _world(self,p):return np.asarray(p)@self.frame.T+self.origin

    def _reset(self,state):
        engine=self.cls.__new__(self.cls)
        engine.cfg=copy.deepcopy(self.cfg);engine.nominal=self.nominal.copy()
        engine.initial_feet=self._local(state.feet);engine.events=[];engine.end_time=self.cfg['settle_s']+1.5
        engine.preview=None;engine.clock_delay=0.;engine.released_events=set();engine.base_goal_y=[]
        engine.arm_joints=np.array([self.names.index(s+'_shoulder_pitch_joint') for s in ['left','right']])
        engine.other_arm_joints=np.array([self.names.index(s+'_'+j+'_joint') for s in ['left','right'] for j in ['shoulder_roll','shoulder_yaw','elbow']])
        engine.descent_start_time=float('inf');engine.solver=_TaskCapture();engine.reference=engine.initial_feet.copy()
        engine.command=np.zeros(3);engine.robot=SimpleNamespace(names=self.names,apply=lambda ignored:None)
        if self.case_executor is not None:engine.solver,engine.robot=self.case_executor.bind(self,self.nominal)
        self.engine=engine

    def shift_odom(self,R,t):
        R=np.asarray(R,float);t=np.asarray(t,float)
        if R.shape!=(3,3) or t.shape!=(3,) or not np.isfinite(np.r_[R.ravel(),t]).all() or np.linalg.norm(R.T@R-np.eye(3))>1e-6 or np.linalg.norm(R[:,2]-[0.,0.,1.])>1e-6:
            raise ValueError('Stair odometry correction must preserve gravity')
        self.origin=R@self.origin+t;self.frame=R@self.frame
        if self.pending is not None:self.pending['target']=R@self.pending['target']+t

    def begin_step(self,side,position,orientation,now,state):
        if self.pending is not None or side not in [0,1]:return False
        if not self.raw.all() or min(self.loads)<.15*self.mass*9.81 or np.linalg.norm(state.velocity)>.08:return False
        if np.linalg.norm(np.asarray(orientation)-self.frame)>1e-6:return False
        self.epoch=float(now);self._reset(state)
        goal=self._local(position);origin=self._local(state.feet[side])
        period=self.cfg.get('descent_step_time_s',self.cfg['step_time_s']) if goal[2]<origin[2]-.08 else self.cfg['step_time_s']
        start=self.cfg['settle_s'];end=start+period*self.cfg['swing_fraction']
        self.engine.events=[(start,end,side,goal)];self.engine.base_goal_y=[float(goal[1])]
        self.engine.end_time=start+period+1.5
        if goal[2]<origin[2]-.08:self.engine.descent_start_time=start
        # The caller requests MPC preview in this SAME control tick, before
        # update() can run again. Publish the accepted plan atomically.
        self.engine.build_preview(SimpleNamespace(time=0.,com=self._local(state.com),vel=np.asarray(state.velocity)@self.frame))
        self.engine.clock=0.
        self.pending={'side':side,'target':np.asarray(position).copy(),'start':start,'end':end,'released':False}
        return True

    def update(self,now,state,raw,loads):
        self.raw=np.asarray(raw,np.int32).copy();self.loads=np.asarray(loads,float).copy()
        if self.loads.shape!=(2,) or not np.isfinite(self.loads).all() or (self.loads<0).any():raise ValueError('Measured stair loads')
        local_time=float(now)-self.epoch
        s=SimpleNamespace(time=local_time,com=self._local(state.com),vel=np.asarray(state.velocity)@self.frame,
            torso=self.frame.T@state.torso,feet=self._local(state.feet),touch=self.raw.astype(bool),grf=np.column_stack([np.zeros((2,2)),self.loads]))
        if self.case_executor is not None:self.case_executor.observe(self)
        self.engine.step(s,0)
        clock=local_time-self.engine.clock_delay;captured=self.engine.solver
        feet=self._world(np.array([x[0] for x in captured.feet]))
        rotations=[self.frame@x[1] for x in captured.feet]
        velocity=np.array([x[0] for x in captured.feet_motion])@self.frame.T
        acceleration=np.array([x[1] for x in captured.feet_motion])@self.frame.T
        angular_velocity=np.array([x[0] for x in captured.feet_angular_motion])@self.frame.T
        angular_acceleration=np.array([x[1] for x in captured.feet_angular_motion])@self.frame.T
        posture=self.nominal.copy()
        if captured.swing_joint_task is not None:
            indices,positions=captured.swing_joint_task;posture[indices]=positions
        side=-1;phase='READY';failed=False
        if self.pending is not None:
            side=self.pending['side'];phase='SHIFT' if clock<self.pending['start'] else 'LIFT' if clock<self.pending['end'] else 'LOAD_SUPPORT'
            landed=bool(self.raw.all() and min(self.loads)>5. and np.linalg.norm(state.feet[side]-self.pending['target'])<.03)
            if clock>=self.engine.end_time-.5 and landed and np.linalg.norm(state.velocity)<.08:
                self.completed+=1;self.pending=None;side=-1;phase='READY'
            failed=local_time>self.engine.end_time+self.engine.clock_delay+5.
        ready=bool(self.pending is None and self.raw.all() and min(self.loads)>.15*self.mass*9.81 and np.linalg.norm(state.velocity)<.08)
        return SimpleNamespace(phase=phase,ready=ready,failed=failed,completed_steps=self.completed,swing_side=side,
            swing_peak=feet[max(side,0)].copy(),feet=feet,foot_velocity=velocity,foot_acceleration=acceleration,
            rotation=rotations,contacts=captured.contacts.copy(),com=self._world(captured.com),
            com_velocity=np.asarray(captured.com_motion[0])@self.frame.T,
            com_acceleration=np.asarray(captured.com_motion[1])@self.frame.T,
            foot_angular_velocity=angular_velocity,foot_angular_acceleration=angular_acceleration,
            posture_reference=posture,source='WHOLE_BODY_CONTROL_ORIGINAL_TASK_REFERENCES')

    def preview_com(self,now,state,horizon=12,dt=.06):
        times,p,v,_=self.engine.preview;query=self.engine.clock+np.arange(horizon)*dt
        pos=np.column_stack([np.interp(query,times,p[:,j]) for j in range(3)])
        vel=np.column_stack([np.interp(query,times,v[:,j]) for j in range(3)])
        return np.column_stack([self._world(pos),vel@self.frame.T])
