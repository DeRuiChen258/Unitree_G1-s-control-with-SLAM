"""Read-only open-source policy adapters: estimated inputs -> joint references.

These engines own neither a state estimator nor an actuator gate. Observation
gating, mode selection, MPC/WBC and all physical writes belong to the caller.
"""
from collections import deque
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

ROOT=Path(__file__).resolve().parents[2]


def _readonly(value,dtype=float):
    result=np.asarray(value,dtype=dtype).copy();result.setflags(write=False);return result


@dataclass(frozen=True)
class ReferenceFrame:
    timestamp:float
    source:str
    position:np.ndarray
    kp:np.ndarray
    kd:np.ndarray
    command:np.ndarray
    observation:np.ndarray|None
    ready:bool


def _session(path,sha):
    path=Path(path).resolve()
    if hashlib.sha256(path.read_bytes()).hexdigest()!=sha:raise ValueError('Policy weight checksum changed: '+str(path))
    options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
    return ort.InferenceSession(str(path),sess_options=options,providers=['CPUExecutionProvider'])


class _ReferenceEngine:
    def _initialize(self,names,actor_names):
        if len(names)!=29 or len(set(names))!=29 or len(actor_names)!=29 or set(actor_names)!=set(names):raise ValueError('Named 29-joint reference ABI')
        self.model_names=tuple(names);self.actor_names=tuple(actor_names)
        self.actor_to_model=np.array([names.index(n) for n in actor_names]);self.model_to_actor=np.argsort(self.actor_to_model)
        self.last_policy=-1.;self.last_input=-1.;self.policy_dt=.02;self.frame=None

    def _inputs(self,now,q,dq,rotation,gyro,command):
        q=np.asarray(q,dtype=float);dq=np.asarray(dq,dtype=float);rotation=np.asarray(rotation,dtype=float)
        gyro=np.asarray(gyro,dtype=float);command=np.asarray(command,dtype=float)
        if q.shape!=(29,) or dq.shape!=(29,) or rotation.shape!=(3,3) or gyro.shape!=(3,) or command.shape!=(3,):raise ValueError('Reference input dimensions')
        if not np.isfinite(now) or now<0 or now<self.last_input or not all(np.isfinite(x).all() for x in [q,dq,rotation,gyro,command]):raise ValueError('Reference input finite/time contract')
        if np.linalg.norm(rotation.T@rotation-np.eye(3))>1e-6 or abs(np.linalg.det(rotation)-1.)>1e-6:raise ValueError('Reference input rotation')
        self.last_input=float(now);return q,dq,rotation,gyro,command

    def _frame(self,now,target,command,obs,ready):
        if target.shape!=(29,) or not np.isfinite(target).all():raise ValueError('Nonfinite policy reference')
        self.frame=ReferenceFrame(float(now),self.source,_readonly(target),self.kp_model,self.kd_model,
            _readonly(command),None if obs is None else _readonly(obs,np.float32),bool(ready))
        return self.frame


class FastReferenceEngine(_ReferenceEngine):
    source='UNITREE_RL_FASTWALK'

    def __init__(self,model_joint_names,config=None):
        self.cfg=json.loads((Path(config) if config else ROOT/'configs/fastwalk_actor.json').read_text())
        self._initialize(list(model_joint_names),self.cfg['actor_joint_names'])
        self.nominal=np.asarray(self.cfg['nominal_joint_position'],float);self.scale=float(self.cfg['action_scale'])
        self.kp_model=_readonly(np.asarray(self.cfg['kp'])[self.model_to_actor]);self.kd_model=_readonly(np.asarray(self.cfg['kd'])[self.model_to_actor])
        self.nominal_position_model=_readonly(self.nominal[self.model_to_actor]);self.period=float(self.cfg['phase_period_s'])
        self.actor=_session(ROOT/self.cfg['policy_relative_path'],self.cfg['policy_sha256'])
        if self.actor.get_inputs()[0].shape!=[1,490]:raise ValueError('FastWalk observation ABI')
        self.history=deque(maxlen=5);self.action=np.zeros(29)

    def sample(self,now,q,dq,rotation,gyro,command):
        q,dq,rotation,gyro,command=self._inputs(now,q,dq,rotation,gyro,command)
        if self.frame is not None and now-self.last_policy<self.policy_dt-1e-9:return self.frame
        self.last_policy=float(now);phase=2*np.pi*(now%self.period)/self.period
        frame=np.concatenate((gyro*.2,rotation.T@np.array([0.,0.,-1.]),command,
            q[self.actor_to_model]-self.nominal,dq[self.actor_to_model]*.05,self.action,[np.sin(phase),np.cos(phase)])).astype(np.float32)
        if not self.history:
            for _ in range(5):self.history.append(frame.copy())
        else:self.history.append(frame)
        history=np.stack(self.history);groups=[(0,3),(3,6),(6,9),(9,38),(38,67),(67,96),(96,98)]
        obs=np.concatenate([history[:,a:b].ravel() for a,b in groups])[None,:].astype(np.float32)
        self.action=self.actor.run(None,{self.actor.get_inputs()[0].name:obs})[0][0].astype(float)
        if self.action.shape!=(29,) or not np.isfinite(self.action).all():raise ValueError('FastWalk output ABI')
        target=self.nominal+self.scale*self.action
        target[self.actor_names.index('left_shoulder_roll_joint')]=max(.45,target[self.actor_names.index('left_shoulder_roll_joint')])
        target[self.actor_names.index('right_shoulder_roll_joint')]=min(-.45,target[self.actor_names.index('right_shoulder_roll_joint')])
        return self._frame(now,target[self.model_to_actor],command,obs[0],True)


class HikingReferenceEngine(_ReferenceEngine):
    source='HIKING_VISUAL_DEPTH'

    def __init__(self,model_joint_names,config=None):
        self.cfg=json.loads((Path(config) if config else ROOT/'configs/hiking_actor.json').read_text())
        self._initialize(list(model_joint_names),self.cfg['sim_joint_names'])
        self.indices=tuple(self.cfg['depth_history_policy_indices'])
        if self.indices!=tuple(range(-22,0,3)):raise ValueError('Pinned Hiking depth history ABI')
        self.signs=np.asarray(self.cfg['sim_to_physical_signs']);self.nominal=np.asarray(self.cfg['nominal_sim'])
        self.scale=np.asarray(self.cfg['action_scale']);self.action=np.zeros(29)
        self.kp_model=_readonly(np.asarray(self.cfg['kp_sim'])[self.model_to_actor]);self.kd_model=_readonly(np.asarray(self.cfg['kd_sim'])[self.model_to_actor])
        self.nominal_position_model=_readonly((self.nominal*self.signs)[self.model_to_actor]);self.period=.55
        info=self.cfg['actor'];self.actor=_session(ROOT.parent/info['path'],info['sha256'])
        info=self.cfg['depth_encoder'];self.encoder=_session(ROOT.parent/info['path'],info['sha256'])
        if self.actor.get_inputs()[0].shape!=[1,896] or self.encoder.get_inputs()[0].shape!=[1,8,18,32]:raise ValueError('Hiking exported observation ABI')
        self.history={name:deque(maxlen=8) for name in self.cfg['proprio_terms']};self.depth_history=deque(maxlen=30)
        self.depth_timestamp=-1.;self.depth_sequence=-1;self.depth_valid_fraction=0.

    def consume_depth(self,depth,timestamp,sequence):
        depth=np.asarray(depth)
        if depth.dtype!=np.float32 or depth.shape!=(36,64) or not np.isfinite(timestamp):raise ValueError('Hiking optical depth schema')
        if timestamp<0 or timestamp<=self.depth_timestamp or sequence<=self.depth_sequence:raise ValueError('Stale/replayed Hiking depth')
        crop=depth[18:,16:48].copy();valid=np.isfinite(crop)&(crop>.08)&(crop<1000.)
        self.depth_valid_fraction=float(valid.mean());crop[~valid]=2.5
        mask=(crop<.2).astype(np.uint8)
        if mask.any():crop=cv2.inpaint(crop,mask,3,cv2.INPAINT_NS)
        crop=cv2.GaussianBlur(crop,(3,3),1.,1.);crop=(np.clip(crop,0.,2.5)/2.5).astype(np.float32)
        if not self.depth_history:
            for _ in range(30):self.depth_history.append(crop.copy())
        else:self.depth_history.append(crop)
        self.depth_timestamp=float(timestamp);self.depth_sequence=int(sequence)

    def depth_ready(self,now):return bool(self.depth_history and 0<=now-self.depth_timestamp<=.08 and self.depth_valid_fraction>=.75)

    def sample(self,now,q,dq,rotation,gyro,command):
        q,dq,rotation,gyro,command=self._inputs(now,q,dq,rotation,gyro,command)
        if self.frame is not None and now-self.last_policy<self.policy_dt-1e-9:return self.frame
        self.last_policy=float(now)
        if not self.depth_history:return self._frame(now,self.nominal_position_model,command,None,False)
        terms={'base_ang_vel':gyro*.25,'projected_gravity':rotation.T@np.array([0.,0.,-1.]),'velocity_commands':command,
            'joint_pos':q[self.actor_to_model]*self.signs-self.nominal,'joint_vel':dq[self.actor_to_model]*self.signs*.05,'actions':self.action.copy()}
        for name,history in self.history.items():
            if not history:
                for _ in range(8):history.append(np.asarray(terms[name],np.float32).copy())
            else:history.append(np.asarray(terms[name],np.float32).copy())
        images=np.stack([self.depth_history[i] for i in self.indices])[None,:]
        embedding=self.encoder.run(None,{self.encoder.get_inputs()[0].name:images})[0]
        proprio=np.concatenate([np.stack(self.history[n]).ravel() for n in self.cfg['proprio_terms']])[None,:]
        obs=np.concatenate([proprio,embedding],axis=1).astype(np.float32)
        if obs.shape!=(1,896) or not np.isfinite(obs).all():raise ValueError('Hiking actor input contract')
        self.action=self.actor.run(None,{self.actor.get_inputs()[0].name:obs})[0][0].astype(float)
        if self.action.shape!=(29,) or not np.isfinite(self.action).all():raise ValueError('Hiking output ABI')
        target=(self.nominal+self.scale*self.action)*self.signs
        target[self.actor_names.index('left_shoulder_roll_joint')]=max(.45,target[self.actor_names.index('left_shoulder_roll_joint')])
        target[self.actor_names.index('right_shoulder_roll_joint')]=min(-.45,target[self.actor_names.index('right_shoulder_roll_joint')])
        return self._frame(now,target[self.model_to_actor],command,obs[0],self.depth_ready(now))
