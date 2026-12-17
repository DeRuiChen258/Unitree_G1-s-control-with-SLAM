"""Original exported four-expert Hiking MoE and empirical input normalization.

Pure inference only. History, sensor preprocessing and physical joint mapping
must be supplied and validated separately; this object has no plant access.
"""
import hashlib
import json
from pathlib import Path
import numpy as np
import onnxruntime as ort
import cv2
from .hiking_official import History

ROOT=Path(__file__).resolve().parents[2]


class OfficialMoeNetwork:
    def __init__(self):
        self.config=json.loads((ROOT/'configs/instinct_moe_export.json').read_text())
        directory=ROOT/self.config['directory']
        for name,expected in self.config['files_sha256'].items():
            if hashlib.sha256((directory/name).read_bytes()).hexdigest()!=expected:
                raise ValueError('Official MoE export changed: '+name)
        with np.load(directory/'policy_normalizer.npz',allow_pickle=False) as n:
            self.mean=n['mean'].copy();self.std=n['std'].copy();self.eps=np.float32(n['eps'])
        if self.mean.shape!=(1,5376) or self.std.shape!=(1,5376) or not np.isfinite(np.r_[self.mean.ravel(),self.std.ravel(),self.eps]).all():
            raise ValueError('Original policy normalizer ABI')
        options=ort.SessionOptions();options.intra_op_num_threads=1;options.inter_op_num_threads=1
        def session(name):return ort.InferenceSession(str(directory/name),sess_options=options,providers=['CPUExecutionProvider'])
        self.encoder=session('0-depth_encoder.onnx');self.actor=session('actor.onnx')
        if self.encoder.get_inputs()[0].shape!=[1,8,18,32] or self.actor.get_inputs()[0].shape!=[1,896]:
            raise ValueError('Original encoder/MoE tensor ABI')

    def infer(self,observations):
        observations=np.asarray(observations)
        if observations.dtype!=np.float32 or observations.shape!=(1,5376) or not np.isfinite(observations).all():
            raise ValueError('Finite float32 original policy observation [1,5376] required')
        normalized=(observations-self.mean)/(self.std+self.eps)
        depth=normalized[:,768:].reshape(1,8,18,32)
        embedding=self.encoder.run(None,{self.encoder.get_inputs()[0].name:depth})[0]
        actor_input=np.concatenate([normalized[:,:768],embedding],axis=1).astype(np.float32)
        action=self.actor.run(None,{self.actor.get_inputs()[0].name:actor_input})[0]
        if action.shape!=(1,29) or not np.isfinite(action).all():raise ValueError('Original MoE action ABI')
        return action


class OfficialMoePolicy:
    """Original sensor/history/action ABI with a named physical-joint adapter."""
    def __init__(self,joint_names,seed=702,corruption=True):
        self.network=OfficialMoeNetwork()
        self.cfg=json.loads((ROOT/'configs/instinct_moe_runtime.json').read_text())
        self.names=self.cfg['joint_names']
        if len(joint_names)!=29 or set(joint_names)!=set(self.names):raise ValueError('Named G1 MoE joint ABI')
        self.to_actor=np.array([joint_names.index(n) for n in self.names]);self.from_actor=np.argsort(self.to_actor)
        self.signs=np.array(self.cfg['sim_to_physical_signs'],np.float32)
        self.nominal=np.array(self.network.config['action_offset'],np.float32)
        self.scale=np.array(self.network.config['action_scale'],np.float32)
        self.initial_joint_position=((self.nominal*self.signs)[self.from_actor]).copy()
        self.history={name:History(8) for name in self.cfg['proprio_terms']}
        self.depth=History(37);self.last_depth_time=-1.;self.depth_sequence=-1;self.last_time=-1.
        self.action=np.zeros(29,np.float32);self.rng=np.random.default_rng(seed);self.corruption=bool(corruption)

    def consume_depth(self,raw,timestamp,sequence):
        raw=np.asarray(raw)
        if raw.dtype!=np.float32 or raw.shape!=(36,64) or not np.isfinite(raw).all() or (raw<0).any():
            raise ValueError('MoE optical depth float32[36,64] must be finite and nonnegative')
        if not np.isfinite(timestamp) or timestamp<=self.last_depth_time or sequence<=self.depth_sequence:
            raise ValueError('Stale/replayed MoE depth')
        depth=raw.copy();depth[depth==0.]=2.5
        # The original camera clips BEFORE its noise pipeline. Blurring a far
        # sentinel first would incorrectly turn valid edge pixels into misses.
        depth=np.minimum(depth,np.float32(2.5))
        image=cv2.GaussianBlur(depth[18:,16:48],(3,3),sigmaX=1.,sigmaY=1.,borderType=cv2.BORDER_REFLECT_101)
        self.depth.append((np.clip(image,0.,2.5)/np.float32(2.5)).astype(np.float32))
        self.last_depth_time=float(timestamp);self.depth_sequence=int(sequence)

    def infer(self,timestamp,joint_position,joint_velocity,torso_gyro,projected_gravity,velocity_command):
        if not np.isfinite(timestamp) or timestamp<=self.last_time or (self.last_time>=0 and abs(timestamp-self.last_time-.02)>1e-7):
            raise ValueError('Original MoE requires monotonic 50Hz policy ticks')
        arrays=[np.asarray(v,np.float32) for v in [joint_position,joint_velocity,torso_gyro,projected_gravity,velocity_command]]
        if any(a.shape!=(n,) or not np.isfinite(a).all() for a,n in zip(arrays,[29,29,3,3,3])):
            raise ValueError('MoE allowed proprioception/command dimensions')
        if not self.depth.data or not 0<=timestamp-self.last_depth_time<=.04:raise ValueError('Missing/stale MoE camera')
        q,dq,gyro,gravity,command=arrays
        terms={'base_ang_vel':gyro,'projected_gravity':gravity,'velocity_commands':command,
            'joint_pos':q[self.to_actor]*self.signs-self.nominal,'joint_vel':dq[self.to_actor]*self.signs,
            'actions':self.action.copy()}
        for name,history in self.history.items():
            value=terms[name].copy()
            if self.corruption and name in self.cfg['proprio_noise']:
                lo,hi=self.cfg['proprio_noise'][name];value+=self.rng.uniform(lo,hi,value.shape).astype(np.float32)
            value*=np.float32(self.cfg['proprio_scales'][name]);history.append(value)
        image=self.depth.array()[self.cfg['depth_history_indices']]
        raw=np.concatenate([*(self.history[n].array().ravel() for n in self.history),image.ravel()])[None,:].astype(np.float32)
        self.action=self.network.infer(raw)[0].copy();self.last_time=float(timestamp)
        target=((self.nominal+self.scale*self.action)*self.signs)[self.from_actor]
        return target,{'timestamp':float(timestamp),'source':'OFFICIAL_INSTINCT_MJ_MOE','actor_input':raw[0].tolist(),
            'raw_action':self.action.tolist(),'joint_target':target.tolist(),'velocity_command':command.tolist(),
            'depth_timestamp':self.last_depth_time,'depth_sequence':self.depth_sequence,
            'depth_indices':self.cfg['depth_history_indices'],'proprio_corruption':self.corruption,
            'camera_delay_profile':'Zero-frame endpoint of original delayed_frame_ranges(0,1)'}
