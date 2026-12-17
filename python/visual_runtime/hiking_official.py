"""Public Hiking MLP release: sensor terms -> original ONNX -> affine joint targets.

No planner, map, WBC, pose writer, arm clamp, reference blending or speed ramp.
Simulator differences are recorded in hiking_official_source_audit_v1.json.
"""
from collections import deque
import hashlib
import json
from pathlib import Path
import cv2
import numpy as np
import onnxruntime as ort

ROOT = Path(__file__).resolve().parents[2]


class History:
    """Same first-value padding and chronological order as upstream CircularBuffer."""
    def __init__(self, length):
        self.data = deque(maxlen=length)

    def append(self, value):
        value = np.asarray(value, np.float32).copy()
        if not self.data:
            self.data.extend(value.copy() for _ in range(self.data.maxlen))
        else:
            self.data.append(value)

    def array(self):
        return np.stack(self.data)


class OfficialHikingPolicy:
    def __init__(self, joint_names, kind='parkour_onboard_preview_stair', joint_convention='physical'):
        self.cfg = json.loads((ROOT/'configs/hiking_official_release.json').read_text())
        self.names = self.cfg['sim_joint_names']
        if len(joint_names) != 29 or set(joint_names) != set(self.names):
            raise ValueError('Official named joint ABI')
        self.to_actor = np.array([joint_names.index(n) for n in self.names])
        self.from_actor = np.argsort(self.to_actor)
        self.signs = np.array(self.cfg['sim_to_physical_signs'], np.float32)
        if joint_convention == 'official_sim':
            self.signs[:] = 1.  # The official TorsoBase URDF already encodes the reversed waist axes.
        elif joint_convention != 'physical':
            raise ValueError('Unknown joint coordinate convention')
        self.nominal = np.array(self.cfg['nominal_sim'], np.float32)
        self.scale = np.array(self.cfg['action_scale'], np.float32)
        self.history = {n: History(8) for n in self.cfg['proprio_terms']}
        self.depth = History(self.cfg['depth_history_capacity'])
        self.last_depth_time = -1.
        self.last_depth_sequence = -1
        self.last_policy_time = -1.
        self.kind = kind
        options = ort.SessionOptions(); options.intra_op_num_threads = 1; options.inter_op_num_threads = 1
        def session(filename):
            info = self.cfg['models'][kind][filename]; path = ROOT/info['path']
            if hashlib.sha256(path.read_bytes()).hexdigest() != info['sha256']:
                raise ValueError('Official weight checksum changed: '+filename)
            return ort.InferenceSession(str(path), sess_options=options, providers=['CPUExecutionProvider'])
        self.actor = session('exported/actor.onnx'); self.encoder = session('exported/0-depth_encoder.onnx')
        if self.actor.get_inputs()[0].shape != [1,896] or self.encoder.get_inputs()[0].shape != [1,8,18,32]:
            raise ValueError('Official network ABI changed')

    def consume_depth(self, raw, timestamp, sequence):
        raw = np.asarray(raw)
        if raw.shape != (36,64) or raw.dtype != np.float32:
            raise ValueError('Official camera dtype/shape')
        if not np.isfinite(timestamp) or timestamp <= self.last_depth_time or sequence <= self.last_depth_sequence:
            raise ValueError('Repeated/nonmonotonic official depth')
        # Renderer contract defines 0 as a ray miss, unlike the upstream far sentinel.
        # Only this simulator ray-miss sentinel is mapped to far; NaN/Inf fail closed.
        if not np.isfinite(raw).all() or (raw < 0).any():
            raise ValueError('Invalid official camera values')
        depth = raw.copy(); depth[depth == 0.] = self.cfg['depth_range_m'][1]
        top,bottom,left,right = self.cfg['crop']
        crop = depth[top:depth.shape[0]-bottom, left:depth.shape[1]-right]
        k = self.cfg['gaussian_kernel']; sigma = self.cfg['gaussian_sigma']
        crop = cv2.GaussianBlur(crop, (k,k), sigma, sigma)
        lo,hi = self.cfg['depth_range_m']; crop = (np.clip(crop,lo,hi)-lo)/(hi-lo)
        self.depth.append(crop)
        self.last_depth_time = float(timestamp); self.last_depth_sequence = int(sequence)

    def infer(self, timestamp, joint_position, joint_velocity, torso_gyro, projected_gravity,
              velocity_command, last_sent_position):
        if not np.isfinite(timestamp) or timestamp <= self.last_policy_time:
            raise ValueError('Nonmonotonic official actor time')
        if self.last_policy_time >= 0 and abs(timestamp-self.last_policy_time-.02) > 1e-7:
            raise ValueError('Official actor requires 50Hz')
        arrays = [np.asarray(v, np.float32) for v in [joint_position,joint_velocity,torso_gyro,
                  projected_gravity,velocity_command,last_sent_position]]
        if any(a.shape != (n,) or not np.isfinite(a).all() for a,n in zip(arrays,[29,29,3,3,3,29])):
            raise ValueError('Official sensor/command schema')
        q,dq,gyro,gravity,command,last = arrays
        if abs(np.linalg.norm(gravity)-1.) > 1e-4:
            raise ValueError('Projected gravity must be a unit sensor direction')
        if not self.depth.data or timestamp-self.last_depth_time > .04 or timestamp < self.last_depth_time:
            raise ValueError('Missing/stale/future official depth')
        terms = {'base_ang_vel':gyro, 'projected_gravity':gravity, 'velocity_commands':command,
            'joint_pos':q[self.to_actor]*self.signs-self.nominal,
            'joint_vel':dq[self.to_actor]*self.signs,
            'actions':(last[self.to_actor]*self.signs-self.nominal)/self.scale}
        for name in self.history:
            self.history[name].append(terms[name]*self.cfg['proprio_scales'][name])
        indices = self.cfg['depth_history_indices']
        images = self.depth.array()[indices][None]
        if self.kind == 'stand_onboard':
            images = np.zeros_like(images)  # Official ParkourStandAgent behavior.
        latent = self.encoder.run(None,{self.encoder.get_inputs()[0].name:images})[0]
        proprio = np.concatenate([self.history[n].array().ravel() for n in self.history])[None]
        obs = np.concatenate([proprio,latent],axis=1).astype(np.float32)
        action = self.actor.run(None,{self.actor.get_inputs()[0].name:obs})[0][0]
        if action.shape != (29,) or not np.isfinite(action).all():
            raise ValueError('Invalid official ONNX action')
        target = ((self.nominal+self.scale*action)*self.signs)[self.from_actor]
        self.last_policy_time = float(timestamp)
        return target, {'timestamp':float(timestamp),'agent':self.kind,'velocity_command':command.tolist(),
            'actor_input':obs[0].tolist(),'raw_action':action.tolist(),'joint_target':target.tolist(),
            'depth_indices':indices,'depth_timestamp':self.last_depth_time,
            'depth_tensor_sha256':hashlib.sha256(images.tobytes()).hexdigest(),
            'actor_input_sha256':hashlib.sha256(obs.tobytes()).hexdigest()}
