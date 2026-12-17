"""User G1_run policy, without importing its simulator or owning a plant.

The original build_obs function is compiled unchanged from the pinned source.
Only named encoders, pelvis IMU and a visual velocity command enter inference.
"""
import ast
from collections import deque
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import yaml
from .references import _ReferenceEngine, _readonly, _session

ROOT = Path(__file__).resolve().parents[2]


class G1RunReference(_ReferenceEngine):
    source = 'USER_G1_RUN'

    def __init__(self, joint_names, manifest_path=None):
        self.manifest = json.loads((Path(manifest_path) if manifest_path else ROOT/'configs/g1_run_source.json').read_text())
        self.source = self.manifest.get('source_label','USER_G1_RUN')
        source = Path(self.manifest['source_root'])
        for name, expected in self.manifest['sha256'].items():
            if hashlib.sha256((source/name).read_bytes()).hexdigest() != expected:
                raise ValueError('G1_run source changed: '+name)
        raw = yaml.safe_load((source/self.manifest.get('config_relative_path','deploy/g1_deploy/config/g1_amp.yaml')).read_text())
        # Exactly the numeric conversion used by Sim2SimController.__init__.
        config = {}
        for name, value in raw.items():
            if isinstance(value, list) and name not in ['joint_names_mujoco','actuator_names_mujoco','sdk_joint_order']:
                value = np.array(value, dtype=np.int32 if 'map' in name else np.float32)
            config[name] = value
        self.config = SimpleNamespace(**config)
        c = self.config
        actor_names = [c.joint_names_mujoco[i] for i in c.mujoco_to_isaac_map]
        self._initialize(list(joint_names), actor_names)
        if c.num_obs != 384 or c.history_length != 4 or c.num_actions != 29:
            raise ValueError('G1_run 4 x 96 observation ABI')
        if not np.array_equal(np.argsort(c.mujoco_to_isaac_map), c.isaac_to_mujoco_map):
            raise ValueError('G1_run joint maps are not inverse permutations')
        original = source/'deploy/g1_deploy/g1_python/sim2sim_walk.py'
        tree = ast.parse(original.read_text(), filename=str(original))
        functions = [n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'build_obs']
        if len(functions) != 1:raise ValueError('Original build_obs missing')
        namespace = {'np':np}
        exec(compile(ast.Module(body=functions,type_ignores=[]),str(original),'exec'),namespace)
        self.build_obs = namespace['build_obs']
        self.nominal = c.default_joint_pos.copy()
        self.scale = c.action_scale.copy()
        self.kp_model = _readonly(c.kps[self.model_to_actor])
        self.kd_model = _readonly(c.kds[self.model_to_actor])
        self.nominal_position_model = _readonly(self.nominal[self.model_to_actor])
        self.policy_dt = float(c.control_dt)
        self.physics_dt = float(c.sim_dt)
        policy = source/self.manifest.get('policy_relative_path','deploy/g1_deploy/exported_policy/g1_run.onnx')
        self.actor = _session(policy,self.manifest['sha256'][str(policy.relative_to(source))])
        if self.actor.get_inputs()[0].shape != [1,384]:raise ValueError('G1_run ONNX input shape')
        self.history = deque([np.zeros(96,np.float32) for _ in range(4)],maxlen=4)
        self.action = np.zeros(29,np.float32)

    def sample(self, now, q, dq, rotation, gyro, command):
        q,dq,rotation,gyro,command = self._inputs(now,q,dq,rotation,gyro,command)
        if self.frame is not None and now-self.last_policy < self.policy_dt-1e-9:return self.frame
        self.last_policy = float(now)
        frame = self.build_obs(gyro,rotation.T@np.array([0.,0.,-1.]),command.astype(np.float32),
            q[self.actor_to_model]-self.nominal,dq[self.actor_to_model],self.action,self.config)
        self.history.append(frame)
        history = np.array(self.history)
        groups = [(0,3),(3,6),(6,9),(9,38),(38,67),(67,96)]
        obs = np.concatenate([history[:,a:b].ravel() for a,b in groups])[None,:].astype(np.float32)
        self.action = self.actor.run(None,{self.actor.get_inputs()[0].name:obs})[0].flatten().astype(np.float32)
        if self.action.shape != (29,) or not np.isfinite(self.action).all():raise ValueError('G1_run output ABI')
        target = self.action*self.scale+self.nominal
        return self._frame(now,target[self.model_to_actor],command,obs[0],True)


def source_nominal_by_name():
    # Source order is known from the pinned YAML; no simulator is constructed.
    manifest = json.loads((ROOT/'configs/g1_run_source.json').read_text())
    raw = yaml.safe_load((Path(manifest['source_root'])/'deploy/g1_deploy/config/g1_amp.yaml').read_text())
    engine = G1RunReference(raw['joint_names_mujoco'])
    return dict(zip(engine.model_names,map(float,engine.nominal_position_model)))
