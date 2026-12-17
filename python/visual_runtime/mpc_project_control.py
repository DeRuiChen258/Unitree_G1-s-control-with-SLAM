"""Read-only integration of the user's MPC project's actual control scheduler.

No camera pixels or vision-proposed skills enter this module. Task requests and
estimated proprioception use the original MPC project messages and scheduler.
The repository has no generic rolling-QP MPC interface; do not claim one here.
"""
import hashlib
import importlib
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[2]


class MpcProjectControl:
    def __init__(self,names):
        manifest=json.loads((ROOT/'configs/mpc_source_control.json').read_text())
        source=Path(manifest['source_root']).resolve()
        for file,sha in manifest['files_sha256'].items():
            if hashlib.sha256((source/file).read_bytes()).hexdigest()!=sha:raise ValueError('MPC source changed: '+file)
        sys.path.insert(0,str(source/'src'))
        scheduler=importlib.import_module('cb_policy.scheduler');messages=importlib.import_module('cb_common.types')
        joints=importlib.import_module('cb_common.joints')
        if Path(scheduler.__file__).resolve()!=source/'src/cb_policy/scheduler.py':raise ValueError('MPC scheduler module provenance mismatch')
        self.scheduler=scheduler.SkillScheduler.from_configs(source/'configs/skills.yaml',source/'configs/transitions.yaml')
        self.RobotState=messages.RobotState;self.SkillCommand=messages.SkillCommand
        self.order=np.array([list(names).index(name+'_joint') for name in joints.POLICY_JOINT_NAMES])
        self.policy_names=joints.POLICY_JOINT_NAMES;self.source=source;self.last=None

    def request_walk(self,now,estimate,q,dq,gyro,contacts,state):
        # Intent comes from the explicit stair task. Terrain remains a geometric
        # constraint consumed by the WBC action function, never a skill request.
        robot=self.RobotState(timestamp=now,base_pos=np.asarray(estimate.position),base_quat=np.asarray(estimate.quaternion_wxyz),
            base_lin_vel=np.asarray(estimate.velocity),base_ang_vel=np.asarray(gyro),joint_pos=np.asarray(q)[self.order],
            joint_vel=np.asarray(dq)[self.order],contact=tuple(bool(v) for v in contacts),com=state.com,com_vel=state.velocity,
            joint_names=self.policy_names)
        request=self.SkillCommand(skill='walk',params={'action_function':'g1_wbc.AlternatingStairs'},
            reason_code='USER_STAIR_TASK',source='task_instruction',timestamp=now)
        self.last=self.scheduler.request(request,robot)
        return self.last
