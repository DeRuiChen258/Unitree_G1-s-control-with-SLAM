"""Offline extract only permitted own-robot and actor ABI fields for deployment."""
import hashlib
import json
import os
from pathlib import Path
import re
import yaml

ROOT=Path(__file__).resolve().parents[1]
RUN=ROOT.parent/"Action/Unitree_rl/logs/rsl_rl/unitree_g1_fast_walk_10k/2026-11-21_14-34-27_fast_walk_10k"


def match(value,name,default=None):
    if not isinstance(value,dict):return float(value)
    values=[float(v) for p,v in value.items() if re.fullmatch(p,name)]
    if not values and default is not None:return default
    if len(values)!=1:raise ValueError("Ambiguous robot parameter")
    return values[0]


def prepare():
    source=RUN/"params/env.yaml";cfg=yaml.load(source.read_text(),Loader=yaml.BaseLoader);robot=cfg["scene"]["robot"]
    names=robot["joint_sdk_names"];kp=[];kd=[]
    for name in names:
        actuator=[a for a in robot["actuators"].values() if isinstance(a,dict) and any(re.fullmatch(p,name) for p in a.get("joint_names_expr",[]))]
        if len(actuator)!=1:raise ValueError("Actuator ownership")
        kp.append(match(actuator[0]["stiffness"],name));kd.append(match(actuator[0]["damping"],name))
    policy=RUN/"exported/policy.onnx"
    actions=[v for v in cfg["actions"].values() if isinstance(v,dict) and str(v.get("class_type","")).endswith("JointPositionAction")]
    if len(actions)!=1:raise ValueError("Unreviewed action ABI")
    result={"schema":1,"actor_joint_names":names,"nominal_joint_position":[match(robot["init_state"]["joint_pos"],n,0.) for n in names],
        "kp":kp,"kd":kd,"action_scale":float(actions[0]["scale"]),
        "history_frames":5,"history_order":"term_oldest_first","input_dimension":490,"phase_period_s":.96,"policy_dt_s":.02,
        "policy_relative_path":os.path.relpath(policy,ROOT),
        "policy_sha256":hashlib.sha256(policy.read_bytes()).hexdigest(),"source_parameters_sha256":hashlib.sha256(source.read_bytes()).hexdigest(),
        "provenance":"Extracted offline own-joint/actuator/actor ABI only. No scene, reward, critic, seed or reset base metadata is delivered to the actor."}
    (ROOT/"configs/fastwalk_actor.json").write_text(json.dumps(result,indent=2))


if __name__=="__main__":prepare()
