"""Extract the existing visual actor's permitted deployment ABI offline."""
import ast
import hashlib
import json
from pathlib import Path
import re
import yaml

ROOT=Path(__file__).resolve().parents[1]
SOURCE=ROOT.parent/"MPC/Low_Level_balance"


def value(name,entries,default=0.):
    if isinstance(entries,(float,int)):return float(entries)
    result=default
    for pattern,v in entries.items():
        if re.search(pattern,name):result=float(v)
    return result


def main():
    directory=SOURCE/"models/hiking/parkour_onboard_preview_stair"
    cfg=yaml.unsafe_load((directory/"params/env.yaml").read_text())
    tree=ast.parse((SOURCE/"src/cb_policy/hiking_parkour.py").read_text())
    names=next(ast.literal_eval(n.value) for n in tree.body if isinstance(n,ast.Assign)
               and any(isinstance(t,ast.Name) and t.id=="SIM_JOINT_NAMES" for t in n.targets))
    allowed=["base_ang_vel","projected_gravity","velocity_commands","joint_pos","joint_vel","actions"]
    terms=[k for k,v in cfg["observations"]["policy"].items() if isinstance(v,dict) and k!="depth_image"]
    if terms!=allowed:raise ValueError("Unreviewed actor observation ABI")
    kp=[0.]*29;kd=kp.copy();armature=kp.copy();effort=kp.copy()
    for actuator in cfg["scene"]["robot"]["actuators"].values():
        for i,name in enumerate(names):
            if any(re.search(p,name) for p in actuator["joint_names_expr"]):
                kp[i]=value(name,actuator["stiffness"]);kd[i]=value(name,actuator["damping"])
                armature[i]=value(name,actuator.get("armature",.01))
                effort[i]=value(name,actuator.get("effort_limit_sim",actuator.get("effort_limit",100.)))
    camera=cfg["scene"]["camera"]
    out={"schema":1,"sim_joint_names":names,"sim_to_physical_signs":[-1. if n.startswith("waist_") else 1. for n in names],
         "nominal_sim":[value(n,cfg["scene"]["robot"]["init_state"]["joint_pos"]) for n in names],
         "action_scale":[value(n,cfg["actions"]["joint_pos"]["scale"],1.) for n in names],
         "kp_sim":kp,"kd_sim":kd,"armature_sim":armature,"effort_limit_sim":effort,
         "proprio_terms":terms,"history":8,"actor_dt_s":.02,"depth_history_stride":3,
         "depth_history_policy_indices":[-22,-19,-16,-13,-10,-7,-4,-1],"depth_history_policy_dt_s":.02,
         "depth_history_reference":{"repository":"https://github.com/jie0110/hiking-in-the-wild-sim2sim",
             "commit":"557d07479d76a6a077b142636fba9d1de58c7e06",
             "scope":"State_RLBase.cpp selects stride 3 from CameraArticulation's 20ms policy-step buffer; 0.42s deployment history"},
         "depth_history_frames":8,"depth_input_shape":[8,18,32],"depth_range_m":[0.,2.5],
         "crop":[18,0,16,16],"gaussian_kernel":3,"gaussian_sigma":1.,
         "camera":{"offset_position":[.12,.01,float(camera["offset"]["pos"][2])],
                   "offset_quaternion_wxyz":list(camera["offset"]["rot"]),"focal_length":1.,
                   "horizontal_aperture":float(camera["pattern_cfg"]["horizontal_aperture"]),"width":64,"height":36,
                   "mount_adaptation":"x moved forward from 0.0488m to 0.12m to keep the real sensor outside head geometry; validate transfer in physics"},
         "source_configuration_sha256":hashlib.sha256((directory/"params/env.yaml").read_bytes()).hexdigest(),
         "scope":"Own robot parameters, raw depth and actor ABI only; no training scenes, reward, critic, seed or reset information"}
    for key,file in [("actor","actor.onnx"),("depth_encoder","0-depth_encoder.onnx")]:
        path=directory/"exported"/file;out[key]={"path":str(path.relative_to(ROOT.parent)),"sha256":hashlib.sha256(path.read_bytes()).hexdigest()}
    target=ROOT/"configs/hiking_actor.json";target.write_text(json.dumps(out,indent=2));print(target)


if __name__=="__main__":main()
