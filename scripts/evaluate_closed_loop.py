"""Offline independent metrics. This file is never imported by online actors."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def statistics(values):
    a=np.asarray(values,dtype=float)
    if not a.size:return None
    return {"count":int(a.size),"mean":float(a.mean()),"rmse":float(np.sqrt(np.mean(a*a))),
            **{f"p{p}":float(np.percentile(a,p)) for p in [50,95,99,100]}}


def evaluate(directory):
    directory=Path(directory)
    control=json.loads((directory/"control.json").read_text())
    truth=json.loads((directory/"evaluation.json").read_text())
    # Controller rows precede integration; truth rows follow integration.
    # Match actual timestamps rather than shifting two differently timed poses.
    index={round(r["timestamp"],6):r for r in truth}
    pairs=[(r,index[round(r["timestamp"],6)]) for r in control if round(r["timestamp"],6) in index]
    report={"scope":"Offline physics/control diagnostic, not Task01-07 acceptance", "paired_samples":len(pairs),
        "alignment":"Initial estimated-base to true-base rigid SE3, no scale fitting; GT stays in evaluator",
        "wbc_ms":statistics([r["wbc_wall_ms"] for r in control if r.get("wbc_constraint_violation") is not None]),
        "wbc_constraint_residual":statistics([r["wbc_constraint_violation"] for r in control if r.get("wbc_constraint_violation") is not None]),
        "mpc_constraint_residual":statistics([r["mpc_constraint_violation"] for r in control if r["mpc_constraint_violation"] is not None]),
        "tilt_rad":statistics([r["tilt_rad"] for r in truth]),
        "completed_steps":max((r["gait_completed_steps"] for r in control),default=0)}
    if pairs:
        est=np.array([r["estimate_position"] for r,_ in pairs]);gt=np.array([r["base_position"] for _,r in pairs])
        re=Rotation.from_quat(np.array([r["estimate_quaternion_wxyz"] for r,_ in pairs])[:,[1,2,3,0]])
        rg=Rotation.from_quat(np.array([r["base_quaternion_xyzw"] for _,r in pairs]))
        alignment=rg[0]*re[0].inv();origin=gt[0]-alignment.apply(est[0]);aligned=alignment.apply(est)+origin
        report["base_ate_m"]=statistics(np.linalg.norm(aligned-gt,axis=1))
        report["base_orientation_error_rad"]=statistics((rg.inv()*alignment*re).magnitude())
        report["true_path_length_m"]=float(np.linalg.norm(np.diff(gt,axis=0),axis=1).sum())
        times=np.array([r["timestamp"] for r,_ in pairs]);rpe=[];rpe_rotation=[]
        for i,t in enumerate(times):
            j=int(np.searchsorted(times,t+1.))
            if j>=len(times) or abs(times[j]-t-1)>.01:continue
            de=re[i].inv().apply(est[j]-est[i]);dg=rg[i].inv().apply(gt[j]-gt[i])
            rpe.append(np.linalg.norm(de-dg));rpe_rotation.append(((rg[i].inv()*rg[j]).inv()*(re[i].inv()*re[j])).magnitude())
        report["rpe_1s_translation_m"]=statistics(rpe);report["rpe_1s_rotation_rad"]=statistics(rpe_rotation)
        if all("foot_position_world" in g for _,g in pairs):
            actual=np.array([g["foot_position_world"] for _,g in pairs]);reference=np.array([r["foot_reference"] for r,_ in pairs])
            estimated_foot=np.array([r["feet"] for r,_ in pairs])
            reference_valid=np.array([r.get("foot_reference_valid",True) for r,_ in pairs],bool)
            report["estimated_foot_tracking_m"]=statistics(np.linalg.norm(estimated_foot-reference,axis=2)[reference_valid])
            dt=np.diff(times);velocity=np.linalg.norm(np.diff(actual[:,:,:2],axis=0),axis=2)/dt[:,None]
            stance=np.array([r["planned_contact"] for r,_ in pairs],bool)
            stable=stance[1:]&stance[:-1]
            report["true_planned_stance_slip_mps"]=statistics(velocity[stable])
        else:report["true_planned_stance_slip_mps"]={"status":"N/A","reason":"Earlier diagnostic omitted independent true foot poses"}
        if all("actual_actuator_torque" in g for _,g in pairs):
            torque=np.array([g["actual_actuator_torque"] for _,g in pairs]);dq=np.array([g["joint_velocity"] for _,g in pairs])
            report["absolute_mechanical_power_W"]=statistics(np.abs(torque*dq).sum(axis=1))
            report["absolute_torque_Nm"]=statistics(np.abs(torque))
    if (directory/"vision/summary.json").exists():report["vision"]=json.loads((directory/"vision/summary.json").read_text())
    if (directory/"physics_audit/summary.json").exists():
        physics=json.loads((directory/"physics_audit/summary.json").read_text());report["physics"]={k:v for k,v in physics.items() if k!="pairs"}
    (directory/"metrics.json").write_text(json.dumps(report,indent=2))
    return report


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("directory",type=Path);args=parser.parse_args()
    print(json.dumps(evaluate(args.directory),indent=2))
