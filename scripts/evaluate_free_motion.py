"""Independent fixed-window speed and physical touchdown stride measurement."""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def evaluate(directory, start=2., end=5.):
    directory=Path(directory);truth=json.loads((directory/"evaluation.json").read_text())
    control=json.loads((directory/"control.json").read_text());summary=json.loads((directory/"summary.json").read_text())
    if not truth:raise ValueError("No physical samples")
    if end-start<3 or truth[-1]["timestamp"]<end:raise ValueError("Fixed stable measurement window requires at least three recorded seconds")
    first=min(truth,key=lambda r:abs(r["timestamp"]-start));last=min(truth,key=lambda r:abs(r["timestamp"]-end))
    forward=Rotation.from_quat(truth[0]["base_quaternion_xyzw"]).apply([1.,0,0]);forward[2]=0;forward/=np.linalg.norm(forward)
    displacement=np.asarray(last["base_position"])-first["base_position"]
    speed=float(displacement@forward/(last["timestamp"]-first["timestamp"]))
    poses={round(r["timestamp"],6):r for r in truth};ground=np.full(2,.001);previous=np.zeros(2,bool)
    air_start=np.full(2,np.nan);peak=np.zeros(2);last_touch=np.full(2,-np.inf);events=[]
    for row in control:
        state=poses.get(round(row["timestamp"],6))
        if state is None:continue
        feet=np.array(state["foot_position_world"]);contact=np.array(row["measured_foot_contact"],bool);t=row["timestamp"]
        for side in range(2):
            if not contact[side]:
                if previous[side] or np.isnan(air_start[side]):air_start[side]=t;peak[side]=0
                peak[side]=max(peak[side],feet[side,2]-ground[side])
            else:
                if not previous[side] and np.isfinite(air_start[side]) and t-air_start[side]>.06 and peak[side]>.03 and t-last_touch[side]>.2:
                    events.append({"timestamp":t,"side":side,"position_world":feet[side].tolist(),
                        "forward_placement_m":float(feet[side]@forward),"preceding_swing_clearance_m":float(peak[side])})
                    last_touch[side]=t
                ground[side]=feet[side,2];air_start[side]=np.nan
        previous=contact
    alternating=[];strides=[];stride_gaps=[];last_side={};last_event=None
    for event in events:
        if event["timestamp"]<1.:continue
        if last_event is not None and last_event["side"]!=event["side"]:
            alternating.append(event["forward_placement_m"]-last_event["forward_placement_m"])
        if event["side"] in last_side:
            prior=last_side[event["side"]];duration=event["timestamp"]-prior["timestamp"]
            distance=event["forward_placement_m"]-prior["forward_placement_m"]
            # A gap spanning missed touchdowns is not a single gait stride.
            # Retain it explicitly, without inflating the single-stride mean.
            if duration<=1.5:strides.append(distance)
            else:stride_gaps.append({"side":event["side"],"duration_s":duration,"distance_m":distance})
        last_side[event["side"]]=event;last_event=event
    physics=json.loads((directory/"physics_audit/summary.json").read_text()) if (directory/"physics_audit/summary.json").exists() else None
    report={"scope":"Independent free-motion diagnostic; actor baseline cannot pass full MPC/WBC architecture",
        "window_s":[start,end],"actual_forward_speed_mps":speed,"minimum_required_speed_mps":1.,"speed_greater_than_1_mps":speed>1.,
        "max_tilt_rad":max(r["tilt_rad"] for r in truth),"min_base_height_m":min(r["base_position"][2] for r in truth),
        "alternating_step_lengths_m":alternating,"same_foot_strides_m":strides,
        "mean_alternating_step_m":float(np.mean(alternating)) if alternating else None,
        "mean_same_foot_stride_m":float(np.mean(strides)) if strides else None,"touchdown_events":events,
        "same_foot_measurement_gaps":stride_gaps,"maximum_single_stride_interval_s":1.5,
        "run_failure":summary["failure"],"unallowed_contact_steps":physics["unallowed_contact_steps"] if physics else None,
        "full_architecture_pass":False,
        "method":"True base displacement along initial horizontal heading in preselected [2,5]s. Strides from actual foot poses and pressure contact, with swing clearance/duration to reject contact chatter."}
    (directory/"free_motion_metrics.json").write_text(json.dumps(report,indent=2));return report


if __name__=="__main__":
    parser=argparse.ArgumentParser();parser.add_argument("directory",type=Path);a=parser.parse_args()
    result=evaluate(a.directory);print(json.dumps({k:v for k,v in result.items() if k!="touchdown_events"},indent=2))
