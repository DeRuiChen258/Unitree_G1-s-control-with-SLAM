"""Replay wrist orientations from estimated state; independent of object labels."""
import sys,json
from pathlib import Path
import numpy as np
import visual_control as native
from visual_runtime.controller import MODEL
from visual_runtime.pick_reference import WRISTS


def measure(d):
    model=native.RigidModel(str(MODEL))
    ids=[model.body_id(w) for w in WRISTS]
    forward=None
    rows=[]
    for line in (d/'control.jsonl').open():
        if 'pick_phase' not in line:
            continue
        r=json.loads(line)
        model.update(*[np.asarray(r[k]) for k in ['estimate_position','estimate_quaternion_wxyz','estimate_velocity']],
                     np.zeros(3),np.asarray(r['joint_position']),np.asarray(r['joint_velocity']))
        if forward is None:
            forward=model.rotation(model.body_id('pelvis'))[:2,0].copy()
            forward/=np.linalg.norm(forward)
            lateral=np.array([-forward[1],forward[0]])
        if r['pick_phase'] not in ('LIFT','LIFT_POSE'):
            continue
        row=[r['timestamp']]
        for sign,body in zip((1,-1),ids):
            rot=model.rotation(body)
            row.append(np.degrees(np.arctan2(sign*lateral@rot[:2,0],forward@rot[:2,0])))
            row.append(np.degrees(np.arctan2(-sign*forward@rot[:2,1],lateral@rot[:2,1])))
        rows.append(row)
    if not rows:
        return
    a=np.array(rows)
    np.savetxt(d/'palm_angles.csv',a,delimiter=',',header='time_s,left_yaw_deg,left_lateral_axis_deg,right_yaw_deg,right_lateral_axis_deg')
    loaded=a[a[:,0]>=a[0,0]+.75]
    if len(loaded):
        print(d.name,np.median(loaded[:,1:],axis=0).round(2))


if __name__=='__main__':
    for run in sys.argv[1:]:
        measure(Path(run))
