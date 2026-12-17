"""Independent cup pose and hand-placement measurements. No online imports."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation


def analyze(run):
    phases={}
    points=[]
    with (run/'control.jsonl').open() as control, (run/'evaluation.jsonl').open() as physics, (run/'physics_audit/contacts.jsonl').open() as contacts:
        for line in control:
            row=json.loads(line)
            if not row.get('pick_phase'):
                continue
            t=row['timestamp']
            if t==0:
                continue
            if not points or state['timestamp']<t-1e-6:
                for a,b in zip(physics,contacts,strict=True):
                    state=json.loads(a)
                    if state['timestamp']>=t-1e-6:
                        obj=json.loads(b)
                        break
            assert abs(state['timestamp']-t)<1e-6 and abs(obj['timestamp']-t)<1e-6
            pose=obj['object_pose_xyz_xyzw']
            est=Rotation.from_quat(np.roll(row['estimate_quaternion_wxyz'],-1))
            world=Rotation.from_quat(state['base_quaternion_xyzw'])
            cube=Rotation.from_quat(pose[3:])
            target=np.vstack((row['detected_pick_position'],row['measured_hand_centers']))
            p=world.apply(est.inv().apply(target-row['estimate_position']))+state['base_position']
            rel=cube.inv().apply(p-pose[:3])*1000
            phases.setdefault(row['pick_phase'],dict(time_s=t,rim_used=row.get('cup_rim_used',False),
                target_error_mm=rel[0].round(2).tolist(),palm_centers_mm=rel[1:].round(2).tolist()))
            points.append([t,*rel.flatten()])
    (run/'cup_pose_check.json').write_text(json.dumps(phases,indent=2))
    if points:
        np.savetxt(run/'cup_pose_check.csv',points,delimiter=',',header='time_s,tx,ty,tz,lx,ly,lz,rx,ry,rz')
    print(run.name,phases)

if __name__=='__main__':
    for name in sys.argv[1:]:
        analyze(Path(name))

