"""Compare actual cup translation with the clearance peak. No actor access."""
import sys,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def compare(run):
    data=np.loadtxt(run/'grip_force.csv',delimiter=',',skiprows=1,ndmin=2)
    peak=data[:,1].argmax()
    start=data[0,0]
    rows=[]
    with (run/'physics_audit/contacts.jsonl').open() as file:
        for line in file:
            if '/TargetObject/' not in line and 'object_pose_xyz_xyzw' not in line:
                continue
            row=json.loads(line)
            if row['timestamp']<start-1e-6:
                continue
            rows.append(row['object_pose_xyz_xyzw'])
    pose=np.array(rows)
    assert len(pose)==len(data)
    delta=1000*(pose[:,:3]-pose[0,:3])
    tilt=np.degrees(np.arccos(np.clip(Rotation.from_quat(pose[:,3:]).as_matrix()[:,2,2],-1,1)))
    result=dict(peak_s=data[peak,0],clearance_mm=data[peak,1]*1000,
                translation_at_peak_mm=delta[peak].tolist(),tilt_at_peak_deg=tilt[peak],
                final_translation_mm=delta[-1].tolist(),final_tilt_deg=tilt[-1])
    np.savetxt(run/'cup_drift.csv',np.column_stack([data[:,0],delta,tilt,data[:,1]*1000]),
               delimiter=',',header='time_s,x_mm,y_mm,z_mm,tilt_deg,clearance_mm')
    (run/'cup_drift.json').write_text(json.dumps(result,indent=2))
    print(run.name,result)


if __name__=='__main__':
    for arg in sys.argv[1:]:
        compare(Path(arg))
