"""Locate actual hand contacts in object coordinates. Offline diagnostics only."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation


def analyze(run):
    obj=next(o for o in json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())['objects']
             if o['name']=='TargetObject')
    half=np.asarray(obj['size'])/2
    rows=[]
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for line in f:
            if 'rubber_hand' not in line:continue
            row=json.loads(line)
            pose=row['object_pose_xyz_xyzw']
            rot=Rotation.from_quat(pose[3:]).inv()
            for contact in row['contacts']:
                names=contact['a']+' '+contact['b']
                if '_rubber_hand/' not in names or '/TargetObject/' not in names:continue
                if np.linalg.norm(contact['force_world_N'])<=1.:continue
                p=rot.apply(np.asarray(contact['position_world'])-pose[:3])
                rows.append([row['timestamp'],float('right_rubber_hand' in names),*p])
    output={}
    for side,label in enumerate(['left','right']):
        xyz=np.asarray([x[2:] for x in rows if x[1]==side])
        output[label]=dict(contact_points=len(xyz))
        if len(xyz):
            output[label].update(median_position_mm=(np.median(xyz,axis=0)*1000).tolist(),
                near_top_fraction=float(np.mean(xyz[:,2]>=half[2]-.005)),
                near_side_middle_fraction=float(np.mean(((np.linalg.norm(xyz[:,:2],axis=1) if obj.get('shape')=='cup' else abs(xyz[:,1]))>=half[1]-.005)&
                    (abs(xyz[:,2])<=half[2]/2))))
    (run/'grip_patch.json').write_text(json.dumps(output,indent=2))
    print(run.name,output)


if __name__=='__main__':
    for arg in sys.argv[1:]:analyze(Path(arg))
