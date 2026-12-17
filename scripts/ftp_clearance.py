"""Offline FK and nearest distances using recorded Lab joints and cup poses."""
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import mujoco as mj
import numpy as np
from simulation.inspire_hands import articulated_g1


def audit(run):
    names=json.loads((run/'evaluation.torque_schema.json').read_text())['joint_order']
    start=next((x['timestamp'] for x in map(json.loads,(run/'control.jsonl').open()) if 'ftp_targets' in x),None)
    if start is None:
        raise ValueError('No grasp attempt')
    with (run/'physics_audit/contacts.jsonl').open() as stream:
        center=json.loads(next(stream))['object_pose_xyz_xyzw'][:2]
    m=articulated_g1(table_xy=center,audit=True)
    d=mj.MjData(m)
    order=[m.joint(k).qposadr[0] for k in names]
    assert sorted(order)==list(range(7,60))
    tags=[m.body(i).name for i in m.geom_bodyid]
    bore=m.geom('bore').id
    groups=[[g for g,label in enumerate(tags) if label.startswith('right_'+digit+'_')]
            for digit in ['thumb','index','middle','ring','little']]
    pad=m.body('left_palm_force_sensor').id
    assert all(groups)
    rows=[]
    with (run/'physics_audit/contacts.jsonl').open() as contacts,(run/'evaluation.jsonl').open() as states:
        for a,b in zip(contacts,states,strict=True):
            x=json.loads(a)
            if x['timestamp']<start:
                continue
            y=json.loads(b)
            if abs(x['timestamp']-y['timestamp'])>1e-6:
                raise ValueError('Inconsistent timestamps')
            pose=x['object_pose_xyz_xyzw']
            d.qpos[:7]=np.r_[y['base_position'],np.roll(y['base_quaternion_xyzw'],1)]
            d.qpos[order]=y['joint_position']
            d.qpos[60:]=np.r_[pose[:3],np.roll(pose[3:],1)]
            mj.mj_fwdPosition(m,d)
            distances=[min(mj.mj_geomDistance(m,d,g,bore,.5,None) for g in group) for group in groups]
            palm=d.xpos[pad]-d.xpos[m.body('cup').id]
            rows.append([x['timestamp'],*distances,*palm])
    data=np.array(rows)
    np.savez_compressed(run/'ftp_clearance.npz',samples=data,fields=['t','thumb','index','middle','ring','little','pad_dx','pad_dy','pad_dz'])
    result=dict(samples=len(rows),min_bore_clearance_m=data[:,1:6].min(axis=0).tolist(),
                final_pad_relative_m=data[-1,6:].tolist(),bore_overlap_steps=int(np.any(data[:,1:6]<0,axis=1).sum()),
                scope='Independent CAD replay of sampled configurations. Bore volume includes 165 mm above rim.')
    (run/'ftp_clearance.json').write_text(json.dumps(result,indent=2))
    print(result)


if __name__=='__main__':
    audit(Path(sys.argv[1]))
