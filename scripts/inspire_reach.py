"""Offline wrist reach screen using recorded estimator state, without ground truth."""
import argparse
import json
from pathlib import Path

import mujoco as mj
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as R


def screen(run, bench, drop):
    with (run/'control.jsonl').open() as stream:
        row=next(r for r in map(json.loads,stream) if r.get('pick_phase')=='CLOSE')
    m=mj.MjModel.from_xml_path('assets/generated/g1_cad_dynamics.xml')
    d=mj.MjData(m)
    d.qpos[:]=np.r_[row['estimate_position'],row['estimate_quaternion_wxyz'],row['joint_position']]
    d.qpos[2]-=drop
    center=np.array(row['detected_pick_position'])
    heading=np.arctan2(*(center[:2]-d.qpos[:2])[::-1])
    trace=np.load(bench/'motion.npz')
    poses=trace['qpos']
    records=[]
    for side,start,arm in [('right',0,22),('left',15,15)]:
        idx=np.arange(7+arm,14+arm)
        assert all(m.joint(i-6).name.startswith(side) for i in idx)
        body=m.body(side+'_wrist_yaw_link').id
        initial=d.qpos[idx].copy()
        lo,hi=m.jnt_range[idx-6].T
        local=R.identity() if side=='right' else R.from_euler('x',.065)*R.from_quat([-.5,.5,-.5,.5])
        for yaw in sorted(set(range(-90,91,15)) | set(range(31,45))):
            turn=R.from_euler('z',heading+np.deg2rad(yaw))
            aim=turn*local
            q=np.clip(initial,lo+.02,hi-.02)
            for t in ([.1,.9,2.5,3.7,7.] if side=='right' else [3.7,4.4,4.9,7.]):
                state=poses[round(t/float(trace['dt']))-1]
                target=center+turn.apply(state[start:start+3]-[0,0,.07])
                def residual(x):
                    d.qpos[idx]=x
                    mj.mj_kinematics(m,d)
                    error=(aim*R.from_matrix(d.xmat[body].reshape(3,3)).inv()).as_rotvec()
                    return np.r_[d.xpos[body]-target,.12*error]
                q=least_squares(residual,q,bounds=(lo+.02,hi-.02),max_nfev=80).x
                diff=residual(q)
                records.append(dict(side=side,yaw_deg=yaw,t=t,mm=1000*np.linalg.norm(diff[:3]),
                                    deg=np.rad2deg(np.linalg.norm(diff[3:])/.12),joints=q.tolist()))
        d.qpos[idx]=initial
    dest=f'reach_drop_{round(drop*1000)}.json' if drop else 'reach.json'
    (bench/dest).write_text(json.dumps(dict(source=run.name,hypothetical_drop_m=drop,time=row['timestamp'],samples=records),indent=2))
    for side in ('left','right'):
        candidates=[]
        for yaw in sorted(set(range(-90,91,15)) | set(range(31,45))):
            samples=[r for r in records if r['side']==side and r['yaw_deg']==yaw]
            candidates.append((max(r['mm']+2*r['deg'] for r in samples),yaw,
                               max(r['mm'] for r in samples),max(r['deg'] for r in samples)))
        print(side,sorted(candidates)[:2])


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('bench',type=Path)
    parser.add_argument('--drop',type=float,default=0.)
    args=parser.parse_args()
    screen(args.run,args.bench,args.drop)
