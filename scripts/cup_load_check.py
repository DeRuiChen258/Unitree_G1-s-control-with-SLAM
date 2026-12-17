"""Offline load validation. Compare signed inward forces in the same frame."""
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def compare(run):
    data=np.loadtxt(run/'grip_force.csv',delimiter=',',skiprows=1,ndmin=2)
    readings=[]
    axis=None
    with (run/'evaluation.jsonl').open() as physics:
        for line in (run/'control.jsonl').open():
            r=json.loads(line)
            if 'pick_phase' not in r:
                continue
            est=Rotation.from_quat(np.roll(r['estimate_quaternion_wxyz'],-1))
            if axis is None:
                x,y=est.as_matrix()[:2,0]
                axis=np.array([-y,x,0.])/np.hypot(x,y)
            if r.get('estimated_side_load_N') is None:
                continue
            t=r['timestamp']
            ix=np.searchsorted(data[:,0],t+1e-7)
            if ix<2:
                continue
            for raw in physics:
                state=json.loads(raw)
                if state['timestamp']>=t-1e-7:
                    break
            assert abs(state['timestamp']-t)<1e-7 and abs(data[ix-1,0]-t)<1e-7
            world=Rotation.from_quat(state['base_quaternion_xyzw'])
            normal=world.apply(est.inv().apply(axis))
            avg=data[ix-2:ix].mean(axis=0)
            readings.append([t,*r['estimated_side_load_N'],-avg[2:5]@normal,avg[5:8]@normal,
                             r['squeeze_correction_m'],1000*avg[1]])
    a=np.array(readings)
    if len(a)<40 or not np.allclose(np.diff(a[:,0]),.005):
        raise ValueError("Need continuous load samples at 200 Hz")
    np.savetxt(run/'cup_load_check.csv',a,delimiter=',',
               header='time_s,est_left_N,est_right_N,left_N,right_N,correction_m,clearance_mm')
    windows=a[:len(a)//40*40].reshape(-1,40,7).mean(axis=1)
    error=windows[:,1:3]-windows[:,3:5]
    stats=dict(window_s=.2,windows=len(error),mean_absolute_error_N=np.mean(abs(error),axis=0).tolist(),
               max_correction_m=float(a[:,5].max()),peak_time_s=float(a[a[:,6].argmax(),0]))
    (run/'cup_load_check.json').write_text(json.dumps(stats,indent=2))
    print(stats)
    print(windows.round(3))


if __name__=='__main__':
    compare(Path(sys.argv[1]))

