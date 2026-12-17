"""Independent post-exit scorer. A moving loaded sole is not a camera calibration residual."""
from pathlib import Path
import numpy as np,mujoco as mj,json
data=json.load(open('results/reports/landing_trials_v54.json'))
for trial in data:
    run=Path(trial['run']);m=mj.MjModel.from_binary_path(str(run/'model.mjb'));d=mj.MjData(m)
    qi=m.jnt_qposadr[m.actuator_trnid[:,0]]
    physical=[json.loads(l) for l in (run/'physics.jsonl').open()]
    row=trial['rows'][1];foot=m.body('left_ankle_roll_link').id
    t0=row['end_s'];t1=trial['rows'][2]['end_s']
    trajectory=[]
    for p in physical:
        if not t0<=p['timestamp']<=t1:continue
        total=sum(abs(c['force_world_N'][2]) for c in p['contacts'] if foot in m.geom_bodyid[c['geoms']] and m.geom('stairs_12').id in c['geoms'] and c['allowed_sole_support'] and c['loaded'])
        d.qpos[:3]=p['root_position_world'];d.qpos[3:7]=p['root_quaternion_wxyz'];d.qpos[qi]=p['joint_position']
        mj.mj_kinematics(m,d);rotation=d.xmat[foot].reshape(3,3)
        sole=d.xpos[foot]+rotation@np.array([.035,0,-.035])
        trajectory.append([p['timestamp'],*sole,rotation[2,2],total])
    arr=np.array(trajectory);flat=arr[(arr[:,4]>=.99)&(arr[:,5]>=20)]
    initial=flat[flat[:,0]<=t0+.15];start=np.median(initial[:,1:4],axis=0)
    shift=(flat[:,1:4]-start)*1000
    i=np.argmax(np.linalg.norm(shift[:,:2],axis=1))
    info=dict(peak_xy_displacement_mm=float(np.linalg.norm(shift[i,:2])),dx_mm=float(shift[i,0]),dy_mm=float(shift[i,1]),
        timestamp_s=float(flat[i,0]),load_N=float(flat[i,5]),flat_loaded_samples=len(flat),window_s=[t0,t1])
    print(trial['version'],np.round([info[k] for k in list(info)[:5]],2))
    info['first_last_flat_loaded_s']=[flat[0,0],flat[-1,0]]
    info['largest_gap_ms']=float(1000*np.max(np.diff(flat[:,0])))
    info['end_window_covered']=bool(t1-flat[-1,0]<.01)
    info['loaded_trace_columns']=['time_s','dx_mm','dy_mm','up','force_N']
    info['loaded_trace']=np.column_stack((flat[:,0],shift[:,:2],flat[:,4:])).round(4).tolist()
    print(info['first_last_flat_loaded_s'],round(info['largest_gap_ms']))
    trial['stance_2']=info
Path('results/reports/landing_stance_v54.json').write_text(json.dumps(data,indent=2)+'\n')
