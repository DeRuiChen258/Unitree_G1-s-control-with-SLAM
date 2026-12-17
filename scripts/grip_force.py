"""Per-step hand, table and object evidence for a completed simulation."""
import sys,json
from pathlib import Path
import numpy as np
if __package__:
    from .evaluate_pick import lowest_z
else:
    from evaluate_pick import lowest_z


def longest(mask,dt):
    edges=np.diff(np.r_[0,mask,0])
    return float(max(0,max(np.flatnonzero(edges==-1)-np.flatnonzero(edges==1),default=0)-1)*dt)


def analyze(run):
    objects=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())['objects']
    cube,table=[next(x for x in objects if x['name']==name) for name in ('TargetObject','PlatformTable')]
    weight=cube['mass_kg']*9.81
    dt=json.loads((run/'episode_config.json').read_text())['physics_dt_s']
    rows=[]
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for i,line in enumerate(f,1):
            r=json.loads(line)
            assert abs(r['timestamp']-i*dt)<1e-6
            obj=r['object_pose_xyz_xyzw']
            bottom=lowest_z(obj,cube['size'],cube.get('mesh_segments'))
            h=bottom-table['center'][2]-table['size'][2]/2
            force=np.zeros((3,3))
            for c in r['contacts']:
                for sign,a,b in [(1,c['a'],c['b']),(-1,c['b'],c['a'])]:
                    if '/TargetObject/' not in b:continue
                    for j,name in enumerate(('left_rubber_hand','right_rubber_hand','PlatformTable')):
                        if '/'+name+'/' in a:force[j]+=sign*np.array(c['force_world_N'])
            rows.append([r['timestamp'],h,*force.ravel()])
    data=np.asarray(rows)
    both=(np.linalg.norm(data[:,2:5],axis=1)>=1)&(np.linalg.norm(data[:,5:8],axis=1)>=1)
    score=json.loads((run/'object_lift_v1.json').read_text())
    assert both.sum()==score['bilateral_loaded_steps'] and len(data)==score['steps']
    if both.any():
        start=np.flatnonzero(both)[0]
        result=dict(weight_N=weight,continuous_bilateral_s=longest(both,dt),
                    continuous_bilateral_above_weight_s=longest(both&(data[:,4]+data[:,7]>=weight),dt),
                    peak_clearance_after_contact_mm=1000*float(max(data[start:,1])))
        print(run.name,result)
        (run/'grip_force.json').write_text(json.dumps(result,indent=2))
        np.savetxt(run/'grip_force.csv',data[start:],delimiter=',',comments='',
                   header='time_s,clearance_m,left_x,left_y,left_z,right_x,right_y,right_z,table_x,table_y,table_z')


if __name__=='__main__':
    for path in sys.argv[1:]:analyze(Path(path))
