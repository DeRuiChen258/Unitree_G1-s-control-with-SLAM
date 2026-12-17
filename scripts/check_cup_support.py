"""Verify underside support separately from bilateral side pinching."""
import json
import sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
if __package__:
    from .evaluate_pick import sample
else:
    from evaluate_pick import sample


def support_forces(row,height):
    pose=row['object_pose_xyz_xyzw']
    inverse=Rotation.from_quat(pose[3:]).inv()
    bottom=0.
    wall=np.zeros(3)
    for c in row['contacts']:
        a,b=c['a'],c['b']
        if '/TargetObject/' not in a+b:
            continue
        sign=1 if '/TargetObject/' in b else -1
        part,hand=(b,a) if sign==1 else (a,b)
        force=sign*np.asarray(c['force_world_N'])
        if part.endswith('/Base') and '/left_rubber_hand/' in hand:
            local=inverse.apply(np.asarray(c['position_world'])-pose[:3])
            normal=inverse.apply(c['normal_world'])
            if abs(local[2]+height/2)<.002 and abs(normal[2])>.75:
                bottom+=force[2]
        if '/TargetObject/Wall' in part and '/right_rubber_hand/' in hand:
            wall+=inverse.apply(force)
    return float(bottom),float(np.linalg.norm(wall[:2]))


def check(run):
    read=lambda p:json.loads((run/p).read_text())
    objects={o['name']:o for o in read('scene_evaluator_only/layout_evaluator_only.json')['objects']}
    cup=objects['TargetObject']
    table=objects['PlatformTable']
    top=table['center'][2]+table['size'][2]/2
    dt=read('episode_config.json')['physics_dt_s']
    size=np.asarray(cup['size'])
    assert cup['shape']=='cup' and cup['dynamic']
    initial=False
    best=0.
    since=None
    samples=[]
    steps=0
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for steps,line in enumerate(f,1):
            row=json.loads(line)
            t=row['timestamp']
            assert abs(t-steps*dt)<1e-6 and row['ncon']==len(row['contacts'])
            gap,load,both,lift=sample(row,size,top,cup['mass_kg'],cup['mesh_segments'])
            initial |= load>=.8*cup['mass_kg']*9.81 and abs(gap)<.004
            bottom,wall=support_forces(row,size[2])
            supported=initial and lift and bottom>=1. and wall>=.5
            if supported:
                if since is None:
                    since=t
                best=max(best,t-since)
            else:
                since=None
            samples.append((t,gap,bottom,wall,supported))
    assert steps and steps==read('summary.json')['evaluation']['samples']
    a=np.array(samples)
    result=dict(left_underside_peak_N=float(a[:,2].max()),right_wall_peak_N=float(a[:,3].max()),
                simultaneous_steps=int(a[:,4].sum()),longest_support_s=best,wall_and_base_verified=best>=1.)
    (run/'cup_support.json').write_text(json.dumps(result,indent=2))
    np.savetxt(run/'cup_support.csv',a,delimiter=',',header='time_s,gap_m,left_bottom_N,right_wall_N,valid')
    print(run.name,result)


if __name__=='__main__':
    for path in sys.argv[1:]:
        check(Path(path))

