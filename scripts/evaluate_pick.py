"""Independent object-only development check. Never use in the controller."""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def lowest_z(pose, size, segments=None):
    vertical=Rotation.from_quat(pose[3:]).as_matrix()[2]
    if segments is None:
        return pose[2]-abs(vertical)@size/2
    # The circular rim and base share the same polygon in local coordinates.
    angle=np.arctan2(-vertical[1],-vertical[0])
    step=2*np.pi/segments
    radial=np.hypot(*vertical[:2])*np.cos(angle-round(angle/step)*step)
    return pose[2]-(abs(vertical[2])*size[2]+radial*size[0])/2


def sample(row, size, top, mass, segments=None):
    pose=np.asarray(row["object_pose_xyz_xyzw"],float)
    if pose.shape!=(7,) or not np.isfinite(pose).all() or abs(np.linalg.norm(pose[3:])-1)>.001:
        raise ValueError("Invalid rigid object pose")
    clearance=lowest_z(pose,size,segments)-top
    hands=np.zeros((2,3))
    table=0.
    other=False
    for c in row['contacts']:
        a,b=c['a'],c['b']
        if '/TargetObject/' not in a and '/TargetObject/' not in b:
            continue
        target_b='/TargetObject/' in b
        source=a if target_b else b
        force=np.asarray(c['force_world_N'],float)*(1 if target_b else -1)
        if not np.isfinite(force).all():
            raise ValueError("Invalid force")
        if '/PlatformTable/' in source:
            table+=max(0.,force[2])
        elif '/Robot/' in source and '/left_rubber_hand/' in source:
            hands[0]+=force
        elif '/Robot/' in source and '/right_rubber_hand/' in source:
            hands[1]+=force
        elif np.linalg.norm(force)>.01:
            other=True
    both=bool(np.all(np.linalg.norm(hands,axis=1)>=1.))
    lift=bool(clearance>=.05 and both and hands[:,2].sum()>=.8*mass*9.81 and table<=.01 and not other)
    return float(clearance),table,both,lift


def score(run):
    def read(name):
        return json.loads((run/name).read_text())
    layout=read('scene_evaluator_only/layout_evaluator_only.json')
    summary=read('summary.json')
    if layout['task'] not in ('task05','task06') or layout['task']!=summary['mission'] or summary['run_id']!=run.name:
        raise ValueError('Mission mismatch')
    objects={o['name']:o for o in layout['objects']}
    cube=objects['TargetObject']
    table=objects['PlatformTable']
    top=table['center'][2]+table['size'][2]/2
    dt=read('episode_config.json')['physics_dt_s']
    if not cube['dynamic'] or cube['mass_kg']<=0 or not 0<dt<.01:
        raise ValueError('Expected a dynamic object and a physics clock')
    supported=False
    peak=-np.inf
    since=None
    best=0.
    both_steps=steps=0
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for steps,line in enumerate(f,1):
            row=json.loads(line)
            t=row['timestamp']
            if not np.isfinite(t) or abs(t-steps*dt)>1e-6 or row['ncon']!=len(row['contacts']):
                raise ValueError('Missing contact samples')
            clearance,load,both,lift=sample(row,np.asarray(cube['size']),top,cube['mass_kg'],cube.get('mesh_segments'))
            supported |= bool(load>=cube['mass_kg']*9.81*.8 and abs(clearance)<.004)
            peak=max(peak,clearance)
            both_steps+=int(both)
            if supported and lift:
                if since is None:
                    since=t
                best=max(best,t-since)
            else:
                since=None
    if not steps or steps!=summary['evaluation']['samples']:
        raise ValueError('Incomplete object recording')
    return dict(scope='Object-only development diagnostic; does not certify mission or physics',
                run=run.name,steps=steps,observed_table_support=supported,peak_bottom_clearance_m=peak,
                bilateral_loaded_steps=both_steps,longest_continuous_hold_s=best,
                physical_lift_observed=best>=1.,mission_acceptance=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    run=parser.parse_args().run
    result=score(run)
    with (run/'object_lift_v1.json').open('x') as f:
        json.dump(result,f,indent=2)
    print(result)
