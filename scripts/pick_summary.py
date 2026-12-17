"""Development evidence and target error in the measured base frame."""
import json
from pathlib import Path
import sys
import numpy as np
from scipy.spatial.transform import Rotation


def metrics(run):
    read=lambda f:json.loads((run/f).read_text())
    cfg=read('episode_config.json')
    dt=cfg['physics_dt_s']
    obs=read('vision/trace.json')
    observed={round(o['timestamp']/dt):o for o in obs if o.get('detected') and o.get('valid')}
    ctrl={}
    phases={}
    with (run/'control.jsonl').open() as stream:
        for r in map(json.loads,stream):
            k=round(r['timestamp']/dt)
            if k in observed:ctrl[k]=r
            state=r.get('pick_phase',r['behavior_state'])
            phases.setdefault(state,r['timestamp'])
    errors=[]
    with (run/'evaluation.jsonl').open() as body,(run/'physics_audit/contacts.jsonl').open() as contacts:
        for i,(b,c) in enumerate(zip(body,contacts,strict=True),1):
            if i not in ctrl:continue
            ev=json.loads(b)
            contact=json.loads(c)
            r=ctrl[i]
            assert abs(ev['timestamp']-r['timestamp'])<1e-6 and abs(contact['timestamp']-r['timestamp'])<1e-6
            actual=Rotation.from_quat(ev['base_quaternion_xyzw']).inv().apply(
                np.asarray(contact['object_pose_xyz_xyzw'][:3])-ev['base_position'])
            local=Rotation.from_quat(np.roll(r['estimate_quaternion_wxyz'],-1)).inv().apply(
                np.asarray(observed[i]['target_position'])-r['estimate_position'])
            errors.append(local-actual)
    lift=read('object_lift_v1.json')
    result=dict(run=run.name,phases=phases,detected_frames=len(observed),frames=len(obs),
                synchronized_samples=len(errors),object_audit=lift,
                median_base_relative_error_m=np.median(errors,axis=0).tolist() if errors else None,
                median_norm_m=float(np.median(np.linalg.norm(errors,axis=1))) if errors else None)
    print(run.name,phases,len(errors),result['median_norm_m'])
    return result


if __name__=='__main__':
    values=[metrics(Path('results/runs')/arg) for arg in sys.argv[1:]]
    Path('results/reports/'+sys.argv[-1]+'_comparison.json').write_text(json.dumps(values,indent=2))
