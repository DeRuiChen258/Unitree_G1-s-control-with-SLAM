"""Simulation time to manipulation events, independent of process wall time."""
import sys,json
from pathlib import Path

def timings(run):
    phases={}
    steps=[]
    for line in (run/'control.jsonl').open():
        r=json.loads(line)
        phase=r.get('pick_phase')
        if phase:phases.setdefault(phase,r['timestamp'])
        if r['gait_completed_steps']>len(steps):steps.append(r['timestamp'])
    contacts=json.loads((run/'hand_contacts.json').read_text())
    first=[min((v['first'] for k,v in contacts.items() if k.startswith(side) and '/TargetObject/' in k),default=None)
           for side in ('left','right')]
    both=max(first) if None not in first else None
    measured=json.loads((run/'object_lift_v1.json').read_text())
    return dict(run=run.name,completed_steps=len(steps),arm_start_s=phases.get('OPEN'),
                each_hand_has_touched_s=both,
                reach_duration_s=both-phases['OPEN'] if both is not None and 'OPEN' in phases else None,
                bilateral_samples=measured['bilateral_loaded_steps'],lift=measured['physical_lift_observed'],
                phases=phases)

if __name__=='__main__':
    print(json.dumps([timings(Path(d)) for d in sys.argv[1:]],indent=2))
