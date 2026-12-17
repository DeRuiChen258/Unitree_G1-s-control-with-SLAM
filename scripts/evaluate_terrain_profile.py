"""Post-exit Task04 route and loaded-support audit. Never imported by an actor."""
from pathlib import Path
import argparse
import json
import math
import numpy as np


def route_evidence(profile, objects, xy, start, end, support):
    """Require entry, exit and profile-specific physical evidence."""
    if not len(xy) or not np.isfinite(xy).all() or not start < end:
        raise ValueError('Invalid trajectory or bounds')
    inside=xy[(xy[:,0]>=start)&(xy[:,0]<=end),1]
    crossed=bool(xy[0,0]<start and len(inside) and xy[-1,0]>end)
    missing=[]
    if profile=='narrow':
        gap=min(abs(o['center'][1])-.5*o['size'][1] for o in objects)
        path=bool(np.all(abs(inside)<gap))
    elif profile=='spaced_pillars':
        path=True
    elif profile in ('slope','random_steps','uneven','rubble','low_obstacles'):
        groups={}
        for obj in objects:
            name=obj['name'].removeprefix('terrain_')
            group=name.rsplit('_',1)[0] if profile=='rubble' else name
            groups.setdefault(group,set()).update(support.get(name,()))
        missing=[k for k,v in groups.items() if not v]
        path=bool(groups and not missing)
    else:
        raise ValueError('Unknown profile')
    return dict(crossed_bounds=crossed,missing_support_groups=missing,
                clearance_review_required=bool(profile=='low_obstacles' and missing),
                through=bool(crossed and path))


def score(run):
    meta = json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    summary = json.loads((run/'summary.json').read_text())
    goal = json.loads((run/'development_goal_evaluation_v1.json').read_text())
    if meta['task']!='task04' or summary['mission']!='task04' or goal['run_id']!=run.name:
        raise ValueError('Wrong mission or run')
    profile=meta['terrain_profile']
    objects=[o for o in meta['objects'] if o['name']!='VisualGoalMarker']
    if not objects:
        raise ValueError('Empty terrain')
    with (run/'evaluation.jsonl').open() as f:
        xy=np.array([json.loads(line)['base_position'][:2] for line in f])
    start=min(o['center'][0]-.5*o['size'][0] for o in objects)
    end=max(o['center'][0]+.5*o['size'][0] for o in objects)
    support={}
    with (run/'physics_audit/contacts.jsonl').open() as f:
        for line in f:
            row=json.loads(line)
            for c in row['contacts']:
                if not c['allowed'] or math.hypot(*c['force_world_N'])<=5:
                    continue
                labels=[c['a'],c['b']]
                if not any('/Robot/' in label and 'ankle_roll_link' in label for label in labels):
                    continue
                for label in labels:
                    if '/terrain_' in label:
                        name=label.split('/terrain_')[1].split('/')[0]
                        support.setdefault(name,set()).add(row['timestamp'])
    evidence=route_evidence(profile,objects,xy,start,end,support)
    return dict(scope='Development only. Physical route and loaded surface evidence, no rejection credit.',
                profile=profile,seed=meta['seed'],goal_distance_m=goal['independent_goal_distance_m'],
                start_x=start,end_x=end,final_x=float(xy[-1,0]),
                measured_support_samples={k:len(v) for k,v in support.items()},
                **evidence,goal_and_physics=goal['development_goal_physics_pass'],
                failed_checks=goal['failed_checks'],
                completed_section=bool(evidence['through'] and goal['development_goal_physics_pass']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('run',type=Path)
    args=p.parse_args()
    result=score(args.run)
    with (args.run/'terrain_profile_evaluation_v2.json').open('x') as f:
        json.dump(result,f,indent=2)
    print(result)
