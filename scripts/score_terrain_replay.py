"""Offline evaluator: score sensor-only replay using closed-run physical truth.

This file and its outputs never enter the actor.
"""
import argparse
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def score(replay):
    run=Path(replay['source_run'])
    controls=json.loads((run/'control.json').read_text());ct=np.array([c['timestamp'] for c in controls])
    physics=[json.loads(line) for line in (run/'physics.jsonl').open()];pt=np.array([p['timestamp'] for p in physics])
    stairs=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())['stairs'][11:]
    frame=np.array(replay['map_frame_rotation']);origin=np.array(replay['map_frame_origin']);records=[]
    for record in replay['records']:
        now=record['timestamp_s']
        if now>27.:continue
        c=controls[int(np.argmin(abs(ct-now)))];p=physics[int(np.argmin(abs(pt-now)))]
        if max(abs(c['timestamp']-now),abs(p['timestamp']-now))>.0051:raise ValueError('Evaluator timestamp pairing')
        estimated=Rotation.from_quat(np.array(c['estimate_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
        actual=Rotation.from_quat(np.array(p['root_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
        R=actual@estimated.T;t=np.array(p['root_position_world'])-R@c['estimate_position']
        for section in record['bands']:
            for method in ['coarse','precise']:
                for band in section[method]:
                    if not band['back_is_boundary']:continue
                    centre=.5*(band['front_x_m']+band['back_x_m'])
                    local=np.array([centre,band['section_y_m'],band['height_m']]);world=R@(frame@local+origin)+t
                    tread=min(stairs,key=lambda s:abs(world[0]-np.mean(s['x_interval'])))
                    if abs(world[0]-np.mean(tread['x_interval']))>.14 or abs(world[2]-tread['top_m'])>.04:continue
                    records.append({'timestamp_s':now,'lane_y_m':section['lane_y_m'],'method':method,'surface':tread['name'],
                        'centre_world_x_error_m':float(world[0]-np.mean(tread['x_interval'])),
                        'observed_centre_case_x_m':float(centre),'front_bracket_m':band['front_bracket_m'],
                        'back_bracket_m':band['back_bracket_m']})
    pairs=[]
    for r in records:
        if r['method']!='precise':continue
        coarse=next((c for c in records if c['method']=='coarse' and all(c[k]==r[k]
            for k in ['timestamp_s','lane_y_m','surface'])),None)
        if coarse:pairs.append({'timestamp_s':r['timestamp_s'],'lane_y_m':r['lane_y_m'],'surface':r['surface'],
            'coarse_error_m':coarse['centre_world_x_error_m'],'precise_error_m':r['centre_world_x_error_m']})
    stats={}
    for key in ['coarse','precise']:
        values=np.abs([p[key+'_error_m'] for p in pairs])
        stats[key]={'paired_centres':len(values),'mean_absolute_error_m':float(values.mean()),
            'p95_absolute_error_m':float(np.percentile(values,95)),'maximum_absolute_error_m':float(values.max())}
    examples=[]
    for timestamp in [19.2,20.64,22.24,24.,25.6]:
        nearest=min(pairs,key=lambda p:abs(p['timestamp_s']-timestamp))['timestamp_s']
        examples.extend(p for p in pairs if p['timestamp_s']==nearest)
    return {'scope':__doc__,'source_run':str(run),'paired_statistics':stats,'pairs':pairs,'examples':examples,
        'coverage':{'coarse_centres':sum(r['method']=='coarse' for r in records),
            'precise_centres':sum(r['method']=='precise' for r in records),
            'missing_precise_centres':'Unobserved/stale/occluded boundaries remain unknown'},
        'motion_acceptance':False,'controller_changed':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('replay',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('New evaluator report required')
    r=score(json.loads(a.replay.read_text()));a.output.write_text(json.dumps(r,indent=2)+'\n');print(json.dumps(r['paired_statistics'],indent=2))
