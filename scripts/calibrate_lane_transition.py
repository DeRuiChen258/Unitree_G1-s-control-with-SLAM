"""Camera/encoder residual of the first same-foot transfer from crest to continued descent."""
import argparse
import hashlib
import json
import statistics
from pathlib import Path
import math


def transfer_sample(plans):
    goals={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    groups={}
    for p in plans:
        if p.get('component')!='visual_dynamic_landing_bias' or not p.get('lateral_measurement'):continue
        i=p['source_event_index'];g=goals[i];comp=g['landing_position_compensation']
        pred=comp.get('same_foot_prediction')
        if not pred or pred['prior_event']!=i-2 or pred['prior_side']!=g['side']:continue
        if comp['offset_context']!='CONTINUED_DESCENT':continue
        prev=goals[i-2]['landing_position_compensation']
        if prev['offset_context']!='CREST_DESCENT':continue
        m=p['lateral_measurement'];ts=m['timestamp_s'];error=m['desired_minus_foot_m']
        if not math.isfinite(error) or abs(error)>.085 or g['side']!=p['side']:raise ValueError('Invalid sample')
        groups.setdefault((i,g['side']),{})[ts]=error
    if len(groups)!=1:raise ValueError('Expected one first same-foot descent transition per trial')
    (i,side),samples=next(iter(groups.items()))
    return dict(event=i,side=side,samples_m=list(samples.values()),residual_m=statistics.median(samples.values()))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('runs',type=Path,nargs='+')
    p.add_argument('--base',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();cfg=json.loads(a.base.read_text());records=[]
    for run in a.runs:
        profile=json.loads((run/'source_case_profile.json').read_text())
        if profile['landing_position_calibration']!=cfg or not profile['same_foot_alignment']:raise ValueError('Different baseline')
        path=run/'planning.json'
        records.append(dict(run=run.name,sha256=hashlib.sha256(path.read_bytes()).hexdigest(),**transfer_sample(json.loads(path.read_text()))))
    if len({r['sha256'] for r in records})<2 or len({r['side'] for r in records})!=1:raise ValueError('Need distinct trials for one side')
    offset=statistics.median(r['residual_m'] for r in records)
    if any(r['residual_m']*offset<=0 for r in records):raise ValueError('Opposing residuals')
    cfg['lane_transfer']=dict(scope=__doc__,records=records,side=records[0]['side'],offset_m=offset)
    with a.output.open('x') as out:json.dump(cfg,out,indent=2)
    print(cfg['lane_transfer'])
