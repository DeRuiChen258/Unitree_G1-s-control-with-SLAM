"""Calibrate descent reference bias from synchronized camera/encoder data.

Only the first qualified descent for each foot defines its initial bias.
Alternatively group observed crest and continued descents, with equal event
weight. These are numeric bias classes, not a memorized course position table.
No scene, simulator pose, evaluator report or physical truth is read.
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.replay_dynamic_landing import replay


def first_landing_priors(measurements,decisions):
    groups={}
    for row in measurements:
        index=row['source_event_index'];decision=decisions[index]
        applied=decision['landing_position_compensation']['applied_forward_m']
        observed=row['measurement']
        required=applied+observed['centre_minus_foot_m']
        groups.setdefault(index,[]).append({'timestamp_s':observed['timestamp_s'],
            'applied_reference_offset_m':applied,'visual_centre_minus_sole_m':observed['centre_minus_foot_m'],
            'required_reference_offset_m':required,'edge_bracket_m':observed['edge_bracket_m']})
    records={}
    for index,samples in sorted(groups.items()):
        side=decisions[index]['side']
        if side in records:continue
        value=float(np.median([s['required_reference_offset_m'] for s in samples]))
        if not np.isfinite(value) or abs(value)>.15:raise ValueError('Initial landing reference calibration range')
        records[side]={'side':side,'source_event_index':index,'offset_m':value,'samples':samples}
    if set(records)!={0,1}:raise ValueError('Both feet need a qualified first descent measurement')
    return [records[side] for side in range(2)]


def terrain_transition_priors(measurements,decisions):
    groups={}
    for row in measurements:
        index=row['source_event_index'];p=decisions[index]
        if not (p.get('observed_tread') or {}).get('source_descending_transition'):continue
        prior=decisions.get(index-1,{}).get('observed_tread') or {}
        context='CONTINUED_DESCENT' if prior.get('source_descending_transition') else 'CREST_DESCENT'
        applied=p['landing_position_compensation']['applied_forward_m']
        required=applied+row['measurement']['centre_minus_foot_m']
        if not np.isfinite(required) or abs(required)>.15:raise ValueError('Terrain transition calibration range')
        group=groups.setdefault(index,{'source_event_index':index,'side':p['side'],'offset_context':context,'samples':[]})
        group['samples'].append({'timestamp_s':row['measurement']['timestamp_s'],
            'applied_reference_offset_m':applied,'visual_centre_minus_sole_m':row['measurement']['centre_minus_foot_m'],
            'required_reference_offset_m':required})
    records=[];offsets={}
    for group in groups.values():
        group['offset_m']=float(np.median([s['required_reference_offset_m'] for s in group['samples']]))
        records.append(group)
    for context in ['CREST_DESCENT','CONTINUED_DESCENT']:
        selected=[r for r in records if r['offset_context']==context]
        if not selected:raise ValueError('Both observed descent transition contexts required')
        if context=='CONTINUED_DESCENT' and {r['side'] for r in selected}!={0,1}:
            raise ValueError('Continued descent calibration requires both feet')
        offsets[context]=float(np.median([r['offset_m'] for r in selected]))
    return offsets,records


def calibrate(run,terrain_context=False):
    sensor_replay=replay(run)
    plans=json.loads((run/'planning.json').read_text())
    decisions={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    records=first_landing_priors(sensor_replay['measurements'],decisions)
    offsets={str(r['side']):r['offset_m'] for r in records};extra={'per_side_diagnostic_m':offsets}
    if terrain_context:
        offsets,records=terrain_transition_priors(sensor_replay['measurements'],decisions)
        extra={'terrain_transition_offsets_m':offsets}
    return {'version':2,'scope':__doc__,'source_run':str(run.resolve()),
        'method':'TERRAIN_TRANSITION_CAMERA_ENCODER_REQUIRED_REFERENCE' if terrain_context else 'FIRST_DESCENDING_CAMERA_ENCODER_REQUIRED_REFERENCE_PER_FOOT',
        'direction':'ORIGINAL_SOURCE_DESCENT_ONLY','forward_offset_m':float(np.median(list(offsets.values()))),
        **extra,'lateral_offset_m':0.,'vertical_offset_m':0.,'records':records,
        'source_record_sha256':{f:hashlib.sha256((run/f).read_bytes()).hexdigest()
            for f in ['control.json','planning.json','vision/trace.json','source_case_profile.json']},
        'paired_camera_encoder_frames':sensor_replay['paired_camera_encoder_frames'],
        'unpaired_frames':sensor_replay['unpaired_frames'],
        'runtime_geometric_support_required':True,'controller_functions_and_parameters_changed':False,
        'user_authorization':'根据结果直接修正落正落脚偏移量；采用偏移视觉算法动态补偿位置',
        'motion_acceptance':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--terrain-context',action='store_true',help='Separate visually observed crest descent and continued descent reference biases')
    a=p.parse_args()
    if a.output.exists():p.error('Preserve prior calibration; new output required')
    report=calibrate(a.run.resolve(),a.terrain_context);a.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ['method','forward_offset_m','paired_camera_encoder_frames','unpaired_frames','records']},indent=2))
