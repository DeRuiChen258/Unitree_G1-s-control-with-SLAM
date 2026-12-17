"""Calibrate landing position from recorded camera edges and own encoders.

No simulator state, course layout or evaluator truth is read. A measured
current far edge and previously observed tread width locate the tread centre
at landing. Missing observations are rejected, not filled into an actor map.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import visual_control as native


def calibrate(run,replay):
    rows=json.loads((run/'control.json').read_text());times=np.array([c['timestamp'] for c in rows])
    plans=json.loads((run/'planning.json').read_text());profile=json.loads((run/'source_case_profile.json').read_text())
    model=native.RigidModel(profile['source_model']);frame=np.array(replay['map_frame_rotation']);origin=np.array(replay['map_frame_origin'])
    epoch=next(c['terrain_task']['single_epoch_s'] for c in rows if 'single_epoch_s' in c['terrain_task'])
    events={}
    for p in plans:
        if p.get('accepted') and 'source_event_index' in p:events[p['source_event_index']]=p
    records=[]
    for index,p in events.items():
        previous=events.get(index-1);band=p.get('observed_tread')
        if not previous or not band or not previous.get('observed_tread'):continue
        if band['observed_height_case_m']>=previous['observed_tread']['observed_height_case_m']-.08:continue
        width=band['back_case_x_m']-band['front_case_x_m']
        if not .23<=width<=.4:continue
        end=epoch+p['source_event_end_s'];side=p['side'];observations=[]
        for f in replay['records']:
            now=f['timestamp_s']
            if not end<=now<=end+.2:continue
            c=rows[int(np.argmin(abs(times-now)))]
            if abs(c['timestamp']-now)>.005 or not c['measured_foot_contact'][side] or c['foot_load'][side]<20.:continue
            model.update(np.array(c['estimate_position']),np.array(c['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),
                np.array(c['joint_position']),np.array(c['joint_velocity']))
            state=model.state()
            if state.foot_rotation[side][2,2]<.99:continue
            foot=(np.array(c['feet'][side])-origin)@frame;candidates=[]
            for e in f['edges']:
                a,b=(np.array([e['endpoint_a_m'],e['endpoint_b_m']])-origin)@frame
                if max(abs(a[2]-foot[2]),abs(b[2]-foot[2]))>.025:continue
                if abs(b[1]-a[1])<1e-6 or not min(a[1],b[1])<=foot[1]<=max(a[1],b[1]):continue
                x=a[0]+(foot[1]-a[1])*(b[0]-a[0])/(b[1]-a[1])
                if not .07<=x-foot[0]<=.3:continue
                candidates.append((e['position_bracket_m'],float(x)))
            if not candidates:continue
            bracket,far=min(candidates);centre=far-.5*width
            observations.append({'timestamp_s':now,'foot_case_x_m':float(foot[0]),'far_edge_case_x_m':far,
                'observed_tread_width_m':width,'centre_minus_foot_x_m':float(centre-foot[0]),'edge_bracket_m':bracket})
        if observations:
            offset=float(np.median([o['centre_minus_foot_x_m'] for o in observations]))
            records.append({'source_event_index':index,'side':side,'offset_m':offset,'observations':observations})
    if len(records)<3:raise ValueError('At least three camera/flat-loaded encoder landing measurements required')
    offsets=np.array([r['offset_m'] for r in records]);offset=float(np.median(offsets))
    if not 0.<offset<=.08:raise ValueError('Calibration outside supported forward reference range')
    files=['control.json','planning.json','vision/trace.json','source_case_profile.json']
    return {'version':1,'scope':__doc__,'source_run':str(run),'method':'MEDIAN_CURRENT_CAMERA_EDGE_CENTRE_MINUS_MEASURED_SOLE_X',
        'source_record_sha256':{f:hashlib.sha256((run/f).read_bytes()).hexdigest() for f in files},
        'forward_offset_m':offset,'direction':'ORIGINAL_SOURCE_DESCENT_ONLY','lateral_offset_m':0.,'vertical_offset_m':0.,
        'records':records,'per_side_diagnostic_m':{str(side):float(np.median([r['offset_m'] for r in records if r['side']==side]))
            for side in [0,1] if any(r['side']==side for r in records)},
        'runtime_geometric_support_required':True,'controller_functions_and_parameters_changed':False,
        'user_authorization':'根据结果直接修正落正落脚偏移量','motion_acceptance':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('replay',type=Path)
    p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('New calibration output required')
    r=calibrate(a.run.resolve(),json.loads(a.replay.read_text()));a.output.write_text(json.dumps(r,indent=2)+'\n')
    print(json.dumps({'forward_offset_m':r['forward_offset_m'],'per_side_diagnostic_m':r['per_side_diagnostic_m'],
        'landings':len(r['records'])},indent=2))
