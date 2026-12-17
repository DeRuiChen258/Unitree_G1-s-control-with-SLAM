"""Measure the entrance pair from recorded RGB-D edges and own sole kinematics.

No scene or physics inputs. Each run receives one vote per entrance tread.
"""
import argparse,hashlib,json
from pathlib import Path
import numpy as np
import visual_control as native
from visual_runtime.project_paths import original_robot_model
from visual_runtime.descent_entry import entrance_indices
from visual_runtime.landing_offset import observe_landing_residual,observe_lateral_landing_residual
from visual_runtime.terrain_geometry import DepthEdge


def measure(run, ordinals=(1,2)):
    files=['planning.json','control.json','vision/trace.json','source_case_profile.json']
    plans,control,frames,profile=[json.loads((run/f).read_text()) for f in files]
    path=original_robot_model()
    if hashlib.sha256(path.read_bytes()).hexdigest()!=profile['model_sha256']:raise ValueError('CAD mismatch')
    model=native.RigidModel(str(path));times=np.array([r['timestamp'] for r in control])
    epoch=next(r['terrain_task']['single_epoch_s'] for r in control if 'single_epoch_s' in r['terrain_task'])
    decisions={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    pair=entrance_indices([decisions[i] for i in range(len(decisions))])
    if not pair:raise ValueError('No descent')
    rows=[]
    for i in [pair[0]+n-1 for n in ordinals]:
        p=decisions[i];side=p['side'];tread=p['observed_tread'];end=epoch+p['source_event_end_s']
        if not tread['source_descending_transition']:raise ValueError('Missing second tread')
        R=np.array(p['case_to_odom_rotation']);origin=np.array(p['case_to_odom_origin'])
        width=tread['back_case_x_m']-tread['front_case_x_m'];half=profile['source_gait_config']['alternating_stairs']['half_width_m']
        samples=[]
        for f in frames:
            ts=f['timestamp']
            if not end<=ts<=end+.15:continue
            c=control[int(np.argmin(abs(times-ts)))]
            if abs(c['timestamp']-ts)>.00125 or not c['measured_foot_contact'][side]:continue
            model.update(np.array(c['estimate_position']),np.array(c['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(c['joint_position']),np.array(c['joint_velocity']))
            args=(R,origin,np.array(c['feet'][side]),model.state().foot_rotation[side][2,2],c['foot_load'][side])
            x=observe_landing_residual(tuple(map(DepthEdge.from_record,f['terrain_depth_edges'])),*args,width,ts)
            y=observe_lateral_landing_residual(tuple(map(DepthEdge.from_record,f['terrain_lateral_edges'])),*args,half,side,ts)
            if x and y:samples.append([ts,x.centre_minus_foot_m,y.desired_minus_foot_m])
        if not samples:raise ValueError(f'No paired landing observations for {i}')
        comp=p['landing_position_compensation']
        prior=[comp['applied_forward_m'],comp['lateral_reference_bias_m']]
        residual=np.median(np.asarray(samples)[:,1:],axis=0)
        rows.append(dict(event=i,side=side,prior_m=prior,residual_m=residual.tolist(),samples=samples,
            required_m=(prior+residual).tolist()))
    return dict(run=run.name,records=rows,sha256={f:hashlib.sha256((run/f).read_bytes()).hexdigest() for f in files})


def calibrate(runs):
    sources=[measure(run) for run in runs]
    lateral=[None,None];offsets={}
    for j,key in enumerate(['CREST_DESCENT','CONTINUED_DESCENT']):
        rows=[r['records'][j] for r in sources]
        if len({r['side'] for r in rows})!=1:raise ValueError('Inconsistent entrance side')
        x,y=np.median([r['required_m'] for r in rows],axis=0)
        if not np.isfinite([x,y]).all() or abs(x)>.15 or abs(y)>.085:raise ValueError('Invalid bias')
        lateral[rows[0]['side']]=float(y);offsets[key]=float(x)
    if None in lateral:raise ValueError('Two alternating legs required')
    return dict(scope=__doc__,method='TERRAIN_TRANSITION_CAMERA_ENCODER_REQUIRED_REFERENCE',
        direction='ORIGINAL_SOURCE_DESCENT_ONLY',entry_only=True,forward_offset_m=0.,vertical_offset_m=0.,
        terrain_transition_offsets_m=offsets,lateral_reference_offsets_by_side_m=lateral,sources=sources)


if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('runs',nargs='+',type=Path)
    ap.add_argument('--output',type=Path,required=True);a=ap.parse_args()
    result=calibrate(a.runs)
    with a.output.open('x') as f:json.dump(result,f,allow_nan=False,indent=2)
    print(result['terrain_transition_offsets_m'],result['lateral_reference_offsets_by_side_m'])
