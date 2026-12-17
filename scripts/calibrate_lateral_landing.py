"""Lateral bias from recorded paired camera sides and same-frame own CAD.

The independent physical evaluator and course layout are never read.
"""
import argparse,hashlib,json,sys
from pathlib import Path
from dataclasses import asdict
import numpy as np
import visual_control as native
from visual_runtime.project_paths import original_robot_model
from visual_runtime.terrain_geometry import DepthEdge
from visual_runtime.landing_offset import observe_lateral_landing_residual


def calibrate(run,base):
    control=json.loads((run/'control.json').read_text());times=np.array([r['timestamp'] for r in control])
    plans=json.loads((run/'planning.json').read_text());vision=json.loads((run/'vision/trace.json').read_text())
    profile=json.loads((run/'source_case_profile.json').read_text());path=original_robot_model()
    if hashlib.sha256(path.read_bytes()).hexdigest()!=profile['model_sha256']:raise ValueError('Own CAD SHA changed')
    model=native.RigidModel(str(path));decisions={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    first=decisions[0];frame=np.array(first['case_to_odom_rotation']);origin=np.array(first['case_to_odom_origin'])
    cfg=profile['source_gait_config']['alternating_stairs'];half=cfg['half_width_m']
    epoch=next(r['terrain_task']['single_epoch_s'] for r in control if 'single_epoch_s' in r['terrain_task']);groups={}
    for v in vision:
        ts=v['timestamp'];c=control[int(np.argmin(abs(times-ts)))]
        if abs(c['timestamp']-ts)>.00125:continue
        model.update(np.array(c['estimate_position']),np.array(c['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(c['joint_position']),np.array(c['joint_velocity']));state=model.state()
        edges=tuple(DepthEdge.from_record(e) for e in v.get('terrain_lateral_edges',()))
        for index,p in decisions.items():
            if not (p.get('observed_tread') or {}).get('source_descending_transition'):continue
            end=epoch+p['source_event_end_s'];side=p['side']
            if not end+.05<=ts<=end+.2 or not c['measured_foot_contact'][side]:continue
            observed=observe_lateral_landing_residual(edges,frame,origin,np.array(c['feet'][side]),state.foot_rotation[side][2,2],c['foot_load'][side],half,side,ts)
            if observed is None:continue
            applied=p['landing_position_compensation'].get('lateral_reference_bias_m',0.)
            groups.setdefault(index,{'side':side,'samples':[]})['samples'].append({**asdict(observed),'applied_reference_bias_m':applied,'required_reference_bias_m':applied+observed.desired_minus_foot_m})
    records=[]
    for index,g in sorted(groups.items()):
        records.append({'source_event_index':index,'side':g['side'],'required_reference_bias_m':float(np.median([s['required_reference_bias_m'] for s in g['samples']])),'samples':g['samples']})
    offsets=[]
    for side in [0,1]:
        values=[r['required_reference_bias_m'] for r in records if r['side']==side]
        if not values:raise ValueError('Both feet need measured lateral landing residuals')
        value=float(np.median(values))
        if abs(value)>half:raise ValueError('Lateral calibration exceeds original half width')
        offsets.append(value)
    report=json.loads(base.read_text());report['lateral_reference_offsets_by_side_m']=offsets
    report['lateral_position_calibration']={'scope':__doc__,'source_run':str(run.resolve()),'method':'PER_EVENT_THEN_PER_FOOT_MEDIAN_CAMERA_SIDE_MIDLINE_MINUS_OWN_SOLE_PLUS_APPLIED_REFERENCE',
        'records':records,'source_record_sha256':{f:hashlib.sha256((run/f).read_bytes()).hexdigest() for f in ['control.json','planning.json','vision/trace.json','source_case_profile.json']},'motion_acceptance':False}
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--base-calibration',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.output.exists():p.error('New output required')
    report=calibrate(a.run.resolve(),a.base_calibration);a.output.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(report['lateral_reference_offsets_by_side_m']))
