"""Acquisition-time replay of recorded visual/encoder landing measurements.

No evaluator/scene/physical truth is read. This validates geometry and bias
updates on an existing trajectory; it does not simulate a changed trajectory
or claim that the changed references would land successfully.
"""
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
import visual_control as native
from visual_runtime.original_case_sequence import OriginalCaseStairSequence
from visual_runtime.wbc_source_reference import SourceStairGait
from visual_runtime.project_paths import original_robot_model
from visual_runtime.terrain_geometry import DepthEdge


def replay(run):
    control=json.loads((run/'control.json').read_text());times=np.array([r['timestamp'] for r in control])
    vision=json.loads((run/'vision/trace.json').read_text());plans=json.loads((run/'planning.json').read_text())
    profile=json.loads((run/'source_case_profile.json').read_text());path=original_robot_model()
    if hashlib.sha256(path.read_bytes()).hexdigest()!=profile['model_sha256']:raise ValueError('Own CAD differs from recorded source')
    model=native.RigidModel(str(path));first=control[0]
    model.update(np.array(first['estimate_position']),np.array(first['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),
        np.array(first['joint_position']),np.array(first['joint_velocity']))
    initial=(profile.get('landing_position_calibration') or {}).get('forward_offset_m',0.)
    per_side=(profile.get('landing_position_calibration') or {}).get('per_side_diagnostic_m')
    task=OriginalCaseStairSequence(.005,model.names,None,initial,True,
        [per_side[str(side)] for side in range(2)] if per_side else None,
        (profile.get('landing_position_calibration') or {}).get('terrain_transition_offsets_m'))
    decision_map={p['source_event_index']:p for p in plans if p.get('accepted') and 'own_cad_foot_reference' in p}
    indices=sorted(decision_map)
    if indices!=list(range(len(indices))):raise ValueError('Recorded source event sequence is not contiguous')
    first_decision=decision_map[0];origin=np.array(first_decision['case_to_odom_origin'])
    task.gait=SourceStairGait(model.state(),0.,model.names,origin)
    task.gait.frame=np.array(first_decision['case_to_odom_rotation'])
    task.gait.epoch=next(c['terrain_task']['single_epoch_s'] for c in control if 'single_epoch_s' in c['terrain_task'])
    task.decisions=[decision_map[i] for i in indices];task.started=True
    task.gait.engine.initial_feet=task.gait._local(np.array(first['feet']))
    task.gait.engine.events=[(p['source_event_start_s'],p['source_event_end_s'],p['side'],
        task.gait._local(np.array(p['own_cad_foot_reference']))) for p in task.decisions]
    updates=[];paired=0;unpaired=0
    for frame in vision:
        ts=frame['timestamp'];row=control[int(np.argmin(abs(times-ts)))]
        if abs(row['timestamp']-ts)>.00125:unpaired+=1;continue
        paired+=1;task.depth_edges=tuple(DepthEdge.from_record(e) for e in frame.get('terrain_depth_edges',[]))
        model.update(np.array(row['estimate_position']),np.array(row['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),
            np.array(row['joint_position']),np.array(row['joint_velocity']))
        state=model.state();sample={'timestamp':ts,'feet':np.array(row['feet']),
            'up':np.array([r[2,2] for r in state.foot_rotation]),'loads':np.array(row['foot_load']),
            'contacts':np.array(row['measured_foot_contact'],np.int32)}
        update=task.observe_landing_geometry(sample,ts)
        if update is not None:updates.append(update)
    return {'scope':__doc__,'source_run':str(run),'paired_camera_encoder_frames':paired,'unpaired_frames':unpaired,
        'initial_offset_m':initial,'final_offset_m':task.landing_forward_offset_m,'revisions':task.offset_revision,
        'final_offsets_by_side_m':task.landing_offsets_by_side.tolist(),
        'measurements':updates,'original_action_or_control_functions_modified':False,'motion_acceptance':False,
        'timing_scope':'Acquisition-time geometry replay; actual asynchronous runtime latency is validated separately',
        'source_sha256':{f:hashlib.sha256((run/f).read_bytes()).hexdigest()
            for f in ['control.json','planning.json','vision/trace.json','source_case_profile.json']}}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args()
    if a.output.exists():p.error('Preserve previous evidence; use a new output')
    report=replay(a.run.resolve());a.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:report[k] for k in ['paired_camera_encoder_frames','unpaired_frames','initial_offset_m','final_offset_m','revisions','measurements']},indent=2))
