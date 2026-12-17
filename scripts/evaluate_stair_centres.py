"""Post-exit source-case tread-centre audit. Never imported by an actor.

Scene geometry and physical root pose are evaluator-only. Score visual goals
at execution and actual flat loaded sole centres separately.
"""
import argparse
import json
from pathlib import Path
import numpy as np
import mujoco as mj
from scipy.spatial.transform import Rotation


def evaluate(run):
    run=Path(run)
    control=json.loads((run/'control.json').read_text())
    plans=json.loads((run/'planning.json').read_text())
    physical=[json.loads(line) for line in (run/'physics.jsonl').open()]
    layout=json.loads((run/'scene_evaluator_only/layout_evaluator_only.json').read_text())
    profile=json.loads((run/'source_case_profile.json').read_text())
    half_width=profile['source_gait_config']['alternating_stairs']['half_width_m']
    if not layout.get('source_course'):raise ValueError('This audit requires the explicit source-course case')
    model=mj.MjModel.from_binary_path(str(run/'model.mjb'));data=mj.MjData(model)
    joints=model.actuator_trnid[:,0];qi=model.jnt_qposadr[joints]
    feet=[model.body(s+'_ankle_roll_link').id for s in ['left','right']]
    times=np.array([p['timestamp'] for p in physical]);ctimes=np.array([p['timestamp'] for p in control])
    epoch=next(c['terrain_task']['single_epoch_s'] for c in control if 'single_epoch_s' in c['terrain_task'])
    records=[]
    for index,tread in enumerate(layout['stairs']):
        event=index+2;side=event%2
        decisions=[p for p in plans if p.get('source_event_index')==event and p.get('accepted')
            and 'own_cad_foot_reference' in p]
        if not decisions:continue
        start=epoch+decisions[0]['source_event_start_s'];end=epoch+decisions[0]['source_event_end_s']
        decisions=[p for p in decisions if p['timestamp']<=start+1e-7]
        decision=max(decisions,key=lambda p:p['timestamp']);goal=np.array(decision['own_cad_foot_reference'])
        lo,hi=tread['x_interval'];centre=.5*(lo+hi)
        geom=model.geom(tread['name']).id
        if model.geom_bodyid[geom]!=0:raise ValueError('Source course evaluator expects fixed world treads')
        lane_y=float(model.geom_pos[geom,1])+half_width*(1 if side==0 else -1)
        record={'event':event,'side':side,'surface':tread['name'],'front_world_x_m':lo,'back_world_x_m':hi,
            'centre_world_x_m':centre,'height_m':tread['top_m'],'start_s':start,'end_s':end,
            'visual_goal_timestamp_s':decision['timestamp'],'goal_odom_m':goal.tolist(),'original_lane_world_y_m':lane_y}
        if start>times[-1]:record['status']='EVENT_NOT_EXECUTED';records.append(record);continue
        c=control[int(np.argmin(abs(ctimes-start)))];p=physical[int(np.argmin(abs(times-c['timestamp']))) ]
        re=Rotation.from_quat(np.array(c['estimate_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
        rt=Rotation.from_quat(np.array(p['root_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
        world=np.array(p['root_position_world'])+rt@re.T@(goal-np.array(c['estimate_position']))
        record['visual_goal_world_x_error_at_start_m']=float(world[0]-centre)
        record['visual_goal_world_y_error_at_start_m']=float(world[1]-lane_y)
        calibration=decision.get('landing_position_compensation',{})
        geometric=np.array(calibration.get('geometric_centre_odom_m',goal))
        geometric_world=np.array(p['root_position_world'])+rt@re.T@(geometric-np.array(c['estimate_position']))
        record['visual_geometric_centre_world_x_error_at_start_m']=float(geometric_world[0]-centre)
        record['visual_geometric_lane_world_y_error_at_start_m']=float(geometric_world[1]-lane_y)
        record['landing_position_compensation']=calibration
        positions=[];observed_times=[];world_references=[]
        for p in physical:
            if not end<=p['timestamp']<=end+.15:continue
            load=0.
            for contact in p['contacts']:
                if not contact['loaded'] or not contact['allowed_sole_support']:continue
                a,b=contact['geoms']
                if (model.geom_bodyid[a]==feet[side] and model.geom(b).name==tread['name']) or \
                   (model.geom_bodyid[b]==feet[side] and model.geom(a).name==tread['name']):
                    load+=abs(contact['force_world_N'][2])
            if load<20.:continue
            data.qpos[:3]=p['root_position_world'];data.qpos[3:7]=p['root_quaternion_wxyz'];data.qpos[qi]=p['joint_position']
            mj.mj_kinematics(model,data)
            rotation=data.xmat[feet[side]].reshape(3,3)
            if rotation[2,2]<.99:continue
            sole=data.xpos[feet[side]]+rotation@np.array([.035,0.,-.035])
            positions.append(sole);observed_times.append(p['timestamp'])
            measured=control[int(np.argmin(abs(ctimes-p['timestamp'])))]
            estimated_rotation=Rotation.from_quat(np.array(measured['estimate_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
            physical_rotation=Rotation.from_quat(np.array(p['root_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
            reference=np.array(measured['foot_reference'][side])
            world_references.append(np.array(p['root_position_world'])+physical_rotation@estimated_rotation.T@
                (reference-np.array(measured['estimate_position'])))
        if positions:
            sole=np.median(positions,axis=0);reference=np.median(world_references,axis=0)
            record.update(status='FLAT_LOADED_SOLE_MEASURED',actual_sole_centre_world_m=sole.tolist(),
                actual_sole_world_x_error_m=float(sole[0]-centre),actual_tread_fraction=float((sole[0]-lo)/(hi-lo)),
                actual_sole_world_y_error_m=float(sole[1]-lane_y),
                commanded_foot_reference_world_m=reference.tolist(),commanded_reference_world_x_error_m=float(reference[0]-centre),
                measured_sole_minus_reference_world_m=(sole-reference).tolist(),
                sample_count=len(positions),sample_interval_s=[observed_times[0],observed_times[-1]])
        else:record.update(status='NO_FLAT_LOADED_LANDING_IN_WINDOW')
        records.append(record)
    descending=[r for r in records if int(r['surface'].split('_')[-1])>=11]
    return {'scope':__doc__,'run':str(run.resolve()),'source':'Every recorded physical step, actual own-CAD sole FK and loaded sole contacts',
        'centre_definition':'Original function (front + back)/2 in travel direction; source left/right lanes preserved',
        'diagnostic_tolerances_m':{'visual_goal_x':.01,'actual_flat_loaded_sole_x':.02},
        'records':records,'descending_records':descending,'full_system_acceptance':False}


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    if args.output.exists():parser.error('New evidence file required')
    report=evaluate(args.run);args.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report['descending_records'],indent=2))
