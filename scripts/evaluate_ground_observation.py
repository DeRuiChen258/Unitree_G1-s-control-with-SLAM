"""Sensor-only replay of a fixed ground region during a real downward scan."""
import argparse
import json
from pathlib import Path
import sys
import numpy as np
ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
import visual_control as control
import visual_native as geometry
import visual_navigation as navigation
from scripts.evaluate_observation_pose import RawDepth


def evaluate(run):
    run=Path(run);output=run/'ground_observation_evaluation_v1.json'
    if output.exists():raise FileExistsError('Preserve earlier diagnostic: '+str(output))
    rows=json.loads((run/'control.json').read_text());vision=json.loads((run/'vision/trace.json').read_text())
    summary=json.loads((run/'summary.json').read_text());times=np.array([r['timestamp'] for r in rows])
    raw=[RawDepth(run,name) for name in ['head_depth','terrain_depth','policy_depth']]
    model=control.RigidModel(str(ROOT/'assets/generated/g1_cad_dynamics.xml'));waist=list(model.names).index('waist_pitch_joint')
    groups=[];active=[]
    for row in rows:
        if row.get('observation_pose',{}).get('active'):active.append(row)
        elif active:groups.append((active,row));active=[]
    if active:groups.append((active,None))
    scans=[];dummy=geometry.Grid(-1000,-1000,1,1,1)

    def query(xy,now):
        observed=navigation.NavigationMap(-6.,-6.,.04,650,450);witness=[]
        target=np.floor((xy+6.)/.04).astype(np.int64)
        for v in vision:
            if not now-.5<=v['timestamp']<=now+1e-9:continue
            i=int(np.argmin(abs(times-v['timestamp'])));row=rows[i]
            if abs(row['timestamp']-v['timestamp'])>.005:raise ValueError('Camera/encoder pose timestamp pairing')
            z=np.zeros(3);model.update(np.array(row['estimate_position']),np.array(row['estimate_quaternion_wxyz']),z,z,
                np.array(row['joint_position']),np.zeros(29));boxes=model.self_geometry_boxes()
            for entry in v['depth_free_space_views']:
                camera=entry['camera_id'];K=np.array(entry['intrinsics']);T=np.array(entry['T_odom_optical'],np.float32)
                calibration=geometry.Camera(float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]),.08,15. if camera==0 else 6.,False)
                points=geometry.pipeline_cpu(np.ascontiguousarray(raw[camera].at(entry['timestamp']),np.float32),calibration,dummy,T.reshape(-1).tolist(),True)['points']
                points=np.ascontiguousarray(navigation.filter_self(points,boxes),np.float32)
                observed.update(points,entry['timestamp']);finite=points[np.isfinite(points).all(axis=1)]
                cell=np.floor((finite[:,:2].astype(float)+6.)/.04).astype(np.int64);hit=finite[(cell==target).all(axis=1)]
                if len(hit):witness.append({'timestamp':entry['timestamp'],'camera_id':camera,'points':len(hit),
                    'minimum_height_m':float(hit[:,2].min()),'maximum_height_m':float(hit[:,2].max())})
        s=observed.surface(float(xy[0]),float(xy[1]),now)
        return {'timestamp':now,'fresh_surface':bool(s.valid and 0<=s.age<=.5 and s.roughness<=.025),
            'surface_valid':bool(s.valid),'age_s':float(s.age),'height_m':float(s.height) if s.valid else None,
            'roughness_m':float(s.roughness),'raw_point_witness':witness}

    for group,after in groups:
        start=group[0];pose=start['observation_pose']
        if pose.get('target_pitch_rad',0.)<=0:continue
        dwell=[r for r in group if r['observation_pose']['state']=='OBSERVE']
        if not dwell:continue
        xy=np.asarray(pose['observed_region_xy'],float)
        before=query(xy,max(0.,start['timestamp']-.02));during=[]
        for v in vision:
            if dwell[0]['timestamp']<=v['timestamp']<=dwell[-1]['timestamp']:during.append(query(xy,v['timestamp']))
        completed=bool(after is not None and after['observation_pose']['completed_successfully'])
        retained=query(xy,after['timestamp']) if completed else None
        change=float(np.mean([r['joint_position'][waist] for r in dwell])-start['joint_position'][waist])
        fresh=any(v['fresh_surface'] for v in during)
        checks={'actual_downward_encoder_motion':change>.1,'returned_neutral':completed and abs(after['joint_position'][waist])<.06,
            'fixed_region_gained_fresh_surface':not before['fresh_surface'] and fresh}
        scans.append({'interval_s':[start['timestamp'],group[-1]['timestamp']],'fixed_region_xy':xy.tolist(),
            'actual_dwell_waist_change_rad':change,'before':before,'dwell_frames':during,'after_neutral':retained,
            'checks':checks,'visibility_diagnostic_pass':bool(all(checks.values()))})
    if not scans:raise ValueError('No real downward observation dwell was recorded')
    report={'scope':'Narrow sensor-only ground visibility diagnostic; not whole episode or task success. No GT/scene/simulator reads.',
        'method':'CPU reference of recorded raw depth/K/T, own-CAD self filtering and the same native map grid; fixed pre-action target cell and500ms freshness, no far-plane surfaces',
        'run_id':run.name,'scans':scans,'successful_visibility_scans':sum(s['visibility_diagnostic_pass'] for s in scans),
        'whole_episode_success':bool(summary['failure'] is None and summary['controller_declared_complete']),
        'full_task_acceptance':False}
    output.write_text(json.dumps(report,indent=2)+'\n');return report


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);args=parser.parse_args();report=evaluate(args.run)
    print(json.dumps({'run_id':report['run_id'],'scans':len(report['scans']),'successful_visibility_scans':report['successful_visibility_scans'],
        'whole_episode_success':report['whole_episode_success'],'checks':[s['checks'] for s in report['scans']]},indent=2))
