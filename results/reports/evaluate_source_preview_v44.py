"""Evaluator only: reconstruct original numeric COM preview after run exit.

Physical root pose is used only for this offline coordinate audit. The online
actor and its state/commands are neither imported nor written. This is a
reference reconstruction, not a recorded online COM target or new motion.
"""
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import numpy as np
from scipy.spatial.transform import Rotation
import visual_control as native
ROOT=Path.cwd();sys.path.insert(0,str(ROOT))
from visual_runtime.wbc_source_reference import SourceStairGait
from visual_runtime.original_case_sequence import original_event_schedule
run=ROOT/'results/runs/bilateral_terrain_landing_source_course_seed702_v44'
control=json.loads((run/'control.json').read_text());times=np.array([r['timestamp'] for r in control])
physical=[json.loads(line) for line in (run/'physics.jsonl').open()];ptimes=np.array([p['timestamp'] for p in physical])
plans=[p for p in json.loads((run/'planning.json').read_text()) if p.get('accepted') and 'own_cad_foot_reference' in p]
profile=json.loads((run/'source_case_profile.json').read_text());model=native.RigidModel(profile['source_model'])
first=control[0];origin=np.array(plans[0]['case_to_odom_origin']);frame=np.array(plans[0]['case_to_odom_rotation'])
model.update(np.array(first['estimate_position']),np.array(first['estimate_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(first['joint_position']),np.array(first['joint_velocity']))
gait=SourceStairGait(model.state(),0.,model.names,origin);gait.frame=frame
initial=SimpleNamespace(time=0.,com=gait._local(np.array(first['com'])),vel=np.zeros(3))
records=[]
for timestamp in [0.,5.,10.,15.,18.,19.2,20.8,22.4,23.2,24.,24.4,24.8]:
 c=control[int(np.argmin(abs(times-timestamp)))];now=c['timestamp']
 if now<=0:continue
 p=physical[int(np.argmin(abs(ptimes-now)))];re=Rotation.from_quat(np.array(c['estimate_quaternion_wxyz'])[[1,2,3,0]]).as_matrix();rt=Rotation.from_quat(np.array(p['root_quaternion_wxyz'])[[1,2,3,0]]).as_matrix()
 decisions={d['source_event_index']:d for d in plans if d['timestamp']<=now+1e-9}
 goals=[gait._local(np.array(decisions[i]['own_cad_foot_reference'])) for i in range(len(decisions))]
 schedule=original_event_schedule(goals,gait.cfg);engine=gait.engine
 engine.events=schedule.events;engine.initial_feet=gait._local(np.array(first['feet']));engine.end_time=schedule.end_time;engine.descent_start_time=schedule.descent_start_time
 engine.preview=None;engine.build_preview(initial)
 t,position,velocity,acceleration=engine.preview;clock=c['terrain_task']['source_clock_s']
 target=gait._world(np.array([np.interp(clock,t,position[:,j]) for j in range(3)]))
 model.update(np.array(p['root_position_world']),np.array(p['root_quaternion_wxyz']),np.zeros(3),np.zeros(3),np.array(p['joint_position']),np.zeros(29));actual=model.state()
 # Express the numerical reference in the true physical frame only offline.
 target_world=np.array(p['root_position_world'])+rt@re.T@(target-np.array(c['estimate_position']))
 estimate_error=np.array(c['estimate_position'])-np.array(p['root_position_world'])
 records.append({'timestamp_s':now,'source_clock_s':clock,'events':len(goals),
  'estimated_root_minus_physical_root_m':estimate_error.tolist(),
  'reconstructed_source_com_target_odom_m':target.tolist(),'reconstructed_source_com_target_world_m':target_world.tolist(),
  'actual_com_world_m':actual.com.tolist(),'target_minus_actual_com_world_m':(target_world-actual.com).tolist(),
  'estimated_com_m':c['com'],'actual_feet_world_m':actual.feet.tolist(),
  'actual_pelvis_tilt_rad':float(np.arccos(np.clip(rt[2,2],-1.,1.)))})
out=ROOT/'results/reports/source_preview_coordinate_audit_v44.json'
if out.exists():raise FileExistsError(out)
out.write_text(json.dumps({'scope':__doc__,'run':str(run),'records':records,'motion_acceptance':False},indent=2)+'\n')
for r in records:
 print(round(r['timestamp_s'],2),'root_error_mm',np.round(np.array(r['estimated_root_minus_physical_root_m'])*1000,1).tolist(),'COM target-actual mm',np.round(np.array(r['target_minus_actual_com_world_m'])*1000,1).tolist(),'tilt',round(r['actual_pelvis_tilt_rad'],3))
