"""Sensor-only retrospective contact-feature geometry probe, not new control.

Reconstruct the recorded observed map using stored camera calibration and raw
depth, and query the existing perception-only contact selector on owned CAD.
No scene layout, physical root or evaluator contact truth is read.
"""
import json,sys
from pathlib import Path
import numpy as np
import visual_control as control
import visual_native as geometry
import visual_navigation as nav
ROOT=Path.cwd();sys.path.insert(0,str(ROOT))
from scripts.evaluate_observation_pose import RawDepth
from visual_runtime.project_paths import original_robot_model
from visual_runtime.contact_support import observed_support_mask
run=ROOT/'results/runs/dynamic_xy_landing_source_course_seed702_v47'
profile=json.loads((run/'source_case_profile.json').read_text());rows=json.loads((run/'control.json').read_text());vision=json.loads((run/'vision/trace.json').read_text())
bytime={round(v['timestamp'],6):v for v in vision};model=control.RigidModel(str(original_robot_model()))
observed=nav.NavigationMap(*profile['navigation_grid_x_y_resolution_width_height']);raw=[RawDepth(run,s) for s in ['head_depth','terrain_depth']]
pipelines=[geometry.GpuPipeline(r.records['depth'].shape[2],r.records['depth'].shape[1],geometry.Grid(-1000,-1000,1,1,1)) for r in raw]
records=[];previous=np.zeros(2,np.int32);counts={};measured_contact_samples=0
for row in rows:
 now=row['timestamp'];model.update(np.array(row['estimate_position']),np.array(row['estimate_quaternion_wxyz']),np.array(row['estimate_velocity']),np.zeros(3),np.array(row['joint_position']),np.array(row['joint_velocity']))
 v=bytime.get(round(now,6))
 if v:
  boxes=model.self_geometry_boxes()
  for view in v['depth_free_space_views']:
   camera=view['camera_id'];K=np.array(view['intrinsics']);T=np.array(view['T_odom_optical']);depth=np.ascontiguousarray(raw[camera].at(view['timestamp']),np.float32)
   calibration=geometry.Camera(float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]),.08,15. if camera==0 else 6.,False)
   points=pipelines[camera].run(depth,calibration,T.astype(np.float32).reshape(-1).tolist(),True)['points'];points=nav.filter_self(points,boxes);observed.update(np.ascontiguousarray(points,np.float32),now)
 for side in range(2):
  if not row['measured_foot_contact'][side]:previous[side]=0;continue
  measured_contact_samples+=1;points=model.sole_candidates(side)
  mask,info=observed_support_mask(points,observed,now,int(previous[side]));previous[side]=mask;counts[info['reason']]=counts.get(info['reason'],0)+1
  if mask:records.append({'timestamp_s':now,'side':side,'mask':mask,'diagnostic':info,'own_cad_candidates_odom_m':points.tolist()})
out=ROOT/'results/reports/contact_feature_geometry_probe_v49.json'
if out.exists():raise FileExistsError(out)
out.write_text(json.dumps({'scope':__doc__,'run':str(run),'contact_samples':measured_contact_samples,'reason_counts':counts,'selected_non_gravity_samples':len(records),'records':records,'motion_acceptance':False},indent=2)+'\n')
print(json.dumps({'contact_samples':measured_contact_samples,'reason_counts':counts,'selected_non_gravity_samples':len(records)}))
for r in records[-10:]:print(r['timestamp_s'],r['side'],r['mask'])
