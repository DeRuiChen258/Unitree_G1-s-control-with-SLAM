"""Sensor-only acquisition-time replay of existing terrain contact features.

No actuator update/physics integration, scene layout or evaluator truth is used.
Logged virtual IMU/encoders/foot loads and raw RGB-D are the only observations.
The unmodified gravity-only observer is checked against its recorded output.
This is not a new trajectory or real asynchronous timing validation.
"""
import hashlib,json,sys
from pathlib import Path
import numpy as np
import visual_control as native
import visual_native as geometry
import visual_navigation as nav
ROOT=Path.cwd();sys.path.insert(0,str(ROOT))
from scripts.evaluate_observation_pose import RawDepth
from visual_runtime.controller import StandingController
from visual_runtime.project_paths import original_robot_model
from visual_runtime.terrain_geometry import correct_stair_camera
run=ROOT/'results/runs/dynamic_xy_landing_source_course_seed702_v47'
profile=json.loads((run/'source_case_profile.json').read_text());packets=json.loads((run/'proprioception.json').read_text());rows=json.loads((run/'control.json').read_text())
path=original_robot_model()
if hashlib.sha256(path.read_bytes()).hexdigest()!=profile['model_sha256']:raise ValueError('Own CAD SHA changed')
model=native.RigidModel(str(path));limits=np.max(abs(model.motor_limits()),axis=1)
observers=[StandingController(model.names,limits,.005,path) for _ in range(2)]
for o in observers:o.contact_hold_seconds=0.
observers[1].use_mapped_contact_support=True
observers[1].navigation_map=nav.NavigationMap(*profile['navigation_grid_x_y_resolution_width_height'])
raw=[RawDepth(run,s) for s in ['head_depth','terrain_depth']]
frame_times={round(float(ts),6):int(i) for i,ts in enumerate(raw[0].records['timestamp'])}
pipelines=[geometry.GpuPipeline(r.records['depth'].shape[2],r.records['depth'].shape[1],geometry.Grid(-1000,-1000,1,1,1)) for r in raw]
records=[];reproduction=0.;changes=0
for i,packet in enumerate(packets[:len(rows)]):
 packet={k:np.array(v) if isinstance(v,list) else v for k,v in packet.items()}
 now=float(packet['timestamp']);out=[o._observe(packet) for o in observers]
 baseline=out[0][6];mapped=out[1][6];logged=np.array(rows[i]['estimate_position'])
 reproduction=max(reproduction,float(np.max(abs(baseline.position-logged))))
 if (observers[1].contact_patch_masks!=0).any():changes+=1
 records.append({'timestamp_s':now,'gravity_position_m':baseline.position.tolist(),'terrain_contact_position_m':mapped.position.tolist(),
  'gravity_quaternion_wxyz':baseline.quaternion_wxyz.tolist(),'terrain_contact_quaternion_wxyz':mapped.quaternion_wxyz.tolist(),
  'terrain_masks':observers[1].contact_patch_masks.tolist(),'diagnostic':observers[1].contact_support_diagnostic})
 if round(now,6) in frame_times:
  o=observers[1];boxes=o.model.self_geometry_boxes()
  for camera,c in enumerate(profile['cameras']):
   K=np.array(profile['camera_intrinsics'][camera]);depth=np.ascontiguousarray(raw[camera].at(now),np.float32);h,w=depth.shape
   _,_,T=o.camera_transform(c['body'],np.array(c['offset']),c['pitch'])
   calibration=geometry.Camera(float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]),.08,15. if camera==0 else 6.,False)
   points=pipelines[camera].run(depth,calibration,T.astype(np.float32).reshape(-1).tolist(),True)['points']
   points=nav.filter_self(points,boxes);points,T,_=correct_stair_camera(points,w,h,T,now,camera)
   o.navigation_map.update(points,now)
  o.vision_timestamp=now
 if i%1000==0:print('REPLAY',round(now,3),'max baseline difference',reproduction,'map feature ticks',changes,flush=True)
output=ROOT/'results/reports/contact_observer_sensor_replay_v49.json'
if output.exists():raise FileExistsError(output)
output.write_text(json.dumps({'scope':__doc__,'run':str(run),'baseline_reproduction_max_abs_position_difference_m':reproduction,
 'terrain_feature_nonzero_ticks':changes,'records':records,'motion_acceptance':False},indent=2)+'\n')
print('DONE baseline_difference_m',reproduction,'feature_ticks',changes)
