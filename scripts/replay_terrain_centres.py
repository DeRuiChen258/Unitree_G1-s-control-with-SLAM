"""Replay recorded RGB-D/K/T and own encoders; no evaluator or scene inputs.

The output is geometric evidence only, not a physical motion result.
"""
import argparse
from dataclasses import asdict
import json
from pathlib import Path
import sys
import numpy as np
import visual_control as control
import visual_native as geometry
import visual_navigation as nav
from visual_runtime.terrain_geometry import extract_depth_edges,observe_terrain_bands,correct_stair_camera

ROOT=Path(__file__).resolve().parents[1];sys.path.insert(0,str(ROOT))
from scripts.evaluate_observation_pose import RawDepth


def replay(run,pitch_correction=False):
    profile=json.loads((run/'source_case_profile.json').read_text())
    rows=json.loads((run/'control.json').read_text());times=np.array([r['timestamp'] for r in rows])
    vision=json.loads((run/'vision/trace.json').read_text())
    plans=json.loads((run/'planning.json').read_text())
    frame=np.array(plans[0]['case_to_odom_rotation']);origin=np.array(plans[0]['case_to_odom_origin'])
    model=control.RigidModel(profile['source_model'])
    observed=nav.NavigationMap(*profile['navigation_grid_x_y_resolution_width_height'])
    raw=[RawDepth(run,s) for s in ['head_depth','terrain_depth']]
    pipelines=[geometry.GpuPipeline(r.records['depth'].shape[2],r.records['depth'].shape[1],
        geometry.Grid(-1000,-1000,1,1,1)) for r in raw]
    records=[]
    for index,v in enumerate(vision):
        now=v['timestamp'];row=rows[int(np.argmin(abs(times-now)))]
        if abs(row['timestamp']-now)>.005:raise ValueError('Frame/encoder timestamp mismatch')
        model.update(np.array(row['estimate_position']),np.array(row['estimate_quaternion_wxyz']),
            np.array(row['estimate_velocity']),np.zeros(3),np.array(row['joint_position']),np.array(row['joint_velocity']))
        boxes=model.self_geometry_boxes();edges=[];corrections=[]
        for view in v['depth_free_space_views']:
            camera=view['camera_id'];K=np.array(view['intrinsics']);T=np.array(view['T_odom_optical'])
            depth=np.ascontiguousarray(raw[camera].at(view['timestamp']),np.float32);h,w=depth.shape
            calibration=geometry.Camera(float(K[0,0]),float(K[1,1]),float(K[0,2]),float(K[1,2]),.08,15. if camera==0 else 6.,False)
            points=pipelines[camera].run(depth,calibration,T.astype(np.float32).reshape(-1).tolist(),True)['points']
            points=nav.filter_self(points,boxes)
            if pitch_correction:
                points,T,correction=correct_stair_camera(points,w,h,T,view['timestamp'],camera);corrections.append(correction)
            observed.update(np.ascontiguousarray(points,np.float32),view['timestamp'])
            edges.extend(extract_depth_edges(points,w,h,T,view['timestamp'],camera))
        if now<18.:continue
        bands=[]
        for lane in [.085,-.085]:
            coarse=observe_terrain_bands(observed,frame,origin,lane,now)
            precise=observe_terrain_bands(observed,frame,origin,lane,now,edges,True)
            bands.append({'lane_y_m':lane,'coarse':[asdict(b) for b in coarse],'precise':[asdict(b) for b in precise]})
        records.append({'timestamp_s':now,'edges':[asdict(e) for e in edges],'bands':bands,'pitch_corrections':corrections})
        if index%50==0:print(json.dumps({'processed':index+1,'timestamp_s':now}),flush=True)
    return {'scope':__doc__,'source_run':str(run),'map_frame_rotation':frame.tolist(),
        'map_frame_origin':origin.tolist(),'records':records,'motion_acceptance':False}


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('run',type=Path);p.add_argument('--output',type=Path,required=True)
    p.add_argument('--pitch-correction',action='store_true');a=p.parse_args()
    if a.output.exists():p.error('Preserve prior report; select a new output')
    report=replay(a.run.resolve(),a.pitch_correction);a.output.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({'records':len(report['records']),'output':str(a.output)}),flush=True)
